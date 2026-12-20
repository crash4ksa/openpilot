"""Execute actual HG interface, sunny PID, vehicle model and C safety locally.
No vehicle connection. Only the PID log-message container is a test substitute.
"""
import importlib.util
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace
from cffi import FFI
from build_safety import build

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "opendbc_repo"))
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai_hg.interface import CarInterface
from opendbc.car.hyundai_hg.values import CAR, CORE_SIGNATURE, BODY_SIGNATURE, CAMERA_SIGNATURE
from opendbc.car.hyundai_hg.hg_controller import pack_request
from opendbc.car.vehicle_model import VehicleModel

def load_lateral_controller():
  for name in ("openpilot", "openpilot.common", "openpilot.selfdrive", "openpilot.selfdrive.controls",
               "openpilot.selfdrive.controls.lib"):
    if name not in sys.modules:
      module = ModuleType(name)
      module.__path__ = []
      sys.modules[name] = module
  rt = ModuleType("openpilot.common.realtime")
  rt.DT_CTRL = 0.01
  sys.modules[rt.__name__] = rt
  cereal = ModuleType("cereal")
  cereal.log = SimpleNamespace(ControlsState=SimpleNamespace(
    LateralPIDState=SimpleNamespace(new_message=SimpleNamespace)))
  sys.modules["cereal"] = cereal
  for name, path in (
    ("openpilot.common.pid", ROOT / "upstream_host/common/pid.py"),
    ("openpilot.selfdrive.controls.lib.latcontrol", ROOT / "upstream_host/selfdrive/controls/lib/latcontrol.py"),
    ("openpilot.selfdrive.controls.lib.latcontrol_pid", ROOT / "upstream_host/selfdrive/controls/lib/latcontrol_pid.py"),
    ("openpilot.selfdrive.controls.lib.latcontrol_hg", ROOT / "host/selfdrive/controls/lib/latcontrol_hg.py"),
  ):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
  return sys.modules["openpilot.selfdrive.controls.lib.latcontrol_hg"].LatControlHG

class NativeSafety:
  def __init__(self):
    self.directory = tempfile.TemporaryDirectory(prefix="hg-beta-c-")
    self.ffi = FFI()
    self.ffi.cdef("""
      typedef struct {
        unsigned char fd : 1; unsigned char bus : 3; unsigned char data_len_code : 4;
        unsigned char rejected : 1; unsigned char returned : 1;
        unsigned char extended : 1; unsigned int addr : 29;
        unsigned char checksum; unsigned char data[64];
      } CANPacket_t;
    """, packed=True)
    self.ffi.cdef("""
      void select_hg_for_host_test(unsigned short parameter);
      bool safety_rx_hook(CANPacket_t *msg); bool safety_tx_hook(CANPacket_t *msg);
      void can_set_checksum(CANPacket_t *msg); void set_timer(unsigned int value);
      bool get_controls_allowed(void); bool hg_host_test_ready(void);
      bool hg_host_test_spas_mode(void); bool hg_host_test_handover(void);
      void set_safety_mode_cnt(unsigned int value);
      int safety_fwd_hook(int bus, int address);
      unsigned char safety_fwd_bus_mask(int bus, int address);
      bool get_relay_malfunction(void);
    """)
    self.lib = self.ffi.dlopen(str(build(ROOT / "opendbc_repo", self.directory.name)))
    self.lib.set_timer(0)
    self.lib.select_hg_for_host_test(20864)

  def packet(self, address, data, bus):
    packet = self.ffi.new("CANPacket_t *")
    packet.addr, packet.bus, packet.data_len_code = address, bus, len(data)
    packet.data = bytes(data)
    self.lib.can_set_checksum(packet)
    return packet

def synthetic_inputs(sequence, speed_kph=60., angle_deg=0., driver=0, brake=False,
                     gear=5, door=False, belt=False, button=False, mdps_fault=False, camera=False,
                     spas_state=2, spas_driver=0, toi_unavail=False, lkas_feedback=True):
  """Synthetic protocol stimulus, never represented as recorded vehicle data."""
  def sumcheck(data):
    return bytes(data) + bytes([sum(data) & 255])
  raw = driver + 1024
  mdps = sumcheck([raw & 255, (raw >> 8) | (64 if mdps_fault else 0) | (16 if toi_unavail else 0), sequence & 15])
  angle = bytearray(int(round(angle_deg * 10)).to_bytes(2, "little", signed=True) +
                    bytes([0, 7, sequence & 15]))
  checksum = 0
  for byte in angle:
    checksum ^= (byte & 15) ^ (byte >> 4)
  angle[4] |= checksum << 4
  wheel = int(round(speed_kph * 32)).to_bytes(2, "little") * 4
  clu = ((min(510, round(speed_kph*2)) << 8) | ((sequence & 127) << 17)).to_bytes(8,"little")
  frames = [CanData(*f) for f in (
    (0x164, bytes.fromhex("000800000000") + bytes([sequence & 15, (sequence & 15)^8]), 0),
    (0x220, bytes(8), 0),
    (0x316, bytes([5, 0, 0x80, 0x0C, 0, 0, min(254, int(speed_kph)), 0x7F]), 0),
    (0x250, mdps, 2), (0x2B0, bytes(angle), 0), (0x4B0, wheel, 0),
    (0x329, bytes([0, 0, 0, 0, 2 if brake else 1, 0, 0, 0]), 0),
    (0x430, bytes([0, 0, 0, 0, 0, 64 if brake else 0, 0, 0]), 0),
    (0x59B, bytes([0, gear, 0, 0, 0, 0, 0, 0]), 0),
    (0x690, bytes([64 if door else 0, 0, int(belt), 0, 0, 0, 0, 0]), 0),
    (0x4F0, clu, 0),
    (0x050, bytes([0, 3, 0, 19 if button else 3]), 0), (0x420, bytes(8), 0),
  ) if lkas_feedback or f[0] != 0x250]
  if spas_state is not None:
    # dual: SPAS feedback 0x392 (state, driver counts in 0.01 Nm + 2048, counter, sum).
    # Present by default (idle state 2): the dual Panda arms only with both
    # 0x250 and 0x392 present. spas_state=None leaves it out.
    d = spas_driver + 2048
    spas = bytearray([spas_state & 15, d & 255, (d >> 8) & 15, 0, 0, sequence & 255, 0])
    frames.append(CanData(0x392, bytes(spas) + bytes([sum(spas) & 255]), 2))
  if camera:
    # Old-version comparison/reader fixtures only; new normal stimulus omits it.
    frames += [CanData(0x248,pack_request(bytes.fromhex("00040004"),0,False,sequence&15),1),
               CanData(0x508,bytes.fromhex("0400600000"),1)]
  return frames

class Stack:
  def __init__(self, spas=False):
    fp = {0: {a:n for a,n in (CORE_SIGNATURE | BODY_SIGNATURE).items() if a != 0x250}, 1: {}, 2: {0x250:4,0x2B0:5}}
    candidate = CAR.HYUNDAI_AZERA_HG_LATERAL_BETA
    cp = CarInterface.get_params(candidate, fp, [], False, False, False)
    sp = CarInterface.get_params_sp(cp, candidate, fp, [], False, False)
    self.ci = CarInterface(cp, sp)
    # dual: the v0.3.19 regression suite runs the coordinator LKAS-only.
    self.ci.CS.hg.spas_allowed = spas
    self.lateral = load_lateral_controller()(cp, sp, self.ci)
    self.vm = VehicleModel(cp)
    self.safety = NativeSafety()
    self.enabled = False
    self.limited = False

  def tick(self, frames, now_ns, desired_curvature=0., force_inactive=False, target_override=None,
           angle_override=None):
    native = self.safety
    native.lib.set_timer((now_ns // 1000) & 0xFFFFFFFF)
    for frame in frames:
      # Returned/rejected echoes are USB metadata, never physical safety RX.
      if frame.src in (0, 1, 2):
        native.lib.safety_rx_hook(native.packet(frame.address, frame.dat, frame.src))
    cs, _ = self.ci.update([(now_ns, frames)])
    if cs.buttonEnable:
      self.enabled = True
    if any(b.type == structs.CarState.ButtonEvent.Type.cancel for b in cs.buttonEvents):
      self.enabled = False
    active = bool(self.enabled and self.ci.CS.hg.armed and cs.canValid and
                  not cs.vehicleSensorsInvalid and not force_inactive and not cs.steeringPressed)
    torque, target_angle, pid_log = self.lateral.update(
      active, cs, self.vm, SimpleNamespace(roll=0., angleOffsetDeg=0.),
      self.limited, desired_curvature, None, False)
    cc = structs.CarControl()
    cc.enabled, cc.latActive = self.enabled and not force_inactive, active
    cc.actuators.torque = float(torque if target_override is None else target_override)
    cc.actuators.steeringAngleDeg = float(target_angle if angle_override is None else angle_override)
    applied, sends = self.ci.CC.update(cc, structs.CarControlSP(), self.ci.CS, now_ns)
    accepted = [bool(native.lib.safety_tx_hook(native.packet(f.address, f.dat, f.src))) for f in sends]
    self.limited = abs(applied.torque - cc.actuators.torque) > 1e-2  # as controlsd (steer_limited_by_safety)
    return {
      "time_ns": now_ns, "speed_kph": cs.vEgo * 3.6, "angle_deg": cs.steeringAngleDeg,
      "desired_curvature": desired_curvature, "desired_angle_deg": float(target_angle),
      "pid": vars(pid_log), "controller": dict(self.ci.CC.debug),
      "c_controls_allowed": bool(native.lib.get_controls_allowed()),
      "frames": [{"id": f.address, "bus": f.src, "data": f.dat.hex(), "c_safety_accepted": a}
                 for f, a in zip(sends, accepted, strict=True)],
    }

