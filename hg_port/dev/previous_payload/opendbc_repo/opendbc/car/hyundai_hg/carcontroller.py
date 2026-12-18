"""Translate normal controlsd lateral output to the HG torque interface."""
import math
import json
import os
from pathlib import Path
import stat
import time

from opendbc.car import structs
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai_hg.beta_config import BETA_CAR, STEER_MAX, TORQUE_SIGN
from opendbc.car.hyundai_hg.values import CAMERA_BUS, MDPS_BUS


class CluTestLease:
  """Read a short, boot-local lease. Only card owns the sendcan publisher."""
  ADDRESS = 0x1FFFFF00
  DIRECTORY = Path('/dev/shm/hg-clu-test')

  def __init__(self):
    self.started_ns = time.monotonic_ns()
    self.next_read_ns = 0
    self.next_send_ns = 0
    self.active = False
    self.token = 0
    self.inhibit_until_ns = 0
    self.session_started_ns = 0
    self.finished_token = None

  def read(self, now):
    try:
      ds = self.DIRECTORY.lstat()
      if not stat.S_ISDIR(ds.st_mode) or ds.st_uid != os.getuid() or ds.st_mode & 0o022:
        return None
      if (self.DIRECTORY/'stop').exists():
        return None
      fd = os.open(self.DIRECTORY/'request.json', os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
      try:
        fs = os.fstat(fd)
        if not stat.S_ISREG(fs.st_mode) or fs.st_uid != os.getuid() or fs.st_size > 512:
          return None
        data = json.loads(os.read(fd, 513))
      finally:
        os.close(fd)
      if (data['revision'] == 1 and data['speed_kph'] == 60 and
          type(data['token']) is int and 0 <= data['token'] <= 255 and
          self.started_ns < data['issued_ns'] <= now and
          0 <= now-data['heartbeat_ns'] < 750_000_000 and
          0 < data['expires_ns']-now <= 750_000_000):
        return data
    except (OSError, ValueError, KeyError, TypeError):
      pass
    return None

  def update(self, CS, now=None):
    now = time.monotonic_ns() if now is None else now
    changed = False
    if now >= self.next_read_ns:
      self.next_read_ns = now + 100_000_000
      data = self.read(now)
      inputs_ok = (CS.out.canValid and not CS.out.canTimeout and CS.out.brakePressed and
                   math.isfinite(CS.out.vEgo) and abs(CS.out.vEgo) <= 1.0/3.6 and
                   str(CS.out.gearShifter) in ('park', 'drive'))
      if self.active and (data is None or data['token'] != self.token or not inputs_ok or
                          now-self.session_started_ns >= 120_000_000_000):
        self.active = False
        self.finished_token = self.token
        self.inhibit_until_ns = now + 1_000_000_000
        changed = True
      elif not self.active and data is not None and data['token'] != self.finished_token and inputs_ok and now >= self.inhibit_until_ns:
        if str(CS.out.gearShifter) == 'park' and not CS.hg.armed and not CS.hg.last_active:
          self.active = True
          self.token = data['token']
          self.session_started_ns = now
          changed = True
    inhibit = now < self.inhibit_until_ns
    command = None
    if (self.active or inhibit) and (changed or now >= self.next_send_ns):
      command = CanData(self.ADDRESS, b'HGCL' + bytes([1, int(self.active), 60, self.token]), 3)
      self.next_send_ns = now + 200_000_000
    return command, inhibit


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)
    self.debug = {}
    self.hud_started_ns = None
    self.hud_last_ns = None
    self.clu_test = CluTestLease()

  def update(self, CC, CC_SP, CS, now_nanos):
    self.frame += 1
    applied = structs.CarControl.Actuators()
    if self.CP.carFingerprint != BETA_CAR:
      self.debug = {"mode": "read_only", "generated_frames": 0}
      return applied, []
    requested = float(CC.actuators.torque)
    lease_command, test_stopping = self.clu_test.update(CS)
    if test_stopping:
      CS.hg.armed = False
    finite = math.isfinite(requested)
    session_enabled = bool(CC.enabled and CS.out.canValid and not CS.out.canTimeout and
                   not CS.out.vehicleSensorsInvalid and not CS.out.steerFaultTemporary and
                   not CS.out.steerFaultPermanent and finite and not test_stopping)
    enabled = session_enabled and CC.latActive
    target = round(max(-1., min(1., requested)) * STEER_MAX) * TORQUE_SIGN if finite else None
    frames = CS.hg.step(target, enabled, now_nanos // 1000, controls_enabled=session_enabled)
    sends = [CanData(f.address, f.data, f.bus) for f in frames]
    if lease_command is not None:
      sends.append(lease_command)
    if self.hud_started_ns is None:
      self.hud_started_ns = now_nanos
    # User-verified eight-byte display format. The cluster supplies the orange
    # flashing effect; byte 0 is a state value, not an individual boolean bit.
    hud_state = 1
    if CC.enabled or CS.hg.armed:
      hud_state = 2 if (enabled and CS.hg.armed and CS.hg.last_active and not CS.hg.driver_paused) else 6
    hud_sent = False
    if (CS.out.canValid and not CS.out.canTimeout and not CS.hg_hud_external_seen and
        now_nanos-self.hud_started_ns >= 2_500_000_000 and
        (self.hud_last_ns is None or now_nanos-self.hud_last_ns >= 50_000_000)):
      sends.append(CanData(0x3A0, bytes([hud_state])+bytes(7), 0))
      self.hud_last_ns = now_nanos
      hud_sent = True
    applied.torque = float(CS.hg.last_torque * TORQUE_SIGN / STEER_MAX)
    applied.torqueOutputCan = float(CS.hg.last_torque)
    self.debug = {
      "mode": "lateral_beta", "time_ns": now_nanos,
      "camera_bus": CAMERA_BUS, "mdps_bus": MDPS_BUS,
      "controls_enabled": bool(CC.enabled), "lateral_active": bool(CC.latActive),
      "requested_normalized": requested if finite else None,
      "requested_counts": target, "applied_counts": CS.hg.last_torque,
      "armed": CS.hg.armed, "request_active": CS.hg.last_active,
      "driver_paused": CS.hg.driver_paused,
      "reason": CS.hg.reason, "generated_frames": len(frames),
      "hud_state": hud_state, "hud_sent": hud_sent, "hud_external_source_seen": CS.hg_hud_external_seen,
      "clu_test_requested": self.clu_test.active, "clu_test_stopping": test_stopping,
      "panda_tx_rejections_seen": CS.hg.panda_tx_rejections_seen,
      "last_panda_tx_rejected_us": CS.hg.last_panda_tx_rejected_us,
      "last_panda_tx_rejected_data": CS.hg.last_panda_tx_rejected_data,
      "camera_flag13": bool(int.from_bytes(CS.hg.samples[(CAMERA_BUS, 0x248)][1][:3], "little") & (1 << 13))
                       if (CAMERA_BUS, 0x248) in CS.hg.samples else None,
      "output_flag13": bool(int.from_bytes(frames[-1].data[:3], "little") & (1 << 13)) if frames else None,
    }
    return applied, sends
