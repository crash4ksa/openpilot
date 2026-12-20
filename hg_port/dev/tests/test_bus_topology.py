"""Three-port routing, source isolation and actual F4 forwarding block tests.

These execute production C/Python locally, not a connected vehicle.
"""
from pathlib import Path

import pytest

import build_safety
from bench_stack import NativeSafety, Stack, synthetic_inputs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai_hg.hg_controller import pack_request
from opendbc.car.hyundai_hg.values import HGRxRouter
from tests.test_beta import arm

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def hardware_forward(monkeypatch):
  """The F4 gateway with controls allowed (an engaged session). 0.3.17: the MDPS
  speed floor applies only while engaged; hardware_forward_idle models not engaged."""
  native = build_hardware_forward(monkeypatch)
  native.lib.set_controls_allowed(True)
  return native


@pytest.fixture
def hardware_forward_idle(monkeypatch):
  return build_hardware_forward(monkeypatch)


def build_hardware_forward(monkeypatch):
  driver = (ROOT/'panda/board/drivers/bxcan.h').read_text()
  block = driver.split('    // forwarding (panda only)\n', 1)[1].split('    safety_rx_invalid', 1)[0]
  wrapper = r'''
#include <string.h>
static CANPacket_t observed_forward[3];
static uint8_t observed_mask;
static bool skip_safety_seen;
static struct { uint32_t total_fwd_cnt; } test_health[3];
static void test_forward_send(CANPacket_t *p, uint8_t bus, bool skip) {
  observed_forward[bus] = *p;
  observed_mask |= (uint8_t)(1U << bus);
  skip_safety_seen = skip;
}
#define can_send test_forward_send
#define can_health test_health
void hardware_forward_input(CANPacket_t *input) {
  CANPacket_t to_push = *input;
  uint8_t bus_number = input->bus;
  uint8_t can_number = bus_number;
  observed_mask = 0U;
''' + block + r'''
}
#undef can_send
#undef can_health
uint8_t forwarded_mask(void) { return observed_mask; }
bool forwarded_checksum_ok(uint8_t bus) { return can_check_checksum(&observed_forward[bus]); }
uint8_t forwarded_byte(uint8_t bus, uint8_t index) { return observed_forward[bus].data[index]; }
uint8_t forwarded_bus(uint8_t bus) { return observed_forward[bus].bus; }
bool forwarded_skip(void) { return skip_safety_seen; }
void test_mode(uint16_t mode, uint16_t param) { set_safety_hooks(mode, param); }
'''
  monkeypatch.setattr(build_safety, 'WRAPPER', build_safety.WRAPPER + wrapper)
  native = NativeSafety()
  native.ffi.cdef('''
    void hardware_forward_input(CANPacket_t *input); unsigned char forwarded_mask(void);
    bool forwarded_checksum_ok(unsigned char); unsigned char forwarded_byte(unsigned char,unsigned char);
    unsigned char forwarded_bus(unsigned char); bool forwarded_skip(void);
    void test_mode(unsigned short, unsigned short); void set_controls_allowed(bool);
  ''')
  return native


def test_every_standard_id_has_only_its_authorized_destinations():
  s = NativeSafety()
  blocked = {0x248, 0x340, 0x390, 0x4F4, 0x3A0}  # dual: host 0x4F4 too
  camera = {0x508, 0x3A0, 0x53E}
  for address in range(0x800):
    for bus in range(3):
      if address == 0x164:
        expected = 4 if bus == 0 else 0
      elif address in blocked:
        expected = 0
      elif bus == 0:
        expected = 0 if address in camera | {0x250, 0x165, 0x392, 0x5E4} else 4
      elif bus == 2:
        expected = 0 if address in camera | {0x4B0, 0x316, 0x4F0} else 1
      else:
        expected = 0
      assert s.lib.safety_fwd_bus_mask(bus, address) == expected
      assert not expected & (1 << bus)


@pytest.mark.parametrize('source,address,mask', [(0,0x4B0,4), (0,0x329,4), (0,0x7D4,4),
                                               (2,0x250,1), (2,0x7DC,1), (1,0x508,0)])
def test_actual_rx_driver_forwards_exact_bytes_without_touching_input(hardware_forward, source,address,mask):
  s = hardware_forward
  payload = bytes.fromhex('0123456789abcdef')
  p = s.packet(address, payload, source)
  before = bytes(s.ffi.buffer(p))
  s.lib.hardware_forward_input(p)
  assert s.lib.forwarded_mask() == mask
  assert bytes(s.ffi.buffer(p)) == before
  for dest in range(3):
    if mask & (1 << dest):
      assert s.lib.forwarded_bus(dest) == dest
      assert s.lib.forwarded_checksum_ok(dest)
      assert bytes(s.lib.forwarded_byte(dest,i) for i in range(8)) == payload


@pytest.mark.parametrize('source', [0,1,2])
def test_actual_driver_never_forwards_camera_torque(hardware_forward, source):
  s = hardware_forward
  s.lib.hardware_forward_input(s.packet(0x248,pack_request(bytes.fromhex('00040004'),200,True,0),source))
  assert s.lib.forwarded_mask() == 0


def test_nooutput_and_wrong_hg_parameter_cannot_forward(hardware_forward):
  s = hardware_forward
  for mode,param in [(19,0), (35,200), (35,0)]:
    s.lib.test_mode(mode,param)
    for bus in range(3):
      assert s.lib.safety_fwd_bus_mask(bus,0x4B0) == 0


@pytest.mark.parametrize('source,address', [(0,0x250), (2,0x4B0), (2,0x248)])
def test_wrong_wiring_or_closed_relay_blocks_tx_and_all_forwarding(source,address):
  s = Stack()
  arm(s)
  s.safety.lib.set_safety_mode_cnt(2)
  data = next(f.dat for f in synthetic_inputs(10,camera=True) if f.address == address)
  s.safety.lib.safety_rx_hook(s.safety.packet(address,data,source))
  assert s.safety.lib.get_relay_malfunction()
  for bus in range(3):
    assert s.safety.lib.safety_fwd_bus_mask(bus,0x329) == 0
  assert not s.safety.lib.safety_tx_hook(s.safety.packet(0x248,pack_request(bytes.fromhex('00040004'),0,False,0),2))


@pytest.mark.parametrize('angle_bus', [0,2])
def test_angle_sensor_can_remain_on_car_or_move_with_mdps(angle_bus):
  s = Stack()
  for i in range(20):
    frames = [CanData(f.address,f.dat,angle_bus if f.address == 0x2B0 else f.src)
              for f in synthetic_inputs(i,button=i==5,angle_deg=3.2,driver=12)]
    row = s.tick(frames,1_000_000_000+i*10_000_000,desired_curvature=-.002)
  assert s.ci.hg_rx_router.angle_bus == angle_bus
  assert row['c_controls_allowed'] and row['controller']['armed']
  assert abs(row['angle_deg']-3.2) < 1e-5
  assert s.ci.CS.out.steeringTorque == 12
  assert all(f['bus']==2 and f['c_safety_accepted'] for f in row['frames'])


@pytest.mark.parametrize('wrong_bus', [0,1,130])
def test_mdps_feedback_on_wrong_port_or_tx_echo_cannot_enable(wrong_bus):
  s = Stack()
  for i in range(15):
    frames = [CanData(f.address,f.dat,wrong_bus if f.address == 0x250 else f.src)
              for f in synthetic_inputs(i,button=i==5)]
    row = s.tick(frames,1_000_000_000+i*10_000_000)
    assert not row['c_controls_allowed'] and not row['controller']['armed']
    assert row['controller']['applied_counts'] == 0


def test_angle_source_change_requires_expiry_and_disarmed_state():
  r = HGRxRouter()
  assert r.source(0x2B0,0,1_000_000) == 0
  assert r.source(0x2B0,2,1_050_000) is None
  assert r.source(0x2B0,2,1_150_000,armed=True) is None
  assert r.source(0x2B0,2,1_150_000,armed=False) == 0
  assert r.angle_bus == 2


def test_real_wheel_speeds_on_other_ports_cannot_replace_car_speed():
  r = HGRxRouter()
  assert r.source(0x4B0,0,1_000_000) == 0
  for bus in (1,2,128,129,130,192,194):
    assert r.source(0x4B0,bus,1_000_000) is None


def test_closed_relay_startup_angle_source_can_recover_before_engagement():
  s = Stack()
  # Early closed-relay duplicate is visible on CAR. MDPS then becomes isolated.
  s.tick(synthetic_inputs(0,gear=0,brake=True),1_000_000_000)
  for i in range(1,40):
    frames = [CanData(f.address,f.dat,2 if f.address==0x2B0 else f.src)
              for f in synthetic_inputs(i,button=i==30)]
    row = s.tick(frames,1_000_000_000+i*10_000_000,desired_curvature=-.002)
  assert s.ci.hg_rx_router.angle_bus == 2
  assert row['controller']['armed'] and row['c_controls_allowed']
  assert all(f['c_safety_accepted'] for f in row['frames'])
