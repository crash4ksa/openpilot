from pathlib import Path
import sys
import pytest
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from bench_stack import Stack, synthetic_inputs
from opendbc.car.hyundai_hg.hg_controller import pack_request

@pytest.fixture
def stack():
  return Stack()

def tick(stack, i, target=None, **kwargs):
  return stack.tick(synthetic_inputs(i, **kwargs), 1_000_000_000 + i * 10_000_000,
                    desired_curvature=-0.002, target_override=target)

def arm(stack):
  for i in range(10):
    row = tick(stack, i, button=i == 5)
  assert row["c_controls_allowed"] and row["controller"]["armed"]

def test_actual_pid_to_interface_to_can_to_c_safety(stack):
  arm(stack)
  rows = [tick(stack, i) for i in range(10, 400)]
  assert any(r["controller"]["applied_counts"] > 0 for r in rows)
  assert all(f["c_safety_accepted"] for r in rows for f in r["frames"])
  assert all((f["id"],f["bus"]) in ((0x248,2),(0x3A0,0)) for r in rows for f in r["frames"])
  assert rows[-1]["controller"]["request_active"]

@pytest.mark.parametrize("sign", [-1, 1])
def test_requested_cap_250_and_matching_c_policy(stack, sign):
  # 0.3.14: PID +/-1 = 250 counts (HOST_TORQUE_CAP); the firmware limit stays 384.
  arm(stack)
  rows = [tick(stack, i, target=sign * 1.) for i in range(10, 150)]
  assert rows[-1]["controller"]["applied_counts"] == sign * 250
  assert all(abs(r["controller"]["applied_counts"]) <= 250 for r in rows)
  assert all(f["c_safety_accepted"] for r in rows for f in r["frames"])

def test_pid_integrator_clears_on_cancel(stack):
  arm(stack)
  # 0.3.15: profile B (default) saturates at -0.002; a gentler curve lets the integrator build.
  for i in range(10, 80):
    stack.tick(synthetic_inputs(i), 1_000_000_000 + i * 10_000_000, desired_curvature=-0.0004)
  assert stack.lateral.pid.i != 0
  # 0.4.1: the LKAS button acts on release, one frame after the press
  tick(stack, 80, button=True)
  row = tick(stack, 81)
  assert row["controller"]["applied_counts"] == 0
  assert stack.lateral.pid.i == 0
  assert not row["c_controls_allowed"]

@pytest.mark.parametrize("condition", [{"gear": 0}, {"gear": 7},
  {"door": True}, {"belt": True},
  {"mdps_fault": True}, {"speed_kph": 160.1}])  # 0.3.15: limit 160 km/h
def test_cancel_gates_and_no_automatic_resume(stack, condition):
  arm(stack)
  row = tick(stack, 10, **condition)
  assert row["controller"]["applied_counts"] == 0
  assert not row["c_controls_allowed"]
  for i in range(11, 20):
    row = tick(stack, i)
    assert row["controller"]["applied_counts"] == 0
    assert not row["c_controls_allowed"]

@pytest.mark.parametrize("speed,enabled", [(0, True), (1, True), (30, True), (49.9, True),
                                           (50, True), (60, True), (90, True), (160, True), (160.1, False)])  # 0.3.15
def test_zero_speed_engage_window(stack, speed, enabled):
  for i in range(10):
    row = tick(stack, i, speed_kph=speed, button=i == 5)
  assert row["c_controls_allowed"] is enabled
  assert row["controller"]["armed"] is enabled

def test_remains_armed_at_zero_and_upper_limit_requires_fresh_press(stack):
  arm(stack)
  assert tick(stack, 10, speed_kph=0)["c_controls_allowed"]
  assert not tick(stack, 11, speed_kph=161)["c_controls_allowed"]  # 0.3.15: 160 km/h
  for i in range(12, 15):
    assert not tick(stack, i)["c_controls_allowed"]
  # 0.4.1: the LKAS button acts on release, one frame after the press
  tick(stack, 15, button=True)
  assert tick(stack, 16)["c_controls_allowed"]

def test_control_and_sensor_loss_cancel(stack):
  arm(stack)
  row = stack.tick([], 2_000_000_000, -0.002)
  assert row["controller"]["applied_counts"] == 0
  assert not row["c_controls_allowed"]

def test_wrong_safety_parameter_blocks_tx(stack):
  stack.safety.lib.select_hg_for_host_test(200)
  data = pack_request(bytes.fromhex("00040004"), 0, False, 0)
  assert not stack.safety.lib.safety_tx_hook(stack.safety.packet(0x248, data, 2))

@pytest.mark.parametrize("address,bus,size", [(0x248, 0, 4), (0x248, 1, 4), (0x248, 2, 8), (0x340, 0, 8),
                                             (0x421, 0, 8), (0x050, 0, 4), (0x7DF, 0, 8)])
def test_pedals_cruise_and_unlisted_messages_are_rejected(stack, address, bus, size):
  arm(stack)
  assert not stack.safety.lib.safety_tx_hook(stack.safety.packet(address, bytes(size), bus))

def test_live_discovery_remains_readonly(monkeypatch):
  monkeypatch.setattr("opendbc.car.hyundai_hg.fingerprint.beta_selected", lambda: False)
  from opendbc.car.hyundai_hg.fingerprint import fingerprint_read_only
  packets = synthetic_inputs(0)
  result = fingerprint_read_only(lambda **kwargs: [packets])
  assert result[0] == "HYUNDAI_AZERA_HG_READ_ONLY"

def test_direction_reversal_crosses_zero(stack):
  arm(stack)
  for i in range(10, 150):
    tick(stack, i, target=1.)
  # 0.3.14: 250 -> 0 at 3 per frame (84 frames), then 0 -> -250 at 4 (63 frames).
  rows = [tick(stack, i, target=-1.) for i in range(150, 400)]
  values = [r["controller"]["applied_counts"] for r in rows]
  assert 0 in values and values[-1] == -250
  assert all(f["c_safety_accepted"] for r in rows for f in r["frames"])

def test_nonfinite_request_cancels(stack):
  arm(stack)
  row = tick(stack, 10, target=float("nan"))
  assert row["controller"]["applied_counts"] == 0
  assert not row["controller"]["armed"]

@pytest.mark.parametrize("fault", ["checksum", "counter", "over_limit", "inactive_nonzero", "rate", "reserved"])
def test_native_safety_rejects_corrupt_or_unbounded_output(stack, fault):
  arm(stack)
  last = stack.ci.CS.hg
  sequence = last.sequence
  torque = 4
  active = True
  data = bytearray(pack_request(bytes.fromhex("00040004"), torque, active, sequence))
  raw = int.from_bytes(data[:3], "little")
  if fault == "counter":
    raw = (raw & ~(15 << 14)) | (((sequence + 3) & 15) << 14)
  elif fault == "over_limit":
    raw = (raw & ~2047) | (1024 + 385)
  elif fault == "inactive_nonzero":
    raw &= ~(1 << 12)
  elif fault == "rate":
    raw = (raw & ~2047) | (1024 + 100)
  elif fault == "reserved":
    raw ^= 1 << 11
  data = bytearray(raw.to_bytes(3, "little"))
  data.append(sum(data) & 255)
  if fault == "checksum":
    data[3] ^= 1
  stack.safety.lib.set_timer(1_100_000)
  assert not stack.safety.lib.safety_tx_hook(stack.safety.packet(0x248, data, 2))
  assert not stack.safety.lib.get_controls_allowed()

def test_camera_torque_is_blocked_while_other_traffic_forwards(stack):
  lib = stack.safety.lib
  assert lib.safety_fwd_bus_mask(1, 0x248) == 0
  assert lib.safety_fwd_bus_mask(1, 0x508) == 0
  assert lib.safety_fwd_bus_mask(2, 0x250) == 1
  assert lib.safety_fwd_bus_mask(1, 0x250) == 0

def test_relay_failure_blocks_all_output(stack):
  arm(stack)
  lib = stack.safety.lib
  lib.set_safety_mode_cnt(2)
  lib.set_timer(1_100_000)
  data = pack_request(bytes.fromhex("00040004"), 0, False, 10)
  lib.safety_rx_hook(stack.safety.packet(0x248, data, 2))
  assert lib.get_relay_malfunction()
  assert not lib.safety_tx_hook(stack.safety.packet(0x248, data, 2))

def test_held_lkas_at_start_does_not_engage(stack):
  for i in range(10):
    assert not tick(stack, i, button=True)["c_controls_allowed"]
  assert not tick(stack, 10, button=False)["c_controls_allowed"]
  assert not tick(stack, 11, button=True)["c_controls_allowed"]
  # 0.4.1: the LKAS button acts on release, one frame after the press
  assert tick(stack, 12)["c_controls_allowed"]

def test_live_selection_on_by_default_and_intercepted_buses(monkeypatch, tmp_path):
  import json
  from opendbc.car.hyundai_hg.selection import beta_selected, BUILD_ID
  from opendbc.car.hyundai_hg.fingerprint import fingerprint_read_only
  path = tmp_path / "selection.json"
  assert beta_selected(path)  # 0.3.18: no record = on by default
  path.write_text(json.dumps({"build_id": BUILD_ID, "enabled": False}))
  assert not beta_selected(path)
  path.write_text(json.dumps({"build_id": "wrong", "enabled": True}))
  assert beta_selected(path)  # 0.3.18: "enabled": true counts from any build
  path.write_text(json.dumps({"build_id": BUILD_ID, "enabled": True}))
  assert beta_selected(path)
  monkeypatch.setattr("opendbc.car.hyundai_hg.fingerprint.beta_selected", lambda: beta_selected(path))
  assert fingerprint_read_only(lambda **kwargs: [synthetic_inputs(0)])[0] == "HYUNDAI_AZERA_HG_LATERAL_BETA"
  from opendbc.car.can_definitions import CanData
  no_camera_bus = [CanData(f.address, f.dat, 0) for f in synthetic_inputs(0)]
  assert fingerprint_read_only(lambda **kwargs: [no_camera_bus])[0] == "HYUNDAI_AZERA_HG_LATERAL_BETA"

