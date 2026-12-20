"""Recorded timing boundary tests, not a physical CAN/MDPS simulator."""
import ast
import json
from pathlib import Path
from types import SimpleNamespace
import time

import pytest

import build_safety
from bench_stack import Stack, synthetic_inputs
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai_hg.hg_controller import pack_request
from tests.test_beta import arm, tick

ROOT = Path(__file__).resolve().parents[1]
RECORDED = json.loads((ROOT / "tests/fixtures/recorded_timing.json").read_text())


def class_from_source(relative, name, scope):
  source = (ROOT / relative).read_text()
  node = next(n for n in ast.parse(source).body if isinstance(n, ast.ClassDef) and n.name == name)
  exec("from __future__ import annotations\n" + ast.get_source_segment(source, node), scope)
  return scope[name]


class Clock:
  def __init__(self, early=False):
    self.now = 0
    self.early = early

  def read(self):
    return self.now

  def sleep(self, seconds):
    delta = max(1, round(seconds * 1e9))
    self.now += max(1, delta // 2) if self.early else delta


def pacer(clock):
  cls = class_from_source("host/selfdrive/car/card.py", "HGTransmitPacer", {"time": time})
  return cls(clock=clock.read, sleep=clock.sleep)


@pytest.mark.parametrize("early", [False, True])
def test_actual_publish_schedule_is_paced_without_catchup_bursts(early):
  clock = Clock(early)
  p = pacer(clock)
  gaps = []
  outputs = []
  for row in RECORDED["publish_schedule"]:
    # Candidate invocation and conversion latency from carState -> sendcan.
    # Execution-time replay only; no assumption of identical transport delays.
    latency = row["time_ns"] - row["car_state_ns"]
    assert 0 < latency < 8_000_000
    clock.now = max(clock.now, row["car_state_ns"])
    p.wait()
    clock.now += latency
    p.published()
    outputs.append(clock.now)
    if p.last_publish_gap_ns is not None:
      gaps.append(p.last_publish_gap_ns)
  assert min(gaps) >= 9_000_000
  # Delay must not grow unbounded over the captured intervals.
  assert max(t - r["time_ns"] for t, r in zip(outputs, RECORDED["publish_schedule"])) < 30_000_000


def test_pacer_keeps_normal_100_hz_and_regenerates_after_wait():
  clock = Clock()
  p = pacer(clock)
  for i in range(1000):
    clock.now = i * 10_000_000
    p.wait()
    assert clock.now == i * 10_000_000
    clock.now += 500_000
    p.published()
    assert p.last_wait_ns == 0
  clock.now += 5_000_000
  p.wait()
  assert p.last_wait_ns == 4_000_000


@pytest.mark.parametrize("fingerprint,replay,alive,frames,waited,published", [
  ("HYUNDAI_AZERA_HG_LATERAL_BETA", False, True, [1], True, True),
  ("HYUNDAI_AZERA_HG_LATERAL_BETA", False, True, [], True, False),
  ("HYUNDAI_AZERA_HG_LATERAL_BETA", True, True, [1], False, False),
  ("OTHER", False, True, [1], False, False),
  ("HYUNDAI_AZERA_HG_LATERAL_BETA", False, False, [1], False, False),
])
def test_card_runs_real_method_in_correct_order(fingerprint, replay, alive, frames, waited, published):
  calls = []
  scope = {"REPLAY": replay, "time": SimpleNamespace(monotonic=lambda: calls.append("clock") or 1.),
           "convert_carControlSP": lambda _: None,
           "can_list_to_can_capnp": lambda *args, **kw: calls.append("encode") or "message"}
  car = class_from_source("host/selfdrive/car/card.py", "Car", scope)
  obj = object.__new__(car)
  obj.initialized_prev = True
  obj.CP = SimpleNamespace(carFingerprint=fingerprint)
  obj.sm = SimpleNamespace(all_alive=lambda _: alive)
  obj.can_log_mono_time = 123
  obj.hg_tx_pacer = SimpleNamespace(wait=lambda: calls.append("wait"), published=lambda: calls.append("published"),
                                    last_publish_gap_ns=1, last_wait_ns=2)
  obj.CI = SimpleNamespace(apply=lambda *args: (calls.append("apply") or None, frames), CC=SimpleNamespace(debug={}))
  obj.pm = SimpleNamespace(send=lambda *args: calls.append("send"))
  obj.controls_update(SimpleNamespace(canValid=True), None, None)
  assert ("wait" in calls) is waited and ("published" in calls) is published
  if waited:
    assert calls.index("wait") < calls.index("clock") < calls.index("apply") < calls.index("encode") < calls.index("send")
  if published:
    assert calls.index("send") < calls.index("published")


@pytest.mark.parametrize("episode", RECORDED["episodes"])
@pytest.mark.parametrize("use_recorded_gap", [True, False])
def test_real_command_pair_at_native_8ms_boundary(monkeypatch, episode, use_recorded_gap):
  # Seed prior TX state with no saved credit after normal synthetic arming.
  # Without credit, the 8 ms boundary still applies. Host times in this older
  # fixture are not claimed to be measured native arrival times.
  wrapper = build_safety.WRAPPER + r'''
void recorded_prior(unsigned int t, int count, int torque) {
  hg_last_tx = t; hg_tx_counter = count;
  desired_torque_last = torque; rt_torque_last = torque;
  ts_torque_check_last = t;
  hg_tx_credit_us = 0U;
}
'''
  monkeypatch.setattr(build_safety, "WRAPPER", wrapper)
  stack = Stack()
  arm(stack)
  safety = stack.safety
  safety.ffi.cdef("void recorded_prior(unsigned int t, int count, int torque);")
  previous = episode["previous"]
  safety.lib.recorded_prior(1_090_000, previous["counter"], previous["torque"])
  elapsed_us = episode["publish_gap_ns"] // 1000 if use_recorded_gap else 9000
  safety.lib.set_timer(1_090_000 + elapsed_us)
  data = bytes.fromhex(episode["first"]["hex"])
  result = safety.lib.safety_tx_hook(safety.packet(0x248, data, 2))
  assert bool(result) is (elapsed_us >= 8000)


def test_rejected_echo_stops_host_before_mdps_fault_and_requires_new_press():
  stack = Stack()
  arm(stack)
  h = stack.ci.CS.hg.lkas  # dual 0.4.0: the LKAS controller behind the coordinator
  bad = pack_request(bytes.fromhex("00040004"), h.last_torque, True, h.sequence)
  # The real host already consumed this counter when it published the frame.
  h.sequence = (h.sequence + 1) & 15
  stack.safety.lib.set_timer(1_092_500)  # below the current native 3000 us floor
  assert not stack.safety.lib.safety_tx_hook(stack.safety.packet(0x248, bad, 2))
  # Echo arrives while all real MDPS feedback is still healthy.
  frames = synthetic_inputs(10) + [CanData(0x248, bad, 194)]
  row = stack.tick(frames, 1_100_000_000, target_override=1.)
  assert row["controller"]["panda_tx_rejections_seen"] == 1
  assert row["controller"]["last_panda_tx_rejected_data"] == bad.hex()
  assert not row["controller"]["armed"] and row["controller"]["applied_counts"] == 0
  # Counter gap can reject the first active-zero shutdown. The next inactive
  # zero is accepted by the existing firmware resynchronization rule.
  assert not any(f["c_safety_accepted"] for f in row["frames"])
  for i in range(11, 20):
    row = tick(stack, i, target=1.)
    assert not row["controller"]["armed"]
    assert not row["controller"]["request_active"]
    assert all(f["c_safety_accepted"] for f in row["frames"])
  tick(stack, 20, button=True)
  assert tick(stack, 21)["controller"]["armed"]  # 0.4.1: on release


@pytest.mark.parametrize("src,addr", [(128, 0x248), (130, 0x248), (192, 0x250)])
def test_other_echoes_do_not_cancel(src, addr):
  stack = Stack()
  arm(stack)
  row = stack.tick(synthetic_inputs(10) + [CanData(addr, bytes(4), src)], 1_100_000_000, target_override=.05)
  assert row["controller"]["armed"] and row["controller"]["panda_tx_rejections_seen"] == 0


@pytest.mark.parametrize("echo_first", [False, True])
def test_rejection_dominates_button_in_same_batch(echo_first):
  stack = Stack()
  arm(stack)
  rejected = CanData(0x248, bytes.fromhex("00140014"), 194)
  frames = synthetic_inputs(10, button=True)
  frames = [rejected] + frames if echo_first else frames + [rejected]
  row = stack.tick(frames, 1_100_000_000, target_override=.05)
  assert not row["controller"]["armed"]


class EventNames:
  def __getattr__(self, name):
    return name


class EventSet:
  def __init__(self):
    self.names = set()

  def add(self, name):
    self.names.add(name)

  def remove(self, name):
    self.names.discard(name)


@pytest.mark.parametrize("hg,longitudinal,overrides", [(True, False, False), (True, True, True), (False, False, True)])
def test_actual_common_events_keep_gas_truth_and_faults(hg, longitudinal, overrides):
  scope = {"Events": EventSet, "EventName": EventNames(), "ButtonType": structs.CarState.ButtonEvent.Type,
           "GearShifter": structs.CarState.GearShifter, "MAX_CTRL_SPEED": 55., "DT_CTRL": .01}
  cls = class_from_source("host/selfdrive/car/car_specific.py", "CarSpecificEvents", scope)
  cp = structs.CarParams()
  cp.carFingerprint = "HYUNDAI_AZERA_HG_LATERAL_BETA" if hg else "OTHER"
  cp.openpilotLongitudinalControl = longitudinal
  cp.minEnableSpeed, cp.minSteerSpeed = 55 / 3.6, 51 / 3.6
  cs, prev = structs.CarState(), structs.CarState()
  cs.gasPressed = True
  cs.vEgo = 60 / 3.6
  cs.gearShifter = structs.CarState.GearShifter.drive
  cs.cruiseState.available = True
  cs.steerFaultPermanent, cs.vehicleSensorsInvalid, cs.doorOpen = True, True, True
  cs.brakePressed, cs.standstill = True, True
  events = cls(cp).update(cs, prev, structs.CarControl()).names
  assert ("gasPressedOverride" in events) is overrides
  assert cs.gasPressed
  assert {"steerUnavailable", "vehicleSensorsInvalid", "doorOpen", "preEnableStandstill"}.issubset(events)


def test_mads_selection_and_transport_paths_remain_identical_to_installed_version():
  old = json.loads((ROOT / "previous_manifest.json").read_text())
  new = json.loads((ROOT / "manifest.json").read_text())
  import hashlib
  for path in ("sunnypilot/mads/mads.py", "selfdrive/car/card.py"):
    before = next(e for e in old["files"] if e["path"] == path)
    after = next(e for e in new["files"] if e["path"] == path)
    assert before == after
    assert hashlib.sha256((ROOT / "payload" / path).read_bytes()).hexdigest() == before["after_sha256"]


# -0.0072 km/h = -0.002 m/s, the filtered vEgo recorded for a stopped car (0.3.12).
@pytest.mark.parametrize('speed', [-0.0072, 0, .5, 1, 30, 44.9, 50])
def test_zero_speed_params_events_and_controlsd_agree(speed):
  import textwrap
  stack = Stack()
  cp = stack.ci.CP
  assert cp.minEnableSpeed < 0 and cp.minSteerSpeed < 0 and cp.steerAtStandstill
  scope = {"Events": EventSet, "EventName": EventNames(), "ButtonType": structs.CarState.ButtonEvent.Type,
           "GearShifter": structs.CarState.GearShifter, "MAX_CTRL_SPEED": 55., "DT_CTRL": .01}
  cls = class_from_source("host/selfdrive/car/car_specific.py", "CarSpecificEvents", scope)
  cs, previous = structs.CarState(), structs.CarState()
  cs.vEgo = speed/3.6
  cs.standstill = speed == 0
  cs.brakePressed = True
  cs.gearShifter = structs.CarState.GearShifter.drive
  events = cls(cp).update(cs, previous, structs.CarControl()).names
  assert not {'belowEngageSpeed','belowSteerSpeed','preEnableStandstill'} & events
  source = (ROOT/'host/selfdrive/controls/controlsd.py').read_text()
  start = source.index('    standstill = abs(CS.vEgo)')
  end = source.index('    # Get which state', start)
  scope = {'CS': cs, 'self': SimpleNamespace(CP=cp)}
  exec(textwrap.dedent(source[start:end]), scope)
  assert not scope['standstill'] or cp.steerAtStandstill


def test_v0311_zero_thresholds_flagged_a_stopped_car_and_v0312_does_not():
  # Reproduces the stop-time "Steer Unavailable" event with the v0.3.11 values
  # through the real car_specific.py, then shows the 0.3.12 values clear it.
  stack = Stack()
  scope = {"Events": EventSet, "EventName": EventNames(), "ButtonType": structs.CarState.ButtonEvent.Type,
           "GearShifter": structs.CarState.GearShifter, "MAX_CTRL_SPEED": 55., "DT_CTRL": .01}
  cls = class_from_source("host/selfdrive/car/car_specific.py", "CarSpecificEvents", scope)
  cs = structs.CarState()
  cs.vEgo, cs.standstill, cs.brakePressed = -0.002, True, True
  cs.gearShifter = structs.CarState.GearShifter.drive
  old = stack.ci.CP.copy()
  old.minEnableSpeed = old.minSteerSpeed = 0.
  assert {'belowEngageSpeed', 'belowSteerSpeed'} <= cls(old).update(cs, structs.CarState(), structs.CarControl()).names
  new = stack.ci.CP
  assert not {'belowEngageSpeed', 'belowSteerSpeed'} & cls(new).update(cs, structs.CarState(), structs.CarControl()).names
