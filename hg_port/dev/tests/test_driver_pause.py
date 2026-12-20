"""Actual HG Python controller/PID + compiled Panda policy transition checks.

Inputs/clocks are explicit synthetic protocol stimuli, not a physical MDPS.
"""
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest
import build_safety
from bench_stack import Stack, synthetic_inputs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai_hg.hg_controller import pack_request
from tests.test_beta import arm, tick

ROOT = Path(__file__).resolve().parents[1]


def all_accepted(rows):
  assert all(f['c_safety_accepted'] for row in rows for f in row['frames'])


def test_braking_continues_lateral_and_keeps_true_brake_state():
  s = Stack()
  arm(s)
  rows = [tick(s, i, brake=True) for i in range(10, 100)]
  assert s.ci.CS.out.brakePressed
  assert not s.ci.CS.out.vehicleSensorsInvalid
  assert all(r['c_controls_allowed'] and r['controller']['armed'] for r in rows)
  assert all(r['controller']['applied_counts'] > 0 for r in rows)
  all_accepted(rows)


@pytest.mark.parametrize('sign', [-1, 1])
def test_150_pauses_holds_enable_resets_pid_and_resumes_gradually(sign):
  s = Stack()
  arm(s)
  # 0.3.15: profile B (default) saturates on the default curve; a gentler one lets the integrator build.
  for i in range(10, 80):
    s.tick(synthetic_inputs(i), 1_000_000_000 + i*10_000_000, desired_curvature=-0.0004)
  assert s.lateral.pid.i != 0
  rows = [tick(s, i, driver=150*sign) for i in range(80, 180)]
  assert s.lateral.pid.i == 0
  assert s.ci.CS.out.steeringPressed and s.ci.CS.out.steeringTorque == 150*sign
  assert all(r['c_controls_allowed'] and r['controller']['armed'] for r in rows)
  assert all(r['controller']['reason'] == 'driver_pause' for r in rows)
  assert all(r['controller']['applied_counts'] == 0 for r in rows)
  assert all(r['controller']['request_active'] for r in rows)
  # Returning to 100..149 does not restart steering.
  rows += [tick(s, i, driver=100*sign) for i in range(180, 190)]
  assert s.ci.CS.hg.driver_paused
  # Require the whole 300 ms below 100, even when the input remains nonzero.
  rows += [tick(s, i, driver=99*sign) for i in range(190, 220)]
  assert s.ci.CS.hg.driver_paused and s.ci.CS.hg.last_torque == 0
  resumed = tick(s, 220, driver=99*sign)
  assert not resumed['controller']['driver_paused']
  assert resumed['controller']['armed'] and resumed['c_controls_allowed']
  assert 0 < abs(resumed['controller']['applied_counts']) <= 5  # STEER_DELTA_UP 0.3.15
  rows.append(resumed)
  all_accepted(rows)


def test_149_does_not_pause_and_unstable_release_restarts_dwell():
  s = Stack()
  arm(s)
  assert not tick(s, 10, driver=149)['controller']['driver_paused']
  tick(s, 11, driver=150)
  for i in range(12, 41):
    tick(s, i, driver=99)
  tick(s, 41, driver=100)
  for i in range(42, 72):
    assert tick(s, i, driver=99)['controller']['driver_paused']
  assert not tick(s, 72, driver=99)['controller']['driver_paused']


@pytest.mark.parametrize('condition', [{'button': True}, {'door': True}, {'belt': True},
                                    {'mdps_fault': True}, {'gear': 7}])
def test_real_cancel_during_driver_pause_never_auto_resumes(condition):
  s = Stack()
  arm(s)
  tick(s, 10, driver=150)
  row = tick(s, 11, driver=150, **condition)
  if 'button' in condition:
    # 0.4.1: the LKAS button acts on release, one frame after the press
    row = tick(s, 12, driver=150)
  assert not row['controller']['armed'] and row['controller']['applied_counts'] == 0
  for i in range(13, 80):
    row = tick(s, i)
    assert not row['controller']['armed'] and not row['c_controls_allowed']
  all_accepted([row])


def test_loss_of_controls_enable_while_paused_cancels():
  s = Stack()
  arm(s)
  tick(s, 10, driver=150)
  row = s.tick(synthetic_inputs(11, driver=150), 1_110_000_000, force_inactive=True)
  assert not row['controller']['armed'] and row['controller']['applied_counts'] == 0
  # Wire shutdown is active-zero followed by inactive-zero, not auto-rearm.
  row = tick(s, 12)
  assert not row['c_controls_allowed']


def test_pause_release_waits_for_controlsd_enable_without_unlatching():
  s = Stack()
  arm(s)
  tick(s, 10, driver=150)
  for i in range(11, 42):
    # Feed real RX and carState, but independently model a one-cycle-delayed
    # controlsd latActive at the end of the release dwell.
    s.safety.lib.set_timer(1_000_000 + i*10_000)
    frames = synthetic_inputs(i)
    for f in frames:
      s.safety.lib.safety_rx_hook(s.safety.packet(f.address, f.dat, f.src))
    s.ci.update([(1_000_000_000+i*10_000_000, frames)])
    sends = s.ci.CS.hg.step(200, False, 1_000_000+i*10_000, controls_enabled=True)
    assert s.ci.CS.hg.armed and s.ci.CS.hg.last_torque == 0
    assert all(s.safety.lib.safety_tx_hook(s.safety.packet(f.address, f.data, f.bus)) for f in sends)
  assert not s.ci.CS.hg.driver_paused
  row = tick(s, 42)
  assert row['controller']['armed'] and 0 < row['controller']['applied_counts'] <= 5  # STEER_DELTA_UP 0.3.15
  all_accepted([row])


@pytest.mark.parametrize('brake', [False, True])
def test_explicit_lkas_enable_with_driver_override_starts_at_zero(brake):
  s = Stack()
  rows = [tick(s, i, driver=150, brake=brake, button=i==5) for i in range(20)]
  assert rows[-1]['controller']['armed'] and rows[-1]['c_controls_allowed']
  assert all(r['controller']['applied_counts'] == 0 for r in rows)
  all_accepted(rows)


@pytest.mark.parametrize('disagree', [False, True])
def test_async_brake_edges_tolerated_but_persistent_disagreement_cancels(disagree):
  s = Stack()
  arm(s)
  rows = []
  for i in range(10, 40):  # 0.3.17: a 200 ms window (was 50 ms), so 300 ms of disagreement
    frames = synthetic_inputs(i, brake=True)
    if disagree or i < 13:
      frames = [CanData(f.address, bytes(8) if f.address == 0x430 else f.dat, f.src) for f in frames]
    rows.append(s.tick(frames, 1_000_000_000+i*10_000_000, desired_curvature=-0.002))
  assert rows[-1]['controller']['armed'] is (not disagree)
  assert rows[-1]['c_controls_allowed'] is (not disagree)
  assert s.ci.CS.out.brakePressed
  all_accepted(rows)


@pytest.fixture
def native_pause(monkeypatch):
  monkeypatch.setattr(build_safety, 'WRAPPER', build_safety.WRAPPER + '''
bool test_brake_truth(void) { return brake_pressed; }
bool test_driver_pause(void) { return hg_driver_paused; }
void generic_brake_case(unsigned int mode, unsigned int param) {
  set_safety_hooks(mode, param); controls_allowed = true;
  vehicle_moving = true; brake_pressed = true; brake_pressed_prev = false;
  generic_rx_checks();
}
''')
  s = Stack()
  s.safety.ffi.cdef('bool test_brake_truth(void); bool test_driver_pause(void); void generic_brake_case(unsigned int, unsigned int);')
  arm(s)
  return s


def test_generic_brake_exemption_is_only_hg_384(native_pause):
  s = native_pause.safety
  for mode, param, allowed in [(35,20864,True), (35,12672,False), (35,4480,False), (35,384,False), (35,200,False), (8,0,False), (17,0,False)]:
    s.lib.generic_brake_case(mode,param)
    assert bool(s.lib.get_controls_allowed()) is allowed
    assert s.lib.test_brake_truth()


def test_native_driver_release_has_its_own_dwell_and_hysteresis(native_pause):
  s = native_pause
  tick(s,10,driver=150)
  for i in range(11,30):
    tick(s,i,driver=99)
    assert s.safety.lib.test_driver_pause()
  tick(s,30,driver=100)
  for i in range(31,51):
    tick(s,i,driver=99)
    assert s.safety.lib.test_driver_pause()
  tick(s,51,driver=99)
  assert not s.safety.lib.test_driver_pause()
  assert s.ci.CS.hg.driver_paused  # the host's 300 ms dwell is deliberately longer


@pytest.mark.parametrize('zero_first', [False, True])
def test_native_pause_requires_zero_within_50ms_and_never_restarts_nonzero_after_zero(native_pause, zero_first):
  s = native_pause
  safety, h = s.safety, s.ci.CS.hg
  sequence = h.sequence
  # Intentionally hold the host at its prior request to test the independent
  # native response bound. All inputs remain fresh, valid and counter-correct.
  for i in range(10, 16):
    now = 1_000_000 + i*10_000
    safety.lib.set_timer(now)
    for f in synthetic_inputs(i, driver=150):
      safety.lib.safety_rx_hook(safety.packet(f.address, f.dat, f.src))
    torque = 0 if zero_first and i == 10 else (4 if zero_first else 16)
    data = pack_request(bytes.fromhex('00040004'), torque, True, sequence)
    accepted = bool(safety.lib.safety_tx_hook(safety.packet(0x248,data,2)))
    sequence = (sequence+1)&15
    if (zero_first and i == 11) or (not zero_first and i == 15):
      assert not accepted and not safety.lib.get_controls_allowed()
      break
    assert accepted and safety.lib.get_controls_allowed()


@pytest.mark.parametrize('hg,longitudinal,gas,regen,expected', [
  (True,False,False,False,False), (False,False,False,False,True),
  (True,True,False,False,True), (True,False,True,False,True),
  (True,False,False,True,True)])
def test_actual_selfdrived_brake_branch_preserves_other_pedal_events(hg, longitudinal, gas, regen, expected):
  tree = ast.parse((ROOT/'host/selfdrive/selfdrived/selfdrived.py').read_text())
  function = next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='update_events')
  block = next(n.body for n in ast.walk(function) if isinstance(n,ast.If) and
               any(isinstance(x,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='hg_brake_continue' for t in x.targets) for x in n.body))
  start = next(i for i,n in enumerate(block) if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='hg_brake_continue' for t in n.targets))
  events = []
  scope = {'self': SimpleNamespace(CP=SimpleNamespace(carFingerprint='HYUNDAI_AZERA_HG_LATERAL_BETA' if hg else 'OTHER',
                         openpilotLongitudinalControl=longitudinal),
              CS_prev=SimpleNamespace(gasPressed=False,brakePressed=False,regenBraking=False),
              disengage_on_accelerator=True,events=SimpleNamespace(add=events.append)),
           'CS':SimpleNamespace(gasPressed=gas,brakePressed=True,standstill=False,regenBraking=regen),
           'EventName':SimpleNamespace(pedalPressed='pedalPressed')}
  module=ast.Module(body=block[start:start+2],type_ignores=[])
  exec(compile(ast.fix_missing_locations(module),'<actual selfdrived branch>','exec'),scope)
  assert bool(events) is expected and scope['CS'].brakePressed
