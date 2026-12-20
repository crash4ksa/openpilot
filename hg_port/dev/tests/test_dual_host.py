"""Dual SPAS + LKAS host (0.4.0) through the real interface, PID, coordinator
and native C safety. The MDPS here is an idealised stand-in, not a model of
the car: its SPAS state follows the last 0x390 request, the wheel follows an
active SPAS angle, and 0x250 / 0x392 appear only after it has seen 0x248 /
0x390 (the owner's bench result: auto variant coding)."""
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "opendbc_repo"))
from bench_stack import Stack, synthetic_inputs  # noqa: E402
from opendbc.car.hyundai_hg import dual_config as dcfg  # noqa: E402
from opendbc.car.hyundai_hg.dual_controller import LKAS, SPAS  # noqa: E402


class Mdps:
  def __init__(self, seen_248=False, seen_390=False, decay7=None):
    self.seen_248, self.seen_390 = seen_248, seen_390
    self.state, self.angle, self.toi = 2, 0., False
    self.toi_clear_at = None
    self.decay7, self.sevens = decay7, 0  # decay7: after this many 7 requests the MDPS shows 2
    self.quiet_250 = False                # stop publishing 0x250 (as after a few SPAS-only cycles)

  def command(self, frames, now_us):
    for f in frames:
      if f["bus"] != 2:
        continue
      data = bytes.fromhex(f["data"])
      if f["id"] == 0x248 and f["c_safety_accepted"]:
        self.seen_248 = True
        if self.toi_clear_at is None and self.toi:
          self.toi_clear_at = now_us + 200_000
      elif f["id"] == 0x390 and f["c_safety_accepted"]:
        self.seen_390 = True
        self.sevens = self.sevens + 1 if data[0] == 7 else 0
        self.state = 2 if (self.decay7 is not None and self.sevens > self.decay7) else data[0]
        if self.state == 5:
          self.angle = int.from_bytes(data[1:3], "little", signed=True) / 10
    if self.toi_clear_at is not None and now_us >= self.toi_clear_at:
      self.toi, self.toi_clear_at = False, None


class Drive:
  def __init__(self, mdps=None, angle_offset=0.):
    self.stack = Stack(spas=True)
    self.hg = self.stack.ci.CS.hg
    self.mdps = mdps or Mdps()
    self.i, self.rows, self.angle_offset = 0, [], angle_offset

  def tick(self, speed, button=False, driver=0, spas_driver=0, angle=None, curvature=0.):
    now_ns = 1_000_000_000 + self.i * 10_000_000
    m = self.mdps
    wheel = m.angle + self.angle_offset if angle is None else angle
    frames = synthetic_inputs(self.i, speed_kph=speed, angle_deg=wheel, driver=driver, button=button,
                              spas_state=m.state if m.seen_390 else None, spas_driver=spas_driver,
                              toi_unavail=m.toi, lkas_feedback=m.seen_248 and not m.quiet_250)
    row = self.stack.tick(frames, now_ns, desired_curvature=curvature)
    row["mode"], row["phase"], row["armed"] = self.hg.mode, self.hg.phase, self.hg.armed
    row["ids"] = [f["id"] for f in row["frames"]]
    m.command(row["frames"], now_ns // 1000)
    self.rows.append(row)
    self.i += 1
    return row

  def run(self, speeds, **kw):
    return [self.tick(v, **kw) for v in speeds]

  def press(self, speed):
    self.tick(speed, button=True)
    return self.tick(speed)


def ramp(a, b, seconds):
  n = int(seconds * 100)
  return [a + (b - a) * k / n for k in range(n)]


def all_accepted(rows):
  bad = [(k, f) for k, r in enumerate(rows) for f in r["frames"] if not f["c_safety_accepted"]]
  assert not bad, bad[:5]


def test_wake_then_spas_at_standstill_and_both_feedbacks_appear():
  d = Drive()
  rows = d.run([0.] * 250)
  all_accepted(rows)
  first_248 = next(k for k, r in enumerate(rows) if 0x248 in r["ids"])
  first_390 = next(k for k, r in enumerate(rows) if 0x390 in r["ids"])
  assert first_390 - first_248 >= dcfg.WAKE_US // 10_000          # 1 s of neutral 0x248 first
  assert d.mdps.seen_248 and d.mdps.seen_390 and d.hg.mode == SPAS
  assert not any(0x248 in r["ids"] and 0x390 in r["ids"] for r in rows)
  assert all(0x4F4 not in r["ids"] or r["mode"] == SPAS for r in rows)


def test_no_arming_until_both_feedbacks_are_fresh():
  d = Drive()
  d.run([0.] * 120)                       # 0x392 not seen yet
  row = d.press(0.)
  assert not row["armed"] and not row["c_controls_allowed"]
  assert d.hg.reason.startswith("mdps_feedback_missing") or d.hg.reason == "spas_feedback_not_resting"


def full_drive(mdps=None, curvature=0.):
  d = Drive(mdps)
  d.run([0.] * 250)
  row = d.press(0.)
  assert row["armed"] and row["c_controls_allowed"] and d.hg.mode == SPAS
  armed_at = d.i
  d.run([0.] * 150, curvature=curvature)
  d.run(ramp(0., 60., 10.), curvature=curvature)
  d.run([60.] * 200, curvature=curvature)
  d.run(ramp(60., 0., 10.), curvature=curvature)
  d.run([0.] * 200, curvature=curvature)
  return d, armed_at


@pytest.mark.parametrize("seen", [False, True])
def test_full_drive_0_60_0_stays_engaged_across_both_switches(seen):
  d, armed_at = full_drive(Mdps(seen, seen))
  rows = d.rows
  all_accepted(rows)
  after = rows[armed_at:]
  assert all(r["armed"] and r["c_controls_allowed"] for r in after), \
    next((k, r["controller"]["reason"]) for k, r in enumerate(after) if not r["armed"])
  assert d.hg.switches["spas_to_lkas"] == 1 and d.hg.switches["lkas_to_spas"] == 1
  assert d.hg.handover_aborts == 0
  modes = [r["mode"] for r in after]
  up = modes.index(LKAS)
  down = len(modes) - modes[::-1].index(LKAS)
  assert 44. <= after[up]["speed_kph"] <= 50.            # SPAS -> LKAS from 46
  assert 36. <= after[down]["speed_kph"] < 40.           # LKAS -> SPAS under 40
  assert not any(0x248 in r["ids"] and 0x390 in r["ids"] for r in rows)
  # steering resumed in each protocol after its switch
  assert any(r["controller"]["request_active"] and r["mode"] == LKAS for r in after[up:down])
  assert after[-1]["controller"]["request_active"] and after[-1]["mode"] == SPAS


def test_lkas_starts_after_the_settle_and_the_handshake_after_the_wait():
  d, armed_at = full_drive()
  rows = d.rows[armed_at:]
  up = next(k for k, r in enumerate(rows) if r["mode"] == LKAS)
  first_request = next(k for k, r in enumerate(rows[up:]) if r["controller"]["request_bit"])
  assert first_request * 10_000 >= dcfg.LKAS_HANDOVER_SETTLE_US
  back = next(k for k in range(len(rows) - 1, 0, -1) if rows[k - 1]["mode"] == LKAS and rows[k]["mode"] == SPAS)
  states = [bytes.fromhex(f["data"])[0] for r in rows[back:] for f in r["frames"] if f["id"] == 0x390]
  first3 = states.index(3)
  assert set(states[:first3]) <= {2, 7} and first3 * 20_000 >= dcfg.SPAS_HANDOVER_WAIT_US - 20_000


def curvature_for(d, wheel_deg, speed_kph):
  """controlsd curvature whose PID setpoint is this wheel angle (LatControlPID)."""
  import math
  return -d.stack.vm.calc_curvature(math.radians(wheel_deg), max(speed_kph, .1) / 3.6, 0.)


def test_no_switch_away_from_straight():
  d = Drive()
  d.run([0.] * 250)
  d.press(0.)
  d.run([0.] * 150)
  for v in ramp(0., 60., 10.):                          # SPAS steers a 20-degree curve the whole way
    d.tick(v, curvature=curvature_for(d, 20., v))
  assert abs(d.hg.measured_angle() - 20.) < 1.
  assert d.hg.mode == SPAS and d.hg.armed and d.hg.switches["spas_to_lkas"] == 0
  d.run([60.] * 300)                                    # straight again: SPAS unwinds, then LKAS
  assert d.hg.mode == LKAS and d.hg.armed and d.hg.switches["spas_to_lkas"] == 1
  all_accepted(d.rows)


def test_no_lkas_to_spas_during_a_driver_override():
  d = Drive()
  d.run([0.] * 250)
  d.press(0.)
  d.run([0.] * 150)
  d.run(ramp(0., 60., 10.))
  d.run([60.] * 100)
  assert d.hg.mode == LKAS
  d.run(ramp(60., 30., 5.), driver=300)               # hands on the wheel the whole way down
  assert d.hg.mode == LKAS and d.hg.armed
  d.run([30.] * 150)                                   # hands off: switch after the pause window
  assert d.hg.mode == SPAS and d.hg.armed
  all_accepted(d.rows)


def test_spas_override_uses_request_2_and_resumes(monkeypatch, tmp_path):
  # 0.4.2: following the hand is the default (tests/test_v042.py); the v0.4.1
  # exit with request 2 stays available as "spas_override": "exit".
  import json
  from opendbc.car.hyundai_hg import selection
  path = tmp_path / "selection.json"
  path.write_text(json.dumps({"enabled": True, "spas_override": "exit"}))
  monkeypatch.setattr(selection, "selection_path", lambda: path)
  d = Drive()
  d.run([0.] * 250)
  d.press(0.)
  d.run([0.] * 150)
  assert d.hg.last_active
  rows = d.run([10.] * 30, spas_driver=200)
  states = [bytes.fromhex(f["data"])[0] for r in rows for f in r["frames"] if f["id"] == 0x390]
  assert 2 in states and 7 not in states and 3 not in states[states.index(2):]
  assert d.hg.armed and d.hg.driver_paused
  rows = d.run([10.] * 150)
  assert d.hg.armed and d.hg.last_active and not d.hg.driver_paused
  all_accepted(d.rows)


def test_lkas_waits_for_toi_unavailable_to_clear_after_the_switch():
  m = Mdps(True, True)
  d = Drive(m)
  d.run([0.] * 250)
  d.press(0.)
  d.run([0.] * 150)
  m.toi = True                                         # set while SPAS steers; clears 200 ms after 0x248
  d.run(ramp(0., 60., 10.))
  d.run([60.] * 100)
  assert d.hg.mode == LKAS and d.hg.armed and d.hg.last_active
  all_accepted(d.rows)


def test_toi_unavailable_that_never_clears_ends_the_session_cleanly():
  m = Mdps(True, True)
  d = Drive(m)
  d.run([0.] * 250)
  d.press(0.)
  d.run([0.] * 150)
  m.toi, m.toi_clear_at = True, 10 ** 15
  d.run(ramp(0., 60., 10.))
  assert not d.hg.armed and d.hg.reason in ("arm_wait_timeout", "lkas_unavailable")
  all_accepted(d.rows)


def test_button_cancel_in_each_protocol():
  d = Drive()
  d.run([0.] * 250)
  d.press(0.)
  d.run([0.] * 150)
  d.press(0.)
  assert not d.hg.armed and not d.rows[-1]["c_controls_allowed"]
  d.run([0.] * 100)
  d.press(0.)
  d.run(ramp(0., 60., 10.))
  d.run([60.] * 100)
  assert d.hg.mode == LKAS and d.hg.armed
  d.press(60.)
  d.run([60.] * 10)
  assert not d.hg.armed and not d.rows[-1]["c_controls_allowed"]
  all_accepted(d.rows)


def test_idle_protocol_follows_speed_with_hysteresis():
  d = Drive()
  d.run([0.] * 250)
  assert d.hg.mode == SPAS
  d.run(ramp(0., 45.5, 5.))
  assert d.hg.mode == SPAS
  d.run([46.] * 5)
  assert d.hg.mode == LKAS
  d.run(ramp(46., 40.5, 3.))
  assert d.hg.mode == LKAS
  d.run([39.] * 5)
  assert d.hg.mode == SPAS
  all_accepted(d.rows)


def test_lkas_only_regression_stack_never_sends_spas():
  s = Stack()
  for i in range(300):
    row = s.tick(synthetic_inputs(i, speed_kph=10., button=i == 50), 1_000_000_000 + i * 10_000_000)
    assert all(f["id"] in (0x248, 0x3A0) for f in row["frames"])


def test_both_feedbacks_required_to_arm_and_to_stay_armed():
  m = Mdps()
  d = Drive(m)
  d.run([0.] * 250)
  m.quiet_250 = True                                   # the Panda would drop steering after 1 s of this
  d.run([0.] * 100)
  row = d.press(0.)
  assert not row["armed"] and d.hg.reason == "mdps_feedback_missing_0x250"
  m.quiet_250 = False
  d.run([0.] * 20)
  d.press(0.)
  d.run([0.] * 150)
  assert d.hg.armed and d.hg.last_active
  m.quiet_250 = True
  d.run([0.] * 100)
  assert not d.hg.armed and d.hg.reason == "mdps_feedback_missing_0x250"
  all_accepted(d.rows)


def test_lkas_to_spas_when_the_mdps_rests_in_7_then_shows_2():
  d, armed_at = full_drive(Mdps(decay7=3))
  all_accepted(d.rows)
  assert all(r["armed"] and r["c_controls_allowed"] for r in d.rows[armed_at:])
  assert d.hg.switches["lkas_to_spas"] == 1 and d.rows[-1]["controller"]["request_active"]
