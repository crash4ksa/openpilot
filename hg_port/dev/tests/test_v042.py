"""v0.4.2 (dual port): SPAS follows the driver's hand in state 5 instead of
exiting when the driver steers (no ~0.5 s hold, no new handshake)."""
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "opendbc_repo"))
from opendbc.car.hyundai_hg import selection, spas_config as scfg  # noqa: E402
from opendbc.car.hyundai_hg.dual_controller import SPAS  # noqa: E402
from opendbc.car.hyundai_hg.spas_controller import Controller  # noqa: E402
from tests.test_bus_topology import hardware_forward_idle  # noqa: E402,F401  (fixture)
from tests.test_dual_firmware import Dual, armed_spas  # noqa: E402
from tests.test_dual_host import Drive, all_accepted  # noqa: E402
from tests.test_v0314 import clu_to_mdps, ems_to_mdps  # noqa: E402

HEADER = (ROOT / "opendbc_repo/opendbc/safety/modes/hyundai_hg.h").read_text()


def define(name):
  import re
  return int(re.search(rf"#define {name} (\d+)", HEADER).group(1))


# --- Panda -----------------------------------------------------------------------
def steering(speed=10.):
  d = armed_spas(speed)
  d.spas_handshake()
  return d


def start_pause(d, torque=300):
  d.spas_driver = torque
  d.rx(); d.rx()                                            # the pause is confirmed on 0x392


@pytest.mark.parametrize("sign", [1, -1])
def test_follow_frames_track_the_hand_and_stay_armed(sign):
  d = steering()
  start_pause(d, 300 * sign)
  for k in range(40):                                       # the hand turns the wheel 0.8 s
    d.angle += 1.5 * sign
    assert d.tick390(5, angle=d.angle + 4.5 * sign) and d.allowed, k
  assert d.lib.hg_host_test_spas_mode() and d.allowed


@pytest.mark.parametrize("offset,torque,ok", [
  (0.5, 0, True), (-0.5, 0, True),                          # hold band: either way, even without torque
  (2.0, 0, False),                                          # no torque: no lead
  (9.9, 300, True), (10.1, 300, False),                     # still wheel: lead up to 10 deg with the torque (0.4.3)
  (-2.0, 300, False),                                       # against the torque: never
  (2.0, -300, False), (-4.9, -300, True),
])
def test_follow_band(offset, torque, ok):
  d = steering()
  start_pause(d, torque or 300)
  for _ in range(3):
    d.rx()                                                  # the 5-frame window holds only this torque
  assert d.tick390(5, angle=d.angle) and d.allowed          # first follow frame (ends the pause grace)
  if not torque:
    # hand off: after 5 frames the window holds no torque, but the pause still
    # holds (it ends 200 ms under 100)
    d.spas_driver = 0
    for _ in range(5):
      d.rx()
  assert d.tick390(5, angle=d.angle + offset) is ok and d.allowed is ok


def test_without_a_pause_the_envelope_and_slew_rules_apply():
  d = steering(speed=40.)
  ahead = 3.0                                                # inside the hold band? no: no pause, no hand
  for _ in range(3):
    d.angle += 3.
    assert not d.tick390(5, angle=d.angle + ahead) or d.allowed
  d = steering(speed=40.)
  d.angle = 20.                                              # the wheel jumps (no hand): a command there is a 20 deg step
  d.rx(); d.rx()
  assert not d.tick390(5, angle=20.) and not d.allowed


def test_steering_resumes_from_the_hand_without_a_handshake():
  d = steering()
  start_pause(d, 300)
  for _ in range(20):
    d.angle += 1.
    assert d.tick390(5, angle=d.angle + 2.)
  d.spas_driver = 0
  for _ in range(15):                                         # Panda pause ends 200 ms under 100
    assert d.tick390(5, angle=d.angle) and d.allowed
  for k in range(30):                                         # ordinary steering again, from there
    assert d.tick390(5, angle=d.angle - 0.1 * k) and d.allowed


def test_request_2_exit_still_accepted():
  d = steering()
  start_pause(d, 300)
  assert d.tick390(2) and d.allowed


def test_follow_needs_the_mdps_in_5():
  d = steering()
  start_pause(d, 300)
  d.fb = 7                                                    # the MDPS left 5 by itself
  d.rx()
  assert not d.tick390(5, angle=d.angle) and not d.allowed


def test_follow_keeps_1_kmh_for_the_mdps(hardware_forward_idle):  # noqa: F811
  d = Dual(hardware_forward_idle, speed=30.)
  d.to_spas_idle()
  d.rx(button=True)
  assert d.tx390(2)
  d.rx()
  d.rx()
  d.spas_handshake()
  assert ems_to_mdps(d.s, 30) == 1
  start_pause(d, 300)
  for _ in range(10):
    d.angle += 1.
    assert d.tick390(5, angle=d.angle + 2.) and d.allowed
    assert ems_to_mdps(d.s, 30) == 1 and clu_to_mdps(d.s, 30) == 2


def test_panda_band_contains_the_host_band():
  assert (define("SP_FOLLOW_HOLD"), define("SP_FOLLOW_LEAD"), define("SP_FOLLOW_MIN_SUM4")) == (5, 100, 160)
  assert (define("SP_FOLLOW_TRAVEL_NUM"), define("SP_FOLLOW_TRAVEL_DEN"), define("SP_FOLLOW_LEAD_MAX")) == (5, 2, 900)
  # host: torque part <= 6 deg and 1.2 x the travel; Panda: 10 deg + 2.5 x the travel
  assert scfg.FOLLOW_TORQUE_LEAD < define("SP_FOLLOW_LEAD") and scfg.FOLLOW_MIN_SUM4 > define("SP_FOLLOW_MIN_SUM4")
  assert scfg.FOLLOW_RATE_NUM / scfg.FOLLOW_RATE_DEN * 2 <= define("SP_FOLLOW_TRAVEL_NUM") / define("SP_FOLLOW_TRAVEL_DEN")
  assert scfg.FOLLOW_LEAD_MAX < define("SP_FOLLOW_LEAD_MAX") and scfg.FOLLOW_WINDOW_US == 100_000
  # the host's lead passes the 0.5 deg hold band only well above the Panda's torque threshold
  first_lead_over_hold = scfg.FOLLOW_MIN_SUM4 + (define("SP_FOLLOW_HOLD") + 1) * scfg.FOLLOW_GAIN_DEN
  assert first_lead_over_hold >= define("SP_FOLLOW_MIN_SUM4") + 100
  assert scfg.FOLLOW_MAX_ANGLE < define("SP_MAX_ANGLE")


# --- comma side ------------------------------------------------------------------------
def engaged_spas(mdps=None, speed=10.):
  d = Drive(mdps)
  d.run([0.] * 250)
  d.press(0.)
  d.run([speed] * 150)
  assert d.hg.mode == SPAS and d.hg.last_active
  return d


def spas_frames(rows):
  return [bytes.fromhex(f["data"]) for r in rows for f in r["frames"] if f["id"] == 0x390]


@pytest.mark.parametrize("sign", [1, -1])
def test_host_follows_the_hand_in_state_5_and_resumes_at_once(sign):
  d = engaged_spas()
  wheel = d.hg.measured_angle()
  rows = []
  for k in range(60):                                         # 0.6 s of the hand turning at 100 deg/s
    wheel += 1. * sign
    rows.append(d.tick(10., angle=wheel, spas_driver=150 * sign))
  frames = spas_frames(rows)
  assert {f[0] for f in frames} == {5}                         # never left 5
  cmds = [int.from_bytes(f[1:3], "little", signed=True) / 10 for f in frames[10:]]
  assert all(rows[-1]["armed"] for _ in [0]) and d.hg.spas.following
  assert all(c * sign >= (wheel - 60 * sign) * sign for c in cmds)
  last = cmds[-1]
  assert 0 < (last - wheel) * sign <= scfg.FOLLOW_LEAD_MAX / 10 + 1.1   # leads with the hand
  d.mdps.angle = wheel
  rows = d.run([10.] * 80)                                     # hand off: the pause ends, steering resumes
  assert {f[0] for f in spas_frames(rows)} == {5}             # no 2, 3, 4: no handshake
  back = next(k for k, r in enumerate(rows) if r["controller"]["request_active"])
  assert back * 10 <= 600                                     # ~0.4 s release + still wheel, then steering
  assert d.hg.armed and d.hg.last_active
  all_accepted(d.rows)


def test_host_exit_mode_uses_request_2(monkeypatch, tmp_path):
  path = tmp_path / "selection.json"
  path.write_text(json.dumps({"enabled": True, "spas_override": "exit"}))
  monkeypatch.setattr(selection, "selection_path", lambda: path)
  assert selection.spas_override() == "exit" and not Controller().follow_override
  d = engaged_spas()
  assert not d.hg.spas.follow_override
  wheel = d.hg.measured_angle()
  rows = []
  for _ in range(30):
    wheel += 1.
    rows.append(d.tick(10., angle=wheel, spas_driver=150))
  assert 2 in {f[0] for f in spas_frames(rows)}
  all_accepted(d.rows)


def test_selection_default_is_follow(tmp_path):
  assert selection.spas_override(tmp_path / "none.json") == "follow"
  (tmp_path / "s.json").write_text(json.dumps({"spas_override": "follow"}))
  assert selection.spas_override(tmp_path / "s.json") == "follow"
  (tmp_path / "bad.json").write_text("{bad")
  assert selection.spas_override(tmp_path / "bad.json") == "follow"


def test_host_lead_follows_the_torque_and_has_a_dead_band():
  c = Controller()
  c.samples[(0, 0x2B0)] = (0, (100).to_bytes(2, "little", signed=True) + bytes([0, 7, 0]))   # 10.0 deg
  for s4, lead in ((240, 0), (240 + 10 * 10, 10), (240 + 10 * 100, 60), (-(240 + 10 * 20), -20)):
    c.driver_sum4 = s4
    assert c.follow_target() == 100 + lead, s4
  # 0.4.3: under the threshold, one fixed angle: the last command, at most 15 deg past the wheel
  for last, hold in ((12.0, 120), (40.0, 250), (-20.0, -50), (10.0, 100)):
    c.follow_hold, c.last_angle = None, last
    for s4 in (0, 239, -239, 100):
      c.driver_sum4 = s4
      assert c.follow_target() == hold, (last, s4)
  c.follow_hold = None
  # 0.4.3: plus 1.2 x the wheel's own travel toward the torque in the last 100 ms
  c.angle_history.extend([(0, 0), (50_000, 100), (100_000, 300)])          # +30 deg in 100 ms
  c.driver_sum4 = 340
  assert c.follow_target() == 100 + 10 + 360
  c.driver_sum4 = -340                                                      # torque against the motion: no motion part
  assert c.follow_target() == 100 - 10
  c.driver_sum4 = 240 + 10 * 100
  c.angle_history.extend([(150_000, 900)])                                  # +80 deg in 100 ms: capped at 60 deg
  assert c.follow_target() == 100 + scfg.FOLLOW_LEAD_MAX


def test_hg_enable_switches_the_override(tmp_path):
  """A scratch /data with the tool and the car files (as tests/test_v0318.py)."""
  import shutil
  from tests.test_v0318 import enable_tool
  data = tmp_path / "data"
  op = data / "openpilot"
  (op / "hg_port/tools").mkdir(parents=True)
  hg = op / "opendbc_repo/opendbc/car/hyundai_hg"
  hg.mkdir(parents=True)
  for name in ("hg_enable.py", "device_guard.py"):
    shutil.copy(ROOT.parent / "tools" / name, op / "hg_port/tools" / name)
  for name in ("selection.py", "beta_config.py"):
    shutil.copy(ROOT / "opendbc_repo/opendbc/car/hyundai_hg" / name, hg / name)
  record_path = data / "azera-hg-beta-state/selection.json"
  enable_tool(data, "--spas-override", "exit")
  record = json.loads(record_path.read_text())
  assert record["spas_override"] == "exit" and record["enabled"] is True
  assert selection.spas_override(record_path) == "exit"
  enable_tool(data, "--profile", "A")
  record = json.loads(record_path.read_text())
  assert record["spas_override"] == "exit" and record["gain_profile"] == "A"     # kept
  enable_tool(data, "--spas-override", "follow")
  assert selection.spas_override(record_path) == "follow"


@pytest.mark.parametrize("weak", [30, -30])
def test_weak_torque_gives_no_lead(weak):
  """Under the confirmed-torque threshold (|sum4| < 160) only the 0.5 deg hold band."""
  d = steering()
  start_pause(d, 300 if weak > 0 else -300)
  for _ in range(3):
    d.rx()
  assert d.tick390(5, angle=d.angle) and d.allowed
  d.spas_driver = weak                                         # sum4 = 4 x 30 = 120: hand resting, pause still on
  for _ in range(5):
    d.rx()
  sign = 1 if weak > 0 else -1
  assert d.tick390(5, angle=d.angle + 0.5 * sign) and d.allowed
  assert not d.tick390(5, angle=d.angle + 2.0 * sign) and not d.allowed


def test_moving_wheel_allows_a_longer_lead_only_while_it_moves():
  d = steering()
  start_pause(d, 300)
  for _ in range(3):
    d.rx()
  assert d.tick390(5, angle=d.angle) and d.allowed
  for _ in range(6):                                          # the hand turns the wheel at 300 deg/s
    d.angle += 3.
    d.rx()
    d.angle += 3.
    assert d.tick390(5, angle=d.angle + 9.) and d.allowed     # (still within 10 deg here)
  d.angle += 3.
  d.rx()
  d.angle += 3.
  assert d.tick390(5, angle=d.angle + 40.) and d.allowed      # 30 deg in 100 ms: up to 10 + 75 deg
  for _ in range(12):                                         # the wheel stops; 100 ms later only 10 deg
    d.rx()
  assert not d.tick390(5, angle=d.angle + 20.) and not d.allowed


class HandAndMdps:
  """A stiff MDPS that chases the (90 ms old) command, a hand that holds the
  wheel back when the command lags and twists the torsion bar in proportion."""

  def __init__(self, d, hand_rate=300., lag_ms=90, k_counts=60., mdps_rate=600.):
    self.d, self.hand_rate, self.lag, self.k, self.mdps_rate = d, hand_rate, lag_ms // 10, k_counts, mdps_rate
    self.wheel = self.hand = d.hg.measured_angle()
    self.commands = [self.wheel] * (self.lag + 1)

  def tick(self, speed=10., hand_on=True, hand_target=None):
    if hand_on and hand_target is not None:
      step = self.hand_rate / 100
      self.hand = min(hand_target, self.hand + step) if hand_target > self.hand else max(hand_target, self.hand - step)
    counts = int(max(-400, min(400, self.k * (self.hand - self.wheel)))) if hand_on else 0
    row = self.d.tick(speed, angle=self.wheel, spas_driver=counts)
    sent = [f for f in row["frames"] if f["id"] == 0x390 and f["c_safety_accepted"]]
    if sent:
      data = bytes.fromhex(sent[-1]["data"])
      self.commands.append(int.from_bytes(data[1:3], "little", signed=True) / 10 if data[0] == 5 else self.wheel)
    else:
      self.commands.append(self.commands[-1])
    goal = self.commands[-1 - self.lag]                       # what the MDPS is chasing now
    if hand_on:                                               # the wheel can't pass the hand
      goal = min(goal, self.hand) if self.hand >= self.wheel else max(goal, self.hand)
    step = self.mdps_rate / 100
    self.wheel = min(goal, self.wheel + step) if goal > self.wheel else max(goal, self.wheel - step)
    return row


def test_a_300_deg_per_s_hand_is_followed_at_hand_speed():
  d = engaged_spas()
  sim = HandAndMdps(d)
  start = sim.wheel
  times = {}
  for k in range(150):
    sim.tick(hand_target=start + 180.)
    for mark in (90., 150.):
      if mark not in times and sim.wheel - start >= mark:
        times[mark] = k * 10
  assert times.get(150.) is not None and times[150.] <= 800, times   # the hand alone needs 500 ms
  assert d.hg.armed and d.hg.spas.follow_frames > 0
  all_accepted(d.rows)


def test_letting_go_mid_turn_coasts_a_little_then_holds():
  d = engaged_spas()
  sim = HandAndMdps(d)
  start = sim.wheel
  for _ in range(40):                                          # turning fast...
    sim.tick(hand_target=start + 360.)
  let_go = sim.wheel
  for _ in range(30):                                          # ...and the hand comes off
    sim.tick(hand_on=False)
  coast = sim.wheel - let_go
  assert 0 <= coast <= 45., coast
  assert d.hg.armed
  all_accepted(d.rows)


def test_without_torque_a_command_may_hold_or_converge_but_never_move_away():
  d = steering()
  start_pause(d, 300)
  for _ in range(3):
    d.rx()
  assert d.tick390(5, angle=d.angle + 8.) and d.allowed      # a lead with the hand
  d.spas_driver = 0
  for _ in range(5):                                         # hand off (the pause still holds)
    d.rx()
  assert d.tick390(5, angle=d.angle + 8.) and d.allowed      # hold the same angle
  assert d.tick390(5, angle=d.angle + 6.) and d.allowed      # or come closer
  assert not d.tick390(5, angle=d.angle + 7.) and not d.allowed   # never farther again


def test_without_torque_a_command_may_not_jump_to_the_other_side():
  d = steering()
  start_pause(d, 300)
  for _ in range(3):
    d.rx()
  assert d.tick390(5, angle=d.angle + 8.) and d.allowed
  d.spas_driver = 0
  for _ in range(5):
    d.rx()
  assert not d.tick390(5, angle=d.angle - 6.) and not d.allowed
