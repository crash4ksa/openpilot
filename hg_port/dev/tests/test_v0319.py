"""0.3.19: angle pause. Past 85 degrees the comma pauses instead of steering, and stays engaged.

The MDPS faults when the request bit stays on with the wheel past 90 degrees for about
0.95 s. v0.3.15 cleared the bit while the driver steers past 85 (standby), but the
firmware allowed that only during the driver pause + 500 ms. In the Dec 19 joystick
session the driver let go at ~95 degrees, the request came back at 94.7 and the MDPS
faulted 1.1 s later (fixtures/log004_90deg_fault.json).

0.3.19:
- Comma: whenever the wheel is at 85 degrees or more, with or without the driver, it
  releases its torque at the normal rate, then clears the request bit with zero torque
  (a pause) and stays engaged. It steers again once the wheel is back under 83.
- Comma: LKAS pressed with the wheel past 85 arms and waits, paused, for any length of
  time; it starts steering once the wheel is back under 83.
- Firmware (new image): standby is allowed past 80 degrees with or without the driver
  pause, for any length of time, and once in standby down to 60 degrees. Armed with no
  request yet, the 500 ms to the first request only run under 80 degrees.
- Trade-off: past 60 degrees a cancel by the comma alone looks like a pause to the
  Panda, which then disarms on the first request-off frame under 60 (or on LKAS).

Software checks only: the host controller and carstate run against the native build of
the same HG safety C sources as the F4 image.
"""
import hashlib
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
PORT = ROOT.parent
sys.path.insert(0, str(ROOT))
from bench_stack import Stack, synthetic_inputs  # noqa: E402
from opendbc.car.hyundai_hg import beta_config as cfg, hg_controller, selection  # noqa: E402
from tests.test_v0314 import Native, frames_248  # noqa: E402

FIX = json.loads((ROOT / "tests/fixtures/log004_90deg_fault.json").read_text())
HEADER = ROOT / "opendbc_repo/opendbc/safety/modes/hyundai_hg.h"
FW_0319 = "50cbb778a33930a829f97bf30c27a3adf806c3f6082f676a33e8171b2aee4d67"


def tick(stack, i, target=None, off=False, **kwargs):
  return stack.tick(synthetic_inputs(i, **kwargs), 1_000_000_000 + i * 10_000_000,
                    desired_curvature=-0.002, target_override=target, force_inactive=off)


def arm(stack, **kwargs):
  rows = [tick(stack, i, button=i == 5, **kwargs) for i in range(10)]
  assert rows[-1]["c_controls_allowed"] and rows[-1]["controller"]["armed"]
  return rows


def requests_past(rows, angles, limit=85.):
  f = frames_248(rows)
  return sum(1 for x, a in zip(f, angles, strict=True) if x["request"] and abs(a) >= limit)


def engaged(rows):
  return all(r["controller"]["armed"] and r["c_controls_allowed"] for r in rows)


def accepted(rows):
  return all(x["accepted"] for x in frames_248(rows))


# --- version and settings -----------------------------------------------------------

def test_version_settings_and_firmware():
  # The dual image (0.4.0, tests/test_v040.py) carries the v0.3.19 LKAS rules unchanged.
  assert selection.BUILD_ID == "HG-LATERAL-BETA-0.3.19" or selection.BUILD_ID.startswith("HG-DUAL-SPAS-LKAS-0.4.")
  assert (cfg.ANGLE_PAUSE_DEG, cfg.ANGLE_RESUME_DEG) == (85., 83.)
  assert hg_controller.PANDA_ANGLE_WAIT_DEG == 80.
  text = HEADER.read_text()
  assert "#define HG_STANDBY_MIN_ANGLE_RAW 800" in text and "#define HG_ANGLE_PAUSE_HOLD_RAW 600" in text
  # the comma's thresholds sit inside the firmware's: pause at 85 >= 80, resume under 83 >= 60
  assert cfg.ANGLE_PAUSE_DEG >= 80. and cfg.ANGLE_RESUME_DEG >= 60.
  if selection.BUILD_ID.startswith("HG-DUAL-SPAS-LKAS-"):
    return  # image pins: tests/test_v041.py
  assert 'BUILDER = "HG-BETA384-v0.3.19"' in (ROOT / "panda/SConscript").read_text()
  image = (ROOT / "panda/board/obj/panda.bin.signed").read_bytes()
  assert hashlib.sha256(image).hexdigest() == FW_0319 and b"HG-BETA384-v0.3.19" in image
  for manifest in (PORT / "manifest.json", ROOT / "manifest.json"):
    assert json.loads(manifest.read_text())["firmware"]["sha256"] == FW_0319


# --- the Dec 19 fault, replayed -----------------------------------------------------

def test_fixture_is_the_logged_fault():
  t, req, ang, fault = FIX["t"], FIX["logged_request"], FIX["angle"], FIX["logged_fault"]
  back = next(i for i in range(1, len(t)) if req[i] and not req[i - 1] and t[i] > 215)
  assert ang[back] >= 90 and fault.index(1) > back
  assert max(ang) > 105


def replay_log004(stack):
  arm(stack, speed_kph=0., angle_deg=FIX["angle"][0])
  rows, angles = [], []
  for i in range(10, 60):                                    # requesting at ~77 deg, as in the log
    rows.append(tick(stack, i, target=-.05, speed_kph=0., angle_deg=FIX["angle"][0]))
    angles.append(FIX["angle"][0])
  for k, (angle, driver, speed) in enumerate(zip(FIX["angle"], FIX["driver"], FIX["speed"])):
    rows.append(tick(stack, 60 + k, target=-.05, speed_kph=speed, angle_deg=angle, driver=driver))
    angles.append(angle)
  return rows, angles


def test_replay_log004_pauses_and_stays_engaged():
  s = Stack()
  rows, angles = replay_log004(s)
  f = frames_248(rows)
  assert accepted(rows) and engaged(rows)
  assert any(x["request"] for x in f[:50])                   # it was steering before the turn
  assert requests_past(rows, angles) == 0                    # log: 115 frames past 90, then a fault
  assert not f[-1]["request"] and f[-1]["torque"] == 0       # still paused at 92.6 degrees
  assert s.ci.CS.hg.angle_pauses >= 1
  assert any(r["controller"]["reason"] == "angle_pause" for r in rows)
  # the wheel comes back: steering resumes in the same session
  start = 60 + len(FIX["angle"])
  more = [tick(s, start + k, target=-.3, speed_kph=0., angle_deg=40.) for k in range(60)]
  assert accepted(more) and engaged(more) and frames_248(more)[-1]["request"]


# --- hand-steered turns: let go past 85 ------------------------------------------------

def hand_turn(stack, start, sign, hold_frames, speed):
  rows, angles = [], []
  plan = ([(sign * 30., 0)] * 40 +                           # steering at 30 deg
          [(sign * 100., sign * 300)] * 100 +                # the driver winds the wheel past 85
          [(sign * 100., 0)] * hold_frames +                 # hands off, the wheel stays there
          [(sign * 60., 0)] * 100)                           # then it comes back
  for k, (angle, driver) in enumerate(plan):
    rows.append(tick(stack, start + k, target=sign * .3, angle_deg=angle, driver=driver, speed_kph=speed))
    angles.append(angle)
  return rows, angles


@pytest.mark.parametrize("sign", [1, -1])
@pytest.mark.parametrize("speed", [5., 30., 60.])
@pytest.mark.parametrize("hold_frames", [20, 300])
def test_let_go_past_85_pauses_then_steers_again(sign, speed, hold_frames):
  s = Stack()
  arm(s, speed_kph=speed, angle_deg=sign * 30.)
  rows, angles = hand_turn(s, 10, sign, hold_frames, speed)
  f = frames_248(rows)
  assert accepted(rows) and engaged(rows)
  assert requests_past(rows, angles) == 0
  assert f[-1]["request"] and abs(f[-1]["torque"]) > 0
  assert s.ci.CS.hg.angle_cuts == 0


@pytest.mark.parametrize("path", [[100., 40.], [100., 82., 81., 79., 70., 40.], [100., 61., 59., 40.]])
def test_wheel_unwinding_fast_never_races_the_firmware(path):
  s = Stack()
  arm(s)
  rows = [tick(s, i, target=.3, angle_deg=30.) for i in range(10, 60)]
  rows += [tick(s, i, target=.3, angle_deg=100.) for i in range(60, 200)]   # paused at 100
  k = 200
  for angle in path:
    rows.append(tick(s, k, target=.3, angle_deg=angle))
    k += 1
  rows += [tick(s, k + j, target=.3, angle_deg=path[-1]) for j in range(60)]
  assert accepted(rows) and engaged(rows)
  assert frames_248(rows)[-1]["request"]


def test_hovering_around_85_does_not_flap():
  s = Stack()
  arm(s)
  rows = [tick(s, i, target=.3, angle_deg=30.) for i in range(10, 40)]
  rows += [tick(s, i, target=.3, angle_deg=85.5 if i % 2 else 84.5) for i in range(40, 240)]
  f = frames_248(rows)
  assert accepted(rows) and engaged(rows)
  assert not any(x["request"] for x in f[60:])               # paused at 85.5, not back until under 83
  rows += [tick(s, i, target=.3, angle_deg=82.9) for i in range(240, 300)]
  assert accepted(rows) and frames_248(rows)[-1]["request"]


def test_driver_steering_past_85_is_standby_as_before():
  s = Stack()
  arm(s)
  rows = [tick(s, i, target=.3) for i in range(10, 40)]
  rows += [tick(s, i, target=.3, angle_deg=150., driver=400) for i in range(40, 340)]
  f = frames_248(rows)
  assert accepted(rows) and engaged(rows)
  assert not any(x["request"] for x in f[31:])


# --- LKAS pressed past 90 ----------------------------------------------------------------

@pytest.mark.parametrize("angle", [95., -200.])
def test_lkas_pressed_past_90_engages_paused_and_waits(angle):
  s = Stack()
  armed = arm(s, angle_deg=angle)
  rows = [tick(s, i, target=.3, angle_deg=angle) for i in range(10, 310)]   # 3 s
  f = frames_248(armed + rows)
  assert accepted(rows) and engaged(rows) and s.enabled
  assert not any(x["request"] for x in f)                    # not even one frame since the press
  assert s.ci.CS.hg.angle_waits == 1
  sign = 1. if angle > 0 else -1.
  more = [tick(s, i, target=sign * .3, angle_deg=sign * 60.) for i in range(310, 400)]
  fm = frames_248(more)
  assert accepted(more) and engaged(more)
  assert fm[-1]["request"] and abs(fm[-1]["torque"]) > 0
  assert fm[0]["request"] or fm[1]["request"]                # no extra wait once under 83


# --- openpilot itself turning past 85 ----------------------------------------------------

@pytest.mark.parametrize("sign", [1, -1])
def test_requesting_past_85_releases_then_pauses_then_resumes(sign):
  s = Stack()
  arm(s)
  rows = [tick(s, i, target=sign * .6, angle_deg=sign * 30.) for i in range(10, 60)]
  rows += [tick(s, i, target=sign * .6, angle_deg=sign * 120.) for i in range(60, 360)]
  f = frames_248(rows)
  assert accepted(rows) and engaged(rows)
  past = f[50:]
  on = [x for x in past if x["request"]]
  assert len(on) <= 150 // 5 + 1                             # released at 5 per frame from 150
  assert all(not x["request"] and x["torque"] == 0 for x in past[len(on):])
  more = [tick(s, i, target=sign * .6, angle_deg=sign * 30.) for i in range(360, 460)]
  assert accepted(more) and engaged(more) and abs(frames_248(more)[-1]["torque"]) > 0


def test_under_85_nothing_changes():
  s = Stack()
  arm(s)
  rows = [tick(s, i, target=.6, angle_deg=84.9) for i in range(10, 400)]
  f = frames_248(rows)
  assert all(x["request"] and x["accepted"] for x in f[1:])
  assert s.ci.CS.hg.angle_pauses == s.ci.CS.hg.angle_waits == 0


# --- cancelling ----------------------------------------------------------------------

def test_lkas_press_during_an_angle_pause_cancels_both_sides():
  s = Stack()
  arm(s)
  rows = [tick(s, i, target=.3, angle_deg=30.) for i in range(10, 40)]
  rows += [tick(s, i, target=.3, angle_deg=100.) for i in range(40, 140)]
  rows += [tick(s, i, target=.3, angle_deg=100., button=i == 145) for i in range(140, 160)]
  assert accepted(rows)
  assert not rows[-1]["controller"]["armed"] and not rows[-1]["c_controls_allowed"] and not s.enabled


def test_comma_cancel_past_60_ends_on_the_panda_once_under_60():
  # The documented trade-off: openpilot disengages on its own during an angle pause.
  s = Stack()
  arm(s)
  rows = [tick(s, i, target=.3, angle_deg=30.) for i in range(10, 40)]
  rows += [tick(s, i, target=.3, angle_deg=100.) for i in range(40, 100)]
  rows += [tick(s, i, target=.3, angle_deg=100., off=True) for i in range(100, 160)]
  assert not rows[-1]["controller"]["armed"] and rows[-1]["c_controls_allowed"]   # Panda: still a pause
  rows += [tick(s, i, target=.3, angle_deg=50., off=True) for i in range(160, 170)]
  assert accepted(rows)
  assert not rows[-1]["controller"]["armed"] and not rows[-1]["c_controls_allowed"]


# --- firmware boundaries (native C only) ----------------------------------------------

def test_firmware_angle_pause_without_the_driver_has_no_time_limit():
  n = Native()
  n.steer(100, 0, angle_deg=120.)
  for _ in range(1000):                                      # 10 s
    assert n.tx(0, False, angle_deg=120.) and n.allowed
  assert n.hud(2)
  assert n.tx(0, True, angle_deg=40.) and n.allowed          # steering again
  assert n.tx(5, True, angle_deg=40.) and n.allowed


def test_firmware_angle_pause_holds_down_to_60():
  n = Native()
  n.steer(100, 0, angle_deg=120.)
  for _ in range(5):
    assert n.tx(0, False, angle_deg=120.)
  for angle in (79., 70., 61.):
    assert n.tx(0, False, angle_deg=angle) and n.allowed
  assert n.tx(0, False, angle_deg=59.) and not n.allowed     # under 60: request off is a cancel


def test_firmware_angle_pause_needs_80_to_start():
  n = Native()
  n.steer(100, 0, angle_deg=79.)
  for _ in range(3):                                         # 2 cut frames, then a cancel
    n.tx(0, False, angle_deg=79.)
  assert not n.allowed


def test_firmware_angle_pause_frames_carry_no_torque():
  n = Native()
  n.steer(100, 0, angle_deg=120.)
  for _ in range(5):
    assert n.tx(0, False, angle_deg=120.)
  assert not n.tx(3, False, angle_deg=120.) and not n.allowed


def rearm_at(n, angle):
  n.rx(button=True)                                          # disarm
  n.rx()
  assert not n.allowed
  n.rx(button=True, angle_deg=angle)                         # arm with the wheel there
  n.rx(angle_deg=angle)                                      # 0.4.1: on release
  assert n.allowed


def test_firmware_arm_wait_runs_only_under_80():
  n = Native()
  rearm_at(n, 95.)
  for _ in range(300):                                       # 3 s past 80 with no request: still armed
    assert n.tx(0, False, angle_deg=95.) and n.allowed
  for _ in range(45):                                        # under 80: 450 ms, inside the 500
    assert n.tx(0, False, angle_deg=70.)
  assert n.allowed
  for _ in range(10):
    n.tx(0, False, angle_deg=70.)
  assert not n.allowed                                       # 500 ms under 80 with no request


def test_firmware_arm_wait_then_request_under_80_is_accepted():
  n = Native()
  rearm_at(n, 95.)
  for _ in range(200):
    assert n.tx(0, False, angle_deg=95.)
  assert n.tx(0, True, angle_deg=75.) and n.tx(5, True, angle_deg=75.) and n.allowed


# --- forward audit ---------------------------------------------------------------------

def test_forward_audit_v19_skips_the_floor_while_armed_without_requests():
  from forward_audit import ForwardAudit
  ems = bytes([5, 0x22, 0x80, 0x0C, 0x77, 0x19, 30, 0x7F])
  a = ForwardAudit(20864, 0, 10, 19)
  a.feed(0x3A0, bytes([6]) + bytes(7), 128, .1)              # armed, waiting past 85: no request yet
  a.feed(0x316, ems, 0, .2)
  assert a.expected[0, 0x316, 2] == 0                        # 51 or real: not audited
  for k in range(1, 40):                                     # a 4 s pause: status every 0.1 s
    a.feed(0x3A0, bytes([2]) + bytes(7), 128, .1 + k * .1)
  a.feed(0x316, ems, 0, 4.0)
  assert a.expected[0, 0x316, 2] == 0
  a.feed(0x3A0, bytes([1]) + bytes(7), 128, 4.1)             # not engaged any more
  a.feed(0x316, ems, 0, 5.2)
  assert a.expected[0, 0x316, 2] == 1 and (2, 0x316, ems) in a.pending   # real speed expected again
  b = ForwardAudit(20864, 0, 2, 17)                          # revision 17 ignores the status
  b.feed(0x3A0, bytes([6]) + bytes(7), 128, .1)
  b.feed(0x316, ems, 0, .2)
  assert b.expected[0, 0x316, 2] == 1
