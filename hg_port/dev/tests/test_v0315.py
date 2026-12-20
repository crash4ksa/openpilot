"""0.3.15: standby for hand-steered turns past 85 degrees, floor always on, build-up and
release 5 (real-time 150), 160 km/h, profile B by default.

Software checks only: the host controller and carstate run against the native build of
the same HG safety C sources as the F4 image. The replay feeds the steering angle,
driver torque and speed recorded in route 00000018 (Dec 18) frame by frame; it shows
what the comma and the Panda send and accept, not how the MDPS responds.
"""
import json
from pathlib import Path
import re
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from bench_stack import Stack, synthetic_inputs  # noqa: E402
from forward_audit import ForwardAudit  # noqa: E402
from opendbc.car.hyundai_hg import beta_config as cfg, hg_controller, selection  # noqa: E402
from tests.test_bus_topology import hardware_forward  # noqa: E402,F401  (fixture)
from tests.test_v0314 import Native, clu_to_mdps, ems_to_mdps, feed, frames_248  # noqa: E402

HEADER = ROOT / "opendbc_repo/opendbc/safety/modes/hyundai_hg.h"
SAFETY = ROOT / "opendbc_repo/opendbc/safety/safety.h"
TURNS = json.loads((ROOT / "tests/fixtures/route00000018_turns.json").read_text())["turns"]


def tick(stack, i, target=None, **kwargs):
  return stack.tick(synthetic_inputs(i, **kwargs), 1_000_000_000 + i * 10_000_000,
                    desired_curvature=-0.002, target_override=target)


def arm(stack, **kwargs):
  for i in range(10):
    row = tick(stack, i, button=i == 5, **kwargs)
  assert row["c_controls_allowed"] and row["controller"]["armed"]


def longest_request_run(bits_angles, limit=90.):
  """Longest run of frames with the request bit set and |angle| >= limit."""
  best = run = 0
  for bit, angle in bits_angles:
    run = run + 1 if (bit and abs(angle) >= limit) else 0
    best = max(best, run)
  return best


# --- configuration ------------------------------------------------------------------

def test_config_and_firmware_agree():
  text, safety = HEADER.read_text(), SAFETY.read_text()
  assert (cfg.STEER_DELTA_UP, cfg.STEER_DELTA_DOWN, cfg.STEER_DELTA_DOWN_FIRMWARE, hg_controller.RT_DELTA) == (5, 5, 6, 150)
  assert re.search(r"\.max_rate_up = 5, \.max_rate_down = 6,\s*\.max_rt_delta = 150,", text)
  assert cfg.MAX_DEVELOPMENT_SPEED_KPH == 160. and "(hg_max_wheel_speed <= 5120U)" in text and 160 * 32 == 5120
  # 0.3.16: the floor pauses only in a low-speed standby (tests/test_v0316.py).
  assert cfg.MDPS_SPEED_FLOOR_PAUSED_DURING_OVERRIDE
  assert "floor = !(hg_standby && hg_driver_paused && (hg_max_wheel_speed < HG_FLOOR_PAUSE_MAX_SPEED_RAW));" in text  # 0.3.17 form
  assert safety.count("hg_speed_floor_active() &&") == 2
  assert cfg.STANDBY_ANGLE_DEG == 85. and "#define HG_STANDBY_MIN_ANGLE_RAW 800" in text  # firmware 80 deg
  assert "#define HG_STANDBY_GRACE_US 500000U" in text
  assert hg_controller.DRIVER_RELEASE_US - 200_000 < 500_000  # host ends its pause inside the grace
  assert cfg.DEFAULT_GAIN_PROFILE == "B" and selection.BUILD_ID.startswith(("HG-LATERAL-BETA-0.3.1", "HG-DUAL-SPAS-LKAS-0.4."))  # 0.3.15+, dual
  assert (cfg.HOST_TORQUE_CAP, cfg.PID_TORQUE_SCALE, cfg.STEER_MAX, cfg.MDPS_EMS_SPEED_FLOOR_KPH) == (250, 250, 384, 51)


# --- standby, host and firmware together ----------------------------------------------

@pytest.mark.parametrize("sign", [1, -1])
def test_hand_steered_turn_clears_the_request_and_keeps_the_session(sign):
  s = Stack()
  arm(s)
  rows = [tick(s, i, target=sign * .5, angle_deg=sign * 30.) for i in range(10, 60)]
  plan = ([(sign * a, 400 * sign) for a in range(30, 330, 3)] +          # driver winds the wheel to 327
          [(sign * 327., 400 * sign)] * 150 +                             # holds it for 1.5 s
          [(sign * a, 0) for a in range(327, 0, -6)] + [(0., 0)] * 60)   # lets it unwind, hands off
  for k, (angle, driver) in enumerate(plan):
    rows.append(tick(s, 60 + k, target=sign * .5, angle_deg=angle, driver=driver))
  f = frames_248(rows)
  assert all(x["accepted"] for x in f)
  assert all(r["c_controls_allowed"] and r["controller"]["armed"] for r in rows)
  angles = [30.] * 50 + [abs(a) for a, _ in plan]
  pairs = list(zip([x["request"] for x in f], angles[-len(f):]))
  # Only after the hands come off: the pause ends 300 ms later while the wheel is
  # still unwinding (~147 deg), so a few request frames come before it drops under
  # 90. The MDPS faults after 95; the log had 115-127.
  assert longest_request_run(pairs) < 20
  assert any(not bit for bit, _ in pairs)            # standby happened
  assert f[-1]["request"] and abs(f[-1]["torque"]) > 0   # steering again afterwards
  assert s.ci.CS.hg.standbys == 1


def test_standby_ends_when_the_wheel_comes_back_under_85_while_still_steering():
  s = Stack()
  arm(s)
  rows = [tick(s, i, target=.3) for i in range(10, 30)]
  rows += [tick(s, i, target=.3, angle_deg=120., driver=300) for i in range(30, 80)]
  rows += [tick(s, i, target=.3, angle_deg=60., driver=300) for i in range(80, 120)]
  f = frames_248(rows)
  assert all(x["accepted"] for x in f)
  assert not f[60]["request"] and f[-1]["request"] and f[-1]["torque"] == 0
  assert all(r["controller"]["armed"] and r["c_controls_allowed"] for r in rows)


@pytest.mark.parametrize("turn", range(len(TURNS)))
def test_replay_route_00000018_turns(turn):
  """The 7 hand-steered turns of Dec 18 (6 faulted in the log): same angle, driver
  torque and speed, frame by frame, through v0.3.15 host + firmware."""
  t = TURNS[turn]
  s = Stack()
  arm(s, speed_kph=t["speed"][0], angle_deg=t["angle"][0])
  rows = []
  for k, (angle, driver, speed) in enumerate(zip(t["angle"], t["driver"], t["speed"])):
    rows.append(tick(s, 10 + k, target=.3, angle_deg=angle, driver=driver, speed_kph=speed))
  f = frames_248(rows)
  assert all(x["accepted"] for x in f)
  assert all(r["c_controls_allowed"] and r["controller"]["armed"] for r in rows)
  pairs = list(zip([x["request"] for x in f], t["angle"][-len(f):]))
  # In the log: 115-127 frames past 90 degrees with the request bit set (MDPS faults
  # after 95). v0.3.15 keeps it well under 95.
  assert longest_request_run(pairs) < 40
  assert s.ci.CS.hg.standbys >= 1


# --- firmware boundaries (native C only) ----------------------------------------------

def paused_session(angle=120.):
  n = Native()
  n.steer(100, 0)
  for _ in range(3):                                     # driver takes over: pause
    assert n.tx(0, True, driver=300, angle_deg=angle)
  return n


def test_firmware_standby_lasts_as_long_as_the_driver_steers():
  n = paused_session()
  for _ in range(400):                                   # 4 s, longer than any MDPS timer
    assert n.tx(0, False, driver=300, angle_deg=200.) and n.allowed
  assert n.tx(0, True, driver=300, angle_deg=60.) and n.allowed   # back under 85: request again
  for _ in range(30):                                    # pause ends after 200 ms below 100
    assert n.tx(0, True, driver=0, angle_deg=10.)
  assert n.tx(5, True, angle_deg=10.) and n.allowed     # steering resumes at 5 per frame


def test_firmware_standby_needs_the_wheel_past_80_degrees():
  n = paused_session(angle=70.)
  # After a long session the first 2 request-off frames are the 0.3.14 90-degree cut;
  # the third is standby only past 80 degrees. Zero frames are always accepted.
  for _ in range(3):
    assert n.tx(0, False, driver=300, angle_deg=70.)
  assert not n.allowed                                   # at 70 degrees it is a cancel


def test_firmware_standby_needs_the_driver_pause_under_80_degrees():
  # 0.3.19: past 80 degrees request off is an angle pause, driver or not
  # (test_v0319.py). Under 80, above 48 km/h, without the driver pause: a cancel.
  n = Native()
  n.steer(100, 0, angle_deg=70.)
  for _ in range(3):
    assert n.tx(0, False, angle_deg=70.)
  assert not n.allowed


def test_firmware_standby_grace_after_the_pause_ends():
  # A low-speed standby under 80 degrees (0.3.16) still lasts only the pause + 500 ms.
  # (Past 80 degrees it is now an angle pause with no time limit: test_v0319.py.)
  n = Native()
  n.steer(100, 0, speed_kph=30., angle_deg=20.)
  for _ in range(3):
    assert n.tx(0, True, driver=300, speed_kph=30., angle_deg=20.)
  assert n.tx(0, False, driver=300, speed_kph=30., angle_deg=20.)
  for _ in range(25):                                    # 250 ms below 100: Panda pause over at 200 ms
    assert n.tx(0, False, driver=0, speed_kph=30., angle_deg=20.) and n.allowed
  assert n.hud(2)                                        # lane display valid in the grace
  for _ in range(20):                                    # host would resume here; it does not
    assert n.tx(0, False, driver=0, speed_kph=30., angle_deg=20.)
  for _ in range(40):
    n.tx(0, False, driver=0, speed_kph=30., angle_deg=20.)
  assert not n.allowed                                   # 500 ms grace over: request off = cancel


def test_firmware_standby_frames_carry_no_torque():
  n = paused_session()
  assert n.tx(0, False, driver=300, angle_deg=150.)
  assert not n.tx(3, False, driver=300, angle_deg=150.) and not n.allowed


def test_firmware_rejects_torque_in_standby_during_the_grace():
  # In the pause the driver-pause rule already refuses torque; after it ends only
  # the standby rule (zero torque) does.
  n = paused_session()
  assert n.tx(0, False, driver=300, angle_deg=150.)
  for _ in range(25):                                    # Panda pause over at 200 ms
    assert n.tx(0, False, driver=0, angle_deg=150.)
  assert n.allowed
  assert not n.tx(3, False, driver=0, angle_deg=150.) and not n.allowed


def test_cancel_at_normal_angles_still_disarms_as_in_v0314():
  n = Native()
  n.steer(100, 40)
  assert n.tx(0, True, angle_deg=5.)
  assert n.tx(0, False, angle_deg=5.) and n.tx(0, False, angle_deg=5.) and n.allowed  # 2-frame cut
  assert n.tx(0, False, angle_deg=5.) and not n.allowed

def test_cancel_during_a_pause_at_normal_angles_disarms_at_once():
  n = paused_session(angle=20.)
  n.tx(0, False, driver=300, angle_deg=20.)
  n.tx(0, False, driver=300, angle_deg=20.)
  assert n.tx(0, False, driver=300, angle_deg=20.) and not n.allowed


# --- floor always on, rates, speed ----------------------------------------------------

@pytest.mark.parametrize("driver", [0, 160, -400])
def test_floor_51_applies_whether_or_not_the_driver_steers(hardware_forward, driver):
  s = hardware_forward
  i = feed(s, 0, 30, speed_kph=20)
  feed(s, i, 10, speed_kph=20, driver=driver)
  assert ems_to_mdps(s, 20) == 51 and clu_to_mdps(s, 20) == 102


def test_forward_audit_v15_expects_the_floor_always():
  a = ForwardAudit(20864, 0, 1, 15)
  ems = bytes([5, 0x22, 0x80, 0x0C, 0x77, 0x19, 30, 0x7F])
  assert a.copied_data(0x316, ems, 0, 2)[6] == 51
  a.feed(0x250, bytes([(1024 + 300) & 255, (1024 + 300) >> 8, 0, 0]), 2, .1)
  a.feed(0x316, ems, 0, .2)
  assert a.expected[0, 0x316, 2] == 1                    # audited even while the driver steers


@pytest.mark.parametrize("speed,steers", [(90, True), (120, True), (160, True), (161, False)])
def test_steers_up_to_160_kmh(speed, steers):
  s = Stack()
  for i in range(10):
    tick(s, i, button=i == 5, speed_kph=speed)
  rows = [tick(s, i, target=.5, speed_kph=speed) for i in range(10, 80)]
  assert all(x["accepted"] for x in frames_248(rows))
  assert rows[-1]["c_controls_allowed"] is steers and (rows[-1]["controller"]["applied_counts"] != 0) is steers


def test_full_ramps_at_five_are_accepted():
  s = Stack()
  arm(s)
  rows = [tick(s, i, target=t) for i, t in enumerate([1.] * 70 + [-1.] * 120 + [0.] * 70, 10)]
  values = [r["controller"]["applied_counts"] for r in rows]
  steps = {abs(b - a) for a, b in zip(values, values[1:]) if a * b >= 0 and b != a}
  assert max(map(abs, values)) == 250 and steps <= {5} | {abs(250 % 5) or 5}
  assert all(x["accepted"] for x in frames_248(rows))


# --- 0.3.15 fix: "Speed Too High" follows the configured limit ----------------------

def _hg_events_at(kph):
  import ast as _ast
  from types import SimpleNamespace as NS
  tree = _ast.parse((ROOT / 'host/selfdrive/car/car_specific.py').read_text())
  cls = next(n for n in tree.body if isinstance(n, _ast.ClassDef) and n.name == 'CarSpecificEvents')
  method = next(n for n in cls.body if isinstance(n, _ast.FunctionDef) and n.name == 'update')
  branch = next(n for n in _ast.walk(method) if isinstance(n, _ast.If) and isinstance(n.test, _ast.Compare)
                and 'HYUNDAI_AZERA_HG_LATERAL_BETA' in _ast.unparse(n.test))
  names = ('wrongCarMode', 'wrongCruiseMode', 'gasPressedOverride', 'preEnableStandstill',
           'belowEngageSpeed', 'belowSteerSpeed', 'speedTooHigh')
  events = set()
  me = NS(CP=NS(openpilotLongitudinalControl=False, steerAtStandstill=True, minEnableSpeed=0, minSteerSpeed=0),
          create_common_events=lambda *a, **kw: NS(remove=events.discard, add=events.add))
  scope = {'self': me, 'CS': NS(vEgo=kph / 3.6, buttonEvents=[]), 'CS_prev': None,
           'EventName': NS(**{n: n for n in names}), 'ButtonType': NS(altButton2='altButton2')}  # 0.4.1
  exec(compile(_ast.fix_missing_locations(_ast.Module(body=branch.body, type_ignores=[])), '<HG events>', 'exec'), scope)
  return events


def test_speed_too_high_follows_configured_limit_not_90():
  from opendbc.car.hyundai_hg import beta_config as cfg
  assert cfg.MAX_DEVELOPMENT_SPEED_KPH == 160.0
  for kph in (91, 120, 159.9):
    assert 'speedTooHigh' not in _hg_events_at(kph), kph
  assert 'speedTooHigh' in _hg_events_at(160.5)
