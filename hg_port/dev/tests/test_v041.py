"""v0.4.1 (dual port): the LKAS button acts on release; a 5 s hold switches the
steering mode (Auto -> LKAS only -> SPAS only) and shows it on the comma screen."""
from pathlib import Path
import sys
import types

import pytest

ROOT = Path(__file__).resolve().parents[1]
CHECKOUT = ROOT.parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "opendbc_repo"))
from bench_stack import Stack, synthetic_inputs  # noqa: E402
from opendbc.car.hyundai_hg import dual_config as dcfg  # noqa: E402
from opendbc.car.hyundai_hg.dual_controller import LKAS, SPAS, DualController  # noqa: E402
from tests.test_dual_firmware import Dual  # noqa: E402
from tests.test_dual_host import Drive, all_accepted, curvature_for, ramp  # noqa: E402

HEADER = (ROOT / "opendbc_repo/opendbc/safety/modes/hyundai_hg.h").read_text()


# --- the button rule, the same on both sides ----------------------------------------
def test_frame_counts_agree():
  assert f"#define HG_TAP_FRAMES {dcfg.TAP_FRAMES}U" in HEADER
  assert f"#define HG_HOLD_FRAMES {dcfg.HOLD_FRAMES}U" in HEADER
  assert (dcfg.TAP_FRAMES, dcfg.HOLD_FRAMES, dcfg.MODES) == (5, 25, ("auto", "lkas", "spas"))


class Native5Hz(Dual):
  """Dual native rig whose 0x050 frame is sent only every 20 ticks (5 Hz)."""

  def rx(self, **kw):
    button = kw.pop("button", False)
    self.now += 10_000
    self.lib.set_timer(self.now)
    for key, value in (("speed_kph", self.speed), ("angle_deg", self.angle), ("driver", self.driver),
                       ("spas_state", self.fb), ("spas_driver", self.spas_driver), ("toi_unavail", self.toi)):
      kw.setdefault(key, value)
    for f in synthetic_inputs(self.i, button=button, **kw):
      if f.src in (0, 1, 2) and (f.address != 0x050 or self.i % 20 == 0):
        self.lib.safety_rx_hook(self.s.packet(f.address, f.dat, f.src))
    self.i += 1


def hold(d, frames, tx=None):
  """Button down for `frames` 0x050 frames, then up; `tx` runs every tick."""
  while d.i % 20:
    d.rx(); tx and tx()
  for _ in range(frames * 20):
    d.rx(button=True); tx and tx()
  for _ in range(20):
    d.rx(); tx and tx()


@pytest.mark.parametrize("frames,armed", [(1, True), (5, True), (6, False), (24, False), (25, False), (40, False)])
def test_firmware_engages_only_on_a_tap_release(frames, armed):
  d = Native5Hz(speed=60.)
  hold(d, frames, tx=lambda: d.tx248(0, False))
  assert d.allowed is armed


@pytest.mark.parametrize("frames,kept", [(1, False), (5, False), (24, False), (25, True), (40, True)])
def test_firmware_disengages_on_release_unless_held_5s(frames, kept):
  d = Native5Hz(speed=60.)
  hold(d, 1, tx=lambda: d.tx248(0, False))
  assert d.allowed
  value = [0]

  def steer():
    assert d.tx248(value[0], True)
    value[0] = min(40, value[0] + 5)
  for _ in range(30):
    d.rx(); steer()
  while d.i % 20:
    d.rx(); steer()
  for k in range(frames * 20):
    d.rx(button=True); steer()
    assert d.allowed                                       # nothing happens while it is held
  d.rx()
  d.tx248(0, True)
  assert d.allowed is kept


def test_firmware_ignores_a_button_held_at_start():
  d = Native5Hz(speed=60., wake=False)
  for _ in range(40):
    d.rx(button=True); d.tx248(0, False)
  for _ in range(40):
    d.rx(); d.tx248(0, False)
  assert not d.allowed


# --- the comma side ------------------------------------------------------------------
def drive_frames(d, speed, frames, **kw):
  """Hold the button for `frames` 0x050 frames (synthetic inputs send 0x050 every
  tick; the coordinator counts frames, so 1 frame here = 10 ms)."""
  rows = [d.tick(speed, button=True, **kw) for _ in range(frames)]
  rows.append(d.tick(speed, **kw))
  return rows


def test_host_and_panda_agree_on_every_press_length():
  for frames in (1, 5, 6, 24, 25, 30):
    d = Drive()
    d.run([60.] * 200)
    drive_frames(d, 60., frames)
    rows = d.run([60.] * 30)
    assert rows[-1]["armed"] == rows[-1]["c_controls_allowed"] == (frames <= 5), frames
    all_accepted(d.rows)


@pytest.mark.parametrize("frames", [1, 5, 24])
def test_engaged_release_before_5s_disengages_both(frames):
  d = Drive()
  d.run([60.] * 200)
  drive_frames(d, 60., 1)
  d.run([60.] * 100)
  assert d.hg.armed and d.hg.last_active
  drive_frames(d, 60., frames)
  rows = d.run([60.] * 10)
  assert not rows[-1]["armed"] and not rows[-1]["c_controls_allowed"]
  all_accepted(d.rows)


def test_hold_cycles_auto_lkas_spas_and_starts_in_auto():
  d = Drive()
  d.run([20.] * 200)
  assert d.hg.preference == "auto" and d.hg.mode == SPAS
  seen = []
  for _ in range(4):
    drive_frames(d, 20., dcfg.HOLD_FRAMES)
    seen.append(d.hg.preference)
    d.run([20.] * 30)
    assert not d.hg.armed                                 # a hold never engages
  assert seen == ["lkas", "spas", "auto", "lkas"]
  assert d.hg.mode == LKAS                                 # LKAS only at 20 km/h
  assert DualController().preference == "auto"
  all_accepted(d.rows)


def test_carstate_announces_the_mode_once():
  d = Drive()
  d.run([20.] * 200)
  counts = []
  for _ in range(3):
    for _ in range(dcfg.HOLD_FRAMES - 1):
      d.tick(20., button=True)
      counts.append(sum(1 for be in d.stack.ci.CS.out.buttonEvents if str(be.type) == "altButton2"))
    d.tick(20., button=True)
    counts.append(sum(1 for be in d.stack.ci.CS.out.buttonEvents if str(be.type) == "altButton2"))
    for _ in range(10):
      d.tick(20.)
      counts.append(sum(1 for be in d.stack.ci.CS.out.buttonEvents if str(be.type) == "altButton2"))
  assert [c for c in counts if c] == [2, 3, 1]             # LKAS only, SPAS only, Auto


def test_lkas_only_while_engaged_switches_at_the_next_straight_inside_the_band():
  d = Drive()
  d.run([0.] * 250)
  d.press(0.)
  d.run([0.] * 150)
  assert d.hg.mode == SPAS and d.hg.last_active
  drive_frames(d, 20., dcfg.HOLD_FRAMES)                   # LKAS only, engaged at 20 km/h
  d.run([20.] * 100)
  assert d.hg.preference == "lkas" and d.hg.mode == SPAS and d.hg.armed   # Panda band: from 40 km/h
  d.run(ramp(20., 43., 3.))
  d.run([43.] * 100)
  assert d.hg.mode == LKAS and d.hg.armed and d.hg.last_active            # switched at 42+ km/h
  d.run(ramp(43., 10., 5.))
  assert d.hg.mode == LKAS and d.hg.armed                  # stays LKAS when slowing down
  all_accepted(d.rows)


def test_spas_only_while_engaged_at_speed_waits_for_the_next_engagement():
  d = Drive()
  d.run([0.] * 250)
  d.press(0.)
  d.run([0.] * 150)
  d.run(ramp(0., 80., 8.))
  d.run([80.] * 100)
  assert d.hg.mode == LKAS and d.hg.last_active
  drive_frames(d, 80., dcfg.HOLD_FRAMES)
  drive_frames(d, 80., dcfg.HOLD_FRAMES)                   # Auto -> LKAS only -> SPAS only
  d.run([80.] * 200)
  assert d.hg.preference == "spas" and d.hg.mode == LKAS and d.hg.armed   # 80 km/h: outside the band
  d.press(80.)                                              # tap: disengage
  d.run([80.] * 50)
  assert not d.hg.armed and d.hg.mode == SPAS              # the new mode starts with the next engagement
  d.press(80.)
  d.run([80.] * 200)
  assert d.hg.armed and d.hg.mode == SPAS and d.hg.last_active
  all_accepted(d.rows)


def test_spas_only_while_engaged_switches_at_the_next_straight_below_42():
  d = Drive()
  d.run([0.] * 250)
  d.press(0.)
  d.run([0.] * 150)
  d.run(ramp(0., 60., 6.))
  d.run([60.] * 100)
  assert d.hg.mode == LKAS
  drive_frames(d, 60., dcfg.HOLD_FRAMES)
  drive_frames(d, 60., dcfg.HOLD_FRAMES)
  d.run(ramp(60., 41., 3.))
  d.run([41.] * 150)
  assert d.hg.mode == SPAS and d.hg.armed and d.hg.last_active            # Auto would wait for 40
  d.run(ramp(41., 70., 4.))
  assert d.hg.mode == SPAS and d.hg.armed                  # SPAS only: no switch back
  all_accepted(d.rows)


# --- the on-screen message ---------------------------------------------------------
# Run against the installed checkout in a clean interpreter: the bench has
# already loaded the dev tree's car.capnp, and capnp refuses a second copy.
SCREEN_PROBE = r"""
import json, sys, types
stubs = {
  "setproctitle": {"getproctitle": lambda: "", "setproctitle": lambda *_: None},
  "cereal.messaging": {"SubMaster": object},
  "openpilot.common.realtime": {"DT_CTRL": 0.01},
  "openpilot.common.git": {"get_short_branch": lambda: "azera-hg-spas-lkas"},
  "openpilot.selfdrive.locationd.calibrationd": {"MIN_SPEED_FILTER": 6.7},
  "openpilot.system.micd": {"SAMPLE_RATE": 16000, "SAMPLE_BUFFER": 800},
  "openpilot.selfdrive.ui.feedback.feedbackd": {"FEEDBACK_MAX_DURATION": 10.},
}
for name, attrs in stubs.items():
  module = types.ModuleType(name)
  module.__dict__.update(attrs)
  sys.modules[name] = module
from cereal import car, log
from openpilot.selfdrive.selfdrived import events
from openpilot.selfdrive.car import car_specific
from opendbc.car.hyundai_hg.interface import CarInterface
from opendbc.car.hyundai_hg.values import CAR, CORE_SIGNATURE, BODY_SIGNATURE
E = log.OnroadEvent.EventName
out = {"alerts": {}, "raised": {}}
for name in ("hgSteeringAuto", "hgSteeringLkas", "hgSteeringSpas"):
  a = events.EVENTS[getattr(E, name)][events.ET.PERMANENT]
  sounds = {v: k for k, v in car.CarControl.HUDControl.AudibleAlert.schema.enumerants.items()}
  out["alerts"][name] = [a.alert_text_1, a.alert_text_2, sounds[int(a.audible_alert)], round(a.duration * 0.01, 2)]
fp = {0: dict(CORE_SIGNATURE | BODY_SIGNATURE), 1: {}, 2: {0x250: 4, 0x2B0: 5}}
CP = CarInterface.get_params(CAR.HYUNDAI_AZERA_HG_LATERAL_BETA, fp, [], False, False, False)
for count in range(4):
  cs = car.CarState.new_message(gearShifter="drive")
  cs.buttonEvents = [{"type": "altButton2", "pressed": True}] * count
  got = car_specific.CarSpecificEvents(CP).update(cs, car.CarState.new_message(), car.CarControl.new_message())
  out["raised"][count] = sorted(n for n in (events.EVENT_NAME[e] for e in got.names) if n.startswith("hgSteering"))
print(json.dumps(out))
"""


@pytest.fixture(scope="module")
def screen():
  import json
  import os
  import subprocess
  env = dict(os.environ, PYTHONPATH=f"{CHECKOUT}:{CHECKOUT / 'opendbc_repo'}")
  r = subprocess.run([sys.executable, "-c", SCREEN_PROBE], cwd=CHECKOUT, env=env, capture_output=True, text=True, timeout=120)
  assert r.returncode == 0, r.stderr[-2000:]
  return json.loads(r.stdout.strip().splitlines()[-1])


def test_screen_messages(screen):
  assert screen["alerts"] == {
    "hgSteeringAuto": ["HG steering: Auto", "SPAS under 46 km/h, LKAS above", "prompt", 2.5],
    "hgSteeringLkas": ["HG steering: LKAS only", "Torque steering at every speed", "prompt", 2.5],
    "hgSteeringSpas": ["HG steering: SPAS only", "Angle steering at every speed", "prompt", 2.5]}


def test_car_specific_turns_the_announcement_into_the_message(screen):
  assert screen["raised"] == {"0": [], "1": ["hgSteeringAuto"], "2": ["hgSteeringLkas"], "3": ["hgSteeringSpas"]}


def test_event_names_are_new_and_appended():
  text = (CHECKOUT / "cereal/log.capnp").read_text()
  for line in ("hgSteeringAuto @98;", "hgSteeringLkas @99;", "hgSteeringSpas @100;"):
    assert line in text
  assert text.count("@98;") == 1 and text.count("@99;") == 1 and text.count("@100;") == 1


@pytest.mark.parametrize("frames,kept", [(24, False), (25, True), (27, True), (30, True)])
def test_engaged_hold_length_agrees_with_the_panda(frames, kept):
  """Literal frame counts: the comma and the Panda keep the engagement, and the
  comma switches mode, from the 25th frame on."""
  d = Drive()
  d.run([60.] * 200)
  drive_frames(d, 60., 1)
  d.run([60.] * 100)
  assert d.hg.armed and d.hg.last_active and d.hg.preference == "auto"
  drive_frames(d, 60., frames)
  rows = d.run([60.] * 10)
  assert rows[-1]["armed"] is kept and rows[-1]["c_controls_allowed"] is kept
  assert d.hg.preference == ("lkas" if kept else "auto")
  all_accepted(d.rows)
