"""0.3.16: the MDPS speed floor pauses only in a low-speed standby.

While the driver steers below 40 km/h the comma clears the request bit (standby), and
only once the Panda holds an accepted standby frame does the MDPS see the real speed
(normal light low-speed assist). When the Panda's pause ends, or the car reaches
40 km/h, 51 km/h returns at once and the request bit stays off 300 ms more.

v0.3.14 paused the floor for the whole driver pause with the request bit still set and
gave 51 back in the same frame as the request; steering disengaged on the car.

Every scenario here runs the comma code, the native build of the same HG safety C
sources as the F4 image and its gateway (the EMS11 and CLU1 copies the MDPS receives),
and checks two rules on every frame:
  1. the MDPS is never shown a speed below 51 km/h while the last request it got was on;
  2. a request comes back only after 51 km/h has been shown for 300 ms.
Software checks only: they show what the MDPS is sent, not how it responds.
"""
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from bench_stack import Stack, synthetic_inputs  # noqa: E402
from opendbc.car.hyundai_hg import beta_config as cfg, hg_controller, selection  # noqa: E402
from opendbc.car.hyundai_hg.hg_controller import NEUTRAL_TEMPLATE, pack_request  # noqa: E402
from tests.test_bus_topology import hardware_forward  # noqa: E402,F401  (fixture)
from tests.test_v0314 import clu_to_mdps, ems_to_mdps, frames_248  # noqa: E402

HEADER = ROOT / "opendbc_repo/opendbc/safety/modes/hyundai_hg.h"
TURNS = json.loads((ROOT / "tests/fixtures/route00000018_turns.json").read_text())["turns"]
SETTLE_FRAMES = 30  # 300 ms
FWD_CDEF = """
  void hardware_forward_input(CANPacket_t *input); unsigned char forwarded_mask(void);
  bool forwarded_checksum_ok(unsigned char); unsigned char forwarded_byte(unsigned char,unsigned char);
  unsigned char forwarded_bus(unsigned char); bool forwarded_skip(void);
  void test_mode(unsigned short, unsigned short);
"""


@pytest.fixture
def fwd_stack(hardware_forward):  # noqa: F811  (the fixture patches the native build with the gateway)
  s = Stack()
  s.safety.ffi.cdef(FWD_CDEF)
  return s


def tick(stack, i, target=None, **kwargs):
  return stack.tick(synthetic_inputs(i, **kwargs), 1_000_000_000 + i * 10_000_000,
                    desired_curvature=-0.002, target_override=target)


def arm(stack, **kwargs):
  for i in range(10):
    row = tick(stack, i, button=i == 5, **kwargs)
  assert row["c_controls_allowed"] and row["controller"]["armed"]


def drive(s, plan, start=10):
  """Run a plan of tick kwargs; after each frame record what the MDPS is sent."""
  out = []
  for k, kw in enumerate(plan):
    real = kw.get("speed_kph", 60.)
    row = tick(s, start + k, **kw)
    f = frames_248([row])
    out.append({"request": f[-1]["request"], "torque": f[-1]["torque"], "accepted": all(x["accepted"] for x in f),
                "allowed": row["c_controls_allowed"], "armed": row["controller"]["armed"],
                "ems": ems_to_mdps(s.safety, int(real)), "clu": clu_to_mdps(s.safety, real),
                "real": real, "reason": row["controller"]["reason"], "driver_paused": row["controller"]["driver_paused"]})
  return out


def check_rules(rec):
  for k, r in enumerate(rec):
    if r["ems"] < 51 or r["clu"] < 102:   # rule 1
      assert not r["request"], f"frame {k}: real speed {r['ems']} shown with the request on"
  for k in range(1, len(rec)):            # rule 2
    if rec[k]["request"] and not rec[k - 1]["request"]:
      window = rec[max(0, k - SETTLE_FRAMES):k]
      assert all(w["ems"] >= 51 and w["clu"] >= 102 for w in window), f"frame {k}: request back within 300 ms"


def shown_real(rec):
  return [k for k, r in enumerate(rec) if r["ems"] < 51]


# --- configuration ------------------------------------------------------------------

def test_config_and_firmware_agree():
  text = HEADER.read_text()
  assert selection.BUILD_ID.startswith(("HG-LATERAL-BETA-0.3.1", "HG-DUAL-SPAS-LKAS-0.4."))  # 0.3.16+, dual
  assert cfg.MDPS_SPEED_FLOOR_PAUSED_DURING_OVERRIDE and cfg.FLOOR_PAUSE_MAX_KPH == 40
  assert "#define HG_FLOOR_PAUSE_MAX_SPEED_RAW 1280U" in text and hg_controller.FLOOR_PAUSE_RAW == 1280
  assert "floor = !(hg_standby && hg_driver_paused && (hg_max_wheel_speed < HG_FLOOR_PAUSE_MAX_SPEED_RAW));" in text
  assert hg_controller.STANDBY_LOW_SPEED_RAW == 1280  # the comma enters standby where the floor can pause
  # Panda allows standby below 48 km/h; the comma's own checks keep margins inside it.
  assert "#define HG_STANDBY_MAX_LOW_SPEED_RAW 1536U" in text
  assert hg_controller.PANDA_STANDBY_LOW_SPEED_RAW < 1536 and hg_controller.PANDA_STANDBY_ANGLE_DEG > 80
  # The settle ends inside the Panda's 500 ms grace (its pause ends 100 ms before the comma's).
  assert hg_controller.PANDA_RELEASE_US == 200_000 and "#define HG_STANDBY_GRACE_US 500000U" in text
  assert hg_controller.FLOOR_SETTLE_US + (hg_controller.DRIVER_RELEASE_US - hg_controller.PANDA_RELEASE_US) < 500_000
  assert hg_controller.PANDA_GRACE_US < 500_000


# --- comma + firmware + gateway --------------------------------------------------------

@pytest.mark.parametrize("sign", [1, -1])
def test_low_speed_override_shows_real_speed_and_resumes_after_the_settle(fwd_stack, sign):
  s = fwd_stack
  arm(s, speed_kph=20.)
  plan = ([dict(target=sign * .3, speed_kph=20.)] * 50 +
          [dict(target=sign * .3, speed_kph=20., driver=300 * sign)] * 150 +   # 1.5 s steering
          [dict(target=sign * .3, speed_kph=20.)] * 150)                       # hands off
  rec = drive(s, plan)
  check_rules(rec)
  assert all(r["accepted"] and r["allowed"] and r["armed"] for r in rec)
  assert all(r["ems"] == 51 for r in rec[:50])                         # engaged: floor
  assert all(r["request"] for r in rec[30:50])                         # steering after the 0.3.17 arm settle
  shown = shown_real(rec)
  assert shown and shown[0] in (50, 51, 52)                            # real speed as soon as standby is held
  assert all(not r["request"] for r in rec[50:shown[0] + 1])
  assert all(rec[k]["ems"] == 20 and rec[k]["clu"] == 40 for k in range(shown[0], 200))
  restored = shown[-1] + 1                                             # Panda pause over (200 ms under 100)
  assert 218 <= restored <= 222
  back = next(k for k in range(restored, len(rec)) if rec[k]["request"])
  assert back - restored >= SETTLE_FRAMES and back <= restored + SETTLE_FRAMES + 12
  assert abs(rec[back]["torque"]) <= cfg.STEER_DELTA_UP                # resumes from zero
  assert any(r["reason"] == "floor_settle" for r in rec[restored:back])
  assert rec[-1]["request"] and rec[-1]["torque"] != 0
  hg = s.ci.CS.hg
  assert (hg.floor_pauses, hg.floor_settles) == (1, 1)


def test_reaching_40_kmh_while_steering_restores_51_before_the_request(fwd_stack):
  s = fwd_stack
  arm(s, speed_kph=30.)
  speeds = [30. + 0.05 * k for k in range(400)]                        # 30 -> 50 km/h at 1.4 m/s^2
  plan = ([dict(target=.3, speed_kph=30.)] * 50 +
          [dict(target=.3, speed_kph=30., driver=300)] * 40 +
          [dict(target=.3, speed_kph=v, driver=300) for v in speeds])
  rec = drive(s, plan)
  check_rules(rec)
  assert all(r["accepted"] and r["allowed"] and r["armed"] for r in rec)
  shown = shown_real(rec)
  assert shown and rec[shown[-1]]["real"] < 40 <= rec[shown[-1] + 1]["real"]   # 51 back at 40 km/h
  back = next(k for k in range(shown[-1] + 1, len(rec)) if rec[k]["request"])
  assert back - (shown[-1] + 1) >= SETTLE_FRAMES and rec[back]["real"] < 46
  assert rec[back]["driver_paused"] and rec[back]["torque"] == 0       # still steering: zero torque, bit on
  assert all(r["request"] for r in rec[back:])                         # no standby above 40 at small angles


def test_override_above_40_kmh_keeps_the_request_and_the_floor(fwd_stack):
  s = fwd_stack
  arm(s, speed_kph=45.)
  plan = ([dict(target=.3, speed_kph=45.)] * 50 + [dict(target=.3, speed_kph=45., driver=300)] * 100 +
          [dict(target=.3, speed_kph=45.)] * 80)
  rec = drive(s, plan)
  check_rules(rec)
  assert all(r["accepted"] and r["allowed"] and r["ems"] == 51 for r in rec)
  assert all(r["request"] for r in rec[30:])                           # after the 0.3.17 arm settle
  assert (s.ci.CS.hg.standbys, s.ci.CS.hg.floor_pauses) == (0, 0)     # as v0.3.15


def test_driver_grabs_again_during_the_settle(fwd_stack):
  s = fwd_stack
  arm(s, speed_kph=15.)
  plan = ([dict(target=.3, speed_kph=15.)] * 40 + [dict(target=.3, speed_kph=15., driver=300)] * 60 +
          [dict(target=.3, speed_kph=15.)] * 25 +                       # Panda pause just over, settling
          [dict(target=.3, speed_kph=15., driver=300)] * 60 + [dict(target=.3, speed_kph=15.)] * 120)
  rec = drive(s, plan)
  check_rules(rec)
  assert all(r["accepted"] and r["allowed"] and r["armed"] for r in rec)
  assert s.ci.CS.hg.floor_pauses == 2 and rec[-1]["request"]


@pytest.mark.parametrize("turn", range(len(TURNS)))
def test_replay_route_00000018_turns_with_the_floor_pause(fwd_stack, turn):
  """The 7 hand-steered turns of route 00000018 (6 faulted in the log): angle, driver
  torque and speed frame by frame through v0.3.16 comma code, firmware and gateway."""
  s = fwd_stack
  t = TURNS[turn]
  arm(s, speed_kph=t["speed"][0], angle_deg=t["angle"][0])
  plan = [dict(target=.3, angle_deg=a, driver=d, speed_kph=v) for a, d, v in zip(t["angle"], t["driver"], t["speed"])]
  rec = drive(s, plan)
  check_rules(rec)
  assert all(r["accepted"] and r["allowed"] and r["armed"] for r in rec)
  run = best = 0
  for r, a in zip(rec, t["angle"]):
    run = run + 1 if (r["request"] and abs(a) >= 90.) else 0
    best = max(best, run)
  assert best < 40                                                     # MDPS faults at 95
  if any(abs(d) >= 150 and v < 40 for d, v in zip(t["driver"], t["speed"])):
    assert shown_real(rec)                                             # you steered with real assist


# --- firmware boundaries (native) -------------------------------------------------------

class NativeFwd:
  """Armed native HG safety with its gateway, frame by frame at 10 ms."""

  def __init__(self, s, speed):
    self.s, self.lib, self.speed = s, s.lib, speed
    self.now, self.i, self.seq = 3_000_000, 0, 0
    for _ in range(10):
      self.rx(button=self.i == 5)
    assert self.allowed

  def rx(self, **kwargs):
    kwargs.setdefault("speed_kph", self.speed)
    self.now += 10_000
    self.lib.set_timer(self.now)
    for f in synthetic_inputs(self.i, **kwargs):
      if f.src in (0, 1, 2):
        self.lib.safety_rx_hook(self.s.packet(f.address, f.dat, f.src))
    self.i += 1

  def tx(self, torque, request, **kwargs):
    self.rx(**kwargs)
    ok = self.lib.safety_tx_hook(self.s.packet(0x248, pack_request(NEUTRAL_TEMPLATE, torque, request, self.seq, cut=True), 2))
    self.seq = (self.seq + 1) & 15
    return bool(ok)

  def steer(self, frames, torque=0):
    for _ in range(frames):
      assert self.tx(torque, True)

  def mdps(self, speed=None):
    speed = self.speed if speed is None else speed
    return ems_to_mdps(self.s, int(speed)), clu_to_mdps(self.s, speed)

  @property
  def allowed(self):
    return bool(self.lib.get_controls_allowed())


@pytest.mark.parametrize("speed,kept", [(20, True), (47, True), (49, False)])
def test_firmware_standby_at_any_angle_below_48(hardware_forward, speed, kept):  # noqa: F811
  n = NativeFwd(hardware_forward, speed)
  n.steer(100)
  for _ in range(3):
    assert n.tx(0, True, driver=300, angle_deg=20.)                    # pause
  for _ in range(3):                                                   # 2 cut frames, then standby or cancel
    n.tx(0, False, driver=300, angle_deg=20.)
  assert n.allowed == kept


def test_firmware_floor_pause_needs_standby_the_pause_and_under_40(hardware_forward):  # noqa: F811
  n = NativeFwd(hardware_forward, 30)
  n.steer(100)
  assert n.mdps() == (51, 102)                                         # steering
  for _ in range(5):
    assert n.tx(0, True, driver=300)
  assert n.mdps() == (51, 102)                                         # pause alone: floor stays
  for _ in range(2):
    assert n.tx(0, False, driver=300)
  assert n.mdps() == (51, 102)                                         # the 2 cut frames are not standby
  assert n.tx(0, False, driver=300) and n.allowed
  assert n.mdps() == (30, 60)                                          # standby held: real speed
  for _ in range(21):                                                  # Panda pause ends after 200 ms
    assert n.tx(0, False, driver=0) and n.allowed
  assert n.mdps() == (51, 102)                                         # grace: 51 back, standby kept
  for _ in range(5):
    assert n.tx(0, False, driver=0) and n.allowed
  assert n.tx(5, True) and n.allowed and n.mdps() == (51, 102)         # request back, steering


def test_firmware_floor_stays_at_or_above_40_in_standby(hardware_forward):  # noqa: F811
  n = NativeFwd(hardware_forward, 45)
  n.steer(100)
  for _ in range(3):
    assert n.tx(0, True, driver=300)
  for _ in range(4):
    assert n.tx(0, False, driver=300)
  assert n.allowed and n.mdps() == (51, 102)                           # standby at 45: floor stays
  n.speed = 39.
  assert n.tx(0, False, driver=300) and n.mdps(39) == (39, 78)         # under 40: real speed
  n.speed = 40.
  assert n.tx(0, False, driver=300) and n.mdps(40) == (51, 102)        # 40: 51 back at once


def test_firmware_lkas_press_in_low_speed_standby_disarms(hardware_forward):  # noqa: F811
  n = NativeFwd(hardware_forward, 20)
  n.steer(100)
  for _ in range(3):
    assert n.tx(0, True, driver=300)
  for _ in range(4):
    assert n.tx(0, False, driver=300)
  assert n.allowed and n.mdps()[0] == 20
  n.rx(button=True, driver=300)
  n.rx(driver=300)  # 0.4.1: on release
  assert not n.allowed
  n.tx(0, False, driver=300)
  assert n.mdps() == (20, 40)                                          # 0.3.17: disarmed, last request off: real speed


def test_firmware_torque_in_low_speed_standby_is_rejected(hardware_forward):  # noqa: F811
  n = NativeFwd(hardware_forward, 20)
  n.steer(100)
  for _ in range(3):
    assert n.tx(0, True, driver=300)
  for _ in range(4):
    assert n.tx(0, False, driver=300)
  assert not n.tx(3, False, driver=300) and not n.allowed
  assert n.mdps() == (20, 40)                                          # 0.3.17: disarmed, last accepted request off


def test_forward_audit_v16_skips_the_floor_check_only_around_driver_effort():
  from forward_audit import ForwardAudit
  a = ForwardAudit(20864, 0, 1, 16)
  ems = bytes([5, 0x22, 0x80, 0x0C, 0x77, 0x19, 30, 0x7F])
  a.feed(0x316, ems, 0, .05)
  assert a.expected[0, 0x316, 2] == 1                    # parked / not steering: floor audited
  a.feed(0x250, bytes([(1024 + 300) & 255, (1024 + 300) >> 8, 0, 0]), 2, .1)
  a.feed(0x316, ems, 0, .2)
  assert a.expected[0, 0x316, 2] == 1                    # within 0.5 s of driver effort: not counted
