"""0.3.17: real speed when not engaged, and a brake-release tolerance of 200 ms.

1. The MDPS speed floor (51 km/h) applies only while the port is engaged. Not engaged,
   the MDPS gets the car's real speed, as without the port. After a disengagement the
   floor stays until the Panda has accepted a frame with the request bit off, so the
   MDPS never sees a real speed below 51 with the last request on. Arming below
   55 km/h starts with 300 ms of request-off frames (arm settle), so the request comes
   only after 51 km/h has been shown for 300 ms, as after a v0.3.16 floor pause.
2. Route 00000028 disengaged twice on brake release: the ABS brake bit (0x430) drops
   about 50 ms before the engine brake switch (0x329), and the Panda and the comma
   disarmed when the two disagreed for more than 50 ms. Both now allow 200 ms.

Same checks as test_v0316: the comma code, the native build of the F4 safety C sources
and its gateway, the two MDPS rules on every frame. Software checks only.
"""
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from bench_stack import CanData, Stack, synthetic_inputs  # noqa: E402
from opendbc.car.hyundai_hg import beta_config as cfg, hg_controller, selection  # noqa: E402
from tests.test_bus_topology import hardware_forward, hardware_forward_idle  # noqa: E402,F401  (fixtures)
from tests.test_v0314 import clu_to_mdps, ems_to_mdps, frames_248  # noqa: E402
from tests.test_v0316 import FWD_CDEF, SETTLE_FRAMES, NativeFwd, check_rules  # noqa: E402

HEADER = ROOT / "opendbc_repo/opendbc/safety/modes/hyundai_hg.h"
RELEASES = json.loads((ROOT / "tests/fixtures/route00000028_brake_releases.json").read_text())["releases"]


@pytest.fixture
def fwd_stack(hardware_forward):  # noqa: F811
  s = Stack()
  s.safety.ffi.cdef(FWD_CDEF)
  return s


def frames(i, engine=None, abs_brake=None, **kwargs):
  """synthetic_inputs with the two brake signals set separately (None: as `brake`)."""
  out = []
  for f in synthetic_inputs(i, **kwargs):
    if f.address == 0x329 and engine is not None:
      f = CanData(0x329, bytes([0, 0, 0, 0, 2 if engine else 1, 0, 0, 0]), 0)
    elif f.address == 0x430 and abs_brake is not None:
      f = CanData(0x430, bytes([0, 0, 0, 0, 0, 64 if abs_brake else 0, 0, 0]), 0)
    out.append(f)
  return out


def run(s, plan, start=0):
  """Each plan entry: tick kwargs (+ engine/abs_brake/target). Records what the MDPS is sent."""
  out = []
  for k, kw in enumerate(plan):
    kw = dict(kw)
    target = kw.pop("target", .3)
    real = kw.get("speed_kph", 60.)
    i = start + k
    row = s.tick(frames(i, **kw), 1_000_000_000 + i * 10_000_000, desired_curvature=-0.002, target_override=target)
    f = frames_248([row])
    out.append({"request": f[-1]["request"], "torque": f[-1]["torque"], "accepted": all(x["accepted"] for x in f),
                "allowed": row["c_controls_allowed"], "armed": row["controller"]["armed"],
                "ems": ems_to_mdps(s.safety, int(real)), "clu": clu_to_mdps(s.safety, real), "real": real,
                "reason": row["controller"]["reason"]})
  return out


def press(k, at=5):
  return k == at


# --- configuration ------------------------------------------------------------------

def test_config_and_firmware_agree():
  text = HEADER.read_text()
  assert selection.BUILD_ID.startswith(("HG-LATERAL-BETA-0.3.", "HG-DUAL-SPAS-LKAS-0.4."))  # 0.3.18 keeps this firmware
  # v0.3.19 builds on it, and the dual image (0.4.0) on v0.3.19
  assert any(b in (ROOT / "panda/SConscript").read_text() for b in ('BUILDER = "HG-BETA384-v0.3.', 'BUILDER = "HG-DUAL-SPAS-LKAS-v0.4.'))
  assert cfg.MDPS_SPEED_FLOOR_ONLY_WHILE_ENGAGED and cfg.ARM_SETTLE_MAX_KPH == 55. and cfg.BRAKE_DISAGREE_S == .2
  assert "#define HG_BRAKE_DISAGREE_US 200000U" in text and hg_controller.BRAKE_DISAGREE_US == 200_000
  assert "get_ts_elapsed(now, hg_brake_disagreement_since) <= HG_BRAKE_DISAGREE_US" in text
  assert hg_controller.ARM_SETTLE_MAX_SPEED_RAW == 1760
  carstate = (ROOT / "opendbc_repo/opendbc/car/hyundai_hg/carstate.py").read_text()
  assert "int(BRAKE_DISAGREE_S * 1e9)" in carstate and "> 50_000_000" not in carstate
  # The arm settle ends inside the Panda's 500 ms from arming to the first request.
  assert hg_controller.FLOOR_SETTLE_US == 300_000 < hg_controller.ARM_WAIT_US == 500_000
  body = text[text.index("static bool hg_speed_floor_active(void) {"):]
  body = body[:body.index("\n}\n")]
  assert body.index("if (hg_last_request)") < body.index("else if (!controls_allowed)")


# --- not engaged: real speed -----------------------------------------------------------

@pytest.mark.parametrize("speed", [0, 20, 44, 50])
def test_not_engaged_the_mdps_gets_the_real_speed(hardware_forward_idle, speed):  # noqa: F811
  s = hardware_forward_idle
  lib = s.lib
  now = 3_000_000
  for i in range(10):
    now += 10_000
    lib.set_timer(now)
    for f in synthetic_inputs(i, speed_kph=speed):
      lib.safety_rx_hook(s.packet(f.address, f.dat, f.src))
  assert not lib.get_controls_allowed()
  assert (ems_to_mdps(s, speed), clu_to_mdps(s, speed)) == (speed, 2 * speed)


def test_comma_idle_shows_real_speed_and_sends_request_off(fwd_stack):
  s = fwd_stack
  rec = run(s, [dict(speed_kph=20.)] * 60)
  check_rules(rec)
  assert all(not r["allowed"] and not r["request"] and r["ems"] == 20 and r["clu"] == 40 for r in rec)


# --- arming: 51 at once, the request 300 ms later ----------------------------------------

@pytest.mark.parametrize("speed", [5., 20., 44., 54.])
def test_arming_below_55_shows_51_then_requests_after_the_settle(fwd_stack, speed):
  s = fwd_stack
  rec = run(s, [dict(speed_kph=speed, button=press(k)) for k in range(90)])
  check_rules(rec)
  armed_at = next(k for k, r in enumerate(rec) if r["allowed"])
  assert armed_at == 6  # 0.4.1: pressed at 5, engaged on the release at 6
  assert all(r["ems"] == int(speed) for r in rec[:armed_at])           # not engaged: real speed
  assert all(r["ems"] == max(51, int(speed)) and r["clu"] == max(102, 2 * speed) for r in rec[armed_at:])
  first = next(k for k, r in enumerate(rec) if r["request"])
  assert first - armed_at >= SETTLE_FRAMES and first - armed_at <= SETTLE_FRAMES + 2
  assert all(r["reason"] == "arm_settle" for r in rec[armed_at + 1:first])
  assert all(r["allowed"] and r["accepted"] for r in rec[armed_at:])
  assert all(r["request"] for r in rec[first:]) and s.ci.CS.hg.arm_settles == 1


@pytest.mark.parametrize("speed", [56., 80.])
def test_arming_above_55_requests_at_once(fwd_stack, speed):
  s = fwd_stack
  rec = run(s, [dict(speed_kph=speed, button=press(k)) for k in range(40)])
  check_rules(rec)
  first = next(k for k, r in enumerate(rec) if r["request"])
  assert first <= 7 and s.ci.CS.hg.arm_settles == 0                    # speed already >= 51: no settle
  assert all(r["ems"] == int(speed) for r in rec)


# --- disengaging: 51 until the request is off ---------------------------------------------

@pytest.mark.parametrize("speed", [15., 30.])
def test_lkas_press_while_steering_returns_real_speed_after_the_request_is_off(fwd_stack, speed):
  s = fwd_stack
  plan = ([dict(speed_kph=speed, button=press(k)) for k in range(100)] +
          [dict(speed_kph=speed, button=press(k, 0)) for k in range(60)])
  rec = run(s, plan)
  check_rules(rec)
  off = 101  # 0.4.1: pressed at 100 (still steering), disengaged on the release at 101
  assert rec[off - 1]["request"] and rec[off - 1]["allowed"]
  assert not rec[off]["allowed"]
  real = next(k for k in range(off, len(rec)) if rec[k]["ems"] == int(speed))
  assert real - off <= 3                                               # real speed within 3 frames
  assert all(not r["request"] and r["ems"] == int(speed) for r in rec[real:])


def test_firmware_keeps_51_after_a_disarm_until_a_request_off_frame(hardware_forward):  # noqa: F811
  n = NativeFwd(hardware_forward, 20)
  assert n.mdps() == (51, 102)                                         # armed, before any request
  n.steer(100)
  n.rx(button=True)
  n.rx()                                                               # 0.4.1: on release
  assert not n.allowed
  assert n.mdps() == (51, 102)                                         # last request on: 51 kept
  assert not n.tx(-18, True)                                           # torque after the disarm: rejected
  n.seq = (n.seq - 1) & 15                                             # the rejected frame used no counter
  assert n.mdps() == (51, 102)                                         # rejected frame changes nothing
  assert n.tx(0, True)                                                 # shutdown zero frame, request on
  assert n.mdps() == (51, 102)
  assert n.tx(0, False)                                                # request off accepted
  assert n.mdps() == (20, 40)                                          # now the real speed
  for _ in range(20):
    assert n.tx(0, False)
  assert n.mdps() == (20, 40)


def test_firmware_arm_wait_disarm_returns_real_speed(hardware_forward):  # noqa: F811
  n = NativeFwd(hardware_forward, 20)
  assert n.mdps() == (51, 102)
  for _ in range(55):                                                  # no request within 500 ms
    n.tx(0, False)
  assert not n.allowed and n.mdps() == (20, 40)


# --- brake signals: 200 ms ----------------------------------------------------------------

def brake_plan(speed, engine, abs_brake):
  return [dict(speed_kph=speed, engine=e, abs_brake=a) for e, a in zip(engine, abs_brake)]


@pytest.mark.parametrize("lagging", ["engine", "abs"])
@pytest.mark.parametrize("frames_apart,kept", [(5, True), (15, True), (20, True), (21, False), (30, False)])
def test_brake_signal_disagreement_boundary(fwd_stack, lagging, frames_apart, kept):
  s = fwd_stack
  run(s, [dict(speed_kph=30., button=press(k)) for k in range(100)])
  assert s.ci.CS.hg.armed
  pressed = [True] * 30
  first, second = [True] * frames_apart + [False] * 40, [False] * (frames_apart + 40)
  engine, abs_brake = (first, second) if lagging == "engine" else (second, first)
  plan = brake_plan(30., pressed + engine, pressed + abs_brake)
  rec = run(s, plan, start=100)
  check_rules(rec)
  ok = all(r["allowed"] and r["armed"] for r in rec)
  assert ok == kept
  if kept:
    assert rec[-1]["request"] and rec[-1]["ems"] == 51
  else:
    assert not rec[-1]["allowed"] and not rec[-1]["armed"]
    assert rec[-1]["ems"] == 30                                        # disengaged: real speed


def test_brake_pressed_with_both_signals_keeps_steering(fwd_stack):
  s = fwd_stack
  run(s, [dict(speed_kph=30., button=press(k)) for k in range(100)])
  rec = run(s, [dict(speed_kph=30., brake=True)] * 200 + [dict(speed_kph=30.)] * 50, start=100)
  check_rules(rec)
  assert all(r["allowed"] and r["armed"] and r["request"] for r in rec)


@pytest.mark.parametrize("release", range(len(RELEASES)))
@pytest.mark.parametrize("stretch", [1, 3])
def test_replay_route_00000028_brake_releases(fwd_stack, release, stretch):
  """Both brake releases that disengaged route 00000028, 10 ms samples of 0x329 and
  0x430 (stretch 3: every disagreement three times as long, up to 150 ms)."""
  r = RELEASES[release]
  engine, abs_brake = [], []
  for e, a in zip(r["engine"], r["abs"]):
    n = stretch if e != a else 1
    engine += [bool(e)] * n
    abs_brake += [bool(a)] * n
  assert any(e != a for e, a in zip(engine, abs_brake))
  s = fwd_stack
  speed = r["speed_kph"]
  run(s, [dict(speed_kph=speed, button=press(k)) for k in range(100)])
  rec = run(s, brake_plan(speed, engine, abs_brake) + [dict(speed_kph=speed)] * 30, start=100)
  check_rules(rec)
  assert all(x["allowed"] and x["armed"] and x["accepted"] for x in rec)
  assert rec[-1]["request"]


class NativeBrake(NativeFwd):
  """NativeFwd with the two brake signals settable per frame."""

  def rx(self, **kwargs):
    kwargs.setdefault("speed_kph", self.speed)
    self.now += 10_000
    self.lib.set_timer(self.now)
    for f in frames(self.i, **kwargs):
      if f.src in (0, 1, 2):
        self.lib.safety_rx_hook(self.s.packet(f.address, f.dat, f.src))
    self.i += 1


@pytest.mark.parametrize("lagging", ["engine", "abs"])
@pytest.mark.parametrize("disagreeing,kept", [(20, True), (21, False)])   # 20 frames: they agree again 200 ms later
def test_firmware_brake_disagreement_boundary(hardware_forward, lagging, disagreeing, kept):  # noqa: F811
  n = NativeBrake(hardware_forward, 30)
  n.steer(100)
  split = {"engine": True, "abs_brake": False} if lagging == "engine" else {"engine": False, "abs_brake": True}
  for _ in range(disagreeing):
    n.tx(0, True, **split)
  assert n.allowed                                                     # last split sample: at most 200 ms
  n.tx(0, True, brake=False)                                           # they agree again 10 ms later
  assert n.allowed == kept


# --- forward audit -------------------------------------------------------------------------

def test_forward_audit_v17_expects_real_speed_unless_a_request_is_recent():
  from forward_audit import ForwardAudit
  a = ForwardAudit(20864, 0, 2, 17)
  ems = bytes([5, 0x22, 0x80, 0x0C, 0x77, 0x19, 30, 0x7F])
  a.feed(0x316, ems, 0, .05)
  assert a.expected[0, 0x316, 2] == 1
  assert (2, 0x316, ems) in a.pending                    # not engaged: copied unchanged (30 km/h)
  a.feed(0x248, bytes([0, 0x14, 0, 0x14]), 130, .1)      # a request-on frame was sent
  a.feed(0x316, ems, 0, .2)
  assert a.expected[0, 0x316, 2] == 1                    # within 1 s of a request: not audited
  a.feed(0x316, ems, 0, 1.2)
  assert a.expected[0, 0x316, 2] == 2                    # 1.1 s after: real speed again
  b = ForwardAudit(20864, 0, 1, 17)
  b.feed(0x248, bytes([0, 0x04, 0, 0x04]), 130, .1)      # request-off frames do not count
  b.feed(0x316, ems, 0, .2)
  assert b.expected[0, 0x316, 2] == 1
