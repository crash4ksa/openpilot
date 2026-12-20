"""0.3.14: host cap 250 with a 250-count PID scale, MDPS floor 51 km/h paused while the
driver steers, the 90-degree request cut, and the gear-unknown hold.

Software checks only. The host controller, interface, PID and carstate run against
the native build of the same HG safety C sources as the F4 image. Synthetic protocol
stimulus; nothing here shows how the MDPS responds.
"""
import math
from pathlib import Path
import re
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from bench_stack import NativeSafety, Stack, synthetic_inputs  # noqa: E402
from forward_audit import ForwardAudit  # noqa: E402
from opendbc.car import structs  # noqa: E402
from opendbc.car.can_definitions import CanData  # noqa: E402
from opendbc.car.hyundai_hg import beta_config as cfg, carcontroller, hg_controller  # noqa: E402
from opendbc.car.hyundai_hg.hg_controller import NEUTRAL_TEMPLATE, angle_cut, pack_request  # noqa: E402
from tests.test_bus_topology import hardware_forward  # noqa: E402,F401  (fixture)

HEADER = ROOT / "opendbc_repo/opendbc/safety/modes/hyundai_hg.h"
SAFETY = ROOT / "opendbc_repo/opendbc/safety/safety.h"
GEAR = structs.CarState.GearShifter


def tick(stack, i, target=None, curvature=-0.002, **kwargs):
  return stack.tick(synthetic_inputs(i, **kwargs), 1_000_000_000 + i * 10_000_000,
                    desired_curvature=curvature, target_override=target)


def arm(stack, **kwargs):
  for i in range(10):
    row = tick(stack, i, button=i == 5, **kwargs)
  assert row["c_controls_allowed"] and row["controller"]["armed"]


def frames_248(rows):
  out = []
  for r in rows:
    for f in r["frames"]:
      if f["id"] == 0x248:
        raw = int.from_bytes(bytes.fromhex(f["data"])[:3], "little")
        out.append({"torque": (raw & 0x7FF) - 1024, "request": bool(raw >> 12 & 1),
                    "accepted": f["c_safety_accepted"]})
  return out


def cut_runs(frames):
  """[(start_index, length)] of consecutive request-off frames."""
  runs, start = [], None
  for k, f in enumerate(frames + [{"request": True}]):
    if not f["request"] and start is None:
      start = k
    elif f["request"] and start is not None:
      runs.append((start, k - start)); start = None
  return runs


# --- configuration ------------------------------------------------------------------

def test_config_and_firmware_constants_agree():
  text, safety = HEADER.read_text(), SAFETY.read_text()
  assert (cfg.STEER_MAX, cfg.HOST_TORQUE_CAP, cfg.PID_TORQUE_SCALE) == (384, 250, 250)
  assert cfg.PID_GAIN_SCALE == 384 / 250 and cfg.SAFETY_PARAM == 12672
  assert ".max_torque = 384," in text  # firmware limit kept for future testing
  assert cfg.MDPS_EMS_SPEED_FLOOR_KPH == cfg.MDPS_CLU_SPEED_FLOOR_KPH == 51
  assert "#define HG_EMS_SPEED_FLOOR_KPH 51U" in text
  assert "#define HG_CLU_SPEED_FLOOR_KPH_RAW 102U" in text and "#define HG_CLU_SPEED_FLOOR_MPH_RAW 64U" in text
  assert math.ceil(51 / 1.609344) * 2 == 64  # 32 mph, the first whole mph at or above 51 km/h
  assert (cfg.MAX_ANGLE_DEG, cfg.MAX_ANGLE_FRAMES, cfg.MAX_ANGLE_CUT_FRAMES) == (85., 75, 2)
  assert "#define HG_REQ_MIN_VALID_FRAMES 75" in text and "#define HG_REQ_MAX_CUT_FRAMES 2" in text
  assert "#define HG_REQ_MIN_CUT_INTERVAL_US 700000U" in text
  fw_valid = int(re.search(r"#define HG_REQ_MIN_VALID_FRAMES (\d+)", text).group(1))
  fw_interval_us = int(re.search(r"#define HG_REQ_MIN_CUT_INTERVAL_US (\d+)U", text).group(1))
  # the host's request-on run between cuts and its cut period (78 frames at 10 ms) fit the firmware window
  assert cfg.MAX_ANGLE_FRAMES >= fw_valid
  assert (cfg.MAX_ANGLE_FRAMES + cfg.MAX_ANGLE_CUT_FRAMES + 1) * 10_000 - fw_interval_us >= 50_000
  # and the first cut comes at least 150 ms before the HG's measured 95 frames past 90 degrees
  assert 95 - (cfg.MAX_ANGLE_FRAMES + 1) >= 15
  assert safety.count("hg_speed_floor_active() &&") == 2
  assert cfg.GEAR_UNKNOWN_HOLD_S == 0.5


# --- H1 / H2: cap 250 and PID scale 250 ----------------------------------------------

@pytest.mark.parametrize("sign", [1, -1])
def test_full_request_is_250_and_reads_as_one(sign):
  s = Stack()
  arm(s)
  rows = [tick(s, i, target=sign * 1.) for i in range(10, 120)]
  values = [r["controller"]["applied_counts"] for r in rows]
  assert values[-1] == sign * 250 and max(abs(v) for v in values) == 250
  assert all(f["accepted"] for f in frames_248(rows))
  # applied / PID_TORQUE_SCALE == 1.0 at the cap, so openpilot no longer sees a safety limit there.
  assert not s.limited


def test_requests_under_250_are_unchanged_from_v0313_with_cap_250():
  for name in cfg.GAIN_PROFILES:
    old, new = cfg.GAIN_PROFILES[name], cfg.loaded_gains(name)
    for k in (0, 1):
      for error in (0.5, 2., 5., 9.):
        old_counts = min(250, round(old["kp"][k] * error * 384))
        new_counts = round(min(1., new["kp"][k] * error) * 250)
        assert old_counts == new_counts, (name, k, error)
      assert abs(new["ki"][k] * 250 - old["ki"][k] * 384) < 1e-12
    assert abs(new["kf"] * 250 - old["kf"] * 384) < 1e-15


def run_hard_curve(stack, frames=250):
  arm(stack)
  return [tick(stack, i, curvature=-0.02) for i in range(10, 10 + frames)]


def test_pid_now_reports_saturation_at_the_real_cap():
  s = Stack()
  rows = run_hard_curve(s)
  assert rows[-1]["controller"]["applied_counts"] in (250, -250)
  assert any(r["pid"].get("saturated") for r in rows)


def test_v0313_scale_with_cap_never_reported_saturation(monkeypatch):
  # v0.3.13 + hg_cap.py 250: PID scale 384, clamp 250, unscaled gains.
  monkeypatch.setattr(cfg, "PID_GAIN_SCALE", 1.)
  monkeypatch.setattr(carcontroller, "PID_TORQUE_SCALE", 384)
  s = Stack()
  rows = run_hard_curve(s)
  assert rows[-1]["controller"]["applied_counts"] in (250, -250)
  assert not any(r["pid"].get("saturated") for r in rows)


# --- H3 + F3: 90-degree request cut, host and firmware together -----------------------

def test_angle_cut_is_opendbc_common_fault_avoidance_with_75_frames():
  frames, bits = 0, []
  for _ in range(200):
    frames, bit = angle_cut(True, True, frames)
    bits.append(bit)
  assert bits[:75] == [True] * 75 and bits[75:77] == [False, False]
  assert bits[77:152] == [True] * 75 and bits[152:154] == [False, False]
  assert angle_cut(False, True, 50) == (0, True) and angle_cut(True, False, 50) == (0, False)


@pytest.mark.parametrize("sign", [1, -1])
def test_host_pauses_past_85_degrees_instead_of_cutting(sign):
  # v0.3.14 cut the request bit for 2 frames after 75 frames past 85; the Dec 19 log
  # showed the cut does not reset the MDPS's timer. 0.3.19 (test_v0319.py) releases
  # the torque at the normal rate and then pauses (request off, zero torque), staying
  # engaged; no cut is sent.
  s = Stack()
  arm(s)
  rows = [tick(s, i, target=sign * .6) for i in range(10, 60)]
  rows += [tick(s, i, target=sign * .6, angle_deg=sign * 120.) for i in range(60, 460)]
  f = frames_248(rows)
  assert all(x["accepted"] for x in f)
  assert all(r["c_controls_allowed"] and r["controller"]["armed"] for r in rows)
  past = f[50:]
  on = [x for x in past if x["request"]]
  assert len(on) <= 150 // 5 + 1 and all(abs(b["torque"]) <= abs(a["torque"]) for a, b in zip(on, on[1:]))
  assert not any(x["request"] for x in past[len(on):]) and all(x["torque"] == 0 for x in past[len(on):])
  assert s.ci.CS.hg.angle_cuts == 0 and s.ci.CS.hg.angle_pauses == 1


def test_no_cut_below_85_degrees():
  s = Stack()
  arm(s)
  rows = [tick(s, i, target=.6, angle_deg=84.9) for i in range(10, 400)]
  assert all(x["request"] and x["accepted"] for x in frames_248(rows)[1:])


def test_driver_steered_turn_past_85_uses_standby_not_cuts():
  # Dec 18, 264.9 s: driver steering hard (475..702 counts) at 308 degrees, request
  # bit on with zero torque for 0.95 s -> MDPS fault. 0.3.15: the request bit is
  # off (standby) for the whole hand-steered turn past 85 degrees.
  s = Stack()
  arm(s)
  rows = [tick(s, i, target=.6) for i in range(10, 40)]
  rows += [tick(s, i, target=.6, angle_deg=300., driver=500) for i in range(40, 300)]
  f = frames_248(rows)
  assert all(x["accepted"] for x in f)
  assert all(r["c_controls_allowed"] and r["controller"]["armed"] for r in rows)
  paused = f[31:]                       # host pause starts on the first frame with driver 500
  assert not any(x["request"] for x in paused) and all(x["torque"] == 0 for x in paused)


def test_pack_request_refuses_torque_with_the_bit_clear_unless_cutting():
  with pytest.raises(ValueError):
    pack_request(NEUTRAL_TEMPLATE, 40, False, 3)
  data = pack_request(NEUTRAL_TEMPLATE, 40, False, 3, cut=True)
  raw = int.from_bytes(data[:3], "little")
  assert (raw & 0x7FF) - 1024 == 40 and not raw >> 12 & 1


# --- F3 firmware boundaries (native C only) -------------------------------------------

class Native:
  """Armed native HG safety driven frame by frame at a chosen period."""

  def __init__(self, period_us=10_000):
    self.s, self.lib = NativeSafety(), None
    self.lib = self.s.lib
    self.period, self.now, self.i, self.seq = period_us, 3_000_000, 0, 0
    for _ in range(10):
      self.rx(button=self.i == 5)
    assert self.lib.get_controls_allowed()

  def rx(self, **kwargs):
    self.now += self.period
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

  def hud(self, state):
    return bool(self.lib.safety_tx_hook(self.s.packet(0x3A0, bytes([state]) + bytes(7), 0)))

  def steer(self, frames, torque=40, **kwargs):
    """Request-on frames ramping to `torque` at 4 counts per frame."""
    value = 0
    for _ in range(frames):
      assert self.tx(value, True, **kwargs)
      value = min(torque, value + 4)
    return value

  @property
  def allowed(self):
    return bool(self.lib.get_controls_allowed())


def test_firmware_refuses_a_cut_before_75_request_frames():
  n = Native()
  t = n.steer(74)
  assert not n.tx(t, False) and not n.allowed


@pytest.mark.parametrize("torque", [40, 0])
def test_firmware_allows_two_cut_frames_and_never_a_third(torque):
  n = Native()
  t = n.steer(100, torque)
  assert n.tx(t, False) and n.allowed
  assert n.tx(t, False) and n.allowed
  if torque:
    assert not n.tx(t, False) and not n.allowed     # torque in a third frame: rejected
  else:
    assert n.tx(0, False) and not n.allowed         # zero third frame: an ordinary cancel


def test_firmware_returns_from_a_cut_without_restarting():
  n = Native()
  t = n.steer(100)
  assert n.tx(t, False) and n.tx(t, False)
  assert n.tx(t + 4, True) and n.allowed
  assert n.steer(120, 80) == 80 and n.allowed
  assert n.tx(80, False) and n.allowed               # next cut after >= 75 frames and >= 700 ms


def test_firmware_refuses_cuts_closer_than_700_ms():
  n = Native(period_us=8_500)                          # 77 frames = 655 ms < 700 ms
  t = n.steer(100)
  assert n.tx(t, False) and n.tx(t, False)
  for _ in range(75):
    assert n.tx(t, True)
  assert not n.tx(t, False) and not n.allowed


def test_cut_torque_still_obeys_the_rate_limit():
  n = Native()
  t = n.steer(100)
  assert not n.tx(t + 12, False) and not n.allowed


def test_cut_needs_an_armed_session():
  n = Native()
  t = n.steer(100)
  n.rx(gear=0)                                         # park: firmware disarms on its own
  assert not n.allowed and not n.tx(t, False)


def test_hud_lane_state_stays_valid_during_a_cut():
  n = Native()
  t = n.steer(100)
  assert n.tx(t, False)
  assert n.hud(2)


def test_host_cancel_after_a_long_session_disarms_by_the_third_frame():
  n = Native()
  n.steer(100, 0)
  assert n.tx(0, False) and n.allowed                  # read as a cut
  assert n.tx(0, False) and n.allowed
  assert n.tx(0, False) and not n.allowed              # cancel takes effect, 20 ms later


# --- F1 + F2: floor 51, real speed during the driver pause (native forwarding) -------

T0 = 1_000_000


def feed(s, start, count, **kwargs):
  for i in range(start, start + count):
    s.lib.set_timer(T0 + i * 10_000)
    for f in synthetic_inputs(i, **kwargs):
      if f.src in (0, 1, 2):
        s.lib.safety_rx_hook(s.packet(f.address, f.dat, f.src))
  return start + count


def ems_to_mdps(s, speed):
  payload = bytes([5, 0x22, 0x80, 0x0C, 0x77, 0x19, speed, 0x7F])
  s.lib.hardware_forward_input(s.packet(0x316, payload, 0))
  assert s.lib.forwarded_mask() == 4 and s.lib.forwarded_checksum_ok(2)
  return s.lib.forwarded_byte(2, 6)


def clu_to_mdps(s, speed, mph=False):
  raw = round(speed * 2)
  payload = bytearray((raw << 8).to_bytes(8, "little"))
  if mph:
    payload[0] |= 64
  s.lib.hardware_forward_input(s.packet(0x4F0, bytes(payload), 0))
  assert s.lib.forwarded_mask() == 4
  b = [s.lib.forwarded_byte(2, i) for i in range(3)]
  return ((b[0] | b[1] << 8 | b[2] << 16) >> 8) & 511


@pytest.mark.parametrize("speed,expected", [(0, 51), (30, 51), (45, 51), (50, 51), (51, 51), (52, 52), (70, 70)])
def test_floor_is_51_kmh(hardware_forward, speed, expected):
  s = hardware_forward
  feed(s, 0, 30, speed_kph=speed)
  assert ems_to_mdps(s, speed) == expected
  assert clu_to_mdps(s, speed) == max(expected, speed) * 2


def test_mph_cluster_floor_is_32_mph(hardware_forward):
  s = hardware_forward
  feed(s, 0, 30, speed_kph=20)
  assert clu_to_mdps(s, 20, mph=True) == 64 and clu_to_mdps(s, 40, mph=True) == 80


@pytest.mark.parametrize("sign", [1, -1])
def test_floor_stays_on_during_the_driver_pause(hardware_forward, sign):
  # 0.3.15: the floor applies all the time. 0.3.16: a pause alone still keeps it; only a
  # low-speed standby pauses it (tests/test_v0316.py).
  s = hardware_forward
  i = feed(s, 0, 30, speed_kph=30)
  assert ems_to_mdps(s, 30) == 51 and clu_to_mdps(s, 30) == 102
  i = feed(s, i, 5, speed_kph=30, driver=160 * sign)
  assert ems_to_mdps(s, 30) == 51 and clu_to_mdps(s, 30) == 102
  i = feed(s, i, 30, speed_kph=30, driver=50 * sign)
  assert ems_to_mdps(s, 30) == 51 and clu_to_mdps(s, 30) == 102


def test_effort_below_150_never_suspends_the_floor(hardware_forward):
  s = hardware_forward
  i = feed(s, 0, 30, speed_kph=20)
  feed(s, i, 40, speed_kph=20, driver=149)
  assert ems_to_mdps(s, 20) == 51 and clu_to_mdps(s, 20) == 102


@pytest.mark.parametrize("speed", [0, 1, 45, 50])
def test_mdps_copy_is_floored_while_the_driver_steers(hardware_forward, speed):
  s = hardware_forward
  i = feed(s, 0, 30, speed_kph=speed)
  feed(s, i, 5, speed_kph=speed, driver=-200)
  payload = bytes([5, 0x22, 0x80, 0x0C, 0x77, 0x19, speed, 0x7F])
  s.lib.hardware_forward_input(s.packet(0x316, payload, 0))
  assert bytes(s.lib.forwarded_byte(2, k) for k in range(8)) == payload[:6] + bytes([51]) + payload[7:]


def test_forward_audit_v14_expects_51_and_skips_the_pause():
  a = ForwardAudit(12672, 0, 1, 14)
  ems = bytes([5, 0x22, 0x80, 0x0C, 0x77, 0x19, 30, 0x7F])
  assert a.copied_data(0x316, ems, 0, 2)[6] == 51
  clu = (60 << 8).to_bytes(8, "little")
  assert (int.from_bytes(a.copied_data(0x4F0, clu, 0, 2)[:3], "little") >> 8) & 511 == 102
  a.feed(0x250, bytes([(1024 + 160) & 255, (1024 + 160) >> 8, 0, 0]), 2, .1)
  a.feed(0x316, ems, 0, .2)                       # driver effort 0.1 s ago: not audited
  assert a.expected[0, 0x316, 2] == 0
  a.feed(0x316, ems, 0, .7)                       # 0.6 s later: audited again
  assert a.expected[0, 0x316, 2] == 1


# --- H4: gear "unknown" while shifting out of N -------------------------------------

def gear_frames(i, raw):
  return [CanData(0x59B, bytes([0, raw, 0, 0, 0, 0, 0, 0]), 0) if f.address == 0x59B else f
          for f in synthetic_inputs(i)]


def run_gears(gears):
  s = Stack()
  out = []
  for i, raw in enumerate(gears):
    cs, _ = s.ci.update([(1_000_000_000 + i * 10_000_000, gear_frames(i, raw))])
    out.append((cs.gearShifter, cs.vehicleSensorsInvalid))
  return out


def test_short_unknown_gear_keeps_the_last_gear_and_valid_sensors():
  out = run_gears([6] * 20 + [1] * 45 + [5] * 20)        # N, 0.45 s unknown, D
  assert not any(invalid for _, invalid in out)
  assert all(g == GEAR.neutral for g, _ in out[20:65]) and out[-1][0] == GEAR.drive


def test_unknown_gear_longer_than_half_a_second_is_still_reported():
  out = run_gears([6] * 20 + [1] * 80)
  assert not any(invalid for _, invalid in out[:70])
  assert out[-1] == (GEAR.unknown, True)


def test_unknown_gear_with_no_known_gear_is_reported_at_once():
  out = run_gears([1] * 10)
  assert all(g == GEAR.unknown and invalid for g, invalid in out)
