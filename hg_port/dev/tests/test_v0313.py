"""0.3.13: slower torque release, firmware-required release under driver load, cruise fix.

Software checks only: the host controller, interface and carstate run against the
native build of the HG safety C code. They do not prove how the MDPS responds.
"""
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from bench_stack import Stack, synthetic_inputs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai_hg import beta_config as cfg
from opendbc.car.hyundai_hg import hg_controller


@pytest.fixture
def stack(monkeypatch):
  # 0.3.14 caps host requests at 250 counts (tests/test_v0314.py). These 0.3.13
  # checks keep exercising the release and driver-limit logic over the firmware's
  # unchanged 384-count range, so the host cap and PID scale are lifted here.
  from opendbc.car.hyundai_hg import carcontroller
  monkeypatch.setattr(carcontroller, "PID_TORQUE_SCALE", cfg.STEER_MAX)
  monkeypatch.setattr(hg_controller, "REQUEST_CAP", cfg.STEER_MAX)
  return Stack()


def tick(stack, i, target=None, **kwargs):
  return stack.tick(synthetic_inputs(i, **kwargs), 1_000_000_000 + i * 10_000_000,
                    desired_curvature=-0.002, target_override=target)


def arm(stack):
  for i in range(10):
    row = tick(stack, i, button=i == 5)
  assert row["c_controls_allowed"] and row["controller"]["armed"]


def applied(rows):
  return [r["controller"]["applied_counts"] for r in rows]


def all_accepted(rows):
  return all(f["c_safety_accepted"] for r in rows for f in r["frames"])


def steps(values):
  return [b - a for a, b in zip(values, values[1:])]


def test_config_values():
  # 0.3.15: build-up 5 and release 5 (were 4 and 3), tested on the car on Dec 18.
  assert (cfg.STEER_DELTA_UP, cfg.STEER_DELTA_DOWN, cfg.STEER_DELTA_DOWN_FIRMWARE) == (5, 5, 6)
  assert hg_controller.RATE_DOWN == 5 and hg_controller.RATE_DOWN_FIRMWARE == 6


@pytest.mark.parametrize("sign", [1, -1])
def test_release_is_the_host_rate_without_driver_input(stack, sign):
  arm(stack)
  rows = [tick(stack, i, target=sign * 1.) for i in range(10, 120)]
  assert applied(rows)[-1] == sign * 384
  rows = [tick(stack, i, target=0.) for i in range(120, 260)]
  values = applied(rows)
  release = [abs(d) for d in steps([sign * 384] + values) if d]
  # 384 is not a multiple of 5: every step is the host rate except a smaller last one.
  assert release and set(release[:-1]) == {cfg.STEER_DELTA_DOWN} and 0 < release[-1] <= cfg.STEER_DELTA_DOWN
  assert values[-1] == 0 and all_accepted(rows)
  # 384 -> 0 takes ceil(384 / 5) = 77 frames (0.77 s) at 5 counts per frame (0.3.15).
  assert values.index(0) == -(-384 // cfg.STEER_DELTA_DOWN) - 1


@pytest.mark.parametrize("sign", [1, -1])
def test_build_rate_is_the_host_rate(stack, sign):
  arm(stack)
  start = stack.ci.CC.debug["applied_counts"]
  values = [start] + applied([tick(stack, i, target=sign * 1.) for i in range(10, 160)])
  assert values[-1] == sign * 384
  growing = [abs(b) - abs(a) for a, b in zip(values, values[1:]) if abs(b) > abs(a)]
  falling = [abs(a) - abs(b) for a, b in zip(values, values[1:]) if abs(b) < abs(a)]
  assert set(growing[:-1]) == {cfg.STEER_DELTA_UP} and 0 < growing[-1] <= cfg.STEER_DELTA_UP
  assert all(d <= cfg.STEER_DELTA_DOWN for d in falling)


def test_reversal_releases_then_builds_at_the_host_rates(stack):
  arm(stack)
  for i in range(10, 120):
    tick(stack, i, target=1.)
  rows = [tick(stack, i, target=-1.) for i in range(120, 360)]
  values = applied(rows)
  zero = values.index(0)
  down = steps([384] + values[:zero + 1])
  assert set(down[:-1]) == {-cfg.STEER_DELTA_DOWN} and -cfg.STEER_DELTA_DOWN <= down[-1] < 0
  up = [d for d in steps(values[zero:]) if d]
  assert set(up[:-1]) == {-cfg.STEER_DELTA_UP} and -cfg.STEER_DELTA_UP <= up[-1] < 0
  assert values[-1] == -384 and all_accepted(rows)


@pytest.mark.parametrize("driver", [-60, -90, -120, -140])
def test_opposing_driver_uses_firmware_rate_and_every_frame_is_accepted(stack, driver):
  arm(stack)
  for i in range(10, 120):
    tick(stack, i, target=1.)
  rows = [tick(stack, i, target=1., driver=driver) for i in range(120, 200)]
  values = applied(rows)
  bound = 384 - (abs(driver) - 50) * 2
  assert all_accepted(rows)
  assert values[-1] == bound
  if bound < 384 - 3:
    assert -6 in steps([384] + values)


def test_driver_ramping_against_the_wheel_is_always_accepted(stack):
  arm(stack)
  for i in range(10, 120):
    tick(stack, i, target=1.)
  rows = []
  for k, i in enumerate(range(120, 260)):
    rows.append(tick(stack, i, target=1., driver=-min(145, 2 * k)))
  assert all_accepted(rows)
  assert applied(rows)[-1] <= 384 - (145 - 50) * 2


def test_slow_release_alone_would_break_the_firmware_driver_rule(stack, monkeypatch):
  """Why release_step() exists: always releasing at 3 is rejected by the C safety."""
  monkeypatch.setattr(hg_controller, "release_step", lambda previous, driver: hg_controller.RATE_DOWN)
  arm(stack)
  for i in range(10, 120):
    tick(stack, i, target=1.)
  rows = [tick(stack, i, target=1., driver=-120) for i in range(120, 200)]
  assert not all_accepted(rows)


def test_driver_pushing_the_same_way_keeps_the_slow_release(stack):
  arm(stack)
  for i in range(10, 120):
    tick(stack, i, target=1.)
  rows = [tick(stack, i, target=0., driver=120) for i in range(120, 300)]
  values = applied(rows)
  rel = [abs(d) for d in steps([384] + values) if d]
  assert set(rel[:-1]) == {cfg.STEER_DELTA_DOWN} and 0 < rel[-1] <= cfg.STEER_DELTA_DOWN
  assert all_accepted(rows)


@pytest.mark.parametrize("previous,driver,expected", [
  # bound = 384 - (|driver| - 50) * 2 when the driver pushes against the torque;
  # 6 only when releasing at the host rate (D) would leave the torque above that bound.
  (300, 0, "D"), (300, 40, "D"), (300, -40, "D"), (300, -60, "D"), (300, -90, "D"),
  (300, -100, 6), (-300, 100, 6), (-300, -100, "D"), (200, -140, "D"), (250, -140, 6),
  (0, -140, "D"),
])
def test_release_step_table(previous, driver, expected):
  expected = cfg.STEER_DELTA_DOWN if expected == "D" else expected
  assert hg_controller.release_step(previous, driver) == expected


# --- cruise display (0x420) -------------------------------------------------------

def inputs_with_cruise(i, cruise_raw):
  frames = synthetic_inputs(i)
  return [CanData(0x420, bytes([cruise_raw, (i & 15) << 4, 0, 0, 0, 0, 0, 0]), 0) if f.address == 0x420 else f
          for f in frames]


@pytest.mark.parametrize("cruise_raw,available,enabled", [
  (0x00, False, False), (0x20, True, False), (0x28, True, True),
  (0x30, True, False), (0x68, True, False), (0x70, True, False),
])
def test_cruise_display_values_never_mark_sensors_invalid(stack, cruise_raw, available, enabled):
  cs = None
  for i in range(20):
    cs, _ = stack.ci.update([(1_000_000_000 + i * 10_000_000, inputs_with_cruise(i, cruise_raw))])
  assert cs.cruiseState.available is available
  assert cs.cruiseState.enabled is enabled
  assert not cs.vehicleSensorsInvalid


def test_cruise_byte_0x68_while_steering_keeps_the_request(stack):
  """The 0.4.6 drive disengaged when this byte went to 0x68 (cruise used)."""
  arm(stack)
  rows = []
  for i in range(10, 200):
    frames = inputs_with_cruise(i, 0x68 if i >= 100 else 0x20)
    rows.append(stack.tick(frames, 1_000_000_000 + i * 10_000_000, desired_curvature=-0.002, target_override=0.3))
  assert all(r["controller"]["request_active"] for r in rows[5:])
  assert all_accepted(rows)
