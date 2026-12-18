import json
from pathlib import Path

import pytest

from bench_stack import Stack, synthetic_inputs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai_hg.hg_controller import pack_request, checksum_ok
from tests.test_beta import arm, tick

RECORDED = json.loads((Path(__file__).parent / "fixtures/recorded_bit13.json").read_text())


@pytest.mark.parametrize("torque,active", [(0, False), (0, True), (-23, True), (7, True), (-384, True), (384, True)])
def test_recorded_camera_flags_are_not_copied_into_owned_command(torque, active):
  for sample in RECORDED["camera_flag13_samples"]:
    template = bytes.fromhex(sample["hex"])
    assert checksum_ok(0x248, template) and int.from_bytes(template[:3], "little") & 8192
    encoded = pack_request(template, torque, active, 9)
    raw = int.from_bytes(encoded[:3], "little")
    assert not raw & 8192
    assert (raw & 2047) - 1024 == torque and bool(raw & 4096) is active
    assert raw & 0xFC0800 == int.from_bytes(template[:3], "little") & 0xFC0800
    assert checksum_ok(0x248, encoded)


def with_flag13(data):
  raw = int.from_bytes(data[:3], "little") | 8192
  out = raw.to_bytes(3, "little")
  return out + bytes([sum(out) & 255])


def test_flagged_camera_template_does_not_disarm_healthy_host_or_native_policy():
  # Synthetic healthy MDPS feedback. This tests command ownership, not a
  # counterfactual physical response to the user's altered commands.
  stack = Stack()
  arm(stack)
  for i in range(10, 60):
    frames = [CanData(f.address, with_flag13(f.dat) if f.address == 0x248 else f.dat, f.src)
              for f in synthetic_inputs(i,camera=True)]
    row = stack.tick(frames, 1_000_000_000 + i * 10_000_000, target_override=.05)
    assert not row["controller"]["camera_required"] and not row["controller"]["output_flag13"]
    assert row["controller"]["armed"] and row["c_controls_allowed"]
    assert all(f["c_safety_accepted"] for f in row["frames"])
  # Even with a flagged camera, C refuses any host frame still carrying bit13.
  host = stack.ci.CS.hg
  bad = with_flag13(pack_request(bytes.fromhex("00040004"), 0, False, host.sequence))
  stack.safety.lib.set_timer(1_600_000)
  assert not stack.safety.lib.safety_tx_hook(stack.safety.packet(0x248, bad, 2))


def test_recorded_mdps_fail_still_cancels_host_and_native_safety():
  stack = Stack()
  arm(stack)
  first = next(s for s in RECORDED["mdps_fail_samples"] if s["hex"] == "fe830e8f")
  raw = bytes.fromhex(first["hex"])
  assert raw == bytes.fromhex("fe830e8f")
  for i in range(10, 14):
    tick(stack, i)
  frames = [CanData(f.address, raw if f.address == 0x250 else f.dat, f.src) for f in synthetic_inputs(14)]
  row = stack.tick(frames, 1_140_000_000, target_override=.05)
  assert row["controller"]["reason"] == "mdps_status_fault"
  assert not row["controller"]["armed"] and not row["c_controls_allowed"]
  assert row["controller"]["applied_counts"] == 0


def test_driver_pause_uses_requested_150_count_boundary():
  stack = Stack()
  arm(stack)
  row = tick(stack, 10, driver=-150)
  assert row["controller"]["reason"] == "driver_pause"
  assert row["c_controls_allowed"] and row["controller"]["armed"]
  assert row["controller"]["applied_counts"] == 0
