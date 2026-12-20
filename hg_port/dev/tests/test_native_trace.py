"""Native logging and regression checks outside the timing-credit change."""
import json
from pathlib import Path
import random
import shutil

import pytest

import bench_stack
import build_safety
from bench_stack import NativeSafety, Stack, synthetic_inputs
from opendbc.car.hyundai_hg.hg_controller import pack_request
from tests.test_beta import arm
from trace_idle import NativeLines

ROOT = Path(__file__).resolve().parents[1]
RECORDED = json.loads((ROOT/'tests/fixtures/recorded_route027.json').read_text())
TRACE_WRAPPER = r'''
unsigned int trace_field(unsigned int index) {
  switch(index) {
    case 0U: return hg_tx_trace.number;
    case 1U: return hg_tx_trace.reason;
    case 2U: return hg_tx_trace.elapsed;
    case 3U: return hg_tx_trace.data;
    case 4U: return hg_tx_trace.previous_counter;
    case 5U: return hg_tx_trace.state;
    case 6U: return hg_tx_trace.bad_rx;
    case 7U: return hg_tx_trace.driver_offset;
    case 8U: return hg_tx_trace_count;
    case 9U: return hg_tx_trace.credit_us;
    default: return hg_tx_trace_pending ? 1U : 0U;
  }
}
void trace_clear(void) { hg_tx_trace_pending = false; }
void seed_rx_counter(unsigned int index, unsigned int counter) {
  hg_rx_checks[index].status.last_counter = counter;
}
'''


@pytest.fixture
def traced(monkeypatch):
  monkeypatch.setattr(build_safety, 'WRAPPER', build_safety.WRAPPER + TRACE_WRAPPER)
  s = Stack()
  s.safety.ffi.cdef('unsigned int trace_field(unsigned int index); void trace_clear(void); void seed_rx_counter(unsigned int, unsigned int);')
  arm(s)
  return s


@pytest.mark.parametrize('delta', [0, 1000, 2999, 3000, 5000, 6220, 6875, 7023, 7999, 8000, 10000])
def test_native_interval_boundary_with_earned_credit(traced, delta):
  s = traced.safety
  h = traced.ci.CS.hg
  data = pack_request(bytes.fromhex('00040004'), 0, True, h.sequence)
  s.lib.set_timer(1_090_000 + delta)
  accepted = s.lib.safety_tx_hook(s.packet(0x248, data, 2))
  assert bool(accepted) == (delta >= 3000)
  if delta < 3000:
    assert s.lib.trace_field(1) == 2
    assert s.lib.trace_field(2) == delta
    assert s.lib.trace_field(3) == int.from_bytes(data, 'little')
    assert s.lib.trace_field(9) == 5000
    assert not s.lib.get_controls_allowed()
  else:
    assert s.lib.trace_field(8) == 0


def test_first_cause_is_latched_later_rejections_counted(traced):
  s = traced.safety
  h = traced.ci.CS.hg
  data = pack_request(bytes.fromhex('00040004'), 0, True, h.sequence)
  for dt in (1000, 2000, 2500):
    s.lib.set_timer(1_090_000 + dt)
    assert not s.lib.safety_tx_hook(s.packet(0x248, data, 2))
  assert s.lib.trace_field(0) == 1 and s.lib.trace_field(8) == 3
  assert s.lib.trace_field(2) == 1000
  s.lib.trace_clear()
  s.lib.set_timer(1_092_999)
  assert not s.lib.safety_tx_hook(s.packet(0x248, data, 2))
  assert s.lib.trace_field(0) == 4 and s.lib.trace_field(2) == 2999


@pytest.mark.parametrize('episode', [e for e in RECORDED['episodes'] if e['classification'] != 'no_observed_input_cancel_native_reason_unknown'])
def test_recorded_brake_and_driver_edges_preserve_session_in_v036(traced, episode):
  # This is an isolated edge replay after normal synthetic arming, not a full
  # recreation of missing hardware timestamps. Payloads below are recorded.
  s = traced.safety
  s.lib.set_timer(1_099_000)
  if episode['classification'] == 'brake_input_precedes_rejection':
    frame = next(f for f in episode['latest_raw_before_rejection'] if f['bus']==0 and f['id']==0x329)
  else:
    frame = next(f for f in episode['latest_raw_before_rejection'] if f['bus']==0 and f['id']==0x250)
    count = bytes.fromhex(frame['data'])[2] & 15
    s.lib.seed_rx_counter(0, (count-1)&15)
  assert s.lib.safety_rx_hook(s.packet(frame['id'], bytes.fromhex(frame['data']), 2 if frame['id'] == 0x250 else 0))
  assert s.lib.get_controls_allowed()
  data = pack_request(bytes.fromhex('00040004'), 0, True, traced.ci.CS.hg.sequence)
  assert s.lib.safety_tx_hook(s.packet(0x248, data, 2))
  assert s.lib.get_controls_allowed()


def test_parser_handles_fragmented_native_hex_and_multiple_records():
  line = ('HG_TX_REJECT_V1 n=00000004 r=00000002 us=01020304 dt=00001d4c '
          'data=5c005408 prev=00000000 st=00000067 rx=00000000 drv=00000400 total=00000006\r\n')
  p = NativeLines()
  assert p.feed(line[:61]) == []
  rows = p.feed(line[61:] + line)
  assert len(rows) == 2
  x = rows[0]
  assert x['interval_us'] == 7500 and x['torque_counts'] == 8
  assert x['data'] == '0854005c' and x['request_active'] and x['driver_counts'] == 0
  assert x['reasons'] == ['interval_below_8000us'] and x['total_at_flush'] == 6


def test_native_acceptance_matches_v037_outside_changed_ems_and_speed_cases(tmp_path, monkeypatch):
  # Compile both actual policies and run identical time/RX/TX input sequences.
  # No vehicle/transport model is claimed. Normal >=8 ms intervals, input
  # interlocks and malformed requests retain the previous decisions.
  shutil.copytree(ROOT/'opendbc_repo', tmp_path/'opendbc_repo')
  path = Path('opendbc_repo/opendbc/safety/modes/hyundai_hg.h')
  shutil.copyfile(ROOT/'previous_payload'/path, tmp_path/path)
  shutil.copyfile(ROOT/'previous_payload/opendbc_repo/opendbc/safety/safety.h', tmp_path/'opendbc_repo/opendbc/safety/safety.h')
  new = NativeSafety()
  monkeypatch.setattr(bench_stack, 'ROOT', tmp_path)
  old = NativeSafety()
  old.lib.select_hg_for_host_test(4480)
  rng = random.Random(27)
  now, tx_count = 1_000_000, 0
  for i in range(700):
    # 0.4.1: the LKAS button acts on release (one frame after the press). The
    # press frame itself differs on purpose: no TX and no comparison there.
    press = i % 30 == 5
    step = rng.choice([8000, 10000, 10000, 11000, 110000])
    now += 10000 if i % 30 in (5, 6, 7) else step  # no 110 ms gap between press and release
    # Compare outside the intentionally changed 0..50 km/h region.
    speed = rng.choice([60, 60, 60, 161])
    if i % 30 == 5:
      press_speed = speed
    elif i % 30 == 6:
      speed = press_speed  # the release frame decides with the press frame's conditions
    inputs = synthetic_inputs(i, speed_kph=speed,  # 0.3.15: 90-160 km/h allowed
                              button=press, driver=rng.choice([0, 0, 30]),
                              brake=False,camera=True)
    for s in (new, old): s.lib.set_timer(now)
    for frame in inputs:
      old_bus = frame.src
      results = [bool(old.lib.safety_rx_hook(old.packet(frame.address, frame.dat, old_bus))),
                 bool(new.lib.safety_rx_hook(new.packet(frame.address, frame.dat, frame.src)))]
      assert results[0] == results[1]
      # New EMS monitoring may cancel earlier within the same RX batch.
      assert i % 30 in (5, 6) or not new.lib.get_controls_allowed() or old.lib.get_controls_allowed()
    if press:
      continue
    assert old.lib.get_controls_allowed() == new.lib.get_controls_allowed()
    active = rng.choice([False, False, True])
    torque = rng.choice([0, 1, -1, 4, 384]) if active else 0
    data = pack_request(bytes.fromhex('00040004'), torque, active, tx_count&15)
    tx_count += 1
    results = [bool(old.lib.safety_tx_hook(old.packet(0x248, data, 2))),
               bool(new.lib.safety_tx_hook(new.packet(0x248, data, 2)))]
    assert results[0] == results[1]
    assert old.lib.get_controls_allowed() == new.lib.get_controls_allowed()


def test_v2_parser_waits_for_credit_even_if_line_is_fragmented():
  line = ('HG_TX_REJECT_V2 n=00000004 r=00000002 us=01020304 dt=00001e46 '
          'data=5c005408 prev=00000000 st=00000067 rx=00000000 drv=00000400 total=00000006')
  p = NativeLines()
  assert p.feed(line) == []
  assert p.feed(' credit=0000') == []
  rows = p.feed('00fa')
  assert len(rows) == 1
  assert rows[0]['trace_revision'] == 2 and rows[0]['timing_credit_us'] == 250
  assert rows[0]['reasons'] == ['tx_interval_or_budget']
