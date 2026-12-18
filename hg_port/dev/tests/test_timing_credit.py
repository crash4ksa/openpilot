"""Bounded native timing change: measured gaps plus adversarial rate checks."""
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

ROOT = Path(__file__).resolve().parents[1]
MEASURED = json.loads((ROOT/'tests/fixtures/native_idle_v034.json').read_text())
GETTERS = r'''
unsigned int get_credit(void) { return hg_tx_credit_us; }
unsigned int get_last_accepted_time(void) { return hg_last_tx; }
int get_last_accepted_counter(void) { return hg_tx_counter; }
unsigned int get_reject_reason(void) { return hg_tx_trace.reason; }
void clear_record(void) { hg_tx_trace_pending = false; }
void seed_last_accepted_time(unsigned int value) { hg_last_tx = value; }
'''


@pytest.fixture
def native(monkeypatch):
  monkeypatch.setattr(build_safety, 'WRAPPER', build_safety.WRAPPER + GETTERS)
  s = NativeSafety()
  s.ffi.cdef('unsigned int get_credit(void); unsigned int get_last_accepted_time(void); '
             'int get_last_accepted_counter(void); unsigned int get_reject_reason(void); '
             'void clear_record(void); void seed_last_accepted_time(unsigned int);')
  for frame in synthetic_inputs(0, speed_kph=0, gear=0, brake=True):
    s.lib.set_timer(1_000_000)
    assert s.lib.safety_rx_hook(s.packet(frame.address, frame.dat, frame.src))
  return s


def send(s, now, sequence=0, active=False, torque=0, bus=2):
  data = pack_request(bytes.fromhex('00040004'), torque, active, sequence&15)
  s.lib.set_timer(now & 0xFFFFFFFF)
  return bool(s.lib.safety_tx_hook(s.packet(0x248, data, bus)))


@pytest.mark.parametrize('sample', MEASURED['rows'])
def test_measured_payload_and_gap_after_explicit_normal_priming(tmp_path, monkeypatch, sample):
  # The raw gap/payload/counter below are measured. Earlier intervals are NOT
  # in the supplied text; four 10 ms priming requests are explicit stimuli.
  shutil.copytree(ROOT/'opendbc_repo', tmp_path/'opendbc_repo')
  path = Path('opendbc_repo/opendbc/safety/modes/hyundai_hg.h')
  shutil.copyfile(ROOT/'previous_payload'/path, tmp_path/path)
  shutil.copyfile(ROOT/'previous_payload/opendbc_repo/opendbc/safety/safety.h',tmp_path/'opendbc_repo/opendbc/safety/safety.h')
  new = NativeSafety()
  monkeypatch.setattr(bench_stack, 'ROOT', tmp_path)
  old = NativeSafety()
  old.lib.select_hg_for_host_test(4480)
  for s in (old, new):
    s.lib.set_timer(1_000_000)
    for f in synthetic_inputs(0, speed_kph=0, gear=0, brake=True, driver=1,camera=True):
      bus = f.src
      assert s.lib.safety_rx_hook(s.packet(f.address, f.dat, bus))
    count = sample['previous_counter']
    for i in range(4):
      assert send(s, 1_000_000+i*10_000, count-3+i,bus=2)
  outcomes = []
  for s in (old, new):
    s.lib.set_timer(1_030_000 + sample['interval_us'])
    outcomes.append(bool(s.lib.safety_tx_hook(s.packet(0x248, bytes.fromhex(sample['data']), 2))))
    assert not s.lib.get_controls_allowed()
  assert outcomes == [True, True]  # v0.3.5 already provides the same timing budget


def test_credit_starts_empty_is_earned_and_capped(native):
  assert native.lib.get_credit() == 0
  assert send(native, 1_000_000)
  assert native.lib.get_credit() == 0
  assert not send(native, 1_007_875, 1)  # no prior longer interval
  assert native.lib.get_credit() == 0
  assert send(native, 1_008_250, 1)
  assert native.lib.get_credit() == 250
  assert send(native, 1_018_250, 2)
  assert native.lib.get_credit() == 2250
  assert send(native, 1_068_250, 3)
  assert native.lib.get_credit() == 5000


@pytest.mark.parametrize('interval,allowed_short', [(3000,1), (5500,2), (7500,10), (7750,20), (7875,40)])
def test_sustained_fast_stream_exhausts_credit_and_is_rejected(native, interval, allowed_short):
  assert send(native, 1_000_000)
  assert send(native, 1_013_000, 1)
  t=1_013_000
  for i in range(allowed_short):
    t += interval
    assert send(native, t, i+2)
  assert native.lib.get_credit() == 0
  accepted_time = native.lib.get_last_accepted_time()
  accepted_counter = native.lib.get_last_accepted_counter()
  native.lib.clear_record()
  assert not send(native, t+interval, allowed_short+2)
  assert native.lib.get_reject_reason() == 2
  assert native.lib.get_last_accepted_time() == accepted_time
  assert native.lib.get_last_accepted_counter() == accepted_counter
  assert native.lib.get_credit() == 0


def test_sub_floor_burst_is_blocked_even_with_full_credit(native):
  assert send(native, 1_000_000)
  assert send(native, 1_013_000, 1)
  assert native.lib.get_credit() == 5000
  assert not send(native, 1_015_999, 2)
  assert native.lib.get_credit() == 5000
  assert native.lib.get_last_accepted_time() == 1_013_000


def test_long_gap_and_mode_restart_discard_saved_credit(native):
  assert send(native, 1_000_000)
  assert send(native, 1_010_000, 1)
  assert send(native, 1_110_001, 2)
  assert native.lib.get_credit() == 0
  assert not send(native, 1_117_876, 3)
  assert send(native, 1_120_001, 3)
  assert native.lib.get_credit() == 2000
  native.lib.select_hg_for_host_test(384)
  assert native.lib.get_credit() == 0


def test_timer_wrap_and_long_elapsed_do_not_overflow_budget(native):
  assert send(native, 1_000_000)
  assert send(native, 1_010_000, 1)
  native.lib.seed_last_accepted_time(0xFFFFFF00)
  assert send(native, 0xFFFFFF00+7750, 2)
  assert native.lib.get_credit() == 1750
  # Nearly a full timer wrap means a long gap: zero cancellation permitted,
  # control disarmed, credit reset, with no unsigned-addition overflow.
  previous = native.lib.get_last_accepted_time()
  assert send(native, previous-1, 3)
  assert native.lib.get_credit() == 0 and not native.lib.get_controls_allowed()


def test_no_rolling_window_can_exceed_existing_rate_by_more_than_5000us(native):
  rng=random.Random(7875)
  now=1_000_000
  assert send(native, now)
  accepted=[now]
  for i in range(12000):
    now += rng.choice([1, 2000, 2999, 3000, 5000, 6220, 6875, 7023, 7500, 7750, 7875, 7999, 8000, 10000])
    if send(native, now, i+1):
      assert now-accepted[-1] >= 3000
      accepted.append(now)
      index=len(accepted)-1
      for n in (1,2,3,10,100,1000):
        if index >= n:
          assert now-accepted[index-n] >= n*8000-5000
    assert 0 <= native.lib.get_credit() <= 5000


@pytest.mark.parametrize('fault', ['checksum','counter','rate_up','over_384','inactive_nonzero'])
def test_short_interval_credit_does_not_bypass_other_tx_checks(monkeypatch, fault):
  monkeypatch.setattr(build_safety, 'WRAPPER', build_safety.WRAPPER + GETTERS)
  stack=Stack();arm(stack)
  s=stack.safety
  s.ffi.cdef('unsigned int get_reject_reason(void); unsigned int get_credit(void);')
  h=stack.ci.CS.hg
  assert s.lib.get_credit() == 5000
  torque=h.last_torque
  raw=int.from_bytes(pack_request(bytes.fromhex('00040004'),torque,True,h.sequence)[:3],'little')
  if fault=='counter': raw=(raw & ~(15<<14)) | (((h.sequence+2)&15)<<14)
  elif fault=='rate_up': raw=(raw & ~2047) | (1024+torque+(6 if torque>=0 else -6))  # 0.3.15: up 5 allowed
  elif fault=='over_384': raw=(raw & ~2047) | (1024+385)
  elif fault=='inactive_nonzero': raw=(raw & ~(2047|4096)) | 1025
  data=bytearray(raw.to_bytes(3,'little'));data.append(sum(data)&255)
  if fault=='checksum':data[3]^=1
  s.lib.set_timer(1_097_750)
  assert not s.lib.safety_tx_hook(s.packet(0x248,bytes(data),2))
  assert not s.lib.get_controls_allowed()
  assert s.lib.get_reject_reason() == ({'counter':4,'rate_up':32,'over_384':32}.get(fault,1))
  assert s.lib.get_credit() == 5000


@pytest.mark.parametrize('condition', [{'speed_kph':160.1},{'gear':0},{'door':True},{'belt':True},{'mdps_fault':True}])
def test_short_interval_does_not_restore_permission_after_rx_cancel(condition):
  stack=Stack();arm(stack)
  s=stack.safety;h=stack.ci.CS.hg
  s.lib.set_timer(1_097_000)
  for f in synthetic_inputs(10,**condition):s.lib.safety_rx_hook(s.packet(f.address,f.dat,f.src))
  assert not s.lib.get_controls_allowed()
  data=pack_request(bytes.fromhex('00040004'),1,True,h.sequence)
  s.lib.set_timer(1_097_750)
  assert not s.lib.safety_tx_hook(s.packet(0x248,data,2))
  assert not s.lib.get_controls_allowed()
