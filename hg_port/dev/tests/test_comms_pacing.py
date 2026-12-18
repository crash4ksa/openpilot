"""Compile the real comms parser, pacing header and safety hook together.

USB/SPI endpoint readiness, CAN queues and time are explicit host substitutes.
This exercises backpressure/state transitions; it is not an STM32 USB test.
"""
import json
from pathlib import Path

import pytest

import build_safety
from bench_stack import Stack
from opendbc.car.hyundai_hg.hg_controller import pack_request
from tests.test_beta import arm
from trace_idle import PacingLines

ROOT = Path(__file__).resolve().parents[1]
OBSERVED = json.loads((ROOT/'tests/fixtures/native_idle_v034.json').read_text())
WRAPPER = r'''
#include <string.h>
#define MAX_CAN_MSGS_PER_USB_BULK_TRANSFER 51U
#define MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER 170U
static int critical_depth;
#define ENTER_CRITICAL() critical_depth++
#define EXIT_CRITICAL() critical_depth--
static bool usb_ready = true, usb_processing, spi_ready = true, slots_free = true;
static unsigned int accepted, rejected, last_accepted_us;
static unsigned int last_reason;
static unsigned char last_data[4];
typedef int can_ring;
static can_ring can_rx_q;
bool can_pop(can_ring *q, CANPacket_t *p) { (void)q; (void)p; return false; }
bool can_tx_check_min_slots_free(uint32_t slots) { (void)slots; return slots_free; }
void can_tx_comms_resume_usb(void) { if (!usb_processing) usb_ready = true; }
void can_tx_comms_resume_spi(void) { spi_ready = true; }
void refresh_can_tx_slots_available(void);
void can_send(CANPacket_t *p, uint8_t bus, bool skip) {
  (void)bus;
  if (!skip && safety_tx_hook(p)) {
    accepted++; last_accepted_us = microsecond_timer_get();
    memcpy(last_data, p->data, 4);
  } else {
    rejected++; last_reason = hg_tx_trace.reason;
  }
}
#include "panda/board/can_comms.h"
void transport_refresh(void) { refresh_can_tx_slots_available(); }
void transport_mark_completed(void) { usb_ready = false; spi_ready = false; refresh_can_tx_slots_available(); }
void transport_poll(void) { hg_comms_pacing_poll(); }
void transport_slots(bool value) { slots_free = value; }
void transport_reset_comms(void) { comms_can_reset(); refresh_can_tx_slots_available(); }
void transport_other_mode(void) { set_safety_hooks(SAFETY_NOOUTPUT, 0U); }
void transport_seed(unsigned int counter, unsigned int now) {
  unsigned int raw = 1024U | ((counter & 15U) << 14);
  CANPacket_t p = {.addr = 0x248U, .bus = 2U, .data_len_code = 4U};
  for (int i = 0; i < 3; ++i) p.data[i] = (raw >> (i*8)) & 255U;
  p.data[3] = (p.data[0]+p.data[1]+p.data[2]) & 255U;
  set_timer(now);
  p.bus = 1U; can_set_checksum(&p); safety_rx_hook(&p); // actual camera-presence prerequisite
  p.bus = 2U; can_set_checksum(&p); safety_tx_hook(&p);
  hg_tx_trace_pending = false; hg_tx_trace_count = 0;
  transport_mark_completed();
}
int transport_write_bytes(const unsigned char *wire, unsigned int length, bool spi, unsigned int split) {
  if (spi ? !spi_ready : !usb_ready) return 0; // ordinary NAK; no packet taken
  usb_processing = !spi;
  if (spi) spi_ready = false; else usb_ready = false;
  if (split > 0U && split < length) {
    comms_can_write(wire, split);
    comms_can_write(wire+split, length-split);
  } else comms_can_write(wire, length);
  usb_processing = false;
  refresh_can_tx_slots_available(); // USB short-transfer completion
  return 1;
}
int transport_write(CANPacket_t *p, unsigned int count, bool spi, unsigned int split) {
  if (count != 1U) return -1;
  can_set_checksum(p);
  return transport_write_bytes((const unsigned char*)p, 10U, spi, split);
}
unsigned int transport_get(unsigned int index) {
  switch(index) {
    case 0: return usb_ready;
    case 1: return spi_ready;
    case 2: return accepted;
    case 3: return rejected;
    case 4: return last_accepted_us;
    case 5: return last_reason;
    case 6: return hg_comms_waiting;
    case 7: return critical_depth;
    case 8: return hg_comms_release_count;
    case 9: return hg_comms_min_release_us;
    case 10: return hg_comms_max_release_us;
    case 11: return hg_last_tx;
    case 12: return hg_tx_counter;
    default: return 0;
  }
}
'''
CDEF = '''
void transport_refresh(void); void transport_poll(void); void transport_slots(bool);
void transport_reset_comms(void); void transport_other_mode(void);
void transport_mark_completed(void);
void transport_seed(unsigned int, unsigned int);
int transport_write(CANPacket_t *, unsigned int, bool, unsigned int);
int transport_write_bytes(const unsigned char *, unsigned int, bool, unsigned int);
unsigned int transport_get(unsigned int);
'''


@pytest.fixture
def transport(monkeypatch):
  monkeypatch.setattr(build_safety, 'WRAPPER', build_safety.WRAPPER + WRAPPER)
  s = Stack()
  s.safety.ffi.cdef(CDEF)
  return s


def packet(s, sequence=1, torque=0, active=False):
  data = pack_request(bytes.fromhex('00040004'), torque, active, sequence)
  return s.safety.packet(0x248, data, 2)


@pytest.mark.parametrize('row', OBSERVED['rows'])
@pytest.mark.parametrize('spi', [False, True])
def test_measured_early_arrivals_wait_then_unchanged_payload_passes(transport, row, spi):
  s = transport.safety
  lib = s.lib
  lib.transport_seed(row['previous_counter'], 1_000_000)
  p = s.packet(0x248, bytes.fromhex(row['data']), 2)
  lib.set_timer(1_000_000+row['interval_us'])
  lib.transport_poll()
  assert lib.transport_write(p, 1, spi, 0) == 0
  assert lib.transport_get(2) == lib.transport_get(3) == 0
  # Advance simulated main-loop polling to the minimum allowed admission time.
  lib.set_timer(1_008_000)
  lib.transport_poll()
  assert lib.transport_write(p, 1, spi, 0) == 1
  assert lib.transport_get(2) == 1 and lib.transport_get(3) == 0
  assert lib.transport_get(4) == 1_008_000
  assert lib.transport_get(9) == 8000 and lib.transport_get(7) == 0
  assert 8000-row['interval_us'] < 5000  # existing USB timeout; poll delay excluded


def test_native_guard_still_rejects_early_interval_without_earned_credit(transport):
  s = transport.safety
  row = OBSERVED['rows'][2]
  s.lib.transport_seed(row['previous_counter'], 1_000_000)
  s.lib.set_timer(1_006_220)
  assert not s.lib.safety_tx_hook(s.packet(0x248, bytes.fromhex(row['data']), 2))
  assert s.lib.transport_get(11) == 1_000_000


@pytest.mark.parametrize('spi', [False, True])
def test_nominal_100hz_has_no_gate_delay_and_no_payload_backlog(transport, spi):
  s = transport.safety
  s.lib.transport_seed(15, 990_000)
  for i in range(1000):
    s.lib.set_timer(1_000_000+i*10_000)
    s.lib.transport_poll()
    assert s.lib.transport_write(packet(transport, i % 16), 1, spi, 0) == 1
    assert s.lib.transport_get(2) == i+1 and s.lib.transport_get(3) == 0
  assert s.lib.transport_get(9) == 10000


def test_no_frame_is_held_or_sent_by_the_pacing_poll(transport):
  s = transport.safety
  s.lib.transport_seed(0, 1_000_000)
  for dt in range(0, 9000, 25):
    s.lib.set_timer(1_000_000+dt)
    s.lib.transport_poll()
    assert s.lib.transport_get(2) == s.lib.transport_get(3) == 0
    assert s.lib.transport_get(7) == 0
  assert s.lib.transport_get(0) == 1


@pytest.mark.parametrize('split', [0, 1, 5, 6, 9, 10, 11, 19])
def test_multiple_frames_in_one_transfer_cannot_bypass_native_rate_check(transport, split):
  s = transport.safety
  s.lib.transport_seed(0, 1_000_000)
  s.lib.set_timer(1_010_000)
  s.lib.transport_poll()
  # Real wire representation avoids assuming the host CFFI's padded struct
  # stride equals the F4 C struct stride.
  wire = b''.join(bytes(s.ffi.buffer(packet(transport, i), 10)) for i in (1, 2))
  assert s.lib.transport_write_bytes(wire, len(wire), False, split) == 1
  assert s.lib.transport_get(2) == 1 and s.lib.transport_get(3) == 1
  assert s.lib.transport_get(5) == 2
  assert s.lib.transport_get(12) == 1


def test_door_fault_during_nak_wait_still_rejects_pending_host_command(transport):
  arm(transport)
  s = transport.safety
  s.lib.transport_mark_completed()
  s.lib.set_timer(1_096_220)
  p = packet(transport, transport.ci.CS.hg.sequence, 1, True)
  assert s.lib.transport_write(p, 1, False, 0) == 0
  # Door opens on the real RX safety path while host transport is NAK'd.
  body = bytes.fromhex('4000000000000000')
  assert s.lib.safety_rx_hook(s.packet(0x690, body, 0))
  assert not s.lib.get_controls_allowed()
  s.lib.set_timer(1_098_000)
  s.lib.transport_poll()
  assert s.lib.transport_write(p, 1, False, 0) == 1
  assert s.lib.transport_get(2) == 0 and s.lib.transport_get(3) == 1
  assert s.lib.transport_get(5) == 8


@pytest.mark.parametrize('reset', ['mode', 'comms', 'timer_wrap', 'slots'])
def test_reset_wrap_and_queue_availability(transport, reset):
  s = transport.safety
  start = 0xFFFFF000 if reset == 'timer_wrap' else 1_000_000
  s.lib.transport_seed(0, start)
  if reset == 'mode':
    s.lib.transport_other_mode()
    s.lib.transport_poll()
    assert s.lib.transport_get(0) == s.lib.transport_get(1) == 1
    assert not s.lib.get_controls_allowed()
  else:
    if reset == 'comms':
      s.lib.transport_reset_comms()
    if reset == 'slots':
      s.lib.transport_slots(False)
    s.lib.set_timer((start+7999) & 0xFFFFFFFF)
    s.lib.transport_poll()
    assert s.lib.transport_get(0) == 0
    s.lib.set_timer((start+8000) & 0xFFFFFFFF)
    s.lib.transport_poll()
    assert bool(s.lib.transport_get(0)) == (reset != 'slots')
    if reset == 'slots':
      s.lib.transport_slots(True)
      s.lib.transport_refresh()
    assert s.lib.transport_get(0) == s.lib.transport_get(1) == 1
  assert s.lib.transport_get(7) == 0


def test_bad_checksum_rejected_after_admission(transport):
  s = transport.safety
  s.lib.transport_seed(0, 1_000_000)
  s.lib.set_timer(1_008_000)
  s.lib.transport_poll()
  p = packet(transport)
  p.data[3] ^= 1
  assert s.lib.transport_write(p, 1, False, 0) == 1
  assert s.lib.transport_get(2) == 0 and s.lib.transport_get(3) == 1
  assert s.lib.transport_get(5) == 1


def test_pacing_log_parser_handles_fragmented_reports():
  parser = PacingLines()
  line = 'HG_COMMS_PACING_V1 n=000001ff min=00001f40 max=00001f51\n'
  assert parser.feed(line[:44]) == []
  row, = parser.feed(line[44:])
  assert row['release_count'] == 511
  assert row['minimum_release_interval_us'] == 8000
  assert row['maximum_release_interval_us'] == 8017
  assert parser.feed('other text') == []


def test_native_floor_and_budget_are_separate_from_comms_admission():
  source = (ROOT/'opendbc_repo/opendbc/safety/modes/hyundai_hg.h').read_text()
  admission = (ROOT/'panda/board/hg_comms_pacing.h').read_text()
  assert '#define HG_TX_JITTER_US 5000U' in source
  assert '#define HG_COMMS_MIN_INTERVAL_US 8000U' in admission
