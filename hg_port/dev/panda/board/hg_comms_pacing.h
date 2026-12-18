#pragma once

// HG only: pace endpoint-3 admission BEFORE the unchanged safety TX hook.
// USB keeps its ordinary NAK/backpressure until due. SPI keeps its existing
// ready flag clear. No packet is copied, rewritten, accepted, or queued here.
// A multi-frame transfer still reaches the native per-frame timing checks.
// The host's ordinary transfer timeout and every safety check remain active.
#define HG_COMMS_MIN_INTERVAL_US 8000U
static volatile bool hg_comms_waiting;
static volatile uint32_t hg_comms_release_count;
static volatile uint32_t hg_comms_min_release_us = UINT32_MAX;
static volatile uint32_t hg_comms_max_release_us;

static bool hg_comms_tx_due(void) {
  return (current_safety_mode != SAFETY_HYUNDAI_HG) || !hg_tx_seen ||
         (get_ts_elapsed(microsecond_timer_get(), hg_last_tx) >= HG_COMMS_MIN_INTERVAL_US);
}

// Caller holds the normal communications critical section.
static bool hg_comms_admit(void) {
  if (!hg_comms_tx_due()) {
    hg_comms_waiting = true;
    return false;
  }
  if (hg_comms_waiting && (current_safety_mode == SAFETY_HYUNDAI_HG) && hg_tx_seen) {
    const uint32_t elapsed = get_ts_elapsed(microsecond_timer_get(), hg_last_tx);
    hg_comms_release_count += 1U;
    hg_comms_min_release_us = MIN(hg_comms_min_release_us, elapsed);
    hg_comms_max_release_us = MAX(hg_comms_max_release_us, elapsed);
  }
  hg_comms_waiting = false;
  return true;
}

// Called between each short LED-fade delay in the existing main loop, and at
// its top. It does not spin, sleep, or hold interrupts while waiting. RX,
// forwarding, heartbeat and brake/driver cancellation continue normally.
static void hg_comms_pacing_poll(void) {
  if (hg_comms_waiting) {
    ENTER_CRITICAL();
    if (hg_comms_tx_due()) {
      refresh_can_tx_slots_available();
    }
    EXIT_CRITICAL();
  }
}
