#pragma once

// Experimental HG policy for the pinned sunnypilot safety API.
// Used only by the dedicated, pinned HG experimental build.
#include "opendbc/safety/safety_declarations.h"

// Separate parameter keeps the prior 50/45 profile available during an upgrade.
#define HG_ZERO_SPEED_PARAM (384U | 0x1000U)
#define HG_EMS_SPEED_FLOOR_KPH 60U
static bool hg_zero_speed;

static bool hg_ems_valid(const CANPacket_t *msg) {
  return !msg->extended && !msg->fd && (GET_LEN(msg) == 8) &&
         ((msg->data[0] & 3U) == 1U) && (msg->data[6] != 255U) &&
         (GET_BYTES(msg, 2, 2) > 0U);
}

static RxCheck hg_rx_checks[] = {
  {.msg = {{0x250, 2, 4, 100U, .max_counter = 15U}, {0}, {0}}},
  {.msg = {{0x2B0, 0, 5, 100U, .max_counter = 15U}, {0x2B0, 2, 5, 100U, .max_counter = 15U}, {0}}},
  {.msg = {{0x4B0, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x329, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true}, {0}, {0}}},
  {.msg = {{0x430, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x59B, 0, 8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x690, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x050, 0, 4, 5U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x248, 1, 4, 100U, .max_counter = 15U, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x508, 1, 5, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x316, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true}, {0}, {0}}},
};

static const uint32_t hg_deadlines[] = {100000U, 100000U, 100000U, 150000U, 150000U,
                                      300000U, 300000U, 600000U, 100000U, 300000U, 100000U};
static const CanMsg hg_tx_msgs[] = {
  {0x248, 2, 4, .check_relay = true},
  {0x3A0, 0, 8, .check_relay = false},
};

// Display-only ownership: a competing physical CAR0 source disables our
// display producer for this session. It does not clear a steering fault.
static bool hg_hud_external_seen;
static uint32_t hg_hud_start;

static bool hg_armed;
static bool hg_button_down;
static bool hg_brake_abs;
static bool hg_brake_engine;
static bool hg_drive;
static bool hg_park;
static bool hg_body_ok;
static uint32_t hg_min_wheel_speed;
static uint32_t hg_max_wheel_speed;
static int hg_driver;
static bool hg_driver_paused;
static uint32_t hg_driver_pause_since;
static bool hg_pause_zero_seen;
static bool hg_driver_release_pending;
static uint32_t hg_driver_release_since;
static bool hg_brake_disagrees;
static uint32_t hg_brake_disagreement_since;
static uint32_t hg_camera_reserved;
static bool hg_tx_seen;
static uint32_t hg_last_tx;
static int hg_tx_counter;
static bool hg_last_request;
static bool hg_shutdown_zero_sent;
static uint32_t hg_armed_since;

// Keep the prior sustained-rate ceiling (one accepted frame per 8000 us),
// allowing at most 5000 us of saved timing credit as explicitly requested.
// Credit is earned only by accepted intervals longer than 8000 us. This is
// bounded burst tolerance, NOT permission for a sustained faster stream.
// The application separately paces endpoint-3 admission to >=8000 us.
// Direct TX-hook calls still enforce a 3000 us floor and the earned budget.
// For any N accepted intervals: sum(elapsed) >= N*8000 - 5000 us.
#define HG_TX_PERIOD_US 8000U
#define HG_TX_JITTER_US 5000U
#define HG_TX_FLOOR_US (HG_TX_PERIOD_US - HG_TX_JITTER_US)
static uint32_t hg_tx_credit_us;

// One bounded diagnostic slot. This records an existing rejection; it never
// changes its result, sends CAN, or prints inside the TX/RX interrupt handlers.
// main.c drains the first pending snapshot outside interrupts. Later rejects
// are counted without replacing the first cause.
typedef struct {
  uint32_t number;
  uint32_t reason;
  uint32_t now;
  uint32_t elapsed;
  uint32_t data;
  uint32_t previous_counter;
  uint32_t state;
  uint32_t bad_rx;
  uint32_t driver_offset;
  uint32_t credit_us;
} HGTxTrace;
static volatile HGTxTrace hg_tx_trace;
static volatile bool hg_tx_trace_pending;
static volatile uint32_t hg_tx_trace_count;

// Bit 13 belongs to the replacement command producer, not the camera template.
// MDPS RX quality/fault checks remain unchanged. Other reserved bits still match.
#define HG_CAMERA_FLAG13_MASK 0x2000U
#define HG_PASSTHROUGH_MASK 0xFC0800U

static uint32_t hg_get_checksum(const CANPacket_t *msg) {
  return (msg->addr == 0x2B0U) ? (msg->data[4] >> 4) : msg->data[3];
}

static uint32_t hg_compute_checksum(const CANPacket_t *msg) {
  uint32_t result = 0U;
  if (msg->addr == 0x2B0U) {
    for (int i = 0; i < 4; i++) {
      result ^= (msg->data[i] & 15U) ^ (msg->data[i] >> 4);
    }
    result ^= msg->data[4] & 15U;
  } else {
    result = (msg->data[0] + msg->data[1] + msg->data[2]) & 255U;
  }
  return result;
}

static uint8_t hg_get_counter(const CANPacket_t *msg) {
  uint8_t value = 0U;
  if (msg->addr == 0x248U) {
    value = (GET_BYTES(msg, 0, 3) >> 14) & 15U;
  } else if (msg->addr == 0x250U) {
    value = msg->data[2] & 15U;
  } else if (msg->addr == 0x2B0U) {
    value = msg->data[4] & 15U;
  } else {
  }
  return value;
}

static bool hg_quality_valid(const CANPacket_t *msg) {
  bool valid = true;
  if (msg->addr == 0x316U) {
    valid = hg_ems_valid(msg);
  } else if (msg->addr == 0x2B0U) {
    valid = msg->data[3] == 7U;
  } else if (msg->addr == 0x329U) {
    const uint8_t state = msg->data[4] & 3U;
    valid = (state == 1U) || (state == 2U);
  } else if (msg->addr == 0x250U) {
    const int torque = (int)(GET_BYTES(msg, 0, 2) & 0x7FFU) - 1024;
    // Unknown default/unavailable flags also prevent experimental engagement.
    valid = ((msg->data[1] & 0xD8U) == 0U) && (ABS(torque) < 1000);
  } else {
  }
  return valid;
}

static void hg_disarm(void) {
  hg_armed = false;
  controls_allowed = false;
}

// A virtual host port carries a fixed lease command, never a physical CAN
// injection. Native limits remain in force even if the host process stalls.
#define HG_CLU_TEST_ADDR 0x1FFFFF00U
#define HG_CLU_LEASE_US 2000000U
#define HG_CLU_SESSION_US 120000000U
#define HG_CLU_STOP_US 500000U
static bool hg_clu_live, hg_clu_stopping, hg_clu_ever_started;
static uint8_t hg_clu_token;
static uint32_t hg_clu_renewed, hg_clu_started, hg_clu_stopped;

static bool hg_clu_inputs_valid(void) {
  const uint32_t now = microsecond_timer_get();
  const int indices[] = {2, 3, 4, 5, 10};
  bool valid = hg_zero_speed && !relay_malfunction &&
               (hg_max_wheel_speed <= 32U) && hg_brake_abs && hg_brake_engine &&
               (hg_drive || hg_park);
  for (unsigned int i = 0U; i < sizeof(indices)/sizeof(indices[0]); i++) {
    const int idx = indices[i];
    const RxStatus *s = &hg_rx_checks[idx].status;
    valid = valid && s->msg_seen && s->valid_checksum && s->valid_quality_flag &&
            (get_ts_elapsed(now, s->last_timestamp) <= hg_deadlines[idx]);
  }
  return valid;
}

static void hg_clu_stop(void) {
  if (hg_clu_live) {
    hg_clu_live = false;
    hg_clu_stopping = true;
    hg_clu_stopped = microsecond_timer_get();
    hg_disarm();
  }
}

static void hg_clu_poll(void) {
  const uint32_t now = microsecond_timer_get();
  if (hg_clu_live && (!hg_clu_inputs_valid() ||
      (get_ts_elapsed(now, hg_clu_renewed) >= HG_CLU_LEASE_US) ||
      (get_ts_elapsed(now, hg_clu_started) >= HG_CLU_SESSION_US))) {
    hg_clu_stop();
  }
  // Keep the floor only for a bounded shutdown window until the ordinary
  // zero/inactive steering command has passed the unchanged TX checks.
  if (hg_clu_stopping && ((!hg_last_request && (desired_torque_last == 0)) ||
      (get_ts_elapsed(now, hg_clu_stopped) >= HG_CLU_STOP_US))) {
    hg_clu_stopping = false;
  }
}

static void hg_clu_control(uint8_t action, uint8_t token) {
  hg_clu_poll();
  if (action == 0U) {
    hg_clu_stop();
  } else if (hg_clu_live) {
    if (token == hg_clu_token) { hg_clu_renewed = microsecond_timer_get(); }
  } else if (!hg_clu_stopping && (!hg_clu_ever_started || (token != hg_clu_token)) &&
             !hg_armed && !controls_allowed && !hg_last_request && hg_park && hg_clu_inputs_valid()) {
    hg_clu_live = true;
    hg_clu_ever_started = true;
    hg_clu_token = token;
    hg_clu_started = microsecond_timer_get();
    hg_clu_renewed = hg_clu_started;
  } else {
  }
}

static bool hg_ready(void) {
  bool ready = true;
  const uint32_t now = microsecond_timer_get();
  for (int i = 0; i < (hg_zero_speed ? 11 : 10); i++) {
    const RxStatus *s = &hg_rx_checks[i].status;
    ready = ready && s->msg_seen && s->valid_checksum && s->valid_quality_flag &&
            (s->wrong_counters == 0) && (get_ts_elapsed(now, s->last_timestamp) <= hg_deadlines[i]);
  }
  ready = ready && hg_drive && hg_body_ok &&
          !hg_clu_stopping &&
          (hg_zero_speed || (hg_min_wheel_speed >= (hg_armed ? 1440U : 1600U))) && (hg_max_wheel_speed <= 2880U) &&
          (!hg_brake_disagrees || (get_ts_elapsed(now, hg_brake_disagreement_since) <= 50000U)) &&
          !relay_malfunction;
  return ready;
}

static void hg_trace_rejection(const CANPacket_t *msg, uint32_t now, uint32_t reason) {
  hg_tx_trace_count += 1U;
  if (!hg_tx_trace_pending) {
    uint32_t bad_rx = 0U;
    for (int i = 0; i < (hg_zero_speed ? 11 : 10); i++) {
      const RxStatus *s = &hg_rx_checks[i].status;
      if (!s->msg_seen || !s->valid_checksum || !s->valid_quality_flag ||
          (s->wrong_counters != 0) || (get_ts_elapsed(now, s->last_timestamp) > hg_deadlines[i])) {
        bad_rx |= 1U << i;
      }
    }
    hg_tx_trace.number = hg_tx_trace_count;
    hg_tx_trace.reason = reason;
    hg_tx_trace.now = now;
    hg_tx_trace.elapsed = hg_tx_seen ? get_ts_elapsed(now, hg_last_tx) : UINT32_MAX;
    hg_tx_trace.data = GET_BYTES(msg, 0, 4);
    hg_tx_trace.previous_counter = (uint32_t)hg_tx_counter;
    hg_tx_trace.state = (hg_armed ? 1U : 0U) | (controls_allowed ? 2U : 0U) |
      (hg_last_request ? 4U : 0U) | (hg_brake_engine ? 8U : 0U) |
      (hg_brake_abs ? 16U : 0U) | (hg_drive ? 32U : 0U) |
      (hg_body_ok ? 64U : 0U) | ((ABS(hg_driver) >= 150) ? 128U : 0U) |
      (relay_malfunction ? 256U : 0U);
    hg_tx_trace.bad_rx = bad_rx;
    hg_tx_trace.driver_offset = (uint32_t)(hg_driver + 1024);
    hg_tx_trace.credit_us = hg_tx_credit_us;
    hg_tx_trace_pending = true;
  }
}

static void hg_rx(const CANPacket_t *msg) {
  if (msg->bus == 2U) {
    if (msg->addr == 0x250U) {
      hg_driver = (int)(GET_BYTES(msg, 0, 2) & 0x7FFU) - 1024;
      update_sample(&torque_driver, hg_driver);
      if (ABS(hg_driver) >= 150) {
        if (!hg_driver_paused) {
          hg_driver_pause_since = microsecond_timer_get();
          hg_pause_zero_seen = false;
        }
        hg_driver_paused = true;
        hg_driver_release_pending = false;
      } else if (hg_driver_paused) {
        if (ABS(hg_driver) >= 100) {
          hg_driver_release_pending = false;
        } else {
          if (!hg_driver_release_pending) {
            hg_driver_release_since = microsecond_timer_get();
            hg_driver_release_pending = true;
          }
          // Host waits 300 ms. The 100 ms difference avoids native/host
          // receive-clock jitter racing an otherwise valid resumed command.
          if (get_ts_elapsed(microsecond_timer_get(), hg_driver_release_since) >= 200000U) {
            hg_driver_paused = false;
            hg_pause_zero_seen = false;
          }
        }
      }
    }
  } else if (msg->bus == 0U) {
    if (msg->addr == 0x4B0U) {
      hg_min_wheel_speed = 0x3FFFU;
      hg_max_wheel_speed = 0U;
      for (int i = 0; i < 8; i += 2) {
        const uint32_t speed = GET_BYTES(msg, i, 2) & 0x3FFFU;
        hg_min_wheel_speed = MIN(hg_min_wheel_speed, speed);
        hg_max_wheel_speed = MAX(hg_max_wheel_speed, speed);
      }
      vehicle_moving = (GET_BYTES(msg, 0, 2) & 0x3FFFU) > 0U;
    } else if (msg->addr == 0x329U) {
      hg_brake_engine = (msg->data[4] & 3U) != 1U;
      gas_pressed = msg->data[6] > 0U;
    } else if (msg->addr == 0x430U) {
      hg_brake_abs = GET_BIT(msg, 46U);
    } else if (msg->addr == 0x59BU) {
      hg_drive = msg->data[1] == 5U;
      hg_park = msg->data[1] == 0U;
    } else if (msg->addr == 0x690U) {
      hg_body_ok = !GET_BIT(msg, 6U) && !GET_BIT(msg, 16U);
    } else if (msg->addr == 0x050U) {
      const bool down = GET_BIT(msg, 28U);
      if (down && !hg_button_down) {
        hg_armed = !hg_armed && hg_ready();
        hg_armed_since = microsecond_timer_get();
        controls_allowed = hg_armed;
      }
      hg_button_down = down;
    } else {
    }
    brake_pressed = hg_brake_engine || hg_brake_abs;
    if ((msg->addr == 0x329U) || (msg->addr == 0x430U)) {
      const bool disagree = hg_brake_engine != hg_brake_abs;
      if (disagree && !hg_brake_disagrees) {
        hg_brake_disagreement_since = microsecond_timer_get();
      }
      hg_brake_disagrees = disagree;
    }
  } else if (msg->bus == 1U) {
    if (msg->addr == 0x248U) {
      hg_camera_reserved = GET_BYTES(msg, 0, 3) & HG_PASSTHROUGH_MASK;
    } else {
    }
  } else {
  }
  if (hg_armed && !hg_ready()) {
    hg_disarm();
  }
}

static bool hg_tx(const CANPacket_t *msg) {
  hg_clu_poll();
  const uint32_t now = microsecond_timer_get();
  if (msg->addr == 0x3A0U) {
    bool valid = !msg->extended && !msg->fd && (msg->bus == 0U) && (GET_LEN(msg) == 8) &&
                 !hg_hud_external_seen && (get_ts_elapsed(now, hg_hud_start) >= 2000000U);
    for (int i = 1; i < 8; i++) { valid = valid && (msg->data[i] == 0U); }
    const uint8_t state = msg->data[0];
    valid = valid && ((state == 1U) || (state == 2U) || (state == 6U));
    if (state == 2U) {
      valid = valid && hg_armed && controls_allowed && hg_ready() && hg_tx_seen &&
              hg_last_request && !hg_driver_paused && (get_ts_elapsed(now, hg_last_tx) <= 100000U);
    }
    // HUD traffic never advances torque timing, counters, credit or arming.
    return valid;
  }
  if (hg_armed && !hg_last_request && get_ts_elapsed(now, hg_armed_since) > 500000U) {
    hg_disarm();
  }
  if (hg_armed && (!hg_ready() || !controls_allowed)) {
    hg_disarm();
  }
  if (msg->addr != 0x248U) {
    hg_trace_rejection(msg, now, 64U);
    return false;
  }
  const uint32_t raw = GET_BYTES(msg, 0, 3);
  const int torque = (int)(raw & 0x7FFU) - 1024;
  const bool request = GET_BIT(msg, 12U);
  const uint8_t sequence = (raw >> 14) & 15U;
  if ((hg_compute_checksum(msg) != hg_get_checksum(msg)) || !hg_rx_checks[8].status.msg_seen ||
      ((raw & HG_PASSTHROUGH_MASK) != hg_camera_reserved) || ((raw & HG_CAMERA_FLAG13_MASK) != 0U) ||
      (!request && (torque != 0))) {
    hg_trace_rejection(msg, now, 1U);
    hg_disarm();
    return false;
  }
  uint32_t next_credit_us = 0U;
  if (hg_tx_seen) {
    const uint32_t elapsed = get_ts_elapsed(now, hg_last_tx);
    // Clamp before addition to avoid overflow after a long idle/timer wrap.
    const uint32_t available_us = MIN(elapsed, HG_TX_PERIOD_US + HG_TX_JITTER_US) + hg_tx_credit_us;
    const bool timing_invalid = (elapsed < HG_TX_FLOOR_US) || (available_us < HG_TX_PERIOD_US);
    // Permit a valid inactive zero frame to recover the transmitter's counter
    // after a rejected command. Never resynchronize a nonzero/active request.
    if (timing_invalid || ((sequence != ((hg_tx_counter + 1) & 15)) && (request || (torque != 0)))) {
      const uint32_t reason = (timing_invalid ? 2U : 0U) |
        (((sequence != ((hg_tx_counter + 1) & 15)) && (request || (torque != 0))) ? 4U : 0U);
      hg_trace_rejection(msg, now, reason);
      hg_disarm();
      return false;
    }
    if (elapsed > 100000U) {
      hg_disarm();
    } else {
      next_credit_us = MIN(HG_TX_JITTER_US, available_us - HG_TX_PERIOD_US);
    }
  }
  const bool enabled = hg_armed && controls_allowed && hg_ready();
  // Host cancellation must also release the physical-button latch. Without
  // this, the next press would toggle host and firmware in opposite directions.
  if (!request && hg_last_request) {
    hg_disarm();
  }
  if ((torque != 0) && (!enabled || !hg_last_request)) {
    hg_trace_rejection(msg, now, 8U);
    hg_disarm();
    return false;
  }
  if (request && !enabled && !((torque == 0) && hg_last_request && !hg_shutdown_zero_sent)) {
    hg_trace_rejection(msg, now, 16U);
    hg_disarm();
    return false;
  }
  const TorqueSteeringLimits limits = {
    .max_torque = 384, .max_rate_up = 4, .max_rate_down = 6,
    .max_rt_delta = 104, .driver_torque_allowance = 50,
    .driver_torque_multiplier = 2, .type = TorqueDriverLimited,
  };
  // A host response may already be in transport when the driver crosses 150.
  // Existing torque/driver/rate limits still apply during at most 50 ms.
  // The first zero closes this allowance immediately; no nonzero command is
  // accepted afterward until driver effort is below 100 for 200 ms. Host
  // requires 300 ms, resets PID, and resumes from zero.
  if (hg_driver_paused && (torque != 0) &&
      (hg_pause_zero_seen || (get_ts_elapsed(now, hg_driver_pause_since) >= 50000U))) {
    hg_trace_rejection(msg, now, 128U);
    hg_disarm();
    return false;
  }
  // Zero requests must remain available for cancellation, including bad inputs.
  if (torque != 0) {
    if (steer_torque_cmd_checks(torque, request, limits)) {
      hg_trace_rejection(msg, now, 32U);
      hg_disarm();
      return false;
    }
  } else {
    desired_torque_last = 0;
    rt_torque_last = 0;
    ts_torque_check_last = now;
    if (hg_driver_paused) {
      hg_pause_zero_seen = true;
    }
  }
  hg_shutdown_zero_sent = request && !enabled;
  hg_last_request = request;
  hg_tx_seen = true;
  hg_last_tx = now;
  hg_tx_counter = sequence;
  hg_tx_credit_us = next_credit_us;
  return true;
}

static safety_config hg_init(uint16_t param) {
  hg_zero_speed = param == HG_ZERO_SPEED_PARAM;
  hg_hud_external_seen = false;
  hg_hud_start = microsecond_timer_get();
  hg_disarm();
  hg_button_down = true;
  hg_brake_abs = true;
  hg_brake_engine = true;
  hg_drive = false;
  hg_park = false;
  hg_clu_live = false;
  hg_clu_stopping = false;
  hg_clu_ever_started = false;
  hg_clu_token = 0U;
  hg_clu_renewed = 0U;
  hg_clu_started = 0U;
  hg_clu_stopped = 0U;
  hg_body_ok = false;
  hg_min_wheel_speed = 0U;
  hg_max_wheel_speed = 0U;
  hg_driver = 0;
  hg_driver_paused = false;
  hg_driver_pause_since = 0U;
  hg_pause_zero_seen = false;
  hg_driver_release_pending = false;
  hg_driver_release_since = 0U;
  hg_brake_disagrees = false;
  hg_brake_disagreement_since = 0U;
  hg_camera_reserved = 0U;
  hg_tx_seen = false;
  hg_last_tx = 0U;
  hg_tx_counter = 0;
  hg_last_request = false;
  hg_shutdown_zero_sent = false;
  hg_armed_since = 0U;
  hg_tx_credit_us = 0U;
  hg_tx_trace_pending = false;
  hg_tx_trace_count = 0U;
  if ((param != 384U) && !hg_zero_speed) {
    return (safety_config){NULL, 0, NULL, 0, true};
  }
  safety_config cfg = BUILD_SAFETY_CFG(hg_rx_checks, hg_tx_msgs);
  if (!hg_zero_speed) { cfg.rx_checks_len = 10; }
  return cfg;
}

const safety_hooks hyundai_hg_hooks = {
  .init = hg_init, .rx = hg_rx, .tx = hg_tx,
  .get_checksum = hg_get_checksum, .compute_checksum = hg_compute_checksum,
  .get_counter = hg_get_counter, .get_quality_flag_valid = hg_quality_valid,
};
