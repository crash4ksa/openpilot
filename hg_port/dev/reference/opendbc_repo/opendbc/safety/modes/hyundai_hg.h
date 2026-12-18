#pragma once

// Experimental HG policy for the pinned sunnypilot safety API.
// Used only by the dedicated, pinned HG experimental build.
#include "opendbc/safety/safety_declarations.h"

static RxCheck hg_rx_checks[] = {
  {.msg = {{0x250, 0, 4, 100U, .max_counter = 15U}, {0}, {0}}},
  {.msg = {{0x2B0, 0, 5, 100U, .max_counter = 15U}, {0}, {0}}},
  {.msg = {{0x4B0, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x329, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true}, {0}, {0}}},
  {.msg = {{0x430, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x59B, 0, 8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x690, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x050, 0, 4, 5U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x248, 2, 4, 100U, .max_counter = 15U, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x508, 2, 5, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
};

static const uint32_t hg_deadlines[] = {100000U, 100000U, 100000U, 150000U, 150000U,
                                      300000U, 300000U, 600000U, 100000U, 300000U};
static const CanMsg hg_tx_msgs[] = {
  {0x248, 0, 4, .check_relay = true},
};

static bool hg_armed;
static bool hg_button_down;
static bool hg_brake_abs;
static bool hg_brake_engine;
static bool hg_drive;
static bool hg_body_ok;
static bool hg_speed_ok;
static int hg_driver;
static uint32_t hg_camera_reserved;
static bool hg_tx_seen;
static uint32_t hg_last_tx;
static int hg_tx_counter;
static bool hg_last_request;
static bool hg_shutdown_zero_sent;
static uint32_t hg_armed_since;
static uint32_t hg_active_since;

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
  if (msg->addr == 0x2B0U) {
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

static bool hg_ready(void) {
  bool ready = true;
  const uint32_t now = microsecond_timer_get();
  for (int i = 0; i < 10; i++) {
    const RxStatus *s = &hg_rx_checks[i].status;
    ready = ready && s->msg_seen && s->valid_checksum && s->valid_quality_flag &&
            (s->wrong_counters == 0) && (get_ts_elapsed(now, s->last_timestamp) <= hg_deadlines[i]);
  }
  ready = ready && hg_drive && hg_body_ok && hg_speed_ok && !hg_brake_abs && !hg_brake_engine &&
          (ABS(hg_driver) < 150) && !relay_malfunction;
  return ready;
}

static void hg_rx(const CANPacket_t *msg) {
  if (msg->bus == 0U) {
    if (msg->addr == 0x250U) {
      hg_driver = (int)(GET_BYTES(msg, 0, 2) & 0x7FFU) - 1024;
      update_sample(&torque_driver, hg_driver);
    } else if (msg->addr == 0x4B0U) {
      hg_speed_ok = true;
      for (int i = 0; i < 8; i += 2) {
        const uint32_t speed = GET_BYTES(msg, i, 2) & 0x3FFFU;
        hg_speed_ok = hg_speed_ok && (speed >= 32U) && (speed <= 320U);
      }
      vehicle_moving = (GET_BYTES(msg, 0, 2) & 0x3FFFU) > 0U;
    } else if (msg->addr == 0x329U) {
      hg_brake_engine = (msg->data[4] & 3U) != 1U;
      gas_pressed = msg->data[6] > 0U;
    } else if (msg->addr == 0x430U) {
      hg_brake_abs = GET_BIT(msg, 46U);
    } else if (msg->addr == 0x59BU) {
      hg_drive = msg->data[1] == 5U;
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
  } else if (msg->bus == 2U) {
    if (msg->addr == 0x248U) {
      hg_camera_reserved = GET_BYTES(msg, 0, 3) & 0xFC2800U;
    } else {
    }
  } else {
  }
  if (hg_armed && !hg_ready()) {
    hg_disarm();
  }
}

static bool hg_tx(const CANPacket_t *msg) {
  const uint32_t now = microsecond_timer_get();
  if (hg_armed && ((!hg_last_request && get_ts_elapsed(now, hg_armed_since) > 500000U) ||
                   (hg_last_request && get_ts_elapsed(now, hg_active_since) > 2000000U))) {
    hg_disarm();
  }
  if (hg_armed && (!hg_ready() || !controls_allowed)) {
    hg_disarm();
  }
  if (msg->addr != 0x248U) {
    return false;
  }
  const uint32_t raw = GET_BYTES(msg, 0, 3);
  const int torque = (int)(raw & 0x7FFU) - 1024;
  const bool request = GET_BIT(msg, 12U);
  const uint8_t sequence = (raw >> 14) & 15U;
  if ((hg_compute_checksum(msg) != hg_get_checksum(msg)) || !hg_rx_checks[8].status.msg_seen ||
      ((raw & 0xFC2800U) != hg_camera_reserved) || (!request && (torque != 0))) {
    hg_disarm();
    return false;
  }
  if (hg_tx_seen) {
    const uint32_t elapsed = get_ts_elapsed(now, hg_last_tx);
    // Permit a valid inactive zero frame to recover the transmitter's counter
    // after a rejected command. Never resynchronize a nonzero/active request.
    if ((elapsed < 8000U) || ((sequence != ((hg_tx_counter + 1) & 15)) && (request || (torque != 0)))) {
      hg_disarm();
      return false;
    }
    if (elapsed > 100000U) {
      hg_disarm();
    }
  }
  const bool enabled = hg_armed && controls_allowed && hg_ready();
  // Host cancellation must also release the physical-button latch. Without
  // this, the next press would toggle host and firmware in opposite directions.
  if (!request && hg_last_request) {
    hg_disarm();
  }
  if ((torque != 0) && (!enabled || !hg_last_request)) {
    hg_disarm();
    return false;
  }
  if (request && !enabled && !((torque == 0) && hg_last_request && !hg_shutdown_zero_sent)) {
    hg_disarm();
    return false;
  }
  const TorqueSteeringLimits limits = {
    .max_torque = 200, .max_rate_up = 4, .max_rate_down = 6,
    .max_rt_delta = 104, .driver_torque_allowance = 50,
    .driver_torque_multiplier = 2, .type = TorqueDriverLimited,
  };
  // Zero requests must remain available for cancellation, including bad inputs.
  if (torque != 0) {
    if (steer_torque_cmd_checks(torque, request, limits)) {
      hg_disarm();
      return false;
    }
  } else {
    desired_torque_last = 0;
    rt_torque_last = 0;
    ts_torque_check_last = now;
  }
  hg_shutdown_zero_sent = request && !enabled;
  if (request && !hg_last_request) {
    hg_active_since = now;
  }
  hg_last_request = request;
  hg_tx_seen = true;
  hg_last_tx = now;
  hg_tx_counter = sequence;
  return true;
}

static safety_config hg_init(uint16_t param) {
  hg_disarm();
  hg_button_down = true;
  hg_brake_abs = true;
  hg_brake_engine = true;
  hg_drive = false;
  hg_body_ok = false;
  hg_speed_ok = false;
  hg_driver = 0;
  hg_camera_reserved = 0U;
  hg_tx_seen = false;
  hg_last_tx = 0U;
  hg_tx_counter = 0;
  hg_last_request = false;
  hg_shutdown_zero_sent = false;
  hg_armed_since = 0U;
  hg_active_since = 0U;
  if (param != 200U) {
    return (safety_config){NULL, 0, NULL, 0, true};
  }
  return BUILD_SAFETY_CFG(hg_rx_checks, hg_tx_msgs);
}

const safety_hooks hyundai_hg_hooks = {
  .init = hg_init, .rx = hg_rx, .tx = hg_tx,
  .get_checksum = hg_get_checksum, .compute_checksum = hg_compute_checksum,
  .get_counter = hg_get_counter, .get_quality_flag_valid = hg_quality_valid,
};
