#pragma once

// Experimental HG policy for the pinned sunnypilot safety API.
// Used only by the dedicated, pinned HG experimental build.
#include "opendbc/safety/safety_declarations.h"

// Distinct host/native identity; old camera-dependent profiles fail closed.
#define HG_ZERO_SPEED_PARAM (384U | 0x1000U | 0x2000U)
// 0.3.14: MDPS speed floor 51 km/h (was 60), as tested on the car with the
// v0.3.13 floor-51 image. The MDPS enables LKAS from 50 km/h and keeps it down
// to 45 km/h. CLU1 speed is 0.5 per bit: 51 km/h, or 32 mph (51.5 km/h).
#define HG_EMS_SPEED_FLOOR_KPH 51U
#define HG_CLU_SPEED_FLOOR_KPH_RAW 102U
#define HG_CLU_SPEED_FLOOR_MPH_RAW 64U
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
  {.msg = {{0x316, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true}, {0}, {0}}},
  {.msg = {{0x4F0, 0, 8, 50U, .ignore_checksum = true, .max_counter = 127U}, {0}, {0}}},
};

static const uint32_t hg_deadlines[] = {100000U, 100000U, 100000U, 150000U, 150000U,
                                      300000U, 300000U, 600000U, 100000U, 100000U};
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
// 0.3.17: the two brake signals may disagree this long. On release the ABS bit
// (0x430) drops up to ~51 ms before the engine switch (0x329): route 00000028
// had 91 disagreements of 0-51 ms and two releases over the old 50 ms limit,
// each a disengagement. 200 ms still catches a stuck or broken signal.
#define HG_BRAKE_DISAGREE_US 200000U
static bool hg_tx_seen;
static uint32_t hg_last_tx;
static int hg_tx_counter;
static bool hg_last_request;
static bool hg_shutdown_zero_sent;
static uint32_t hg_armed_since;

// 0.3.14: request-bit cut for the MDPS 90-degree rule. The MDPS faults when the
// 0x248 request bit stays set with the wheel past 90 degrees for 0.95 s. As
// opendbc does for Hyundai LKAS11, the host may clear the request bit for up to
// two frames without cancelling: here after at least 75 valid frames (opendbc:
// 89) and at most once per 700 ms (opendbc: 810), because the host cuts after
// 0.75 s to stay well inside the HG's 0.95 s. Torque in a cut frame passes every
// usual check. Outside this window request off keeps its old meaning: cancel.
#define HG_REQ_MIN_VALID_FRAMES 75
#define HG_REQ_MAX_CUT_FRAMES 2
#define HG_REQ_MIN_CUT_INTERVAL_US 700000U
static int hg_req_valid_frames;
static int hg_req_cut_frames;
static bool hg_req_cut_seen;
static uint32_t hg_req_cut_last;

// 0.3.15: standby. On Dec 18 (route 00000018) all 6 MDPS faults came with the
// driver turning the wheel past 90 degrees (228-396) in the driver pause, the
// host at zero torque and the request bit set; the 2-frame cut fired every time
// but did not reset the MDPS timer (fault ~0.4 s after the bit returned). While
// the driver pause holds, and up to 500 ms after it ends (the host ends its pause
// 100 ms after this firmware), the host may clear the request bit with zero
// torque for any length of time without cancelling. The MDPS then has no
// request to time. Standby also needs the wheel at 80 degrees or more (SAS11
// 0x2B0, checked fresh by hg_ready; the host uses 85), so a cancel in normal
// driving still disarms at once. Otherwise request off keeps its meaning: cancel.
// 0.3.16: standby is also allowed below 48 km/h at any angle (wheel speeds
// 0x4B0, checked fresh by hg_ready; the host uses 40), for the low-speed
// override below.
// 0.3.19: angle pause. The request coming back at 94.7 degrees after a
// hand-steered turn (Dec 19, the driver had let go: the pause and its 500 ms
// grace were over) still faulted the MDPS. Standby is now allowed past 80
// degrees with or without the driver pause, for any length of time; once in
// standby, down to 60 degrees, so a wheel unwinding fast never races the host,
// which resumes under 83 (it pauses at 85). And armed with no request yet, the
// 500 ms to the first request only runs under 80 degrees: the host may arm with
// the wheel past 85 and wait there paused. In both cases the host sends zero
// torque with the request bit off, the same frames as any standby.
// Trade-off: past 60 degrees a host cancel now looks like a pause, so the
// firmware disarms on the first request-off frame under 60 degrees (or the LKAS
// button), not at once.
#define HG_STANDBY_GRACE_US 500000U
#define HG_STANDBY_MIN_ANGLE_RAW 800  // 0.1 degree units
#define HG_STANDBY_MAX_LOW_SPEED_RAW 1536U  // 48 km/h in 1/32 km/h
#define HG_ANGLE_PAUSE_HOLD_RAW 600  // 0.3.19: an angle pause holds down to 60 degrees
static int hg_angle_raw;
static bool hg_standby;
static bool hg_pause_end_seen;
static uint32_t hg_pause_end;

// 0.3.16: the MDPS speed floor (EMS11 byte 6 and CLU1 speed raised to 51 km/h
// on the private MDPS copy) pauses only in a low-speed standby, so the driver
// gets the MDPS's real low-speed assist while steering. v0.3.14 paused it for
// the whole driver pause with the request bit still set: the MDPS was shown a
// speed below its LKAS range while asked to steer, then got 51 km/h back in the
// same frame as the request, and steering disengaged on the car (Dec 18). Now
// the MDPS sees the real speed only while this firmware holds an accepted
// standby frame (request bit off, zero torque), the driver pause holds and the
// car is below 40 km/h. When the pause ends (200 ms under 100) or the car
// reaches 40 km/h, 51 km/h returns at once; the host keeps the request bit off
// for 300 ms more, inside the 500 ms grace.
// 0.3.17: 51 km/h only while engaged. Not armed, the MDPS sees the real speed
// (stock assist when you drive yourself), except while the last 0x248 it was
// sent still had the request bit on: after a disarm 51 stays until a
// request-off frame has been accepted, so the MDPS never sees a low speed with
// a live request. On arming 51 starts at once and the host keeps the request
// bit off for 300 ms below 55 km/h (the same settle the 0.3.16 drive used 52
// times without a fault).
#define HG_FLOOR_PAUSE_MAX_SPEED_RAW 1280U  // 40 km/h in 1/32 km/h
static bool hg_speed_floor_active(void) {
  bool floor;
  if (hg_last_request) {
    floor = true;
  } else if (!controls_allowed) {
    floor = false;
  } else {
    floor = !(hg_standby && hg_driver_paused && (hg_max_wheel_speed < HG_FLOOR_PAUSE_MAX_SPEED_RAW));
  }
  return floor;
}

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
// Camera-independent producer fixes all remaining reserved bits to zero.
// Existing route: 18,305 stock frames have that reserved pattern.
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
  } else if (msg->addr == 0x4F0U) {
    value = (GET_BYTES(msg, 0, 3) >> 17) & 127U;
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
  } else if (msg->addr == 0x4F0U) {
    valid = !msg->extended && !msg->fd && (GET_LEN(msg) == 8) &&
            (((GET_BYTES(msg, 0, 3) >> 8) & 511U) != 511U);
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
  // hg_req_cut_frames, like hg_last_request, describes the last accepted frame.
  hg_req_valid_frames = 0;
  hg_req_cut_seen = false;
}

static bool hg_ready(void) {
  bool ready = true;
  const uint32_t now = microsecond_timer_get();
  for (int i = 0; i < 10; i++) {
    const RxStatus *s = &hg_rx_checks[i].status;
    ready = ready && s->msg_seen && s->valid_checksum && s->valid_quality_flag &&
            (s->wrong_counters == 0) && (get_ts_elapsed(now, s->last_timestamp) <= hg_deadlines[i]);
  }
  ready = ready && hg_drive && hg_body_ok &&
          // 0.3.15: up to 160 km/h (160 x 32 = 5120; was 90 km/h, 2880).
          hg_zero_speed && (hg_max_wheel_speed <= 5120U) &&
          (!hg_brake_disagrees || (get_ts_elapsed(now, hg_brake_disagreement_since) <= HG_BRAKE_DISAGREE_US)) &&
          !relay_malfunction;
  return ready;
}

static bool hg_standby_allowed(uint32_t now, bool enabled, bool in_request) {
  const int angle = ABS(hg_angle_raw);
  const bool pause_window = hg_driver_paused ||
                            (hg_pause_end_seen && (get_ts_elapsed(now, hg_pause_end) < HG_STANDBY_GRACE_US));
  // 0.3.15/0.3.16: while the driver steers (+500 ms), past 80 degrees or below 48 km/h.
  const bool driver_standby = pause_window &&
                              ((angle >= HG_STANDBY_MIN_ANGLE_RAW) || (hg_max_wheel_speed < HG_STANDBY_MAX_LOW_SPEED_RAW));
  // 0.3.19: angle pause, with or without the driver.
  const bool angle_pause = (angle >= HG_STANDBY_MIN_ANGLE_RAW) || (hg_standby && (angle >= HG_ANGLE_PAUSE_HOLD_RAW));
  return enabled && in_request && (driver_standby || angle_pause);
}

// A request-off frame that keeps the session: only while enabled, after at
// least 75 consecutive accepted request-on frames, no sooner than 700 ms after
// the previous cut began, and for at most two frames in a row.
static bool hg_request_cut_allowed(uint32_t now, bool enabled) {
  bool allowed = enabled;
  if (hg_req_cut_frames == 0) {
    allowed = allowed && hg_last_request && (hg_req_valid_frames >= HG_REQ_MIN_VALID_FRAMES) &&
              (!hg_req_cut_seen || (get_ts_elapsed(now, hg_req_cut_last) >= HG_REQ_MIN_CUT_INTERVAL_US));
  } else {
    allowed = allowed && (hg_req_cut_frames < HG_REQ_MAX_CUT_FRAMES);
  }
  return allowed;
}

static void hg_trace_rejection(const CANPacket_t *msg, uint32_t now, uint32_t reason) {
  hg_tx_trace_count += 1U;
  if (!hg_tx_trace_pending) {
    uint32_t bad_rx = 0U;
    for (int i = 0; i < 10; i++) {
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
  if ((msg->addr == 0x2B0U) && ((msg->bus == 0U) || (msg->bus == 2U))) {
    // SAS11 SteeringAngle: signed 16 bits, 0.1 degree (0.3.15 standby gate).
    hg_angle_raw = (int)(int16_t)(uint16_t)(msg->data[0] | ((uint16_t)msg->data[1] << 8));
  }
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
        hg_pause_end_seen = false;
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
            hg_pause_end = microsecond_timer_get();
            hg_pause_end_seen = true;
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
  } else {
  }
  if (hg_armed && !hg_ready()) {
    hg_disarm();
  }
}

static bool hg_tx(const CANPacket_t *msg) {
  const uint32_t now = microsecond_timer_get();
  if (msg->addr == 0x3A0U) {
    bool valid = !msg->extended && !msg->fd && (msg->bus == 0U) && (GET_LEN(msg) == 8) &&
                 !hg_hud_external_seen && (get_ts_elapsed(now, hg_hud_start) >= 2000000U);
    for (int i = 1; i < 8; i++) { valid = valid && (msg->data[i] == 0U); }
    const uint8_t state = msg->data[0];
    valid = valid && ((state == 1U) || (state == 2U) || (state == 6U));
    if (state == 2U) {
      valid = valid && hg_armed && controls_allowed && hg_ready() && hg_tx_seen &&
              (hg_last_request || (hg_req_cut_frames > 0) || hg_standby) && !hg_driver_paused &&
              (get_ts_elapsed(now, hg_last_tx) <= 100000U);
    }
    // HUD traffic never advances torque timing, counters, credit or arming.
    return valid;
  }
  // The previous accepted frame requested, was a tolerated request cut, or standby.
  const bool in_request = hg_last_request || (hg_req_cut_frames > 0) || hg_standby;
  if (hg_armed && !in_request) {
    // 0.3.19: armed with the wheel past 80 degrees, the host waits (angle pause);
    // the 500 ms to the first request start once the wheel is under 80.
    if (ABS(hg_angle_raw) >= HG_STANDBY_MIN_ANGLE_RAW) {
      hg_armed_since = now;
    } else if (get_ts_elapsed(now, hg_armed_since) > 500000U) {
      hg_disarm();
    } else {
    }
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
  if ((hg_compute_checksum(msg) != hg_get_checksum(msg)) ||
      ((raw & HG_PASSTHROUGH_MASK) != 0U) || ((raw & HG_CAMERA_FLAG13_MASK) != 0U) ||
      (!request && (torque != 0) &&
       !hg_request_cut_allowed(now, hg_armed && controls_allowed && hg_ready()))) {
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
  const bool cut = !request && hg_request_cut_allowed(now, enabled);
  if (!request && (torque != 0) && !cut) {
    hg_trace_rejection(msg, now, 1U);
    hg_disarm();
    return false;
  }
  // 0.3.15: request off with zero torque during the driver pause (+ grace).
  const bool standby = !request && (torque == 0) && !cut && hg_standby_allowed(now, enabled, in_request);
  // Host cancellation must also release the physical-button latch. Without
  // this, the next press would toggle host and firmware in opposite directions.
  if (!request && !cut && !standby && in_request) {
    hg_disarm();
  }
  if ((torque != 0) && (!enabled || !in_request)) {
    hg_trace_rejection(msg, now, 8U);
    hg_disarm();
    return false;
  }
  if (request && !enabled && !((torque == 0) && in_request && !hg_shutdown_zero_sent)) {
    hg_trace_rejection(msg, now, 16U);
    hg_disarm();
    return false;
  }
  // 0.3.15: build-up 5 counts per frame (was 4) and 150 per 250 ms (was 104;
  // 5 x 25 = 125), as tested on the car with hg_rates.py. The host releases at 5;
  // release up to 6 was always allowed here.
  const TorqueSteeringLimits limits = {
    .max_torque = 384, .max_rate_up = 5, .max_rate_down = 6,
    .max_rt_delta = 150, .driver_torque_allowance = 50,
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
    // A torque frame here either requests or is a tolerated cut (checked above).
    if (steer_torque_cmd_checks(torque, request || cut, limits)) {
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
  hg_standby = standby;
  if (cut) {
    if (hg_req_cut_frames == 0) {
      hg_req_cut_last = now;
      hg_req_cut_seen = true;
    }
    hg_req_cut_frames += 1;
    hg_req_valid_frames = 0;
  } else if (request && enabled) {
    hg_req_cut_frames = 0;
    hg_req_valid_frames = MIN(hg_req_valid_frames + 1, HG_REQ_MIN_VALID_FRAMES);
  } else {
    hg_req_cut_frames = 0;
    hg_req_valid_frames = 0;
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
  hg_tx_seen = false;
  hg_last_tx = 0U;
  hg_tx_counter = 0;
  hg_last_request = false;
  hg_shutdown_zero_sent = false;
  hg_armed_since = 0U;
  hg_req_valid_frames = 0;
  hg_req_cut_frames = 0;
  hg_req_cut_seen = false;
  hg_req_cut_last = 0U;
  hg_standby = false;
  hg_pause_end_seen = false;
  hg_pause_end = 0U;
  hg_angle_raw = 0;
  hg_tx_credit_us = 0U;
  hg_tx_trace_pending = false;
  hg_tx_trace_count = 0U;
  if (!hg_zero_speed) {
    return (safety_config){NULL, 0, NULL, 0, true};
  }
  safety_config cfg = BUILD_SAFETY_CFG(hg_rx_checks, hg_tx_msgs);
  return cfg;
}

const safety_hooks hyundai_hg_hooks = {
  .init = hg_init, .rx = hg_rx, .tx = hg_tx,
  .get_checksum = hg_get_checksum, .compute_checksum = hg_compute_checksum,
  .get_counter = hg_get_counter, .get_quality_flag_valid = hg_quality_valid,
};
