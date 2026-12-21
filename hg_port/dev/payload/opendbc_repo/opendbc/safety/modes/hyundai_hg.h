#pragma once

// Experimental HG policy for the pinned sunnypilot safety API.
// Used only by the dedicated, pinned HG experimental build.
#include "opendbc/safety/safety_declarations.h"

// dual (SPAS + LKAS, branch azera-hg-spas-lkas): its own identity. The LKAS-only
// image (0x3180) and the SPAS-only image (0x4007) both refuse this parameter.
#define HG_ZERO_SPEED_PARAM 0x5180U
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
  {.msg = {{0x392, 2, 8, 50U, .max_counter = 255U}, {0}, {0}}},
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

static const uint32_t hg_deadlines[] = {100000U, 100000U, 100000U, 100000U, 150000U, 150000U,
                                      300000U, 300000U, 600000U, 100000U, 100000U};
// dual: index 0 is the LKAS status (0x250), 1 the SPAS status (0x392); 2.. are
// the car inputs both protocols need.
#define HG_RX_LKAS 0
#define HG_RX_SPAS 1
#define HG_RX_CORE 2
#define HG_RX_COUNT 11
static const CanMsg hg_tx_msgs[] = {
  {0x248, 2, 4, .check_relay = true},
  {0x390, 2, 7, .check_relay = true},
  {0x4F4, 2, 8, .check_relay = true},
  {0x3A0, 0, 8, .check_relay = false},
};

// Display-only ownership: a competing physical CAR0 source disables our
// display producer for this session. It does not clear a steering fault.
static bool hg_hud_external_seen;
static uint32_t hg_hud_start;

static bool hg_armed;
static bool hg_button_down;
// 0.4.1: the LKAS button acts on release. 0x050 arrives at 5 Hz; the host
// counts the same frames (dual_controller.py), so both decide alike:
//   released after at most HG_TAP_FRAMES down frames (about 1 s): engage;
//   engaged, released before HG_HOLD_FRAMES (about 5 s): disengage;
//   held HG_HOLD_FRAMES or more: neither (the host switches its steering mode).
#define HG_TAP_FRAMES 5U
#define HG_HOLD_FRAMES 25U
static bool hg_button_press_seen;  // a press edge was seen (held at start: never)
static uint32_t hg_button_frames;  // 0x050 frames with the button down, this press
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
static bool hg_spas_mode;  // dual: the last accepted command protocol was SPAS
static bool hg_speed_floor_active(void) {
  bool floor;
  if (hg_spas_mode) {
    floor = false;  // dual: SPAS mode uses the SPAS parking speed instead
  } else if (hg_last_request) {
    floor = true;
  } else if (!controls_allowed) {
    floor = false;
  } else {
    floor = !(hg_standby && hg_driver_paused && (hg_max_wheel_speed < HG_FLOOR_PAUSE_MAX_SPEED_RAW));
  }
  return floor;
}

static bool hg_rx_fresh(int i);
static bool hg_core_ready(void);
static bool hg_ready(void);
static void hg_disarm(void);

// ---------------------------------------------------------------------------
// Dual port (SPAS + LKAS): SPAS half, from SPAS 0.4.6.1 (param 0x4007), with its
// rules unchanged except where marked "dual". Host frames choose the protocol
// (see hg_spas_mode): 0x390/0x4F4 in SPAS mode, 0x248 in LKAS mode.
// ---------------------------------------------------------------------------
// The MDPS copies of EMS11/CLU1 show 1 km/h while SPAS steers (SPAS needs a
// parking speed); in LKAS mode the 51 km/h floor applies instead.
#define HG_EMS_SPEED_KPH 1U
static bool hg_handover_pending; // dual: a cancel that may be a protocol switch
static uint32_t hg_handover_since;
static uint32_t hg_mode_since;
static uint32_t hg_lkas_arm_wait_us;
// dual: a switch keeps the latch only if the new protocol's first frame follows
// the old protocol's cancel within this window; otherwise the cancel disarms.
#define HG_HANDOVER_US 400000U
// dual: after a switch to LKAS the first request may come this late (the host
// waits >= 500 ms of neutral frames under the 51 km/h floor).
#define HG_HANDOVER_ARM_WAIT_US 1000000U
// dual: a cancel keeps the latch for a switch only inside the switch band:
// near straight, and below 45 km/h (LKAS -> SPAS, host switches under 40) or
// from 40 km/h (SPAS -> LKAS, host switches from 46). Elsewhere it disarms at
// once, exactly as in the single-protocol images.
#define HG_HANDOVER_MAX_ANGLE_RAW 200      // 20 deg (host: 15)
#define HG_HANDOVER_TO_SPAS_MAX_RAW 1440U  // 45 km/h in 1/32 km/h
#define HG_HANDOVER_TO_LKAS_MIN_RAW 1280U  // 40 km/h in 1/32 km/h
static bool hg_handover_band(bool to_spas) {
  const bool speed_ok = to_spas ? (hg_max_wheel_speed < HG_HANDOVER_TO_SPAS_MAX_RAW)
                                : (hg_min_wheel_speed >= HG_HANDOVER_TO_LKAS_MIN_RAW);
  return speed_ok && (ABS(hg_angle_raw) < HG_HANDOVER_MAX_ANGLE_RAW);
}
static bool hg_toi_unavail;      // 0x250 bit 12

static uint8_t sp_feedback_state, sp_last_state;
static uint32_t sp_feedback_since, sp_feedback_frames;
static int sp_driver;
static bool sp_driver_paused, sp_release_pending;
static uint32_t sp_driver_release_since;
static bool sp_tx_seen, sp_last_request, sp_pause_cancel_sent;
static bool sp_aux_seen, sp_cancel_expected, sp_spoof_wait, sp_host_wait, sp_exit_active;
static uint32_t sp_last_tx, sp_last_aux, sp_tx_credit_us, sp_command_since, sp_angle_credit;
static uint32_t sp_pause_since, sp_idle_since, sp_calm_since, sp_exit_since;
static int sp_last_angle, sp_tx_counter;

// Driver override (0.4.5), mirrored by spas_controller.py and evaluated on every
// 0x392 frame. Counts are 0.01 Nm; x0 is the newest frame. Pause when x0+x1
// (40 ms) averages 75 counts and x0+x1+x3+x4 averages 60 with the same sign (the
// second sum pairs frames half a period of the MDPS's 8 Hz ringing apart).
// Release once x0+x1 has averaged under 50 for 200 ms (the host waits longer).
#define SP_DRIVER_WINDOW 5U
#define SP_DRIVER_PAUSE_SUM2 150
#define SP_DRIVER_CONFIRM_SUM4 240
#define SP_DRIVER_RELEASE_SUM2 100
#define SP_DRIVER_RELEASE_US 200000U
static int sp_driver_ring[SP_DRIVER_WINDOW];
static uint32_t sp_driver_slot;
static int sp_driver_sum4;  // 0.4.2: x0+x1+x3+x4 of the newest 0x392 frame
static bool sp_paused(void) { return sp_driver_paused; }

// 0.4.2: follow the driver's hand. While the driver pause holds and SPAS is
// active (request 5, MDPS in 5), the host may keep request 5 with the wheel's
// own angle (any angle the wheel had in the last 100 ms) plus a lead: at most
// SP_FOLLOW_HOLD either way, up to SP_FOLLOW_LEAD only in the direction of a
// confirmed driver torque (|x0+x1+x3+x4| of 0x392 >= SP_FOLLOW_MIN_SUM4;
// positive counts turn left, as the angle: 99-100 % of the Dec 16 SPAS log).
// 0.4.3: that lead may also grow with the wheel's own travel in the last
// 100 ms (2.5x), up to 90 deg: the MDPS follows an angle with ~90 ms lag and a
// hand turns at up to ~300 deg/s, so a fixed 5 deg lead limited the hand to
// ~30 deg/s. A still wheel still allows only 10 deg, and only with the torque.
// 0.4.3: without that torque a command may also stay where the last one was, or
// move toward the wheel, on the same side (never farther from it): when the hand
// comes off, the host holds a fixed angle instead of chasing a wheel that is
// still catching up with older commands (which replays the motion: the MDPS
// lags ~90 ms).
// The command stays pinned to the wheel, so it can help the hand but cannot
// move the wheel by itself. It replaces the exit (2, 3 or 7): the MDPS stays
// in 5 and no new handshake is needed after the override. The speed copy stays
// at 1 km/h meanwhile (MDPS in 5 after a recent command).
#define SP_FOLLOW_HOLD 5          // 0.5 deg
#define SP_FOLLOW_LEAD 100        // 10 deg, plus:
#define SP_FOLLOW_TRAVEL_NUM 5    // 2.5 x the wheel's travel in the last 100 ms
#define SP_FOLLOW_TRAVEL_DEN 2
#define SP_FOLLOW_LEAD_MAX 900    // 90 deg
#define SP_FOLLOW_MIN_SUM4 160
// 0.4.6: for this long after a driver pause begins the host may ask for state 3
// with a measured angle, instead of 7, to take the MDPS out of state 5.
#define SP_EXIT_WINDOW_US 200000U
// Arming in SPAS mode needs the MDPS resting in 2, 3 or 7 this long.
#define SP_ARM_STABLE_FRAMES 25U
#define SP_ARM_STABLE_US 500000U
// Host frames: 50 Hz nominal, 12 ms hard floor, 18 ms average, 6 ms of credit.
#define SP_TX_FLOOR_US 12000U
#define SP_TX_PERIOD_US 18000U
#define SP_TX_CREDIT_US 6000U
#define SP_PAUSE_GRACE_US 100000U
#define SP_IDLE_TIMEOUT_US 3000000U
#define SP_IDLE_TIMEOUT_STATE2_US 1000000U
#define SP_HOST_WAIT_US 700000U

// SAS angles received in the last 100 ms. A host angle is a copy of one of them.
#define SP_ANGLE_WINDOW 12U
#define SP_ANGLE_WINDOW_US 100000U
static int sp_angle_ring[SP_ANGLE_WINDOW];
static uint32_t sp_angle_ring_time[SP_ANGLE_WINDOW], sp_angle_slot, sp_angle_count;
static int sp_angle_nearest(int angle, uint32_t now) {
  int low = hg_angle_raw;
  int high = hg_angle_raw;
  for (uint32_t i = 0U; i < sp_angle_count; i++) {
    if (get_ts_elapsed(now, sp_angle_ring_time[i]) <= SP_ANGLE_WINDOW_US) {
      low = MIN(low, sp_angle_ring[i]); high = MAX(high, sp_angle_ring[i]);
    }
  }
  return MAX(low, MIN(high, angle));
}
static int sp_angle_travel(uint32_t now) {
  int low = hg_angle_raw;
  int high = hg_angle_raw;
  for (uint32_t i = 0U; i < sp_angle_count; i++) {
    if (get_ts_elapsed(now, sp_angle_ring_time[i]) <= SP_ANGLE_WINDOW_US) {
      low = MIN(low, sp_angle_ring[i]); high = MAX(high, sp_angle_ring[i]);
    }
  }
  return high - low;
}

// Road-use steering envelope, integer-identical to envelope() in spas_controller.py.
// Angles 0.1 deg, rates 0.1 deg/s, wheel speed 1/32 km/h.
#define SP_MAX_ANGLE 5700U        // 570 deg: 20 deg inside the nearest stop
#define SP_MAX_RATE 1000U         // 100 deg/s
#define SP_ACCEL_K 1125648820U    // 3.59 m/s^2 lateral acceleration
#define SP_ACCEL_OFFSET 50U
#define SP_JERK_K 1568367637U     // 5.0 m/s^3 lateral jerk
#define SP_JERK_OFFSET 69U
#define SP_LEAD_MIN 50U
#define SP_LEAD_MAX 300U
static void sp_angle_limits(int *maximum, int *rate, int *lead) {
  uint32_t a = SP_MAX_ANGLE;
  uint32_t r = SP_MAX_RATE;
  if (hg_max_wheel_speed > 0U) {
    const uint32_t square = hg_max_wheel_speed * hg_max_wheel_speed;  // 14-bit input
    a = MIN(a, (SP_ACCEL_K / square) + SP_ACCEL_OFFSET);
    r = MIN(r, (SP_JERK_K / square) + SP_JERK_OFFSET);
  }
  const uint32_t l = (r * 3U) / 10U;
  *maximum = (int)a; *rate = (int)r; *lead = (int)MAX(SP_LEAD_MIN, MIN(SP_LEAD_MAX, l));
}

static bool sp_follow_ok(int angle, int nearest, int travel, uint32_t now) {
  const int offset = angle - nearest;
  const int last_offset = sp_last_angle - sp_angle_nearest(sp_last_angle, now);
  const int lead_max = MIN(SP_FOLLOW_LEAD_MAX, SP_FOLLOW_LEAD + ((travel * SP_FOLLOW_TRAVEL_NUM) / SP_FOLLOW_TRAVEL_DEN));
  bool ok = false;
  if (ABS(angle) <= (int)SP_MAX_ANGLE) {
    if (ABS(offset) <= SP_FOLLOW_HOLD) {
      ok = true;
    } else if ((ABS(offset) <= lead_max) && (ABS(sp_driver_sum4) >= SP_FOLLOW_MIN_SUM4)) {
      ok = (offset > 0) == (sp_driver_sum4 > 0);
    } else {
    }
    if (!ok) {
      ok = ((offset > 0) == (last_offset > 0)) && (ABS(offset) <= ABS(last_offset));  // holding or converging
    }
  }
  return ok;
}

static bool sp_feedback_ok(void) {
  // dual: states 0/1 (the MDPS's SPAS side has not seen 0x390 for a while) are
  // accepted only while nothing is commanded; commands still need 2..5.
  return hg_rx_fresh(HG_RX_SPAS) && (sp_feedback_state <= 7U) && (sp_feedback_state != 6U) &&
         ((sp_feedback_state >= 2U) || !sp_last_request);
}

static bool sp_speed_spoof_active(void) {
  // Ordinary manual assist and a pause keep real speed. Low speed returns when
  // the pause ends and the wheel has slowed, before the host's handshake. It
  // persists briefly through cancellation.
  const uint32_t now = microsecond_timer_get();
  const bool recent_command = ((sp_last_state >= 3U) && (sp_last_state <= 5U)) ||
    ((sp_last_state == 7U) && (get_ts_elapsed(now, sp_command_since) <= 200000U));
  const bool cancelling = sp_tx_seen && recent_command &&
    (sp_feedback_state >= 3U) && (sp_feedback_state <= 5U) && hg_rx_fresh(HG_RX_SPAS) &&
    (get_ts_elapsed(now, sp_last_tx) <= 100000U);
  return hg_spas_mode && ((hg_armed && controls_allowed && hg_ready() && !sp_paused() && !sp_spoof_wait) || cancelling);
}

static void sp_rx_392(const CANPacket_t *msg, uint32_t now) {
  const uint8_t state = msg->data[0] & 15U;
  if (state != sp_feedback_state) { sp_feedback_since = now; sp_feedback_frames = 0U; }
  sp_feedback_state = state; sp_feedback_frames += 1U;
  sp_driver = (int)(GET_BYTES(msg, 1, 2) & 4095U) - 2048;
  sp_driver_ring[sp_driver_slot] = sp_driver;
  sp_driver_slot = (sp_driver_slot + 1U) % SP_DRIVER_WINDOW;
  const int sum2 = sp_driver + sp_driver_ring[(sp_driver_slot + 3U) % SP_DRIVER_WINDOW];
  const int sum4 = sum2 + sp_driver_ring[(sp_driver_slot + 1U) % SP_DRIVER_WINDOW] + sp_driver_ring[sp_driver_slot];
  sp_driver_sum4 = sum4;
  if ((ABS(sum2) >= SP_DRIVER_PAUSE_SUM2) && (ABS(sum4) >= SP_DRIVER_CONFIRM_SUM4) && ((sum2 > 0) == (sum4 > 0))) {
    sp_driver_paused = true; sp_release_pending = false;
  } else if (sp_driver_paused) {
    if (ABS(sum2) >= SP_DRIVER_RELEASE_SUM2) { sp_release_pending = false; }
    else {
      if (!sp_release_pending) { sp_release_pending = true; sp_driver_release_since = now; }
      if (get_ts_elapsed(now, sp_driver_release_since) >= SP_DRIVER_RELEASE_US) { sp_driver_paused = false; }
    }
  } else {
  }
  // After a pause the host waits longer than this file does (hand off 400 ms,
  // wheel still). Until that has held for SP_HOST_WAIT_US the idle clock stays at zero.
  if (sp_paused() || (ABS(sum2) >= SP_DRIVER_RELEASE_SUM2) || (sp_angle_travel(now) > 10)) {
    sp_calm_since = now; sp_host_wait = sp_host_wait || sp_paused();
  }
  if (sp_host_wait) {
    if (get_ts_elapsed(now, sp_calm_since) >= SP_HOST_WAIT_US) { sp_host_wait = false; }
    sp_idle_since = now;
  }
  if (hg_armed && hg_spas_mode && (sp_last_state == 5U) && ((state == 2U) || (state == 7U)) && !sp_paused()) {
    hg_disarm();
  }
}

static void sp_rx_angle(uint32_t now) {
  sp_angle_ring[sp_angle_slot] = hg_angle_raw; sp_angle_ring_time[sp_angle_slot] = now;
  sp_angle_slot = (sp_angle_slot + 1U) % SP_ANGLE_WINDOW;
  sp_angle_count = MIN(sp_angle_count + 1U, SP_ANGLE_WINDOW);
}

static void sp_rx_after(bool was_paused, uint32_t now) {
  if (sp_paused()) {
    // The host cancels once for every pause, even one that has already ended.
    if (!was_paused) { sp_pause_since = now; sp_pause_cancel_sent = false; sp_cancel_expected = true; }
    sp_spoof_wait = true;
  } else if (sp_spoof_wait && (sp_angle_travel(now) <= 40)) { sp_spoof_wait = false; }
  else { }
}

static bool sp_arm_stable(uint32_t now) {
  return ((sp_feedback_state == 2U) || (sp_feedback_state == 3U) || (sp_feedback_state == 7U)) &&
         (sp_feedback_frames >= SP_ARM_STABLE_FRAMES) && (get_ts_elapsed(now, sp_feedback_since) >= SP_ARM_STABLE_US);
}

static bool sp_frame_format_ok(const CANPacket_t *msg) {
  uint32_t sum = 0U;
  for (int i = 0; i < 5; i++) { sum += msg->data[i]; }
  const uint8_t state = msg->data[0];
  // HG: checksum byte is the additive inverse; do not accept the old SUM.
  return !msg->extended && !msg->fd && (GET_LEN(msg) == 7) && (msg->bus == 2U) &&
         (((sum + msg->data[5]) & 255U) == 0U) && (msg->data[3] == 0x20U) && (msg->data[6] == 0U) &&
         ((state == 2U) || (state == 3U) || (state == 4U) || (state == 5U) || (state == 7U));
}

static void sp_reset_protocol(uint32_t now) {
  sp_tx_seen = false; sp_last_request = false; sp_last_state = 2U; sp_tx_credit_us = 0U;
  sp_command_since = now; sp_angle_credit = 1000000U; sp_exit_active = false;
  sp_idle_since = now; sp_cancel_expected = false; sp_pause_cancel_sent = false;
}

static bool hg_tx_390(const CANPacket_t *msg, uint32_t now);
static bool hg_tx_4f4(const CANPacket_t *msg, uint32_t now) {
  bool ok = hg_spas_mode && hg_core_ready() && (msg->bus == 2U) && (GET_LEN(msg) == 8) &&
            (!sp_aux_seen || (get_ts_elapsed(now, sp_last_aux) >= 40000U));
  for (int i = 0; i < 8; i++) { ok = ok && (msg->data[i] == 0U); }
  if (ok) { sp_aux_seen = true; sp_last_aux = now; }
  return ok;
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
  uint32_t value = msg->data[3];
  if (msg->addr == 0x2B0U) {
    value = msg->data[4] >> 4;
  } else if (msg->addr == 0x392U) {
    value = msg->data[7];
  } else {
  }
  return value;
}

static uint32_t hg_compute_checksum(const CANPacket_t *msg) {
  uint32_t result = 0U;
  if (msg->addr == 0x2B0U) {
    for (int i = 0; i < 4; i++) {
      result ^= (msg->data[i] & 15U) ^ (msg->data[i] >> 4);
    }
    result ^= msg->data[4] & 15U;
  } else if (msg->addr == 0x392U) {
    for (int i = 0; i < 7; i++) {
      result += msg->data[i];
    }
    result &= 255U;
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
  } else if (msg->addr == 0x392U) {
    value = msg->data[5];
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
    // Unknown default/fault flags also prevent experimental engagement.
    // dual: ToiUnavail (bit 12) is tracked separately (hg_toi_unavail).
    valid = ((msg->data[1] & 0xC8U) == 0U) && (ABS(torque) < 1000);
  } else if (msg->addr == 0x392U) {
    valid = ((msg->data[0] & 15U) <= 8U) && (ABS((int)(GET_BYTES(msg, 1, 2) & 4095U) - 2048) < 1000);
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
  hg_handover_pending = false;
}

static bool hg_rx_fresh(int i) {
  const RxStatus *s = &hg_rx_checks[i].status;
  return s->msg_seen && s->valid_checksum && s->valid_quality_flag && (s->wrong_counters == 0) &&
         (get_ts_elapsed(microsecond_timer_get(), s->last_timestamp) <= hg_deadlines[i]);
}

// dual: arming needs both MDPS feedback messages, as the host does
// (dual_controller.FEEDBACK_MAX_AGE_US). opendbc's 1 Hz lag check drops
// controls when either is missing for 1 s; this keeps the button latch of host
// and Panda from toggling apart when one of them is missing.
#define HG_FEEDBACK_MAX_AGE_US 900000U
static bool hg_feedback_present(uint32_t now) {
  bool present = true;
  for (int i = HG_RX_LKAS; i <= HG_RX_SPAS; i++) {
    const RxStatus *s = &hg_rx_checks[i].status;
    present = present && s->msg_seen && (get_ts_elapsed(now, s->last_timestamp) <= HG_FEEDBACK_MAX_AGE_US);
  }
  return present;
}

// dual: ToiUnavail (0x250 bit 12) is tolerated only right after a switch to
// LKAS, before any request: the MDPS may report it until 0x248 frames resume.
static bool hg_lkas_feedback_ok(uint32_t now) {
  return hg_rx_fresh(HG_RX_LKAS) && (!hg_toi_unavail ||
         (!hg_last_request && (get_ts_elapsed(now, hg_mode_since) < HG_HANDOVER_ARM_WAIT_US)));
}

static bool hg_ready(void) {
  const uint32_t now = microsecond_timer_get();
  return hg_core_ready() && (hg_spas_mode ? sp_feedback_ok() : hg_lkas_feedback_ok(now));
}

static bool hg_core_ready(void) {
  bool ready = true;
  const uint32_t now = microsecond_timer_get();
  for (int i = HG_RX_CORE; i < HG_RX_COUNT; i++) {
    ready = ready && hg_rx_fresh(i);
  }
  ready = ready && hg_drive && hg_body_ok &&
          // 0.3.15: up to 160 km/h (160 x 32 = 5120; was 90 km/h, 2880).
          hg_zero_speed && (hg_max_wheel_speed <= 5120U) &&
          (!hg_brake_disagrees || (get_ts_elapsed(now, hg_brake_disagreement_since) <= HG_BRAKE_DISAGREE_US)) &&
          !relay_malfunction;
  return ready;
}

static bool hg_pause_window(uint32_t now) {
  return hg_driver_paused || (hg_pause_end_seen && (get_ts_elapsed(now, hg_pause_end) < HG_STANDBY_GRACE_US));
}

static bool hg_standby_allowed(uint32_t now, bool enabled, bool in_request) {
  const int angle = ABS(hg_angle_raw);
  const bool pause_window = hg_pause_window(now);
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
    for (int i = 0; i < HG_RX_COUNT; i++) {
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
      (relay_malfunction ? 256U : 0U) | (hg_spas_mode ? 512U : 0U) |
      (hg_handover_pending ? 1024U : 0U) | ((uint32_t)sp_feedback_state << 12);
    hg_tx_trace.bad_rx = bad_rx;
    hg_tx_trace.driver_offset = (uint32_t)(hg_driver + 1024);
    hg_tx_trace.credit_us = hg_tx_credit_us;
    hg_tx_trace_pending = true;
  }
}


static bool hg_reject(const CANPacket_t *msg, uint32_t now, uint32_t reason) {
  hg_trace_rejection(msg, now, reason);
  hg_disarm();
  return false;
}

// dual: SPAS command (0x390), SPAS 0.4.6.1 rules. The first 0x390 after LKAS
// frames switches the protocol: only a non-commanding frame (2 or 7), only while
// LKAS is idle (no live request, cut or torque).
static bool hg_tx_390(const CANPacket_t *msg, uint32_t now) {
  if (!sp_frame_format_ok(msg)) { return hg_reject(msg, now, 1U); }
  const uint8_t state = msg->data[0];
  const uint8_t seq = msg->data[4];
  const int angle = (int)(int16_t)(uint16_t)(msg->data[1] | ((uint16_t)msg->data[2] << 8));
  if (!hg_spas_mode) {
    const bool lkas_idle = !hg_last_request && (hg_req_cut_frames == 0) && !hg_standby && (desired_torque_last == 0);
    if (!((state == 2U) || (state == 7U)) || !lkas_idle) { return hg_reject(msg, now, 0x400U); }
    hg_spas_mode = true; hg_mode_since = now; hg_handover_pending = false;
    hg_tx_seen = false; hg_last_request = false; hg_standby = false; hg_shutdown_zero_sent = false;
    hg_req_cut_frames = 0; hg_req_valid_frames = 0;
    sp_reset_protocol(now);
  }
  const bool request_active = (state >= 3U) && (state <= 5U);
  // 0.4.6: request 3 straight after active steering, while a driver pause is the
  // reason, is a cancellation and not the start of a handshake.
  const bool exit_frame = (state == 3U) && hg_armed && controls_allowed && hg_ready() &&
    (sp_paused() || sp_cancel_expected) && ((sp_last_state == 5U) ||
    (sp_exit_active && (sp_last_state == 3U) && (get_ts_elapsed(now, sp_exit_since) <= SP_EXIT_WINDOW_US)));
  const bool command_active = request_active && !exit_frame;
  const uint32_t elapsed = sp_tx_seen ? get_ts_elapsed(now, sp_last_tx) : 20000U;
  const uint32_t available = MIN(elapsed, SP_TX_PERIOD_US + SP_TX_CREDIT_US) + sp_tx_credit_us;
  if (sp_tx_seen && ((elapsed < SP_TX_FLOOR_US) || (available < SP_TX_PERIOD_US))) { return hg_reject(msg, now, 2U); }
  if (sp_tx_seen && (seq != ((sp_tx_counter + 1) & 255)) && request_active) { return hg_reject(msg, now, 4U); }
  if (hg_armed && (!controls_allowed || !hg_ready() || (elapsed > 100000U))) { hg_disarm(); }
  // An armed latch the host is not using is given back.
  if (hg_armed && !command_active && !sp_paused() && !hg_handover_pending &&
      (get_ts_elapsed(now, sp_idle_since) > ((sp_last_state == 2U) ? SP_IDLE_TIMEOUT_STATE2_US : SP_IDLE_TIMEOUT_US))) {
    hg_disarm();
  }
  // A cancellation that no pause explains drops the physical-button latch.
  // dual: unless the host switches to LKAS within HG_HANDOVER_US (its first
  // neutral 0x248 keeps the latch; anything else, or the timeout, disarms).
  if (((state == 2U) || (state == 7U)) && sp_last_request && !sp_paused() && !sp_cancel_expected) {
    if (hg_armed && controls_allowed && hg_ready() && hg_handover_band(false)) {
      if (!hg_handover_pending) { hg_handover_pending = true; hg_handover_since = now; }
    } else {
      hg_disarm();
    }
  }
  if ((state == 2U) && (sp_last_state == 7U)) { hg_disarm(); }
  if (exit_frame && !hg_armed) { return hg_reject(msg, now, 8U); }
  if (hg_handover_pending && request_active) { return hg_reject(msg, now, 0x800U); }
  const bool pause_grace = sp_paused() && !sp_pause_cancel_sent &&
    (get_ts_elapsed(now, sp_pause_since) < SP_PAUSE_GRACE_US);
  const int nearest = sp_angle_nearest(angle, now);
  // 0.4.2: a follow frame (see sp_follow_ok) during the driver pause.
  const bool follow = (state == 5U) && (sp_last_state == 5U) && (sp_feedback_state == 5U) && sp_paused() &&
                      hg_armed && controls_allowed && hg_ready() && sp_follow_ok(angle, nearest, sp_angle_travel(now), now);
  if (command_active && (!hg_armed || !controls_allowed || !hg_ready() || (sp_paused() && !pause_grace && !follow))) {
    return hg_reject(msg, now, 8U);
  }
  if ((state == 2U) && !hg_core_ready()) { return hg_reject(msg, now, 16U); }
  // Before activation the angle must be one the wheel had in the last 100 ms, within 1 degree.
  if ((state != 7U) && (state != 5U) && (ABS(angle - nearest) > 10)) { return hg_reject(msg, now, 32U); }
  if (command_active) {
    const bool phase_ok = ((state == sp_last_state) && (state == sp_feedback_state)) ||
      ((state == 3U) && ((sp_feedback_state == 2U) || (sp_feedback_state == 3U) || (sp_feedback_state == 7U))) ||
      ((state == 4U) && (sp_feedback_state == 3U)) ||
      ((state == 5U) && ((sp_feedback_state == 4U) || (sp_feedback_state == 5U)));
    if (!phase_ok) { return hg_reject(msg, now, 64U); }
    if ((state == sp_last_state) && (sp_feedback_state != 5U) &&
        (get_ts_elapsed(now, sp_command_since) > 2200000U)) { return hg_reject(msg, now, 128U); }
  }
  uint32_t angle_credit = 1000000U;
  if (follow) {
    // Pinned to the wheel: the envelope and slew rules start again from here
    // once the pause has ended.
    sp_pause_cancel_sent = true;
    sp_cancel_expected = false;
  } else if (state == 5U) {
    int maximum, rate, lead;
    sp_angle_limits(&maximum, &rate, &lead);
    const bool first = (sp_last_state != 5U);
    const int previous = first ? nearest : sp_last_angle;
    // Beyond the envelope only unwinding is accepted.
    const bool unwind = (ABS(angle) <= (ABS(previous) + (first ? 10 : 0))) && ((angle * previous) >= 0);
    if (((ABS(angle) > maximum) && !unwind) || (ABS(angle - hg_angle_raw) > lead)) { return hg_reject(msg, now, 256U); }
    // Time-based slew credit: at most one nominal 20 ms period of travel plus one count per frame.
    const uint32_t budget = MIN(((uint32_t)rate * 20000U) + 1000000U,
      (first ? 1000000U : sp_angle_credit) + ((uint32_t)rate * MIN(elapsed, 30000U)));
    const uint32_t delta = (uint32_t)ABS(angle - previous);
    if (delta > (budget / 1000000U)) { return hg_reject(msg, now, 512U); }
    angle_credit = budget - (delta * 1000000U);
  }
  if (state != sp_last_state) { sp_command_since = now; }
  // dual: request 2 is the chosen override exit; like 7 it is the pause's cancellation.
  if ((sp_paused() && ((state == 7U) || (state == 2U))) || exit_frame) { sp_pause_cancel_sent = true; }
  if (exit_frame && !sp_exit_active) { sp_exit_since = now; }
  sp_exit_active = exit_frame;
  if (command_active) { sp_idle_since = now; sp_spoof_wait = false; }
  else if (!exit_frame) { sp_cancel_expected = false; }
  else { }
  sp_last_state = state; sp_last_angle = angle; sp_angle_credit = angle_credit;
  sp_tx_seen = true; sp_last_tx = now; sp_tx_counter = seq; sp_last_request = command_active;
  sp_tx_credit_us = MIN(SP_TX_CREDIT_US, available - SP_TX_PERIOD_US);
  return true;
}

// dual: SPAS -> LKAS. Only a neutral, well-formed 0x248 (request off, zero
// torque), only while SPAS is idle: the last 0x390 commanded nothing and the
// MDPS has left 3..5. The LKAS timing starts afresh; the first request may come
// up to HG_HANDOVER_ARM_WAIT_US later.
static bool hg_switch_to_lkas(const CANPacket_t *msg, uint32_t now) {
  const uint32_t raw = GET_BYTES(msg, 0, 3);
  const bool neutral = !msg->extended && !msg->fd && (GET_LEN(msg) == 4) && (msg->bus == 2U) &&
    (hg_compute_checksum(msg) == hg_get_checksum(msg)) && ((raw & HG_PASSTHROUGH_MASK) == 0U) &&
    ((raw & HG_CAMERA_FLAG13_MASK) == 0U) && !GET_BIT(msg, 12U) && (((int)(raw & 0x7FFU) - 1024) == 0);
  const bool spas_idle = !sp_last_request && !sp_exit_active &&
    !((sp_feedback_state >= 3U) && (sp_feedback_state <= 5U));
  const bool ok = neutral && spas_idle;
  if (ok) {
    hg_spas_mode = false; hg_mode_since = now; hg_handover_pending = false;
    hg_tx_seen = false; hg_last_request = false; hg_standby = false; hg_shutdown_zero_sent = false;
    hg_req_cut_frames = 0; hg_req_valid_frames = 0;
    hg_armed_since = now; hg_lkas_arm_wait_us = HG_HANDOVER_ARM_WAIT_US;
    desired_torque_last = 0; rt_torque_last = 0; ts_torque_check_last = now;
    sp_last_request = false; sp_tx_seen = false;
  }
  return ok;
}

static void hg_rx(const CANPacket_t *msg) {
  const uint32_t now_rx = microsecond_timer_get();
  const bool sp_was_paused = sp_paused();
  if ((msg->addr == 0x2B0U) && ((msg->bus == 0U) || (msg->bus == 2U))) {
    // SAS11 SteeringAngle: signed 16 bits, 0.1 degree (0.3.15 standby gate).
    hg_angle_raw = (int)(int16_t)(uint16_t)(msg->data[0] | ((uint16_t)msg->data[1] << 8));
    sp_rx_angle(now_rx);
  }
  if (msg->bus == 2U) {
    if (msg->addr == 0x392U) {
      sp_rx_392(msg, now_rx);
    }
    if (msg->addr == 0x250U) {
      hg_toi_unavail = (msg->data[1] & 0x10U) != 0U;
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
      if (down) {
        if (!hg_button_down) {
          hg_button_press_seen = true;
          hg_button_frames = 0U;
        }
        hg_button_frames = MIN(hg_button_frames + 1U, 255U);
      } else if (hg_button_down && hg_button_press_seen) {
        hg_button_press_seen = false;
        if (hg_armed) {
          if (hg_button_frames < HG_HOLD_FRAMES) {
            hg_disarm();
          }
        } else if (hg_button_frames <= HG_TAP_FRAMES) {
          // dual: in SPAS mode the MDPS must also rest in 2, 3 or 7 (SPAS 0.4.6.1);
          // in LKAS mode ToiUnavail must be clear.
          hg_armed = hg_ready() && hg_feedback_present(now_rx) &&
                     (hg_spas_mode ? sp_arm_stable(now_rx) : !hg_toi_unavail);
          hg_armed_since = now_rx;
          hg_lkas_arm_wait_us = 500000U;
          sp_idle_since = now_rx;
          controls_allowed = hg_armed;
        } else {
        }
      } else {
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
  sp_rx_after(sp_was_paused, now_rx);
  if (hg_handover_pending && (get_ts_elapsed(now_rx, hg_handover_since) > HG_HANDOVER_US)) {
    hg_disarm();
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
    if ((state == 2U) && hg_spas_mode) {
      valid = valid && hg_armed && controls_allowed && hg_ready() && sp_tx_seen && sp_last_request &&
              (sp_feedback_state == 5U) && !sp_paused() && (get_ts_elapsed(now, sp_last_tx) < 100000U);
    } else if (state == 2U) {
      valid = valid && hg_armed && controls_allowed && hg_ready() && hg_tx_seen &&
              (hg_last_request || (hg_req_cut_frames > 0) || hg_standby) && !hg_driver_paused &&
              (get_ts_elapsed(now, hg_last_tx) <= 100000U);
    } else {
    }
    // HUD traffic never advances torque timing, counters, credit or arming.
    return valid;
  }
  if (hg_handover_pending && (get_ts_elapsed(now, hg_handover_since) > HG_HANDOVER_US)) {
    hg_disarm();
  }
  if (msg->addr == 0x4F4U) {
    return hg_tx_4f4(msg, now);
  }
  if (msg->addr == 0x390U) {
    return hg_tx_390(msg, now);
  }
  if (msg->addr != 0x248U) {
    hg_trace_rejection(msg, now, 64U);
    return false;
  }
  if (hg_spas_mode && !hg_switch_to_lkas(msg, now)) {
    return hg_reject(msg, now, 0x400U);
  }
  // The previous accepted frame requested, was a tolerated request cut, or standby.
  const bool in_request = hg_last_request || (hg_req_cut_frames > 0) || hg_standby;
  if (hg_armed && !in_request) {
    // 0.3.19: armed with the wheel past 80 degrees, the host waits (angle pause);
    // the 500 ms to the first request start once the wheel is under 80.
    if (ABS(hg_angle_raw) >= HG_STANDBY_MIN_ANGLE_RAW) {
      hg_armed_since = now;
    } else if (get_ts_elapsed(now, hg_armed_since) > hg_lkas_arm_wait_us) {
      hg_disarm();
    } else {
    }
  }
  if (hg_armed && (!hg_ready() || !controls_allowed)) {
    hg_disarm();
  }
  const uint32_t raw = GET_BYTES(msg, 0, 3);
  const int torque = (int)(raw & 0x7FFU) - 1024;
  const bool request = GET_BIT(msg, 12U);
  const uint8_t sequence = (raw >> 14) & 15U;
  // dual: in a handover window only neutral frames (or the switch) are accepted;
  // a request needs ToiUnavail clear.
  if ((hg_handover_pending && (request || (torque != 0))) || (request && hg_toi_unavail)) {
    hg_trace_rejection(msg, now, 0x800U);
    hg_disarm();
    return false;
  }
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
  // dual: inside the handover band (near straight, under 45 km/h) and outside
  // a driver pause window, a request-off frame is a cancel, never a cut: the
  // host cuts only past 85 degrees and never hands over during or right after a
  // pause. With a pause window open the v0.3.19 order (2 cuts, then standby) holds.
  const bool cut = !request && hg_request_cut_allowed(now, enabled) &&
                   !(hg_handover_band(true) && !hg_pause_window(now));
  if (!request && (torque != 0) && !cut) {
    hg_trace_rejection(msg, now, 1U);
    hg_disarm();
    return false;
  }
  // 0.3.15: request off with zero torque during the driver pause (+ grace).
  const bool standby = !request && (torque == 0) && !cut && hg_standby_allowed(now, enabled, in_request);
  // Host cancellation must also release the physical-button latch. Without
  // this, the next press would toggle host and firmware in opposite directions.
  // dual: unless the host switches to SPAS within HG_HANDOVER_US (its first
  // 0x390 idle frame keeps the latch; anything else, or the timeout, disarms).
  if (!request && !cut && !standby && in_request) {
    if (enabled && hg_handover_band(true) && !hg_pause_window(now)) {
      hg_handover_pending = true;
      hg_handover_since = now;
      hg_armed_since = now;
    } else {
      hg_disarm();
    }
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
  hg_button_press_seen = false;
  hg_button_frames = 0U;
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
  // dual: LKAS mode at start; the host opens each drive with neutral 0x248 so
  // the MDPS publishes 0x250, then its first 0x390 (state 2) switches to SPAS.
  hg_spas_mode = false; hg_handover_pending = false;
  hg_handover_since = 0U; hg_mode_since = 0U; hg_lkas_arm_wait_us = 500000U; hg_toi_unavail = false;
  sp_feedback_state = 0U; sp_last_state = 2U; sp_feedback_since = 0U; sp_feedback_frames = 0U;
  sp_driver = 0; sp_driver_sum4 = 0; sp_driver_paused = false; sp_release_pending = false; sp_driver_release_since = 0U;
  sp_tx_seen = false; sp_last_request = false; sp_pause_cancel_sent = false; sp_aux_seen = false;
  sp_cancel_expected = false; sp_spoof_wait = true; sp_host_wait = true; sp_exit_active = false;
  sp_last_tx = 0U; sp_last_aux = 0U; sp_tx_credit_us = 0U; sp_command_since = 0U; sp_angle_credit = 1000000U;
  sp_pause_since = 0U; sp_idle_since = 0U; sp_calm_since = 0U; sp_exit_since = 0U;
  sp_last_angle = 0; sp_tx_counter = 0; sp_driver_slot = 0U; sp_angle_slot = 0U; sp_angle_count = 0U;
  for (uint32_t i = 0U; i < SP_DRIVER_WINDOW; i++) { sp_driver_ring[i] = 0; }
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
