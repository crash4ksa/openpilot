"""Development starting configuration, not a measured HG vehicle tune.

Live selection requires the installed beta's explicit selection record.
Installation starts in read-only mode; selection never bypasses engagement gates.
"""
BETA_CAR = "HYUNDAI_AZERA_HG_LATERAL_BETA"
# Firmware torque limit (Panda safety parameter 20864 = 384 + flags). Kept at 384
# for future testing; the host never asks for more than HOST_TORQUE_CAP.
STEER_MAX = 384
# 0.3.14: host request cap. The MDPS faults when the request is 256 or more for
# longer than ~100 ms (16 of 16 faults on two drives). 250 was tested on the car
# with hg_cap.py on Dec 18 and replaces that script.
HOST_TORQUE_CAP = 250
# 0.3.14: controlsd's +/-1 maps to this many counts, so the PID's own limit is
# the real cap: "Turn Exceeds Steering Limit" can now appear when the car runs
# out of torque, and logs read 1.0 at the cap. The profiles below stay written
# in 384-count units and are multiplied by PID_GAIN_SCALE (384/250 = 1.536) when
# loaded, so every request under 250 counts is the same as in v0.3.13 + cap 250.
PID_TORQUE_SCALE = HOST_TORQUE_CAP
PID_GAIN_SCALE = STEER_MAX / PID_TORQUE_SCALE
# 0.3.15: build up at 5 counts per 10 ms (was 4) and release at 5 (was 3), as
# tested on the car on Dec 18 with hg_rates.py and hg_release.py: no faults at
# full lock or driving. The stock i40 camera released at 5 for 15 frames in a
# row without a fault; 6 for 3-5 frames is the known fault (below).
STEER_DELTA_UP = 5
# 0.3.13: release torque at 3 counts per 10 ms (was 6). On the 0.3.12 drive
# (route 00000003--a4c8dbe321) 42 of 44 MDPS faults (ToiFault + FailStat,
# DTC C1805) came while the request was being released at 6 counts per frame
# for 3-5 frames in a row; adding torque at 4 never faulted. The i40 camera
# releases at 1-3 counts per frame. The firmware still allows up to 6.
STEER_DELTA_DOWN = 5
# The firmware's driver limiter (max_rate_down 6) makes a frame invalid when the
# torque is above the driver-limited bound and falls by less than 6. Only then
# does the host release faster, at this rate or straight to the bound.
STEER_DELTA_DOWN_FIRMWARE = 6
# Experimental EMS11 speed-floor profile. Real wheel speeds remain unmodified.
SAFETY_PARAM = 0x5180  # dual SPAS + LKAS (LKAS-only: 0x3180, SPAS-only: 0x4007)
# 0.3.14: the Panda raises the MDPS copy of the speed to 51 km/h (was 60), as
# tested with hg_floor.py on Dec 18. 0.3.15: always, also while the driver
# steers (pausing it disengaged steering on the car; hg_nopause.py worked).
MDPS_EMS_SPEED_FLOOR_KPH = 51
MDPS_CLU_SPEED_FLOOR_KPH = 51
# 0.3.16: the floor pauses only in a low-speed standby (see STANDBY_* below):
# the MDPS sees the real speed, for the normal light low-speed assist, only
# while you steer below FLOOR_PAUSE_MAX_KPH with the request bit already off.
MDPS_SPEED_FLOOR_PAUSED_DURING_OVERRIDE = True
# 0.3.17: 51 km/h only while engaged; not engaged, the MDPS sees the real speed.
MDPS_SPEED_FLOOR_ONLY_WHILE_ENGAGED = True
FLOOR_PAUSE_MAX_KPH = 40  # the same in the Panda (HG_FLOOR_PAUSE_MAX_SPEED_RAW)
# 0.3.14: the MDPS faults when the request bit stays set with the wheel past 90
# degrees for 0.95 s (Dec 18: both faults after exactly 95 frames at 90 degrees
# or more; confirmed by the user). As opendbc does for Hyundai, clear the request
# bit for 2 frames while keeping the torque, but after 75 frames at 85 degrees or
# more instead of opendbc's 89: on Dec 18, 89 would have cut only 50-80 ms before
# the faults. The firmware allows exactly this (HG_REQ_* in hyundai_hg.h).
MAX_ANGLE_DEG = 85.
MAX_ANGLE_FRAMES = 75
MAX_ANGLE_CUT_FRAMES = 2
# 0.3.14: the gear reads "unknown" for a moment when shifting out of N (two
# vehicleSensorsInvalid alerts on Dec 18). Keep the last known gear this long.
GEAR_UNKNOWN_HOLD_S = 0.5
# 0.3.15: standby. While the driver pause holds (driver steering, zero torque)
# and the wheel is at this angle or more, the request bit is cleared until the
# angle is back under it or the pause ends. On Dec 18 (route 00000018) all 6
# MDPS faults were 90-degree faults in hand-steered turns (228-396 degrees), and
# the 2-frame cut only delayed them by ~0.2 s. The firmware keeps the session.
STANDBY_ANGLE_DEG = 85.
# 0.3.19: angle pause. The comma never steers with the wheel at ANGLE_PAUSE_DEG
# or more, with or without your hands on it: it ramps its torque to zero, clears
# the request bit and stays engaged, then steers again once the wheel is back
# under ANGLE_RESUME_DEG. It also arms past it and waits. Dec 19: the request came
# back at 94.7 degrees after a hand-steered turn and the MDPS faulted. The Panda
# allows this pause from 80 degrees (and holds it down to 60).
ANGLE_PAUSE_DEG = 85.
ANGLE_RESUME_DEG = 83.
# 0.3.16: low-speed standby. While the driver pause holds below this speed
# (max wheel speed), the request bit is cleared at any angle, and the Panda
# then shows the MDPS the real speed. v0.3.14 changed the speed with the
# request bit still set, and the MDPS disengaged. The Panda allows standby
# below 48 km/h; the comma enters it below 40 and keeps it while settling.
STANDBY_LOW_SPEED_KPH = 40.
# 0.3.16: after 51 km/h returns to the MDPS (pause end, or 40 km/h reached),
# the request bit stays off this long, so the MDPS has re-enabled LKAS before
# it is asked to steer. Must end inside the Panda's 500 ms grace (the Panda's
# pause ends 100 ms before the comma's).
STANDBY_FLOOR_SETTLE_S = 0.3
# 0.3.17: the floor applies only while engaged, so on arming below this speed
# the MDPS first gets 51 km/h and the request bit stays off STANDBY_FLOOR_SETTLE_S
# (route 00000028: 52 request returns after that settle, MDPS active within
# 20 ms each, no fault). Above it the MDPS already sees the real speed >= 51.
ARM_SETTLE_MAX_KPH = 55.
# 0.3.17: the engine brake switch (0x329) and the ABS brake bit (0x430) may
# disagree this long before the inputs count as invalid (was 50 ms; on release
# the ABS bit drops up to ~51 ms first, which disengaged twice on route 00000028).
BRAKE_DISAGREE_S = 0.2
CAMERA_REQUIRED = False
# Below zero on purpose (0.3.12, as SPAS 0.4.6). car_specific.py raises
# belowSteerSpeed / belowEngageSpeed when vEgo is under these, and the filtered
# vEgo of a stopped car settles a few mm/s below zero (-0.002 m/s recorded on
# this car during SPAS testing), which flashed "Steer Unavailable" at each stop.
# Raw wheel speeds are never negative, so the controller's own wheel-speed gate
# is unchanged; the firmware has no lower speed limit.
MIN_ACTIVE_SPEED_KPH = -3.6
MIN_ENGAGE_SPEED_KPH = -3.6
# 0.3.15: 160 km/h (was 90), as requested for GCC highways; same in the firmware.
MAX_DEVELOPMENT_SPEED_KPH = 160.0
MASS_KG = 1700.0
WHEELBASE_M = 2.845
STEER_RATIO = 14.5
CENTER_TO_FRONT_RATIO = 0.4
TIRE_STIFFNESS_FACTOR = 1.0
STEER_ACTUATOR_DELAY_S = 0.1
PID_SPEED_BP_MS = [55.0 / 3.6, 90.0 / 3.6]
# --- Lateral gain profiles (0.3.12, host only) --------------------------------
# The firmware cap (384), slew (5 up / 6 down max), real-time delta (150) and driver
# limits are unchanged by every profile; only how hard the PID asks changes.
# Written in 384-count units: kp x 384 = counts per degree of steering-wheel
# error. 0.3.14 loads them x PID_GAIN_SCALE with a 250-count PID scale, which
# gives the same counts per degree; requests stop at 250 (HOST_TORQUE_CAP):
#   v0311  19 counts/deg at 55 km/h -> cap reached at 20 deg of error
#   A      38 counts/deg            -> 10 deg   (default)
#   B      77 counts/deg            -> 5 deg
#   C     115 counts/deg            -> 3.3 deg
# ki and kf scale with kp. The stock camera's recorded peak was 176 counts.
# Select with `restore.py --profile NAME`; it takes effect at the next start.
GAIN_PROFILES = {
  "v0311": {"kp": [0.05, 0.04], "ki": [0.005, 0.004], "kf": 0.00002},
  "A": {"kp": [0.10, 0.08], "ki": [0.010, 0.008], "kf": 0.00004},
  "B": {"kp": [0.20, 0.16], "ki": [0.020, 0.016], "kf": 0.00008},
  "C": {"kp": [0.30, 0.24], "ki": [0.030, 0.024], "kf": 0.00012},
}
# 0.3.15: B (2x A) is the default; on Dec 18 it fixed weak centering at 80 km/h.
DEFAULT_GAIN_PROFILE = "B"


def gain_profile(name):
  """Known profile name, or the default for a missing or unknown one."""
  return name if name in GAIN_PROFILES else DEFAULT_GAIN_PROFILE


def loaded_gains(name):
  """The profile as controlsd receives it: 384-unit gains x PID_GAIN_SCALE."""
  gains = GAIN_PROFILES[gain_profile(name)]
  return {
    "kp": [value * PID_GAIN_SCALE for value in gains["kp"]],
    "ki": [value * PID_GAIN_SCALE for value in gains["ki"]],
    "kf": gains["kf"] * PID_GAIN_SCALE,
  }


# Default-profile values, kept for tools and tests that read these names.
PID_KP = GAIN_PROFILES[DEFAULT_GAIN_PROFILE]["kp"]
PID_KI = GAIN_PROFILES[DEFAULT_GAIN_PROFILE]["ki"]
PID_KF = GAIN_PROFILES[DEFAULT_GAIN_PROFILE]["kf"]
TORQUE_SIGN = 1
PHYSICAL_CALIBRATION_VALIDATED = False
