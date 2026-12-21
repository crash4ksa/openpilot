"""SPAS (0x390) settings for the dual SPAS + LKAS port, from SPAS 0.4.6.1.

Geometry-derived, not a measured HG vehicle tune. The LKAS (0x248) settings
stay in beta_config.py; the dual coordinator's own settings are in
dual_config.py. Names and values are those of SPAS 0.4.6.1 unless marked.
"""
# The MDPS copies of EMS11 / CLU1 show this speed while SPAS steers.
MDPS_EMS_SPEED_KPH = 1
MDPS_CLU_SPEED_KPH = 1
# --- Road-use steering envelope (0.4.3) -----------------------------------
# Computed from the vehicle geometry below; NOT a measured MDPS capability.
# Owner-measured travel is 600 +/- 10 deg each side of centre. Commands end
# 20 deg inside the nearest possible stop so the MDPS is never driven into it.
STEER_STOP_MIN_DEG = 590.0
MAX_COMMAND_ANGLE_DEG = 570.0
# ISO 11270 lateral limits through the same bicycle model controlsd uses for
# this car (steer ratio, wheelbase, slip factor). Acceleration is the upstream
# opendbc angle-safety value: 3.0 m/s^2 plus a 6 % road-bank allowance. Jerk is
# the ISO figure of 5.0 m/s^3 in firmware; the host spends 75 % of it
# (3.75 m/s^3), close to the 3.59 m/s^3 upstream opendbc applies.
MAX_LATERAL_ACCEL = 3.0 + 9.81 * 0.06  # m/s^2, firmware bound
MAX_LATERAL_JERK = 5.0                 # m/s^3, firmware bound
MAX_ANGLE_RATE_DEG_S = 100.0           # firmware bound at low speed; host 75 deg/s
# Integer form, shared digit-for-digit with hyundai_hg.h and checked by
# tests/test_spas_043.py against CarParams. Units: 0.1 deg, 0.1 deg/s and
# 0x4B0 wheel speed (1/32 km/h).
#   max angle = min(MAX_ANGLE, ACCEL_K // speed^2 + ACCEL_OFFSET)
#   max rate  = min(MAX_RATE,  JERK_K  // speed^2 + JERK_OFFSET)
#   max lead  = clamp(max rate * 3 // 10, LEAD_MIN, LEAD_MAX)   (0.3 s of travel)
ENVELOPE_MAX_ANGLE = 5700
ENVELOPE_MAX_RATE = 1000
ENVELOPE_ACCEL_K = 1125648820
ENVELOPE_ACCEL_OFFSET = 50
ENVELOPE_JERK_K = 1568367637
ENVELOPE_JERK_OFFSET = 69
ENVELOPE_LEAD_MIN = 50
ENVELOPE_LEAD_MAX = 300
# The host evaluates the envelope 2 km/h above the measured wheel speed so a
# newer firmware speed sample can never make a host command illegal.
HOST_SPEED_MARGIN_RAW = 64
# While the command is held back by the lead window the wheel must move at
# least 1 deg toward the target every second, otherwise the session cancels.
STALL_TIMEOUT_US = 1_000_000
STALL_PROGRESS = 10
# --- Driver override (0.4.5) ------------------------------------------------
# 0x392 torsion-bar counts (12-bit field minus 2048). Checked against the 0x165
# torque signal in the 0.4.4 drive: 0.01 Nm per count, opposite sign.
# Pause when the two newest frames (40 ms) average 75 counts AND the four
# frames x0+x1+x3+x4 average 60 with the same sign. The second sum pairs each
# frame with the one 60 ms older, half a period of the 8 Hz ringing the MDPS
# makes when it turns the wheel by itself, so the ringing cancels and a hand
# does not. Recorded: the two-frame rule alone trips 15 times in 3.6 s of
# hands-off turning; with the second sum the only trips left were an abrupt
# stop and an abrupt start, both removed by the command shaping below.
# Come back once the two-frame mean stays under 50 counts for 400 ms (firmware:
# 200 ms) and the wheel has moved no more than 2 deg in the last 100 ms.
# The sums are shared digit-for-digit with hyundai_hg.h.
DRIVER_WINDOW_FRAMES = 5
DRIVER_PAUSE_SUM2 = 75 * 2
DRIVER_CONFIRM_SUM4 = 60 * 4
DRIVER_RELEASE_SUM2 = 50 * 2
DRIVER_RELEASE_US = 400_000
RESUME_TRAVEL_WINDOW_US = 100_000
RESUME_MAX_TRAVEL = 20
# --- Command shaping (host only; the firmware envelope is unchanged) --------
# After a driver override (0.4.6: only then, and over 0.5 s instead of 1 s)
# the permitted rate rises linearly from zero to the envelope rate over
# RESUME_RAMP_US. A start from the LKAS button has no ramp. Independently, and
# always, the command accelerates at no more than COMMAND_ACCEL and slows down
# on the way into its target, so the MDPS never starts or stops the wheel in
# one frame (0.1 deg/s^2: 300 deg/s^2, full rate after 0.25 s).
RESUME_RAMP_US = 500_000
COMMAND_ACCEL = 3000
# --- Leaving active steering for a driver override (0.4.6, experiment) -------
# 0.4.5 asked the MDPS for state 7 (cancel) and the wheel stayed locked for
# about 0.5 s after the MDPS had acknowledged it. The lomal788 fork leaves
# state 5 by asking for state 3 instead. Now the first frames of a driver
# pause carry request 3 and the measured wheel angle for as long as the MDPS
# still reports 5, at most PAUSE_EXIT_US; after that, and for the rest of the
# pause, the request is 7 exactly as in 0.4.5. Untested on the car.
# Dual port (0.4.0): the owner chose request 2 for the override exit (not 3,
# not 7): while the driver steers, the frames carry request 2 and the measured
# wheel angle, for the whole pause. Every other cancellation still uses 7. The
# firmware accepts 2, 3 or 7 as the pause's cancellation.
PAUSE_EXIT_US = 100_000
PAUSE_EXIT_STATE = 2
# --- Following the driver's hand (0.4.2, default) -----------------------------
# Instead of leaving state 5 when the driver steers (which holds the wheel for
# about 0.5 s), keep request 5 and command the wheel's own measured angle plus a
# lead in the direction of the driver's torque, so the MDPS helps the hand
# instead of holding against it. When the hand comes off, steering resumes from
# where the wheel is, with the usual 0.5 s ramp and no new handshake.
# 0x392 driver counts are positive when turning left (angle increasing): 99-100 %
# of samples on the Dec 16 SPAS log with the MDPS not steering.
# lead (0.1 deg), only in the direction of the torque and none below FOLLOW_MIN_SUM4:
#   torque part: (|x0+x1+x3+x4| - FOLLOW_MIN_SUM4) * FOLLOW_GAIN_NUM // FOLLOW_GAIN_DEN,
#                at most FOLLOW_TORQUE_LEAD (2 Nm held: 5.6 deg);
#   motion part (0.4.3): the wheel's own travel toward the torque in the last
#                FOLLOW_WINDOW_US, x FOLLOW_RATE_NUM / FOLLOW_RATE_DEN (1.2: ~0.12 s
#                of motion ahead, the MDPS's ~90 ms lag plus the loop);
#   together at most FOLLOW_LEAD_MAX.
# Dec 16 SPAS log: the MDPS follows an angle with ~90 ms lag; a hand turns at up
# to ~300 deg/s (95th pct). v0.4.2 had the torque part only (max 4 deg), which
# held the hand to ~30 deg/s. Panda (hyundai_hg.h): 0.5 deg either way, or toward
# a torque with |sum4| >= 160 up to 10 deg + 2.5 x the wheel's travel in 100 ms
# (at most 90 deg).
# selection.json "spas_override": "exit" (hg_enable.py --spas-override exit)
# returns to the v0.4.1 exit (request 2).
FOLLOW_MIN_SUM4 = 240
FOLLOW_GAIN_NUM = 1
FOLLOW_GAIN_DEN = 10
FOLLOW_TORQUE_LEAD = 60         # 6 deg
FOLLOW_WINDOW_US = 100_000
FOLLOW_RATE_NUM = 6
FOLLOW_RATE_DEN = 5
FOLLOW_LEAD_MAX = 600           # 60 deg
# When the torque falls under FOLLOW_MIN_SUM4 (hand off or resting), hold a
# fixed angle: the last command, but at most FOLLOW_COAST_MAX past the wheel.
FOLLOW_COAST_MAX = 150          # 15 deg
FOLLOW_MAX_ANGLE = 5600         # past 560 deg (stops at 590-610) the exit is used
# --- Arming and host timing (0.4.5) -----------------------------------------
# MDPS feedback must have rested in 2, 3 or 7 this long before LKAS arms.
ARM_STABLE_US = 500_000
ARM_STABLE_FRAMES = 25
# Frames leave no closer than 18 ms apart (firmware floor: 12 ms). Steering
# authority is still earned at 15 ms per frame.
HOST_MIN_INTERVAL_US = 18_000
# Armed, not paused and not asked to steer this long: drop the latch, so host
# and firmware cannot stay armed apart. The firmware allows 3 s, or 1 s while
# the host is still sending idle state 2; the host always gives up first.
IDLE_TIMEOUT_US = 2_500_000
IDLE_TIMEOUT_STATE2_US = 800_000
# Same as the LKAS side (beta_config.MAX_DEVELOPMENT_SPEED_KPH). The dual
# coordinator decides which protocol steers at which speed (dual_config.py).
MAX_DEVELOPMENT_SPEED_KPH = 160.0
