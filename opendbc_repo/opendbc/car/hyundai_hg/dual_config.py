"""Dual SPAS + LKAS coordinator settings (0.4.0). Host only.

One LKAS-button latch, two protocols, one at a time:
  SPAS (0x390 angle, from SPAS 0.4.6.1)  below 40 km/h, and up to 45 km/h
  LKAS (0x248 torque, from v0.3.19)      from 46 km/h to 160 km/h
Between 40 and 46 km/h whichever is in use stays in use (hysteresis).

Engaged, a switch happens only with the wheel near straight (|angle| under
SWITCH_MAX_ANGLE_DEG), with no driver override and no 85-degree angle pause.
Otherwise the protocol in use keeps steering and the switch waits. The Panda
keeps the latch through a switch only inside its own, wider band (20 degrees;
LKAS -> SPAS under 45 km/h, SPAS -> LKAS from 40 km/h).

Speeds are wheel speeds from 0x4B0 in 1/32 km/h, as the Panda reads them:
the fastest wheel for "below", the slowest wheel for "from".
"""
# User choices (Dec 20): SPAS 0-45, LKAS 46-160, LKAS hands back to SPAS at 40,
# switch only near straight.
SPAS_BELOW_KPH = 40.
LKAS_FROM_KPH = 46.
SWITCH_MAX_ANGLE_DEG = 15.

# The MDPS publishes 0x250 only after it has seen 0x248 and 0x392 only after
# 0x390, and keeps each for a few ignition cycles (owner's bench test). The
# Panda needs both (it drops steering when either is missing for 1 s), so
# every drive starts with this much of neutral 0x248 before the first 0x390.
WAKE_US = 1_000_000
# Both MDPS feedback messages must be this fresh to arm and to stay armed
# (Panda: 1 s, its generic receive-lag check).
FEEDBACK_MAX_AGE_US = 900_000

# LKAS -> SPAS: torque ramps to zero at the normal release rate (at most
# 250 counts, 50 frames), then one zero frame with the request bit and one
# without (the Panda's cancel), then 0x390. The ramp gives up after this.
LKAS_RELEASE_TIMEOUT_US = 1_000_000
# Then request 2 (idle) this long, with the MDPS's SPAS side resting in 2, 3
# or 7, before the 3 -> 4 -> 5 handshake. The Panda gives up after 1 s of 2.
SPAS_HANDOVER_WAIT_US = 300_000

# SPAS -> LKAS: request 7 until the MDPS leaves 3..5. The Panda keeps the
# latch 400 ms for the first neutral 0x248; the host gives up after this.
SPAS_RELEASE_TIMEOUT_US = 300_000
# Then neutral 0x248 (51 km/h shown to the MDPS) this long before the first
# request, and a request must follow within LKAS_HANDOVER_WAIT_US (Panda: 1 s).
LKAS_HANDOVER_SETTLE_US = 500_000
LKAS_HANDOVER_WAIT_US = 900_000

# 0.4.1: the LKAS button acts on release, counted in 0x050 frames (5 Hz), the
# same way as the Panda (HG_TAP_FRAMES / HG_HOLD_FRAMES in hyundai_hg.h):
#   a tap (at most TAP_FRAMES down frames, about 1 s) engages on release;
#   engaged, a release before HOLD_FRAMES disengages;
#   holding HOLD_FRAMES (about 5 s) switches the steering mode instead:
#   Auto -> LKAS only -> SPAS only -> Auto. Every drive starts in Auto.
TAP_FRAMES = 5
HOLD_FRAMES = 25
MODES = ("auto", "lkas", "spas")
# Engaged, a switch the mode asks for happens only inside the Panda's band;
# these are the host's edges of it (Panda: under 45 / from 40 km/h). Outside,
# the new mode starts at the next engagement.
BAND_TO_SPAS_BELOW_KPH = 42.
BAND_TO_LKAS_FROM_KPH = 42.
