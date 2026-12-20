# v0.4.1: LKAS button on release, 5 s hold changes the steering mode

Branch `azera-hg-spas-lkas`, install link `crash4ksa/azera-hg-spas-lkas`. On top of v0.4.0. **Not driven yet.**

## The LKAS button

The button now acts when you let go, on the comma and on the Panda alike. Both count the 0x050 frames (5 Hz) during which it is down, so they decide on the same frames:

| Press | Not engaged | Engaged |
|---|---|---|
| 1 to 5 frames (up to about 1 s) | engages on release | disengages on release |
| 6 to 24 frames | nothing | disengages on release |
| 25 frames or more (about 5 s) | mode changes at the 25th frame; release does nothing | mode changes; stays engaged |

A button held when the car starts does nothing until it is pressed again. Disengaging now happens on release: about 0.2 s later than before for a normal tap.

## Modes

Hold 5 s to cycle Auto → LKAS only → SPAS only → Auto. Every drive starts in Auto.

- **Auto:** as v0.4.0 (SPAS under 46 km/h, LKAS from 46, LKAS back to SPAS under 40).
- **LKAS only:** LKAS (`0x248`) at every speed, with the v0.3.19 rules (51 km/h shown to the MDPS while engaged).
- **SPAS only:** SPAS (`0x390`) at every speed, with the SPAS 0.4.6.1 rules (the angle envelope narrows with speed).

Not engaged, the protocol changes at once. Engaged, the new mode takes over at the next straight (wheel under 15°, no override) inside the Panda's band, using the same handover as Auto: LKAS only from 42 km/h, SPAS only under 42 km/h (Panda: from 40 / under 45). Outside the band the protocol in use keeps steering, and the new mode starts at the next engagement.

## On the comma screen

*HG steering: Auto* / *LKAS only* / *SPAS only*, with a second line and a single chime (the `prompt` sound), for 2.5 s, engaged or not. carstate announces the change to selfdrived as 1, 2 or 3 `altButton2` button events (nothing else uses that type). `car_specific.py` turns them into the events `hgSteeringAuto`, `hgSteeringLkas` and `hgSteeringSpas`, appended to `cereal/log.capnp` (@98 to @100), with their alerts in `selfdrive/selfdrived/events.py`. cereal loads its schema at runtime, and appended enum values are wire-compatible with the prebuilt binaries.

## Feedback wake

Not engaged, when `0x250` or `0x392` is missing (none for 0.9 s), the comma sends that protocol's idle frames for 1 s, once per drive and protocol, at any speed. Before, a drive that started above 46 km/h never sent `0x390`, so `0x392` could be missing and the Panda refused to engage. Idle SPAS frames (request 2) steer nothing; the SPAS-only port sent them up to 160 km/h.

## Panda firmware `HG-DUAL-SPAS-LKAS-v0.4.1`

sha256 `d7c9885020ecb50a29d27adf07f186fb251f5e74f5ca75168416669d988500c8`, 77,144 bytes, reproducible. Only the button rule changed (`HG_TAP_FRAMES 5`, `HG_HOLD_FRAMES 25`). The Panda knows nothing of the modes: it follows the protocol of the host's frames, as in v0.4.0.

## Tests

885 pass (30 new in `test_v041.py` and `test_v041_image.py`):
- the firmware at every press length, engaged and not;
- a button held at start;
- comma and Panda agreeing on every press length;
- the mode cycle;
- the announcement and the screen message, run against the installed `events.py` and `car_specific.py`;
- switching while engaged, inside and outside the band;
- a drive that starts at 80 km/h.

The v0.3.x tests that pressed and checked on the same frame now check on the release frame.

11 deliberately broken versions were each caught by a behaviour test (dev/validation-041/mutation-checks.txt).
