# v0.4.0: dual SPAS + LKAS

Branch `azera-hg-spas-lkas`, install link `crash4ksa/azera-hg-spas-lkas`. Built on v0.3.19 (LKAS) and SPAS 0.4.6.1. **Not driven yet.**

## What it does

| Speed | Steers with | Rules |
|---|---|---|
| standstill to 45 km/h | SPAS `0x390` angle (+ `0x4F4` zeros at 20 Hz) | SPAS 0.4.6.1 |
| 46 to 160 km/h | LKAS `0x248` torque | v0.3.19 |

One LKAS press arms both. LKAS hands back to SPAS under 40 km/h (fastest wheel); SPAS hands over from 46 km/h (slowest wheel). Engaged, the switch waits for the wheel to be under 15°, with no driver override and no 85° angle pause.

## Switching

- **SPAS → LKAS:** request 7 until the MDPS leaves 3..5. Then neutral `0x248` for 0.5 s (the MDPS now sees 51 km/h), then the LKAS request, from zero at 5 counts per frame. While `0x250` reports ToiUnavail the request waits; if it has not cleared within 0.9 s the session ends cleanly.
- **LKAS → SPAS:** torque to zero at 5 counts per frame, one zero frame with the request bit, one without (the Panda's cancel, kept as a handover), request 2 for 0.3 s, then 3 → 4 → 5.
- **Not engaged:** the protocol follows the speed at once, idle frame to idle frame.

## Wake and feedback

The MDPS publishes `0x250` after `0x248` and `0x392` after `0x390`, and keeps each for a few ignition cycles (owner's bench test). opendbc's 1 Hz receive-lag check drops steering when either is missing for 1 s, so:
- every drive starts with 1 s of neutral `0x248` before the first `0x390`;
- comma and Panda both arm only with both messages seen within 0.9 s; the comma also disarms when either is missing that long.
In carstate, neither message gates CAN validity any more (both appear only after their protocol has been sent).

## Panda firmware `HG-DUAL-SPAS-LKAS-v0.4.0`

sha256 `fe7e5bef1ce3d4a3c21d172492171bf7ba59c7ef95647c9ff453a2c5ca819542`, 77,072 bytes, reproducible with xPack GCC 14.2.1-1.1. Safety parameter `0x5180`; the LKAS-only (`0x3180`) and SPAS-only (`0x4007`) images refuse it, and it refuses theirs.

- Starts in LKAS mode. The first `0x390` in state 2 or 7, with LKAS idle (no request, cut, standby or torque), switches to SPAS. The first neutral `0x248` (request off, zero torque), with SPAS idle (no command, MDPS out of 3..5), switches back.
- TX list: `0x248`, `0x390`, `0x4F4` (bus 2), `0x3A0` (bus 0). RX checks: `0x250` and `0x392` (bus 2) and the nine car inputs. `0x392` from the car side trips the relay check; `0x4F4` is never forwarded.
- Each protocol keeps its own rules, unchanged: SPAS 0.4.6.1 in SPAS mode (handshake, envelope, timing, driver override from `0x392`, idle timeouts), v0.3.19 in LKAS mode (cap, rates, cuts, standby, angle pause, floor).
- SPAS override: request 2 counts as the pause's cancellation, like 3 or 7.
- **Handover:** a cancel normally drops the latch. In the band (wheel under 20°; LKAS → SPAS under 45 km/h, SPAS → LKAS from 40 km/h; no driver-pause window) it opens a 400 ms window instead, in which only idle frames of the old protocol or the switch frame of the new one are accepted. The switch keeps the latch; anything else, or the end of the window, drops it. In the band a request-off `0x248` is a cancel, never one of the two tolerated cut frames; with a driver-pause window open the v0.3.19 order (two cuts, then standby) holds.
- After a switch to LKAS the first request may come up to 1 s later (0.5 s after a press) and never while `0x250` ToiUnavail is set.
- Speed copy to the MDPS: 1 km/h (EMS) / 2 raw (CLU, km/h) while SPAS steers, 51 km/h while LKAS is engaged, the real speed otherwise.

## Comma side

- `dual_controller.py` (new): the latch, the wake, the speed bands and the handovers.
- `hg_controller.py`: v0.3.19, plus hooks used only by the coordinator (external latch, ToiUnavail wait, longer first-request wait after a switch).
- `spas_controller.py` / `spas_config.py` (from SPAS 0.4.6.1): external latch, request 2 as the override exit, a handover mode that cancels with 7 and never sends 2 after 7.
- `carcontroller.py`: the PID's torque drives LKAS, its angle setpoint drives SPAS; in SPAS mode the applied torque is reported as zero, so controlsd holds the PID integrator. `0x4F4` only in SPAS mode.
- `carstate.py`: `steeringPressed` and `steerFaultTemporary` follow the protocol in use. `interface.py`: a rejected `0x390` echo cancels like a rejected `0x248`. DBC: `0x390`, `0x392`, `0x4F4` added.
- `hg_settings.py` shows the dual settings; `verify.py` checks them.

## Tests

855 tests pass (794 from v0.3.19, 61 new):
- `test_dual_firmware.py` (40): protocol selection, arming in each mode, both handovers, the band, the window, ToiUnavail, request 2, the SPAS envelope, the speed copy.
- `test_dual_host.py` (15): the real interface, PID, coordinator and C safety on a 0 → 60 → 0 km/h drive with an idealised MDPS: both switches, engaged throughout, every frame accepted by the Panda. Also: wake, missing feedback, curves, overrides in each mode, ToiUnavail, a button cancel in each mode, idle hysteresis.
- `test_v040.py` (6): identity, image, and the host's bands and timings inside the Panda's.
- The v0.3.19 suite runs unchanged in LKAS-only mode. Version pins accept the dual identity.

17 deliberately broken versions were each caught by the intended test (dev/validation-040/mutation-checks.txt).

## To check on the road

1. Cold start: the button arms within about 2 s of starting the car.
2. Standstill to 40 km/h on SPAS; override and let go; then accelerate through 46 km/h on a straight road (switch to LKAS).
3. Hold 60 km/h, then slow through 40 km/h on a straight road (switch to SPAS).
4. Send the log (`collect_last_log.py`): the debug record carries `protocol`, `handover_phase`, `switches`, `handover_aborts` and the reasons.
