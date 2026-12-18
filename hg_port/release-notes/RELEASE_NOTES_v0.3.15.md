# Azera HG 0x248 — v0.3.15 release notes

v0.3.15 fixes the 90° fault. While you turn the wheel past 85° yourself, the comma switches its request bit off and keeps the session, so the MDPS has nothing to time.

It also builds in everything you tested on Dec 18, so the four on-car scripts (`hg_nopause.py`, `hg_rates.py`, `hg_release.py`, `hg_speed.py`) are no longer needed:
- the speed floor always on;
- build-up and release at 5 counts per frame;
- profile B;
- steering up to 160 km/h.

This is still an experimental build: `road_ready_claim: false`.

## What changed

| Change | v0.3.14 + your scripts | v0.3.15 | Where |
| --- | --- | --- | --- |
| Hand-steered turns past 85° | Request bit on (zero torque) → MDPS fault ~1.2 s in | **Standby:** request bit off until the wheel is back under 85° or you let go; session kept | both |
| Speed floor 51 km/h | Paused while you steer; `hg_nopause.py` kept it on | **Always on** | Panda |
| Build-up / release | 4 / 3; `hg_rates.py` + `hg_release.py` made it 5 / 5 | **5 / 5** (6 only when the driver limiter needs it), 150 per 250 ms | both |
| Speed limit | 90 km/h; `hg_speed.py` raised it to 160 | **160 km/h** | both |
| Default profile | A | **B** | comma |
| Firmware torque limit | 384 | 384, unchanged | Panda |

Unchanged:
- the 250-count cap with the PID scaled to 250;
- the 2-frame cut after 0.75 s past 85° (it still delays a fault by about 0.2 s if the comma itself holds the wheel there);
- the gear hold;
- the cruise fix;
- the driver pause at 150.

### Why standby, from route 00000018 (Dec 18)

All 6 MDPS faults on that route were 90° faults, and they all looked the same:

| Fault | Wheel | Speed | Your torque | Comma torque | Request bit while ≥ 85° |
| --- | --- | --- | --- | --- | --- |
| 130.6 s | 396° | 9 km/h | 167–705 | 0 | on 76, off 2, on 49 → fault |
| 187.4 s | 344° | 10 km/h | 55–640 | 0 | on 76, off 2, on 39 → fault |
| 209.6 s | 288° | 14 km/h | 86–673 | 0 | on 77, off 2, on 38 → fault |
| 231.2 s | −228° | 7 km/h | 398–658 | 0 | on 77, off 2, on 39 → fault |
| 258.1 s | 280° | 12 km/h | 472–562 | 0 | on 75, off 3, on 39 → fault |
| 313.3 s | 327° | 16 km/h | 285–623 | 0 | on 76, off 2, on 39 → fault |

Three things are clear from this:
- **You were steering, not the comma.** Every time, the comma was in driver pause at zero torque. It never held the wheel past 85° on its own anywhere on the route.
- **The cut doesn't reset the MDPS timer.** The MDPS saw the 2-frame cut every time: its "active" flag dropped for 2 frames and came straight back. But the fault still came about 0.4 s after the bit returned, about 1.2 s in instead of 0.95 s.
- **Turning the bit off loses nothing.** Each time it came back, the MDPS re-activated within one frame.

### How standby works

- **On the comma:** while you are steering (driver pause) and the wheel is at 85° or more, the request bit is off and torque is 0. It turns back on when the wheel is under 85° or the pause ends. The pause ends 300 ms after your effort drops under 100.
- **On the Panda:** a request-off frame with zero torque keeps the session only when all of these hold:
  - you were steering: the driver pause, or up to 500 ms after it ends, because the comma ends its pause 100 ms after the Panda does;
  - the Panda itself reads the wheel at 80° or more;
  - the previous frame was part of the session.

  Anything else is still a cancel. So a cancel at normal wheel angles disarms the Panda exactly as before (after the 2-frame cut window).
- **No torque in standby.** Standby frames must carry zero torque. Two other checks also refuse torque with the request bit off.

### New firmware

- **Version:** `HG-BETA384-v0.3.15-unknown-DEBUG`.
- **Image:** SHA256 `644a2818b59d11a3042c613b10248001c6290d03bc4a160ebe6192ef29abf4c7`, 73,072 bytes, signed with the Panda debug key.
- **Compiler:** xPack ARM GCC 14.2.1, the one that rebuilds v0.3.11 byte for byte.
- **Flashing:** pandad flashes it at the first start after the install.

## Install over v0.3.14 (with the scripts applied)

Rolling back v0.3.14 restores the whole earlier checkout, original firmware included, so none of the four scripts needs undoing first.

1. **On the computer:** unzip this package, then copy it to the comma. Use `-r`, and make sure `/data/hg-0315` doesn't exist yet:
   `scp -r .\Azera_HG_248_Beta_v0.3.15 comma@COMMA_IP:/data/hg-0315`
2. **On the comma (SSH):** reuse the base bundle that's already there, then check the package:
   `cp /data/hg-0314/base/sunnypilot-1f7233c.bundle /data/hg-0315/base/`
   `cd /data/hg-0315 && python3 restore.py --verify-package`
   It must print `PACKAGE_OK`.
3. **Roll back v0.3.14 with the v0.3.14 package:**
   `cd /data/hg-0314 && python3 restore.py --rollback`
   Then run `sudo reboot`.
4. **Install** (wait for the road view; P, brake pressed, ignition on):
   `cd /data/hg-0315 && python3 restore.py --install`
   Then run `sudo reboot`. The first start flashes the new Panda firmware.
5. **Enable** (wait for the road view again):
   `python3 restore.py --enable`
   Then run `sudo reboot`.

Profile B is the default, so after the install it is active without `--profile`. Delete `/data/hg_nopause.py`, `/data/hg_rates.py`, `/data/hg_release.py` and `/data/hg_speed.py`. On v0.3.15 they refuse to change anything (tested), but two of them would print a misleading "Do not drive" status.

## First drive

- **Tight turns where you turn the wheel past 90° yourself:** there should be no MDPS fault and no steering-unavailable alert, and steering should be back as soon as the wheel is straight.
- **Above 90 km/h, in steps:** check centering with profile B and watch for faults. The profile's gains stop rising at 90 km/h.
- **The comma steering past 90° on its own** (rare with the 250 cap): only the 2-frame cut covers this. If a fault comes there, the log will show it.

After the drive, run `cd /data/hg-0315 && python3 tools/collect_last_log.py` and send the archive.

## Verification done for this build

- **Full suite:** 667 passed.
  - 28 new tests in `tests/test_v0315.py`, covering:
    - standby end to end;
    - each Panda boundary: needs the pause, needs 80°, the 500 ms grace, zero torque, cancel at normal angles;
    - the floor always on;
    - 160 km/h;
    - ramps at 5.
  - Tests that encoded v0.3.14 values were updated (rates, 90 km/h, default A, floor pause).
  - The bench now marks the comma "limited" at 1e-2, the same as controlsd (it was 1e-3, which since the 250 scale flagged rounding as a limit).
- **Replay of your 7 turns:** the angle, driver torque and speed from route 00000018, run frame by frame through the comma code and the native firmware.
  - In the log, 6 of these turns faulted, with 115–127 frames past 90° with the request on (the MDPS faults at 95).
  - Replayed on v0.3.15: every frame accepted, the session armed throughout, and fewer than 40 such frames in every turn.
- **Mutation checks:** each new rule was weakened in turn, and the tests caught every one except "standby carries torque". That one survives because two other checks also refuse torque with the bit off, so the test still sees the frame rejected (`validation-0315/mutation-checks.txt`).
- **Firmware:** builds with `-Wall -Wextra -Werror`, and the signature checks out.
- **Package tests:** 20 passed. `tools/verify.py` passed on a mock device root.
- **Not covered:** nothing here shows how the MDPS responds. No device, `--stage` or `--install` was run, and the base bundle was checked by its recorded hash only.

## Changed files

- **Comma side:** `opendbc_repo/opendbc/car/hyundai_hg/{beta_config,carcontroller,hg_controller,selection}.py`.
- **Panda:**
  - `opendbc_repo/opendbc/safety/modes/hyundai_hg.h` (reference copy);
  - `panda/board/obj/panda.bin.signed`.
- **Package:**
  - `restore.py`, `check_runtime.py` (expects firmware v0.3.15, floor always on);
  - `tools/verify.py`, `tools/forward_audit.py` (revision 15);
  - `manifest.json` and `tools/manifest.json`, `tests/test_recovery.py`;
  - this file, `README.md`, `README_AR.md`, `SHA256SUMS`.
- **Sources:** `reference/v0315_sources_and_tests.zip` replaces the v0.3.14 sources ZIP.
