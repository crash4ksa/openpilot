# Azera HG 0x248 — v0.3.17 release notes

v0.3.17 makes two changes:
- **No more disengagements when you release the brake.** Both disengagements on your last drive came from this.
- **Real speed to the MDPS whenever the port is not engaged.** 51 km/h is sent only while steering is engaged.

It needs a new Panda firmware. Everything else is v0.3.16 unchanged:
- the 250 cap;
- 5/5 ramp rates;
- profile B;
- 160 km/h;
- the 90° standby;
- real speed while you steer below 40 km/h.

This is still an experimental build (`road_ready_claim: false`). The source is public on GitHub: `crash4ksa/sunnypilot`, branch `azera-hg-lateral-beta`.

## What the last drive showed (route 00000028, v0.3.16)

- **0 MDPS faults.**
- **62 low-speed takeovers.** Each one followed the same steps:
  1. the request went off;
  2. the real speed went to the MDPS;
  3. 51 came back;
  4. there was a 300 ms wait.

  Then the request came back, 52 times in all, and the MDPS accepted it within 11–20 ms every time.
- **The 2 disengagements (at 4:05 and 6:18 into the drive) were both brake releases, at about 20 km/h.** The car has two brake signals: the ABS brake bit (`0x430`) and the engine brake switch (`0x329`). The port checks that they agree, so that a broken signal can't hide a brake press.
  - When you lift your foot, the ABS bit drops about 50 ms before the engine switch.
  - This happened 91 times on the drive, lasting 0 to 51 ms.
  - The limit was 50 ms. Twice it went just over, and the Panda and the comma both cancelled.
  - It showed as "cancel", but the LKAS button was not pressed.

## 1. Brake signals may disagree for 200 ms

The Panda, the comma controller and the car state now all allow **200 ms** (was 50 ms). A brake signal that is really stuck or broken still disengages steering after 200 ms. Pressing the brake still does not disengage: steering continues, as before.

## 2. Real speed when not engaged

| Moment | v0.3.17 |
|---|---|
| Not engaged (driving yourself, parked) | The MDPS gets the real speed. The steering feels as it does without the port, light at low speed. |
| You press LKAS to engage | The MDPS gets 51 km/h at once. Below 55 km/h the comma waits **300 ms** with the request bit off, then starts steering. This is the same wait that worked 52 times on your drive. Above 55 km/h the speed is already over 51, so steering starts at once, as before. |
| Engaged | As v0.3.16: 51 km/h, with real speed only while you steer below 40 km/h. |
| You disengage (LKAS button, or a cancel) | 51 km/h stays until the Panda has passed one frame with the request bit off, about 10 ms. Then the MDPS gets the real speed. |

The Panda enforces this itself, whatever the comma sends: the MDPS never sees a speed below 51 while the last request it was sent was on.

**What you'll notice:**
- At low speed, not engaged, the steering is light like stock (before, it was heavier because the MDPS always saw 51).
- When you engage below 55 km/h, steering starts about 0.3 s after the press.
- When you disengage at low speed, the wheel gets lighter right away.

## Install over v0.3.16

1. **On the computer:** unzip, then copy. `/data/hg-0317` must not exist yet:
   `scp -r .\Azera_HG_248_Beta_v0.3.17 comma@COMMA_IP:/data/hg-0317`
2. **On the comma (SSH):** reuse the base bundle and check the package:
   `cp /data/hg-0316/base/sunnypilot-1f7233c.bundle /data/hg-0317/base/`
   `cd /data/hg-0317 && python3 restore.py --verify-package`
   It must print `PACKAGE_OK`.
3. **Roll back v0.3.16** with the v0.3.16 package:
   `cd /data/hg-0316 && python3 restore.py --rollback`
   Then run `sudo reboot`.
4. **Install** (road view on, P, brake pressed):
   `cd /data/hg-0317 && python3 restore.py --install`
   Then run `sudo reboot`. The first start flashes the new Panda firmware.
5. **Enable** (road view on again):
   `python3 restore.py --enable`
   Then run `sudo reboot`.
6. **Check:** `python3 /data/hg-0317/tools/hg_settings.py`
   It should end with `RESULT: everything matches the expected v0.3.17 settings.` To keep the short command: `cp /data/hg-0317/tools/hg_settings.py /data/`.

**Stage folder.** v0.3.17 stages in its own folder, `/data/hg-248-recovery-stage-0.3.17`, so a leftover stage from an older build no longer stops the install with "Stage identity mismatch". You can delete the old ones to free space: `/data/hg-248-recovery-stage` and `/data/hg-248-recovery-stage-old`.

Profile B is the default. To change profile: `python3 restore.py --profile NAME` and reboot.

## First drive

- **Not engaged, at low speed:** the steering should feel as light as stock.
- **Engage below 51 km/h:** steering should start about 0.3 s after the press, with no MDPS fault. Try it a few times, also from a stop.
- **Disengage with the LKAS button at low speed:** no fault, and the wheel gets lighter at once.
- **Brake to a stop and release, several times:** no disengagement.

After the drive, run `python3 /data/hg-0317/tools/collect_last_log.py --host COMMA_IP` and send the ZIP files. The log records:
- each arm settle (`arm_settles`, reason `arm_settle`);
- the low-speed standbys and floor pauses, as in v0.3.16.

## Verification done for this build

- **Full suite:** 725 tests passed, of which 36 are new in `tests/test_v0317.py`.
  - As in v0.3.16, they run the comma code, the native firmware and its gateway together. Every frame is checked against two rules:
    1. the MDPS is never shown a speed below 51 while the last request it got was on;
    2. a request returns only after 51 km/h has been shown for 300 ms.
  - Scenarios:
    - not engaged at 0–50 km/h: real speed;
    - engaging at 5, 20, 44 and 54 km/h: 51 km/h (or the real speed, if higher) at once, request after 300 ms;
    - engaging at 56 and 80 km/h: no wait;
    - LKAS press while steering at 15 and 30 km/h: real speed within 3 frames, after the request is off;
    - a disarm with the request still on keeps 51 until a request-off frame;
    - brake signals apart for 50–200 ms (kept) and 210–300 ms (disengaged), with either signal leading;
    - both brake releases from route `00000028`, replayed in 10 ms steps, and again with every disagreement three times longer (up to 150 ms).
  - The older tests now model an engaged session where they check the floor.
- **Mutation checks:** each new rule was weakened in turn (11 cases, in the Panda, the controller, the car state and the log audit). The behaviour tests caught all 11 (`validation-0317/mutation-checks.txt` in the sources).
- **Found while testing:** the comma's car state had its own 50 ms brake check. On these releases it would still have cancelled steering, even with the new Panda. It uses the same 200 ms now.
- **Firmware:**
  - `HG-BETA384-v0.3.17-unknown-DEBUG`, sha256 `c8c216451f11b6e0e8a544426c07efc320a27fb84925b5935c6ddb57543a05e7`, 73,132 bytes;
  - built twice with xPack GCC 14.2.1 and `-Werror`, with the same bytes each time;
  - signed with the Panda debug key.
- **Package:** 22 package tests passed. `tools/verify.py` gave PASS on the exact file set that installs.
- **Not covered:** none of this shows how the MDPS responds. Engaging below 51 km/h uses the same 300 ms wait that worked 52 times on the car, but only a drive confirms it.

## Changed files since v0.3.16

- **Comma side:**
  - `opendbc_repo/opendbc/car/hyundai_hg/{beta_config,carcontroller,carstate,hg_controller,selection}.py`.
- **Panda:**
  - `opendbc_repo/opendbc/safety/modes/hyundai_hg.h`, `safety.h` (reference copies);
  - `panda/board/obj/panda.bin.signed`.
- **Package:**
  - `restore.py` (0.3.17; its own stage folder; clearer stage message);
  - `check_runtime.py` (firmware revision 17: real speed expected while parked and not engaged);
  - `tools/verify.py`, `tools/forward_audit.py`, `tools/hg_settings.py`;
  - manifests, tests, this file, `README.md`, `README_AR.md`, `SHA256SUMS`;
  - `reference/v0317_sources_and_tests.zip` replaces the v0.3.16 sources ZIP.
