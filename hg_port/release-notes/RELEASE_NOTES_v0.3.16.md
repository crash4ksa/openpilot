# Azera HG 0x248 — v0.3.16 release notes

v0.3.16 makes two changes:
- **Real speed to the MDPS while you steer below 40 km/h**, done safely, so the steering is light again when you take over at low speed.
- **No "Speed Too High" warning above 90 km/h.**

It needs a new Panda firmware. Everything else is v0.3.15 unchanged:
- the 250 cap;
- 5/5 ramp rates;
- profile B;
- 160 km/h;
- the 90° standby.

This is still an experimental build (`road_ready_claim: false`). The source is public on GitHub: `crash4ksa/sunnypilot`, branch `azera-hg-lateral-beta`.

## 1. Real speed during override, below 40 km/h

**Why v0.3.14's attempt disengaged.** v0.3.14 switched the MDPS to the real speed the moment you started steering, while the request bit was still on. So the MDPS was told "lane keeping requested" at a speed where it doesn't allow lane keeping. Then 51 km/h came back in the same frame as the next request, with no time for the MDPS to re-enable. That's the disengage you saw.

**What v0.3.16 does instead.** It uses the same mechanism as the 90° standby:

| Moment | v0.3.16 |
|---|---|
| You take the wheel (≥150) below 40 km/h | The request bit goes off with zero torque (standby). Only after the Panda has accepted a standby frame does the MDPS see the real speed, about 30 ms in. The steering gets the normal light low-speed assist. |
| You let go (under 100 for 200 ms) | 51 km/h goes back to the MDPS at once. The request bit stays off for **300 ms more**, then steering ramps up from zero. |
| You speed up past 40 km/h while still steering | 51 km/h goes back at 40. The request returns 300 ms later, with zero torque while you're still steering. |
| You take over above 40 km/h | As v0.3.15: the request stays on with zero torque, and the floor stays. |
| Anything that disarms (LKAS press, a fault, a rejected frame) | 51 km/h comes back at once. |

The Panda enforces both rules itself, whatever the comma sends:
- The MDPS is shown the real speed only during an armed standby: request off, zero torque, your pause active, under 40 km/h.
- At any angle, standby is allowed only during your pause (+500 ms) and below 48 km/h. Above 48 km/h, a request-off at normal angles is still a cancel.

**What you'll notice:**
- The wheel gets lighter a moment after you grab it at low speed.
- It gets heavier again when you let go.
- Steering takes back over about **0.5 s** after you let go, instead of 0.3 s, because of the extra 300 ms.

## 2. "Speed Too High" above 90 km/h removed

v0.3.15 raised the speed limit to 160 km/h everywhere except one sunnypilot file, `selfdrive/car/car_specific.py`. That file still warned above 90 km/h and blocked engaging. It now follows the 160 km/h limit.

## Install over v0.3.15

1. **On the computer:** unzip, then copy. `/data/hg-0316` must not exist yet:
   `scp -r .\Azera_HG_248_Beta_v0.3.16 comma@COMMA_IP:/data/hg-0316`
2. **On the comma (SSH):** reuse the base bundle and check the package:
   `cp /data/hg-0315/base/sunnypilot-1f7233c.bundle /data/hg-0316/base/`
   `cd /data/hg-0316 && python3 restore.py --verify-package`
   It must print `PACKAGE_OK`.
3. **Roll back v0.3.15** with the v0.3.15 package:
   `cd /data/hg-0315 && python3 restore.py --rollback`
   Then run `sudo reboot`.
4. **Install** (road view on, P, brake pressed):
   `cd /data/hg-0316 && python3 restore.py --install`
   Then run `sudo reboot`. The first start flashes the new Panda firmware.
5. **Enable** (road view on again):
   `python3 restore.py --enable`
   Then run `sudo reboot`.
6. **Check:** `python3 /data/hg-0316/tools/hg_settings.py`
   It should end with `RESULT: everything matches the expected v0.3.16 settings.` The old `/data/hg_settings.py` expects v0.3.15; replace it with `cp /data/hg-0316/tools/hg_settings.py /data/`.

Profile B is the default. To change profile: `python3 restore.py --profile NAME` and reboot.

## First drive

- **Low speed (parking lot, junction):** take the wheel and turn.
  - The steering should feel light, with no MDPS fault.
  - After you let go, steering should resume in about half a second.
  - Try it several times, including full lock.
- **Speed up past 40 km/h while still holding the wheel:** no fault when steering resumes.
- **Above 90 km/h:** no "Speed Too High" warning.

After the drive, run `python3 /data/hg-0316/tools/collect_last_log.py --host COMMA_IP` and send the ZIP files. The log records:
- each standby;
- each time 51 km/h left and came back (`floor_pauses`, `floor_settles`);
- the `floor_settle` reason.

## Verification done for this build

- **Full suite:** 689 tests passed, of which 21 are new in `tests/test_v0316.py`.
  - The new tests run the comma code, the native firmware and its gateway together. Every frame is checked against two rules:
    1. the MDPS is never shown a speed below 51 while the last request it got was on;
    2. a request returns only after 51 km/h has been shown for 300 ms.
  - Scenarios:
    - takeover at 20 km/h (both directions);
    - speeding up from 30 to 50 km/h while steering;
    - takeover at 45 km/h (unchanged behaviour);
    - grabbing again during the 300 ms;
    - the 7 recorded turns of route `00000018` (angle, your torque and speed frame by frame).
  - Firmware edges:
    - standby below 48 km/h at any angle;
    - real speed needs standby, the pause and under 40 km/h;
    - 51 km/h comes back at 40, on disarm and after a rejected frame.
- **Mutation checks:** each new rule was weakened in turn (13 cases). The behaviour tests caught 12. The one survivor is a backup check that can't be reached: it covers a case standby already handles (`validation-0316/mutation-checks.txt` in the sources).
- **Firmware:**
  - `HG-BETA384-v0.3.16-unknown-DEBUG`, sha256 `e191c7a13ae1e11ee82a8ef5167155e39fa774cdda1e367b5cc485b59c764ac7`, 73,124 bytes;
  - built with xPack GCC 14.2.1 and `-Werror`;
  - reproducible from the sources;
  - signed with the Panda debug key.
- **Package:** 21 package tests passed. `tools/verify.py` gave PASS on the exact file set that installs.
- **Not covered:** none of this shows how the MDPS responds. The order is now safe whichever way the MDPS reacts, but only a drive confirms it.

## Changed files since v0.3.15

- **Comma side:**
  - `opendbc_repo/opendbc/car/hyundai_hg/{beta_config,carcontroller,hg_controller,selection}.py`;
  - `selfdrive/car/car_specific.py`.
- **Panda:**
  - `opendbc_repo/opendbc/safety/modes/hyundai_hg.h`, `safety.h` (reference copies);
  - `panda/board/obj/panda.bin.signed`.
- **Package:**
  - `restore.py` (0.3.16; profile B named as the default);
  - `check_runtime.py` (firmware revision 16);
  - `tools/verify.py`, `tools/forward_audit.py`, `tools/hg_settings.py` (new);
  - manifests, tests, this file, `README.md`, `README_AR.md`, `SHA256SUMS`;
  - `reference/v0316_sources_and_tests.zip` replaces the v0.3.15 sources ZIP.
