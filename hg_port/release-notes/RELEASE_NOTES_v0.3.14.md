# Azera HG 0x248 — v0.3.14 release notes

v0.3.14 is the first LKAS-only build with a new Panda firmware since v0.3.11. It makes the two edits you tested on the car on Dec 18 permanent (request cap 250, MDPS speed floor 51 km/h). It also adds three fixes: the MDPS sees the real speed while you steer, the request bit is cut briefly so the MDPS 90° rule does not fault, and a short "unknown" gear no longer disengages.

This is still an experimental build: `road_ready_claim: false`.

## What changed

| Change | v0.3.13 (+ your Dec 18 edits) | v0.3.14 | Where |
| --- | --- | --- | --- |
| Request cap | 384; 250 with `hg_cap.py` | **250 in code** (`HOST_TORQUE_CAP`) | comma |
| PID output scale | ±1 = 384 counts | **±1 = 250 counts**. Profiles load ×1.536, so steering below 250 is the same. | comma |
| MDPS speed floor | 60 km/h; 51 with `hg_floor.py` | **51 km/h in the firmware source** | Panda |
| Floor while you steer | Always applied | **Paused** from driver effort ≥ 150 until it stays under 100 for 200 ms. The MDPS gets the real speed. | Panda |
| Wheel past 90° | MDPS faults after 0.95 s | **Request bit cut for 2 frames** after 0.75 s at 85° or more. Torque is kept, and the firmware keeps the session. | both |
| Gear reads "unknown" while shifting out of N | Immediate `vehicleSensorsInvalid` | Last gear kept for up to 0.5 s | comma |
| Firmware torque limit | 384 | **384, unchanged** (kept for future testing) | Panda |

Unchanged from v0.3.13:
- build-up at 4 counts per frame, and release at 3 (6 only when the firmware driver limiter requires it);
- the cruise display fix;
- the driver pause at 150, the 90 km/h limit and every arming gate.

### New firmware

- **Version:** `HG-BETA384-v0.3.14-unknown-DEBUG`.
- **Image:** SHA256 `02f2cbd05e7bd0dabbb051202117588c2a8183c628c29a573efa6b05c5d4450b`, 72,936 bytes, signed with the Panda debug key like every earlier HG image.
- **Compiler:** xPack ARM GCC 14.2.1. This compiler rebuilds the unmodified v0.3.11 sources into the shipped v0.3.11 image byte for byte (`e3cbea23…5cb8`), so every difference in the new image comes from the source changes. GCC 10.3, 12.3, 13.2 and 13.3 did not reproduce it.
- **What changed in the image:** only the HG safety code (`hg_tx`, `safety_fwd_prepare`, a new `hg_request_cut_allowed`, init and disarm). Two other functions moved by a few bytes because new variables shifted memory offsets; their instructions are otherwise the same.
- **Flashing:** pandad flashes the new image by itself at the first start after the install, which takes a few seconds.

### The PID scale: same steering, and the limit warning now works

The profiles are still written as before (`kp × 384` = counts per degree) and are multiplied by 384/250 when they load. Every request under 250 counts comes out exactly as in v0.3.13 with `hg_cap.py --cap 250`. The difference is what openpilot sees at the cap:
- **v0.3.13 + cap:** at the cap openpilot thinks "the car's safety limited me". "Turn Exceeds Steering Limit" could never appear, and the car just ran wide.
- **v0.3.14:** the PID's own limit is the real cap. "Take Control / Turn Exceeds Steering Limit" can appear when:
  - the PID has been at the cap for 0.4 s;
  - you are above 36 km/h and not touching the wheel;
  - the model wants more than 1 m/s² of sideways acceleration and the car gets less than about 83% of it.

On the Dec 18 route every request at or above 250 was below 36 km/h, so the warning would have appeared 0 times there. How often it appears on fast curves is new information from the next drive.

### Why the 90° cut comes at 0.75 s, not opendbc's 0.89 s

opendbc cuts Hyundai's request bit after 89 frames at 85° or more, for a car whose MDPS faults after 1 s. The HG faults sooner. On Dec 18 both 90° faults came after **exactly 95 frames past 90°**:

| Fault | Frames at ≥ 85° | Frames at ≥ 90° | Cut with 89 frames (opendbc) | Cut with 75 frames (v0.3.14) |
| --- | --- | --- | --- | --- |
| 264.9 s, 308°, you steering hard, zero torque | 98 | 95 | 80 ms before the fault | 220 ms before |
| 269.6 s, 129° | 95 | 95 | 50 ms before the fault | 190 ms before |

So the host cuts after 75 frames, then every 78 frames while the wheel stays past 85°. The firmware tolerates a cut only:
- while armed;
- after 75 or more request frames in a row;
- at most once every 700 ms;
- for at most 2 frames.

Outside that window a request-off frame is still a cancel, as before. Torque during the 2 cut frames passes every usual limit. The cut also runs during the driver pause with zero torque, which covers the 264.9 s case.

**What is not known yet:** whether a 2-frame cut resets this MDPS's 90° timer. It does on other Hyundais (that is why opendbc does it), but it has never been tried on the HG.

### `hg_cap.py` and `hg_floor.py` are retired

v0.3.14 contains both values, so neither script is needed. Both scripts check exactly which file they are editing. On a v0.3.14 install, `--status`, `--apply` and `--undo` all report an unknown file and change nothing (tested). You can delete them and their backups in `/data/azera-hg-recovery-state/`.

## Install over v0.3.13

Your car has v0.3.13 plus the `hg_cap.py` and `hg_floor.py` edits. Rolling back restores the whole earlier checkout, original firmware included, so the two edits don't need undoing first.

1. On the computer, unzip this package. Copy `base/sunnypilot-1f7233c.bundle` from your v0.3.13 (or v0.3.11) package into this package's `base/` folder.
2. Copy the folder to the comma. Use `-r`, and make sure `/data/hg-0314` does not exist yet (otherwise the folder ends up nested inside it):
   `scp -r .\Azera_HG_248_Beta_v0.3.14 comma@COMMA_IP:/data/hg-0314`
3. SSH in (outside the comma tmux session):
   `cd /data/hg-0314 && python3 restore.py --verify-package`
   It must print `PACKAGE_OK`.
4. Roll back v0.3.13 with **the v0.3.13 package**, from the folder you installed it from (for example `/data/hg-0313`):
   `cd /data/hg-0313 && python3 restore.py --rollback`
   Then run `sudo reboot`.
5. Parked in P, brake pressed, ignition on:
   `cd /data/hg-0314 && python3 restore.py --install`
   Then run `sudo reboot`. The first start flashes the new Panda firmware.
6. **Wait until the road view is on screen**, then run:
   `python3 restore.py --enable`
   Then run `sudo reboot`. Run too early, `--enable` stops with "Selfdrive must be fresh and disabled". The physical LKAS button and live MDPS feedback are still needed to steer.
7. Optional passive check while parked: `python3 restore.py --check-buses`. It now expects the 51 km/h floor.

The gain-profile choice belongs to each build, so after the install the default profile **A** is active. If you used another profile, select it again with `python3 restore.py --profile NAME`, then `sudo reboot`.

## First drive

Each of these shows in the 0x250 flags in the log. After the drive, run `python3 tools/collect_last_log.py` and send the archive.

- **Tight turns past 90°:** faults about 0.95 s into the turn should be gone. If they still happen, the cut does not reset this MDPS's timer.
- **Steering yourself below 51 km/h:** the MDPS now sees the real speed with the request bit on and zero torque. Watch for ToiUnavail or ToiFault while you steer, and note whether the wheel feels heavier when you let go. The floor returns 100 ms before torque does.
- **Above a real 60 km/h:** the 256 limit and the release rule were measured with the MDPS at 60 km/h or more because of the floor. Check them at 60–90 km/h on real speed.
- **Fast curves:** note any "Turn Exceeds Steering Limit" warnings and where they appear.
- **Shifting out of N:** the "sensor invalid" alert should no longer appear.

## Verification done for this build

- **Full suite:** 638 passed. That is 598 from v0.3.13 after updating the expectations that assumed 384 counts and 60 km/h, plus 40 new tests in `tests/test_v0314.py`. The new tests check:
  - the cap and PID scale;
  - that requests under 250 equal v0.3.13 + cap for every profile;
  - that the PID reports saturation at the real cap and never did with the old scale;
  - the 90° cut end to end (host and native firmware): 2 frames every 78, torque kept, session kept, zero-torque cut during the driver pause;
  - each firmware boundary: fewer than 75 frames, a third frame, closer than 700 ms, rate limit, not armed, HUD;
  - the 51 km/h and 32 mph floors;
  - the floor pause and its timing;
  - the forwarding audit;
  - the gear hold.
- **Mutation checks:** each rule was weakened in turn (old firmware, 3 cut frames, 600 ms, 50 frames, host at 89, no floor pause, floor 60, no gear hold, cap 256, PID scale 384). The new tests fail every time (`validation/mutation-checks-0314.txt` in the sources ZIP).
- **Firmware:** builds with `-Wall -Wextra -Werror`, the signature checks with the debug key, and the toolchain reproduces v0.3.11 exactly.
- **Package tests:** `tests/test_recovery.py`, 19 passed.
- **Mock device:** `tools/verify.py` passed on a mock device root, including the F4 signature. The tests ran with the real pycapnp, crcmod and pycryptodome, not stand-ins.
- **Limits of these checks:**
  - No device, `--stage` or `--install` was run.
  - The base bundle was checked by its recorded hash only.
  - Nothing here shows how the MDPS responds to the cut or to the real speed during override.

## Changed files

- **Comma side:** `opendbc_repo/opendbc/car/hyundai_hg/{beta_config,carcontroller,carstate,hg_controller,interface,selection}.py`, in payload and tools/payload.
- **Panda side:**
  - `opendbc_repo/opendbc/safety/modes/hyundai_hg.h` and `opendbc_repo/opendbc/safety/safety.h`, in payload and tools/payload (reference copies);
  - `panda/board/obj/panda.bin.signed` (new image).
- **Package files:**
  - `restore.py` (build id), `check_runtime.py` (expects firmware v0.3.14);
  - `tools/verify.py` (cap, floor, cut), `tools/forward_audit.py` (51 km/h floor, skips copies while you steer);
  - `manifest.json` and `tools/manifest.json`, `tests/test_recovery.py`;
  - this file, `README.md`, `README_AR.md`, `SHA256SUMS`.
- **Sources:** `reference/v0314_sources_and_tests.zip` replaces the v0.3.13 sources ZIP. It holds the full workspace, the firmware build script and the validation records.
