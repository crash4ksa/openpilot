# Azera HG 0x248 — v0.3.12 release notes

v0.3.12 is v0.3.11 with three host-only changes. The Panda firmware is the same signed v0.3.11 binary (`HG-BETA384-v0.3.11-unknown-DEBUG`, SHA256 `e3cbea23…5cb8`), so the cap of 384, the slew of 4 up / 6 down, the real-time delta of 104, the driver limits, the 60 km/h MDPS speed floor and the 90 km/h limit are all unchanged.

This is still an experimental build: `road_ready_claim: false`, and no steering-torque limit has been physically validated.

## What changed

| Change | v0.3.11 | v0.3.12 | Why |
| --- | --- | --- | --- |
| Lateral gain | kp 0.05 / 0.04, ki 0.005 / 0.004, kf 0.00002 | Profile **A**: kp 0.10 / 0.08, ki 0.010 / 0.008, kf 0.00004 | kp 0.05 asks for 19 counts per degree of error; the recorded v0.3.6 drive never requested more than 59 counts, while the stock camera reached 176. A doubles that to 38 counts per degree. |
| Gain profiles | fixed | `v0311`, `A` (default), `B`, `C`, selected with `restore.py --profile` | Change gains between drives without reinstalling. |
| Steer / engage speed threshold | 0.0 km/h | −3.6 km/h | A stopped car's filtered speed reads a few mm/s below zero, which raised belowSteerSpeed and belowEngageSpeed ("Steer Unavailable") at stops. A test now reproduces this with the v0.3.11 values. |

Profile ladder at the 55 km/h breakpoint (kp × 384 = counts per degree of steering-wheel error; ki and kf scale the same way):

| Profile | kp at 55 / 90 km/h | Counts per degree | Cap (384) reached at |
| --- | --- | --- | --- |
| v0311 | 0.05 / 0.04 | 19 | 20° |
| A (default) | 0.10 / 0.08 | 38 | 10° |
| B | 0.20 / 0.16 | 77 | 5° |
| C | 0.30 / 0.24 | 115 | 3.3° |

Changed files: `opendbc_repo/opendbc/car/hyundai_hg/{beta_config,selection,interface}.py` (payload and tools/payload), `restore.py` (build id, `--profile`; `--enable`/`--disable` keep the chosen profile), `tools/verify.py` (checks −3.6 km/h and the selected profile), `manifest.json` and `tools/manifest.json`, `tests/test_recovery.py`, this file, `README.md`, `SHA256SUMS`. New: `reference/v0312_sources_and_tests.zip`.

Unchanged on purpose: the driver-pause rule (150 / 100 counts) and the driver allowance limiter. Both are enforced by the firmware as well, so changing them needs a firmware build; they wait for the first drive data.

## Install (fresh sunnypilot on AGNOS 12.8)

1. On a computer, unzip this package and copy `base/sunnypilot-1f7233c.bundle` from your v0.3.11 package into this package's `base/` folder. It is the same 243 MB file; `SHA256SUMS` checks it.
2. Copy the folder to the comma under `/data` (for example `/data/hg-0312`), not inside `/data/openpilot`.
3. In an SSH shell outside the comma tmux session: `cd /data/hg-0312 && python3 restore.py --verify-package` must print `PACKAGE_OK`.
4. If v0.3.11 was installed with its `restore.py`, roll it back first with the v0.3.11 package (`python3 restore.py --rollback`, then `sudo reboot`): the installer refuses a new install while the previous one is still active. A fresh sunnypilot install skips this step.
5. Parked in P with the brake pressed and ignition on: `python3 restore.py --install`, then `sudo reboot`.
6. After startup, still parked: `python3 restore.py --enable`, then `sudo reboot`. The physical LKAS button and live MDPS feedback are still needed to steer.
7. Optional passive check: `python3 restore.py --check-buses`.

The Arabic guide (`README_AR.md`) still describes the same steps with the v0.3.11 names.

## Switching gain profiles

`python3 restore.py --profile B` (or `v0311`, `A`, `C`), then `sudo reboot` while parked. The change is read at the next start. `python3 restore.py --status` shows the selection record; a record without `gain_profile` means A. `--profile v0311` restores the exact v0.3.11 gains without reinstalling.

## First tests

- Parked: `--verify-package`, `--check-buses`, then confirm the beta engages with the LKAS button as before.
- First drive on profile A: an empty road, hands on the wheel, brake ready, LKAS button as the first cancel, under 60 km/h first. Check that "Steer Unavailable" no longer appears at stops.
- Watch for side-to-side oscillation (back off to `v0311` if it appears), how often steering pauses for driver input, and any LKAS signal error or MDPS fault — note the time it appears.
- Move to B only if A is steady but still weak. Change one thing per drive.
- After each drive: `python3 tools/collect_last_log.py` (see `--help`) and send the archive, with the times of anything you noticed.

## Verification done for this build

- The full v0.3.11 suite plus the new tests: 565 passed. Package tests (`tests/test_recovery.py`): 17 passed. `tools/verify.py` passed on a mock device root with the default profile and with profile C, including the F4 firmware signature.
- Every unchanged file is byte-identical to v0.3.11, and the firmware hash matches the manifest.
- Limits of this check: pycapnp, tqdm, crcmod and pycryptodome were not available, so tests ran with small test-only stand-ins (shipped only inside the sources ZIP, never installed). No device, `--stage` or `--install` was run, and the base bundle was checked by its recorded hash only.
