# Azera HG 0x248 — v0.3.13 release notes

v0.3.13 is v0.3.12 with two host-only fixes. The Panda firmware is still the same signed v0.3.11 binary (`HG-BETA384-v0.3.11-unknown-DEBUG`, SHA256 `e3cbea23…5cb8`). The cap of 384, the firmware slew limit of 4 up / 6 down, the real-time delta of 104, the driver limits, the 60 km/h MDPS speed floor and the 90 km/h limit are all unchanged.

This is still an experimental build: `road_ready_claim: false`. No steering-torque limit has been physically validated.

## What changed

| Change | v0.3.12 | v0.3.13 | Why |
| --- | --- | --- | --- |
| Torque release rate | 6 counts per 10 ms | **3 counts per 10 ms**. 6 is used only when the firmware's driver limiter requires it (see below). | On the 0.3.12 drive (route `00000003--a4c8dbe321`), 42 of the 44 MDPS faults (ToiFault + FailStat, DTC C1805) came while the request was falling 6 counts per frame for 3–5 frames in a row. Adding torque at 4 per frame never faulted: 0 faults in 3,223 frames, including ramps up to 260 counts. The i40 camera releases at 1–3 counts per frame and never used two 6-count steps in a row. |
| Cruise display (0x420) | Cruise is available only for values 0x20 and 0x28. Any other value raised `vehicleSensorsInvalid`. | Available whenever bit 0x20 is set. Unknown values are no longer a sensor fault. | Same fix as SPAS 0.4.6.1. Using cruise produced 0x30, 0x68 and 0x70, and the old rule disengaged steering with "TAKE CONTROL IMMEDIATELY". |

The build-up rate stays at 4 counts per frame. A one-frame drop to 0 (driver pause, cancel or shutdown) is unchanged. The 0.3.12 drive had five of these, including 86 → 0 and 68 → 0, and none faulted.

### Why 6 is still allowed in one case

The firmware's driver limiter (opendbc `driver_limit_check`, `max_rate_down = 6`) rejects a frame when the torque is above the driver-limited bound and falls by less than 6. The bound is 384 − (driver − 50) × 2 when you push against the torque. At 3 counts per frame the host would break that rule, and the firmware would reject frames. So `release_step()` releases at 3 unless 3 would leave the torque above that bound. Then it releases at 6, or straight to the bound. This happens only while you push against the wheel, between 50 and 150 counts of driver effort, with high torque applied. Above 150 the existing driver pause drops torque to 0 in one frame, as before.

Replaying the requests and driver torque recorded on the 0.3.12 drive through both limiters (open loop) gives:

| Limiter | Frames releasing ≥ 6 counts | Runs of 2+ consecutive releases of ≥ 5 counts |
| --- | --- | --- |
| 0.3.12 | 1,415 | 262 |
| 0.3.13 | 0 | 0 |

### Release times at 3 counts per frame

| Change | 0.3.12 | 0.3.13 |
| --- | --- | --- |
| 384 → 0 | 0.64 s | 1.28 s |
| 260 → 0 | 0.44 s | 0.87 s |
| 176 → 0 (stock camera peak) | 0.30 s | 0.59 s |
| +100 → −100 | 0.42 s | 0.59 s |
| 0 → 260 (build-up, unchanged) | 0.65 s | 0.65 s |

Curve exits unwind a little later. If you notice a small overshoot when leaving a curve, try `--profile v0311` (half the gain) before anything else.

Changed files:
- `opendbc_repo/opendbc/car/hyundai_hg/{beta_config,hg_controller,carstate,selection}.py`, in payload and tools/payload
- `restore.py` (build id), `tools/verify.py` (checks the release rates), `manifest.json` and `tools/manifest.json`
- `tests/test_recovery.py`, this file, `README.md`, `SHA256SUMS`
- New: `reference/v0313_sources_and_tests.zip`, which replaces the 0.3.12 sources ZIP and contains everything it had.

## Not in this build: real speed to the MDPS during override

Pausing the 60 km/h speed floor while you steer is a firmware change: the floor is applied by the Panda as it forwards EMS11 and CLU1 to the MDPS. The change is written and tested, but it is **not built**. This workspace has no ARM GCC (the compiler every earlier HG firmware was built with), and package installs are turned off. The source is in `reference/v0313_sources_and_tests.zip` under `fw0314/`:

- `firmware_speed_floor_pause.patch`: two forwarding conditions in `safety.h` and a three-line helper in `modes/hyundai_hg.h`. The floor is skipped while the existing firmware driver pause is active: from driver effort ≥ 150 until it stays below 100 for 200 ms. The host already holds zero torque for that whole window and resumes 100 ms after the floor returns.
- `test_fw_floor_pause.py`: 8 tests run against a native build of the patched C code. All pass. 6 of them fail on the shipped firmware source, as expected.
- With the patch applied, the full suite gives 603 passed. The one failure is the installer check that the shipped firmware source matches the signed binary, which is correct until the firmware is rebuilt.

One open question for that build: during the pause the host keeps the 0x248 request bit on with zero torque, and the MDPS would then see the real (possibly low) speed. How the MDPS reacts to that has never been recorded. Watch 0x250 on the first drive with that firmware.

## Install over v0.3.11

1. On a computer, unzip this package and copy `base/sunnypilot-1f7233c.bundle` from your v0.3.11 package into this package's `base/` folder. It is the same 243 MB file, and `SHA256SUMS` checks it.
2. Copy the folder to the comma under `/data` (for example `/data/hg-0313`), not inside `/data/openpilot`.
3. In an SSH shell outside the comma tmux session, run `cd /data/hg-0313 && python3 restore.py --verify-package`. It must print `PACKAGE_OK`.
4. Roll back v0.3.11 with **the v0.3.11 package**: `python3 restore.py --rollback`, then `sudo reboot`. The installer refuses a new install while the previous one is still active.
5. Parked in P, with the brake pressed and the ignition on: `python3 restore.py --install`, then `sudo reboot`.
6. After startup, still parked: `python3 restore.py --enable`, then `sudo reboot`. The physical LKAS button and live MDPS feedback are still needed to steer.
7. Optional passive check: `python3 restore.py --check-buses`.

Coming from v0.3.11, you also get the 0.3.12 changes: gain profile **A** is the default (twice the v0.3.11 gain), and the steer/engage threshold is −3.6 km/h. To drive with the exact v0.3.11 gains, run `python3 restore.py --profile v0311`, then `sudo reboot`.

## First drive

- **Where:** an empty road, hands on the wheel, brake ready. The LKAS button is the first cancel.
- **What to look for:** whether the MDPS faults ("LKAS signal error", steering suddenly dropping) are gone or much rarer. Note the time of any that still happen.
- **Cruise:** turn cruise on and use it. Steering should no longer disengage with "TAKE CONTROL IMMEDIATELY".
- **Curves:** check how the wheel unwinds at curve exits.
- **After the drive:** run `python3 tools/collect_last_log.py` and send the archive. Read DTCs with DiagZone only after the log is saved.

## Verification done for this build

- **Full suite:** the 0.3.12 suite plus 31 new tests (`tests/test_v0313.py`): 596 passed. The new tests check:
  - release at 3 and build-up at 4;
  - zero crossings;
  - the firmware-required 6 under four driver loads, with every frame accepted by the native C safety;
  - that releasing at 3 alone would be rejected by that safety;
  - the cruise values 0x00, 0x20, 0x28, 0x30, 0x68 and 0x70.
- **Regression check:** the release and cruise tests fail on the 0.3.12 code.
- **Package tests:** `tests/test_recovery.py`, 18 passed.
- **Mock device:** `tools/verify.py` passed on a mock device root, including the F4 signature.
- **Recorded data:**
  - The 0.4.6 drive's CAN, replayed through the 0.3.12 carstate, raises `vehicleSensorsInvalid` in 906 frames starting at 50.964 s. Through the 0.3.13 carstate it raises it in 0.
  - The open-loop limiter replay shown above.
- **Limits of these checks:**
  - pycapnp, tqdm, crcmod and pycryptodome were not available, so tests ran with test-only stand-ins (inside the sources ZIP, never installed).
  - No device, `--stage` or `--install` was run.
  - The base bundle was checked by its recorded hash only.
  - Whether a 3-count release removes the MDPS faults is a hypothesis from one drive, not a proven result.
