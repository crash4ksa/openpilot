# Developing the Azera HG port

Everything needed to change the port, test it and build the Panda firmware is in [`dev/`](dev/). [README.md](README.md) describes how the port works; read it first.

## Layout

The checkout root holds the **runtime**: sunnypilot `1f7233c` with the port's 35 files (listed with hashes in [manifest.json](manifest.json)). [`dev/`](dev/) holds the **development tree** they come from, with the tests:

| Path in `hg_port/dev/` | What it is |
|---|---|
| `opendbc_repo/` | opendbc as in the base, with the HG car port, DBC and safety mode. Source of every `opendbc_repo/...` runtime file. |
| `host/` | The changed sunnypilot files (`selfdrive/`, `sunnypilot/`, `system/`). Source of those runtime files. |
| `panda/` | Panda source (sunnypilot panda `7eab6fd` + HG board changes). `panda/board/obj/panda.bin.signed` is the image that ships. |
| `tests/` | 914 tests (pytest). The dual port's own: `test_dual_firmware.py`, `test_dual_host.py`, `test_v040.py`, `test_v041.py` (button, modes, screen message), `test_v042.py` (following the hand, at hand speed, letting go), `test_image_pin.py`. |
| `payload/`, `manifest.json` | The copies and hashes the tests compare with the sources (kept in sync by `sync_to_root.py`). |
| `previous_payload/`, `upstream_host/`, `upstream_panda/`, `reference/`, `release_host/` | Earlier and upstream versions the tests compare against. |
| `bench_stack.py` | The host stack on the bench: car inputs, PID, controller and a native build of the Panda safety mode, frame by frame. |
| `build_safety.py` | Compiles the safety mode with the host gcc for the native tests. |
| `check_buses.py`, `live_check.py`, `trace_idle.py`, `forward_audit.py`, `host_tx_audit.py` | Passive on-device checks: bus topology, forwarding and host TX echoes. They read streams only. |
| `analyze_disengage.py`, `analyze_timing.py`, `record.py`, `run_controller.py` | Log and report analysis, recording and replay helpers. |
| `install.py`, `installer_core.py`, `upgrade.py`, `migration_guard.py`, `deploy.py`, `activation.py` | Earlier installer generations; tested, kept for reference. |
| `README*.md`, `VALIDATION*.md`, `validation/`, `validation-0315/`, `validation-0316/`, `validation-0317/` | Notes and evidence from earlier versions, and the v0.3.15 to v0.3.17 records (test logs, mutation checks, firmware records, the route `00000018` fault table). |
| `build_firmware.sh`, `sync_to_root.py` | Build the firmware; copy the dev tree to the runtime. |

## Run the tests

Needs Python 3.11 or newer, the host `gcc`, and `pytest`, `pycapnp`, `cffi`, `numpy` and `pycryptodome`.

```bash
cd hg_port/dev
PYTHONPATH=opendbc_repo:. python3 -m pytest -q
```

Expect `914 passed` in about 4 minutes. `dev/pytest.ini` keeps pytest inside `dev/`, because the repository root's `conftest.py` needs libraries that are only built on the device.

The tests fall into five groups:

- **Behaviour.** For example:
  - standby during a hand-steered turn;
  - the 90° cut;
  - ramps and the driver pause;
  - the speed floor;
  - "Speed Too High" against the configured limit.
- **Boundaries of the Panda rules.** The native safety library is driven at the edges of every rule.
- **Replays of real turns.** `tests/fixtures/route00000018_turns.json`: angle, driver torque and speed from the drive whose 90° faults led to standby.
- **Agreement checks.** Comma and Panda agree on every limit.
- **File identity.** The checks between `payload/` and the sources.
- **Dual SPAS + LKAS (v0.4.0).** `Stack(spas=True)` runs the real interface, PID, coordinator and C safety with both protocols and an idealised MDPS (`test_dual_host.py`); plain `Stack()` keeps the v0.3.19 suite LKAS-only. `CS.hg` is the coordinator: it reads through to the protocol in use, and protocol fields are written on `hg.lkas` or `hg.spas`.

## Make a change

1. Edit the source in `dev/`: `dev/opendbc_repo/...` for the car port or the safety mode, `dev/host/...` for sunnypilot files.
2. Add or update tests in `dev/tests/`. A new rule should have a test that fails without it.
3. Run the tests.
4. If you changed the safety mode or anything under `dev/panda/`, build the firmware (below).
5. Copy everything to the runtime:
   ```bash
   python3 hg_port/dev/sync_to_root.py --check   # list what differs
   python3 hg_port/dev/sync_to_root.py           # copy, refresh payload/ and both manifests
   ```
6. Run the tests again: they check the refreshed copies.
7. Commit. If the change affects behaviour, bump the version:
   - `BUILD_ID` in `selection.py`;
   - `BUILDER` in `dev/panda/SConscript` for firmware changes;
   - add an entry to [CHANGELOG.md](CHANGELOG.md).

   Steering is on by default (v0.3.18), so a new `BUILD_ID` needs no re-enabling. It only resets a gain profile chosen with `--profile` to the default.

   Everything pushed to `azera-hg-lateral-beta-tici` reaches installed devices as an update, so push only tested builds there.

When you change a value that exists on both sides (cap, rates, speed limit, standby angle, pause thresholds), change both. The agreement tests catch a mismatch.

## Build the Panda firmware

Use **xPack GNU Arm Embedded GCC 14.2.1-1.1** (from the xPack GitHub releases; check its SHA). With it the build is reproducible: the same source gives the same bytes. It rebuilt the shipped v0.3.11 image byte for byte and gives v0.3.17 sha256 `c8c21645…43a05e7`. Other GCC versions build working images with different bytes.

```bash
pip install scons pycryptodome
ARM_GCC=/path/to/xpack-arm-none-eabi-gcc-14.2.1-1.1/bin sh hg_port/dev/build_firmware.sh
cp /tmp/hg-fwbuild.*/panda/board/obj/panda.bin.signed hg_port/dev/panda/board/obj/
python3 hg_port/dev/sync_to_root.py
```

- The script builds in a temporary folder outside the checkout. Inside a git checkout panda embeds the commit hash in the version, so the bytes would change with every commit.
- The image is signed with the public Panda **debug** key (`dev/panda/certs/debug`), like any development Panda build.
- pandad flashes it on the device when the Panda's signature differs.

## Debugging on the car

| Tool | What it does |
|---|---|
| `hg_port/tools/hg_settings.py` | Read-only check of every setting, file and the loaded firmware. |
| `hg_port/tools/collect_last_log.py` | Packages the latest drive's logs. |
| The `hg_controller` cloudlog event | Every 10 frames: arming, request bit, applied counts, reason, standby and cut counts, Panda rejections, publish timing. |
| `HG_TX_REJECT_V2` lines in the pandad log | The first rejected frame, with its reason bits (below), plus timing, data, counter, state and stale inputs. |
| `0x250` flags in the log | `ToiActive` shows the MDPS following; `ToiFault` / `FailStat` mark a fault. Line them up with the `0x248` frames, the angle and the driver torque to find the rule that was hit. |

Rejection reason bits in `HG_TX_REJECT_V2`:

| Bit | Value | Rule |
|---|---|---|
| 1 | `0x1` | Format, or request off with torque |
| 2 | `0x2` | Timing |
| 3 | `0x4` | Counter |
| 4 | `0x8` | Torque without arming |
| 5 | `0x10` | Request without arming |
| 6 | `0x20` | Torque limits |
| 7 | `0x40` | ID not allowed |
| 8 | `0x80` | Torque during the driver pause |

## Moving to a newer sunnypilot

The port changes the sunnypilot files listed in [README §6](README.md#6-the-comma-side), and adds the car port, the DBC and the safety mode. To rebase:

1. Apply the `dev/host/` changes to the new files.
2. Carry over `dev/opendbc_repo/opendbc/car/hyundai_hg/`, the DBC and the safety mode.
3. Re-register the platform and safety mode 35 (check the number is still free).
4. Port the board changes in `dev/panda/board/` onto the new panda.
5. Rebuild the firmware and run the tests against the new tree.

`dev/upstream_host/` and `dev/upstream_panda/` show what the base looked like.
