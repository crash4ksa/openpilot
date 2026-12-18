# HG v0.3.8 software validation

Scope: exact v0.3.7 upgrade, original comma three / DOS / STM32F4.
No Panda, CAN bus, steering ECU, vehicle or road was connected to this environment.

## Results

The full run after native/runtime edits passed 403 checks and reported four
failures in test adapters. Three adapters selected MockCarState.update rather
than CarSpecificEvents.update; they were corrected. The native comparison was
updated to allow earlier cancellation within a receive batch: the new EMS
freshness check sees a long gap before the old policy's first monitored frame.
It still requires identical final control permission and TX decisions outside
the intentionally changed speed/EMS cases. The affected comparison, all new
zero-speed checks and guarded deploy transactions subsequently passed 52/52.
The baseline v0.3.8 runtime suite contained 411 distinct checks; every check
passed on the final applicable runtime. The test files are included so the full
suite can be rerun. See test-results.txt and targeted-results.txt; failures in
the first file are retained as the actual development record, not hidden.

Coverage includes the actual compiled C dispatcher and the forwarding block
extracted from the F4 RX driver; payload/port isolation, transport checksums,
validity/source/length/mode constraints, no rewriting in the prior mode,
original real-speed upper bound, engine loss, zero-speed D with brake using
actual interface/PID/C safety, P/reverse inhibition, full-input arming after
bootstrap, physical-button and driver-pause interlocks, and transactional
file restoration after health/smoke failures. Synthetic stimuli are explicitly
labelled and are not represented as measured MDPS behavior.

## Firmware

- Application: HG-BETA384-v0.3.8-unknown-DEBUG
- Size: 72476 bytes
- SHA256: 76db65e030d1be6a15fe2e1974231e25d71041d269f22d6f6f459b93882cd9a0
- ARM GCC build: -Wall, -Wextra, -Werror; firmware-build.txt.
- F4 image length, development RSA signature, hash and embedded version verified.
- verify.py: imports, inert no-input behavior, zero-speed CarParams, encoding.
- The installed bootstub is not part of the payload.

The new source changes both RX-driver implementations for consistency; only
F4 is built and distributed for this user. No H7 application is shipped.

## Installer revision 2 validation

39/39 targeted checks passed: `test_forward_audit.py`, `test_deploy.py` and
`test_topology_reader.py`. See `r2-reader-tests.txt`. These are software checks
of the reader and transaction, not physical steering experiments.

The routing comparison compiles the actual previous v0.3.7 safety payload
for parameter 384 and the v0.3.8 payload for parameter 4480; all 2048 standard
IDs on all three source buses are compared. The former comparison initially
used the new firmware's compatibility parameter, exposing its intentionally
stricter reverse-EMS filtering. The test now uses the actual old payload.

The real observer loop is exercised with explicitly synthetic messaging and
time. It accepts the user's CAN0 +1 / CAN1 +2 aggregate changes only with the
required matching forwarding echoes and otherwise healthy inputs. Missing,
wrong, late and duplicate acknowledgements, incomplete paths, sensor faults,
motion, physical error counters, safety rejection and CAN2 TX loss are covered.
Guard failure still preserves the prior runtime and selection, and deployment
verification failure restores the previous files and selection.

Only the positive CAN0/CAN1 aggregate TX-loss observation is reclassified.
The F4 driver combines ALST and TERR in that counter; this change does not
claim that the user's observed increments were definitely arbitration loss.
The 100 ms bound belongs to passive echo observation, not control timing.
Runtime payload and signed F4 application hashes are unchanged from revision 1.

## Installer revision 3 validation

71/71 targeted checks passed: `test_host_tx_audit.py`, `test_forward_audit.py`,
`test_deploy.py` and `test_topology_reader.py`. See `r3-reader-tests.txt`.

The observer now correlates host `sendcan` commands with CAN2 TX-success
echoes. Checks include the actual production idle encoder, independently
ordered subscriptions, repeated payloads, counter wrap, late/missing/wrong
echoes, wrong output ports, invalid checksums, nonzero/active commands,
missing/stalled host publication and explicit rejection echoes. The full
observer loop reproduces CAN0 +4 then +5 and CAN2 +2 aggregate increments,
alongside an additional CAN1 +2 increment. It passes only with both echo
audits and healthy parked state; failure cases retain a nonzero exit status
and do not proceed to installation. The prior transaction checks still pass.

Stimuli are synthetic software inputs, not measured steering behavior.
The user's partial 682/682 forwarding result informed the missing host-audit
coverage; it was not treated as proof of successful host-command delivery or
of harmless arbitration on CAN2. The native counter remains unchanged.
No runtime payload or firmware changes were made for this revision.

## Reproduction

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=opendbc_repo:. python3 -m pytest -q tests
PYTHONPATH=opendbc_repo python3 -m SCons -C panda --minimal board/obj/panda.bin.signed
python3 build_package.py
PYTHONPATH=opendbc_repo python3 verify.py --root .
```

Requires host GCC, ARM GCC/binutils, Python, pytest, numpy, cffi, pycapnp,
SCons and PyCryptodome. No on-device compiler is needed for the standalone file.

## Physical uncertainties

The EMS11 speed byte is supported by generic Hyundai documentation and the
user's HG raw logs. Which message actually controls this MDPS's LKAS minimum
speed has not been confirmed. A successful software run or TX echo is not
proof of ECU acceptance or appropriate steering assist at rest. The earlier
generic live topology error is not resolved by assumption. The detailed
installer guard records exact counter changes and additionally requires the
forwarded-data echo audit described above.
