# HG v0.3.9 software validation

No vehicle, Panda or physical CAN bus was connected to this build environment.
The evidence below distinguishes recorded vehicle traffic from synthetic
software inputs. It does not establish steering response or that C1692 clears.

## Recorded evidence

The supplied route `00000027--b3474f9878`, segments 0 and 2, contains 12,308
physical CAN0 `0x164` frames, all DLC8, with median interval approximately
9.769 ms. Sixteen observed payloads retain their original bytes in forwarding
checks. Earlier relay-connected CAN2 samples have the same message. The old
firmware's global filter explicitly blocked this ID.

The recording also contains a physical CAN0 `0x3A0/DLC6` stream around 20 Hz;
the user identified it as his ESP32 sender and confirmed he will disconnect
it. The three new DLC8 display payloads were independently confirmed by the
user on the cluster. The new software does not infer the DLC8 mapping from
the older DLC6 recordings.

See `vsm-cluster-recorded-evidence.json` and the source filter diff. Generic
Hyundai VSM11/DLC4 fields are not used to rewrite HG VSM data.

## Checks completed

The first complete run reported 479 passing checks and 11 failures, all in
the upgrade transaction path. The migration helper still required the old
build ID for a staged selection. It now reads the target manifest's build ID.
The subsequent targeted run passed 127 checks and exposed one fixture which
had not written the target manifest in its temporary package directory.
That fixture was corrected; all 27 upgrade/deploy checks then passed.
The retained logs are `v039-tests.txt`, `v039-targeted-tests.txt`, and
`v039-transaction-final.txt`. They are development records, not vehicle tests.

Passing coverage includes:

- Compiled native C dispatch and actual F4 RX forwarding: the recorded HG
  0x164/DLC8 bytes reach ports 1 and 2 unchanged, as does 0x220. Non-car VSM
  sources and host-injected VSM are blocked. Stock steering IDs remain blocked.
- Native HUD restrictions: port, DLC, standard frame, allowed byte values,
  zero tail, startup observation, producer conflict and active-state gating.
- Full host interface/PID/native safety sequence: idle white, armed active
  green, driver resistance pause orange, resume green, parked zero torque,
  and rate-limited host display output without disturbing steering pacing.
- External physical CAN0 display producer detection and session suppression.
- Independent host steering/HUD publication and TX-echo freshness. HUD traffic
  cannot conceal a stopped steering stream. Parked auditing rejects non-idle
  display output, nonzero torque, rejected TX and missing or late echoes.
- Old and new routing models, including all standard CAN IDs and the actual
  old v0.3.8 payload; the complete reader loop is exercised for both versions.
- Guarded exact-version migration, old loaded-firmware validation, preserved
  prior selection on guard failure, and file rollback on deployment failure.

The signed F4 firmware was built with ARM GCC, `-Wall -Wextra -Werror`.
`verify.py --root .` passed imports, no-input inhibition, parameter/encoding
checks and F4 image/signature validation. The final standalone additionally
undergoes syntax checking and embedded archive/payload/F4 verification.

## Firmware and scope

- Version: `HG-BETA384-v0.3.9-unknown-DEBUG`
- Signed application size: 72736 bytes
- SHA256: `c3e28c03a7606ec473e4cd5b6ef2aa859f45124ef11bc22182f40db0dc920b71`
- Bootstub: not shipped or changed
- Runtime payload: 21 files; 18 dependency guards
- Seven runtime files differ from v0.3.8: carcontroller, carstate, interface,
  selection, native HG safety, native forwarding dispatcher and signed image.
- The manifest's complete control-limit dictionary equals v0.3.8's dictionary.

The runtime change restores OEM ESC/VSM traffic and adds the requested
non-actuating cluster status. It does not add an ESC emulator, suppress a DTC,
change torque limits, loosen control timing or alter the existing speed floor.

## Reproduce

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=opendbc_repo:. python3 -m pytest -q tests
PYTHONPATH=opendbc_repo python3 -m SCons -C panda --minimal board/obj/panda.bin.signed
python3 build_package.py
PYTHONPATH=opendbc_repo python3 verify.py --root .
```

Requires host GCC, ARM GCC/binutils, Python, pytest, numpy, cffi, pycapnp,
SCons and PyCryptodome. The standalone requires no compiler on the comma.
README_ZERO_SPEED.md and VALIDATION.md are retained historical v0.3.8 notes;
README_VSM_HUD.md and this file describe the current release.
