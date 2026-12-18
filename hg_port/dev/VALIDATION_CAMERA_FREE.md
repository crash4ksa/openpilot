# v0.3.11 verification record — 2026-11-26

No device was connected during these checks. The owner's successful zero-speed
steering report applies to the v0.3.10 temporary CLU1 test. The permanent profile
and physical camera removal are new and remain to be verified on the vehicle.

## Executed checks

- Firmware compiled with the real STM32F4 toolchain and -Werror. F4 application
  signature, size and hash verified. Bootstub was not modified.
- Full suite: 547 cases executed, 543 passed. Four older migration-guard cases
  failed because the new default test stimulus intentionally has no camera.
  Their legacy-only fixture was corrected to include the old camera messages;
  no migration guard was relaxed.
- Final targeted run: 134 passed, covering those legacy fixtures plus the new
  camera-independent startup, MDPS feedback gating, CLU integrity, zero-speed
  policy, actual native dispatcher and existing native trace decisions.
- Actual production CarInterface/CarController and PID execute with no CAN1
  frames. No Bus.cam parser in beta. Missing 0x250 permits only inactive zero
  bootstrap; genuine valid feedback and a later button edge are still needed.
- Actual F4 driver forwarding block preserves raw input and changes only the
  MDPS copy. All 512 CLU speed encodings in both units were checked, covering
  all 128 counter values. Higher speeds, unit bits, counter and non-speed bits
  survive unchanged. EMS floor and ESC/VSM byte preservation also checked.
- All 2048 standard IDs on all three source buses checked against the new
  routing policy; CAN1 is neither a source nor a forwarding destination.
- Unknown/old native parameter identities block transmission and forwarding.
- Real code tested for bad/missing/stale/wrong-port MDPS feedback and CLU loss,
  frozen/jumped counters, wrong DLC and unavailable speed. Torque remains
  gated; real wheel speed and brake states are not replaced by spoofed values.
- Exact v0.3.10 upgrade, dependency guards, rollback, interruption recovery,
  and failed-live-check behavior exercised. The live guard is a subscriber;
  it creates no actuator or CAN publisher.
- Local import/encoding/no-input smoke verification passed against the built
  image. It explicitly reports physical_mdps_validation=false and can_tx=0.

## Recorded format evidence

`camera-neutral-recorded-evidence.json` was generated from actual old rlogs:
route00000027--b3474f9878, segments0,2,4, physical camera bus2 in that historical
layout. 18,305 stock0x248 frames, no bad sum checksums, zero reserved pattern in
all frames. 17,525 were inactive zero with flag13 clear. This supports the fixed
format; it does not prove a camera-free cold start.

The pinned upstream pandad source was also inspected: can_send_thread sends
fresh sendcan contents without promoting CarState validity. Existing selfdrived
initialization has its normal six-second timeout; no initialization condition
or carState.canValid signal was overridden for this bootstrap.
Source: https://github.com/sunnypilot/sunnypilot/blob/737a6c4236e843034680c951005b38d15815363f/selfdrive/pandad/pandad.cc

## Build identity

- Native profile: 12672
- Firmware: `HG-BETA384-v0.3.11-unknown-DEBUG`
- Firmware bytes: 72620
- Firmware SHA256: `e3cbea23430d79a976fea2e34a91561b9dcd6ea1ca3080b5d0e76d37fc145cb8`

Changed installed files relative to v0.3.10:

- `opendbc_repo/opendbc/car/hyundai_hg/beta_config.py`
- `opendbc_repo/opendbc/car/hyundai_hg/carcontroller.py`
- `opendbc_repo/opendbc/car/hyundai_hg/carstate.py`
- `opendbc_repo/opendbc/car/hyundai_hg/fingerprint.py`
- `opendbc_repo/opendbc/car/hyundai_hg/hg_controller.py`
- `opendbc_repo/opendbc/car/hyundai_hg/selection.py`
- `opendbc_repo/opendbc/car/hyundai_hg/values.py`
- `opendbc_repo/opendbc/safety/modes/hyundai_hg.h`
- `opendbc_repo/opendbc/safety/safety.h`
- `panda/board/obj/panda.bin.signed`
