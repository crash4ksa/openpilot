# Azera HG 0x248 — v0.3.19 release notes

v0.3.19 makes the comma **pause instead of cancel** past 85°, and lets it **engage with the wheel past 90°**.

## What you will notice

- **Past 85°, with or without your hands on the wheel:** the comma lets go of its torque at the normal rate, then pauses. It stays engaged and steers again once the wheel is back under 83°. No chime, no fault.
- **LKAS pressed with the wheel past 85°:** it engages and waits, paused, until the wheel is back under 83°. Then it steers.
- **Under 85°:** nothing changes.

## Why

The MDPS faults when the request bit stays on with the wheel past 90° for about 0.95 s. v0.3.15 paused only while your hands were on the wheel. On Dec 19 you let go of a turn at about 95°, the request came back at 94.7°, and the MDPS faulted 1.1 s later.

## What changed

- **Comma:** past 85° it ramps its torque to zero (5 counts per frame, at most 0.5 s), then sends zero torque with the request bit off. Under 83° the request comes back and the torque ramps up from zero. The 2-frame cut no longer fires.
- **Panda firmware `HG-BETA384-v0.3.19`** (sha256 `50cbb778a33930a829f97bf30c27a3adf806c3f6082f676a33e8171b2aee4d67`):
  - a pause (request off, zero torque) is allowed from 80° without your hands on the wheel, for any length, and once paused down to 60°;
  - armed with no request yet, the 500 ms to the first request only run under 80°.
  pandad flashes it automatically on the first start.
- **Trade-off:** past 60°, if the comma cancels on its own (an openpilot alert), the Panda sees a pause; it disarms on the first request-off frame under 60°, or when you press LKAS.

## What did not change

The 250 cap, 5/5 ramp rates, profile B, 51 km/h only while engaged, 160 km/h, the low-speed standby below 40 km/h, the 200 ms brake window, and steering on by default.

## Tests

794 tests pass. The Dec 19 fault replayed frame by frame: v0.3.18 sent 156 request frames past 90°; v0.3.19 sends none, stays engaged and steers again when the wheel comes back. Eight deliberately broken versions of the change (three firmware, five comma) were each caught. Not yet driven.

This is still an experimental build (`road_ready_claim: false`).
