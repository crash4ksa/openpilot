# Version history

Full notes for v0.3.12 to v0.3.15 are in [release-notes/](release-notes/). Earlier versions are described in the `README*.md` and `VALIDATION*.md` files in [dev/](dev/).

## v0.3.15 + Speed Too High fix (this branch)

- `selfdrive/car/car_specific.py` raised sunnypilot's **Speed Too High** event above **90 km/h** for the HG car, although v0.3.15 had raised the limit to 160 km/h everywhere else. Above 90 km/h that showed a repeating "Speed Too High" warning while steering continued, and "Slow down to engage" blocked engaging. The event now uses `MAX_DEVELOPMENT_SPEED_KPH`.
- New test: `test_speed_too_high_follows_configured_limit_not_90`.
- Firmware unchanged (v0.3.15). `BUILD_ID` unchanged, so existing selection records still apply.

## v0.3.15 (Dec 18, 2026): new firmware

- **Standby** fixes the 90° fault in hand-steered turns.

  Route `00000018` had six MDPS faults, all the same way: you turned the wheel past 90° (228–396°) while the comma was paused at zero torque with the request bit on. The v0.3.14 two-frame cut happened every time but did not reset the MDPS timer.

  Now, while you steer past 85°, the request bit is off and the session is kept. The Panda allows it during the driver pause (+500 ms) with its own angle reading at 80° or more.
- The speed floor is **always on** again. The v0.3.14 pause while steering disengaged steering on the car.
- Build-up and release at **5 / 5** counts per frame, and a **150** limit per 250 ms (was 4 / 3 and 104). Tested on the car with no faults, and centring at 80 km/h improved.
- Steering up to **160 km/h** (was 90).
- Default gain profile **B**.

## v0.3.14: new firmware

- Request cap **250** in code: the MDPS faults at 256 or more for over about 100 ms. The PID output is scaled to 250 (profiles load ×1.536).
- MDPS speed floor **51 km/h** (was 60). In v0.3.14 it was paused while the driver steers; v0.3.15 reverted that.
- Two-frame request cut for the 90° rule, after 0.75 s past 85°.
- A briefly unknown gear while shifting is held for 0.5 s instead of disengaging.

## v0.3.13

- Torque released at 3 counts per frame instead of 6: 42 of 44 MDPS faults on the v0.3.12 drive came during 6-count releases.
- Cruise display values other than `0x20` / `0x28` no longer disengage steering.

## v0.3.12

- Gain profiles `v0311`, `A` (default), `B` and `C`, selectable without reinstalling.
- Steering and engagement from standstill (−3.6 km/h thresholds).

## v0.3.11: new firmware

- **Camera-free:** the i40 camera is no longer needed or forwarded; the comma generates `0x248` on its own from start-up.
- The MDPS speed floors (EMS11 and CLU1, 60 km/h at the time) became permanent.

## v0.3.8 to v0.3.10

- v0.3.8: first experimental EMS11 speed floor for the MDPS.
- v0.3.9: restored ESC/VSM `0x164` forwarding to the isolated MDPS; added the cluster status on `0x3A0`.
- v0.3.10: temporary CLU1 test; steering worked at an actual 0 km/h.
