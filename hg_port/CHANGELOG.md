# Version history

Full notes for v0.3.12 to v0.4.3 are in [release-notes/](release-notes/). Earlier versions are described in the `README*.md` and `VALIDATION*.md` files in [dev/](dev/).

## v0.4.3 (Dec 21, 2026): SPAS follows your hand at hand speed

- **Turning by hand in SPAS is no longer slow.** v0.4.2 led the wheel by at most 4°. The MDPS answers about 90 ms late, so it helped only up to about 30°/s; faster, you dragged it. The lead now also grows with how fast the wheel is already turning: torque part up to 6°, plus 1.2 × the wheel's travel toward your torque in the last 100 ms, at most 60°.
- **Letting go holds the wheel** at one fixed angle (the last command, at most 15° past the wheel) instead of chasing it. Expect about 0.1 s of run-on.
- **New Panda firmware** `HG-DUAL-SPAS-LKAS-v0.4.3` (sha256 `dba352b4…c2f2cbae20`). In the driver pause, a lead toward a confirmed torque may now be 10° plus 2.5 × the wheel's travel in 100 ms (90° at most); without torque, a command may hold or come back toward the wheel, never move away. Everything else is unchanged.
- **Tests:** 914 (5 new, plus a bench model of a hand and a lagging MDPS: the wheel keeps up with 100 and 300°/s hands). 9 deliberately broken versions were each caught. Not driven yet.

## v0.4.2 (Dec 21, 2026): SPAS follows your hand instead of letting go

- **Driver override in SPAS stays in state 5.** The comma commands the wheel's measured angle plus up to 4° in the direction of your torque, so the MDPS helps your hand. There is no 0.5 s hold, and steering resumes after you let go without a new handshake.
- 0x392 driver counts are positive when turning left (99–100 % of samples, Dec 16 SPAS log).
- **New Panda firmware** `HG-DUAL-SPAS-LKAS-v0.4.2` (sha256 `14595c60…d2c162fad`). During its driver pause it accepts request 5 within 0.5° of the wheel, or up to 5° ahead only toward a confirmed torque. It is pinned to the wheel and cannot move it alone. Everything else is unchanged.
- `hg_enable.py --spas-override exit|follow` switches back to the v0.4.1 exit (request 2) and back again, without reinstalling. Follow is the default.
- **Tests:** 909 (24 new). 10 deliberately broken versions: 9 caught, and 1 changes nothing because a second rule refuses the same frames. Not driven yet.

## Branch names (Dec 20, 2026): `-tici`

- On a comma three, sunnypilot 0.10.1 only goes onroad on a branch whose name ends in `-tici` ("Unsupported branch detected" otherwise). Install links are now `crash4ksa/azera-hg-spas-lkas-tici` (dual) and `crash4ksa/azera-hg-lateral-beta-tici` (LKAS only). Same code; the old names stay but cannot drive on a comma three.
- The Vehicle menu may read "unrecognized": the HG is not in sunnypilot's own car list. The port identifies the car itself; do not pick a car there.

## v0.4.1 (Dec 20, 2026): LKAS button on release, 5 s hold changes mode

- **The LKAS button acts when you let go.** A tap (within about 1 s) engages. Engaged, any press shorter than 5 s disengages, on release. The comma and the Panda count the same 5 Hz button frames.
- **Hold LKAS 5 s to change mode:** Auto → LKAS only → SPAS only → Auto. The comma screen shows *HG steering: …* with a chime. A hold neither engages nor disengages. Every drive starts in Auto.
- Engaged, a new mode takes over at the next straight inside the Panda's band (LKAS only from 42 km/h, SPAS only under 42 km/h), otherwise at the next engagement.
- **Feedback wake:** not engaged, a missing `0x250` or `0x392` is woken with its protocol's idle frames for 1 s, once per drive. A drive that starts above 46 km/h can now engage.
- **New Panda firmware** `HG-DUAL-SPAS-LKAS-v0.4.1` (sha256 `d7c98850…d988500c8`). Only the button rule changed.
- New files: `cereal/log.capnp` (three alert names, appended) and `selfdrive/selfdrived/events.py` (their messages).
- **Tests:** 885 (30 new). 11 deliberately broken versions (three firmware, eight comma) were each caught by a behaviour test. Not driven yet.

## v0.4.0 (Dec 20, 2026): dual SPAS + LKAS, branch `azera-hg-spas-lkas`

- **New, separate branch.** Install link `crash4ksa/azera-hg-spas-lkas`. `azera-hg-lateral-beta` (LKAS only, v0.3.19) is unchanged.
- **SPAS below 46 km/h, LKAS from 46 km/h, one LKAS press.** SPAS (`0x390`, angle) uses the rules of SPAS 0.4.6.1; LKAS (`0x248`, torque) uses the rules of v0.3.19. LKAS hands back to SPAS under 40 km/h. Engaged, a switch happens only with the wheel under 15° and no override; it stays engaged through it.
- **SPAS override exit is request 2** (your choice), for the whole pause.
- **Wake:** each drive starts with 1 s of neutral `0x248`, so the MDPS publishes `0x250` as well as `0x392` (auto variant coding). Arming needs both.
- **New Panda firmware** `HG-DUAL-SPAS-LKAS-v0.4.0` (sha256 `fe7e5bef…5ca819542`), safety parameter `0x5180`. The host's frames choose the protocol; a cancel keeps the latch for a switch only inside a narrow band (under 20°, 40/45 km/h, no driver-pause window) and for 400 ms. Outside it everything is exactly as before.
- Found and fixed while testing: the steering-angle input index in `safety.h` (it would have broken angle-source recovery on a closed-relay start), and a latch toggle mismatch when one MDPS feedback message was missing at the press.
- **Tests:** 855 (61 new: firmware switching and rules, the full stack on a 0→60→0 km/h drive with both switches, overrides, ToiUnavail, missing feedback). 17 deliberately broken versions (nine firmware, eight comma) were each caught. **Not driven yet.**

## v0.3.19 (Dec 20, 2026): angle pause past 85°, new firmware

- **Pause, not cancel, past 85°.** Whenever the wheel is at 85° or more, with or without your hands on it, the comma releases its torque at the normal rate, turns the request bit off and stays engaged. It steers again under 83°. Dec 19: the request came back at 94.7° after you let go of a hand-steered turn, and the MDPS faulted 1.1 s later.
- **Engages past 90°.** LKAS pressed with the wheel past 85° engages and waits paused until the wheel is back under 83°.
- **New Panda firmware** `HG-BETA384-v0.3.19` (sha256 `50cbb778…2aee4d67`): the angle pause is allowed from 80° without the driver pause, for any length, and holds down to 60°; armed with no request yet, the 500 ms only run under 80°.
- Trade-off: past 60° a cancel by the comma alone looks like a pause to the Panda; it disarms on the first request-off frame under 60°, or on LKAS.
- The 2-frame cut past 85° no longer fires (the pause comes first). The forward audit knows the angle pause (revision 19).
- **Tests:** 794. The Dec 19 fault replayed: 156 request frames past 90° with v0.3.18, none with v0.3.19, still engaged. Eight deliberately broken versions (three firmware, five comma) were each caught.

## v0.3.18 (Dec 20, 2026): install by link, steering on by default

- **Install by link, no SSH.** At setup choose Custom Software and type `crash4ksa/azera-hg-lateral-beta`. The comma installer clones `github.com/crash4ksa/openpilot`, so the repository is now named `openpilot` (the old `crash4ksa/sunnypilot` address redirects).
- **Steering is on by default.** With no selection record the car comes up as the lateral beta, not read-only. `hg_enable.py --disable` still turns it off; a record that is not `"enabled": true`, or one that can't be read, keeps it read-only. A record with `"enabled": true` from an earlier build counts too.
- Arming is unchanged: steering still needs the physical LKAS press, and the Panda still refuses to transmit without healthy MDPS feedback on the isolated bus.
- `hg_enable.py`: `--enable` on an already enabled car does nothing (it is needed only after `--disable`); `--profile` no longer writes a disabled record on a fresh install; `--status` shows the state the next start will use. `hg_settings.py` follows the same rule.
- **No firmware change:** the Panda image is still `HG-BETA384-v0.3.17` (sha256 `c8c21645…43a05e7`).
- **Tests:** 35 new tests (760 in total) for the selection rule and both tools; four weakened versions of the rule were each caught.

## Docs update (Dec 20, 2026)

- **Road test:** v0.3.17 drove 30 minutes up to 130 km/h, engaged the whole drive, with no MDPS faults, CAN errors or disengagements.
- **120 Ω terminator on the MDPS segment is now a stated requirement.** The MDPS has none inside; without it the isolated segment lost frames, and a single lost MDPS frame ends steering.
- Removed the old lane-camera hardware notes; no camera is part of this port.
- No code or firmware change. v0.3.17 stays current.

## v0.3.17 (Dec 19, 2026): new firmware

- **Brake release no longer disengages.** Route `00000028` (v0.3.16) had two disengagements, both on brake release at about 20 km/h: the ABS brake bit (`0x430`) drops about 50 ms before the engine switch (`0x329`), and the 50 ms agreement limit was crossed twice (91 disagreements of 0–51 ms on the drive). The Panda, the controller and the car state now allow 200 ms. The car state's own 50 ms check was found by the new tests; it would have kept cancelling steering.
- **Real speed to the MDPS when not engaged.** `hg_speed_floor_active` now gives 51 km/h only while armed, or while the last accepted `0x248` still had the request bit on (so after a disarm, 51 stays until a request-off frame has passed). Not engaged, the steering is stock.
- **Arm settle.** Arming below 55 km/h sends request-off frames for 300 ms before the first request, so a request comes only after 51 km/h has been shown for 300 ms (the wait route `00000028` used 52 times with no fault).
- `restore.py` stages in `/data/hg-248-recovery-stage-<version>`, so a leftover older stage no longer stops an install with "Stage identity mismatch".
- `forward_audit.py` revision 17: copies to the MDPS are expected unchanged unless a request was sent in the last second.
- **Tests:** 36 new tests (725 in total), including both brake releases from route `00000028` replayed in 10 ms steps. The older floor tests now model an engaged session. Mutation checks (11 of 11 caught) are in `dev/validation-0317/`.

## v0.3.16 (Dec 19, 2026): new firmware

- **Real speed to the MDPS while you steer below 40 km/h**, so the steering is light when you take over at low speed.

  v0.3.14 tried this for the whole driver pause with the request bit still on, and gave 51 back in the same frame as the next request; steering disengaged on the car.

  Now, below 40 km/h during your pause, the comma first turns the request bit off (low-speed standby). Only after the Panda has accepted that does the MDPS get the real speed. 51 km/h returns when the Panda's pause ends, at 40 km/h, or on any disarm. The request bit stays off 300 ms more.

  The Panda allows standby at any angle below 48 km/h. It lifts the floor only during an armed standby, in the pause, below 40.
- The **"Speed Too High"** fix below is included. `BUILD_ID` is now `HG-LATERAL-BETA-0.3.16`, so testers enable again after updating.
- **Profile C** was tested on the car and felt a bit twitchy; B stays the default.
- **Tests:** 21 new tests (689 in total) check two rules on every frame through the comma code, firmware and gateway:
  - real speed only with the request bit off;
  - the request back only 300 ms after 51 returned.

  Mutation checks are in `dev/validation-0316/`.

## v0.3.15 + Speed Too High fix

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

- **Camera-free:** no lane camera is needed or forwarded; the comma generates `0x248` on its own from start-up.
- The MDPS speed floors (EMS11 and CLU1, 60 km/h at the time) became permanent.

## v0.3.8 to v0.3.10

- v0.3.8: first experimental EMS11 speed floor for the MDPS.
- v0.3.9: restored ESC/VSM `0x164` forwarding to the isolated MDPS; added the cluster status on `0x3A0`.
- v0.3.10: temporary CLU1 test; steering worked at an actual 0 km/h.
