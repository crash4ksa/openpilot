# Hyundai Azera HG: steering-only port for sunnypilot

> [!WARNING]
> **Experimental. Not road-ready.** This port has been developed and tested on **one car**, a 2012 Hyundai Azera HG with modified hardware (below). It steers only; it never controls gas or brakes. The MDPS limits it works around were found from logs of that one car, not from Hyundai documentation. You are responsible for your car at all times: keep your hands on the wheel, and be ready for the steering to stop or fault at any moment.

This branch (`azera-hg-spas-lkas-tici`) is sunnypilot v0.10.1 `staging-tici` with the **dual SPAS + LKAS** HG port: the MDPS's parking-assist angle interface (SPAS, `0x390`) steers from standstill to 45 km/h, and its lane-keeping torque interface (LKAS, `0x248`) from 46 to 160 km/h, behind one LKAS button ([section 9](#9-dual-spas--lkas-v040)). The LKAS-only port stays on `azera-hg-lateral-beta-tici`. This folder explains how the port works, how to install it, and how to develop it further.

| | |
|---|---|
| Version | **v0.4.3** dual SPAS + LKAS (see [CHANGELOG.md](CHANGELOG.md)) |
| Install | Custom Software link `crash4ksa/azera-hg-spas-lkas-tici` at setup, no SSH ([INSTALL.md](INSTALL.md)) |
| Base | sunnypilot v0.10.1 `staging-tici`, commit `1f7233c` (a prebuilt release branch) |
| Device | original **comma three** with the internal **DOS Panda (STM32F413, "F4")**, AGNOS 12.8 |
| Not supported | comma 3X / any H7 Panda, other sunnypilot versions, other HG cars without testing |
| Steering | Auto: SPAS (angle) from standstill to 45 km/h, LKAS (torque) from 46 to 160 km/h, switching near straight. Hold LKAS 5 s for LKAS only or SPAS only |
| Last road test | **v0.4.x not driven yet.** Its LKAS rules are v0.3.19's (Dec 20, 2026: 30 minutes up to 130 km/h, no MDPS faults); its SPAS rules are SPAS 0.4.6.1's |
| Files changed | 35 files of sunnypilot ([manifest.json](manifest.json)); development tree in [dev/](dev/) |

Contents:
1. [The car and the hardware](#1-the-car-and-the-hardware)
2. [How a steering command travels](#2-how-a-steering-command-travels)
3. [What the MDPS accepts, as measured](#3-what-the-mdps-accepts-as-measured)
4. [CAN messages](#4-can-messages)
5. [The Panda firmware: safety mode 35](#5-the-panda-firmware-safety-mode-35)
6. [The comma side](#6-the-comma-side)
7. [Tuning](#7-tuning)
8. [Known limits and open questions](#8-known-limits-and-open-questions)
9. [Dual SPAS + LKAS (v0.4.0)](#9-dual-spas--lkas-v040)
10. [Install](INSTALL.md) · [Develop](DEVELOPING.md) · [Version history](CHANGELOG.md)

Sections 2 to 7 describe the LKAS side, unchanged from v0.3.19. The SPAS side and the switching between the two are in section 9.

---

## 1. The car and the hardware

**The car.** A 2012 Azera HG with these changes:

- **MDPS** (the electric power steering): replaced with the **facelift HG MDPS (2016–2017)**. The port sends its lane-keeping torque requests on CAN ID `0x248`. This is the only MDPS it has been developed and tested with.

  The original pre-facelift HG MDPS has **not been tested**. Nobody has checked whether it accepts `0x248`, or whether it would have the same limits (section 3).
- **CAN termination:** a **120 Ω resistor** on the isolated MDPS segment (required, see below).

**The comma.** An original comma three whose internal Panda is the STM32F413 ("F4", DOS board). The port's Panda firmware is built for the F4 only.

**Wiring: the MDPS gets its own CAN segment.** The MDPS is taken off the car's CAN network and connected to the Panda's CAN2. The Panda then sits between the car and the MDPS as a gateway:

```
   car CAN network                 comma three Panda (F4)                isolated MDPS
 (engine, ESC, cluster,  ──CAN0──▶  safety mode 35 gateway   ──CAN2──▶  facelift HG MDPS
  steering angle sensor)  ◀─CAN0──  (forwards both ways,     ◀─CAN2──  (0x250, 0x165, 0x5E4)
                                     filters, adds 0x248)
                                    CAN1: not used

 comma off / relay released: the harness relay joins CAN0 and CAN2,
 and the MDPS is back on the car network exactly as stock.
```

| Panda bus | Connected to | Speed |
|---|---|---|
| CAN0 | the car's CAN network | 500 kbit/s |
| CAN2 | the isolated MDPS branch | 500 kbit/s |
| CAN1 | unused | – |

The MDPS keeps its original power, ground and ignition feed.

**A 120 Ω terminator on the MDPS segment is required.** The MDPS has no terminator inside: on the bench it reads open between CAN-H and CAN-L. On the car network it relies on the car's own terminators (60 Ω measured with the relay at rest). Once isolated, nothing terminates its segment, so add a 120 Ω resistor between CAN-H and CAN-L on the CAN2 side. Without it the segment shows CAN errors and loses a frame now and then. The Panda accepts no counter gap on the MDPS messages, so a single lost frame ends steering. With the resistor fitted, a 30-minute drive up to 130 km/h (Dec 20, 2026) had no errors, no MDPS faults and no disengagements.

The software cannot detect a missing terminator or a swapped CAN-H/CAN-L pair, so check both with a multimeter, everything powered off.

Why isolate the MDPS? It lets the Panda (1) be the only sender of `0x248` to the MDPS, (2) give the MDPS a minimum vehicle speed so it accepts steering at low speed (section 3), and (3) keep every other message flowing so the car behaves as stock.

---

## 2. How a steering command travels

```
road camera ─▶ driving model ─▶ desired curvature
  ─▶ controlsd: PID (LatControlHG), output ±1
  ─▶ card ─▶ CarController: ±1 × 250 = request in counts
  ─▶ hg_controller.Controller.step(): cap, driver limit, ramp rates, 90° rules ─▶ 0x248 frame
  ─▶ sendcan ─▶ pandad ─▶ Panda safety mode 35 (checks every frame) ─▶ CAN2 ─▶ MDPS
  ◀─ MDPS feedback 0x250 (driver torque, active/fault flags) ─▶ CarState ─▶ back to the loop
```

Everything runs at 100 Hz (one `0x248` frame every 10 ms). Both the comma and the Panda keep their own copy of the arming state and limits. The comma never sends anything the Panda would reject, and the Panda rejects (and disarms on) anything outside its rules even if the comma misbehaves.

**Engaging, step by step:**

1. **Start-up.** sunnypilot identifies the car passively from CAN traffic: no VIN or firmware queries, nothing sent. It becomes `HYUNDAI_AZERA_HG_LATERAL_BETA`: since v0.3.18 steering is on by default, so a link install needs no extra step. A selection record that is not `"enabled": true` (written by `hg_enable.py --disable`) keeps it `HYUNDAI_AZERA_HG_READ_ONLY` (dashcam), and so does an unreadable record.
2. **Neutral frames.** As soon as the car's own inputs are valid, the comma sends `0x248` with zero torque and the request bit off. The MDPS needs that stream before it reports normally.
3. **Arming: the physical LKAS button.** A press (rising edge of `0x050` bit 28) toggles arming, but only when every input is ready. The comma and the Panda watch the same button independently. Ready means:
   - all ten watched messages are fresh, with valid checksums and counters;
   - gear D;
   - driver door closed and seatbelt latched;
   - wheel speeds no more than 160 km/h;
   - the two brake signals agree (a disagreement of up to 200 ms is tolerated);
   - the MDPS shows no fault flags;
   - the angle sensor status is valid;
   - the relay is working.
4. **Engagement.** The arming edge is turned into an "enable" button event, so sunnypilot engages without cruise control. Cruise state is shown but does not gate anything. MADS is off for this car.
5. **Steering.** From the arming press, the Panda shows the MDPS at least 51 km/h (§3). Below 55 km/h the comma first sends request-off frames for **300 ms** (arm settle, v0.3.17), so the MDPS has taken the raised speed before it's asked to steer. Then the request bit goes on, and torque ramps up from zero at up to 5 counts per frame. If no request starts within 500 ms of arming, both sides disarm. Pressed with the wheel past 85°, it engages and waits paused (no request) for as long as the wheel stays past 83°; the 500 ms only run under 80° (v0.3.19).
6. **Driver takes over.** When your torque on the wheel reaches **150** (MDPS units), both sides enter a **driver pause**: the comma sends zero torque, and the PID is reset. The pause ends when your torque has stayed below **100** for **300 ms** on the comma (200 ms on the Panda, so the Panda is always ready first). Torque then resumes from zero.

   **Angle pause (v0.3.19).** Whenever the wheel is at **85° or more**, with or without your hands on it, the comma releases its torque at the normal rate, then turns the request bit off (zero torque) and **stays engaged**. It steers again once the wheel is back under **83°**. The MDPS faults when the request bit stays on past 90° for about 0.95 s; in a pause it has no request to time.

   **Below 40 km/h** the request bit also goes off during the pause (low-speed standby, v0.3.16), and only then does the Panda show the MDPS the real speed, so you get the normal light low-speed steering. When the Panda's pause ends, or the car reaches 40 km/h, 51 km/h goes back at once. The request bit stays off **300 ms** more, so the MDPS has re-enabled before it's asked to steer: steering takes back over about 0.5 s after you let go.
7. **Disengaging:**
   - pressing LKAS again;
   - any input going stale or invalid;
   - leaving D (a brief unknown gear while shifting is held for 0.5 s);
   - opening the door or unlatching the belt;
   - going over 160 km/h;
   - an MDPS fault flag;
   - any frame the Panda rejects (the comma sees the rejection echo and cancels at once).

   **Braking does not disengage.** This port only steers, so the brake is left to you, and sunnypilot's "pedal pressed" disengagement is removed for this car only.

   After disarming, the Panda keeps 51 km/h until it has passed one frame with the request bit off, then the MDPS gets the real speed again (v0.3.17).

---

## 3. What the MDPS accepts, as measured

The facelift MDPS has rules nobody had documented. They were measured on that MDPS only; another MDPS may differ. Each was found from logs where the MDPS faulted (`ToiFault` / `FailStat` in `0x250`, DTC C1805), then confirmed by a change that stopped the faults.

| MDPS rule (observed) | Evidence | What the port does |
|---|---|---|
| A request of **256 counts or more** held for more than about 100 ms faults the MDPS. | 16 of 16 faults on two drives; 250 tested on the car with no faults. | The comma never asks for more than **250** (`HOST_TORQUE_CAP`). The Panda's limit stays at 384 for future tests. |
| **Releasing torque too fast** faults it. | Route `00000003`: 42 of 44 faults came while the request fell 6 counts per frame for 3–5 frames in a row. Ramping up at 4 per frame never faulted. | Build-up and release at **5 counts per frame**, tested on the car with no faults. 6 is used only when the Panda's driver limiter demands a faster drop. |
| The **request bit on with the wheel past 90°** for about **0.95 s** faults it, even at zero torque. | Faults after exactly 95 frames past 90°. Route `00000018`: 6 of 6 faults in hand-steered turns (228–396°). | **Standby:** while you steer past 85°, the request bit is off. Also, after 0.75 s past 85° with the comma steering, the bit is cut for 2 frames. |
| It does not steer at **low speed**: it enables from about 50 km/h and keeps working down to about 45 km/h. | MDPS behaviour on the car; a 0 km/h test with a raised speed worked. | **Speed floor:** the Panda raises the vehicle speed in the copies of `0x316` (EMS11) and `0x4F0` (CLU1) that go to the MDPS to at least **51 km/h**. |
| Showing it a speed below its range **while the request bit is on** ends lane keeping. Giving 51 back in the same frame as a request doesn't let it re-enable. | v0.3.14 showed the real speed for the whole driver pause with the request bit on; steering disengaged on the car (Dec 18). | **Low-speed standby (v0.3.16):** real speed only after the request bit is off; 51 back 300 ms before the request returns. The same 300 ms is used after arming (v0.3.17). Route `00000028` (v0.3.16): 52 returns of the request after 51 came back, each taken by the MDPS within 11–20 ms, with no fault. |
| Bit 13 of `0x248` set leads to `FailStat`. | `FailStat` about 27 ms after the bit appeared, in all three attempts. | The port always sends bit 13 as 0, and the Panda rejects frames with it set. |

**About the speed floor.** Only the MDPS sees the raised speed, and only while steering is engaged (since v0.3.17). The car, the cluster and the comma always see the true speed. Real speeds above 51 km/h pass unchanged, and the wheel-speed message `0x4B0` is never changed.

The side effect: while engaged at parking speeds, the MDPS gives the power assist it would give at 51 km/h, so the wheel is heavier than stock. The history:
- v0.3.14 sent the real speed for the whole driver pause, with the request bit still on; that disengaged steering on the car.
- v0.3.15 kept the floor always on.
- v0.3.16 shows the real speed during an armed low-speed standby, while you steer below 40 km/h with the request bit already off (§2).
- v0.3.17 also shows the real speed whenever the port is not engaged, so driving yourself feels like stock. On arming, 51 km/h comes first and the request 300 ms later; on disarming, 51 stays until a request-off frame has passed.

**Torque at standstill.** DiagZone showed about 13.7 Nm of motor torque with profile A at a stop and about 18.7 Nm with profile B. Higher gains reach the 250-count cap sooner. The MDPS's own assist curve then sets the final torque.

---

## 4. CAN messages

All signals are defined in [`opendbc_repo/opendbc/dbc/hyundai_azera_hg_receive_only.dbc`](../opendbc_repo/opendbc/dbc/hyundai_azera_hg_receive_only.dbc). They are also listed in [docs/CAN_SIGNALS.csv](docs/CAN_SIGNALS.csv). Names such as `ToiActive` are inferred from behaviour, not taken from Hyundai documents.

**Sent by the comma**

| ID | Bus | Rate | Content |
|---|---|---|---|
| `0x248` | CAN2 (MDPS) | 100 Hz | Lane-keeping request, DLC 4, little-endian. Bits 0–10: torque + 1024 (counts). Bit 12: request active. Bit 13: must be 0. Bits 14–17: counter (+1 per frame). Byte 3: checksum = (byte0 + byte1 + byte2) mod 256. All other bits 0. |
| `0x3A0` | CAN0 (car) | 20 Hz | Cluster status (the HG's original LDWS display ID), DLC 8. Byte 0: 1 = available, 2 = steering, 6 = engaged but not steering (arming or driver pause); bytes 1–7 are zero. Sent from 2.5 s after start, and only while no other ECU sends `0x3A0`. |

**From the MDPS (CAN2)**

| ID | Content |
|---|---|
| `0x250` | Status, DLC 4. Bits 0–10: driver torque + 1024. Flags: bit 11 `MdpsDef`, 12 `ToiUnavail`, 13 `ToiActive` (MDPS is following requests), 14 `ToiFault`, 15 `FailStat`. Counter: byte 2 low nibble. Checksum as `0x248`. |
| `0x165` | Driver torque (inverted) and motor output (bits 12–23, minus 2048; uncalibrated). |
| `0x5E4` | MDPS warning lamp status. |

**From the car (CAN0) and used for control**

| ID | Use |
|---|---|
| `0x2B0` SAS11 | Steering angle: int16, 0.1°, positive = left. Byte 3 = 7 when valid. 4-bit counter, XOR-nibble checksum. The sensor may appear on CAN0 or CAN2; one source is chosen and never mixed. |
| `0x4B0` | Four wheel speeds, 14 bits each, 1/32 km/h. |
| `0x316` EMS11 | Ignition, engine running, vehicle speed (byte 6, km/h). Speed floor applied to the MDPS copy. |
| `0x4F0` CLU1 | Cluster speed (bits 8–16, 0.5 units, km/h or mph per bit 6), 7-bit counter. Speed floor applied to the MDPS copy. |
| `0x329` | Brake switch (byte 4) and accelerator. |
| `0x430` | Second brake signal (ABS). Must agree with `0x329` within 200 ms (v0.3.17; on release it drops about 50 ms before `0x329`). |
| `0x59B` | Gear (byte 1: 5 = D). |
| `0x690` | Driver door, seatbelt, turn lamps. |
| `0x050` | Stalks and the **LKAS button** (bit 28). |
| `0x420` | Cruise display state (shown only). |
| `0x220`, `0x260` | Yaw rate, accelerations, gas (shown only). |
| `0x164` | ESC/VSM: forwarded to the MDPS untouched. The MDPS needs it once it is isolated. |

---

## 5. The Panda firmware: safety mode 35

Source: [`opendbc_repo/opendbc/safety/modes/hyundai_hg.h`](../opendbc_repo/opendbc/safety/modes/hyundai_hg.h) plus the HG blocks in [`safety.h`](../opendbc_repo/opendbc/safety/safety.h). The board-side changes are in [`dev/panda/board`](dev/panda/board). The signed image is [`panda/board/obj/panda.bin.signed`](../panda/board/obj/panda.bin.signed) (version `HG-BETA384-v0.3.19-unknown-DEBUG`, sha256 `50cbb778…2aee4d67`). pandad flashes it automatically at start whenever the Panda holds a different image.

**Identity.** `SAFETY_HYUNDAI_HG = 35` is a local number, not an upstream allocation. The mode only transmits and forwards with safety parameter `12672` (384 | 0x1000 | 0x2000). Any other parameter gives no TX and no forwarding.

**Receive checks.** Ten messages must be fresh, with valid checksums, counters and quality bits:

| Message | Max age |
|---|---|
| `0x250` | 100 ms |
| `0x2B0` | 100 ms |
| `0x4B0` | 100 ms |
| `0x329` | 150 ms |
| `0x430` | 150 ms |
| `0x59B` | 300 ms |
| `0x690` | 300 ms |
| `0x050` | 600 ms |
| `0x316` | 100 ms |
| `0x4F0` | 100 ms |

`0x250` with any of the `MdpsDef`, `ToiUnavail`, `ToiFault` or `FailStat` flag bits set (mask `0xD8` of byte 1), or with a driver torque of ±1000 or more, counts as invalid. Arming requires all of these, plus:

- gear D;
- door closed and belt latched;
- every wheel at 160 km/h or less;
- both brake signals agreeing (a disagreement is tolerated for 200 ms; it was 50 ms until v0.3.16, and route `00000028` had two brake releases just over 50 ms, each a disengagement);
- no relay malfunction.

Losing any of them disarms.

**Transmit allowlist.** Only `0x248` on CAN2 and `0x3A0` on CAN0. Every `0x248` frame is checked:

- checksum correct, reserved bits 0, bit 13 = 0;
- counter exactly previous + 1. A zero, inactive frame may resynchronise the counter after a rejection;
- timing: on average at least 8 ms between frames, with up to 5 ms of earned credit and never under 3 ms. A gap over 100 ms disarms;
- torque limits:

  | Limit | Value |
  |---|---|
  | Maximum | 384 |
  | Rate up | 5 per frame |
  | Rate down | 6 per frame |
  | Total change per 250 ms | 150 |
  | Driver allowance | 50, factor 2 (driver-limited, as in upstream opendbc) |

- **driver pause:** after the driver crosses 150, at most 50 ms of in-flight torque is accepted. The first zero frame closes that window. After that, no torque is accepted until the driver has been under 100 for 200 ms;
- **request bit off means cancel.** It disarms, except in two cases:
  - **request cut:** up to 2 frames, after at least 75 request frames, at most once per 700 ms. Torque in a cut frame still passes every limit;
  - **standby:** zero torque, during the driver pause or up to 500 ms after it, with the Panda's own angle reading at 80° or more **or the car below 48 km/h** (v0.3.16). Any length is allowed;
  - **angle pause** (v0.3.19): zero torque with the angle at 80° or more, with or without the driver pause, for any length; once paused, down to 60°. Trade-off: past 60° a cancel by the comma alone looks like a pause, so the Panda disarms on the first request-off frame under 60° (or on LKAS);
- **armed with no request yet:** the 500 ms to the first request only run with the angle under 80° (v0.3.19);
- any rejection disarms. The first rejection is recorded and printed by the main loop as a `HG_TX_REJECT_V2` line in the pandad log, with the reason bits, timing, data, counter, state and which inputs were bad.

`0x3A0` frames must:

- be state 1, 2 or 6 with zero padding;
- come no earlier than 2 s after the mode starts;
- stop once another sender of `0x3A0` has been seen on CAN0.

State 2 ("steering") is allowed only while a request is actually live.

**Gateway (`safety_fwd_bus_mask`, `safety_fwd_prepare`):**

- CAN0 → CAN2: everything, except:
  - IDs that belong to the isolated side (`0x250`, `0x165`, `0x5E4`) or to the camera (`0x508`, `0x53E`);
  - `0x3A0`;
  - stock steering commands (`0x248`, `0x340`, `0x390`).
- `0x164` (ESC/VSM) goes CAN0 → CAN2 only, unchanged, in both content and timing.
- CAN2 → CAN0: MDPS feedback and diagnostics. Car-side IDs (`0x4B0`, `0x316`, `0x4F0`) and camera IDs are never sent back, so loops are impossible.
- Speed floor: on the private copy going to CAN2 only, `0x316` byte 6 and the `0x4F0` speed field are raised to 51 km/h (raw 102, or 64 in mph mode). Counters and every other bit are preserved. Raw receive data and host TX are never changed.
- The floor is decided by `hg_speed_floor_active` (v0.3.17), in this order:
  1. the last accepted `0x248` had the request bit on: **51**, armed or not;
  2. otherwise, not armed: **real speed**;
  3. otherwise (armed): real speed only when the last accepted frame was a standby frame, the driver pause holds and the wheels are below 40 km/h; **51** in every other case.

  So the MDPS never sees a speed below 51 while the last request it got was on.
- A closed or stuck relay (MDPS feedback `0x250` appearing on CAN0, or `0x4B0` / `0x316` on CAN2) is a relay malfunction, which stops everything.
- In this mode a brake press does not clear `controls_allowed`. All other modes are unchanged.

**Board changes** (in `dev/panda/board`, compared with sunnypilot's panda at `7eab6fd`):
- `drivers/bxcan.h`, `drivers/fdcan.h`: forwarding uses a bus mask, so one received frame can go to several buses, and passes through `safety_fwd_prepare`;
- `hg_comms_pacing.h`, `can_comms.h`: paces how fast host TX is admitted (at least 8 ms apart);
- `main.c`: prints the rejection trace and pacing statistics from the main loop, never from an interrupt;
- `main_comms.h`: on the F4, reports `spi_error_count_pkt` as 0 in the health packet.

---

## 6. The comma side

**Car port: `opendbc_repo/opendbc/car/hyundai_hg/`**

| File | Role |
|---|---|
| `fingerprint.py` | Passive detection from the CAN0 signature (`0x316`, `0x4B0`, `0x329`, `0x430`, `0x59B`, `0x4F0`, `0x050`, `0x690`, plus a valid `0x2B0`). Beta by default; read-only when a selection record turns it off. No VIN or firmware queries; `car_helpers.py` hands over to it for this build. |
| `selection.py` | Reads `/data/azera-hg-beta-state/selection.json`: `{"build_id": ..., "enabled": true, "gain_profile": "B"}`. A record from another build is ignored (read-only). |
| `values.py` | The two car identities, buses (car 0, MDPS 2), signatures, and `HGRxRouter`, which presents isolated-MDPS frames to the parser as if on bus 0 and picks one angle-sensor source. |
| `carstate.py` | Decodes the DBC into `CarState`. Turns arming edges into enable/cancel button events. Holds an unknown gear for 0.5 s. Uses the driver pause as `steeringPressed`. |
| `hg_controller.py` | **The core:** receive validation, arming, ready checks, and the request state machine (cap, driver limiter, ramps, 90° cut, standby, driver pause, counters). Pure Python that returns frames; it cannot send anything itself. |
| `carcontroller.py` | Converts controlsd's ±1 into counts (×250), calls the state machine, adds the `0x3A0` HUD, and fills a debug dictionary. |
| `interface.py` | CarParams: safety mode 35 with param 12672, PID gains from the selected profile, `minSteerSpeed`, `steerAtStandstill`, vehicle data. |
| `beta_config.py` | **Every tunable value in one place** (section 7). |
| `parser.py` | A CAN parser variant for the receive-only DBC. |
| `manual_input.py` | Unused leftover from an early joystick test phase; kept so the file set matches the package. |

**Changes to sunnypilot itself** (all keyed on the HG car, so other cars are unaffected):

| File | Change | Why |
|---|---|---|
| `selfdrive/car/card.py` | Waits until ≥9 ms after the previous `sendcan` before building the next command. Logs an `hg_controller` cloudlog event every 10 frames. | Variable processing time once put two frames closer than the Panda's 8 ms gate. |
| `selfdrive/controls/controlsd.py` | Uses `LatControlHG` (PID with a full reset when inactive). Lateral is inactive while the driver pause holds. Standstill test uses `<` instead of `<=`. | Clean restart after every override. |
| `selfdrive/controls/lib/latcontrol_hg.py` | New: PID subclass with the reset. | |
| `selfdrive/selfdrived/selfdrived.py` | Brake does not disengage. No cruise-mismatch event. | Steering-only; cruise is independent. |
| `selfdrive/car/car_specific.py` | Removes the wrong-car-mode, wrong-cruise-mode and gas-override events. Adds below-speed and speed-too-high events against the configured limits. | Cruise is not required; there is no longitudinal actuator. |
| `sunnypilot/mads/*.py` | MADS off for this car. | The beta uses ordinary engagement and heartbeat. |
| `sunnypilot/selfdrive/car/interfaces.py` | No NNLC for this car. | An unrelated preference must not replace the HG PID tune. |
| `system/manager/process_config.py` | Joystick mode never runs for this car. | No second torque source. |
| `opendbc_repo/opendbc/car/car.capnp`, `values.py`, `safety*.h` | Register the platform and safety mode 35. | |
| `opendbc_repo/opendbc/car/car_helpers.py` | Hands fingerprinting to the passive HG detector. | No diagnostic queries on this car. |
| `opendbc_repo/opendbc/car/torque_data/params.toml` | Placeholder entries for the two HG platforms. | Every platform needs one; the port uses PID, not these values. |

**Logs.** Every 10th frame, card writes `hg_controller` to the log, with the controller's debug state:

- the armed, active, request bit and pause flags;
- the requested and applied counts;
- the reason it is or is not steering;
- standby and cut counts;
- Panda rejections;
- publish timing.

The decoded receive diagnostics go with it. `hg_port/tools/collect_last_log.py` packages the latest drive for analysis.

---

## 7. Tuning

All values live in [`beta_config.py`](../opendbc_repo/opendbc/car/hyundai_hg/beta_config.py).

| Setting | Value | Meaning |
|---|---|---|
| `HOST_TORQUE_CAP` | 250 | Largest request ever sent (the MDPS faults at 256). |
| `STEER_MAX` | 384 | Panda limit (safety parameter). Kept above the cap for testing. |
| `PID_TORQUE_SCALE` | 250 | PID output ±1 = ±250 counts. |
| `STEER_DELTA_UP` / `DOWN` | 5 / 5 | Counts per frame (10 ms). `STEER_DELTA_DOWN_FIRMWARE` = 6. |
| `RT_DELTA` (hg_controller) | 150 | Maximum change per 250 ms. |
| `MAX_ANGLE_DEG` / `FRAMES` / `CUT_FRAMES` | 85 / 75 / 2 | Request cut while the comma itself holds the wheel past 85°. |
| `STANDBY_ANGLE_DEG` | 85 | Standby while you steer past it. |
| `ANGLE_PAUSE_DEG` / `ANGLE_RESUME_DEG` | 85 / 83 | Angle pause past 85°, with or without you; steering again under 83° (v0.3.19). |
| `STANDBY_LOW_SPEED_KPH` | 40 | Standby at any angle while you steer below it (Panda allows up to 48). |
| `MDPS_*_SPEED_FLOOR_KPH` | 51 | Speed the MDPS is shown at minimum. |
| `FLOOR_PAUSE_MAX_KPH` | 40 | Below this, during a low-speed standby, the MDPS gets the real speed. |
| `STANDBY_FLOOR_SETTLE_S` | 0.3 | After 51 returns, the request stays off this long. |
| `MIN_ACTIVE_SPEED_KPH` / `MIN_ENGAGE_SPEED_KPH` | −3.6 | Steering and engagement allowed from standstill. |
| `MAX_DEVELOPMENT_SPEED_KPH` | 160 | Upper limit; the same in the Panda. |
| `GEAR_UNKNOWN_HOLD_S` | 0.5 | Brief unknown gear tolerated. |
| Vehicle | 1700 kg, wheelbase 2.845 m, steer ratio 14.5 | Starting values, not measured. |
| `STEER_ACTUATOR_DELAY_S` | 0.1 | |

**Gain profiles.** The gains are written in 384-count units and loaded ×1.536 because the PID output is scaled to 250 counts. kp is interpolated between 55 and 90 km/h.

| Profile | kp (55 / 90 km/h) | ki | kf | Counts per degree of error at 55 km/h | Reaches the 250 cap at |
|---|---|---|---|---|---|
| v0311 | 0.05 / 0.04 | 0.005 / 0.004 | 0.00002 | 19 | 13° |
| A | 0.10 / 0.08 | 0.010 / 0.008 | 0.00004 | 38 | 6.5° |
| **B (default)** | 0.20 / 0.16 | 0.020 / 0.016 | 0.00008 | 77 | 3.3° |
| C | 0.30 / 0.24 | 0.030 / 0.024 | 0.00012 | 115 | 2.2° |

Profile B is the default since v0.3.15. On the car it fixed weak centring at 80 km/h. Change it with `hg_enable.py --profile NAME` and reboot.

---

## 8. Known limits and open questions

**Needs confirming on the road:**
- **Following your hand in SPAS (v0.4.2, faster in v0.4.3):** confirm that the wheel keeps up with a fast hand (no 0.5 s hold, no drag), that it does not run away from you, that letting go mid-turn leaves the wheel where it stopped (about 0.1 s of run-on), and that SPAS steers again promptly after you let go. If it feels wrong, `hg_enable.py --spas-override exit` restores v0.4.1's behaviour.
- **The LKAS button on release and the 5 s mode hold (v0.4.1):** confirm that a tap engages and disengages promptly, and that a 5 s hold shows the message and leaves steering as it was.
- **The dual port (v0.4.0) as a whole.** It is tested on the bench only (855 tests; 17 deliberately broken versions were each caught), against an idealised MDPS. Confirm: 0x250 appears within the 1 s wake on a cold start; the MDPS accepts the SPAS handshake 0.3 s after LKAS ends; at the switch to LKAS (46 km/h) 0x250 shows no ToiUnavail or fault; request 2 as the SPAS override exit frees the wheel promptly; neither switch is felt as more than a short loss of assist near straight.
- **Angle pause** (v0.3.19) has only been replayed against logs, including the Dec 19 fault. Confirm that the MDPS stays fault-free past 90°, with and without your hands on the wheel, and that steering resumes promptly under 83°.
- **Engaging below 51 km/h** (v0.3.17, the MDPS sees the real speed until the press): tested only on the bench. Confirm that steering starts about 0.3 s after the press without an MDPS fault, also from a stop, and that disengaging at low speed gives light steering at once.
- **Brake release** (v0.3.17): confirm that braking to a stop and releasing no longer disengages.
- **130 to 160 km/h**: not yet driven. Up to 130 km/h, a 30-minute drive (Dec 20, 2026) stayed engaged with no MDPS fault.

**Known limits of the design:**
- **Dual port:** about 0.4–0.6 s without assist at each switch (near straight only). The SPAS angle envelope narrows with speed (about 57° at 46 km/h, 35° at 60 km/h): if a curve keeps the wheel past 15° while you speed up, SPAS keeps steering inside that envelope until the wheel straightens and LKAS takes over.
- While engaged, the speed floor makes the steering heavier than stock at low speed (the MDPS is shown 51 km/h), except while you take over below 40 km/h (v0.3.16). Not engaged, it is stock (v0.3.17).
- F4 Panda only, and tied to sunnypilot `1f7233c`. Rebasing onto newer sunnypilot means porting the 29 files and rebuilding the firmware.
- Safety mode 35 and the speed floor are local to this port. They do not meet upstream openpilot safety policy and would need a different design to be upstreamed.

**Help wanted:**
- Logs from other HG cars with the facelift MDPS.
- A test of the original pre-facelift HG MDPS: does it accept `0x248`, and with which limits?
- A test of the 256-count rule at highway speed.
- Measuring the vehicle parameters instead of the current starting values.
- A rebase onto current sunnypilot.

## 9. Dual SPAS + LKAS (v0.4.0)

One LKAS press, two ways of steering, never both at once:

| Speed | Protocol | Rules | The MDPS is shown |
|---|---|---|---|
| standstill to 45 km/h | SPAS `0x390` (angle) + `0x4F4` | SPAS 0.4.6.1 | 1 km/h while SPAS steers |
| 46 to 160 km/h | LKAS `0x248` (torque) | v0.3.19 | 51 km/h while engaged |

Between 40 and 46 km/h the protocol in use stays in use: LKAS hands back to SPAS under 40 km/h (fastest wheel), SPAS hands over to LKAS from 46 km/h (slowest wheel).

**When it switches.** Engaged, only with the wheel under 15°, with no driver override and no 85° angle pause. Otherwise the protocol in use keeps steering and the switch waits.

**SPAS → LKAS** (speeding up). Request 7 until the MDPS leaves state 5 (one or two frames), then neutral `0x248` for 0.5 s while the MDPS sees 51 km/h, then the LKAS request, ramping from zero at 5 counts per frame. If `0x250` reports LKAS unavailable (ToiUnavail) the request waits; if it has not cleared within 0.9 s the session ends.

**LKAS → SPAS** (slowing down). Torque to zero at 5 counts per frame (at most 0.5 s), one zero frame with the request bit and one without, then request 2 for 0.3 s, then the 3 → 4 → 5 handshake.

**Wake.** The MDPS publishes `0x250` only after it has seen `0x248`, and `0x392` only after `0x390`; each then stays for a few ignition cycles (your bench test). The Panda needs both, because opendbc drops steering when either is missing for 1 s. So every drive starts with 1 s of neutral `0x248` before the first `0x390`, and arming needs both seen within 0.9 s, on the comma and on the Panda.

**Driver override (v0.4.2: following your hand; v0.4.3: at hand speed).** When you steer during SPAS, the comma no longer leaves state 5. Leaving it held the wheel for about 0.5 s and needed a new 3 → 4 → 5 handshake afterwards. Instead, it keeps request 5 and commands the wheel's own measured angle plus a lead in the direction you push, so the MDPS helps your hand instead of holding against it:
- the lead has two parts, toward your torque: (|x0+x1+x3+x4| of the 0x392 driver counts − 240) / 10 tenths of a degree, at most 6°; plus 1.2 × how far the wheel turned that way in the last 100 ms. At most 60° in all, and nothing under the threshold of 240;
- why the second part: the MDPS answers about 90 ms late, and a hand turns the wheel at up to about 300°/s (Dec 16 log). v0.4.2's fixed 4° lead let the MDPS help only up to about 30°/s; faster than that, you were dragging it;
- positive 0x392 counts turn left, like the angle (99–100 % of samples in the Dec 16 SPAS log with the MDPS not steering);
- when your torque drops under the threshold (hand off or resting), the comma holds one fixed angle: its last command, at most 15° past the wheel. It does not chase the wheel, which would replay the MDPS's late motion. Expect about 0.1 s of run-on after letting go of a fast turn;
- when you let go (0.4 s with the wheel still), steering resumes from where the wheel is, with the usual 0.5 s ramp and no handshake.

The Panda accepts these frames only during its own driver pause, with the MDPS in 5. The command must be within 0.5° of an angle the wheel had in the last 100 ms; or, toward a confirmed torque (|sum| ≥ 160), up to 10° plus 2.5 × the wheel's travel in the last 100 ms ahead of it (90° at most); or, without that torque, at the same angle as the last command or closer to the wheel, on the same side. A lead needs the wheel already turning, so it can help your hand but cannot start a turn by itself. The MDPS keeps seeing 1 km/h meanwhile. If the MDPS leaves 5 by itself, or the wheel passes 560°, the request-2 exit of v0.4.1 is used. To return to that exit for good: `hg_enable.py --spas-override exit`, then reboot. In LKAS nothing changed from v0.3.19.

**Panda** (one image, `HG-DUAL-SPAS-LKAS-v0.4.0`, safety parameter `0x5180`; the LKAS-only and SPAS-only images refuse it):
- The host's frames set the protocol. The first `0x390` (state 2 or 7, LKAS idle) switches to SPAS. The first neutral `0x248` (SPAS idle, MDPS out of 3..5) switches back to LKAS. `0x4F4` is accepted only in SPAS mode.
- Each protocol keeps its own checks. `0x392` is checked as in SPAS 0.4.6.1 in SPAS mode, and `0x250` as in v0.3.19 in LKAS mode.
- **Handover band.** A cancel keeps the latch for a switch only inside the band, and only for 400 ms until the other protocol's first frame. The band is: wheel under 20°; under 45 km/h for LKAS → SPAS, from 40 km/h for SPAS → LKAS; no driver-pause window open. In the band a request-off `0x248` is a cancel, never one of the two tolerated cut frames (the comma cuts only past 85°). Outside the band a cancel disarms exactly as in the single-protocol images.
- After a switch to LKAS the first request may come up to 1 s later, and never while ToiUnavail is set.
- **Speed copy:** 1 km/h while SPAS steers, 51 km/h while LKAS is engaged, the real speed otherwise.

**The LKAS button (v0.4.1).** It acts when you let go, on both the comma and the Panda. Both count the button's 5 Hz frames, so they decide alike:
- **Tap** (let go within about 1 s): engages.
- **Engaged, let go before 5 s:** disengages. Disengaging now happens on release, about 0.2 s later than before for a normal tap.
- **Hold 5 s:** changes the mode instead and leaves engagement as it is. On the comma screen: *HG steering: Auto* → *LKAS only* → *SPAS only* → *Auto*, with a chime. Every drive starts in Auto.

| Mode | Steers with |
|---|---|
| Auto | SPAS under 46 km/h, LKAS from 46 (LKAS back to SPAS under 40) |
| LKAS only | LKAS at every speed (51 km/h shown to the MDPS, as v0.3.19) |
| SPAS only | SPAS at every speed (its envelope narrows with speed) |

A mode chosen while engaged takes over at the next straight, inside the Panda's band: LKAS only from 42 km/h, SPAS only under 42 km/h. Otherwise it starts at the next engagement. Not engaged, it applies at once.

**Feedback wake (v0.4.1).** Not engaged, if `0x250` or `0x392` is missing, the comma sends that protocol's idle frames for 1 s, once per drive. A drive that starts above 46 km/h therefore still wakes `0x392` and can engage.

**Comma side.** `dual_controller.py` owns the latch and the switching; `hg_controller.py` (LKAS) and `spas_controller.py` (SPAS) keep their own rules. controlsd runs the same PID as the LKAS port. In SPAS mode the PID's angle setpoint is the SPAS target, and the applied torque is reported as zero, so controlsd holds the PID integrator. Settings: `dual_config.py`, `spas_config.py`; LKAS settings stay in `beta_config.py`.

Licence: MIT, like sunnypilot, openpilot, opendbc and panda (see [`LICENSE`](../LICENSE) and [`dev/LICENSE_UPSTREAM.md`](dev/LICENSE_UPSTREAM.md)).
