# Azera HG v0.3.8 — experimental EMS11 speed floor

This is an exact upgrade from the supplied v0.3.7 car0 / camera1 / MDPS2
package on the original comma three (DOS, STM32F4). It contains the full
lateral controller and a compiled F4 application. It is not a proven MDPS
calibration or a claim of road readiness.

## Installer revision 3

The F4 driver increments `totalTxLostCnt` for either the ALST (arbitration
lost) or TERR (transmission error) flag. The aggregate alone does not tell
which occurred or whether a later retry succeeded. The reported increases
on CAN0 (+1) and CAN1 (+2) stopped revision 1 before any upgrade took place.
Zero EMS speed on all three copies is therefore expected in that report.

Revision 2 recorded positive CAN0/CAN1 aggregate increases and required a
passive audit of forwarded data against controller TX-success echoes on all
six forwarding paths. Each echo is consumed once, matches the destination,
CAN ID and payload, and must be observed within 100 ms. An absent or late
echo blocks installation; this can also mean observation loss, so it is not
automatically diagnosed as a physical bus failure. Repeated identical frames
are matched by payload, count and time, not a unique on-wire packet ID.

The user's next capture matched all 682 observed forwarding copies, with a
maximum observed echo delay of 10.348 ms, before CAN2's aggregate increased
253 -> 255. Revision 2 stopped there because it did not audit host commands.
That partial capture does not prove that every host command was transmitted.

Revision 3 adds a separate passive `sendcan`/`can` audit for host `0x248` on
CAN2. Every command must have a valid checksum, zero torque, cleared active
and flag13 bits, and a matching TX-success echo within 100 ms. Independent
subscription drain order is handled using event timestamps. Missing or stale
host publication, missing/late/wrong echoes, nonzero/active commands, other
host traffic and rejected echoes block the check. Echoes are consumed once;
they cannot acknowledge multiple commands. Positive CAN2 aggregate increases
are observational only with this additional audit, and PASS requires both
audits to finish along with all existing health/parked conditions.

New CAN errors, receive losses, counter resets, rejected TX/RX and stale
inputs remain blocking on every bus. A TX echo does not establish MDPS
application-level acceptance, nor identify which native flag caused an
aggregate counter increment. This revision changes the installer reader only;
the v0.3.8 firmware, payload and control limits are identical to revision 1.
The standalone banner must show `revision 3`; its extraction directory is
`/data/azera-hg-lateral-beta-v038-r3` so earlier revision files can remain intact.

## What changed

- Host engagement and sustained minimum speeds are 0 km/h. `steerAtStandstill`
  is enabled, and HG lateral-only control does not wait for brake release at
  standstill. Gear D, physical LKAS press, healthy feedback, driver monitoring,
  calibration, door/belt, heartbeat and other engagement checks still apply.
- Native forwarding changes **only byte index 6 (D7)** in a valid, physical
  CAN0 `0x316` / DLC8 copy destined for **MDPS CAN2**: `max(original, 60)` km/h.
  This is an EMS11 speed-source hypothesis for the HG, not a verified ECU
  threshold bypass. No wheel speed in `0x4B0` is modified. No host speed packet
  is injected, and source frequency is preserved.
- Original CAN0 input, camera CAN1 copy, RPM, ignition and remaining EMS bytes
  are unchanged. Other engine messages continue through the native gateway.
  Real wheel speeds govern the host controller and native 90 km/h upper limit.
- The EMS source must be fresh, standard CAN, DLC8, ignition on, RPM nonzero,
  and without the generic RPM-invalid flag or speed 255. Missing/invalid EMS
  prevents arming and cancels active requests. No missing EMS data is fabricated.
- The explicit profile uses safetyParam **4480 = 384 | 0x1000**. This is a flag
  plus the original 384 setting; it is **not 4480 counts of torque**. Torque
  remains ±384, rising 4 / falling 6 counts per frame, with existing driver
  pause and native timing limits. Firmware also retains the former parameter
  384 policy for transition compatibility; that policy does not rewrite speed.
- Physical engine-speed frames received on MDPS2 are not forwarded onto the car
  and trigger the existing isolation guard after startup, like leaked wheels.
- A selected beta may identify from a stronger parked signature without
  `0x250`, allowing the gateway and inactive zero request to start. Both native
  safety and host still require valid MDPS2 `0x250` before arming. This addresses
  the observed circular camera/MDPS startup dependency without inventing MDPS
  feedback or forcing CarParams.

The EMS speed floor is present whenever the selected v0.3.8 gateway is running,
including with LKAS inactive. **It may change manual steering assist weight.**
Switching LKAS off does not remove the speed floor. `--rollback` and a parked
reboot restore the exact previous v0.3.7 application and controller.

## Evidence and its limits

The historical user route `00000027--b3474f9878`, segments 0/2/4, provided
18,310 EMS/wheel pairs within 100 ms. EMS11 byte 6 ranged 0–61; average wheel
speed ranged 0.23–61.95 km/h. Correlation was 0.99349; mean absolute difference
was 1.57 km/h. RPM decoding from bytes 2/3 ranged 607–2481 RPM. This supports
the field decoding; it does not prove that this MDPS uses that field for LKAS.

Hyundai bulletin 20-ST-001H includes Azera HG and links C1611 to EMS CAN timeout
and C1622 to vehicle speed / EMS checks:
https://static.nhtsa.gov/odi/tsbs/2020/MC-10170896-0001.pdf
The user's reported text "EMS signal lost" was not accompanied by a DTC number;
this package does not assert which code was present or suppress any DTC.

## Install

Keep the existing v0.3.7 beta session running, **engine on, gear P, brake held,
LKAS inactive, JoystickDebugMode and OffroadMode off**. Do not change the wiring.
Do not perform the first low-speed checks in traffic; both speed-source selection
and changed assist behavior need physical evaluation.

From Windows PowerShell, after downloading the standalone file:

```powershell
scp "$env:USERPROFILE\Downloads\HG_Zero_Speed_v038.py" comma@COMMA_IP:/data/
```

On the comma:

```bash
cd /data/openpilot &&
python3 /data/HG_Zero_Speed_v038.py --apply &&
sudo reboot
```

`--apply` checks the exact previous files and backup, the loaded old firmware,
and fresh parked inactive topology before installation. It backs up the prior
version and explicitly selects v0.3.8 for the next boot. There is no separate
`--enable` step. It never sends a CAN command or switches the live safety mode.
The bootstub is not replaced. Unknown local changes or active/recent bus errors
stop the transaction; a failed command will not run the chained reboot.

## First observation (still P + brake, no LKAS)

After the beta session starts:

```bash
python3 /data/HG_Zero_Speed_v038.py --check-buses
```

The reader writes `HG_BUS_DETAIL_*.json` under
`/data/azera-hg-beta-state/logs/`, including exact before/after counter changes,
native rejection details if available, and these `0x316` copies:

| Field | Expected at rest |
|---|---|
| car0_real speed_byte_kph | Original stationary value, normally 0 |
| camera1_tx_echo speed_byte_kph | Same real value |
| mdps2_tx_echo speed_byte_kph | 60 |
| RPM in all three | Same |

TX echoes show transmission on that port; they do not prove which speed the
MDPS uses. Check **Vehicle Speed inside the MDPS ECU** in DiagZone while the
car remains stationary. The comma's displayed speed must remain 0. If MDPS
still reports 0 or a speed plausibility/EMS fault appears, do not treat this
speed-source hypothesis as confirmed or increase torque to compensate.

The same `--check-buses` command can run **before** installing and identifies
the exact cause of the generic v0.3.7 topology-check error without changing
parameters, firmware or CAN.

## Return to v0.3.7

While parked, brake held and controls inactive:

```bash
python3 /data/HG_Zero_Speed_v038.py --rollback && sudo reboot
```

For an interrupted transaction use `--recover` under the same stationary
conditions. Rollback restores the exact previous files and selects the former
beta; the unchanged car0 / camera1 / MDPS2 wiring stays in place.

## Software validation

See `VALIDATION.md`. Hardware, ECU acceptance and steering response were not
tested from this development environment. No driving or CAN transmission was
performed during package development.
