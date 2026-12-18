# HG v0.3.9 — restore ESC/VSM forwarding and add cluster status

This package updates the exact supplied v0.3.8 installation on the original
comma three / DOS / STM32F4. Wiring remains car CAN0, camera CAN1, MDPS CAN2.
The deliverable is the standalone `HG_VSM_HUD_v039.py`; it contains the
controller, reviewed source, signed F4 application and deployment tools.

## The fault found

The previous gateway's global forwarding filter blocked `0x164` along with
stock steering-command IDs. This also blocked the original ESC/VSM message
from reaching the isolated MDPS. v0.3.9 forwards the original physical CAN0
`0x164` to CAN1 and CAN2, preserving every byte and the source's timing.
`0x220` was already forwarded to both ports and remains unmodified. Both
streams are included in the new parked report.

The user's HG recording contains `0x164/DLC8` at approximately 100 Hz.
This differs from the generic modern Hyundai DBC's four-byte VSM11 definition;
the package does not apply that definition or invent a checksum or VSM state.
No host-generated ESC/VSM messages are allowed. Non-car copies of `0x164`
are not forwarded back onto the car.

Hyundai bulletin 20-ST-001H covers Azera HG and associates C1692/C1693 with
VSM signal errors. Together with the actual filter defect, this gives a
specific explanation to investigate for the user's current C1692:
https://static.nhtsa.gov/odi/tsbs/2020/MC-10170896-0001.pdf

The software fix has not been physically validated on the car. It does not
erase or suppress DTCs. Clearing C1692 and observing whether it returns in
DiagZone is still required after installation.

## Cluster status

The user confirmed these exact eight-byte payloads on the cluster:

| CAN0 ID | DLC | Payload | Meaning |
|---|---:|---|---|
| 0x3A0 | 8 | 01 00 00 00 00 00 00 00 | White, idle |
| 0x3A0 | 8 | 06 00 00 00 00 00 00 00 | Flashing orange, steering paused |
| 0x3A0 | 8 | 02 00 00 00 00 00 00 00 | Green, lateral request active |

These are values of byte 0, not three individual bits. The remaining seven
bytes are zero. The host sends at up to 20 Hz after a 2.5-second startup
observation window. Green follows healthy active lateral requests; it is not
a measurement of motor torque or a guarantee of ECU acceptance. Driver pause
changes the indicator to orange; disabled/inactive controls display white.

Disconnect the ESP32's `0x3A0` sender before installation. The recorded DLC6
message was identified by the user as that external sender. The installer
rejects an observed physical CAN0 producer. During operation, seeing another
physical CAN0 `0x3A0` producer suppresses the comma display output for the rest
of the session; disconnect it and restart the session to restore the display.
The firmware restricts the host to the three specified payloads on CAN0 and
does not forward incoming `0x3A0` between buses.

## Existing controls preserved

- Torque remains +/-384 counts, rise 4 / fall 6 per frame, with the existing
  timing, freshness, arming, driver override and isolation checks.
- Driver resistance at 150 counts pauses steering; release below 100 counts
  for 300 ms permits the existing resume behavior. Brake behavior is unchanged.
- The existing private EMS11 `0x316` speed floor of 60 km/h on MDPS2 remains.
  Real CAN0 and camera1 speed copies, wheel speeds and host speed are unchanged.
- The user has confirmed MDPS speed 60 km/h in DiagZone at rest. Actual steering
  acceptance at zero speed and steering characteristics are not established
  by that observation. The floor can also affect manual assist with LKAS off.
- Native/host real-speed ceiling remains 90 km/h; this update adds no torque
  or speed-limit changes. Safety parameter remains 4480 (=384 | 0x1000).
- The bootstub is unchanged. Only the F4 application is replaced.

## Transfer and install

After downloading the file, use Windows PowerShell:

```powershell
scp "$env:USERPROFILE\Downloads\HG_VSM_HUD_v039.py" comma@COMMA_IP:/data/
```

Keep the installed v0.3.8 session running, engine on, gear P, brake held and
LKAS inactive. OffroadMode and JoystickDebugMode must remain off. Disconnect
the ESP32 display sender; keep the existing CAN0/1/2 wiring unchanged.

```bash
cd /data/openpilot &&
python3 /data/HG_VSM_HUD_v039.py --apply &&
sudo reboot
```

The standalone extracts into `/data/azera-hg-lateral-beta-v039`. It verifies
the exact previous installation, original backups, dependencies and loaded
old firmware. It checks fresh parked data and old-firmware forwarding before
changing files, records a rollback snapshot, and selects v0.3.9 for the next
boot. No separate `--enable` step is needed. The installer sends no CAN and
does not switch the live safety mode. A failed command prevents the chained
reboot and reports the blocking condition; do not bypass it.

## Check after reboot

Still in P with brake held and LKAS inactive:

```bash
python3 /data/HG_VSM_HUD_v039.py --check-buses
```

The JSON report is saved under `/data/azera-hg-beta-state/logs/` and includes:

- `vsm164_copies` and `esc220_copies`: original CAN0 data and matching
  camera1/MDPS2 TX-success echoes.
- `ems316_copies`: real car/camera speed and the existing private MDPS floor.
- `cluster3a0_sources` and `host_tx_audit`: idle display on CAN0 and inactive
  zero-torque commands on CAN2, each matched to a TX-success echo.
- Original fault/counter/freshness checks and a complete forwarding audit.

TX-success echoes establish controller transmission, not ECU application-level
acceptance. The passive observation deadline remains 100 ms and is not a
control or safety timing change. As in v0.3.8 revision 3, aggregate TX-loss
counter increases are recorded and require successful audits; actual new CAN
error counters, rejected messages and missing data still block the check.

In DiagZone, clear C1692 once and observe whether it returns as Current/Active
while parked. Do not treat the steering fault as resolved or proceed to driving
checks while it remains current. The reader does not itself query or clear DTCs.

## Rollback and recovery

Parked, brake held and controls inactive:

```bash
python3 /data/HG_VSM_HUD_v039.py --rollback && sudo reboot
```

This restores exact v0.3.8, including its former VSM forwarding restriction.
For an interrupted transaction use `--recover` under the same conditions.
`--status` reads the installation record; `--verify-package` checks the embedded
payload and F4 signature without changing the installation. See
`VALIDATION_V039.md` for the software checks and their limits.
