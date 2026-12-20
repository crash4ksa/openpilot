# Installing the Azera HG port

> [!WARNING]
> Experimental, steering only, tested on one car. Read [README.md](README.md) first, especially sections 1 and 8.

## What you need

- A Hyundai Azera HG with the **facelift HG MDPS (2016–2017)**, the only MDPS this port has been tested with. It must be wired to its **own CAN segment on Panda CAN2**, with the car network on CAN0 ([README §1](README.md#1-the-car-and-the-hardware)). The original pre-facelift MDPS is untested.

  Without that wiring nothing is sent. The Panda sees MDPS frames on the car bus, reports a relay malfunction, and never transmits.
- A **120 Ω resistor** between CAN-H and CAN-L on the MDPS segment. The MDPS has no terminator inside; without one the segment loses frames and steering drops out ([README §1](README.md#1-the-car-and-the-hardware)).
- An **original comma three** (internal DOS Panda, STM32F413). The comma 3X and other H7 Pandas are not supported: the port's firmware is F4 only.
- SSH access to the comma ([comma's SSH guide](https://github.com/commaai/openpilot/wiki/SSH)).
- About 1 GB free in `/data`.

## Install from this branch (git)

On the comma, over SSH, parked:

```bash
cd /data
mv openpilot openpilot-backup-$(date +%Y%m%d)   # keeps your current install
git clone --depth 1 -b azera-hg-lateral-beta https://github.com/crash4ksa/sunnypilot.git openpilot
sudo reboot
```

This branch is a prebuilt release (the `prebuilt` file is present), so nothing is compiled on the device.

- **AGNOS.** sunnypilot v0.10.1 expects AGNOS 12.8. If the device runs another AGNOS version, the first boot updates it, as any sunnypilot install does.
- **Firmware.** On the first start pandad flashes the HG Panda firmware. That start is slower; this is expected.

The car first comes up in **read-only (dashcam) mode**. That is intended.

## Enable steering

With the engine running, gear in P, the brake held, LKAS off, and the road view on screen:

```bash
python3 /data/openpilot/hg_port/tools/hg_enable.py --enable
sudo reboot
```

`--enable` first checks the following, and sends no CAN:
- the Panda runs the HG firmware;
- the car was identified as the HG in read-only mode;
- P and the brake read correctly;
- CAN is healthy.

If a check fails it tells you which one; fix it and run it again.

## Check the settings

```bash
python3 /data/openpilot/hg_port/tools/hg_settings.py
```

This is read-only. It compares every setting, the 29 installed files and the Panda firmware with the expected v0.3.17 values. With the ignition on, it also shows what openpilot actually loaded. The last line should read `RESULT: everything matches the expected v0.3.17 settings.`

## Driving

1. Shift to D, check that the door is closed and the seatbelt latched, then press the car's **LKAS button**. The cluster shows the HG status (`0x3A0`), and sunnypilot engages. Cruise control is not needed.
2. Turning the wheel yourself pauses steering. It resumes about 0.3 s after you let go, or about 0.5 s below 40 km/h. Below 40 km/h the steering is also light while you steer.
3. Braking does **not** disengage; this port only steers.
4. Press LKAS again to disengage.
5. Steering works from standstill to 160 km/h. It has been driven up to 130 km/h; 130 to 160 km/h has not been driven yet.

## Gain profiles

```bash
python3 /data/openpilot/hg_port/tools/hg_enable.py --profile B   # v0311, A, B (default) or C
sudo reboot
```

[README §7](README.md#7-tuning) explains the profiles. `--status` shows the current selection.

## Disable or go back

Select read-only mode for the next start. Cancel steering with the LKAS button first: `--disable` does not stop torque that is being applied right now.

```bash
python3 /data/openpilot/hg_port/tools/hg_enable.py --disable
sudo reboot
```

Return to your previous install:

```bash
cd /data && rm -rf openpilot && mv openpilot-backup-YYYYMMDD openpilot && sudo reboot
```

pandad flashes the previous firmware on that start.

## Send a log after a drive

```bash
python3 /data/openpilot/hg_port/tools/collect_last_log.py --host COMMA_IP
```

It finds the latest real drive and packs its logs into ZIP files in a new `/data/HG_FULL_LOG_<time>` folder. It then prints the `scp` command to download that folder; replace `COMMA_IP` with your comma's address. It only reads files: it sends no CAN and changes no settings.

## Recovery package (owner's install)

The owner also installs this port from a self-contained recovery package. It contains the same 29 files, the sunnypilot base bundle and `restore.py` with `--install`, `--enable`, `--profile` and `--rollback`. It is not stored in this repository because of the 243 MB base bundle. Its Arabic guide is in [docs/package-guide-ar.md](docs/package-guide-ar.md). The package's `restore.py` refuses a git install, because it pins its exact base commit; on a git install, use `hg_enable.py`.
