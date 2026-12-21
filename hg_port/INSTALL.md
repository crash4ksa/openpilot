# Installing the Azera HG port (dual SPAS + LKAS, v0.4.3)

This branch, `azera-hg-spas-lkas-tici`, steers with SPAS from standstill to 45 km/h and with LKAS from 46 to 160 km/h ([README §9](README.md#9-dual-spas--lkas-v040)). The LKAS-only port stays on `azera-hg-lateral-beta-tici`. To change from one to the other, install again with the other link (or `git clone -b` the other branch). pandad flashes the matching Panda firmware on the next start.

> [!WARNING]
> Experimental, steering only, tested on one car. Read [README.md](README.md) first, especially sections 1 and 8.

## What you need

- A Hyundai Azera HG with the **facelift HG MDPS (2016–2017)**, the only MDPS this port has been tested with. It must be wired to its **own CAN segment on Panda CAN2**, with the car network on CAN0 ([README §1](README.md#1-the-car-and-the-hardware)). The original pre-facelift MDPS is untested.

  Without that wiring nothing is sent. The Panda sees MDPS frames on the car bus, reports a relay malfunction, and never transmits.
- A **120 Ω resistor** between CAN-H and CAN-L on the MDPS segment. The MDPS has no terminator inside; without one the segment loses frames and steering drops out ([README §1](README.md#1-the-car-and-the-hardware)).
- An **original comma three** (internal DOS Panda, STM32F413). The comma 3X and other H7 Pandas are not supported: the port's firmware is F4 only.
- SSH access to the comma ([comma's SSH guide](https://github.com/commaai/openpilot/wiki/SSH)).
- About 1 GB free in `/data`.

## Install with a link (no SSH)

This works on a fresh install, or after uninstalling the current software.

1. On the comma: **Settings → Software → Uninstall**, or a factory reset. After the reboot, choose **Custom Software** at setup.
2. Type the link exactly (it is case-sensitive):

   ```
   crash4ksa/azera-hg-spas-lkas-tici
   ```

   The setup screen expands it to `installer.comma.ai/crash4ksa/azera-hg-spas-lkas-tici`; typing the full link works too.
3. The device downloads the branch and reboots. On the first start:
   - **AGNOS.** sunnypilot v0.10.1 expects AGNOS 12.8. If the device runs another version, it updates first, as any sunnypilot install does.
   - **Firmware.** pandad flashes the HG Panda firmware. That start is slower; this is expected.
4. **Steering is on by default** (since v0.3.18). There is nothing to enable: go to [Driving](#driving).

The comma installer always clones `github.com/<user>/openpilot`, which is why this port's repository is named `openpilot`.

The branch name must end in `-tici`: on a comma three, sunnypilot 0.10.1 refuses to go onroad on any other branch name (red alert *Unsupported branch detected*). The first links, `azera-hg-spas-lkas` and `azera-hg-lateral-beta`, hit exactly that; use the `-tici` names.

## Install over SSH (git)

The same install by hand. On the comma, over SSH, parked:

```bash
cd /data
mv openpilot openpilot-backup-$(date +%Y%m%d)   # keeps your current install
git clone --depth 1 -b azera-hg-spas-lkas-tici https://github.com/crash4ksa/openpilot.git openpilot
sudo reboot
```

This branch is a prebuilt release (the `prebuilt` file is present), so nothing is compiled on the device. Steering is on by default here too.

## Turn steering off, or back on

Steering stays off only while a selection record says so (`/data/azera-hg-beta-state/selection.json`). Over SSH, parked:

```bash
python3 /data/openpilot/hg_port/tools/hg_enable.py --disable    # read-only (dashcam) from the next start
python3 /data/openpilot/hg_port/tools/hg_enable.py --enable     # steering again; only needed after --disable
python3 /data/openpilot/hg_port/tools/hg_enable.py --status     # what the next start will use
sudo reboot
```

`--enable` first checks the following, with the engine running, gear in P, the brake held and LKAS off. It sends no CAN:
- the Panda runs the HG firmware;
- the car was identified as the HG in read-only mode;
- P and the brake read correctly;
- CAN is healthy.

If a check fails it tells you which one; fix it and run it again.

## Updates

An install by link or by git follows the `azera-hg-spas-lkas-tici` branch, like any openpilot install. Whatever is pushed to that branch reaches installed devices as a software update. A gain profile chosen with `--profile` applies to its own version only; after an update the default (B) is used until you set it again.

## Check the settings

```bash
python3 /data/openpilot/hg_port/tools/hg_settings.py
```

This is read-only. It compares every setting, the 35 installed files and the Panda firmware with the expected v0.4.3 values, including the SPAS/LKAS switch speeds and the button rule. With the ignition on, it also shows what openpilot actually loaded. The last line should read `RESULT: everything matches the expected v0.4.3 settings.`

## Driving

1. Shift to D, check that the door is closed and the seatbelt latched, then **tap the LKAS button** (press and let go). It engages when you let go. The cluster shows the HG status (`0x3A0`), and sunnypilot engages. Cruise control is not needed. Right after starting the car, give it a second or two: each drive begins with 1 s on the LKAS interface so the MDPS reports both its LKAS and its SPAS status, and the button does nothing until both are there.
2. **Below 46 km/h SPAS steers** (it sets the wheel angle). Turning the wheel yourself makes it follow your hand (v0.4.2, at hand speed since v0.4.3): the wheel should turn lightly, even fast, without the old 0.5 s hold. Let go mid-turn and it should stop about where you left it. It steers again about 0.4 s after you let go, once the wheel is still. To go back to the v0.4.1 behaviour (SPAS lets go with request 2): `python3 /data/openpilot/hg_port/tools/hg_enable.py --spas-override exit`, then `sudo reboot` (`--spas-override follow` undoes it).
3. **From 46 km/h LKAS steers** (torque). Turning the wheel yourself pauses it; it resumes about 0.3 s after you let go, or about 0.5 s below 40 km/h.
4. The switch happens only with the wheel nearly straight (under 15°), and only when you are not steering yourself. Expect about half a second without assist at each switch. In a curve the current mode keeps steering until the road straightens.
5. Braking does **not** disengage; this port only steers.
6. Tap LKAS again to disengage; it disengages when you let go (any press shorter than 5 s).
7. **Hold LKAS for 5 seconds** to change mode: *Auto* → *LKAS only* → *SPAS only* → *Auto*. The comma shows *HG steering: …* with a chime. A hold neither engages nor disengages. Engaged, the new mode takes over at the next straight (LKAS only from 42 km/h, SPAS only under 42 km/h), otherwise at the next engagement. Each drive starts in Auto.
8. **v0.4.x has not been driven yet.** Try it first on an empty road, at low speed, then through 40–50 km/h a few times, with your hands on the wheel. Send a log afterwards ([below](#send-a-log-after-a-drive)).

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

The owner also installs this port from a self-contained recovery package. It contains the LKAS-only port's 29 files (not this dual branch), the sunnypilot base bundle and `restore.py` with `--install`, `--enable`, `--profile` and `--rollback`. It is not stored in this repository because of the 243 MB base bundle. Its Arabic guide is in [docs/package-guide-ar.md](docs/package-guide-ar.md). The package's `restore.py` refuses a git install, because it pins its exact base commit; on a git install, use `hg_enable.py`.
