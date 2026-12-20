# v0.4.2: SPAS follows your hand instead of letting go

Branch `azera-hg-spas-lkas-tici`, install link `crash4ksa/azera-hg-spas-lkas-tici`. On top of v0.4.1. **Not driven yet.**

## Why

When you steered during SPAS, the comma left state 5. SPAS 0.4.5 used 7, 0.4.6 used 3, and v0.4.1 used 2. Each time, the MDPS held the wheel for about 0.5 s after leaving 5, and SPAS then needed a new 3 → 4 → 5 handshake after you let go.

## What it does now

While you steer, the comma keeps request 5 and commands:

    angle = wheel angle now + lead
    lead  = (|x0 + x1 + x3 + x4| - 240) / 14   tenths of a degree, at most 4 deg, toward your torque

- **x0..x4** are the last five 0x392 driver counts, x0 the newest. These are the same sums the override detector uses, so the MDPS's own 8 Hz ringing cancels out.
- **No lead below 240:** a resting hand gets none. About 2 Nm held gives the full 4°.
- **Direction:** positive counts turn left, like the angle. On the Dec 16 SPAS log, with the MDPS not steering, the signs agreed in 99 % of samples with |counts| > 100 and 100 % with |counts| > 200.
- **Effect:** the MDPS position loop then turns the wheel a little ahead of your hand, instead of holding it where SPAS last wanted it.

When you let go, after 0.4 s under 50 with the wheel still, SPAS steers again from where the wheel is, with the usual 0.5 s ramp. The MDPS never left 5, so there is no handshake.

If the MDPS leaves 5 by itself during your override, or the wheel passes 560°, the v0.4.1 exit (request 2) is used.

## The Panda's rule (`HG-DUAL-SPAS-LKAS-v0.4.2`)

sha256 `14595c60aa74fc8ee4ed59243d4c7fd7544c7209ab590422708b22ed2c162fad`, 77,372 bytes, reproducible.

During the Panda's own driver pause, with the last request 5 and the MDPS in 5, a request-5 frame is accepted when its angle is:
- within 0.5° of any angle the wheel had in the last 100 ms, either way (`SP_FOLLOW_HOLD`); or
- up to 5° ahead of that range, only in the direction of a confirmed driver torque, |x0 + x1 + x3 + x4| ≥ 160 (`SP_FOLLOW_LEAD`, `SP_FOLLOW_MIN_SUM4`);
- and never past ±570°.

Such frames count as the pause's handling (no exit is needed) and skip the speed envelope and slew checks, because the command is pinned to the wheel: it can help your hand but cannot move the wheel by itself. Without a driver pause, every rule of v0.4.1 applies unchanged. The speed copy stays at 1 km/h meanwhile (MDPS in 5 after a recent command), so the MDPS never sees the real speed in the middle of an override.

The comma's own limits sit inside the Panda's: a 4° lead (Panda 5°), and no lead below 240 (Panda 160). The first lead over 0.5° comes only at 324.

## Going back

```
python3 /data/openpilot/hg_port/tools/hg_enable.py --spas-override exit     # v0.4.1: request 2
python3 /data/openpilot/hg_port/tools/hg_enable.py --spas-override follow   # back to following
sudo reboot
```

The setting survives updates. `hg_settings.py` shows which one is in use.

## Tests

909 pass (24 new in `test_v042.py`):
- the Panda's band, both directions, with weak and no torque;
- no following without a pause, or with the MDPS out of 5;
- the 1 km/h copy during the override;
- the full stack following a hand at 100°/s, in state 5 throughout, then steering again with no handshake;
- the exit setting, and the tool.

10 deliberately broken versions: 9 caught; 1 changes nothing, because the handshake phase check refuses the same frames (dev/validation-042/mutation-checks.txt).

## To check on the road

At low speed on an empty road, engaged in SPAS:
1. Turn the wheel yourself. It should feel light and follow you, with no hold.
2. Let go. SPAS should take over within about half a second.
3. Watch for the wheel running ahead of you, or a pull against you. If either happens, switch to `exit` and send the log.
