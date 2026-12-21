# v0.4.3: SPAS follows your hand at hand speed

Branch `azera-hg-spas-lkas-tici`, install link `crash4ksa/azera-hg-spas-lkas-tici`. On top of v0.4.2. **Not driven yet.**

## Why

v0.4.2 worked, but turning the wheel by hand in SPAS was very slow. Its command was the wheel angle plus at most 4° toward your torque. The MDPS answers about 90 ms late, and the comma's loop adds a little more, so 4° of lead let the MDPS help only up to about 30°/s. A hand turns the wheel at up to about 300°/s (95th percentile 291°/s in the Dec 16 SPAS log). Faster than about 30°/s, the MDPS was always holding at an angle behind your hand, and you were dragging it.

## What it does now

While you steer, the comma still keeps request 5 and commands:

    angle = wheel angle now + lead, toward your torque
    lead  = torque part + motion part, at most 60 deg
    torque part = (|x0 + x1 + x3 + x4| - 240) / 10   tenths of a degree, at most 6 deg
    motion part = 1.2 x how far the wheel turned toward your torque in the last 100 ms

- **The motion part** is what keeps up with a fast hand. At 300°/s the wheel moves 30° in 100 ms, so the command runs about 36° ahead, enough to cover the MDPS's 90 ms delay. A still wheel gets only the torque part, so a turn still has to be started by your hand.
- **No lead below 240** (a resting hand), as in v0.4.2.
- **Letting go:** when your torque drops under 240, the comma stops leading and holds one fixed angle: its last command, but at most 15° past the wheel. It does not chase the wheel, because the wheel is still catching up with commands sent 90 ms earlier, and chasing it would replay that motion. After letting go of a fast turn, expect about 0.1 s of run-on (about 30° from 300°/s, 20° from 100°/s on the bench model), then the wheel stays put. SPAS steers again 0.4 s after the wheel is still, with the usual 0.5 s ramp and no handshake.

## The Panda's rule (`HG-DUAL-SPAS-LKAS-v0.4.3`)

sha256 `dba352b4f770d5a00a7271f263d6781ebbfb61e4263802b8d1e3e4c2f2cbae20`, 77,444 bytes, reproducible.

During the Panda's own driver pause, with the last request 5 and the MDPS in 5, a request-5 frame is accepted when its angle is:
- within 0.5° of any angle the wheel had in the last 100 ms (`SP_FOLLOW_HOLD`, unchanged); or
- ahead of that range only toward a confirmed driver torque, |x0 + x1 + x3 + x4| ≥ 160, by at most 10° + 2.5 × the wheel's travel in the last 100 ms, and never more than 90° (`SP_FOLLOW_LEAD`, `SP_FOLLOW_TRAVEL_NUM/DEN`, `SP_FOLLOW_LEAD_MAX`); or
- new: without that torque, on the same side of the wheel as the last command and no farther from it (holding still or coming back), so the hold after letting go is accepted;
- and never past ±570°.

The comma's limits sit inside the Panda's: torque part 6° (Panda 10°), motion factor 1.2 (Panda 2.5), cap 60° (Panda 90°), threshold 240 (Panda 160). Without a driver pause every rule of v0.4.2 applies unchanged, and LKAS is unchanged.

## Tests

914 pass (5 new in `test_v042.py`, others updated):
- a bench model of a hand and an MDPS that chases the command from 90 ms earlier at up to 600°/s: the wheel keeps up with a 100°/s hand (at most 16° behind, at the start of the turn) and with a 300°/s hand after the first moment;
- letting go mid-turn at 300°/s: the wheel runs on less than 45° (about 30°), then holds, still engaged and accepted by the Panda throughout;
- the Panda's band with a moving and a still wheel; the hold may stay or come closer, never move away or jump to the other side.

9 deliberately broken versions (5 firmware, 4 comma) were each caught (dev/validation-043/mutation-checks.txt).

## Going back

`hg_enable.py --spas-override exit` still restores v0.4.1's exit (request 2); `--spas-override follow` undoes it; then `sudo reboot`.

## To check on the road

At low speed on an empty road, engaged in SPAS:
1. Turn the wheel quickly, as you would in a car park. It should feel light all the way, without drag.
2. Let go mid-turn. The wheel should stop close to where you let go, not keep turning.
3. Watch for the wheel running ahead of you. If it does, switch to `exit` and send the log.
