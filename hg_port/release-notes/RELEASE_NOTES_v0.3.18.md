# Azera HG 0x248 — v0.3.18 release notes

v0.3.18 makes the port installable from a link on the comma's setup screen, with no SSH.

## Install

1. On the comma: **Settings → Software → Uninstall**, or a factory reset.
2. After the reboot, choose **Custom Software** and type `crash4ksa/azera-hg-lateral-beta` (case-sensitive).
3. The device downloads the branch and reboots. The first start may update AGNOS to 12.8 and flashes the HG Panda firmware, so it is slower.
4. Shift to D, belt on, door closed, press **LKAS**.

The hardware requirements are unchanged: the facelift HG MDPS on its own CAN segment (Panda CAN2), with a **120 Ω terminator** on that segment.

## What changed

- **Steering is on by default.** Before v0.3.18 the car came up read-only until `hg_enable.py --enable` was run over SSH. Now a fresh install steers after the LKAS press.
- **Turning it off still works.** `hg_enable.py --disable` writes a record that keeps the car read-only. A record the port can't read also keeps it read-only, because someone wrote it and the port can't tell what they meant.
- **Repository name.** The comma installer always clones `github.com/<user>/openpilot`, so `crash4ksa/sunnypilot` is renamed `crash4ksa/openpilot`. GitHub redirects the old address.
- **Updates.** A link install follows the `azera-hg-lateral-beta` branch: what is pushed there reaches installed devices as a software update.
- **Gain profile.** A profile set with `--profile` applies to its own version. After an update the default (B) is used until you set it again.

## What did not change

- Panda firmware `HG-BETA384-v0.3.17`, sha256 `c8c216451f11b6e0e8a544426c07efc320a27fb84925b5935c6ddb57543a05e7`.
- Every limit: the 250 cap, 5/5 ramp rates, profile B, 51 km/h only while engaged, 160 km/h, the 90° standby, the 200 ms brake window.
- Arming: the physical LKAS press, with every watched message fresh and valid.

## Tests

760 tests pass (35 new). The new ones cover every kind of record (none, enabled from any build, disabled, malformed, unreadable), the fingerprint result for each, and both comma tools. Four weakened versions of the rule (off by default, unreadable record counted as on, any truthy value counted as on, the tool's default off) were each caught.

This is still an experimental build (`road_ready_claim: false`).
