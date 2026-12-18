# Recorded route — v0.3.1 disengagement timing and accelerator state

Source: `HG_BETA_DISENGAGE_20261124T192905_221068Z.jsonl.gz`  
SHA256: `65562f4537dfd0f276634e9304315c9092efd92aacafc07242c9409ed444388b`  
Route: `00000023--7f5fcbf9f0`  
Scope: 63658 rows, six selected windows; not the entire drive. Times below are relative to `869941473466` ns.

The first rejected bus-0 torque frame in eight of nine sustained rejection episodes was published less than 8 ms after the previous request. The existing F4 policy disarms and rejects when its own elapsed time since the prior accepted command is below 8000 us. Host encoder timing was checked before variable message conversion/serialization, so that check did not constrain the actual publication interval.

These are host IPC timestamps and rejected-echo receipt timestamps. The exact Panda safety-hook times and physical bus timing are not recorded. The ninth interval was 8.158021 ms; the timing-boundary reproduction accepts it in otherwise healthy native state. Transport batching/jitter is a candidate, not a demonstrated cause for that ninth case. This report does not claim every rejection has been explained.

| First rejected echo (s) | Host publication gap (ms) | Previous / rejected torque (counts) | Rejected frames in episode | MDPS FailStat after echo (ms) |
|---:|---:|---:|---:|---:|
| 274.224316 | 7.984011 | 33 / 35 | 53 | 510.450 |
| 280.474585 | 8.158021 | 2 / 2 | 54 | 510.537 |
| 385.794458 | 7.851980 | -26 / -24 | 51 | 500.856 |
| 388.645201 | 7.944531 | 49 / 49 | 52 | 509.274 |
| 456.595109 | 7.874271 | 22 / 22 | 52 | 509.475 |
| 492.895170 | 7.970364 | 27 / 23 | 54 | 509.699 |
| 509.994571 | 7.961875 | -15 / -15 | 53 | 509.781 |
| 512.995168 | 7.675625 | 59 / 58 | 53 | 509.089 |
| 518.694441 | 7.869583 | 0 / -2 | 53 | 509.814 |

The first frames have valid checksums, consecutive counters and zero bit 13. The local boundary test seeds their prior accepted TX counter/torque into normally armed native safety with explicitly synthetic healthy feedback. Eight recorded intervals are rejected; the same recorded commands at 9 ms are accepted. This isolates the policy boundary and does not replay actual USB timing, actual receive timing or vehicle dynamics.

After the first rejection, the recorded host continued issuing active torque requests, followed by MDPS FailStat roughly 0.50–0.51 s later. v0.3.2 handles rejected-TX echoes at source 192, disarms the host, and generates zero rather than waiting for MDPS feedback failure. An active-zero shutdown packet may itself be rejected for the counter gap; the following inactive-zero packet uses the already-existing firmware counter-resynchronization rule. A fresh physical LKAS press is needed to re-arm. A zero command cannot guarantee physical release when transport is broken.

A separate short rejection episode coincides with braking and is not counted among the nine above. Other isolated inactive-zero rejections are retained in the JSON evidence, without a blanket claim that all are fixed.

## Accelerator state

All 134 recorded `selfdriveState.state=overriding` samples also have `active=true`. The latest preceding carControl has `latActive=true` in 133/134; one lies at a cancellation boundary. Physical acceptance is not guaranteed by `latActive`: some gas samples overlap the independent TX rejection sequence.

The HG lateral-only platform inherited `gasPressedOverride`, a longitudinal-override event, despite controlling no longitudinal actuator. v0.3.2 removes only that event in this platform when `openpilotLongitudinalControl=false`. It keeps true gas/brake values, explicit DisengageOnAccelerator user configuration, steering/MDPS faults, brakes, and other platforms unchanged. Extraction-time DisengageOnAccelerator was false; the collector correctly labels these settings as current context rather than historical settings guaranteed for the route.

## Other evidence and limits

- Camera bit 13 is observed set, while all recorded host `output_flag13` samples are false. This supports the v0.3.1 ownership change; MDPS reports active without failure in accepted periods.
- Current CAN0/CAN2 error counters and busOff flags are clear in these windows. CAN2 total errors/core reset count 156679 and bus-off count 124 do not increase between the first and last captured Panda samples. These cumulative values are not proof of a new live fault.
- totalTxLostCnt does increase. Pinned bxCAN code increments it for arbitration loss as well as transmit errors; it is not by itself a count of permanently missing steering frames.
- The extraction summary has no skipped-message entries. The earlier qlog scan emitted a corruption warning; selected successful extraction cannot establish completeness of every source log.
- No calibrated counts-to-motor-Nm conversion, full-cap stability, vehicle steering response or physical validation of v0.3.2 is established here.

## Publication change

The next HG command is generated only after at least 9 ms from completion of the preceding nonempty sendcan publication. The guard is before command generation so freshness checks use the new time. Normal 10 ms cycles need no sleep. The guard is limited to live HG beta, with no sleep for other platforms or REPLAY. Firmware remains byte-identical to v0.3.1 and retains its 8 ms gate. Host spacing cannot guarantee downstream delivery timing under every scheduling/transport condition.
