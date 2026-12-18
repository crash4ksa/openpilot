# Validation — HG Lateral Beta v0.3.5

## Evidence and scope

The user supplied native trace output from v0.3.4: three timing rejections at 6875, 7023 and 6220 us, with zero torque, inactive request, no permission, no bad-RX bits, and 500 us of saved credit. The run ended after three reports at 29.68 s: 2976 observed sendcan frames, 2973 accepted echoes and 3 rejected echoes. These values are preserved in tests/fixtures/native_idle_v034.json. This is a transcription of the pasted output, not a newly obtained full JSONL.

3780 us is 10000-6220, a shortfall from the nominal publication period. It is not an independently measured one-way transport delay. The difference from the native 8000 us budget is 1780 us. The pinned pandad sends each publication as it is received, while USB and SPI operations use shared transport locks. This makes publication pacing insufficient as a guarantee of native arrival spacing, but does not identify the precise latency contribution of each device thread.

The user then explicitly requested a 5000 us credit cap and a 30 km/h exploration floor. This version incorporates both, plus communications admission pacing. It is not a claim of MDPS acceptance below 51 km/h, an OEM timing specification, or road validation. No vehicle was connected here; no CAN was transmitted by this development work.

## Native budget and speed changes

The prior 8000 us per-frame budget is retained; the saved credit cap changes from 500 to 5000 us. It starts at zero, is earned only on fully accepted longer intervals, is spent on earlier intervals and is reset on mode initialization and the existing long-gap recovery. The direct TX-hook floor is therefore 3000 us. For any N accepted intervals, sum(elapsed) >= N*8000-5000 us. Sustained above-budget traffic exhausts credit and is rejected. Rejected requests do not commit timestamps, counters or credit.

The software engage and maintain floor changes to 30 km/h. Panda checks the minimum of the four wheel raw values against 960=30*32, and the maximum remains 2880=90*32. Python controller/config and CarParams agree. The HG-only event and controlsd boundary checks allow the threshold itself; all other cars retain their existing comparisons. Falling below the floor cancels and requires a fresh physical LKAS press. PID gains and breakpoints are unchanged; no new low-speed physical tune is claimed.

The 384 count cap, 4/6 per-frame changes, 104-count real-time envelope, 150 driver-cancel threshold, checksum/counter/template checks, brake/body/gear/MDPS/RX gates and rejected-echo cancellation remain enabled.

## Communications admission pacing

The new Panda board/hg_comms_pacing.h controls only endpoint-3 resume readiness when HG safety is selected and a prior command has been accepted. It withholds the existing resume callbacks until at least 8000 us after that acceptance. USB uses its normal NAK flow control; SPI keeps its normal ready flag clear. There is no command buffer, payload replacement, counter rewriting, pre-acceptance, sleeping in an interrupt, or retry after a rejected safety command.

The existing main loop polls between short LED fade delays. It enters a short critical section only to evaluate/release readiness. Interrupts, CAN RX, forwarding and safety input updates continue while waiting. A command delivered after that wait is checked against the then-current safety state. Mode changes and timer wrap are covered. Ordinary TX queue capacity checks still control resume. A transfer containing multiple frames is still evaluated by the native hook per frame; this pacing does not make a batch safe.

The existing USB bulk-write timeout is 5 ms. For the three observed gaps, a mathematically exact 8000 us admission would require 1125, 977 and 1780 us of additional wait. Actual poll/scheduling/USB overhead is not measured here. A very early transfer or a slow main loop may still time out; native firmware, host watchdogs and cancellation remain effective. The reader now stops and records an observed Transmit buffer full log. It must not be called fixed merely because error messages disappear: accepted-echo throughput must remain near the nominal 100 Hz.

HG_COMMS_PACING_V1 logs cumulative release count and minimum/maximum native release intervals outside interrupt handlers. These are admission measurements, not bus wire timestamps or a count of how often a host actually encountered NAK. Native rejection V2 diagnostics remain available. Logging is bounded and not lossless.

## Executed verification

262 tests passed in validation/v035-tests.txt. Coverage includes:

- Compiled real safety policy comparisons: the three measured gap/payload pairs fail v0.3.4 and pass the new budget after explicitly supplied 10 ms priming intervals. Those prior intervals are artificial stimuli, not unrecorded vehicle evidence.
- Credit earning, full-cap bursts, exhaustion, rejection without committing state, 3000 us floor, timer wrap, long-gap reset, and 12000 randomized candidate intervals checked against the rolling budget bound.
- Compiled real CAN communications parser + new admission header + real safety dispatcher. USB/SPI readiness, CAN queues and the clock are explicit test substitutes. This is not a USB peripheral or vehicle test.
- The three measured early-arrival intervals are held at simulated endpoint readiness, then the original bytes pass at 8000 us. Nominal 100 Hz packets pass without extra admission delay. Polling alone neither accepts nor transmits any frame.
- A brake RX during a wait prevents a nonzero request from being accepted afterward. Multi-frame and split-buffer transfers cannot bypass native rate checks. Queue-full conditions, mode changes, communications reset, checksum faults and uint32 wrap remain covered.
- 29.9/30/30.1 km/h boundaries checked across native safety, controller, actual CarParams, actual event code and the actual controlsd boundary block. These establish software behavior only.
- Existing controller/PID, protocol, input cancellation, bit-13 ownership, read-only fallback, loaded-image guard, upgrade, failed-upgrade recovery and original restore contract.

Build: arm-none-eabi GCC 14.2.1, application-only F4 target, with -Wall -Wextra -Werror. verify.py passed imports, no-input inhibition, PID parameters, encoding and SHA256/development-key signature. No bootstub is installed.

## Identity and sources

- Application: HG-BETA384-v0.3.5-unknown-DEBUG
- Signed application bytes: 71328
- SHA256: 758fd1cfd1d8a4fb138cee1dc0e2265d4a35dc40c4696540f9aa78ff96e34ab6
- Exact predecessor: HG v0.3.4; six installed payload files change, with 19 dependency guards and the original v0.2 backup preserved.
- sunnypilot release: 1f7233cb983f3c13fdbba47a86f8fbc796ad9211
- Host source: 737a6c4236e843034680c951005b38d15815363f
- opendbc: 1a1fd1af7f1dbdcaaef733adf4a5901f37cf4858
- Panda: 7eab6fd61bae085e0fd44cccb79dc6451163029e

Primary transport sources inspected:

- https://github.com/sunnypilot/sunnypilot/blob/737a6c4236e843034680c951005b38d15815363f/selfdrive/pandad/pandad.cc
- https://github.com/sunnypilot/sunnypilot/blob/737a6c4236e843034680c951005b38d15815363f/selfdrive/pandad/panda_comms.cc
- https://github.com/sunnypilot/sunnypilot/blob/737a6c4236e843034680c951005b38d15815363f/selfdrive/pandad/spi.cc

Hardware acceptance, actual NAK/resume timing, behavior under device load and MDPS torque response remain to be observed on the device. The initial supplied check is parked, P + brake, no LKAS press; it does not certify moving operation. The 30 km/h exploration is for an appropriate controlled closed test area.

## Reproduction

With pycapnp/numpy/cffi/pytest/GCC and ARM GCC/binutils/SCons/pycryptodome available:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=opendbc_repo:. python3 -m pytest -q tests
PYTHONPATH=opendbc_repo python3 -m SCons -C panda --minimal board/obj/panda.bin.signed
python3 build_package.py
PYTHONPATH=opendbc_repo python3 verify.py --root .
```

The suite prints a deliberate temporary-fault message in a fault injection test. It is not device telemetry. Older validation files are retained solely as history.
