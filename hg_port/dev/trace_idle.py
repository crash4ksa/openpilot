#!/usr/bin/env python3
"""HG v0.3.8 parked reader R2: sample check time after draining CAN.

Run from /data with the existing /data/azera-hg-lateral-beta package present.
No installation, firmware, CAN, or parameter changes. Writes its own log only.
"""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import re
import sys
import time

READER_REVISION = 3

FIELDS = ('n', 'r', 'us', 'dt', 'data', 'prev', 'st', 'rx', 'drv', 'total')
REASONS = {1: 'format_or_template', 2: 'tx_interval_or_budget', 4: 'counter',
           8: 'nonzero_without_permission', 16: 'active_without_permission',
           32: 'torque_limits', 64: 'address', 128: 'driver_pause_nonzero'}
# V2 requires its credit field before a fragmented line can be consumed.
PATTERN = re.compile(
  r'HG_TX_REJECT_V(?P<version>1|(?P<v2>2)) ' +
  r'\s+'.join(k+r'=(?P<'+k+r'>[0-9a-fA-F]{8})' for k in FIELDS) +
  r'(?(v2)\s+credit=(?P<credit>[0-9a-fA-F]{8}))')
PACING_PATTERN = re.compile(
  r'HG_COMMS_PACING_V1 n=(?P<n>[0-9a-fA-F]{8})\s+'
  r'min=(?P<min>[0-9a-fA-F]{8})\s+max=(?P<max>[0-9a-fA-F]{8})')


def decode_native(match):
  version = int(match.group('version'))
  raw = {k: int(match.group(k), 16) for k in FIELDS}
  reasons = dict(REASONS)
  if version == 1:
    reasons[2] = 'interval_below_8000us'
  credit = match.group('credit')
  data = raw['data'].to_bytes(4, 'little')
  return {
    'kind': 'native_rejection', 'trace_revision': version, 'number': raw['n'], 'total_at_flush': raw['total'],
    'reason_bits': raw['r'], 'reasons': [name for bit, name in reasons.items() if raw['r'] & bit],
    'native_time_us': raw['us'], 'interval_us': None if raw['dt'] == 0xFFFFFFFF else raw['dt'],
    'data': data.hex(), 'torque_counts': (raw['data'] & 2047) - 1024,
    'request_active': bool(raw['data'] & 4096), 'counter': (raw['data'] >> 14) & 15,
    'previous_accepted_counter': raw['prev'], 'state_bits': raw['st'],
    'armed': bool(raw['st'] & 1), 'controls_allowed': bool(raw['st'] & 2),
    'engine_brake': bool(raw['st'] & 8), 'abs_brake': bool(raw['st'] & 16),
    'driver_limit': bool(raw['st'] & 128), 'relay_fault': bool(raw['st'] & 256),
    'bad_rx_mask': raw['rx'], 'driver_counts': raw['drv'] - 1024,
    'timing_credit_us': int(credit, 16) if credit is not None else None,
  }


class NativeLines:
  def __init__(self):
    self.buffer = ''

  def feed(self, text):
    self.buffer = (self.buffer + text)[-8192:]
    rows = []
    while (match := PATTERN.search(self.buffer)) is not None:
      rows.append(decode_native(match))
      self.buffer = self.buffer[match.end():]
    return rows


class PacingLines:
  def __init__(self):
    self.buffer = ''

  def feed(self, text):
    self.buffer = (self.buffer + text)[-8192:]
    rows = []
    while (match := PACING_PATTERN.search(self.buffer)) is not None:
      rows.append({'kind': 'comms_pacing', 'release_count': int(match['n'], 16),
                   'minimum_release_interval_us': int(match['min'], 16),
                   'maximum_release_interval_us': int(match['max'], 16)})
      self.buffer = self.buffer[match.end():]
    return rows


def inspect_park_clock(park, now, before_drain):
  """Keep ParkGate's exact deadlines; distinguish age, DLC and future time."""
  reason = park.reason(now)
  snapshot = {'kind': 'park_clock', 'check_time_s': now,
              'before_can_drain_s': before_drain,
              'reader_work_ms': round((now-before_drain)*1000, 3), 'frames': {}}
  newer = []
  for address, deadline in park.DEADLINES.items():
    key = f'0x{address:03X}'
    if address not in park.frames:
      snapshot['frames'][key] = {'missing': True}
      continue
    data, stamp = park.frames[address]
    age = now-stamp
    snapshot['frames'][key] = {'length': len(data), 'age_ms': round(age*1000, 3),
                              'deadline_ms': deadline*1000, 'data': data.hex(),
                              'log_mono_time_s': stamp}
    if stamp > before_drain:
      newer.append(key)
    if reason == f'Stale/invalid CAN0 {key}':
      if len(data) != 8:
        reason = f'Invalid DLC CAN0 {key}: {len(data)} bytes, expected 8'
      elif age < 0:
        reason = f'Future timestamp CAN0 {key}: age={age*1000:.3f} ms after drain'
      elif age > deadline:
        reason = f'Stale CAN0 {key}: age={age*1000:.3f} ms > {deadline*1000:.0f} ms'
  snapshot['frames_newer_than_pre_drain_clock'] = newer
  snapshot['reason'] = reason
  return reason, snapshot


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--seconds', type=int, default=60, choices=range(10, 181), metavar='10..180')
  parser.add_argument('--root', type=Path, default=Path('/data/openpilot'))
  args = parser.parse_args()
  root = args.root.resolve()
  package = root.parent / 'azera-hg-lateral-beta'
  sys.path[:0] = [str(package), str(root), str(root.parent)]
  import cereal.messaging as messaging
  from cereal import car
  import installer_core as core
  from install import require_loaded_firmware
  from activation import ParkGate

  data = core.manifest()
  if data.get('build_id') != 'HG-LATERAL-BETA-0.3.8':
    raise RuntimeError('This reader requires the installed v0.3.8 package.')
  state_dir = root.parent / 'azera-hg-beta-state'
  core.require_installed(root, state_dir)
  require_loaded_firmware(root, data)
  p = core.device_params(root)
  if p.get_bool('JoystickDebugMode') or p.get_bool('OffroadMode'):
    raise RuntimeError('Keep JoystickDebugMode and Offroad Mode OFF.')
  raw = p.get('CarParams')
  if not raw:
    raise RuntimeError('Wait for normal car identification to finish.')
  with car.CarParams.from_bytes(raw) as cp:
    if cp.carFingerprint != 'HYUNDAI_AZERA_HG_LATERAL_BETA' or cp.passive or cp.dashcamOnly:
      raise RuntimeError('Load the v0.3.8 beta session first; this reader does not change selection.')

  sm = messaging.SubMaster(['pandaStates', 'carState', 'selfdriveState'])
  sockets = {name: messaging.sub_sock(name) for name in ('can', 'sendcan', 'logMessage')}
  lines, pacing_lines, park = NativeLines(), PacingLines(), ParkGate()
  started = None
  warmup_end = time.monotonic() + 10
  first_ps = None
  native = []
  pacing = []
  transport_timeouts = 0
  received = transmitted = rejected = 0
  observed_controls_allowed = False
  clock_order_races_avoided = 0
  last_park_snapshot = None
  last_snapshot_time = 0.
  reason = None
  logdir = state_dir / 'logs'
  logdir.mkdir(parents=True, exist_ok=True)
  stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
  path = logdir / ('HG_PANDA_TRACE_' + stamp + '.jsonl')
  print('HG_TRACE_READER_REVISION:', READER_REVISION, flush=True)
  print('MONITOR ONLY: keep P + brake; do not press LKAS. No CAN or parameters are written.', flush=True)
  print('LOG:', path, flush=True)
  last_print = 0
  with path.open('x') as f:
    def save(row):
      f.write(json.dumps(row) + '\n')
      f.flush()
    save({'kind': 'header', 'reader_revision': READER_REVISION,
          'build': data['build_id'], 'firmware': data['firmware'], 'can_tx_by_reader': 0})
    try:
      while True:
        sm.update(100)
        before_can_drain = time.monotonic()
        for msg in messaging.drain_sock(sockets['can']):
          for frame in msg.can:
            park.update(frame.address, frame.dat, frame.src, msg.logMonoTime / 1e9)
            if frame.address == 0x248 and frame.src in (130, 194):
              received += frame.src == 130
              rejected += frame.src == 194
        for msg in messaging.drain_sock(sockets['sendcan']):
          for frame in msg.sendcan:
            if frame.address == 0x3A0 and frame.src == 0 and bytes(frame.dat) == b'\x01'+bytes(7):
              continue
            if frame.address != 0x248 or frame.src != 2:
              raise RuntimeError('Unexpected outbound CAN frame; parked observation stopped.')
            raw_frame = int.from_bytes(frame.dat, 'little')
            if len(frame.dat) != 4 or (raw_frame & 2047) != 1024 or raw_frame & 4096:
              raise RuntimeError('Observed an active/nonzero HG request; parked observation stopped.')
            transmitted += 1
        for msg in messaging.drain_sock(sockets['logMessage']):
          try:
            logged = json.loads(msg.logMessage)
          except (ValueError, TypeError):
            continue
          if logged.get('ctx', {}).get('daemon') != 'pandad' or not isinstance(logged.get('msg'), str):
            continue
          for row in lines.feed(logged['msg']):
            row['host_log_mono_time_ns'] = msg.logMonoTime
            native.append(row)
            save(row)
            print('NATIVE:', json.dumps(row), flush=True)
          for row in pacing_lines.feed(logged['msg']):
            row['host_log_mono_time_ns'] = msg.logMonoTime
            pacing.append(row)
            save(row)
            if len(pacing) == 1:
              print('PACE:', json.dumps(row), flush=True)
            if row['minimum_release_interval_us'] < 8000:
              raise RuntimeError('Native communications pacing released below 8000 us.')
          if 'Transmit buffer full' in logged['msg']:
            transport_timeouts += 1
            save({'kind': 'transport_timeout', 'message': logged['msg'], 'time_ns': msg.logMonoTime})
            raise RuntimeError('USB transmit timed out; no continuation or retransmission by this reader.')

        # Messages can arrive while drain_sock is running. Sample after ALL
        # drains so a newly read frame is not compared to an earlier clock.
        now = time.monotonic()
        park_reason, last_park_snapshot = inspect_park_clock(park, now, before_can_drain)
        if park_reason is None and last_park_snapshot['frames_newer_than_pre_drain_clock']:
          clock_order_races_avoided += 1
        if now-last_snapshot_time >= 1 or park_reason is not None:
          save(last_park_snapshot)
          last_snapshot_time = now
        healthy = all(sm.seen[name] and sm.alive[name] and sm.valid[name] for name in sm.services)
        health_reason = 'Waiting for fresh subscribed states'
        if healthy:
          ps_list = sm['pandaStates']
          if len(ps_list) != 1:
            raise RuntimeError('Expected one DOS Panda.')
          ps = ps_list[0]
          cs, sd = sm['carState'], sm['selfdriveState']
          if str(ps.pandaType) != 'dos' or (str(ps.safetyModel), int(ps.safetyParam)) != ('hyundaiHgExperimental', 20864):
            raise RuntimeError('Expected DOS / hyundaiHgExperimental / 20864.')
          observed_controls_allowed |= ps.controlsAllowed
          if ps.controlsAllowed or sd.enabled:
            raise RuntimeError('Controls are enabled; this observation is only for inactive P.')
          if ps.faults or ps.heartbeatLost or ps.powerSaveEnabled or ps.safetyRxChecksInvalid:
            raise RuntimeError('Panda fault, heartbeat, power-save or receive-check state changed.')
          if not cs.canValid or cs.canTimeout or cs.steerFaultTemporary or cs.steerFaultPermanent:
            raise RuntimeError('Car CAN/MDPS state is unhealthy.')
          if str(cs.gearShifter) != 'park' or abs(cs.vEgo) > .01 or not cs.brakePressed or cs.gasPressed:
            raise RuntimeError('Keep stationary in P with brake held and accelerator released.')
          for bus in (0, 1, 2):
            can = getattr(ps, f'canState{bus}')
            if can.busOff or can.receiveErrorCnt or can.transmitErrorCnt:
              raise RuntimeError(f'CAN{bus} has active errors.')
          health_reason = park_reason
          healthy = health_reason is None
        if not healthy:
          if started is not None or now > warmup_end:
            raise RuntimeError(health_reason)
          continue
        if started is None:
          started = now
          first_ps = {'uptime': int(ps.uptime), 'blocked': int(ps.safetyTxBlocked), 'invalid': int(ps.safetyRxInvalid)}
          save({'kind': 'start', **first_ps})
        if int(ps.uptime) < first_ps['uptime'] or int(ps.safetyRxInvalid) != first_ps['invalid']:
          raise RuntimeError('Panda restarted or receive rejection count changed.')
        elapsed = now - started
        if now - last_print >= 10:
          print(f'PARKED {elapsed:.0f}s: native_reports={len(native)} rejected_echoes={rejected}', flush=True)
          last_print = now
        # Three native first-cause snapshots are enough for this timing capture.
        if elapsed >= args.seconds or len(native) >= 3:
          break
    except (RuntimeError, KeyboardInterrupt) as error:
      reason = str(error) or 'Interrupted'
    summary = {
      'kind': 'summary', 'result': 'STOP' if reason else ('NATIVE_CAPTURED' if native else 'NO_NATIVE_REJECTION_CAPTURED'),
      'reason': reason, 'seconds': None if started is None else round(time.monotonic()-started, 2),
      'native_reports': len(native), 'observed_sendcan_frames': transmitted,
      'accepted_echoes': received, 'rejected_echoes': rejected,
      'safety_tx_blocked_delta': None if first_ps is None else int(ps.safetyTxBlocked)-first_ps['blocked'],
      'observed_controls_allowed': observed_controls_allowed, 'can_tx_by_reader': 0,
      'native_intervals_us': [x['interval_us'] for x in native],
      'native_reasons': [x['reasons'] for x in native],
      'comms_pacing_reports': len(pacing), 'transport_timeouts': transport_timeouts,
      'last_comms_pacing': pacing[-1] if pacing else None,
      'reader_revision': READER_REVISION,
      'clock_order_races_avoided': clock_order_races_avoided,
      'stop_park_snapshot': last_park_snapshot if reason else None,
    }
    save(summary)
    print('SUMMARY:', json.dumps(summary), flush=True)
    print('SAVED:', path, flush=True)
  if reason:
    raise SystemExit(1)


if __name__ == '__main__':
  try:
    main()
  except (RuntimeError, OSError, ValueError) as error:
    print('ERROR:', error, file=sys.stderr)
    raise SystemExit(1)
