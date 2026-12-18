"""Read existing streams only. Detailed parked check for v0.3.7 and v0.3.8.

No Panda API, publisher, CAN TX, parameter changes, or fault clearing.
"""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import time

from check_buses import TopologyWindow
from trace_idle import NativeLines
from forward_audit import ForwardAudit
from host_tx_audit import HostTxAudit, require_inactive_request

COUNTERS = ('totalErrorCnt', 'totalRxLostCnt', 'totalTxLostCnt', 'canCoreResetCnt')


def snapshot(ps):
  result = {n: int(getattr(ps, n)) for n in ('uptime', 'safetyParam', 'safetyTxBlocked', 'safetyRxInvalid')}
  result.update({n: bool(getattr(ps, n)) for n in ('controlsAllowed', 'heartbeatLost', 'powerSaveEnabled', 'safetyRxChecksInvalid')})
  result.update({n: str(getattr(ps, n)) for n in ('pandaType', 'safetyModel', 'faultStatus', 'harnessStatus')})
  result['faults'] = [str(f) for f in ps.faults]
  for bus in range(3):
    cs = getattr(ps, f'canState{bus}')
    fields = COUNTERS + ('totalRxCnt', 'totalTxCnt', 'receiveErrorCnt', 'transmitErrorCnt', 'canSpeed')
    result[f'CAN{bus}'] = {n: int(getattr(cs, n)) for n in fields}
    result[f'CAN{bus}'].update({n: bool(getattr(cs, n)) for n in ('busOff', 'errorPassive', 'errorWarning')})
    result[f'CAN{bus}']['lastError'] = str(cs.lastError)
  return result


def differences(before, after):
  changes = []
  for field in ('safetyTxBlocked', 'safetyRxInvalid', 'safetyModel', 'safetyParam', 'harnessStatus'):
    if before[field] != after[field]:
      changes.append({'field': field, 'before': before[field], 'after': after[field]})
  if after['uptime'] < before['uptime']:
    changes.append({'field': 'uptime', 'before': before['uptime'], 'after': after['uptime']})
  for bus in range(3):
    for field in COUNTERS:
      a, b = before[f'CAN{bus}'][field], after[f'CAN{bus}'][field]
      if a != b:
        changes.append({'field': f'CAN{bus}.{field}', 'before': a, 'after': b, 'delta': b-a})
  return changes


def blocking_changes(changes, *, include_host_tx=False):
  # F4's aggregate includes ALST arbitration observations, not just dropped
  # messages. Only a positive increase is observational: resets/wraps still
  # block. CAN2 is observational only when the caller also audits host TX;
  # the final PASS requires BOTH complete echo audits and all health gates.
  observed = ('CAN0.totalTxLostCnt','CAN1.totalTxLostCnt')
  if include_host_tx:
    observed += ('CAN2.totalTxLostCnt',)
  return [c for c in changes if not
          (c['field'] in observed and c.get('delta',0) > 0)]


def active_problem(s, expected_param):
  if (s['pandaType'], s['safetyModel'], s['safetyParam']) != ('dos', 'hyundaiHgExperimental', expected_param):
    return f"Expected DOS HG/{expected_param}, found {s['pandaType']} {s['safetyModel']}/{s['safetyParam']}"
  if s['faults'] or s['faultStatus'] != 'none':
    return 'Panda faults: ' + ','.join(s['faults']) + ' / ' + s['faultStatus']
  for name in ('controlsAllowed', 'heartbeatLost', 'powerSaveEnabled', 'safetyRxChecksInvalid'):
    if s[name]:
      return f'{name}=true'
  for bus in range(3):
    c = s[f'CAN{bus}']
    for name in ('busOff', 'errorPassive', 'errorWarning', 'receiveErrorCnt', 'transmitErrorCnt'):
      if c[name]:
        return f'CAN{bus}.{name}={c[name]}'
    if c['canSpeed'] != 500:
      return f"CAN{bus}.canSpeed={c['canSpeed']}, expected 500"
  return None


def observe(root, seconds=8, expected_param=4480, firmware_revision=9):
  sys.path[:0] = [str(root), str(root.parent)]
  import cereal.messaging as messaging
  from cereal import car
  import installer_core as core
  params = core.device_params(root)
  if params.get_bool('JoystickDebugMode') or params.get_bool('OffroadMode'):
    raise RuntimeError('JoystickDebugMode and OffroadMode must remain OFF')
  raw = params.get('CarParams')
  if not raw:
    raise RuntimeError('Wait for the installed HG beta session to start')
  with car.CarParams.from_bytes(raw) as cp:
    if (cp.carFingerprint != 'HYUNDAI_AZERA_HG_LATERAL_BETA' or cp.passive or cp.dashcamOnly or
        cp.openpilotLongitudinalControl or len(cp.safetyConfigs) != 1 or
        str(cp.safetyConfigs[0].safetyModel) != 'hyundaiHgExperimental' or
        cp.safetyConfigs[0].safetyParam != expected_param):
      raise RuntimeError('This check requires the matching running HG lateral beta')
  sm = messaging.SubMaster(['pandaStates', 'carState', 'selfdriveState'])
  can_sock = messaging.sub_sock('can', conflate=False)
  send_sock = messaging.sub_sock('sendcan', conflate=False)
  log_sock = messaging.sub_sock('logMessage', conflate=False)
  window, native = TopologyWindow(camera_required=firmware_revision<11), NativeLines()
  start = time.monotonic()
  baseline = previous = latest = None
  audit = host_audit = None
  cause = 'Waiting for fresh parked topology and EMS11'
  records, rejects, echoes = [], [], []
  tx_loss_observations = []
  ems_copies = {}
  clu_copies = {}
  vsm_copies = {}
  esc220_copies = {}
  hud_echo_seen = False
  logdir = root.parent / 'azera-hg-beta-state/logs'
  logdir.mkdir(parents=True, exist_ok=True)
  path = logdir / ('HG_BUS_DETAIL_' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ') + '.json')
  print(f'PARKED CHECK: firmware v0.3.{firmware_revision}; P + brake; forwarding + inactive host TX echoes. Reader sends no CAN.', flush=True)
  try:
    while time.monotonic() - start < seconds + 8:
      sm.update(50)
      for msg in messaging.drain_sock(send_sock, wait_for_one=False):
        if not msg.valid:
          raise RuntimeError('Invalid sendcan message during parked check')
        for frame in msg.sendcan:
          require_inactive_request(frame.address, frame.dat, frame.src, include_hud=firmware_revision>=9)
          if host_audit is not None:
            host_audit.feed_send(frame.address, frame.dat, frame.src, msg.logMonoTime / 1e9)
      for msg in messaging.drain_sock(can_sock, wait_for_one=False):
        if not msg.valid:
          continue
        for frame in msg.can:
          window.feed(frame.address, frame.dat, frame.src, msg.logMonoTime / 1e9)
          if frame.address == 0x3A0 and frame.src == 128 and bytes(frame.dat) == b'\x01'+bytes(7):
            hud_echo_seen = True
          if audit is not None:
            audit.feed(frame.address, frame.dat, frame.src, msg.logMonoTime / 1e9)
            host_audit.feed_can(frame.address, frame.dat, frame.src, msg.logMonoTime / 1e9)
          if frame.address == 0x4F0 and frame.src in (0,129,130) and len(frame.dat) == 8:
            key = {0:'car0_real',129:'camera1_tx_echo',130:'mdps2_tx_echo'}[frame.src]
            d = bytes(frame.dat)
            clu_copies[key] = {'count':clu_copies.get(key,{}).get('count',0)+1,
              'speed_display_units':((int.from_bytes(d[:3],'little')>>8)&511)*.5,
              'unit':'mph' if d[0]&64 else 'kmh','data':d.hex(),'t':msg.logMonoTime/1e9}
          if frame.address == 0x316 and frame.src in (0,129,130) and len(frame.dat) == 8:
            key = {0:'car0_real',129:'camera1_tx_echo',130:'mdps2_tx_echo'}[frame.src]
            d = bytes(frame.dat)
            ems_copies[key] = {'count':ems_copies.get(key,{}).get('count',0)+1,
                              'speed_byte_kph':d[6], 'rpm':int.from_bytes(d[2:4],'little')/4,
                              'data':d.hex(), 't':msg.logMonoTime/1e9}
          if frame.address == 0x164 and frame.src in (0,129,130):
            key = {0:'car0_real',129:'camera1_tx_echo',130:'mdps2_tx_echo'}[frame.src]
            vsm_copies[key] = {'count':vsm_copies.get(key,{}).get('count',0)+1,
                               'dlc':len(frame.dat),'data':bytes(frame.dat).hex(),'t':msg.logMonoTime/1e9}
          if frame.address == 0x220 and frame.src in (0,129,130):
            key={0:'car0_real',129:'camera1_tx_echo',130:'mdps2_tx_echo'}[frame.src]
            esc220_copies[key]={'count':esc220_copies.get(key,{}).get('count',0)+1,
                               'dlc':len(frame.dat),'data':bytes(frame.dat).hex(),'t':msg.logMonoTime/1e9}
          if frame.src == 194:
            echoes.append({'t': msg.logMonoTime / 1e9, 'id': hex(frame.address), 'data': bytes(frame.dat).hex()})
      for msg in messaging.drain_sock(log_sock, wait_for_one=False):
        rejects.extend(native.feed(str(msg.logMessage)))
      now = time.monotonic()  # after draining; no false future timestamp failure
      fresh = all(sm.seen[s] and sm.alive[s] and sm.valid[s] and
                  0 <= now-sm.logMonoTime[s]/1e9 <= age for s,age in
                  (('pandaStates',1.5),('carState',.3),('selfdriveState',.5)))
      if not fresh:
        if baseline is not None:
          raise RuntimeError('Subscribed state became stale/invalid')
        continue
      if len(sm['pandaStates']) != 1:
        raise RuntimeError('Expected exactly one DOS Panda')
      latest = snapshot(sm['pandaStates'][0])
      if previous is not None and baseline is not None:
        delta = differences(previous, latest)
        hard = blocking_changes(delta, include_host_tx=host_audit is not None)
        records.extend(delta)
        tx_loss_observations.extend(d for d in delta if d not in hard)
        if hard:
          raise RuntimeError('; '.join(f"{r['field']}: {r['before']} -> {r['after']}" for r in hard))
      previous = latest
      problem = active_problem(latest, expected_param)
      if problem:
        raise RuntimeError(problem)
      cs = sm['carState']
      if sm['selfdriveState'].enabled:
        raise RuntimeError('Controls must remain inactive')
      cause = window.reason(now)
      ems = window.last.get((0, 0x316))
      if cause is None:
        if ems is None or len(ems[1]) != 8 or not 0 <= now-ems[0] <= .1:
          cause = 'Missing/stale physical CAN0 0x316/DLC8'
        elif ems[1][0]&3 != 1 or ems[1][6] == 255 or int.from_bytes(ems[1][2:4], 'little') == 0:
          cause = 'EMS11 ignition/RPM/speed invalid; keep engine running'
      if cause is None:
        vsm = window.last.get((0,0x164))
        if vsm is None or len(vsm[1]) != 8 or not 0 <= now-vsm[0] <= .1:
          cause = 'Missing/stale physical CAR0 VSM 0x164/DLC8; original ESC source required'
      if (0,0x3A0) in window.last:
        raise RuntimeError('Physical CAR0 0x3A0 source detected: disconnect the ESP32 display sender before this upgrade')
      if cause is None:
        esc=window.last.get((0,0x220))
        if esc is None or len(esc[1])!=8 or not 0<=now-esc[0]<=.15:
          cause='Missing/stale physical CAR0 0x220/DLC8'
      if cause is None and firmware_revision>=9 and not hud_echo_seen:
        cause='Waiting for first idle CAN0 0x3A0 TX echo (display startup observation window)'
      if cause is None and (not cs.canValid or cs.canTimeout or cs.vehicleSensorsInvalid or
                            cs.steerFaultTemporary or cs.steerFaultPermanent or
                            str(cs.gearShifter) != 'park' or not cs.brakePressed or cs.gasPressed or abs(cs.vEgo) > .01):
        cause = 'CarState does not confirm healthy P + brake + zero speed'
      if cause:
        if baseline is not None:
          raise RuntimeError(cause)
        continue
      if baseline is None:
        baseline = latest
        audit = ForwardAudit(expected_param,now,seconds,firmware_revision)
        host_audit = HostTxAudit(now,seconds,include_hud=firmware_revision>=9)
      audit_problem = audit.check(now) or host_audit.check(now)
      if audit_problem:
        raise RuntimeError(audit_problem)
      if audit.done(now) and host_audit.done(now):
        cause = None
        break
    else:
      raise RuntimeError(cause)
  except (RuntimeError, KeyboardInterrupt) as error:
    cause = str(error) or 'Interrupted'
  finally:
    report = {'result': 'STOP' if cause else 'PARKED_TOPOLOGY_PASS', 'reason': cause,
              'baseline': baseline, 'latest': latest, 'changes': records,
              'native_rejections': rejects[-30:], 'rejected_echoes': echoes[-30:],
              'ems316_copies': ems_copies, 'clu4f0_copies':clu_copies,
              'vsm164_copies':vsm_copies,'forwarding_firmware_revision':firmware_revision,
              'esc220_copies':esc220_copies,
              'cluster3a0_sources':{f'CAN{b}':{'count':window.counts[b,0x3A0],
                 'data':d.hex(),'dlc':len(d),'age_ms':round((time.monotonic()-t)*1000,1)}
                 for (b,a),(t,d) in window.last.items() if a==0x3A0},
              'reader_revision':3,'tx_loss_observations':tx_loss_observations,
              'forwarding_audit':audit.report() if audit is not None else None,
              'host_tx_audit':host_audit.report() if host_audit is not None else None,
              'physical_rx_counts': window.report(), 'can_tx_by_reader': 0,
              'physical_steering_response_validated': False,
              'last_frames': {f'{b}:0x{a:03X}': {'data': d.hex(), 'age_ms': round((time.monotonic()-t)*1000,1)}
                              for (b,a),(t,d) in window.last.items() if a in (0x316,0x4F0,0x329,0x4B0,0x250,0x248,0x508)}}
    path.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({'result': report['result'], 'reason': cause, 'changes': records,
                      'ems316_copies':ems_copies, 'clu4f0_copies':clu_copies,
                      'vsm164_copies':vsm_copies,'cluster3a0_sources':report['cluster3a0_sources'],
                      'esc220_copies':esc220_copies,
                      'host_tx_audit':host_audit.report() if host_audit else None,
                      'forwarding_audit':{k:v for k,v in audit.report().items() if k!='paths'} if audit else None}), flush=True)
    print('SAVED:', path, flush=True)
  if cause:
    raise RuntimeError(cause)
  return report


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--root', type=Path, default=Path('/data/openpilot'))
  parser.add_argument('--seconds', type=int, default=8, choices=range(3,61))
  parser.add_argument('--expected-param', type=int, default=4480, choices=(384,4480))
  args = parser.parse_args()
  observe(args.root.resolve(), args.seconds, args.expected_param)


if __name__ == '__main__':
  try:
    main()
  except (RuntimeError, OSError, ValueError) as e:
    print('ERROR:', e, file=sys.stderr)
    raise SystemExit(1)
