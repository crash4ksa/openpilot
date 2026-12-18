#!/usr/bin/env python3
"""Observe the installed v0.3.8 three-port topology while parked. No CAN TX."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import time

import activation
import install
import installer_core as core


class TopologyWindow:
  REQUIRED = {(0,0x4B0):8, (0,0x329):8, (0,0x59B):8, (0,0x430):8,
              (0,0x050):4, (0,0x690):8, (2,0x250):4, (1,0x248):4, (1,0x508):5}

  def __init__(self, camera_required=True):
    self.camera_required = camera_required
    self.required = dict(self.REQUIRED)
    if not camera_required:
      self.required.pop((1,0x248))
      self.required.pop((1,0x508))
      self.required.update({(0,0x316):8,(0,0x4F0):8})
    self.last = {}
    self.counts = Counter()
    self.park = activation.ParkGate()

  def feed(self,address,data,bus,stamp):
    if bus in (0,1,2):
      self.last[bus,address] = (stamp,bytes(data))
      self.counts[bus,address] += 1
      self.park.update(address,data,bus,stamp)

  def reason(self,now):
    reason = self.park.reason(now)
    if reason:
      return reason
    for key,length in self.required.items():
      stamp,data = self.last.get(key,(-1,b''))
      deadline = .7 if key[1]==0x050 else .35 if key[1] in (0x59B,0x690,0x508) else .15
      if len(data)!=length or not 0 <= now-stamp <= deadline:
        return f'Missing/stale/invalid physical CAN{key[0]} 0x{key[1]:03X}'
    for bus,address in ((0,0x250),(2,0x4B0),(2,0x316),(0,0x248),(2,0x248),(1,0x250),(1,0x4B0)):
      if (bus,address) in self.last:
        return f'Unexpected physical CAN{bus} 0x{address:03X}: check isolation/wiring; TX echoes are excluded'
    angles = [bus for bus in (0,2) if (bus,0x2B0) in self.last and
              0 <= now-self.last[bus,0x2B0][0] <= .15 and len(self.last[bus,0x2B0][1])==5]
    if len(angles)!=1:
      return f'Expected one live SAS source, found {angles}'
    data = self.last[2,0x250][1]
    if data[1]&0xD8 or abs((int.from_bytes(data[:2],'little')&0x7ff)-1024)>=1000:
      return 'MDPS status/driver-torque signal is invalid'
    return None

  def report(self):
    return {str(bus):{f'0x{addr:03X}':count for (b,addr),count in sorted(self.counts.items()) if b==bus}
            for bus in (0,1,2)}


def main():
  p=argparse.ArgumentParser(description=__doc__)
  p.add_argument('--root',type=Path,default=Path('/data/openpilot'))
  p.add_argument('--seconds',type=int,default=8)
  args=p.parse_args()
  if not 5<=args.seconds<=30:
    raise RuntimeError('--seconds must be 5..30')
  root=args.root.resolve()
  state_dir=root.parent/'azera-hg-beta-state'
  core.require_installed(root,state_dir)
  install.require_loaded_firmware(root,core.manifest())
  sys.path[:0]=[str(root),str(root.parent)]
  from cereal import car
  import cereal.messaging as messaging
  params=core.device_params(root)
  raw=params.get('CarParams')
  if not raw:
    raise RuntimeError('Wait for vehicle identification')
  with car.CarParams.from_bytes(raw) as cp:
    if cp.carFingerprint!='HYUNDAI_AZERA_HG_LATERAL_BETA' or cp.dashcamOnly or cp.passive:
      raise RuntimeError('Enable v0.3.8 and reboot first; this check needs the open-relay beta session')
  if params.get_bool('JoystickDebugMode'):
    raise RuntimeError('JoystickDebugMode must remain OFF')
  sm=messaging.SubMaster(['pandaStates','carState','selfdriveState'])
  sock=messaging.sub_sock('can',conflate=False)
  window=TopologyWindow()
  start=time.monotonic()
  baseline=None
  good_since=None
  reason='Waiting for fresh data'
  print('PARKED TOPOLOGY CHECK: P + brake, no LKAS press. This reader sends no CAN.',flush=True)
  while time.monotonic()-start < args.seconds+5:
    sm.update(50)
    for msg in messaging.drain_sock(sock,wait_for_one=False):
      if msg.valid:
        for f in msg.can:
          window.feed(f.address,f.dat,f.src,msg.logMonoTime/1e9)
    now=time.monotonic()
    fresh=all(sm.alive[s] and sm.valid[s] and 0<=now-sm.logMonoTime[s]/1e9<=1.5 for s in sm.services)
    if not fresh:
      if baseline is not None:
        raise RuntimeError('Subscribed state became stale/invalid')
      continue
    if len(sm['pandaStates'])!=1:
      raise RuntimeError('Expected one DOS Panda')
    ps=sm['pandaStates'][0]
    cs=sm['carState']
    if str(ps.pandaType)!='dos' or (str(ps.safetyModel),int(ps.safetyParam))!=('hyundaiHgExperimental',384):
      raise RuntimeError('Expected the v0.3.8 HG safety mode after --enable + reboot')
    if ps.faults or str(ps.faultStatus)!='none' or ps.heartbeatLost or ps.powerSaveEnabled:
      raise RuntimeError('Panda fault/heartbeat/power-save state is unhealthy')
    if ps.controlsAllowed or sm['selfdriveState'].enabled:
      raise RuntimeError('Controls must remain inactive during this parked check')
    health=[]
    for bus in (0,1,2):
      h=getattr(ps,f'canState{bus}')
      if h.busOff or h.errorPassive or h.errorWarning or h.receiveErrorCnt or h.transmitErrorCnt or h.canSpeed!=500:
        raise RuntimeError(f'Active CAN{bus} error/bit-rate mismatch')
      health.append((int(h.totalErrorCnt),int(h.totalRxLostCnt),int(h.totalTxLostCnt),int(h.canCoreResetCnt)))
    counters=(int(ps.safetyTxBlocked),int(ps.safetyRxInvalid),health)
    reason=window.reason(now)
    if reason is None and (not cs.canValid or cs.canTimeout or cs.vehicleSensorsInvalid or
                           cs.steerFaultTemporary or cs.steerFaultPermanent or ps.safetyRxChecksInvalid):
      reason='Car/Panda receive validation is not yet healthy'
    if baseline is None:
      if reason:
        continue
      baseline=counters
      good_since=now
      initial_uptime=int(ps.uptime)
    elif counters!=baseline or int(ps.uptime)<initial_uptime:
      raise RuntimeError('A new bus error, rejected TX/RX, or Panda restart occurred')
    elif reason:
      raise RuntimeError(reason)
    if now-good_since>=args.seconds:
      result={'result':'PARKED_TOPOLOGY_PASS','car_bus':0,'camera_bus':1,'mdps_bus':2,
              'safety':str(ps.safetyModel),'safety_param':int(ps.safetyParam),
              'angle_sources':[b for b in (0,2) if (b,0x2B0) in window.last],
              'physical_rx_counts':window.report(),'can_tx_by_reader':0,
              'steering_response_validated':False}
      logdir=state_dir/'logs';logdir.mkdir(parents=True,exist_ok=True)
      path=logdir/('HG_CAN2_TOPOLOGY_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')+'.json')
      path.write_text(json.dumps(result,indent=2)+'\n')
      print(json.dumps(result),flush=True)
      print('SAVED:',path)
      return
  raise RuntimeError('Topology check did not complete: '+str(reason)+'; observed='+json.dumps(window.report()))


if __name__=='__main__':
  try:
    main()
  except (RuntimeError,OSError,ValueError) as error:
    print('ERROR:',error,file=sys.stderr)
    sys.exit(1)
