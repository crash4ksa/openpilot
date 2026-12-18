#!/usr/bin/env python3
"""Read existing device/CAN streams; never open Panda or publish CAN."""
import argparse
import json
from pathlib import Path
import sys
import time

PACKAGE=Path(__file__).resolve().parent

def require(ok,message):
  if not ok: raise RuntimeError(message)

def panda_ok(ps, allow_hg=False):
  require(str(ps.pandaType)=='dos','Expected one DOS/F4 Panda; H7/comma 3X is not supported')
  require(not ps.controlsAllowed and not ps.heartbeatLost,'Panda controls/heartbeat is not inactive and healthy')
  require(not ps.faults and str(ps.faultStatus)=='none','Panda reports faults: '+','.join(str(f) for f in ps.faults))
  modes=('silent','noOutput','elm327')+ (('hyundaiHgExperimental',) if allow_hg else ())
  require(str(ps.safetyModel) in modes,'Use an inactive read-only session before installation/selection')
  for bus in (0,2):
    c=getattr(ps,'canState'+str(bus))
    require(not(c.busOff or c.errorPassive or c.errorWarning or c.receiveErrorCnt or c.transmitErrorCnt),'Active CAN'+str(bus)+' error')

def parked(frames, now, enable=False):
  deadlines={0x4B0:.15,0x329:.2,0x430:.2,0x59B:.35}
  for address,age in deadlines.items():
    value=frames.get((0,address))
    if not value or len(value[1])!=8 or not 0<=now-value[0]<=age: return False
  data={a:frames[0,a][1] for a in deadlines}
  if any(int.from_bytes(data[0x4B0][i:i+2],'little')&16383 for i in (0,2,4,6)): return False
  if data[0x59B][1]!=0 or data[0x329][4]&3!=2 or data[0x329][6]!=0 or not data[0x430][5]&64: return False
  if enable:
    for address,length,age in ((0x316,8,.15),(0x4F0,8,.15),(0x050,4,.65),(0x690,8,.35)):
      v=frames.get((0,address))
      if not v or len(v[1])!=length or not 0<=now-v[0]<=age:return False
    ems=frames[0,0x316][1]
    if ems[0]&3!=1 or ems[6]==255 or int.from_bytes(ems[2:4],'little')==0:return False
    clu=frames[0,0x4F0][1]
    if (int.from_bytes(clu[:3],'little')>>8)&511==511:return False
    if frames[0,0x050][1][3]&16:return False
    angle_ok=False
    for bus in (0,2):
      v=frames.get((bus,0x2B0))
      if v and len(v[1])==5 and 0<=now-v[0]<=.15 and v[1][3]==7:
        checksum=0
        for b in v[1]:checksum^=(b&15)^(b>>4)
        angle_ok |= checksum==0
    if not angle_ok:return False
  return True

def main():
  parser=argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--root',type=Path,required=True)
  parser.add_argument('--action',choices=('install','enable','rollback','signature','hold-updates'),required=True)
  args=parser.parse_args();root=args.root.resolve()
  # Separate process: do not mix schemas from the old and restored release.
  sys.path[:0]=[str(root),str(root.parent),str(root/'opendbc_repo')]
  from openpilot.common.params import Params
  p=Params('/data/params')
  if args.action=='hold-updates':
    state=Path('/data/azera-hg-recovery-state')
    from restore import save
    f=state/'update-settings.json'
    if not f.exists():save(f,{'previous_DisableUpdates':p.get_bool('DisableUpdates')})
    p.put_bool('DisableUpdates',True)
    return
  require(not p.get_bool('JoystickDebugMode'),'Turn JoystickDebugMode OFF first')
  if args.action in ('enable','signature'):
    require(p.get('PandaSignatures')==(root/'panda/board/obj/panda.bin.signed').read_bytes()[-128:],
            'Panda firmware signature does not match. Reboot after installation first.')
    if args.action=='signature':print('LOADED_F4_SIGNATURE_OK');return
    require(p.get_bool('OpenpilotEnabledToggle'),'Enable openpilot in settings first')
    require(not p.get_bool('OffroadMode') and p.get_bool('IsOnroad'),'Turn OffroadMode OFF; wait for ignition-on dashcam mode')
    from cereal import car
    raw=p.get('CarParams');require(bool(raw),'Wait for passive identification')
    with car.CarParams.from_bytes(raw) as cp:
      require(cp.carFingerprint=='HYUNDAI_AZERA_HG_READ_ONLY' and cp.passive and cp.dashcamOnly,
              'Expected camera-independent HG read-only identification')
      require(len(cp.safetyConfigs)==1 and str(cp.safetyConfigs[0].safetyModel)=='noOutput','Unexpected CarParams safety')
  import cereal.messaging as messaging
  sm=messaging.SubMaster(['pandaStates','selfdriveState'])
  can=messaging.sub_sock('can',conflate=False)
  frames={};stable=None;baseline=None;last_uptime=None
  print('PARKED CHECK: P + brake, LKAS released. Existing streams only; no CAN TX.',flush=True)
  deadline=time.monotonic()+10
  while time.monotonic()<deadline:
    sm.update(100)
    for msg in messaging.drain_sock(can,wait_for_one=False):
      if msg.valid:
        for f in msg.can:
          if f.src in (0,2):frames[f.src,f.address]=(msg.logMonoTime/1e9,bytes(f.dat))
    now=time.monotonic()
    fresh=sm.alive['pandaStates'] and sm.valid['pandaStates'] and 0<=now-sm.logMonoTime['pandaStates']/1e9<1.5
    if not fresh:stable=None;continue
    require(len(sm['pandaStates'])==1,'Exactly one Panda is required')
    ps=sm['pandaStates'][0];panda_ok(ps,allow_hg=args.action=='rollback')
    require(last_uptime is None or ps.uptime>=last_uptime,'Panda restarted during the health window')
    last_uptime=ps.uptime
    if p.get_bool('IsOnroad'):
      require(sm.alive['selfdriveState'] and sm.valid['selfdriveState'] and
              0<=now-sm.logMonoTime['selfdriveState']/1e9<.5 and not sm['selfdriveState'].enabled,
              'Selfdrive must be fresh and disabled')
    if ps.ignitionLine or ps.ignitionCan:
      if not parked(frames,now,enable=args.action=='enable'): stable=None;continue
    else:
      require(args.action!='enable' and p.get_bool('IsOffroad') and not p.get_bool('IsOnroad'),
              'Expected a confirmed offroad session')
    counters=tuple(int(getattr(ps,'canState'+str(b)).totalErrorCnt) for b in (0,2))
    if stable is None:stable=now;baseline=counters
    require(counters==baseline,'New CAN errors during the health window')
    if now-stable>=2:
      print('PARKED_HEALTH_OK; CAN1/stock camera and pre-bootstrap 0x250 are not activation prerequisites.')
      return
  raise RuntimeError('Fresh stationary P + both brake signals and healthy DOS state were not confirmed')

if __name__=='__main__':
  try:main()
  except (RuntimeError,OSError,ValueError) as e:
    print('ERROR:',e,file=sys.stderr);sys.exit(1)
