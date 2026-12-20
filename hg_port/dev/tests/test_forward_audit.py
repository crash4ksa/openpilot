"""Passive forwarding evidence; production routing and actual reader loop.

No CAN transmitter or physical ECU is involved in these software checks.
"""
import shutil
from types import SimpleNamespace as NS, ModuleType
import sys
import json

import pytest
import bench_stack
from bench_stack import synthetic_inputs, NativeSafety
from opendbc.car.hyundai_hg.hg_controller import pack_request
from forward_audit import ForwardAudit
from live_check import blocking_changes
import live_check
import installer_core as core


@pytest.mark.parametrize('parameter,firmware_revision',[(4480,10),(20864,11)])
def test_all_standard_id_routes_match_actual_native_policy(parameter,firmware_revision,tmp_path,monkeypatch):
  # The pre-install reader runs against v0.3.7. Selecting parameter 384 in the
  # new firmware is not equivalent: v0.3.8 also isolates reverse EMS traffic.
  if firmware_revision == 10:
    source=bench_stack.ROOT
    shutil.copytree(source/'opendbc_repo',tmp_path/'opendbc_repo')
    for relative in ('opendbc_repo/opendbc/safety/safety.h',
                     'opendbc_repo/opendbc/safety/modes/hyundai_hg.h'):
      shutil.copyfile(source/'previous_payload'/relative,tmp_path/relative)
    monkeypatch.setattr(bench_stack,'ROOT',tmp_path)
  s=NativeSafety();s.lib.select_hg_for_host_test(parameter)
  audit=ForwardAudit(parameter,0,1,firmware_revision)
  for address in range(0x800):
    for bus in range(3):
      assert sum(1<<d for d in audit.destinations(bus,address)) == s.lib.safety_fwd_bus_mask(bus,address)


def feed_packet(audit,bus,address,data,stamp,drop_dest=None,wrong_dest=None):
  audit.feed(address,data,bus,stamp)
  for dest in audit.destinations(bus,address):
    if dest != drop_dest:
      payload = audit.copied_data(address,data,bus,dest)
      if dest == wrong_dest:
        payload = bytes([payload[0]^1])+payload[1:]
      audit.feed(address,payload,128+dest,stamp+.001)


def all_paths(audit,stamp=.1):
  for bus,address,data in [(0,0x316,bytes.fromhex('0500800c0019007f')),
                            (2,0x250,bytes.fromhex('00040004')),
                            (1,0x508,bytes.fromhex('0400600000'))]:
    feed_packet(audit,bus,address,data,stamp)


def test_all_paths_with_exact_acks_pass():
  a=ForwardAudit(384,0,1);all_paths(a)
  assert a.check(.5) is None and a.done(1.101)
  assert a.report()['expected']==a.report()['matched']==6


@pytest.mark.parametrize('bus,address,data,destination',[
  (0,0x316,bytes.fromhex('0500800c0019007f'),1),
  (0,0x316,bytes.fromhex('0500800c0019007f'),2),
  (2,0x250,bytes.fromhex('00040004'),0),
  (1,0x508,bytes.fromhex('0400600000'),2)])
def test_missing_echo_blocks_even_with_no_hardware_error_counters(bus,address,data,destination):
  a=ForwardAudit(384,0,1)
  feed_packet(a,bus,address,data,.1,drop_dest=destination)
  assert 'No TX echo' in a.check(.201)
  assert a.report()['missing_echoes'][0]['destination']==destination
  assert not a.done(1.2)


def test_wrong_data_and_wrong_bus_do_not_count_as_success():
  a=ForwardAudit(384,0,1)
  a.feed(0x316,bytes.fromhex('0500800c0019007f'),0,.1)
  a.feed(0x316,bytes.fromhex('0500800c0019007f'),128,.101)
  a.feed(0x316,bytes.fromhex('0500800c00193c7f'),130,.101)
  assert 'No TX echo' in a.check(.201)


def test_echo_of_modified_speed_is_required_only_in_new_profile():
  for param in (384,4480):
    a=ForwardAudit(param,0,1)
    all_paths(a)
    assert a.done(1.2)
    assert a.copied_data(0x316,bytes.fromhex('0500800c0019007f'),0,2)[6] == (60 if param==4480 else 0)


def test_one_echo_cannot_acknowledge_two_identical_frames():
  a=ForwardAudit(384,0,1);d=bytes.fromhex('00040004')
  a.feed(0x250,d,2,.1);a.feed(0x250,d,2,.11)
  a.feed(0x250,d,128,.12);a.feed(0x250,d,129,.12)
  assert a.report()['matched']==2 and a.report()['pending']==2
  assert a.check(.211)


def test_echo_before_rx_in_same_batch_can_match_but_older_echo_cannot():
  a=ForwardAudit(384,0,1);d=bytes.fromhex('00040004')
  a.feed(0x250,d,128,.1);a.feed(0x250,d,129,.1);a.feed(0x250,d,2,.1)
  assert a.report()['matched']==2
  a.feed(0x250,d,128,.2);a.feed(0x250,d,129,.2);a.feed(0x250,d,2,.21)
  assert a.report()['matched']==2 and a.check(.311)


def test_late_ack_does_not_hide_expired_frame():
  a=ForwardAudit(384,0,1);d=bytes.fromhex('00040004')
  a.feed(0x250,d,2,.1)
  a.feed(0x250,d,128,.201);a.feed(0x250,d,129,.201)
  assert a.check(.202)


def test_no_data_or_partial_paths_cannot_pass():
  a=ForwardAudit(384,0,1)
  assert not a.done(1.2)
  feed_packet(a,0,0x316,bytes.fromhex('0500800c0019007f'),.1)
  assert not a.done(1.2)


def test_old_pre_subscription_echo_is_not_used():
  a=ForwardAudit(384,1,1);d=bytes.fromhex('00040004')
  a.feed(0x250,d,128,.99);a.feed(0x250,d,129,.99);a.feed(0x250,d,2,1.01)
  assert a.check(1.111)


def test_positive_can2_aggregate_is_observational_only_with_added_host_audit():
  user_changes=[{'field':'CAN0.totalTxLostCnt','before':2429,'after':2430,'delta':1},
                {'field':'CAN1.totalTxLostCnt','before':140,'after':142,'delta':2}]
  assert blocking_changes(user_changes)==[]
  can2={'field':'CAN2.totalTxLostCnt','before':253,'after':255,'delta':2}
  assert blocking_changes([can2])==[can2]
  assert blocking_changes(user_changes+[can2],include_host_tx=True)==[]
  for field in ('CAN2.totalTxLostCnt','CAN0.totalErrorCnt','CAN1.totalRxLostCnt',
                'CAN0.canCoreResetCnt','safetyTxBlocked','safetyRxInvalid','uptime'):
    event={'field':field,'before':10,'after':11,'delta':1}
    assert blocking_changes([event])==[event]
    if field!='CAN2.totalTxLostCnt':
      assert blocking_changes([event],include_host_tx=True)==[event]
  reset={'field':'CAN0.totalTxLostCnt','before':2,'after':0,'delta':-2}
  assert blocking_changes([reset])==[reset]
  assert blocking_changes([reset],include_host_tx=True)==[reset]


@pytest.mark.parametrize('failure',[None,'missing_echo','physical_error','blocked_tx','counter_reset',
                                   'sensor_fault','motion','host_missing_echo','host_wrong_echo',
                                   'host_active','host_nonzero','host_bad_checksum','host_wrong_bus',
                                   'host_missing_stream','host_stalled_stream','rejected_echo',
                                   'esp32','missing_vsm','missing_esc220'])
@pytest.mark.parametrize('firmware_revision',[10,11])
def test_actual_reader_loop_counts_user_aggregate_delta_and_requires_delivery(tmp_path,monkeypatch,failure,firmware_revision):
  # Explicit time/messaging substitutes run the real live_check.observe loop.
  parameter=20864 if firmware_revision==11 else 4480
  clock=NS(now=100.,iteration=0)
  monkeypatch.setattr(live_check.time,'monotonic',lambda:clock.now)
  cs=NS(canValid=True,canTimeout=False,vehicleSensorsInvalid=False,steerFaultTemporary=False,
        steerFaultPermanent=False,gearShifter='park',brakePressed=True,gasPressed=False,vEgo=0.)
  ps=NS(uptime=100,safetyParam=parameter,safetyTxBlocked=0,safetyRxInvalid=0,
        controlsAllowed=False,heartbeatLost=False,powerSaveEnabled=False,safetyRxChecksInvalid=False,
        pandaType='dos',safetyModel='hyundaiHgExperimental',faultStatus='none',harnessStatus='normal',faults=[])
  for b in range(3):
    setattr(ps,f'canState{b}',NS(totalErrorCnt=0,totalRxLostCnt=0,totalTxLostCnt=542 if b==0 else 140 if b==1 else 253,
       canCoreResetCnt=0,totalRxCnt=100,totalTxCnt=100,receiveErrorCnt=0,transmitErrorCnt=0,
       canSpeed=500,busOff=False,errorPassive=False,errorWarning=False,lastError='noError'))
  state={'pandaStates':[ps],'carState':cs,'selfdriveState':NS(enabled=False)}
  class SM:
    def __init__(self,services):
      self.services=services;self.seen={s:True for s in services};self.alive=dict(self.seen);self.valid=dict(self.seen)
      self.logMonoTime={s:int(clock.now*1e9) for s in services}
    def update(self,timeout):
      clock.now+=.01;clock.iteration+=1
      self.logMonoTime={s:int(clock.now*1e9) for s in self.services}
      ps.uptime=int(clock.now)
      if clock.iteration==5:
        ps.canState0.totalTxLostCnt+=4;ps.canState1.totalTxLostCnt+=2
        if failure=='physical_error':ps.canState0.totalErrorCnt+=1
        if failure=='blocked_tx':ps.safetyTxBlocked+=1
        if failure=='counter_reset':ps.canState2.totalTxLostCnt=0
        if failure=='sensor_fault':cs.steerFaultTemporary=True
        if failure=='motion':cs.vEgo=1.
      if clock.iteration==6:
        ps.canState0.totalTxLostCnt+=5;ps.canState2.totalTxLostCnt+=2
    def __getitem__(self,key):return state[key]
  route=ForwardAudit(parameter,0,1000,firmware_revision)
  def drain(sock,**kwargs):
    if sock=='logMessage':return []
    host=pack_request(bytes.fromhex('00040004'),0,False,clock.iteration%16)
    if sock=='sendcan':
      if failure=='host_missing_stream' or (failure=='host_stalled_stream' and clock.iteration>=5):return []
      bus=2
      if clock.iteration>=5:
        if failure=='host_active':host=pack_request(bytes.fromhex('00040004'),0,True,clock.iteration%16)
        if failure=='host_nonzero':host=bytes.fromhex('01040005')
        if failure=='host_bad_checksum':host=host[:3]+bytes([host[3]^1])
        if failure=='host_wrong_bus':bus=0
      sent=[NS(address=0x248,dat=host,src=bus)]
      if firmware_revision>=9 and (clock.iteration==1 or clock.iteration%5==0):
        sent.append(NS(address=0x3A0,dat=b'\x01'+bytes(7),src=0))
      return [NS(valid=True,sendcan=sent,logMonoTime=int((clock.now-.005)*1e9))]
    frames=synthetic_inputs(clock.iteration,gear=0,brake=True,speed_kph=0,camera=firmware_revision<11)
    out=[]
    for f in frames:
      if failure=='missing_vsm' and f.address==0x164:continue
      if failure=='missing_esc220' and f.address==0x220:continue
      out.append(NS(address=f.address,dat=f.dat,src=f.src))
      for dest in route.destinations(f.src,f.address):
        if failure=='missing_echo' and f.address==0x316 and dest==2 and clock.iteration>=5:continue
        out.append(NS(address=f.address,dat=route.copied_data(f.address,f.dat,f.src,dest),src=dest+128))
    if failure!='host_missing_echo' or clock.iteration<5:
      if failure=='host_wrong_echo' and clock.iteration>=5:
        host=pack_request(bytes.fromhex('00040004'),0,False,(clock.iteration+1)%16)
      out.append(NS(address=0x248,dat=host,src=194 if failure=='rejected_echo' and clock.iteration>=5 else 130))
    if firmware_revision>=9 and (clock.iteration==1 or clock.iteration%5==0):
      out.append(NS(address=0x3A0,dat=b'\x01'+bytes(7),src=128))
    if failure=='esp32' and clock.iteration>=5:
      out.append(NS(address=0x3A0,dat=bytes(6),src=0))
    return [NS(valid=True,can=out,logMonoTime=int(clock.now*1e9))]
  messaging=ModuleType('cereal.messaging')
  messaging.SubMaster=SM;messaging.sub_sock=lambda name,**kw:name;messaging.drain_sock=drain
  cp=NS(carFingerprint='HYUNDAI_AZERA_HG_LATERAL_BETA',passive=False,dashcamOnly=False,
        openpilotLongitudinalControl=False,safetyConfigs=[NS(safetyModel='hyundaiHgExperimental',safetyParam=parameter)])
  from contextlib import nullcontext
  cereal=ModuleType('cereal');cereal.car=NS(CarParams=NS(from_bytes=lambda _:nullcontext(cp)))
  cereal.messaging=messaging
  monkeypatch.setitem(sys.modules,'cereal',cereal);monkeypatch.setitem(sys.modules,'cereal.messaging',messaging)
  monkeypatch.setattr(core,'device_params',lambda _:NS(get_bool=lambda _:False,get=lambda _:b'cp'))
  root=tmp_path/'openpilot';root.mkdir()
  if failure:
    with pytest.raises(RuntimeError):live_check.observe(root,seconds=3,expected_param=parameter,firmware_revision=firmware_revision)
  else:
    report=live_check.observe(root,seconds=3,expected_param=parameter,firmware_revision=firmware_revision)
    assert report['result']=='PARKED_TOPOLOGY_PASS'
    assert len(report['tx_loss_observations'])==4
    assert report['forwarding_audit']['expected']==report['forwarding_audit']['matched']>100
    assert report['host_tx_audit']['expected']==report['host_tx_audit']['matched']>100
  saved=list((tmp_path/'azera-hg-beta-state/logs').glob('HG_BUS_DETAIL_*.json'))
  assert len(saved)==1 and json.loads(saved[0].read_text())['can_tx_by_reader']==0
