"""Unidentified passive sessions need raw HG proof for installation, not enable."""
from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

import activation as a
from bench_stack import synthetic_inputs
from migration_guard import MigrationGate
from tests.test_activation import FakeLive, schema_root, car_params


def physical_closed_relay_frames(sequence, **changes):
  out=[]
  for f in synthetic_inputs(sequence,gear=0,brake=True,speed_kph=0,camera=True,**changes):
    if f.address in MigrationGate.VEHICLE:
      out.extend(NS(address=f.address,dat=f.dat,src=bus) for bus in (0,2))
    elif f.address in (0x248,0x508):
      out.append(NS(address=f.address,dat=f.dat,src=1))
  return out


class UnidentifiedLive(FakeLive):
  def __init__(self,change=None,frame_change=None):
    super().__init__(change)
    self.cp.carFingerprint='MOCK'
    self.params.data['CarParams']=b'unidentified-passive'
    self.frame_change=frame_change
    # MOCK's synthetic CarState cannot establish real P/brake/MDPS evidence.
    self.values['carState']=NS(gearShifter='unknown',vEgo=12,brakePressed=False,
                               gasPressed=True,canValid=False,canTimeout=True)
    self.valid['carState']=False

  def drain_sock(self,*args,**kwargs):
    frames=physical_closed_relay_frames(self.n)
    if self.frame_change:
      frames=self.frame_change(self,frames)
    return [NS(valid=True,logMonoTime=int(self.now*1e9),can=frames)]


def run(root,live,allow=True):
  a.require_awake_readonly(root,live.params,messaging=live,car=live.car,
                          clock=lambda:live.now,allow_mock_upgrade=allow)


def test_mock_can_upgrade_only_with_live_raw_proof_and_no_parameter_changes(schema_root,capsys):
  live=UnidentifiedLive()
  before=deepcopy(live.params.data)
  run(schema_root,live)
  assert live.now >= 103
  assert live.params.data == before
  assert live.cp.carFingerprint == 'MOCK'
  assert 'MOCK_UPGRADE_RAW_CAN_PASS' in capsys.readouterr().out


def test_enable_still_rejects_mock_even_with_perfect_raw_evidence(schema_root):
  with pytest.raises(RuntimeError,match='found MOCK'):
    run(schema_root,UnidentifiedLive(),allow=False)


@pytest.mark.parametrize('changes',[{'passive':False},{'dashcamOnly':False},
                                  {'openpilotLongitudinalControl':True}])
def test_allow_mock_never_accepts_an_actuating_carparams(changes):
  cp=car_params();cp.carFingerprint='MOCK'
  for k,v in changes.items():setattr(cp,k,v)
  with pytest.raises(RuntimeError):a.check_car_params(cp,allow_mock_upgrade=True)


def test_allow_mock_rejects_other_vehicle_identity():
  cp=car_params();cp.carFingerprint='OTHER'
  with pytest.raises(RuntimeError):a.check_car_params(cp,allow_mock_upgrade=True)


@pytest.mark.parametrize('bus,address',[(0,0x250),(2,0x250),(0,0x4B0),(2,0x4B0),
                                      (0,0x2B0),(2,0x2B0),(1,0x248),(1,0x508)])
def test_missing_physical_evidence_reports_the_specific_port(schema_root,capsys,bus,address):
  live=UnidentifiedLive(frame_change=lambda _,frames:[f for f in frames if (f.src,f.address)!=(bus,address)])
  with pytest.raises(RuntimeError,match=f'Missing physical CAN{bus} 0x{address:03X}'):
    run(schema_root,live)
  assert 'MOCK_UPGRADE_RAW_CAN_BLOCKED' in capsys.readouterr().out


@pytest.mark.parametrize('fault',['checksum','counter','mdps_flags','sas_quality','motion','gear','brake','gas','dlc'])
def test_bad_raw_evidence_cannot_authorize_upgrade(schema_root,fault):
  def change(live,frames):
    addr={'checksum':0x250,'counter':0x250,'mdps_flags':0x250,'sas_quality':0x2B0,
          'motion':0x4B0,'gear':0x59B,'brake':0x430,'gas':0x329,'dlc':0x250}[fault]
    for f in frames:
      if f.src!=2 or f.address!=addr:continue
      d=bytearray(f.dat)
      if fault=='checksum':d[-1]^=1
      elif fault=='counter':d[2]=0;d[3]=sum(d[:3])&255
      elif fault=='mdps_flags':d[1]|=0x80;d[3]=sum(d[:3])&255
      elif fault=='sas_quality':
        d[3]=6;d[4]&=15
        check=0
        for v in d:check^=(v&15)^(v>>4)
        d[4]|=check<<4
      elif fault=='motion':d[0]=1
      elif fault=='gear':d[1]=5
      elif fault=='brake':d[5]=0
      elif fault=='gas':d[6]=1
      else:d=d[:-1]
      f.dat=bytes(d)
    return frames
  with pytest.raises(RuntimeError):run(schema_root,UnidentifiedLive(frame_change=change))


def test_transient_motion_followed_by_zero_in_same_batch_is_not_hidden(schema_root):
  def change(live,frames):
    if live.n==20:
      frames.insert(0,NS(address=0x4B0,src=0,dat=b'\x01'+bytes(7)))
    return frames
  with pytest.raises(RuntimeError,match='wheel speed is not zero'):
    run(schema_root,UnidentifiedLive(frame_change=change))


@pytest.mark.parametrize('failure',['fault','bus_error','tx','stale','enabled','cp_change','offroad'])
def test_independent_panda_and_session_guards_still_block_mock(schema_root,failure):
  def change(live):
    if live.n < 20:return
    ps=live.values['pandaStates'][0]
    if failure=='fault':ps.faults=['interruptRateCan3']
    elif failure=='bus_error':ps.canState1.totalErrorCnt+=1
    elif failure=='tx':ps.canState2.totalTxCnt+=1
    elif failure=='stale':live.logMonoTime['pandaStates']=1
    elif failure=='enabled':live.values['selfdriveState'].enabled=True
    elif failure=='cp_change':live.params.data['CarParams']=b'changed'
    else:live.params.data['OffroadMode']=True
  with pytest.raises(RuntimeError):run(schema_root,UnidentifiedLive(change))


def test_tx_echoes_cannot_satisfy_missing_mdps_receive(schema_root):
  def change(_,frames):
    for f in frames:
      if f.src==2 and f.address==0x250:f.src=130
    return frames
  with pytest.raises(RuntimeError,match='Missing physical CAN2 0x250'):
    run(schema_root,UnidentifiedLive(frame_change=change))


def test_independent_rolling_bits_do_not_require_identical_raw_packets():
  gate=MigrationGate()
  for f in physical_closed_relay_frames(1):
    if f.src==2 and f.address in (0x59B,0x4B0):
      d=bytearray(f.dat);d[-1]^=0x40;f.dat=bytes(d)
    gate.update(f.address,f.dat,f.src,100.)
  assert gate.reason(100.01) is None
