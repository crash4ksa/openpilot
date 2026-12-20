"""Real dispatcher, forwarding driver block, host controller and PID checks.

These are executable software checks; they do not prove the MDPS accepts EMS VS.
"""
import ast
import copy
from pathlib import Path
from types import SimpleNamespace

import pytest
from bench_stack import NativeSafety, Stack, synthetic_inputs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai_hg import fingerprint as discovery
from tests.test_bus_topology import hardware_forward
from live_check import differences

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('speed',[0,1,44,45,49,50,51,52,59,60,61,90,254,255])
def test_actual_f4_changes_only_ems_speed_on_mdps_destination(hardware_forward,speed):
  s = hardware_forward
  payload = bytes([5,0x22,0x80,0x0c,0x77,0x19,speed,0x7f])
  packet = s.packet(0x316,payload,0)
  before = bytes(s.ffi.buffer(packet))
  s.lib.hardware_forward_input(packet)
  assert s.lib.forwarded_mask() == 4
  assert bytes(s.ffi.buffer(packet)) == before
  for bus in (2,):
    expected = bytearray(payload)
    if bus == 2 and speed < 51:  # 0.3.14: floor 51 km/h (was 60)
      expected[6] = 51
    assert bytes(s.lib.forwarded_byte(bus,i) for i in range(8)) == bytes(expected)
    assert s.lib.forwarded_checksum_ok(bus)


@pytest.mark.parametrize('variant',['engine_off','invalid_rpm','ign_off','extended','short'])
def test_unknown_or_invalid_ems_is_not_rewritten(hardware_forward,variant):
  s=hardware_forward
  d=bytearray.fromhex('0500800c0019007f')
  if variant=='engine_off': d[2:4]=b'\0\0'
  if variant=='invalid_rpm': d[0]|=2
  if variant=='ign_off': d[0]&=254
  if variant=='short': d=d[:7]
  p=s.packet(0x316,d,0)
  if variant=='extended': p.extended=1
  s.lib.hardware_forward_input(p)
  for bus in (2,):
    assert bytes(s.lib.forwarded_byte(bus,i) for i in range(len(d)))==bytes(d)


def test_legacy_parameter_keeps_original_ems_and_50_kmh_gate(hardware_forward):
  s=hardware_forward
  s.lib.test_mode(35,384)
  d=bytes.fromhex('0500800c0019007f')
  s.lib.hardware_forward_input(s.packet(0x316,d,0))
  assert s.lib.forwarded_mask()==0
  for i in range(20):
    s.lib.set_timer(1_000_000+i*10_000)
    for f in synthetic_inputs(i,speed_kph=0,button=i==5):
      s.lib.safety_rx_hook(s.packet(f.address,f.dat,f.src))
    assert not s.lib.get_controls_allowed()


@pytest.mark.parametrize('bad_bus',[1,2,128,130])
def test_ems_wrong_bus_or_echo_never_satisfies_zero_speed_gate(bad_bus):
  s=Stack()
  for i in range(15):
    frames=[CanData(f.address,f.dat,bad_bus if f.address==0x316 else f.src)
            for f in synthetic_inputs(i,speed_kph=0,brake=True,button=i==5)]
    row=s.tick(frames,1_000_000_000+i*10_000_000,target_override=1.)
    assert not row['c_controls_allowed'] and not row['controller']['armed']
    assert row['controller']['applied_counts']==0


def test_stationary_d_with_brake_real_pid_outputs_bounded_torque():
  s=Stack()
  rows=[]
  for i in range(100):
    rows.append(s.tick(synthetic_inputs(i,speed_kph=0,brake=True,button=i==5),
                       1_000_000_000+i*10_000_000,desired_curvature=-.002))
  assert s.ci.CP.steerAtStandstill and s.ci.CS.out.standstill
  assert s.ci.CS.out.brakePressed and s.ci.CS.out.vEgo==0
  assert rows[-1]['c_controls_allowed'] and rows[-1]['controller']['armed']
  assert rows[-1]['controller']['applied_counts'] != 0
  assert all(abs(r['controller']['applied_counts'])<=384 for r in rows)
  assert all(f['c_safety_accepted'] for r in rows for f in r['frames'])


def test_stationary_p_and_reverse_never_arm():
  for gear in (0,7):
    s=Stack()
    for i in range(20):
      row=s.tick(synthetic_inputs(i,gear=gear,speed_kph=0,brake=True,button=i==5),
                 1_000_000_000+i*10_000_000,target_override=1.)
      assert not row['c_controls_allowed'] and row['controller']['applied_counts']==0


@pytest.mark.parametrize('condition',['missing','stale','engine_off','rpm_invalid','ign_off','invalid_speed','short'])
def test_loss_or_invalid_real_ems_cancels_zero_speed_request(condition):
  s=Stack()
  for i in range(30):
    frames=synthetic_inputs(i,speed_kph=0,brake=True,button=i==5)
    if i>=10:
      changed=[]
      for f in frames:
        if f.address==0x316:
          if condition in ('missing','stale'): continue
          d=bytearray(f.dat)
          if condition=='engine_off': d[2:4]=b'\0\0'
          elif condition=='rpm_invalid': d[0]|=2
          elif condition=='ign_off': d[0]&=254
          elif condition=='invalid_speed': d[6]=255
          elif condition=='short': d=d[:7]
          f=CanData(f.address,bytes(d),f.src)
        changed.append(f)
      frames=changed
    row=s.tick(frames,1_000_000_000+i*10_000_000,target_override=.5)
  assert not row['c_controls_allowed'] and not row['controller']['armed']
  assert row['controller']['applied_counts']==0


def cold_start_frames(**kw):
  return [f for f in synthetic_inputs(0,gear=0,brake=True,speed_kph=0,**kw) if f.address!=0x250]


def test_explicit_selected_parked_cold_start_without_mdps_feedback_can_identify(monkeypatch):
  frames=cold_start_frames()
  monkeypatch.setattr(discovery,'beta_selected',lambda:True)
  result=discovery.fingerprint_read_only(lambda **kw:[frames])
  assert result[0]=='HYUNDAI_AZERA_HG_LATERAL_BETA'
  assert 0x250 not in result[1][0] and 0x250 not in result[1][2]
  s=Stack()
  for i in range(20):
    live=[f for f in synthetic_inputs(i,speed_kph=0,brake=True,button=i==5) if f.address!=0x250]
    row=s.tick(live,1_000_000_000+i*10_000_000,target_override=1.)
    assert not row['c_controls_allowed'] and row['controller']['applied_counts']==0


@pytest.mark.parametrize('missing',[0x316,0x4B0,0x329,0x430,0x59B,0x050,0x690,0x2B0,0x4F0])
def test_cold_start_requires_each_independent_signature_message(monkeypatch,missing):
  monkeypatch.setattr(discovery,'beta_selected',lambda:True)
  frames=[f for f in cold_start_frames() if f.address!=missing]
  assert discovery.fingerprint_read_only(lambda **kw:[frames])[0]=='MOCK'


def test_cold_start_never_implicitly_selects_beta(monkeypatch):
  monkeypatch.setattr(discovery,'beta_selected',lambda:False)
  assert discovery.fingerprint_read_only(lambda **kw:[cold_start_frames()])[0]=='HYUNDAI_AZERA_HG_READ_ONLY'


def test_diagnostic_reports_each_counter_without_confusing_normal_traffic():
  original={'safetyTxBlocked':3,'safetyRxInvalid':0,'uptime':10,'safetyModel':'hyundaiHgExperimental',
            'safetyParam':384,'harnessStatus':'normal'}
  for b in range(3):
    original[f'CAN{b}']={k:0 for k in ('totalErrorCnt','totalRxLostCnt','totalTxLostCnt','canCoreResetCnt','totalRxCnt','totalTxCnt')}
  normal=copy.deepcopy(original);normal['uptime']=11;normal['CAN2']['totalRxCnt']=50;normal['CAN2']['totalTxCnt']=55
  assert differences(original,normal)==[]
  changed=copy.deepcopy(normal);changed['CAN1']['totalErrorCnt']=2;changed['safetyTxBlocked']=4
  result=differences(original,changed)
  assert {d['field'] for d in result}=={'CAN1.totalErrorCnt','safetyTxBlocked'}
  assert next(d for d in result if d['field']=='CAN1.totalErrorCnt')['delta']==2


@pytest.mark.parametrize('standstill_capability,longitudinal,removed',[(True,False,True),(False,False,False),(True,True,False)])
def test_actual_hg_events_branch_allows_stationary_brake_only_for_lateral_profile(standstill_capability,longitudinal,removed):
  tree=ast.parse((ROOT/'host/selfdrive/car/car_specific.py').read_text())
  cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='CarSpecificEvents')
  method=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='update')
  branch=next(n for n in ast.walk(method) if isinstance(n,ast.If) and
              isinstance(n.test,ast.Compare) and 'HYUNDAI_AZERA_HG_LATERAL_BETA' in ast.unparse(n.test))
  names=('wrongCarMode','wrongCruiseMode','gasPressedOverride','preEnableStandstill','belowEngageSpeed','belowSteerSpeed','speedTooHigh')
  event_names=SimpleNamespace(**{n:n for n in names})
  events={'preEnableStandstill','wrongCarMode','gasPressedOverride'}
  self=SimpleNamespace(CP=SimpleNamespace(openpilotLongitudinalControl=longitudinal,
        steerAtStandstill=standstill_capability,minEnableSpeed=0,minSteerSpeed=0),
        create_common_events=lambda *a,**kw:SimpleNamespace(remove=events.discard,add=events.add))
  # 0.4.1: the branch also reads CS.buttonEvents (mode announcement); none here.
  scope={'self':self,'CS':SimpleNamespace(vEgo=0,buttonEvents=[]),'CS_prev':None,'EventName':event_names,
         'ButtonType':SimpleNamespace(altButton2='altButton2')}
  exec(compile(ast.fix_missing_locations(ast.Module(body=branch.body,type_ignores=[])),'<actual HG events>','exec'),scope)
  assert ('preEnableStandstill' not in events)==removed
