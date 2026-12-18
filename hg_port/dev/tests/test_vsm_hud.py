"""v039: actual native forwarding, display whitelist, host states and observer.

Recorded VSM payloads are distinguished from synthetic protocol stimuli.
No vehicle or CAN hardware is connected to these checks.
"""
import json
from pathlib import Path
import pytest
from bench_stack import NativeSafety, Stack, synthetic_inputs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai_hg.hg_controller import pack_request
from host_tx_audit import HostTxAudit
from tests.test_bus_topology import hardware_forward


def test_recorded_hg_vsm_and_esc220_bytes_reach_both_ports_unchanged(hardware_forward):
  s=hardware_forward
  evidence=json.loads((Path(__file__).resolve().parents[1]/'vsm-cluster-recorded-evidence.json').read_text())
  recorded=[bytes.fromhex(x[0]) for x in evidence['messages']['CAN0:0x164/DLC8']['examples']]
  for addr,payload in [(0x164,d) for d in recorded]+[(0x164,bytes.fromhex('123456789abcdef0')),(0x220,bytes.fromhex('123456789abcdef0'))]:
    p=s.packet(addr,payload,0);before=bytes(s.ffi.buffer(p))
    s.lib.hardware_forward_input(p)
    assert s.lib.forwarded_mask()==4 and bytes(s.ffi.buffer(p))==before
    for bus in (2,):
      assert bytes(s.lib.forwarded_byte(bus,i) for i in range(8))==payload
      assert s.lib.forwarded_bus(bus)==bus and s.lib.forwarded_checksum_ok(bus)


@pytest.mark.parametrize('bus',[0,1,2])
def test_host_vsm_injection_stays_blocked_and_only_car_source_forwards(bus):
  s=NativeSafety();s.lib.set_timer(3_000_000)
  for dlc in (4,8):
    assert not s.lib.safety_tx_hook(s.packet(0x164,bytes(dlc),bus))
  assert s.lib.safety_fwd_bus_mask(bus,0x164)==(4 if bus==0 else 0)
  assert s.lib.safety_fwd_bus_mask(bus,0x3A0)==0


@pytest.mark.parametrize('state,allowed',[(0,False),(1,True),(2,False),(3,False),(6,True),(7,False),(255,False)])
def test_native_hud_allows_only_fixed_states_and_green_requires_live_steering(state,allowed):
  s=NativeSafety();s.lib.set_timer(3_000_000)
  assert bool(s.lib.safety_tx_hook(s.packet(0x3A0,bytes([state])+bytes(7),0)))==allowed


@pytest.mark.parametrize('variant',['bus1','bus2','short','tail','extended','fd','startup'])
def test_native_hud_packet_boundaries(variant):
  s=NativeSafety();s.lib.set_timer(3_000_000)
  p=s.packet(0x3A0,b'\x01'+bytes(7),0)
  if variant.startswith('bus'):p.bus=int(variant[-1])
  if variant=='short':p.data_len_code=6
  if variant=='tail':p.data[7]=1
  if variant=='extended':p.extended=1
  if variant=='fd':p.fd=1
  if variant=='startup':s.lib.set_timer(1_000_000)
  assert not s.lib.safety_tx_hook(p)


def run_stack(park=False,external=False):
  s=Stack();rows=[]
  for i in range(440):
    inputs=synthetic_inputs(i,speed_kph=0 if park else 60,gear=0 if park else 5,
                           brake=park,button=(not park and i==5),driver=150 if 300<=i<340 else 0)
    if external and i==280:inputs.append(CanData(0x3A0,bytes(6),0))
    rows.append(s.tick(inputs,1_000_000_000+i*10_000_000,desired_curvature=.001))
  return s,rows


def test_real_controller_native_and_driver_pause_produce_all_three_hud_states():
  s,rows=run_stack()
  hud=[(r,f) for r in rows for f in r['frames'] if f['id']==0x3A0]
  assert hud and {bytes.fromhex(f['data'])[0] for r,f in hud}=={2,6}
  assert all(f['bus']==0 and bytes.fromhex(f['data'])[1:]==bytes(7) for r,f in hud)
  assert all(f['c_safety_accepted'] for r in rows for f in r['frames'])
  for r,f in hud:
    if bytes.fromhex(f['data'])[0]==2:
      assert r['controller']['armed'] and r['controller']['lateral_active'] and not r['controller']['driver_paused']
  times=[r['time_ns'] for r,f in hud]
  assert min(b-a for a,b in zip(times,times[1:]))>=50_000_000
  _,parked=run_stack(park=True)
  ph=[f for r in parked for f in r['frames'] if f['id']==0x3A0]
  assert ph and all(f['data']=='0100000000000000' and f['c_safety_accepted'] for f in ph)
  assert all(r['controller']['applied_counts']==0 for r in parked)


def test_esp32_detection_stops_host_display_and_native_refuses_competing_producer():
  s,rows=run_stack(external=True)
  assert any(f['id']==0x3A0 for r in rows[:280] for f in r['frames'])
  assert not any(f['id']==0x3A0 for r in rows[280:] for f in r['frames'])
  assert s.ci.CS.hg_hud_external_seen
  n=s.safety
  assert not n.lib.safety_tx_hook(n.packet(0x3A0,b'\x01'+bytes(7),0))


@pytest.mark.parametrize('omit',[None,'steering','hud'])
def test_parked_reader_audits_hud_and_steering_independently(omit):
  a=HostTxAudit(10,1,include_hud=True)
  for i in range(100):
    t=10+i*.01
    if omit!='steering':
      d=pack_request(bytes.fromhex('00040004'),0,False,i%16)
      a.feed_send(0x248,d,2,t);a.feed_can(0x248,d,130,t+.005)
    if i%5==0 and omit!='hud':
      d=b'\x01'+bytes(7)
      a.feed_send(0x3A0,d,0,t);a.feed_can(0x3A0,d,128,t+.005)
  assert a.done(11.101)==(omit is None)
  if omit is None:
    assert a.report()['expected']==a.report()['matched']==120
    assert a.report()['hud_expected']==a.report()['hud_matched']==20


def test_cluster_green_is_forbidden_in_parked_reader():
  a=HostTxAudit(0,1,include_hud=True)
  with pytest.raises(RuntimeError):a.feed_send(0x3A0,b'\x02'+bytes(7),0,.1)
