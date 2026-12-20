"""Camera-independent startup and permanent private speed floors.

Runs production Python, native C safety, and the actual F4 RX forwarding block.
No vehicle hardware or MDPS acceptance simulation is involved.
"""
import pytest
from bench_stack import Stack, NativeSafety, synthetic_inputs
from opendbc.car import Bus
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai_hg import fingerprint as fp
from opendbc.car.hyundai_hg.hg_controller import NEUTRAL_TEMPLATE, pack_request
from tests.test_bus_topology import hardware_forward
from forward_audit import ForwardAudit


def request(data):
  raw=int.from_bytes(data[:3],'little')
  return (raw&2047)-1024, bool(raw&4096), (raw>>14)&15


@pytest.mark.parametrize('selected',[False,True])
@pytest.mark.parametrize('speed,gear,brake',[(0,0,True),(0,5,True),(60,5,False)])
def test_identity_needs_none_of_three_removed_ids(monkeypatch,selected,speed,gear,brake):
  frames=[f for f in synthetic_inputs(0,speed_kph=speed,gear=gear,brake=brake) if f.address!=0x250]
  assert not any(f.address in (0x248,0x508,0x250) for f in frames)
  monkeypatch.setattr(fp,'beta_selected',lambda:selected)
  result=fp.fingerprint_read_only(lambda **kwargs:[frames])
  assert result[0]==('HYUNDAI_AZERA_HG_LATERAL_BETA' if selected else 'HYUNDAI_AZERA_HG_READ_ONLY')


def test_zero_bootstrap_without_feedback_then_requires_a_new_button_press():
  s=Stack()
  assert Bus.cam not in s.ci.can_parsers
  zeros=[]
  for i in range(100):
    frames=synthetic_inputs(i,speed_kph=0,gear=5,brake=True,button=i in (5,60))
    if i<40:
      frames=[f for f in frames if f.address!=0x250]
    row=s.tick(frames,1_000_000_000+i*10_000_000,target_override=.2)
    assert all(f['c_safety_accepted'] for f in row['frames'])
    if i<60:
      assert not row['controller']['armed'] and not row['c_controls_allowed']
      for f in row['frames']:
        if f['id']==0x248:
          torque,active,count=request(bytes.fromhex(f['data']))
          assert torque==0 and not active
          zeros.append(count)
    if i<40:
      # dual 0.4.0: 0x250 no longer gates canValid (0x250 and 0x392 each come
      # only after their protocol); the controller alone refuses to arm.
      assert not s.ci.CS.hg.lkas.ready(1_000_000+i*10_000)
  assert len(zeros)>=55 and zeros[0]==0
  assert all((b-a)&15==1 for a,b in zip(zeros,zeros[1:]))
  assert row['controller']['armed'] and row['controller']['applied_counts']>0


@pytest.mark.parametrize('removed',[0x316,0x4F0,0x4B0,0x329,0x430,0x59B,0x690,0x050,0x2B0])
def test_missing_independent_input_cannot_start_bootstrap(removed):
  s=Stack()
  for i in range(15):
    frames=[f for f in synthetic_inputs(i,button=i==5) if f.address not in (removed,0x250)]
    row=s.tick(frames,1_000_000_000+i*10_000_000,target_override=1.)
    assert not any(f['id']==0x248 for f in row['frames'])
    assert not row['controller']['armed'] and not row['c_controls_allowed']


def test_camera_noise_or_absence_cannot_change_commands():
  clean,noisy=Stack(),Stack()
  for i in range(40):
    frames=synthetic_inputs(i,speed_kph=0,button=i==5)
    a=clean.tick(frames,1_000_000_000+i*10_000_000,target_override=.1)
    noise=[CanData(0x248,bytes.fromhex('ffffffff'),1),CanData(0x508,bytes(5),1),
           CanData(0x250,bytes(4),1),CanData(0x2B0,bytes(5),1)]
    b=noisy.tick(frames+noise,1_000_000_000+i*10_000_000,target_override=.1)
    assert a['frames']==b['frames']
    assert a['controller']['armed']==b['controller']['armed']


@pytest.mark.parametrize('problem',['missing','checksum','fault','wrong_bus','tx_echo'])
def test_bootstrap_never_authorizes_steering_from_bad_mdps(problem):
  s=Stack()
  for i in range(30):
    frames=synthetic_inputs(i,speed_kph=0,button=i in (5,15),mdps_fault=problem=='fault')
    updated=[]
    for f in frames:
      if f.address==0x250:
        if problem=='missing':continue
        if problem=='checksum':f=CanData(f.address,f.dat[:3]+bytes([f.dat[3]^1]),f.src)
        if problem in ('wrong_bus','tx_echo'):f=CanData(f.address,f.dat,1 if problem=='wrong_bus' else 130)
      updated.append(f)
    row=s.tick(updated,1_000_000_000+i*10_000_000,target_override=1.)
    assert not row['controller']['armed'] and not row['c_controls_allowed']
    for f in row['frames']:
      if f['id']==0x248:
        assert request(bytes.fromhex(f['data']))[:2]==(0,False)


@pytest.mark.parametrize('problem',['missing','stale','counter_repeat','counter_jump','unavailable','wrong_bus','dlc'])
def test_clu_loss_or_corruption_cancels_existing_request(problem):
  s=Stack()
  last=None
  # 0.3.17: steering starts 300 ms after arming at low speed (arm settle), so the
  # CLU problem starts at frame 50 instead of 20.
  for i in range(90):
    frames=synthetic_inputs(i,speed_kph=0,button=i==5)
    updated=[]
    for f in frames:
      if f.address==0x4F0:
        if i<50:last=f
        else:
          if problem=='missing':continue
          if problem=='stale':
            if i>50:continue
            f=last
          if problem=='counter_repeat':f=last
          if problem=='counter_jump':
            d=bytearray(f.dat);d[2]^=32;f=CanData(f.address,bytes(d),f.src)
          if problem=='unavailable':
            d=bytearray(f.dat);d[1]=255;d[2]|=1;f=CanData(f.address,bytes(d),f.src)
          if problem=='wrong_bus':f=CanData(f.address,f.dat,2)
          if problem=='dlc':f=CanData(f.address,f.dat[:7],f.src)
      updated.append(f)
    row=s.tick(updated,1_000_000_000+i*10_000_000,target_override=.2)
    if i==49:assert row['controller']['applied_counts']>0
    if i>=70:
      assert not row['controller']['armed'] and not row['c_controls_allowed']
      assert row['controller']['applied_counts']==0


def test_all_clu_speeds_units_counters_and_raw_input_survive_private_copy(hardware_forward):
  s=hardware_forward
  audit=ForwardAudit(20864,0,1,14)
  for unit in (0,1):
    for raw in range(512):
      # Sweep all counters many times including wrap and the high speed bit.
      counter=raw&127
      data=bytearray.fromhex('a50000c3a55a7e91')
      data[0]=(data[0]&191)|(unit<<6)
      data[1]=raw&255;data[2]=(counter<<1)|(raw>>8)
      packet=s.packet(0x4F0,data,0)
      before=bytes(s.ffi.buffer(packet))
      s.lib.hardware_forward_input(packet)
      assert s.lib.forwarded_mask()==4
      out=bytes(s.lib.forwarded_byte(2,i) for i in range(8))
      assert out==audit.copied_data(0x4F0,data,0,2)
      floor=64 if unit else 102  # 0.3.14: 32 mph / 51 km/h
      assert (int.from_bytes(out[:3],'little')>>8)&511==max(raw,floor)
      assert (int.from_bytes(out[:3],'little')>>17)&127==counter
      mask=511<<8
      assert (int.from_bytes(out,'little') ^ int.from_bytes(data,'little')) & ~mask == 0
      assert bytes(s.ffi.buffer(packet))==before
      assert s.lib.forwarded_checksum_ok(2)


def test_both_floors_simultaneous_and_no_camera_destinations(hardware_forward):
  s=hardware_forward
  cases={0x316:bytes.fromhex('0519860a1918007f'),0x4F0:bytes.fromhex('000014aabbccddee'),
         0x4B0:bytes(8),0x164:bytes.fromhex('0008000000000b03'),0x220:bytes(range(8)),
         0x4F1:bytes(range(8)),0x4F2:bytes(range(8))}
  for addr,d in cases.items():
    s.lib.hardware_forward_input(s.packet(addr,d,0))
    assert s.lib.forwarded_mask()==4
    out=bytes(s.lib.forwarded_byte(2,i) for i in range(8))
    if addr==0x316:assert out==d[:6]+bytes([51])+d[7:]  # 0.3.14 floor
    elif addr==0x4F0:assert out==d[:1]+bytes([102])+d[2:]
    else:assert out==d
  for source in range(3):
    for addr in range(0x800):
      mask=s.lib.safety_fwd_bus_mask(source,addr)
      assert not mask&2
      if source==1:assert mask==0


@pytest.mark.parametrize('param',[0,200,384,4480,12673])
def test_old_or_wrong_native_identity_has_no_outputs(hardware_forward,param):
  s=hardware_forward;s.lib.test_mode(35,param)
  assert not s.lib.safety_tx_hook(s.packet(0x248,pack_request(NEUTRAL_TEMPLATE,0,False,0),2))
  for bus in range(3):
    assert s.lib.safety_fwd_bus_mask(bus,0x316)==0


def test_camera_free_audit_requires_both_paths_and_modified_echoes():
  a=ForwardAudit(20864,0,1,11)
  for addr,d,bus in [(0x316,bytes.fromhex('0519860a1918007f'),0),
                     (0x4F0,bytes(8),0),(0x250,bytes.fromhex('00040004'),2)]:
    a.feed(addr,d,bus,.1)
    for dest in a.destinations(bus,addr):
      a.feed(addr,a.copied_data(addr,d,bus,dest),128+dest,.11)
  assert a.done(1.101) and a.report()['matched']==3
  bad=ForwardAudit(20864,0,1,11)
  bad.feed(0x4F0,bytes(8),0,.1)
  bad.feed(0x4F0,bytes(8),130,.11)
  assert bad.check(.201) is not None
