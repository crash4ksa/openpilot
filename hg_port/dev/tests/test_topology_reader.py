import pytest
from bench_stack import synthetic_inputs
from check_buses import TopologyWindow


def window():
  w=TopologyWindow(camera_required=False)
  for f in synthetic_inputs(0,gear=0,brake=True,speed_kph=0):
    w.feed(f.address,f.dat,f.src,100.)
  return w


def test_correct_stationary_layout_passes():
  assert window().reason(100.01) is None


@pytest.mark.parametrize('bus,address',[(0,0x250),(2,0x4B0),(0,0x248),(2,0x248),(1,0x250),(1,0x4B0)])
def test_reader_detects_wrong_wiring(bus,address):
  w=window();w.feed(address,bytes(8),bus,100.)
  assert 'Unexpected physical' in w.reason(100.01)


def test_returned_echoes_do_not_look_like_external_duplicate_traffic():
  w=window()
  for bus in (128,129,130,192,193,194):
    w.feed(0x250,bytes(4),bus,100.)
    w.feed(0x4B0,bytes(8),bus,100.)
  assert w.reason(100.01) is None


@pytest.mark.parametrize('condition',['motion','stale','missing_clu','mdps_fault','duplicate_sas'])
def test_reader_stops_for_real_input_problems(condition):
  w=window()
  if condition=='motion': w.feed(0x4B0,b'\x01'+bytes(7),0,100.)
  elif condition=='stale': return_value=w.reason(101.);assert return_value;return
  elif condition=='missing_clu': w.last.pop((0,0x4F0))
  elif condition=='mdps_fault': w.feed(0x250,bytes.fromhex('00440044'),2,100.)
  else: w.feed(0x2B0,w.last[0,0x2B0][1],2,100.)
  assert w.reason(100.01) is not None
