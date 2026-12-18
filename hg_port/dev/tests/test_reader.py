"""Read-only reader regressions; messaging and the clock are explicit fakes."""
from contextlib import nullcontext
import importlib.util
import json
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace as NS

import pytest

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT


def load(path, name):
  spec = importlib.util.spec_from_file_location(name, path)
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


activation = load(PKG/'activation.py', 'activation_for_reader_test')


def messages(stamp):
  return [NS(address=a, dat=d, src=0) for a, d in (
    (0x4B0, bytes(8)), (0x59B, bytes(8)),
    (0x430, bytes.fromhex('0000000000400000')),
    (0x329, bytes.fromhex('0000000002000000')))]


@pytest.mark.parametrize('variant', ['valid', 'stale', 'future', 'dlc', 'missing', 'moving', 'brake'])
def test_detailed_snapshot_preserves_original_guard(variant):
  r = load(ROOT/'trace_idle.py', 'reader_details')
  park = activation.ParkGate()
  for f in messages(100.):
    park.update(f.address, f.dat, f.src, 100.)
  if variant == 'stale': park.update(0x4B0, bytes(8), 0, 99.8)
  if variant == 'future': park.update(0x4B0, bytes(8), 0, 100.01)
  if variant == 'dlc': park.update(0x4B0, bytes(7), 0, 100.)
  if variant == 'missing': park.frames.pop(0x4B0)
  if variant == 'moving': park.update(0x4B0, bytes.fromhex('0100000000000000'), 0, 100.)
  if variant == 'brake': park.update(0x430, bytes(8), 0, 100.)
  reason, snapshot = r.inspect_park_clock(park, 100., 99.999)
  assert (reason is None) == (park.reason(100.) is None)
  assert snapshot['reason'] == reason
  if variant in ('stale', 'future', 'dlc'):
    assert reason.startswith({'stale': 'Stale CAN0', 'future': 'Future timestamp', 'dlc': 'Invalid DLC'}[variant])
  assert park.DEADLINES[0x4B0] == .1


def run_reader(path, monkeypatch, tmp_path, fault, capsys):
  r = load(path, 'reader_under_test')
  clock = NS(now=100., iteration=0)
  r.time = NS(monotonic=lambda: clock.now)
  frame = NS(address=0x248, src=2, dat=bytes.fromhex('00040004'))
  state = {
    'pandaStates': [NS(pandaType='dos', safetyModel='hyundaiHgExperimental', safetyParam=12672,
        controlsAllowed=False, faults=[], heartbeatLost=False, powerSaveEnabled=False,
        safetyRxChecksInvalid=False, safetyTxBlocked=0, safetyRxInvalid=0, uptime=100)],
    'carState': NS(canValid=True, canTimeout=False, steerFaultTemporary=False, steerFaultPermanent=False,
        gearShifter='park', vEgo=0., brakePressed=True, gasPressed=False),
    'selfdriveState': NS(enabled=False),
  }
  for bus in (0, 1, 2):
    setattr(state['pandaStates'][0], f'canState{bus}', NS(busOff=False, receiveErrorCnt=0, transmitErrorCnt=0))

  class SubMaster:
    def __init__(self, services):
      self.services = services
      self.seen = self.alive = self.valid = dict.fromkeys(services, True)
    def update(self, _):
      clock.now += .020
      clock.iteration += 1
    def __getitem__(self, name): return state[name]

  def drain(sock):
    if sock == 'can':
      before = clock.now
      clock.now += .001
      # A new CAN batch arrives during drain only on iteration 7. The old
      # reader incorrectly compares it to `before`; the new reader samples later.
      stamp = before+.0005 if clock.iteration == 7 else before-.004
      frames = messages(stamp)
      if fault == 'stale' and clock.iteration == 12: stamp = before-.200
      if fault == 'dlc' and clock.iteration == 12: frames[0].dat = bytes(7)
      frames.append(NS(address=0x248, src=130, dat=frame.dat))
      return [NS(can=frames, logMonoTime=round(stamp*1e9))]
    if sock == 'sendcan': return [NS(sendcan=[frame])]
    clock.now += .001
    return []

  messaging = ModuleType('cereal.messaging')
  messaging.SubMaster, messaging.sub_sock, messaging.drain_sock = SubMaster, lambda name: name, drain
  cp = NS(carFingerprint='HYUNDAI_AZERA_HG_LATERAL_BETA', passive=False, dashcamOnly=False)
  cereal = ModuleType('cereal')
  cereal.car = NS(CarParams=NS(from_bytes=lambda raw: nullcontext(cp)))
  cereal.messaging = messaging
  core = ModuleType('installer_core')
  core.manifest = lambda: {'build_id': 'HG-LATERAL-BETA-0.3.8', 'firmware': {}}
  core.require_installed = lambda *args: None
  core.device_params = lambda *args: NS(get_bool=lambda key: False, get=lambda key: b'CP')
  installer = ModuleType('install')
  installer.require_loaded_firmware = lambda *args: None
  for name, module in {'cereal': cereal, 'cereal.messaging': messaging, 'installer_core': core,
                       'install': installer, 'activation': activation}.items():
    monkeypatch.setitem(sys.modules, name, module)
  monkeypatch.setattr(sys, 'argv', ['reader', '--root', str(tmp_path/'openpilot'), '--seconds', '10'])
  # main deliberately prepends search paths; isolate those changes in tests.
  monkeypatch.setattr(sys, 'path', sys.path.copy())
  try:
    r.main()
  except SystemExit as e:
    assert e.code == 1
  output = capsys.readouterr().out
  summary = json.loads(next(line[9:] for line in output.splitlines() if line.startswith('SUMMARY: ')))
  return summary


def test_actual_loop_handles_frames_arriving_during_drain(monkeypatch, tmp_path, capsys):
  new = run_reader(ROOT/'trace_idle.py', monkeypatch, tmp_path/'new', None, capsys)
  assert new['result'] == 'NO_NATIVE_REJECTION_CAPTURED' and new['seconds'] >= 10
  assert new['clock_order_races_avoided'] == 1
  assert new['can_tx_by_reader'] == 0


@pytest.mark.parametrize('fault,prefix', [('stale', 'Stale CAN0 0x4B0'), ('dlc', 'Invalid DLC CAN0 0x4B0')])
def test_actual_new_loop_still_stops_for_real_staleness_and_invalid_dlc(monkeypatch, tmp_path, capsys, fault, prefix):
  new = run_reader(ROOT/'trace_idle.py', monkeypatch, tmp_path, fault, capsys)
  assert new['result'] == 'STOP' and new['reason'].startswith(prefix)
  assert new['stop_park_snapshot']['frames']['0x4B0']['deadline_ms'] == 100
