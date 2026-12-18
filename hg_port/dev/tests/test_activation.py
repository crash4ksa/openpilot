"""Activation guard regressions; no device, CAN transmission or physical validation."""
from contextlib import nullcontext
from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

import activation as a
import install as cli


def panda(**changes):
  cs = dict(busOff=False, errorPassive=False, errorWarning=False, receiveErrorCnt=0,
            transmitErrorCnt=0, canSpeed=500, totalErrorCnt=4466542, totalRxLostCnt=0,
            totalTxLostCnt=0, canCoreResetCnt=0, totalTxCnt=493, totalRxCnt=200000,
            lastError="formError")
  ps = NS(pandaType="dos", faults=[], faultStatus="none", heartbeatLost=False,
          controlsAllowed=False, powerSaveEnabled=False, harnessStatus="normal",
          ignitionLine=True, ignitionCan=False, safetyModel="elm327", safetyParam=1,
          safetyRxChecksInvalid=False, safetyTxBlocked=0, safetyRxInvalid=0, uptime=500,
          canState0=NS(**cs), canState1=NS(**cs), canState2=NS(**cs))
  for key, value in changes.items():
    setattr(ps, key, value)
  return ps


def car_params():
  return NS(carFingerprint=a.READ_ONLY, passive=True, dashcamOnly=True,
            openpilotLongitudinalControl=False, safetyConfigs=[NS(safetyModel="noOutput", safetyParam=0)])


def car_state():
  return NS(canValid=True, canTimeout=False, vehicleSensorsInvalid=False,
            steerFaultTemporary=False, steerFaultPermanent=False, gearShifter="park",
            brakePressed=True, gasPressed=False, vEgo=0.0)


class Params:
  def __init__(self):
    self.data = dict(IsOnroad=True, OffroadMode=False, JoystickDebugMode=False,
                     OpenpilotEnabledToggle=True, FirmwareQueryDone=True, CarParams=b"read-only-cp")

  def get_bool(self, key):
    return bool(self.data.get(key, False))

  def get(self, key):
    return self.data.get(key)


def raw_frames():
  return {0x4B0: bytes(8), 0x59B: bytes(8), 0x430: bytes.fromhex("0000000000400000"),
          0x329: bytes.fromhex("0000000002000000")}


def test_historical_error_totals_alone_are_not_active_faults():
  ps = panda()
  a.check_panda(ps)
  window = a.BusWindow(ps)
  for _ in range(6):
    ps.uptime += 1
    for bus in (0, 1, 2):
      getattr(ps, f"canState{bus}").totalRxCnt += 1000
    window.check(ps)
  assert ps.canState2.totalErrorCnt == 4466542


@pytest.mark.parametrize("changes", [
  {"faults": ["interruptRateCan3"]}, {"faultStatus": "faultTemp"}, {"faultStatus": "faultPerm"}, {"powerSaveEnabled": True},
  {"heartbeatLost": True}, {"controlsAllowed": True}, {"pandaType": "tres"},
  {"harnessStatus": "notConnected"}, {"ignitionLine": False}, {"safetyRxChecksInvalid": True},
  {"safetyModel": "elm327", "safetyParam": 0}, {"safetyModel": "noOutput", "safetyParam": 1},
  {"safetyModel": "hyundaiHgExperimental", "safetyParam": 384}, {"safetyModel": "allOutput"},
])
def test_awake_guard_refuses_real_faults_and_wrong_modes(changes):
  with pytest.raises(RuntimeError):
    a.check_panda(panda(**changes))


@pytest.mark.parametrize("key,value", [("receiveErrorCnt", 255), ("transmitErrorCnt", 1),
  ("errorPassive", True), ("errorWarning", True), ("busOff", True), ("canSpeed", 250)])
def test_camera_bus_must_be_healthy_now(key, value):
  ps = panda()
  setattr(ps.canState2, key, value)
  with pytest.raises(RuntimeError, match="CAN2"):
    a.check_panda(ps)


@pytest.mark.parametrize("field", a.BusWindow.COUNTERS)
def test_health_window_rejects_each_new_bus_error_loss_reset_or_tx(field):
  ps = panda()
  w = a.BusWindow(ps)
  for bus in (0, 1, 2):
    getattr(ps, f"canState{bus}").totalRxCnt += 100
  setattr(ps.canState2, field, getattr(ps.canState2, field) + 1)
  with pytest.raises(RuntimeError, match="CAN2 changed"):
    w.check(ps)


@pytest.mark.parametrize("change", ["restart", "harness", "mode", "rx_stopped", "rx_reset", "tx_reject", "rx_invalid"])
def test_health_window_rejects_state_changes(change):
  ps = panda()
  w = a.BusWindow(ps)
  ps.canState1.totalRxCnt += 1
  ps.canState0.totalRxCnt += 1
  ps.canState2.totalRxCnt += 1
  if change == "restart": ps.uptime = 1
  elif change == "harness": ps.harnessStatus = "flipped"
  elif change == "mode": ps.safetyModel, ps.safetyParam = "noOutput", 0
  elif change == "rx_stopped": ps.canState2.totalRxCnt -= 1
  elif change == "rx_reset": ps.canState2.totalRxCnt = 0
  elif change == "tx_reject": ps.safetyTxBlocked += 1
  else: ps.safetyRxInvalid += 1
  with pytest.raises(RuntimeError):
    w.check(ps)


@pytest.mark.parametrize("change", ["fingerprint", "passive", "dashcam", "longitudinal", "safety", "safety_param", "extra_safety"])
def test_only_readonly_car_params_are_accepted(change):
  cp = car_params()
  a.check_car_params(cp)
  if change == "fingerprint": cp.carFingerprint = "HYUNDAI_AZERA_HG_LATERAL_BETA"
  elif change == "passive": cp.passive = False
  elif change == "dashcam": cp.dashcamOnly = False
  elif change == "longitudinal": cp.openpilotLongitudinalControl = True
  elif change == "safety": cp.safetyConfigs[0].safetyModel = "allOutput"
  elif change == "safety_param": cp.safetyConfigs[0].safetyParam = 384
  else: cp.safetyConfigs.append(NS(safetyModel="noOutput", safetyParam=0))
  with pytest.raises(RuntimeError):
    a.check_car_params(cp)


@pytest.mark.parametrize("change", ["wheel", "gear", "abs_brake", "engine_brake", "gas", "stale", "future", "dlc", "wrong_bus"])
def test_raw_park_gate_rejects_nonparked_or_invalid_data(change):
  gate, frames = a.ParkGate(), raw_frames()
  if change == "wheel": frames[0x4B0] = bytes.fromhex("0000000001000000")
  elif change == "gear": frames[0x59B] = bytes.fromhex("0005000000000000")
  elif change == "abs_brake": frames[0x430] = bytes(8)
  elif change == "engine_brake": frames[0x329] = bytes(8)
  elif change == "gas": frames[0x329] = bytes.fromhex("0000000002000100")
  elif change == "dlc": frames[0x4B0] = bytes(7)
  stamp = 99 if change == "stale" else 101 if change == "future" else 100
  for addr, data in frames.items():
    gate.update(addr, data, 2 if change == "wrong_bus" else 0, stamp)
  assert gate.reason(100) is not None


class FakeLive:
  """Exercise the actual subscriber loop; deliberately has no publisher API."""
  def __init__(self, change=None):
    self.now, self.n, self.change = 100.0, 0, change
    self.params = Params()
    self.cp = car_params()
    self.frames = raw_frames()
    self.values = {"pandaStates": [panda()], "carState": car_state(),
                   "selfdriveState": NS(enabled=False), "deviceState": NS(started=True)}
    self.alive = dict.fromkeys(a.SERVICES, True)
    self.valid = dict.fromkeys(a.SERVICES, True)
    self.updated = dict.fromkeys(a.SERVICES, True)
    self.logMonoTime = dict.fromkeys(a.SERVICES, 100_000_000_000)
    self.car = NS(CarParams=NS(from_bytes=lambda _: nullcontext(self.cp)))

  def SubMaster(self, services):
    assert tuple(services) == a.SERVICES
    return self

  def __getitem__(self, key):
    return self.values[key]

  def sub_sock(self, service, **kwargs):
    assert service == "can"
    return object()

  def update(self, _timeout):
    self.now += .05
    self.n += 1
    self.updated["pandaStates"] = (self.n % 10 == 0 or self.n == 1)
    for s in a.SERVICES:
      self.logMonoTime[s] = int(self.now * 1e9)
    if self.updated["pandaStates"]:
      ps = self.values["pandaStates"][0]
      ps.uptime += 1
      ps.canState1.totalRxCnt += 1200
      ps.canState0.totalRxCnt += 1200
      ps.canState2.totalRxCnt += 1200
    if self.change is not None:
      self.change(self)

  def drain_sock(self, *_args, **_kwargs):
    return [NS(valid=True, logMonoTime=int(self.now * 1e9), can=[
      NS(address=addr, dat=data, src=0) for addr, data in self.frames.items()])]


@pytest.fixture
def schema_root(tmp_path):
  root = tmp_path / "openpilot"
  target = root / "opendbc_repo/opendbc/car/car.capnp"
  target.parent.mkdir(parents=True)
  target.write_text("test schema link")
  (root / "cereal").mkdir()
  (root / "cereal/car.capnp").symlink_to(target)
  return root


def test_full_awake_subscriber_window_accepts_healthy_readonly_state(schema_root, capsys):
  live = FakeLive()
  a.require_awake_readonly(schema_root, live.params, messaging=live, car=live.car, clock=lambda: live.now)
  assert live.now >= 103
  assert "AWAKE_READ_ONLY_HEALTH_PASS" in capsys.readouterr().out
  assert live.params.data["OffroadMode"] is False


@pytest.mark.parametrize("failure", ["fault", "live_errors", "stale_stream", "brake_release", "cp_change", "offroad", "enabled", "multiple_pandas"])
def test_full_window_fails_if_condition_changes_after_initial_success(schema_root, failure):
  def change(live):
    if live.n < 20:
      return
    if failure == "fault": live.values["pandaStates"][0].faults = ["interruptRateCan3"]
    elif failure == "live_errors": live.values["pandaStates"][0].canState2.totalErrorCnt += 1
    elif failure == "stale_stream": live.logMonoTime["pandaStates"] = 1
    elif failure == "brake_release": live.frames[0x430] = bytes(8)
    elif failure == "cp_change": live.params.data["CarParams"] = b"different"
    elif failure == "offroad": live.params.data["OffroadMode"] = True
    elif failure == "enabled": live.values["selfdriveState"].enabled = True
    else: live.values["pandaStates"].append(panda())
  live = FakeLive(change)
  with pytest.raises(RuntimeError):
    a.require_awake_readonly(schema_root, live.params, messaging=live, car=live.car, clock=lambda: live.now)


@pytest.mark.parametrize("success", [True, False])
def test_cli_enable_only_writes_next_selection_after_awake_success(schema_root, monkeypatch, success):
  state = schema_root.parent / "azera-hg-beta-state"
  state.mkdir()
  cli.write_selection(state, False)
  params = Params()
  fw = schema_root / "panda/board/obj/panda.bin.signed"
  fw.parent.mkdir(parents=True)
  fw.write_bytes(b"header" + bytes(range(128)))
  params.data["PandaSignatures"] = bytes(range(128))
  original_params = deepcopy(params.data)
  monkeypatch.setattr(cli.core, "manifest", lambda: {"base_commit": "pinned", "dependency_guards": {}})
  monkeypatch.setattr(cli.core, "require_installed", lambda *_: None)
  monkeypatch.setattr(cli.core, "head", lambda *_: "pinned")
  monkeypatch.setattr(cli.core, "device_params", lambda *_: params)
  monkeypatch.setattr(cli.core, "run_smoke", lambda *_: "test-only smoke substitute")
  monkeypatch.setattr(cli.core, "require_offroad", lambda *_: pytest.fail("enable incorrectly requires Offroad"))
  def check(*_):
    assert json.loads((state / "selection.json").read_text())["enabled"] is False
    if not success:
      raise RuntimeError("Panda has active faults: interruptRateCan3")
  monkeypatch.setattr(cli.activation, "require_awake_readonly", check)
  monkeypatch.setattr(cli.sys, "argv", ["install.py", "--root", str(schema_root), "--enable"])
  if success:
    cli.main()
  else:
    with pytest.raises(RuntimeError, match="interruptRateCan3"):
      cli.main()
  assert json.loads((state / "selection.json").read_text())["enabled"] is success
  assert params.data == original_params
  assert fw.read_bytes() == b"header" + bytes(range(128))


def test_running_firmware_mismatch_still_refuses_selection(schema_root, monkeypatch):
  fw = schema_root / "panda/board/obj/panda.bin.signed"
  fw.parent.mkdir(parents=True)
  fw.write_bytes(bytes(256))
  params = Params()
  params.data["PandaSignatures"] = b"wrong"
  monkeypatch.setattr(cli.core, "device_params", lambda _: params)
  with pytest.raises(RuntimeError, match="not reported"):
    cli.require_loaded_firmware(schema_root, {})
