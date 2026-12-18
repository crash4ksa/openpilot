"""Read-only, awake checks before selecting the HG beta for the next boot.

This module subscribes to existing streams only. It never opens a Panda,
publishes CAN/actuators, changes power saving, clears faults or cycles Offroad.
"""
import json
import sys
import time

READ_ONLY = "HYUNDAI_AZERA_HG_READ_ONLY"
SERVICES = ("pandaStates", "carState", "selfdriveState", "deviceState")
MAX_AGE = {"pandaStates": 1.5, "carState": 0.3, "selfdriveState": 0.5, "deviceState": 2.5}


def require(ok, reason):
  if not ok:
    raise RuntimeError(reason)


def check_params(params):
  require(not params.get_bool("OffroadMode"),
          "Turn Offroad Mode OFF, keep P + brake, and wait for the read-only dashcam screen before --enable.")
  require(params.get_bool("IsOnroad"), "Wait for the read-only dashcam screen with ignition ON.")
  require(not params.get_bool("JoystickDebugMode"), "JoystickDebugMode must remain OFF.")
  require(params.get_bool("OpenpilotEnabledToggle"), "Enable openpilot must be ON in device settings.")
  require(params.get_bool("FirmwareQueryDone"), "Vehicle identification has not completed; wait before --enable.")


def check_car_params(cp, *, allow_mock_upgrade=False):
  require(cp.carFingerprint == READ_ONLY or (allow_mock_upgrade and cp.carFingerprint == "MOCK"),
          f"Expected the HG read-only session; found {cp.carFingerprint}.")
  require(cp.passive and cp.dashcamOnly and not cp.openpilotLongitudinalControl,
          "Expected passive, dashcam-only CarParams without longitudinal control.")
  require(len(cp.safetyConfigs) == 1 and str(cp.safetyConfigs[0].safetyModel) == "noOutput"
          and cp.safetyConfigs[0].safetyParam == 0, "Expected CarParams safety noOutput/0.")


class ParkGate:
  DEADLINES = {0x4B0: 0.10, 0x59B: 0.30, 0x430: 0.15, 0x329: 0.15}

  def __init__(self):
    self.frames = {}

  def update(self, address, data, bus, stamp):
    if bus == 0 and address in self.DEADLINES:
      self.frames[address] = (bytes(data), stamp)

  def reason(self, now):
    for address, max_age in self.DEADLINES.items():
      if address not in self.frames:
        return f"Missing CAN0 0x{address:03X}"
      data, stamp = self.frames[address]
      if len(data) != 8 or not 0 <= now - stamp <= max_age:
        return f"Stale/invalid CAN0 0x{address:03X}"
    wheels = self.frames[0x4B0][0]
    if any(int.from_bytes(wheels[i:i + 2], "little") & 0x3FFF for i in (0, 2, 4, 6)):
      return "All four raw wheel speeds must be zero"
    if self.frames[0x59B][0][1] != 0:
      return "Keep the gear in P"
    if not self.frames[0x430][0][5] & 0x40:
      return "Hold the brake pedal (0x430)"
    engine = self.frames[0x329][0]
    if engine[4] & 3 != 2 or engine[6] != 0:
      return "Hold the brake and release the accelerator (0x329)"
    return None


def check_panda(ps):
  require(str(ps.pandaType) == "dos", "This package requires one original comma three / DOS.")
  require(not ps.faults, "Panda has active faults: " + ", ".join(str(f) for f in ps.faults))
  # IRQ rate faults latch in this pinned firmware; waking the transceiver alone
  # does not clear them. A normal reboot with Offroad Mode OFF is required.
  require(str(ps.faultStatus) == "none", f"Panda fault status: {ps.faultStatus}; reboot with Offroad Mode OFF, then recheck.")
  require(not ps.heartbeatLost and not ps.controlsAllowed, "Panda heartbeat/controls state is not inactive.")
  require(not ps.powerSaveEnabled, "Panda is still in power saving; turn Offroad Mode OFF and wait.")
  require(str(ps.harnessStatus) in ("normal", "flipped"), "Harness is not connected.")
  require(ps.ignitionLine or ps.ignitionCan, "Ignition must remain ON during this awake check.")
  # Pinned passive card never sets ControlsReady. pandad may therefore remain
  # in diagnostic routing ELM327/1 even though CarParams requests noOutput/0.
  require((str(ps.safetyModel), int(ps.safetyParam)) in (("noOutput", 0), ("elm327", 1)),
          f"Unexpected read-only Panda mode: {ps.safetyModel}/{ps.safetyParam}")
  require(not ps.safetyRxChecksInvalid, "Panda receive checks are invalid.")
  for bus in (0, 1, 2):
    cs = getattr(ps, f"canState{bus}")
    require(not (cs.busOff or cs.errorPassive or cs.errorWarning), f"CAN{bus} has an active bus error state.")
    require(cs.receiveErrorCnt == 0 and cs.transmitErrorCnt == 0,
            f"CAN{bus}: RXerr={cs.receiveErrorCnt}, TXerr={cs.transmitErrorCnt}")
    require(cs.canSpeed == 500, f"CAN{bus}: expected 500 kbps, found {cs.canSpeed}")


def check_vehicle(cs, selfdrive, device):
  require(device.started, "Device is not in its normal started state.")
  require(not selfdrive.enabled, "Selfdrive must be disabled during beta selection.")
  require(cs.canValid and not cs.canTimeout and not cs.vehicleSensorsInvalid, "Car CAN/sensor checks are invalid.")
  require(not cs.steerFaultTemporary and not cs.steerFaultPermanent, "CarState reports an MDPS fault.")
  require(str(cs.gearShifter) == "park" and cs.brakePressed and not cs.gasPressed,
          "CarState must confirm P + brake + no accelerator.")
  require(abs(cs.vEgo) < 0.01, "CarState does not confirm stationary.")


class BusWindow:
  COUNTERS = ("totalErrorCnt", "totalRxLostCnt", "totalTxLostCnt", "canCoreResetCnt", "totalTxCnt")

  def __init__(self, ps):
    self.uptime = int(ps.uptime)
    self.harness = str(ps.harnessStatus)
    self.mode = (str(ps.safetyModel), int(ps.safetyParam))
    self.counters = {bus: self.values(ps, bus) for bus in (0, 1, 2)}
    self.rx = {bus: int(getattr(ps, f"canState{bus}").totalRxCnt) for bus in (0, 1, 2)}
    self.safety = (int(ps.safetyTxBlocked), int(ps.safetyRxInvalid))

  @classmethod
  def values(cls, ps, bus):
    cs = getattr(ps, f"canState{bus}")
    return tuple(int(getattr(cs, key)) for key in cls.COUNTERS)

  def check(self, ps):
    require(int(ps.uptime) >= self.uptime, "Panda restarted during the check.")
    require(str(ps.harnessStatus) == self.harness, "Harness orientation changed during the check.")
    require((str(ps.safetyModel), int(ps.safetyParam)) == self.mode, "Panda mode changed during the check.")
    require((int(ps.safetyTxBlocked), int(ps.safetyRxInvalid)) == self.safety,
            "Panda rejected TX/RX messages during the check.")
    for bus in (0, 1, 2):
      values = self.values(ps, bus)
      changed = [f"{key}: {old}->{new}" for key, old, new in zip(self.COUNTERS, self.counters[bus], values) if old != new]
      require(not changed, f"CAN{bus} changed during the read-only check: " + ", ".join(changed))
      rx = int(getattr(ps, f"canState{bus}").totalRxCnt)
      require(rx > self.rx[bus], f"CAN{bus}: RX traffic stopped or counter reset.")
      self.rx[bus] = rx
    self.uptime = int(ps.uptime)


def report(ps, phase):
  result = {"phase": phase, "faults": [str(f) for f in ps.faults], "faultStatus": str(ps.faultStatus),
            "powerSave": bool(ps.powerSaveEnabled), "safety": str(ps.safetyModel),
            "safetyParam": int(ps.safetyParam), "uptime": int(ps.uptime), "safetyTxBlocked": int(ps.safetyTxBlocked)}
  for bus in (0, 1, 2):
    cs = getattr(ps, f"canState{bus}")
    result[f"CAN{bus}"] = {"rx": int(cs.totalRxCnt), "tx": int(cs.totalTxCnt),
                           "rx_errors": int(cs.receiveErrorCnt), "tx_errors": int(cs.transmitErrorCnt),
                           "total_errors": int(cs.totalErrorCnt), "last_error": str(cs.lastError), "bus_off": bool(cs.busOff)}
  print(json.dumps(result), flush=True)


def require_awake_readonly(root, params, *, messaging=None, car=None, clock=time.monotonic, allow_mock_upgrade=False):
  check_params(params)
  schema = root / "cereal/car.capnp"
  require(schema.is_symlink() and schema.resolve() == (root / "opendbc_repo/opendbc/car/car.capnp").resolve(),
          "Unexpected cereal schema link.")
  sys.path[:0] = [str(root), str(root.parent)]
  if messaging is None:
    import cereal.messaging as messaging
  if car is None:
    from cereal import car
  raw = params.get("CarParams")
  require(bool(raw), "CarParams missing; wait for HG read-only identification.")
  with car.CarParams.from_bytes(raw) as cp:
    check_car_params(cp, allow_mock_upgrade=allow_mock_upgrade)
    mock_upgrade = cp.carFingerprint == "MOCK"

  sm = messaging.SubMaster(list(SERVICES))
  can = messaging.sub_sock("can", conflate=False)
  park = ParkGate()
  if mock_upgrade:
    from migration_guard import MigrationGate
    park = MigrationGate()
    print("MOCK_UPGRADE: verifying fresh HG CAN directly; no fingerprint is forced and beta remains unselected.", flush=True)
  needed_services = tuple(s for s in SERVICES if not (mock_upgrade and s == "carState"))
  deadline = clock() + 8
  window, started, updates, ps = None, None, 0, None
  last_reason = "Waiting for fresh state streams and raw CAN"
  print("CHECKING_AWAKE_READ_ONLY: keep P + brake for the 3-second health window.", flush=True)
  try:
    while clock() < deadline:
      sm.update(20)
      check_params(params)
      require(params.get("CarParams") == raw, "CarParams changed during the check; selection was not changed.")
      for msg in messaging.drain_sock(can, wait_for_one=False):
        if not msg.valid:
          continue
        for frame in msg.can:
          park.update(frame.address, frame.dat, frame.src, msg.logMonoTime / 1e9)
          if mock_upgrade and window is not None:
            require(park.update_error is None, park.update_error)
        if window is not None:
          reason = park.reason(clock())
          require(reason is None, reason)
      now = clock()
      fresh = all(sm.alive[s] and sm.valid[s] and 0 <= now - sm.logMonoTime[s] / 1e9 <= MAX_AGE[s] for s in needed_services)
      if not fresh:
        last_reason = "Stale/invalid streams: " + ", ".join(s for s in needed_services if
          not (sm.alive[s] and sm.valid[s] and 0 <= now - sm.logMonoTime[s] / 1e9 <= MAX_AGE[s]))
        require(window is None, last_reason)
        continue
      require(len(sm["pandaStates"]) == 1, "Exactly one fresh Panda is required.")
      ps = sm["pandaStates"][0]
      check_panda(ps)
      if mock_upgrade:
        require(sm["deviceState"].started, "Device is not in its normal started state.")
        require(not sm["selfdriveState"].enabled, "Selfdrive must remain disabled during migration.")
      else:
        check_vehicle(sm["carState"], sm["selfdriveState"], sm["deviceState"])
      reason = park.reason(now)
      if reason is not None and window is None:
        last_reason = reason
        continue
      require(reason is None, reason)
      if window is None:
        window, started = BusWindow(ps), now
      elif sm.updated["pandaStates"]:
        window.check(ps)
        updates += 1
        if now - started >= 3 and updates >= 4:
          if mock_upgrade:
            print(json.dumps({"phase":"MOCK_UPGRADE_RAW_CAN_PASS", **park.snapshot(now)}), flush=True)
          report(ps, "AWAKE_READ_ONLY_HEALTH_PASS")
          return
    raise RuntimeError("Read-only check did not complete: " + last_reason)
  except BaseException:
    if mock_upgrade:
      print(json.dumps({"phase":"MOCK_UPGRADE_RAW_CAN_BLOCKED", **park.snapshot(clock())}), flush=True)
    if ps is not None:
      report(ps, "ENABLE_BLOCKED")
    raise
