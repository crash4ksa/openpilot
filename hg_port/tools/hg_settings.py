#!/usr/bin/env python3
"""Show the HG lateral beta settings: installed files, Panda firmware, live values.

  python3 /data/openpilot/hg_port/tools/hg_settings.py

Read only: changes no file or parameter, sends no CAN, opens no Panda connection.
Each value is compared with the v0.4.3 settings (dual SPAS + LKAS) ("OK", or "CHANGED" with the
expected value). Installed files are compared with hg_port/manifest.json in the
checkout, or with a recovery package folder (/data/hg-0*) for the same build. The live part needs openpilot running (ignition on) and waits
up to 3 seconds for it.
"""
import ast
import hashlib
import json
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
import time

sys.dont_write_bytecode = True
DATA = Path(os.environ.get("HG_DATA", "/data"))
ROOT = DATA / "openpilot"
HG = ROOT / "opendbc_repo/opendbc/car/hyundai_hg"
FW = ROOT / "panda/board/obj/panda.bin.signed"
SELECTION = DATA / "azera-hg-beta-state/selection.json"
JOURNAL = DATA / "azera-hg-recovery-state/journal.json"
PARAMS = DATA / "params/d"

FW_0317 = "c8c216451f11b6e0e8a544426c07efc320a27fb84925b5935c6ddb57543a05e7"
FW_0319 = "50cbb778a33930a829f97bf30c27a3adf806c3f6082f676a33e8171b2aee4d67"
FW_040 = "fe7e5bef1ce3d4a3c21d172492171bf7ba59c7ef95647c9ff453a2c5ca819542"
FW_041 = "d7c9885020ecb50a29d27adf07f186fb251f5e74f5ca75168416669d988500c8"
FW_042 = "14595c60aa74fc8ee4ed59243d4c7fd7544c7209ab590422708b22ed2c162fad"
FW_043 = "dba352b4f770d5a00a7271f263d6781ebbfb61e4263802b8d1e3e4c2f2cbae20"
EXPECTED_BUILD = "HG-DUAL-SPAS-LKAS-0.4.3"
FW_KNOWN = {
  FW_043: "v0.4.3 dual as shipped",
  FW_042: "v0.4.2 dual as shipped",
  FW_041: "v0.4.1 dual as shipped",
  FW_040: "v0.4.0 dual as shipped",
  FW_0319: "v0.3.19 as shipped (LKAS only)",
  FW_0317: "v0.3.17 as shipped",  # also v0.3.18
  "e191c7a13ae1e11ee82a8ef5167155e39fa774cdda1e367b5cc485b59c764ac7": "v0.3.16",
  "644a2818b59d11a3042c613b10248001c6290d03bc4a160ebe6192ef29abf4c7": "v0.3.15",
  "02f2cbd05e7bd0dabbb051202117588c2a8183c628c29a573efa6b05c5d4450b": "v0.3.14",
  "0def09e98f69c63399e285f13f585862dad204b610c2b72e448e72d845b59a58": "v0.3.14 + hg_nopause",
  "42c55ec05355c21c69783a5e0da471e68af915cf6003e298a3a06d4dba402ed5": "v0.3.14 + hg_rates",
  "23efa75c74ca3e3e5857926a54f75cdb1a68b0d5ea355545f75d83935550691e": "v0.3.14 + hg_nopause + hg_rates",
  "dd99bd33b8846ca97a26793dc1f26aae97ed77bf5f485fb84698c489912f5af8": "v0.3.14 + hg_speed",
  "3376f5102a6a83318a7f9fb2bebdc5394c5394680ec4d410120aa56df011af54": "v0.3.14 + hg_nopause + hg_speed",
  "678b0277d27617ecd55e71303f0d9f3ad23b4720ac62f38db07f7c6038081b90": "v0.3.14 + hg_rates + hg_speed",
  "90fd410194f79d62d10a3cb0537ce11839de333c862f2dd059af24b20eb5fe35": "v0.3.14 + hg_nopause + hg_rates + hg_speed",
}
SPEED_RAW = {2880: 90, 5120: 160}  # Panda arming check: max wheel speed x 32
SCALE = 384 / 250  # PID_GAIN_SCALE in v0.3.14 and later
changed = []
LIVE_CHILD = "--live-child" in sys.argv


def sha(p):
  return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def row(name, value, expected=None):
  mark = ""
  if expected is not None:
    if value == expected:
      mark = "OK"
    else:
      mark = f"CHANGED (expected: {expected})"
      changed.append(name)
      if LIVE_CHILD:
        print("@changed " + name)
  print(f"  {name:<19}{value:<38}{mark}")


def constants(path, cfg=None):
  """Module-level NAME = value assignments, without importing the file."""
  out = {}
  for node in ast.parse(Path(path).read_text()).body:
    if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
      v = node.value
      try:
        out[node.targets[0].id] = ast.literal_eval(v)
      except (ValueError, TypeError, SyntaxError, RecursionError):
        if isinstance(v, ast.Name) and v.id in out:
          out[node.targets[0].id] = out[v.id]
        elif isinstance(v, ast.Attribute) and isinstance(v.value, ast.Name) and v.value.id == "cfg" and cfg:
          out[node.targets[0].id] = cfg.get(v.attr)
  return out


def fmt_gains(kp, ki, kf):
  return f"kp {kp[0]:.3f}/{kp[1]:.3f}  ki {ki[0]:.4f}/{ki[1]:.4f}  kf {kf:.6f}"


def profile_of(kp, profiles):
  for name, g in profiles.items():
    if all(abs(a - b * SCALE) < 1e-4 for a, b in zip(kp, g["kp"])):
      return name
  return None


def selection(build):
  try:
    sel = json.loads(SELECTION.read_text()) if SELECTION.is_file() else {}
  except ValueError:
    sel = {}
  return sel if isinstance(sel, dict) and sel.get("build_id") == build else {}


def steering_enabled():
  # Same rule as selection.beta_selected() (v0.3.18): no record = on by default;
  # a record enables steering only with "enabled": true, from any build.
  if not SELECTION.exists():
    return True
  try:
    sel = json.loads(SELECTION.read_text())
  except (OSError, ValueError):
    return False
  return isinstance(sel, dict) and sel.get("enabled") is True


def install(cfg_build):
  print("Install")
  pkgs = [ROOT / "hg_port"] + sorted((p for p in DATA.glob("hg-0*") if (p / "manifest.json").is_file()), reverse=True)
  m = None
  for p in pkgs:
    if not (p / "manifest.json").is_file():
      continue
    cand = json.loads((p / "manifest.json").read_text())
    if cand.get("build_id") == cfg_build:
      m, pkg = cand, p
      break
  if JOURNAL.is_file():
    j = json.loads(JOURNAL.read_text())
    row("install state", f"{j.get('phase')} ({j.get('build_id', '?')})")
  row("comma build", str(cfg_build), EXPECTED_BUILD)
  if m:
    bad = [e["path"] for e in m["files"] if not (ROOT / e["path"]).is_file() or sha(ROOT / e["path"]) != e["after_sha256"]]
    name = "hg_port/manifest.json" if pkg.name == "hg_port" else pkg.name
    row("installed files", f"{len(m['files']) - len(bad)} of {len(m['files'])} match {name}", f"{len(m['files'])} of {len(m['files'])} match {name}")
    for b in bad:
      print(f"    differs: {b}")
  else:
    print("  installed files    (no manifest for this build found, not compared)")
  sel = selection(cfg_build)
  row("steering", "enabled" if steering_enabled() else "turned off (read only; hg_enable.py --enable)", "enabled")
  return sel


def comma_side(sel):
  print("\nComma side")
  cfg = constants(HG / "beta_config.py")
  ctl = constants(HG / "hg_controller.py", cfg)
  row("request cap", f"{ctl.get('REQUEST_CAP')} counts", "250 counts")
  row("PID scale", f"{cfg.get('PID_TORQUE_SCALE')} (gains x{cfg.get('STEER_MAX', 0) / max(cfg.get('PID_TORQUE_SCALE') or 1, 1):.3f})", "250 (gains x1.536)")
  row("build-up / release", f"{cfg.get('STEER_DELTA_UP')} / {cfg.get('STEER_DELTA_DOWN')} per frame", "5 / 5 per frame")
  row("rate window", f"{ctl.get('RT_DELTA')} per 250 ms", "150 per 250 ms")
  row("speed range", f"{cfg.get('MIN_ACTIVE_SPEED_KPH')} to {cfg.get('MAX_DEVELOPMENT_SPEED_KPH')} km/h", "-3.6 to 160.0 km/h")
  pause_kph = cfg.get("FLOOR_PAUSE_MAX_KPH")
  floor = f"{cfg.get('MDPS_EMS_SPEED_FLOOR_KPH')}/{cfg.get('MDPS_CLU_SPEED_FLOOR_KPH')} km/h, " + \
          ("only while engaged" if cfg.get("MDPS_SPEED_FLOOR_ONLY_WHILE_ENGAGED") else "also when not engaged")
  row("speed floor", floor, "51/51 km/h, only while engaged")
  pause = ((f"real speed <{pause_kph:g} km/h in override" if pause_kph else "real speed in override")
           if cfg.get("MDPS_SPEED_FLOOR_PAUSED_DURING_OVERRIDE") else "none")
  row("floor pause", pause, "real speed <40 km/h in override")
  row("90 deg cut", f"{cfg.get('MAX_ANGLE_CUT_FRAMES')} frames after {cfg.get('MAX_ANGLE_FRAMES')} past {cfg.get('MAX_ANGLE_DEG')}", "2 frames after 75 past 85.0")
  sb, low = cfg.get("STANDBY_ANGLE_DEG"), cfg.get("STANDBY_LOW_SPEED_KPH")
  text = (f"override past {sb:g} deg" + (f" or <{low:g} km/h" if low else "")) if sb else "not in this build"
  row("standby", text, "override past 85 deg or <40 km/h")
  ap, ar = cfg.get("ANGLE_PAUSE_DEG"), cfg.get("ANGLE_RESUME_DEG")
  row("angle pause", f"past {ap:g} deg, steers again under {ar:g}" if ap and ar else "not in this build",
      "past 85 deg, steers again under 83")
  settle = cfg.get("STANDBY_FLOOR_SETTLE_S")
  row("floor settle", f"{settle:g} s" if settle else "none", "0.3 s")
  arm_kph = cfg.get("ARM_SETTLE_MAX_KPH")
  row("arm settle", f"{settle:g} s below {arm_kph:g} km/h" if arm_kph and settle else "none", "0.3 s below 55 km/h")
  brake_s = cfg.get("BRAKE_DISAGREE_S")
  row("brake signals", f"may disagree {brake_s * 1000:g} ms" if brake_s else "may disagree 50 ms", "may disagree 200 ms")
  cs = ROOT / "selfdrive/car/car_specific.py"
  text = cs.read_text() if cs.is_file() else ""
  alert = ("follows the speed limit" if "MAX_DEVELOPMENT_SPEED_KPH / 3.6" in text else
           "above 90 km/h (old line)" if "90. / 3.6" in text else "not found")
  row("Speed Too High", alert, "follows the speed limit")
  row("driver pause", f">={ctl.get('DRIVER_CANCEL')}, ends <{ctl.get('DRIVER_RESUME')} for {ctl.get('DRIVER_RELEASE_US', 0) // 1000} ms", ">=150, ends <100 for 300 ms")
  profiles = cfg.get("GAIN_PROFILES") or {}
  default = cfg.get("DEFAULT_GAIN_PROFILE")
  chosen = sel.get("gain_profile")
  name = chosen if chosen in profiles else default
  how = "selected with --profile" if chosen in profiles else "default, none selected"
  row("gain profile", f"{name} ({how})", None)
  row("default profile", str(default), "B")
  if name in profiles:
    g = profiles[name]
    print(f"    {name} as loaded  {fmt_gains([x * SCALE for x in g['kp']], [x * SCALE for x in g['ki']], g['kf'] * SCALE)}  (55 / 90 km/h)")
  dual = constants(HG / "dual_config.py") if (HG / "dual_config.py").is_file() else {}
  spas = constants(HG / "spas_config.py") if (HG / "spas_config.py").is_file() else {}
  if dual:
    row("protocols", f"SPAS under {dual.get('SPAS_BELOW_KPH'):g}, LKAS from {dual.get('LKAS_FROM_KPH'):g} km/h",
        "SPAS under 40, LKAS from 46 km/h")
    row("switch when", f"wheel under {dual.get('SWITCH_MAX_ANGLE_DEG'):g} deg, no override", "wheel under 15 deg, no override")
    try:
      raw_sel = json.loads(SELECTION.read_text()) if SELECTION.is_file() else {}
    except (OSError, ValueError):
      raw_sel = {}
    override = "exit (request 2)" if isinstance(raw_sel, dict) and raw_sel.get("spas_override") == "exit" else \
      ("follow your hand" if spas.get("FOLLOW_LEAD") else f"exit (request {spas.get('PAUSE_EXIT_STATE')})")
    row("SPAS override", override, "follow your hand")
    row("SPAS -> LKAS settle", f"{dual.get('LKAS_HANDOVER_SETTLE_US', 0) / 1e6:g} s neutral at 51 km/h", "0.5 s neutral at 51 km/h")
    row("LKAS -> SPAS wait", f"{dual.get('SPAS_HANDOVER_WAIT_US', 0) / 1e6:g} s of request 2", "0.3 s of request 2")
    hold = dual.get("HOLD_FRAMES")
    row("LKAS button", f"tap on release; hold {hold / 5:g} s: mode" if hold else "on press, no mode switch",
        "tap on release; hold 5 s: mode")
    row("modes", " -> ".join(dual.get("MODES", ("auto",))) + ", Auto at each start", "auto -> lkas -> spas, Auto at each start")
  else:
    row("protocols", "LKAS only (not the dual build)", "SPAS under 40, LKAS from 46 km/h")
  return profiles


def firmware():
  print("\nPanda firmware")
  if not FW.is_file():
    row("image", "missing", "v0.4.3 dual as shipped")
    return
  b = FW.read_bytes()
  h = hashlib.sha256(b).hexdigest()
  found = re.search(rb"HG-(?:BETA384|DUAL-SPAS-LKAS)-[ -~]*?-(?:DEBUG|RELEASE)", b)
  version = found.group().decode() if found else "no HG version text"
  print(f"  {'version text':<19}{version}")
  row("image", f"{FW_KNOWN.get(h, 'unknown image')} ({h[:8]})", f"v0.4.3 dual as shipped ({FW_043[:8]})")
  limits = None
  for o in range(0, len(b) - 0x30, 4):
    if struct.unpack_from("<i", b, o)[0] == 384:
      up, down, rt, typ, allow, mult = struct.unpack_from("<6i", b, o + 0x20)
      if 0 < up <= 20 and 0 < down <= 20 and 50 <= rt <= 400 and typ == 1 and allow == 50 and mult == 2:
        limits = (384, up, down, rt)
        break
  if limits:
    row("torque / rates", f"{limits[0]}, up {limits[1]}/down {limits[2]}, {limits[3]}/250 ms", "384, up 5/down 6, 150/250 ms")
  else:
    print("  torque / rates     could not read from the image")
  speeds = []
  for o in range(0x100, len(b) - 132, 2):
    h1, h2 = struct.unpack_from("<2H", b, o)
    if (h1 & 0xFBF0) == 0xF1B0 and (h2 & 0x8F00) == 0x0F00:  # Thumb-2 CMP (immediate)
      x = (((h1 >> 10) & 1) << 11) | (((h2 >> 12) & 7) << 8) | (h2 & 0xFF)
      v = (x & 0xFF) if (x >> 8) == 0 else (((0x80 | (x & 0x7F)) >> (x >> 7)) | ((0x80 | (x & 0x7F)) << (32 - (x >> 7)))) & 0xFFFFFFFF
      if (x >> 10) == 0 and (x >> 8) & 3:
        continue  # replicated-byte immediates are never speed limits
      if v in SPEED_RAW:
        speeds.append(SPEED_RAW[v])
  row("speed limit", f"{speeds[0]} km/h" if len(speeds) == 1 else "could not read from the image", "160 km/h")
  if h in (FW_040, FW_041, FW_042, FW_043):
    print(f"  {'protocols':<19}SPAS (0x390) and LKAS (0x248), one at a time; keeps the latch for a switch near straight")
    print(f"  {'MDPS speed':<19}1 km/h while SPAS steers; 51 km/h while LKAS is engaged; real speed otherwise")
  if h == FW_043:
    print(f"  {'SPAS override':<19}follows your hand in state 5: up to 10 deg + 2.5x the wheel's travel toward your torque; holds when you let go")
  if h in (FW_041, FW_042, FW_043):
    print(f"  {'LKAS button':<19}acts on release: a tap engages; engaged, any press under 5 s disengages; 5 s: the comma's mode")
  if h in (FW_0319, FW_040, FW_041, FW_042, FW_043):
    print(f"  {'floor / standby':<19}51 km/h only while engaged; real speed in standby below 40; standby below 48 km/h while you steer")
    print(f"  {'angle pause':<19}past 80 deg with or without you steering (held down to 60); arms past 80 and waits")
    print(f"  {'brake signals':<19}may disagree 200 ms")
  sig = PARAMS / "PandaSignatures"
  if sig.is_file():
    row("on the Panda now", "yes" if sig.read_bytes() == b[-128:] else "no, reboot to flash it", "yes")
  else:
    print("  on the Panda now   unknown (no PandaSignatures yet)")


def live(profiles):
  sys.path[:0] = [str(ROOT)]
  try:
    from cereal import car
    raw = (PARAMS / "CarParams").read_bytes() if (PARAMS / "CarParams").is_file() else b""
    if raw:
      with car.CarParams.from_bytes(raw) as cp:
        row("car", str(cp.carFingerprint), "HYUNDAI_AZERA_HG_LATERAL_BETA")
        sc = cp.safetyConfigs[0] if len(cp.safetyConfigs) else None
        if sc is not None:
          row("safety", f"{sc.safetyModel} / {sc.safetyParam}", "hyundaiHgExperimental / 20864")
        pid = cp.lateralTuning.pid
        kp, ki = list(pid.kpV), list(pid.kiV)
        if len(kp) == 2 and len(ki) == 2:
          p = profile_of(kp, profiles)
          row("gains in use", f"profile {p}" if p else "not a known profile", None)
          print(f"    {fmt_gains(kp, ki, pid.kf)}")
          chosen = selection(constants(HG / "selection.py").get("BUILD_ID")).get("gain_profile")
          want = chosen if chosen in profiles else constants(HG / "beta_config.py").get("DEFAULT_GAIN_PROFILE")
          if p != want:
            print(f"    profile {want} is set; it loads at the next start (sudo reboot while parked)")
    else:
      print("  car                no CarParams yet (turn the ignition on)")
  except Exception as e:  # noqa: BLE001 - report and continue; this part is optional
    print(f"  CarParams          not readable here ({type(e).__name__})")
  try:
    import cereal.messaging as messaging
    sm = messaging.SubMaster(["pandaStates"])
    end = time.monotonic() + 3
    while time.monotonic() < end and not sm.updated["pandaStates"]:
      sm.update(100)
    if sm.updated["pandaStates"] and len(sm["pandaStates"]):
      ps = sm["pandaStates"][0]
      print(f"  {'Panda':<19}{ps.safetyModel} / {ps.safetyParam}, ignition {'on' if ps.ignitionLine or ps.ignitionCan else 'off'}, "
            f"controls allowed {'yes' if ps.controlsAllowed else 'no'}, faults {', '.join(str(f) for f in ps.faults) or 'none'}")
    else:
      print("  Panda              no pandaStates in 3 s (openpilot not running?)")
  except Exception as e:  # noqa: BLE001
    print(f"  Panda              not readable here ({type(e).__name__})")


def main():
  if not (HG / "beta_config.py").is_file():
    print(f"No HG beta found in {ROOT}.")
    return 1
  if LIVE_CHILD:
    live(constants(HG / "beta_config.py").get("GAIN_PROFILES") or {})
    return 0
  print("HG settings (read only: no files changed, no CAN sent)\n")
  build = constants(HG / "selection.py").get("BUILD_ID")
  sel = install(build)
  profiles = comma_side(sel)
  firmware()
  print("\nLive", flush=True)
  # In a child process: a capnp or messaging error can abort Python outright.
  try:
    r = subprocess.run([sys.executable, "-B", os.path.abspath(__file__), "--live-child"],
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=20)
    for line in r.stdout.splitlines():
      if line.startswith("@changed "):
        changed.append(line[9:])
      elif line.strip():
        print(line)
    if r.returncode:
      print(f"  (live part stopped, exit {r.returncode}; the sections above are complete)")
  except subprocess.TimeoutExpired:
    print("  (live part timed out; the sections above are complete)")
  print()
  if changed:
    print("RESULT: differs from the expected v0.4.3 settings in: " + ", ".join(changed))
  else:
    print("RESULT: everything matches the expected v0.4.3 settings.")
  return 0


if __name__ == "__main__":
  sys.exit(main())
