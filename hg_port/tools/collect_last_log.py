#!/usr/bin/env python3
"""Archive every available rlog/qlog segment of the latest driven route.

Read-only with respect to the car, installation, Params and source logs.
No CAN publisher, Panda API, controls/selection change or log deletion.
Raw compressed logs are copied byte-for-byte; no time/message/ID filtering.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import warnings
import zipfile

REVISION = 2
MIB = 1024 * 1024
SEGMENT = re.compile(r"^(.+)--([0-9]+)$")
LOG_NAMES = {"rlog", "rlog.zst", "rlog.bz2", "qlog", "qlog.zst", "qlog.bz2"}
CODE_FILES = (
  "selfdrive/car/card.py", "selfdrive/car/car_specific.py",
  "opendbc_repo/opendbc/car/hyundai_hg/hg_controller.py",
  "opendbc_repo/opendbc/car/hyundai_hg/carcontroller.py",
  "opendbc_repo/opendbc/car/hyundai_hg/carstate.py",
  "opendbc_repo/opendbc/car/hyundai_hg/interface.py",
  "opendbc_repo/opendbc/car/hyundai_hg/selection.py",
  "opendbc_repo/opendbc/car/hyundai_hg/beta_config.py",
  "opendbc_repo/opendbc/safety/modes/hyundai_hg.h",
)


def utc():
  return datetime.now(timezone.utc).isoformat()


def signature(st):
  return st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns


def reader_or_reexec(repo, required, notices):
  """Recover the installed Python environment; never silently guess a route."""
  try:
    from openpilot.tools.lib.logreader import LogReader
    return LogReader
  except Exception as initial_error:
    problem = f"{type(initial_error).__name__}: {initial_error}"
  if os.environ.get("HG_FULL_LOG_ENV_REEXEC") != "1":
    candidates = [repo / ".venv/bin/python", repo / ".venv/bin/python3",
                  Path("/usr/local/venv/bin/python"), Path("/usr/local/venv/bin/python3"),
                  Path("/usr/local/pyenv/shims/python3"), Path.home() / ".pyenv/shims/python3"]
    if os.environ.get("VIRTUAL_ENV"):
      candidates.insert(0, Path(os.environ["VIRTUAL_ENV"]) / "bin/python")
    for directory in (Path("/usr/local/pyenv/versions"), Path.home() / ".pyenv/versions"):
      if directory.is_dir():
        candidates.extend(sorted(directory.glob("*/bin/python3")))
    env = dict(os.environ)
    env["PYTHONPATH"] = os.pathsep.join([str(repo), str(repo.parent), env.get("PYTHONPATH", "")])
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    probe = "from openpilot.tools.lib.logreader import LogReader; from openpilot.common.params import Params; print('HG_LOG_ENV_OK')"
    tried = set()
    for candidate in candidates:
      # Do not resolve symlinks: virtualenv and system executables may point
      # to the same binary while using different Python package locations.
      name = str(candidate)
      if name in tried or not candidate.is_file() or not os.access(candidate, os.X_OK):
        continue
      tried.add(name)
      try:
        check = subprocess.run([name, "-c", probe], cwd=repo, env=env, capture_output=True, text=True, timeout=15)
      except (OSError, subprocess.TimeoutExpired):
        continue
      if check.returncode == 0 and "HG_LOG_ENV_OK" in check.stdout:
        print("USING_INSTALLED_PYTHON:", name, flush=True)
        env["HG_FULL_LOG_ENV_REEXEC"] = "1"
        env["PATH"] = str(candidate.parent) + os.pathsep + env.get("PATH", "")
        os.execve(name, [name, str(Path(__file__).resolve()), *sys.argv[1:]], env)
  if required:
    raise RuntimeError("Cannot decode qlogs in this Python environment (" + problem + "). "
      "No archive was made. Open your usual interactive comma SSH shell, cd /data/openpilot, "
      "and run this script there. Do not install or upgrade packages to collect logs.")
  notices.append("QLOG_READER_UNAVAILABLE_FOR_EXPLICIT_ROUTE: " + problem)
  return None


def discover(roots, notices):
  """Combine internal/external roots, keeping the freshest duplicate file."""
  routes = {}
  visited = set()
  for root in roots:
    root = root.expanduser().resolve()
    if root in visited or not root.is_dir():
      continue
    visited.add(root)
    for folder in root.iterdir():
      match = SEGMENT.fullmatch(folder.name)
      if not match or not folder.is_dir():
        continue
      name, number = match.group(1), int(match.group(2))
      if "/" in name or name in (".", ".."):
        continue
      logs = []
      try:
        for path in folder.iterdir():
          if path.name in LOG_NAMES and path.is_file():
            st = path.stat()
            logs.append({"path": path, "name": path.name, "segment": number,
                         "bytes": st.st_size, "mtime_ns": st.st_mtime_ns,
                         "discovered_signature": signature(st)})
      except OSError as error:
        notices.append(f"DISCOVERY_ERROR {folder}: {error}")
      if not logs:
        continue
      route = routes.setdefault(name, {"name": name, "mtime_ns": 0, "segments": {}, "folders": set()})
      route["folders"].add(str(folder))
      files = route["segments"].setdefault(number, {})
      for entry in logs:
        prior = files.get(entry["name"])
        if prior is not None and prior["path"] != entry["path"]:
          notices.append(f"DUPLICATE {name}--{number}/{entry['name']}: using newest copy")
        if prior is None or (entry["mtime_ns"], entry["bytes"]) > (prior["mtime_ns"], prior["bytes"]):
          files[entry["name"]] = entry
        route["mtime_ns"] = max(route["mtime_ns"], entry["mtime_ns"])
  return routes


def route_activity(route, reader, notices):
  """Use qlogs only to avoid selecting a later parked/reboot-only session."""
  scanned = 0
  uncertain = False
  stats = {"qlogs_scanned": 0, "car_state_samples": 0, "max_speed_kph": 0.0,
           "enabled_samples": 0, "lateral_active_samples": 0}
  for number in sorted(route["segments"], reverse=True):
    files = route["segments"][number]
    candidates = [files[n] for n in ("qlog.zst", "qlog.bz2", "qlog") if n in files and files[n]["bytes"]]
    if not candidates:
      uncertain = True
      continue
    path = candidates[0]["path"]
    scanned += 1
    stats["qlogs_scanned"] = scanned
    with warnings.catch_warnings(record=True) as caught:
      warnings.simplefilter("always")
      try:
        for event in reader(str(path), sources=[], only_union_types=True):
          name = event.which()
          if name == "carState":
            speed = float(event.carState.vEgo)
            stats["car_state_samples"] += 1
            stats["max_speed_kph"] = max(stats["max_speed_kph"], speed * 3.6)
            if speed > 1.0:
              return "recorded_movement", str(path), stats
          if name == "carControl" and bool(event.carControl.latActive):
            stats["lateral_active_samples"] += 1
            return "recorded_lateral_active", str(path), stats
          if name == "selfdriveState" and bool(event.selfdriveState.enabled):
            stats["enabled_samples"] += 1
            return "recorded_enabled", str(path), stats
      except Exception as error:
        uncertain = True
        notices.append(f"QLOG_SCAN_ERROR {path}: {type(error).__name__}: {error}; raw file will be retained if selected")
      finally:
        for w in caught:
          uncertain = True
          notices.append(f"QLOG_SCAN_WARNING {path}: {w.message}; raw bytes are not filtered")
  if not scanned or uncertain:
    return "activity_unconfirmed", None, stats
  return None, None, stats


def choose_route(routes, requested, reader, notices):
  ordered = sorted(routes.values(), key=lambda r: r["mtime_ns"], reverse=True)
  if requested:
    if requested not in routes:
      raise RuntimeError("Requested route was not found: " + requested)
    return routes[requested], {"method": "explicit_route"}
  scanned = []
  if reader is not None:
    for index, route in enumerate(ordered):
      print("CHECKING_ROUTE:", route["name"], "segments=", len(route["segments"]), flush=True)
      reason, source, stats = route_activity(route, reader, notices)
      scanned.append({"route": route["name"], "result": reason or "no_activity_observed", **stats})
      if reason == "activity_unconfirmed":
        notices.append("ACTIVITY_UNCONFIRMED " + route["name"] + ": no positive movement/enable evidence; continue scanning older routes")
        print("SKIP_UNCONFIRMED:", route["name"], json.dumps(stats), flush=True)
        continue
      if reason:
        print("CONFIRMED_DRIVING_ROUTE:", route["name"], reason, json.dumps(stats), flush=True)
        return route, {"method": "latest_with_recorded_activity", "evidence": reason,
                       "evidence_qlog": source, "newer_routes_without_confirmed_activity": index,
                       "scan_results": scanned}
      print("SKIP_PARKED:", route["name"], json.dumps(stats), flush=True)
  raise RuntimeError("No route with decoded movement or engagement was confirmed. No archive was made. "
    "Send the CHECKING_ROUTE/SKIP lines. An exact --route remains available for a deliberate manual selection.")


def current_context(repo):
  context = {"captured_at_utc": utc(), "scope": "Current state at collection; not necessarily historical route settings",
             "python_executable": sys.executable}
  attachments = {}
  for cmd, key in ((["git", "rev-parse", "HEAD"], "git_head"), (["git", "branch", "--show-current"], "git_branch")):
    try:
      result = subprocess.run(cmd, cwd=repo, capture_output=True, text=True, timeout=5, check=False)
      context[key] = result.stdout.strip() if result.returncode == 0 else "unavailable"
    except (OSError, subprocess.TimeoutExpired):
      context[key] = "unavailable"
  try:
    from openpilot.common.params import Params
    params = Params()
    context["params"] = {key: params.get_bool(key) for key in (
      "IsOnroad", "OffroadMode", "JoystickDebugMode", "DisengageOnAccelerator", "Mads", "MadsUnifiedEngagementMode")}
    raw = params.get("CarParams")
    if raw:
      from cereal import car
      with car.CarParams.from_bytes(raw) as cp:
        context["carParams"] = {"carFingerprint": cp.carFingerprint, "dashcamOnly": cp.dashcamOnly,
          "passive": cp.passive, "openpilotLongitudinalControl": cp.openpilotLongitudinalControl,
          "safetyConfigs": [s.to_dict() for s in cp.safetyConfigs]}
  except Exception as error:
    context["params_error"] = f"{type(error).__name__}: {error}"
  state_dir = repo.parent / "azera-hg-beta-state"
  for name in ("selection.json", "state.json"):
    try:
      obj = json.loads((state_dir / name).read_text())
      context[name] = obj if name == "selection.json" else {k: obj.get(k) for k in ("status", "package_version", "base_commit", "files")}
    except (OSError, ValueError) as error:
      context[name + "_error"] = str(error)
  context["file_sha256"] = {}
  for relative in CODE_FILES + ("panda/board/obj/panda.bin.signed",):
    path = repo / relative
    try:
      data = path.read_bytes()
      context["file_sha256"][relative] = hashlib.sha256(data).hexdigest()
      if relative in CODE_FILES:
        attachments["current_installation/" + relative] = data
    except OSError as error:
      context.setdefault("file_errors", {})[relative] = str(error)
  return context, attachments


def plan_parts(entries, limit):
  parts = []
  size = 0
  for entry in entries:
    if not parts or (parts[-1] and size + entry["bytes"] > limit):
      parts.append([])
      size = 0
    parts[-1].append(entry)
    size += entry["bytes"]
  return parts


def copy_log(archive, entry, name):
  digest = hashlib.sha256()
  copied = 0
  with entry["path"].open("rb") as source:
    before = os.fstat(source.fileno())
    # Copy exactly the discovered prefix. An actively growing file is labelled
    # in the manifest rather than silently represented as a closed complete log.
    remaining = entry["bytes"]
    with archive.open(name, "w", force_zip64=True) as target:
      while remaining:
        chunk = source.read(min(MIB, remaining))
        if not chunk:
          raise RuntimeError("Source was truncated during collection: " + str(entry["path"]))
        target.write(chunk)
        digest.update(chunk)
        copied += len(chunk)
        remaining -= len(chunk)
    after = os.fstat(source.fileno())
  try:
    path_after = signature(entry["path"].stat())
  except OSError:
    path_after = None
  changed = (signature(before) != tuple(entry["discovered_signature"]) or
             signature(after) != signature(before) or path_after != signature(after))
  return {"source": str(entry["path"]), "archive_path": name, "bytes": copied,
          "sha256": digest.hexdigest(), "source_changed_during_collection": changed,
          "source_size_at_open": before.st_size, "source_size_after_copy": after.st_size}


def archive_route(route, output, part_mb, context, attachments, selection, notices, roots):
  entries = [entry for number, files in sorted(route["segments"].items()) for _, entry in sorted(files.items())]
  numbers = sorted(route["segments"])
  missing = sorted(set(range(numbers[-1] + 1)) - set(numbers))
  missing_rlogs = [n for n, files in sorted(route["segments"].items())
                  if not any(k.startswith("rlog") and e["bytes"] for k, e in files.items())]
  if missing:
    notices.append("MISSING_SEGMENTS: " + ",".join(map(str, missing)))
  if missing_rlogs:
    notices.append("MISSING_NONEMPTY_RLOG: " + ",".join(map(str, missing_rlogs)))
  lock_paths = [str(p) for folder in route["folders"] for p in Path(folder).glob("*.lock")]
  context_bytes = sum(len(b) for b in attachments.values())
  reserve = max(4 * MIB, len(entries) * 2048 + context_bytes)
  limit = max(MIB, int(part_mb * MIB) - reserve)
  parts = plan_parts(entries, limit)
  required = sum(e["bytes"] for e in entries) + len(parts) * reserve + 64 * MIB
  output.parent.mkdir(parents=True, exist_ok=True)
  if shutil.disk_usage(output.parent).free < required:
    raise RuntimeError(f"Not enough free space: need about {required / MIB:.1f} MiB for full source logs plus reserve")
  output.mkdir(exist_ok=False)
  records = []
  archives = [f"HG_Full_Log_{i:03d}.zip" for i in range(1, len(parts) + 1)]
  started = utc()
  print("ROUTE:", route["name"], flush=True)
  print("ALL_AVAILABLE_SEGMENTS:", len(numbers), "RANGE:", numbers[0], "..", numbers[-1], flush=True)
  print("SOURCE_MiB:", round(sum(e["bytes"] for e in entries) / MIB, 1), "ZIP_PARTS:", len(parts), flush=True)
  for index, files in enumerate(parts):
    part_name = archives[index]
    partial = output / (part_name + ".partial")
    print("PACKING:", part_name, flush=True)
    with zipfile.ZipFile(partial, "x", compression=zipfile.ZIP_STORED, allowZip64=True) as archive:
      for entry in files:
        name = f"logs/{route['name']}--{entry['segment']}/{entry['name']}"
        print("COPY:", name, f"{entry['bytes']/MIB:.1f} MiB", flush=True)
        records.append(dict(copy_log(archive, entry, name), part=part_name, segment=entry["segment"]))
  # Detect files appended after their copy and any new segment appearing while
  # archiving. No automatic restart; preserve the exact labelled snapshot.
  after = discover(roots, [])
  latest = after.get(route["name"])
  discovered_set = {(e["segment"], e["name"], tuple(e["discovered_signature"])) for e in entries}
  final_set = set() if latest is None else {(n, e["name"], tuple(e["discovered_signature"]))
                    for n, files in latest["segments"].items() for e in files.values()}
  changed = discovered_set != final_set or any(e["source_changed_during_collection"] for e in records)
  is_newest = route["mtime_ns"] == max((r["mtime_ns"] for r in discover(roots, []).values()), default=route["mtime_ns"])
  may_be_active = bool(lock_paths or (context.get("params", {}).get("IsOnroad") and is_newest))
  if changed:
    notices.append("SOURCE_CHANGED: this is a snapshot; source files grew/changed or a new segment appeared")
  if may_be_active:
    notices.append("ROUTE_MAY_STILL_BE_RECORDING: final compressed stream may be unfinished; raw bytes were retained")
  status = "PARTIAL_SOURCE" if missing or missing_rlogs else "ACTIVE_SNAPSHOT" if changed or may_be_active else "ALL_AVAILABLE_FILES_COPIED"
  manifest = {"tool": Path(__file__).name, "revision": REVISION, "started_utc": started, "finished_utc": utc(),
    "status": status, "route": route["name"], "selection": selection, "segments": numbers,
    "missing_segments": missing, "segments_without_nonempty_rlog": missing_rlogs,
    "source_changed": changed, "route_may_be_active": may_be_active, "observed_lock_files": lock_paths,
    "scope": "Every available rlog/qlog file in the selected route; no time/stream/CAN-ID filter. No camera video files.",
    "source_integrity": "Byte hashes verify copied bytes; raw Cap'n Proto/compression validity is not asserted.",
    "can_tx_by_tool": 0, "original_logs_modified": False, "archives": archives,
    "files": records, "current_context": context, "notices": notices}
  metadata = (json.dumps(manifest, indent=2) + "\n").encode()
  readme = ("Raw complete-route collection (all available log segments).\n"
            "Read manifest.json for missing files, active snapshots, source warnings and current-installation scope.\n"
            "All ZIP parts belong together. Original compressed files are unchanged; no video files are included.\n"
            "The collector makes no control changes and publishes no CAN.\n").encode()
  checksums = []
  for name in archives:
    partial = output / (name + ".partial")
    with zipfile.ZipFile(partial, "a", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as archive:
      archive.writestr("manifest.json", metadata)
      archive.writestr("README.txt", readme)
      for relative, data in attachments.items():
        archive.writestr(relative, data)
    final = output / name
    partial.rename(final)
    h = hashlib.sha256()
    with final.open("rb") as stream:
      for chunk in iter(lambda: stream.read(MIB), b""):
        h.update(chunk)
    checksums.append(f"{h.hexdigest()}  {name}")
    print("SAVED:", final, "MiB=", round(final.stat().st_size / MIB, 1), flush=True)
    if final.stat().st_size > part_mb * MIB:
      print("NOTE: one source file exceeded the requested part size; it was kept whole.", flush=True)
  (output / "SHA256SUMS.txt").write_text("\n".join(checksums) + "\n")
  (output / "manifest.json").write_bytes(metadata)
  return manifest


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--log-root", action="append", type=Path, help="Additional/explicit log root (repeatable)")
  parser.add_argument("--route", help="Choose an exact route rather than automatic latest-driven selection")
  parser.add_argument("--output-dir", type=Path, help="New output folder; existing folders are never overwritten")
  parser.add_argument("--part-mb", type=int, default=200, help="Approximate maximum ZIP size in MiB (default 200)")
  parser.add_argument("--repo", type=Path, default=Path("/data/openpilot"))
  parser.add_argument("--host", default="COMMA_IP", help="Address printed in Windows download command only")
  args = parser.parse_args()
  if not 16 <= args.part_mb <= 450:
    parser.error("--part-mb must be between 16 and 450")
  print("HG_FULL_LOG_COLLECTOR_REVISION:", REVISION, flush=True)
  print("Reading existing files only. No CAN transmission or control changes.", flush=True)
  sys.path[:0] = [str(args.repo), str(args.repo.parent)]
  notices = []
  LogReader = reader_or_reexec(args.repo, required=not bool(args.route), notices=notices)
  roots = args.log_root
  if not roots:
    roots = [Path("/data/media/0/realdata"), Path("/data/media/realdata")]
    try:
      from openpilot.system.hardware.hw import Paths
      roots.extend([Path(Paths.log_root()), Path(Paths.log_root_external())])
    except Exception as error:
      notices.append("LOG_ROOT_API_UNAVAILABLE: " + str(error))
  routes = discover(roots, notices)
  if not routes:
    raise RuntimeError("No rlog/qlog segment files found in " + ", ".join(map(str, roots)))
  route, selection = choose_route(routes, args.route, LogReader, notices)
  context, attachments = current_context(args.repo)
  output = args.output_dir or args.repo.parent / ("HG_FULL_LOG_" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ"))
  output = output.expanduser().resolve()
  manifest = archive_route(route, output, args.part_mb, context, attachments, selection, notices, roots)
  for notice in notices:
    print("NOTE:", notice, flush=True)
  print("STATUS:", manifest["status"], flush=True)
  print("OUTPUT_DIR:", output, flush=True)
  print("DOWNLOAD_WINDOWS: run this in Windows PowerShell, not inside comma SSH:", flush=True)
  print(f'scp -r "comma@{args.host}:{output}" .', flush=True)
  print("Upload all HG_Full_Log_*.zip files from that downloaded folder.", flush=True)


if __name__ == "__main__":
  try:
    main()
  except KeyboardInterrupt:
    print("STOPPED: source logs unchanged; an unfinished output may have .partial suffixes.", file=sys.stderr)
    sys.exit(130)
  except Exception as error:
    print(f"ERROR: {type(error).__name__}: {error}", file=sys.stderr)
    print("Source logs were not modified. Any .partial files are unfinished outputs.", file=sys.stderr)
    sys.exit(1)
