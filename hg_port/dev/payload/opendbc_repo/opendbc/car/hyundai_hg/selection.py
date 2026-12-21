"""Beta selection, read once by passive fingerprinting.

0.3.18: steering is on by default, so a link install (installer.comma.ai)
needs no SSH step. The selection record only turns it off:

  no record file                      -> lateral beta (on by default)
  a record with "enabled": true       -> lateral beta, from any build
  any other record                    -> read-only (dashcam)
    ("enabled": false from hg_enable.py --disable or restore.py --disable,
     a missing or non-boolean "enabled", or a file that cannot be read)

An unreadable or malformed record keeps the car read-only: someone wrote it,
and we cannot tell whether they meant to turn steering off. Steering still
needs a physical LKAS press, and the Panda still refuses to transmit without
healthy MDPS feedback on the isolated bus.
"""
import json
from pathlib import Path

BUILD_ID = "HG-DUAL-SPAS-LKAS-0.4.3"
ENABLED_BY_DEFAULT = True

_MISSING = object()

def selection_path():
  # /data/openpilot/opendbc_repo/opendbc/car/hyundai_hg -> /data
  return Path(__file__).resolve().parents[5] / "azera-hg-beta-state" / "selection.json"

def _load(path=None):
  """The record as stored: _MISSING when there is no file, None when it can't be read."""
  p = Path(path) if path is not None else selection_path()
  try:
    data = json.loads(p.read_text())
  except FileNotFoundError:
    return _MISSING
  except (OSError, ValueError):
    return None
  return data if isinstance(data, dict) else None

def _record(path=None):
  data = _load(path)
  return data if isinstance(data, dict) and data.get("build_id") == BUILD_ID else None

def beta_selected(path=None):
  data = _load(path)
  if data is _MISSING:
    return ENABLED_BY_DEFAULT
  return isinstance(data, dict) and data.get("enabled") is True

def spas_override(path=None):
  """0.4.2: what SPAS does while the driver steers: "follow" (default) or "exit"
  (request 2, as v0.4.1). Set with `hg_enable.py --spas-override`; any build."""
  data = _load(path)
  return "exit" if isinstance(data, dict) and data.get("spas_override") == "exit" else "follow"

def selected_gain_profile(path=None):
  """Profile name stored by `hg_enable.py --profile` for this build, or None.

  beta_config.gain_profile() maps None or an unknown name to the default.
  """
  data = _record(path)
  value = data.get("gain_profile") if data is not None else None
  return value if isinstance(value, str) else None
