"""Explicit beta selection, read once by passive fingerprinting."""
import json
from pathlib import Path

BUILD_ID = "HG-LATERAL-BETA-0.3.15"

def selection_path():
  # /data/openpilot/opendbc_repo/opendbc/car/hyundai_hg -> /data
  return Path(__file__).resolve().parents[5] / "azera-hg-beta-state" / "selection.json"

def _record(path=None):
  try:
    data = json.loads((Path(path) if path is not None else selection_path()).read_text())
  except (OSError, ValueError):
    return None
  return data if isinstance(data, dict) and data.get("build_id") == BUILD_ID else None

def beta_selected(path=None):
  data = _record(path)
  return data is not None and data.get("enabled") is True

def selected_gain_profile(path=None):
  """Profile name stored by `restore.py --profile`, or None.

  beta_config.gain_profile() maps None or an unknown name to the default.
  """
  data = _record(path)
  value = data.get("gain_profile") if data is not None else None
  return value if isinstance(value, str) else None
