"""Explicit beta selection, read once by passive fingerprinting."""
import json
from pathlib import Path

BUILD_ID = "HG-LATERAL-BETA-0.3.10"

def selection_path():
  # /data/openpilot/opendbc_repo/opendbc/car/hyundai_hg -> /data
  return Path(__file__).resolve().parents[5] / "azera-hg-beta-state" / "selection.json"

def beta_selected(path=None):
  try:
    data = json.loads((Path(path) if path is not None else selection_path()).read_text())
    return data.get("build_id") == BUILD_ID and data.get("enabled") is True
  except (OSError, ValueError, AttributeError):
    return False

