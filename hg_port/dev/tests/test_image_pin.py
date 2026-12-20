"""The shipped image (current: v0.4.2, dual SPAS + LKAS, follow-the-hand override)."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PORT = ROOT.parent
FW = "14595c60aa74fc8ee4ed59243d4c7fd7544c7209ab590422708b22ed2c162fad"


def test_image_and_manifests():
  image = (ROOT / "panda/board/obj/panda.bin.signed").read_bytes()
  assert hashlib.sha256(image).hexdigest() == FW and b"HG-DUAL-SPAS-LKAS-v0.4.2" in image and len(image) == 77372
  for m in (PORT / "manifest.json", ROOT / "manifest.json"):
    assert json.loads(m.read_text())["firmware"]["sha256"] == FW
  assert f'FW_042 = "{FW}"' in (PORT / "tools/hg_settings.py").read_text()
