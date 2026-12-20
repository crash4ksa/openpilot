"""v0.4.1 image pin (dual SPAS + LKAS, LKAS button on release, mode hold)."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PORT = ROOT.parent
FW_041 = "d7c9885020ecb50a29d27adf07f186fb251f5e74f5ca75168416669d988500c8"


def test_image_and_manifests_are_v041():
  image = (ROOT / "panda/board/obj/panda.bin.signed").read_bytes()
  assert hashlib.sha256(image).hexdigest() == FW_041 and b"HG-DUAL-SPAS-LKAS-v0.4.1" in image and len(image) == 77144
  for m in (PORT / "manifest.json", ROOT / "manifest.json"):
    assert json.loads(m.read_text())["firmware"]["sha256"] == FW_041
  assert f'FW_041 = "{FW_041}"' in (PORT / "tools/hg_settings.py").read_text()
