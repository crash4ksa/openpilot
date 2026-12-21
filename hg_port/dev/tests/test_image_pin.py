"""The shipped image (current: v0.4.3, dual SPAS + LKAS, follow-the-hand override)."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PORT = ROOT.parent
FW = "dba352b4f770d5a00a7271f263d6781ebbfb61e4263802b8d1e3e4c2f2cbae20"


def test_image_and_manifests():
  image = (ROOT / "panda/board/obj/panda.bin.signed").read_bytes()
  assert hashlib.sha256(image).hexdigest() == FW and b"HG-DUAL-SPAS-LKAS-v0.4.3" in image and len(image) == 77444
  for m in (PORT / "manifest.json", ROOT / "manifest.json"):
    assert json.loads(m.read_text())["firmware"]["sha256"] == FW
  assert f'FW_043 = "{FW}"' in (PORT / "tools/hg_settings.py").read_text()
