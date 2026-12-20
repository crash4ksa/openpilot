#!/usr/bin/env python3
"""Copy the dev tree's shipped files to the checkout root and refresh the records.

  python3 hg_port/dev/sync_to_root.py --check    report differences only
  python3 hg_port/dev/sync_to_root.py            copy and update

The port changes 29 files of sunnypilot (listed in hg_port/manifest.json). Their
source of truth is this dev tree, where the tests run:
  hg_port/dev/<path>        opendbc_repo/... and panda/board/obj/panda.bin.signed
  hg_port/dev/host/<path>   selfdrive/..., sunnypilot/..., system/...
This script copies each one to <checkout>/<path>, refreshes hg_port/dev/payload
(the subset the tests compare) and the hashes in hg_port/manifest.json and
hg_port/dev/manifest.json. Build a new firmware first with build_firmware.sh and
copy its output to hg_port/dev/panda/board/obj/panda.bin.signed.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil

DEV = Path(__file__).resolve().parent
PORT = DEV.parent
ROOT = PORT.parent
FW = "panda/board/obj/panda.bin.signed"


def sha(p):
  return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def source(rel):
  for cand in (DEV / rel, DEV / "host" / rel):
    if cand.is_file():
      return cand
  raise SystemExit(f"ERROR: {rel} is not in the dev tree")


def main():
  p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  p.add_argument("--check", action="store_true")
  a = p.parse_args()
  manifest_path = PORT / "manifest.json"
  m = json.loads(manifest_path.read_text())
  changes = []
  for e in m["files"]:
    rel, src = e["path"], source(e["path"])
    dst = ROOT / rel
    if not dst.is_file() or sha(src) != sha(dst):
      changes.append(rel)
      if not a.check:
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src, dst)
    e["after_sha256"] = sha(src)
    pay = DEV / "payload" / rel
    if pay.is_file() and sha(pay) != sha(src):
      changes.append("hg_port/dev/payload/" + rel)
      if not a.check:
        shutil.copyfile(src, pay)
  fw = (DEV / FW).read_bytes()
  found = re.search(rb"HG-(?:BETA384|DUAL-SPAS-LKAS)-[ -~]*?-(?:DEBUG|RELEASE)", fw)
  m["firmware"].update(sha256=sha(DEV / FW), bytes=len(fw), version=found.group().decode() if found else None)
  if a.check:
    print("\n".join(changes) if changes else "in sync: the checkout matches the dev tree")
    return
  manifest_path.write_text(json.dumps(m, indent=2) + "\n")
  dev_manifest = DEV / "manifest.json"
  dm = json.loads(dev_manifest.read_text())
  for e in dm["files"]:
    e["after_sha256"] = sha(DEV / "payload" / e["path"])
  dm["firmware"].update(sha256=m["firmware"]["sha256"], bytes=m["firmware"]["bytes"], version=m["firmware"]["version"])
  dev_manifest.write_text(json.dumps(dm, indent=2) + "\n")
  print(f"synced {len(changes)} file(s)" + (": " + ", ".join(changes) if changes else ""))
  print(f"firmware {m['firmware']['version']} {m['firmware']['sha256']}")


if __name__ == "__main__":
  main()
