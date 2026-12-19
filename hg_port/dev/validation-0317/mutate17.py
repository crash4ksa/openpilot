#!/usr/bin/env python3
"""v0.3.17 mutation checks: each new rule weakened in a copy of hg_port/dev, then the
behaviour tests run (config/text tests deselected)."""
import shutil, subprocess, sys, tempfile
from pathlib import Path
DEV = Path(__file__).resolve().parents[1]
H = 'opendbc_repo/opendbc/safety/modes/hyundai_hg.h'
C = 'opendbc_repo/opendbc/car/hyundai_hg/hg_controller.py'
S = 'opendbc_repo/opendbc/car/hyundai_hg/carstate.py'
A = 'forward_audit.py'
M = [
 ("floor also when not engaged (fw)", H, "  } else if (!controls_allowed) {\n    floor = false;", "  } else if (false) {\n    floor = false;"),
 ("floor dropped at disarm with the request still on (fw)", H, "  if (hg_last_request) {\n    floor = true;", "  if (false) {\n    floor = true;"),
 ("brake window 50 ms (fw)", H, "#define HG_BRAKE_DISAGREE_US 200000U", "#define HG_BRAKE_DISAGREE_US 50000U"),
 ("brake window 20 s (fw)", H, "#define HG_BRAKE_DISAGREE_US 200000U", "#define HG_BRAKE_DISAGREE_US 20000000U"),
 ("no arm settle (host)", C, "self.arm_settle_us = FLOOR_SETTLE_US if self.max_wheel_raw() < ARM_SETTLE_MAX_SPEED_RAW else 0", "self.arm_settle_us = 0"),
 ("arm settle 150 ms (host)", C, "self.arm_settle_us = FLOOR_SETTLE_US if", "self.arm_settle_us = 150_000 if"),
 ("arm settle at any speed (host)", C, "if self.max_wheel_raw() < ARM_SETTLE_MAX_SPEED_RAW else 0", "if True else 0"),
 ("brake window 50 ms (controller)", C, "BRAKE_DISAGREE_US = int(cfg.BRAKE_DISAGREE_S * 1e6)", "BRAKE_DISAGREE_US = 50_000"),
 ("brake window 50 ms (carstate)", S, "int(BRAKE_DISAGREE_S * 1e9)", "50_000_000"),
 ("audit floors copies when not engaged", A, "    if self.firmware_revision >= 17:\n      return data", "    if False:\n      return data"),
 ("audit ignores request echoes", A, "      self.last_request = stamp", "      pass"),
]
TESTS = ['tests/test_v0317.py', 'tests/test_v0316.py', 'tests/test_v0315.py', 'tests/test_v0314.py',
         'tests/test_driver_pause.py', 'tests/test_camera_free.py', 'tests/test_zero_speed.py']
out = []
for name, rel, a, b in M:
  with tempfile.TemporaryDirectory() as d:
    w = Path(d) / 'dev'
    shutil.copytree(DEV, w, ignore=shutil.ignore_patterns('__pycache__', '.pytest_cache'))
    f = w / rel; s = f.read_text()
    assert s.count(a) == 1, name
    f.write_text(s.replace(a, b))
    r = subprocess.run([sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider', '-x', *TESTS,
                        '-k', 'not config_and_firmware_agree'],
                       cwd=w, env={'PYTHONPATH': 'opendbc_repo:.', 'PYTHONDONTWRITEBYTECODE': '1', 'PATH': '/usr/bin:/bin:/usr/local/bin'},
                       capture_output=True, text=True, timeout=1200)
    last = [l for l in r.stdout.splitlines() if l.startswith('FAILED')][:1]
    verdict = 'KILLED' if r.returncode else 'SURVIVED'
    out.append(f"{verdict:9s} {name}" + (f"  <- {last[0].split(' - ')[0].replace('FAILED ','')}" if last else ''))
    print(out[-1], flush=True)
(Path(__file__).resolve().parent / 'mutation-checks-rerun.txt').write_text('\n'.join(out) + '\n')
