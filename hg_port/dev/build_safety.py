"""Compile HG against the real pinned safety dispatcher for host-only tests."""

from pathlib import Path
import subprocess


PACKAGE = Path(__file__).resolve().parent
WRAPPER = r'''
#include <stdbool.h>
#include "opendbc/safety/board/fake_stm.h"
#include "opendbc/safety/board/can.h"
#include "opendbc/safety/board/faults.h"
#include "opendbc/safety/safety.h"
#include "opendbc/safety/board/drivers/can_common.h"
#include "opendbc/safety/tests/libsafety/safety_helpers.h"

void select_hg_for_host_test(uint16_t parameter) {
  set_safety_hooks(SAFETY_HYUNDAI_HG, parameter);
  mads_set_system_state(false, false, false);
}

bool hg_host_test_ready(void) { return hg_ready(); }
#ifdef HG_HANDOVER_US  // dual 0.4.0 only; older sources compiled by comparison tests lack these
bool hg_host_test_spas_mode(void) { return hg_spas_mode; }
bool hg_host_test_handover(void) { return hg_handover_pending; }
#endif
void set_safety_mode_cnt(unsigned int value) { safety_mode_cnt = value; }
'''


def build(opendbc_root, destination):
  destination = Path(destination)
  destination.mkdir(parents=True, exist_ok=True)
  source = destination / "hg_safety_host.c"
  library = destination / "hg_safety_host.so"
  source.write_text(WRAPPER)
  subprocess.run([
    "gcc", "-shared", "-fPIC", "-Wall", "-Wextra", "-Werror", "-nostdlib",
    "-fno-builtin", "-std=gnu11", "-Wfatal-errors", "-Wno-pointer-to-int-cast",
    "-I", str(Path(opendbc_root).resolve()), "-I", str(PACKAGE),
    "-I", str(PACKAGE / "panda"),
    str(source), "-o", str(library),
  ], check=True, capture_output=True, text=True)
  return library
