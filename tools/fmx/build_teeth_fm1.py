#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Teeth for the FM-1: Ravel's FM-1 build (tools/build_fm1.py: platform, loader, checks, package) with Teeth's app
(firmware/app/fmx/fm1/teeth_fm1_app.c) in place of Ravel's, into build/teeth_fm1/Teeth-FM1.fwsc.
Needs what build_fm1.py needs: JIELI_TOOLCHAIN (tools/get_toolchain.sh) and AC79_SDK (tools/get_ac79_files.sh).
  python3 tools/fmx/build_teeth_fm1.py [-D NAME=VALUE ...]      (e.g. -D DDN=16384: a bench of another size)"""
import os, sys
from pathlib import Path
SRC = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SRC / "tools"))
os.environ.setdefault("JIELI_DOCKER", "0")
import build_fm1 as B  # noqa: E402

defs = [a for i, a in enumerate(sys.argv[1:]) if sys.argv[i] == "-D"]
sys.argv = [sys.argv[0]]
B.O2_UNITS = [(B.APP / "fmx" / "fm1" / "teeth_fm1_app.c", "rv_app.o")]
B.OUT = SRC / "build" / "teeth_fm1"
B.LDR = B.OUT / "loader"
B.PRODUCT = "FM-1_84"                 # 84: "T" (Ravel is 82, "R")
B.CFLAGS = [*B.CFLAGS, "-Iweb/fmx/libc/include", "-Ifirmware/app/fmx", "-Ifirmware/app/gui", "-Wno-unused-variable",
            "-Wno-unused-but-set-variable", "-fsingle-precision-constant", *[f"-D{d}" for d in defs]]
_main_name = "Ravel-FM1.fwsc"
r = B.main()
(B.OUT / _main_name).rename(B.OUT / "Teeth-FM1.fwsc")
print(f"package  {B.OUT / 'Teeth-FM1.fwsc'}")
sys.exit(r)
