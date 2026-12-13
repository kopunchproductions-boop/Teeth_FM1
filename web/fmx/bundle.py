#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""One-file emulator page: web/fmx/index.html with fmx.wasm embedded, to build/web/fm1-synth-emulator.html."""
import base64, pathlib, sys
here = pathlib.Path(__file__).resolve().parent
root = here.parent.parent
page = (here / "index.html").read_text()
assert '"__FMX_WASM__"' in page
wasm = base64.b64encode((here / "fmx.wasm").read_bytes()).decode()
out = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else root / "build" / "web" / "teeth-emulator.html"
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(page.replace('"__FMX_WASM__"', '"' + wasm + '"', 1))
print(f"web: {out} ({out.stat().st_size} B)")
