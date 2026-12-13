#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# The browser emulator of the FM-1 synth: web/fmx/fmx.wasm, from the firmware's own sources
# (firmware/app/fmx, firmware/app/gui) on Ravel's simulated FM-1 (host/host_core.c).
# Needs clang with the wasm32 target and wasm-ld (no emscripten, no C library: web/fmx/libc).
set -e
cd "$(dirname "$0")/../.."
CC="${CC:-clang}"
$CC --target=wasm32 -nostdlib -ffreestanding -O2 -mbulk-memory -mnontrapping-fptoint -ffp-contract=off -std=gnu99 \
    -Wall -Wno-unused-function -Wno-unused-parameter -Wno-unused-variable -Wno-unused-but-set-variable \
    -Wno-misleading-indentation -Wno-sometimes-uninitialized -Wno-parentheses \
    -Iweb/fmx/libc/include -Ifirmware/app -Ifirmware/app/fmx -Ifirmware/app/gui \
    -Wl,--no-entry -Wl,--export-memory -Wl,-z,stack-size=1048576 -Wl,--initial-memory=33554432 -Wl,--max-memory=268435456 \
    -o web/fmx/fmx.wasm web/fmx/fmx_web.c firmware/app/fmx/fmx_app.c firmware/app/gui/gui.c firmware/app/gui/gui_port_ravel.c \
    web/fmx/libc/fmx_libc.c web/fmx/libc/fmx_libm.c
echo "web: web/fmx/fmx.wasm ($(wc -c < web/fmx/fmx.wasm) B)"
