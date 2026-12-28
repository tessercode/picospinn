#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""Fail if code that runs from RAM points at a string kept in flash (boards/cold_strings.ld).

usage: check_cold_strings.py OBJDUMP ELF

The compiler keeps one copy of a string literal used by several functions of a file, and puts it in the
section of one of them. cold_strings.ld keeps the strings of set-up and console code in flash; a literal
that a function in RAM shares with such code may land there, and reading it would touch flash during a run.
Give the function in RAM an array of its own for that text (see REP_NSEW in src/target/exp_main.c)."""
import re, subprocess, sys

objdump, elf = sys.argv[1:3]
lo = hi = None
for line in subprocess.run([objdump, "-h", elf], capture_output=True, text=True, check=True).stdout.splitlines():
    f = line.split()                                       # index, name, size, VMA, ...
    if len(f) > 3 and f[1] == ".cold_strings":
        lo = int(f[3], 16); hi = lo + int(f[2], 16)
if lo is None:
    sys.exit(f"{elf}: no .cold_strings section")
fn, bad = None, []
for line in subprocess.run([objdump, "-d", elf], capture_output=True, text=True, check=True).stdout.splitlines():
    m = re.match(r"^([0-9a-f]{8}) <(.+)>:", line)
    if m:
        fn = (int(m.group(1), 16), m.group(2))
        continue
    m = re.match(r"^\s*([0-9a-f]+):\s+([0-9a-f]{8})\s+\.word", line)
    if m and fn and fn[0] >= 0x20000000 and lo <= int(m.group(2), 16) < hi:
        bad.append(f"  {fn[1]} at 0x{m.group(1)} -> 0x{m.group(2)}")
if bad:
    sys.exit(f"{elf}: code in RAM points at strings kept in flash:\n" + "\n".join(bad))
