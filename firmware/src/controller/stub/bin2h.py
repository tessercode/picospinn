# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
import sys
data = open(sys.argv[1], "rb").read()
data += b"\0" * (-len(data) % 4)
words = [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data), 4)]
with open(sys.argv[2], "w") as f:
    f.write("/* generated from flash_stub.c by bin2h.py: load at 0x20000000 */\n")
    f.write(f"static const uint32_t flash_stub[{len(words)}] = {{\n")
    for i in range(0, len(words), 6):
        f.write("    " + ", ".join(f"0x{w:08x}u" for w in words[i:i + 6]) + ",\n")
    f.write("};\n")
