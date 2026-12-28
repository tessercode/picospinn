#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""UF2 files for the RP2350 (Arm, secure): read, write, and add a binary at a flash address.

    python3 tools/flash/uf2.py chat_model.bin -o chat_model.uf2                      # the chat's model alone
    python3 tools/flash/uf2.py chat_model.bin --into picospinn_ctrl.uf2 -o both.uf2  # firmware + model, one file

The tile controller's chat model lives at MODEL_ADDR (ctrl_main.c: MODEL_OFF). A UF2 of it alone can be
dropped on the controller's bootloader drive like firmware: only the model's sectors are written, and the
controller boots its firmware as before. Added to the firmware's UF2, one copy installs both.
"""
import argparse
import struct
import sys

MAGIC0, MAGIC1, MAGIC_END = 0x0A324655, 0x9E5D5157, 0x0AB16F30
FLAG_NOT_MAIN, FLAG_FAMILY = 0x0001, 0x2000
FAMILY_RP2350_ARM_S = 0xE48BFF59
FLASH_BASE, FLASH_END = 0x10000000, 0x11000000
MODEL_ADDR = 0x10400000          # ctrl_main.c MODEL_OFF (4 MiB), below the standalone region
MODEL_MAX = 0x10780000 - MODEL_ADDR   # up to the standalone region (the last 512 KiB of 8 MiB)
PAYLOAD = 256


def blocks(data):
    """The blocks of a UF2: dicts {flags, addr, size, family, payload, raw}"""
    if len(data) % 512:
        raise ValueError("not a UF2 file (size is not a multiple of 512)")
    out = []
    for i in range(0, len(data), 512):
        m0, m1, flags, addr, size, _, _, fam = struct.unpack_from("<8I", data, i)
        if m0 != MAGIC0 or m1 != MAGIC1 or struct.unpack_from("<I", data, i + 508)[0] != MAGIC_END:
            raise ValueError(f"block {i // 512}: not a UF2 block")
        out.append({"flags": flags, "addr": addr, "size": size, "family": fam, "payload": data[i + 32:i + 32 + size],
                    "raw": data[i:i + 512]})
    return out


def _block(flags, addr, payload, no, total, family):
    b = struct.pack("<8I", MAGIC0, MAGIC1, flags, addr, len(payload), no, total, family) + payload
    return b + b"\0" * (508 - len(b)) + struct.pack("<I", MAGIC_END)


def from_bin(data, addr, family=FAMILY_RP2350_ARM_S):
    """Blocks writing data at addr (padded with 0xFF to whole blocks)"""
    if addr % PAYLOAD:
        raise ValueError("the address must be a multiple of 256")
    out = []
    for k in range(0, len(data), PAYLOAD):
        p = data[k:k + PAYLOAD]
        out.append({"flags": FLAG_FAMILY, "addr": addr + k, "size": PAYLOAD, "family": family,
                    "payload": p + b"\xff" * (PAYLOAD - len(p)), "raw": None})
    return out


def write(bl):
    """A UF2 file: blocks of the RP2350 Arm family renumbered as one run in address order; any other
    blocks (the SDK's leading "absolute" block) are kept as they were, in front."""
    other = [b for b in bl if not (b["flags"] & FLAG_FAMILY and b["family"] == FAMILY_RP2350_ARM_S)]
    arm = sorted((b for b in bl if b not in other), key=lambda b: b["addr"])
    for x, y in zip(arm, arm[1:]):
        if x["addr"] + x["size"] > y["addr"]:
            raise ValueError(f"blocks overlap at {y['addr']:#010x}")
    out = b"".join(b["raw"] if b["raw"] is not None else _block(b["flags"], b["addr"], b["payload"], 0, 1, b["family"])
                   for b in other)
    return out + b"".join(_block(b["flags"], b["addr"], b["payload"], n, len(arm), b["family"]) for n, b in enumerate(arm))


def with_model(model, firmware_uf2=None):
    """The model at MODEL_ADDR as a UF2, alone or added to the firmware's UF2 (bytes)"""
    if not model[:4] == b"PSCM":
        raise ValueError("not a chat model file (no PSCM magic)")
    if len(model) > MODEL_MAX:
        raise ValueError(f"the model is {len(model)} bytes; at most {MODEL_MAX} fit below the standalone region")
    bl = from_bin(model, MODEL_ADDR)
    if firmware_uf2 is not None:
        fw = blocks(firmware_uf2)
        top = max((b["addr"] + b["size"] for b in fw if b["family"] == FAMILY_RP2350_ARM_S and FLASH_BASE <= b["addr"] < FLASH_END),
                  default=FLASH_BASE)
        if top > MODEL_ADDR:
            raise ValueError(f"the firmware reaches {top:#010x}, past the model's address {MODEL_ADDR:#010x}")
        bl = fw + bl
    return write(bl)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("model", help="chat_model.bin (tools/chat/model/export.py)")
    ap.add_argument("--into", help="the controller firmware's UF2, to add the model to")
    ap.add_argument("-o", "--out", required=True)
    a = ap.parse_args()
    try:
        data = with_model(open(a.model, "rb").read(), open(a.into, "rb").read() if a.into else None)
    except ValueError as e:
        sys.exit(f"{a.model}: {e}")
    open(a.out, "wb").write(data)
    print(f"{a.out}: {len(data) // 512} blocks" + (f" ({a.into} + the model at {MODEL_ADDR:#010x})" if a.into else
                                                    f" (the model at {MODEL_ADDR:#010x})"))


if __name__ == "__main__":
    main()
