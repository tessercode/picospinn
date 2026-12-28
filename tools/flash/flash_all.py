#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Lucas S. Hindman
"""
flash_all: flash every PicoSpinn board on USB with one UF2, no buttons.

    python3 tools/flash/flash_all.py uf2/picospinn_exp-XXXXXXX.uf2

For each board running PicoSpinn firmware (or any pico-sdk firmware with USB
stdio): open its serial port at 1200 baud, which reboots it into the RP2350
bootloader (PICO_STDIO_USB_ENABLE_RESET_VIA_BAUD_RATE, on by default); wait for
its USB drive (RP2350) to appear; copy the UF2; wait for the board to come back
as a serial port. Boards are done one at a time, so drives never get confused.
Boards already sitting in the bootloader (an RP2350 drive is mounted) are
flashed too. Board slots come from firmware/boards/inventory.h (USB serial number
= chip ID).

--swd (Phase 1.5, C3): flash the boards through the tile controller's SWD
wires instead of USB. The UF2 is unpacked here, sent to the controller once,
and the controller programs each node's flash, verifies it by CRC and restarts
it. All four nodes are written at once (the same bits on every SWDIO, each
node's acknowledgements checked separately). The nodes need no USB at all.
--only takes slots (x,y) here; --khz sets the SWD clock (default 4000).

The tile controller (Phase 1.5, picospinn_ctrl) is never flashed by accident:
it is skipped unless --controller is given, and then it is the only board flashed.
--model chat_model.bin (with --controller) installs the chat's language model too,
in the same copy (tools/flash/uf2.py adds it at 0x10400000); with no UF2 given,
only the model is written and the firmware stays. Afterwards the controller's
!chat line says whether it took the model.

    python3 tools/flash/flash_all.py --controller uf2/picospinn_ctrl-XXXXXXX.uf2 --model chat_model.bin

Needs pyserial (pip install pyserial). macOS mounts drives under /Volumes; Linux
under /media/$USER or /run/media/$USER. Where the desktop does not mount them, the
script mounts them itself with udisksctl (no root needed).
"""
import argparse
import glob
import os
import re
import shutil
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
INVENTORY = os.path.join(HERE, "..", "..", "firmware", "boards", "inventory.h")
BOOT_MARK = "INFO_UF2.TXT"


def inventory():
    """chip serial -> (x, y) from firmware/boards/inventory.h"""
    slots = {}
    try:
        text = open(INVENTORY).read()
        for ser, x, y in re.findall(r'"([0-9A-Fa-f]{16})"\s*,\s*(\d+)\s*,\s*(\d+)', text):
            slots[ser.upper()] = (int(x), int(y))
    except OSError:
        pass
    return slots


def mount_boot_drives():
    """Linux without a desktop that auto-mounts: mount any RP2350 bootloader drive that is present but not
    mounted, with udisksctl (as the user, no root; it lands under /media/$USER or /run/media/$USER).
    Does nothing elsewhere, without udisksctl, or when every such drive is already mounted."""
    if not sys.platform.startswith("linux"):
        return
    devs = sorted(set(os.path.realpath(p) for p in glob.glob("/dev/disk/by-label/RP2350*")))
    if not devs:
        return
    tool = shutil.which("udisksctl")
    if not tool:
        return
    try:
        mounted = {line.split()[0] for line in open("/proc/mounts")}
    except OSError:
        return
    import subprocess
    for dev in devs:
        if dev not in mounted:
            subprocess.run([tool, "mount", "--no-user-interaction", "-b", dev],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def boot_drives():
    """Mounted RP2350 bootloader drives (any volume holding INFO_UF2.TXT), mounting any that are not yet."""
    mount_boot_drives()
    roots = ["/Volumes"] + glob.glob("/media/*") + glob.glob("/run/media/*")
    found = []
    for r in roots:
        for d in glob.glob(os.path.join(r, "*")):
            if os.path.isfile(os.path.join(d, BOOT_MARK)):
                found.append(d)
    return sorted(found)


CTRL_PID = 0x4C50      # the tile controller: five ports, the first is its own console


def pico_ports(controller=False):
    """{chip serial: device} for USB serial ports from Raspberry Pi pico-sdk firmware.
    controller=False: the boards, without the tile controller; True: only the controller
    (its first port, the one that reboots it at 1200 baud)."""
    from serial.tools import list_ports
    out = {}
    for p in sorted(list_ports.comports(), key=lambda p: p.device, reverse=True):
        if p.vid == 0x2E8A and p.serial_number and (p.pid == CTRL_PID) == controller:
            out[p.serial_number.upper()] = p.device          # sorted descending: the first port wins
    return out


def wait_for(cond, timeout, step=0.2):
    end = time.time() + timeout
    while time.time() < end:
        v = cond()
        if v:
            return v
        time.sleep(step)
    return None


def copy_uf2(uf2, drive):
    dst = os.path.join(drive, os.path.basename(uf2))
    shutil.copyfile(uf2, dst)          # the board reboots when the last block lands
    try:
        os.sync()
    except AttributeError:
        pass


def picotool():
    """picotool on PATH, or the one the Pico VS Code extension installs; None if neither"""
    found = shutil.which("picotool") or sorted(glob.glob(os.path.expanduser("~/.pico-sdk/picotool/*/picotool/picotool")))
    return found if isinstance(found, str) else (found[-1] if found else None)


def flash_picotool(uf2, ser):
    """Load the UF2 into the board with this serial while it sits in the bootloader, then restart it (for a
    host that does not mount the bootloader's drive). True if it was written."""
    import subprocess
    tool = picotool()
    if not tool:
        return False
    t0 = time.time()
    r = subprocess.run([tool, "load", uf2, "--ser", ser], capture_output=True, text=True)
    if r.returncode:
        return False
    subprocess.run([tool, "reboot", "--ser", ser], capture_output=True, text=True)
    return time.time() - t0


def flash_drive(uf2, drive):
    t0 = time.time()
    copy_uf2(uf2, drive)
    wait_for(lambda: not os.path.isdir(drive) or not os.path.isfile(os.path.join(drive, BOOT_MARK)), 20)
    return time.time() - t0


UF2_FAMILY_RP2350_ARM_S = 0xE48BFF59
FLASH_BASE, FLASH_END = 0x10000000, 0x11000000


def uf2_image(path):
    """Flash image (bytes from 0x10000000) from the RP2350 Arm blocks of a UF2."""
    import struct
    data = open(path, "rb").read()
    blocks = {}
    for i in range(0, len(data) - 511, 512):
        m0, m1, flags, addr, size, _, _, fam = struct.unpack_from("<8I", data, i)
        if m0 != 0x0A324655 or m1 != 0x9E5D5157 or flags & 1:          # not a block, or "not main flash"
            continue
        if (flags & 0x2000) and fam != UF2_FAMILY_RP2350_ARM_S:          # other families (e.g. the absolute block)
            continue
        if not FLASH_BASE <= addr < FLASH_END:
            continue
        blocks[addr] = data[i + 32:i + 32 + size]
    if not blocks:
        sys.exit(f"{path}: no RP2350 Arm flash blocks")
    end = max(a + len(b) for a, b in blocks.items())
    img = bytearray(b"\xff" * (end - FLASH_BASE))
    for a, b in blocks.items():
        img[a - FLASH_BASE:a - FLASH_BASE + len(b)] = b
    return bytes(img)


def flash_swd(args, serial):
    import zlib
    ports = pico_ports(controller=True)
    if not ports:
        sys.exit("no tile controller found")
    img = uf2_image(args.uf2)
    crc = zlib.crc32(img) & 0xFFFFFFFF
    nodes = ["all"]
    if args.only:
        nodes = []
        for o in args.only:
            if not re.fullmatch(r"[01],[01]", o):
                sys.exit(f"--only with --swd takes slots like 1,0 (got {o})")
            nodes.append(o)
    s = serial.Serial(next(iter(ports.values())), 115200, timeout=0.2)
    time.sleep(0.2)
    s.reset_input_buffer()                       # drop anything the console still had queued

    def ask(cmd, until, timeout):
        s.write((cmd + "\n").encode())
        end, got = time.time() + timeout, []
        while time.time() < end:
            line = s.readline().decode(errors="replace").strip()
            if not line:
                continue
            if line.startswith(("@img", "@swd", "@err")):
                got.append(line)
                print("  " + line)
            if line.startswith(until) or line.startswith("@err"):
                return got
        sys.exit(f"no answer to {cmd.split()[0]} {cmd.split()[1] if len(cmd.split()) > 1 else ''}")

    t0 = time.time()
    print(f"{args.uf2}: {len(img)} bytes, crc {crc:08x}; sending to the controller ...")
    ask(f"!img begin {len(img)} {crc:08x}", "@img ready", 3)
    for off in range(0, len(img), 256):
        s.write(f"!img d {off:x} {img[off:off + 256].hex()}\n".encode())
    got = ask("!img end", "@img ok", 10)
    if not any(g.startswith("@img ok") for g in got):
        sys.exit("the controller did not take the image")
    print(f"  sent in {time.time() - t0:.1f} s")
    ask(f"!swd khz {args.khz}", "@swd khz", 3)
    failed = 0
    if args.only and len(nodes) == 4:
        nodes = ["all"]
    for n in nodes:
        got = ask(f"!swd flash {n}", "@swd flash done", 120)
        m = re.search(r"done: (\d+) of (\d+) ok", got[-1] if got else "")
        failed += int(m[2]) - int(m[1]) if m else 1
    s.close()
    print(f"done in {time.time() - t0:.1f} s" + (f", {failed} FAILED" if failed else ""))
    return 1 if failed else 0


def chat_status(serial):
    """The controller's !chat line: did it take the model?"""
    dev = wait_for(lambda: next(iter(pico_ports(True).values()), None), 15)
    if not dev:
        print("the controller did not come back: could not ask it about the model")
        return
    time.sleep(1.0)
    try:
        s = serial.Serial(dev, 115200, timeout=0.1)
    except Exception as e:
        print(f"could not open {dev} to ask about the model ({e})")
        return
    s.reset_input_buffer()
    s.write(b"!chat\r")
    end, buf = time.time() + 3, b""
    while time.time() < end:
        buf += s.read(4096)
        line = next((l for l in buf.decode(errors="replace").splitlines() if l.startswith(("@chat", "@err"))), None)
        if line:
            print(f"controller: {line}")
            break
    else:
        print("the controller did not answer !chat")
    s.close()


def label(ser, slots):
    return f"({slots[ser][0]},{slots[ser][1]}) {ser}" if ser in slots else ser


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("uf2", nargs="?", help="the firmware (optional with --model: then only the model is written)")
    ap.add_argument("--only", nargs="*", help="chip serials (or slots like 1,0) to flash; default all")
    ap.add_argument("--controller", action="store_true",
                    help="flash the tile controller (picospinn_ctrl) instead of the boards")
    ap.add_argument("--model", help="with --controller: the chat's model (chat_model.bin) to install too")
    ap.add_argument("--swd", action="store_true",
                    help="flash the boards over SWD through the tile controller (no node USB needed)")
    ap.add_argument("--khz", type=int, default=4000,
                    help="SWD clock for --swd (default 4000; try 1000 if a CRC check fails)")
    args = ap.parse_args()
    if args.model and not args.controller:
        sys.exit("--model is the tile controller's: use it with --controller")
    if not args.uf2 and not args.model:
        ap.error("give a UF2 (or, with --controller, --model)")
    if args.uf2 and (not os.path.isfile(args.uf2) or not args.uf2.lower().endswith(".uf2")):
        sys.exit(f"{args.uf2}: not a .uf2 file")
    try:
        import serial
    except ImportError:
        sys.exit("pyserial is needed: pip install pyserial")
    if args.swd:
        if args.controller or "ctrl" in os.path.basename(args.uf2):
            sys.exit("--swd flashes the nodes; the controller itself is flashed with --controller")
        return flash_swd(args, serial)
    slots = inventory()
    want = None
    if args.only:
        want = set()
        for o in args.only:
            m = re.fullmatch(r"(\d+),(\d+)", o)
            want |= {s for s, xy in slots.items() if m and xy == (int(m[1]), int(m[2]))} if m else {o.upper()}

    ok, failed = [], []
    if args.uf2 and args.controller and "ctrl" not in os.path.basename(args.uf2):
        sys.exit(f"{args.uf2} does not look like controller firmware (picospinn_ctrl-*.uf2)")
    if args.uf2 and not args.controller and "ctrl" in os.path.basename(args.uf2):
        sys.exit(f"{args.uf2} is controller firmware: use --controller")
    if args.model:                                       # one UF2: the firmware (if given) and the model
        import tempfile
        import uf2 as U
        try:
            data = U.with_model(open(args.model, "rb").read(), open(args.uf2, "rb").read() if args.uf2 else None)
        except (OSError, ValueError) as e:
            sys.exit(f"{args.model}: {e}")
        name = (os.path.basename(args.uf2)[:-4] + "+model.uf2") if args.uf2 else "picospinn_ctrl-model.uf2"
        args.uf2 = os.path.join(tempfile.mkdtemp(prefix="psflash-"), name)
        open(args.uf2, "wb").write(data)
        print(f"{name}: {len(data) // 512} blocks, the model at {U.MODEL_ADDR:#010x}")
    # 1. boards already in the bootloader
    for d in boot_drives():
        print(f"bootloader drive {d}: flashing ...", end="", flush=True)
        dt = flash_drive(args.uf2, d)
        print(f" done ({dt:.1f} s)")
        ok.append(d)
    time.sleep(1.0)

    # 2. running boards, one at a time
    ports = pico_ports(args.controller)
    todo = [s for s in sorted(ports, key=lambda s: slots.get(s, (9, 9))[::-1]) if want is None or s in want]
    if not todo and not ok:
        sys.exit("no boards found (are they plugged in and running pico-sdk firmware?)")
    for ser in todo:
        dev = ports[ser]
        print(f"{label(ser, slots)} on {dev}: rebooting to bootloader ...", end="", flush=True)
        before = set(boot_drives())
        err = None
        try:
            s = serial.Serial(dev, 1200)
            s.close()
        except Exception as e:      # a board that reboots at once can vanish while the port is still opening
            err = e
        drive = wait_for(lambda: next(iter(set(boot_drives()) - before), None), 15)
        if drive:
            time.sleep(0.5)                              # let the mount settle
            print(" flashing ...", end="", flush=True)
            dt = flash_drive(args.uf2, drive)
        else:                                            # in the bootloader but no drive mounted: picotool, over USB
            print(" no drive, picotool ...", end="", flush=True)
            dt = flash_picotool(args.uf2, ser)
            if dt is False:
                print(f" could not open the port ({err})" if err else
                      " no bootloader drive appeared and picotool could not load it (hold BOOT, tap RESET, and rerun)")
                failed.append(ser)
                continue
        back = wait_for(lambda: pico_ports(args.controller).get(ser), 15)
        if back:
            print(f" done ({dt:.1f} s), back on {back}")
            ok.append(ser)
        else:
            print(f" copied ({dt:.1f} s) but the board did not come back as a serial port")
            failed.append(ser)
    if args.model and ok:
        chat_status(serial)
    print(f"{len(ok)} flashed" + (f", {len(failed)} FAILED: " + ", ".join(label(s, slots) for s in failed) if failed else ""))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
