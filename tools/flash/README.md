<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# flash_all — flash every board, no buttons

```
python3 tools/flash/flash_all.py uf2/picospinn_exp-XXXXXXX.uf2
python3 tools/flash/flash_all.py image.uf2 --only 1,0 0,1      # just some slots (or chip serials)
```

For each board running pico-sdk firmware with USB stdio (all PicoSpinn images), the script opens
its serial port at 1200 baud — the SDK's reset-to-bootloader request
(`PICO_STDIO_USB_ENABLE_RESET_VIA_BAUD_RATE`, on by default) — waits for its `RP2350` drive,
copies the UF2, and waits for the board to come back as a serial port, one board at a time.
Boards already in the bootloader (a mounted `RP2350` drive) are flashed first. Each board is
reported by slot, from `firmware/boards/inventory.h` (the USB serial number is the chip ID).

Needs `pip install pyserial`. macOS mounts the drive under `/Volumes`; Linux desktops under
`/media/$USER` or `/run/media/$USER`. Where nothing mounts it (no desktop, or one that doesn't), the
script mounts it itself with `udisksctl`, as the user. A board whose firmware has crashed or has no USB stdio
still needs BOOT + RESET by hand (it then shows up as a drive and the script flashes it). macOS
may show "disk not ejected properly" notices: harmless, the board reboots itself after the copy.

## Over SWD, through the tile controller (Phase 1.5, C3)

```
python3 tools/flash/flash_all.py --swd uf2/picospinn_exp-<hash>.uf2            # all four nodes
python3 tools/flash/flash_all.py --swd uf2/picospinn_exp-<hash>.uf2 --only 1,0  # one slot
```

The UF2 is unpacked on the host and sent to the controller once (`!img`). The controller then
programs the nodes over their SWD wires, all four at once: the shared SWCLK clocks the same bits
into every node's SWDIO, and each node's acknowledgements are checked on its own pin (a node that
answers WAIT is retried alone; one that fails drops out and is reported). It halts each node cleanly (a reset with vector catch, so the
bootrom has not run), loads a small helper into the node's SRAM that calls the bootrom's flash
functions, erases, programs in 64 KiB pieces, checks a CRC-32 of the result read back through XIP,
and restarts the node. Nodes need no USB connection. The controller's console shows each step
(`@swd (x,y) flash: …`) and a timing line (halt, erase, program, transfer, verify). `--khz` sets the
SWD clock (default 4000 kHz; 1000 is the safe fallback on long wires).
