/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Link receive rings first in RAM, at 0x20000000. The DMA ring wrap needs each ring aligned
 * to its size (4 KiB); anywhere else the linker pads up to that much in front of them, and how
 * much moves with every change to code size. At the start of RAM the alignment is free.
 * Used by picospinn_exp (CMakeLists.txt); the rings are __attribute__((section(".link_rings"))). */
SECTIONS
{
    .link_rings (NOLOAD) : {
        KEEP(*(.link_rings))
    } > RAM
}
INSERT BEFORE .ram_vector_table;
