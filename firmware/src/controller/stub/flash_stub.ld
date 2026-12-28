/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
SECTIONS {
    . = 0x20000000;
    .text : { *(.entry) *(.text*) *(.rodata*) }
    /DISCARD/ : { *(.data*) *(.bss*) *(.ARM.*) *(.comment) }
}
