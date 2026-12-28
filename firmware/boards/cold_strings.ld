/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* The text that set-up and console code prints stays in flash, beside that code (NODE_COLD, PS_COLD).
 * The SDK's script for a build that runs from RAM pulls every .rodata section into RAM; this takes the
 * string sections of code that is itself in flash, first.
 * - exp_main.c is built with a section for each function, so the strings of a function that runs from RAM
 *   are in a section named after it (.rodata.NAME.str1.4), and plain .rodata.str1.4 holds only those of
 *   the functions given a section by hand: the NODE_COLD ones.
 * - experiment.c prints only from PS_COLD code (checking and building an experiment).
 * Used by picospinn_exp and picospinn_exp_solo (CMakeLists.txt). */
SECTIONS
{
    .cold_strings : {
        *exp_main.c.o*(.rodata.str1.4)
        *experiment.c.o*(.rodata.str1.4)
    } > FLASH
}
INSERT AFTER .rodata;
