/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Flash helper the tile controller loads into a node's SRAM over SWD and runs there
 * (docs/08 §4.3). It calls the RP2350 bootrom's flash functions, which must not run
 * from flash itself. Called with the core halted: r0 = op, r1 = flash offset,
 * r2 = length, r3 = source address in SRAM; returns r0 and stops on a breakpoint.
 *   op 1: erase [offset, offset + length)      (length a multiple of 4096)
 *   op 2: program length bytes from r3          (offset and length multiples of 256)
 *   op 3: CRC-32 of flash [offset, offset + length), read back through XIP
 * Built freestanding at 0x20000000; no data, no bss, no library.
 */
#include <stdint.h>

typedef void *(*lookup_t)(uint32_t code, uint32_t mask);
typedef void (*void_t)(void);
typedef void (*erase_t)(uint32_t offs, uint32_t count, uint32_t block_size, uint8_t block_cmd);
typedef void (*program_t)(uint32_t offs, const uint8_t *data, uint32_t count);

#define CODE(a, b) ((uint32_t)(a) | ((uint32_t)(b) << 8))
#define RT_FLAG_FUNC_ARM_SEC 0x0004u

#pragma GCC diagnostic ignored "-Warray-bounds"     /* the bootrom really is at address 0 */
static void *rom(uint32_t code) {
    lookup_t lookup = (lookup_t)(uintptr_t)*(volatile uint16_t *)0x16;    /* BOOTROM_TABLE_LOOKUP_OFFSET (RP2350, Arm) */
    return lookup(code, RT_FLAG_FUNC_ARM_SEC);
}

/* table-driven CRC-32 (the core runs on the ring oscillator here, so the bitwise one is slow);
 * the table lives in SRAM below the stack, not in the image */
#define CRC_TABLE ((uint32_t *)0x20002000u)
static uint32_t crc32(const volatile uint8_t *p, uint32_t n) {
    uint32_t *t = CRC_TABLE;
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
        t[i] = c;
    }
    uint32_t c = 0xFFFFFFFFu;
    while (n--) c = (c >> 8) ^ t[(c ^ *p++) & 0xFFu];
    return ~c;
}

/* The RP2350 bootrom uses the redundancy coprocessor (RCP, coprocessor 7), which the boot path
 * enables and seeds. Halted at the reset vector, neither has happened, so the first bootrom call
 * would fault. Enable CP7 and seed the RCP canaries unless already seeded (seeding twice faults);
 * the same sequence OpenOCD's RP2350 flash driver runs. */
static void rcp_init(void) {
    *(volatile uint32_t *)0xE000ED88u |= 0x0000C000u;              /* CPACR: CP7 full access */
    __asm volatile("dsb\n\tisb\n\t"
                   "mrc p7, #1, apsr_nzcv, c0, c0, #0\n\t"        /* N set: canaries already seeded */
                   "bmi 1f\n\t"
                   "movs r0, #0\n\t"
                   "mcrr p7, #8, r0, r0, c0\n\t"
                   "mcrr p7, #8, r0, r0, c1\n\t"
                   "sev\n"
                   "1:\n" ::: "r0", "cc", "memory");
}

uint32_t body(uint32_t op, uint32_t offs, uint32_t len, uint32_t src) {
    rcp_init();
    void_t connect = (void_t)rom(CODE('I', 'F')), exit_xip = (void_t)rom(CODE('E', 'X'));
    void_t flush = (void_t)rom(CODE('F', 'C')), enter_xip = (void_t)rom(CODE('C', 'X'));
    erase_t erase = (erase_t)rom(CODE('R', 'E'));
    program_t program = (program_t)rom(CODE('R', 'P'));
    if (!connect || !exit_xip || !flush || !enter_xip || !erase || !program) return 0xBAD0F00Du;
    connect();
    exit_xip();
    if (op == 1) erase(offs, len, 65536u, 0xD8u);
    else if (op == 2) program(offs, (const uint8_t *)(uintptr_t)src, len);
    flush();
    enter_xip();
    if (op == 3) return crc32((const volatile uint8_t *)(uintptr_t)(0x10000000u + offs), len);
    return 0;
}

/* entry: arguments are already in r0-r3; the result comes back in r0, then the core halts */
__attribute__((naked, section(".entry"))) void start(void) {
    __asm volatile("bl body\n\tbkpt #0\n\tb .\n");
}
