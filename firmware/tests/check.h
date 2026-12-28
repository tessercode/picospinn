/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Minimal host test harness: no dependencies, works with ctest. */
#ifndef PICOSPINN_CHECK_H
#define PICOSPINN_CHECK_H
#include <stdio.h>
static int check_failures = 0, check_count = 0;
#define CHECK(cond) do { check_count++; if (!(cond)) { check_failures++; \
    fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define CHECK_EQ(a, b) do { check_count++; long long _a = (long long)(a), _b = (long long)(b); \
    if (_a != _b) { check_failures++; fprintf(stderr, "%s:%d: %s == %s failed (%lld vs %lld)\n", \
    __FILE__, __LINE__, #a, #b, _a, _b); } } while (0)
#define CHECK_DONE() (printf("%d checks, %d failures\n", check_count, check_failures), check_failures ? 1 : 0)
/* xorshift32: deterministic pseudo-random for property tests */
static unsigned check_rng = 0x9E3779B9u;
static inline unsigned rnd(void) { check_rng ^= check_rng << 13; check_rng ^= check_rng >> 17; check_rng ^= check_rng << 5; return check_rng; }
#endif
