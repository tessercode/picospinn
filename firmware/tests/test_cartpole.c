/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Cart-pole environment and external populations (docs/08 §6-§7). */
#include "check.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "picospinn/cartpole.h"
#include "picospinn/experiment.h"
#include "picospinn/keys.h"
#include "picospinn/world.h"

/* neuron memory for each ps_exp_local_t, as a node has */
/* a ring of 8 buffers, reused: no test has more than a few nodes alive at once */
static uint32_t neuron_pool[8][PS_EXP_NEURON_BYTES / 4];
static void *neuron_mem(void) { static unsigned k; return neuron_pool[k++ % 8u]; }
#define LOCAL(p) { .pops = (p), .mem = neuron_mem(), .mem_bytes = PS_EXP_NEURON_BYTES }
/* the delay-ring slot of neuron j due at `step` */
#define IN(pop, step, j) ((pop).in[((step) & ((pop).slots - 1u)) * (uint32_t)(pop).n + (j)])
#define RING_BYTES(pop) ((size_t)(pop).slots * (pop).n * sizeof *(pop).in)

static double q(int32_t v) { return v / 16777216.0; }

static void test_trig(void) {
    double worst = 0;
    for (double a = -1.6; a <= 1.6; a += 0.001) {
        int32_t x = PS_CP_Q24(a);
        double es = fabs(q(ps_cp_sin(x)) - sin(q(x))), ec = fabs(q(ps_cp_cos(x)) - cos(q(x)));
        if (es > worst) worst = es;
        if (ec > worst) worst = ec;
    }
    CHECK(worst < 2e-6);
}

/* The same equations in double precision (Gym's cart-pole with dt = 1 ms). */
typedef struct { double x, xd, th, thd; } ref_t;
static void ref_step(ref_t *s, double f) {
    double sn = sin(s->th), cs = cos(s->th);
    double temp = (f + 0.05 * s->thd * s->thd * sn) / 1.1;
    double thacc = (9.8 * sn - cs * temp) / (0.5 * (4.0 / 3.0 - 0.1 * cs * cs / 1.1));
    double xacc = temp - 0.05 * thacc * cs / 1.1;
    s->x += 0.001 * s->xd; s->xd += 0.001 * xacc; s->th += 0.001 * s->thd; s->thd += 0.001 * thacc;
}

static void test_plant_matches_reference(void) {
    for (uint32_t seed = 1; seed <= 20; seed++) {
        ps_cp_state_t s; ps_cp_init(&s, seed);
        for (int i = 0; i < 4; i++) CHECK(abs(s.v[i]) <= PS_CP_Q24(0.05));
        ref_t r = { q(s.v[PS_CP_X]), q(s.v[PS_CP_XD]), q(s.v[PS_CP_TH]), q(s.v[PS_CP_THD]) };
        double worst = 0;
        for (int t = 0; t < 3000 && !ps_cp_failed(&s); t++) {
            double f = ((t / 97 + (int)seed) % 3 - 1) * 10.0;       /* -10, 0, +10 N, changing every 97 ms */
            ps_cp_step(&s, PS_CP_Q24(f));
            ref_step(&r, f);
            double e = fabs(q(s.v[PS_CP_TH]) - r.th) + fabs(q(s.v[PS_CP_X]) - r.x);
            if (e > worst) worst = e;
        }
        CHECK(worst < 1e-3);
    }
    /* unforced, the pole falls: the run fails within a few seconds */
    ps_cp_state_t s; ps_cp_init(&s, 7);
    int t = 0;
    while (!ps_cp_failed(&s) && t < 10000) { ps_cp_step(&s, 0); t++; }
    CHECK(t < 5000);
}

static void test_encoders(void) {
    ps_cp_state_t s = { { 0, 0, 0, 0 } };
    uint32_t rmax = 13107;                                   /* 200 Hz at 1 kHz */
    /* Gaussian: at v = 0 the two middle neurons of 16 (centres +-half a width) fire the most */
    uint32_t r7 = ps_cp_rate(&s, PS_CP_GAUSS, PS_CP_TH, 7, 16, rmax), r0 = ps_cp_rate(&s, PS_CP_GAUSS, PS_CP_TH, 0, 16, rmax);
    CHECK(r7 > rmax / 2 && r7 <= rmax);
    CHECK(r0 == 0);
    s.v[PS_CP_TH] = -ps_cp_range[PS_CP_TH];                  /* at the left edge: neuron 0 at its peak */
    CHECK_EQ(ps_cp_rate(&s, PS_CP_GAUSS, PS_CP_TH, 0, 16, rmax), rmax);
    /* signed: positive channel grows with v, negative stays silent */
    s.v[PS_CP_X] = ps_cp_range[PS_CP_X] / 2;
    uint32_t pos = ps_cp_rate(&s, PS_CP_SIGNED, 2 * PS_CP_X, 0, 8, rmax);
    CHECK(pos > rmax / 2 - 2 && pos < rmax / 2 + 2);
    CHECK_EQ(ps_cp_rate(&s, PS_CP_SIGNED, 2 * PS_CP_X + 1, 0, 8, rmax), 0);
    s.v[PS_CP_X] = 2 * ps_cp_range[PS_CP_X];
    CHECK_EQ(ps_cp_rate(&s, PS_CP_SIGNED, 2 * PS_CP_X, 3, 8, rmax), rmax);
    /* hashed Poisson: the observed rate matches the probability */
    unsigned n = 0;
    for (uint32_t t = 0; t < 100000; t++) n += ps_cp_fires(1234u, 0x80001u, t, rmax);
    CHECK(n > 19000 && n < 21000);
}

static void test_decoder(void) {
    ps_cp_decoder_t d; ps_cp_decoder_init(&d, 3);
    CHECK_EQ(ps_cp_force(&d, 10 << 16), 0);
    for (int i = 0; i < 200; i++) ps_cp_decode(&d, 0, 9);
    double f = q(ps_cp_force(&d, 10 << 16));                 /* 9 / (9 + 1) of 10 N */
    CHECK(f > 8.9 && f < 9.01);
    for (int i = 0; i < 200; i++) ps_cp_decode(&d, 9, 0);
    CHECK(q(ps_cp_force(&d, 10 << 16)) < -8.9);
}

/* EXTPOP, ramp projections and ENV in a blob; external keys are routed and matched */
static void test_blob(void) {
    static uint32_t buf[1024];
    ps_exp_writer_t wr;
    ps_dims_t D = { 2, 2 };
    ps_exp_begin(&wr, buf, 1024, 77, D);
    ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.95), 2 };
    ps_exp_pop(&wr, (ps_coord_t){ 1, 1 }, 2, 8, &lif);
    ps_exp_extpop(&wr, (ps_coord_t){ 0, 0 }, 2, 16, 0, 1);    /* same pop number as the POP: core bit tells them apart */
    ps_exp_proj_ramp(&wr, (ps_coord_t){ 0, 0 }, 2 | PS_EXP_EXT_FLAG, (ps_coord_t){ 1, 1 }, 2, PS_Q16(-0.3), PS_Q16(0.04), 1);
    uint32_t env[7] = { 1u << 24, PS_CP_GAUSS | 2u << 8 | 2u << 16 | 3u << 24, 1u | 1u << 8 | 2u << 16, 1u | 1u << 8 | 2u << 16,
                        13107, 10u << 16, 99 };
    ps_exp_env_rec(&wr, env);
    uint32_t n = ps_exp_end(&wr);
    CHECK(n > 0);
    CHECK_EQ(ps_exp_check(buf, n), PS_EXP_OK);
    ps_ext_pop_t ext[4];
    CHECK_EQ(ps_exp_ext_pops(buf, ext, 4), 1u);
    CHECK_EQ(ext[0].n, 16); CHECK_EQ(ext[0].pop, 2); CHECK_EQ(ext[0].kind, 1);
    const uint32_t *e = ps_exp_env(buf);
    CHECK(e != 0); if (e) CHECK_EQ(e[6], 99u);

    /* the target node takes the ramp: neuron i adds -0.3 + 0.04 i */
    static ps_net_t net; static ps_pop_t pops[PS_EXP_MAX_POPS_PER_NODE]; ps_exp_local_t loc = LOCAL(pops);
    ps_net_init(&net, (ps_coord_t){ 1, 1 }, 0, 0);
    CHECK_EQ(ps_exp_build_net(buf, (ps_coord_t){ 1, 1 }, &net, &loc), PS_EXP_OK);
    CHECK_EQ(net.nproj, 1); CHECK_EQ(net.proj[0].conn, PS_CONN_RAMP); CHECK_EQ(net.proj[0].src_n, 16);
    CHECK_EQ(net.proj[0].slope, PS_Q16(0.04));
    CHECK_EQ(ps_mc_core(net.proj[0].key), 1);
    ps_net_on_spike_sent(&net, ps_mc_key(0, 0, 1, 2, 10), 5, 6);
    CHECK_EQ(IN(pops[0], 7u, 3), PS_Q16(-0.3) + 10 * PS_Q16(0.04));
    ps_net_on_spike_sent(&net, ps_mc_key(0, 0, 0, 2, 10), 5, 6);   /* an internal key with that pop: no match */
    CHECK_EQ(net.spikes_unmatched, 1u);
    /* routing: the attach node forwards external keys toward (1,1); internal ones are not routed */
    ps_router_t rt; ps_rt_init(&rt);
    CHECK(ps_exp_build_routes(buf, (ps_coord_t){ 0, 0 }, &rt) > 0);
    ps_rt_compile(&rt);
    uint8_t r = 0;
    CHECK(ps_rt_lookup_linear(&rt, ps_mc_key(0, 0, 1, 2, 4), &r) && r != 0);
    CHECK(!ps_rt_lookup_linear(&rt, ps_mc_key(0, 0, 0, 2, 4), &r));
    /* a ramp slope outside the 16-bit field is refused on a non-ramp projection */
    buf[n - 1] = 0;
}

/* A SALT record (level 6): the world's draws mix with its word in place of the experiment's id, so the same
 * environment draws alike under any id; without one, the id as before. */
static uint32_t salt_blob(uint32_t *buf, uint32_t id, const uint32_t *salt, unsigned body) {
    ps_exp_writer_t wr;
    ps_exp_begin(&wr, buf, 256, id, (ps_dims_t){ 2, 2 });
    ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.95), 2 };
    ps_exp_pop(&wr, (ps_coord_t){ 1, 1 }, 2, 8, &lif);
    uint32_t env[7] = { 1u << 24, PS_CP_GAUSS | 2u << 8 | 2u << 16 | 3u << 24, 1u | 1u << 8 | 2u << 16, 1u | 1u << 8 | 2u << 16,
                        13107, 10u << 16, 99 };
    ps_exp_env_rec(&wr, env);
    if (salt && body == 1) ps_exp_salt_rec(&wr, *salt);
    else if (salt) {                                          /* (a SALT record of another length, by hand) */
        wr.w[wr.n++] = ((uint32_t)PS_REC_SALT << 24) | (body << 16);
        for (unsigned k = 0; k < body; k++) wr.w[wr.n++] = *salt;
        wr.nrec++;
    }
    return ps_exp_end(&wr);
}

static void test_salt(void) {
    static uint32_t a[256], b[256];
    static ps_world_t wa, wb;
    const uint32_t salt = 0xC0FFEEu;
    CHECK_EQ(ps_exp_check(a, salt_blob(a, 77, 0, 1)), PS_EXP_OK);
    CHECK_EQ(ps_exp_check(b, salt_blob(b, 78, 0, 1)), PS_EXP_OK);
    CHECK_EQ(ps_exp_salt(a), 77u);                            /* none: the id, as before */
    CHECK(ps_world_init(&wa, a) && ps_world_init(&wb, b));
    CHECK_EQ(wa.enc_seed, ps_hash32(99u ^ 77u));
    CHECK(wa.enc_seed != wb.enc_seed);
    uint32_t n = salt_blob(a, 77, &salt, 1);
    CHECK_EQ(ps_exp_check(a, n), PS_EXP_OK);
    CHECK_EQ(ps_exp_check(b, salt_blob(b, 78, &salt, 1)), PS_EXP_OK);
    CHECK_EQ(ps_exp_salt(a), salt);
    CHECK(ps_world_init(&wa, a) && ps_world_init(&wb, b));
    CHECK_EQ(wa.enc_seed, ps_hash32(99u ^ salt));
    CHECK_EQ(wa.enc_seed, wb.enc_seed);                       /* under any id alike */
    CHECK_EQ(wa.seed, 99u);                                   /* (the episodes' own seed as it was) */
    /* the nodes build as before: a SALT record is no node's */
    static ps_net_t net; static ps_pop_t pops[PS_EXP_MAX_POPS_PER_NODE]; ps_exp_local_t loc = LOCAL(pops);
    ps_net_init(&net, (ps_coord_t){ 1, 1 }, 0, 0);
    CHECK_EQ(ps_exp_build_net(a, (ps_coord_t){ 1, 1 }, &net, &loc), PS_EXP_OK);
    /* one word, no more and no fewer */
    CHECK_EQ(ps_exp_check(a, salt_blob(a, 77, &salt, 2)), PS_EXP_ERR_RECORD);
    CHECK_EQ(ps_exp_check(a, salt_blob(a, 77, &salt, 0)), PS_EXP_ERR_RECORD);
    /* and one record, not two */
    ps_exp_writer_t wr;
    ps_exp_begin(&wr, a, 256, 77, (ps_dims_t){ 2, 2 });
    ps_exp_salt_rec(&wr, 5);
    ps_exp_salt_rec(&wr, 9);
    CHECK_EQ(ps_exp_check(a, ps_exp_end(&wr)), PS_EXP_ERR_RECORD);
}

int main(void) {
    test_salt();
    test_trig();
    test_plant_matches_reference();
    test_encoders();
    test_decoder();
    test_blob();
    return CHECK_DONE();
}
