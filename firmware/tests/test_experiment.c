/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Experiment blobs (M7): format, validation, and the per-node networks and
 * routing tables built from them. */
#include "check.h"
#include <stdlib.h>
#include <string.h>
#include "picospinn/experiment.h"
#include "picospinn/synfire.h"
#include "picospinn/mcast.h"
#include "picospinn/keys.h"

/* neuron memory for each ps_exp_local_t, as a node has */
/* a ring of 8 buffers, reused: no test has more than a few nodes alive at once */
static uint32_t neuron_pool[8][PS_EXP_NEURON_BYTES / 4];
static void *neuron_mem(void) { static unsigned k; return neuron_pool[k++ % 8u]; }
#define LOCAL(p) { .pops = (p), .mem = neuron_mem(), .mem_bytes = PS_EXP_NEURON_BYTES }
/* the delay-ring slot of neuron j due at `step` */
#define IN(pop, step, j) ((pop).in[((step) & ((pop).slots - 1u)) * (uint32_t)(pop).n + (j)])
#define RING_BYTES(pop) ((size_t)(pop).slots * (pop).n * sizeof *(pop).in)

static uint32_t blob[PS_EXP_MAX_WORDS], copy[PS_EXP_MAX_WORDS];
static ps_pop_t pops[PS_EXP_MAX_POPS_PER_NODE], ref_pop;

static void test_crc(void) {
    CHECK_EQ(ps_crc32("123456789", 9), 0xCBF43926u);          /* the standard CRC-32 check value */
    CHECK_EQ(ps_crc32("", 0), 0u);
}

static uint32_t small(void) {
    ps_exp_writer_t wr;
    ps_lif_params_t lif = ps_synfire_lif();
    ps_exp_begin(&wr, blob, PS_EXP_MAX_WORDS, 42, (ps_dims_t){2, 2});
    ps_exp_pop(&wr, (ps_coord_t){0, 0}, 1, 32, &lif);
    ps_exp_pop(&wr, (ps_coord_t){1, 1}, 2, 16, &lif);
    ps_exp_proj(&wr, (ps_coord_t){0, 0}, 1, (ps_coord_t){1, 1}, 2, PS_CONN_ALL_TO_ALL, PS_Q16(0.25), 10);
    ps_exp_stim(&wr, (ps_coord_t){0, 0}, 1, 5, 100, PS_Q16(2.0));
    return ps_exp_end(&wr);
}

static void test_format(void) {
    uint32_t n = small();
    CHECK_EQ(n, 5u + 7 + 7 + 5 + 5);
    CHECK_EQ(blob[0], PS_EXP_MAGIC);
    CHECK_EQ(blob[1], n);
    CHECK_EQ(blob[3] >> 16, 4u);
    CHECK_EQ(ps_exp_check(blob, n), PS_EXP_OK);
    CHECK_EQ(ps_exp_id(blob), 42u);
    CHECK_EQ(ps_exp_dims(blob).w, 2u);
    /* the buffer may be longer than the blob */
    CHECK_EQ(ps_exp_check(blob, PS_EXP_MAX_WORDS), PS_EXP_OK);
    CHECK_EQ(ps_exp_check(blob, n - 1), PS_EXP_ERR_LENGTH);
    CHECK_EQ(ps_exp_check(blob, 3), PS_EXP_ERR_SHORT);

    /* every single-bit flip anywhere in the blob is caught */
    unsigned caught = 0, total = 0;
    for (uint32_t i = 0; i < n; i++)
        for (int b = 0; b < 32; b++) {
            memcpy(copy, blob, n * 4);
            copy[i] ^= 1u << b;
            total++;
            if (ps_exp_check(copy, n) != PS_EXP_OK) caught++;
        }
    CHECK_EQ(caught, total);

    /* records that frame correctly but do not fit (CRC fixed up by the writer) */
    ps_exp_writer_t wr; ps_lif_params_t lif = ps_synfire_lif();
    ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 1, (ps_dims_t){2, 2});
    ps_exp_pop(&wr, (ps_coord_t){2, 0}, 1, 32, &lif);                     /* x outside 2x2 */
    CHECK_EQ(ps_exp_check(copy, ps_exp_end(&wr)), PS_EXP_ERR_RECORD);
    ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 1, (ps_dims_t){2, 2});
    ps_exp_pop(&wr, (ps_coord_t){0, 0}, 16, 32, &lif);                    /* population id > 15 */
    CHECK_EQ(ps_exp_check(copy, ps_exp_end(&wr)), PS_EXP_ERR_RECORD);
    ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 1, (ps_dims_t){2, 2});
    ps_exp_pop(&wr, (ps_coord_t){0, 0}, 1, PS_POP_MAX + 1u, &lif);        /* > PS_POP_MAX neurons */
    CHECK_EQ(ps_exp_check(copy, ps_exp_end(&wr)), PS_EXP_ERR_RECORD);
    ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 1, (ps_dims_t){2, 2});
    ps_exp_proj(&wr, (ps_coord_t){0, 0}, 1, (ps_coord_t){1, 0}, 1, PS_CONN_ONE_TO_ONE, 1, 256);   /* delay too long */
    CHECK_EQ(ps_exp_check(copy, ps_exp_end(&wr)), PS_EXP_ERR_RECORD);
    /* a one-to-one at an offset (level 13): the high half of word 3, signed; not for an all-to-all */
    for (int off = -3; off <= 16; off += 19) {
        ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 1, (ps_dims_t){2, 2});
        ps_exp_pop(&wr, (ps_coord_t){1, 0}, 1, 32, &lif);
        ps_exp_proj(&wr, (ps_coord_t){0, 0}, 1, (ps_coord_t){1, 0}, 1, PS_CONN_ONE_TO_ONE, 1, 1);
        wr.w[wr.n - 1u] |= (uint32_t)(uint16_t)(int16_t)off << 16;
        uint32_t mo = ps_exp_end(&wr);
        CHECK_EQ(ps_exp_check(copy, mo), PS_EXP_OK);
        ps_net_t onet; ps_exp_local_t oloc = LOCAL(pops);
        ps_net_init(&onet, (ps_coord_t){1, 0}, 0, 0);
        CHECK_EQ(ps_exp_build_net(copy, (ps_coord_t){1, 0}, &onet, &oloc), PS_EXP_OK);
        CHECK_EQ(onet.nproj, 1u); CHECK_EQ((int)onet.proj[0].slope, off);
        ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 1, (ps_dims_t){2, 2});
        ps_exp_pop(&wr, (ps_coord_t){1, 0}, 1, 32, &lif);
        ps_exp_proj(&wr, (ps_coord_t){0, 0}, 1, (ps_coord_t){1, 0}, 1, PS_CONN_ALL_TO_ALL, 1, 1);
        wr.w[wr.n - 1u] |= (uint32_t)(uint16_t)(int16_t)off << 16;
        CHECK_EQ(ps_exp_check(copy, ps_exp_end(&wr)), PS_EXP_ERR_RECORD);
    }
    ps_exp_begin(&wr, copy, 8, 1, (ps_dims_t){2, 2});
    ps_exp_pop(&wr, (ps_coord_t){0, 0}, 1, 32, &lif);                     /* writer overflow */
    CHECK_EQ(ps_exp_end(&wr), 0u);
    /* a projection onto a population the node lacks is an error when the node builds */
    ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 1, (ps_dims_t){2, 2});
    ps_exp_proj(&wr, (ps_coord_t){0, 0}, 1, (ps_coord_t){1, 0}, 3, PS_CONN_ONE_TO_ONE, 1, 1);
    uint32_t m = ps_exp_end(&wr);
    CHECK_EQ(ps_exp_check(copy, m), PS_EXP_OK);
    ps_net_t net; ps_exp_local_t loc = LOCAL(pops);
    ps_net_init(&net, (ps_coord_t){1, 0}, 0, 0);
    CHECK_EQ(ps_exp_build_net(copy, (ps_coord_t){1, 0}, &net, &loc), PS_EXP_ERR_RECORD);
    /* one population more on a node than it holds */
    ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 1, (ps_dims_t){2, 2});
    for (uint8_t k = 0; k < PS_EXP_MAX_POPS_PER_NODE + 1u; k++) ps_exp_pop(&wr, (ps_coord_t){0, 0}, k, 8, &lif);
    m = ps_exp_end(&wr);
    ps_net_init(&net, (ps_coord_t){0, 0}, 0, 0);
    CHECK_EQ(ps_exp_build_net(copy, (ps_coord_t){0, 0}, &net, &loc), PS_EXP_ERR_TOO_MANY);
}

/* The synfire ring from a blob is the same network, and the same routing, as
 * the built-in M6 code. */
static void test_synfire_equivalence(ps_dims_t d) {
    ps_synfire_cfg_t cfg = ps_synfire_defaults();
    uint32_t n = ps_exp_write_synfire(blob, PS_EXP_MAX_WORDS, 0, d, cfg.n, cfg.weight, cfg.delay, cfg.pop_id);
    CHECK(n > 0);
    CHECK_EQ(ps_exp_check(blob, n), PS_EXP_OK);
    unsigned nn = (unsigned)d.w * d.h;
    static ps_router_t ra, rb;
    for (unsigned i = 0; i < nn; i++) {
        ps_coord_t c = ps_node_coord(i, d);
        ps_net_t a, b; ps_exp_local_t loc = LOCAL(pops);
        ps_net_init(&a, c, 0, 0); ps_net_init(&b, c, 0, 0);
        CHECK_EQ(ps_exp_build_net(blob, c, &a, &loc), PS_EXP_OK);
        static uint32_t ref_mem[PS_SYNFIRE_BYTES(64) / 4];
        CHECK(ps_synfire_build_net(&b, &ref_pop, ref_mem, sizeof ref_mem, c, d, &cfg));
        CHECK_EQ(a.npops, 1u); CHECK_EQ(a.nproj, b.nproj);
        CHECK_EQ(a.pops[0]->n, b.pops[0]->n); CHECK_EQ(a.pops[0]->id, b.pops[0]->id);
        CHECK_EQ(a.pops[0]->p.v_rest, b.pops[0]->p.v_rest); CHECK_EQ(a.pops[0]->p.v_reset, b.pops[0]->p.v_reset);
        CHECK_EQ(a.pops[0]->p.v_th, b.pops[0]->p.v_th); CHECK_EQ(a.pops[0]->p.decay, b.pops[0]->p.decay);
        CHECK_EQ(a.pops[0]->p.refrac, b.pops[0]->p.refrac);
        for (unsigned k = 0; k < a.nproj && k < b.nproj; k++) {
            CHECK_EQ(a.proj[k].key, b.proj[k].key); CHECK_EQ(a.proj[k].mask, b.proj[k].mask);
            CHECK_EQ(a.proj[k].conn, b.proj[k].conn); CHECK_EQ(a.proj[k].weight, b.proj[k].weight);
            CHECK_EQ(a.proj[k].delay, b.proj[k].delay); CHECK_EQ(a.proj[k].target, b.proj[k].target);
        }
        /* stimulus: only the first node of the ring, at step 0, twice threshold, no delay */
        CHECK_EQ(loc.nstim, ps_synfire_pos(c, d) == 0 ? 1u : 0u);
        if (loc.nstim) { CHECK_EQ(loc.stim[0].at, 0u); CHECK_EQ(loc.stim[0].period, 0u); CHECK_EQ(loc.stim[0].weight, ps_synfire_lif().v_th * 2); }

        /* even neurons follow the built-in (ties +) trees exactly; odd neurons may
         * take the other tie (their delivery is checked by walk() below) */
        ps_rt_init(&ra); ps_rt_init(&rb);
        int added = ps_exp_build_routes(blob, c, &ra);
        CHECK(added >= (int)ps_synfire_build_routes(&rb, c, d, &cfg));
        ps_rt_compile(&ra); ps_rt_compile(&rb);
        for (unsigned s = 0; s < nn; s++) {
            ps_coord_t sc = ps_node_coord(s, d);
            for (uint16_t neuron = 0; neuron < 64; neuron += 2) {
                uint32_t key = ps_mc_key(sc.x, sc.y, 0, cfg.pop_id, neuron);
                uint8_t r1 = 0, r2 = 0;
                bool m1 = ps_rt_lookup_linear(&ra, key, &r1), m2 = ps_rt_lookup_linear(&rb, key, &r2);
                CHECK_EQ(m1, m2); CHECK_EQ(r1, r2);
            }
        }
    }
}

/* Walk a source population's multicast tree through every node's table built
 * from the blob; return the set of nodes that deliver it locally. */
static ps_router_t tables[64];
static unsigned link_use[64][4];                 /* packets per directed link, summed by walk() */
static uint64_t walk_n(ps_dims_t d, ps_coord_t src, uint8_t pop, uint16_t neuron, unsigned *hops) {
    uint32_t key = ps_mc_key(src.x, src.y, 0, pop, neuron);
    struct { ps_coord_t c; } st[256]; int sp = 0; uint64_t got = 0; *hops = 0;
    st[sp++].c = src;
    while (sp > 0) {
        ps_coord_t c = st[--sp].c;
        uint8_t r = 0;
        if (!ps_rt_lookup_linear(&tables[ps_node_index(c, d)], key, &r)) continue;
        if (r & PS_OUT_NEURAL) { CHECK(!(got & (1ull << ps_node_index(c, d)))); got |= 1ull << ps_node_index(c, d); }
        for (int p = 0; p < 4; p++) if (r & (1u << p)) {
            (*hops)++; link_use[ps_node_index(c, d)][p]++;
            if (sp < 256) st[sp++].c = ps_neighbor(c, (ps_port_t)p, d);
        }
        CHECK(*hops < 1000);
        if (*hops >= 1000) break;
    }
    return got;
}
/* both parities: they must deliver to the same set (returned) */
static uint64_t walk(ps_dims_t d, ps_coord_t src, uint8_t pop, unsigned *hops) {
    unsigned h2;
    uint64_t even = walk_n(d, src, pop, 2, hops), odd = walk_n(d, src, pop, 3, &h2);
    CHECK_EQ(even, odd);            /* each path is shortest; the trees may share different segments */
    return even;
}

/* On a 2x2 every neighbour is two links away; with tie balancing an all-to-all
 * network's traffic splits evenly over N/S and E/W. */
/* A whole node of the E/I network, compiled (synapse lists + projection index)
 * vs not, under the same random spike stream (on time, early, late, every source
 * neuron including ones past the source population): identical input rings. */
static void test_compiled_equivalence(void) {
    ps_dims_t d = {2, 2};
    ps_lif_params_t lif = ps_synfire_lif();
    ps_exp_writer_t wr;
    ps_exp_begin(&wr, blob, PS_EXP_MAX_WORDS, 5, d);
    for (unsigned i = 0; i < 4; i++) { ps_exp_pop(&wr, ps_node_coord(i, d), 1, 64, &lif); ps_exp_pop(&wr, ps_node_coord(i, d), 2, 16, &lif); }
    for (unsigned s = 0; s < 4; s++) for (unsigned t = 0; t < 4; t++) for (uint8_t sp = 1; sp <= 2; sp++) for (uint8_t tp = 1; tp <= 2; tp++)
        ps_exp_proj_prob(&wr, ps_node_coord(s, d), sp, ps_node_coord(t, d), tp, 26, sp == 1 ? PS_Q16(0.1) : PS_Q16(-0.8), 2, 8);
    uint32_t n = ps_exp_end(&wr);
    CHECK_EQ(ps_exp_check(blob, n), PS_EXP_OK);
    static ps_pop_t pa[PS_EXP_MAX_POPS_PER_NODE], pb[PS_EXP_MAX_POPS_PER_NODE];
    static ps_net_t na, nb;
    ps_exp_local_t la = LOCAL(pa), lb = LOCAL(pb);
    ps_net_init(&na, (ps_coord_t){1, 0}, 0, 0); ps_net_init(&nb, (ps_coord_t){1, 0}, 0, 0);
    CHECK_EQ(ps_exp_build_net(blob, (ps_coord_t){1, 0}, &na, &la), PS_EXP_OK);
    CHECK_EQ(ps_exp_build_net(blob, (ps_coord_t){1, 0}, &nb, &lb), PS_EXP_OK);
    CHECK(na.compiled); CHECK_EQ(na.nproj, 16u);
    CHECK(na.nsyn > 2000 && na.nsyn < 3300);              /* ~320 sources x 80 targets x 0.1 */
    nb.compiled = false;                                   /* the reference: scan + hashing */
    for (unsigned j = 0; j < nb.nproj; j++) nb.proj[j].syn_index = 0;
    for (unsigned j = 0; j < na.nproj; j++) CHECK(na.proj[j].syn_index != 0);
    CHECK_EQ(na.proj[0].src_n, 64u);
    for (unsigned k = 0; k < 20000; k++) {
        unsigned s = rnd() % 4; uint8_t sp = (uint8_t)(1 + (rnd() & 1));
        ps_coord_t sc = ps_node_coord(s, d);
        uint16_t nn = (uint16_t)(rnd() % 70);              /* some past the source population */
        uint32_t now = 1000u + k / 8u, sent = now - 6u + rnd() % 8u;   /* early, on time, late */
        uint32_t key = ps_mc_key(sc.x, sc.y, 0, sp, nn);
        ps_net_on_spike_sent(&na, key, sent, now);
        ps_net_on_spike_sent(&nb, key, sent, now);
    }
    /* unmatched sources: a population no projection reads */
    ps_net_on_spike_sent(&na, ps_mc_key(0, 1, 0, 7, 3), 5, 6); ps_net_on_spike_sent(&nb, ps_mc_key(0, 1, 0, 7, 3), 5, 6);
    CHECK(memcmp(pa[0].in, pb[0].in, RING_BYTES(pa[0])) == 0);
    CHECK(memcmp(pa[1].in, pb[1].in, RING_BYTES(pa[1])) == 0);
    CHECK_EQ(na.spikes_late, nb.spikes_late); CHECK(na.spikes_late > 0);
    CHECK_EQ(na.spikes_unmatched, nb.spikes_unmatched); CHECK_EQ(na.spikes_unmatched, 1u);
    printf("compiled node: %u synapses in lists, identical to hashing over 20000 spikes\n", na.nsyn);
}

#if PS_NET_POOL_EXT
/* Fixed-probability projections too large for the embedded pool (docs/18): four of 256 x 256 at
 * p = 0.1 onto node (1,0), ~26,000 synapses, and four small ones that fit it. With_extra, two
 * projections that learn are added (for the extend below). */
static uint32_t write_big(uint32_t *b, bool with_extra) {
    ps_dims_t d = {2, 2};
    ps_lif_params_t lif = ps_synfire_lif();
    ps_exp_writer_t wr;
    ps_exp_begin(&wr, b, PS_EXP_MAX_WORDS, 6, d);
    for (unsigned i = 0; i < 4; i++) { ps_exp_pop(&wr, ps_node_coord(i, d), 1, 256, &lif); ps_exp_pop(&wr, ps_node_coord(i, d), 2, 16, &lif); }
    for (unsigned s = 0; s < 4; s++) {
        ps_exp_proj_prob(&wr, ps_node_coord(s, d), 1, (ps_coord_t){1, 0}, 1, 26, PS_Q16(0.05), 2, 8);
        ps_exp_proj_prob(&wr, ps_node_coord(s, d), 2, (ps_coord_t){1, 0}, 2, 26, PS_Q16(-0.3), 1, 0);
    }
    if (with_extra) {                                          /* the first fits; the second is refused (plast_syn_max) */
        ps_exp_proj(&wr, (ps_coord_t){0, 0}, 2, (ps_coord_t){1, 0}, 2, PS_CONN_ALL_TO_ALL, PS_Q16(0.1), 1);
        ps_exp_plast(&wr, (ps_coord_t){1, 0}, 2, 0, 655, 688, 62340, 63387, 8192, 8192, PS_PLAST_NEVER, 0, 0, 0);
        ps_exp_proj(&wr, (ps_coord_t){0, 1}, 2, (ps_coord_t){1, 0}, 2, PS_CONN_ALL_TO_ALL, PS_Q16(0.1), 1);
        ps_exp_plast(&wr, (ps_coord_t){1, 0}, 2, 0, 655, 688, 62340, 63387, 8192, 8192, PS_PLAST_NEVER, 0, 0, 0);
    }
    return ps_exp_end(&wr);
}

/* the same random spikes into each net: on time, early, late, some past the source population */
static void spikes_into(ps_net_t **nets, unsigned n_nets, unsigned count, uint32_t seed) {
    ps_dims_t d = {2, 2};
    uint32_t r = seed;
    for (unsigned k = 0; k < count; k++) {
        r = ps_hash32(r + k);
        unsigned s = r % 4u; uint8_t sp = (uint8_t)(1u + ((r >> 4) & 1u));
        ps_coord_t sc = ps_node_coord(s, d);
        uint16_t nn = (uint16_t)((r >> 8) % (sp == 1 ? 270u : 20u));
        uint32_t now = 1000u + k / 8u, sent = now - 6u + (r >> 20) % 8u;
        for (unsigned j = 0; j < n_nets; j++) ps_net_on_spike_sent(nets[j], ps_mc_key(sc.x, sc.y, 0, sp, nn), sent, now);
    }
}

static void test_external_pool(void) {
    static uint32_t syn_pool[(1u << 20) / 4];
    static ps_pop_t pa[PS_EXP_MAX_POPS_PER_NODE], pb[PS_EXP_MAX_POPS_PER_NODE], pc[PS_EXP_MAX_POPS_PER_NODE];
    static ps_net_t na, nb, nc;
    const ps_coord_t here = {1, 0};
    uint32_t n = write_big(blob, false);
    CHECK_EQ(ps_exp_check(blob, n), PS_EXP_OK);
    /* a: with an external pool (a node with PSRAM); b: without (hashing what does not fit); c: the same as a, to grow */
    ps_exp_local_t la = LOCAL(pa), lb = LOCAL(pb), lc = LOCAL(pc);
    la.syn_mem = syn_pool; la.syn_bytes = sizeof syn_pool;
    ps_net_init(&na, here, 0, 0); ps_net_init(&nb, here, 0, 0);
    CHECK_EQ(ps_exp_build_net(blob, here, &na, &la), PS_EXP_OK);
    CHECK_EQ(ps_exp_build_net(blob, here, &nb, &lb), PS_EXP_OK);
    CHECK_EQ(na.nproj, 8u);
    unsigned in_ext = 0, embedded = 0, hashed = 0;
    for (unsigned j = 0; j < na.nproj; j++) { in_ext += na.proj[j].ext_index != 0; embedded += na.proj[j].syn_index != 0; }
    for (unsigned j = 0; j < nb.nproj; j++) { hashed += !nb.proj[j].syn_index && !nb.proj[j].ext_index; CHECK(!nb.proj[j].ext_index); }
    CHECK_EQ(in_ext, 4u); CHECK_EQ(embedded, 4u); CHECK_EQ(hashed, 4u);    /* the big ones: there, or hashed */
    CHECK(na.ext_nsyn > 24000u && na.ext_nsyn < 29000u);                  /* 4 x 256 x 256 x 26/256 */
    /* what it would need, all of it, and per projection */
    uint32_t entries = 0, index_entries = 0, per[PS_NET_MAX_PROJ], sum = 0;
    ps_net_compiled_size(&na, &entries, &index_entries, per);
    for (unsigned j = 0; j < na.nproj; j++) sum += per[j];
    CHECK_EQ(entries, na.ext_nsyn + na.nsyn); CHECK_EQ(sum, entries);
    CHECK_EQ(index_entries, 4u * 257u + 4u * 17u);
    ps_net_compiled_size(&na, &entries, 0, 0);                            /* the rest may be left out */
    /* the same synapses, the same rings */
    ps_net_t *both[2] = { &na, &nb };
    spikes_into(both, 2, 20000, 1);
    for (unsigned k = 0; k < 2; k++) CHECK(memcmp(pa[k].in, pb[k].in, RING_BYTES(pa[k])) == 0);
    CHECK_EQ(na.spikes_late, nb.spikes_late); CHECK(na.spikes_late > 0);
    /* a pool too small for any of the big ones: they hash, the small ones stay compiled */
    {
        static ps_pop_t pd[PS_EXP_MAX_POPS_PER_NODE]; static ps_net_t nd;
        ps_exp_local_t ld = LOCAL(pd); ld.syn_mem = syn_pool; ld.syn_bytes = 8192;
        memset(syn_pool, 0xA5, 8192);
        ps_net_init(&nd, here, 0, 0);
        CHECK_EQ(ps_exp_build_net(blob, here, &nd, &ld), PS_EXP_OK);
        unsigned e = 0; for (unsigned j = 0; j < nd.nproj; j++) e += nd.proj[j].ext_index != 0;
        CHECK_EQ(e, 0u); CHECK_EQ(nd.ext_nsyn, 0u);
        /* and they wrote nothing there: a node keeps its recording after what is placed (docs/19) */
        unsigned touched = 0;
        for (uint32_t w = 0; w < nd.ext.syn_cap; w++) touched += nd.ext.syn[w] != 0xA5A5A5A5u;
        CHECK_EQ(touched, 0u);
    }

    /* An extend that allocates weights over the start of the pool and is then refused, undone and
     * compiled again: the pool's lists come out exactly as before, and so do the rings. */
    static uint32_t big[PS_EXP_MAX_WORDS];
    uint32_t nbig = write_big(big, true);
    CHECK_EQ(ps_exp_check(big, nbig), PS_EXP_OK);
    CHECK(ps_exp_node_grows(blob, big, here));
    lc.syn_mem = syn_pool + (512u << 10) / 4u; lc.syn_bytes = 512u << 10;  /* its own half of the buffer */
    lc.plast_syn_max = 300;                                                /* room for one 16 x 16 that learns, not two */
    ps_net_init(&nc, here, 0, 0);
    CHECK_EQ(ps_exp_build_net(blob, here, &nc, &lc), PS_EXP_OK);
    static uint32_t before_syn[32768], before_index[2048];
    const uint32_t ns = nc.ext_nsyn, ni = nc.ext_nidx;
    CHECK(ns <= 32768u && ni <= 2048u);
    if (ns > 32768u || ni > 2048u) return;
    memcpy(before_syn, nc.ext.syn, ns * 4u); memcpy(before_index, nc.ext.index, ni * 4u);
    const uint32_t *pool_start = nc.ext.index;
    ps_exp_mark_t m;
    ps_exp_net_mark(&nc, &lc, &m);
    CHECK_EQ(ps_exp_extend_net(blob, big, here, &nc, &lc, 1000), PS_EXP_ERR_TOO_MANY);
    CHECK(lc.syn_used > 0);                                                /* the first one's weights went where the pool began */
    CHECK((const uint8_t *)lc.syn_mem + lc.syn_used > (const uint8_t *)pool_start);
    for (unsigned j = 0; j < nc.nproj; j++) CHECK(!nc.proj[j].ext_index);    /* refused: those lists are not read (they hash) */
    CHECK(!nc.ext.syn);
    ps_exp_net_undo(&nc, &lc, &m);
    CHECK_EQ(lc.syn_used, 0u); CHECK_EQ(nc.nproj, 8u);
    CHECK_EQ(nc.ext_nsyn, ns); CHECK_EQ(nc.ext_nidx, ni);
    CHECK(nc.ext.index == pool_start);
    CHECK(memcmp(nc.ext.syn, before_syn, ns * 4u) == 0);
    CHECK(memcmp(nc.ext.index, before_index, ni * 4u) == 0);
    for (unsigned k = 0; k < 2; k++) { ps_pop_clear(&pc[k]); ps_pop_clear(&pb[k]); }
    ps_net_t *again[2] = { &nc, &nb };
    spikes_into(again, 2, 5000, 2);
    for (unsigned k = 0; k < 2; k++) CHECK(memcmp(pc[k].in, pb[k].in, RING_BYTES(pc[k])) == 0);
    {   /* a first place that holds one projection's weights and not the next one's (a node whose weights outgrow its
         * SRAM): one there, one in the pool, each whole; and an undo takes both back */
        ps_net_t nm; ps_pop_t pm[PS_EXP_MAX_POPS_PER_NODE];
        ps_exp_local_t lm = LOCAL(pm);
        static uint32_t first_place[256];
        lm.syn_mem = syn_pool; lm.syn_bytes = 512u << 10;
        ps_net_init(&nm, here, 0, 0);
        CHECK_EQ(ps_exp_build_net(big, here, &nm, &lm), PS_EXP_OK);       /* without a first place: all in the pool */
        const uint32_t all = lm.syn_used;
        CHECK_EQ(lm.nplast, 2u); CHECK(all > 0 && all % 2u == 0);
        lm.syn_first = first_place; lm.syn_first_bytes = all / 2u;        /* room for one of the two */
        ps_net_init(&nm, here, 0, 0);
        CHECK_EQ(ps_exp_build_net(big, here, &nm, &lm), PS_EXP_OK);
        CHECK_EQ(lm.syn_first_used, all / 2u); CHECK_EQ(lm.syn_used, all / 2u);
        CHECK(lm.plast[0].g == (uint16_t *)first_place); CHECK(lm.plast[1].g == (uint16_t *)syn_pool);
        ps_net_init(&nm, here, 0, 0);
        CHECK_EQ(ps_exp_build_net(blob, here, &nm, &lm), PS_EXP_OK);      /* the smaller blob: nothing that learns */
        CHECK_EQ(lm.syn_first_used, 0u); CHECK_EQ(lm.syn_used, 0u);
        ps_exp_mark_t mm;
        ps_exp_net_mark(&nm, &lm, &mm);
        CHECK_EQ(ps_exp_extend_net(blob, big, here, &nm, &lm, 1000), PS_EXP_OK);
        CHECK_EQ(lm.syn_first_used, all / 2u); CHECK_EQ(lm.syn_used, all / 2u);
        ps_exp_net_undo(&nm, &lm, &mm);
        CHECK_EQ(lm.syn_first_used, 0u); CHECK_EQ(lm.syn_used, 0u);
    }
    printf("external pool: %u synapses there, %u embedded, identical to hashing; refused extend undone to the same lists\n",
           na.ext_nsyn, na.nsyn);
}
#endif

static void test_balance(void) {
    ps_dims_t d = {2, 2};
    ps_lif_params_t lif = ps_synfire_lif();
    ps_exp_writer_t wr;
    ps_exp_begin(&wr, blob, PS_EXP_MAX_WORDS, 9, d);
    for (unsigned i = 0; i < 4; i++) ps_exp_pop(&wr, ps_node_coord(i, d), 1, 64, &lif);
    for (unsigned s = 0; s < 4; s++) for (unsigned t = 0; t < 4; t++)
        ps_exp_proj(&wr, ps_node_coord(s, d), 1, ps_node_coord(t, d), 1, PS_CONN_ALL_TO_ALL, 1, 1);
    uint32_t n = ps_exp_end(&wr);
    CHECK_EQ(ps_exp_check(blob, n), PS_EXP_OK);
    for (unsigned i = 0; i < 4; i++) { ps_rt_init(&tables[i]); CHECK(ps_exp_build_routes(blob, ps_node_coord(i, d), &tables[i]) > 0); ps_rt_compile(&tables[i]); }
    memset(link_use, 0, sizeof link_use);
    for (unsigned s = 0; s < 4; s++)
        for (uint16_t k = 0; k < 64; k++) {
            unsigned hops;
            CHECK_EQ(walk_n(d, ps_node_coord(s, d), 1, k, &hops), 0xFull);   /* every node, once */
            CHECK_EQ(hops, 3u);                         /* a 2x2 tree: one hop to each other node */
        }
    unsigned total = 0, maxl = 0;
    for (unsigned i = 0; i < 4; i++) for (int p = 0; p < 4; p++) { total += link_use[i][p]; if (link_use[i][p] > maxl) maxl = link_use[i][p]; }
    for (unsigned i = 0; i < 4; i++) for (int p = 0; p < 4; p++) CHECK(link_use[i][p] > 0);   /* every link used */
    /* XY routing puts the diagonal node's copy on the Y link, so vertical links
     * carry twice the horizontal load; what balancing buys is an even split within
     * each pair: N == S and E == W on every node, half of what one-way ties give */
    for (unsigned i = 0; i < 4; i++) {
        CHECK_EQ(link_use[i][PS_N], link_use[i][PS_S]);
        CHECK_EQ(link_use[i][PS_E], link_use[i][PS_W]);
    }
    CHECK_EQ(maxl, 64u);                                /* one-way ties: 128 on every N */
    printf("2x2 balance: %u packets over 16 links, busiest %u (one-way ties: 128)\n", total, maxl);
}

/* Random experiments: every source population reaches exactly the nodes that
 * hold its targets, over a tree (no node delivers twice, no loops). */
static void test_random_routing(void) {
    static const ps_dims_t dims[] = { {2, 2}, {3, 2}, {4, 4}, {8, 8} };
    ps_lif_params_t lif = ps_synfire_lif();
    for (unsigned di = 0; di < sizeof dims / sizeof dims[0]; di++) {
        ps_dims_t d = dims[di];
        unsigned nn = (unsigned)d.w * d.h;
        for (int trial = 0; trial < 20; trial++) {
            ps_exp_writer_t wr;
            ps_exp_begin(&wr, blob, PS_EXP_MAX_WORDS, (uint32_t)trial, d);
            for (unsigned i = 0; i < nn; i++)
                for (uint8_t k = 0; k < 2; k++) ps_exp_pop(&wr, ps_node_coord(i, d), k, 8, &lif);
            /* expected destination set per (node, pop) source */
            static uint64_t want[64][2];
            memset(want, 0, sizeof want);
            int nproj = 5 + (int)(rnd() % 40);
            for (int j = 0; j < nproj; j++) {
                unsigned s = rnd() % nn, t = rnd() % nn; uint8_t sp = (uint8_t)(rnd() & 1u), tp = (uint8_t)(rnd() & 1u);
                ps_exp_proj(&wr, ps_node_coord(s, d), sp, ps_node_coord(t, d), tp, PS_CONN_ONE_TO_ONE, PS_Q16(0.5), 1);
                want[s][sp] |= 1ull << t;
            }
            uint32_t n = ps_exp_end(&wr);
            CHECK(n > 0); CHECK_EQ(ps_exp_check(blob, n), PS_EXP_OK);
            for (unsigned i = 0; i < nn; i++) {
                ps_rt_init(&tables[i]);
                CHECK(ps_exp_build_routes(blob, ps_node_coord(i, d), &tables[i]) >= 0);
                ps_rt_compile(&tables[i]);
                ps_net_t net; ps_exp_local_t loc = LOCAL(pops);
                ps_net_init(&net, ps_node_coord(i, d), 0, 0);
                ps_exp_status_t st = ps_exp_build_net(blob, ps_node_coord(i, d), &net, &loc);
                /* more than PS_NET_MAX_PROJ projections onto one node is legitimately refused */
                CHECK(st == PS_EXP_OK || st == PS_EXP_ERR_TOO_MANY);
            }
            for (unsigned s = 0; s < nn; s++)
                for (uint8_t sp = 0; sp < 2; sp++) {
                    unsigned hops;
                    uint64_t got = walk(d, ps_node_coord(s, d), sp, &hops);
                    CHECK_EQ(got, want[s][sp]);
                }
        }
    }
}

/* Counter-rotating rings: two populations per node, one ring each way. */
static void test_two_rings(void) {
    ps_dims_t d = {2, 2};
    ps_lif_params_t lif = ps_synfire_lif();
    ps_exp_writer_t wr;
    ps_exp_begin(&wr, blob, PS_EXP_MAX_WORDS, 7, d);
    for (unsigned k = 0; k < 4; k++) {
        ps_exp_pop(&wr, ps_synfire_at(k, d), 1, 32, &lif);
        ps_exp_pop(&wr, ps_synfire_at(k, d), 2, 32, &lif);
    }
    for (unsigned k = 0; k < 4; k++) {
        ps_exp_proj(&wr, ps_synfire_at(k, d), 1, ps_synfire_at((k + 1) % 4, d), 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.1), 125);
        ps_exp_proj(&wr, ps_synfire_at(k, d), 2, ps_synfire_at((k + 3) % 4, d), 2, PS_CONN_ALL_TO_ALL, PS_Q16(0.1), 60);
    }
    ps_exp_stim(&wr, ps_synfire_at(0, d), 1, 0, 0, PS_Q16(2.0));
    ps_exp_stim(&wr, ps_synfire_at(0, d), 2, 0, 0, PS_Q16(2.0));
    uint32_t n = ps_exp_end(&wr);
    CHECK_EQ(ps_exp_check(blob, n), PS_EXP_OK);
    for (unsigned i = 0; i < 4; i++) {
        ps_coord_t c = ps_node_coord(i, d);
        ps_net_t net; ps_exp_local_t loc = LOCAL(pops);
        ps_net_init(&net, c, 0, 0);
        CHECK_EQ(ps_exp_build_net(blob, c, &net, &loc), PS_EXP_OK);
        CHECK_EQ(net.npops, 2u); CHECK_EQ(net.nproj, 2u);
        CHECK_EQ(loc.pop_ids[0], 1u); CHECK_EQ(loc.pop_ids[1], 2u);
        /* one projection onto each local population, from the right neighbour */
        for (unsigned j = 0; j < 2; j++) {
            unsigned pos = ps_synfire_pos(c, d);
            ps_coord_t from = ps_synfire_at(net.proj[j].target == 0 ? (pos + 3) % 4 : (pos + 1) % 4, d);
            CHECK_EQ(net.proj[j].key, ps_mc_key(from.x, from.y, 0, (uint8_t)(net.proj[j].target + 1), 0));
            CHECK_EQ(net.proj[j].delay, net.proj[j].target == 0 ? 125u : 60u);
        }
        CHECK(net.proj[0].target != net.proj[1].target);
        ps_rt_init(&tables[i]);
        CHECK_EQ(ps_exp_build_routes(blob, c, &tables[i]) >= 0, 1);
        ps_rt_compile(&tables[i]);
    }
    for (unsigned k = 0; k < 4; k++) {
        unsigned hops;
        CHECK_EQ(walk(d, ps_synfire_at(k, d), 1, &hops), 1ull << ps_node_index(ps_synfire_at((k + 1) % 4, d), d));
        CHECK_EQ(walk(d, ps_synfire_at(k, d), 2, &hops), 1ull << ps_node_index(ps_synfire_at((k + 3) % 4, d), d));
    }
}

/* Fixed-probability projections and Poisson stimuli: statistics, determinism. */
static void test_random_kinds(void) {
    ps_exp_writer_t wr; ps_lif_params_t lif = ps_synfire_lif();
    ps_dims_t d = {2, 2};
    ps_exp_begin(&wr, blob, PS_EXP_MAX_WORDS, 77, d);
    ps_exp_pop(&wr, (ps_coord_t){0, 0}, 1, 64, &lif);
    ps_exp_pop(&wr, (ps_coord_t){1, 1}, 2, 64, &lif);
    ps_exp_proj_prob(&wr, (ps_coord_t){0, 0}, 1, (ps_coord_t){1, 1}, 2, 26, PS_Q16(0.01), 4, 6);   /* p ~ 0.1 */
    ps_exp_stim_poisson(&wr, (ps_coord_t){1, 1}, 2, 10, (uint16_t)(0.05 * 65536), PS_Q16(0.001));
    uint32_t n = ps_exp_end(&wr);
    CHECK_EQ(ps_exp_check(blob, n), PS_EXP_OK);
    ps_net_t net; ps_exp_local_t loc = LOCAL(pops);
    ps_net_init(&net, (ps_coord_t){1, 1}, 0, 0);
    CHECK_EQ(ps_exp_build_net(blob, (ps_coord_t){1, 1}, &net, &loc), PS_EXP_OK);
    CHECK_EQ(net.proj[0].conn, PS_CONN_FIXED_PROB); CHECK_EQ(net.proj[0].span, 6u);
    CHECK_EQ(loc.stim[0].kind, 1u);

    /* connection fraction and delay spread: send every source neuron's spike and
     * see which slots fill (weights tiny: nothing fires) */
    unsigned conns = 0, per_delay[16] = {0};
    for (uint16_t i = 0; i < 64; i++) {
        ps_pop_clear(&pops[0]);
        ps_net_on_spike_sent(&net, ps_mc_key(0, 0, 0, 1, i), 1000, 1001);
        for (uint32_t dly = 0; dly < 16; dly++)
            for (unsigned j = 0; j < 64; j++)
                if (IN(pops[0], 1001u + dly, j)) { conns++; per_delay[dly]++; }
    }
    double frac = conns / (64.0 * 64.0);
    CHECK(frac > 0.085 && frac < 0.12);                     /* 26/256 = 0.1016 */
    for (unsigned dly = 0; dly < 4; dly++) CHECK_EQ(per_delay[dly], 0u);   /* sent 1000: earliest 1000+1+4 */
    for (unsigned dly = 4; dly <= 10; dly++) CHECK(per_delay[dly] > conns / 14);   /* spread over 4..10 */
    for (unsigned dly = 11; dly < 16; dly++) CHECK_EQ(per_delay[dly], 0u);
    /* the same blob on another "node" builds the same synapses */
    {
        static ps_pop_t pops2[PS_EXP_MAX_POPS_PER_NODE];
        ps_net_t n2; ps_exp_local_t l2 = LOCAL(pops2);
        ps_net_init(&n2, (ps_coord_t){1, 1}, 0, 0);
        CHECK_EQ(ps_exp_build_net(blob, (ps_coord_t){1, 1}, &n2, &l2), PS_EXP_OK);
        ps_pop_clear(&pops[0]); ps_pop_clear(&pops2[0]);
        ps_net_on_spike_sent(&net, ps_mc_key(0, 0, 0, 1, 17), 5, 6);
        ps_net_on_spike_sent(&n2, ps_mc_key(0, 0, 0, 1, 17), 5, 6);
        CHECK(memcmp(pops[0].in, pops2[0].in, RING_BYTES(pops[0])) == 0);
    }
    /* compiled synapse lists give exactly the synapses and delays of the hash path */
    CHECK(net.proj[0].syn_index != 0);
    CHECK_EQ(net.proj[0].src_n, 64u);
    for (uint16_t i = 0; i < 64; i++) {
        static ps_q16_t a[PS_DELAY_SLOTS * 64], b[PS_DELAY_SLOTS * 64];
        ps_pop_clear(&pops[0]);
        ps_net_on_spike_sent(&net, ps_mc_key(0, 0, 0, 1, i), 300, 301);
        memcpy(a, pops[0].in, RING_BYTES(pops[0]));
        const uint16_t *saved = net.proj[0].syn_index; net.proj[0].syn_index = 0;
        ps_pop_clear(&pops[0]);
        ps_net_on_spike_sent(&net, ps_mc_key(0, 0, 0, 1, i), 300, 301);
        memcpy(b, pops[0].in, RING_BYTES(pops[0]));
        net.proj[0].syn_index = saved;
        CHECK(memcmp(a, b, RING_BYTES(pops[0])) == 0);
    }
    /* Poisson: nothing before `at`, then rate ~0.05 per neuron per step */
    ps_pop_clear(&pops[0]);
    unsigned kicks = 0;
    for (uint32_t r = 0; r < 2000; r++) {
        ps_exp_apply_stim(&loc, r, r);
        for (unsigned j = 0; j < 64; j++) if (IN(pops[0], r, j)) { kicks++; if (r < 10) CHECK(0); }
        memset(&IN(pops[0], r, 0), 0, pops[0].n * sizeof *pops[0].in);
    }
    double rate = kicks / (64.0 * 1990.0);
    CHECK(rate > 0.045 && rate < 0.055);
    /* bad records */
    ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 1, d);
    ps_exp_proj_prob(&wr, (ps_coord_t){0, 0}, 1, (ps_coord_t){1, 1}, 2, 0, 1, 1, 0);       /* p = 0 */
    CHECK_EQ(ps_exp_check(copy, ps_exp_end(&wr)), PS_EXP_ERR_RECORD);
    ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 1, d);
    ps_exp_proj_prob(&wr, (ps_coord_t){0, 0}, 1, (ps_coord_t){1, 1}, 2, 10, 1, 200, 60);   /* delay + span > 255 */
    CHECK_EQ(ps_exp_check(copy, ps_exp_end(&wr)), PS_EXP_ERR_RECORD);
}

/* PROBE records: framing, validation, and which node gets which probes */
static void test_probes(void) {
    ps_exp_writer_t wr; ps_lif_params_t lif = ps_synfire_lif();
    ps_exp_begin(&wr, blob, PS_EXP_MAX_WORDS, 7, (ps_dims_t){2, 2});
    ps_exp_pop(&wr, (ps_coord_t){0, 0}, 1, 8, &lif);
    ps_exp_pop(&wr, (ps_coord_t){0, 0}, 3, 4, &lif);
    ps_exp_probe(&wr, (ps_coord_t){0, 0}, 3, 2);
    ps_exp_probe(&wr, (ps_coord_t){0, 0}, 1, 7);
    ps_exp_probe(&wr, (ps_coord_t){1, 0}, 1, 0);             /* no population there: skipped */
    ps_exp_probe(&wr, (ps_coord_t){0, 0}, 9, 0);             /* no such population: skipped */
    uint32_t n = ps_exp_end(&wr);
    CHECK_EQ(n, 5u + 7 + 7 + 4 * 2);
    CHECK_EQ(ps_exp_check(blob, n), PS_EXP_OK);
    ps_net_t net; ps_exp_local_t loc = LOCAL(pops);
    ps_net_init(&net, (ps_coord_t){0, 0}, 0, 0);
    CHECK_EQ(ps_exp_build_net(blob, (ps_coord_t){0, 0}, &net, &loc), PS_EXP_OK);
    ps_probe_t pr[PS_EXP_MAX_PROBES];
    CHECK_EQ(ps_exp_probes(blob, (ps_coord_t){0, 0}, &loc, net.npops, pr, PS_EXP_MAX_PROBES), 2u);
    CHECK_EQ(pr[0].pop_id, 3u); CHECK_EQ(pr[0].pop_index, 1u); CHECK_EQ(pr[0].neuron, 2u);
    CHECK_EQ(pr[1].pop_id, 1u); CHECK_EQ(pr[1].pop_index, 0u); CHECK_EQ(pr[1].neuron, 7u);
    CHECK_EQ(ps_exp_probes(blob, (ps_coord_t){0, 0}, &loc, net.npops, pr, 1), 1u);   /* the limit holds */
    /* neuron numbers past 255 round-trip; a probe past its population's size is skipped */
    ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 7, (ps_dims_t){2, 2});
    ps_exp_pop(&wr, (ps_coord_t){0, 0}, 1, 32, &lif);
    ps_exp_pop(&wr, (ps_coord_t){0, 0}, 2, 3000, &lif);
    ps_exp_probe(&wr, (ps_coord_t){0, 0}, 1, 1234);                       /* past pop 1's 32 */
    ps_exp_probe(&wr, (ps_coord_t){0, 0}, 1, 31);
    ps_exp_probe(&wr, (ps_coord_t){0, 0}, 2, 2999);
    CHECK_EQ(ps_exp_check(copy, ps_exp_end(&wr)), PS_EXP_OK);
    {
        static ps_pop_t pp[PS_EXP_MAX_POPS_PER_NODE];
        ps_net_t n3; ps_exp_local_t l3 = LOCAL(pp);
        ps_net_init(&n3, (ps_coord_t){0, 0}, 0, 0);
        CHECK_EQ(ps_exp_build_net(copy, (ps_coord_t){0, 0}, &n3, &l3), PS_EXP_OK);
        CHECK_EQ(pp[1].n, 3000u);
        CHECK_EQ(ps_exp_probes(copy, (ps_coord_t){0, 0}, &l3, n3.npops, pr, PS_EXP_MAX_PROBES), 2u);
        CHECK_EQ(pr[0].neuron, 31u); CHECK_EQ(pr[1].neuron, 2999u); CHECK_EQ(pr[1].pop_id, 2u);
    }
    /* delay rings fit the longest delay in; neuron memory is shared and can run out */
    ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 8, (ps_dims_t){2, 2});
    ps_exp_pop(&wr, (ps_coord_t){0, 0}, 1, 100, &lif);
    ps_exp_pop(&wr, (ps_coord_t){0, 0}, 2, 100, &lif);
    ps_exp_pop(&wr, (ps_coord_t){0, 0}, 3, 100, &lif);
    ps_exp_proj(&wr, (ps_coord_t){0, 0}, 1, (ps_coord_t){0, 0}, 2, PS_CONN_ONE_TO_ONE, 1, 10);
    ps_exp_proj_prob(&wr, (ps_coord_t){0, 0}, 1, (ps_coord_t){0, 0}, 3, 26, 1, 100, 40);
    CHECK_EQ(ps_exp_check(copy, ps_exp_end(&wr)), PS_EXP_OK);
    {
        static ps_pop_t pp[PS_EXP_MAX_POPS_PER_NODE];
        ps_net_t n3; ps_exp_local_t l3 = LOCAL(pp);
        ps_net_init(&n3, (ps_coord_t){0, 0}, 0, 0);
        CHECK_EQ(ps_exp_build_net(copy, (ps_coord_t){0, 0}, &n3, &l3), PS_EXP_OK);
        CHECK_EQ(pp[0].slots, 4u); CHECK_EQ(pp[1].slots, 16u); CHECK_EQ(pp[2].slots, 256u);
        CHECK_EQ(l3.mem_used, PS_POP_BYTES(100, 4) + PS_POP_BYTES(100, 16) + PS_POP_BYTES(100, 256));
    }
    ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 9, (ps_dims_t){2, 2});
    for (uint8_t k = 1; k <= 3; k++) ps_exp_pop(&wr, (ps_coord_t){0, 0}, k, PS_POP_MAX, &lif);   /* 3 x 4096 x 25 B */
    CHECK_EQ(ps_exp_check(copy, ps_exp_end(&wr)), PS_EXP_OK);
    {
        static ps_pop_t pp[PS_EXP_MAX_POPS_PER_NODE];
        ps_net_t n3; ps_exp_local_t l3 = LOCAL(pp);
        ps_net_init(&n3, (ps_coord_t){0, 0}, 0, 0);
        CHECK_EQ(ps_exp_build_net(copy, (ps_coord_t){0, 0}, &n3, &l3), PS_EXP_ERR_MEMORY);
    }
}

/* MODEL records and current stimuli */
static void test_models(void) {
    ps_exp_writer_t wr; ps_lif_params_t lif = ps_synfire_lif();
    ps_q16_t rs[PS_MODEL_PARAMS] = { PS_Q16(0.02), PS_Q16(0.2), PS_Q16(-65.0), PS_Q16(8.0), 0, 0 };
    ps_exp_begin(&wr, blob, PS_EXP_MAX_WORDS, 9, (ps_dims_t){2, 2});
    ps_exp_pop(&wr, (ps_coord_t){0, 0}, 1, 1, &lif);
    ps_exp_model(&wr, (ps_coord_t){0, 0}, 1, PS_MODEL_IZHIKEVICH, rs);
    ps_exp_stim_current(&wr, (ps_coord_t){0, 0}, 1, 50, 550, PS_Q16(10.0));
    uint32_t n = ps_exp_end(&wr);
    CHECK_EQ(ps_exp_check(blob, n), PS_EXP_OK);
    ps_net_t net; ps_exp_local_t loc = LOCAL(pops);
    ps_net_init(&net, (ps_coord_t){0, 0}, 0, 0);
    CHECK_EQ(ps_exp_build_net(blob, (ps_coord_t){0, 0}, &net, &loc), PS_EXP_OK);
    CHECK_EQ(pops[0].model, PS_MODEL_IZHIKEVICH);
    CHECK_EQ(pops[0].v[0], PS_Q16(-65.0));
    /* regular spiking under current 10: Izhikevich's familiar adapting train (11 spikes in 500 ms) */
    unsigned spikes = 0; uint32_t first = 0;
    for (uint32_t t = 0; t < 600; t++) {
        ps_exp_apply_stim(&loc, t, t);
        unsigned k = ps_pop_step(&pops[0], t, 0, 0);
        if (k && !first) first = t;
        spikes += k;
    }
    CHECK_EQ(spikes, 11u);
    CHECK(first >= 50 && first < 60);
    /* an unknown model is rejected */
    ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 9, (ps_dims_t){2, 2});
    ps_exp_pop(&wr, (ps_coord_t){0, 0}, 1, 1, &lif);
    ps_exp_model(&wr, (ps_coord_t){0, 0}, 1, 4, rs);
    CHECK_EQ(ps_exp_check(copy, ps_exp_end(&wr)), PS_EXP_ERR_RECORD);
}

/* An adaptive model's "until" (PS_MODEL_UNTIL, the step in p4): the same run up to that step, and
 * from it on the threshold offset stays where it was (no decay or drift, no rise at a spike). */
static uint32_t adapt_run(uint8_t model, uint32_t until, ps_q16_t u_at[2], unsigned spikes[2]) {
    ps_exp_writer_t wr; ps_lif_params_t lif = ps_synfire_lif();
    /* ALIF: decay_a 0.99, da 0.5 mV. Homeostatic (Q8.24): drift 0.0004, up 0.02, min -0.5, max 2 */
    const ps_q16_t alif[PS_MODEL_PARAMS] = { PS_Q16(0.99), PS_Q16(0.5), 0, 0, (ps_q16_t)until, 0 };
    const ps_q16_t homeo[PS_MODEL_PARAMS] = { 6711, 335544, -8388608, 33554432, (ps_q16_t)until, 0 };
    ps_exp_begin(&wr, blob, PS_EXP_MAX_WORDS, 9, (ps_dims_t){2, 2});
    ps_exp_pop(&wr, (ps_coord_t){0, 0}, 1, 4, &lif);
    ps_exp_model(&wr, (ps_coord_t){0, 0}, 1, (uint8_t)(model | (until != PS_ADAPT_NEVER ? PS_MODEL_UNTIL : 0u)),
                 model == PS_MODEL_ALIF ? alif : homeo);
    ps_exp_stim_current(&wr, (ps_coord_t){0, 0}, 1, 0, 2000, PS_Q16(4.0));
    uint32_t n = ps_exp_end(&wr);
    CHECK_EQ(ps_exp_check(blob, n), PS_EXP_OK);
    ps_net_t net; ps_exp_local_t loc = LOCAL(pops);
    ps_net_init(&net, (ps_coord_t){0, 0}, 0, 0);
    CHECK_EQ(ps_exp_build_net(blob, (ps_coord_t){0, 0}, &net, &loc), PS_EXP_OK);
    CHECK_EQ(pops[0].adapt_until, until);
    spikes[0] = spikes[1] = 0;
    uint32_t changed_after = 0;
    for (uint32_t t = 0; t < 2000; t++) {
        ps_exp_apply_stim(&loc, t, t);
        const ps_q16_t before = pops[0].u[0];
        spikes[t >= 1000] += ps_net_step_at(&net, t, t);
        if (t == 999) u_at[0] = pops[0].u[0];
        if (t >= 1000 && pops[0].u[0] != before) changed_after++;
    }
    u_at[1] = pops[0].u[0];
    return changed_after;
}

static void test_adapt_until(void) {
    for (uint8_t model = PS_MODEL_ALIF; model <= PS_MODEL_HOMEO; model++) {
        ps_q16_t uf[2], ul[2]; unsigned sf[2], sl[2];
        CHECK(adapt_run(model, PS_ADAPT_NEVER, ul, sl) > 0);          /* it keeps adapting ... */
        CHECK_EQ(adapt_run(model, 1000, uf, sf), 0u);                  /* ... or stays from step 1000 on */
        CHECK_EQ(sf[0], sl[0]); CHECK(sf[0] > 0);                      /* the same run up to then */
        CHECK_EQ(uf[0], ul[0]); CHECK_EQ(uf[1], uf[0]);
        CHECK(sf[1] > 0);
    }
    /* only an adaptive model has it, and no other bits: older firmware refused any of these */
    ps_exp_writer_t wr; ps_lif_params_t lif = ps_synfire_lif();
    const ps_q16_t prm[PS_MODEL_PARAMS] = { PS_Q16(0.02), PS_Q16(0.2), PS_Q16(-65.0), PS_Q16(8.0), 10, 0 };
    const uint8_t bad[] = { PS_MODEL_IZHIKEVICH | PS_MODEL_UNTIL, PS_MODEL_UNTIL, 0x20u | PS_MODEL_ALIF, 0x80u | PS_MODEL_HOMEO };
    for (unsigned k = 0; k < sizeof bad; k++) {
        ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 9, (ps_dims_t){2, 2});
        ps_exp_pop(&wr, (ps_coord_t){0, 0}, 1, 1, &lif);
        ps_exp_model(&wr, (ps_coord_t){0, 0}, 1, bad[k], prm);
        CHECK_EQ(ps_exp_check(copy, ps_exp_end(&wr)), PS_EXP_ERR_RECORD);
    }
}

/* THETA: an adaptive population starts at the offsets it gives (a trained copy's), the rest at 0; a THETA for a
 * population that does not adapt, past its neurons, or of the wrong size is refused */
static void recrc(uint32_t *w);
static void test_theta(void) {
    ps_exp_writer_t wr; ps_lif_params_t lif = ps_synfire_lif();
    const ps_q16_t alif[PS_MODEL_PARAMS] = { PS_Q16(1.0), PS_Q16(0.0025), 0, 0, 0, 0 };
    const ps_q16_t u[3] = { PS_Q16(0.25), 7, PS_Q16(1.5) };
    for (uint8_t model = PS_MODEL_ALIF; model <= PS_MODEL_HOMEO; model++) {
        ps_exp_begin(&wr, blob, PS_EXP_MAX_WORDS, 9, (ps_dims_t){2, 2});
        ps_exp_pop(&wr, (ps_coord_t){0, 0}, 1, 5, &lif);
        ps_exp_model(&wr, (ps_coord_t){0, 0}, 1, model, alif);
        ps_exp_theta(&wr, (ps_coord_t){0, 0}, 1, 1, 3, u);
        uint32_t n = ps_exp_end(&wr);
        CHECK_EQ(ps_exp_check(blob, n), PS_EXP_OK);
        ps_net_t net; ps_exp_local_t loc = LOCAL(pops);
        ps_net_init(&net, (ps_coord_t){0, 0}, 0, 0);
        CHECK_EQ(ps_exp_build_net(blob, (ps_coord_t){0, 0}, &net, &loc), PS_EXP_OK);
        CHECK_EQ(pops[0].u[0], 0); CHECK_EQ(pops[0].u[1], u[0]); CHECK_EQ(pops[0].u[2], u[1]);
        CHECK_EQ(pops[0].u[3], u[2]); CHECK_EQ(pops[0].u[4], 0);
        ps_net_init(&net, (ps_coord_t){1, 0}, 0, 0);                   /* (another node's THETA: not this one's) */
        CHECK(ps_exp_build_net(blob, (ps_coord_t){1, 0}, &net, &loc) >= 0);
    }
    {                                                   /* a THETA header with no body, the blob's last word: refused */
        ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 9, (ps_dims_t){2, 2});
        ps_exp_pop(&wr, (ps_coord_t){0, 0}, 1, 5, &lif);
        uint32_t n = ps_exp_end(&wr);
        copy[n] = (uint32_t)PS_REC_THETA << 24;           /* body 0 */
        copy[1] = n + 1; copy[3] += 1u << 16; recrc(copy);
        CHECK_EQ(ps_exp_check(copy, n + 1), PS_EXP_ERR_RECORD);
    }
    ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 9, (ps_dims_t){2, 2});      /* the writer: 0 or 254 offsets overflow */
    ps_exp_theta(&wr, (ps_coord_t){0, 0}, 1, 0, 254, u);
    CHECK(wr.overflow);
    for (unsigned k = 0; k < 3; k++) {
        ps_exp_begin(&wr, copy, PS_EXP_MAX_WORDS, 9, (ps_dims_t){2, 2});
        ps_exp_pop(&wr, (ps_coord_t){0, 0}, 1, 5, &lif);
        if (k != 0) ps_exp_model(&wr, (ps_coord_t){0, 0}, 1, PS_MODEL_ALIF, alif);   /* k 0: plain LIF */
        ps_exp_theta(&wr, (ps_coord_t){0, 0}, 1, k == 1 ? 3 : 0, 3, u);             /* k 1: past its 5 neurons */
        uint32_t n = ps_exp_end(&wr);
        if (k == 2) {                                                   /* k 2: a body one word short of its count */
            uint32_t at = PS_EXP_HDR_WORDS;
            while ((copy[at] >> 24) != PS_REC_THETA) at += 1u + ((copy[at] >> 16) & 0xFFu);
            copy[at + 2] = (copy[at + 2] & 0xFFFFu) | (4u << 16);
            recrc(copy);
            CHECK_EQ(ps_exp_check(copy, n), PS_EXP_ERR_RECORD);
            continue;
        }
        CHECK_EQ(ps_exp_check(copy, n), PS_EXP_OK);
        ps_net_t net; ps_exp_local_t loc = LOCAL(pops);
        ps_net_init(&net, (ps_coord_t){0, 0}, 0, 0);
        CHECK_EQ(ps_exp_build_net(copy, (ps_coord_t){0, 0}, &net, &loc), PS_EXP_ERR_RECORD);
    }
}

/* ---- synapses that learn: the records, and what a node builds from them ---- */

static const uint16_t LEARN_G[18] = { 0, 100, 32768, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53, 59 };

/* The experiment tools/loader/test_psload.py also encodes (LEARN there): six inputs on (0,0), three
 * neurons on (1,0); an all-to-all projection that learns with its starting weights written out,
 * and one synapse in two back again with random starting weights. */
static uint32_t write_learn(uint32_t *buf, uint32_t cap) {
    ps_exp_writer_t wr;
    const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.9), 2 };
    ps_coord_t in = { 0, 0 }, out = { 1, 0 };
    ps_exp_begin(&wr, buf, cap, 41, (ps_dims_t){ 2, 2 });
    ps_exp_pop(&wr, in, 1, 6, &lif);
    ps_exp_pop(&wr, out, 1, 3, &lif);
    ps_exp_proj(&wr, in, 1, out, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.5), 2);
    ps_exp_plast(&wr, out, 1, PS_PLAST_SOFT | PS_PLAST_ALL, 655, 688, 62340, 63387, 0, 0, 1500, 0, 0, 0);
    ps_exp_weights(&wr, out, 1, 0, 18, LEARN_G);
    ps_exp_proj_prob(&wr, out, 1, in, 1, 128, PS_Q16(0.25), 1, 0);
    ps_exp_plast(&wr, in, 1, 0, 328, 328, 62340, 62340, 8192, 24576, 1500, 0, 0, 0);
    ps_exp_stim(&wr, in, 1, 3, 7, PS_Q16(2.0));
    ps_exp_wprobe(&wr, out, 1, 0, 5, 2, 10);
    return ps_exp_end(&wr);
}

static void recrc(uint32_t *w) { w[4] = 0; w[4] = ps_crc32(w, w[1] * 4u); }

/* One projection that learns, src_n x tgt_n all-to-all onto node (1,0): plain, with a fixed total
 * (a whole column at once), or waiting for a reward. */
static ps_exp_status_t build_learner(uint16_t src_n, uint16_t tgt_n, uint8_t flags, uint32_t norm_total, uint32_t plast_syn_max) {
    static uint32_t b[256], mem[(64u << 10) / 4u];
    ps_exp_writer_t wr;
    const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.9), 2 };
    ps_coord_t in = { 0, 0 }, out = { 1, 0 };
    ps_exp_begin(&wr, b, 256, 42, (ps_dims_t){ 2, 2 });
    ps_exp_pop(&wr, in, 1, src_n, &lif);
    ps_exp_pop(&wr, out, 1, tgt_n, &lif);
    ps_exp_proj(&wr, in, 1, out, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.1), 1);
    ps_exp_plast(&wr, out, 1, flags, 655, 688, 62340, 63387, 8192, 8192, PS_PLAST_NEVER, (flags & PS_PLAST_REWARD) ? 65000 : 0,
                 norm_total, norm_total ? tgt_n : 0);
    uint32_t n = ps_exp_end(&wr);
    CHECK(n > 0); CHECK_EQ(ps_exp_check(b, n), PS_EXP_OK);
    ps_net_t net; ps_pop_t pops[PS_EXP_MAX_POPS_PER_NODE];
    ps_exp_local_t loc = { .pops = pops, .mem = mem, .mem_bytes = sizeof mem, .plast_syn_max = plast_syn_max };
    ps_net_init(&net, out, 0, 0);
    return ps_exp_build_net(b, out, &net, &loc);
}

/* How many synapses may learn (docs/17, 1b): 16,384 a node, counting twice those that wait for a
 * reward; 4,096 in a projection that works on a whole column at once; and a node without PSRAM
 * says 4,096 (plast_syn_max). */
static void test_learning_limits(void) {
    CHECK_EQ(PS_EXP_MAX_PLAST_SYN, 16384u); CHECK_EQ(PS_PLAST_MAX_SYN, 16384u);
    CHECK_EQ(build_learner(128, 128, 0, 0, 0), PS_EXP_OK);
    CHECK_EQ(build_learner(129, 128, 0, 0, 0), PS_EXP_ERR_TOO_MANY);                 /* one projection past it */
    CHECK_EQ(build_learner(128, 128, 0, 0, PS_EXP_SRAM_PLAST_SYN), PS_EXP_ERR_TOO_MANY);   /* a node without PSRAM */
    CHECK_EQ(build_learner(64, 64, 0, 0, PS_EXP_SRAM_PLAST_SYN), PS_EXP_OK);
    CHECK_EQ(build_learner(65, 64, 0, 0, PS_EXP_SRAM_PLAST_SYN), PS_EXP_ERR_TOO_MANY);
    CHECK_EQ(build_learner(128, 64, PS_PLAST_REWARD, 0, 0), PS_EXP_OK);               /* 8,192 that wait: twice */
    CHECK_EQ(build_learner(129, 64, PS_PLAST_REWARD, 0, 0), PS_EXP_ERR_TOO_MANY);
    CHECK_EQ(build_learner(64, 64, 0, 4u * PS_PLAST_G1, 0), PS_EXP_OK);                /* a fixed total: 4,096 */
    CHECK_EQ(build_learner(65, 64, 0, 4u * PS_PLAST_G1, 0), PS_EXP_ERR_TOO_MANY);
}

static void test_learning(void) {
    static uint32_t b[400], c[400];
    static uint32_t mem[2][2048];
    uint32_t n = write_learn(b, 400);
    CHECK(n > 0);
    CHECK_EQ(ps_exp_check(b, n), PS_EXP_OK);

    /* node (1,0): the all-to-all projection, with the weights that were written out */
    ps_net_t net; ps_pop_t pops[PS_EXP_MAX_POPS_PER_NODE];
    ps_exp_local_t loc = { .pops = pops, .mem = mem[0], .mem_bytes = sizeof mem[0] };
    ps_net_init(&net, (ps_coord_t){ 1, 0 }, 0, 0);
    CHECK_EQ(ps_exp_build_net(b, (ps_coord_t){ 1, 0 }, &net, &loc), PS_EXP_OK);
    CHECK_EQ(loc.nplast, 1); CHECK_EQ(net.nplast, 1); CHECK_EQ(loc.plast_ordinal[0], 0); CHECK_EQ(loc.plast_pop[0], 1);
    ps_plast_t *pl = &loc.plast[0];
    CHECK_EQ(pl->src_n, 6); CHECK_EQ(pl->tgt_n, 3); CHECK_EQ(pl->nsyn, 18); CHECK(pl->dense);
    CHECK_EQ(pl->flags, PS_PLAST_SOFT | PS_PLAST_ALL); CHECK_EQ(pl->a_plus, 655); CHECK_EQ(pl->a_minus, 688);
    CHECK_EQ(pl->d_plus, 62340); CHECK_EQ(pl->d_minus, 63387); CHECK_EQ(pl->until, 1500);
    CHECK_EQ(pl->slots, pops[0].slots);
    for (uint16_t i = 0; i < 6; i++) for (uint16_t j = 0; j < 3; j++) CHECK_EQ(ps_plast_get(pl, i, j), LEARN_G[i * 3 + j]);
    CHECK_EQ(loc.nwprobe, 1);
    CHECK_EQ(loc.wprobe[0].plast, 0); CHECK_EQ(loc.wprobe[0].pre, 5); CHECK_EQ(loc.wprobe[0].post, 2);
    CHECK_EQ(loc.wprobe[0].every, 10); CHECK_EQ(loc.wprobe[0].ordinal, 0); CHECK_EQ(loc.wprobe[0].pop_id, 1);
    CHECK(pl->lazy);                                                    /* plain STDP: rows brought up to date when needed */
    CHECK_EQ(loc.mem_used, PS_POP_BYTES(3, pops[0].slots) + ps_plast_block_bytes(6, 3, pops[0].slots, true, false, false));

    {   /* the same node with a second pool for the weights (a node with PSRAM): the same synapses, elsewhere */
        static uint32_t hot[2048], syn[64];
        ps_net_t n2; ps_pop_t p2[PS_EXP_MAX_POPS_PER_NODE];
        ps_exp_local_t l2 = { .pops = p2, .mem = hot, .mem_bytes = sizeof hot, .syn_mem = syn, .syn_bytes = sizeof syn };
        ps_net_init(&n2, (ps_coord_t){ 1, 0 }, 0, 0);
        CHECK_EQ(ps_exp_build_net(b, (ps_coord_t){ 1, 0 }, &n2, &l2), PS_EXP_OK);
        CHECK_EQ(l2.mem_used, PS_POP_BYTES(3, p2[0].slots) + 4u * ps_plast_lazy_hot_words(6, 3, p2[0].slots, false));
        CHECK_EQ(l2.syn_used, 4u * PS_PLAST_SYN_WORDS(6, 3, true, false)); CHECK_EQ(l2.syn_used, 36);
        CHECK(l2.plast[0].g == (uint16_t *)syn);
        for (uint16_t i = 0; i < 6; i++) for (uint16_t j = 0; j < 3; j++) CHECK_EQ(ps_plast_get(&l2.plast[0], i, j), LEARN_G[i * 3 + j]);
        l2.syn_bytes = 32;                                              /* a pool too small for them */
        ps_net_init(&n2, (ps_coord_t){ 1, 0 }, 0, 0);
        CHECK_EQ(ps_exp_build_net(b, (ps_coord_t){ 1, 0 }, &n2, &l2), PS_EXP_ERR_MEMORY);
        /* a first place for the weights (a node's SRAM before its PSRAM): there while they fit, whole, else in the pool */
        static uint32_t first[64];
        l2.syn_bytes = sizeof syn; l2.syn_first = first; l2.syn_first_bytes = sizeof first;
        ps_net_init(&n2, (ps_coord_t){ 1, 0 }, 0, 0);
        CHECK_EQ(ps_exp_build_net(b, (ps_coord_t){ 1, 0 }, &n2, &l2), PS_EXP_OK);
        CHECK_EQ(l2.syn_first_used, 36u); CHECK_EQ(l2.syn_used, 0u); CHECK(l2.plast[0].g == (uint16_t *)first);
        for (uint16_t i = 0; i < 6; i++) for (uint16_t j = 0; j < 3; j++) CHECK_EQ(ps_plast_get(&l2.plast[0], i, j), LEARN_G[i * 3 + j]);
        l2.syn_first_bytes = 32;                                        /* too small for the projection: all of it in the pool */
        ps_net_init(&n2, (ps_coord_t){ 1, 0 }, 0, 0);
        CHECK_EQ(ps_exp_build_net(b, (ps_coord_t){ 1, 0 }, &n2, &l2), PS_EXP_OK);
        CHECK_EQ(l2.syn_first_used, 0u); CHECK_EQ(l2.syn_used, 36u); CHECK(l2.plast[0].g == (uint16_t *)syn);
        l2.syn_bytes = 32;                                              /* and neither holds it */
        ps_net_init(&n2, (ps_coord_t){ 1, 0 }, 0, 0);
        CHECK_EQ(ps_exp_build_net(b, (ps_coord_t){ 1, 0 }, &n2, &l2), PS_EXP_ERR_MEMORY);
    }

    /* node (0,0): one synapse in two, each starting somewhere between a quarter and three quarters */
    ps_net_t net0; ps_pop_t pops0[PS_EXP_MAX_POPS_PER_NODE];
    ps_exp_local_t loc0 = { .pops = pops0, .mem = mem[1], .mem_bytes = sizeof mem[1] };
    ps_net_init(&net0, (ps_coord_t){ 0, 0 }, 0, 0);
    CHECK_EQ(ps_exp_build_net(b, (ps_coord_t){ 0, 0 }, &net0, &loc0), PS_EXP_OK);
    CHECK_EQ(loc0.nplast, 1); CHECK_EQ(loc0.plast_ordinal[0], 1); CHECK_EQ(loc0.nwprobe, 0);
    unsigned there = 0, differ = 0; uint16_t first = 0;
    for (uint16_t i = 0; i < 3; i++) for (uint16_t j = 0; j < 6; j++) {
        uint16_t g = ps_plast_get(&loc0.plast[0], i, j);
        CHECK_EQ(g != PS_PLAST_ABSENT, ps_hash3(net0.proj[0].seed, i, j) < net0.proj[0].threshold);
        if (g == PS_PLAST_ABSENT) continue;
        CHECK(g >= 8192 && g <= 24576);
        if (!there++) first = g; else differ += g != first;
    }
    CHECK(there >= 4 && there <= 14); CHECK(differ > 0);
    CHECK_EQ(loc0.plast[0].until, 1500);

    /* what is refused */
    #define BAD(change, status) do { memcpy(c, b, n * 4u); change; recrc(c); CHECK_EQ(ps_exp_check(c, c[1]), status); } while (0)
    uint32_t at[12], type[12], nrec = b[3] >> 16, i = PS_EXP_HDR_WORDS;
    for (uint32_t r = 0; r < nrec; r++) { at[r] = i; type[r] = b[i] >> 24; i += 1u + ((b[i] >> 16) & 0xFFu); }
    CHECK_EQ(type[3], PS_REC_PLAST); CHECK_EQ(type[4], PS_REC_WEIGHTS); CHECK_EQ(type[6], PS_REC_PLAST); CHECK_EQ(type[8], PS_REC_WPROBE);
    uint32_t p = at[3] + 1, wts = at[4] + 1, q = at[6] + 1, wp = at[8] + 1;
    BAD((void)0, PS_EXP_OK);
    BAD(c[p] ^= 1u << 16, PS_EXP_ERR_RECORD);                       /* names another population than its projection */
    BAD(c[p] |= 8u << 24, PS_EXP_ERR_RECORD);                       /* a flag nobody knows */
    BAD(c[p + 1] = 32769u, PS_EXP_ERR_RECORD);                      /* a_plus above 1 */
    BAD(c[p + 1] = 32769u << 16, PS_EXP_ERR_RECORD);
    BAD(c[q + 3] = 24576u | 8192u << 16, PS_EXP_ERR_RECORD);        /* starting range backwards */
    BAD(c[q + 3] = 0u | 32769u << 16, PS_EXP_ERR_RECORD);
    BAD(c[p + 5] = 1, PS_EXP_ERR_RECORD);                           /* an eligibility's decay without the reward flag */
    BAD(c[p + 7] = 1, PS_EXP_ERR_RECORD);                           /* normalising every step, to no total */
    BAD(c[p + 6] = 32768, PS_EXP_ERR_RECORD);                       /* and a total with no turn */
    BAD((c[p + 6] = 1024u * 32768u + 1u, c[p + 7] = 10), PS_EXP_ERR_RECORD);   /* more than every source at full weight */
    BAD((c[p + 6] = 32768, c[p + 7] = 0x10000), PS_EXP_ERR_RECORD);
    BAD((c[q + 6] = 32768, c[q + 7] = 10), PS_EXP_OK);
    BAD((c[at[2] + 1] = (c[at[2] + 1] & 0xFFFFFFu) | (uint32_t)PS_CONN_ONE_TO_ONE << 24, c[p + 6] = 32768, c[p + 7] = 10), PS_EXP_ERR_RECORD);   /* one input each: nothing to share */
    BAD(c[at[2] + 1] = (c[at[2] + 1] & 0xFFFFFFu) | (uint32_t)PS_CONN_RAMP << 24, PS_EXP_ERR_RECORD);     /* a ramp cannot learn */
    BAD(c[at[2] + 1] = (c[at[2] + 1] & 0xFFFFFFu) | (uint32_t)PS_CONN_ONE_TO_ONE << 24, PS_EXP_OK);
    BAD((c[at[2] + 1] = (c[at[2] + 1] & 0xFFFFFFu) | (uint32_t)PS_CONN_ONE_TO_ONE << 24, c[at[2] + 4] |= 16u << 16), PS_EXP_ERR_RECORD);   /* nor a one-to-one at an offset */
    BAD(c[at[5] + 4] |= 3u << 8, PS_EXP_ERR_RECORD);                /* nor a projection with a delay span */
    BAD(c[wts] ^= 1u << 16, PS_EXP_ERR_RECORD);                     /* weights for another population */
    BAD(c[wts + 1] = 0u | 15u << 16, PS_EXP_ERR_RECORD);            /* a count that does not fit its body */
    BAD(c[wp + 2] = 0u, PS_EXP_ERR_RECORD);                         /* a probe every 0 steps */
    BAD(c[wp] |= 1u << 24, PS_EXP_ERR_RECORD);
    #undef BAD
    {   /* a PLAST with no projection before it; weights with no PLAST before them */
        ps_exp_writer_t wr; const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.9), 2 };
        ps_exp_begin(&wr, c, 400, 1, (ps_dims_t){ 2, 2 });
        ps_exp_pop(&wr, (ps_coord_t){ 0, 0 }, 1, 4, &lif);
        ps_exp_plast(&wr, (ps_coord_t){ 0, 0 }, 1, 0, 1, 1, 1, 1, 0, 0, 5, 0, 0, 0);
        CHECK_EQ(ps_exp_check(c, ps_exp_end(&wr)), PS_EXP_ERR_RECORD);
        ps_exp_begin(&wr, c, 400, 1, (ps_dims_t){ 2, 2 });
        ps_exp_pop(&wr, (ps_coord_t){ 0, 0 }, 1, 4, &lif);
        ps_exp_proj(&wr, (ps_coord_t){ 0, 0 }, 1, (ps_coord_t){ 0, 0 }, 1, PS_CONN_ONE_TO_ONE, PS_Q16(0.5), 1);
        ps_exp_weights(&wr, (ps_coord_t){ 0, 0 }, 1, 0, 4, LEARN_G);
        CHECK_EQ(ps_exp_check(c, ps_exp_end(&wr)), PS_EXP_ERR_RECORD);
    }
    /* things only the node that builds it can see */
    #define BUILD(change, status) do { memcpy(c, b, n * 4u); change; recrc(c); CHECK_EQ(ps_exp_check(c, c[1]), PS_EXP_OK); \
        ps_net_init(&net, (ps_coord_t){ 1, 0 }, 0, 0); CHECK_EQ(ps_exp_build_net(c, (ps_coord_t){ 1, 0 }, &net, &loc), status); } while (0)
    BUILD((void)0, PS_EXP_OK);
    BUILD(c[wts + 1] = 1u | 18u << 16, PS_EXP_ERR_RECORD);          /* weights past the last synapse */
    BUILD(c[wp + 1] = 6u | 2u << 16, PS_EXP_ERR_RECORD);            /* a probe on a synapse that is not there */
    BUILD(c[wp + 2] = 1u | 10u << 16, PS_EXP_ERR_RECORD);           /* or on a projection of another node */
    BUILD(c[wp + 2] = 7u | 10u << 16, PS_EXP_ERR_RECORD);
    #undef BUILD
    loc.mem_bytes = PS_POP_BYTES(3, pops[0].slots) + ps_plast_block_bytes(6, 3, pops[0].slots, true, false, false) - 4u;   /* no room for the weights */
    ps_net_init(&net, (ps_coord_t){ 1, 0 }, 0, 0);
    CHECK_EQ(ps_exp_build_net(b, (ps_coord_t){ 1, 0 }, &net, &loc), PS_EXP_ERR_MEMORY);
}

#if PS_EXP_VPROBE
/* VPROBE (docs/19, stage 2): checked, found for its node, one a population. */
static void test_vprobe(void) {
    ps_exp_writer_t wr;
    const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.9), 2 };
    ps_exp_begin(&wr, blob, PS_EXP_MAX_WORDS, 30, (ps_dims_t){ 2, 2 });
    ps_exp_pop(&wr, (ps_coord_t){ 1, 0 }, 1, 10, &lif);
    ps_exp_pop(&wr, (ps_coord_t){ 1, 0 }, 2, 5, &lif);
    ps_exp_vprobe(&wr, (ps_coord_t){ 1, 0 }, 2, 3);
    ps_exp_vprobe(&wr, (ps_coord_t){ 1, 0 }, 2, 7);           /* a second for the same population: ignored */
    ps_exp_vprobe(&wr, (ps_coord_t){ 1, 0 }, 9, 1);           /* no such population there: ignored */
    uint32_t n = ps_exp_end(&wr);
    CHECK(n > 0); CHECK_EQ(ps_exp_check(blob, n), PS_EXP_OK);
    static ps_pop_t pp[PS_EXP_MAX_POPS_PER_NODE]; ps_net_t net; ps_exp_local_t loc = LOCAL(pp);
    ps_net_init(&net, (ps_coord_t){ 1, 0 }, 0, 0);
    CHECK_EQ(ps_exp_build_net(blob, (ps_coord_t){ 1, 0 }, &net, &loc), PS_EXP_OK);
    ps_vprobe_t vp[PS_EXP_MAX_POPS_PER_NODE];
    CHECK_EQ(ps_exp_vprobes(blob, (ps_coord_t){ 1, 0 }, &loc, net.npops, vp, PS_EXP_MAX_POPS_PER_NODE), 1u);
    CHECK_EQ(vp[0].pop_id, 2); CHECK_EQ(vp[0].pop_index, 1); CHECK_EQ(vp[0].every, 3);
    CHECK_EQ(ps_exp_vprobes(blob, (ps_coord_t){ 0, 0 }, &loc, net.npops, vp, PS_EXP_MAX_POPS_PER_NODE), 0u);
    /* what is refused: every 0, its high bits, word 0's top byte */
    uint32_t at = PS_EXP_HDR_WORDS, nrec = blob[3] >> 16;
    for (uint32_t r = 0; r < nrec && (blob[at] >> 24) != PS_REC_VPROBE; r++) at += 1u + ((blob[at] >> 16) & 0xFFu);
    CHECK_EQ(blob[at] >> 24, (uint32_t)PS_REC_VPROBE);
    memcpy(copy, blob, n * 4u); copy[at + 2] = 0; recrc(copy); CHECK_EQ(ps_exp_check(copy, n), PS_EXP_ERR_RECORD);
    memcpy(copy, blob, n * 4u); copy[at + 2] = 3u | 1u << 16; recrc(copy); CHECK_EQ(ps_exp_check(copy, n), PS_EXP_ERR_RECORD);
    memcpy(copy, blob, n * 4u); copy[at + 1] |= 1u << 24; recrc(copy); CHECK_EQ(ps_exp_check(copy, n), PS_EXP_ERR_RECORD);
    /* a node in use keeps its whole-population probes as they were when the net grows or shrinks */
    static uint32_t other[PS_EXP_MAX_WORDS];
    ps_exp_begin(&wr, other, PS_EXP_MAX_WORDS, 30, (ps_dims_t){ 2, 2 });
    ps_exp_pop(&wr, (ps_coord_t){ 1, 0 }, 1, 10, &lif);
    ps_exp_pop(&wr, (ps_coord_t){ 1, 0 }, 2, 5, &lif);
    uint32_t m = ps_exp_end(&wr);
    CHECK(m > 0);
    CHECK(ps_exp_node_grows(other, other, (ps_coord_t){ 1, 0 }));
    CHECK(!ps_exp_node_grows(other, blob, (ps_coord_t){ 1, 0 }));           /* a VPROBE added */
    CHECK(!ps_exp_node_grows(blob, other, (ps_coord_t){ 1, 0 }));           /* one taken away */
    CHECK(ps_exp_node_grows(other, blob, (ps_coord_t){ 0, 0 }));            /* (not this node's) */
    bool keep[PS_NET_MAX_PROJ]; unsigned nold = 0;
    CHECK(!ps_exp_node_shrinks(blob, other, (ps_coord_t){ 1, 0 }, keep, PS_NET_MAX_PROJ, &nold));
}

#if PS_NET_PLASTIC
/* WSNAP (docs/19, stage 4): checked, found for the node its projection learns on, one a projection. */
static void test_wsnap(void) {
    ps_exp_writer_t wr;
    const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.9), 2 };
    ps_coord_t in = { 0, 0 }, out = { 1, 0 };
    static uint32_t plain[PS_EXP_MAX_WORDS];
    for (int with = 0; with < 2; with++) {
        ps_exp_begin(&wr, with ? blob : plain, PS_EXP_MAX_WORDS, 32, (ps_dims_t){ 2, 2 });
        ps_exp_pop(&wr, in, 1, 6, &lif);
        ps_exp_pop(&wr, out, 1, 3, &lif);
        ps_exp_proj(&wr, in, 1, out, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.5), 2);
        ps_exp_plast(&wr, out, 1, PS_PLAST_SOFT | PS_PLAST_ALL, 655, 688, 62340, 63387, 0, 0, 1500, 0, 0, 0);
        ps_exp_proj_prob(&wr, out, 1, in, 1, 128, PS_Q16(0.25), 1, 0);
        ps_exp_plast(&wr, in, 1, 0, 328, 328, 62340, 62340, 8192, 24576, 1500, 0, 0, 0);
        if (with) {
            ps_exp_wsnap(&wr, out, 1, 0, 10, 4);
            ps_exp_wsnap(&wr, out, 1, 0, 20, 4);                  /* a second for the same projection: ignored */
            ps_exp_wsnap(&wr, out, 1, 1, 20, 4);                  /* projection 1 learns on (0,0): ignored here */
            ps_exp_wsnap(&wr, in, 1, 1, 30, 5);
        }
        CHECK(ps_exp_end(&wr) > 0);
    }
    uint32_t n = blob[1];
    CHECK_EQ(ps_exp_check(blob, n), PS_EXP_OK);
    static ps_pop_t pp[PS_EXP_MAX_POPS_PER_NODE]; ps_net_t net; ps_exp_local_t loc = LOCAL(pp);
    ps_wsnap_t ws[PS_EXP_MAX_PLAST];
    ps_net_init(&net, out, 0, 0);
    CHECK_EQ(ps_exp_build_net(blob, out, &net, &loc), PS_EXP_OK);
    CHECK_EQ(ps_exp_wsnaps(blob, out, &loc, ws, PS_EXP_MAX_PLAST), 1u);
    CHECK_EQ(ws[0].plast, 0); CHECK_EQ(ws[0].pop_id, 1); CHECK_EQ(ws[0].ordinal, 0); CHECK_EQ(ws[0].every, 10); CHECK_EQ(ws[0].per_step, 4);
    uint16_t pre, post;
    ps_exp_syn_ends(&loc.plast[0], 7, &pre, &post); CHECK_EQ(pre, 2); CHECK_EQ(post, 1);    /* all-to-all, 3 targets */
    ps_net_init(&net, in, 0, 0);
    CHECK_EQ(ps_exp_build_net(blob, in, &net, &loc), PS_EXP_OK);
    CHECK_EQ(ps_exp_wsnaps(blob, in, &loc, ws, PS_EXP_MAX_PLAST), 1u);
    CHECK_EQ(ws[0].ordinal, 1); CHECK_EQ(ws[0].every, 30); CHECK_EQ(ws[0].per_step, 5);
    /* what is refused: every 0, per_step 0 or its high bits, word 0's top byte */
    uint32_t at = PS_EXP_HDR_WORDS, nrec = blob[3] >> 16;
    for (uint32_t r = 0; r < nrec && (blob[at] >> 24) != PS_REC_WSNAP; r++) at += 1u + ((blob[at] >> 16) & 0xFFu);
    CHECK_EQ(blob[at] >> 24, (uint32_t)PS_REC_WSNAP);
    memcpy(copy, blob, n * 4u); copy[at + 2] = 0; recrc(copy); CHECK_EQ(ps_exp_check(copy, n), PS_EXP_ERR_RECORD);
    memcpy(copy, blob, n * 4u); copy[at + 3] = 0; recrc(copy); CHECK_EQ(ps_exp_check(copy, n), PS_EXP_ERR_RECORD);
    memcpy(copy, blob, n * 4u); copy[at + 3] = 4u | 1u << 16; recrc(copy); CHECK_EQ(ps_exp_check(copy, n), PS_EXP_ERR_RECORD);
    memcpy(copy, blob, n * 4u); copy[at + 1] |= 1u << 24; recrc(copy); CHECK_EQ(ps_exp_check(copy, n), PS_EXP_ERR_RECORD);
    /* a node in use keeps its whole-projection probes as they were when the net grows or shrinks */
    CHECK(!ps_exp_node_grows(plain, blob, out));                 /* a WSNAP added */
    CHECK(!ps_exp_node_grows(blob, plain, out));                 /* one taken away */
    CHECK(ps_exp_node_grows(blob, blob, out));
    bool keep[PS_NET_MAX_PROJ]; unsigned nold = 0;
    CHECK(!ps_exp_node_shrinks(blob, plain, out, keep, PS_NET_MAX_PROJ, &nold));
}
#endif
#endif

int main(int argc, char **argv) {
    /* `test_experiment dump` prints the default synfire blob, one hex word per
     * line, for the Python cross-check (tools/loader/test_psload.py). */
    if (argc > 1 && strcmp(argv[1], "dump") == 0) {
        ps_synfire_cfg_t cfg = ps_synfire_defaults();
        uint32_t n = ps_exp_write_synfire(blob, PS_EXP_MAX_WORDS, 0, (ps_dims_t){2, 2}, cfg.n, cfg.weight, cfg.delay, cfg.pop_id);
        for (uint32_t i = 0; i < n; i++) printf("%08x\n", blob[i]);
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "dump-learn") == 0) {     /* and one with synapses that learn */
        uint32_t n = write_learn(blob, PS_EXP_MAX_WORDS);
        for (uint32_t i = 0; i < n; i++) printf("%08x\n", blob[i]);
        return 0;
    }
    test_crc();
    test_format();
    test_probes();
    test_models();
    test_adapt_until();
    test_theta();
    test_learning();
    test_learning_limits();
#if PS_EXP_VPROBE
    test_vprobe();
#if PS_NET_PLASTIC
    test_wsnap();
#endif
#endif
    test_synfire_equivalence((ps_dims_t){2, 2});
    test_synfire_equivalence((ps_dims_t){4, 4});
    test_synfire_equivalence((ps_dims_t){5, 3});
    test_random_routing();
    test_two_rings();
    test_random_kinds();
    test_balance();
    test_compiled_equivalence();
#if PS_NET_POOL_EXT
    test_external_pool();
#endif
    return CHECK_DONE();
}
