/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Synapses that learn (picospinn/plast.h): the rule's arithmetic by hand, its bounds, that a
 * projection which does not learn delivers exactly what a static one does, and that the weights
 * do not depend on the order or the moment spikes are taken in. */
#include "check.h"
#include <string.h>
#include "picospinn/net.h"
#include "picospinn/keys.h"
#include "picospinn/plast.h"
#include "picospinn/trials.h"

#define SLOTS 16u
#define A_PLUS 328u                    /* 0.01 */
#define A_MINUS 393u                   /* 0.012 */
#define D20 62340u                     /* round(exp(-1/20) * 65536) */

static const ps_lif_params_t LIF = { .v_rest = 0, .v_reset = 0, .v_th = PS_Q16(1.0), .decay = PS_Q16(0.9), .refrac = 0 };

/* ---- one source, one target: the arithmetic ---- */
static ps_pop_t P1; static uint32_t M1[PS_POP_BYTES(1, SLOTS) / 4];
static ps_plast_t L1; static uint32_t ML1[PS_PLAST_WORDS(1, 1, SLOTS, true)];

static void pair_setup(uint8_t flags, uint16_t g0) {
    CHECK(ps_pop_init(&P1, 1, 1, &LIF, SLOTS, M1, sizeof M1));
    CHECK(ps_plast_init(&L1, 1, 1, SLOTS, true, ML1, sizeof ML1));
    L1.a_plus = A_PLUS; L1.a_minus = A_MINUS; L1.d_plus = D20; L1.d_minus = D20; L1.flags = flags;
    ps_plast_fill(&L1, g0);
}
/* run steps 0..last with a tiny weight (it never fires the target by itself); the source is due at
 * `pre`, and the target is made to fire at `post` */
static uint16_t pair_run(int pre, int post, int last) {
    for (int t = 0; t <= last; t++) {
        if (t == pre) ps_plast_pre(&L1, (uint32_t)t, 0);
        if (t == post) ps_pop_input(&P1, (uint32_t)t, 0, PS_Q16(2.0), 0);
        ps_plast_step(&L1, &P1, PS_Q16(0.001), (uint32_t)t, (uint32_t)t);
        if (ps_pop_step(&P1, (uint32_t)t, 0, 0)) ps_plast_post(&L1, 0);
    }
    return ps_plast_get(&L1, 0, 0);
}

/* ---- a small network, twice: for the comparisons ---- */
#define NS 12u                         /* sources, on node (1,0), population 1 */
#define NT 5u
typedef struct {
    ps_net_t net; ps_pop_t pop; uint32_t mem[PS_POP_BYTES(NT, SLOTS) / 4];
    ps_plast_t pl[3]; uint32_t plmem[3][PS_PLAST_WORDS(NS, NT, SLOTS, true)];
    uint32_t out[4000]; unsigned nout; uint32_t now;
} side_t;
static side_t A, B;

static void note(void *ctx, uint32_t key) { side_t *s = ctx; if (s->nout < 4000) s->out[s->nout++] = (s->now << 8) | ps_mc_neuron(key); }

/* three projections from the same sources, delays 1, 3 and 0: all-to-all, one-to-one, and one in
 * three at random. plastic: with learning state; learn: and with the rule switched on */
static void side_setup(side_t *s, bool plastic, bool learn, uint8_t flags) {
    memset(s, 0, sizeof *s);
    ps_net_init(&s->net, (ps_coord_t){ 0, 0 }, note, s);
    CHECK(ps_pop_init(&s->pop, 2, NT, &LIF, SLOTS, s->mem, sizeof s->mem));
    CHECK_EQ(ps_net_add_pop(&s->net, &s->pop), 0);
    const ps_conn_t conn[3] = { PS_CONN_ALL_TO_ALL, PS_CONN_ONE_TO_ONE, PS_CONN_FIXED_PROB };
    const uint16_t delay[3] = { 1, 3, 0 };
    const double weight[3] = { 0.11, 0.7, 0.35 };
    for (unsigned k = 0; k < 3; k++) {
        ps_proj_t pr = { .key = ps_mc_key(1, 0, 0, 1, 0), .mask = PS_MC_POP_KEYMASK, .target = 0, .conn = conn[k],
                         .weight = PS_Q16(weight[k]), .delay = delay[k], .seed = 77, .threshold = 0x55555555u, .src_n = NS };
        if (plastic) {
            ps_plast_t *pl = &s->pl[k];
            CHECK(ps_plast_init(pl, NS, NT, SLOTS, conn[k] != PS_CONN_ONE_TO_ONE, s->plmem[k], sizeof s->plmem[k]));
            if (conn[k] == PS_CONN_FIXED_PROB) ps_plast_sparse(pl, pr.seed, pr.threshold);
            if (learn) { pl->a_plus = 2000; pl->a_minus = 2400; pl->d_plus = D20; pl->d_minus = 60000; pl->flags = flags; ps_plast_fill(pl, 20000); }
            pr.plast = pl;
        }
        CHECK(ps_net_add_proj(&s->net, &pr));
    }
    ps_net_compile(&s->net);
}

/* the spikes sent at step `sent`: the same for both sides, a few sources at random */
static unsigned sent_at(uint32_t sent, uint16_t who[NS]) {
    unsigned n = 0;
    for (uint16_t i = 0; i < NS; i++) if (ps_hash3(1234, sent, i) % 5u == 0) who[n++] = i;
    return n;
}

static void post_one(void *ctx, uint8_t pop, uint16_t neuron) { (void)pop; ps_plast_post(ctx, neuron); }

int main(void) {
    /* ---- the arithmetic, one pair ---- */
    pair_setup(0, 16384);                                   /* source and target on the same step: the source counts as first */
    CHECK_EQ(pair_run(5, 5, 6), 16384 + ((A_PLUS * 4096u) >> 12));
    pair_setup(0, 16384);                                   /* source 3 steps before: its trace has decayed three times */
    uint32_t x = 4096; for (int k = 0; k < 3; k++) x = (x * D20) >> 16;
    CHECK_EQ(x, 3525);
    CHECK_EQ(pair_run(5, 8, 9), 16384 + ((A_PLUS * x) >> 12));
    CHECK_EQ(16384 + ((A_PLUS * x) >> 12), 16666);
    pair_setup(0, 16384);                                   /* target 1 step before the source: weaker */
    CHECK_EQ(pair_run(6, 5, 7), 16384 - ((A_MINUS * ((4096u * D20) >> 16)) >> 12));
    CHECK_EQ(16384 - ((A_MINUS * ((4096u * D20) >> 16)) >> 12), 16011);
    pair_setup(0, 16384);                                   /* far apart (10 time constants): nothing */
    CHECK_EQ(pair_run(5, 205, 206), 16384);
    pair_setup(0, 16384);                                   /* neither order without the other spike */
    CHECK_EQ(pair_run(5, -1, 50), 16384);
    pair_setup(0, 16384);
    CHECK_EQ(pair_run(-1, 5, 50), 16384);

    /* nearest spike only, or every earlier spike */
    for (unsigned all = 0; all < 2; all++) {
        pair_setup(all ? PS_PLAST_ALL : 0, 16384);
        for (uint32_t t = 0; t <= 4; t++) {                 /* the source at steps 2 and 3, the target at 4 */
            if (t == 2 || t == 3) ps_plast_pre(&L1, t, 0);
            if (t == 4) ps_pop_input(&P1, t, 0, PS_Q16(2.0), 0);
            ps_plast_step(&L1, &P1, PS_Q16(0.001), t, t);
            if (ps_pop_step(&P1, t, 0, 0)) ps_plast_post(&L1, 0);
        }
        uint32_t one = (4096u * D20) >> 16, two = ((((4096u * D20) >> 16) + 4096u) * D20) >> 16;
        CHECK_EQ(ps_plast_get(&L1, 0, 0), 16384 + ((A_PLUS * (all ? two : one)) >> 12));
    }

    /* ---- bounds ---- */
    pair_setup(0, 32700);                                   /* hard: stops at 1 and at 0 */
    CHECK_EQ(pair_run(5, 5, 6), 32768);
    pair_setup(0, 100);
    CHECK_EQ(pair_run(6, 5, 7), 0);
    pair_setup(PS_PLAST_SOFT, 16384);                       /* soft: half way, half the change */
    CHECK_EQ(pair_run(5, 5, 6), 16384 + 164);
    pair_setup(PS_PLAST_SOFT, 32768);                       /* at the bound, none */
    CHECK_EQ(pair_run(5, 5, 6), 32768);
    pair_setup(PS_PLAST_SOFT, 8192);                        /* a quarter of the way up, a quarter of the weakening */
    CHECK_EQ(pair_run(6, 5, 7), 8192 - (((A_MINUS * ((4096u * D20) >> 16)) >> 12) * 8192u >> 15));
    pair_setup(PS_PLAST_SOFT, 16384);                       /* many pairings: closer and closer, never past */
    for (int k = 0; k < 3000; k++) { ps_plast_pre(&L1, 0, 0); ps_plast_step(&L1, &P1, 0, 0, 0); ps_plast_post(&L1, 0); L1.x[0] = 0; L1.y[0] = 0; }
    CHECK(ps_plast_get(&L1, 0, 0) > 32000 && ps_plast_get(&L1, 0, 0) <= 32768);

    /* learning ends at `until`; delivery goes on */
    pair_setup(0, 16384);
    L1.until = 5;
    CHECK_EQ(pair_run(5, 5, 6), 16384);
    pair_setup(0, 16384);
    L1.until = 6;
    CHECK_EQ(pair_run(5, 5, 6), 16384 + 328);

    /* ---- reward: the change waits in an eligibility, and a reward turns it into weight ---- */
    {
        static uint32_t mr[PS_PLAST_WORDS_R(1, 1, SLOTS, true, true)];
        #define REWARD_SETUP() do { CHECK(ps_pop_init(&P1, 1, 1, &LIF, SLOTS, M1, sizeof M1)); \
            CHECK(ps_plast_init_reward(&L1, 1, 1, SLOTS, true, mr, sizeof mr)); \
            L1.a_plus = A_PLUS; L1.a_minus = A_MINUS; L1.d_plus = D20; L1.d_minus = D20; L1.d_e = 65209; /* tau_e 200 */ \
            ps_plast_fill(&L1, 16384); } while (0)
        REWARD_SETUP();
        CHECK(L1.flags & PS_PLAST_REWARD);
        CHECK_EQ(pair_run(5, 5, 6), 16384);                 /* a pairing alone changes nothing */
        CHECK_EQ(L1.e[0], 328); CHECK_EQ(L1.te[0], 5);       /* kept as it was made, with the step: nothing is done to it meanwhile */
        for (uint32_t t = 7; t <= 30; t++) { ps_plast_step(&L1, &P1, PS_Q16(0.001), t, t); ps_pop_step(&P1, t, 0, 0); }
        CHECK_EQ(L1.e[0], 328); CHECK_EQ(L1.te[0], 5);
        /* 25 steps on it is worth 328 * d^25, d = 65209 / 65536: by hand, from d's powers 1, 8 and 16 (25 = 1 + 8 + 16) */
        uint32_t d1 = 65209, d2 = (d1 * d1) >> 16, d4 = (d2 * d2) >> 16, d8 = (d4 * d4) >> 16, d16 = (d8 * d8) >> 16;
        uint32_t f25 = (((d1 * d8) >> 16) * d16) >> 16;
        CHECK_EQ((328u * f25) >> 16, 289);                   /* 328 * exp(-25 / 200) = 289.5 */
        ps_plast_add_reward(&L1, PS_Q16(1.0));               /* a reward: the synapse moves by what is left, at the next step */
        CHECK_EQ(ps_plast_get(&L1, 0, 0), 16384);
        ps_plast_step(&L1, &P1, PS_Q16(0.001), 31, 31);      /* at the start of step 31: worth what it was at the end of step 30 */
        CHECK_EQ(ps_plast_get(&L1, 0, 0), 16384 + 289);
        ps_plast_step(&L1, &P1, PS_Q16(0.001), 32, 32);      /* once: the reward is spent, the eligibility is not */
        CHECK_EQ(ps_plast_get(&L1, 0, 0), 16384 + 289);
        CHECK_EQ(L1.e[0], 328);
        ps_plast_add_reward(&L1, PS_Q16(-2.0));              /* a punishment twice as large: back past where it began */
        ps_plast_step(&L1, &P1, PS_Q16(0.001), 33, 33);
        CHECK(ps_plast_get(&L1, 0, 0) < 16384 && ps_plast_get(&L1, 0, 0) > 16384 - 2 * 328);
        ps_plast_add_reward(&L1, PS_Q16(0.5)); ps_plast_add_reward(&L1, PS_Q16(0.5));      /* rewards add up */
        CHECK_EQ(L1.reward, PS_Q16(1.0));

        REWARD_SETUP();                                      /* a second pairing: what the first is worth by then, plus the new change */
        pair_run(5, 5, 6);
        for (uint32_t t = 7; t <= 13; t++) {
            if (t == 13) { ps_plast_pre(&L1, 13, 0); ps_pop_input(&P1, 13, 0, PS_Q16(2.0), 0); }
            ps_plast_step(&L1, &P1, PS_Q16(0.001), t, t);
            if (ps_pop_step(&P1, t, 0, 0)) ps_plast_post(&L1, 0);
        }
        uint32_t y13 = 4096; for (int q = 0; q < 8; q++) y13 = (y13 * D20) >> 16;            /* the target's own trace, 8 steps old, weakens first */
        CHECK_EQ(L1.e[0], (int16_t)(((328u * d8) >> 16) - ((A_MINUS * y13) >> 12) + 328u)); CHECK_EQ(L1.te[0], 13);
        CHECK_EQ(L1.e[0], 380);                              /* 8 steps: one power from the table */

        REWARD_SETUP();                                      /* the target first: a negative eligibility, so a reward weakens */
        CHECK_EQ(pair_run(6, 5, 7), 16384);
        CHECK(L1.e[0] < 0 && L1.e[0] > -380 && L1.e[0] < -350); CHECK_EQ(L1.te[0], 6);
        int32_t made = L1.e[0];
        ps_plast_add_reward(&L1, PS_Q16(1.0));
        ps_plast_step(&L1, &P1, PS_Q16(0.001), 8, 8);        /* worth, at the end of step 7, one step of fading: toward zero */
        CHECK_EQ(ps_plast_get(&L1, 0, 0), 16384 - (int32_t)(((uint32_t)-made * d1) >> 16));

        REWARD_SETUP();                                      /* bounds hold: a huge reward stops at 1, a huge punishment at 0 */
        pair_run(5, 5, 6);
        ps_plast_add_reward(&L1, PS_Q16(1000.0)); ps_plast_step(&L1, &P1, 0, 7, 7);
        CHECK_EQ(ps_plast_get(&L1, 0, 0), 32768);
        ps_plast_add_reward(&L1, PS_Q16(-1000.0)); ps_plast_step(&L1, &P1, 0, 8, 8);
        CHECK_EQ(ps_plast_get(&L1, 0, 0), 0);

        REWARD_SETUP();                                      /* a reward after learning has ended does nothing */
        L1.until = 7;
        pair_run(5, 5, 6);
        ps_plast_add_reward(&L1, PS_Q16(1.0)); ps_plast_step(&L1, &P1, 0, 7, 7);
        CHECK_EQ(ps_plast_get(&L1, 0, 0), 16384);

        REWARD_SETUP();                                      /* a long wait: the eligibility is worth nothing, and so is the reward */
        pair_run(5, 5, 6);
        for (uint32_t t = 7; t < 6000; t++) ps_plast_step(&L1, &P1, 0, t, t);
        ps_plast_add_reward(&L1, PS_Q16(1.0)); ps_plast_step(&L1, &P1, 0, 6000, 6000);
        CHECK_EQ(ps_plast_get(&L1, 0, 0), 16384);
        for (uint32_t t = 6001; t < 49152 + 10; t++) ps_plast_step(&L1, &P1, 0, t, t);       /* and in the end it is forgotten: */
        CHECK_EQ(L1.e[0], 0);                                /* its 16-bit step would otherwise come round again */
        for (uint32_t t = 49152 + 10; t < 65536 + 40; t++) ps_plast_step(&L1, &P1, 0, t, t);
        ps_plast_add_reward(&L1, PS_Q16(1.0)); ps_plast_step(&L1, &P1, 0, 65536 + 40, 65536 + 40);
        CHECK_EQ(ps_plast_get(&L1, 0, 0), 16384);
        #undef REWARD_SETUP
        ps_plast_t bad;
        CHECK(!ps_plast_init_reward(&bad, 1, 1, SLOTS, true, mr, sizeof mr - 4));      /* the eligibility needs its room */
    }

    /* ---- a trials environment: cue, choice, reward ---- */
    {
        /* latency 2, window 20; A at (1,0) pop 1, B at (1,1) pop 1; every 200 steps from step 100;
         * A always rewarded (+1), B never (it gets the miss, -0.5) */
        const uint32_t env[7] = { 2u << 24, 2u << 16 | 20u << 24, 1u | 1u << 16, 1u | 1u << 8 | 1u << 16, 200u | 100u << 16,
                                  255u | 0u << 8 | 16u << 16 | (uint32_t)(uint8_t)-8 << 24, 7 };
        ps_trials_t t; ps_trial_t out;
        ps_trials_init(&t, env, 99);
        CHECK(!t.one_arm); CHECK_EQ(t.reward, PS_Q16(1.0)); CHECK_EQ(t.miss, PS_Q16(-0.5));
        CHECK(!ps_trials_cue(&t, 99)); CHECK(ps_trials_cue(&t, 100)); CHECK(!ps_trials_cue(&t, 101)); CHECK(ps_trials_cue(&t, 300));
        unsigned ended = 0;
        for (uint32_t r = 0; r < 1000; r++) {
            /* trial 0: nobody answers. trial 1: A at 305. trial 2: B first (505), then A. trial 3: both at 710, A more.
             * trial 4: A answers too late (925), which is outside the window */
            uint32_t a = (r == 305 || r == 510 || r == 925) ? 1 : r == 710 ? 3 : 0, b = (r == 505) ? 1 : r == 710 ? 2 : 0;
            if (!ps_trials_outputs(&t, r, a, b, &out)) continue;
            CHECK_EQ(out.trial, ended); CHECK_EQ(out.cue, 100 + 200 * ended);
            CHECK_EQ(r, out.cue + 20);                                   /* decided when the window closes */
            CHECK_EQ(out.step, r + 2 + PS_TRIALS_REWARD_AFTER);          /* and rewarded a fixed few steps on */
            const uint8_t choice[5] = { 0, 1, 2, 1, 0 };
            const int32_t value[5] = { 0, PS_Q16(1.0), PS_Q16(-0.5), PS_Q16(1.0), 0 };
            CHECK_EQ(out.choice, choice[ended]); CHECK_EQ(out.value, value[ended]);
            ended++;
        }
        CHECK_EQ(ended, 5);
        /* one arm (B names the same population as A): B's counts are not looked at */
        uint32_t one[7]; memcpy(one, env, sizeof one); one[3] = one[2];
        ps_trials_init(&t, one, 99);
        CHECK(t.one_arm);
        for (uint32_t r = 0; r < 200; r++) if (ps_trials_outputs(&t, r, r == 104, 9, &out)) { CHECK_EQ(out.choice, 1); CHECK_EQ(out.value, PS_Q16(1.0)); }
        /* a probability in between: about that share of the answers are rewarded, the same ones every time */
        uint32_t half[7]; memcpy(half, one, sizeof half); half[5] = 128u | 16u << 16;
        unsigned got[2] = { 0, 0 };
        for (unsigned again = 0; again < 2; again++) {
            ps_trials_init(&t, half, 99);
            for (uint32_t r = 0; r < 200u * 400u; r++)
                if (ps_trials_outputs(&t, r, ps_trials_cue(&t, r), 0, &out)) got[again] += out.value != 0;
        }
        CHECK(got[0] > 160 && got[0] < 240); CHECK_EQ(got[0], got[1]);
    }

    /* what does not fit is refused */
    {
        ps_plast_t bad; static uint32_t big[PS_PLAST_WORDS(64, 64, SLOTS, true)];
        CHECK(ps_plast_init(&bad, 64, 64, SLOTS, true, big, sizeof big));
        CHECK(!ps_plast_init(&bad, 64, 65, SLOTS, true, big, sizeof big));            /* more than 4096 synapses, and the memory */
        CHECK(!ps_plast_init(&bad, 64, 64, SLOTS, true, big, sizeof big - 4));
        CHECK(!ps_plast_init(&bad, 64, 64, 12, true, big, sizeof big));              /* a ring is a power of two */
        CHECK(!ps_plast_init(&bad, 0, 4, SLOTS, true, big, sizeof big));
        CHECK(ps_plast_init(&bad, 1024, 256, SLOTS, false, big, sizeof big));          /* one-to-one keeps only the pairs */
        CHECK_EQ(bad.nsyn, 256);
        CHECK_EQ(ps_plast_get(&bad, 3, 3), 32768); CHECK_EQ(ps_plast_get(&bad, 3, 4), PS_PLAST_ABSENT);
    }

    /* ---- a projection that does not learn is the static projection, to the last bit ---- */
    side_setup(&A, false, false, 0);
    side_setup(&B, true, false, 0);
    for (uint32_t t = 1; t < 3000; t++) {
        uint16_t who[NS]; unsigned n = sent_at(t - 1u, who);
        for (unsigned k = 0; k < n; k++) {
            ps_net_on_spike(&A.net, ps_mc_key(1, 0, 0, 1, who[k]), t);
            ps_net_on_spike(&B.net, ps_mc_key(1, 0, 0, 1, who[k]), t);
        }
        A.now = B.now = t;
        unsigned sa = ps_net_step(&A.net, t), sb = ps_net_step(&B.net, t);
        CHECK_EQ(sa, sb);
        if (memcmp(A.pop.v, B.pop.v, NT * sizeof *A.pop.v) != 0) { CHECK(!"voltages differ"); break; }
    }
    CHECK(A.nout > 300);
    CHECK_EQ(A.nout, B.nout);
    CHECK(memcmp(A.out, B.out, A.nout * sizeof *A.out) == 0);
    {                                                       /* one in three: the same synapses as the static projection has */
        unsigned present = 0;
        for (uint16_t i = 0; i < NS; i++) for (uint16_t j = 0; j < NT; j++) {
            bool there = ps_plast_get(&B.pl[2], i, j) != PS_PLAST_ABSENT;
            CHECK_EQ(there, ps_hash3(77, i, j) < 0x55555555u);
            present += there;
        }
        CHECK(present > 10 && present < 30);
    }

    /* ---- learning does not depend on how the spikes come in ----
     * A takes each spike in on time and in order. B takes them in a shuffled order, some a
     * step early (in the step they were sent, as a fast link can deliver them). */
    for (unsigned variant = 0; variant < 2; variant++) {
        uint8_t flags = variant ? (PS_PLAST_SOFT | PS_PLAST_ALL) : 0;
        side_setup(&A, true, true, flags);
        side_setup(&B, true, true, flags);
        bool taken[NS];                                     /* B: spikes of step t already taken in at step t */
        memset(taken, 0, sizeof taken);
        for (uint32_t t = 1; t < 6000; t++) {
            uint16_t who[NS]; unsigned n = sent_at(t - 1u, who);
            for (unsigned k = 0; k < n; k++) ps_net_on_spike_sent(&A.net, ps_mc_key(1, 0, 0, 1, who[k]), t - 1u, t);
            for (unsigned k = n; k > 1; k--) { unsigned j = rnd() % k; uint16_t tmp = who[k - 1]; who[k - 1] = who[j]; who[j] = tmp; }
            for (unsigned k = 0; k < n; k++) if (!taken[who[k]]) ps_net_on_spike_sent(&B.net, ps_mc_key(1, 0, 0, 1, who[k]), t - 1u, t);
            memset(taken, 0, sizeof taken);
            n = sent_at(t, who);                            /* some of this step's, early */
            for (unsigned k = 0; k < n; k++) if (rnd() % 3u == 0) { taken[who[k]] = true; ps_net_on_spike_sent(&B.net, ps_mc_key(1, 0, 0, 1, who[k]), t, t); }
            A.now = B.now = t;
            CHECK_EQ(ps_net_step(&A.net, t), ps_net_step(&B.net, t));
        }
        CHECK(A.nout > 200);
        CHECK_EQ(A.nout, B.nout);
        CHECK(memcmp(A.out, B.out, A.nout * sizeof *A.out) == 0);
        CHECK(B.net.spikes_early == 0 && A.net.spikes_late == 0 && B.net.spikes_late == 0);
        unsigned moved = 0;
        for (unsigned k = 0; k < 3; k++) {
            CHECK(memcmp(A.pl[k].g, B.pl[k].g, A.pl[k].nsyn * sizeof *A.pl[k].g) == 0);
            CHECK_EQ(A.pl[k].lost, 0); CHECK_EQ(B.pl[k].lost, 0);
            for (uint32_t s = 0; s < A.pl[k].nsyn; s++) moved += A.pl[k].g[s] != 20000 && A.pl[k].g[s] != PS_PLAST_ABSENT;
        }
        CHECK(moved > 40);                                  /* and it did learn something */
    }

    /* a state made for another projection is refused */
    {
        side_setup(&A, false, false, 0);
        ps_plast_t pl; static uint32_t m[PS_PLAST_WORDS(NS, NT, SLOTS, true)];
        ps_proj_t pr = { .key = ps_mc_key(1, 0, 0, 1, 0), .mask = PS_MC_POP_KEYMASK, .conn = PS_CONN_ALL_TO_ALL, .weight = PS_Q16(0.1), .src_n = NS, .plast = &pl };
        CHECK(ps_plast_init(&pl, NS, NT, SLOTS, true, m, sizeof m));
        CHECK(ps_net_add_proj(&A.net, &pr));
        pr.conn = PS_CONN_RAMP;        CHECK(!ps_net_add_proj(&A.net, &pr));
        pr.conn = PS_CONN_ONE_TO_ONE;  CHECK(!ps_net_add_proj(&A.net, &pr));          /* made dense */
        pr.conn = PS_CONN_FIXED_PROB; pr.span = 2; CHECK(!ps_net_add_proj(&A.net, &pr));
        pr.span = 0; pr.src_n = NS + 1; CHECK(!ps_net_add_proj(&A.net, &pr));
        CHECK(ps_plast_init(&pl, NS, NT, 8, true, m, sizeof m));                     /* another ring */
        pr.src_n = NS;                 CHECK(!ps_net_add_proj(&A.net, &pr));
    }
    /* ---- normalisation: a neuron's inputs are scaled to a fixed total, one neuron a step ---- */
    {
        static ps_pop_t pop; static uint32_t pm[PS_POP_BYTES(3, SLOTS) / 4];
        static ps_plast_t pl; static uint32_t m[PS_PLAST_WORDS(4, 3, SLOTS, true)];
        CHECK(ps_pop_init(&pop, 1, 3, &LIF, SLOTS, pm, sizeof pm));
        CHECK(ps_plast_init(&pl, 4, 3, SLOTS, true, m, sizeof m));
        pl.a_plus = 1; pl.d_plus = D20; pl.d_minus = D20;        /* learning on; no spikes, so nothing else changes */
        pl.norm_total = 32768; pl.norm_every = 5;
        const uint16_t g0[4][3] = { { 1000, 30000, 0 }, { 2000, 30000, 0 }, { 3000, PS_PLAST_ABSENT, 0 }, { 4000, 100, 0 } };
        for (uint16_t i = 0; i < 4; i++) for (uint16_t j = 0; j < 3; j++) pl.g[i * 3u + j] = g0[i][j];
        ps_plast_step(&pl, &pop, PS_Q16(0.1), 0, 0);             /* step 0: neuron 0 only. 32768 / 10000, rounded down */
        uint64_t f = ((uint64_t)32768 << 16) / 10000u;
        for (uint16_t i = 0; i < 4; i++) {
            CHECK_EQ(ps_plast_get(&pl, i, 0), (uint16_t)((g0[i][0] * f) >> 16));
            CHECK_EQ(ps_plast_get(&pl, i, 1), g0[i][1]);
        }
        CHECK_EQ(ps_plast_get(&pl, 0, 0), 3276); CHECK_EQ(ps_plast_get(&pl, 3, 0), 13107);
        uint32_t sum = 0; for (uint16_t i = 0; i < 4; i++) sum += ps_plast_get(&pl, i, 0);
        CHECK(sum <= 32768 && sum >= 32768 - 4);                 /* each rounds down: at most one short per synapse */
        ps_plast_step(&pl, &pop, PS_Q16(0.1), 1, 1);             /* step 1: neuron 1, scaled down; the missing synapse stays missing */
        f = ((uint64_t)32768 << 16) / 60100u;
        CHECK_EQ(ps_plast_get(&pl, 0, 1), (uint16_t)((30000u * f) >> 16));
        CHECK_EQ(ps_plast_get(&pl, 2, 1), PS_PLAST_ABSENT);
        CHECK_EQ(ps_plast_get(&pl, 3, 1), (uint16_t)((100u * f) >> 16));
        ps_plast_step(&pl, &pop, PS_Q16(0.1), 2, 2);             /* step 2: neuron 2 is all zero: left alone */
        for (uint16_t i = 0; i < 4; i++) CHECK_EQ(ps_plast_get(&pl, i, 2), 0);
        uint16_t was = ps_plast_get(&pl, 0, 0);
        ps_plast_step(&pl, &pop, PS_Q16(0.1), 3, 3); ps_plast_step(&pl, &pop, PS_Q16(0.1), 4, 4);   /* steps 3, 4: nobody's turn */
        pl.g[0] = 100;
        ps_plast_step(&pl, &pop, PS_Q16(0.1), 4, 4); CHECK_EQ(ps_plast_get(&pl, 0, 0), 100);
        ps_plast_step(&pl, &pop, PS_Q16(0.1), 5, 5); CHECK(ps_plast_get(&pl, 0, 0) != 100);       /* step 5: neuron 0 again */
        (void)was;
        /* a total out of reach: one factor for all, and a synapse stops at 1 */
        pl.norm_total = 4u * 32768u; pl.g[0] = 1; pl.g[3] = 2; pl.g[6] = 30000; pl.g[9] = 0;
        ps_plast_step(&pl, &pop, PS_Q16(0.1), 10, 10);
        CHECK_EQ(ps_plast_get(&pl, 0, 0), 4); CHECK_EQ(ps_plast_get(&pl, 1, 0), 8); CHECK_EQ(ps_plast_get(&pl, 2, 0), 32768); CHECK_EQ(ps_plast_get(&pl, 3, 0), 0);
        /* learning over (`until`), or the rule off: no scaling either */
        pl.norm_total = 32768; pl.until = 15; pl.g[0] = 7;
        ps_plast_step(&pl, &pop, PS_Q16(0.1), 15, 15); CHECK_EQ(ps_plast_get(&pl, 0, 0), 7);
        pl.until = PS_PLAST_NEVER; pl.a_plus = 0;
        ps_plast_step(&pl, &pop, PS_Q16(0.1), 20, 20); CHECK_EQ(ps_plast_get(&pl, 0, 0), 7);
    }
    /* ---- the weights in a block of their own: every number the same as in one block ---- */
    {
        enum { S = 40, T = 6 };
        static ps_pop_t pa, pb; static uint32_t ma[PS_POP_BYTES(T, SLOTS) / 4], mb[PS_POP_BYTES(T, SLOTS) / 4];
        static ps_plast_t one, two;
        static uint32_t m1[PS_PLAST_WORDS_R(S, T, SLOTS, true, true)], hot[PS_PLAST_HOT_WORDS(S, T, SLOTS)], syn[PS_PLAST_SYN_WORDS(S, T, true, true)];
        CHECK(ps_pop_init(&pa, 1, T, &LIF, SLOTS, ma, sizeof ma)); CHECK(ps_pop_init(&pb, 1, T, &LIF, SLOTS, mb, sizeof mb));
        CHECK(ps_plast_init_reward(&one, S, T, SLOTS, true, m1, sizeof m1));
        CHECK(ps_plast_init_split(&two, S, T, SLOTS, true, true, hot, sizeof hot, syn, sizeof syn));
        CHECK(!ps_plast_init_split(&two, S, T, SLOTS, true, true, hot, sizeof hot - 4, syn, sizeof syn));
        CHECK(!ps_plast_init_split(&two, S, T, SLOTS, true, true, hot, sizeof hot, syn, sizeof syn - 4));
        CHECK(!ps_plast_init_split(&two, S, T, SLOTS, true, true, hot, sizeof hot, 0, 0));
        CHECK(ps_plast_init_split(&two, S, T, SLOTS, true, true, hot, sizeof hot, syn, sizeof syn));
        CHECK(two.g == (uint16_t *)syn && (void *)two.e == (void *)(syn + (S * T + 1) / 2) && two.te == (uint16_t *)(two.e + S * T) && (void *)two.ring == (void *)hot);
        ps_plast_t *both[2] = { &one, &two }; ps_pop_t *pop[2] = { &pa, &pb };
        for (int k = 0; k < 2; k++) {
            ps_plast_t *pl = both[k];
            pl->a_plus = 900; pl->a_minus = 700; pl->d_plus = D20; pl->d_minus = D20; pl->d_e = 65209; pl->flags |= PS_PLAST_SOFT | PS_PLAST_ALL;
            pl->norm_total = 9u * 32768u; pl->norm_every = 7;
            ps_plast_sparse(pl, 99, 0xC0000000u);
            for (uint32_t s2 = 0; s2 < pl->nsyn; s2++) if (pl->g[s2] != PS_PLAST_ABSENT) pl->g[s2] = (uint16_t)(ps_hash3(5, s2, 0) % 20000u + 4000u);
        }
        unsigned fired = 0;
        for (uint32_t t = 0; t < 3000; t++) {
            for (int k = 0; k < 2; k++) {
                for (uint16_t i = 0; i < S; i++) if (ps_hash3(11, t, i) % 9u == 0) ps_plast_pre(both[k], t + (i & 3u), i);
                if (t % 41u == 17u) ps_plast_add_reward(both[k], (ps_hash3(13, t, 0) & 1u) ? PS_Q16(1.0) : -PS_Q16(0.5));
                ps_plast_step(both[k], pop[k], PS_Q16(0.12), t, t);
                fired += ps_pop_step(pop[k], t, post_one, both[k]);
            }
            if (t % 250u == 249u || t < 5) {
                CHECK(memcmp(one.g, two.g, S * T * sizeof *one.g) == 0);
                CHECK(memcmp(one.e, two.e, S * T * sizeof *one.e) == 0 && memcmp(one.te, two.te, S * T * sizeof *one.te) == 0);
                CHECK(memcmp(one.x, two.x, S * sizeof *one.x) == 0 && memcmp(one.y, two.y, T * sizeof *one.y) == 0);
            }
        }
        CHECK(fired > 200);
        unsigned moved = 0;
        for (uint32_t s2 = 0; s2 < one.nsyn; s2++) moved += one.g[s2] != PS_PLAST_ABSENT && one.g[s2] != (uint16_t)(ps_hash3(5, s2, 0) % 20000u + 4000u);
        CHECK(moved > 100);
    }
    /* ---- lazy rows: every weight, whenever it is read, is what changing it at once would have made it ---- */
    for (unsigned variant = 0; variant < 8; variant++) {
        enum { T = 37 };                                            /* more than 32 targets: two words of history a step */
        const uint16_t S = (variant & 4u) ? 64 : 45;                /* 64: the history is exactly as long as the sweep */
        static ps_pop_t pa, pb; static uint32_t ma[PS_POP_BYTES(T, SLOTS) / 4], mb[PS_POP_BYTES(T, SLOTS) / 4];
        static ps_plast_t now, lazy;
        static uint32_t m1[PS_PLAST_WORDS(64, T, SLOTS, true)], hot[4096], syn[(64 * T + 1) / 2];
        CHECK(ps_pop_init(&pa, 1, T, &LIF, SLOTS, ma, sizeof ma)); CHECK(ps_pop_init(&pb, 1, T, &LIF, SLOTS, mb, sizeof mb));
        CHECK(ps_plast_init(&now, S, T, SLOTS, true, m1, sizeof m1));
        CHECK(4u * ps_plast_lazy_hot_words(S, T, SLOTS, false) <= sizeof hot);
        if (variant & 1u) {                                         /* the weights in a block of their own, or after the rest */
            CHECK(ps_plast_init_lazy(&lazy, S, T, SLOTS, false, hot, 4u * ps_plast_lazy_hot_words(S, T, SLOTS, false), syn, sizeof syn));
            CHECK(!ps_plast_init_lazy(&lazy, S, T, SLOTS, false, hot, 4u * ps_plast_lazy_hot_words(S, T, SLOTS, false) - 4u, syn, sizeof syn));
            CHECK(ps_plast_init_lazy(&lazy, S, T, SLOTS, false, hot, 4u * ps_plast_lazy_hot_words(S, T, SLOTS, false), syn, sizeof syn));
        } else {
            static uint32_t all[4096 + (64 * T + 1) / 2];
            CHECK(!ps_plast_init_lazy(&lazy, S, T, SLOTS, false, all, ps_plast_block_bytes(S, T, SLOTS, true, false, false) - 4u, 0, 0));
            CHECK(ps_plast_init_lazy(&lazy, S, T, SLOTS, false, all, ps_plast_block_bytes(S, T, SLOTS, true, false, false), 0, 0));
        }
        CHECK(lazy.lazy && !now.lazy);
        ps_plast_t *both[2] = { &now, &lazy }; ps_pop_t *pop[2] = { &pa, &pb };
        for (int k = 0; k < 2; k++) {
            ps_plast_t *pl = both[k];
            pl->a_plus = 700; pl->a_minus = 650; pl->d_plus = (variant & 2u) ? 65000 : D20; pl->d_minus = D20;     /* a slow trace outlasts the sweep */
            pl->flags |= (uint8_t)((variant & 1u ? PS_PLAST_SOFT : 0u) | (variant & 2u ? PS_PLAST_ALL : 0u));
            pl->until = 2600;
            ps_plast_sparse(pl, 99, 0xD0000000u);
            for (uint32_t s2 = 0; s2 < pl->nsyn; s2++) if (pl->g[s2] != PS_PLAST_ABSENT) pl->g[s2] = (uint16_t)(ps_hash3(5, s2, variant) % 20000u + 4000u);
        }
        unsigned fired = 0, read = 0, differ = 0;
        for (uint32_t t = 0; t < 3000; t++) {
            /* some sources busy, some firing once in hundreds of steps (left alone far longer than the sweep) */
            for (int k = 0; k < 2; k++) {
                for (uint16_t i = 0; i < S; i++)
                    if (ps_hash3(11 + variant, t, i) % (i % 5u == 0 ? 400u : 9u) == 0) ps_plast_pre(both[k], t + (i & 3u), i);
                ps_plast_step(both[k], pop[k], PS_Q16(0.09), t, t);
                fired += ps_pop_step(pop[k], t, post_one, both[k]);
            }
            for (unsigned q = 0; q < 3; q++) {                      /* reading a weight in the middle changes nothing */
                uint16_t i = (uint16_t)(ps_hash3(21, t, q) % S), j = (uint16_t)(ps_hash3(22, t, q) % T);
                if (ps_hash3(23, t, q) % 7u == 0) { read++; differ += ps_plast_get(&now, i, j) != ps_plast_get(&lazy, i, j); }
            }
            if (t % 500u == 499u) {
                ps_plast_sync(&lazy);
                differ += memcmp(now.g, lazy.g, (size_t)S * T * sizeof *now.g) != 0;
            }
        }
        ps_plast_sync(&lazy);
        CHECK_EQ(differ, 0); CHECK(read > 500); CHECK(fired > 400);
        CHECK(memcmp(now.g, lazy.g, (size_t)S * T * sizeof *now.g) == 0);
        CHECK(memcmp(now.y, lazy.y, T * sizeof *now.y) == 0);
        unsigned moved = 0;
        for (uint32_t s2 = 0; s2 < now.nsyn; s2++) moved += now.g[s2] != PS_PLAST_ABSENT && now.g[s2] != (uint16_t)(ps_hash3(5, s2, variant) % 20000u + 4000u);
        CHECK(moved > 300);
    }
    /* ---- lazy rows: what a row delivers is what delivering at once does, input for input: learning nothing (how
     * a network carries trained weights), only strengthening, past its "until"; with a range; into a target
     * shorter than the projection; and up against the 32-bit limit ---- */
    for (unsigned variant = 0; variant < 12; variant++) {
        enum { T = 37, S = 45 };
        const uint16_t there = (variant & 4u) ? T - 6 : T;          /* the population has fewer neurons than the projection has targets */
        static ps_pop_t pa, pb; static uint32_t ma[PS_POP_BYTES(T, SLOTS) / 4], mb[PS_POP_BYTES(T, SLOTS) / 4];
        static ps_plast_t now, lazy;
        static uint32_t m1[PS_PLAST_WORDS(S, T, SLOTS, true)], all[4096 + (S * T + 1) / 2];
        CHECK(ps_pop_init(&pa, 1, there, &LIF, SLOTS, ma, sizeof ma)); CHECK(ps_pop_init(&pb, 1, there, &LIF, SLOTS, mb, sizeof mb));
        CHECK(ps_plast_init(&now, S, T, SLOTS, true, m1, sizeof m1));
        CHECK(ps_plast_init_lazy(&lazy, S, T, SLOTS, false, all, ps_plast_block_bytes(S, T, SLOTS, true, false, false), 0, 0));
        ps_plast_t *both[2] = { &now, &lazy }; ps_pop_t *pop[2] = { &pa, &pb };
        const unsigned kind = variant % 3u;                         /* 0: learns nothing; 1: only strengthens; 2: learns until step 300 */
        const bool huge = variant >= 6;                             /* weights that reach the 32-bit limit */
        for (int k = 0; k < 2; k++) {
            ps_plast_t *pl = both[k];
            pl->a_plus = kind ? 700 : 0; pl->a_minus = kind == 2 ? 650 : 0; pl->d_plus = D20; pl->d_minus = D20;
            pl->until = kind == 2 ? 300 : 0xFFFFFFFFu;
            pl->w_min = !(variant & 1u) ? 0 : huge ? PS_Q16(-9000) : PS_Q16(-0.02);   /* a range: a small g takes away */
            if (variant & 2u) ps_plast_sparse(pl, 99, 0xD0000000u);
            for (uint32_t s2 = 0; s2 < pl->nsyn; s2++) if (pl->g[s2] != PS_PLAST_ABSENT) pl->g[s2] = (uint16_t)(ps_hash3(6, s2, variant) % 30000u);
        }
        const ps_q16_t weight = huge ? PS_Q16(9000) : PS_Q16(0.09);
        unsigned differ = 0, fired = 0, full = 0, empty = 0;
        for (uint32_t t = 0; t < 900; t++) {
            for (int k = 0; k < 2; k++) {
                for (uint16_t i = 0; i < S; i++)
                    if (ps_hash3(31 + variant, t, i) % (huge ? 3u : 9u) == 0) ps_plast_pre(both[k], t + (i & 3u), i);
                ps_plast_step(both[k], pop[k], weight, t, t);
            }
            differ += memcmp(ps_pop_row(&pa, t), ps_pop_row(&pb, t), there * sizeof(ps_q16_t)) != 0;      /* what is about to be taken in */
            for (uint16_t j = 0; j < there; j++) { full += ps_pop_row(&pb, t)[j] == INT32_MAX; empty += ps_pop_row(&pb, t)[j] == INT32_MIN; }
            for (int k = 0; k < 2; k++) fired += ps_pop_step(pop[k], t, post_one, both[k]);
            differ += memcmp(pa.v, pb.v, there * sizeof *pa.v) != 0;
        }
        ps_plast_sync(&lazy);
        CHECK_EQ(differ, 0); CHECK(huge || fired > 100);
        CHECK(memcmp(now.g, lazy.g, (size_t)S * T * sizeof *now.g) == 0);
        CHECK(huge ? full > 0 : full == 0);                         /* both limits were reached */
        CHECK(huge && (variant & 1u) ? empty > 0 : empty == 0);
    }

    /* ---- lazy rows with reward: the same weights and the same eligibilities as doing everything at once ---- */
    for (unsigned variant = 0; variant < 6; variant++) {
        enum { T = 37 };
        const uint16_t S = (variant & 1u) ? 64 : 45;
        static ps_pop_t pa, pb; static uint32_t ma[PS_POP_BYTES(T, SLOTS) / 4], mb[PS_POP_BYTES(T, SLOTS) / 4];
        static ps_plast_t now, lazy;
        static uint32_t m1[PS_PLAST_WORDS_R(64, T, SLOTS, true, true)], hot[4096], syn[(64 * T + 1) / 2 + 64 * T];
        CHECK(ps_pop_init(&pa, 1, T, &LIF, SLOTS, ma, sizeof ma)); CHECK(ps_pop_init(&pb, 1, T, &LIF, SLOTS, mb, sizeof mb));
        CHECK(ps_plast_init_reward(&now, S, T, SLOTS, true, m1, sizeof m1));
        CHECK(4u * ps_plast_lazy_hot_words(S, T, SLOTS, true) <= sizeof hot);
        CHECK(!ps_plast_init_lazy(&lazy, S, T, SLOTS, true, hot, 4u * ps_plast_lazy_hot_words(S, T, SLOTS, true) - 4u, syn, sizeof syn));
        CHECK(ps_plast_init_lazy(&lazy, S, T, SLOTS, true, hot, 4u * ps_plast_lazy_hot_words(S, T, SLOTS, true), syn, sizeof syn));
        CHECK(lazy.lazy && lazy.e && lazy.rw && !now.lazy);
        ps_plast_t *both[2] = { &now, &lazy }; ps_pop_t *pop[2] = { &pa, &pb };
        for (int k = 0; k < 2; k++) {
            ps_plast_t *pl = both[k];
            pl->a_plus = 900; pl->a_minus = 700; pl->d_plus = (variant & 2u) ? 65000 : D20; pl->d_minus = D20;
            pl->d_e = (variant >= 4u) ? 64000 : 65209;              /* tau_e about 42 steps, or 200 */
            pl->flags |= (uint8_t)((variant & 1u ? PS_PLAST_SOFT : 0u) | (variant & 2u ? PS_PLAST_ALL : 0u));
            pl->until = 5200;
            ps_plast_sparse(pl, 99, 0xD0000000u);
            for (uint32_t s2 = 0; s2 < pl->nsyn; s2++) if (pl->g[s2] != PS_PLAST_ABSENT) pl->g[s2] = (uint16_t)(ps_hash3(5, s2, variant) % 20000u + 4000u);
        }
        unsigned fired = 0, read = 0, differ = 0, rewards = 0;
        for (uint32_t t = 0; t < 6000; t++) {
            /* rewards: a few scattered, then (steps 2000-2100) one on every step, more than a row can keep waiting for;
             * and one, at 5300, after learning has ended */
            int32_t rwd = 0;
            if (ps_hash3(31 + variant, t, 0) % 97u == 0) rwd = (ps_hash3(32, t, 0) & 1u) ? PS_Q16(0.7) : -PS_Q16(0.4);
            if (t >= 2000 && t < 2100) rwd = (t & 1u) ? PS_Q16(0.05) : -PS_Q16(0.03);
            if (t == 5300) rwd = PS_Q16(1.0);
            rewards += rwd != 0;
            for (int k = 0; k < 2; k++) {
                for (uint16_t i = 0; i < S; i++)
                    if (ps_hash3(11 + variant, t, i) % (i % 5u == 0 ? 400u : 9u) == 0) ps_plast_pre(both[k], t + (i & 3u), i);
                if (rwd) ps_plast_add_reward(both[k], rwd);
                ps_plast_step(both[k], pop[k], PS_Q16(0.09), t, t);
                fired += ps_pop_step(pop[k], t, post_one, both[k]);
            }
            for (unsigned q = 0; q < 3; q++) {
                uint16_t i = (uint16_t)(ps_hash3(21, t, q) % S), j = (uint16_t)(ps_hash3(22, t, q) % T);
                if (ps_hash3(23, t, q) % 7u == 0) { read++; differ += ps_plast_get(&now, i, j) != ps_plast_get(&lazy, i, j); }
            }
            if (t % 500u == 499u) {
                ps_plast_sync(&lazy);
                differ += memcmp(now.g, lazy.g, (size_t)S * T * sizeof *now.g) != 0;
            }
        }
        ps_plast_sync(&lazy);
        CHECK_EQ(differ, 0); CHECK(read > 1000); CHECK(fired > 400); CHECK(rewards > 130);
        CHECK(memcmp(now.g, lazy.g, (size_t)S * T * sizeof *now.g) == 0);
        /* the eligibilities too: what each is worth is the same (one may have been forgotten a little sooner than the other) */
        unsigned moved = 0, waiting = 0;
        for (uint32_t s2 = 0; s2 < now.nsyn; s2++) {
            if (now.g[s2] == PS_PLAST_ABSENT) continue;
            moved += now.g[s2] != (uint16_t)(ps_hash3(5, s2, variant) % 20000u + 4000u);
            waiting += now.e[s2] != 0;
            if (now.e[s2] != lazy.e[s2] || (now.e[s2] && now.te[s2] != lazy.te[s2])) differ++;
        }
        CHECK_EQ(differ, 0); CHECK(moved > 300); CHECK(waiting > 100);
    }
    {   /* rewiring, one column at the step that comes to it: the weak taken away, then new ones made, from an
         * active source only with PS_REWIRE_ACTIVE; and the start, per_target for every target */
        enum { S = 8, T = 3 };
        static ps_pop_t tp; static uint32_t tmem[PS_POP_BYTES(T, SLOTS) / 4];
        static ps_plast_t rw; static uint32_t rmem[PS_PLAST_WORDS(S, T, SLOTS, true)];
        for (int active = 0; active < 2; active++) {
            CHECK(ps_pop_init(&tp, 2, T, &LIF, SLOTS, tmem, sizeof tmem));
            CHECK(ps_plast_init(&rw, S, T, SLOTS, true, rmem, sizeof rmem));
            rw.flags = PS_PLAST_REWIRE; rw.a_plus = 100; rw.a_minus = 100; rw.d_plus = rw.d_minus = 60000; rw.until = PS_PLAST_NEVER;
            rw.rw_k = 3; rw.rw_every = 4; rw.rw_prune = 1000; rw.rw_start = 5000; rw.rw_seed = 77;
            rw.rw_choose = active ? PS_REWIRE_ACTIVE : PS_REWIRE_ANY;
            ps_plast_prepare(&rw);
            for (uint32_t s2 = 0; s2 < rw.nsyn; s2++) rw.g[s2] = 20000;
            ps_plast_rewire_init(&rw);
            for (unsigned j = 0; j < T; j++) {                         /* per_target each, the smallest hashes */
                unsigned have = 0;
                for (unsigned i = 0; i < S; i++) {
                    const int there = rw.g[i * T + j] != PS_PLAST_ABSENT;
                    unsigned below = 0;                                 /* sources with a smaller hash (or equal, lower) */
                    for (unsigned i2 = 0; i2 < S; i2++) {
                        const uint32_t h = ps_hash3(77, i, j), h2 = ps_hash3(77, i2, j);
                        below += h2 < h || (h2 == h && i2 < i);
                    }
                    CHECK_EQ(there, below < 3u);
                    have += there;
                }
                CHECK_EQ(have, 3);
            }
            /* column 1: one synapse made weak, and only source 6 lately active */
            unsigned weak = S;
            for (unsigned i = 0; i < S && weak == S; i++) if (rw.g[i * T + 1] != PS_PLAST_ABSENT) weak = i;
            rw.g[weak * T + 1] = 500;
            memset(rw.x, 0, S * sizeof *rw.x);
            const unsigned lively = rw.g[6 * T + 1] == PS_PLAST_ABSENT && weak != 6 ? 6u : 7u;
            rw.x[lively] = PS_PLAST_ONE;
            if (rw.g[lively * T + 1] != PS_PLAST_ABSENT) rw.x[lively] = 0;   /* (then no source is active and absent) */
            uint16_t before[S * T];
            memcpy(before, rw.g, sizeof before);
            ps_plast_step(&rw, &tp, PS_Q16(0.5), 5, 5);                      /* 5 % 4 == 1: column 1 */
            unsigned changed_elsewhere = 0, have = 0;
            for (unsigned i = 0; i < S; i++)
                for (unsigned j = 0; j < T; j++) {
                    if (j != 1) { changed_elsewhere += rw.g[i * T + j] != before[i * T + j]; continue; }
                    have += rw.g[i * T + j] != PS_PLAST_ABSENT;
                }
            CHECK_EQ(changed_elsewhere, 0);
            CHECK_EQ(rw.g[weak * T + 1], PS_PLAST_ABSENT);                   /* the weak one taken away */
            CHECK_EQ(rw.rw_gone, 1);
            if (active) {                                                    /* refilled from the active source alone */
                CHECK_EQ(have, rw.x[lively] ? 3u : 2u);
                if (rw.x[lively]) CHECK_EQ(rw.g[lively * T + 1], 5000);
            } else {
                CHECK_EQ(have, 3);                                           /* refilled from any absent source */
            }
            CHECK_EQ(rw.rw_made, have - 2u);
        }
    }
    /* ---- rewiring's store (docs/20): the same weights, the same eligibilities and the same counts as the dense
     * store, step by step: with and without a reward, "random" and "active", hard and soft, nearest and all,
     * per_target from 1 to every source; and with a reward a long silence, past the 16-bit step of an eligibility
     * (65536 steps), before a reward comes, so that one not forgotten in time would move a weight ---- */
    for (unsigned variant = 0; variant < 24; variant++) {
        enum { SM = 70, TM = 37 };
        const uint16_t S = (variant & 1u) ? SM : 9, T = (variant & 2u) ? TM : 5;
        const bool reward = (variant & 4u) != 0, active = (variant & 8u) != 0;
        const uint16_t K = (uint16_t)(variant >= 16u ? S : 1u + ps_hash3(3, variant, 0) % (variant & 1u ? 12u : S));
        static ps_pop_t pa, pb; static uint32_t ma[PS_POP_BYTES(TM, SLOTS) / 4], mb[PS_POP_BYTES(TM, SLOTS) / 4];
        static ps_plast_t dense, store;
        static uint32_t dm[PS_PLAST_WORDS_R(SM, TM, SLOTS, true, true)];
        static uint32_t hot[PS_PLAST_HOT_WORDS(SM, TM, SLOTS) + (TM + 1) / 2 + SM * ((TM + 31) / 32)], syn[2 * TM * SM];
        CHECK(ps_pop_init(&pa, 1, T, &LIF, SLOTS, ma, sizeof ma)); CHECK(ps_pop_init(&pb, 1, T, &LIF, SLOTS, mb, sizeof mb));
        CHECK((reward ? ps_plast_init_reward : ps_plast_init)(&dense, S, T, SLOTS, true, dm, sizeof dm));
        const uint32_t hw = 4u * ps_plast_rw_hot_words(S, T, SLOTS), sw = 4u * ps_plast_rw_syn_words(T, ps_plast_rw_cap(S, K), reward);
        CHECK(!ps_plast_init_rewire(&store, S, T, SLOTS, reward, K, hot, hw - 4u, syn, sw));     /* too little room: refused */
        CHECK(!ps_plast_init_rewire(&store, S, T, SLOTS, reward, K, hot, hw, syn, sw - 4u));
        CHECK(ps_plast_init_rewire(&store, S, T, SLOTS, reward, K, hot, hw, syn, sw));
        CHECK(store.rs_cap && !dense.rs_cap && store.nsyn == dense.nsyn);
        ps_plast_t *both[2] = { &dense, &store }; ps_pop_t *pop[2] = { &pa, &pb };
        for (int k = 0; k < 2; k++) {
            ps_plast_t *pl = both[k];
            pl->flags = (uint8_t)(PS_PLAST_REWIRE | (reward ? PS_PLAST_REWARD : 0u) | (variant & 16u ? PS_PLAST_SOFT : 0u) |
                                  (variant % 3u == 1u ? PS_PLAST_ALL : 0u));
            pl->a_plus = 900; pl->a_minus = 1000; pl->d_plus = D20; pl->d_minus = 61000; pl->d_e = reward ? 65200 : 0;
            pl->rw_k = K; pl->rw_every = (uint16_t)(T + variant % 5u); pl->rw_prune = 9000; pl->rw_start = 12000;
            pl->rw_choose = active ? PS_REWIRE_ACTIVE : PS_REWIRE_ANY; pl->rw_seed = ps_hash32(variant + 1000u);
            ps_plast_prepare(pl);
            ps_plast_rewire_init(pl);
        }
        for (uint32_t s2 = 0; s2 < dense.nsyn; s2++)                      /* the same starting weights, by each synapse's place */
            if (dense.g[s2] != PS_PLAST_ABSENT) dense.g[s2] = (uint16_t)(ps_hash3(5, s2, variant) % 20000u + 4000u);
        for (uint16_t j = 0; j < T; j++)
            for (uint16_t i = 0; i < S; i++)
                if (ps_plast_get(&store, i, j) != PS_PLAST_ABSENT) ps_plast_set(&store, i, j, (uint16_t)(ps_hash3(5, (uint32_t)i * T + j, variant) % 20000u + 4000u));
        static uint16_t ra[SM * TM], rb[SM * TM];
        unsigned differ = 0, fired = 0, checks = 0;
        const uint32_t steps = reward ? 76000u : 6000u, quiet0 = 3000u, quiet1 = reward ? 72000u : 3000u;
        for (uint32_t t = 0; t < steps; t++) {
            const bool quiet = t >= quiet0 && t < quiet1;               /* nothing at all: the eligibilities only grow old */
            const bool rew = reward && (t % 211u == 0u || t == quiet1 + 5u);
            for (int k = 0; k < 2; k++) {
                if (!quiet)
                    for (uint16_t i = 0; i < S; i++)
                        if (ps_hash3(11 + variant, t, i) % (i % 4u == 0 ? 60u : 7u) == 0) ps_plast_pre(both[k], t + 1u + (i & 3u), i);
                if (rew) ps_plast_add_reward(both[k], (t / 211u) & 1u ? PS_Q16(0.8) : -PS_Q16(0.5));
                ps_plast_step(both[k], pop[k], PS_Q16(1.2), t, t);
                fired += ps_pop_step(pop[k], t, post_one, both[k]);
            }
            differ += dense.rw_made != store.rw_made || dense.rw_gone != store.rw_gone;
            differ += memcmp(dense.x, store.x, S * sizeof *dense.x) != 0 || memcmp(dense.y, store.y, T * sizeof *dense.y) != 0;
            if (t % 97u == 0u || t + 1u == steps || (t >= quiet1 && t < quiet1 + 20u)) {
                checks++;
                CHECK_EQ(ps_plast_read(&dense, 0, ra, SM * TM), (size_t)S * T);
                CHECK_EQ(ps_plast_read(&store, 0, rb, SM * TM), (size_t)S * T);
                differ += memcmp(ra, rb, (size_t)S * T * sizeof *ra) != 0;
                for (uint16_t j = 0; j < T; j++) {                      /* held: at most per_target, the store's count right */
                    unsigned have = 0;
                    for (uint16_t i = 0; i < S; i++) have += rb[(uint32_t)i * T + j] != PS_PLAST_ABSENT;
                    differ += have > K || have != ps_plast_rw_n(&store)[j];
                }
                if (reward)                                             /* the eligibilities: the same worth (one forgotten already
                                                                         * is worth nothing: they are forgotten at other moments) */
                    for (uint16_t i = 0; i < S; i++)
                        for (uint16_t j = 0; j < T; j++) {
                            const uint32_t sd = (uint32_t)i * T + j;
                            if (ra[sd] == PS_PLAST_ABSENT) continue;
                            const uint32_t q = (uint32_t)j * store.rs_cap;
                            uint32_t p = 0;
                            while (p < ps_plast_rw_n(&store)[j] && ps_plast_rw_src(&store)[q + p] != i) p++;
                            if (p == ps_plast_rw_n(&store)[j]) { differ++; continue; }   /* (not held there: the weights differ) */
                            const int32_t ed = (uint16_t)(dense.k - dense.te[sd]) < PS_PLAST_E_GONE ? dense.e[sd] : 0;
                            const int32_t es = (uint16_t)(store.k - store.te[q + p]) < PS_PLAST_E_GONE ? store.e[q + p] : 0;
                            differ += ed != es || (ed && dense.te[sd] != store.te[q + p]);
                        }
            }
            /* a part of the array from anywhere: the same as the whole */
            if (t % 499u == 0u) {
                const uint32_t first = ps_hash3(31, t, variant) % ((uint32_t)S * T), n = 1u + ps_hash3(32, t, variant) % 300u;
                uint16_t part[300];
                const size_t got = ps_plast_read(&store, first, part, n);
                CHECK_EQ(got, (size_t)(n < (uint32_t)S * T - first ? n : (uint32_t)S * T - first));
                (void)ps_plast_read(&store, 0, rb, SM * TM);
                differ += memcmp(part, rb + first, got * sizeof *part) != 0;
            }
        }
        CHECK_EQ(differ, 0); CHECK(fired > 200); CHECK(checks > 60);
        CHECK(K == S || dense.rw_made > 0);                             /* (it rewired: something was taken away and made) */
        /* ps_plast_rw_put, as a blob's starting weights use it: both stores refuse the same (a target holding
         * min(K, S) already takes no more), take away the same, and end the same */
        unsigned refused = 0;
        for (uint32_t q = 0; q < 400u; q++) {
            const uint16_t i = (uint16_t)(ps_hash3(41, q, variant) % S), j = (uint16_t)(ps_hash3(42, q, variant) % T);
            const uint16_t g = ps_hash3(43, q, variant) % 3u == 0u ? (uint16_t)PS_PLAST_ABSENT : (uint16_t)(1000u + q);
            const bool a = ps_plast_rw_put(&dense, i, j, g), b = ps_plast_rw_put(&store, i, j, g);
            CHECK_EQ(a, b);
            refused += !a;
        }
        CHECK(!ps_plast_rw_put(&dense, S, 0, 100) && !ps_plast_rw_put(&store, 0, T, 100));   /* (out of range) */
        CHECK_EQ(ps_plast_read(&dense, 0, ra, SM * TM), (size_t)S * T);
        CHECK_EQ(ps_plast_read(&store, 0, rb, SM * TM), (size_t)S * T);
        CHECK_EQ(memcmp(ra, rb, (size_t)S * T * sizeof *ra), 0);
        CHECK(K >= S || refused > 0);                                  /* (some were refused, where some can be) */
    }
    /* ---- a spike strengthens the projections that learn into its own population, each once: found from what
     * ps_net_compile noted (net.post), as from a walk of every projection. (Not the order they are told in: each
     * has its own state, so no order shows.) ---- */
    {
        enum { PN = 3, JN = 6 };
        typedef struct { ps_net_t net; ps_pop_t pop[PN]; uint32_t mem[PN][PS_POP_BYTES(NT, SLOTS) / 4];
                         ps_plast_t pl[JN]; uint32_t plmem[JN][PS_PLAST_WORDS(NS, NT, SLOTS, true)]; unsigned out; } nets_t;
        static nets_t X, Y;                                         /* X: by the note; Y: by the walk (not compiled) */
        /* projection j's target, and whether it learns: two into population 0 with one that does not between
         * them, one into population 1, none into population 2 but one that does not learn */
        static const uint8_t target[JN] = { 0, 1, 0, 0, 2, 1 };
        static const bool learns[JN] = { true, true, false, true, false, false };
        nets_t *both[2] = { &X, &Y };
        for (int q = 0; q < 2; q++) {
            nets_t *s = both[q];
            memset(s, 0, sizeof *s);
            ps_net_init(&s->net, (ps_coord_t){ 0, 0 }, 0, 0);
            for (unsigned k = 0; k < PN; k++) {
                CHECK(ps_pop_init(&s->pop[k], (uint8_t)(k + 2u), NT, &LIF, SLOTS, s->mem[k], sizeof s->mem[k]));
                CHECK_EQ(ps_net_add_pop(&s->net, &s->pop[k]), (int)k);
            }
            for (unsigned j = 0; j < JN; j++) {
                ps_proj_t pr = { .key = ps_mc_key(1, 0, 0, (uint8_t)(1u + j % 2u), 0), .mask = PS_MC_POP_KEYMASK, .target = target[j],
                                 .conn = PS_CONN_ALL_TO_ALL, .weight = PS_Q16(0.3), .delay = (uint16_t)(j % 3u), .src_n = NS };
                if (learns[j]) {
                    ps_plast_t *pl = &s->pl[j];
                    CHECK(ps_plast_init(pl, NS, NT, SLOTS, true, s->plmem[j], sizeof s->plmem[j]));
                    pl->a_plus = 2000; pl->a_minus = 2400; pl->d_plus = D20; pl->d_minus = 60000; ps_plast_fill(pl, (uint16_t)(9000u + 3000u * j));
                    pr.plast = pl;
                }
                CHECK(ps_net_add_proj(&s->net, &pr));
            }
            ps_net_compile(&s->net);
        }
        CHECK_EQ(X.net.post[0], PS_PROJMASK_BIT(0) | PS_PROJMASK_BIT(3));
        CHECK_EQ(X.net.post[1], PS_PROJMASK_BIT(1));
        CHECK_EQ(X.net.post[2], 0);
        Y.net.compiled = false;                                     /* the walk; its spikes are matched without the index too */
        unsigned differ = 0, spikes = 0;
        for (uint32_t t = 1; t < 4000; t++) {
            for (int q = 0; q < 2; q++)
                for (uint16_t i = 0; i < NS; i++)
                    for (uint8_t pop = 1; pop <= 2; pop++)
                        if (ps_hash3(900u + pop, t, i) % 6u == 0) ps_net_on_spike(&both[q]->net, ps_mc_key(1, 0, 0, pop, i), t);
            const unsigned sx = ps_net_step(&X.net, t), sy = ps_net_step(&Y.net, t);
            spikes += sx; differ += sx != sy;
            for (unsigned k = 0; k < PN; k++) differ += memcmp(X.pop[k].v, Y.pop[k].v, NT * sizeof *X.pop[k].v) != 0;
        }
        CHECK_EQ(differ, 0); CHECK(spikes > 500);
        unsigned moved = 0;
        for (unsigned j = 0; j < JN; j++) {
            if (!learns[j]) continue;
            CHECK_EQ(memcmp(X.pl[j].g, Y.pl[j].g, (size_t)NS * NT * sizeof *X.pl[j].g), 0);
            CHECK_EQ(memcmp(X.pl[j].y, Y.pl[j].y, NT * sizeof *X.pl[j].y), 0);
            for (uint32_t s2 = 0; s2 < (uint32_t)NS * NT; s2++) moved += X.pl[j].g[s2] != (uint16_t)(9000u + 3000u * j);
        }
        CHECK(moved > 100);                                         /* (they did learn) */
    }
    return CHECK_DONE();
}
