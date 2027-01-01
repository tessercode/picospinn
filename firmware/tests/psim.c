/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * psim: run an experiment blob on the host, exactly as the torus runs it.
 *
 *   psim BLOB STEPS [CSV] [--inject FILE] [--traj FILE] [--traj-raw FILE] [--ctrl-env] [--vcsv FILE]
 *        [--wcsv FILE] [--weights FILE] [--grow STEP:BLOB ...] [--shrink STEP:BLOB ...] [--dt-ms DT]
 * --dt-ms gives the model time of a step in ms (the experiment's "dt_ms", for the large host's finer steps: 0.5, 0.2),
 * which the blob does not carry: the report's seconds, Hz and rates a second are of model time ("(0.600 s at 5 kHz)"; the tile link hint is left out).
 * It changes nothing else (a step is a step); without it, 1 ms, the report is as it always was. A blob with the
 * cart-pole (its ENV record, or a world of kind cartpole, with or without --ctrl-env) refuses it: the plant's
 * physics steps 1 ms a step (firmware DT). Other environments and worlds take it, as psload has them. (psim cannot
 * tell the dt a blob was encoded for: psload refuses what else cannot run at another, Izhikevich neurons among it.)
 * --grow loads a larger blob into the running simulation before step STEP (psim_extend: it may add
 * populations, and what reaches them, on nodes the running one leaves empty, and projections, with
 * their learning and weight probes, into populations running already). --shrink loads a smaller one
 * (psim_shrink: whole nodes, and projections into running populations, taken away). Up to 8 of the
 * two together, in order of step; at one step, in the order given.
 * --wcsv writes the weight probes' samples (rows step,x,y,pop,proj,pre,post,g; g 0..32768 is the
 * fraction of the projection's weight); --weights writes every learning synapse's weight at the end.
 *
 * --vcsv writes the membrane voltage of every probed neuron (PROBE records) after every step:
 * rows step,x,y,pop,neuron,v_q16 (v_q16 the Q16.16 value as an integer; psload record --vcsv
 * writes the same from the hardware).
 *
 * --syn-pool keeps every node's learning weights out of its neuron memory, as a node with PSRAM does (a first place
 * of a tile node's size, then a pool for what does not fit). The
 * output must be the same; psim_golden.py checks that for every experiment that learns.
 *
 * --ctrl-env runs the environment with the tile controller's own code (src/controller/env.c)
 * and its frame schedule (SPK_IN2 sent at the controller's SYNC edge for the next step, SPK_OUT2
 * counted after each node's step) instead of psim's built-in loop. Both must give the same
 * trajectory; tests/CMakeLists.txt checks that they do.
 *
 * --nib-events FILE (with --ctrl-env and a live world, docs/24) stands in for the NIB:
 * rows step,channel,neuron, each an event that arrives at the controller during that step (so
 * it goes in two steps later). --ctrl-log FILE writes every line the controller's code prints,
 * among them the live world's `@ev` and `@out` lines; tools/nib/livelog.py turns `@ev` into an
 * --inject file that replays the run without the NIB.
 *
 * External populations (EXTPOP records) are driven either by an environment
 * (an ENV record: cart-pole, with its encoders, decoder and fixed loop
 * latencies, the same code the tile controller runs) or by --inject FILE
 * (rows step,x,y,pop,neuron with pop | 128 for an external population). Their
 * spikes are emitted at the attach node at the stated step, exactly as the
 * node injects them. --traj writes the cart-pole state every step.
 *
 * This file is only the command line: arguments, files and the report. The simulation is
 * the library in src/sim/psim_lib.c (picospinn/psim.h), which other programs use too.
 *
 * Every node is simulated with the same portable code the firmware runs:
 * ps_exp_build_net / ps_exp_build_routes / ps_exp_apply_stim, the LIF kernel,
 * and the M7 take-in rule (a spike sent at step s lands at s + 1 + delay). Spikes
 * are routed through each node's own multicast table. Because the nodes are
 * deterministic (integer arithmetic, hashed randomness, exact spike timing), a
 * recording from the hardware (psload.py record/run) should match this output
 * spike for spike over the same steps.
 *
 * CSV rows: step,x,y,pop,neuron with step counted from the experiment's start,
 * the same as psload's recordings. Statistics go to stdout.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "picospinn/experiment.h"
#include "picospinn/psim.h"
#include "picospinn/world.h"

#define CHUNK 64u               /* steps between writes to the files */
#define NBUF 4096u

static FILE *csv, *vcsv, *traj, *raw, *wcsv, *trials, *world, *clog;
static void log_line(const char *line, void *ctx) {
    (void)ctx;
    size_t n = strlen(line);
    while (n && (line[n - 1] == '\n' || line[n - 1] == '\r')) n--;
    fprintf(clog, "%.*s\n", (int)n, line);
}
typedef struct { uint32_t step; uint8_t ch; uint16_t neuron; } nib_row_t;

/* A blob file into buf (PS_EXP_MAX_WORDS words). Returns its words, or 0 (said on stderr). */
static uint32_t read_blob(const char *path, uint32_t *buf) {
    static uint8_t bytes[4 * PS_EXP_MAX_WORDS];
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return 0; }
    size_t nb = fread(bytes, 1, sizeof bytes, f); fclose(f);
    uint32_t nw = (uint32_t)(nb / 4);
    for (uint32_t i = 0; i < nw; i++)
        buf[i] = (uint32_t)bytes[4 * i] | (uint32_t)bytes[4 * i + 1] << 8 | (uint32_t)bytes[4 * i + 2] << 16 | (uint32_t)bytes[4 * i + 3] << 24;
    ps_exp_status_t st = ps_exp_check(buf, nw);
    if (st != PS_EXP_OK) { fprintf(stderr, "%s: %s\n", path, ps_exp_status_str(st)); return 0; }
    return nw;
}

static void write_out(psim_t *s) {
    static psim_spike_t sp[NBUF]; static psim_volt_t vo[NBUF]; static psim_cp_row_t cp[NBUF];
    size_t n;
    while ((n = psim_drain_spikes(s, sp, NBUF)) > 0)
        for (size_t i = 0; csv && i < n; i++)
            fprintf(csv, "%u,%u,%u,%u,%u\n", sp[i].step, sp[i].x, sp[i].y, sp[i].pop, sp[i].neuron);
    while ((n = psim_drain_volts(s, vo, NBUF)) > 0)
        for (size_t i = 0; vcsv && i < n; i++)
            fprintf(vcsv, "%u,%u,%u,%u,%u,%ld\n", vo[i].step, vo[i].x, vo[i].y, vo[i].pop, vo[i].neuron, (long)vo[i].v);
    static psim_weight_t we[NBUF];
    while ((n = psim_drain_weights(s, we, NBUF)) > 0)
        for (size_t i = 0; wcsv && i < n; i++)
            fprintf(wcsv, "%u,%u,%u,%u,%u,%u,%u,%u\n", we[i].step, we[i].x, we[i].y, we[i].pop, we[i].proj, we[i].pre, we[i].post, we[i].g);
    static psim_trial_t tr[64];
    while ((n = psim_drain_trials(s, tr, 64)) > 0)
        for (size_t i = 0; trials && i < n; i++)
            fprintf(trials, "%u,%u,%s,%d,%u\n", tr[i].trial, tr[i].cue, tr[i].choice == 1 ? "A" : tr[i].choice == 2 ? "B" : "-", tr[i].value, tr[i].step);
    static psim_world_row_t wr[64];
    while ((n = psim_drain_world(s, wr, 64)) > 0)
        for (size_t i = 0; world && i < n; i++)
            fprintf(world, "%u,%u,%d,%d,%d,%d,%d,%d,%d\n", wr[i].type, wr[i].step, wr[i].v[0], wr[i].v[1], wr[i].v[2], wr[i].v[3], wr[i].v[4], wr[i].v[5], wr[i].v[6]);
    while ((n = psim_drain_traj(s, cp, NBUF)) > 0)
        for (size_t i = 0; i < n; i++) {
            if (traj) fprintf(traj, "%u,%.6f,%.6f,%.6f,%.6f,%.4f\n", cp[i].step, cp[i].x / 16777216.0, cp[i].x_dot / 16777216.0,
                              cp[i].theta / 16777216.0, cp[i].theta_dot / 16777216.0, cp[i].force / 16777216.0);
            /* the integer state, as the tile controller prints it (@cp lines): for exact comparison */
            if (raw) fprintf(raw, "%u,%d,%d,%d,%d,%d\n", cp[i].step, cp[i].x, cp[i].x_dot, cp[i].theta, cp[i].theta_dot, cp[i].force);
        }
}

int main(int argc, char **argv) {
    uint32_t grow_at[8]; const char *grow_path[8]; int grow_shrinks[8]; unsigned ngrow = 0;
    if (argc < 3) { fprintf(stderr, "usage: psim BLOB STEPS [CSV] [--inject FILE] [--traj FILE]\n"); return 2; }
    const char *vcsv_path = 0, *wcsv_path = 0, *weights_path = 0, *trials_path = 0, *world_path = 0;
    const char *csv_path = 0, *inject_path = 0, *traj_path = 0, *raw_path = 0, *nib_path = 0, *clog_path = 0;
    int ctrl_env = 0, syn_pool = 0;
    double dt_ms = 1.0;                                 /* the model time of a step (the experiment's "dt_ms", which
                                                           the blob does not carry): the report's seconds and Hz only */
    for (int a = 3; a < argc; a++) {
        if (!strcmp(argv[a], "--inject") && a + 1 < argc) inject_path = argv[++a];
        else if (!strcmp(argv[a], "--traj") && a + 1 < argc) traj_path = argv[++a];
        else if (!strcmp(argv[a], "--traj-raw") && a + 1 < argc) raw_path = argv[++a];
        else if (!strcmp(argv[a], "--ctrl-env")) ctrl_env = 1;
        else if (!strcmp(argv[a], "--nib-events") && a + 1 < argc) nib_path = argv[++a];
        else if (!strcmp(argv[a], "--ctrl-log") && a + 1 < argc) clog_path = argv[++a];
        else if (!strcmp(argv[a], "--syn-pool")) syn_pool = 1;
        else if (!strcmp(argv[a], "--dt-ms") && a + 1 == argc) { fprintf(stderr, "psim: --dt-ms needs a value (a step's model time in ms)\n"); return 2; }
        else if (!strcmp(argv[a], "--dt-ms") && a + 1 < argc) {
            char *end;
            dt_ms = strtod(argv[++a], &end);
            if (end == argv[a] || *end || !(dt_ms > 0.0) || dt_ms > 1000.0) { fprintf(stderr, "psim: --dt-ms is a step's model time in ms, over 0 and at most 1000 (as psload's dt_ms)\n"); return 2; }
        }
        else if (!strcmp(argv[a], "--vcsv") && a + 1 < argc) vcsv_path = argv[++a];
        else if (!strcmp(argv[a], "--wcsv") && a + 1 < argc) wcsv_path = argv[++a];
        else if (!strcmp(argv[a], "--weights") && a + 1 < argc) weights_path = argv[++a];
        else if (!strcmp(argv[a], "--trials") && a + 1 < argc) trials_path = argv[++a];
        else if (!strcmp(argv[a], "--world") && a + 1 < argc) world_path = argv[++a];
        else if ((!strcmp(argv[a], "--grow") || !strcmp(argv[a], "--shrink")) && a + 1 < argc) {
            const int shrinks = !strcmp(argv[a], "--shrink");
            char *colon = strchr(argv[++a], ':');
            if (!colon || ngrow == 8) { fprintf(stderr, "psim: --grow / --shrink STEP:BLOB (at most 8)\n"); return 2; }
            grow_shrinks[ngrow] = shrinks;
            char *end;
            grow_at[ngrow] = (uint32_t)strtoul(argv[a], &end, 10);
            if (end != colon || end == argv[a]) {
                fprintf(stderr, "psim: --%s STEP:BLOB, STEP a number of steps: %s\n", shrinks ? "shrink" : "grow", argv[a]);
                return 2;
            }
            grow_path[ngrow++] = colon + 1;
            if (ngrow > 1 && grow_at[ngrow - 1] < grow_at[ngrow - 2]) { fprintf(stderr, "psim: --grow and --shrink steps must be in order\n"); return 2; }
        }
        else if (!csv_path) csv_path = argv[a];
        else { fprintf(stderr, "psim: unexpected argument %s\n", argv[a]); return 2; }
    }
    static uint32_t blob[PS_EXP_MAX_WORDS];
    uint32_t nw = read_blob(argv[1], blob);
    if (!nw) return 1;
    uint32_t steps = (uint32_t)strtoul(argv[2], 0, 0);
    if (dt_ms != 1.0 && (ps_exp_env(blob) || ps_exp_world(blob, 0))) {     /* (before any file is opened: a refused
                                                                               run leaves an earlier run's as they were) */
        static ps_world_t w;
        if (ps_world_init(&w, blob) && w.type == PS_WORLD_CARTPOLE) {
            fprintf(stderr, "psim: --dt-ms %g: the cart-pole's physics steps 1 ms a step; it cannot run at another\n", dt_ms);
            return 2;
        }
    }
    /* (before any file is opened for writing: a refused run leaves an earlier run's as they were) */
    if ((nib_path || clog_path) && !ctrl_env) { fprintf(stderr, "psim: --nib-events and --ctrl-log need --ctrl-env\n"); return 2; }
    nib_row_t *nib = 0; size_t nip = 0, kip = 0;
    if (nib_path) {
        FILE *fi = fopen(nib_path, "r");
        if (!fi) { perror(nib_path); return 2; }
        char line[128]; size_t cap = 0;
        while (fgets(line, sizeof line, fi)) {
            unsigned stp, c, nr;
            if (sscanf(line, "%u,%u,%u", &stp, &c, &nr) != 3) continue;
            if (c > 255u || nr > 65535u) { fprintf(stderr, "%s: a channel is 0 to 255 and a neuron 0 to 65535 (%u,%u,%u)\n", nib_path, stp, c, nr); return 2; }
            if (nip == cap) { cap = cap ? cap * 2 : 1024; nib = realloc(nib, cap * sizeof *nib); if (!nib) { fprintf(stderr, "out of memory\n"); return 1; } }
            nib[nip++] = (nib_row_t){ stp, (uint8_t)c, (uint16_t)nr };
        }
        fclose(fi);
        for (size_t i = 1; i < nip; i++)
            if (nib[i].step < nib[i - 1].step) { fprintf(stderr, "%s: rows must be in step order\n", nib_path); return 2; }
    }

    csv = csv_path && strcmp(csv_path, "-") ? fopen(csv_path, "w") : 0;
    vcsv = vcsv_path ? fopen(vcsv_path, "w") : 0;
    if (vcsv) fprintf(vcsv, "step,x,y,pop,neuron,v_q16\n");
    wcsv = wcsv_path ? fopen(wcsv_path, "w") : 0;
    if (wcsv) fprintf(wcsv, "step,x,y,pop,proj,pre,post,g\n");
    trials = trials_path ? fopen(trials_path, "w") : 0;
    if (trials) fprintf(trials, "trial,cue,choice,reward_q16,step\n");      /* a trials environment: how each trial ended */
    /* a world's own rows, and a row of type 255 as each episode ends (picospinn/world.h) */
    world = world_path ? fopen(world_path, "w") : 0;
    if (world) fprintf(world, "type,step,v0,v1,v2,v3,v4,v5,v6\n");
    if (csv) fprintf(csv, "step,x,y,pop,neuron\n");

    uint32_t flags = (csv ? PSIM_REC_SPIKES : 0u) | (vcsv ? PSIM_REC_VOLTS : 0u) | (wcsv ? PSIM_REC_WEIGHTS : 0u) | (trials ? PSIM_REC_TRIALS : 0u) | (world ? PSIM_REC_WORLD : 0u)
                   | (traj_path || raw_path ? PSIM_REC_TRAJ : 0u) | (ctrl_env ? PSIM_CTRL_ENV : 0u) | (syn_pool ? PSIM_SYN_POOL : 0u);
    psim_error_t err;
    psim_t *s = psim_create(blob, nw, flags, steps, &err);
    if (!s) {
        int usage = err.status == PSIM_ERR_NO_ENV || err.status == PSIM_ERR_ENV_LOAD;
        fprintf(stderr, usage ? "psim: %s\n" : "%s\n", err.message);
        return usage ? 2 : 1;
    }
    psim_stats_t ss;
    psim_stats(s, &ss);
    if (ss.has_env || ss.ctrl_env) {
        /* with --ctrl-env only the integer state is written, as the controller prints it */
        if (traj_path) { traj = fopen(traj_path, "w"); if (traj) fprintf(traj, "step,x,x_dot,theta,theta_dot,force\n"); }
        if (raw_path) { raw = fopen(raw_path, "w"); if (raw) fprintf(raw, "step,x,x_dot,theta,theta_dot,force\n"); }
        if (ss.ctrl_env && traj) { fclose(traj); traj = 0; }
    }
    if (inject_path) {
        FILE *fi = fopen(inject_path, "r");
        if (!fi) { perror(inject_path); return 2; }
        char line[256]; size_t cap = 0, n = 0; psim_spike_t *rows = 0;
        while (fgets(line, sizeof line, fi)) {
            unsigned stp, x, y, pop, nr;
            if (sscanf(line, "%u,%u,%u,%u,%u", &stp, &x, &y, &pop, &nr) != 5) continue;
            if (x >= ss.w || y >= ss.h) continue;
            if (n == cap) { cap = cap ? cap * 2 : 1024; rows = realloc(rows, cap * sizeof *rows); if (!rows) { fprintf(stderr, "out of memory\n"); return 1; } }
            rows[n++] = (psim_spike_t){ stp, (uint8_t)x, (uint8_t)y, (uint8_t)pop, 0, (uint16_t)nr, 0 };
        }
        fclose(fi);
        if (psim_set_inject(s, rows, n) < 0) { fprintf(stderr, "out of memory\n"); return 1; }
        free(rows);
    }

    if (clog_path) {
        clog = fopen(clog_path, "w");
        if (!clog) { perror(clog_path); return 2; }
        psim_set_ctrl_log(s, log_line, 0);
    }
    /* With NIB events a step at a time: those that arrive during step T go in after it. */
    uint32_t chunk = nib ? 1u : CHUNK;
    unsigned grown = 0;
    for (uint32_t left = steps, T = 0; ; ) {
        while (grown < ngrow && grow_at[grown] == T) {      /* a larger blob, before step T */
            static uint32_t more[PS_EXP_MAX_WORDS];
            uint32_t nm = read_blob(grow_path[grown], more);
            if (!nm) return 1;
            if ((grow_shrinks[grown] ? psim_shrink : psim_extend)(s, more, nm, &err) < 0) {
                fprintf(stderr, "%s: %s\n", grow_path[grown], err.message);
                return 1;
            }
            grown++;
        }
        if (left == 0) break;
        uint32_t want = left < chunk ? left : chunk;
        if (grown < ngrow && grow_at[grown] - T < want) want = grow_at[grown] - T;
        uint32_t ran = psim_step(s, want);
        for (; ran && kip < nip && nib[kip].step <= T; kip++)   /* T: the step that just ran (one at a time here) */
            psim_nib_event(s, nib[kip].ch, nib[kip].neuron);
        write_out(s);
        left -= ran;
        T += ran;
        if (ran < want) break;                          /* the environment ended */
    }
    if (grown < ngrow) { fprintf(stderr, "psim: --grow at step %u: the run ended before it\n", grow_at[grown]); return 1; }
    free(nib);
    if (csv) fclose(csv);
    if (vcsv) fclose(vcsv);
    if (wcsv) fclose(wcsv);
    if (trials) fclose(trials);
    if (world) fclose(world);
    csv = vcsv = wcsv = trials = world = 0;
    if (weights_path) {                                 /* every weight as the run left it */
        FILE *fw = fopen(weights_path, "w");
        if (fw) {
            fprintf(fw, "proj,x,y,pop,pre,post,g\n");
            for (uint32_t k = 0; k < psim_plastic_count(s); k++) {
                psim_plastic_t pi;
                if (psim_plastic_info(s, k, &pi)) continue;
                uint16_t *g = malloc((pi.nsyn ? pi.nsyn : 1u) * sizeof *g);     /* every one (a rewiring projection: up to 262144) */
                if (!g) continue;
                size_t ng = psim_weights(s, k, g, pi.nsyn);
                for (size_t j = 0; j < ng; j++)
                    if (g[j] != 65535u)
                        fprintf(fw, "%u,%u,%u,%u,%u,%u,%u\n", k, pi.x, pi.y, pi.pop, (unsigned)(pi.dense ? j / pi.tgt_n : j),
                                (unsigned)(pi.dense ? j % pi.tgt_n : j), g[j]);
                free(g);
            }
            fclose(fw);
        }
    }
    int said = 0;
    if (psim_ctrl_message(s)[0]) { printf("controller: %s", psim_ctrl_message(s)); said = 1; }

    /* ---- report ---- */
    psim_stats(s, &ss);
    steps = ss.steps;
    double secs = steps * dt_ms / 1000.0;              /* model seconds (at 1 ms a step: steps / 1000, as ever) */
    if (dt_ms == 1.0) printf("experiment %u on %ux%u, %u steps (%.1f s at 1 kHz)\n", ss.exp_id, ss.w, ss.h, steps, secs);
    else printf("experiment %u on %ux%u, %u steps (%.3f s at %g kHz)\n", ss.exp_id, ss.w, ss.h, steps, secs, 1.0 / dt_ms);
    for (uint32_t k = 0; k < ss.pops; k++) {
        psim_pop_stats_t p;
        if (psim_pop_stats(s, k, &p) < 0) break;
        printf("  (%u,%u) pop %2u: %2u neurons  %8.2f Hz  CV %s",
               p.x, p.y, p.pop_id, p.n, p.spikes / (p.n * secs),
               p.cv_n ? "" : "  -");
        if (p.cv_n) printf("%.2f", p.cv);
        printf("  spikes %llu\n", (unsigned long long)p.spikes);
    }
    printf("  network: %llu spikes (%.0f /s), Fano factor of 5-step counts %.2f\n",
           (unsigned long long)ss.spikes, ss.spikes / secs, ss.fano);
    if (dt_ms == 1.0)
        printf("  busiest link: (%u,%u) %c, %.0f packets/s (1 Mbit/s carries ~21,000 spike packets/s)\n",
               ss.busiest_x, ss.busiest_y, "NSEW"[ss.busiest_port], ss.busiest_packets / secs);
    else                                                /* (the large host's: a tile's link capacity says nothing here) */
        printf("  busiest link: (%u,%u) %c, %.0f packets/s\n",
               ss.busiest_x, ss.busiest_y, "NSEW"[ss.busiest_port], ss.busiest_packets / secs);
    printf("  late %u unmatched %u\n", ss.late, ss.unmatched);
    psim_finish(s);                                     /* the controller's last plant steps */
    write_out(s);
    if (traj) fclose(traj);
    if (raw) fclose(raw);
    if (clog) { psim_set_ctrl_log(s, 0, 0); fclose(clog); clog = 0; }
    if (!said && psim_ctrl_message(s)[0]) printf("controller: %s", psim_ctrl_message(s));
    psim_stats(s, &ss);
    if (ss.ctrl_env && (ss.ctrl_rows || !strstr(psim_ctrl_message(s), "tr end"))) printf("cartpole (controller code): %u steps\n", ss.ctrl_rows);
    if (ss.has_env)
        printf("cartpole: %s after %u steps (%.3f s), x %.3f m, theta %.2f deg\n", ss.cp_failed ? "FAILED" : "balanced",
               ss.cp_steps, ss.cp_steps / 1000.0, ss.cp_x / 16777216.0, ss.cp_theta / 16777216.0 * 57.29578);
    psim_destroy(s);
    return 0;
}
