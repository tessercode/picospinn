/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Build profiles: the limits of a node, in one place.
 *
 * Default (the tile): every limit is the RP2350 node's, as the rest of this tree documents it.
 *
 * PS_PROFILE_LARGE=1: the superset build, for hosts with memory to spare (a large host, and psim
 * and PicoSpinn Studio when they serve it). Its limits are all at least the tile's, and none of
 * them changes what a neuron, synapse or router does: they only decide what an experiment may
 * ask for. An experiment that fits the tile gives the same spikes, step for step, under either
 * profile (studio/testdata/golden is checked both ways). Whether an experiment fits a particular
 * target is for the tools to say (psload / Studio "target").
 *
 * Any single limit can also be set on the compiler's command line; the headers only give
 * defaults (#ifndef).
 */
#ifndef PICOSPINN_PROFILE_H
#define PICOSPINN_PROFILE_H

#if defined(PS_PROFILE_LARGE) && PS_PROFILE_LARGE
/* lif.h: neurons in one population (the spike key's neuron field is 15 bits) */
#  ifndef PS_POP_MAX
#    define PS_POP_MAX 32768u
#  endif
/* net.h: a node's populations (the key's population field is 4 bits), projections in (the
 * candidate mask, ps_projmask_t, is 64 bits here: 2 KiB more a node than 32 (its proj[]), and each caller of
 * ps_net_on_spikes' scratch about 24 KiB more (size[] and pos[] are PS_NET_SCR_ROWS x PS_NET_MAX_PROJ), and no
 * slower), and the compiled synapse pool: 4 Mi synapses (16 MiB) and their
 * index, so that large fixed-probability projections are walked synapse by synapse instead of
 * hashing every target neuron for every spike (the same synapses either way) */
#  ifndef PS_NET_MAX_POPS
#    define PS_NET_MAX_POPS 16u
#  endif
#  ifndef PS_NET_MAX_PROJ
#    define PS_NET_MAX_PROJ 64u
#  endif
#  ifndef PS_NET_MAX_SYN
#    define PS_NET_MAX_SYN (1u << 22)
#  endif
#  ifndef PS_NET_MAX_SYNIDX
#    define PS_NET_MAX_SYNIDX (1u << 18)
#  endif
/* net.c: synapse lists grouped by delay and spikes taken in a batch at a time (ps_net_on_spikes) */
#  ifndef PS_NET_GROUPED
#    define PS_NET_GROUPED 1
#  endif
/* lif.h: a population's row for the step at hand may lie apart from its ring (ps_net_hold) */
#  ifndef PS_POP_ROW_APART
#    define PS_POP_ROW_APART 1
#  endif
/* net.c: prefetch a compiled projection's delay-ring targets this many synapses ahead, and
 * ps_net_prefetch (for a host stepping many nodes): memory, not results */
#  ifndef PS_NET_PREFETCH
#    define PS_NET_PREFETCH 8u
#  endif
/* experiment.h: the blob, a node's populations, neuron memory, stimuli and probes */
#  ifndef PS_EXP_MAX_WORDS
#    define PS_EXP_MAX_WORDS (1u << 20)        /* 4 MiB */
#  endif
#  ifndef PS_EXP_MAX_POPS_PER_NODE
#    define PS_EXP_MAX_POPS_PER_NODE 16u
#  endif
#  ifndef PS_EXP_NEURON_BYTES
#    define PS_EXP_NEURON_BYTES (32u << 20)    /* 32 MiB */
#  endif
#  ifndef PS_EXP_MAX_STIM
#    define PS_EXP_MAX_STIM 64u
#  endif
#  ifndef PS_EXP_MAX_PROBES
#    define PS_EXP_MAX_PROBES 64u
#  endif
/* plast.h, experiment.h: synapses that learn. One projection's sources and targets (784 -> 1600, a
 * Diehl & Cook layer, fits), its synapses (also with normalise, which walks one target's column a
 * step), and a node's (counting twice those that wait for a reward). Their state is carved from the
 * node's neuron memory (PS_EXP_NEURON_BYTES), so these only say what may be asked for. */
#  ifndef PS_PLAST_MAX_SRC
#    define PS_PLAST_MAX_SRC 4096u
#  endif
#  ifndef PS_PLAST_MAX_TGT
#    define PS_PLAST_MAX_TGT 4096u
#  endif
#  ifndef PS_PLAST_MAX_SYN
#    define PS_PLAST_MAX_SYN (1u << 22)
#  endif
#  ifndef PS_PLAST_EAGER_MAX_SYN
#    define PS_PLAST_EAGER_MAX_SYN (1u << 22)
#  endif
#  ifndef PS_EXP_MAX_PLAST_SYN
#    define PS_EXP_MAX_PLAST_SYN (1u << 23)
#  endif
/* mcast.h, psim_lib.c: nodes in the torus (the key's x and y are 6 bits each; a route's
 * destinations are a set of this many nodes), and the spikes one node may take in at one step */
#  ifndef PS_MAX_NODES
#    define PS_MAX_NODES 256u
#  endif
#  ifndef PS_SIM_MAXN
#    define PS_SIM_MAXN PS_MAX_NODES
#  endif
#  ifndef PS_SIM_MAXPEND
#    define PS_SIM_MAXPEND (1u << 20)
#  endif
#endif

/* Both profiles: a torus of at most this many nodes (the tile's tools stop at 64). */
#ifndef PS_MAX_NODES
#  define PS_MAX_NODES 64u
#endif

#endif
