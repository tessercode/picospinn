/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The chat's language model on the controller: a small transformer encoder that reads a request as the
 * lexer's words and placeholders (chat_lex) and answers with a class (a tool, "none", or TOOL@V) and, for
 * each placeholder, the argument it fills. chat_from_tags turns that answer into a call, which the chat
 * checks and confirms exactly as it does the phrase matcher's.
 *
 * The model is a file made by tools/chat/model/export.py, read in place: on the controller from
 * memory-mapped flash, on the host from memory. Matrices are int8 with one float scale per row; the
 * arithmetic between them is float (the RP2350's M33 has a single-precision FPU). Nothing is allocated:
 * the caller gives a workspace.
 *
 * Portable C: the host builds it into chat_eval (--model) to check it answers exactly as the trained
 * model does (tools/chat/model/compare_engine.py).
 */
#ifndef PICOSPINN_CTRL_CHAT_MODEL_H
#define PICOSPINN_CTRL_CHAT_MODEL_H
#include <stddef.h>
#include <stdint.h>
#include "chat.h"

#define CM_MAGIC    0x4D435350u          /* "PSCM" */
#define CM_VERSION  1u
#ifndef CM_MAXT
#define CM_MAXT     CHAT_LEX_MAX         /* tokens per request (the workspace grows with it) */
#endif
#define CM_MAXD     128u
#define CM_MAXFF    256u
#define CM_MAXHEADS 8u
#define CM_MAXCLASS 64u
#define CM_NTAGS    4u
#define CM_TRI      12u                  /* character trigrams per word */

/* the file's header and tensor directory (export.py packs the same, little-endian, naturally aligned) */
typedef struct {
    uint32_t magic;
    uint16_t version, hdrsize;
    uint32_t registry_hash;
    uint16_t d;
    uint8_t layers, heads;
    uint16_t ff, maxlen, nwords, ntri, nclasses;
    uint8_t ntags, pad;
    float t_change, danger_alone;        /* the gate it was tuned with */
    uint32_t dir_off, ntensors, vocab_off, classes_off, total, crc;
} cm_header_t;
typedef struct { uint16_t kind, pad; uint32_t rows, cols, data, scale; } cm_tensor_t;   /* kind 1: int8 matrix, 0: float vector */

typedef struct {
    const uint8_t *blob;
    cm_header_t h;
    const uint32_t *woff;                /* each word's offset, by id */
    const uint16_t *sorted;              /* ids, sorted by word */
    uint32_t class_off[CM_MAXCLASS];
    uint32_t maxt;                       /* tokens read per request: CM_MAXT unless set lower (to match a smaller build) */
    bool int8;                           /* integer matrix products: each token's input quantised to int8 (one scale per
                                          * token), int32 sums (SMLAD on the controller). Otherwise float. */
} chat_model_t;

typedef enum {
    CM_OK = 0, CM_ERR_SHORT, CM_ERR_MAGIC, CM_ERR_VERSION, CM_ERR_CRC, CM_ERR_REGISTRY, CM_ERR_SHAPE, CM_ERR_TOOLS,
} cm_err_t;
const char *chat_model_err_str(cm_err_t e);

/* Check the file (size, magic, version, CRC, shape) and that it was trained for this registry. */
cm_err_t chat_model_open(chat_model_t *m, const void *blob, size_t len, uint32_t registry_hash);

/* What the model needs while it runs. Each weight row is read once per request and applied to every token
 * (on the controller the weights stream from flash), so every stage keeps all tokens. Keys and values are
 * needed only during attention and the feed-forward layer's hidden values only after it, so they share memory:
 * about CM_MAXT * 5 d floats, 120 KiB at 48 tokens, 41 KiB at 16. */
_Static_assert(CM_MAXFF <= 2 * CM_MAXD, "the feed-forward layer's values fit where keys and values were");
typedef struct {
    float x[CM_MAXT][CM_MAXD];           /* the residual stream */
    float h[CM_MAXT][CM_MAXD];           /* normed x, then the heads' outputs */
    float q[CM_MAXT][CM_MAXD];           /* queries, then each sublayer's output */
    union {
        struct { float k[CM_MAXT][CM_MAXD], v[CM_MAXT][CM_MAXD]; } kv;   /* attention */
        float ff[CM_MAXT][2 * CM_MAXD];                                   /* then the feed-forward layer */
    } u;
    float att[CM_MAXT], pooled[CM_MAXD], logits[CM_MAXCLASS], tl[CM_NTAGS];
    int8_t row[CM_MAXFF] __attribute__((aligned(4)));   /* one weight row, copied out of flash */
    union {
        float rowf[CM_MAXFF];            /* the same, as floats */
        uint32_t wp[CM_MAXFF / 2];       /* or as int16 pairs: bytes 0,2 then 1,3 of each word (int8) */
    } r;
    float xs[CM_MAXT];                   /* int8: each token's input scale (the int8 values go where the floats were) */
} chat_model_ws_t;

typedef struct chat_model_out {
    int top_tool[3];                     /* the tools of the three likeliest classes (-1 for "none") */
    int cls;                             /* the class (index into the model's classes) */
    int tool;                            /* its tool in chat_tools, or -1 for "none" */
    int bval;                            /* TOOL@V: V; otherwise -1 */
    float p;                             /* its probability */
    int top[3];                          /* the three likeliest classes */
    uint8_t tags[CHAT_LIT_MAX];          /* per placeholder: 0 none, k the tool's argument k */
    int ntags;
} chat_model_out_t;

/* Run the model on a lexed request. */
void chat_model_run(const chat_model_t *m, const chat_lex_t *lx, chat_model_ws_t *ws, chat_model_out_t *out);
/* A class's name ("none", "power.cycle", "sa.auto@1") */
void chat_model_class(const chat_model_t *m, int cls, char *out, size_t cap);
#endif
