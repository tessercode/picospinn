/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The chat's answers in plain words: what a read tool printed, said in a sentence or two ("All 16 mesh links
 * are up.", "Node power is on; (1,1) has not answered."). The raw lines stay available ('more').
 *
 * Portable C, no state: test_chat checks it against output recorded on the tile.
 */
#ifndef PICOSPINN_CTRL_CHAT_ANSWER_H
#define PICOSPINN_CTRL_CHAT_ANSWER_H
#include <stdbool.h>
#include <stddef.h>

/* Tool `tool` (an index into chat_tools) printed `text` (n bytes, lines ending in '\n'). For a node tool each
 * line starts with the node's index and '|' ("2|@links div 10 N UP ..."); `asked` and `answered` are masks of
 * the nodes it was sent to and those that replied. Writes the answer to out and returns true; returns false
 * (show the raw lines) for a tool with no summary, for output it does not recognise, and whenever any line is
 * an error: errors are always shown as they came. */
bool chat_answer(int tool, const char *text, size_t n, unsigned asked, unsigned answered, char *out, size_t cap);
#endif
