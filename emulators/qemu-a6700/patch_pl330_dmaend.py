#!/usr/bin/env python3
"""Opt-in PL330 DMAEND MFIFO flush for QEMU's pl330 model (E9441, idempotent).

ARM PrimeCell DMA-330 TRM, DMAEND: "After all DMA transfers are complete for the DMA channel
then the DMAC moves the channel to the Stopped state. It also flushes data from the MFIFO."
QEMU's pl330_dmaend instead stalls while the channel still owns MFIFO data, so a program
that loads more than it stores (an over-read tail burst) never ends and the watchdog raises
LOCKUP_ERR. The camera's dma330.ko builds such programs for the LDEC input (E9441: 4 loads
of 504 bytes, 4 stores of 384 bytes, then DMAEND).

This adds the device property "x-a6700-dmaend-flush" (default false). With it set, DMAEND
still waits for the channel's queued read and write instructions, then discards its leftover
MFIFO data and stops (TRM behaviour). With it clear the model is unchanged.

usage: patch_pl330_dmaend.py <qemu-source-root>
The patched file stays under QEMU's GPL-2.0-or-later; only this patch script is in the repository.
"""
import sys

MARK = "dmaend_flush"
EDITS = [
    (
        "    uint16_t data_buffer_dep;\n",
        "    uint16_t data_buffer_dep;\n"
        "    bool dmaend_flush;          /* E9441: DMAEND and a DMAMOV to DAR flush the channel's MFIFO data (TRM) */\n",
    ),
    (
        "        if (pl330_fifo_has_tag(&s->fifo, ch->tag) ||",
        "        if ((!s->dmaend_flush && pl330_fifo_has_tag(&s->fifo, ch->tag)) ||",
    ),
    (
        '    DEFINE_PROP_UINT16("data_buffer_dep", PL330State, data_buffer_dep, 256),\n',
        '    DEFINE_PROP_UINT16("data_buffer_dep", PL330State, data_buffer_dep, 256),\n'
        '    DEFINE_PROP_BOOL("x-a6700-dmaend-flush", PL330State, dmaend_flush, false),\n',
    ),
]


# Second step (E9442, own marker so already patched trees get it): QEMU's
# pl330_fifo_tagged_remove loops `for (n = 0; n < s->num; n++)` while it decrements s->num for
# every removed entry, so it inspects only part of the FIFO and leaves some of the channel's
# bytes behind (about half of a contiguous tagged run). Those stale bytes then sit at the
# MFIFO head, the write queue serves only the head tag, and every other channel's store
# stalls (E9442: the eMMC crypt-window program locks up after the LDEC job). With the
# opt-in flag set, DMAEND removes the channel's entries by the original count instead.
MARK2 = "a6700_pl330_fifo_drop_tag"
EDITS2 = [
    (
        "static int pl330_fifo_has_tag(PL330Fifo *s, uint8_t tag)\n",
        "/* E9442: remove every entry tagged TAG (bounded by the entry count at entry). */\n"
        "static void a6700_pl330_fifo_drop_tag(PL330Fifo *s, uint8_t tag)\n"
        "{\n"
        "    int i = s->head, t = s->head, n, cnt = s->num, kept = 0;\n"
        "\n"
        "    for (n = 0; n < cnt; n++) {\n"
        "        if (s->tag[i] != tag) {\n"
        "            s->buf[t] = s->buf[i];\n"
        "            s->tag[t] = s->tag[i];\n"
        "            t = pl330_fifo_inc(s, t);\n"
        "            kept++;\n"
        "        }\n"
        "        i = pl330_fifo_inc(s, i);\n"
        "    }\n"
        "    s->num = kept;\n"
        "}\n"
        "\n"
        "static int pl330_fifo_has_tag(PL330Fifo *s, uint8_t tag)\n",
    ),
    (
        "    trace_pl330_dmaend();\n"
        "    pl330_fifo_tagged_remove(&s->fifo, ch->tag);\n",
        "    trace_pl330_dmaend();\n"
        "    if (s->dmaend_flush) {\n"
        "        a6700_pl330_fifo_drop_tag(&s->fifo, ch->tag);\n"
        "    } else {\n"
        "        pl330_fifo_tagged_remove(&s->fifo, ch->tag);\n"
        "    }\n",
    ),
]


# Third step (own marker): a DMAMOV to DAR ends the channel's destination stream.  ARM DMA-330 programmer's
# text ("Updates that affect the destination address", repeated in AMD UG585) [W]: the DMAC halts the thread,
# completes the channel's outstanding reads and writes (as DMARMB + DMAWMB), discards the channel's residual
# MFIFO data, and resumes.  dma330.ko over-reads one 128-byte burst per copied item and relies on this: kept,
# the residue fills the 4096-byte MFIFO after 32 items and the channel locks up (W/lpcm.md Part 4).  The text
# names a changed destination byte lane as the trigger; the driver's items are contiguous, so applying it for
# every DAR move is an inference [I].  Behind the same flag; the CP's controller keeps it off.
MARK3 = "a6700 DMAMOV DAR"
EDITS3 = [
    (
        "    case 2:\n"
        "        ch->dst = im;\n"
        "        break;\n",
        "    case 2:\n"
        "        /* a6700 DMAMOV DAR (E9441 flag): complete the channel's reads and writes, then drop its MFIFO residue. */\n"
        "        if (ch->parent->dmaend_flush && !ch->is_manager) {\n"
        "            PL330State *s = ch->parent;\n"
        "\n"
        "            if (pl330_queue_find_insn(&s->read_queue, ch->tag, false) ||\n"
        "                pl330_queue_find_insn(&s->write_queue, ch->tag, false)) {\n"
        "                ch->state = pl330_chan_at_barrier;\n"
        "                ch->stall = 1;\n"
        "                return;\n"
        "            }\n"
        "            ch->state = pl330_chan_executing;\n"
        "            a6700_pl330_fifo_drop_tag(&s->fifo, ch->tag);\n"
        "        }\n"
        "        ch->dst = im;\n"
        "        break;\n",
    ),
]


def main():
    path = sys.argv[1] + "/hw/dma/pl330.c"
    with open(path, encoding="utf-8") as handle:
        text = handle.read()
    if MARK in text and MARK2 in text and MARK3 in text:
        print(path + " already patched (dmaend flush)")
        return
    edits = ([] if MARK in text else EDITS) + ([] if MARK2 in text else EDITS2) + ([] if MARK3 in text else EDITS3)
    for old, new in edits:
        if text.count(old) != 1:
            sys.exit("unexpected layout, not patched: " + old.strip())
        text = text.replace(old, new, 1)
    with open(path, "w", encoding="utf-8", newline="\n") as handle:
        handle.write(text)
    print(path + " patched (dmaend flush)")


if __name__ == "__main__":
    main()
