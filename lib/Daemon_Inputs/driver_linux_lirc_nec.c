#include <stdio.h>
#include <string.h>

#include <linux/lirc.h>

#include "driver_linux_lirc.h"

/*
 * NEC over MODE2. frame: 9ms + 4.5ms header, 32 bits (addr, ~addr, cmd,
 * ~cmd) LSB first, stop pulse, gap. repeat frame: 9ms + 2.25ms + pulse,
 * carries no data — "still holding the last code". a held button sends one
 * frame every ~108ms.
 *
 * all the information lives in the SPACE durations; the 560us pulses are
 * just separators. decoding from spaces alone costs nothing and tolerates
 * a receiver that reports skewed pulses.
 *
 * the frame is reported on its 32nd bit, not after the trailing gap: that
 * is the earliest moment the code is known, and the gap would add the
 * receiver's idle timeout to every key press.
 *
 * whether a repeat belongs to a press still going on is not decided here:
 * the tracker (driver_linux_lirc_track.c) owns every timing rule.
 */

/* in us. wide tolerance: a cheap receiver easily gets the length wrong */
#define NEC_HDR_PULSE_MIN   6300
#define NEC_HDR_PULSE_MAX  11700
#define NEC_HDR_SPACE_MIN   3500
#define NEC_HDR_SPACE_MAX   5500
#define NEC_RPT_SPACE_MIN   1800
#define NEC_RPT_SPACE_MAX   2800
#define NEC_BIT_PULSE_MAX   1200   /* 560 nominal; longer is not a bit */
#define NEC_BIT_SPACE_MIN    250
#define NEC_BIT_SPACE_MAX   2400
#define NEC_BIT_ONE_MIN     1120   /* halfway between 560 (0) and 1690 (1) */

enum { NEC_IDLE = 0, NEC_HDR_SPACE, NEC_BITS };

typedef struct {
    int      state;
    int      bit;
    uint32_t bits;
    uint32_t last;
    int      have_last;
} nec_state_t;

static nec_state_t g_nec[LIRC_MAX_INSTANCES];

static void nec_frame_reset(nec_state_t *st)
{
    st->state = NEC_IDLE;
    st->bit   = 0;
    st->bits  = 0;
}

/* the driver's reset is a new session: nothing from before may be repeated */
static void nec_reset(int port)
{
    if (port < 0 || port >= LIRC_MAX_INSTANCES) return;
    memset(&g_nec[port], 0, sizeof(g_nec[port]));
}

/*
 * same conversion as the kernel's ir_nec_bytes_to_scancode(), so a keymap
 * written against ir-keytable/scancode keeps working here.
 */
static uint32_t nec_scancode(uint32_t bits)
{
    uint8_t address     = (uint8_t)( bits        & 0xFF);
    uint8_t not_address = (uint8_t)((bits >>  8) & 0xFF);
    uint8_t command     = (uint8_t)((bits >> 16) & 0xFF);
    uint8_t not_command = (uint8_t)((bits >> 24) & 0xFF);

    if ((uint8_t)(command ^ not_command) != 0xFF)  /* NEC32 (Apple, TiVo...) */
        return (uint32_t)not_address << 24 | (uint32_t)address << 16 |
               (uint32_t)not_command <<  8 | (uint32_t)command;
    if ((uint8_t)(address ^ not_address) != 0xFF)  /* extended NEC */
        return (uint32_t)address << 16 | (uint32_t)not_address << 8 | command;
    return (uint32_t)address << 8 | command;       /* plain NEC */
}

static void nec_feed(int port, uint32_t entry, unsigned flags,
                     gamely_lirc_emit_t emit, void *usr)
{
    uint32_t tag = LIRC_MODE2(entry);
    uint32_t val = LIRC_VALUE(entry);
    nec_state_t *st;

    if (port < 0 || port >= LIRC_MAX_INSTANCES) return;
    st = &g_nec[port];

    if (tag == LIRC_MODE2_FREQUENCY) return;

    /* the receiver went idle or lost samples: whatever frame was open is gone */
    if (tag == LIRC_MODE2_TIMEOUT || tag == LIRC_MODE2_OVERFLOW) {
        nec_frame_reset(st);
        return;
    }

    if (tag == LIRC_MODE2_PULSE) {
        if (val >= NEC_HDR_PULSE_MIN && val <= NEC_HDR_PULSE_MAX) {
            nec_frame_reset(st);
            st->state = NEC_HDR_SPACE;
        } else if (st->state == NEC_BITS && val > NEC_BIT_PULSE_MAX) {
            nec_frame_reset(st);   /* not a bit pulse: frame broken */
        } else if (val > NEC_HDR_PULSE_MAX) {
            nec_frame_reset(st);   /* too long to be NEC */
        }
        return;
    }

    /* LIRC_MODE2_SPACE */
    switch (st->state) {
    case NEC_HDR_SPACE:
        if (val >= NEC_HDR_SPACE_MIN && val <= NEC_HDR_SPACE_MAX) {
            st->state = NEC_BITS;
            return;
        }
        if (val >= NEC_RPT_SPACE_MIN && val <= NEC_RPT_SPACE_MAX && st->have_last)
            emit(usr, st->last, true);
        nec_frame_reset(st);
        return;

    case NEC_BITS:
        if (val > NEC_BIT_SPACE_MAX || val < NEC_BIT_SPACE_MIN) {
            if (flags & GAMELY_LIRC_DEBUG)
                fprintf(stderr, "[core:debug:input] nec frame cut at bit %d (space %uus)\n",
                        st->bit, val);
            nec_frame_reset(st);
            return;
        }
        if (val >= NEC_BIT_ONE_MIN)
            st->bits |= 1u << st->bit;
        if (++st->bit < 32)
            return;
        {
            uint32_t bits = st->bits;
            /* NEC sends cmd and ~cmd: a frame that does not check out is
             * either a real NEC32 (Apple, TiVo) or garbage. ?strict=1 drops it */
            bool ok = (uint8_t)((bits >> 16) ^ (bits >> 24)) == 0xFF;
            nec_frame_reset(st);
            if (!ok && (flags & GAMELY_LIRC_DEBUG))
                fprintf(stderr, "[core:debug:input] nec checksum fail raw= 0x%08X%s\n",
                        bits, (flags & GAMELY_LIRC_STRICT) ? " (dropped)" : "");
            if (!ok && (flags & GAMELY_LIRC_STRICT))
                return;
            st->last      = nec_scancode(bits);
            st->have_last = 1;
            emit(usr, st->last, false);
        }
        return;

    default:
        return;   /* idle space between frames */
    }
}

const gamely_lirc_decoder_t gamely_lirc_decoder_nec = { "nec", nec_reset, nec_feed };
