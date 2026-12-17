#include <stdio.h>

#include "driver_linux_lirc.h"

/*
 * frames in, key edges out. the rules, in the order they are checked:
 *
 * 1. a repeat frame (NEC repeat, kernel LIRC_SCANCODE_FLAG_REPEAT) only
 *    ever extends a press that is still out. it never starts one: after a
 *    release, or with nothing known, it is dropped. so a lost frame in the
 *    middle of a hold, or noise shaped like a repeat, at worst ends the
 *    hold early — it never turns into a second click.
 *
 * 2. a data frame with the code that is held, arriving before the release
 *    deadline, is the same press: many remotes resend the full code while
 *    the button is down instead of sending repeat frames. treating it as a
 *    new tap is the classic double click.
 *
 * 3. a data frame with a different code is a new button: release the old
 *    one, press the new one, right away.
 *
 * 4. a data frame with the same code after the release is a new tap,
 *    unless it falls inside ?debounce= since the last frame (off by
 *    default: a NEC remote marks holds with repeat frames, so rule 1
 *    already covers it).
 *
 * the release goes out `release_ms` after the last frame, from the read
 * thread's own timer — not when a ttl expires on the next main loop tick.
 * a held NEC button sends a frame every ~108ms, so the default 150ms keeps
 * a hold and lets go ~40ms after the last frame. the press carries a ttl
 * (`safety_ms`) only so service_io still releases if this thread dies.
 *
 * with ?repeat=0 holding produces nothing: the press is released at
 * press + release_ms, and frames of the same code keep being swallowed
 * until the button is let go for release_ms (rule 2 keeps applying to the
 * swallowed frames).
 */

static void dbg(const gamely_lirc_track_t *t, const char *what, uint32_t code, long ms)
{
    if (t->debug)
        fprintf(stderr, "[core:debug:input] lirc %s 0x%08X (%ldms)\n", what, code, ms);
}

static void press(gamely_lirc_track_t *t, uint64_t now, uint32_t code,
                  gamely_lirc_key_t key, void *usr)
{
    t->held        = true;
    t->code        = code;
    t->have_code   = true;
    t->seen_ms     = now;
    t->press_ms    = now;
    t->deadline_ms = now + t->release_ms;
    key(usr, code, true, t->safety_ms);
}

static void release(gamely_lirc_track_t *t, gamely_lirc_key_t key, void *usr)
{
    if (!t->held) return;
    t->held = false;
    key(usr, t->code, false, 0);
}

void gamely_lirc_track_reset(gamely_lirc_track_t *t)
{
    t->held        = false;
    t->code        = 0;
    t->have_code   = false;
    t->seen_ms     = 0;
    t->press_ms    = 0;
    t->deadline_ms = 0;
}

void gamely_lirc_track_frame(gamely_lirc_track_t *t, uint64_t now, uint32_t code,
                             bool repeat, gamely_lirc_key_t key, void *usr)
{
    /* the deadline may have passed while this frame was on its way */
    gamely_lirc_track_tick(t, now, key, usr);

    long since = t->have_code ? (long)(now - t->seen_ms) : -1;
    bool same  = t->have_code && t->code == code;
    bool close = same && (uint64_t)since <= t->release_ms;

    /* rule 1 */
    if (repeat) {
        if (!same || !close) {
            dbg(t, "repeat dropped", code, since);
            return;
        }
        t->seen_ms = now;
        if (t->held && t->repeat) {
            t->deadline_ms = now + t->release_ms;
            key(usr, code, true, t->safety_ms);   /* no edge, renews the ttl */
            dbg(t, "hold", code, since);
        }
        return;
    }

    /* rule 2 */
    if (close) {
        t->seen_ms = now;
        if (t->held && t->repeat) {
            t->deadline_ms = now + t->release_ms;
            key(usr, code, true, t->safety_ms);
            dbg(t, "hold (resent)", code, since);
        } else {
            dbg(t, "swallowed", code, since);
        }
        return;
    }

    /* rule 4 */
    if (same && t->debounce_ms && (uint64_t)since <= t->debounce_ms) {
        t->seen_ms = now;
        dbg(t, "debounced", code, since);
        return;
    }

    /* rule 3, or a fresh tap */
    if (t->held) {
        dbg(t, "release (new key)", t->code, (long)(now - t->press_ms));
        release(t, key, usr);
    }
    dbg(t, "press", code, since);
    press(t, now, code, key, usr);
}

void gamely_lirc_track_tick(gamely_lirc_track_t *t, uint64_t now,
                            gamely_lirc_key_t key, void *usr)
{
    if (!t->held || now < t->deadline_ms) return;
    dbg(t, "release", t->code, (long)(now - t->press_ms));
    release(t, key, usr);
}

/* device gone or driver closing: nothing may stay pressed */
void gamely_lirc_track_flush(gamely_lirc_track_t *t, gamely_lirc_key_t key, void *usr)
{
    if (t->held) dbg(t, "release (flush)", t->code, -1);
    release(t, key, usr);
    gamely_lirc_track_reset(t);
}

/* poll() timeout: until the release is due, or forever with nothing held */
int gamely_lirc_track_wait(const gamely_lirc_track_t *t, uint64_t now)
{
    if (!t->held) return -1;
    if (now >= t->deadline_ms) return 0;
    uint64_t left = t->deadline_ms - now;
    return left > 60000 ? 60000 : (int)left;
}
