#ifndef GAMELY_DRIVER_LINUX_LIRC_H
#define GAMELY_DRIVER_LINUX_LIRC_H

#include <stdbool.h>
#include <stdint.h>

/* concurrent lirc driver ports; also indexes the decoders' state */
#define LIRC_MAX_INSTANCES 4

/*
 * the lirc driver is three layers, each in its own file:
 *
 *   driver_linux_lirc.c        device: open, rec mode, kernel timeout, read
 *                              loop, hotplug. turns bytes into frames.
 *   driver_linux_lirc_<p>.c    protocol decoder (mode2 only): raw pulse train
 *                              in, frames out. only reports facts — the
 *                              scancode and whether it was a repeat frame.
 *   driver_linux_lirc_track.c  key tracker: frames in, press/release out.
 *                              owns every timing policy, so all three rec
 *                              modes behave the same.
 *
 * IR has no release event and a held button is just more frames, so the
 * tracker is what makes a tap one click and a hold one long press.
 */

/* -- protocol decoders -- */

#define GAMELY_LIRC_DEBUG  (1u << 0)   /* decoder may log diagnostics */
#define GAMELY_LIRC_STRICT (1u << 1)   /* drop frames failing the checksum */

typedef void (*gamely_lirc_emit_t)(void *usr, uint32_t scancode, bool repeat);

typedef struct {
    const char *name;
    void (*reset)(int port);
    void (*feed) (int port, uint32_t entry, unsigned flags,
                  gamely_lirc_emit_t emit, void *usr);
} gamely_lirc_decoder_t;

extern const gamely_lirc_decoder_t gamely_lirc_decoder_nec;

/* -- key tracker -- */

typedef struct {
    /* config */
    uint32_t release_ms;   /* silence after the last frame that ends a hold */
    uint32_t debounce_ms;  /* min silence before the same code taps again */
    uint32_t safety_ms;    /* ttl sent with each press, if a release is lost */
    bool     repeat;       /* a held button stays pressed (0 = taps only) */
    bool     debug;

    /* state */
    bool     held;         /* a press is out and its release is not */
    uint32_t code;         /* last code seen, held or not */
    bool     have_code;
    uint64_t seen_ms;      /* last frame of any kind for `code` */
    uint64_t press_ms;     /* when the current press went out */
    uint64_t deadline_ms;  /* release time while held */
} gamely_lirc_track_t;

/* out: press (true) or release (false) of `code`; the ttl only matters on press */
typedef void (*gamely_lirc_key_t)(void *usr, uint32_t code, bool pressed, uint32_t ttl_ms);

void     gamely_lirc_track_reset(gamely_lirc_track_t *t);
void     gamely_lirc_track_frame(gamely_lirc_track_t *t, uint64_t now_ms, uint32_t code,
                                 bool repeat, gamely_lirc_key_t key, void *usr);
void     gamely_lirc_track_tick (gamely_lirc_track_t *t, uint64_t now_ms,
                                 gamely_lirc_key_t key, void *usr);
void     gamely_lirc_track_flush(gamely_lirc_track_t *t, gamely_lirc_key_t key, void *usr);
int      gamely_lirc_track_wait (const gamely_lirc_track_t *t, uint64_t now_ms);

#endif /* GAMELY_DRIVER_LINUX_LIRC_H */
