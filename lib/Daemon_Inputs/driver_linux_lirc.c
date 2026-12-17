#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdatomic.h>
#include <time.h>
#include <unistd.h>
#include <sys/ioctl.h>

#include <linux/lirc.h>

#include "gecnd.h"
#include "driver_linux_lirc.h"

/*
 * hex in [keymap.*] in the toml: the remote's scancode, truncated by ?mask=.
 *
 *   lirc://vivensis.dtv30?dev=/dev/lirc0&release=150&mask=0xffff
 *
 * ?mode= picks how the code arrives (default auto, in this order):
 *
 *   scancode  kernel decodes (rc-core). only exists if the device exposes
 *             LIRC_CAN_REC_SCANCODE AND has a decoder enabled in sysfs.
 *   lirccode  hardware decodes on its own (old STB drivers).
 *   mode2     raw pulses: ?protocol= does the decoding (default nec, in
 *             driver_linux_lirc_nec.c). alias ?mode=2, the same "2" as the
 *             mode2(1) utility.
 *
 * the scancode emitted in mode2 is the SAME the kernel would emit in
 * scancode mode (ir_nec_bytes_to_scancode), so a keymap made on one box
 * holds on another.
 *
 * key timing lives in driver_linux_lirc_track.c, the same for every mode:
 *
 *   ?release=150   ms of silence after the last frame that ends a press.
 *                  a held NEC button sends a frame every ~108ms; raise it
 *                  only for a remote that repeats slower. ?ttl= is the old
 *                  name and still works.
 *   ?repeat=1      0 = a held button is one tap, nothing more.
 *   ?debounce=0    ms: the same code inside this window after the last
 *                  frame is not a new tap. only for remotes that resend
 *                  the full code while held AND sometimes lose a frame.
 *
 * ?timeout=20 sets the receiver's idle timeout (LIRC_SET_REC_TIMEOUT, ms)
 * when the device allows it. many rc-core receivers only hand the samples
 * over when they go idle, so the default kernel timeout (~125ms) would sit
 * on every key press; 20ms is well above the longest space inside a NEC
 * frame (4.5ms). ?timeout=0 leaves the kernel's value alone.
 *
 * ?strict=1 drops a NEC frame whose checksum (cmd vs ~cmd) does not check
 * out instead of taking it as NEC32. useful to tell whether the remote
 * really speaks NEC.
 *
 * ?debug=1 shows every frame and the press/hold/release decisions with
 * their timing; ?dump=1 also shows every raw mode2 pulse/space — a NEC
 * frame is ~67 lines, so only turn it on to inspect an unknown protocol.
 */

typedef struct {
    int        port;
    atomic_int running;
    int        retry_ms;
    int        timeout_ms;    /* receiver idle timeout to set, 0 = keep */
    int        debug;
    int        dump;          /* dump the raw mode2 pulse train */
    unsigned   decoder_flags;
    uint32_t   mask;
    int        fd;
    uint32_t   mode;          /* mode in use */
    uint32_t   want_mode;     /* 0 = auto */
    const gamely_lirc_decoder_t *decoder;
    size_t     code_bytes;    /* read size in LIRCCODE */
    gamely_lirc_track_t track;
    int        wake[2];
    int        connected;
    int        warn_open;     /* open() failure already logged */
    int        warn_mode;     /* mode setup failure already logged */
    char       device[256];
    pthread_t  thread;
} lirc_instance_t;

static lirc_instance_t g_instances[LIRC_MAX_INSTANCES];

static const struct { const char *name; const gamely_lirc_decoder_t *dec; } k_decoders[] = {
    {"nec", &gamely_lirc_decoder_nec}
};

static const int k_decoder_count = (int)(sizeof(k_decoders) / sizeof(k_decoders[0]));

static uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}

/* -- searchparams -- */

static int parse_param_str(const char *params, const char *key, char *out, size_t outsz)
{
    size_t klen = strlen(key);
    const char *p = params;
    while (p && *p) {
        const char *amp = strchr(p, '&');
        size_t seg = amp ? (size_t)(amp - p) : strlen(p);
        if (seg > klen + 1 && strncmp(p, key, klen) == 0 && p[klen] == '=') {
            size_t vlen = seg - klen - 1;
            if (vlen >= outsz) vlen = outsz - 1;
            memcpy(out, p + klen + 1, vlen);
            out[vlen] = '\0';
            return 1;
        }
        p = amp ? amp + 1 : NULL;
    }
    return 0;
}

static int parse_param_int(const char *params, const char *key, int defval)
{
    char buf[32];
    if (!parse_param_str(params, key, buf, sizeof(buf))) return defval;
    return (int)strtol(buf, NULL, 10);
}

/* base 0: accepts 0xFF, 0377 and 255 */
static uint32_t parse_param_hex(const char *params, const char *key, uint32_t defval)
{
    char buf[32];
    if (!parse_param_str(params, key, buf, sizeof(buf))) return defval;
    return (uint32_t)strtoul(buf, NULL, 0);
}

/* name or number; 0 = auto */
static uint32_t parse_param_mode(const char *params)
{
    char buf[32];
    if (!parse_param_str(params, "mode", buf, sizeof(buf))) return 0;

    if (!strcmp(buf, "auto"))     return 0;
    if (!strcmp(buf, "scancode")) return LIRC_MODE_SCANCODE;
    if (!strcmp(buf, "lirccode")) return LIRC_MODE_LIRCCODE;
    if (!strcmp(buf, "mode2") ||
        !strcmp(buf, "raw")  ||
        !strcmp(buf, "2"))        return LIRC_MODE_MODE2;

    switch ((uint32_t)strtoul(buf, NULL, 0)) {
        case LIRC_MODE_MODE2:    return LIRC_MODE_MODE2;
        case LIRC_MODE_SCANCODE: return LIRC_MODE_SCANCODE;
        case LIRC_MODE_LIRCCODE: return LIRC_MODE_LIRCCODE;
        default: break;
    }
    fprintf(stderr, "[core:input:lirc] unknown mode=%s (auto|scancode|lirccode|mode2)\n", buf);
    return 0;
}

/* NULL = unknown name; a wrong config must not turn into silence */
static const gamely_lirc_decoder_t *parse_param_protocol(const char *params)
{
    char buf[32];
    if (!parse_param_str(params, "protocol", buf, sizeof(buf)))
        return k_decoders[0].dec;

    for (int i = 0; i < k_decoder_count; i++)
        if (!strcmp(k_decoders[i].name, buf)) return k_decoders[i].dec;

    fprintf(stderr, "[core:input:lirc] unknown protocol=%s (available:", buf);
    for (int i = 0; i < k_decoder_count; i++)
        fprintf(stderr, " %s", k_decoders[i].name);
    fprintf(stderr, ")\n");
    return NULL;
}

static const char *lirc_mode_name(uint32_t mode)
{
    switch (mode) {
        case LIRC_MODE_SCANCODE: return "scancode";
        case LIRC_MODE_LIRCCODE: return "lirccode";
        case LIRC_MODE_MODE2:    return "mode2";
        default:                 return "auto";
    }
}

/* absolute path as-is; "lirc0" | "0" -> "/dev/lirc0" */
static void lirc_normalize_device(const char *in, char *out, size_t outsz)
{
    if (in[0] == '/')
        snprintf(out, outsz, "%s", in);
    else if (in[0] >= '0' && in[0] <= '9')
        snprintf(out, outsz, "/dev/lirc%s", in);
    else
        snprintf(out, outsz, "/dev/%s", in);
}

/* -- frames in, keys out -- */

static void lirc_key(void *usr, uint32_t code, bool pressed, uint32_t ttl_ms)
{
    lirc_instance_t *inst = (lirc_instance_t *)usr;
    gamely_daemon_input_push(code & inst->mask, pressed, ttl_ms);
}

static void lirc_frame(void *usr, uint32_t code, bool repeat)
{
    lirc_instance_t *inst = (lirc_instance_t *)usr;
    if (inst->debug)
        fprintf(stderr, "[core:debug:input] lirc %s scancode= 0x%08X repeat= %d\n",
                lirc_mode_name(inst->mode), code, repeat);
    gamely_lirc_track_frame(&inst->track, now_ms(), code, repeat, lirc_key, inst);
}

static void lirc_mode2_feed(lirc_instance_t *inst, uint32_t entry)
{
    if (inst->dump) {
        uint32_t tag = LIRC_MODE2(entry);
        fprintf(stderr, "[core:debug:input] lirc mode2 %s %u\n",
                tag == LIRC_MODE2_PULSE   ? "pulse"   :
                tag == LIRC_MODE2_SPACE   ? "space"   :
                tag == LIRC_MODE2_TIMEOUT ? "timeout" : "other",
                LIRC_VALUE(entry));
    }
    inst->decoder->feed(inst->port, entry, inst->decoder_flags, lirc_frame, inst);
}

/* -- device -- */

/* sleep timeout_ms, but wake at once if lirc_close writes to the self-pipe */
static int lirc_sleep(lirc_instance_t *inst, int timeout_ms)
{
    struct pollfd pfd = { .fd = inst->wake[0], .events = POLLIN };
    int n;
    while ((n = poll(&pfd, 1, timeout_ms)) < 0 && errno == EINTR) { }
    if (n != 0) return -1;
    return inst->running ? 0 : -1;
}

static int lirc_lirccode_len(lirc_instance_t *inst)
{
    uint32_t bits = 32;
    if (ioctl(inst->fd, LIRC_GET_LENGTH, &bits) != 0 || bits == 0 || bits > 64) {
        inst->warn_mode = 1;
        fprintf(stderr, "[core:input:lirc] LIRC_GET_LENGTH failed: %s\n", inst->device);
        return -1;
    }
    inst->code_bytes = (size_t)((bits + 7) / 8);
    return 0;
}

/*
 * best-effort: shorten the receiver's idle timeout so samples are handed
 * over right after each frame instead of after the kernel default.
 */
static void lirc_set_timeout(lirc_instance_t *inst, uint32_t features)
{
    uint32_t want, lo = 0, hi = 0;

    if (inst->timeout_ms <= 0 || inst->mode == LIRC_MODE_LIRCCODE) return;
    if (!(features & LIRC_CAN_SET_REC_TIMEOUT)) {
        if (inst->debug)
            fprintf(stderr, "[core:debug:input] lirc %s cannot set the rec timeout\n",
                    inst->device);
        return;
    }

    want = (uint32_t)inst->timeout_ms * 1000u;
    if (ioctl(inst->fd, LIRC_GET_MIN_TIMEOUT, &lo) == 0 && want < lo) want = lo;
    if (ioctl(inst->fd, LIRC_GET_MAX_TIMEOUT, &hi) == 0 && hi && want > hi) want = hi;

    if (ioctl(inst->fd, LIRC_SET_REC_TIMEOUT, &want) != 0)
        fprintf(stderr, "[core:input:lirc] LIRC_SET_REC_TIMEOUT %uus failed: %s (%s)\n",
                want, inst->device, strerror(errno));
    else if (inst->debug)
        fprintf(stderr, "[core:debug:input] lirc %s rec timeout= %uus\n", inst->device, want);
}

/*
 * auto picks the most chewed-up mode the device offers. with ?mode= the
 * choice is the user's and features is only a warning: an old driver
 * sometimes lies in LIRC_GET_FEATURES but honours LIRC_SET_REC_MODE.
 */
static int lirc_set_mode(lirc_instance_t *inst)
{
    uint32_t features = 0;

    if (inst->warn_mode) return -1;  /* already failed and logged; just retry quietly */

    if (ioctl(inst->fd, LIRC_GET_FEATURES, &features) != 0) {
        inst->warn_mode = 1;
        fprintf(stderr, "[core:input:lirc] LIRC_GET_FEATURES failed: %s (%s)\n",
                inst->device, strerror(errno));
        return -1;
    }

    if (inst->want_mode) {
        inst->mode = inst->want_mode;
        if (!(features & LIRC_MODE2REC(inst->mode)))
            fprintf(stderr, "[core:input:lirc] %s does not advertise %s "
                            "(features=0x%08X); trying anyway\n",
                    inst->device, lirc_mode_name(inst->mode), features);
    } else if (features & LIRC_CAN_REC_SCANCODE) {
        inst->mode = LIRC_MODE_SCANCODE;
    } else if (features & LIRC_CAN_REC_LIRCCODE) {
        inst->mode = LIRC_MODE_LIRCCODE;
    } else if (features & LIRC_CAN_REC_MODE2) {
        inst->mode = LIRC_MODE_MODE2;
    } else {
        inst->warn_mode = 1;
        fprintf(stderr, "[core:input:lirc] %s has no usable rec mode (features=0x%08X)\n",
                inst->device, features);
        return -1;
    }

    if (inst->mode == LIRC_MODE_LIRCCODE && lirc_lirccode_len(inst) != 0)
        return -1;

    if (ioctl(inst->fd, LIRC_SET_REC_MODE, &inst->mode) != 0) {
        inst->warn_mode = 1;
        fprintf(stderr, "[core:input:lirc] LIRC_SET_REC_MODE %s failed: %s (%s)\n",
                lirc_mode_name(inst->mode), inst->device, strerror(errno));
        return -1;
    }

    lirc_set_timeout(inst, features);
    inst->decoder->reset(inst->port);
    return 0;
}

/*
 * in scancode mode the kernel does the decoding, and only if the rc device
 * has a decoder enabled. with [lirc] alone the chardev hands out raw
 * pulses and no scancode ever arrives — silence identical to "nobody
 * pressed anything". read the rc device's sysfs to turn that silence into
 * a warning. best-effort.
 */
static void lirc_warn_protocols(lirc_instance_t *inst)
{
    const char *base = strrchr(inst->device, '/');
    char  path[320];
    char  buf[512];
    FILE *f;
    size_t n;

    snprintf(path, sizeof(path), "/sys/class/lirc/%s/device/protocols",
             base ? base + 1 : inst->device);
    f = fopen(path, "r");
    if (!f) return;
    n = fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    buf[n] = '\0';

    /* enabled ones come in brackets: "rc-5 nec [lirc] sony" */
    if (strstr(buf, "[") && !strstr(buf, "[lirc]"))
        return;
    if (!strstr(buf, "["))
        fprintf(stderr, "[core:input:lirc] %s has no kernel decoder enabled\n", inst->device);
    else
        fprintf(stderr, "[core:input:lirc] %s only has [lirc] (raw) enabled\n", inst->device);
    fprintf(stderr, "[core:input:lirc] no scancode will arrive; enable a protocol "
                    "(ir-keytable -p nec) or use ?mode=mode2\n");
}

static int lirc_try_connect(lirc_instance_t *inst)
{
    int fd = open(inst->device, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        /* retrying quietly is for hotplug, but the 1st failure always
         * shows: otherwise a wrong dev= looks exactly like "receiver not
         * plugged in yet" */
        if (!inst->warn_open) {
            inst->warn_open = 1;
            fprintf(stderr, "[core:input:lirc] open failed: %s (%s) — retrying every %dms\n",
                    inst->device, strerror(errno), inst->retry_ms);
        }
        return -1;
    }
    inst->fd = fd;

    if (lirc_set_mode(inst) != 0) {
        close(fd);
        inst->fd = -1;
        return -1;
    }

    if (!inst->connected) {
        inst->connected = 1;
        inst->warn_open = 0;
        inst->warn_mode = 0;
        fprintf(stderr, "[core:input:lirc] %s connected mode=%s%s%s (port=%d)\n",
                inst->device, lirc_mode_name(inst->mode),
                inst->mode == LIRC_MODE_MODE2 ? " protocol=" : "",
                inst->mode == LIRC_MODE_MODE2 ? inst->decoder->name : "", inst->port);
        if (inst->mode == LIRC_MODE_SCANCODE) lirc_warn_protocols(inst);
    }
    return 0;
}

static void lirc_disconnect(lirc_instance_t *inst)
{
    gamely_lirc_track_flush(&inst->track, lirc_key, inst);
    close(inst->fd);
    inst->fd        = -1;
    inst->warn_open = 0;
    inst->warn_mode = 0;
    inst->decoder->reset(inst->port);
    if (inst->connected) {
        inst->connected = 0;
        fprintf(stderr, "[core:input:lirc] %s disconnected (port=%d)\n",
                inst->device, inst->port);
    }
}

/* drains everything the device has: a burst of frames is handled in one go */
static int lirc_read_all(lirc_instance_t *inst)
{
    for (;;) {
        ssize_t got;

        if (inst->mode == LIRC_MODE_SCANCODE) {
            struct lirc_scancode sc[16];
            got = read(inst->fd, sc, sizeof(sc));
            for (ssize_t i = 0; got > 0 && i < got / (ssize_t)sizeof(sc[0]); i++)
                lirc_frame(inst, (uint32_t)sc[i].scancode,
                           (sc[i].flags & LIRC_SCANCODE_FLAG_REPEAT) != 0);
        } else if (inst->mode == LIRC_MODE_MODE2) {
            uint32_t buf[256];
            got = read(inst->fd, buf, sizeof(buf));
            for (ssize_t i = 0; got > 0 && i < got / (ssize_t)sizeof(buf[0]); i++)
                lirc_mode2_feed(inst, buf[i]);
        } else {
            /* same read as lircd: the bytes land in the low part of the integer */
            uint64_t raw = 0;
            got = read(inst->fd, &raw, inst->code_bytes);
            if (got == (ssize_t)inst->code_bytes)
                lirc_frame(inst, (uint32_t)raw, false);
        }

        if (got > 0) continue;
        if (got < 0 && errno == EINTR) continue;
        if (got < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return 0;
        return -1;   /* 0 = device gone, or a real error */
    }
}

static void *lirc_thread(void *arg)
{
    lirc_instance_t *inst = (lirc_instance_t *)arg;

    while (inst->running) {
        if (inst->fd < 0) {
            if (lirc_try_connect(inst) != 0) {
                if (lirc_sleep(inst, inst->retry_ms) != 0) break;
                continue;
            }
        }

        /* wake for input, for close, or when a held key is due for release */
        struct pollfd pfd[2] = {
            { .fd = inst->wake[0], .events = POLLIN },
            { .fd = inst->fd,      .events = POLLIN }
        };
        int n = poll(pfd, 2, gamely_lirc_track_wait(&inst->track, now_ms()));
        if (n < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (pfd[0].revents) break;

        if (pfd[1].revents & POLLIN) {
            if (lirc_read_all(inst) != 0) {
                lirc_disconnect(inst);
                if (lirc_sleep(inst, inst->retry_ms) != 0) break;
                continue;
            }
        } else if (pfd[1].revents & (POLLERR | POLLHUP | POLLNVAL)) {
            lirc_disconnect(inst);
            if (lirc_sleep(inst, inst->retry_ms) != 0) break;
            continue;
        }

        gamely_lirc_track_tick(&inst->track, now_ms(), lirc_key, inst);
    }

    gamely_lirc_track_flush(&inst->track, lirc_key, inst);
    if (inst->fd >= 0) {
        close(inst->fd);
        inst->fd = -1;
    }
    return NULL;
}

static bool lirc_open(int port, const char *searchparams)
{
    if (port < 0 || port >= LIRC_MAX_INSTANCES) {
        fprintf(stderr, "[core:input:lirc] invalid port %d\n", port);
        return false;
    }

    char device[256] = {0};
    if (!searchparams ||
        (!parse_param_str(searchparams, "dev", device, sizeof(device)) &&
         !parse_param_str(searchparams, "device", device, sizeof(device))))
        snprintf(device, sizeof(device), "/dev/lirc0");

    lirc_instance_t *inst = &g_instances[port];
    if (inst->running) return false;

    memset(inst, 0, sizeof(*inst));
    lirc_normalize_device(device, inst->device, sizeof(inst->device));
    inst->port       = port;
    inst->fd         = -1;
    inst->retry_ms   = parse_param_int(searchparams, "retry", 1000);
    inst->timeout_ms = parse_param_int(searchparams, "timeout", 20);
    inst->debug      = parse_param_int(searchparams, "debug", 0) != 0;
    inst->dump       = parse_param_int(searchparams, "dump", 0) != 0;
    inst->decoder_flags = (inst->debug ? GAMELY_LIRC_DEBUG : 0u)
                        | (parse_param_int(searchparams, "strict", 0) ? GAMELY_LIRC_STRICT : 0u);
    inst->mask       = parse_param_hex(searchparams, "mask", 0xFFFFFFFFu);
    inst->want_mode  = parse_param_mode(searchparams);
    inst->decoder    = parse_param_protocol(searchparams);
    if (!inst->decoder) return false;
    if (inst->retry_ms < 50) inst->retry_ms = 50;
    if (inst->mask == 0)     inst->mask = 0xFFFFFFFFu;

    int release  = parse_param_int(searchparams, "release",
                   parse_param_int(searchparams, "ttl", 150));
    int debounce = parse_param_int(searchparams, "debounce", 0);
    if (release < 20)   release = 20;    /* shorter than a frame: every hold would flicker */
    if (release > 2000) release = 2000;
    if (debounce < 0)   debounce = 0;

    gamely_lirc_track_reset(&inst->track);
    inst->track.release_ms  = (uint32_t)release;
    inst->track.debounce_ms = (uint32_t)debounce;
    inst->track.safety_ms   = (uint32_t)(release * 4 > 600 ? release * 4 : 600);
    inst->track.repeat      = parse_param_int(searchparams, "repeat", 1) != 0;
    inst->track.debug       = inst->debug != 0;

    if (pipe(inst->wake) != 0) {
        fprintf(stderr, "[core:input:lirc] pipe failed (%s)\n", strerror(errno));
        return false;
    }

    inst->running = 1;
    if (pthread_create(&inst->thread, NULL, lirc_thread, inst) != 0) {
        fprintf(stderr, "[core:input:lirc] pthread_create failed\n");
        inst->running = 0;
        close(inst->wake[0]);
        close(inst->wake[1]);
        return false;
    }

    /* success even with the device missing: the thread keeps retrying */
    fprintf(stderr, "[core:input:lirc] %s mode=%s protocol=%s release=%dms debounce=%dms "
                    "repeat=%d timeout=%dms mask=0x%08X (port=%d)\n",
            inst->device, lirc_mode_name(inst->want_mode), inst->decoder->name,
            release, debounce, inst->track.repeat, inst->timeout_ms, inst->mask, port);
    return true;
}

static void lirc_close(int port)
{
    if (port < 0 || port >= LIRC_MAX_INSTANCES) return;
    lirc_instance_t *inst = &g_instances[port];
    if (!inst->running) return;

    inst->running = 0;
    if (write(inst->wake[1], "x", 1) < 0) { /* thread already gone */ }
    pthread_join(inst->thread, NULL);

    close(inst->wake[0]);
    close(inst->wake[1]);
    inst->wake[0] = inst->wake[1] = -1;
}

const gamely_input_driver_t gamely_driver_lirc = { lirc_open, lirc_close };
