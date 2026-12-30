/*
 * ILCE-6700 lockstep: the boundary control channel (`timebase-ctl`; harness, run-time, off unless set).
 *
 * Why (speed-up measurements 2026-12-16, power-on run sp-b1): the power-on launcher drives every lockstep
 * boundary over QMP, about 28 commands per boundary.  A QMP command is a monitor-iothread -> dispatcher
 * coroutine -> bottom half -> iothread round trip of 115..340 us on the macOS host, so the 29160 boundaries
 * of a 0.46 s power-on cost about 200 s of its 255 s while every process waits.
 *
 * What.  `qom-set /machine timebase-ctl "connect:<path>"` (once, while paused) connects this machine to the
 * launcher's unix socket and writes "H 1 <machine type>".  The machine then serves one-line requests in its
 * main loop (fd handler, BQL held), each answered by one line:
 *
 *   S        "R <JSON>"   the `timebase-boundary` property getter (what QMP qom-get returns)
 *   T        "R {"epoch":E,"vclock_ns":V,"status":"<run state>"}"  the `timebase-epoch` and `vclock-ns`
 *                         getters and qmp_query_status() (what qom-get and query-status return)
 *   A        "R ok"       the `spi0-apply` property setter with true (what QMP qom-set does)
 *   Q <ns>   "R ok"       the `timebase-quantum-ns` property setter (what QMP qom-set does)
 *   C        "R ok"       qmp_cont(), the function behind QMP `cont`
 *   F <path> <index>, B <numbers>, L   the boundaries without this channel (a6700-tbfast.h)
 *
 * A failed request answers "E <message>".  After every stop of a running VM (the transition at which QEMU sends
 * the QMP STOP event) the machine writes "P <epoch> <run state>;sio=<tx>/<rx>" (its SIO XFER frame counts) from a bottom half on the iohandler context,
 * the context its requests are served on, so the P leaves after do_vm_stop() has returned (a main-context BH could
 * run inside the drain of do_vm_stop); the launcher expects exactly one P per C and fails closed on any other.  The P/STOP equality
 * holds because the P comes from the vm change state notification of do_vm_stop(); the P-003b barrier
 * (a6700-tbbarrier.h) also notifies on its silent stops, so the two channels refuse each other.
 *
 * Guest view: every request calls the very function the QMP command it replaces calls, and the launcher issues
 * it at the same point of its sequence, so the guest sees the same operations at the same virtual times.  The
 * channel adds no guest state, no vmstate and no command-line option: argv, the machine identity and the
 * snapshot layout are unchanged, and a run that never sets the property is the QMP path byte for byte.
 * Equality of the two paths is checked by runs (identical summary and logs), not claimed by this comment.
 *
 * Fail-closed: a malformed line, a request line over 1023 bytes, EOF or a failed send closes the channel with
 * one log line; the machine stays where it is and QMP keeps working.  Nothing is printed while it works.
 */
#ifndef A6700_TBCTL_H
#define A6700_TBCTL_H

#include <sys/socket.h>
#include <sys/un.h>
#include <sys/time.h>
#include "qemu/cutils.h"
#include "qemu/main-loop.h"
#include "qemu/aio.h"                     /* aio_bh_new on the iohandler context */
#include "qapi/qapi-commands-misc.h"       /* qmp_cont */
#include "qapi/qapi-commands-run-state.h"  /* qmp_query_status */
#include "system/runstate.h"

#define A6700_TBCTL_VERSION   1
#define A6700_TBCTL_LINE_MAX  1024

typedef struct A6700TbCtl {
    int fd;
    char *spec;
    Object *machine;
    QEMUBH *stop_bh;
    VMChangeStateEntry *vmse;
    char rx[A6700_TBCTL_LINE_MAX];
    size_t rx_len;
} A6700TbCtl;

A6700_STATE_END        /* the channel belongs to the process, not to a boot checkpoint */
static A6700TbCtl a6700_tbctl = { .fd = -1 };
A6700_STATE_BEGIN

static void a6700_tbctl_close(const char *why)
{
    if (a6700_tbctl.fd < 0) {
        return;
    }
    qemu_set_fd_handler(a6700_tbctl.fd, NULL, NULL, NULL);
    close(a6700_tbctl.fd);
    a6700_tbctl.fd = -1;
    error_report("a6700-timebase-ctl: channel closed (%s); QMP keeps working", why);
}

/* One whole line; the socket is blocking for sends with a 10 s send timeout (a launcher that stopped reading). */
static void a6700_tbctl_write(const char *line)
{
    size_t len = strlen(line), off = 0;

    while (a6700_tbctl.fd >= 0 && off < len) {
        ssize_t n = send(a6700_tbctl.fd, line + off, len - off, 0);

        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n <= 0) {
            a6700_tbctl_close("send failed");
            return;
        }
        off += (size_t)n;
    }
}

static void a6700_tbctl_reply_err(Error *err)
{
    char *msg = g_strdup(error_get_pretty(err));
    char *line;

    g_strdelimit(msg, "\r\n", ' ');
    line = g_strdup_printf("E %s\n", msg);
    a6700_tbctl_write(line);
    g_free(line);
    g_free(msg);
    error_free(err);
}

static const char *a6700_fast_enter(Object *machine, const char *spec);
static const char *a6700_fast_batch(const char *spec);
static void a6700_fast_leave(void);

static void a6700_tbctl_request(const char *req)
{
    Object *m = a6700_tbctl.machine;
    Error *err = NULL;
    char *out = NULL;

    if (!strcmp(req, "S")) {
        char *json = object_property_get_str(m, "timebase-boundary", &err);

        if (json) {
            out = g_strdup_printf("R %s\n", json);
            g_free(json);
        }
    } else if (!strcmp(req, "T")) {
        uint64_t epoch = object_property_get_uint(m, "timebase-epoch", &err);
        int64_t vclock = err ? 0 : object_property_get_int(m, "vclock-ns", &err);
        StatusInfo *info = err ? NULL : qmp_query_status(&err);

        if (info) {
            out = g_strdup_printf("R {\"epoch\":%" PRIu64 ",\"vclock_ns\":%" PRId64 ",\"status\":\"%s\"}\n",
                                  epoch, vclock, RunState_str(info->status));
            qapi_free_StatusInfo(info);
        }
    } else if (!strcmp(req, "A")) {
        if (object_property_set_bool(m, "spi0-apply", true, &err)) {
            out = g_strdup("R ok\n");
        }
    } else if (req[0] == 'Q' && req[1] == ' ') {
        uint64_t ns;

        if (qemu_strtou64(req + 2, NULL, 10, &ns) < 0) {
            error_setg(&err, "timebase-ctl: bad quantum in '%s'", req);
        } else if (object_property_set_uint(m, "timebase-quantum-ns", ns, &err)) {
            out = g_strdup("R ok\n");
        }
    } else if (req[0] == 'F' && req[1] == ' ') {
        const char *why = a6700_fast_enter(m, req + 2);

        if (why) {
            error_setg(&err, "timebase-ctl: %s", why);
        } else {
            out = g_strdup("R ok\n");
        }
    } else if (!strcmp(req, "L")) {
        a6700_fast_leave();
        out = g_strdup("R ok\n");
    } else if (req[0] == 'B' && req[1] == ' ') {
        const char *why = a6700_fast_batch(req + 2);

        if (!why) {
            return;                         /* the conductor answers when the batch is over */
        }
        error_setg(&err, "timebase-ctl: %s", why);
    } else if (!strcmp(req, "C")) {
        qmp_cont(&err);
        if (!err) {
            out = g_strdup("R ok\n");
        }
    } else {
        a6700_tbctl_close("unknown request");
        return;
    }
    if (err) {
        a6700_tbctl_reply_err(err);
        return;
    }
    a6700_tbctl_write(out);
    g_free(out);
}

static void a6700_tbctl_read(void *opaque)
{
    for (;;) {
        char *nl;
        ssize_t n;

        if (a6700_tbctl.fd < 0) {
            return;
        }
        n = recv(a6700_tbctl.fd, a6700_tbctl.rx + a6700_tbctl.rx_len,
                 sizeof(a6700_tbctl.rx) - a6700_tbctl.rx_len, MSG_DONTWAIT);
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            return;
        }
        if (n <= 0) {
            a6700_tbctl_close("the launcher closed it");
            return;
        }
        a6700_tbctl.rx_len += (size_t)n;
        while (a6700_tbctl.fd >= 0 && (nl = memchr(a6700_tbctl.rx, '\n', a6700_tbctl.rx_len))) {
            size_t used = (size_t)(nl - a6700_tbctl.rx) + 1;

            *nl = '\0';
            a6700_tbctl_request(a6700_tbctl.rx);
            memmove(a6700_tbctl.rx, a6700_tbctl.rx + used, a6700_tbctl.rx_len - used);
            a6700_tbctl.rx_len -= used;
        }
        if (a6700_tbctl.rx_len == sizeof(a6700_tbctl.rx)) {
            a6700_tbctl_close("request line too long");
            return;
        }
    }
}

static void a6700_tbctl_stop_bh(void *opaque)
{
    Error *err = NULL;
    uint64_t epoch = object_property_get_uint(a6700_tbctl.machine, "timebase-epoch", &err);
    uint64_t tx, rx;
    char *line;

    if (err) {
        error_free(err);
        a6700_tbctl_close("no timebase-epoch at a stop");
        return;
    }
    a6700_sio_frame_counts(&tx, &rx);
    line = g_strdup_printf("P %" PRIu64 " %s;sio=%" PRIu64 "/%" PRIu64 "\n", epoch, RunState_str(runstate_get()), tx, rx);
    a6700_tbctl_write(line);
    g_free(line);
}

/* A stop of a running VM: tell the launcher once do_vm_stop() is complete (the BH runs after it returns). */
static void a6700_tbctl_vmstate(void *opaque, bool running, RunState state)
{
    if (!running && a6700_tbctl.fd >= 0 && !a6700_bar.in_transition) {
        qemu_bh_schedule(a6700_tbctl.stop_bh);
    }
}

static bool a6700_tbctl_armed(void)
{
    return a6700_tbctl.spec != NULL;
}

static bool a6700_tbctl_open(Object *machine, const char *spec, Error **errp)
{
    struct sockaddr_un sa = { .sun_family = AF_UNIX };
    const char *path = g_str_has_prefix(spec, "connect:") ? spec + 8 : NULL;
    struct timeval tv = { .tv_sec = 10, .tv_usec = 0 };
    char *hello;
    int fd;

    if (!path || !*path || strlen(path) >= sizeof(sa.sun_path)) {
        error_setg(errp, "timebase-ctl: expected connect:<path> (path below %zu bytes)", sizeof(sa.sun_path));
        return false;
    }
    if (a6700_tbctl.spec) {
        error_setg(errp, "timebase-ctl is already set (%s)", a6700_tbctl.spec);
        return false;
    }
    if (runstate_is_running()) {
        error_setg(errp, "timebase-ctl: set it while the machine is paused");
        return false;
    }
    if (a6700_bar.spec) {
        error_setg(errp, "timebase-ctl: refused with timebase-barrier set (its silent stops send no STOP)");
        return false;
    }
    if (!a6700_bar.tb || !((A6700Timebase *)a6700_bar.tb)->quantum_ns) {
        error_setg(errp, "timebase-ctl needs timebase-quantum-ns > 0");
        return false;
    }
    fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) {
        error_setg_errno(errp, errno, "timebase-ctl: socket");
        return false;
    }
    strcpy(sa.sun_path, path);
    if (connect(fd, (struct sockaddr *)&sa, sizeof(sa)) < 0) {
        error_setg_errno(errp, errno, "timebase-ctl: connect %s", path);
        close(fd);
        return false;
    }
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
#ifdef SO_NOSIGPIPE
    {
        int one = 1;

        setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
    }
#endif
    a6700_tbctl.fd = fd;
    a6700_tbctl.spec = g_strdup(spec);
    a6700_tbctl.machine = machine;
    a6700_tbctl.stop_bh = aio_bh_new(iohandler_get_aio_context(), a6700_tbctl_stop_bh, NULL);
    a6700_tbctl.vmse = qemu_add_vm_change_state_handler(a6700_tbctl_vmstate, NULL);
    qemu_set_fd_handler(fd, a6700_tbctl_read, NULL, NULL);
    hello = g_strdup_printf("H %d %s\n", A6700_TBCTL_VERSION, object_get_typename(machine));
    a6700_tbctl_write(hello);
    g_free(hello);
    if (a6700_tbctl.fd < 0) {
        error_setg(errp, "timebase-ctl: the hello to %s was not sent", path);
        return false;
    }
    return true;
}

#define A6700_TBCTL_DEFINE_PROPS(pfx)                                                     \
static char *pfx##_ctl_get_spec(Object *obj, Error **errp)                               \
{                                                                                        \
    return g_strdup(a6700_tbctl.spec ? a6700_tbctl.spec : "");                           \
}                                                                                        \
static void pfx##_ctl_set_spec(Object *obj, const char *value, Error **errp)             \
{                                                                                        \
    a6700_tbctl_open(obj, value, errp);                                                  \
}                                                                                        \
static bool pfx##_ctl_get_fast(Object *obj, Error **errp)                                \
{                                                                                        \
    return true;                                                                         \
}                                                                                        \
static void pfx##_ctl_class_props(ObjectClass *oc)                                       \
{                                                                                        \
    object_class_property_add_bool(oc, "timebase-fast", pfx##_ctl_get_fast, NULL);        \
    object_class_property_set_description(oc, "timebase-fast",                           \
        "[harness] read-only: the control channel takes F, B and L (a6700-tbfast.h)");    \
    object_class_property_add_str(oc, "timebase-ctl", pfx##_ctl_get_spec,               \
                                  pfx##_ctl_set_spec);                                   \
    object_class_property_set_description(oc, "timebase-ctl",                            \
        "[harness] lockstep boundary control channel, set at run time over QMP while "  \
        "paused: connect:<path> (default empty: off; a6700-tbctl.h)");                   \
}

#endif /* A6700_TBCTL_H */
