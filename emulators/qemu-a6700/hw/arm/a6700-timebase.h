/*
 * ILCE-6700 co-sim time base (milestone M1): an opt-in virtual-time barrier clock.
 *
 * The AP machine (sony-a6700) and the CP machine (sony-a6700-cp) are two QEMU
 * processes; the host harness bridges their typed link.  Each machine is
 * deterministic only under -icount, and even then the moment a link frame is
 * delivered depends on host scheduling.  This header gives both machines the
 * same, tiny, observer-light mechanism for a lockstep time base:
 *
 *   timebase-quantum-ns=Q   (uint64, default 0 = off, no timer, no behaviour change)
 *
 * With Q > 0 a QEMU_CLOCK_VIRTUAL timer fires at every multiple of Q virtual
 * nanoseconds and requests RUN_STATE_PAUSED (QMP STOP event).  The machine then
 * stays paused until the harness issues `cont` over QMP.  Between the STOP and
 * the `cont` the harness releases the link frames it held, so every frame is
 * delivered at an epoch boundary and the delivery instant is a function of
 * guest time alone (tools/research/a6700_timebase.py, docs: M1 note).
 *
 * Read-only QOM properties on /machine (QMP qom-get), for the harness and for
 * the AP/CP skew record in harness.json:
 *   timebase-epoch   number of boundaries reached so far
 *   vclock-ns        QEMU_CLOCK_VIRTUAL now, in nanoseconds
 *
 * The stop is exact in virtual time (E9393) only with all three parts: the timer callback
 * requests the stop and marks every vCPU stopped (cpu->stop + kick) so a vCPU thread cannot
 * run another slice, and a main-loop poll notifier honours the request before
 * icount_start_warp_timer() can warp an idle machine to its next timer deadline.  Under icount
 * the instruction count at each boundary (QMP query-replay icount) is comparable between runs;
 * that comparison is the repeatability check.
 *
 * The header is included by both machines; with Q = 0 nothing is created.
 *
 * Pair snapshots (E9413): with Q > 0 the barrier state (epoch, next boundary, the timer's
 * absolute expiry, Q itself) is a vmstate section `a6700-timebase`.  Its pre_save refuses a
 * save unless QEMU_CLOCK_VIRTUAL is exactly at the last boundary (next_ns - Q): a snapshot of
 * a lockstep pair is valid only at a boundary, and a clock that moved past it (an icount warp
 * in the stop path, E9396 section 8) fails the save instead of being stored.  post_load
 * refuses a stream taken with another quantum.
 */
#ifndef A6700_TIMEBASE_H
#define A6700_TIMEBASE_H

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qom/object.h"
#include "system/runstate.h"
#include "qemu/main-loop.h"
#include "system/cpus.h"
#include "hw/core/cpu.h"
#include "migration/vmstate.h"
#include "system/replay.h"
#include "../misc/a6700-spi0.h"   /* G.1: SPI0 frame counters in the boundary JSON */
#include "../misc/a6700-sio.h"    /* J.2: SIO frame counters in the boundary JSON */

typedef struct A6700Timebase {
    uint64_t quantum_ns;   /* 0 = off */
    uint64_t epoch;
    int64_t next_ns;
    QEMUTimer *timer;
    uint64_t snap_quantum_ns;  /* E9413: quantum_ns as written to / read from a snapshot */
} A6700Timebase;

#include "a6700-tbbarrier.h"   /* P-003b opt-in direct epoch barrier (run-time switch, off) */
#include "a6700-tbctl.h"       /* power-on boundary control channel (run-time switch, off unless set) */
#include "a6700-tbfast.h"      /* boundaries without the main loops and the launcher (run-time switch) */

/* E9413: a lockstep snapshot is valid only with the clock exactly at the last boundary. */
static int a6700_timebase_pre_save(void *opaque)
{
    A6700Timebase *tb = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t last = tb->next_ns - (int64_t)tb->quantum_ns;

    if (now != last || (uint64_t)last != tb->epoch * tb->quantum_ns) {
        error_report("a6700-timebase: refusing the snapshot: virtual clock %" PRId64
                     " ns is not the last boundary %" PRId64 " ns (epoch %" PRIu64
                     ", quantum %" PRIu64 " ns): a save mid-epoch or a warped stop",
                     now, last, tb->epoch, tb->quantum_ns);
        return -EINVAL;
    }
    tb->snap_quantum_ns = tb->quantum_ns;
    return 0;
}

static int a6700_timebase_post_load(void *opaque, int version_id)
{
    A6700Timebase *tb = opaque;

    if (tb->snap_quantum_ns != tb->quantum_ns) {
        error_report("a6700-timebase: refusing the load: the snapshot was taken with "
                     "quantum %" PRIu64 " ns, this machine has %" PRIu64 " ns",
                     tb->snap_quantum_ns, tb->quantum_ns);
        return -EINVAL;
    }
    return 0;
}

static const VMStateDescription vmstate_a6700_timebase = {
    .name = "a6700-timebase",
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = a6700_timebase_pre_save,
    .post_load = a6700_timebase_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT64(snap_quantum_ns, A6700Timebase),
        VMSTATE_UINT64(epoch, A6700Timebase),
        VMSTATE_INT64(next_ns, A6700Timebase),
        VMSTATE_TIMER_PTR(timer, A6700Timebase),
        VMSTATE_END_OF_LIST()
    }
};

/*
 * Honour a pending vmstop request right after the main loop's poll returns, before
 * main_loop_wait() calls icount_start_warp_timer().  Without it, an idle machine under
 * -icount sleep=off warps QEMU_CLOCK_VIRTUAL to its next timer deadline in that very
 * iteration (the vCPUs are already stopped, the run state is still "running"): M1 run
 * m1-t6 showed the AP stopping 0.3..1 ms past the boundary (at its own 60 Hz timer),
 * skew -333333 ns.  vm_stop() here makes runstate_is_running() false, so no warp happens.
 * Calling qemu_clock_enable(false) from the timer callback self-deadlocks; do not.
 */
static void a6700_timebase_poll_done(Notifier *n, void *data)
{
    MainLoopPoll *poll = data;
    RunState r;

    if (poll->state == MAIN_LOOP_POLL_FILL) {
        return;
    }
    if (qemu_vmstop_requested(&r)) {
        bool boundary = a6700_timebase_boundary_pending;

        a6700_timebase_boundary_pending = false;
        if (!a6700_tbbarrier_boundary(r, boundary,
                                      a6700_bar.tb ? ((A6700Timebase *)a6700_bar.tb)->epoch : 0)) {
            vm_stop(r);
        }
    }
}

static Notifier a6700_timebase_poll_notifier = { .notify = a6700_timebase_poll_done };

/*
 * plan U.1.2 (sio-boundary-apply): a device shortens the stop of the current epoch to ns (a min against the
 * next boundary; a file-scope cut, not a field, so the snapshot layout is unchanged).  A cut is a stop inside the
 * epoch, not a boundary: the epoch count, the SPI0 boundary note and the outbox flush are left alone (plan U
 * notes 2).  Ignored without a quantum, at or after the next boundary, or at or before the clock.
 * True when a stop at ns will be made inside this epoch.  Under parallel-time (patch 0021) a cut armed inside an open
 * round fires at the round's end, at most 10 us late: what waits for the stop must not rely on the cut's exact time.
 */
static int64_t a6700_timebase_cut_ns;   /* 0 = no cut pending */

static inline bool a6700_timebase_cut(int64_t ns)
{
    A6700Timebase *tb = a6700_bar.tb;

    if (!tb || !tb->quantum_ns || ns >= tb->next_ns || ns <= qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)) {
        return false;
    }
    if (a6700_timebase_cut_ns && a6700_timebase_cut_ns <= ns) {
        return a6700_timebase_cut_ns == ns;
    }
    a6700_timebase_cut_ns = ns;
    timer_mod(tb->timer, ns);
    return true;
}

/* Stops the VM at this instant: by the slot protocol (a6700-tbfast.h), else by a vmstop request to the main loop. */
static void a6700_timebase_stop(void)
{
    CPUState *cpu;

    if (a6700_fast.running) {
        a6700_fast.stop_pending = true;
    } else {
        qemu_system_vmstop_request_prepare();
        qemu_system_vmstop_request(RUN_STATE_PAUSED);
    }
    CPU_FOREACH(cpu) {
        cpu->stop = true;
        qemu_cpu_kick(cpu);
    }
}

static void a6700_timebase_fire(void *opaque)
{
    A6700Timebase *tb = opaque;

    if (a6700_timebase_cut_ns) {
        /* plan U.1.2: the SIO cut (not a boundary): the timer is re-armed at the boundary, the stop is plain */
        a6700_timebase_cut_ns = 0;
        timer_mod(tb->timer, tb->next_ns);
        a6700_spi0_note_cut();
        a6700_timebase_boundary_pending = false;
        a6700_timebase_stop();
        return;
    }
    a6700_spi0_note_boundary(tb->next_ns);   /* plan P.1: the nominal boundary ns, not the stop overshoot */
    tb->epoch++;
    tb->next_ns += (int64_t)tb->quantum_ns;
    timer_mod(tb->timer, tb->next_ns);
    /*
     * Under -icount this callback runs in the vCPU thread (icount_handle_deadline)
     * or in the main loop, whichever takes the timer lock first.  A deferred vmstop
     * request alone lets the vCPU run another slice before the main loop honours it
     * (M1 run m1-v1: 0.5..400 us overshoot, nonzero AP/CP skew).  Also mark every
     * vCPU stopped now (BQL held), so cpu_can_run() is false when it re-enters.
     */
    a6700_timebase_boundary_pending = !a6700_fast.running;
    a6700_timebase_stop();
}

/* Set by a6700_timebase_start() (also when quantum_ns is 0): the setter below checks it. */
static bool a6700_timebase_started;

/* Call once at the end of machine init; a no-op while quantum_ns is 0. */
static inline void a6700_timebase_start(A6700Timebase *tb, const char *who)
{
    int64_t now;

    a6700_timebase_started = true;
    if (!tb->quantum_ns) {
        return;
    }
    qemu_log_set_lazy();            /* one write per line was 7 % of the AP at boot */
    setvbuf(stderr, NULL, _IOLBF, 4096);    /* models print a line in up to six pieces, each was a write() */
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    tb->next_ns = (now / (int64_t)tb->quantum_ns + 1) * (int64_t)tb->quantum_ns;
    a6700_bar.tb = tb;
    tb->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, a6700_timebase_fire, tb);
    timer_mod(tb->timer, tb->next_ns);
    main_loop_poll_add_notifier(&a6700_timebase_poll_notifier);
    vmstate_register(NULL, 0, &vmstate_a6700_timebase, tb);   /* E9413 pair snapshots */
    error_printf("%s: timebase lockstep on: pause every %" PRIu64 " virtual ns "
                 "(first boundary at %" PRId64 " ns); the harness must `cont`\n",
                 who, tb->quantum_ns, tb->next_ns);
}

/*
 * G.1 (owner decision 2026-12-14, power-on drift guard): timebase-quantum-ns may change between
 * epochs.  A set is accepted only while the VM is paused (the harness's boundary, before its cont).
 * Refused: a set while the VM runs, a set of 0, and a switch of the time base on or off after start
 * (the timer and the pair-snapshot state exist only for a quantum set before start).
 * Accepted after start: the last boundary is kept (next_ns - old quantum) and the next boundary is
 * re-armed at last + new quantum, so the new quantum governs the epoch after the current boundary;
 * epoch and the boundary count are unchanged.  A re-armed boundary not after the clock is refused.
 * pre_save (epoch * quantum == last boundary) then refuses a snapshot after a change: epochs counted
 * under two quanta have no single guest-ns boundary (fail-closed; power-on never saves, its SPI0
 * link already blocks snapshots).
 */
static inline bool a6700_timebase_set_quantum(A6700Timebase *tb, uint64_t val, Error **errp)
{
    int64_t last, now;

    if (runstate_is_running()) {
        error_setg(errp, "timebase-quantum-ns: refused while the VM runs (set it while paused)");
        return false;
    }
    if (a6700_timebase_cut_ns) {
        error_setg(errp, "timebase-quantum-ns: refused while an SIO cut stop is pending (plan U.1.2)");
        return false;
    }
    if (!val) {
        error_setg(errp, "timebase-quantum-ns: 0 (off) is not a settable value");
        return false;
    }
    if (!a6700_timebase_started) {
        tb->quantum_ns = val;
        return true;
    }
    if (!tb->quantum_ns) {
        error_setg(errp, "timebase-quantum-ns: the time base was off at start and cannot be switched on");
        return false;
    }
    last = tb->next_ns - (int64_t)tb->quantum_ns;
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (last + (int64_t)val <= now) {
        error_setg(errp, "timebase-quantum-ns: %" PRIu64 " ns would re-arm the boundary at %" PRId64
                   " ns, not after the clock (%" PRId64 " ns)", val, last + (int64_t)val, now);
        return false;
    }
    tb->quantum_ns = val;
    tb->next_ns = last + (int64_t)val;
    timer_mod(tb->timer, tb->next_ns);
    return true;
}

/*
 * E9880 (run speed): the harness boundary sample in ONE QMP command.  The lockstep harness read
 * query-status, qom-get vclock-ns, query-replay and qom-get cp-link-status at every boundary
 * poll; each QMP command is one monitor-iothread / main-loop round trip of 0.26..0.5 ms on the
 * WSL host, so the four cost about 1.8 ms per poll and machine (notes/e9880/run-speed.md).  The
 * read-only /machine property `timebase-boundary` returns the same four values as one JSON
 * object: "status" is the query-status run state name, "vclock_ns" is vclock-ns, "icount" is the
 * query-replay icount (replay_get_current_icount), "link" is the cp-link-status object verbatim.
 * G.1: "spi0" is {"tx", "rx"}, the SPI0 frames sent and received by this process (a6700-spi0.c),
 * which the launcher's drift guard reads at each boundary.  P.1: with spi0-boundary-apply on, "queued"
 * (received, not yet taken by spi0-apply) and "pending" (scheduled level frames not yet fired) are added.
 * J.2: "sio" is {"tx", "rx"} the same way for the SIO link (a6700-sio.c): XFER/XFER_RESP frames
 * sent and received by this process (the AP is master, Darwin the slave; zero on the CP).
 * U.1: with sio-boundary-apply, "sio" adds "queued" (XFERs held for their stamp) and "applied".
 * plan Y follow-up: "sio" also adds "due" (frames with an event before this clock not yet fired; 0 on the AP).
 * Reading it changes no machine state; it is not part of the snapshot layout (no setter).
 * Takes ownership of link_json.
 */
static inline char *a6700_timebase_boundary_json_x(char *link_json, char *extra_json)
{
    uint64_t spi0_tx, spi0_rx, spi0_queued, spi0_pending, sio_tx, sio_rx, sio_queued, sio_applied;
    char *spi0_extra = NULL, *sio_extra = NULL, *out;

    a6700_spi0_frame_counts(&spi0_tx, &spi0_rx);
    if (a6700_spi0_queue_counts(&spi0_queued, &spi0_pending)) {
        spi0_extra = g_strdup_printf(",\"queued\":%" PRIu64 ",\"pending\":%" PRIu64,
                                     spi0_queued, spi0_pending);
    }
    a6700_sio_frame_counts(&sio_tx, &sio_rx);
    if (a6700_sio_queue_counts(&sio_queued, &sio_applied)) {   /* plan U.1: the stamped link's queue */
        sio_extra = g_strdup_printf(",\"queued\":%" PRIu64 ",\"applied\":%" PRIu64 ",\"due\":%" PRIu64,
                                    sio_queued, sio_applied, a6700_sio_queue_due());
    }
    out = g_strdup_printf("{\"status\":\"%s\",\"vclock_ns\":%" PRId64
                          ",\"icount\":%" PRIu64 ",\"link\":%s,\"spi0\":{\"tx\":%" PRIu64
                          ",\"rx\":%" PRIu64 "%s},\"sio\":{\"tx\":%" PRIu64 ",\"rx\":%" PRIu64 "%s}%s}",
                          RunState_str(runstate_get()),
                          qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                          (uint64_t)replay_get_current_icount(),
                          link_json ? link_json : "null", spi0_tx, spi0_rx,
                          spi0_extra ? spi0_extra : "", sio_tx, sio_rx,
                          sio_extra ? sio_extra : "",
                          extra_json ? extra_json : "");

    g_free(sio_extra);
    g_free(spi0_extra);
    g_free(extra_json);
    g_free(link_json);
    return out;
}

/*
 * plan Q: machine-specific members appended to the object (",\"pcie_mem\":{...}" and so on, leading
 * comma included); takes ownership of extra_json.  The plain form is the same without extra members.
 */
static inline char *a6700_timebase_boundary_json(char *link_json)
{
    return a6700_timebase_boundary_json_x(link_json, NULL);
}

/*
 * Generates the three property accessors and a registration helper for a machine
 * state type that has an `A6700Timebase tb` member.  `pfx` names the functions.
 */
#define A6700_TIMEBASE_DEFINE_PROPS(pfx, StateType)                                  \
A6700_TBBARRIER_DEFINE_PROPS(pfx)                                                    \
A6700_TBCTL_DEFINE_PROPS(pfx)                                                        \
static void pfx##_tb_get_quantum(Object *obj, Visitor *v, const char *name,         \
                                 void *opaque, Error **errp)                         \
{                                                                                    \
    uint64_t val = ((StateType *)obj)->tb.quantum_ns;                                \
    visit_type_uint64(v, name, &val, errp);                                          \
}                                                                                    \
static void pfx##_tb_set_quantum(Object *obj, Visitor *v, const char *name,         \
                                 void *opaque, Error **errp)                         \
{                                                                                    \
    uint64_t val;                                                                    \
    if (!visit_type_uint64(v, name, &val, errp)) {                                   \
        return;                                                                      \
    }                                                                                \
    a6700_timebase_set_quantum(&((StateType *)obj)->tb, val, errp);                  \
}                                                                                    \
static void pfx##_tb_get_epoch(Object *obj, Visitor *v, const char *name,           \
                               void *opaque, Error **errp)                           \
{                                                                                    \
    uint64_t val = ((StateType *)obj)->tb.epoch;                                     \
    visit_type_uint64(v, name, &val, errp);                                          \
}                                                                                    \
static void pfx##_tb_get_vclock(Object *obj, Visitor *v, const char *name,          \
                                void *opaque, Error **errp)                          \
{                                                                                    \
    int64_t val = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);                             \
    visit_type_int(v, name, &val, errp);                                             \
}                                                                                    \
static void pfx##_tb_set_checkpoint(Object *obj, const char *value, Error **errp)    \
{                                                                                    \
    a6700_ckpt_command(obj, value, errp);                                            \
}                                                                                    \
static void pfx##_tb_class_props(ObjectClass *oc)                                    \
{                                                                                    \
    object_class_property_add(oc, "timebase-quantum-ns", "uint64",                   \
                              pfx##_tb_get_quantum, pfx##_tb_set_quantum,            \
                              NULL, NULL);                                           \
    object_class_property_set_description(oc, "timebase-quantum-ns",                 \
        "M1 lockstep time base: pause the VM at every multiple of this many "       \
        "virtual ns until the harness issues cont (default 0: off)");                \
    object_class_property_add(oc, "timebase-epoch", "uint64",                        \
                              pfx##_tb_get_epoch, NULL, NULL, NULL);                 \
    object_class_property_set_description(oc, "timebase-epoch",                      \
        "Read-only: lockstep boundaries reached so far");                            \
    object_class_property_add(oc, "vclock-ns", "int",                                \
                              pfx##_tb_get_vclock, NULL, NULL, NULL);                \
    object_class_property_set_description(oc, "vclock-ns",                           \
        "Read-only: QEMU_CLOCK_VIRTUAL in ns (the AP/CP skew source)");              \
    object_class_property_add_str(oc, "checkpoint", NULL, pfx##_tb_set_checkpoint);  \
    object_class_property_set_description(oc, "checkpoint",                          \
        "[harness] boot checkpoint, set at run time while paused: base (before the " \
        "first cont), save:PATH or load:PATH (a6700-ckpt.c)");                       \
    pfx##_bar_class_props(oc);                                                       \
    pfx##_ctl_class_props(oc);                                                       \
}

#endif /* A6700_TIMEBASE_H */
