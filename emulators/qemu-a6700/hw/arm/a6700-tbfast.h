/*
 * ILCE-6700 lockstep: boundaries without the main loops and without the launcher (default; harness, run time).
 *
 * Why (speed100, 2026-12-30): over the control channel (a6700-tbctl.h) one epoch is about eight passes launcher ->
 * main loop -> vCPU thread -> main loop -> launcher, 0.4 ms on an idle host and 1.4 ms on a busy one, 2250 times per
 * guest second: a quarter to a third of the wall time, and the cores clock down in the pauses.
 *
 * What.  The launcher maps one shared file into the three machines (`F <path> <index>` on the control channel).  From
 * then on each machine's vCPU thread stops and goes on by itself: at a boundary (or an SIO cut) it does what vm_stop()
 * does for the guest (run state, vm_state_notify), publishes its counters in its slot and waits there, with the BQL
 * free, for the next request: run, sample, spi0-apply, quantum.  A thread of the Darwin process, the conductor
 * (`B ...`), issues the requests: the epoch sequence, the drains and the quantum rule of tools/research/a6700.py
 * lockstep(), one to one.  It goes back to the launcher when guest time reaches the launcher's next event (a key, the
 * budget, the checkpoint), after a slice of host time, at a change of the phase, and on every fault, with the state
 * the launcher needs to go on by itself.
 *
 * Guest view: the same functions at the same virtual times in the same order; a stop skips only what no guest sees
 * (the QMP events, the drain and flush of the block layer: all storage of these machines is synchronous).  A run with
 * the launcher's --boundary-channel ctl is the check: icounts, logs, state dumps and pictures are equal.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef A6700_TBFAST_H
#define A6700_TBFAST_H

#include <sys/mman.h>
#ifdef __APPLE__
#include <os/os_sync_wait_on_address.h>
#include <pthread/qos.h>
#else
#include <linux/futex.h>
#include <sys/syscall.h>
#endif
#include "qemu/a6700-ckpt-hooks.h"

enum { FAST_AP, FAST_CP, FAST_DW, FAST_N };
enum { FAST_RUN = 1, FAST_SAMPLE, FAST_APPLY, FAST_QUANTUM };
enum { FAST_WR_TX, FAST_WR_RX, FAST_RD, FAST_REV_TX, FAST_REV_RX, FAST_REV_RD, FAST_MEM_N };

typedef struct A6700FastSlot {
    uint32_t req QEMU_ALIGNED(128);         /* conductor: a new number is a new request */
    uint32_t op;
    uint64_t arg;
    uint32_t req_waits;                     /* the machine sleeps on req */
    uint32_t done QEMU_ALIGNED(128);        /* machine: the request with this number is finished */
    uint32_t done_waits;
    int32_t pid;
    char err[160];                          /* the request failed */
    uint64_t epoch;
    int64_t vclock;
    uint64_t spi_tx, spi_rx, spi_queued;
    uint64_t sio_tx, sio_rx, sio_queued, sio_applied, sio_due;
    uint64_t mem[FAST_MEM_N], rev_pending;
    int32_t prsnt, supply_cut;
} A6700FastSlot;

A6700_STATE_END        /* belongs to the process, not to a boot checkpoint */
static struct {
    A6700FastSlot *slots, *me;
    Object *machine;
    bool on;            /* the vCPU thread serves the slot */
    bool running;       /* a RUN is under way */
    bool stop_pending;  /* the time base asked for the stop */
    bool raised;
    uint32_t seen;
} a6700_fast;
static bool (*a6700_fast_supply_cut)(void) __attribute__((unused));     /* Darwin */
A6700_STATE_BEGIN

/* A thread that runs the machine: the host's fast cores, before background work. */
static void fast_priority(void)
{
#ifdef __APPLE__
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INITIATED, 0);
#endif
}

/* ------------------------------------------------------------------ waiting on a shared word */

#define FAST_SPIN 6000          /* about 20 us before the thread sleeps */

static inline void fast_wait(uint32_t *word, uint32_t *waits, uint32_t old, int64_t max_ns)
{
    for (int i = 0; i < FAST_SPIN; i++) {
        if (qatomic_load_acquire(word) != old) {
            return;
        }
        cpu_relax();
    }
    qatomic_set_mb(waits, 1);
    if (qatomic_load_acquire(word) == old) {
#ifdef __APPLE__
        os_sync_wait_on_address_with_timeout(word, old, 4, OS_SYNC_WAIT_ON_ADDRESS_SHARED, OS_CLOCK_MACH_ABSOLUTE_TIME,
                                             max_ns);
#else
        struct timespec ts = { max_ns / 1000000000, max_ns % 1000000000 };
        syscall(SYS_futex, word, FUTEX_WAIT, old, &ts, NULL, 0);
#endif
    }
    qatomic_set(waits, 0);
}

static inline void fast_wake(uint32_t *word)
{
#ifdef __APPLE__
    os_sync_wake_by_address_all(word, 4, OS_SYNC_WAKE_BY_ADDRESS_SHARED);
#else
    syscall(SYS_futex, word, FUTEX_WAKE, INT_MAX, NULL, NULL, 0);
#endif
}

static inline void fast_post(uint32_t *word, uint32_t *waits, uint32_t value)
{
    qatomic_set_mb(word, value);
    if (qatomic_read(waits)) {
        fast_wake(word);
    }
}

/* ------------------------------------------------------------------ the machine's side (vCPU thread) */

static void fast_publish(A6700FastSlot *m)
{
    uint64_t pending;

    m->epoch = ((A6700Timebase *)a6700_bar.tb)->epoch;
    m->vclock = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    a6700_spi0_frame_counts(&m->spi_tx, &m->spi_rx);
    a6700_spi0_queue_counts(&m->spi_queued, &pending);
    a6700_sio_frame_counts(&m->sio_tx, &m->sio_rx);
    a6700_sio_queue_counts(&m->sio_queued, &m->sio_applied);
    m->sio_due = a6700_sio_queue_due();
    a6700_spi0_mem_counts(m->mem, &m->rev_pending, &m->prsnt);
    m->supply_cut = a6700_fast_supply_cut && a6700_fast_supply_cut();
}

static inline bool a6700_timebase_set_quantum(A6700Timebase *tb, uint64_t val, Error **errp);

/* What do_vm_stop() and vm_start() do for the guest; the vCPUs are parked already. */
static void fast_stop(void)
{
    CPUState *cpu;

    CPU_FOREACH(cpu) {
        cpu_exit(cpu);                      /* as pause_all_vcpus(): the flags are in the boot checkpoint */
    }
    a6700_bar.in_transition = true;         /* no P line: the slot tells the conductor */
    runstate_set(RUN_STATE_PAUSED);
    cpu_disable_ticks();
    vm_state_notify(false, RUN_STATE_PAUSED);
    a6700_bar.in_transition = false;
}

/*
 * Called by the round-robin thread (BQL held) when every vCPU is stopped.  True: the machine runs again.
 * current_cpu is NULL meanwhile, as in the main loop that does this work otherwise: an interrupt raised here has no
 * waking vCPU.
 */
static bool a6700_fast_parked(void)
{
    CPUState *self = current_cpu, *cpu;
    A6700FastSlot *m = a6700_fast.me;
    bool resumed = false;

    if (!a6700_fast.on) {
        return false;
    }
    if (!a6700_fast.raised) {
        a6700_fast.raised = true;
        fast_priority();
    }
    current_cpu = NULL;
    m->err[0] = '\0';
    if (a6700_fast.running) {
        a6700_fast.running = false;
        if (a6700_fast.stop_pending) {
            fast_stop();
        } else {                            /* somebody else stopped the VM: the launcher has to look */
            g_strlcpy(m->err, "stopped by something else than the time base", sizeof(m->err));
            a6700_fast.on = false;
        }
        a6700_fast.stop_pending = false;
        fast_publish(m);
        fast_post(&m->done, &m->done_waits, a6700_fast.seen);
    }
    while (a6700_fast.on && !resumed) {
        Error *err = NULL;

        bql_unlock();
        fast_wait(&m->req, &m->req_waits, a6700_fast.seen, 20000000);
        bql_lock();
        CPU_FOREACH(cpu) {
            if (!cpu_work_list_empty(cpu)) {
                current_cpu = cpu;
                qemu_process_cpu_events_common(cpu);
                current_cpu = NULL;
            }
        }
        if (!a6700_fast.on || qatomic_load_acquire(&m->req) == a6700_fast.seen) {
            continue;
        }
        a6700_fast.seen = m->req;
        switch (m->op) {
        case FAST_RUN:
            a6700_fast.running = true;
            a6700_bar_resume();
            resumed = true;
            continue;                       /* done is posted at the stop */
        case FAST_APPLY:
            object_property_set_bool(a6700_fast.machine, "spi0-apply", true, &err);
            break;
        case FAST_QUANTUM:
            a6700_timebase_set_quantum(a6700_bar.tb, m->arg, &err);
            break;
        }
        if (err) {
            g_strlcpy(m->err, error_get_pretty(err), sizeof(m->err));
            error_free(err);
        }
        fast_publish(m);
        fast_post(&m->done, &m->done_waits, a6700_fast.seen);
    }
    current_cpu = self;
    return resumed;
}

/* `F <path> <index>`: maps the slots (first time) and hands the paused machine to them.  NULL or why not. */
static const char *a6700_fast_enter(Object *machine, const char *spec)
{
    g_auto(GStrv) tok = g_strsplit(spec, " ", 2);
    unsigned long i = tok[0] && tok[1] ? strtoul(tok[1], NULL, 10) : FAST_N;

    if (i >= FAST_N) {
        return "expected F <path> <index>";
    }
    if (runstate_is_running() || a6700_fast.on) {
        return "the machine is not paused on the control channel";
    }
    if (!a6700_fast.slots) {
        int fd = open(tok[0], O_RDWR);
        void *p = fd < 0 ? MAP_FAILED : mmap(NULL, sizeof(A6700FastSlot) * FAST_N, PROT_READ | PROT_WRITE, MAP_SHARED,
                                             fd, 0);
        if (fd >= 0) {
            close(fd);
        }
        if (p == MAP_FAILED) {
            return "the shared file cannot be mapped";
        }
        a6700_fast.slots = p;
        a6700_fast.me = a6700_fast.slots + i;
        a6700_fast.machine = machine;
        a6700_ckpt_hooks.rr_parked = a6700_fast_parked;
    }
    a6700_fast.me->pid = getpid();
    a6700_fast.seen = a6700_fast.me->req;
    fast_publish(a6700_fast.me);
    a6700_fast.on = true;
    qemu_cond_broadcast(first_cpu->halt_cond);
    return NULL;
}

/* `L`: the paused machine goes back to the main loop (its next cont comes over the control channel). */
static void a6700_fast_leave(void)
{
    if (a6700_fast.on) {
        a6700_fast.on = false;
        fast_wake(&a6700_fast.me->req);
        qemu_log_sync();
    }
}

/* ------------------------------------------------------------------ the conductor (a thread of the Darwin process) */

/* The constants of tools/research/a6700.py with the same names. */
#define Q_MAX_NS            20000000
#define Q_SPI_NS            1000
#define Q_SIO_NS            250000
#define Q_CP_LINK_NS        500000
#define CP_CUT_LATE_NS      10000
#define CP_LINK_RECENT_NS   50000000
#define CP_LINE_TICK_NS     33333333
#define CP_LINE_MARGIN_NS   10000
#define SIO_RECENT_NS       5000000
#define FAST_STALL_NS       (120 * 1000000000LL)
#define FAST_DRAIN_NS       (10 * 1000000000LL)
#define FAST_LATE_N         16      /* quanta, 100 ms slots a reply can name */

enum { FAST_T_AP, FAST_T_CP, FAST_T_DW, FAST_T_PCIE, FAST_T_SIO, FAST_T_SPI0, FAST_T_CUT, FAST_T_N };

typedef struct A6700Conductor {
    /* from the launcher */
    int64_t until_ns, max_ns, max_epochs, quantum, last_sio, cp_frame, dw_epoch0, dw_ns0, dw_last;
    int64_t staggered, sio_cuts;
    uint64_t last_spi[FAST_N][2], last_sio_ap[2], last_mem[2][FAST_MEM_N];
    /* results */
    const char *reason;         /* NULL: go on */
    char detail[320];
    int64_t boundaries, applies, applies_max, skew_max, time[FAST_T_N], drain_max[3];
    int64_t cls_epochs[4], cls_ns[4], cls_guest[4], t_last, ap_last;
    int64_t slot_no[FAST_LATE_N], slot_ns[FAST_LATE_N], q_no[FAST_LATE_N], q_n[FAST_LATE_N];
    char hist[640];
    A6700FastSlot *m;
} A6700Conductor;

A6700_STATE_END
static A6700Conductor a6700_conductor;      /* one batch at a time: the launcher waits for the reply */
A6700_STATE_BEGIN

static int64_t fast_now(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_REALTIME);
}

static bool cond_fail(A6700Conductor *c, const char *reason, const char *fmt, ...) G_GNUC_PRINTF(3, 4);
static bool cond_fail(A6700Conductor *c, const char *reason, const char *fmt, ...)
{
    va_list ap;

    c->reason = reason;
    va_start(ap, fmt);
    g_vsnprintf(c->detail, sizeof(c->detail), fmt, ap);
    va_end(ap);
    return false;
}

static const char *const fast_name[FAST_N] = { "ap", "cp", "dw" };

static void cond_send(A6700Conductor *c, int who, uint32_t op, uint64_t arg)
{
    A6700FastSlot *m = &c->m[who];

    m->op = op;
    m->arg = arg;
    fast_post(&m->req, &m->req_waits, m->req + 1);
}

static bool cond_wait(A6700Conductor *c, int who)
{
    A6700FastSlot *m = &c->m[who];
    int64_t t0 = fast_now();
    uint32_t done;

    while ((done = qatomic_load_acquire(&m->done)) != m->req) {
        fast_wait(&m->done, &m->done_waits, done, 50000000);
        if (qatomic_load_acquire(&m->done) == m->req) {
            break;
        }
        if (kill(m->pid, 0) && errno == ESRCH) {
            return cond_fail(c, "machine", "%s exited before its next boundary", fast_name[who]);
        }
        if (fast_now() - t0 > FAST_STALL_NS) {
            return cond_fail(c, "machine", "%s: no timebase STOP within 120 s (stall)", fast_name[who]);
        }
    }
    if (m->op == FAST_RUN) {
        c->time[FAST_T_AP + who] += fast_now() - t0;
    }
    if (m->err[0]) {
        return cond_fail(c, "machine", "%s: %s", fast_name[who], m->err);
    }
    return true;
}

static bool cond_do(A6700Conductor *c, int who, uint32_t op, uint64_t arg)
{
    cond_send(c, who, op, arg);
    return cond_wait(c, who);
}

/* One drain: ready() says whether the counters agree; step() reads or applies once. */
static bool cond_drain(A6700Conductor *c, int link, bool (*ready)(A6700Conductor *, int), int arg,
                       bool (*step)(A6700Conductor *), const char *what)
{
    int64_t t0 = fast_now(), spent;

    while (!ready(c, arg)) {
        if (fast_now() - t0 > FAST_DRAIN_NS) {
            return cond_fail(c, "link-drain-timeout", "%s within 10 s host time (after boundary %" PRIu64 ")", what,
                             c->m[FAST_AP].epoch);
        }
        if (!step(c)) {
            return false;
        }
    }
    spent = fast_now() - t0;
    c->time[FAST_T_PCIE + link] += spent;
    c->drain_max[link] = MAX(c->drain_max[link], spent);
    return true;
}

/* arg: 0 = received, 1 = drained (nothing due), 2 = drained and answered */
static bool sio_ready(A6700Conductor *c, int arg)
{
    A6700FastSlot *dw = &c->m[FAST_DW];

    return c->m[FAST_AP].sio_tx + c->m[FAST_CP].sio_tx == dw->sio_rx && (!arg || !dw->sio_due) &&
           (arg < 2 || dw->sio_tx == dw->sio_rx);
}

static bool sio_step(A6700Conductor *c)
{
    return cond_do(c, FAST_DW, FAST_SAMPLE, 0);
}

static bool fwd_ready(A6700Conductor *c, int arg)
{
    A6700FastSlot *ap = &c->m[FAST_AP], *cp = &c->m[FAST_CP];

    return ap->mem[FAST_WR_TX] == cp->mem[FAST_WR_RX] && cp->mem[FAST_REV_TX] == ap->mem[FAST_REV_RX];
}

static bool fwd_step(A6700Conductor *c)
{
    return cond_do(c, FAST_CP, FAST_SAMPLE, 0) && cond_do(c, FAST_AP, FAST_SAMPLE, 0);
}

static bool rev_ready(A6700Conductor *c, int arg)
{
    A6700FastSlot *ap = &c->m[FAST_AP];

    return !ap->rev_pending && c->m[FAST_CP].mem[FAST_REV_TX] == ap->mem[FAST_REV_RX];
}

static bool rev_step(A6700Conductor *c)
{
    bool here = c->m[FAST_CP].mem[FAST_REV_TX] == c->m[FAST_AP].mem[FAST_REV_RX];

    return cond_do(c, FAST_AP, here ? FAST_APPLY : FAST_SAMPLE, 0);
}

static bool spi0_ready(A6700Conductor *c, int arg)
{
    A6700FastSlot *ap = &c->m[FAST_AP], *cp = &c->m[FAST_CP];

    return !ap->spi_queued && !cp->spi_queued && ap->spi_tx == cp->spi_rx && cp->spi_tx == ap->spi_rx;
}

static bool spi0_step(A6700Conductor *c)
{
    bool ap = c->m[FAST_AP].spi_queued, cp = c->m[FAST_CP].spi_queued;

    c->applies += ap || cp;
    cond_send(c, FAST_AP, ap ? FAST_APPLY : FAST_SAMPLE, 0);
    cond_send(c, FAST_CP, cp ? FAST_APPLY : FAST_SAMPLE, 0);
    if (!cond_wait(c, FAST_AP) || !cond_wait(c, FAST_CP)) {
        return false;
    }
    /* an apply can send: the other end's counters are read after it */
    return (!cp || cond_do(c, FAST_AP, FAST_SAMPLE, 0)) && (!ap || cond_do(c, FAST_CP, FAST_SAMPLE, 0));
}

/* sio_follow(): Darwin runs to the SIO cut a master stopped at. */
static bool cond_follow(A6700Conductor *c, int who)
{
    A6700FastSlot *m = &c->m[who], *dw = &c->m[FAST_DW];
    int64_t t0 = fast_now(), em, ed, vm, vd, low;

    if (!cond_drain(c, 1, sio_ready, 0, sio_step, "SIO frames not received by Darwin at an SIO cut") ||
        !cond_do(c, FAST_DW, FAST_RUN, 0)) {
        return false;
    }
    if (c->dw_last >= 0 && (int64_t)dw->epoch - c->dw_epoch0 == (int64_t)m->epoch &&
        dw->vclock - c->dw_last < A6700_SIO_SETTLE_NS + 32 && m->vclock - (dw->vclock - c->dw_ns0) > 32 &&
        (who != FAST_CP || dw->sio_tx != dw->sio_rx) && !cond_do(c, FAST_DW, FAST_RUN, 0)) {
        return false;
    }
    if (!cond_drain(c, 1, sio_ready, who == FAST_CP ? 2 : 1, sio_step, "Darwin holds SIO frame events after an SIO cut")) {
        return false;
    }
    em = m->epoch;
    ed = dw->epoch - c->dw_epoch0;
    vm = m->vclock;
    vd = dw->vclock - c->dw_ns0;
    c->time[FAST_T_CUT] += fast_now() - t0;
    c->sio_cuts++;
    if (who == FAST_CP) {
        c->cp_frame = vm;
        if (ed == em + 1 && vd - vm > -2 && vd - vm < A6700_SIO_SETTLE_NS + 32) {
            return true;
        }
        vd -= A6700_SIO_SETTLE_NS;
        if (vm - vd > -2 && vm - vd <= CP_CUT_LATE_NS) {
            vm = vd;
        }
    }
    low = MIN(vm, vd);
    if (em != ed || vm - low >= 2 || vd - low >= 32) {
        return cond_fail(c, "skew", "at an SIO cut: %s epoch %" PRId64 " vclock %" PRId64 ", dw epoch %" PRId64
                         " vclock %" PRId64, fast_name[who], em, vm, ed, vd);
    }
    return true;
}

/* cp_sio_cuts() after a run of the CP that began in epoch start */
static bool cond_cp_cuts(A6700Conductor *c, uint64_t start)
{
    while (c->m[FAST_CP].epoch == start) {
        if (!cond_follow(c, FAST_CP) || !cond_do(c, FAST_CP, FAST_RUN, 0)) {
            return false;
        }
    }
    return true;
}

static bool cond_epoch(A6700Conductor *c)
{
    A6700FastSlot *ap = &c->m[FAST_AP], *cp = &c->m[FAST_CP], *dw = &c->m[FAST_DW];
    uint64_t start = ap->epoch, cp_start = cp->epoch;
    int64_t target, low, v[FAST_N];
    int i;

    /* ap_epoch(): the AP alone, or beside the CP before PRSNT */
    cond_send(c, FAST_AP, FAST_RUN, 0);
    if (!c->staggered) {
        cond_send(c, FAST_CP, FAST_RUN, 0);
    }
    for (;;) {
        if (!cond_wait(c, FAST_AP)) {
            return false;
        }
        if (ap->epoch != start) {
            break;
        }
        if (!cond_follow(c, FAST_AP)) {
            return false;
        }
        cond_send(c, FAST_AP, FAST_RUN, 0);
    }
    if (!c->staggered) {
        if (!cond_wait(c, FAST_CP) || !cond_cp_cuts(c, cp_start)) {
            return false;
        }
    } else if (!cond_drain(c, 0, fwd_ready, 0, fwd_step, "AP posted writes not drained at the CP") ||
               !cond_do(c, FAST_CP, FAST_RUN, 0) || !cond_cp_cuts(c, cp_start) ||
               !cond_drain(c, 0, rev_ready, 0, rev_step, "CP reverse posted writes not applied at the AP")) {
        return false;
    }
    /* darwin_boundary() */
    target = cp->epoch + c->dw_epoch0;
    if (!cond_drain(c, 1, sio_ready, 0, sio_step, "SIO frames not received by Darwin at a boundary")) {
        return false;
    }
    for (i = 0; i < 2 && (int64_t)dw->epoch < target; i++) {
        if (!cond_do(c, FAST_DW, FAST_RUN, 0)) {
            return false;
        }
    }
    /* read_stops() and the drift guard */
    cond_send(c, FAST_AP, FAST_SAMPLE, 0);
    cond_send(c, FAST_CP, FAST_SAMPLE, 0);
    if (!cond_wait(c, FAST_AP) || !cond_wait(c, FAST_CP)) {
        return false;
    }
    v[FAST_AP] = ap->vclock;
    v[FAST_CP] = cp->vclock;
    v[FAST_DW] = dw->vclock - c->dw_ns0;
    low = MIN(MIN(v[0], v[1]), v[2]);
    c->skew_max = MAX(c->skew_max, MAX(MAX(v[0], v[1]), v[2]) - low);
    if (ap->epoch != cp->epoch || (int64_t)dw->epoch != target || v[FAST_AP] - low >= 2 || v[FAST_CP] - low >= 2 ||
        v[FAST_DW] - low >= 32) {
        return cond_fail(c, "skew", "at a boundary: epochs ap %" PRIu64 " cp %" PRIu64 " dw %" PRIu64 "-%" PRId64
                         ", vclocks ap %" PRId64 " cp %" PRId64 " dw %" PRId64, ap->epoch, cp->epoch, dw->epoch,
                         c->dw_epoch0, v[FAST_AP], v[FAST_CP], v[FAST_DW]);
    }
    c->dw_last = dw->vclock;
    i = c->applies;
    if (!cond_drain(c, 2, spi0_ready, 0, spi0_step, "SPI0 link not drained")) {
        return false;
    }
    c->applies_max = MAX(c->applies_max, c->applies - i);
    return cond_drain(c, 1, sio_ready, 1, sio_step, "SIO link not drained at a boundary");
}

/* HostTime.boundary() and epochs_by_quantum */
static void cond_account(A6700Conductor *c)
{
    int64_t now = fast_now(), ap = c->m[FAST_AP].vclock, slot = MAX(c->ap_last, 0) / 100000000;
    int k = c->quantum <= 1000 ? 0 : c->quantum <= 250000 ? 1 : c->quantum <= 1000000 ? 2 : 3, i;

    c->boundaries++;
    c->cls_epochs[k]++;
    c->cls_ns[k] += now - c->t_last;
    c->cls_guest[k] += ap - c->ap_last;
    for (i = 0; i < FAST_LATE_N - 1 && c->slot_no[i] >= 0 && c->slot_no[i] != slot; i++) {
    }
    c->slot_no[i] = slot;
    c->slot_ns[i] += now - c->t_last;
    for (i = 0; i < FAST_LATE_N - 1 && c->q_no[i] >= 0 && c->q_no[i] != c->quantum; i++) {
    }
    c->q_no[i] = c->quantum;
    c->q_n[i]++;
    c->t_last = now;
    c->ap_last = ap;
}

/* A quantum or a 100 ms slot that the reply cannot name any more ends the batch. */
static bool cond_full(A6700Conductor *c)
{
    return c->slot_no[FAST_LATE_N - 2] >= 0 || c->q_no[FAST_LATE_N - 2] >= 0;
}

/* The adaptive quantum after a boundary: sio_quantum_ns() and line_quantum_ns(). */
static bool cond_quantum(A6700Conductor *c)
{
    A6700FastSlot *ap = &c->m[FAST_AP], *cp = &c->m[FAST_CP];
    bool spi = false, mem = false, sio = ap->sio_tx != c->last_sio_ap[0] || ap->sio_rx != c->last_sio_ap[1];
    int64_t nxt, left;
    int i;

    for (i = 0; i < FAST_N; i++) {
        spi |= c->last_spi[i][0] != c->m[i].spi_tx || c->last_spi[i][1] != c->m[i].spi_rx;
        c->last_spi[i][0] = c->m[i].spi_tx;
        c->last_spi[i][1] = c->m[i].spi_rx;
    }
    for (i = 0; i < 2; i++) {
        mem |= memcmp(c->last_mem[i], c->m[i].mem, sizeof(c->last_mem[i])) != 0;
        memcpy(c->last_mem[i], c->m[i].mem, sizeof(c->last_mem[i]));
    }
    c->last_sio_ap[0] = ap->sio_tx;
    c->last_sio_ap[1] = ap->sio_rx;
    if (sio) {
        c->last_sio = ap->vclock;
    }
    nxt = spi ? Q_SPI_NS :
          (c->last_sio >= 0 && ap->vclock - c->last_sio <= SIO_RECENT_NS) || mem ? Q_SIO_NS :
          MIN(2 * c->quantum, Q_MAX_NS);
    if (c->cp_frame >= 0 && cp->vclock - c->cp_frame <= CP_LINK_RECENT_NS) {
        nxt = MIN(nxt, Q_CP_LINK_NS);
        left = c->cp_frame + CP_LINE_TICK_NS - CP_LINE_MARGIN_NS - cp->vclock;
        if (left > 0 && left < nxt) {
            nxt = MAX(left, Q_SPI_NS);
        }
    }
    if (nxt != c->quantum) {
        c->quantum = nxt;
        for (i = 0; i < FAST_N; i++) {
            cond_send(c, i, FAST_QUANTUM, nxt);
        }
        for (i = 0; i < FAST_N; i++) {
            if (!cond_wait(c, i)) {
                return false;
            }
        }
    }
    return true;
}

static void cond_reply_bh(void *opaque)
{
    GString *line = opaque;

    a6700_tbctl_write(line->str);
    g_string_free(line, true);
}

static void cond_pairs(GString *s, const char *name, const int64_t *no, const int64_t *n)
{
    g_string_append_printf(s, ",\"%s\":[", name);
    for (int i = 0; i < FAST_LATE_N && no[i] >= 0; i++) {
        g_string_append_printf(s, "%s[%" PRId64 ",%" PRId64 "]", i ? "," : "", no[i], n[i]);
    }
    g_string_append_c(s, ']');
}

static void cond_list(GString *s, const char *name, const int64_t *v, int n)
{
    g_string_append_printf(s, ",\"%s\":[", name);
    for (int i = 0; i < n; i++) {
        g_string_append_printf(s, "%s%" PRId64, i ? "," : "", v[i]);
    }
    g_string_append_c(s, ']');
}

static void *cond_thread(void *opaque)
{
    A6700Conductor *c = opaque;
    int64_t t0 = fast_now(), base = c->boundaries;
    GString *s;
    int i;

    fast_priority();
    c->t_last = t0;
    c->ap_last = c->m[FAST_AP].vclock;
    for (;;) {
        if (!cond_epoch(c)) {
            break;
        }
        cond_account(c);
        if (!c->staggered && c->m[FAST_CP].prsnt == 1) {
            c->reason = "prsnt";
        } else if (c->m[FAST_DW].supply_cut || c->m[FAST_AP].vclock >= c->until_ns ||
                   c->boundaries - base >= c->max_epochs || c->t_last - t0 >= c->max_ns || cond_full(c)) {
            c->reason = "batch";
        }
        if (c->reason || !cond_quantum(c)) {    /* the launcher does the rest of this boundary, the quantum included */
            break;
        }
    }
    s = g_string_new("R {");
    g_string_append_printf(s, "\"reason\":\"%s\",\"detail\":\"%s\",\"quantum\":%" PRId64 ",\"last_sio\":%" PRId64
                           ",\"cp_frame\":%" PRId64 ",\"dw_last\":%" PRId64 ",\"sio_cuts\":%" PRId64
                           ",\"applies\":%" PRId64 ",\"applies_max\":%" PRId64 ",\"skew_max\":%" PRId64
                           ",\"boundaries\":%" PRId64, c->reason, c->detail, c->quantum, c->last_sio, c->cp_frame,
                           c->dw_last, c->sio_cuts, c->applies, c->applies_max, c->skew_max, c->boundaries);
    cond_list(s, "time", c->time, FAST_T_N);
    cond_list(s, "drain_max", c->drain_max, 3);
    cond_list(s, "cls_epochs", c->cls_epochs, 4);
    cond_list(s, "cls_ns", c->cls_ns, 4);
    cond_list(s, "cls_guest", c->cls_guest, 4);
    cond_pairs(s, "slots", c->slot_no, c->slot_ns);
    cond_pairs(s, "quanta", c->q_no, c->q_n);
    for (i = 0; i < FAST_N; i++) {
        g_string_append_printf(s, ",\"last_%s\":[%" PRIu64 ",%" PRIu64 "]", fast_name[i], c->last_spi[i][0],
                               c->last_spi[i][1]);
    }
    cond_list(s, "last_sio_ap", (int64_t *)c->last_sio_ap, 2);
    cond_list(s, "last_mem", (int64_t *)c->last_mem, 2 * FAST_MEM_N);
    g_string_append(s, "}\n");
    aio_bh_schedule_oneshot(iohandler_get_aio_context(), cond_reply_bh, s);
    return NULL;
}

/* `B <numbers>`: until_ns max_host_ns max_epochs quantum last_sio cp_frame dw_epoch0 dw_ns0 dw_last staggered, then the
 * counters of the last quantum decision: spi0 ap cp dw (tx rx), sio ap (tx rx), mem ap, cp (six each). */
static const char *a6700_fast_batch(const char *spec)
{
    A6700Conductor *c = &a6700_conductor;
    int64_t *head[] = { &c->until_ns, &c->max_ns, &c->max_epochs, &c->quantum, &c->last_sio, &c->cp_frame,
                        &c->dw_epoch0, &c->dw_ns0, &c->dw_last, &c->staggered };
    uint64_t tail[2 * FAST_N + 2 + 2 * FAST_MEM_N];
    const char *p = spec;
    QemuThread thread;
    unsigned i;

    if (!a6700_fast.slots) {
        return "no shared file (F first)";
    }
    memset(c, 0, sizeof(*c));
    for (i = 0; i < ARRAY_SIZE(head) + ARRAY_SIZE(tail); i++) {
        int64_t v;

        if (qemu_strtoi64(p, &p, 10, &v)) {
            return "bad batch request";
        }
        if (i < ARRAY_SIZE(head)) {
            *head[i] = v;
        } else {
            tail[i - ARRAY_SIZE(head)] = v;
        }
    }
    memcpy(c->last_spi, tail, sizeof(c->last_spi));
    memcpy(c->last_sio_ap, tail + 2 * FAST_N, sizeof(c->last_sio_ap));
    memcpy(c->last_mem, tail + 2 * FAST_N + 2, sizeof(c->last_mem));
    c->m = a6700_fast.slots;
    for (i = 0; i < FAST_LATE_N; i++) {
        c->slot_no[i] = c->q_no[i] = -1;
    }
    qemu_thread_create(&thread, "conductor", cond_thread, c, QEMU_THREAD_DETACHED);
    return NULL;
}

#endif /* A6700_TBFAST_H */
