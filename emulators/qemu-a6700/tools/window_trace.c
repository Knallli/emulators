/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * window_trace: log-only QEMU TCG plugin for the sony-a6700 machines ("record a window once, query it
 * offline", research review 2026-12-09 recommendation 1, F-107). It records one run window into compact
 * binary tables that tools/native/a6700-trace and tools.research.a6700_trace query offline:
 *
 *   cov.bin    every translated block executed: vaddr, size, instructions, exec count, first/last icount
 *   edges.bin  observed indirect branches (blx/bx rM, mov pc, ldr pc, tbb/tbh; AArch64 blr/br):
 *              site -> target, count, first icount (vtable calls resolved by observation)
 *   lastw.bin  last-writer table of a RAM range (default CP DRAM 0x0..0x10000000): per 4-byte word the
 *              last store (pc, value, size, icount), the first store (pc, icount) and the store count
 *   rbw.bin    words of that range read before any store in the window (first reader pc, icount, count)
 *   mmio.bin   per I/O address (accesses QEMU routes to a device): read/write counts, first/last pc,
 *              last read/written value, device name index (meta.json "devices")
 *   irq.bin    interrupt entries (discontinuity callback), GICv2 acknowledges (GICC_IAR reads),
 *              EOIs (GICC_EOIR writes) and GICD_ISENABLER/ICENABLER writes, one record per event
 *   watch.bin  every access to the watch= ranges: pc, value, size, store flag, icount
 *   insn.bin   optional bounded instruction trace (insn=): registers before and memory effects per
 *              instruction, for the backward slicer of tools/native/a6700-trace (`slice`)
 *   meta.json  arguments, totals, record counts, drops, device names
 *
 * Pure observation (E9211): the plugin never writes guest memory or registers, never calls run control,
 * never sleeps and does not change the instruction count QEMU uses for -icount. A run with this plugin
 * and without gdb is observer-free. KEEP IT LOG-ONLY: adding any write, register update or run-control
 * call would break the rung identity and the observer-free status of every run that loads it.
 *
 * Plugin arguments (-plugin FILE,key=value,...):
 *   out=DIR            output directory (required; created if missing)
 *   side=cp|ap         decoding of indirect branches (cp: A32/T32, ap: A64) and the meta label (default cp)
 *   cov=on|off         coverage table (default on)
 *   edges=on|off       indirect edges (default on)
 *   mem=on|off         memory callbacks (lastw, rbw, mmio, gic, watch; default on)
 *   lastw=LO-HI|off    last-writer range, hex guest virtual addresses (default 0-10000000 for cp, off for ap)
 *   lastw_phys=LO-HI   like lastw=, but the range is a PHYSICAL address range and the table is keyed by
 *                      the physical RAM address of each access (qemu_plugin_hwaddr_phys_addr). This is
 *                      the way to cover AP kernel and av-cam.bin stores (side=ap, F-204), whose virtual
 *                      addresses are far too sparse for the shadow pages. lastw.bin / rbw.bin "addr"
 *                      is then a physical address; meta.json lastw.phys says so. Mutually exclusive
 *                      with lastw=
 *   writers=on|off     also write writers.bin: per lastw word up to 8 distinct writers (pc, size, byte
 *                      offset, count, first/last icount, last value), so the writers of the two halves
 *                      of one word and of byte fields are told apart without a watch range (F-208,
 *                      F-198). Default off; lastw.bin is unchanged. writers_cap=N words (default 2000000)
 *   lastw_max_mb=N     shadow memory cap; pages beyond it are counted in meta "lastw_pages_dropped"
 *                      (default 2048)
 *   rbw=on|off         read-before-write table (default on; needs lastw)
 *   gicc=ADDR          GICv2 CPU interface base: IAR (+0xC) reads and EOIR (+0x10) writes are IRQ events
 *   gicd=ADDR          GICv2 distributor base: ISENABLERn (+0x100) / ICENABLERn (+0x180) writes
 *   watch=[cp:|ap:]ADDR+LEN:r|w|rw   watch range (repeatable, at most 16)
 *   watch_cap=N        records per watch range (default 1000000; more are counted as dropped)
 *   irq_cap=N          IRQ event records (default 4000000)
 *   insn=LO-HI         instruction trace (Gap 7, side=cp only): every executed instruction with a pc in
 *                      [LO, HI) (hex) is written to insn.bin with r0..r15 and CPSR before it and up to
 *                      8 memory accesses (address, value, store/size/io) it made
 *   insn_from_ns=N, insn_to_ns=N  guest-time window of the instruction trace (QEMU_CLOCK_VIRTUAL ns from
 *                      qemu_plugin_icount_slice, a6700 patch; one epoch = 1e6 ns); without the patch
 *                      the window is ignored and meta "insn_window" says so
 *   insn_cap=N         instruction records (default 200000; then the trace stops, meta "insn_dropped")
 *   dump_every=N       also write the tables every N epochs of guest time (QEMU_CLOCK_VIRTUAL, 1 epoch =
 *                      1e6 ns, read through qemu_plugin_icount_slice; checked every 1024 executed blocks),
 *                      so a killed run keeps them. Each dump goes to dumps/eEPOCH.tmp/ and is renamed to
 *                      dumps/eEPOCH/ when complete: cov, edges, lastw, rbw, mmio, meta.json and
 *                      streams.txt (record counts of the irq/watch/insn streams at the dump; the streams
 *                      stay in the top directory). The newest dump_keep dumps are kept. Without the a6700
 *                      icount patch the dumps are off and meta "dump" says so. 0 = off (default)
 *   dump_keep=N        dumps kept (default 2)
 *   send=ADDR          log every execution of the instruction at ADDR (hex; a function entry such as
 *                      osal_snd_msg, set_flg, wup_tsk) to sends.bin with r0, r1, the return address (lr
 *                      or x30), the icount and the guest ns: the queue, flag or task id the call signals
 *                      and its caller (F-117). Repeatable, at most 32; send_cap=N records (default 2000000)
 *
 * Process identity (side=ap): AP user addresses are virtual and shared between processes. Every AP
 * record of a user address (below 1 << 48) carries the process key "proc": TTBR0_EL1 with the ASID
 * and CnP bits cleared (the translation table base, one per address space). The plugin tracks it
 * read-only: before every msr TTBR0_EL1 / TTBR1_EL1 / CONTEXTIDR_EL1 it reads the source register
 * (TTBR0: the new process; TTBR1: the ASID when TCR_EL1.A1 = 1; CONTEXTIDR: the pid when the kernel
 * writes it), and at every exception or interrupt taken from a user address it reads TTBR0_EL1.
 * Kernel addresses have proc 0; user records before the first switch or exception have proc 1
 * (unknown). meta.json "procs" lists every key with its ASIDs and CONTEXTIDR values. Modules are
 * resolved offline from the first 16 code bytes of every block (cov.bin "code") against the rootfs
 * (tools.research.a6700_trace modules).
 *
 * icount: the plugin counts executed instructions itself (sum over vCPUs, from the plugin load, TB
 * granular: an event carries the count at the start of its block). Under -icount this drifts like the
 * pc_gate_trace counter (cpu_io_recompile); readers scale it onto timebase-samples.jsonl with the
 * meta.json total, as a6700_gate_run does for gate hits.
 *
 * Binary files: 32-byte header (magic "A6700TR1", kind[8], u32 version, u32 record size, u64 record
 * count; UINT64_MAX = run killed before exit, read records to EOF), then little-endian records (layouts
 * in the structs below and in tools/native/a6700-trace/src/main.rs). Tables are sorted by address
 * (then proc). Every table is written to NAME.tmp and renamed, so a reader never sees a torn table.
 * Version 2: cov 64 bytes (+proc, +code[16]), edges 48 (+proc), watch 48 (+proc); the readers also
 * read version 1 (proc 0).
 */
#include <dlfcn.h>
#include <errno.h>
#include <unistd.h>
#include <glib.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include <qemu-plugin.h>

#include "a6700-plugin-compat.h"

QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;

#define TR_VERSION 2
#define MAX_VCPUS 64
#define MAX_WATCH 16
#define PAGE_WORDS 1024u           /* 4 KiB of 4-byte words */
#define FLUSH_EVERY 4096u

/* ---- on-disk records (packed, little-endian host) ------------------------------------------- */
#define CODE_BYTES 16
typedef struct __attribute__((packed)) {
    uint64_t vaddr; uint32_t size, ninsns; uint64_t count, first_ic, last_ic, proc;
    uint8_t code[CODE_BYTES];
} CovRec;                                                       /* 64 */
typedef struct __attribute__((packed)) {
    uint64_t site, target; uint32_t kind, site_size; uint64_t count, first_ic, proc;
} EdgeRec;                                                      /* 48 */
typedef struct __attribute__((packed)) {
    uint64_t addr, last_pc, last_val, last_ic, first_pc, first_ic;
    uint32_t count; uint8_t last_size, last_off; uint16_t pad;
} LastwRec;                                                     /* 56 */
typedef struct __attribute__((packed)) {
    uint64_t addr, first_pc, first_ic; uint32_t count, flags;
} RbwRec;                                                       /* 32 */
typedef struct __attribute__((packed)) {
    uint64_t addr, phys, reads, writes, first_pc, last_pc, last_rval, last_wval, first_ic, last_ic;
    uint32_t dev, pad;
} MmioRec;                                                      /* 88 */
typedef struct __attribute__((packed)) {
    uint32_t kind, intid; uint64_t ic, pc, to_pc, value;
} IrqRec;                                                       /* 40 */
typedef struct __attribute__((packed)) {
    uint32_t range, flags; uint64_t addr, pc, value, ic, proc;
} WatchRec;                                                     /* 48 */
typedef struct __attribute__((packed)) {
    uint64_t entry, lr, r0, r1, ic, ns;
} SendRec;                                                      /* 48 */
_Static_assert(sizeof(SendRec) == 48, "SendRec");

#define INSN_MEMS 8
typedef struct __attribute__((packed)) {
    uint64_t addr, value; uint32_t flags, pad;
} InsnMem;                                                      /* 24 */
typedef struct __attribute__((packed)) {
    uint64_t pc, ic; uint32_t opcode; uint8_t size, nmem; uint16_t flags;
    uint32_t regs[16]; uint32_t cpsr, pad;
    InsnMem mem[INSN_MEMS];
} InsnRec;                                                      /* 288 */
_Static_assert(sizeof(InsnMem) == 24, "InsnMem");
_Static_assert(sizeof(InsnRec) == 288, "InsnRec");

_Static_assert(sizeof(CovRec) == 64, "CovRec");
_Static_assert(sizeof(EdgeRec) == 48, "EdgeRec");
_Static_assert(sizeof(LastwRec) == 56, "LastwRec");
_Static_assert(sizeof(RbwRec) == 32, "RbwRec");
_Static_assert(sizeof(MmioRec) == 88, "MmioRec");
_Static_assert(sizeof(IrqRec) == 40, "IrqRec");
_Static_assert(sizeof(WatchRec) == 48, "WatchRec");

enum { EDGE_CALL = 1, EDGE_JUMP = 2, EDGE_TABLE = 3, EDGE_LOADPC = 4 };
enum { IRQ_ENTRY = 1, IRQ_ACK = 2, IRQ_EOI = 3, IRQ_ENABLE = 4, IRQ_DISABLE = 5 };
#define WF_STORE 1u
#define WF_IO    (1u << 16)

/* ---- state ------------------------------------------------------------------------------------ */
typedef struct TbKey { uint64_t vaddr, proc; } TbKey;
typedef struct TbInfo {
    TbKey k; uint32_t size, ninsns; uint64_t count, first_ic, last_ic;
    uint8_t code[CODE_BYTES];
} TbInfo;

/* One translation of a block (several per vaddr when QEMU retranslates with another length). */
typedef struct Trans {
    TbInfo *info;           /* record of the last execution: (vaddr, proc of that execution) */
    uint64_t vaddr;
    uint32_t size;
    uint8_t code[CODE_BYTES];
    uint32_t ninsns;
    uint32_t site_size;     /* 0: the block does not end in an indirect branch */
    uint32_t kind;
    uint64_t site;
    uint64_t fallthrough;
} Trans;

typedef struct EdgeKey { uint64_t site, target, proc; } EdgeKey;
typedef struct Edge { EdgeKey k; uint32_t kind, site_size; uint64_t count, first_ic; } Edge;

typedef struct Word {
    uint64_t last_pc, last_val, last_ic, first_pc, first_ic;
    uint32_t count; uint8_t last_size, last_off;
} Word;
/* Distinct writers of one word (writers=on, F-208): at most WSET_MAX, then counted as overflow. */
#define WSET_MAX 8
typedef struct __attribute__((packed)) {
    uint64_t addr, pc, last_val, first_ic, last_ic;
    uint32_t count; uint8_t size, off; uint16_t pad;
} WriterRec;                                                    /* 48 */
_Static_assert(sizeof(WriterRec) == 48, "WriterRec");
typedef struct WEnt { uint64_t pc, last_val, first_ic, last_ic; uint32_t count; uint8_t size, off; } WEnt;
typedef struct WSet { uint32_t n; WEnt e[]; } WSet;
typedef struct RWord { uint64_t first_pc, first_ic; uint32_t count, size; } RWord;

typedef struct Mmio {
    uint64_t addr, phys, reads, writes, first_pc, last_pc, last_rval, last_wval, first_ic, last_ic;
    uint32_t dev;
} Mmio;

typedef struct Watch { uint64_t lo, hi; unsigned rw; uint64_t n, dropped; char spec[64]; } Watch;

static GMutex lock;
static char *out_dir;
static bool side_ap;
static bool want_cov = true, want_edges = true, want_mem = true, want_rbw = true;
static uint64_t lw_lo, lw_hi;      /* hi == 0: off */
static bool lw_given, lw_phys, want_writers;
static GHashTable *wsets;          /* word address -> WSet* (writers=on) */
static uint64_t wsets_cap = 2000000, wsets_dropped, writers_overflow;
static uint64_t lw_max_bytes = 2048ull << 20, lw_bytes, lw_pages_dropped;
static Word **lw_pages;
static RWord **rb_pages;
static uint64_t lw_npages;
static uint64_t gicc = UINT64_MAX, gicd = UINT64_MAX;
static Watch watches[MAX_WATCH];
static int n_watch;
static uint64_t watch_cap = 1000000, irq_cap = 4000000, irq_n, irq_dropped;

static uint64_t icount;            /* instructions before the current block (sum over vCPUs) */
static uint64_t cur_ic;
static const Trans *pending[MAX_VCPUS];
static uint64_t edges_unresolved;
static uint64_t n_trans, n_mem_cb_ram, n_mem_cb_io;

static GHashTable *tbs;            /* TbKey -> TbInfo */
static GHashTable *edges;          /* EdgeKey -> Edge */
static GHashTable *mmios;          /* addr -> Mmio */
static GHashTable *dev_ids;        /* interned name -> index + 1 */
static GPtrArray *dev_names;

static FILE *f_irq, *f_watch, *f_insn;
/* instruction trace (Gap 7) */
static uint64_t in_lo, in_hi, in_from_ns, in_to_ns = UINT64_MAX, insn_cap = 200000, insn_n, insn_dropped;
static bool in_window_ok;            /* qemu_plugin_icount_slice found */
static struct qemu_plugin_register *reg_h[16], *cpsr_h;
static bool regs_resolved, insn_open;
static InsnRec cur_insn;
typedef bool (*icount_slice_fn)(uint64_t *, uint64_t *, int64_t *, bool *);
static icount_slice_fn icount_slice;
typedef struct InsnSite { uint64_t pc; uint32_t opcode; uint8_t size; } InsnSite;
static char *args_text;

/* process identity (side=ap) */
#define PROC_KERNEL 0ull
#define PROC_UNKNOWN 1ull
#define AP_USER_TOP (1ull << 48)
#define TTBR_BADDR 0x0000FFFFFFFFFFFEull
static uint64_t cur_proc[MAX_VCPUS];
static uint64_t cur_ttbr1[MAX_VCPUS], cur_ctxid[MAX_VCPUS];
static struct qemu_plugin_register *xreg_h[31], *ttbr0_h;
#define PROC_SLOTS 8
typedef struct Proc {
    uint64_t proc, first_ic, switches, resyncs;
    uint64_t asids[PROC_SLOTS]; unsigned n_asid;
    uint64_t ctxids[PROC_SLOTS]; unsigned n_ctxid;
} Proc;
static GHashTable *procs;          /* proc -> Proc */
enum { MSR_TTBR0 = 1, MSR_TTBR1 = 2, MSR_CTXID = 3 };
static uint64_t n_msr;

/* periodic dumps */
static uint64_t dump_every_ns, next_dump_ns, n_dumps, dump_keep = 2;
static uint32_t dump_tick;
static GQueue dump_names = G_QUEUE_INIT;

/* send log (F-117) */
#define MAX_SEND 32
static uint64_t send_addr[MAX_SEND];
static int n_send;
static uint64_t send_cap = 2000000, send_n, send_dropped;
static FILE *f_sends;
static void dump_now(uint64_t ns);

/* ---- helpers ---------------------------------------------------------------------------------- */
static char *path_of(const char *name) { return g_strdup_printf("%s/%s", out_dir, name); }
static char *path_in(const char *dir, const char *name) { return g_strdup_printf("%s/%s", dir, name); }

static inline unsigned vidx(unsigned vcpu) { return vcpu < MAX_VCPUS ? vcpu : MAX_VCPUS - 1; }

/* Process key of an access at addr on this vCPU: AP user addresses only. */
static inline uint64_t proc_of(unsigned v, uint64_t addr)
{
    return side_ap && addr < AP_USER_TOP ? cur_proc[v] : PROC_KERNEL;
}

static void slot_add(uint64_t *slots, unsigned *n, uint64_t v)
{
    for (unsigned i = 0; i < *n; i++) if (slots[i] == v) return;
    if (*n < PROC_SLOTS) slots[(*n)++] = v;
}

/* Caller holds the lock. */
static Proc *proc_note(uint64_t proc)
{
    Proc *p = g_hash_table_lookup(procs, &proc);
    if (!p) {
        p = g_new0(Proc, 1);
        p->proc = proc;
        p->first_ic = icount;
        g_hash_table_insert(procs, &p->proc, p);
    }
    return p;
}

static void put_header(FILE *f, const char *kind, uint32_t recsize, uint64_t count)
{
    char hdr[32] = {0};
    memcpy(hdr, "A6700TR1", 8);
    strncpy(hdr + 8, kind, 8);
    uint32_t v = TR_VERSION;
    memcpy(hdr + 16, &v, 4);
    memcpy(hdr + 20, &recsize, 4);
    memcpy(hdr + 24, &count, 8);
    fwrite(hdr, 1, sizeof hdr, f);
}

static FILE *open_stream(const char *name, const char *kind, uint32_t recsize)
{
    char *p = path_of(name);
    FILE *f = fopen(p, "wb");
    g_free(p);
    if (f) {
        setvbuf(f, NULL, _IOFBF, 1 << 20);
        put_header(f, kind, recsize, UINT64_MAX);
    }
    return f;
}

static void close_stream(FILE *f, uint64_t count)
{
    if (!f) return;
    fflush(f);
    fseek(f, 24, SEEK_SET);
    fwrite(&count, 8, 1, f);
    fclose(f);
}

static guint edge_hash(gconstpointer p)
{
    const EdgeKey *k = p;
    uint64_t h = k->site * 0x9E3779B97F4A7C15ull ^ (k->target + 0x632BE59BD9B4E019ull) ^ (k->proc * 31);
    return (guint)(h ^ (h >> 32));
}

static gboolean edge_eq(gconstpointer a, gconstpointer b)
{
    const EdgeKey *x = a, *y = b;
    return x->site == y->site && x->target == y->target && x->proc == y->proc;
}

static guint tbkey_hash(gconstpointer p)
{
    const TbKey *k = p;
    uint64_t h = k->vaddr * 0x9E3779B97F4A7C15ull ^ (k->proc + 0x632BE59BD9B4E019ull);
    return (guint)(h ^ (h >> 32));
}

static gboolean tbkey_eq(gconstpointer a, gconstpointer b)
{
    const TbKey *x = a, *y = b;
    return x->vaddr == y->vaddr && x->proc == y->proc;
}

static uint64_t mem_value(qemu_plugin_meminfo_t info)
{
    qemu_plugin_mem_value v = qemu_plugin_mem_get_value(info);
    switch (v.type) {
    case QEMU_PLUGIN_MEM_VALUE_U8: return v.data.u8;
    case QEMU_PLUGIN_MEM_VALUE_U16: return v.data.u16;
    case QEMU_PLUGIN_MEM_VALUE_U32: return v.data.u32;
    case QEMU_PLUGIN_MEM_VALUE_U64: return v.data.u64;
    default: return v.data.u128.low;
    }
}

/* ---- indirect branch decoding (last instruction of a block only) ------------------------------ */
static uint32_t decode_indirect(const uint8_t *b, size_t len)
{
    if (side_ap) {
        if (len != 4) return 0;
        uint32_t w = b[0] | b[1] << 8 | b[2] << 16 | (uint32_t)b[3] << 24;
        if ((w & 0xFFFFFC1Fu) == 0xD63F0000u) return EDGE_CALL;           /* blr xN */
        if ((w & 0xFFFFFC1Fu) == 0xD61F0000u) return EDGE_JUMP;           /* br xN */
        return 0;
    }
    if (len == 2) {
        uint16_t h = b[0] | b[1] << 8;
        if ((h & 0xFF87) == 0x4780) return EDGE_CALL;                     /* blx rM */
        if ((h & 0xFF87) == 0x4700 && ((h >> 3) & 15) != 14) return EDGE_JUMP; /* bx rM, rM != lr */
        if ((h & 0xFF87) == 0x4687 && ((h >> 3) & 15) != 14) return EDGE_JUMP; /* mov pc, rM */
        return 0;
    }
    if (len != 4) return 0;
    uint16_t h1 = b[0] | b[1] << 8, h2 = b[2] | b[3] << 8;
    if ((h1 & 0xFFF0) == 0xE8D0 && (h2 & 0xFFE0) == 0xF000) return EDGE_TABLE;   /* tbb/tbh */
    if ((h1 & 0xFFF0) == 0xF8D0 && (h2 & 0xF000) == 0xF000) return EDGE_LOADPC;  /* ldr.w pc,[rN,#i] */
    if ((h1 & 0xFFF0) == 0xF850 && (h2 & 0xF800) == 0xF800) return EDGE_LOADPC;  /* ldr pc,[rN,#-i] etc. */
    if (h1 == 0xF8DF && (h2 & 0xF000) == 0xF000) return EDGE_LOADPC;             /* ldr.w pc,[pc,#i] */
    uint32_t w = h1 | (uint32_t)h2 << 16;
    if ((w & 0xF0000000u) == 0xF0000000u) return 0;                     /* A32 unconditional space */
    if ((w & 0x0FFFFFF0u) == 0x012FFF30u) return EDGE_CALL;             /* A32 blx rM */
    if ((w & 0x0FFFFFF0u) == 0x012FFF10u && (w & 15) != 14) return EDGE_JUMP; /* A32 bx rM */
    if ((w & 0x0FEFFFF0u) == 0x01A0F000u) return EDGE_JUMP;             /* A32 mov pc, rM */
    if ((w & 0x0C50F000u) == 0x0410F000u && ((w >> 16) & 15) != 13) return EDGE_LOADPC; /* ldr pc,[rN..] */
    return 0;
}

/* ---- execution callbacks ---------------------------------------------------------------------- */
static void record_edge(const Trans *t, uint64_t target, unsigned v)
{
    if (target == t->fallthrough) return;           /* conditional branch not taken */
    EdgeKey k = { t->site, target, proc_of(v, t->site) };
    Edge *e = g_hash_table_lookup(edges, &k);
    if (!e) {
        e = g_new0(Edge, 1);
        e->k = k;
        e->kind = t->kind;
        e->site_size = t->site_size;
        e->first_ic = cur_ic;
        g_hash_table_insert(edges, &e->k, e);
    }
    e->count++;
}

/* The (vaddr, proc) record of a block; created on its first execution in that process. */
static TbInfo *tb_info(Trans *t, uint64_t proc)
{
    g_mutex_lock(&lock);
    TbKey k = { t->vaddr, proc };
    TbInfo *ti = g_hash_table_lookup(tbs, &k);
    if (!ti) {
        ti = g_new0(TbInfo, 1);
        ti->k = k;
        memcpy(ti->code, t->code, CODE_BYTES);
        g_hash_table_insert(tbs, &ti->k, ti);
    }
    if (t->size > ti->size) ti->size = t->size;
    if (t->ninsns > ti->ninsns) ti->ninsns = t->ninsns;
    t->info = ti;
    g_mutex_unlock(&lock);
    return ti;
}

static void tb_exec(unsigned int vcpu, void *udata)
{
    Trans *t = udata;
    unsigned v = vidx(vcpu);
    uint64_t proc = proc_of(v, t->vaddr);
    TbInfo *ti = t->info;
    if (!ti || ti->k.proc != proc) ti = tb_info(t, proc);
    cur_ic = icount;
    icount += t->ninsns;
    if (pending[v]) {
        record_edge(pending[v], t->vaddr, v);
        pending[v] = NULL;
    }
    if (dump_every_ns && ++dump_tick >= 1024) {
        dump_tick = 0;
        uint64_t ex, left;
        int64_t ns;
        bool pend;
        if (icount_slice && icount_slice(&ex, &left, &ns, &pend) && ns >= 0) {
            if (!next_dump_ns) {
                next_dump_ns = ((uint64_t)ns / dump_every_ns + 1) * dump_every_ns;
            } else if ((uint64_t)ns >= next_dump_ns) {
                dump_now((uint64_t)ns);
                next_dump_ns = ((uint64_t)ns / dump_every_ns + 1) * dump_every_ns;
            }
        }
    }
    if (want_cov) {
        if (!ti->count) ti->first_ic = cur_ic;
        ti->count++;
        ti->last_ic = cur_ic;
    }
    if (t->site_size) pending[v] = t;
}

#if QEMU_PLUGIN_VERSION >= 5
static void resolve_regs(void);
static uint64_t read_reg64(struct qemu_plugin_register *h, bool *ok);

static void discon_cb(unsigned int vcpu, enum qemu_plugin_discon_type type, uint64_t from_pc,
                      uint64_t to_pc, void *udata)
{
    unsigned v = vidx(vcpu);
    if (pending[v]) {
        /* An interrupt taken right after the branch: from_pc is the branch target. An exception
         * (fault, svc) in between: the target is unknown, count it. */
        if (type == QEMU_PLUGIN_DISCON_INTERRUPT) record_edge(pending[v], from_pc, v);
        else edges_unresolved++;
        pending[v] = NULL;
    }
    if (side_ap && from_pc < AP_USER_TOP) {
        /* Taken from user code: TTBR0_EL1 still holds that process's table (registers are readable
         * in discontinuity callbacks). Read only. */
        if (!regs_resolved) resolve_regs();
        bool ok = ttbr0_h != NULL;
        uint64_t t0 = ok ? read_reg64(ttbr0_h, &ok) : 0;
        if (ok && (t0 & TTBR_BADDR) != cur_proc[v]) {
            g_mutex_lock(&lock);
            cur_proc[v] = t0 & TTBR_BADDR;
            Proc *p = proc_note(cur_proc[v]);
            p->resyncs++;
            if (t0 >> 48) slot_add(p->asids, &p->n_asid, t0 >> 48);
            g_mutex_unlock(&lock);
        }
    }
    if (type == QEMU_PLUGIN_DISCON_INTERRUPT && f_irq) {
        if (irq_n < irq_cap) {
            IrqRec r = { IRQ_ENTRY, UINT32_MAX, icount, from_pc, to_pc, 0 };
            fwrite(&r, sizeof r, 1, f_irq);
            irq_n++;
        } else {
            irq_dropped++;
        }
    }
}
#endif

static void irq_event(uint32_t kind, uint32_t intid, uint64_t pc, uint64_t value)
{
    if (!f_irq) return;
    if (irq_n >= irq_cap) { irq_dropped++; return; }
    IrqRec r = { kind, intid, cur_ic, pc, 0, value };
    fwrite(&r, sizeof r, 1, f_irq);
    if (++irq_n % FLUSH_EVERY == 0) fflush(f_irq);
}

static uint32_t dev_index(const char *name)
{
    gpointer v = g_hash_table_lookup(dev_ids, name);
    if (v) return (uint32_t)GPOINTER_TO_UINT(v) - 1;
    g_ptr_array_add(dev_names, g_strdup(name));
    g_hash_table_insert(dev_ids, (gpointer)name, GUINT_TO_POINTER(dev_names->len));
    return dev_names->len - 1;
}

/* Caller holds the lock. Record one store to word address a (writers=on). */
static void wset_note(uint64_t a, uint64_t pc, unsigned size, unsigned off, uint64_t val)
{
    WSet *w = g_hash_table_lookup(wsets, GSIZE_TO_POINTER(a));
    if (!w) {
        if (g_hash_table_size(wsets) >= wsets_cap) { wsets_dropped++; return; }
        w = g_malloc0(sizeof(WSet) + sizeof(WEnt));
        g_hash_table_insert(wsets, GSIZE_TO_POINTER(a), w);
    }
    for (uint32_t i = 0; i < w->n; i++) {
        WEnt *e = &w->e[i];
        if (e->pc == pc && e->size == size && e->off == off) {
            e->count++;
            e->last_ic = cur_ic;
            e->last_val = val;
            return;
        }
    }
    if (w->n >= WSET_MAX) { writers_overflow++; return; }
    if (w->n >= 1 && (w->n & (w->n - 1)) == 0) {      /* capacity doubles at 1, 2, 4 */
        w = g_realloc(w, sizeof(WSet) + 2 * w->n * sizeof(WEnt));
        g_hash_table_insert(wsets, GSIZE_TO_POINTER(a), w);
    }
    w->e[w->n++] = (WEnt){ pc, val, cur_ic, cur_ic, 1, (uint8_t)size, (uint8_t)off };
}

static void lastw_store(uint64_t va, uint64_t pc, uint64_t val, unsigned size)
{
    uint64_t pg = (va - lw_lo) >> 12;
    Word *p = lw_pages[pg];
    if (!p) {
        size_t sz = PAGE_WORDS * sizeof(Word);
        if (lw_bytes + sz > lw_max_bytes) { lw_pages_dropped++; return; }
        p = lw_pages[pg] = g_malloc0(sz);
        lw_bytes += sz;
    }
    /* A store of 8 or 16 bytes covers several words; each word keeps its own part of the value. */
    for (unsigned off = 0; off < size || off == 0; off += 4) {
        uint64_t a = va + off;
        if (a >= lw_hi) break;
        uint64_t pg2 = (a - lw_lo) >> 12;
        Word *pp = pg2 == pg ? p : lw_pages[pg2];
        if (!pp) {
            size_t sz = PAGE_WORDS * sizeof(Word);
            if (lw_bytes + sz > lw_max_bytes) { lw_pages_dropped++; break; }
            pp = lw_pages[pg2] = g_malloc0(sz);
            lw_bytes += sz;
        }
        Word *w = &pp[((a - lw_lo) >> 2) & (PAGE_WORDS - 1)];
        if (!w->count) { w->first_pc = pc; w->first_ic = cur_ic; }
        w->count++;
        w->last_pc = pc;
        w->last_ic = cur_ic;
        w->last_size = (uint8_t)(size > 4 ? 4 : size);
        w->last_off = (uint8_t)(a & 3);
        w->last_val = size > 4 ? (off < 8 ? (val >> (8 * off)) & 0xFFFFFFFFu : 0) : val;
        if (want_writers) wset_note(a & ~3ull, pc, w->last_size, w->last_off, w->last_val);
        if (size <= 4) break;
    }
}

static void rbw_load(uint64_t va, uint64_t pc, unsigned size)
{
    uint64_t pg = (va - lw_lo) >> 12;
    Word *p = lw_pages[pg];
    unsigned idx = ((va - lw_lo) >> 2) & (PAGE_WORDS - 1);
    if (p && p[idx].count) return;                 /* written earlier in the window */
    RWord *r = rb_pages[pg];
    if (!r) {
        size_t sz = PAGE_WORDS * sizeof(RWord);
        if (lw_bytes + sz > lw_max_bytes) { lw_pages_dropped++; return; }
        r = rb_pages[pg] = g_malloc0(sz);
        lw_bytes += sz;
    }
    RWord *w = &r[idx];
    if (!w->count) { w->first_pc = pc; w->first_ic = cur_ic; w->size = size; }
    w->count++;
}

static void mem_cb(unsigned int vcpu, qemu_plugin_meminfo_t info, uint64_t va, void *udata)
{
    uint64_t pc = (uint64_t)(uintptr_t)udata;
    bool st = qemu_plugin_mem_is_store(info);
    unsigned size = 1u << qemu_plugin_mem_size_shift(info);
    struct qemu_plugin_hwaddr *hw = qemu_plugin_get_hwaddr(info, va);
    bool io = hw && qemu_plugin_hwaddr_is_io(hw);
    uint64_t val = 0;
    bool have_val = false;

    g_mutex_lock(&lock);
    if (insn_open && cur_insn.pc == pc) {
        if (cur_insn.nmem < INSN_MEMS) {
            if (!have_val) { val = mem_value(info); have_val = true; }
            InsnMem *m = &cur_insn.mem[cur_insn.nmem];
            m->addr = va;
            m->value = val;
            m->flags = (st ? WF_STORE : 0) | (size << 8) | (io ? WF_IO : 0);
        }
        if (cur_insn.nmem < 255) cur_insn.nmem++;
    }
    for (int i = 0; i < n_watch; i++) {
        Watch *w = &watches[i];
        if (va + size > w->lo && va < w->hi && (w->rw & (st ? 2u : 1u))) {
            if (w->n >= watch_cap) { w->dropped++; continue; }
            if (!have_val) { val = mem_value(info); have_val = true; }
            unsigned v = vidx(vcpu);
            uint64_t pr = side_ap && (pc < AP_USER_TOP || va < AP_USER_TOP) ? cur_proc[v] : PROC_KERNEL;
            WatchRec r = { (uint32_t)i, (st ? WF_STORE : 0) | (size << 8) | (io ? WF_IO : 0),
                           va, pc, val, cur_ic, pr };
            if (f_watch) {
                fwrite(&r, sizeof r, 1, f_watch);
                if ((w->n + 1) % FLUSH_EVERY == 0) fflush(f_watch);
            }
            w->n++;
        }
    }
    if (io) {
        n_mem_cb_io++;
        if (!have_val) { val = mem_value(info); have_val = true; }
        Mmio *m = g_hash_table_lookup(mmios, GSIZE_TO_POINTER(va));
        if (!m) {
            m = g_new0(Mmio, 1);
            m->addr = va;
            m->phys = qemu_plugin_hwaddr_phys_addr(hw);
            m->first_pc = pc;
            m->first_ic = cur_ic;
            m->dev = dev_index(qemu_plugin_hwaddr_device_name(hw));
            g_hash_table_insert(mmios, GSIZE_TO_POINTER(va), m);
        }
        if (st) { m->writes++; m->last_wval = val; } else { m->reads++; m->last_rval = val; }
        m->last_pc = pc;
        m->last_ic = cur_ic;
        if (gicc != UINT64_MAX) {
            if (!st && va == gicc + 0xC) {
                if ((val & 0x3FF) < 1020) irq_event(IRQ_ACK, (uint32_t)(val & 0x3FF), pc, val);
            } else if (st && va == gicc + 0x10) {
                irq_event(IRQ_EOI, (uint32_t)(val & 0x3FF), pc, val);
            }
        }
        if (gicd != UINT64_MAX && st && va >= gicd + 0x100 && va < gicd + 0x200 && val) {
            bool en = va < gicd + 0x180;
            uint32_t base = (uint32_t)(((va - gicd - (en ? 0x100 : 0x180)) & ~3ull) * 8);
            for (unsigned bit = 0; bit < 32; bit++) {
                if (val & (1ull << bit)) irq_event(en ? IRQ_ENABLE : IRQ_DISABLE, base + bit, pc, val);
            }
        }
    } else if (lw_hi) {
        /* lastw_phys: key by the physical RAM address; otherwise by the virtual address */
        uint64_t key = lw_phys ? (hw ? qemu_plugin_hwaddr_phys_addr(hw) : UINT64_MAX) : va;
        if (key >= lw_lo && key < lw_hi) {
            n_mem_cb_ram++;
            if (st) {
                if (!have_val) { val = mem_value(info); have_val = true; }
                lastw_store(key, pc, val, size);
            } else if (want_rbw) {
                rbw_load(key, pc, size);
            }
        }
    }
    g_mutex_unlock(&lock);
}

/* ---- instruction trace (Gap 7) -------------------------------------------------------------- */
static uint32_t read_reg32(struct qemu_plugin_register *h, bool *ok)
{
    GByteArray *b = g_byte_array_new();
    uint32_t v = 0;
    if (h && A6700_READ_REG_OK(h, b)) {
        for (guint i = 0; i < b->len && i < 4; i++) v |= (uint32_t)b->data[i] << (8 * i);
    } else {
        *ok = false;
    }
    g_byte_array_free(b, TRUE);
    return v;
}

static uint64_t read_reg64(struct qemu_plugin_register *h, bool *ok)
{
    GByteArray *b = g_byte_array_new();
    uint64_t v = 0;
    if (h && A6700_READ_REG_OK(h, b)) {
        for (guint i = 0; i < b->len && i < 8; i++) v |= (uint64_t)b->data[i] << (8 * i);
    } else {
        *ok = false;
    }
    g_byte_array_free(b, TRUE);
    return v;
}

static void resolve_regs(void)
{
    regs_resolved = true;
    GArray *d = qemu_plugin_get_registers();
    if (!d) return;
    for (guint i = 0; i < d->len; i++) {
        qemu_plugin_reg_descriptor *rd = &g_array_index(d, qemu_plugin_reg_descriptor, i);
        if (!rd->name) continue;
        if (!strcmp(rd->name, "aa32_cpsr")) cpsr_h = rd->handle;
        else if (!strcmp(rd->name, "TTBR0_EL1")) ttbr0_h = rd->handle;
        else if (rd->name[0] == 'r' || rd->name[0] == 'x') {
            char *end;
            long n = strtol(rd->name + 1, &end, 10);
            if (end == rd->name + 1 || *end) continue;
            if (rd->name[0] == 'r' && n >= 0 && n < 16) reg_h[n] = rd->handle;
            if (rd->name[0] == 'x' && n >= 0 && n < 31) xreg_h[n] = rd->handle;
        }
    }
    g_array_free(d, TRUE);
}

/* Before an msr TTBR0_EL1 / TTBR1_EL1 / CONTEXTIDR_EL1, Xt: udata = kind << 8 | Rt. Read only. */
static void msr_exec(unsigned int vcpu, void *udata)
{
    unsigned kind = (unsigned)((uintptr_t)udata >> 8), rt = (unsigned)((uintptr_t)udata & 31);
    unsigned v = vidx(vcpu);
    if (!regs_resolved) resolve_regs();
    bool ok = true;
    uint64_t val = rt == 31 ? 0 : read_reg64(xreg_h[rt], &ok);
    if (!ok) return;
    g_mutex_lock(&lock);
    n_msr++;
    if (kind == MSR_TTBR0) {
        cur_proc[v] = val & TTBR_BADDR;
        Proc *p = proc_note(cur_proc[v]);
        p->switches++;
        uint64_t asid = (val >> 48) ? (val >> 48) : (cur_ttbr1[v] >> 48);
        if (asid) slot_add(p->asids, &p->n_asid, asid);
        if (cur_ctxid[v]) slot_add(p->ctxids, &p->n_ctxid, cur_ctxid[v]);
    } else if (kind == MSR_TTBR1) {
        cur_ttbr1[v] = val;
    } else {
        cur_ctxid[v] = val;
        if (cur_proc[v] != PROC_UNKNOWN) {
            Proc *p = proc_note(cur_proc[v]);
            if (val) slot_add(p->ctxids, &p->n_ctxid, val);
        }
    }
    g_mutex_unlock(&lock);
}

/* Entry of a send= function: r0, r1 and the return address before it executes. Read only. */
static void send_exec(unsigned int vcpu, void *udata)
{
    uint64_t entry = send_addr[(uintptr_t)udata];
    if (!regs_resolved) resolve_regs();
    bool ok = true;
    uint64_t r0, r1, lr;
    if (side_ap) {
        r0 = read_reg64(xreg_h[0], &ok);
        r1 = read_reg64(xreg_h[1], &ok);
        lr = read_reg64(xreg_h[30], &ok);
    } else {
        r0 = read_reg32(reg_h[0], &ok);
        r1 = read_reg32(reg_h[1], &ok);
        lr = read_reg32(reg_h[14], &ok);
    }
    uint64_t ns = UINT64_MAX, ex, left;
    int64_t gns;
    bool pend;
    if (icount_slice && icount_slice(&ex, &left, &gns, &pend) && gns >= 0) ns = (uint64_t)gns;
    g_mutex_lock(&lock);
    if (!ok || !f_sends) {
        g_mutex_unlock(&lock);
        return;
    }
    if (send_n >= send_cap) {
        send_dropped++;
    } else {
        SendRec r = { entry, lr, r0, r1, cur_ic, ns };
        fwrite(&r, sizeof r, 1, f_sends);
        if (++send_n % FLUSH_EVERY == 0) fflush(f_sends);
    }
    g_mutex_unlock(&lock);
}

static unsigned msr_kind(uint32_t w)
{
    switch (w & 0xFFFFFFE0u) {
    case 0xD5182000u: return MSR_TTBR0;      /* msr TTBR0_EL1, Xt */
    case 0xD5182020u: return MSR_TTBR1;      /* msr TTBR1_EL1, Xt */
    case 0xD518D020u: return MSR_CTXID;      /* msr CONTEXTIDR_EL1, Xt */
    default: return 0;
    }
}

static void insn_flush(void)
{
    if (!insn_open) return;
    if (cur_insn.nmem > INSN_MEMS) cur_insn.flags |= 4;      /* more accesses than slots */
    if (cur_insn.nmem > INSN_MEMS) cur_insn.nmem = INSN_MEMS;
    fwrite(&cur_insn, sizeof cur_insn, 1, f_insn);
    insn_n++;
    insn_open = false;
}

static void insn_exec(unsigned int vcpu, void *udata)
{
    const InsnSite *s = udata;
    g_mutex_lock(&lock);
    insn_flush();
    if (!f_insn) { g_mutex_unlock(&lock); return; }
    if (icount_slice) {
        uint64_t ex, left;
        int64_t ns;
        bool pend;
        if (icount_slice(&ex, &left, &ns, &pend) && ((uint64_t)ns < in_from_ns || (uint64_t)ns >= in_to_ns)) {
            g_mutex_unlock(&lock);
            return;
        }
    }
    if (insn_n >= insn_cap) { insn_dropped++; g_mutex_unlock(&lock); return; }
    if (!regs_resolved) resolve_regs();
    memset(&cur_insn, 0, sizeof cur_insn);
    cur_insn.pc = s->pc;
    cur_insn.ic = cur_ic;
    cur_insn.opcode = s->opcode;
    cur_insn.size = s->size;
    bool ok = true;
    for (int r = 0; r < 16; r++) cur_insn.regs[r] = read_reg32(reg_h[r], &ok);
    cur_insn.cpsr = read_reg32(cpsr_h, &ok);
    cur_insn.flags = (ok ? 2 : 0) | ((cur_insn.cpsr >> 5) & 1);
    insn_open = true;
    g_mutex_unlock(&lock);
}

/* ---- translation ------------------------------------------------------------------------------ */
static void tb_trans A6700_TB_CB_PARAMS(tb)
{
    size_t n = qemu_plugin_tb_n_insns(tb);
    if (!n) return;
    uint64_t va = qemu_plugin_tb_vaddr(tb);
    struct qemu_plugin_insn *last = qemu_plugin_tb_get_insn(tb, n - 1);
    uint64_t end = qemu_plugin_insn_vaddr(last) + qemu_plugin_insn_size(last);

    g_mutex_lock(&lock);
    Trans *t = g_new0(Trans, 1);
    n_trans++;
    t->vaddr = va;
    t->size = (uint32_t)(end - va);
    t->ninsns = (uint32_t)n;
    for (size_t i = 0, got = 0; i < n && got < CODE_BYTES; i++) {
        struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, i);
        uint8_t buf[16];
        size_t len = qemu_plugin_insn_size(insn);
        if (len > sizeof buf) len = sizeof buf;
        len = qemu_plugin_insn_data(insn, buf, len);
        size_t take = len < CODE_BYTES - got ? len : CODE_BYTES - got;
        memcpy(t->code + got, buf, take);
        got += take;
    }
    if (want_edges) {
        uint8_t buf[4];
        size_t len = qemu_plugin_insn_size(last);
        if (len <= sizeof buf && qemu_plugin_insn_data(last, buf, len) == len) {
            uint32_t kind = decode_indirect(buf, len);
            if (kind) {
                t->kind = kind;
                t->site = qemu_plugin_insn_vaddr(last);
                t->site_size = (uint32_t)len;
                t->fallthrough = end;
            }
        }
    }
    g_mutex_unlock(&lock);

    qemu_plugin_register_vcpu_tb_exec_cb(tb, tb_exec, QEMU_PLUGIN_CB_NO_REGS, t);
    for (size_t i = 0; n_send && i < n; i++) {
        struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, i);
        uint64_t pc = qemu_plugin_insn_vaddr(insn);
        for (int k = 0; k < n_send; k++) {
            if (pc == send_addr[k]) {
                qemu_plugin_register_vcpu_insn_exec_cb(insn, send_exec, QEMU_PLUGIN_CB_R_REGS,
                                                       (void *)(uintptr_t)k);
            }
        }
    }
    if (side_ap && va >= AP_USER_TOP) {
        for (size_t i = 0; i < n; i++) {
            struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, i);
            uint32_t w = 0;
            if (qemu_plugin_insn_size(insn) != 4 || qemu_plugin_insn_data(insn, &w, 4) != 4) continue;
            unsigned kind = msr_kind(w);
            if (kind) {
                qemu_plugin_register_vcpu_insn_exec_cb(insn, msr_exec, QEMU_PLUGIN_CB_R_REGS,
                                                       (void *)(uintptr_t)(kind << 8 | (w & 31)));
            }
        }
    }
    if (f_insn) {
        for (size_t i = 0; i < n; i++) {
            struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, i);
            uint64_t pc = qemu_plugin_insn_vaddr(insn);
            if (pc < in_lo || pc >= in_hi) continue;
            InsnSite *s = g_new0(InsnSite, 1);
            s->pc = pc;
            s->size = (uint8_t)qemu_plugin_insn_size(insn);
            qemu_plugin_insn_data(insn, &s->opcode, s->size <= 4 ? s->size : 4);
            qemu_plugin_register_vcpu_insn_exec_cb(insn, insn_exec, QEMU_PLUGIN_CB_R_REGS, s);
        }
    }
    if (want_mem) {
        for (size_t i = 0; i < n; i++) {
            struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, i);
            qemu_plugin_register_vcpu_mem_cb(insn, mem_cb, QEMU_PLUGIN_CB_NO_REGS, QEMU_PLUGIN_MEM_RW,
                                             (void *)(uintptr_t)qemu_plugin_insn_vaddr(insn));
        }
    }
}

/* ---- output ----------------------------------------------------------------------------------- */
static gint cmp_u64p(gconstpointer a, gconstpointer b)
{
    uint64_t x = **(const uint64_t * const *)a, y = **(const uint64_t * const *)b;
    return x < y ? -1 : x > y;
}

/* (vaddr, proc) and (site, target, proc): the key fields lead the structs. */
static gint cmp_u64x2(gconstpointer a, gconstpointer b)
{
    const uint64_t *x = *(const uint64_t * const *)a, *y = *(const uint64_t * const *)b;
    if (x[0] != y[0]) return x[0] < y[0] ? -1 : 1;
    return x[1] < y[1] ? -1 : x[1] > y[1];
}

static gint cmp_edge(gconstpointer a, gconstpointer b)
{
    const Edge *x = *(const Edge * const *)a, *y = *(const Edge * const *)b;
    if (x->k.site != y->k.site) return x->k.site < y->k.site ? -1 : 1;
    if (x->k.target != y->k.target) return x->k.target < y->k.target ? -1 : 1;
    return x->k.proc < y->k.proc ? -1 : x->k.proc > y->k.proc;
}

static GPtrArray *sorted_values(GHashTable *h, GCompareFunc cmp)
{
    GPtrArray *a = g_ptr_array_new();
    GHashTableIter it;
    gpointer k, v;
    g_hash_table_iter_init(&it, h);
    while (g_hash_table_iter_next(&it, &k, &v)) g_ptr_array_add(a, v);
    g_ptr_array_sort(a, cmp);
    return a;
}

/* A table is written to DIR/NAME.tmp and renamed by close_table (a reader never sees it torn). */
typedef struct TableOut { FILE *f; char *tmp, *final; } TableOut;

static TableOut open_table(const char *dir, const char *name, const char *kind, uint32_t recsize,
                           uint64_t count)
{
    TableOut t = { NULL, NULL, path_in(dir, name) };
    t.tmp = g_strdup_printf("%s.tmp", t.final);
    t.f = fopen(t.tmp, "wb");
    if (t.f) {
        setvbuf(t.f, NULL, _IOFBF, 1 << 20);
        put_header(t.f, kind, recsize, count);
    }
    return t;
}

static void close_table(TableOut *t, bool patch_count, uint64_t count)
{
    if (t->f) {
        if (patch_count) {
            fflush(t->f);
            fseek(t->f, 24, SEEK_SET);
            fwrite(&count, 8, 1, t->f);
        }
        if (fclose(t->f) == 0) rename(t->tmp, t->final);
        else unlink(t->tmp);
    }
    g_free(t->tmp);
    g_free(t->final);
    t->f = NULL;
}

static void json_str(GString *s, const char *v)
{
    g_string_append_c(s, '"');
    for (const char *c = v; *c; c++) {
        if (*c == '"' || *c == '\\') g_string_append_c(s, '\\');
        if ((unsigned char)*c < 0x20) g_string_append_printf(s, "\\u%04x", *c);
        else g_string_append_c(s, *c);
    }
    g_string_append_c(s, '"');
}

typedef struct Counts { uint64_t cov, edges, lw, rbw, mmio, writers; } Counts;

static gint cmp_proc(gconstpointer a, gconstpointer b)
{
    const Proc *x = *(const Proc * const *)a, *y = *(const Proc * const *)b;
    return x->proc < y->proc ? -1 : x->proc > y->proc;
}

static void write_meta(const char *dir, bool complete, const Counts *c, uint64_t dump_ns)
{
    uint64_t n_cov = c->cov, n_edges = c->edges, n_lw = c->lw, n_rbw = c->rbw, n_mmio = c->mmio;
    GString *s = g_string_new("{\n");
    g_string_append_printf(s, "  \"format\": \"a6700-trace\",\n  \"version\": %d,\n  \"complete\": %s,\n",
                           TR_VERSION, complete ? "true" : "false");
    g_string_append_printf(s, "  \"side\": \"%s\",\n  \"args\": ", side_ap ? "ap" : "cp");
    json_str(s, args_text);
    g_string_append_printf(s, ",\n  \"total_icount\": %" PRIu64 ",\n", icount);
    g_string_append_printf(s, "  \"translations\": %" PRIu64 ",\n", n_trans);
    g_string_append_printf(s, "  \"lastw\": {\"lo\": %" PRIu64 ", \"hi\": %" PRIu64
                           ", \"shadow_bytes\": %" PRIu64 ", \"pages_dropped\": %" PRIu64 "},\n",
                           lw_lo, lw_hi, lw_bytes, lw_pages_dropped);
    g_string_truncate(s, s->len - 3);                    /* "},\n" -> reopen the object */
    g_string_append_printf(s, ", \"phys\": %s, \"writers\": %s, \"writers_words_dropped\": %" PRIu64
                           ", \"writers_overflow\": %" PRIu64 "},\n", lw_phys ? "true" : "false",
                           want_writers ? "true" : "false", wsets_dropped, writers_overflow);
    g_string_append_printf(s, "  \"gicc\": %s, \"gicd\": %s,\n",
                           gicc == UINT64_MAX ? "null" : g_strdup_printf("%" PRIu64, gicc),
                           gicd == UINT64_MAX ? "null" : g_strdup_printf("%" PRIu64, gicd));
    g_string_append_printf(s, "  \"counts\": {\"cov\": %" PRIu64 ", \"edges\": %" PRIu64 ", \"lastw\": %"
                           PRIu64 ", \"rbw\": %" PRIu64 ", \"mmio\": %" PRIu64 ", \"irq\": %" PRIu64
                           ", \"irq_dropped\": %" PRIu64 ", \"edges_unresolved\": %" PRIu64
                           ", \"mem_cb_ram\": %" PRIu64 ", \"mem_cb_io\": %" PRIu64 "},\n",
                           n_cov, n_edges, n_lw, n_rbw, n_mmio, irq_n, irq_dropped, edges_unresolved,
                           n_mem_cb_ram, n_mem_cb_io);
    g_string_append_printf(s, "  \"insn\": {\"lo\": %" PRIu64 ", \"hi\": %" PRIu64 ", \"from_ns\": %" PRIu64
                           ", \"to_ns\": %" PRIu64 ", \"records\": %" PRIu64 ", \"dropped\": %" PRIu64
                           ", \"window\": \"%s\"},\n", in_lo, in_hi, in_from_ns,
                           in_to_ns == UINT64_MAX ? 0 : in_to_ns, insn_n, insn_dropped,
                           !in_hi ? "off" : icount_slice ? "guest-ns" : "ignored (no qemu_plugin_icount_slice)");
    g_string_append(s, "  \"watch\": [");
    for (int i = 0; i < n_watch; i++) {
        g_string_append_printf(s, "%s{\"id\": %d, \"spec\": ", i ? ", " : "", i);
        json_str(s, watches[i].spec);
        g_string_append_printf(s, ", \"lo\": %" PRIu64 ", \"hi\": %" PRIu64 ", \"rw\": %u, \"records\": %"
                               PRIu64 ", \"dropped\": %" PRIu64 "}", watches[i].lo, watches[i].hi,
                               watches[i].rw, watches[i].n, watches[i].dropped);
    }
    g_string_append_printf(s, "],\n  \"dump\": {\"every_ns\": %" PRIu64 ", \"keep\": %" PRIu64
                           ", \"written\": %" PRIu64 ", \"state\": \"%s\"",
                           dump_every_ns, dump_keep, n_dumps,
                           !dump_every_ns ? "off" : icount_slice ? "on"
                           : "off (no qemu_plugin_icount_slice in this QEMU)");
    if (dump_ns != UINT64_MAX) {
        g_string_append_printf(s, ", \"this\": {\"guest_ns\": %" PRIu64 ", \"epoch\": %" PRIu64
                               ", \"icount\": %" PRIu64 "}", dump_ns, dump_ns / 1000000, icount);
    }
    g_string_append_printf(s, "},\n  \"sends\": {\"records\": %" PRIu64 ", \"dropped\": %" PRIu64
                           ", \"entries\": [", send_n, send_dropped);
    for (int k = 0; k < n_send; k++) g_string_append_printf(s, "%s%" PRIu64, k ? ", " : "", send_addr[k]);
    g_string_append_printf(s, "]},\n  \"msr_events\": %" PRIu64 ",\n  \"procs\": [", n_msr);
    GPtrArray *pa = sorted_values(procs, cmp_proc);
    for (guint i = 0; i < pa->len; i++) {
        Proc *p = g_ptr_array_index(pa, i);
        g_string_append_printf(s, "%s{\"proc\": %" PRIu64 ", \"first_ic\": %" PRIu64 ", \"switches\": %"
                               PRIu64 ", \"resyncs\": %" PRIu64 ", \"asids\": [", i ? ", " : "", p->proc,
                               p->first_ic, p->switches, p->resyncs);
        for (unsigned k = 0; k < p->n_asid; k++) g_string_append_printf(s, "%s%" PRIu64, k ? ", " : "", p->asids[k]);
        g_string_append(s, "], \"contextidr\": [");
        for (unsigned k = 0; k < p->n_ctxid; k++) g_string_append_printf(s, "%s%" PRIu64, k ? ", " : "", p->ctxids[k]);
        g_string_append(s, "]}");
    }
    g_ptr_array_free(pa, TRUE);
    g_string_append(s, "],\n  \"devices\": [");
    for (guint i = 0; i < dev_names->len; i++) {
        if (i) g_string_append(s, ", ");
        json_str(s, g_ptr_array_index(dev_names, i));
    }
    g_string_append(s, "]\n}\n");
    char *p = path_in(dir, "meta.json");
    char *tmp = g_strdup_printf("%s.tmp", p);
    FILE *f = fopen(tmp, "w");
    if (f) {
        fputs(s->str, f);
        fclose(f);
        rename(tmp, p);
    }
    g_free(tmp);
    g_free(p);
    g_string_free(s, TRUE);
}

/* The sorted tables (cov, edges, lastw, rbw, mmio) into DIR. Caller holds the lock. */
static Counts write_tables(const char *dir)
{
    Counts c = {0};
    if (want_cov) {
        GPtrArray *a = sorted_values(tbs, cmp_u64x2);
        TableOut f = open_table(dir, "cov.bin", "cov", sizeof(CovRec), 0);
        for (guint i = 0; f.f && i < a->len; i++) {
            TbInfo *t = g_ptr_array_index(a, i);
            if (!t->count) continue;
            CovRec r = { t->k.vaddr, t->size, t->ninsns, t->count, t->first_ic, t->last_ic, t->k.proc, {0} };
            memcpy(r.code, t->code, CODE_BYTES);
            fwrite(&r, sizeof r, 1, f.f);
            c.cov++;
        }
        close_table(&f, true, c.cov);
        g_ptr_array_free(a, TRUE);
    }
    if (want_edges) {
        GPtrArray *a = sorted_values(edges, cmp_edge);
        TableOut f = open_table(dir, "edges.bin", "edges", sizeof(EdgeRec), a->len);
        for (guint i = 0; f.f && i < a->len; i++) {
            Edge *e = g_ptr_array_index(a, i);
            EdgeRec r = { e->k.site, e->k.target, e->kind, e->site_size, e->count, e->first_ic, e->k.proc };
            fwrite(&r, sizeof r, 1, f.f);
        }
        c.edges = a->len;
        close_table(&f, false, 0);
        g_ptr_array_free(a, TRUE);
    }
    if (want_mem && lw_hi) {
        TableOut f = open_table(dir, "lastw.bin", "lastw", sizeof(LastwRec), 0);
        TableOut g = { NULL, NULL, NULL };
        TableOut wf = { NULL, NULL, NULL };
        if (want_writers) wf = open_table(dir, "writers.bin", "writers", sizeof(WriterRec), 0);
        if (want_rbw) g = open_table(dir, "rbw.bin", "rbw", sizeof(RbwRec), 0);
        for (uint64_t pg = 0; pg < lw_npages; pg++) {
            Word *w = lw_pages[pg];
            RWord *r = rb_pages[pg];
            for (unsigned i = 0; (w || r) && i < PAGE_WORDS; i++) {
                uint64_t addr = lw_lo + (pg << 12) + 4ull * i;
                if (w && w[i].count && f.f) {
                    LastwRec o = { addr, w[i].last_pc, w[i].last_val, w[i].last_ic, w[i].first_pc,
                                   w[i].first_ic, w[i].count, w[i].last_size, w[i].last_off, 0 };
                    fwrite(&o, sizeof o, 1, f.f);
                    c.lw++;
                    if (wf.f) {
                        WSet *ws = g_hash_table_lookup(wsets, GSIZE_TO_POINTER(addr));
                        for (uint32_t k = 0; ws && k < ws->n; k++) {
                            WEnt *e = &ws->e[k];
                            WriterRec wr = { addr, e->pc, e->last_val, e->first_ic, e->last_ic, e->count,
                                             e->size, e->off, 0 };
                            fwrite(&wr, sizeof wr, 1, wf.f);
                            c.writers++;
                        }
                    }
                }
                if (r && r[i].count && g.f) {
                    uint32_t flags = (w && w[i].count ? 1u : 0u) | (r[i].size & 0xFF) << 8;
                    RbwRec o = { addr, r[i].first_pc, r[i].first_ic, r[i].count, flags };
                    fwrite(&o, sizeof o, 1, g.f);
                    c.rbw++;
                }
            }
        }
        close_table(&f, true, c.lw);
        if (want_writers) close_table(&wf, true, c.writers);
        if (want_rbw) close_table(&g, true, c.rbw);
    }
    if (want_mem) {
        GPtrArray *a = sorted_values(mmios, cmp_u64p);
        TableOut f = open_table(dir, "mmio.bin", "mmio", sizeof(MmioRec), a->len);
        for (guint i = 0; f.f && i < a->len; i++) {
            Mmio *m = g_ptr_array_index(a, i);
            MmioRec r = { m->addr, m->phys, m->reads, m->writes, m->first_pc, m->last_pc, m->last_rval,
                          m->last_wval, m->first_ic, m->last_ic, m->dev, 0 };
            fwrite(&r, sizeof r, 1, f.f);
        }
        c.mmio = a->len;
        close_table(&f, false, 0);
        g_ptr_array_free(a, TRUE);
    }
    return c;
}

static uint64_t watch_records(void)
{
    uint64_t nw = 0;
    for (int i = 0; i < n_watch; i++) nw += watches[i].n;
    return nw;
}

static void remove_dir(const char *dir)
{
    GDir *d = g_dir_open(dir, 0, NULL);
    if (d) {
        const char *n;
        while ((n = g_dir_read_name(d))) {
            char *p = path_in(dir, n);
            unlink(p);
            g_free(p);
        }
        g_dir_close(d);
    }
    rmdir(dir);
}

/* One periodic dump: dumps/eEPOCH.tmp/ written completely, then renamed to dumps/eEPOCH/; the oldest
 * dumps beyond dump_keep are removed. Called from tb_exec; writes host files only. */
static void dump_now(uint64_t ns)
{
    g_mutex_lock(&lock);
    char *root = path_of("dumps");
    char *name = g_strdup_printf("e%06" PRIu64, ns / 1000000);
    char *dir = path_in(root, name);
    char *tmp = g_strdup_printf("%s.tmp", dir);
    if (g_file_test(dir, G_FILE_TEST_EXISTS)) goto out;    /* same epoch already dumped */
    remove_dir(tmp);
    if (g_mkdir_with_parents(tmp, 0755)) goto out;
    if (f_irq) fflush(f_irq);
    if (f_watch) fflush(f_watch);
    if (f_insn) fflush(f_insn);
    if (f_sends) fflush(f_sends);
    Counts c = write_tables(tmp);
    char *sp = path_in(tmp, "streams.txt");
    FILE *sf = fopen(sp, "w");
    if (sf) {
        fprintf(sf, "irq %" PRIu64 "\nwatch %" PRIu64 "\ninsn %" PRIu64 "\nsends %" PRIu64 "\n", irq_n,
                watch_records(), insn_n, send_n);
        fclose(sf);
    }
    g_free(sp);
    n_dumps++;
    write_meta(tmp, false, &c, ns);
    if (rename(tmp, dir) == 0) {
        g_queue_push_tail(&dump_names, g_strdup(dir));
        while (g_queue_get_length(&dump_names) > dump_keep) {
            char *old = g_queue_pop_head(&dump_names);
            remove_dir(old);
            g_free(old);
        }
    }
out:
    g_free(tmp);
    g_free(dir);
    g_free(name);
    g_free(root);
    g_mutex_unlock(&lock);
}

static void plugin_exit A6700_EXIT_CB_PARAMS(p)
{
    g_mutex_lock(&lock);
    Counts c = write_tables(out_dir);
    insn_flush();
    close_stream(f_insn, insn_n);
    f_insn = NULL;
    close_stream(f_irq, irq_n);
    f_irq = NULL;
    close_stream(f_watch, watch_records());
    f_watch = NULL;
    close_stream(f_sends, send_n);
    f_sends = NULL;
    write_meta(out_dir, true, &c, UINT64_MAX);
    g_mutex_unlock(&lock);
}

/* ---- arguments -------------------------------------------------------------------------------- */
static bool parse_u64(const char *s, uint64_t *v)
{
    char *end;
    errno = 0;
    unsigned long long x = strtoull(s, &end, 0);
    if (errno || end == s || *end) return false;
    *v = x;
    return true;
}

static bool parse_hex(const char *s, uint64_t *v)
{
    char *end;
    errno = 0;
    unsigned long long x = strtoull(s, &end, 16);
    if (errno || end == s || *end) return false;
    *v = x;
    return true;
}

static bool parse_watch(const char *spec)
{
    if (n_watch >= MAX_WATCH) return false;
    Watch *w = &watches[n_watch];
    g_strlcpy(w->spec, spec, sizeof w->spec);
    const char *s = spec;
    if (!strncmp(s, "cp:", 3) || !strncmp(s, "ap:", 3)) {
        if ((s[0] == 'a') != side_ap) {
            fprintf(stderr, "window_trace: watch %s names the other side\n", spec);
            return false;
        }
        s += 3;
    }
    char buf[64];
    g_strlcpy(buf, s, sizeof buf);
    char *plus = strchr(buf, '+'), *colon = strrchr(buf, ':');
    if (!plus || !colon || colon < plus) return false;
    *plus = 0;
    *colon = 0;
    uint64_t lo, len;
    if (!parse_hex(buf, &lo) || !parse_u64(plus + 1, &len) || !len) return false;
    const char *m = colon + 1;
    w->rw = !strcmp(m, "r") ? 1 : !strcmp(m, "w") ? 2 : !strcmp(m, "rw") ? 3 : 0;
    if (!w->rw) return false;
    w->lo = lo;
    w->hi = lo + len;
    n_watch++;
    return true;
}

static bool on_off(const char *v, bool *out)
{
    if (!strcmp(v, "on")) { *out = true; return true; }
    if (!strcmp(v, "off")) { *out = false; return true; }
    return false;
}

QEMU_PLUGIN_EXPORT int qemu_plugin_install(qemu_plugin_id_t id, const qemu_info_t *info,
                                           int argc, char **argv)
{
    GString *a = g_string_new("");
    const char *lastw_arg = NULL;
    /* side= first: watch= and the lastw default depend on it */
    for (int i = 0; i < argc; i++) {
        if (!strncmp(argv[i], "side=", 5)) {
            if (strcmp(argv[i] + 5, "cp") && strcmp(argv[i] + 5, "ap")) {
                fprintf(stderr, "window_trace: side must be cp or ap\n");
                return -1;
            }
            side_ap = !strcmp(argv[i] + 5, "ap");
        }
    }
    for (int i = 0; i < argc; i++) {
        g_string_append_printf(a, "%s%s", i ? "," : "", argv[i]);
        char *eq = strchr(argv[i], '=');
        if (!eq) { fprintf(stderr, "window_trace: bad arg %s\n", argv[i]); return -1; }
        *eq = 0;
        const char *k = argv[i], *v = eq + 1;
        bool ok = true;
        if (!strcmp(k, "out")) out_dir = g_strdup(v);
        else if (!strcmp(k, "side")) ok = true;
        else if (!strcmp(k, "cov")) ok = on_off(v, &want_cov);
        else if (!strcmp(k, "edges")) ok = on_off(v, &want_edges);
        else if (!strcmp(k, "mem")) ok = on_off(v, &want_mem);
        else if (!strcmp(k, "rbw")) ok = on_off(v, &want_rbw);
        else if (!strcmp(k, "lastw")) lastw_arg = v;
        else if (!strcmp(k, "lastw_phys")) { lastw_arg = v; lw_phys = true; }
        else if (!strcmp(k, "writers")) ok = on_off(v, &want_writers);
        else if (!strcmp(k, "writers_cap")) ok = parse_u64(v, &wsets_cap);
        else if (!strcmp(k, "lastw_max_mb")) {
            uint64_t mb = 0;
            ok = parse_u64(v, &mb);
            lw_max_bytes = mb << 20;
        } else if (!strcmp(k, "gicc")) ok = parse_hex(v, &gicc);
        else if (!strcmp(k, "gicd")) ok = parse_hex(v, &gicd);
        else if (!strcmp(k, "watch")) ok = parse_watch(v);
        else if (!strcmp(k, "watch_cap")) ok = parse_u64(v, &watch_cap);
        else if (!strcmp(k, "irq_cap")) ok = parse_u64(v, &irq_cap);
        else if (!strcmp(k, "insn_cap")) ok = parse_u64(v, &insn_cap);
        else if (!strcmp(k, "insn_from_ns")) ok = parse_u64(v, &in_from_ns);
        else if (!strcmp(k, "insn_to_ns")) ok = parse_u64(v, &in_to_ns);
        else if (!strcmp(k, "dump_every")) {
            uint64_t ep = 0;
            ok = parse_u64(v, &ep);
            dump_every_ns = ep * 1000000ull;
        } else if (!strcmp(k, "dump_keep")) ok = parse_u64(v, &dump_keep) && dump_keep > 0;
        else if (!strcmp(k, "send")) {
            ok = n_send < MAX_SEND && parse_hex(v, &send_addr[n_send]);
            if (ok) send_addr[n_send++] &= side_ap ? ~0ull : ~1ull;     /* Thumb bit */
        } else if (!strcmp(k, "send_cap")) ok = parse_u64(v, &send_cap);
        else if (!strcmp(k, "insn")) {
            char buf[64];
            g_strlcpy(buf, v, sizeof buf);
            char *dash = strchr(buf, '-');
            ok = dash != NULL;
            if (ok) {
                *dash = 0;
                ok = parse_hex(buf, &in_lo) && parse_hex(dash + 1, &in_hi) && in_hi > in_lo;
            }
        }
        else { fprintf(stderr, "window_trace: unknown arg %s\n", k); return -1; }
        if (!ok) { fprintf(stderr, "window_trace: bad value %s=%s\n", k, v); return -1; }
        *eq = '=';
    }
    args_text = g_string_free(a, FALSE);
    if (!out_dir) { fprintf(stderr, "window_trace: out=DIR required\n"); return -1; }
    if (g_mkdir_with_parents(out_dir, 0755)) {
        fprintf(stderr, "window_trace: cannot create %s\n", out_dir);
        return -1;
    }
    if (lastw_arg && !strcmp(lastw_arg, "off")) {
        lw_given = true;
    } else if (lastw_arg) {
        char buf[64];
        g_strlcpy(buf, lastw_arg, sizeof buf);
        char *dash = strchr(buf, '-');
        if (!dash) { fprintf(stderr, "window_trace: lastw=LO-HI|off\n"); return -1; }
        *dash = 0;
        if (!parse_hex(buf, &lw_lo) || !parse_hex(dash + 1, &lw_hi) || lw_hi <= lw_lo) {
            fprintf(stderr, "window_trace: lastw=LO-HI|off\n");
            return -1;
        }
        lw_given = true;
    } else if (!side_ap) {
        lw_lo = 0;
        lw_hi = 0x10000000;                 /* CP DRAM (sony-a6700-cp.c cp_ram[0]) */
    }
    lw_lo &= ~0xFFFull;
    lw_hi = (lw_hi + 0xFFF) & ~0xFFFull;
    if (!want_mem) lw_hi = 0;
    if (lw_hi) {
        lw_npages = (lw_hi - lw_lo) >> 12;
        lw_pages = g_new0(Word *, lw_npages);
        rb_pages = g_new0(RWord *, lw_npages);
    }
    if (want_writers) {
        if (!lw_hi) { fprintf(stderr, "window_trace: writers=on needs a lastw range\n"); return -1; }
        wsets = g_hash_table_new(g_direct_hash, g_direct_equal);
    }
    tbs = g_hash_table_new(tbkey_hash, tbkey_eq);
    edges = g_hash_table_new(edge_hash, edge_eq);
    procs = g_hash_table_new(g_int64_hash, g_int64_equal);
    for (int i = 0; i < MAX_VCPUS; i++) cur_proc[i] = side_ap ? PROC_UNKNOWN : PROC_KERNEL;
    icount_slice = (icount_slice_fn)dlsym(RTLD_DEFAULT, "qemu_plugin_icount_slice");
    if (dump_every_ns && !icount_slice) {
        fprintf(stderr, "window_trace: dump_every needs qemu_plugin_icount_slice (a6700 icount patch); "
                "periodic dumps are off (meta.json \"dump\")\n");
    }
    mmios = g_hash_table_new(g_direct_hash, g_direct_equal);
    dev_ids = g_hash_table_new(g_direct_hash, g_direct_equal);
    dev_names = g_ptr_array_new();
    if (want_mem && (gicc != UINT64_MAX || gicd != UINT64_MAX)) {
        f_irq = open_stream("irq.bin", "irq", sizeof(IrqRec));
    }
#if QEMU_PLUGIN_VERSION >= 5
    if (!f_irq) f_irq = open_stream("irq.bin", "irq", sizeof(IrqRec));
    qemu_plugin_register_vcpu_discon_cb(id, QEMU_PLUGIN_DISCON_INTERRUPT | QEMU_PLUGIN_DISCON_EXCEPTION,
                                        discon_cb, NULL);
#endif
    if (in_hi) {
        if (side_ap) { fprintf(stderr, "window_trace: insn= is side=cp only\n"); return -1; }
        if (!want_mem) { fprintf(stderr, "window_trace: insn= needs mem=on\n"); return -1; }
        f_insn = open_stream("insn.bin", "insn", sizeof(InsnRec));
        in_window_ok = icount_slice != NULL;
    }
    if (want_mem && n_watch) f_watch = open_stream("watch.bin", "watch", sizeof(WatchRec));
    if (n_send) f_sends = open_stream("sends.bin", "sends", sizeof(SendRec));
    Counts zero = {0};
    write_meta(out_dir, false, &zero, UINT64_MAX);
    qemu_plugin_register_vcpu_tb_trans_cb(id, tb_trans A6700_REG_UDATA);
    qemu_plugin_register_atexit_cb(id, plugin_exit, NULL);
    return 0;
}
