/*
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Sony ILCE-6700 (BIONZ XR, CXD90057) first-boot machine - research scaffold.
 *
 * Every address below comes from the camera's own device tree (cxd90057.dtb read from
 * /setting, evidence E9201): DRAM at 0x4_0000_0000, GIC-400 (GICv2) at 0xF13A1000,
 * five PL011 UARTs from 0xF1000000, generic timer at 2 MHz. The SoC register blocks
 * (SCU, clocks, resets, DMA, USB, PCIe, ...) are NOT modelled: the whole 0xF0000000 and
 * 0xFE000000 windows are unimplemented devices that read as zero and log each access
 * (-d unimp), so the first register contract the kernel needs can be discovered.
 * The kernel image starts at EL3 (it programs VBAR_EL3/SCR_EL3 itself), hence
 * secure_boot. This file is not a verified model of the SoC.
 */

#include "qemu/osdep.h"
#include "a6700-qemu-compat.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "chardev/char-fe.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/error-report.h"
#include "hw/boards.h"
#include "hw/irq.h"
#include "hw/loader.h"
#include "system/device_tree.h"
#include <libfdt.h>
#include "hw/char/pl011.h"
#include "hw/intc/arm_gic.h"
#include "hw/intc/arm_gic_common.h"
#include "hw/misc/unimp.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "migration/blocker.h"
#include "migration/qemu-file-types.h"
#include "ui/console.h"
#include "ui/surface.h"
#include "ui/pixel_ops.h"
#include "hw/sd/sd.h"
#include "hw/sd/sdhci.h"
#include "system/runstate.h"
#include "exec/address-spaces.h"
#include "system/system.h"
#include "system/blockdev.h"
#include "system/block-backend.h"
#include "target/arm/cpu.h"
#include "target/arm/gtimer.h"
#include "a6700-layout.h"     /* before any header that calls vmstate_register() */
#include "a6700-timebase.h"
#include "a6700-runctl.h"
#include "a6700-uart-tap.h"
#include "a6700-logrl.h"

/*
 * F-130: in a lockstep run every AP machine line written from this file carries the epoch, appended
 * as " epoch=N" (the F-103 form), so model.log lines of two runs can be placed against each other and
 * against the CP gate epochs.  Lines that already name their epoch, and runs without the lockstep time
 * base, are left as they were.  Pieces are collected up to their newline; the headers above keep the
 * plain error_printf.
 */
static GString *a6700_eline;

static void G_GNUC_PRINTF(1, 2) a6700_error_printf(const char *fmt, ...)
{
    va_list ap;
    char *text;
    const char *p, *nl;

    va_start(ap, fmt);
    text = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    if (!a6700_eline) {
        a6700_eline = g_string_new(NULL);
    }
    for (p = text; (nl = strchr(p, '\n')) != NULL; p = nl + 1) {
        g_string_append_len(a6700_eline, p, nl - p);
        if (a6700_bar.tb && a6700_eline->len && !strstr(a6700_eline->str, " epoch=")) {
            g_string_append_printf(a6700_eline, " epoch=%" PRIu64, a6700_bar_epoch());
        }
        (error_printf)("%s\n", a6700_eline->str);
        g_string_truncate(a6700_eline, 0);
    }
    g_string_append(a6700_eline, p);
    g_free(text);
}
#define error_printf a6700_error_printf

#define A6700_RAM_BASE      0x400000000ULL
#define A6700_GIC_DIST      0xF13A1000ULL
#define A6700_GIC_CPU       0xF13A2000ULL
#define A6700_UART0         0xF1000000ULL
#define A6700_UART_STRIDE   0x1000ULL
#define A6700_NUM_UARTS     5
#define A6700_NUM_SPI       448
#define A6700_NUM_IRQS      (A6700_NUM_SPI + 32)   /* GIC num-irq: SPIs + 32 internal */
#define A6700_UART_SPI0     0xDA         /* DT: <0 0xda 4> for serial@f1000000 */

/* DT timer interrupts: <1 13>, <1 14>, <1 11>, <1 10> -> PPI numbers. */
#define PPI_TIMER_S_EL1     13
#define PPI_TIMER_NS_EL1    14
#define PPI_TIMER_VIRT      11
#define PPI_TIMER_NS_EL2    10

#define A6700_KERNEL_OFFSET 0x80000ULL      /* text_offset of the arm64 Image header */
#define A6700_INITRD_OFFSET 0x10000000ULL
#define A6700_DTB_OFFSET    0x2000ULL           /* the image's own EL3 stub hands the kernel RAM_BASE+0x2000 */
/*
 * The DT has cpu-release-addr = 0 (the camera's boot loader patches it). The Image's own EL3
 * stub parks every CPU with MPIDR.Aff0 != 0 in a wfe loop polling the zero-initialised word at
 * image offset 0x60ee50 (found by disassembly) and then enters secondary_holding_pen, so that
 * word is the release address.
 */
#define A6700_CPU_RELEASE_ADDR (A6700_RAM_BASE + A6700_KERNEL_OFFSET + 0x60ee50ULL)

/*
 * The image enters at EL3, which arm_load_kernel() refuses for AArch64. A tiny reset
 * trampoline at address 0 (the CPU reset vector, RVBAR = 0) therefore sets x0 = DTB and
 * jumps to the Image, with the CPU left in its reset exception level (EL3).
 */
static void a6700_load_boot(MachineState *machine)
{
    hwaddr kernel = A6700_RAM_BASE + A6700_KERNEL_OFFSET;
    hwaddr initrd = A6700_RAM_BASE + A6700_INITRD_OFFSET;
    hwaddr dtb = A6700_RAM_BASE + A6700_DTB_OFFSET;
    int64_t size;
    uint32_t code[16] = { 0 };
    uint64_t *literals = (uint64_t *)&code[8];

    if (!machine->kernel_filename) {
        error_report("sony-a6700: -kernel is required");
        exit(1);
    }
    size = A6700_LOAD_IMAGE_TARGPHYS(machine->kernel_filename, kernel,
                               machine->ram_size - A6700_KERNEL_OFFSET);
    if (size < 0) {
        error_report("sony-a6700: cannot load kernel %s", machine->kernel_filename);
        exit(1);
    }
    if (machine->dtb) {
        int fdt_size;
        void *fdt = load_device_tree(machine->dtb, &fdt_size);

        if (!fdt) {
            error_report("sony-a6700: cannot load device tree %s", machine->dtb);
            exit(1);
        }
        qemu_fdt_setprop_sized_cells(fdt, "/memory@400000000", "reg", 2,
                                     A6700_RAM_BASE, 2, machine->ram_size);
        for (unsigned n = 1; n < 4; n++) {
            char *cpu = g_strdup_printf("/cpus/cpu@%u", n);

            qemu_fdt_setprop_u64(fdt, cpu, "cpu-release-addr", A6700_CPU_RELEASE_ADDR);
            g_free(cpu);
        }
        if (machine->kernel_cmdline) {
            qemu_fdt_setprop_string(fdt, "/chosen", "bootargs", machine->kernel_cmdline);
        }
        if (machine->initrd_filename) {
            int64_t isize = A6700_LOAD_IMAGE_TARGPHYS(machine->initrd_filename, initrd,
                                                machine->ram_size - A6700_INITRD_OFFSET);

            if (isize < 0) {
                error_report("sony-a6700: cannot load initrd");
                exit(1);
            }
            qemu_fdt_setprop_u64(fdt, "/chosen", "linux,initrd-start", initrd);
            qemu_fdt_setprop_u64(fdt, "/chosen", "linux,initrd-end", initrd + isize);
        }
        fdt_size = fdt_totalsize(fdt);   /* the property edits above may have grown it */
        rom_add_blob_fixed_as("a6700.dtb", fdt, fdt_size, dtb, &address_space_memory);
    }
    {
        MemoryRegion *bootrom = g_new(MemoryRegion, 1);

        memory_region_init_rom(bootrom, NULL, "a6700.bootrom", 0x1000, &error_fatal);
        memory_region_add_subregion(get_system_memory(), 0, bootrom);
    }
    code[0] = 0x58000100;   /* ldr x0, [pc, #0x20]  -> DTB address   */
    code[1] = 0x58000121;   /* ldr x1, [pc, #0x24]  -> kernel entry  */
    code[2] = 0xaa1f03e2;   /* mov x2, xzr                           */
    code[3] = 0xaa1f03e3;   /* mov x3, xzr                           */
    code[4] = 0xd61f0020;   /* br  x1                                */
    literals[0] = dtb;
    literals[1] = kernel;
    rom_add_blob_fixed_as("a6700.reset", code, sizeof(code), 0, &address_space_memory);
}


/* arm,pl330 DMA controllers from the device tree: mdma@F1056000 (disabled in the DT, SPI 0x50..)
 * and mdma@F1057000 (enabled, SPI 0x71..0x78). The first interrupt is wired to the abort line and
 * every event line; the real event-to-SPI split of the SoC is not known yet. */
static void a6700_create_pl330(MemoryRegion *dma, DeviceState *gic, hwaddr base, unsigned spi0,
                               bool dmaend_flush)
{
    DeviceState *dev = qdev_new("pl330");
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    unsigned i;

    /*
     * E9441 opt-in (machine property pl330-dmaend-flush, default off): DMAEND discards the
     * channel's leftover MFIFO data as the DMA-330 TRM specifies, instead of QEMU's stall.
     * dma330.ko's LDEC input program over-reads its tail burst (504 bytes loaded, 384
     * stored, E9441), which locks QEMU's channel up at DMAEND.
     */
    if (dmaend_flush) {
        qdev_prop_set_bit(dev, "x-a6700-dmaend-flush", true);
    }

    qdev_prop_set_uint32(dev, "num_chnls", 8);
    qdev_prop_set_uint8(dev, "num_periph_req", 32);
    qdev_prop_set_uint8(dev, "num_events", 8);
    qdev_prop_set_uint8(dev, "data_width", 64);
    /*
     * The Linux driver starts channels non-secure (DMAGO ns bit) and its microcode waits for
     * peripheral 0 (DMAWFP) and signals event 7 (DMASEV); QEMU faults both unless the
     * controller's non-secure peripheral/interrupt masks allow them (E9202 4d). Assumption:
     * the camera's boot code leaves every peripheral and event non-secure.
     */
    qdev_prop_set_uint32(dev, "PNS", 0xFFFFFFFF);
    qdev_prop_set_uint32(dev, "INS", 0xFFFFFFFF);
    qdev_prop_set_uint8(dev, "mgr_ns_at_rst", 1);
    object_property_set_link(OBJECT(dev), "memory", OBJECT(dma), &error_abort);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, base);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(gic, spi0));
    for (i = 0; i < 8; i++) {
        sysbus_connect_irq(sbd, i + 1, qdev_get_gpio_in(gic, spi0 + i));
    }
}


/*
 * Small stateful register blocks, from Sony's GPL kernel source for this body
 * (drivers/udif/mach-cxd900xx/include/mach/platform.h, regs-scu.h, regs-ddrc.h and the
 * dwc3/pcie PHY drivers):
 *  - SCU at 0xF1388000: 16-byte groups of {DATA +0x0, SET +0x4, CLR +0x8}; CLKEN(ch)=+ch*16,
 *    PLL(ch)=+0x100+ch*4, CLKSEL(ch)=+0x200+ch*16, RESET(ch)=+0x300+ch*16.
 *  - DDRC(0..3) at 0xF105A000 + 0x1000*n: INTSTAT is DDR_CTL(275) = +0x44C; the mode-register
 *    write (bit 26) and low-power-command (bit 5) completions are reported as done.
 *  - USB PHY CFGR0 at 0xF1080020 (assumed base, see dwc3 cxd-phy.c): bit 18 SRAM_INIT_DONE.
 * Everything else in the SoC windows stays an unimplemented device.
 */
#define A6700_CRYPT_EMMC_BASE 0xF10E0000 /* observed: crypt-emmc.ko register accesses */
#define A6700_CRYPT_WINDOW_BASE 0xF8000000ULL
#define A6700_CRYPT_WINDOW_SIZE (64 * MiB)

/*
 * Snapshot state of the non-qdev models (RUN_TERMINATION_PLAN P4, E9396):
 * regs blocks, pcie-ep/phy, pciedma and the cp-stub/cp-peer.  A blob saves
 * the whole model struct as raw bytes, then its heap buffers, then its
 * timers, so no field is dropped (counters, ack bounds and ring cursors are
 * all guest-visible through the replies they gate).  Raw bytes are valid only
 * for the identical QEMU binary: the snapshot manifest pins the binary
 * SHA-256 and refuses any other one, and the stream carries the struct size
 * and the buffer sizes, so a different layout fails the load instead of
 * restoring garbage.  Host handles inside the struct (MemoryRegion, qemu_irq,
 * QEMUTimer and object/buffer pointers) are `keep` ranges: their live values
 * survive the load.  RULE: a new pointer or host-handle field in a model
 * registered here must be added to its keep list.  Pointers that are only
 * compared, never dereferenced (cp-stub `*_why_seen`, log throttles), are
 * restored raw on purpose: a stale value only re-logs a first trip.
 */
#define A6700_SNAP_MAX 24

typedef struct A6700SnapRange {
    size_t off, len;
} A6700SnapRange;

typedef struct A6700SnapBlob {
    void *obj;
    uint32_t size;
    A6700SnapRange keep[A6700_SNAP_MAX];
    unsigned nkeep;
    struct {
        void *ptr;
        uint32_t len;
    } buf[A6700_SNAP_MAX];
    unsigned nbuf;
    QEMUTimer *timer[4];
    unsigned ntimer;
} A6700SnapBlob;

#define A6700_SNAP_FIELD(type, field) \
    ((A6700SnapRange){ offsetof(type, field), sizeof(((type *)0)->field) })

static int a6700_snap_put(QEMUFile *f, void *pv, size_t size,
                          const VMStateField *field, JSONWriter *vmdesc)
{
    A6700SnapBlob *b = pv;
    unsigned i;

    qemu_put_be32(f, b->size);
    qemu_put_buffer(f, b->obj, b->size);
    qemu_put_be32(f, b->nbuf);
    for (i = 0; i < b->nbuf; i++) {
        uint32_t len = b->buf[i].ptr ? b->buf[i].len : 0;

        qemu_put_be32(f, len);
        if (len) {
            qemu_put_buffer(f, b->buf[i].ptr, len);
        }
    }
    qemu_put_be32(f, b->ntimer);
    for (i = 0; i < b->ntimer; i++) {
        timer_put(f, b->timer[i]);
    }
    return 0;
}

static int a6700_snap_get(QEMUFile *f, void *pv, size_t size,
                          const VMStateField *field)
{
    A6700SnapBlob *b = pv;
    g_autofree uint8_t *tmp = NULL;
    uint32_t n;
    unsigned i;

    n = qemu_get_be32(f);
    if (n != b->size) {
        error_report("a6700-snap %s: struct size %u in the stream, %u here "
                     "(different QEMU binary); refusing the load",
                     field->name, n, b->size);
        return -EINVAL;
    }
    tmp = g_malloc(b->size);
    qemu_get_buffer(f, tmp, b->size);
    for (i = 0; i < b->nkeep; i++) {
        memcpy(tmp + b->keep[i].off, (uint8_t *)b->obj + b->keep[i].off,
               b->keep[i].len);
    }
    n = qemu_get_be32(f);
    if (n != b->nbuf) {
        error_report("a6700-snap: %u buffers in the stream, %u here", n, b->nbuf);
        return -EINVAL;
    }
    for (i = 0; i < b->nbuf; i++) {
        uint32_t want = b->buf[i].ptr ? b->buf[i].len : 0;

        n = qemu_get_be32(f);
        if (n != want) {
            error_report("a6700-snap: buffer %u is %u bytes in the stream, "
                         "%u here", i, n, want);
            return -EINVAL;
        }
        if (n) {
            qemu_get_buffer(f, b->buf[i].ptr, n);
        }
    }
    n = qemu_get_be32(f);
    if (n != b->ntimer) {
        error_report("a6700-snap: %u timers in the stream, %u here", n, b->ntimer);
        return -EINVAL;
    }
    for (i = 0; i < b->ntimer; i++) {
        timer_get(f, b->timer[i]);
    }
    if (qemu_file_get_error(f)) {
        return qemu_file_get_error(f);
    }
    memcpy(b->obj, tmp, b->size);
    return 0;
}

static const VMStateInfo a6700_snap_info = {
    .name = "a6700-snap-blob",
    .get = a6700_snap_get,
    .put = a6700_snap_put,
};

static const VMStateField a6700_snap_fields[] = {
    {
        .name = "blob",
        .info = &a6700_snap_info,
        .flags = VMS_SINGLE,
        .offset = 0,
        .size = sizeof(A6700SnapBlob),
    },
    VMSTATE_END_OF_LIST()
};

/* Register `obj` (size bytes) as section `name`/`instance`; add keeps, buffers, timers before the first save. */
static A6700SnapBlob *a6700_snap_register(const char *name, int instance,
                                          void *obj, size_t size)
{
    A6700SnapBlob *b = g_new0(A6700SnapBlob, 1);
    VMStateDescription *vmsd = g_new0(VMStateDescription, 1);

    vmsd->name = g_strdup(name);
    vmsd->version_id = 1;
    vmsd->minimum_version_id = 1;
    vmsd->fields = a6700_snap_fields;
    b->obj = obj;
    b->size = size;
    vmstate_register(NULL, instance, vmsd, b);
    return b;
}

static void a6700_snap_keep(A6700SnapBlob *b, A6700SnapRange r)
{
    assert(b->nkeep < A6700_SNAP_MAX);
    b->keep[b->nkeep++] = r;
}

static void a6700_snap_buf(A6700SnapBlob *b, void *ptr, uint32_t len)
{
    assert(b->nbuf < A6700_SNAP_MAX);
    b->buf[b->nbuf].ptr = ptr;
    b->buf[b->nbuf].len = len;
    b->nbuf++;
}

static void a6700_snap_timer(A6700SnapBlob *b, QEMUTimer *t)
{
    assert(b->ntimer < ARRAY_SIZE(b->timer));
    b->timer[b->ntimer++] = t;
}

/* Layout descriptor entry of one blob (a6700-layout.h): what the stream checks, plus the keeps. */
static void a6700_snap_describe(FILE *f, void *opaque)
{
    A6700SnapBlob *b = opaque;
    unsigned i;

    fprintf(f, "\"size\":%u,\"keep\":[", b->size);
    for (i = 0; i < b->nkeep; i++) {
        fprintf(f, "%s[%zu,%zu]", i ? "," : "", b->keep[i].off, b->keep[i].len);
    }
    fprintf(f, "],\"bufs\":[");
    for (i = 0; i < b->nbuf; i++) {
        fprintf(f, "%s%u", i ? "," : "", b->buf[i].ptr ? b->buf[i].len : 0);
    }
    fprintf(f, "],\"timers\":%u", b->ntimer);
}

typedef struct A6700CryptWindow {
    MemoryRegion mr;
    uint8_t *buf;
    uint32_t size;
    bool armed_write;         /* CTRL +0x0 bit 0 set and bit 5 (write direction) set */
    uint64_t filled;          /* highest byte end written by any master since arming */
    uint32_t need;            /* LENGTH +0x24 of the current operation (diagnostic) */
} A6700CryptWindow;

typedef struct A6700Regs {
    MemoryRegion mr;
    hwaddr base;
    bool setclr;
    bool pcie_rtsta_w1c;        /* opt-in pcie-rtsta-w1c, DBI root status only */
    bool pcie_link_gen3;        /* opt-in pcie-link-gen3, DBI link cap/status only */
    uint32_t *r;
    A6700CryptWindow *crypt_window; /* non-NULL only for A6700_CRYPT_EMMC_BASE */
} A6700Regs;

/*
 * Opt-in model of the crypt-eMMC staging window (`crypt-window-wait`).
 *
 * On the camera the window at 0xF8000000 is a flow-controlled FIFO: emmc.ko
 * writes the SDHCI command register before it starts the DMA330 move that fills
 * the window, and the card-bound ADMA read stalls until the data arrives. Here
 * the same bytes are stored in a plain buffer, but writes are counted so the
 * SDHCI can defer a card-bound descriptor until the producer has filled the
 * requested range. The default machine keeps the previous RAM-backed window and
 * does not wire the callback, so its behaviour is unchanged.
 */
static void a6700_crypt_window_arm(A6700CryptWindow *s, uint32_t ctrl)
{
    s->armed_write = (ctrl & BIT(0)) && (ctrl & BIT(5));
    s->filled = 0;
}

static bool a6700_crypt_window_contains(void *opaque, uint64_t addr,
                                        uint32_t len)
{
    A6700CryptWindow *s = opaque;
    uint64_t off;

    if (addr < A6700_CRYPT_WINDOW_BASE) {
        return false;
    }
    off = addr - A6700_CRYPT_WINDOW_BASE;
    return off < s->size && len <= s->size - off;
}

static bool a6700_crypt_window_ready(void *opaque, uint64_t addr, uint32_t len)
{
    A6700CryptWindow *s = opaque;
    uint64_t off;

    if (!s->armed_write) {
        return true;
    }
    if (addr < A6700_CRYPT_WINDOW_BASE ||
        addr - A6700_CRYPT_WINDOW_BASE >= s->size) {
        return true;
    }
    off = addr - A6700_CRYPT_WINDOW_BASE;
    if (len > s->size - off) {
        return false;
    }
    return s->filled >= off + len;
}

static uint64_t a6700_crypt_window_read(void *opaque, hwaddr off, unsigned size)
{
    A6700CryptWindow *s = opaque;
    uint64_t v = 0;

    if (off + size > s->size) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "a6700-crypt-window: read beyond window +0x%" HWADDR_PRIx
                      " size %u\n", off, size);
        return 0;
    }
    switch (size) {
    case 1:
        v = ldub_p(s->buf + off);
        break;
    case 2:
        v = lduw_le_p(s->buf + off);
        break;
    case 4:
        v = ldl_le_p(s->buf + off);
        break;
    case 8:
        v = ldq_le_p(s->buf + off);
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "a6700-crypt-window: unsupported read size %u\n", size);
        break;
    }
    return v;
}

static void a6700_crypt_window_write(void *opaque, hwaddr off, uint64_t val,
                                     unsigned size)
{
    A6700CryptWindow *s = opaque;

    if (off + size > s->size) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "a6700-crypt-window: write beyond window +0x%" HWADDR_PRIx
                      " size %u\n", off, size);
        return;
    }
    switch (size) {
    case 1:
        stb_p(s->buf + off, val);
        break;
    case 2:
        stw_le_p(s->buf + off, val);
        break;
    case 4:
        stl_le_p(s->buf + off, val);
        break;
    case 8:
        stq_le_p(s->buf + off, val);
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "a6700-crypt-window: unsupported write size %u\n", size);
        return;
    }
    if (s->armed_write && off + size > s->filled) {
        s->filled = off + size;
    }
}

static const MemoryRegionOps a6700_crypt_window_ops = {
    .read = a6700_crypt_window_read,
    .write = a6700_crypt_window_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 8 },
};

static int a6700_crypt_window_pre_load(void *opaque)
{
    A6700CryptWindow *s = opaque;

    g_free(s->buf);
    s->buf = NULL;
    return 0;
}

static int a6700_crypt_window_post_load(void *opaque, int version_id)
{
    A6700CryptWindow *s = opaque;

    if (s->size != A6700_CRYPT_WINDOW_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "a6700-crypt-window: unexpected migrated size %u\n",
                      s->size);
        return -EINVAL;
    }
    return 0;
}

static const VMStateDescription vmstate_a6700_crypt_window = {
    .name = "a6700-crypt-window",
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_load = a6700_crypt_window_pre_load,
    .post_load = a6700_crypt_window_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(size, A6700CryptWindow),
        VMSTATE_VBUFFER_ALLOC_UINT32(buf, A6700CryptWindow, 0, NULL, size),
        VMSTATE_BOOL(armed_write, A6700CryptWindow),
        VMSTATE_UINT64(filled, A6700CryptWindow),
        VMSTATE_UINT32(need, A6700CryptWindow),
        VMSTATE_END_OF_LIST()
    }
};

static A6700CryptWindow *a6700_create_crypt_window(MemoryRegion *sysmem)
{
    A6700CryptWindow *s = g_new0(A6700CryptWindow, 1);

    s->size = A6700_CRYPT_WINDOW_SIZE;
    s->buf = g_malloc0(s->size);
    memory_region_init_io(&s->mr, NULL, &a6700_crypt_window_ops, s,
                          "a6700.crypt-window", s->size);
    memory_region_add_subregion(sysmem, A6700_CRYPT_WINDOW_BASE, &s->mr);
    vmstate_register(NULL, (int)(A6700_CRYPT_WINDOW_BASE >> 12),
                     &vmstate_a6700_crypt_window, s);
    return s;
}

/*
 * E9453 sd-card-detect (opt-in): mcmn_drv.ko card detect for root 0x20 (mmca, bound to
 * /nondev/rm2 by Backup key 0xD9013E = 2) reads the ioremapped word PA 0xF1388F44
 * (mcmnd_insmedia_arch_init) and returns bit 24 raw (FUN_0010ffa0 kind 1, not inverted);
 * the caller maps raw 0 to media code 3 (SD inserted) and raw 1 to 0 (none)
 * (FUN_001104a8, via case 6 of mcmnd_insmedia_checkinsertedmedia for slot 2 = mmca | 0xb0),
 * so the line is active low.  Write protect for mmca is bit 25 (getwpsw: protected when raw
 * != 0) [O].  With the property the word reads bits 24 and 25 as 0 (inserted, not
 * protected); without it the SCU RAM value (0 unless written, which also reads as
 * inserted).  The first reads are logged.
 */
#define A6700_SCU_MEDIA_DETECT 0xF1388F44
static bool a6700_sd_detect;
static unsigned a6700_sd_detect_reads;

/* E9453: pass-through of the removable SDHCI interrupt (SPI 180) that logs the first raises. */
static qemu_irq a6700_sd_irq_out;
static unsigned a6700_sd_irq_raises;

static void a6700_sd_irq_set(void *opaque, int n, int level)
{
    if (level) {
        a6700_sd_irq_raises++;
        if (a6700_sd_irq_raises <= 8 ||
            !(a6700_sd_irq_raises & (a6700_sd_irq_raises - 1))) {
            qemu_log_mask(LOG_UNIMP, "a6700-sd: SDHCI 0xF10D2000 IRQ (SPI 180) raise #%u\n",
                          a6700_sd_irq_raises);
        }
    }
    qemu_set_irq(a6700_sd_irq_out, level);
}

static uint32_t a6700_regs_word(A6700Regs *s, hwaddr off)
{
    uint32_t v = s->r[off >> 2];
    hwaddr abs = s->base + off;

    if (abs >= 0xF105A000 && abs < 0xF105E000 && (abs & 0xFFF) == 0x44C) {
        v |= BIT(26) | BIT(5);
    }
    if (abs == 0xF1080020) {
        v |= BIT(18);
    }
    if (abs == A6700_SCU_MEDIA_DETECT && a6700_sd_detect) {
        v &= ~(BIT(24) | BIT(25));
        a6700_sd_detect_reads++;
        if (a6700_sd_detect_reads <= 4 ||
            !(a6700_sd_detect_reads & (a6700_sd_detect_reads - 1))) {
            qemu_log_mask(LOG_UNIMP, "a6700-sd: card detect word 0xF1388F44 read #%u -> "
                          "0x%08x (bit 24 = 0: SD inserted, bit 25 = 0: not protected)\n",
                          a6700_sd_detect_reads, v);
        }
    }
    if (abs == A6700_CRYPT_EMMC_BASE + 4) {
        /*
         * crypt-emmc.ko status: it requires bits 18 and 20 set after programming the
         * key block and bit 0 (busy) clear. Ready bits only; no AES-XTS is performed.
         */
        v = (v & ~BIT(0)) | BIT(18) | BIT(20);
    }
    if (abs >= 0xF1388100 && abs < 0xF1388120 && (v & BIT(27))) {
        /*
         * SCU PLL0..PLL7: av-cam 0x...12a2330 sets bit 27 of 0xF1388100 and polls bit 24.
         * No PLL/VCO is modelled, so a requested PLL reports lock on the next read. This is
         * a readiness contract only; it says nothing about the produced clock rate.
         */
        qemu_log_mask(LOG_UNIMP, "a6700-scu: PLL +0x%x requested, reporting lock (bit 24)\n",
                      (unsigned)(abs - 0xF1388000));
        v |= BIT(24);
    }
    return v;
}

static uint64_t a6700_regs_read(void *opaque, hwaddr off, unsigned size)
{
    A6700Regs *s = opaque;
    uint32_t v = a6700_regs_word(s, off & ~3ULL);

    if (s->base == A6700_CRYPT_EMMC_BASE) {
        A6700_LOG_RL("crypt-emmc-read", LOG_UNIMP, "a6700-crypt-emmc: read  +0x%x -> 0x%x\n",
                     (unsigned)off, v);
    }

    return (v >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
}

static void a6700_regs_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    A6700Regs *s = opaque;
    hwaddr word = off & ~3ULL;
    uint32_t v = (uint32_t)val;

    if (s->base == A6700_CRYPT_EMMC_BASE) {
        A6700_LOG_RL("crypt-emmc-write", LOG_UNIMP, "a6700-crypt-emmc: write +0x%x <- 0x%x\n",
                     (unsigned)off, v);
    }

    /*
     * [O] The pcie_i root port advertises a capability list: status bit 4
     * (0x0010) of the command/status dword at 0x04. The hand-over writes the
     * dword as one 32-bit store (0x00000107, run-gpio-1/unimp.log:12922),
     * which would clear the read-only status half. pci_find_capability then
     * walks no chain, set_pcie_port_type (vmlinux 0xffffff80082a7328)
     * leaves dev->pcie_cap 0, and read_link_speed (0xffffff800839d080)
     * returns -EINVAL for every upm request (E9259 probe: bus 0 devfn 0,
     * pcie_cap 0). Command is RW; the capability-list bit is hardware
     * identity, so it is merged back and never writable.
     */
    if (s->base == 0xF7000000ULL && word == 0x04) {
        unsigned shift = (off & 3) * 8;
        uint32_t cmd_mask = MAKE_64BIT_MASK(0, size * 8) << shift;

        s->r[1] = 0x00100000u |
                  ((s->r[1] & ~cmd_mask) |
                   (((uint32_t)val << shift) & cmd_mask));
        return;
    }

    /*
     * [O] The pcie_i at the end of the DBI block is a write-1-to-clear error
     * status. dw_plat_pcie_err_clr (vmlinux 0xffffff80082ca6d0) writes
     * 0xFFFFFFFF to 0x104 before every config access below the root bus, and
     * dw_plat_pcie_err_stat (0xffffff80082ca6f8) reads it back, logs and
     * returns -1 while it is non-zero; dw_pcie_rd_conf (0xffffff80082c76a8,
     * 0x7838-0x7850) then reports 0xffffffff for the read. Storing the clear
     * value verbatim would make every bus-1 config read look like a failed
     * transfer. No error source is modelled, so the latch always reads 0.
     */
    if (s->base == 0xF7000000ULL && (off & ~3ULL) == 0x104) {
        unsigned shift = (off & 3) * 8;
        uint32_t bits = (uint32_t)val << shift;

        if (size < 4) {
            bits &= MAKE_64BIT_MASK(0, size * 8) << shift;
        }
        s->r[off >> 2] &= ~bits;
        return;
    }

    /*
     * [O] Root Status, DBI 0x90 = PCIe capability (0x70, see the root-port
     * block in a6700_create_pcie_ep) + 0x20. pcie_pme_work_fn (vmlinux
     * 0xffffff80082c0a88) re-reads it with pcie_capability_read_dword(port,
     * 0x20) and leaves its loop only when bit 16 (PME Status) and bit 17
     * (PME Pending) are both clear (tbz #0x10 at 0xffffff80082c0b04, tbz
     * #0x11 at 0xffffff80082c0ac8). pcie_clear_root_pme_status
     * (0xffffff80082be8a0) is a read-modify-write that sets bit 16. The
     * storage default keeps that bit set, so the loop never exits (E9340).
     * Opt-in pcie-rtsta-w1c: bit 16 is RW1C and bit 17 is RO (PCIe base
     * specification, Root Status register). Nothing latches a PME, so bit 17
     * stays 0 and bit 16 can only be set by the model, never by a guest
     * write. Every other bit keeps storage semantics.
     */
    if (s->pcie_rtsta_w1c && s->base == 0xF7000000ULL &&
        (off & ~3ULL) == 0x90) {
        const uint32_t pme_status = 1u << 16;
        const uint32_t pme_pending = 1u << 17;
        unsigned shift = (off & 3) * 8;
        uint32_t lane = (uint32_t)(MAKE_64BIT_MASK(0, size * 8) << shift);
        uint32_t in = ((uint32_t)val << shift) & lane;
        uint32_t old = s->r[0x90 / 4];
        uint32_t next = (old & ~lane) | (in & lane & ~(pme_status | pme_pending));

        if (lane & pme_status) {
            next |= old & ~in & pme_status;   /* W1C: a 1 clears, a 0 keeps */
        }
        if (lane & pme_pending) {
            next |= old & pme_pending;        /* RO: writes ignored */
        }
        s->r[0x90 / 4] = next;
        return;
    }

    /*
     * [O] Opt-in pcie-link-gen3: the link-speed path of pcie_set_link
     * (vmlinux 0xffffff800839ce20). change_link_speed (0xffffff800839d108)
     * writes LNKCTL2 (DBI 0xA0) bits 3:0 = target (table16 at 0xffffff80084f74b8
     * is the identity 1->1, 2->2, 3->3), then LNKCTL (DBI 0x80) with bit 5
     * (0x0020, Retrain Link). pcie_set_link then polls read_link_speed (LNKSTA
     * DBI 0x82, bits 3:0; table32 at 0xffffff80084f7498 is the identity) until it
     * equals the target or the deadline passes, and prints the speed error on
     * timeout (0xffffff800839d00c). Without this model the storage keeps CLS 1,
     * so every call times out (E9259, E9344 survey).
     * [A] The link trains to min(LNKCTL2 target, LNKCAP max speed) at once; the
     * PCIe spec gives no delay for this in the model. Retrain self-clears (PCIe
     * base spec, LNKCTL bit 5). A target of 0 is reserved and leaves CLS as it is.
     * Every other bit of the word keeps storage semantics, so the guest's
     * read-modify-write of the LNKCTL/LNKSTA halves is unchanged.
     */
    if (s->pcie_link_gen3 && s->base == 0xF7000000ULL &&
        (off & ~3ULL) == 0x80) {
        const uint32_t retrain = 1u << 5;          /* LNKCTL bit 5 */
        const uint32_t cls_mask = 0xFu << 16;      /* LNKSTA CLS, DBI 0x82 bits 3:0 */
        unsigned shift = (off & 3) * 8;
        uint32_t lane = (uint32_t)(MAKE_64BIT_MASK(0, size * 8) << shift);
        uint32_t in = ((uint32_t)val << shift) & lane;
        uint32_t next = (s->r[0x80 / 4] & ~lane) | in;

        if ((lane & retrain) && (in & retrain)) {
            uint32_t target = s->r[0xA0 / 4] & 0xF;   /* LNKCTL2 bits 3:0 */
            uint32_t max = s->r[0x7C / 4] & 0xF;      /* LNKCAP bits 3:0 */

            next &= ~retrain;
            if (target != 0) {
                uint32_t cls = target < max ? target : max;

                next = (next & ~cls_mask) | (cls << 16);
            }
        }
        s->r[0x80 / 4] = next;
        return;
    }

    if (size != 4) {
        unsigned shift = (off & 3) * 8;
        uint32_t mask = MAKE_64BIT_MASK(0, size * 8) << shift;

        v = (s->r[word >> 2] & ~mask) | (((uint32_t)val << shift) & mask);
    }
    if (s->setclr) {
        switch (word & 0xC) {
        case 0x4:
            s->r[(word & ~0xFULL) >> 2] |= v;
            break;
        case 0x8:
            s->r[(word & ~0xFULL) >> 2] &= ~v;
            break;
        case 0x0:
            s->r[word >> 2] = v;
            break;
        default:
            return;
        }
    } else {
        s->r[word >> 2] = v;
    }
    if (s->crypt_window) {
        if (word == 0x00) {
            a6700_crypt_window_arm(s->crypt_window, s->r[0]);
        } else if (word == 0x24) {
            s->crypt_window->need = s->r[word >> 2];
        }
    }
}

static const MemoryRegionOps a6700_regs_ops = {
    .read = a6700_regs_read,
    .write = a6700_regs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static A6700Regs *a6700_create_regs(MemoryRegion *sysmem, const char *name,
                                    hwaddr base, hwaddr size, bool setclr)
{
    A6700Regs *s = g_new0(A6700Regs, 1);

    s->base = base;
    s->setclr = setclr;
    s->r = g_new0(uint32_t, size / 4);
    memory_region_init_io(&s->mr, NULL, &a6700_regs_ops, s, name, size);
    memory_region_add_subregion_overlap(sysmem, base, &s->mr, 1);
    {
        A6700SnapBlob *b = a6700_snap_register("a6700-regs", (int)(base >> 12),
                                               s, sizeof(*s));

        a6700_snap_keep(b, A6700_SNAP_FIELD(A6700Regs, mr));
        a6700_snap_keep(b, A6700_SNAP_FIELD(A6700Regs, r));
        a6700_snap_keep(b, A6700_SNAP_FIELD(A6700Regs, crypt_window));
        a6700_snap_buf(b, s->r, (uint32_t)size);
    }
    return s;
}

/*
 * GPE 2D engine register blocks, from libgpe.so (nflasha15 /lib, sha256 f2d0ab0b...; E9206):
 * pltInitMC (0x13e38/0x13e74) puts GPE0 at 0xF3090000 and GPE1 at 0xF3190000 (im.elf maps
 * 0x20000; that is the guest mapping granularity, not the decode size). The C-FIFO data port
 * is +0x0 (FIFO 0) / +0x120 (FIFO 1) (put function 0x132ac), and cglWaitCFifoAvailableMC
 * (0x13f44) re-reads +0x0 as the free-entry count for both FIFOs. The S-FIFO port and its free
 * count are +0x60 (0x131bc, 0x140cc). Every other register stores and returns what was written.
 *
 * Command execution is opt-in (`-machine sony-a6700,gpe-execute=on`). The default keeps the
 * previous FIFO-only behaviour: words are queued, logged as not executed, and drained.
 *
 * With execution enabled, the C-FIFO word stream is parsed in the format cglWritePERegsMC
 * emits: header 0x48000000 | (pe_reg << 12) | count, then count data words, then the optional
 * 0xdecaface terminator. Data words are applied to a PE register file in order. cglInitPERegsMC
 * (0x129d0) writes its 72-entry table, then calls cglPEUnitSyncMC (0x11914), which enables
 * bit 0x01000000, writes PE[0] <- 1 and waits for that bit. The model completes the PE-unit
 * sync when that exact packet finishes and sets 0x01000000 for the FIFO's core. It is the only
 * register write that produces a status bit; no other command is claimed executed. The LIRO
 * handler (below) forwards (enable & status) to OSAL queue 0x820888, which is the completion
 * path the library consumes.
 *
 * The S-FIFO payload is still queued and logged but not executed. Its completion is a separate
 * opt-in (`-machine sony-a6700,sfifo-complete=on`): libgpe's cglWriteSPCReg1MC (0xec34),
 * cglWriteSPCRegsMC (0xed2c), cglInitSPCRegsMC (0x12a3c) and cglReadbackSPCDataMC (0x100d8)
 * enable status bit 0x10000000 through cglWaitIntrOnMC, write the S-FIFO sync word 0xd000
 * (cslSendSPSyncMC 0x153cc, optional 0xdecaface terminator), then block in IntrWaitBitCore
 * (0x15558) on OSAL queue 0x820888 until the GPE interrupt handler forwards that bit. With the
 * option enabled the model parses the S-FIFO word stream (0xb000 | reg << 16 | count - 1, count
 * data words, optional terminator; 0xd000 sync) and sets 0x10000000 for core 0 when the sync
 * word is drained. It does not apply the SP register writes.
 *
 * The window is one 4 KiB page: every observed register is below +0x124 (E9206 section 1).
 * The previous 0x20000 covered 0xF30A0000, which is the separate work-DMA fill engine that
 * av-cam's entry_pre programs (E9207 section 4); it must not be logged as GPE.
 */
#define A6700_GPE_SIZE       0x1000   /* observed registers end at +0x124, see below */
#define A6700_GPE_DEPTH      64       /* assumption: >= 60, the largest single wait (0x12f44) */
#define A6700_GPE_DRAIN_NS   1000     /* assumption: fixed drain latency, not a timing model */
#define A6700_GPE_PE_REGS    0x1000   /* 12-bit PE register field in the C-FIFO header */
#define A6700_GPE_SYNC_BIT   0x01000000u
#define A6700_GPE_SPC_SYNC_BIT 0x10000000u /* libgpe waits on it after the S-FIFO 0xd000 */
#define A6700_GPE_SFIFO_WRITE  0xB000u     /* SP register write, low nibble count - 1 */
#define A6700_GPE_SFIFO_SYNC   0xD000u     /* SP sync, completed with SPC_SYNC_BIT */
#define A6700_GPE_SFIFO_TERM   0xdecafaceu

/*
 * Display-scanout stage-1 diagnostic tap (design E9253, implementation E9271,
 * `-machine sony-a6700,display-scanout=on`).
 *
 * The AP has no display-controller register file this machine can observe: the UI
 * surface is a DMM MA-unit (0x403) buffer obtained through a kernel object, not
 * through MMIO (E9253 section 2; re-checked against the Ghidra decompiles of
 * grm::FrameBuffer::initialize/update, grm::bmp::BMP_CreateFromPhys and
 * GRM_bitmapGetPhysicalAddress in E9271 section 2). The only guest-written surface
 * descriptor the machine sees end to end is the GPE draw destination: the guest's
 * own CMF command ring carries the opcode, destination, width, height and pixel
 * stride, the model executes it and writes the pixels through address_space_rw.
 *
 * The tap therefore latches at most two windows from the guest's own draw
 * descriptors (the decoded FBRM double buffer), reads the whole window back out of
 * guest DRAM (read-only) at the draw-completion point - before the status bit the
 * guest waits on is raised - and writes a raw dump plus a JSON receipt under
 * scanout-dir. It adds no MMIO, no interrupt, no DMA and no guest RAM write; a
 * refused descriptor produces one log line and no file. The optional graphic
 * console is a viewer of the same window (the same bytes the raw file holds).
 *
 * This is a diagnostic memory view of the guest's own bytes, not a panel/EVF
 * scanout model and not evidence of firmware compatibility (AGENTS.md section 1).
 * `is_content` is true only for a non-zero window with draw_count >= 2; an
 * all-zero or uniform window is reported as such, never as a frame.
 */
#define A6700_SCANOUT_MAX_SURFACES   2
#define A6700_SCANOUT_MAX_BYTES      (16 * MiB)
#define A6700_SCANOUT_MAX_FRAMES     4096    /* E9451: 1024 cut the menu run at 80 s */
#define A6700_SCANOUT_FRAMES_DEFAULT 64

typedef struct A6700ScanoutSurface {
    bool latched;
    uint32_t base;              /* low DRAM alias PA, as the guest programmed it */
    uint32_t width, height;     /* pixels */
    uint32_t stride_px;         /* destination stride of the latching draw */
    unsigned bpp;               /* 2 = rgba4444, 4 = 0xRRGGBBAA little-endian */
    uint64_t bytes;             /* stride_px * bpp * height, validated */
    uint64_t draws;             /* accepted draws into this window */
} A6700ScanoutSurface;

typedef struct A6700Scanout {
    bool enabled;
    const char *dir;            /* scanout-dir, owned by the machine state */
    uint32_t max_frames;
    bool console;
    bool fixed;                 /* stage-1b operator[A] window */
    QemuConsole *con;
    uint64_t ram_size;
    uint32_t fixed_base, fixed_width, fixed_height, fixed_stride;
    unsigned fixed_bpp;
    A6700ScanoutSurface surf[A6700_SCANOUT_MAX_SURFACES];
    int active;                 /* last accepted surface, or -1 */
    uint64_t capture_index;     /* snapshots written */
    bool io_failed;             /* stop retrying a failing directory */
    bool limit_logged;
    struct {
        uint64_t bpp, span, range, window, third;
    } refused;
    /*
     * Per-draw log (M0, E9392): one JSON line per accepted draw in
     * <scanout-dir>/draws.jsonl, independent of max-frames. Log-only.
     */
    FILE *draw_log;
    bool draw_log_failed;
    uint64_t draw_log_lines;
    char last_sha[A6700_SCANOUT_MAX_SURFACES][65];
} A6700Scanout;

#define A6700_SCANOUT_DRAW_LOG_MAX 65536

static void a6700_scanout_draw(A6700Scanout *tap, unsigned gpe,
                               uint64_t draw_count, uint32_t op,
                               const char *kind, uint32_t dst, uint32_t w,
                               uint32_t h, uint32_t dstride, unsigned bpp,
                               uint32_t src, uint32_t sstride);

typedef struct A6700GpeFifo {
    uint32_t word[A6700_GPE_DEPTH];
    uint32_t head, tail, count;
    bool in_packet;
    uint32_t header;
    uint32_t reg;
    uint32_t remaining;
    bool pending_sync;
} A6700GpeFifo;

typedef struct A6700Gpe {
    MemoryRegion mr;
    QEMUTimer *drain;
    unsigned id;
    bool execute;
    bool sfifo_complete;             /* opt-in: acknowledge the S-FIFO SP sync */
    uint32_t sfifo_remaining;        /* SP data words left in the current 0xb command */
    uint32_t cfill, sfill;           /* words accepted and not yet drained */
    uint32_t status[2];              /* per core; PE sync or (opt-in) S-FIFO SP sync sets a bit */
    qemu_irq irq[2];
    uint32_t r[A6700_GPE_SIZE / 4];
    uint32_t pe[A6700_GPE_PE_REGS];
    A6700GpeFifo cfifo[2];
    A6700GpeFifo sfifo;

    /* Opt-in CMF draw engine (E9213). The library builds 0xE000 register-set
     * sprites in a DRAM command buffer, writes an 8-byte entry into the CMF
     * ring and rings MMIO +0x78. Only the FillRect/BitBlit register set is
     * executed; every other sprite/opcode is logged and produces no status. */
    bool draw;
    /* E9444 opt-in gpe-draw-spc: CME start on PE[0xB00], PE[0] as sync only,
     * SPC 0xB000 register sprites, 0x9000 fill and 0x1000 texture sprites. */
    bool spc_draw;
    uint32_t spc[16];                /* SPC registers written by 0xB000 sprites */
    uint32_t spc_set;                /* bit n: spc[n] was written */
    unsigned spc_dumps;              /* bounded word dumps of refused commands */
    uint64_t spc_async;              /* draws whose PE[0] sync was 0 (no completion) */
    uint64_t ram_size;
    uint32_t cmf_base;               /* +0x70: ring physical address (low DRAM alias) */
    uint32_t cmf_entries;            /* +0x74 + 1: ring entries, each 8 bytes */
    uint32_t cmf_tail;               /* next ring entry to consume */
    uint32_t cmf_pending;            /* +0x78 readback: entries not yet consumed */
    bool cmf_enabled;                /* +0x80 <- 1 after CMF::InitReg */
    uint64_t draw_count;
    uint64_t fill_count;
    uint64_t blit_count;
    A6700Scanout *scanout;           /* display-scanout=on tap, NULL by default */
} A6700Gpe;

/*
 * Interrupt contract from the LIRO image av-cam.bin (nflasha3, sha256 d31bdf03...; E9207): the
 * handlers at 0xffffffc0012eb988 (core 0) / 0x...ebac8 (core 1) read enable +0x0C / +0x100 and
 * status +0x14 / +0x108, post (enable & status) to OSAL queues 0x820886/0x820888 (GPE1: 0x887/0x889),
 * and write the same bits to clear +0x10 / +0x104. They are registered as Linux IRQ 0x36..0x39
 * (table 0xbd8e08); this kernel numbers IRQs as GIC INTIDs (DT SPI 0xda -> "irq = 250"), so
 * GPE<n> core<c> drives SPI 22 + 2n + c. The line level is (status & enable) != 0.
 */
static void a6700_gpe_update(A6700Gpe *s)
{
    bool l0 = !!(s->status[0] & s->r[0x0C >> 2]);
    bool l1 = !!(s->status[1] & s->r[0x100 >> 2]);

    qemu_log_mask(LOG_UNIMP,
                  "a6700-gpe%u: irq core0=%u core1=%u status=%08x/%08x enable=%08x/%08x\n",
                  s->id, l0, l1, s->status[0], s->status[1],
                  s->r[0x0C >> 2], s->r[0x100 >> 2]);
    qemu_set_irq(s->irq[0], l0);
    qemu_set_irq(s->irq[1], l1);
}

static bool a6700_gpe_fifo_push(A6700GpeFifo *f, uint32_t v)
{
    if (f->count >= A6700_GPE_DEPTH) {
        return false;
    }
    f->word[f->tail] = v;
    f->tail = (f->tail + 1) % A6700_GPE_DEPTH;
    f->count++;
    return true;
}

static uint32_t a6700_gpe_fifo_pop(A6700GpeFifo *f)
{
    uint32_t v = f->word[f->head];

    f->head = (f->head + 1) % A6700_GPE_DEPTH;
    f->count--;
    return v;
}

static void a6700_gpe_complete_packet(A6700Gpe *s, A6700GpeFifo *f, unsigned core)
{
    if (f->pending_sync) {
        s->status[core] |= A6700_GPE_SYNC_BIT;
        qemu_log_mask(LOG_UNIMP,
                      "a6700-gpe%u: core %u PE-unit sync complete, status |= 0x%08x\n",
                      s->id, core, A6700_GPE_SYNC_BIT);
        a6700_gpe_update(s);
    }
    f->in_packet = false;
    f->header = 0;
    f->reg = 0;
    f->remaining = 0;
    f->pending_sync = false;
}

static void a6700_gpe_execute_word(A6700Gpe *s, A6700GpeFifo *f, unsigned core, uint32_t v)
{
    if (!f->in_packet) {
        if (v == A6700_GPE_SFIFO_TERM) {
            /* Optional separator: the count-driven parser already completed
             * the packet after its last data word (CglCFifoTermon can be
             * turned off by Gperm::Init's +0x18 <- 6). */
            return;
        }
        if ((v & 0xFF000000u) != 0x48000000u) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "a6700-gpe%u: core %u unexpected C-FIFO word 0x%08x, not a header\n",
                          s->id, core, v);
            return;
        }
        f->header = v;
        f->reg = (v >> 12) & 0xFFF;
        f->remaining = v & 0xFFF;
        f->pending_sync = false;
        f->in_packet = true;
        qemu_log_mask(LOG_UNIMP, "a6700-gpe%u: core %u packet reg 0x%x count %u\n",
                      s->id, core, f->reg, f->remaining);
        if (f->remaining == 0) {
            a6700_gpe_complete_packet(s, f, core);
        }
        return;
    }
    if (f->remaining > 0) {
        if (v == 0xdecafaceu) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "a6700-gpe%u: core %u terminator before %u data words\n",
                          s->id, core, f->remaining);
            f->in_packet = false;
            f->pending_sync = false;
            return;
        }
        s->pe[f->reg] = v;
        qemu_log_mask(LOG_UNIMP, "a6700-gpe%u: core %u PE[0x%x] <- 0x%08x\n",
                      s->id, core, f->reg, v);
        if (f->reg == 0 && v == 1) {
            f->pending_sync = true;
        }
        f->remaining--;
        if (f->remaining == 0) {
            /*
             * The terminator is optional: Gperm::Init writes +0x18 <- 6 and
             * the library then sends header+data without 0xdecaface. Complete
             * from the header count; a following terminator is ignored.
             */
            a6700_gpe_complete_packet(s, f, core);
        }
        return;
    }
    if (v == 0xdecafaceu) {
        a6700_gpe_complete_packet(s, f, core);
    } else if ((v & 0xFF000000u) == 0x48000000u) {
        a6700_gpe_complete_packet(s, f, core);
        a6700_gpe_execute_word(s, f, core, v);
    } else {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "a6700-gpe%u: core %u expected terminator or header, got 0x%08x\n",
                      s->id, core, v);
        f->in_packet = false;
        f->pending_sync = false;
    }
}

/*
 * S-FIFO word stream, from the libgpe writers above: 0xb000 | (reg << 16) | (count - 1)
 * followed by count 32-bit data words, then the optional 0xdecaface terminator; 0xd000 is the
 * SP sync, also followed by the optional terminator. Other words are logged and dropped.
 * Returns true when the sync word was seen. Payload words are never applied to SPC state.
 */
static bool a6700_gpe_sfifo_word(A6700Gpe *s, uint32_t v)
{
    if (s->sfifo_remaining) {
        if (v == A6700_GPE_SFIFO_TERM) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "a6700-gpe%u: sfifo terminator before %u SP data words\n",
                          s->id, s->sfifo_remaining);
            s->sfifo_remaining = 0;
            return false;
        }
        qemu_log_mask(LOG_UNIMP, "a6700-gpe%u: sfifo SP data 0x%08x (not executed)\n",
                      s->id, v);
        s->sfifo_remaining--;
        return false;
    }
    if (v == A6700_GPE_SFIFO_TERM) {
        qemu_log_mask(LOG_UNIMP, "a6700-gpe%u: sfifo terminator\n", s->id);
        return false;
    }
    if ((v & 0xFFF0u) == A6700_GPE_SFIFO_WRITE) {
        unsigned reg = (v >> 16) & 0xF;
        unsigned count = (v & 0xF) + 1;

        qemu_log_mask(LOG_UNIMP,
                      "a6700-gpe%u: sfifo SP reg 0x%x count %u (not executed)\n",
                      s->id, reg, count);
        s->sfifo_remaining = count;
        return false;
    }
    if (v == A6700_GPE_SFIFO_SYNC) {
        qemu_log_mask(LOG_UNIMP, "a6700-gpe%u: sfifo SP sync\n", s->id);
        return true;
    }
    qemu_log_mask(LOG_UNIMP, "a6700-gpe%u: sfifo word 0x%08x (not executed)\n",
                  s->id, v);
    return false;
}

static void a6700_gpe_drain(void *opaque)
{
    A6700Gpe *s = opaque;
    bool spc_sync = false;
    unsigned core;

    for (core = 0; core < 2; core++) {
        A6700GpeFifo *f = &s->cfifo[core];

        while (f->count) {
            uint32_t v = a6700_gpe_fifo_pop(f);

            if (s->execute) {
                a6700_gpe_execute_word(s, f, core, v);
            } else {
                qemu_log_mask(LOG_UNIMP, "a6700-gpe%u: cfifo%u word 0x%08x (not executed)\n",
                              s->id, core, v);
            }
        }
    }
    while (s->sfifo.count) {
        uint32_t v = a6700_gpe_fifo_pop(&s->sfifo);

        if (s->sfifo_complete) {
            spc_sync |= a6700_gpe_sfifo_word(s, v);
        } else {
            qemu_log_mask(LOG_UNIMP, "a6700-gpe%u: sfifo word 0x%08x (not executed)\n",
                          s->id, v);
        }
    }
    if (spc_sync) {
        s->status[0] |= A6700_GPE_SPC_SYNC_BIT;
        qemu_log_mask(LOG_UNIMP,
                      "a6700-gpe%u: core 0 SP-sync complete, status |= 0x%08x\n",
                      s->id, A6700_GPE_SPC_SYNC_BIT);
        a6700_gpe_update(s);
    }
    s->cfill = s->cfifo[0].count + s->cfifo[1].count;
    s->sfill = s->sfifo.count;
    if (!s->execute && !s->sfifo_complete) {
        qemu_log_mask(LOG_UNIMP, "a6700-gpe%u: drained, NOT executed, no completion\n",
                      s->id);
    }
}

static void a6700_gpe_push(A6700Gpe *s, A6700GpeFifo *f, uint32_t *fill,
                           const char *port, uint32_t v)
{
    if (!a6700_gpe_fifo_push(f, v)) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-gpe%u: %s overflow, word 0x%08x dropped\n",
                      s->id, port, v);
        return;
    }
    (*fill)++;
    qemu_log_mask(LOG_UNIMP, "a6700-gpe%u: %s word 0x%08x queued\n", s->id, port, v);
    if (!timer_pending(s->drain)) {
        timer_mod(s->drain, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + A6700_GPE_DRAIN_NS);
    }
}

/*
 * Opt-in CMF draw engine (E9213, gpe-draw=on).
 *
 * mpgpe::FillRect/BitBlit serialise 0xE000 register-set sprites into a DRAM
 * command buffer, write {n_words-1|0x40000000, cmd_phys>>2} into the CMF ring
 * and ring MMIO +0x78. The ring base (+0x70) and size (+0x74+1) are the values
 * the guest's own CMF::InitReg wrote; command, ring and surface addresses are
 * low DRAM aliases (guest physical + A6700_RAM_BASE). Only the FillRect and
 * BitBlit register set is executed. Every unknown sprite type, opcode, ring
 * state or out-of-range address is logged and produces NO completion bit.
 *
 * Completion uses status bit 0x01000000 (the PE-unit-sync bit) as the
 * least-surprising member of the armed 0x01111000 mask; this is an explicit
 * assumption, not a hardware measurement.
 */
static bool a6700_gpe_mem_rw(A6700Gpe *s, uint32_t pa, void *buf, size_t len, bool write)
{
    if (!len) {
        return true;
    }
    if ((uint64_t)pa + len > s->ram_size) {
        return false;
    }
    return address_space_rw(&address_space_memory, A6700_RAM_BASE + pa,
                            MEMTXATTRS_UNSPECIFIED, buf, len, write) == MEMTX_OK;
}

static bool a6700_gpe_span_ok(A6700Gpe *s, uint32_t pa, uint32_t w, uint32_t h,
                              uint32_t stride, unsigned bpp)
{
    uint64_t end;

    if (!w || !h || stride < w || bpp == 0) {
        return false;
    }
    end = (uint64_t)pa + (uint64_t)(h - 1) * stride * bpp + (uint64_t)w * bpp;
    return end <= s->ram_size;
}

static bool a6700_gpe_fill(A6700Gpe *s, unsigned bpp, uint32_t color,
                           uint32_t w, uint32_t h, uint32_t stride, uint32_t dst)
{
    size_t row_bytes = (size_t)w * bpp;
    uint8_t *row = g_malloc(row_bytes);
    uint32_t x, y;
    bool ok = true;

    for (x = 0; x < w; x++) {
        switch (bpp) {
        case 1:
            row[x] = color;
            break;
        case 2:
            ((uint16_t *)row)[x] = color;
            break;
        case 4:
            ((uint32_t *)row)[x] = color;
            break;
        default:
            ok = false;
            break;
        }
    }
    for (y = 0; ok && y < h; y++) {
        ok = a6700_gpe_mem_rw(s, dst + y * stride * bpp, row, row_bytes, true);
    }
    g_free(row);
    return ok;
}

static bool a6700_gpe_blit(A6700Gpe *s, unsigned sbpp, unsigned dbpp,
                           uint32_t w, uint32_t h, uint32_t src, uint32_t sstride,
                           uint32_t dst, uint32_t dstride)
{
    size_t srow_bytes = (size_t)w * sbpp;
    size_t drow_bytes = (size_t)w * dbpp;
    uint8_t *srow = g_malloc(srow_bytes);
    uint8_t *drow = g_malloc(drow_bytes);
    uint32_t x, y;
    bool ok = true;

    for (y = 0; ok && y < h; y++) {
        ok = a6700_gpe_mem_rw(s, src + y * sstride * sbpp, srow, srow_bytes, false);
        if (!ok) {
            break;
        }
        for (x = 0; x < w; x++) {
            if (sbpp == 4 && dbpp == 4) {
                memcpy(drow + 4 * x, srow + 4 * x, 4);
            } else if (sbpp == 2 && dbpp == 2) {
                memcpy(drow + 2 * x, srow + 2 * x, 2);
            } else if (sbpp == 4 && dbpp == 2) {
                uint32_t v;
                uint16_t d;

                memcpy(&v, srow + 4 * x, 4);
                d = ((v >> 24) & 0xF) << 12 | ((v >> 16) & 0xF) << 8 |
                    ((v >> 8) & 0xF) << 4 | (v & 0xF);
                memcpy(drow + 2 * x, &d, 2);
            } else if (sbpp == 2 && dbpp == 4) {
                uint16_t v;
                uint32_t d;

                memcpy(&v, srow + 2 * x, 2);
                d = (((v >> 12) & 0xF) * 0x11) << 24 |
                    (((v >> 8) & 0xF) * 0x11) << 16 |
                    (((v >> 4) & 0xF) * 0x11) << 8 |
                    ((v & 0xF) * 0x11);
                memcpy(drow + 4 * x, &d, 4);
            } else {
                ok = false;
                break;
            }
        }
        if (ok) {
            ok = a6700_gpe_mem_rw(s, dst + y * dstride * dbpp, drow, drow_bytes, true);
        }
    }
    g_free(srow);
    g_free(drow);
    return ok;
}

static bool a6700_gpe_cme_blend_fill(A6700Gpe *s, uint32_t w, uint32_t h, uint32_t dst,
                                     uint32_t dstride);

static bool a6700_gpe_draw_execute(A6700Gpe *s, bool complete)
{
    uint32_t op = s->pe[0xB10] & 0xFF;
    uint32_t wh = s->pe[0xB13];
    uint32_t pads = s->pe[0xB14];
    uint32_t w = (wh & 0xFFFF) + 1;
    uint32_t h = (wh >> 16) + 1;
    uint32_t dst = s->pe[0xB12];
    uint32_t src = s->pe[0xB11];
    uint32_t color = s->pe[0xB07];
    uint32_t dstride = (pads >> 16) + w;
    uint32_t sstride = (pads & 0xFFFF) + w;
    bool ok = false;
    const char *kind = "?";
    unsigned dbpp = 0;      /* destination bytes per pixel of the opcode */

    /*
     * mpgpe::FillRect writes PE[0xB01] = 0 only for mode 0 with alpha 0xFF.
     * Every other value (0xE1 with a translucent constant, 0xE3, modes 1/2)
     * selects a blend/ROP path whose semantics are not decoded.  Executing
     * those as an opaque fill would report success with wrong pixels.
     */
    if (s->spc_draw && op == 0xE3 && s->pe[0xB01] != 0) {
        /* E9445: decoded CME blend fill (gpe-draw-spc only). */
        kind = "fill16-blend";
        dbpp = 2;
        ok = a6700_gpe_span_ok(s, dst, w, h, dstride, 2) &&
             a6700_gpe_cme_blend_fill(s, w, h, dst, dstride);
        if (!ok) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "a6700-gpe%u: blend fill 0xe3 mode 0x%x factors 0x%08x "
                          "%ux%u dst=0x%08x refused, no completion\n",
                          s->id, s->pe[0xB01], s->pe[0xB02], w, h, dst);
            return false;
        }
        goto drawn;
    }
    if ((op == 0xE0 || op == 0xE1 || op == 0xE2 || op == 0xE3) &&
        s->pe[0xB01] != 0) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "a6700-gpe%u: fill op 0x%02x with blend/alpha "
                      "0xB01=0x%x not modelled, no completion\n",
                      s->id, op, s->pe[0xB01]);
        return false;
    }

    switch (op) {
    case 0xE1:
        kind = "fill16";
        dbpp = 2;
        ok = a6700_gpe_span_ok(s, dst, w, h, dstride, 2) &&
             a6700_gpe_fill(s, 2, color, w, h, dstride, dst);
        break;
    case 0xE0:
        kind = "fill32";
        dbpp = 4;
        ok = a6700_gpe_span_ok(s, dst, w, h, dstride, 4) &&
             a6700_gpe_fill(s, 4, color, w, h, dstride, dst);
        break;
    case 0xE2:
        kind = "fill8";
        dbpp = 1;
        ok = a6700_gpe_span_ok(s, dst, w, h, dstride, 1) &&
             a6700_gpe_fill(s, 1, color & 0xFF, w, h, dstride, dst);
        break;
    case 0x01:
    case 0x00:
        kind = "blit32";
        dbpp = 4;
        ok = a6700_gpe_span_ok(s, dst, w, h, dstride, 4) &&
             a6700_gpe_span_ok(s, src, w, h, sstride, 4) &&
             a6700_gpe_blit(s, 4, 4, w, h, src, sstride, dst, dstride);
        break;
    case 0x03:
        kind = "blit16";
        dbpp = 2;
        ok = a6700_gpe_span_ok(s, dst, w, h, dstride, 2) &&
             a6700_gpe_span_ok(s, src, w, h, sstride, 2) &&
             a6700_gpe_blit(s, 2, 2, w, h, src, sstride, dst, dstride);
        break;
    case 0x08:
        kind = "blit32to16";
        dbpp = 2;
        ok = a6700_gpe_span_ok(s, dst, w, h, dstride, 2) &&
             a6700_gpe_span_ok(s, src, w, h, sstride, 4) &&
             a6700_gpe_blit(s, 4, 2, w, h, src, sstride, dst, dstride);
        break;
    case 0x18:
        kind = "blit16to32";
        dbpp = 4;
        ok = a6700_gpe_span_ok(s, dst, w, h, dstride, 4) &&
             a6700_gpe_span_ok(s, src, w, h, sstride, 2) &&
             a6700_gpe_blit(s, 2, 4, w, h, src, sstride, dst, dstride);
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "a6700-gpe%u: draw op 0x%02x not modelled, no completion\n",
                      s->id, op);
        return false;
    }
    if (!ok) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "a6700-gpe%u: draw op 0x%02x %ux%u src=0x%08x dst=0x%08x "
                      "sstride=%u dstride=%u out of DRAM, no completion\n",
                      s->id, op, w, h, src, dst, sstride, dstride);
        return false;
    }
drawn:
    s->draw_count++;
    if (op == 0xE0 || op == 0xE1 || op == 0xE2 || op == 0xE3) {
        s->fill_count++;
    } else {
        s->blit_count++;
    }
    if (s->draw_count <= 16 || (s->draw_count % 256) == 0) {
        qemu_log("a6700-gpe%u: draw #%llu %s op=0x%02x %ux%u src=0x%08x "
                 "dst=0x%08x sstride=%u dstride=%u\n",
                 s->id, (unsigned long long)s->draw_count, kind, op, w, h,
                 src, dst, sstride, dstride);
    }
    /*
     * display-scanout=on: snapshot the whole destination window from guest DRAM
     * after every row of this draw has been written and before the completion bit
     * the guest waits on is raised, so the receipt belongs to this draw count.
     * The tap only reads; a NULL pointer is the default machine.
     */
    a6700_scanout_draw(s->scanout, s->id, s->draw_count, op, kind, dst, w, h,
                       dstride, dbpp, src, sstride);
    if (complete) {
        s->status[0] |= A6700_GPE_SYNC_BIT;
        a6700_gpe_update(s);
    }
    return true;
}

/*
 * E9444 LOOKAHEAD PROBE gpe-draw-spc, promoted to a default-on model by E9846
 * (requires gpe-draw; =off for a control). Decoded from
 * libgpe.so (rootfs15 /lib, disassembly addresses):
 *  - cslSetCmSprite 0x141d0 serialises 64-byte sprite slots into the CMF buffer:
 *    sizes in words 0xE/0xB: 2 * ((h0 & 7) + 1), 0x9 and 0x1: 4, 0x0: 1, each
 *    followed by 0xDECAFACE.
 *  - cslMakeSPCRegSetSprite 0x14880: 0xB000 | (n - 1), then {reg << 16, value} pairs
 *    (SPC registers; FillRectSPC 0xb5d8 / BitBlitSPC 0xb96c write reg 3 = x0 | y0 << 16
 *    and reg 4 = x1 | y1 << 16 of the clip window, BitBlitSPC reg 1 = texture masks).
 *  - cslMakeFillRect 0x14e18: 0x9000 | flags, x, y, w - 1, h - 1, colour lo, colour hi;
 *    flags & 0xE0 = 0x60 carries an RGBA4444 colour, 0 a 32-bit colour.
 *  - cslMakeSimpleSprite 0x1432c: 0x1000 | flags, 0, x, y, w - 1, h - 1, u, v; the texture
 *    is PE[0x462] (address of the source origin), PE[0x463] stride in pixels, PE[0x464]
 *    format code (BitBlitSPC 0xbaa0..0xbaf0).
 *  - destination PE[0x20] (address), PE[0x21] = stride << 16 (bits 19..29) | format
 *    code; codes (table 0x15a20): 0x14 = mpgpe format 0 (16 bit), 0x00 = format 1
 *    (32 bit). Only these two are modelled [I: RGBA4444 / 0xRRGGBBAA, as the scanout].
 *  - blend: see A6700GpeBlend below (E9445 corrected the E9444 factor-code assumption).
 *  - CME (FillRect 0xc0c8 / BitBlit 0xce1c): PE[0xB00] <- 1 starts the draw; PE[0]
 *    <- 1 is the PE sync request (completion bit; it also wakes the DrawComp callback
 *    thread), PE[0] <- 0 is an async draw without callback: no interrupt is armed and
 *    no completion is expected (FillRectSPC 0xb7c0..0xb81c, FillRect 0xc450..0xc4a8; E9445).
 * Unknown sprite types, flags, formats or blend codes refuse the command: no
 * completion, one line plus a bounded word dump.
 */
static void a6700_gpe_spc_dump(A6700Gpe *s, const uint32_t *w, uint32_t n,
                               uint32_t at, const char *why)
{
    GString *g;
    uint32_t k;

    qemu_log_mask(LOG_GUEST_ERROR,
                  "a6700-gpe%u: SPC command refused at word %u: %s, no completion\n",
                  s->id, at, why);
    if (s->spc_dumps >= 24) {
        return;
    }
    s->spc_dumps++;
    g = g_string_new(NULL);
    for (k = 0; k < n && k < 64; k++) {
        g_string_append_printf(g, " %08x", w[k]);
    }
    qemu_log_mask(LOG_GUEST_ERROR, "a6700-gpe%u: SPC refused command words[%u]:%s\n",
                  s->id, n, g->str);
    g_string_free(g, true);
}

static unsigned a6700_gpe_fmt_bpp(uint32_t code)
{
    switch (code & 0xFF) {
    case 0x14:
        return 2;
    case 0x00:
        return 4;
    case 0x21:
        return 1;               /* mpgpe format 2, texture only (E9445) */
    }
    return 0;
}

static void a6700_gpe_px_get(unsigned bpp, const uint8_t *p, uint8_t c[4])
{
    if (bpp == 2) {
        uint16_t v;

        memcpy(&v, p, 2);
        c[0] = ((v >> 12) & 0xF) * 0x11;
        c[1] = ((v >> 8) & 0xF) * 0x11;
        c[2] = ((v >> 4) & 0xF) * 0x11;
        c[3] = (v & 0xF) * 0x11;
    } else {
        uint32_t v;

        memcpy(&v, p, 4);
        c[0] = v >> 24;
        c[1] = v >> 16;
        c[2] = v >> 8;
        c[3] = v;
    }
}

static void a6700_gpe_px_put(unsigned bpp, uint8_t *p, const uint8_t c[4])
{
    if (bpp == 2) {
        uint16_t v = (c[0] >> 4) << 12 | (c[1] >> 4) << 8 | (c[2] >> 4) << 4 | (c[3] >> 4);

        memcpy(p, &v, 2);
    } else {
        uint32_t v = (uint32_t)c[0] << 24 | (uint32_t)c[1] << 16 |
                     (uint32_t)c[2] << 8 | c[3];

        memcpy(p, &v, 4);
    }
}

/*
 * Blend (E9445, decoded from the encoders): mode PE[0x760] / CME 0xB01: 0 none, 1 blend,
 * 3 blend with the source alpha scaled by the global alpha PE[0x774] / 0xB06 (BitBlitSPC
 * 0xbbd0, FillRect 0xc2e0). Factor codes: 0 zero, 1 one, 4 src alpha, 5 1 - src alpha
 * (the per-pixel blend flag selects 0x05040501: BitBlitSPC 0xbbfc), 8 const PE[0x772] /
 * 0xB04, 9 1 - const PE[0x773] / 0xB05 (no per-pixel flag, alpha != 0xFF selects
 * 0x09080901 with 0x772 = 0x773 = alpha: BitBlitSPC 0xbdd8..0xbe20, FillRect 0xc22c..0xc268).
 * Byte order {src alpha, dst alpha, src colour, dst colour} [I]: it makes both values
 * non-premultiplied source-over with destination alpha accumulation.
 */
typedef struct A6700GpeBlend {
    uint32_t mode, fac;
    unsigned c8, c9, glob;
} A6700GpeBlend;

static int a6700_gpe_factor(unsigned code, unsigned sa, const A6700GpeBlend *b)
{
    switch (code) {
    case 0:
        return 0;
    case 1:
        return 255;
    case 4:
        return sa;
    case 5:
        return 255 - sa;
    case 8:
        return b->c8;
    case 9:
        return 255 - b->c9;
    }
    return -1;
}

static bool a6700_gpe_blend_ok(const A6700GpeBlend *b)
{
    unsigned k;

    if (b->mode == 0) {
        return true;
    }
    if (b->mode != 1 && b->mode != 3) {
        return false;
    }
    for (k = 0; k < 4; k++) {
        if (a6700_gpe_factor((b->fac >> (8 * k)) & 0xFF, 0, b) < 0) {
            return false;
        }
    }
    return true;
}

static void a6700_gpe_blend_px(const A6700GpeBlend *b, const uint8_t sc[4], uint8_t dc[4])
{
    unsigned sa = sc[3];
    int fsa, fda, fsc, fdc;
    unsigned k, v;

    if (b->mode & 2) {
        sa = (sa * b->glob + 127) / 255;
    }
    fsa = a6700_gpe_factor(b->fac & 0xFF, sa, b);
    fda = a6700_gpe_factor((b->fac >> 8) & 0xFF, sa, b);
    fsc = a6700_gpe_factor((b->fac >> 16) & 0xFF, sa, b);
    fdc = a6700_gpe_factor((b->fac >> 24) & 0xFF, sa, b);
    for (k = 0; k < 3; k++) {
        v = (sc[k] * fsc + dc[k] * fdc + 127) / 255;
        dc[k] = v > 255 ? 255 : v;
    }
    v = (sa * fsa + dc[3] * fda + 127) / 255;
    dc[3] = v > 255 ? 255 : v;
}

/*
 * 8-bit texture (format code 0x21, mpgpe format 2; BitBlitSPC 0xbb30..0xbb9c): PE[0x740]
 * = param+0x76 & 0xF, PE[0x741] = byte-reversed param+0x6C (a constant colour
 * 0xRRGGBBAA [I]), PE[0x730] = param+0x77 & 0xF. Channel selection: bit 3..0 of 0x740 =
 * R, G, B, A taken from the constant, the others from the texel [A]; 0x730 != 0 refuses.
 */
static void a6700_gpe_tex8(A6700Gpe *s, uint8_t t, uint8_t c[4])
{
    uint32_t mask = s->pe[0x740] & 0xF, cc = s->pe[0x741];
    unsigned k;

    for (k = 0; k < 4; k++) {
        c[k] = (mask & (8u >> k)) ? (cc >> (24 - 8 * k)) & 0xFF : t;
    }
}

/* One fill (tex == false) or texture sprite against the current PE/SPC state. */
static bool a6700_gpe_spc_sprite(A6700Gpe *s, const uint32_t *sw, bool tex,
                                 const char **why)
{
    uint32_t h0 = sw[0] & 0xFFFF;
    int32_t x = sw[1] & 0x3FFF, y = (sw[1] >> 16) & 0x3FFF;
    uint32_t w = (sw[2] & 0x1FFF) + 1, h = ((sw[2] >> 16) & 0x1FFF) + 1;
    uint32_t dbase = s->pe[0x20];
    uint32_t dstride = (s->pe[0x21] >> 16) & 0x3FF8;
    unsigned dbpp = a6700_gpe_fmt_bpp(s->pe[0x21]);
    A6700GpeBlend bl = {
        .mode = s->pe[0x760], .fac = s->pe[0x770], .c8 = s->pe[0x772] & 0xFF,
        .c9 = s->pe[0x773] & 0xFF, .glob = s->pe[0x774] & 0xFF,
    };
    int32_t cx0 = 0, cy0 = 0, cx1 = 0x3FFF, cy1 = 0x3FFF;
    int32_t x0, y0, x1, y1, yy;
    uint32_t tbase = 0, tstride = 0, u = 0, v = 0, cw, ch, dpa;
    uint32_t umask = 0x1FFF, vmask = 0x1FFF, rw = 0;
    bool wrap = false;
    unsigned tbpp = 0;
    uint8_t col[4] = { 0 };
    uint8_t *drow = NULL, *trow = NULL;
    bool ok = true;
    const char *kind;

    if (dbpp != 2 && dbpp != 4) {
        *why = "destination format code not modelled";
        return false;
    }
    if (!a6700_gpe_blend_ok(&bl)) {
        *why = "blend mode or factor code not decoded";
        return false;
    }
    if ((s->spc_set & 0x18) == 0x18) {
        cx0 = s->spc[3] & 0x3FFF;
        cy0 = (s->spc[3] >> 16) & 0x3FFF;
        cx1 = s->spc[4] & 0x3FFF;
        cy1 = (s->spc[4] >> 16) & 0x3FFF;
    }
    if (tex) {
        if (s->pe[0x461] != 1) {
            *why = "texture sprite without PE[0x461] = 1";
            return false;
        }
        tbase = s->pe[0x462];
        tstride = s->pe[0x463];
        tbpp = a6700_gpe_fmt_bpp(s->pe[0x464]);
        u = sw[3] & 0x1FFF;
        v = (sw[3] >> 16) & 0x1FFF;
        if (!tbpp || !tstride) {
            *why = "texture format or stride not modelled";
            return false;
        }
        if (tbpp == 1 && (s->pe[0x730] & 0xF) != 0) {
            *why = "8-bit texture with PE[0x730] != 0 not decoded";
            return false;
        }
        kind = tbpp == 1 ? (dbpp == 2 ? "blit8to16-spc" : "blit8to32-spc")
                         : (dbpp == 2 ? "blit16-spc" : "blit32-spc");
    } else {
        uint32_t cf = h0 & 0xE0;

        if (cf == 0x60 && dbpp == 2) {
            a6700_gpe_px_get(2, (const uint8_t *)&sw[3], col);
        } else if (cf == 0 && dbpp == 4) {
            a6700_gpe_px_get(4, (const uint8_t *)&sw[3], col);
        } else {
            *why = "fill colour format does not match the destination";
            return false;
        }
        kind = dbpp == 2 ? "fill16-spc" : "fill32-spc";
    }
    x0 = MAX(x, cx0);
    y0 = MAX(y, cy0);
    x1 = MIN(x + (int32_t)w - 1, cx1);
    y1 = MIN(y + (int32_t)h - 1, cy1);
    if (x0 > x1 || y0 > y1) {
        return true;                    /* fully clipped: nothing to write */
    }
    cw = x1 - x0 + 1;
    ch = y1 - y0 + 1;
    if (!dstride || (uint32_t)x1 >= dstride) {
        *why = "destination stride smaller than the rectangle";
        return false;
    }
    dpa = dbase + ((uint32_t)y0 * dstride + x0) * dbpp;
    if (!a6700_gpe_span_ok(s, dpa, cw, ch, dstride, dbpp)) {
        *why = "destination out of DRAM";
        return false;
    }
    if (tex) {
        uint32_t tx = u + (x0 - x), ty = v + (y0 - y);

        /*
         * E9451: SPC reg 1 = texture wrap masks (libgpe BitBlitSPC
         * 0xbc4c..0xbcf8 [O]): u mask in bits 12..0, v mask in bits 28..16.
         * A mask is 0x1FFF (identity) when the destination size equals the
         * texture size, else texture size - 1 (power of two; PE[0x474] =
         * (w-1) << 16 | (h-1)).  [I] texel = origin + ((u+dx) & umask,
         * (v+dy) & vmask): a tiled texture.  Identity masks keep the
         * pre-E9451 path byte for byte.
         */
        if (s->spc_set & 0x2) {
            umask = s->spc[1] & 0x1FFF;
            vmask = (s->spc[1] >> 16) & 0x1FFF;
            wrap = umask != 0x1FFF || vmask != 0x1FFF;
        }
        if (wrap) {
            /* texels read per row (from column 0) and rows touched */
            uint32_t vr0 = vmask == 0x1FFF ? ty : 0;
            uint32_t vrn = vmask == 0x1FFF ? ch : vmask + 1;

            rw = umask == 0x1FFF ? tx + cw : umask + 1;
            if ((umask & (umask + 1)) || (vmask & (vmask + 1)) ||
                rw > tstride || tx + cw > 0x2000 || ty + ch > 0x2000 ||
                !a6700_gpe_span_ok(s, tbase + vr0 * tstride * tbpp, rw, vrn,
                                   tstride, tbpp)) {
                *why = "wrapped texture: mask not 2^n-1 or tile out of DRAM";
                return false;
            }
            trow = g_malloc((size_t)rw * tbpp);
        } else if (tx + cw > tstride ||
            !a6700_gpe_span_ok(s, tbase + (ty * tstride + tx) * tbpp, cw, ch,
                               tstride, tbpp)) {
            *why = "texture out of DRAM or stride";
            return false;
        } else {
            trow = g_malloc((size_t)cw * tbpp);
        }
    }
    drow = g_malloc((size_t)cw * dbpp);
    for (yy = 0; ok && yy < (int32_t)ch; yy++) {
        uint32_t rpa = dpa + (uint32_t)yy * dstride * dbpp;
        uint32_t i;

        if (bl.mode != 0 && !a6700_gpe_mem_rw(s, rpa, drow, (size_t)cw * dbpp, false)) {
            ok = false;
            break;
        }
        if (tex && wrap) {
            uint32_t tpa = tbase + ((v + (y0 - y) + yy) & vmask) * tstride * tbpp;

            if (!a6700_gpe_mem_rw(s, tpa, trow, (size_t)rw * tbpp, false)) {
                ok = false;
                break;
            }
        } else if (tex) {
            uint32_t tpa = tbase + ((v + (y0 - y) + yy) * tstride + u + (x0 - x)) * tbpp;

            if (!a6700_gpe_mem_rw(s, tpa, trow, (size_t)cw * tbpp, false)) {
                ok = false;
                break;
            }
        }
        for (i = 0; i < cw; i++) {
            uint8_t sc[4], dc[4];
            uint32_t ti = wrap ? ((u + (x0 - x) + i) & umask) : i;

            if (tex && tbpp == 1) {
                a6700_gpe_tex8(s, trow[ti], sc);
            } else if (tex) {
                a6700_gpe_px_get(tbpp, trow + ti * tbpp, sc);
            } else {
                memcpy(sc, col, 4);
            }
            if (bl.mode == 0) {
                a6700_gpe_px_put(dbpp, drow + i * dbpp, sc);
            } else {
                a6700_gpe_px_get(dbpp, drow + i * dbpp, dc);
                a6700_gpe_blend_px(&bl, sc, dc);
                a6700_gpe_px_put(dbpp, drow + i * dbpp, dc);
            }
        }
        ok = a6700_gpe_mem_rw(s, rpa, drow, (size_t)cw * dbpp, true);
    }
    g_free(drow);
    g_free(trow);
    if (!ok) {
        *why = "DRAM access failed";
        return false;
    }
    s->draw_count++;
    if (tex) {
        s->blit_count++;
    } else {
        s->fill_count++;
    }
    if (s->draw_count <= 64 || (s->draw_count % 256) == 0) {
        qemu_log("a6700-gpe%u: draw #%llu %s flags=0x%04x %ux%u at %d,%d dst=0x%08x "
                 "dstride=%u blend=%u/0x%08x/%u/%u/%u src=0x%08x sstride=%u uv=%u,%u "
                 "spc1=0x%08x tex8=0x%x/0x%08x\n",
                 s->id, (unsigned long long)s->draw_count, kind, h0, cw, ch, x0, y0,
                 dpa, dstride, bl.mode, bl.fac, bl.c8, bl.c9, bl.glob, tbase, tstride,
                 u, v, s->spc[1], s->pe[0x740], s->pe[0x741]);
    }
    a6700_scanout_draw(s->scanout, s->id, s->draw_count, tex ? 0x10 : 0x90, kind,
                       dpa, cw, ch, dstride, dbpp, tbase, tstride);
    return true;
}

/*
 * E9449: zoom sprite, type 0x2 (libgpe cslMakeZoomSprite 0x145c0; 11 words per
 * cslSetCmSprite 0x141d0) [O for the layout], as u16 h[0..21]: h0 = 0x2000 | flags,
 * h2/h3 = destination x/y, h4/h5 = w-1/h-1, h6/h7 = texture origin u/v, h8/h9 =
 * source extent w-1/h-1, h12|h13<<16 = v step, h14..15 = u start, h16..17 = v start
 * (int32), h18|h19<<16 = u step; start and step are source pixels in 11-bit fixed
 * point (x 2048).  The texture comes from PE[0x461..0x464] as for the type-1 sprite.
 * Model: nearest texel, clamped to the source extent [A]; flag 0x10 (the encoder adds
 * a half-texel offset with it, a filtered mode [I]) is sampled as nearest [A]; flag
 * 0x20 (integer start values) is refused.
 */
static bool a6700_gpe_spc_zoom(A6700Gpe *s, const uint32_t *sw, const char **why)
{
    uint16_t hw[22];
    uint32_t dbase = s->pe[0x20];
    uint32_t dstride = (s->pe[0x21] >> 16) & 0x3FF8;
    unsigned dbpp = a6700_gpe_fmt_bpp(s->pe[0x21]);
    uint32_t tbase = s->pe[0x462], tstride = s->pe[0x463];
    unsigned tbpp = a6700_gpe_fmt_bpp(s->pe[0x464]);
    A6700GpeBlend bl = {
        .mode = s->pe[0x760], .fac = s->pe[0x770], .c8 = s->pe[0x772] & 0xFF,
        .c9 = s->pe[0x773] & 0xFF, .glob = s->pe[0x774] & 0xFF,
    };
    int32_t cx0 = 0, cy0 = 0, cx1 = 0x3FFF, cy1 = 0x3FFF;
    int32_t x, y, x0, y0, x1, y1, ustart, vstart;
    uint32_t w, h, u0, v0, sw_, sh_, ustep, vstep, cw, ch, dpa, j, i;
    uint8_t *drow, *trow;
    bool ok = true;
    unsigned k;

    for (k = 0; k < 22; k++) {
        hw[k] = (sw[k / 2] >> (16 * (k & 1))) & 0xFFFF;
    }
    x = hw[2] & 0x3FFF;
    y = hw[3] & 0x3FFF;
    w = (hw[4] & 0x1FFF) + 1;
    h = (hw[5] & 0x1FFF) + 1;
    u0 = hw[6] & 0x1FFF;
    v0 = hw[7] & 0x1FFF;
    sw_ = (hw[8] & 0x1FFF) + 1;
    sh_ = (hw[9] & 0x1FFF) + 1;
    vstep = hw[12] | ((uint32_t)(hw[13] & 0x1FF) << 16);
    ustart = (int32_t)(hw[14] | ((uint32_t)hw[15] << 16));
    vstart = (int32_t)(hw[16] | ((uint32_t)hw[17] << 16));
    ustep = hw[18] | ((uint32_t)(hw[19] & 0x1FF) << 16);
    if (hw[0] & 0x20) {
        *why = "zoom sprite with flag 0x20 (integer start) not decoded";
        return false;
    }
    if (dbpp != 2 && dbpp != 4) {
        *why = "destination format code not modelled";
        return false;
    }
    if (s->pe[0x461] != 1 || !tbpp || !tstride) {
        *why = "zoom sprite texture state not modelled";
        return false;
    }
    if (tbpp == 1 && (s->pe[0x730] & 0xF) != 0) {
        *why = "8-bit texture with PE[0x730] != 0 not decoded";
        return false;
    }
    if (!a6700_gpe_blend_ok(&bl)) {
        *why = "blend mode or factor code not decoded";
        return false;
    }
    if ((s->spc_set & 0x18) == 0x18) {
        cx0 = s->spc[3] & 0x3FFF;
        cy0 = (s->spc[3] >> 16) & 0x3FFF;
        cx1 = s->spc[4] & 0x3FFF;
        cy1 = (s->spc[4] >> 16) & 0x3FFF;
    }
    x0 = MAX(x, cx0);
    y0 = MAX(y, cy0);
    x1 = MIN(x + (int32_t)w - 1, cx1);
    y1 = MIN(y + (int32_t)h - 1, cy1);
    if (x0 > x1 || y0 > y1) {
        return true;
    }
    cw = x1 - x0 + 1;
    ch = y1 - y0 + 1;
    if (!dstride || (uint32_t)x1 >= dstride || u0 + sw_ > tstride) {
        *why = "zoom sprite stride smaller than the rectangle";
        return false;
    }
    dpa = dbase + ((uint32_t)y0 * dstride + x0) * dbpp;
    if (!a6700_gpe_span_ok(s, dpa, cw, ch, dstride, dbpp) ||
        !a6700_gpe_span_ok(s, tbase + (v0 * tstride + u0) * tbpp, sw_, sh_, tstride,
                           tbpp)) {
        *why = "zoom sprite out of DRAM";
        return false;
    }
    drow = g_malloc((size_t)cw * dbpp);
    trow = g_malloc((size_t)sw_ * tbpp);
    for (j = 0; ok && j < ch; j++) {
        uint32_t rpa = dpa + j * dstride * dbpp;
        int64_t vv = ((int64_t)vstart + (int64_t)(y0 - y + j) * vstep) >> 11;
        uint32_t sy = v0 + (uint32_t)MIN(MAX(vv, 0), (int64_t)sh_ - 1);

        if (!a6700_gpe_mem_rw(s, tbase + (sy * tstride + u0) * tbpp, trow,
                              (size_t)sw_ * tbpp, false) ||
            (bl.mode != 0 && !a6700_gpe_mem_rw(s, rpa, drow, (size_t)cw * dbpp, false))) {
            ok = false;
            break;
        }
        for (i = 0; i < cw; i++) {
            int64_t uu = ((int64_t)ustart + (int64_t)(x0 - x + i) * ustep) >> 11;
            uint32_t sx = (uint32_t)MIN(MAX(uu, 0), (int64_t)sw_ - 1);
            uint8_t sc[4], dc[4];

            if (tbpp == 1) {
                a6700_gpe_tex8(s, trow[sx], sc);
            } else {
                a6700_gpe_px_get(tbpp, trow + sx * tbpp, sc);
            }
            if (bl.mode == 0) {
                a6700_gpe_px_put(dbpp, drow + i * dbpp, sc);
            } else {
                a6700_gpe_px_get(dbpp, drow + i * dbpp, dc);
                a6700_gpe_blend_px(&bl, sc, dc);
                a6700_gpe_px_put(dbpp, drow + i * dbpp, dc);
            }
        }
        ok = a6700_gpe_mem_rw(s, rpa, drow, (size_t)cw * dbpp, true);
    }
    g_free(drow);
    g_free(trow);
    if (!ok) {
        *why = "DRAM access failed";
        return false;
    }
    s->draw_count++;
    s->blit_count++;
    if (s->draw_count <= 64 || (s->draw_count % 256) == 0) {
        qemu_log("a6700-gpe%u: draw #%llu zoom%u-spc flags=0x%04x %ux%u at %d,%d "
                 "dst=0x%08x src=0x%08x sstride=%u uv=%u,%u ext=%ux%u start=%d,%d "
                 "step=0x%x,0x%x blend=%u\n", s->id,
                 (unsigned long long)s->draw_count, dbpp * 8, hw[0], cw, ch, x0, y0,
                 dpa, tbase, tstride, u0, v0, sw_, sh_, ustart, vstart, ustep, vstep,
                 bl.mode);
    }
    a6700_scanout_draw(s->scanout, s->id, s->draw_count, 0x20, "zoom-spc",
                       dpa, cw, ch, dstride, dbpp, tbase, tstride);
    return true;
}

/* CME blend fill op 0xE3 (FillRect 0xc500: format 0 with a blend mode): RGBA4444 colour
 * PE[0xB07] over a 16-bit destination with the 0xB01..0xB06 blend registers. */
static bool a6700_gpe_cme_blend_fill(A6700Gpe *s, uint32_t w, uint32_t h, uint32_t dst,
                                     uint32_t dstride)
{
    A6700GpeBlend bl = {
        .mode = s->pe[0xB01], .fac = s->pe[0xB02], .c8 = s->pe[0xB04] & 0xFF,
        .c9 = s->pe[0xB05] & 0xFF, .glob = s->pe[0xB06] & 0xFF,
    };
    uint16_t c16 = s->pe[0xB07];
    uint8_t col[4], *row;
    uint32_t y, i;
    bool ok = true;

    if (!a6700_gpe_blend_ok(&bl) || bl.mode == 0) {
        return false;
    }
    a6700_gpe_px_get(2, (const uint8_t *)&c16, col);
    row = g_malloc((size_t)w * 2);
    for (y = 0; ok && y < h; y++) {
        uint32_t rpa = dst + y * dstride * 2;

        ok = a6700_gpe_mem_rw(s, rpa, row, (size_t)w * 2, false);
        for (i = 0; ok && i < w; i++) {
            uint8_t dc[4];

            a6700_gpe_px_get(2, row + 2 * i, dc);
            a6700_gpe_blend_px(&bl, col, dc);
            a6700_gpe_px_put(2, row + 2 * i, dc);
        }
        ok = ok && a6700_gpe_mem_rw(s, rpa, row, (size_t)w * 2, true);
    }
    g_free(row);
    return ok;
}

static void a6700_gpe_cmf_run_spc(A6700Gpe *s, const uint32_t *words, uint32_t n)
{
    uint32_t i = 0, k;
    const char *why = NULL;

    while (i < n) {
        uint32_t w0 = words[i];
        unsigned type = (w0 >> 12) & 0xF;
        uint32_t len;

        if (w0 == A6700_GPE_SFIFO_TERM) {
            i++;
            continue;
        }
        switch (type) {
        case 0xE:
        case 0xB:
            len = 2 * ((w0 & 7) + 1);
            break;
        case 0x9:
        case 0x1:
            len = 4;
            break;
        case 0x2:
            len = 11;                   /* cslSetCmSprite: zoom sprite [O] */
            break;
        case 0x0:
            len = 1;
            break;
        default:
            a6700_gpe_spc_dump(s, words, n, i, "sprite type not modelled");
            return;
        }
        if (i + len > n) {
            a6700_gpe_spc_dump(s, words, n, i, "sprite overruns the command");
            return;
        }
        switch (type) {
        case 0xE:
            for (k = 0; k < len / 2; k++) {
                uint32_t reg = (words[i + 2 * k] >> 16) & 0xFFFF;

                if (reg >= A6700_GPE_PE_REGS) {
                    a6700_gpe_spc_dump(s, words, n, i, "PE register out of range");
                    return;
                }
                s->pe[reg] = words[i + 2 * k + 1];
            }
            break;
        case 0xB:
            for (k = 0; k < len / 2; k++) {
                uint32_t reg = (words[i + 2 * k] >> 16) & 0xFFFF;

                if (reg >= 16) {
                    a6700_gpe_spc_dump(s, words, n, i, "SPC register out of range");
                    return;
                }
                s->spc[reg] = words[i + 2 * k + 1];
                s->spc_set |= 1u << reg;
            }
            break;
        case 0x9:
        case 0x1:
            if (!a6700_gpe_spc_sprite(s, &words[i], type == 0x1, &why)) {
                a6700_gpe_spc_dump(s, words, n, i, why);
                return;
            }
            break;
        case 0x2:
            if (!a6700_gpe_spc_zoom(s, &words[i], &why)) {
                a6700_gpe_spc_dump(s, words, n, i, why);
                return;
            }
            break;
        case 0x0:
            if (w0 != 0) {
                a6700_gpe_spc_dump(s, words, n, i, "type-0 sprite is not a NOP");
                return;
            }
            break;
        }
        i += len;
    }

    /* CME register set: PE[0xB00] <- 1 starts it (mpgpe FillRect/BitBlit). */
    if (s->pe[0xB00] & 1) {
        s->pe[0xB00] = 0;
        if (!a6700_gpe_draw_execute(s, false)) {
            s->pe[0] = 0;
            return;
        }
    }
    if (s->pe[0] & 1) {
        s->pe[0] = 0;
        s->status[0] |= A6700_GPE_SYNC_BIT;
        a6700_gpe_update(s);
    } else {
        s->spc_async++;
        if (s->spc_async <= 16) {
            qemu_log_mask(LOG_UNIMP,
                          "a6700-gpe%u: fire-and-forget command (PE[0]=0) executed "
                          "#%llu, no completion (none armed, E9445)\n",
                          s->id, (unsigned long long)s->spc_async);
        }
    }
}

static void a6700_gpe_cmf_doorbell(A6700Gpe *s)
{
    uint32_t d0, d1, n, pa, i, entry;
    uint32_t *words;

    if (!s->draw) {
        return;
    }
    if (!s->cmf_enabled || !s->cmf_base || !s->cmf_entries) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "a6700-gpe%u: CMF doorbell with ring base=0x%08x entries=%u "
                      "enabled=%u, no completion\n",
                      s->id, s->cmf_base, s->cmf_entries, s->cmf_enabled);
        return;
    }
    entry = s->cmf_tail;
    if (!a6700_gpe_mem_rw(s, s->cmf_base + entry * 8, &d0, 4, false) ||
        !a6700_gpe_mem_rw(s, s->cmf_base + entry * 8 + 4, &d1, 4, false)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "a6700-gpe%u: CMF ring entry %u out of DRAM, no completion\n",
                      s->id, entry);
        return;
    }
    /*
     * One doorbell consumes one ring entry whether or not the command is
     * modelled.  Advance before validating: returning early with the tail
     * unchanged would make every later doorbell decode this slot again, so
     * the model would never catch up with the producer (and after the ring
     * wraps a completion could be attributed to a different draw).
     */
    s->cmf_tail = (s->cmf_tail + 1) % s->cmf_entries;
    s->cmf_pending = 0;
    if (!(d0 & 0x40000000)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "a6700-gpe%u: CMF ring entry %u not valid (0x%08x), no completion\n",
                      s->id, entry, d0);
        return;
    }
    n = (d0 & 0x3FFFFFFF) + 1;
    pa = (d1 & 0x3FFFFFFF) << 2;
    if (n > 4096) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "a6700-gpe%u: CMF command %u words too large, no completion\n",
                      s->id, n);
        return;
    }
    words = g_new(uint32_t, n);
    if (!a6700_gpe_mem_rw(s, pa, words, (size_t)n * 4, false)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "a6700-gpe%u: CMF command 0x%08x + %u words out of DRAM, "
                      "no completion\n", s->id, pa, n);
        g_free(words);
        return;
    }
    if (s->spc_draw) {
        a6700_gpe_cmf_run_spc(s, words, n);
        g_free(words);
        return;
    }

    i = 0;
    while (i < n) {
        uint32_t w0 = words[i];
        unsigned type = (w0 >> 12) & 0xF;
        unsigned count = (w0 & 7) + 1;
        unsigned k;

        if (type != 0xE) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "a6700-gpe%u: sprite type 0x%x at word %u not modelled, "
                          "no completion\n", s->id, type, i);
            s->pe[0] = 0;
            g_free(words);
            return;
        }
        if (i + 2 * count > n) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "a6700-gpe%u: sprite at word %u overruns command, "
                          "no completion\n", s->id, i);
            s->pe[0] = 0;
            g_free(words);
            return;
        }
        for (k = 0; k < count; k++) {
            uint32_t reg = (words[i + 2 * k] >> 16) & 0xFFFF;
            uint32_t val = words[i + 2 * k + 1];

            if (reg >= A6700_GPE_PE_REGS) {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "a6700-gpe%u: PE register 0x%x out of range, "
                              "no completion\n", s->id, reg);
                s->pe[0] = 0;
                g_free(words);
                return;
            }
            s->pe[reg] = val;
        }
        i += 2 * count;
        if (i < n && words[i] == A6700_GPE_SFIFO_TERM) {
            i++;
        }
    }
    g_free(words);

    /* PE[0] <- 1 is a one-shot start strobe: consume it so a later
     * register-only command cannot re-run this draw set. */
    if (s->pe[0] & 1) {
        s->pe[0] = 0;
        a6700_gpe_draw_execute(s, true);
    } else {
        qemu_log_mask(LOG_UNIMP,
                      "a6700-gpe%u: CMF command has PE[0]=0 (async), not executed\n",
                      s->id);
    }
}

static uint64_t a6700_gpe_read(void *opaque, hwaddr off, unsigned size)
{
    A6700Gpe *s = opaque;

    switch (off) {
    case 0x0:   /* not logged: the library polls it */
        return A6700_GPE_DEPTH - s->cfill;
    case 0x60:
        return A6700_GPE_DEPTH - s->sfill;
    case 0x78:
        /* CMF::GetCMCount: entries the engine has not consumed yet. */
        return s->cmf_pending;
    case 0x14:
    case 0x108:
        qemu_log_mask(LOG_UNIMP, "a6700-gpe%u: read  +0x%x -> 0x%x (status)\n", s->id,
                      (unsigned)off, s->status[off == 0x108]);
        return s->status[off == 0x108];
    }
    A6700_LOG_RL("gpe-read", LOG_UNIMP, "a6700-gpe%u: read  +0x%x -> 0x%x\n", s->id,
                 (unsigned)off, s->r[off >> 2]);
    return s->r[off >> 2];
}

static void a6700_gpe_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    A6700Gpe *s = opaque;

    switch (off) {
    case 0x0:
        a6700_gpe_push(s, &s->cfifo[0], &s->cfill, "cfifo0", val);
        return;
    case 0x120:
        a6700_gpe_push(s, &s->cfifo[1], &s->cfill, "cfifo1", val);
        return;
    case 0x60:
        a6700_gpe_push(s, &s->sfifo, &s->sfill, "sfifo", val);
        return;
    case 0x70:
        s->r[off >> 2] = val;
        s->cmf_base = val;
        qemu_log("a6700-gpe%u: CMF ring base <- 0x%08x\n", s->id, s->cmf_base);
        return;
    case 0x74:
        s->r[off >> 2] = val;
        s->cmf_entries = ((uint32_t)val & 0xFFFF) + 1;
        if (s->cmf_entries > 4096) {
            s->cmf_entries = 4096;
        }
        qemu_log("a6700-gpe%u: CMF ring entries <- %u\n", s->id, s->cmf_entries);
        return;
    case 0x78:
        if (!s->draw) {
            qemu_log_mask(LOG_UNIMP,
                          "a6700-gpe%u: CMF doorbell 0x%x ignored (gpe-draw=off)\n",
                          s->id, (uint32_t)val);
            return;
        }
        qemu_log("a6700-gpe%u: CMF doorbell <- 0x%x\n", s->id, (uint32_t)val);
        s->cmf_pending++;
        a6700_gpe_cmf_doorbell(s);
        return;
    case 0x80:
        s->r[off >> 2] = val;
        s->cmf_enabled = !!(val & 1);
        if (s->cmf_enabled) {
            s->cmf_tail = 0;
            s->cmf_pending = 0;
        }
        qemu_log("a6700-gpe%u: CMF enable <- 0x%x\n", s->id, (uint32_t)val);
        return;
    }
    A6700_LOG_RL("gpe-write", LOG_UNIMP, "a6700-gpe%u: write +0x%x <- 0x%x\n", s->id,
                 (unsigned)off, (uint32_t)val);
    switch (off) {
    case 0x10:
    case 0x104:
        s->status[off == 0x104] &= ~(uint32_t)val;
        break;
    case 0x14:
    case 0x108:
        return;                      /* status is read-only in the handlers' use */
    }
    s->r[off >> 2] = val;
    a6700_gpe_update(s);
}

static const MemoryRegionOps a6700_gpe_ops = {
    .read = a6700_gpe_read,
    .write = a6700_gpe_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const VMStateDescription vmstate_a6700_gpe_fifo = {
    .name = "a6700-gpe-fifo",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (VMStateField[]) {
        VMSTATE_UINT32_ARRAY(word, A6700GpeFifo, A6700_GPE_DEPTH),
        VMSTATE_UINT32(head, A6700GpeFifo),
        VMSTATE_UINT32(tail, A6700GpeFifo),
        VMSTATE_UINT32(count, A6700GpeFifo),
        VMSTATE_BOOL(in_packet, A6700GpeFifo),
        VMSTATE_UINT32(header, A6700GpeFifo),
        VMSTATE_UINT32(reg, A6700GpeFifo),
        VMSTATE_UINT32(remaining, A6700GpeFifo),
        VMSTATE_BOOL(pending_sync, A6700GpeFifo),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_a6700_gpe = {
    .name = "a6700-gpe",
    .version_id = 3,
    .minimum_version_id = 1,
    .fields = (VMStateField[]) {
        VMSTATE_BOOL(execute, A6700Gpe),
        VMSTATE_BOOL_V(sfifo_complete, A6700Gpe, 2),
        VMSTATE_UINT32_V(sfifo_remaining, A6700Gpe, 2),
        VMSTATE_UINT32(cfill, A6700Gpe),
        VMSTATE_UINT32(sfill, A6700Gpe),
        VMSTATE_UINT32_ARRAY(status, A6700Gpe, 2),
        VMSTATE_UINT32_ARRAY(r, A6700Gpe, A6700_GPE_SIZE / 4),
        VMSTATE_UINT32_ARRAY(pe, A6700Gpe, A6700_GPE_PE_REGS),
        VMSTATE_STRUCT_ARRAY(cfifo, A6700Gpe, 2, 1, vmstate_a6700_gpe_fifo, A6700GpeFifo),
        VMSTATE_STRUCT(sfifo, A6700Gpe, 1, vmstate_a6700_gpe_fifo, A6700GpeFifo),
        VMSTATE_TIMER_PTR(drain, A6700Gpe),
        VMSTATE_BOOL_V(draw, A6700Gpe, 3),
        VMSTATE_UINT64_V(ram_size, A6700Gpe, 3),
        VMSTATE_UINT32_V(cmf_base, A6700Gpe, 3),
        VMSTATE_UINT32_V(cmf_entries, A6700Gpe, 3),
        VMSTATE_UINT32_V(cmf_tail, A6700Gpe, 3),
        VMSTATE_UINT32_V(cmf_pending, A6700Gpe, 3),
        VMSTATE_BOOL_V(cmf_enabled, A6700Gpe, 3),
        VMSTATE_UINT64_V(draw_count, A6700Gpe, 3),
        VMSTATE_UINT64_V(fill_count, A6700Gpe, 3),
        VMSTATE_UINT64_V(blit_count, A6700Gpe, 3),
        VMSTATE_END_OF_LIST()
    },
};

static void a6700_create_gpe(MemoryRegion *sysmem, DeviceState *gic, unsigned id,
                             hwaddr base, bool execute, bool sfifo_complete,
                             bool draw, bool spc_draw, uint64_t ram_size,
                             A6700Scanout *scanout)
{
    A6700Gpe *s = g_new0(A6700Gpe, 1);

    s->id = id;
    s->execute = execute;
    s->sfifo_complete = sfifo_complete;
    s->draw = draw;
    s->spc_draw = spc_draw;
    s->ram_size = ram_size;
    s->scanout = scanout;
    s->irq[0] = qdev_get_gpio_in(gic, 22 + 2 * id);
    s->irq[1] = qdev_get_gpio_in(gic, 23 + 2 * id);
    s->drain = timer_new_ns(QEMU_CLOCK_VIRTUAL, a6700_gpe_drain, s);
    memory_region_init_io(&s->mr, NULL, &a6700_gpe_ops, s, "a6700-gpe", A6700_GPE_SIZE);
    memory_region_add_subregion_overlap(sysmem, base, &s->mr, 1);
    vmstate_register(NULL, (int)(base >> 12), &vmstate_a6700_gpe, s);
}

/*
 * display-scanout=on: the stage-1 diagnostic tap (see the block comment above the
 * A6700Scanout type). Everything below only reads guest DRAM and writes host files
 * under scanout-dir; it never touches guest-visible state, and a NULL tap is the
 * default machine.
 */

static const char *a6700_scanout_format(unsigned bpp)
{
    return bpp == 2 ? "rgba4444" : "rgba8888";
}

/* rgba4444 | rgba8888 | rrggbbaa32 (the same 32-bpp layout under its old name). */
static unsigned a6700_scanout_bpp_from_name(const char *name)
{
    if (!name || !*name) {
        return 0;
    }
    if (!g_ascii_strcasecmp(name, "rgba4444")) {
        return 2;
    }
    if (!g_ascii_strcasecmp(name, "rgba8888") ||
        !g_ascii_strcasecmp(name, "rrggbbaa32")) {
        return 4;
    }
    return 0;
}

static const char *a6700_scanout_json_bool(bool v)
{
    return v ? "true" : "false";
}

static uint32_t a6700_scanout_pixel(const uint8_t *row, unsigned bpp, uint32_t x)
{
    return bpp == 2 ? (uint32_t)lduw_le_p(row + 2 * x) : ldl_le_p(row + 4 * x);
}

/* Whole window, read-only, from guest DRAM. Never zero-fills. */
static bool a6700_scanout_read(const A6700Scanout *tap,
                               const A6700ScanoutSurface *surf, uint8_t *buf)
{
    return address_space_rw(&address_space_memory, A6700_RAM_BASE + surf->base,
                            MEMTXATTRS_UNSPECIFIED, buf, surf->bytes, false) ==
           MEMTX_OK;
}

/*
 * Pixel statistics over the visible width of every row; row padding is part of the
 * raw file but not of the image, exactly like tools/research/a6700_fbdump.py.
 */
static void a6700_scanout_analyse(const A6700ScanoutSurface *surf,
                                  const uint8_t *buf, bool *all_zero,
                                  bool *uniform, uint32_t *first,
                                  uint64_t *nonzero)
{
    uint64_t row_bytes = (uint64_t)surf->stride_px * surf->bpp;
    uint32_t x, y;
    bool seen = false;
    uint32_t f = 0;

    *all_zero = true;
    *uniform = true;
    *nonzero = 0;
    *first = 0;
    for (y = 0; y < surf->height; y++) {
        const uint8_t *row = buf + (uint64_t)y * row_bytes;

        for (x = 0; x < surf->width; x++) {
            uint32_t v = a6700_scanout_pixel(row, surf->bpp, x);

            if (v) {
                *all_zero = false;
                (*nonzero)++;
            }
            if (!seen) {
                seen = true;
                f = v;
            } else if (v != f) {
                *uniform = false;
            }
        }
    }
    *first = f;
}

/*
 * The console is a viewer of the same window: 32-bpp xRGB, alpha dropped (the raw
 * receipt keeps RGBA4444 alpha and a6700_fbdump keeps it in the PNG). It is not a
 * second pixel source and it never writes guest memory.
 */
static void a6700_scanout_blit(A6700Scanout *tap,
                               const A6700ScanoutSurface *surf,
                               const uint8_t *buf)
{
#ifdef CONFIG_PIXMAN
    uint64_t row_bytes = (uint64_t)surf->stride_px * surf->bpp;
    DisplaySurface *ds;
    uint8_t *out;
    int stride;
    uint32_t x, y;

    if (!tap->con) {
        return;
    }
    ds = qemu_create_displaysurface(surf->width, surf->height);
    out = surface_data(ds);
    stride = surface_stride(ds);
    for (y = 0; y < surf->height; y++) {
        const uint8_t *row = buf + (uint64_t)y * row_bytes;
        uint32_t *dst = (uint32_t *)(out + (uint64_t)y * stride);

        for (x = 0; x < surf->width; x++) {
            uint32_t v = a6700_scanout_pixel(row, surf->bpp, x);
            unsigned r, g, b;

            if (surf->bpp == 2) {
                r = ((v >> 12) & 0xF) * 0x11;
                g = ((v >> 8) & 0xF) * 0x11;
                b = ((v >> 4) & 0xF) * 0x11;
            } else {
                r = (v >> 24) & 0xFF;
                g = (v >> 16) & 0xFF;
                b = (v >> 8) & 0xFF;
            }
            dst[x] = rgb_to_pixel32(r, g, b);
        }
    }
    dpy_gfx_replace_surface(tap->con, ds);
    dpy_gfx_update_full(tap->con);
#else
    (void)tap;
    (void)surf;
    (void)buf;
#endif
}

static void a6700_scanout_console_refresh(A6700Scanout *tap)
{
    const A6700ScanoutSurface *surf;
    g_autofree uint8_t *buf = NULL;

    if (!tap->con || tap->active < 0) {
        return;
    }
    surf = &tap->surf[tap->active];
    if (!surf->latched) {
        return;
    }
    buf = g_try_malloc(surf->bytes);
    if (!buf || !a6700_scanout_read(tap, surf, buf)) {
        return;
    }
    a6700_scanout_blit(tap, surf, buf);
}

static A6700_GFX_UPDATE_RET a6700_scanout_gfx_update(void *opaque)
{
    a6700_scanout_console_refresh(opaque);
    return A6700_GFX_UPDATE_DONE;
}

static void a6700_scanout_console_invalidate(void *opaque)
{
    a6700_scanout_console_refresh(opaque);
}

static const GraphicHwOps a6700_scanout_console_ops = {
    .invalidate = a6700_scanout_console_invalidate,
    .gfx_update = a6700_scanout_gfx_update,
};

/*
 * One snapshot: read the latched window, hash it, report its statistics, write the
 * raw dump and then the JSON receipt (so a receipt always names an existing raw).
 */
static void a6700_scanout_snapshot(A6700Scanout *tap, int idx, unsigned gpe,
                                   uint64_t draw_count, uint32_t op,
                                   const char *kind, uint32_t dst, uint32_t w,
                                   uint32_t h, uint32_t dstride, uint32_t sstride,
                                   uint32_t src)
{
    A6700ScanoutSurface *surf = &tap->surf[idx];
    const char *fmt = a6700_scanout_format(surf->bpp);
    g_autofree uint8_t *buf = NULL;
    g_autofree gchar *sha = NULL;
    g_autofree gchar *stem = NULL;
    g_autofree gchar *raw_name = NULL;
    g_autofree gchar *json_name = NULL;
    g_autofree gchar *png_name = NULL;
    g_autofree gchar *raw_path = NULL;
    g_autofree gchar *json_path = NULL;
    g_autofree gchar *png_path = NULL;
    g_autofree gchar *fbdump = NULL;
    g_autofree gchar *json = NULL;
    GError *err = NULL;
    bool all_zero, uniform, is_content;
    uint32_t first;
    uint64_t nonzero;
    int64_t now_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    buf = g_try_malloc(surf->bytes);
    if (!buf) {
        error_printf("a6700-scanout: snapshot of surf %d (%" PRIu64 " bytes) "
                     "failed: out of host memory, no file\n", idx, surf->bytes);
        tap->io_failed = true;
        return;
    }
    if (!a6700_scanout_read(tap, surf, buf)) {
        error_printf("a6700-scanout: snapshot of surf %d base=0x%08x %" PRIu64
                     " bytes failed: guest read not MEMTX_OK, no file\n",
                     idx, surf->base, surf->bytes);
        tap->io_failed = true;
        return;
    }
    sha = g_compute_checksum_for_data(G_CHECKSUM_SHA256, buf, surf->bytes);
    a6700_scanout_analyse(surf, buf, &all_zero, &uniform, &first, &nonzero);
    /*
     * Declared content rule (E9253 section 5 A3): a non-empty picture needs more
     * than one draw into the window, so draw #1 can never be reported as content
     * even if it filled a colour.
     */
    is_content = nonzero > 0 && draw_count >= 2;

    stem = g_strdup_printf("surf%d-c%04" PRIu64 "-draw%016" PRIu64
                           "-%ux%u-%s", idx, tap->capture_index, draw_count,
                           surf->width, surf->height, fmt);
    raw_name = g_strdup_printf("%s.raw", stem);
    json_name = g_strdup_printf("%s.json", stem);
    png_name = g_strdup_printf("%s.png", stem);
    raw_path = g_build_filename(tap->dir, raw_name, NULL);
    json_path = g_build_filename(tap->dir, json_name, NULL);
    png_path = g_build_filename(tap->dir, png_name, NULL);

    if (!g_file_set_contents(raw_path, (const char *)buf, (gssize)surf->bytes,
                             &err)) {
        error_printf("a6700-scanout: raw write failed (%s): %s\n", raw_path,
                     err->message);
        g_clear_error(&err);
        tap->io_failed = true;
        return;
    }

    fbdump = g_strdup_printf("python3 -m tools.research.a6700_fbdump convert %s "
                             "--format %s --width %u --height %u --stride %u "
                             "--out %s", raw_path, fmt, surf->width, surf->height,
                             surf->stride_px, png_path);
    json = g_strdup_printf(
        "{\n"
        "  \"tool\": \"a6700-scanout tap (E9271, design E9253)\",\n"
        "  \"labels\": [\n"
        "    \"diagnostic draw-destination tap, not a panel or scanout model\",\n"
        "    \"pixels are guest DRAM bytes written by the model's execution of the guest GPE command\"\n"
        "  ],\n"
        "  \"machine\": \"sony-a6700\",\n"
        "  \"geometry_source\": \"%s\",\n"
        "  \"surface_index\": %d,\n"
        "  \"base_pa\": \"0x%08x\",\n"
        "  \"width\": %u,\n"
        "  \"height\": %u,\n"
        "  \"stride_px\": %u,\n"
        "  \"bytes_per_pixel\": %u,\n"
        "  \"format\": \"%s\",\n"
        "  \"window_bytes\": %" PRIu64 ",\n"
        "  \"gpe\": %u,\n"
        "  \"draw_count\": %" PRIu64 ",\n"
        "  \"draws_on_surface\": %" PRIu64 ",\n"
        "  \"capture_index\": %" PRIu64 ",\n"
        "  \"guest_time_ns\": %" PRId64 ",\n"
        "  \"trigger\": {\"op\": \"0x%02x\", \"kind\": \"%s\", "
        "\"dst_pa\": \"0x%08x\", \"w\": %u, \"h\": %u, \"dstride\": %u, "
        "\"sstride\": %u, \"src_pa\": \"0x%08x\"},\n"
        "  \"raw_file\": \"%s\",\n"
        "  \"raw_sha256\": \"%s\",\n"
        "  \"raw_bytes\": %" PRIu64 ",\n"
        "  \"analysis\": {\"all_zero\": %s, \"uniform\": %s, "
        "\"first_pixel\": \"0x%0*x\", \"nonzero_pixels\": %" PRIu64 ", "
        "\"total_pixels\": %" PRIu64 "},\n"
        "  \"is_content\": %s,\n"
        "  \"is_content_rule\": \"nonzero_pixels > 0 and draw_count >= 2\",\n"
        "  \"console_viewer\": %s,\n"
        "  \"fbdump_command\": \"%s\"\n"
        "}\n",
        tap->fixed ? "operator[A] fixed window" : "guest draw descriptor",
        idx, surf->base, surf->width, surf->height, surf->stride_px, surf->bpp,
        fmt, surf->bytes, gpe, draw_count, surf->draws, tap->capture_index,
        now_ns, op, kind, dst, w, h, dstride, sstride, src, raw_name, sha,
        surf->bytes, a6700_scanout_json_bool(all_zero),
        a6700_scanout_json_bool(uniform), surf->bpp * 2, first, nonzero,
        (uint64_t)surf->width * surf->height,
        a6700_scanout_json_bool(is_content),
        a6700_scanout_json_bool(tap->console && tap->con != NULL), fbdump);

    if (!g_file_set_contents(json_path, json, -1, &err)) {
        error_printf("a6700-scanout: receipt write failed (%s): %s\n", json_path,
                     err->message);
        g_clear_error(&err);
        tap->io_failed = true;
        return;
    }

    a6700_scanout_blit(tap, surf, buf);

    error_printf("a6700-scanout: snapshot c%04" PRIu64 " surf %d GPE%u draw #%"
                 PRIu64 " %ux%u %s base=0x%08x stride=%u bytes=%" PRIu64
                 " sha256=%s all_zero=%u uniform=%u nonzero=%" PRIu64 "/%"
                 PRIu64 " is_content=%u file=%s\n",
                 tap->capture_index, idx, gpe, draw_count, surf->width,
                 surf->height, fmt, surf->base, surf->stride_px, surf->bytes,
                 sha, all_zero, uniform, nonzero,
                 (uint64_t)surf->width * surf->height, is_content, raw_name);

    tap->capture_index++;
    tap->active = idx;
    if (is_content) {
        a6700_runctl_event_g("content-frame", A6700_RC_TARGET);
    }
}

/*
 * M0 (E9392): one line per accepted draw in <scanout-dir>/draws.jsonl. The window is
 * read back (read-only) and hashed after every draw, so the first draw whose window
 * is not a uniform fill can be found without keeping a raw dump per draw. `clear` is
 * a fill whose rectangle is the whole latched window; `changed` compares the window
 * hash with the previous accepted draw into the same window. Pure log: no guest
 * state, no extra file when the draw is refused, exclusive create so an existing file
 * is never overwritten.
 */
static void a6700_scanout_record(A6700Scanout *tap, int idx, unsigned gpe,
                                 uint64_t draw_count, uint32_t op,
                                 const char *kind, uint32_t dst, uint32_t w,
                                 uint32_t h)
{
    A6700ScanoutSurface *surf = &tap->surf[idx];
    g_autofree uint8_t *buf = NULL;
    g_autofree gchar *sha = NULL;
    g_autofree gchar *path = NULL;
    bool all_zero, uniform, clear, changed;
    uint32_t first;
    uint64_t nonzero;

    if (tap->draw_log_failed) {
        return;
    }
    if (tap->draw_log_lines >= A6700_SCANOUT_DRAW_LOG_MAX) {
        if (tap->draw_log_lines == A6700_SCANOUT_DRAW_LOG_MAX) {
            tap->draw_log_lines++;
            error_printf("a6700-scanout: draw log limit reached (%u lines): "
                         "later draws are not logged\n",
                         A6700_SCANOUT_DRAW_LOG_MAX);
        }
        return;
    }
    if (!tap->draw_log) {
        path = g_build_filename(tap->dir, "draws.jsonl", NULL);
        tap->draw_log = fopen(path, "wx");
        if (!tap->draw_log) {
            error_printf("a6700-scanout: cannot create %s (%s): draw log "
                         "disabled\n", path, g_strerror(errno));
            tap->draw_log_failed = true;
            return;
        }
    }
    buf = g_try_malloc(surf->bytes);
    if (!buf || !a6700_scanout_read(tap, surf, buf)) {
        error_printf("a6700-scanout: draw log: window read failed, log "
                     "disabled\n");
        tap->draw_log_failed = true;
        return;
    }
    sha = g_compute_checksum_for_data(G_CHECKSUM_SHA256, buf, surf->bytes);
    a6700_scanout_analyse(surf, buf, &all_zero, &uniform, &first, &nonzero);
    clear = g_str_has_prefix(kind, "fill") && dst == surf->base &&
            w == surf->width && h == surf->height;
    changed = strcmp(tap->last_sha[idx], sha) != 0;
    g_strlcpy(tap->last_sha[idx], sha, sizeof(tap->last_sha[idx]));
    fprintf(tap->draw_log,
            "{\"seq\": %" PRIu64 ", \"gpe\": %u, \"draw_count\": %" PRIu64
            ", \"surface\": %d, \"base_pa\": \"0x%08x\", \"width\": %u, "
            "\"height\": %u, \"op\": \"0x%02x\", \"kind\": \"%s\", "
            "\"dst_pa\": \"0x%08x\", \"w\": %u, \"h\": %u, \"clear\": %s, "
            "\"changed\": %s, \"all_zero\": %s, \"uniform\": %s, "
            "\"nonzero_pixels\": %" PRIu64 ", \"sha256\": \"%s\", "
            "\"guest_time_ns\": %" PRId64 "}\n",
            tap->draw_log_lines, gpe, draw_count, idx, surf->base, surf->width,
            surf->height, op, kind, dst, w, h, a6700_scanout_json_bool(clear),
            a6700_scanout_json_bool(changed), a6700_scanout_json_bool(all_zero),
            a6700_scanout_json_bool(uniform), nonzero, sha,
            qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    fflush(tap->draw_log);
    tap->draw_log_lines++;
}

static void a6700_scanout_draw(A6700Scanout *tap, unsigned gpe,
                               uint64_t draw_count, uint32_t op,
                               const char *kind, uint32_t dst, uint32_t w,
                               uint32_t h, uint32_t dstride, unsigned bpp,
                               uint32_t src, uint32_t sstride)
{
    A6700ScanoutSurface *surf;
    uint64_t bytes, end;
    int idx = -1;
    int i;

    if (!tap || !tap->enabled) {
        return;
    }

    /* Fail-closed edges: no file, one log line per refusal class. */
    if (bpp != 2 && bpp != 4) {
        if (!tap->refused.bpp++) {
            error_printf("a6700-scanout: draw #%" PRIu64 " op=0x%02x %ux%u "
                         "refused: unsupported destination bpp %u (only 2 = "
                         "rgba4444 and 4 = 0xRRGGBBAA little-endian are "
                         "tapped), no snapshot\n", draw_count, op, w, h, bpp);
        }
        return;
    }
    if (!w || !h || dstride < w) {
        if (!tap->refused.span++) {
            error_printf("a6700-scanout: draw #%" PRIu64 " op=0x%02x %ux%u "
                         "stride=%u refused: invalid span, no snapshot\n",
                         draw_count, op, w, h, dstride);
        }
        return;
    }
    bytes = (uint64_t)dstride * bpp * h;
    end = (uint64_t)dst + (uint64_t)(h - 1) * dstride * bpp + (uint64_t)w * bpp;
    if (bytes > A6700_SCANOUT_MAX_BYTES || end > tap->ram_size) {
        if (!tap->refused.range++) {
            error_printf("a6700-scanout: draw #%" PRIu64 " op=0x%02x "
                         "dst=0x%08x %ux%u stride=%u refused: window of %" PRIu64
                         " bytes ending at 0x%" PRIx64 " is outside the 16 MiB "
                         "cap or DRAM (0x%" PRIx64 "), no snapshot\n",
                         draw_count, op, dst, w, h, dstride, bytes, end,
                         tap->ram_size);
        }
        return;
    }

    if (tap->fixed) {
        surf = &tap->surf[0];
        if (!surf->latched) {
            return;
        }
        if (bpp != surf->bpp || dst < surf->base ||
            end > (uint64_t)surf->base + surf->bytes) {
            if (!tap->refused.window++) {
                error_printf("a6700-scanout: draw #%" PRIu64 " op=0x%02x "
                             "dst=0x%08x %ux%u stride=%u bpp=%u refused: not "
                             "inside the fixed window base=0x%08x %ux%u %s "
                             "stride=%u, no snapshot\n", draw_count, op, dst, w,
                             h, dstride, bpp, surf->base, surf->width,
                             surf->height, a6700_scanout_format(surf->bpp),
                             surf->stride_px);
            }
            return;
        }
        idx = 0;
    } else {
        for (i = 0; i < A6700_SCANOUT_MAX_SURFACES; i++) {
            A6700ScanoutSurface *s = &tap->surf[i];

            if (!s->latched) {
                continue;
            }
            if (bpp == s->bpp && dstride == s->stride_px && dst >= s->base &&
                end <= (uint64_t)s->base + s->bytes) {
                idx = i;
                break;
            }
        }
        if (idx < 0) {
            /*
             * A draw that overlaps a latched window without matching its layout is
             * a stride/format change on that window: refuse it rather than latching
             * a second window over the same bytes (E9253 section 4.4).
             */
            for (i = 0; i < A6700_SCANOUT_MAX_SURFACES; i++) {
                A6700ScanoutSurface *s = &tap->surf[i];
                uint64_t wend = (uint64_t)s->base + s->bytes;

                if (s->latched && end > s->base && (uint64_t)dst < wend) {
                    if (!tap->refused.window++) {
                        error_printf("a6700-scanout: draw #%" PRIu64 " "
                                     "op=0x%02x dst=0x%08x %ux%u stride=%u "
                                     "bpp=%u refused: overlaps latched window "
                                     "%d base=0x%08x %ux%u %s stride=%u with a "
                                     "different layout, no snapshot\n",
                                     draw_count, op, dst, w, h, dstride, bpp, i,
                                     s->base, s->width, s->height,
                                     a6700_scanout_format(s->bpp),
                                     s->stride_px);
                    }
                    return;
                }
            }
            for (i = 0; i < A6700_SCANOUT_MAX_SURFACES; i++) {
                A6700ScanoutSurface *s = &tap->surf[i];

                if (s->latched) {
                    continue;
                }
                /*
                 * E9855: slot 1 is reserved for the FBRM double-buffer twin of
                 * window 0 - identical geometry (width, height, stride, bpp),
                 * different base. E9853 latched a 6x6 glyph buffer
                 * (0x10a7b980) as window 1 at draw #7, before the second
                 * 640x480 display buffer (0x38fb4100) was drawn, so every draw
                 * to buffer A was refused "no free surface" and the census
                 * counted only buffer B. A window that is not the twin does
                 * not latch; the refusal below names it. Corrected census:
                 * evidence record E9855.
                 */
                if (i == 1 && tap->surf[0].latched &&
                    (w != tap->surf[0].width || h != tap->surf[0].height ||
                     dstride != tap->surf[0].stride_px ||
                     bpp != tap->surf[0].bpp)) {
                    continue;
                }
                s->latched = true;
                s->base = dst;
                s->width = w;
                s->height = h;
                s->stride_px = dstride;
                s->bpp = bpp;
                s->bytes = bytes;
                s->draws = 0;
                error_printf("a6700-scanout: latched window %d base=0x%08x "
                             "%ux%u %s stride=%u bytes=%" PRIu64
                             " at draw #%" PRIu64 "\n", i, dst, w, h,
                             a6700_scanout_format(bpp), dstride, bytes,
                             draw_count);
                idx = i;
                break;
            }
            if (idx < 0) {
                /*
                 * E9855: slot 1 is reserved for the double-buffer twin of
                 * window 0, so a non-twin window is refused here even though
                 * slot 1 is still free; the `third` counter dedups both
                 * slot-1 refusals (no struct change, layout identity intact).
                 */
                if (!tap->refused.third++) {
                    if (tap->surf[0].latched && !tap->surf[1].latched) {
                        error_printf("a6700-scanout: draw #%" PRIu64
                                     " op=0x%02x %ux%u dst=0x%08x stride=%u "
                                     "bpp=%u refused: not the double-buffer "
                                     "twin of window 0 (base=0x%08x %ux%u %s "
                                     "stride=%u), slot 1 reserved, no "
                                     "snapshot\n", draw_count, op, w, h, dst,
                                     dstride, bpp, tap->surf[0].base,
                                     tap->surf[0].width, tap->surf[0].height,
                                     a6700_scanout_format(tap->surf[0].bpp),
                                     tap->surf[0].stride_px);
                    } else {
                        error_printf("a6700-scanout: draw #%" PRIu64
                                     " op=0x%02x dst=0x%08x refused: no free "
                                     "surface (two windows latched), no "
                                     "snapshot\n", draw_count, op, dst);
                    }
                }
                return;
            }
        }
    }

    surf = &tap->surf[idx];
    surf->draws++;
    tap->active = idx;

    a6700_scanout_record(tap, idx, gpe, draw_count, op, kind, dst, w, h);
    if (tap->io_failed) {
        return;
    }
    if (tap->capture_index >= tap->max_frames) {
        if (!tap->limit_logged) {
            tap->limit_logged = true;
            error_printf("a6700-scanout: snapshot limit reached (%u frames): "
                         "later draws are counted but not written\n",
                         tap->max_frames);
        }
        return;
    }
    a6700_scanout_snapshot(tap, idx, gpe, draw_count, op, kind, dst, w, h,
                           dstride, sstride, src);
}

/*
 * PBL timer (32-bit register view). Evidence:
 *  - The kernel writes ctrl 0x1032 to 0xF1043000..0xF1045000 and 0xF1042000 at boot, and
 *    later 0x20000000/0x2710 to +0x8 with ctrl 0x1132 (E9207, unimp log).
 *  - A monitor PC sample during the E9207 stall shows the kernel function at
 *    0xffffff8008320410 reading a per-CPU base from the table at 0xffffff8008686d00 and then
 *    ldr w0, [base + 0xC]; CPU0's base is 0xfffffffff1042000, so the spin is a kernel counter
 *    poll, not av-cam 0x12f5c90.
 *  - av-cam's pbl_timer HAL (0x12f5c38..0x12f6d6c) uses the same 0xF1042000 + ch*0x1000
 *    window: ctrl +0x0, flags +0x4, compare/reload +0x8, counter +0xC, capture +0x14.
 *  - The kernel's own platform data (vmlinux.bin file offset 0x640a00) names four devices
 *    hwtimer0..3, base 0xF1042000..0xF1045000, IRQ 232..235; /proc/interrupts reports them as
 *    "GIC-0 232..235 Level". The exported driver functions are hwtimer_on (0x0831fbe0),
 *    hwtimer_intr (0x0831fc10), hwtimer_sync_timers (0x0831fd00) and hwtimer_mod_timer
 *    (0x0831fde0), all in the identity-matched vmlinux.bin from nflasha3.
 *
 * Model: a free-running up counter at 4 MHz >> (ctrl & 3), the CXD4115 family rate (E0037/
 * E0040, emulators/qemu-a6400/.../cxd4115_timer.c). 0x1132 selects 1 MHz, which matches the
 * guest's 0x2710 (10,000 = 10 ms) and 0xF4240 (1,000,000 = 1 s) thresholds. Writes to +0x4
 * are the clear register: bit 0 clears the compare-match flag, bit 4 resets the counter (the
 * guest writes 0x11 from hwtimer_sync_timers and 1 from hwtimer_intr). Writes to +0x8 store
 * the compare value. The +0x14 capture value is not modelled.
 *
 * The compare match / interrupt contract is opt-in (`-machine sony-a6700,hwtimer-irq=on`)
 * because it adds events to the default baseline:
 *  - hwtimer_on writes compare = expire, then ctrl = 0x1132 (START|0x100|0x20|0x10|IRQ|1 MHz).
 *    hwtimer_intr afterwards writes ctrl = 0x1032, i.e. the same value without 0x100. Bit 8
 *    is the one-shot compare arm: setting it arms the comparator, a match clears the arm and
 *    a 0x1032 write neither arms nor cancels (observed race: an ISR 0x1032 write arriving
 *    after a woken thread re-armed must not lose that wakeup; H's contract cross-check
 *    confirms 0x100 as the arm bit). A match is (counter - cmp) reaching 0 in 32-bit wrap
 *    arithmetic, which is how hwtimer_mod_timer computes expiry (0x0831fe38..0x0831ff30).
 *    On a match the counter keeps running (never reset; timestamps must stay monotonic). The
 *    match sets flag bit 0 in +0x4 and raises a level IRQ while the flag is set and ctrl
 *    bit 1 (IRQ enable) is set. hwtimer_intr clears the flag with a +0x4 write of 1.
 *  - Channels 0..3 drive GIC INTIDs 232..235 (SPI inputs 200..203). The other 12 channels
 *    keep counters but have no modelled IRQ, matching /proc/interrupts.
 * Counter reads are not logged: they are polled in tight loops. The counters are reset by
 * machine reset; VMState keeps their phase across savevm/loadvm.
 */
#define A6700_TIMER_BASE      0xF1042000ULL
#define A6700_TIMER_SIZE      0x10000
#define A6700_TIMER_NCH       16
#define A6700_TIMER_BASE_HZ   4000000U
#define A6700_TIMER_CTRL_START   (1u << 12)
#define A6700_TIMER_CTRL_COMPARE (1u << 8)
#define A6700_TIMER_CTRL_IRQ     (1u << 1)
#define A6700_TIMER_CLR_PENDING  (1u << 0)
#define A6700_TIMER_CLR_COUNT    (1u << 4)
#define A6700_TIMER_NCH_IRQ      4
#define A6700_TIMER_SPI0         200   /* GIC INTID 232 = SPI 200 */

#define TYPE_A6700_TIMER "a6700-timer"
OBJECT_DECLARE_SIMPLE_TYPE(A6700TimerState, A6700_TIMER)

typedef struct A6700TimerChan {
    struct A6700TimerState *s;
    uint32_t ctrl;
    uint32_t cmp;
    uint32_t base_count;
    int64_t base_ns;
    bool running;
    bool pending;                /* compare-match flag, +0x4 read */
    bool armed;                  /* a compare write is waiting for the counter */
    QEMUTimer *match;            /* armed to the counter reaching cmp */
    qemu_irq irq;
} A6700TimerChan;

struct A6700TimerState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    A6700TimerChan ch[A6700_TIMER_NCH];
    bool compare_irq;            /* opt-in machine property */
};

static uint32_t a6700_timer_counter(A6700TimerChan *ch)
{
    int64_t now;
    uint32_t hz;
    uint64_t ticks;

    if (!ch->running) {
        return ch->base_count;
    }
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (now <= ch->base_ns) {
        return ch->base_count;
    }
    hz = A6700_TIMER_BASE_HZ >> (ch->ctrl & 3);
    ticks = muldiv64(now - ch->base_ns, hz, NANOSECONDS_PER_SECOND);
    return ch->base_count + (uint32_t)ticks;
}

static void a6700_timer_update_irq(A6700TimerChan *ch)
{
    bool level;

    if (!ch->s->compare_irq) {
        return;
    }
    level = ch->pending && (ch->ctrl & A6700_TIMER_CTRL_IRQ);
    qemu_set_irq(ch->irq, level);
}

static void a6700_timer_match(void *opaque)
{
    A6700TimerChan *ch = opaque;

    ch->pending = true;
    ch->armed = false;
    qemu_log_mask(LOG_UNIMP, "a6700-timer%u: compare match cmp=0x%x count=0x%x\n",
                  (unsigned)(ch - ch->s->ch), ch->cmp, a6700_timer_counter(ch));
    a6700_timer_update_irq(ch);
}

static void a6700_timer_rearm(A6700TimerChan *ch)
{
    uint32_t now_cnt, delta;
    uint32_t hz;
    uint64_t ns;

    if (!ch->s->compare_irq) {
        return;
    }
    if (!ch->running || !(ch->ctrl & A6700_TIMER_CTRL_IRQ) || !ch->armed) {
        timer_del(ch->match);
        return;
    }
    now_cnt = a6700_timer_counter(ch);
    delta = ch->cmp - now_cnt;
    if (delta == 0 || delta >= 0x80000000u) {
        /* The compare point is at or behind the counter: the match is due now. */
        ns = 1;
    } else {
        hz = A6700_TIMER_BASE_HZ >> (ch->ctrl & 3);
        ns = muldiv64(delta, NANOSECONDS_PER_SECOND, hz);
    }
    timer_mod(ch->match, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns);
}

static uint64_t a6700_timer_read(void *opaque, hwaddr off, unsigned size)
{
    A6700TimerState *s = opaque;
    unsigned n = off >> 12;
    hwaddr reg = off & 0xFFF;
    A6700TimerChan *ch;

    if (n >= A6700_TIMER_NCH) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-timer: read +0x%" HWADDR_PRIx " out of range\n",
                      off);
        return 0;
    }
    ch = &s->ch[n];
    switch (reg) {
    case 0x0:
        return ch->ctrl;
    case 0x4:
        return ch->pending ? A6700_TIMER_CLR_PENDING : 0;
    case 0x8:
        return ch->cmp;
    case 0xC:
        return a6700_timer_counter(ch);
    case 0x14:
        qemu_log_mask(LOG_UNIMP, "a6700-timer%u: capture +0x14 read, not modelled\n", n);
        return 0;
    default:
        qemu_log_mask(LOG_UNIMP, "a6700-timer%u: read  +0x%x -> 0\n", n, (unsigned)reg);
        return 0;
    }
}

static void a6700_timer_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    A6700TimerState *s = opaque;
    unsigned n = off >> 12;
    hwaddr reg = off & 0xFFF;
    A6700TimerChan *ch;
    uint32_t v = (uint32_t)val;

    if (n >= A6700_TIMER_NCH) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-timer: write +0x%" HWADDR_PRIx
                      " <- 0x%x out of range\n", off, v);
        return;
    }
    ch = &s->ch[n];
    switch (reg) {
    case 0x0:
        ch->base_count = a6700_timer_counter(ch);
        ch->ctrl = v;
        ch->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        ch->running = !!(v & A6700_TIMER_CTRL_START);
        if (v & A6700_TIMER_CTRL_COMPARE) {
            ch->armed = true;   /* bit 8 is the one-shot compare arm */
        }
        qemu_log_mask(LOG_UNIMP, "a6700-timer%u: ctrl <- 0x%x (count 0x%x, %u Hz, %s)\n",
                      n, v, ch->base_count, A6700_TIMER_BASE_HZ >> (v & 3),
                      ch->running ? "running" : "stopped");
        a6700_timer_update_irq(ch);
        a6700_timer_rearm(ch);
        break;
    case 0x4:
        if (s->compare_irq) {
            if (v & A6700_TIMER_CLR_PENDING) {
                ch->pending = false;
            }
            if (v & A6700_TIMER_CLR_COUNT) {
                ch->base_count = 0;
                ch->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            }
            qemu_log_mask(LOG_UNIMP, "a6700-timer%u: clear <- 0x%x (pending=%u)\n",
                          n, v, ch->pending);
            a6700_timer_update_irq(ch);
            a6700_timer_rearm(ch);
        } else {
            qemu_log_mask(LOG_UNIMP, "a6700-timer%u: flags <- 0x%x (W1C, no source)\n", n, v);
        }
        break;
    case 0x8:
        ch->cmp = v;
        if (s->compare_irq) {
            qemu_log_mask(LOG_UNIMP, "a6700-timer%u: compare <- 0x%x (armed)\n", n, v);
            a6700_timer_rearm(ch);
        } else {
            qemu_log_mask(LOG_UNIMP, "a6700-timer%u: compare <- 0x%x (no reload/irq)\n", n, v);
        }
        break;
    case 0xC:
        qemu_log_mask(LOG_UNIMP, "a6700-timer%u: counter write 0x%x ignored (read-only)\n",
                      n, v);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "a6700-timer%u: write +0x%x <- 0x%x ignored\n", n,
                      (unsigned)reg, v);
        break;
    }
}

static const MemoryRegionOps a6700_timer_ops = {
    .read = a6700_timer_read,
    .write = a6700_timer_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void a6700_timer_reset(DeviceState *dev)
{
    A6700TimerState *s = A6700_TIMER(dev);
    unsigned i;

    for (i = 0; i < A6700_TIMER_NCH; i++) {
        A6700TimerChan *ch = &s->ch[i];

        timer_del(ch->match);
        ch->ctrl = 0;
        ch->cmp = 0;
        ch->base_count = 0;
        ch->base_ns = 0;
        ch->running = false;
        ch->pending = false;
        ch->armed = false;
        a6700_timer_update_irq(ch);
    }
}

static void a6700_timer_init(Object *obj)
{
    A6700TimerState *s = A6700_TIMER(obj);
    unsigned i;

    memory_region_init_io(&s->iomem, obj, &a6700_timer_ops, s, TYPE_A6700_TIMER,
                          A6700_TIMER_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    for (i = 0; i < A6700_TIMER_NCH; i++) {
        A6700TimerChan *ch = &s->ch[i];

        ch->s = s;
        ch->match = timer_new_ns(QEMU_CLOCK_VIRTUAL, a6700_timer_match, ch);
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &ch->irq);
    }
}

static const VMStateDescription vmstate_a6700_timer_chan = {
    .name = "a6700-timer-chan",
    .version_id = 3,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ctrl, A6700TimerChan),
        VMSTATE_UINT32(cmp, A6700TimerChan),
        VMSTATE_UINT32(base_count, A6700TimerChan),
        VMSTATE_INT64(base_ns, A6700TimerChan),
        VMSTATE_BOOL(running, A6700TimerChan),
        VMSTATE_BOOL_V(pending, A6700TimerChan, 2),
        VMSTATE_TIMER_PTR_V(match, A6700TimerChan, 2),
        VMSTATE_BOOL_V(armed, A6700TimerChan, 3),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_a6700_timer = {
    .name = "a6700-timer",
    .version_id = 3,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(ch, A6700TimerState, A6700_TIMER_NCH, 1,
                             vmstate_a6700_timer_chan, A6700TimerChan),
        VMSTATE_END_OF_LIST()
    }
};

static const Property a6700_timer_props[] = {
    DEFINE_PROP_BOOL("compare-irq", A6700TimerState, compare_irq, false),
};

static void a6700_timer_class_init(ObjectClass *klass, A6700_CLASS_DATA *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Sony a6700 PBL timer (counter; optional compare match and IRQ)";
    dc->vmsd = &vmstate_a6700_timer;
    device_class_set_props(dc, a6700_timer_props);
    device_class_set_legacy_reset(dc, a6700_timer_reset);
}

static const TypeInfo a6700_timer_type = {
    .name = TYPE_A6700_TIMER,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(A6700TimerState),
    .instance_init = a6700_timer_init,
    .class_init = a6700_timer_class_init,
};

static void a6700_timer_register(void)
{
    type_register_static(&a6700_timer_type);
}

type_init(a6700_timer_register);

static void a6700_create_timer(DeviceState *gic, bool compare_irq)
{
    DeviceState *dev = qdev_new(TYPE_A6700_TIMER);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    unsigned i;

    qdev_prop_set_bit(dev, "compare-irq", compare_irq);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map_overlap(sbd, 0, A6700_TIMER_BASE, 1);
    for (i = 0; i < A6700_TIMER_NCH_IRQ; i++) {
        sysbus_connect_irq(sbd, i, qdev_get_gpio_in(gic, A6700_TIMER_SPI0 + i));
    }
}

/*
 * PBL ADC block at 0xF1040000 (av-cam LIRO "adc" service; the working label
 * "DMA330" was wrong: the real PL330s are at 0xF1056000/0xF1057000).
 *
 * Evidence (av-cam-a6700-v2.elf, all functions decompiled in Ghidra):
 *  - av-cam's name->function table at 0xffffffc001bfe820 publishes
 *    pbl_adc_open/close/set_mode/set_repeat/set_func/set_clkctl/set_ch/start/
 *    get_data/check (0x12edd38..0x12edfa4) under the service name "adc".
 *  - FUN_12edaf8..FUN_12edd04 are 16-bit read-modify-write accessors at
 *    0xF1040000 + ch*0x1000 + {0x00,0x04,0x08,0x0C,0x44,0x48,0x4C,0x50}.
 *  - FUN_12edc64(ch) reads +0x10 bit 0 and treats it as busy: FUN_12ef9f4 and
 *    FUN_12efb24 poll it up to ten times with a 10 ms OSAL sleep before programming.
 *  - FUN_12edc34(ch) writes +0x04 |= 1 to start; FUN_12ef5b0(0) then waits for
 *    DAT_12bc0b80[ch], which the callbacks FUN_12efe40/FUN_12efe50 set.
 *  - FUN_12edcb8(ch) reads +0x0C bit 0 (done); FUN_12edcd4(ch) clears it with
 *    +0x0C |= 0x10.  av-cam's interrupt table (0xffffffc001bd8e08, 58 entries)
 *    installs the handlers 0xffffffc0012efdf4 / 0xffffffc0012efe38 for interrupt
 *    IDs 0x108/0x109 (264/265); /proc/interrupts reports "GIC-0 264/265 Level
 *    liro-264/liro-265".  Each handler checks +0x0C bit 0, clears it, then calls
 *    the registered callback (0x12efe40/0x12efe50).  pbl_adc_start (0x12edf24)
 *    enables exactly those two IDs.
 *  - The 26 observed accesses in the E9209 run are exactly the FUN_12ef5b0(0)
 *    sequence: +0x48=0, +0x4C=1, +0x44=1, +0x0C=0x10, +0x0C=0x100, +0x50=2,
 *    +0x00=1, +0x08=1, +0x04=1.  No source/destination/length register is
 *    written; the block is an ADC, not a memory mover.
 *  - The channel window ends at 0xF1042000, where hwtimer0 begins.  The first
 *    implementation used a 0x10000 decode and shadowed the timer page: the guest
 *    then took a synchronous external abort on 0xfffffffff1042000 at 0.758 s.
 *
 * The ADC is not required to reach act_tsk(3): the ADC open only changes -7 to 0,
 * and task 1 continues unconditionally.  This model is therefore opt-in and
 * secondary (`-machine sony-a6700,adc-complete=on`): a 16-bit register file per
 * channel.  A write of +0x04 bit 0 starts the channel: busy (+0x10 bit 0) reads 1,
 * and after A6700_ADC_LATENCY_NS of virtual time the channel sets done
 * (+0x0C bit 0), clears busy and raises the level IRQ.  A write of +0x0C bit 4
 * clears done and lowers the IRQ.  Channels 0/1 drive GIC INTIDs 264/265 (inputs
 * 232/233).  The completion latency is not modelled; the 1 us delay is an
 * assumption, not an observation.
 *
 * Results: av-cam's scan callback copies the twelve 16-bit results at
 * +0x14 + 4*port into its cache after each completion, so a device that leaves
 * them at zero presents every ladder as pressed.  This model latches
 * "adc-released" into the result of every port enabled by +0x00 on START, and
 * the result registers read that latch (writes are ignored).  The default
 * 0x3FF is the derived 10-bit full-scale released value, not a value copied
 * from the a6400.  The a6700 BK4 key table (Backup.bin backup id 0x01120000,
 * property 0 at file offset 0x74284: 0x2C-byte header, 64-byte records from
 * 0x742B0) has its first five records at 0/0x5B -> 0x1AC, 0x5C/0x111 -> 0x003,
 * 0x112/0x1B7 -> 0x015, 0x1B8/0x257 -> 0x030 and 0x258/0x304 -> 0x1AF (refs
 * 0x11/0x12).  That matches the a7c /proc/udm/input port-F ladder and proves a
 * 10-bit scale whose top band is 0x304; released is above it, so 0x3FF is the
 * full-scale value.  E9448 corrects the record layout (input.ko): records start at
 * 0x7429C, +0x08 is the ADC index unit*12+port, so the five bands are ADC unit 0
 * port 0; a sixth record is GPIO 17.18 (CUSTOM, active low).  av-cam's 0xFFFF cache init is a
 * software sentinel before the first scan, not the device's released result.
 * Override with -machine adc-released=<value> if the remaining table changes
 * this.
 */
#define A6700_ADC_BASE        0xF1040000ULL
#define A6700_ADC_SIZE        0x2000   /* channels 0/1; the PBL timer starts at 0xF1042000 */
#define A6700_ADC_NCH         2
#define A6700_ADC_REGS        0x1000
#define A6700_ADC_NPORT       12
#define A6700_ADC_RESULT0     0x14      /* +0x14 + 4*port, 16-bit result */
#define A6700_ADC_RELEASED    0x3FF     /* derived 10-bit full scale; BK4 top band 0x304 */
#define A6700_ADC_NCH_IRQ     2
#define A6700_ADC_INTID0      264
#define A6700_ADC_GIC_INPUT0  (A6700_ADC_INTID0 - 32)
#define A6700_ADC_LATENCY_NS  1000
#define A6700_ADC_START       (1u << 0)   /* +0x04 */
#define A6700_ADC_DONE        (1u << 0)   /* +0x0C */
#define A6700_ADC_CLEAR       (1u << 4)   /* +0x0C */
#define A6700_ADC_BUSY        (1u << 0)   /* +0x10 */

#define TYPE_A6700_ADC "a6700-pbl-adc"
OBJECT_DECLARE_SIMPLE_TYPE(A6700AdcState, A6700_ADC)

typedef struct A6700AdcChan {
    struct A6700AdcState *s;
    uint16_t r[A6700_ADC_REGS / 2];
    bool busy;
    bool done;
    QEMUTimer *complete;
    qemu_irq irq;
} A6700AdcChan;

struct A6700AdcState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    A6700AdcChan ch[A6700_ADC_NCH];
    uint16_t result[A6700_ADC_NCH][A6700_ADC_NPORT];
    uint16_t released;
    /*
     * ap-keys (opt-in): an external level per port, -1 = none (the port converts to
     * "released").  Set only by the machine's key script; not migrated (the script
     * is a run input, re-applied from its own schedule after a snapshot load).
     */
    int32_t key_level[A6700_ADC_NCH][A6700_ADC_NPORT];
};

/* ap-keys: drive (level >= 0) or release (level < 0) one ADC input; latched on START. */
static void a6700_adc_set_key_level(DeviceState *dev, unsigned unit, unsigned port,
                                    int32_t level)
{
    A6700AdcState *s = A6700_ADC(dev);

    if (unit < A6700_ADC_NCH && port < A6700_ADC_NPORT) {
        s->key_level[unit][port] = level;
    }
}

/* Result slot and the bit within it; +0x14, +0x18, ... +0x40. */
static bool a6700_adc_is_result(hwaddr reg, unsigned *port, bool *upper)
{
    hwaddr off = reg - A6700_ADC_RESULT0;

    if (reg < A6700_ADC_RESULT0 ||
        reg >= A6700_ADC_RESULT0 + 4 * A6700_ADC_NPORT) {
        return false;
    }
    *port = off / 4;
    *upper = (off & 3) == 2;
    return true;
}

static void a6700_adc_update_irq(A6700AdcChan *ch)
{
    qemu_set_irq(ch->irq, ch->done);
}

static void a6700_adc_complete(void *opaque)
{
    A6700AdcChan *ch = opaque;

    ch->busy = false;
    ch->done = true;
    qemu_log_mask(LOG_UNIMP, "a6700-pbl-adc%u: complete, done=1, irq raised\n",
                  (unsigned)(ch - ch->s->ch));
    a6700_adc_update_irq(ch);
}

static uint64_t a6700_adc_read(void *opaque, hwaddr off, unsigned size)
{
    A6700AdcState *s = opaque;
    unsigned n = off >> 12;
    hwaddr reg = off & 0xFFF;
    A6700AdcChan *ch;
    unsigned port;
    bool upper;
    uint16_t v;

    if (n >= A6700_ADC_NCH || size != 2 || (reg & 1) ||
        reg >= A6700_ADC_REGS) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-pbl-adc: read +0x%" HWADDR_PRIx
                      " size %u out of range\n", off, size);
        return 0;
    }
    if (a6700_adc_is_result(reg, &port, &upper)) {
        uint16_t result = upper ? 0 : s->result[n][port];

        A6700_LOG_RL("pbl-adc-result", LOG_UNIMP, "a6700-pbl-adc%u: result %u -> 0x%04x\n",
                     n, port, result);
        return result;
    }
    ch = &s->ch[n];
    v = ch->r[reg >> 1];
    switch (reg) {
    case 0x0C:
        v = (v & ~A6700_ADC_DONE) | (ch->done ? A6700_ADC_DONE : 0);
        break;
    case 0x10:
        v = (v & ~A6700_ADC_BUSY) | (ch->busy ? A6700_ADC_BUSY : 0);
        break;
    }
    return v;
}

static void a6700_adc_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    A6700AdcState *s = opaque;
    unsigned n = off >> 12;
    hwaddr reg = off & 0xFFF;
    A6700AdcChan *ch;
    unsigned port;
    bool upper;
    uint16_t v = (uint16_t)val;

    if (n >= A6700_ADC_NCH || size != 2 || (reg & 1) ||
        reg >= A6700_ADC_REGS) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-pbl-adc: write +0x%" HWADDR_PRIx
                      " size %u out of range\n", off, size);
        return;
    }
    if (a6700_adc_is_result(reg, &port, &upper)) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-pbl-adc%u: result +0x%x is "
                      "read-only (0x%x ignored)\n", n, (unsigned)reg, v);
        return;
    }
    ch = &s->ch[n];
    A6700_LOG_RL("pbl-adc-write", LOG_UNIMP, "a6700-pbl-adc%u: write +0x%x <- 0x%x\n", n,
                 (unsigned)reg, v);
    switch (reg) {
    case 0x04:
        ch->r[reg >> 1] = v;
        if (v & A6700_ADC_START) {
            unsigned p;
            uint16_t mask = ch->r[0];   /* +0x00: ports converted by this scan */

            for (p = 0; p < A6700_ADC_NPORT; p++) {
                if (mask & (1u << p)) {
                    s->result[n][p] = s->key_level[n][p] >= 0 ?
                                      (uint16_t)s->key_level[n][p] : s->released;
                }
            }
            ch->busy = true;
            qemu_log_mask(LOG_UNIMP, "a6700-pbl-adc%u: start, busy=1\n", n);
            timer_mod(ch->complete,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + A6700_ADC_LATENCY_NS);
        }
        break;
    case 0x0C:
        if (v & A6700_ADC_CLEAR) {
            ch->done = false;
        }
        ch->r[reg >> 1] = v & ~A6700_ADC_DONE;   /* done is read-only */
        a6700_adc_update_irq(ch);
        break;
    case 0x10:
        ch->r[reg >> 1] = v & ~A6700_ADC_BUSY;   /* busy is read-only */
        break;
    default:
        ch->r[reg >> 1] = v;
        break;
    }
}

/*
 * av-cam accesses every result with a 16-bit load at +0x14 + 4*port
 * (input-path-static.md section 2.1: ldrh [base + unit<<12 + port*4 + 0x14]).
 * Each result is the low half of its own 32-bit slot, so one 32-bit word never
 * carries two ports.  The region therefore accepts 16-bit accesses only: a
 * 4-byte access is rejected instead of combining two ports.  A 32-bit read of
 * one result slot would be result[port] | 0 << 16.
 */
static const MemoryRegionOps a6700_adc_ops = {
    .read = a6700_adc_read,
    .write = a6700_adc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 2, .max_access_size = 2 },
    .impl = { .min_access_size = 2, .max_access_size = 2 },
};

static void a6700_adc_reset(DeviceState *dev)
{
    A6700AdcState *s = A6700_ADC(dev);
    unsigned i, p;

    for (i = 0; i < A6700_ADC_NCH; i++) {
        A6700AdcChan *ch = &s->ch[i];

        timer_del(ch->complete);
        memset(ch->r, 0, sizeof(ch->r));
        ch->busy = false;
        ch->done = false;
        for (p = 0; p < A6700_ADC_NPORT; p++) {
            s->result[i][p] = s->released;
        }
        a6700_adc_update_irq(ch);
    }
}

static void a6700_adc_init(Object *obj)
{
    A6700AdcState *s = A6700_ADC(obj);
    unsigned i;

    memory_region_init_io(&s->iomem, obj, &a6700_adc_ops, s, TYPE_A6700_ADC,
                          A6700_ADC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    for (i = 0; i < A6700_ADC_NCH; i++) {
        A6700AdcChan *ch = &s->ch[i];

        ch->s = s;
        ch->complete = timer_new_ns(QEMU_CLOCK_VIRTUAL, a6700_adc_complete, ch);
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &ch->irq);
        for (unsigned p = 0; p < A6700_ADC_NPORT; p++) {
            s->key_level[i][p] = -1;
        }
    }
}

static const VMStateDescription vmstate_a6700_adc_chan = {
    .name = "a6700-pbl-adc-chan",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(r, A6700AdcChan, A6700_ADC_REGS / 2),
        VMSTATE_BOOL(busy, A6700AdcChan),
        VMSTATE_BOOL(done, A6700AdcChan),
        VMSTATE_TIMER_PTR(complete, A6700AdcChan),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_a6700_adc = {
    .name = "a6700-pbl-adc",
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(ch, A6700AdcState, A6700_ADC_NCH, 1,
                             vmstate_a6700_adc_chan, A6700AdcChan),
        VMSTATE_UINT16_2DARRAY_V(result, A6700AdcState, A6700_ADC_NCH,
                                 A6700_ADC_NPORT, 2),
        VMSTATE_UINT16_V(released, A6700AdcState, 2),
        VMSTATE_END_OF_LIST()
    }
};

static const Property a6700_adc_props[] = {
    DEFINE_PROP_UINT16("adc-released", A6700AdcState, released,
                       A6700_ADC_RELEASED),
};

static void a6700_adc_class_init(ObjectClass *klass, A6700_CLASS_DATA *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Sony a6700 PBL ADC register block (channel completion, opt-in)";
    dc->vmsd = &vmstate_a6700_adc;
    device_class_set_props(dc, a6700_adc_props);
    device_class_set_legacy_reset(dc, a6700_adc_reset);
}

static const TypeInfo a6700_adc_type = {
    .name = TYPE_A6700_ADC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(A6700AdcState),
    .instance_init = a6700_adc_init,
    .class_init = a6700_adc_class_init,
};

static void a6700_adc_register(void)
{
    type_register_static(&a6700_adc_type);
}

type_init(a6700_adc_register);

static DeviceState *a6700_create_adc(MemoryRegion *sysmem, DeviceState *gic,
                                     uint16_t released)
{
    DeviceState *dev = qdev_new(TYPE_A6700_ADC);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    unsigned i;

    qdev_prop_set_uint16(dev, "adc-released", released);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map_overlap(sbd, 0, A6700_ADC_BASE, 2);
    for (i = 0; i < A6700_ADC_NCH_IRQ; i++) {
        sysbus_connect_irq(sbd, i, qdev_get_gpio_in(gic, A6700_ADC_GIC_INPUT0 + i));
    }
    return dev;
}

/*
 * 0xF3402000 SYSV timing sub-block, opt-in (`-machine sony-a6700,sysv-clock=on`).
 *
 * [O] The av-cam register table at 0xffffffc0013868e8 lists 0xF3402000/0x26c. Its
 *     INTID 69 handler (0xffffffc0011b6280) writes +0x00 bit 8 (W1C status), sets
 *     +0x08 bit 8 (source IRQ enable), reads +0x108/+0x094/+0x028/+0x010 through
 *     FUN_12a28ac, and calls dis_int(0x45) (GICD_ICENABLER2 bit 5). Task 2
 *     (0xffffffc0011b5b60) calls clr_pic(0x45) and ena_int(0x45)
 *     (GICD_ISENABLER2 bit 5), so INTID 69 = SPI 37 is the only source.
 * [O] +0x108/+0x10c (64-bit counter) are read at all 11 literal access sites in
 *     av-cam and written at none; +0x03c is written by FUN_12a2540 as
 *     sign/magnitude plus flag bits. The period unit and the real frame rate are
 *     unknown.
 * [I] The counter free-runs once the generator is started; the exact start
 *     condition (+0x84 strobe, +0x70 bit 31, +0x110) is not proven.
 * [A] This model free-runs while sysv-clock=on (it is not gated by +0x70 bit 31,
 *     +0x84, or +0x110), advances the counter by 1 and the phase by 1 per tick,
 *     wraps the phase at 0xA9 (the handler logs INT_SYSV_DELAY above 0xA8), and
 *     toggles +0x028 bit 0 on every tick. The 16,666,667 ns default tick is a
 *     placeholder, not a verified a6700 rate and not a claim that the camera runs
 *     at 60 Hz; override it with sysv-tick-ns=<u64>.
 * Not modelled: the 0xF3400000 clock/reset block, 0xF3410000 (no occurrence in
 * av-cam, vmlinux or the DTB), GPIO port 17, FUSB gpioint, USB, display scanout,
 * and INTID 70 (+0x34 is plain storage).
 *
 * Camera V line on INTID 32 (`sysv-camv-irq`, default on, `=off` is the control; E9771):
 * [O] av-cam's handler table (0xffffffc001bd8e08, 0x20-byte records {intno, 0,
 *     handler, type}) binds interrupt 0x20 to 0xffffffc0011b651c. That handler
 *     reads +0x00, returns unless bit 8 is set, writes +0x00 = bit 8 (W1C),
 *     clears +0x08 bit 8 (`+0x08 &= 0x31`), masks interrupt 0x20 and sends
 *     {3, 0x80C2019F, 4} to the CP SYS_EVENT queue 0x928C0786 (0xffffffc0011b6574).
 *     The first INTID 69 call arms it: W1C +0x00 bit 8, unmask interrupt 0x20,
 *     set +0x08 bit 8, log ENA_CAMV_INT.
 * [I] Interrupt 0x20 (INTID 32, SPI 0) is the level `+0x00 bit 8 AND +0x08 bit 8`
 *     of this block; the firmware calls it the camera V interrupt.
 * [A] The model sets +0x00 bit 8 on its own tick. On the camera the camera V
 *     source and its phase against the CP are not known.
 */
#define A6700_SYSV_BASE        0xF3402000ULL
#define A6700_SYSV_SIZE        0x1000
#define A6700_SYSV_REGS        (A6700_SYSV_SIZE / 4)
#define A6700_SYSV_INTID       69
#define A6700_SYSV_GIC_INPUT   (A6700_SYSV_INTID - 32)
#define A6700_SYSV_CAMV_INTID  32                /* [I] camera V line, opt-in */
#define A6700_SYSV_CAMV_GIC_INPUT (A6700_SYSV_CAMV_INTID - 32)
#define A6700_SYSV_TICK_NS_DEFAULT 16666667ULL   /* [A] placeholder, not a6700 rate */
#define A6700_SYSV_STATUS_BIT  (1u << 8)         /* +0x00, W1C */
#define A6700_SYSV_ENABLE_BIT  (1u << 8)         /* +0x08 */
#define A6700_SYSV_FIELD_BIT   (1u << 0)         /* +0x28 */
#define A6700_SYSV_PHASE_LAST  0xA8

#define TYPE_A6700_SYSV "a6700-sysv"
OBJECT_DECLARE_SIMPLE_TYPE(A6700SysvState, A6700_SYSV)

struct A6700SysvState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    QEMUTimer *tick;
    qemu_irq irq;
    uint64_t tick_ns;
    uint64_t counter;
    uint16_t phase;
    uint32_t status;
    uint32_t enable;
    uint32_t regs[A6700_SYSV_REGS];
};

/*
 * The camera V line (INTID 32). It is derived from status and enable only, so it
 * needs no saved state. It is kept outside A6700SysvState and outside the qdev
 * properties on purpose: the struct and the property list are part of the
 * snapshot layout identity, and the pinned rungs must keep loading. The machine
 * has one SYSV block; NULL means sysv-camv-irq=off.
 */
static qemu_irq a6700_sysv_camv_line;

static void a6700_sysv_update_irq(A6700SysvState *s)
{
    int level = (s->status & A6700_SYSV_STATUS_BIT) &&
                (s->enable & A6700_SYSV_ENABLE_BIT);

    qemu_set_irq(s->irq, level);
    if (a6700_sysv_camv_line) {
        qemu_set_irq(a6700_sysv_camv_line, level);
    }
}

static void a6700_sysv_arm(A6700SysvState *s)
{
    if (s->tick_ns) {
        timer_mod(s->tick,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + s->tick_ns);
    }
}

static void a6700_sysv_tick(void *opaque)
{
    A6700SysvState *s = opaque;

    s->counter++;
    s->phase++;
    if (s->phase > A6700_SYSV_PHASE_LAST) {
        s->phase = 0;
    }
    s->regs[0x028 / 4] ^= A6700_SYSV_FIELD_BIT;
    s->status |= A6700_SYSV_STATUS_BIT;
    a6700_sysv_update_irq(s);
    a6700_sysv_arm(s);
}

static uint64_t a6700_sysv_read(void *opaque, hwaddr off, unsigned size)
{
    A6700SysvState *s = opaque;

    if ((off & 3) || off >= A6700_SYSV_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-sysv: read +0x%" HWADDR_PRIx
                      " size %u out of range\n", off, size);
        return 0;
    }
    switch (off) {
    case 0x000:
        return s->status;
    case 0x008:
        return s->enable;
    case 0x094:
        return s->phase;
    case 0x108:
        return (uint32_t)s->counter;
    case 0x10c:
        return (uint32_t)(s->counter >> 32);
    default:
        return s->regs[off >> 2];
    }
}

static void a6700_sysv_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    A6700SysvState *s = opaque;
    uint32_t v = (uint32_t)val;

    if ((off & 3) || off >= A6700_SYSV_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-sysv: write +0x%" HWADDR_PRIx
                      " size %u out of range\n", off, size);
        return;
    }
    switch (off) {
    case 0x000:
        /* Bit 8 is W1C; every other bit is plain storage. */
        if (v & A6700_SYSV_STATUS_BIT) {
            s->status &= ~A6700_SYSV_STATUS_BIT;
        }
        s->status = (s->status & A6700_SYSV_STATUS_BIT) |
                    (v & ~A6700_SYSV_STATUS_BIT);
        a6700_sysv_update_irq(s);
        break;
    case 0x008:
        s->enable = v;
        a6700_sysv_update_irq(s);
        break;
    case 0x03c:
        s->regs[off >> 2] = v;
        qemu_log_mask(LOG_UNIMP, "a6700-sysv: period +0x3c <- 0x%08x "
                      "(unit unknown, storage only)\n", v);
        break;
    case 0x084:
        s->regs[off >> 2] = v;
        qemu_log_mask(LOG_UNIMP, "a6700-sysv: start strobe +0x84 <- 0x%08x "
                      "(logged, no completion)\n", v);
        break;
    case 0x094:
    case 0x108:
    case 0x10c:
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-sysv: write to read-only "
                      "+0x%" HWADDR_PRIx " <- 0x%" PRIx64 " ignored\n",
                      off, val);
        break;
    default:
        s->regs[off >> 2] = v;
        break;
    }
}

static const MemoryRegionOps a6700_sysv_ops = {
    .read = a6700_sysv_read,
    .write = a6700_sysv_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void a6700_sysv_reset(DeviceState *dev)
{
    A6700SysvState *s = A6700_SYSV(dev);

    timer_del(s->tick);
    s->counter = 0;
    s->phase = 0;
    s->status = 0;
    /*
     * Contract derived from the observer-free diagnostic, not a hardware
     * measurement: the guest makes zero +0x008 writes before the first
     * interrupt; resetting enable to 0x100 delivers exactly one liro-69, after
     * which the guest writes +0x000=0x100 and +0x008=0x100 and disables the
     * line (handler 69 ends dis_int(0x45)); the count stays 1 with no storm.
     */
    s->enable = A6700_SYSV_ENABLE_BIT;
    memset(s->regs, 0, sizeof(s->regs));
    a6700_sysv_update_irq(s);
    a6700_sysv_arm(s);
}

static void a6700_sysv_realize(DeviceState *dev, Error **errp)
{
    a6700_sysv_arm(A6700_SYSV(dev));
}

static void a6700_sysv_init(Object *obj)
{
    A6700SysvState *s = A6700_SYSV(obj);

    memory_region_init_io(&s->iomem, obj, &a6700_sysv_ops, s,
                          TYPE_A6700_SYSV, A6700_SYSV_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->tick = timer_new_ns(QEMU_CLOCK_VIRTUAL, a6700_sysv_tick, s);
}

static int a6700_sysv_post_load(void *opaque, int version_id)
{
    a6700_sysv_update_irq(opaque);
    return 0;
}

static const VMStateDescription vmstate_a6700_sysv = {
    .name = TYPE_A6700_SYSV,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = a6700_sysv_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT64(counter, A6700SysvState),
        VMSTATE_UINT16(phase, A6700SysvState),
        VMSTATE_UINT32(status, A6700SysvState),
        VMSTATE_UINT32(enable, A6700SysvState),
        VMSTATE_UINT32_ARRAY(regs, A6700SysvState, A6700_SYSV_REGS),
        VMSTATE_TIMER_PTR(tick, A6700SysvState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property a6700_sysv_properties[] = {
    DEFINE_PROP_UINT64("tick-ns", A6700SysvState, tick_ns,
                       A6700_SYSV_TICK_NS_DEFAULT),
};

static void a6700_sysv_class_init(ObjectClass *klass, A6700_CLASS_DATA *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Sony a6700 0xF3402000 SYSV frame-clock block (opt-in)";
    dc->vmsd = &vmstate_a6700_sysv;
    dc->realize = a6700_sysv_realize;
    device_class_set_props(dc, a6700_sysv_properties);
    device_class_set_legacy_reset(dc, a6700_sysv_reset);
}

static const TypeInfo a6700_sysv_type = {
    .name = TYPE_A6700_SYSV,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(A6700SysvState),
    .instance_init = a6700_sysv_init,
    .class_init = a6700_sysv_class_init,
};

static void a6700_sysv_register(void)
{
    type_register_static(&a6700_sysv_type);
}

type_init(a6700_sysv_register);

static void a6700_create_sysv(DeviceState *gic, uint64_t tick_ns, bool camv_irq)
{
    DeviceState *dev = qdev_new(TYPE_A6700_SYSV);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    qdev_prop_set_uint64(dev, "tick-ns", tick_ns);
    /* Set before realize: reset and post_load already drive the line. Off leaves INTID 32 without a source. */
    a6700_sysv_camv_line = camv_irq ? qdev_get_gpio_in(gic, A6700_SYSV_CAMV_GIC_INPUT) : NULL;
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map_overlap(sbd, 0, A6700_SYSV_BASE, 1);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(gic, A6700_SYSV_GIC_INPUT));
}

/*
 * GPIO block at 0xF101D000 + 0x1000*port, 19 ports (0..18), 32 bits per port.
 *
 * Evidence: the Sony GPL kernel for this body publishes the map in
 * mach-cxd900xx/include/mach/platform.h (CXD900XX_GPIO(x) = 0xF101D000 +
 * 0x1000*x, GPIO_INT = 17, GPIO_SYS = 18), include/mach/udif/platform.h
 * (UDIF_NR_GPIO = 19) and the register offsets in regs-gpio.h (DIR +0x00,
 * SET +0x04, CLR +0x08, RDATA +0x10, INEN +0x20, FUNC +0x30, WDATA +0x40).
 * The same tree's gpio.c defines the GPIO_INT interrupt map: bits 0..23 ->
 * IRQ_GPIO_BASE 88 + bit, bit 24 -> 219, bit 25 -> 218.  The E9210 runtime
 * receipt (run-hwt-adc/unimp.log, a6700-soc offsets) configures ports 0, 13, 17
 * and 18 only through these offsets, and reads port 17 +0x10 493 times; that
 * matches this map.
 *
 * The same 0xF102E000 page is registered twice by the GPL platform: as
 * gpio_p17 (platform.c:104-127) and as the FUSB CH0 channel named "usbgpio"
 * (platform.c:341-352).  The kernel's embedded UDIF channel table has both
 * descriptors for PA 0xF102E000, size 0x1000, VA 0xfffffffff102e000.  The
 * observed FUSB VBUS path uses gpio_get_data_bit(17, 11/12), i.e. the GPIO
 * RDATA at +0x10, not a separate FUSB register bank.  The FUSB "gpioint" base
 * logged at boot is 0xF1030000, one page past this model, so the model ends
 * exactly where that block begins.  Only the documented GPIO offsets are
 * decoded here; every other offset reads zero and ignores writes, matching the
 * a6700-soc catch-all instead of fabricating a value for an unknown alias.
 *
 * Model: a 32-bit latch per port for DIR, INEN, FUNC and WDATA.  RDATA is the
 * WDATA latch on pins whose DIR bit is set (output) and the external qdev line
 * on pins whose DIR bit is clear (input).  SET/CLR are write-only aliases that
 * OR/AND the corresponding latch.  INEN and FUNC are captured but do not gate
 * RDATA or the interrupt path: the headers name the fields, not their exact
 * enable conditions, and no a6700 observation distinguishes the variants.
 *
 * Port 17 (GPIO_INT) drives 26 level IRQ lines from pin_in: bits 0..23 to GIC
 * inputs 56..79 (INTIDs 88..111), bit 24 to input 187 (INTID 219), bit 25 to
 * input 186 (INTID 218).  The key table is not decoded, so no line has a key
 * polarity or a reset level: all external inputs reset low.  With
 * gpio-model=on and no reset-high list (gpio-key-idle-high=off), every active-low
 * input therefore reads as pressed.  With the default gpio-key-idle-high=on, the one
 * live-verified key line (A6700_GPIO_KEY_IDLE_HIGH, E9619) starts released.
 * reset-high is an operator-supplied list of line levels (port.pin entries
 * separated by a comma, colon or semicolon), derived from the decoded key table;
 * it is not a key table and the model invents none.  A hardware interrupt
 * latch/ack is not modelled.
 */
#define A6700_GPIO_BASE       0xF101D000ULL
#define A6700_GPIO_NPORT      19
#define A6700_GPIO_STRIDE     0x1000
#define A6700_GPIO_NPIN       32
#define A6700_GPIO_INT_PORT   17
#define A6700_GPIO_NIRQ       26

/*
 * E9619 default-on idle level (hardware model, AGENTS.md section 10). The only GPIO-configured
 * key in the live a6700 key table is `GPIO KeyConfig: ID 0-2 port:11-18 ... L2 key: 66-1`
 * (artifacts/dumps/a6700-live-2026-12-06-state-3/state/udm_input.txt). input.ko prints the port
 * in hex (0x11 = port 17) and the pin in decimal (18): printf "port:%2x-" then "%-2u " in
 * FUN_00100530 (input.ko). The live RDATA of port 17 in udm_gpio.txt (0x027faf66) has bit 18 = 1,
 * which is the released level; the owner reported the normal no-key state. The key code 0x66
 * and its polarity letter ('L') are not decoded in this file.
 */
#define A6700_GPIO_KEY_IDLE_HIGH "17.18"

#define TYPE_A6700_GPIO "a6700-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(A6700GpioState, A6700_GPIO)

struct A6700GpioState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t dir[A6700_GPIO_NPORT];
    uint32_t ien[A6700_GPIO_NPORT];
    uint32_t func[A6700_GPIO_NPORT];
    uint32_t out[A6700_GPIO_NPORT];
    uint32_t ext[A6700_GPIO_NPORT];
    qemu_irq irq[A6700_GPIO_NIRQ];
    qemu_irq out_line[A6700_GPIO_NPORT * A6700_GPIO_NPIN];
    char *reset_high;
    uint32_t ext_reset[A6700_GPIO_NPORT];
    bool rdata_logged[A6700_GPIO_NPORT];
    bool doorbell_logged;
    unsigned p18_trace;
    bool p18_latch_rdata;       /* F17 cp-link-bell: P18.8/9 RDATA reads the latch */
    uint32_t p18_bell_mask;     /* doorbell pins of port 18: AP 0x300 (P18.9/8), CP 0xC (P18.3/2) */
};

static uint32_t a6700_gpio_pin_in(A6700GpioState *s, unsigned p)
{
    return (s->out[p] & s->dir[p]) | (s->ext[p] & ~s->dir[p]);
}

static uint32_t *a6700_gpio_bank(A6700GpioState *s, unsigned p, hwaddr o)
{
    switch (o) {
    case 0x00: case 0x04: case 0x08: return &s->dir[p];
    case 0x20: case 0x24: case 0x28: return &s->ien[p];
    case 0x30: case 0x34: case 0x38: return &s->func[p];
    case 0x40: case 0x44: case 0x48: return &s->out[p];
    default:   return NULL;
    }
}

static void a6700_gpio_update_irq(A6700GpioState *s)
{
    uint32_t v = a6700_gpio_pin_in(s, A6700_GPIO_INT_PORT);
    unsigned i;

    for (i = 0; i < 24; i++) {
        qemu_set_irq(s->irq[i], (v >> i) & 1);
    }
    qemu_set_irq(s->irq[24], (v >> 24) & 1);
    qemu_set_irq(s->irq[25], (v >> 25) & 1);
}

/* Report output latch changes on the named "out" lines, then refresh port 17. */
static void a6700_gpio_update(A6700GpioState *s, unsigned p, uint32_t out_before)
{
    uint32_t now = s->out[p];
    uint32_t changed = out_before ^ now;
    unsigned b;

    for (b = 0; changed; b++, changed >>= 1) {
        if (changed & 1) {
            qemu_set_irq(s->out_line[p * A6700_GPIO_NPIN + b],
                         (now >> b) & 1);
        }
    }
    a6700_gpio_update_irq(s);
}

static uint64_t a6700_gpio_read(void *opaque, hwaddr off, unsigned size)
{
    A6700GpioState *s = opaque;
    unsigned p = off / A6700_GPIO_STRIDE;
    hwaddr o = off % A6700_GPIO_STRIDE;
    uint32_t *bank;

    if (p >= A6700_GPIO_NPORT) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-gpio: read +0x%" HWADDR_PRIx
                      " size %u out of range\n", off, size);
        return 0;
    }
    if (o == 0x10) {           /* RDATA */
        uint32_t v = a6700_gpio_pin_in(s, p);

        if (p == 18 && s->p18_latch_rdata) {
            /*
             * [A] cp-link-bell: pcie-if's pcieif_set_interrupt reads the pin
             * through RDATA and writes the inverse (SET or CLR), so it is a
             * toggle only if RDATA returns what it drove.  Nothing in the
             * boot sets the P18 direction bit, so the plain model reads the
             * external input (0) and the driver would only ever SET.
             */
            v = (v & ~s->p18_bell_mask) | (s->out[p] & s->p18_bell_mask);
        }

        /*
         * Port 17 alone is polled tens of thousands of times per boot.  Log
         * only the first sample per port per reset; the poll traffic is normal
         * modelled access, not an unimplemented access.
         */
        if (!s->rdata_logged[p]) {
            s->rdata_logged[p] = true;
            qemu_log_mask(LOG_UNIMP, "a6700-gpio%u: first RDATA -> 0x%08x\n",
                          p, v);
        }
        return v;
    }
    bank = a6700_gpio_bank(s, p, o);
    if (bank && (o & 0xf) == 0) {
        return *bank;
    }
    /*
     * Only the documented GPIO offsets are decoded.  Any other offset in the
     * page may belong to the FUSB "usbgpio" alias or an unknown GPIO register:
     * read zero like the a6700-soc catch-all instead of fabricating state.
     */
    return 0;
}

static void a6700_gpio_write(void *opaque, hwaddr off, uint64_t val,
                             unsigned size)
{
    A6700GpioState *s = opaque;
    unsigned p = off / A6700_GPIO_STRIDE;
    hwaddr o = off % A6700_GPIO_STRIDE;
    uint32_t v = (uint32_t)val;
    uint32_t out_before = p < A6700_GPIO_NPORT ? s->out[p] : 0;
    uint32_t *bank;

    if (p >= A6700_GPIO_NPORT) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-gpio: write +0x%" HWADDR_PRIx
                      " size %u out of range\n", off, size);
        return;
    }
    if (o == 0x10) {           /* RDATA is read-only */
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-gpio%u: RDATA write 0x%x "
                      "ignored\n", p, v);
        return;
    }
    bank = a6700_gpio_bank(s, p, o);
    if (bank) {
        switch (o & 0xf) {
        case 0x0: *bank = v; break;
        case 0x4: *bank |= v; break;
        case 0x8: *bank &= ~v; break;
        }
        /*
         * [O] pcie-if's doorbell is the P18.9 / P18.8 toggle through the out
         * latch: SET 0xF1030044 or CLR 0xF1030048 with mask 1<<9 (channel 0) or
         * 1<<8 (channel 1) - pcieif-ring-protocol.md §2, table .rodata+0x138
         * (port 0x12, pins 9 and 8). Log only the first toggle so a send
         * attempt is visible without following every message. No GPIO
         * semantics change: the latch is updated above as before.
         */
        if (p == 18 && (o == 0x44 || o == 0x48) && !s->doorbell_logged) {
            unsigned bit = (v & BIT(9)) ? 9 : (v & BIT(8)) ? 8 : 32;

            if (bit != 32) {
                s->doorbell_logged = true;
                qemu_log_mask(LOG_UNIMP, "a6700-gpio18: first P18.%u doorbell "
                              "toggle (pcie-if send attempt)\n", bit);
            }
        }
        if (p == 18 && o >= 0x40 && o <= 0x48 && (v & s->p18_bell_mask) &&
            s->p18_trace < 24) {
            /* F17 log-only: every P18.8/9 latch write with the direction word. */
            s->p18_trace++;
            error_printf("a6700-gpio18: latch write +0x%x val 0x%x dir 0x%x "
                         "out 0x%x -> 0x%x (#%u)\n", (unsigned)o, v,
                         s->dir[p], out_before, s->out[p], s->p18_trace);
        }
        a6700_gpio_update(s, p, out_before);
        return;
    }
    /*
     * Ignore non-GPIO offsets: the same page is the FUSB "usbgpio" alias, and
     * an unknown register must not be latched or read back as if it were GPIO.
     */
}

static const MemoryRegionOps a6700_gpio_ops = {
    .read = a6700_gpio_read,
    .write = a6700_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void a6700_gpio_set_ext(void *opaque, int line, int level)
{
    A6700GpioState *s = opaque;
    unsigned p = line / A6700_GPIO_NPIN;
    unsigned b = line % A6700_GPIO_NPIN;

    s->ext[p] = (s->ext[p] & ~(1u << b)) | ((uint32_t)!!level << b);
    a6700_gpio_update(s, p, s->out[p]);
}

static void a6700_gpio_reset(DeviceState *dev)
{
    A6700GpioState *s = A6700_GPIO(dev);
    unsigned i;

    memset(s->dir, 0, sizeof(s->dir));
    memset(s->ien, 0, sizeof(s->ien));
    memset(s->func, 0, sizeof(s->func));
    memset(s->out, 0, sizeof(s->out));
    memset(s->rdata_logged, 0, sizeof(s->rdata_logged));
    s->doorbell_logged = false;
    memcpy(s->ext, s->ext_reset, sizeof(s->ext));
    for (i = 0; i < A6700_GPIO_NPORT * A6700_GPIO_NPIN; i++) {
        qemu_set_irq(s->out_line[i], 0);
    }
    a6700_gpio_update_irq(s);
}

static void a6700_gpio_realize(DeviceState *dev, Error **errp)
{
    A6700GpioState *s = A6700_GPIO(dev);
    const char *p = s->reset_high;

    memset(s->ext_reset, 0, sizeof(s->ext_reset));
    while (p && *p) {
        char *end;
        long port = strtol(p, &end, 10);
        long pin;

        if (*end != '.') {
            error_setg(errp, "reset-high: expected port.pin at '%s'", p);
            return;
        }
        pin = strtol(end + 1, &end, 10);
        if (port < 0 || port >= A6700_GPIO_NPORT || pin < 0 || pin > 31) {
            error_setg(errp, "reset-high: %ld.%ld out of range", port, pin);
            return;
        }
        s->ext_reset[port] |= 1u << pin;
        p = *end == ',' || *end == ':' || *end == ';' ? end + 1 : end;
    }
}

static void a6700_gpio_init(Object *obj)
{
    A6700GpioState *s = A6700_GPIO(obj);
    unsigned i;

    memory_region_init_io(&s->iomem, obj, &a6700_gpio_ops, s, TYPE_A6700_GPIO,
                          A6700_GPIO_NPORT * A6700_GPIO_STRIDE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    for (i = 0; i < A6700_GPIO_NIRQ; i++) {
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq[i]);
    }
    qdev_init_gpio_in(DEVICE(obj), a6700_gpio_set_ext,
                      A6700_GPIO_NPORT * A6700_GPIO_NPIN);
    qdev_init_gpio_out_named(DEVICE(obj), s->out_line, "out",
                             A6700_GPIO_NPORT * A6700_GPIO_NPIN);
}

static const VMStateDescription vmstate_a6700_gpio = {
    .name = "a6700-gpio",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(dir, A6700GpioState, A6700_GPIO_NPORT),
        VMSTATE_UINT32_ARRAY(ien, A6700GpioState, A6700_GPIO_NPORT),
        VMSTATE_UINT32_ARRAY(func, A6700GpioState, A6700_GPIO_NPORT),
        VMSTATE_UINT32_ARRAY(out, A6700GpioState, A6700_GPIO_NPORT),
        VMSTATE_UINT32_ARRAY(ext, A6700GpioState, A6700_GPIO_NPORT),
        VMSTATE_END_OF_LIST()
    }
};

static const Property a6700_gpio_props[] = {
    DEFINE_PROP_STRING("reset-high", A6700GpioState, reset_high),
    DEFINE_PROP_UINT32("p18-bell-mask", A6700GpioState, p18_bell_mask, 0x300),
    DEFINE_PROP_BOOL("p18-latch-rdata", A6700GpioState, p18_latch_rdata, false),
};

static void a6700_gpio_class_init(ObjectClass *klass, A6700_CLASS_DATA *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Sony a6700 GPIO block (19 ports, opt-in)";
    dc->realize = a6700_gpio_realize;
    dc->vmsd = &vmstate_a6700_gpio;
    device_class_set_props(dc, a6700_gpio_props);
    device_class_set_legacy_reset(dc, a6700_gpio_reset);
}

static const TypeInfo a6700_gpio_type = {
    .name = TYPE_A6700_GPIO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(A6700GpioState),
    .instance_init = a6700_gpio_init,
    .class_init = a6700_gpio_class_init,
};

static void a6700_gpio_register(void)
{
    type_register_static(&a6700_gpio_type);
}

type_init(a6700_gpio_register);

static unsigned a6700_gpio_gic_input(unsigned n)
{
    if (n < 24) {
        return (88 + n) - 32;       /* IRQ_GPIO(n) */
    }
    if (n == 24) {
        return 219 - 32;            /* IRQ_GPIO24 */
    }
    return 218 - 32;                /* IRQ_GPIO25 */
}

static DeviceState *a6700_create_gpio(MemoryRegion *sysmem, DeviceState *gic,
                                      const char *reset_high)
{
    DeviceState *dev = qdev_new(TYPE_A6700_GPIO);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    unsigned i;

    if (reset_high) {
        qdev_prop_set_string(dev, "reset-high", reset_high);
    }
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map_overlap(sbd, 0, A6700_GPIO_BASE, 1);
    for (i = 0; i < A6700_GPIO_NIRQ; i++) {
        sysbus_connect_irq(sbd, i,
                           qdev_get_gpio_in(gic, a6700_gpio_gic_input(i)));
    }
    return dev;
}

/*
 * emmc.ko (driver v191118p3) starts with CMD13 and its device structure records
 * rca = 1, ocr = 0x40000000: it expects the card to be left in transfer state by the
 * boot loader. Reproduce that hand-off (CMD0, CMD1, CMD2, CMD3 rca=1, CMD7 select).
 */
static void a6700_emmc_cmd(SDBus *bus, uint8_t cmd, uint32_t arg)
{
    SDRequest req = { .cmd = cmd, .arg = arg, .crc = 0 };
    uint8_t resp[16];

    A6700_SDBUS_DO_COMMAND(bus, &req, resp);
}

static void a6700_emmc_preinit(SDBus *bus)
{
    a6700_emmc_cmd(bus, 0, 0);
    a6700_emmc_cmd(bus, 1, 0x40FF8080);
    a6700_emmc_cmd(bus, 1, 0x40FF8080);
    a6700_emmc_cmd(bus, 2, 0);
    a6700_emmc_cmd(bus, 3, 1 << 16);
    a6700_emmc_cmd(bus, 7, 1 << 16);
}

/*
 * P4 (E9396): `done` is snapshot state, so a VM loaded with -loadvm never
 * re-runs the preinit commands against a card that is already in transfer
 * state.  The same section carries the patched SDHCI field
 * dma_ready_deadline_ns (patch_sdhci_crypt_wait.py), which the upstream
 * sdhci vmstate does not know.
 */
typedef struct A6700EmmcHandoff {
    SDBus *bus;
    SDHCIState *sdhci;
    bool done;
    int64_t dma_deadline;
} A6700EmmcHandoff;

static int a6700_emmc_handoff_pre_save(void *opaque)
{
    A6700EmmcHandoff *h = opaque;

    h->dma_deadline = h->sdhci->dma_ready_deadline_ns;
    return 0;
}

static int a6700_emmc_handoff_post_load(void *opaque, int version_id)
{
    A6700EmmcHandoff *h = opaque;

    h->sdhci->dma_ready_deadline_ns = h->dma_deadline;
    return 0;
}

static const VMStateDescription vmstate_a6700_emmc_handoff = {
    .name = "a6700-emmc-handoff",
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = a6700_emmc_handoff_pre_save,
    .post_load = a6700_emmc_handoff_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(done, A6700EmmcHandoff),
        VMSTATE_INT64(dma_deadline, A6700EmmcHandoff),
        VMSTATE_END_OF_LIST()
    }
};

static void a6700_emmc_vm_state(void *opaque, bool running, RunState state)
{
    A6700EmmcHandoff *h = opaque;

    if (running && !h->done) {
        h->done = true;
        a6700_emmc_preinit(h->bus);
    }
}

/*
 * The camera's kernel never writes the GIC ITARGETSR of SPIs (the bootloader leaves them routed
 * to CPU0), but QEMU's multi-CPU GIC resets them to 0, so SPIs such as the eMMC SDHCI never
 * reach any CPU (observed: "gic_set_irq irq 208 ... target 0x0"). Route all SPIs to CPU0 once the
 * machine starts (after the device reset).
 *
 * P4 (E9396): only at the FIRST transition to running of a machine's life.  Earlier code did
 * it at every one, so a cont after a pause or a -loadvm overwrote whatever ITARGETSR state the
 * GIC vmstate restored or the guest wrote.  `done` is snapshot state.
 */
typedef struct A6700GicHandoff {
    GICState *gic;
    bool done;
} A6700GicHandoff;

static const VMStateDescription vmstate_a6700_gic_handoff = {
    .name = "a6700-gic-handoff",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(done, A6700GicHandoff),
        VMSTATE_END_OF_LIST()
    }
};

static void a6700_gic_spi_targets(void *opaque, bool running, RunState state)
{
    A6700GicHandoff *h = opaque;
    unsigned i;

    if (!running || h->done) {
        return;
    }
    h->done = true;
    for (i = GIC_INTERNAL; i < A6700_NUM_IRQS; i++) {
        h->gic->irq_target[i] = 1;
    }
}

/*
 * Typed AP <-> CP link backend (see docs/A6700_CP_LINK_AP.md).  A backend is
 * either the local cp-peer stub or the opt-in chardev endpoint below; the
 * interface is deliberately small so a routing decision never depends on
 * which one is installed.
 */
typedef struct A6700LinkBackend A6700LinkBackend;
typedef struct A6700LinkChardev A6700LinkChardev;

typedef struct SonyA6700MachineState {
    MachineState parent_obj;
    bool gpe_execute;
    bool sfifo_complete;
    bool gpe_draw;
    bool gpe_draw_spc;          /* E9444 opt-in: SPC sprites + CME PE[0xB00] start */
    bool hwtimer_irq;
    bool adc_complete;
    bool sysv_clock;
    bool sysv_camv_irq;
    uint64_t sysv_tick_ns;
    uint16_t adc_released;
    bool gpio_model;
    char *gpio_reset_high;
    bool gpio_key_idle_high;    /* E9619 default on: reset-high 17.18 when gpio-reset-high is unset */
    bool crypt_window_wait;
    bool dwc3_gadget;           /* default off: no CXD90045 DWC3 device */
    char *dwc3_hwparams;        /* "" = default; see cxd90045_dwc3.c */
    bool ldec;                  /* default off: no a6700-ldec device (E9421) */
    bool pl330_dmaend_flush;    /* E9441 opt-in: PL330 DMAEND flushes the MFIFO (TRM) */
    bool cp_stub;
    bool pcie_ep;
    bool pciedma;
    bool pcie_rtsta_w1c;        /* default off: DBI 0x90 root status W1C (bit 16) */
    bool pcie_link_gen3;        /* default off: LNKCAP max 8 GT/s, retrain sets LNKSTA CLS */
    bool ap_send_trace;         /* default off: log-only A1 sender context */
    uint32_t ap_send_trace_dst; /* 0 = no thread dump */
    uint32_t ap_send_trace_dst_w0; /* 0 = any payload; else payload word 0 must match */
    bool cp_peer;
    uint32_t cp_peer_stage;     /* 0 = not given (default applies) */
    char *cp_link;              /* chardev id of the typed link peer; empty = off */
    A6700LinkChardev *cp_link_dev;
    bool cp_link_bell;          /* F17: P18.9/P18.8 toggles become link BELL frames */
    bool cp_link_pull;          /* M5: bank-B pull of a CP-announced descriptor */
    bool cp_link_pull_defer;    /* M5b: withhold the bank-B done bit until READ_RESP */
    bool cp_link_defer_all;     /* E9417 #1: every accepted bank-B READ_REQ completes on READ_RESP */
    bool pciedma_irq_mask;      /* E9417 #2: GPL INTMASK semantics for the IRQ line */
    bool pciedma_strict;        /* E9417 #3: one completion per accepted doorbell */
    bool cp_link_bell_latch;    /* M5e: latch a BELL that finds P17.4 high / handshake open */
    bool cp_link_bell_pulse;    /* E9577: BELL on a held P17.4 is a fresh edge */
    bool cp_link_bell_ch1_pin;  /* E9580: a BELL for channel 1 pulses P17.3 (INTID 91) */
    bool cp_link_icdt_dma;      /* E9594: AP bank-A q=5 list data is written into CP DRAM over the link */
    bool cp_link_serve_pull;    /* M6a: answer CP READ_REQ AP_DRAM of own request slots (E9422 4) */
    bool cp_link_serve_pull_split; /* E9465: also 0xFF9..0x1000 slots, served in 0xFF8 chunks */
    bool cp_link_snap;          /* E9413: pair snapshots of a quiescent link (no blocker) */
    uint32_t defon_explicit;    /* E9605: A6700_DEFON_* bits the command line set explicitly */
    DeviceState *gpio_dev;
    DeviceState *adc_dev;       /* adc-complete device, for ap-keys */
    char *ap_keys;              /* E9448 ap-keys: hardware key-level schedule file */
    uint32_t cp_osd_bound;      /* E9449 LOOKAHEAD: OSD row bound, default 8 */
    bool cp_front_key;          /* E9451 LOOKAHEAD: 0x90280132 front-key stand-in */
    bool sd_slot;               /* E9453: removable SD SDHCI at 0xF10D2000, SPI 180 */
    uint32_t cp_front_media_ms; /* E9453 LOOKAHEAD: front media notify time, 0 = off */
    uint32_t cp_udate_ms;       /* E9454 LOOKAHEAD: CP udate clock distribution time, 0 = off */
    bool sd_card_detect;       /* E9453: SCU 0xF1388F44 bit 24 (mmca inserted) */
    struct A6700CpStub *front_cp;   /* the stub serving it, for ap-keys */
    struct A6700ApKeys *ap_keys_run;
    bool cp_dmm_reply;
    bool cp_opt_reply;
    bool cp_capid_reply;
    bool cp_capidtbl_reply;
    bool cp_seq_reply;
    bool cp_osd_reply;
    bool cp_icdt_reply;
    bool cp_adf016a_reply;
    bool cp_adf_async;
    bool cp_img_set_ack;
    bool cp_img_set_dispres0;
    bool cp_adf_img401c;        /* E9307: the 0x90030001 pid 0x401c row */
    /* E9310: the five 0x90030001 PID sets behind the 0x401c row, one opt-in
     * each (cp-adf-img404e .. cp-adf-img409c; default off) */
    bool cp_adf_img404e;
    bool cp_adf_img4043;
    bool cp_adf_img4070;
    bool cp_adf_img4028;
    bool cp_adf_img409c;
    bool cp_adf_img4022;        /* E9316: the 0x90030001 pid 0x4022 AF-area row */
    bool cp_adf_img4023;        /* E9322: the 0x90030001 pid 0x4023 mode row (len 12) */
    bool cp_adf_img4084;        /* E9327: the 0x90030001 pid 0x4084 AE-lock row (len 12) */
    bool cp_adf_img40fb;        /* E9328 section 7: the 0x90030001 pid 0x40fb row (len 12, head 51) */
    bool cp_adf_status_reply;
    /* E9292/E9298: per-row opt-ins behind cp-adf-status-reply (default off) */
    bool cp_adf_st5;            /* 0x0429 ACK-only row */
    bool cp_adf_st5_freq10;     /* 0x0429 with raw[8] = 0x0a (E9555) */
    bool cp_adf_st6;            /* 0x0500 ACK-only row */
    bool cp_adf_st7;            /* 0x0147 ACK + 12-byte status-0 reply row */
    bool cp_adf_svc909c;        /* E9302: 0x909C015B cmd 0x0101 status row */
    bool cp_adf_svc909a;        /* E9303: 0x909A015A cmd 0x0109 status row */
    bool cp_adf_svc909a_0127;   /* E9338: 0x909A015A cmd 0x0127 send-only row (ack only) */
    bool cp_adf_svc9284;        /* E9304: 0x92840747 cmd 0x0161 status row */
    bool cp_adf_svc0330;        /* E9348: 0x92840747 cmd 0x0330 SET_VOLUME status row */
    bool cp_adf_svc033f;        /* E9362: 0x92840747 cmd 0x033f SYS_GET_SYSTEM_SOUND_ADDRESS row */
    bool cp_adf_so10;           /* F12: 0x92840747 send-only len-10 rows cmd 0x0142/0x015a/0x0145 (ack only) */
    bool cp_adf_so10_vdf;       /* E9418 PROBE: so10 table + 0x011b/0x0160/0x0150 (ack only) */
    bool cp_adf_svc0165_zero;   /* E9418 PROBE: 0x92840747 cmd 0x0165 zero-status 12-byte reply */
    bool cp_seq_probe_ackall;   /* E9419 PROBE: ack every uncontracted async row as send-only (no reply) */
    bool cp_hdmi_probe_zero;    /* E9426 PROBE: 0x909A015A cmds 0x010a/0x0101/0x0117 zero-status 12-byte replies */
    bool cp_adf_probe_0329_zero; /* E9426 PROBE: 0x92840747 cmd 0x0329 len 40 -> 12 zero bytes */
    bool cp_adf_probe_0327_zero; /* E9426 PROBE: 0x92840747 cmd 0x0327 len 8 -> 28 zero bytes */
    bool cp_seq_probe_zero_sync; /* E9429 LOOKAHEAD PROBE: family-shaped zero-status reply to every ACKALL row with a reply-expecting src */
    bool cp_vdf_timecode;     /* 0x9059000E cmd 0x0205 VDF set_timecode row */
    bool cp_adf_svc9004;        /* E9305: 0x90040193 cmd 0x403d imaging row */
    bool cp_adf_svc9004_4037;   /* E9314: 0x90040193 pid 0x4037 send-only row */
    bool cp_adf_vdf020b;        /* E9555: 0x9059000e cmd 0x020b send-only row (ack only) */
    bool cp_dmatx;
    /* display-scanout=on: stage-1 diagnostic tap of the guest's own GPE draws */
    bool display_scanout;
    char *scanout_dir;
    uint32_t scanout_max_frames;
    bool scanout_console;
    uint64_t scanout_base;
    uint32_t scanout_width;
    uint32_t scanout_height;
    uint32_t scanout_stride;
    char *scanout_format;
    A6700Scanout scanout;
    A6700Timebase tb;        /* M1 lockstep time base, off by default */
    A6700Runctl rc;          /* run controller (plan P1), off by default */
    A6700UartTap uart_tap;   /* runctl-uart-stop/-fail line tap (plan 3.3), off by default */
} SonyA6700MachineState;

/*
 * Opt-in, fail-closed, read-only stub of the co-processor side of the pcie-if
 * message transport (E9213 follow-up).  The four rings live in AP DRAM at
 * 0x403F80000 + ch*0x40000 + mode*0x20000 (pcie-if.ko 0x7c8 and
 * 0x1fd0-0x1fd8: page = (0x201FC + 2*ch + mode) << 17); each 128 KiB page
 * carries two 7392-byte windows.  This stub does only what has been decoded:
 *
 *  - pulses GPIO P17.4 shortly after start so pcie-if's INTID 92 handler
 *    runs pcieif_snd_init_done ("PCIeIF Trigger from other chip");
 *  - polls the four ring pages (ch 0/1 x mode 0/1; async page 0x403F80000 is
 *    the one pcieif_send_thread publishes to) and, when the observed
 *    (flag +0x3CE8, head +0x2000, tail +0x2004) triple of a page changes,
 *    decodes the request at slot(head) (queue core 0x428/0x5b0: head is the
 *    consumer index, tail the producer index; analysis/cp-stub-desc-decode.md)
 *    and logs it, with a read-only summary of the pending entries.
 *
 * It never answers.  The reply path (head advance, send ack in the low
 * window, reply entry at slot(tail), +0x1CE4/+0x3CE8 words, doorbell) was
 * removed: it rested on the pciedma model copying the AP's own descriptors
 * back into its own ring page, which is a loopback artifact, and it wrote
 * AP-owned words.  The reply path awaits the peer-copy transport model
 * (analysis/cp-peer-copy-design.md).  After the handshake the stub writes
 * nothing to guest memory.  The default machine has no stub and is unchanged.
 */
#define A6700_CP_NPAGES     4

/*
 * cp-peer=on (analysis/cp-peer-copy-design.md, pciedma-direction-decode.md §5):
 * a peer-copy transport.  The CP's copy of each ring page is a stub-private
 * host buffer (`shadow`, never mapped into guest memory); pciedma routes the
 * AP's bank-A ring writes there instead of into the AP's own page, so the AP
 * no longer consumes its own sends.  The stub consumes requests from the
 * shadow with its own indices and, as a producer only, writes acks and
 * messages into the AP's real page (slots, tail words, flags; never the AP's
 * head words or its +0x1CE0/+0x1CE4/+0x3CE0/+0x3CE4 words).
 *
 * Stage gate (runtime property cp-peer-stage, default 2):
 *   1  redirect + absorb, nothing is acked
 *   2  + acks for the allow-listed async upm requests (upm-cp-messages-contract)
 *       and the decoded fire-and-forget classes (E9216 allow-list rows)
 *   3  + the cmd-4 updater reply {4, 0} (udtr-ufp-exit-contract; first
 *      exercised in run-cp-full1, gate cp-reply at guest 14.95 s).  With
 *      cp-dmm-reply=on it also answers the two CP DMM pool-1 allocations
 *      (E9215 3.8), with cp-opt-reply=on the 0x90280964 OPT A/B replies,
 *      with cp-capid-reply/cp-capidtbl-reply the libmpr capidtbl services,
 *      with cp-seq-reply the cold-boot HDMI RPCs (E9216), with cp-osd-reply
 *      the osdTrans 0x2001/0x2002 rows, with cp-icdt-reply the icdt 0x2a
 *      handle->extent resolves (E9216 section 9, E9248), with
 *      cp-adf-016a-reply the 0x92840747 cmd 0x016a panelevf device info
 *      (E9252), with cp-adf-async the same destination's cmd 0x0118
 *      vdf_set_panel_out request and its 0x1118 completion (E9251 AS1),
 *      with cp-img-set-ack the send-only 0x90030001 imaging TYPE_PARAM_SET
 *      rows, which are acked only (E9270),
 *      and with cp-dmatx the bank-A queue-5 OSD data transfer that
 *      follows the resolve (E9249).
 */
#define A6700_CP_PEER_STAGE_DEFAULT 2

#define A6700_CP_RING_N         62
#define A6700_CP_PAGE_SIZE      0x20000U
#define A6700_CP_LOW_TAIL       0x0004U
#define A6700_CP_LOW_DONE       0x1CE8U
#define A6700_CP_LOW_IDX        0x1CE4U   /* AP-local, never written by the CP */
#define A6700_CP_HIGH_IDX       0x3CE4U   /* AP-local, never written by the CP */
#define A6700_CP_POOL_BASE      0x600000000ULL
#define A6700_CP_POOL_SLICE     0x400000ULL
#define A6700_CP_MSG_BUF        0x1000U   /* payload buffer per in-flight msg */
#define A6700_CP_MSG_N          4

typedef struct A6700CpMsg {
    bool used;
    bool pulled;            /* the AP's bank-B payload pull happened */
    uint32_t len, dst, src;
    uint8_t data[A6700_CP_MSG_BUF];
} A6700CpMsg;

typedef struct A6700CpPage {
    bool seen;              /* a triple was observed at least once */
    uint32_t flag;          /* last observed +0x3CE8 */
    uint32_t head;          /* last observed +0x2000 */
    uint32_t tail;          /* last observed +0x2004 */
    uint32_t dec_head;      /* (head, tail) of the last decoded request */
    uint32_t dec_tail;
    bool decoded;
    unsigned changes;       /* triple changes, for bounded logging */
    /* cp-peer state (unused otherwise) */
    uint8_t *shadow;        /* CP-side copy of the 128 KiB ring page */
    uint32_t cp_head_hi;    /* consumer of the AP's sends (stub private) */
    uint32_t cp_head_lo;    /* consumer of the AP's receive-acks (private) */
    uint32_t cp_tail_hi;    /* producer of CP->AP messages (private) */
    uint32_t cp_tail_lo;    /* producer of CP->AP acks (private) */
    uint32_t refused_head, refused_tail;   /* last refused (head, tail) */
    bool refused_valid;
    uint32_t sh_flag, sh_tail, sh_lo_flag, sh_lo_tail;  /* shadow triple log */
    bool sh_seen;
    unsigned sh_changes;
    uint32_t ap_key[6];     /* last logged AP-page words (read only) */
    bool ap_seen;
    unsigned ap_changes;
    unsigned acks, msgs, absorbed, anomalies;
    A6700CpMsg msg[A6700_CP_MSG_N];
    /*
     * Arrival snapshots: the payload bytes read from AP DRAM at the moment
     * the send DMA landed the descriptor in the shadow (cp-refused-heads-
     * decode.md 7.5: two readings of the refused idx-19 request differ in
     * whether the payload was already {0x0092015A,1,1,0} at send time or
     * was modified after the descriptor DMA; only a send-time snapshot can
     * separate them).  One entry per ring slot, refreshed on re-arrival.
     */
    uint8_t arr_pay[A6700_CP_RING_N][16];
    bool arr_valid[A6700_CP_RING_N];
    bool arr_diff_logged[A6700_CP_RING_N];
} A6700CpPage;

typedef struct A6700CpStub {
    QEMUTimer *timer;
    qemu_irq p17_4;
    AddressSpace *as;
    uint64_t start_ns;
    bool handshake_pulsed;
    bool dumped;            /* one-time raw dump of the first request desc */
    A6700CpPage pg[A6700_CP_NPAGES];
    unsigned undecoded_state;   /* attention without a decodable ring state */
    unsigned refused;           /* decoded requests the stub does not answer */
    /* cp-peer=on */
    bool peer;
    bool link_peer;             /* cp-link=on: external bell needs the drop path */
    unsigned stage;             /* cp-peer-stage 1..3 */
    uint64_t ram_size;
    bool bell_high;             /* P17.4 doorbell level */
    uint64_t bell_t, bell_drop_t;
    unsigned bells;
    /* cp-link-bell-latch=on (E9411): one latched edge per swallowed BELL */
    bool bell_latch;
    bool bell_pending;
    unsigned bells_latched, bells_reraised, bells_latch_clear;
    unsigned pulls;             /* bank-B payload pulls served */
    unsigned bad_writes;        /* writes the AP-page allow-list rejected */
    bool seen_cmd4, seen_dmm;
    unsigned room_fail;
    uint64_t hb_t;              /* last heartbeat, virtual ns */
    bool dmm_reply;             /* cp-dmm-reply=on: answer the pool-1 allocs */
    unsigned dmm_allocs;        /* pool-1 allocations answered (0..2) */
    unsigned dmm_trips;         /* cp-dmm TRIPWIRE refusals */
    /*
     * First trip of each TRIPWIRE why-class is logged unconditionally:
     * the refusal throttle below could otherwise silence a new class
     * (e.g. a free_core 0x23 arriving when refused is already throttled).
     */
    const char *dmm_why_seen[8];
    unsigned dmm_why_n;
    /* cp-opt-reply=on: the 0x90280964 OptionInstall/TimeManagement replies */
    bool opt_reply;
    bool seen_opt;
    unsigned opt_a_replies;     /* OPT A replies published (0..1) */
    unsigned opt_b_replies;     /* OPT B replies published (0..1) */
    unsigned opt_trips;         /* cp-opt TRIPWIRE refusals */
    const char *opt_why_seen[8];    /* first trip of each why-class logged */
    unsigned opt_why_n;
    /* cp-capid-reply=on: the 0x9004015E mpr::capidtbl replies */
    bool capid_reply;
    bool seen_capid;
    unsigned capid_replies;     /* 0x1000 attach replies published (0..4) */
    unsigned capid_trips;       /* cp-capid TRIPWIRE refusals */
    const char *capid_why_seen[8];  /* first trip of each why-class logged */
    unsigned capid_why_n;
    /* cp-capidtbl-reply=on: the 0x92850750 mpr::capidtbl transfer replies */
    bool capidtbl_reply;
    bool seen_capidtbl;
    unsigned capidtbl_replies;  /* CAPIDTBL replies published (0..8) */
    unsigned capidtbl_trips;    /* cp-capidtbl TRIPWIRE refusals */
    const char *capidtbl_why_seen[8]; /* first trip of each why-class logged */
    unsigned capidtbl_why_n;
    /* cp-seq-reply=on: the two cold-boot HDMI sequence RPC replies */
    bool seq_reply;
    bool seen_seq_adf, seen_seq_hdmi;
    unsigned seq_replies[2];    /* per-row replies published (R1, R2) */
    unsigned seq_trips;         /* cp-seq TRIPWIRE refusals */
    const char *seq_why_seen[8];    /* first trip of each why-class logged */
    unsigned seq_why_n;
    /* cp-osd-reply=on: the 0x9281074E osdTrans requests (rows O1, O2) */
    bool osd_reply;
    uint32_t osd_bound;         /* E9449 cp-osd-bound: replies/acks per OSD row */
    bool seen_osd;
    unsigned osd_replies;       /* O1 replies published (0..8) */
    unsigned osd_acks;          /* O2 ack-only retirements (0..8) */
    unsigned osd_trips;         /* cp-osd TRIPWIRE refusals */
    const char *osd_why_seen[8];    /* first trip of each why-class logged */
    unsigned osd_why_n;
    /* cp-icdt-reply=on: the 0x9061003C icdt 0x2a handle->extent resolves */
    bool icdt_reply;
    bool seen_icdt;
    unsigned icdt_replies;      /* resolves answered (unbounded by design) */
    unsigned icdt_trips;         /* cp-icdt TRIPWIRE refusals */
    const char *icdt_why_seen[8];   /* first trip of each why-class logged */
    unsigned icdt_why_n;
    /* cp-adf-016a-reply=on: the 0x92840747 cmd 0x016a panelevf device info */
    bool adf016a_reply;
    bool seen_adf016a;
    unsigned adf016a_replies;   /* 0x016a replies published (0..8) */
    unsigned adf016a_trips;     /* cp-adf-016a TRIPWIRE refusals */
    const char *adf016a_why_seen[8]; /* first trip of each why-class logged */
    unsigned adf016a_why_n;
    /* cp-adf-async=on: the 0x92840747 cmd 0x0118 -> 0x1118 completion (AS1) */
    bool adf_async;
    bool seen_adf_async;
    unsigned adf_async_replies; /* 0x1118 completions published (0..16) */
    unsigned adf_async_trips;   /* cp-adf-async TRIPWIRE refusals */
    const char *adf_async_why_seen[8]; /* first trip of each why-class */
    unsigned adf_async_why_n;
    /* cp-img-set-ack=on: the 0x90030001 send-only imaging PID sets (IMG-0..3) */
    bool img_set_ack;
    bool seen_img_set;
    unsigned img_set_acks[4];   /* per-row acks (IMG-0..IMG-3, 0..8 each) */
    unsigned img_set_trips;     /* cp-img-set TRIPWIRE refusals */
    const char *img_set_why_seen[8]; /* first trip of each why-class */
    unsigned img_set_why_n;
    /* cp-adf-img401c=on (E9307): the 0x90030001 pid 0x401c set_shut_drive row */
    bool adf_img401c;
    bool seen_img401c;
    unsigned img401c_acks;      /* 0..8 (A6700_CP_IMG401C_BOUND) */
    /* E9310: the five PID sets behind the 0x401c row, one flag each.  The
     * array is indexed like a6700_cp_img_queue_rows[]; 5 is
     * A6700_CP_IMG_QUEUE_NROWS (pinned by the source test). */
    bool adf_imgq[5];
    unsigned imgq_acks[5];      /* 0..8 per row (A6700_CP_IMG_QUEUE_BOUND) */
    /* E9316: the 0x90030001 pid 0x4022 AF-area row (len 32), own opt-in */
    bool adf_img4022;
    bool seen_img4022;
    unsigned img4022_acks;      /* 0..8 (A6700_CP_IMG4022_BOUND) */
    /* E9322: the 0x90030001 pid 0x4023 row (len 12), own opt-in */
    bool adf_img4023;
    bool seen_img4023;
    unsigned img4023_acks;      /* 0..8 (A6700_CP_IMG4023_BOUND) */
    /* E9327: the 0x90030001 pid 0x4084 row (len 12), own opt-in */
    bool adf_img4084;
    bool seen_img4084;
    unsigned img4084_acks;      /* 0..8 (A6700_CP_IMG4084_BOUND) */
    /* the 0x90030001 pid 0x40fb row (len 12), own opt-in (see the 0x40fb block) */
    bool adf_img40fb;
    bool seen_img40fb;
    unsigned img40fb_acks;      /* 0..8 (A6700_CP_IMG40FB_BOUND) */
    /* cp-adf-status-reply=on: the 0x0159 / 0x013d / 0x014c / 0x011a ADF status rows */
    bool adf_status_reply;
    /* E9298: the ST5..ST7 rows (0x0429, 0x0500, 0x0147), each its own opt-in */
    bool adf_st5;
    bool adf_st6;
    bool adf_st7;
    /* E9302: the 0x909C015B cmd 0x0101 row (16-byte status reply), own opt-in */
    bool adf_svc909c;
    bool seen_svc909c;
    unsigned svc909c_acks;          /* 0..8 (A6700_CP_SVC909C_BOUND) */
    unsigned svc909c_replies;
    /* E9303: the 0x909A015A cmd 0x0109 row (12-byte status reply), own opt-in */
    bool adf_svc909a;
    bool seen_svc909a;
    unsigned svc909a_acks;          /* 0..8 (A6700_CP_SVC909A_BOUND) */
    unsigned svc909a_replies;
    /* E9338: the 0x909A015A cmd 0x0127 send-only row (ack only), own opt-in */
    bool adf_svc909a_0127;
    unsigned svc909a_0127_acks;     /* 0..8 (A6700_CP_SVC909A_0127_BOUND) */
    /* E9304: the 0x92840747 cmd 0x0161 row (12-byte status reply), own opt-in */
    bool adf_svc9284;
    bool seen_svc9284;
    unsigned svc9284_acks;          /* 0..8 (A6700_CP_SVC9284_BOUND) */
    unsigned svc9284_replies;
    /* E9348: the 0x92840747 cmd 0x0330 SET_VOLUME row (12-byte status reply) */
    bool adf_svc0330;
    bool seen_svc0330;
    unsigned svc0330_acks;          /* 0..8 (A6700_CP_SVC0330_BOUND) */
    unsigned svc0330_replies;
    /* E9362: the 0x92840747 cmd 0x033f system-sound-address row (24-byte body) */
    bool adf_svc033f;
    bool seen_svc033f;
    unsigned svc033f_acks;          /* 0..A6700_CP_SVC033F_BOUND */
    unsigned svc033f_replies;
    /* F12: 0x92840747 send-only len-10 rows (cmd 0x0142, 0x015a) and len-24 0x0145, ack only */
    bool adf_so10;
    bool seen_so10;
    unsigned so10_acks[6];      /* per cmd, 0..A6700_CP_SO10_BOUND (3..5: E9418 vdf cmds) */
    bool adf_so10_vdf;          /* E9418 PROBE: enables so10 table entries 3..5 */
    bool adf_svc0165;           /* E9418 PROBE: cmd 0x0165 zero-status reply */
    unsigned svc0165_acks;
    unsigned svc0165_replies;
    /* E9419 PROBE cp-seq-probe-ackall: generic send-only ack of uncontracted rows */
    bool seq_probe_ackall;
    unsigned ackall_total;      /* rows acked by the probe */
    unsigned ackall_nkeys;
    struct {
        uint32_t dst, cmd, len, src;
        unsigned n;
    } ackall_keys[48];          /* distinct (dst, cmd, len, src) rows acked */
    /* E9426 PROBE: zero-status stand-in replies (HDMI 0x010a/0x0101/0x0117, ADF 0x0329/0x0327) */
    bool probez_hdmi;
    bool probez_0329;
    bool probez_0327;
    unsigned probez_n[5];       /* replies per kind (A6700_CP_PZ_*) */
    /* E9429 LOOKAHEAD PROBE cp-seq-probe-zero-sync (needs seq_probe_ackall) */
    bool zsync;
    unsigned zsync_total;       /* replies sent (bound A6700_CP_ZS_TOTAL) */
    unsigned zsync_unknown;     /* UNKNOWN-FAMILY rows (ack only) */
    unsigned zsync_dmm_n;       /* DMM alloc stand-in handles issued */
    unsigned zsync_nkeys;
    struct {
        uint32_t dst, cmd;
        unsigned n;
    } zsync_keys[256];          /* replies per (dst, cmd) */
    /* cp-vdf-timecode:the 0x9059000E cmd 0x0205 set_timecode row */
    bool vdf_timecode;
    unsigned vdftc_acks;            /* 0..8 (A6700_CP_VDFTC_BOUND) */
    unsigned vdftc_replies;
    /* E9305: the 0x90040193 cmd 0x403d imaging row (12-byte completion) */
    bool adf_svc9004;
    bool seen_svc9004;
    unsigned svc9004_acks;          /* 0..8 (A6700_CP_SVC9004_BOUND) */
    unsigned svc9004_replies;
    /* E9314: the 0x90040193 pid 0x4037 send-only row, its own opt-in
     * behind cp-adf-svc9004 (default off) */
    bool adf_svc9004_4037;
    bool seen_svc9004_4037;
    unsigned svc9004_4037_acks;     /* 0..8 (A6700_CP_SVC9004_4037_BOUND) */
    bool seen_adf_status;
    unsigned adf_status_acks[7];    /* per-row acks (ST1..ST7, 0..8 each) */
    unsigned adf_status_replies;    /* ST2..ST4 replies published (0..24) */
    unsigned adf_status_trips;      /* cp-adf-status TRIPWIRE refusals */
    const char *adf_status_why_seen[8]; /* first trip of each why-class */
    unsigned adf_status_why_n;
    /*
     * cp-dmatx=on (E9249): the AP->CP OSD data transfer that follows the icdt
     * 0x2a handle resolve.  The extent triple is recorded from the 0x2a reply
     * this model just published, so a transfer can only name a destination
     * the model itself handed out.  The copied bytes land in `dmatx_shadow`,
     * a stub-private CP-side buffer; they are never written into AP DRAM.
     */
    bool dmatx;
    bool dmatx_ext_valid;       /* a 0x2a reply recorded the triple below */
    uint64_t dmatx_ext_addr;    /* CP-side extent PA the model replied */
    uint32_t dmatx_ext_size;    /* CP-side extent size the model replied */
    uint8_t *dmatx_shadow;      /* CP-side data shadow, dmatx_ext_size bytes */
    bool dmatx_list_logged;     /* first q=5 list printed verbatim */
    unsigned ctransfers;        /* accepted OSD transfers */
    uint64_t ctransfer_bytes;   /* copied bytes over all accepted transfers */
    unsigned dmatx_refused;     /* cp-dmatx REFUSE lines */
    const char *dmatx_why_seen[8];  /* first refusal of each why-class */
    unsigned dmatx_why_n;
    /* E9451 LOOKAHEAD cp-front-key: the 0x90280132 sync front-key query */
    bool front_key;
    uint32_t front_word;        /* CAkey word 0x6000, driven by ap-keys */
    uint32_t front_last;        /* last word served, for change logging */
    unsigned front_replies;
    unsigned front_trips;
    /* E9453 LOOKAHEAD cp-front-media: one CP->AP front media notify */
    uint32_t front_media_ms;    /* guest ms of the notify; 0 = off */
    bool front_media_sent;
    /* E9454 LOOKAHEAD cp-udate: CP->AP udate clock distribution */
    uint32_t udate_ms;          /* guest ms of the cmd-1 notify; 0 = off */
    bool udate_sent;
    unsigned udate_replies, udate_dones;
} A6700CpStub;

/*
 * F-054: default-off opt-in state kept out of A6700CpStub.  That struct is
 * saved raw by the a6700-cp-stub blob, so a field there changes its size and
 * refuses every existing pair rung.  This state is saved in its own blob
 * "a6700-cp-stub-opt", registered only when one of these options is on; with
 * all of them off the stream is identical to the e9590 rung binary.
 */
typedef struct A6700CpStubOpt {
    /* cp-img-set-dispres0=on: IMG-4, 0x402a with w2 = 0 (own counter, 0..8) */
    bool img_set_dispres0;
    unsigned img_set_dispres0_acks;
    /* cp-adf-st5-freq10=on: ST5b, 0x0429 with raw[8] = 0x0a (own counter, 0..8) */
    bool adf_st5_freq10;
    unsigned adf_st5_freq10_acks;
    /* cp-adf-vdf020b=on: 0x9059000e cmd 0x020b row (ack only) */
    bool adf_vdf020b;
    bool seen_vdf020b;
    unsigned vdf020b_acks;          /* 0..8 (A6700_CP_VDF020B_BOUND) */
} A6700CpStubOpt;

static A6700CpStubOpt a6700_cp_opt;

/*
 * ---------------------------------------------------------------------------
 * Typed AP <-> CP link layer (cp-link=<chardev id>), docs/A6700_CP_LINK_AP.md
 * ---------------------------------------------------------------------------
 * Frame header, magic and HELLO/ACK/ERROR bodies are those of
 * tools/research/a6700_link.py (stage 1 at this checkout); WRITE, READ_REQ,
 * READ_RESP and BELL are the AP-side extension this model defines.  The
 * stream is one direction of frames per side, length-prefixed, and no frame
 * is applied before the HELLO handshake has completed.  Outbound frames
 * never wait for the peer: the bounded backlog (A6700_LINK_TXQ_BOUND) plus a
 * 1 ms drain timer replace the blocking write_all of the first version, so
 * a stalled peer fails the link visibly instead of freezing the VM.
 */
#define A6700_LINK_MAGIC            0x4C41U     /* "AL", little endian */
#define A6700_LINK_VERSION          1
#define A6700_LINK_HEADER_SIZE      16
#define A6700_LINK_MAX_PAYLOAD      0x1000      /* CP send core: len <= 0x1000 */
#define A6700_LINK_MIN_PAYLOAD      64
#define A6700_LINK_RX_MAX           (A6700_LINK_HEADER_SIZE + A6700_LINK_MAX_PAYLOAD)

#define A6700_LINK_F_HELLO          0x01
#define A6700_LINK_F_ACK            0x02
#define A6700_LINK_F_NACK           0x03
#define A6700_LINK_F_ERROR          0x04
#define A6700_LINK_F_BELL           0x20        /* Doorbell body: ch,kind,level */
#define A6700_LINK_F_WRITE          0x30
#define A6700_LINK_F_READ_REQ       0x31
#define A6700_LINK_F_READ_RESP      0x32

#define A6700_LINK_FLAG_ACK_REQ     0x0001U
#define A6700_LINK_FLAG_MASK        0x0001U
#define A6700_LINK_NO_SEQUENCE      0xFFFFFFFFU

#define A6700_LINK_ROLE_AP          1
#define A6700_LINK_ROLE_CP          2

/* WRITE/READ address spaces.  CP_RING pa is the CP-local PA (0x03F8xxxx). */
#define A6700_LINK_SPACE_CP_RING    0
#define A6700_LINK_SPACE_AP         1
#define A6700_LINK_SPACE_CP_POOL    2
#define A6700_LINK_SPACE_AP_DRAM    3           /* E9422 4: CP READ_REQ of an AP request body */
#define A6700_LINK_SPACE_CP_DRAM    4           /* E9594: AP icdt q=5 list data -> CP DRAM */

/* [O] AP mirror minus CP page: bit 34 -> CP-local 0x03F8_0000. */
#define A6700_LINK_CP_TO_AP_OFF     0x400000000ULL
#define A6700_LINK_MAX_PARTS        4
#define A6700_LINK_PART_SIZE        16          /* {u64 pa, u32 len, u32 rsv} */
#define A6700_LINK_WRITE_HDR        8           /* space, nparts, 6 reserved */
#define A6700_LINK_READ_REQ_SIZE    24
#define A6700_LINK_BELL_SIZE        4

/*
 * Outbound backlog bound (docs/A6700_CP_LINK_AP.md 2.2).  Every frame leaves
 * through qemu_chr_fe_write, which is non-blocking: the socket chardev
 * returns a short write or EAGAIN instead of waiting (char.c
 * qemu_chr_write_buffer only sleeps inside qemu_chr_fe_write_all).  A frame
 * the peer has not taken yet is parked in the bounded backlog below and
 * retried from the drain timer, so a peer that stops reading can never
 * block the vCPU or the main loop.  The bound is one full ring burst: the
 * guest's own 61-outstanding send rule caps a publish burst at ~7 KiB, so a
 * peer that keeps reading never queues a byte, and a stalled peer can wedge
 * at most this much before the link fails visibly (no silent drops: the
 * refused frame is logged and the guest's DMA issue gets its error bit).
 */
#define A6700_LINK_TXQ_MAX         (8 * 1024)   /* unused struct field size (snapshot layout) */
/*
 * F-142 (E9646): the backlog lives in a heap buffer bounded by
 * A6700_LINK_TXQ_BOUND, large enough for one whole icdt-dma list
 * (A6700_ICDT_MAX_TOTAL 4 MiB of data plus one 16-byte header and the
 * 8-byte WRITE header per 3840-byte frame) with room to spare.  It drains
 * from a host-side POLLOUT watch on the main loop, which also runs while
 * the machine is paused at a lockstep boundary; the virtual-clock timer is
 * kept only as a second wake-up.
 */
#define A6700_LINK_TXQ_BOUND       (8 * 1024 * 1024)
#define A6700_LINK_TX_RETRY_NS     1000000ULL  /* 1 ms, QEMU_CLOCK_VIRTUAL */

typedef struct A6700LinkOps {
    const char *name;
    /* One contiguous write into `space`: CP ring page, AP DRAM page or CP pool. */
    bool (*write)(void *opaque, unsigned space, uint64_t pa, uint32_t len,
                  const uint8_t *bytes);
    /* Commit the writes since the last flush as one ordered WRITE frame. */
    bool (*flush)(void *opaque);
    /* Ask the peer for `len` bytes of `space`/`pa`; the answer arrives later. */
    bool (*read_req)(void *opaque, uint32_t id, unsigned space, uint64_t pa,
                     uint32_t len);
    /* One CP ring-back event (P17.4 / INTID 92, event only, never a level). */
    void (*bell)(void *opaque, unsigned ch);
    bool (*ready)(void *opaque);
    /* E9594: bytes of outbound frames the peer has not taken yet (NULL = 0). */
    size_t (*backlog)(void *opaque);
} A6700LinkOps;

struct A6700LinkBackend {
    const A6700LinkOps *ops;
    void *opaque;
};

static A6700LinkChardev *a6700_link_chardev_create(const char *id,
                                                   A6700CpStub *stub);
static void a6700_link_chardev_bind_dma(A6700LinkChardev *l, void *dma);


#define A6700_CP_RING0_PA   0x403F80000ULL
#define A6700_CP_MODE_STEP  0x20000ULL    /* [O] pcie-if.ko 0x7c8, 0x1fd0 */
#define A6700_CP_CH_STEP    0x40000ULL    /* [O] pcie-if.ko 0x7c8, 0x1fd8 */
/*
 * Slot 0 of the high window sits at page+0x2020 = window(0x2000) + off(0)
 * where off(i) already contains the +0x20 base (queue_get_direct: slot =
 * window + 0x20*(((i+1 & 7) - 1) + ((i+1) >> 3)*32 + 1); measured: the first
 * send's descriptor DMA landed at 0x403f82020 with idx=1).  The old value
 * 0x2020 double-added the base and read one slot-entry too high.
 */
#define A6700_CP_HEAD       0x2000
#define A6700_CP_TAIL       0x2004
#define A6700_CP_SLOTS      0x2000
#define A6700_CP_DONE       0x3CE8
#define A6700_CP_UFP_QID    0x912503D0U
#define A6700_CP_UFP_CMD    4U

static uint32_t a6700_cp_off(unsigned i)
{
    return 0x20 + 32 * ((((i + 1) & 7) - 1) + (((i + 1) >> 3) * 32));
}

static void a6700_cp_read(AddressSpace *as, uint64_t pa, void *buf, size_t len)
{
    address_space_rw(as, pa, MEMTXATTRS_UNSPECIFIED, buf, len, false);
}

/*
 * [I] Read-only diagnostic for a refused queue: the decoded {dst,len,src} of
 * the pending entries (head..tail-1, bounded to 16), so the log shows which
 * sends are waiting behind the entry the stub refused.  Reads only.
 */
static void a6700_cp_log_pending(A6700CpStub *s, uint64_t page,
                                 uint32_t head, uint32_t tail)
{
    uint32_t n = (tail + 62 - head) % 62;
    uint32_t i;

    if (n > 16) {
        n = 16;
    }
    for (i = 0; i < n; i++) {
        uint8_t d[32];
        uint32_t idx = (head + i) % 62;
        uint32_t dlen, ddst, dsrc;

        a6700_cp_read(s->as, page + A6700_CP_SLOTS + a6700_cp_off(idx),
                      d, sizeof(d));
        memcpy(&dlen, d + 0x08, 4);
        memcpy(&ddst, d + 0x0c, 4);
        memcpy(&dsrc, d + 0x10, 4);
        error_printf("a6700-cp: pending slot %u (idx %u) PA 0x%" PRIx64
                     ": dst=0x%08x len=%u src=0x%08x\n",
                     i, idx,
                     page + A6700_CP_SLOTS + a6700_cp_off(idx),
                     ddst, dlen, dsrc);
    }
}

/* Observe one page; reads only.  Logs when its (flag, head, tail) changed. */
static void a6700_cp_observe(A6700CpStub *s, unsigned ch, unsigned mode)
{
    A6700CpPage *p = &s->pg[ch * 2 + mode];
    uint64_t page = A6700_CP_RING0_PA + ch * A6700_CP_CH_STEP +
                    mode * A6700_CP_MODE_STEP;
    uint32_t flag, head, tail, len, dst, src;
    uint8_t desc[32];
    uint64_t pa;

    a6700_cp_read(s->as, page + A6700_CP_DONE, &flag, 4);
    a6700_cp_read(s->as, page + A6700_CP_HEAD, &head, 4);
    a6700_cp_read(s->as, page + A6700_CP_TAIL, &tail, 4);
    if (!p->seen && !flag && !head && !tail) {
        return;     /* untouched page: nothing to report */
    }
    if (p->seen && flag == p->flag && head == p->head && tail == p->tail) {
        return;     /* edge-detect: no change since the last look */
    }
    p->seen = true;
    p->flag = flag;
    p->head = head;
    p->tail = tail;
    p->changes++;
    if (p->changes <= 64 || p->changes % 100 == 0) {
        error_printf("a6700-cp: ch %u mode %u PA 0x%" PRIx64
                     " flag=%u head=%u tail=%u (change %u)\n",
                     ch, mode, page, flag, head, tail, p->changes);
    }

    if (head >= 62 || tail >= 62 || (flag && head == tail)) {
        /*
         * [O] Fail closed: attention without a consumable entry, or an index
         * outside 0..61, is not a decoded ring state.
         */
        s->undecoded_state++;
        if (s->undecoded_state == 1 || s->undecoded_state % 100 == 0) {
            error_printf("a6700-cp: undecoded ring state ch %u mode %u"
                         " flag=%u head=%u tail=%u (count %u); no reply\n",
                         ch, mode, flag, head, tail, s->undecoded_state);
        }
        return;
    }
    if (head == tail) {
        return;     /* empty ring, no attention */
    }
    if (p->decoded && p->dec_head == head && p->dec_tail == tail) {
        return;     /* flag-only change for an entry already decoded */
    }
    p->decoded = true;
    p->dec_head = head;
    p->dec_tail = tail;

    /*
     * [O] The queue core (pcie-if.ko 0x428/0x5b0) peeks at slot(head).  The
     * old read of slot(tail) took the next free slot (dst=0 len=0, E9214 §7).
     */
    pa = page + A6700_CP_SLOTS + a6700_cp_off(head);
    a6700_cp_read(s->as, pa, desc, sizeof(desc));
    if (!s->dumped) {
        unsigned b;

        s->dumped = true;
        error_printf("a6700-cp: first request slot PA 0x%" PRIx64
                     " (head=%u tail=%u) raw:", pa, head, tail);
        for (b = 0; b < sizeof(desc); b++) {
            error_printf(" %02x", desc[b]);
        }
        error_printf("\n");
    }
    memcpy(&pa, desc + 0x00, 8);
    memcpy(&len, desc + 0x08, 4);
    memcpy(&dst, desc + 0x0c, 4);
    memcpy(&src, desc + 0x10, 4);

    s->refused++;
    if (dst == A6700_CP_UFP_QID && len == 8 && pa >= 0x400000000ULL &&
        pa < 0x500000000ULL) {
        uint32_t cmd;

        a6700_cp_read(s->as, pa, &cmd, 4);
        if (cmd == A6700_CP_UFP_CMD) {
            error_printf("a6700-cp: cmd-4 request ch %u mode %u (head=%u"
                         " tail=%u src=0x%08x) recognised; reply path awaits"
                         " the peer-copy model, no reply (refused %u)\n",
                         ch, mode, head, tail, src, s->refused);
            return;
        }
    }
    /*
     * [O] Fail closed and stay visible, bounded: the first refusal, each
     * doubling of the count and every 100th one after it.  The pending
     * summary shows what waits behind the refused entry.
     */
    if (s->refused == 1 || s->refused % 100 == 0 ||
        (s->refused & (s->refused - 1)) == 0) {
        error_printf("a6700-cp: unmodelled request dst=0x%08x len=%u "
                     "(ch %u mode %u head=%u tail=%u, refused %u); no reply\n",
                     dst, len, ch, mode, head, tail, s->refused);
        a6700_cp_log_pending(s, page, head, tail);
    }
}

/* ---- cp-peer=on: the CP side of the transport (see the block comment above) ---- */

#define A6700_CP_DMM_QID    0x9061003CU   /* [O] alloc_core pool 1 / free_core / icdt */
#define A6700_CP_ADF_QID    0x92840747U   /* [O] infra_wrapper_bb ADF audio service */

/*
 * cp-dmm-reply=on (E9215 3.8, boundary 11.4; analysis/cp-dmm-9061003c-contract.md
 * section 10): the CP DMM pool-1 allocation `alloc_core` (appFw ELF 0x350d2d8)
 * sends twice during App::init, unit type 0x63a, timeout -1, record tags 0x13
 * and 0x14, each call with a fresh reply qid.  Request body [O], 0x28 bytes:
 *
 *   u16[0x00] = 0x20        message type (DMM alloc)
 *   u32[0x04] = 0x63a       unit type
 *   u32[0x0c] = 0xffffffff  timeout: infinite
 *   u16[0x14] = 0           tag (left zero by the sender)
 *   u16[0x16] = 1           mode: alloc + open
 *   (0x08, 0x10, 0x18, 0x20 all zero)
 *
 * Reply [O], 0x28 bytes, zeroed before filling (dmm.ko .text 0x5488):
 *
 *   +0x00 u16 type 0x8020      +0x02 s16 result 0
 *   +0x06 u16 tag              +0x08 u16 extent count 1
 *   +0x0a u16 raw status 0     +0x0c u32 handle (bit 15 = CP pool [O])
 *   +0x10 u32 unit echo        +0x18 u64 extent address
 *   +0x20 u32 extent size
 *
 * +0x08/+0x0a are two u16 words: u32 stores there would zero the handle's low
 * half (contract section 10.2).  The values marked [A] are chosen:
 *  - handle 0x8001 then 0x8002, so the two records never alias and a later
 *    free_core (type 0x23, routed by handle & 0x8000) is matchable;
 *  - extent address 0x39F00000, the base of the CP DmmCfg extent id 0x22 the
 *    unit's 0x700 sub-unit resolves to [I], size 0x200000 (2 MiB).  The size
 *    was 0x80000 (the per-unit "off" field) until E9249: the OSD swap path
 *    hands the same handle to icdt.ko, whose `interchip_dmm_size_check`
 *    compares the CP extent against the measured AP DMM transfer length
 *    0x140000 and printed `size(140000) dma_size(80000)` in run-cp-icdt1,
 *    returning before pcidma_transfer_async.  The alloc (0x8020) and the
 *    resolve (0x802a) replies describe the same handle's extent, so both use
 *    this one constant and both now return 0x200000: one power-of-two step
 *    above the measured requirement, still inside extent id 0x22
 *    [0x39F00000, +0x6000000) (E9249 5.1).  This is an [A] model choice: the
 *    real CP carve is [U], and appFw never dereferences the CP address.  The
 *    contract's section 10.2 alternative (base + k*0x80000, distinct carves)
 *    is not used: E9215 3.8 records the extent base and one size, and both
 *    replies are logged;
 *  - the reply tag is the boot record tag (0x13, then 0x14) rather than the
 *    request's u16[0x14] echo [O] = 0: the request must carry tag 0 (the
 *    byte-exact match below), appFw never reads +0x06 (contract section 4),
 *    and the two otherwise identical replies stay distinguishable in the log.
 *
 * The reply is a CP->AP asynchronous message published exactly like the cmd-4
 * reply: descriptor at slot(cp_tail_hi) in the AP's real HIGH window, tail
 * word +0x2004, request flag +0x3CE8, payload served from the stub pool
 * through the AP's bank-B pull, doorbell P17.4.  The dedupe key is the ring
 * slot (the consume loop advances cp_head_hi; src qids are recycled by
 * scoped_qid and are never used as a key).
 *
 * Stage gate: stage 3 only, like the cmd-4 reply ("everything behind cmd-4").
 * A request that is not byte-exactly the decoded alloc, and any 0x92840747 ADF
 * message, is a tripwire: visible log line, no ack, no reply, the request
 * stays queued at slot(head).  Without cp-dmm-reply=on the 0x9061003C refusal
 * is the previous default and nothing else changes.  With cp-icdt-reply=on
 * the byte-exact type-0x2a resolves are classified first and answered by the
 * icdt rule below; every other non-alloc shape, and every 0x2a request with
 * that property off, keeps this tripwire.
 */
#define A6700_CP_DMM_REQ_LEN    0x28U       /* [O] */
#define A6700_CP_DMM_REPLY_LEN  0x28U       /* [O] dmm.ko 0x5e90, one extent */
#define A6700_CP_DMM_T_ALLOC    0x20U       /* [O] */
#define A6700_CP_DMM_T_FREE     0x23U       /* [O] free_core, teardown only */
#define A6700_CP_DMM_T_ICDT     0x2AU       /* [O] icdt.ko handle resolve */
#define A6700_CP_DMM_UNIT       0x63AU      /* [O] */
#define A6700_CP_DMM_MAX_ALLOC  2U          /* [O] record tags 0x13/0x14 */
#define A6700_CP_DMM_HANDLE     0x8001U     /* [A]; bit 15 = CP pool [O] */
#define A6700_CP_DMM_EXTENT     0x39F00000ULL   /* [A]/[I] DmmCfg extent 0x22 */
#define A6700_CP_DMM_EXT_SIZE   0x200000U       /* [A] 2 MiB: >= the measured
                                                 * 0x140000 OSD transfer (E9249) */
#define A6700_CP_DMM_TAG0       0x13U       /* [A] boot record tag of alloc 0 */

/*
 * cp-icdt-reply=on (E9248; analysis/cp-dmm-9061003c-contract.md section 10.1,
 * the 0x2a row of section 10.4): the icdt.ko handle->extent resolver.  Its
 * caller is interchip_transfer_async (icdt.ko .text 0xf18), which the OSD
 * swap path reaches per frame after the cp-osd-reply 0x2001 row handed out
 * the CP handle; the resolver allocates a dynamic id (osal_dynamic_id(0x2a,
 * 0x282), observed src 0x828261CD), builds a 0x28-byte message and sends it
 * to 0x9061003C (handle bit 15 set), then waits without timeout for a reply
 * of type 0x802a with s16[+0x02] == 0, reads u16[+0x08] = extent count and
 * per entry {u64 addr at +0x18+0x10*i, u32 size at +0x20+0x10*i}, and calls
 * pcidma_transfer_async.  The sender retries the resolve until the reply
 * arrives (observed in run ui-osd-213340: the same request re-queued at
 * doubling cadence, cp-dmm trips 1/2/4/8/16/32 while the head stayed frozen).
 *
 * Request [O], 0x28 bytes (live: run ui-osd-213340 model.log line 474,
 * 2a 00 00 00 00 00 00 00 01 80 00 00 + 28 zero bytes):
 *
 *   u16[0x00] = 0x2a        message type (DMM handle->extent resolve)
 *   u32[0x08] = handle      one this model issued (see below)
 *   (every other byte zero, u16[0x14] tag included)
 *
 * The answerable handles are exactly the two this model handed out
 * ({A6700_CP_DMM_HANDLE, +1}, the pool-1 alloc replies and the OSD 0x2001
 * reply): a resolve for any other handle would fabricate an extent the
 * model never allocated, so it trips.
 *
 * Reply, 0x28 bytes: the dmm.ko 0x8020 single-extent layout (section 10.2)
 * with the resolver's type word:
 *
 *   +0x00 u16 type 0x802a     +0x02 s16 result 0
 *   +0x06 u16 tag echo         +0x08 u16 extent count 1
 *   +0x0a u16 raw status 0     +0x0c u32 handle echo
 *   +0x18 u64 extent address   +0x20 u32 extent size
 *
 * The tag echo is the request's u16[0x14] (zero by the byte-exact match).
 * +0x10 stays zero: nothing on the AP side reads it (the resolver reads only
 * the fields listed above), so no unit-type echo is invented.  The extent is
 * A6700_CP_DMM_EXTENT with A6700_CP_DMM_EXT_SIZE, the same values the alloc
 * replies returned, so a resolved handle stays consistent with its alloc
 * inside this model ([A]: the real CP carves per alloc; section 10.2's
 * alternative base + k*0x80000 is not used, for the same reason as the
 * alloc reply).  The size is 0x200000 rather than the first [A] 0x80000
 * because the resolver's caller, interchip_transfer_async, is size-checked
 * against the measured 0x140000-byte OSD transfer (E9249 3.2/5.1); both
 * replies read the one constant, so they cannot drift apart.
 *
 * The reply is a CP->AP asynchronous message published exactly like the
 * cmd-4 / DMM alloc replies: one producer, descriptor at slot(cp_tail_hi)
 * in the AP's real HIGH window, tail +0x2004, flag +0x3CE8, payload from
 * the stub pool through the AP's bank-B pull, doorbell P17.4, and the LOW
 * send-ack first.  The dedupe key is the ring slot (the consume loop
 * advances cp_head_hi once per answered request), never the src qid: the
 * resolver's dynamic id is per-call and the retries are separate requests
 * that must each be answered until one reply lands.
 *
 * Unbounded by design, like the cmd-4 reply: the resolve recurs per frame
 * on the OSD swap path, each request's reply is pulled and receive-acked
 * (retiring its pool buffer), and the 4-buffer message pool bounds the
 * in-flight replies; a runaway is visible in the heartbeat counter.
 *
 * Stage gate: stage 3 only, like the cmd-4 / DMM alloc replies, and
 * requires cp-peer=on like every reply property.  Without cp-icdt-reply=on
 * a 0x2a request keeps today's verdict byte for byte: the alloc matcher's
 * "icdt handle resolve 0x2a: not modelled" cp-dmm TRIPWIRE, no ack, no
 * reply, the request stays queued at slot(head).
 */
#define A6700_CP_ICDT_T_REPLY   0x802AU   /* [O] type the resolver waits for */

/*
 * cp-opt-reply=on: the CP-side answer to the 0x90280964 OptionInstall /
 * TimeManagement service, which today leaves initialize_time_manager blocked
 * forever in osal_rcv_msg_tmo(0x8277096F, -1) behind the frozen ring.
 *
 * Three request shapes are pinned: request A from the stock boot's arrival
 * snapshot (run-cp-arr1 idx 26, byte-identical at send and classify time);
 * request B and is_empty from ELF decode only (libInfraOptionInstall.so via
 * llvm-objdump -d -r, not runtime-observed).  All are len 16, async (waiter
 * 0), src poison 0xA5A5A5A5, and all name the same AP-local reply qid at
 * +0x04:
 *
 *   request A  w0=0x00000100 w1=0x8277096F w2/w3=0
 *              bytes 00 01 00 00 | 6f 09 77 82 | 00*8
 *              OptionInstaller::TimeManagement::initialize_time_manager(uint*)
 *              ELF 0x17044-0x1706c: stp xzr,xzr zeroes 16 bytes, mov w1,#1 /
 *              strb w1,[x0,#1] sets byte[1]=1, str w20,[x0,#4] stores the reply
 *              qid, osal_snd_msg(0x90280964); the caller then blocks.
 *              Erratum: cp-refused-heads-decode.md 6.6 calls this "byte[0]=1";
 *              the store is at [x0,#1] (decoded this session, note unchanged).
 *   request B  w0=0x00000200 w1=0x8277096F w2/w3=0
 *              initialize_time_manager pair 2 (ELF 0x171d8 region,
 *              byte[1]=2); also blocks in osal_rcv_msg_tmo.
 *   is_empty   w0=0x00000301 w1=0x8277096F, w2 carries byte[8] bit 0, w3 the
 *              caller's char at +0xc; is_empty_option_history(char)
 *              (ELF 0x16ba4) is send-only (no osal_rcv_msg), and it names the
 *              same reply qid.  ACK ONLY, never a reply: a reply published for
 *              it would be consumed by the next waiter on 0x8277096F.
 *
 * Replies, as validated by the two receivers [O]:
 *
 *   A (ELF 0x170d4-0x1712c): 12 bytes, s16[+0x02] == 0 (ldrsb; cbz),
 *     u32[+0x04] == 1, u32[+0x08] = the value (stored and logged by the
 *     caller).  +0x00/+0x01 are never checked and stay zero.  The value is
 *     [A] 0: its semantic meaning is [U].
 *   B (ELF 0x17258-0x172c4): 12 bytes zeroed, s16[+0x02] == 0, and
 *     (byte[+0x04] & 0xC1) == 0xC1 -> store 0xC1.  The read is a byte, so the
 *     store is a byte too: a u32 store would zero +0x05..+0x07.  The
 *     receiver's caller also reads u32[+0x08] (ELF 0x172c8) and sums it with
 *     A's value (add at 0x172dc); the zeroed reply keeps that sum equal to
 *     A's value, and the sum's semantic is [U].
 *
 * The reply is published exactly like the cmd-4 and DMM replies: one CP->AP
 * producer (descriptor at slot(cp_tail_hi) in the AP's real HIGH window, tail
 * +0x2004, flag +0x3CE8, payload from the stub pool via the AP's bank-B pull,
 * doorbell P17.4), with m->dst = the request's w1 (the reply qid at +0x04;
 * the descriptor's src is the poison) and m->src = 0x90280964.
 *
 * Stage gate: stage 3 only (same gate as cmd-4 and cp-dmm-reply).  Without
 * the property the 0x90280964 destination keeps today's generic
 * "destination not in the allow-list" refusal; with it, a wrong length, a w1
 * other than 0x8277096F, an unknown w0, or a second A/B (no re-init is
 * modelled) is a visible tripwire with no ack and no reply, and the request
 * stays queued at slot(head).
 */
#define A6700_CP_OPT_QID        0x90280964U   /* [O] OptionInstall/TimeMgmt */
#define A6700_CP_OPT_REQ_LEN    16U           /* [O] */
#define A6700_CP_OPT_REPLY_LEN  12U           /* [O] both receivers read 12+ */
#define A6700_CP_OPT_REPLY_QID  0x8277096FU   /* [O] AP-local, named at +0x04 */
#define A6700_CP_OPT_A          0x00000100U   /* [O] initialize pair 1 */
#define A6700_CP_OPT_B          0x00000200U   /* [O] initialize pair 2 */
#define A6700_CP_OPT_EMPTY      0x00000301U   /* [O] is_empty, send-only */
#define A6700_CP_OPT_VALUE      0U            /* [A]; meaning [U] */

/*
 * cp-capid-reply=on: the CP-side answer to the 0x9004015E capture-ID-table
 * service, which today leaves mpr::capidtbl::Init blocked forever behind the
 * frozen ring (analysis/cp-9004015e-decode.md; run-cp-full1 idx 47).
 *
 * Sender [O]: libmpr.so (SHA-256 95756ae2...) ELF VA 0x10fac8,
 * mpr::capidtbl::SendCapIdTblCommand(uint cmd, ulong *out), called from
 * mpr::capidtbl::Init() 0x110d10 with cmd 0x1000 (call 0x110d60).  Request:
 * len 24, dst 0x9004015E, body {0, cmd, 0, 0, 0, 0} (the stack body is
 * zeroed and only cmd is stored, at +0x04), src = the per-call dynamic id
 * osal_dynamic_id(0x2a, 0x30, &id) = 0x80000000 | (0x30 << 16) | bitmap
 * index (observed 0x803061CC), which is a one-shot reply mailbox: it is
 * stamped as the message src and freed on every exit path.  The send is
 * async, but the same function then blocks in osal_rcv_msg_tmo(src, -1)
 * (0x10fcb8) for every cmd except 0x1003 and 0x1005 (0x10fc34-0x10fc40).
 *
 * Reply, validated by the sender's receiver [O] (0x10fcc4-0x10fd18):
 * destination = the request's src, len 16, body {u32 1, u32 cmd, u64 token}.
 * The receiver hard-checks msg[0] == 1 and msg[1] == cmd (else -1024) before
 * looking at the command:
 *   cmd 0x1000  -> *out = msg[2..3], the opaque CP table token.  It MUST be
 *                  non-zero: with 0 the 16404-byte table block is never
 *                  allocated (0x10e1cc, cmp x23,#0) and capidtbl::Init then
 *                  stores through a null pointer at 0x110da0.  A6700_CP_
 *                  CAPID_TOKEN is a chosen [A] constant, not a decoded CP
 *                  value (what the token is: [U]).
 *   0x1001/0x1002 -> 0x10fcec-0x10fd18: b.ls 0x10fd14, str xzr,[x25], i.e.
 *                  the receiver forces *out = 0 and never reads msg[2..3], so
 *                  the reply token is 0 (not stored, not used).
 *   0x1003/0x1005 -> no wait at all: the transport ack alone frees the send.
 *
 * The reply is published exactly like the cmd-4 / DMM / OPT replies: one
 * CP->AP producer (descriptor at slot(cp_tail_hi) in the AP's real HIGH
 * window, tail +0x2004, flag +0x3CE8, payload from the stub pool through the
 * AP's bank-B pull, doorbell P17.4), with m->dst = the request's src (the
 * one-shot mailbox) and m->src = 0x9004015E.
 *
 * Stage gate: stage 3 only, like the cmd-4 / DMM / OPT replies.  Without the
 * property the 0x9004015E destination keeps today's generic
 * "destination not in the allow-list" refusal, byte for byte.  With it, a
 * wrong length, a body other than {0,cmd,0,0,0,0}, a src outside the 0x8030
 * dynamic-id base, an unknown command, or a 0x1000 attach beyond the
 * modelled bound of 4 (repeated attaches are decoded-idempotent, decode
 * section 13) is a visible tripwire with no ack and no reply, and the
 * request stays queued at slot(head).
 */
#define A6700_CP_CAPID_QID        0x9004015EU   /* [O] mpr::capidtbl, CP 0x1004 */
#define A6700_CP_CAPID_REQ_LEN    24U           /* [O] */
#define A6700_CP_CAPID_REPLY_LEN  16U           /* [O] receiver reads msg[0..3] */
#define A6700_CP_CAPID_SRC_BASE   0x80300000U   /* [O] dynamic-id base 0x30 */
#define A6700_CP_CAPID_ATTACH     0x1000U       /* [O] attach, returns a token */
#define A6700_CP_CAPID_0101       0x1001U       /* [O] table transaction step */
#define A6700_CP_CAPID_0102       0x1002U       /* [O] table transaction step */
#define A6700_CP_CAPID_0103       0x1003U       /* [O] completion, send-only */
#define A6700_CP_CAPID_0105       0x1005U       /* [O] resume step, send-only */
#define A6700_CP_CAPID_TOKEN      1ULL          /* [A] non-zero; real value [U] */

/*
 * cp-capidtbl-reply=on: the CP-side answer to the 0x92850750 capture-ID-table
 * transfer RPC (analysis/cp-92850750-decode.md; run-cp-capid1 idx 49), which
 * otherwise freezes the ring head behind mpr::capidtbl::Init's op-1 send.
 *
 * Sender [O]: five file-local helpers in libmpr.so, in ELF VA order 0x10e2b4
 * (op 1, len 0x1000), 0x10e500 (op 2, len 16), 0x10e6bc (op 3, len 0x1000),
 * 0x10eae4 (op 2 resume, len 16), 0x10ebbc (op 4, len 16), all serialized by
 * the .bss mutex 0x3536b0 and ALL reply-waiting: valloc(0x92850750) ->
 * osal_set_msg_src(0x8285074F) -> osal_snd_msg -> osal_rcv_msg_tmo(-1).
 * The src is the FIXED AP-local qid 0x8285074F (mov w,#0x74f + movk
 * #0x8285,lsl#16; the earlier 0x8285474F reading was a transcription error,
 * decode section 12), never a per-call dynamic id.  Body: {u64 token, u32 op,
 * u16 0, u16 0}; the token is the one the 0x9004015E cmd 0x1000 attach reply
 * delivered (A6700_CP_CAPID_TOKEN); ops 1 and 3 add the five table-header
 * words at +0x10..+0x20, op 3 up to 253 16-byte records after +0x24.  A
 * tree-wide census over usr_full and av-cam.bin found no other producer of
 * this destination in any encoding (decode section 7).
 *
 * Reply [O]: dst = the request's src 0x8285074F, len 24 (the deepest receiver
 * read is u32 +0x14), body {u32 0, u32 acked, u32 0, u32 0, u32 0, u32 0}.
 * NOTHING is validated by the receiver (decode section 4.3): no
 * transport-status read, no msg[0] == 1 analogue, no echoed-op test, no
 * length check, and the osal_rcv_msg_tmo return value is not even tested.
 * Only two words are stored: +0x04 -> block+0x04 (the acked index, echoed
 * back as +0x14 of a later op-1 request) and +0x14 -> the .bss status enum
 * (only == 1 has an observable effect, via GetResumeCapIdTblCreated; 0 =
 * "resume table not created" [A]).  The acked word echoes the request's own
 * u32 +0x14 [A]; every other reply word stays zero [A].
 *
 * The property hard-requires cp-capid-reply=on: the exact-match rule below
 * pins the token that the CAPID attach reply published, so with cp-capid-reply
 * off nothing can ever match (and the boot freezes at 0x9004015E first
 * anyway).
 *
 * Exact-match rule (decode section 9): src == 0x8285074F, token ==
 * A6700_CP_CAPID_TOKEN (zero high half), len 16 with op 2 or 4 and
 * +0x0c..+0x0f zero, or len 0x1000 with op 1 or 3, block[0] == 0x400 at
 * +0x10, and for op 1 the +0x0c..+0x0f index pair zeroed.  The 0x3ff words at
 * +0x14/+0x18/+0x1c are deliberately NOT checked (first-boot-only values,
 * decode section 9: later table operations reuse the same shapes with
 * different end indices), and block[4] at +0x20 is outside the 32-byte read
 * window; the +0x24.. tail of an op-1 request is never written by the sender
 * and is not validated either (decode section 10.1).  Anything else is a
 * visible tripwire with no ack and no reply, and the request stays queued at
 * slot(head).
 *
 * Bound: the five sites are mutex-serialized, but a boot can legitimately
 * need several replies (op 1 at capidtbl::Init, then op-3 chunks and op 2/4
 * later), so the bound trips at the 9th published reply rather than a
 * single-use counter.  Stage 3 only.  Without the property the 0x92850750
 * destination keeps today's generic "destination not in the allow-list"
 * refusal, byte for byte.
 */
#define A6700_CP_CAPIDTBL_QID       0x92850750U  /* [O] capidtbl table RPC */
#define A6700_CP_CAPIDTBL_SRC_QID   0x8285074FU  /* [O] fixed AP-local reply qid */
#define A6700_CP_CAPIDTBL_REQ_LEN   16U          /* [O] ops 2 and 4, header only */
#define A6700_CP_CAPIDTBL_REQ_LONG  0x1000U      /* [O] ops 1 and 3, fixed chunk */
#define A6700_CP_CAPIDTBL_REPLY_LEN 24U          /* [O] deepest receiver read +0x14 */
#define A6700_CP_CAPIDTBL_BODY_RD   32U          /* [I] header + block[0..3] window */
#define A6700_CP_CAPIDTBL_COUNT     0x400U       /* [O] block[0] slot count 1024 */
#define A6700_CP_CAPIDTBL_BOUND     8U           /* [A] 9th reply trips */

/*
 * cp-seq-reply=on: table-driven status-only replies for the two RPC steps of
 * the appFw cold-boot HDMI sequence (sequence_cold_boot::run() ->
 * init_hdmi) that freeze the ring after the capidtbl replies: head
 * 0x92840747 cmd 0x032f (run-cp-capidtbl1), then 0x909A015A cmd 0x0102.
 * Governing document: analysis/cp-seq-rpc-family-decode.md (sections 4, 5.1,
 * 9); it CORRECTS cp-adf-92840747-decode.md: the status word the error
 * mapper reads is u32[+0x08] of the reply, not u32[+0x00], and the
 * 0x909A015A request cmd is 0x0102 with header {0x2500, 0x0102, 0x000c,
 * 0x0001}.
 *
 * Shared reply contract [O] (decode section 5.1): both senders use
 * send_and_wait_cmp_i (appFw FUN_035ad058).  The reply goes to the request's
 * src (a one-shot 0x81CFxxxx scoped qid), at least 12 bytes, the status word
 * read is u32[+0x08], header words +0x00..+0x07 are never validated, and the
 * wait has no timeout.  A zero-filled 12-byte reply passes both receivers
 * (mapper A for 0x92840747: 0 = success; mapper B for 0x909A015A: 0 and 1 =
 * success); a non-zero status such as 0xEFFFFFFF would map to an error and
 * SEQUENCE FATAL ERROR in init_hdmi.
 *
 * The table a6700_cp_seq_rows[] holds exactly two rows and nothing else on
 * these two destinations is answered:
 *   R1 adf_set_hdmi_format (decode 4.1): dst 0x92840747, len 10, bytes
 *      {u16 0x200d, u16 0x032f, u16 0x000a, u16 0x8001, u8 fmt <= 1, u8 0}.
 *   R2 hdmi_set_premium_photo (decode 4.2): dst 0x909A015A, len 12, bytes
 *      {u16 0x2500, u16 0x0102, u16 0x000c, u16 0x0001, u8 mode <= 1, u8 0,
 *      u8 0, u8 0}; the "unset" cache value 2 is never sent.
 *
 * Deliberately REFUSED (tripwire, no ack, no reply), decode sections 6 and
 * 9.1: the data-returning commands 0x92840747 0x0326/0x0327/0x033e/0x033f/
 * 0x0346/0x016a/0x0156/0x0140 and 0x909A015A 0x0203/0x0225 (a zero reply
 * would fabricate peak level / directivity / face-recognition state); the
 * DMM-coupled 0x0329 and 0x0342; the whole 0x909C015B and 0x912F0335
 * services; the send-only and deferred-reply commands; every other command
 * id, length or header word on either destination; and any row-matching
 * request after the per-row bound.
 *
 * Reply shape: len 12, dst = the request's src, src = the row's dst qid,
 * body = 12 zero bytes.  The status word at +0x08 is zero BY the memset of
 * the message buffer: no store is made into the body, so no other word is
 * written either.
 *
 * Bound [A]: each row is answered at most A6700_CP_SEQ_BOUND (4) times; the
 * 5th matching request of a row trips.  The cache byte makes a re-issued
 * identical premium-photo request impossible (decode 4.2) and init_hdmi runs
 * once per boot, so more than a few replies means something is looping.
 * The first trip of each why-class is logged unconditionally.
 *
 * Stage 3 only, like every other reply.  Without the property both
 * destinations keep today's refusal byte for byte (0x92840747: the DMM/ADF
 * tripwire with cp-dmm-reply=on, else the generic one; 0x909A015A: the
 * generic "destination not in the allow-list").
 */
#define A6700_CP_SEQ_HDMI_QID     0x909A015AU   /* [O] HDMI service, CP 0x109A */
#define A6700_CP_SEQ_REPLY_LEN    12U           /* [O] outlen of both senders */
#define A6700_CP_SEQ_BOUND        4U            /* [A] 5th reply per row trips */
#define A6700_CP_SEQ_NROWS        2U

typedef enum {
    A6700_CP_ACT_REFUSE = 0,
    A6700_CP_ACT_ACK,           /* consume + ack (status 0), nothing else */
    A6700_CP_ACT_CMD4,          /* consume + ack + CP->AP message {4, 0} */
    A6700_CP_ACT_DMM,           /* consume + ack + CP->AP 0x8020 alloc reply */
    A6700_CP_ACT_OPT_A,         /* consume + ack + CP->AP 12-byte OPT A reply */
    A6700_CP_ACT_OPT_B,         /* consume + ack + CP->AP 12-byte OPT B reply */
    A6700_CP_ACT_CAPID_1000,    /* consume + ack + CP->AP 16-byte capid token */
    A6700_CP_ACT_CAPID_0102,    /* consume + ack + CP->AP 16-byte {1,cmd,0} */
    A6700_CP_ACT_CAPIDTBL,      /* consume + ack + CP->AP 24-byte capidtbl */
    A6700_CP_ACT_SEQ,           /* consume + ack + CP->AP 12-byte zero reply */
    A6700_CP_ACT_OSD,           /* consume + ack + CP->AP 0x20-byte OSD reply */
    A6700_CP_ACT_OSD_ACK,       /* consume + ack, counted (fire-and-forget) */
    A6700_CP_ACT_ICDT,          /* consume + ack + CP->AP 0x28-byte 0x802a */
    A6700_CP_ACT_ADF016A,       /* consume + ack + CP->AP 0x12-byte 0x016a */
    A6700_CP_ACT_ADF_ASYNC,     /* consume + ack + CP->AP 12-byte 0x1118 */
    A6700_CP_ACT_IMG_SET,       /* consume + ack only (send-only PID set) */
    A6700_CP_ACT_IMG_401C,      /* consume + ack only (send-only 0x401c set) */
    A6700_CP_ACT_IMG_4022,      /* consume + ack only (E9316 send-only 0x4022 set) */
    A6700_CP_ACT_IMG_4023,      /* consume + ack only (E9322 send-only 0x4023 set) */
    A6700_CP_ACT_IMG_4084,      /* consume + ack only (E9327 send-only 0x4084 set) */
    A6700_CP_ACT_IMG_40FB,      /* consume + ack only (send-only 0x40fb set, head 51) */
    A6700_CP_ACT_IMG_QUEUE,     /* consume + ack only (E9310 queue row) */
    A6700_CP_ACT_SVC909A_0127,  /* consume + ack only (E9338 send-only 0x0127) */
    A6700_CP_ACT_ADF_STATUS,    /* consume + ack + CP->AP 12-byte status */
    A6700_CP_ACT_ADF_STATUS_ACK,/* consume + ack only (send-only row ST1) */
    A6700_CP_ACT_SVC909C,       /* consume + ack + CP->AP 16-byte 0x0101 status */
    A6700_CP_ACT_SVC909A,       /* consume + ack + CP->AP 12-byte 0x0109 status */
    A6700_CP_ACT_SVC9284,       /* consume + ack + CP->AP 12-byte 0x0161 status */
    A6700_CP_ACT_SVC0330,       /* consume + ack + CP->AP 12-byte 0x0330 status (E9348) */
    A6700_CP_ACT_SVC033F,       /* consume + ack + CP->AP 24-byte 0x033f system-sound reply (E9362) */
    A6700_CP_ACT_SO10,        /* consume + ack only: send-only 0x92840747 len-10 cmd 0x0142/0x015a/0x0145 */
    A6700_CP_ACT_SVC0165,     /* E9418 PROBE: consume + ack + CP->AP 12-byte 0x0165 zero-status reply */
    A6700_CP_ACT_ACKALL,      /* E9419 PROBE: consume + ack only, any uncontracted async row */
    A6700_CP_ACT_PROBEZ,      /* E9426 PROBE: consume + ack + CP->AP zero-status stand-in reply (r.pz_*) */
    A6700_CP_ACT_VDFTC,        /* consume + ack + CP->AP 0x9059000E cmd 0x1205 reply */
    A6700_CP_ACT_SVC9004,       /* consume + ack + CP->AP 12-byte 0x403d completion */
    A6700_CP_ACT_SVC9004_4037,  /* consume + ack only (E9314 0x4037 send-only) */
    A6700_CP_ACT_VDF020B,       /* consume + ack only: send-only 0x9059000E cmd 0x020b (E9555) */
    A6700_CP_ACT_ZSYNC,         /* E9429 LOOKAHEAD PROBE: consume + ack + family-shaped zero-status reply (r.zs_*) */
    A6700_CP_ACT_FRONT,         /* E9451 LOOKAHEAD: sync 0x90280132, in-place reply + ack */
    A6700_CP_ACT_UDATE_REQ,     /* E9454 LOOKAHEAD: udate cmd 2 to 0x909005C5, ack + 44-byte date reply */
    A6700_CP_ACT_UDATE_DONE,    /* E9454 LOOKAHEAD: udate cmd 4 (send-only done), ack only */
} A6700CpAct;

typedef struct A6700CpReq {
    uint8_t desc[32];
    uint64_t pa, waiter;
    uint32_t len, dst, src, status;
    uint32_t w[4];
    uint8_t raw[32];            /* first payload bytes, for refusal logs */
    uint32_t rawlen;
    const char *why;
    bool tripwire;              /* cp-dmm-reply=on: DMM/ADF refusal, log as such */
    bool opt_tripwire;          /* cp-opt-reply=on: OPT refusal, log as such */
    bool capid_tripwire;        /* cp-capid-reply=on: CAPID refusal, log as such */
    uint32_t capid_cmd;         /* the matched capidtbl command word */
    bool capidtbl_tripwire;     /* cp-capidtbl-reply=on: refusal, log as such */
    uint32_t capidtbl_op;       /* the matched table-transfer op */
    uint32_t capidtbl_acked;    /* the request's +0x14, echoed in the reply */
    bool seq_tripwire;          /* cp-seq-reply=on: refusal, log as such */
    unsigned seq_row;           /* the matched a6700_cp_seq_rows[] index */
    bool osd_tripwire;          /* cp-osd-reply=on: refusal, log as such */
    bool icdt_tripwire;         /* cp-icdt-reply=on: 0x2a refusal, log as such */
    bool adf016a_tripwire;      /* cp-adf-016a-reply=on: 0x016a refusal */
    bool adf_async_tripwire;    /* cp-adf-async=on: 0x0118 refusal */
    bool img_set_tripwire;      /* cp-img-set-ack=on: 0x90030001 refusal */
    unsigned img_set_row;       /* the matched a6700_cp_img_set_rows[] index */
    unsigned imgq_row;          /* the matched a6700_cp_img_queue_rows[] index */
    bool adf_status_tripwire;   /* cp-adf-status-reply=on: ADF status refusal */
    unsigned adf_status_row;    /* the matched a6700_cp_adf_status_rows[] index */
    unsigned pz_kind;           /* E9426 PROBE: matched A6700_CP_PZ_* kind */
    unsigned pz_len;            /* E9426 PROBE: reply length (12 or 28) */
    uint8_t pz_reply[28];       /* E9426 PROBE: the exact reply frame */
    uint32_t pz_cmd;            /* E9426 PROBE: the matched request cmd */
    unsigned zs_len;            /* E9429 PROBE: reply length */
    uint32_t zs_cmd;            /* E9429 PROBE: decoded request cmd */
    const char *zs_fam;         /* E9429 PROBE: family name */
    uint8_t zs_reply[64];       /* E9429 PROBE: the exact reply frame */
} A6700CpReq;

/* E9426 PROBE reply kinds (index into A6700CpStub.probez_n[]). */
#define A6700_CP_PZ_HDMI_010A  0U
#define A6700_CP_PZ_HDMI_0101  1U
#define A6700_CP_PZ_HDMI_0117  2U
#define A6700_CP_PZ_ADF_0329   3U
#define A6700_CP_PZ_ADF_0327   4U
#define A6700_CP_PZ_BOUND(k)   ((k) == A6700_CP_PZ_HDMI_0117 ? 5U : 2U)

static uint64_t a6700_cp_page_pa(unsigned ch, unsigned mode)
{
    return A6700_CP_RING0_PA + ch * A6700_CP_CH_STEP + mode * A6700_CP_MODE_STEP;
}

/* Slot index i (0..61) whose offset inside a window is `woff`, else -1. */
static int a6700_cp_slot_index(uint32_t woff)
{
    unsigned i;

    for (i = 0; i < A6700_CP_RING_N; i++) {
        if (a6700_cp_off(i) == woff) {
            return i;
        }
    }
    return -1;
}

/* Ring page index (2*ch + mode) and offset of a PA inside the four pages. */
static bool a6700_cp_page_of(uint64_t pa, unsigned *pg, uint32_t *woff)
{
    if (pa < A6700_CP_RING0_PA ||
        pa >= A6700_CP_RING0_PA + A6700_CP_NPAGES * A6700_CP_PAGE_SIZE) {
        return false;
    }
    *pg = (pa - A6700_CP_RING0_PA) / A6700_CP_PAGE_SIZE;
    *woff = (pa - A6700_CP_RING0_PA) % A6700_CP_PAGE_SIZE;
    return true;
}

static bool a6700_cp_ap_ram(A6700CpStub *s, uint64_t pa, uint32_t len)
{
    return len <= 0x100000 && pa >= A6700_RAM_BASE && s->ram_size >= len &&
           pa - A6700_RAM_BASE <= s->ram_size - len;
}

/*
 * The only writes the stub makes into the AP's real ring page: a 32-byte
 * descriptor at a slot, a tail word (+4) or a flag word (+0x1CE8), in either
 * window.  AP head words, +0x1CE0/+0x1CE4/+0x3CE0/+0x3CE4 and every other
 * offset are rejected (design §2/§6: an allow-list, not an assertion that
 * would crash the run).
 */
/*
 * The allow-list predicate alone: a 32-byte descriptor at a real slot, or the
 * tail/flag word of either window.  Split out so an inbound link WRITE can be
 * validated in full before any part is applied (all-or-nothing).
 */
static bool a6700_cp_peer_put_ok(uint32_t woff, size_t len)
{
    uint32_t rel = woff >= A6700_CP_SLOTS ? woff - A6700_CP_SLOTS : woff;

    return (len == 32 && a6700_cp_slot_index(rel) >= 0) ||
           (len == 4 && (rel == A6700_CP_LOW_TAIL || rel == A6700_CP_LOW_DONE));
}

static bool a6700_cp_peer_put(A6700CpStub *s, uint64_t page, uint32_t woff,
                              const void *buf, size_t len)
{
    if (!a6700_cp_peer_put_ok(woff, len)) {
        s->bad_writes++;
        error_printf("a6700-cp: BUG: write to AP page PA 0x%" PRIx64
                     "+0x%x len %zu rejected (allow-list: slot, tail, flag)\n",
                     page, woff, len);
        return false;
    }
    address_space_rw(s->as, page + woff, MEMTXATTRS_UNSPECIFIED,
                     (void *)buf, len, true);
    return true;
}

static bool a6700_cp_peer_put32(A6700CpStub *s, uint64_t page, uint32_t woff,
                                uint32_t v)
{
    uint32_t le = cpu_to_le32(v);

    return a6700_cp_peer_put(s, page, woff, &le, 4);
}

/*
 * Producer precondition (read only): nobody but the stub produced into this
 * AP window (AP-visible tail == the stub's private tail) and the ring is not
 * full against the AP's consumer index.
 */
static bool a6700_cp_peer_room(A6700CpStub *s, uint64_t page, bool high,
                               uint32_t cp_tail)
{
    uint32_t base = high ? A6700_CP_SLOTS : 0;
    uint32_t hd, tl;

    a6700_cp_read(s->as, page + base, &hd, 4);
    a6700_cp_read(s->as, page + base + 4, &tl, 4);
    if (hd < A6700_CP_RING_N && tl == cp_tail &&
        (cp_tail + 1) % A6700_CP_RING_N != hd) {
        return true;
    }
    s->room_fail++;
    if (s->room_fail <= 16 || s->room_fail % 100 == 0) {
        error_printf("a6700-cp: peer %s window PA 0x%" PRIx64 ": producer "
                     "precondition failed (AP head=%u tail=%u, cp tail=%u, "
                     "count %u); nothing written\n",
                     high ? "HIGH" : "LOW", page + base, hd, tl, cp_tail,
                     s->room_fail);
    }
    return false;
}

/*
 * Byte-exact match of the decoded pool-1 alloc.  The generic decode keeps only
 * the first 32 payload bytes, which is shorter than the 0x28-byte request, so
 * the full body is read again here.  `*why` names the tripwire class for the
 * refusal log (the type word is in w0 of the same log line).
 */
static bool a6700_cp_dmm_is_alloc(A6700CpStub *s, const A6700CpReq *r,
                                  const char **why)
{
    uint8_t want[A6700_CP_DMM_REQ_LEN] = { 0 };
    uint8_t got[A6700_CP_DMM_REQ_LEN];
    unsigned type;

    if (r->len != A6700_CP_DMM_REQ_LEN) {
        *why = "DMM request len is not 0x28";
        return false;
    }
    a6700_cp_read(s->as, r->pa, got, sizeof(got));
    stw_le_p(want + 0x00, A6700_CP_DMM_T_ALLOC);    /* u16 type 0x20 */
    stl_le_p(want + 0x04, A6700_CP_DMM_UNIT);       /* u32 unit 0x63a */
    stl_le_p(want + 0x0c, 0xffffffffU);             /* u32 timeout -1 */
    stw_le_p(want + 0x14, 0);                       /* u16 tag 0 */
    stw_le_p(want + 0x16, 1);                       /* u16 mode alloc+open */
    if (!memcmp(got, want, sizeof(want))) {
        return true;
    }
    type = lduw_le_p(got);
    if (type == A6700_CP_DMM_T_FREE) {
        *why = "free_core 0x23: teardown request, not modelled";
    } else if (type == A6700_CP_DMM_T_ICDT) {
        *why = "icdt handle resolve 0x2a: not modelled";
    } else if (type == A6700_CP_DMM_T_ALLOC) {
        *why = "alloc 0x20 with bytes other than the decoded unit 0x63a body";
    } else {
        *why = "unmodelled DMM request type";
    }
    return false;
}

/*
 * The decoded reply (dmm.ko .text 0x5488).  The buffer is zeroed first: 0x04,
 * 0x14, 0x1c and 0x24 are never written.  +0x08/+0x0a are u16 fields; a u32
 * store there would zero the handle's low half.
 */
static void a6700_cp_dmm_build_reply(uint8_t out[A6700_CP_DMM_REPLY_LEN],
                                     const A6700CpReq *r, unsigned k)
{
    memset(out, 0, A6700_CP_DMM_REPLY_LEN);
    stw_le_p(out + 0x00, 0x8020);                    /* [O] type | 0x8000 */
    stw_le_p(out + 0x02, 0);                         /* [O] s16 result 0 */
    stw_le_p(out + 0x06, A6700_CP_DMM_TAG0 + k);     /* [A] record tag */
    stw_le_p(out + 0x08, 1);                         /* [O] u16 extent count */
    stw_le_p(out + 0x0a, 0);                         /* [O] u16 raw status */
    stl_le_p(out + 0x0c, A6700_CP_DMM_HANDLE + k);   /* [A] bit 15 set [O] */
    stl_le_p(out + 0x10, ldl_le_p(r->raw + 0x04));   /* [O] unit echo 0x63a */
    stq_le_p(out + 0x18, A6700_CP_DMM_EXTENT);       /* [A]/[I] */
    stl_le_p(out + 0x20, A6700_CP_DMM_EXT_SIZE);     /* [A] */
}

/*
 * Byte-exact match of the decoded icdt handle->extent resolve (type 0x2a,
 * contract comment above).  Like the alloc matcher, the full 0x28-byte body
 * is re-read here because the generic decode keeps only the first 32 bytes.
 * `*why` names the tripwire class for the refusal log.  The handle must be
 * one this model issued (the two pool-1 alloc handles, which the OSD 0x2001
 * reply also carries): a resolve for any other handle would fabricate an
 * extent the model never allocated.
 */
static bool a6700_cp_icdt_is_resolve(A6700CpStub *s, const A6700CpReq *r,
                                     const char **why)
{
    uint8_t want[A6700_CP_DMM_REQ_LEN] = { 0 };
    uint8_t got[A6700_CP_DMM_REQ_LEN];
    uint32_t handle;

    if (r->len != A6700_CP_DMM_REQ_LEN) {
        *why = "DMM request len is not 0x28";
        return false;
    }
    a6700_cp_read(s->as, r->pa, got, sizeof(got));
    if (lduw_le_p(got) != A6700_CP_DMM_T_ICDT) {
        *why = "unmodelled DMM request type";
        return false;
    }
    stw_le_p(want + 0x00, A6700_CP_DMM_T_ICDT);     /* u16 type 0x2a */
    stl_le_p(want + 0x08, ldl_le_p(got + 0x08));    /* the request's handle */
    if (memcmp(got, want, sizeof(want))) {
        *why = "icdt resolve 0x2a with bytes other than the decoded "
               "{u16 0x2a, u32[8] handle, rest zero} body";
        return false;
    }
    handle = ldl_le_p(got + 0x08);
    if (handle == A6700_CP_DMM_HANDLE || handle == A6700_CP_DMM_HANDLE + 1) {
        return true;
    }
    *why = "icdt resolve 0x2a for a handle this model never issued";
    return false;
}

/*
 * The decoded 0x802a resolve reply (contract comment above): the 0x8020
 * single-extent layout with the resolver's type word.  The buffer is zeroed
 * first; the handle echo at +0x0c and the tag echo at +0x06 come from the
 * request's u32[0x08] / u16[0x14] (both inside the 32-byte r->raw window and
 * already byte-validated by the matcher).  +0x10 is never written: nothing
 * on the AP side reads it, so no unit-type echo is invented.  +0x08/+0x0a
 * are u16 fields like the alloc reply's (a u32 store there would zero the
 * handle echo's low half).
 */
static void a6700_cp_icdt_build_reply(uint8_t out[A6700_CP_DMM_REPLY_LEN],
                                     const A6700CpReq *r)
{
    memset(out, 0, A6700_CP_DMM_REPLY_LEN);
    stw_le_p(out + 0x00, A6700_CP_ICDT_T_REPLY);    /* [O] type 0x802a */
    stw_le_p(out + 0x02, 0);                         /* [O] s16 result 0 */
    stw_le_p(out + 0x06, lduw_le_p(r->raw + 0x14)); /* [O] tag echo (0) */
    stw_le_p(out + 0x08, 1);                         /* [O] u16 extent count */
    stw_le_p(out + 0x0a, 0);                         /* [O] u16 raw status */
    stl_le_p(out + 0x0c, ldl_le_p(r->raw + 0x08));   /* [O] handle echo */
    /* +0x10, +0x14, +0x1c, +0x24 stay zero: nothing reads them. */
    stq_le_p(out + 0x18, A6700_CP_DMM_EXTENT);       /* [A] the alloc extent */
    stl_le_p(out + 0x20, A6700_CP_DMM_EXT_SIZE);     /* [A] the alloc size */
}

/*
 * The 12-byte 0x90280964 replies (contract comment above).  The buffer is
 * zeroed first: +0x00/+0x01 are never checked and stay zero.  Reply B's
 * +0x04 is a byte field (ldrb) and only its 0xC1 bits are tested, so a u32
 * store there would write 0x000000C1 and zero +0x05..+0x07.
 */
static void a6700_cp_opt_build_reply(uint8_t out[A6700_CP_OPT_REPLY_LEN],
                                     bool a)
{
    memset(out, 0, A6700_CP_OPT_REPLY_LEN);
    stw_le_p(out + 0x02, 0);                    /* [O] s16 status 0 */
    if (a) {
        stl_le_p(out + 0x04, 1);                /* [O] receiver checks == 1 */
        stl_le_p(out + 0x08, A6700_CP_OPT_VALUE);   /* [A]; meaning [U] */
    } else {
        stb_p(out + 0x04, 0xC1);                /* [O] byte, not a u32 */
    }
}

/*
 * Shape verdict for 0x90280964 with cp-opt-reply=on at stage 3.  Requests A
 * and B are byte-exact (len 16, w1 = reply qid, w2/w3 zero); is_empty is
 * matched on w0/w1 only (its w2/w3 carry the flags and caller char) and is
 * acked, never answered.  Everything else is a named tripwire.
 */
static A6700CpAct a6700_cp_opt_shape(A6700CpStub *s, A6700CpReq *r)
{
    if (r->len != A6700_CP_OPT_REQ_LEN) {
        r->opt_tripwire = true;
        r->why = "OPT 0x90280964 request len is not 16";
        return A6700_CP_ACT_REFUSE;
    }
    if (r->w[1] != A6700_CP_OPT_REPLY_QID) {
        r->opt_tripwire = true;
        r->why = "OPT w1 is not the reply qid 0x8277096F";
        return A6700_CP_ACT_REFUSE;
    }
    if (r->w[0] == A6700_CP_OPT_A && !r->w[2] && !r->w[3]) {
        if (s->opt_a_replies) {
            r->opt_tripwire = true;
            r->why = "second OPT A: one init reply modelled, no re-init";
            return A6700_CP_ACT_REFUSE;
        }
        return A6700_CP_ACT_OPT_A;
    }
    if (r->w[0] == A6700_CP_OPT_B && !r->w[2] && !r->w[3]) {
        if (s->opt_b_replies) {
            r->opt_tripwire = true;
            r->why = "second OPT B: one init reply modelled, no re-init";
            return A6700_CP_ACT_REFUSE;
        }
        return A6700_CP_ACT_OPT_B;
    }
    if (r->w[0] == A6700_CP_OPT_EMPTY) {
        /* send-only producer: an ack frees the send; a reply would be picked
         * up by the next waiter on 0x8277096F (never reply here). */
        return A6700_CP_ACT_ACK;
    }
    r->opt_tripwire = true;
    r->why = "unmodelled OPT 0x90280964 request shape";
    return A6700_CP_ACT_REFUSE;
}

/*
 * The 16-byte 0x9004015E reply (contract comment above).  Zeroed first: only
 * the token case writes +0x08..+0x0f, and the receiver forces *out = 0 for
 * 0x1001/0x1002 without ever reading msg[2..3], so their token stays zero.
 */
static void a6700_cp_capid_build_reply(uint8_t out[A6700_CP_CAPID_REPLY_LEN],
                                       uint32_t cmd)
{
    memset(out, 0, A6700_CP_CAPID_REPLY_LEN);
    stl_le_p(out + 0x00, 1);            /* [O] receiver checks msg[0] == 1 */
    stl_le_p(out + 0x04, cmd);          /* [O] receiver checks msg[1] == cmd */
    if (cmd == A6700_CP_CAPID_ATTACH) {
        /* [A] non-zero: token 0 makes the caller skip its table block and
         * then store through a null pointer (contract comment). */
        stq_le_p(out + 0x08, A6700_CP_CAPID_TOKEN);
    }
}

/*
 * Shape verdict for 0x9004015E with cp-capid-reply=on at stage 3.  Every byte
 * of the 24-byte request is decoded (zeroed body, cmd at +0x04), but the
 * generic decode keeps w[0..3] over 16 bytes only, so the body is read again
 * here to match bytes 0x08..0x17 as well.  Only the 0x8030 base of the
 * per-call dynamic-id src is stable; the low half is a bitmap index.
 */
static A6700CpAct a6700_cp_capid_shape(A6700CpStub *s, A6700CpReq *r)
{
    uint8_t body[A6700_CP_CAPID_REQ_LEN];
    uint32_t cmd;

    if (r->len != A6700_CP_CAPID_REQ_LEN) {
        r->capid_tripwire = true;
        r->why = "CAPID 0x9004015E request len is not 24";
        return A6700_CP_ACT_REFUSE;
    }
    a6700_cp_read(s->as, r->pa, body, sizeof(body));
    cmd = ldl_le_p(body + 0x04);
    if (ldl_le_p(body + 0x00) || ldl_le_p(body + 0x08) ||
        ldl_le_p(body + 0x0c) || ldl_le_p(body + 0x10) ||
        ldl_le_p(body + 0x14)) {
        r->capid_tripwire = true;
        r->why = "CAPID body is not {0,cmd,0,0,0,0} (24 B)";
        return A6700_CP_ACT_REFUSE;
    }
    if ((r->src & 0xFFFF0000U) != A6700_CP_CAPID_SRC_BASE) {
        r->capid_tripwire = true;
        r->why = "CAPID src base is not the 0x8030 reply mailbox";
        return A6700_CP_ACT_REFUSE;
    }
    switch (cmd) {
    case A6700_CP_CAPID_ATTACH:
        /*
         * Repeated attaches are decoded-safe, not a re-init anomaly:
         * the token consumer is idempotent (libmpr 0x10e238 reuses the
         * existing table block, 0x10e254 just overwrites the stored
         * token; cp-9004015e-decode.md 13).  A second mpr::Init in one
         * boot is plausible, and refusing it would freeze the ring at
         * exactly this qid again.  Fail-closed bound: the 5th attach
         * trips (the bound counts published replies) instead of growing
         * without limit.
         */
        if (s->capid_replies >= 4) {
            r->capid_tripwire = true;
            r->why = "CAPID 0x1000 attach #5: bounded at 4, no more";
            return A6700_CP_ACT_REFUSE;
        }
        break;
    case A6700_CP_CAPID_0101:
    case A6700_CP_CAPID_0102:
        /*
         * Both wait for {1, cmd, ...} and discard the token (0x10fd14
         * forces *out = 0), so one act builds both replies.  Unbounded
         * by design: each caller allocates a fresh one-shot reply qid
         * and retires the message on its receive-ack, so the 4-buffer
         * message pool plus the pool slice bounds the run (the attach
         * above is bounded because its token is boot-critical state).
         */
        r->capid_cmd = cmd;
        return A6700_CP_ACT_CAPID_0102;
    case A6700_CP_CAPID_0103:
    case A6700_CP_CAPID_0105:
        /* No osal_rcv_msg_tmo in the sender: the ack alone frees the send. */
        r->capid_cmd = cmd;
        return A6700_CP_ACT_ACK;
    default:
        r->capid_tripwire = true;
        r->why = "unknown CAPID 0x9004015E cmd";
        return A6700_CP_ACT_REFUSE;
    }
    r->capid_cmd = cmd;
    return A6700_CP_ACT_CAPID_1000;
}

/*
 * The 24-byte 0x92850750 reply (contract comment above).  Zeroed first: the
 * receiver copies only +0x04 (the acked index) and +0x14 (the status enum,
 * 0 = "resume table not created" [A]) and validates neither.
 */
static void a6700_cp_capidtbl_build_reply(
        uint8_t out[A6700_CP_CAPIDTBL_REPLY_LEN], uint32_t acked)
{
    memset(out, 0, A6700_CP_CAPIDTBL_REPLY_LEN);
    stl_le_p(out + 0x04, acked);        /* [A] echo of the request's +0x14 */
}

/*
 * Shape verdict for 0x92850750 with cp-capidtbl-reply=on at stage 3
 * (contract comment above).  The length is checked before the body read: the
 * generic decode validated the payload PA for r->len bytes only.  The generic
 * decode also keeps w[0..3] over 16 bytes, so the body is re-read here - 16
 * bytes for the command forms, the first 32 for the 4096-byte table forms
 * (every checked word lives in that window; the record area and the
 * never-written op-1 tail are deliberately not validated).
 */
static A6700CpAct a6700_cp_capidtbl_shape(A6700CpStub *s, A6700CpReq *r)
{
    uint8_t body[A6700_CP_CAPIDTBL_BODY_RD];
    uint32_t op;

    if (r->len != A6700_CP_CAPIDTBL_REQ_LEN &&
        r->len != A6700_CP_CAPIDTBL_REQ_LONG) {
        r->capidtbl_tripwire = true;
        r->why = "CAPIDTBL 0x92850750 request len is not 16 or 4096";
        return A6700_CP_ACT_REFUSE;
    }
    memset(body, 0, sizeof(body));
    a6700_cp_read(s->as, r->pa, body, MIN(r->len, sizeof(body)));
    /* The src is a fixed qid, unlike 0x9004015E's dynamic mailbox. */
    if (r->src != A6700_CP_CAPIDTBL_SRC_QID) {
        r->capidtbl_tripwire = true;
        r->why = "CAPIDTBL src is not the fixed qid 0x8285074F";
        return A6700_CP_ACT_REFUSE;
    }
    if (ldq_le_p(body + 0x00) != A6700_CP_CAPID_TOKEN) {
        r->capidtbl_tripwire = true;
        r->why = "CAPIDTBL token is not the issued capid token";
        return A6700_CP_ACT_REFUSE;
    }
    op = ldl_le_p(body + 0x08);
    if (r->len == A6700_CP_CAPIDTBL_REQ_LEN) {
        if (op != 2U && op != 4U) {
            r->capidtbl_tripwire = true;
            r->why = "CAPIDTBL op is not 2 or 4 for a 16-byte request";
            return A6700_CP_ACT_REFUSE;
        }
        if (ldl_le_p(body + 0x0c)) {
            r->capidtbl_tripwire = true;
            r->why = "CAPIDTBL +0x0c..+0x0f not zero (16 B command)";
            return A6700_CP_ACT_REFUSE;
        }
        r->capidtbl_acked = 0;      /* [A] no +0x14 word in the 16-byte form */
    } else {
        if (op != 1U && op != 3U) {
            r->capidtbl_tripwire = true;
            r->why = "CAPIDTBL op is not 1 or 3 for a 4096-byte request";
            return A6700_CP_ACT_REFUSE;
        }
        if (ldl_le_p(body + 0x10) != A6700_CP_CAPIDTBL_COUNT) {
            r->capidtbl_tripwire = true;
            r->why = "CAPIDTBL block[0] at +0x10 is not 0x400";
            return A6700_CP_ACT_REFUSE;
        }
        if (op == 1U && ldl_le_p(body + 0x0c)) {
            r->capidtbl_tripwire = true;
            r->why = "CAPIDTBL op-1 index pair +0x0c..+0x0f not zero";
            return A6700_CP_ACT_REFUSE;
        }
        /*
         * [A] The acked-index echo.  The 0x3ff first-boot words at
         * +0x14/+0x18/+0x1c are deliberately not pinned here: later table
         * operations reuse the same op shapes with different end indices
         * (decode section 9).
         */
        r->capidtbl_acked = ldl_le_p(body + 0x14);
    }
    r->capidtbl_op = op;
    if (s->capidtbl_replies >= A6700_CP_CAPIDTBL_BOUND) {
        r->capidtbl_tripwire = true;
        r->why = "CAPIDTBL reply #9: bounded at 8, no more";
        return A6700_CP_ACT_REFUSE;
    }
    return A6700_CP_ACT_CAPIDTBL;
}

/*
 * cp-adf-016a-reply=on (E9252): the 0x92840747 cmd 0x016a "panelevf device
 * info" RPC that freezes the AP boot path after the icdt resolves
 * (E9248/E9250: run-cp-icdt1 model.log:483, dst 0x92840747 len 8
 * src 0x81cf61ce payload 0d 20 6a 01 08 00 01 80).
 *
 * Decode (E9250, all [O] from appFw.so): sender ELF 0x34b1c10 builds the
 * 8-byte request on its own stack, pre-zeroes an 0x12-byte out buffer and
 * calls send_and_wait_cmp_i (0x34ad058) with outlen 0x12; the consumer is
 * the registered sequence model::sequence_get_panelevf_device_info (body
 * 0x326d894), which reads the reply as
 *   +0x08 u16 panel_size_x -> property 0x14f1
 *   +0x0a u16 panel_size_y -> property 0x14f2
 *   +0x0c u16 evf_size_x   -> property 0x14f4
 *   +0x0e u16 evf_size_y   -> property 0x14f5
 *   +0x10 u8  panel aspect -> log switch only
 *   +0x11 u8  evf aspect   -> property 0x14f3
 * and reads no status word (the helper copies whatever message arrives).
 * panel_aspect (0x14f0) comes from the guest's own configuration, not from
 * this reply.
 *
 * Provenance of the six values (E9252 section 1): NO captured input carries
 * this geometry as a firmware table. Searched appFw.so (property descriptor
 * table .data.rel.ro 0x499fd9c and its 0x14f0..0x14f6 records), libObj.so,
 * im.elf, av-cam.bin, cpapp-b.bin (including the CP's own
 * MSG_ID_INFRABB_VDF_DISP_GET_DEVICE_INFO handler, cpapp VA 0x694aba, which
 * FORWARDS the same 0x016a command to 0x92840747 instead of holding a
 * table), DmmCfg.bin, SysSound.bin, cxd90057.dtb, Backup.bin and every
 * nflasha*.bin for {720,480,1024,768} as u16/u32 in either order and for
 * the dot/pixel pair constants: zero hits. libDpro_EVF.so and libMpApp.so
 * (the display owner named by libIMDB.so) are absent from the extraction.
 * The values are therefore [A] DOCUMENTED, from Sony's published
 * ILCE-6700 specification, converted from dots to a pixel grid by the RGB
 * (three-subpixel) dot arithmetic the consumer's u16 fields require:
 *   - EVF: 2,359,296 dots, type "1.0 cm (0.39 type) electronic viewfinder
 *     (XGA OLED)" -> 2,359,296 / 3 = 786,432 = 1024 x 768 pixels.
 *   - LCD: 1,036,800 dots, "7.5 cm (3.0-type) type TFT" (3:2 monitor) ->
 *     1,036,800 / 3 = 345,600 = 720 x 480 pixels.
 * Units: pixels (not dots); both fit the u16 reply fields and the "%dx%d"
 * log. The rejected candidates are the dot/pixel neighbours 921,600
 * (640x480x3) and 2359296/786432, none of which matches the published dot
 * counts above.
 *
 * Aspect enum [O] (consumer log switch .rodata 0x4081e4c/0x4081e50, format
 * strings 0x4081e84..0x4082035): 0 NONE, 1 4:3, 2 16:9, 3 3:2; the sender's
 * clamp tables .rodata 0x40a5ec8/0x40a5ecc pass 0..3 through and clamp
 * anything else to 1, so only real classes can be sent. Chosen per grid
 * [I]: panel 720x480 = 3:2 -> 3 (log-only byte), EVF 1024x768 = 4:3 -> 1
 * (published as evf_aspect 0x14f3; the alternative, the 3:2 finder image
 * area, is not what this device-capability query reports and is not used).
 *
 * Exact-match rule: dst 0x92840747, len 8, w0 0x016A200D, w1 0x80010008.
 * The two header words cover all eight payload bytes (0d 20 6a 01 08 00 01
 * 80), and len 8 forbids any extra byte, so the match is byte-exact with no
 * AP DRAM re-read needed (r->raw holds all 8 bytes). Any other 0x92840747
 * shape keeps the existing verdict: cp-seq-reply's tripwire when that flag
 * is on, else the unchanged generic/ADF refusal.
 *
 * Reply shape: len 0x12, dst = the request's src (the one-shot 0x81CFxxxx
 * scoped qid), src = 0x92840747, body zeroed first, then the six fields
 * above; +0x00..+0x07 stay zero (never read by this caller).
 *
 * Bound [A]: at most A6700_CP_ADF016A_BOUND (8) replies; the 9th matching
 * request trips visibly. The sender itself never retries (parked in
 * osal_rcv_msg_tmo(-1)), so a repeating request means the enclosing sequence
 * is re-running.
 *
 * Stage 3 only, needs cp-peer=on. Without the property 0x92840747 keeps the
 * cp-seq / generic / ADF verdict byte for byte.
 */
#define A6700_CP_ADF016A_REQ_LEN    8U
#define A6700_CP_ADF016A_REPLY_LEN  0x12U
#define A6700_CP_ADF016A_W0         0x016A200DU  /* u16 0x200d | 0x016a << 16 */
#define A6700_CP_ADF016A_W1         0x80010008U  /* u16 0x0008 | 0x8001 << 16 */
#define A6700_CP_ADF016A_BOUND      8U           /* [A] 9th reply request trips */
/* [A] Sony ILCE-6700 spec: 1,036,800 dots / 3 = 345,600 = 720 x 480 LCD */
#define A6700_CP_PANEL_SIZE_X       720U
#define A6700_CP_PANEL_SIZE_Y       480U
#define A6700_CP_PANEL_ASPECT       3U           /* [I] 3:2 from 720x480 */
/* [A] Sony ILCE-6700 spec: 2,359,296 dots / 3 = 786,432 = 1024 x 768 EVF */
#define A6700_CP_EVF_SIZE_X         1024U
#define A6700_CP_EVF_SIZE_Y         768U
#define A6700_CP_EVF_ASPECT         1U           /* [I] 4:3 from 1024x768 */

static bool a6700_cp_adf016a_is_request(const A6700CpReq *r)
{
    return r->dst == A6700_CP_ADF_QID &&
           r->len == A6700_CP_ADF016A_REQ_LEN &&
           r->rawlen >= A6700_CP_ADF016A_REQ_LEN &&
           r->w[0] == A6700_CP_ADF016A_W0 &&
           r->w[1] == A6700_CP_ADF016A_W1;
}

/*
 * The 0x12-byte reply (contract above). Zeroed first: +0x00..+0x07 and any
 * byte the contract does not name stay zero. u16 stores are used for the
 * four size fields because the caller reads ldrh at +0x08/+0x0a/+0x0c/+0x0e
 * and takes +0x10/+0x11 as separate bytes after the u16 at +0x0e.
 */
static void a6700_cp_adf016a_build_reply(uint8_t out[A6700_CP_ADF016A_REPLY_LEN])
{
    memset(out, 0, A6700_CP_ADF016A_REPLY_LEN);
    stw_le_p(out + 0x08, A6700_CP_PANEL_SIZE_X);    /* [A] panel x, pixels */
    stw_le_p(out + 0x0a, A6700_CP_PANEL_SIZE_Y);    /* [A] panel y, pixels */
    stw_le_p(out + 0x0c, A6700_CP_EVF_SIZE_X);      /* [A] EVF x, pixels */
    stw_le_p(out + 0x0e, A6700_CP_EVF_SIZE_Y);      /* [A] EVF y, pixels */
    stb_p(out + 0x10, A6700_CP_PANEL_ASPECT);       /* [I] 3:2, log-only */
    stb_p(out + 0x11, A6700_CP_EVF_ASPECT);         /* [I] 4:3, property */
}

/*
 * cp-adf-async=on (E9267; contract E9251 section 9 row AS1): the 0x92840747
 * cmd 0x0118 "vdf_set_panel_out" request and its 0x1118 completion.  This is
 * the row the AP boot head reaches after the 0x016a panelevf reply (E9252
 * section 8): dst 0x92840747 len 22 src 0x81cf6194 payload
 * 0d 20 18 01 16 00 01 80 03 01 ... (E9259 section 9, run-cp-aspm8
 * model.log:498).
 *
 * Decode (E9251 sections 4.1-4.6, all [O] from appFw.so):
 *   - two senders build the 22-byte request: vdf_set_panel_out (ELF
 *     0x34b81d8, wrapper 0x3494384) and a second display-off sender (ELF
 *     0x34b848c, wrapper 0x34943c4).  Both call the send-only helper
 *     FUN_035acb20 (ELF 0x34acb20), which stamps src = DAT_142640f8 (the
 *     long-lived dynamic qid of the ADF worker thread) and does NOT wait;
 *     neither allocates a scoped reply qid.
 *   - thread A (infra_wrapper_bb::detail::task_main, ELF 0x34ba668) is the
 *     only class-0x200d consumer on that qid.  Its 0x1118 arm reads exactly
 *     three things: u16[+0x00] == 0x200d, u16[+0x02] == 0x1118 and
 *     u32[+0x08] (mapped through mapper C, 0 -> 0), then decrements its
 *     outstanding counter and posts the AP-local event 0xb6.  It does not
 *     read the length word, the flags word or any other body byte.
 *   - the request still needs the LOW send-ack (status 0) that retires the
 *     AP's send slot; the completion is a normal CP->AP HIGH message that
 *     the AP retires with its own receive-ack (E9251 section 4.7).
 *
 * Request match (E9251 section 9.1 row AS1; the union of both senders):
 *   dst == 0x92840747, len == 22, rawlen >= 22,
 *   w[0] == 0x0118200D (0d 20 18 01), w[1] == 0x80010016 (16 00 01 80),
 *   raw[8] == 0x03, raw[9] <= 1, raw[10] <= 1, raw[9] + raw[10] <= 1,
 *   raw[0x0b..0x10] == 0, raw[0x11] <= 2, raw[0x12] <= 2, raw[0x13] <= 1,
 *   raw[0x14] <= 2, raw[0x15] <= 1.
 * len 22 caps rawlen at the whole body, so the match is byte-exact with no
 * AP DRAM re-read (A6700CpReq.raw holds the first 32 payload bytes).
 *
 * Completion [O layout, [A] the two unread header words]: 12 bytes
 *   0d 20 18 11 0c 00 01 80 00 00 00 00
 * +0x00 u16 0x200d, +0x02 u16 0x1118, +0x04 u16 0x000c [A] length (the AP
 * reads no length), +0x06 u16 0x8001 [A] mirror of the request header (the
 * AP reads no flags), +0x08 u32 0 [A] "CP accepted", the only payload word
 * the AP reads (mapper C 0 -> 0).  Nothing is echoed from the request body
 * and no CP-side value is invented.
 *
 * Ordering, dedupe and bound (E9251 section 9.3): the shared publisher writes
 * the LOW ack first and the HIGH completion second; cp_head_hi advances only
 * after both succeed, so a room-failure retry re-acks idempotently and never
 * publishes a second completion for the same consumed descriptor.  Bound [A]:
 * A6700_CP_ADF_ASYNC_BOUND (16) completions per boot; the 17th matching
 * request trips visibly.  The sender never retries (it is send-only), so more
 * than a few means the enclosing display sequence re-ran.
 *
 * The optional 0x0148 mode-1 (0x1148) AS2 row is deliberately NOT implemented
 * in this round (it is not on the current boot head).
 *
 * Stage 3 only, needs cp-peer=on.  Without the property every 0x92840747 shape
 * keeps the existing verdict byte for byte, including the cp-seq tripwire for
 * this exact request.
 */
#define A6700_CP_ADF_ASYNC_REQ_LEN      22U
#define A6700_CP_ADF_ASYNC_REPLY_LEN    12U
#define A6700_CP_ADF_ASYNC_W0           0x0118200DU /* 0d 20 18 01 */
#define A6700_CP_ADF_ASYNC_W1           0x80010016U /* 16 00 01 80 */
#define A6700_CP_ADF_ASYNC_BODY8        0x03U       /* [O] constant */
#define A6700_CP_ADF_ASYNC_CMP_CLASS    0x200DU     /* [O] class word */
#define A6700_CP_ADF_ASYNC_CMP_CMD      0x1118U     /* [O] completion cmd */
#define A6700_CP_ADF_ASYNC_CMP_LEN      0x000cU     /* [A] 12, unread */
#define A6700_CP_ADF_ASYNC_CMP_FLAGS    0x8001U     /* [A] mirror, unread */
#define A6700_CP_ADF_ASYNC_STATUS       0U          /* [A] CP accepted */
#define A6700_CP_ADF_ASYNC_BOUND        16U         /* [A] 17th sighting trips */

static bool a6700_cp_adf_async_is_request(const A6700CpReq *r)
{
    unsigned b;

    if (r->dst != A6700_CP_ADF_QID ||
        r->len != A6700_CP_ADF_ASYNC_REQ_LEN ||
        r->rawlen < A6700_CP_ADF_ASYNC_REQ_LEN ||
        r->w[0] != A6700_CP_ADF_ASYNC_W0 ||
        r->w[1] != A6700_CP_ADF_ASYNC_W1 ||
        r->raw[8] != A6700_CP_ADF_ASYNC_BODY8 ||
        r->raw[9] > 1 || r->raw[10] > 1 ||
        (unsigned)r->raw[9] + r->raw[10] > 1) {
        return false;
    }
    /* raw[0x0b..0x10] are zero in both senders. */
    for (b = 0x0b; b <= 0x10; b++) {
        if (r->raw[b] != 0) {
            return false;
        }
    }
    return r->raw[0x11] <= 2 && r->raw[0x12] <= 2 && r->raw[0x13] <= 1 &&
           r->raw[0x14] <= 2 && r->raw[0x15] <= 1;
}

/*
 * The 12-byte 0x1118 completion (contract above).  Every u16 store is used
 * for the header words because the AP reads u16[+0x00] and u16[+0x02], and
 * the single u32 status store sits at +0x08 - the only payload word thread A
 * reads.  memset first so no unnamed byte is left uninitialised.
 */
static void a6700_cp_adf_async_build_completion(
    uint8_t out[A6700_CP_ADF_ASYNC_REPLY_LEN])
{
    memset(out, 0, A6700_CP_ADF_ASYNC_REPLY_LEN);
    stw_le_p(out + 0x00, A6700_CP_ADF_ASYNC_CMP_CLASS);
    stw_le_p(out + 0x02, A6700_CP_ADF_ASYNC_CMP_CMD);
    stw_le_p(out + 0x04, A6700_CP_ADF_ASYNC_CMP_LEN);
    stw_le_p(out + 0x06, A6700_CP_ADF_ASYNC_CMP_FLAGS);
    stl_le_p(out + 0x08, A6700_CP_ADF_ASYNC_STATUS);
}

/*
 * cp-img-set-ack=on (E9270; contract section 8): the 0x90030001 send-only
 * imaging parameter set the AP boot head reaches after the 0x0118 ack
 * (E9267 section 9).  The live request is
 *   dst 0x90030001, len 12, src 0x80020002,
 *   w0 0x40B80005, w1 0, w2 0
 * = {u16 0x0005 TYPE_PARAM_SET, u16 0x40b8 PID_SET_EE_FRAME_RATE_MODE_BY_EVF,
 *    u32 0, u32 0}.
 *
 * Sender and consumer (E9270 sections 4 and 5, all [O]): sequence_display_setup
 * ::run() builds the body and calls execute_infra_cmd_i with a NULL reply
 * buffer and reply length 0, so nothing waits and no future is created; the
 * helper only sends.  The descriptor therefore has no waiter (the classifier's
 * async path), and src 0x80020002 is the AP imaging thread's own long-lived
 * receive queue, not a one-shot reply mailbox (the two ids are a source/
 * destination pair the CP also uses in the opposite direction).  The AP reads
 * no answer on this boot path, so the faithful model action is consume + ring
 * ack: no reply is invented, nothing is published to 0x80020002.
 *
 * Exact rows (E9270 section 8.2; common predicate dst/len/rawlen/src and
 * TYPE_PARAM_SET at w0[0..15], then the PID at w0[16..31] and w1/w2 exact):
 *   IMG-0  0x40b8 / 0x00000000 / 0x00000000   this round's live request
 *   IMG-1  0x40b8 / 0x00000000 / 0x00000001   same PID, sel == 0 [I]
 *   IMG-2  0x402a / 0x80000001 / 0x00000001   PID_SET_DISP_RESOLUTION
 *   IMG-3  0x40af / 0x00000000 / 0x00000000   PID_SET_STILL_EE_FRAME_RATE_MODE
 * IMG-2/IMG-3 are exact for the E9270 receipt only: their payload words are
 * display-configuration-derived, so a second boot with a different display
 * configuration must be allowed to trip before they are widened.
 *
 * Anything else on 0x90030001 (another TYPE_PARAM_* type, PID, src or length)
 * is a named cp-img-set TRIPWIRE: no ack, the request stays queued.
 *
 * Ordering (E9270 section 8.3): ack -> nothing.  There is no ack-before-
 * completion pair; the per-row counter increments after the ack write
 * succeeds, and cp_head_hi advances only then (one head advance per consumed
 * descriptor is the dedupe).
 *
 * Bound [A]: A6700_CP_IMG_SET_BOUND (8) per row, three-plus-one separate
 * counters so a legitimate display_setup re-run cannot consume another row's
 * budget; the 9th exact match of a row is a named tripwire with no ack.
 *
 * Stage 3 only, needs cp-peer=on.  With the property off (or the stage below
 * 3) the request keeps the byte-identical generic refusal.
 */
#define A6700_CP_IMG_SET_QID        0x90030001U
#define A6700_CP_IMG_SET_SRC        0x80020002U /* AP imaging thread's inbox */
#define A6700_CP_IMG_SET_LEN        12U
#define A6700_CP_IMG_SET_TYPE       0x0005U     /* TYPE_PARAM_SET */
#define A6700_CP_IMG_SET_NROWS      4U
#define A6700_CP_IMG_SET_BOUND      8U          /* [A] 9th row match trips */

typedef struct A6700CpImgSetRow {
    const char *name;           /* log name, IMG-0..IMG-3 */
    const char *bound_why;      /* named tripwire when this row is over budget */
    uint16_t pid;               /* u16 at +0x02 (w0 >> 16) */
    uint32_t w1, w2;            /* exact +0x04 and +0x08 words */
} A6700CpImgSetRow;

static const A6700CpImgSetRow a6700_cp_img_set_rows[A6700_CP_IMG_SET_NROWS] = {
    {   /* E9270 section 8.2, the live request of run-cp-adfasync2 */
        .name = "IMG-0",
        .bound_why = "IMG-0 (0x40b8 w2=0): bounded at 8 acks, no more",
        .pid = 0x40b8,          /* PID_SET_EE_FRAME_RATE_MODE_BY_EVF */
        .w1 = 0x00000000U,
        .w2 = 0x00000000U,
    },
    {   /* decoded, never observed on a boot [I] */
        .name = "IMG-1",
        .bound_why = "IMG-1 (0x40b8 w2=1): bounded at 8 acks, no more",
        .pid = 0x40b8,
        .w1 = 0x00000000U,
        .w2 = 0x00000001U,
    },
    {   /* E9270 section 4.5: PID_SET_DISP_RESOLUTION, this configuration */
        .name = "IMG-2",
        .bound_why = "IMG-2 (0x402a): bounded at 8 acks, no more",
        .pid = 0x402a,
        .w1 = 0x80000001U,
        .w2 = 0x00000001U,
    },
    {   /* E9270 section 4.5: PID_SET_STILL_EE_FRAME_RATE_MODE */
        .name = "IMG-3",
        .bound_why = "IMG-3 (0x40af): bounded at 8 acks, no more",
        .pid = 0x40af,
        .w1 = 0x00000000U,
        .w2 = 0x00000000U,
    },
};

/*
 * Exact-row matcher: returns the a6700_cp_img_set_rows[] index or -1.  len 12
 * caps rawlen at the whole body, so the predicate is byte-exact with no AP
 * DRAM re-read (A6700CpReq.raw holds the first 32 payload bytes).
 */
static int a6700_cp_img_set_row(const A6700CpReq *r)
{
    unsigned i;

    if (r->dst != A6700_CP_IMG_SET_QID ||
        r->len != A6700_CP_IMG_SET_LEN ||
        r->rawlen < A6700_CP_IMG_SET_LEN ||
        r->src != A6700_CP_IMG_SET_SRC ||
        (r->w[0] & 0xFFFFU) != A6700_CP_IMG_SET_TYPE) {
        return -1;
    }
    for (i = 0; i < A6700_CP_IMG_SET_NROWS; i++) {
        if ((r->w[0] >> 16) == a6700_cp_img_set_rows[i].pid &&
            r->w[1] == a6700_cp_img_set_rows[i].w1 &&
            r->w[2] == a6700_cp_img_set_rows[i].w2) {
            return (int)i;
        }
    }
    return -1;
}

/*
 * cp-img-set-dispres0=on (needs cp-img-set-ack=on; default off): IMG-4, the
 * PID_SET_DISP_RESOLUTION set with w2 = 0.  IMG-2 above is exact for the E9270
 * receipt (w2 = 1); the comment there asks that a boot with a different display
 * configuration be allowed to trip before the row is widened.  A boot that
 * loads the stored settings is such a boot:
 *
 *   [O] the body's w2 byte is written by set_disp_resolution_i (appFw ELF VA
 *       0x34e29fc; its assertion string names the signature) from
 *       (display_quality, usb_power_state, battery_inserted, power_supply_type,
 *       display_output).  Every path writes 0 or 1, or asserts.
 *   [O] With display_output != 2, power_supply_type != 1 and not (battery 0 and
 *       USB power 1), display_quality 1 gives 0 and display_quality 0 gives 1.
 *   [O] display_quality is read from the .bss global 0x8d3d990 (pointer getter
 *       0x2f81bb8).  Its Backup id is BKID_APP_setting_display_quality = 0x47d,
 *       key 0x02cf047d, the same module as BKID_APP_setting_file_format
 *       0x1fe = key 0x02cf01fe.
 *   [O] The value names are DISPLAY_QUALITY_HIGH, _STANDARD, _INVALID; the
 *       owner's camera shows "Standard" and its Backup stores 1 at 0x02cf047d.
 *   [I] A boot that skips the bulk settings read leaves the global at 0 (High)
 *       and sends w2 = 1 (the E9270 body); one that loads them sends w2 = 0 for
 *       a Standard camera.
 *
 * Same send-only contract as IMG-0..IMG-3: ring ack only, nothing published.
 * Bound [A]: A6700_CP_IMG_SET_BOUND on its own counter.  With the property off,
 * the request keeps the byte-identical "not one of the four decoded" refusal.
 */
#define A6700_CP_IMG_SET_DISPRES0_ROW A6700_CP_IMG_SET_NROWS /* img_set_row */

static const A6700CpImgSetRow a6700_cp_img_set_dispres0_row = {
    .name = "IMG-4",
    .bound_why = "IMG-4 (0x402a w2=0): bounded at 8 acks, no more",
    .pid = 0x402a,              /* PID_SET_DISP_RESOLUTION */
    .w1 = 0x80000001U,
    .w2 = 0x00000000U,
};

static bool a6700_cp_img_set_is_dispres0(const A6700CpReq *r)
{
    return r->dst == A6700_CP_IMG_SET_QID &&
           r->len == A6700_CP_IMG_SET_LEN &&
           r->rawlen >= A6700_CP_IMG_SET_LEN &&
           r->src == A6700_CP_IMG_SET_SRC &&
           (r->w[0] & 0xFFFFU) == A6700_CP_IMG_SET_TYPE &&
           (r->w[0] >> 16) == a6700_cp_img_set_dispres0_row.pid &&
           r->w[1] == a6700_cp_img_set_dispres0_row.w1 &&
           r->w[2] == a6700_cp_img_set_dispres0_row.w2;
}

/*
 * cp-adf-img401c=on (E9307; needs cp-adf-status-reply=on and cp-img-set-ack=on,
 * stage 3): the second 0x90030001 imaging PID set the AP boot head reaches, the
 * pid 0x401c row the E9305 run froze on (run-9004-svc-on-b/model.log:617/620).
 * Live request (len 12, src 0x80020002):
 *   05 00 1c 40 03 00 00 80 00 00 00 00
 * = {u16 0x0005 TYPE_PARAM_SET, u16 0x401c PID_SET_SHUT_DRIVE,
 *    u32 0x80000003, u32 0}.
 *
 * Decode (:8090 read-only, E9307 sections 3.1/3.2):
 *   The id 0x401c is registered as PID_SET_SHUT_DRIVE by the appFw id table
 *   (Ghidra 0x1995bf0/0x1995bf8: adrp/add 0x41b3869 "PID_SET_SHUT_DRIVE" then
 *   mov w1,#0x401c; bl 0x35d3674).
 *   The only sender is FUN_035fe984, whose own assert names it
 *   infra_wrapper_imaging::detail::set_shut_drive(const set_shut_drive_in_t&,
 *   set_shut_drive_out_t&).  It writes +0x00 = 5, +0x02 = 0x401c,
 *   +0x04 = in[0], +0x08 = in[1] & 0xff, +0x09 = (in[2] == 1), and calls
 *   execute_infra_cmd_i FUN_035f2360(0x90030001, body, 0xc, 0, 0, 0) with a
 *   NULL reply buffer and reply length 0.  That is the send-only mode: no
 *   future, no pid key, no wait.  The output struct is written 0
 *   unconditionally and its only caller FUN_0356796c (a table entry at
 *   0x4f42f90, config words +0x1bc/+0x1c0/+0x1c4) ignores it.
 *   So E9270/E9274's send-only classification stands for this pid as well:
 *   the AP never reads an answer, and the E9305 stop is the model's own
 *   refusal to consume the row, not a missing completion.
 *
 * CP side (:8089 read-only, E9307 section 3.3): the E9270 census still holds -
 *   cpapp-b.bin forms 0x90030001 as a source stamp (22 set_msg_src sites) and
 *   as four source compares, and never as a blocking receive or a send target.
 *   No CP code forms the pid 0x401c as a code immediate; the four movw hits are
 *   data addresses (0x17b401c, 0xe50024).  The CP's parameter-id attribute
 *   table at 0xd718c0 lists {attribute 1, pid 0x401c} at 0xd71908, the same
 *   attribute as the E9274 rows, so the CP's own image of the row is "settable
 *   parameter", not a request with a reply.  The dispatch that stores it stays
 *   [U] (E9270 section 6.2); no completion is invented.
 *
 * Strict matcher: len 12, rawlen >= 12, src 0x80020002, header 05 00 1c 40,
 * and the observed body words exactly (w1 0x80000003, w2 0).
 * Action: the shared LOW ack only, no reply and no CP->AP message.
 * Bound [A]: 8 acks; the 9th exact match, a wrong body on the same pid and a
 * different length are named cp-img-set tripwires with no ack.  With the
 * property off the row falls through to the E9274 matcher and keeps the
 * byte-identical "not one of the four decoded TYPE_PARAM_SET rows" refusal of
 * run-9004-svc-on-b/model.log:620.
 */
#define A6700_CP_IMG401C_PID         0x401cU     /* [O] PID_SET_SHUT_DRIVE */
#define A6700_CP_IMG401C_W1          0x80000003U /* [O] observed in[0] */
#define A6700_CP_IMG401C_W2          0x00000000U /* [O] observed +0x08 */
#define A6700_CP_IMG401C_BOUND       8U          /* [A] 9th match trips */

static bool a6700_cp_img401c_is_request(const A6700CpReq *r)
{
    return r->dst == A6700_CP_IMG_SET_QID &&
           r->len == A6700_CP_IMG_SET_LEN &&
           r->rawlen >= A6700_CP_IMG_SET_LEN &&
           r->src == A6700_CP_IMG_SET_SRC &&
           r->raw[0] == 0x05U && r->raw[1] == 0x00U &&
           r->raw[2] == 0x1cU && r->raw[3] == 0x40U &&
           r->w[1] == A6700_CP_IMG401C_W1 &&
           r->w[2] == A6700_CP_IMG401C_W2;
}

/*
 * cp-adf-img4022=on (E9316; needs cp-adf-status-reply=on and cp-img-set-ack=on,
 * stage 3): the 0x90030001 pid 0x4022 row that the E9314 boot froze on at head
 * 39 (run-9314-on-b, E9314 section 3).  Live request (len 32, src 0x80020002):
 *   05 00 22 40 0c 00 00 80 00 00 40 01 f0 ...
 * = {u16 0x0005 TYPE_PARAM_SET, u16 0x4022 (AF area), u32 0x8000000c,
 *    u32 0x01400000, ...}; w0 = 0x40220005, w1 = 0x8000000c, w2 = 0x01400000.
 *
 * Decode [O] (read-only Ghidra, E9316 section 3): the only writer of this body
 *   is set_af_area_i FUN_035e6840, reached through the aggregate builder
 *   FUN_035f2680 (0x9f8-byte buffer) and sent by FUN_035f2360(0x90030001, buf,
 *   0x9f8, 0, 0, 0) with a NULL reply buffer.  The helper only enqueues via
 *   osal_snd_msg and does not wait.  The 0x140/0xf0 words in the body are
 *   read as the AF frame centre [I].  Bytes after w2 are not pinned, so only
 *   w0/w1/w2 are compared; the CP-side handler stays [U].
 *
 * Strict matcher: dst 0x90030001, len exact (32), rawlen >= 32, src 0x80020002,
 *   header 05 00 22 40, and the observed w1 (0x8000000c) and w2 (0x01400000).
 * Action: the shared LOW ack only, no reply and no CP->AP message.
 * Bound [A]: 8 acks; the 9th exact match, a wrong body on the same pid and a
 *   different length are named cp-img-set tripwires with no ack.  With the
 *   property off the row falls through to the queue matcher and keeps the
 *   byte-identical "not one of the four decoded TYPE_PARAM_SET rows" refusal.
 */
#define A6700_CP_IMG4022_PID         0x4022U     /* [O] AF area set */
#define A6700_CP_IMG4022_LEN         32U         /* [O] observed len */
#define A6700_CP_IMG4022_W1          0x8000000cU /* [O] observed in[0] word */
#define A6700_CP_IMG4022_W2          0x01400000U /* [O] observed +0x08 word */
#define A6700_CP_IMG4022_BOUND       8U          /* [A] 9th match trips */

static bool a6700_cp_img4022_is_request(const A6700CpReq *r)
{
    return r->dst == A6700_CP_IMG_SET_QID &&
           r->len == A6700_CP_IMG4022_LEN &&
           r->rawlen >= A6700_CP_IMG4022_LEN &&
           r->src == A6700_CP_IMG_SET_SRC &&
           r->raw[0] == 0x05U && r->raw[1] == 0x00U &&
           r->raw[2] == 0x22U && r->raw[3] == 0x40U &&
           r->w[1] == A6700_CP_IMG4022_W1 &&
           r->w[2] == A6700_CP_IMG4022_W2;
}

/*
 * cp-adf-img4023=on (E9322; needs cp-adf-status-reply=on and cp-img-set-ack=on,
 * stage 3): the 0x90030001 pid 0x4023 row that the cp-adf-img4022 boot freezes
 * on at head 41 (E9317 section 4).  Live request (len 12, src 0x80020002):
 *   05 00 23 40 0d 00 00 80 03 00 00 00
 * = {u16 0x0005 TYPE_PARAM_SET, u16 0x4023, u32 0x8000000d, u32 0x00000003};
 * w0 = 0x40230005, w1 = 0x8000000d, w2 = 0x00000003.
 *
 * Decode [O] (read-only Ghidra on appFw.so, E9322 section 2): the sender is
 *   FUN_03600608 (one caller FUN_035995c4).  It writes the header 0x40230005,
 *   fills the body through FUN_035d8600 (set_af_mode_i; the focus-mode case
 *   with param_3 == 0 stores mode 3 at body+8), records a trace entry through
 *   FUN_0371766c(0x4023, buf, 4) (a log record, no wait), and sends
 *   FUN_035f2360(0x90030001, buf, 0xc, 0, 0, 0) with a NULL reply buffer,
 *   then stores 0 to its status out-parameter.  The generic send only
 *   enqueues when the reply buffer is NULL, so the row is send-only [I].
 *
 * Strict matcher: dst 0x90030001, len exact (12), rawlen >= 12, src 0x80020002,
 *   header 05 00 23 40, and the observed w1 (0x8000000d) and w2 (0x00000003).
 * Action: the shared LOW ack only, no reply and no CP->AP message.
 * Bound [A]: 8 acks; the 9th exact match, a wrong body on the same pid and a
 *   different length are named cp-img-set tripwires with no ack.  With the
 *   property off the row falls through to the queue matcher and keeps the
 *   byte-identical refusal.
 */
#define A6700_CP_IMG4023_PID         0x4023U     /* [O] mode set (set_af_mode_i) */
#define A6700_CP_IMG4023_LEN         12U         /* [O] observed len */
#define A6700_CP_IMG4023_W1          0x8000000dU /* [O] observed in[0] word */
#define A6700_CP_IMG4023_W2          0x00000003U /* [O] observed +0x08 word */
#define A6700_CP_IMG4023_BOUND       8U          /* [A] 9th match trips */
/*
 * E9323: the head-44 row of the flag-on run (r23-on, model.log idx 44):
 *   dst=0x90030001 len=12 src=0x80020002, body 05 00 23 40 11 00 00 80 03 00 00 00
 * Sender FUN_03600608 (the len-12 writer; the other 0x40230005 writer
 * FUN_035f2680 builds a len-0x9f8 aggregate), send-only: FUN_035f2360(
 * 0x90030001, body, 0xc, 0, 0, 0).  in[0] = 0x80000011 is the caller word
 * (*param_1), the same 0x8000000n family as the 0x4037 rows, so the value is
 * pinned exactly as a second pair, not generalised.  Bound stays 8 in total.
 */
#define A6700_CP_IMG4023_W1B         0x80000011U /* [O] head-44 row in[0] */

static bool a6700_cp_img4023_is_request(const A6700CpReq *r)
{
    bool pair_a = r->w[1] == A6700_CP_IMG4023_W1 &&
                  r->w[2] == A6700_CP_IMG4023_W2;
    bool pair_b = r->w[1] == A6700_CP_IMG4023_W1B &&
                  r->w[2] == A6700_CP_IMG4023_W2;
    return r->dst == A6700_CP_IMG_SET_QID &&
           r->len == A6700_CP_IMG4023_LEN &&
           r->rawlen >= A6700_CP_IMG4023_LEN &&
           r->src == A6700_CP_IMG_SET_SRC &&
           r->raw[0] == 0x05U && r->raw[1] == 0x00U &&
           r->raw[2] == 0x23U && r->raw[3] == 0x40U &&
           (pair_a || pair_b);
}

/*
 * cp-adf-img4084=on (E9327; needs cp-adf-status-reply=on and cp-img-set-ack=on,
 * stage 3): the 0x90030001 pid 0x4084 row that the cp-adf-svc9004-4037 boot
 * refuses at head 49 (E9326 section 4).  Live request (len 12, src 0x80020002):
 *   05 00 84 40 15 00 00 80 00 00 00 00
 * = {u16 0x0005 TYPE_PARAM_SET, u16 0x4084, u32 0x80000015, u32 0x00000000};
 * w0 = 0x40840005, w1 = 0x80000015, w2 = 0x00000000.
 *
 * Decode [O] (read-only Ghidra on appFw.so, E9327 section 2): the sender is
 *   FUN_036015a4 (one caller FUN_03599144, which is the wrapper that the
 *   0x4084 set_aelock_mode path calls).  It builds {0x40840005, *param_1,
 *   local_8[0]}; local_8[0] is the output of FUN_035e0e3c(param_1[1]), which
 *   maps the AE-lock mode 0 -> 0, 1 -> 1, 2 -> 2 and asserts for any other
 *   value.  It logs through FUN_0371766c(0x4084, buf, 4) (a local trace record
 *   through FUN_037175d4, no wait) and sends FUN_035f2360(0x90030001, buf, 0xc,
 *   0, 0, 0) with a NULL reply buffer, then stores 0 to its status
 *   out-parameter.  The generic send only enqueues when the reply buffer is
 *   NULL, so the row is send-only [I].  w1 is the global sequence word
 *   (*param_1, the 0x8000000n family of E9323), so the value is pinned exactly.
 *
 * Strict matcher: dst 0x90030001, len exact (12), rawlen >= 12, src 0x80020002,
 *   header 05 00 84 40, and the observed w1 (0x80000015) and w2 (0x00000000).
 * Action: the shared LOW ack only, no reply and no CP->AP message.
 * Bound [A]: 8 acks; the 9th exact match, a wrong body on the same pid and a
 *   different length are named cp-img-set tripwires with no ack.  With the
 *   property off the row falls through to the queue matcher and keeps the
 *   byte-identical refusal.
 */
#define A6700_CP_IMG4084_PID         0x4084U     /* [O] AE-lock mode set */
#define A6700_CP_IMG4084_LEN         12U         /* [O] observed len */
#define A6700_CP_IMG4084_W1          0x80000015U /* [O] head-49 row in[0] */
/*
 * E9327 (pair B): the head-50 row of the flag-on run (r25-on, model.log idx 50):
 *   dst=0x90030001 len=12 src=0x80020002, body 05 00 84 40 16 00 00 80 00 00 00 00
 * Same sender FUN_036015a4 and the same w2 (AE-lock mode 0), so the in[0] word is
 * pinned as a second exact pair, not generalised. Bound stays 8 in total.
 */
#define A6700_CP_IMG4084_W1B         0x80000016U /* [O] head-50 row in[0] */
/*
 * E9328 section 8 (pair C): the head-52 row of the flag-on run r26-on
 * (model.log, refused by the tripwire at head 52): dst=0x90030001 len=12
 * src=0x80020002, body 05 00 84 40 18 00 00 80 00 00 00 00.  Same sender
 * FUN_036015a4 (E9327 row 4) and the same w2; pinned exactly, not generalised.
 */
#define A6700_CP_IMG4084_W1C         0x80000018U /* [O] head-52 row in[0] */
/*
 * E9328 section 8 (pair D): the head-53 row of run r27-on (tripwire at head 53):
 *   dst=0x90030001 len=12 src=0x80020002, body 05 00 84 40 19 00 00 80 00 00 00 00.
 * Same sender FUN_036015a4 (E9327 row 5) and the same w2; pinned exactly.
 */
#define A6700_CP_IMG4084_W1D         0x80000019U /* [O] head-53 row in[0] */
#define A6700_CP_IMG4084_W2          0x00000000U /* [O] AE-lock mode 0 (off) */
#define A6700_CP_IMG4084_BOUND       8U          /* [A] 9th match trips */

static bool a6700_cp_img4084_is_request(const A6700CpReq *r)
{
    bool pair_a = r->w[1] == A6700_CP_IMG4084_W1;
    bool pair_b = r->w[1] == A6700_CP_IMG4084_W1B;
    bool pair_c = r->w[1] == A6700_CP_IMG4084_W1C;
    bool pair_d = r->w[1] == A6700_CP_IMG4084_W1D;
    return r->dst == A6700_CP_IMG_SET_QID &&
           r->len == A6700_CP_IMG4084_LEN &&
           r->rawlen >= A6700_CP_IMG4084_LEN &&
           r->src == A6700_CP_IMG_SET_SRC &&
           r->raw[0] == 0x05U && r->raw[1] == 0x00U &&
           r->raw[2] == 0x84U && r->raw[3] == 0x40U &&
           (pair_a || pair_b || pair_c || pair_d) &&
           r->w[2] == A6700_CP_IMG4084_W2;
}

/*
 * E9328 section 7 (head-51 row of the flag-on run r25b-on, model.log): the
 * pid 0x40fb row that the cp-adf-img4084 boot refuses at head 51:
 *   dst=0x90030001 len=12 src=0x80020002, body 05 00 fb 40 17 00 00 80 00 00 00 00
 * = {u16 0x0005 TYPE_PARAM_SET, u16 0x40fb, u32 0x80000017, u32 0x00000000}.
 *
 * Decode [O] (read-only Ghidra on appFw.so; decoded in the evidence record for
 * the 0x40fb step, see docs/evidence):
 *   FUN_0360151c builds {0x40fb0005, *param_1, local_8[0]} with local_8[0] = 0
 *   for param_1[1] == 0 and 1 for param_1[1] == 1 (any other value asserts via
 *   FUN_035e0f08), logs through FUN_0371766c(0x40fb, buf, 4) and sends
 *   FUN_035f2360(0x90030001, buf, 0xc, 0, 0, 0): NULL reply, send-only.
 *   Its caller FUN_03599184 wraps it in FUN_03718384/FUN_03718444 (a blocking
 *   pair) and has one caller, FUN_0354d984, which passes
 *   {*(this+0x1bc), *(this+0x1c0)}.  So w1 is the global sequence word and
 *   w2 is the object field at +0x1c0.  The field's writer is not decoded [U];
 *   the observed value is 0 (mode 0), so w2 is pinned by observation only.
 *
 * Strict matcher: dst 0x90030001, len exact (12), rawlen >= 12, src 0x80020002,
 *   header 05 00 fb 40, w1 exactly 0x80000017 and w2 exactly 0.
 * Action: the shared LOW ack only, no reply and no CP->AP message.
 * Bound [A]: 8 acks; a 9th match, any other w1/w2 on this pid, and any other
 *   length are named cp-img-set tripwires with no ack.  With the property off
 *   the row falls through to the queue refusal (byte-identical).
 */
#define A6700_CP_IMG40FB_PID         0x40fbU     /* [O] send-only set, head 51 */
#define A6700_CP_IMG40FB_LEN         12U         /* [O] observed len */
#define A6700_CP_IMG40FB_W1          0x80000017U /* [O] head-51 row in[0] */
/*
 * E9332 section 4 (pair E): the head-54 row of run r28-on (tripwire at head
 * 54): dst=0x90030001 len=12 src=0x80020002, body 05 00 fb 40 1a 00 00 80
 * 00 00 00 00.  Same sender FUN_0360151c as the head-51 row; pinned exactly.
 */
#define A6700_CP_IMG40FB_W1B         0x8000001aU /* [O] head-54 row in[0] */
#define A6700_CP_IMG40FB_W2          0x00000000U /* [O] mode 0 (observed) */
#define A6700_CP_IMG40FB_BOUND       8U          /* [A] 9th match trips */

static bool a6700_cp_img40fb_is_request(const A6700CpReq *r)
{
    bool pair_a = r->w[1] == A6700_CP_IMG40FB_W1;
    bool pair_b = r->w[1] == A6700_CP_IMG40FB_W1B;
    return r->dst == A6700_CP_IMG_SET_QID &&
           r->len == A6700_CP_IMG40FB_LEN &&
           r->rawlen >= A6700_CP_IMG40FB_LEN &&
           r->src == A6700_CP_IMG_SET_SRC &&
           r->raw[0] == 0x05U && r->raw[1] == 0x00U &&
           r->raw[2] == 0xfbU && r->raw[3] == 0x40U &&
           (pair_a || pair_b) &&
           r->w[2] == A6700_CP_IMG40FB_W2;
}

/*
 * E9310: the five 0x90030001 TYPE_PARAM_SET rows queued behind the pid 0x401c
 * row the E9307 boot consumed (run-img401c-on/model.log:611-640, idx 31..35).
 * One opt-in per row (cp-adf-img404e, cp-adf-img4043, cp-adf-img4070,
 * cp-adf-img4028, cp-adf-img409c), each requiring cp-adf-status-reply=on and
 * cp-img-set-ack=on at stage 3; default off.
 *
 * Live bodies [O], all len exact, src 0x80020002, TYPE_PARAM_SET at +0x00:
 *   idx 31  pid 0x404e len 8   05 00 4e 40 04 00 00 80
 *   idx 32  pid 0x4043 len 8   05 00 43 40 05 00 00 80
 *   idx 33  pid 0x4070 len 12  05 00 70 40 06 00 00 80 00 00 00 00
 *   idx 34  pid 0x4028 len 16  05 00 28 40 07 00 00 80 00 00 00 00 00 00 00 00
 *   idx 35  pid 0x409c len 8   05 00 9c 40 08 00 00 80
 *
 * Pid names (appFw id table, Ghidra :8090 read-only; adrp/add of the name then
 * mov w1,#pid; bl <register helper>):
 *   0x404e  Ghidra 0x19960a8  name 0x41b3cb3  "PID_SET_TRACKING_OFF"
 *   0x4043  Ghidra 0x1995fa0  name 0x41b3ba7  "PID_SET_P_SHIFT_RESET"
 *   0x4070  Ghidra 0x19963d8  name 0x41b3fa9  "PID_SET_BRAKET_STATE_CLEAR"
 *   0x4028  Ghidra 0x1995d18  name 0x4197f6e  "PID_SET_IRIS_DRIVE"
 *   0x409c  Ghidra 0x19967f8  name 0x41b440e  "PID_SET_RESET_EZOOM_MAG"
 *
 * Encoders (Ghidra addr = ELF VA + 0x100000), each the only code that forms its
 * pid as a body word and each send-only (the E9307 test):
 *   FUN_035ffae4 (0x404e): body +0x00 = 5, +0x02 = 0x404e, +0x04 = in[0];
 *     execute_infra_cmd_i(0x90030001, body, 8, 0, 0, 0) with a NULL reply
 *     buffer and reply length 0; *out = 0 unconditionally.  Only caller the
 *     lock wrapper FUN_03599a04, which ignores the output.
 *   FUN_035fe3a0 (0x4043): same 8-byte shape, +0x04 = in[0].
 *   FUN_035fe334 (0x4070): body +0x04 = in[0], +0x08 = 0, len 0xc.
 *   FUN_035f5f78 (0x4028): the named one - its assert string is
 *     infra_wrapper_imaging::detail::set_iris_drive(...).  Body +0x04 = in[0],
 *     +0x08 = in[1] & 0xff, and in[2] selects the layout: 0 sets +0x09 = 2
 *     and +0x0c = (u16)in[1], 1 leaves the bytes as stored, above 1 asserts
 *     (prints, usleep 100000) and sends the same 1 layout.  The live row is
 *     in[2] = 1 with in[1] = 0: +0x08..+0x0f = 0.  len 0x10.
 *   FUN_035ffb4c (0x409c): same 8-byte shape as 0x404e, +0x04 = in[0].
 *   All five call the same helper FUN_035f2360 with x4 = x5 = 0 (NULL reply
 *   buffer, reply length 0), so no future, no pid key and no wait exist: the
 *   answer is never read and no completion may be invented.
 *
 * CP side [O]/[U]: the E9270 census still holds - cpapp-b.bin never sends to
 *   0x90030001 and never blocks on it, so no completion producer exists for
 *   these pids either.  The movw hits for each pid are parameter-block readers
 *   (e.g. 0x8e53e0 / 0x8e5450: movw r1,#0x4043/#0x404e then ldrb/ldrh
 *   [r2,r1] with r2 = 0x2041870), the register-indexed parameter block of
 *   E9270 section 6.2, not message bodies.  The store itself stays [U].
 *
 * Matcher: dst 0x90030001, len exact (8/8/12/16/8), rawlen >= len, src
 *   0x80020002, raw[0..1] = 05 00, raw[2..3] = the pid little endian, and every
 *   body word the length carries (w1 for len 8, w1/w2 for len 12, w1/w2/w3 for
 *   len 16) exact.  len <= 16 <= sizeof(raw), so the predicate is byte-exact
 *   with no second AP DRAM read.
 * Action: the shared LOW ack only; no reply, nothing on the need_msg list.
 * Bound [A]: A6700_CP_IMG_QUEUE_BOUND (8) per row; the 9th exact match of a
 *   row, a wrong body on an enabled pid and a different length are named
 *   cp-img-set tripwires with no ack.
 * Flag-off: every row keeps the byte-identical E9274/E9305 refusal
 *   "0x90030001: not one of the four decoded TYPE_PARAM_SET rows".
 */
#define A6700_CP_IMG_QUEUE_NROWS     5U
#define A6700_CP_IMG_QUEUE_BOUND     8U          /* [A] 9th row match trips */

typedef struct A6700CpImgQueueRow {
    const char *name;           /* PID_* name from the appFw id table */
    const char *why;            /* named tripwire for a wrong body */
    uint16_t pid;               /* u16 at +0x02 (w0 >> 16) */
    uint16_t len;               /* exact payload length */
    uint32_t w1;                /* +0x04, always compared */
    uint32_t w1_alt;           /* E9334 [O] second exact in[0] (0 = none) */
    uint32_t w2;                /* +0x08, compared when len >= 12 */
    uint32_t w3;                /* +0x0c, compared when len >= 16 */
} A6700CpImgQueueRow;

static const A6700CpImgQueueRow a6700_cp_img_queue_rows[] = {
    {
        .name = "PID_SET_TRACKING_OFF",
        .why = "0x90030001 pid 0x404e (tracking off): not the decoded len 8 "
               "row 05 00 4e 40 04 00 00 80",
        .pid = 0x404e, .len = 8,  .w1 = 0x80000004U,
    },
    {
        .name = "PID_SET_P_SHIFT_RESET",
        .why = "0x90030001 pid 0x4043 (p shift reset): not the decoded len 8 "
               "row 05 00 43 40 05 00 00 80",
        .pid = 0x4043, .len = 8,  .w1 = 0x80000005U,
    },
    {
        .name = "PID_SET_BRAKET_STATE_CLEAR",
        .why = "0x90030001 pid 0x4070 (braket state clear): not the decoded "
               "len 12 row 05 00 70 40 06 00 00 80 00 00 00 00",
        .pid = 0x4070, .len = 12, .w1 = 0x80000006U, .w2 = 0x00000000U,
    },
    {
        .name = "PID_SET_IRIS_DRIVE",
        .why = "0x90030001 pid 0x4028 (iris drive): not the decoded len 16 "
               "row 05 00 28 40 07 00 00 80 00 00 00 00 00 00 00 00",
        .pid = 0x4028, .len = 16, .w1 = 0x80000007U, .w2 = 0x00000000U,
        .w3 = 0x00000000U, .w1_alt = 0x8000001bU,
    },
    {
        .name = "PID_SET_RESET_EZOOM_MAG",
        .why = "0x90030001 pid 0x409c (reset ezoom mag): not the decoded len 8 "
               "row 05 00 9c 40 08 00 00 80",
        .pid = 0x409c, .len = 8,  .w1 = 0x80000008U,
    },
};

/*
 * E9338: the 0x909A015A cmd 0x0127 len 12 send-only row, own opt-in
 * (cp-adf-svc909a-0127; default off).  Sender FUN_035b45cc (Ghidra; ELF
 * 0x34b45cc), read-only decode in a6700-appfw-full: body {u16 0x2500,
 * u16 0x0127, u16 0x000c, u16 0x0001, u32 0x802a0116}, built in a stack
 * buffer and passed to FUN_035ac8e8 (send-only: no pending entry, no wait,
 * src = the global thread-B qid DAT_142640f4).  The caller stores 0 to its
 * output and ignores it.  The live row (r30-on, idx 58) is src 0x81cf6195,
 * which is the 0x81CF dynamic-qid range (osal_dynamic_id 0x2a/0x1CF); the
 * src is allocated per boot, so the matcher checks its range and non-zero
 * value, not one fixed number.  Action: the shared LOW ack only, nothing
 * published.  Bound [A]: A6700_CP_SVC909A_0127_BOUND (8) acks; a near miss
 * on the cmd 0x0127 header is a named refusal.
 */
#define A6700_CP_SVC909A_0127_BOUND  8U     /* [A] 9th exact match trips */

static bool a6700_cp_svc909a_0127_is_request(const A6700CpReq *r)
{
    return r->dst == A6700_CP_SEQ_HDMI_QID &&
           r->len == 12 &&
           r->rawlen >= 12 &&
           r->src != 0 && (r->src >> 16) == 0x81cfU &&
           r->w[0] == 0x01272500U &&
           r->w[1] == 0x0001000cU &&
           r->w[2] == 0x802a0116U;
}

static bool a6700_cp_img_queue_is_request(const A6700CpReq *r, unsigned row)
{
    const A6700CpImgQueueRow *q = &a6700_cp_img_queue_rows[row];

    return r->dst == A6700_CP_IMG_SET_QID &&
           r->len == q->len &&
           r->rawlen >= q->len &&
           r->src == A6700_CP_IMG_SET_SRC &&
           r->raw[0] == 0x05U && r->raw[1] == 0x00U &&
           r->raw[2] == (uint8_t)q->pid &&
           r->raw[3] == (uint8_t)(q->pid >> 8) &&
           (r->w[1] == q->w1 ||
            (q->w1_alt != 0 && r->w[1] == q->w1_alt)) &&
           (q->len < 12 || r->w[2] == q->w2) &&
           (q->len < 16 || r->w[3] == q->w3);
}

/*
 * The queue branch of case A6700_CP_IMG_SET_QID.  It runs after the four-row
 * matcher returns -1 and before that mismatch becomes the E9274 tripwire, so
 * with every queue flag off it returns REFUSE with r->why still NULL and the
 * caller keeps the byte-identical refusal text.  A row whose flag is on but
 * whose body is not the decoded one sets r->img_set_tripwire and a named why
 * and also returns REFUSE; the caller distinguishes the two by r->why.
 */
static A6700CpAct a6700_cp_img_queue_classify(A6700CpStub *s, A6700CpReq *r)
{
    unsigned qi;

    for (qi = 0; qi < A6700_CP_IMG_QUEUE_NROWS; qi++) {
        const A6700CpImgQueueRow *q = &a6700_cp_img_queue_rows[qi];

        if (!s->adf_imgq[qi] || (r->w[0] >> 16) != q->pid) {
            continue;
        }
        if (!a6700_cp_img_queue_is_request(r, qi)) {
            r->img_set_tripwire = true;
            r->why = q->why;
            return A6700_CP_ACT_REFUSE;
        }
        if (!s->adf_status_reply) {
            r->img_set_tripwire = true;
            r->why = "0x90030001 imaging PID set: the row needs "
                     "cp-adf-status-reply=on";
            return A6700_CP_ACT_REFUSE;
        }
        if (s->imgq_acks[qi] >= A6700_CP_IMG_QUEUE_BOUND) {
            r->img_set_tripwire = true;
            r->why = "0x90030001 imaging PID set: bounded at 8 acks, no more";
            return A6700_CP_ACT_REFUSE;
        }
        r->imgq_row = qi;
        return A6700_CP_ACT_IMG_QUEUE;
    }
    return A6700_CP_ACT_REFUSE;
}

/*
 * cp-adf-status-reply=on (E9273 sections 9 and 10): the four 0x92840747 rows
 * that sit behind the imaging block the AP boot head reaches after the
 * cp-img-set-ack rows (E9274 section 10).  One of them is send-only and three
 * are status-only wait rows; nothing else is modelled.
 *
 * Senders and consumers (E9273 sections 5-7, all [O] from appFw.so):
 *
 *   ST1  0x0159 len 10, w0 0x0159200D, w1 0x8001000A,
 *        raw[8] = 0x07, raw[9] = 0x00
 *        FUN_035b0e00 sends through send_no_wait_i (FUN_035ade48), which
 *        stamps a one-shot scoped qid and frees it on return; the sender
 *        writes 0 to its out word unconditionally.  There is no future, no
 *        wait and no completion consumer, so the only faithful action is the
 *        LOW send-ack: ADF_STATUS_ACK, nothing published.
 *
 *   ST2  0x013d len 10, w0 0x013D200D, w1 0x8001000A,
 *        raw[8] = 0x00, raw[9] = 0x01
 *        FUN_035b03f8 sends through send_and_wait_cmp_i (FUN_035ad058,
 *        outlen 0xc), waits without timeout and maps u32[reply + 0x08]
 *        through mapper A (0 -> 0).  No other reply byte is read.
 *
 *   ST3  0x014c len 40, w0 0x014C200D, w1 0x80010028,
 *        raw[8..0x0f] = 07 01 01 00 00 00 00 00,
 *        raw[0x10..0x13] = 80 02 e0 01, raw[0x14..0x1f] = 0
 *        The case-0 branch of FUN_035b8c9c through wrapper FUN_03594244,
 *        same helper, outlen 0xc, same mapper A read of +0x08.  The frame is
 *        40 bytes, so +0x20..+0x27 (03 00*7) is outside A6700CpReq.raw (the
 *        first 32 bytes) and is never re-read from AP DRAM; the first 32
 *        bytes already pin the case-0 branch uniquely (the other cases assert
 *        on +0x08 / +0x0a).
 *
 *  ST4  0x011a len 14, w0 0x011A200D, w1 0x8001000E (E9276 sections 5 and 8.2)
 *        raw[8] = 0x01, raw[9] = 0x0e, raw[10] = 0x00, raw[11] = 0x0e,
 *        raw[12] in {0x01, 0x02, 0x04, 0x06, 0x08, 0x0a, 0x0e}, raw[13] = 0
 *        The LCD / LCD-dim layout of FUN_035afc9c and FUN_035aff14 (the
 *        0x013d -> 0x011a pairing of E9276 section 4).  Same helper as ST2
 *        (send_and_wait_cmp_i, outlen 0xc, mapper A on +0x08), so it is a
 *        status-only wait row.  raw[12] is the code byte, a union of the two
 *        senders' store instructions, so the predicate is exact for every
 *        frame those senders can produce.  The EVF layout of FUN_035b0110
 *        (raw[8] = 0x02) is NOT matched: it is a named tripwire of this
 *        property (family rule below) until a receipt shows its bytes.
 *
 * Reply (E9273 section 10.3): 12 bytes to the request's src, src 0x92840747,
 * memset first.  Only +0x08 is written:
 *   +0x00 u16 0x0000 [A] unread (no class/command echo)
 *   +0x02 u16 0x0000 [A] unread
 *   +0x04 u16 0x0000 [A] unread; the AP never checks a reply length
 *   +0x06 u16 0x0000 [A] unread
 *   +0x08 u32 0       [A] "CP accepted"; mapper A 0 -> 0; the only word read
 * Nothing is echoed from the request and no CP-side value is invented.
 *
 * Ordering, dedupe, bounds (E9273 section 10.4): the shared LOW ack is
 * published first and, for ST2..ST4, the HIGH reply second.  cp_head_hi
 * advances once per consumed descriptor and only after both writes succeed;
 * that single head-index advance IS the dedupe.  The model never dedupes on
 * bytes: after ST3 is answered its caller sends two more requests with
 * byte-identical 40-byte bodies (its sel 2 and sel 4 calls, both case 0), and
 * each is a separate descriptor that must be answered.  Bound [A]:
 * A6700_CP_ADF_STATUS_BOUND (8) per row through three separate counters; the
 * 9th exact match of a row is a named tripwire with no ack.  A matching
 * ST2..ST4 request with src == 0 is a named tripwire ("nowhere to publish");
 * ST1 cannot occur with src 0 (the helper always stamps a fresh scoped id)
 * and is acked normally.
 *
 * Anything else on 0x92840747 with the property on keeps the verdict of the
 * pipeline behind this gate (cp-seq, the dmm-gated ADF message, or the
 * generic refusal): only a malformed variant of these three rows (the row's
 * own command word, and for ST3 and ST4 its length) is a named cp-adf-status
 * TRIPWIRE with no ack and the request left queued.  ST4's EVF layout
 * (raw[8] == 0x02, E9276 section 8.3) lands here.  The run-cp-adfstatus1
 * receipt forced that rule: enabling this property must not steal the
 * 0x032f adf_set_hdmi_format row from cp-seq-reply.  0x909A015A is untouched
 * by this property.  Stage 3 only, needs cp-peer=on.  With the property off
 * (or the stage below 3) every 0x92840747 shape keeps its previous verdict
 * byte for byte, including the cp-seq tripwire for these exact rows.
 */
/*
 * E9292 / E9298: ST5 0x0429 and ST6 0x0500 are send-only (ACK only, no
 * reply); ST7 0x0147 is a status-only wait (ACK + 12-byte status-0 reply).
 * Each row is behind its own opt-in property (cp-adf-st5, cp-adf-st6,
 * cp-adf-st7), which requires cp-adf-status-reply=on.  The 680-byte ST7
 * body is AP-derived and is NOT interpreted: the matcher pins only the
 * header, the constant bytes raw[8], raw[10], raw[11] and src/len; raw[9]
 * (the AP table byte) is not pinned.  The CP's use of the body is [A]
 * "CP accepted", not a verified geometry application.
 */
#define A6700_CP_ADF_STATUS_BOUND        8U     /* [A] 9th row match trips */
#define A6700_CP_ADF_STATUS_REPLY_LEN    12U    /* [O] outlen of both waits */
#define A6700_CP_ADF_STATUS_STATUS       0U     /* [A] CP accepted */
#define A6700_CP_ADF_STATUS_NROWS        7U
#define A6700_CP_ADF_STATUS_ST3_LEN      40U    /* [O] 0x014c frame length */
#define A6700_CP_ADF_STATUS_ST4_LEN      14U    /* [O] 0x011a frame length (E9276) */
#define A6700_CP_ADF_STATUS_ST7_LEN      0x2a8U /* [O] 0x0147 frame length (E9292) */
#define A6700_CP_ADF_STATUS_ST7_RAW_MIN  12U    /* [O] raw[0..11] pinned by ST7 */
#define A6700_CP_ADF_STATUS_RAW_MAX      32U    /* A6700CpReq.raw capacity */

typedef struct A6700CpAdfStatusRow {
    const char *name;           /* log name, ST1..ST4 */
    const char *bound_why;      /* named tripwire when this row is over budget */
    uint32_t cmd;               /* u16 at +0x02 (w0 >> 16) */
    uint32_t len;               /* exact descriptor length */
    bool replies;               /* false = ack only, true = ack + 12-byte reply */
} A6700CpAdfStatusRow;

static const A6700CpAdfStatusRow
    a6700_cp_adf_status_rows[A6700_CP_ADF_STATUS_NROWS] = {
    {   /* E9273 section 5: send_no_wait_i, the scope id is already freed */
        .name = "ST1",
        .bound_why = "ADF status 0x0159: bounded at 8 acks, no more",
        .cmd = 0x0159,
        .len = 10,
        .replies = false,
    },
    {   /* E9273 section 6: send_and_wait_cmp_i, outlen 0xc, mapper A */
        .name = "ST2",
        .bound_why = "ADF status 0x013d: bounded at 8 replies, no more",
        .cmd = 0x013d,
        .len = 10,
        .replies = true,
    },
    {   /* E9273 section 7: case-0 branch of FUN_035b8c9c, 40-byte frame */
        .name = "ST3",
        .bound_why = "ADF status 0x014c: bounded at 8 replies, no more",
        .cmd = 0x014c,
        .len = A6700_CP_ADF_STATUS_ST3_LEN,
        .replies = true,
    },
    {   /* E9276 section 5: send_and_wait_cmp_i, outlen 0xc, mapper A, LCD layout */
        .name = "ST4",
        .bound_why = "ADF status 0x011a: bounded at 8 replies, no more",
        .cmd = 0x011a,
        .len = 14,
        .replies = true,
    },
    {   /* E9292 section 3.1: send_no_wait_i, scoped qid freed, no wait */
        .name = "ST5",
        .bound_why = "ADF status 0x0429: bounded at 8 acks, no more",
        .cmd = 0x0429,
        .len = 10,
        .replies = false,
    },
    {   /* E9292 section 3.2: send_no_wait_with_main_thread_i, no wait */
        .name = "ST6",
        .bound_why = "ADF status 0x0500: bounded at 8 acks, no more",
        .cmd = 0x0500,
        .len = 10,
        .replies = false,
    },
    {   /* E9292 section 3.3: send_and_wait_cmp_i, outlen 0xc, mapper A */
        .name = "ST7",
        .bound_why = "ADF status 0x0147: bounded at 8 replies, no more",
        .cmd = 0x0147,
        .len = A6700_CP_ADF_STATUS_ST7_LEN,
        .replies = true,
    },
};

/*
 * Exact-row matcher: returns the a6700_cp_adf_status_rows[] index or -1.
 * No masks, no AP DRAM re-read: raw holds min(len, 32) payload bytes, which
 * covers the whole body of the two 10-byte rows and the first 32 bytes of the
 * 40-byte ST3 frame.  The predicate depends only on the descriptor in front
 * of it, never on previously served bytes, so two byte-identical ST3
 * descriptors are two separate matches.
 */
static int a6700_cp_adf_status_row(const A6700CpReq *r)
{
    unsigned b;

    if (r->dst != A6700_CP_ADF_QID) {
        return -1;
    }
    /* ST1 0x0159: len 10, send-only display set. */
    if (r->len == 10 &&
        r->rawlen >= 10 &&
        r->w[0] == 0x0159200DU &&
        r->w[1] == 0x8001000AU &&
        r->raw[8] == 0x07U &&
        r->raw[9] == 0x00U) {
        return 0;
    }
    /* ST2 0x013d: len 10, status-only wait. */
    if (r->len == 10 &&
        r->rawlen >= 10 &&
        r->w[0] == 0x013D200DU &&
        r->w[1] == 0x8001000AU &&
        r->raw[8] == 0x00U &&
        r->raw[9] == 0x01U) {
        return 1;
    }
    /* ST3 0x014c: len 40, status-only wait, case-0 layout. */
    if (r->len == A6700_CP_ADF_STATUS_ST3_LEN &&
        r->rawlen >= A6700_CP_ADF_STATUS_RAW_MAX &&
        r->w[0] == 0x014C200DU &&
        r->w[1] == 0x80010028U &&
        r->raw[8] == 0x07U &&
        r->raw[9] == 0x01U &&
        r->raw[10] == 0x01U) {
        for (b = 0x0b; b < 0x10; b++) {
            if (r->raw[b] != 0) {
                return -1;
            }
        }
        if (r->raw[0x10] != 0x80U || r->raw[0x11] != 0x02U ||
            r->raw[0x12] != 0xe0U || r->raw[0x13] != 0x01U) {
            return -1;
        }
        for (b = 0x14; b < A6700_CP_ADF_STATUS_RAW_MAX; b++) {
            if (r->raw[b] != 0) {
                return -1;
            }
        }
        return 2;
    }
    /*
     * ST4 0x011a: len 14, status-only wait, LCD / LCD-dim layout (E9276
     * section 8.2).  raw[12] is the code byte: the union of the store
     * instructions of FUN_035afc9c and FUN_035aff14.  The EVF layout
     * (raw[8] == 0x02) falls through to -1 on purpose.
     */
    if (r->len == A6700_CP_ADF_STATUS_ST4_LEN &&
        r->rawlen >= A6700_CP_ADF_STATUS_ST4_LEN &&
        r->w[0] == 0x011A200DU &&
        r->w[1] == 0x8001000EU &&
        r->raw[8] == 0x01U &&
        r->raw[9] == 0x0eU &&
        r->raw[10] == 0x00U &&
        r->raw[11] == 0x0eU &&
        (r->raw[12] == 0x01U || r->raw[12] == 0x02U ||
         r->raw[12] == 0x04U || r->raw[12] == 0x06U ||
         r->raw[12] == 0x08U || r->raw[12] == 0x0aU ||
         r->raw[12] == 0x0eU) &&
        r->raw[13] == 0x00U) {
        return 3;
    }
    /* ST5 0x0429 (E9292 section 6.2): len 10, send-only, raw[8] == 0. */
    if (r->len == 10 &&
        r->rawlen >= 10 &&
        r->w[0] == 0x0429200DU &&
        r->w[1] == 0x8001000AU &&
        r->raw[8] == 0x00U &&
        r->raw[9] == 0x00U) {
        return 4;
    }
    /* ST6 0x0500 (E9292 section 6.2): len 10, send-only, raw[8] in {0, 1}. */
    if (r->len == 10 &&
        r->rawlen >= 10 &&
        r->w[0] == 0x0500200DU &&
        r->w[1] == 0x8001000AU &&
        (r->raw[8] == 0x00U || r->raw[8] == 0x01U) &&
        r->raw[9] == 0x00U) {
        return 5;
    }
    /*
     * ST7 0x0147 (E9292 section 6.2): len 680, status-only wait.  raw[9] is
     * the AP table byte and is not pinned; raw[8], raw[10], raw[11] are.
     */
    if (r->len == A6700_CP_ADF_STATUS_ST7_LEN &&
        r->rawlen >= A6700_CP_ADF_STATUS_ST7_RAW_MIN &&
        r->w[0] == 0x0147200DU &&
        r->w[1] == 0x800102A8U &&
        r->raw[8] == 0x01U &&
        r->raw[10] == 0x00U &&
        r->raw[11] == 0x02U) {
        return 6;
    }
    return -1;
}

/*
 * E9292 / E9298 per-row opt-in: ST5..ST7 match only when their own property
 * is on.  A disabled row is "no match", so its body keeps the verdict the
 * pipeline behind this gate gives it today (byte for byte, flag off).
 */
static bool a6700_cp_adf_st567_enabled(const A6700CpStub *s, int row)
{
    switch (row) {
    case 4:
        return s->adf_st5;
    case 5:
        return s->adf_st6;
    case 6:
        return s->adf_st7;
    default:
        return true;
    }
}

/*
 * Malformed-variant tripwire for the E9292 rows, only when their own opt-in is
 * on: the 0x0429 / 0x0500 command word at len 10, or the 0x0147 command word at
 * len 680.  A disabled row never trips here.
 */
static bool a6700_cp_adf_st567_family(const A6700CpStub *s,
                                      const A6700CpReq *r)
{
    if (r->dst != A6700_CP_ADF_QID) {
        return false;
    }
    if (r->len == 10) {
        return (s->adf_st5 && (r->w[0] >> 16) == 0x0429U) ||
               (s->adf_st6 && (r->w[0] >> 16) == 0x0500U);
    }
    return s->adf_st7 && r->len == A6700_CP_ADF_STATUS_ST7_LEN &&
           (r->w[0] >> 16) == 0x0147U;
}

/*
 * cp-adf-st5-freq10=on (E9555; needs cp-adf-status-reply=on; default off):
 * ST5b, the 0x0429 row with raw[8] = 0x0a.  ST5 above pins raw[8] == 0, the
 * only value E9292 observed.  The byte is a stored setting:
 *
 *   [O] FUN_0358e564 (ELF 0x348e564) loads *(this+0x1d0), passes it through
 *       FUN_031dc520 (ELF 0x30dc520) and hands the result to the 0x0429 sender
 *       (E9292 section 3.4).  FUN_031dc520's assertion path names it
 *       "model::vdf_frame_rate_t model::to_vdf_frame_rate(model::
 *       last_recformat_freq_t)" (model_data_utility.cpp:2006).  It is a
 *       14-entry switch that returns 0..5 and 10..13 unchanged and asserts on
 *       6..9 and above 13.
 *   [O] last_recformat_freq is Backup key 0x02cf1118 (BKID_APP_last_
 *       recformat_freq = 0x1118).  The owner's original and constructed
 *       Backups store 0x0a.  The camera is set to PAL with a 100p record rate.
 *   [I] A boot that skips the bulk settings read sends the default 0 (the
 *       E9292 body); one that loads the stored settings sends this camera's 0x0a.
 *
 * Same send-only contract as ST5 (sender FUN_035b70dc -> send_no_wait_i,
 * E9292): LOW ack only, nothing published.  Exact body, no range: only raw[8] =
 * 0x0a with raw[9] = 0.  Bound [A] 8 on its own counter.  With the property
 * off, the request keeps the byte-identical ST5 family tripwire.
 */
#define A6700_CP_ADF_STATUS_ST5B_ROW A6700_CP_ADF_STATUS_NROWS /* adf_status_row */
#define A6700_CP_ADF_STATUS_ST5B_BOUND_WHY \
    "ADF status 0x0429 raw[8]=0x0a (ST5b): bounded at 8 acks, no more"

static bool a6700_cp_adf_st5_is_freq10(const A6700CpReq *r)
{
    return r->dst == A6700_CP_ADF_QID &&
           r->len == 10 &&
           r->rawlen >= 10 &&
           r->w[0] == 0x0429200DU &&
           r->w[1] == 0x8001000AU &&
           r->raw[8] == 0x0aU &&
           r->raw[9] == 0x00U;
}

/*
 * True when the descriptor is a malformed variant of one of this property's
 * own three rows: the row's command word (and, for ST3, its length) with a
 * body the exact matcher rejected.  Anything else on 0x92840747 is NOT this
 * property's tripwire: it keeps the verdict of the pipeline behind this gate
 * (cp-seq, the dmm-gated ADF message, or the generic refusal), so enabling
 * this property can never steal a row another opt-in already models.  The
 * run-cp-adfstatus1 receipt is the evidence for that rule: the 0x032f
 * adf_set_hdmi_format row, which cp-seq-reply owns, can still be the head
 * when this property is enabled.
 */
static bool a6700_cp_adf_status_family(const A6700CpReq *r)
{
    if (r->dst != A6700_CP_ADF_QID) {
        return false;
    }
    if (r->len == 10) {
        return (r->w[0] >> 16) == 0x0159U || (r->w[0] >> 16) == 0x013dU;
    }
    if (r->len == A6700_CP_ADF_STATUS_ST4_LEN) {
        return (r->w[0] >> 16) == 0x011aU;
    }
    return r->len == A6700_CP_ADF_STATUS_ST3_LEN &&
           (r->w[0] >> 16) == 0x014cU;
}

/*
 * The 12-byte status reply (contract above): memset, then the single u32
 * status store at +0x08.  The four header words stay zero, exactly like the
 * shipped cp-seq replies; the AP reads no length and no header word.
 */
static void a6700_cp_adf_status_build_reply(
    uint8_t out[A6700_CP_ADF_STATUS_REPLY_LEN])
{
    memset(out, 0, A6700_CP_ADF_STATUS_REPLY_LEN);
    stl_le_p(out + 0x08, A6700_CP_ADF_STATUS_STATUS);
}

/*
 * E9302: the 0x909C015B cmd 0x0101 row (family decode section 6.2 and this
 * round's record, E9302 sections 3-4).  Sender FUN_035b7194 (appFw.so, Ghidra
 * 0x035b7194) builds a 12-byte request {0x0000, 0x0101, 0x000c, 0x0001,
 * raw[8] = flag, 0, 0, 0} and calls the shared send_and_wait_cmp_i helper
 * FUN_035ad058 with outlen 0x10 (5th arg).  The helper copies 16 bytes of the
 * reply to a local buffer; the caller reads exactly two of them:
 *   +0x08 u32 status: 0 = success, nonzero goes through mapper D
 *   +0x0c u8  echo:   must equal the request flag raw[8] (signed compare)
 * Success is status 0 and echo == flag; any other result stores a nonzero
 * word that FUN_03375c28 treats as a failure.  The other reply bytes are not
 * read by any consumer, so the reply body is zero except +0x08 and +0x0c.
 * The echo is an [A] reading of the guest's compare, not an observed CP
 * field.  Stage 3 only, needs cp-adf-status-reply=on, opt-in cp-adf-svc909c.
 */
#define A6700_CP_SVC909C_QID         0x909C015BU /* [O] small service, CP 0x109C */
#define A6700_CP_SVC909C_LEN         12U         /* [O] request len 0xc */
#define A6700_CP_SVC909C_REPLY_LEN   16U         /* [O] outlen 0x10 */
#define A6700_CP_SVC909C_BOUND       8U          /* [A] 9th match is refused */

static bool a6700_cp_svc909c_is_request(const A6700CpReq *r)
{
    return r->len == A6700_CP_SVC909C_LEN &&
           r->rawlen >= A6700_CP_SVC909C_LEN &&
           r->w[0] == 0x01010000U &&        /* u16 0x0000 | u16 0x0101 << 16 */
           r->w[1] == 0x0001000CU &&        /* u16 0x000c | u16 0x0001 << 16 */
           r->raw[8] <= 1U &&               /* flag: *(this+0x1bc) == 0 */
           r->raw[9] == 0x00U && r->raw[10] == 0x00U && r->raw[11] == 0x00U;
}

static void a6700_cp_svc909c_build_reply(uint8_t out[A6700_CP_SVC909C_REPLY_LEN],
                                         uint8_t flag)
{
    memset(out, 0, A6700_CP_SVC909C_REPLY_LEN);
    stl_le_p(out + 0x08, 0);     /* [A] status 0 = success (only read word) */
    out[0x0c] = flag;            /* [A] echo of the request flag (compare) */
}

/*
 * E9303: the 0x909A015A cmd 0x0109 row (HDMI service; E9303 sections 3-4).
 * Sender FUN_035b41a4 (appFw.so, Ghidra 0x035b41a4; family decode 6.2 row
 * "0x0109", ELF 0x34b41a4) builds a 12-byte request {u16 0x2500, u16 0x0109,
 * u16 0x000c, u16 0x0001, u8 raw[8] = flag, 0, 0, 0} with flag = (*x0 == 0)
 * and calls the shared send_and_wait_cmp_i helper FUN_035ad058 with outlen
 * 0x0c.  The helper copies 12 bytes of the reply to a local buffer; the
 * sender reads exactly one of them: +0x08 u32 status, mapped by mapper B
 * FUN_035abd44 (0 and 1 -> 0; 0xE0000001..04 -> 0x88..0x8B; 0xEFFFFFFF -> 0x8C;
 * other -> 2).  The sender stores the mapped word and logs; it does NOT compare
 * an echo byte.  The consumer FUN_033765c4 reads the stored word: 0 returns,
 * nonzero enters the error branch (E9303 section 3.4).  So success is status
 * +0x08 in {0, 1}; the reply here sends 0, the value that maps to 0 and is
 * [A].  The request flag only selects the logged value (no reply echo).
 * Stage 3 only, needs cp-adf-status-reply=on, opt-in cp-adf-svc909a.
 */
#define A6700_CP_SVC909A_QID         0x909A015AU /* [O] HDMI service, CP 0x109A */
#define A6700_CP_SVC909A_LEN         12U         /* [O] request len 0xc */
#define A6700_CP_SVC909A_REPLY_LEN   12U         /* [O] outlen 0xc */
#define A6700_CP_SVC909A_BOUND       8U          /* [A] 9th match is refused */

static bool a6700_cp_svc909a_is_request(const A6700CpReq *r)
{
    return r->len == A6700_CP_SVC909A_LEN &&
           r->rawlen >= A6700_CP_SVC909A_LEN &&
           r->w[0] == 0x01092500U &&        /* u16 0x2500 | u16 0x0109 << 16 */
           r->w[1] == 0x0001000CU &&        /* u16 0x000c | u16 0x0001 << 16 */
           r->raw[8] <= 1U &&               /* flag: *(this+0x1bc) == 0 */
           r->raw[9] == 0x00U && r->raw[10] == 0x00U && r->raw[11] == 0x00U;
}

static void a6700_cp_svc909a_build_reply(uint8_t out[A6700_CP_SVC909A_REPLY_LEN])
{
    memset(out, 0, A6700_CP_SVC909A_REPLY_LEN);
    stl_le_p(out + 0x08, 0);     /* [A] status 0 -> mapper B -> 0 (only read word) */
}

/*
 * cp-adf-svc9284=on (E9304; needs cp-adf-status-reply=on, stage 3): the
 * 0x92840747 cmd 0x0161 len 10 row, sender FUN_035b1704 (ELF 0x34b1704;
 * Ghidra :8090 read-only, appFw.so).  Decode, all [O]:
 *   request, 10 bytes: u16 0x200d | u16 0x0161 | u16 0x000a | u16 0x8001 |
 *   u8 mode | u8 0.  The mode byte comes from a 5-entry jump table on the
 *   consumer's *(this+0x1bc): 0 -> 1, 1 -> 2, 2 -> 4, 3 -> 3, 4 -> not
 *   written (0), and a value above 4 logs an error and is sent with mode 0.
 *   So the sender can only produce raw[8] in {0..4}, raw[9] = 0.
 *   Reply wait: send_and_wait_cmp_i (FUN_035ad058), outlen 0xc, no timeout.  The
 *   only reply word read is u32 +0x08, mapped by mapper A FUN_035aada8
 *   (0 -> 0).  No echo is compared.  Initial out +0x08 is 0 (not the
 *   0xEFFFFFFF sentinel of 0x0109), which matters only if no reply arrives.
 *   Consumer FUN_03557d94 (sequence_set_gamma_disp_assist): result 0 calls
 *   FUN_03594ac4 -> FUN_035b1858, which is `str wzr,[x1]` only: no second CP
 *   request.  Nonzero result takes the error branch.
 * Reply: 12 bytes to the request's src (one-shot 0x81CFxxxx scoped qid),
 * memset 0, u32 +0x08 = 0 (status 0 -> mapper A -> 0).  m->src 0x92840747.
 * Bound [A]: 8 replies; the 9th match is refused with no ack.  A matched
 * request with src 0 is refused (nowhere to publish).  With the property off
 * this matcher is never reached and the 0x92840747 verdict is unchanged.
 */
#define A6700_CP_SVC9284_LEN         10U         /* [O] request len 0xa */
#define A6700_CP_SVC9284_REPLY_LEN   12U         /* [O] outlen 0xc */
#define A6700_CP_SVC9284_BOUND       8U          /* [A] 9th match is refused */

static bool a6700_cp_svc9284_is_request(const A6700CpReq *r)
{
    return r->len == A6700_CP_SVC9284_LEN &&
           r->rawlen >= A6700_CP_SVC9284_LEN &&
           r->w[0] == 0x0161200DU &&        /* u16 0x200d | u16 0x0161 << 16 */
           r->w[1] == 0x8001000AU &&        /* u16 0x000a | u16 0x8001 << 16 */
           r->raw[8] <= 4U &&               /* mode byte: the sender's {0..4} */
           r->raw[9] == 0x00U;
}

static void a6700_cp_svc9284_build_reply(uint8_t out[A6700_CP_SVC9284_REPLY_LEN])
{
    memset(out, 0, A6700_CP_SVC9284_REPLY_LEN);
    stl_le_p(out + 0x08, 0);     /* [A] status 0 -> mapper A -> 0 (only read word) */
}

/*
 * cp-adf-svc0330=on (E9348; needs cp-adf-status-reply=on, stage 3): the
 * 0x92840747 cmd 0x0330 len 10 row, adf_set_volume.  Sender and reply
 * contract: E9339 (AP side, WAIT, 12-byte reply, status u32 +0x08).  CP
 * handler: E9347 (FUN_00653988 -> FUN_006539A0).  Its reply body is the
 * constant 12 bytes 04 20 11 83 0c 00 01 00 00 00 00 00 on every path:
 * the volume function FUN_00176240 writes only out+4 and returns 0, and its
 * audio vtable call does not reach the reply.  [A] the dispatch of cmd 0x0330
 * to FUN_00653988 (E9347 section 5; Ghidra reports zero direct callers, the
 * table is undecoded).  The request byte raw[8] is the volume code: the
 * volume function maps 1..0x10 and logs above that, and the reply does not
 * depend on it.  The matcher accepts raw[8] <= 0x10 [A] and refuses any
 * other value.  Bound [A]: A6700_CP_SVC0330_BOUND (8) acks.
 */
#define A6700_CP_SVC0330_LEN         10U         /* [O] request len 0xa */
#define A6700_CP_SVC0330_REPLY_LEN   12U         /* [O] outlen 0xc */
#define A6700_CP_SVC0330_BOUND       8U          /* [A] 9th match is refused */

static bool a6700_cp_svc0330_is_request(const A6700CpReq *r)
{
    return r->len == A6700_CP_SVC0330_LEN &&
           r->rawlen >= A6700_CP_SVC0330_LEN &&
           r->w[0] == 0x0330200DU &&        /* u16 0x200d | u16 0x0330 << 16 */
           r->w[1] == 0x8001000AU &&        /* u16 0x000a | u16 0x8001 << 16 */
           r->raw[8] <= 0x10U &&            /* volume code [A], see above */
           r->raw[9] == 0x00U;
}

static void a6700_cp_svc0330_build_reply(uint8_t out[A6700_CP_SVC0330_REPLY_LEN])
{
    /* E9347 section 4, FUN_006539A0: u16 0x2004, 0x8311, 0x000c, 0x0001, u32 0 */
    static const uint8_t body[A6700_CP_SVC0330_REPLY_LEN] = {
        0x04, 0x20, 0x11, 0x83, 0x0c, 0x00, 0x01, 0x00,
        0x00, 0x00, 0x00, 0x00,
    };

    memcpy(out, body, A6700_CP_SVC0330_REPLY_LEN);
}

/*
 * cp-adf-svc033f=on (E9362; needs cp-adf-status-reply=on, stage 3): the
 * 0x92840747 cmd 0x033f len 8 row, ADF SYS_GET_SYSTEM_SOUND_ADDRESS (CP
 * name-table index 329, wire = index + 502; E9356).  AP wrapper
 * adf_sys_get_system_sound_address (appFw 0x35b3b88, sends the row
 * {0x200d, 0x033f, 8, 0x8001}) and its consumer regist_beep_signals_i
 * (0x332c68c, status word at out+0x00 must be 0, payload at out+0x08 is the
 * uint64 beep-signal address).  CP handler: 0x66a68a (E9356 section 3): the
 * lookup key 0x00FA01A0 -> index 0x12 -> pointer 0x01A1463F; status r6 = 0 on
 * success; the reply is {u64 payload at body+0, u32 status at body+8} with a
 * 0x18-byte body (builder 0x66a70c, E9362 section 2).
 * Reply labels: status 0 [O] (lookup succeeds, handler path of 0x66a68a);
 * payload 8 zero bytes [O] from the standalone-CP boot-state RAM dump
 * (f12-cp-ram2, 0x01A1463F = 00 x8 at 60 s guest); the value is boot-state
 * dependent [A] (the sound-data load after boot could change it).  The
 * 24-byte length is the builder's header length 0x18 [O].
 * Bound [A]: A6700_CP_SVC033F_BOUND (8) acks.  Fail-closed matcher.
 */
#define A6700_CP_SVC033F_LEN         8U          /* [O] request len 0x8 */
#define A6700_CP_SVC033F_REPLY_LEN   24U         /* [O] builder header len 0x18 */
#define A6700_CP_SVC033F_BOUND       8U          /* [A] 9th match is refused */

static bool a6700_cp_svc033f_is_request(const A6700CpReq *r)
{
    return r->len == A6700_CP_SVC033F_LEN &&
           r->rawlen >= A6700_CP_SVC033F_LEN &&
           r->w[0] == 0x033F200DU &&        /* u16 0x200d | u16 0x033f << 16 */
           r->w[1] == 0x80010008U;          /* u16 0x0008 | u16 0x8001 << 16 */
}

/*
 * cp-adf-so10=on (F12; needs cp-adf-status-reply=on, stage 3): the
 * 0x92840747 len-10 rows cmd 0x0142 and 0x015a, ACK ONLY.
 * Sender decodes, all [O] (appFw, Ghidra :8090 read-only, VA = ELF + 0x100000):
 *   FUN_035b111c (cmd 0x0142), FUN_035b117c (cmd 0x015a) are identical wrappers: header {0x200d, cmd, 0x000a, 0x8001},
 *   u16 arg = (*in != 0), then FUN_035acb20(&hdr, 10) and `*out = 0`.
 *   FUN_035acb20 is infra_wrapper_bb::detail::send_no_wait_with_main_thread_i
 *   (its own assert string): osal_valloc_msg_wait + memcpy + osal_set_msg_src
 *   + osal_snd_msg(0x92840747); it never receives, so no reply is awaited.
 *   The wrappers never read a CP value (`*out = 0` is a constant).
 * So the rows are send-only and the AP-side ack is the only thing the sender
 * needs from the ring (a free slot).  The CP-side effect (what the CP does
 * with the setting) is NOT modelled [A]; the message is dropped after the ack.
 * Exact match: dst 0x92840747, len 10, w0 = (cmd << 16) | 0x200d, w1 =
 * 0x8001000a, raw[8] in {0, 1} (the bool arg), raw[9] == 0.  Bound [A]: 8 acks
 * per cmd; the 9th match is refused.  Any other shape of these cmds is refused.
 *
 * Second step (same property): cmd 0x0145 (FUN_035b11dc / FUN_035b124c, via
 * send_no_wait_i FUN_035ade48, its own assert string): len 24, header w1
 * 0x80010018, raw[8..15] one of the two constants the wrappers build
 * (0x0000000101000000 or 0x0101010000010101, little endian), raw[16..23] is
 * the sender's own id (DAT_142640f8) and is not constrained [A].  Same
 * send-only contract: no receive, `*out = 0`.  Cmd 0x0160 (FUN_035b13bc) and
 * cmd 0x011b (FUN_035b12cc) are decoded send-only too but are deliberately
 * not in this table: no run has reached them.
 */
#define A6700_CP_SO10_LEN            10U         /* [O] request len 0xa */
#define A6700_CP_SO10_BOUND          8U          /* [A] 9th match per cmd is refused */

/*
 * E9418 PROBE (cp-adf-so10-vdf, default off): entries 3..5 are only
 * reachable with that property.  All three are send-only [O] (E9416 item 2,
 * FUN_035b12cc / FUN_035b13bc / FUN_035b0ed8 -> send_no_wait_i, `*out` const):
 *   0x011b len 10: raw[8] == 3, raw[9] in 1..16 (FUN_035b12cc)
 *   0x0160 len 10: as 0x015a (bool arg, FUN_035b13bc)
 *   0x0150 len 20: w1 0x80010014, raw[8] in {0,1,2}, raw[9..19] zero
 *                  (FUN_035b0ed8: u64 at +8 = 1/0/2, u32 at +16 = 0)
 * Not a fidelity claim; the CP-side effect is not modelled [A].
 */
#define A6700_CP_SO10_BASE_N         3U
static const uint16_t a6700_cp_so10_cmds[6] = {
    0x0142, 0x015a, 0x0145, 0x011b, 0x0160, 0x0150
};

/* index of the matching cmd in a6700_cp_so10_cmds, or -1 */
static int a6700_cp_so10_cmd_index(const A6700CpReq *r, bool vdf)
{
    unsigned i;
    unsigned n = vdf ? ARRAY_SIZE(a6700_cp_so10_cmds) : A6700_CP_SO10_BASE_N;

    for (i = 0; i < n; i++) {
        if ((r->w[0] >> 16) == a6700_cp_so10_cmds[i]) {
            return i;
        }
    }
    return -1;
}

static bool a6700_cp_so10_is_request(const A6700CpReq *r)
{
    uint16_t cmd = r->w[0] >> 16;

    if (cmd == 0x0150) {
        unsigned i;

        if (!(r->len == 20U && r->rawlen >= 20U &&
              (r->w[0] & 0xFFFFU) == 0x200DU &&
              r->w[1] == 0x80010014U && r->raw[8] <= 2U)) {
            return false;
        }
        for (i = 9; i < 20; i++) {
            if (r->raw[i]) {
                return false;
            }
        }
        return true;
    }
    if (cmd == 0x011b) {
        return r->len == A6700_CP_SO10_LEN &&
               r->rawlen >= A6700_CP_SO10_LEN &&
               (r->w[0] & 0xFFFFU) == 0x200DU &&
               r->w[1] == 0x8001000AU &&
               r->raw[8] == 3U && r->raw[9] >= 1U && r->raw[9] <= 16U;
    }
    if (cmd == 0x0145) {
        static const uint8_t k0[8] = { 0, 0, 0, 1, 1, 0, 0, 0 };
        static const uint8_t k1[8] = { 1, 1, 1, 0, 0, 1, 1, 1 };

        return r->len == 24U && r->rawlen >= 24U &&
               (r->w[0] & 0xFFFFU) == 0x200DU &&
               r->w[1] == 0x80010018U &&
               (!memcmp(r->raw + 8, k0, 8) || !memcmp(r->raw + 8, k1, 8));
    }
    return r->len == A6700_CP_SO10_LEN &&
           r->rawlen >= A6700_CP_SO10_LEN &&
           (r->w[0] & 0xFFFFU) == 0x200DU &&
           r->w[1] == 0x8001000AU &&        /* u16 0x000a | u16 0x8001 << 16 */
           r->raw[8] <= 0x01U &&            /* bool arg [O] */
           r->raw[9] == 0x00U;
}

/*
 * E9418 PROBE (cp-adf-svc0165-zero=on, default off; needs
 * cp-adf-status-reply=on, stage 3): 0x92840747 cmd 0x0165
 * VDF_DISP_SET_PANEL_RESOLUTION.  Sender FUN_035b1344 [O]: header {0x200d,
 * 0x0165, len 10, 0x8001}, u16 arg at +8 == 2, send_and_wait_cmp_i without
 * timeout, 12-byte reply, only u32 +8 used (status 0 -> success).  The reply
 * is a zero-status STAND-IN (header id field a placeholder, E9416 section 6),
 * not a verified CP reply: the real status needs a live VDF display task [U].
 * Bound [A]: 8 replies.  Fail-closed matcher.
 */
#define A6700_CP_SVC0165_LEN         10U
#define A6700_CP_SVC0165_REPLY_LEN   12U
#define A6700_CP_SVC0165_BOUND       8U

static bool a6700_cp_svc0165_is_request(const A6700CpReq *r)
{
    return r->len == A6700_CP_SVC0165_LEN &&
           r->rawlen >= A6700_CP_SVC0165_LEN &&
           r->w[0] == 0x0165200DU &&
           r->w[1] == 0x8001000AU &&
           r->raw[8] == 2U && r->raw[9] == 0U;
}

static void a6700_cp_svc0165_build_reply(uint8_t out[A6700_CP_SVC0165_REPLY_LEN])
{
    static const uint8_t body[A6700_CP_SVC0165_REPLY_LEN] = {
        0x04, 0x20, 0x00, 0x00, 0x0c, 0x00, 0x01, 0x00,
        0x00, 0x00, 0x00, 0x00,
    };

    memcpy(out, body, A6700_CP_SVC0165_REPLY_LEN);
}

static void a6700_cp_svc033f_build_reply(uint8_t out[A6700_CP_SVC033F_REPLY_LEN])
{
    /* E9362: payload 8 bytes (boot-state zero, E9356 section 5), status u32 0
     * at +0x08 (handler status r6 = 0), then zero padding to the 0x18 length. */
    memset(out, 0, A6700_CP_SVC033F_REPLY_LEN);
    stl_le_p(out + 0x08, 0);     /* [O] status 0 -> mapper A -> 0 */
}

/*
 * cp-vdf-timecode=on (stage 3): the 0x9059000E len 52 row, VDF service
 * cmd 0x0205 set_timecode.
 * Sender [O] (ap-send-trace run, frames matched to appFw.so code bytes):
 * thread "SeqQueueCommon", model::sequence_boot::run_i (Ghidra 0x332dfa4,
 * call 0x33303c0) -> FUN_03594a44 -> infra_wrapper_bb::detail::
 * vdf_srvc_set_timecode (0x35b14a8).  It builds the 28-byte body {u16
 * 0x2001, u16 0x0205, u16 0x001c, u16 1, u8 sel=1, zeros; u8 is_valid at
 * body+0x10 is 0 or 1 (0x35b160c)} and sends it with FUN_035ce2bc
 * (DataflowInfra SetDataflowMsg + SendASync), so the ring payload is the
 * 0x18-byte dataflow header {reply id = src, 0xa0a0a0a0, u16 count 1, u16
 * 0x34, u32 0x18, u32 0x34, u32 0} plus the body.  It then WAITS:
 * FUN_035ce4e8 -> DataflowInfraReceiver::ReceiveASync(src, msg, 0xffffffff)
 * (no timeout) and GetMsg(buf, 12); the caller reads only u32 +8 and maps
 * 0 to success (FUN_035abe0c).  AP library [O] (dataflowInfraFramework.so
 * 0x33b74, 0x32280): a reply with 0xa0a0a0a0 at +4 is a dataflow message;
 * GetMsg needs u16 count != 0 at +8, reads the sub-message at +[+0xc] and
 * copies its u16 length (+4) bytes, which must be <= 12.
 * CP handler [O] (cpapp-b, VDF::VdfSrvcCmdSetTimeCode, vtable 0xd046c8):
 * GetId 0x6b8dd2 = (0x2001, 0x0205); Validate 0x6b8de2 replies status 1
 * unless body[0] != 0, body[1] < 2, body[0xc] < 3 (all hold for the AP
 * body above, which is constant); Execute 0x6b8e48 forwards to another
 * task (0x6b8e70, result discarded) and then always replies id 0x1205 with
 * the 4-byte status 0.  No device register is read on this path.
 * Reply wire [I]/[A]: the reply writer (ctx vtable +0x88) is not located.
 * The body {0x2001, 0x1205, 0x000c, 1, u32 0} follows the VDF service's
 * own 12-byte sends (0x6b8480: {0x2001, 0x120c, 0x000c, 1, u32}) [I]; it is
 * wrapped by the CP SetDataflowMsg 0x6778b4 header {reply id 0, 0xa0a0a0a0,
 * u16 1, u16 0x24, u32 0x18, u32 0x24} [O for that function]; the last
 * header word 0 is [A].  The AP reads only the length and u32 +8.
 * Bound [A]: A6700_CP_VDFTC_BOUND (8) acks.
 */
#define A6700_CP_VDFTC_QID          0x9059000EU /* [O] VDF service qid */
#define A6700_CP_VDFTC_LEN          0x34U       /* [O] 0x18 header + 0x1c body */
#define A6700_CP_VDFTC_REPLY_LEN    0x24U       /* 0x18 header + 12-byte body */
#define A6700_CP_VDFTC_BOUND        8U          /* [A] 9th match is refused */

/*
 * E9555 (cp-adf-vdf020b, default off): the 0x9059000e VDF row that stops the
 * settings-loading boot at head 32 (E9418 section 1 item 2, E9555 section 5).
 * Layout [O] from the E9555 dump, first 32 bytes:
 *   0..3    sender id = r->src (0x81cf61cd)
 *   4..7    marker a0 a0 a0 a0
 *   8..23   dataflow header 01 00 28 00 18 00 00 00 28 00 00 00 7f 00 00 00
 *   24..31  payload 01 20 0b 02 10 00 01 00 (VDF cmd 0x020b)
 *   32..39  not captured in the E9555 dump [U]: not constrained here
 * Send-only per the machine source (FUN_035b141c, SendAsync; E9555 section 6):
 * ack only, no reply, nothing published. Bound [A] 8 acks. The CP-side
 * effect of cmd 0x020b is not modelled; not a fidelity claim.
 */
#define A6700_CP_VDF020B_LEN        40U         /* [O] row len */
#define A6700_CP_VDF020B_CHECK      32U         /* [O] bytes verified */
#define A6700_CP_VDF020B_BOUND      8U          /* [A] 9th match is refused */

static bool a6700_cp_vdf020b_is_request(A6700CpStub *s, const A6700CpReq *r)
{
    static const uint8_t tmpl[A6700_CP_VDF020B_CHECK] = {
        0x00, 0x00, 0x00, 0x00, 0xa0, 0xa0, 0xa0, 0xa0,   /* src, marker */
        0x01, 0x00, 0x28, 0x00, 0x18, 0x00, 0x00, 0x00,   /* dataflow header */
        0x28, 0x00, 0x00, 0x00, 0x7f, 0x00, 0x00, 0x00,
        0x01, 0x20, 0x0b, 0x02, 0x10, 0x00, 0x01, 0x00,   /* 0x2001 0x020b */
    };
    uint8_t b[A6700_CP_VDF020B_CHECK];
    unsigned i;

    if (r->len != A6700_CP_VDF020B_LEN ||
        !a6700_cp_ap_ram(s, r->pa, A6700_CP_VDF020B_LEN)) {
        return false;
    }
    a6700_cp_read(s->as, r->pa, b, sizeof(b));
    if (ldl_le_p(b) != r->src) {
        return false;                   /* sender id must be the row's src */
    }
    for (i = 4; i < A6700_CP_VDF020B_CHECK; i++) {
        if (b[i] != tmpl[i]) {
            return false;
        }
    }
    return true;
}

static bool a6700_cp_vdftc_is_request(A6700CpStub *s, const A6700CpReq *r)
{
    static const uint8_t tmpl[A6700_CP_VDFTC_LEN] = {
        0x00, 0x00, 0x00, 0x00, 0xa0, 0xa0, 0xa0, 0xa0,   /* src, marker */
        0x01, 0x00, 0x34, 0x00, 0x18, 0x00, 0x00, 0x00,   /* 1, 0x34, 0x18 */
        0x34, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,   /* 0x34, 0 */
        0x01, 0x20, 0x05, 0x02, 0x1c, 0x00, 0x01, 0x00,   /* 0x2001 0x0205 */
        0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,   /* sel 1 */
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,   /* is_valid +0x28 */
        0x00, 0x00, 0x00, 0x00,
    };
    uint8_t b[A6700_CP_VDFTC_LEN];
    unsigned i;

    if (r->len != A6700_CP_VDFTC_LEN ||
        !a6700_cp_ap_ram(s, r->pa, A6700_CP_VDFTC_LEN)) {
        return false;
    }
    a6700_cp_read(s->as, r->pa, b, sizeof(b));
    if (ldl_le_p(b) != r->src) {
        return false;                   /* reply id must be the row's src */
    }
    for (i = 4; i < A6700_CP_VDFTC_LEN; i++) {
        if (b[i] != tmpl[i] && !(i == 0x28 && b[i] == 1)) {
            return false;
        }
    }
    return true;
}

static void a6700_cp_vdftc_build_reply(uint8_t out[A6700_CP_VDFTC_REPLY_LEN])
{
    static const uint8_t msg[A6700_CP_VDFTC_REPLY_LEN] = {
        0x00, 0x00, 0x00, 0x00, 0xa0, 0xa0, 0xa0, 0xa0,   /* reply id 0 */
        0x01, 0x00, 0x24, 0x00, 0x18, 0x00, 0x00, 0x00,
        0x24, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,   /* last word [A] */
        0x01, 0x20, 0x05, 0x12, 0x0c, 0x00, 0x01, 0x00,   /* 0x2001 0x1205 */
        0x00, 0x00, 0x00, 0x00,                           /* status 0 [O] */
    };

    memcpy(out, msg, A6700_CP_VDFTC_REPLY_LEN);
}

/*
 * cp-adf-svc9004=on (E9305; needs cp-adf-status-reply=on, stage 3): the
 * 0x90040193 len 16 imaging row (pid 0x403d), sender FUN_035f6b94 (ELF
 * 0x34f6b94) through FUN_035f6e4c (selector dispatch) and the lock wrapper
 * FUN_0359d644 (lock (0xa,0x138)).  Decode on :8090 read-only:
 *   request, 16 bytes: u16 0x0005 | u16 0x403d | u32 value | u32 mode |
 *   u8 enable | 0 0 0.  The value is the caller's input word; the mode is
 *   written by a 6-entry jump table on the caller's selector byte (+0x04)
 *   as 0x00008000 or 0x00200000; enable is 0 or 1 (the same table decides).
 *   Observed body: 05 00 3d 40 02 00 00 80 00 80 00 00 01 00 00 00
 *   (value 0x80000002, mode 0x8000, enable 1).
 *   The sender calls the shared imaging helper execute_infra_cmd_i
 *   FUN_035f2360 (force_decompile, assert string) with out != NULL, outlen
 *   0xc: the helper registers a future keyed by the pid (0x403d), sends with
 *   src 0x80020002, then future.get() and memcpy(out, msg, 0xc).  The only
 *   word FUN_035f6b94 reads is out+0x08; it stores (word != 0x0000F000).
 *   The AP imaging receive loop FUN_035edfb4 completes the future keyed by
 *   u16[+0x02] of the reply.
 *   The CP side (cpapp-b.bin, read-only :8089) receives on 0x90040193
 *   (FUN_0044d904), dispatches pid 0x403d to FUN_00ac4fa2 (ctx, request,
 *   request src) and replies only when the request src is the fixed imaging
 *   queue 0x80020002.  The reply builder FUN_00ac7e68 (FUN_0062bdaa with
 *   source 0x90040193, destination 0x80020002, len 0xc) writes:
 *   [O] +0x00 type 1, +0x02 pid 0x403d, +0x04 the request's u32 value
 *   echoed, +0x08 status 0x0000F000.  That 0xF000 is exactly the AP's
 *   success compare; every enable/mode pair the sender can produce reaches
 *   the same builder for src 0x80020002.
 * Implementation: ACK + a 12-byte reply to the request src (0x80020002):
 * memset 0, type 1, pid 0x403d, echo request +0x04, status 0xF000.
 * Strict matcher: len 16, raw[0..1] = 05 00, raw[2..3] = 3d 40, mode in
 * {0x00008000, 0x00200000}, enable <= 1, raw[13..15] = 0, and src exactly
 * 0x80020002 (the CP replies to no other source).  Bound [A]: 8 replies; a
 * 9th match, a different src, or src 0 is refused with a named why and no
 * ack.  With the property off, 0x90040193 keeps the generic "destination
 * not in the allow-list" refusal byte for byte.
 */
#define A6700_CP_SVC9004_QID         0x90040193U /* [O] imaging command channel */
#define A6700_CP_SVC9004_SRC_QID     0x80020002U /* [O] AP imaging receive queue */
#define A6700_CP_SVC9004_LEN         16U         /* [O] request len */
#define A6700_CP_SVC9004_REPLY_LEN   12U         /* [O] CP reply len 0xc */
#define A6700_CP_SVC9004_BOUND       8U          /* [A] 9th match is refused */

static bool a6700_cp_svc9004_is_request(const A6700CpReq *r)
{
    return r->len == A6700_CP_SVC9004_LEN &&
           r->rawlen >= A6700_CP_SVC9004_LEN &&
           r->raw[0] == 0x05U && r->raw[1] == 0x00U &&
           r->raw[2] == 0x3dU && r->raw[3] == 0x40U &&
           (r->w[2] == 0x00008000U || r->w[2] == 0x00200000U) &&
           r->raw[12] <= 1U &&
           r->raw[13] == 0x00U && r->raw[14] == 0x00U &&
           r->raw[15] == 0x00U;
}

static void a6700_cp_svc9004_build_reply(uint8_t out[A6700_CP_SVC9004_REPLY_LEN],
                                         const A6700CpReq *r)
{
    memset(out, 0, A6700_CP_SVC9004_REPLY_LEN);
    out[0x00] = 0x01;                    /* [O] CP type 1 (completion) */
    stw_le_p(out + 0x02, 0x403d);        /* [O] pid: the future key */
    stl_le_p(out + 0x04, r->w[1]);       /* [O] CP echoes the request value */
    stl_le_p(out + 0x08, 0x0000F000U);   /* [O] CP status = AP success compare */
}

/*
 * cp-adf-svc9004-4037=on (E9314; needs cp-adf-svc9004=on, which needs
 * cp-adf-status-reply=on, stage 3): the next 0x90040193 row, pid 0x4037
 * PID_SET_STILL_UNLOCK (appFw id table: Ghidra 0x1995e80 loads name
 * 0x41b3a89 "PID_SET_STILL_UNLOCK" and mov w1,#0x4037).  Observed row
 * (E9310 run-imgqueue-on/model.log:642, idx 38):
 *   dst=0x90040193 len=16 src=0x80020002
 *   body 05 00 37 40 0a 00 00 80 12 00 00 00 ff ff ff ff
 *
 * AP sender FUN_035f6864 (ELF VA 0x34f6864)
 *   infra_wrapper_imaging::detail::set_still_unlock(set_still_unlock_in_t&,
 *   set_still_unlock_out_t&) (assert strings at 0x41b6ba4 / 0x41b7ab8 name it).
 *   Body layout:
 *     +0x00 u32 0x40370005 (TYPE_PARAM_SET 0x05 | pid 0x4037)
 *     +0x04 u32 in[0]                  (config value)
 *     +0x08 u8  selector byte from an 11-entry jump table on in[1]
 *     +0x09..+0x0b 0
 *     +0x0c u32 in[2]                  (config word)
 *   The observed row is in[0]=0x8000000a, in[1]=2 -> 0x12, in[2]=0xffffffff.
 *   The call (0x35f68fc/0x35f6900) passes
 *   FUN_035f2360(0x90040193, body, 0x10, 0, 0, 0): w3=0, x4=NULL (reply
 *   buffer), x5=0 (reply length), then `*out = 0` unconditionally
 *   (0x35f690c).  So this row is SEND-ONLY: no future, no pid key, no wait
 *   and no compare exist; the AP never reads an answer, so no completion may
 *   be invented.
 *
 * CP side [O]: the 0x90040193 receiver FUN_0044d904 dispatches pid 0x4037 to
 *   FUN_00ac534e(ctx, request, request_src) (the tbb case at 0x44d9fe); that
 *   handler reads request +0x04 and +0x08, does state bookkeeping and logs via
 *   FUN_00b28750 - it never calls the reply allocator/sender (contrast the
 *   pid 0x403d handler FUN_00ac4fa2 -> FUN_00ac7e68 -> FUN_0062bdaa).  So the
 *   CP publishes nothing for this pid either; the honest action is the ring
 *   ack alone.  The observed body words w1/w2/w3 are pinned below as [A] of
 *   the observed configuration (a different boot must trip, not be acked).
 *
 * Implementation: a new act A6700_CP_ACT_SVC9004_4037 (LOW ack only, NOT on
 *   the need_msg list, no reply builder and no reply length).  Matcher:
 *   len 16, rawlen >= 16, header 05 00 37 40, w1/w2/w3 exact, and the caller
 *   requires src == 0x80020002.  Bound [A]: 8 acks; a wrong body, a different
 *   src or the 9th match is a named why with no ack.  With the 0x4037 opt-in
 *   off the row keeps the byte-identical E9305/E9310 refusal
 *   "0x90040193: not the pid 0x403d len 16 imaging row (not modelled)".
 */
#define A6700_CP_SVC9004_4037_PID    0x4037U     /* [O] PID_SET_STILL_UNLOCK */
#define A6700_CP_SVC9004_4037_W1     0x8000000aU /* [A] observed +0x04 */
#define A6700_CP_SVC9004_4037_W2     0x00000012U /* [A] observed +0x08 (selector 2) */
#define A6700_CP_SVC9004_4037_W3     0xffffffffU /* [A] observed +0x0c */
#define A6700_CP_SVC9004_4037_BOUND  8U          /* [A] 9th match is refused */
/*
 * E9323: the second observed 0x4037 row (head 43 in E9322 flag-on runs):
 *   05 00 37 40 0f 00 00 80 04 00 00 00 ff ff ff ff
 * Same sender FUN_035f6864 (send-only: FUN_035f2360(0x90040193, body, 0x10,
 * 0, 0, 0), `*out = 0`), in[0] = 0x8000000f, in[1] = 5 (selector table
 * case 5 -> 0x04), in[2] = 0xffffffff.  in[0] is the per-call word of the
 * caller state; the global source of the 0x8000000n family is the counter
 * DAT_05481558 in FUN_035ed634 (starts at 0x80000001), so the value differs
 * per call and is pinned exactly, not generalised.  Bound stays 8 in total.
 */
#define A6700_CP_SVC9004_4037_W1B    0x8000000fU /* [O] head-43 row in[0] */
#define A6700_CP_SVC9004_4037_W2B    0x00000004U /* [O] selector 4 (in[1]=5) */
/*
 * E9324: the third observed 0x4037 row (head 47 in E9323 flag-on run r23b-on):
 *   05 00 37 40 13 00 00 80 0d 00 00 00 ff ff ff ff
 * Same sender FUN_035f6864 (send-only, NULL reply), in[0] = 0x80000013,
 * in[1] = 3 (selector table case 3 -> 0x0d), in[2] = 0xffffffff.  Pinned
 * exactly like pairs A and B; the w1 counter is not generalised.
 */
#define A6700_CP_SVC9004_4037_W1C    0x80000013U /* [O] head-47 row in[0] */
#define A6700_CP_SVC9004_4037_W2C    0x0000000dU /* [O] selector 0x0d (in[1]=3) */

static bool a6700_cp_svc9004_4037_is_request(const A6700CpReq *r)
{
    bool pair_a = r->w[1] == A6700_CP_SVC9004_4037_W1 &&
                  r->w[2] == A6700_CP_SVC9004_4037_W2;
    bool pair_b = r->w[1] == A6700_CP_SVC9004_4037_W1B &&
                  r->w[2] == A6700_CP_SVC9004_4037_W2B;
    bool pair_c = r->w[1] == A6700_CP_SVC9004_4037_W1C &&
                  r->w[2] == A6700_CP_SVC9004_4037_W2C;
    return r->len == A6700_CP_SVC9004_LEN &&
           r->rawlen >= A6700_CP_SVC9004_LEN &&
           r->raw[0] == 0x05U && r->raw[1] == 0x00U &&
           r->raw[2] == 0x37U && r->raw[3] == 0x40U &&
           (pair_a || pair_b || pair_c) &&
           r->w[3] == A6700_CP_SVC9004_4037_W3;
}

/* One row of the cp-seq-reply table (contract comment above). */
typedef struct A6700CpSeqRow {
    const char *name;           /* log name */
    uint32_t dst;               /* the row's request qid, also the reply src */
    uint32_t len;               /* exact request length */
    uint32_t w0, w1;            /* exact first two header words */
    uint8_t raw8_max;           /* raw[8] must be <= this */
    uint32_t reply_len;         /* reply length, all-zero body */
} A6700CpSeqRow;

static const A6700CpSeqRow a6700_cp_seq_rows[A6700_CP_SEQ_NROWS] = {
    {   /* R1: decode 4.1; raw[9..len-1] must be zero (len 10: raw[9] only) */
        .name = "adf_set_hdmi_format",
        .dst = A6700_CP_ADF_QID,
        .len = 10,
        .w0 = 0x032f200dU,      /* u16 0x200d | u16 0x032f << 16 */
        .w1 = 0x8001000aU,      /* u16 0x000a | u16 0x8001 << 16 */
        .raw8_max = 1,
        .reply_len = A6700_CP_SEQ_REPLY_LEN,
    },
    {   /* R2: decode 4.2; raw[9..11] must be zero */
        .name = "hdmi_set_premium_photo",
        .dst = A6700_CP_SEQ_HDMI_QID,
        .len = 12,
        .w0 = 0x01022500U,      /* u16 0x2500 | u16 0x0102 << 16 */
        .w1 = 0x0001000cU,      /* u16 0x000c | u16 0x0001 << 16 */
        .raw8_max = 1,
        .reply_len = A6700_CP_SEQ_REPLY_LEN,
    },
};

/*
 * Shape verdict for 0x92840747 / 0x909A015A with cp-seq-reply=on at stage 3
 * (contract comment above).  A6700CpReq.raw holds the first 32 payload bytes
 * and is filled for min(len, 32) bytes before the dispatch, so raw[8..11] of
 * these 10/12-byte requests are read directly, with no extra AP DRAM read.
 */
static A6700CpAct a6700_cp_seq_shape(A6700CpStub *s, A6700CpReq *r)
{
    unsigned i, b;

    for (i = 0; i < A6700_CP_SEQ_NROWS; i++) {
        const A6700CpSeqRow *row = &a6700_cp_seq_rows[i];

        if (r->dst != row->dst || r->len != row->len ||
            r->w[0] != row->w0 || r->w[1] != row->w1 ||
            r->rawlen < row->len || r->raw[8] > row->raw8_max) {
            continue;
        }
        for (b = 9; b < row->len; b++) {
            if (r->raw[b] != 0) {
                break;
            }
        }
        if (b < row->len) {
            continue;
        }
        if (r->src == 0) {
            r->seq_tripwire = true;
            r->why = "SEQ request with src 0: nowhere to publish the reply";
            return A6700_CP_ACT_REFUSE;
        }
        if (s->seq_replies[i] >= A6700_CP_SEQ_BOUND) {
            r->seq_tripwire = true;
            r->why = i == 0 ? "SEQ adf_set_hdmi_format: bounded at 4 "
                              "replies, no more"
                            : "SEQ hdmi_set_premium_photo: bounded at 4 "
                              "replies, no more";
            return A6700_CP_ACT_REFUSE;
        }
        r->seq_row = i;
        return A6700_CP_ACT_SEQ;
    }
    r->seq_tripwire = true;
    r->why = r->dst == A6700_CP_ADF_QID
             ? "SEQ 0x92840747: not the adf_set_hdmi_format 0x032f row "
               "(data-returning, DMM-coupled, send-only and other cmds are "
               "not modelled)"
             : "SEQ 0x909A015A: not the hdmi_set_premium_photo 0x0102 row "
               "(0x0203/0x0225 and every other cmd are not modelled)";
    return A6700_CP_ACT_REFUSE;
}

/*
 * cp-osd-reply=on: the two osdTrans requests on 0x9281074E that stall the
 * OSD transfer thread after the seq replies.  Governing document:
 * analysis/cp-9281074e-decode.md (sections 4 and 6).
 *
 * Row O1 [O] (decode 4.1): dst 0x9281074E, len 8, bytes {u16 0x2001, 0, 0, 0}
 * (w0 == 0x00002001, w1 == 0), src = osal_dynamic_id(0x2a, 0x280), i.e.
 * (src >> 16) == 0x8280, one-shot.  The sender waits without timeout; a
 * missing reply parks the osdTrans thread forever.  The reply goes to the
 * request's src: length 0x20 (minimum read is 0x1c), reply src 0x9281074E,
 * every byte zero except u32[+0x08].  Header words +0x00..+0x07 are never
 * validated by the receiver.
 *
 * u32[+0x08] [I, with [O] consumer] is the CP-side destination handle of the
 * OSD buffer.  It is published as A6700_CP_DMM_HANDLE (0x8001, bit 15 set =
 * CP pool handle for icdt).  [A] assumption: the value the real CP returns
 * (a fixed OSD-slot handle versus a rotating one) is unobservable from the
 * AP side.  Zero would be accepted by av-cam but would make icdt resolve
 * handle 0 against the AP DMM instead.
 *
 * Row O2 [O]: dst 0x9281074E, len 8, w0 == 0x00002002, w1 == 0, src ==
 * 0x8280074D (an AP-local osdTrans queue).  Fire-and-forget: the ring slot
 * is retired by the ack and nothing is published.  The loopback
 * 0x8280074D / 0x8280076C handlers are AP-local and are never answered.
 *
 * Everything else on 0x9281074E is a tripwire: refused, no ack, no reply.
 * Bound [A]: each row is served at most A6700_CP_OSD_BOUND (8) times; the
 * 9th matching request trips.  E9449 LOOKAHEAD: -machine cp-osd-bound=N
 * raises the bound (one O1 reply per swap present; with 8 the UI frame loop
 * parks on its 9th present, grm::Semaphore::lock 0x0288604D waiting for the
 * osdTrans 0x6003 completion).  The reply content is unchanged, so every
 * reply carries the same [A] handle; default 8 keeps the earlier boundary.
 *
 * Expected effect: O1 ALONE DOES NOT PRODUCE VISIBLE OUTPUT.  It only moves
 * the osdTrans stall to the next boundary, interchip_transfer_async: the
 * icdt path (icdt-handle-resolve 0x9061003C type 0x2a, then pciedma) still
 * has to be modelled before any pixel can appear.
 *
 * Stage 3 only, needs cp-peer=on.  Without the property 0x9281074E keeps
 * today's generic "destination not in the allow-list" refusal byte for byte.
 */
#define A6700_CP_OSD_QID          0x9281074EU   /* [O] osdTrans service */
#define A6700_CP_OSD_REPLY_LEN    0x20U         /* [O] min read 0x1c, padded */
#define A6700_CP_OSD_BOUND        8U            /* [A] 9th request per row trips */

static A6700CpAct a6700_cp_osd_shape(A6700CpStub *s, A6700CpReq *r)
{
    if (r->len == 8 && r->w[1] == 0) {
        if (r->w[0] == 0x00002001U && (r->src >> 16) == 0x8280) {
            if (s->osd_replies >= s->osd_bound) {
                r->osd_tripwire = true;
                r->why = "OSD 0x2001: bounded (cp-osd-bound) replies, no more";
                return A6700_CP_ACT_REFUSE;
            }
            return A6700_CP_ACT_OSD;
        }
        if (r->w[0] == 0x00002002U && r->src == 0x8280074DU) {
            if (s->osd_acks >= s->osd_bound) {
                r->osd_tripwire = true;
                r->why = "OSD 0x2002: bounded (cp-osd-bound) acks, no more";
                return A6700_CP_ACT_REFUSE;
            }
            return A6700_CP_ACT_OSD_ACK;
        }
    }
    r->osd_tripwire = true;
    r->why = "OSD 0x9281074E: not the 0x2001 (src 0x8280xxxx) or 0x2002 "
             "(src 0x8280074D) 8-byte row (every other request is not "
             "modelled)";
    return A6700_CP_ACT_REFUSE;
}

/*
 * E9451 LOOKAHEAD cp-front-key (default off): a labelled stand-in for the CP
 * front-key server 0x90280132.
 *
 * Contract [O] (E9451): AP input.ko FUN_001000e8 sends a 24-byte request with
 * osal_snd_sync_msg (mode-1 page, desc+0x18 = waiter), {[0]=0, [1]=sub,
 * [2]=rc 0}.  input.ko polls it only when its key table holds type-4 (FRONT)
 * records.  The CP server is cpapp-b.bin FUN_0058b6e4, registered by
 * FUN_00bf2288 through FUN_00558884(0x90280132, ..., 0x58b6e5): [0] != 0 gives
 * rc 1, sub 0 fills everything (FUN_00bf97c8 + FUN_00bf65c4 + FUN_00bf94b8),
 * sub 1 only the CAkey words (FUN_00bf97c8: state+0x18..+0x27 -> msg+0x08..
 * +0x17), sub 2/3 the other two parts, other subs rc 2.  The reply is IN PLACE
 * in the request buffer (a synchronous query, not a notification).
 *
 * Transport [I]: the CP server writes the request buffer back to the AP
 * payload PA (desc+0x00), the mirror of the AP's own receive-side sync
 * write-back (pcie-if 0xf60), then sends the status-0 send-ack.  The AP
 * end-send path sees desc+0x18 != 0 and calls pcieif_sleep_wakeup.
 *
 * Stand-in [A]: rc 0, byte [4] = 0 (no port/AD/ACVBATT parts), +0x08 = the
 * front word (released 0x601 [I]: map B type-4 polarity, POWER bit 0 and
 * bits 9/10 report "released" at 1; MENU bit 2 and PLAY bit 1 are pressed at
 * 1), +0x0C..+0x17 = 0.  The word is set by ap-keys names menu / play /
 * power.  Only ch 0, len 24, [0] == 0, sub 0 or 1 at stage 3.  Everything
 * else stays a visible refusal; with the property off this destination keeps
 * the generic "sync request not modelled" refusal byte for byte.
 */
#define A6700_CP_FRONT_QID        0x90280132U   /* [O] CP front-key service */
#define A6700_CP_FRONT_LEN        24U           /* [O] input.ko request */
/* E9454 udate clock distribution (contract at the cp-udate publish) */
#define A6700_CP_UDATE_LEN        0x2CU         /* [O] udate.ko / cpapp 0x44EB90 frame */
#define A6700_CP_UDATE_AP_QID     0x809005C5U   /* [O] AP udate_distribution_thread */
#define A6700_CP_UDATE_CP_QID     0x909005C5U   /* [O] cpapp-b.bin 0x44E68A movw/movt */
#define A6700_CP_FRONT_RELEASED   0x601U        /* [I] word 0x6000, no key down */

static A6700CpAct a6700_cp_front_shape(A6700CpStub *s, unsigned ch,
                                       A6700CpReq *r)
{
    if (s->stage < 3) {
        r->why = "0x90280132 front-key: stage 3 only";
    } else if (ch != 0) {
        r->why = "0x90280132 front-key: channel 1";
    } else if (r->len != A6700_CP_FRONT_LEN ||
               !a6700_cp_ap_ram(s, r->pa, r->len)) {
        r->why = "0x90280132 front-key: not a 24-byte request in AP DRAM";
    } else if ((r->w[0] & 0xffU) != 0 || ((r->w[0] >> 8) & 0xffU) > 1) {
        r->why = "0x90280132 front-key: [0] != 0 or sub not 0/1";
    } else {
        return A6700_CP_ACT_FRONT;
    }
    s->front_trips++;
    return A6700_CP_ACT_REFUSE;
}

/*
 * E9426 PROBE (cp-hdmi-probe-zero, cp-adf-probe-0329-zero,
 * cp-adf-probe-0327-zero; default off, stage 3, need cp-adf-status-reply):
 * zero-status stand-in replies for the rows that stop sequence_boot::run_i
 * (E9420).  Exact match on dst, len and header words; none of these is a
 * verified CP reply (the real CP handlers are undecoded [U]), they only show
 * how far the AP gets.  Request layouts [O, E9419 raw bytes, E9420 4]:
 *   0x909A015A: u16 0x2500, u16 cmd, u16 len, u16 0x0001 (cmd 0x010a len 12,
 *               0x0101 len 16, 0x0117 len 12; the AP reply template header
 *               is {0x2500, cmd|0x8000, 0x000c, 0x0001}, status u32 +8 = 0);
 *   0x92840747: 0d 20 29 03 28 00 01 80 (len 40, 12-byte reply) and
 *               0d 20 27 03 08 00 01 80 (len 8, 28-byte reply).
 * Bounds [A]: 2 replies per kind, 5 for HDMI 0x0117.
 */
static bool a6700_cp_probez_match(A6700CpStub *s, A6700CpReq *r)
{
    static const uint8_t hdr_tpl[8] = { 0x00, 0x25, 0, 0x81, 0x0c, 0, 0x01, 0 };
    unsigned kind;

    if (s->stage < 3 || !s->adf_status_reply || r->rawlen < 8) {
        return false;
    }
    if (r->dst == A6700_CP_SEQ_HDMI_QID && s->probez_hdmi) {
        uint32_t cmd = r->w[0] >> 16;

        if ((r->w[0] & 0xFFFFU) != 0x2500U ||
            (r->w[1] >> 16) != 0x0001U || (r->w[1] & 0xFFFFU) != r->len) {
            return false;
        }
        if (cmd == 0x010aU && r->len == 12) {
            kind = A6700_CP_PZ_HDMI_010A;
        } else if (cmd == 0x0101U && r->len == 16) {
            kind = A6700_CP_PZ_HDMI_0101;
        } else if (cmd == 0x0117U && r->len == 12) {
            kind = A6700_CP_PZ_HDMI_0117;
        } else {
            return false;
        }
        memset(r->pz_reply, 0, sizeof(r->pz_reply));
        memcpy(r->pz_reply, hdr_tpl, sizeof(hdr_tpl));
        r->pz_reply[2] = cmd & 0xFF;
        r->pz_len = 12;
        r->pz_cmd = cmd;
    } else if (r->dst == A6700_CP_ADF_QID && s->probez_0329 &&
               r->len == 40 && r->w[0] == 0x0329200DU &&
               r->w[1] == 0x80010028U) {
        kind = A6700_CP_PZ_ADF_0329;
        memset(r->pz_reply, 0, sizeof(r->pz_reply));
        r->pz_len = 12;
        r->pz_cmd = 0x0329;
    } else if (r->dst == A6700_CP_ADF_QID && s->probez_0327 &&
               r->len == 8 && r->w[0] == 0x0327200DU &&
               r->w[1] == 0x80010008U) {
        kind = A6700_CP_PZ_ADF_0327;
        memset(r->pz_reply, 0, sizeof(r->pz_reply));
        r->pz_len = 28;
        r->pz_cmd = 0x0327;
    } else {
        return false;
    }
    if (r->src == 0) {
        r->why = "E9426 PROBE row with reply qid 0 (nowhere to publish)";
        return false;
    }
    if (s->probez_n[kind] >= A6700_CP_PZ_BOUND(kind)) {
        r->why = "E9426 PROBE row: bounded, no more stand-in replies";
        return false;
    }
    r->pz_kind = kind;
    return true;
}

/*
 * E9429 LOOKAHEAD PROBE cp-seq-probe-zero-sync (default off; needs
 * cp-seq-probe-ackall=on, stage 3).  NOT a fidelity claim: every reply is a
 * zero-status stand-in whose only purpose is to measure how far the AP gets;
 * the real answers come from the real CP in co-sim (M6a).  It only acts on
 * rows the ACKALL probe would ack (every explicit contract runs first:
 * svc033f, svc0165, the E9426 HDMI/0x0329/0x0327 probes, cmd-4, VDFTC, ...).
 * Reply shapes per family, all from the AP receive code (appFw, Ghidra
 * :8090 read-only, E9429 section 2):
 *  ADF 0x92840747 {u16 0x200d, cmd, len, 0x8001}: send_and_wait_cmp_i
 *    FUN_035ad058 receives on its own qid with no header or length check and
 *    memcpy's outlen bytes; callers map u32 +8 == 0 to success (E9418).
 *    Reply: 64 zero bytes (covers every decoded outlen <= 28; proven shapes
 *    0x0165/0x0329 = 12 zero bytes).  Only cmds whose appFw sender is
 *    decoded as calling send_and_wait_cmp_i get a reply (E9429 static scan
 *    of every function building {0x200d, cmd}: a6700_cp_zs_adf_wait[]);
 *    cmds decoded as send_no_wait_i / send_no_wait_with_main_thread_i get
 *    none (a stray reply poisons the next wait on the same scoped qid:
 *    E9429 run 1), any other cmd is UNKNOWN-FAMILY (ack only).
 *  HDMI 0x909A015A {u16 0x2500, cmd, len, 1}: reply {0x2500, cmd|0x8000,
 *    0x000c, 1, u32 status 0} (E9420 template, E9426 run); every decoded
 *    0x2500 sender calls send_and_wait_cmp_i (E9429 scan).
 *  Dataflow {u32 reply id, 0xa0a0a0a0, u16 count, u16 total, u32 0x18, ...}:
 *    the reply id is set on every send (SetReplyId in FUN_035ce2bc), also by
 *    send-only senders (0x2001 cmd 0x020b FUN_035b141c sends and releases
 *    its scoped queue without ReceiveASync), so it does NOT mark a waiter.
 *    GetMsg copies the inner message if its u16 length (+4) fits the
 *    caller's buffer; no header check.  Inner families:
 *    0x2001 (VDF): decoded senders 0x020b and 0x0116 are send-only: no
 *      reply; other cmds UNKNOWN-FAMILY (0x0205 has its own contract);
 *    0x1000 (pin manager, infra_wrapper_dataflow): {0x1000, cmd|0x8000,
 *      0x0020, 2} + 24 bytes; cmd 0 get_infra_pin (FUN_035ce5b8) asserts
 *      (FUN_035ce0ac -> notify_model_system_error) that the returned pin
 *      {+0x18, +0x08, +0x0c, +0x10} equals the requested pin {dst, inner
 *      +0x08, +0x0c, +0x10}, so those are echoed and status +0x1c = 0;
 *      cmd 1 connect (FUN_035ce754) and cmd 2 disconnect (FUN_035ced74)
 *      read status +0x18 = 0.  Other 0x1000 cmds are UNKNOWN-FAMILY.
 *    Wrapper {0, 0xa0a0a0a0, u16 1, u16 tot, u32 0x18, u32 tot, u32 0}.
 *  UFP 0x912503D0 {u32 cmd 0..4}: CP handler 0x3FCB60 replies the request
 *    message itself, length table 0x3FCF70 {20, 12, 40, 8, 8}, u32 +4
 *    status.  Only cmd 4 has a sender decoded as waiting (libupdaterufp
 *    0x1928, E9287) and it has its own contract, so UFP rows here are
 *    acked without reply ("sender not decoded").
 *  DMM 0x9061003C alloc_core {u16 0x20, u32 unit, u32 0, u32 tmo -1, u32 0,
 *    u16 tag 0, u16 mode 1}, len 0x28, any unit (E9433: unit 0x00070817 from
 *    a run_i await task; the byte-exact unit-0x63a contract stays first):
 *    alloc_core waits without timeout (E9216).  Reply = the decoded dmm.ko
 *    0x8020 layout of a6700_cp_dmm_build_reply with unit echo, handle
 *    0x8100 + k [A] (never the contract's 0x8001/0x8002, so an icdt 0x2a
 *    resolve of it stays a visible refusal), extent A6700_CP_DMM_EXTENT [A]
 *    and size A6700_CP_ZS_DMM_SIZE [A].  The size is 0xc800, not the
 *    contract's 0x200000: icdt's interchip_dmm_size_check needs
 *    sum(extent sizes) - offset >= len on both sides, the caller moves the
 *    whole CP allocation (len = the alloc size), and the AP source extent of
 *    the unit-0x00070817 transfer is 0xc800 (E9435 run: `Err size(200000)
 *    dma_size(c800)` / `src`, then notify_model_system_error).
 *  Anything else (or a src without bit 31, or the poison 0xa5a5a5a5): no
 *  reply; an unknown family is logged UNKNOWN-FAMILY with its raw bytes.
 * Bounds [A]: 64 replies per (dst, cmd), 2048 in total.
 * Returns 1 = reply built in r->zs_*, 0 = known family, no reply (why set),
 * -1 = unknown family.
 */
#define A6700_CP_ZS_TOTAL    2048U
#define A6700_CP_ZS_PER_CMD  64U
#define A6700_CP_ZS_DMM_SIZE 0xc800U    /* [A] see above */

static int a6700_cp_zsync_build(A6700CpStub *s, A6700CpReq *r,
                                const char **why)
{
    /* [O] E9429 scan: senders calling send_and_wait_cmp_i (FUN_035ad058) */
    static const uint16_t adf_wait[] = {
        0x0110, 0x0111, 0x0119, 0x011a, 0x011e, 0x011f, 0x0120, 0x0128,
        0x012e, 0x0134, 0x0138, 0x013d, 0x0140, 0x0146, 0x0147, 0x0149,
        0x014c, 0x014f, 0x0152, 0x0153, 0x0156, 0x015e, 0x015f, 0x0161,
        0x0162, 0x0163, 0x0164, 0x0165, 0x0166, 0x0169, 0x016a, 0x016f,
        0x0170, 0x0171, 0x0172, 0x0323, 0x0324, 0x0325, 0x0326, 0x0327,
        0x0328, 0x0329, 0x032a, 0x032b, 0x032c, 0x032d, 0x032e, 0x032f,
        0x0330, 0x0331, 0x0336, 0x0337, 0x0338, 0x0339, 0x033a, 0x033e,
        0x033f, 0x0341, 0x0342, 0x0343, 0x0344, 0x0345, 0x0346, 0x0347,
        0x0400, 0x0401, 0x0402, 0x0404, 0x0405, 0x0406, 0x0408, 0x0409,
        0x0427, 0x0428
    };
    /* [O] E9429 scan: send_no_wait_i / send_no_wait_with_main_thread_i */
    static const uint16_t adf_send_only[] = {
        0x0116, 0x011b, 0x0145, 0x0150, 0x0154, 0x0155, 0x0159, 0x0429,
        0x0118, 0x0142, 0x015a, 0x0160, 0x033b, 0x0500
    };
    static const uint8_t ufp_len[5] = { 20, 12, 40, 8, 8 };
    uint8_t b[64];
    uint32_t n = MIN(r->len, (uint32_t)sizeof(b));
    bool qsrc = (r->src & 0x80000000U) && r->src != 0xA5A5A5A5U;
    unsigned i;

    memset(r->zs_reply, 0, sizeof(r->zs_reply));
    r->zs_len = 0;
    r->zs_cmd = 0xFFFFU;
    r->zs_fam = "?";
    *why = "";
    if (r->len < 8 || !a6700_cp_ap_ram(s, r->pa, n)) {
        return -1;
    }
    memset(b, 0, sizeof(b));
    a6700_cp_read(s->as, r->pa, b, n);

    if (r->dst == A6700_CP_ADF_QID && lduw_le_p(b) == 0x200DU &&
        lduw_le_p(b + 4) == r->len && lduw_le_p(b + 6) == 0x8001U) {
        r->zs_fam = "ADF";
        r->zs_cmd = lduw_le_p(b + 2);
        for (i = 0; i < ARRAY_SIZE(adf_send_only); i++) {
            if (r->zs_cmd == adf_send_only[i]) {
                *why = "decoded send-only (send_no_wait_i)";
                return 0;
            }
        }
        for (i = 0; i < ARRAY_SIZE(adf_wait); i++) {
            if (r->zs_cmd == adf_wait[i]) {
                break;
            }
        }
        if (i == ARRAY_SIZE(adf_wait)) {
            r->zs_fam = "ADF-undecoded-sender";
            return -1;
        }
        if (!qsrc) {
            *why = "src is not a reply qid";
            return 0;
        }
        r->zs_len = 64;
        return 1;
    }
    /*
     * E9436: the only constant destinations of send_and_wait_cmp_i call
     * sites in appFw are 0x909A015A (12), 0x909C015B (2), 0x912F0335 (1) and
     * 0x92840747 (79), none with a send-only site (static scan, E9436).
     * 0x912F0335 is the digital-level service (FUN_035b72ec: u32 3/4
     * request, 24 bytes, out 0x18, status 0 -> OK via table 0x41a62f8);
     * 0x909C015B rows the svc909c contract does not take land here.  Same
     * receive as ADF (no header/length check): 64 zero bytes.
     */
    if ((r->dst == 0x912F0335U || r->dst == 0x909C015BU) && qsrc) {
        r->zs_fam = "BB-WAIT";
        r->zs_cmd = r->w[0] & 0xFFFFU;
        r->zs_len = 64;
        return 1;
    }
    if (r->dst == A6700_CP_SEQ_HDMI_QID && lduw_le_p(b) == 0x2500U &&
        lduw_le_p(b + 4) == r->len && lduw_le_p(b + 6) == 1U) {
        r->zs_fam = "HDMI";
        r->zs_cmd = lduw_le_p(b + 2);
        if (!qsrc) {
            *why = "src is not a reply qid";
            return 0;
        }
        stw_le_p(r->zs_reply, 0x2500);
        stw_le_p(r->zs_reply + 2, r->zs_cmd | 0x8000U);
        stw_le_p(r->zs_reply + 4, 12);
        stw_le_p(r->zs_reply + 6, 1);
        r->zs_len = 12;
        return 1;
    }
    if (ldl_le_p(b + 4) == 0xA0A0A0A0U && r->len >= 32 &&
        lduw_le_p(b + 8) >= 1U && ldl_le_p(b + 12) == 0x18U) {
        uint16_t svc = lduw_le_p(b + 24);
        uint16_t ilen = lduw_le_p(b + 28);
        uint8_t *in = r->zs_reply + 0x18;
        unsigned tot;

        r->zs_cmd = lduw_le_p(b + 26);
        if (svc == 0x2001U) {
            r->zs_fam = "DATAFLOW-2001";
            if (r->zs_cmd == 0x020bU || r->zs_cmd == 0x0116U) {
                *why = "decoded send-only (FUN_035ce2bc, no ReceiveASync)";
                return 0;
            }
            return -1;
        } else if (svc == 0x1000U &&
                   (r->zs_cmd == 0 || r->zs_cmd == 1 || r->zs_cmd == 2)) {
            r->zs_fam = "DATAFLOW-1000";
        } else {
            r->zs_fam = "DATAFLOW-?";
            return -1;
        }
        if (ldl_le_p(b) != r->src || !qsrc) {
            *why = "dataflow reply id != src (no reply qid)";
            return 0;
        }
        if (ilen + 24U != r->len) {
            r->zs_fam = "DATAFLOW-?";
            return -1;
        }
        stw_le_p(in, 0x1000);
        stw_le_p(in + 2, r->zs_cmd | 0x8000U);
        stw_le_p(in + 4, 0x20);
        stw_le_p(in + 6, 2);
        if (r->zs_cmd == 0) {
            if (r->len < 24 + 0x14) {
                r->zs_fam = "DATAFLOW-?";
                return -1;
            }
            memcpy(in + 0x08, b + 24 + 0x08, 12);   /* pin words 1..3 */
            stl_le_p(in + 0x18, r->dst);            /* pin word 0 */
        }
        tot = 0x18 + 0x20;
        stl_le_p(r->zs_reply + 4, 0xA0A0A0A0U);
        stw_le_p(r->zs_reply + 8, 1);
        stw_le_p(r->zs_reply + 10, tot);
        stl_le_p(r->zs_reply + 12, 0x18);
        stl_le_p(r->zs_reply + 16, tot);
        r->zs_len = tot;
        return 1;
    }
    if (r->dst == A6700_CP_DMM_QID && r->len == A6700_CP_DMM_REQ_LEN &&
        lduw_le_p(b) == A6700_CP_DMM_T_ALLOC && ldl_le_p(b + 0x08) == 0 &&
        ldl_le_p(b + 0x0c) == 0xFFFFFFFFU && ldl_le_p(b + 0x10) == 0 &&
        lduw_le_p(b + 0x14) == 0 && lduw_le_p(b + 0x16) == 1) {
        r->zs_fam = "DMM-ALLOC";
        r->zs_cmd = A6700_CP_DMM_T_ALLOC;
        if (!qsrc) {
            *why = "src is not a reply qid";
            return 0;
        }
        stw_le_p(r->zs_reply + 0x00, 0x8020);
        stw_le_p(r->zs_reply + 0x08, 1);
        stl_le_p(r->zs_reply + 0x0c, 0x8100U + s->zsync_dmm_n);
        stl_le_p(r->zs_reply + 0x10, ldl_le_p(b + 0x04));
        stq_le_p(r->zs_reply + 0x18, A6700_CP_DMM_EXTENT);
        stl_le_p(r->zs_reply + 0x20, A6700_CP_ZS_DMM_SIZE);
        r->zs_len = A6700_CP_DMM_REPLY_LEN;
        return 1;
    }
    /*
     * icdt 0x2a handle->extent resolve of a handle this probe issued (the
     * cp-icdt-reply contract answers only 0x8001/0x8002): the decoded 0x802a
     * reply of a6700_cp_icdt_build_reply with the same [A] extent.
     */
    if (r->dst == A6700_CP_DMM_QID && r->len == A6700_CP_DMM_REQ_LEN &&
        lduw_le_p(b) == A6700_CP_DMM_T_ICDT) {
        uint8_t want[A6700_CP_DMM_REQ_LEN] = { 0 };
        uint32_t h = ldl_le_p(b + 0x08);

        r->zs_fam = "DMM-ICDT";
        r->zs_cmd = A6700_CP_DMM_T_ICDT;
        stw_le_p(want, A6700_CP_DMM_T_ICDT);
        stl_le_p(want + 0x08, h);
        if (memcmp(b, want, sizeof(want)) || h < 0x8100U ||
            h >= 0x8100U + s->zsync_dmm_n) {
            return -1;
        }
        if (!qsrc) {
            *why = "src is not a reply qid";
            return 0;
        }
        stw_le_p(r->zs_reply + 0x00, A6700_CP_ICDT_T_REPLY);
        stw_le_p(r->zs_reply + 0x08, 1);
        stl_le_p(r->zs_reply + 0x0c, h);
        stq_le_p(r->zs_reply + 0x18, A6700_CP_DMM_EXTENT);
        stl_le_p(r->zs_reply + 0x20, A6700_CP_ZS_DMM_SIZE);
        r->zs_len = A6700_CP_DMM_REPLY_LEN;
        return 1;
    }
    /*
     * Other appFw DMM helpers (E9434 decode, appFw read-only), all 0x28-byte
     * {u16 type, ...} to 0x9061003C when the handle has bit 15 set or pool 1:
     *  0x23 free_core   FUN_0360d4e8 {+8 handle, +0x14 tag, +0x16 mode 0/2}
     *       waits -1, reads nothing;
     *  0x25 close_core  FUN_0360d900 {+8 handle} waits -1, reads nothing;
     *  0x24 dmm_open    FUN_0360d6c4 {+8 handle, +0xc -1} waits -1, reads
     *       s16 +2 (< 0 error), handle +0xc, addr +0x18, size +0x20;
     *  0x21 alloc_share FUN_0360dc74 {+4 unit, +8 handle} same reads;
     *  0x18 get_unit_size FUN_0360de94 {+4 unit} waits -1, reads s16 +2 and
     *       u32 +0x10 (size);
     *  0x2b free_without_cmp FUN_0360dae0: send-only (no receive): no reply.
     * Reply: {type | 0x8000, s16 0, +6 tag echo, +8 count 1, +0xc handle
     * echo, +0x10 unit echo (0x18: size), +0x18 extent, +0x20 size} with the
     * model's [A] extent constants.  Handles must have bit 15 set.
     */
    if (r->dst == A6700_CP_DMM_QID && r->len == A6700_CP_DMM_REQ_LEN) {
        uint16_t ty = lduw_le_p(b);
        uint32_t h = ldl_le_p(b + 0x08);

        if (ty == 0x2bU) {
            r->zs_fam = "DMM";
            r->zs_cmd = ty;
            *why = "decoded send-only (dmm_free_without_cmp FUN_0360dae0)";
            return 0;
        }
        if (ty == 0x23U || ty == 0x25U || ty == 0x24U || ty == 0x21U ||
            ty == 0x18U) {
            r->zs_fam = "DMM";
            r->zs_cmd = ty;
            if (ty != 0x18U && !(h & 0x8000U)) {
                return -1;
            }
            if (!qsrc) {
                *why = "src is not a reply qid";
                return 0;
            }
            stw_le_p(r->zs_reply + 0x00, 0x8000U | ty);
            stw_le_p(r->zs_reply + 0x06, lduw_le_p(b + 0x14));
            stw_le_p(r->zs_reply + 0x08, 1);
            stl_le_p(r->zs_reply + 0x0c, h);
            stl_le_p(r->zs_reply + 0x10, ty == 0x18U ? A6700_CP_ZS_DMM_SIZE :
                     ldl_le_p(b + 0x04));
            stq_le_p(r->zs_reply + 0x18, A6700_CP_DMM_EXTENT);
            stl_le_p(r->zs_reply + 0x20, A6700_CP_ZS_DMM_SIZE);
            r->zs_len = A6700_CP_DMM_REPLY_LEN;
            return 1;
        }
    }
    if (r->dst == A6700_CP_UFP_QID) {
        uint32_t cmd = ldl_le_p(b);

        r->zs_fam = "UFP";
        r->zs_cmd = cmd;
        if (cmd > 4 || r->len != ufp_len[cmd]) {
            return -1;
        }
        /*
         * E9435: every libupdaterufp sender waits (osal_rcv_msg_tmo -1 after
         * each osal_snd_msg: cmd 1 len 12 at 0x1850, cmd 3/4 len 8 at
         * 0x1930, cmd 2 len 40 at 0x1a2c, cmd 0 len 20 at 0x1dc0) and checks
         * reply +0 == cmd and the u32 +4 status (cmd 0 accepts 0/2/3/4).
         * Reply = the CP handler's shape (request echoed, +4 status 0;
         * cmd 0: version bytes +8..+0x11 zero).
         */
        if (!qsrc || ((r->src & 0x0FFFFFFFU) >> 16) != 0x11DU) {
            *why = "src is not a 0x11D reply qid";
            return 0;
        }
        memcpy(r->zs_reply, b, ufp_len[cmd]);
        stl_le_p(r->zs_reply + 4, 0);
        if (cmd == 0) {
            memset(r->zs_reply + 8, 0, 10);
        }
        r->zs_len = ufp_len[cmd];
        return 1;
    }
    return -1;
}

static A6700CpAct a6700_cp_classify(A6700CpStub *s, unsigned ch,
                                    unsigned mode, A6700CpReq *r)
{
    unsigned i;
    int row;
    A6700CpAct qact;
    const char *why;

    r->pa = ldq_le_p(r->desc);
    r->len = ldl_le_p(r->desc + 0x08);
    r->dst = ldl_le_p(r->desc + 0x0c);
    r->src = ldl_le_p(r->desc + 0x10);
    r->status = ldl_le_p(r->desc + 0x14);
    r->waiter = ldq_le_p(r->desc + 0x18);
    memset(r->w, 0, sizeof(r->w));
    memset(r->raw, 0, sizeof(r->raw));
    r->rawlen = 0;
    r->why = NULL;
    r->tripwire = false;
    r->opt_tripwire = false;
    r->capid_tripwire = false;
    r->capid_cmd = 0;
    r->capidtbl_tripwire = false;
    r->capidtbl_op = 0;
    r->capidtbl_acked = 0;
    r->seq_tripwire = false;
    r->seq_row = 0;
    r->osd_tripwire = false;
    r->icdt_tripwire = false;
    r->adf016a_tripwire = false;
    r->adf_async_tripwire = false;
    r->img_set_tripwire = false;
    r->img_set_row = 0;
    r->imgq_row = 0;
    r->adf_status_tripwire = false;
    r->adf_status_row = 0;
    r->pz_kind = 0;
    r->pz_len = 0;
    r->pz_cmd = 0;
    memset(r->pz_reply, 0, sizeof(r->pz_reply));

    if (r->len >= 4 && a6700_cp_ap_ram(s, r->pa, r->len)) {
        r->rawlen = MIN(r->len, sizeof(r->raw));
        a6700_cp_read(s->as, r->pa, r->raw, r->rawlen);
        memcpy(r->w, r->raw, MIN(r->rawlen, sizeof(r->w)));
        for (i = 0; i < 4; i++) {
            r->w[i] = le32_to_cpu(r->w[i]);
        }
    }
    if (r->status != 1) {
        r->why = "descriptor status is not 1 (request)";
    } else if ((mode == 1) != (r->waiter != 0)) {
        r->why = "page mode and desc+0x18 disagree (undecoded sync/async)";
    } else if (mode == 1 && s->front_key && r->dst == A6700_CP_FRONT_QID) {
        return a6700_cp_front_shape(s, ch, r);
    } else if (mode == 1) {
        r->why = "sync request: 0xf64/0x3160 paths not modelled";
    } else if (ch != 0) {
        r->why = "channel 1: no doorbell line modelled";
    } else if (r->len < 4 || !a6700_cp_ap_ram(s, r->pa, r->len)) {
        r->why = "payload PA outside AP DRAM or len < 4";
    } else {
        switch (r->dst) {
        case 0x92A208FCU:   /* upm off-sequence notify, 96 B */
            if (s->stage < 2) {
                r->why = "stage 1: acks disabled";
            } else if (r->len == 96 && r->w[0] == 0 && r->w[1] <= 0xff) {
                return A6700_CP_ACT_ACK;
            } else {
                r->why = "0x92A208FC: not len 96 / w0 0 / w1 <= 0xff";
            }
            break;
        case 0x9092083FU:   /* upm cp-comm forward */
            if (s->stage < 2) {
                r->why = "stage 1: acks disabled";
            } else if (r->len >= 8 && r->len <= 0x84 && !(r->len & 3) &&
                       (r->w[0] >> 16) == 0x92) {
                return A6700_CP_ACT_ACK;
            } else {
                r->why = "0x9092083F: not len 8..0x84 mult. of 4 / w0>>16 0x92";
            }
            break;
        case 0x928708F7U:   /* upm framework core up / av-cam task notify */
            /*
             * Two fire-and-forget producers share this destination and must
             * stay separate classes (cp-unresolved-idx19-20-decode.md):
             *  - upm's upm_notify_wrapper_async sites send {0x0092015A, 1,
             *    0, 0} and stamp src 0x80920021;
             *  - the av-cam.bin (LIRO image) task notify at image file
             *    0x2fb394 sends {0x0092015A, 1, 1, 0} with a constant w2=1
             *    and src 0x82C408AE, then loops in osal_rcv_msg_tmo on its
             *    own event queue (0x82C408AE) - an event loop, not a reply
             *    wait for this message.  Arrival-verified in run-cp-arr1
             *    idx 19 (byte-identical at send and classify time).
             */
            if (s->stage < 2) {
                r->why = "stage 1: acks disabled";
            } else if (r->len == 16 && r->w[0] == 0x0092015AU &&
                       r->w[1] == 1 && r->w[2] == 0 && r->w[3] == 0) {
                return A6700_CP_ACT_ACK;
            } else if (r->len == 16 && r->w[0] == 0x0092015AU &&
                       r->w[1] == 1 && r->w[2] == 1 && r->w[3] == 0 &&
                       r->src == 0x82C408AEU) {
                return A6700_CP_ACT_ACK;
            } else {
                r->why = "0x928708F7: not {0x0092015A, 1, 0/1, 0} (16 B)";
            }
            break;
        case 0x902808ADU: {
            /*
             * av-cam.bin front/CA-key relay (image file 0x2fb2b0,
             * cp-unresolved-idx19-20-decode.md problem 2): valloc(36),
             * copies the caller payload, stores the sub-command relay id
             * at +0x20, never calls osal_set_msg_src (poison), fire and
             * forget.  The five decoded callers pass 0x902808C1..C4 and
             * 0x902802CB.  Structural match: the first 0x20 body bytes
             * were never logged, so only len and the +0x20 relay id are
             * matched; anything else tripwires visibly.
             */
            uint8_t body[36];
            uint32_t sub;

            if (s->stage < 2) {
                r->why = "stage 1: acks disabled";
                break;
            }
            if (r->len != 36 || !a6700_cp_ap_ram(s, r->pa, 36)) {
                r->why = "0x902808AD: not len 36";
                break;
            }
            a6700_cp_read(s->as, r->pa, body, sizeof(body));
            sub = ldl_le_p(body + 0x20);
            if (sub == 0x902808C1U || sub == 0x902808C2U ||
                sub == 0x902808C3U || sub == 0x902808C4U ||
                sub == 0x902802CBU) {
                return A6700_CP_ACT_ACK;
            }
            r->why = "0x902808AD: relay id at +0x20 not 0x902808C1..C4/CB";
            break;
        }
        /*
         * The five classes below are the ACK-OK verdicts of
         * artifacts/a6700-boot/analysis/cp-refused-heads-decode.md
         * (sections 6.1-6.5): every decoded sender is an async
         * fire-and-forget send (FUN_001d5abc flags 0 or the equivalent
         * valloc/set_msg_src/snd_msg pattern, no osal_rcv_msg* for an
         * answer).  A sync variant of the same destinations can never
         * reach these cases: mode-1/sync requests are refused upstream.
         */
        case 0x9101085CU:   /* libObj InfraTp settings (decode 6.1) */
            if (s->stage < 2) {
                r->why = "stage 1: acks disabled";
            } else if ((r->len == 16 && r->w[0] == 1) ||
                       (r->len == 8 && (r->w[0] == 2 || r->w[0] == 5))) {
                return A6700_CP_ACT_ACK;
            } else {
                r->why = "0x9101085C: not len 16/w0 1 or len 8/w0 2|5";
            }
            break;
        case 0x916C0738U:   /* libObj InfraHotshoe events (decode 6.2) */
            if (s->stage < 2) {
                r->why = "stage 1: acks disabled";
            } else if (r->len == 16) {
                return A6700_CP_ACT_ACK;
            } else {
                r->why = "0x916C0738: not len 16";
            }
            break;
        case 0x92A007ECU:   /* libObj InfraSircs ctor/dtor (decode 6.3) */
            if (s->stage < 2) {
                r->why = "stage 1: acks disabled";
            } else if (r->len == 0x38) {
                return A6700_CP_ACT_ACK;
            } else {
                r->why = "0x92A007EC: not len 56";
            }
            break;
        case 0x92F00962U:   /* libAiDictionary notifies (decode 6.4) */
            if (s->stage < 2) {
                r->why = "stage 1: acks disabled";
            } else if ((r->len == 4 && (r->w[0] == 1 || r->w[0] == 3)) ||
                       r->len == 0x68) {
                return A6700_CP_ACT_ACK;
            } else {
                r->why = "0x92F00962: not len 4/w0 1|3 or len 0x68";
            }
            break;
        case 0x92B4086FU:   /* libObj GPS/geo regions (decode 6.5) */
            if (s->stage < 2) {
                r->why = "stage 1: acks disabled";
            } else if (r->len == 1504 &&
                       (r->w[0] == 0x2300U || r->w[0] == 0x2301U ||
                        r->w[0] == 0x2302U || r->w[0] == 0x2303U ||
                        r->w[0] == 0x2304U || r->w[0] == 0x23ffU)) {
                return A6700_CP_ACT_ACK;
            } else {
                r->why = "0x92B4086F: not len 1504 with w0 0x2300..0x2304/23ff";
            }
            break;
        case A6700_CP_UFP_QID:
            /*
             * Stage 3 reply {4, 0} to the updater cmd-4.  Compiled since
             * E9215 and first exercised in run-cp-full1 (two requests,
             * both pulled and receive-acked, gate cp-reply at guest
             * 14.95 s) once the allow-list covered the senders ahead of
             * it in the ring.  Unbounded by design: the two udtr_ufp_exit
             * waiters own one-shot reply qids and retire each message on
             * the receive-ack, so the 4-buffer pool bounds the run.
             */
            if (s->stage < 3) {
                r->why = "0x912503D0 recognised; reply not enabled at this "
                         "stage";
            } else if (r->len == 8 && r->w[0] == A6700_CP_UFP_CMD) {
                if (r->src == 0) {
                    r->why = "cmd-4 with reply qid 0";
                    break;
                }
                return A6700_CP_ACT_CMD4;
            } else {
                r->why = "0x912503D0: not len 8 / cmd 4";
            }
            break;
        case A6700_CP_DMM_QID:
            /*
             * cp-dmm-reply=on: the two pool-1 allocations of appFw init
             * (E9215 3.8); cp-icdt-reply=on: the icdt.ko 0x2a handle->
             * extent resolve (contract comment above).  Stage 3 only, like
             * the cmd-4 reply.  Without the matching property each request
             * family keeps the unchanged default refusal.
             */
            if (s->icdt_reply && (r->w[0] & 0xFFFFU) == A6700_CP_DMM_T_ICDT) {
                /*
                 * The 0x2a resolver is classified before the alloc rules:
                 * with the property a byte-exact resolve is answered and any
                 * other 0x2a shape is a named tripwire; a non-0x2a request
                 * falls through to the alloc rules below.  Without the
                 * property the 0x2a request also falls through, and the
                 * alloc matcher's "icdt handle resolve 0x2a: not modelled"
                 * cp-dmm TRIPWIRE is the unchanged default.
                 */
                if (s->stage < 3) {
                    r->why = "ICDT 0x9061003C recognised; reply is stage 3 "
                             "only";
                    break;
                }
                if (a6700_cp_icdt_is_resolve(s, r, &why)) {
                    if (r->src == 0) {
                        r->icdt_tripwire = true;
                        r->why = "icdt resolve with reply qid 0 (nowhere "
                                 "to publish)";
                        break;
                    }
                    return A6700_CP_ACT_ICDT;
                }
                r->icdt_tripwire = true;
                r->why = why;
                break;
            }
            if (!s->dmm_reply) {
                r->why = "DMM 0x9061003C: reply is a separate opt-in, not modelled";
                break;
            }
            if (s->stage < 3) {
                r->why = "DMM 0x9061003C recognised; reply is stage 3 only";
                break;
            }
            if (a6700_cp_dmm_is_alloc(s, r, &why)) {
                if (r->src == 0) {
                    r->tripwire = true;
                    r->why = "alloc with reply qid 0 (nowhere to publish)";
                    break;
                }
                if (s->dmm_allocs >= A6700_CP_DMM_MAX_ALLOC) {
                    r->tripwire = true;
                    r->why = "third alloc: no free unit modelled, so no handle";
                    break;
                }
                return A6700_CP_ACT_DMM;
            }
            r->tripwire = true;
            r->why = why;
            break;
        case A6700_CP_OPT_QID:
            /*
             * cp-opt-reply=on: the OptionInstall/TimeManagement service
             * (contract comment above).  Stage 3 only, like the cmd-4 and
             * DMM replies.  Without the property this destination keeps
             * today's generic refusal, byte for byte.
             */
            if (!s->opt_reply) {
                r->why = "destination not in the allow-list";
                break;
            }
            if (s->stage < 3) {
                r->why = "OPT 0x90280964 recognised; reply is stage 3 only";
                break;
            }
            return a6700_cp_opt_shape(s, r);
        case A6700_CP_CAPID_QID:
            /*
             * cp-capid-reply=on: the mpr::capidtbl capture-ID-table service
             * (contract comment above).  Stage 3 only, like the cmd-4, DMM
             * and OPT replies.  Without the property this destination keeps
             * today's generic refusal, byte for byte.
             */
            if (!s->capid_reply) {
                r->why = "destination not in the allow-list";
                break;
            }
            if (s->stage < 3) {
                r->why = "CAPID 0x9004015E recognised; reply is stage 3 only";
                break;
            }
            return a6700_cp_capid_shape(s, r);
        case A6700_CP_CAPIDTBL_QID:
            /*
             * cp-capidtbl-reply=on: the mpr::capidtbl table-transfer RPC
             * (contract comment above).  Stage 3 only, like the cmd-4, DMM,
             * OPT and CAPID replies.  Without the property this destination
             * keeps today's generic refusal, byte for byte.
             */
            if (!s->capidtbl_reply) {
                r->why = "destination not in the allow-list";
                break;
            }
            if (s->stage < 3) {
                r->why = "CAPIDTBL 0x92850750 recognised; reply is stage 3 "
                         "only";
                break;
            }
            return a6700_cp_capidtbl_shape(s, r);
        case A6700_CP_OSD_QID:
            /*
             * cp-osd-reply=on: the osdTrans 0x2001 / 0x2002 rows (contract
             * comment above).  Stage 3 only.  Without the property this
             * destination keeps today's generic refusal, byte for byte.
             */
            if (s->osd_reply && s->stage >= 3) {
                return a6700_cp_osd_shape(s, r);
            }
            r->why = "destination not in the allow-list";
            break;
        case A6700_CP_SEQ_HDMI_QID:
        case A6700_CP_ADF_QID:
            /*
             * E9426 PROBE: zero-status stand-in replies (helper comment
             * above).  Exact shapes only; with the three flags off the
             * helper is a no-op, so every verdict below is unchanged.
             */
            if ((s->probez_hdmi || s->probez_0329 || s->probez_0327) &&
                a6700_cp_probez_match(s, r)) {
                return A6700_CP_ACT_PROBEZ;
            }
            /*
             * E9338: cp-adf-svc909a-0127=on (needs cp-adf-status-reply=on):
             * the 0x909A015A cmd 0x0127 len 12 send-only row, ack only.
             * Checked before the cp-seq shape below.  Stage 3 only.  With the
             * property off this block is skipped.
             */
            if (r->dst == A6700_CP_SEQ_HDMI_QID && s->adf_svc909a_0127 &&
                s->adf_status_reply && s->stage >= 3) {
                if (a6700_cp_svc909a_0127_is_request(r)) {
                    if (s->svc909a_0127_acks >= A6700_CP_SVC909A_0127_BOUND) {
                        r->why = "0x909A015A cmd 0x0127: bounded at 8 acks, "
                                 "no more";
                        break;
                    }
                    return A6700_CP_ACT_SVC909A_0127;
                }
                if ((r->w[0] >> 16) == 0x0127U) {
                    r->why = "0x909A015A cmd 0x0127 (send-only): not the "
                             "decoded len 12 row 00 25 27 01 0c 00 01 00 16 01 "
                             "2a 80 (src 0x81CF range)";
                    break;
                }
            }
            /*
             * E9303: cp-adf-svc909a=on (needs cp-adf-status-reply=on): the
             * 0x909A015A cmd 0x0109 len 12 row, checked first so the cp-seq
             * shape below keeps its verdict for every other 0x909A015A row.
             * Stage 3 only.  With the property off this block is skipped.
             */
            if (r->dst == A6700_CP_SEQ_HDMI_QID && s->adf_svc909a &&
                s->adf_status_reply && s->stage >= 3 &&
                a6700_cp_svc909a_is_request(r)) {
                if (r->src == 0) {
                    r->why = "0x909A015A cmd 0x0109 with reply qid 0 (nowhere "
                             "to publish the 12-byte reply)";
                    break;
                }
                if (s->svc909a_acks >= A6700_CP_SVC909A_BOUND) {
                    r->why = "0x909A015A cmd 0x0109: bounded at 8 replies, no "
                             "more";
                    break;
                }
                return A6700_CP_ACT_SVC909A;
            }
            /*
             * E9304: cp-adf-svc9284=on (needs cp-adf-status-reply=on): the
             * 0x92840747 cmd 0x0161 len 10 row (contract comment above).
             * Stage 3 only.  Checked before the 016a / async / status / cp-seq
             * handling; the exact matcher cannot match any of their rows.
             * With the property off this block is skipped.
             */
            if (r->dst == A6700_CP_ADF_QID && s->adf_svc9284 &&
                s->adf_status_reply && s->stage >= 3 &&
                a6700_cp_svc9284_is_request(r)) {
                if (r->src == 0) {
                    r->why = "0x92840747 cmd 0x0161 with reply qid 0 (nowhere "
                             "to publish the 12-byte reply)";
                    break;
                }
                if (s->svc9284_acks >= A6700_CP_SVC9284_BOUND) {
                    r->why = "0x92840747 cmd 0x0161: bounded at 8 replies, no "
                             "more";
                    break;
                }
                return A6700_CP_ACT_SVC9284;
            }
            /*
             * E9348: cp-adf-svc0330=on (needs cp-adf-status-reply=on): the
             * 0x92840747 cmd 0x0330 len 10 row (contract comment above).
             * Stage 3 only.  With the property off this block is skipped.
             */
            if (r->dst == A6700_CP_ADF_QID && s->adf_svc0330 &&
                s->adf_status_reply && s->stage >= 3) {
                if (a6700_cp_svc0330_is_request(r)) {
                    if (r->src == 0) {
                        r->why = "0x92840747 cmd 0x0330 with reply qid 0 "
                                 "(nowhere to publish the 12-byte reply)";
                        break;
                    }
                    if (s->svc0330_acks >= A6700_CP_SVC0330_BOUND) {
                        r->why = "0x92840747 cmd 0x0330: bounded at 8 replies, "
                                 "no more";
                        break;
                    }
                    return A6700_CP_ACT_SVC0330;
                }
                if ((r->w[0] >> 16) == 0x0330U) {
                    r->why = "0x92840747 cmd 0x0330 (adf_set_volume): not the "
                             "decoded len 10 row 0d 20 30 03 0a 00 01 80 "
                             "{00..10} 00";
                    break;
                }
            }
            /*
             * E9362: cp-adf-svc033f=on (needs cp-adf-status-reply=on): the
             * 0x92840747 cmd 0x033f len 8 row (contract comment above).
             * Stage 3 only.  With the property off this block is skipped.
             */
            if (r->dst == A6700_CP_ADF_QID && s->adf_svc033f &&
                s->adf_status_reply && s->stage >= 3) {
                if (a6700_cp_svc033f_is_request(r)) {
                    if (r->src == 0) {
                        r->why = "0x92840747 cmd 0x033f with reply qid 0 "
                                 "(nowhere to publish the 24-byte reply)";
                        break;
                    }
                    if (s->svc033f_acks >= A6700_CP_SVC033F_BOUND) {
                        r->why = "0x92840747 cmd 0x033f: bounded at 8 replies, "
                                 "no more";
                        break;
                    }
                    return A6700_CP_ACT_SVC033F;
                }
                if ((r->w[0] >> 16) == 0x033FU) {
                    r->why = "0x92840747 cmd 0x033f (sys_get_system_sound_"
                             "address): not the decoded len 8 row "
                             "0d 20 3f 03 08 00 01 80";
                    break;
                }
            }
            /*
             * E9418 PROBE: cp-adf-svc0165-zero=on (needs cp-adf-status-reply):
             * 0x92840747 cmd 0x0165 zero-status 12-byte stand-in reply.
             */
            if (r->dst == A6700_CP_ADF_QID && s->adf_svc0165 &&
                s->adf_status_reply && s->stage >= 3) {
                if (a6700_cp_svc0165_is_request(r)) {
                    if (r->src == 0) {
                        r->why = "0x92840747 cmd 0x0165 with reply qid 0 "
                                 "(nowhere to publish the 12-byte reply)";
                        break;
                    }
                    if (s->svc0165_acks >= A6700_CP_SVC0165_BOUND) {
                        r->why = "0x92840747 cmd 0x0165: bounded at 8 "
                                 "replies, no more";
                        break;
                    }
                    return A6700_CP_ACT_SVC0165;
                }
                if ((r->w[0] >> 16) == 0x0165U) {
                    r->why = "0x92840747 cmd 0x0165 (vdf_disp_set_panel_"
                             "resolution): not the decoded len 10 row "
                             "0d 20 65 01 0a 00 01 80 02 00";
                    break;
                }
            }
            /*
             * F12: cp-adf-so10=on (needs cp-adf-status-reply=on): the
             * 0x92840747 len-10 send-only rows cmd 0x0142/0x015a/0x0145
             * (contract comment above).  ACK ONLY, no reply.  Stage 3 only.
             * With the property off this block is skipped.
             */
            if (r->dst == A6700_CP_ADF_QID && s->adf_so10 &&
                s->adf_status_reply && s->stage >= 3) {
                int so = a6700_cp_so10_cmd_index(r, s->adf_so10_vdf);

                if (so >= 0) {
                    if (!a6700_cp_so10_is_request(r)) {
                        r->why = "0x92840747 cmd 0x0142/0x015a/0x0145: not the "
                                 "decoded send-only len 10 row 0d 20 {cmd} 0a "
                                 "00 01 80 {00|01} 00";
                        break;
                    }
                    if (s->so10_acks[so] >= A6700_CP_SO10_BOUND) {
                        r->why = "0x92840747 send-only len-10 cmd: bounded at "
                                 "8 acks per cmd, no more";
                        break;
                    }
                    return A6700_CP_ACT_SO10;
                }
            }
            /*
             * cp-adf-016a-reply=on: the panelevf device info RPC (contract
             * comment above). Exact 8-byte request only; every other
             * 0x92840747 shape keeps the verdict below unchanged. Stage 3
             * only, like every other reply.
             */
            if (s->adf016a_reply && s->stage >= 3 &&
                a6700_cp_adf016a_is_request(r)) {
                if (r->src == 0) {
                    r->adf016a_tripwire = true;
                    r->why = "ADF 0x016a with reply qid 0 (nowhere to "
                             "publish the device info)";
                    break;
                }
                if (s->adf016a_replies >= A6700_CP_ADF016A_BOUND) {
                    r->adf016a_tripwire = true;
                    r->why = "ADF 0x016a: bounded at 8 replies, no more";
                    break;
                }
                return A6700_CP_ACT_ADF016A;
            }
            /*
             * cp-adf-async=on: the 0x0118 vdf_set_panel_out request and its
             * 0x1118 completion (contract comment above).  Exact 22-byte
             * request only; every other 0x92840747 shape keeps the verdict
             * below unchanged.  Stage 3 only, like every other reply.
             */
            if (s->adf_async && s->stage >= 3 &&
                a6700_cp_adf_async_is_request(r)) {
                if (r->src == 0) {
                    r->adf_async_tripwire = true;
                    r->why = "ADF 0x0118 with request src 0 (nowhere to "
                             "publish the 0x1118 completion)";
                    break;
                }
                if (s->adf_async_replies >= A6700_CP_ADF_ASYNC_BOUND) {
                    r->adf_async_tripwire = true;
                    r->why = "ADF 0x0118: bounded at 16 completions, no more";
                    break;
                }
                return A6700_CP_ACT_ADF_ASYNC;
            }
            /*
             * cp-adf-status-reply=on: the three ADF status rows the imaging
             * block unblocks (contract comment above).  Exact shapes only,
             * 0x92840747 only; ST1 is ack-only and ST2..ST4 get the 12-byte
             * status-0 reply.  Stage 3 only, like every other reply.
             */
            if (s->adf_status_reply && s->stage >= 3 &&
                r->dst == A6700_CP_ADF_QID) {
                row = a6700_cp_adf_status_row(r);
                if (row >= 0 && !a6700_cp_adf_st567_enabled(s, row)) {
                    row = -1;   /* E9292/E9298: this row's opt-in is off */
                }
                if (row >= 0) {
                    if (a6700_cp_adf_status_rows[row].replies &&
                        r->src == 0) {
                        r->adf_status_tripwire = true;
                        r->why = "ADF status row with reply qid 0 (nowhere to "
                                 "publish the 12-byte reply)";
                        break;
                    }
                    if (s->adf_status_acks[row] >=
                        A6700_CP_ADF_STATUS_BOUND) {
                        r->adf_status_tripwire = true;
                        r->why = a6700_cp_adf_status_rows[row].bound_why;
                        break;
                    }
                    r->adf_status_row = (unsigned)row;
                    return a6700_cp_adf_status_rows[row].replies
                           ? A6700_CP_ACT_ADF_STATUS
                           : A6700_CP_ACT_ADF_STATUS_ACK;
                }
                if (a6700_cp_opt.adf_st5_freq10 && a6700_cp_adf_st5_is_freq10(r)) {
                    if (a6700_cp_opt.adf_st5_freq10_acks >= A6700_CP_ADF_STATUS_BOUND) {
                        r->adf_status_tripwire = true;
                        r->why = A6700_CP_ADF_STATUS_ST5B_BOUND_WHY;
                        break;
                    }
                    r->adf_status_row = A6700_CP_ADF_STATUS_ST5B_ROW;
                    return A6700_CP_ACT_ADF_STATUS_ACK;
                }
                /*
                 * A malformed body of one of the three rows is this property's
                 * named tripwire.  Every other 0x92840747 shape keeps the
                 * verdict below (cp-seq, the dmm-gated ADF message, the
                 * generic refusal): enabling this property never steals a row
                 * that another opt-in already models.
                 */
                if (a6700_cp_adf_status_family(r)) {
                    r->adf_status_tripwire = true;
                    r->why = "ADF status 0x92840747: a 0x0159 / 0x013d / "
                             "0x014c / 0x011a shape whose body is not the exact status "
                             "row (not modelled)";
                    break;
                }
                if (a6700_cp_adf_st567_family(s, r)) {
                    r->adf_status_tripwire = true;
                    r->why = "ADF status 0x92840747: a 0x0429 / 0x0500 / 0x0147 "
                             "shape whose body is not the exact status row "
                             "(not modelled)";
                    break;
                }
            }
            /*
             * cp-seq-reply=on: the two cold-boot HDMI sequence RPCs, ONE
             * table-driven dispatch for both destinations (contract comment
             * above).  Stage 3 only.  With the property off, 0x909A015A is
             * the generic refusal and 0x92840747 falls through to the
             * unchanged ADF handling below, byte for byte.
             */
            if (s->seq_reply && s->stage >= 3) {
                return a6700_cp_seq_shape(s, r);
            }
            if (r->dst == A6700_CP_SEQ_HDMI_QID) {
                r->why = "destination not in the allow-list";
                break;
            }
            /*
             * Voice-guidance / beep ADF audio service (E9215 10.4): no shape
             * is modelled.  Only a named tripwire with cp-dmm-reply=on;
             * otherwise the generic refusal below is unchanged.
             */
            if (!s->dmm_reply) {
                r->why = "destination not in the allow-list";
                break;
            }
            r->tripwire = true;
            r->why = "ADF 0x92840747 (voice guidance playback not modelled)";
            break;
        case A6700_CP_IMG_SET_QID:
            /*
             * cp-img-set-ack=on: the send-only imaging TYPE_PARAM_SET rows
             * (contract comment above).  Stage 3 only; with the property off
             * or the stage below 3 the request keeps the byte-identical
             * generic refusal of run-cp-adfasync2/model.log:501.
             */
            if (!s->img_set_ack || s->stage < 3) {
                r->why = "destination not in the allow-list";
                break;
            }
            /*
             * E9307: the pid 0x401c set_shut_drive row is its own opt-in.  With
             * cp-adf-img401c off the row falls through to the named tripwire
             * below and keeps the byte-identical E9305 refusal; with it on, a
             * 0x401c shape that is not the decoded row is a named tripwire, not
             * a generic mismatch.
             */
            row = a6700_cp_img_set_row(r);
            if (row < 0 && a6700_cp_opt.img_set_dispres0 &&
                a6700_cp_img_set_is_dispres0(r)) {
                if (a6700_cp_opt.img_set_dispres0_acks >= A6700_CP_IMG_SET_BOUND) {
                    r->img_set_tripwire = true;
                    r->why = a6700_cp_img_set_dispres0_row.bound_why;
                    break;
                }
                r->img_set_row = A6700_CP_IMG_SET_DISPRES0_ROW;
                return A6700_CP_ACT_IMG_SET;
            }
            if (row < 0) {
                if (s->adf_img401c &&
                    (r->w[0] >> 16) == A6700_CP_IMG401C_PID) {
                    if (!a6700_cp_img401c_is_request(r)) {
                        r->img_set_tripwire = true;
                        r->why = "0x90030001 pid 0x401c (set_shut_drive): not "
                                 "the decoded len 12 row "
                                 "05 00 1c 40 03 00 00 80 00 00 00 00";
                        break;
                    }
                    if (!s->adf_status_reply) {
                        r->img_set_tripwire = true;
                        r->why = "0x90030001 pid 0x401c (set_shut_drive): "
                                 "cp-adf-img401c needs cp-adf-status-reply=on";
                        break;
                    }
                    if (s->img401c_acks >= A6700_CP_IMG401C_BOUND) {
                        r->img_set_tripwire = true;
                        r->why = "0x90030001 pid 0x401c (set_shut_drive): "
                                 "bounded at 8 acks, no more";
                        break;
                    }
                    return A6700_CP_ACT_IMG_401C;
                }
                /*
                 * E9316: the pid 0x4022 AF-area row, its own opt-in.  With the
                 * opt-in off it falls through to the queue matcher below and
                 * keeps the byte-identical refusal.
                 */
                if (s->adf_img4022 &&
                    (r->w[0] >> 16) == A6700_CP_IMG4022_PID) {
                    if (!a6700_cp_img4022_is_request(r)) {
                        r->img_set_tripwire = true;
                        r->why = "0x90030001 pid 0x4022 (af area): not the "
                                 "decoded len 32 row 05 00 22 40 0c 00 00 80 "
                                 "00 00 40 01 (src 0x80020002)";
                        break;
                    }
                    if (!s->adf_status_reply) {
                        r->img_set_tripwire = true;
                        r->why = "0x90030001 pid 0x4022 (af area): "
                                 "cp-adf-img4022 needs cp-adf-status-reply=on";
                        break;
                    }
                    if (s->img4022_acks >= A6700_CP_IMG4022_BOUND) {
                        r->img_set_tripwire = true;
                        r->why = "0x90030001 pid 0x4022 (af area): bounded at "
                                 "8 acks, no more";
                        break;
                    }
                    return A6700_CP_ACT_IMG_4022;
                }
                /*
                 * E9322: the pid 0x4023 mode row (len 12), its own opt-in,
                 * same fail-closed shape as the 0x4022 branch above.
                 */
                if (s->adf_img4023 &&
                    (r->w[0] >> 16) == A6700_CP_IMG4023_PID) {
                    if (!a6700_cp_img4023_is_request(r)) {
                        r->img_set_tripwire = true;
                        r->why = "0x90030001 pid 0x4023 (af mode): not the "
                                 "decoded len 12 row 05 00 23 40 0d 00 00 80 "
                                 "03 00 00 00 (src 0x80020002)";
                        break;
                    }
                    if (!s->adf_status_reply) {
                        r->img_set_tripwire = true;
                        r->why = "0x90030001 pid 0x4023 (af mode): "
                                 "cp-adf-img4023 needs cp-adf-status-reply=on";
                        break;
                    }
                    if (s->img4023_acks >= A6700_CP_IMG4023_BOUND) {
                        r->img_set_tripwire = true;
                        r->why = "0x90030001 pid 0x4023 (af mode): bounded at "
                                 "8 acks, no more";
                        break;
                    }
                    return A6700_CP_ACT_IMG_4023;
                }
                /*
                 * E9327: the pid 0x4084 AE-lock row (len 12), its own opt-in,
                 * same fail-closed shape as the 0x4023 branch above.
                 */
                if (s->adf_img4084 &&
                    (r->w[0] >> 16) == A6700_CP_IMG4084_PID) {
                    if (!a6700_cp_img4084_is_request(r)) {
                        r->img_set_tripwire = true;
                        r->why = "0x90030001 pid 0x4084 (ae lock): not the "
                                 "decoded len 12 row 05 00 84 40 15 00 00 80 "
                                 "00 00 00 00 (src 0x80020002)";
                        break;
                    }
                    if (!s->adf_status_reply) {
                        r->img_set_tripwire = true;
                        r->why = "0x90030001 pid 0x4084 (ae lock): "
                                 "cp-adf-img4084 needs cp-adf-status-reply=on";
                        break;
                    }
                    if (s->img4084_acks >= A6700_CP_IMG4084_BOUND) {
                        r->img_set_tripwire = true;
                        r->why = "0x90030001 pid 0x4084 (ae lock): bounded at "
                                 "8 acks, no more";
                        break;
                    }
                    return A6700_CP_ACT_IMG_4084;
                }
                /*
                 * E9328 section 7: the pid 0x40fb row (len 12, head 51), its
                 * own opt-in, same fail-closed shape as the 0x4084 branch.
                 */
                if (s->adf_img40fb &&
                    (r->w[0] >> 16) == A6700_CP_IMG40FB_PID) {
                    if (!a6700_cp_img40fb_is_request(r)) {
                        r->img_set_tripwire = true;
                        r->why = "0x90030001 pid 0x40fb (send-only set): not "
                                 "the decoded len 12 row 05 00 fb 40 17 00 00 "
                                 "80 00 00 00 00 (src 0x80020002)";
                        break;
                    }
                    if (!s->adf_status_reply) {
                        r->img_set_tripwire = true;
                        r->why = "0x90030001 pid 0x40fb (send-only set): "
                                 "cp-adf-img40fb needs cp-adf-status-reply=on";
                        break;
                    }
                    if (s->img40fb_acks >= A6700_CP_IMG40FB_BOUND) {
                        r->img_set_tripwire = true;
                        r->why = "0x90030001 pid 0x40fb (send-only set): "
                                 "bounded at 8 acks, no more";
                        break;
                    }
                    return A6700_CP_ACT_IMG_40FB;
                }
                /*
                 * E9310: the five PID sets behind the 0x401c row, one flag
                 * each.  With every flag off this helper returns REFUSE and
                 * leaves r->why NULL, so the byte-identical generic refusal
                 * below still runs.
                 */
                qact = a6700_cp_img_queue_classify(s, r);
                if (qact != A6700_CP_ACT_REFUSE) {
                    return qact;
                }
                if (r->why) {
                    break;      /* named tripwire, already classified */
                }
                r->img_set_tripwire = true;
                r->why = "0x90030001: not one of the four decoded "
                         "TYPE_PARAM_SET rows (IMG-0..IMG-3)";
                break;
            }
            if (s->img_set_acks[row] >= A6700_CP_IMG_SET_BOUND) {
                r->img_set_tripwire = true;
                r->why = a6700_cp_img_set_rows[row].bound_why;
                break;
            }
            r->img_set_row = (unsigned)row;
            return A6700_CP_ACT_IMG_SET;
        case A6700_CP_SVC909C_QID:
            /*
             * E9302: cp-adf-svc909c=on (needs cp-adf-status-reply=on): the
             * 0x909C015B cmd 0x0101 len 12 row.  Stage 3 only.  Without the
             * property the destination keeps the generic refusal, byte for
             * byte, as in the default branch below.
             */
            if (!s->adf_svc909c || !s->adf_status_reply || s->stage < 3) {
                r->why = "destination not in the allow-list";
                break;
            }
            if (!a6700_cp_svc909c_is_request(r)) {
                r->why = "0x909C015B: not the cmd 0x0101 len 12 row "
                         "(not modelled)";
                break;
            }
            if (r->src == 0) {
                r->why = "0x909C015B cmd 0x0101 with reply qid 0 (nowhere to "
                         "publish the 16-byte reply)";
                break;
            }
            if (s->svc909c_acks >= A6700_CP_SVC909C_BOUND) {
                r->why = "0x909C015B cmd 0x0101: bounded at 8 replies, no more";
                break;
            }
            return A6700_CP_ACT_SVC909C;
        case A6700_CP_SVC9004_QID:
            /*
             * E9305: cp-adf-svc9004=on (needs cp-adf-status-reply=on): the
             * 0x90040193 pid 0x403d len 16 imaging row (contract comment
             * above).  Stage 3 only.  Without the property the destination
             * keeps the generic refusal, byte for byte, as in the default
             * branch below.
             */
            if (!s->adf_svc9004 || !s->adf_status_reply || s->stage < 3) {
                r->why = "destination not in the allow-list";
                break;
            }
            /*
             * E9314: the pid 0x4037 send-only row, its own opt-in inside the
             * svc9004 service.  With the opt-in off the row falls to the
             * 0x403d matcher below and keeps the byte-identical E9305/E9310
             * refusal.
             */
            if (s->adf_svc9004_4037 &&
                (r->w[0] >> 16) == A6700_CP_SVC9004_4037_PID) {
                if (!a6700_cp_svc9004_4037_is_request(r)) {
                    r->why = "0x90040193 pid 0x4037 (still unlock): not the "
                             "decoded len 16 send-only row 05 00 37 40 0a 00 "
                             "00 80 12 00 00 00 ff ff ff ff";
                    break;
                }
                if (r->src != A6700_CP_SVC9004_SRC_QID) {
                    r->why = "0x90040193 pid 0x4037: request src is not the "
                             "fixed imaging queue 0x80020002";
                    break;
                }
                if (s->svc9004_4037_acks >= A6700_CP_SVC9004_4037_BOUND) {
                    r->why = "0x90040193 pid 0x4037: bounded at 8 acks, no "
                             "more";
                    break;
                }
                return A6700_CP_ACT_SVC9004_4037;
            }
            if (!a6700_cp_svc9004_is_request(r)) {
                r->why = "0x90040193: not the pid 0x403d len 16 imaging "
                         "row (not modelled)";
                break;
            }
            if (r->src != A6700_CP_SVC9004_SRC_QID) {
                r->why = "0x90040193 pid 0x403d: request src is not the fixed "
                         "imaging queue 0x80020002 (the CP replies to no other "
                         "source)";
                break;
            }
            if (s->svc9004_acks >= A6700_CP_SVC9004_BOUND) {
                r->why = "0x90040193 pid 0x403d: bounded at 8 replies, no more";
                break;
            }
            return A6700_CP_ACT_SVC9004;
        case A6700_CP_VDFTC_QID:
            /*
             * cp-vdf-timecode=on: the 0x9059000E cmd 0x0205 set_timecode
             * row (contract comment above).  Stage 3 only.  Without the
             * property the destination keeps the generic refusal, byte for
             * byte, as in the default branch below.
             */
            if (a6700_cp_opt.adf_vdf020b && s->stage >= 3 &&
                a6700_cp_vdf020b_is_request(s, r)) {
                if (a6700_cp_opt.vdf020b_acks >= A6700_CP_VDF020B_BOUND) {
                    r->why = "0x9059000e cmd 0x020b: bounded at 8 acks, no "
                             "more";
                    break;
                }
                return A6700_CP_ACT_VDF020B;
            }
            if (!s->vdf_timecode || s->stage < 3) {
                r->why = "destination not in the allow-list";
                break;
            }
            if (!a6700_cp_vdftc_is_request(s, r)) {
                r->why = "0x9059000e: not the decoded len 52 set_timecode "
                         "row (dataflow header + 2001 0205 001c 0001 01 ..)";
                break;
            }
            if (r->src == 0) {
                r->why = "0x9059000e cmd 0x0205 with reply qid 0 (nowhere to "
                         "publish the reply)";
                break;
            }
            if (s->vdftc_acks >= A6700_CP_VDFTC_BOUND) {
                r->why = "0x9059000e cmd 0x0205: bounded at 8 replies, no "
                         "more";
                break;
            }
            return A6700_CP_ACT_VDFTC;
        default:
            r->why = "destination not in the allow-list";
            break;
        }
    }
    return A6700_CP_ACT_REFUSE;
}

/* Bounded read-only summary of the shadow's pending requests. */
static void a6700_cp_peer_log_pending(A6700CpStub *s, A6700CpPage *p,
                                      unsigned ch, unsigned mode,
                                      uint32_t head, uint32_t tail,
                                      uint32_t cap)
{
    uint32_t n = (tail + A6700_CP_RING_N - head) % A6700_CP_RING_N;
    uint32_t i;

    if (n > cap) {
        n = cap;
    }
    for (i = 0; i < n; i++) {
        uint32_t idx = (head + i) % A6700_CP_RING_N;
        const uint8_t *d = p->shadow + A6700_CP_SLOTS + a6700_cp_off(idx);
        uint64_t pa = ldq_le_p(d);
        uint32_t len = ldl_le_p(d + 0x08);
        uint8_t pay[16];
        unsigned b;

        error_printf("a6700-cp: peer pending slot %u (idx %u): dst=0x%08x "
                     "len=%u src=0x%08x", i, idx, ldl_le_p(d + 0x0c), len,
                     ldl_le_p(d + 0x10));
        /*
         * First payload bytes of every entry, not only of the refused head
         * (cp-refused-heads-decode.md 10.4): the refused idx-19/20 senders
         * are undecoded, and the stock 0x90280964 request shape was not
         * visible in the old dst/len/src-only summary.
         */
        if (len >= 4 && len <= 0x100000 && a6700_cp_ap_ram(s, pa, len)) {
            unsigned n_pay = MIN(len, 16);

            memset(pay, 0, sizeof(pay));
            a6700_cp_read(s->as, pa, pay, n_pay);
            error_printf(" pay16:");
            for (b = 0; b < n_pay; b++) {
                error_printf(" %02x", pay[b]);
            }
        }
        error_printf("\n");
    }
}

/*
 * Arrival snapshot: read the payload bytes of every newly-landed request
 * from AP DRAM now, at DMA-arrival time, and keep them per ring slot so the
 * classify-time read can be compared against the send-time bytes
 * (cp-refused-heads-decode.md 7.5: the two readings of the refused idx-19
 * request differ in whether {0x0092015A,1,1,0} was already present at send
 * time or modified after the descriptor DMA; only this snapshot separates
 * them).  Read-only: nothing is written to the AP or the shadow.
 */
static void a6700_cp_peer_arrival(A6700CpStub *s, A6700CpPage *p,
                                  unsigned ch, unsigned mode,
                                  uint32_t from, uint32_t to)
{
    uint32_t i;

    for (i = from; i != to; i = (i + 1) % A6700_CP_RING_N) {
        const uint8_t *d = p->shadow + A6700_CP_SLOTS + a6700_cp_off(i);
        uint64_t pa = ldq_le_p(d);
        uint32_t len = ldl_le_p(d + 0x08);
        uint8_t pay[16];
        unsigned n, b;

        p->arr_valid[i] = false;
        p->arr_diff_logged[i] = false;
        if (len < 4 || len > 0x100000 || !a6700_cp_ap_ram(s, pa, len)) {
            continue;
        }
        n = MIN(len, 16);
        memset(pay, 0, sizeof(pay));
        a6700_cp_read(s->as, pa, pay, n);
        memcpy(p->arr_pay[i], pay, sizeof(pay));
        p->arr_valid[i] = true;
        error_printf("a6700-cp: arrival ch %u mode %u idx %u: dst=0x%08x "
                     "len=%u src=0x%08x pay16:", ch, mode, i,
                     ldl_le_p(d + 0x0c), len, ldl_le_p(d + 0x10));
        for (b = 0; b < n; b++) {
            error_printf(" %02x", pay[b]);
        }
        error_printf("\n");
    }
}

/* Once per run: where the first cmd-4 / DMM request sits in the queue. */
static void a6700_cp_peer_scan(A6700CpStub *s, A6700CpPage *p, unsigned ch,
                               unsigned mode, uint32_t head, uint32_t tail)
{
    uint32_t n = (tail + A6700_CP_RING_N - head) % A6700_CP_RING_N;
    uint32_t i;

    for (i = 0; i < n; i++) {
        uint32_t idx = (head + i) % A6700_CP_RING_N;
        const uint8_t *d = p->shadow + A6700_CP_SLOTS + a6700_cp_off(idx);
        uint32_t dst = ldl_le_p(d + 0x0c);

        if (dst == A6700_CP_UFP_QID && !s->seen_cmd4) {
            s->seen_cmd4 = true;
            error_printf("a6700-cp: cmd-4 request (dst 0x912503D0) queued: ch "
                         "%u mode %u pending slot %u (idx %u, head=%u "
                         "tail=%u) len=%u src=0x%08x\n", ch, mode, i, idx,
                         head, tail, ldl_le_p(d + 0x08), ldl_le_p(d + 0x10));
        }
        if (dst == A6700_CP_DMM_QID && !s->seen_dmm) {
            s->seen_dmm = true;
            error_printf("a6700-cp: DMM request (dst 0x9061003C) queued: ch "
                         "%u mode %u pending slot %u (idx %u, head=%u "
                         "tail=%u) len=%u src=0x%08x; %s\n", ch, mode, i, idx,
                         head, tail, ldl_le_p(d + 0x08), ldl_le_p(d + 0x10),
                         s->dmm_reply ? "cp-dmm-reply=on"
                                      : "no reply modelled");
        }
        if (dst == A6700_CP_OPT_QID && !s->seen_opt) {
            s->seen_opt = true;
            error_printf("a6700-cp: OPT request (dst 0x90280964) queued: ch "
                         "%u mode %u pending slot %u (idx %u, head=%u "
                         "tail=%u) len=%u src=0x%08x; %s\n", ch, mode, i, idx,
                         head, tail, ldl_le_p(d + 0x08), ldl_le_p(d + 0x10),
                         s->opt_reply ? "cp-opt-reply=on"
                                      : "no reply modelled");
        }
        if (dst == A6700_CP_CAPID_QID && !s->seen_capid) {
            s->seen_capid = true;
            error_printf("a6700-cp: CAPID request (dst 0x9004015E) queued: ch "
                         "%u mode %u pending slot %u (idx %u, head=%u "
                         "tail=%u) len=%u src=0x%08x; %s\n", ch, mode, i, idx,
                         head, tail, ldl_le_p(d + 0x08), ldl_le_p(d + 0x10),
                         s->capid_reply ? "cp-capid-reply=on"
                                        : "no reply modelled");
        }
        if (dst == A6700_CP_CAPIDTBL_QID && !s->seen_capidtbl) {
            s->seen_capidtbl = true;
            error_printf("a6700-cp: CAPIDTBL request (dst 0x92850750) queued: "
                         "ch %u mode %u pending slot %u (idx %u, head=%u "
                         "tail=%u) len=%u src=0x%08x; %s\n", ch, mode, i, idx,
                         head, tail, ldl_le_p(d + 0x08), ldl_le_p(d + 0x10),
                         s->capidtbl_reply ? "cp-capidtbl-reply=on"
                                           : "no reply modelled");
        }
        if (dst == A6700_CP_ADF_QID && !s->seen_seq_adf && s->seq_reply) {
            s->seen_seq_adf = true;
            error_printf("a6700-cp: SEQ request (dst 0x92840747) queued: ch "
                         "%u mode %u pending slot %u (idx %u, head=%u "
                         "tail=%u) len=%u src=0x%08x; cp-seq-reply=on\n", ch,
                         mode, i, idx, head, tail, ldl_le_p(d + 0x08),
                         ldl_le_p(d + 0x10));
        }
        if (dst == A6700_CP_ADF_QID && !s->seen_adf016a &&
            s->adf016a_reply) {
            s->seen_adf016a = true;
            error_printf("a6700-cp: ADF request (dst 0x92840747) queued: ch "
                         "%u mode %u pending slot %u (idx %u, head=%u "
                         "tail=%u) len=%u src=0x%08x; cp-adf-016a-reply=on\n",
                         ch, mode, i, idx, head, tail, ldl_le_p(d + 0x08),
                         ldl_le_p(d + 0x10));
        }
        /*
         * cp-adf-async=on: announce the queued 0x0118 request by its
         * descriptor-level signature only (dst, len 22).  The body ranges are
         * checked at classify time; naming the shape here from dst alone
         * would mislabel the len-10 0x032f / 0x0159 rows that share the qid.
         */
        if (dst == A6700_CP_ADF_QID && !s->seen_adf_async && s->adf_async &&
            ldl_le_p(d + 0x08) == A6700_CP_ADF_ASYNC_REQ_LEN) {
            s->seen_adf_async = true;
            error_printf("a6700-cp: ADF request (dst 0x92840747, len %u) "
                         "queued: ch %u mode %u pending slot %u (idx %u, "
                         "head=%u tail=%u) src=0x%08x; cp-adf-async=on\n",
                         ldl_le_p(d + 0x08), ch, mode, i, idx, head, tail,
                         ldl_le_p(d + 0x10));
        }
        /*
         * cp-img-set-ack=on: announce the first queued 0x90030001 entry by its
         * descriptor signature only (dst, len 12).  The row is identified at
         * classify time from the request body.
         */
        if (dst == A6700_CP_IMG_SET_QID && !s->seen_img_set && s->img_set_ack &&
            ldl_le_p(d + 0x08) == A6700_CP_IMG_SET_LEN) {
            s->seen_img_set = true;
            error_printf("a6700-cp: IMG request (dst 0x90030001, len %u) "
                         "queued: ch %u mode %u pending slot %u (idx %u, "
                         "head=%u tail=%u) src=0x%08x; cp-img-set-ack=on\n",
                         ldl_le_p(d + 0x08), ch, mode, i, idx, head, tail,
                         ldl_le_p(d + 0x10));
        }
        /*
         * cp-adf-status-reply=on: announce the first queued ADF status row by
         * its descriptor signature only (dst 0x92840747, len 10 or 40).  The
         * cmd is named at classify time from the body; a len-10 descriptor of
         * another command is logged with its real length and never labelled a
         * status row here.
         */
        if (dst == A6700_CP_ADF_QID && !s->seen_adf_status &&
            s->adf_status_reply &&
            (ldl_le_p(d + 0x08) == 10 ||
             ldl_le_p(d + 0x08) == A6700_CP_ADF_STATUS_ST3_LEN)) {
            s->seen_adf_status = true;
            error_printf("a6700-cp: ADF status request (dst 0x92840747, len "
                         "%u) queued: ch %u mode %u pending slot %u (idx %u, "
                         "head=%u tail=%u) src=0x%08x; cp-adf-status-reply=on\n",
                         ldl_le_p(d + 0x08), ch, mode, i, idx, head, tail,
                         ldl_le_p(d + 0x10));
        }
        if (dst == A6700_CP_OSD_QID && !s->seen_osd && s->osd_reply) {
            s->seen_osd = true;
            error_printf("a6700-cp: OSD request (dst 0x9281074E) queued: ch "
                         "%u mode %u pending slot %u (idx %u, head=%u "
                         "tail=%u) len=%u src=0x%08x; cp-osd-reply=on\n", ch,
                         mode, i, idx, head, tail, ldl_le_p(d + 0x08),
                         ldl_le_p(d + 0x10));
        }
        /*
         * The icdt resolve shares the DMM destination, so the type word of
         * the payload (2 bytes at the descriptor's PA) is the only way to
         * tell it apart before the consume loop classifies it.
         */
        if (dst == A6700_CP_DMM_QID && s->icdt_reply && !s->seen_icdt) {
            uint64_t pa = ldq_le_p(d);
            uint32_t len = ldl_le_p(d + 0x08);
            uint8_t typeb[2];

            if (len == A6700_CP_DMM_REQ_LEN &&
                a6700_cp_ap_ram(s, pa, A6700_CP_DMM_REQ_LEN)) {
                a6700_cp_read(s->as, pa, typeb, sizeof(typeb));
                if (lduw_le_p(typeb) == A6700_CP_DMM_T_ICDT) {
                    s->seen_icdt = true;
                    error_printf("a6700-cp: ICDT resolve request (dst "
                                 "0x9061003C, type 0x2a) queued: ch %u mode "
                                 "%u pending slot %u (idx %u, head=%u "
                                 "tail=%u) len=%u src=0x%08x; "
                                 "cp-icdt-reply=on\n", ch, mode, i, idx,
                                 head, tail, len, ldl_le_p(d + 0x10));
                }
            }
        }
        if (dst == A6700_CP_SEQ_HDMI_QID && !s->seen_seq_hdmi &&
            s->seq_reply) {
            s->seen_seq_hdmi = true;
            error_printf("a6700-cp: SEQ request (dst 0x909A015A) queued: ch "
                         "%u mode %u pending slot %u (idx %u, head=%u "
                         "tail=%u) len=%u src=0x%08x; cp-seq-reply=on\n", ch,
                         mode, i, idx, head, tail, ldl_le_p(d + 0x08),
                         ldl_le_p(d + 0x10));
        }
    }
}

/*
 * Read-only watch of the AP's real page: proves what the AP itself wrote
 * (head/tail/flag of both windows) now that its DMA no longer lands there.
 */
static void a6700_cp_peer_ap_words(A6700CpStub *s, unsigned ch, unsigned mode,
                                   uint32_t k[6])
{
    uint64_t page = a6700_cp_page_pa(ch, mode);

    a6700_cp_read(s->as, page + 0x2000, &k[0], 4);              /* HIGH head */
    a6700_cp_read(s->as, page + 0x2004, &k[1], 4);              /* HIGH tail */
    a6700_cp_read(s->as, page + A6700_CP_DONE, &k[2], 4);       /* HIGH flag */
    a6700_cp_read(s->as, page + 0x0000, &k[3], 4);              /* LOW head */
    a6700_cp_read(s->as, page + A6700_CP_LOW_TAIL, &k[4], 4);   /* LOW tail */
    a6700_cp_read(s->as, page + A6700_CP_LOW_DONE, &k[5], 4);   /* LOW flag */
}

/* One unconditional snapshot of the AP's own page words (read only). */
static void a6700_cp_peer_ap_snapshot(A6700CpStub *s, unsigned ch,
                                      unsigned mode, unsigned shadow_change)
{
    uint64_t page = a6700_cp_page_pa(ch, mode);
    uint32_t k[6], idx[2];

    a6700_cp_peer_ap_words(s, ch, mode, k);
    a6700_cp_read(s->as, page + A6700_CP_LOW_IDX, &idx[0], 4);
    a6700_cp_read(s->as, page + A6700_CP_HIGH_IDX, &idx[1], 4);
    error_printf("a6700-cp: ap-page snapshot at shadow change %u, ch %u mode "
                 "%u PA 0x%" PRIx64 " (AP DRAM, read only): HIGH head=%u "
                 "tail=%u flag=%u LOW head=%u tail=%u flag=%u (AP-local idx "
                 "+0x1CE4=%u +0x3CE4=%u)\n", shadow_change, ch, mode, page,
                 k[0], k[1], k[2], k[3], k[4], k[5], idx[0], idx[1]);
}

static void a6700_cp_peer_watch_ap(A6700CpStub *s, unsigned ch, unsigned mode)
{
    A6700CpPage *p = &s->pg[ch * 2 + mode];
    uint64_t page = a6700_cp_page_pa(ch, mode);
    uint32_t k[6], idx[2];
    bool any;

    a6700_cp_peer_ap_words(s, ch, mode, k);
    any = k[0] || k[1] || k[2] || k[3] || k[4] || k[5];
    if (!p->ap_seen && !any) {
        return;
    }
    if (p->ap_seen && !memcmp(k, p->ap_key, sizeof(k))) {
        return;
    }
    p->ap_seen = true;
    memcpy(p->ap_key, k, sizeof(k));
    p->ap_changes++;
    if (p->ap_changes <= 64 || p->ap_changes % 100 == 0) {
        a6700_cp_read(s->as, page + A6700_CP_LOW_IDX, &idx[0], 4);
        a6700_cp_read(s->as, page + A6700_CP_HIGH_IDX, &idx[1], 4);
        error_printf("a6700-cp: ap-page ch %u mode %u PA 0x%" PRIx64 " (AP "
                     "DRAM, read only): HIGH head=%u tail=%u flag=%u LOW "
                     "head=%u tail=%u flag=%u (AP-local idx +0x1CE4=%u "
                     "+0x3CE4=%u, change %u)\n", ch, mode, page, k[0], k[1],
                     k[2], k[3], k[4], k[5], idx[0], idx[1], p->ap_changes);
    }
}

/* The AP's attention flags of the producer page (ch 0, async). */
static bool a6700_cp_peer_ap_flags(A6700CpStub *s)
{
    uint64_t page = a6700_cp_page_pa(0, 0);
    uint32_t hi, lo;

    a6700_cp_read(s->as, page + A6700_CP_DONE, &hi, 4);
    a6700_cp_read(s->as, page + A6700_CP_LOW_DONE, &lo, 4);
    return hi || lo;
}

/*
 * E9577 cp-link-bell-pulse=on, set from the machine property in init.  Kept
 * out of A6700CpStub on purpose: that struct is saved raw by the
 * a6700-cp-stub snapshot blob, so a new field there refuses every existing
 * pair rung.  Not migrated; the counter restarts at 0 in each process.
 */
static bool a6700_cp_bell_pulse;
static unsigned a6700_cp_bell_pulses;

/*
 * E9580 cp-link-bell-ch1-pin=on, set from the machine property in init.  Kept
 * out of A6700CpStub for the same snapshot reason as above.  The IRQ is
 * GPIO port 17 pin 3 (GIC SPI 59, INTID 91), resolved in init.
 */
static bool a6700_cp_bell_ch1_pin;
static qemu_irq a6700_cp_bell_ch1_irq;

/*
 * Doorbell P17.4 (INTID 92, level).  Held high until the AP's handlers have
 * cleared both attention flags (pcie-if rcv_int/snd_int, 0xa18-0xa3c and
 * 0x2e2c/0x2e3c) so the interrupt is not lost; dropped at the start of a tick
 * before new production, raised after it, so a following batch is a fresh
 * rising edge.
 */
static void a6700_cp_peer_bell_drop(A6700CpStub *s, uint64_t now)
{
    if (!s->bell_high) {
        return;
    }
    if (now - s->bell_t >= 200000000ULL) {
        error_printf("a6700-cp: doorbell P17.4 held 200 ms with AP flags "
                     "still set; dropped\n");
    } else if (a6700_cp_peer_ap_flags(s) || now - s->bell_t < 1000000ULL) {
        return;
    }
    qemu_set_irq(s->p17_4, 0);
    s->bell_high = false;
    s->bell_drop_t = now;
}

static void a6700_cp_peer_bell_raise(A6700CpStub *s, uint64_t now, bool work)
{
    if (a6700_cp_bell_pulse && work && s->bell_high && s->handshake_pulsed) {
        /*
         * E9577: the line is already held, so this BELL is a fresh rising
         * edge: lower and raise it at the same instant.  The GIC sets pending
         * only on a 0->1 change (E9576), so the BELL is not lost while the
         * hold lasts.  The hold stays as it was (the drop path is unchanged).
         */
        qemu_set_irq(s->p17_4, 0);
        qemu_set_irq(s->p17_4, 1);
        s->bell_t = now;
        a6700_cp_bell_pulses++;
        if (a6700_cp_bell_pulses <= 50 || a6700_cp_bell_pulses % 100 == 0) {
            error_printf("a6700-cp: bell pulse P17.4 (n %u)\n",
                         a6700_cp_bell_pulses);
        }
        return;
    }
    if (s->bell_high || !s->handshake_pulsed) {
        return;
    }
    if (!work && !(a6700_cp_peer_ap_flags(s) &&
                   now - s->bell_drop_t >= 500000000ULL)) {
        return;
    }
    qemu_set_irq(s->p17_4, 1);
    s->bell_high = true;
    s->bell_t = now;
    s->bells++;
    if (s->bells <= 32 || s->bells % 100 == 0) {
        error_printf("a6700-cp: doorbell P17.4 raised%s (bell %u)\n",
                     work ? "" : " (retry: AP flag still set)", s->bells);
    }
}

/*
 * E9580 cp-link-bell-ch1-pin=on: one link BELL for channel 1 is one edge on
 * P17.3 (INTID 91, the pcie-if channel-1 line, E9578).  The line is lowered,
 * raised and lowered again in the same instant, so it is left low: no hold,
 * no latch and no watchdog for channel 1.  [I] The GIC latches the pending
 * INTID on the level-1 call (edge-configured by pcie-if, registration flags
 * 0x10001, E9578) until the guest acknowledges it.  [O] The channel-1 ISR
 * reads and clears its own page-1 attention words in guest memory.
 */
static void a6700_cp_bell_ch1_edge(void)
{
    qemu_set_irq(a6700_cp_bell_ch1_irq, 0);
    qemu_set_irq(a6700_cp_bell_ch1_irq, 1);
    qemu_set_irq(a6700_cp_bell_ch1_irq, 0);
}

/* Process one ring page.  Returns true when something was produced to the AP. */
static bool a6700_cp_peer_page(A6700CpStub *s, unsigned ch, unsigned mode)
{
    unsigned pgi = ch * 2 + mode;
    A6700CpPage *p = &s->pg[pgi];
    uint64_t page = a6700_cp_page_pa(ch, mode);
    uint8_t *sh = p->shadow;
    uint32_t flag = ldl_le_p(sh + A6700_CP_DONE);
    uint32_t tail = ldl_le_p(sh + A6700_CP_TAIL);
    uint32_t lflag = ldl_le_p(sh + A6700_CP_LOW_DONE);
    uint32_t ltail = ldl_le_p(sh + A6700_CP_LOW_TAIL);
    bool set_lo = false, set_hi = false;
    unsigned guard;

    if (!p->sh_seen && !flag && !tail && !lflag && !ltail) {
        return false;
    }
    if (!p->sh_seen || flag != p->sh_flag || tail != p->sh_tail ||
        lflag != p->sh_lo_flag || ltail != p->sh_lo_tail) {
        uint32_t arr_from = p->sh_tail;

        p->sh_seen = true;
        p->sh_flag = flag;
        p->sh_tail = tail;
        p->sh_lo_flag = lflag;
        p->sh_lo_tail = ltail;
        p->sh_changes++;
        if (p->sh_changes <= 64 || p->sh_changes % 100 == 0) {
            error_printf("a6700-cp: shadow ch %u mode %u PA 0x%" PRIx64
                         " (CP-side copy): HIGH flag=%u head=%u tail=%u LOW "
                         "flag=%u head=%u tail=%u (change %u)\n", ch, mode,
                         page, flag, p->cp_head_hi, tail, lflag,
                         p->cp_head_lo, ltail, p->sh_changes);
        }
        if (p->sh_changes == 1 || p->sh_changes % 16 == 0) {
            a6700_cp_peer_ap_snapshot(s, ch, mode, p->sh_changes);
        }
        if (tail < A6700_CP_RING_N && p->cp_head_hi < A6700_CP_RING_N) {
            a6700_cp_peer_scan(s, p, ch, mode, p->cp_head_hi, tail);
        }
        if (tail < A6700_CP_RING_N) {
            a6700_cp_peer_arrival(s, p, ch, mode, arr_from, tail);
        }
    }

    /*
     * Absorb the AP's receive-acks (shadow LOW window): retire the matching
     * in-flight CP->AP message.  Nothing is written to the AP (design §5).
     */
    if (ltail >= A6700_CP_RING_N) {
        p->anomalies++;
        error_printf("a6700-cp: shadow LOW tail %u out of range (ch %u mode "
                     "%u); not absorbed\n", ltail, ch, mode);
    } else {
        for (guard = 0; p->cp_head_lo != ltail && guard < A6700_CP_RING_N;
             guard++) {
            const uint8_t *d = sh + a6700_cp_off(p->cp_head_lo);
            uint64_t dpa = ldq_le_p(d);
            unsigned k;
            bool matched = false;

            for (k = 0; k < A6700_CP_MSG_N; k++) {
                A6700CpMsg *m = &p->msg[k];

                if (m->used && dpa == A6700_CP_POOL_BASE +
                    pgi * A6700_CP_POOL_SLICE + k * A6700_CP_MSG_BUF) {
                    error_printf("a6700-cp: absorbed AP receive-ack ch %u mode "
                                 "%u: msg buffer %u dst=0x%08x delivery "
                                 "status %u, payload pulled=%d; retired\n",
                                 ch, mode, k, m->dst, ldl_le_p(d + 0x14),
                                 m->pulled);
                    m->used = false;
                    matched = true;
                    p->absorbed++;
                    break;
                }
            }
            if (!matched) {
                p->anomalies++;
                error_printf("a6700-cp: ANOMALY absorbed AP receive-ack with "
                             "no in-flight message: ch %u mode %u desc "
                             "pa=0x%" PRIx64 " len=%u dst=0x%08x src=0x%08x "
                             "status=%u (count %u)\n", ch, mode, dpa,
                             ldl_le_p(d + 0x08), ldl_le_p(d + 0x0c),
                             ldl_le_p(d + 0x10), ldl_le_p(d + 0x14),
                             p->anomalies);
            }
            p->cp_head_lo = (p->cp_head_lo + 1) % A6700_CP_RING_N;
        }
    }

    /*
     * E9453 LOOKAHEAD cp-front-media (default off): the CP's front media
     * notify, as a labelled stand-in.  [O] cpapp-b.bin FUN_00af2cac allocates
     * 7 bytes from 0x8028017C and sends {0x02, 0, 0, b3, b4, b5, b6} to AP qid
     * 0x8028017C, where b3..b6 are bytes 3..6 of the CP media state at
     * 0x019D71D4 (FUN_00af2bb2: b3 = src+0x10, b4..b6 = (old & 0x0C) |
     * (src+0x11..0x13 & 0x33/0xF3)).  [O] AP mcmn_drv.ko thread RMCMND-RM
     * (FUN_00100eb0) receives it on 0x8028017C, keeps the last one (first one
     * logged "First Event From Front") and forwards it to the media notify id
     * (libInfraMediaDetect); [O] libInfraMediaDetect names the fields: b3 =
     * EnFlag RM1/RM2/RM3 Enable (bits 0/1/2), b4..b6 = rm1..rm3 {hold bit 0,
     * port_state bit 1, RemoveCnt bits 4..7}.  Stand-in [A]: RM2 (slot 2 =
     * mmca, /nondev/rm2) enabled with port_state 1, all else 0, sent once at
     * guest cp-front-media ms.  Not migrated: a run loaded from a snapshot
     * taken after that time sends it once more (same content).
     */
    if (ch == 0 && mode == 0 && s->front_media_ms && !s->front_media_sent &&
        s->stage >= 3 && s->handshake_pulsed &&
        qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) >=
        (int64_t)s->front_media_ms * 1000000LL &&
        a6700_cp_peer_room(s, page, true, p->cp_tail_hi)) {
        static const uint8_t fm[7] = { 0x02, 0, 0, 0x02, 0x00, 0x02, 0x00 };
        unsigned k;

        for (k = 0; k < A6700_CP_MSG_N && p->msg[k].used; k++) {
        }
        if (k < A6700_CP_MSG_N) {
            A6700CpMsg *m = &p->msg[k];
            uint8_t md[32] = { 0 };
            uint64_t ppa = A6700_CP_POOL_BASE + pgi * A6700_CP_POOL_SLICE +
                           k * A6700_CP_MSG_BUF;
            uint32_t new_tail = (p->cp_tail_hi + 1) % A6700_CP_RING_N;

            memset(m, 0, sizeof(*m));
            m->used = true;
            m->len = sizeof(fm);
            m->dst = 0x8028017CU;
            m->src = 0x8028017CU;
            memcpy(m->data, fm, sizeof(fm));
            stq_le_p(md, ppa);
            stl_le_p(md + 0x08, m->len);
            stl_le_p(md + 0x0c, m->dst);
            stl_le_p(md + 0x10, m->src);
            stl_le_p(md + 0x14, 0);
            if (a6700_cp_peer_put(s, page, A6700_CP_SLOTS +
                                  a6700_cp_off(p->cp_tail_hi), md, sizeof(md)) &&
                a6700_cp_peer_put32(s, page, A6700_CP_SLOTS + 4, new_tail)) {
                p->cp_tail_hi = new_tail;
                p->msgs++;
                set_hi = true;
                s->front_media_sent = true;
                error_printf("a6700-cp: front media notify LOOKAHEAD stand-in "
                             "(E9453): 7 bytes {02 00 00 02 00 02 00} (EnFlag "
                             "RM2, rm2 port_state 1) to AP qid 0x8028017C "
                             "published (payload pool PA 0x%" PRIx64 ", ring "
                             "tail %u, msgs %u)\n", ppa, new_tail, p->msgs);
            } else {
                m->used = false;
            }
        }
    }

    /*
     * E9454 LOOKAHEAD cp-udate (default off): the CP side of the udate clock
     * distribution, as a labelled stand-in.  [O] AP udate.ko
     * udate_distribution_thread receives 44-byte messages on 0x809005C5:
     * cmd 1 (+0x00) makes it ask the sender (msg src) for its clock with cmd 2
     * (FUN_001019b0 -> udate_snd_msg_wait: +0x08 = 1, +0x0C = a dynamic reply
     * qid | 0x80000000), apply the reply's date (+0x10, 16 bytes) and tz
     * (+0x20, 8 bytes) with udate_set_distribute_clock and, when the kind
     * (+0x28, u16) is not 4, send cmd 4 (done, send-only) back.  [O] cpapp-b.bin
     * 0x0044EB90 builds the same 44-byte frame {cmd, +0x08 reply flag, +0x28
     * kind} to 0x809005C5 | cpu << 28 with src 0x909005C5.  Stand-in [A]: cmd 1,
     * kind 0, sent once at guest cp-udate ms.  Which cmd/kind the CP sends at
     * boot and the CP's clock source are [U] (M6).
     */
    if (ch == 0 && mode == 0 && s->udate_ms && !s->udate_sent &&
        s->stage >= 3 && s->handshake_pulsed &&
        qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) >=
        (int64_t)s->udate_ms * 1000000LL &&
        a6700_cp_peer_room(s, page, true, p->cp_tail_hi)) {
        unsigned k;

        for (k = 0; k < A6700_CP_MSG_N && p->msg[k].used; k++) {
        }
        if (k < A6700_CP_MSG_N) {
            A6700CpMsg *m = &p->msg[k];
            uint8_t md[32] = { 0 };
            uint64_t ppa = A6700_CP_POOL_BASE + pgi * A6700_CP_POOL_SLICE +
                           k * A6700_CP_MSG_BUF;
            uint32_t new_tail = (p->cp_tail_hi + 1) % A6700_CP_RING_N;

            memset(m, 0, sizeof(*m));
            m->used = true;
            m->len = A6700_CP_UDATE_LEN;
            m->dst = A6700_CP_UDATE_AP_QID;
            m->src = A6700_CP_UDATE_CP_QID;
            stl_le_p(m->data, 1);                       /* cmd 1 */
            stq_le_p(md, ppa);
            stl_le_p(md + 0x08, m->len);
            stl_le_p(md + 0x0c, m->dst);
            stl_le_p(md + 0x10, m->src);
            stl_le_p(md + 0x14, 0);
            if (a6700_cp_peer_put(s, page, A6700_CP_SLOTS +
                                  a6700_cp_off(p->cp_tail_hi), md, sizeof(md)) &&
                a6700_cp_peer_put32(s, page, A6700_CP_SLOTS + 4, new_tail)) {
                p->cp_tail_hi = new_tail;
                p->msgs++;
                set_hi = true;
                s->udate_sent = true;
                error_printf("a6700-cp: udate cmd 1 LOOKAHEAD stand-in (E9454): "
                             "44 bytes {cmd 1, kind 0} to AP qid 0x809005C5 src "
                             "0x909005C5 published (payload pool PA 0x%" PRIx64
                             ", ring tail %u, msgs %u)\n", ppa, new_tail, p->msgs);
            } else {
                m->used = false;
            }
        }
    }

    /* Consume the AP's requests from the shadow HIGH window. */
    for (guard = 0; guard < A6700_CP_RING_N; guard++) {
        uint32_t head = p->cp_head_hi;
        const uint8_t *slot;
        A6700CpReq r;
        A6700CpAct act;
        bool need_msg;
        A6700CpMsg *m = NULL;
        unsigned k = 0;

        tail = ldl_le_p(sh + A6700_CP_TAIL);
        if (head >= A6700_CP_RING_N || tail >= A6700_CP_RING_N) {
            s->undecoded_state++;
            if (s->undecoded_state == 1 || s->undecoded_state % 100 == 0) {
                error_printf("a6700-cp: undecoded shadow ring state ch %u "
                             "mode %u head=%u tail=%u (count %u); no reply\n",
                             ch, mode, head, tail, s->undecoded_state);
            }
            break;
        }
        if (head == tail) {
            break;
        }
        if (p->refused_valid && p->refused_head == head &&
            p->refused_tail == tail) {
            break;      /* same refused state: already reported */
        }
        slot = sh + A6700_CP_SLOTS + a6700_cp_off(head);
        memcpy(r.desc, slot, sizeof(r.desc));
        if (!s->dumped) {
            unsigned b;

            s->dumped = true;
            error_printf("a6700-cp: first request (shadow PA 0x%" PRIx64
                         "+0x%x, head=%u tail=%u) raw:", page,
                         A6700_CP_SLOTS + a6700_cp_off(head), head, tail);
            for (b = 0; b < sizeof(r.desc); b++) {
                error_printf(" %02x", r.desc[b]);
            }
            error_printf("\n");
        }
        act = a6700_cp_classify(s, ch, mode, &r);
        /*
         * E9454 LOOKAHEAD cp-udate: exact udate rows to 0x909005C5 (contract
         * at the cmd-1 publish above).  cmd 2 must carry status 0, reply flag
         * 1 and a reply qid with bit 31; cmd 4 must be send-only (flag 0).
         * Any other shape keeps the classifier's verdict.
         */
        if (s->udate_ms && ch == 0 && mode == 0 &&
            r.dst == A6700_CP_UDATE_CP_QID && r.len == A6700_CP_UDATE_LEN) {
            if (r.w[0] == 2 && r.w[1] == 0 && r.w[2] == 1 &&
                (r.w[3] & 0x80000000U)) {
                act = A6700_CP_ACT_UDATE_REQ;
            } else if (r.w[0] == 4 && r.w[2] == 0) {
                act = A6700_CP_ACT_UDATE_DONE;
            }
        }
        /*
         * E9419 PROBE cp-seq-probe-ackall (default off; with it off this
         * block is skipped and the verdict above is untouched): an async,
         * well-formed (status 1, channel 0, payload in AP DRAM) row that no
         * contract matched is acked as send-only: no reply, no state.  A
         * known synchronous row (static list from E9416: cmd 0x0165, 0x0329,
         * 0x033f, 0x0330, 0x016a) acked here is logged as "SYNC row acked
         * without reply".  Bounded: 4096 acks; log lines for the first 3 hits
         * per distinct (dst, cmd, len, src) and then at powers of two.
         */
        if (act == A6700_CP_ACT_REFUSE && s->seq_probe_ackall &&
            s->stage >= 3 && mode == 0 && ch == 0 && r.status == 1 &&
            r.rawlen >= 4 && s->ackall_total < 4096) {
            /*
             * cmd decode per E9420 section 4: u16 at +2 for the 0x200d (ADF)
             * and 0x2500 (HDMI) headers; u16 at +26 for a dataflow row (u32
             * +4 == 0xa0a0a0a0, u16 0x2001 at +24, >= 28 bytes); u32 at +0
             * for the word rows (0x912503d0); else 0xFFFF.
             */
            uint32_t cmd = ((r.w[0] & 0xFFFFU) == 0x200DU ||
                            (r.w[0] & 0xFFFFU) == 0x2500U) ? r.w[0] >> 16 :
                (r.w[1] == 0xA0A0A0A0U && r.rawlen >= 28 ?
                 lduw_le_p(r.raw + 26) :
                 (r.dst == 0x912503D0U ? r.w[0] : 0xFFFFU));
            bool syncrow = cmd == 0x0165 || cmd == 0x0329 || cmd == 0x033f ||
                           cmd == 0x0330 || cmd == 0x016a;
            unsigned k, n = 0;

            for (k = 0; k < s->ackall_nkeys; k++) {
                if (s->ackall_keys[k].dst == r.dst &&
                    s->ackall_keys[k].cmd == cmd &&
                    s->ackall_keys[k].len == r.len &&
                    s->ackall_keys[k].src == r.src) {
                    break;
                }
            }
            if (k == s->ackall_nkeys && k < ARRAY_SIZE(s->ackall_keys)) {
                s->ackall_keys[k].dst = r.dst;
                s->ackall_keys[k].cmd = cmd;
                s->ackall_keys[k].len = r.len;
                s->ackall_keys[k].src = r.src;
                s->ackall_keys[k].n = 0;
                s->ackall_nkeys++;
            }
            if (k < s->ackall_nkeys) {
                n = ++s->ackall_keys[k].n;
            }
            s->ackall_total++;
            if (n <= 3 || (n & (n - 1)) == 0) {
                unsigned b;

                error_printf("a6700-cp: ACKALL PROBE head=%u row %u: dst=0x%08x "
                             "cmd=0x%04x len=%u src=0x%08x (hit %u of this "
                             "row, total %u)%s raw:", head, k, r.dst, cmd,
                             r.len, r.src, n, s->ackall_total,
                             syncrow ? " SYNC row acked without reply [known "
                             "synchronous sender, E9416]" : "");
                for (b = 0; b < MIN(r.rawlen, 32U); b++) {
                    error_printf(" %02x", r.raw[b]);
                }
                error_printf("\n");
            }
            act = A6700_CP_ACT_ACKALL;
            /*
             * E9429 LOOKAHEAD PROBE cp-seq-probe-zero-sync (default off;
             * with it off this block is skipped): a family-shaped
             * zero-status reply to the row (contract comment at
             * a6700_cp_zsync_build).  Unknown family: ack only, logged.
             */
            if (s->zsync) {
                const char *zwhy;
                int zv = a6700_cp_zsync_build(s, &r, &zwhy);
                unsigned zk, zn = 0;
                uint8_t zb[64];
                uint32_t zl = MIN(r.len, (uint32_t)sizeof(zb));

                if (zv < 0) {
                    s->zsync_unknown++;
                    if (n <= 3 || (n & (n - 1)) == 0) {
                        memset(zb, 0, sizeof(zb));
                        if (a6700_cp_ap_ram(s, r.pa, zl)) {
                            a6700_cp_read(s->as, r.pa, zb, zl);
                        } else {
                            zl = MIN(r.rawlen, 32U);
                            memcpy(zb, r.raw, zl);
                        }
                        error_printf("a6700-cp: ZSYNC UNKNOWN-FAMILY head=%u "
                                     "dst=0x%08x len=%u src=0x%08x fam=%s "
                                     "(ack only, no reply; unknown %u) raw:",
                                     head, r.dst, r.len, r.src, r.zs_fam,
                                     s->zsync_unknown);
                        for (zk = 0; zk < zl; zk++) {
                            error_printf(" %02x", zb[zk]);
                        }
                        error_printf("\n");
                    }
                } else if (zv == 0) {
                    if (n <= 3 || (n & (n - 1)) == 0) {
                        error_printf("a6700-cp: ZSYNC no reply head=%u "
                                     "fam=%s dst=0x%08x cmd=0x%04x len=%u "
                                     "src=0x%08x: %s (ack only)\n", head,
                                     r.zs_fam, r.dst, r.zs_cmd, r.len, r.src,
                                     zwhy);
                    }
                } else {
                    for (zk = 0; zk < s->zsync_nkeys; zk++) {
                        if (s->zsync_keys[zk].dst == r.dst &&
                            s->zsync_keys[zk].cmd == r.zs_cmd) {
                            break;
                        }
                    }
                    if (zk == s->zsync_nkeys &&
                        zk < ARRAY_SIZE(s->zsync_keys)) {
                        s->zsync_keys[zk].dst = r.dst;
                        s->zsync_keys[zk].cmd = r.zs_cmd;
                        s->zsync_keys[zk].n = 0;
                        s->zsync_nkeys++;
                    }
                    if (zk < s->zsync_nkeys) {
                        zn = s->zsync_keys[zk].n;
                    }
                    if (zk >= s->zsync_nkeys ||
                        zn >= A6700_CP_ZS_PER_CMD ||
                        s->zsync_total >= A6700_CP_ZS_TOTAL) {
                        error_printf("a6700-cp: ZSYNC bound reached fam=%s "
                                     "dst=0x%08x cmd=0x%04x src=0x%08x "
                                     "(ack only, no reply)\n", r.zs_fam,
                                     r.dst, r.zs_cmd, r.src);
                    } else {
                        s->zsync_keys[zk].n++;
                        act = A6700_CP_ACT_ZSYNC;
                    }
                }
            }
        }
        /*
         * Compare the classify-time payload against the arrival snapshot:
         * a difference proves the message body was rewritten between the
         * send DMA and the stub's lazy read (read-only observation; the
         * verdict below still uses the current bytes, fail-closed).
         */
        if (p->arr_valid[head] && !p->arr_diff_logged[head]) {
            uint8_t cur[16];
            unsigned b;

            memset(cur, 0, sizeof(cur));
            memcpy(cur, r.raw, MIN(r.rawlen, 16));
            if (memcmp(cur, p->arr_pay[head], sizeof(cur)) != 0) {
                error_printf("a6700-cp: PAYLOAD CHANGED AFTER ARRIVAL ch %u "
                             "mode %u idx %u dst=0x%08x len=%u: arrival:",
                             ch, mode, head, r.dst, r.len);
                for (b = 0; b < 16; b++) {
                    error_printf(" %02x", p->arr_pay[head][b]);
                }
                error_printf(" classify:");
                for (b = 0; b < 16; b++) {
                    error_printf(" %02x", cur[b]);
                }
                error_printf("\n");
            }
            p->arr_diff_logged[head] = true;
        }
        if (act == A6700_CP_ACT_REFUSE) {
            bool first_trip = false;

            p->refused_valid = true;
            p->refused_head = head;
            p->refused_tail = tail;
            s->refused++;
            if (r.tripwire) {
                unsigned w;

                s->dmm_trips++;
                for (w = 0; w < s->dmm_why_n; w++) {
                    if (s->dmm_why_seen[w] == r.why) {
                        break;
                    }
                }
                if (w == s->dmm_why_n && w < ARRAY_SIZE(s->dmm_why_seen)) {
                    s->dmm_why_seen[w] = r.why;
                    s->dmm_why_n++;
                    first_trip = true;
                }
            } else if (r.opt_tripwire) {
                unsigned w;

                s->opt_trips++;
                for (w = 0; w < s->opt_why_n; w++) {
                    if (s->opt_why_seen[w] == r.why) {
                        break;
                    }
                }
                if (w == s->opt_why_n && w < ARRAY_SIZE(s->opt_why_seen)) {
                    s->opt_why_seen[w] = r.why;
                    s->opt_why_n++;
                    first_trip = true;
                }
            } else if (r.capid_tripwire) {
                unsigned w;

                s->capid_trips++;
                for (w = 0; w < s->capid_why_n; w++) {
                    if (s->capid_why_seen[w] == r.why) {
                        break;
                    }
                }
                if (w == s->capid_why_n && w < ARRAY_SIZE(s->capid_why_seen)) {
                    s->capid_why_seen[w] = r.why;
                    s->capid_why_n++;
                    first_trip = true;
                }
            } else if (r.capidtbl_tripwire) {
                unsigned w;

                s->capidtbl_trips++;
                for (w = 0; w < s->capidtbl_why_n; w++) {
                    if (s->capidtbl_why_seen[w] == r.why) {
                        break;
                    }
                }
                if (w == s->capidtbl_why_n &&
                    w < ARRAY_SIZE(s->capidtbl_why_seen)) {
                    s->capidtbl_why_seen[w] = r.why;
                    s->capidtbl_why_n++;
                    first_trip = true;
                }
            } else if (r.osd_tripwire) {
                unsigned w;

                s->osd_trips++;
                for (w = 0; w < s->osd_why_n; w++) {
                    if (s->osd_why_seen[w] == r.why) {
                        break;
                    }
                }
                if (w == s->osd_why_n && w < ARRAY_SIZE(s->osd_why_seen)) {
                    s->osd_why_seen[w] = r.why;
                    s->osd_why_n++;
                    first_trip = true;
                }
            } else if (r.seq_tripwire) {
                unsigned w;

                s->seq_trips++;
                for (w = 0; w < s->seq_why_n; w++) {
                    if (s->seq_why_seen[w] == r.why) {
                        break;
                    }
                }
                if (w == s->seq_why_n && w < ARRAY_SIZE(s->seq_why_seen)) {
                    s->seq_why_seen[w] = r.why;
                    s->seq_why_n++;
                    first_trip = true;
                }
            } else if (r.icdt_tripwire) {
                unsigned w;

                s->icdt_trips++;
                for (w = 0; w < s->icdt_why_n; w++) {
                    if (s->icdt_why_seen[w] == r.why) {
                        break;
                    }
                }
                if (w == s->icdt_why_n && w < ARRAY_SIZE(s->icdt_why_seen)) {
                    s->icdt_why_seen[w] = r.why;
                    s->icdt_why_n++;
                    first_trip = true;
                }
            } else if (r.adf016a_tripwire) {
                unsigned w;

                s->adf016a_trips++;
                for (w = 0; w < s->adf016a_why_n; w++) {
                    if (s->adf016a_why_seen[w] == r.why) {
                        break;
                    }
                }
                if (w == s->adf016a_why_n &&
                    w < ARRAY_SIZE(s->adf016a_why_seen)) {
                    s->adf016a_why_seen[w] = r.why;
                    s->adf016a_why_n++;
                    first_trip = true;
                }
            } else if (r.adf_async_tripwire) {
                unsigned w;

                s->adf_async_trips++;
                for (w = 0; w < s->adf_async_why_n; w++) {
                    if (s->adf_async_why_seen[w] == r.why) {
                        break;
                    }
                }
                if (w == s->adf_async_why_n &&
                    w < ARRAY_SIZE(s->adf_async_why_seen)) {
                    s->adf_async_why_seen[w] = r.why;
                    s->adf_async_why_n++;
                    first_trip = true;
                }
            } else if (r.img_set_tripwire) {
                unsigned w;

                s->img_set_trips++;
                for (w = 0; w < s->img_set_why_n; w++) {
                    if (s->img_set_why_seen[w] == r.why) {
                        break;
                    }
                }
                if (w == s->img_set_why_n &&
                    w < ARRAY_SIZE(s->img_set_why_seen)) {
                    s->img_set_why_seen[w] = r.why;
                    s->img_set_why_n++;
                    first_trip = true;
                }
            } else if (r.adf_status_tripwire) {
                unsigned w;

                s->adf_status_trips++;
                for (w = 0; w < s->adf_status_why_n; w++) {
                    if (s->adf_status_why_seen[w] == r.why) {
                        break;
                    }
                }
                if (w == s->adf_status_why_n &&
                    w < ARRAY_SIZE(s->adf_status_why_seen)) {
                    s->adf_status_why_seen[w] = r.why;
                    s->adf_status_why_n++;
                    first_trip = true;
                }
            }
            if (first_trip || s->refused == 1 || s->refused % 100 == 0 ||
                (s->refused & (s->refused - 1)) == 0) {
                unsigned b;

                if (r.tripwire) {
                    error_printf("a6700-cp: cp-dmm TRIPWIRE ch %u mode %u "
                                 "head=%u tail=%u dst=0x%08x len=%u "
                                 "src=0x%08x w0=0x%08x w1=0x%08x: %s "
                                 "(trips %u); no ack, no reply, request stays "
                                 "queued; payload PA 0x%" PRIx64
                                 " first %u bytes:", ch, mode, head, tail,
                                 r.dst, r.len, r.src, r.w[0], r.w[1], r.why,
                                 s->dmm_trips, r.pa, r.rawlen);
                } else if (r.opt_tripwire) {
                    error_printf("a6700-cp: cp-opt TRIPWIRE ch %u mode %u "
                                 "head=%u tail=%u dst=0x%08x len=%u "
                                 "src=0x%08x w0=0x%08x w1=0x%08x: %s "
                                 "(trips %u); no ack, no reply, request stays "
                                 "queued; payload PA 0x%" PRIx64
                                 " first %u bytes:", ch, mode, head, tail,
                                 r.dst, r.len, r.src, r.w[0], r.w[1], r.why,
                                 s->opt_trips, r.pa, r.rawlen);
                } else if (r.capid_tripwire) {
                    error_printf("a6700-cp: cp-capid TRIPWIRE ch %u mode %u "
                                 "head=%u tail=%u dst=0x%08x len=%u "
                                 "src=0x%08x w0=0x%08x w1=0x%08x: %s "
                                 "(trips %u); no ack, no reply, request stays "
                                 "queued; payload PA 0x%" PRIx64
                                 " first %u bytes:", ch, mode, head, tail,
                                 r.dst, r.len, r.src, r.w[0], r.w[1], r.why,
                                 s->capid_trips, r.pa, r.rawlen);
                } else if (r.capidtbl_tripwire) {
                    error_printf("a6700-cp: cp-capidtbl TRIPWIRE ch %u mode %u "
                                 "head=%u tail=%u dst=0x%08x len=%u "
                                 "src=0x%08x w0=0x%08x w1=0x%08x: %s "
                                 "(trips %u); no ack, no reply, request stays "
                                 "queued; payload PA 0x%" PRIx64
                                 " first %u bytes:", ch, mode, head, tail,
                                 r.dst, r.len, r.src, r.w[0], r.w[1], r.why,
                                 s->capidtbl_trips, r.pa, r.rawlen);
                } else if (r.osd_tripwire) {
                    error_printf("a6700-cp: cp-osd TRIPWIRE ch %u mode %u "
                                 "head=%u tail=%u dst=0x%08x len=%u "
                                 "src=0x%08x w0=0x%08x w1=0x%08x: %s "
                                 "(trips %u); no ack, no reply, request stays "
                                 "queued; payload PA 0x%" PRIx64
                                 " first %u bytes:", ch, mode, head, tail,
                                 r.dst, r.len, r.src, r.w[0], r.w[1], r.why,
                                 s->osd_trips, r.pa, r.rawlen);
                } else if (r.seq_tripwire) {
                    error_printf("a6700-cp: cp-seq TRIPWIRE ch %u mode %u "
                                 "head=%u tail=%u dst=0x%08x len=%u "
                                 "src=0x%08x w0=0x%08x w1=0x%08x: %s "
                                 "(trips %u); no ack, no reply, request stays "
                                 "queued; payload PA 0x%" PRIx64
                                 " first %u bytes:", ch, mode, head, tail,
                                 r.dst, r.len, r.src, r.w[0], r.w[1], r.why,
                                 s->seq_trips, r.pa, r.rawlen);
                } else if (r.icdt_tripwire) {
                    error_printf("a6700-cp: cp-icdt TRIPWIRE ch %u mode %u "
                                 "head=%u tail=%u dst=0x%08x len=%u "
                                 "src=0x%08x w0=0x%08x w1=0x%08x: %s "
                                 "(trips %u); no ack, no reply, request stays "
                                 "queued; payload PA 0x%" PRIx64
                                 " first %u bytes:", ch, mode, head, tail,
                                 r.dst, r.len, r.src, r.w[0], r.w[1], r.why,
                                 s->icdt_trips, r.pa, r.rawlen);
                } else if (r.adf016a_tripwire) {
                    error_printf("a6700-cp: cp-adf-016a TRIPWIRE ch %u mode "
                                 "%u head=%u tail=%u dst=0x%08x len=%u "
                                 "src=0x%08x w0=0x%08x w1=0x%08x: %s "
                                 "(trips %u); no ack, no reply, request stays "
                                 "queued; payload PA 0x%" PRIx64
                                 " first %u bytes:", ch, mode, head, tail,
                                 r.dst, r.len, r.src, r.w[0], r.w[1], r.why,
                                 s->adf016a_trips, r.pa, r.rawlen);
                } else if (r.adf_async_tripwire) {
                    error_printf("a6700-cp: cp-adf-async TRIPWIRE ch %u mode "
                                 "%u head=%u tail=%u dst=0x%08x len=%u "
                                 "src=0x%08x w0=0x%08x w1=0x%08x: %s "
                                 "(trips %u); no ack, no completion, request "
                                 "stays queued; payload PA 0x%" PRIx64
                                 " first %u bytes:", ch, mode, head, tail,
                                 r.dst, r.len, r.src, r.w[0], r.w[1], r.why,
                                 s->adf_async_trips, r.pa, r.rawlen);
                } else if (r.img_set_tripwire) {
                    error_printf("a6700-cp: cp-img-set TRIPWIRE ch %u mode "
                                 "%u head=%u tail=%u dst=0x%08x len=%u "
                                 "src=0x%08x w0=0x%08x w1=0x%08x w2=0x%08x: "
                                 "%s (trips %u); no ack, nothing published, "
                                 "request stays queued; payload PA 0x%" PRIx64
                                 " first %u bytes:", ch, mode, head, tail,
                                 r.dst, r.len, r.src, r.w[0], r.w[1], r.w[2],
                                 r.why, s->img_set_trips, r.pa, r.rawlen);
                } else if (r.adf_status_tripwire) {
                    error_printf("a6700-cp: cp-adf-status TRIPWIRE ch %u mode "
                                 "%u head=%u tail=%u dst=0x%08x len=%u "
                                 "src=0x%08x w0=0x%08x w1=0x%08x w2=0x%08x: "
                                 "%s (trips %u); no ack, no reply, request "
                                 "stays queued; payload PA 0x%" PRIx64
                                 " first %u bytes:", ch, mode, head, tail,
                                 r.dst, r.len, r.src, r.w[0], r.w[1], r.w[2],
                                 r.why, s->adf_status_trips, r.pa, r.rawlen);
                } else {
                    error_printf("a6700-cp: peer refuse ch %u mode %u head=%u "
                                 "tail=%u dst=0x%08x len=%u src=0x%08x "
                                 "w0=0x%08x w1=0x%08x: %s (refused %u); no "
                                 "ack, request stays queued; payload PA 0x%"
                                 PRIx64 " first %u bytes:", ch, mode, head,
                                 tail, r.dst, r.len, r.src, r.w[0], r.w[1],
                                 r.why, s->refused, r.pa, r.rawlen);
                }
                for (b = 0; b < r.rawlen; b++) {
                    error_printf(" %02x", r.raw[b]);
                }
                error_printf("\n");
                a6700_cp_peer_log_pending(s, p, ch, mode, head, tail, 16);
            }
            /*
             * One-time full pending dump at the run's first refusal: every
             * queued entry with its first 16 payload bytes, so undecoded
             * senders behind the frozen head (cp-refused-heads-decode.md
             * 10.4) are visible in the receipt.
             */
            if (s->refused == 1) {
                a6700_cp_peer_log_pending(s, p, ch, mode, head, tail,
                                          A6700_CP_RING_N);
            }
            break;
        }
        if (!s->handshake_pulsed) {
            break;      /* the doorbell line is still the handshake line */
        }
        need_msg = act == A6700_CP_ACT_CMD4 || act == A6700_CP_ACT_DMM ||
                   act == A6700_CP_ACT_OPT_A || act == A6700_CP_ACT_OPT_B ||
                   act == A6700_CP_ACT_CAPID_1000 ||
                   act == A6700_CP_ACT_CAPIDTBL ||
                   act == A6700_CP_ACT_SEQ ||
                   act == A6700_CP_ACT_OSD ||
                   act == A6700_CP_ACT_ICDT ||
                   act == A6700_CP_ACT_ADF016A ||
                   act == A6700_CP_ACT_ADF_ASYNC ||
                   act == A6700_CP_ACT_ADF_STATUS ||
                   act == A6700_CP_ACT_SVC909C ||
                   act == A6700_CP_ACT_SVC909A ||
                   act == A6700_CP_ACT_SVC9284 ||
                   act == A6700_CP_ACT_SVC0330 ||
                   act == A6700_CP_ACT_SVC033F ||
                   act == A6700_CP_ACT_SVC0165 ||
                   act == A6700_CP_ACT_PROBEZ ||
                   act == A6700_CP_ACT_ZSYNC ||
                   act == A6700_CP_ACT_UDATE_REQ ||
                   act == A6700_CP_ACT_VDFTC ||
                   act == A6700_CP_ACT_SVC9004 ||
                   act == A6700_CP_ACT_CAPID_0102;
        if (!a6700_cp_peer_room(s, page, false, p->cp_tail_lo)) {
            break;
        }
        if (need_msg) {
            if (!a6700_cp_peer_room(s, page, true, p->cp_tail_hi)) {
                break;
            }
            for (k = 0; k < A6700_CP_MSG_N && p->msg[k].used; k++) {
            }
            if (k == A6700_CP_MSG_N) {
                error_printf("a6700-cp: no free message buffer (ch %u mode "
                             "%u); %s reply deferred\n", ch, mode,
                             act == A6700_CP_ACT_DMM ? "DMM" :
                             act == A6700_CP_ACT_CMD4 ? "cmd-4" :
                             act == A6700_CP_ACT_OPT_A ? "OPT A" :
                             act == A6700_CP_ACT_OPT_B ? "OPT B" :
                             act == A6700_CP_ACT_CAPID_1000 ? "CAPID 0x1000" :
                             act == A6700_CP_ACT_CAPIDTBL ? "CAPIDTBL" :
                             act == A6700_CP_ACT_SEQ ? "SEQ" :
                             act == A6700_CP_ACT_OSD ? "OSD" :
                             act == A6700_CP_ACT_ICDT ? "ICDT" :
                             act == A6700_CP_ACT_ADF016A ? "ADF 0x016a" :
                             act == A6700_CP_ACT_ADF_ASYNC ? "ADF 0x0118" :
                             act == A6700_CP_ACT_SVC909C ? "SVC 0x909C015B" :
                             act == A6700_CP_ACT_SVC909A ? "SVC 0x909A015A" :
                             act == A6700_CP_ACT_SVC909A_0127 ?
                             "SVC 0x909A015A cmd 0x0127" :
                             act == A6700_CP_ACT_SVC9284 ? "SVC 0x92840747" :
                             act == A6700_CP_ACT_SVC0330 ? "SVC 0x92840747 cmd 0x0330" :
                             act == A6700_CP_ACT_SVC033F ? "SVC 0x92840747 cmd 0x033f" :
                             act == A6700_CP_ACT_SVC0165 ? "SVC 0x92840747 cmd 0x0165" :
                             act == A6700_CP_ACT_PROBEZ ? "E9426 PROBE" :
                             act == A6700_CP_ACT_ZSYNC ? "E9429 ZSYNC PROBE" :
                             act == A6700_CP_ACT_UDATE_REQ ? "E9454 udate cmd 2" :
                             act == A6700_CP_ACT_VDFTC ? "VDF 0x9059000E cmd 0x0205" :
                             act == A6700_CP_ACT_SVC9004 ? "SVC 0x90040193" :
                             "CAPID 0x1001/0x1002");
                break;
            }
            m = &p->msg[k];
        }

        /*
         * E9451 LOOKAHEAD cp-front-key: the sync server's in-place reply,
         * written back to the request payload (desc+0x00) BEFORE the ack
         * that wakes the AP waiter (contract at a6700_cp_front_shape).
         */
        if (act == A6700_CP_ACT_FRONT) {
            uint8_t fr[A6700_CP_FRONT_LEN];

            a6700_cp_read(s->as, r.pa, fr, sizeof(fr));
            fr[2] = 0;                                  /* rc 0 */
            memset(fr + 4, 0, sizeof(fr) - 4);          /* [A] parts off */
            stl_le_p(fr + 0x08, s->front_word);         /* CAkey 0x6000 */
            address_space_rw(s->as, r.pa, MEMTXATTRS_UNSPECIFIED, fr,
                             sizeof(fr), true);
            s->front_replies++;
            if (s->front_replies <= 3 || s->front_word != s->front_last ||
                (s->front_replies & (s->front_replies - 1)) == 0) {
                error_printf("a6700-cp: replied FRONT 0x90280132 LOOKAHEAD "
                             "stand-in (sync, sub %u, src 0x%08x, payload PA "
                             "0x%" PRIx64 "): in-place 24 bytes {rc 0, [4] "
                             "0, +0x08 word 0x6000 = 0x%08x%s} then status-0 "
                             "ack (front replies %u)\n",
                             (r.w[0] >> 8) & 0xffU, r.src, r.pa,
                             s->front_word,
                             s->front_word != s->front_last ? " CHANGED" : "",
                             s->front_replies);
            }
            s->front_last = s->front_word;
        }

        /* CP->AP ack of the request: verbatim descriptor, status 0 (§4.2). */
        {
            uint8_t ack[32];
            uint32_t new_tail = (p->cp_tail_lo + 1) % A6700_CP_RING_N;

            memcpy(ack, r.desc, sizeof(ack));
            stl_le_p(ack + 0x14, 0);
            if (!a6700_cp_peer_put(s, page, a6700_cp_off(p->cp_tail_lo), ack,
                                   sizeof(ack)) ||
                !a6700_cp_peer_put32(s, page, A6700_CP_LOW_TAIL, new_tail)) {
                break;
            }
            p->cp_tail_lo = new_tail;
            p->acks++;
            set_lo = true;
        }
        /* E9451: the 10 ms front-key poll is logged by its own throttled line */
        if (act != A6700_CP_ACT_FRONT)
        error_printf("a6700-cp: peer ack ch %u mode %u: dst=0x%08x len=%u "
                     "src=0x%08x w0=0x%08x w1=0x%08x status 0 (acks %u, "
                     "head %u->%u)%s\n", ch, mode, r.dst, r.len, r.src,
                     r.w[0], r.w[1], p->acks, head,
                     (head + 1) % A6700_CP_RING_N,
                     need_msg ? "" :
                     act == A6700_CP_ACT_OSD_ACK ?
                     " (osd 0x2002: fire-and-forget, nothing is dropped)" :
                     act == A6700_CP_ACT_IMG_401C ?
                     " (img-401c: send-only PID set 0x401c set_shut_drive, "
                     "ack only; CP-side store not modelled)" :
                     act == A6700_CP_ACT_IMG_4022 ?
                     " (img-4022: send-only PID set 0x4022 AF area, ack "
                     "only; CP-side store not modelled)" :
                     act == A6700_CP_ACT_IMG_4023 ?
                     " (img-4023: send-only PID set 0x4023 AF mode, ack "
                     "only; CP-side store not modelled)" :
                     act == A6700_CP_ACT_IMG_4084 ?
                     " (img-4084: send-only PID set 0x4084 AE lock, ack "
                     "only; CP-side store not modelled)" :
                     act == A6700_CP_ACT_IMG_40FB ?
                     " (img-40fb: send-only PID set 0x40fb, ack only; "
                     "CP-side store not modelled)" :
                     act == A6700_CP_ACT_VDF020B ?
                     " (vdf-020b: send-only VDF cmd 0x020b, ack only; CP-side "
                     "effect not modelled)" :
                     act == A6700_CP_ACT_SVC9004_4037 ?
                     " (svc9004-4037: send-only PID set 0x4037 "
                     "set_still_unlock, ack only; CP-side store not modelled)" :
                     act == A6700_CP_ACT_IMG_QUEUE ?
                     " (img-queue: send-only PID set, ack only; CP-side "
                     "store not modelled)" :
                     act == A6700_CP_ACT_IMG_SET ?
                     " (img-set: send-only PID set, ack only; CP-side store "
                     "not modelled)" :
                     (r.dst == A6700_CP_CAPID_QID ||
                      r.dst == A6700_CP_OPT_QID ?
                      " (send-only cmd: the sender never waits, nothing is "
                      "dropped)" :
                      " [A] CP-side effect not modelled; message dropped "
                      "after ack"));

        if (act == A6700_CP_ACT_OSD_ACK) {
            s->osd_acks++;
            s->seen_osd = true;
        }
        if (act == A6700_CP_ACT_IMG_SET &&
            r.img_set_row == A6700_CP_IMG_SET_DISPRES0_ROW) {
            a6700_cp_opt.img_set_dispres0_acks++;
            s->seen_img_set = true;
            error_printf("a6700-cp: img-set ack %s (PID 0x%04x, w1=0x%08x "
                         "w2=0x%08x): TYPE_PARAM_SET consumed, nothing "
                         "published (row acks %u/%u)\n",
                         a6700_cp_img_set_dispres0_row.name,
                         a6700_cp_img_set_dispres0_row.pid, r.w[1], r.w[2],
                         a6700_cp_opt.img_set_dispres0_acks, A6700_CP_IMG_SET_BOUND);
        } else if (act == A6700_CP_ACT_IMG_SET) {
            s->img_set_acks[r.img_set_row]++;
            s->seen_img_set = true;
            error_printf("a6700-cp: img-set ack %s (PID 0x%04x, w1=0x%08x "
                         "w2=0x%08x): TYPE_PARAM_SET consumed, nothing "
                         "published (row acks %u/%u; img-set acks "
                         "%u/%u/%u/%u)\n",
                         a6700_cp_img_set_rows[r.img_set_row].name,
                         a6700_cp_img_set_rows[r.img_set_row].pid, r.w[1],
                         r.w[2], s->img_set_acks[r.img_set_row],
                         A6700_CP_IMG_SET_BOUND, s->img_set_acks[0],
                         s->img_set_acks[1], s->img_set_acks[2],
                         s->img_set_acks[3]);
        }
        if (act == A6700_CP_ACT_IMG_401C) {
            s->img401c_acks++;
            s->seen_img401c = true;
            error_printf("a6700-cp: img-401c ack (PID 0x401c set_shut_drive, "
                         "w1=0x%08x w2=0x%08x): send-only PID set consumed, "
                         "nothing published (img-401c acks %u/%u)\n", r.w[1],
                         r.w[2], s->img401c_acks, A6700_CP_IMG401C_BOUND);
        }
        if (act == A6700_CP_ACT_IMG_4022) {
            s->img4022_acks++;
            s->seen_img4022 = true;
            error_printf("a6700-cp: img-4022 ack (PID 0x4022 AF area, len %u, "
                         "w1=0x%08x w2=0x%08x): send-only PID set consumed, "
                         "nothing published (img-4022 acks %u/%u)\n", r.len,
                         r.w[1], r.w[2], s->img4022_acks,
                         A6700_CP_IMG4022_BOUND);
        }
        if (act == A6700_CP_ACT_IMG_4023) {
            s->img4023_acks++;
            s->seen_img4023 = true;
            error_printf("a6700-cp: img-4023 ack (PID 0x4023 AF mode, len %u, "
                         "w1=0x%08x w2=0x%08x): send-only PID set consumed, "
                         "nothing published (img-4023 acks %u/%u)\n", r.len,
                         r.w[1], r.w[2], s->img4023_acks,
                         A6700_CP_IMG4023_BOUND);
        }
        if (act == A6700_CP_ACT_IMG_40FB) {
            s->img40fb_acks++;
            s->seen_img40fb = true;
            error_printf("a6700-cp: img-40fb ack (PID 0x40fb send-only set, "
                         "len %u, w1=0x%08x w2=0x%08x): consumed, nothing "
                         "published (img-40fb acks %u/%u)\n", r.len,
                         r.w[1], r.w[2], s->img40fb_acks,
                         A6700_CP_IMG40FB_BOUND);
        }
        if (act == A6700_CP_ACT_IMG_4084) {
            s->img4084_acks++;
            s->seen_img4084 = true;
            error_printf("a6700-cp: img-4084 ack (PID 0x4084 AE lock, len %u, "
                         "w1=0x%08x w2=0x%08x): send-only PID set consumed, "
                         "nothing published (img-4084 acks %u/%u)\n", r.len,
                         r.w[1], r.w[2], s->img4084_acks,
                         A6700_CP_IMG4084_BOUND);
        }
        if (act == A6700_CP_ACT_IMG_QUEUE) {
            const A6700CpImgQueueRow *q =
                &a6700_cp_img_queue_rows[r.imgq_row];

            s->imgq_acks[r.imgq_row]++;
            error_printf("a6700-cp: img-queue ack (PID 0x%04x %s, "
                         "w1=0x%08x w2=0x%08x): send-only PID set consumed, "
                         "nothing published (row acks %u/%u)\n", q->pid,
                         q->name, r.w[1], r.w[2], s->imgq_acks[r.imgq_row],
                         A6700_CP_IMG_QUEUE_BOUND);
        }
        if (act == A6700_CP_ACT_SVC909A_0127) {
            s->svc909a_0127_acks++;
            error_printf("a6700-cp: svc 0x909A015A cmd 0x0127 ack (len 12, "
                         "w2 0x802a0116, src 0x%08x): send-only, nothing "
                         "published, the sender never waits (acks %u/%u)\n",
                         r.src, s->svc909a_0127_acks,
                         A6700_CP_SVC909A_0127_BOUND);
        }
        if (act == A6700_CP_ACT_ADF_STATUS_ACK &&
            r.adf_status_row == A6700_CP_ADF_STATUS_ST5B_ROW) {
            a6700_cp_opt.adf_st5_freq10_acks++;
            s->seen_adf_status = true;
            error_printf("a6700-cp: adf-status ack ST5b (cmd 0x0429, len %u, "
                         "raw[8]=0x%02x): [A] CP-side effect not modelled; "
                         "message dropped after ack (row acks %u/%u)\n",
                         r.len, r.raw[8], a6700_cp_opt.adf_st5_freq10_acks,
                         A6700_CP_ADF_STATUS_BOUND);
        } else if (act == A6700_CP_ACT_ADF_STATUS ||
                   act == A6700_CP_ACT_ADF_STATUS_ACK) {
            const A6700CpAdfStatusRow *st =
                &a6700_cp_adf_status_rows[r.adf_status_row];

            /*
             * Ack first, then the per-row counter, then the receipt line (the
             * head advances after the ack and - for ST2..ST4 - after the HIGH
             * reply below).  One head-index advance per consumed descriptor is
             * the dedupe; nothing here compares request bytes.
             */
            s->adf_status_acks[r.adf_status_row]++;
            s->seen_adf_status = true;
            error_printf("a6700-cp: adf-status ack %s (cmd 0x%04x, len %u): "
                         "%s (row acks %u/%u; cp-adf-status acks %u/%u/%u/%u/"
                         "%u/%u/%u replies %u trips %u)\n", st->name, st->cmd,
                         r.len,
                         st->replies
                         ? "status wait row: 12-byte status-0 reply follows "
                           "the shared publisher"
                         : "[A] CP-side effect not modelled; message dropped "
                           "after ack",
                         s->adf_status_acks[r.adf_status_row],
                         A6700_CP_ADF_STATUS_BOUND, s->adf_status_acks[0],
                         s->adf_status_acks[1], s->adf_status_acks[2],
                         s->adf_status_acks[3], s->adf_status_acks[4],
                         s->adf_status_acks[5], s->adf_status_acks[6],
                         s->adf_status_replies, s->adf_status_trips);
        }
        if (act == A6700_CP_ACT_SVC909C) {
            s->svc909c_acks++;
            s->seen_svc909c = true;
            error_printf("a6700-cp: svc 0x909C015B ack (cmd 0x0101, len %u): "
                         "status wait row, 16-byte reply follows the shared "
                         "publisher (acks %u/%u)\n", r.len, s->svc909c_acks,
                         A6700_CP_SVC909C_BOUND);
        }
        if (act == A6700_CP_ACT_SVC909A) {
            s->svc909a_acks++;
            s->seen_svc909a = true;
            error_printf("a6700-cp: svc 0x909A015A ack (cmd 0x0109, len %u): "
                         "status wait row, 12-byte reply follows the shared "
                         "publisher (acks %u/%u)\n", r.len, s->svc909a_acks,
                         A6700_CP_SVC909A_BOUND);
        }
        if (act == A6700_CP_ACT_SVC9284) {
            s->svc9284_acks++;
            s->seen_svc9284 = true;
            error_printf("a6700-cp: svc 0x92840747 ack (cmd 0x0161, len %u): "
                         "status wait row, 12-byte reply follows the shared "
                         "publisher (acks %u/%u)\n", r.len, s->svc9284_acks,
                         A6700_CP_SVC9284_BOUND);
        }
        if (act == A6700_CP_ACT_SVC0330) {
            s->svc0330_acks++;
            s->seen_svc0330 = true;
            error_printf("a6700-cp: svc 0x92840747 ack (cmd 0x0330, len %u): "
                         "adf_set_volume status row, 12-byte reply follows the "
                         "shared publisher (acks %u/%u)\n", r.len,
                         s->svc0330_acks, A6700_CP_SVC0330_BOUND);
        }
        if (act == A6700_CP_ACT_SVC033F) {
            s->svc033f_acks++;
            s->seen_svc033f = true;
            error_printf("a6700-cp: svc 0x92840747 ack (cmd 0x033f, len %u): "
                         "sys_get_system_sound_address row, 24-byte reply "
                         "follows the shared publisher (acks %u/%u)\n", r.len,
                         s->svc033f_acks, A6700_CP_SVC033F_BOUND);
        }
        if (act == A6700_CP_ACT_SVC0165) {
            s->svc0165_acks++;
            error_printf("a6700-cp: svc 0x92840747 ack (cmd 0x0165, len %u): "
                         "vdf_disp_set_panel_resolution row, 12-byte zero-"
                         "status stand-in reply follows (E9418 PROBE; acks "
                         "%u/%u)\n", r.len, s->svc0165_acks,
                         A6700_CP_SVC0165_BOUND);
        }
        if (act == A6700_CP_ACT_PROBEZ) {
            s->probez_n[r.pz_kind]++;
            error_printf("a6700-cp: PROBEZ ack dst=0x%08x cmd=0x%04x len=%u "
                         "src=0x%08x (kind %u, acks %u/%u): E9426 PROBE "
                         "zero-status stand-in, %u-byte reply follows\n",
                         r.dst, r.pz_cmd, r.len, r.src, r.pz_kind,
                         s->probez_n[r.pz_kind],
                         A6700_CP_PZ_BOUND(r.pz_kind), r.pz_len);
        }
        if (act == A6700_CP_ACT_SO10) {
            int so = a6700_cp_so10_cmd_index(&r, s->adf_so10_vdf);

            s->so10_acks[so]++;
            s->seen_so10 = true;
            error_printf("a6700-cp: svc 0x92840747 ack (cmd 0x%04x, len %u, "
                         "arg %u): send-only send_no_wait row, ack only, "
                         "nothing published (acks %u/%u)\n",
                         a6700_cp_so10_cmds[so], r.len, r.raw[8],
                         s->so10_acks[so], A6700_CP_SO10_BOUND);
        }
        if (act == A6700_CP_ACT_VDFTC) {
            s->vdftc_acks++;
            error_printf("a6700-cp: vdf 0x9059000e ack (cmd 0x0205 "
                         "set_timecode, len %u): wait row, 36-byte reply "
                         "follows the shared publisher (acks %u/%u)\n", r.len,
                         s->vdftc_acks, A6700_CP_VDFTC_BOUND);
        }
        if (act == A6700_CP_ACT_SVC9004) {
            s->svc9004_acks++;
            s->seen_svc9004 = true;
            error_printf("a6700-cp: svc 0x90040193 ack (pid 0x403d, len %u): "
                         "imaging completion row, 12-byte reply follows the "
                         "shared publisher (acks %u/%u)\n", r.len,
                         s->svc9004_acks, A6700_CP_SVC9004_BOUND);
        }
        if (act == A6700_CP_ACT_VDF020B) {
            a6700_cp_opt.vdf020b_acks++;
            a6700_cp_opt.seen_vdf020b = true;
            error_printf("a6700-cp: vdf 0x9059000e ack (cmd 0x020b, len %u, "
                         "src 0x%08x): send-only row consumed, nothing "
                         "published (acks %u/%u)\n", r.len, r.src,
                         a6700_cp_opt.vdf020b_acks, A6700_CP_VDF020B_BOUND);
        }
        if (act == A6700_CP_ACT_SVC9004_4037) {
            s->svc9004_4037_acks++;
            s->seen_svc9004_4037 = true;
            error_printf("a6700-cp: svc 0x90040193 ack (pid 0x4037 "
                         "set_still_unlock, len %u, w1=0x%08x w2=0x%08x "
                         "w3=0x%08x): send-only PID set consumed, nothing "
                         "published (svc9004-4037 acks %u/%u)\n", r.len,
                         r.w[1], r.w[2], r.w[3], s->svc9004_4037_acks,
                         A6700_CP_SVC9004_4037_BOUND);
        }

        if (need_msg) {
            /*
             * The CP->AP message to the request's reply qid (§4.1, bank-B
             * pull): the cmd-4 reply {4, 0}, the 0x28-byte DMM alloc reply
             * (cp-dmm-reply, E9215 3.8), the 12-byte OPT A/B reply
             * (cp-opt-reply), the 16-byte CAPID reply, the 24-byte CAPIDTBL
             * reply, the 12-zero-byte SEQ replies, the 0x28-byte ICDT
             * 0x802a resolve reply (cp-icdt-reply) and the 0x12-byte ADF
             * 0x016a panelevf device info reply (cp-adf-016a-reply).  One
             * shared publisher
             * for all reply kinds: one descriptor writer, one tail writer,
             * one doorbell.
             *
             * Ordering note: the LOW send-ack is published above, before
             * this HIGH reply.  If the HIGH peer_put fails, the loop breaks
             * without advancing cp_head_hi and the next tick re-acks the
             * request; reachable only through the room-failure path, and
             * bounded by the 4-buffer message pool plus receive-ack
             * retirement (the ack itself is idempotent for the AP).
             */
            uint8_t md[32] = { 0 };
            uint64_t ppa = A6700_CP_POOL_BASE + pgi * A6700_CP_POOL_SLICE +
                           k * A6700_CP_MSG_BUF;
            uint32_t new_tail = (p->cp_tail_hi + 1) % A6700_CP_RING_N;

            memset(m, 0, sizeof(*m));
            m->used = true;
            m->dst = r.src;
            if (act == A6700_CP_ACT_OPT_A || act == A6700_CP_ACT_OPT_B) {
                bool a = act == A6700_CP_ACT_OPT_A;

                m->len = A6700_CP_OPT_REPLY_LEN;
                m->src = A6700_CP_OPT_QID;
                /* The descriptor's src is the sender's poison; the reply goes
                 * to the qid the request names at +0x04 (w1, exact-matched). */
                m->dst = r.w[1];
                a6700_cp_opt_build_reply(m->data, a);
            } else if (act == A6700_CP_ACT_CAPID_1000 ||
                       act == A6700_CP_ACT_CAPID_0102) {
                m->len = A6700_CP_CAPID_REPLY_LEN;
                m->src = A6700_CP_CAPID_QID;
                /* m->dst stays r.src: the per-call one-shot reply mailbox. */
                a6700_cp_capid_build_reply(m->data, r.capid_cmd);
            } else if (act == A6700_CP_ACT_CAPIDTBL) {
                m->len = A6700_CP_CAPIDTBL_REPLY_LEN;
                m->src = A6700_CP_CAPIDTBL_QID;
                /* m->dst stays r.src: the fixed AP-local qid 0x8285074F. */
                a6700_cp_capidtbl_build_reply(m->data, r.capidtbl_acked);
            } else if (act == A6700_CP_ACT_OSD) {
                m->len = A6700_CP_OSD_REPLY_LEN;
                m->src = A6700_CP_OSD_QID;
                /*
                 * m->dst stays r.src: the one-shot 0x8280xxxx queue.  Every
                 * body byte is zero (memset above) except the CP handle.
                 */
                stl_le_p(m->data + 0x08, A6700_CP_DMM_HANDLE);  /* [A] */
            } else if (act == A6700_CP_ACT_SEQ) {
                m->len = a6700_cp_seq_rows[r.seq_row].reply_len;
                m->src = a6700_cp_seq_rows[r.seq_row].dst;
                /*
                 * m->dst stays r.src: the one-shot 0x81CFxxxx scoped qid.
                 * The body is the 12 zero bytes of the memset(m, 0, ...)
                 * above: the status word at +0x08 is zero BY that memset and
                 * no other word is written (contract comment above).
                 */
            } else if (act == A6700_CP_ACT_DMM) {
                m->len = A6700_CP_DMM_REPLY_LEN;
                m->src = A6700_CP_DMM_QID;
                a6700_cp_dmm_build_reply(m->data, &r, s->dmm_allocs);
            } else if (act == A6700_CP_ACT_ADF016A) {
                m->len = A6700_CP_ADF016A_REPLY_LEN;
                m->src = A6700_CP_ADF_QID;
                /*
                 * m->dst stays r.src: the sender's one-shot 0x81CFxxxx qid.
                 * The body carries the six decoded fields only.
                 */
                a6700_cp_adf016a_build_reply(m->data);
            } else if (act == A6700_CP_ACT_ADF_ASYNC) {
                m->len = A6700_CP_ADF_ASYNC_REPLY_LEN;
                m->src = A6700_CP_ADF_QID;
                /*
                 * m->dst stays r.src: the ADF worker's long-lived dynamic
                 * qid (DAT_142640f8), never a scoped one-shot mailbox.
                 */
                a6700_cp_adf_async_build_completion(m->data);
            } else if (act == A6700_CP_ACT_ADF_STATUS) {
                m->len = A6700_CP_ADF_STATUS_REPLY_LEN;
                m->src = A6700_CP_ADF_QID;
                /*
                 * m->dst stays r.src: the send_and_wait_cmp_i one-shot
                 * 0x81CFxxxx scoped qid.  Only +0x08 is written.
                 */
                a6700_cp_adf_status_build_reply(m->data);
            } else if (act == A6700_CP_ACT_SVC909C) {
                m->len = A6700_CP_SVC909C_REPLY_LEN;
                m->src = A6700_CP_SVC909C_QID;
                /*
                 * m->dst stays r.src: the send_and_wait_cmp_i one-shot
                 * 0x81CFxxxx scoped qid (E9302 section 3.2).
                 */
                a6700_cp_svc909c_build_reply(m->data, r.raw[8]);
            } else if (act == A6700_CP_ACT_SVC909A) {
                m->len = A6700_CP_SVC909A_REPLY_LEN;
                m->src = A6700_CP_SVC909A_QID;
                /*
                 * m->dst stays r.src: the send_and_wait_cmp_i one-shot
                 * 0x81CFxxxx scoped qid (E9303 section 3.2).
                 */
                a6700_cp_svc909a_build_reply(m->data);
            } else if (act == A6700_CP_ACT_SVC9284) {
                m->len = A6700_CP_SVC9284_REPLY_LEN;
                m->src = A6700_CP_ADF_QID;
                /*
                 * m->dst stays r.src: the send_and_wait_cmp_i one-shot
                 * 0x81CFxxxx scoped qid (E9304 section 3).
                 */
                a6700_cp_svc9284_build_reply(m->data);
            } else if (act == A6700_CP_ACT_SVC0330) {
                m->len = A6700_CP_SVC0330_REPLY_LEN;
                m->src = A6700_CP_ADF_QID;
                /*
                 * m->dst stays r.src: the send_and_wait_cmp_i one-shot
                 * 0x81CFxxxx scoped qid (E9339 section 2).
                 */
                a6700_cp_svc0330_build_reply(m->data);
            } else if (act == A6700_CP_ACT_SVC033F) {
                m->len = A6700_CP_SVC033F_REPLY_LEN;
                m->src = A6700_CP_ADF_QID;
                /* m->dst stays r.src (the scoped one-shot reply qid, E9356 3). */
                a6700_cp_svc033f_build_reply(m->data);
            } else if (act == A6700_CP_ACT_SVC0165) {
                m->len = A6700_CP_SVC0165_REPLY_LEN;
                m->src = A6700_CP_ADF_QID;
                /* m->dst stays r.src (scoped one-shot reply qid). */
                a6700_cp_svc0165_build_reply(m->data);
            } else if (act == A6700_CP_ACT_PROBEZ) {
                m->len = r.pz_len;
                m->src = r.dst;     /* the queue that "answers" (HDMI or ADF) */
                /* m->dst stays r.src (scoped one-shot reply qid). */
                memcpy(m->data, r.pz_reply, r.pz_len);
            } else if (act == A6700_CP_ACT_ZSYNC) {
                m->len = r.zs_len;
                m->src = r.dst;     /* the queue that "answers" */
                /* m->dst stays r.src (the reply qid the sender waits on). */
                memcpy(m->data, r.zs_reply, r.zs_len);
            } else if (act == A6700_CP_ACT_UDATE_REQ) {
                /*
                 * E9454: the responder's reply (mirror of the AP's own
                 * udate_distribution_thread case 2 + FUN_00101bc0): the
                 * request frame with status +0x04 = 0, the date at +0x10
                 * (u16 year, u8 month, day, hour, min, sec, -, u16 ms,
                 * flag +0x0C = 0) and tz/dst at +0x20, sent to the reply qid
                 * at +0x0C.  The date is a fixed [A] value.
                 */
                m->len = A6700_CP_UDATE_LEN;
                m->src = A6700_CP_UDATE_CP_QID;
                m->dst = r.w[3];
                a6700_cp_read(s->as, r.pa, m->data, A6700_CP_UDATE_LEN);
                stl_le_p(m->data + 0x04, 0);
                memset(m->data + 0x10, 0, 0x18);
                stw_le_p(m->data + 0x10, 2026);
                m->data[0x12] = 12;
                m->data[0x13] = 2;
                m->data[0x14] = 12;
            } else if (act == A6700_CP_ACT_VDFTC) {
                m->len = A6700_CP_VDFTC_REPLY_LEN;
                m->src = A6700_CP_VDFTC_QID;
                /*
                 * m->dst stays r.src: the sender's one-shot reply qid, the
                 * id it blocks on in ReceiveASync (contract comment above).
                 */
                a6700_cp_vdftc_build_reply(m->data);
            } else if (act == A6700_CP_ACT_SVC9004) {
                m->len = A6700_CP_SVC9004_REPLY_LEN;
                m->src = A6700_CP_SVC9004_QID;
                /*
                 * m->dst stays r.src: the fixed AP imaging queue 0x80020002.
                 * The CP-side handler replies to that source only (E9305 §3).
                 */
                a6700_cp_svc9004_build_reply(m->data, &r);
            } else if (act == A6700_CP_ACT_ICDT) {
                m->len = A6700_CP_DMM_REPLY_LEN;
                m->src = A6700_CP_DMM_QID;
                /*
                 * m->dst stays r.src: the resolver's 0x8282xxxx dynamic id.
                 */
                a6700_cp_icdt_build_reply(m->data, &r);
            } else {
                m->len = 8;
                m->src = A6700_CP_UFP_QID;
                stl_le_p(m->data, A6700_CP_UFP_CMD);
                stl_le_p(m->data + 4, 0);
            }
            stq_le_p(md, ppa);
            stl_le_p(md + 0x08, m->len);
            stl_le_p(md + 0x0c, m->dst);
            stl_le_p(md + 0x10, m->src);
            stl_le_p(md + 0x14, 0);
            if (!a6700_cp_peer_put(s, page, A6700_CP_SLOTS +
                                   a6700_cp_off(p->cp_tail_hi), md,
                                   sizeof(md)) ||
                !a6700_cp_peer_put32(s, page, A6700_CP_SLOTS + 4, new_tail)) {
                m->used = false;
                break;
            }
            p->cp_tail_hi = new_tail;
            p->msgs++;
            set_hi = true;
            if (act == A6700_CP_ACT_OPT_A || act == A6700_CP_ACT_OPT_B) {
                bool a = act == A6700_CP_ACT_OPT_A;

                if (a) {
                    s->opt_a_replies++;
                } else {
                    s->opt_b_replies++;
                }
                s->seen_opt = true;
                error_printf("a6700-cp: replied OPT %c (request w0=0x%08x, "
                             "reply qid 0x%08x): message %u bytes {%s} to qid "
                             "0x%08x published (payload pool PA 0x%" PRIx64
                             ", ring tail %u, msgs %u, opt A %u B %u)\n",
                             a ? 'A' : 'B', r.w[0], r.w[1],
                             A6700_CP_OPT_REPLY_LEN,
                             a ? "s16 result 0, u32 +4 = 1, value 0" :
                                 "s16 result 0, byte +4 = 0xc1",
                             m->dst, ppa, new_tail, p->msgs,
                             s->opt_a_replies, s->opt_b_replies);
            } else if (act == A6700_CP_ACT_CAPID_1000 ||
                       act == A6700_CP_ACT_CAPID_0102) {
                bool attach = act == A6700_CP_ACT_CAPID_1000;

                if (attach) {
                    s->capid_replies++;
                }
                s->seen_capid = true;
                error_printf("a6700-cp: replied CAPID (cmd 0x%04x, reply qid "
                             "0x%08x): message %u bytes {u32 +0x00 = 1, u32 "
                             "+0x04 = 0x%04x, u64 +0x08 token 0x%" PRIx64 "%s}"
                             " to qid 0x%08x published (payload pool PA 0x%"
                             PRIx64 ", ring tail %u, msgs %u, capid replies "
                             "%u)\n", r.capid_cmd, r.src,
                             A6700_CP_CAPID_REPLY_LEN, ldl_le_p(m->data + 0x04),
                             ldq_le_p(m->data + 0x08),
                             attach ? " [A] chosen non-zero" :
                                      " (receiver forces 0)",
                             m->dst, ppa, new_tail, p->msgs,
                             s->capid_replies);
            } else if (act == A6700_CP_ACT_CAPIDTBL) {
                s->capidtbl_replies++;
                s->seen_capidtbl = true;
                error_printf("a6700-cp: replied CAPIDTBL (op %u, request len "
                             "%u, reply qid 0x%08x): message %u bytes {u32 "
                             "+0x04 acked 0x%08x [A], rest zero} to qid "
                             "0x%08x published (payload pool PA 0x%" PRIx64
                             ", ring tail %u, msgs %u, capidtbl replies "
                             "%u)\n", r.capidtbl_op, r.len, r.src,
                             A6700_CP_CAPIDTBL_REPLY_LEN, r.capidtbl_acked,
                             m->dst, ppa, new_tail, p->msgs,
                             s->capidtbl_replies);
            } else if (act == A6700_CP_ACT_OSD) {
                s->osd_replies++;
                s->seen_osd = true;
                error_printf("a6700-cp: replied OSD 0x2001 (reply qid "
                             "0x%08x): message %u bytes {zero, u32 +0x08 = "
                             "0x%08x [A] CP handle} to qid 0x%08x published "
                             "(payload pool PA 0x%" PRIx64 ", ring tail %u, "
                             "msgs %u, osd replies %u)\n", r.src,
                             A6700_CP_OSD_REPLY_LEN, A6700_CP_DMM_HANDLE,
                             m->dst, ppa, new_tail, p->msgs, s->osd_replies);
            } else if (act == A6700_CP_ACT_SEQ) {
                s->seq_replies[r.seq_row]++;
                if (r.dst == A6700_CP_ADF_QID) {
                    s->seen_seq_adf = true;
                } else {
                    s->seen_seq_hdmi = true;
                }
                error_printf("a6700-cp: replied SEQ %s (dst 0x%08x, cmd "
                             "0x%04x, reply qid 0x%08x): message %u bytes "
                             "{zero, status +0x08 = 0} to qid 0x%08x published "
                             "(payload pool PA 0x%" PRIx64 ", ring tail %u, "
                             "msgs %u, seq replies %u/%u)\n",
                             a6700_cp_seq_rows[r.seq_row].name, r.dst,
                             r.w[0] >> 16, r.src, m->len, m->dst, ppa,
                             new_tail, p->msgs, s->seq_replies[0],
                             s->seq_replies[1]);
            } else if (act == A6700_CP_ACT_ADF016A) {
                s->adf016a_replies++;
                s->seen_adf016a = true;
                error_printf("a6700-cp: replied ADF 0x016a panelevf device "
                             "info (reply qid 0x%08x): message %u bytes "
                             "{panel %ux%u, evf %ux%u, aspects %u/%u [A] "
                             "published doc values} to qid 0x%08x published "
                             "(payload pool PA 0x%" PRIx64 ", ring tail %u, "
                             "msgs %u, adf-016a replies %u)\n", r.src,
                             (unsigned)A6700_CP_ADF016A_REPLY_LEN,
                             A6700_CP_PANEL_SIZE_X, A6700_CP_PANEL_SIZE_Y,
                             A6700_CP_EVF_SIZE_X, A6700_CP_EVF_SIZE_Y,
                             A6700_CP_PANEL_ASPECT, A6700_CP_EVF_ASPECT,
                             m->dst, ppa, new_tail, p->msgs,
                             s->adf016a_replies);
            } else if (act == A6700_CP_ACT_ADF_ASYNC) {
                s->adf_async_replies++;
                s->seen_adf_async = true;
                error_printf("a6700-cp: replied ADF async 0x1118 completion "
                             "(request cmd 0x0118, reply qid 0x%08x): message "
                             "%u bytes {%04x %04x %04x %04x status +8=%u} to "
                             "qid 0x%08x published (payload pool PA 0x%" PRIx64
                             ", ring tail %u, msgs %u, adf async replies %u)\n",
                             r.src, (unsigned)A6700_CP_ADF_ASYNC_REPLY_LEN,
                             lduw_le_p(m->data + 0x00),
                             lduw_le_p(m->data + 0x02),
                             lduw_le_p(m->data + 0x04),
                             lduw_le_p(m->data + 0x06),
                             ldl_le_p(m->data + 0x08), m->dst, ppa, new_tail,
                             p->msgs, s->adf_async_replies);
            } else if (act == A6700_CP_ACT_ADF_STATUS) {
                const A6700CpAdfStatusRow *st =
                    &a6700_cp_adf_status_rows[r.adf_status_row];

                s->adf_status_replies++;
                s->seen_adf_status = true;
                error_printf("a6700-cp: replied ADF status 0x%04x (reply qid "
                             "0x%08x): message %u bytes {zero, status +8=%u} "
                             "to qid 0x%08x published (payload pool PA 0x%"
                             PRIx64 ", ring tail %u, msgs %u, cp-adf-status "
                             "acks %u/%u/%u/%u/%u/%u/%u replies %u)\n", st->cmd,
                             r.src, (unsigned)A6700_CP_ADF_STATUS_REPLY_LEN,
                             ldl_le_p(m->data + 0x08), m->dst, ppa, new_tail,
                             p->msgs, s->adf_status_acks[0],
                             s->adf_status_acks[1], s->adf_status_acks[2],
                             s->adf_status_acks[3], s->adf_status_acks[4],
                             s->adf_status_acks[5], s->adf_status_acks[6],
                             s->adf_status_replies);
            } else if (act == A6700_CP_ACT_SVC909C) {
                s->svc909c_replies++;
                s->seen_svc909c = true;
                error_printf("a6700-cp: replied svc 0x909C015B cmd 0x0101 "
                             "(reply qid 0x%08x): message %u bytes {zero, "
                             "status +8=%u, echo +0x0c=%u} to qid 0x%08x "
                             "published (payload pool PA 0x%" PRIx64 ", ring "
                             "tail %u, msgs %u, svc 0x909C015B acks %u "
                             "replies %u)\n", r.src,
                             (unsigned)A6700_CP_SVC909C_REPLY_LEN,
                             ldl_le_p(m->data + 0x08), m->data[0x0c], m->dst,
                             ppa, new_tail, p->msgs, s->svc909c_acks,
                             s->svc909c_replies);
            } else if (act == A6700_CP_ACT_SVC909A) {
                s->svc909a_replies++;
                s->seen_svc909a = true;
                error_printf("a6700-cp: replied svc 0x909A015A cmd 0x0109 "
                             "(reply qid 0x%08x): message %u bytes {zero, "
                             "status +8=%u} to qid 0x%08x published (payload "
                             "pool PA 0x%" PRIx64 ", ring tail %u, msgs %u, "
                             "svc 0x909A015A acks %u replies %u)\n", r.src,
                             (unsigned)A6700_CP_SVC909A_REPLY_LEN,
                             ldl_le_p(m->data + 0x08), m->dst, ppa, new_tail,
                             p->msgs, s->svc909a_acks, s->svc909a_replies);
            } else if (act == A6700_CP_ACT_SVC9284) {
                s->svc9284_replies++;
                s->seen_svc9284 = true;
                error_printf("a6700-cp: replied svc 0x92840747 cmd 0x0161 "
                             "(reply qid 0x%08x): message %u bytes {zero, "
                             "status +8=%u} to qid 0x%08x published (payload "
                             "pool PA 0x%" PRIx64 ", ring tail %u, msgs %u, "
                             "svc 0x92840747 acks %u replies %u)\n", r.src,
                             (unsigned)A6700_CP_SVC9284_REPLY_LEN,
                             ldl_le_p(m->data + 0x08), m->dst, ppa, new_tail,
                             p->msgs, s->svc9284_acks, s->svc9284_replies);
            } else if (act == A6700_CP_ACT_SVC0330) {
                s->svc0330_replies++;
                s->seen_svc0330 = true;
                error_printf("a6700-cp: replied svc 0x92840747 cmd 0x0330 "
                             "(reply qid 0x%08x): message %u bytes {status "
                             "+8=%u} to qid 0x%08x published (payload pool PA "
                             "0x%" PRIx64 ", ring tail %u, msgs %u, svc "
                             "0x92840747 cmd 0x0330 acks %u replies %u)\n",
                             r.src, (unsigned)A6700_CP_SVC0330_REPLY_LEN,
                             ldl_le_p(m->data + 0x08), m->dst, ppa, new_tail,
                             p->msgs, s->svc0330_acks, s->svc0330_replies);
            } else if (act == A6700_CP_ACT_SVC033F) {
                s->svc033f_replies++;
                s->seen_svc033f = true;
                error_printf("a6700-cp: replied svc 0x92840747 cmd 0x033f "
                             "(reply qid 0x%08x): message %u bytes {payload "
                             "+0..7 zero, status +8=%u} to qid 0x%08x published "
                             "(payload pool PA 0x%" PRIx64 ", ring tail %u, msgs "
                             "%u, svc 0x92840747 cmd 0x033f acks %u replies "
                             "%u)\n", r.src, (unsigned)A6700_CP_SVC033F_REPLY_LEN,
                             ldl_le_p(m->data + 0x08), m->dst, ppa, new_tail,
                             p->msgs, s->svc033f_acks, s->svc033f_replies);
            } else if (act == A6700_CP_ACT_SVC0165) {
                s->svc0165_replies++;
                error_printf("a6700-cp: replied svc 0x92840747 cmd 0x0165 "
                             "(reply qid 0x%08x): message %u bytes {status "
                             "+8=%u} to qid 0x%08x published (E9418 PROBE "
                             "stand-in; payload pool PA 0x%" PRIx64 ", ring "
                             "tail %u, msgs %u, acks %u replies %u)\n",
                             r.src, (unsigned)A6700_CP_SVC0165_REPLY_LEN,
                             ldl_le_p(m->data + 0x08), m->dst, ppa, new_tail,
                             p->msgs, s->svc0165_acks, s->svc0165_replies);
            } else if (act == A6700_CP_ACT_PROBEZ) {
                unsigned b;

                error_printf("a6700-cp: replied E9426 PROBE dst=0x%08x cmd "
                             "0x%04x (reply qid 0x%08x): message %u bytes "
                             "{status +8=%u} to qid 0x%08x published "
                             "(stand-in, not a verified CP reply; payload pool "
                             "PA 0x%" PRIx64 ", ring tail %u, msgs %u, kind %u "
                             "replies %u) bytes:", r.dst, r.pz_cmd, r.src,
                             m->len, ldl_le_p(m->data + 0x08), m->dst, ppa,
                             new_tail, p->msgs, r.pz_kind,
                             s->probez_n[r.pz_kind]);
                for (b = 0; b < MIN(m->len, 16U); b++) {
                    error_printf(" %02x", m->data[b]);
                }
                error_printf("\n");
            } else if (act == A6700_CP_ACT_UDATE_REQ) {
                s->udate_replies++;
                error_printf("a6700-cp: replied udate cmd 2 LOOKAHEAD stand-in "
                             "(E9454): 44 bytes {status 0, date 2026-12-02 "
                             "12:00:00 [A], tz 0, kind %u} to reply qid 0x%08x "
                             "published (ring tail %u, msgs %u, udate replies "
                             "%u)\n", lduw_le_p(m->data + 0x28), m->dst,
                             new_tail, p->msgs, s->udate_replies);
            } else if (act == A6700_CP_ACT_ZSYNC) {
                unsigned b;

                s->zsync_total++;
                if (r.dst == A6700_CP_DMM_QID &&
                    r.zs_cmd == A6700_CP_DMM_T_ALLOC) {
                    s->zsync_dmm_n++;
                }
                error_printf("a6700-cp: ZSYNC replied fam=%s dst=0x%08x "
                             "cmd=0x%04x len=%u src=0x%08x: message %u bytes "
                             "to qid 0x%08x published (E9429 LOOKAHEAD PROBE "
                             "zero-status stand-in, not a CP reply; ring tail "
                             "%u, msgs %u, zsync replies %u) bytes:",
                             r.zs_fam, r.dst, r.zs_cmd, r.len, r.src, m->len,
                             m->dst, new_tail, p->msgs, s->zsync_total);
                for (b = 0; b < m->len; b++) {
                    error_printf(" %02x", m->data[b]);
                }
                error_printf("\n");
            } else if (act == A6700_CP_ACT_VDFTC) {
                s->vdftc_replies++;
                error_printf("a6700-cp: replied vdf 0x9059000e cmd 0x0205 "
                             "(reply qid 0x%08x): message %u bytes {dataflow "
                             "header, 2001 1205 000c 0001, status +0x20=%u} to "
                             "qid 0x%08x published (payload pool PA 0x%" PRIx64
                             ", ring tail %u, msgs %u, vdf acks %u replies "
                             "%u)\n", r.src,
                             (unsigned)A6700_CP_VDFTC_REPLY_LEN,
                             ldl_le_p(m->data + 0x20), m->dst, ppa, new_tail,
                             p->msgs, s->vdftc_acks, s->vdftc_replies);
            } else if (act == A6700_CP_ACT_SVC9004) {
                s->svc9004_replies++;
                s->seen_svc9004 = true;
                error_printf("a6700-cp: replied svc 0x90040193 pid 0x403d "
                             "(reply qid 0x%08x): message %u bytes {type 1, "
                             "pid 0x403d, echo +4=0x%x, status +8=0x%x} to qid "
                             "0x%08x published (payload pool PA 0x%" PRIx64
                             ", ring tail %u, msgs %u, svc 0x90040193 acks %u "
                             "replies %u)\n", r.src,
                             (unsigned)A6700_CP_SVC9004_REPLY_LEN,
                             ldl_le_p(m->data + 0x04),
                             ldl_le_p(m->data + 0x08), m->dst, ppa, new_tail,
                             p->msgs, s->svc9004_acks, s->svc9004_replies);
            } else if (act == A6700_CP_ACT_DMM) {
                error_printf("a6700-cp: replied DMM alloc #%u (tag 0x%x, "
                             "src 0x%08x): message 0x%x bytes {result 0, "
                             "extent count 1, handle 0x%08x, unit 0x%03x, "
                             "extent PA 0x%" PRIx64 " size 0x%x} to qid "
                             "0x%08x published (payload pool PA 0x%" PRIx64
                             ", ring tail %u, msgs %u, allocs %u)\n",
                             s->dmm_allocs, A6700_CP_DMM_TAG0 + s->dmm_allocs,
                             r.src, A6700_CP_DMM_REPLY_LEN,
                             ldl_le_p(m->data + 0x0c),
                             ldl_le_p(m->data + 0x10),
                             ldq_le_p(m->data + 0x18),
                             ldl_le_p(m->data + 0x20), m->dst, ppa,
                             new_tail, p->msgs, s->dmm_allocs + 1);
                s->dmm_allocs++;
                s->seen_dmm = true;
            } else if (act == A6700_CP_ACT_ICDT) {
                s->icdt_replies++;
                s->seen_icdt = true;
                /*
                 * cp-dmatx=on: remember the exact extent triple this model
                 * just published.  The OSD transfer's destination must match
                 * it byte for byte (E9249 5.2); a second hard-coded address
                 * could drift from the reply.
                 */
                if (s->dmatx) {
                    s->dmatx_ext_addr = ldq_le_p(m->data + 0x18);
                    s->dmatx_ext_size = ldl_le_p(m->data + 0x20);
                    s->dmatx_ext_valid = true;
                }
                error_printf("a6700-cp: replied ICDT resolve (handle 0x%08x, "
                             "reply qid 0x%08x): message 0x%x bytes {type "
                             "0x%04x, result 0, extent count 1, handle echo "
                             "0x%08x, extent PA 0x%" PRIx64 " size 0x%x} to "
                             "qid 0x%08x published (payload pool PA 0x%"
                             PRIx64 ", ring tail %u, msgs %u, icdt replies "
                             "%u)\n", ldl_le_p(m->data + 0x0c), r.src,
                             A6700_CP_DMM_REPLY_LEN, lduw_le_p(m->data),
                             ldl_le_p(m->data + 0x0c),
                             ldq_le_p(m->data + 0x18),
                             ldl_le_p(m->data + 0x20), m->dst, ppa,
                             new_tail, p->msgs, s->icdt_replies);
            } else {
                error_printf("a6700-cp: replied cmd 4: message {4, 0} to qid "
                             "0x%08x published (payload pool PA 0x%" PRIx64
                             ", ring tail %u, msgs %u)\n", m->dst, ppa,
                             new_tail, p->msgs);
            }
        }
        p->cp_head_hi = (head + 1) % A6700_CP_RING_N;
    }

    if (set_lo || set_hi) {
        smp_wmb();      /* descriptors and tails before the flags */
        if (set_lo) {
            a6700_cp_peer_put32(s, page, A6700_CP_LOW_DONE, 1);
        }
        if (set_hi) {
            a6700_cp_peer_put32(s, page, A6700_CP_SLOTS + A6700_CP_LOW_DONE, 1);
        }
        smp_wmb();
        return true;
    }
    return false;
}

static void a6700_cp_peer_tick(A6700CpStub *s, uint64_t now)
{
    bool work = false;
    unsigned ch, mode;

    if (now - s->hb_t >= 5000000000ULL) {
        A6700CpPage *p0 = &s->pg[0];
        char dmm[64], opt[64], capid[64], capidtbl[64], seq[64], osd[64];
        char icdt[64], adf016a[64], adfasync[64], imgset[96], dmatx[96];
        char adfstatus[96], img401c[64], imgq[96];

        /* Virtual-time marker: the guest UART can be silent for minutes. */
        s->hb_t = now;
        dmm[0] = '\0';
        if (s->dmm_reply) {
            snprintf(dmm, sizeof(dmm), " dmm allocs %u trips %u",
                     s->dmm_allocs, s->dmm_trips);
        }
        opt[0] = '\0';
        if (s->opt_reply) {
            snprintf(opt, sizeof(opt), " opt replies A %u B %u trips %u",
                     s->opt_a_replies, s->opt_b_replies, s->opt_trips);
        }
        capid[0] = '\0';
        if (s->capid_reply) {
            snprintf(capid, sizeof(capid), " capid replies %u trips %u",
                     s->capid_replies, s->capid_trips);
        }
        capidtbl[0] = '\0';
        if (s->capidtbl_reply) {
            snprintf(capidtbl, sizeof(capidtbl), " capidtbl replies %u trips %u",
                     s->capidtbl_replies, s->capidtbl_trips);
        }
        seq[0] = '\0';
        if (s->seq_reply) {
            snprintf(seq, sizeof(seq), " seq replies %u/%u trips %u",
                     s->seq_replies[0], s->seq_replies[1], s->seq_trips);
        }
        if (s->front_key) {
            error_printf("a6700-cp: front-key LOOKAHEAD: replies %u trips %u "
                         "word 0x%08x\n", s->front_replies, s->front_trips,
                         s->front_word);
        }
        osd[0] = '\0';
        if (s->osd_reply) {
            snprintf(osd, sizeof(osd), " osd replies %u acks %u trips %u",
                     s->osd_replies, s->osd_acks, s->osd_trips);
        }
        icdt[0] = '\0';
        if (s->icdt_reply) {
            snprintf(icdt, sizeof(icdt), " icdt replies %u trips %u",
                     s->icdt_replies, s->icdt_trips);
        }
        adf016a[0] = '\0';
        if (s->adf016a_reply) {
            snprintf(adf016a, sizeof(adf016a), " adf-016a replies %u trips %u",
                     s->adf016a_replies, s->adf016a_trips);
        }
        dmatx[0] = '\0';
        if (s->dmatx) {
            snprintf(dmatx, sizeof(dmatx), " ctransfers %u bytes 0x%" PRIx64
                     " dmatx trips %u", s->ctransfers, s->ctransfer_bytes,
                     s->dmatx_refused);
        }
        adfasync[0] = '\0';
        if (s->adf_async) {
            snprintf(adfasync, sizeof(adfasync), " adf async replies %u trips "
                     "%u", s->adf_async_replies, s->adf_async_trips);
        }
        imgset[0] = '\0';
        if (s->img_set_ack) {
            snprintf(imgset, sizeof(imgset), " img-set acks %u/%u/%u/%u trips "
                     "%u", s->img_set_acks[0], s->img_set_acks[1],
                     s->img_set_acks[2], s->img_set_acks[3], s->img_set_trips);
            if (a6700_cp_opt.img_set_dispres0) {
                size_t used = strlen(imgset);

                snprintf(imgset + used, sizeof(imgset) - used,
                         " img4 acks %u", a6700_cp_opt.img_set_dispres0_acks);
            }
        }
        img401c[0] = '\0';
        if (s->adf_img401c) {
            snprintf(img401c, sizeof(img401c), " img-401c acks %u",
                     s->img401c_acks);
        }
        imgq[0] = '\0';
        if (s->adf_imgq[0] || s->adf_imgq[1] || s->adf_imgq[2] ||
            s->adf_imgq[3] || s->adf_imgq[4]) {
            snprintf(imgq, sizeof(imgq), " img-queue acks %u/%u/%u/%u/%u",
                     s->imgq_acks[0], s->imgq_acks[1], s->imgq_acks[2],
                     s->imgq_acks[3], s->imgq_acks[4]);
        }
        adfstatus[0] = '\0';
        if (s->adf_status_reply) {
            snprintf(adfstatus, sizeof(adfstatus), " adf-status acks "
                     "%u/%u/%u/%u/%u/%u/%u replies %u trips %u",
                     s->adf_status_acks[0], s->adf_status_acks[1],
                     s->adf_status_acks[2], s->adf_status_acks[3],
                     s->adf_status_acks[4], s->adf_status_acks[5],
                     s->adf_status_acks[6],
                     s->adf_status_replies, s->adf_status_trips);
            if (a6700_cp_opt.adf_st5_freq10) {
                size_t used = strlen(adfstatus);

                snprintf(adfstatus + used, sizeof(adfstatus) - used,
                         " st5b acks %u", a6700_cp_opt.adf_st5_freq10_acks);
            }
        }
        error_printf("a6700-cp: peer heartbeat virtual t=%.1f s: acks %u "
                     "msgs %u absorbed %u refused %u shadow head=%u tail=%u "
                     "bells %u pulls %u%s%s%s%s%s%s%s%s%s%s%s%s%s%s\n", now / 1e9,
                     p0->acks, p0->msgs, p0->absorbed, s->refused,
                     p0->cp_head_hi, ldl_le_p(p0->shadow + A6700_CP_TAIL),
                     s->bells, s->pulls, dmm, opt, capid, capidtbl, seq, osd,
                     icdt, adf016a, adfasync, imgset, img401c, adfstatus,
                     dmatx, imgq);
    }
    a6700_cp_peer_bell_drop(s, now);
    for (ch = 0; ch < 2; ch++) {
        for (mode = 0; mode < 2; mode++) {
            a6700_cp_peer_watch_ap(s, ch, mode);
            work |= a6700_cp_peer_page(s, ch, mode);
        }
    }
    a6700_cp_peer_bell_raise(s, now, work);
}

static void a6700_cp_stub_tick(void *opaque)
{
    A6700CpStub *s = opaque;
    uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t rel = now - s->start_ns;
    unsigned ch, mode;

    /*
     * The module init samples P17.4 once (4.59 s; the first window starts after pcie-if has registered INTID 92)
     * and its INTID 92 handler also runs pcieif_snd_init_done.  Hold the line
     * high over two short windows rather than for one instant: a zero-length
     * level pulse is not observable by either path.
     */
    if (!s->handshake_pulsed) {
        if (rel >= 5050000000ULL && rel < 5250000000ULL) {
            qemu_set_irq(s->p17_4, 1);
        } else if (rel >= 5250000000ULL && rel < 5450000000ULL) {
            qemu_set_irq(s->p17_4, 0);
        } else if (rel >= 6000000000ULL && rel < 6200000000ULL) {
            qemu_set_irq(s->p17_4, 1);
        } else if (rel >= 6200000000ULL) {
            qemu_set_irq(s->p17_4, 0);
            s->handshake_pulsed = true;
            error_printf("a6700-cp: handshake windows done (P17.4 low)\n");
        }
    }

    if (s->peer) {
        a6700_cp_peer_tick(s, now);
    } else {
        if (s->link_peer) {
            /*
             * cp-link: an inbound BELL raised P17.4; drop it once the AP's
             * handlers have cleared both attention flags (same rule as the
             * local peer's doorbell).
             */
            a6700_cp_peer_bell_drop(s, now);
            if ((s->bell_latch || a6700_cp_bell_pulse) && s->bell_pending &&
                s->handshake_pulsed && !s->bell_high &&
                now - s->bell_drop_t >= 1000000ULL) {
                s->bell_pending = false;
                if (a6700_cp_peer_ap_flags(s)) {
                    s->bells_reraised++;
                    error_printf("a6700-cp: doorbell P17.4 re-raised from "
                                 "latch (n %u)\n", s->bells_reraised);
                    a6700_cp_peer_bell_raise(s, now, true);
                } else {
                    s->bells_latch_clear++;
                    error_printf("a6700-cp: latched bell consumed (AP flags "
                                 "clear) (n %u)\n", s->bells_latch_clear);
                }
            }
        }
        for (ch = 0; ch < 2; ch++) {
            for (mode = 0; mode < 2; mode++) {
                a6700_cp_observe(s, ch, mode);
            }
        }
    }
    timer_mod(s->timer, now + (s->handshake_pulsed && !s->bell_high ? 5 : 1) *
              1000000ULL);
}

/*
 * Opt-in PCIe endpoint behind pcie_i (pcie-ep=on).
 *
 * The CP message transport needs one PCI function: pci_ep_cp.ko binds
 * 1556:1100 and its probe calls pcidma_connect(0,1), the only located arming
 * path for channel 0 (pciedma-contract.md §2/§8). That probe is
 * pci_enable_device + pcidma_connect, with no ioremap, and the module's id
 * table masks class and subsystem ids (pci_ep_cp.ko .rodata: 1556, 1100,
 * 0xffffffff, 0xffffffff), so no BAR and no capability beyond the id is used.
 *
 * Two windows, transplanted from the a7c/a7m3 machines
 * (artifacts/a6700-boot/analysis/a7c-pcie-port-reuse.md §3):
 *
 *  - 0xF7000000: DBI/ctrl storage, byte-merge A6700Regs like the rest of the
 *    machine. The guest hand-over writes vendor/device 0x104d:0x911d, class
 *    0x0604, bus numbers 0/1/0xff, command 0x107 and all eight iATU viewports
 *    itself (run-gpio-1/unimp.log:12871-12981); with storage those words read
 *    back, and the CTRL_2 read-back at +0x908 that produces
 *    "outbound iATU is not being enabled" (run-applog-13/uart0.log:189)
 *    returns the enable bit the guest wrote. Only words the guest never writes
 *    are preloaded, below. One word is not plain storage: +0x104 is the
 *    write-1-to-clear error status that dw_plat_pcie_err_clr/err_stat use to
 *    fail a config access (see a6700_regs_write).
 *  - 0xDFFC0000: config window, one static type-0 endpoint at 0000:01:00.0
 *    with no BAR. Its type-0 header is followed by one PCIe capability at
 *    0x40 (E9259); words the model does not decode read 0 and are logged.
 *  - 0xF11E0000: the PHY page. It reports link up (the bit
 *    dw_pcie_valid_config needs before it allows access below the root bus),
 *    the LTSSM state at +0x20268 derived from the guest's own PERST release
 *    and LTSSM-enable writes, and the ASPM control dword at +0x20264 (base
 *    +0x264) the ASPM daemon sets bit 5 on before its L0 wait (E9259; the
 *    offset is corrected to the driver's RMW by E9285).
 *
 * No INTA line and no hot-plug slot: enumeration and the probe need no
 * interrupt, and the completion path is the DMA engine's INTID 198.
 */
#define A6700_PCIE_I_DBI_BASE    0xF7000000ULL  /* DT pcie_i ctrlreg [O] */
#define A6700_PCIE_I_DBI_SIZE    0x1000        /* observed registers end at +0x92C [O] */
#define A6700_PCIE_I_CFG_BASE    0xDFFC0000ULL   /* DT pcie_i "config" [O] */
#define A6700_PCIE_I_CFG_SIZE    0x00020000     /* DT size, cfg0 + cfg1 halves [O] */
#define A6700_PCIE_I_CFG_HALF    0x00010000     /* cfg1_base = cfg0_base + half [O] */
/* iATU outbound window, region 1, as dw_pcie_prog_outbound_atu writes it [O]. */
#define A6700_PCIE_I_ATU_VIEWPORT 0x900   /* [O] 0x5fd4: region index */
#define A6700_PCIE_I_ATU_TYPE     0x904   /* [O] 0x606c: 4 = cfg0, 5 = cfg1 */
#define A6700_PCIE_I_ATU_ENABLE   0x908   /* [O] 0x6084: bit 31 enables */
#define A6700_PCIE_I_ATU_BASE_LO  0x90C   /* [O] 0x5fec: cfgX_base low */
#define A6700_PCIE_I_ATU_BASE_HI  0x910   /* [O] 0x6004: cfgX_base high */
#define A6700_PCIE_I_ATU_TARGET   0x918   /* [O] 0x603c: bus<<24|dev<<19|fn<<16 */
#define A6700_PCIE_I_ATU_TARGET_HI 0x91C  /* [O] 0x6050: upper target */
#define A6700_PCIE_I_DBI_LINKUP  0x72C    /* [O] dw_pcie_link_up fallback word */

/*
 * Endpoint config space, dwords 0x00..0x3F plus one PCIe capability at 0x40
 * (pciedma-contract.md §8, a7c-pcie-port-reuse.md §3 item 4). [O]
 * vendor/device from pci_ep_cp.ko's id table and .rodata. [U] the class word:
 * the a7c report has no value, the id table masks class and the probe never
 * reads the field, so it stays 0 instead of a fabricated class.
 *
 * E9259: the earlier table put a PCIe-cap dword at 0x34. A type-0 header's
 * 0x34 is the capability-list pointer byte, so 0x00020010 made the chain
 * start at 0x10, which is BAR0 (0): pci_find_capability found no PCIe
 * capability and dev->pcie_cap stayed 0. aspmctl_connect then wrote the link
 * control at config 0x10 instead of cap+0x10, and the endpoint had no link
 * capability/status at all. The capability now lives at 0x40 (the first
 * dword after the header) and 0x34 points to it.
 *
 * The PCIe capability fields the guest contract needs are decoded in E9259:
 * read_link_speed (vmlinux 0xffffff800839d080) reads LNKSTA (cap+0x12);
 * aspmd writes LNKCTL (cap+0x10) with the RC value; change_link_speed
 * (0xffffff800839d108) writes LNKCTL2 (cap+0x30) target speed and LNKCTL
 * bit 5. Values below are [I] from the RC's own link cap/status
 * (0x00100011 / 0x2011: 2.5 GT/s x1, DLL active); ASPM support is not
 * claimed because no local source shows the endpoint's ASPM bits.
 */
static const uint32_t a6700_pcie_ep_cfg[16] = {
    0x11001556,     /* 0x00 vendor 0x1556, device 0x1100 [O pci_ep_cp.ko] */
    0x00100000,     /* 0x04 command 0, status: capabilities list [O report] */
    0x00000000,     /* 0x08 class code/revision [U] */
    0x00000000,     /* 0x0C header type 0x00 (type-0 endpoint), BIST 0 */
    0x00000000,     /* 0x10 BAR0  \                                    */
    0x00000000,     /* 0x14 BAR1   | no BAR is claimed: the probe never   */
    0x00000000,     /* 0x18 BAR2   | ioremaps one and pci_enable_resources  */
    0x00000000,     /* 0x1C BAR3   | then has nothing to enable           */
    0x00000000,     /* 0x20 BAR4   |                                       */
    0x00000000,     /* 0x24 BAR5  /                                       */
    0x00000000,     /* 0x28 cardbus CIS pointer */
    0x00000000,     /* 0x2C subsystem vendor/device ids [O masked by the id table] */
    0x00000000,     /* 0x30 expansion ROM base */
    0x00000040,     /* 0x34 capability-list pointer -> PCIe cap at 0x40 */
    0x00000000,     /* 0x38 reserved */
    0x00000100,     /* 0x3C INTA: interrupt line 0, pin 1 [O report item 4] */
};

/*
 * PHY state the ASPM/PCIe driver decodes (E9259).
 *
 * The PHY block is DT "phy_reg" 0xF11C0000+0x40000; the model owns
 * 0xF11C0000+0x20000 .. +0x23FFF, which covers every register below.
 *
 *  +0x201B8 bit 1  link up, read by dw_plat_pcie_linkup [O]
 *  +0x201AC        LTSSM/PHY control; bit 2 is the generic LTSSM enable that
 *                  dw_pcie_set_LTSSM_en writes [O]. This DT has num-lanes=4,
 *                  so dw_plat_pcie_host_init skips that call; the word is a
 *                  gate only if the guest has written it.
 *  +0x20380 bit 0  PERST: dw_pcie_set_PERST(pci, 0) releases reset by
 *                  setting the bit [O]
 *  +0x20268 [20:15] LTSSM state; dw_pcie_lanes_dynamic_change requires
 *                  0x11 (L0) and aspmd's is_l0 accepts 0x11/0x12 [O]
 *  +0x20264 bit 5  ASPM control the ASPM daemon sets bit 5 on before its L0
 *                  wait and clears after it (E9285: aspmd RMW at kernel VA
 *                  0xffffff80083232d0; the earlier +0x2268 was a model error).
 *                  The timeout dump prints +0x20268, not this word, three
 *                  times [O for the accesses, I for the meaning]
 *
 * L0 is therefore derived from the guest's own link state, not hardcoded:
 * the guest's link-up check (dw_plat_pcie_linkup reads PHY+0x201B8 bit 1,
 * vmlinux 0xffffff80082c9330) must have sampled a trained link, and an
 * explicitly written PERST assert or LTSSM-enable clear drops it again.  On
 * this body (DT num-lanes = 4) dw_plat_pcie_host_init does not call
 * dw_pcie_set_LTSSM_en, and the observed guest does not write PERST at all,
 * so the link-up sample is the training-complete event that exists; both
 * other gates stay active if a guest ever writes them.
 */
typedef struct A6700PciePhy {
    uint32_t perst;              /* +0x20380 storage */
    uint32_t ltssm_ctrl;         /* +0x201AC storage */
    uint32_t aspm_ctrl;          /* +0x20264 storage (base +0x264, E9285) */
    bool perst_written;
    bool ltssm_ctrl_written;
    bool linkup_seen;            /* guest reached the endpoint behind the link */
    bool l0;
    bool l0_read_logged;
    bool aspm_read_logged;
    unsigned perst_logged;
    unsigned ltssm_logged;
    unsigned unknown_reads;
    unsigned unknown_writes;
} A6700PciePhy;

static bool a6700_pcie_phy_l0(A6700PciePhy *s)
{
    /*
     * The only training-complete event this body produces is the guest's
     * first access to the endpoint behind the link (see a6700_pcie_cfg_read).
     * The PERST and LTSSM-enable words are decoded, stored and logged, but
     * the measured hand-over leaves the generic LTSSM-enable bit clear while
     * the link is up (PERST alone would pass), so neither is used as a hard
     * gate; they remain visible in the transition log.
     */
    return s->linkup_seen;
}

static void a6700_pcie_phy_update(A6700PciePhy *s)
{
    bool l0 = a6700_pcie_phy_l0(s);

    if (l0 != s->l0) {
        s->l0 = l0;
        error_printf("a6700-pcie-phy: LTSSM -> %s (link-up %s, PERST%s, "
                     "LTSSM enable%s)\n",
                     l0 ? "L0 (0x11)" : "down (0x00)",
                     s->linkup_seen ? "sampled" : "not sampled",
                     !s->perst_written ? " never written" :
                     (s->perst & BIT(0)) ? " released" : " asserted",
                     !s->ltssm_ctrl_written ? " never written" :
                     (s->ltssm_ctrl & BIT(2)) ? " set" : " clear");
    }
}

/*
 * dw_pcie_link_up (vmlinux 0xffffff80082c6768) prefers pci->ops->link_up and
 * otherwise reads DBI+0x72C, returning true when (val & 0x20000010) == 0x10.
 * On this body the Sony link_up callback is not installed (the guest never
 * reads PHY+0x201B8), so this dword is the guest's own training-complete
 * sample.  A four-byte overlay keeps the pre-existing read value and turns
 * the read into the L0 latch; the guest never writes the word.
 */
static uint64_t a6700_pcie_linkup_read(void *opaque, hwaddr off, unsigned size)
{
    A6700PciePhy *s = opaque;
    uint32_t v = 0x10;      /* PHY debug R1 bit 4: link up [O] */

    if (!s->linkup_seen) {
        s->linkup_seen = true;
        a6700_pcie_phy_update(s);
    }
    return (v >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
}

static void a6700_pcie_linkup_write(void *opaque, hwaddr off, uint64_t val,
                                    unsigned size)
{
    /* The link-up debug word is read-only; the guest never writes it. */
}

static const MemoryRegionOps a6700_pcie_linkup_ops = {
    .read = a6700_pcie_linkup_read,
    .write = a6700_pcie_linkup_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

typedef struct A6700PcieEp {
    MemoryRegion mr;
    A6700Regs *dbi;     /* DBI storage, for the iATU window shadow */
    A6700PciePhy *phy;  /* the one link this endpoint lives on */
    bool link_gen3;     /* opt-in pcie-link-gen3: LNKCAP max 8 GT/s, LNKSTA CLS mirrors dbi */
    uint32_t unowned;   /* config accesses that are not 0000:01:00.0 */
    uint32_t unimpl_reads;
    uint32_t unimpl_writes;
    uint16_t dev_ctl;    /* 0x48 low half, RW */
    uint16_t dev_status; /* 0x48 high half, RW1C bits 0..3 */
    uint16_t lnk_ctl;    /* 0x50 low half, RW bits 0..11 */
    uint16_t dev_ctl2;   /* 0x64 low half, RW */
    uint16_t lnk_ctl2;   /* 0x6C low half, RW (target link speed) */
    bool lnk_ctl_logged;
} A6700PcieEp;

/*
 * LNKSTA as the endpoint reports it. The link is either trained (L0) or in
 * training; there is no third state this model can observe. 0x2011 is
 * CLS=1 (2.5 GT/s), NLW=1 (x1), DLL active, matching the RC's
 * 0x00100011/0x2011 [I]. 0x0800 is link-training with no negotiated
 * speed/width and DLL inactive, the reading before the guest's PERST release.
 * read_link_speed rejects CLS 0 (val=0 cls=0 is the guest's current error), so
 * the trained value is the one that decodes to a known speed.
 * Opt-in pcie-link-gen3: the endpoint shares the RC's link, so CLS is the
 * RC's LNKSTA CLS (DBI 0x82 bits 3:0) instead of 1 [A].
 */
static uint16_t a6700_pcie_ep_lnksta(A6700PcieEp *s)
{
    uint16_t cls = 1;

    if (s->link_gen3 && s->dbi) {
        cls = (s->dbi->r[0x80 / 4] >> 16) & 0xF;
    }
    return (s->phy && !s->phy->l0) ? 0x0800 : (0x2010 | cls);
}

static uint32_t a6700_pcie_ep_cap_read(A6700PcieEp *s, hwaddr reg)
{
    switch (reg) {
    case 0x40:  /* PCIe capabilities: id 0x10, next 0, version 2, endpoint */
        return 0x00020010;
    case 0x44:  /* device capabilities: none claimed [U] */
        return 0;
    case 0x48:  /* device status (W1C) / device control (RW) */
        return ((uint32_t)s->dev_status << 16) | s->dev_ctl;
    case 0x4C:  /* link capabilities: 2.5 GT/s x1, no ASPM support [I]; */
                /* opt-in pcie-link-gen3 advertises 8 GT/s max [A] */
        return s->link_gen3 ? 0x00000013 : 0x00000011;
    case 0x50:  /* link status (RO) / link control (RW) */
        return ((uint32_t)a6700_pcie_ep_lnksta(s) << 16) | s->lnk_ctl;
    case 0x54:  /* slot capabilities: endpoints have none */
        return 0;
    case 0x58:  /* slot status / slot control */
        return 0;
    case 0x5C:  /* root control / root status */
        return 0;
    case 0x60:  /* device capabilities 2 */
        return 0;
    case 0x64:  /* device status 2 (RO) / device control 2 (RW) */
        return s->dev_ctl2;
    case 0x68:  /* link capabilities 2 */
        return 0;
    case 0x6C:  /* link status 2 (RO) / link control 2 (RW) */
        return s->lnk_ctl2;
    }
    return 0;
}

/*
 * Does the config window address 0000:01:00.0?
 *
 * [O] The guest's config accesses are not ECAM. dw_pcie_rd_conf
 * (vmlinux 0xffffff80082c76a8) and dw_pcie_wr_conf (0xffffff80082c7518) put
 * the bus in the iATU target instead of the CPU address, so the only window
 * offset is `where`:
 *
 *  0x76e8  bl   dw_pcie_valid_device.isra.2   link-up gate, dev 0 only
 *  0x7724  b.eq bus->number == pci->root_bus_nr -> dw_pcie_rd_own_conf
 *                                             (DBI, never this window)
 *  0x7730  bl   dw_plat_check_prsnt           0 -> 0xffffffff, no access
 *  0x7784  ubfiz w21, w21, #19, #5            dev  = (devfn >> 3) & 0x1f
 *  0x778c  ubfiz w4, w22, #16, #3             fn   = devfn & 7
 *  0x779c  orr  w4, w4, w0, lsl #24           bus  = bus->number
 *  0x77b8  and  x4, x4, #0xffff0000           target = bus<<24|dev<<19|fn<<16
 *  0x7858  (parent == root bus) type 4, cpu_addr = cfg0_base, size = cfg0_size
 *  0x77a8  (deeper bus)         type 5, cpu_addr = cfg1_base, size = cfg1_size
 *  0x77c4  bl   dw_pcie_prog_outbound_atu     index = 1
 *  0x77d0  add  x0, x19, w24, sxtw            read  = cfgX_va + where
 *  0x77dc  bl   dw_pcie_read                  size = the access size
 *
 * dw_pcie_prog_outbound_atu (0xffffff80082c5f78) writes the DBI ATU window
 * around the viewport register, exactly as A6700Regs stores it:
 *  0x5fd4         0x900 <- index 1 (outbound)       [VIEWPORT]
 *  0x5fec         0x90C <- lower_32(cpu_addr)       [LOWER_BASE]
 *  0x6004         0x910 <- upper_32(cpu_addr)       [UPPER_BASE]
 *  0x6020         0x914 <- cpu_addr + size - 1      [LIMIT]
 *  0x603c         0x918 <- lower_32(pci_addr)       [LOWER_TARGET]
 *  0x6050         0x91C <- upper_32(pci_addr)       [UPPER_TARGET]
 *  0x606c         0x904 <- type 4 (cfg0) / 5 (cfg1) [CR1]
 *  0x6084         0x908 <- 0x80000000               [CR2, enable]
 *  0x608c..0x60b4 5x read of 0x908, bit 31 = accepted
 * The other ATU block (0x60e0: 0x300000 + index*0x200) is only used when
 * pci->iatu_unroll_enabled is set, which dw_pcie_setup_rc derives from
 * DBI+0x900 reading 0xffffffff (0x8570-0x8580); the storage here reads 0,
 * so the DBI window above is what the guest programs.
 *
 * dw_pcie_host_init splits the DT "config" reg (0xDFFC0000+0x20000) in half:
 * cfg0_base 0xDFFC0000 and cfg1_base 0xDFFD0000 (0x7ad0-0x7b20).
 *
 * So a window access belongs to 0000:01:00.0 only while the ATU really holds
 * an outbound cfg transfer for bus 1, dev 0, fn 0 through the matching half.
 * Anything else, including a stale region-0 MEM window, keeps reading 0.
 */
static bool a6700_pcie_ep_owns(A6700PcieEp *s, hwaddr off)
{
    uint32_t viewport, type, ctrl2, base_lo, base_hi, tgt_lo, tgt_hi;
    hwaddr where;

    if (!s->dbi) {
        return false;
    }
    viewport = a6700_regs_word(s->dbi, A6700_PCIE_I_ATU_VIEWPORT);
    type     = a6700_regs_word(s->dbi, A6700_PCIE_I_ATU_TYPE);
    ctrl2    = a6700_regs_word(s->dbi, A6700_PCIE_I_ATU_ENABLE);
    base_lo  = a6700_regs_word(s->dbi, A6700_PCIE_I_ATU_BASE_LO);
    base_hi  = a6700_regs_word(s->dbi, A6700_PCIE_I_ATU_BASE_HI);
    tgt_lo   = a6700_regs_word(s->dbi, A6700_PCIE_I_ATU_TARGET);
    tgt_hi   = a6700_regs_word(s->dbi, A6700_PCIE_I_ATU_TARGET_HI);

    /* [O] 0x900 = PCIE_ATU_REGION_OUTBOUND | 1, 0x908 bit 31 = enabled. */
    if (viewport != 1 || !(ctrl2 & BIT(31))) {
        return false;
    }
    /* [O] 0x918 = bus<<24 | dev<<19 | fn<<16 must name bus 1, dev 0, fn 0. */
    if (tgt_lo != 0x01000000 || tgt_hi != 0) {
        return false;
    }
    /* [O] type 4 pairs with cfg0_base, type 5 with cfg1_base. */
    if (type == 4) {
        if (base_lo != (uint32_t)A6700_PCIE_I_CFG_BASE || base_hi != 0) {
            return false;
        }
        where = off;
    } else if (type == 5) {
        if (base_lo != (uint32_t)(A6700_PCIE_I_CFG_BASE +
                                  A6700_PCIE_I_CFG_HALF) || base_hi != 0) {
            return false;
        }
        if (off < A6700_PCIE_I_CFG_HALF) {
            return false;
        }
        where = off - A6700_PCIE_I_CFG_HALF;
    } else {
        return false;
    }
    /* [O] `where` is the 0..0xFFF config dword offset inside one function. */
    return where < 0x1000;
}

static uint64_t a6700_pcie_cfg_read(void *opaque, hwaddr off, unsigned size)
{
    A6700PcieEp *s = opaque;
    hwaddr reg = off & 0xFFF;
    uint32_t v = 0;

    if (a6700_pcie_ep_owns(s, off)) {
        /*
         * The first owned config access is the guest's own proof that the
         * link is trained: it reaches a device behind 0000:01:00.0.  On this
         * kernel a dev-0 scan is not gated by dw_pcie_link_up (vmlinux
         * 0xffffff80082c74b0 returns valid for dev 0), and the guest never
         * samples PHY+0x201B8 or DBI+0x72C, so this is the training-complete
         * event the model can observe.  LTSSM becomes L0 here, not at reset.
         */
        if (s->phy && !s->phy->linkup_seen) {
            s->phy->linkup_seen = true;
            a6700_pcie_phy_update(s->phy);
        }
        if (reg < 0x40) {
            v = a6700_pcie_ep_cfg[reg >> 2];
        } else if (reg < 0x70) {
            v = a6700_pcie_ep_cap_read(s, reg & ~3ULL);
        } else {
            /*
             * Fail closed: a config dword the model does not decode reads 0
             * and is logged once (then every 1000th), so a driver poking an
             * undecoded register cannot hide behind a silent zero.
             */
            s->unimpl_reads++;
            if (s->unimpl_reads == 1 || s->unimpl_reads % 1000 == 0) {
                error_printf("a6700-pcie-ep: undecoded config read +0x%x "
                             "(count %u); reads 0\n",
                             (unsigned)reg, s->unimpl_reads);
            }
        }
    } else {
        /*
         * [O] Fail closed and stay visible: log the first access that the ATU
         * does not attribute to 0000:01:00.0, then every 1000th, so a scan
         * that keeps probing empty slots cannot hide behind one line.
         */
        s->unowned++;
        if (s->unowned == 1 || s->unowned % 1000 == 0) {
            error_printf("a6700-pcie-ep: config read +0x%x is no modelled "
                         "device (count %u); reads 0\n",
                         (unsigned)off, s->unowned);
        }
    }
    return (v >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
}

static void a6700_pcie_cfg_write(void *opaque, hwaddr off, uint64_t val,
                                 unsigned size)
{
    A6700PcieEp *s = opaque;
    hwaddr reg = off & 0xFFF;

    if (!a6700_pcie_ep_owns(s, off)) {
        s->unowned++;
        if (s->unowned == 1 || s->unowned % 1000 == 0) {
            error_printf("a6700-pcie-ep: config write +0x%x is no modelled "
                         "device (count %u); ignored\n",
                         (unsigned)off, s->unowned);
        }
        return;
    }
    if (reg < 0x40) {
        /* Header/BAR words are read-only: no BAR is claimed. */
        return;
    }
    if (reg < 0x70) {
        uint32_t old = a6700_pcie_ep_cap_read(s, reg & ~3ULL);
        unsigned shift = (off & 3) * 8;
        uint32_t mask = MAKE_64BIT_MASK(0, size * 8) << shift;
        uint32_t nv = (old & ~mask) | (((uint32_t)val << shift) & mask);

        switch (reg & ~3ULL) {
        case 0x48:
            /* Device control RW; device status bits 0..3 are RW1C, rest RO. */
            s->dev_ctl = nv & 0xFFFF;
            s->dev_status &= ~((nv >> 16) & 0xF);
            break;
        case 0x50:
            /*
             * Link control: bits 0..11 RW, bits 15:12 reserved. Bit 5
             * (retrain) is a command, not state: it clears itself.
             */
            s->lnk_ctl = (nv & 0x0FFF) & ~BIT(5);
            if (!s->lnk_ctl_logged) {
                s->lnk_ctl_logged = true;
                error_printf("a6700-pcie-ep: LNKCTL <- 0x%04x (ASPM L0s %u, "
                             "L1 %u)\n", s->lnk_ctl,
                             s->lnk_ctl & BIT(0) ? 1 : 0,
                             s->lnk_ctl & BIT(1) ? 1 : 0);
            }
            break;
        case 0x64:
            /* Device control 2 RW; device status 2 RO. */
            s->dev_ctl2 = nv & 0xFFFF;
            break;
        case 0x6C:
            /*
             * Link control 2 RW. Target link speed (bits 3:0) is stored; the
             * link does not change speed, so a caller asking for more than
             * 2.5 GT/s times out visibly in pcie_set_link instead of getting
             * a fabricated faster link.
             */
            s->lnk_ctl2 = nv & 0xFFFF;
            break;
        default:
            s->unimpl_writes++;
            if (s->unimpl_writes == 1 || s->unimpl_writes % 1000 == 0) {
                error_printf("a6700-pcie-ep: undecoded config write +0x%x <- "
                             "0x%x (count %u); ignored\n",
                             (unsigned)(reg & ~3ULL), nv, s->unimpl_writes);
            }
            break;
        }
        return;
    }
    s->unimpl_writes++;
    if (s->unimpl_writes == 1 || s->unimpl_writes % 1000 == 0) {
        error_printf("a6700-pcie-ep: undecoded config write +0x%x <- 0x%x "
                     "(count %u); ignored\n", (unsigned)reg,
                     (unsigned)val, s->unimpl_writes);
    }
}

static const MemoryRegionOps a6700_pcie_cfg_ops = {
    .read = a6700_pcie_cfg_read,
    .write = a6700_pcie_cfg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/*
 * The PCIe PHY page behind the driver's link-up callback. Sony's
 * dw_plat_pcie_linkup reads PHY+0x201B8 and returns bit 1
 * (vmlinux 0xffffff80082c9330: readl through the PHY base at pci+0x160, then
 * ubfx #1). dw_pcie_valid_config refuses every bus other than the root bus
 * while dw_pcie_link_up is false (vmlinux 0xffffff80082c74b0), so without this
 * bit the endpoint on bus 1 can never be read.
 *
 * E9259 extends the page from 0x1000 to 0x4000 bytes so the ASPM/L0 registers
 * at PHY+0x20264 and +0x20268 are inside it. Only the decoded words below
 * exist; every other offset still reads 0 and drops writes, and both are
 * logged once (then every 1000th) so an undecoded access stays visible.
 */
#define A6700_PCIE_I_PHY_BASE    0xF11E0000ULL  /* PHY 0xF11C0000 + 0x20000 [O] */
#define A6700_PCIE_I_PHY_SIZE    0x4000        /* covers +0x20264 and +0x20268 */
#define A6700_PCIE_I_PHY_LTSSM_EN 0x1AC        /* +0x201AC, bit 2 enable [O] */
#define A6700_PCIE_I_PHY_LINKUP  0x1B8         /* +0x201B8, bit 1 = link up [O] */
#define A6700_PCIE_I_PHY_LTSSM   0x268         /* +0x20268, [20:15] state [O] */
#define A6700_PCIE_I_PHY_PERST   0x380         /* +0x20380, bit 0 released [O] */
/* +0x20264 bit 5: aspmd sets it before the L0 wait, clears it after [O E9285] */
#define A6700_PCIE_I_PHY_ASPM    0x264
#define A6700_PCIE_LTSSM_L0      0x11u         /* [O] dw_pcie_lanes_dynamic_change */

static uint32_t a6700_pcie_phy_word(A6700PciePhy *s, hwaddr reg)
{
    switch (reg) {
    case A6700_PCIE_I_PHY_LTSSM_EN:
        return s->ltssm_ctrl;
    case A6700_PCIE_I_PHY_LINKUP:
        if (!s->linkup_seen) {
            s->linkup_seen = true;
            a6700_pcie_phy_update(s);
        }
        return BIT(1);
    case A6700_PCIE_I_PHY_LTSSM:
        if (!s->l0_read_logged) {
            s->l0_read_logged = true;
            error_printf("a6700-pcie-phy: LTSSM read -> 0x%02x (%s)\n",
                         s->l0 ? A6700_PCIE_LTSSM_L0 : 0u,
                         s->l0 ? "L0" : "down");
        }
        return s->l0 ? (A6700_PCIE_LTSSM_L0 << 15) : 0;
    case A6700_PCIE_I_PHY_PERST:
        return s->perst;
    case A6700_PCIE_I_PHY_ASPM:
        if (!s->aspm_read_logged) {
            s->aspm_read_logged = true;
            error_printf("a6700-pcie-phy: ASPM +0x%x read -> 0x%08x\n",
                         A6700_PCIE_I_PHY_ASPM, s->aspm_ctrl);
        }
        return s->aspm_ctrl;
    }
    return 0;
}

static uint64_t a6700_pcie_phy_read(void *opaque, hwaddr off, unsigned size)
{
    A6700PciePhy *s = opaque;
    hwaddr reg = off & ~3ULL;
    uint32_t v;

    if (reg != A6700_PCIE_I_PHY_LTSSM_EN &&
        reg != A6700_PCIE_I_PHY_LINKUP &&
        reg != A6700_PCIE_I_PHY_LTSSM &&
        reg != A6700_PCIE_I_PHY_PERST &&
        reg != A6700_PCIE_I_PHY_ASPM) {
        s->unknown_reads++;
        if (s->unknown_reads == 1 || s->unknown_reads % 1000 == 0) {
            error_printf("a6700-pcie-phy: undecoded read +0x%x (count %u); "
                         "reads 0\n", (unsigned)reg, s->unknown_reads);
        }
        return 0;
    }
    v = a6700_pcie_phy_word(s, reg);
    return (v >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
}

static void a6700_pcie_phy_write(void *opaque, hwaddr off, uint64_t val,
                                 unsigned size)
{
    A6700PciePhy *s = opaque;
    hwaddr reg = off & ~3ULL;
    unsigned shift = (off & 3) * 8;
    uint32_t mask = MAKE_64BIT_MASK(0, size * 8) << shift;
    uint32_t v = ((uint32_t)val << shift) & mask;

    switch (reg) {
    case A6700_PCIE_I_PHY_LTSSM_EN:
        s->ltssm_ctrl = (s->ltssm_ctrl & ~mask) | v;
        s->ltssm_ctrl_written = true;
        if (s->ltssm_logged < 8) {
            s->ltssm_logged++;
            error_printf("a6700-pcie-phy: LTSSM enable <- 0x%08x (write %u)\n",
                         s->ltssm_ctrl, s->ltssm_logged);
        }
        a6700_pcie_phy_update(s);
        break;
    case A6700_PCIE_I_PHY_PERST:
        s->perst = (s->perst & ~mask) | v;
        s->perst_written = true;
        if (s->perst_logged < 8) {
            s->perst_logged++;
            error_printf("a6700-pcie-phy: PERST <- 0x%08x (write %u)%s\n",
                         s->perst, s->perst_logged,
                         s->perst & BIT(0) ? " released" : " asserted");
        }
        a6700_pcie_phy_update(s);
        break;
    case A6700_PCIE_I_PHY_ASPM:
        s->aspm_ctrl = (s->aspm_ctrl & ~mask) | v;
        break;
    case A6700_PCIE_I_PHY_LINKUP:
    case A6700_PCIE_I_PHY_LTSSM:
        error_printf("a6700-pcie-phy: write to read-only +0x%x ignored\n",
                     (unsigned)reg);
        break;
    default:
        s->unknown_writes++;
        if (s->unknown_writes == 1 || s->unknown_writes % 1000 == 0) {
            error_printf("a6700-pcie-phy: undecoded write +0x%x <- 0x%x "
                         "(count %u); dropped\n", (unsigned)reg,
                         (unsigned)v, s->unknown_writes);
        }
        break;
    }
}

static const MemoryRegionOps a6700_pcie_phy_ops = {
    .read = a6700_pcie_phy_read,
    .write = a6700_pcie_phy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void a6700_create_pcie_ep(MemoryRegion *sysmem, bool rtsta_w1c,
                                 bool link_gen3)
{
    A6700PcieEp *s = g_new0(A6700PcieEp, 1);
    A6700PciePhy *phy = g_new0(A6700PciePhy, 1);
    A6700Regs *dbi = a6700_create_regs(sysmem, "a6700-pcie-i-dbi",
                                       A6700_PCIE_I_DBI_BASE,
                                       A6700_PCIE_I_DBI_SIZE, false);

    dbi->pcie_rtsta_w1c = rtsta_w1c;   /* opt-in, default off */
    dbi->pcie_link_gen3 = link_gen3;   /* opt-in, default off */
    s->link_gen3 = link_gen3;

    /*
     * Preload only what the guest never writes. The guest itself writes
     * vendor/device, class, revision, bus numbers, command and the iATU
     * viewports through this window (a7c-pcie-port-reuse.md §2), so those
     * words keep their storage semantics. The status half at 0x06 is not
     * writable (a6700_regs_write keeps its capability-list bit).
     */
    dbi->r[0x04 / 4] = 0x00100000;      /* status: capabilities list [O] */
    dbi->r[0x0C / 4] = 0x00010000;      /* header type 1: PCI-PCI bridge [O a7c:1412] */
    dbi->r[0x34 / 4] = 0x70;            /* capabilities pointer [O a7c:1413] */
    dbi->r[0x70 / 4] = 0x01420010;      /* PCIe cap v2, root port [O a7c:1423] */
    dbi->r[0x74 / 4] = 0x00008000;      /* device cap: role-based err report [O a7c:1434] */
    /* link cap: 2.5 GT/s x1, DLL report [O a7c:1435]; pcie-link-gen3 max 8 GT/s [A] */
    dbi->r[0x7C / 4] = link_gen3 ? 0x00100013 : 0x00100011;
    dbi->r[0x80 / 4] = 0x20110000;      /* link status: x1 2.5 GT/s, DLL active [O a7c:1436] */
    /*
     * Link-up gates bus-1 config: dw_pcie_valid_config refuses every bus other
     * than the root bus while the link is down (vmlinux 0xffffff80082c74b0 ->
     * dw_pcie_link_up). The a7c machines force the equivalent bit on read
     * (sony_a7c.c:1548). Here the word is served by a four-byte overlay
     * (a6700_pcie_linkup_read) so the read both reports link up and latches
     * the guest's training-complete sample for the LTSSM state (E9259).
     */
    s->dbi = dbi;
    s->phy = phy;
    {
        /* P4 snapshot state (E9396); the DBI words are in the regs blob */
        A6700SnapBlob *b = a6700_snap_register("a6700-pcie-ep", 0, s, sizeof(*s));

        a6700_snap_keep(b, A6700_SNAP_FIELD(A6700PcieEp, mr));
        a6700_snap_keep(b, A6700_SNAP_FIELD(A6700PcieEp, dbi));
        a6700_snap_keep(b, A6700_SNAP_FIELD(A6700PcieEp, phy));
        a6700_snap_register("a6700-pcie-phy", 0, phy, sizeof(*phy));
    }
    {
        MemoryRegion *mr = g_new(MemoryRegion, 1);

        memory_region_init_io(mr, NULL, &a6700_pcie_linkup_ops, phy,
                              "a6700-pcie-i-linkup", 4);
        memory_region_add_subregion_overlap(sysmem,
                                            A6700_PCIE_I_DBI_BASE +
                                            A6700_PCIE_I_DBI_LINKUP, mr, 2);
    }
    memory_region_init_io(&s->mr, NULL, &a6700_pcie_cfg_ops, s,
                          "a6700-pcie-i-cfg", A6700_PCIE_I_CFG_SIZE);
    memory_region_add_subregion_overlap(sysmem, A6700_PCIE_I_CFG_BASE,
                                        &s->mr, 1);
    {
        MemoryRegion *mr = g_new(MemoryRegion, 1);

        memory_region_init_io(mr, NULL, &a6700_pcie_phy_ops, phy,
                              "a6700-pcie-i-phy", A6700_PCIE_I_PHY_SIZE);
        memory_region_add_subregion_overlap(sysmem, A6700_PCIE_I_PHY_BASE,
                                            mr, 1);
    }
    error_printf("a6700-pcie-ep: 1556:1100 at 0000:01:00.0 (no BAR, no IRQ; "
                 "PCIe cap at 0x40, link 2.5GT/s x1)\n");
}

/*
 * Opt-in pcidma channel-0 engine (pciedma=on, requires pcie-ep=on).
 *
 * Register contract from pciedma-contract.md §4/§5/§8. Only the bank A/B issue
 * registers 0x010/0x030 start work: they are the last writes of dma_start
 * (kick[q], slot fields, issue = q), so the slot is complete when they land.
 * The engine copies synchronously in the write handler; its only consumer today
 * is pcie-if's send path, which then waits for the DMA callback.
 *
 * Fail closed: a segment outside guest DRAM, an unknown command or an unknown
 * segment kind copies nothing and raises the error bit 16+q instead of bit q, so
 * the driver sees status -1 rather than a fabricated success; an issue value
 * that is not a queue index is only logged and programs nothing. Undecoded
 * offsets are logged once and ignored.
 */
#define A6700_PCIEDMA_BASE       0xF7380000ULL  /* pcie_dmacs ch0 +0x1248 [O] */
#define A6700_PCIEDMA_SIZE       0x1000        /* one channel block, contract §8 [O] */
#define A6700_PCIEDMA_INTID      198            /* DT pcie_i <0 0xa6 4> [O] */
#define A6700_PCIEDMA_GIC_INPUT  (A6700_PCIEDMA_INTID - 32)

#define A6700_PCIEDMA_ENABLE_A   0x00C   /* IRQ enable latch, bank A [O] */
#define A6700_PCIEDMA_ENABLE_B   0x02C   /* IRQ enable latch, bank B [O] */
#define A6700_PCIEDMA_ISSUE_A    0x010   /* issue/select = queue index [O] */
#define A6700_PCIEDMA_ISSUE_B    0x030   /* same, bank B [O] */
#define A6700_PCIEDMA_STATUS_A   0x04C   /* latched done 0..7 / error 16..23 [O] */
#define A6700_PCIEDMA_STATUS_B   0x0A0   /* same, bank B [O] */
#define A6700_PCIEDMA_ACK_A      0x058   /* per-bit W1C ack [O] */
#define A6700_PCIEDMA_ACK_B      0x0AC   /* same, bank B [O] */
#define A6700_PCIEDMA_KICK_A     0x128   /* +4q, written first, no effect [O] */
#define A6700_PCIEDMA_KICK_B     0x168   /* +4q, bank B [O] */
#define A6700_PCIEDMA_ARM_A      0x090   /* host_cb writes 0x00FF0000 [O] */
#define A6700_PCIEDMA_ARM_B      0x0C4   /* host_cb writes 0x00FF0000, bank B [O] */
#define A6700_PCIEDMA_DROP_A     0x054   /* IRQ pending clear, status survives [O] */
#define A6700_PCIEDMA_DROP_B     0x0A8   /* same, bank B [O] */
#define A6700_PCIEDMA_SLOT_A(q)  (0x200 + 0x200 * (q))   /* slot RAM, bank A [O] */
#define A6700_PCIEDMA_SLOT_B(q)  (0x300 + 0x200 * (q))   /* slot RAM, bank B [O] */
#define A6700_PCIEDMA_SLOT_WORDS (0x24 / 4)  /* command slot, 0x24 bytes [O] */
#define A6700_PCIEDMA_CMD_COPY   0x008   /* slot +0x00: plain copy [O] */
#define A6700_PCIEDMA_CMD_LIST   0x300   /* slot +0x00: run command list [O] */
#define A6700_PCIEDMA_KIND_COPY  1       /* list entry +0x00 [O] */
#define A6700_PCIEDMA_KIND_CONST 9       /* const/flag publish, driver writes it
                                          * after the segment loop (analyzed
                                          * 0x104128 mov w1,#9; str w1,[x5]);
                                          * the live list dump shows entry 2
                                          * {kind 9, len 4, ring+0x1CE0 ->
                                          * ring+0x3CE8}, the request-publish
                                          * copy of pcieif-ring-protocol.md
                                          * section 2 [O] */
#define A6700_PCIEDMA_KIND_END   6       /* list terminator [O] */
/*
 * [O] The dw-edma v0 list marks its last copy entry with bit 3 (kind 9,
 * "last" | copy).  pcie-if's ring list is {1,1,9} (slot, tail, flag), so the
 * existing peer code names the value KIND_CONST after the flag write it
 * happens to carry; icdt's builder sets the same bit on the last *data*
 * entry of its list (E9249 2.6).
 */
#define A6700_PCIEDMA_KIND_LAST  (A6700_PCIEDMA_KIND_COPY | 8)
#define A6700_PCIEDMA_LIST_MAX   4       /* 0x60 bytes / 0x18 [O contract §8] */
#define A6700_PCIEDMA_LIST_ENTRY 0x18    /* kind, len, src lo/hi, dst lo/hi [O] */
/*
 * [O] pcie-if rejects payload lengths above 0x100000 (pcieif-ring-protocol.md
 * §3); the same bound keeps a bogus descriptor from spinning a synchronous
 * copy far past the ring payloads this engine serves today.
 */
#define A6700_PCIEDMA_MAX_COPY   0x100000

typedef struct A6700Pciedma {
    MemoryRegion mr;
    qemu_irq irq;
    uint32_t *r;            /* register and slot RAM, 0x1000 bytes */
    uint32_t status[2];     /* latched 0x04C (bank A) / 0x0A0 (bank B) */
    uint32_t irq_pending[2]; /* interrupt-pending latch, cleared by 0x054/0x0A8 */
    uint64_t ram_base;
    uint64_t ram_size;
    bool bad_logged;        /* first refused command */
    bool copy_logged;       /* first successful segment copy */
    uint32_t undecoded;     /* writes outside the decoded register map */
    /*
     * Diagnostic counters (no semantics): a retry loop around a refused or
     * successful command is a primary stall signature, so the first few
     * occurrences of every event class are logged instead of only the first.
     */
    uint32_t bad_count;
    uint32_t issue_count;
    uint32_t write_count;
    uint32_t irq_raise_logged;  /* bounded: first INTID 198 assertions */
    uint32_t completion_logged; /* bounded: first non-q0 completions */
    bool enable_logged[2];
    /* cp-peer=on: route ring DMA by bank to the stub's shadow (NULL = off) */
    A6700CpStub *peer;
    uint32_t peer_routed;
    uint32_t peer_refused;
    /* cp-link=<chardev>: typed frame backend (NULL = off) */
    A6700LinkBackend *link;
    struct {
        bool used;
        uint32_t id;
        unsigned q;
        uint64_t dst;
        uint32_t len;
    } link_pull;
    uint32_t link_read_id;
    uint32_t link_refused;
    bool link_resp_logged;       /* first READ_RESP completion hex receipt */
    /* ap-send-trace=on: log-only sender context of every A1 ring send */
    bool send_trace;
    uint32_t send_trace_n;
    uint32_t send_trace_dst;    /* ap-send-trace-dst: thread dump on this dst */
    uint32_t send_trace_w0;     /* ap-send-trace-dst-w0: payload word 0 filter, 0 = any */
    uint32_t send_trace_dumps;
    uint64_t st_ttbr0;          /* walk override for a dumped thread; 0 = live */
    bool st_elf_scan;           /* per-frame ELF header scan (off in dumps) */
    /*
     * cp-link-pull=on (M5): CP-announced descriptors recorded from inbound
     * CP WRITEs (one 32-byte ring slot: u64 CP address at +0, u32 length at
     * +8 [A]); a bank-B pull is allowed only inside one of them.
     */
    bool pull_on;
    /*
     * cp-link-pull-defer=on (M5b): the bank-B done bit and IRQ of a validated
     * pull are raised only by its READ_RESP, not at the issue write.
     * pull_defer_issue is set by the issue path and consumed by the caller.
     */
    bool pull_defer;
    bool pull_defer_issue;
    struct A6700PullDesc {
        uint64_t addr;
        uint32_t len;
        uint32_t write_no;      /* inbound WRITE that carried the slot */
        uint64_t slot_pa;       /* AP ring PA of the slot part */
    } pull_desc[64];
    unsigned pull_desc_n;       /* total recorded; the table is a ring */
    bool pull_valid;            /* the outstanding pull was descriptor-validated */
    uint64_t pull_src;
    unsigned pull_desc_idx;
    uint32_t pull_done;
    /*
     * E9417 opt-ins (default off; all off = unchanged behaviour).
     * defer_all: every accepted bank-B READ_REQ completes only on READ_RESP.
     * irq_mask: 0x054/0x0A8 are the GPL INTMASK registers; the line is
     *   OR over banks of status & ~mask.
     * strict: one outstanding bit per (bank, q); a completion with nothing
     *   outstanding is dropped with a log line (requires irq_mask).
     */
    bool defer_all;
    bool irq_mask_on;
    bool strict;
    uint32_t mask[2];
    uint8_t outstanding[2];
    uint32_t mask_logged;
    uint32_t strict_dropped;
} A6700Pciedma;

/*
 * E9594 cp-link-icdt-dma=on (default off).  Model state is deliberately kept
 * OUT of A6700Pciedma and A6700LinkChardev: both are saved as raw structs, so
 * a new field would change their size and refuse every existing rung.  These
 * file-scope statics are not in any snapshot; a transfer in flight blocks a
 * pair snapshot instead (a6700_link_quiescent).
 *
 * Constants: queue 5 and the {kind 1.., kind 9, kind 6} list shape are [O]
 * (E9249/E9256, refusal lines of E9552/E9590).  The PCIe outbound base
 * 0x8_0000_0000 and the CP window 0x1B800000..0x3FFFFFFF (CP memcfg2) are [I]
 * (E9552 section 0); the chunk size is [A] (one WRITE frame carries at most
 * 0xFE8 data bytes), the total cap is [A].
 */
#define A6700_ICDT_QUEUE        5
#define A6700_ICDT_OUT_BASE     0x800000000ULL
#define A6700_ICDT_CP_LOW       0x1B800000ULL
#define A6700_ICDT_CP_HIGH      0x40000000ULL
#define A6700_ICDT_CHUNK        0xF00U
#define A6700_ICDT_MAX_TOTAL    0x400000U
#define A6700_ICDT_RETRY_NS     1000000ULL      /* 1 ms, QEMU_CLOCK_VIRTUAL */

static bool a6700_icdt_dma_on;
static unsigned a6700_link_tx_space;    /* space of the half-built WRITE batch (0 = CP_RING) */
static struct {
    bool active;                /* a list is being sent (blocks pair snapshots) */
    bool defer_issue;           /* the issue tail must withhold the done bit */
    unsigned n, idx;            /* data entries, current entry */
    uint32_t off;               /* bytes of the current entry already sent */
    uint32_t kind[4], len[4];
    uint64_t src[4], dst[4];
    unsigned transfers, refused, frames;
    uint64_t bytes;
    QEMUTimer *timer;
} a6700_icdt;

static bool a6700_pciedma_in_ram(A6700Pciedma *s, uint64_t pa, uint32_t len)
{
    return pa >= s->ram_base && len <= s->ram_size &&
           pa - s->ram_base <= s->ram_size - len;
}

/* cp-link-pull: the CP DRAM map (cp.dram [0, 0x10000000)) and the largest
 * READ_RESP payload the CP endpoint sends (0x1000 minus its 8-byte header). */
#define A6700_PULL_CP_DRAM_SIZE 0x10000000ULL
#define A6700_PULL_MAX_LEN      0xFF8U

/* Record one CP-written 32-byte ring slot as an announced descriptor. */
static void a6700_pciedma_pull_note(A6700Pciedma *s, uint64_t slot_pa,
                                    const uint8_t *slot, uint32_t write_no)
{
    uint64_t addr = ldq_le_p(slot);
    uint32_t len = ldl_le_p(slot + 8);
    unsigned i;

    if (!s->pull_on) {
        return;
    }
    if (len == 0 || len > A6700_PULL_MAX_LEN || addr >= A6700_PULL_CP_DRAM_SIZE ||
        len > A6700_PULL_CP_DRAM_SIZE - addr) {
        error_printf("a6700-pull: slot at AP PA 0x%" PRIx64 " (WRITE #%u) "
                     "announces addr 0x%" PRIx64 " len 0x%x: not a "
                     "pullable descriptor, not recorded\n", slot_pa,
                     write_no, addr, len);
        return;
    }
    i = s->pull_desc_n++ % ARRAY_SIZE(s->pull_desc);
    s->pull_desc[i].addr = addr;
    s->pull_desc[i].len = len;
    s->pull_desc[i].write_no = write_no;
    s->pull_desc[i].slot_pa = slot_pa;
    error_printf("a6700-pull: descriptor #%u recorded from CP WRITE #%u slot "
                 "AP PA 0x%" PRIx64 ": CP addr 0x%" PRIx64 " len 0x%x\n",
                 s->pull_desc_n - 1, write_no, slot_pa, addr, len);
}

/* Index of the recorded descriptor that contains [src, src+len), or -1. */
static int a6700_pciedma_pull_find(A6700Pciedma *s, uint64_t src, uint32_t len)
{
    unsigned n = MIN(s->pull_desc_n, (unsigned)ARRAY_SIZE(s->pull_desc));
    unsigned i;

    for (i = 0; i < n; i++) {
        if (src >= s->pull_desc[i].addr &&
            len <= s->pull_desc[i].len &&
            src - s->pull_desc[i].addr <= s->pull_desc[i].len - len) {
            return (int)i;
        }
    }
    return -1;
}

static uint32_t a6700_pciedma_ld32(uint64_t pa)
{
    uint8_t b[4];

    address_space_rw(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED,
                     b, sizeof(b), false);
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) |
           ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

static uint64_t a6700_pciedma_ld64(uint64_t pa)
{
    return a6700_pciedma_ld32(pa) | ((uint64_t)a6700_pciedma_ld32(pa + 4) << 32);
}

static uint32_t a6700_pciedma_word(A6700Pciedma *s, hwaddr off)
{
    return off + 4 <= A6700_PCIEDMA_SIZE ? s->r[off >> 2] : 0;
}

/*
 * 64-bit read from the model's own register/slot file.  ld32/ld64 above read
 * GUEST DRAM by physical address (the command list); the slot fields live in
 * the register file and must be read here instead - reading them with ld64
 * produced list/src/dst = 0 from guest PA 0x21C and silently failed every
 * transfer (measured run-cp-ep-8 + run-arg-12).
 */
static uint64_t a6700_pciedma_reg64(A6700Pciedma *s, hwaddr off)
{
    return ((uint64_t)a6700_pciedma_word(s, off + 4) << 32) |
           a6700_pciedma_word(s, off);
}

static void a6700_pciedma_copy(uint64_t src, uint64_t dst, uint32_t len)
{
    uint8_t buf[512];
    uint32_t done = 0;

    while (done < len) {
        uint32_t n = MIN(len - done, (uint32_t)sizeof(buf));

        address_space_rw(&address_space_memory, src + done,
                         MEMTXATTRS_UNSPECIFIED, buf, n, false);
        address_space_rw(&address_space_memory, dst + done,
                         MEMTXATTRS_UNSPECIFIED, buf, n, true);
        done += n;
    }
}

static void a6700_pciedma_update_irq(A6700Pciedma *s)
{
    uint32_t pend = (s->irq_pending[0] & s->r[A6700_PCIEDMA_ENABLE_A >> 2]) |
                    (s->irq_pending[1] & s->r[A6700_PCIEDMA_ENABLE_B >> 2]);

    if (s->irq_mask_on) {
        /* E9417 #2 [O GPL pcie_dma.c]: line = status & ~INTMASK, per bank */
        pend = (s->status[0] & ~s->mask[0]) | (s->status[1] & ~s->mask[1]);
        if (pend && s->irq_raise_logged < 16) {
            s->irq_raise_logged++;
            error_printf("a6700-pciedma: INTID 198 asserted (irq-mask: status "
                         "A 0x%x B 0x%x, mask A 0x%x B 0x%x, raise %u)\n",
                         s->status[0], s->status[1], s->mask[0], s->mask[1],
                         s->irq_raise_logged);
        }
        qemu_set_irq(s->irq, pend != 0);
        return;
    }
    if (pend && s->irq_raise_logged < 16) {
        s->irq_raise_logged++;
        error_printf("a6700-pciedma: INTID 198 asserted (pending A 0x%x B 0x%x, "
                     "enable A 0x%x B 0x%x, raise %u)\n",
                     s->irq_pending[0], s->irq_pending[1],
                     s->r[A6700_PCIEDMA_ENABLE_A >> 2],
                     s->r[A6700_PCIEDMA_ENABLE_B >> 2], s->irq_raise_logged);
    }
    qemu_set_irq(s->irq, pend != 0);
}

/*
 * [O] The driver acknowledges the IRQ line and the completion status in two
 * steps: pcidma_intr0 writes 0xFFFFFFFF to 0x054/0x0A8 before returning
 * IRQ_WAKE_THREAD, and pcidma_intr later acks the per-queue status bit at
 * 0x058/0x0AC.  The two registers therefore have different roles:
 * 0x054/0x0A8 clears the interrupt-pending latch (the line), 0x058/0x0AC
 * clears the status bitmap.  Tying the line to the status bitmap made the
 * level IRQ storm after the first completion: the pending bit survived the
 * hard handler, the handler re-entered continuously, and the guest only
 * progressed once Linux disabled the line ("irq 198: nobody cared",
 * E9249 5.3).  The status latch still clears only on 0x058/0x0AC, so
 * pcidma_intr still sees the completed queue and runs its callback.
 */
static void a6700_pciedma_pending(A6700Pciedma *s, unsigned bank,
                                 uint32_t bits)
{
    s->irq_pending[bank] |= bits;
    /*
     * Bounded receipt for the queues the OSD path uses (q != 0, not the q=0
     * ring bit): the done/error bit, the status word and the pending word
     * prove the completion the guest has to ack at 0x058/0x0AC.
     */
    if ((bits & ~0x10001u) && s->completion_logged < 16) {
        s->completion_logged++;
        error_printf("a6700-pciedma: completion bank %c bits 0x%x "
                     "(status 0x%x, pending 0x%x, ack 0x%03x, count %u)\n",
                     bank ? 'B' : 'A', bits, s->status[bank],
                     s->irq_pending[bank],
                     bank ? A6700_PCIEDMA_ACK_B : A6700_PCIEDMA_ACK_A,
                     s->completion_logged);
    }
}

/*
 * E9417 #3 (pciedma-strict): a completion latches only for a (bank, q) with an
 * accepted doorbell outstanding; the outstanding flag clears with the latch.
 * Returns the bits to latch (0 = dropped).  Strict off: bits unchanged.
 */
static uint32_t a6700_pciedma_strict_filter(A6700Pciedma *s, unsigned bank,
                                            uint32_t bits)
{
    uint32_t keep = 0;
    unsigned b;

    if (!s->strict) {
        return bits;
    }
    for (b = 0; b < 32; b++) {
        unsigned q = b & 7;

        if (!(bits & BIT(b))) {
            continue;
        }
        if ((b >= 8 && b < 16) || b >= 24 || !(s->outstanding[bank] & BIT(q))) {
            s->strict_dropped++;
            error_printf("a6700-pciedma: SPURIOUS completion bank %c bit %u "
                         "(no doorbell outstanding); dropped (count %u)\n",
                         bank ? 'B' : 'A', b, s->strict_dropped);
            continue;
        }
        keep |= BIT(b);
    }
    if (keep) {
        /* done and error bit of one q are one completion */
        unsigned q;

        for (q = 0; q < 8; q++) {
            if (keep & (BIT(q) | BIT(16 + q))) {
                s->outstanding[bank] &= ~BIT(q);
            }
        }
    }
    return keep;
}

static void a6700_pciedma_complete(A6700Pciedma *s, unsigned bank, uint32_t bits)
{
    bits = a6700_pciedma_strict_filter(s, bank, bits);
    if (!bits) {
        return;
    }
    s->status[bank] |= bits;
    a6700_pciedma_pending(s, bank, bits);
    a6700_pciedma_update_irq(s);
}

static void a6700_pciedma_bad(A6700Pciedma *s, const char *what, uint64_t a,
                              uint64_t b, uint32_t len)
{
    s->bad_count++;
    if (s->bad_count <= 16 || s->bad_count % 1000 == 0) {
        error_printf("a6700-pciedma: %s (src=0x%" PRIx64 " dst=0x%" PRIx64
                     " len=0x%x, count %u); error bit set, no copy\n",
                     what, a, b, len, s->bad_count);
    }
}

/* Returns true when the segment was copied, false when it was rejected. */
static bool a6700_pciedma_segment(A6700Pciedma *s, unsigned q, uint32_t kind,
                                  uint32_t len, uint64_t src, uint64_t dst)
{
    if (kind != A6700_PCIEDMA_KIND_COPY && kind != A6700_PCIEDMA_KIND_CONST) {
        a6700_pciedma_bad(s, "unknown segment kind", src, dst, len);
        return false;
    }
    if (len > A6700_PCIEDMA_MAX_COPY || !a6700_pciedma_in_ram(s, src, len) ||
        !a6700_pciedma_in_ram(s, dst, len)) {
        a6700_pciedma_bad(s, "segment outside guest DRAM", src, dst, len);
        return false;
    }
    a6700_pciedma_copy(src, dst, len);
    /*
     * [O] Positive gate marker: the first segment the transport really moved
     * says the ring DMA path is live, which the refusal lines cannot show.
     */
    if (!s->copy_logged) {
        s->copy_logged = true;
        error_printf("a6700-pciedma: first copy q=%u len=%u src=%" PRIx64
                     " dst=%" PRIx64 "\n", q, len, src, dst);
    }
    return true;
}

/*
 * cp-peer=on routing (pciedma-direction-decode.md §5).  The bank is the only
 * direction signal: bank A (write engine) puts local DRAM on the peer, bank B
 * (read engine) pulls the peer into local DRAM.  Peer addresses are never
 * looked up in AP DRAM; the ring-page addresses name the stub's shadow and the
 * pool addresses name its payload buffers.  The whole list is validated
 * before anything is copied, and every shape not in the table is refused
 * visibly (error bit 16+q, nothing copied, no fallback to a DRAM copy).
 */
typedef struct A6700PciedmaEnt {
    uint32_t kind, len;
    uint64_t src, dst;
} A6700PciedmaEnt;

static void a6700_pciedma_peer_log(A6700Pciedma *s, unsigned bank, unsigned q,
                                   uint32_t cmd, const A6700PciedmaEnt *e,
                                   unsigned nent, const char *route, bool ok)
{
    uint32_t n = ok ? ++s->peer_routed : ++s->peer_refused;
    unsigned i;

    if (n > 64 && n % 100 != 0) {
        return;
    }
    error_printf("a6700-pciedma: peer %s bank %c q=%u cmd=0x%x: %s (%s #%u)",
                 ok ? "route" : "REFUSE", bank ? 'B' : 'A', q, cmd, route,
                 ok ? "routed" : "refused", n);
    for (i = 0; i < nent; i++) {
        error_printf(" [kind %u len 0x%x src 0x%" PRIx64 " dst 0x%" PRIx64 "]",
                     e[i].kind, e[i].len, e[i].src, e[i].dst);
    }
    error_printf("\n");
}

#define A6700_PCIEDMA_CP_QUEUE   5       /* [O] icdt type 1 dir 1 -> bank A q5 */
#define A6700_PCIEDMA_DMATX_HDR  16      /* first shadow bytes in the receipt */

/*
 * cp-dmatx=on: the AP -> CP OSD data transfer that follows the icdt 0x2a
 * handle resolve (E9249, `interchip_transfer_async` on the av-cam OSD swap
 * path).  Opt-in and fail-closed: only the decoded shape is executed and
 * everything else sets error bit 16+q with nothing copied.
 *
 * Accepted shape (E9249 5.2):
 *   channel 0 (this engine), bank A (issue 0x010), queue 5, slot cmd 0x300
 *   with len 0, list PA in AP DRAM, 0x18-byte dw-edma v0 entries:
 *   kind 1 data entries, the last data entry kind 9, then one kind 6 link
 *   {len 0, llp = the list PA, dst 0}.  Every data dst must advance linearly
 *   from the CP extent base this model replied (the 0x80000 "rewind" shape
 *   the builder emits when the dst extent is too small is refused, not
 *   executed three times onto one address).  Every data src must be readable
 *   AP DRAM; the sum of the data lengths must fit the replied extent.
 *
 * The bytes land in `cp->dmatx_shadow`, a stub-private CP-side buffer at the
 * replied extent; AP DRAM is never a destination and the AP owns no
 * structure here.  Completion is the existing one: the caller sets done bit
 * q (bank A 0x04C bit 5) and raises INTID 198 while status & enable is
 * non-zero; a refusal sets bit 16+q instead.  Clearing stays W1C-only
 * (0x058).  The first accepted list is logged verbatim, every accepted
 * transfer increments `ctransfers`/`ctransfer_bytes`, and the first 16 bytes
 * of the CP-side shadow are printed as the copy receipt (E9249 D3).
 */
static bool a6700_pciedma_dmatx_refuse(A6700Pciedma *s, unsigned bank,
                                       uint32_t q, uint32_t cmd,
                                       const A6700PciedmaEnt *e,
                                       unsigned nent, const char *why)
{
    A6700CpStub *cp = s->peer;
    bool first = true;
    unsigned i;

    cp->dmatx_refused++;
    for (i = 0; i < cp->dmatx_why_n; i++) {
        if (cp->dmatx_why_seen[i] == why) {
            first = false;
        }
    }
    if (first && cp->dmatx_why_n < ARRAY_SIZE(cp->dmatx_why_seen)) {
        cp->dmatx_why_seen[cp->dmatx_why_n++] = why;
    }
    if (first || cp->dmatx_refused <= 64 || cp->dmatx_refused % 100 == 0) {
        error_printf("a6700-pciedma: cp-dmatx REFUSE bank %c q=%u cmd=0x%x: "
                     "%s (refused #%u)", bank ? 'B' : 'A', q, cmd, why,
                     cp->dmatx_refused);
        if (first) {
            for (i = 0; i < nent; i++) {
                error_printf(" [kind %u len 0x%x src 0x%" PRIx64
                             " dst 0x%" PRIx64 "]", e[i].kind, e[i].len,
                             e[i].src, e[i].dst);
            }
        }
        error_printf("\n");
    }
    return false;
}

static bool a6700_pciedma_dmatx_issue(A6700Pciedma *s, unsigned bank,
                                      uint32_t q, hwaddr base, uint32_t cmd)
{
    A6700CpStub *cp = s->peer;
    A6700PciedmaEnt e[A6700_PCIEDMA_LIST_MAX];
    unsigned nent = 0, ndata, i;
    uint64_t list, copied = 0;
    bool parsed = false;

    memset(e, 0, sizeof(e));
    if (bank != 0) {
        return a6700_pciedma_dmatx_refuse(s, bank, q, cmd, e, 0,
                   "channel 0 bank B: the OSD path is bank A (AP -> CP)");
    }
    if (cmd != A6700_PCIEDMA_CMD_LIST) {
        return a6700_pciedma_dmatx_refuse(s, bank, q, cmd, e, 0,
                   "slot command is not the 0x300 dw-edma list");
    }
    if (!cp->dmatx_ext_valid || cp->dmatx_ext_size == 0 ||
        !cp->dmatx_shadow) {
        return a6700_pciedma_dmatx_refuse(s, bank, q, cmd, e, 0,
                   "no 0x2a resolve reply has recorded a CP-side extent");
    }
    list = a6700_pciedma_reg64(s, base + 0x1C);
    if (a6700_pciedma_in_ram(s, list, A6700_PCIEDMA_LIST_ENTRY *
                             A6700_PCIEDMA_LIST_MAX)) {
        for (i = 0; i < A6700_PCIEDMA_LIST_MAX; i++) {
            uint64_t a = list + (uint64_t)i * A6700_PCIEDMA_LIST_ENTRY;

            e[i].kind = a6700_pciedma_ld32(a);
            e[i].len = a6700_pciedma_ld32(a + 0x04);
            e[i].src = a6700_pciedma_ld64(a + 0x08);
            e[i].dst = a6700_pciedma_ld64(a + 0x10);
            nent++;
            if (e[i].kind == A6700_PCIEDMA_KIND_END) {
                parsed = true;
                break;
            }
        }
    }
    if (!parsed) {
        return a6700_pciedma_dmatx_refuse(s, bank, q, cmd, e, nent,
                   "list outside AP DRAM or no kind-6 terminator");
    }
    if (nent < 2) {
        return a6700_pciedma_dmatx_refuse(s, bank, q, cmd, e, nent,
                   "no data entry before the kind-6 link");
    }
    if (e[nent - 1].len != 0 || e[nent - 1].src != list ||
        e[nent - 1].dst != 0) {
        return a6700_pciedma_dmatx_refuse(s, bank, q, cmd, e, nent,
                   "terminator is not {kind 6, len 0, llp = list PA, dst 0}");
    }
    ndata = nent - 1;
    for (i = 0; i < ndata; i++) {
        uint32_t kind = i + 1 == ndata ? A6700_PCIEDMA_KIND_LAST
                                       : A6700_PCIEDMA_KIND_COPY;

        if (e[i].kind != kind) {
            return a6700_pciedma_dmatx_refuse(
                       s, bank, q, cmd, e, nent,
                       i + 1 == ndata ? "last data entry is not kind 9"
                                      : "data entry is not kind 1");
        }
        if (e[i].len == 0) {
            return a6700_pciedma_dmatx_refuse(s, bank, q, cmd, e, nent,
                       "zero-length data entry");
        }
        if ((uint64_t)e[i].len > cp->dmatx_ext_size - copied) {
            return a6700_pciedma_dmatx_refuse(s, bank, q, cmd, e, nent,
                       "data entries exceed the replied CP extent");
        }
        if (e[i].dst != cp->dmatx_ext_addr + copied) {
            return a6700_pciedma_dmatx_refuse(
                       s, bank, q, cmd, e, nent,
                       "dst is not the linear replied extent (rewind or "
                       "foreign target)");
        }
        if (!a6700_pciedma_in_ram(s, e[i].src, e[i].len)) {
            return a6700_pciedma_dmatx_refuse(s, bank, q, cmd, e, nent,
                       "src outside readable AP DRAM");
        }
        copied += e[i].len;
    }
    /* Every entry validated: only now move bytes, so a refusal copies none. */
    for (i = 0; i < ndata; i++) {
        uint8_t buf[512];
        uint8_t *sh = cp->dmatx_shadow + (e[i].dst - cp->dmatx_ext_addr);
        uint32_t done = 0;

        while (done < e[i].len) {
            uint32_t n = MIN(e[i].len - done, (uint32_t)sizeof(buf));

            address_space_rw(&address_space_memory, e[i].src + done,
                             MEMTXATTRS_UNSPECIFIED, buf, n, false);
            memcpy(sh + done, buf, n);
            done += n;
        }
    }
    cp->ctransfers++;
    cp->ctransfer_bytes += copied;
    if (!cp->dmatx_list_logged) {
        char hex[3 * A6700_PCIEDMA_DMATX_HDR + 1];
        unsigned shown = MIN((uint32_t)A6700_PCIEDMA_DMATX_HDR, copied);
        unsigned b;

        cp->dmatx_list_logged = true;
        error_printf("a6700-pciedma: cp-dmatx route bank A q=%u: entries=%u "
                     "bytes=0x%" PRIx64 " dst=0x%" PRIx64 " src=0x%" PRIx64,
                     q, nent, copied, cp->dmatx_ext_addr, e[0].src);
        for (i = 0; i < nent; i++) {
            error_printf(" [kind %u len 0x%x src 0x%" PRIx64 " dst 0x%"
                         PRIx64 "]", e[i].kind, e[i].len, e[i].src, e[i].dst);
        }
        error_printf(" (ctransfers %u bytes 0x%" PRIx64 ") epoch=%" PRIu64 "\n",
                     cp->ctransfers, cp->ctransfer_bytes, a6700_bar_epoch());
        for (b = 0; b < shown; b++) {
            snprintf(hex + b * 3, 4, "%02x ", cp->dmatx_shadow[b]);
        }
        hex[shown * 3] = '\0';
        error_printf("a6700-pciedma: cp-dmatx copied 0x%" PRIx64 " bytes into "
                     "the CP-side shadow at 0x%" PRIx64 "; first %u: %s\n",
                     copied, cp->dmatx_ext_addr, shown, hex);
    } else if (cp->ctransfers <= 64 || cp->ctransfers % 100 == 0) {
        error_printf("a6700-pciedma: cp-dmatx route bank A q=%u: entries=%u "
                     "bytes=0x%" PRIx64 " dst=0x%" PRIx64
                     " (ctransfers %u bytes 0x%" PRIx64 ") epoch=%" PRIu64 "\n",
                     q, nent, copied, cp->dmatx_ext_addr, cp->ctransfers,
                     cp->ctransfer_bytes, a6700_bar_epoch());
    }
    return true;
}

/*
 * ap-send-trace=on (default off): LOG-ONLY sender context for the A1 route
 * (AP send -> shadow HIGH window).  The route is reached from the AP vCPU's
 * MMIO write that issues the bank-A list, so `current_cpu` is the AP core
 * running the pcie-if send path.  Everything below reads guest state and
 * never writes it: registers come from the CPU state, memory comes from a
 * private stage-1 walk (4 KiB granule, TCR_EL1 T0SZ/T1SZ) whose every
 * physical read is bounded to AP DRAM (no MMIO side effects, no AF/DBM
 * update).  The kernel layout constants are read from the AP vmlinux
 * (Linux 4.9.337-scel, thread_info in task_struct):
 *   [O] __switch_to 0xffffff80080879c0: SP_EL0 at EL1 = current task_struct.
 *   [O] __get_task_comm 0xffffff8008191f7c: comm at task + 0x538.
 *   [O] vectors 0xffffff800808140c: sub sp, sp, #0x140 (S_FRAME_SIZE), so
 *       the EL0 pt_regs sit at the top of the kernel stack.
 *   [A] THREAD_SIZE 16 KiB, stack aligned to it (4.9 arm64 default); the
 *       pt_regs pstate is checked for EL0 before the user frames are used.
 * Module resolution: each user frame carries 32 code bytes around the return
 * address (matched offline against the AP ELFs) and the nearest ELF header
 * found by a backward scan over present pages (bounded to 96 MiB).
 */
#define A6700_ST_MAX          512   /* traced sends per run */
#define A6700_ST_KFRAMES      12
#define A6700_ST_UFRAMES      16
#define A6700_ST_ELF_SPAN     (96 * MiB)
#define A6700_ST_THREAD_SIZE  0x4000
#define A6700_ST_PTREGS       0x140
#define A6700_ST_COMM         0x538
/*
 * Thread dump (ap-send-trace-dst), offsets read from the AP vmlinux [O]:
 *   init_task 0xffffff800868c500 (kallsyms); show_state_filter
 *   0xffffff80080c7e48..e98: tasks list at +0x288, signal at +0x580,
 *   signal->thread_head at +0x10, thread_node at +0x440, state at +0x20;
 *   get_task_mm 0xffffff800809d338/340: mm at +0x2d8, flags at +0x34
 *   (PF_KTHREAD bit 21); check_and_switch_context 0xffffff8008097540:
 *   mm->pgd at +0x40; cpu_switch_to 0xffffff8008082460: cpu_context at
 *   +0x7a0, saved sp at +0x7f8.
 */
#define A6700_ST_INIT_TASK    0xffffff800868c500ULL
#define A6700_ST_TASKS        0x288
#define A6700_ST_SIGNAL       0x580
#define A6700_ST_THREAD_HEAD  0x10
#define A6700_ST_THREAD_NODE  0x440
#define A6700_ST_STATE        0x20
#define A6700_ST_MM           0x2d8
#define A6700_ST_FLAGS        0x34
#define A6700_ST_PGD          0x40
#define A6700_ST_CTX_SP       0x7f8
#define A6700_ST_MAX_THREADS  2048
#define A6700_ST_DUMPS        4

static bool a6700_st_pread(A6700Pciedma *s, uint64_t pa, void *buf,
                           uint32_t len)
{
    if (!a6700_pciedma_in_ram(s, pa, len)) {
        return false;
    }
    return address_space_read(&address_space_memory, pa,
                              MEMTXATTRS_UNSPECIFIED, buf, len) == MEMTX_OK;
}

/* Stage-1 EL1&0 walk, 4 KiB granule only; false on any other shape. */
static bool a6700_st_walk(A6700Pciedma *s, CPUARMState *env, uint64_t va,
                          uint64_t *pa)
{
    uint64_t tcr = env->cp15.tcr_el[1];
    bool hi = (va >> 55) & 1;
    unsigned tsz = hi ? (tcr >> 16) & 0x3f : tcr & 0x3f;
    unsigned tg = hi ? (tcr >> 30) & 3 : (tcr >> 14) & 3;
    unsigned va_bits = 64 - tsz;
    uint64_t ttbr = hi ? env->cp15.ttbr1_el[1] :
                    s->st_ttbr0 ? s->st_ttbr0 : env->cp15.ttbr0_el[1];
    uint64_t top, table;
    unsigned level, levels, idx_bits;

    if ((hi && tg != 2) || (!hi && tg != 0) || va_bits < 25 || va_bits > 48) {
        return false;
    }
    top = va_bits == 64 ? 0 : va >> va_bits;
    if (hi ? top != (~0ULL >> va_bits) : top != 0) {
        return false;
    }
    levels = (va_bits - 12 + 8) / 9;
    level = 4 - levels;
    idx_bits = va_bits - (12 + 9 * (3 - level));
    table = ttbr & 0x0000FFFFFFFFFFFEULL & ~((8ULL << idx_bits) - 1);
    for (;;) {
        unsigned shift = 12 + 9 * (3 - level);
        uint64_t idx = (va >> shift) & ((1ULL << idx_bits) - 1);
        uint8_t b[8];
        uint64_t desc;

        if (!a6700_st_pread(s, table + idx * 8, b, 8)) {
            return false;
        }
        desc = ldq_le_p(b);
        if (!(desc & 1)) {
            return false;
        }
        if (level == 3) {
            if ((desc & 3) != 3) {
                return false;
            }
            *pa = (desc & 0x0000FFFFFFFFF000ULL) | (va & 0xfff);
            return true;
        }
        if (!(desc & 2)) {
            uint64_t m = (1ULL << shift) - 1;

            if (level == 0) {
                return false;
            }
            *pa = (desc & 0x0000FFFFFFFFF000ULL & ~m) | (va & m);
            return true;
        }
        table = desc & 0x0000FFFFFFFFF000ULL;
        level++;
        idx_bits = 9;
    }
}

static bool a6700_st_vread(A6700Pciedma *s, CPUARMState *env, uint64_t va,
                           void *buf, uint32_t len)
{
    uint8_t *p = buf;

    while (len) {
        uint32_t n = MIN(len, 0x1000 - (uint32_t)(va & 0xfff));
        uint64_t pa;

        if (!a6700_st_walk(s, env, va, &pa) || !a6700_st_pread(s, pa, p, n)) {
            return false;
        }
        va += n;
        p += n;
        len -= n;
    }
    return true;
}

static uint64_t a6700_st_q(A6700Pciedma *s, CPUARMState *env, uint64_t va,
                           bool *ok)
{
    uint8_t b[8];

    if (!a6700_st_vread(s, env, va, b, 8)) {
        *ok = false;
        return 0;
    }
    *ok = true;
    return ldq_le_p(b);
}

/* One user frame: 32 code bytes [a-24, a+8) and the nearest ELF header. */
static void a6700_st_uframe(A6700Pciedma *s, CPUARMState *env, unsigned n,
                            const char *kind, uint64_t a)
{
    uint8_t code[32], eh[64];
    uint64_t pg, lim, base = 0;
    unsigned b;

    error_printf("a6700-sendtrace:   u%-2u %s 0x%016" PRIx64, n, kind, a);
    if ((a & 3) == 0 && a >= 24 &&
        a6700_st_vread(s, env, a - 24, code, sizeof(code))) {
        error_printf(" code[-24,+8):");
        for (b = 0; b < sizeof(code); b++) {
            error_printf("%02x", code[b]);
        }
    } else {
        error_printf(" code: unreadable");
    }
    if (!s->st_elf_scan) {
        error_printf("\n");
        return;
    }
    pg = a & ~0xfffULL;
    lim = pg > A6700_ST_ELF_SPAN ? pg - A6700_ST_ELF_SPAN : 0;
    for (; pg >= lim && pg; pg -= 0x1000) {
        uint32_t magic;

        if (a6700_st_vread(s, env, pg, &magic, 4) &&
            ldl_le_p(&magic) == 0x464c457f) {
            base = pg;
            break;
        }
    }
    if (base && a6700_st_vread(s, env, base, eh, sizeof(eh))) {
        error_printf(" elf=0x%" PRIx64 "+0x%" PRIx64 " e_type=%u e_phnum=%u "
                     "e_shoff=0x%" PRIx64 " e_shnum=%u\n", base, a - base,
                     lduw_le_p(eh + 0x10), lduw_le_p(eh + 0x38),
                     ldq_le_p(eh + 0x28), lduw_le_p(eh + 0x3c));
    } else {
        error_printf(" elf=none-within-96MiB\n");
    }
}

/*
 * EL0 stack scan for a thread whose syscall registers carry the traced send:
 * every 8-byte word in [sp, sp + 16 KiB) that points just after an AArch64
 * BL/BLR in a present page is printed as a return-address candidate (frame
 * records are not needed; a leaf without one still shows its callers).
 */
#define A6700_ST_USTACK       0x4000
#define A6700_ST_USTACK_HITS  48

static void a6700_st_ustack(A6700Pciedma *s, CPUARMState *env, uint64_t usp)
{
    uint64_t a, w;
    unsigned hits = 0;
    bool ok, elf = s->st_elf_scan;

    s->st_elf_scan = true;          /* bounded: at most 48 frames */
    for (a = usp & ~7ULL; a < (usp & ~7ULL) + A6700_ST_USTACK &&
         hits < A6700_ST_USTACK_HITS; a += 8) {
        uint32_t insn;

        w = a6700_st_q(s, env, a, &ok);
        if (!ok) {
            break;
        }
        if (w < 0x1000 || w >= (1ULL << 40) || (w & 3) ||
            !a6700_st_vread(s, env, w - 4, &insn, 4)) {
            continue;
        }
        insn = le32_to_cpu(insn);
        if ((insn & 0xfc000000) == 0x94000000 ||
            (insn & 0xfffffc1f) == 0xd63f0000) {
            char kind[24];

            snprintf(kind, sizeof(kind), "stk@sp+0x%" PRIx64, a - usp);
            a6700_st_uframe(s, env, hits++, kind, w);
        }
    }
    s->st_elf_scan = elf;
}

/* EL0 pt_regs at the top of a kernel stack, then the EL0 frame chain. */
static void a6700_st_ptregs(A6700Pciedma *s, CPUARMState *env,
                            uint64_t stk_top, uint32_t match)
{
    uint8_t pt[A6700_ST_PTREGS];
    unsigned i;
    bool ok, user;

    if (a6700_st_vread(s, env, stk_top - A6700_ST_PTREGS, pt, sizeof(pt))) {
        uint64_t upc = ldq_le_p(pt + 0x100), usp = ldq_le_p(pt + 0xf8);
        uint64_t pst = ldq_le_p(pt + 0x108);

        user = (pst & 0x1f) == 0 && upc < (1ULL << 48) && usp < (1ULL << 48);
        error_printf("a6700-sendtrace:   pt_regs@0x%016" PRIx64 " pstate 0x%"
                     PRIx64 " %s pc 0x%" PRIx64 " lr 0x%" PRIx64 " sp 0x%"
                     PRIx64 " fp 0x%" PRIx64 " x0-x7:", stk_top -
                     A6700_ST_PTREGS, pst, user ? "EL0t-a64" : "not-EL0-a64",
                     upc, ldq_le_p(pt + 30 * 8), usp, ldq_le_p(pt + 29 * 8));
        for (i = 0; i < 8; i++) {
            error_printf(" %" PRIx64, ldq_le_p(pt + i * 8));
        }
        error_printf(" x8 %" PRIx64 "\n", ldq_le_p(pt + 8 * 8));
        if (user && match) {
            for (i = 0; i < 8; i++) {
                uint64_t x = ldq_le_p(pt + i * 8);

                if ((uint32_t)x == match || (uint32_t)(x >> 32) == match) {
                    error_printf("a6700-sendtrace:   x%u carries the send src "
                                 "0x%08x: EL0 stack scan\n", i, match);
                    a6700_st_ustack(s, env, usp);
                    break;
                }
            }
        }
        if (user) {
            uint64_t ufp = ldq_le_p(pt + 29 * 8);

            a6700_st_uframe(s, env, 0, "pc ", upc);
            a6700_st_uframe(s, env, 1, "lr ", ldq_le_p(pt + 30 * 8));
            for (i = 2; i < A6700_ST_UFRAMES; i++) {
                uint64_t nfp, ret;

                if (!ufp || (ufp & 7) || ufp >= (1ULL << 48)) {
                    break;
                }
                nfp = a6700_st_q(s, env, ufp, &ok);
                if (!ok) {
                    break;
                }
                ret = a6700_st_q(s, env, ufp + 8, &ok);
                if (!ok || !ret) {
                    break;
                }
                a6700_st_uframe(s, env, i, "ret", ret);
                if (nfp <= ufp) {
                    break;
                }
                ufp = nfp;
            }
        }
    } else {
        error_printf("a6700-sendtrace:   pt_regs unreadable\n");
    }
}

/*
 * ap-send-trace-dst: walk every thread of every process with an mm and log
 * its state, comm, the EL0 pt_regs at the top of its kernel stack (the user
 * registers of its last kernel entry) and its EL0 frame chain, read through
 * that process's own page tables (mm->pgd).  Read-only, bounded.
 */
static void a6700_st_dump_threads(A6700Pciedma *s, CPUARMState *env,
                                  uint32_t src)
{
    uint64_t g = A6700_ST_INIT_TASK, pgd_pa;
    unsigned procs = 0, threads = 0;
    bool ok;

    s->st_elf_scan = false;
    error_printf("a6700-sendtrace:   thread dump %u begin\n",
                 s->send_trace_dumps);
    do {
        uint64_t mm = a6700_st_q(s, env, g + A6700_ST_MM, &ok);
        uint64_t sig, head, n;
        uint32_t flags = 0;

        if (!ok) {
            break;
        }
        a6700_st_vread(s, env, g + A6700_ST_FLAGS, &flags, 4);
        sig = a6700_st_q(s, env, g + A6700_ST_SIGNAL, &ok);
        if (mm && ok && !(le32_to_cpu(flags) & (1u << 21))) {
            uint64_t pgd = a6700_st_q(s, env, mm + A6700_ST_PGD, &ok);

            procs++;
            if (!ok || !a6700_st_walk(s, env, pgd, &pgd_pa)) {
                pgd_pa = 0;
            }
            head = sig + A6700_ST_THREAD_HEAD;
            n = a6700_st_q(s, env, head, &ok);
            while (ok && n != head && threads < A6700_ST_MAX_THREADS) {
                uint64_t t = n - A6700_ST_THREAD_NODE;
                uint64_t st = a6700_st_q(s, env, t + A6700_ST_STATE, &ok);
                uint64_t ksp = a6700_st_q(s, env, t + A6700_ST_CTX_SP, &ok);
                char comm[17];
                unsigned i;

                threads++;
                memset(comm, 0, sizeof(comm));
                a6700_st_vread(s, env, t + A6700_ST_COMM, comm, 16);
                for (i = 0; i < 16 && comm[i]; i++) {
                    if (comm[i] < 0x20 || comm[i] > 0x7e) {
                        comm[i] = '?';
                    }
                }
                error_printf("a6700-sendtrace:   T task 0x%016" PRIx64 " leader "
                             "0x%016" PRIx64 " state 0x%" PRIx64 " comm \"%s\" "
                             "mm 0x%" PRIx64 " pgd_pa 0x%" PRIx64 " ksp 0x%"
                             PRIx64 "\n", t, g, st, comm, mm, pgd_pa, ksp);
                if (pgd_pa && ksp) {
                    s->st_ttbr0 = pgd_pa;
                    a6700_st_ptregs(s, env,
                                    (ksp & ~(uint64_t)(A6700_ST_THREAD_SIZE -
                                                       1)) +
                                    A6700_ST_THREAD_SIZE, src);
                    s->st_ttbr0 = 0;
                }
                n = a6700_st_q(s, env, n, &ok);
            }
        }
        g = a6700_st_q(s, env, g + A6700_ST_TASKS, &ok) - A6700_ST_TASKS;
    } while (ok && g != A6700_ST_INIT_TASK && procs < A6700_ST_MAX_THREADS);
    error_printf("a6700-sendtrace:   thread dump end: %u processes with mm, "
                 "%u threads\n", procs, threads);
    s->st_elf_scan = true;
}

static void a6700_st_log(A6700Pciedma *s, int slot, uint64_t slot_src)
{
    CPUState *cs = current_cpu;
    CPUARMState *env;
    uint8_t d[0x20], pay[64] = { 0 }, comm[17];
    uint64_t pc = 0, data[8];   /* >= TARGET_INSN_START_WORDS (3 on ARM) */
    uint64_t sp, fp, task, stk_lo, stk_top;
    uint32_t len, n_pay, i;
    unsigned el;
    bool ok;

    if (!s->send_trace || s->send_trace_n >= A6700_ST_MAX) {
        return;
    }
    s->send_trace_n++;
    if (!a6700_pciedma_in_ram(s, slot_src, sizeof(d)) ||
        !a6700_st_pread(s, slot_src, d, sizeof(d))) {
        error_printf("a6700-sendtrace: #%u slot src 0x%" PRIx64 " unreadable\n",
                     s->send_trace_n, slot_src);
        return;
    }
    len = ldl_le_p(d + 0x08);
    error_printf("a6700-sendtrace: #%u t=%" PRId64 " ns idx %d: dst=0x%08x "
                 "len=%u src=0x%08x payload_pa=0x%" PRIx64 "\n",
                 s->send_trace_n, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), slot,
                 ldl_le_p(d + 0x0c), len, ldl_le_p(d + 0x10), ldq_le_p(d));
    n_pay = MIN(len, sizeof(pay));
    if (n_pay && a6700_st_pread(s, ldq_le_p(d), pay, n_pay)) {
        error_printf("a6700-sendtrace:   payload[%u]:", n_pay);
        for (i = 0; i < n_pay; i++) {
            error_printf(" %02x", pay[i]);
        }
        error_printf("\n");
    }
    if (!cs || !object_dynamic_cast(OBJECT(cs), TYPE_ARM_CPU)) {
        error_printf("a6700-sendtrace:   no ARM vCPU in context\n");
        return;
    }
    env = cpu_env(cs);
    el = is_a64(env) ? (env->pstate >> 2) & 3 : 0;   /* PSTATE.EL */
    if (cs->mem_io_pc && cpu_unwind_state_data(cs, cs->mem_io_pc, data)) {
        pc = data[0];
        if (pc < 0x1000) {   /* CF_PCREL: page offset only */
            pc |= env->pc & ~0xfffULL;
        }
    }
    sp = env->xregs[31];
    error_printf("a6700-sendtrace:   cpu %d EL%u pc~0x%016" PRIx64 " lr 0x%016"
                 PRIx64 " sp 0x%016" PRIx64 " fp 0x%016" PRIx64 " ttbr0 0x%016"
                 PRIx64 " (asid 0x%x)\n", cs->cpu_index, el, pc,
                 env->xregs[30], sp, env->xregs[29], env->cp15.ttbr0_el[1],
                 (unsigned)(env->cp15.ttbr0_el[1] >> 48));
    error_printf("a6700-sendtrace:   x0-x7:");
    for (i = 0; i < 8; i++) {
        error_printf(" %" PRIx64, env->xregs[i]);
    }
    error_printf("\n");
    if (el != 1 || !is_a64(env)) {
        return;
    }
    task = env->sp_el[0];
    memset(comm, 0, sizeof(comm));
    if (a6700_st_vread(s, env, task + A6700_ST_COMM, comm, 16)) {
        for (i = 0; i < 16 && comm[i]; i++) {
            if (comm[i] < 0x20 || comm[i] > 0x7e) {
                comm[i] = '?';
            }
        }
        error_printf("a6700-sendtrace:   task 0x%016" PRIx64 " comm \"%s\"\n",
                     task, (char *)comm);
    } else {
        error_printf("a6700-sendtrace:   task 0x%016" PRIx64 " comm "
                     "unreadable\n", task);
    }
    /* Kernel frame chain, bounded to the current kernel stack. */
    stk_lo = sp & ~(uint64_t)(A6700_ST_THREAD_SIZE - 1);
    stk_top = stk_lo + A6700_ST_THREAD_SIZE;
    fp = env->xregs[29];
    for (i = 0; i < A6700_ST_KFRAMES; i++) {
        uint64_t nfp, lr;

        if (fp < stk_lo || fp + 16 > stk_top || (fp & 7)) {
            break;
        }
        nfp = a6700_st_q(s, env, fp, &ok);
        if (!ok) {
            break;
        }
        lr = a6700_st_q(s, env, fp + 8, &ok);
        if (!ok) {
            break;
        }
        error_printf("a6700-sendtrace:   k%-2u fp 0x%016" PRIx64 " ret 0x%016"
                     PRIx64 "\n", i, fp, lr);
        if (nfp <= fp) {
            break;
        }
        fp = nfp;
    }
    a6700_st_ptregs(s, env, stk_top, 0);
    if (s->send_trace_dst && ldl_le_p(d + 0x0c) == s->send_trace_dst &&
        (!s->send_trace_w0 ||
         (n_pay >= 4 && ldl_le_p(pay) == s->send_trace_w0)) &&
        s->send_trace_dumps < A6700_ST_DUMPS) {
        s->send_trace_dumps++;
        a6700_st_dump_threads(s, env, ldl_le_p(d + 0x10));
    }
}

static bool a6700_pciedma_peer_issue(A6700Pciedma *s, unsigned bank,
                                     uint32_t q, hwaddr base, uint32_t cmd)
{
    A6700CpStub *cp = s->peer;
    A6700PciedmaEnt e[A6700_PCIEDMA_LIST_MAX];
    unsigned nent = 0, n = 0, i;
    const char *why = NULL;
    const char *route = "";
    bool parsed = false;

    memset(e, 0, sizeof(e));
    if (cmd == A6700_PCIEDMA_CMD_LIST) {
        uint64_t list = a6700_pciedma_reg64(s, base + 0x1C);

        if (a6700_pciedma_in_ram(s, list, A6700_PCIEDMA_LIST_ENTRY *
                                 A6700_PCIEDMA_LIST_MAX)) {
            for (i = 0; i < A6700_PCIEDMA_LIST_MAX; i++) {
                uint64_t a = list + (uint64_t)i * A6700_PCIEDMA_LIST_ENTRY;

                e[i].kind = a6700_pciedma_ld32(a);
                e[i].len = a6700_pciedma_ld32(a + 0x04);
                e[i].src = a6700_pciedma_ld64(a + 0x08);
                e[i].dst = a6700_pciedma_ld64(a + 0x10);
                nent++;
                if (e[i].kind == A6700_PCIEDMA_KIND_END) {
                    parsed = true;
                    n = i;
                    break;
                }
            }
        }
    }

    if (cp->dmatx && cp->stage >= 3 && q == A6700_PCIEDMA_CP_QUEUE) {
        /*
         * cp-dmatx=on: the icdt OSD transfer.  The flag-off / stage-<3
         * verdict for q=5 stays the q!=0 refusal below, byte for byte.
         */
        return a6700_pciedma_dmatx_issue(s, bank, q, base, cmd);
    }
    if (q != 0) {
        why = "q != 0: not pcie-if (A5/B3)";
    } else if (cmd != A6700_PCIEDMA_CMD_LIST) {
        why = "plain copy or unknown command (A4/B2)";
    } else if (!parsed) {
        why = "list outside DRAM or not terminated by a kind-6 link";
    } else if (bank == 0 && n == 3) {
        /* A1/A2: slot, tail, flag of one window of one ring page */
        unsigned pg0, pg1, pg2;
        uint32_t w0, w1, w2;

        if (e[0].kind != A6700_PCIEDMA_KIND_COPY ||
            e[1].kind != A6700_PCIEDMA_KIND_COPY ||
            e[2].kind != A6700_PCIEDMA_KIND_CONST || e[0].len != 0x20 ||
            e[1].len != 4 || e[2].len != 4) {
            why = "A4: bank A 3-segment list is not {1,1,9} x {0x20,4,4}";
        } else if (!a6700_cp_page_of(e[0].dst, &pg0, &w0) ||
                   !a6700_cp_page_of(e[1].dst, &pg1, &w1) ||
                   !a6700_cp_page_of(e[2].dst, &pg2, &w2)) {
            why = "A4: bank A dst is not in a ring page";
        } else {
            bool high = w0 >= A6700_CP_SLOTS;
            uint32_t win = high ? A6700_CP_SLOTS : 0;
            int slot = a6700_cp_slot_index(w0 - win);

            if (pg1 != pg0 || pg2 != pg0 || w1 != win + A6700_CP_LOW_TAIL ||
                w2 != win + A6700_CP_LOW_DONE || slot < 0) {
                why = "A4: dsts are not slot/tail/flag of one window";
            } else if (!a6700_pciedma_in_ram(s, e[0].src, 0x20) ||
                       !a6700_pciedma_in_ram(s, e[1].src, 4) ||
                       !a6700_pciedma_in_ram(s, e[2].src, 4)) {
                why = "A4: bank A src outside AP DRAM";
            } else {
                uint8_t *sh = cp->pg[pg0].shadow;
                uint8_t buf[0x20];

                for (i = 0; i < 3; i++) {
                    address_space_rw(&address_space_memory, e[i].src,
                                     MEMTXATTRS_UNSPECIFIED, buf, e[i].len,
                                     false);
                    memcpy(sh + (e[i].dst - A6700_CP_RING0_PA -
                                 pg0 * A6700_CP_PAGE_SIZE), buf, e[i].len);
                }
                route = high ? "A1 AP send -> shadow HIGH window"
                             : "A2 AP receive-ack -> shadow LOW window";
                if (high) {
                    a6700_st_log(s, slot, e[0].src);   /* log-only, opt-in */
                }
            }
        }
    } else if (bank == 0) {
        why = "A3/A4: bank A single/other shape (sync write-back not modelled)";
    } else if (n == 1 && e[0].kind == A6700_PCIEDMA_KIND_CONST) {
        /* B1: pull a stub payload into AP DRAM */
        uint64_t off;
        unsigned pg = 0, k = 0;
        A6700CpMsg *m = NULL;

        if (e[0].src >= A6700_CP_POOL_BASE &&
            e[0].src < A6700_CP_POOL_BASE + A6700_CP_NPAGES *
                       A6700_CP_POOL_SLICE) {
            pg = (e[0].src - A6700_CP_POOL_BASE) / A6700_CP_POOL_SLICE;
            off = (e[0].src - A6700_CP_POOL_BASE) % A6700_CP_POOL_SLICE;
            k = off / A6700_CP_MSG_BUF;
            if (k < A6700_CP_MSG_N && off % A6700_CP_MSG_BUF == 0 &&
                cp->pg[pg].msg[k].used) {
                m = &cp->pg[pg].msg[k];
            }
        }
        if (!m) {
            why = "B2: bank B src is not an in-flight CP payload";
        } else if (e[0].len == 0 || e[0].len > m->len) {
            why = "B2: bank B len exceeds the in-flight message";
        } else if (!a6700_pciedma_in_ram(s, e[0].dst, e[0].len)) {
            why = "B2: bank B dst outside AP DRAM";
        } else {
            address_space_rw(&address_space_memory, e[0].dst,
                             MEMTXATTRS_UNSPECIFIED, m->data, e[0].len, true);
            m->pulled = true;
            cp->pulls++;
            route = "B1 CP payload pool -> AP DRAM";
        }
    } else {
        why = "B2: bank B shape is not {9,6}";
    }

    if (why) {
        a6700_pciedma_peer_log(s, bank, q, cmd, e, nent, why, false);
        return false;
    }
    a6700_pciedma_peer_log(s, bank, q, cmd, e, nent, route, true);
    if (!s->copy_logged) {
        s->copy_logged = true;
        error_printf("a6700-pciedma: first copy q=%u len=%u src=%" PRIx64
                     " dst=%" PRIx64 " (peer route: %s)\n", q, e[0].len,
                     e[0].src, e[0].dst, route);
    }
    return true;
}

/* ------------------------------------------------------------------------- */
/* cp-link=<chardev id>: the typed AP <-> CP link endpoint                    */
/* ------------------------------------------------------------------------- */

static void a6700_pciedma_link_read_resp(A6700Pciedma *s, uint32_t id,
                                         uint16_t status, const uint8_t *data,
                                         uint32_t len);

struct A6700LinkChardev {
    CharBackend chr;
    A6700CpStub *stub;
    A6700Pciedma *dma;
    A6700LinkBackend link;
    uint8_t rx[A6700_LINK_RX_MAX];
    size_t rx_len;
    uint32_t tx_seq, rx_seq;
    bool opened, hello_sent, ready, failed;
    unsigned writes_in, writes_out, reads_out, bells_in, errors;
    /*
     * Bounded outbound backlog (A6700_LINK_TXQ_MAX).  All send sites run
     * under the BQL (vCPU MMIO writes, this endpoint's read/event handlers
     * and the drain timer), so the backlog needs no lock of its own.
     */
    QEMUTimer *tx_timer;
    uint8_t txq[A6700_LINK_TXQ_MAX];
    size_t txq_len;             /* bytes the peer has not taken yet */
    unsigned txq_frames;        /* frames ever buffered (log counter) */
    unsigned txq_overflows;    /* frames refused at the bound */
    /* one pending outbound WRITE batch (parts, then their bytes) */
    unsigned nparts;
    uint64_t part_pa[A6700_LINK_MAX_PARTS];
    uint32_t part_len[A6700_LINK_MAX_PARTS];
    uint8_t tx_data[A6700_LINK_MAX_PAYLOAD];
    size_t tx_len;
    uint32_t next_read_id;
    /*
     * E9413 pair snapshots (cp-link-snap=on).  `resume` is set by the load of a snapshot: the
     * next CHR_EVENT_OPENED reconnects the restored endpoint (sequence numbers kept, no HELLO).
     */
    bool snap;
    bool resume;
    uint32_t snap_marker;
};

static void a6700_link_fail(A6700LinkChardev *l, const char *why);

/*
 * F-142: the outbound backlog bytes and the POLLOUT watch tag.  The machine
 * has one link endpoint, so these are file statics; keeping them out of
 * A6700LinkChardev keeps the raw snapshot blob layout of rung e9590.  The
 * backlog is empty at every snapshot (a6700_link_quiescent), so nothing of
 * it needs saving.  l->txq_len mirrors a6700_link_txq_buf->len.
 */
static GByteArray *a6700_link_txq_buf;
static guint a6700_link_tx_watch;

static void a6700_link_txq_clear(A6700LinkChardev *l)
{
    if (a6700_link_txq_buf) {
        g_byte_array_set_size(a6700_link_txq_buf, 0);
    }
    if (a6700_link_tx_watch) {
        g_source_remove(a6700_link_tx_watch);
        a6700_link_tx_watch = 0;
    }
    l->txq_len = 0;
}

/*
 * Park `len` bytes of a frame the peer has not taken yet.  Returns false at
 * the bound: the caller fails the link visibly (the frame is refused, not
 * dropped silently, and the guest's DMA issue takes its error path).
 */
static bool a6700_link_txq_push(A6700LinkChardev *l, const uint8_t *frame,
                                uint32_t len)
{
    if (l->txq_len + len > A6700_LINK_TXQ_BOUND) {
        return false;
    }
    if (!a6700_link_txq_buf) {
        a6700_link_txq_buf = g_byte_array_new();
    }
    g_byte_array_append(a6700_link_txq_buf, frame, len);
    l->txq_len = a6700_link_txq_buf->len;
    l->txq_frames++;
    if (l->txq_frames <= 8 || l->txq_frames % 100 == 0) {
        error_printf("a6700-cp-link: peer is not taking bytes: frame "
                     "buffered (%zu bytes pending, %u buffered so far)\n",
                     l->txq_len, l->txq_frames);
    }
    return true;
}

static gboolean a6700_link_txq_writable(void *do_not_use, GIOCondition cond,
                                        void *opaque);

/*
 * Retry the backlog; never blocks, never drops, never reorders (bytes leave
 * from the head only).  Called from the send path, the virtual-clock timer
 * and the host POLLOUT watch.  The watch is a main-loop source, so the
 * backlog also drains while the vCPUs are stopped (F-142); draining only
 * moves bytes the guest has already handed over into the socket and changes
 * no guest-visible state.
 */
static void a6700_link_txq_drain(A6700LinkChardev *l)
{
    while (l->txq_len && !l->failed && l->opened) {
        int n = qemu_chr_fe_write(&l->chr, a6700_link_txq_buf->data,
                                  l->txq_len);

        if (n <= 0) {
            break;              /* EAGAIN, or the chardev died (CLOSED follows) */
        }
        g_byte_array_remove_range(a6700_link_txq_buf, 0, n);
        l->txq_len = a6700_link_txq_buf->len;
    }
    if (l->txq_len && !l->failed && l->opened) {
        timer_mod(l->tx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  A6700_LINK_TX_RETRY_NS);
        if (!a6700_link_tx_watch) {
            a6700_link_tx_watch = qemu_chr_fe_add_watch(
                &l->chr, G_IO_OUT | G_IO_HUP, a6700_link_txq_writable, l);
        }
    }
}

static gboolean a6700_link_txq_writable(void *do_not_use, GIOCondition cond,
                                        void *opaque)
{
    a6700_link_tx_watch = 0;            /* G_SOURCE_REMOVE below; drain re-adds */
    a6700_link_txq_drain(opaque);
    return G_SOURCE_REMOVE;
}

static void a6700_link_txq_tick(void *opaque)
{
    a6700_link_txq_drain(opaque);
}

static bool a6700_link_send(A6700LinkChardev *l, uint8_t type,
                            const uint8_t *body, uint32_t len)
{
    uint8_t frame[A6700_LINK_RX_MAX];
    uint32_t total;
    int n;

    if (l->failed || !l->opened || len > A6700_LINK_MAX_PAYLOAD) {
        return false;
    }
    stw_le_p(frame + 0, A6700_LINK_MAGIC);
    frame[2] = A6700_LINK_VERSION;
    frame[3] = type;
    stw_le_p(frame + 4, 0);                       /* flags: none set */
    stw_le_p(frame + 6, A6700_LINK_HEADER_SIZE);
    stl_le_p(frame + 8, l->tx_seq);
    stl_le_p(frame + 12, len);
    memcpy(frame + A6700_LINK_HEADER_SIZE, body, len);
    total = A6700_LINK_HEADER_SIZE + len;

    /*
     * Non-blocking write path.  qemu_chr_fe_write returns whatever the
     * socket took; a short or refused write parks the rest in the bounded
     * backlog and the drain timer retries it.  The old qemu_chr_fe_write_all
     * waited here (g_usleep(100) retries under the BQL), so a peer that
     * stopped reading froze the VM; now the worst case is a visible link
     * failure at A6700_LINK_TXQ_BOUND bytes of backlog.
     */
    if (l->txq_len) {
        /* Keep the stream in order: never write past a buffered frame. */
        if (!a6700_link_txq_push(l, frame, total)) {
            goto overflow;
        }
    } else {
        n = qemu_chr_fe_write(&l->chr, frame, total);
        if (n < 0) {
            n = 0;               /* EAGAIN: the whole frame is buffered */
        }
        if (n != (int)total && !a6700_link_txq_push(l, frame + n, total - n)) {
            goto overflow;
        }
    }
    l->tx_seq++;
    a6700_runctl_event_g("link-tx", A6700_RC_PROGRESS);
    a6700_tbbarrier_note_tx();          /* P-003b: this epoch had link traffic */
    if (l->txq_len) {
        a6700_link_txq_drain(l);
    }
    return true;

overflow:
    l->txq_overflows++;
    error_printf("a6700-cp-link: outbound backlog is full (%zu of %d bytes "
                 "pending, overflow %u): the %u-byte %s frame is refused and "
                 "the link is closed; the guest's DMA issue takes its error "
                 "bit\n", l->txq_len, A6700_LINK_TXQ_BOUND, l->txq_overflows,
                 total, type == A6700_LINK_F_HELLO ? "HELLO" :
                 type == A6700_LINK_F_ACK ? "ACK" :
                 type == A6700_LINK_F_WRITE ? "WRITE" :
                 type == A6700_LINK_F_READ_REQ ? "READ_REQ" :
                 type == A6700_LINK_F_BELL ? "BELL" : "ERROR");
    l->failed = true;
    l->rx_len = 0;
    return false;
}

static void a6700_link_send_error(A6700LinkChardev *l, const char *why)
{
    uint8_t body[4 + 120];
    size_t n = strlen(why);

    if (n > sizeof(body) - 4) {
        n = sizeof(body) - 4;
    }
    stw_le_p(body + 0, 1);                        /* [A] code 1: protocol */
    stw_le_p(body + 2, n);
    memcpy(body + 4, why, n);
    a6700_link_send(l, A6700_LINK_F_ERROR, body, 4 + n);
}

/*
 * All-or-nothing application of an inbound WRITE.  Each part is validated
 * against the same allow-list the cp-peer producer uses (a 32-byte slot or
 * the LOW/HIGH tail/flag word of one of the four AP ring pages, inside the
 * first MiB of AP DRAM); nothing is written when any part is refused.
 */
static bool a6700_link_apply_write(A6700LinkChardev *l, unsigned space,
                                   const uint8_t *p, size_t plen)
{
    A6700CpStub *stub = l->stub;
    const uint8_t *data;
    uint64_t pa[A6700_LINK_MAX_PARTS];
    uint32_t len[A6700_LINK_MAX_PARTS];
    uint32_t data_len = 0;
    unsigned i, n;

    if (plen < A6700_LINK_WRITE_HDR) {
        a6700_link_fail(l, "WRITE body shorter than 8 bytes");
        return false;
    }
    n = p[1];
    if (p[2] || p[3] || p[4] || p[5] || p[6] || p[7]) {
        a6700_link_fail(l, "WRITE reserved bytes are not zero");
        return false;
    }
    if (n < 1 || n > A6700_LINK_MAX_PARTS ||
        plen < A6700_LINK_WRITE_HDR + n * A6700_LINK_PART_SIZE) {
        a6700_link_fail(l, "WRITE part count/length is invalid");
        return false;
    }
    data = p + A6700_LINK_WRITE_HDR + n * A6700_LINK_PART_SIZE;
    for (i = 0; i < n; i++) {
        const uint8_t *e = p + A6700_LINK_WRITE_HDR + i * A6700_LINK_PART_SIZE;

        pa[i] = ldq_le_p(e);
        len[i] = ldl_le_p(e + 8);
        if (ldl_le_p(e + 12) != 0) {
            a6700_link_fail(l, "WRITE part reserved word is not zero");
            return false;
        }
        if (len[i] == 0 || len[i] > A6700_LINK_MAX_PAYLOAD ||
            data_len > A6700_LINK_MAX_PAYLOAD - len[i]) {
            a6700_link_fail(l, "WRITE part length is invalid");
            return false;
        }
        data_len += len[i];
    }
    if (A6700_LINK_WRITE_HDR + n * A6700_LINK_PART_SIZE + data_len != plen) {
        a6700_link_fail(l, "WRITE declares parts that do not match its body");
        return false;
    }
    if (space != A6700_LINK_SPACE_AP) {
        a6700_link_fail(l, "WRITE into a non-AP space is refused");
        return false;
    }
    for (i = 0; i < n; i++) {
        unsigned pg;
        uint32_t woff;

        if (!a6700_cp_ap_ram(stub, pa[i], len[i]) ||
            !a6700_cp_page_of(pa[i], &pg, &woff) ||
            woff + len[i] > A6700_CP_PAGE_SIZE ||
            !a6700_cp_peer_put_ok(woff, len[i])) {
            a6700_link_fail(l, "WRITE is outside the AP-page allow-list");
            return false;
        }
    }
    for (i = 0; i < n; i++) {
        unsigned pg;
        uint32_t woff;

        a6700_cp_page_of(pa[i], &pg, &woff);
        if (!a6700_cp_peer_put(stub, A6700_CP_RING0_PA +
                               pg * A6700_CP_PAGE_SIZE, woff,
                               data, len[i])) {
            a6700_link_fail(l, "WRITE application was refused");
            return false;
        }
        if (l->dma && len[i] == 0x20) {
            a6700_pciedma_pull_note(l->dma, pa[i], data, l->writes_in + 1);
        }
        data += len[i];
    }
    l->writes_in++;
    if (l->writes_in <= 8) {
        unsigned j;
        char hex[3 * 32 + 1];
        const uint8_t *first = p + A6700_LINK_WRITE_HDR +
                               n * A6700_LINK_PART_SIZE;
        unsigned shown = MIN(len[0], 32U);

        for (j = 0; j < shown; j++) {
            snprintf(hex + j * 3, 4, "%02x ", first[j]);
        }
        hex[shown * 3] = '\0';
        error_printf("a6700-cp-link: WRITE #%u space AP parts %u:", l->writes_in, n);
        for (j = 0; j < n; j++) {
            error_printf(" [PA 0x%" PRIx64 " len %u]", pa[j], len[j]);
        }
        error_printf(" first %u bytes: %s\n", shown, hex);
    }
    return true;
}

/*
 * cp-link-serve-pull=on (M6a, E9422 section 4; default off).  The AP request
 * slots this AP sent through the bank-A link route (A4 branch: a 32-byte slot
 * in a HIGH window, u64 payload address +0 in AP DRAM, u32 len +8, flag +20
 * == 1, [A] layout of E9395) are recorded; a CP READ_REQ in space AP_DRAM is
 * answered from AP DRAM only for an exact (addr, len) of such a slot, every
 * other one gets a READ_RESP with status 1 and no bytes.  File-static (one
 * AP machine per process) so the snapshot blobs keep their layout.
 */
#define A6700_SERVE_PULL_NREQ 64
static struct {
    bool on;
    struct {
        uint64_t addr;
        uint32_t len;
        uint64_t slot_pa;       /* CP-ring AP-mirror PA of the slot */
    } req[A6700_SERVE_PULL_NREQ];
    unsigned nreq;              /* total recorded; the table is a ring */
    unsigned served, refused;
} a6700_serve_pull;

/*
 * cp-link-serve-pull-split=on (E9465; default off, needs cp-link-serve-pull;
 * pairs with the CP's cp-link-peer-pull-split).  A READ_RESP frame carries at
 * most 0xFF8 data bytes, the guest send core up to 0x1000 (libmpr
 * mpr::capidtbl op 1 to 0x92850750 is exactly 0x1000).  With the flag a slot
 * of len 0xFF9..0x1000 is recorded too, and a READ_REQ is also served when it
 * is one chunk of such a slot on the exact 0xFF8 grid: offset k * 0xFF8 from
 * the slot address, len MIN(0xFF8, slot len - offset).  Anything else keeps
 * the status-1 refusal.  Not in the snapshot blob (layout unchanged).
 */
#define A6700_SERVE_PULL_SPLIT_MAX 0x1000U
static bool a6700_serve_pull_split;

static void a6700_serve_pull_note(A6700Pciedma *s, uint64_t slot_pa,
                                  const uint8_t *slot)
{
    uint64_t addr = ldq_le_p(slot);
    uint32_t len = ldl_le_p(slot + 8);
    uint32_t max = a6700_serve_pull_split ? A6700_SERVE_PULL_SPLIT_MAX
                                          : A6700_PULL_MAX_LEN;
    unsigned i;

    if (slot[20] != 1 || len == 0 || len > max ||
        !a6700_pciedma_in_ram(s, addr, len)) {
        return;
    }
    i = a6700_serve_pull.nreq++ % A6700_SERVE_PULL_NREQ;
    a6700_serve_pull.req[i].addr = addr;
    a6700_serve_pull.req[i].len = len;
    a6700_serve_pull.req[i].slot_pa = slot_pa;
    error_printf("a6700-serve-pull: AP request #%u published at CP ring 0x%"
                 PRIx64 ": AP DRAM 0x%" PRIx64 " len 0x%x dst 0x%08x src "
                 "0x%08x epoch=%" PRIu64 "\n", a6700_serve_pull.nreq - 1, slot_pa,
                 addr, len, ldl_le_p(slot + 12), ldl_le_p(slot + 16),
                 a6700_bar_epoch());
}

/* Answer one CP READ_REQ in space AP_DRAM (validated body in p). */
static void a6700_serve_pull_read(A6700LinkChardev *l, const uint8_t *p)
{
    uint8_t body[8 + A6700_LINK_MAX_PAYLOAD];
    uint32_t id = ldl_le_p(p), len = ldl_le_p(p + 16);
    uint64_t pa = ldq_le_p(p + 8);
    unsigned i, n = MIN(a6700_serve_pull.nreq, (unsigned)A6700_SERVE_PULL_NREQ);
    int match = -1;
    char *sha;

    for (i = 0; i < n; i++) {
        if (a6700_serve_pull.req[i].addr == pa &&
            a6700_serve_pull.req[i].len == len) {
            match = (int)i;
            break;
        }
    }
    /* E9465 split: one chunk of a 0xFF9..0x1000 slot on the exact 0xFF8 grid */
    for (i = 0; match < 0 && a6700_serve_pull_split && i < n; i++) {
        uint64_t a = a6700_serve_pull.req[i].addr;
        uint32_t sl = a6700_serve_pull.req[i].len;

        if (sl > A6700_PULL_MAX_LEN && pa >= a && pa - a < sl &&
            (pa - a) % A6700_PULL_MAX_LEN == 0 &&
            len == MIN(A6700_PULL_MAX_LEN, sl - (uint32_t)(pa - a))) {
            match = (int)i;
            error_printf("a6700-serve-pull: SPLIT READ_REQ id %u AP_DRAM 0x%"
                         PRIx64 " len 0x%x = chunk at offset 0x%x of AP "
                         "request #%u (len 0x%x)\n", id, pa, len,
                         (uint32_t)(pa - a), i, sl);
        }
    }
    stl_le_p(body + 0, id);
    if (match < 0 || len > A6700_LINK_MAX_PAYLOAD - 8 ||
        !a6700_cp_ap_ram(l->stub, pa, len)) {
        a6700_serve_pull.refused++;
        stw_le_p(body + 4, 1);                 /* status 1: refused */
        stw_le_p(body + 6, 0);
        if (!a6700_link_send(l, A6700_LINK_F_READ_RESP, body, 8)) {
            error_printf("a6700-serve-pull: refusal of READ_REQ id %u could "
                         "not be sent\n", id);
        }
        error_printf("a6700-serve-pull: REFUSE READ_REQ id %u AP_DRAM 0x%"
                     PRIx64 " len 0x%x: not an exact AP request slot of "
                     "this AP (%u recorded); READ_RESP status 1, no bytes "
                     "(refused %u)\n", id, pa, len, a6700_serve_pull.nreq,
                     a6700_serve_pull.refused);
        return;
    }
    address_space_rw(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED,
                     body + 8, len, false);
    stw_le_p(body + 4, 0);
    stw_le_p(body + 6, len);
    sha = g_compute_checksum_for_data(G_CHECKSUM_SHA256, body + 8, len);
    if (!a6700_link_send(l, A6700_LINK_F_READ_RESP, body, 8 + len)) {
        error_printf("a6700-serve-pull: READ_RESP id %u could not be sent; "
                     "the CP pull is unanswered\n", id);
        g_free(sha);
        return;
    }
    a6700_serve_pull.served++;
    error_printf("a6700-serve-pull: SERVE READ_REQ id %u AP_DRAM 0x%" PRIx64
                 " len 0x%x (AP request #%u, slot 0x%" PRIx64 ") -> READ_RESP "
                 "status 0 sha256 %s (served %u)\n", id, pa, len,
                 (unsigned)match, a6700_serve_pull.req[match].slot_pa, sha,
                 a6700_serve_pull.served);
    g_free(sha);
}

static void a6700_link_handle(A6700LinkChardev *l, uint8_t type, uint16_t flags,
                              uint32_t sequence, const uint8_t *p, uint32_t plen)
{
    A6700CpStub *stub = l->stub;

    (void)flags;
    if (sequence != l->rx_seq) {
        a6700_link_fail(l, "frame sequence is not the expected one");
        return;
    }
    l->rx_seq++;
    a6700_runctl_event_g("link-rx", A6700_RC_PROGRESS);

    if (type == A6700_LINK_F_HELLO) {
        uint32_t role, max_payload;

        if (l->hello_sent || plen != 8) {
            a6700_link_fail(l, "HELLO is repeated or malformed");
            return;
        }
        role = ldl_le_p(p);
        max_payload = ldl_le_p(p + 4);
        if (role != A6700_LINK_ROLE_CP ||
            max_payload < A6700_LINK_MIN_PAYLOAD ||
            max_payload > A6700_LINK_MAX_PAYLOAD) {
            a6700_link_fail(l, "HELLO role or payload bound is not accepted");
            return;
        }
        l->hello_sent = true;
        l->ready = true;
        error_printf("a6700-cp-link: handshake open (CP role, max payload %u)\n",
                     max_payload);
        return;
    }
    if (!l->ready) {
        a6700_link_fail(l, "frame before the HELLO handshake");
        return;
    }
    switch (type) {
    case A6700_LINK_F_ACK:
        if (plen != 8 || ldl_le_p(p) >= l->tx_seq) {
            a6700_link_fail(l, "ACK is malformed or names an unsent sequence");
        }
        return;
    case A6700_LINK_F_NACK:
        if (plen != 8) {
            a6700_link_fail(l, "NACK is malformed");
            return;
        }
        error_printf("a6700-cp-link: peer NACK sequence %u reason %u; link closed\n",
                     ldl_le_p(p), lduw_le_p(p + 4));
        l->failed = true;
        return;
    case A6700_LINK_F_ERROR:
        if (plen < 4 || lduw_le_p(p + 2) != plen - 4) {
            a6700_link_fail(l, "ERROR is malformed");
            return;
        }
        error_printf("a6700-cp-link: peer ERROR %u: %.*s; link closed\n",
                     lduw_le_p(p), (int)(plen - 4), (const char *)(p + 4));
        l->failed = true;
        return;
    case A6700_LINK_F_WRITE:
        a6700_link_apply_write(l, p[0], p, plen);
        return;
    case A6700_LINK_F_READ_REQ:
        if (a6700_serve_pull.on && plen == A6700_LINK_READ_REQ_SIZE &&
            p[4] == A6700_LINK_SPACE_AP_DRAM) {
            if (p[5] || p[6] || p[7] || ldl_le_p(p + 20) != 0 ||
                ldl_le_p(p + 16) == 0) {
                a6700_link_fail(l, "READ_REQ AP_DRAM reserved bytes or "
                                "length are invalid");
                return;
            }
            a6700_serve_pull_read(l, p);
            return;
        }
        a6700_link_fail(l, "READ_REQ from the peer is not served by the AP");
        return;
    case A6700_LINK_F_READ_RESP: {
        uint32_t id, len;

        if (plen < 8) {
            a6700_link_fail(l, "READ_RESP is shorter than 8 bytes");
            return;
        }
        id = ldl_le_p(p);
        len = lduw_le_p(p + 6);
        if (len != plen - 8) {
            a6700_link_fail(l, "READ_RESP length does not match its body");
            return;
        }
        if (!l->dma) {
            a6700_link_fail(l, "READ_RESP with no pciedma engine bound");
            return;
        }
        l->reads_out++;
        error_printf("a6700-cp-link: READ_RESP id %u status %u len %u "
                     "(read %u)\n", id, lduw_le_p(p + 4), len, l->reads_out);
        a6700_pciedma_link_read_resp(l->dma, id, lduw_le_p(p + 4), p + 8, len);
        return;
    }
    case A6700_LINK_F_BELL:
        if (plen != A6700_LINK_BELL_SIZE || p[0] > 1 ||
            (p[1] != 1 && p[1] != 2) || p[2] > 1 || p[3] != 0) {
            a6700_link_fail(l, "BELL body is invalid");
            return;
        }
        l->bells_in++;
        if (a6700_cp_bell_ch1_pin && p[0] == 1) {
            /* E9580: channel 1 is P17.3 (INTID 91); no latch, hold or watchdog */
            error_printf("a6700-cp-link: BELL ch %u kind %u level %u -> P17.3 "
                         "(INTID 91) (bell %u)\n", p[0], p[1], p[2],
                         l->bells_in);
            a6700_cp_bell_ch1_edge();
            return;
        }
        error_printf("a6700-cp-link: BELL ch %u kind %u level %u -> P17.4 "
                     "(bell %u)\n", p[0], p[1], p[2], l->bells_in);
        /*
         * E9577 cp-link-bell-pulse: a BELL before the handshake is latched;
         * a BELL on a held line is raised as a fresh edge (see the raise).
         */
        if ((a6700_cp_bell_pulse && !stub->handshake_pulsed) ||
            (!a6700_cp_bell_pulse && stub->bell_latch &&
             (stub->bell_high || !stub->handshake_pulsed))) {
            stub->bell_pending = true;
            stub->bells_latched++;
            if (stub->bells_latched <= 32 || stub->bells_latched % 100 == 0) {
                error_printf("a6700-cp: BELL latched (%s) (n %u)\n",
                             stub->bell_high ? "line high" : "handshake open",
                             stub->bells_latched);
            }
            return;
        }
        a6700_cp_peer_bell_raise(stub, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                                 true);
        return;
    default:
        a6700_link_fail(l, "unknown frame type");
        return;
    }
}

/* A malformed or contradictory frame is terminal for this connection. */
static void a6700_link_fail(A6700LinkChardev *l, const char *why)
{
    if (l->failed) {
        return;
    }
    l->errors++;
    error_printf("a6700-cp-link: ERROR: %s (error %u); no further frame is "
                 "applied\n", why, l->errors);
    a6700_link_send_error(l, why);
    l->failed = true;
    l->rx_len = 0;
}

static int a6700_link_can_read(void *opaque)
{
    A6700LinkChardev *l = opaque;

    return sizeof(l->rx) - l->rx_len;
}

static void a6700_link_read(void *opaque, const uint8_t *buf, int size)
{
    A6700LinkChardev *l = opaque;

    if (l->failed || size <= 0) {
        return;
    }
    if ((size_t)size > sizeof(l->rx) - l->rx_len) {
        a6700_link_fail(l, "receive buffer overflow");
        return;
    }
    memcpy(l->rx + l->rx_len, buf, size);
    l->rx_len += size;

    while (!l->failed && l->rx_len >= A6700_LINK_HEADER_SIZE) {
        const uint8_t *h = l->rx;
        uint16_t magic = lduw_le_p(h);
        uint8_t version = h[2];
        uint8_t type = h[3];
        uint16_t flags = lduw_le_p(h + 4);
        uint16_t header_len = lduw_le_p(h + 6);
        uint32_t sequence = ldl_le_p(h + 8);
        uint32_t payload_len = ldl_le_p(h + 12);
        size_t frame_len;

        if (magic != A6700_LINK_MAGIC) {
            a6700_link_fail(l, "frame magic is not 0x4C41");
            break;
        }
        if (version != A6700_LINK_VERSION) {
            a6700_link_fail(l, "frame version is not 1");
            break;
        }
        if (header_len != A6700_LINK_HEADER_SIZE) {
            a6700_link_fail(l, "frame header length is not 16");
            break;
        }
        if (flags & ~A6700_LINK_FLAG_MASK) {
            a6700_link_fail(l, "frame has unknown flag bits");
            break;
        }
        if (payload_len > A6700_LINK_MAX_PAYLOAD) {
            a6700_link_fail(l, "frame payload exceeds 4096 bytes");
            break;
        }
        frame_len = A6700_LINK_HEADER_SIZE + payload_len;
        if (l->rx_len < frame_len) {
            break;                 /* wait for the rest of the frame */
        }
        a6700_link_handle(l, type, flags, sequence,
                          l->rx + A6700_LINK_HEADER_SIZE, payload_len);
        if (!l->failed && (flags & A6700_LINK_FLAG_ACK_REQ) &&
            type != A6700_LINK_F_ACK) {
            uint8_t ack[8];

            stl_le_p(ack + 0, sequence);
            stl_le_p(ack + 4, 0);
            a6700_link_send(l, A6700_LINK_F_ACK, ack, sizeof(ack));
        }
        if (l->failed) {
            l->rx_len = 0;
            break;
        }
        memmove(l->rx, l->rx + frame_len, l->rx_len - frame_len);
        l->rx_len -= frame_len;
    }
    qemu_chr_fe_accept_input(&l->chr);
}

static void a6700_link_event(void *opaque, QEMUChrEvent event)
{
    A6700LinkChardev *l = opaque;

    if (event == CHR_EVENT_OPENED) {
        uint8_t hello[8];

        if (l->resume) {
            /* E9413: the harness reconnects a pair loaded from a snapshot (link quiescent) */
            l->resume = false;
            l->opened = true;
            error_printf("a6700-cp-link: chardev opened after a snapshot load: endpoint "
                         "restored (ready %d, tx_seq %u, rx_seq %u); no HELLO\n",
                         l->ready, l->tx_seq, l->rx_seq);
            return;
        }
        l->opened = true;
        l->failed = false;
        l->hello_sent = false;
        l->ready = false;
        l->rx_len = 0;
        if (l->txq_len) {
            error_printf("a6700-cp-link: discarding %zu stale backlog bytes "
                         "from the previous connection\n", l->txq_len);
            a6700_link_txq_clear(l);
        }
        l->tx_seq = 0;
        l->rx_seq = 0;
        l->next_read_id = 1;
        l->nparts = 0;
        l->tx_len = 0;
        stl_le_p(hello + 0, A6700_LINK_ROLE_AP);
        stl_le_p(hello + 4, A6700_LINK_MAX_PAYLOAD);
        error_printf("a6700-cp-link: chardev opened; sending HELLO (AP role, "
                     "max payload %u)\n", A6700_LINK_MAX_PAYLOAD);
        a6700_link_send(l, A6700_LINK_F_HELLO, hello, sizeof(hello));
    } else if (event == CHR_EVENT_CLOSED) {
        l->opened = false;
        l->ready = false;
        l->rx_len = 0;
        if (l->txq_len) {
            error_printf("a6700-cp-link: discarding %zu backlog bytes the "
                         "peer never took; the link is closed\n", l->txq_len);
            a6700_link_txq_clear(l);
        }
        error_printf("a6700-cp-link: chardev closed; the peer is no longer "
                     "ready\n");
    }
}

static bool a6700_link_write(void *opaque, unsigned space, uint64_t pa,
                             uint32_t len, const uint8_t *bytes)
{
    A6700LinkChardev *l = opaque;

    if (!l->opened || !l->ready || l->failed) {
        error_printf("a6700-cp-link: outbound write while the peer is not "
                     "ready; refused\n");
        return false;
    }
    if (space != A6700_LINK_SPACE_CP_RING &&
        space != A6700_LINK_SPACE_CP_POOL &&
        !(space == A6700_LINK_SPACE_CP_DRAM && a6700_icdt_dma_on)) {
        error_printf("a6700-cp-link: outbound write to space %u is not a "
                     "peer space; refused\n", space);
        return false;
    }
    if (l->nparts && (a6700_link_tx_space != space ||
                      space == A6700_LINK_SPACE_CP_DRAM)) {
        error_printf("a6700-cp-link: outbound write space %u cannot join a "
                     "half-built batch of space %u; refused\n", space,
                     a6700_link_tx_space);
        return false;
    }
    if (len == 0 || l->nparts >= A6700_LINK_MAX_PARTS ||
        len > A6700_LINK_MAX_PAYLOAD - l->tx_len) {
        error_printf("a6700-cp-link: outbound write of %u bytes does not fit "
                     "one WRITE frame; refused\n", len);
        return false;
    }
    a6700_link_tx_space = space;
    l->part_pa[l->nparts] = pa;
    l->part_len[l->nparts] = len;
    memcpy(l->tx_data + l->tx_len, bytes, len);
    l->tx_len += len;
    l->nparts++;
    return true;
}

static bool a6700_link_flush(void *opaque)
{
    A6700LinkChardev *l = opaque;
    uint8_t body[A6700_LINK_MAX_PAYLOAD];
    uint32_t body_len;
    bool ok = true;
    unsigned i;

    if (l->nparts == 0) {
        return true;
    }
    body_len = A6700_LINK_WRITE_HDR + l->nparts * A6700_LINK_PART_SIZE +
               l->tx_len;
    body[0] = a6700_link_tx_space;
    body[1] = l->nparts;
    memset(body + 2, 0, A6700_LINK_WRITE_HDR - 2);
    for (i = 0; i < l->nparts; i++) {
        uint8_t *e = body + A6700_LINK_WRITE_HDR + i * A6700_LINK_PART_SIZE;

        stq_le_p(e, l->part_pa[i]);
        stl_le_p(e + 8, l->part_len[i]);
        stl_le_p(e + 12, 0);
    }
    memcpy(body + A6700_LINK_WRITE_HDR +
           l->nparts * A6700_LINK_PART_SIZE, l->tx_data, l->tx_len);
    if (a6700_link_send(l, A6700_LINK_F_WRITE, body, body_len)) {
        l->writes_out++;
        if (l->writes_out <= 16 || (a6700_link_tx_space ==
                                    A6700_LINK_SPACE_CP_DRAM &&
                                    l->writes_out % 64 == 0)) {
            error_printf("a6700-cp-link: WRITE #%u to peer: parts %u bytes %zu\n",
                         l->writes_out, l->nparts, l->tx_len);
            for (i = 0; i < l->nparts; i++) {
                error_printf("a6700-cp-link:   part %u PA 0x%" PRIx64
                             " len %u\n", i, l->part_pa[i], l->part_len[i]);
            }
        }
    } else {
        ok = false;
    }
    l->nparts = 0;
    l->tx_len = 0;
    a6700_link_tx_space = A6700_LINK_SPACE_CP_RING;
    return ok;
}

static size_t a6700_link_backlog(void *opaque)
{
    A6700LinkChardev *l = opaque;

    return l->txq_len;
}

static bool a6700_link_read_req(void *opaque, uint32_t id, unsigned space,
                                uint64_t pa, uint32_t len)
{
    A6700LinkChardev *l = opaque;
    uint8_t body[A6700_LINK_READ_REQ_SIZE];

    if (space != A6700_LINK_SPACE_CP_RING &&
        space != A6700_LINK_SPACE_CP_POOL) {
        error_printf("a6700-cp-link: READ_REQ space %u is not a peer space; "
                     "refused\n", space);
        return false;
    }
    if (len == 0 || len > A6700_LINK_MAX_PAYLOAD) {
        error_printf("a6700-cp-link: READ_REQ length %u is outside 1..4096; "
                     "refused\n", len);
        return false;
    }
    stl_le_p(body + 0, id);
    body[4] = space;
    body[5] = body[6] = body[7] = 0;
    stq_le_p(body + 8, pa);
    stl_le_p(body + 16, len);
    stl_le_p(body + 20, 0);
    if (!a6700_link_send(l, A6700_LINK_F_READ_REQ, body, sizeof(body))) {
        return false;
    }
    error_printf("a6700-cp-link: READ_REQ id %u space %u PA 0x%" PRIx64
                 " len %u -> peer\n", id, space, pa, len);
    return true;
}

static void a6700_link_bell(void *opaque, unsigned ch)
{
    A6700LinkChardev *l = opaque;
    uint8_t body[A6700_LINK_BELL_SIZE] = { ch, 1, 1, 0 };

    a6700_link_send(l, A6700_LINK_F_BELL, body, sizeof(body));
}

static bool a6700_link_ready(void *opaque)
{
    A6700LinkChardev *l = opaque;

    return l->ready && !l->failed;
}

static const A6700LinkOps a6700_link_chardev_ops = {
    .name = "chardev",
    .write = a6700_link_write,
    .flush = a6700_link_flush,
    .read_req = a6700_link_read_req,
    .bell = a6700_link_bell,
    .ready = a6700_link_ready,
    .backlog = a6700_link_backlog,
};

static A6700LinkChardev *a6700_link_chardev_create(const char *id,
                                                   A6700CpStub *stub)
{
    A6700LinkChardev *l = g_new0(A6700LinkChardev, 1);
    Chardev *chr = qemu_chr_find(id);
    Error *err = NULL;

    if (!chr) {
        error_report("cp-link=%s: no chardev with that id "
                     "(add -chardev ...,id=%s)", id, id);
        exit(1);
    }
    l->stub = stub;
    l->link.ops = &a6700_link_chardev_ops;
    l->link.opaque = l;
    if (!qemu_chr_fe_init(&l->chr, chr, &err)) {
        error_report_err(err);
        exit(1);
    }
    qemu_chr_fe_set_handlers(&l->chr, a6700_link_can_read, a6700_link_read,
                             a6700_link_event, NULL, l, NULL, true);
    l->tx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, a6700_link_txq_tick, l);
    error_printf("a6700-cp-link: typed link backend on chardev '%s' "
                 "(HELLO/WRITE/READ_REQ/READ_RESP/BELL/ERROR)\n", id);
    return l;
}

static void a6700_link_chardev_bind_dma(A6700LinkChardev *l, void *dma)
{
    l->dma = dma;
}

/*
 * E9413 pair snapshots (cp-link-snap=on).  The endpoint may be saved only while the link is
 * quiescent: open and ready, not failed, no partial inbound frame, no outbound backlog, no
 * half-built WRITE batch and no bank-B pull waiting for its READ_RESP.  Anything else refuses
 * the save: the cp-link migration blocker, applied per save instead of per machine.  The
 * harness checks the frame-level side (equal sequence numbers on both ends, nothing held in
 * the bridge) before it asks for the save.
 */
#define A6700_LINK_SNAP_MARKER 0x41504c4bU   /* "APLK" */

static const char *a6700_link_quiescent(A6700LinkChardev *l)
{
    if (!l->opened || !l->ready || l->failed) {
        return "the link is not open and ready";
    }
    if (l->rx_len) {
        return "a partial inbound frame is buffered";
    }
    if (l->txq_len) {
        return "the outbound backlog is not empty";
    }
    if (l->nparts || l->tx_len) {
        return "a WRITE batch is half built";
    }
    if (l->dma && l->dma->link_pull.used) {
        return "a bank-B pull is waiting for its READ_RESP";
    }
    if (a6700_icdt.active) {
        return "an icdt-dma list is still leaving over the link";
    }
    return NULL;
}

static int a6700_link_snap_pre_save(void *opaque)
{
    A6700LinkChardev *l = opaque;
    const char *why = a6700_link_quiescent(l);

    if (why) {
        error_report("a6700-cp-link: refusing the snapshot: %s (tx_seq %u rx_seq %u "
                     "rx_len %zu txq_len %zu nparts %u)", why, l->tx_seq, l->rx_seq,
                     l->rx_len, l->txq_len, l->nparts);
        return -EINVAL;
    }
    l->snap_marker = A6700_LINK_SNAP_MARKER;
    return 0;
}

static int a6700_link_snap_post_load(void *opaque, int version_id)
{
    A6700LinkChardev *l = opaque;

    if (l->snap_marker != A6700_LINK_SNAP_MARKER) {
        error_report("a6700-cp-link: snapshot control word 0x%08x is not 0x%08x; refusing "
                     "the load", l->snap_marker, A6700_LINK_SNAP_MARKER);
        return -EINVAL;
    }
    l->resume = true;    /* the next CHR_EVENT_OPENED reconnects, no HELLO */
    return 0;
}

static const VMStateDescription vmstate_a6700_link_ctl = {
    .name = "a6700-cp-link-ctl",
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = a6700_link_snap_pre_save,
    .post_load = a6700_link_snap_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(snap_marker, A6700LinkChardev),
        VMSTATE_END_OF_LIST()
    }
};

static void a6700_link_snap_register(A6700LinkChardev *l)
{
    /* the control section first: its pre_save refuses before any link byte is written */
    A6700SnapBlob *b;

    vmstate_register(NULL, 0, &vmstate_a6700_link_ctl, l);
    b = a6700_snap_register("a6700-cp-link", 0, l, sizeof(*l));
    a6700_snap_keep(b, A6700_SNAP_FIELD(A6700LinkChardev, chr));
    a6700_snap_keep(b, A6700_SNAP_FIELD(A6700LinkChardev, stub));
    a6700_snap_keep(b, A6700_SNAP_FIELD(A6700LinkChardev, dma));
    a6700_snap_keep(b, A6700_SNAP_FIELD(A6700LinkChardev, link));
    a6700_snap_keep(b, A6700_SNAP_FIELD(A6700LinkChardev, tx_timer));
    a6700_snap_keep(b, A6700_SNAP_FIELD(A6700LinkChardev, opened));   /* the live connection */
    a6700_snap_keep(b, A6700_SNAP_FIELD(A6700LinkChardev, snap));
    a6700_snap_keep(b, A6700_SNAP_FIELD(A6700LinkChardev, resume));
    a6700_snap_keep(b, A6700_SNAP_FIELD(A6700LinkChardev, snap_marker));
    a6700_snap_timer(b, l->tx_timer);
    l->snap = true;
}

/* Read-only machine property cp-link-status (QMP qom-get): one JSON object for the harness. */
static char *a6700_link_status_json(A6700LinkChardev *l)
{
    const char *why;

    if (!l) {
        return g_strdup("{\"link\":false}");
    }
    why = a6700_link_quiescent(l);
    return g_strdup_printf("{\"link\":true,\"snap\":%s,\"opened\":%s,\"ready\":%s,"
                           "\"failed\":%s,\"tx_seq\":%u,\"rx_seq\":%u,\"rx_len\":%zu,"
                           "\"txq_len\":%zu,\"nparts\":%u,\"resume\":%s,\"writes_in\":%u,"
                           "\"writes_out\":%u,\"reads_out\":%u,\"bells_in\":%u,"
                           "\"pull_outstanding\":%s,\"quiescent\":%s,\"why\":\"%s\"}",
                           l->snap ? "true" : "false", l->opened ? "true" : "false",
                           l->ready ? "true" : "false", l->failed ? "true" : "false",
                           l->tx_seq, l->rx_seq, l->rx_len, l->txq_len, l->nparts,
                           l->resume ? "true" : "false", l->writes_in, l->writes_out,
                           l->reads_out, l->bells_in,
                           (l->dma && l->dma->link_pull.used) ? "true" : "false",
                           why ? "false" : "true", why ? why : "");
}

/*
 * F17 (cp-link-bell): the AP's pcie-if rings the peer through the P18.9
 * (channel 0) / P18.8 (channel 1) output latch, one toggle per doorbell
 * (pcieif_set_interrupt, pcieif-ring-protocol.md 2: SET 0xF1030044 / CLR
 * 0xF1030048).  [O] the AP never calls the link BELL on its own.  [I] the
 * wire from that pin to the CP's INTID 290 (ch 0) / 289 (ch 1) is not declared
 * by any image; a toggle protocol needs a both-edge receiver, so every level
 * change sends one BELL frame.  A change while the peer is not ready is
 * counted and dropped, never queued.
 */
typedef struct A6700LinkBellWire {
    A6700LinkChardev *l;
    unsigned ch;
    uint32_t sent;
    uint32_t dropped;
    int last;                   /* reset re-drives the line low: not a toggle */
} A6700LinkBellWire;

static void a6700_link_bell_wire(void *opaque, int n, int level)
{
    A6700LinkBellWire *w = opaque;
    A6700LinkBackend *link = &w->l->link;

    if (!!level == w->last) {
        return;
    }
    w->last = !!level;
    if (!link->ops->ready(link->opaque)) {
        w->dropped++;
        error_printf("a6700-cp-link: AP doorbell P18.%u -> %d with the peer "
                     "not ready: no BELL (dropped %u)\n", w->ch ? 8 : 9,
                     level, w->dropped);
        return;
    }
    w->sent++;
    error_printf("a6700-cp-link: AP doorbell P18.%u -> %d: BELL ch %u -> peer "
                 "(sent %u)\n", w->ch ? 8 : 9, level, w->ch, w->sent);
    link->ops->bell(link->opaque, w->ch);
}

/* F-149: the wires, for the exit counters line (log only, never guest-visible). */
static A6700LinkBellWire *a6700_link_bell_wires[2];

static void a6700_link_bell_connect(DeviceState *gpio, A6700LinkChardev *l)
{
    unsigned ch;

    for (ch = 0; ch < 2; ch++) {
        A6700LinkBellWire *w = g_new0(A6700LinkBellWire, 1);

        w->l = l;
        w->ch = ch;
        a6700_link_bell_wires[ch] = w;
        if (l->snap) {
            /* E9413: the last level decides whether the next change is a toggle */
            a6700_snap_keep(a6700_snap_register("a6700-link-bell-wire", ch, w, sizeof(*w)),
                            A6700_SNAP_FIELD(A6700LinkBellWire, l));
        }
        qdev_connect_gpio_out_named(gpio, "out", 18 * A6700_GPIO_NPIN +
                                    (ch ? 8 : 9),
                                    qemu_allocate_irq(a6700_link_bell_wire, w,
                                                      0));
    }
}

/*
 * F-149: exact doorbell counters once at exit.  The throttled lines in the log
 * ("bell pulse" for n <= 50 or n % 100 == 0, "raised" for bells <= 32 or % 100)
 * are not event counts.  Log only: nothing here changes guest-visible state.
 * "pulses" restarts at 0 in each process; the other CP counters live in the
 * snapshot-saved stub and the link and are cumulative from the rung's first run.
 */
static Notifier a6700_cp_counters_notifier;
static A6700CpStub *a6700_cp_counters_stub;
static A6700LinkChardev *a6700_cp_counters_link;

static void a6700_cp_counters_exit(Notifier *n, void *data)
{
    A6700CpStub *s = a6700_cp_counters_stub;
    A6700LinkChardev *l = a6700_cp_counters_link;
    A6700LinkBellWire *w0 = a6700_link_bell_wires[0];
    A6700LinkBellWire *w1 = a6700_link_bell_wires[1];

    error_printf("a6700-cp-counters: pulses %u raises %u latched %u "
                 "reraised %u latch_clear %u bell_in %u bell_out %u "
                 "bell_out_dropped %u (pulses: this process only; others: "
                 "cumulative incl. restored snapshot)\n",
                 a6700_cp_bell_pulses, s->bells, s->bells_latched,
                 s->bells_reraised, s->bells_latch_clear, l->bells_in,
                 (w0 ? w0->sent : 0) + (w1 ? w1->sent : 0),
                 (w0 ? w0->dropped : 0) + (w1 ? w1->dropped : 0));
}

/*
 * The local backend: the same interface implemented over the in-process
 * A6700CpStub.  It exists so the routing layer can be exercised without a
 * chardev (and so the backend contract has a reference implementation); the
 * cp-peer machine option keeps its own richer producer path, which is checked
 * before this backend in a6700_pciedma_issue().
 */
typedef struct A6700LinkLocal {
    A6700CpStub *stub;
    A6700Pciedma *dma;
    A6700LinkBackend link;
} A6700LinkLocal;

static bool a6700_link_local_write(void *opaque, unsigned space, uint64_t pa,
                                   uint32_t len, const uint8_t *bytes)
{
    A6700LinkLocal *l = opaque;
    A6700CpStub *stub = l->stub;

    if (space == A6700_LINK_SPACE_AP) {
        unsigned pg;
        uint32_t woff;

        if (!a6700_cp_ap_ram(stub, pa, len) ||
            !a6700_cp_page_of(pa, &pg, &woff)) {
            return false;
        }
        return a6700_cp_peer_put(stub, A6700_CP_RING0_PA +
                                 pg * A6700_CP_PAGE_SIZE, woff, bytes, len);
    }
    if (space == A6700_LINK_SPACE_CP_RING && stub->peer) {
        unsigned pg;
        uint32_t woff;

        if (!a6700_cp_page_of(pa + A6700_LINK_CP_TO_AP_OFF, &pg, &woff) ||
            woff + len > A6700_CP_PAGE_SIZE) {
            return false;
        }
        memcpy(stub->pg[pg].shadow + woff, bytes, len);
        return true;
    }
    return false;
}

static bool a6700_link_local_flush(void *opaque)
{
    return true;
}

static bool a6700_link_local_read_req(void *opaque, uint32_t id,
                                      unsigned space, uint64_t pa, uint32_t len)
{
    A6700LinkLocal *l = opaque;
    A6700CpStub *stub = l->stub;
    A6700CpMsg *m = NULL;
    unsigned pg, k;
    uint64_t off;

    if (space != A6700_LINK_SPACE_CP_POOL ||
        pa < A6700_CP_POOL_BASE ||
        pa >= A6700_CP_POOL_BASE + A6700_CP_NPAGES * A6700_CP_POOL_SLICE) {
        return false;
    }
    pg = (pa - A6700_CP_POOL_BASE) / A6700_CP_POOL_SLICE;
    off = (pa - A6700_CP_POOL_BASE) % A6700_CP_POOL_SLICE;
    k = off / A6700_CP_MSG_BUF;
    if (k < A6700_CP_MSG_N && off % A6700_CP_MSG_BUF == 0 &&
        stub->pg[pg].msg[k].used && len <= stub->pg[pg].msg[k].len) {
        m = &stub->pg[pg].msg[k];
    }
    if (!m || !l->dma) {
        return false;
    }
    m->pulled = true;
    a6700_pciedma_link_read_resp(l->dma, id, 0, m->data, len);
    return true;
}

static void a6700_link_local_bell(void *opaque, unsigned ch)
{
    A6700LinkLocal *l = opaque;

    a6700_cp_peer_bell_raise(l->stub,
                             qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), true);
}

static bool a6700_link_local_ready(void *opaque)
{
    A6700LinkLocal *l = opaque;

    return l->stub->peer && l->stub->handshake_pulsed;
}

static const A6700LinkOps a6700_link_local_ops = {
    .name = "local-cp-stub",
    .write = a6700_link_local_write,
    .flush = a6700_link_local_flush,
    .read_req = a6700_link_local_read_req,
    .bell = a6700_link_local_bell,
    .ready = a6700_link_local_ready,
};

static A6700LinkBackend *a6700_link_local_create(A6700CpStub *stub,
                                                 A6700Pciedma *dma)
{
    A6700LinkLocal *l = g_new0(A6700LinkLocal, 1);

    l->stub = stub;
    l->dma = dma;
    l->link.ops = &a6700_link_local_ops;
    l->link.opaque = l;
    return &l->link;
}

/*
 * Bank A/B routing for the cp-link backend.  The validation mirrors the
 * cp-peer route word for word; only the transfer itself differs: a publish
 * becomes one WRITE frame with its three parts applied in order, and a
 * bank-B pull becomes a READ_REQ whose completion is deferred until the
 * READ_RESP bytes are written into AP DRAM.
 */
static bool a6700_pciedma_parse_list(A6700Pciedma *s, hwaddr base,
                                     A6700PciedmaEnt *e, unsigned *n)
{
    uint64_t list = a6700_pciedma_reg64(s, base + 0x1C);
    unsigned i;

    if (!a6700_pciedma_in_ram(s, list, A6700_PCIEDMA_LIST_ENTRY *
                              A6700_PCIEDMA_LIST_MAX)) {
        return false;
    }
    for (i = 0; i < A6700_PCIEDMA_LIST_MAX; i++) {
        uint64_t a = list + (uint64_t)i * A6700_PCIEDMA_LIST_ENTRY;

        e[i].kind = a6700_pciedma_ld32(a);
        e[i].len = a6700_pciedma_ld32(a + 0x04);
        e[i].src = a6700_pciedma_ld64(a + 0x08);
        e[i].dst = a6700_pciedma_ld64(a + 0x10);
        if (e[i].kind == A6700_PCIEDMA_KIND_END) {
            *n = i;                /* entries before the terminator */
            return true;
        }
    }
    *n = A6700_PCIEDMA_LIST_MAX;
    return false;
}

static void a6700_pciedma_link_refuse(A6700Pciedma *s, unsigned bank,
                                      unsigned q, uint32_t cmd, const char *why,
                                      const A6700PciedmaEnt *e, unsigned n)
{
    unsigned i;

    s->link_refused++;
    if (s->link_refused > 64 && s->link_refused % 100 != 0) {
        return;
    }
    error_printf("a6700-pciedma: link REFUSE bank %c q=%u cmd=0x%x: %s "
                 "(refused #%u)", bank ? 'B' : 'A', q, cmd, why,
                 s->link_refused);
    for (i = 0; i < n; i++) {
        error_printf(" [kind %u len 0x%x src 0x%" PRIx64 " dst 0x%" PRIx64 "]",
                     e[i].kind, e[i].len, e[i].src, e[i].dst);
    }
    error_printf("\n");
}

/*
 * E9594 cp-link-icdt-dma: the AP dw-edma bank-A queue-5 list (icdt.ko,
 * pcidma_transfer_async channel 0, cmd 0x300) is hardware, not a message:
 * the engine reads AP DRAM and posts the bytes into CP memory.  The model
 * copies exactly the bytes the guest's own list names, as WRITE frames of
 * space CP_DRAM (CP PA = list dst - 0x8_0000_0000 [I]).  No CP register,
 * interrupt or reply is synthesised: the list's last data entry is kind 9 =
 * CB|LIE (local interrupt only, no remote-interrupt bit [I]), so the CP gets
 * no hardware event from the transfer itself; the AP guest rings the doorbell
 * (already modelled as a BELL frame) after its own done interrupt.
 * Completion order [A]: done bit 5 (INTID 198) is raised once the last frame
 * is handed to the in-order link, i.e. after the data is queued ahead of any
 * later BELL, like a posted write; it does not wait for the CP.
 * Anything that does not match the decoded shape stays a visible refusal.
 */
enum { A6700_ICDT_DONE, A6700_ICDT_WAIT, A6700_ICDT_FAIL };

static int a6700_icdt_pump(A6700Pciedma *s)
{
    A6700LinkBackend *link = s->link;
    uint8_t buf[A6700_ICDT_CHUNK];

    while (a6700_icdt.idx < a6700_icdt.n) {
        unsigned i = a6700_icdt.idx;
        uint32_t chunk = MIN(a6700_icdt.len[i] - a6700_icdt.off,
                             A6700_ICDT_CHUNK);
        uint64_t cp_pa = a6700_icdt.dst[i] - A6700_ICDT_OUT_BASE +
                         a6700_icdt.off;

        /*
         * F-142: no pacing on the host socket.  The engine posts the whole
         * list into the in-order link at issue time (the completion order
         * [A] above); the endpoint backlog holds what the socket has not
         * taken and drains on the main loop.  Pacing on the backlog made
         * the done-bit epoch depend on the host socket buffer size.
         */
        if (address_space_read(&address_space_memory,
                               a6700_icdt.src[i] + a6700_icdt.off,
                               MEMTXATTRS_UNSPECIFIED, buf, chunk) !=
            MEMTX_OK ||
            !link->ops->write(link->opaque, A6700_LINK_SPACE_CP_DRAM, cp_pa,
                              chunk, buf) ||
            !link->ops->flush(link->opaque)) {
            return A6700_ICDT_FAIL;
        }
        a6700_icdt.frames++;
        a6700_icdt.bytes += chunk;
        a6700_icdt.off += chunk;
        if (a6700_icdt.off == a6700_icdt.len[i]) {
            a6700_icdt.idx++;
            a6700_icdt.off = 0;
        }
    }
    return A6700_ICDT_DONE;
}

static void a6700_icdt_finish(A6700Pciedma *s, bool ok)
{
    a6700_icdt.active = false;
    if (ok) {
        a6700_icdt.transfers++;
    } else {
        a6700_icdt.refused++;
    }
    if (a6700_icdt.transfers + a6700_icdt.refused <= 16 ||
        (a6700_icdt.transfers + a6700_icdt.refused) % 100 == 0) {
        error_printf("a6700-pciedma: icdt-dma bank A q=%u: %s (transfer #%u, "
                     "%u data entries, %" PRIu64 " bytes and %u WRITE frames "
                     "in total)\n", A6700_ICDT_QUEUE,
                     ok ? "all list bytes handed to the link, done bit "
                          "raised" : "link refused a frame, error bit raised",
                     a6700_icdt.transfers + a6700_icdt.refused,
                     a6700_icdt.n, a6700_icdt.bytes, a6700_icdt.frames);
    }
}

static void a6700_icdt_tick(void *opaque)
{
    A6700Pciedma *s = opaque;
    int r;

    if (!a6700_icdt.active) {
        return;
    }
    r = a6700_icdt_pump(s);
    if (r == A6700_ICDT_WAIT) {
        timer_mod(a6700_icdt.timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  A6700_ICDT_RETRY_NS);
        return;
    }
    a6700_icdt_finish(s, r == A6700_ICDT_DONE);
    a6700_pciedma_complete(s, 0, r == A6700_ICDT_DONE ? BIT(A6700_ICDT_QUEUE) :
                                 BIT(16 + A6700_ICDT_QUEUE));
}

static bool a6700_icdt_issue(A6700Pciedma *s, uint32_t q, hwaddr base,
                             uint32_t cmd)
{
    A6700PciedmaEnt e[A6700_PCIEDMA_LIST_MAX];
    const char *why = NULL;
    uint64_t list, total = 0;
    unsigned n = 0, i;
    int r;

    memset(e, 0, sizeof(e));
    if (a6700_icdt.active) {
        why = "icdt-dma: a q=5 list is still leaving over the link";
        goto refuse;
    }
    if (!a6700_pciedma_parse_list(s, base, e, &n)) {
        why = "icdt-dma: list outside DRAM or not terminated by a kind-6 link";
        goto refuse;
    }
    list = a6700_pciedma_reg64(s, base + 0x1C);
    if (n < 1 || n > A6700_PCIEDMA_LIST_MAX - 1 ||
        a6700_pciedma_ld32(list + (uint64_t)n * A6700_PCIEDMA_LIST_ENTRY +
                           0x04) != 0) {
        why = "icdt-dma: not 1..3 data entries and a zero-length kind-6 link";
        goto refuse;
    }
    for (i = 0; i < n; i++) {
        uint32_t want = i + 1 == n ? A6700_PCIEDMA_KIND_CONST :
                                     A6700_PCIEDMA_KIND_COPY;

        if (e[i].kind != want || e[i].len == 0) {
            why = "icdt-dma: data entries are not {kind 1.., last kind 9} "
                  "with len > 0";
            goto refuse;
        }
        if (!a6700_pciedma_in_ram(s, e[i].src, e[i].len)) {
            why = "icdt-dma: a data entry source is outside AP DRAM";
            goto refuse;
        }
        if (e[i].dst < A6700_ICDT_OUT_BASE + A6700_ICDT_CP_LOW ||
            e[i].dst >= A6700_ICDT_OUT_BASE + A6700_ICDT_CP_HIGH ||
            e[i].len > A6700_ICDT_OUT_BASE + A6700_ICDT_CP_HIGH - e[i].dst) {
            why = "icdt-dma: a data entry destination is outside the CP "
                  "window 0x1B800000..0x3FFFFFFF behind the 0x8_0000_0000 "
                  "outbound base";
            goto refuse;
        }
        total += e[i].len;
    }
    if (total > A6700_ICDT_MAX_TOTAL) {
        why = "icdt-dma: list total is larger than 0x400000 bytes";
        goto refuse;
    }
    a6700_icdt.n = n;
    a6700_icdt.idx = 0;
    a6700_icdt.off = 0;
    for (i = 0; i < n; i++) {
        a6700_icdt.kind[i] = e[i].kind;
        a6700_icdt.len[i] = e[i].len;
        a6700_icdt.src[i] = e[i].src;
        a6700_icdt.dst[i] = e[i].dst;
    }
    if (!a6700_icdt.timer) {
        a6700_icdt.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, a6700_icdt_tick,
                                        s);
    }
    a6700_icdt.active = true;
    r = a6700_icdt_pump(s);
    if (r == A6700_ICDT_WAIT) {
        /* the link backlog is not empty: the timer sends the rest, then completes */
        a6700_icdt.defer_issue = true;
        timer_mod(a6700_icdt.timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  A6700_ICDT_RETRY_NS);
        return true;
    }
    a6700_icdt_finish(s, r == A6700_ICDT_DONE);
    return r == A6700_ICDT_DONE;      /* the issue tail sets bit 5, or 16+5 */

refuse:
    a6700_pciedma_link_refuse(s, 0, q, cmd, why, e, n);
    return false;
}

static bool a6700_pciedma_link_issue(A6700Pciedma *s, unsigned bank,
                                     uint32_t q, hwaddr base, uint32_t cmd)
{
    A6700LinkBackend *link = s->link;
    A6700PciedmaEnt e[A6700_PCIEDMA_LIST_MAX];
    unsigned n = 0, i;
    const char *why = NULL;

    memset(e, 0, sizeof(e));
    if (!link || !link->ops->ready(link->opaque)) {
        a6700_pciedma_link_refuse(s, bank, q, cmd,
                                  "the cp-link peer is not ready", e, n);
        return false;
    }
    if (a6700_icdt_dma_on && bank == 0 && q == A6700_ICDT_QUEUE &&
        cmd == A6700_PCIEDMA_CMD_LIST) {
        /* E9594: the AP -> CP icdt list; every other (bank, q, cmd) keeps the refusal below */
        return a6700_icdt_issue(s, q, base, cmd);
    }
    if (q != 0) {
        why = "q != 0: not pcie-if (A5/B3)";
        /*
         * E9552 diagnostic, log only: the refused list is parsed so the
         * refusal line shows its entries (kind, len, src, dst).  Nothing is
         * written, queued, acknowledged or completed, and the verdict, the
         * error bit and the refusal count are unchanged.
         */
        if (cmd == A6700_PCIEDMA_CMD_LIST) {
            (void)a6700_pciedma_parse_list(s, base, e, &n);
        }
    } else if (cmd != A6700_PCIEDMA_CMD_LIST) {
        why = "plain copy or unknown command (A4/B2)";
    } else if (!a6700_pciedma_parse_list(s, base, e, &n)) {
        why = "list outside DRAM or not terminated by a kind-6 link";
    } else if (bank == 0 && n == 3) {
        unsigned pg0, pg1, pg2;
        uint32_t w0, w1, w2;
        bool high;
        uint32_t win;
        int slot;

        why = "A4: bank A 3-segment list is not {1,1,9} x {0x20,4,4}";
        if (e[0].kind != A6700_PCIEDMA_KIND_COPY ||
            e[1].kind != A6700_PCIEDMA_KIND_COPY ||
            e[2].kind != A6700_PCIEDMA_KIND_CONST || e[0].len != 0x20 ||
            e[1].len != 4 || e[2].len != 4) {
            goto refuse;
        }
        why = "A4: bank A dst is not in a ring page";
        if (!a6700_cp_page_of(e[0].dst, &pg0, &w0) ||
            !a6700_cp_page_of(e[1].dst, &pg1, &w1) ||
            !a6700_cp_page_of(e[2].dst, &pg2, &w2)) {
            goto refuse;
        }
        high = w0 >= A6700_CP_SLOTS;
        win = high ? A6700_CP_SLOTS : 0;
        slot = a6700_cp_slot_index(w0 - win);
        why = "A4: dsts are not slot/tail/flag of one window";
        if (pg1 != pg0 || pg2 != pg0 || w1 != win + A6700_CP_LOW_TAIL ||
            w2 != win + A6700_CP_LOW_DONE || slot < 0) {
            goto refuse;
        }
        why = "A4: bank A src outside AP DRAM";
        if (!a6700_pciedma_in_ram(s, e[0].src, 0x20) ||
            !a6700_pciedma_in_ram(s, e[1].src, 4) ||
            !a6700_pciedma_in_ram(s, e[2].src, 4)) {
            goto refuse;
        }
        /*
         * Slot, tail and flag are buffered and flushed as one WRITE: the
         * peer applies them in this order, so it never observes a descriptor
         * without its tail/flag.
         */
        for (i = 0; i < 3; i++) {
            uint8_t buf[0x20];
            uint64_t pa = e[i].dst - A6700_LINK_CP_TO_AP_OFF;

            address_space_rw(&address_space_memory, e[i].src,
                             MEMTXATTRS_UNSPECIFIED, buf, e[i].len, false);
            if (pa < 0x03F80000ULL || pa >= 0x04000000ULL ||
                !link->ops->write(link->opaque, A6700_LINK_SPACE_CP_RING,
                                  pa, e[i].len, buf)) {
                why = "A4: link backend refused a buffered part";
                goto refuse;
            }
        }
        if (!link->ops->flush(link->opaque)) {
            why = "A4: link backend refused the WRITE frame";
            goto refuse;
        }
        error_printf("a6700-pciedma: link route bank A q=%u cmd=0x%x: A1 AP "
                     "send -> CP ring %s window page %u slot %d epoch=%" PRIu64
                     "\n", q, cmd, high ? "HIGH" : "LOW", pg0, slot,
                     a6700_bar_epoch());
        if (a6700_serve_pull.on && high) {
            uint8_t sl[0x20];

            /* the slot bytes the WRITE just carried (same AP DRAM source) */
            address_space_rw(&address_space_memory, e[0].src,
                             MEMTXATTRS_UNSPECIFIED, sl, sizeof(sl), false);
            a6700_serve_pull_note(s, e[0].dst, sl);
        }
        if (!s->copy_logged) {
            s->copy_logged = true;
            error_printf("a6700-pciedma: first copy q=%u len=%u src=%" PRIx64
                         " dst=%" PRIx64 " (link route)\n", q, e[0].len,
                         e[0].src, e[0].dst);
        }
        return true;
    } else if (bank == 0) {
        why = "A3/A4: bank A single/other shape (sync write-back not modelled)";
    } else if (n == 1 && e[0].kind == A6700_PCIEDMA_KIND_CONST) {
        unsigned space, pg;
        uint64_t pa;
        uint32_t woff;

        if (s->link_pull.used) {
            why = "B2: a bank-B pull is already outstanding";
            goto refuse;
        }
        s->pull_valid = false;
        if (e[0].src >= A6700_CP_POOL_BASE &&
            e[0].src < A6700_CP_POOL_BASE + A6700_CP_NPAGES *
                       A6700_CP_POOL_SLICE) {
            space = A6700_LINK_SPACE_CP_POOL;
            pa = e[0].src;
        } else if (a6700_cp_page_of(e[0].src, &pg, &woff)) {
            space = A6700_LINK_SPACE_CP_RING;
            pa = e[0].src - A6700_LINK_CP_TO_AP_OFF;
        } else if (s->pull_on) {
            /*
             * cp-link-pull=on (M5): a CP address is pullable only inside a
             * descriptor the CP itself wrote into the AP ring in this run,
             * and inside the CP DRAM map.
             */
            int d;

            if (e[0].len == 0 || e[0].len > A6700_PULL_MAX_LEN ||
                e[0].src >= A6700_PULL_CP_DRAM_SIZE ||
                e[0].len > A6700_PULL_CP_DRAM_SIZE - e[0].src) {
                why = "B2: pull src/len outside the CP DRAM map or 1..0xff8";
                goto refuse;
            }
            d = a6700_pciedma_pull_find(s, e[0].src, e[0].len);
            if (d < 0) {
                why = "B2: pull src/len is not inside a CP-announced descriptor";
                goto refuse;
            }
            space = A6700_LINK_SPACE_CP_POOL;
            pa = e[0].src;
            s->pull_valid = true;
            s->pull_src = e[0].src;
            s->pull_desc_idx = (unsigned)d;
        } else {
            why = "B2: bank B src is neither the CP pool nor a CP ring page";
            goto refuse;
        }
        if (e[0].len == 0 || e[0].len > A6700_PCIEDMA_MAX_COPY) {
            why = "B2: bank B len is outside 1..0x100000";
            s->pull_valid = false;
            goto refuse;
        }
        if (!a6700_pciedma_in_ram(s, e[0].dst, e[0].len)) {
            why = "B2: bank B dst outside AP DRAM";
            s->pull_valid = false;
            goto refuse;
        }
        s->link_pull.used = true;
        s->link_pull.id = ++s->link_read_id;
        s->link_pull.q = q;
        s->link_pull.dst = e[0].dst;
        s->link_pull.len = e[0].len;
        if (!link->ops->read_req(link->opaque, s->link_pull.id, space, pa,
                                 e[0].len)) {
            s->link_pull.used = false;
            s->pull_valid = false;
            why = "B2: link backend refused the READ_REQ";
            goto refuse;
        }
        error_printf("a6700-pciedma: link bank B pull id %u q=%u len 0x%x "
                     "awaiting READ_RESP\n", s->link_pull.id, q, e[0].len);
        if (s->pull_valid) {
            struct A6700PullDesc *d = &s->pull_desc[s->pull_desc_idx %
                                               ARRAY_SIZE(s->pull_desc)];

            error_printf("a6700-pull: REQUEST id %u CP addr 0x%" PRIx64
                         " len 0x%x dst 0x%" PRIx64 " validated against "
                         "descriptor #%u {addr 0x%" PRIx64 " len 0x%x, CP WRITE "
                         "#%u, slot AP PA 0x%" PRIx64 "} (%s)\n",
                         s->link_pull.id, e[0].src, e[0].len, e[0].dst,
                         s->pull_desc_idx, d->addr, d->len, d->write_no,
                         d->slot_pa, (e[0].src == d->addr && e[0].len == d->len)
                         ? "exact" : "contained");
            if (s->pull_defer) {
                s->pull_defer_issue = true;
            }
        }
        if (s->defer_all) {
            /* E9417 #1: pool, ring-page and descriptor pulls all wait for READ_RESP */
            s->pull_defer_issue = true;
            error_printf("a6700-pull: defer-all: QUEUED id %u (space %u): bank "
                         "B done bit %u withheld until READ_RESP\n",
                         s->link_pull.id, (unsigned)space, q);
        }
        return true;
    } else {
        why = "B2: bank B shape is not {9,6}";
    }

refuse:
    a6700_pciedma_link_refuse(s, bank, q, cmd, why ? why : "unknown shape",
                              e, n);
    return false;
}

/*
 * Completion of one bank-B pull.  The bytes are copied into AP DRAM first;
 * only then is the transfer latched and the DMA IRQ raised, so the guest
 * cannot observe a completion before its payload exists.  A READ_RESP that
 * does not match the outstanding request (wrong id, non-zero status, wrong
 * length) frees the pull and sets the error bit 16+q: the guest sees a
 * failed transfer, never a fabricated success and never a silent drop
 * (docs/A6700_CP_LINK_AP.md 3.4).  A READ_RESP with no pull outstanding is
 * a late duplicate of an already-finished pull; nothing can be blamed for
 * it, so it is logged and ignored.
 */
static void a6700_pciedma_link_read_resp(A6700Pciedma *s, uint32_t id,
                                         uint16_t status, const uint8_t *data,
                                         uint32_t len)
{
    unsigned q;

    if (!s->link_pull.used) {
        error_printf("a6700-pciedma: READ_RESP id %u with no pull "
                     "outstanding; ignored\n", id);
        return;
    }
    q = s->link_pull.q;
    if (s->link_pull.id != id) {
        error_printf("a6700-pciedma: READ_RESP id %u does not match the "
                     "outstanding pull %u; error bit %u\n", id,
                     s->link_pull.id, 16 + q);
        goto refuse;
    }
    if (status != 0 || len != s->link_pull.len ||
        !a6700_pciedma_in_ram(s, s->link_pull.dst, len)) {
        error_printf("a6700-pciedma: READ_RESP id %u refused (status %u len "
                     "%u, expected %u); error bit %u\n", id, status, len,
                     s->link_pull.len, 16 + q);
        goto refuse;
    }
    address_space_rw(&address_space_memory, s->link_pull.dst,
                     MEMTXATTRS_UNSPECIFIED, (void *)data, len, true);
    s->link_pull.used = false;
    if (s->pull_valid) {
        char *sha = g_compute_checksum_for_data(G_CHECKSUM_SHA256, data, len);

        s->pull_valid = false;
        s->pull_done++;
        error_printf("a6700-pull: DONE #%u id %u CP addr 0x%" PRIx64 " len "
                     "0x%x -> AP DRAM 0x%" PRIx64 " sha256 %s (descriptor "
                     "#%u)\n", s->pull_done, id, s->pull_src, len,
                     s->link_pull.dst, sha, s->pull_desc_idx);
        g_free(sha);
    }
    if (!s->link_resp_logged) {
        char hex[3 * 16 + 1];
        unsigned i, shown = MIN(len, 16U);

        s->link_resp_logged = true;
        for (i = 0; i < shown; i++) {
            snprintf(hex + i * 3, 4, "%02x ", data[i]);
        }
        hex[shown * 3] = '\0';
        error_printf("a6700-pciedma: READ_RESP id %u -> AP DRAM 0x%" PRIx64
                     " len %u; bank B done bit %u; first %u bytes: %s\n",
                     id, s->link_pull.dst, len, q, shown, hex);
    } else {
        error_printf("a6700-pciedma: READ_RESP id %u -> AP DRAM 0x%" PRIx64
                     " len %u; bank B done bit %u\n", id, s->link_pull.dst,
                     len, q);
    }
    a6700_pciedma_complete(s, 1, BIT(q));
    return;

refuse:
    s->link_pull.used = false;
    if (s->pull_valid) {
        error_printf("a6700-pull: FAILED id %u CP addr 0x%" PRIx64 ": "
                     "READ_RESP refused, error bit %u\n", id, s->pull_src,
                     16 + q);
        s->pull_valid = false;
    }
    a6700_pciedma_complete(s, 1, BIT(16 + q));
}

static void a6700_pciedma_issue(A6700Pciedma *s, unsigned bank, uint32_t q)
{
    hwaddr base;
    uint32_t cmd;
    bool ok = true;

    if (q > 7) {
        /* [O] contract §4: the issue value is the queue index 0..7. */
        if (!s->bad_logged) {
            s->bad_logged = true;
            error_printf("a6700-pciedma: issue value 0x%x is not a queue index; "
                         "nothing programmed\n", q);
        }
        return;
    }
    if (s->strict) {
        /* E9417 #3: accepted doorbell (q <= 7): one completion is now owed */
        if ((s->outstanding[0] | s->outstanding[1]) & BIT(q)) {
            error_printf("a6700-pciedma: doorbell bank %c q=%u while q "
                         "outstanding (A 0x%02x B 0x%02x)\n", bank ? 'B' : 'A',
                         q, s->outstanding[0], s->outstanding[1]);
        }
        s->outstanding[bank] |= BIT(q);
    }
    base = bank ? A6700_PCIEDMA_SLOT_B(q) : A6700_PCIEDMA_SLOT_A(q);
    if (base + A6700_PCIEDMA_SLOT_WORDS * 4 > A6700_PCIEDMA_SIZE) {
        /* Slot RAM beyond the modelled 0x1000 window is not decoded. */
        a6700_pciedma_bad(s, "slot outside the modelled register window",
                          base, 0, 0);
        a6700_pciedma_complete(s, bank, BIT(16 + q));
        return;
    }
    /* [O] contract §4: the completion handler owns and clears bit 3. */
    cmd = a6700_pciedma_word(s, base) & ~BIT(3);
    if (s->peer) {
        ok = a6700_pciedma_peer_issue(s, bank, q, base, cmd);
    } else if (s->link) {
        ok = a6700_pciedma_link_issue(s, bank, q, base, cmd);
    } else if (cmd == A6700_PCIEDMA_CMD_COPY) {
        uint32_t len = a6700_pciedma_word(s, base + 0x08);
        uint64_t src = a6700_pciedma_reg64(s, base + 0x0C);
        uint64_t dst = a6700_pciedma_reg64(s, base + 0x14);

        ok = a6700_pciedma_segment(s, q, A6700_PCIEDMA_KIND_COPY, len, src, dst);
    } else if (cmd == A6700_PCIEDMA_CMD_LIST) {
        uint64_t list = a6700_pciedma_reg64(s, base + 0x1C);
        unsigned i;

        if (!a6700_pciedma_in_ram(s, list, A6700_PCIEDMA_LIST_ENTRY *
                                  A6700_PCIEDMA_LIST_MAX)) {
            /*
             * [I] Diagnostic (bounded): the full slot as the model sees it at
             * the trigger, plus the last writes that reached the device, so a
             * trigger-order mismatch is visible in one model.log line.
             */
            if (s->bad_count <= 16 || s->bad_count % 1000 == 0) {
                error_printf("a6700-pciedma: slot q=%u cmd=0x%x list=0x%"
                             PRIx64 " len=0x%x src=0x%" PRIx64
                             " dst=0x%" PRIx64 "\n", q, cmd, list,
                             a6700_pciedma_word(s, base + 0x08),
                             a6700_pciedma_reg64(s, base + 0x0C),
                             a6700_pciedma_reg64(s, base + 0x14));
            }
            a6700_pciedma_bad(s, "command list outside guest DRAM",
                              list, 0, 0);
            ok = false;
        } else {
            /*
             * [I] Diagnostic (once): the raw command-list bytes, so the
             * entry layout the guest actually wrote is decodable from
             * model.log without another probe run.
             */
            if (!s->copy_logged && s->issue_count <= 16) {
                unsigned b;
                char hexdump[96 / 2 * 5 + 1];

                for (b = 0; b < 96 / 4; b++) {
                    snprintf(hexdump + b * 5, 6, "%04x ",
                             a6700_pciedma_ld32(list + b * 4));
                }
                error_printf("a6700-pciedma: list at 0x%" PRIx64 ": %s\n",
                             list, hexdump);
            }
            for (i = 0; i < A6700_PCIEDMA_LIST_MAX; i++) {
                uint64_t e = list + (uint64_t)i * A6700_PCIEDMA_LIST_ENTRY;
                uint32_t kind = a6700_pciedma_ld32(e);
                uint32_t len = a6700_pciedma_ld32(e + 0x04);
                uint64_t src = a6700_pciedma_ld64(e + 0x08);
                uint64_t dst = a6700_pciedma_ld64(e + 0x10);

                if (kind == A6700_PCIEDMA_KIND_END) {
                    break;
                }
                if (!a6700_pciedma_segment(s, q, kind, len, src, dst)) {
                    ok = false;
                    break;
                }
            }
        }
    } else {
        a6700_pciedma_bad(s, "unknown slot command", 0, 0, cmd);
        ok = false;
    }
    if (a6700_icdt.defer_issue) {
        /* E9594: the list is still leaving over the link; the last frame completes it */
        a6700_icdt.defer_issue = false;
        if (ok) {
            return;
        }
    }
    if (s->pull_defer_issue) {
        /*
         * cp-link-pull-defer (M5b): the pull is in flight; its READ_RESP
         * latches the done bit (or the error bit) and raises the IRQ.
         */
        s->pull_defer_issue = false;
        if (ok) {
            if (!s->defer_all) {
                error_printf("a6700-pull: QUEUED id %u: bank B done bit %u "
                             "withheld until READ_RESP\n", s->link_pull.id, q);
            }
            return;
        }
    }
    {
        uint32_t bits = a6700_pciedma_strict_filter(s, bank,
                                                    ok ? BIT(q) : BIT(16 + q));

        if (!bits) {
            return;
        }
        s->status[bank] |= bits;
        a6700_pciedma_pending(s, bank, bits);
    }
    a6700_pciedma_update_irq(s);
}

static uint64_t a6700_pciedma_read(void *opaque, hwaddr off, unsigned size)
{
    A6700Pciedma *s = opaque;
    hwaddr word = off & ~3ULL;
    uint32_t v = 0;

    if (word == A6700_PCIEDMA_STATUS_A) {
        v = s->status[0];
    } else if (word == A6700_PCIEDMA_STATUS_B) {
        v = s->status[1];
    } else if (s->irq_mask_on && word == A6700_PCIEDMA_DROP_A) {
        v = s->mask[0];
    } else if (s->irq_mask_on && word == A6700_PCIEDMA_DROP_B) {
        v = s->mask[1];
    } else if (word == A6700_PCIEDMA_ENABLE_A || word == A6700_PCIEDMA_ENABLE_B ||
               word == A6700_PCIEDMA_ISSUE_A || word == A6700_PCIEDMA_ISSUE_B ||
               word == A6700_PCIEDMA_ARM_A || word == A6700_PCIEDMA_ARM_B ||
               (word >= A6700_PCIEDMA_SLOT_A(0) && word < A6700_PCIEDMA_SIZE)) {
        v = a6700_pciedma_word(s, word);
    }
    /* Everything else, including the 0x05C/0x0B4/0x0B8 error detail, reads 0. */
    return (v >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
}

static void a6700_pciedma_write(void *opaque, hwaddr off, uint64_t val,
                                unsigned size)
{
    A6700Pciedma *s = opaque;
    hwaddr word = off & ~3ULL;
    uint32_t v;

    /*
     * [I] Diagnostic (bounded): the first 48 writes with offset and value,
     * so the guest's program choreography around the issue write is visible
     * in model.log and a trigger-order mismatch is provable.
     */
    s->write_count++;
    if (s->write_count <= 48) {
        error_printf("a6700-pciedma: write +0x%03x <- 0x%08x (n=%u)\n",
                     (unsigned)word, (uint32_t)val, s->write_count);
    }

    if (size != 4) {
        unsigned shift = (off & 3) * 8;
        uint32_t mask = MAKE_64BIT_MASK(0, size * 8) << shift;

        v = (a6700_pciedma_word(s, word) & ~mask) |
            (((uint32_t)val << shift) & mask);
    } else {
        v = (uint32_t)val;
    }

    if (word == A6700_PCIEDMA_ENABLE_A || word == A6700_PCIEDMA_ENABLE_B) {
        unsigned bank = word == A6700_PCIEDMA_ENABLE_B;

        s->r[word >> 2] = v;
        if (!s->enable_logged[bank]) {
            s->enable_logged[bank] = true;
            error_printf("a6700-pciedma: IRQ enable bank %c <- 0x%x "
                         "(completions can now raise INTID 198)\n",
                         bank ? 'B' : 'A', v);
        }
        a6700_pciedma_update_irq(s);
    } else if (word == A6700_PCIEDMA_ISSUE_A ||
               word == A6700_PCIEDMA_ISSUE_B) {
        s->r[word >> 2] = v;
        s->issue_count++;
        if (s->issue_count <= 16 || s->issue_count % 1000 == 0) {
            error_printf("a6700-pciedma: issue bank %c <- q=%u (count %u)\n",
                         word == A6700_PCIEDMA_ISSUE_B ? 'B' : 'A',
                         (unsigned)(v & 0xff), s->issue_count);
        }
        a6700_pciedma_issue(s, word == A6700_PCIEDMA_ISSUE_B, v);
    } else if (word == A6700_PCIEDMA_ACK_A) {
        s->status[0] &= ~v;
        s->irq_pending[0] &= ~v;
        a6700_pciedma_update_irq(s);
    } else if (word == A6700_PCIEDMA_ACK_B) {
        s->status[1] &= ~v;
        s->irq_pending[1] &= ~v;
        a6700_pciedma_update_irq(s);
    } else if (word == A6700_PCIEDMA_STATUS_A || word == A6700_PCIEDMA_STATUS_B) {
        /* status is read-only */
    } else if (word == A6700_PCIEDMA_DROP_A || word == A6700_PCIEDMA_DROP_B) {
        /*
         * [O] pcidma_intr0 writes 0xFFFFFFFF here before waking the thread and
         * pcidma_intr writes 0 at the end.  This clears the interrupt-pending
         * latch (the INTID 198 line) but NOT the 0x04C/0x0A0 status bitmap,
         * which pcidma_intr still has to ack at 0x058/0x0AC.
         */
        unsigned bank = word == A6700_PCIEDMA_DROP_B;

        if (s->irq_mask_on) {
            /* E9417 #2 [O GPL regs.h:41,47]: INTMASK; status is untouched */
            s->mask[bank] = v;
            s->mask_logged++;
            if (s->mask_logged <= 256 || s->mask_logged % 100 == 0) {
                error_printf("a6700-pciedma: INTMASK bank %c <- 0x%x (status "
                             "0x%x, count %u)\n", bank ? 'B' : 'A', v,
                             s->status[bank], s->mask_logged);
            }
            a6700_pciedma_update_irq(s);
            return;
        }
        s->irq_pending[bank] &= ~v;
        a6700_pciedma_update_irq(s);
    } else if (word == A6700_PCIEDMA_ARM_A || word == A6700_PCIEDMA_ARM_B) {
        s->r[word >> 2] = v;
    } else if ((word >= A6700_PCIEDMA_KICK_A && word < A6700_PCIEDMA_KICK_A + 32) ||
               (word >= A6700_PCIEDMA_KICK_B && word < A6700_PCIEDMA_KICK_B + 32)) {
        /* per-queue kick: stored nowhere, the issue write is the only trigger */
    } else if (word >= A6700_PCIEDMA_SLOT_A(0) && word < A6700_PCIEDMA_SIZE) {
        s->r[word >> 2] = v;
    } else {
        /*
         * [O] Fail closed and stay visible: the first undecoded write and every
         * 1000th after it, so a register the engine keeps poking is not hidden
         * by a single line.
         */
        s->undecoded++;
        if (s->undecoded == 1 || s->undecoded % 1000 == 0) {
            error_printf("a6700-pciedma: undecoded write +0x%x <- 0x%x ignored "
                         "(count %u)\n", (unsigned)word, v, s->undecoded);
        }
    }
}

static const MemoryRegionOps a6700_pciedma_ops = {
    .read = a6700_pciedma_read,
    .write = a6700_pciedma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static A6700Pciedma *a6700_create_pciedma(MemoryRegion *sysmem, DeviceState *gic,
                                          uint64_t ram_size)
{
    A6700Pciedma *s = g_new0(A6700Pciedma, 1);

    s->r = g_new0(uint32_t, A6700_PCIEDMA_SIZE / 4);
    s->ram_base = A6700_RAM_BASE;
    s->ram_size = ram_size;
    s->irq = qdev_get_gpio_in(gic, A6700_PCIEDMA_GIC_INPUT);
    memory_region_init_io(&s->mr, NULL, &a6700_pciedma_ops, s,
                          "a6700-pciedma", A6700_PCIEDMA_SIZE);
    memory_region_add_subregion_overlap(sysmem, A6700_PCIEDMA_BASE, &s->mr, 2);
    {
        /* P4 snapshot state (E9396): registers, slot RAM, latches, pull table */
        A6700SnapBlob *b = a6700_snap_register("a6700-pciedma", 0, s, sizeof(*s));

        a6700_snap_keep(b, A6700_SNAP_FIELD(A6700Pciedma, mr));
        a6700_snap_keep(b, A6700_SNAP_FIELD(A6700Pciedma, irq));
        a6700_snap_keep(b, A6700_SNAP_FIELD(A6700Pciedma, r));
        a6700_snap_keep(b, A6700_SNAP_FIELD(A6700Pciedma, peer));
        a6700_snap_keep(b, A6700_SNAP_FIELD(A6700Pciedma, link));
        a6700_snap_buf(b, s->r, A6700_PCIEDMA_SIZE);
    }
    error_printf("a6700-pciedma: channel 0 at 0xF7380000, INTID %u, "
                 "DRAM 0x%" PRIx64 "+0x%" PRIx64 "\n",
                 A6700_PCIEDMA_INTID, s->ram_base, s->ram_size);
    return s;
}

/*
 * E9605 owner decision (2026-12-08): pure hardware models are default ON and
 * switchable with =off; stand-ins, probes and debug options stay opt-in.  An
 * option that needs a prerequisite (cp-link, pcie-ep, pciedma, ...) and was
 * only defaulted on stays inert, with one visible line, when the prerequisite
 * is absent; an EXPLICIT =on without its prerequisite still refuses.
 */
enum {
    A6700_DEFON_PCIEDMA = 1u << 0,
    A6700_DEFON_PCIEDMA_IRQ_MASK = 1u << 1,
    A6700_DEFON_PCIEDMA_STRICT = 1u << 2,
    A6700_DEFON_LINK_DEFER_ALL = 1u << 3,
    A6700_DEFON_BELL_LATCH = 1u << 4,
    A6700_DEFON_BELL_PULSE = 1u << 5,
    A6700_DEFON_BELL_CH1_PIN = 1u << 6,
    A6700_DEFON_ICDT_DMA = 1u << 7,
    A6700_DEFON_PULL_DEFER = 1u << 8,
    A6700_DEFON_SERVE_PULL = 1u << 9,
    A6700_DEFON_SERVE_PULL_SPLIT = 1u << 10,
    A6700_DEFON_GPE_DRAW_SPC = 1u << 11,    /* E9846: default-on promotion */
};

static void a6700_defon_resolve(SonyA6700MachineState *ms)
{
    bool link = ms->cp_link && *ms->cp_link;
    GString *inert = g_string_new("");

#define A6700_DEFON_DROP(cond, flag, bit, name)                              \
    do {                                                                     \
        if ((cond) && ms->flag && !(ms->defon_explicit & (bit))) {           \
            ms->flag = false;                                                \
            g_string_append(inert, " " name);                                \
        }                                                                    \
    } while (0)

    A6700_DEFON_DROP(!ms->pcie_ep, pciedma, A6700_DEFON_PCIEDMA, "pciedma");
    A6700_DEFON_DROP(!(ms->pcie_ep && ms->pciedma), pciedma_irq_mask,
                     A6700_DEFON_PCIEDMA_IRQ_MASK, "pciedma-irq-mask");
    A6700_DEFON_DROP(!ms->pciedma_irq_mask || !(ms->pcie_ep && ms->pciedma),
                     pciedma_strict, A6700_DEFON_PCIEDMA_STRICT,
                     "pciedma-strict");
    A6700_DEFON_DROP(!(ms->pcie_ep && ms->pciedma) || !link, cp_link_defer_all,
                     A6700_DEFON_LINK_DEFER_ALL, "cp-link-defer-all");
    A6700_DEFON_DROP(!link, cp_link_bell_latch, A6700_DEFON_BELL_LATCH,
                     "cp-link-bell-latch");
    A6700_DEFON_DROP(!link || !ms->cp_link_bell, cp_link_bell_pulse,
                     A6700_DEFON_BELL_PULSE, "cp-link-bell-pulse");
    A6700_DEFON_DROP(!link || !ms->cp_link_bell, cp_link_bell_ch1_pin,
                     A6700_DEFON_BELL_CH1_PIN, "cp-link-bell-ch1-pin");
    A6700_DEFON_DROP(!link || !ms->pciedma, cp_link_icdt_dma,
                     A6700_DEFON_ICDT_DMA, "cp-link-icdt-dma");
    A6700_DEFON_DROP(!ms->cp_link_pull, cp_link_pull_defer,
                     A6700_DEFON_PULL_DEFER, "cp-link-pull-defer");
    A6700_DEFON_DROP(!link || !ms->pcie_ep || !ms->pciedma, cp_link_serve_pull,
                     A6700_DEFON_SERVE_PULL, "cp-link-serve-pull");
    A6700_DEFON_DROP(!ms->cp_link_serve_pull, cp_link_serve_pull_split,
                     A6700_DEFON_SERVE_PULL_SPLIT, "cp-link-serve-pull-split");
    A6700_DEFON_DROP(!ms->gpe_draw, gpe_draw_spc, A6700_DEFON_GPE_DRAW_SPC,
                     "gpe-draw-spc");
#undef A6700_DEFON_DROP
    if (inert->len) {
        error_printf("a6700: default-on options inert (prerequisite absent, "
                     "not set explicitly):%s\n", inert->str);
    }
    g_string_free(inert, true);
}

static bool sony_a6700_get_gpe_execute(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->gpe_execute;
}

static void sony_a6700_set_gpe_execute(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->gpe_execute = value;
}

static bool sony_a6700_get_sfifo_complete(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->sfifo_complete;
}

static void sony_a6700_set_sfifo_complete(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->sfifo_complete = value;
}

static bool sony_a6700_get_gpe_draw(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->gpe_draw;
}

static void sony_a6700_set_gpe_draw(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->gpe_draw = value;
}

static bool sony_a6700_get_gpe_draw_spc(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->gpe_draw_spc;
}

static void sony_a6700_set_gpe_draw_spc(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->defon_explicit |= A6700_DEFON_GPE_DRAW_SPC;
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->gpe_draw_spc = value;
}

static bool sony_a6700_get_hwtimer_irq(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->hwtimer_irq;
}

static void sony_a6700_set_hwtimer_irq(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->hwtimer_irq = value;
}

static bool sony_a6700_get_adc_complete(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->adc_complete;
}

static void sony_a6700_set_adc_complete(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->adc_complete = value;
}

static bool sony_a6700_get_sysv_clock(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->sysv_clock;
}

static void sony_a6700_set_sysv_clock(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->sysv_clock = value;
}

static bool sony_a6700_get_sysv_camv_irq(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->sysv_camv_irq;
}

static void sony_a6700_set_sysv_camv_irq(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->sysv_camv_irq = value;
}

static void sony_a6700_get_sysv_tick_ns(Object *obj, Visitor *v,
                                        const char *name, void *opaque,
                                        Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint64_t value = s->sysv_tick_ns;

    if (!value) {
        value = A6700_SYSV_TICK_NS_DEFAULT;
    }
    visit_type_uint64(v, name, &value, errp);
}

static void sony_a6700_set_sysv_tick_ns(Object *obj, Visitor *v,
                                        const char *name, void *opaque,
                                        Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint64_t value;

    if (!visit_type_uint64(v, name, &value, errp)) {
        return;
    }
    if (value == 0) {
        error_setg(errp, "sysv-tick-ns must be non-zero");
        return;
    }
    s->sysv_tick_ns = value;
}

static void sony_a6700_get_adc_released(Object *obj, Visitor *v,
                                        const char *name, void *opaque,
                                        Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint16_t value = s->adc_released;

    visit_type_uint16(v, name, &value, errp);
}

static void sony_a6700_set_adc_released(Object *obj, Visitor *v,
                                        const char *name, void *opaque,
                                        Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint16_t value;

    if (visit_type_uint16(v, name, &value, errp)) {
        s->adc_released = value;
    }
}

static bool sony_a6700_get_gpio_model(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->gpio_model;
}

static void sony_a6700_set_gpio_model(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->gpio_model = value;
}

static char *sony_a6700_get_gpio_reset_high(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return g_strdup(s->gpio_reset_high);
}

static void sony_a6700_set_gpio_reset_high(Object *obj, const char *value,
                                           Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    g_free(s->gpio_reset_high);
    s->gpio_reset_high = g_strdup(value);
}

static bool sony_a6700_get_gpio_key_idle_high(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->gpio_key_idle_high;
}

static void sony_a6700_set_gpio_key_idle_high(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->gpio_key_idle_high = value;
}

/*
 * dwc3-gadget (E9283 M0/M1, opt-in, default off). When on, the CXD90045
 * DWC3 device model is mapped at 0xF10CC000 (16 KiB, overlap priority 1 over
 * the a6700-soc catch-all, E9283 M8) and drives GIC SPI 184 (INTID 216,
 * level-high, R2). The xHCI host range 0xF10C0000..0xF10CBFFF and phy_cr stay
 * unmodelled (R1). Off: no device is created at all (A-01).
 */
#define A6700_DWC3_TYPE        "cxd90045-dwc3"
#define A6700_DWC3_MMIO_BASE   0xF10CC000ULL
#define A6700_DWC3_INTID       216
#define A6700_DWC3_GIC_INPUT   (A6700_DWC3_INTID - 32)

static bool sony_a6700_get_dwc3_gadget(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->dwc3_gadget;
}

static void sony_a6700_set_dwc3_gadget(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->dwc3_gadget = value;
}

static char *sony_a6700_get_dwc3_hwparams(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return g_strdup(s->dwc3_hwparams ? s->dwc3_hwparams : "");
}

static void sony_a6700_set_dwc3_hwparams(Object *obj, const char *value,
                                         Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    g_free(s->dwc3_hwparams);
    s->dwc3_hwparams = g_strdup(value);
}

static bool sony_a6700_get_ldec(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->ldec;
}

static void sony_a6700_set_ldec(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->ldec = value;
}

static bool sony_a6700_get_cp_stub(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_stub;
}

static void sony_a6700_set_cp_stub(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_stub = value;
}

static bool sony_a6700_get_crypt_window_wait(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->crypt_window_wait;
}

static void sony_a6700_set_crypt_window_wait(Object *obj, bool value,
                                             Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->crypt_window_wait = value;
}

static bool sony_a6700_get_pcie_ep(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->pcie_ep;
}

static void sony_a6700_set_pcie_ep(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->pcie_ep = value;
}

static bool sony_a6700_get_pcie_rtsta_w1c(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->pcie_rtsta_w1c;
}

static void sony_a6700_set_pcie_rtsta_w1c(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->pcie_rtsta_w1c = value;
}

static void sony_a6700_get_ap_send_trace_dst(Object *obj, Visitor *v,
                                             const char *name, void *opaque,
                                             Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint32_t value = s->ap_send_trace_dst;

    visit_type_uint32(v, name, &value, errp);
}

static void sony_a6700_set_ap_send_trace_dst(Object *obj, Visitor *v,
                                             const char *name, void *opaque,
                                             Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint32_t value;

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    s->ap_send_trace_dst = value;
}

static void sony_a6700_get_ap_send_trace_dst_w0(Object *obj, Visitor *v,
                                                const char *name, void *opaque,
                                                Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint32_t value = s->ap_send_trace_dst_w0;

    visit_type_uint32(v, name, &value, errp);
}

static void sony_a6700_set_ap_send_trace_dst_w0(Object *obj, Visitor *v,
                                                const char *name, void *opaque,
                                                Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint32_t value;

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    s->ap_send_trace_dst_w0 = value;
}

static bool sony_a6700_get_ap_send_trace(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->ap_send_trace;
}

static void sony_a6700_set_ap_send_trace(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->ap_send_trace = value;
}

static bool sony_a6700_get_pcie_link_gen3(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->pcie_link_gen3;
}

static void sony_a6700_set_pcie_link_gen3(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->pcie_link_gen3 = value;
}

static bool sony_a6700_get_pciedma(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->pciedma;
}

static void sony_a6700_set_pciedma(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->defon_explicit |= A6700_DEFON_PCIEDMA;
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->pciedma = value;
}

static char *sony_a6700_get_cp_link(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return g_strdup(s->cp_link ? s->cp_link : "");
}

static void sony_a6700_set_cp_link(Object *obj, const char *value,
                                   Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    g_free(s->cp_link);
    s->cp_link = g_strdup(value ? value : "");
}

static bool sony_a6700_get_cp_link_bell(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_link_bell;
}

static void sony_a6700_set_cp_link_bell(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->cp_link_bell = value;
}

static bool sony_a6700_get_cp_link_bell_latch(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_link_bell_latch;
}

static void sony_a6700_set_cp_link_bell_latch(Object *obj, bool value,
                                              Error **errp)
{
    ((SonyA6700MachineState *)obj)->defon_explicit |= A6700_DEFON_BELL_LATCH;
    ((SonyA6700MachineState *)obj)->cp_link_bell_latch = value;
}

static bool sony_a6700_get_cp_link_bell_pulse(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_link_bell_pulse;
}

static void sony_a6700_set_cp_link_bell_pulse(Object *obj, bool value,
                                              Error **errp)
{
    ((SonyA6700MachineState *)obj)->defon_explicit |= A6700_DEFON_BELL_PULSE;
    ((SonyA6700MachineState *)obj)->cp_link_bell_pulse = value;
}

static bool sony_a6700_get_cp_link_bell_ch1_pin(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_link_bell_ch1_pin;
}

static void sony_a6700_set_cp_link_bell_ch1_pin(Object *obj, bool value,
                                                Error **errp)
{
    ((SonyA6700MachineState *)obj)->defon_explicit |= A6700_DEFON_BELL_CH1_PIN;
    ((SonyA6700MachineState *)obj)->cp_link_bell_ch1_pin = value;
}

static bool sony_a6700_get_cp_link_icdt_dma(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_link_icdt_dma;
}

static void sony_a6700_set_cp_link_icdt_dma(Object *obj, bool value,
                                            Error **errp)
{
    ((SonyA6700MachineState *)obj)->defon_explicit |= A6700_DEFON_ICDT_DMA;
    ((SonyA6700MachineState *)obj)->cp_link_icdt_dma = value;
}

static bool sony_a6700_get_cp_link_snap(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_link_snap;
}

static void sony_a6700_set_cp_link_snap(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->cp_link_snap = value;
}

static char *sony_a6700_get_cp_link_status(Object *obj, Error **errp)
{
    return a6700_link_status_json(((SonyA6700MachineState *)obj)->cp_link_dev);
}

static bool sony_a6700_get_cp_link_pull(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_link_pull;
}

static void sony_a6700_set_cp_link_pull(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->cp_link_pull = value;
}

static bool sony_a6700_get_cp_link_serve_pull(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_link_serve_pull;
}

static void sony_a6700_set_cp_link_serve_pull(Object *obj, bool value,
                                              Error **errp)
{
    ((SonyA6700MachineState *)obj)->defon_explicit |= A6700_DEFON_SERVE_PULL;
    ((SonyA6700MachineState *)obj)->cp_link_serve_pull = value;
}

static bool sony_a6700_get_cp_link_serve_pull_split(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_link_serve_pull_split;
}

static void sony_a6700_set_cp_link_serve_pull_split(Object *obj, bool value,
                                                    Error **errp)
{
    ((SonyA6700MachineState *)obj)->defon_explicit |= A6700_DEFON_SERVE_PULL_SPLIT;
    ((SonyA6700MachineState *)obj)->cp_link_serve_pull_split = value;
}

static bool sony_a6700_get_cp_link_pull_defer(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_link_pull_defer;
}

static void sony_a6700_set_cp_link_pull_defer(Object *obj, bool value,
                                              Error **errp)
{
    ((SonyA6700MachineState *)obj)->defon_explicit |= A6700_DEFON_PULL_DEFER;
    ((SonyA6700MachineState *)obj)->cp_link_pull_defer = value;
}

static bool sony_a6700_get_cp_link_defer_all(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_link_defer_all;
}

static void sony_a6700_set_cp_link_defer_all(Object *obj, bool value,
                                             Error **errp)
{
    ((SonyA6700MachineState *)obj)->defon_explicit |= A6700_DEFON_LINK_DEFER_ALL;
    ((SonyA6700MachineState *)obj)->cp_link_defer_all = value;
}

static bool sony_a6700_get_pciedma_irq_mask(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->pciedma_irq_mask;
}

static void sony_a6700_set_pciedma_irq_mask(Object *obj, bool value,
                                            Error **errp)
{
    ((SonyA6700MachineState *)obj)->defon_explicit |= A6700_DEFON_PCIEDMA_IRQ_MASK;
    ((SonyA6700MachineState *)obj)->pciedma_irq_mask = value;
}

static bool sony_a6700_get_pciedma_strict(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->pciedma_strict;
}

static void sony_a6700_set_pciedma_strict(Object *obj, bool value,
                                          Error **errp)
{
    ((SonyA6700MachineState *)obj)->defon_explicit |= A6700_DEFON_PCIEDMA_STRICT;
    ((SonyA6700MachineState *)obj)->pciedma_strict = value;
}

static bool sony_a6700_get_cp_peer(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_peer;
}

static void sony_a6700_set_cp_peer(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_peer = value;
}

static void sony_a6700_get_cp_peer_stage(Object *obj, Visitor *v,
                                         const char *name, void *opaque,
                                         Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint32_t value = s->cp_peer_stage ? s->cp_peer_stage :
                     A6700_CP_PEER_STAGE_DEFAULT;

    visit_type_uint32(v, name, &value, errp);
}

static void sony_a6700_set_cp_peer_stage(Object *obj, Visitor *v,
                                         const char *name, void *opaque,
                                         Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint32_t value;

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    if (value < 1 || value > 3) {
        error_setg(errp, "cp-peer-stage must be 1, 2 or 3 (got %u)", value);
        return;
    }
    s->cp_peer_stage = value;
}

static bool sony_a6700_get_cp_dmm_reply(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_dmm_reply;
}

static void sony_a6700_set_cp_dmm_reply(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_dmm_reply = value;
}

static bool sony_a6700_get_cp_opt_reply(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_opt_reply;
}

static void sony_a6700_set_cp_opt_reply(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_opt_reply = value;
}

static bool sony_a6700_get_cp_capid_reply(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_capid_reply;
}

static void sony_a6700_set_cp_capid_reply(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_capid_reply = value;
}

static bool sony_a6700_get_cp_capidtbl_reply(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_capidtbl_reply;
}

static void sony_a6700_set_cp_capidtbl_reply(Object *obj, bool value,
                                             Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_capidtbl_reply = value;
}

static bool sony_a6700_get_cp_seq_reply(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_seq_reply;
}

static void sony_a6700_set_cp_seq_reply(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_seq_reply = value;
}

static bool sony_a6700_get_cp_osd_reply(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_osd_reply;
}

static void sony_a6700_set_cp_osd_reply(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_osd_reply = value;
}

static void sony_a6700_get_cp_front_media(Object *obj, Visitor *v, const char *name,
                                          void *opaque, Error **errp)
{
    uint32_t value = ((SonyA6700MachineState *)obj)->cp_front_media_ms;

    visit_type_uint32(v, name, &value, errp);
}

static void sony_a6700_set_cp_front_media(Object *obj, Visitor *v, const char *name,
                                          void *opaque, Error **errp)
{
    uint32_t value;

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    ((SonyA6700MachineState *)obj)->cp_front_media_ms = value;
}

static void sony_a6700_get_cp_udate(Object *obj, Visitor *v, const char *name,
                                    void *opaque, Error **errp)
{
    uint32_t value = ((SonyA6700MachineState *)obj)->cp_udate_ms;

    visit_type_uint32(v, name, &value, errp);
}

static void sony_a6700_set_cp_udate(Object *obj, Visitor *v, const char *name,
                                    void *opaque, Error **errp)
{
    uint32_t value;

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    ((SonyA6700MachineState *)obj)->cp_udate_ms = value;
}

static bool sony_a6700_get_sd_slot(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->sd_slot;
}

static void sony_a6700_set_sd_slot(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->sd_slot = value;
}

static bool sony_a6700_get_sd_card_detect(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->sd_card_detect;
}

static void sony_a6700_set_sd_card_detect(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->sd_card_detect = value;
}

static bool sony_a6700_get_cp_front_key(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_front_key;
}

static void sony_a6700_set_cp_front_key(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->cp_front_key = value;
}

static bool sony_a6700_get_cp_icdt_reply(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_icdt_reply;
}

static void sony_a6700_set_cp_icdt_reply(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_icdt_reply = value;
}

static bool sony_a6700_get_cp_adf016a_reply(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf016a_reply;
}

static void sony_a6700_set_cp_adf016a_reply(Object *obj, bool value,
                                            Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf016a_reply = value;
}

static bool sony_a6700_get_cp_adf_async(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_async;
}

static void sony_a6700_set_cp_adf_async(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_async = value;
}

static bool sony_a6700_get_cp_img_set_ack(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_img_set_ack;
}

static void sony_a6700_set_cp_img_set_ack(Object *obj, bool value,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_img_set_ack = value;
}

static bool sony_a6700_get_cp_img_set_dispres0(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_img_set_dispres0;
}

static void sony_a6700_set_cp_img_set_dispres0(Object *obj, bool value,
                                               Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_img_set_dispres0 = value;
}

static bool sony_a6700_get_cp_adf_img401c(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_img401c;
}

static void sony_a6700_set_cp_adf_img401c(Object *obj, bool value,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_img401c = value;
}

static bool sony_a6700_get_cp_adf_img404e(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_img404e;
}

static void sony_a6700_set_cp_adf_img404e(Object *obj, bool value,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_img404e = value;
}

static bool sony_a6700_get_cp_adf_img4043(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_img4043;
}

static void sony_a6700_set_cp_adf_img4043(Object *obj, bool value,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_img4043 = value;
}

static bool sony_a6700_get_cp_adf_img4070(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_img4070;
}

static void sony_a6700_set_cp_adf_img4070(Object *obj, bool value,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_img4070 = value;
}

static bool sony_a6700_get_cp_adf_img4028(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_img4028;
}

static void sony_a6700_set_cp_adf_img4028(Object *obj, bool value,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_img4028 = value;
}

static bool sony_a6700_get_cp_adf_img409c(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_img409c;
}

static void sony_a6700_set_cp_adf_img409c(Object *obj, bool value,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_img409c = value;
}

static bool sony_a6700_get_cp_adf_img4022(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_img4022;
}

static void sony_a6700_set_cp_adf_img4022(Object *obj, bool value,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_img4022 = value;
}

static bool sony_a6700_get_cp_adf_img4023(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_img4023;
}

static void sony_a6700_set_cp_adf_img4023(Object *obj, bool value,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_img4023 = value;
}

static bool sony_a6700_get_cp_adf_img4084(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_img4084;
}

static void sony_a6700_set_cp_adf_img4084(Object *obj, bool value,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_img4084 = value;
}

static bool sony_a6700_get_cp_adf_svc909a_0127(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_svc909a_0127;
}

static void sony_a6700_set_cp_adf_svc909a_0127(Object *obj, bool value,
                                               Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_svc909a_0127 = value;
}

static bool sony_a6700_get_cp_adf_img40fb(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_img40fb;
}

static void sony_a6700_set_cp_adf_img40fb(Object *obj, bool value,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_img40fb = value;
}

static bool sony_a6700_get_cp_adf_status_reply(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_status_reply;
}

static void sony_a6700_set_cp_adf_status_reply(Object *obj, bool value,
                                               Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_status_reply = value;
}

/* E9298: the three per-row opt-ins (ST5 0x0429, ST6 0x0500, ST7 0x0147). */
static bool sony_a6700_get_cp_adf_st5_freq10(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_st5_freq10;
}

static void sony_a6700_set_cp_adf_st5_freq10(Object *obj, bool value,
                                             Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_st5_freq10 = value;
}

static bool sony_a6700_get_cp_adf_st5(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_st5;
}

static void sony_a6700_set_cp_adf_st5(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_st5 = value;
}

static bool sony_a6700_get_cp_adf_st6(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_st6;
}

static void sony_a6700_set_cp_adf_st6(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_st6 = value;
}

static bool sony_a6700_get_cp_adf_st7(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_st7;
}

static void sony_a6700_set_cp_adf_st7(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_st7 = value;
}

static bool sony_a6700_get_cp_adf_svc909c(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_svc909c;
}

static void sony_a6700_set_cp_adf_svc909c(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_svc909c = value;
}

static bool sony_a6700_get_cp_adf_svc909a(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_svc909a;
}

static void sony_a6700_set_cp_adf_svc909a(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_svc909a = value;
}

static bool sony_a6700_get_cp_adf_svc9284(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_svc9284;
}

static void sony_a6700_set_cp_adf_svc9284(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_svc9284 = value;
}

static bool sony_a6700_get_cp_vdf_timecode(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_vdf_timecode;
}

static void sony_a6700_set_cp_vdf_timecode(Object *obj, bool value,
                                           Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_vdf_timecode = value;
}

static bool sony_a6700_get_cp_adf_svc0330(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_svc0330;
}

static void sony_a6700_set_cp_adf_svc0330(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_svc0330 = value;
}

static bool sony_a6700_get_cp_adf_so10(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_so10;
}

static void sony_a6700_set_cp_adf_so10(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_so10 = value;
}

static bool sony_a6700_get_cp_adf_so10_vdf(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_adf_so10_vdf;
}

static void sony_a6700_set_cp_adf_so10_vdf(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->cp_adf_so10_vdf = value;
}

static bool sony_a6700_get_cp_adf_svc0165_zero(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_adf_svc0165_zero;
}

static void sony_a6700_set_cp_adf_svc0165_zero(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->cp_adf_svc0165_zero = value;
}

static bool sony_a6700_get_cp_seq_probe_ackall(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_seq_probe_ackall;
}

static void sony_a6700_set_cp_seq_probe_ackall(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->cp_seq_probe_ackall = value;
}

static bool sony_a6700_get_pl330_dmaend_flush(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->pl330_dmaend_flush;
}

static void sony_a6700_set_pl330_dmaend_flush(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->pl330_dmaend_flush = value;
}

static bool sony_a6700_get_cp_seq_probe_zero_sync(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_seq_probe_zero_sync;
}

static void sony_a6700_set_cp_seq_probe_zero_sync(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->cp_seq_probe_zero_sync = value;
}

static bool sony_a6700_get_cp_hdmi_probe_zero(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_hdmi_probe_zero;
}

static void sony_a6700_set_cp_hdmi_probe_zero(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->cp_hdmi_probe_zero = value;
}

static bool sony_a6700_get_cp_adf_probe_0329_zero(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_adf_probe_0329_zero;
}

static void sony_a6700_set_cp_adf_probe_0329_zero(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->cp_adf_probe_0329_zero = value;
}

static bool sony_a6700_get_cp_adf_probe_0327_zero(Object *obj, Error **errp)
{
    return ((SonyA6700MachineState *)obj)->cp_adf_probe_0327_zero;
}

static void sony_a6700_set_cp_adf_probe_0327_zero(Object *obj, bool value, Error **errp)
{
    ((SonyA6700MachineState *)obj)->cp_adf_probe_0327_zero = value;
}

static bool sony_a6700_get_cp_adf_svc033f(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_svc033f;
}

static void sony_a6700_set_cp_adf_svc033f(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_svc033f = value;
}

static bool sony_a6700_get_cp_adf_svc9004(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_svc9004;
}

static void sony_a6700_set_cp_adf_svc9004(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_svc9004 = value;
}

static bool sony_a6700_get_cp_adf_svc9004_4037(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_svc9004_4037;
}

static void sony_a6700_set_cp_adf_svc9004_4037(Object *obj, bool value,
                                               Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_svc9004_4037 = value;
}

static bool sony_a6700_get_cp_adf_vdf020b(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_adf_vdf020b;
}

static void sony_a6700_set_cp_adf_vdf020b(Object *obj, bool value,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_adf_vdf020b = value;
}

static bool sony_a6700_get_cp_dmatx(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->cp_dmatx;
}

static void sony_a6700_set_cp_dmatx(Object *obj, bool value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->cp_dmatx = value;
}

static bool sony_a6700_get_display_scanout(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->display_scanout;
}

static void sony_a6700_set_display_scanout(Object *obj, bool value,
                                           Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->display_scanout = value;
}

static char *sony_a6700_get_scanout_dir(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return g_strdup(s->scanout_dir);
}

static void sony_a6700_set_scanout_dir(Object *obj, const char *value,
                                       Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    g_free(s->scanout_dir);
    s->scanout_dir = g_strdup(value);
}

static void sony_a6700_get_scanout_max_frames(Object *obj, Visitor *v,
                                              const char *name, void *opaque,
                                              Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint32_t value = s->scanout_max_frames;

    visit_type_uint32(v, name, &value, errp);
}

static void sony_a6700_set_scanout_max_frames(Object *obj, Visitor *v,
                                              const char *name, void *opaque,
                                              Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint32_t value;

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    /* Clamp: the tap never writes more than A6700_SCANOUT_MAX_FRAMES files. */
    if (value < 1) {
        value = 1;
    }
    if (value > A6700_SCANOUT_MAX_FRAMES) {
        value = A6700_SCANOUT_MAX_FRAMES;
    }
    s->scanout_max_frames = value;
}

static bool sony_a6700_get_scanout_console(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return s->scanout_console;
}

static void sony_a6700_set_scanout_console(Object *obj, bool value,
                                           Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    s->scanout_console = value;
}

static void sony_a6700_get_scanout_base(Object *obj, Visitor *v,
                                        const char *name, void *opaque,
                                        Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint64_t value = s->scanout_base;

    visit_type_uint64(v, name, &value, errp);
}

static void sony_a6700_set_scanout_base(Object *obj, Visitor *v,
                                        const char *name, void *opaque,
                                        Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint64_t value;

    if (visit_type_uint64(v, name, &value, errp)) {
        s->scanout_base = value;
    }
}

static void sony_a6700_get_scanout_width(Object *obj, Visitor *v,
                                         const char *name, void *opaque,
                                         Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint32_t value = s->scanout_width;

    visit_type_uint32(v, name, &value, errp);
}

static void sony_a6700_set_scanout_width(Object *obj, Visitor *v,
                                         const char *name, void *opaque,
                                         Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint32_t value;

    if (visit_type_uint32(v, name, &value, errp)) {
        s->scanout_width = value;
    }
}

static void sony_a6700_get_scanout_height(Object *obj, Visitor *v,
                                          const char *name, void *opaque,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint32_t value = s->scanout_height;

    visit_type_uint32(v, name, &value, errp);
}

static void sony_a6700_set_scanout_height(Object *obj, Visitor *v,
                                          const char *name, void *opaque,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint32_t value;

    if (visit_type_uint32(v, name, &value, errp)) {
        s->scanout_height = value;
    }
}

static void sony_a6700_get_scanout_stride(Object *obj, Visitor *v,
                                          const char *name, void *opaque,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint32_t value = s->scanout_stride;

    visit_type_uint32(v, name, &value, errp);
}

static void sony_a6700_set_scanout_stride(Object *obj, Visitor *v,
                                          const char *name, void *opaque,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;
    uint32_t value;

    if (visit_type_uint32(v, name, &value, errp)) {
        s->scanout_stride = value;
    }
}

static char *sony_a6700_get_scanout_format(Object *obj, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    return g_strdup(s->scanout_format);
}

static void sony_a6700_set_scanout_format(Object *obj, const char *value,
                                          Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    g_free(s->scanout_format);
    s->scanout_format = g_strdup(value);
}

/* Called once from sony_a6700_init after the option and geometry checks. */
static void a6700_scanout_start(SonyA6700MachineState *ms, uint64_t ram_size)
{
    A6700Scanout *tap = &ms->scanout;

    tap->enabled = true;
    tap->dir = ms->scanout_dir;
    tap->max_frames = ms->scanout_max_frames;
    tap->console = ms->scanout_console;
    tap->ram_size = ram_size;
    tap->active = -1;
    if (ms->scanout_format) {
        A6700ScanoutSurface *s = &tap->surf[0];
        bool ok;

        tap->fixed = true;
        tap->fixed_base = (uint32_t)ms->scanout_base;
        tap->fixed_width = ms->scanout_width;
        tap->fixed_height = ms->scanout_height;
        tap->fixed_stride = ms->scanout_stride;
        tap->fixed_bpp = a6700_scanout_bpp_from_name(ms->scanout_format);
        s->base = tap->fixed_base;
        s->width = tap->fixed_width;
        s->height = tap->fixed_height;
        s->stride_px = tap->fixed_stride;
        s->bpp = tap->fixed_bpp;
        s->bytes = (uint64_t)s->stride_px * s->bpp * s->height;
        s->latched = true;
        ok = s->bytes <= A6700_SCANOUT_MAX_BYTES &&
             (uint64_t)s->base + s->bytes <= ram_size;
        error_printf("a6700-scanout: fixed window [A] base=0x%08x %ux%u %s "
                     "stride=%u bytes=%" PRIu64 " %s\n", s->base, s->width,
                     s->height, a6700_scanout_format(s->bpp), s->stride_px,
                     s->bytes, ok ? "" : "(outside DRAM: unusable, no snapshot)");
        if (!ok) {
            s->latched = false;
        }
    }
    if (ms->scanout_console) {
#ifdef CONFIG_PIXMAN
        tap->con = graphic_console_init(NULL, 0, &a6700_scanout_console_ops,
                                        tap);
        error_printf("a6700-scanout: viewer console head 0 created (screendump -f "
                     "png reads the last tapped window; alpha is dropped in the "
                     "PNG, the raw file keeps it)\n");
#else
        error_printf("a6700-scanout: scanout-console=on refused: this build has no "
                     "pixman, so no DisplaySurface can be created; the raw+JSON "
                     "receipt is authoritative\n");
#endif
    }
    error_printf("a6700-scanout: diagnostic draw-destination tap enabled (E9271, "
                 "design E9253): dir=%s max-frames=%u geometry=%s; the pixels are "
                 "guest DRAM bytes, not a panel model\n", tap->dir,
                 tap->max_frames,
                 tap->fixed ? "operator[A] fixed window"
                            : "latched from guest draw descriptors");
}

static char *sony_a6700_get_log_level(Object *obj, Error **errp)
{
    return g_strdup(a6700_logrl_full ? "full" : "summary");
}

static void sony_a6700_set_log_level(Object *obj, const char *value, Error **errp)
{
    if (!a6700_logrl_parse(value, &a6700_logrl_full)) {
        error_setg(errp, "log-level must be full or summary, got '%s'", value);
    }
}

static void sony_a6700_instance_init(Object *obj)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    a6700_runctl_init_defaults(&s->rc);
    s->adc_released = A6700_ADC_RELEASED;
    s->cp_osd_bound = A6700_CP_OSD_BOUND;
    s->scanout_max_frames = A6700_SCANOUT_FRAMES_DEFAULT;
    /* scanout-console defaults to on so a scanout run always has a viewer; the
     * raw+JSON receipt stays authoritative. */
    s->scanout_console = true;
    /*
     * E9605 owner decision 2026-12-08: pure hardware models default ON (=off
     * for flag-off controls).  Stand-ins (cp-stub, cp-peer and every cp-*-reply
     * row, cp-front-key, cp-udate, cp-front-media), debug (ap-send-trace*,
     * display-scanout), alternatives and host-input options (ap-keys,
     * dwc3-gadget, sd-slot, sd-card-detect, pcie-rtsta-w1c, pcie-link-gen3,
     * cp-link-snap) keep their off defaults.
     * E9846 (owner authorization 2026-12-12: no owner gates for a6700):
     * gpe-draw-spc promotes from the E9444/E9445 libgpe.so decode to a
     * default-on hardware model; =off is the control.  The defon resolve
     * drops the defaulted token when gpe-draw=off; an explicit =on without
     * gpe-draw still refuses.
     */
    s->gpe_execute = true;
    s->sfifo_complete = true;
    s->gpe_draw = true;
    s->gpe_draw_spc = true;    /* E9846; =off control, drops when gpe-draw=off */
    s->hwtimer_irq = true;
    s->adc_complete = true;
    s->sysv_clock = true;
    s->sysv_camv_irq = true;    /* E9771; inert without sysv-clock */
    s->gpio_model = true;
    s->gpio_key_idle_high = true;
    s->crypt_window_wait = true;
    s->ldec = true;
    s->pl330_dmaend_flush = true;
    s->pcie_ep = true;
    s->pciedma = true;
    s->pciedma_irq_mask = true;
    s->pciedma_strict = true;
    s->cp_link_bell = true;
    s->cp_link_pull = true;
    s->cp_link_pull_defer = true;
    s->cp_link_defer_all = true;
    s->cp_link_bell_latch = true;
    s->cp_link_bell_pulse = true;
    s->cp_link_bell_ch1_pin = true;
    s->cp_link_icdt_dma = true;
    s->cp_link_serve_pull = true;
    s->cp_link_serve_pull_split = true;
}

/*
 * E9448 ap-keys (opt-in, default off): a deterministic schedule of hardware input
 * levels.  It writes only device inputs the unmodified guest reads through its own
 * drivers: the PBL ADC conversion result of one port (latched on the next START,
 * read by av-cam's liro_adc scan, 0x00720018) and one GPIO external line (read by
 * input.ko through gpio_get_data_bit).  input.ko's own scan (FUN_00101f00 /
 * FUN_001016c0, 10 ms tick) classifies the level against the Backup key table and
 * sends the key message; no UI message, input event or queue write comes from here.
 *
 * File: one event per line, '<guest_ms> <key> press|release', '#' comments, time
 * not decreasing.  <key> is a raw input, 'adc<unit>.<port>=<level>' or
 * 'gpio<port>.<pin>=<pressed level 0|1>', or a name for an entry of the key table
 * this Backup.bin holds (backup id 0x01120000, map A, 6 records, decoded with
 * input.ko's record layout: +0x04 source 1 ADC / 2 GPIO, +0x08 ADC index
 * unit*12+port or GPIO port, +0x0C GPIO pin, +0x10 active-low, +0x14/+0x18 band,
 * +0x24 key code) [O]:
 *   enter 0x1AC adc0.0 0x000..0x05B   up    0x003 adc0.0 0x05C..0x111
 *   left  0x015 adc0.0 0x112..0x1B7   down  0x030 adc0.0 0x1B8..0x257
 *   right 0x1AF adc0.0 0x258..0x304   custom 0x066 gpio17.18 active low
 * A named ADC key drives the band midpoint.  "release" returns an ADC port to
 * adc-released and a GPIO line to the opposite of its pressed level.
 * E9451 LOOKAHEAD: the names menu / play / power are FRONT (type 4) keys; they
 * set a bit of the word the cp-front-key stand-in returns (no AP level).
 */
/*
 * E9857: cap raised 256 -> 1024 events (= 512 press/release pairs). The schedule
 * buffer is heap-allocated (g_new0 in a6700_ap_keys_load) and never snapshotted,
 * and the layout identity hashes the struct-DEFINITION TEXT, in which the macro
 * symbol is unchanged - so the raise is snapshot-layout-neutral (contrast E9855 /
 * DEV_FRICTION F-241, where a struct-FIELD change drifted the layout identity).
 * 1024 covers the whole single-variable ap-keys density ladder down to the 300 ms
 * hold floor (~582 events over guest 40000..127000) without further rebuilds.
 * E9856 hit the old cap with a 500 ms schedule (175 pairs = 350 events; run
 * e9856-m2-keys500-130k, receipt preserved).
 */
#define A6700_AP_KEYS_MAX 1024

typedef struct A6700ApKeyEv {
    uint64_t t_ns;
    bool adc;                   /* else GPIO */
    int front_bit;              /* E9451: >= 0 = cp-front-key word bit, else ADC/GPIO */
    unsigned unit_or_port, port_or_pin;
    int32_t level;              /* ADC level or GPIO level; -1 = ADC released */
    char text[48];
} A6700ApKeyEv;

typedef struct A6700ApKeys {
    SonyA6700MachineState *ms;
    QEMUTimer *timer;
    A6700ApKeyEv ev[A6700_AP_KEYS_MAX];
    unsigned n, next;
} A6700ApKeys;

static const struct {
    const char *name;
    bool adc;
    unsigned a, b;
    int32_t level;              /* pressed level */
} a6700_ap_key_names[] = {
    { "enter",  true,  0, 0, (0x000 + 0x05B) / 2 },
    { "up",     true,  0, 0, (0x05C + 0x111) / 2 },
    { "left",   true,  0, 0, (0x112 + 0x1B7) / 2 },
    { "down",   true,  0, 0, (0x1B8 + 0x257) / 2 },
    { "right",  true,  0, 0, (0x258 + 0x304) / 2 },
    { "custom", false, 17, 18, 0 },
};

/*
 * E9451 LOOKAHEAD front keys (need cp-front-key=on and a key table with the
 * map B type-4 records, e.g. the E9451 Backup overlay): they change a bit of
 * the CAkey word 0x6000 that the cp-front-key stand-in returns, not an AP
 * level.  Polarity from map B +0x10 (pressed when (bit ^ 1) == +0x10) [O]:
 * POWER bit 0 pressed at 0, PLAY bit 1 and MENU bit 2 pressed at 1.
 */
static const struct {
    const char *name;
    unsigned bit, pressed;
} a6700_ap_front_names[] = {
    { "power", 0, 0 },
    { "play",  1, 1 },
    { "menu",  2, 1 },
};

static void a6700_ap_keys_fire(void *opaque)
{
    A6700ApKeys *k = opaque;
    uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    while (k->next < k->n && k->ev[k->next].t_ns <= now) {
        A6700ApKeyEv *e = &k->ev[k->next];

        if (e->front_bit >= 0) {
            A6700CpStub *cp = k->ms->front_cp;

            cp->front_word = (cp->front_word & ~(1U << e->front_bit)) |
                             ((uint32_t)e->level << e->front_bit);
            error_printf("a6700-keys: #%u guest %.3f s (scheduled %.3f s) %s -> "
                         "cp-front-key LOOKAHEAD word 0x6000 bit %d = %d "
                         "(word 0x%03x)\n", k->next + 1, now / 1e9,
                         e->t_ns / 1e9, e->text, e->front_bit, e->level,
                         cp->front_word);
        } else if (e->adc) {
            a6700_adc_set_key_level(k->ms->adc_dev, e->unit_or_port, e->port_or_pin,
                                    e->level);
            error_printf("a6700-keys: #%u guest %.3f s (scheduled %.3f s) %s -> "
                         "ADC unit %u port %u level %s0x%03x\n", k->next + 1, now / 1e9,
                         e->t_ns / 1e9, e->text, e->unit_or_port, e->port_or_pin,
                         e->level < 0 ? "released " : "",
                         e->level < 0 ? k->ms->adc_released : (unsigned)e->level);
        } else {
            qemu_set_irq(qdev_get_gpio_in(k->ms->gpio_dev,
                                          e->unit_or_port * A6700_GPIO_NPIN +
                                          e->port_or_pin), e->level);
            error_printf("a6700-keys: #%u guest %.3f s (scheduled %.3f s) %s -> "
                         "GPIO %u.%u level %d\n", k->next + 1, now / 1e9, e->t_ns / 1e9,
                         e->text, e->unit_or_port, e->port_or_pin, e->level);
        }
        k->next++;
    }
    if (k->next < k->n) {
        timer_mod(k->timer, k->ev[k->next].t_ns);
    }
}

static void a6700_ap_keys_load(SonyA6700MachineState *ms)
{
    g_autofree gchar *text = NULL;
    g_auto(GStrv) lines = NULL;
    GError *err = NULL;
    A6700ApKeys *k = g_new0(A6700ApKeys, 1);
    uint64_t last = 0;
    unsigned i;

    if (!g_file_get_contents(ms->ap_keys, &text, NULL, &err)) {
        error_report("ap-keys: cannot read %s: %s", ms->ap_keys, err->message);
        exit(1);
    }
    k->ms = ms;
    lines = g_strsplit(text, "\n", -1);
    for (i = 0; lines[i]; i++) {
        char *l = g_strstrip(lines[i]);
        char key[40], act[16];
        unsigned long long ms_t;
        unsigned a, b, lv, j;
        bool press, ok = false;
        A6700ApKeyEv *e;

        if (!*l || *l == '#') {
            continue;
        }
        if (sscanf(l, "%llu %39s %15s", &ms_t, key, act) != 3 ||
            (strcmp(act, "press") && strcmp(act, "release"))) {
            error_report("ap-keys: %s line %u: expected '<guest_ms> <key> press|release'",
                         ms->ap_keys, i + 1);
            exit(1);
        }
        if (k->n >= A6700_AP_KEYS_MAX || ms_t * 1000000ULL < last) {
            error_report("ap-keys: %s line %u: too many events or time decreasing",
                         ms->ap_keys, i + 1);
            exit(1);
        }
        press = !strcmp(act, "press");
        e = &k->ev[k->n];
        e->t_ns = last = ms_t * 1000000ULL;
        g_strlcpy(e->text, l, sizeof(e->text));
        e->front_bit = -1;
        for (j = 0; j < ARRAY_SIZE(a6700_ap_front_names); j++) {
            if (!strcmp(key, a6700_ap_front_names[j].name)) {
                if (!ms->front_cp) {
                    error_report("ap-keys: front key '%s' needs cp-front-key=on",
                                 key);
                    exit(1);
                }
                e->front_bit = a6700_ap_front_names[j].bit;
                e->level = press ? (int32_t)a6700_ap_front_names[j].pressed :
                           (int32_t)!a6700_ap_front_names[j].pressed;
                k->n++;
                break;
            }
        }
        if (e->front_bit >= 0) {
            continue;
        }
        for (j = 0; j < ARRAY_SIZE(a6700_ap_key_names); j++) {
            if (!strcmp(key, a6700_ap_key_names[j].name)) {
                e->adc = a6700_ap_key_names[j].adc;
                e->unit_or_port = a6700_ap_key_names[j].a;
                e->port_or_pin = a6700_ap_key_names[j].b;
                lv = a6700_ap_key_names[j].level;
                ok = true;
            }
        }
        if (!ok && sscanf(key, "adc%u.%u=%i", &a, &b, (int *)&lv) == 3) {
            e->adc = true;
            e->unit_or_port = a;
            e->port_or_pin = b;
            ok = a < A6700_ADC_NCH && b < A6700_ADC_NPORT && lv <= 0xFFFF;
        } else if (!ok && sscanf(key, "gpio%u.%u=%u", &a, &b, &lv) == 3) {
            e->adc = false;
            e->unit_or_port = a;
            e->port_or_pin = b;
            ok = a < A6700_GPIO_NPORT && b < A6700_GPIO_NPIN && lv <= 1;
        }
        if (!ok) {
            error_report("ap-keys: %s line %u: unknown key '%s'", ms->ap_keys, i + 1, key);
            exit(1);
        }
        if (e->adc) {
            e->level = press ? (int32_t)lv : -1;
            if (!ms->adc_dev) {
                error_report("ap-keys: ADC key needs adc-complete=on");
                exit(1);
            }
        } else {
            e->level = press ? (int32_t)lv : (int32_t)!lv;
            if (!ms->gpio_dev) {
                error_report("ap-keys: GPIO key needs gpio-model=on");
                exit(1);
            }
        }
        k->n++;
    }
    k->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, a6700_ap_keys_fire, k);
    if (k->n) {
        timer_mod(k->timer, k->ev[0].t_ns);
    }
    ms->ap_keys_run = k;
    error_printf("a6700-keys: ap-keys %s: %u hardware input events (E9448)\n",
                 ms->ap_keys, k->n);
}

static char *sony_a6700_get_ap_keys(Object *obj, Error **errp)
{
    return g_strdup(((SonyA6700MachineState *)obj)->ap_keys);
}

static void sony_a6700_set_ap_keys(Object *obj, const char *value, Error **errp)
{
    SonyA6700MachineState *s = (SonyA6700MachineState *)obj;

    g_free(s->ap_keys);
    s->ap_keys = g_strdup(value);
}

static void sony_a6700_get_cp_osd_bound(Object *obj, Visitor *v, const char *name,
                                        void *opaque, Error **errp)
{
    uint32_t value = ((SonyA6700MachineState *)obj)->cp_osd_bound;

    visit_type_uint32(v, name, &value, errp);
}

static void sony_a6700_set_cp_osd_bound(Object *obj, Visitor *v, const char *name,
                                        void *opaque, Error **errp)
{
    uint32_t value;

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    if (value < 1) {
        error_setg(errp, "cp-osd-bound must be >= 1");
        return;
    }
    ((SonyA6700MachineState *)obj)->cp_osd_bound = value;
}

static void sony_a6700_init(MachineState *machine)
{
    SonyA6700MachineState *ms = (SonyA6700MachineState *)machine;
    MemoryRegion *sysmem = get_system_memory();
    unsigned ncpus = machine->smp.cpus;
    DeviceState *gic;
    SysBusDevice *gicbus;
    A6700CryptWindow *crypt_window = NULL;
    A6700CpStub *cp_state = NULL;
    unsigned i;

    a6700_models_apply(OBJECT(machine));    /* P-004 E1: models=none before the defaults resolve */
    a6700_defon_resolve(ms);
    if (ms->cp_peer && !(ms->cp_stub && ms->pciedma && ms->pcie_ep)) {
        error_report("cp-peer requires cp-stub=on, pciedma=on and pcie-ep=on: "
                     "the peer transport is the stub's consumer and pciedma's "
                     "router, and pciedma needs the endpoint");
        exit(1);
    }
    if (ms->cp_link && *ms->cp_link) {
        if (ms->cp_peer) {
            error_report("cp-link and cp-peer are mutually exclusive: cp-peer "
                         "is the in-process producer, cp-link is the typed "
                         "frame transport (choose one)");
            exit(1);
        }
        if (!ms->cp_stub) {
            error_report("cp-link requires cp-stub=on: the P17.4 doorbell "
                         "(INTID 92) and the AP-page allow-list belong to the "
                         "GPIO-backed CP stub");
            exit(1);
        }
        if (!ms->gpio_model) {
            error_report("cp-link requires gpio-model=on: the doorbell is "
                         "GPIO P17.4 (INTID 92)");
            exit(1);
        }
    }
    if (ms->cp_peer_stage && !ms->cp_peer) {
        error_report("cp-peer-stage is only accepted with cp-peer=on");
        exit(1);
    }
    if (ms->cp_dmm_reply && !ms->cp_peer) {
        error_report("cp-dmm-reply requires cp-peer=on: the DMM reply is "
                     "published through the peer transport's CP->AP producer "
                     "path (descriptor, tail, flag, doorbell)");
        exit(1);
    }
    if (ms->cp_opt_reply && !ms->cp_peer) {
        error_report("cp-opt-reply requires cp-peer=on: the 0x90280964 reply "
                     "is published through the peer transport's CP->AP "
                     "producer path (descriptor, tail, flag, doorbell)");
        exit(1);
    }
    if (ms->cp_capid_reply && !ms->cp_peer) {
        error_report("cp-capid-reply requires cp-peer=on: the 0x9004015E "
                     "reply is published through the peer transport's CP->AP "
                     "producer path (descriptor, tail, flag, doorbell)");
        exit(1);
    }
    if (ms->cp_capidtbl_reply && !ms->cp_peer) {
        error_report("cp-capidtbl-reply requires cp-peer=on: the 0x92850750 "
                     "reply is published through the peer transport's CP->AP "
                     "producer path (descriptor, tail, flag, doorbell)");
        exit(1);
    }
    if (ms->cp_capidtbl_reply && !ms->cp_capid_reply) {
        error_report("cp-capidtbl-reply requires cp-capid-reply=on: the "
                     "0x92850750 requests carry the token the 0x9004015E "
                     "cmd 0x1000 attach reply delivers, so without "
                     "cp-capid-reply the exact-match rule can never pass");
        exit(1);
    }
    if (ms->cp_seq_reply && !ms->cp_peer) {
        error_report("cp-seq-reply requires cp-peer=on: the 0x92840747 / "
                     "0x909A015A replies are published through the peer "
                     "transport's CP->AP producer path (descriptor, tail, "
                     "flag, doorbell)");
        exit(1);
    }
    if (ms->cp_osd_reply && !ms->cp_peer) {
        error_report("cp-osd-reply requires cp-peer=on: the 0x9281074E "
                     "replies are published through the peer transport's "
                     "CP->AP producer path (descriptor, tail, flag, "
                     "doorbell)");
        exit(1);
    }
    if (ms->cp_front_key && !ms->cp_peer) {
        error_report("cp-front-key requires cp-peer=on: the 0x90280132 sync "
                     "reply rides the peer transport's ack path");
        exit(1);
    }
    if (ms->cp_icdt_reply && !ms->cp_peer) {
        error_report("cp-icdt-reply requires cp-peer=on: the icdt 0x2a "
                     "resolve reply is published through the peer "
                     "transport's CP->AP producer path (descriptor, tail, "
                     "flag, doorbell)");
        exit(1);
    }
    if (ms->cp_adf016a_reply && !ms->cp_peer) {
        error_report("cp-adf-016a-reply requires cp-peer=on: the 0x016a "
                     "panelevf device info reply is published through the "
                     "peer transport's CP->AP producer path (descriptor, "
                     "tail, flag, doorbell)");
        exit(1);
    }
    if (ms->cp_adf_async && !ms->cp_peer) {
        error_report("cp-adf-async requires cp-peer=on: the 0x1118 completion "
                     "is published through the peer transport's CP->AP "
                     "producer path (descriptor, tail, flag, doorbell)");
        exit(1);
    }
    if (ms->cp_img_set_dispres0 && !ms->cp_img_set_ack) {
        error_report("cp-img-set-dispres0 requires cp-img-set-ack=on: IMG-4 "
                     "is a row of the 0x90030001 send-only PID set table");
        exit(1);
    }
    if (ms->cp_img_set_ack && !ms->cp_peer) {
        error_report("cp-img-set-ack requires cp-peer=on: the 0x90030001 "
                     "send-only PID sets are acked through the peer "
                     "transport's CP->AP producer path (descriptor, tail, "
                     "flag, doorbell)");
        exit(1);
    }
    if (ms->cp_adf_st5_freq10 && !ms->cp_adf_status_reply) {
        error_report("cp-adf-st5-freq10 requires cp-adf-status-reply=on: "
                     "ST5b is a row inside that property's gate");
        exit(1);
    }
    if ((ms->cp_adf_st5 || ms->cp_adf_st6 || ms->cp_adf_st7) &&
        !ms->cp_adf_status_reply) {
        error_report("cp-adf-st5 / cp-adf-st6 / cp-adf-st7 require "
                     "cp-adf-status-reply=on: each row is an opt-in inside that "
                     "property's gate");
        exit(1);
    }
    if (ms->cp_adf_svc909c && !ms->cp_adf_status_reply) {
        error_report("cp-adf-svc909c requires cp-adf-status-reply=on: the "
                     "0x909C015B cmd 0x0101 row is an opt-in inside that "
                     "property's gate");
        exit(1);
    }
    if (ms->cp_adf_svc909a && !ms->cp_adf_status_reply) {
        error_report("cp-adf-svc909a requires cp-adf-status-reply=on: the "
                     "0x909A015A cmd 0x0109 row is an opt-in inside that "
                     "property's gate");
        exit(1);
    }
    if (ms->cp_adf_svc9284 && !ms->cp_adf_status_reply) {
        error_report("cp-adf-svc9284 requires cp-adf-status-reply=on: the "
                     "0x92840747 cmd 0x0161 row is an opt-in inside that "
                     "property's gate");
        exit(1);
    }
    if (ms->cp_adf_svc9004 && !ms->cp_adf_status_reply) {
        error_report("cp-adf-svc9004 requires cp-adf-status-reply=on: the "
                     "0x90040193 pid 0x403d imaging row is an opt-in inside "
                     "that property's gate");
        exit(1);
    }
    if (ms->cp_adf_svc9004_4037 &&
        (!ms->cp_adf_svc9004 || !ms->cp_adf_status_reply)) {
        error_report("cp-adf-svc9004-4037 requires cp-adf-svc9004=on (which "
                     "requires cp-adf-status-reply=on): the 0x90040193 pid "
                     "0x4037 set_still_unlock row is an opt-in inside the "
                     "svc9004 service");
        exit(1);
    }
    if (ms->cp_adf_img401c &&
        (!ms->cp_adf_status_reply || !ms->cp_img_set_ack)) {
        error_report("cp-adf-img401c requires cp-adf-status-reply=on and "
                     "cp-img-set-ack=on: the 0x90030001 pid 0x401c "
                     "set_shut_drive row is an opt-in inside both gates");
        exit(1);
    }
    if (ms->cp_adf_vdf020b && !ms->cp_peer) {
        error_report("cp-adf-vdf020b requires cp-peer=on: the 0x9059000e "
                     "cmd 0x020b row is consumed by the CP peer shadow");
        exit(1);
    }
    if (ms->cp_vdf_timecode && !ms->cp_peer) {
        error_report("cp-vdf-timecode requires cp-peer=on: the 0x9059000e "
                     "row is answered by the cp-peer stub");
        exit(1);
    }
    if (ms->cp_adf_so10 && !ms->cp_adf_status_reply) {
        error_report("cp-adf-so10 requires cp-adf-status-reply=on: the "
                     "0x92840747 send-only len-10 rows are an opt-in inside "
                     "that property's gate");
        exit(1);
    }
    if ((ms->cp_adf_so10_vdf && !ms->cp_adf_so10) ||
        (ms->cp_adf_svc0165_zero && !ms->cp_adf_status_reply)) {
        error_report("cp-adf-so10-vdf requires cp-adf-so10=on and "
                     "cp-adf-svc0165-zero requires cp-adf-status-reply=on "
                     "(E9418 PROBE opt-ins)");
        exit(1);
    }
    if ((ms->cp_hdmi_probe_zero || ms->cp_adf_probe_0329_zero ||
         ms->cp_adf_probe_0327_zero) && !ms->cp_adf_status_reply) {
        error_report("cp-hdmi-probe-zero, cp-adf-probe-0329-zero and "
                     "cp-adf-probe-0327-zero require cp-adf-status-reply=on "
                     "(E9426 PROBE opt-ins)");
        exit(1);
    }
    if (ms->cp_seq_probe_zero_sync && !ms->cp_seq_probe_ackall) {
        error_report("cp-seq-probe-zero-sync requires cp-seq-probe-ackall=on "
                     "(E9429 LOOKAHEAD PROBE: it only answers rows that "
                     "probe acks)");
        exit(1);
    }
    if (ms->cp_adf_svc033f && !ms->cp_adf_status_reply) {
        error_report("cp-adf-svc033f requires cp-adf-status-reply=on: the "
                     "0x92840747 cmd 0x033f row is an opt-in inside that "
                     "property's gate");
        exit(1);
    }
    if (ms->cp_adf_svc0330 && !ms->cp_adf_status_reply) {
        error_report("cp-adf-svc0330 requires cp-adf-status-reply=on: the "
                     "0x92840747 cmd 0x0330 row is an opt-in inside that "
                     "property's gate");
        exit(1);
    }
    if (ms->cp_adf_svc909a_0127 && !ms->cp_adf_status_reply) {
        error_report("cp-adf-svc909a-0127 requires cp-adf-status-reply=on: "
                     "the 0x909A015A cmd 0x0127 send-only row is an opt-in "
                     "inside that gate");
        exit(1);
    }
    if (ms->cp_adf_img40fb &&
        (!ms->cp_adf_status_reply || !ms->cp_img_set_ack)) {
        error_report("cp-adf-img40fb requires cp-adf-status-reply=on and "
                     "cp-img-set-ack=on: the 0x90030001 pid 0x40fb send-only "
                     "row is an opt-in inside both gates");
        exit(1);
    }
    if (ms->cp_adf_img4084 &&
        (!ms->cp_adf_status_reply || !ms->cp_img_set_ack)) {
        error_report("cp-adf-img4084 requires cp-adf-status-reply=on and "
                     "cp-img-set-ack=on: the 0x90030001 pid 0x4084 AE-lock "
                     "row is an opt-in inside both gates");
        exit(1);
    }
    if (ms->cp_adf_img4023 &&
        (!ms->cp_adf_status_reply || !ms->cp_img_set_ack)) {
        error_report("cp-adf-img4023 requires cp-adf-status-reply=on and "
                     "cp-img-set-ack=on: the 0x90030001 pid 0x4023 AF-mode "
                     "row is an opt-in inside both gates");
        exit(1);
    }
    if (ms->cp_adf_img4022 &&
        (!ms->cp_adf_status_reply || !ms->cp_img_set_ack)) {
        error_report("cp-adf-img4022 requires cp-adf-status-reply=on and "
                     "cp-img-set-ack=on: the 0x90030001 pid 0x4022 AF-area "
                     "row is an opt-in inside both gates");
        exit(1);
    }
    if ((ms->cp_adf_img404e || ms->cp_adf_img4043 || ms->cp_adf_img4070 ||
         ms->cp_adf_img4028 || ms->cp_adf_img409c) &&
        (!ms->cp_adf_status_reply || !ms->cp_img_set_ack)) {
        error_report("cp-adf-img404e / cp-adf-img4043 / cp-adf-img4070 / "
                     "cp-adf-img4028 / cp-adf-img409c require "
                     "cp-adf-status-reply=on and cp-img-set-ack=on: each "
                     "0x90030001 queue row is an opt-in inside both gates");
        exit(1);
    }
    if (ms->cp_adf_status_reply && !ms->cp_peer) {
        error_report("cp-adf-status-reply requires cp-peer=on: the "
                     "0x0159/0x013d/0x014c/0x011a acks and the three 12-byte "
                     "status replies are published through the peer transport's "
                     "CP->AP producer path (descriptor, tail, flag, doorbell)");
        exit(1);
    }
    if (ms->cp_dmatx && !ms->cp_peer) {
        error_report("cp-dmatx requires cp-peer=on: the OSD transfer is "
                     "routed through the peer transport (the CP-side extent "
                     "and its data shadow belong to the cp-peer stub)");
        exit(1);
    }
    if (ms->cp_dmatx && !ms->cp_icdt_reply) {
        error_report("cp-dmatx requires cp-icdt-reply=on: the transfer is "
                     "matched against the exact CP extent that the icdt 0x2a "
                     "resolve reply issued, and without that reply no extent "
                     "is ever recorded");
        exit(1);
    }
    /*
     * display-scanout=on: fail-closed option and geometry checks (E9271). The
     * machine never creates scanout-dir, adds no MMIO/IRQ/DMA, and the default
     * machine is byte-identical (no files, no console, no a6700-scanout: lines).
     */
    if ((ms->scanout_dir && *ms->scanout_dir) && !ms->display_scanout) {
        error_report("scanout-dir requires display-scanout=on: the tap is opt-in "
                     "and the default machine writes no files");
        exit(1);
    }
    if (ms->display_scanout) {
        const char *p;

        if (!ms->scanout_dir || !*ms->scanout_dir) {
            error_report("display-scanout=on requires "
                         "scanout-dir=<existing directory>: the machine writes "
                         "the raw+JSON receipt there and never creates it");
            exit(1);
        }
        for (p = ms->scanout_dir; *p; p++) {
            if (*p == ',' || *p == '=' || *p == '"' || *p == '\\' ||
                (unsigned char)*p < 0x20) {
                error_report("scanout-dir must not contain ',', '=', '\"', "
                             "'\\' or control characters (machine-opts and JSON): "
                             "%s", ms->scanout_dir);
                exit(1);
            }
        }
        if (!g_file_test(ms->scanout_dir, G_FILE_TEST_IS_DIR)) {
            error_report("scanout-dir=%s is not an existing directory; the "
                         "machine never creates it", ms->scanout_dir);
            exit(1);
        }
        if (ms->scanout_format) {
            unsigned bpp = a6700_scanout_bpp_from_name(ms->scanout_format);
            uint64_t bytes;

            if (!ms->scanout_base || !ms->scanout_width ||
                !ms->scanout_height || !ms->scanout_stride) {
                error_report("the fixed scanout window is all-or-none: "
                             "scanout-format=%s needs scanout-base, "
                             "scanout-width, scanout-height and scanout-stride",
                             ms->scanout_format);
                exit(1);
            }
            if (!bpp) {
                error_report("scanout-format=%s is not a tapped format "
                             "(rgba4444 or rgba8888/rrggbbaa32)",
                             ms->scanout_format);
                exit(1);
            }
            if (ms->scanout_stride < ms->scanout_width) {
                error_report("scanout-stride (%u) must be >= scanout-width (%u)",
                             ms->scanout_stride, ms->scanout_width);
                exit(1);
            }
            bytes = (uint64_t)ms->scanout_stride * bpp * ms->scanout_height;
            if (bytes > A6700_SCANOUT_MAX_BYTES) {
                error_report("fixed scanout window is %" PRIu64 " bytes; the cap "
                             "is 16 MiB", bytes);
                exit(1);
            }
            if (ms->scanout_base + bytes > machine->ram_size) {
                error_report("fixed scanout window [0x%" PRIx64 ", 0x%" PRIx64
                             ") is outside DRAM (0x%" PRIx64 ")", ms->scanout_base,
                             ms->scanout_base + bytes, (uint64_t)machine->ram_size);
                exit(1);
            }
        } else if (ms->scanout_base || ms->scanout_width || ms->scanout_height ||
                   ms->scanout_stride) {
            error_report("scanout-base/width/height/stride need "
                         "scanout-format: the fixed window is all-or-none");
            exit(1);
        }
    }
    memory_region_add_subregion(sysmem, A6700_RAM_BASE, machine->ram);

    gic = qdev_new(gic_class_name());
    qdev_prop_set_uint32(gic, "revision", 2);
    qdev_prop_set_uint32(gic, "num-cpu", ncpus);
    qdev_prop_set_uint32(gic, "num-irq", A6700_NUM_IRQS);
    qdev_prop_set_bit(gic, "has-security-extensions", true);
    gicbus = SYS_BUS_DEVICE(gic);
    sysbus_realize_and_unref(gicbus, &error_fatal);
    sysbus_mmio_map(gicbus, 0, A6700_GIC_DIST);
    sysbus_mmio_map(gicbus, 1, A6700_GIC_CPU);
    if (ncpus > 1) {
        A6700GicHandoff *gh = g_new0(A6700GicHandoff, 1);

        gh->gic = ARM_GIC_COMMON(gic);
        vmstate_register(NULL, 0, &vmstate_a6700_gic_handoff, gh);
        qemu_add_vm_change_state_handler(a6700_gic_spi_targets, gh);
    }

    for (i = 0; i < ncpus; i++) {
        Object *cpuobj = object_new(machine->cpu_type);
        DeviceState *cpudev = DEVICE(cpuobj);
        int ppibase = A6700_NUM_SPI + i * GIC_INTERNAL + GIC_NR_SGIS;

        object_property_set_int(cpuobj, "mp-affinity", i, &error_abort);
        object_property_set_link(cpuobj, "memory", OBJECT(sysmem), &error_abort);
        object_property_set_bool(cpuobj, "has_el3", true, &error_abort);
        object_property_set_bool(cpuobj, "has_el2", true, &error_abort);
        object_property_set_int(cpuobj, "cntfrq", 2000000, &error_abort);
        qdev_realize_and_unref(cpudev, NULL, &error_fatal);

        sysbus_connect_irq(gicbus, i, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(gicbus, i + ncpus, qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
        qdev_connect_gpio_out(cpudev, GTIMER_PHYS,
                              qdev_get_gpio_in(gic, ppibase + PPI_TIMER_NS_EL1));
        qdev_connect_gpio_out(cpudev, GTIMER_VIRT,
                              qdev_get_gpio_in(gic, ppibase + PPI_TIMER_VIRT));
        qdev_connect_gpio_out(cpudev, GTIMER_HYP,
                              qdev_get_gpio_in(gic, ppibase + PPI_TIMER_NS_EL2));
        qdev_connect_gpio_out(cpudev, GTIMER_SEC,
                              qdev_get_gpio_in(gic, ppibase + PPI_TIMER_S_EL1));
    }

    /* Unmodelled SoC windows: low priority, read as zero, every access logged. */
    create_unimplemented_device("a6700-soc", 0xF0000000, 0x02000000);
    create_unimplemented_device("a6700-fe", 0xFE000000, 0x01000000);
    /*
     * 0xF2000000..0xF5FFFFFF was unmapped, so libgpe.so DrawCompGpe1_core0 (im.elf, via a
     * /dev/mem mapping of 0xF3400080 size 0x900) took a synchronous external abort on its
     * first store of 0x15 to 0xF3400280 (clock/reset block; same addresses as CXD90045's
     * 0xF3400000 block). Same policy as a6700-soc: read as zero, every access logged.
     */
    create_unimplemented_device("a6700-f2", 0xF2000000, 0x04000000);
    if (ms->sysv_clock) {
        uint64_t tick_ns = ms->sysv_tick_ns;

        if (!tick_ns) {
            tick_ns = A6700_SYSV_TICK_NS_DEFAULT;
        }
        a6700_create_sysv(gic, tick_ns, ms->sysv_camv_irq);
    }
    a6700_create_timer(gic, ms->hwtimer_irq);
    if (ms->adc_complete) {
        ms->adc_dev = a6700_create_adc(sysmem, gic, ms->adc_released);
    }
    if (ms->gpio_model) {
        /*
         * An explicit gpio-reset-high (even "") replaces the key default (E9619).
         */
        const char *reset_high = ms->gpio_reset_high;
        DeviceState *gpio;

        if (!reset_high && ms->gpio_key_idle_high) {
            reset_high = A6700_GPIO_KEY_IDLE_HIGH;
        }
        gpio = a6700_create_gpio(sysmem, gic, reset_high);

        ms->gpio_dev = gpio;
        if (ms->cp_stub) {
            A6700CpStub *cp = g_new0(A6700CpStub, 1);

            cp->as = &address_space_memory;
            cp->p17_4 = qdev_get_gpio_in(gpio, A6700_GPIO_INT_PORT * 32 + 4);
            cp->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            cp->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, a6700_cp_stub_tick, cp);
            timer_mod(cp->timer, cp->start_ns + 1000000000ULL);
            error_printf("a6700-cp: stub enabled (read-only observer, handshake pulses only)\n");
            if (ms->cp_peer) {
                unsigned pg;

                cp->peer = true;
                cp->stage = ms->cp_peer_stage ? ms->cp_peer_stage :
                            A6700_CP_PEER_STAGE_DEFAULT;
                cp->dmm_reply = ms->cp_dmm_reply;
                cp->opt_reply = ms->cp_opt_reply;
                cp->capid_reply = ms->cp_capid_reply;
                cp->capidtbl_reply = ms->cp_capidtbl_reply;
                cp->seq_reply = ms->cp_seq_reply;
                cp->osd_reply = ms->cp_osd_reply;
                cp->osd_bound = ms->cp_osd_bound;
                cp->front_key = ms->cp_front_key;
                cp->front_media_ms = ms->cp_front_media_ms;
                cp->udate_ms = ms->cp_udate_ms;
                cp->front_word = A6700_CP_FRONT_RELEASED;
                cp->front_last = A6700_CP_FRONT_RELEASED;
                if (cp->front_key) {
                    ms->front_cp = cp;
                    error_printf("a6700-cp: cp-front-key LOOKAHEAD stand-in "
                                 "for sync 0x90280132 (released word "
                                 "0x%03x [I], E9451)\n",
                                 A6700_CP_FRONT_RELEASED);
                }
                cp->icdt_reply = ms->cp_icdt_reply;
                cp->adf016a_reply = ms->cp_adf016a_reply;
                cp->adf_async = ms->cp_adf_async;
                cp->img_set_ack = ms->cp_img_set_ack;
                a6700_cp_opt.img_set_dispres0 = ms->cp_img_set_dispres0;
                cp->adf_img401c = ms->cp_adf_img401c;
                cp->adf_imgq[0] = ms->cp_adf_img404e;
                cp->adf_imgq[1] = ms->cp_adf_img4043;
                cp->adf_imgq[2] = ms->cp_adf_img4070;
                cp->adf_imgq[3] = ms->cp_adf_img4028;
                cp->adf_imgq[4] = ms->cp_adf_img409c;
                cp->adf_img4022 = ms->cp_adf_img4022;
                cp->adf_img4023 = ms->cp_adf_img4023;
                cp->adf_img4084 = ms->cp_adf_img4084;
                cp->adf_img40fb = ms->cp_adf_img40fb;
                cp->adf_svc909a_0127 = ms->cp_adf_svc909a_0127;
                cp->adf_status_reply = ms->cp_adf_status_reply;
                cp->adf_st5 = ms->cp_adf_st5;
                a6700_cp_opt.adf_st5_freq10 = ms->cp_adf_st5_freq10;
                cp->adf_st6 = ms->cp_adf_st6;
                cp->adf_st7 = ms->cp_adf_st7;
                cp->adf_svc909c = ms->cp_adf_svc909c;
                cp->adf_svc909a = ms->cp_adf_svc909a;
                cp->adf_svc9284 = ms->cp_adf_svc9284;
                cp->adf_svc0330 = ms->cp_adf_svc0330;
                cp->adf_svc033f = ms->cp_adf_svc033f;
                cp->adf_so10 = ms->cp_adf_so10;
                cp->adf_so10_vdf = ms->cp_adf_so10_vdf;
                cp->adf_svc0165 = ms->cp_adf_svc0165_zero;
                cp->seq_probe_ackall = ms->cp_seq_probe_ackall;
                cp->zsync = ms->cp_seq_probe_zero_sync;
                cp->probez_hdmi = ms->cp_hdmi_probe_zero;
                cp->probez_0329 = ms->cp_adf_probe_0329_zero;
                cp->probez_0327 = ms->cp_adf_probe_0327_zero;
                cp->vdf_timecode = ms->cp_vdf_timecode;
                cp->adf_svc9004 = ms->cp_adf_svc9004;
                cp->adf_svc9004_4037 = ms->cp_adf_svc9004_4037;
                a6700_cp_opt.adf_vdf020b = ms->cp_adf_vdf020b;
                cp->dmatx = ms->cp_dmatx;
                cp->ram_size = machine->ram_size;
                for (pg = 0; pg < A6700_CP_NPAGES; pg++) {
                    cp->pg[pg].shadow = g_malloc0(A6700_CP_PAGE_SIZE);
                }
                /*
                 * cp-dmatx=on: the CP-side data shadow the OSD transfer
                 * writes into.  It is host-private like the ring shadow and
                 * is sized exactly to the CP extent this model replies, so a
                 * transfer can never address past it.
                 */
                if (cp->dmatx) {
                    cp->dmatx_shadow = g_malloc0(A6700_CP_DMM_EXT_SIZE);
                }
                if (cp->dmm_reply && cp->stage < 3) {
                    error_printf("a6700-cp: cp-dmm-reply=on but stage %u < 3: "
                                 "DMM replies stay disabled (the cmd-4 reply "
                                 "gate comes first)\n", cp->stage);
                }
                if (cp->opt_reply && cp->stage < 3) {
                    error_printf("a6700-cp: cp-opt-reply=on but stage %u < 3: "
                                 "OPT replies stay disabled (the cmd-4 reply "
                                 "gate comes first)\n", cp->stage);
                }
                if (cp->capid_reply && cp->stage < 3) {
                    error_printf("a6700-cp: cp-capid-reply=on but stage %u < "
                                 "3: CAPID replies stay disabled (the cmd-4 "
                                 "reply gate comes first)\n", cp->stage);
                }
                if (cp->capidtbl_reply && cp->stage < 3) {
                    error_printf("a6700-cp: cp-capidtbl-reply=on but stage %u "
                                 "< 3: CAPIDTBL replies stay disabled (the "
                                 "cmd-4 reply gate comes first)\n", cp->stage);
                }
                if (cp->seq_reply && cp->stage < 3) {
                    error_printf("a6700-cp: cp-seq-reply=on but stage %u < "
                                 "3: SEQ replies stay disabled (the cmd-4 "
                                 "reply gate comes first)\n", cp->stage);
                }
                if (cp->osd_reply && cp->stage < 3) {
                    error_printf("a6700-cp: cp-osd-reply=on but stage %u < "
                                 "3: OSD replies stay disabled (the cmd-4 "
                                 "reply gate comes first)\n", cp->stage);
                }
                if (cp->icdt_reply && cp->stage < 3) {
                    error_printf("a6700-cp: cp-icdt-reply=on but stage %u < "
                                 "3: ICDT replies stay disabled (the cmd-4 "
                                 "reply gate comes first)\n", cp->stage);
                }
                if (cp->adf016a_reply && cp->stage < 3) {
                    error_printf("a6700-cp: cp-adf-016a-reply=on but stage %u "
                                 "< 3: 0x016a replies stay disabled (the "
                                 "cmd-4 reply gate comes first)\n", cp->stage);
                }
                if (cp->adf_async && cp->stage < 3) {
                    error_printf("a6700-cp: cp-adf-async=on but stage %u < "
                                 "3: 0x1118 completions stay disabled (the "
                                 "cmd-4 reply gate comes first)\n", cp->stage);
                }
                if (cp->img_set_ack && cp->stage < 3) {
                    error_printf("a6700-cp: cp-img-set-ack=on but stage %u < "
                                 "3: 0x90030001 acks stay disabled (the cmd-4 "
                                 "reply gate comes first)\n", cp->stage);
                }
                if (cp->adf_img4023 && cp->stage < 3) {
                    error_printf("a6700-cp: cp-adf-img4023=on but stage %u < "
                                 "3: the 0x90030001 pid 0x4023 ack stays "
                                 "disabled (the cmd-4 reply gate comes "
                                 "first)\n", cp->stage);
                }
                if (cp->adf_img40fb && cp->stage < 3) {
                    error_printf("a6700-cp: cp-adf-img40fb=on but stage %u < "
                                 "3: the 0x90030001 pid 0x40fb ack stays "
                                 "disabled (the cmd-4 reply gate comes "
                                 "first)\n", cp->stage);
                }
                if (cp->adf_img4084 && cp->stage < 3) {
                    error_printf("a6700-cp: cp-adf-img4084=on but stage %u < "
                                 "3: the 0x90030001 pid 0x4084 ack stays "
                                 "disabled (the cmd-4 reply gate comes "
                                 "first)\n", cp->stage);
                }
                if (cp->adf_img4022 && cp->stage < 3) {
                    error_printf("a6700-cp: cp-adf-img4022=on but stage %u < "
                                 "3: the 0x90030001 pid 0x4022 ack stays "
                                 "disabled (the cmd-4 reply gate comes "
                                 "first)\n", cp->stage);
                }
                if (cp->adf_img401c && cp->stage < 3) {
                    error_printf("a6700-cp: cp-adf-img401c=on but stage %u < "
                                 "3: the 0x90030001 pid 0x401c ack stays "
                                 "disabled (the cmd-4 reply gate comes "
                                 "first)\n", cp->stage);
                }
                if ((cp->adf_imgq[0] || cp->adf_imgq[1] ||
                     cp->adf_imgq[2] || cp->adf_imgq[3] ||
                     cp->adf_imgq[4]) && cp->stage < 3) {
                    error_printf("a6700-cp: cp-adf-img404e..img409c=on but "
                                 "stage %u < 3: the 0x90030001 queue acks stay "
                                 "disabled (the cmd-4 reply gate comes "
                                 "first)\n", cp->stage);
                }
                if (cp->adf_svc9004_4037 && cp->stage < 3) {
                    error_printf("a6700-cp: cp-adf-svc9004-4037=on but "
                                 "stage %u < 3: the 0x90040193 pid 0x4037 "
                                 "send-only ack stays disabled (the cmd-4 "
                                 "reply gate comes first)\n", cp->stage);
                }
                if (cp->adf_status_reply && cp->stage < 3) {
                    error_printf("a6700-cp: cp-adf-status-reply=on but stage "
                                 "%u < 3: the 0x0159/0x013d/0x014c/0x011a acks and "
                                 "replies stay disabled (the cmd-4 reply gate "
                                 "comes first)\n", cp->stage);
                }
                if (cp->dmatx && cp->stage < 3) {
                    error_printf("a6700-cp: cp-dmatx=on but stage %u < 3: "
                                 "OSD transfers stay disabled (the cmd-4 "
                                 "reply gate comes first)\n", cp->stage);
                }
                /*
                 * The shadow pages, stub indices and in-flight messages are
                 * saved with the stub (P4, E9396: struct, ring shadows,
                 * dmatx shadow, timer); the old blocker is gone.  cp-link
                 * keeps its own blocker (frame endpoint, pending READ_REQ).
                 */
                error_printf("a6700-cp: peer transport enabled (cp-peer=on, "
                             "stage %u): AP ring DMA lands in a stub-private "
                             "shadow (in vmstate)\n", cp->stage);
            }
            {
                /* P4 snapshot state (E9396), cp-stub with or without cp-peer */
                A6700SnapBlob *b = a6700_snap_register("a6700-cp-stub", 0, cp,
                                                       sizeof(*cp));
                unsigned spg;

                a6700_snap_keep(b, A6700_SNAP_FIELD(A6700CpStub, timer));
                a6700_snap_keep(b, A6700_SNAP_FIELD(A6700CpStub, p17_4));
                a6700_snap_keep(b, A6700_SNAP_FIELD(A6700CpStub, as));
                a6700_snap_keep(b, A6700_SNAP_FIELD(A6700CpStub, dmatx_shadow));
                for (spg = 0; spg < A6700_CP_NPAGES; spg++) {
                    a6700_snap_keep(b, (A6700SnapRange){
                        offsetof(A6700CpStub, pg) + spg * sizeof(A6700CpPage) +
                        offsetof(A6700CpPage, shadow), sizeof(uint8_t *) });
                    a6700_snap_buf(b, cp->pg[spg].shadow, A6700_CP_PAGE_SIZE);
                }
                a6700_snap_buf(b, cp->dmatx_shadow, A6700_CP_DMM_EXT_SIZE);
                a6700_snap_timer(b, cp->timer);
            }
            if (a6700_cp_opt.img_set_dispres0 || a6700_cp_opt.adf_st5_freq10 ||
                a6700_cp_opt.adf_vdf020b) {
                /* F-054: only with an option on, so the default stream is unchanged */
                a6700_snap_register("a6700-cp-stub-opt", 0, &a6700_cp_opt,
                                    sizeof(a6700_cp_opt));
            }
            cp_state = cp;
        }
    } else if (ms->cp_stub) {
        error_report("cp-stub requires gpio-model=on: the handshake line is "
                     "P17.4 and INTID 92 is its GPIO interrupt");
        exit(1);
    }
    if (ms->ap_keys && *ms->ap_keys) {
        a6700_ap_keys_load(ms);
    }
    if (ms->cp_link_bell_latch && !(ms->cp_link && *ms->cp_link)) {
        error_report("cp-link-bell-latch requires cp-link");
        exit(1);
    }
    if (ms->cp_link_bell_pulse &&
        !(ms->cp_link_bell && ms->cp_link && *ms->cp_link)) {
        error_report("cp-link-bell-pulse requires cp-link-bell=on (and "
                     "cp-link)");
        exit(1);
    }
    if (ms->cp_link_bell_ch1_pin &&
        !(ms->cp_link_bell && ms->cp_link && *ms->cp_link)) {
        error_report("cp-link-bell-ch1-pin requires cp-link-bell=on (and "
                     "cp-link)");
        exit(1);
    }
    if (ms->cp_link_icdt_dma && !(ms->cp_link && *ms->cp_link && ms->pciedma)) {
        error_report("cp-link-icdt-dma requires cp-link and pciedma=on");
        exit(1);
    }
    if (ms->cp_link_snap && !(ms->cp_link && *ms->cp_link)) {
        error_report("cp-link-snap requires cp-link");
        exit(1);
    }
    if (ms->cp_link && *ms->cp_link) {
        Error *blocker = NULL;

        cp_state->ram_size = machine->ram_size;
        cp_state->link_peer = true;
        cp_state->bell_latch = ms->cp_link_bell_latch;
        a6700_cp_bell_pulse = ms->cp_link_bell_pulse;
        if (a6700_cp_bell_pulse) {
            error_printf("a6700-cp-link: cp-link-bell-pulse=on (E9577): a BELL "
                         "on a held P17.4 is a fresh rising edge; no BELL "
                         "waits for the 200 ms hold\n");
        }
        if (ms->cp_link_bell_latch) {
            error_printf("a6700-cp-link: cp-link-bell-latch=on: a BELL that "
                         "finds P17.4 high or the handshake open is latched "
                         "and re-raised once after >= 1 ms low if an AP flag "
                         "word is set\n");
        }
        ms->cp_link_dev = a6700_link_chardev_create(ms->cp_link, cp_state);
        a6700_cp_counters_stub = cp_state;
        a6700_cp_counters_link = ms->cp_link_dev;
        a6700_cp_counters_notifier.notify = a6700_cp_counters_exit;
        qemu_add_exit_notifier(&a6700_cp_counters_notifier);
        if (ms->cp_link_snap) {
            /* E9413: endpoint in vmstate; each save is refused unless the link is quiescent */
            a6700_link_snap_register(ms->cp_link_dev);
        } else {
            error_setg(&blocker, "cp-link keeps the typed frame endpoint and the "
                       "pending READ_REQ outside vmstate; snapshots are blocked");
            migrate_add_blocker(&blocker, &error_fatal);
        }
        error_printf("a6700-cp-link: enabled (chardev '%s'): pciedma bank A "
                     "publishes leave as one WRITE frame, bank B pulls await "
                     "READ_RESP; %s\n", ms->cp_link,
                     ms->cp_link_snap ? "cp-link-snap=on: pair snapshots of a quiescent "
                     "link only (E9413)" : "snapshots blocked");
        if (ms->cp_link_bell) {
            A6700_GPIO(ms->gpio_dev)->p18_latch_rdata = true;
            a6700_link_bell_connect(ms->gpio_dev, ms->cp_link_dev);
            error_printf("a6700-cp-link: cp-link-bell=on: every P18.9 (ch 0) "
                         "and P18.8 (ch 1) level change sends one BELL frame\n");
            if (ms->cp_link_bell_ch1_pin) {
                /* E9580: GPIO port 17 pin 3 = GIC SPI 59 = INTID 91 (gic_input) */
                unsigned ch1_pin = A6700_GPIO_INT_PORT * 32 + 3;

                a6700_cp_bell_ch1_pin = true;
                a6700_cp_bell_ch1_irq = qdev_get_gpio_in(ms->gpio_dev, ch1_pin);
                error_printf("a6700-cp-link: cp-link-bell-ch1-pin=on (E9580): a "
                             "BELL for channel 1 pulses P17.3 (INTID 91); no "
                             "hold, latch or watchdog for channel 1\n");
            }
        }
        if (ms->cp_link_icdt_dma) {
            a6700_icdt_dma_on = true;
            error_printf("a6700-cp-link: cp-link-icdt-dma=on (E9594): a bank-A "
                         "q=5 cmd 0x300 list of {kind 1.., last kind 9} data "
                         "entries (src AP DRAM, dst 0x8_0000_0000 + CP PA in "
                         "0x1B800000..0x3FFFFFFF) is sent as CP_DRAM WRITE "
                         "frames of at most 0x%x bytes; done bit 5 after the "
                         "last frame is queued; the CP needs "
                         "cp-link-dram-write=on or its link fails; every "
                         "other shape stays refused\n", A6700_ICDT_CHUNK);
        }
        if (!ms->pciedma || !ms->pcie_ep) {
            error_printf("a6700-cp-link: note: pciedma/pcie-ep are off, so no "
                         "AP traffic is routed\n");
        }
    }
    if (ms->display_scanout) {
        a6700_scanout_start(ms, machine->ram_size);
    }
    if (ms->gpe_draw_spc && !ms->gpe_draw) {
        error_report("sony-a6700: gpe-draw-spc=on requires gpe-draw=on");
        exit(1);
    }
    a6700_create_gpe(sysmem, gic, 0, 0xF3090000, ms->gpe_execute,
                     ms->sfifo_complete, ms->gpe_draw, ms->gpe_draw_spc,
                     machine->ram_size,
                     ms->display_scanout ? &ms->scanout : NULL);
    a6700_create_gpe(sysmem, gic, 1, 0xF3190000, ms->gpe_execute,
                     ms->sfifo_complete, ms->gpe_draw, ms->gpe_draw_spc,
                     machine->ram_size,
                     ms->display_scanout ? &ms->scanout : NULL);
    /*
     * PCIe controller/PHY windows from the device tree: pcie_i ctrlreg at 0xF7000000
     * (pcie_m0 0xF6800000 and pcie_m1 0xF6000000 in the same 32 MiB window), PHY at
     * 0xF11C0000 (inside a6700-soc), and the pcie_i config/range windows. dw_pcie_read
     * aborted on 0xF7000000 because it was unmapped (E9202 4e).
     */
    create_unimplemented_device("a6700-pcie", 0xF6000000, 0x02000000);
    create_unimplemented_device("a6700-pcie-i-cfg", 0xDFFC0000, 0x00020000);
    create_unimplemented_device("a6700-pcie-i-range", 0xDFFE0000, 0x00010000);
    if (ms->pciedma && !ms->pcie_ep) {
        error_report("pciedma requires pcie-ep=on: the engine is armed only by "
                     "pci_ep_cp's probe of the 1556:1100 endpoint on bus 1");
        exit(1);
    }
    if (ms->pcie_rtsta_w1c && !ms->pcie_ep) {
        error_report("pcie-rtsta-w1c requires pcie-ep=on: the root status "
                     "register lives in the pcie_i DBI window that pcie-ep backs");
        exit(1);
    }
    if (ms->ap_send_trace_dst && !ms->ap_send_trace) {
        error_report("ap-send-trace-dst requires ap-send-trace=on");
        exit(1);
    }
    if (ms->ap_send_trace_dst_w0 && !ms->ap_send_trace_dst) {
        error_report("ap-send-trace-dst-w0 requires ap-send-trace-dst=<qid>");
        exit(1);
    }
    if (ms->ap_send_trace && !(ms->pcie_ep && ms->pciedma && ms->cp_peer)) {
        error_report("ap-send-trace requires pcie-ep=on, pciedma=on and "
                     "cp-peer=on: it logs the A1 ring sends of the cp-peer "
                     "route");
        exit(1);
    }
    if (ms->pcie_link_gen3 && !ms->pcie_ep) {
        error_report("pcie-link-gen3 requires pcie-ep=on: the link speed "
                     "registers live in the pcie_i DBI window that pcie-ep backs");
        exit(1);
    }
    if ((ms->cp_link_defer_all || ms->pciedma_irq_mask || ms->pciedma_strict) &&
        !(ms->pcie_ep && ms->pciedma)) {
        error_report("cp-link-defer-all / pciedma-irq-mask / pciedma-strict "
                     "require pcie-ep=on and pciedma=on");
        exit(1);
    }
    if (ms->pcie_ep) {
        a6700_create_pcie_ep(sysmem, ms->pcie_rtsta_w1c, ms->pcie_link_gen3);
        if (ms->pciedma) {
            A6700Pciedma *dma = a6700_create_pciedma(sysmem, gic,
                                                     machine->ram_size);

            if (ms->pciedma_strict && !ms->pciedma_irq_mask) {
                error_report("pciedma-strict=on requires pciedma-irq-mask=on");
                exit(1);
            }
            if (ms->cp_link_defer_all && !ms->cp_link_dev) {
                error_report("cp-link-defer-all=on requires cp-link");
                exit(1);
            }
            dma->defer_all = ms->cp_link_defer_all;
            dma->irq_mask_on = ms->pciedma_irq_mask;
            dma->strict = ms->pciedma_strict;
            if (dma->defer_all || dma->irq_mask_on || dma->strict) {
                error_printf("a6700-pciedma: E9417 opt-ins: cp-link-defer-all=%d "
                             "pciedma-irq-mask=%d pciedma-strict=%d\n",
                             dma->defer_all, dma->irq_mask_on, dma->strict);
            }
            if (ms->cp_peer) {
                dma->peer = cp_state;
                dma->send_trace = ms->ap_send_trace;    /* log-only */
                dma->send_trace_dst = ms->ap_send_trace_dst;
                dma->send_trace_w0 = ms->ap_send_trace_dst_w0;
                dma->st_elf_scan = true;
                /*
                 * The local backend implements the same typed-link interface
                 * over the stub.  It is installed for reference; the peer
                 * route below is checked first, so cp-peer receipts are
                 * unchanged.
                 */
                dma->link = a6700_link_local_create(cp_state, dma);
            }
            if (ms->cp_link_dev) {
                dma->link = &ms->cp_link_dev->link;
                a6700_link_chardev_bind_dma(ms->cp_link_dev, dma);
                dma->pull_on = ms->cp_link_pull;
                if (ms->cp_link_pull_defer && !ms->cp_link_pull) {
                    error_report("cp-link-pull-defer=on requires "
                                 "cp-link-pull=on");
                    exit(1);
                }
                dma->pull_defer = ms->cp_link_pull_defer;
                if (ms->cp_link_pull_defer) {
                    error_printf("a6700-pull: cp-link-pull-defer=on: the "
                                 "bank-B done bit of a validated pull is "
                                 "raised by its READ_RESP, not at issue\n");
                }
                if (ms->cp_link_pull) {
                    error_printf("a6700-pull: cp-link-pull=on: a bank-B pull "
                                 "is allowed only inside a descriptor the CP "
                                 "wrote into the AP ring (u64 addr +0, u32 len "
                                 "+8 of a 32-byte slot) and inside CP DRAM "
                                 "[0, 0x10000000), len <= 0xff8; served by "
                                 "READ_REQ space CP_POOL\n");
                }
                if (ms->cp_link_serve_pull) {
                    a6700_serve_pull.on = true;
                    if (ms->cp_link_snap) {
                        /* E9413: the request-slot table travels with a pair rung */
                        a6700_snap_register("a6700-serve-pull", 0, &a6700_serve_pull,
                                            sizeof(a6700_serve_pull));
                    }
                    error_printf("a6700-serve-pull: cp-link-serve-pull=on (E9422 "
                                 "4): a CP READ_REQ space AP_DRAM (%u) is answered "
                                 "from AP DRAM only for an exact (addr, len) of an "
                                 "AP request slot this AP sent into a CP ring HIGH "
                                 "window (flag +20 == 1); anything else gets "
                                 "READ_RESP status 1\n", A6700_LINK_SPACE_AP_DRAM);
                }
            }
        }
    }
    if (ms->cp_link_serve_pull && !a6700_serve_pull.on) {
        error_report("cp-link-serve-pull=on requires cp-link with pcie-ep=on "
                     "and pciedma=on");
        exit(1);
    }
    if (ms->cp_link_serve_pull_split) {
        if (!a6700_serve_pull.on) {
            error_report("cp-link-serve-pull-split=on requires "
                         "cp-link-serve-pull=on");
            exit(1);
        }
        a6700_serve_pull_split = true;
        error_printf("a6700-serve-pull: cp-link-serve-pull-split=on (E9465): "
                     "AP request slots of len 0x%x..0x%x are recorded and "
                     "served only as 0x%x-grid chunks\n", A6700_PULL_MAX_LEN + 1,
                     A6700_SERVE_PULL_SPLIT_MAX, A6700_PULL_MAX_LEN);
    }
    {
        /* eSRAM, 16 MiB at 0xFE000000 (CXD900XX_ESRAM_BASE/SIZE) */
        MemoryRegion *esram = g_new(MemoryRegion, 1);

        memory_region_init_ram(esram, NULL, "a6700.esram", 16 * MiB, &error_fatal);
        memory_region_add_subregion_overlap(sysmem, 0xFE000000, esram, 1);
    }
    /*
     * Fuse/OTP window. crypt-emmc.ko reads its key bytes from 0xFFFFB800..0xFFFFBBFF
     * (observed from the module's disassembly and its data abort). The real fuse
     * content is not available, so the window is read-only zeros: the key is all
     * zeros, never a guessed or fabricated value.
     */
    {
        MemoryRegion *otp = g_new(MemoryRegion, 1);

        memory_region_init_ram(otp, NULL, "a6700.otp", 0x1000, &error_fatal);
        memory_region_set_readonly(otp, true);
        memory_region_add_subregion(sysmem, 0xFFFFB000, otp);
    }
    a6700_create_regs(sysmem, "a6700-scu", 0xF1388000, 0x1000, true);
    a6700_create_regs(sysmem, "a6700-ddrc", 0xF105A000, 0x4000, false);
    a6700_create_regs(sysmem, "a6700-usbphy", 0xF1080000, 0x1000, false);
    /* dwc3-gadget (opt-in): the device is created only when requested. */
    if (ms->dwc3_gadget) {
        DeviceState *dev = qdev_new(A6700_DWC3_TYPE);
        SysBusDevice *dwc3 = SYS_BUS_DEVICE(dev);

        qdev_prop_set_uint64(dev, "ram-base", A6700_RAM_BASE);
        qdev_prop_set_uint64(dev, "ram-size", machine->ram_size);
        if (ms->dwc3_hwparams && *ms->dwc3_hwparams) {
            qdev_prop_set_string(dev, "hwparams-profile", ms->dwc3_hwparams);
        }
        sysbus_realize_and_unref(dwc3, &error_fatal);
        sysbus_mmio_map_overlap(dwc3, 0, A6700_DWC3_MMIO_BASE, 1);
        sysbus_connect_irq(dwc3, 0, qdev_get_gpio_in(gic, A6700_DWC3_GIC_INPUT));
    } else if (ms->dwc3_hwparams && *ms->dwc3_hwparams) {
        error_report("dwc3-hwparams requires dwc3-gadget=on");
        exit(1);
    }
    {
        A6700Regs *crypt_regs;

        /*
         * crypt-emmc.ko PIO data window: it writes and reads 16-byte blocks at
         * 0xF8000000 + offset (offset checked against 64 MiB). Data passes
         * through unmodified, no AES-XTS is performed.
         *
         * The default is the previous RAM-backed stub. With crypt-window-wait
         * the window is a tracking MMIO region and the SDHCI defers card-bound
         * ADMA descriptors until the DMA330/PIO producer has filled the range.
         */
        if (ms->crypt_window_wait) {
            crypt_window = a6700_create_crypt_window(sysmem);
        } else {
            MemoryRegion *cw = g_new(MemoryRegion, 1);

            memory_region_init_ram(cw, NULL, "a6700.crypt-window", 64 * MiB,
                                   &error_fatal);
            memory_region_add_subregion(sysmem, A6700_CRYPT_WINDOW_BASE, cw);
        }
        crypt_regs = a6700_create_regs(sysmem, "a6700-crypt-emmc",
                                       A6700_CRYPT_EMMC_BASE, 0x1000, false);
        crypt_regs->crypt_window = crypt_window;
    }

    for (i = 0; i < A6700_NUM_UARTS; i++) {
        pl011_create(A6700_UART0 + i * A6700_UART_STRIDE,
                     qdev_get_gpio_in(gic, A6700_UART_SPI0 + i),
                     a6700_uart_tap_chardev(&ms->uart_tap, i, serial_hd(i)));
    }

    /*
     * DMA view shared by the eMMC SDHCI and the DMA330s (E9202 4d): the DMA330 of the camera is
     * started with a microcode address of 0x103b4c20, i.e. only the low 32 bits of a DRAM address,
     * like the SDHCI descriptor data. The view aliases DRAM at 0 as well as the normal map.
     */
    MemoryRegion *dma = g_new(MemoryRegion, 1);
    MemoryRegion *dram_lo = g_new(MemoryRegion, 1);
    MemoryRegion *all = g_new(MemoryRegion, 1);
    uint64_t lo_size = MIN(memory_region_size(machine->ram), 0xF0000000ULL);

    memory_region_init(dma, NULL, "a6700.dma-view", 1ULL << 40);
    memory_region_init_alias(all, NULL, "a6700.dma-view-all", sysmem, 0, 1ULL << 40);
    memory_region_add_subregion_overlap(dma, 0, all, 0);
    memory_region_init_alias(dram_lo, NULL, "a6700.dma-view-lo", machine->ram, 0, lo_size);
    memory_region_add_subregion_overlap(dma, 0, dram_lo, 1);

    a6700_create_pl330(dma, gic, 0xF1056000ULL, 0x50, ms->pl330_dmaend_flush);
    a6700_create_pl330(dma, gic, 0xF1057000ULL, 0x71, ms->pl330_dmaend_flush);

    /*
     * ldec (E9421, opt-in, default off): regs 0xF1055000, INTID 224 (GIC input 192), 64 KiB input
     * window 0xFC000000 in sysmem, so the PL330 view (a6700.dma-view-all) reaches it; the output
     * goes back through the DMA view. Both regions sit above the a6700-soc catch-all.
     */
    if (ms->ldec) {
        DeviceState *ldev = qdev_new("a6700-ldec");
        SysBusDevice *ldec = SYS_BUS_DEVICE(ldev);

        object_property_set_link(OBJECT(ldev), "dma", OBJECT(dma), &error_fatal);
        sysbus_realize_and_unref(ldec, &error_fatal);
        sysbus_mmio_map_overlap(ldec, 0, 0xF1055000ULL, 1);
        sysbus_mmio_map_overlap(ldec, 1, 0xFC000000ULL, 1);
        sysbus_connect_irq(ldec, 0, qdev_get_gpio_in(gic, 224 - 32));
    }

    {
        /*
         * Arasan-style SDHCI of the eMMC (emmc.ko, "arasan_sdhci.c"): standard registers
         * observed at 0xF10D6000 (power 0x28, soft reset 0x2E, version 0xFE, capabilities
         * 0x40). The capabilities advertise ADMA2, SDMA, high speed, 8-bit, 3.3 V and 1.8 V (the driver
         * switches the bus power to 1.8 V after the first data read and waits for it) ("Not supported ADMA2" otherwise). The interrupt is
         * SPI 176 (IRQ_EMMC0 = 208 in Sony's irqs.h). The vendor block at 0xF10D7000 is
         * not yet identified.
         *
         * Bit 28 (64-bit system address) is set because the driver's descriptor builder
         * always writes 12-byte ADMA2-64 descriptors (E9202 4e); without the bit the
         * driver selects ADMA2-32 (8-byte stride) and QEMU reads the middle of the
         * first descriptor as a second one.
         */
        DeviceState *sd = qdev_new("generic-sdhci");
        BusState *bus;
        DeviceState *card;
        DriveInfo *di = drive_get(IF_SD, 0, 0);

        /*
         * DMA view of the controller. emmc.ko programs a 32-bit ADMA2 table whose
         * system address is 0x4_xxxx_xxxx (high word written to 0x5C) but whose
         * descriptor data addresses are only the low 32 bits of the DRAM address
         * (observed: table 0x4_0844F800, data 0x08823E00). The Arasan controller
         * evidently supplies the high word, so the DMA view aliases DRAM at 0 as well
         * as the normal map.
         */
        object_property_set_link(OBJECT(sd), "dma", OBJECT(dma), &error_fatal);
        qdev_prop_set_uint8(sd, "sd-spec-version", 3);
        qdev_prop_set_uint64(sd, "capareg", 0x156CC8B0);
        /* The driver's ADMA2-64 table uses 16-byte entries (E9202 4e). */
        qdev_prop_set_bit(sd, "adma64-16byte", true);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(sd), &error_fatal);
        /*
         * Opt-in write-order model: card-bound ADMA descriptors sourced from
         * the crypt window wait until the producer has filled them. The
         * callback is left NULL on the default machine.
         */
        if (crypt_window) {
            SDHCIState *sdhci = SYSBUS_SDHCI(sd);

            sdhci->dma_ready = a6700_crypt_window_ready;
            sdhci->dma_window = a6700_crypt_window_contains;
            sdhci->dma_ready_opaque = crypt_window;
        }
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(sd), 0, 0xF10D6000, 1);
        /* IRQ_EMMC0 = 208 in Sony's irqs.h; global number minus 32 = SPI 176 */
        sysbus_connect_irq(SYS_BUS_DEVICE(sd), 0, qdev_get_gpio_in(gic, 176));
        bus = qdev_get_child_bus(sd, "sd-bus");
        card = qdev_new("emmc");
        /*
         * emmc.ko accepts PARTITION_CONFIG (EXT_CSD[179]) only when (value & ~7) == 0x08,
         * i.e. boot partition 1 enabled for boot (observed in the module's disassembly;
         * anything else panics unless its fix-up flag is set). The boot loader
         * leaves the card in that state.
         */
        qdev_prop_set_uint8(card, "boot-config", 0x08);
        /* emmc.ko supports EXT_CSD revisions 5..8 only (jump table in set_emmc_spec); use 8
         * (eMMC 5.1). The real card's value is not yet read. Needs install_machine.sh's patch. */
        qdev_prop_set_uint8(card, "ext-csd-rev", 8);
        qdev_prop_set_drive_err(card, "drive", di ? blk_by_legacy_dinfo(di) : NULL,
                                &error_fatal);
        qdev_realize_and_unref(card, bus, &error_fatal);
        /* The machine reset returns the card to idle; hand off once the VM starts. */
        {
            A6700EmmcHandoff *h = g_new0(A6700EmmcHandoff, 1);

            h->bus = SD_BUS(bus);
            h->sdhci = SYSBUS_SDHCI(sd);
            vmstate_register(NULL, 0, &vmstate_a6700_emmc_handoff, h);
            qemu_add_vm_change_state_handler(a6700_emmc_vm_state, h);
        }
    }

    if (ms->sd_card_detect && !ms->sd_slot) {
        error_report("sd-card-detect requires sd-slot=on");
        exit(1);
    }
    if (ms->sd_slot) {
        /*
         * E9453 removable SD slot (opt-in).  mmc_drv.ko device 0 (mmca) uses IP 0
         * (mmc_hwconf_get_ipid), the first udif MMC resource; the kernel udif table
         * gives mmc0 = 0xF10D2000 size 0x2000, IRQ 212 (SPI 180) (E9284 2.2) [O table,
         * I order].  Capabilities are an [A] copy of the eMMC controller's.  The card is
         * a QEMU SD card on IF_SD index 1 (a6700_run: A6700_SD=<raw image>, used through a
         * per-run qcow2 overlay sd.qcow2 because QEMU refuses a read-only SD drive);
         * without that drive the slot has no card.
         */
        DeviceState *sd2 = qdev_new("generic-sdhci");
        DeviceState *card2;
        DriveInfo *di2 = drive_get(IF_SD, 0, 1);

        object_property_set_link(OBJECT(sd2), "dma", OBJECT(dma), &error_fatal);
        qdev_prop_set_uint8(sd2, "sd-spec-version", 3);
        qdev_prop_set_uint64(sd2, "capareg", 0x156CC8B0);
        qdev_prop_set_bit(sd2, "adma64-16byte", true);
        /*
         * mmc_drv.ko runs the IP in SD Host Controller v4 mode and writes the block count
         * as 32 bits to 0x00 (mmc_hw_set_adma, non-UHS-II path) [O disassembly]
         * (patch_sdhci_v4_blkcnt.py).
         */
        qdev_prop_set_bit(sd2, "v4-blkcnt32", true);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(sd2), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(sd2), 0, 0xF10D2000, 1);
        a6700_sd_irq_out = qdev_get_gpio_in(gic, 180);
        sysbus_connect_irq(SYS_BUS_DEVICE(sd2), 0,
                           qemu_allocate_irq(a6700_sd_irq_set, NULL, 0));
        card2 = qdev_new("sd-card");
        qdev_prop_set_drive_err(card2, "drive",
                                di2 ? blk_by_legacy_dinfo(di2) : NULL, &error_fatal);
        qdev_realize_and_unref(card2, qdev_get_child_bus(sd2, "sd-bus"),
                               &error_fatal);
        a6700_sd_detect = ms->sd_card_detect;
        error_printf("a6700-sd: removable SD slot 0xF10D2000 SPI 180 (E9453), card %s, "
                     "card detect %s\n", di2 ? "present (IF_SD index 1)" : "absent",
                     a6700_sd_detect ? "asserted (0xF1388F44 bits 24/25 = 0, active low)" :
                     "SCU RAM value");
    }

    a6700_load_boot(machine);
    a6700_timebase_start(&ms->tb, "sony-a6700");
    a6700_runctl_start(&ms->rc, "sony-a6700");
}

A6700_TIMEBASE_DEFINE_PROPS(sony_a6700, SonyA6700MachineState)
A6700_RUNCTL_DEFINE_PROPS(sony_a6700, SonyA6700MachineState)
A6700_UART_TAP_DEFINE_PROPS(sony_a6700, SonyA6700MachineState)

static void sony_a6700_machine_class_init(ObjectClass *oc, A6700_CLASS_DATA *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Sony ILCE-6700 (CXD90057) first-boot research machine";
    mc->init = sony_a6700_init;
    mc->max_cpus = 4;
    mc->default_cpus = 1;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a35");
    mc->default_ram_size = 512 * MiB;
    mc->default_ram_id = "a6700.ram";
    mc->no_cdrom = true;
    mc->no_floppy = true;
    mc->no_parallel = true;

    object_class_property_add_bool(oc, "gpe-execute",
                                   sony_a6700_get_gpe_execute,
                                   sony_a6700_set_gpe_execute);
    object_class_property_set_description(oc, "gpe-execute",
                                          "[model] Execute GPE C-FIFO register packets and complete the "
                                          "PE-unit sync (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "sfifo-complete",
                                   sony_a6700_get_sfifo_complete,
                                   sony_a6700_set_sfifo_complete);
    object_class_property_set_description(oc, "sfifo-complete",
                                          "[model] Acknowledge the GPE S-FIFO SP sync (0xd000) with "
                                          "status bit 0x10000000; payloads stay unexecuted "
                                          "(default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "gpe-draw",
                                   sony_a6700_get_gpe_draw,
                                   sony_a6700_set_gpe_draw);
    object_class_property_set_description(oc, "gpe-draw",
                                          "[model] Execute the GPE CMF FillRect/BitBlit command ring "
                                          "(MMIO +0x70/+0x74/+0x78/+0x80, 0xE000 sprites, "
                                          "0xB00..0xB14) and complete with status 0x01000000; "
                                          "unknown commands produce no completion (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "gpe-draw-spc",
                                   sony_a6700_get_gpe_draw_spc,
                                   sony_a6700_set_gpe_draw_spc);
    object_class_property_set_description(oc, "gpe-draw-spc",
                                          "[model] E9444/E9445 libgpe.so SPC/CME decode (requires gpe-draw): CME draws "
                                          "start on PE[0xB00], PE[0] is the sync request only; "
                                          "SPC 0xB000 register sprites, 0x9000 fill and 0x1000 "
                                          "texture sprites on RGBA4444/RGBA8888 surfaces with "
                                          "decoded blend factors; everything else refused with a "
                                          "bounded word dump (default: on (E9846), =off for a control)");
    object_class_property_add_bool(oc, "hwtimer-irq",
                                   sony_a6700_get_hwtimer_irq,
                                   sony_a6700_set_hwtimer_irq);
    object_class_property_set_description(oc, "hwtimer-irq",
                                          "[model] Model the PBL timer compare match, flag and hwtimer0..3 "
                                          "level IRQs on GIC 232..235 (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "adc-complete",
                                   sony_a6700_get_adc_complete,
                                   sony_a6700_set_adc_complete);
    object_class_property_set_description(oc, "adc-complete",
                                          "[model] Model the 0xF1040000 PBL ADC register block and its "
                                          "channel-completion IRQs 264/265 (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "sysv-clock",
                                   sony_a6700_get_sysv_clock,
                                   sony_a6700_set_sysv_clock);
    object_class_property_set_description(oc, "sysv-clock",
                                          "[model] Model the 0xF3402000 SYSV frame-clock block and its "
                                          "INTID 69 (SPI 37) level IRQ (default: on (E9605), =off for a control: the "
                                          "a6700-f2 catch-all keeps reading zero)");
    object_class_property_add_bool(oc, "sysv-camv-irq",
                                   sony_a6700_get_sysv_camv_irq,
                                   sony_a6700_set_sysv_camv_irq);
    object_class_property_set_description(oc, "sysv-camv-irq",
                                          "[model] Drive INTID 32 (camera V interrupt of av-cam, handler "
                                          "0xffffffc0011b651c) as the level SYSV +0x00 bit 8 AND +0x08 bit 8; "
                                          "inert without sysv-clock (default: on (E9771), =off for a control)");
    object_class_property_add(oc, "sysv-tick-ns", "uint64",
                              sony_a6700_get_sysv_tick_ns,
                              sony_a6700_set_sysv_tick_ns, NULL, NULL);
    object_class_property_set_description(oc, "sysv-tick-ns",
                                          "[param] SYSV virtual tick period in ns; the 16666667 ns "
                                          "default is [A] a placeholder, not a verified a6700 "
                                          "rate and not a 60 Hz camera claim");
    object_class_property_add(oc, "adc-released", "uint16",
                              sony_a6700_get_adc_released,
                              sony_a6700_set_adc_released, NULL, NULL);
    object_class_property_set_description(oc, "adc-released",
                                          "[param] 16-bit value latched into the result of every ADC "
                                          "port enabled by +0x00 on START when adc-complete=on "
                                          "(default: 1023 = 0x3FF, the derived 10-bit full "
                                          "scale from the BK4 0x01120000 top band 0x304; not "
                                          "an a6400 copy)");
    object_class_property_add_bool(oc, "gpio-model",
                                   sony_a6700_get_gpio_model,
                                   sony_a6700_set_gpio_model);
    object_class_property_set_description(oc, "gpio-model",
                                          "[model] Model the 0xF101D000 19-port GPIO block and its "
                                          "port-17 level IRQs (default: on (E9605), =off keeps the catch-all read-zero)");
    object_class_property_add_str(oc, "gpio-reset-high",
                                  sony_a6700_get_gpio_reset_high,
                                  sony_a6700_set_gpio_reset_high);
    object_class_property_set_description(oc, "gpio-reset-high",
                                          "[param] port.pin list driven high at GPIO reset; operator input "
                                          "from a decoded key table, not a decoded table");
    object_class_property_add_bool(oc, "gpio-key-idle-high",
                                   sony_a6700_get_gpio_key_idle_high,
                                   sony_a6700_set_gpio_key_idle_high);
    object_class_property_set_description(oc, "gpio-key-idle-high",
                                          "[model] Start GPIO key line 17.18 released (E9619; default: on; "
                                          "=off resets all external inputs low; needs gpio-model=on; "
                                          "an explicit gpio-reset-high replaces it)");
    object_class_property_add(oc, "cp-osd-bound", "uint32",
                              sony_a6700_get_cp_osd_bound,
                              sony_a6700_set_cp_osd_bound, NULL, NULL);
    object_class_property_set_description(oc, "cp-osd-bound",
                                          "[param] E9449 LOOKAHEAD: cp-osd-reply serves each OSD "
                                          "row (0x2001 reply, 0x2002 ack) at most N times "
                                          "(default 8, the earlier [A] bound)");
    object_class_property_add_str(oc, "ap-keys", sony_a6700_get_ap_keys,
                                  sony_a6700_set_ap_keys);
    object_class_property_set_description(oc, "ap-keys",
                                          "[param] E9448 file of '<guest_ms> <key> press|release' "
                                          "lines: sets PBL ADC result levels and GPIO input "
                                          "lines at those guest times; the guest's input.ko "
                                          "scan turns them into key events (needs "
                                          "adc-complete/gpio-model; default: none)");
    object_class_property_add_bool(oc, "dwc3-gadget",
                                   sony_a6700_get_dwc3_gadget,
                                   sony_a6700_set_dwc3_gadget);
    object_class_property_set_description(oc, "dwc3-gadget",
                                          "[stand-in] Opt-in CXD90045 DWC3 device model at 0xF10CC000, "
                                          "SPI 184 (default: off, no device)");
    object_class_property_add_str(oc, "dwc3-hwparams",
                                  sony_a6700_get_dwc3_hwparams,
                                  sony_a6700_set_dwc3_hwparams);
    object_class_property_set_description(oc, "dwc3-hwparams",
                                          "[param] DWC3 GHWPARAMS profile with dwc3-gadget=on: "
                                          "'gadget' (default) or 'hypothesis-drd' (labelled "
                                          "a6400 stand-in, not a6700 evidence)");
    object_class_property_add_bool(oc, "ldec",
                                   sony_a6700_get_ldec,
                                   sony_a6700_set_ldec);
    object_class_property_set_description(oc, "ldec",
                                          "[model] Opt-in CXD90057 LDEC LZ77 decoder (E9421): regs "
                                          "0xF1055000, INTID 224, input window 0xFC000000 "
                                          "(default: on (E9605), =off keeps the log-only a6700-soc window)");
    object_class_property_add_bool(oc, "cp-stub",
                                   sony_a6700_get_cp_stub,
                                   sony_a6700_set_cp_stub);
    object_class_property_set_description(oc, "cp-stub",
                                          "[stand-in] Opt-in, fail-closed co-processor message stub: "
                                          "completes the pcie-if handshake (P17.4/INTID 92) and "
                                          "answers only the decoded updater request "
                                          "{dst 0x912503D0, len 8, cmd 4} with {4, 0}; any other "
                                          "request stops without a reply (default: off)");
    object_class_property_add_bool(oc, "crypt-window-wait",
                                   sony_a6700_get_crypt_window_wait,
                                   sony_a6700_set_crypt_window_wait);
    object_class_property_set_description(oc, "crypt-window-wait",
                                          "[model] Defer card-bound SDHCI ADMA descriptors sourced from "
                                          "the 0xF8000000 crypt window until the DMA330/PIO "
                                          "producer has filled the requested range "
                                          "(default: RAM-backed window, no gating) "
                                          "[E9605: default on, =off for a control]");
    object_class_property_add_bool(oc, "pcie-ep",
                                   sony_a6700_get_pcie_ep,
                                   sony_a6700_set_pcie_ep);
    object_class_property_set_description(oc, "pcie-ep",
                                          "[model] Back the pcie_i DBI/ctrl window 0xF7000000 with "
                                          "storage (byte-merge, iATU CTRL_2 read-back) and the "
                                          "config window 0xDFFC0000 with one static 1556:1100 "
                                          "type-0 endpoint at 0000:01:00.0, no BARs and no IRQ; "
                                          "every other config offset reads zero "
                                          "(default: on (E9605), =off keeps both windows read-zero)");
    object_class_property_add_bool(oc, "pciedma",
                                   sony_a6700_get_pciedma,
                                   sony_a6700_set_pciedma);
    object_class_property_set_description(oc, "pciedma",
                                          "[model] Model pcidma channel 0 at 0xF7380000: the issue "
                                          "writes 0x010/0x030 run the slot's 0x300 command list "
                                          "as synchronous DRAM copies and latch 0x04C with "
                                          "INTID 198; out-of-range segments and unknown "
                                          "commands set the error bit and copy nothing "
                                          "(requires pcie-ep=on; default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "pcie-rtsta-w1c",
                                   sony_a6700_get_pcie_rtsta_w1c,
                                   sony_a6700_set_pcie_rtsta_w1c);
    object_class_property_set_description(oc, "pcie-rtsta-w1c",
                                          "[stand-in] With pcie-ep=on, make the pcie_i root-port Root "
                                          "Status word (DBI 0x90) PCIe-spec: bit 16 PME Status "
                                          "is write-1-to-clear, bit 17 PME Pending is read-only; "
                                          "no PME is ever latched and no other DBI word changes "
                                          "(requires pcie-ep=on; default: off)");
    object_class_property_add_bool(oc, "ap-send-trace",
                                   sony_a6700_get_ap_send_trace,
                                   sony_a6700_set_ap_send_trace);
    object_class_property_set_description(oc, "ap-send-trace",
                                          "[diagnostic] Log-only: for every AP ring send on the cp-peer "
                                          "A1 route, log the descriptor, payload, the AP "
                                          "vCPU registers, the current task comm, the "
                                          "kernel and EL0 frame chains, code bytes and the "
                                          "nearest ELF header of each user frame; reads "
                                          "guest memory only (requires pcie-ep=on, "
                                          "pciedma=on, cp-peer=on; default: off)");
    object_class_property_add(oc, "ap-send-trace-dst", "uint32",
                              sony_a6700_get_ap_send_trace_dst,
                              sony_a6700_set_ap_send_trace_dst, NULL, NULL);
    object_class_property_set_description(oc, "ap-send-trace-dst",
                                          "[diagnostic] Log-only, with ap-send-trace=on: when an A1 send "
                                          "has this destination qid, also log every user "
                                          "thread (comm, state, EL0 registers of its last "
                                          "kernel entry, EL0 frame chain read through its "
                                          "own page tables); at most 4 dumps per run "
                                          "(default: 0, no dump)");
    object_class_property_add(oc, "ap-send-trace-dst-w0", "uint32",
                              sony_a6700_get_ap_send_trace_dst_w0,
                              sony_a6700_set_ap_send_trace_dst_w0, NULL, NULL);
    object_class_property_set_description(oc, "ap-send-trace-dst-w0",
                                          "[diagnostic] Log-only, with ap-send-trace-dst: dump threads "
                                          "only for sends whose payload word 0 (little "
                                          "endian, first four payload bytes) equals this "
                                          "value; the 4-dump bound is then spent on the "
                                          "wanted row (default: 0, any payload)");
    object_class_property_add_bool(oc, "pcie-link-gen3",
                                   sony_a6700_get_pcie_link_gen3,
                                   sony_a6700_set_pcie_link_gen3);
    object_class_property_set_description(oc, "pcie-link-gen3",
                                          "[stand-in] With pcie-ep=on, let the pcie_i root port advertise "
                                          "8 GT/s (LNKCAP max speed 3); a retrain (LNKCTL bit 5) "
                                          "sets the current speed (LNKSTA) to the lower of the "
                                          "LNKCTL2 target and the max, and the bit self-clears; "
                                          "the endpoint reports the same speed (requires "
                                          "pcie-ep=on; default: off)");
    object_class_property_add(oc, "cp-peer-stage", "uint32",
                              sony_a6700_get_cp_peer_stage,
                              sony_a6700_set_cp_peer_stage, NULL, NULL);
    object_class_property_set_description(oc, "cp-peer-stage",
                                          "[param] cp-peer behaviour level 1|2|3 (only with "
                                          "cp-peer=on; default 2): 1 redirect and absorb, "
                                          "nothing acked; 2 acks allow-listed async upm "
                                          "requests; 3 also the cmd-4 reply (compiled, "
                                          "not exercised)");
    object_class_property_add_str(oc, "log-level", sony_a6700_get_log_level,
                                  sony_a6700_set_log_level);
    object_class_property_set_description(oc, "log-level",
                                          "[diagnostic] summary (default): high-frequency -d unimp lines "
                                          "(crypt-emmc, pbl-adc, gpe read/write) are written "
                                          "for the first 64 per site, later ones counted and "
                                          "summarised at exit; full: every line, as before");
    object_class_property_add_str(oc, "cp-link",
                                  sony_a6700_get_cp_link,
                                  sony_a6700_set_cp_link);
    object_class_property_set_description(oc, "cp-link",
                                          "[harness] Chardev id of the typed AP<->CP link peer "
                                          "(default: empty/off). Frames are HELLO, WRITE, "
                                          "READ_REQ/READ_RESP, BELL and ERROR over a "
                                          "16-byte-header little-endian stream; bank-A ring "
                                          "publishes leave as one ordered WRITE frame, "
                                          "bank-B pulls wait for READ_RESP before the "
                                          "transfer is latched, inbound writes pass the "
                                          "cp-peer AP-page allow-list (requires cp-stub=on "
                                          "and gpio-model=on; mutually exclusive with "
                                          "cp-peer=on; blocks snapshots)");
    object_class_property_add_bool(oc, "cp-link-pull-defer",
                                   sony_a6700_get_cp_link_pull_defer,
                                   sony_a6700_set_cp_link_pull_defer);
    object_class_property_set_description(oc, "cp-link-pull-defer",
                                          "[model] With cp-link-pull: the bank-B done bit and IRQ of a "
                                          "validated pull are raised by its READ_RESP instead of "
                                          "at the issue write (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-link-serve-pull",
                                   sony_a6700_get_cp_link_serve_pull,
                                   sony_a6700_set_cp_link_serve_pull);
    object_class_property_set_description(oc, "cp-link-serve-pull",
                                          "[model] M6a (E9422 4): answer a CP READ_REQ in space AP_DRAM "
                                          "from AP DRAM only for an exact (addr, len) of an AP "
                                          "request slot this AP sent into the CP ring; anything "
                                          "else gets READ_RESP status 1 (needs cp-link, pciedma; "
                                          "default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-link-serve-pull-split",
                                   sony_a6700_get_cp_link_serve_pull_split,
                                   sony_a6700_set_cp_link_serve_pull_split);
    object_class_property_set_description(oc, "cp-link-serve-pull-split",
                                          "[model] E9465: with cp-link-serve-pull, also record AP request "
                                          "slots of len 0xFF9..0x1000 (guest send-core bound) and "
                                          "serve them only as chunks on the 0xFF8 READ_RESP grid "
                                          "(pairs with the CP's cp-link-peer-pull-split; default "
                                          "off) "
                                          "[E9605: default on, =off for a control]");
    object_class_property_add_bool(oc, "cp-link-defer-all",
                                   sony_a6700_get_cp_link_defer_all,
                                   sony_a6700_set_cp_link_defer_all);
    object_class_property_set_description(oc, "cp-link-defer-all",
                                          "[model] E9417: with cp-link, every accepted bank-B READ_REQ "
                                          "(pool, ring page, descriptor) completes only on its "
                                          "READ_RESP (done bit q, or error bit 16+q); no "
                                          "completion at issue (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "pciedma-irq-mask",
                                   sony_a6700_get_pciedma_irq_mask,
                                   sony_a6700_set_pciedma_irq_mask);
    object_class_property_set_description(oc, "pciedma-irq-mask",
                                          "[model] E9417: pciedma 0x054/0x0A8 are per-bank INTMASK "
                                          "registers; the IRQ line is OR of status & ~mask; "
                                          "0x00C/0x02C no longer gate it (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "pciedma-strict",
                                   sony_a6700_get_pciedma_strict,
                                   sony_a6700_set_pciedma_strict);
    object_class_property_set_description(oc, "pciedma-strict",
                                          "[model] E9417: one outstanding flag per (bank, q); a "
                                          "completion with nothing outstanding is dropped with "
                                          "a log line (requires pciedma-irq-mask; default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-link-bell-latch",
                                   sony_a6700_get_cp_link_bell_latch,
                                   sony_a6700_set_cp_link_bell_latch);
    object_class_property_set_description(oc, "cp-link-bell-latch",
                                          "[model] With cp-link: a link BELL that finds P17.4 high or "
                                          "arrives before the handshake windows end is latched; "
                                          "after >= 1 ms of low line the stub re-raises P17.4 "
                                          "once if an AP flag word is set (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-link-bell-pulse",
                                   sony_a6700_get_cp_link_bell_pulse,
                                   sony_a6700_set_cp_link_bell_pulse);
    object_class_property_set_description(oc, "cp-link-bell-pulse",
                                          "[model] E9577: with cp-link-bell: a link BELL that finds P17.4 "
                                          "held high is a fresh rising edge (the line is lowered "
                                          "and raised at once), so no BELL is dropped while the "
                                          "line is high; a BELL before the handshake is latched "
                                          "(requires cp-link-bell; default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-link-bell-ch1-pin",
                                   sony_a6700_get_cp_link_bell_ch1_pin,
                                   sony_a6700_set_cp_link_bell_ch1_pin);
    object_class_property_set_description(oc, "cp-link-bell-ch1-pin",
                                          "[model] E9580: with cp-link-bell: a link BELL for channel 1 "
                                          "pulses P17.3 (GIC INTID 91, the pcie-if channel-1 "
                                          "line) instead of P17.4, as one edge (the line is "
                                          "lowered, raised and lowered in the same instant); no "
                                          "hold, latch or watchdog for channel 1 (requires "
                                          "cp-link-bell; default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-link-icdt-dma",
                                   sony_a6700_get_cp_link_icdt_dma,
                                   sony_a6700_set_cp_link_icdt_dma);
    object_class_property_set_description(oc, "cp-link-icdt-dma",
                                          "[model] E9594: with cp-link and pciedma, a bank-A queue-5 "
                                          "cmd 0x300 list (icdt.ko: data entries kind 1.., last "
                                          "kind 9, kind-6 link; src in AP DRAM, dst 0x8_0000_0000 "
                                          "+ a CP PA in 0x1B800000..0x3FFFFFFF) is carried to CP "
                                          "DRAM as CP_DRAM WRITE frames of the bytes the list "
                                          "names; done bit 5 (INTID 198) once the last frame is "
                                          "queued; no CP register, interrupt or reply is "
                                          "synthesised (the CP side needs cp-link-dram-write); "
                                          "any other shape keeps the refusal (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-link-snap",
                                   sony_a6700_get_cp_link_snap,
                                   sony_a6700_set_cp_link_snap);
    object_class_property_set_description(oc, "cp-link-snap",
                                          "[harness] E9413: with cp-link, the link endpoint is in vmstate "
                                          "and a snapshot is allowed only while the link is "
                                          "quiescent (each save checks; default off: cp-link "
                                          "blocks snapshots)");
    object_class_property_add_str(oc, "cp-link-status",
                                  sony_a6700_get_cp_link_status, NULL);
    object_class_property_set_description(oc, "cp-link-status",
                                          "[harness] Read-only JSON: link endpoint state (sequence "
                                          "numbers, buffers, outstanding pull, quiescence)");
    object_class_property_add_bool(oc, "cp-link-pull",
                                   sony_a6700_get_cp_link_pull,
                                   sony_a6700_set_cp_link_pull);
    object_class_property_set_description(oc, "cp-link-pull",
                                          "[model] With cp-link: a bank-B pull whose CP source lies "
                                          "inside a descriptor the CP wrote into the AP ring "
                                          "(and inside CP DRAM) is sent as a READ_REQ (space "
                                          "CP_POOL) and completed with the CP's bytes; every "
                                          "other source stays refused (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-link-bell",
                                   sony_a6700_get_cp_link_bell,
                                   sony_a6700_set_cp_link_bell);
    object_class_property_set_description(oc, "cp-link-bell",
                                          "[model] With cp-link: the AP's pcie-if doorbell (P18.9 ch 0 / "
                                          "P18.8 ch 1 output toggle) sends one link BELL frame per "
                                          "level change; dropped while the peer is not ready "
                                          "(default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-peer",
                                   sony_a6700_get_cp_peer,
                                   sony_a6700_set_cp_peer);
    object_class_property_set_description(oc, "cp-peer",
                                          "[stand-in] Peer-copy CP transport: pciedma routes the AP's "
                                          "ring DMA by bank into a stub-private shadow of "
                                          "the ring pages instead of the AP's own page, and "
                                          "the stub acks only allow-listed async requests "
                                          "as a producer into the AP page; every other "
                                          "shape is refused visibly. Blocks snapshots "
                                          "(requires cp-stub=on, pcie-ep=on and "
                                          "pciedma=on; default: "
                                          "off)");
    object_class_property_add_bool(oc, "cp-dmm-reply",
                                   sony_a6700_get_cp_dmm_reply,
                                   sony_a6700_set_cp_dmm_reply);
    object_class_property_set_description(oc, "cp-dmm-reply",
                                          "[stand-in] Answer the two decoded CP DMM pool-1 allocations "
                                          "(dst 0x9061003C, len 0x28, unit 0x63a) with the "
                                          "dmm.ko 0x8020 single-extent reply, published "
                                          "through the cp-peer producer path; every other "
                                          "0x9061003C request and any 0x92840747 ADF message "
                                          "is a visible tripwire with no ack and no reply "
                                          "(requires cp-peer=on; stage 3 only; default: off)");
    object_class_property_add_bool(oc, "cp-opt-reply",
                                   sony_a6700_get_cp_opt_reply,
                                   sony_a6700_set_cp_opt_reply);
    object_class_property_set_description(oc, "cp-opt-reply",
                                          "[stand-in] Answer the 0x90280964 OptionInstall/"
                                          "TimeManagement requests A (w0 0x100) and B "
                                          "(w0 0x200) with the 12-byte reply the two "
                                          "initialize_time_manager receivers validate "
                                          "(s16 +0x02 = 0, u32 +0x04 = 1 / byte +0x04 = "
                                          "0xC1), published through the cp-peer producer "
                                          "path to the request's reply qid 0x8277096F; the "
                                          "send-only is_empty shape is acked, never "
                                          "answered, and every other shape is a visible "
                                          "tripwire with no ack and no reply (requires "
                                          "cp-peer=on; stage 3 only; default: off)");
    object_class_property_add_bool(oc, "cp-capid-reply",
                                   sony_a6700_get_cp_capid_reply,
                                   sony_a6700_set_cp_capid_reply);
    object_class_property_set_description(oc, "cp-capid-reply",
                                          "[stand-in] Answer the 0x9004015E mpr::capidtbl "
                                          "capture-ID-table service: the 0x1000 attach "
                                          "gets the 16-byte {u32 1, u32 cmd, u64 token} "
                                          "reply with a declared non-zero synthetic "
                                          "token, 0x1001/0x1002 the same reply with a "
                                          "zero token (the sender forces *out = 0), and "
                                          "the send-only 0x1003/0x1005 shapes are acked; "
                                          "published through the cp-peer producer path to "
                                          "the request's one-shot 0x8030xxxx dynamic-id "
                                          "mailbox and every other shape is a visible "
                                          "tripwire with no ack and no reply (requires "
                                          "cp-peer=on; stage 3 only; default: off)");
    object_class_property_add_bool(oc, "cp-capidtbl-reply",
                                   sony_a6700_get_cp_capidtbl_reply,
                                   sony_a6700_set_cp_capidtbl_reply);
    object_class_property_set_description(oc, "cp-capidtbl-reply",
                                          "[stand-in] Answer the 0x92850750 mpr::capidtbl "
                                          "table-transfer RPC: the exact request "
                                          "shapes (src pinned to the fixed qid "
                                          "0x8285074F, the token the cp-capid-reply "
                                          "attach delivered, len 16 with op 2/4 or "
                                          "len 4096 with op 1/3, block[0] 0x400, "
                                          "op-1 indices zeroed) get the 24-byte "
                                          "{0, acked, 0, 0, 0, 0} reply echoing the "
                                          "request's +0x14, published through the "
                                          "cp-peer producer path to the request's "
                                          "src; every other shape is a visible "
                                          "tripwire with no ack and no reply "
                                          "(requires cp-peer=on and cp-capid-reply=on; "
                                          "stage 3 only; default: off)");
    object_class_property_add_bool(oc, "cp-seq-reply",
                                   sony_a6700_get_cp_seq_reply,
                                   sony_a6700_set_cp_seq_reply);
    object_class_property_set_description(oc, "cp-seq-reply",
                                          "[stand-in] Answer the two cold-boot HDMI sequence RPCs "
                                          "through a two-row table: 0x92840747 "
                                          "adf_set_hdmi_format (cmd 0x032f, len 10) and "
                                          "0x909A015A hdmi_set_premium_photo (cmd 0x0102, "
                                          "len 12) get a 12-byte all-zero reply published "
                                          "through the cp-peer producer path to the "
                                          "request's src; every other command on these "
                                          "destinations is a visible tripwire with no ack "
                                          "and no reply (requires cp-peer=on; stage 3 "
                                          "only; default: off)");
    object_class_property_add_bool(oc, "cp-osd-reply",
                                   sony_a6700_get_cp_osd_reply,
                                   sony_a6700_set_cp_osd_reply);
    object_class_property_set_description(oc, "cp-osd-reply",
                                          "[stand-in] Answer the osdTrans requests on 0x9281074E: "
                                          "the 8-byte 0x2001 request (src 0x8280xxxx) "
                                          "gets a 0x20-byte reply carrying an [A] CP "
                                          "pool handle at +0x08, the 0x2002 request "
                                          "(src 0x8280074D) is acked only, both bounded "
                                          "at 8; every other shape is a visible tripwire "
                                          "with no ack and no reply (requires "
                                          "cp-peer=on; stage 3 only; default: off)");
    object_class_property_add(oc, "cp-udate", "uint32",
                              sony_a6700_get_cp_udate,
                              sony_a6700_set_cp_udate, NULL, NULL);
    object_class_property_set_description(oc, "cp-udate",
                                          "[param] E9454 LOOKAHEAD stand-in for the CP udate clock "
                                          "distribution: at this guest time (ms) publish one "
                                          "44-byte cmd-1 message to AP qid 0x809005C5 (src "
                                          "0x909005C5); answer the AP's cmd-2 request on "
                                          "0x909005C5 with a fixed [A] date (2026-12-02 "
                                          "12:00:00, tz 0) at its +0xC reply qid; ack its "
                                          "send-only cmd-4 done (requires cp-peer=on; stage 3; "
                                          "default: 0 = off)");
    object_class_property_add(oc, "cp-front-media", "uint32",
                              sony_a6700_get_cp_front_media,
                              sony_a6700_set_cp_front_media, NULL, NULL);
    object_class_property_set_description(oc, "cp-front-media",
                                          "[param] E9453 LOOKAHEAD stand-in for the CP front media "
                                          "notify (cpapp FUN_00af2cac): at this guest time "
                                          "(ms) publish one 7-byte message {02 00 00 02 00 02 "
                                          "00} (EnFlag RM2, rm2 port_state 1) to AP qid "
                                          "0x8028017C (requires cp-peer=on; stage 3; "
                                          "default 0 = off)");
    object_class_property_add_bool(oc, "sd-slot", sony_a6700_get_sd_slot,
                                   sony_a6700_set_sd_slot);
    object_class_property_set_description(oc, "sd-slot",
                                          "[stand-in] E9453: removable SD SDHCI at 0xF10D2000, SPI 180 "
                                          "(udif mmc0), with a QEMU SD card on IF_SD index 1 "
                                          "when that drive is given (default: off)");
    object_class_property_add_bool(oc, "sd-card-detect", sony_a6700_get_sd_card_detect,
                                   sony_a6700_set_sd_card_detect);
    object_class_property_set_description(oc, "sd-card-detect",
                                          "[stand-in] E9453: report the mmca card as inserted (SCU "
                                          "0xF1388F44 bit 24 = 0 (active low), write protect "
                                          "bit 25 = 0) "
                                          "(requires sd-slot=on; default: off)");
    object_class_property_add_bool(oc, "cp-front-key",
                                   sony_a6700_get_cp_front_key,
                                   sony_a6700_set_cp_front_key);
    object_class_property_set_description(oc, "cp-front-key",
                                          "[stand-in] E9451 LOOKAHEAD stand-in for the CP "
                                          "front-key server 0x90280132: the "
                                          "24-byte sync query (sub 0/1) gets an "
                                          "in-place reply {rc 0, +0x08 CAkey "
                                          "word 0x6000} before its status-0 ack; "
                                          "the word is 0x601 released [I] and "
                                          "set by the ap-keys names menu, play "
                                          "and power (requires cp-peer=on; "
                                          "stage 3 only; default: off)");
    object_class_property_add_bool(oc, "cp-icdt-reply",
                                   sony_a6700_get_cp_icdt_reply,
                                   sony_a6700_set_cp_icdt_reply);
    object_class_property_set_description(oc, "cp-icdt-reply",
                                          "[stand-in] Answer the icdt.ko handle->extent "
                                          "resolve on 0x9061003C (len 0x28, "
                                          "type 0x2a, handle 0x8001/0x8002, "
                                          "all other bytes zero) with the "
                                          "0x802a single-extent reply "
                                          "echoing the handle and carrying "
                                          "the same extent and size the "
                                          "cp-dmm-reply alloc replies "
                                          "returned, published through the "
                                          "cp-peer producer path; every "
                                          "other 0x2a shape is a visible "
                                          "tripwire with no ack and no "
                                          "reply, and with the property off "
                                          "every request keeps today's "
                                          "refusal (requires cp-peer=on; "
                                          "stage 3 only; default: off)");
    object_class_property_add_bool(oc, "cp-adf-016a-reply",
                                   sony_a6700_get_cp_adf016a_reply,
                                   sony_a6700_set_cp_adf016a_reply);
    object_class_property_set_description(oc, "cp-adf-016a-reply",
                                          "[stand-in] Answer the 0x92840747 cmd 0x016a "
                                          "panelevf device info RPC: the exact "
                                          "8-byte request 0d 20 6a 01 08 00 01 "
                                          "80 (dst 0x92840747, len 8) gets a "
                                          "0x12-byte reply carrying panel "
                                          "720x480, EVF 1024x768, panel aspect "
                                          "3 (3:2) and EVF aspect 1 (4:3) at "
                                          "+0x08/+0x0a/+0x0c/+0x0e/+0x10/+0x11 "
                                          "([A] Sony ILCE-6700 published dot "
                                          "counts divided by 3, see the source "
                                          "comment), published through the "
                                          "cp-peer producer path to the "
                                          "request's src; bounded at 8 replies "
                                          "and every other 0x92840747 shape "
                                          "keeps the existing tripwire "
                                          "(requires cp-peer=on; stage 3 only; "
                                          "default: off)");
    object_class_property_add_bool(oc, "cp-adf-async",
                                   sony_a6700_get_cp_adf_async,
                                   sony_a6700_set_cp_adf_async);
    object_class_property_set_description(oc, "cp-adf-async",
                                          "[stand-in] Answer the 0x92840747 cmd 0x0118 "
                                          "vdf_set_panel_out request: the exact "
                                          "22-byte request (0d 20 18 01 16 00 "
                                          "01 80 03 ... with the decoded body "
                                          "ranges) gets the LOW send-ack and "
                                          "then exactly one 12-byte 0x1118 "
                                          "completion 0d 20 18 11 0c 00 01 80 "
                                          "00 00 00 00 addressed to the "
                                          "request's src (the ADF worker's "
                                          "long-lived qid), published through "
                                          "the cp-peer producer path; bounded "
                                          "at 16 completions and every other "
                                          "0x92840747 shape keeps the existing "
                                          "verdict (requires cp-peer=on; stage "
                                          "3 only; default: off)");
    object_class_property_add_bool(oc, "cp-img-set-ack",
                                   sony_a6700_get_cp_img_set_ack,
                                   sony_a6700_set_cp_img_set_ack);
    object_class_property_set_description(oc, "cp-img-set-ack",
                                          "[stand-in] Acknowledge the send-only imaging "
                                          "TYPE_PARAM_SET requests on "
                                          "0x90030001 (len 12, src "
                                          "0x80020002): the four decoded rows "
                                          "IMG-0 0x40b8/0/0, IMG-1 "
                                          "0x40b8/0/1, IMG-2 0x402a/0x80000001/1 "
                                          "and IMG-3 0x40af/0/0 get the LOW "
                                          "send-ack only, nothing is published "
                                          "to the request's src (the AP reads "
                                          "no answer and no CP reply is "
                                          "decoded); bounded at 8 acks per row "
                                          "and every other 0x90030001 shape is "
                                          "a visible tripwire with no ack "
                                          "(requires cp-peer=on; stage 3 only; "
                                          "default: off)");
    object_class_property_add_bool(oc, "cp-img-set-dispres0",
                                   sony_a6700_get_cp_img_set_dispres0,
                                   sony_a6700_set_cp_img_set_dispres0);
    object_class_property_set_description(oc, "cp-img-set-dispres0",
                                          "[stand-in] With cp-img-set-ack=on, also ack "
                                          "IMG-4 0x402a/0x80000001/0 (PID_SET_"
                                          "DISP_RESOLUTION with w2 = 0, the "
                                          "body a boot sends when it loads a "
                                          "stored Display Quality of Standard): "
                                          "LOW send-ack only, nothing "
                                          "published, bounded at 8 acks on its "
                                          "own counter (default: off)");
    object_class_property_add_bool(oc, "cp-adf-status-reply",
                                   sony_a6700_get_cp_adf_status_reply,
                                   sony_a6700_set_cp_adf_status_reply);
    object_class_property_set_description(oc, "cp-adf-status-reply",
                                          "[stand-in] Answer the four 0x92840747 ADF "
                                          "status rows behind the imaging "
                                          "block: ST1 0x0159 len 10 "
                                          "0d 20 59 01 0a 00 01 80 07 00 is "
                                          "send-only and gets the LOW send-ack "
                                          "only; ST2 0x013d len 10 "
                                          "0d 20 3d 01 0a 00 01 80 00 01 and "
                                          "ST3 0x014c len 40 "
                                          "0d 20 4c 01 28 00 01 80 07 01 01 "
                                          "00 00 00 00 00 80 02 e0 01 00*12 "
                                           "and ST4 0x011a len 14 "
                                           "0d 20 1a 01 0e 00 01 80 01 0e 00 "
                                           "0e <code in 1,2,4,6,8,10,14> 00 "
                                           "(LCD layout, the EVF layout is a "
                                           "tripwire) "
                                          "are status-only waits and get the "
                                          "LOW send-ack plus a 12-byte reply "
                                          "{zero, u32 +0x08 = 0} addressed to "
                                          "the request's src (the [A] "
                                          "assumption: mapper A maps 0 -> 0, "
                                          "the only word either caller "
                                          "reads), published through the "
                                          "cp-peer producer path; bounded at "
                                          "8 acks per row, dedupe is the "
                                          "single head-index advance (never "
                                          "the bytes: three byte-identical "
                                          "0x014c requests are three heads), "
                                          "and every other 0x92840747 shape "
                                          "is a visible tripwire with no ack "
                                          "(requires cp-peer=on; stage 3 only; "
                                          "default: off)");
    object_class_property_add_bool(oc, "cp-adf-st5",
                                   sony_a6700_get_cp_adf_st5,
                                   sony_a6700_set_cp_adf_st5);
    object_class_property_set_description(oc, "cp-adf-st5",
                                          "[stand-in] E9292 ST5: answer the 0x92840747 "
                                          "0x0429 len 10 row (body 0d 20 29 04 "
                                          "0a 00 01 80 00 00) with the LOW "
                                          "send-ack only; no reply. Needs "
                                          "cp-adf-status-reply=on (stage 3, "
                                          "cp-peer=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-st5-freq10",
                                   sony_a6700_get_cp_adf_st5_freq10,
                                   sony_a6700_set_cp_adf_st5_freq10);
    object_class_property_set_description(oc, "cp-adf-st5-freq10",
                                          "[stand-in] With cp-adf-status-reply=on, also "
                                          "ack ST5b: the 0x92840747 cmd 0x0429 "
                                          "len 10 body with raw[8] = 0x0a (the "
                                          "stored last_recformat_freq of a PAL "
                                          "100p camera, key 0x02cf1118) and "
                                          "raw[9] = 0; LOW send-ack only, "
                                          "nothing published, bounded at 8 acks "
                                          "on its own counter (default: off)");
    object_class_property_add_bool(oc, "cp-adf-st6",
                                   sony_a6700_get_cp_adf_st6,
                                   sony_a6700_set_cp_adf_st6);
    object_class_property_set_description(oc, "cp-adf-st6",
                                          "[stand-in] E9292 ST6: answer the 0x92840747 "
                                          "0x0500 len 10 row (body 0d 20 00 05 "
                                          "0a 00 01 80 {00,01} 00) with the LOW "
                                          "send-ack only; no reply. Needs "
                                          "cp-adf-status-reply=on (stage 3, "
                                          "cp-peer=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-st7",
                                   sony_a6700_get_cp_adf_st7,
                                   sony_a6700_set_cp_adf_st7);
    object_class_property_set_description(oc, "cp-adf-st7",
                                          "[stand-in] E9292 ST7: answer the 0x92840747 "
                                          "0x0147 len 680 row (header 0d 20 47 "
                                          "01 a8 02 01 80, raw[8] 01, raw[10] "
                                          "00, raw[11] 02) with the LOW send-ack "
                                          "and the 12-byte status-0 reply to "
                                          "src. Needs cp-adf-status-reply=on "
                                          "(stage 3, cp-peer=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-svc909c",
                                   sony_a6700_get_cp_adf_svc909c,
                                   sony_a6700_set_cp_adf_svc909c);
    object_class_property_set_description(oc, "cp-adf-svc909c",
                                          "[stand-in] E9302: answer the 0x909C015B cmd "
                                          "0x0101 len 12 row (body 00 00 01 01 "
                                          "0c 00 01 00 {00,01} 00 00 00) with "
                                          "the LOW send-ack and a 16-byte "
                                          "reply to src: status 0 at +0x08, "
                                          "echo of the flag at +0x0c. Needs "
                                          "cp-adf-status-reply=on (stage 3, "
                                          "cp-peer=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-svc909a",
                                   sony_a6700_get_cp_adf_svc909a,
                                   sony_a6700_set_cp_adf_svc909a);
    object_class_property_set_description(oc, "cp-adf-svc909a",
                                          "[stand-in] E9303: answer the 0x909A015A cmd "
                                          "0x0109 len 12 row (body 00 25 09 01 "
                                          "0c 00 01 00 {00,01} 00 00 00) with "
                                          "the LOW send-ack and a 12-byte "
                                          "reply to src: status 0 at +0x08 "
                                          "(mapper B -> 0). Needs "
                                          "cp-adf-status-reply=on (stage 3, "
                                          "cp-peer=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-svc9284",
                                   sony_a6700_get_cp_adf_svc9284,
                                   sony_a6700_set_cp_adf_svc9284);
    object_class_property_set_description(oc, "cp-adf-svc9284",
                                          "[stand-in] E9304: answer the 0x92840747 cmd "
                                          "0x0161 len 10 row (body 0d 20 61 01 "
                                          "0a 00 01 80 {00..04} 00) with the "
                                          "LOW send-ack and a 12-byte reply to "
                                          "src: status 0 at +0x08 (mapper A "
                                          "-> 0). Needs cp-adf-status-reply=on "
                                          "(stage 3, cp-peer=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-so10",
                                   sony_a6700_get_cp_adf_so10,
                                   sony_a6700_set_cp_adf_so10);
    object_class_property_set_description(oc, "cp-adf-so10",
                                          "[stand-in] F12: ack only the 0x92840747 "
                                          "send-only len-10 rows cmd "
                                          "0x0142/0x015a/0x0145 (sender "
                                          "send_no_wait, decoded [O]); "
                                          "CP-side effect not modelled [A]. "
                                          "Needs cp-adf-status-reply=on "
                                          "(stage 3; default: off)");
    object_class_property_add_bool(oc, "cp-adf-so10-vdf",
                                   sony_a6700_get_cp_adf_so10_vdf,
                                   sony_a6700_set_cp_adf_so10_vdf);
    object_class_property_set_description(oc, "cp-adf-so10-vdf",
                                          "[stand-in] E9418 PROBE: extend cp-adf-so10 "
                                          "with send-only cmds 0x011b, "
                                          "0x0160, 0x0150 (ack only). Needs "
                                          "cp-adf-so10=on (default: off)");
    object_class_property_add_bool(oc, "cp-adf-svc0165-zero",
                                   sony_a6700_get_cp_adf_svc0165_zero,
                                   sony_a6700_set_cp_adf_svc0165_zero);
    object_class_property_set_description(oc, "cp-adf-svc0165-zero",
                                          "[stand-in] E9418 PROBE: 0x92840747 cmd 0x0165 "
                                          "12-byte zero-status stand-in reply "
                                          "(not a verified CP reply). Needs "
                                          "cp-adf-status-reply=on (stage 3; "
                                          "default: off)");
    object_class_property_add_bool(oc, "cp-seq-probe-ackall",
                                   sony_a6700_get_cp_seq_probe_ackall,
                                   sony_a6700_set_cp_seq_probe_ackall);
    object_class_property_set_description(oc, "cp-seq-probe-ackall",
                                          "[stand-in] E9419 PROBE (lookahead, not a "
                                          "contract): ack every otherwise "
                                          "refused async request as "
                                          "send-only (no reply), one log "
                                          "line per row; stage 3 only "
                                          "(default: off)");
    object_class_property_add_bool(oc, "pl330-dmaend-flush",
                                   sony_a6700_get_pl330_dmaend_flush,
                                   sony_a6700_set_pl330_dmaend_flush);
    object_class_property_set_description(oc, "pl330-dmaend-flush",
                                          "[model] E9441: both DMA330 (PL330) controllers "
                                          "discard a channel's leftover MFIFO data "
                                          "at DMAEND, as the DMA-330 TRM specifies, "
                                          "instead of QEMU's stall + LOCKUP fault "
                                          "(dma330.ko over-reads tail bursts; "
                                          "default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-seq-probe-zero-sync",
                                   sony_a6700_get_cp_seq_probe_zero_sync,
                                   sony_a6700_set_cp_seq_probe_zero_sync);
    object_class_property_set_description(oc, "cp-seq-probe-zero-sync",
                                          "[stand-in] E9429 LOOKAHEAD PROBE (not a "
                                          "contract, not a CP reply): send a "
                                          "family-shaped zero-status reply "
                                          "(ADF, HDMI, dataflow 0x2001/0x1000, "
                                          "UFP) to every row the ackall probe "
                                          "acks whose src expects a reply; "
                                          "unknown families stay ack-only "
                                          "and are logged. Needs "
                                          "cp-seq-probe-ackall=on (default: "
                                          "off)");
    object_class_property_add_bool(oc, "cp-hdmi-probe-zero",
                                   sony_a6700_get_cp_hdmi_probe_zero,
                                   sony_a6700_set_cp_hdmi_probe_zero);
    object_class_property_set_description(oc, "cp-hdmi-probe-zero",
                                          "[stand-in] E9426 PROBE: 0x909A015A cmds "
                                          "0x010a/0x0101/0x0117 zero-status "
                                          "12-byte stand-in replies (not "
                                          "verified CP replies). Needs "
                                          "cp-adf-status-reply=on (stage 3; "
                                          "default: off)");
    object_class_property_add_bool(oc, "cp-adf-probe-0329-zero",
                                   sony_a6700_get_cp_adf_probe_0329_zero,
                                   sony_a6700_set_cp_adf_probe_0329_zero);
    object_class_property_set_description(oc, "cp-adf-probe-0329-zero",
                                          "[stand-in] E9426 PROBE: 0x92840747 cmd 0x0329 "
                                          "len 40 -> 12 zero bytes (fabricates "
                                          "'table registered'). Needs "
                                          "cp-adf-status-reply=on (default: "
                                          "off)");
    object_class_property_add_bool(oc, "cp-adf-probe-0327-zero",
                                   sony_a6700_get_cp_adf_probe_0327_zero,
                                   sony_a6700_set_cp_adf_probe_0327_zero);
    object_class_property_set_description(oc, "cp-adf-probe-0327-zero",
                                          "[stand-in] E9426 PROBE: 0x92840747 cmd 0x0327 "
                                          "len 8 -> 28 zero bytes (all "
                                          "capability flags zero). Needs "
                                          "cp-adf-status-reply=on (default: "
                                          "off)");
    object_class_property_add_bool(oc, "cp-adf-svc033f",
                                   sony_a6700_get_cp_adf_svc033f,
                                   sony_a6700_set_cp_adf_svc033f);
    object_class_property_set_description(oc, "cp-adf-svc033f",
                                          "[stand-in] E9362: 0x92840747 cmd 0x033f "
                                          "SYS_GET_SYSTEM_SOUND_ADDRESS row, "
                                          "24-byte status 0 and zero payload "
                                          "(boot-state [O]/[A]). Needs "
                                          "cp-adf-status-reply=on (stage 3; "
                                          "default: off)");
    object_class_property_add_bool(oc, "cp-adf-svc0330",
                                   sony_a6700_get_cp_adf_svc0330,
                                   sony_a6700_set_cp_adf_svc0330);
    object_class_property_set_description(oc, "cp-adf-svc0330",
                                          "[stand-in] E9348: answer the 0x92840747 cmd "
                                          "0x0330 len 10 row (adf_set_volume; "
                                          "body 0d 20 30 03 0a 00 01 80 "
                                          "{00..10} 00) with the LOW send-ack "
                                          "and a 12-byte reply to src: body "
                                          "04 20 11 83 0c 00 01 00 00 00 00 00 "
                                          "(E9347; needs cp-adf-status-reply=on, "
                                          "stage 3; default: off)");
    object_class_property_add_bool(oc, "cp-vdf-timecode",
                                   sony_a6700_get_cp_vdf_timecode,
                                   sony_a6700_set_cp_vdf_timecode);
    object_class_property_set_description(oc, "cp-vdf-timecode",
                                          "[stand-in] Answer the 0x9059000E len 52 VDF "
                                          "set_timecode row (dataflow header + "
                                          "2001 0205 001c 0001, sel 1) with the "
                                          "LOW send-ack and a 36-byte dataflow "
                                          "reply to src: 2001 1205 000c 0001, "
                                          "status 0 (CP VdfSrvcCmdSetTimeCode "
                                          "always replies 0 for this body; needs "
                                          "cp-peer=on, stage 3; default: off)");
    object_class_property_add_bool(oc, "cp-adf-svc9004",
                                   sony_a6700_get_cp_adf_svc9004,
                                   sony_a6700_set_cp_adf_svc9004);
    object_class_property_set_description(oc, "cp-adf-svc9004",
                                          "[stand-in] E9305: answer the 0x90040193 pid "
                                          "0x403d len 16 imaging row (body 05 "
                                          "00 3d 40 {u32 value} {8000|200000} "
                                          "{0,1} 00 00 00, src 0x80020002) with "
                                          "the LOW send-ack and a 12-byte reply "
                                          "to src: type 1, pid 0x403d, +4 echoes "
                                          "the request value, status +8=0xF000. "
                                          "Needs cp-adf-status-reply=on (stage "
                                          "3, cp-peer=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-vdf020b",
                                   sony_a6700_get_cp_adf_vdf020b,
                                   sony_a6700_set_cp_adf_vdf020b);
    object_class_property_set_description(oc, "cp-adf-vdf020b",
                                          "[stand-in] E9555: ack the 0x9059000e cmd 0x020b "
                                          "send-only VDF row (len 40, the head-32 "
                                          "stop of the settings boot); ack only, "
                                          "nothing published, needs cp-peer=on and "
                                          "stage 3 (default: off)");
    object_class_property_add_bool(oc, "cp-adf-svc9004-4037",
                                   sony_a6700_get_cp_adf_svc9004_4037,
                                   sony_a6700_set_cp_adf_svc9004_4037);
    object_class_property_set_description(oc, "cp-adf-svc9004-4037",
                                          "[stand-in] E9314: ack the next 0x90040193 row, "
                                          "pid 0x4037 PID_SET_STILL_UNLOCK "
                                          "(len 16 send-only body 05 00 37 40 "
                                          "0a 00 00 80 12 00 00 00 ff ff ff ff, "
                                          "src 0x80020002), with the LOW "
                                          "send-ack only; the sender "
                                          "set_still_unlock calls "
                                          "execute_infra_cmd_i with a NULL "
                                          "reply buffer and the CP handler "
                                          "FUN_00ac534e publishes nothing, so no "
                                          "reply exists or is invented. Needs "
                                          "cp-adf-svc9004=on (which needs "
                                          "cp-adf-status-reply=on; stage 3, "
                                          "cp-peer=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-img401c",
                                   sony_a6700_get_cp_adf_img401c,
                                   sony_a6700_set_cp_adf_img401c);
    object_class_property_set_description(oc, "cp-adf-img401c",
                                          "[stand-in] E9307: ack the 0x90030001 pid 0x401c "
                                          "len 12 send-only PID set "
                                          "PID_SET_SHUT_DRIVE (body 05 00 1c 40 "
                                          "03 00 00 80 00 00 00 00, src "
                                          "0x80020002) with the LOW send-ack "
                                          "only; the sender "
                                          "set_shut_drive calls "
                                          "execute_infra_cmd_i with a NULL "
                                          "reply buffer, so no reply exists or "
                                          "is invented. Needs "
                                          "cp-adf-status-reply=on and "
                                          "cp-img-set-ack=on (stage 3, "
                                          "cp-peer=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-img404e",
                                   sony_a6700_get_cp_adf_img404e,
                                   sony_a6700_set_cp_adf_img404e);
    object_class_property_set_description(oc, "cp-adf-img404e",
                                          "[stand-in] E9310: ack the 0x90030001 pid "
                                          "0x404e len 8 send-only PID set "
                                          "PID_SET_TRACKING_OFF (body 05 00 4e "
                                          "40 04 00 00 80, src 0x80020002) "
                                          "with the LOW send-ack only; the "
                                          "sender calls execute_infra_cmd_i "
                                          "with a NULL reply buffer, so no "
                                          "reply exists or is invented. Needs "
                                          "cp-adf-status-reply=on and "
                                          "cp-img-set-ack=on (stage 3, "
                                          "cp-peer=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-img4043",
                                   sony_a6700_get_cp_adf_img4043,
                                   sony_a6700_set_cp_adf_img4043);
    object_class_property_set_description(oc, "cp-adf-img4043",
                                          "[stand-in] E9310: ack the 0x90030001 pid "
                                          "0x4043 len 8 send-only PID set "
                                          "PID_SET_P_SHIFT_RESET (body 05 00 43 "
                                          "40 05 00 00 80, src 0x80020002) "
                                          "with the LOW send-ack only; the "
                                          "sender calls execute_infra_cmd_i "
                                          "with a NULL reply buffer, so no "
                                          "reply exists or is invented. Needs "
                                          "cp-adf-status-reply=on and "
                                          "cp-img-set-ack=on (stage 3, "
                                          "cp-peer=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-img4070",
                                   sony_a6700_get_cp_adf_img4070,
                                   sony_a6700_set_cp_adf_img4070);
    object_class_property_set_description(oc, "cp-adf-img4070",
                                          "[stand-in] E9310: ack the 0x90030001 pid "
                                          "0x4070 len 12 send-only PID set "
                                          "PID_SET_BRAKET_STATE_CLEAR (body 05 "
                                          "00 70 40 06 00 00 80 00 00 00 00, "
                                          "src 0x80020002) with the LOW "
                                          "send-ack only; the sender calls "
                                          "execute_infra_cmd_i with a NULL "
                                          "reply buffer, so no reply exists or "
                                          "is invented. Needs "
                                          "cp-adf-status-reply=on and "
                                          "cp-img-set-ack=on (stage 3, "
                                          "cp-peer=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-img4028",
                                   sony_a6700_get_cp_adf_img4028,
                                   sony_a6700_set_cp_adf_img4028);
    object_class_property_set_description(oc, "cp-adf-img4028",
                                          "[stand-in] E9310/E9334: ack the 0x90030001 pid "
                                          "0x4028 len 16 send-only PID set "
                                          "PID_SET_IRIS_DRIVE (body 05 00 28 40 "
                                          "07 00 00 80 00 00 00 00 00 00 00 "
                                          "00, or w1 0x8000001b, src 0x80020002) "
                                          "with the LOW "
                                          "send-ack only; the sender "
                                          "set_iris_drive calls "
                                          "execute_infra_cmd_i with a NULL "
                                          "reply buffer, so no reply exists or "
                                          "is invented. Needs "
                                          "cp-adf-status-reply=on and "
                                          "cp-img-set-ack=on (stage 3, "
                                          "cp-peer=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-img4022",
                                   sony_a6700_get_cp_adf_img4022,
                                   sony_a6700_set_cp_adf_img4022);
    object_class_property_set_description(oc, "cp-adf-img4022",
                                          "[stand-in] E9316: ack the 0x90030001 pid "
                                          "0x4022 len 32 send-only PID set "
                                          "AF area (set_af_area_i; header 05 "
                                          "00 22 40, w1 0x8000000c, w2 "
                                          "0x01400000, src 0x80020002) with "
                                          "the LOW send-ack only; the sender "
                                          "calls execute_infra_cmd_i with a "
                                          "NULL reply buffer, so no reply "
                                          "exists or is invented. Needs "
                                          "cp-adf-status-reply=on and "
                                          "cp-img-set-ack=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-img4023",
                                   sony_a6700_get_cp_adf_img4023,
                                   sony_a6700_set_cp_adf_img4023);
    object_class_property_set_description(oc, "cp-adf-img4023",
                                          "[stand-in] E9322: ack the 0x90030001 pid "
                                          "0x4023 len 12 send-only PID set "
                                          "AF mode (set_af_mode_i via "
                                          "FUN_03600608; header 05 00 23 40, "
                                          "w1 0x8000000d, w2 0x00000003, src "
                                          "0x80020002) with the LOW send-ack "
                                          "only; the sender passes a NULL "
                                          "reply buffer, so no reply exists "
                                          "or is invented. Needs "
                                          "cp-adf-status-reply=on and "
                                          "cp-img-set-ack=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-img4084",
                                   sony_a6700_get_cp_adf_img4084,
                                   sony_a6700_set_cp_adf_img4084);
    object_class_property_set_description(oc, "cp-adf-img4084",
                                          "[stand-in] E9327: ack the 0x90030001 pid "
                                          "0x4084 len 12 send-only PID set "
                                          "AE lock (set_aelock_mode via "
                                          "FUN_036015a4; header 05 00 84 40, "
                                          "w1 0x80000015, w2 0x00000000, src "
                                          "0x80020002) with the LOW send-ack "
                                          "only; the sender passes a NULL "
                                          "reply buffer, so no reply exists "
                                          "or is invented. Needs "
                                          "cp-adf-status-reply=on and "
                                          "cp-img-set-ack=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-svc909a-0127",
                                   sony_a6700_get_cp_adf_svc909a_0127,
                                   sony_a6700_set_cp_adf_svc909a_0127);
    object_class_property_set_description(oc, "cp-adf-svc909a-0127",
                                          "[stand-in] E9338: ack the 0x909A015A cmd 0x0127 "
                                          "len 12 send-only row (FUN_035b45cc; "
                                          "body 00 25 27 01 0c 00 01 00 16 01 "
                                          "2a 80, src 0x81CF dynamic qid), LOW "
                                          "send-ack only, nothing published; "
                                          "needs cp-adf-status-reply=on; "
                                          "stage 3; default: off)");
    object_class_property_add_bool(oc, "cp-adf-img40fb",
                                   sony_a6700_get_cp_adf_img40fb,
                                   sony_a6700_set_cp_adf_img40fb);
    object_class_property_set_description(oc, "cp-adf-img40fb",
                                          "[stand-in] E9328: ack the 0x90030001 pid "
                                          "0x40fb len 12 send-only PID set "
                                          "(FUN_0360151c; header 05 00 fb 40, "
                                          "w1 0x80000017 or 0x8000001a, w2 "
                                          "0x00000000, src "
                                          "0x80020002) with the LOW send-ack "
                                          "only; the sender passes a NULL "
                                          "reply buffer, so no reply exists "
                                          "or is invented. Needs "
                                          "cp-adf-status-reply=on and "
                                          "cp-img-set-ack=on; default: off)");
    object_class_property_add_bool(oc, "cp-adf-img409c",
                                   sony_a6700_get_cp_adf_img409c,
                                   sony_a6700_set_cp_adf_img409c);
    object_class_property_set_description(oc, "cp-adf-img409c",
                                          "[stand-in] E9310: ack the 0x90030001 pid "
                                          "0x409c len 8 send-only PID set "
                                          "PID_SET_RESET_EZOOM_MAG (body 05 00 "
                                          "9c 40 08 00 00 80, src 0x80020002) "
                                          "with the LOW send-ack only; the "
                                          "sender calls execute_infra_cmd_i "
                                          "with a NULL reply buffer, so no "
                                          "reply exists or is invented. Needs "
                                          "cp-adf-status-reply=on and "
                                          "cp-img-set-ack=on (stage 3, "
                                          "cp-peer=on; default: off)");
    object_class_property_add_bool(oc, "cp-dmatx",
                                   sony_a6700_get_cp_dmatx,
                                   sony_a6700_set_cp_dmatx);
    object_class_property_set_description(oc, "cp-dmatx",
                                          "[stand-in] Execute the AP -> CP OSD data "
                                          "transfer that follows the icdt 0x2a "
                                          "resolve: the exact decoded shape "
                                          "(channel 0, bank A, queue 5, slot "
                                          "cmd 0x300, dw-edma v0 list with kind "
                                          "1 data entries, last data kind 9 "
                                          "and a kind-6 link whose llp is the "
                                          "list PA, dst linear from the CP "
                                          "extent the 0x2a reply issued, src "
                                          "readable AP DRAM) is copied into a "
                                          "stub-private CP-side shadow and "
                                          "completed with done bit 5 / INTID "
                                          "198; every other shape is a visible "
                                          "refusal with error bit 16+5 and "
                                          "nothing copied (requires "
                                          "cp-icdt-reply=on and cp-peer=on; "
                                          "stage 3 only; default: off)");
    object_class_property_add_bool(oc, "display-scanout",
                                   sony_a6700_get_display_scanout,
                                   sony_a6700_set_display_scanout);
    object_class_property_set_description(oc, "display-scanout",
                                          "[diagnostic] Stage-1 diagnostic scanout tap: latch "
                                          "at most two windows from the guest's "
                                          "own GPE draw destinations (double "
                                          "buffer), snapshot the whole window "
                                          "from guest DRAM read-only at draw "
                                          "completion into scanout-dir as "
                                          "raw+JSON (E9271, design E9253). Adds "
                                          "no MMIO, IRQ, DMA or guest write; not "
                                          "a panel/scanout model (requires "
                                          "scanout-dir; default: off)");
    object_class_property_add_str(oc, "scanout-dir",
                                  sony_a6700_get_scanout_dir,
                                  sony_a6700_set_scanout_dir);
    object_class_property_set_description(oc, "scanout-dir",
                                          "[diagnostic] Existing directory the tap writes "
                                          "its raw+JSON snapshots into; required "
                                          "with display-scanout=on and never "
                                          "created by the machine (must not "
                                          "contain ',', '=', '\"' or '\\')");
    object_class_property_add(oc, "scanout-max-frames", "uint32",
                              sony_a6700_get_scanout_max_frames,
                              sony_a6700_set_scanout_max_frames, NULL, NULL);
    object_class_property_set_description(oc, "scanout-max-frames",
                                          "[diagnostic] Maximum snapshot pairs written per "
                                          "run, clamped to [1, 1024]; later "
                                          "draws are counted and logged but not "
                                          "written (default: 64)");
    object_class_property_add_bool(oc, "scanout-console",
                                   sony_a6700_get_scanout_console,
                                   sony_a6700_set_scanout_console);
    object_class_property_set_description(oc, "scanout-console",
                                          "[diagnostic] Create a graphic console head 0 that "
                                          "shows the last tapped window, so HMP "
                                          "screendump -f png works under "
                                          "-display none; alpha is dropped and "
                                          "the raw+JSON receipt stays "
                                          "authoritative (default: on)");
    object_class_property_add(oc, "scanout-base", "uint64",
                              sony_a6700_get_scanout_base,
                              sony_a6700_set_scanout_base, NULL, NULL);
    object_class_property_set_description(oc, "scanout-base",
                                          "[diagnostic] Optional [A] fixed window: low DRAM "
                                          "alias PA of the surface, used instead "
                                          "of the first-draw latch (all-or-none "
                                          "with scanout-width/height/stride/"
                                          "format)");
    object_class_property_add(oc, "scanout-width", "uint32",
                              sony_a6700_get_scanout_width,
                              sony_a6700_set_scanout_width, NULL, NULL);
    object_class_property_set_description(oc, "scanout-width",
                                          "[diagnostic] Optional [A] fixed window width in "
                                          "pixels (see scanout-base)");
    object_class_property_add(oc, "scanout-height", "uint32",
                              sony_a6700_get_scanout_height,
                              sony_a6700_set_scanout_height, NULL, NULL);
    object_class_property_set_description(oc, "scanout-height",
                                          "[diagnostic] Optional [A] fixed window height in "
                                          "pixels (see scanout-base)");
    object_class_property_add(oc, "scanout-stride", "uint32",
                              sony_a6700_get_scanout_stride,
                              sony_a6700_set_scanout_stride, NULL, NULL);
    object_class_property_set_description(oc, "scanout-stride",
                                          "[diagnostic] Optional [A] fixed window stride in "
                                          "pixels, >= width (see scanout-base)");
    object_class_property_add_str(oc, "scanout-format",
                                  sony_a6700_get_scanout_format,
                                  sony_a6700_set_scanout_format);
    object_class_property_set_description(oc, "scanout-format",
                                          "[diagnostic] Optional [A] fixed window format: "
                                          "rgba4444 (16 bpp, R in bits 15..12) "
                                          "or rgba8888/rrggbbaa32 (32 bpp "
                                          "0xRRGGBBAA little-endian); selects "
                                          "the fixed window when set");
    sony_a6700_tb_class_props(oc);
    sony_a6700_rc_class_props(oc);
    sony_a6700_uart_tap_class_props(oc);
    a6700_opts_class_init(oc);      /* P-004 E1: explicit-set tracking and models= (after every property) */
}

static const TypeInfo sony_a6700_machine_type = {
    .name       = MACHINE_TYPE_NAME("sony-a6700"),
    .parent     = TYPE_MACHINE,
    .instance_size = sizeof(SonyA6700MachineState),
    .instance_init = sony_a6700_instance_init,
    .class_init = sony_a6700_machine_class_init,
    .interfaces = A6700_MACHINE_INTERFACES,
};

static void sony_a6700_machine_register(void)
{
    type_register_static(&sony_a6700_machine_type);
}

type_init(sony_a6700_machine_register)
