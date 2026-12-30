/*
 * The CP's audio DMA, page 0xF48A1000: three ports, 0x400 apart.  [O] CP image (accessors
 * 0x00B46DD4..0x00B46E1E, 0x0050FB10..0x0050FE24): +0x00 ring address, +0x04 ring bytes, +0x0C
 * start address, +0x10 stop address of a one-shot transfer, +0x14 address reached, +0x1C
 * running, +0x2C bit 0 stop, +0x30 control, +0x38 bit 0 start.  The driver polls +0x14 and
 * +0x1C from a software timer; no interrupt belongs to the block.  [O] 48 kHz (frames per video
 * field table 0x00511DD0: 800.8 at 59.94 Hz); bytes per frame by the mode in 0xF48A0C20: 1 = 4,
 * 2 = 8, else 12 (0x00511C74).  [I] port 0 is the capture ring (the driver takes its address as
 * the input write pointer), ports 1 and 2 only read memory.  [A] the captured signal is an
 * artificial microphone (owner decision 2026-12-30): a steady sine at -20 dBFS, 1 kHz left and
 * 500 Hz right, for mode 1 as two signed 16-bit samples; other modes give silence ([U] their
 * sample layout).  The tones repeat after 96 frames, so the ring is filled once per start or
 * format change and the running port only moves its address.  [U] the sample clock's source and the serial port behind it.  [O] The driver starts port 0 about 0.2 s
 * before it writes the format register 0xF48A0C20 (mode 1), and the ring it sized for mode 1
 * (180 units of 0x1800 bytes = 1536 frames of 4 bytes) is consumed by the ADF at one unit per
 * 32 ms; so the byte rate follows the register as it is now, not as it was at the start.
 *
 * No timer and no event: the address is computed from guest time when it is read.  The other
 * registers of the page are storage.  Include after the QEMU headers (and a6700-layout.h).
 */
#ifndef HW_MISC_A6700_CPAUDIO_H
#define HW_MISC_A6700_CPAUDIO_H

#define A6700_CPAUDIO_BASE      0xF48A1000ULL
#define A6700_CPAUDIO_MODE      0xF48A0C20ULL
#define A6700_CPAUDIO_SIZE      0x1000
#define A6700_CPAUDIO_PORTS     3
#define A6700_CPAUDIO_STRIDE    0x400
#define A6700_CPAUDIO_HZ        48000
#define A6700_CPAUDIO_MAX_RING  0x1000000   /* [A] bound on the ring filled at start */
#define A6700_CPAUDIO_LEVEL     3277        /* [A] -20 dBFS */

typedef struct A6700CpAudio {
    MemoryRegion mr;
    uint32_t r[A6700_CPAUDIO_SIZE / 4];
    int64_t t0[A6700_CPAUDIO_PORTS];
    uint32_t rate[A6700_CPAUDIO_PORTS];     /* bytes per second; 0 = stopped */
} A6700CpAudio;

/* Bytes per second of the frame format now in 0xF48A0C20. */
static uint32_t a6700_cpaudio_byte_rate(void)
{
    uint32_t mode = address_space_ldl_le(&address_space_memory, A6700_CPAUDIO_MODE,
                                         MEMTXATTRS_UNSPECIFIED, NULL);

    return A6700_CPAUDIO_HZ * (mode == 1 ? 4 : mode == 2 ? 8 : 12);
}

/* Fills the capture ring (port 0) with the microphone signal in the current format. */
static void a6700_cpaudio_fill(const A6700CpAudio *s)
{
    uint32_t base = s->r[0], size = s->r[1];
    g_autofree uint8_t *buf = NULL;

    if (!size || size > A6700_CPAUDIO_MAX_RING) {
        return;
    }
    buf = g_malloc0(size);
    if (s->rate[0] == A6700_CPAUDIO_HZ * 4) {
        for (uint32_t i = 0; i < size / 4; i++) {
            stw_le_p(buf + i * 4, (int)lrint(A6700_CPAUDIO_LEVEL * sin(2 * M_PI * (i % 48) / 48)));
            stw_le_p(buf + i * 4 + 2, (int)lrint(A6700_CPAUDIO_LEVEL * sin(2 * M_PI * (i % 96) / 96)));
        }
    }
    address_space_write(&address_space_memory, base, MEMTXATTRS_UNSPECIFIED, buf, size);
}

/* Brings +0x14 (and the running state) of a port up to the present. */
static void a6700_cpaudio_settle(A6700CpAudio *s, unsigned n)
{
    uint32_t *p = &s->r[n * A6700_CPAUDIO_STRIDE / 4];
    uint32_t base = p[0], size = p[1], start = p[3], end = p[4];
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t rate;
    uint64_t done;

    if (!s->rate[n] || !size) {
        return;
    }
    rate = a6700_cpaudio_byte_rate();
    if (rate != s->rate[n]) {
        /* The format changed while running: keep what was transferred so far. */
        done = muldiv64(now - s->t0[n], s->rate[n], NANOSECONDS_PER_SECOND);
        s->t0[n] = now - muldiv64(done, NANOSECONDS_PER_SECOND, rate);
        s->rate[n] = rate;
        if (n == 0) {
            a6700_cpaudio_fill(s);
        }
    }
    done = muldiv64(now - s->t0[n], s->rate[n], NANOSECONDS_PER_SECOND) & ~3ULL;
    if (start - base >= size) {
        start = base;
    }
    if (end > start && end - base <= size && done >= end - start) {
        p[5] = end;                         /* one-shot: at its stop address */
        s->rate[n] = 0;
        return;
    }
    p[5] = base + (start - base + done) % size;
}

static uint64_t a6700_cpaudio_read(void *opaque, hwaddr offset, unsigned size)
{
    A6700CpAudio *s = opaque;
    unsigned n = offset / A6700_CPAUDIO_STRIDE, reg = offset % A6700_CPAUDIO_STRIDE;

    if (n < A6700_CPAUDIO_PORTS && (reg == 0x14 || reg == 0x1C)) {
        a6700_cpaudio_settle(s, n);
        if (reg == 0x1C) {
            return s->rate[n] != 0;
        }
    }
    return s->r[offset / 4];
}

static void a6700_cpaudio_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    A6700CpAudio *s = opaque;
    unsigned n = offset / A6700_CPAUDIO_STRIDE, reg = offset % A6700_CPAUDIO_STRIDE;
    uint32_t *p;

    s->r[offset / 4] = value;
    if (n >= A6700_CPAUDIO_PORTS || !(value & 1) || (reg != 0x2C && reg != 0x38)) {
        return;
    }
    p = &s->r[n * A6700_CPAUDIO_STRIDE / 4];
    a6700_cpaudio_settle(s, n);
    s->rate[n] = 0;
    if (reg == 0x2C) {
        return;
    }
    s->rate[n] = a6700_cpaudio_byte_rate();
    s->t0[n] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    p[5] = p[3];
    if (n == 0) {
        a6700_cpaudio_fill(s);
    }
}

static const MemoryRegionOps a6700_cpaudio_ops = {
    .read = a6700_cpaudio_read,
    .write = a6700_cpaudio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const VMStateDescription vmstate_a6700_cpaudio = {
    .name = "a6700-cp-audio",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(r, A6700CpAudio, A6700_CPAUDIO_SIZE / 4),
        VMSTATE_INT64_ARRAY(t0, A6700CpAudio, A6700_CPAUDIO_PORTS),
        VMSTATE_UINT32_ARRAY(rate, A6700CpAudio, A6700_CPAUDIO_PORTS),
        VMSTATE_END_OF_LIST()
    },
};

static void a6700_cpaudio_reset(void *opaque)
{
    A6700CpAudio *s = opaque;

    memset(s->r, 0, sizeof(s->r));
    memset(s->rate, 0, sizeof(s->rate));
}

static void a6700_cpaudio_create(MemoryRegion *sysmem, int priority)
{
    A6700CpAudio *s = g_new0(A6700CpAudio, 1);

    memory_region_init_io(&s->mr, NULL, &a6700_cpaudio_ops, s, "a6700-cp-audio",
                          A6700_CPAUDIO_SIZE);
    memory_region_add_subregion_overlap(sysmem, A6700_CPAUDIO_BASE, &s->mr, priority);
    vmstate_register(NULL, (int)(A6700_CPAUDIO_BASE >> 12), &vmstate_a6700_cpaudio, s);
    qemu_register_reset(a6700_cpaudio_reset, s);
}

#endif
