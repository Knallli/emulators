/*
 * SABIN / SA core register block, shared by the AP's vector units (sony-a6700.c) and the CP's
 * SA cores (sony-a6700-cp.c).  [O] both firmwares: +0x00 bit0 interrupt enable, +0x04 bit0 run,
 * program address +0x30/+0x60, parameter block word addresses +0x110..; channel 0 has status
 * +0x100, pending +0x104 (write 1 to clear) and enable +0x108.  Program images carry the header
 * magic 0x91130AAA and their name at +0x14, 0x100 bytes below the program.  The microcode is not
 * executed: the owner's run() recognises the program by that name and returns the time the job
 * takes, or a negative value for one it does not know, which then stays running.
 * Include after the QEMU headers (and after a6700-layout.h).
 */
#ifndef HW_MISC_A6700_SABIN_H
#define HW_MISC_A6700_SABIN_H

#define A6700_SABIN_SIZE      0x1000
#define A6700_SABIN_PENDING   (0x104 / 4)
#define A6700_SABIN_ENABLE    (0x108 / 4)
#define A6700_SABIN_PENDING2  (0x204 / 4)   /* channel 2, only the AP's audio jobs use it */
#define A6700_SABIN_ENABLE2   (0x208 / 4)
#define A6700_SABIN_HDR       0x100
#define A6700_SABIN_MAGIC     0x91130AAAu

typedef struct A6700Sabin A6700Sabin;
struct A6700Sabin {
    MemoryRegion mr;
    qemu_irq irq;
    qemu_irq irq2;                  /* channel 2, NULL where not wired */
    QEMUTimer *timer;
    uint32_t r[A6700_SABIN_SIZE / 4];
    bool level;
    unsigned refused;
    uint32_t done_bits;             /* pending bits of a finished job; 0: the enabled ones */
    int64_t (*run)(A6700Sabin *s);
    void (*bell)(A6700Sabin *s, uint32_t value);   /* write to +0x0C, NULL where not used */
    struct A6700ApAudio *job;                    /* the owner's state of a streaming program */
    bool stay;                      /* the running job raises its events but keeps the run bit */
};

static void a6700_sabin_update(A6700Sabin *s)
{
    bool level = (s->r[0] & 1) && (s->r[A6700_SABIN_PENDING] & s->r[A6700_SABIN_ENABLE] & 0xFF);

    if (level != s->level) {
        s->level = level;
        qemu_set_irq(s->irq, level);
    }
    if (s->irq2) {
        qemu_set_irq(s->irq2, (s->r[0] & 1) &&
                              (s->r[A6700_SABIN_PENDING2] & s->r[A6700_SABIN_ENABLE2] & 0xFF));
    }
}

static void a6700_sabin_done(void *opaque)
{
    A6700Sabin *s = opaque;

    if (!s->stay) {
        s->r[1] &= ~1u;             /* [A] the run bit drops */
    }
    s->r[0x100 / 4] |= 1;
    s->r[A6700_SABIN_PENDING] |= s->done_bits ? s->done_bits : s->r[A6700_SABIN_ENABLE] & 0xFF;
    if (s->irq2 && !s->done_bits) {
        s->r[A6700_SABIN_PENDING2] |= s->r[A6700_SABIN_ENABLE2] & 0xFF;
    }
    a6700_sabin_update(s);
}

static uint64_t a6700_sabin_read(void *opaque, hwaddr offset, unsigned size)
{
    A6700Sabin *s = opaque;

    return s->r[offset / 4];
}

static void a6700_sabin_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    A6700Sabin *s = opaque;
    uint32_t old = s->r[offset / 4];

    if (offset == A6700_SABIN_PENDING * 4 || (s->irq2 && offset == A6700_SABIN_PENDING2 * 4)) {
        s->r[offset / 4] = old & ~(uint32_t)value;
        a6700_sabin_update(s);
        return;
    }
    s->r[offset / 4] = value;
    if (offset == 0x0C && s->bell) {
        s->bell(s, value);
    }
    if (offset == 4) {
        if ((value & 1) && !(old & 1)) {
            int64_t ns = s->run(s);

            if (ns >= 0) {
                timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns);
            }
        } else if (!(value & 1)) {
            timer_del(s->timer);
            s->stay = false;
        }
    }
    a6700_sabin_update(s);
}

static const MemoryRegionOps a6700_sabin_ops = {
    .read = a6700_sabin_read,
    .write = a6700_sabin_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

#define A6700_SABIN_VMSTATE_FIELDS                                          \
    (const VMStateField[]) {                                                \
        VMSTATE_UINT32_ARRAY(r, A6700Sabin, A6700_SABIN_SIZE / 4),          \
        VMSTATE_BOOL(level, A6700Sabin),                                    \
        VMSTATE_TIMER_PTR(timer, A6700Sabin),                               \
        VMSTATE_END_OF_LIST()                                               \
    }

static void a6700_sabin_reset(void *opaque)
{
    A6700Sabin *s = opaque;

    timer_del(s->timer);
    memset(s->r, 0, sizeof(s->r));
    s->level = false;
    qemu_set_irq(s->irq, 0);
}

static A6700Sabin *a6700_sabin_create(MemoryRegion *sysmem, hwaddr base, int priority, qemu_irq irq,
                               const char *name, const VMStateDescription *vmsd,
                               uint32_t done_bits, int64_t (*run)(A6700Sabin *s))
{
    A6700Sabin *s = g_new0(A6700Sabin, 1);

    s->irq = irq;
    s->done_bits = done_bits;
    s->run = run;
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, a6700_sabin_done, s);
    memory_region_init_io(&s->mr, NULL, &a6700_sabin_ops, s, name, A6700_SABIN_SIZE);
    memory_region_add_subregion_overlap(sysmem, base, &s->mr, priority);
    vmstate_register(NULL, (int)(base >> 12), vmsd, s);
    qemu_register_reset(a6700_sabin_reset, s);
    return s;
}

#endif
