/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef A6700_IMOLA_H
#define A6700_IMOLA_H

/* AP video encoder core, command-level model (`imola`); see a6700-imola.c. */
void a6700_imola_create(MemoryRegion *sysmem, qemu_irq irq, DeviceState *link);

#endif
