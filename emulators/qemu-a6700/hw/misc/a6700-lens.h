/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ILCE-6700 generic E-mount lens on the CP (sony-a6700-cp cp-lens, default on; =off: empty mount).
 * See a6700-lens.c for the contract.
 */
#ifndef A6700_LENS_H
#define A6700_LENS_H

/*
 * gpio: the CP a6700-gpio (lens pins); mf: the lens's AF/MF switch stands at MF.  Its UART DMA runs
 * through the PL080 (a6700-pl080.c), which must exist before this.
 */
void a6700_lens_create(DeviceState *gpio, bool mf);

/* The aperture the lens stands at: 0x1000 + 256 * Av (N^2 = 2^Av); F2.8 before the lens exists. */
uint16_t a6700_lens_aperture(void);

/* The focus position the lens stands at. */
uint16_t a6700_lens_focus(void);

/* One V of the body: the lens sends its per-V frame; frame: this V starts a sensor frame (the scan's time unit). */
void a6700_lens_vd(bool frame);

#endif
