/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ILCE-6700 SPI0 (ARM PL022 at 0xF1017000) with master and slave mode and an optional
 * AP <-> CP link chardev (spi0-link / cp-spi0-link).  See a6700-spi0.c for the contract.
 */
#ifndef A6700_SPI0_H
#define A6700_SPI0_H

/* DeviceState comes from qemu/typedefs.h (qemu/osdep.h); include this after osdep. */

#define TYPE_A6700_SPI0 "a6700-spi0"

/* Link wire (little-endian): 4-byte header {u8 magic 'S', u8 type, u16 payload length}. */
#define A6700_SPI0_LINK_MAGIC     0x53
#define A6700_SPI0_LINK_VERSION   1
#define A6700_SPI0_LINK_HELLO     0x01  /* {u8 version, u8 role (1 master/AP, 2 slave/CP), u16 0} */
#define A6700_SPI0_LINK_XFER      0x10  /* master -> slave: n x u16 words clocked with CS held */
#define A6700_SPI0_LINK_XFER_RESP 0x11  /* slave -> master: the n words the slave shifted out */
#define A6700_SPI0_LINK_LINE      0x20  /* {u8 line (0 REQ master->slave, 1 ACK slave->master), u8 level} */
#define A6700_SPI0_LINK_SCU       0x30  /* master -> slave: {u32 AP SCU offset 0xF1C/0xF20, u32 value} */
#define A6700_SPI0_LINK_SYNC      0x40  /* master -> slave: {u8 max RX level, 3 x 0} (host flow control) */
#define A6700_SPI0_LINK_SYNC_RESP 0x41  /* {u8 rx level, u8 tx level, u8 cr1, u8 0, u32 overruns} */
#define A6700_SPI0_LINK_MEM_WR      0x50  /* plan Q.3 / AM: {u64 addr, u32 n, n bytes}, posted; AP -> CP and CP -> AP */
#define A6700_SPI0_LINK_MEM_RD      0x51  /* plan Q.3 / AM: {u64 addr, u32 n}, answered at once by the paused peer */
#define A6700_SPI0_LINK_MEM_RD_RESP 0x52  /* plan Q.3 / AM: {u32 status, n bytes when status 0} */
#define A6700_SPI0_LINK_MEM_LINE    0x54  /* plan AM: {u8 line 3..6, 3 x 0}, one doorbell pulse, in the MEM stream */
#define A6700_SPI0_LINK_ERROR     0x7F  /* text */

/* plan Q.1: LINE id of the PRSNT net (CP -> AP, level 1 = CP drives P0.21 high; plan R.1); ids 0 and 1 are REQ and ACK. */
#define A6700_SPI0_LINE_PRSNT     2

/*
 * plan AM doorbell lines (MEM_LINE ids; the AP-CP board link).  Each level change of the sender's pin is one
 * 0-1-0 pulse at the receiver's input at the sender's stamp (E9864 H7 [A]: the wire is not declared by any
 * image).  AP -> CP: P18.9 -> CP GIC INTID 290, P18.8 -> INTID 289.  CP -> AP: P18.3 -> AP GPIO P17.4 (INTID 92),
 * P18.2 -> AP GPIO P17.3 (INTID 91).
 */
#define A6700_SPI0_LINE_AP_P18_9  3
#define A6700_SPI0_LINE_AP_P18_8  4
#define A6700_SPI0_LINE_CP_P18_3  5
#define A6700_SPI0_LINE_CP_P18_2  6
/* LINE id 7 (CP -> AP): the CP's XPOWEROFF level, its P1.3, wired to AP P1.3 (the AP's C2M_OFF) */
#define A6700_SPI0_LINE_CP_OFF    7

/* plan Q.3 / AM MEM_RD_RESP status */
#define A6700_SPI0_MEM_OK          0  /* the n bytes follow */
#define A6700_SPI0_MEM_UR          1  /* not RAM on the CP: unsupported request (all ones) */
#define A6700_SPI0_MEM_UNSTAGGERED 2  /* the peer is running: the link stops (pcie-mem-unstaggered) */
#define A6700_SPI0_MEM_FAIL        3  /* plan AM: the AP refused a reverse access (fail closed; it stops too) */

/*
 * spi0-boundary-apply (plan P.1): HELLO version 2 when on; every frame except HELLO and ERROR then
 * carries an 8-byte little-endian sender stamp ahead of its payload (data: the boundary ns of its
 * flush; LINE/SCU: the sender's guest ns at the write). A peer without stamps fails the link.
 * pcie-mem-link (plan Q.3): HELLO version 3 when on (stamped, plus the MEM frames); peers must agree.
 * plan AM: HELLO version 4 when on (the MEM frames carry u64 bus addresses, the reverse direction and the
 * doorbell lines); a version 3 peer is refused.
 */
#define A6700_SPI0_LINK_VERSION_STAMPED 2
#define A6700_SPI0_LINK_VERSION_MEM     4

#define A6700_SPI0_ROLE_MASTER 1
#define A6700_SPI0_ROLE_SLAVE  2

/* Slave side: an AP SCU CP_RESET (+0xF1C) / CP_BOOTMODE (+0xF20) write arrived on the link. */
typedef void (*A6700Spi0ScuFn)(void *opaque, uint32_t offset, uint32_t value);

void a6700_spi0_set_scu_handler(DeviceState *dev, A6700Spi0ScuFn fn, void *opaque);
/* Master side: forward an AP SCU write; logged and dropped when no peer is connected. */
void a6700_spi0_send_scu(DeviceState *dev, uint32_t offset, uint32_t value);
/* Drive line-out again with the peer's level (after a machine reset reloaded the GPIO inputs). */
void a6700_spi0_redrive(DeviceState *dev);
/* Frames that crossed the link in this process (sent, received), for the lockstep drift guard. */
void a6700_spi0_frame_counts(uint64_t *tx, uint64_t *rx);
/* wr_tx, wr_rx, rd, rev_wr_tx, rev_wr_rx, rev_rd of a6700_spi0_mem_json(), its rev_pending, and the PRSNT level */
void a6700_spi0_mem_counts(uint64_t v[6], uint64_t *rev_pending, int32_t *prsnt);

/*
 * spi0-boundary-apply (plan P.1, file scope).  Set before the device is realized; the machine turns it
 * on only with a link and timebase-quantum-ns > 0.  The timebase notes each boundary it reaches.
 */
void a6700_spi0_set_boundary_apply(bool on);
void a6700_spi0_note_boundary(int64_t ns);
/* plan U.1.2: the next stop is an SIO cut, not a boundary: the outbox stays queued until the boundary. */
void a6700_spi0_note_cut(void);
/* Frames received and not yet taken by spi0-apply, and scheduled level frames not yet fired. */
bool a6700_spi0_queue_counts(uint64_t *queued, uint64_t *pending);
/* spi0-apply at the paused boundary: returns NULL, or the reason it was refused. */
const char *a6700_spi0_apply(DeviceState *dev);

/*
 * plan Q (file scope, set before the device is realized like spi0-boundary-apply): pcie-prsnt-net
 * (the PRSNT LINE id, CP -> AP) and pcie-mem-link (MEM frames, HELLO version 3).
 */
void a6700_spi0_set_prsnt(bool on);
void a6700_spi0_set_mem_link(bool on);
/* plan Q.1: the PRSNT net level this device drives (CP side, 0 = not driven high, plan R.1). */
int a6700_spi0_prsnt_level(DeviceState *dev);
/*
 * plan Q.3 AP side: a posted store (queued, sent at the stop) and a load (sync, paused CP).
 * Forward: addr is the CP local address.
 */
bool a6700_spi0_mem_write(DeviceState *dev, uint64_t addr, uint64_t data, unsigned size);
bool a6700_spi0_mem_read(DeviceState *dev, uint64_t addr, unsigned size, uint64_t *data);
/*
 * plan AO (G2): a DMA load of n bytes (1..A6700_SPI0_MEM_RD_MAX) at the CP local address into buf, one round trip.
 * The AP's own queued stores overlay the answer.  A6700_SPI0_RD_OK: buf holds the bytes.  A6700_SPI0_RD_UR: the CP answered
 * an unsupported request (not RAM); buf is not written and the caller sets its error bit, never all ones.
 * A6700_SPI0_RD_STOP: the VM is stopped (named), no value.  CPU loads keep a6700_spi0_mem_read (all ones on UR).
 */
enum { A6700_SPI0_RD_OK, A6700_SPI0_RD_UR, A6700_SPI0_RD_STOP };
void a6700_spi0_set_mem_fill(void (*fill)(uint64_t addr, uint32_t n));
bool a6700_spi0_mem_peer(DeviceState *dev);
int a6700_spi0_mem_read_buf(DeviceState *dev, uint64_t addr, uint32_t n, uint8_t *buf);
/* plan AC.1: data bytes per posted-store record, and the free records left in the AP posted-store queue. */
#define A6700_SPI0_MEM_REC_BYTES 256
uint32_t a6700_spi0_mem_free(void);
/*
 * [A] The payload rate of the AP-CP link that the timed DMA engines use (the AP's DW eDMA and GPL slots, the CP DMAC's
 * retry spacing): 250 MB/s, one constant.  Context [O E6700013]: the real link is LnkSta 0x1041, x4 at 2.5 GT/s (about
 * 1 GB/s after 8b/10b); the model keeps the x1 figure of the first DW model (AA.1), no other number is derived.
 */
#define A6700_PCIE_RATE_BPS 250000000ULL
/* plan Q.3 counters: the "pcie_mem" object of the boundary JSON for this device's role. */
char *a6700_spi0_mem_json(DeviceState *dev);

/*
 * plan AM reverse link (file scope, one SPI0 endpoint per process).  The CP side (slave) issues reverse stores
 * and loads at CP bus addresses 0x8_xxxxxxxx; src and pc name the caller in a refusal (fail closed: the VM stops).
 * A load returns at most A6700_SPI0_MEM_RD_MAX bytes per frame, in both directions (plan AO: forward DMA reads too).
 */
#define A6700_SPI0_MEM_RD_MAX     4096
#define A6700_SPI0_MEM_RD_REV_MAX A6700_SPI0_MEM_RD_MAX
bool a6700_spi0_mem_write_rev(DeviceState *dev, uint64_t bus, uint64_t data, unsigned size, const char *src,
                              uint64_t pc);
bool a6700_spi0_mem_read_rev(DeviceState *dev, uint64_t bus, uint32_t n, uint8_t *buf, const char *src,
                             uint64_t pc);
/* plan AO: a named fail-stop of the memory link raised by the machine (the VM is stopped, why and what are logged). */
void a6700_spi0_mem_fail(DeviceState *dev, const char *why, const char *what);
/*
 * plan AM: the AP machine's check of one reverse access at bus address bus (len bytes; write: a store).
 * Returns NULL with the AP physical address in *pa, or the refusal (the link stops with it).
 */
typedef const char *(*A6700Spi0RevFn)(void *opaque, uint64_t bus, uint32_t len, bool write, uint64_t *pa);
void a6700_spi0_set_rev_check(DeviceState *dev, A6700Spi0RevFn fn, void *opaque);

#endif
