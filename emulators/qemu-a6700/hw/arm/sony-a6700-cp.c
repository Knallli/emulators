/*
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Sony ILCE-6700 co-processor (CP) firmware machine - standalone research scaffold.
 *
 * Runs cpapp-b.bin (flat ARM32 image, load PA = entry = 0x00108000) on the configured
 * AArch32 cores (default 4); the opt-in cp-loader-exec mode starts the same cores in
 * AArch64 EL3 at 0xFE049000 first. RAM layout: [O] the memcfg lines of tomco.txt as attribute windows; [I] DRAM
 * is one contiguous block [0, 0x10000000) (see cp_ram).
 * The 0xD4000000 range is memcfg "du" (device-uncached) and is mapped as plain
 * RAM here [A]. Everything else in the 32-bit space is a catch-all MMIO window that
 * is FAIL-CLOSED: the first access prints an UNMAPPED line and exits with status 2.
 * mmio-stop=off is a diagnostic mode that logs the first 64 distinct addresses once
 * and answers 0; it is never the default. This is not a verified SoC model.
 *
 * Opt-in cp-loader-exec=on instead resets cortex-a53 cores with EL3/EL2 at the
 * AArch64 loader_spi.bin link base (0xFE049000) and aliases the first 256 MiB of
 * cp_ram[0] at 0x8_00000000. The loader releases cp-cores 2..4 itself through the
 * 0xFE005000 mailbox and every core erets to the real cpapp entry (0x00108000,
 * AArch32 SVC). The default Cortex-A15 AArch32 path is unchanged.
 *
 * Opt-in cp-timer-irq=on adds the one hardware contract the CP's own OSAL sleep
 * needs: the PBL timer's compare-match interrupt (see CP_TIMER_INTID0 below).
 * With it off (default) the timer is plain storage with no compare event, exactly
 * as every receipt before E9224 recorded it ("compare <- ... (no reload/irq)").
 */

#include "qemu/osdep.h"
#include "a6700-qemu-compat.h"
#include <errno.h>
#include <math.h>
#ifndef _WIN32
#include <sys/mman.h>
#include <sys/stat.h>
#endif
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "chardev/char-fe.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "qemu/timer.h"
#include "qemu/rr-resume.h"
#include "hw/boards.h"
#include "hw/irq.h"
#include "hw/loader.h"
#include "system/reset.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "system/system.h"
#include "system/runstate.h"
#include "qemu/host-utils.h"
#include "migration/blocker.h"
#include "exec/address-spaces.h"
#include "qemu/rcu.h"
#include "hw/char/pl011.h"
#include "hw/intc/arm_gic.h"
#include "hw/cpu/cluster.h"
#include "exec/icount.h"
#include "hw/sysbus.h"
#include "hw/misc/unimp.h"
#include "qemu/plugin.h"
#include "target/arm/cpu.h"
#include "target/arm/gtimer.h"
#include "target/arm/cpregs.h"
#include "target/arm/internals.h"
#include "target/arm/arm-powerctl.h"
#include "target/arm/multiprocessing.h"
#include "a6700-ckpt.h"    /* state sections and arena of the boot checkpoint: after the QEMU headers */
#include "a6700-layout.h"     /* before any header that calls vmstate_register() */
#include "qemu/a6700-spin.h"
#include "a6700-timebase.h"
#include "a6700-runctl.h"
#include "a6700-uart-tap.h"
#include "../misc/a6700-lens.h"
#include "a6700-logrl.h"
#include "a6700-sha.h"
#include "a6700-snap.h"
#include "hw/misc/a6700-sabin.h"
#include "hw/misc/a6700-cpaudio.h"
#include "../misc/a6700-rcpix.h"
#include "../misc/a6700-spi0.h"
#include "../misc/a6700-aspi.h"
#include "../misc/a6700-pl080.h"
#include "../misc/a6700-busform.h"
#include "../misc/a6700-arw2.h"
#include "../misc/a6700-develop.h"
#include "../misc/a6700-ddr.h"

#define CP_ENTRY        0x00108000ULL
/*
 * [O] loader_spi.bin link base (docs/A6700_CP_LOADER_STAGE.md §2): the raw
 * AArch64 EL3 image resets at 0xFE049000 and erets to AArch32 SVC 0x00108000.
 * [I] The loader's own EL3 stage-1 tables identity-map the 64-bit segment
 * 0x8_00000000, and its sequence writes the mailbox word at 0x8_00107F00 and
 * the TRNG copy destination 0x8_03E210FC. cp-loader-exec aliases the first
 * 256 MiB of cp_ram[0] there; a 64-bit PA above 4 GiB is not the 32-bit
 * catch-all, so without the alias those accesses are unassigned memory.
 */
#define CP_LOADER_ENTRY     0xFE049000ULL
#define CP_DRAM_ALIAS       0x800000000ULL
#define CP_DRAM_ALIAS_SIZE  0x10000000ULL
/*
 * [A] Declared AP-handshake stand-in for the loader's "CM:wait com fin" step
 * (cp-pcie-ep=respond, default off). The loader writes STBY (0x59425453) to
 * 0x8_00107F00 - PA 0x00107F00 - at loader file 0x3FF0..0x4008 and then reads
 * it expecting JUMP (0x504D554A: `mov w9,#0x554a` / `movk w9,#0x504d,lsl16`
 * at loader file 0x4048/0x404c). Nothing in loader_spi.bin writes JUMP: on
 * hardware an external producer (AP or a companion core) must. This cell stores
 * the last written word, answers JUMP while it holds STBY, and a write of 0
 * clears it. It is reachable through both the 32-bit PA and the loader alias,
 * has no other behaviour, and never stands in for guest code.
 */
#define CP_PCIE_EP_ADDR     0x00107F00ULL
#define CP_PCIE_EP_ALIAS    0x800107F00ULL
#define CP_PCIE_EP_SIZE     4
#define CP_PCIE_EP_STBY     0x59425453U   /* "STBY" little-endian bytes */
#define CP_PCIE_EP_JUMP     0x504D554AU   /* "JUMP" little-endian bytes */
/*
 * [I] GICv2 (GIC-400) at dist 0xF13A1000 / cpu if 0xF13A2000: the image's
 * literals and its GICD_IIDR (0x43b) / PIDR2 probe. It derives the dist address
 * as (CBAR & ~0x7fff) | 0x1000, so reset-cbar = 0xF13A0000 [A].
 * [A] 448 SPIs (num-irq 480, a multiple of 32): the image's static INTNO table at
 * 0xE8B664 reaches INTID 453 and ena_int rejects INTNOs above the GIC's max_int,
 * so 352 was too small (cp-link-static.md).
 */
#define CP_GIC_CBAR     0xF13A0000ULL
#define CP_GIC_DIST     (CP_GIC_CBAR + 0x1000)
#define CP_GIC_CPU      (CP_GIC_CBAR + 0x2000)
#define CP_NUM_SPI      448
/*
 * [O] PBL-timer channel INTIDs, from the image's own static INTNO table at
 * 0x00E8C1F0 (0x1C-byte entries: +0x0C INTID, +0x14 Thumb handler, terminated by
 * the 0xFFFFFFFF sentinel at entry 0 or a null handler):
 *
 *   entry 83  0x00E8CB04  INTID 0x19D (413)  handler 0x005F29D8  channel 0
 *   entry 84  0x00E8CB20  INTID 0x19E (414)  handler 0x005F2C10  channel 1
 *   entry 85  0x00E8CB3C  INTID 0x19F (415)  handler 0x005F2C18  channel 2
 *   entry 86  0x00E8CB58  INTID 0x1A0 (416)  handler 0x005F2C20  channel 3
 *
 * The handlers are `mov r0,#ch; b 0x5F29E0`, which reads 0xF1042000+ch*0x1000's
 * flag word (+0x4, W1C bit 0) and dispatches the channel callback. The image
 * programs those four channels through its own HAL (`0xBDE670`: ctrl +0x0,
 * flags +0x4, compare +0x8, counter +0xC) with ctrl 0x1122 =
 * START|compare-arm|IRQ-enable|1 MHz and a +0x8 compare of now+delta [O in
 * cp-trace-005's `a6700-timer*` log]. The generic a6700-timer model produces the
 * compare match and level IRQ only with `compare-irq` on; this machine wires that
 * opt-in (cp-timer-irq=on), default off.
 *
 * The GIC's external input line is the SPI number (INTID - 32), exactly as the
 * AP machine's A6700_TIMER_SPI0 200 -> INTID 232 shows: INTID 413 is line 381.
 */
#define CP_TIMER_INTID0 413
#define CP_TIMER_SPI0   (CP_TIMER_INTID0 - 32)   /* GIC input line, INTID 413 */
/* [O] one INTID per channel (413 + n): the OSAL timer service also uses channel 0xB with 424 (0x9708B2), the one
 * that ends the SLVS-EC training wait. */
#define CP_TIMER_NIRQ   16
/*
 * [O] PL330/DMA330 pair at 0xF1056000 (controller 0) and 0xF1057000
 * (controller 1), 4 KiB each: the image's DMA initialiser `0x00BD9C38` (called
 * as `0x00572E18(5)` from `tsk_init` entry 0x96, timeout 5*1000 units) builds
 * `0xF1056000 + ctrl<<12`, reads the controller word at `+0x0`, and treats
 * `(word & 0xF) == 0` as idle after its SCU reset (module ids 8 and 9 through
 * `0xBD307E`/`0xBD30B6`). It then enables eight channel INTIDs plus one manager
 * INTID per controller, both from the image's static INTNO table:
 *
 *   ctrl 0: channels 0x138..0x13F (312..319), manager 0x158 (344)
 *   ctrl 1: channels 0x159..0x160 (345..352), manager 0x179 (377)
 *
 * `0xBD9C4E mov.w r2,#0x138` + `0xBD9CEA adds r5,#0x21` step the base by 0x21 per
 * controller, and 0x00CCE340/0x00CCE380 map logical channels 0..7 to controller 0
 * and 8..15 to controller 1 (local channel 0..7) [O]. The per-channel config word
 * the image later writes is `0xF1058000 + ctrl*0x1000 + ch*0x20 + 0x110`
 * (`0xBDA084`); that page is NOT part of this model and stays unmapped.
 *
 * [A] cp-dma-window=on maps exactly the two controller pages as plain 4 KiB
 * storage: reads return the last written word, reset value 0 (which the
 * initialiser reads as idle), no command/descriptor execution and no completion
 * interrupt. The engine's command registers, descriptor format and status bits
 * beyond `+0x0 & 0xF` are not measured, so nothing else is answered.
 */
#define CP_DMA0_BASE    0xF1056000ULL
#define CP_DMA1_BASE    0xF1057000ULL
#define CP_DMA_PAGE     0x1000
/*
 * [O] AIF/AIC image-data port register page 0xF3411000 (4 KiB). The image's
 * own port table at 0x010E391C (12-byte entries: +0x0 register base, +0x4
 * secondary register base, +0x8 cfg byte {present, shift nibble, 0xFF}) and
 * its name table at 0x010E50D4 ("PBL_AIC_PORT_...") put the CAM0/CAM1
 * group-0/1 port registers in this page:
 *
 *   row 16 PBL_AIC_PORT_G1_CAM0_L0_R2 base 0xF3411000 field shift 2
 *   row  6 PBL_AIC_PORT_G0_CAM0_L0_W2 base 0xF3411000 field shift 5
 *   row 30 PBL_AIC_PORT_G1_CAM0_L0_W0 shift 3, row 32 .._W1 shift 4
 *
 * and the secondary register group at base+0x300 row 16 / base+0x480 row 6.
 * The first MMIO of the post-tsk_init task is the read-modify-write of +0x8
 * for row 16 at 0x00B44894 (FUN_00B4486E = "RMW a 4-bit field of word
 * base+8", called from the port-table walk FUN_0076F654 at 0x0076F690 with
 * port 16 and value 1). FUN_0076F654 is entered from FUN_00760B70 on cpu 2.
 *
 * [A] cp-aif-window=on maps exactly this one page as plain storage: reads
 * return the last written word, reset 0. In the image, +0x8 is written only
 * by that field setter (FUN_00B4486E / FUN_00B44904 for +0x18); the setter's
 * own read only preserves the bits outside the field and no code branches on
 * the value, so plain storage reproduces the guest's own writes exactly.
 * NOT modelled: any hardware-set port status/run bit, the module clock gate
 * the same function enables afterwards (INTIDs 0x30..0x34/0xBC), transfers,
 * interrupts. 0xF3511000, the CAM1 copy of this page, has its own independent
 * opt-in cp-aif-window2 below; the later port pages of the measured order are
 * available one measured page at a time through cp-aif-family (also below).
 */
#define CP_AIF_PORT0_BASE 0xF3411000ULL
/*
 * [O] AIF/AIC port register page 0xF3511000 (4 KiB), the CAM1 copy of the
 * port-16 row set: the image's own table at 0x010E391C and name table at
 * 0x010E50D4 put rows 7/17/31/33 in this page (PBL_AIC_PORT_G0_CAM1_L0_W2
 * field 5, G1_CAM1_L0_R2 field 2, G1_CAM1_L0_W0 field 3, G1_CAM1_L0_W1
 * field 4, secondary groups base+0x480/+0x300/+0x380/+0x400). The
 * port-table walk FUN_0076F654 calls the same +0x8 field setter
 * (FUN_00B4486E, read at 0x00B44894) for port 17 immediately after port 16
 * (group table {16,17,40,...} at 0x00D345D8), so once the port-16 page is
 * mapped the fail-closed stop is the read of 0xF3511008 at the same PC
 * (E9228 cp-run-116); +0x8 has no reader in the image other than that RMW
 * (E9228 §2.5).
 *
 * [A] cp-aif-window2=on maps exactly this one page as plain storage, an
 * opt-in independent from cp-aif-window: reads return the last written
 * word, reset 0, no status bit, no clock gate, no transfer, no interrupt.
 * With it off the page stays unmapped and fails closed at 0xF3511008.
 */
#define CP_AIF_PORT17_BASE 0xF3511000ULL
#define CP_AIF_PAGE       0x1000
/*
 * [A] cp-vph-window=on maps exactly the first page of the VPH block,
 * 0xF42A0000 (4 KiB), as plain storage: reads return the last written word,
 * reset 0, no side effect. The block is measured by E9480/E9481 and E9522
 * (227 functions reference it): the status core is +0xA0 (read at 0x00B9FFE0),
 * +0xA4 and +0xA8 (written at 0x00B9FFEA/0x00B9FFF4); the VPH sync ISRs for
 * INTIDs 0xC5/0xC6 do not touch +0x38 (E9522 refuted E9510 item 5).
 * NOT modelled: any frame or sync status bit (no status ever sets), the
 * write-1-to-clear behaviour of +0xA4 (inferred only), interrupts, the
 * VFXMIX/AIC plane ports and the sub-pages 0xF42A1000..0xF42AE000. Plain
 * storage is therefore a placeholder, not a hardware contract: a guest poll
 * on a status bit spins, which the loop watch is expected to report. Default
 * off: the page stays unmapped and fails closed at its first access.
 */
#define CP_VPH_BASE       0xF42A0000ULL
#define CP_VPH_PAGE       0x1000
/*
 * [O] The remaining AIF/AIC port register pages, in the measured first-touch
 * order of E9228 cp-run-119 and E9245 cp-run-133 (the page table of E9237 §2
 * and the first-unmapped receipt of E9245 §4), after the two pages of
 * cp-aif-window (0xF3411000) and cp-aif-window2 (0xF3511000):
 *
 *   1 0xF3C11000   port 40 G2_CLV_L0_R2, the E9245 stop 0xF3C11008
 *   2 0xF3822000   the E9237 §2 CAM L1 port page
 *   3 0xF3922000   its CAM1 copy
 *   4 0xF3C22000   the E9237 §2 CLV L1 port page
 *   5 0xF3832000   the E9237 §2 CAM L2 port page
 *   6 0xF3932000   its CAM1 copy
 *   7 0xF3C32000   the E9237 §2 CLV L2 port page
 *   8 0xF3580000   the E9237 §2 G9_FOPD read page
 *   9 0xF3582000   the E9237 §2 G9_FOPD write page
 *
 * [A] cp-aif-family=N (0..9) maps exactly the first N pages of this list as
 * plain 4 KiB storage: word-addressable, reset 0, writes read back, no side
 * effects, no status/run bit, no clock gate, no transfer, no interrupt. It is
 * independent of cp-aif-window and cp-aif-window2 (the two pages above are
 * not part of this count). E9237 §8.2 requires mapping these pages one
 * measured page at a time and recording each stop move, so each page is
 * created only up to the measured count: no page outside this list and no
 * wide AIF window is created, and page N+1 stays unmapped and fail-closed.
 */
#define CP_AIF_FAMILY_PAGES 9

static const hwaddr cp_aif_family_bases[CP_AIF_FAMILY_PAGES] = {
    0xF3C11000ULL,
    0xF3822000ULL,
    0xF3922000ULL,
    0xF3C22000ULL,
    0xF3832000ULL,
    0xF3932000ULL,
    0xF3C32000ULL,
    0xF3580000ULL,
    0xF3582000ULL,
};
/*
 * [O] The CamCore IIF/SGC register group at 0xF3480000 (E9247). The image's
 * own accessors carry the `Camera::CamCore` prefix and the `IIF CTRL_%d` /
 * `SGC1_%d` debug strings, and the base is built as 0xF3400000 + 0x80000
 * (0x773132/0x773138). The complete boot-path census of the recorded window
 * (E9247 §4, from E9228 cp-run-119) is 50 distinct 4-byte words over exactly
 * four 4 KiB sub-pages, with no remainder:
 *
 *   0xF3480000   7 words  +0x00,+0x10,+0x38,+0x70,+0x80,+0x84,+0x8C
 *   0xF3481000  13 words  +0x1004..+0x1548 (SGC1 ch0/ch1, run/status pairs)
 *   0xF3483000  15 words  +0x3228..+0x3E38 (ch0's three five-word groups)
 *   0xF3485000  15 words  +0x5228..+0x5E38 (ch1's copy, +0x2000 stride)
 *
 * Every boot-path read is the read half of a read-modify-write whose value
 * only feeds the compose, and nothing branches on it (E9247 §6), so plain
 * storage answers the guest's own writes exactly.
 *
 * [A] cp-f348-window=on maps exactly these four measured sub-pages as plain
 * 4 KiB storage, one page at a time (not a 0x10000-wide window): word-
 * addressable, reset 0, writes read back, no side effects, no hardware-set
 * status, no interrupt, no clock, no transfer.
 *
 * NOT modelled, so still unmapped and fail-closed: 0xF3482000 and
 * 0xF3484000 (the k=1/k=3 IIF sub-bases, including the +0x2014
 * interrupt-enable word), 0xF3486000..0xF348FFFF and every address above
 * 0xF3485FFF, and the group's later-path registers - the +0x3C status
 * branch of 0x7745D6, the +0x48/+0x4C interrupt status/ack of the 0x7726A4
 * ISR, the +0x1208 error bits, the mover slots +0x1200+ch*0x80, the
 * SGC2/SGC3 blocks, and the cfg+0x18 clock request to 0xB57EAC (E9247
 * §7.1). Those words read this storage's reset zero and are not evidence of
 * anything.
 */
#define CP_F348_WINDOW_PAGES 4
#define CP_F348_PAGE         0x1000

static const hwaddr cp_f348_window_bases[CP_F348_WINDOW_PAGES] = {
    0xF3480000ULL,
    0xF3481000ULL,
    0xF3483000ULL,
    0xF3485000ULL,
};
/*
 * [O] The ZPD CamCore register group at 0xF5800000 (E9260 §2-§5). The image
 * builds the base as 0xF3820000 + 0x1FE0000 at 0x7731E4/0x7731E8 inside
 * FUN_0077311A, immediately after the 0xF3480000 IIF/SGC group the same
 * function creates. Its driver classes are Camera::CamCore::{Sgc1, Str,
 * TestPg, TestGif, ZpdAif, ZpdPre} (RTTI names 0x00CBAFD0..0x00CBB070) and
 * its driver strings are "CamCore: ZpdPre::setEye", "CamCore: ZpdAif::
 * CalcParam", "CamCore: ZpdAif Extent count[%d] must be 1" and "CamCore:
 * [WARNING][IifZpd] writeIifZpdZafTable SGC Running", so the block is the ZPD
 * (defocus / phase-difference AF sensor) CamCore instance, not a VPH/SYSV
 * frame clock and not an AIF port row (E9260 §2).
 *
 * The measured census is exactly one 4-byte word in exactly one 4 KiB page
 * (E9258 §3/§4, E9260 §4.1):
 *
 *   0xF5800000   +0x818  write 1  PC 0x00774F96  FUN_00774F78 (unit-0 enable)
 *
 * [A] cp-zpd-window=on maps exactly this one 4 KiB page as plain storage:
 * word-addressable, reset 0, writes read back. One explicit exception:
 * +0x904 is a status/ack word that READS 0 and DISCARDS writes (logged once,
 * no storage). Its only accessor 0x772690 does v = *(base+0x904); if (v) {
 * *(base+0x904) = v; dispatch(v); }, so a persisted guest write would let the
 * ack read it back and re-dispatch on every poll - a level-triggered
 * interrupt storm synthesised from a word the hardware clears on write
 * (E9260 §4.2/§7). 0 is also the honest value: no reached producer exists for
 * that status bit.
 *
 * NOT modelled, so still unmapped and fail-closed (E9260 §5/§7): 0xF5801000
 * (SGC1 +0x1050/+0x1054/+0x10D8..+0x10F4), 0xF5807000 (Str +0x7000/+0x7010),
 * 0xF5808000..0xF580FFFF (the [U] 32 KiB 0xFF memset of 0x786B14), and the
 * whole 0xF5802000..0xF5806FFF and 0xF5809000..0xF580FFFF range. Also not
 * modelled: hardware status bits (+0x904, +0x200 bit 0, +0x204 bits 0/31,
 * +0x74, +0xC10 bits 0/16, +0x7000 bit 0), interrupts, the 0x5223A0(0xA2)
 * clock request (a guest call into the cp-clk window), and any ZpdAif
 * parameter/control transfer (+0x218..+0x244, +0x200+0x80i,
 * +0xC00/+0xC10) - those words are programming only and no mover is started
 * in the window. No 0x10000-wide window and no second page.
 * The ZPD pre-read events of a frame (+0x904 status, +0x908 enable, INTID 0xA2) are part of
 * cp-camcore-events, see cp_zpd_frame.
 */
#define CP_ZPD_BASE    0xF5800000ULL
#define CP_ZPD_PAGE    0x1000
#define CP_ZPD_ACK_OFF 0x904
/*
 * [O] The CamTdl control page at 0xF3400000 (E9262 §2-§5). The image binds it
 * to Camera::CamCore::CamTdl: the three objects FUN_0077311A constructs on this
 * base (ctx+0x2CB4/+0x2CDC/+0x2D04) receive the vptr 0x00D34284, whose vtable
 * 0x00D3427C points at typeinfo 0x00D342A0 with type name 0x00CBAA60 =
 * N6Camera7CamCore6CamTdlE; the base itself is built twice in FUN_0077311A
 * (0x773124/0x773132 as fp and 0x7734E2/0x7734EE as sb). Only two functions
 * write the block in the whole image, both constructors called from that
 * function: FUN_0076DBFA (three per-index calls, six words +0xA0..+0xB4) and
 * FUN_0076DE6E (its idx == 0 branch, two words +0x00/+0x08).
 *
 * The measured census is exactly eight 4-byte writes in exactly one 4 KiB page
 * (E9261 cp-run-192, E9262 §4.1):
 *
 *   0xF34000A0 = 2  PC 0x0076DC24   0xF34000AC = 2  PC 0x0076DC28
 *   0xF34000A4 = 3  PC 0x0076DC3C   0xF34000B0 = 3  PC 0x0076DC40
 *   0xF34000A8 = 2  PC 0x0076DC30   0xF34000B4 = 2  PC 0x0076DC34
 *   0xF3400008 = 8  PC 0x0076DE7E   0xF3400000 = 8  PC 0x0076DE80
 *
 * There is no read of the page anywhere in the image, and no status, poll, ack
 * or ISR path for it (E9262 §4.6), so plain storage is exactly the guest's own
 * view and no exception word is needed.
 *
 * [A] cp-camtdl-window=on maps exactly this one 4 KiB page as plain storage:
 * word-addressable, reset 0, writes read back, no exceptions, no side effects,
 * no status bit, no interrupt, no clock and no transfer.
 *
 * NOT modelled, so still unmapped and fail-closed (E9262 §5.1/§7): 0xF3401000
 * (the +0x1000 word of the class-adjacent helper 0x76DE84, instance [U]),
 * 0xF3402000 (the SYSV sub-block of the AP machine, A6700_SYSV_BASE), and
 * 0xF3403000..0xF340FFFF. No 0x10000-wide window and no second page; the AP
 * side's SUGI_CLK/GPE traffic at +0x80/+0x140/+0x280/+0x340 (E9205 §4) is not
 * part of this contract, and the AIF port starts at 0xF3A2xxxx are the
 * different block of FUN_00540130, not invented here.
 */
#define CP_CAMTDL_BASE 0xF3400000ULL
#define CP_CAMTDL_PAGE 0x1000
/*
 * [O] The TDL::TdlAif group page at 0xF3A2E000 (E9264 §1-§5). The image binds
 * it to the AIF register block of the CAMTDL0 group: FUN_00540130 (the group
 * open) is called five times from the CamTdl constructor chain
 * (0x76DBFA -> 0xB92696 -> 0xB92880) with the five group bases 0xF3A2E000,
 * 0xF3A2F000, 0xF3A58000, 0xF40A0000 and 0xF3C80000 (0xB92884..0xB928D2,
 * 0xB9288C builds 0xF3A2E000 itself), and the five group objects at
 * 0x019C9558 + idx*0x1FC carry the TDL::TdlAif RTTI (N3TDL6TdlAifE at
 * 0x00FBAA7B, typeinfo 0x00E79964, vtable 0x00E7992C). The driver's own
 * strings are "TDL: AIF[%d] pbl_aif_start error[%d]" (0x540556) and
 * "TDL: TDL[%d] SetParamAif error[%x] m_mode[%d]" (0x00FBA954), and the
 * debug dump names the page's descriptor blocks "CAMTDL0 AifR0/R1/W0/W1"
 * (0x00F36B34..). So the page is the AIF group-control register page of the
 * CAMTDL0 group, not the 0xF3400000 CamTdl control page above and not an AIC
 * port page.
 *
 * The measured census is exactly four 4-byte accesses in exactly one 4 KiB
 * page (E9261 cp-run-192 distinct-address list, E9264 §4.1):
 *
 *   0xF3A2E804  +0x804  write 0x440  PC 0x0054017C
 *   0xF3A2E808  +0x808  read  0      PC 0x0054019E
 *   0xF3A2E818  +0x818  write 1      PC 0x005401C0
 *   0xF3A2E828  +0x828  write 1      PC 0x005401C4
 *
 * The static census adds only the same page (E9264 §4.2-§4.5): 25 distinct
 * 4-byte words, maximum offset +0x874, plus the read-only descriptor block
 * +0x200 + 0x80p (p = 0..3) that only the debug dump 0x0025E58E reads; no
 * 1/2-byte access and nothing in +0x000..+0x1FF or above +0x900. Every read
 * of the page is a read-modify-write of +0x808 whose result is stored back
 * (0x54019E/0x5401A6, 0x5401AE/0x5401B6, 0xB92AC0/C8, 0xB92AD0/D8), and no
 * cmp/bne ever consumes a value read from the page (E9264 §4.6), so plain
 * storage is exactly the guest's own view.
 *
 * The two pure sibling AIF pages are the same block by construction (E9277
 * §2/§3): group 1 is 0xF3A2F000 (0xB9289A "add.w r2, r5, #0x1000", not a
 * literal) with the same four open words and the same mode word 0x440, and
 * group 2 is 0xF3A58000 from the same FUN_00540130 call [O]. Their static
 * census, extent and read-only status are group 0's with the group's own
 * dump section (E9277 §3.3/§4).
 *
 * [A] cp-tdlaif-ports=N (0..3) maps exactly the first N pages of the measured
 * group order 0xF3A2E000, 0xF3A2F000, 0xF3A58000 (E9264, E9277 §6) as one
 * 4 KiB plain-storage region each: word-addressable, reset 0, writes read
 * back, no exceptions, no side effects, no status bit, no interrupt, no
 * clock and no transfer.
 *
 * [I] (E9272 §2.3, E9277 §5) The AIF page and the AIC port page of one group
 * are one register file: the AIF dump reads the same "+0x200 + 0x80p"
 * descriptor words that the port table names as the "sec" field of the group's
 * AIC ports, and the two bases differ by exactly 0x200000 for groups 0..2.
 * When both counts cover a pair, this machine creates ONE storage at the AIF
 * base and maps the AIC base as a cp_alias_regs alias of it; a pair covered by
 * only one count keeps one plain page. Pairs are matched by group index, not
 * by page arithmetic: group 2's AIF base 0xF3A58000 is 0x29000 above group 1
 * (0x2A000 above group 0), not 0x1000, but its AIC page 0xF3858000 is still
 * cp_camtdl_ports_bases[2].
 *
 * NOT modelled: no AIC port register file beyond cp-camtdl-ports (its own
 * family, E9268/E9269), no 0xF40A0000 / 0xF3C80000 here (those are mapped by
 * cp-camtdl-ports as dual-role pages, E9268 §5.2); no hardware status (the
 * +0x200 descriptor blocks stay 0 and the dump prints zeros), no descriptor
 * producer, no transfer (the +0x800/+0x804/+0x830..+0x874 words are
 * programming only), no interrupt and no clock. No 0x10000-wide window.
 */
#define CP_TDLAIF_PORTS_PAGES 3
#define CP_TDLAIF_PORTS_PAGE  0x1000

/* [O] The measured first-touch order of the TDL group AIF pages (E9264 §2,
 * E9277 §2): index i is group i, and the i-th AIC page of
 * cp_camtdl_ports_bases below is the same group's port page. */
static const hwaddr cp_tdlaif_ports_bases[CP_TDLAIF_PORTS_PAGES] = {
    0xF3A2E000ULL,
    0xF3A2F000ULL,
    0xF3A58000ULL,
};
/*
 * [O] The RdcL0 group bases (E9291 §2-§4). The image binds the class
 * N6Camera7CamCore5RdcL0E (vtable 0xD34104, typeinfo 0xD34128, E9291 §2.1) to
 * three units per CamCore container, built on base 0xF3410000 for CAM0
 * (FUN_0077311A -> FUN_0076D154, idx 0..2) and on 0xF3510000 for CAM1 (the
 * second container, ctx+0xB70). This CORRECTS the "AIF control block" label of
 * E9237 §6 and E9262 §2: the block is the CAM0 layer-0 RdcL0 group, and the
 * port page 0xF3411000 sits inside it as page 1 (owned by cp-aif-window, E9228).
 *
 * [A] cp-rdcl0-groups=N (0..2) maps, for each of the first N groups, exactly
 * two 4 KiB plain-storage pages: B and B+0x2000 (E9291 §5.1, §8.1). Measured
 * accesses are on pages 0 and 2 of each group only (cp-run-251, E9291 §4.1:
 * 11 distinct addresses per group, the CAM1 sequence equal to CAM0). B+0x1000
 * is never created by this family; with cp-aif-window / cp-aif-window2 off it
 * stays unmapped and fails closed. Plain storage: reset 0, writes read back,
 * no exception word, no status, no clock, no interrupt, no transfer
 * (E9291 §6). The kick word B+0x2004 and the RMW reads of B+0xA0/B+0xAC are
 * stored as the guest wrote them; their hardware meaning is [U].
 * With cp-camcore=on (plan AG, default) this family is ignored: its pages are
 * part of the cp-camcore family below.
 */
#define CP_RDCL0_GROUPS 2
#define CP_RDCL0_PAGE   0x1000
#define CP_RDCL0_SUB_OFFSET 0x2000
static const hwaddr cp_rdcl0_group_bases[CP_RDCL0_GROUPS] = {
    0xF3410000ULL,
    0xF3510000ULL,
};
/*
 * [O] cp-camcore (plan AG; file-scope cp_camcore, default on; =off leaves all 64 pages
 * unmapped, the fail-closed state of the stop below). The CamCore register space that the
 * construction chain FUN_0077311A (from FUN_00760B70 <- Liro_Start 0x4AAF3C) touches before the
 * CP app's first front-media notify. Census cp-camcore-census.md §2.1-2.4 (the 39 pages unmapped
 * by default) and §4 (the B+0x3000 and B+0x5000 pages of the three L0 groups, plan AG item 1).
 * Per row: [O] measured (cp-run-251 first-touch prefix, E9281 §12) or a source line; [I] by the
 * constant-propagation walker (census §0). Units: L0 = CamHead, CTRL-L0 and 3x RdcL0 (B..B+0x6FFF
 * without B+0x1000); L1 = CamArc, CamCas, CamCtrl and RdcL1 (F382x/F392x); L2 = CamNrs, CamSig,
 * CamLrc, CamDev, CamCtrl and RdcL2 (F383x/F393x); the 0x773BD0 sub-blocks (FUN_002634A4,
 * FUN_00263654, FUN_00263600, FUN_00263140); CLV aux F3C00000 (FUN_0076DE6E); FOPD F3581000
 * (FUN_0076E540, the F3580000 object's +0x1400 register, E9280 W25).
 *
 * Stop (af-det3 and af-det4, build bd27eb5): `UNMAPPED write addr=0xf3410158 val=0x1 pc=0x0076ca86`,
 * the last store of the CamHead constructor FUN_0076CA60 (`str.w r5,[r4,#0x158]`). E9291 §4.5
 * attributed +0x158 to RdcL0; it belongs to CamHead (cp-rdcl0-contract §0, census §0).
 *
 * Pinned word [I] (census §3.1): the L2 +0x810 word of F3830000, F3930000, F3A30000 and F3C30000
 * (plan AJ adds F3A30000, parity with the others). FUN_00262E34
 * (0x262E9E..0x262EB2) sets bit 0, spins while bit 0 is set, then spins while bit 16 is set. Plain
 * storage would keep bit 0 set and the CAM_INIT thread would wedge at 0x262EA8 with no UNMAPPED line.
 * cp_camcore_written stores the write with bits 0 and 16 cleared, so both read 0; the operation
 * completes at once [A: no timing known].
 *
 * plan AJ (E6700045): the CAM2 channel (L0 F3610000 slot, L1 F3A20000, L2 F3A30000 groups, parity
 * with CAM1) and the +0x7000 LUT page of all four L0 units (F3417000, F3517000, F3617000, F3C17000;
 * the boot copy at 0xAB4A16 writes ch2 and ch3 [O]). Labels per entry below.
 *
 * Everything else is plain storage. CamHead +0x410 stays plain: the stop loop at 0x76CACA..0x76CAD4
 * exits on reset 0 and bit 0 is not self-cleared (slot 5 reads it as state). B+0x1000 of the L0
 * groups is never created here (AIF port page of cp-aif-window / cp-aif-window2).
 *
 * NOT modelled: interrupt sources (INTIDs 0x30..0x34, 0xBC and 0x68..0x6B are enabled without a
 * source; no boot-path wait on them is known [I], whether the first front notify needs one is [U]);
 * the hardware meaning of any word; no DMA, transfer, clock or status bit; F3C24000 (census §4,
 * probably literal-pool constants [U]); and F3000000, F3010000, F341A000 (census §6, low confidence,
 * not CamCore).
 */
#define CP_CAMCORE_PAGES 64
#define CP_CAMCORE_PAGE  0x1000
static bool cp_camcore = true;
static const hwaddr cp_camcore_pages[CP_CAMCORE_PAGES] = {
    0xF3410000ULL,  /* CAM0 L0 CamHead/CTRL-L0/RdcL0 [O] */
    0xF3412000ULL,  /* CAM0 L0 sub page [O] */
    0xF3413000ULL,  /* CAM0 L0 +0x3000, RdcL0 slot 8 [I] */
    0xF3414000ULL,  /* CAM0 L0 sub-block [I] */
    0xF3415000ULL,  /* CAM0 L0 +0x5000, CUC/VATR reads [I] */
    0xF3416000ULL,  /* CAM0 L0 sub-block [I] */
    0xF3417000ULL,  /* CAM0 L0 +0x7000, LUT page (512 words) [I] */
    0xF3820000ULL,  /* CAM0 L1 CamArc/CamCas/CamCtrl/RdcL1 [O] */
    0xF3823000ULL,  /* CAM0 L1 sub page [O] */
    0xF382C000ULL,  /* CAM0 L1 [O] */
    0xF3830000ULL,  /* CAM0 L2 CamNrs/CamSig/CamLrc/CamDev/RdcL2, +0x810 pinned [O] */
    0xF3833000ULL,  /* CAM0 L2 sub page [O] */
    0xF3837000ULL,  /* CAM0 L2 sub-block [I] */
    0xF3839000ULL,  /* CAM0 L2 sub-block [I] */
    0xF383A000ULL,  /* CAM0 L2 sub-block [I] */
    0xF383B000ULL,  /* CAM0 L2 sub-block [I] */
    0xF3510000ULL,  /* CAM1 L0 CamHead/CTRL-L0/RdcL0 [O] */
    0xF3512000ULL,  /* CAM1 L0 sub page [O] */
    0xF3513000ULL,  /* CAM1 L0 +0x3000, RdcL0 slot 8 [I] */
    0xF3514000ULL,  /* CAM1 L0 sub-block [I] */
    0xF3515000ULL,  /* CAM1 L0 +0x5000, CUC/VATR reads [I] */
    0xF3516000ULL,  /* CAM1 L0 sub-block [I] */
    0xF3517000ULL,  /* CAM1 L0 +0x7000, LUT page (512 words) [I] */
    0xF3920000ULL,  /* CAM1 L1 [I] */
    0xF3923000ULL,  /* CAM1 L1 sub page [I] */
    0xF392C000ULL,  /* CAM1 L1 [I] */
    0xF3930000ULL,  /* CAM1 L2, +0x810 pinned [I] */
    0xF3933000ULL,  /* CAM1 L2 sub page [I] */
    0xF3937000ULL,  /* CAM1 L2 sub-block [I] */
    0xF3939000ULL,  /* CAM1 L2 sub-block [I] */
    0xF393A000ULL,  /* CAM1 L2 sub-block [I] */
    0xF393B000ULL,  /* CAM1 L2 sub-block [I] */
    0xF3610000ULL,  /* CAM2 L0 CamHead/CTRL-L0/RdcL0, +0x108 at boot [O base, I naming] */
    0xF3612000ULL,  /* CAM2 L0 sub page [I] */
    0xF3613000ULL,  /* CAM2 L0 +0x3000, RdcL0 slot 8 [I] */
    0xF3614000ULL,  /* CAM2 L0 sub-block [I] */
    0xF3615000ULL,  /* CAM2 L0 +0x5000, +0x5C04/+0x5CA8 at boot (Init_PQD) [O] */
    0xF3616000ULL,  /* CAM2 L0 sub-block [I] */
    0xF3617000ULL,  /* CAM2 L0 +0x7000, LUT page, boot copy 0xAB4A16 [O] */
    0xF3A20000ULL,  /* CAM2 L1 [I] */
    0xF3A23000ULL,  /* CAM2 L1 sub page [I] */
    0xF3A2C000ULL,  /* CAM2 L1 [I] */
    0xF3A30000ULL,  /* CAM2 L2, +0x810 pinned [I] */
    0xF3A33000ULL,  /* CAM2 L2 sub page [I] */
    0xF3A37000ULL,  /* CAM2 L2 sub-block [I] */
    0xF3A39000ULL,  /* CAM2 L2 sub-block [I] */
    0xF3A3A000ULL,  /* CAM2 L2 sub-block [I] */
    0xF3A3B000ULL,  /* CAM2 L2 sub-block [I] */
    0xF3C00000ULL,  /* CLV aux, FUN_0076DE6E [I] */
    0xF3C10000ULL,  /* CLV L0 CamHead/CTRL-L0/RdcClvL0 [I] */
    0xF3C12000ULL,  /* CLV L0 sub page [I] */
    0xF3C13000ULL,  /* CLV L0 +0x3000 [I] */
    0xF3C14000ULL,  /* CLV L0 sub-block [I] */
    0xF3C15000ULL,  /* CLV L0 +0x5000 [I] */
    0xF3C16000ULL,  /* CLV L0 sub-block [I] */
    0xF3C17000ULL,  /* CLV L0 +0x7000, LUT page, boot copy 0xAB4A16 [O] */
    0xF3C20000ULL,  /* CLV L1 [I] */
    0xF3C30000ULL,  /* CLV L2, +0x810 pinned [I] */
    0xF3C33000ULL,  /* CLV L2 sub page [I] */
    0xF3C37000ULL,  /* CLV L2 sub-block [I] */
    0xF3C39000ULL,  /* CLV L2 sub-block [I] */
    0xF3C3A000ULL,  /* CLV L2 sub-block [I] */
    0xF3C3B000ULL,  /* CLV L2 sub-block [I] */
    0xF3581000ULL,  /* FOPD (F3580000 object +0x1400) [I] */
};
/*
 * [O/I] cp-stp (plan AJ, E6700045; file-scope cp_stp, default on; =off leaves the seven units
 * unmapped, the fail-closed state). The STP block of the CP PBL driver: "[STP_BOOT]: boot_init_stp"
 * (0x53C6EC), the acl_stp_* HAL (0xB8D6xx..0xB8DB30) and the boot init ctor 0xB8EEDC. Base table at
 * VA 0x119E5A0 [O]: unit n at 0xF4030000 + n*0x100000, n = 0..6 [O]. Each unit is one 0x2000 window
 * (the highest offset the driver uses is +0x141C [O]), plain 32-bit storage: reset 0, writes read
 * back. +0x1000 (ACL_STP_REG_READY, polled == 1 before a job) resets to 1 [I]: it is seeded when the
 * window is created, and no reset path clears CpRegs storage, so the seed holds after a system reset.
 * The boot path drives unit 4 (F4430000) only [O: hard-coded #4 in 0xB8EEA6]; the other six units are
 * mapped as the same device [I].
 * +0x1028 (interrupt factor) and +0x102C (ack/enable) are plain storage. No interrupt source is
 * modelled and no boot-path wait on one is known [I]: INTIDs 0x86..0x89 are only enabled at boot.
 * The +0x1400/+0x1404 bit 0 polls are runtime only and stay plain storage [U].
 *
 * NOT modelled: STP interrupts, any +0x1400/+0x1404 behaviour, the +0x102C W1C semantics and the
 * function of the engine [U].
 */
#define CP_STP_UNITS     7
#define CP_STP_BASE      0xF4030000ULL
#define CP_STP_STRIDE    0x100000ULL
#define CP_STP_SIZE      0x2000
#define CP_STP_READY_OFF 0x1000
static bool cp_stp = true;
/*
 * [O/I] cp-isp (file-scope cp_isp, default on; =off leaves the windows unmapped, the fail-closed
 * state): the CP image processing register space as named plain storage (reset 0, writes read back).
 * Sources [O]: the unit base tables of cpapp-b (0xE799AC F4n00000, 0xE4B358 F4n10000/+0x7000, 0xDDB3F8
 * F4n20000, 0x49780C F4n60000, 0x497B90 F4n70000, 0xE715B8 F4n09000, 0x4974D4 F4nB/C0000) and the
 * resizer objects in real camera CP RAM (RcHwAccess / RcHwAccessDst at 0x19C52F4..0x19C5F38: pages
 * x0000..x2000, x4000..x9000, xB000..xE000 of each unit). Seven cores F40..F46 [O tables], each with
 * sub-blocks 0, 1, 2, 4, 5, 6, 7, B and C [I: windows of 64 KiB]; sub-block 3 is cp-stp. Outside the
 * cores: the resizer units F35B0000, F35E0000, F3C90000, F3D90000, F3E90000 [O objects] and the three
 * F348 pages next to cp-f348-window [O table 0x26620C]. First stop it replaces: run cf-slvs2,
 * `UNMAPPED write addr=0xf4340004 val=0x303 pc=0x00b89dba` (RcHwAccess slot 2, interrupt-enable clear).
 *
 * The decoded accesses are configuration, set/clear interrupt enables (+0x0/+0x4, +0x8/+0xC), and
 * write-1-clear status (+0x10 status / +0x14 clear on F4n10000; +0x20C / +0x210 on F4n20000). Bounded
 * polls of RcHwAccessDst (0xB8A942, +0xC == 1, at most 8 reads) need no model. NOT modelled: any
 * status, interrupt or transfer. A resize or capture job therefore stays incomplete and visible as a
 * wait (no completion without an image to write).
 */
static bool cp_isp = true;
#define CP_ISP_CORES     7
#define CP_ISP_CORE_BASE 0xF4000000ULL
#define CP_ISP_STRIDE    0x100000ULL
#define CP_ISP_SUB_SIZE  0x10000
static const uint8_t cp_isp_subs[] = { 0x0, 0x1, 0x2, 0x4, 0x5, 0x6, 0x7, 0xB, 0xC };
static const hwaddr cp_isp_front[] = {
    0xF35B0000ULL, 0xF35E0000ULL, 0xF3C90000ULL, 0xF3D90000ULL, 0xF3E90000ULL,
};
static const hwaddr cp_isp_f348[] = { 0xF3482000ULL, 0xF3484000ULL, 0xF3486000ULL };
/*
 * [O/I] CamCore containers: the table writers address a container base + 0xA000..0xF000 (FUN_007756C6,
 * run ci-isp1 `UNMAPPED write addr=0xf3c1c000 pc=0x007758e0`), beyond the pages of cp-camcore. Each
 * container is a 64 KiB storage window below the other models (priority 0 under their 1), so the CamCore
 * pages with their pinned word and the AIF/AIC port pages keep their own behaviour.
 */
static const hwaddr cp_isp_camcore[] = {
    0xF3400000ULL, 0xF3410000ULL, 0xF3480000ULL, 0xF3510000ULL, 0xF3610000ULL, 0xF3820000ULL,
    0xF3830000ULL, /* F348: IIF/SGC group pages above F3486000 (run cj-zpd1, read 0xF3489000) */
    0xF3920000ULL, 0xF3930000ULL, 0xF3A20000ULL, 0xF3A30000ULL, 0xF3C00000ULL, 0xF3C10000ULL,
    0xF3C20000ULL, 0xF3C30000ULL,
};
/*
 * [O] CamCore defect-pixel position memories, the destinations of the DMA330 copy in
 * HeadDdxSetter::loadDefectPos 0x2684C0 (table 0xD35958: {base, size} per head; run ci-isp2
 * `UNMAPPED write addr=0xff000000`). Plain RAM-like storage: the copy really writes these words; nothing
 * consumes them (no sensor stream) [I].
 */
static const struct { hwaddr base; uint32_t size; } cp_isp_defect[] = {
    { 0xFF000000ULL, 0x20000 }, { 0xFF080000ULL, 0x30000 }, { 0xFF0B0000ULL, 0x30000 },
};
/*
 * [O/I] Rest of the imaging register space that the firmware addresses and no other model maps (cp-isp),
 * found by one scan of the CP image (literals, movw/movt pairs, base tables) against the machine map.
 *   - ZPD (phase detect) F5801000..F580FFFF: SGC1, STR and the table memory at F5808000..F580FFFF that
 *     0x786B14 fills with 0xFF (run ci-isp4, `UNMAPPED write addr=0xf5808000 pc=0x00612988`); the first
 *     page stays cp-zpd-window. No ZPD status poll is known: the +0x904 status is read by the INTID 0xA2
 *     handler 0x772690 only, and no job without sensor data completes.
 *   - AIF / TDL port pages F300C000, F3021000, F30C0000, F3115000, F35A0000; motion estimation (APL/HME)
 *     units F3850000, F3950000, F3A50000; image ports F43A2000, F43A9000; display monitor ports F4C30000,
 *     F4C48000; image converter DCVP F54C0000 with its AIC port page
 *     F54C1000 (channel table 0x10E4360: ports +0x200, +0x280) [O]. Names [I]; extents are the pages reached [I].
 *   - F5440000..F5480000: parameter words of five units (0xC03A90..0xC03B2A write +0x110..+0x314) [O addresses,
 *     I names]. [U] what they start; no completion is raised.
 * Plain storage; no status, interrupt or transfer.
 *
 * On the port page F35A0000, the PRC unit: the stop 0x799EEA writes 0 to +0x100 and loops while +0x110
 * reads nonzero (0x799F12; +0x110 bit 0 is set by 0x79A064), so a write of 0 to +0x100 clears +0x110
 * [O poll, A immediate]. +0x4 is write-1-clear status, +0x8 its enable (read and written back by the handler
 * 0x277D6C, INTID 0x75; bit 1 = job end) [O].  [I] writing 1 to +0x110 starts a job.  [A] a job started before the
 * still frame ends with that frame (cp-camcore-events), with bit 1.  [U] the live view jobs' end: none is raised
 * (ending them starts the Adam face path, which is not modelled).  [U] the format of its output planes: nothing is
 * written.
 */
static const struct { hwaddr base; uint32_t size; } cp_isp_live[] = {
    { 0xF5801000ULL, 0xF000 }, { 0xF300C000ULL, 0x2000 }, { 0xF3021000ULL, 0x1000 },
    { 0xF30C0000ULL, 0x1000 }, { 0xF3115000ULL, 0x1000 }, { 0xF35A0000ULL, 0x1000 },
    { 0xF3850000ULL, 0x2000 }, { 0xF3950000ULL, 0x2000 }, { 0xF3A50000ULL, 0x2000 },
    { 0xF43A2000ULL, 0x1000 }, { 0xF43A9000ULL, 0x2000 }, { 0xF4C30000ULL, 0x4000 },
    { 0xF4C48000ULL, 0x2000 }, { 0xF54C0000ULL, 0x2000 },
    /* the five SaStartUp / ZmaStartUp parameter units (base table 0xE849F0), written from movie mode on */
    { 0xF5440000ULL, 0x1000 }, { 0xF5450000ULL, 0x1000 }, { 0xF5460000ULL, 0x1000 },
    { 0xF5470000ULL, 0x1000 }, { 0xF5480000ULL, 0x1000 },
};
/*
 * cp-sacore: the CP's five SA / ZIMA cores (base table 0x00E849F0, register block of
 * hw/misc/a6700-sabin.h) at command level.  [O] CP image: end of job is channel 0 of core n,
 * INTID 0x7F + 3 * n (handler records 0x00E8C96C), which the SA manager task turns into its
 * reply to the driver (98 A3): the end of a start, not of an audio block.  A ZIMA core gets at
 * +0x08 a start stub (0xA0000000 | address bits 23:0, its window on the loader eSRAM [I]) and at
 * +0x154 the program's full address; the others get the program at +0x30.  [A] a start takes
 * CP_SACORE_START_NS, the order of copying a program image of about 100 KB, and ends with the
 * event bits the firmware enabled.  [A] no output is written and no result, level or detection
 * is produced: the buffers stay as the CP left them.  A program without one of the names below
 * stays running and is logged once.
 */
#define CP_SACORE_BASE      0xF5440000ULL
#define CP_SACORE_STRIDE    0x10000ULL
#define CP_SACORE_INTID     0x7F
#define CP_SACORE_START_NS  100000      /* [A] */
/*
 * cp-znr-handshake: [O] the ZoomNrEe driver stops a running stream by writing 2 to the word at
 * [core +0x110] + 0x1F8 (0xB54B78, writer 0x518888: only 0 and 2) and waits without a timeout until
 * it reads 3 (0xB54CFA, reader 0x518630).  [I] the DSP program MN_SAZNRSA07 writes the 3; +0x110 is a
 * CP byte address (the driver's own block pointer, translated by the identity table below 2 GiB).
 * [A] the DSP answers within one audio frame; nothing else of the block is written.
 */
#define CP_ZNR_FRAME_NS     10000000    /* [A] */
#define CP_ZNR_HANDSHAKE    0x1F8

static A6700Sabin *cp_sacore_unit[5];
static struct CpZnr {
    int32_t core;
    QEMUTimer *timer;
} cp_znr = { -1 };

static void cp_znr_tick(void *opaque)
{
    A6700Sabin *s = cp_znr.core >= 0 ? cp_sacore_unit[cp_znr.core] : NULL;
    uint32_t block = s ? s->r[0x110 / 4] : 0;
    uint8_t w[4];

    if (!s || !(s->r[0] & 1) || !block) {
        return;
    }
    if (address_space_read(&address_space_memory, (hwaddr)block + CP_ZNR_HANDSHAKE,
                           MEMTXATTRS_UNSPECIFIED, w, 4) == MEMTX_OK && ldl_le_p(w) == 2) {
        stl_le_p(w, 3);
        address_space_write(&address_space_memory, (hwaddr)block + CP_ZNR_HANDSHAKE,
                            MEMTXATTRS_UNSPECIFIED, w, 4);
    }
    timer_mod(cp_znr.timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CP_ZNR_FRAME_NS);
}

static const VMStateDescription vmstate_cp_znr = {
    .name = "a6700-cp-znr",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_INT32(core, struct CpZnr),
        VMSTATE_TIMER_PTR(timer, struct CpZnr),
        VMSTATE_END_OF_LIST()
    }
};

static void cp_znr_reset(void *opaque)
{
    timer_del(cp_znr.timer);
    cp_znr.core = -1;
}

static int64_t cp_sacore_run(A6700Sabin *s)
{
    static const char *const known[] = { "MN_SAZNRSA07", "SA_Z_STA0x00", "SA_STPL_SA07" };
    bool zima = (s->r[0x08 / 4] >> 24) == 0xA0;
    uint32_t prog = s->r[(zima ? 0x154 : 0x30) / 4];
    uint8_t hdr[0x20] = { 0 };
    char tag[13] = "?";

    if (prog >= A6700_SABIN_HDR &&
        address_space_read(&address_space_memory, prog - A6700_SABIN_HDR,
                           MEMTXATTRS_UNSPECIFIED, hdr, sizeof(hdr)) == MEMTX_OK &&
        ldl_le_p(hdr) == A6700_SABIN_MAGIC) {
        memcpy(tag, hdr + 0x14, 12);
        tag[12] = 0;
        for (unsigned i = 0; i < ARRAY_SIZE(known); i++) {
            if (!strcmp(tag, known[i])) {
                if (i == 0) {
                    for (unsigned n = 0; n < ARRAY_SIZE(cp_sacore_unit); n++) {
                        if (cp_sacore_unit[n] == s) {
                            cp_znr.core = n;
                        }
                    }
                    timer_mod(cp_znr.timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                              CP_SACORE_START_NS + CP_ZNR_FRAME_NS);
                }
                return CP_SACORE_START_NS;
            }
        }
    }
    if (!s->refused++) {
        error_report("a6700-cp-sacore: unknown program \"%s\" (program 0x%08x, +0x08 0x%08x): "
                     "not completed", tag, prog, s->r[0x08 / 4]);
    }
    return -1;
}

static const VMStateDescription vmstate_cp_sacore = {
    .name = "a6700-cp-sacore",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = A6700_SABIN_VMSTATE_FIELDS,
};

#define CP_ISP_PORT_BASE    0xF35A0000ULL
#define CP_ISP_PORT_STATUS  0x004
#define CP_ISP_PORT_STOP    0x100
#define CP_ISP_PORT_ACTIVE  0x110
#define CP_ISP_PORT_ENABLE  0x008
#define CP_PRC_INTID        0x75
#define CP_PRC_END          BIT(1)
/*
 * [I/O/U] cp-hdmitx (plan AL, E6700047; file-scope cp_hdmitx, default on; =off leaves the three
 * windows unmapped, the fail-closed state, and cp-reg-store keeps mapping 0xF128C000 as before).
 * Extent [O]: the window descriptor {0xF1280000, 2, 0xF1280000, 0x20000} is written to RAM 0x1ACDC00
 * by the CP module init 0x58823C, so the device is 0xF1280000..0xF129FFFF as one plain 32-bit
 * storage window with byte, halfword and word access (reset 0, writes read back). Identity [I]:
 * HDMI TX, from the strings "hdmitx r_phy_reg", "HDMI PHY ADDR Read" and "PHY i2c error" (the
 * F128C080 byte PHY I2C block). Storage semantics [I]: no boot-path consumer branches on a value
 * read from the window, and no poll on it is known on the boot path [O].
 * 0xF12C0000 (4 bytes mapped by the probe) and 0xF1348000 (0x308 bytes) are one 0x1000 storage page
 * each. Owner [U]: mapped by the hdmitx probe 0xBEC7A0..0xBEC7C6, possibly shared; not known to be
 * HDMI registers.
 *
 * NOT modelled: the HDMI interrupt (INTID [U]), the +0x420 completion status (bits 1:0 = 2 is only
 * expected on the shell command path [O]) and the PHY I2C engine; a stop that needs one names it.
 */
static bool cp_hdmitx = true;
/*
 * cp-cec (file-scope, default on; =off gives the plain storage page of cp-reg-store back): the HDMI CEC
 * controller 0xF4810000, size 0x190 (window record of the CEC driver init 0xBE3FDC, a 32-bit register per
 * word, byte accesses at 0xBEF612/0xBEF618) [O].  The driver has no interrupt: it polls every 20 ms.
 *   +0x000..+0x03C transmit bytes, +0x040 [4:0] number of bytes, +0x044 bit 0 starts the transmission [O]
 *   +0x094 [4:0] length of the received message, +0x098 bit 0 receiver on, +0x0A0 [3:0] logical address [O]
 *   +0x180 status, write 1 to clear [I: the driver writes 0xF before each start and 1 before it waits]:
 *          bit 0 message received (0xBE4229 then reads +0x094 and reports -EINVAL for length 0),
 *          bit 1 not acknowledged, bit 2 line error (sent again), bit 3 acknowledged (0xBE4414, 0xBE4639) [O]
 *   +0x184 mask of the same bits, 0x048/0x04C/0x09C/0x0A4/0x0AC/0x0B0 set-up words: storage [U]
 * [A] nothing is connected to the CEC line: no message arrives, and a transmission is over at once and not
 * acknowledged (the driver looks 20 ms later; a one-byte frame takes 28.5 ms on the line).
 * Every write of 1 to +0x044 is a transmission: the two transmit step lists (0x11A88B0 poll, 0x11A8950 message)
 * write 1 and nothing writes 0 between two of them; 0 comes only from the open and close lists [O]. So the bit
 * clears itself [I]; the driver never reads it.
 * With plain storage the driver read back its own "clear" of bit 0 as a message of length 0 and the CEC stack
 * ran its error path without a pause, which kept all four CP cores about half busy.
 */
#define CP_CEC_BASE         0xF4810000ULL
#define CP_CEC_TX_START     0x044
#define CP_CEC_STATUS       0x180
#define CP_CEC_ST_NACK      0x02
static bool cp_cec = true;
/*
 * [O] The AIC port page family of the TDL groups, in the measured first-touch
 * order of E9265 cp-run-212 (E9268 §2-§3 and §6, E9266 for the first page):
 *
 *   1 0xF382E000  CAMTDL0 ports 24/25/10/11  G1_CAMTDL0_R0/R1, G0_CAMTDL0_W0/W1
 *   2 0xF382F000  CAMTDL1 ports 26/27/12/13  G1_CAMTDL1_R0/R1, G0_CAMTDL1_W0/W1
 *   3 0xF3858000  CAMTDL2 ports 28/29/14/15  G1_CAMTDL2_R0/R1, G0_CAMTDL2_W0/W1
 *   4 0xF40A0000  G3_TDL   ports 67..72       G3_TDL_R0/R1/W0..W3
 *   5 0xF3C80000  G4_TDLLV ports 81/82/83     G4_TDLLV_R0/W0/W1
 *
 * Every row comes from the port table 0x010E391C / name table 0x010E50D4, and
 * each registration runs 0x00B930A4 -> 0x00B45542 -> 0x00B4486E, whose
 * 4-bit-field read-modify-write of base+0x08 at PC 0x00B44894 (read 0),
 * PC 0x00B4489C (write) and PC 0x00B448A2 (read-back) is the measured access
 * on the three pure pages (E9266 §4.1/§4.2). The firmware's own AIF dump
 * 0x50B760 names the primary words AIF_INT_STAT (+0x00), AIF_INT_RAW (+0x04),
 * AIF_INT_ENABLE (+0x08), AIF_INT_STAT2 (+0x10), AIF_INT_RAW2 (+0x14) and
 * AIF_INT_ENABLE2 (+0x18), and each secondary block (sec = base + 0x200 +
 * 0x80*field) AIF_DMA<field> with the words _CTRL (+0x00), _STAT (+0x04),
 * _FIFO (+0x08), _PADDING (+0x0C), _CUADRS (+0x10), _CONFIG (+0x14),
 * _EXADRS (+0x18), _REVISION (+0x1C), _BASE (+0x20), _SIZE (+0x24),
 * _OFS0..3/_LOOP0..3 (+0x28..+0x44), _RPTLOOP/_RPTADR1..3 (+0x50..+0x5C),
 * _LIMIT (+0x60) and _EXRPTADR1..3 (+0x64..+0x6C) (E9266 §4.3/§4.4, E9268
 * §3.2). The static census per pure port page is 104 words up to +0x3EC,
 * +0x4EC on the G3 page, and the two dual-role pages add the AIF control
 * words +0x800..+0x874 (E9268 §3.2/§6); no 1/2-byte access and nothing
 * crosses the 4 KiB page.
 *
 * The measured set of the two dual-role pages is the AIF open of the same
 * FUN_00540130 call (E9268 §3.1): +0x804 write (0x660 for 0xF40A0000, 0x19E
 * for 0xF3C80000, PC 0x0054017C), +0x808 read (PC 0x0054019E), +0x818 = 1 and
 * +0x828 = 1 (PCs 0x005401C0/0x005401C4), plus the same +0x08 registration.
 * The predicted composed +0x08 words are 0x1111 (CAMTDL0/1/2), 0x111111 (G3,
 * six fields) and 0x1101 (G4, three fields) (E9268 §2).
 *
 * No read is polled and no measured read is branched on (E9268 §3.4, E9266
 * §6): the reached word +0x08 is a read-modify-write, and every branch on a
 * status/descriptor word is a single test inside the TdlAif start/stop/
 * set-func family, which the boot window does not reach.
 *
 * [A] cp-camtdl-ports=N (0..5) maps exactly the first N pages of the list
 * above, one 4 KiB cp_create_regs(..., false) plain-storage region each:
 * word-addressable, reset 0, writes read back, no exceptions, no side
 * effects, no status bit, no interrupt, no clock and no transfer. Each page
 * is one region; the one exception is E9272 [I] / E9277 §5: when
 * cp-tdlaif-ports also covers the same group, page 0 (0xF382E000) is a QEMU
 * alias of the one storage at 0xF3A2E000 and page 1 (0xF382F000) of the one
 * at 0xF3A2F000 (one storage, two views per pair).
 *
 * NOT modelled (E9268 §7): no hardware status (base+0x00 field bits,
 * sec+0x00 bits 0/5/11/12, sec+0x04 bits 30/31, sec+0x08 bit 31 and sec+0x1C
 * bits 18..19 stay 0 until the guest writes them, and the AIF_INT_STAT/
 * AIF_INT_RAW/AIF_INT_STAT2/AIF_INT_RAW2 and DMA _STAT/_FIFO hardware-set
 * bits are never raised), no busy/run/error flag, no transfer (the _EXADRS,
 * _BASE, _SIZE, _OFS*, _LOOP*, _RPTLOOP, _RPTADR* and _EXRPTADR* words and
 * the AIF +0x830..+0x874 window words are programming only), no clock and no
 * interrupt; the AIF group pages 0xF3A2E000/0xF3A2F000/0xF3A58000 are the
 * separate cp-tdlaif-ports family (E9264, E9277), no 0x10000-wide or 32 KiB
 * window; and the only aliasing is E9272 [I] / E9277 §5 between the AIF page
 * and the AIC page of a group (both counts on: one storage behind two views;
 * otherwise no alias), which E9268 §5 bounds as observationally equivalent for
 * every recorded/static CP decision.
 */
#define CP_CAMTDL_PORTS_PAGES 5
#define CP_CAMTDL_PORTS_PAGE  0x1000

static const hwaddr cp_camtdl_ports_bases[CP_CAMTDL_PORTS_PAGES] = {
    0xF382E000ULL,
    0xF382F000ULL,
    0xF3858000ULL,
    0xF40A0000ULL,
    0xF3C80000ULL,
};
/*
 * [O] CP-side PCIe DMAC, 0xF6780000, from the cpapp-b.bin census (E9239):
 * the register file the image touches is the issue words +0x010 (bank A) and
 * +0x030 (bank B) written with the queue number q, the read-only status words
 * +0x04C/+0xA0 (bit q = done, bit 16+q = abort), the W1C words +0x058/+0xAC
 * written with (1<<q)|(1<<(16+q)), the per-queue kicks +0x128+4q/+0x168+4q
 * written with 1, and the 0x100-byte slot blocks +0x200+0x200q (bank A) /
 * +0x300+0x200q (bank B) whose +0x00 control word (list mode 0x300) the guest
 * writes LAST and whose +0x1C/+0x20 pair is the 64-bit list address in CP
 * DRAM. The q = 7 blocks end at +0x11FF, so the measured file is 0x1200
 * bytes. The completion line is INTID 403, level, core 0 (GIC input line
 * 371). The engine enable/mask/ll-error words (+0x00C/+0x02C/+0x054/
 * +0x0A8/+0x090/+0x0C4) have no access in the E9239 census, and no enable
 * gate is modelled (E9239 C14) - inventing one the guest never opens would
 * deadlock it. E9246 then measured PCIDMA_INIT's own tail (guest PCs
 * 0x56140C..0x56142E) writing exactly those words once at init; the model
 * refuses them visibly without state change, which stays correct because
 * "engine enabled" is the reset state and no reached path reads them back.
 *
 * [A] cp-dmac-model=on replaces the plain-storage window with exactly this
 * contract (E9239 C1-C16 and the section 7.4 list executor), fail-closed:
 * reset all-zero; a W1C write clears exactly the written bits and is never
 * stored; a kick latches armed only; the issue write executes the bank's list
 * synchronously (kind 1/9 copy in order, 9 breaks after its copy, 6 stops
 * with no copy, any other kind aborts; len 0 or > 0x100000 aborts; the walk
 * is bounded at 64 entries); bank A requires src = CP DRAM and dst = peer,
 * bank B the reverse; a refusal sets bit 16+q and copies nothing - the list
 * is validated whole before any byte moves (C11). Peer operands (high word
 * 8, 0x8_03F8xxxx, idx = 0..3) resolve into a separate model-internal
 * 512 KiB shadow that is NOT mapped into guest address space (the loopback
 * guard of E9215 section 8), and a bank-B destination that overlaps
 * guest-owned structures (the four ring pages with their indices/flags, the
 * command-list buffer, the DMAC config/status tables, the link flags) is
 * refused (C10/C16). Unmodelled words are logged once and answered 0, every
 * refusal is visible on stderr, and nothing else is invented. The chardev
 * transport to a live peer (cp-link) is NOT modelled yet: the shadow only
 * ever holds what a guest list wrote, so without a peer it stays reset-zero.
 */
#define CP_DMAC_BASE       0xF6780000ULL
#define CP_DMAC_INTID      403
#define CP_DMAC_SPI        (CP_DMAC_INTID - 32)   /* GIC input line, INTID 403 */
#define CP_DMAC_WINDOW     0x1200   /* measured register set, ends at +0x11FF */
#define CP_DMAC_NQUEUE     8
#define CP_DMAC_SLOT_WORDS (0x100 / 4)
#define CP_DMAC_MAX_LEN    0x100000ULL
#define CP_DMAC_LIST_CAP   64     /* [A] defensive; the firmware writes <= 4 entries */
#define CP_DMAC_PEER_SIZE  0x80000ULL             /* four 128 KiB ring pages */
#define CP_DMAC_LOCAL_SIZE 0x10000000ULL          /* cp.dram [0, 0x10000000) */
#define CP_TOMCO_ADDR   0x00100000ULL
#define CP_BACKUP_ADDR  0x04000000ULL
#define CP_BACKUP_LIMIT 0x04C00000ULL   /* memcfg0 start */
#define CP_MAX_LOGGED   64
#define CP_MAX_CORES    4   /* [O] tomco.txt tmon_cpu=0x0F is a 4-bit CPU mask */

/* The cp-link transport device (implemented after the DMAC model below). */
typedef struct CpLinkChardev CpLinkChardev;
typedef struct CpDmac CpDmac;   /* E9813 forward ref (the model itself is below) */

typedef struct SonyA6700CpState {
    MachineState parent_obj;
    char *cp_image;
    char *tomco;
    char *backup;
    char *preload;
    bool loader;
    bool loader_exec;
    bool pcie_ep;
    bool timer_irq;
    bool dma_window;
    bool aif_window;
    bool aif_window2;
    bool vph_window;
    uint32_t aif_family;
    bool f348_window;
    bool sgc_irq;
    bool zpd_window;
    bool camtdl_window;
    uint32_t tdlaif_ports;
    uint32_t camtdl_ports;
    uint32_t rdcl0_groups;
    bool dmac_model;
    bool mmio_stop;
    bool mmio_trace;
    bool ospi_model;
    bool gap_hs_latch;       /* E9599 cp-hs-latch */
    bool gap_prc_ports;      /* E9599 cp-prc-ports */
    bool vfxmix;             /* cp-vfxmix: VFXMIX units 0xF5540000.. */
    bool cp_panel;           /* cp-panel: VPH OSD port R5 scanout into scanout-dir */
    bool gap_scu_cmd;        /* E9599 cp-scu-cmd */
    bool gap_adc_irq;        /* E9599 cp-adc-irq */
    bool cp_sio_window;      /* E9848 cp-sio-window: SIO register window (C13), plain storage; block completion: cp-sio-xfer */
    bool cp_vph_ext_window;  /* E9863 cp-vph-ext-window: VPH pages 0xF42A1000..0xF42AFFFF storage */
    bool cp_adc;             /* E9870 cp-adc: PBL ADC units 0xF1040000/0xF1041000 */
    bool cp_tpu;             /* E9870 cp-tpu: PBL TPU counters 0xF100F000/0xF1010000 */
    bool cp_disp_latch;      /* E9882 cp-disp-latch: display clock latch status +0x0B0 of 0xF1250000 */
    bool cp_vout_ready;      /* E9883 cp-vout-ready: video output units 0xF1246000/0xF1247000 status +0x010 */
    bool cp_idt_sa;          /* E9870 cp-idt-sa (opt-in): IDT SA block 0xF3590000 */
    bool cp_reg_store;       /* E9870 cp-reg-store: plain storage for model-less pages */
    bool cp_gpioint;         /* cp-gpioint: FUSB GPIO-interrupt block 0xF1030000 (file-scope state) */
    bool cp_evsel_u1;        /* E9870 cp-evsel-u1: event-router unit 1 0xF4840000 */
    bool cp_sio_xfer;        /* E9865 cp-sio-xfer: SIO block start/completion (needs cp-sio-window) */
    bool cp_sio_peer_bonobo; /* E9873 cp-sio-peer-bonobo (model, default on): Bonobo H8 peer on SIO channel 4 (needs cp-sio-xfer) */
    uint32_t cp_sio_idle;    /* E9865 cp-sio-idle: bus idle level byte [A], default 0x00 */
    bool vph_u2_compare;     /* E9866 cp-vph-u2-compare: unit-2 timers are compare values on a 1 us counter */
    bool vph_sync_frame;     /* E9866 cp-vph-sync-frame: inputs 24/25 fire every second VPH_PNL tick */
    bool ospi_flash;
    char *ospi_flash_image;
    bool ospi_nor;           /* E6700002 cp-ospi-nor: the image is the NOR boot flash (STIG reads, indirect read) */
    char *bootrom;           /* E6700002 cp-bootrom: Cetus-class mask ROM at 0xFFFF0000, reset there */
    bool spi0_slave;         /* E6700003 cp-spi0-slave: slave-capable PL022 (a6700-spi0) at 0xF1017000 */
    char *spi0_link;         /* E6700003 cp-spi0-link: chardev id of the AP<->CP SPI0 link; "" = off */
    char *spi0_req;          /* E6700003 cp-spi0-req: CP GPIO port.pin of the REQ input */
    char *spi0_ack;          /* E6700003 cp-spi0-ack: CP GPIO port.pin of the ACK output */
    bool pc_sample;
    bool cp_dram_ext;
    bool cp_live_windows;   /* CP-02: the live MMU windows at 0xC0000000..0xD3FFFFFF */
    bool cp_memcfg4_device; /* CP-03: 0xD4000000..0xDFFFFFFF is Device live, not RAM */
    char *pc_sample_probe;
    char *pc_sample_window;
    char *cp_link;
    CpLinkChardev *cp_link_dev;
    bool cp_link_bell_out;   /* M5c: CP P18.3/P18.2 level changes become link BELL frames */
    bool cp_link_peer_pull;  /* M6a: bank-B pull of an AP request body over READ_REQ AP_DRAM */
    bool cp_link_peer_pull_split; /* E9465: carry a 0xFF9..0x1000 pull as <= 0xFF8 READ_REQ chunks */
    bool cp_link_snap;       /* E9413: pair snapshots of a quiescent link (no blocker) */
    bool cp_link_dram_write; /* E9594: accept AP WRITE space CP_DRAM into guest RAM */
    uint32_t defon_explicit; /* E9605: CP_DEFON_* bits the command line set explicitly */
    uint64_t defon2_explicit; /* 2026-12-13 owner decision: CP_DEFON2_* bits set explicitly */
    bool dma330;             /* E9428: executing PL330 pair at 0xF1056000/0xF1057000 */
    bool cp_audio;           /* audio DMA 0xF48A1000: test tone, 48 kHz */
    bool cp_sacore;          /* SA / ZIMA cores: end of job at command level */
    bool cp_jpeg;            /* E9470: CP hardware JPEG codec, decode path (a6700-cpjpeg) */
    char *cp_gpe;            /* E9502: CP GPE blocks, "fifo" = FIFO accounting (a6700-cpgpe); NULL = off;
                              * E9503: "sync" = fifo + PE/SP sync completion, status, INTID 0x7B.. */
    bool adam_stub;          /* E9428: E9423 section 5 Adam contract */
    char *adam_stub_status;  /* E9428: declared [A] status script */
    uint32_t adam_stub_rdy_ns;
    uint32_t rr_slice_ns;    /* E9432: icount round-robin slice grid, 0 = off */
    bool mtg_recv_tick;      /* E9551: MTG RECV tick -> INTID 0xFB (derived from 0xF5410A30) */
    uint32_t mtg_recv_period_ns; /* E9551 PROBE [A]: fixed tick period, 0 = off */
    int evr_diag_input;      /* E9634 DIAGNOSTIC STAND-IN: unit-2 input pulsed via cp-vph-sync, -1 = off */
    uint32_t evr_diag_period_ns; /* E9634 DIAGNOSTIC STAND-IN: pulse period (required with the input) */
    bool vph_sync;           /* E9598: VPH sync via unit-2 event input + timers from MTG VPH_PNL 0xF54109A0 */
    bool vph_pnl_frame;      /* E9644: VPH_PNL frame -> MTG VFC2 0xF5411484 += 1 and unit-2 input 15 */
    bool vph_line_frame;     /* E9797: VPH_LINE frame -> MTG VFC3 0xF54114BC += 1 and unit-2 input 16 */
    bool camv_sync;          /* E9767: camera V -> MTG VFC0 0xF5411414 += 1, unit-0 input 22 and unit-0 timers */
    bool camv_dmy;           /* cp-camv-dmy: DMYCAMLV V -> unit-0 input 25 */
    bool mtg_ref_tick;       /* E9770: MTG REF_HD / REF_24 -> INTID 0xCA / 0xCD, VFC9 0xF541164C += 1 */
    bool mtg_status;         /* E9607: MTG status bit 28 of 0xF5410800 reads 1 while RECV sync is enabled [A] */
    uint32_t front_media_ms;   /* E9789 co-sim front media contract: fire time (guest ms after CP init), 0 = off */
    bool front_media_fired;    /* E9789: contract one-shot latch */
    uint32_t standin_wake_ms;      /* E9813 standin-wake-cmd: fire time (guest ms after init), 0 = off */
    bool standin_wake_fired;       /* E9813: one-shot latch */
    uint32_t standin_wake_slot_pa; /* E9815: 0 = compute the slot from the live ring tail (default);
                                    * non-zero = legacy E9813 fixed-PA diagnostic placement */
    uint32_t standin_wake_body_off;/* E9813: peer-shadow offset of the 20-byte body (default 0x1E000) */
    uint32_t standin_wake_bell_ch; /* E9813: BELL channel, 0 = INTID 290, 1 = INTID 289 */
    CpDmac *cp_dmac_ref;           /* E9813: the DMAC model (peer-shadow owner), set at init */
    qemu_irq standin_wake_irq;     /* E9813: the doorbell GIC line of the chosen channel */
    QEMUTimer *standin_wake_hold;  /* E9813: 1 ms doorbell hold timer */
    uint32_t standin_wake_ms2;     /* E9817 standin-wake-cmd2: second fire time (guest ms after init), 0 = off */
    bool standin_wake_fired2;      /* E9817: one-shot latch for the second fire */
    bool standin_wake_rewind;      /* E9821 standin-wake-rewind: rewind the display descriptor index to 2 at the second fire */
    const char *standin_wake_tag;  /* E9817: log tag of the current fire ("E9815"/"E9817"), NULL = E9815 */
    uint32_t cp_cores;
    A6700Timebase tb;        /* M1 lockstep time base, off by default */
    A6700Runctl rc;          /* run controller (plan P1), off by default */
    A6700UartTap uart_tap;   /* runctl-uart-stop/-fail line tap (plan 3.3), off by default */
} SonyA6700CpState;

#define TYPE_SONY_A6700_CP_MACHINE MACHINE_TYPE_NAME("sony-a6700-cp")
OBJECT_DECLARE_SIMPLE_TYPE(SonyA6700CpState, SONY_A6700_CP_MACHINE)

static const struct { hwaddr base; uint64_t size; const char *name; } cp_ram[] = {
    /*
     * [I] One contiguous DRAM block [0, 0x10000000). tomco memcfg0 (0x04C00000
     * +4 MB, uc) and memcfg1 (0x09000000 +0x7000000, uc) are attribute windows
     * inside it, not the list of all RAM: memcfg1 ends exactly at 0x10000000 and
     * the image places a ULOG record right after memcfg0, at 0x05000000.
     * 0x10000000..0x1B800000 stays unmapped (fail-closed).
     */
    { 0x00000000, 0x10000000, "cp.dram" },
    { 0x1B800000, 0x24800000, "cp.memcfg2" },  /* [O] memcfg uc */
    { 0x80000000, 0x40000000, "cp.memcfg3" },  /* [O] memcfg uc */
    { 0xD4000000, 0x0C000000, "cp.memcfg4" },  /* [A] memcfg "du", mapped as RAM */
};

/*
 * [O] The window resolver at 0xCD0960 maps the 64-bit segments 0xFE000000 and
 * 0xFE800000 identity, each with length 0x500000 (E9217). The loader stage
 * places DGU at 0xFE040800, LdrBkup at 0xFE048800, MIS at 0xFE080000 and the
 * PCIe PHY at 0xFE0A0000, so these two windows must be RAM before preloads are
 * applied. They are opt-in (cp-loader=on) to keep the default fail-closed.
 */
static const struct { hwaddr base; uint64_t size; const char *name; } cp_loader_ram[] = {
    { 0xFE000000, 0x00500000, "cp.loader0" },
    { 0xFE800000, 0x00500000, "cp.loader1" },
};

/* mmio-trace=on logs every catch-all access (not only the first 64); this cap bounds the file. */
#define CP_MMIO_TRACE_MAX 4000000

static struct {
    bool stop;
    bool trace;
    unsigned logged;
    uint64_t traced;
    hwaddr seen[CP_MAX_LOGGED];
} cp_mmio;

/* runctl refusal name; the OSPI refusal paths set "ospi-refuse" before calling cp_unmapped. */
static const char *cp_refuse_name = "cp-unmapped";

/*
 * Exact refusal stop (RUN_TERMINATION_PLAN section 6, P3a).  With runctl on, cp_unmapped
 * records the refusal and requests the stop under the BQL (cpu->stop + cpu_exit on every
 * vCPU).  A plain return would let the faulting instruction complete.  MemoryRegionOps
 * callbacks get no host return address, but a *_with_attrs callback may return
 * MEMTX_ERROR: accel/tcg/cputlb.c then calls cpu_transaction_failed() with the access's
 * retaddr, ARM restores the exact guest state at the faulting instruction (cpu_restore_state)
 * and raises an external abort.  The stop request is already pending, so the vCPU loop
 * leaves after taking the abort and no handler instruction runs.  The access neither
 * returns data nor stores.  Guest-visible side effect: the vCPU is stopped in abort-mode
 * entry (PC at the abort vector, LR_abt = faulting PC + 8 in AArch32); only the first
 * refusal matters, the run ends there.  Only with runctl on; otherwise _exit(2) as before.
 * Set and consumed under the BQL (MMIO dispatch), so a plain flag is enough.
 */
static bool cp_refuse_pending;

static MemTxResult cp_take_refusal(void)
{
    if (cp_refuse_pending) {
        cp_refuse_pending = false;
        return MEMTX_ERROR;
    }
    return MEMTX_OK;
}

/*
 * Fail-closed stop without runctl: _exit(2) skips the atexit handlers, so the window-trace plugin would lose its
 * cov/edge tables. Run its exit callback first (it takes its own lock and writes the same files as a normal exit).
 */
static void cp_stop_exit(void)
{
    a6700_logrl_flush();
    qemu_plugin_atexit_cb();
    _exit(2);
}

static void cp_unmapped(hwaddr addr, unsigned size, const char *what, uint64_t val)
{
    ARMCPU *cpu = ARM_CPU(current_cpu);
    CPUARMState *env = cpu ? &cpu->env : NULL;

    fprintf(stderr, "a6700-cp: UNMAPPED %s addr=0x%08" HWADDR_PRIx
            " size=%u val=0x%" PRIx64,
            what, addr, size, val);
    if (env && is_a64(env)) {
        /*
         * AArch64 state (cp-loader-exec): regs[15] is a general register, not
         * the PC, so print the 64-bit PC with 16 digits plus the exception
         * level. QEMU keeps PSTATE.M in env->pstate and arm_current_el() reads
         * extract32(pstate, 2, 2). The AArch32 line keeps its eight-digit shape.
         */
        fprintf(stderr, " pc=0x%016" PRIx64 " el=%d\n", env->pc,
                extract32(env->pstate, 2, 2));
    } else {
        fprintf(stderr, " pc=0x%08x\n", env ? env->regs[15] : 0);
    }
    fflush(stderr);
    if (cp_mmio.stop) {
        if (a6700_runctl_on()) {
            /* runctl: a recorded refusal and an exact stop replace _exit(2) */
            a6700_runctl_event_g(cp_refuse_name, A6700_RC_REFUSED);
            cp_refuse_pending = current_cpu != NULL;  /* a device DMA has no insn to abort */
            return;
        }
        cp_stop_exit();
    }
}

static bool cp_first_seen(hwaddr addr)
{
    /*
     * O(1) for the hot cases (E9500): once the list is full no address can be new
     * (every path below returns false), and a repeat of the last hit needs no scan.
     * Same results and same list contents as the plain scan.
     */
    static hwaddr last_hit;
    static bool have_last_hit;

    if (cp_mmio.logged == CP_MAX_LOGGED) {
        return false;
    }
    if (have_last_hit && last_hit == addr) {
        return false;
    }
    for (unsigned i = 0; i < cp_mmio.logged; i++) {
        if (cp_mmio.seen[i] == addr) {
            last_hit = addr;
            have_last_hit = true;
            return false;
        }
    }
    cp_mmio.seen[cp_mmio.logged++] = addr;
    return true;
}

/*
 * [I] mmio-trace=on (default off): one stderr line per catch-all access, with QEMU's
 * virtual clock, direction, address, size, the value the access returns or stores, and
 * the guest PC. It only logs; the access then takes the unchanged path below.
 */
static void cp_trace_access(hwaddr addr, unsigned size, bool is_write, uint64_t val)
{
    ARMCPU *cpu = ARM_CPU(current_cpu);
    CPUARMState *env = cpu ? &cpu->env : NULL;
    uint64_t pc = env ? (is_a64(env) ? env->pc : env->regs[15]) : 0;
    char line[160];

    if (cp_mmio.traced == CP_MMIO_TRACE_MAX) {
        cp_mmio.traced++;
        fputs("a6700-cp: MMIO-TRACE cap reached; later accesses are not logged\n", stderr);
        return;
    }
    if (cp_mmio.traced > CP_MMIO_TRACE_MAX) {
        return;
    }
    /*
     * log-level=summary: the first A6700_LOGRL_FIRST accesses per (op, addr, pc) are written,
     * later ones are counted and summarised at exit (a6700-log: summary ...). log-level=full
     * writes every line as before.
     */
    {
        static A6700LogRL mmio_rl = { .name = "cp-mmio-trace" };

        if (!a6700_logrl_allow(&mmio_rl, true, is_write, addr, pc)) {
            return;
        }
    }
    cp_mmio.traced++;
    snprintf(line, sizeof(line),
             "a6700-cp: MMIO-TRACE t_ns=%" PRId64 " op=%s addr=0x%08" HWADDR_PRIx
             " size=%u val=0x%" PRIx64 " pc=0x%" PRIx64 "\n",
             qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), is_write ? "write" : "read",
             addr, size, val, pc);
    fputs(line, stderr);
}

static uint64_t cp_unmapped_read(void *opaque, hwaddr addr, unsigned size)
{
    if (cp_mmio.trace) {
        cp_trace_access(addr, size, false, 0);
    }
    if (cp_mmio.stop || cp_first_seen(addr)) {
        cp_unmapped(addr, size, "read", 0);
    }
    return 0;
}

static void cp_unmapped_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    if (cp_mmio.trace) {
        cp_trace_access(addr, size, true, val);
    }
    if (cp_mmio.stop || cp_first_seen(addr)) {
        cp_unmapped(addr, size, "write", val);
    }
}

static MemTxResult cp_unmapped_read_attrs(void *opaque, hwaddr addr, uint64_t *data,
                                          unsigned size, MemTxAttrs attrs)
{
    *data = cp_unmapped_read(opaque, addr, size);
    return cp_take_refusal();
}

static MemTxResult cp_unmapped_write_attrs(void *opaque, hwaddr addr, uint64_t val,
                                           unsigned size, MemTxAttrs attrs)
{
    cp_unmapped_write(opaque, addr, val, size);
    return cp_take_refusal();
}

static const MemoryRegionOps cp_unmapped_ops = {
    .read_with_attrs = cp_unmapped_read_attrs,
    .write_with_attrs = cp_unmapped_write_attrs,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
};

/*
 * [I] cp-ospi-model=on (default off; E9351): the register block at 0xF1054000 as the
 * CP driver uses it. The image's own strings name an OctalSPI controller ("[AOSPI]",
 * config_reg, rd_data_capture_reg, dev_size_config_reg, CSPI_WaitForControlerReady).
 * The CONFIG word at +0x00 (E9351; the read-back verified words are in cp_ospi_stored, E9353):
 *   - bit 31 reads 1 (controller idle). CSPI_WaitForControlerReady (0x1608F8) polls it
 *     through TimeoutWaitReg (0x62D520) with mask and expected 0x80000000 and
 *     wait-for-set. No command engine is modelled, so no command is in flight and the
 *     bit is not cleared by writes. [A] This is the state of the modelled controller.
 *   - the other bits are stored as written.
 * Every other offset is fail-closed: it takes the catch-all path (UNMAPPED line, read
 * returns 0, write discarded), so a poll on an unmodelled bit keeps spinning. No data
 * source (flash, DMA, indirect access) is modelled.
 */
#define CP_OSPI_BASE 0xF1054000ULL
#define CP_OSPI_SIZE 0x1000
#define CP_OSPI_CONFIG_IDLE BIT(31)

static uint32_t cp_ospi_config;

/*
 * [A] (E9353, F25 static decode 2026-12-02) plain read-back storage for the words that the
 * driver writes and then waits on with 0x62D584 (write, then poll until the same value reads
 * back). Call sites in CSPI_SetConfig (0x160230) and the offset each one stores through:
 * +0x04 (0x1603CC), +0x08 (0x160498, 0x160576), +0x10 (0x1602DE), +0x14 (0x1605DE, the
 * device-size word), +0x20 (0x16033C), +0x38 (0x1606C0), +0x58 (0x1604DC). The write is
 * stored as written; the readback then matches by construction. No side effect is attached.
 * The status meaning of these words is not decoded [U]; they are not modelled as status.
 */
static uint32_t cp_ospi_words[CP_OSPI_SIZE / 4];

/*
 * [A] (E9356, F25 decode 2026-12-02) cp-ospi-flash=on (default off, needs cp-ospi-model=on):
 * a flash device behind the controller. Decoded contract, STIG executor 0x161C8C (block
 * 0x161D90..0x161E10, Cadence-style register layout [I]):
 *   - a write to +0x90 with bit 0 set starts the command (0x161DC0). The driver waits for
 *     bit 1 (in progress) to clear (0x161DCA). Bits 31:24 are the opcode, bit 23 read enable,
 *     bits 22:20 the read bytes minus one ([r4+4], 0x161D80), bits 14:12 the write bytes minus
 *     one (write path only, 0x161D30), bit 19 address enable, bits 17:16 the address bytes minus
 *     one, +0x94 the address (0x161DA8), bits 11:7 dummy cycles (fixed 12 by the wrapper 0x161BC0).
 *     The wrapper 0x161BC0 is called as (opcode, addr bytes, address, read bytes, read buffer)
 *     from 0x15FDFE (RDID), 0x160882 (RDSR) and 0x160D26 (opcode 0x65 at address 0x200).
 *   - the read result is +0xA0 (low word) and +0xA4 (high word), read after the wait (0x161DF6).
 *   - PHY ready (+0xBC bit 15) is waited for set in CSPI_PHY_Init (0x15FCDC). The PHY enable is
 *     +0xB4 bit 30, set at 0x15FCCA. [A] The model reports ready once that enable bit is set.
 * The command completes at its write (no timing). Any opcode other than RDSR refuses
 * (OSPI-REFUSE, exit 2): the flash ID, the reads and the rest are not decoded yet.
 *   - 0x05 RDSR returns the status register. [A] 0x00 (WIP clear, no block protection) is the
 *     device state assumed for an erased part; it is not a measured value.
 * The constructed NOR image (cp-ospi-flash-image) is loaded but not yet read: no indirect or
 * DMA read path is decoded.
 */
#define CP_OSPI_FLASH_OP_RDSR 0x05u
#define CP_OSPI_FLASH_OP_RDID 0x9Fu
#define CP_OSPI_FLASH_SR_RESET 0x00u  /* [A] */
/*
 * [A] (E9356) JEDEC ID C2 80 3A (LE word 0x003A80C2 in +0xA0). It is the value the RDID
 * check at 0x15FE12 accepts (low 24 bits; the top byte is masked, 0x15FE0E..0x15FE12). The
 * physical part's ID is not in any input. The check sits in a 256-step capture-delay sweep
 * (0x15FD7A..0x15FE38) that writes the delay to +0xB4 bits 6:0; the model answers the same ID
 * at every delay (no timing model), so the sweep's window is not a device result.
 * Source of C2 80 3A (E6700005 correction): this cpapp RDID check (E9356), which per C1155 belongs
 * to the OSPI interface of Adam, the AI unit on the same controller, not to the NOR. It is not an
 * upstream observation: the ILCE-7M4-RE unit reported 2C 5B 1A (Micron) and upstream names
 * C2 80 3A (Macronix MX25UM51245G) only as an expected second source [W ospi.h:7-11]. cp-ospi-nor
 * reuses the same value for the NOR's RDID [A]; the a6700 NOR part is [U] (loader_nor's
 * ospi_manufacture_id accepted set is not decoded).
 */
#define CP_OSPI_FLASH_ID_LO 0x003A80C2u

static bool cp_ospi_flash_on;
/*
 * plan AI (cp-ospi-model, default on): the STIG engine at +0x90 and its result words +0xA0/+0xA4
 * exist with the model, without the image. Dispatch by chip select is in cp_ospi_flash_start.
 */
static bool cp_ospi_stig_on;
static uint32_t cp_ospi_cmd;        /* +0x90 as last written, bit 0 cleared */
static uint32_t cp_ospi_rd_lo;      /* +0xA0 */
static uint32_t cp_ospi_rd_hi;      /* +0xA4 */
static uint8_t *cp_ospi_flash_buf;  /* constructed NOR image; read only with cp-ospi-nor=on */
static size_t cp_ospi_flash_len;
static bool cp_ospi_nor_on;         /* E6700002, see cp_ospi_nor_stig below */
static void cp_ospi_nor_stig(uint32_t cmd, uint64_t val);

/*
 * plan AI: the words with a producer that this model does not decode, or with a read path of
 * their own (handled before cp_ospi_stored): refused without cp-ospi-nor [O-neg, cp-ospi-adam.md 5].
 */
static bool cp_ospi_producer(hwaddr word)
{
    return word == 0x2C || word == 0x40 || word == 0x60 || word == 0x68 || word == 0x6C ||
           word == 0x90 || word == 0xA0 || word == 0xA4 || word == 0xBC;
}

static bool cp_ospi_stored(hwaddr word)
{
    switch (word) {
    case 0x04: case 0x08: case 0x10: case 0x14: case 0x20: case 0x38: case 0x58:
        return true;
    case 0x94: case 0xA8: case 0xAC: case 0xB0: case 0xB4: case 0xB8: case 0xE0: case 0xE4:
        /*
         * [A] (E9356) command address, write data, PHY config, and the 0xE0/0xE4 pair. The
         * 0xE0/0xE4 reads sit in CSPI_SetConfig (0x160414, read then write 0x16042C) and in the
         * capture sweep (0x15FDBA, 0x15FDD0), and their values are passed as configuration
         * (CSPI_SetConfig case 0x0B, 0x15FDE8). No status meaning is decoded, so they are plain
         * read-back storage with reset value 0 [A]. They are not treated as device status.
         */
        return cp_ospi_stig_on;
    default:
        /*
         * plan AI: the other Cadence words below 0x100 are read/write [W] with the model (the
         * A7IV driver's register layout, cp-ospi-adam.md section 5). cp-ospi-nor keeps the same rule.
         */
        return word < 0x100 && (cp_ospi_nor_on || !cp_ospi_producer(word));
    }
}

static void cp_ospi_flash_refuse(const char *why, uint32_t cmd, uint64_t val)
{
    fprintf(stderr, "a6700-cp: OSPI-REFUSE stig %s cmd=0x%08x (E9356: not decoded)\n",
            why, cmd);
    cp_mmio.stop = true;
    cp_refuse_name = "ospi-refuse";
    cp_unmapped(CP_OSPI_BASE + 0x90, 4, "write", val);  /* exits with status 2 */
}

/*
 * [O] trace only (mmio-trace=on): the STIG executor's request struct at r4 (0x18 bytes, built by
 * the wrapper at 0x161EC0) and the return address the executor saved at [sp+0x24] (its push
 * {r4-r7,lr} at 0x161C8C, then sub 4 and sub 0x10). It reads guest memory without changing
 * guest state, so the caller of each command can be named from the run.
 */
static void cp_ospi_flash_trace_request(void)
{
    ARMCPU *cpu = ARM_CPU(current_cpu);
    uint8_t req[0x18];
    uint8_t lr_word[4];
    uint32_t saved_lr = 0;
    int i;

    if (!cpu || is_a64(&cpu->env)) {
        return;
    }
    if (cpu_memory_rw_debug(CPU(cpu), cpu->env.regs[13] + 0x24, lr_word, 4, false) == 0) {
        saved_lr = ldl_le_p(lr_word);
    }
    if (cpu_memory_rw_debug(CPU(cpu), cpu->env.regs[4], req, sizeof(req), false) != 0) {
        fprintf(stderr, "a6700-cp: OSPI-REQ r4=0x%08x unreadable\n", cpu->env.regs[4]);
        return;
    }
    fprintf(stderr, "a6700-cp: OSPI-REQ r4=0x%08x sp=0x%08x saved_lr=0x%08x req=",
            cpu->env.regs[4], cpu->env.regs[13], saved_lr);
    for (i = 0; i < (int)sizeof(req); i++) {
        fprintf(stderr, "%02x", req[i]);
    }
    fprintf(stderr, "\n");
}

/*
 * E9428 adam-stub=on (default off; needs cp-ospi-model, cp-ospi-flash and cp-dma330): the CP's
 * view of the Adam unit as E9423 section 5 specifies it. Labels: [O] decoded CP code, [I]
 * inference, [A] assumption. Fail-closed: anything outside the contract prints
 *   adam-stub: REFUSE <what> pc=0x%08x adam=0x%08x val=0x%08x
 * and stops through cp_unmapped (runctl reason adam-refuse, exit 2 without runctl).
 *
 * - GPIO [O pins from the Backup ids 0xF90B0C..15 map-B values, A behaviour]: P8.4 (out) 0->1
 *   starts Adam INTROM; after adam-stub-rdy-ns of virtual time (default 1 ms [A]) P9.7
 *   (BOOT_RDY) reads 1; P8.4 1->0 drops P9.7. P9.4 (BOOT_ERR, active low [I]) reads 1 from reset.
 * - STIG [O 0x160E50 / 0x160C38; E9423 4.1]: 0x72 writes config register 0x100 (4 address
 *   bytes, 4 data bytes; 1 arms and resets the CRC-32 accumulator, 0 disarms), 0x65 reads config
 *   register 0x200 (returns ~acc, i.e. the zlib CRC-32 of the window bytes received since the
 *   arm [I]). The Octal-DTR extension byte (+0xE0 bits 7:0, written by CSPI_SetConfig case 0xB
 *   right before each command [O 0x160E80..0x160EB0]) must be the inverse opcode (8D / 9A).
 * - Direct window CP 0xD4000000..0xDBFFFFFF [O translation 0x1600D8 / 0x161000]: Adam
 *   0x0..0x033FFFFF at +0, 0x0FE00000.. at 0xD7E00000, 0x10000000 + bank*0x04000000 at
 *   0xD8000000 with the bank register Adam 0x01010800 (0, 0x101, 0x202, 0x303). Writes only while
 *   the controller's write opcode (+0x08 bits 7:0, CSPI_SetConfig case 0xD [O 0x16047E]) is 0x12;
 *   plan AO: or 0x93 with extension 0x6C, the read request (cp_adam_read_request, not stored).
 *   Write regions: loader 0x0FEC0000 (0x1AB68 B, rounded to 16 [A]), app 0x0FE10000 (0x73BBC B,
 *   rounded to 16 [A]), parameter blocks 0x0FE0A300..0x0FE0A6FF and trace block
 *   0x0FE02080..0x0FE0217F (sizes undecoded: [A] bounds), NB 0x17800000 (0x2800000 B), the
 *   register page 0x0101B000..0x0101B07F and the bank register. Reads: 0x0101B000..0x0101B007.
 * - Register page [O E9423 section 3]: 0x0101B000 boot request (must be 0; boots 1 and 2),
 *   0x0101B010 entry (0x0FEC0000 before boot 1, 0x0FE10000 before boot 2), 0x0101B070..7C the
 *   four security words of G6a (exact), 0x0101B004 the status word: read only, answered only
 *   from the declared [A] script adam-stub-status=<path> (lines "boot polls value", polls '-' =
 *   forever). Adam's own status (DDR training, app start) is [U]; the stub never invents it.
 * - Every boot request logs the SHA-256 of each region written since the previous one.
 */
#define CP_ADAM_WIN_BASE   0xD4000000ULL
#define CP_ADAM_WIN_SIZE   0x08000000ULL
#define CP_ADAM_FE_BASE    0x0FE00000u
#define CP_ADAM_FE_SIZE    0x00200000u
#define CP_ADAM_NB_BASE    0x17800000u
#define CP_ADAM_NB_SIZE    0x02800000u
#define CP_ADAM_DDR_BASE   0x10000000u   /* [I] DDR: 4 x 64 MiB banks (cp_adam_xlate, bank values 0..3 [O]) */
#define CP_ADAM_BANK_REG   0x01010800u
/*
 * E9428 cycle 2 [O]: OctalSPI_Adam_hw_init (0x15F854) writes its second argument once through the
 * CPU-write path (0x15FC04 -> 0x1600D8) to Adam 0x01010C50 after refusing any value >= 1<<22
 * (`param_2 >> 0x16 != 0`); its error string is "[AOSPI] DRIVE Change error". Nothing reads it
 * back. The stub accepts exactly that write shape and stores the value [A: pad-drive setting].
 */
#define CP_ADAM_DRIVE_REG  0x01010C50u
/*
 * E9428 cycle 6: RDID capture window. The CP's sweep (0x15FD7A..0x15FE38) writes the PHY capture
 * delay to +0xB4[6:0] before each of 256 RDIDs and counts passes with `adds r6,#1` plus
 * `add r6,r0` (2 per pass), then fails when the low byte is zero (`lsls r0,r6,#0x18; beq
 * 0x15FF0C`, error 7 "CalibrateRx") [O]: an ID at every delay (512) reads as no pass at all. A real
 * part passes only inside its capture window, whose position is [U]. The stub answers the ID only
 * for delays 0x20..0x3F [A] and 0 outside; the CP then centres its delay itself.
 */
#define CP_ADAM_RDID_WIN_LO 0x20u
#define CP_ADAM_RDID_WIN_HI 0x3Fu
#define CP_ADAM_REG_BASE   0x0101B000u
#define CP_ADAM_REG_SIZE   0x80u
#define CP_ADAM_LOADER     0x0FEC0000u
#define CP_ADAM_APP        0x0FE10000u
#define CP_ADAM_WOP        0x12u      /* 4-byte page program, direct-window write opcode [O] */
/*
 * plan AO read request [O CP code: OctalSPI_Adam_dma_read 0x161694 calls 0x160AB4(0x93, 0x6C) at 0x161962, then the
 * DMA job 0x572BFC]: write opcode 0x93 (+0x08 bits 7:0) with extension byte 0x6C (+0xE0 bits 23:16). The job writes
 * the read length (4 bytes, at most 0x2000 = the constant at VA 0xCAE570) to the window address and reads it.
 */
#define CP_ADAM_ROP_REQ    0x93u
#define CP_ADAM_ROP_EXT    0x6Cu
#define CP_ADAM_REQ_MAX    0x2000u
#define CP_ADAM_MAX_STATUS 32
#define CP_ADAM_NREGION    6

static const uint32_t cp_adam_security[4] = {   /* [O] G6a 0x628D7E */
    0xD6BE72CF, 0x8D6EF302, 0x5DD19753, 0x609F1793,
};

static const struct {
    const char *name;
    uint32_t base, len;
} cp_adam_regions[CP_ADAM_NREGION] = {
    { "loader", CP_ADAM_LOADER, 0x1AB70 },     /* 0x1AB68 [O] rounded to 16 [A] */
    { "app", CP_ADAM_APP, 0x73BC0 },           /* 0x73BBC [O] rounded to 16 [A] */
    { "param", 0x0FE0A300, 0x400 },            /* 0x0FE0A300 / 0x0FE0A500 [O], size [A] */
    { "trace", 0x0FE02080, 0x100 },            /* 0x0FE02080, time base 0x0FE02088 [O], size [A] */
    { "nb", CP_ADAM_NB_BASE, CP_ADAM_NB_SIZE },
    { "regs", CP_ADAM_REG_BASE, CP_ADAM_REG_SIZE },
};

/* Device state (pure data: snapshot blob "cp-adam"; buffers and the timer registered beside it). */
typedef struct CpAdam {
    uint32_t bank;          /* 0..3 */
    uint32_t boots;         /* boot requests seen (0..2) */
    uint32_t entry;         /* last 0x0101B010 write */
    uint32_t bootreq;       /* last 0x0101B000 write */
    uint32_t sec_ok;        /* bit i: security word i written with the expected value */
    uint32_t polls;         /* status reads in the current boot */
    uint32_t last_status;
    uint32_t crc;           /* running CRC-32 state (pre-inversion) */
    uint32_t crc_armed;
    uint32_t p84;           /* last P8.4 level */
    uint32_t region_lo[CP_ADAM_NREGION], region_hi[CP_ADAM_NREGION];  /* hi = 0: clean */
    uint32_t stig_logged, win_logged, status_logged;
    uint32_t drive;         /* last 0x01010C50 write (E9428 cycle 2) */
} CpAdam;

static bool cp_adam_on;
static CpAdam cp_adam;
static uint8_t *cp_adam_fe;          /* Adam 0x0FE00000..0x0FFFFFFF */
static uint8_t *cp_adam_nb;          /* Adam 0x17800000..0x19FFFFFF (adam-stub only) */
static uint8_t *cp_adam_ddr;         /* plan AO: host pointer of adam.ddr (Adam 0x10000000..0x1FFFFFFF); the real path's NB archive */
static QEMUTimer *cp_adam_rdy_timer;
static qemu_irq cp_adam_p97;
static uint32_t cp_adam_rdy_ns = 1000000;  /* [A] Adam INTROM time is [U] */
static char *cp_adam_status_path;
static unsigned cp_adam_nstatus;
static struct { uint32_t boot; int64_t polls; uint32_t value; } cp_adam_status[CP_ADAM_MAX_STATUS];
/*
 * plan AI adam (default on, file-scope, layout-neutral; resolved at init, see cp_adam_real_create):
 * the real Adam unit. cp_adam_real selects the real slave and window (adam-stub is then off);
 * cp_adam_regpage is the register page 0x0101B000..7F as Adam sees it, cp_adam_status_seen is set
 * once Adam's own code has written its status word 0x0101B004.
 */
static bool cp_adam_model = true;
static bool cp_adam_model_explicit;
static bool cp_adam_real;
static uint8_t cp_adam_regpage[CP_ADAM_REG_SIZE];
static bool cp_adam_status_seen;
static CPUState *cp_adam_cpu0;

static uint32_t cp_adam_pc(void)
{
    ARMCPU *cpu = current_cpu ? ARM_CPU(current_cpu) : NULL;

    if (!cpu) {
        return 0;
    }
    return is_a64(&cpu->env) ? (uint32_t)cpu->env.pc : cpu->env.regs[15];
}

/* log prefix of the Adam slave: the real unit (adam=on) or the declared-script stand-in */
static const char *cp_adam_tag(void)
{
    return cp_adam_real ? "adam" : "adam-stub";
}

/* Fail-closed stop; returns MEMTX_ERROR for an exact stop (runctl) after the log line. */
static MemTxResult cp_adam_refuse(const char *what, hwaddr cpaddr, uint32_t adam,
                                  uint64_t val, bool is_write)
{
    fprintf(stderr, "%s: REFUSE %s pc=0x%08x adam=0x%08x val=0x%08" PRIx64 "\n",
            cp_adam_tag(), what, cp_adam_pc(), adam, val);
    cp_mmio.stop = true;
    cp_refuse_name = "adam-refuse";
    cp_unmapped(cpaddr, 4, is_write ? "write" : "read", val);  /* exits 2 without runctl */
    (void)cp_take_refusal();  /* consume the pending flag; this access is the refused one */
    return MEMTX_ERROR;
}

static void cp_adam_crc_bytes(uint64_t val, unsigned size)
{
    for (unsigned i = 0; i < size; i++) {
        cp_adam.crc ^= (uint8_t)(val >> (8 * i));
        for (int k = 0; k < 8; k++) {
            cp_adam.crc = (cp_adam.crc >> 1) ^ (0xEDB88320u & -(cp_adam.crc & 1));
        }
    }
}

static void cp_adam_log_regions(const char *when)
{
    for (unsigned r = 0; r < CP_ADAM_NREGION; r++) {
        uint32_t base = cp_adam_regions[r].base;
        const uint8_t *p;
        g_autofree gchar *sha = NULL;

        if (!cp_adam.region_hi[r] || r == 5) {
            continue;
        }
        if (base >= CP_ADAM_NB_BASE) {
            /* plan AO: the real unit keeps the NB archive in adam.ddr */
            p = cp_adam_real ? cp_adam_ddr + (base - CP_ADAM_DDR_BASE)
                             : cp_adam_nb + (base - CP_ADAM_NB_BASE);
        } else {
            p = cp_adam_fe + (base - CP_ADAM_FE_BASE);
        }
        /* hash from the region base to the highest written byte */
        sha = a6700_sha256_hex(p, cp_adam.region_hi[r] - base);
        fprintf(stderr, "adam-stub: region %s adam=0x%08x len=0x%x written=[0x%08x,0x%08x) "
                "sha256=%s (%s)\n", cp_adam_regions[r].name, base,
                cp_adam.region_hi[r] - base, cp_adam.region_lo[r], cp_adam.region_hi[r],
                sha, when);
        cp_adam.region_lo[r] = cp_adam.region_hi[r] = 0;
    }
}

static int cp_adam_region(uint32_t adam, unsigned size)
{
    for (unsigned r = 0; r < CP_ADAM_NREGION; r++) {
        uint32_t base = cp_adam_regions[r].base;

        if (adam >= base && adam - base + size <= cp_adam_regions[r].len) {
            return r;
        }
    }
    return -1;
}

/* test-block-begin: adam-range */
/* plan AW: the access lies inside Adam's DDR (adam.ddr, 0x10000000..0x1FFFFFFF) */
static bool cp_adam_in_ddr(uint32_t adam, unsigned size)
{
    return adam >= CP_ADAM_DDR_BASE && (uint64_t)adam - CP_ADAM_DDR_BASE + size <= 0x10000000u;
}

/* plan AX: the access lies inside Adam's SRAM (adam.sram, 0x0FE00000..0x0FFFFFFF), a plain view [O decode] */
static bool cp_adam_in_sram(uint32_t adam, unsigned size)
{
    return adam >= CP_ADAM_FE_BASE && (uint64_t)adam - CP_ADAM_FE_BASE + size <= CP_ADAM_FE_SIZE;
}
/* test-block-end: adam-range */

/* CP window offset -> Adam address (E9423 section 4.2); false = refused hole. */
static bool cp_adam_xlate(hwaddr off, uint32_t *adam)
{
    if (off < 0x03400000) {
        *adam = off;
    } else if (off < 0x03E00000) {
        return false;
    } else if (off < 0x04000000) {
        *adam = off - 0x03E00000 + CP_ADAM_FE_BASE;
    } else {
        *adam = 0x10000000u + cp_adam.bank * 0x04000000u + (uint32_t)(off - 0x04000000);
    }
    return true;
}

static void cp_adam_rdy_cb(void *opaque)
{
    qemu_set_irq(cp_adam_p97, 1);
    fprintf(stderr, "%s: P9.7 <- 1 (BOOT_RDY [A], %u ns after P8.4)\n", cp_adam_tag(),
            cp_adam_rdy_ns);
}

static void cp_adam_boot_req(void *opaque, int n, int level)
{
    level = !!level;
    if ((uint32_t)level == cp_adam.p84) {
        return;
    }
    cp_adam.p84 = level;
    fprintf(stderr, "%s: P8.4 %d -> boot_req pc=0x%08x\n", cp_adam_tag(), level, cp_adam_pc());
    if (level) {
        timer_mod(cp_adam_rdy_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + cp_adam_rdy_ns);
    } else {
        timer_del(cp_adam_rdy_timer);
        qemu_set_irq(cp_adam_p97, 0);
        fprintf(stderr, "%s: P9.7 <- 0 (P8.4 low, reset [A])\n", cp_adam_tag());
    }
}

static bool cp_adam_status_value(uint32_t *value)
{
    int64_t seen = 0;

    for (unsigned i = 0; i < cp_adam_nstatus; i++) {
        if (cp_adam_status[i].boot != cp_adam.boots) {
            continue;
        }
        if (cp_adam_status[i].polls < 0 || cp_adam.polls < seen + cp_adam_status[i].polls) {
            *value = cp_adam_status[i].value;
            return true;
        }
        seen += cp_adam_status[i].polls;
    }
    return false;
}

static void cp_adam_load_status(const char *path)
{
    g_autofree gchar *text = NULL;
    g_auto(GStrv) lines = NULL;
    GError *err = NULL;

    if (!g_file_get_contents(path, &text, NULL, &err)) {
        error_report("adam-stub-status: cannot read %s: %s", path, err->message);
        exit(1);
    }
    lines = g_strsplit(text, "\n", -1);
    for (unsigned i = 0; lines[i]; i++) {
        char boot[16], polls[24], value[24], *end;
        char *line = g_strstrip(lines[i]);

        if (!*line || *line == '#') {
            continue;
        }
        if (sscanf(line, "%15s %23s %23s", boot, polls, value) != 3 ||
            cp_adam_nstatus == CP_ADAM_MAX_STATUS) {
            error_report("adam-stub-status: %s line %u: '%s' is not 'boot polls value'",
                         path, i + 1, line);
            exit(1);
        }
        cp_adam_status[cp_adam_nstatus].boot = strtoul(boot, &end, 0);
        if (*end || (cp_adam_status[cp_adam_nstatus].boot != 1 &&
                     cp_adam_status[cp_adam_nstatus].boot != 2)) {
            error_report("adam-stub-status: %s line %u: boot must be 1 or 2", path, i + 1);
            exit(1);
        }
        if (!strcmp(polls, "-")) {
            cp_adam_status[cp_adam_nstatus].polls = -1;
        } else {
            cp_adam_status[cp_adam_nstatus].polls = strtoll(polls, &end, 0);
            if (*end || cp_adam_status[cp_adam_nstatus].polls <= 0) {
                error_report("adam-stub-status: %s line %u: polls must be > 0 or '-'",
                             path, i + 1);
                exit(1);
            }
        }
        cp_adam_status[cp_adam_nstatus].value = strtoul(value, &end, 0);
        if (*end) {
            error_report("adam-stub-status: %s line %u: bad value '%s'", path, i + 1, value);
            exit(1);
        }
        fprintf(stderr, "adam-stub: status script [A] boot %u polls %s value 0x%08x\n",
                cp_adam_status[cp_adam_nstatus].boot, polls,
                cp_adam_status[cp_adam_nstatus].value);
        cp_adam_nstatus++;
    }
}

static MemTxResult cp_adam_reg_write(hwaddr cpaddr, uint32_t adam, uint32_t v)
{
    uint32_t off = adam - CP_ADAM_REG_BASE;

    if (off == 0x00) {
        uint32_t want = cp_adam.boots == 0 ? CP_ADAM_LOADER : CP_ADAM_APP;

        if (v != 0) {
            return cp_adam_refuse("boot request value", cpaddr, adam, v, true);
        }
        if (cp_adam.boots == 2) {
            return cp_adam_refuse("third boot request", cpaddr, adam, v, true);
        }
        if (cp_adam.entry != want) {
            return cp_adam_refuse("entry does not match the image", cpaddr, adam,
                                  cp_adam.entry, true);
        }
        if (cp_adam.boots == 0 && cp_adam.sec_ok != 0xF) {
            fprintf(stderr, "adam-stub: boot 1 with security words 0x%x of 0xf written\n",
                    cp_adam.sec_ok);
        }
        cp_adam.bootreq = v;
        cp_adam.boots++;
        cp_adam.polls = 0;
        fprintf(stderr, "adam-stub: boot %u entry=0x%08x pc=0x%08x\n", cp_adam.boots,
                cp_adam.entry, cp_adam_pc());
        cp_adam_log_regions(cp_adam.boots == 1 ? "at boot 1" : "at boot 2");
        return MEMTX_OK;
    }
    if (off == 0x10) {
        uint32_t want = cp_adam.boots == 0 ? CP_ADAM_LOADER : CP_ADAM_APP;

        if (v != want) {
            return cp_adam_refuse("entry", cpaddr, adam, v, true);
        }
        cp_adam.entry = v;
        fprintf(stderr, "adam-stub: entry <- 0x%08x\n", v);
        return MEMTX_OK;
    }
    if (off >= 0x70 && off < 0x80 && !(off & 3)) {
        unsigned i = (off - 0x70) / 4;

        if (v != cp_adam_security[i]) {
            return cp_adam_refuse("security word", cpaddr, adam, v, true);
        }
        cp_adam.sec_ok |= 1u << i;
        fprintf(stderr, "adam-stub: security[%u] = 0x%08x ok\n", i, v);
        return MEMTX_OK;
    }
    return cp_adam_refuse("register write", cpaddr, adam, v, true);
}

/* plan AO: what a window read can return, i.e. the range a read request may name (see cp_adam_read_request) */
static bool cp_adam_readable(uint32_t adam, uint32_t len)
{
    uint64_t end = (uint64_t)adam + len;

    if (adam >= CP_ADAM_REG_BASE && end <= CP_ADAM_REG_BASE + 8) {
        return true;    /* the boot request and status words, the only register page reads */
    }
    /* plan AX [O decode]: the result block read of the NB load (step 0x2B, Adam DDR 0x16DFE280) is a read request too */
    return cp_adam_real && (cp_adam_in_sram(adam, len) || cp_adam_in_ddr(adam, len));
}

/*
 * plan AO: window write while the write opcode is 0x93 with extension 0x6C, the CP's read request
 * (CP_ADAM_ROP_REQ). Slave semantics [I]: the 4-byte word is the length of the read that follows, not data.
 * Accepted: a multiple of 4 in 4..0x2000 whose range [adam, adam + len) is readable; it is logged once and
 * not stored (register page, SRAM, region accounting and CRC stay untouched). There is no armed state, and
 * a read is not required to follow it [U]. The NB archive written since the last log is accounted at the first
 * request after it (the G17 poll): no boot request follows the NB write, so cp_adam_log_regions has no other trigger.
 */
static MemTxResult cp_adam_read_request(hwaddr cpaddr, uint32_t adam, uint64_t val, unsigned size)
{
    static bool logged;

    if (((cp_ospi_words[0xE0 / 4] >> 16) & 0xFF) != CP_ADAM_ROP_EXT) {
        return cp_adam_refuse("read request opcode 0x93 with extension byte != 0x6C", cpaddr, adam, val, true);
    }
    if (size != 4) {
        return cp_adam_refuse("read request size", cpaddr, adam, val, true);
    }
    if (val < 4 || val > CP_ADAM_REQ_MAX || (val & 3)) {
        return cp_adam_refuse("read request length", cpaddr, adam, val, true);
    }
    if (!cp_adam_readable(adam, val)) {
        return cp_adam_refuse("read request range", cpaddr, adam, val, true);
    }
    if (!logged) {
        logged = true;
        fprintf(stderr, "%s: read request adam=0x%08x len=%u [O CP 0x161962, slave I] not stored, "
                "later requests are not logged pc=0x%08x\n", cp_adam_tag(), adam, (unsigned)val,
                cp_adam_pc());
    }
    if (cp_adam.region_hi[4]) {
        cp_adam_log_regions("at the first read request after the NB write");
    }
    return MEMTX_OK;
}

static MemTxResult cp_adam_win_write(void *opaque, hwaddr off, uint64_t val, unsigned size,
                                     MemTxAttrs attrs)
{
    hwaddr cpaddr = CP_ADAM_WIN_BASE + off;
    uint32_t wop = cp_ospi_words[0x08 / 4] & 0xFF;
    uint32_t adam;
    int r;

    if (!cp_adam_xlate(off, &adam)) {
        return cp_adam_refuse("window hole", cpaddr, 0, val, true);
    }
    if (wop == CP_ADAM_ROP_REQ) {
        return cp_adam_read_request(cpaddr, adam, val, size);
    }
    if (wop != CP_ADAM_WOP) {
        return cp_adam_refuse("write while write opcode != 0x12", cpaddr, adam, val, true);
    }
    if (adam == CP_ADAM_BANK_REG) {
        static const uint32_t banks[4] = { 0, 0x101, 0x202, 0x303 };
        unsigned b;

        for (b = 0; b < 4 && (size != 4 || banks[b] != val); b++) {
        }
        if (b == 4) {
            return cp_adam_refuse("bank value", cpaddr, adam, val, true);
        }
        cp_adam.bank = b;
        return MEMTX_OK;
    }
    if (adam == CP_ADAM_DRIVE_REG) {
        if (size != 4 || val >= (1u << 22)) {
            return cp_adam_refuse("drive register value", cpaddr, adam, val, true);
        }
        cp_adam.drive = val;
        fprintf(stderr, "adam-stub: drive 0x01010C50 <- 0x%06" PRIx64 " pc=0x%08x\n", val,
                cp_adam_pc());
        return MEMTX_OK;
    }
    r = cp_adam_region(adam, size);
    if (r < 0) {
        return cp_adam_refuse("write address", cpaddr, adam, val, true);
    }
    if (r == 5) {
        if (size != 4) {
            return cp_adam_refuse("register write size", cpaddr, adam, val, true);
        }
        return cp_adam_reg_write(cpaddr, adam, val);
    }
    if (adam >= CP_ADAM_NB_BASE) {
        stn_le_p(cp_adam_nb + (adam - CP_ADAM_NB_BASE), size, val);
    } else {
        stn_le_p(cp_adam_fe + (adam - CP_ADAM_FE_BASE), size, val);
    }
    if (cp_adam.crc_armed) {
        cp_adam_crc_bytes(val, size);
    }
    if (!cp_adam.region_hi[r] || adam < cp_adam.region_lo[r]) {
        cp_adam.region_lo[r] = adam;
    }
    if (adam + size > cp_adam.region_hi[r]) {
        cp_adam.region_hi[r] = adam + size;
    }
    if (cp_adam.win_logged < 16) {
        cp_adam.win_logged++;
        fprintf(stderr, "adam-stub: write %s adam=0x%08x size=%u val=0x%" PRIx64
                " pc=0x%08x\n", cp_adam_regions[r].name, adam, size, val, cp_adam_pc());
    }
    return MEMTX_OK;
}

static MemTxResult cp_adam_win_read(void *opaque, hwaddr off, uint64_t *data, unsigned size,
                                    MemTxAttrs attrs)
{
    hwaddr cpaddr = CP_ADAM_WIN_BASE + off;
    uint32_t adam, v;

    *data = 0;
    if (!cp_adam_xlate(off, &adam)) {
        return cp_adam_refuse("window hole", cpaddr, 0, 0, false);
    }
    if (size != 4 || (adam != CP_ADAM_REG_BASE && adam != CP_ADAM_REG_BASE + 4)) {
        return cp_adam_refuse("read address", cpaddr, adam, size, false);
    }
    if (adam == CP_ADAM_REG_BASE) {
        *data = cp_adam.bootreq;  /* [A] the boot request word as last written */
        return MEMTX_OK;
    }
    if (!cp_adam_status_path) {
        return cp_adam_refuse("status read without adam-stub-status", cpaddr, adam, 0, false);
    }
    if (cp_adam.boots == 0) {
        return cp_adam_refuse("status read before a boot request", cpaddr, adam, 0, false);
    }
    if (!cp_adam_status_value(&v)) {
        return cp_adam_refuse("status script has no value", cpaddr, adam, cp_adam.polls, false);
    }
    if (cp_adam.status_logged < 24 || v != cp_adam.last_status) {
        cp_adam.status_logged++;
        fprintf(stderr, "adam-stub: status[%u,%u] = 0x%08x [A script %s] pc=0x%08x\n",
                cp_adam.boots, cp_adam.polls, v, cp_adam_status_path, cp_adam_pc());
    }
    cp_adam.last_status = v;
    cp_adam.polls++;
    *data = v;
    return MEMTX_OK;
}

static const MemoryRegionOps cp_adam_win_ops = {
    .read_with_attrs = cp_adam_win_read,
    .write_with_attrs = cp_adam_win_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void cp_adam_stig_refuse(const char *why, uint32_t cmd, uint64_t val)
{
    fprintf(stderr, "%s: REFUSE stig %s pc=0x%08x adam=0x%08x val=0x%08x\n", cp_adam_tag(), why,
            cp_adam_pc(), cp_ospi_words[0x94 / 4], cmd);
    cp_mmio.stop = true;
    cp_refuse_name = "adam-refuse";
    cp_unmapped(CP_OSPI_BASE + 0x90, 4, "write", val);
}

/*
 * STIG commands of the Adam slave beyond RDSR/RDID: CP_ADAM_STIG_NONE leaves the command to the
 * cp-ospi-flash path, _DONE completed it (rd_lo set), _REFUSED stopped the run.
 */
enum { CP_ADAM_STIG_NONE, CP_ADAM_STIG_DONE, CP_ADAM_STIG_REFUSED };

static int cp_adam_stig(uint32_t cmd, uint64_t val, uint32_t *rd_lo)
{
    uint32_t op = cmd >> 24;
    bool rden = (cmd >> 23) & 1, wren = (cmd >> 15) & 1, aen = (cmd >> 19) & 1;
    uint32_t rdbytes = ((cmd >> 20) & 7) + 1, wrbytes = ((cmd >> 12) & 7) + 1;
    uint32_t abytes = ((cmd >> 16) & 3) + 1;
    uint32_t addr = cp_ospi_words[0x94 / 4], ext = cp_ospi_words[0xE0 / 4] & 0xFF;

    if (op != 0x72 && op != 0x65) {
        return CP_ADAM_STIG_NONE;
    }
    if (ext != (~op & 0xFF)) {
        cp_adam_stig_refuse("extension byte is not the inverse opcode", cmd, val);
        return CP_ADAM_STIG_REFUSED;
    }
    if (op == 0x72) {
        uint32_t v = cp_ospi_words[0xA8 / 4];

        if (rden || !wren || wrbytes != 4 || !aen || abytes != 4 || addr != 0x100 || v > 1) {
            cp_adam_stig_refuse("write config register shape", cmd, val);
            return CP_ADAM_STIG_REFUSED;
        }
        cp_adam.crc_armed = v;
        if (v) {
            cp_adam.crc = 0xFFFFFFFFu;
        }
        *rd_lo = 0;
        if (cp_adam.stig_logged < 64) {
            cp_adam.stig_logged++;
            fprintf(stderr, "%s: STIG op=0x72 addr=0x100 <- 0x%x (crc %s)\n", cp_adam_tag(), v,
                    v ? "armed" : "disarmed");
        }
        return CP_ADAM_STIG_DONE;
    }
    if (!rden || wren || rdbytes != 4 || !aen || abytes != 4 || addr != 0x200) {
        cp_adam_stig_refuse("read config register shape", cmd, val);
        return CP_ADAM_STIG_REFUSED;
    }
    *rd_lo = ~cp_adam.crc;
    if (cp_adam.stig_logged < 64) {
        cp_adam.stig_logged++;
        fprintf(stderr, "%s: STIG op=0x65 addr=0x200 -> 0x%08x (crc read, %s)\n",
                cp_adam_tag(), *rd_lo, cp_adam.crc_armed ? "armed" : "not armed");
    }
    return CP_ADAM_STIG_DONE;
}

/*
 * plan AI adam=on (default on; resolved at init, cp_adam_real_create): the real Adam unit.
 * Labels: [O] CP code or evidence, [I] inference, [A] assumption, [U] unknown.
 *   - Adam cores: two cortex-a7 in their own cpu-cluster (cp_adam_cpus_create, cluster-id 1) and
 *     address space cp_adam_space: SRAM 0x0FE00000, 2 MiB [I], is one buffer that the Adam cores
 *     (a RAM region) and the CP window both reach. The register page 0x0101B000..7F is
 *     cp_adam_regpage. Everything else is the fail-closed catch-all (cp_adam_unmapped_ops), which
 *     prints "adam: UNMAPPED <read|write> addr=.. size=.. val=.. pc=.." and stops like the CP's.
 *     DDR through the window (plan AO): only the NB archive region 0x17800000..+0x2800000 [O 0x1545BA, G16]
 *     takes 0x12 writes, into adam.ddr through the file-scope host pointer cp_adam_ddr; the rest of DDR
 *     refuses. The write opcode 0x93 with extension 0x6C is the CP's read request, accepted and not
 *     stored (cp_adam_read_request); every other opcode refuses.
 *   - Boot [O E9423 G6a/G6b/G7/G13]: four security words (G6a, 0x15411C), the entry (G6b, 0x154132)
 *     and the boot request, CPU write 0x0101B000 = 0 (G7 at 0x15417A; boot 2 in G13,
 *     0x154408..0x154458). The value is 0: E9423 section 3 and the adam-r8 run (E9428) both
 *     accept only 0. The first request releases Adam CPU0 at 0x0FEC0000 in AArch32 SVC with the
 *     MMU off [A] (cp_adam_release_work: the reset state). Later requests store the word for Adam's
 *     code. CPU1 stays held until Adam's own code releases it (phase 2, mechanism [U]).
 *     arm_set_cpu_on is not used: its CPU lookup matches the MPIDR over all CPUs, and the Adam
 *     MPIDR (Aff0 0/1) equals the CP cores' 0/1.
 *   - Status [O E9423 G11]: a CP read of 0x0101B004 before Adam's code wrote it refuses, because 0
 *     is the G11 success value.
 */
#define CP_ADAM_NCPU 2
#define CP_ADAM_PT_MAX_CPUS 8   /* PT_MAX_CPUS of patch_rr_parallel_time.py: 4 CP cores + 2 Adam */
#define CP_ADAM_RDY_NS 1000000  /* [A] P8.4 -> P9.7, as the adam-stub default */
#define CP_ADAM_SR 0x00u        /* [A] RDSR byte: bits 7:2 clear [O 0x1608A2]; WIP and WEL clear */
/*
 * plan AI2 (adam=on, default on; file-scope state, layout-neutral): the devices the Adam loader
 * needs (census adam-loader-census.md sections 3, 4 and 7). Offsets "+0x" are from the loader base
 * 0x0FEC0000 (ld/M.txt). Labels: [O] loader code or evidence, [I] inference, [A] assumption,
 * [U] unknown. Each rule names the loader write->poll pair it answers.
 *   - INTROM handoff [I]: boot request 1 stores 1 at SRAM 0x0FE00100 (cp_adam_real_reg_write).
 *   - GIC, SP804 timers, PL011, copy engine, storage pages, PHY APB, DDRC, DDR RAM and the CP
 *     0xF8 RAM: cp_adam_devices_create. Snapshot: blob "cp-adam" instance 3 (cp_adam_dev, the
 *     storage pages, DDRC and PHY buffers); the DDR and CP RAM are QEMU RAM blocks.
 */
#define CP_ADAM_GICD      0x01021000u   /* [O] GICv2 distributor */
#define CP_ADAM_GICC      0x01022000u   /* [O] GICv2 CPU interface (PERIPHBASE 0x01020000 [I]) */
#define CP_ADAM_NIRQ      192           /* [O] INTIDs 0..191: ICFGR stores at +0xC08..+0xC2C */
#define CP_ADAM_TIM_INTID 51            /* [O] app table 0xFE7AD04: INTIDs 0x33..0x3A; timer t of module m = 51 + 2m + t (plan AP) */
#define CP_ADAM_TIM_HZ    48000000u     /* [I] SP804 clock: LOAD 48000 = 1 ms tick (census 4, 0x01001000) */
#define CP_ADAM_TIM_BASE  0x01000000u   /* [O] SP804 #0 (+0x0000, error delay), #1 (0x01001000, the loader tick: timer 0 = INTID 53 [O]), #2 (0x01002000), #3 (0x01003000, plan AP) */
#define CP_ADAM_NTIM      4
#define CP_ADAM_DMA_BASE  0x0100B000u   /* [I identity, O registers] memory-to-memory copy engine */
#define CP_ADAM_UART_BASE 0x0100D000u   /* [O] PL011: IBRD 0x34, FBRD 5, LCR_H 0x60, CR 0x301 */
#define CP_ADAM_PHY_BASE  0x02000000u   /* [O strings] Synopsys DWC DDR PHY APB, 16-bit registers at 2 x regaddr */
#define CP_ADAM_PHY_SIZE  0x00800000u   /* [O] 4 instances x 2 MiB (id bits 21:20); PMU and mailbox at instance 0 */
#define CP_ADAM_PHY_D0004 0x001A0008u   /* UctWriteProtShadow, mailbox status: PHY reg 0xD0004 x2 */
#define CP_ADAM_PHY_D0031 0x001A0062u   /* mailbox ack (write 0) */
#define CP_ADAM_PHY_D0032 0x001A0064u   /* mailbox message */
#define CP_ADAM_PHY_D0034 0x001A0068u   /* mailbox message, second word */
#define CP_ADAM_PHY_D0099 0x001A0132u   /* MicroReset: write 0 releases the PHY uC and posts a message */
#define CP_ADAM_DDRC_BASE 0x03200000u   /* [U] DDR controller (loader name ddrmemc) and pad IO */
#define CP_ADAM_DFI_INIT_NS 1000        /* [A] plan AK: dfi_init_complete latency after dfi_init_start, virtual time */
#define CP_ADAM_DDRC_SIZE 0x00008000u   /* [O] 0x03200000..0x03207FFF (0x03205xxx pad IO inside) */
#define CP_ADAM_DDR_SIZE  0x10000000u
#define CP_ADAM_CPRAM_BASE 0xF8000000ULL /* [I] CP RAM for the buffer objects (census 6, loader-independent) */
#define CP_ADAM_CPRAM_SIZE 0x01000000u   /* 16 MiB: M6 pages 0xF8000000..0xF8FFFFFF */
#define CP_ADAM_NSTORE    16
/*
 * plan AO (adam=on, default on; file-scope state, layout-neutral except the added devices): the app devices on the
 * path from its entry 0x0FE10000 to B004 = 3 (census adam-app-census.md sections 2 and 5; app fn = function of
 * adam_app.bin). The app's own MMU maps MMIO only in 0x01000000..0x033FFFFF [O]. Labels as plan AI2.
 *   - Cores: cortex-a7 with has_el3 (Security Extensions: the app's NSACR accesses at 0x0FE67DF4/0x0FE67DFC, fn
 *     0xFE67DEC, are UNDEF without EL3) and CNTFRQ 12 MHz (TVAL 12000 = 1 ms tick [I]); cp_adam_cpus_create.
 *   - Storage: 0x01019000 system-counter enable word (bit 0 by read-modify-write at 0x0FE10100 and in fn 0xFE18E0C;
 *     the counter runs regardless, meaning [U]). GPIO ports 0x01005100..0x01005600 inside the 0x01005000 page.
 *   - cp_adam_pl330, cp_adam_pl022: QEMU's pl330 and pl022 (devices_create).
 *   - Left fail-closed (the catch-all stops on them): the NPU front-end 0x03002000/0x03003000 (INTID 95) and the PHY
 *     alias 0x03100000; neither is touched before B004 = 3 [O decode, plan AP]. The census rows for the SP804 #3, the
 *     NPU, JNP/AIF and the 0x01018000 key block were wrong: plan AP models them.
 *   - CPU1 stays held: the app kernel is single-processor (TSysPrNum 1) [O]; the INTROM release is [U].
 */
/*
 * plan AP (adam=on, default on; file-scope state, no new option): the devices the user main's Initialize loops reach
 * through virtual dispatch (obj->vtbl[2], fn 0xFE1F274 -> fn 0xFE20C98, fn 0xFE21264 ...), all before B004 = 3
 * (fn 0xFE1DF90). Evidence: adam-npu-jnp.md (static decode, run ao-look: 32 unmapped accesses), adam-ddrpower.md.
 * Labels as plan AI2.
 *   - SP804 x4 with one interrupt per timer (the sp804 patch's "timer-irq" outputs): the VIP driver's 1-unit delay
 *     (fn 0xFE3ABC8 -> 0xFE3AC84 -> fn 0xFE37734) arms module 0 timer 1 and waits on an event flag with an infinite
 *     timeout; the flag is set by the INTID 52 handler [O]. Module m timer t -> INTID 51 + 2m + t [O table 0xFE7AD04].
 *   - VIPLite NPU 0x03000000 (Vivante GC register layout [I], INTID 94 not raised): storage, except 0x004 idle reads
 *     0xFFFFFFFF [I], 0x000 clock control reads written | 0x30000 (the reset loop tests (v & 0x30000) == 0x30000 [O]),
 *     0x010 interrupt acknowledge is read-to-clear with no source (reads 0), 0x388 reads 0 (reset loop, bit 0 clear is
 *     good [O]). A silent NPU costs one 100 ms timeout of the init-states command, whose result is ignored [O]. The chip
 *     ID words 0x020/0x024/0x028 are storage, reset 0 [U values; the boot path compares none]; 0x030 resets to 0xD4
 *     (plan AX, cp_adam_real_reset).
 *   - JNP 0x0300C000 (INTID 140) and AIF 0x0300D000 (INTID 141), neither interrupt raised: storage, the busy
 *     registers read 0 (JNP +0x08 bit 0, AIF +0x04; the boot path only tests them [O]). The AIF LUT window (+0xE0..+0xFC)
 *     is write-only storage on the boot path [O]. JNP/AIF Initialize runs twice (loop 1 and loop 2); storage covers it.
 *   - Key block 0x01018000 (fn 0xFE436BC, after the DDR reprogram fn 0xFE439C4): one storage page, reset 0. +0x18
 *     bit 3 reads 0 [U: the real value], which takes the no-write path; with bit 3 set the app writes +0x08, +0x40,
 *     +0x00 = 0xAA02, polls +0x0C bit 5 = 1 and writes +0x10 = 0x20, which is not modelled.
 *   - DDRC 0x03207680 bit 31 reads 0 (cp_adam_ddrc_read): the app's own write -> poll pairs 0xFE43BB2 -> 0xFE43BB4 and
 *     0xFE43BC2 -> 0xFE43BC6 (helper fn 0xFE439A8) wait for the request bit 31 [I] to clear, so the command completes
 *     at once. The loader's 0x7780 bit 0 rule is unchanged.
 */
#define CP_ADAM_CNTFRQ    12000000u     /* [I] TVAL 12000 = 1 ms (TTimPeriod 1), log time = CNTPCT / 12 us [O fn 0xFE18400, 0xFE18E0C] */
#define CP_ADAM_GPIO_LO   0x100u        /* [O] ports 0x01005100..0x010056FF = +0x100..+0x6FF of adam.pinmux, stride 0x100 */
#define CP_ADAM_GPIO_HI   0x700u
#define CP_ADAM_PL330A    0x01007000u   /* [O] PL330 #0 (fn 0xFE3E47C): events -> INTIDs 91, 92, abort 93 [A split] */
#define CP_ADAM_PL330B    0x03004000u   /* [O] PL330 #1: events -> INTIDs 142, 143, abort 144 [A split] */
#define CP_ADAM_SSP0      0x01009000u   /* [I identity] PL022 #0: its one IRQ -> INTID 65 [A], 66..70 unwired [U] */
#define CP_ADAM_SSP1      0x0100A000u   /* [I identity] PL022 #1: its one IRQ -> INTID 71 [A], 72..76 unwired [U] */

/* plain storage page (reset 0): the loader's clock, pad, GPIO and DDR sequencer blocks [O census 4] */
typedef struct CpAdamPage {
    const char *name;
    uint32_t base, size;
    bool self_clear;            /* 0x01033080 reads 0 at once after the write (loader +0x1B14..+0x1B24) */
    uint8_t *buf;
} CpAdamPage;

#define CP_ADAM_PAGE_GPIO 0     /* plan AO: index of the page whose +0x100..+0x6FF are the GPIO ports (the struct stays layout-neutral) */
#define CP_ADAM_PAGE_NPU  8     /* plan AP: indices of the NPU, JNP and AIF pages (derived registers in cp_adam_npu_read) */
#define CP_ADAM_PAGE_JNP  9
#define CP_ADAM_PAGE_AIF  10

static DeviceState *cp_adam_gic_dev;    /* plan AX: Adam's GIC, input INTID - 32 */
static bool cp_aspi = true;       /* cp-aspi, contract at cp_get_aspi */
static qemu_irq cp_adam_pin7_irq;       /* CP input line 17 * 32 + 0 (port 0x11 pin 0) */
static uint32_t cp_adam_hif_level;      /* CP wire levels at port 3 pin 5, bit n */
static uint32_t cp_adam_hif_irq_out;    /* the GIC lines driven so far, bit n */
static bool cp_adam_pin7_level;         /* the level driven on line 544 so far */
static qemu_irq cp_adam_pin6_irq;       /* cp-aspi: CP input line 17 * 32 + 4 (port 0x11 pin 4) */
static bool cp_adam_pin6_level;         /* idles high before Adam drives it [A: pull-up] */
static bool cp_adam_pin6_driven;

static CpAdamPage cp_adam_pages[CP_ADAM_NSTORE] = {
    { "adam.pinmux", 0x01005000, 0x1000, false, NULL },    /* CP patch list 0x01005120..0x01005660 (census 4); GPIO ports (plan AO) */
    { "adam.crg", 0x01010000, 0x1000, false, NULL },       /* CRG; the CP's bank 0x800 and drive 0xC50 land here */
    { "adam.gpio", 0x01013000, 0x1000, false, NULL },      /* +0x50, +0x60 */
    { "adam.serial", 0x01032000, 0x1000, false, NULL },    /* +0x0C never busy (loader +0x0A98..+0x0B60 only if [r6+2]) */
    { "adam.ddr-seq", 0x01033000, 0x1000, true, NULL },    /* +0x80 request/ack (loader +0x1B14, +0x1B24) */
    { "adam.ddr-clk0", 0x03180000, 0x1000, false, NULL },  /* 0xFF stores (loader +0x25EC, +0x2600) */
    { "adam.ddr-clk", 0x031C0000, 0x1000, false, NULL },   /* +0x120 gate (loader +0x1990) */
    { "adam.syscnt", 0x01019000, 0x1000, false, NULL },    /* plan AO: +0x00 system-counter enable, bit 0 [I], storage */
    { "adam.npu", 0x03000000, 0x1000, false, NULL },       /* plan AP: VIPLite NPU, register size 0x1000 [O platform struct +0x20] */
    { "adam.jnp", 0x0300C000, 0x1000, false, NULL },       /* plan AP: JNP engine, +0x08 bit 0 busy */
    { "adam.aif", 0x0300D000, 0x1000, false, NULL },       /* plan AP: AIF block, +0x04 busy */
    { "adam.key", 0x01018000, 0x1000, false, NULL },       /* plan AP: key block of the DDR power library, +0x18 bit 3 = 0 */
    { "adam.gpio-b", 0x01006000, 0x1000, false, NULL },    /* plan AW: GPIO bank B, 8-word register file, pins 0x20..0x2F, no alias [O fn 0xFE3C6E6, 0xFE3C5E6] */
    { "adam.ssp-dma1", 0x0100C000, 0x1000, false, NULL },  /* plan AW: SSP DMA unit 1, same register block as 0x0100B000, no copy engine [A: no copy use decoded] */
    { "adam.clk-cmd0", 0x01011000, 0x1000, false, NULL },  /* plan AW: write-only power/clock commands (+0xC00) [O fn 0xFE4386C..0xFE43980] */
    { "adam.clk-cmd1", 0x01031000, 0x1000, false, NULL },  /* plan AW: write-only power/clock commands (+0xB0/+0xB4) */
};

typedef struct CpAdamDev {
    uint32_t phy_msg;           /* a training message is present: set by MicroReset 0, cleared by the ack */
    uint32_t dma[0x80 / 4];     /* copy engine +0x00..+0x3C (loader +0x1680), channel 1 words +0x58/+0x60 (app SPI open) */
    int64_t dfi_complete_deadline;  /* plan AK: 0x03207800 bit 0 reads 0 before this QEMU_CLOCK_VIRTUAL time */
} CpAdamDev;

static CpAdamDev cp_adam_dev;
static uint8_t *cp_adam_phy;        /* PHY APB, 8 MiB (4 instances) */
static uint8_t *cp_adam_ddrc;       /* DDR controller, 32 KiB */
static AddressSpace cp_adam_as;     /* the Adam space, for the copy engine */
static CPUState *cp_adam_cpu_all[CP_ADAM_NCPU];

static void cp_adam_unmapped(const char *what, hwaddr addr, unsigned size, uint64_t val)
{
    /* diagnostic mmio-stop=off: log only the first distinct addresses, as the CP catch-all (the list is
     * shared; bit 48 tags an Adam address, whose numbers overlap the CP's) */
    if (!cp_mmio.stop && !cp_first_seen(addr | (1ULL << 48))) {
        return;
    }
    fprintf(stderr, "adam: UNMAPPED %s addr=0x%08" HWADDR_PRIx " size=%u val=0x%" PRIx64
            " pc=0x%08x\n", what, addr, size, val, cp_adam_pc());
    fflush(stderr);
    if (cp_mmio.stop) {
        cp_refuse_name = "adam-unmapped";
        if (a6700_runctl_on()) {
            /* runctl: a recorded refusal and an exact stop replace _exit(2), as cp_unmapped */
            a6700_runctl_event_g(cp_refuse_name, A6700_RC_REFUSED);
            cp_refuse_pending = current_cpu != NULL;
            return;
        }
        cp_stop_exit();
    }
}

static MemTxResult cp_adam_unmapped_read(void *opaque, hwaddr addr, uint64_t *data,
                                         unsigned size, MemTxAttrs attrs)
{
    *data = 0;
    cp_adam_unmapped("read", addr, size, 0);
    return cp_take_refusal();
}

static MemTxResult cp_adam_unmapped_write(void *opaque, hwaddr addr, uint64_t val,
                                          unsigned size, MemTxAttrs attrs)
{
    cp_adam_unmapped("write", addr, size, val);
    return cp_take_refusal();
}

static const MemoryRegionOps cp_adam_unmapped_ops = {
    .read_with_attrs = cp_adam_unmapped_read,
    .write_with_attrs = cp_adam_unmapped_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
};

/* Adam's own view of the register page (its accesses; the CP side is cp_adam_real_win_*) */
static uint64_t cp_adam_rp_read(void *opaque, hwaddr off, unsigned size)
{
    return off + size <= CP_ADAM_REG_SIZE ? ldn_le_p(cp_adam_regpage + off, size) : 0;
}

static void cp_adam_rp_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    if (off + size > CP_ADAM_REG_SIZE) {
        return;
    }
    stn_le_p(cp_adam_regpage + off, size, val);
    if (off <= 4 && off + size > 4) {
        cp_adam_status_seen = true;   /* Adam's code wrote its status word 0x0101B004 */
    }
}

static const MemoryRegionOps cp_adam_rp_ops = {
    .read = cp_adam_rp_read,
    .write = cp_adam_rp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/* Release of Adam CPU0 at the loader entry: cpu_reset is AArch32 SVC (Secure with has_el3, plan AO) with the MMU off [A] */
static void cp_adam_release_work(CPUState *cs, run_on_cpu_data data)
{
    cpu_reset(cs);
    cs->halted = 0;
    ARM_CPU(cs)->power_state = PSCI_ON;   /* as cp_core_release_work: the reset powers it off */
    cpu_set_pc(cs, CP_ADAM_LOADER);
}

/* CP writes to the register page (E9423 section 3): security words, entry, boot request */
static MemTxResult cp_adam_real_reg_write(hwaddr cpaddr, uint32_t adam, uint32_t v)
{
    uint32_t off = adam - CP_ADAM_REG_BASE;
    uint32_t want = cp_adam.boots == 0 ? CP_ADAM_LOADER : CP_ADAM_APP;

    if (off == 0x00) {
        if (v != 0) {
            return cp_adam_refuse("boot request value", cpaddr, adam, v, true);
        }
        if (cp_adam.boots == 2) {
            return cp_adam_refuse("third boot request", cpaddr, adam, v, true);
        }
        if (cp_adam.entry != want) {
            return cp_adam_refuse("entry does not match the image", cpaddr, adam,
                                  cp_adam.entry, true);
        }
        if (cp_adam.boots == 0 && cp_adam.sec_ok != 0xF) {
            return cp_adam_refuse("boot request without the security words", cpaddr, adam,
                                  cp_adam.sec_ok, true);
        }
        stl_le_p(cp_adam_regpage, v);
        cp_adam.bootreq = v;
        cp_adam.boots++;
        fprintf(stderr, "adam: boot %u request entry=0x%08x pc=0x%08x\n", cp_adam.boots,
                cp_adam.entry, cp_adam_pc());
        if (cp_adam.boots == 1) {
            /*
             * plan AI2 [I, INTROM handoff stand-in]: SRAM 0x0FE00100 := 1 before CPU0 starts. The loader's
             * main requires it (+0x5DC4..+0x5DD0, else fatal(-2) at +0x5DD8); no Adam or CP code writes it.
             */
            stl_le_p(cp_adam_fe + 0x100, 1);
            async_run_on_cpu(cp_adam_cpu0, cp_adam_release_work, RUN_ON_CPU_NULL);
        }
        cp_adam_log_regions(cp_adam.boots == 1 ? "at boot 1" : "at boot 2");
        return MEMTX_OK;
    }
    if (off == 0x10) {
        if (v != want) {
            return cp_adam_refuse("entry", cpaddr, adam, v, true);
        }
        cp_adam.entry = v;
        stl_le_p(cp_adam_regpage + off, v);
        fprintf(stderr, "adam: entry <- 0x%08x\n", v);
        return MEMTX_OK;
    }
    if (off >= 0x70 && off < 0x80 && !(off & 3)) {
        unsigned i = (off - 0x70) / 4;

        if (v != cp_adam_security[i]) {
            return cp_adam_refuse("security word", cpaddr, adam, v, true);
        }
        cp_adam.sec_ok |= 1u << i;
        stl_le_p(cp_adam_regpage + off, v);
        fprintf(stderr, "adam: security[%u] = 0x%08x ok\n", i, v);
        return MEMTX_OK;
    }
    return cp_adam_refuse("register write", cpaddr, adam, v, true);
}

/* CP window write, real Adam: the stub's decode (write opcode 12/ED, bank, drive) and Adam SRAM */
static MemTxResult cp_adam_real_win_write(void *opaque, hwaddr off, uint64_t val, unsigned size,
                                          MemTxAttrs attrs)
{
    hwaddr cpaddr = CP_ADAM_WIN_BASE + off;
    uint32_t wop = cp_ospi_words[0x08 / 4] & 0xFF;
    uint32_t adam;
    int r;

    if (!cp_adam_xlate(off, &adam)) {
        return cp_adam_refuse("window hole", cpaddr, 0, val, true);
    }
    if (wop == CP_ADAM_ROP_REQ) {
        return cp_adam_read_request(cpaddr, adam, val, size);
    }
    if (wop != CP_ADAM_WOP) {
        return cp_adam_refuse("write while write opcode != 0x12", cpaddr, adam, val, true);
    }
    if (adam == CP_ADAM_BANK_REG) {
        static const uint32_t banks[4] = { 0, 0x101, 0x202, 0x303 };
        unsigned b;

        for (b = 0; b < 4 && (size != 4 || banks[b] != val); b++) {
        }
        if (b == 4) {
            return cp_adam_refuse("bank value", cpaddr, adam, val, true);
        }
        cp_adam.bank = b;
        stl_le_p(cp_adam_pages[1].buf + (adam - 0x01010000u), val);   /* plan AI2: the CRG page (+0x800) */
        return MEMTX_OK;
    }
    if (adam == CP_ADAM_DRIVE_REG) {
        if (size != 4 || val >= (1u << 22)) {
            return cp_adam_refuse("drive register value", cpaddr, adam, val, true);
        }
        cp_adam.drive = val;
        stl_le_p(cp_adam_pages[1].buf + (adam - 0x01010000u), val);   /* plan AI2: the CRG page (+0xC50) */
        fprintf(stderr, "adam: drive 0x01010C50 <- 0x%06" PRIx64 " pc=0x%08x\n", val,
                cp_adam_pc());
        return MEMTX_OK;
    }
    if (adam >= CP_ADAM_REG_BASE && adam < CP_ADAM_REG_BASE + CP_ADAM_REG_SIZE) {
        if (size != 4) {
            return cp_adam_refuse("register write size", cpaddr, adam, val, true);
        }
        return cp_adam_real_reg_write(cpaddr, adam, val);
    }
    /*
     * plan AX: SRAM is a plain view like DDR [O decode: Adam reads the HIF mailbox 0x0FE00000 with explicit cache
     * invalidate, the signature of an external bus master]. The declared regions (loader, app, parameter and trace
     * blocks, the NB archive 0x17800000..+0x2800000 [O 0x1545BA, G16]) only account and hash; 0x12 window writes only.
     */
    r = cp_adam_region(adam, size);
    if (cp_adam_in_ddr(adam, size)) {
        /* plan AW: the window is a plain view of Adam's DDR (fixed translation, bank register 0x01010800 [O]) */
        stn_le_p(cp_adam_ddr + (adam - CP_ADAM_DDR_BASE), size, val);
    } else if (!cp_adam_in_sram(adam, size)) {
        return cp_adam_refuse("write address", cpaddr, adam, val, true);
    } else {
        stn_le_p(cp_adam_fe + (adam - CP_ADAM_FE_BASE), size, val);
    }
    if (cp_adam.crc_armed) {
        cp_adam_crc_bytes(val, size);
    }
    if (r >= 0) {   /* the boot-request hashes cover the declared regions, incl. the NB archive */
        if (!cp_adam.region_hi[r] || adam < cp_adam.region_lo[r]) {
            cp_adam.region_lo[r] = adam;
        }
        if (adam + size > cp_adam.region_hi[r]) {
            cp_adam.region_hi[r] = adam + size;
        }
    }
    if (cp_adam.win_logged < 16) {
        cp_adam.win_logged++;
        fprintf(stderr, "adam: write %s adam=0x%08x size=%u val=0x%" PRIx64 " pc=0x%08x\n",
                r >= 0 ? cp_adam_regions[r].name : "ddr", adam, size, val, cp_adam_pc());
    }
    return MEMTX_OK;
}

/* CP window read, real Adam: SRAM, the boot request word, and the status word once Adam wrote it */
static MemTxResult cp_adam_real_win_read(void *opaque, hwaddr off, uint64_t *data, unsigned size,
                                         MemTxAttrs attrs)
{
    hwaddr cpaddr = CP_ADAM_WIN_BASE + off;
    uint32_t adam;

    *data = 0;
    if (!cp_adam_xlate(off, &adam)) {
        return cp_adam_refuse("window hole", cpaddr, 0, 0, false);
    }
    if (adam >= CP_ADAM_REG_BASE && adam < CP_ADAM_REG_BASE + CP_ADAM_REG_SIZE) {
        if (size != 4 || (adam != CP_ADAM_REG_BASE && adam != CP_ADAM_REG_BASE + 4)) {
            return cp_adam_refuse("read address", cpaddr, adam, size, false);
        }
        if (adam == CP_ADAM_REG_BASE + 4 && !cp_adam_status_seen) {
            return cp_adam_refuse("status read before Adam wrote it", cpaddr, adam, 0, false);
        }
        *data = ldl_le_p(cp_adam_regpage + (adam - CP_ADAM_REG_BASE));
        return MEMTX_OK;
    }
    if (cp_adam_in_ddr(adam, size)) {
        *data = ldn_le_p(cp_adam_ddr + (adam - CP_ADAM_DDR_BASE), size);
        return MEMTX_OK;
    }
    if (adam < CP_ADAM_FE_BASE || adam - CP_ADAM_FE_BASE + size > CP_ADAM_FE_SIZE) {
        return cp_adam_refuse("read address", cpaddr, adam, size, false);
    }
    *data = ldn_le_p(cp_adam_fe + (adam - CP_ADAM_FE_BASE), size);
    return MEMTX_OK;
}

static const MemoryRegionOps cp_adam_real_win_ops = {
    .read_with_attrs = cp_adam_real_win_read,
    .write_with_attrs = cp_adam_real_win_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/*
 * The Adam slave on CS1 (plan AI; CONFIG 0x6C1 [O]: chip select 1, decode bit 9). Two-byte
 * opcodes (opcode, inverse) [O]: 05/FA RDSR, 9F/60 RDID, and the 72/8D and 65/9A config
 * registers of cp_adam_stig [O E9428]. Any other opcode or shape refuses.
 */
static int cp_adam_real_stig(uint32_t cmd, uint64_t val, uint32_t *rd_lo)
{
    uint32_t op = cmd >> 24;
    bool rden = (cmd >> 23) & 1;
    uint32_t rdbytes = ((cmd >> 20) & 7) + 1;
    uint32_t ext = cp_ospi_words[0xE0 / 4] & 0xFF;
    uint32_t delay = cp_ospi_words[0xB4 / 4] & 0x7F;
    int r = cp_adam_stig(cmd, val, rd_lo);

    if (r != CP_ADAM_STIG_NONE) {
        return r;
    }
    if (ext != (~op & 0xFF)) {
        cp_adam_stig_refuse("extension byte is not the inverse opcode", cmd, val);
        return CP_ADAM_STIG_REFUSED;
    }
    if (!rden) {
        cp_adam_stig_refuse("no read phase", cmd, val);
        return CP_ADAM_STIG_REFUSED;
    }
    if (op == 0x05) {
        /* RDSR: 1 or 2 bytes [O 0x160870, 0x160882] */
        if (rdbytes > 2) {
            cp_adam_stig_refuse("rdsr bytes", cmd, val);
            return CP_ADAM_STIG_REFUSED;
        }
        *rd_lo = CP_ADAM_SR;
    } else if (op == 0x9F) {
        /* RDID: 4 bytes [O 0x15FDF4]; the ID only inside the capture window [A, E9428 cycle 6] */
        if (rdbytes != 4) {
            cp_adam_stig_refuse("rdid bytes", cmd, val);
            return CP_ADAM_STIG_REFUSED;
        }
        *rd_lo = (delay >= CP_ADAM_RDID_WIN_LO && delay <= CP_ADAM_RDID_WIN_HI) ?
                 CP_OSPI_FLASH_ID_LO : 0;
    } else {
        cp_adam_stig_refuse("opcode", cmd, val);
        return CP_ADAM_STIG_REFUSED;
    }
    if (cp_adam.stig_logged < 64 && (op != 0x9F || (delay % 0x20) == 0)) {
        cp_adam.stig_logged++;   /* RDID sweep: only every 0x20th delay is logged */
        fprintf(stderr, "adam: STIG op=0x%02x -> 0x%08x (ext 0x%02x, delay 0x%02x)\n", op,
                *rd_lo, ext, delay);
    }
    return CP_ADAM_STIG_DONE;
}

static void cp_ospi_flash_start(uint32_t cmd, uint64_t val)
{
    uint32_t op = cmd >> 24;
    bool rden = (cmd >> 23) & 1;
    uint32_t rdbytes = ((cmd >> 20) & 7) + 1;  /* [r4+4] = read bytes (0x161DFC..0x161E06) */
    uint32_t rd_lo;

    if (cp_ospi_nor_on) {  /* E6700002: the NOR boot flash, not the cpapp-side device */
        cp_ospi_nor_stig(cmd, val);
        return;
    }
    if (cp_mmio.trace) {
        cp_ospi_flash_trace_request();
    }
    cmd &= ~1u;  /* bit 0 is the start trigger, not stored */
    if (cp_adam_real) {
        /* plan AI: dispatch by chip select (CONFIG bits 13:10) and decode bit 9; CS1 decode 1 is Adam */
        if (((cp_ospi_config >> 10) & 0xF) != 1 || !((cp_ospi_config >> 9) & 1)) {
            cp_ospi_flash_refuse("no slave on this chip select", cmd, val);
            return;
        }
        if (cp_adam_real_stig(cmd, val, &rd_lo) == CP_ADAM_STIG_REFUSED) {
            return;
        }
        goto done;
    }
    if (cp_adam_on) {  /* E9428: config registers 0x100/0x200 of the Adam slave */
        int r = cp_adam_stig(cmd, val, &rd_lo);

        if (r == CP_ADAM_STIG_REFUSED) {
            return;
        }
        if (r == CP_ADAM_STIG_DONE) {
            goto done;
        }
    }
    if (!cp_ospi_flash_on) {
        /* plan AI: without cp-ospi-flash (and adam) no slave is modelled, so nothing answers */
        cp_ospi_flash_refuse("no slave modelled (cp-ospi-flash off)", cmd, val);
        return;
    }
    if (!rden) {
        cp_ospi_flash_refuse("no read phase", cmd, val);
        return;
    }
    switch (op) {
    case CP_OSPI_FLASH_OP_RDSR:
        if (rdbytes > 2) {  /* 1 or 2 bytes from the two call sites at 0x160870 and 0x160882 */
            cp_ospi_flash_refuse("rdsr bytes", cmd, val);
            return;
        }
        rd_lo = CP_OSPI_FLASH_SR_RESET;
        break;
    case CP_OSPI_FLASH_OP_RDID:
        if (rdbytes != 4) {  /* the caller at 0x15FDF4 asks for 4 */
            cp_ospi_flash_refuse("rdid bytes", cmd, val);
            return;
        }
        rd_lo = CP_OSPI_FLASH_ID_LO;  /* [A], see the define above */
        if (cp_adam_on) {
            uint32_t delay = cp_ospi_words[0xB4 / 4] & 0x7F;

            if (delay < CP_ADAM_RDID_WIN_LO || delay > CP_ADAM_RDID_WIN_HI) {
                rd_lo = 0;  /* E9428 [A]: outside the capture window */
            }
        }
        break;
    default:
        cp_ospi_flash_refuse("opcode", cmd, val);
        return;
    }
    if (cp_adam_on && cp_adam.stig_logged < 64 &&
        (op != CP_OSPI_FLASH_OP_RDID || (cp_ospi_words[0xB4 / 4] & 0x7F) % 0x20 == 0)) {
        cp_adam.stig_logged++;  /* RDID sweep: only every 0x20th delay is logged */
        fprintf(stderr, "adam-stub: STIG op=0x%02x addr=0x%x -> 0x%08x (ext 0x%02x, delay 0x%02x)\n",
                op, cp_ospi_words[0x94 / 4], rd_lo, cp_ospi_words[0xE0 / 4] & 0xFF,
                cp_ospi_words[0xB4 / 4] & 0x7F);
    }
done:
    cp_ospi_cmd = cmd;  /* bit 1 clear: completed */
    cp_ospi_rd_lo = rd_lo;
    cp_ospi_rd_hi = 0;
    if (cp_mmio.trace) {
        fprintf(stderr, "a6700-cp: OSPI-STIG op=0x%02x cmd=0x%08x rd_lo=0x%08x\n",
                op, cmd, cp_ospi_rd_lo);
    }
}

/*
 * [O/log] (E9358) cp-pc-sample=on (default off, log only): a QEMU virtual-clock timer, not a
 * gdb stub and not HMP, samples each CPU every 0.5 s of guest time. It prints the PC, LR, SP
 * and the 16 bytes at PC read from guest memory with cpu_memory_rw_debug (no state change).
 * It exists to see which code runs at the 0x612980 store loop (E9350, E9357). Timer events can
 * shift the guest schedule slightly, so a sample is evidence of the PC, not a stop claim.
 */
#define CP_PC_SAMPLE_PERIOD_NS (500 * 1000 * 1000LL)
/*
 * E9432 cp-rr-slice-ns (opt-in, default 0 = off): a no-op QEMU_CLOCK_VIRTUAL timer on the
 * absolute grid k * N ns. Under -icount the round-robin TCG thread gives each vCPU
 * (next virtual deadline) / ncpu instructions per turn (accel/tcg icount_percpu_budget), so
 * with no other early deadline than the 100 ms rr kick timer core 0 runs 12.5 M instructions
 * (shift=1, 4 cores) before cores 1..3 execute their first one. The loader then completes
 * both mailbox releases (0xFE049480 and the hand-off 0xFE04EA7C..0xFE04EAB8) before the
 * secondaries mark their ready byte 0xFF at 0xFE04947C, and they wait forever in the pen
 * 0xFE0494CC [O adam-r1, I order]. The grid deadlines cut the slices to N / (2 ns * ncpu)
 * instructions, so all cores start within one slice as on the real SoC [A]. The callback
 * changes no guest state; the grid is absolute, so a loaded snapshot keeps the cold phase.
 */
static QEMUTimer *cp_rr_slice_timer;
static int64_t cp_rr_slice_period;

static void cp_rr_slice_cb(void *opaque)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    timer_mod(cp_rr_slice_timer, (now / cp_rr_slice_period + 1) * cp_rr_slice_period);
}

static void cp_rr_slice_start(uint32_t ns)
{
    cp_rr_slice_period = ns;
    cp_rr_slice_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_rr_slice_cb, NULL);
    timer_mod(cp_rr_slice_timer, cp_rr_slice_period);
    error_printf("sony-a6700-cp: cp-rr-slice-ns=%u (E9432): virtual deadline grid bounds "
                 "icount round-robin slices\n", ns);
}

static QEMUTimer *cp_pc_timer;
static uint32_t cp_pc_samples;
/* E9364 log-only: guest words printed at every sample (cp-pc-sample-probe=0xA;0xB;...). */
static uint32_t cp_pc_probe_addr[16];
/* E9364 log-only: after the first BELL the sampler runs every 1 ms of guest time for 2 s. */
static bool cp_pc_sampler_on;
static int64_t cp_pc_fast_until = -1;
/* E9369 log-only: fixed guest-time window [start, end) ns sampled every 1 ms (cp-pc-sample-window). */
static int64_t cp_pc_win_start = -1, cp_pc_win_end = -1;
static unsigned cp_pc_probe_n;

static CPUState *first_cpu_for_probe(void)
{
    return first_cpu;
}

static void cp_pc_sample_cb(void *opaque)
{
    CPUState *cs;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    CPU_FOREACH(cs) {
        ARMCPU *cpu = ARM_CPU(cs);
        CPUARMState *env = &cpu->env;
        uint32_t pc = is_a64(env) ? (uint32_t)env->pc : env->regs[15];
        uint8_t w[16];
        int i;

        if (cpu_memory_rw_debug(cs, pc, w, sizeof(w), false) != 0) {
            memset(w, 0xee, sizeof(w));
        }
        uint8_t flag[4] = { 0xee, 0xee, 0xee, 0xee };
        uint32_t r6 = is_a64(env) ? 0 : env->regs[6];

        if (!is_a64(env)) {
            (void)cpu_memory_rw_debug(cs, r6, flag, sizeof(flag), false);
        }
        fprintf(stderr, "a6700-cp: PC-SAMPLE n=%u t_ns=%" PRId64 " cpu=%d pc=0x%08x lr=0x%08x"
                " sp=0x%08x r6=0x%08x [r6]=0x%08x r0=0x%08x r1=0x%08x r2=0x%08x r3=0x%08x"
                " bytes=", cp_pc_samples, now, cs->cpu_index, pc,
                is_a64(env) ? (uint32_t)env->xregs[30] : env->regs[14],
                is_a64(env) ? (uint32_t)env->xregs[31] : env->regs[13], r6,
                ldl_le_p(flag),
                is_a64(env) ? 0 : env->regs[0], is_a64(env) ? 0 : env->regs[1],
                is_a64(env) ? 0 : env->regs[2], is_a64(env) ? 0 : env->regs[3]);
        for (i = 0; i < (int)sizeof(w); i++) {
            fprintf(stderr, "%02x", w[i]);
        }
        fprintf(stderr, "\n");
    }
    for (unsigned k = 0; k < cp_pc_probe_n; k++) {
        uint8_t pw[4] = { 0xee, 0xee, 0xee, 0xee };

        (void)cpu_memory_rw_debug(first_cpu_for_probe(), cp_pc_probe_addr[k], pw, 4, false);
        fprintf(stderr, "a6700-cp: PC-PROBE n=%u t_ns=%" PRId64 " addr=0x%08x word=0x%08x\n",
                cp_pc_samples, now, cp_pc_probe_addr[k], ldl_le_p(pw));
    }
    cp_pc_samples++;
    {
        bool fast = (now < cp_pc_fast_until) ||
                    (cp_pc_win_start >= 0 && now >= cp_pc_win_start && now < cp_pc_win_end);
        timer_mod(cp_pc_timer, now + (fast ? 1000000LL : CP_PC_SAMPLE_PERIOD_NS));
    }
}

static void cp_pc_sample_start(const char *probe, const char *window)
{
    cp_pc_sampler_on = true;
    if (window && *window) {
        char *end = NULL;

        cp_pc_win_start = (int64_t)strtoll(window, &end, 0);
        if (end && *end == ':') {
            cp_pc_win_end = (int64_t)strtoll(end + 1, NULL, 0);
        }
    }
    if (probe && *probe) {
        char *dup = g_strdup(probe), *save = NULL, *tok;

        for (tok = strtok_r(dup, ";", &save); tok && cp_pc_probe_n < 16;
             tok = strtok_r(NULL, ";", &save)) {
            cp_pc_probe_addr[cp_pc_probe_n++] = (uint32_t)strtoul(tok, NULL, 0);
        }
        g_free(dup);
    }
    cp_pc_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_pc_sample_cb, NULL);
    timer_mod(cp_pc_timer, CP_PC_SAMPLE_PERIOD_NS);
}

static void cp_ospi_flash_load(SonyA6700CpState *s)
{
    gchar *data = NULL;
    gsize len = 0;
    GError *err = NULL;

    if (!s->ospi_flash_image || !*s->ospi_flash_image) {
        error_report("sony-a6700-cp: cp-ospi-flash needs cp-ospi-flash-image=<path>");
        exit(1);
    }
    if (!g_file_get_contents(s->ospi_flash_image, &data, &len, &err)) {
        error_report("sony-a6700-cp: cannot read %s: %s", s->ospi_flash_image,
                     err->message);
        exit(1);
    }
    cp_ospi_flash_buf = (uint8_t *)data;
    cp_ospi_flash_len = len;
    fprintf(stderr, "a6700-cp: OSPI flash image %zu bytes loaded (%s)\n", len,
            s->ospi_nor ? "E6700002 cp-ospi-nor: STIG and indirect reads serve it"
                        : "E9356; read path not decoded");
}

/*
 * E6700002 cp-ospi-nor=on (default off; needs cp-ospi-model, cp-ospi-flash and the image): the
 * flash behind the controller is the CP's OctalSPI NOR boot flash, read by the Cetus-class mask
 * ROM and by loader_nor.bin. Sources:
 *   [W] DavidBuchanan314/ILCE-7M4-RE 38edb6da (A7IV, same CP family; cetus/include/ospi.h,
 *       cetus/src/ospi.c:201-245): Cadence QSPI/OSPI controller at 0xF1054000; indirect read
 *       +0x60 (bit 0 START; bit 5 named DONE, which upstream only writes, before and after a
 *       transfer, so "write 1 to clear" is the upstream usage [W], never a read of it), start
 *       address +0x68, byte count +0x6C, SRAM fill level +0x2C (bits 15:0 read words), interrupt
 *       status +0x40 (upstream only writes 0xFFFFFFFF there at init), AHB trigger window
 *       0xDFFE0000 (+0x1C holds the low 28 bits) of 64 KiB (OSPI_AHB_SIZE 0x10000), read at its
 *       fixed base by the upstream payload. Flash ID: upstream's unit reports 2C 5B 1A (Micron
 *       Xccela, 512 Mbit); C2 80 3A (Macronix MX25UM51245G) is only the second source upstream
 *       expects in other units (ospi.h:7-11). Both are 64 MiB.
 *   [O] A7IV Cetus ROM 0xFFFF05A4..0xFFFF08C0 (not a6700 evidence; the a6700 CP ROM is [U]): the
 *       ROM writes the NOR byte offset to +0x68 and the length to +0x6C, sets +0x60 bit 0, waits
 *       until +0x2C * 4 covers its chunk, lets the PL330 (DBGINST at +0xD08, 0xFFFF2334) copy the
 *       chunk from the trigger address, and finally waits for +0x60 bit 2 to clear
 *       (0xFFFF08B0..0xFFFF08C0). Bit 2 "in progress" comes from this ROM read, not from upstream.
 *       With its driver-config word [0xFE010030 + 0x14] non-zero the ROM skips the fill wait and
 *       copies chunks of 0x20000 bytes (mov w10, #0x20000 at 0xFFFF076C).
 * Model (low-bar hardware model, no timing): the start copies nothing; every read of the trigger
 * window pops the next bytes of the transfer from the image, so the SRAM FIFO always reports the
 * whole remaining transfer [A]. The last byte sets +0x60 bit 5 and +0x40 bit 2: both completion
 * bits are non-upstream assumptions [A] (bit 5 reuses upstream's DONE name; +0x40 bit 2 is the
 * Cadence indirect-read-complete convention, upstream never reads +0x40). STIG: RDSR (status 0
 * plus WEL), RDID (C2 80 3A, see CP_OSPI_FLASH_ID_LO: [A] from E9356, not upstream's unit), WREN/WRDI and
 * the read opcodes 03/0B/0C/13/EC/EE (bytes from the image at +0x94). Anything else, a write
 * through the window, a window read with no transfer pending, a read past the image and a trigger
 * address other than the [W] window refuse (OSPI-REFUSE, exit 2). Each STIG command and transfer
 * start is logged with the chip select field CFG[13:10] (the cpapp-side device on the same
 * controller, E9428, is a different slave whose select is [U]).
 *
 * Window size: 128 KiB, deliberately not upstream's 64 KiB [W] (E6700005 decision, [A]). The
 * model pops bytes in order whatever the offset, so the size only bounds which addresses are
 * accepted; [I] the A7IV ROM's 0x20000-byte chunk path above would address up to 128 KiB past the
 * trigger base if the PL330 source increments, and the E6700002 ROM runs were made with 128 KiB.
 * 0xDFFE0000 + 0x20000 ends exactly at 0xE0000000. Whether the a6700 controller decodes 64 or
 * 128 KiB there is [U].
 */
#define CP_OSPI_AHB_BASE 0xDFFE0000ULL  /* [W] */
#define CP_OSPI_AHB_SIZE 0x00020000ULL  /* [A] 128 KiB, upstream 64 KiB [W]; see above */

static struct {
    uint32_t pos;    /* next image offset of the indirect transfer */
    uint32_t left;   /* bytes still to pop */
    uint32_t indrd;  /* +0x60 bits kept by the model: bit 5 done */
    uint32_t irq;    /* +0x40 */
    uint32_t sr;     /* flash status register: bit 1 WEL */
    uint32_t logged;
} cp_ospi_nor;

static void cp_ospi_nor_refuse(const char *why, hwaddr pa, uint64_t val)
{
    fprintf(stderr, "a6700-cp: OSPI-REFUSE nor %s (E6700002)\n", why);
    cp_mmio.stop = true;
    cp_refuse_name = "ospi-refuse";
    cp_unmapped(pa, 4, "write", val);  /* exits with status 2 */
}

static unsigned cp_ospi_nor_cs(void)
{
    return (cp_ospi_config >> 10) & 0xF;
}

/*
 * E6700003 (stream SPI) flash register commands of loader_nor's Init OSPI-NOR, Macronix path
 * (decode: spi0_handshake.md section 8 in the stream notes; part per the RDID the model answers,
 * C2 80 3A, MX25UM51245G [W upstream payload flash table]; register semantics per the MX25UM51245G
 * datasheet [A: the datasheet is not an a6700 observation]). Part of cp-ospi-nor (opt-in), own
 * snapshot blob registered only with it:
 *   0x15 RDCR   read the configuration register (1S: no address) [O 0xFE04EA70]; [A] reset 0x07
 *               (ODS[2:0] = 111, datasheet default).
 *   0x01 WRSR   write SR (byte 0, bits 7:2 kept, WIP/WEL are status) and CR (byte 1) [O 0xFE04EADC,
 *               2 data bytes {SR | 2, (CR & ~7) | 7}]; needs WEL, clears WEL; completes at once
 *               (WIP never set: no timing model).
 *   0x72 WRCR2  4 address bytes, 1 data byte (1S) or 2 equal bytes (DTR) [O 0xFE04F214]; needs WEL,
 *               clears WEL. CR2 address 0x00000000 bits 1:0 = bus mode (0 SPI, 1 STR OPI, 2 DTR
 *               OPI), 0x00000300 bits 2:0 = dummy-cycle code [A datasheet]; any other CR2 address
 *               refuses.
 *   In OPI mode (CR2 mode != 0) every STIG command must come with the controller's dual-byte opcode
 *   enabled (CFG bit 30) and the STIG extension byte (+0xE0 bits 7:0) equal to the inverted opcode
 *   [O loader op 0xB 0xFE04D018 programs exactly this; A datasheet 8D-8D-8D command = opcode +
 *   ~opcode]; otherwise the command refuses (the flash would not decode it). [A] A register read in
 *   DTR returns the register byte in every byte read (the loader checks the second byte,
 *   0xFE04F1A8).
 * Each register change is logged. A WRSR/WRCR2 without WEL is logged and has no effect (datasheet).
 */
static struct {
    uint32_t cr;        /* configuration register (ODS) */
    uint32_t cr2_mode;  /* CR2 0x00000000 */
    uint32_t cr2_dc;    /* CR2 0x00000300 */
} cp_ospi_nor_reg;

static bool cp_ospi_nor_opi_check(uint32_t op, uint64_t val)
{
    uint32_t ext = cp_ospi_words[0xE0 / 4] & 0xFF;

    if (!cp_ospi_nor_reg.cr2_mode) {
        return true;
    }
    if (!(cp_ospi_config & BIT(30)) || ext != (~op & 0xFF)) {
        fprintf(stderr, "a6700-cp: OSPI-NOR flash in OPI mode %u: op 0x%02x sent with CFG bit30=%u "
                "ext 0x%02x (needs dual-byte opcode, ext 0x%02x)\n", cp_ospi_nor_reg.cr2_mode, op,
                (cp_ospi_config >> 30) & 1, ext, ~op & 0xFF);
        cp_ospi_nor_refuse("stig opcode shape in OPI mode", CP_OSPI_BASE + 0x90, val);
        return false;
    }
    return true;
}

static uint64_t cp_ospi_nor_reg_bytes(uint32_t v, unsigned n)
{
    uint64_t data = 0;

    /* [A] DTR register reads: the byte in every position; 1S: byte 0 (then 0) */
    for (unsigned i = 0; i < n; i++) {
        if (i == 0 || cp_ospi_nor_reg.cr2_mode == 2) {
            data |= (uint64_t)(v & 0xFF) << (8 * i);
        }
    }
    return data;
}

static bool cp_ospi_nor_write_reg(uint32_t op, uint32_t cmd, uint32_t addr, uint64_t val)
{
    bool wren = (cmd >> 15) & 1, aen = (cmd >> 19) & 1;
    unsigned wrbytes = ((cmd >> 12) & 7) + 1, abytes = ((cmd >> 16) & 3) + 1;
    uint64_t wd = cp_ospi_words[0xA8 / 4] | ((uint64_t)cp_ospi_words[0xAC / 4] << 32);

    if (op == 0x01) {
        if (!wren || aen || wrbytes > 2) {
            cp_ospi_nor_refuse("WRSR shape", CP_OSPI_BASE + 0x90, val);
            return false;
        }
    } else if (!wren || !aen || abytes != 4 || wrbytes > 2 || (addr != 0 && addr != 0x300)) {
        fprintf(stderr, "a6700-cp: OSPI-NOR WRCR2 addr=0x%x wr=%u aen=%u abytes=%u not modelled\n",
                addr, wren ? wrbytes : 0, aen, abytes);
        cp_ospi_nor_refuse("WRCR2 shape or CR2 address", CP_OSPI_BASE + 0x90, val);
        return false;
    }
    if (!(cp_ospi_nor.sr & 2u)) {
        fprintf(stderr, "a6700-cp: OSPI-NOR op 0x%02x without WEL: ignored (datasheet)\n", op);
        return true;
    }
    if (op == 0x01) {
        cp_ospi_nor.sr = (cp_ospi_nor.sr & 3u) | (wd & 0xFCu);
        if (wrbytes == 2) {
            cp_ospi_nor_reg.cr = (wd >> 8) & 0xFF;
        }
    } else if (addr == 0) {
        cp_ospi_nor_reg.cr2_mode = wd & 3;
    } else {
        cp_ospi_nor_reg.cr2_dc = wd & 7;
    }
    cp_ospi_nor.sr &= ~2u;  /* the write completes and clears WEL */
    fprintf(stderr, "a6700-cp: OSPI-NOR op 0x%02x data 0x%" PRIx64 " -> SR 0x%02x CR 0x%02x CR2 "
            "mode %u dc %u (E6700003)\n", op, wd & MAKE_64BIT_MASK(0, wrbytes * 8),
            cp_ospi_nor.sr, cp_ospi_nor_reg.cr, cp_ospi_nor_reg.cr2_mode, cp_ospi_nor_reg.cr2_dc);
    return true;
}

static void cp_ospi_nor_stig(uint32_t cmd, uint64_t val)
{
    uint32_t op = cmd >> 24;
    bool rden = (cmd >> 23) & 1, aen = (cmd >> 19) & 1;
    unsigned rdbytes = ((cmd >> 20) & 7) + 1;
    uint32_t addr = cp_ospi_words[0x94 / 4];
    uint64_t data = 0;

    cmd &= ~1u;
    if (!cp_ospi_nor_opi_check(op, val)) {
        return;
    }
    switch (op) {
    case 0x05:  /* RDSR */
    case 0x9F:  /* RDID */
        if (!rden) {
            cp_ospi_nor_refuse("stig status/id without read phase", CP_OSPI_BASE + 0x90, val);
            return;
        }
        data = op == 0x05 ? cp_ospi_nor_reg_bytes(cp_ospi_nor.sr, rdbytes) : CP_OSPI_FLASH_ID_LO;
        break;
    case 0x15:  /* RDCR, E6700003 */
        if (!rden) {
            cp_ospi_nor_refuse("RDCR without read phase", CP_OSPI_BASE + 0x90, val);
            return;
        }
        data = cp_ospi_nor_reg_bytes(cp_ospi_nor_reg.cr, rdbytes);
        break;
    case 0x01:  /* WRSR, E6700003 */
    case 0x72:  /* WRCR2, E6700003 */
        if (rden || !cp_ospi_nor_write_reg(op, cmd, addr, val)) {
            if (rden) {
                cp_ospi_nor_refuse("register write with a read phase", CP_OSPI_BASE + 0x90, val);
            }
            return;
        }
        break;
    case 0x06:  /* WREN */
    case 0x04:  /* WRDI */
        cp_ospi_nor.sr = op == 0x06 ? (cp_ospi_nor.sr | 2u) : (cp_ospi_nor.sr & ~2u);
        break;
    case 0x03: case 0x0B: case 0x0C: case 0x13: case 0xEC: case 0xEE:  /* reads */
        if (!rden || !aen || (uint64_t)addr + rdbytes > cp_ospi_flash_len) {
            cp_ospi_nor_refuse("stig read shape or address", CP_OSPI_BASE + 0x90, val);
            return;
        }
        for (unsigned i = 0; i < rdbytes; i++) {
            data |= (uint64_t)cp_ospi_flash_buf[addr + i] << (8 * i);
        }
        break;
    default:
        fprintf(stderr, "a6700-cp: OSPI-NOR stig op=0x%02x cmd=0x%08x addr=0x%x ext=0x%02x "
                "cs=0x%x not modelled\n", op, cmd, addr, cp_ospi_words[0xE0 / 4] & 0xFF,
                cp_ospi_nor_cs());
        cp_ospi_nor_refuse("stig opcode", CP_OSPI_BASE + 0x90, val);
        return;
    }
    if (rden && rdbytes < 8) {
        data &= MAKE_64BIT_MASK(0, rdbytes * 8);
    }
    cp_ospi_cmd = cmd;  /* bit 1 clear: completed */
    cp_ospi_rd_lo = (uint32_t)data;
    cp_ospi_rd_hi = (uint32_t)(data >> 32);
    if (cp_ospi_nor.logged < 256) {
        cp_ospi_nor.logged++;
        fprintf(stderr, "a6700-cp: OSPI-NOR stig op=0x%02x addr=0x%x rd=%u -> 0x%016" PRIx64
                " cs=0x%x\n", op, addr, rden ? rdbytes : 0, data, cp_ospi_nor_cs());
    }
}

static uint32_t cp_ospi_nor_reg_read(hwaddr word)
{
    switch (word) {
    case 0x2C:  /* SRAM fill level: read words in 15:0 [W]; the FIFO holds the rest [A] */
        return MIN((cp_ospi_nor.left + 3) / 4, 0xFFFFu);
    case 0x40:
        return cp_ospi_nor.irq;
    default:    /* 0x60 */
        return (cp_ospi_words[0x60 / 4] & ~(BIT(0) | BIT(2) | BIT(5))) |
               (cp_ospi_nor.left ? BIT(2) : 0) | (cp_ospi_nor.indrd & BIT(5));
    }
}

static void cp_ospi_nor_reg_write(hwaddr word, uint32_t v, uint64_t val)
{
    switch (word) {
    case 0x2C:
        return;  /* fill level is read-only [W] */
    case 0x40:
        cp_ospi_nor.irq &= ~v;  /* write 1 to clear [W] */
        return;
    case 0x1C:
        if (v != (uint32_t)CP_OSPI_AHB_BASE && (v & 0x0FFFFFFFu) != (CP_OSPI_AHB_BASE & 0x0FFFFFFFu)) {
            cp_ospi_nor_refuse("AHB trigger address outside the modelled window",
                               CP_OSPI_BASE + 0x1C, val);
            return;
        }
        cp_ospi_words[0x1C / 4] = v;
        return;
    default:    /* 0x60 */
        if (v & BIT(5)) {
            cp_ospi_nor.indrd &= ~BIT(5);
        }
        if (v & BIT(1)) {  /* cancel */
            cp_ospi_nor.left = 0;
        }
        cp_ospi_words[0x60 / 4] = v & ~(BIT(0) | BIT(1) | BIT(5));
        if (v & BIT(0)) {
            uint32_t addr = cp_ospi_words[0x68 / 4], cnt = cp_ospi_words[0x6C / 4];

            if (cnt == 0 || (uint64_t)addr + cnt > cp_ospi_flash_len) {
                cp_ospi_nor_refuse("indirect read past the image", CP_OSPI_BASE + 0x60, val);
                return;
            }
            cp_ospi_nor.pos = addr;
            cp_ospi_nor.left = cnt;
            cp_ospi_nor.indrd &= ~BIT(5);
            if (cp_ospi_nor.logged < 256) {
                cp_ospi_nor.logged++;
                fprintf(stderr, "a6700-cp: OSPI-NOR indirect read nor=0x%x len=0x%x cs=0x%x\n",
                        addr, cnt, cp_ospi_nor_cs());
            }
        }
        return;
    }
}

static uint64_t cp_ospi_ahb_read(void *opaque, hwaddr off, unsigned size)
{
    uint64_t v = 0;

    if (cp_ospi_nor.left < size) {
        cp_ospi_nor_refuse("trigger-window read with no indirect data pending",
                           CP_OSPI_AHB_BASE + off, 0);
        return 0;
    }
    for (unsigned i = 0; i < size; i++) {
        v |= (uint64_t)cp_ospi_flash_buf[cp_ospi_nor.pos + i] << (8 * i);
    }
    cp_ospi_nor.pos += size;
    cp_ospi_nor.left -= size;
    if (!cp_ospi_nor.left) {
        cp_ospi_nor.indrd |= BIT(5);
        cp_ospi_nor.irq |= BIT(2);
    }
    return v;
}

static MemTxResult cp_ospi_ahb_read_attrs(void *opaque, hwaddr off, uint64_t *data,
                                          unsigned size, MemTxAttrs attrs)
{
    *data = cp_ospi_ahb_read(opaque, off, size);
    return cp_take_refusal();
}

static MemTxResult cp_ospi_ahb_write_attrs(void *opaque, hwaddr off, uint64_t val,
                                           unsigned size, MemTxAttrs attrs)
{
    cp_ospi_nor_refuse("indirect write (trigger window) not modelled", CP_OSPI_AHB_BASE + off, val);
    return cp_take_refusal();
}

static const MemoryRegionOps cp_ospi_ahb_ops = {
    .read_with_attrs = cp_ospi_ahb_read_attrs,
    .write_with_attrs = cp_ospi_ahb_write_attrs,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 8 },
};

/*
 * E6700002 cp-bootrom=<path> (default ""; needs cp-loader-exec=on): the 48 KiB CP mask ROM at
 * 0xFFFF0000, and every core resets there instead of at the loader entry. [W] The A7IV CP ROM
 * (Cetus, CXD90058, DavidBuchanan314/ILCE-7M4-RE 38edb6da) parks the secondaries on the same
 * 0xFE005000 mailbox that loader_spi/loader_nor drive (byte +0x1C+cpu, word +0xC+4*cpu) [O]; that
 * this ROM is the a6700 CP's ROM is [I] (same mailbox, same EXBL stage, byte-identical DGU and PCIe
 * PHY images). The ROM image is an input, never in the repository.
 */
#define CP_BOOTROM_BASE 0xFFFF0000ULL
#define CP_BOOTROM_SIZE 0xC000

static bool cp_bootrom_on(SonyA6700CpState *s)
{
    return s->bootrom && *s->bootrom;
}

static void cp_bootrom_map(SonyA6700CpState *s, MemoryRegion *sysmem)
{
    gchar *data = NULL;
    gsize len = 0;
    GError *err = NULL;
    MemoryRegion *rom = g_new0(MemoryRegion, 1);
    g_autofree gchar *sum = NULL;

    if (!g_file_get_contents(s->bootrom, &data, &len, &err)) {
        error_report("sony-a6700-cp: cannot read cp-bootrom %s: %s", s->bootrom, err->message);
        exit(1);
    }
    if (len != CP_BOOTROM_SIZE) {
        error_report("sony-a6700-cp: cp-bootrom is %zu bytes, expected 0x%x", (size_t)len,
                     CP_BOOTROM_SIZE);
        exit(1);
    }
    sum = a6700_sha256_hex((const guchar *)data, len);
    memory_region_init_rom(rom, NULL, "cp.bootrom", CP_BOOTROM_SIZE, &error_fatal);
    memcpy(memory_region_get_ram_ptr(rom), data, len);
    memory_region_add_subregion(sysmem, CP_BOOTROM_BASE, rom);
    g_free(data);
    fprintf(stderr, "a6700-cp: cp-bootrom 0x%x bytes at 0x%llx sha256 %s; cores reset there "
            "(E6700002)\n", CP_BOOTROM_SIZE, (unsigned long long)CP_BOOTROM_BASE, sum);
}

/*
 * [A] (E9353) polled status words with no decoded producer: +0x90 bit 1 (command in
 * progress, waited for clear at 0x161DCA) and +0xBC bit 15 (PHY ready, waited for set at
 * 0x15FCDC). The catch-all read returns 0, which the clear-wait takes as "complete" and the
 * set-wait would spin on, so an undecoded read of these words refuses: the run ends (exit 2)
 * instead of answering. Other undecoded offsets keep the catch-all path.
 */
static bool cp_ospi_polled_status(hwaddr word)
{
    return word == 0x90 || word == 0xBC;
}

static uint64_t cp_ospi_refuse_read(hwaddr off, unsigned size)
{
    if (cp_mmio.trace) {
        cp_trace_access(CP_OSPI_BASE + off, size, false, 0);
    }
    fprintf(stderr, "a6700-cp: OSPI-REFUSE read +0x%x (polled status, no producer "
            "decoded; E9353)\n", (unsigned)off);
    cp_mmio.stop = true;
    cp_refuse_name = "ospi-refuse";
    cp_unmapped(CP_OSPI_BASE + off, size, "read", 0);  /* exits with status 2 */
    return 0;
}

static uint64_t cp_ospi_read(void *opaque, hwaddr off, unsigned size)
{
    hwaddr word = off & ~3ULL;
    uint32_t v;
    uint64_t ret;

    if (word == 0) {
        v = cp_ospi_config | CP_OSPI_CONFIG_IDLE;
    } else if (cp_ospi_stig_on && word == 0x90) {
        v = cp_ospi_cmd & ~2u;  /* completed: bit 1 (in progress) clear */
    } else if (cp_ospi_stig_on && word == 0xA0) {
        v = cp_ospi_rd_lo;
    } else if (cp_ospi_stig_on && word == 0xA4) {
        v = cp_ospi_rd_hi;
    } else if (cp_ospi_stig_on && word == 0xBC) {
        v = (cp_ospi_words[0xB4 / 4] & BIT(30)) ? 0x8000 : 0;  /* PHY ready [A] */
    } else if (cp_ospi_nor_on && (word == 0x2C || word == 0x40 || word == 0x60)) {
        v = cp_ospi_nor_reg_read(word);
    } else if (cp_ospi_stored(word)) {
        v = cp_ospi_words[word / 4];
    } else if (cp_ospi_polled_status(word)) {
        return cp_ospi_refuse_read(off, size);
    } else {
        return cp_unmapped_read(opaque, CP_OSPI_BASE + off, size);
    }
    ret = (v >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
    if (cp_mmio.trace) {
        cp_trace_access(CP_OSPI_BASE + off, size, false, ret);
    }
    return ret;
}

static void cp_ospi_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    hwaddr word = off & ~3ULL;
    unsigned shift = (off & 3) * 8;
    uint32_t mask = (uint32_t)(MAKE_64BIT_MASK(0, size * 8) << shift);
    uint32_t v;

    if (word == 0) {
        v = (cp_ospi_config & ~mask) | (((uint32_t)val << shift) & mask);
        cp_ospi_config = v & ~CP_OSPI_CONFIG_IDLE;
    } else if (cp_ospi_stig_on && word == 0x90) {
        v = (cp_ospi_cmd & ~mask) | (((uint32_t)val << shift) & mask);
        if (v & 1) {
            cp_ospi_flash_start(v, val);  /* start trigger: executes at the write */
        } else {
            cp_ospi_cmd = v;  /* argument stage, no start */
        }
    } else if (cp_ospi_stig_on && (word == 0xA0 || word == 0xA4 || word == 0xBC)) {
        /* plan AI: result words are filled by the slave and the PHY status is read-only: writes ignored */
    } else if (cp_ospi_nor_on &&
               (word == 0x1C || word == 0x2C || word == 0x40 || word == 0x60)) {
        uint32_t old = word == 0x60 ? cp_ospi_words[0x60 / 4] : (word == 0x1C ? cp_ospi_words[0x1C / 4] : 0);

        v = (old & ~mask) | (((uint32_t)val << shift) & mask);
        cp_ospi_nor_reg_write(word, v, val);
    } else if (cp_ospi_stored(word)) {
        v = (cp_ospi_words[word / 4] & ~mask) | (((uint32_t)val << shift) & mask);
        cp_ospi_words[word / 4] = v;
    } else {
        cp_unmapped_write(opaque, CP_OSPI_BASE + off, val, size);
        return;
    }
    if (cp_mmio.trace) {
        cp_trace_access(CP_OSPI_BASE + off, size, true, val);
    }
}

static MemTxResult cp_ospi_read_attrs(void *opaque, hwaddr off, uint64_t *data,
                                      unsigned size, MemTxAttrs attrs)
{
    *data = cp_ospi_read(opaque, off, size);
    return cp_take_refusal();  /* exact stop on an OSPI-REFUSE or catch-all refusal */
}

static MemTxResult cp_ospi_write_attrs(void *opaque, hwaddr off, uint64_t val,
                                       unsigned size, MemTxAttrs attrs)
{
    cp_ospi_write(opaque, off, val, size);
    return cp_take_refusal();
}

static const MemoryRegionOps cp_ospi_ops = {
    .read_with_attrs = cp_ospi_read_attrs,
    .write_with_attrs = cp_ospi_write_attrs,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/*
 * [A] Minimal plain register file, duplicated from the main machine's
 * a6700_create_regs (same address/size/layout; same IP block on the CP LSI is
 * assumed, not proven). Reads return what was written; the only readiness side
 * effect is the SCU PLL lock bit (see cp_regs_read), so any other poll on a
 * hardware-set status bit would spin. setclr: 16-byte groups of
 * {DATA +0x0, SET +0x4, CLR +0x8}.
 */
typedef struct CpRegs {
    MemoryRegion mr;
    uint32_t *r;
    hwaddr base;
    bool setclr;
} CpRegs;

/* cp-isp PRC job end (see cp_isp_live); file scope: the snapshot blob layout stays. */
static qemu_irq cp_prc_irq;
static CpRegs *cp_prc_page;             /* the page while a started job has not ended or been stopped */

/*
 * The IDT's detection jobs of a still (part of cp-camcore-events), page 0xF3590000.  [O] banks 0x200 and 0x300 have
 * status +4 (write 1 to clear), enable +8 (the job writes 0xFF) and INTIDs 0x6E and 0x6F (stubs 0x798974 and
 * 0x79898C).  [O] the still job enables both banks, then writes 2 (0x85012A) and 4 (0x8502FC) to +0x00C, and waits
 * for the two done bits together (0x2F66A4, 10 s in the capture sequence); the live view writes the same commands
 * with the banks disabled and polls.  [I] command bit 1 starts bank 0x200, bit 2 bank 0x300.  A job ends 5 ms
 * later [A]; [I] the status latches only for an enabled bank.  [U] the result format: nothing is written (no object
 * detected).
 */
#define CP_IDT_BASE         0xF3590000ULL
#define CP_IDT_CMD          0x00C
#define CP_IDT_BANK(n)      (0x200 + (n) * 0x100)   /* n = 0, 1 */
#define CP_IDT_STAT         4
#define CP_IDT_ENABLE       8
#define CP_IDT_INTID        0x6E
static qemu_irq cp_idt_irq[2];
static QEMUTimer *cp_idt_timer;
static CpRegs *cp_idt_page;
static uint32_t cp_idt_running;         /* bit n: bank CP_IDT_BANK(n) */

static void cp_idt_lines(CpRegs *s, unsigned n)
{
    qemu_set_irq(cp_idt_irq[n], (s->r[(CP_IDT_BANK(n) + CP_IDT_STAT) >> 2] &
                                 s->r[(CP_IDT_BANK(n) + CP_IDT_ENABLE) >> 2]) != 0);
}

static void cp_idt_end(void *opaque)
{
    for (unsigned n = 0; n < 2; n++) {
        if (cp_idt_running & (1u << n)) {
            cp_idt_page->r[(CP_IDT_BANK(n) + CP_IDT_STAT) >> 2] |= 1;
            cp_idt_lines(cp_idt_page, n);
        }
    }
    cp_idt_running = 0;
}

#define CP_OPD_START        0x310

static void cp_opd_job(void);           /* cp-opd: with the sensor scene, below */

static bool cp_idt_write(CpRegs *s, hwaddr word, uint32_t v)
{
    if (!cp_idt_timer || s->base != CP_IDT_BASE) {
        return false;
    }
    if (word == CP_OPD_START && (v & 1)) {
        cp_opd_job();
    }
    for (unsigned n = 0; n < 2; n++) {
        hwaddr bank = CP_IDT_BANK(n);

        if (word == bank + CP_IDT_STAT || word == bank + CP_IDT_ENABLE) {
            s->r[word >> 2] = word == bank + CP_IDT_STAT ? s->r[word >> 2] & ~v : v;
            cp_idt_lines(s, n);
            return true;
        }
        if (word == CP_IDT_CMD && (v & (2u << n)) && s->r[(bank + CP_IDT_ENABLE) >> 2]) {
            cp_idt_page = s;
            cp_idt_running |= 1u << n;
            timer_mod(cp_idt_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 5 * SCALE_MS);
        }
    }
    return false;
}

/*
 * The DCVP job of a still (part of cp-camcore-events), the first stage of PREPAREDEV (Stage_PrepareDeconv): unit
 * page 0xF54C0000, AIC port page 0xF54C1000 (read port +0x200, write port +0x280).  [O] the job writes 1 to the
 * unit's +0x00C and waits 3 s; the handler 0x7945C0 (INTID 0x93) takes bit 0 of the write port's status nibble
 * (+0x1000, bits 7:4, write 1 to clear; enable +0x1010) as success.  The job ends 5 ms later [A] and its ports drop
 * GO, or the next picture's job finds the write port busy.  [A] the output (a
 * deconvolution table) is not written; the development here does not read it.
 */
#define CP_DCVP_BASE        0xF54C0000ULL
#define CP_DCVP_START       0x000C
#define CP_DCVP_PORT_STAT   0x1000
#define CP_DCVP_PORT_EN     0x1010
#define CP_DCVP_DONE        0x10
#define CP_DCVP_INTID       0x93
static qemu_irq cp_dcvp_irq;
static QEMUTimer *cp_dcvp_timer;
static CpRegs *cp_dcvp_page;

static void cp_dcvp_lines(CpRegs *s)
{
    qemu_set_irq(cp_dcvp_irq, (s->r[CP_DCVP_PORT_STAT >> 2] & s->r[CP_DCVP_PORT_EN >> 2]) != 0);
}

static void cp_dev_ports_idle(hwaddr page);

static void cp_dcvp_end(void *opaque)
{
    cp_dev_ports_idle(CP_DCVP_BASE + 0x1000);
    cp_dcvp_page->r[CP_DCVP_PORT_STAT >> 2] |= CP_DCVP_DONE;
    cp_dcvp_lines(cp_dcvp_page);
}

static bool cp_dcvp_write(CpRegs *s, hwaddr word, uint32_t v)
{
    if (!cp_dcvp_timer || s->base != CP_DCVP_BASE) {
        return false;
    }
    if (word == CP_DCVP_PORT_STAT || word == CP_DCVP_PORT_EN) {
        s->r[word >> 2] = word == CP_DCVP_PORT_STAT ? s->r[word >> 2] & ~v : v;
        cp_dcvp_lines(s);
        return true;
    }
    if (word == CP_DCVP_START && (v & 1) && (s->r[CP_DCVP_PORT_EN >> 2] & CP_DCVP_DONE)) {
        cp_dcvp_page = s;
        timer_mod(cp_dcvp_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 5 * SCALE_MS);
    }
    return false;
}

/*
 * The ends of the development units of a still (part of cp-camcore-events): core n at 0xF4n00000.  SPC (+0x10000):
 * [O] +0x20 := 1 starts, the handler 0xAC88D2 reads status +0x10 and writes it back to +0x14, INTID 0x49 + 8n; bits
 * 0x00110010 call the job's callback, bit 20 as an error.  [I] bit 4 is the good end.  MBL (+0x20000): [O] +0x100 :=
 * 1 starts, status +0x20C, cleared through +0x210, bit 11 calls the callback, INTID 0x48 + 8n.  A job ends 5 ms
 * later [A].  VFX (+0x0000): [O] INTID 0x4A + 8n (handler 0xB9716C) reads no interrupt status; it wants bit 0 of the
 * done ports' nibbles in the write-1-to-clear port status +0x000 (nibbles 3..6, b448ac).  [I] the last stage enable +0x6100 := 1
 * starts a still; the movie transfer (ddl_VfxSimpleTransferStartMulti, 0xB95E16) writes +0x6104 := 1 instead, and its
 * next start is refused while a port keeps GO.  [A] only the still writes an output here.
 */
#define CP_DEV_BASE         0xF4000000ULL
#define CP_DEV_END          0xF4400000ULL
#define CP_DEV_MAIN_W   6192            /* the developed pictures, see cp_develop() */
#define CP_DEV_MAIN_H   4128
static const char *cp_develop(hwaddr port, hwaddr first, unsigned pw, unsigned ph);

static const struct { uint32_t unit, start, stat, ack, done, intid; } cp_dev_unit[] = {
    { 0x10000, 0x020, 0x010, 0x014, BIT(4), 0x49 },     /* SPC */
    { 0x20000, 0x100, 0x20C, 0x210, BIT(11), 0x48 },    /* MBL */
    { 0x00000, 0x6100, 0x000, 0x000, 0x01111000, 0x4a },/* VFX: [I] the last stage starts it; port status */
};
static qemu_irq cp_dev_irq[ARRAY_SIZE(cp_dev_unit)][4];
static uint32_t *cp_dev_stat[ARRAY_SIZE(cp_dev_unit)][4];  /* the status word of a unit that has started */
static QEMUTimer *cp_dev_timer;
static GICState *cp_dev_gic;
static uint32_t cp_dev_running;                             /* bit kind * 4 + core */
static uint32_t cp_dev_still;                               /* cores whose VFX job is a still */

/* The job of a unit is over: its DMA ports drop GO, or the next channel start is refused. */
static void cp_dev_ports_idle(hwaddr page)
{
    for (unsigned off = 0x200; off <= 0x500; off += 0x80) {
        uint32_t v = address_space_ldl_le(&address_space_memory, page + off, MEMTXATTRS_UNSPECIFIED, NULL);

        if (v & 1) {
            address_space_stl_le(&address_space_memory, page + off, v & ~1u, MEMTXATTRS_UNSPECIFIED, NULL);
        }
    }
}

static void cp_dev_end(void *opaque)
{
    for (unsigned k = 0; k < ARRAY_SIZE(cp_dev_unit); k++) {
        for (unsigned n = 0; n < 4; n++) {
            if (cp_dev_running & (1u << (k * 4 + n))) {
                hwaddr unit = CP_DEV_BASE + n * 0x100000ULL + cp_dev_unit[k].unit;

                if (cp_dev_unit[k].unit == 0 && (cp_dev_still & (1u << n))) {
                    const char *why = cp_develop(unit + 0x380, CP_DEV_BASE + 0x380, CP_DEV_MAIN_W, CP_DEV_MAIN_H);

                    if (why) {
                        /* no picture, no end: the job stays unfinished and the waiter shows it */
                        static unsigned failed;

                        if (failed++ < 4) {
                            error_printf("a6700-cp: core %u main picture not developed, job left running: %s\n",
                                         n, why);
                        }
                        continue;
                    }
                }
                /* VFX has its ports in its own page, the others in the page behind it */
                cp_dev_ports_idle(unit + (cp_dev_unit[k].unit ? 0x1000 : 0));
                *cp_dev_stat[k][n] |= cp_dev_unit[k].done;
                if (cp_dev_unit[k].stat != cp_dev_unit[k].ack) {
                    qemu_set_irq(cp_dev_irq[k][n], 1);
                } else {
                    /* [A] edge: never programmed in ICFGR, the handler acknowledges no interrupt */
                    cp_dev_gic->irq_state[cp_dev_unit[k].intid + 8 * n].edge_trigger = true;
                    qemu_irq_pulse(cp_dev_irq[k][n]);
                }
            }
        }
    }
    cp_dev_running = 0;
}

static bool cp_dev_write(CpRegs *s, hwaddr word, uint32_t v)
{
    hwaddr a = s->base + word;

    if (!cp_dev_timer || a < CP_DEV_BASE || a >= CP_DEV_END) {
        return false;
    }
    for (unsigned k = 0; k < ARRAY_SIZE(cp_dev_unit); k++) {
        unsigned n = (a >> 20) & 3;
        uint32_t reg = a & 0xFFFFF;

        if (reg == cp_dev_unit[k].unit + cp_dev_unit[k].ack) {
            uint32_t *stat = &s->r[(word - cp_dev_unit[k].ack + cp_dev_unit[k].stat) >> 2];

            *stat &= ~v;
            if (cp_dev_unit[k].stat == cp_dev_unit[k].ack) {
                return true;        /* one write-1-to-clear word: the pulsed unit */
            }
            qemu_set_irq(cp_dev_irq[k][n], *stat != 0);
        } else if ((reg == cp_dev_unit[k].unit + cp_dev_unit[k].start ||
                    (!cp_dev_unit[k].unit && reg == 0x6104)) && (v & 1)) {
            hwaddr start = cp_dev_unit[k].unit + cp_dev_unit[k].start;

            if (!cp_dev_unit[k].unit) {
                cp_dev_still = (cp_dev_still & ~(1u << n)) | (reg == start) << n;
                word -= reg - start;
            }
            cp_dev_stat[k][n] = &s->r[(word - cp_dev_unit[k].start + cp_dev_unit[k].stat) >> 2];
            cp_dev_running |= 1u << (k * 4 + n);
            timer_mod(cp_dev_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 5 * SCALE_MS);
        }
    }
    return false;
}

static bool cp_cdet_write(CpRegs *s, hwaddr word, uint32_t v);

static void cp_prc_lines(CpRegs *s)
{
    if (cp_prc_irq) {
        qemu_set_irq(cp_prc_irq, (s->r[0x004 >> 2] & s->r[0x008 >> 2]) != 0);
    }
}

/* The still frame ended: a started job has had its pixel input. */
static void cp_prc_frame_end(void)
{
    if (cp_prc_page && cp_prc_irq) {
        cp_prc_page->r[0x110 >> 2] = 0;
        cp_prc_page->r[0x004 >> 2] |= BIT(1);
        cp_prc_lines(cp_prc_page);
        cp_prc_page = NULL;
    }
}

/*
 * E9551 cp-mtg-recv-tick=on (opt-in, default off): the MTG "RECV" sync tick, CP INTID 0xFB
 * (251 = GIC input line 219), the source of the SYS_EVENT class-5 tick that both ADF
 * readiness callbacks wait for (E9519, E9550).  Contract derived in E9550 section 6:
 *   [I] source enable = bit 31 of 0xF5410A30 (MTG_REG_SYN_RECV_PERIOD, written by 0xB82856(1)),
 *   [I] period = ((reg & 0x3FFFFF) + 1) clocks, re-read at every tick,
 *   [I] clock = 54 MHz (E9648): the 10-row period table in cpapp-b.bin decodes at 54 MHz to
 *       exactly the named rate family 60/59.94/50/48/47.952/30/29.97/25/24/23.976 Hz and the
 *       HFR rows to 240/200/120/100 PSEUDO (CHG_CLK enum, SP_CHANGE_HFR240); at 27 MHz the top
 *       five rows would be unnamed 15..11.988 Hz and 240P/200P could not be generated at all.
 *       Corroboration: owner ~60 Hz panel, 48 kHz audio at 59.94 Hz ticks (E9647 five-sequence).
 *       Was 27 MHz [A] before E9648,
 *   [I] frame counter 0xF54115BC[23:0] += 1 per tick (read back by the ISR 0x1E396C),
 *   [I] one-shot pulse, no acknowledge register (the ISR writes none),
 *   [A] edge trigger: the firmware never programs ICFGR for INTID 251 (E9550 2.3), the INTNO
 *       table word 6 = 2 reads as "edge", so the model sets the GIC input to edge at run start;
 *       the QEMU GIC default for SPIs is level, where a 1 ms pulse would be taken twice.
 * The 0xF5410000/0xF5411000 pages stay plain storage (cp-pipe); only the 0xF5410A30 write is
 * observed (a hook in cp_regs_write) and the counter word is incremented.  No other register,
 * status bit or reply is created.  With the option off nothing here exists: the model pointer is
 * NULL, the write hook is one pointer test, no timer, no vmstate section.
 * Start rules: a guest write with bit 31 set starts the tick (first tick one period later);
 * clearing bit 31 stops it.  When the VM starts running with bit 31 already set (a pair rung
 * that was saved without this model, such as e9518-e28500) or with no pending tick timer, the
 * timer is re-derived from the register: first tick one period after the resume instant.  The
 * timer state is a snapshot blob ("cp-mtg-recv") that exists only with the option on, so
 * every rung saved without it still loads, and a rung saved with it keeps the phase.
 * cp-mtg-recv-period-ns (default 0 = off) is a PROBE stand-in [A]: a fixed period used from the
 * first run instant even when the guest never writes the enable; it is a labelled assumption,
 * not a device model, and any result obtained with it must be reported as such.
 */
#define CP_MTG_PIPE_BASE        0xF5410000ULL
#define CP_MTG_PERIOD_OFF       0xA30       /* MTG_REG_SYN_RECV_PERIOD [I] */
#define CP_MTG_COUNT_OFF        0x15BC      /* channel-7 frame counter [I] */
#define CP_MTG_INTID            251
#define CP_MTG_SPI              (CP_MTG_INTID - 32)
#define CP_MTG_CLK_HZ           54000000ULL /* [I] E9648: was 27 MHz [A]; period-table
                                             * names, owner ~60 Hz panel, 48 kHz audio at
                                             * 59.94 Hz ticks (e9647 note) */
#define CP_MTG_HOLD_NS          1000000LL   /* [A] pulse width, bell precedent */

static void cp_vphs_recv_event(int64_t now);

typedef struct CpMtgRecv {
    uint32_t *pipe_r;           /* cp-pipe storage words (keep) */
    qemu_irq irq;               /* GIC input line 219 (keep) */
    GICState *gic;              /* the CP GIC, for the edge flag of INTID 251 (keep) */
    QEMUTimer *tick_timer;      /* (keep) */
    QEMUTimer *lower_timer;     /* (keep) */
    uint32_t probe_period_ns;   /* PROBE [A], 0 = derive from the register */
    uint32_t ticks;
    uint32_t last_period_ns;
    int64_t next_ns;            /* absolute deadline of the armed tick */
} CpMtgRecv;

static CpMtgRecv *cp_mtg;

static uint32_t cp_mtg_period_ns(const CpMtgRecv *m)
{
    uint32_t reg;
    uint64_t clocks;

    if (m->probe_period_ns) {
        return m->probe_period_ns;
    }
    reg = m->pipe_r[CP_MTG_PERIOD_OFF >> 2];
    clocks = (uint64_t)(reg & 0x3FFFFF) + 1;
    return muldiv64(clocks, NANOSECONDS_PER_SECOND, CP_MTG_CLK_HZ);
}

static bool cp_mtg_enabled(const CpMtgRecv *m)
{
    return m->probe_period_ns || (m->pipe_r[CP_MTG_PERIOD_OFF >> 2] & BIT(31));
}

/* Read-only view of the GIC state of INTID 251 (log only). */
static void cp_mtg_gic_view(const CpMtgRecv *m, char *buf, size_t n)
{
    const GICState *g = m->gic;
    const gic_irq_state *st = &g->irq_state[CP_MTG_INTID];

    snprintf(buf, n, "gic enabled=0x%x target=0x%x prio=0x%x pending=0x%x active=0x%x "
             "level=0x%x edge=%d distctl=0x%x", st->enabled, g->irq_target[CP_MTG_INTID],
             g->priority2[CP_MTG_INTID - 32], st->pending, st->active, st->level,
             st->edge_trigger, g->ctlr);
}

static void cp_mtg_lower(void *opaque)
{
    CpMtgRecv *m = opaque;

    qemu_set_irq(m->irq, 0);
}

static void cp_mtg_arm(CpMtgRecv *m, int64_t now)
{
    m->last_period_ns = cp_mtg_period_ns(m);
    m->next_ns = now + m->last_period_ns;
    timer_mod(m->tick_timer, m->next_ns);
}

static void cp_mtg_tick(void *opaque)
{
    CpMtgRecv *m = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t *cnt = &m->pipe_r[CP_MTG_COUNT_OFF >> 2];
    int64_t hold = MIN(CP_MTG_HOLD_NS, (int64_t)cp_mtg_period_ns(m) / 2);

    if (!cp_mtg_enabled(m)) {
        return;                 /* disabled between arm and expiry: no tick, no re-arm */
    }
    *cnt = (*cnt & 0xFF000000u) | ((*cnt + 1) & 0x00FFFFFFu);
    m->ticks++;
    cp_vphs_recv_event(now);
    qemu_set_irq(m->irq, 1);
    timer_mod(m->lower_timer, now + hold);
    if (m->ticks <= 8 || m->ticks % 100 == 0) {
        char gv[160];

        cp_mtg_gic_view(m, gv, sizeof(gv));
        error_printf("a6700-cp-mtg-recv: tick %u at %" PRId64 " ns, period %u ns "
                     "(reg 0x%08x%s), counter 0x%06x -> INTID %d (GIC input line %d); %s\n",
                     m->ticks, now, m->last_period_ns,
                     m->pipe_r[CP_MTG_PERIOD_OFF >> 2],
                     m->probe_period_ns ? ", PROBE period [A]" : "",
                     *cnt & 0xFFFFFFu, CP_MTG_INTID, CP_MTG_SPI, gv);
    }
    m->last_period_ns = cp_mtg_period_ns(m);   /* re-read at every tick */
    m->next_ns += m->last_period_ns;
    if (m->next_ns <= now) {
        m->next_ns = now + m->last_period_ns;
    }
    timer_mod(m->tick_timer, m->next_ns);
}

/* Called from cp_regs_write after the store; only the cp-pipe period word matters. */
static void cp_mtg_written(const CpRegs *r, hwaddr word)
{
    CpMtgRecv *m = cp_mtg;

    if (!m || r->base != CP_MTG_PIPE_BASE || word != CP_MTG_PERIOD_OFF || m->probe_period_ns) {
        return;
    }
    if (cp_mtg_enabled(m)) {
        if (!timer_pending(m->tick_timer)) {
            cp_mtg_arm(m, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
            error_printf("a6700-cp-mtg-recv: guest set bit 31 of 0xF5410A30 (reg 0x%08x): "
                         "tick every %u ns from %" PRId64 " ns\n",
                         m->pipe_r[CP_MTG_PERIOD_OFF >> 2], m->last_period_ns, m->next_ns);
        }
    } else if (timer_pending(m->tick_timer)) {
        timer_del(m->tick_timer);
        timer_del(m->lower_timer);
        qemu_set_irq(m->irq, 0);
        error_printf("a6700-cp-mtg-recv: guest cleared bit 31 of 0xF5410A30: tick stopped\n");
    }
}

/*
 * Run start (cold, rung load or resume): GIC input to edge, timer re-derived when not pending.
 * The edge flag is set in the GIC state (the distributor MMIO needs current_cpu, which is NULL in
 * this main-loop handler: the first attempt of E9551 crashed there); the GIC vmstate carries it.
 */
static void cp_mtg_vm_state(void *opaque, bool running, RunState state)
{
    CpMtgRecv *m = opaque;
    char gv[160];

    if (!running) {
        return;
    }
    if (!m->gic->irq_state[CP_MTG_INTID].edge_trigger) {
        m->gic->irq_state[CP_MTG_INTID].edge_trigger = true;
        error_printf("a6700-cp-mtg-recv: [A] GIC INTID %d set to edge trigger (the firmware "
                     "never programs ICFGR for it; QEMU default is level): %s\n", CP_MTG_INTID,
                     m->gic->irq_state[CP_MTG_INTID].edge_trigger ? "edge" : "NOT SET");
    }
    if (!timer_pending(m->tick_timer) && cp_mtg_enabled(m)) {
        cp_mtg_arm(m, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        cp_mtg_gic_view(m, gv, sizeof(gv));
        error_printf("a6700-cp-mtg-recv: run start, %s: tick every %u ns from %" PRId64
                     " ns (reg 0x%08x); %s\n",
                     m->probe_period_ns ? "PROBE period [A], enable not required"
                                        : "enable (bit 31) found set, period from the register",
                     m->last_period_ns, m->next_ns, m->pipe_r[CP_MTG_PERIOD_OFF >> 2], gv);
    }
}

static void cp_mtg_recv_create(CpRegs *pipe, DeviceState *gic, uint32_t probe_period_ns)
{
    CpMtgRecv *m = g_new0(CpMtgRecv, 1);
    A6700SnapBlob *b;

    m->pipe_r = pipe->r;
    m->irq = qdev_get_gpio_in(gic, CP_MTG_SPI);
    m->gic = ARM_GIC_COMMON(gic);
    m->probe_period_ns = probe_period_ns;
    m->tick_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_mtg_tick, m);
    m->lower_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_mtg_lower, m);
    b = a6700_snap_register("cp-mtg-recv", 0, m, sizeof(*m));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpMtgRecv, pipe_r));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpMtgRecv, irq));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpMtgRecv, gic));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpMtgRecv, tick_timer));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpMtgRecv, lower_timer));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpMtgRecv, probe_period_ns));
    a6700_snap_timer(b, m->tick_timer);
    a6700_snap_timer(b, m->lower_timer);
    cp_mtg = m;
    qemu_add_vm_change_state_handler(cp_mtg_vm_state, m);
    error_printf("sony-a6700-cp: cp-mtg-recv-tick=on (E9551): MTG RECV tick -> INTID %d (GIC "
                 "input line %d), period from 0xF5410A30 (54 MHz [I], E9648), counter "
                 "0xF54115BC%s\n",
                 CP_MTG_INTID, CP_MTG_SPI,
                 probe_period_ns ? "; PROBE fixed period (assumption [A], not a device model)"
                                 : "");
}

/*
 * cp-audio frame counter, 0xF48ABE00 (cp-audio): [O] init 0xB4E51E: +04 = 0, +00 = 1, +04 = 1, +00 = 0; the audio
 * service reads +14 once per tick (0xB53A10) and wants 0x320 once, then 0x321 four times (0xB527B0, 0x51464C), i.e.
 * the samples of 800.8 per field at 48 kHz, 59.94 Hz [O table 0x511DD0].  Model: +00 bit 0 zeroes the count, +04
 * bit 0 lets it run; the count is the number of MTG RECV ticks (cp-mtg-recv-tick, frame counter 0xF54115BC) since
 * then, times the samples per period, computed on read.  [I] the RECV tick is the one the audio service follows (the
 * SYS_EVENT tick both ADF callbacks wait for); [U] camera V and panel V are not excluded.
 */
#define CP_AFC_BASE         0xF48ABE00ULL
#define CP_AFC_HZ           48000ULL

typedef struct CpAudioFc {
    MemoryRegion mr;
    uint32_t r[8];
    uint32_t base;              /* tick counter when the count started */
    uint32_t held;              /* ticks counted while stopped */
} CpAudioFc;

static uint32_t cp_audio_fc_ticks(const CpAudioFc *s)
{
    return cp_mtg ? (cp_mtg->pipe_r[CP_MTG_COUNT_OFF >> 2] - s->base) & 0xFFFFFF : 0;
}

static uint64_t cp_audio_fc_read(void *opaque, hwaddr offset, unsigned size)
{
    CpAudioFc *s = opaque;
    uint64_t clocks;

    if (offset != 0x14 || !cp_mtg) {
        return s->r[offset / 4];
    }
    clocks = (cp_mtg->pipe_r[CP_MTG_PERIOD_OFF >> 2] & 0x3FFFFF) + 1;
    return (uint32_t)((s->r[1] & 1 ? cp_audio_fc_ticks(s) : s->held) * clocks * CP_AFC_HZ / CP_MTG_CLK_HZ);
}

static void cp_audio_fc_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    CpAudioFc *s = opaque;
    bool was = s->r[1] & 1;

    s->r[offset / 4] = value;
    if (offset == 0x04 && was != (value & 1)) {
        if (was) {
            s->held = cp_audio_fc_ticks(s);
        } else {
            s->base = (cp_mtg ? cp_mtg->pipe_r[CP_MTG_COUNT_OFF >> 2] : 0) - s->held;
        }
    } else if (offset == 0 && (value & 1)) {
        s->held = 0;
        s->base = cp_mtg ? cp_mtg->pipe_r[CP_MTG_COUNT_OFF >> 2] : 0;
    }
}

static const MemoryRegionOps cp_audio_fc_ops = {
    .read = cp_audio_fc_read,
    .write = cp_audio_fc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const VMStateDescription vmstate_cp_audio_fc = {
    .name = "a6700-cp-audio-fc",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(r, CpAudioFc, 8),
        VMSTATE_UINT32(base, CpAudioFc),
        VMSTATE_UINT32(held, CpAudioFc),
        VMSTATE_END_OF_LIST()
    },
};

static void cp_audio_fc_reset(void *opaque)
{
    CpAudioFc *s = opaque;

    memset(s->r, 0, sizeof(s->r));
    s->base = s->held = 0;
}

static void cp_audio_fc_create(MemoryRegion *sysmem, int priority)
{
    CpAudioFc *s = g_new0(CpAudioFc, 1);

    memory_region_init_io(&s->mr, NULL, &cp_audio_fc_ops, s, "cp-audio-fc", sizeof(s->r));
    memory_region_add_subregion_overlap(sysmem, CP_AFC_BASE, &s->mr, priority);
    vmstate_register(NULL, (int)(CP_AFC_BASE >> 4), &vmstate_cp_audio_fc, s);
    qemu_register_reset(cp_audio_fc_reset, s);
}

/*
 * E9598 cp-vph-sync=on (opt-in, default off): the hardware behind the VPH vertical-sync callbacks
 * (analysis/notes/e9598/vph_sync_impl.md).  Contract derived from cpapp-b.bin only:
 *   [O] ISRs 0xBC72AA ("VPH_NTSCV") / 0xBC7370 ("VPH_PALV") read and acknowledge no register; the
 *       firmware never enables GIC INTIDs 0xC6/0xC5 (E9598 cold run: enable mask stays 0 for 10 s)
 *       but registers the same functions as event-router callbacks: 0xBC7572(mode) ->
 *       0x795736(slot 0x12, event 0x58 (NTSC) / 0x59 (PAL) / 0x57, flag 1, callback) [O, gate hit
 *       at icount 173,247,062 of the cold run].  Slot 0x12 = unit 2 (0xF4850000), channel 2, input
 *       event%32 = 24/25/23.
 *   [O] event-router unit (INT_NO_FRC0/1/2 = INTID 0x25/0x27/0x29; unit 2 = 0xF4850000):
 *       channel k: +0x40+4k = selected input (0x270E00), input i: +0x60+4i = 1 (0x270E94), enable
 *       bit k set in +0x10 and cleared in +0x0C (0x7955F0); ISR 0x7958BE reads status +0x04 (bit =
 *       channel), writes the same bits to +0x08 to clear, and calls the channel's callback with
 *       r0 = the word at +0x20+4k (0x2710E0, a latch; 0 here [A]).
 *   [O] one-shot timer (INT_NO_RTG0/1/2 = INTID 0x26/0x28/0x2A; unit 2): channel k (0..9) delay
 *       +0x114+8k, start/mode +0x110+8k (written last, 1 = one-shot; 0 = stop, 0x27126C), status
 *       +0xF4 (bit k), clear +0xFC, init writes +0xF8 = 0x3FF.  The sync ISR arms 0xBC7500 ->
 *       0x7957C4(slot 0x14 = unit 2 channel 0, delay 0x104A/0x1388 + r0, mode 1); 8 steps of
 *       0x104A = 33.36 ms = one 29.97 Hz frame, so the delay unit is 1 us [I].  Superseded by
 *       cp-frc-2mhz (0.5 us, so the 8 steps span one 59.94 Hz frame) [I].
 *   [O] MTG VPH_PNL (cp-pipe +0x9A0): bit 31 on/off (0xB8179C), bits 25:0 period (0xB817FC); the
 *       cold run writes 0x800DBF23 = 900,900 + 1 clocks = exactly one 59.94 Hz frame at 54 MHz
 *       [I, E9648; read as 29.97 Hz at 27 MHz [A] before E9648].
 *   [A] the VPH_PNL generator is the source of the sync event: while bit 31 is set one pulse per
 *       ((reg & 0x3FFFFFF) + 1) clocks of 54 MHz [I, E9648] drives event input 24 (NTSC family) or 25 (PAL,
 *       period within 1 Hz of 25/50 Hz) of unit 2; VPH_LINE (+0x9A8) is only logged.
 *   [A] the pulse sets the status bit of every channel of unit 2 whose input select equals the
 *       event, whose input control word (+0x60+4i) is non-zero and whose enable bit (+0x10) is set;
 *       the unit's line (INTID 0x29) is high while status & enable & ~mask is non-zero, the timer
 *       line (INTID 0x2A) while +0xF4 & +0xF8 is non-zero (level lines; no GIC edge change).
 * Nothing else is created: no status of any other register, no memory content, no reply.  The sync
 * ISR also writes the VPH +0x38 marker, so cp-vph-window=on is required.  Units 0 and 1 and the
 * event inputs other than 24/25 stay plain storage.  State: the register words (snapshot
 * section cp-regs) plus the blob "cp-vph-sync" that exists only with the option on.
 */
#define CP_VPHS_PNL_OFF         0x9A0
#define CP_VPHS_PNLWIN_OFF      0x9A4
#define CP_VPHS_LINE_OFF        0x9A8
#define CP_VPHS_LINEWIN_OFF     0x9AC
#define CP_VPHS_CLK_HZ          54000000ULL /* [I] E9648: was 27 MHz [A]; period-table
                                             * names, owner ~60 Hz panel, 48 kHz audio at
                                             * 59.94 Hz ticks (e9647 note) */
#define CP_FRC2_BASE            0xF4850000ULL
#define CP_FRC2_INTID           0x29        /* INT_NO_FRC2 */
#define CP_RTG2_INTID           0x2A        /* INT_NO_RTG2 */
#define CP_RTG_NCH              10
#define CP_VPHS_IN_NTSC         24
#define CP_VPHS_IN_PAL          25
#define CP_VPHS_IN_RECV         20          /* [O] sys-event 5, event 0x54 */

typedef struct CpVphSync {
    uint32_t *pipe_r;           /* cp-pipe storage words (keep) */
    uint32_t *u2;               /* cp-dev-f485 storage words (keep) */
    qemu_irq irq_frc;           /* GIC input 41 - 32 (keep) */
    qemu_irq irq_rtg;           /* GIC input 42 - 32 (keep) */
    GICState *gic;              /* keep */
    QEMUTimer *tick_timer;      /* MTG pulse (keep) */
    QEMUTimer *rtg_timer;       /* one timer for the earliest of the 10 deadlines (keep) */
    int64_t rtg_deadline[CP_RTG_NCH];
    uint32_t ticks;
    uint32_t rtg_fires;
    uint32_t last_period_ns;
    int64_t next_ns;            /* absolute deadline of the armed pulse */
    uint32_t seen_enabled[3];   /* last logged GIC enable masks: INTID 0x29 / 0x2A / 0xA0 */
} CpVphSync;

static CpVphSync *cp_vphs;
static CpRegs *cp_vph_sync_pending_pipe;

/*
 * E9866 cp-vph-u2-compare (default on, =off keeps the relative delay): the unit-2 one-shot
 * timer value is a COMPARE value on a free-running 1 us counter, not a delay from the write
 * (same contract as cp-camv-sync for unit 0, see the E9767 comment below).
 *   [O] the sync ISR 0xBC72AA passes the event latch (+0x20+4k) to 0xBC7500, which arms
 *       0x7957C4(slot 0x14 = unit 2 channel 0, 0x104A + latch, mode 1); the timer callback
 *       0x54F368 re-arms with its ARGUMENT, the armed value, + 0x104A (4170 us = 33366/8,
 *       E9794): values latch+4170, +8340, +12510 ... (e9860: 4170, 8340, 12510 within one sync).
 *   [I] hence the value is compared with the counter whose reading the event stored in the
 *       latch.  [A] the counter is the unit counter +0xE0, 1 us steps from the model's first
 *       run start (as unit 0); a value already passed waits for the 32-bit wrap.
 * With the option off the latch stays 0 and the value is a delay (the earlier behaviour).
 * The origin lives in the blob "cp-vph-u2-compare", present only with the option on.
 */
typedef struct CpVphU2Cmp {
    int64_t origin_ns;          /* virtual time at which the unit-2 counter read 0 */
    bool origin_set;
    uint32_t latched;           /* events that stored a latch */
    uint32_t started;           /* timer starts computed as compare values */
} CpVphU2Cmp;

static CpVphU2Cmp *cp_vphu2;
static bool cp_vphs_sync_frame;     /* E9866 cp-vph-sync-frame, set at creation */

/*
 * cp-frc-2mhz (default on, =off keeps 1 us steps): the counter +0xE0 and the compare timers of the
 * three event-router units count at 2 MHz.
 *   [O] the handler 0x4DCBAC is named "int_2khz_handler" (string 0x4DCC68) and re-arms itself on
 *       unit 1 (slot 10) at argument + 1000 counts; it reads "now" from unit 0 (0x795800(0)), so
 *       units 0 and 1 share one time base.
 *   [O] real CP RAM: two consecutive runs of its hook 0xAA1AC2 are stamped 492 us apart
 *       (CNTPCT / 2, 0xBD16E0).  0xA8DDA8 drops the Bonobo tick when the interval is above
 *       4 * [0x1955C2B] = 748 us or below 4 * [0x1955C2C] = 200 us.
 *   [I] hence 1000 counts = 500 us.  Unit 2 is given the same rate [A] (one IP block; a timer armed
 *       with a "now" value of another unit must not be in the future by seconds).
 */
static bool cp_frc_2mhz = true;

static int64_t cp_frc_unit_ns(void)
{
    return cp_frc_2mhz ? 500 : 1000;
}

static uint32_t cp_vphu2_counter(int64_t now)
{
    if (!cp_vphu2->origin_set) {
        cp_vphu2->origin_set = true;
        cp_vphu2->origin_ns = now;
    }
    return (uint32_t)((now - cp_vphu2->origin_ns) / cp_frc_unit_ns());
}

static uint32_t cp_vphs_period_ns(const CpVphSync *m)
{
    uint64_t clocks = (uint64_t)(m->pipe_r[CP_VPHS_PNL_OFF >> 2] & 0x3FFFFFF) + 1;

    return muldiv64(clocks, NANOSECONDS_PER_SECOND, CP_VPHS_CLK_HZ);
}

static bool cp_vphs_enabled(const CpVphSync *m)
{
    return m->pipe_r[CP_VPHS_PNL_OFF >> 2] & BIT(31);
}

static uint32_t cp_vphs_input(uint32_t period_ns)
{
    /* frequency in mHz from the period, compared with the 25 Hz / 50 Hz families [A] */
    uint64_t mhz = period_ns ? 1000000000000ULL / period_ns : 0;

    if ((mhz > 24000 && mhz < 26000) || (mhz > 49000 && mhz < 51000)) {
        return CP_VPHS_IN_PAL;
    }
    return CP_VPHS_IN_NTSC;
}

static void cp_vphs_gic_view(const CpVphSync *m, uint32_t intid, char *buf, size_t n)
{
    const GICState *g = m->gic;
    const gic_irq_state *st = &g->irq_state[intid];

    snprintf(buf, n, "gic enabled=0x%x target=0x%x prio=0x%x pending=0x%x active=0x%x "
             "level=0x%x edge=%d distctl=0x%x", st->enabled, g->irq_target[intid],
             g->priority2[intid - 32], st->pending, st->active, st->level,
             st->edge_trigger, g->ctlr);
}

/* Level lines of unit 2 from the register words. */
static void cp_vphs_update_lines(CpVphSync *m)
{
    uint32_t frc = m->u2[0x04 >> 2] & m->u2[0x10 >> 2] & ~m->u2[0x0C >> 2] & 0xFF;
    uint32_t rtg = m->u2[0xF4 >> 2] & m->u2[0xF8 >> 2] & 0x3FF;

    qemu_set_irq(m->irq_frc, frc != 0);
    qemu_set_irq(m->irq_rtg, rtg != 0);
}

static void cp_vphs_note_gic(CpVphSync *m, const char *why, int64_t now)
{
    uint32_t a = m->gic->irq_state[CP_FRC2_INTID].enabled;
    uint32_t b = m->gic->irq_state[CP_RTG2_INTID].enabled;
    uint32_t c = m->gic->irq_state[0xA0].enabled;

    if (a != m->seen_enabled[0] || b != m->seen_enabled[1] || c != m->seen_enabled[2]) {
        m->seen_enabled[0] = a;
        m->seen_enabled[1] = b;
        m->seen_enabled[2] = c;
        error_printf("a6700-cp-vph-sync: GIC enable changed (%s, %" PRId64 " ns): INTID 0x29 "
                     "(FRC2) enabled=0x%x, INTID 0x2A (RTG2) enabled=0x%x, INTID 0xA0 (VPH "
                     "status) enabled=0x%x\n", why, now, a, b, c);
    }
}

/*
 * The shared unit-2 status path of an event input @in (E9598; also used by the E9634 diagnostic
 * pulse): set the status bit of every enabled channel that selects @in, then refresh the level
 * lines.  Returns the channel mask that was set.
 *
 * E9866: a set channel also latches the unit counter (+0x20+4k), whichever input raised it.
 *   [O] VDF_SysEventNotifyIsr 0x1E396C reads that capture register (GetCaptureCounterValue
 *       0x271338) as the display V's time stamp, for VPH_PNL input 15 too; real CP RAM holds it,
 *       and with 0 the live view target V runs away (two counts per displayed frame).
 */
static uint32_t cp_vphs_set_status(CpVphSync *m, uint32_t in, int64_t now)
{
    uint32_t hit = 0;
    int ch;

    for (ch = 0; ch < 8; ch++) {
        if ((m->u2[0x10 >> 2] & BIT(ch)) && m->u2[(0x40 >> 2) + ch] == in &&
            m->u2[(0x60 >> 2) + in] != 0) {
            hit |= BIT(ch);
        }
    }
    m->u2[0x04 >> 2] |= hit;
    if (cp_vphu2) {
        uint32_t cnt = cp_vphu2_counter(now);

        for (ch = 0; ch < 8; ch++) {
            if (hit & BIT(ch)) {
                m->u2[(0x20 >> 2) + ch] = cnt;
            }
        }
        cp_vphu2->latched++;
    }
    cp_vphs_update_lines(m);
    return hit;
}

/*
 * The RECV tick as an event-router input (cp-vph-u2-compare latch, default on).
 *   [O] sys-event 5 (RECV tick) is registered as unit 2 channel 3, event 0x54 = input 20 (router record
 *       0x16E7038, run int-due-1f mmio: +0x40+4*3 = 0x14, input control +0x60+4*20 = 1, enable +0x10 bit 3).
 *   [O] VDF_SysEventNotifyIsr (0x1E396C) stores the capture latch of that channel as the FRC reference of
 *       the class-5 time base (record +0x14, 0x16E71CC), and the frame time converter (0x6EE00E) computes
 *       count = base + (capture FRC + 200 - reference) / 33366.  Real CP RAM holds a 2 MHz FRC value there.
 *   [I] hence the RECV tick latches the 2 MHz counter into channel 3 like every other unit-2 input; without
 *       it the reference is 0 and the frame time stamps (and the dues on the AP) are 2 x counter 7 + 28.
 */
static void cp_vphs_recv_event(int64_t now)
{
    if (cp_vphs && cp_vphu2) {
        cp_vphs_set_status(cp_vphs, CP_VPHS_IN_RECV, now);
    }
}

/* One sync pulse on event input @in of unit 2. */
static void cp_vphs_event(CpVphSync *m, uint32_t in, int64_t now)
{
    uint32_t hit = cp_vphs_set_status(m, in, now);

    if (m->ticks <= 8 || m->ticks % 100 == 0) {
        char gv[160];

        cp_vphs_gic_view(m, CP_FRC2_INTID, gv, sizeof(gv));
        error_printf("a6700-cp-vph-sync: pulse %u at %" PRId64 " ns, period %u ns (MTG reg "
                     "0x%08x) -> unit 2 input %u: channels 0x%x set, status 0x%x enable 0x%x "
                     "mask 0x%x; INTID 0x29 %s\n", m->ticks, now, m->last_period_ns,
                     m->pipe_r[CP_VPHS_PNL_OFF >> 2], in, hit, m->u2[0x04 >> 2],
                     m->u2[0x10 >> 2], m->u2[0x0C >> 2], gv);
    }
}

/*
 * E9644 cp-vph-pnl-frame=on (opt-in, default off until verified): the MTG VPH_PNL frame event as
 * seen by the SYS_EVENT path.  Contract (prism-research notes e9644, derived from cpapp-b.bin):
 *   [O] the MTG VFC block (debug table 0xE75174, "MTG_REG_VFC*"): VFC_CONTROL 0xF5411400, VFC_EN
 *       0xF5411404 (bit k = counter k, 0xB8485C), VFC_RESET 0xF5411408 (0xB84900); counter k at
 *       0xF5411410 + 0x38 * (k & 3) + 0x100 * (k >> 2): +0 SUB, +4 MAIN_L, +8 MAIN_H, +0xC..+0x28
 *       INT0/INT1 compare, +0x2C/+0x30 MAIN_LDVAL.  Reader 0x52CE54(k) returns MAIN_L & 0xFFFFFF.
 *   [O] boot init 0x671C5E enables counters 0, 9, 7, 2 and 3 together (0xB8485C(k, 1)).
 *   [O] SYS_EVENT notify 0x1E396C reads counter 2 for sys-event 0 (table 0xD02AFC) and counter 7
 *       for sys-event 5 (the RECV tick that cp-mtg-recv-tick models as MAIN_L += 1 per tick).
 *   [O] sys-event 0 is unit-2 router input 15 (router record 0x16E7074, E9626).
 *   [I] counter 2 counts VPH_PNL frames: the MTG test 0x1A25E0 case 0x24B samples counter 2 around
 *       the VPH_PNL enable 0xB8179C(1) (case 0x24C pairs counter 3 with VPH_LINE 0xB818B2(1)).
 *   [I] hence one VPH_PNL frame = counter 2 MAIN_L[23:0] += 1 (while VFC_EN bit 2 is set) and one
 *       pulse on unit-2 input 15, at the cp-vph-sync VPH_PNL pulse (period from 0xF54109A0).
 *   [A] order: the counter is advanced before the input pulse (as cp-mtg-recv-tick); SUB, MAIN_H,
 *       the compare and load registers and VFC_RESET stay plain storage (only logged).
 * No other register, status bit or reply.  The blob "cp-vph-pnl-frame" exists only with the
 * option on, so every rung saved without it still loads.
 */
#define CP_VPF_EN_OFF           0x1404      /* MTG_REG_VFC_EN */
#define CP_VPF_CNT_OFF          0x1484      /* MTG_REG_VFC2_MAIN_L */
#define CP_VPF_VFC              2
#define CP_VPF_INPUT            15          /* unit-2 router input of sys-event 0 */

typedef struct CpVphPnlFrame {
    CpVphSync *vph;             /* keep: shared unit-2 status path and cp-pipe words */
    uint32_t frames;
    uint32_t counted;
} CpVphPnlFrame;

static CpVphPnlFrame *cp_vpf;

static void cp_vpf_frame(CpVphPnlFrame *f, int64_t now)
{
    uint32_t *pipe = f->vph->pipe_r;
    uint32_t *cnt = &pipe[CP_VPF_CNT_OFF >> 2];
    bool en = pipe[CP_VPF_EN_OFF >> 2] & BIT(CP_VPF_VFC);
    uint32_t hit;

    f->frames++;
    if (en) {
        *cnt = (*cnt & 0xFF000000u) | ((*cnt + 1) & 0x00FFFFFFu);
        f->counted++;
    }
    hit = cp_vphs_set_status(f->vph, CP_VPF_INPUT, now);
    if (f->frames <= 8 || f->frames % 100 == 0) {
        error_printf("a6700-cp-vph-pnl-frame: frame %u at %" PRId64 " ns: VFC_EN 0x%03x, "
                     "VFC2 MAIN_L 0x%08x%s -> unit 2 input %u: channels 0x%x set, status 0x%x\n",
                     f->frames, now, pipe[CP_VPF_EN_OFF >> 2] & 0x3FF, *cnt,
                     en ? "" : " (VFC_EN bit 2 clear: not counted)", CP_VPF_INPUT, hit,
                     f->vph->u2[0x04 >> 2]);
    }
}

static void cp_vpf_vm_state(void *opaque, bool running, RunState state)
{
    CpVphPnlFrame *f = opaque;
    uint32_t *pipe = f->vph->pipe_r;
    static bool logged;

    if (!running || logged) {
        return;
    }
    logged = true;
    error_printf("a6700-cp-vph-pnl-frame: run start: VFC_CONTROL 0x%08x VFC_EN 0x%08x "
                 "VFC_RESET 0x%08x VFC2 SUB 0x%08x MAIN_L 0x%08x MAIN_H 0x%08x; unit 2 input %u "
                 "flag 0x%x, channel 6 select 0x%x, enable 0x%x; frames so far %u\n",
                 pipe[0x1400 >> 2], pipe[0x1404 >> 2], pipe[0x1408 >> 2], pipe[0x1480 >> 2],
                 pipe[0x1484 >> 2], pipe[0x1488 >> 2], CP_VPF_INPUT,
                 f->vph->u2[(0x60 >> 2) + CP_VPF_INPUT], f->vph->u2[(0x40 >> 2) + 6],
                 f->vph->u2[0x10 >> 2], f->frames);
}

static void cp_vpf_create(CpVphSync *vph)
{
    CpVphPnlFrame *f = g_new0(CpVphPnlFrame, 1);
    A6700SnapBlob *b;

    f->vph = vph;
    b = a6700_snap_register("cp-vph-pnl-frame", 0, f, sizeof(*f));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpVphPnlFrame, vph));
    cp_vpf = f;
    qemu_add_vm_change_state_handler(cp_vpf_vm_state, f);
    error_printf("sony-a6700-cp: cp-vph-pnl-frame=on (E9644): each cp-vph-sync VPH_PNL pulse also "
                 "advances MTG VFC2 0xF5411484[23:0] (while VFC_EN 0xF5411404 bit 2 is set) and "
                 "pulses unit-2 router input %u (sys-event 0); opt-in until verified\n",
                 CP_VPF_INPUT);
}

/*
 * E9797 cp-vph-line-frame=on (default on): the MTG VPH_LINE frame event as seen by the SYS_EVENT
 * path -- the symmetric twin of cp-vph-pnl-frame (E9644/E9793) for VPH_LINE rather than VPH_PNL.
 * Contract (prism-research notes e9773 section 33, evidence E9795, derived from cpapp-b.bin):
 *   [O] VFC3 counter at 0xF54114B8: reader 0x52CE54 case 3 returns MAIN_L 0xF54114BC & 0xFFFFFF
 *       (layout 0x410 + 0x38*(k&3) + 0x100*(k>>2), +4 = MAIN_L, E9644).  VFC_EN 0xF5411404 bit 3
 *       = counter 3 (setter 0xB8485C); boot init 0x671C5E enables counters 0, 9, 7, 2 and 3.
 *   [O] sys-event 1 is unit-2 router input 16 (router record 0x16E7088, channel 5; E9779/E9795);
 *       the unit-2 enable word 0x7D has bit 5 set, so input 16 is armed at boot.
 *   [I] counter 3 counts VPH_LINE frames: the MTG test 0x1A25E0 case 0x24C pairs counter 3 with the
 *       VPH_LINE enable 0xB818B2(1); the VPH_LINE period/enable register is 0xF54109A8.
 *   [I] hence one VPH_LINE frame = counter 3 MAIN_L[23:0] += 1 (while VFC_EN bit 3 is set) and one
 *       pulse on unit-2 input 16 (sys-event 1), at the VPH_LINE pulse rate.
 *   [A] VPH_LINE shares the VPH_PNL period word (0x800DBF23, 900900 clocks of 54 MHz), so the frame
 *       rides on the cp-vph-sync tick (same rate) and is gated on the VPH_LINE enable (bit 31 of
 *       0xF54109A8) itself; a VPH_LINE pulse while VPH_PNL is disabled would need a separate timer,
 *       and the firmware enables both together, so the shared tick is exact for this contract.
 * No other register, status bit or reply.  The blob "cp-vph-line-frame" exists only with the option
 * on, so every rung saved without it still loads.
 */
#define CP_VLF_CNT_OFF           0x14BC      /* MTG_REG_VFC3_MAIN_L */
#define CP_VLF_VFC               3
#define CP_VLF_INPUT             16          /* unit-2 router input of sys-event 1 */

typedef struct CpVphLineFrame {
    CpVphSync *vph;             /* keep: shared unit-2 status path and cp-pipe words */
    uint32_t frames;
    uint32_t counted;
} CpVphLineFrame;

static CpVphLineFrame *cp_vph_line;

static void cp_vlf_frame(CpVphLineFrame *f, int64_t now)
{
    uint32_t *pipe = f->vph->pipe_r;
    uint32_t *cnt = &pipe[CP_VLF_CNT_OFF >> 2];
    bool line_en = pipe[CP_VPHS_LINE_OFF >> 2] & BIT(31);
    bool en = pipe[CP_VPF_EN_OFF >> 2] & BIT(CP_VLF_VFC);
    uint32_t hit;

    if (!line_en) {
        return;                 /* VPH_LINE disabled (bit 31 of 0xF54109A8 clear): no frame */
    }
    f->frames++;
    if (en) {
        *cnt = (*cnt & 0xFF000000u) | ((*cnt + 1) & 0x00FFFFFFu);
        f->counted++;
    }
    hit = cp_vphs_set_status(f->vph, CP_VLF_INPUT, now);
    if (f->frames <= 8 || f->frames % 100 == 0) {
        error_printf("a6700-cp-vph-line-frame: frame %u at %" PRId64 " ns: VFC_EN 0x%03x, "
                     "VFC3 MAIN_L 0x%08x%s -> unit 2 input %u: channels 0x%x set, status 0x%x\n",
                     f->frames, now, pipe[CP_VPF_EN_OFF >> 2] & 0x3FF, *cnt,
                     en ? "" : " (VFC_EN bit 3 clear: not counted)", CP_VLF_INPUT, hit,
                     f->vph->u2[0x04 >> 2]);
    }
}

static void cp_vlf_vm_state(void *opaque, bool running, RunState state)
{
    CpVphLineFrame *f = opaque;
    uint32_t *pipe = f->vph->pipe_r;
    static bool logged;

    if (!running || logged) {
        return;
    }
    logged = true;
    error_printf("a6700-cp-vph-line-frame: run start: VFC_EN 0x%08x VFC3 SUB 0x%08x MAIN_L "
                 "0x%08x MAIN_H 0x%08x; VPH_LINE 0xF54109A8=0x%08x; unit 2 input %u flag 0x%x, "
                 "channel 5 select 0x%x, enable 0x%x; frames so far %u\n",
                 pipe[0x1404 >> 2], pipe[0x14B8 >> 2], pipe[0x14BC >> 2], pipe[0x14C0 >> 2],
                 pipe[CP_VPHS_LINE_OFF >> 2], CP_VLF_INPUT,
                 f->vph->u2[(0x60 >> 2) + CP_VLF_INPUT], f->vph->u2[(0x40 >> 2) + 5],
                 f->vph->u2[0x10 >> 2], f->frames);
}

static void cp_vlf_create(CpVphSync *vph)
{
    CpVphLineFrame *f = g_new0(CpVphLineFrame, 1);
    A6700SnapBlob *b;

    f->vph = vph;
    b = a6700_snap_register("cp-vph-line-frame", 0, f, sizeof(*f));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpVphLineFrame, vph));
    cp_vph_line = f;
    qemu_add_vm_change_state_handler(cp_vlf_vm_state, f);
    error_printf("sony-a6700-cp: cp-vph-line-frame=on (E9797): each cp-vph-sync tick also advances "
                 "MTG VFC3 0xF54114BC[23:0] (while VPH_LINE 0xF54109A8 bit 31 and VFC_EN 0xF5411404 "
                 "bit 3 are set) and pulses unit-2 router input %u (sys-event 1)\n", CP_VLF_INPUT);
}

static void cp_vphs_arm(CpVphSync *m, int64_t now)
{
    m->last_period_ns = cp_vphs_period_ns(m);
    m->next_ns = now + m->last_period_ns;
    timer_mod(m->tick_timer, m->next_ns);
}

/*
 * AIC DMA port, as the generic port driver programs it (0xB44680 / 0xB4499A, called from 0xB45370 / 0xB4557A;
 * the same code serves the VFXMIX ports and the VPH read ports) [O static]:
 *   +0x00 bit 0 GO/busy, +0x18 bits 9:8 = bits 33:32 of the bus address and bits 7:0 = a 16 MiB segment added to
 *   +0x20 = the start address,
 *   +0x24 = bytes per line, +0x28 = gap in bytes added after each line (negative = bottom-up, 0xB94156 flip),
 *   +0x2c bits 15:0 = lines - 1.
 * The driver builds start and space from the 64-bit layer address through the four window entries at
 * 0xCD07E0 [O]: 0x5_xxxxxxxx -> space 1, 0x8_xxxxxxxx -> space 0 (the CP DDR, low 32 bits), 0xFE000000 and
 * 0xFE800000 (5 MiB each, the loader eSRAM) -> space 3.  Spaces 0 and 3 are CP physical addresses here;
 * space 1 is segment 0x5_xxxxxxxx = CP PA 0x80000000 + lo, below 0x7E000000 [O window table 0xCD0960].
 * 2 (no window) is not modelled and makes the access fail by name.
 */
typedef struct CpAicPort {
    uint32_t hi, lo, lb, lines;
    int32_t gap;
} CpAicPort;

#define CP_AIC_MAX_LINE_BYTES   (0x800 * 4)     /* 0xB93850: width <= 0x800, at most 32 bpp */
#define CP_AIC_MAX_LINES        0x438           /* 0xB93850: (height - 1) >> 3 <= 0x86 */

static void cp_aic_port_get(const uint32_t *regs, CpAicPort *o)
{
    o->hi = regs[6];
    o->lo = regs[8];
    o->lb = regs[9];
    o->gap = (int32_t)regs[10];
    o->lines = (regs[11] & 0xFFFF) + 1;
}

static const char *cp_aic_check(const CpAicPort *p)
{
    if (((p->hi >> 8) & 3) == 2) {
        return "AIC address space 2 is not modelled";
    }
    if (!p->lb || p->lb > CP_AIC_MAX_LINE_BYTES || p->lines > CP_AIC_MAX_LINES) {
        return "line size or count outside the driver limits";
    }
    return NULL;
}

/* CP physical address of line i of a port, or -1 when the line is outside the port's address space. */
static int64_t cp_aic_line_pa(const CpAicPort *p, uint32_t i)
{
    /* +0x18 bits 7:0 are address bits 31:24, added to +0x20 (0xB453D8: start + (segment << 24)) */
    int64_t pa = (int64_t)p->lo + ((int64_t)(p->hi & 0xFF) << 24) + (int64_t)i * ((int64_t)p->lb + p->gap);

    if (((p->hi >> 8) & 3) == 1) {
        return (pa < 0 || pa + p->lb > 0x7E000000LL) ? -1 : 0x80000000LL + pa;
    }
    if (((p->hi >> 8) & 3) == 3) {
        /*
         * [I] space 3 is the on-chip eSRAM and decodes only address bits 23:0: the mixer W0 port holds
         * 0xFE8F2000 (window table 0xCD07E0) and the VPH port that scans the same buffer holds 0x008F2000
         * (bt-display run: both ports, same picture); the memory is the loader window at 0xFE000000.
         * A line must stay inside that 16 MB window.
         */
        if (pa < 0 || (pa & 0x00FFFFFF) + p->lb > 0x01000000) {
            return -1;
        }
        pa = 0xFE000000LL | (pa & 0x00FFFFFF);
    }
    return (pa < 0 || pa + p->lb > 0x100000000LL) ? -1 : pa;
}

/* True when [pa, pa + len) is RAM (a RAM alias resolves to its RAM target) in the CP address space. */
static bool cp_aic_is_ram(int64_t pa, uint32_t len, bool write)
{
    RCU_READ_LOCK_GUARD();
    while (len) {
        hwaddr xlat, l = len;
        MemoryRegion *mr = address_space_translate(&address_space_memory, (hwaddr)pa, &xlat, &l, write,
                                                   MEMTXATTRS_UNSPECIFIED);

        if (!memory_region_is_ram(mr) || (write && memory_region_is_rom(mr)) || !l) {
            return false;
        }
        pa += l;
        len -= l;
    }
    return true;
}

/*
 * Whole plane of a port, line by line, to or from CP physical memory; NULL when it worked, else why.
 * Guest-programmed addresses reach RAM only; the whole plane is validated before the first access.
 */
static const char *cp_aic_lines_rw(const CpAicPort *p, uint8_t *buf, bool write)
{
    for (uint32_t i = 0; i < p->lines; i++) {
        int64_t pa = cp_aic_line_pa(p, i);

        if (pa < 0 || !cp_aic_is_ram(pa, p->lb, write)) {
            return "address is not backed by memory";
        }
    }
    for (uint32_t i = 0; i < p->lines; i++) {
        if (address_space_rw(&address_space_memory, (hwaddr)cp_aic_line_pa(p, i), MEMTXATTRS_UNSPECIFIED,
                             buf + (size_t)i * p->lb, p->lb, write) != MEMTX_OK) {
            return "address is not backed by memory";
        }
    }
    return NULL;
}

static const char *cp_aic_plane_rw(const CpAicPort *p, uint8_t *buf, bool write)
{
    const char *why = cp_aic_check(p);

    return why ? why : cp_aic_lines_rw(p, buf, write);
}

/*
 * cp-panel=on (default on, section 10 of AGENTS.md; =off is the flag-off control): the panel picture.
 * The CP firmware programs the VPH OSD read port R5 (0xF42A1480, the OSD reader of output slots 2..6: panel
 * slot 2, EVF slot 4; E9481 section 3) through the generic AIC port driver [O] and starts it with GO.
 *   [A] GO latches the port registers (the buffer the CP selected); a GO write with bit 0 clear stops the
 *       reader and the panel shows nothing.
 *   [O] the firmware sends GO once and then rewrites the port registers from its frame apply.
 *   [I] the frame sync is the MTG VPH_PNL tick (cp-vph-sync); at each tick the running reader takes its line
 *       gap and reverse bit and the latched buffer is scanned out.
 *   [O] 0xF42AE208 bit 0 (0xB9C0E2) is set together with R5 line gap = 2 * line bytes, and only when the
 *       firmware's SetPanelReverse asks for a reversed OSD (the selfie position).
 *   [I] the reader then reads each line from its end: the OSD picture is mirrored left to right, and the
 *       gap leads from the start of one line to the end of the next, so lines stay gap - line bytes apart.
 *   [A] the OSD plane is 16 bpp, 4-bit R/G/B/A (R in bits 15:12, A in bits 3:0; the layout of the GPE draws and
 *       of the mixer output).
 *
 * cp-panel-video=on (default on, =off is the flag-off control): the video plane, read port R4 (0xF42A1400,
 * panel slot with reader type 1, E9481).  [O] The port takes a bus address split as +0x18 bits 9:0 = address
 * bits 33:24 and +0x20 = bits 23:0 (builder 0xBC1C70), +0x24 line bytes, +0x2C lines - 1 (observed: 1024 x 682);
 * the video window is the word 0xF42AE230 (height << 16 | width; observed 720 x 480).
 *   [I] GO is cleared once the plane was consumed at a VPH_PNL tick (the firmware refuses a new start while it is
 *       set, 0xB44AAA); no port interrupt is enabled.  R10 (second strip) is not modelled and never seen armed.
 *   [A] the plane is read in the layout the DSTLV write ports of this model use (cp_yc4_pack: one byte per pixel,
 *       standing for the camera's compressed YC) and converted to RGB.  The plane is sampled nearest into the
 *       window, window at the top left corner; the OSD (R5) is scaled over the window and blended straight-alpha on
 *       top [A].  The last consumed frame stays until the next one [A].
 * The picture is whatever the latched buffers hold in guest memory: no host drawing, no test pattern, no other
 * buffer when the ports are not armed (the panel is black and says so).  It is written, only when it changed,
 * to <scanout-dir>/surf0-cNNNN-drawNNNN-WxH-rgba4444.{raw,json} and draws.jsonl, the files the launcher and
 * the web UI read; the AP's GPE draw tap is a separate debug source.  Without scanout-dir the model is inert.
 * State is file scope (layout-neutral, section 10): a restored rung shows black until the CP writes GO again.
 */
#define CP_PNL_EXT_BASE     0xF42A1000ULL
#define CP_PNL_R4_WORD      ((0xF42A1400ULL - CP_PNL_EXT_BASE) >> 2)
#define CP_PNL_R5_WORD      ((0xF42A1480ULL - CP_PNL_EXT_BASE) >> 2)
#define CP_PNL_WIN_WORD     ((0xF42AE230ULL - CP_PNL_EXT_BASE) >> 2)
#define CP_PNL_OSDREV_WORD  ((0xF42AE208ULL - CP_PNL_EXT_BASE) >> 2)
#define CP_PNL_WIN_MAX      2048        /* [A] bound on the window words before anything is allocated */
#define CP_PNL_KEEP         512         /* newest frames kept in scanout-dir */
#define CP_PNL_DEFAULT_W    640
#define CP_PNL_DEFAULT_H    480

static char *cp_scanout_dir;
static bool cp_panel_video = true;

/*
 * The live view frame buffer, 8 bits per pixel on average.  [O] The display message asks for compressed YC, rate
 * index 0 (format record 0xFBAC5A entry 3: 32 pixels in 4 x 64-bit words; YC_COMP_4BIT): the DSTLV write side
 * compresses, a DCD unit in front of VPH R4 (PBL_DCD_IP_VPH_R4) decompresses.  The codec is not decoded [U], so the
 * bytes in RAM differ from the camera's; address, size, pitch and geometry are the firmware's.  [A] Our layout, two
 * bytes per pixel pair, 4:2:2 with 4 bits per component: (Y0 << 4 | Cb), (Y1 << 4 | Cr).  Full-range BT.709 [A];
 * chroma codes 1..15 with 8 = neutral, so greys stay grey.
 */
static unsigned cp_yc4_clip(int v, int max)
{
    return v < 0 ? 0 : v > max ? max : v;
}

static void cp_yc4_pack(const uint8_t rgb[2][3], uint8_t out[2])
{
    int cb = 0, cr = 0;

    for (unsigned i = 0; i < 2; i++) {
        int r = rgb[i][0], g = rgb[i][1], b = rgb[i][2];
        unsigned y = (54 * r + 183 * g + 19 * b + 128) / 256;

        out[i] = ((y * 15 + 127) / 255) << 4;
        cb += -29 * r - 99 * g + 128 * b;       /* 256 * (Cb - 128) */
        cr += 128 * r - 116 * g - 12 * b;
    }
    out[0] |= cp_yc4_clip(8 + (cb * 7 + (cb < 0 ? -32768 : 32768)) / 65536, 15);
    out[1] |= cp_yc4_clip(8 + (cr * 7 + (cr < 0 ? -32768 : 32768)) / 65536, 15);
}

/* Full-range BT.709 [A]; cb and cr are signed around neutral. */
static void cp_yc_rgb(int y, int cb, int cr, uint8_t rgb[3])
{
    rgb[0] = cp_yc4_clip(y + 403 * cr / 256, 255);
    rgb[1] = cp_yc4_clip(y - (48 * cb + 120 * cr) / 256, 255);
    rgb[2] = cp_yc4_clip(y + 475 * cb / 256, 255);
}

static void cp_yc4_rgb(const uint8_t pair[2], unsigned i, uint8_t rgb[3])
{
    cp_yc_rgb((pair[i] >> 4) * 17, ((pair[0] & 15) - 8) * 128 / 7, ((pair[1] & 15) - 8) * 128 / 7, rgb);
}

/*
 * The format the CP last programmed for the R4 plane (the DCD decompressor in front of the port, 0xF42AC000).
 * [O] compressed: the geometry words +0x24..+0x58 (0xB55080, display message kind 1); plain 4:2:2: the word +0x104
 * (0xB86AA0, kind 0).  [I] the last of the two selects.  Plain pixels are two bytes, C then Y, as the rc engines
 * write them.  vid_plain belongs to the frame held in cp_pnl.vid.
 */
#define CP_PNL_DCD_GEO      0xF42AC028ULL       /* the plane width */
#define CP_PNL_DCD_PLAIN    0xF42AC104ULL
static bool cp_pnl_vid_ten;     /* file scope: the snapshot blob layout stays */
static bool cp_pnl_r4_plain, cp_pnl_vid_plain;

static struct {
    bool on;
    bool latched;
    CpAicPort latch;
    CpRegs *ext;                        /* the VPH extension window, set at its first write */
    uint8_t *vid;                       /* last consumed R4 plane, 8-bit */
    uint32_t vid_pa, vid_w, vid_h;      /* vid_w == 0: no video frame yet */
    uint32_t win_w, win_h;
    uint64_t vid_frames;
    const char *vid_why;                /* last R4 refusal, logged once per reason */
    uint8_t *raw;                       /* scanned plane */
    uint8_t *img;                       /* last emitted picture, composited over black */
    size_t cap;
    uint32_t w, h;                      /* size of img (0 = nothing emitted) */
    bool black;                         /* img is the "no buffer" picture */
    bool failed;                        /* last scan failure, reported once per change */
    uint64_t emitted, ticks, scans, skipped, latches;
    FILE *log;
    int64_t t0_wall_ns;
    char *stems[CP_PNL_KEEP];
} cp_pnl;

/*
 * cp-panel-dcs (default on, =off is the control): the DCS commands the rear panel itself obeys.
 *   [O] the CP's display output port 0xF1250000 takes one packet header per write of +0x06C
 *       (0x724DFA): byte 0 = data type, bytes 1 and 2 = the two header bytes.
 *   [O] the panel driver's record table holds DT 0x15 cmd 0x36 (DCS set_address_mode), whose
 *       parameter its mode scripts set to 0x00 / 0x40 / 0x80 / 0xC0 (PNL message 3), and DT 0x05
 *       cmds 0x28 / 0x29 / 0x10 / 0x11 (display off / on, sleep in / out).
 *   [W] MIPI DCS: address mode bit 6 reverses the column order, bit 7 the page order.
 *   [I] the panel's columns run along the vertical axis of the 720 x 480 picture: the selfie
 *       position turns the side-hinged screen upside down, and the firmware then sends bit 6
 *       alone, so bit 6 must be top/bottom for the viewer to see an upright (mirrored) picture.
 *   [A] the panel shows pictures until a display-off or sleep-in command arrives.
 * The picture is the one on the glass in its own frame (the physical turn of the screen is not
 * applied); touch positions stay in that frame.
 * The port's command interface (0x724DFA, the only code that writes it) [O]: a long packet's
 *   payload goes to +0x070 (32-bit words), +0x034 selects the speed mode, then each header goes
 *   to +0x06C (DT | VC << 6 | byte1 << 8 | byte2 << 16; long packets carry the word count).  It
 *   then polls +0x074: bit 0 = done, bit 2 = error, and reads the sticky error bits 10:8 of
 *   +0x0C0 (they read 0 here).  No code reads a reply from the panel and no interrupt is used.
 *   [A] a transfer is done at once: +0x074 bit 0 reads 1 after a header write.
 * Payloads and other commands (gamma, power, brightness tables) have no effect here.
 */
#define CP_PNL_DSI_BASE     0xF1250000ULL
#define CP_PNL_DSI_HDR      0x6C
#define CP_PNL_DSI_STATUS   0x74
static bool cp_panel_dcs = true;
static struct {
    uint8_t address_mode;
    bool display_off, sleeping;
} cp_dcs;

static void cp_panel_dcs_header(uint32_t hdr)
{
    unsigned dt = hdr & 0x3F, cmd = (hdr >> 8) & 0xFF, arg = (hdr >> 16) & 0xFF;

    if (dt == 0x15 && cmd == 0x36) {
        cp_dcs.address_mode = arg;
    } else if (dt == 0x05 && (cmd == 0x28 || cmd == 0x29)) {
        cp_dcs.display_off = cmd == 0x28;
    } else if (dt == 0x05 && (cmd == 0x10 || cmd == 0x11)) {
        cp_dcs.sleeping = cmd == 0x10;
    } else {
        return;
    }
    error_printf("a6700-cp-panel: DCS 0x%02x 0x%02x at %" PRId64 " ns: address mode 0x%02x, display "
                 "%s, sleep %s\n", cmd, dt == 0x15 ? arg : 0, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                 cp_dcs.address_mode, cp_dcs.display_off ? "off" : "on",
                 cp_dcs.sleeping ? "in" : "out");
}

static void cp_panel_forget_old(void)
{
    char *stem = cp_pnl.stems[cp_pnl.emitted % CP_PNL_KEEP];

    if (stem) {
        g_autofree gchar *raw = g_strdup_printf("%s/%s.raw", cp_scanout_dir, stem);
        g_autofree gchar *json = g_strdup_printf("%s/%s.json", cp_scanout_dir, stem);

        unlink(json);
        unlink(raw);
        g_free(stem);
        cp_pnl.stems[cp_pnl.emitted % CP_PNL_KEEP] = NULL;
    }
}

/* Writes img (w x h, rgba4444) as the next panel picture. why: NULL = a latched buffer, else the black reason. */
static void cp_panel_emit(uint32_t w, uint32_t h, const char *why, int64_t now)
{
    size_t bytes = (size_t)w * h * 2;
    g_autofree gchar *sha = a6700_sha256_hex(cp_pnl.img, bytes);
    g_autofree gchar *stem = g_strdup_printf("surf0-c%04" PRIu64 "-draw%016" PRIu64 "-%ux%u-rgba4444",
                                             cp_pnl.emitted, cp_pnl.emitted + 1, w, h);
    g_autofree gchar *raw_path = g_strdup_printf("%s/%s.raw", cp_scanout_dir, stem);
    g_autofree gchar *json_path = g_strdup_printf("%s/%s.json", cp_scanout_dir, stem);
    g_autofree gchar *log_path = NULL;
    g_autofree gchar *json = NULL;
    GError *err = NULL;
    uint64_t nonzero = 0;
    bool uniform = true;
    int64_t wall = qemu_clock_get_ns(QEMU_CLOCK_REALTIME) - cp_pnl.t0_wall_ns;

    for (size_t i = 0; i < (size_t)w * h; i++) {
        uint16_t v = lduw_le_p(cp_pnl.img + 2 * i);

        if (v & 0xFFF0) {
            nonzero++;
        }
        if (v != lduw_le_p(cp_pnl.img)) {
            uniform = false;
        }
    }
    cp_panel_forget_old();
    if (!g_file_set_contents(raw_path, (const gchar *)cp_pnl.img, bytes, &err)) {
        error_printf("a6700-cp-panel: write failed (%s): %s\n", raw_path, err->message);
        g_clear_error(&err);
        return;
    }
    json = g_strdup_printf(
        "{\n"
        "  \"tool\": \"a6700 cp-panel (VPH OSD port R5 and video port R4 scanout)\",\n"
        "  \"labels\": [\"the panel picture: the buffers the CP armed in VPH ports R5 (OSD) and R4 (video), read from guest memory at the frame sync\", "
        "\"video plane: stand-in 8 bpp YC 4:2:2 layout for the camera's compressed YC, BT.709 [A]\",\"wall_ns is host time since start, not deterministic\"],\n"
        "  \"machine\": \"sony-a6700-cp\",\n"
        "  \"geometry_source\": \"VPH port registers; window word 0xF42AE230\",\n"
        "  \"video_pa\": \"0x%08x\", \"video_width\": %u, \"video_height\": %u, \"video_frames\": %" PRIu64 ",\n"
        "  \"surface_index\": 0,\n"
        "  \"base_pa\": \"0x%08x\",\n"
        "  \"width\": %u,\n  \"height\": %u,\n  \"stride_px\": %u,\n  \"bytes_per_pixel\": 2,\n"
        "  \"format\": \"rgba4444\",\n  \"window_bytes\": %zu,\n"
        "  \"gpe\": -1,\n  \"draw_count\": %" PRIu64 ",\n  \"capture_index\": %" PRIu64 ",\n"
        "  \"guest_time_ns\": %" PRId64 ",\n  \"wall_ns\": %" PRId64 ",\n"
        "  \"no_buffer\": %s,\n  \"no_buffer_reason\": \"%s\",\n"
        "  \"raw_file\": \"%s.raw\",\n  \"raw_sha256\": \"%s\",\n  \"raw_bytes\": %zu,\n"
        "  \"analysis\": {\"all_zero\": %s, \"uniform\": %s, \"first_pixel\": \"0x%04x\", "
        "\"nonzero_pixels\": %" PRIu64 ", \"total_pixels\": %u},\n"
        "  \"is_content\": %s\n}\n",
        cp_pnl.vid_pa, cp_pnl.vid_w, cp_pnl.vid_h, cp_pnl.vid_frames,
        why || !cp_pnl.latched ? 0u : cp_pnl.latch.lo, w, h, w, bytes, cp_pnl.emitted + 1, cp_pnl.emitted, now, wall,
        why ? "true" : "false", why ? why : "", stem, sha, bytes, nonzero ? "false" : "true",
        uniform ? "true" : "false", lduw_le_p(cp_pnl.img), nonzero, w * h, nonzero ? "true" : "false");
    if (!g_file_set_contents(json_path, json, -1, &err)) {
        error_printf("a6700-cp-panel: write failed (%s): %s\n", json_path, err->message);
        g_clear_error(&err);
        return;
    }
    if (!cp_pnl.log) {
        log_path = g_strdup_printf("%s/draws.jsonl", cp_scanout_dir);
        cp_pnl.log = fopen(log_path, a6700_ckpt_resumed() ? "a" : "wx");
    }
    if (cp_pnl.log) {
        fprintf(cp_pnl.log,
                "{\"seq\": %" PRIu64 ", \"gpe\": -1, \"draw_count\": %" PRIu64 ", \"surface\": 0, "
                "\"base_pa\": \"0x%08x\", \"width\": %u, \"height\": %u, \"op\": \"0x00\", "
                "\"kind\": \"%s\", \"dst_pa\": \"0x%08x\", \"w\": %u, \"h\": %u, \"clear\": false, "
                "\"changed\": true, \"all_zero\": %s, \"uniform\": %s, \"nonzero_pixels\": %" PRIu64 ", "
                "\"sha256\": \"%s\", \"guest_time_ns\": %" PRId64 ", \"wall_ns\": %" PRId64 "}\n",
                cp_pnl.emitted, cp_pnl.emitted + 1, why || !cp_pnl.latched ? 0u : cp_pnl.latch.lo, w, h,
                why ? "panel-black" : "panel-scan", why || !cp_pnl.latched ? 0u : cp_pnl.latch.lo, w, h,
                nonzero ? "false" : "true", uniform ? "true" : "false", nonzero, sha, now, wall);
        fflush(cp_pnl.log);
    }
    cp_pnl.stems[cp_pnl.emitted % CP_PNL_KEEP] = a6700_ckpt_strdup(stem);
    if (cp_pnl.emitted < 16 || cp_pnl.emitted % 64 == 0) {
        error_printf("a6700-cp-panel: picture #%" PRIu64 " %ux%u at %" PRId64 " ns: %s, %" PRIu64
                     " of %u pixels not black, sha256 %s\n", cp_pnl.emitted + 1, w, h, now,
                     why ? why : "latched buffer", nonzero, w * h, sha);
    }
    cp_pnl.emitted++;
}

static bool cp_panel_buffers(size_t bytes)
{
    if (bytes > cp_pnl.cap) {
        cp_pnl.raw = g_realloc(cp_pnl.raw, bytes);
        cp_pnl.img = g_realloc(cp_pnl.img, bytes);
        cp_pnl.cap = bytes;
    }
    return true;
}

/* The panel shows nothing: one black picture per change of state, with the reason. */
static void cp_panel_black(const char *why, int64_t now)
{
    uint32_t w = cp_pnl.w ? cp_pnl.w : CP_PNL_DEFAULT_W;
    uint32_t h = cp_pnl.h ? cp_pnl.h : CP_PNL_DEFAULT_H;

    if (cp_pnl.black && cp_pnl.w == w && cp_pnl.h == h) {
        return;
    }
    cp_panel_buffers((size_t)w * h * 2);
    for (size_t i = 0; i < (size_t)w * h; i++) {
        stw_le_p(cp_pnl.img + 2 * i, 0x000F);       /* opaque black */
    }
    cp_pnl.w = w;
    cp_pnl.h = h;
    cp_pnl.black = true;
    cp_panel_emit(w, h, why, now);
}

/* A VPH port splits the bus address: +0x18 bits 9:0 = bits 33:24, +0x20 = bits 23:0 [O]. */
static void cp_panel_port_get(const uint32_t *regs, CpAicPort *p)
{
    cp_aic_port_get(regs, p);
    p->lo = (p->lo & 0x00FFFFFF) | ((p->hi & 0xFF) << 24);
    p->hi &= ~0xFFu;            /* folded into lo */
}

/*
 * cp-panel-video: an R4 port with GO set is read whole into the video plane, then GO is cleared (end of
 * transfer at the panel frame [I]).  A refusal reads nothing and leaves GO set.
 */
static void cp_panel_video_frame(void)
{
    CpRegs *r = cp_pnl.ext;
    CpAicPort p;
    uint32_t win, ww, wh;
    const char *why;

    if (!cp_panel_video || !r || !(r->r[CP_PNL_R4_WORD] & 1)) {
        return;
    }
    cp_panel_port_get(&r->r[CP_PNL_R4_WORD], &p);
    win = r->r[CP_PNL_WIN_WORD];
    ww = win & 0xFFFF;
    wh = win >> 16;
    why = cp_aic_check(&p);
    /* [O] +0xF42AE220 holds the source size; 5 bytes per 4 pixels of it is the 10-bit plane of movie mode */
    cp_pnl_vid_ten = p.lb * 4 == (r->r[CP_PNL_WIN_WORD - 4] & 0xFFFF) * 5;
    /* a plain pair is four bytes (C Y C Y), a compressed stand-in pair two */
    if (!why && (p.lb & (cp_pnl_r4_plain ? 3 : 1))) {
        why = "line size is not a whole number of pixel pairs";
    }
    if (!why && (!ww || !wh || ww > CP_PNL_WIN_MAX || wh > CP_PNL_WIN_MAX)) {
        why = "video window word 0xF42AE230 is not programmed or out of bounds";
    }
    if (!why) {
        g_autofree uint8_t *plane = g_malloc((size_t)p.lb * p.lines);

        why = cp_aic_plane_rw(&p, plane, false);
        if (!why) {
            g_free(cp_pnl.vid);
            cp_pnl.vid = g_steal_pointer(&plane);
            cp_pnl_vid_plain = cp_pnl_r4_plain;
        }
    }
    if (why) {
        if (cp_pnl.vid_why != why) {
            cp_pnl.vid_why = why;
            error_printf("a6700-cp-panel: R4 keeps GO, space %u addr 0x%08x line %u bytes x %u lines: %s\n",
                         (p.hi >> 8) & 3, p.lo, p.lb, p.lines, why);
        }
        return;
    }
    cp_pnl.vid_why = NULL;
    cp_pnl.vid_pa = p.lo;
    cp_pnl.vid_w = p.lb;
    cp_pnl.vid_h = p.lines;
    cp_pnl.win_w = ww;
    cp_pnl.win_h = wh;
    r->r[CP_PNL_R4_WORD] &= ~1u;
    if (cp_pnl.vid_frames++ < 8 || cp_pnl.vid_frames % 100 == 0) {
        error_printf("a6700-cp-panel: R4 frame #%" PRIu64 " space %u addr 0x%08x %u x %u into window %u x %u, "
                     "GO cleared (%s)\n", cp_pnl.vid_frames, (p.hi >> 8) & 3, p.lo, p.lb, p.lines, ww, wh,
                     cp_pnl_vid_plain ? "plain" : "compressed stand-in");
    }
}

/* The frame sync (VPH_PNL tick): scan out the armed buffers, when the picture can have changed. */
static void cp_panel_frame(int64_t now)
{
    const char *why;
    uint32_t w, h, osd_w = 0, osd_h = 0;
    size_t bytes, osd_bytes = 0;
    bool video, osd_rev = false;

    if (!cp_pnl.on || !cp_scanout_dir) {
        return;
    }
    cp_pnl.ticks++;
    cp_panel_video_frame();
    if (cp_dcs.display_off || cp_dcs.sleeping) {
        cp_panel_black("the panel is switched off (DCS display off / sleep in)", now);
        return;
    }
    video = cp_pnl.vid_w != 0;
    if (!cp_pnl.latched && !video) {
        cp_panel_black("VPH OSD port R5 is not armed (the CP selected no buffer)", now);
        return;
    }
    if (cp_pnl.latched) {
        /* the line gap is rewritten per frame without GO; the reverse reader's gap skips two lines */
        osd_rev = cp_pnl.ext->r[CP_PNL_OSDREV_WORD] & 1;
        cp_pnl.latch.gap = (int32_t)cp_pnl.ext->r[CP_PNL_R5_WORD + 10] - (osd_rev ? 2 * (int)cp_pnl.latch.lb : 0);
        if (cp_pnl.latch.lb & 1) {
            cp_panel_black("R5 line size is not a whole number of 16-bit pixels", now);
            return;
        }
        why = cp_aic_check(&cp_pnl.latch);
        if (why) {
            cp_panel_black(why, now);
            return;
        }
        osd_w = cp_pnl.latch.lb / 2;
        osd_h = cp_pnl.latch.lines;
        osd_bytes = (size_t)cp_pnl.latch.lb * osd_h;
    }
    w = video ? cp_pnl.win_w : osd_w;
    h = video ? cp_pnl.win_h : osd_h;
    bytes = (size_t)w * h * 2;
    cp_panel_buffers(MAX(bytes, osd_bytes));
    cp_pnl.scans++;
    if (osd_bytes) {
        why = cp_aic_plane_rw(&cp_pnl.latch, cp_pnl.raw, false);
        if (why) {
            cp_panel_black(why, now);
            return;
        }
    }
    {
        /* OSD over the video (or black): c' = (c * a + v * (15 - a)) / 15 (rounded), opaque */
        bool same = !cp_pnl.black && cp_pnl.w == w && cp_pnl.h == h;
        g_autofree uint8_t *out = g_malloc(bytes);
        const uint8_t *osd = NULL, *osd_was = NULL, *vid = NULL, *vid_was = NULL;

        for (uint32_t y = 0; y < h; y++) {
            uint32_t gy = cp_dcs.address_mode & 0x40 ? h - 1 - y : y;
            uint8_t *row = out + 2 * (size_t)gy * w;

            if (osd_bytes) {
                osd = cp_pnl.raw + 2 * (size_t)(y * osd_h / h) * osd_w;
            }
            if (video) {
                vid = cp_pnl.vid + (size_t)(y * cp_pnl.vid_h / h) * cp_pnl.vid_w;
            }
            /* the same source bytes as one row before give the same row (host time only) */
            if (y && (!osd || osd == osd_was || !memcmp(osd, osd_was, 2 * osd_w)) &&
                (!vid || vid == vid_was || !memcmp(vid, vid_was, cp_pnl.vid_w))) {
                memcpy(row, cp_dcs.address_mode & 0x40 ? row + 2 * w : row - 2 * w, 2 * w);
                continue;
            }
            osd_was = osd;
            vid_was = vid;
            for (uint32_t x = 0; x < w; x++) {
                unsigned a = 0, c[3] = { 0, 0, 0 };
                uint8_t v8[3] = { 0, 0, 0 };

                if (osd_bytes) {
                    unsigned ox = x * osd_w / w;
                    uint16_t v = lduw_le_p(osd + 2 * (osd_rev ? osd_w - 1 - ox : ox));

                    a = v & 15;
                    c[0] = (v >> 12) & 15;
                    c[1] = (v >> 8) & 15;
                    c[2] = (v >> 4) & 15;
                }
                if (video && cp_pnl_vid_plain) {
                    unsigned px = x * (cp_pnl.vid_w / 2) / w;

                    cp_yc_rgb(vid[2 * px + 1], vid[2 * (px & ~1u)] - 128, vid[2 * (px | 1u)] - 128, v8);
                } else if (video && cp_pnl_vid_ten) {
                    unsigned px = x * (cp_pnl.vid_w / 5 * 4) / w;
                    cp_yc4_rgb(vid + px / 4 * 5 + (px & 2), px & 1, v8);   /* see cp_rc_link10() */
                } else if (video) {
                    unsigned px = x * cp_pnl.vid_w / w;     /* one buffer byte per pixel, in pairs */

                    cp_yc4_rgb(vid + (px & ~1u), px & 1, v8);
                }
                for (int i = 0; i < 3; i++) {
                    c[i] = (c[i] * a + (v8[i] * 15 + 127) / 255 * (15 - a) + 7) / 15;
                }
                uint32_t gx = cp_dcs.address_mode & 0x80 ? w - 1 - x : x;

                stw_le_p(row + 2 * (size_t)gx, (uint16_t)((c[0] << 12) | (c[1] << 8) | (c[2] << 4) | 15));
            }
        }
        if (same && !memcmp(out, cp_pnl.img, bytes)) {
            cp_pnl.skipped++;
            return;
        }
        memcpy(cp_pnl.img, out, bytes);
    }
    cp_pnl.w = w;
    cp_pnl.h = h;
    cp_pnl.black = false;
    cp_panel_emit(w, h, NULL, now);
}

/* After the store of a VPH extension-window word: GO of port R5 latches the registers, a clear stops it. */
static void cp_panel_written(CpRegs *r, hwaddr word)
{
    if (cp_panel_dcs && r->base == CP_PNL_DSI_BASE && word == CP_PNL_DSI_HDR) {
        r->r[CP_PNL_DSI_STATUS >> 2] |= 1;
        cp_panel_dcs_header(r->r[CP_PNL_DSI_HDR >> 2]);
        return;
    }
    if (!cp_pnl.on || r->base != CP_PNL_EXT_BASE) {
        return;
    }
    cp_pnl.ext = r;
    if (r->base + word == CP_PNL_DCD_GEO) {
        cp_pnl_r4_plain = false;
    } else if (r->base + word == CP_PNL_DCD_PLAIN) {
        cp_pnl_r4_plain = true;
    }
    if ((word >> 2) != CP_PNL_R5_WORD) {
        return;
    }
    if (!(r->r[CP_PNL_R5_WORD] & 1)) {
        cp_pnl.latched = false;
        return;
    }
    cp_panel_port_get(&r->r[CP_PNL_R5_WORD], &cp_pnl.latch);
    cp_pnl.latched = true;
    cp_pnl.latches++;
    if (cp_pnl.latches <= 8 || cp_pnl.latches % 100 == 0) {
        error_printf("a6700-cp-panel: R5 GO #%" PRIu64 " latched space %u addr 0x%08x line %u bytes x %u "
                     "lines gap %d\n", cp_pnl.latches, (cp_pnl.latch.hi >> 8) & 3, cp_pnl.latch.lo,
                     cp_pnl.latch.lb, cp_pnl.latch.lines, cp_pnl.latch.gap);
    }
}

static void cp_panel_create(void)
{
    if (!cp_scanout_dir) {
        error_printf("sony-a6700-cp: cp-panel=on inert: no scanout-dir, the panel picture is not written\n");
        return;
    }
    a6700_snap_register("cp-panel-dcs", 0, &cp_dcs, sizeof(cp_dcs));
    cp_pnl.on = true;
    cp_pnl.t0_wall_ns = qemu_clock_get_ns(QEMU_CLOCK_REALTIME);
    a6700_ckpt_host(&cp_pnl.t0_wall_ns, sizeof(cp_pnl.t0_wall_ns));
    a6700_ckpt_host(&cp_pnl.log, sizeof(cp_pnl.log));       /* opened again by the next picture */
    error_printf("sony-a6700-cp: cp-panel=on: VPH OSD port R5 0xF42A1480 latched at GO, scanned out at the "
                 "VPH_PNL tick as rgba4444 into %s; cp-panel-video=%s (R4 0xF42A1400 in colour under the OSD, "
                 "stand-in layout for the compressed YC [A])\n", cp_scanout_dir, cp_panel_video ? "on" : "off");
}

static void cp_vphs_tick(void *opaque)
{
    CpVphSync *m = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!cp_vphs_enabled(m)) {
        return;                 /* disabled between arm and expiry: no pulse, no re-arm */
    }
    m->last_period_ns = cp_vphs_period_ns(m);
    m->ticks++;
    cp_vphs_note_gic(m, "pulse", now);
    /* E9866 cp-vph-sync-frame: inputs 24/25 fire on every second tick (one per frame) [I] */
    if (!cp_vphs_sync_frame || !(m->ticks & 1)) {
        cp_vphs_event(m, cp_vphs_input(m->last_period_ns), now);
    }
    if (cp_vpf) {
        cp_vpf_frame(cp_vpf, now);          /* E9644: no-op unless cp-vph-pnl-frame=on */
    }
    if (cp_vph_line) {
        cp_vlf_frame(cp_vph_line, now);     /* E9797: no-op unless cp-vph-line-frame=on */
    }
    cp_panel_frame(now);                    /* cp-panel: no-op unless the option and scanout-dir are set */
    m->next_ns += m->last_period_ns;
    if (m->next_ns <= now) {
        m->next_ns = now + m->last_period_ns;
    }
    timer_mod(m->tick_timer, m->next_ns);
}

static void cp_vphs_rtg_rearm(CpVphSync *m)
{
    int64_t next = 0;
    int ch;

    for (ch = 0; ch < CP_RTG_NCH; ch++) {
        if (m->rtg_deadline[ch] && (!next || m->rtg_deadline[ch] < next)) {
            next = m->rtg_deadline[ch];
        }
    }
    if (next) {
        timer_mod(m->rtg_timer, next);
    } else {
        timer_del(m->rtg_timer);
    }
}

static void cp_vphs_rtg_fire(void *opaque)
{
    CpVphSync *m = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int ch;

    for (ch = 0; ch < CP_RTG_NCH; ch++) {
        if (!m->rtg_deadline[ch] || m->rtg_deadline[ch] > now) {
            continue;
        }
        m->rtg_deadline[ch] = 0;
        m->u2[0xF4 >> 2] |= BIT(ch);
        m->rtg_fires++;
        if (m->rtg_fires <= 12 || m->rtg_fires % 200 == 0) {
            char gv[160];

            cp_vphs_gic_view(m, CP_RTG2_INTID, gv, sizeof(gv));
            error_printf("a6700-cp-vph-sync: unit 2 timer %d expired (#%u) at %" PRId64
                         " ns, status 0x%x enable 0x%x; INTID 0x2A %s\n", ch, m->rtg_fires,
                         now, m->u2[0xF4 >> 2], m->u2[0xF8 >> 2], gv);
        }
    }
    cp_vphs_update_lines(m);
    cp_vphs_note_gic(m, "timer", now);
    cp_vphs_rtg_rearm(m);
}

/* cp-dev-f485 word written (called from cp_regs_write after the store). */
static void cp_vphs_u2_written(CpVphSync *m, hwaddr word)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (word == 0x08) {                     /* FRC status clear, write 1 to clear */
        m->u2[0x04 >> 2] &= ~m->u2[0x08 >> 2];
        cp_vphs_update_lines(m);
    } else if (word == 0x0C || word == 0x10) {
        cp_vphs_update_lines(m);
    } else if (word == 0xFC) {              /* timer status clear, write 1 to clear */
        m->u2[0xF4 >> 2] &= ~m->u2[0xFC >> 2];
        cp_vphs_update_lines(m);
    } else if (word == 0xF8) {
        cp_vphs_update_lines(m);
    } else if (word >= 0x110 && word < 0x110 + 8 * CP_RTG_NCH && !((word - 0x110) & 7)) {
        int ch = (word - 0x110) >> 3;
        uint32_t mode = m->u2[word >> 2];
        uint32_t delay_us = m->u2[(word + 4) >> 2];

        if (mode && cp_vphu2) {             /* E9866: compare value on the 1 us counter */
            uint32_t cnt = cp_vphu2_counter(now);
            uint32_t delta = delay_us - cnt;    /* modulo 2^32 us */

            m->rtg_deadline[ch] = cp_vphu2->origin_ns +
                                  ((now - cp_vphu2->origin_ns) / cp_frc_unit_ns() + delta) *
                                  cp_frc_unit_ns();
            if (m->rtg_deadline[ch] <= 0) {
                m->rtg_deadline[ch] = 1;        /* 0 means "not armed" */
            }
            cp_vphu2->started++;
            cp_vphs_rtg_rearm(m);
            if (cp_vphu2->started <= 12 || delta > 0x7FFFFFFFu) {
                error_printf("a6700-cp-vph-sync: unit 2 timer %d started: mode %u, compare %u, "
                             "counter %u (%s%u counts)\n", ch, mode, delay_us, cnt,
                             delta > 0x7FFFFFFFu ? "already passed by " : "in ",
                             delta > 0x7FFFFFFFu ? (uint32_t)-delta : delta);
            }
        } else if (mode) {
            m->rtg_deadline[ch] = now + (int64_t)delay_us * cp_frc_unit_ns();
            cp_vphs_rtg_rearm(m);
            if (m->rtg_fires < 12) {
                error_printf("a6700-cp-vph-sync: unit 2 timer %d started: mode %u, %u counts\n",
                             ch, mode, delay_us);
            }
        } else {
            m->rtg_deadline[ch] = 0;
            cp_vphs_rtg_rearm(m);
        }
    }
}

/* Called from cp_regs_write after the store (any CpRegs). */
static void cp_vph_written(const CpRegs *r, hwaddr word)
{
    CpVphSync *m = cp_vphs;

    if (!m) {
        return;
    }
    if (r->base == CP_FRC2_BASE) {
        cp_vphs_u2_written(m, word);
        return;
    }
    if (r->base != CP_MTG_PIPE_BASE || word < CP_VPHS_PNL_OFF || word > CP_VPHS_LINEWIN_OFF) {
        return;
    }
    {
        static unsigned logged;

        if (logged++ < 64) {
            error_printf("a6700-cp-vph-sync: MTG write +0x%03x = 0x%08x (%s)\n", (unsigned)word,
                         r->r[word >> 2],
                         word == CP_VPHS_PNL_OFF ? "VPH_PNL period/enable" :
                         word == CP_VPHS_PNLWIN_OFF ? "VPH_PNL window" :
                         word == CP_VPHS_LINE_OFF ? "VPH_LINE period/enable, log only [A]" :
                         "VPH_LINE window, log only [A]");
        }
    }
    if (word != CP_VPHS_PNL_OFF) {
        return;
    }
    if (cp_vphs_enabled(m)) {
        if (!timer_pending(m->tick_timer)) {
            cp_vphs_arm(m, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
            error_printf("a6700-cp-vph-sync: VPH_PNL enabled (reg 0x%08x): pulse every %u ns "
                         "from %" PRId64 " ns\n", m->pipe_r[CP_VPHS_PNL_OFF >> 2],
                         m->last_period_ns, m->next_ns);
        }
    } else if (timer_pending(m->tick_timer)) {
        timer_del(m->tick_timer);
        error_printf("a6700-cp-vph-sync: VPH_PNL disabled: pulses stopped\n");
    }
}

static void cp_vphs_vm_state(void *opaque, bool running, RunState state)
{
    CpVphSync *m = opaque;
    static bool logged;

    if (!running) {
        return;
    }
    if (cp_vphu2) {
        cp_vphu2_counter(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));    /* sets the origin once */
    }
    if (!logged) {
        char gv[160];

        logged = true;
        cp_vphs_gic_view(m, CP_FRC2_INTID, gv, sizeof(gv));
        error_printf("a6700-cp-vph-sync: run start: MTG +0x9A0=0x%08x +0x9A4=0x%08x "
                     "+0x9A8=0x%08x +0x9AC=0x%08x; unit 2 status 0x%x enable 0x%x mask 0x%x "
                     "timer status 0x%x; INTID 0x29 %s\n", m->pipe_r[CP_VPHS_PNL_OFF >> 2],
                     m->pipe_r[CP_VPHS_PNLWIN_OFF >> 2], m->pipe_r[CP_VPHS_LINE_OFF >> 2],
                     m->pipe_r[CP_VPHS_LINEWIN_OFF >> 2], m->u2[0x04 >> 2], m->u2[0x10 >> 2],
                     m->u2[0x0C >> 2], m->u2[0xF4 >> 2], gv);
        /*
         * E9609: the restored timers are logged, because a resumed pulse train is silent for
         * ticks 9..99 (only ticks <= 8 and multiples of 100 are logged).  A pending tick timer
         * with ticks > 8 is a resumed train, not a dead one.
         */
        error_printf("a6700-cp-vph-sync: restored timers at %" PRId64 " ns: pulse timer %s "
                     "(deadline %" PRId64 " ns, ticks %u), one-shot timer %s (deadline %" PRId64
                     " ns)\n", qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                     timer_pending(m->tick_timer) ? "pending" : "not pending",
                     (int64_t)timer_expire_time_ns(m->tick_timer), m->ticks,
                     timer_pending(m->rtg_timer) ? "pending" : "not pending",
                     (int64_t)timer_expire_time_ns(m->rtg_timer));
    }
    if (!timer_pending(m->tick_timer) && cp_vphs_enabled(m)) {
        cp_vphs_arm(m, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        error_printf("a6700-cp-vph-sync: enable (bit 31) found set at run/resume start: pulse "
                     "every %u ns from %" PRId64 " ns\n", m->last_period_ns, m->next_ns);
    }
    cp_vphs_update_lines(m);
}

static void cp_vph_sync_create(CpRegs *pipe, CpRegs *u2, DeviceState *gic)
{
    CpVphSync *m = g_new0(CpVphSync, 1);
    A6700SnapBlob *b;

    m->pipe_r = pipe->r;
    m->u2 = u2->r;
    m->irq_frc = qdev_get_gpio_in(gic, CP_FRC2_INTID - 32);
    m->irq_rtg = qdev_get_gpio_in(gic, CP_RTG2_INTID - 32);
    m->gic = ARM_GIC_COMMON(gic);
    m->tick_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_vphs_tick, m);
    m->rtg_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_vphs_rtg_fire, m);
    b = a6700_snap_register("cp-vph-sync", 0, m, sizeof(*m));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpVphSync, pipe_r));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpVphSync, u2));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpVphSync, irq_frc));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpVphSync, irq_rtg));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpVphSync, gic));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpVphSync, tick_timer));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpVphSync, rtg_timer));
    a6700_snap_timer(b, m->tick_timer);
    a6700_snap_timer(b, m->rtg_timer);
    cp_vphs = m;
    qemu_add_vm_change_state_handler(cp_vphs_vm_state, m);
    error_printf("sony-a6700-cp: cp-vph-sync=on (E9598): MTG VPH_PNL 0xF54109A0 (54 MHz [I], "
                 "E9648) -> "
                 "unit-2 event input 24/25 [A] -> INTID 0x29; unit-2 one-shot timers (1 us "
                 "[I]) -> INTID 0x2A; no other register or reply\n");
}

/* E9866: enable the two unit-2 timing options (called after cp_vph_sync_create). */
static void cp_vphu2_create(bool compare, bool sync_frame)
{
    cp_vphs_sync_frame = sync_frame;
    if (compare) {
        CpVphU2Cmp *c = g_new0(CpVphU2Cmp, 1);

        a6700_snap_register("cp-vph-u2-compare", 0, c, sizeof(*c));
        cp_vphu2 = c;
        error_printf("sony-a6700-cp: cp-vph-u2-compare=on (E9866): unit-2 one-shot timer values "
                     "are compare values on the FRC counter +0xE0 [A origin at run start]; "
                     "sync events latch the counter in +0x20+4k\n");
    }
    if (sync_frame) {
        error_printf("sony-a6700-cp: cp-vph-sync-frame=on (E9866): unit-2 inputs 24/25 fire on "
                     "every second VPH_PNL tick (2:1 [I] from the firmware timer slices; PAL "
                     "not separately derived); VPH_PNL, VFC2 and input 15 unchanged\n");
    }
}

/* Called from cp_regs_read: the live unit-2 counter (E9866). */
static uint32_t cp_vphu2_counter_read(const CpRegs *r, hwaddr word, uint32_t v)
{
    if (!cp_vphu2 || r->base != CP_FRC2_BASE || word != 0xE0) {
        return v;
    }
    return cp_vphu2_counter(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

/*
 * E9865 cp-sio-xfer=on (opt-in, default off; needs cp-sio-window=on): transfer completion of the
 * six CP SIO controller channels, B = 0xF1005000 + ch * 0x1000, INTID 0x1BC + ch (444..449; the
 * CP GIC has 480 inputs).  Contract (prism-research notes e9865/sio-controller-spec.md, cpapp-b.bin):
 *   [O] the driver starts a block at 0xBDC212 with the LAST write 0xBDBD6C: B+0x00 |= bit 29
 *       (after the acks 0xBDBF4E = bit 31 and 0xBDBF6E = bit 30, config 0xBDBCB4: B+0x0C =
 *       (len - 1) << 24); B+0x10 = 0x01000000 (interrupt enable, bit 24; word write by 0xBDBB40: movne.w r1,#0x1000000;
 *       str r1,[0xF1005010 + ch*0x1000]) is written once at open.
 *   [O] the ISR 0xBDC36A reads B+0x00 (0xBDBDC8): bit 25 set = error; else bit 29 set and B+0x04
 *       bit 31 clear = block done.  It always acks with 0xBDBF4E; the stop 0xBDBD8C clears bit 29.
 *   [O] the data window B+0x100.. holds the TX bytes (0xBDBDFA) and is read back as RX (0xBDBEB2).
 *   [O] duration: divisor 0xBDBFFA: div = ceil(47e6 / (2 * Hz)) - 1 in B+0x14 bits 31:24, bit time
 *       2 * (div + 1) / 47e6 s.
 * Model: a start (B+0x00 write that sets bit 29 while the stored bit 29 was clear) marks the channel
 * busy and arms a QEMU_CLOCK_VIRTUAL deadline 8 * len * 2 * (div + 1) / 47e6 s (len = (B+0x0C >> 24)
 * + 1, div = B+0x14 >> 24; 100 us when B+0x14 is 0).  At expiry the first len bytes of the data
 * window become the idle level (cp-sio-idle), bit 29 of B+0x00 stays set as the done latch until the
 * ISR stop 0xBDBD8C (0xBDC36A calls it for every non-error result) clears it, and INTID 444 + ch is
 * raised while B+0x10 bit 24 is set (level).  Bits 31/30 of B+0x00 are write-only strobes, not
 * stored: bit 31 drops the line, bit 30 clears the (never set) error bit 25.  A write that clears
 * bit 29 while a block is pending cancels it.
 * Independent same-IP-family reference (not vendor truth): qemu-a6400/qemu-overlay/hw/misc/
 * cxd90014_sio.c (a5000 lineage; E0526/E0527) has the same start/done latch, strobes and 0x01000000
 * enable.  Differences kept on purpose: the duration is the a6700-firmware divisor formula (the
 * sibling completes instantly), the line is gated by B+0x10 bit 24 (the sibling raises it
 * ungated), and a block with no peer fills the window with the idle level (the sibling leaves the
 * TX bytes, which a7c bring-up 7.10 found to read back as the CPU's own request).
 *   [A] bus idle level (default 0x00 as the sibling's zero answers), [A] 8 bits per byte, [A] level
 *       interrupt, [U] bit 27 (stored only).
 * No peer, no status or data besides the above.  State: the blob "cp-sio-xfer" only with the option on.
 *
 * Open conflict with the upstream A7IV reading (E6700005; documented, behaviour NOT changed):
 *   [W] ILCE-7M4-RE @38edb6da payloads/fastboot/src/darwin.c:14-32, 109-148 (AP-side SIO ch0
 *       0xF1005000 talking to Darwin, same register layout) names bit 29 GO/BUSY and polls it until
 *       the hardware CLEARS it at the end of the exchange (timeout 20 ms, then stop 0xC0000000);
 *       +0x10 = 0x01000000 is "SIO_CFG_ON" (written before each exchange, 0 after), not an
 *       interrupt enable.
 *   This model follows the a6700 CP driver [O cpapp-b.bin, E9865/E9870]: bit 29 stays SET as the
 *       done latch until the ISR's software stop clears it, and +0x10 bit 24 gates the interrupt
 *       line.
 *   [I] Both can hold if the IP has a polled mode (no interrupt enabled: GO/BUSY self-clears) and
 *       an interrupt mode (bit 29 latched until stop), or if +0x10 bit 24 is both the block enable
 *       and the interrupt gate. A guest that polls bit 29 for clear (the upstream AP/Darwin loader)
 *       would spin forever on this model. No a6700 code that polls bit 29 for clear is known
 *       ([U]; not searched exhaustively), so no polled-mode variant is offered: one needs a6700
 *       evidence first (AGENTS.md section 3). Resolve before any AP SIO or Darwin model.
 */
#define CP_SIO_BASE             0xF1005000ULL
#define CP_SIO_NCH              6
#define CP_SIO_INTID0           444         /* 0x1BC */
#define CP_SIO_CLK_HZ           47000000ULL
#define CP_SIO_FALLBACK_NS      100000

typedef struct CpSioX {
    uint32_t *r;                /* cp-sio-window storage words (keep) */
    qemu_irq irq[CP_SIO_NCH];   /* GIC input INTID - 32 (keep) */
    QEMUTimer *timer;           /* earliest of the six deadlines (keep) */
    Notifier exit_notifier;     /* keep */
    int64_t deadline[CP_SIO_NCH];
    uint32_t prev0[CP_SIO_NCH]; /* last stored B+0x00 */
    uint32_t idle;
    uint32_t started[CP_SIO_NCH];
    uint32_t completed[CP_SIO_NCH];
    uint32_t cancelled[CP_SIO_NCH];
    uint8_t busy[CP_SIO_NCH];
    uint8_t done[CP_SIO_NCH];   /* completed, interrupt wanted until acked */
    uint8_t pad[4];
} CpSioX;

static CpSioX *cp_siox;

static uint32_t *cp_siox_blk(CpSioX *m, unsigned ch)
{
    return &m->r[ch * (0x1000 >> 2)];
}

static void cp_siox_update_line(CpSioX *m, unsigned ch)
{
    qemu_set_irq(m->irq[ch], m->done[ch] && (cp_siox_blk(m, ch)[0x10 >> 2] & BIT(24)));
}

static bool cp_siox_log(uint32_t n)
{
    return n <= 64 || n % 1000 == 0;
}

static void cp_siox_rearm(CpSioX *m)
{
    int64_t next = 0;
    unsigned ch;

    for (ch = 0; ch < CP_SIO_NCH; ch++) {
        if (m->deadline[ch] && (!next || m->deadline[ch] < next)) {
            next = m->deadline[ch];
        }
    }
    if (next) {
        timer_mod(m->timer, next);
    } else {
        timer_del(m->timer);
    }
}

/*
 * E9873 cp-sio-peer-bonobo (model, default on; needs cp-sio-xfer=on): the CP's Bonobo (Renesas H8 IS/lens
 * MCU) link on SIO channel 4 (0xF1009000).  The H8 is not emulated: every reply rule below is what the CP's
 * own reply parsers require (notes e9873/bonobo-peer-protocol.md; offline replay of the real 0xA50318 /
 * 0xA50490 code in Unicorn).  Download:
 *   [O] the CP sends frames 0x11E16E0 -> window B+0x100 (LE words, 0xBDBDFA), completion reads the same bytes
 *       back as RX (0xBDBEB2): full duplex, byte i of the TX frame is replaced by byte i of the reply.
 *   [I] frame kinds (byte 1; byte 0 = 0x39): 0x0E header (8 B), 0x0F data (`39 0F ah al ch cl` + 4*(ch<<8|cl)
 *       data bytes + 2 check bytes), 0x0D trailer / command (`39 0D 00 cmd arg 00 chk chk`, 8 B).
 *   [I] reply handler 0xA50490 (download): reads RX bytes 3,4,5 only: byte 3 low nibble must be 0, W = b4<<8|b5
 *       is the peer's running 16-bit word sum (even byte << 8 + odd byte) of the data it received; the CP keeps
 *       W of the previous packet in [0x1A0A7F4] and after the last packet requires [0x1A0A7F4] == [0x1A0A7F0]
 *       (its own sum of the same words, 0xA50610).  Handler 0xA50922 (command ack): RX byte 3 must equal
 *       cmd << 4 (mod 0x80) where cmd is TX byte 3.
 *   [A] the sum answered at transfer k covers the data of transfers < k only (full duplex lag), a header (0x0E)
 *       clears it, the odd-byte offset [0x1A6235B] (0 in every rung) is not known to the peer, check bytes of
 *       the frames are not verified, no NAK is ever returned, all other RX bytes keep the idle level.
 * Every other channel and every frame that does not parse keeps the absent-peer idle fill.  State: the blob
 * "cp-sio-peer-bonobo" only with the option on.
 */
#define CP_SIOP_CH              4
#define CP_SIOP_LOG_FIRST       64

typedef struct CpSioPeer {
    Notifier exit_notifier;     /* keep */
    uint32_t sum;               /* running word sum of the data frames since the last header */
    uint32_t frames[4];         /* [0] 0x0E header, [1] 0x0F data, [2] 0x0D trailer/command, [3] other (idle fill) */
    uint32_t naks;              /* always 0: the peer never NAKs */
    uint32_t last_w;
    uint32_t cmd_frames;        /* 0x0D frames with a non-zero command byte */
    uint32_t logged;
} CpSioPeer;

static CpSioPeer *cp_siop;

/*
 * Status exchange of the running MCU (40-byte full-duplex frames; TX `39 07 07 <page> <commands>`):
 *   [O] two exchanges per tick: TX byte 2 is the frame kind, 7 or 8.  The CP accepts a reply only when
 *       byte 2 is that kind (0xA8BFBA: 7, 0xA8C31C: 8) and, with n = byte 3, the XOR of the LE halfwords
 *       1 .. 18-n, XORed with halfword 19, is 0x0F0F; in real CP RAM the kind 7 reply has n = 4 and the
 *       kind 8 reply n = 0.
 *   [O] bytes 4..9 are the two-axis-plus position words the parser 0x40DA90 reads (0xA8D576); the live
 *       camera holds them at -2, -1, -3 with targets 0.
 *   [A] no command field of the TX frame is decoded, so the carriage stays centred (positions 0), and
 *       every other status field is 0 [U]; TX bytes 4..7 are logged when they change.
 * The CP polls the ready line P11.9 (0xA8BCEE) before each exchange; the MCU holds it high [A: no busy
 * time].
 */
#define CP_SIOP_STATUS_LEN      40
#define CP_SIOP_READY_PIN       "11.9"

static uint32_t cp_siop_status_frames;

/*
 * cp-camera-posture (part of cp-sio-peer-bonobo): the two acceleration sensors behind the MCU.  [O] In real CP
 * RAM both reply kinds carry, at bytes 10..15 and 16..21, two three-axis s16 vectors: about one g (8192) on the
 * first axis with opposite signs, small values on the other two.  [I] That axis is the camera's vertical.
 * [A] The model is the camera level and at rest: exactly one g on it, nothing on the other two.
 * "inverted" turns both signs, "off" sends zero vectors (no gravity: a camera in free fall).  [U] Which of the
 * other axes is the lens axis, so no portrait posture is offered.
 */
#define CP_SIOP_ONE_G 8192
static int cp_siop_up = 1;          /* 1 level, -1 inverted, 0 off */

static void cp_siop_status(uint8_t *w)
{
    static uint32_t last_cmd, changes;
    uint32_t cmd = w[4] | (w[5] << 8) | (w[6] << 16) | ((uint32_t)w[7] << 24);
    uint16_t ck;

    if (!cp_siop_status_frames++ || cmd != last_cmd) {
        if (changes++ < CP_SIOP_LOG_FIRST) {
            error_printf("a6700-cp-sio-peer: status %u: kind 0x%02x page %u, TX bytes 4..7 %02x %02x "
                         "%02x %02x (command fields not decoded)\n", cp_siop_status_frames, w[1], w[3],
                         w[4], w[5], w[6], w[7]);
        }
        last_cmd = cmd;
    }
    uint8_t kind = w[2];

    memset(w, 0, CP_SIOP_STATUS_LEN);
    w[2] = kind;                            /* 0xA8BFBA wants 7, 0xA8C31C wants 8 */
    w[3] = kind == 0x07 ? 4 : 0;
    uint16_t g = (uint16_t)(cp_siop_up * CP_SIOP_ONE_G);
    uint16_t a = (uint16_t)-g;

    w[10] = a & 0xFF;
    w[11] = a >> 8;
    w[16] = g & 0xFF;
    w[17] = g >> 8;
    /* both vectors lie inside the covered halfwords of either kind; all other covered halfwords are 0 */
    ck = (w[2] | (w[3] << 8)) ^ a ^ g ^ 0x0F0F;
    w[38] = ck & 0xFF;
    w[39] = ck >> 8;
}

/* TX frame w[0..len) -> reply written over w (first len bytes); false = not a frame, idle fill instead */
static bool cp_siop_exchange(CpSioPeer *p, uint8_t *w, unsigned len, uint8_t idle)
{
    uint8_t tx[256];
    unsigned i, cnt;
    uint32_t pend = 0, W;
    bool log;

    if (len < 8 || len > sizeof(tx) || w[0] != 0x39) {
        p->frames[3]++;
        return false;
    }
    if (len == CP_SIOP_STATUS_LEN && (w[1] < 0x0D || w[1] > 0x0F)) {
        cp_siop_status(w);
        return true;
    }
    memcpy(tx, w, len);
    switch (tx[1]) {
    case 0x0E:
        p->sum = 0;
        p->frames[0]++;
        break;
    case 0x0F:
        cnt = ((tx[4] << 8) | tx[5]) * 4;
        if (cnt + 8 > len) {
            p->frames[3]++;
            return false;
        }
        for (i = 0; i < cnt; i++) {
            pend += (i & 1) ? tx[6 + i] : (uint32_t)tx[6 + i] << 8;
        }
        p->frames[1]++;
        break;
    case 0x0D:
        p->frames[2]++;
        if (tx[3]) {
            p->cmd_frames++;
        }
        break;
    default:
        p->frames[3]++;
        return false;
    }
    W = p->sum & 0xFFFF;
    memset(w, idle, len);
    w[3] = (tx[1] == 0x0D) ? (uint8_t)(tx[3] << 4) : idle & 0xF0;
    w[4] = W >> 8;
    w[5] = W & 0xFF;
    p->sum = (p->sum + pend) & 0xFFFF;                 /* counted for LATER replies only */
    p->last_w = W;
    log = p->logged < CP_SIOP_LOG_FIRST;
    if (log) {
        p->logged++;
        error_printf("a6700-cp-sio-peer: frame %u: %02x %02x %02x %02x %02x %02x len %u -> W 0x%04x "
                     "rx3 0x%02x\n", p->logged, tx[0], tx[1], tx[2], tx[3], tx[4], tx[5], len, W, w[3]);
    }
    return true;
}

static void cp_siop_exit(Notifier *n, void *data)
{
    CpSioPeer *p = cp_siop;

    error_printf("a6700-cp-sio-peer: exit: frames header %u data %u trailer %u (cmd!=0: %u) other %u, "
                 "NAKs %u, final sum 0x%04x, last W 0x%04x, status %u\n", p->frames[0], p->frames[1],
                 p->frames[2], p->cmd_frames, p->frames[3], p->naks, p->sum & 0xFFFF, p->last_w,
                 cp_siop_status_frames);
}

static void cp_siox_fire(void *opaque)
{
    CpSioX *m = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    unsigned ch;

    for (ch = 0; ch < CP_SIO_NCH; ch++) {
        uint32_t *b = cp_siox_blk(m, ch);
        unsigned len;

        if (!m->deadline[ch] || m->deadline[ch] > now) {
            continue;
        }
        m->deadline[ch] = 0;
        m->busy[ch] = 0;
        len = (b[0x0C >> 2] >> 24) + 1;                 /* 1..256 bytes, window B+0x100..0x1FF */
        if (!(cp_siop && ch == CP_SIOP_CH &&
              cp_siop_exchange(cp_siop, (uint8_t *)&b[0x100 >> 2], len, m->idle))) {
            memset((uint8_t *)&b[0x100 >> 2], m->idle, len);
        }
        /* B+0 bit 25 and B+4 bit 31 are not touched: both read 0 as the firmware left them */
        m->done[ch] = 1;
        m->completed[ch]++;
        cp_siox_update_line(m, ch);
        if (cp_siox_log(m->completed[ch])) {
            error_printf("a6700-cp-sio: ch %u block %u complete at %" PRId64 " ns: %u bytes of "
                         "0x%02x, B+0 0x%08x B+4 0x%08x B+0x10 0x%x -> INTID %u %s\n", ch,
                         m->completed[ch], now, len, m->idle, b[0], b[0x04 >> 2],
                         b[0x10 >> 2], CP_SIO_INTID0 + ch,
                         (b[0x10 >> 2] & BIT(24)) ? "raised" : "not raised (B+0x10 bit 24 clear)");
        }
    }
    cp_siox_rearm(m);
}

/* Called from cp_regs_write after the store (any CpRegs). */
static void cp_siox_written(const CpRegs *r, hwaddr word)
{
    CpSioX *m = cp_siox;
    unsigned ch;
    uint32_t *b, old, new;

    if (!m || r->base != CP_SIO_BASE || (word >> 12) >= CP_SIO_NCH) {
        return;
    }
    ch = word >> 12;
    b = cp_siox_blk(m, ch);
    if ((word & 0xFFF) == 0x10) {                       /* interrupt enable gates the line */
        cp_siox_update_line(m, ch);
        return;
    }
    if ((word & 0xFFF) != 0x00) {
        return;
    }
    old = m->prev0[ch];
    new = b[0];                                         /* the raw written word */
    /*
     * Bits 31/30 are write-only strobes, not stored (sibling cxd90014_sio.c): bit 31 drops the
     * interrupt, bit 30 clears the error bit 25; the stored word keeps bits 28:0 and the old
     * error bit.  The model itself never sets bit 25.
     */
    if (new & BIT(30)) {
        old &= ~BIT(25);
    }
    /* bit 29 (start / done latch) is kept: 0x1FFFFFFF alone would erase it, as in the sibling's
     * "| (v & 0x20000000)" term */
    b[0] = (new & 0x1FFFFFFFu) | (old & BIT(25)) | (new & BIT(29));
    if (new & BIT(31)) {
        m->done[ch] = 0;
        cp_siox_update_line(m, ch);
    }
    {
        static uint32_t wlog[CP_SIO_NCH];               /* file scope: no saved state */
        uint32_t st = b[0];

        if (wlog[ch]++ < 32) {
            error_printf("a6700-cp-sio: ch %u B+0 write 0x%08x stored 0x%08x prev 0x%08x -> %s\n",
                         ch, new, st, m->prev0[ch],
                         ((st & BIT(29)) && !(m->prev0[ch] & BIT(29))) ? "start" :
                         ((m->prev0[ch] & BIT(29)) && !(st & BIT(29))) ? "stop" :
                         (new & (BIT(31) | BIT(30))) ? "ack" : "none");
        }
    }
    new = b[0];
    m->prev0[ch] = new;
    if ((old & BIT(29)) && !(new & BIT(29))) {          /* stop */
        if (m->busy[ch]) {
            m->busy[ch] = 0;
            m->deadline[ch] = 0;
            m->cancelled[ch]++;
            cp_siox_rearm(m);
            error_printf("a6700-cp-sio: ch %u block cancelled by a bit-29 clear (B+0 0x%08x)\n",
                         ch, new);
        }
        /* the ISR stop 0xBDBD8C of a done block keeps the line: the ack (bit 31) drops it */
    } else if ((new & BIT(29)) && !(old & BIT(29))) {   /* start: the last write of the sequence */
        int64_t ns = CP_SIO_FALLBACK_NS;
        uint32_t len = (b[0x0C >> 2] >> 24) + 1;
        uint32_t div = b[0x14 >> 2] >> 24;
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        bool fallback = b[0x14 >> 2] == 0;

        if (!fallback) {
            ns = muldiv64(8ULL * len * 2 * (div + 1), NANOSECONDS_PER_SECOND, CP_SIO_CLK_HZ);
        }
        if (m->busy[ch]) {
            error_printf("a6700-cp-sio: ch %u start while busy: previous block dropped\n", ch);
        }
        m->busy[ch] = 1;
        m->deadline[ch] = now + ns;
        m->started[ch]++;
        cp_siox_rearm(m);
        if (cp_siox_log(m->started[ch])) {
            error_printf("a6700-cp-sio: ch %u block %u start at %" PRId64 " ns: len %u div %u -> "
                         "%" PRId64 " ns%s; B+0 0x%08x B+4 0x%08x B+0x10 0x%x\n", ch,
                         m->started[ch], now, len, div, ns, fallback ? " (fallback, B+0x14 = 0)" : "",
                         new, b[0x04 >> 2], b[0x10 >> 2]);
        }
    } else if ((new & BIT(29)) && (old & BIT(29)) && !m->busy[ch]) {
        static unsigned logged;

        if (logged++ < 8) {
            error_printf("a6700-cp-sio: ch %u B+0 write 0x%08x with bit 29 already set and no "
                         "block pending: not a start (the firmware did not stop the channel)\n",
                         ch, new);
        }
    }
}

/* plan AV: the LINE sink: the external inputs of port 17 pin 16 (Darwin P09; RDATA and the GPIOINT stage both see it)
 * of port 5 pin 5 (Darwin P24) and of port 17 pin 15 (Darwin P1A, the exposure hotline) */
static qemu_irq cp_link_line_irq, cp_link_p24_irq, cp_link_p1a_irq;

static void cp_link_line(unsigned id, bool level)
{
    qemu_set_irq(id == DW_LINE_P24 ? cp_link_p24_irq : id == DW_LINE_P1A ? cp_link_p1a_irq : cp_link_line_irq, level);
}

/* plan AR: the CP's SIO frame asks for a stop at the end of its time T (a min against the epoch's boundary) */
static bool cp_sio_cut_stop(int64_t ns)
{
    /* true: the stop is a cut inside the epoch, and so is Darwin's (A6700_SIO_SETTLE_NS later) */
    return a6700_timebase_cut(ns) && ns + A6700_SIO_SETTLE_NS < ((A6700Timebase *)a6700_bar.tb)->next_ns;
}

static void cp_siox_exit(Notifier *n, void *data)
{
    CpSioX *m = cp_siox;
    unsigned ch;

    for (ch = 0; ch < CP_SIO_NCH; ch++) {
        error_printf("a6700-cp-sio: ch %u blocks started %u completed %u cancelled %u\n", ch,
                     m->started[ch], m->completed[ch], m->cancelled[ch]);
    }
}

static void cp_siox_create(CpRegs *win, DeviceState *gic, uint32_t idle)
{
    CpSioX *m = g_new0(CpSioX, 1);
    A6700SnapBlob *b;
    unsigned ch;

    m->r = win->r;
    m->idle = idle & 0xFF;
    for (ch = 0; ch < CP_SIO_NCH; ch++) {
        m->irq[ch] = qdev_get_gpio_in(gic, CP_SIO_INTID0 + ch - 32);
    }
    m->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_siox_fire, m);
    b = a6700_snap_register("cp-sio-xfer", 0, m, sizeof(*m));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpSioX, r));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpSioX, irq));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpSioX, timer));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpSioX, exit_notifier));
    a6700_snap_timer(b, m->timer);
    cp_siox = m;
    m->exit_notifier.notify = cp_siox_exit;
    qemu_add_exit_notifier(&m->exit_notifier);
    error_printf("sony-a6700-cp: cp-sio-xfer=on (E9865): SIO channels 0..5 at 0xF1005000 + ch * "
                 "0x1000: a B+0 write that sets bit 29 starts a block of 8*len*2*(div+1)/47e6 s "
                 "(100 us fallback), completion fills the first len bytes of B+0x100 with 0x%02x "
                 "[A idle level] and raises INTID 444+ch while B+0x10 bit 24 is set; ack self-clear "
                 "[A], 8 bits per byte [A], no peer attached\n", m->idle);
}

static void cp_siop_create(void)
{
    CpSioPeer *p = g_new0(CpSioPeer, 1);
    A6700SnapBlob *b = a6700_snap_register("cp-sio-peer-bonobo", 0, p, sizeof(*p));

    a6700_snap_keep(b, A6700_SNAP_FIELD(CpSioPeer, exit_notifier));
    cp_siop = p;
    p->exit_notifier.notify = cp_siop_exit;
    qemu_add_exit_notifier(&p->exit_notifier);
    error_printf("sony-a6700-cp: cp-sio-peer-bonobo=on (E9873): SIO channel 4 answers the Bonobo "
                 "status frames and the download frames (0x0E header / 0x0F data / 0x0D trailer-command) with the running word sum "
                 "of the data received in earlier transfers in RX bytes 4,5 and cmd<<4 in byte 3 of 0x0D "
                 "frames [A, rules from the CP parsers 0xA50490/0xA50922, not H8 firmware]; other channels "
                 "and unparsable frames keep the idle fill\n");
}

/*
 * E9767 cp-camv-sync=on (opt-in, default off until verified): the camera V sync that the CP's
 * per-frame handlers (SyncTask.cpp: CamV -> VD_Pre / HS_Main) run on.  Contract (prism-research
 * evidence E9767, derived from cpapp-b.bin and the rung register words):
 *   [O] "Liro Start" 0x4AAF3C registers the CamV handler 0x4CAB38 with 0x795736(slot 0, event
 *       0x16, flag 1) at 0x4AB5CE: unit 0 (0xF4830000), channel 0, input 22.  Rung e9590 holds
 *       +0x40 = 0x16, +0xB8 = 1 (input 22 control), +0x10 = 0x29, +0x0C = 0, status 0; the handler
 *       never ran up to epoch 81501 (its once-byte 0x1A679DB is 0).
 *   [O] unit 0 is the same block as unit 2 (table 0xD4E3EC, same driver 0x7958BE / 0x795926):
 *       INT_NO_FRC0 = INTID 0x25, INT_NO_RTG0 = INTID 0x26 (name table 0xE8CB98); register
 *       contract as in the cp-vph-sync comment above.
 *   [O] the CamV handler reads MTG VFC counter 0 first (0xB0B81E -> 0x52CE54(0): 0xF5411410 SUB,
 *       +4 MAIN_L, +8 MAIN_H), registers VD_Pre 0x4CB524 / HS_Main 0x4CDF60 and arms unit-0
 *       one-shot timers 0 and 1 (0x7957C4 at 0x4CB16A / 0x4CB1FA).
 *   [O] MTG camera generators, named by the firmware's debug command table: CAMLV +0x878, CAM0_1
 *       +0x888, CAM0_2 +0x898, CAM1_1 +0x8A8, CAM1_2 +0x8B8, DMYCAMLV/0/1 +0x8C8/+0x8D8/+0x8E8;
 *       bit 31 = on (0xB7FD66 for CAM0_1), period field bits 25:0 (0xB7FDC6).  All eight hold
 *       0x800DBF23 at rungs e9590 and f085-e81501 (900,900 clocks).
 *   [O] the firmware's own period of the CamV event is 33,366 counts of the event-router FRC:
 *       the SyncTask timing record (pointer at 0x16A3CF4, rung e9590) holds +0x2C = 33366,
 *       +0x30 = 8341, +0x34 = 4170, CamV 0x4CAB38 expects the int_HS count 7 at each event
 *       ("FW: HS jump" otherwise) and int_HS 0x4D0458 re-arms itself at +0x34 = 4170 counts.
 *   [I] camera V therefore counts 54 MHz (V = 59.94 Hz), the MTG clock that VPH_PNL (same 900,900)
 *       reads as 59.94 Hz: with the FRC at 2 MHz (cp-frc-2mhz) 33,366 counts are 16,683 us =
 *       900,900 clocks of 54 MHz, and real CP RAM's live view history steps 33.37 ms at two sequence
 *       counts per picture.  27 MHz was kept for a while because 54 MHz ended in a camera error
 *       without live view (run dc-12); the cause was the launcher, whose epochs of up to 20 ms
 *       delivered Darwin's P09 line late.  With epochs of at most 0.5 ms while the CP link is live,
 *       54 MHz reaches colour live view (run dc-17).  The sensor's frame rate is not decoded.
 *   [A] input 22 of unit 0 is the V sync of the CAM0_1 generator.  The firmware does not name the
 *       wiring between the MTG outputs and the unit inputs; every camera generator carries the
 *       same period here, so the choice sets the phase only.
 *   [I] VFC counter 0 counts camera V (VFC_CONTROL bit 0 is "sync_sel_camv", 0xB846E2; the CamV
 *       handler samples counter 0), so one camera V = VFC0 MAIN_L[23:0] += 1 while VFC_EN bit 0
 *       is set, before the input pulse (same form as cp-vph-pnl-frame for VFC2).
 *   [O] the latch and the one-shot value share one time base: the event stub 0x7956F6 passes the
 *       channel latch (0x2710E0: +0x20+4k) to the handler, the timer stub 0x795A4E passes the
 *       armed value, and the firmware arms latch + k * interval (CamV 0x4CB164, int_HS 0x4D0528:
 *       0x7957C4(1, base + interval, 1, ..)).  Run e9767-c1 armed timer 1 with 4170, 8340, 12510
 *       in one frame, so the value is a compare value, not a delay from the write.
 *   [A] that time base is the unit counter +0xE0 (read by 0x7955DE), free-running in 1 us steps
 *       [I] from 0 at the first run start of this model; an input event stores the counter in the
 *       latch of each channel it sets; a timer expires when the counter equals its value (a value
 *       already passed waits for the 32-bit wrap).  Whether the hardware restarts the counter at an
 *       input event is [U]; the firmware arithmetic above holds in both cases.
 *   Field bit (part of this model, =off removes it with camera V):
 *   [O] the CamV handler samples the field of each camera V with 0xB0B7FE: record +0x0C =
 *       (0xB7F510(14) == 1), bit 14 of the MTG status word 0xF5410800.  It logs "FW: fld jump
 *       detected" when two successive events read the same value (0x4CACA2), and from a shutter
 *       cycle of 2 camera V on (object +0xEDC) VD_Pre restarts the sequence (0x4D1C14) whenever
 *       the remaining-V parity differs from the field (0x4CCB84).  With a constant bit the capture
 *       restarts at every V and never reads out ("No Read. cause:no expose").
 *   [I] the bit is the field signal of camera V and toggles once per camera V.
 *   [A] its phase (0 before the first V; the restart above aligns the firmware to either phase),
 *       and that it changes at the same instant as the event.  The stored word is not changed.
 *   Dummy camera V (cp-camv-dmy, default on):
 *   [O] the CamV setup registers 0x4CB300 ("DummyCamOutV") with 0x795736(2, 0x19, 1, ..) at
 *       0x4CAB84: unit 0, channel 2, input 25; the handler sets flag 0x39 bit 0x40, the only
 *       thing VD_CamOut 0x4D0114 waits for before "DMYCAMOUT wait timeout".
 *   [O] the firmware programs the CDC copy of camera V: MTG_REG_CDC_DMYCAMLV_SEL +0x150 = 1,
 *       MTG_REG_CDC_DMYCAMLV_OFST +0x154 = 0xD3C8 (names from its debug table 0xB68C10).
 *   [O] real CP RAM in live view: the dummy V time stamp 0x19B62D8 lies 2007 unit-0 counts after
 *       the previous camera V stamp (0x19B62D0 - 33366): 2007 counts = 0xD3C8 clocks of 54 MHz.
 *   [I] so input 25 pulses once per camera V, OFST clocks after it, while the DMYCAMLV generator
 *       +0x8C8 is enabled and SEL is not 0.  Which generator SEL = 1 names is [U].
 *   The other dummy handlers (unit 1 input 23, unit 2 input 19) are not modelled.
 * Nothing else is created: inputs other than 22 and 25, unit 1, every other register and all memory stay
 * as they are, and there is no reply.  The blob "cp-camv-sync" exists only with the option on.
 */
#define CP_CAMV_GEN_OFF         0x888       /* MTG CAM0_1 period/enable */
#define CP_CAMV_DMY_OFF         0x8C8       /* MTG DMYCAMLV period/enable */
#define CP_CAMV_DMY_INPUT       25          /* [O] handler 0x4CB300 */
#define CP_CAMV_DMY_SEL_OFF     0x150       /* MTG_REG_CDC_DMYCAMLV_SEL */
#define CP_CAMV_DMY_OFST_OFF    0x154       /* MTG_REG_CDC_DMYCAMLV_OFST, 54 MHz clocks */
#define CP_CAMV_VFC_EN_OFF      0x1404      /* MTG_REG_VFC_EN */
#define CP_CAMV_CNT_OFF         0x1414      /* MTG_REG_VFC0_MAIN_L */
#define CP_FRC0_BASE            0xF4830000ULL
#define CP_FRC0_INTID           0x25        /* INT_NO_FRC0 */
#define CP_RTG0_INTID           0x26        /* INT_NO_RTG0 */
#define CP_CAMV_INPUT           22
#define CP_CAMV_CLK_HZ          54000000ULL /* [I] as the other MTG periods (E9648): real CP RAM's
                                             * live view history steps 33.37 ms and two sequence
                                             * counts per picture, so camera V is 59.94 Hz */

typedef struct CpCamV {
    uint32_t *pipe_r;           /* cp-pipe storage words (keep) */
    uint32_t *u0;               /* cp-dev-f483 storage words (keep) */
    qemu_irq irq_frc;           /* GIC input 37 - 32 (keep) */
    qemu_irq irq_rtg;           /* GIC input 38 - 32 (keep) */
    QEMUTimer *tick_timer;      /* camera V pulse (keep) */
    QEMUTimer *rtg_timer;       /* earliest of the 10 one-shot deadlines (keep) */
    int64_t rtg_deadline[CP_RTG_NCH];
    int64_t next_ns;            /* absolute deadline of the armed pulse */
    int64_t origin_ns;          /* virtual time at which the unit-0 counter read 0 */
    bool origin_set;
    uint32_t ticks;
    uint32_t counted;
    uint32_t rtg_fires;
    uint32_t last_period_ns;
    bool dmy;                   /* cp-camv-dmy */
    QEMUTimer *dmy_timer;       /* DMYCAMLV V pulse (keep) */
    uint32_t dmy_ticks;
} CpCamV;

static CpCamV *cp_camv;
/*
 * cp-lens: the lens V.  [O] with a lens interface (0x4AB5D2) "Liro Start" registers the LensV
 * handler 0x4D07E8 with 0x795736(slot 0x10, event 0x53) at 0x4AB5F4: unit 2, channel 0, input 19.
 * The handler paces the per-V lens frames; without it the CP sends none.  [A] one pulse per
 * camera V, at the same instant.
 */
static bool cp_lens_v;
#define CP_LENS_V_INPUT         19          /* unit 2 */
static CpRegs *cp_camv_pending_pipe;
/* Field of the last camera V (MTG status bit 14).  Not in the snapshot: the firmware re-aligns to either phase. */
static bool cp_camv_field;
#define CP_CAMV_STATUS_OFF      0x800       /* MTG status word */
#define CP_CAMV_FIELD_BIT       14          /* 0xB7F510(14) [O] */

static void cp_cev_vsync(int64_t now, uint32_t period_ns);
static bool cp_cev_frame_starts(void);

static uint32_t cp_camv_gen_ns(const CpCamV *m, uint32_t gen)
{
    uint64_t clocks = (uint64_t)(m->pipe_r[gen >> 2] & 0x3FFFFFF) + 1;

    return muldiv64(clocks, NANOSECONDS_PER_SECOND, CP_CAMV_CLK_HZ);
}

static uint32_t cp_camv_period_ns(const CpCamV *m)
{
    return cp_camv_gen_ns(m, CP_CAMV_GEN_OFF);
}

static bool cp_camv_enabled(const CpCamV *m)
{
    return m->pipe_r[CP_CAMV_GEN_OFF >> 2] & BIT(31);
}

/* Unit-0 counter +0xE0: FRC steps (cp-frc-2mhz) from the model's first run start [A]. */
static uint32_t cp_camv_counter(CpCamV *m, int64_t now)
{
    if (!m->origin_set) {
        m->origin_set = true;
        m->origin_ns = now;
    }
    return (uint32_t)((now - m->origin_ns) / cp_frc_unit_ns());
}

/* Level lines of unit 0 from the register words. */
static void cp_camv_update_lines(CpCamV *m)
{
    uint32_t frc = m->u0[0x04 >> 2] & m->u0[0x10 >> 2] & ~m->u0[0x0C >> 2] & 0xFF;
    uint32_t rtg = m->u0[0xF4 >> 2] & m->u0[0xF8 >> 2] & 0x3FF;

    qemu_set_irq(m->irq_frc, frc != 0);
    qemu_set_irq(m->irq_rtg, rtg != 0);
}

static void cp_camv_arm(CpCamV *m, int64_t now)
{
    m->last_period_ns = cp_camv_period_ns(m);
    m->next_ns = now + m->last_period_ns;
    timer_mod(m->tick_timer, m->next_ns);
}

/* One pulse on a unit-0 event input: set and latch every channel that selects it. */
static uint32_t cp_camv_input(CpCamV *m, uint32_t input, int64_t now)
{
    uint32_t hit = 0;
    int ch;

    for (ch = 0; ch < 8; ch++) {
        if ((m->u0[0x10 >> 2] & BIT(ch)) && m->u0[(0x40 >> 2) + ch] == input &&
            m->u0[(0x60 >> 2) + input] != 0) {
            hit |= BIT(ch);
            m->u0[(0x20 >> 2) + ch] = cp_camv_counter(m, now);     /* channel latch */
        }
    }
    m->u0[0x04 >> 2] |= hit;
    return hit;
}

static void cp_camv_dmy_tick(void *opaque)
{
    CpCamV *m = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t hit = cp_camv_input(m, CP_CAMV_DMY_INPUT, now);

    cp_camv_update_lines(m);
    m->dmy_ticks++;
    if (m->dmy_ticks <= 4 || m->dmy_ticks % 100 == 0) {
        error_printf("a6700-cp-camv-sync: dummy camera V %u at %" PRId64 " ns: input %u, "
                     "channels 0x%x set\n", m->dmy_ticks, now, CP_CAMV_DMY_INPUT, hit);
    }
}

/* At each camera V: the CDC dummy live view V follows OFST clocks later. */
static void cp_camv_dmy_arm(CpCamV *m, int64_t now)
{
    if (m->dmy && (m->pipe_r[CP_CAMV_DMY_OFF >> 2] & BIT(31)) &&
        m->pipe_r[CP_CAMV_DMY_SEL_OFF >> 2]) {
        timer_mod(m->dmy_timer, now + muldiv64(m->pipe_r[CP_CAMV_DMY_OFST_OFF >> 2],
                                               NANOSECONDS_PER_SECOND, CP_CAMV_CLK_HZ));
    }
}

static void cp_camv_tick(void *opaque)
{
    CpCamV *m = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t *cnt = &m->pipe_r[CP_CAMV_CNT_OFF >> 2];
    bool en = m->pipe_r[CP_CAMV_VFC_EN_OFF >> 2] & BIT(0);
    uint32_t hit;

    if (!cp_camv_enabled(m)) {
        return;                 /* disabled between arm and expiry: no pulse, no re-arm */
    }
    m->last_period_ns = cp_camv_period_ns(m);
    m->ticks++;
    if (en) {
        *cnt = (*cnt & 0xFF000000u) | ((*cnt + 1) & 0x00FFFFFFu);
        m->counted++;
    }
    hit = cp_camv_input(m, CP_CAMV_INPUT, now);
    cp_camv_dmy_arm(m, now);
    cp_camv_field = !cp_camv_field;         /* before the event handlers run */
    cp_camv_update_lines(m);
    if (cp_lens_v && cp_vphs) {
        cp_vphs_set_status(cp_vphs, CP_LENS_V_INPUT, now);
        a6700_lens_vd(cp_cev_frame_starts());
    }
    cp_cev_vsync(now, m->last_period_ns);   /* cp-camcore-events: no-op unless on and the sensor streams */
    if (m->ticks <= 8 || m->ticks % 100 == 0) {
        error_printf("a6700-cp-camv-sync: camera V %u at %" PRId64 " ns, period %u ns (MTG CAM0_1 "
                     "0x%08x): VFC_EN 0x%03x, VFC0 MAIN_L 0x%08x%s -> unit 0 input %u: channels "
                     "0x%x set, status 0x%x enable 0x%x mask 0x%x\n", m->ticks, now,
                     m->last_period_ns, m->pipe_r[CP_CAMV_GEN_OFF >> 2],
                     m->pipe_r[CP_CAMV_VFC_EN_OFF >> 2] & 0x3FF, *cnt,
                     en ? "" : " (VFC_EN bit 0 clear: not counted)", CP_CAMV_INPUT, hit,
                     m->u0[0x04 >> 2], m->u0[0x10 >> 2], m->u0[0x0C >> 2]);
    }
    m->next_ns += m->last_period_ns;
    if (m->next_ns <= now) {
        m->next_ns = now + m->last_period_ns;
    }
    timer_mod(m->tick_timer, m->next_ns);
}

static void cp_camv_rtg_rearm(CpCamV *m)
{
    int64_t next = 0;
    int ch;

    for (ch = 0; ch < CP_RTG_NCH; ch++) {
        if (m->rtg_deadline[ch] && (!next || m->rtg_deadline[ch] < next)) {
            next = m->rtg_deadline[ch];
        }
    }
    if (next) {
        timer_mod(m->rtg_timer, next);
    } else {
        timer_del(m->rtg_timer);
    }
}

static void cp_camv_rtg_fire(void *opaque)
{
    CpCamV *m = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int ch;

    for (ch = 0; ch < CP_RTG_NCH; ch++) {
        if (!m->rtg_deadline[ch] || m->rtg_deadline[ch] > now) {
            continue;
        }
        m->rtg_deadline[ch] = 0;
        m->u0[0xF4 >> 2] |= BIT(ch);
        m->rtg_fires++;
        if (m->rtg_fires <= 12 || m->rtg_fires % 200 == 0) {
            error_printf("a6700-cp-camv-sync: unit 0 timer %d expired (#%u) at %" PRId64
                         " ns, status 0x%x enable 0x%x\n", ch, m->rtg_fires, now,
                         m->u0[0xF4 >> 2], m->u0[0xF8 >> 2]);
        }
    }
    cp_camv_update_lines(m);
    cp_camv_rtg_rearm(m);
}

/* Called from cp_regs_write after the store (any CpRegs). */
static void cp_camv_written(const CpRegs *r, hwaddr word)
{
    CpCamV *m = cp_camv;
    int64_t now;

    if (!m) {
        return;
    }
    if (r->base == CP_MTG_PIPE_BASE) {
        if (word != CP_CAMV_GEN_OFF) {
            return;
        }
        if (cp_camv_enabled(m)) {
            if (!timer_pending(m->tick_timer)) {
                cp_camv_arm(m, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
                error_printf("a6700-cp-camv-sync: MTG CAM0_1 enabled (reg 0x%08x): camera V every "
                             "%u ns from %" PRId64 " ns\n", m->pipe_r[CP_CAMV_GEN_OFF >> 2],
                             m->last_period_ns, m->next_ns);
            }
        } else if (timer_pending(m->tick_timer)) {
            timer_del(m->tick_timer);
            error_printf("a6700-cp-camv-sync: MTG CAM0_1 disabled: camera V stopped\n");
        }
        return;
    }
    if (r->base != CP_FRC0_BASE) {
        return;
    }
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (word == 0x08) {                     /* status clear, write 1 to clear */
        m->u0[0x04 >> 2] &= ~m->u0[0x08 >> 2];
        cp_camv_update_lines(m);
    } else if (word == 0x0C || word == 0x10 || word == 0xF8) {
        cp_camv_update_lines(m);
    } else if (word == 0xFC) {              /* timer status clear, write 1 to clear */
        m->u0[0xF4 >> 2] &= ~m->u0[0xFC >> 2];
        cp_camv_update_lines(m);
    } else if (word >= 0x110 && word < 0x110 + 8 * CP_RTG_NCH && !((word - 0x110) & 7)) {
        int ch = (word - 0x110) >> 3;
        uint32_t mode = m->u0[word >> 2];
        uint32_t value = m->u0[(word + 4) >> 2];

        if (mode) {
            uint32_t cnt = cp_camv_counter(m, now);
            uint32_t delta = value - cnt;       /* compare match, modulo 2^32 us */

            m->rtg_deadline[ch] = m->origin_ns +
                                  ((now - m->origin_ns) / cp_frc_unit_ns() + delta) *
                                  cp_frc_unit_ns();
            if (m->rtg_deadline[ch] <= 0) {
                m->rtg_deadline[ch] = 1;        /* 0 means "not armed" */
            }
            if (m->rtg_fires < 12 || delta > 0x7FFFFFFFu) {
                error_printf("a6700-cp-camv-sync: unit 0 timer %d started: mode %u, compare %u, "
                             "counter %u (%s%u us)\n", ch, mode, value, cnt,
                             delta > 0x7FFFFFFFu ? "already passed by " : "in ",
                             delta > 0x7FFFFFFFu ? (uint32_t)-delta : delta);
            }
        } else {
            m->rtg_deadline[ch] = 0;
        }
        cp_camv_rtg_rearm(m);
    }
}

/* Called from cp_regs_read: the live unit-0 counter. */
static uint32_t cp_camv_counter_read(const CpRegs *r, hwaddr word, uint32_t v)
{
    if (cp_camv && r->base == CP_MTG_PIPE_BASE && word == CP_CAMV_STATUS_OFF) {
        return deposit32(v, CP_CAMV_FIELD_BIT, 1, cp_camv_field);
    }
    if(!cp_camv || r->base != CP_FRC0_BASE || word != 0xE0) {
        return v;
    }
    return cp_camv_counter(cp_camv, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static void cp_camv_vm_state(void *opaque, bool running, RunState state)
{
    CpCamV *m = opaque;
    static bool logged;

    if (!running) {
        return;
    }
    cp_camv_counter(m, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));  /* sets the origin once */
    if (!logged) {
        logged = true;
        error_printf("a6700-cp-camv-sync: run start: MTG CAM0_1 0x%08x, VFC_CONTROL 0x%08x VFC_EN "
                     "0x%08x VFC0 MAIN_L 0x%08x; unit 0 channel 0 select 0x%x, input %u control "
                     "0x%x, enable 0x%x mask 0x%x status 0x%x timer status 0x%x; camera V so far "
                     "%u, pulse timer %s\n", m->pipe_r[CP_CAMV_GEN_OFF >> 2],
                     m->pipe_r[0x1400 >> 2], m->pipe_r[CP_CAMV_VFC_EN_OFF >> 2],
                     m->pipe_r[CP_CAMV_CNT_OFF >> 2], m->u0[0x40 >> 2], CP_CAMV_INPUT,
                     m->u0[(0x60 >> 2) + CP_CAMV_INPUT], m->u0[0x10 >> 2], m->u0[0x0C >> 2],
                     m->u0[0x04 >> 2], m->u0[0xF4 >> 2], m->ticks,
                     timer_pending(m->tick_timer) ? "pending" : "not pending");
    }
    if (!timer_pending(m->tick_timer) && cp_camv_enabled(m)) {
        cp_camv_arm(m, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        error_printf("a6700-cp-camv-sync: enable (bit 31) found set at run/resume start: camera V "
                     "every %u ns from %" PRId64 " ns\n", m->last_period_ns, m->next_ns);
    }
    cp_camv_update_lines(m);
}

static void cp_camv_create(CpRegs *pipe, CpRegs *u0, DeviceState *gic, bool dmy)
{
    CpCamV *m = g_new0(CpCamV, 1);
    A6700SnapBlob *b;

    m->pipe_r = pipe->r;
    m->u0 = u0->r;
    m->irq_frc = qdev_get_gpio_in(gic, CP_FRC0_INTID - 32);
    m->irq_rtg = qdev_get_gpio_in(gic, CP_RTG0_INTID - 32);
    m->tick_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_camv_tick, m);
    m->rtg_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_camv_rtg_fire, m);
    m->dmy = dmy;
    m->dmy_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_camv_dmy_tick, m);
    b = a6700_snap_register("cp-camv-sync", 0, m, sizeof(*m));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCamV, pipe_r));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCamV, u0));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCamV, irq_frc));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCamV, irq_rtg));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCamV, tick_timer));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCamV, rtg_timer));
    a6700_snap_timer(b, m->tick_timer);
    a6700_snap_timer(b, m->rtg_timer);
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCamV, dmy));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCamV, dmy_timer));
    a6700_snap_timer(b, m->dmy_timer);
    cp_camv = m;
    qemu_add_vm_change_state_handler(cp_camv_vm_state, m);
    error_printf("sony-a6700-cp: cp-camv-sync=on (E9767): MTG CAM0_1 0xF5410888 (54 MHz [I]) -> "
                 "VFC0 0xF5411414[23:0] += 1 [I] and unit-0 event input %u [A] -> INTID 0x25; "
                 "unit-0 counter +0xE0 (FRC steps, free-running [A]), channel latch and compare "
                 "timers -> INTID 0x26; no other register or reply; "
                 "opt-in until verified\n", CP_CAMV_INPUT);
}

/* E9772 cp-lens-detect-open: defined with its contract next to the property accessors. */
#define CP_LENS_DETECT_RESET_HIGH "17.21"
/*
 * User-control idle levels (bv-controls.md; Backup map B GPIO records, act 1 = pressed when the line reads 0, the
 * same field as map A's C1 record whose live RDATA idles at 1): P17.9/10/12/18 MOVIE, C2, Fn, C3 [O polarity];
 * P17.6 AF-ON, 17.13 S1, 17.14 S2, 17.23 eye sensor (1 = no eye, real RAM) [I pins]; P7.18/P7.20 hinge contacts
 * open [I]. The hinge lines P7.19 and P11.20 and every other pin keep the reset level 0 (stowed, 0x71BC = 5).
 * Every pin is a P17 interrupt input of cp-gpioint or a plain port: the level is part of the reset state, so
 * cp-gpioint takes it as its first reference (no edge, no level output until the firmware configures it).
 */
#define CP_CTL_IDLE_HIGH "17.6,17.9,17.10,17.12,17.13,17.14,17.18,17.23,7.18,7.20"
#define CP_TOUCH_INT_IDLE "17.20,"      /* the touch controller's INT, only with cp-input */
#define CP_ASPI_READY_IDLE "17.4,"      /* Adam's SPI ready line, only with cp-aspi [A: pulled up before Adam drives it] */
static DeviceState *cp_ctl_gpio;        /* the CP a6700-gpio, for the cp-gpio-pin setter */
static bool cp_lens_detect_open;
static bool cp_lens;          /* cp-lens: a generic lens on the mount (hw/misc/a6700-lens.c) */
static bool cp_lens_mf;       /* cp-lens-mf: its AF/MF switch at MF */

/*
 * E9770 cp-mtg-ref-tick=on (opt-in, default off until verified): the MTG reference V ticks
 * INT_NO_MTG_REF_HD_X2 (INTID 0xCA) and INT_NO_MTG_REF_24_X2 (INTID 0xCD), the sources of SYS_EVENT
 * class 7 (event ids 7 and 8).  Contract (prism-research evidence E9770, cpapp-b.bin and the MMIO
 * table of run e9768-k1):
 *   [O] the firmware names the registers in its debug printers: MTG_REG_REF_DET +0x004,
 *       MTG_REG_REF_HD +0x008, MTG_REG_REF_24 +0x00C, MTG_REG_REF_SD +0x010.
 *   [O] the retail init (0x671C5E -> 0xB7B534 -> 0xB7B5FA) writes REF_HD = 1,801,799 / 1,799,999 /
 *       2,159,999 by video system and REF_24 = 2,252,249 / 2,249,999; run e9768-k1 holds
 *       REF_HD = 0x1B7E47 and REF_24 = 0x225DD9.  At 54 MHz these are the frame periods of 29.97 /
 *       30 / 25 Hz and 23.976 / 24 Hz, so the register is (frame period in clocks) - 1.
 *   [O] the ISR 0x1E396C takes the expected class-7 period from table 0xD02BE8: 16,666 us for
 *       REF_HD (60 Hz family), 20,000 us (50 Hz), 20,833 us for REF_24.  That is half the frame
 *       period above (900,900 clocks of 54 MHz = 16,683 us; 1,080,000 = 20,000; 1,126,125 =
 *       20,854): the "X2" of the interrupt names.
 *   [I] so INTID 0xCA fires every ((REF_HD & 0x3FFFFFF) + 1) / 2 clocks of 54 MHz and INTID 0xCD
 *       every ((REF_24 & 0x3FFFFFF) + 1) / 2 clocks, re-read at every tick.
 *   [O] the ISR reads VFC counter 9 (table 0xD02AFC row {9, 7, 8}: 0xF5411648 SUB, +4 MAIN_L) and
 *       expects MAIN_L[23:0] to advance by 1 per event (mismatch counter 0x16E74D4 + 4 * class).
 *   [A] VFC9 counts the reference that VFC_CONTROL bits 10:8 select ("sync_sel_refv", 0xB7A350):
 *       2 = REF_24, every other value = REF_HD; counted only while VFC_EN bit 9 is set.  The
 *       firmware writes 0 or 2 there (0x671D32); the meaning of the values is not named.
 *   [A] a reference runs while its period register is not zero.  No enable bit was found: the
 *       REF_DET fields ("sel", "auto_status", "freerun") are not decoded and are not used here.
 *       Whether the real block free-runs or follows an external reference input is [U].
 *   [A] one-shot pulse, edge trigger, as for INTID 251 (cp-mtg-recv-tick): the ISR acknowledges no
 *       register.
 * Nothing else is created: REF_SD, the SYN_REFHD generator +0x840, every status word and all memory
 * stay as they are, and there is no reply.  The blob "cp-mtg-ref" exists only with the option on.
 */
#define CP_REF_HD_OFF           0x008       /* MTG_REG_REF_HD */
#define CP_REF_24_OFF           0x00C       /* MTG_REG_REF_24 */
#define CP_REF_VFC_CTRL_OFF     0x1400      /* MTG_REG_VFC_CONTROL */
#define CP_REF_VFC_EN_OFF       0x1404      /* MTG_REG_VFC_EN */
#define CP_REF_CNT_OFF          0x164C      /* MTG VFC9 MAIN_L */
#define CP_REF_NSRC             2

static const struct {
    const char *name;
    hwaddr off;
    int intid;
} cp_ref_src[CP_REF_NSRC] = {
    { "REF_HD_X2", CP_REF_HD_OFF, 0xCA },
    { "REF_24_X2", CP_REF_24_OFF, 0xCD },
};

typedef struct CpMtgRef {
    uint32_t *pipe_r;                       /* cp-pipe storage words (keep) */
    GICState *gic;                          /* edge flag of the two INTIDs (keep) */
    qemu_irq irq[CP_REF_NSRC];              /* (keep) */
    QEMUTimer *tick_timer[CP_REF_NSRC];     /* (keep) */
    QEMUTimer *lower_timer[CP_REF_NSRC];    /* (keep) */
    int64_t next_ns[CP_REF_NSRC];           /* absolute deadline of the armed tick */
    uint32_t last_period_ns[CP_REF_NSRC];
    uint32_t ticks[CP_REF_NSRC];
    uint32_t counted;
} CpMtgRef;

static CpMtgRef *cp_ref;

static uint32_t cp_ref_period_ns(const CpMtgRef *m, int i)
{
    uint64_t clocks = ((uint64_t)(m->pipe_r[cp_ref_src[i].off >> 2] & 0x3FFFFFF) + 1) / 2;

    return muldiv64(clocks, NANOSECONDS_PER_SECOND, CP_MTG_CLK_HZ);
}

static bool cp_ref_enabled(const CpMtgRef *m, int i)
{
    return (m->pipe_r[cp_ref_src[i].off >> 2] & 0x3FFFFFF) > 1;
}

static void cp_ref_arm(CpMtgRef *m, int i, int64_t now)
{
    m->last_period_ns[i] = cp_ref_period_ns(m, i);
    m->next_ns[i] = now + m->last_period_ns[i];
    timer_mod(m->tick_timer[i], m->next_ns[i]);
}

static void cp_ref_tick(CpMtgRef *m, int i)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t *cnt = &m->pipe_r[CP_REF_CNT_OFF >> 2];
    uint32_t sel = (m->pipe_r[CP_REF_VFC_CTRL_OFF >> 2] >> 8) & 7;
    bool mine = (sel == 2) == (i == 1);
    bool en = m->pipe_r[CP_REF_VFC_EN_OFF >> 2] & BIT(9);
    int intid = cp_ref_src[i].intid;

    if (!cp_ref_enabled(m, i)) {
        return;                 /* period cleared between arm and expiry: no tick, no re-arm */
    }
    m->last_period_ns[i] = cp_ref_period_ns(m, i);
    m->ticks[i]++;
    if (mine && en) {
        *cnt = (*cnt & 0xFF000000u) | ((*cnt + 1) & 0x00FFFFFFu);
        m->counted++;
    }
    qemu_set_irq(m->irq[i], 1);
    timer_mod(m->lower_timer[i], now + MIN(CP_MTG_HOLD_NS, (int64_t)m->last_period_ns[i] / 2));
    if (m->ticks[i] <= 8 || m->ticks[i] % 100 == 0) {
        const gic_irq_state *st = &m->gic->irq_state[intid];

        error_printf("a6700-cp-mtg-ref: %s tick %u at %" PRId64 " ns, period %u ns (reg 0x%08x): "
                     "VFC_CONTROL 0x%08x (refv sel %u) VFC_EN 0x%03x, VFC9 MAIN_L 0x%08x%s -> "
                     "INTID 0x%X: gic enabled=0x%x pending=0x%x active=0x%x edge=%d\n",
                     cp_ref_src[i].name, m->ticks[i], now, m->last_period_ns[i],
                     m->pipe_r[cp_ref_src[i].off >> 2], m->pipe_r[CP_REF_VFC_CTRL_OFF >> 2], sel,
                     m->pipe_r[CP_REF_VFC_EN_OFF >> 2] & 0x3FF, *cnt,
                     !mine ? " (not the selected reference: not counted)"
                           : en ? "" : " (VFC_EN bit 9 clear: not counted)",
                     intid, st->enabled, st->pending, st->active, st->edge_trigger);
    }
    m->next_ns[i] += m->last_period_ns[i];
    if (m->next_ns[i] <= now) {
        m->next_ns[i] = now + m->last_period_ns[i];
    }
    timer_mod(m->tick_timer[i], m->next_ns[i]);
}

static void cp_ref_tick_hd(void *opaque)
{
    cp_ref_tick(opaque, 0);
}

static void cp_ref_tick_24(void *opaque)
{
    cp_ref_tick(opaque, 1);
}

static void cp_ref_lower_hd(void *opaque)
{
    qemu_set_irq(((CpMtgRef *)opaque)->irq[0], 0);
}

static void cp_ref_lower_24(void *opaque)
{
    qemu_set_irq(((CpMtgRef *)opaque)->irq[1], 0);
}

/* Called from cp_regs_write after the store; only the two period words matter. */
static void cp_ref_written(const CpRegs *r, hwaddr word)
{
    CpMtgRef *m = cp_ref;
    int i;

    if (!m || r->base != CP_MTG_PIPE_BASE) {
        return;
    }
    for (i = 0; i < CP_REF_NSRC; i++) {
        if (word != cp_ref_src[i].off) {
            continue;
        }
        if (cp_ref_enabled(m, i)) {
            if (!timer_pending(m->tick_timer[i])) {
                cp_ref_arm(m, i, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
                error_printf("a6700-cp-mtg-ref: guest wrote %s period (reg 0x%08x): tick every %u "
                             "ns from %" PRId64 " ns\n", cp_ref_src[i].name,
                             m->pipe_r[word >> 2], m->last_period_ns[i], m->next_ns[i]);
            }
        } else if (timer_pending(m->tick_timer[i])) {
            timer_del(m->tick_timer[i]);
            timer_del(m->lower_timer[i]);
            qemu_set_irq(m->irq[i], 0);
            error_printf("a6700-cp-mtg-ref: guest cleared the %s period: tick stopped\n",
                         cp_ref_src[i].name);
        }
    }
}

/* Run start (cold, rung load or resume): GIC inputs to edge, timers re-derived when not pending. */
static void cp_ref_vm_state(void *opaque, bool running, RunState state)
{
    CpMtgRef *m = opaque;
    int i;

    if (!running) {
        return;
    }
    for (i = 0; i < CP_REF_NSRC; i++) {
        int intid = cp_ref_src[i].intid;

        if (!m->gic->irq_state[intid].edge_trigger) {
            m->gic->irq_state[intid].edge_trigger = true;
            error_printf("a6700-cp-mtg-ref: [A] GIC INTID 0x%X set to edge trigger\n", intid);
        }
        if (!timer_pending(m->tick_timer[i]) && cp_ref_enabled(m, i)) {
            cp_ref_arm(m, i, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
            error_printf("a6700-cp-mtg-ref: run start: %s period found set (reg 0x%08x): tick "
                         "every %u ns from %" PRId64 " ns; gic enabled=0x%x\n", cp_ref_src[i].name,
                         m->pipe_r[cp_ref_src[i].off >> 2], m->last_period_ns[i], m->next_ns[i],
                         m->gic->irq_state[intid].enabled);
        }
    }
}

static void cp_mtg_ref_create(CpRegs *pipe, DeviceState *gic)
{
    CpMtgRef *m = g_new0(CpMtgRef, 1);
    A6700SnapBlob *b;
    int i;

    m->pipe_r = pipe->r;
    m->gic = ARM_GIC_COMMON(gic);
    m->tick_timer[0] = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_ref_tick_hd, m);
    m->tick_timer[1] = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_ref_tick_24, m);
    m->lower_timer[0] = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_ref_lower_hd, m);
    m->lower_timer[1] = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_ref_lower_24, m);
    b = a6700_snap_register("cp-mtg-ref", 0, m, sizeof(*m));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpMtgRef, pipe_r));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpMtgRef, gic));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpMtgRef, irq));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpMtgRef, tick_timer));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpMtgRef, lower_timer));
    for (i = 0; i < CP_REF_NSRC; i++) {
        m->irq[i] = qdev_get_gpio_in(gic, cp_ref_src[i].intid - 32);
        a6700_snap_timer(b, m->tick_timer[i]);
        a6700_snap_timer(b, m->lower_timer[i]);
    }
    cp_ref = m;
    qemu_add_vm_change_state_handler(cp_ref_vm_state, m);
    error_printf("sony-a6700-cp: cp-mtg-ref-tick=on (E9770): MTG REF_HD 0xF5410008 / REF_24 "
                 "0xF541000C, half the frame period in 54 MHz clocks [I] -> INTID 0xCA / 0xCD "
                 "(edge [A]); VFC9 0xF541164C[23:0] += 1 on the selected reference [A]; free-running "
                 "while the period is set [A]; no other register or reply; opt-in until "
                 "verified\n");
}

/*
 * E9634 cp-evr-diag-pulse=<input> with cp-evr-diag-period-ns=<ns>: DIAGNOSTIC STAND-IN, NOT A
 * HARDWARE MODEL.  Default off (-1); no default, preset or rung sets it.  It pulses one unit-2
 * event input with a fixed period, through the cp-vph-sync status path (cp_vphs_set_status: the
 * armed channels that select the input get their status bit, INTID 0x29 follows the level, the
 * firmware clears the bit by writing +0x08).  The source of a real pulse is unknown ([U], E9626),
 * so the period and the input are the experimenter's, and no result obtained with it is fidelity.
 * The blob "cp-evr-diag" exists only with the option on, so the default vmstate is unchanged.
 */
typedef struct CpEvrDiag {
    CpVphSync *vph;            /* keep: shared unit-2 status path */
    QEMUTimer *timer;          /* keep */
    uint32_t input;
    uint32_t period_ns;
    uint32_t pulses;
    int64_t next_ns;           /* absolute deadline of the next pulse */
} CpEvrDiag;

static void cp_evr_diag_tick(void *opaque)
{
    CpEvrDiag *d = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t hit;

    hit = cp_vphs_set_status(d->vph, d->input, now);
    d->pulses++;
    if (d->pulses <= 3 || d->pulses % 1000 == 0) {
        char gv[160];

        cp_vphs_gic_view(d->vph, CP_FRC2_INTID, gv, sizeof(gv));
        error_printf("a6700-cp-evr-diag [DIAGNOSTIC STAND-IN]: pulse %u at %" PRId64 " ns -> "
                     "unit 2 input %u: channels 0x%x set, status 0x%x enable 0x%x; INTID 0x29 "
                     "%s\n", d->pulses, now, d->input, hit, d->vph->u2[0x04 >> 2],
                     d->vph->u2[0x10 >> 2], gv);
    }
    d->next_ns += d->period_ns;
    if (d->next_ns <= now) {
        d->next_ns = now + d->period_ns;
    }
    timer_mod(d->timer, d->next_ns);
}

static void cp_evr_diag_vm_state(void *opaque, bool running, RunState state)
{
    CpEvrDiag *d = opaque;

    if (!running || timer_pending(d->timer)) {
        return;
    }
    d->next_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + d->period_ns;
    timer_mod(d->timer, d->next_ns);
    error_printf("a6700-cp-evr-diag [DIAGNOSTIC STAND-IN]: unit 2 input %u pulsed every %u ns "
                 "from %" PRId64 " ns (pulses so far %u)\n", d->input, d->period_ns,
                 d->next_ns, d->pulses);
}

static void cp_evr_diag_create(CpVphSync *vph, uint32_t input, uint32_t period_ns)
{
    CpEvrDiag *d = g_new0(CpEvrDiag, 1);
    A6700SnapBlob *b;

    d->vph = vph;
    d->input = input;
    d->period_ns = period_ns;
    d->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_evr_diag_tick, d);
    b = a6700_snap_register("cp-evr-diag", 0, d, sizeof(*d));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpEvrDiag, vph));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpEvrDiag, timer));
    a6700_snap_timer(b, d->timer);
    qemu_add_vm_change_state_handler(cp_evr_diag_vm_state, d);
    error_printf("sony-a6700-cp: cp-evr-diag-pulse=%u DIAGNOSTIC STAND-IN (E9634, not a hardware "
                 "model): unit-2 event input %u pulsed every %u ns through the cp-vph-sync status "
                 "path; default off, never set by a preset\n", input, input, period_ns);
}

/*
 * [O] SCU PLL0..PLL7 range. The CP code (0xb589b2..0xb58a9c) reads a word here,
 * ORs bit 27 and writes it back, then polls bit 24; the main machine's av-cam
 * 0x12a2330 does the same at +0x0. Because the guest read-modify-writes these
 * words, they are plain storage, not the SET/CLR aliases of the surrounding
 * clock groups. No PLL/VCO is modelled: a requested PLL reports lock (bit 24)
 * on the next read. This is a readiness contract only, not a clock rate.
 */
static bool cp_is_scu_pll(hwaddr abs)
{
    return abs >= 0xF1388100 && abs < 0xF1388120;
}

/*
 * E9599 hardware-gap models (all opt-in, default off, set from the machine
 * properties; file-scope state only, so CpRegs and the snapshot layout are
 * unchanged). Behaviour is derived from the firmware's own register accesses
 * (docs/a6700-cp/cp-map/contracts, notes/e9599/cp_gaps.md); nothing here
 * replies for the firmware or invents data, and every unevidenced choice is [A].
 *
 *  cp-hs-latch: 0xF48081E0 (fn 0xA46F5A writes 1, then spins while the whole
 *    word reads 1, then reads the latched words +0x1E4/+0x1E8/+0x1EC). [A]
 *    The strobe self-clears immediately; the latched words stay plain storage.
 *  cp-prc-ports: map 0xF35A1000 (PRC0 AIC port page, fn 0x0079A0C8 stop wait)
 *    as plain storage; [A] bit 31 (busy) of the secondary words +0x204/+0x284
 *    reads 0 once bit 30 (stop request) was written; no engine sets it.
 *  cp-scu-cmd: SCU command block 0xF1388F40..F5F (fn 0xBEF642), which the
 *    16-byte SET/CLR rule mis-aliases. +0xF48 is a write-1-to-clear status
 *    [A]: after the write of 0x101 it reads 0, the "go" write (+0xF50 bit 0)
 *    completes at once and sets bit 0 (bit 8 stays clear), which is the exit
 *    value (v & 0x101) == 1 of the poll at 0xBEF680. The go also puts the mode
 *    of +0xF54 into the status +0xF58 [I] (0xBEF694 reads it). Other words are
 *    plain.
 *  cp-adc-irq: ADC0/1 (0xF1040000/0xF1041000, INTID 452/453; halfword regs):
 *    +0x04 bit 0 = start, [A] completes at once: it self-clears and sets the
 *    status bit 0 of +0x0C (read-only); +0x0C bit 4 (write 1) clears the
 *    status (ISR 0xBD8EA0 reads bit 0, then 0xBD8BE0 sets bit 4); the GIC
 *    line is level = status bit 0 AND enable bit 8 of +0x0C. Result data
 *    registers (+0x14..) stay plain storage (no value is invented).
 */
static bool cp_gap_hs_latch, cp_gap_prc_ports, cp_gap_scu_cmd, cp_gap_adc_irq;
static qemu_irq cp_gap_adc_line[2];

static void cp_gap_adc_update(CpRegs *s)
{
    unsigned ch = (s->base >> 12) & 1;
    uint32_t c = s->r[0x0C >> 2];

    if (cp_gap_adc_line[ch]) {
        qemu_set_irq(cp_gap_adc_line[ch], (c & 1) && (c & BIT(8)));
    }
}

/* Returns true when the word was stored here (the generic path must not store). */
static bool cp_gap_write(CpRegs *s, hwaddr word, uint32_t v)
{
    hwaddr abs = s->base + word;

    if (cp_gap_hs_latch && abs == 0xF48081E0) {
        s->r[word >> 2] = v & ~1u;
        return true;
    }
    if (cp_gap_prc_ports && s->base == 0xF35A1000 && (word == 0x204 || word == 0x284)) {
        s->r[word >> 2] = (v & BIT(30)) ? (v & ~BIT(31)) : v;
        return true;
    }
    if (cp_gap_scu_cmd && abs >= 0xF1388F40 && abs < 0xF1388F60) {
        if (abs == 0xF1388F48) {
            s->r[word >> 2] &= ~v;
        } else {
            s->r[word >> 2] = v;
            if (abs == 0xF1388F50 && (v & 1)) {
                s->r[(0xF48) >> 2] |= 1;
                /* [I] +0xF58 then reports the new mode of +0xF54: the CP polls it (0xBEF694) until it matches. */
                s->r[0xF58 >> 2] = s->r[0xF54 >> 2] & 0xFF;
            }
        }
        return true;
    }
    if (cp_gap_adc_irq && (s->base == 0xF1040000 || s->base == 0xF1041000) &&
        (word == 0x04 || word == 0x0C)) {
        uint32_t st = s->r[0x0C >> 2] & 1;

        if (word == 0x04) {
            if (v & 1) {
                v &= ~1u;
                st = 1;
            }
            s->r[0x04 >> 2] = v;
        } else {
            if (v & 0x10) {
                st = 0;
            }
            v = (v & ~0x11u) | st;
        }
        if (word == 0x04) {
            s->r[0x0C >> 2] = (s->r[0x0C >> 2] & ~1u) | st;
        } else {
            s->r[0x0C >> 2] = v;
        }
        cp_gap_adc_update(s);
        return true;
    }
    return false;
}

/*
 * cp-vfxmix=on (default on, section 10 of AGENTS.md; =off is the flag-off control): the three VFXMIX
 * plane mixers 0xF5540000 + n * 0x10000 (n = 0..2; VDF VfxmixExecutorDevPanel/DevEvf/DevHdmi), the
 * block that ddl_VfxmixTransferStart (0xB93850) programs.  Driver: ddl_Vfxmix* 0xB93336..0xB944E6
 * (strings "[VDF]S_Vfxmix", "dgis_VfxmixAifSetDmaSize"), first reached by the E-bl-ap run at the
 * write 0xF5541004 = 0x180 (pc 0xB93392).  Contract from cpapp-b.bin (E9480 section 4 is the
 * static decode; the rest was decoded for this model):
 *   [O] mixer registers +0x1004, +0x107C, +0x1080, +0x10B8, +0x1100, +0x1118 (fields: E9480 table;
 *       0xB9335A/0xB9342C/0xB93492/0xB93560 write, each store is read back and shadowed in
 *       0x019C9F44/0x019B FD8C, a posting read): no read-modify-write of hardware state, plain
 *       storage here.  The blend itself is [U].
 *   [O] three AIC ports per unit (table 0x010E391C, stride 12, idx 0xBE..0xC6): R0 +0x200, R1 +0x280,
 *       W0 +0x380.  Port +0x00 bit 0 = GO and busy (set 0xB44A36, read 0xB44AAA, cleared by the stop
 *       0xB44AD4), GO is refused with -3 while busy (0xB4568C); +0x04 bit 31 = a second busy
 *       (0xB44B0A, six reads in 0xB942D0), +0x28..+0x44 and +0x60 = the DMA descriptor
 *       (0xB4499A, 0xB45370, 0xB4557A): plain storage here, the address and size are not used.
 *   [O] unit +0x00 = port status, one nibble per port (R0 nibble 0, R1 nibble 1, W0 nibble 3; unit
 *       word at table word 0, nibble = byte +9).  The ISR 0x76+n (0xB93C80 -> 0xB9443C) writes 7 to
 *       R0/R1 and 6 to W0, tests bit 0 of the W0 nibble (0xB4554E) and writes 1: the write must clear
 *       only the written bits, i.e. write-1-to-clear [I]; bit 0 = port done [I], bits 1/2 = errors [U]
 *       (never set).  +0x10 and +0x18 (written 3 by the generic AIC open 0xB450C0 only) are plain.
 *   [O] interrupts: INTID 0x76+n "VFXMIX n" (handler 0xB93C7B/0xB93E01/0xB93E07) = transfer done,
 *       enabled by 0xB9374E (OS ena_int 0x5D8B90); INTID 0xEF+n "INT_NO_XSYNC_VFXMIXn" (handler
 *       0xB93E0D/75/7B, INTNO 0x00E8C12C + 0x1C n, word 6 = 2) = the frame sync at which the armed
 *       transfer is started: 0xB93E12 sets state 3 and does GO on the enabled ports (0xB943A6).
 *       The sync ISR acknowledges no register.
 *   [A] done line = W0 nibble bit 0, level (not gated by +0x10/+0x18: the VFXMIX driver never writes
 *       them); GO completes after a fixed 1 ms of virtual time (a frame is 16.7 ms); completion sets
 *       bit 0 of the nibble of every port whose GO bit is still set and clears that GO bit.
 *   [I] sync source = MTG_REG_SYN_VFXMIXn at cp-pipe 0xF5410940 + 0x10 n (strings MTG_REG_SYN_VFXMIXn_*,
 *       enable 0xB80E84 bit 31, period 0xB80EE4 bits 25:0, the VPH_PNL layout of cp-vph-sync): one
 *       pulse per ((reg & 0x3FFFFFF) + 1) clocks of 54 MHz while bit 31 is set and the period field is
 *       not 0; [A] edge trigger set on the GIC input at run start (as INTID 251), pulse 1 ms.
 * Pixels (this model): when the transfer completes (1 ms [A] after the first GO, inside one frame) the
 * ports that are in GO are read from guest memory and W0 is written; nothing else produces output.
 *   [O] port geometry: +0x18 bits 9:8 address space, +0x20 start, +0x24 bytes per line, +0x28 gap, +0x2c
 *       lines - 1 (see CpAicPort); space 0 and 3 are CP physical memory, other spaces fail by name.
 *   [O] real camera RAM (20261213) for the executor parameter copy and the shadows 0x019C9F48/54: the panel and
 *       EVF units run effect 0x10000 with R0, R1 and W0 all 640x480, 16 bpp (layer format 2), R0/R1 in CP DDR
 *       (the two OSD surfaces) and W0 in the loader eSRAM window; shadows +0x1080 = 0x130011, +0x1100 = 0x1020016B.
 *   [I] +0x1080 bits 2:0 / 6:4 = format code of R0 / R1 (1 = 16 bpp 4:4:4:4), bits 17:16 = format code of W0
 *       (1 or 3 = the same 16 bpp layout; the real value is 3), from the driver writing them (0xB9342C) beside
 *       the layer formats; +0x1100 = 0x1020016B is the one mode that the observed state shows (blend of both
 *       readers); any other value is an undecoded mode.
 *   [A] pixel = little-endian 16 bit, R 15:12, G 11:8, B 7:4, A 3:0 (the GPE draw layout); R1 is the upper
 *       layer, straight alpha "over"; one enabled reader is copied.  The meaning of +0x1004, +0x107C and
 *       +0x10B8 is [U] and has no effect.
 *   A transfer whose mode, format, geometry or address space is not decoded, or whose memory is not backed,
 *   is logged once by name, writes nothing, clears GO and sets error bit 1 of the W0 nibble (no done
 *   interrupt).  A GO without W0 or without a reader stays busy.  The +0x04 busy bit is not modelled.
 *   State: register words (cp-regs sections) plus the blob "cp-vfxmix"; the plane cache is file scope.
 */
#define CP_VFX_BASE             0xF5540000ULL
#define CP_VFX_STRIDE           0x10000ULL
#define CP_VFX_N                3
#define CP_VFX_SIZE             0x2000
#define CP_VFX_DONE_INTID       0x76
#define CP_VFX_XSYNC_INTID      0xEF
#define CP_VFX_MTG_OFF          0x940
#define CP_VFX_MTG_STEP         0x10
#define CP_VFX_BUSY_NS          1000000LL   /* [A] */
#define CP_VFX_HOLD_NS          1000000LL   /* [A] sync pulse width */

static const struct { hwaddr off; unsigned shift; const char *name; } cp_vfx_port[3] = {
    { 0x200, 0, "R0" }, { 0x280, 4, "R1" }, { 0x380, 12, "W0" },
};

typedef struct CpVfx {
    CpRegs *unit[CP_VFX_N];         /* (keep) */
    uint32_t *pipe_r;               /* cp-pipe storage words (keep) */
    qemu_irq done[CP_VFX_N];        /* (keep) */
    qemu_irq xsync[CP_VFX_N];       /* (keep) */
    GICState *gic;                  /* (keep) */
    QEMUTimer *busy_timer[CP_VFX_N];    /* (keep) */
    QEMUTimer *xs_timer[CP_VFX_N];      /* (keep) */
    QEMUTimer *xs_lower[CP_VFX_N];      /* (keep) */
    int64_t xs_next[CP_VFX_N];
    uint32_t starts[CP_VFX_N];
    uint32_t dones[CP_VFX_N];
    uint32_t xs_ticks[CP_VFX_N];
} CpVfx;

static CpVfx *cp_vfx;

static MemoryRegion *cp_create_regs(MemoryRegion *sysmem, const char *name,
                                    hwaddr base, hwaddr size, bool setclr);

static uint32_t cp_vfx_xs_reg(const CpVfx *m, unsigned n)
{
    return m->pipe_r[(CP_VFX_MTG_OFF + CP_VFX_MTG_STEP * n) >> 2];
}

static bool cp_vfx_xs_enabled(const CpVfx *m, unsigned n)
{
    uint32_t reg = cp_vfx_xs_reg(m, n);

    return (reg & BIT(31)) && (reg & 0x3FFFFFF);
}

static int64_t cp_vfx_xs_period_ns(const CpVfx *m, unsigned n)
{
    uint64_t clocks = (uint64_t)(cp_vfx_xs_reg(m, n) & 0x3FFFFFF) + 1;

    return muldiv64(clocks, NANOSECONDS_PER_SECOND, CP_MTG_CLK_HZ);
}

static void cp_vfx_line(CpVfx *m, unsigned n)
{
    qemu_set_irq(m->done[n], (m->unit[n]->r[0] >> cp_vfx_port[2].shift) & 1);
}

#define CP_VFX_MODE_WORD        (0x1100 >> 2)
#define CP_VFX_FMT_WORD         (0x1080 >> 2)
#define CP_VFX_MODE_BLEND       0x1020016BU     /* [I] observed +0x1100 of the panel/EVF units */

static uint64_t cp_vfx_px_done;

/* Straight-alpha "over" of two 16 bit R4G4B4A4 pixels. */
static uint16_t cp_vfx_over(uint16_t top, uint16_t bot)
{
    unsigned ta = top & 15, ba = bot & 15, ia = 15 - ta;
    unsigned den = ta * 15 + ba * ia;
    unsigned c[3];

    if (ta == 15) {
        return top;
    }
    if (!den) {
        return 0;
    }
    for (unsigned i = 0; i < 3; i++) {
        unsigned sh = 12 - 4 * i;

        c[i] = (((top >> sh) & 15) * ta * 15 + ((bot >> sh) & 15) * ba * ia + den / 2) / den;
    }
    return (uint16_t)((c[0] << 12) | (c[1] << 8) | (c[2] << 4) | ((den + 7) / 15));
}

/* One named log line per distinct refusal (file scope: 32 remembered). */
static void cp_vfx_refuse(unsigned n, const char *what, uint32_t value)
{
    static struct { const char *what; uint32_t value; } seen[32];
    static unsigned count;

    for (unsigned i = 0; i < count; i++) {
        if (seen[i].what == what && seen[i].value == value) {
            return;
        }
    }
    if (count < ARRAY_SIZE(seen)) {
        seen[count].what = what;
        seen[count].value = value;
        count++;
    }
    error_printf("a6700-cp-vfxmix: unit %u transfer refused, not decoded: %s 0x%08x (nothing written, "
                 "W0 error bit set)\n", n, what, value);
}

/* The mixer's work for unit n with the ports in goes (bit p = port p in GO). NULL = W0 written. */
static const char *cp_vfx_run(CpVfx *m, unsigned n, unsigned goes, uint32_t *value)
{
    CpRegs *u = m->unit[n];
    uint32_t fmt = u->r[CP_VFX_FMT_WORD], mode = u->r[CP_VFX_MODE_WORD];
    CpAicPort p[3];
    unsigned readers[2], nr = 0;
    size_t bytes;
    uint8_t *in[2], *out;
    const char *why;

    for (unsigned i = 0; i < 3; i++) {
        cp_aic_port_get(&u->r[cp_vfx_port[i].off >> 2], &p[i]);
    }
    *value = mode;
    if (mode != CP_VFX_MODE_BLEND) {
        return "mode register +0x1100";
    }
    for (unsigned i = 0; i < 2; i++) {
        if (goes & (1u << i)) {
            *value = fmt;
            if (((fmt >> (4 * i)) & 7) != 1) {
                return "reader format code in +0x1080";
            }
            readers[nr++] = i;
        }
    }
    *value = fmt;
    if (((fmt >> 16) & 3) != 1 && ((fmt >> 16) & 3) != 3) {
        return "writer format code in +0x1080";
    }
    *value = p[2].lb;
    if ((p[2].lb & 1) || !p[2].lb) {
        return "W0 line size";
    }
    for (unsigned k = 0; k < nr; k++) {
        if (p[readers[k]].lb != p[2].lb || p[readers[k]].lines != p[2].lines) {
            *value = p[readers[k]].lb;
            return "reader size differs from W0";
        }
    }
    bytes = (size_t)p[2].lb * p[2].lines;
    if (cp_aic_check(&p[2])) {
        return cp_aic_check(&p[2]);
    }
    in[0] = g_malloc(bytes);
    in[1] = g_malloc(bytes);
    out = g_malloc(bytes);
    for (unsigned k = 0; k < nr; k++) {
        why = cp_aic_plane_rw(&p[readers[k]], in[k], false);
        if (why) {
            *value = p[readers[k]].lo;
            goto out;
        }
    }
    if (nr == 1) {
        memcpy(out, in[0], bytes);
    } else {
        for (size_t i = 0; i < bytes; i += 2) {
            stw_le_p(out + i, cp_vfx_over(lduw_le_p(in[1] + i), lduw_le_p(in[0] + i)));
        }
    }
    why = cp_aic_plane_rw(&p[2], out, true);
    if (why) {
        *value = p[2].lo;
    } else {
        cp_vfx_px_done++;
    }
out:
    g_free(in[0]);
    g_free(in[1]);
    g_free(out);
    return why;
}

static void cp_vfx_done(void *opaque)
{
    CpVfx *m = opaque;
    unsigned n;

    for (n = 0; n < CP_VFX_N; n++) {
        CpRegs *u = m->unit[n];
        unsigned done = 0, goes = 0;

        if (timer_pending(m->busy_timer[n])) {
            continue;
        }
        for (unsigned p = 0; p < 3; p++) {
            goes |= (u->r[cp_vfx_port[p].off >> 2] & 1) << p;
        }
        if (!(goes & 4) || !(goes & 3)) {
            continue;           /* a reader without W0 or W0 without a reader waits for the other port */
        }
        {
            uint32_t value = 0;
            const char *why = cp_vfx_run(m, n, goes, &value);

            if (why) {
                cp_vfx_refuse(n, why, value);
                for (unsigned p = 0; p < 3; p++) {
                    u->r[cp_vfx_port[p].off >> 2] &= ~1u;
                }
                u->r[0] |= 2u << cp_vfx_port[2].shift;      /* [A] W0 nibble bit 1 = error */
                continue;
            }
        }
        for (unsigned p = 0; p < 3; p++) {
            uint32_t *w = &u->r[cp_vfx_port[p].off >> 2];

            if (*w & 1) {
                *w &= ~1u;
                u->r[0] |= 1u << cp_vfx_port[p].shift;
                done++;
            }
        }
        if (done) {
            m->dones[n]++;
            if (m->dones[n] <= 8 || m->dones[n] % 100 == 0) {
                error_printf("a6700-cp-vfxmix: unit %u transfer #%u done (%u ports, W0 written %" PRIu64
                             ") status 0x%08x -> INTID %d\n", n, m->dones[n], done,
                             cp_vfx_px_done, u->r[0], CP_VFX_DONE_INTID + n);
            }
            cp_vfx_line(m, n);
        }
    }
}

static void cp_vfx_xs_lower(void *opaque)
{
    CpVfx *m = opaque;

    for (unsigned n = 0; n < CP_VFX_N; n++) {
        if (!timer_pending(m->xs_lower[n])) {
            qemu_set_irq(m->xsync[n], 0);
        }
    }
}

static void cp_vfx_xs_tick(void *opaque)
{
    CpVfx *m = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    for (unsigned n = 0; n < CP_VFX_N; n++) {
        int64_t period;

        if (timer_pending(m->xs_timer[n]) || m->xs_next[n] == 0 || m->xs_next[n] > now) {
            continue;
        }
        if (!cp_vfx_xs_enabled(m, n)) {
            m->xs_next[n] = 0;
            continue;
        }
        period = cp_vfx_xs_period_ns(m, n);
        m->xs_ticks[n]++;
        qemu_set_irq(m->xsync[n], 1);
        timer_mod(m->xs_lower[n], now + MIN(CP_VFX_HOLD_NS, period / 2));
        if (m->xs_ticks[n] <= 4 || m->xs_ticks[n] % 600 == 0) {
            error_printf("a6700-cp-vfxmix: unit %u sync tick %u at %" PRId64 " ns, period %" PRId64
                         " ns -> INTID %d\n", n, m->xs_ticks[n], now, period,
                         CP_VFX_XSYNC_INTID + n);
        }
        m->xs_next[n] += period;
        if (m->xs_next[n] <= now) {
            m->xs_next[n] = now + period;
        }
        timer_mod(m->xs_timer[n], m->xs_next[n]);
    }
}

/* One timer callback per unit would need a unit argument; the three units share this dispatcher. */
static void cp_vfx_xs_arm(CpVfx *m, unsigned n, int64_t now)
{
    m->xs_next[n] = now + cp_vfx_xs_period_ns(m, n);
    timer_mod(m->xs_timer[n], m->xs_next[n]);
}

static void cp_vfx_xs_update(CpVfx *m, unsigned n)
{
    if (cp_vfx_xs_enabled(m, n)) {
        if (!timer_pending(m->xs_timer[n])) {
            cp_vfx_xs_arm(m, n, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
            error_printf("a6700-cp-vfxmix: unit %u sync enabled (MTG reg 0x%08x): pulse every "
                         "%" PRId64 " ns\n", n, cp_vfx_xs_reg(m, n), cp_vfx_xs_period_ns(m, n));
        }
    } else if (timer_pending(m->xs_timer[n])) {
        timer_del(m->xs_timer[n]);
        m->xs_next[n] = 0;
        error_printf("a6700-cp-vfxmix: unit %u sync stopped (MTG reg 0x%08x)\n", n,
                     cp_vfx_xs_reg(m, n));
    }
}

/* Pre-store hook of cp_regs_write: true when the word was stored here. */
static bool cp_vfx_write(CpRegs *s, hwaddr word, uint32_t v)
{
    CpVfx *m = cp_vfx;
    unsigned n;

    if (!m) {
        return false;
    }
    if (s->base == CP_MTG_PIPE_BASE) {
        if (word >= CP_VFX_MTG_OFF && word < CP_VFX_MTG_OFF + CP_VFX_MTG_STEP * CP_VFX_N &&
            ((word - CP_VFX_MTG_OFF) % CP_VFX_MTG_STEP) == 0) {
            s->r[word >> 2] = v;
            cp_vfx_xs_update(m, (word - CP_VFX_MTG_OFF) / CP_VFX_MTG_STEP);
            return true;
        }
        return false;
    }
    if (s->base < CP_VFX_BASE || s->base >= CP_VFX_BASE + CP_VFX_STRIDE * CP_VFX_N) {
        return false;
    }
    n = (s->base - CP_VFX_BASE) / CP_VFX_STRIDE;
    if (word == 0) {
        s->r[0] &= ~v;                      /* W1C status nibbles [I] */
        cp_vfx_line(m, n);
        return true;
    }
    for (unsigned p = 0; p < 3; p++) {
        if (word == cp_vfx_port[p].off) {
            uint32_t old = s->r[word >> 2];

            s->r[word >> 2] = v;
            if (v & 1) {
                if (!(old & 1)) {
                    m->starts[n]++;
                }
                if (!(old & 1) && (m->starts[n] <= 12 || m->starts[n] % 100 == 0)) {
                    CpAicPort g;

                    cp_aic_port_get(&s->r[word >> 2], &g);
                    error_printf("a6700-cp-vfxmix: unit %u port %s GO (start #%u): space %u addr 0x%08x "
                                 "line %u bytes x %u lines gap %d; +0x1080 0x%08x +0x1100 0x%08x "
                                 "+0x1004 0x%08x +0x107c 0x%08x +0x10b8 0x%08x\n", n,
                                 cp_vfx_port[p].name, m->starts[n], (g.hi >> 8) & 3, g.lo, g.lb, g.lines,
                                 g.gap, s->r[CP_VFX_FMT_WORD], s->r[CP_VFX_MODE_WORD], s->r[0x1004 >> 2],
                                 s->r[0x107C >> 2], s->r[0x10B8 >> 2]);
                }
                if (!timer_pending(m->busy_timer[n])) {
                    timer_mod(m->busy_timer[n],
                              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CP_VFX_BUSY_NS);
                }
            }
            return true;
        }
    }
    return false;
}

static void cp_vfx_vm_state(void *opaque, bool running, RunState state)
{
    CpVfx *m = opaque;

    if (!running) {
        return;
    }
    for (unsigned n = 0; n < CP_VFX_N; n++) {
        gic_irq_state *st = &m->gic->irq_state[CP_VFX_XSYNC_INTID + n];

        if (!st->edge_trigger) {
            st->edge_trigger = true;        /* [A] the firmware never programs ICFGR for it */
        }
        if (!timer_pending(m->xs_timer[n]) && cp_vfx_xs_enabled(m, n)) {
            cp_vfx_xs_arm(m, n, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        }
    }
}

static void cp_vfx_create(MemoryRegion *sysmem, CpRegs *pipe, DeviceState *gic)
{
    CpVfx *m = g_new0(CpVfx, 1);
    A6700SnapBlob *b;

    m->pipe_r = pipe->r;
    m->gic = ARM_GIC_COMMON(gic);
    for (unsigned n = 0; n < CP_VFX_N; n++) {
        g_autofree char *name = g_strdup_printf("cp-vfxmix%u", n);
        MemoryRegion *mr = cp_create_regs(sysmem, name, CP_VFX_BASE + CP_VFX_STRIDE * n,
                                          CP_VFX_SIZE, false);

        m->unit[n] = container_of(mr, CpRegs, mr);
        m->done[n] = qdev_get_gpio_in(gic, CP_VFX_DONE_INTID + n - 32);
        m->xsync[n] = qdev_get_gpio_in(gic, CP_VFX_XSYNC_INTID + n - 32);
        m->busy_timer[n] = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_vfx_done, m);
        m->xs_timer[n] = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_vfx_xs_tick, m);
        m->xs_lower[n] = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_vfx_xs_lower, m);
    }
    /*
     * A blob holds at most A6700_SNAP_MAX_TIMERS (4) timers: one blob per unit (section n) carries
     * that unit's three timers.  Every blob also carries the whole shared struct, so the words are
     * restored three times with the same bytes.
     */
    for (unsigned n = 0; n < CP_VFX_N; n++) {
        b = a6700_snap_register("cp-vfxmix", (int)n, m, sizeof(*m));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpVfx, unit));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpVfx, pipe_r));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpVfx, done));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpVfx, xsync));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpVfx, gic));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpVfx, busy_timer));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpVfx, xs_timer));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpVfx, xs_lower));
        a6700_snap_timer(b, m->busy_timer[n]);
        a6700_snap_timer(b, m->xs_timer[n]);
        a6700_snap_timer(b, m->xs_lower[n]);
    }
    cp_vfx = m;
    qemu_add_vm_change_state_handler(cp_vfx_vm_state, m);
    error_printf("sony-a6700-cp: cp-vfxmix=on: VFXMIX units 0xF5540000/0xF5550000/0xF5560000 "
                 "(8 KiB, ports R0/R1/W0, done INTID 0x76.., sync INTID 0xEF.. from MTG "
                 "0xF5410940+0x10n at 54 MHz [I]); transfers start, run 1 ms [A], read R0/R1 from guest memory "
                 "and write W0 (16 bpp R4G4B4A4 blend [A]); undecoded modes/formats are refused by name\n");
}

/*
 * E9607 cp-mtg-status=on (default on, E9605 policy; =off is the flag-off control): MTG status
 * bit 28 of 0xF5410800.  [O, cpapp-b.bin] 0xB7F510(n) returns bit n of that word; the sync
 * notify routine 0x1E396C reads 0xB7F510(0x1C) for id 5 (table 0x1E3DB8, E9606), stores it as
 * S[8], and 0x6CC7AE(S) returns S[8] != 0 for class 5, which starts the VPH mode request.
 * The firmware never writes 0xF5410800 [O, E9606], so the model is a read-side derivation.
 * [A] the bit reads 1 while the MTG RECV sync is enabled, i.e. while bit 31 of 0xF5410A30 (the
 * RECV enable that 0xB82856 sets, E9550) is set.  The stored word is not changed, and while
 * the enable is clear the stored bit is returned unchanged.  Other bits stay plain storage.
 */
#define CP_MTG_STATUS_OFF       0x800       /* MTG status word [I] */
#define CP_MTG_STATUS_BIT       28          /* ref/sync enable, 0xB7F510(0x1C) [O] */

static bool cp_mtg_status_on;               /* set from the cp-mtg-status property at init */

static uint32_t cp_mtg_status_derive(const CpRegs *r, hwaddr word, uint32_t v)
{
    if (!cp_mtg_status_on || r->base != CP_MTG_PIPE_BASE || word != CP_MTG_STATUS_OFF) {
        return v;
    }
    if (r->r[CP_MTG_PERIOD_OFF >> 2] & BIT(31)) {
        v |= BIT(CP_MTG_STATUS_BIT);
    }
    return v;
}

/*
 * E9870 cp-adc (default on, =off restores the cp-adc-irq gap path): the two CP PBL ADC units
 * 0xF1040000 / 0xF1041000 (INVENTORY C16), INTID 452 / 453.
 * Source: PORT of the AP machine's a6700-pbl-adc model (sony-a6700.c, built from the same
 * firmware accessors) and of the independent same-IP-family reference
 * qemu-a6400/qemu-overlay/hw/misc/cxd90014_adc.c (a5000 lineage).  Not vendor truth.
 * [O] CP accessors (cpapp-b.bin 0xBD8A9E..0xBD8C00, 16-bit RMW on 0xF1040000 + (ch << 12) + off):
 *   +0x00 channel mask, +0x04 start (RMW |= 1, 0xBD8B7E), +0x08 mode (&3), +0x0C status/ack/enable
 *   (bit 0 read by 0xBD8BD0 and the ISR 0xBD8EA6, bit 4 set by 0xBD8BE0, bit 8 enable 0xBD8B26),
 *   +0x10 bit 0 busy (0xBD8BA0) and bit 8 (0xBD8BB0), +0x14 + 4 * port 16-bit result (0xBD8BC0),
 *   +0x44/+0x48/+0x4C/+0x50 plain config.
 * Carried over: start latches the result of every port in the +0x00 mask, busy (+0x10 bit 0) for
 * the latency, then done (+0x0C bit 0, read-only); +0x0C bit 4 is an ack strobe that clears done
 * and is not stored (sibling, as the earlier cp-adc-irq model); level IRQ = done AND +0x0C bit 8
 * (sibling and cp-adc-irq; the AP model ignores the enable bit); continuous mode (+0x08 & 3 == 2
 * with +0x04 bit 0 kept) re-converts every 10 ms [I, sibling only].  +0x04 bit 0 is kept as
 * written (AP and sibling), not self-cleared as the earlier gap model did.
 * a6700-specific: base/stride 0x1000, INTID 452 + unit.  [A] 1 us latency (AP model; sibling 50 us),
 * [A] results read 0x3FF (released, 10-bit full scale; AP model `adc-released` default and a6400
 * E0526) for every port: no key or dial level is injected (no key presses are fabricated).
 * Other registers stay the plain storage of the cp-adc0/1 windows.  State: blob "cp-adc" with the
 * option on only.
 */
#define CP_ADC_BASE             0xF1040000ULL
#define CP_ADC_INTID0           452
#define CP_ADC_NPORT            12
#define CP_ADC_RELEASED         0x3FF
#define CP_ADC_LATENCY_NS       1000
#define CP_ADC_CONT_NS          (10 * 1000 * 1000)

/*
 * User-control inputs (bv-controls.md): the level each port returns at the next scan. File scope (layout-neutral);
 * set at run time by the cp-adc-port property.  Idle = a normal start (still, Photo, dial S, monitor closed):
 *   u0 p11 0x200 [O] lever Photo (band 0x100-0x2FF); u1 p5 0x164 [O] dial S (band 0x112-0x1B7), u1 p4 0x3FF [O]
 *   dial other ladder (above 0x257 = not this port); u0 p2/p4/p6/p7/p8 [O one real sample, meaning U]
 *   monitor channels A, B, C, D, F.  Every other port 0x3FF [A] released.
 */
/* test-block-begin: cp-ctl-input */
static uint16_t cp_adc_level[2][CP_ADC_NPORT] = {
    { 0x3FF, 0x3FF, 0x19A, 0x3FF, 0x21A, 0x3FF, 0x1FE, 0x328, 0x1BF, 0x3FF, 0x3FF, 0x200 },
    { 0x3FF, 0x3FF, 0x3FF, 0x3FF, 0x3FF, 0x164, 0x3FF, 0x3FF, 0x3FF, 0x3FF, 0x3FF, 0x3FF },
};

/* One "a.b=v" token: a < amax and b < bmax in decimal, v <= vmax (any C base). */
static bool cp_ctl_token(const char *t, unsigned amax, unsigned bmax, unsigned vmax,
                         unsigned *a, unsigned *b, unsigned *v)
{
    char *end;
    unsigned long x = strtoul(t, &end, 10);

    if (end == t || *end != '.' || x >= amax) {
        return false;
    }
    *a = x;
    t = end + 1;
    x = strtoul(t, &end, 10);
    if (end == t || *end != '=' || x >= bmax) {
        return false;
    }
    *b = x;
    t = end + 1;
    x = strtoul(t, &end, 0);
    if (end == t || *end || x > vmax) {
        return false;
    }
    *v = x;
    return true;
}
/* test-block-end: cp-ctl-input */

typedef struct CpAdc {
    CpRegs *regs[2];            /* keep */
    qemu_irq irq[2];            /* keep */
    QEMUTimer *timer[2];        /* keep */
    uint16_t result[2][CP_ADC_NPORT];
    uint8_t busy[2];
    uint8_t done[2];
    uint32_t starts[2];
    uint32_t completes[2];
} CpAdc;

static CpAdc *cp_adc;
static const unsigned cp_adc_unit_id[2] = { 0, 1 };

static void cp_adc_update_line(CpAdc *m, unsigned u)
{
    qemu_set_irq(m->irq[u], m->done[u] && (m->regs[u]->r[0x0C >> 2] & BIT(8)));
}

static void cp_adc_latch(CpAdc *m, unsigned u)
{
    uint32_t mask = m->regs[u]->r[0] & 0xFFF;

    for (unsigned p = 0; p < CP_ADC_NPORT; p++) {
        if (mask & BIT(p)) {
            m->result[u][p] = cp_adc_level[u][p];   /* idle levels or the cp-adc-port setting */
        }
    }
}

static void cp_adc_fire(void *opaque)
{
    unsigned u = *(const unsigned *)opaque;
    CpAdc *m = cp_adc;
    uint32_t *r = m->regs[u]->r;

    m->busy[u] = 0;
    m->done[u] = 1;
    m->completes[u]++;
    cp_adc_update_line(m, u);
    if (m->completes[u] <= 8 || m->completes[u] % 1000 == 0) {
        error_printf("a6700-cp-adc: unit %u scan %u complete at %" PRId64 " ns: mask 0x%x mode "
                     "%u, done=1, +0x0C 0x%x -> INTID %u %s\n", u, m->completes[u],
                     qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), r[0] & 0xFFF, r[0x08 >> 2] & 3,
                     r[0x0C >> 2], CP_ADC_INTID0 + u,
                     (r[0x0C >> 2] & BIT(8)) ? "raised" : "not raised (+0x0C bit 8 clear)");
    }
    if ((r[0x08 >> 2] & 3) == 2 && (r[0x04 >> 2] & 1)) {    /* continuous [I, sibling] */
        cp_adc_latch(m, u);
        m->busy[u] = 1;
        timer_mod(m->timer[u], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CP_ADC_CONT_NS);
    }
}

/* Called from cp_regs_read (any CpRegs). */
static uint32_t cp_adc_read(const CpRegs *r, hwaddr word, uint32_t v)
{
    CpAdc *m = cp_adc;
    unsigned u;

    if (!m || (r->base != CP_ADC_BASE && r->base != CP_ADC_BASE + 0x1000)) {
        return v;
    }
    u = (r->base >> 12) & 1;
    if (word == 0x0C) {
        return (v & ~1u) | m->done[u];
    }
    if (word == 0x10) {
        return (v & ~1u) | m->busy[u];
    }
    if (word >= 0x14 && word < 0x14 + 4 * CP_ADC_NPORT) {
        return m->result[u][(word - 0x14) >> 2];            /* low half only */
    }
    return v;
}

/* Called from cp_regs_write after the store (any CpRegs). */
static void cp_adc_written(CpRegs *r, hwaddr word)
{
    CpAdc *m = cp_adc;
    unsigned u;

    if (!m || (r->base != CP_ADC_BASE && r->base != CP_ADC_BASE + 0x1000)) {
        return;
    }
    u = (r->base >> 12) & 1;
    switch (word) {
    case 0x04:
        if (r->r[0x04 >> 2] & 1) {
            cp_adc_latch(m, u);
            m->busy[u] = 1;
            m->starts[u]++;
            timer_mod(m->timer[u], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CP_ADC_LATENCY_NS);
            if (m->starts[u] <= 8 || m->starts[u] % 1000 == 0) {
                error_printf("a6700-cp-adc: unit %u start %u: mask 0x%x mode %u, results latched "
                             "0x%x (idle control levels, cp-adc-port)\n", u, m->starts[u],
                             r->r[0] & 0xFFF, r->r[0x08 >> 2] & 3, CP_ADC_RELEASED);
            }
        }
        break;
    case 0x0C:
        if (r->r[0x0C >> 2] & BIT(4)) {
            m->done[u] = 0;
        }
        r->r[0x0C >> 2] &= ~0x11u;                  /* ack is a strobe, done is read-only */
        cp_adc_update_line(m, u);
        break;
    case 0x10:
        r->r[0x10 >> 2] &= ~1u;                     /* busy is read-only */
        break;
    default:
        break;
    }
}

static void cp_adc_exit(Notifier *n, void *data)
{
    for (unsigned u = 0; u < 2; u++) {
        error_printf("a6700-cp-adc: unit %u scans started %u completed %u\n", u,
                     cp_adc->starts[u], cp_adc->completes[u]);
    }
}

static void cp_adc_create(MemoryRegion *mr0, MemoryRegion *mr1, DeviceState *gic)
{
    static Notifier exit_notifier;
    CpAdc *m = g_new0(CpAdc, 1);
    A6700SnapBlob *b;

    m->regs[0] = container_of(mr0, CpRegs, mr);
    m->regs[1] = container_of(mr1, CpRegs, mr);
    for (unsigned u = 0; u < 2; u++) {
        m->irq[u] = qdev_get_gpio_in(gic, CP_ADC_INTID0 + u - 32);
        m->timer[u] = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_adc_fire, (void *)&cp_adc_unit_id[u]);
        for (unsigned p = 0; p < CP_ADC_NPORT; p++) {
            m->result[u][p] = cp_adc_level[u][p];
        }
    }
    b = a6700_snap_register("cp-adc", 0, m, sizeof(*m));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpAdc, regs));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpAdc, irq));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpAdc, timer));
    a6700_snap_timer(b, m->timer[0]);
    a6700_snap_timer(b, m->timer[1]);
    a6700_snap_register("cp-adc-level", 0, cp_adc_level, sizeof(cp_adc_level));    /* the cp-adc-port levels */
    cp_adc = m;
    exit_notifier.notify = cp_adc_exit;
    qemu_add_exit_notifier(&exit_notifier);
    error_printf("sony-a6700-cp: cp-adc=on (E9870): PBL ADC 0xF1040000 / 0xF1041000, INTID 452 / "
                 "453 (level = done AND +0x0C bit 8), start latches 12 results at 0x%x [A "
                 "released, no key injected], latency %d ns [A]; replaces cp-adc-irq\n",
                 CP_ADC_RELEASED, CP_ADC_LATENCY_NS);
}

/*
 * E9870 cp-tpu (default on, =off restores the unmapped pages): PBL TPU counter units 3..6
 * (0xF100E000, 0xF100F000, 0xF1010000, 0xF1011000), 4 KiB each.  Source: PORT of the store rules of
 * qemu-a6400/qemu-overlay/hw/misc/cxd90045_tpu.c (independent same-family reference for the jog-dial
 * counter at 0xF2404000, not vendor truth).
 * [O] cpapp-b.bin accessors (base 0xF100B000 + (unit << 12)): units 4 and 5 are the pages the firmware
 *   reached; units 3 and 6 (plan AH) only on conditional paths [I-low]; units 7 and up collide with
 *   cp-i2c (F1012000) and SPI0 (F1017000), so they are not mapped.  0xBDE9F2 reads the 16-bit counter +0x14 (`pbl_tpu_get_data`,
 *   pc 0xBDE9FC, R4600 per unit), 0xBDEA00 reads +0x2C bit 0 (run), 0xBDE9D0 writes the 32-bit
 *   value as two halves to +0x30/+0x34 and reads both back; the sibling's START/STOP RMW of +0x2C
 *   and its 16-bit register family (+0x00/04/08/0C, compares +0x18..+0x24, +0x28) apply.
 * Carried over (sibling R1..R4): every write is stored and read back for the register slots
 *   +0x00 +0x04 +0x08 +0x0C +0x14 +0x18 +0x1C +0x20 +0x24 +0x28 +0x2C +0x30 +0x34 (16-bit slots,
 *   the run bit +0x2C bit 0 is whatever the RMWs left); the counter +0x14 holds the last value
 *   the guest wrote and reads 0 until then (no pulse source: the "zero measurement" the firmware
 *   already gets); the status word +0x10 reads 0 (bit 7 clear, idle) [I, sibling R3]; every other
 *   slot (including everything >= +0x100) reads 0 and its writes are stored but not read back
 *   (sibling R4).  No interrupt (no INTID seen, the sibling has none).
 * a6700-specific [A]: one channel per 0x1000 page (the sibling has three at stride 0x100).
 * [I] everything beyond the confirmed +0x14/+0x2C/+0x30/+0x34 accesses is the sibling's layout.
 * No dial pulse source and no setter is provided (no data is fabricated).  State: the register
 * words of the four unit windows only (snapshot sections cp-regs 0xF100E / 0xF100F / 0xF1010 / 0xF1011).
 */
static bool cp_tpu_on;

static uint32_t cp_tpu_read(const CpRegs *r, hwaddr word, uint32_t v)
{
    uint32_t out = 0;

    /* units 3..6 only: the four windows 0xF100E000..0xF1011FFF, page-aligned bases (plan AH) */
    if (!cp_tpu_on || r->base < 0xF100E000ULL || r->base > 0xF1011000ULL) {
        return v;
    }
    for (unsigned h = 0; h < 2; h++) {
        switch (word + 2 * h) {
        case 0x00: case 0x04: case 0x08: case 0x0C: case 0x14: case 0x18: case 0x1C:
        case 0x20: case 0x24: case 0x28: case 0x2C: case 0x30: case 0x34:
            out |= v & (0xFFFFu << (16 * h));
            break;
        default:
            break;
        }
    }
    return out;
}

/*
 * E9882 cp-disp-latch (default on, =off restores plain storage): status register +0x0B0 of the CP display
 * output block 0xF1250000 (INVENTORY C26, contract f1250000-disp-panel.md).  Firmware contract [O]
 * (cpapp-b.bin, mode change 0x0072494E): write +0x004 := 1 (0x00724C26), then poll +0x0B0 bit 0
 * (up to 10 reads, 0x140 ticks apart; timeout returns 1), then +0x0B0 bit 2 (up to 10 reads, 13 ticks
 * apart; timeout returns 2); both pass: returns 0 and the mode-change callback gets status 0.  Latch
 * wait 0x007248EA tests (+0x0B0 & m) == m with m = {0x14, 0x94, 0xA94}[+0x0A4 & 3 (0..2)] ([O] mask
 * choice, 0x0016EF4AC = +0x0A4 & 3 at 0x007249C4); apply-busy wait 0x00724DB2 needs bit 0 clear.
 * Model [A]: the ready bits m always read set; bit 0 reads 1 once for the first +0x0B0 read after a
 * write of +0x004 with bit 0 set, then 0 (accepted pulse).  State: the stored +0x0B0 word of the
 * existing cp-store-f125 page (bit 0 = pending), so the snapshot layout is unchanged.  No interrupt.
 */
static bool cp_disp_latch_on;
static uint64_t cp_disp_latch_pulses;

static uint32_t cp_disp_latch_read(CpRegs *r, hwaddr word, uint32_t v)
{
    static const uint32_t ready[3] = { 0x14, 0x94, 0xA94 };

    if (!cp_disp_latch_on || r->base != 0xF1250000ULL || word != 0xB0) {
        return v;
    }
    v = ready[MIN(r->r[0xA4 >> 2] & 3, 2)] | (r->r[0xB0 >> 2] & 1);
    r->r[0xB0 >> 2] &= ~1u;     /* accepted pulse is consumed by the read */
    return v;
}

static void cp_disp_latch_written(CpRegs *r, hwaddr word)
{
    if (cp_disp_latch_on && r->base == 0xF1250000ULL && word == 0x04 && (r->r[1] & 1)) {
        r->r[0xB0 >> 2] |= 1;
        cp_disp_latch_pulses++;
    }
}

/*
 * E9883 cp-vout-ready (default on, =off restores the catch-all): the two video output transmitter units
 * 0xF1246000 (unit 1) and 0xF1247000 (unit 2), 4 KiB each, plain storage plus one derived status bit.
 * Firmware contract [O, cpapp-b.bin 0x00724028, the "step 2" of the mode-manager request 0x906607FF issued
 * by 0x00BAAA98 through 0x0023160C / 0x0072367A]: +0x000 |= 1 (0x0072405E / 0x00724064), a 2-tick delay,
 * +0x000 |= 2 (0x007240A2 / 0x007240A8), then up to 10 reads of +0x010 (0x007240E2 unit 1, 0x007240E4
 * unit 2), 10 ticks apart, until bit 0 is set; on success a 0x51-tick delay and +0x00C |= 0x2000000,
 * return 0; after 10 reads without bit 0 the step returns 4 (log 0x3A3).  The unit-1 poll returns 4 in
 * every run before E9883 (R10 reads of 0xF1246010 all 0, run gate-e9882-cold; the catch-all reads 0), which
 * leaves the EVF channel (channel 2, DDS type byte 8) at global state 0x02268F80 = 4 and its channel state
 * pair at (1, 1), so the vph_dds notification 0x30000001{4} is never posted (F31, E9882 B1).  The disable
 * path 0x007241B0 clears +0x000 bits 1:0 and +0x00C bit 25.
 * Model [A]: +0x010 reads 1 when (+0x000 & 3) == 3 (the firmware's enable then reset-release order),
 * else 0; every other word is plain storage (reads return the last write).  The condition is [A]: no
 * code tests another +0x010 bit and no source names the PLL lock time (the firmware sleeps between
 * reads, so a zero-latency ready is not distinguishable).  Sibling models: none (qemu-a6400 overlay and
 * GPL kernel have no 0xF1246000 / 0xF1247000).  State: the stored +0x000 word of the two pages, so no new
 * saved state; the pages exist (and are snapshotted) only with the option on.  No interrupt.
 */
static bool cp_vout_ready_on;
static uint64_t cp_vout_ready_polls[2][2];     /* [unit][0 = not ready, 1 = ready] */

static uint32_t cp_vout_ready_read(CpRegs *r, hwaddr word, uint32_t v)
{
    unsigned unit;

    if (!cp_vout_ready_on || (r->base != 0xF1246000ULL && r->base != 0xF1247000ULL) || word != 0x10) {
        return v;
    }
    unit = r->base == 0xF1247000ULL;
    v = (r->r[0] & 3) == 3 ? 1 : 0;
    cp_vout_ready_polls[unit][v]++;
    return v;
}

static void cp_vout_ready_exit(Notifier *n, void *data)
{
    error_printf("a6700-cp-vout-ready: +0x010 polls unit 1 ready %" PRIu64 " not-ready %" PRIu64
                 ", unit 2 ready %" PRIu64 " not-ready %" PRIu64 "\n",
                 cp_vout_ready_polls[0][1], cp_vout_ready_polls[0][0],
                 cp_vout_ready_polls[1][1], cp_vout_ready_polls[1][0]);
    error_printf("a6700-cp-disp-latch: accepted start pulses %" PRIu64 "\n", cp_disp_latch_pulses);
}

/*
 * E9870 cp-idt-sa (OPT-IN, default off): the IDT SA block 0xF3590000 (INTIDs 0x6C..0x72) plus the
 * APB RAM page 0xF3591000 (plain storage).  Source: PORT of the "null SA" skeleton of
 * qemu-a6400/qemu-overlay/hw/misc/cxd90014_sa.c (a5000 lineage, independent same-family reference,
 * not vendor truth; its a6400 ZMA/DGI JPEG, movie and audio HLE paths are NOT carried over).
 * Carried over: per interrupt source a status byte at X+0x00 reads 0, a factor byte X+0x04 that is
 * write-1-to-clear (the ISR stubs 0x00798944.. write the value they read back, the arm step
 * writes 0xFF), a mask byte X+0x08, level IRQ = (factor & mask) != 0; SA->host result words
 * X+0x20..X+0x2C read 0; +0x080/+0x084 read 0 [A, sibling +0x084/+0x088]; +0x000 bit 0 is the
 * run enable; a job start while it is set completes after 100 us [A, sibling delay] by setting
 * factor bit 0 of the source and clearing the start bit, no result data.  All other words are
 * plain storage (mailboxes +0x110/+0x150 included).
 * a6700-specific [O, contracts/f3590000-idt-sa-and-apb-ram.md]: SEVEN banks X = 0x100, 0x140,
 * 0x200, 0x300, 0x400, 0x500, 0x600 (the sibling has three) with INTIDs 0x6C + n; the job
 * command register is +0x00C (bit 0 starts job A on bank 0x100, bit 16 job B on bank 0x140, other
 * bits only stored [U]), NOT the sibling's +0x004 GO (+0x004 is the SA enable here and is only
 * stored); no core ID string at +0x0F0 (reads 0).
 * [A] job completion raises factor bit 0 of banks 0x100 / 0x140 (sibling "finished" factor), [A]
 * writes are whole words (the stubs use `str`; a byte write would clear the other factor bits
 * because the stored word is merged before the hook).  Opt-in because the interrupt behaviour is
 * not confirmed against the a6700 firmware: completing a job with no DSP fabricates a completion.
 * State: blob "cp-idt-sa" with the option on only.
 */
#define CP_SA_BASE              0xF3590000ULL
#define CP_SA_INTID0            0x6C
#define CP_SA_NBANK             7
#define CP_SA_DELAY_NS          100000

static const uint16_t cp_sa_bank[CP_SA_NBANK] = { 0x100, 0x140, 0x200, 0x300, 0x400, 0x500, 0x600 };

typedef struct CpSa {
    CpRegs *regs;               /* keep */
    qemu_irq irq[CP_SA_NBANK];  /* keep */
    QEMUTimer *timer[2];        /* keep */
    uint8_t factor[CP_SA_NBANK];
    uint8_t running[2];
    uint8_t pad[7];
    uint32_t starts[2];
    uint32_t completes[2];
} CpSa;

static CpSa *cp_sa;
static const unsigned cp_sa_job_id[2] = { 0, 1 };

static void cp_sa_update(CpSa *m)
{
    for (unsigned i = 0; i < CP_SA_NBANK; i++) {
        uint32_t mask = m->regs->r[(cp_sa_bank[i] + 8) >> 2] & 0xFF;

        m->regs->r[(cp_sa_bank[i] + 4) >> 2] = m->factor[i];
        qemu_set_irq(m->irq[i], (m->factor[i] & mask) != 0);
    }
}

static void cp_sa_fire(void *opaque)
{
    unsigned j = *(const unsigned *)opaque;
    CpSa *m = cp_sa;

    m->running[j] = 0;
    m->regs->r[0x0C >> 2] &= ~(j ? BIT(16) : BIT(0));
    m->factor[j] |= 1;
    m->completes[j]++;
    cp_sa_update(m);
    if (m->completes[j] <= 8) {
        error_printf("a6700-cp-idt-sa: job %c complete #%u at %" PRId64 " ns: factor 0x%02x mask "
                     "0x%02x -> INTID 0x%x (no result data)\n", 'A' + j, m->completes[j],
                     qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), m->factor[j],
                     m->regs->r[(cp_sa_bank[j] + 8) >> 2] & 0xFF, CP_SA_INTID0 + j);
    }
}

static uint32_t cp_sa_read(const CpRegs *r, hwaddr word, uint32_t v)
{
    if (!cp_sa || r->base != CP_SA_BASE) {
        return v;
    }
    if (word == 0x80 || word == 0x84) {
        return 0;
    }
    for (unsigned i = 0; i < CP_SA_NBANK; i++) {
        if (word == cp_sa_bank[i] || (word >= cp_sa_bank[i] + 0x20 && word <= cp_sa_bank[i] + 0x2C)) {
            return 0;       /* status byte, SA->host result words */
        }
    }
    return v;
}

static void cp_sa_written(CpRegs *r, hwaddr word)
{
    CpSa *m = cp_sa;

    if (!m || r->base != CP_SA_BASE) {
        return;
    }
    for (unsigned i = 0; i < CP_SA_NBANK; i++) {
        if (word == cp_sa_bank[i] + 4u) {                   /* factor: write 1 to clear */
            m->factor[i] &= ~(r->r[word >> 2] & 0xFF);
            cp_sa_update(m);
            return;
        }
        if (word == cp_sa_bank[i] + 8u) {                   /* mask byte */
            r->r[word >> 2] &= 0xFF;
            cp_sa_update(m);
            return;
        }
    }
    if (word == 0x0C) {
        for (unsigned j = 0; j < 2; j++) {
            if (!(r->r[0x0C >> 2] & (j ? BIT(16) : BIT(0))) || m->running[j]) {
                continue;
            }
            if (r->r[0] & 1) {
                m->running[j] = 1;
                m->starts[j]++;
                timer_mod(m->timer[j], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CP_SA_DELAY_NS);
                if (m->starts[j] <= 8) {
                    error_printf("a6700-cp-idt-sa: job %c start #%u: +0x00C 0x%x mailbox 0x%x\n",
                                 'A' + j, m->starts[j], r->r[0x0C >> 2],
                                 r->r[(j ? 0x150 : 0x110) >> 2]);
                }
            } else {
                error_printf("a6700-cp-idt-sa: job %c start ignored: +0x000 bit 0 clear\n",
                             'A' + j);
            }
        }
    }
}

static void cp_sa_create(MemoryRegion *mr, DeviceState *gic)
{
    CpSa *m = g_new0(CpSa, 1);
    A6700SnapBlob *b;

    m->regs = container_of(mr, CpRegs, mr);
    for (unsigned i = 0; i < CP_SA_NBANK; i++) {
        m->irq[i] = qdev_get_gpio_in(gic, CP_SA_INTID0 + i - 32);
    }
    for (unsigned j = 0; j < 2; j++) {
        m->timer[j] = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_sa_fire, (void *)&cp_sa_job_id[j]);
    }
    b = a6700_snap_register("cp-idt-sa", 0, m, sizeof(*m));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpSa, regs));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpSa, irq));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpSa, timer));
    a6700_snap_timer(b, m->timer[0]);
    a6700_snap_timer(b, m->timer[1]);
    cp_sa = m;
    error_printf("sony-a6700-cp: cp-idt-sa=on (E9870, opt-in): IDT SA 0xF3590000 + APB RAM "
                 "0xF3591000, seven banks, INTIDs 0x6C..0x72 level (factor & mask), factor W1C, "
                 "+0x00C bit 0/16 job start completes after %d ns [A] with factor bit 0, no "
                 "result data\n", CP_SA_DELAY_NS);
}

/*
 * E9870 cp-evsel-u1 (default on, =off restores the plain-storage page): event-router unit 1 at
 * 0xF4840000, a mirror of the unit-2 model (cp-vph-sync / cp-vph-u2-compare) as far as it is
 * device behaviour without an event source.  Source: the same register map as the sibling
 * qemu-a6400/qemu-overlay/hw/misc/cxd90014_evsel.c (independent same-IP reference, not vendor
 * truth) and the existing unit-2 code.  INTIDs [O, E9598 record above]: INT_NO_FRC1 = 0x27 (event
 * lines), INT_NO_RTG1 = 0x28 (one-shot timers); not re-verified for unit 1 itself [I].
 * Implemented: status +0x04 (set by events only), write-1-to-clear +0x08, mask +0x0C, enable
 * +0x10 (level line INTID 0x27 = status & enable & ~mask & 0xFF, as unit 2), timer status +0xF4,
 * enable +0xF8, write-1-to-clear +0xFC (level line INTID 0x28 = +0xF4 & +0xF8 & 0x3FF), one-shot
 * timers k = 0..9: start/mode +0x110+8k (written last; 0 = stop), compare value +0x114+8k on the
 * free-running 1 us counter +0xE0 (the E9866 unit-2 contract: a value already passed waits for
 * the 32-bit wrap [A]); +0x20+4k latches, +0x40/+0x60 selects and everything else stay plain
 * storage.  The counter origin is the run start of this unit [A] (unit 2 uses its own).
 * NOT modelled: any event source (no synthetic input events), so +0x04 stays 0 unless the guest
 * writes it; only the firmware's own timer arming produces interrupts.  State: blob "cp-evsel-u1"
 * with the option on only.
 */
#define CP_FRC1_BASE            0xF4840000ULL
#define CP_FRC1_INTID           0x27
#define CP_RTG1_INTID           0x28

typedef struct CpEvr1 {
    CpRegs *regs;               /* keep */
    qemu_irq irq_frc;           /* keep */
    qemu_irq irq_rtg;           /* keep */
    QEMUTimer *timer;           /* earliest of the 10 deadlines (keep) */
    int64_t deadline[CP_RTG_NCH];
    int64_t origin_ns;
    uint32_t origin_set;
    uint32_t started;
    uint32_t fires;
    uint32_t pad;
} CpEvr1;

static CpEvr1 *cp_evr1;

static uint32_t cp_evr1_counter(CpEvr1 *m, int64_t now)
{
    if (!m->origin_set) {
        m->origin_set = 1;
        m->origin_ns = now;
    }
    return (uint32_t)((now - m->origin_ns) / cp_frc_unit_ns());
}

static void cp_evr1_update(CpEvr1 *m)
{
    uint32_t *u = m->regs->r;

    qemu_set_irq(m->irq_frc, (u[0x04 >> 2] & u[0x10 >> 2] & ~u[0x0C >> 2] & 0xFF) != 0);
    qemu_set_irq(m->irq_rtg, (u[0xF4 >> 2] & u[0xF8 >> 2] & 0x3FF) != 0);
}

static void cp_evr1_rearm(CpEvr1 *m)
{
    int64_t next = 0;

    for (unsigned k = 0; k < CP_RTG_NCH; k++) {
        if (m->deadline[k] && (!next || m->deadline[k] < next)) {
            next = m->deadline[k];
        }
    }
    if (next) {
        timer_mod(m->timer, next);
    } else {
        timer_del(m->timer);
    }
}

static void cp_evr1_fire(void *opaque)
{
    CpEvr1 *m = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    for (unsigned k = 0; k < CP_RTG_NCH; k++) {
        if (m->deadline[k] && m->deadline[k] <= now) {
            m->deadline[k] = 0;
            m->regs->r[0xF4 >> 2] |= BIT(k);
            if (++m->fires <= 12) {
                error_printf("a6700-cp-evsel-u1: timer %u expired (#%u) at %" PRId64 " ns, status "
                             "0x%x enable 0x%x -> INTID 0x28\n", k, m->fires, now,
                             m->regs->r[0xF4 >> 2], m->regs->r[0xF8 >> 2]);
            }
        }
    }
    cp_evr1_update(m);
    cp_evr1_rearm(m);
}

static uint32_t cp_evr1_read(const CpRegs *r, hwaddr word, uint32_t v)
{
    if (!cp_evr1 || r->base != CP_FRC1_BASE || word != 0xE0) {
        return v;
    }
    return cp_evr1_counter(cp_evr1, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static void cp_evr1_written(CpRegs *r, hwaddr word)
{
    CpEvr1 *m = cp_evr1;
    uint32_t *u;

    if (!m || r->base != CP_FRC1_BASE) {
        return;
    }
    u = r->r;
    if (word == 0x08) {
        u[0x04 >> 2] &= ~u[0x08 >> 2];
        cp_evr1_update(m);
    } else if (word == 0x0C || word == 0x10 || word == 0xF8) {
        cp_evr1_update(m);
    } else if (word == 0xFC) {
        u[0xF4 >> 2] &= ~u[0xFC >> 2];
        cp_evr1_update(m);
    } else if (word >= 0x110 && word < 0x110 + 8 * CP_RTG_NCH && !((word - 0x110) & 7)) {
        unsigned k = (word - 0x110) >> 3;
        uint32_t mode = u[word >> 2];
        uint32_t cmp = u[(word + 4) >> 2];

        if (mode) {
            int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            uint32_t cnt = cp_evr1_counter(m, now);
            uint32_t delta = cmp - cnt;             /* modulo 2^32 us */

            m->deadline[k] = m->origin_ns +
                             ((now - m->origin_ns) / cp_frc_unit_ns() + delta) * cp_frc_unit_ns();
            if (m->deadline[k] <= 0) {
                m->deadline[k] = 1;
            }
            if (++m->started <= 12) {
                error_printf("a6700-cp-evsel-u1: timer %u started: mode %u, compare %u, counter "
                             "%u (in %u us)\n", k, mode, cmp, cnt, delta);
            }
        } else {
            m->deadline[k] = 0;
        }
        cp_evr1_rearm(m);
    }
}

static void cp_evr1_vm_state(void *opaque, bool running, RunState state)
{
    if (running) {
        cp_evr1_counter(opaque, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));    /* origin once */
    }
}

static void cp_evr1_create(MemoryRegion *mr, DeviceState *gic)
{
    CpEvr1 *m = g_new0(CpEvr1, 1);
    A6700SnapBlob *b;

    m->regs = container_of(mr, CpRegs, mr);
    m->irq_frc = qdev_get_gpio_in(gic, CP_FRC1_INTID - 32);
    m->irq_rtg = qdev_get_gpio_in(gic, CP_RTG1_INTID - 32);
    m->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_evr1_fire, m);
    b = a6700_snap_register("cp-evsel-u1", 0, m, sizeof(*m));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpEvr1, regs));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpEvr1, irq_frc));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpEvr1, irq_rtg));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpEvr1, timer));
    a6700_snap_timer(b, m->timer);
    cp_evr1 = m;
    qemu_add_vm_change_state_handler(cp_evr1_vm_state, m);
    error_printf("sony-a6700-cp: cp-evsel-u1=on (E9870): event-router unit 1 0xF4840000, status/"
                 "clear/enable lines INTID 0x27, one-shot timers (compare values on the FRC "
                 "counter +0xE0) INTID 0x28; no event source, no synthetic input events\n");
}

/*
 * E6700002 SCU strap/status words 0xF1388F10..F2F (default on; layout-neutral: file-scope state).
 * [O] The A7IV Cetus mask ROM (CXD90058, ILCE-7M4-RE @38edb6da, audit-cp-bootrom.md A14/A15) reads
 * BOOTMODE +0xF10 twice (0xFFFF1594/0xFFFF15A8: bit2 -> SPI monitor, bit1 -> raw NOR read without
 * EXBL header), writes +0xF18 (error/LED bit), +0xF1C = 0 and +0xF20 = 1 (0xFFFF18BC, 0xFFFF30F0,
 * 0xFFFF1670); [W] upstream scu.h:64-69 names +0xF1C/+0xF20 as the AP's CP reset / CP boot mode
 * words and the AP's +0xF10 as a read-only strap whose bit 0 doubles as BOOT_SERIAL_IN. That bit 0
 * statement is about the AP (Mira) BOOTMODE: only Mira's ROM listens on the serial pin (upstream
 * blog), and the Cetus ROM reads only bits 1 and 2 here [O A7IV ROM], so this model gives CP bit 0
 * no meaning. On the CP side upstream calls +0xF20 "NOR enable" (cetus/src/ospi.c:24-40: the ROM
 * sets it to 1 in the NOR path, without it the flash reads 0xFF) [W]; that gating is not modelled
 * (the word is plain storage). [I] The a6700 CP LSI is the same
 * family; its own ROM is not available. These words are therefore plain words, not SET/CLR banks:
 * +0xF10 is read-only and returns the cp-bootmode property (default 0 = EXBL header NOR boot in
 * the ROM), +0xF14..+0xF2F read back the last write. [O-neg] cpapp-b.bin touches none of
 * +0xF10..+0xF2F (contract f1388000-scu.md lists only +0xF40..+0xF5F), so the default path of a
 * firmware boot is unchanged; before this change a +0xF18 write cleared the +0xF10 word (CLR alias).
 * Labels and default (E6700005): the read-only strap and the plain words rest on the A7IV ROM [O A7IV,
 * W for the a6700] and upstream scu.h [W]; there is no a6700 observation of +0xF10..+0xF2F. They stay
 * default-on by the owner's explicit 2026-12-13 decision, the documented exception to the
 * "local observation before default-on" rule (RELATED_REPOSITORIES.md:147, emulator AGENTS.md
 * section 10). cp-scu-straps=off (E6700005 control) restores the pre-E6700002 rule: +0xF10..+0xF2F
 * follow the SET/CLR alias of the rest of the page and +0xF10 reads back its stored word; a
 * non-zero cp-bootmode then refuses at init (it would be inert). The opt-in cp-spi0-link (E6700003,
 * cp_spi0_scu below) rewrites bit 2 of this strap from the AP's CP_BOOTMODE (+0xF20) write; for the
 * same reason it refuses at init with cp-scu-straps=off (merge of E6700003 + E6700005). The CP's
 * own +0xF1C/+0xF20 words stay plain storage either way: the forwarded values come from the AP SCU.
 */
static uint32_t cp_scu_bootmode;
static bool cp_scu_straps = true;
/*
 * E6700002 cp-uart (default on, =off restores the 0xF1001000 plain-storage stand-in of cp-reg-store):
 * PL011 channels 1..3 at 0xF1000000 + ch*0x1000. [W] upstream uart.h UART_BASE(ch) with
 * UART_CHANNELS 4 and a PL011 register programming sequence; channel 4 is unclocked and faults.
 * a6700 backing: ch1 [O] (cpapp-b.bin writes 0xF1001000 CR/IMSC); ch2/ch3 none ([W] + [I] only,
 * [O-neg] no cpapp/loader access). Their default-on state is the owner's explicit 2026-12-13
 * decision (E6700002, confirmed in E6700005), the documented exception to the "local observation
 * before default-on" rule (RELATED_REPOSITORIES.md:147, emulator AGENTS.md section 10).
 */
static bool cp_uart_pl011 = true;

/*
 * E6700003 cp-spi0-slave=on ([stand-in] boot-mode alternative, default off; needs cp-loader-exec):
 * SPI0 at 0xF1017000 is the slave-capable PL022 a6700-spi0 instead of QEMU's master-only pl022
 * (which has no peripheral mode). [O] loader_nor spi_slave_init 0xFE05A7A8 programs CR0 0x01CF
 * (16-bit, SPO = SPH = 1), CPSR 6, CR1 MS then SSE and polls TFE/RNE/RFF/BSY; the handshake lines
 * are GPIO inputs/outputs read from LdrBkup ids 0xF909CF..D2 (spi0_handshake.md in the stream
 * notes). Pins: cp-spi0-req (default 17.8) is the active-low REQ input, cp-spi0-ack (default 18.1)
 * the active-low ACK output: [O] the stock Backup map B values; [A] map B is the bank the E6700002
 * LdrBkup uses (map A holds 17.5 / 17.6). The interrupt line is not wired (CP INTID [U]; loader_nor
 * polls). cp-spi0-link=<chardev> ([harness]) connects the AP side: the transfers, the REQ/ACK
 * levels and the AP SCU CP_RESET (+0xF1C) / CP_BOOTMODE (+0xF20) writes (cp_spi0_scu below).
 * Without a link no master ever clocks: REQ stays deasserted and the loader's waits time out.
 */
#define CP_SPI0_REQ_DEFAULT "17.8"
#define CP_SPI0_ACK_DEFAULT "18.1"

static const char *cp_spi0_pin_str(const char *v, const char *dflt)
{
    return v && *v ? v : dflt;
}

static int cp_spi0_pin(const char *opt, const char *v)
{
    char *end;
    long port = strtol(v, &end, 10), pin;

    if (*end != '.') {
        error_report("sony-a6700-cp: %s=%s: expected port.pin", opt, v);
        exit(1);
    }
    pin = strtol(end + 1, &end, 10);
    if (*end || port < 0 || port > 18 || pin < 0 || pin > 31) {
        error_report("sony-a6700-cp: %s=%s: port.pin out of range", opt, v);
        exit(1);
    }
    return (int)(port * 32 + pin);
}

static DeviceState *cp_spi0_dev;
static uint32_t cp_spi0_bootmode_base;   /* the cp-bootmode value given at start */
static bool cp_spi0_held;                /* AP CP_RESET bit 0 = 0: the CP is held in reset */
/* cp-reset-hold (default on; file-scope, layout-neutral): CP_RESET low halts only the CP cores */
static bool cp_reset_hold = true;
/*
 * cp-tlb-retention (plan V, default on; file-scope, layout-neutral): the CP cores keep their stage-1
 * translations until a TLBI covers them (patch_cp_tlb_retention.py). =off: the TLB behaves as in QEMU.
 */
static bool cp_tlb_retention = true;
/*
 * spi0-boundary-apply (plan P.1, default on; file-scope, layout-neutral): the paused-time SPI0 link.
 * Inert (cleared at init) without cp-spi0-slave, cp-spi0-link and timebase-quantum-ns; an explicit
 * setting that cannot take effect is refused. Needs cp-reset-hold=on (checked at init).
 */
static bool cp_spi0_boundary_apply = true;
static bool cp_spi0_boundary_explicit;
/*
 * cp-sio-link (plan AR, default on; file-scope, layout-neutral): the CP's SIO channel 5 (0xF100A000) is the master of the
 * link to Darwin's MFS5 (a6700-sio role "cp") instead of the cp-sio-xfer idle fill.  The socket is the harness property
 * cp-sio-link-chardev; without it, without cp-sio-xfer or without timebase-quantum-ns the default is inert (one line).
 */
static bool cp_sio_link = true;
static bool cp_sio_link_explicit;
static char *cp_sio_link_chardev;
/*
 * plan Q (file scope, resolved at init like cp_spi0_boundary_apply; no vmstate).  Q.1 pcie-prsnt-net:
 * the CP's PRSNT net (P0.21) is a LINE frame to the AP.  Q.2 cp-pcie-b-alias: a CPU-only view with the
 * RAM at 0xB_0000_0000 + base (only the CPUs link it).  Q.3 pcie-mem-link: the MEM frames of the link.
 */
static void cp_rec_fill(uint64_t addr, uint32_t n);
static bool cp_pcie_prsnt_net = true;
static bool cp_pcie_prsnt_explicit;
static bool cp_pcie_mem_link = true;
static bool cp_pcie_mem_explicit;
static bool cp_pcie_b_alias = true;
static bool cp_pcie_b_explicit;
static MemoryRegion *cp_pcie_b_view;    /* the CPU view of Q.2 while cp-pcie-b-alias is on */

/*
 * plan Q.2: one RAM region below 4 GiB, aliased into the CPU view at 0xB_0000_0000 + base.  prio is the
 * region's overlap priority in sysmem (0, or -1 for the DRAM window); the alias sits at -2000 + prio,
 * below the view's sysmem alias (priority 0), and keeps sysmem's order among the RAM regions.
 */
static void cp_pcie_b_alias_add(hwaddr base, MemoryRegion *mr, uint64_t size, int prio)
{
    MemoryRegion *alias;

    if (!cp_pcie_b_view) {
        return;
    }
    alias = g_new0(MemoryRegion, 1);
    memory_region_init_alias(alias, NULL, "cp.pcie-b-alias", mr, 0, size);
    memory_region_add_subregion_overlap(cp_pcie_b_view, 0xB00000000ULL + base, alias, -2000 + prio);
}
static uint64_t cp_core_reset_pc;        /* the vCPU reset PC (the reset context's pc, set in init) */

/*
 * cp-reset-hold: a held core is reset and put in PSCI power-off (arm_set_cpu_off: power state
 * PSCI_OFF with halt_reason HALT_PSCI, halted, EXCP_HLT), so it executes nothing and takes no
 * interrupt. The devices, timers and the virtual clock keep running. Release resets the core and
 * starts it at the reset PC (cp_core_reset_pc: CP_BOOTROM_BASE with cp-bootrom), as the machine
 * reset did. arm_set_cpu_on is not used: its firmware reset would force another EL and mode.
 */
static void cp_core_hold_work(CPUState *cs, run_on_cpu_data data)
{
    cpu_reset(cs);
    arm_set_cpu_off(arm_cpu_mp_affinity(ARM_CPU(cs)));
}

static void cp_core_release_work(CPUState *cs, run_on_cpu_data data)
{
    cpu_reset(cs);
    cs->halted = 0;
    /* a core built with start_powered_off would stay PSCI_OFF after cpu_reset: the release powers it on */
    ARM_CPU(cs)->power_state = PSCI_ON;
    cpu_set_pc(cs, cp_core_reset_pc);   /* as cp_reset() does for the machine reset */
}

/*
 * AP SCU writes forwarded by the AP's spi0-link [O a6700 updater ud_spicom_boot.elf -c: CP_RESET <- 0,
 * CP_BOOTMODE <- 1, 1 ms, CP_RESET <- 1 (E6700007); W upstream cetus.c adds a 50 ms wait]:
 *   +0xF20 CP_BOOTMODE: [I, unproven] bit 0 is the CP strap BOOTMODE bit 2 (SPI monitor, [O A7IV
 *          Cetus ROM 0xFFFF1594]): +0xF10 then reads the cp-bootmode value with bit 2 = bit 0 of
 *          the AP word ([I] the updater then speaks the ROM monitor protocol, spicom.elf).
 *   +0xF1C CP_RESET: bit 0 = 0 holds the CP in reset (the VM is paused: no core runs); 0 -> 1
 *          releases it: a full machine reset (every core back at its reset vector, every device
 *          reset) and the VM runs again. 1 while running changes nothing.
 * Other offsets are refused with a log line. Every application is logged.
 */
static void cp_spi0_scu(void *opaque, uint32_t off, uint32_t val)
{
    if (off == 0xF20) {
        cp_scu_bootmode = (cp_spi0_bootmode_base & ~BIT(2)) | ((val & 1u) << 2);
        error_printf("a6700-cp: spi0-link AP CP_BOOTMODE <- 0x%x: BOOTMODE strap now 0x%x "
                     "[I bit0 -> strap bit2] (E6700003)\n", val, cp_scu_bootmode);
        return;
    }
    if (off != 0xF1C) {
        error_printf("a6700-cp: spi0-link SCU +0x%x <- 0x%x refused (only +0xF1C/+0xF20)\n",
                     off, val);
        return;
    }
    if (!(val & 1u)) {
        if (!cp_spi0_held) {
            cp_spi0_held = true;
            if (cp_reset_hold) {
                CPUState *cs;

                CPU_FOREACH(cs) {
                    if (cs->cluster_index != UNASSIGNED_CLUSTER_INDEX) {
                        continue;   /* plan AI: the Adam cluster is not held by CP_RESET */
                    }
                    async_run_on_cpu(cs, cp_core_hold_work, RUN_ON_CPU_NULL);
                }
                error_printf("a6700-cp: spi0-link AP CP_RESET <- 0x%x: CP cores held in reset (PSCI "
                             "off); the CP machine keeps running (cp-reset-hold, E6700003)\n", val);
            } else {
                vm_stop(RUN_STATE_PAUSED);
                error_printf("a6700-cp: spi0-link AP CP_RESET <- 0x%x: CP held in reset (VM "
                             "paused) (E6700003)\n", val);
            }
        }
        return;
    }
    if (!cp_spi0_held) {
        error_printf("a6700-cp: spi0-link AP CP_RESET <- 0x%x while running: no change\n", val);
        return;
    }
    cp_spi0_held = false;
    if (cp_reset_hold) {
        CPUState *cs;

        CPU_FOREACH(cs) {
            if (cs->cluster_index != UNASSIGNED_CLUSTER_INDEX) {
                continue;   /* plan AI: the Adam cluster is not released by CP_RESET */
            }
            async_run_on_cpu(cs, cp_core_release_work, RUN_ON_CPU_NULL);
        }
        a6700_spi0_redrive(cp_spi0_dev);
        a6700_sio_redrive_line();
        error_printf("a6700-cp: spi0-link AP CP_RESET <- 0x%x: CP cores released at 0x%llx "
                     "(cp-reset-hold, E6700003)\n", val, (unsigned long long)cp_core_reset_pc);
        return;
    }
    qemu_system_reset(SHUTDOWN_CAUSE_GUEST_RESET);
    a6700_spi0_redrive(cp_spi0_dev);
    a6700_sio_redrive_line();
    error_printf("a6700-cp: spi0-link AP CP_RESET <- 0x%x: CP released from reset (machine reset, "
                 "BOOTMODE 0x%x) (E6700003)\n", val, cp_scu_bootmode);
    vm_start();
}

static void cp_create_spi0(SonyA6700CpState *s, DeviceState *gpio, DeviceState *gic)
{
    DeviceState *dev = qdev_new(TYPE_A6700_SPI0);
    const char *req_s = cp_spi0_pin_str(s->spi0_req, CP_SPI0_REQ_DEFAULT);
    const char *ack_s = cp_spi0_pin_str(s->spi0_ack, CP_SPI0_ACK_DEFAULT);
    int req = cp_spi0_pin("cp-spi0-req", req_s);
    int ack = cp_spi0_pin("cp-spi0-ack", ack_s);
    bool link = s->spi0_link && *s->spi0_link;

    qdev_prop_set_uint32(dev, "role", A6700_SPI0_ROLE_SLAVE);
    if (link) {
        Chardev *chr = qemu_chr_find(s->spi0_link);

        if (!chr) {
            error_report("cp-spi0-link=%s: no chardev with that id (add -chardev ...,id=%s)",
                         s->spi0_link, s->spi0_link);
            exit(1);
        }
        qdev_prop_set_chr(dev, "chardev", chr);
    }
    a6700_spi0_set_boundary_apply(cp_spi0_boundary_apply);   /* resolved at init; the HELLO version depends on it */
    a6700_spi0_set_prsnt(cp_pcie_prsnt_net);                 /* plan Q.1 */
    a6700_spi0_set_mem_link(cp_pcie_mem_link);               /* plan Q.3: HELLO version 3 */
    a6700_spi0_set_mem_fill(cp_rec_fill);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0xF1017000ULL);
    qdev_connect_gpio_out_named(gpio, "drive", ack, qdev_get_gpio_in_named(dev, "line-in", 0));
    qdev_connect_gpio_out_named(dev, "line-out", 0, qdev_get_gpio_in(gpio, req));
    if (cp_pcie_prsnt_net) {
        /*
         * plan R.1: the net is P0.21 (the GPIO's "prsnt" output: WDATA when DIR is set, else 0 [A pull-down],
         * not the "drive" level); every change is a LINE id 2 frame to the AP.
         */
        qdev_connect_gpio_out_named(gpio, "prsnt", 0,
                                    qdev_get_gpio_in_named(dev, "prsnt-in", 0));
    }
    /* the CP's XPOWEROFF (P1.3): every change is a LINE id 7 frame to the AP */
    qdev_connect_gpio_out_named(gpio, "cpoff", 0, qdev_get_gpio_in_named(dev, "cpoff-in", 0));
    cp_spi0_bootmode_base = cp_scu_bootmode;
    a6700_spi0_set_scu_handler(dev, cp_spi0_scu, s);
    cp_spi0_dev = dev;
    if (cp_pcie_mem_link && !s->cp_link_dev) {
        /*
         * plan AM doorbell lines: CP P18.3 / P18.2 level changes are pulses on AP P17.4 / P17.3 (the peer wire [A]);
         * AP P18.9 / P18.8 pulses land on CP INTID 290 / 289, driven straight into the GIC as the old link did
         * (E9240 1.3: edge, core 0; SPI = INTID - 32).
         */
        qdev_connect_gpio_out_named(gpio, "out", 18 * 32 + 3, qdev_get_gpio_in_named(dev, "bell-in", 2));
        qdev_connect_gpio_out_named(gpio, "out", 18 * 32 + 2, qdev_get_gpio_in_named(dev, "bell-in", 3));
        qdev_connect_gpio_out_named(dev, "bell-out", 0, qdev_get_gpio_in(gic, 290 - 32));
        qdev_connect_gpio_out_named(dev, "bell-out", 1, qdev_get_gpio_in(gic, 289 - 32));
        error_printf("a6700-cp: plan AM doorbell lines on: CP P18.3 -> AP P17.4, P18.2 -> AP P17.3; AP P18.9 -> "
                     "INTID 290, P18.8 -> INTID 289 [A wire]\n");
    }
    error_printf("a6700-cp: SPI0 slave (a6700-spi0) at 0xF1017000, REQ in %s, ACK out %s, %s "
                 "(E6700003)\n", req_s, ack_s,
                 link ? "link on chardev (SCU CP_RESET/CP_BOOTMODE follow the AP)"
                      : "no link (no master: nothing is ever clocked)");
}

static bool cp_is_scu_plain(hwaddr abs)
{
    return cp_scu_straps && abs >= 0xF1388F10 && abs < 0xF1388F30;
}

/*
 * cp-ddr-phy (default on; file-scope, defined before cp_create_regs and cp_regs_write): the CP
 * DDRC block at 0xF105A000 (plain storage, the DDRC latches and the 0xF105A2CC seed), the DDR PHY
 * 0xF105E000..0xF1061FFF and the eFuse 0xF13B8000..0xF13B8013 (a6700-ddr.c). =off restores the
 * cp.unmapped refusal of these windows.
 *
 * cp-ddrc-cmd (plan W.1; default on, needs cp-ddr-phy): the CP DDRC command model of a6700-ddr.c
 * (WRMODE completion, INTACK bit 4, LPCMD/LPSTATE), with its own state here, as the AP's is in
 * sony-a6700.c. The state is saved as the E9413 blob "a6700-cp-ddrc-cmd" only when on. =off keeps the
 * DDRC plain storage (the cp-ddr-phy behaviour before plan W).
 */
static bool cp_ddr_phy = true;
static bool cp_ddrc_cmd = true;
static bool cp_ddrc_cmd_explicit;   /* cp-ddrc-cmd set by QOM (an explicit =on needs cp-ddr-phy) */
static A6700DdrcCmdState cp_ddrc_cmd_st;

/* Called from cp_regs_write after the store (any CpRegs). plan AG: the +0x810 word of the L2 groups */
static void cp_camcore_written(CpRegs *r, hwaddr word)
{
    hwaddr abs = r->base + word;

    if (cp_camcore && (abs == 0xF3830810ULL || abs == 0xF3930810ULL ||
                       abs == 0xF3A30810ULL || abs == 0xF3C30810ULL)) {
        r->r[word >> 2] &= ~(BIT(0) | BIT(16));     /* start and busy bits: complete at once, read 0 */
    }
}

/*
 * cp-slvsec (default on; file-scope cp_slvsec; no struct field, no qdev property change): the SLVS-EC M-PHY of the
 * image sensor link and its link controller, decoded from CetusSlvsecMphy::{initialize 0x38E3EC, startLane
 * 0x38EA70, stopLane 0x38EFAC}, CetusSlvsecDriver::{initialize 0x96FE5E, start 0x38DB8C, stop 0x96FECC} and
 * CetusSlvsecLink::{start 0x38E174, stop 0x38E208, status 0x38E29A}; the full decode is in prism-research
 * artifacts/a6700-work/cf-slvsec.md and docs/a6700-cp/models/C28-cp-slvsec-mphy.md.
 *
 * M-PHY 0xF1248000 (unit 0 = lanes 0..3) and 0xF1248100 (unit 1 = lanes 4..7), pointer table 0xDC7900.  Lane L
 * (L = 0..7, physical lane = map[L], map from 0xF591C6 = {7,6,5,4,0,1,2,3}) has its four words at
 * unit + 0x40 + 0x20 * (L & 3) + {0x00, 0x08, 0x0C, 0x10, 0x14}.
 *   [O] unit +0x08 bit 23 is set at 0x38E49A (after SCU 0xF1388004 = 1, 0xF1388314 = 0x200000 then 0x100000), the
 *       unit is configured, a delay helper 0x00BD1726 runs, then 0x38E6CE polls +0x08 bit 25 at most 0x2711 times
 *       per enabled unit (timeout: "initialize:(3)timeout", non-fatal, initialize goes on and returns 0).
 *   [A] bit 25 (PLL ready) reads 1 when the stored bit 23 is 1, with no delay: no code tests another reading and
 *       no source names the PLL lock time (the poll has no sleep, the driver delays before it).  It is derived
 *       from the stored word, so there is no saved state.
 *   [O] +0xD0 is a command word: the firmware writes lane-nibble groups (<<16, <<12, <<8, <<4, <<0) and then
 *       waits until the groups it wrote read 0 (startLane (7) at 0x38EC5A: nibble << 12 and << 8, 10001 reads;
 *       (15) at 0x38EE62: nibble << 4 and nibble, 1000 reads with a 1 delay unit between; stopLane (11) at
 *       0x38F230: all four groups, 100 reads).  [A] the commands (internal calibration steps) complete at once:
 *       +0xD0 reads 0.
 *   [O] startLane (16) polls lane word +0x08 (= unit + 0x48 + 0x20 * (L & 3)) bit 0 up to 0xC351 reads
 *       ("rx%dvalid timeout", non-fatal).  [I] this is the lane receiver locking to the sensor transmitter.  [A] the
 *       sensor of cp-imager-p2s sends on all lanes once the firmware has programmed it, with no lock time: bit 0
 *       reads 1 then.
 * Link controller 0xF3490000: plain storage; start (0x38E174) writes +0x6D0/+0x6D4 = 1 and waits (200 reads) for
 * +0x6F0 (+0x6F8) bit 0 and then +0x6F4 (+0x6FC) bit 0; stop (0x38E208) waits for +0x6E0 bit 8 (bit 10) to
 * clear.  [I] the +0x6F0.. words report a locked link: [A] bit 0 reads 1 under the same condition as RX_VALID.
 * Without it every link start times out, the frame after a restart is missed ("Lost CamCoreL0") and the sensor
 * recovery "S-Ele Refresh" repeats; it asserts after 11 tries.  Reads of the named status words are logged once.
 * Real camera RAM 20261213 [O]: Mphy object at 0x17FB28C: mode 0, lane map 07 06 05 04 00 01 02 03, mInitializedLane
 * 0xFF, mStartedLane 0xFF (initialize and startLane ran with all eight lanes).
 */
#define CP_MPHY_BASE        0xF1248000ULL
#define CP_MPHY_SIZE        0x200
#define CP_SLVLINK_BASE     0xF3490000ULL
#define CP_SLVLINK_SIZE     0x1000

static bool cp_slvsec = true;

enum {
    CPS_PHY_READY, CPS_PHY_CMD, CPS_LANE_RX, CPS_LINK_BUSY, CPS_LINK_STAT, CPS_NAMES
};
static const char *const cp_slvsec_name[CPS_NAMES] = {
    "MPHY unit +0x008 bit 25 PLL_READY (derived from bit 23) [A]",
    "MPHY unit +0xD0 CMD_BUSY (commands complete at once, reads 0) [A]",
    "MPHY lane +0x08 bit 0 RX_VALID (set once the sensor is programmed) [A]",
    "LINK +0x6E0 STOP_BUSY bits 8/10 (plain storage, reads 0) [I]",
    "LINK +0x6F0..0x6FC bit 0 LOCK status (set once the sensor is programmed) [A]",
};
static uint64_t cp_slvsec_hits[CPS_NAMES];

static void cp_slvsec_note(unsigned n, hwaddr abs, uint32_t v)
{
    if (!cp_slvsec_hits[n]++) {
        error_printf("a6700-cp-slvsec: first read of %s: 0x%" HWADDR_PRIx " -> 0x%x\n", cp_slvsec_name[n], abs, v);
    }
}

static bool cp_p2s_sensor_programmed(void);

static uint32_t cp_slvsec_read(CpRegs *r, hwaddr word, uint32_t v)
{
    if (!cp_slvsec) {
        return v;
    }
    if (r->base == CP_MPHY_BASE) {
        unsigned off = word & 0xFF;

        if (off == 0x08) {
            v = (v & ~BIT(25)) | ((v & BIT(23)) ? BIT(25) : 0);
            cp_slvsec_note(CPS_PHY_READY, r->base + word, v);
        } else if (off == 0xD0) {
            v = 0;
            cp_slvsec_note(CPS_PHY_CMD, r->base + word, v);
        } else if (off >= 0x48 && off < 0xC0 && ((off - 0x48) & 0x1F) == 0) {
            v |= cp_p2s_sensor_programmed();
            cp_slvsec_note(CPS_LANE_RX, r->base + word, v);
        }
    } else if (r->base == CP_SLVLINK_BASE) {
        if (word == 0x6E0) {
            cp_slvsec_note(CPS_LINK_BUSY, r->base + word, v);
        } else if (word >= 0x6F0 && word <= 0x6FC) {
            v |= cp_p2s_sensor_programmed();
            cp_slvsec_note(CPS_LINK_STAT, r->base + word, v);
        }
    }
    return v;
}

static void cp_slvsec_exit(Notifier *n, void *data)
{
    unsigned i;

    for (i = 0; i < CPS_NAMES; i++) {
        error_printf("a6700-cp-slvsec: %" PRIu64 " reads of %s\n", cp_slvsec_hits[i], cp_slvsec_name[i]);
    }
}

/*
 * cp-imager-p2s (default on; file-scope cp_imager_p2s): the sensor control channel, the "P2S" controller of the
 * CP image-sensor driver (strings "IMG:P2S..."), decoded from the IMX684-class control object
 * (Camera::Imager::IMX684::C_ImagerCtrl_IMX684, vtable 0xDC7A28; object at 0x17FAD98 in the real RAM), its
 * P2SController (object + 0xB4) and the register layer 0x970400..0x970900.  Registers (the cp-hs window
 * 0xF4800000; table 0xDC7908 = {0xF4800300, 0xF4800800, 0xF4800900}, channel 0 only):
 *   +0x304 bit 0 and +0x308 [2:0]: configuration from table 0x38F6B0 {0,1,1,2,2,3,3}[idx]; idx = ctrl+0x424 - 1
 *        (write frames idx 3 = 2, read-back frames idx 1 = 1 [I]; real RAM ctrl+0x424 = 4);
 *   +0x300 bit 0: channel start/arm (0x970792, set before the data is loaded); +0x30C [9:0] := 0 (0x9707A8);
 *   +0x340..: TX words (0x9707BE, at most 0x403 bytes), copied as stored, byte k = word k/4 >> 8*(k%4);
 *   +0xA00..: RX words (0x9707E8);
 *   +0x800: written 3 by 0x970756 (before arming) and mode (3 or 0) by 0x38F798 after the data load; +0x808: a
 *        register-sync latch in mode 3 (write 1, read back 1, write 0; "P2S reg_sync error" otherwise);
 *   +0x904 bit 0: write 1 clears the interrupt status; +0x908 bit 0: interrupt enable (0x970802 / 0x97081C);
 *   interrupt: INTID 0x24 (cpmap slot 36, handler 0x38F75C tail-calls the ISR 0x9705D0, which writes +0x904 and
 *   sets event flag 0x1E; P2SWaitTransComp 0x38F568 waits for that flag for 2 ticks and otherwise resets the
 *   controller through 0x9704DA).
 * Frames [O, from the builders 0x971674 (write) and 0x971730 (read)]: elements {0x81, n, cmd, addr_hi, addr_lo,
 * data...}; n = bytes after the n byte (patched when the element is closed, 0x970580), cmd = 0x81 write / 0x82
 * read [I], consecutive addresses extend one element, a 0 byte ends the frame.  A read element carries 4 dummy
 * data bytes per added register.  [I] the first two bytes (0x81, n) are P2S framing and not on the sensor wire:
 * the wire is cmd, addr_hi, addr_lo, data.  [A] the controller launches the frame at the first +0x800 write after
 * +0x300 bit 0 was set and TX data was loaded, takes 10 us + 1 us per byte, then raises INTID 36 (level, gated by
 * +0x908 bit 0, cleared by +0x904 bit 0) and clears the start bit.
 * Sensor side [A, never a real sensor value]: a register file of 4096 bytes behind the frame addresses.  A write
 * element stores its data; a read element of k registers (n = 3 + 4k, builder 0x971730) is answered with the
 * stored value of address + i in RX wire byte (wire offset of the element + 3 + i), i < k: 0x97066C drops
 * [ctrl+0x428] + 1 = 3 RX bytes, copies the following bytes in wire order (ceil((k + 3) / 4) words) and its
 * caller 0x97143A asks for k [O], so the value of register i is byte i of its output; wire byte j sits in RX
 * word j / 4 at bits 31 - 8 * (j % 4) downwards [I].  A register that was never
 * written reads 0 and is logged by name "SENSOR_REG_0xNNN never written [U]" (first 32): no chip id, status or
 * calibration value of a real sensor is known, so none is made up.
 * The sensor start sequence itself is in prism-research artifacts/a6700-work/cf-slvsec.md.
 */
#define CP_P2S_BASE         0xF4800000ULL
#define CP_P2S_INTID        36
#define CP_P2S_TX           0x340
#define CP_P2S_RX           0xA00
#define CP_P2S_MAXB         0x400
#define CP_P2S_NREG         0x1000
#define CP_P2S_BASE_NS      10000
#define CP_P2S_BYTE_NS      1000

static bool cp_imager_p2s = true;

typedef struct CpP2s {
    uint32_t *r;                /* cp-hs words (keep) */
    qemu_irq irq;               /* GIC input INTID - 32 (keep) */
    QEMUTimer *timer;           /* transfer end (keep) */
    Notifier exit_notifier;     /* keep */
    bool armed;                 /* +0x300 bit 0 written 1, not yet launched */
    bool loaded;                /* TX data written since arming */
    bool busy;                  /* launched, completion pending */
    bool pending;               /* interrupt status */
    uint8_t sreg[CP_P2S_NREG];  /* sensor register file */
    uint8_t svalid[CP_P2S_NREG];
    uint32_t frames, reads, writes, bytes, bad, unwritten, raised, busy_restart, logged;
} CpP2s;

static CpP2s *cp_p2s;

static bool cp_p2s_sensor_programmed(void)
{
    return cp_p2s && cp_p2s->writes;
}

static void cp_p2s_line(CpP2s *m)
{
    qemu_set_irq(m->irq, m->pending && (m->r[0x908 >> 2] & 1));
}

static uint8_t cp_p2s_tx_byte(CpP2s *m, unsigned k)
{
    return (m->r[(CP_P2S_TX >> 2) + (k >> 2)] >> (8 * (k & 3))) & 0xFF;
}

static void cp_p2s_rx_put(CpP2s *m, unsigned j, uint8_t b)
{
    uint32_t *w = &m->r[(CP_P2S_RX >> 2) + (j >> 2)];
    unsigned sh = 24 - 8 * (j & 3);

    *w = (*w & ~(0xFFu << sh)) | ((uint32_t)b << sh);
}

/* Decode the loaded frame; returns its length in bytes. */
static unsigned cp_p2s_frame(CpP2s *m)
{
    unsigned pos = 0, wire = 0, i;

    memset(&m->r[CP_P2S_RX >> 2], 0, CP_P2S_MAXB);
    while (pos + 5 <= CP_P2S_MAXB && cp_p2s_tx_byte(m, pos) != 0) {
        unsigned n = cp_p2s_tx_byte(m, pos + 1);
        unsigned cmd = cp_p2s_tx_byte(m, pos + 2);
        unsigned addr = (cp_p2s_tx_byte(m, pos + 3) << 8) | cp_p2s_tx_byte(m, pos + 4);
        bool rd = cmd == 0x82;
        /* registers in the element: a read carries 4 dummy bytes per register */
        unsigned cnt = n < 3 ? 0 : rd ? (n - 3) / 4 : n - 3;

        if (cp_p2s_tx_byte(m, pos) != 0x81 || n < 4 || (cmd != 0x81 && cmd != 0x82) || (rd && (n - 3) % 4) ||
            pos + 2 + n > CP_P2S_MAXB) {
            m->bad++;
            error_printf("a6700-cp-p2s: frame %u: bad element at %u: %02x %02x %02x %02x %02x [U]\n", m->frames, pos,
                         cp_p2s_tx_byte(m, pos), cp_p2s_tx_byte(m, pos + 1), cp_p2s_tx_byte(m, pos + 2),
                         cp_p2s_tx_byte(m, pos + 3), cp_p2s_tx_byte(m, pos + 4));
            return pos;
        }
        for (i = 0; i < cnt; i++) {
            unsigned a = addr + i;

            if (a >= CP_P2S_NREG) {
                m->bad++;
                error_printf("a6700-cp-p2s: SENSOR_REG_0x%04x outside the 4 KiB register file [U]\n", a);
            } else if (rd) {
                if (!m->svalid[a] && m->unwritten++ < 32) {
                    error_printf("a6700-cp-p2s: read of SENSOR_REG_0x%04x never written: reads 0, not a "
                                 "real sensor value [U]\n", a);
                }
                cp_p2s_rx_put(m, wire + 3 + i, m->sreg[a]);
                m->reads++;
            } else {
                m->sreg[a] = cp_p2s_tx_byte(m, pos + 5 + i);
                m->svalid[a] = 1;
                m->writes++;
            }
        }
        if (m->logged < 96) {
            m->logged++;
            error_printf("a6700-cp-p2s: frame %u %s SENSOR_REG_0x%04x x%u\n", m->frames, rd ? "read" : "write",
                         addr, cnt);
        }
        pos += 2 + n;
        wire += n;
    }
    return pos + 1;
}

static void cp_p2s_arm_timer(CpP2s *m, unsigned bytes)
{
    timer_mod(m->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CP_P2S_BASE_NS + (int64_t)bytes * CP_P2S_BYTE_NS);
}

static void cp_p2s_launch(CpP2s *m)
{
    unsigned len;

    if (m->busy) {
        m->busy_restart++;
        error_printf("a6700-cp-p2s: launch while a frame is pending: the earlier frame is dropped [U]\n");
    }
    len = cp_p2s_frame(m);
    m->frames++;
    m->bytes += len;
    m->armed = false;
    m->loaded = false;
    m->busy = true;
    cp_p2s_arm_timer(m, len);
}

static void cp_p2s_fire(void *opaque)
{
    CpP2s *m = opaque;

    m->busy = false;
    m->r[0x300 >> 2] &= ~1u;            /* [A] the start bit self-clears at the end of the frame */
    m->pending = true;
    m->raised++;
    cp_p2s_line(m);
}

static uint32_t cp_p2s_read(CpRegs *r, hwaddr word, uint32_t v)
{
    if (!cp_p2s || r->base != CP_P2S_BASE || word != 0x904) {
        return v;
    }
    return cp_p2s->pending ? 1 : 0;
}

static void cp_p2s_written(CpRegs *r, hwaddr word)
{
    CpP2s *m = cp_p2s;

    if (!m || r->base != CP_P2S_BASE) {
        return;
    }
    if (word == 0x300) {
        if (r->r[word >> 2] & 1) {
            m->armed = true;
            m->loaded = false;
        }
    } else if (word >= CP_P2S_TX && word < CP_P2S_TX + CP_P2S_MAXB) {
        if (m->armed) {
            m->loaded = true;
        }
    } else if (word == 0x800) {
        if (m->armed && m->loaded) {
            cp_p2s_launch(m);
        }
    } else if (word == 0x904) {
        if (r->r[word >> 2] & 1) {
            m->pending = false;
            cp_p2s_line(m);
        }
    } else if (word == 0x908) {
        cp_p2s_line(m);
    }
}

static void cp_p2s_exit(Notifier *n, void *data)
{
    CpP2s *m = cp_p2s;

    error_printf("a6700-cp-p2s: exit: frames %u (write regs %u, read regs %u, bytes %u, bad %u, unwritten reads %u, "
                 "dropped %u), interrupts raised %u\n", m->frames, m->writes, m->reads, m->bytes, m->bad,
                 m->unwritten, m->busy_restart, m->raised);
}

static void cp_p2s_create(CpRegs *win, DeviceState *gic)
{
    CpP2s *m = g_new0(CpP2s, 1);
    A6700SnapBlob *b;

    m->r = win->r;
    m->irq = qdev_get_gpio_in(gic, CP_P2S_INTID - 32);
    m->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_p2s_fire, m);
    b = a6700_snap_register("cp-imager-p2s", 0, m, sizeof(*m));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpP2s, r));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpP2s, irq));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpP2s, timer));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpP2s, exit_notifier));
    a6700_snap_timer(b, m->timer);
    cp_p2s = m;
    m->exit_notifier.notify = cp_p2s_exit;
    qemu_add_exit_notifier(&m->exit_notifier);
    error_printf("sony-a6700-cp: cp-imager-p2s=on: sensor control channel 0xF4800300/0x800/0x900 (INTID %d level, "
                 "frame launch at the +0x800 write after the TX load [A], 10 us + 1 us per byte [A]); sensor side "
                 "is a 4 KiB register file of what the firmware wrote [A], never-written registers read 0 [U]\n",
                 CP_P2S_INTID);
}

/*
 * The scene of the simulated sensor [A]: a static test pattern (owner decision) in sensor coordinates, as RAW
 * samples.  With cp-scene-file it is a host picture instead (below).  Active area 2072 x 1382 = the geometry of the L0 write ports (+0x24 = 4144 bytes of 16-bit containers,
 * 1382 lines) [I].  CFA order RGGB, 14-bit samples, black level 512, white 16383: what the camera's own raw files
 * declare [O]; no sensor register or CamCore setting that fixes them is decoded.  Upper two thirds: 8 colour bars (white, yellow, cyan, green, magenta, red, blue, black);
 * below: a grey ramp, black at the left; a white frame at the edge, 8 lines wide so it survives the reduction to
 * the 720 x 480 panel; a black "L" in the top left corner.
 */
#define CP_SCENE_FRAME  8
#define CP_SCENE_W      2072
#define CP_SCENE_H      1382
#define CP_SCENE_BLACK  512
#define CP_SCENE_WHITE  16383
#define CP_SCENE_BOX    192         /* the moving square: a black rim around a white core */
#define CP_SCENE_STEP   24          /* its step per sensor frame */

/* The sensor frame being delivered (CpCev.frames; file scope, not saved). */
static uint32_t cp_scene_frame;

/*
 * cp-opd (default on): the sensor collects light, and the OPD engine measures it.  Light per pixel, relative to
 * saturation = scene x E / (CP_OPD_SCENE x N^2), clipped at 1; E = integration units x sensor gain, N the lens's
 * aperture.  Both pictures (live view and RAW still) and the OPD statistics use it.
 * [O] registers (SetExposure 0x38FCF0, SetRead 0x3901FC): 0x12/13 SVR, 0x16/17 SHR, 0x2E/2F analogue gain code;
 *     gain = 4095 / (4095 - code) (0x972284).
 * [I] units = (SVR + 1) x CP_P2S_V - SHR.  [A] CP_P2S_V = 920, fitted to the registers of live view at set shutter
 *     times (1/60 = 341 units, and E = 475 x ISO x seconds for 1/250..1/30, ISO 80 and 400).
 * [I] a still frame's readout has its own V total (register read at its start), and SHR counts its lines; that
 *     whole frame lasts what 2 x CP_P2S_V units of live view do (at the half press both show 1/60).
 * [I] 0x2D bit 0 (SetRead 0x3901FC, request byte) switches the conversion gain: set = high.  Low gain collects
 *     CP_P2S_CG_RATIO times less per code, read off a half press at F2.8, where live view goes from high to low
 *     gain under the same scene and exposure target.
 * [A] the scene: 200 cd/m2 at a pattern value of 255, lens transmission 0.65, saturation-based ISO 100 at gain 1,
 *     which gives CP_OPD_SCENE = 475 x 78 / (0.65 x 200).  The pattern's values are linear light.
 * cp-dgain (default on): [O] the body's digital gain ("PQD_DigitalGain" 0xAB2744, per frame) is the linear word
 *     4096 = 1.0 that 0x78168C writes at +0x4410 of the unit: 0xF3C10000 per photo live view frame, 0xF3610000 per
 *     movie frame.  The live view and movie pictures are multiplied by it.  [I] which unit serves which picture,
 *     from the write counts of traced runs.  [I] OPD measures after it (the live unit's): with statistics that did not
 *     show the gain, the firmware raised it without end (A mode, F11).  [U] the movie unit's gain in OPD.  The still's
 *     gain is not applied ([U]: the one still write seen was 1.0, after the RAW's time).
 * [O] in live view the firmware writes a new shutter one sensor frame (SVR + 1 camera V) before the analogue and
 *     digital gain that go with it (int-mf-1: the product is equal before and after, 1.9 times off in between; the
 *     same distance at SVR 3 in int-af-1).  [I] so registers count from the next frame start, and the
 *     shutter then needs one more frame than the gains: cp_scene_latch() keeps what the running frame uses.
 */
#define CP_SGC_VTOTAL     0xF3481020ULL   /* the sensor sync generator's V total */
#define CP_P2S_V            920
#define CP_P2S_STILL_UNITS  (2 * CP_P2S_V)
#define CP_P2S_CG_RATIO     3.0
#define CP_OPD_SCENE        285.0
#define CP_DGAIN_LIVE       0xF3C14410
#define CP_DGAIN_MOVIE      0xF3614410
static bool cp_dgain = true;
static bool cp_opd = true;
static bool cp_scene_exposed;           /* the three below follow the registers; derived, any value restores */
static double cp_scene_f;
static uint8_t cp_scene_lut[256];
static uint8_t cp_scene_pic[256];       /* the picture's level of pattern value v: the exposure, then the unit's curve */
static unsigned cp_scene_pic_unit;      /* the unit that cp_scene_pic was built for */

/*
 * The picture processor's tone curve (PQD gamma), read from the registers the firmware programs [O, int-mf-1,
 * int-mf-2, int-rec-1, int-af-1: CamCore pages 0xF3C3B000 (live unit) and 0xF3A3B000 (movie unit), both 0xF3x3A000
 * pages carry the same layout].  [O] +0xD00: 128 words, 17 bits, 0x20000 = 1.0; +0xC0C..+0xC38: 12 words, the
 * shift of each octave segment; +0xC40: the output at input 0.  [I] the knots are the firmware's own: input 16 bit
 * (0xFFFF = sensor saturation), segment 0 covers [0, 0x20), segment i [0x20 << (i - 1), 0x20 << i) with 2^shift
 * equal steps, in all 128 knots; entry n is the output at knot n + 1; between knots it is linear and beyond the last
 * knot it stays [A].  The statistics of the OPD stay before the curve [I]: the firmware's reference for a Log
 * profile (0x380 of 0xFFFF) is the Log curve's own middle grey, 0.41 of its output.  A unit whose table was never
 * written (all zero) is a linear curve.  RAW stays linear.
 */
#define CP_GAMMA_LIVE       0xF3C3B000ULL
#define CP_GAMMA_MOVIE      0xF3A3B000ULL
#define CP_GAMMA_KNOTS      128
/*
 * The curve's input per unit of OPD level.  Movie unit 1.0: [I] the firmware's Log reference (0x380 of 0xFFFF) then
 * comes out at 0.411, the middle grey of S-Log3.  Live unit [A] 0.25: the photo reference (0x2880, 0.158) would
 * otherwise land at 0.85 of the output, while the standard curve's middle grey 0.45 is at an input of 0.039.  The
 * stage between the two is [U]; ISO and shutter come from the statistics and do not depend on it.
 */
static const double cp_gamma_in[2] = { 0.25, 1.0 };

typedef struct CpGamma {
    uint32_t word[CP_GAMMA_KNOTS + 14];     /* the registers as read: table, then +0xC0C..+0xC40 */
    uint32_t x[CP_GAMMA_KNOTS + 1], y[CP_GAMMA_KNOTS + 1];
    bool valid;
} CpGamma;

static CpGamma cp_gamma[2];

/* Read the unit's curve; true when it differs from the one held. */
static bool cp_gamma_sync(unsigned unit)
{
    CpGamma *g = &cp_gamma[unit];
    hwaddr base = unit ? CP_GAMMA_MOVIE : CP_GAMMA_LIVE;
    uint32_t w[CP_GAMMA_KNOTS + 14];
    unsigned n;

    if (address_space_read(&address_space_memory, base + 0xD00, MEMTXATTRS_UNSPECIFIED, w,
                           4 * CP_GAMMA_KNOTS) != MEMTX_OK ||
        address_space_read(&address_space_memory, base + 0xC0C, MEMTXATTRS_UNSPECIFIED, w + CP_GAMMA_KNOTS, 56) !=
        MEMTX_OK) {
        return false;
    }
    if (!memcmp(w, g->word, sizeof(w))) {
        return false;
    }
    memcpy(g->word, w, sizeof(w));
    g->valid = w[CP_GAMMA_KNOTS - 1] != 0;
    g->x[0] = 0;
    g->y[0] = le32_to_cpu(w[CP_GAMMA_KNOTS + 13]);
    n = 1;
    for (unsigned i = 0; i < 12 && n <= CP_GAMMA_KNOTS; i++) {
        uint32_t seg = (i ? 0x20u << (i - 1) : 0x20u), start = i ? seg : 0;
        unsigned shift = MIN(le32_to_cpu(w[CP_GAMMA_KNOTS + i]), 5u);

        for (unsigned k = 1; k <= 1u << shift && n <= CP_GAMMA_KNOTS; k++, n++) {
            g->x[n] = MIN(start + k * (seg >> shift), 0xFFFFu);
        }
    }
    for (n = 1; n <= CP_GAMMA_KNOTS; n++) {
        g->y[n] = le32_to_cpu(w[n - 1]);
    }
    return true;
}

/* The curve's output, 0x20000 = 1.0, at a linear input of 0..1. */
static double cp_gamma_eval(unsigned unit, double in)
{
    const CpGamma *g = &cp_gamma[unit];
    double x = in * 65535.0;
    unsigned lo = 0, hi = CP_GAMMA_KNOTS;

    if (!g->valid) {
        return in * 131072.0;
    }
    if (x >= g->x[CP_GAMMA_KNOTS]) {
        return g->y[CP_GAMMA_KNOTS];
    }
    while (hi - lo > 1) {
        unsigned mid = (lo + hi) / 2;

        if (g->x[mid] <= x) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return g->y[lo] + ((double)g->y[hi] - g->y[lo]) * (x - g->x[lo]) / (g->x[hi] - g->x[lo]);
}

/* 8-bit picture level of a linear input of 0..1 through the unit's curve. */
static uint8_t cp_gamma_level(unsigned unit, double in)
{
    return MIN(cp_gamma_eval(unit, MIN(in, 1.0)) * 255.0 / 131072.0 + 0.5, 255.0);
}

/* what the running live view sensor frame uses; units 0: nothing latched, the registers count as they are */
static struct { double units, next_units, gain, live, movie; } cp_scene_live;

/* Integration units of the live view registers; 0 while they do not fit together (written one after the other). */
static double cp_scene_live_units(const uint8_t *r)
{
    double v = ((r[0x12] | r[0x13] << 8) + 1.0) * CP_P2S_V, shr = r[0x16] | r[0x17] << 8;

    /*
     * [I] a shutter past the frame's end means SVR and SHR are between two settings (seen after a still: SVR 0 with
     * the live view's SHR).  The frame then lasts what the sync generator's V total says: in steady live view that
     * register + 1 is twice (SVR + 1) x CP_P2S_V.
     */
    if (shr >= v) {
        uint32_t vt = address_space_ldl_le(&address_space_memory, CP_SGC_VTOTAL, MEMTXATTRS_UNSPECIFIED, NULL);

        v = MAX(v, ((vt & 0x3FFF) + 1) / 2.0);
    }
    return MAX(v - shr, 0.0);
}

/* Sensor gain times conversion gain. */
static double cp_scene_gain(const uint8_t *r)
{
    return 4095.0 / (4095 - MIN(r[0x2E] | (r[0x2F] & 0xF) << 8, 4094)) / (r[0x2D] & 1 ? 1.0 : CP_P2S_CG_RATIO);
}

static double cp_scene_dgain(hwaddr reg)
{
    uint32_t word = address_space_ldl_le(&address_space_memory, reg, MEMTXATTRS_UNSPECIFIED, NULL);

    return cp_dgain && word ? word / 4096.0 : 1.0;      /* 0: not written yet */
}

/* Camera V number `v` starts; restart: the sensor was stopped before it. */
static void cp_scene_latch(uint32_t v, bool restart)
{
    const uint8_t *r = cp_p2s->sreg;
    double units = cp_scene_live_units(r);

    if (restart) {
        cp_scene_live.units = cp_scene_live.next_units = 0;
    } else if (v % ((r[0x12] | r[0x13] << 8) + 1)) {
        return;                         /* no frame of the sensor starts in this V */
    }
    cp_scene_live.units = cp_scene_live.next_units ? cp_scene_live.next_units : units;
    cp_scene_live.next_units = units;
    cp_scene_live.gain = cp_scene_gain(r);
    cp_scene_live.live = cp_scene_dgain(CP_DGAIN_LIVE);
    cp_scene_live.movie = cp_scene_dgain(CP_DGAIN_MOVIE);
}

/* still_v: the V total of a still frame's readout, 0 for live view; dgain: the picture's gain register, or 0. */
static void cp_scene_expose(unsigned still_v, hwaddr dgain)
{
    const uint8_t *r = cp_p2s ? cp_p2s->sreg : NULL;
    unsigned shr, unit;
    bool curve;
    double f, g = 1.0;

    if (!cp_opd || !r || !cp_p2s->svalid[0x16] || !cp_p2s->svalid[0x2E]) {
        cp_scene_exposed = false;
        return;
    }
    shr = r[0x16] | r[0x17] << 8;
    if (still_v) {
        f = MAX((still_v - (double)shr) * CP_P2S_STILL_UNITS / still_v, 1.0) * cp_scene_gain(r);
    } else if (cp_scene_live.units) {
        g = dgain == CP_DGAIN_MOVIE ? cp_scene_live.movie : cp_scene_live.live;
        f = cp_scene_live.units * cp_scene_live.gain;
    } else {
        g = cp_scene_dgain(dgain);
        f = MAX(cp_scene_live_units(r), 1.0) * cp_scene_gain(r);
    }
    f *= g / CP_OPD_SCENE / pow(2.0, (a6700_lens_aperture() - 0x1000) / 256.0);
    unit = dgain == CP_DGAIN_MOVIE;
    curve = cp_gamma_sync(unit);
    if (!cp_scene_exposed || f != cp_scene_f || curve || unit != cp_scene_pic_unit) {
        cp_scene_f = f;
        cp_scene_pic_unit = unit;
        for (unsigned v = 0; v < 256; v++) {
            cp_scene_lut[v] = MIN(v * f + 0.5, 255.0);
            cp_scene_pic[v] = cp_gamma_level(unit, v * f / 255.0 * cp_gamma_in[unit]);
        }
        cp_scene_exposed = true;
    }
}

/*
 * cp-scene-file (owner decision 2026-12-30; empty: the test pattern): the scene is the newest picture of a host file,
 * written by scene-webcam.swift [A].  A 64-byte header (magic, width, height, buffer count, sequence number), then the
 * buffers: CP_SCENE_W x CP_SCENE_H pixels of 8-bit linear-light R, G, B.  The writer fills buffer (seq + 1) % count
 * and then publishes seq + 1.  One picture is taken when a new sensor frame starts to be delivered and held for that
 * frame.  A still takes one at the end of its readout: all of its RAW comes from it, and the development reads that RAW.  The file is not guest
 * state: a run with it neither loads nor saves a boot checkpoint (the launcher boots from ROM).
 */
#define CP_SCENE_HEAD   64
#define CP_SCENE_BYTES  (CP_SCENE_W * CP_SCENE_H * 3)

typedef struct CpSceneHead {
    char magic[8];              /* "A6SCENE1" */
    uint32_t width, height, buffers, zero;
    uint64_t seq;               /* of the newest complete picture; 0: none yet */
} CpSceneHead;

static char *cp_scene_path;
static const uint8_t *cp_scene_file;        /* the mapping; NULL: the test pattern */
static uint8_t *cp_scene_held, *cp_scene_next;
static uint64_t cp_scene_seq;               /* of the held picture */

/* Hold the newest complete picture; a writer that overtakes the copy leaves the old one. */
static void cp_scene_load(void)
{
    const CpSceneHead *h = (const CpSceneHead *)cp_scene_file;

    for (unsigned attempt = 0; attempt < 4; attempt++) {
        uint64_t seq = qatomic_load_acquire(&h->seq);
        uint8_t *t;

        if (seq == cp_scene_seq) {
            return;
        }
        memcpy(cp_scene_next, cp_scene_file + CP_SCENE_HEAD + seq % h->buffers * CP_SCENE_BYTES, CP_SCENE_BYTES);
        smp_rmb();
        if (qatomic_read(&h->seq) - seq < h->buffers - 1) {
            t = cp_scene_held;
            cp_scene_held = cp_scene_next;
            cp_scene_next = t;
            cp_scene_seq = seq;
            return;
        }
    }
}

/* Live view sensor frame `frame` is being delivered. */
static void cp_scene_take(uint32_t frame)
{
    if (cp_scene_file && frame != cp_scene_frame) {
        cp_scene_load();
    }
    cp_scene_frame = frame;
}

static void cp_scene_open(void)
{
    const CpSceneHead *h;
    const char *why = "not supported on this host";

    if (!cp_scene_path || !*cp_scene_path) {
        return;
    }
#ifndef _WIN32
    {
        struct stat st;
        int fd = open(cp_scene_path, O_RDONLY);
        void *map;

        if (fd < 0 || fstat(fd, &st)) {
            why = strerror(errno);
        } else if (st.st_size < CP_SCENE_HEAD + 2 * (off_t)CP_SCENE_BYTES) {
            why = "too short for two pictures";
        } else if ((map = mmap(NULL, st.st_size, PROT_READ, MAP_SHARED, fd, 0)) == MAP_FAILED) {
            why = strerror(errno);
        } else {
            h = map;
            if (memcmp(h->magic, "A6SCENE1", 8) || h->width != CP_SCENE_W || h->height != CP_SCENE_H) {
                why = "not a scene file of this sensor size";
            } else if (h->buffers < 2 || h->buffers > 8 ||
                       st.st_size < CP_SCENE_HEAD + h->buffers * (off_t)CP_SCENE_BYTES || !h->seq) {
                why = "no complete picture in it";
            } else {
                cp_scene_file = map;
                cp_scene_held = g_malloc0(CP_SCENE_BYTES);
                cp_scene_next = g_malloc0(CP_SCENE_BYTES);
                cp_scene_load();
                why = cp_scene_seq ? NULL : "no picture could be read while the writer runs";
            }
        }
        if (fd >= 0) {
            close(fd);
        }
    }
#endif
    if (why) {
        error_report("sony-a6700-cp: cp-scene-file %s: %s", cp_scene_path, why);
        exit(1);
    }
}

/* 8-bit R, G, B of the scene at one sensor position, before the exposure. */
static void cp_scene_pat(unsigned x, unsigned y, uint8_t c[3])
{
    if (cp_scene_file) {
        const uint8_t *p = cp_scene_held +
                           (MIN(y, CP_SCENE_H - 1u) * CP_SCENE_W + MIN(x, CP_SCENE_W - 1u)) * 3;

        c[0] = p[0];
        c[1] = p[1];
        c[2] = p[2];
        return;
    }

    static const uint8_t bar[8] = { 7, 6, 3, 2, 5, 4, 1, 0 };     /* bit 2 R, bit 1 G, bit 0 B */
    bool mark = (x >= 32 && x < 64 && y >= 32 && y < 224) || (x >= 32 && x < 160 && y >= 192 && y < 224);
    unsigned rgb = bar[x * 8 / CP_SCENE_W];
    /* [A] a square that crosses the middle of the picture, placed by the frame count, so motion shows */
    unsigned bx = x - cp_scene_frame * CP_SCENE_STEP % (CP_SCENE_W - CP_SCENE_BOX);
    unsigned by = y - (CP_SCENE_H - CP_SCENE_BOX) / 2;

    if (x < CP_SCENE_FRAME || y < CP_SCENE_FRAME || x >= CP_SCENE_W - CP_SCENE_FRAME ||
        y >= CP_SCENE_H - CP_SCENE_FRAME) {
        c[0] = c[1] = c[2] = 255;
    } else if (bx < CP_SCENE_BOX && by < CP_SCENE_BOX) {
        bool core = bx - CP_SCENE_BOX / 4 < CP_SCENE_BOX / 2 && by - CP_SCENE_BOX / 4 < CP_SCENE_BOX / 2;

        c[0] = c[1] = c[2] = core ? 255 : 0;
    } else if (mark) {
        c[0] = c[1] = c[2] = 0;
    } else if (y < CP_SCENE_H * 2 / 3) {
        c[0] = rgb & 4 ? 255 : 0;
        c[1] = rgb & 2 ? 255 : 0;
        c[2] = rgb & 1 ? 255 : 0;
    } else {
        c[0] = c[1] = c[2] = x * 255 / (CP_SCENE_W - 1);
    }
}

/* The same after the exposure (the RAW's and the statistics' linear light). */
static void cp_scene_rgb(unsigned x, unsigned y, uint8_t c[3])
{
    cp_scene_pat(x, y, c);
    if (cp_scene_exposed) {
        c[0] = cp_scene_lut[c[0]];
        c[1] = cp_scene_lut[c[1]];
        c[2] = cp_scene_lut[c[2]];
    }
}

/* Everything cp_scene_rgb() takes from y: rows with the same value are the same picture row. */
static unsigned cp_scene_row(unsigned y)
{
    unsigned by = y - (CP_SCENE_H - CP_SCENE_BOX) / 2;

    if (cp_scene_file) {
        return y;               /* a host picture: no two rows are known to be equal */
    }
    return (y < CP_SCENE_FRAME || y >= CP_SCENE_H - CP_SCENE_FRAME) | (y >= 32 && y < 224) << 1 |
           (y >= 192 && y < 224) << 2 | (by < CP_SCENE_BOX) << 3 |
           (by - CP_SCENE_BOX / 4 < CP_SCENE_BOX / 2) << 4 | (y < CP_SCENE_H * 2 / 3) << 5;
}

/*
 * One OPD job (start: 1 to 0xF3590310): [O] 9 x 11 zones of 12 bytes (+0 count, +4 sum A, +8 B = zone brightness;
 * 0x334880) in the output area named by 0xF35917DC, slots +0x6000 and +0x10000, status 0x1000 for both.  [I] B is a
 * mean, 0x1FFFF at saturation.  [I] the 16-byte colour records at +0x78C are neutral, the other words their
 * mid value 0x2000; [A] A = 14-bit sum of the zone's mean over 64 pixels.
 *
 * The same job's EC result block (E6700074): [O] the CP reads eight area sums at +0x10 of a 0x7C byte block that lies at a fixed
 * offset from the output area named by 0xF35917DC (the CP's own list of result addresses holds base + 0x4F28 as entry 11
 * in every run and in the real camera's RAM dump) and turns each into an area level = gain x sum / (pixels / 4), the
 * pixels from the area's rectangle (x1, y1, x2, y2 on the detection plane, 8 bytes per area) and the gain byte at
 * CP_OPD_GAIN.  Without the sums the area levels are zero, the level of an area against the reference reads -13 EV and
 * the exposure program's key (ExtInfo+0x170) is pulled down by that.  [O] the eight rectangles stand at +0x5C8A (again
 * at +0xFC8A) of the area that 0xF35917DC names: equal to the CP's own table 0x15B4C04 at job starts of a run and in
 * the real camera's RAM dump.  [I] the unit takes them from there.  [A] the level scale is the zone's B, the detection
 * plane is the scene / 6 (the rectangles end at 337 x 229 of 2072 x 1382).  [U] where the gain byte reaches the unit:
 * it is still read from the CP's own variable.
 * (Static: IDT createParam copies it from its input parameters, byte +0x9D, into its job record (0x2F3226); no
 * write of it towards the unit was found there.  Whether the unit's sums depend on it is open.)
 * [O] The CP keeps one address list per result slot (0x15B4998, 0x15B4A48; distance 0xA000).
 * [I] The unit fills the block of both, like the zones.
 * CP_OPD_GAIN is a stand-in that holds for firmware v2.00 only (a fixed CP RAM address); 0 there means no result.
 */
#define CP_OPD_SLOT         0xA000      /* two result slots: zones, EC block and rectangles repeat at this distance */
#define CP_OPD_EC_BLOCK     0x4F28      /* from the slot */
#define CP_OPD_AREAS        0x5C8A      /* from the slot */
#define CP_OPD_GAIN         0x015B4B98
#define CP_OPD_NAREAS       8
#define CP_OPD_PLANE        6
#define CP_OPD_ROWS         9
#define CP_OPD_COLS         11
#define CP_OPD_ZONES        (CP_OPD_ROWS * CP_OPD_COLS)
#define CP_OPD_BYTES        0xDBC
#define CP_OPD_STEP         8           /* [A] sub-sampling of the sensor picture */

/* The eight area sums of the EC result block (see above): sum = level x (pixels / 4) / gain, level = the area's B. */
static void cp_opd_areas(uint32_t slot, uint8_t luma[][CP_SCENE_W / CP_OPD_STEP + 1])
{
    uint32_t sums[CP_OPD_NAREAS] = { 0 };
    uint16_t rect[CP_OPD_NAREAS][4];
    uint8_t gain;

    if (address_space_read(&address_space_memory, slot + CP_OPD_AREAS, MEMTXATTRS_UNSPECIFIED, rect, sizeof(rect)) !=
        MEMTX_OK ||
        address_space_read(&address_space_memory, CP_OPD_GAIN, MEMTXATTRS_UNSPECIFIED, &gain, 1) != MEMTX_OK ||
        !gain) {
        return;
    }
    for (unsigned k = 0; k < CP_OPD_NAREAS; k++) {
        unsigned x1 = le16_to_cpu(rect[k][0]), y1 = le16_to_cpu(rect[k][1]);
        unsigned x2 = le16_to_cpu(rect[k][2]), y2 = le16_to_cpu(rect[k][3]);
        uint64_t sum = 0, n = 0;

        if (x2 < x1 || y2 < y1) {
            continue;
        }
        x2 = MIN(x2 + 1, CP_SCENE_W / CP_OPD_PLANE);
        y2 = MIN(y2 + 1, CP_SCENE_H / CP_OPD_PLANE);
        for (unsigned y = y1 * CP_OPD_PLANE / CP_OPD_STEP; y < y2 * CP_OPD_PLANE / CP_OPD_STEP; y++) {
            for (unsigned x = x1 * CP_OPD_PLANE / CP_OPD_STEP; x < x2 * CP_OPD_PLANE / CP_OPD_STEP; x++) {
                sum += cp_scene_exposed ? cp_scene_lut[luma[y][x]] : luma[y][x];
                n++;
            }
        }
        if (n) {
            /* B = mean x 0x1FFFF / 255; pixels / 4 from the rectangle as the CP counts them */
            uint64_t px4 = (uint64_t)(le16_to_cpu(rect[k][2]) + 1 - x1) * (le16_to_cpu(rect[k][3]) + 1 - y1) >> 2;

            sums[k] = MIN(sum * 0x1FFFF / (255 * n) * px4 / gain, UINT32_MAX);
        }
    }
    for (unsigned k = 0; k < CP_OPD_NAREAS; k++) {
        sums[k] = cpu_to_le32(sums[k]);
    }
    address_space_write(&address_space_memory, slot + CP_OPD_EC_BLOCK + 0x10, MEMTXATTRS_UNSPECIFIED, sums,
                        sizeof(sums));
}

static void cp_opd_job(void)
{
    static const uint32_t slot[2] = { 0x6000, 0x10000 };
    static const uint32_t stat[2] = { 0xF35910B8, 0xF3591578 };
    /*
     * The constant pattern: derived once (the moving square stands where it stood at the first job).  A host picture:
     * once per picture held.
     */
    static uint64_t seen;
    static uint16_t hist[CP_OPD_ZONES][256];
    static uint32_t pixels[CP_OPD_ZONES];
    static uint8_t luma[CP_SCENE_H / CP_OPD_STEP + 1][CP_SCENE_W / CP_OPD_STEP + 1];
    uint8_t buf[CP_OPD_BYTES];
    uint32_t base = 0, ok = cpu_to_le32(0x1000);

    if (!cp_opd || address_space_read(&address_space_memory, 0xF35917DC, MEMTXATTRS_UNSPECIFIED, &base, 4) !=
        MEMTX_OK || !base) {
        return;
    }
    base = le32_to_cpu(base);
    if (!pixels[0] || seen != cp_scene_seq) {
        seen = cp_scene_seq;
        memset(hist, 0, sizeof(hist));
        memset(pixels, 0, sizeof(pixels));
        cp_scene_exposed = false;
        for (unsigned y = 0; y < CP_SCENE_H; y += CP_OPD_STEP) {
            for (unsigned x = 0; x < CP_SCENE_W; x += CP_OPD_STEP) {
                unsigned z = y * CP_OPD_ROWS / CP_SCENE_H * CP_OPD_COLS + x * CP_OPD_COLS / CP_SCENE_W;
                uint8_t c[3];

                cp_scene_rgb(x, y, c);
                luma[y / CP_OPD_STEP][x / CP_OPD_STEP] = (77 * c[0] + 150 * c[1] + 29 * c[2]) >> 8;
                hist[z][luma[y / CP_OPD_STEP][x / CP_OPD_STEP]]++;
                pixels[z]++;
            }
        }
    }
    cp_scene_expose(0, CP_DGAIN_LIVE);
    for (unsigned i = 0; i < sizeof(buf); i += 2) {
        stw_le_p(buf + i, 0x2000);
    }
    for (unsigned z = 0; z < CP_OPD_ZONES; z++) {
        uint64_t sum = 0;
        uint32_t b;

        for (unsigned v = 0; v < 256; v++) {
            sum += (uint64_t)hist[z][v] * (cp_scene_exposed ? cp_scene_lut[v] : v);
        }
        b = sum * 0x1FFFF / (255ULL * pixels[z]);
        stl_le_p(buf + z * 12, 64);
        stl_le_p(buf + z * 12 + 4, 64 * (b >> 3));
        stl_le_p(buf + z * 12 + 8, b);
        for (unsigned k = 0; k < 4; k++) {
            stl_le_p(buf + 0x78C + z * 16 + k * 4, b);
        }
    }
    for (unsigned n = 0; n < 2; n++) {
        address_space_write(&address_space_memory, base + slot[n], MEMTXATTRS_UNSPECIFIED, buf, sizeof(buf));
        address_space_write(&address_space_memory, stat[n], MEMTXATTRS_UNSPECIFIED, &ok, 4);
        cp_opd_areas(base + n * CP_OPD_SLOT, luma);
    }
}

/*
 * The still frame samples the same scene at w x h sensor positions: the picture scaled, the Bayer phase that of the
 * still position.  [O] RGGB, black 512, white 16383 are what the camera's own raw files declare.
 */
static unsigned cp_scene_still_raw(unsigned x, unsigned y, unsigned w, unsigned h)
{
    uint8_t c[3];

    cp_scene_rgb((uint64_t)x * CP_SCENE_W / w, (uint64_t)y * CP_SCENE_H / h, c);
    return a6700_sensor_raw(c[(y & 1) + (x & 1)], (y & 1) + (x & 1));
}

/*
 * The processed picture at one point of a w x h reduction of the scene: 8-bit R, G, B from the RGGB quad there.  A
 * stand-in for the image pipe [A], not Sony's processing: demosaic by quad (the two greens averaged), black level
 * subtracted, the white balance gains of the sensor's colour response (a6700-develop.h), and a linear tone curve (the
 * scene's values are already display values).
 */
static unsigned cp_scene_isp_y(unsigned py, unsigned h)
{
    return (unsigned)((uint64_t)(2 * py + 1) * CP_SCENE_H / (2 * h)) & ~1u;
}

static void cp_scene_isp(unsigned px, unsigned py, unsigned w, unsigned h, uint8_t rgb[3])
{
    unsigned x = (unsigned)((uint64_t)(2 * px + 1) * CP_SCENE_W / (2 * w)) & ~1u;
    unsigned y = cp_scene_isp_y(py, h);
    uint8_t c[4][3];

    cp_scene_pat(x, y, c[0]);
    cp_scene_pat(x + 1, y, c[1]);
    cp_scene_pat(x, y + 1, c[2]);
    cp_scene_pat(x + 1, y + 1, c[3]);
    if (!cp_scene_exposed) {
        rgb[0] = c[0][0];
        rgb[1] = (c[1][1] + c[2][1] + 1) / 2;
        rgb[2] = c[3][2];
        return;
    }
    /* the quad's channels, the unit's curve included (cp_scene_expose built it for the picture being written) */
    rgb[0] = cp_scene_pic[c[0][0]];
    rgb[1] = (cp_scene_pic[c[1][1]] + cp_scene_pic[c[2][1]] + 1) / 2;
    rgb[2] = cp_scene_pic[c[3][2]];
}

/* 8-bit luminance (BT.709 weights [A]) of that point. */
static uint8_t cp_scene_luma(unsigned px, unsigned py, unsigned w, unsigned h)
{
    uint8_t c[3];

    cp_scene_isp(px, py, w, h, c);
    return (54 * c[0] + 183 * c[1] + 19 * c[2] + 128) / 256;
}

/*
 * Still development, a stand-in for Sony's image pipe [A]: one output port of one tile from the raw frame.
 * [O] The raw frame is ARW2, 6272 x 4168, read by the CamCore develop read ports 0xF382E200 / 0xF382E280 (a half
 *     of 3136 bytes per line each); the VFX write port of core n (+0x380) takes a strip of the 6192 x 4128 main
 *     picture, the write port of its screennail resize (0xF4n71280) a strip of the 1616 x 1080 one; a strip
 *     starts where its address lies behind core 0's.  The buffers are 6272 (main) / 1664 (screennail) pixels wide;
 *     the port pitch gives the depth: 2 bytes per pixel with JPEG set (8-bit 4:2:2, C then Y), 2.5 with HEIF
 *     (10-bit).
 * [A] 10-bit: four samples Cb Y Cr Y per 5 bytes, little-endian.  [A] the 6192 x 4128 crop sits at (40, 20); demosaic by
 *     RGGB quad, black 512, white 16383, the sensor's white balance gains, linear tone (the test scene's values are display values, as in
 *     cp_scene_isp), BT.601 full range.
 */
#define CP_RAW_W        6272
#define CP_RAW_H        4168
#define CP_DEV_SCN_W    1616
#define CP_DEV_SCN_H    1080
#define CP_DEV_SCN_PITCH 1664
#define CP_DEV_RAW_PORT 0xF382E200ULL

static uint32_t cp_port_word(hwaddr port, unsigned off)
{
    return address_space_ldl_le(&address_space_memory, port + off, MEMTXATTRS_UNSPECIFIED, NULL);
}

static void cp_port_read(hwaddr port, CpAicPort *p)
{
    uint32_t regs[12];

    for (unsigned i = 0; i < 12; i++) {
        regs[i] = cp_port_word(port, 4 * i);
    }
    cp_aic_port_get(regs, p);
}

/* The raw samples of line y, all CP_RAW_W columns. */
static bool cp_develop_raw_line(const CpAicPort half[2], unsigned y, const uint16_t *curve, uint16_t *pix)
{
    uint8_t in[CP_RAW_W / 2];

    for (unsigned h = 0; h < 2; h++) {
        int64_t pa = cp_aic_line_pa(&half[h], y);

        if (pa < 0 || !cp_aic_is_ram(pa, sizeof(in), false) ||
            address_space_read(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, in, sizeof(in)) != MEMTX_OK) {
            return false;
        }
        for (unsigned x = 0; x < CP_RAW_W / 2; x += A6700_ARW2_SPAN) {
            uint16_t *out = pix + h * (CP_RAW_W / 2) + x;

            a6700_arw2_unblock(in + x, out, curve);
            a6700_arw2_unblock(in + x + 16, out + 1, curve);
        }
    }
    return true;
}

/* The strip behind write port `port` of a picture of pw x ph pixels whose core 0 strip is behind `first`. */
static const char *cp_develop(hwaddr port, hwaddr first, unsigned pw, unsigned ph)
{
    static uint16_t curve[4096];
    g_autofree uint16_t *raw = g_new(uint16_t, 2 * CP_RAW_W);
    g_autofree uint8_t *line = NULL;
    CpAicPort out, base, half[2];
    unsigned w, x0, have = UINT_MAX;
    uint8_t level[3][1024];
    bool deep;

    cp_port_read(port, &out);
    cp_port_read(first, &base);
    cp_port_read(CP_DEV_RAW_PORT, &half[0]);
    cp_port_read(CP_DEV_RAW_PORT + 0x80, &half[1]);
    deep = out.lb + out.gap == (pw == CP_DEV_MAIN_W ? CP_RAW_W : CP_DEV_SCN_PITCH) * 5 / 2;
    w = deep ? out.lb / 5 * 2 : out.lb / 2;
    x0 = deep ? (out.lo - base.lo) / 5 * 2 : (out.lo - base.lo) / 2;
    if (!w || (w & 1) || out.lines != ph || x0 + w > pw || half[0].lb != CP_RAW_W / 2 ||
        half[1].lb != CP_RAW_W / 2) {
        return "port geometry is not a strip of the picture";
    }
    if (!(cp_port_word(port, 0) & 1)) {
        return "write port is not started";
    }
    if (((out.hi >> 8) & 3) == 2 || ((half[0].hi >> 8) & 3) == 2 || ((half[1].hi >> 8) & 3) == 2) {
        return "AIC address space 2 is not modelled";
    }
    /* every output line is checked before the first write */
    for (unsigned y = 0; y < ph; y++) {
        int64_t pa = cp_aic_line_pa(&out, y);

        if (pa < 0 || !cp_aic_is_ram(pa, out.lb, true)) {
            return "address is not backed by memory";
        }
    }
    if (!curve[4095]) {
        a6700_arw2_curve(curve);
    }
    cp_gamma_sync(0);       /* the live unit's curve; [U] which unit the still's own chain uses */
    for (unsigned c = 0; c < 3; c++) {
        for (unsigned i = 0; i < 1024; i++) {
            level[c][i] = cp_gamma[0].valid ?
                          cp_gamma_level(0, MAX((int)(i * 16) - 512, 0) * (double)a6700_wb_gain[c] /
                                            (15871.0 * 1024) * cp_gamma_in[0]) : a6700_sensor_level(i * 16, c);
        }
    }
    line = g_malloc(out.lb);
    for (unsigned y = 0; y < ph; y++) {
        unsigned sy = (20 + (uint64_t)y * CP_DEV_MAIN_H / ph) & ~1u;
        int64_t pa = cp_aic_line_pa(&out, y);

        if (sy != have) {
            if (!cp_develop_raw_line(half, sy, curve, raw) ||
                !cp_develop_raw_line(half, sy + 1, curve, raw + CP_RAW_W)) {
                return "raw frame is not backed by memory";
            }
            have = sy;
            a6700_develop_line(raw, CP_RAW_W, level, x0, w, pw, CP_DEV_MAIN_W, deep, line);
        }
        if (pa < 0 || address_space_write(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, line,
                                          out.lb) != MEMTX_OK) {
            return "address is not backed by memory";
        }
    }
    return NULL;
}

/*
 * A DRAM port at the end of a frame.  A write port gets the picture its registers describe: [I] geometry from the AIC
 * port words (cp_aic_port_get); [I] when the line pitch (line bytes + gap) is wider than a line, the port writes one
 * vertical strip of a picture that is one pitch wide, starting at its address modulo the pitch (ch76 and ch80, 512
 * bytes each at pitch 1024).  One byte per pixel.  yc (ch76/80, the live view frame): the colour picture in the
 * layout of cp_yc4_pack [A].  Else (ch50): its reduced 8-bit luminance [A], the real format is [U].  A read port
 * only consumes its source.  NULL when done, else why nothing was done.  Every line is checked to be RAM before the
 * first access.
 */
static const char *cp_cev_dma(const uint32_t *regs, bool write, bool yc)
{
    g_autofree uint8_t *buf = NULL;
    uint32_t width, x0 = 0;
    unsigned was = 0;
    CpAicPort p;

    cp_aic_port_get(regs, &p);
    for (unsigned i = 0x30 / 4; i <= 0x44 / 4; i++) {
        if (regs[i]) {
            return "multi-level line geometry (+0x30..+0x44) is not decoded";
        }
    }
    if (((p.hi >> 8) & 3) == 2) {
        return "AIC address space 2 is not modelled";
    }
    /* lo 0 is a real address in space 1 (the left strip of a two-CamCore picture) */
    if ((!p.lo && !(p.hi & 0x3FF)) || !p.lb || p.lb > 0x4000 || p.lines > 0x4000) {
        return "address, line size or line count not decodable";
    }
    for (uint32_t i = 0; i < p.lines; i++) {
        int64_t pa = cp_aic_line_pa(&p, i);

        if (pa < 0 || !cp_aic_is_ram(pa, p.lb, write)) {
            return "address is not backed by memory";
        }
    }
    if (!write) {
        return NULL;
    }
    width = p.lb;
    if (p.gap > 0 && p.gap <= 0x4000) {
        width = p.lb + p.gap;
        /* [A] a buffer need not start on a multiple of its pitch: the strip then lies at the right edge */
        x0 = MIN(p.lo % width, width - p.lb);
    }
    if (yc && ((x0 | p.lb) & 1)) {
        return "strip is not a whole number of pixel pairs";
    }
    buf = g_malloc(p.lb);
    cp_scene_expose(0, CP_DGAIN_LIVE);
    for (uint32_t y = 0; y < p.lines; y++) {
        unsigned sy = cp_scene_isp_y(y, p.lines);
        unsigned kind = cp_scene_row(sy) << 16 | cp_scene_row(sy + 1);

        /* buf still holds the row before; one of the same kind is equal (host time only) */
        for (uint32_t x = y && kind == was ? p.lb : 0; x < p.lb; x += yc ? 2 : 1) {
            if (yc) {
                uint8_t rgb[2][3];

                cp_scene_isp(x0 + x, y, width, p.lines, rgb[0]);
                cp_scene_isp(x0 + x + 1, y, width, p.lines, rgb[1]);
                cp_yc4_pack(rgb, buf + x);
            } else {
                buf[x] = cp_scene_luma(x0 + x, y, width, p.lines);
            }
        }
        was = kind;
        if (address_space_write(&address_space_memory, (hwaddr)cp_aic_line_pa(&p, y), MEMTXATTRS_UNSPECIFIED,
                                buf, p.lb) != MEMTX_OK) {
            return "memory write failed";
        }
    }
    return NULL;
}

/*
 * cp-camcore-events (default on; file-scope cp_camcore_events): the events of one sensor frame passing the CamCore
 * capture stages, and the data of its DRAM write ports.  Decode: prism-research artifacts/a6700-work/
 * plan-CM-liveview-pixels.md and cp-capture.md; without these events the CP never sees IntPigStartL0 and ends in the
 * "FW: S-Ele Refresh ng force exception" (0x4B35C4) about 2.4 s after the start.
 *   [O] INTID 0x34 (handler 0x266838): CLV L0/L1/L2 at 0xF3C10000/0xF3C20000/0xF3C30000, status +0x68 and
 *       +0x6C write 1 to clear (0x7726D0); bit 26 -> IntPigStartLn, bit 27 -> IntPigEndLn.  The firmware writes
 *       +0x70 with these bits (0x77071E: 0x08000000 / 0x0C000000); [I] +0x70 is the enable.
 *   [O] INTID 0x6A (handler 0x7728B4): status 0xF3580794, written back to clear; bit 28 IntCamlvPigStart, bit 29
 *       IntCamlvPigEnd.  The firmware writes 0x30000000 to +0x798 (0x772102); [I] that is the enable.
 *   [I] AIF port +0x00 bit 0 (GO) reads 0 when a transfer ends.  The port word (0xB44680, from the port type of
 *       the start request 0xB45370) has bit 11 for an on-chip buffer (IIB, ring enable 0xF300B000 + 16 * id,
 *       ch46) and bits 11 + 12 for an on-chip line link (IIL, ch41/ch42/ch47/ch48): [O] no address is programmed
 *       for either, so no memory is written and the port ends at the frame end.  A port without these bits is a
 *       DRAM/eSRAM port: it ends after cp_cev_dma wrote its frame (write port) or checked its source (read port);
 *       else it keeps GO, logged once.
 *   [O] The stop routine 0xB456AC clears GO itself, sets +0x04 bit 30 and +0x08 bit 31 and waits for +0x04 bit 31
 *       (read 0 here: plain storage), so it needs nothing from the model.
 *   [O] Start / stop / restart handshake of the capture units (Camera::CamCore vtables; unit bases from the
 *       objects in real CP RAM).  Each unit has a GO block: init writes +X00 = 1; start (vtable +0x10) writes
 *       the load request +X10 = 1; stop (+0x0C) writes +X00 = 0, polls, acks, and does not write +X10; the
 *       next start refuses while +X10 bit 0 reads 1 (vtable +0x14, "FW: CLV Start Error").  The load request
 *       words are cp_cev_load below (CamCas, CamDcv, CamDev, CamHead, CamNrs, CamNrv, CamSig, IIF, FopdAf,
 *       FopdRcraw, FopdTrig, ZpdPre, ZpdAif).  [I] a unit takes the request and clears the bit, also when it
 *       is started again without a stop (the IIF does that); [A] at once, not at a frame end.
 *   [O] Link start (0x38E174) and stop (0x38E208) write the same +0x6D0 = 1.  What differs is written just
 *       before: the link configuration 0x38DDB8 writes one lane bit at a time to 0xF3490670 (and +0x678), the
 *       stop path 0x96FFA0 writes the same bits to +0x674 (and +0x67C).  [I] +0x670 / +0x674 are the set and
 *       clear words of one lane enable mask; the set bits are kept in the +0x670 storage word.
 *   [I] GO is cleared only when the CLV stage of the port is started: its +0x70 enable has a PIG bit and, for
 *       L0 / L2, the head run word +0x400 bit 0 is set (0x76CA98 / 0x76CC26).  The L1 start words +0x410 / +0x510 are load requests.
 *   The still raw frame (CamCore0/1 L0, ports ch30/ch31) is delivered by cp-sgc-irq, see there.
 *   [O] the firmware starts ports (CLV L0 links AIF46/47, CLV L2 AIF50) after the frame's input end event, and in the
 *       recovery sequence the next setCLV wants them idle one camera V later.  [A] the output of a stage lags its
 *       input: a port that is busy after the input end is served with the same frame, at 7/8 of the period.
 *   [A] a frame runs only while the sensor register 0x019E holds 1 (cp-imager-p2s), 0xF34906D0 bit 0 is set and
 *       the lane enable mask is not empty; order camera V, CamLV start, CLV start, CLV end, CamLV end; times
 *       period/128, period/64, period*3/4 and period*3/4 + period/128 after camera V.
 */
#define CP_CEV_CAMLV_INTID  0x6A
#define CP_ZPD_INTID        0xA2
#define CP_CEV_CLV_INTID    0x34
#define CP_CEV_STAT         0x68
#define CP_CEV_ENABLE       0x70
#define CP_CEV_CLV_BITS     (BIT(26) | BIT(27))
#define CP_CEV_PIG_STAT     0x794
#define CP_CEV_PIG_ENABLE   0x798
#define CP_CEV_PIG_BITS     (BIT(28) | BIT(29))
#define CP_CEV_PORT_LINK    (BIT(11) | BIT(12))     /* on-chip: IIB buffer or IIL line link */
#define CP_CEV_HEAD_RUN    0x400           /* offset in the CamHead page (L0, L2) */
#define CP_CEV_FOPD_GO     0x400           /* offset in the FOPD page: +X00 of its unit */
#define CP_CEV_LANE_SET     0x670           /* offsets in the link page */
#define CP_CEV_LANE_CLR     0x674

static bool cp_camcore_events = true;

static const hwaddr cp_cev_load[] = {   /* load request words of the capture units, see above */
    0xF3820610ULL, 0xF3920610ULL, 0xF3C20610ULL,                        /* CamCas */
    0xF3820810ULL, 0xF3920810ULL,                                       /* CamDcv */
    0xF3820910ULL, 0xF3920910ULL,                                       /* CamNrv */
    0xF3830A10ULL, 0xF3930A10ULL, 0xF3C30A10ULL,                        /* CamDev */
    0xF3830410ULL, 0xF3930410ULL, 0xF3C30410ULL,                        /* CamNrs */
    0xF3830B10ULL, 0xF3930B10ULL, 0xF3C30B10ULL,                        /* CamSig */
    0xF3410410ULL, 0xF3510410ULL, 0xF3C10410ULL,                        /* CamHead */
    /* L1 of CamCore0/1 and of CLV: StartL1 0x76C13A writes +0x410 and +0x510, the next start fails while bit 0 of
     * either is still set (0x76C14C) */
    0xF3820410ULL, 0xF3820510ULL, 0xF3920410ULL, 0xF3920510ULL,
    0xF3C20410ULL, 0xF3C20510ULL,
    0xF3481C10ULL, 0xF3481D10ULL, 0xF3481E10ULL, 0xF3481F10ULL,         /* IIF units 0..3 */
    0xF3580410ULL,                                                      /* FopdAf */
    0xF358051CULL, 0xF358055CULL, 0xF358059CULL, 0xF35805DCULL,         /* FopdTrig */
    0xF3580D10ULL, 0xF3580E10ULL, 0xF3580F10ULL,                        /* FopdRcraw */
};                                      /* ZpdAif +0x200 and ZpdPre +0xC10: page 0xF5800000, cp_zpd_write */

#define CP_CEV_FOPD2        0xF3582000ULL
static const hwaddr cp_cev_page[] = {
    0xF3C10000ULL, 0xF3C20000ULL, 0xF3C30000ULL,        /* CLV L0..L2 containers */
    0xF3580000ULL, CP_SLVLINK_BASE,                     /* event status page, sensor link */
    0xF3C11000ULL, 0xF3C22000ULL, 0xF3C32000ULL,        /* port pages of the CLV capture ports */
    0xF3C80000ULL, 0xF3C90000ULL, 0xF3D90000ULL,        /* TDLLV page, DSTLV0/1 windows */
    CP_CEV_FOPD2,                                       /* second port page of the FOPD unit */
    0xF3410000ULL, 0xF3510000ULL,                       /* CamCore0/1 L0 containers (still raw stage) */
    0xF3411000ULL, 0xF3511000ULL,                       /* their port pages */
    0xF3822000ULL, 0xF3922000ULL, 0xF382F000ULL,        /* port pages of the CamCore0/1 development units */
    0xF382E000ULL, 0xF3832000ULL, 0xF3858000ULL, 0xF3932000ULL,
    0xF40A0000ULL,                                      /* port page of TDL group 3 */
    0xF3A2E000ULL, 0xF3A2F000ULL, 0xF3A58000ULL,       /* the storage behind the aliased TDL group 0..2 pages */
};
enum { CEV_PIG = 3, CEV_LINK, CEV_PORT0 };
#define CP_CEV_L0_PAGE  12                              /* cp_cev_page index of CamCore0's L0 */
static CpRegs *cp_cev_regs[ARRAY_SIZE(cp_cev_page)];
/*
 * [O] the live view capture ports (channel table 0x10E391C): CLV ch41..50, TDLLV ch81..83 and DSTLV0/1 ch73..80.
 * [I] TDLLV and DSTLV take their input from CLV L2 (ch49 -> IIB4 -> ch81), so their frame ends with the L2 frame.
 * write: a W port (+0x280 / +0x380 of the DSTLV groups), else a read port.
 * [O] AIF167, AIF168 and AIF170 (FOPD unit, started by 0x262740 through 0xB45370; channel table 0x10E391C entries
 * 0xF3580380, 0xF3582200, 0xF3582300) refuse the next start while GO is still set.  [I] They end with the frame like
 * the others while the unit runs (+0x400 bit 0); the unit's completion interrupt and results are
 * cp-fopd-events.  [I] The table's second word marks the direction (top byte 0xFF:
 * write port, 0: read port), as for the ports of known direction.  [U] what the AIF168 / AIF170 outputs hold: no data is
 * written to them.  The ports raise no interrupt of their own [U].
 */
static const struct { hwaddr addr; bool write; } cp_cev_port[] = {
    { 0xF3C11400ULL, true },  { 0xF3C11480ULL, true },  { 0xF3C22200ULL, false }, { 0xF3C22400ULL, true },
    { 0xF3C32200ULL, false }, { 0xF3C32300ULL, false }, { 0xF3C32380ULL, true },  { 0xF3C32480ULL, true },
    { 0xF3C80200ULL, false }, { 0xF3C80300ULL, true },  { 0xF3C80380ULL, true },
    { 0xF3C91200ULL, false }, { 0xF3C91280ULL, true },  { 0xF3C91300ULL, false }, { 0xF3C91380ULL, true },
    { 0xF3D91200ULL, false }, { 0xF3D91280ULL, true },  { 0xF3D91300ULL, false }, { 0xF3D91380ULL, true },
    { 0xF3580380ULL, false },       /* AIF167, FOPD source */
    { 0xF3582200ULL, true },        /* AIF168, FOPD focus detection output */
    { 0xF3582300ULL, true },        /* AIF170, FOPD focus detection output */
    /* [O trace, channel table] the live view in movie mode goes through the L0 stage of CamCore0/1 */
    { 0xF3411400ULL, true },  { 0xF3411480ULL, true },  { 0xF3511400ULL, true },  { 0xF3511480ULL, true },
    /* [O] the development units of CamCore0 (F38) and CamCore1 (F39): every port of the channel table */
    { 0xF3822200ULL, false }, { 0xF3822300ULL, false }, { 0xF3822280ULL, false }, { 0xF3822400ULL, true },
    { 0xF3822380ULL, true }, { 0xF382E200ULL, false }, { 0xF382E280ULL, false }, { 0xF382E300ULL, true },
    { 0xF382E380ULL, true }, { 0xF382F200ULL, false }, { 0xF382F280ULL, false }, { 0xF382F300ULL, true },
    { 0xF382F380ULL, true }, { 0xF3832200ULL, false }, { 0xF3832280ULL, false }, { 0xF3832300ULL, false },
    { 0xF3832380ULL, true }, { 0xF3832480ULL, true }, { 0xF3858200ULL, false }, { 0xF3858280ULL, false },
    { 0xF3858300ULL, true }, { 0xF3858380ULL, true }, { 0xF3922200ULL, false }, { 0xF3922300ULL, false },
    { 0xF3922280ULL, false }, { 0xF3922400ULL, true }, { 0xF3922380ULL, true }, { 0xF3932200ULL, false },
    { 0xF3932280ULL, false }, { 0xF3932300ULL, false }, { 0xF3932380ULL, true }, { 0xF3932480ULL, true },
    { 0xF3580200ULL, false }, { 0xF3580280ULL, false }, { 0xF3582400ULL, true },
    /* [O] TDL group 3 (ch67..72) */
    { 0xF40A0200ULL, false }, { 0xF40A0280ULL, false }, { 0xF40A0300ULL, true },  { 0xF40A0380ULL, true },
    { 0xF40A0400ULL, true },  { 0xF40A0480ULL, true },
};
/* file scope, not CpCev: the snapshot blob layout stays (section 10) */
static uint32_t cp_cev_dma_frames;
static bool cp_cev_dma_logged[ARRAY_SIZE(cp_cev_port)];     /* first frame written */
static bool cp_cev_dma_refused[ARRAY_SIZE(cp_cev_port)];    /* refusal logged */

typedef struct CpCev {
    qemu_irq irq_clv;           /* GIC input INTID - 32 (keep) */
    qemu_irq irq_pig;           /* keep */
    QEMUTimer *timer;           /* next event of the running frame (keep) */
    Notifier exit_notifier;     /* keep */
    int64_t vsync_ns;
    uint32_t period_ns;
    uint32_t step;
    uint32_t frames, raised, go_cleared, logged;
} CpCev;

static CpCev *cp_cev;
typedef struct CpZpdPage {
    MemoryRegion mr;
    uint32_t *r;
    bool ack_write_logged;
    bool pre_running;       /* a ZPD pre-read job saw its frame start */
    qemu_irq irq;           /* GIC input INTID 162 - 32 (keep) */
} CpZpdPage;

static CpZpdPage *cp_zpd;

static void cp_zpd_frame(bool end);

/*
 * The port-group status of the DSTLV0/1 AIC pages (part of cp-camcore-events).  The resize engine that writes the
 * live view picture (rcct distortion correction, one job per frame: TDLLV source -> DSTLV R0 -> W0 -> frame
 * buffer) starts the next queued job only after its job-end handler saw both ports done.
 *   [O] page 0xF3C91000 / 0xF3D91000: +0x00 four status bits per port, write 1 to clear (0xB448AC reads, 0xB448D4
 *       clears), +0x08 the enable of the same bits (0xB4486E writes 0xF00F). Port ch73/77 (R0) has nibble 0,
 *       ch76/80 (W0) nibble 3 (channel table 0x10E391C).
 *   [O] handlers 0x52E570 (INTID 0x42/0x43) and 0x52E618 (0x44/0x45) call the job-end routine 0xB89146, which
 *       needs a non-zero nibble of both ports; the real CP RAM keeps status 1 for both.
 *   [I] bit 0 of a nibble is set when the port's transfer ends; [A] the unit raises the first INTID of its pair
 *       (0x42, 0x44), level = status AND enable.
 */
#define CP_CEV_DST_STAT     0x1000          /* offsets in the DSTLV window */
#define CP_CEV_DST_ENABLE   0x1008
#define CP_CEV_DST_INTID    0x42            /* DSTLV0; DSTLV1 is +2 */
#define CP_CEV_DST_PAGE     9               /* cp_cev_page index of the DSTLV0 window */
static qemu_irq cp_cev_irq_dst[2];          /* file scope: the snapshot blob layout stays */
/* [O] handlers 0x2667B8 (CAM0) / 0x2667F8 (CAM1) service L0..L2 of one camera like 0x266838 does CLV; [I] INTIDs. */
#define CP_CEV_L0_INTID     0x32            /* CamCore0; CamCore1 is +1 */
static qemu_irq cp_cev_irq_l0[2];
/*
 * The FOPD job of the still (part of cp-camcore-events): [O] it subscribes FopdCam0PigInterruption (start 0x77150E
 * bit 28, end 0x771604 bit 29) for FOPD unit 0: status 0xF3580764 (write 1 to clear), enable +4, INTID 0x68 (handler
 * 0x77271C).  [I] The events are CamCore0's pixel input of the still frame: start and end with it.  Its on-chip
 * source ports ch164/165 then are consumed.  The results the CP reads are registers (see cp_fopd_result()).
 */
#define CP_FOPD0_STAT       0x764
#define CP_FOPD0_ENABLE     0x768
#define CP_FOPD0_INTID      0x68
static qemu_irq cp_cev_irq_fopd0;
static uint32_t cp_cev_dst_ends;

/*
 * cp-fopd-events (default on, part of cp-camcore-events): the focus detection events of the live view frames.
 * [O] handler 0x77271C (INTID 0x68): status 0xF3580764, bits 0..5 start and bits 6..26 end subscribers; SyncResMgr::Get
 * (0x4AED18) subscribes 0x2EACE9/0x2EADA9 and 0x84CDA3/0x84CDE9, which enables 0x249 at +4: unit 0 bits 0/6, unit 1
 * bits 3/9.  The end callback 0x84CDE8 runs "LatchDetectFOPD_Async" (0x3BCB9C): without it the CP never computes the
 * autofocus search and takes no still in AF.  [I] while the FOPD unit runs (+0x400 bit 0), one start and one end per
 * frame, with its input (CLV start and end).  [U] the image outputs (AIF168 to 0xFE82F000, AIF170): not written.
 */
static bool cp_fopd_events = true;

static CpRegs *cp_cev_at(hwaddr abs);

/* The stored word of a port, or NULL when its page is not mapped. */
static uint32_t *cp_cev_word(hwaddr abs)
{
    CpRegs *r = cp_cev_at(abs);

    /* an aliased view lies 0x200000 below its storage */
    return r ? &r->r[(abs - r->base + (abs < r->base ? 0x200000 : 0)) >> 2] : NULL;
}

static CpRegs *cp_cev_at(hwaddr abs)
{
    for (unsigned i = 0; i < ARRAY_SIZE(cp_cev_page); i++) {
        CpRegs *r = cp_cev_regs[i];

        if (r && abs >= r->base && abs - r->base < memory_region_size(&r->mr)) {
            return r;
        }
    }
    /* E9272: F382E / F382F / F3858 are views of the storage at F3A2E / F3A2F / F3A58 */
    hwaddr page = abs & ~(hwaddr)0xFFF;

    if (page == 0xF382E000ULL || page == 0xF382F000ULL || page == 0xF3858000ULL) {
        return cp_cev_at(abs + 0x200000);
    }
    return NULL;
}

static bool cp_cev_streaming(void)
{
    return cp_p2s && cp_p2s->sreg[0x19E] == 1 && cp_cev_regs[CEV_LINK] &&
           (cp_cev_regs[CEV_LINK]->r[0x6D0 >> 2] & 1) && cp_cev_regs[CEV_LINK]->r[CP_CEV_LANE_SET >> 2];
}

/*
 * [I] This camera V starts a sensor frame (one per SVR + 1 V, the FOPD gate of cp_cev_fopd_frame, which counts
 * after cp_cev_vsync has raised cp_cev->frames): the lens scan moves once per such frame.  Without a sensor
 * stream or SVR every V counts.
 */
static bool cp_cev_frame_starts(void)
{
    if (!cp_cev || !cp_cev_streaming() || !cp_p2s || !cp_p2s->svalid[0x12]) {
        return true;
    }
    return !(cp_cev->frames % ((cp_p2s->sreg[0x12] | cp_p2s->sreg[0x13] << 8) + 1));
}

static bool cp_cev_is_fopd(hwaddr port)
{
    hwaddr page = port & ~(hwaddr)0xFFF;

    return page == cp_cev_page[CEV_PIG] || page == CP_CEV_FOPD2;
}

/*
 * Does the L0 stage of CamCore n run for the live view (movie mode)? [O] the firmware enables the L0 PIG events
 * (+0x70) and writes the head run word; [I] with the raw writer armed the L0 frame is a still one (cp-sgc-irq).
 */
static bool cp_cev_l0_live(unsigned n)
{
    CpRegs *l0 = cp_cev_regs[CP_CEV_L0_PAGE + n];
    hwaddr raw = n ? 0xF3511380ULL : 0xF3411380ULL;
    uint32_t *p = cp_cev_word(raw);

    return l0 && (l0->r[CP_CEV_ENABLE >> 2] & CP_CEV_CLV_BITS) && (l0->r[CP_CEV_HEAD_RUN >> 2] & 1) &&
           !(p && (*p & 1));
}

/* Is the CLV stage of this port page started (see [I] above)? */
static bool cp_cev_stage_started(hwaddr port)
{
    if (cp_cev_is_fopd(port)) {                                     /* FOPD: its own GO block */
        return cp_cev_regs[CEV_PIG]->r[CP_CEV_FOPD_GO >> 2] & 1;
    }
    if (port < 0xF3C00000ULL || port >= 0xF4000000ULL) {                 /* F34x/F38x CamCore0, F35x/F39x CamCore1 */
        return cp_cev_l0_live(((port >> 20) & 0xF) == 5 || ((port >> 20) & 0xF) == 9);
    }
    /* F3C1 / F3C2 / F3C3 -> CLV L0..L2; the TDLLV and DSTLV ports follow L2 */
    unsigned n = port < 0xF3C40000ULL ? ((port >> 16) & 0xF) - 1 : 2;
    CpRegs *c = cp_cev_regs[n];

    return c && (c->r[CP_CEV_ENABLE >> 2] & CP_CEV_CLV_BITS) &&
           (n == 1 || (c->r[CP_CEV_HEAD_RUN >> 2] & 1));
}

static void cp_cev_lines(CpCev *m)
{
    uint32_t clv = 0, pig = 0;

    for (unsigned n = 0; n < 3; n++) {
        CpRegs *c = cp_cev_regs[n];

        if (c) {
            clv |= c->r[CP_CEV_STAT >> 2] & c->r[CP_CEV_ENABLE >> 2] & CP_CEV_CLV_BITS;
        }
    }
    if (cp_cev_regs[CEV_PIG]) {
        pig = cp_cev_regs[CEV_PIG]->r[CP_CEV_PIG_STAT >> 2] &
              cp_cev_regs[CEV_PIG]->r[CP_CEV_PIG_ENABLE >> 2] & CP_CEV_PIG_BITS;
    }
    for (unsigned n = 0; n < 2; n++) {
        CpRegs *c = cp_cev_regs[CP_CEV_L0_PAGE + n];

        if (c) {
            qemu_set_irq(cp_cev_irq_l0[n],
                         (c->r[CP_CEV_STAT >> 2] & c->r[CP_CEV_ENABLE >> 2] & CP_CEV_CLV_BITS) != 0);
        }
    }
    qemu_set_irq(m->irq_clv, clv != 0);
    qemu_set_irq(m->irq_pig, pig != 0);
    if (cp_cev_regs[CEV_PIG]) {
        uint32_t *f = cp_cev_regs[CEV_PIG]->r;

        qemu_set_irq(cp_cev_irq_fopd0, (f[CP_FOPD0_STAT >> 2] & f[CP_FOPD0_ENABLE >> 2]) != 0);
    }
    for (unsigned n = 0; n < 2; n++) {
        CpRegs *d = cp_cev_regs[CP_CEV_DST_PAGE + n];

        if (d) {
            qemu_set_irq(cp_cev_irq_dst[n], (d->r[CP_CEV_DST_STAT >> 2] & d->r[CP_CEV_DST_ENABLE >> 2]) != 0);
        }
    }
}

/* A DSTLV R0 or W0 port ended its transfer: set bit 0 of its status nibble. */
static void cp_cev_dst_end(hwaddr port)
{
    hwaddr page = port & ~(hwaddr)0xFFF;
    CpRegs *d;
    unsigned shift;

    if (page != 0xF3C91000ULL && page != 0xF3D91000ULL) {
        return;
    }
    if (port - page == 0x200) {
        shift = 0;
    } else if (port - page == 0x380) {
        shift = 12;
    } else {
        return;
    }
    d = cp_cev_regs[CP_CEV_DST_PAGE + (page == 0xF3D91000ULL)];
    d->r[CP_CEV_DST_STAT >> 2] |= 1u << shift;
    if (!cp_cev_dst_ends++) {
        error_printf("a6700-cp-camcore-events: first DSTLV port end, status page 0x%" HWADDR_PRIx
                     " = 0x%08x, enable 0x%08x\n", page, d->r[CP_CEV_DST_STAT >> 2], d->r[CP_CEV_DST_ENABLE >> 2]);
    }
}

static void cp_cev_set(CpRegs *r, hwaddr word, hwaddr enable, uint32_t bit)
{
    if (r && (r->r[enable >> 2] & bit)) {
        r->r[word >> 2] |= bit;
        cp_cev->raised++;
    }
}

/*
 * The result registers of unit 0 (part of cp-fopd-events), 0xF3581000..0xF358139C, which the CP reads at each detection
 * end (0x7874CA) [O addresses and masks].  The kind of each register follows its mask in the reader [O]: 'v' a 25..28 bit
 * value, 'c' a 14 bit field, 'b' an 8 bit field, 'e' a 12 bit field, 's' a 24 bit sum, '.' is not read.  'z' registers are
 * those the CP adds up over the areas into the AF sum rings (fields +0x2C, +0x30, +0x54 of areas 0..5, 0x9CACC8); in a
 * real scan these rings stay at zero [O real RAM dump, shape only], so they read 0 [I].  The finder's twelve bit
 * register (0x1398, area-0 level) peaks at its limit in the real scan [O]; here every non-zero register follows one curve:
 * a peak at the scene's distance over a floor, 1 / (1 + (d / CP_FOPD_DEPTH)^2) for d = |lens position - scene
 * distance|, scaled down with the line's gradient at the current exposure below CP_FOPD_GRAD [A].  Peak sizes are of the order the real rings show (hundreds to thousands) [A], not the former 10^5.
 * 's' stays the scene's mean luma times 0x1000 (a luma sum, no focus).  The picture is not blurred.
 */
#define CP_FOPD_RESULT      0xF3581000ULL
#define CP_FOPD_PIXELS      0x1000
#define CP_FOPD_DEPTH       100.0   /* [A] lens codes: about one record step of a scan (a6700-lens-proto.h) */
#define CP_FOPD_GRAD        256.0   /* [A] the line's gradient from which the level and count registers reach their peak */
#define CP_FOPD_FLOOR       0.05    /* [A] share of the peak left far from the scene */
static const char cp_fopd_kind[] =
    "vvcbzcvczsvcvcsszcvcssvcvcssvzvcvvcvcssvvvcvvcvcssvvvcvvcvcssvcvcssvcvcsszzvcssv"
    "vvcvvcvcssvvvcvvzvcssvvvcvvcvcssvcvcsszcvczsvcvcssvzvczvcvcssvvvcvvcvcssvzvcvvcv"
    "cssvvvzzcssvvvcvcssvvvczcssvvvcvczzvvvcvcssvvvcvczsvvvcvcsscvvcvcsscv.ee";
static uint32_t cp_lens_scene = 0x1700;     /* cp-lens-scene: the scene's distance as a lens focus position [A] */

static uint8_t cp_scene_luma(unsigned px, unsigned py, unsigned w, unsigned h);

static void cp_fopd_result(void)
{
    uint32_t grad = 0, mean = 0;    /* of one picture line above the moving square, at the current exposure */
    double d = ((double)a6700_lens_focus() - cp_lens_scene) / CP_FOPD_DEPTH;
    double focus = CP_FOPD_FLOOR + (1.0 - CP_FOPD_FLOOR) / (1.0 + d * d);
    double shape;
    int was = cp_scene_luma(0, 100, 640, 424);

    for (unsigned x = 1; x < 640; x++) {
        int y = cp_scene_luma(x, 100, 640, 424);

        grad += abs(y - was);
        mean += y;
        was = y;
    }
    mean /= 639;
    shape = focus * MIN(1.0, grad / CP_FOPD_GRAD);     /* a dark or flat line has no contrast to detect */
    for (unsigned i = 0; i < sizeof(cp_fopd_kind) - 1; i++) {
        char k = cp_fopd_kind[i];
        /* [A] peak sizes: 'v' 32 x the picture's gradient, 'c' 1500, 'b' 200, 'e' 0xFFF */
        uint32_t val = k == 'v' ? grad * 32 * focus : k == 'c' ? 1500 * shape : k == 'b' ? 200 * shape :
                       k == 'e' ? 0xFFF * shape : k == 's' ? mean * CP_FOPD_PIXELS : 0;

        if (k != '.') {
            address_space_stl_le(&address_space_memory, CP_FOPD_RESULT + 4 * i, val, MEMTXATTRS_UNSPECIFIED, NULL);
        }
    }
}

static bool cp_fopd_open;      /* [I] the start event of this frame was raised: its end follows */

static void cp_cev_fopd_frame(bool end)
{
    CpRegs *f = cp_cev_regs[CEV_PIG];

    /*
     * [O] the start callback 0x84CDA2 and the end callback 0x84CDE8 pair up the frame record, so the end acts only
     * for a start that passed.  [I] the sensor delivers one frame per SVR + 1 camera V (registers 0x12/13,
     * cp_scene_expose()); SVR may change between the two events, which the latch ignores.
     */
    if (end) {
        if (!cp_fopd_open) {
            return;
        }
        cp_fopd_open = false;
        if (f && (f->r[CP_CEV_FOPD_GO >> 2] & 1)) {
            cp_fopd_result();
            cp_cev_set(f, CP_FOPD0_STAT, CP_FOPD0_ENABLE, BIT(6));
            cp_cev_set(f, CP_FOPD0_STAT, CP_FOPD0_ENABLE, BIT(9));
        }
        return;
    }
    if (cp_p2s && cp_p2s->svalid[0x12] && (cp_cev->frames - 1) % ((cp_p2s->sreg[0x12] | cp_p2s->sreg[0x13] << 8) + 1)) {
        return;
    }
    if (cp_fopd_events && f && (f->r[CP_CEV_FOPD_GO >> 2] & 1)) {
        cp_fopd_open = true;
        cp_cev_set(f, CP_FOPD0_STAT, CP_FOPD0_ENABLE, BIT(0));
        cp_cev_set(f, CP_FOPD0_STAT, CP_FOPD0_ENABLE, BIT(3));
    }
}

static int64_t cp_cev_time(const CpCev *m, unsigned step)
{
    int64_t p = m->period_ns;
    const int64_t at[] = { p / 128, p / 64, p * 3 / 4, p * 3 / 4 + p / 128, p * 7 / 8 };

    return m->vsync_ns + at[step];
}

/*
 * The DSTLV ports are fed over on-chip links: like the movie resize (cp_rc_frame), a job takes the next frame that
 * starts after its GO [I]; an end right after a late GO comes before the display event that counts it.
 */
static uint32_t cp_cev_dst_taken;      /* bit per port: +0x200 .. +0x380 of DSTLV0, then of DSTLV1 */

static int cp_cev_dst_bit(hwaddr port)
{
    hwaddr page = port & ~(hwaddr)0xFFF;

    if (page != 0xF3C91000ULL && page != 0xF3D91000ULL) {
        return -1;
    }
    return (page == 0xF3D91000ULL) * 4 + (port - page - 0x200) / 0x80;
}

static void cp_cev_dst_frame_start(void)
{
    for (unsigned i = 0; i < ARRAY_SIZE(cp_cev_port); i++) {
        int bit = cp_cev_dst_bit(cp_cev_port[i].addr);
        uint32_t *w = bit < 0 ? NULL : cp_cev_word(cp_cev_port[i].addr);

        if (w && (*w & 1)) {
            cp_cev_dst_taken |= 1u << bit;
        }
    }
}

/* The end of the frame for one capture port: a port with GO of a started stage ends, after its data. */
static void cp_cev_port_end(CpCev *m, unsigned i)
{
    hwaddr addr = cp_cev_port[i].addr;
    uint32_t *w = cp_cev_word(addr);
    const char *why;
    bool yc;

    if (!w || !(*w & 1) || !cp_cev_stage_started(addr) ||
        (cp_cev_dst_bit(addr) >= 0 && !(cp_cev_dst_taken & (1u << cp_cev_dst_bit(addr))))) {
        return;
    }
    if (cp_cev_dst_bit(addr) >= 0) {
        cp_cev_dst_taken &= ~(1u << cp_cev_dst_bit(addr));
    }
    if (*w & CP_CEV_PORT_LINK || cp_cev_is_fopd(addr)) {
        *w &= ~1u;                  /* no data: an on-chip link, or a focus detection frame of unknown content */
        m->go_cleared++;
        cp_cev_dst_end(addr);
        return;
    }
    /* the W0 ports of DSTLV0/1 (ch76, ch80) write the live view frame */
    yc = addr == 0xF3C91380ULL || addr == 0xF3D91380ULL;
    cp_scene_take(m->frames);
    why = cp_cev_dma(w, cp_cev_port[i].write, yc);
    if (why) {
        if (!cp_cev_dma_refused[i]) {
            cp_cev_dma_refused[i] = true;
            error_printf("a6700-cp-camcore-events: port 0x%" HWADDR_PRIx " keeps GO: %s\n", addr, why);
        }
        return;
    }
    *w &= ~1u;
    cp_cev_dst_end(addr);
    if (!cp_cev_port[i].write) {
        return;
    }
    cp_cev_dma_frames++;
    if (!cp_cev_dma_logged[i]) {
        cp_cev_dma_logged[i] = true;
        error_printf("a6700-cp-camcore-events: port 0x%" HWADDR_PRIx " wrote scene %s, space %u address "
                     "0x%08x, %u bytes x %u lines [A]\n", addr, yc ? "colour (YC 4:2:2)" : "luminance",
                     (w[6] >> 8) & 3, w[8], w[9], (w[11] & 0xFFFF) + 1);
    }
}

/*
 * The STP (statistics) units 0xF4n30000, movie mode.  [O] pbl_stp_set_func writes +0x24..+0x2C, +0x80.. and the words
 * +0x1400.. ; it wants bit 0 of +0x1400 (0xB8DAD2) before it writes them, and pbl_stp_get_merge_result wants bit 0 of
 * +0x1404 (0xB8DAFA), "complete", which the written words leave clear.  The movie path never calls pbl_stp_start: no
 * write of +0x10, no interrupt enable.  [I] a configured unit runs on the sensor frames by itself.  [A] +0x1400 bit 0
 * is set from reset; a configured unit is complete at the end of each frame.  [U] what it computes: the result words
 * +0x1440.. stay as they are (zero, neutral statistics [A]).
 */
static void cp_stp_frame_end(void)
{
    for (unsigned n = 0; n < 4; n++) {
        hwaddr unit = 0xF4030000ULL + n * 0x100000ULL;

        if (address_space_ldl_le(&address_space_memory, unit + 0x24, MEMTXATTRS_UNSPECIFIED, NULL)) {
            uint32_t v = address_space_ldl_le(&address_space_memory, unit + 0x1404, MEMTXATTRS_UNSPECIFIED, NULL);

            address_space_stl_le(&address_space_memory, unit + 0x1404, v | 1, MEMTXATTRS_UNSPECIFIED, NULL);
        }
    }
}

static void cp_rc_frame(bool end);

static void cp_cev_fire(void *opaque)
{
    CpCev *m = opaque;

    if (!cp_cev_streaming()) {
        return;                 /* sensor or link stopped within the frame: nothing more arrives */
    }
    switch (m->step) {
    case 0:
        cp_cev_dst_frame_start();
        cp_cev_set(cp_cev_regs[CEV_PIG], CP_CEV_PIG_STAT, CP_CEV_PIG_ENABLE, BIT(28));
        break;
    case 1:
    case 2:
        for (unsigned n = 0; n < 3; n++) {
            cp_cev_set(cp_cev_regs[n], CP_CEV_STAT, CP_CEV_ENABLE, m->step == 1 ? BIT(26) : BIT(27));
        }
        for (unsigned n = 0; n < 2; n++) {
            if (cp_cev_l0_live(n)) {
                cp_cev_set(cp_cev_regs[CP_CEV_L0_PAGE + n], CP_CEV_STAT, CP_CEV_ENABLE,
                           m->step == 1 ? BIT(26) : BIT(27));
            }
        }
        cp_zpd_frame(m->step == 2);
        cp_rc_frame(m->step == 2);
        cp_cev_fopd_frame(m->step == 2);
        if (m->step == 2) {
            for (unsigned i = 0; i < ARRAY_SIZE(cp_cev_port); i++) {
                cp_cev_port_end(m, i);
            }
            cp_stp_frame_end();
        }
        break;
    case 3:
        cp_cev_set(cp_cev_regs[CEV_PIG], CP_CEV_PIG_STAT, CP_CEV_PIG_ENABLE, BIT(29));
        break;
    default:                    /* the output of the stages ends: the ports started after the input end */
        for (unsigned i = 0; i < ARRAY_SIZE(cp_cev_port); i++) {
            cp_cev_port_end(m, i);
        }
        break;
    }
    cp_cev_lines(m);
    if (++m->step < 5) {
        timer_mod(m->timer, cp_cev_time(m, m->step));
    }
}

/* Camera V (cp_camv_tick): start one frame if the sensor is awake and the link is started. */
static void cp_sgc_vsync(int64_t now);

static void cp_cev_vsync(int64_t now, uint32_t period_ns)
{
    CpCev *m = cp_cev;

    if (!m || !cp_cev_streaming()) {
        return;
    }
    cp_scene_latch(m->frames, now - m->vsync_ns > 2 * (int64_t)period_ns);
    m->vsync_ns = now;
    m->period_ns = period_ns;
    m->step = 0;
    cp_sgc_vsync(now);      /* cp-sgc-irq: groups A and B follow this frame */
    if (!m->frames++) {
        error_printf("a6700-cp-camcore-events: first sensor frame at %" PRId64 " ns, period %u ns\n",
                     now, period_ns);
    }
    timer_mod(m->timer, cp_cev_time(m, 0));
}

/*
 * The resize / copy / fill engines ("rc"), part of cp-camcore-events: the two jobs of the playback screen (rcct,
 * rcct_Fill 0x534E00), which the SDF still-decode module waits for: a black fill and the resize of the decoded JPEG.
 *   [O] per engine one 0x1000 page holds status (+0x000, four bits per port, write 1 to clear), enable (+0x008), the
 *       read port (+0x200) and the write port (+0x280) (channel table 0x10E391C, same port layout as DSTLV); the
 *       next page is the scaler.  Port words are the generic AIC ones; +0x00 bit 0 GO, bits 2:1 format (1 here).
 *   [O] a fill programs only the write port: geometry, the fill word +0x0C (0xB44680) and +0x00 bit 5.
 *   [O] a resize programs both ports and the scaler (0xB89F2C..): +0x00 bit 0 on, +0x18 / +0x1C horizontal and
 *       vertical source step in 1/4096 pixel, +0x28 / +0x2C source and destination width << 16 | height.
 *   [O] ResizeWithKwk (still thumbnail, stage ThmResize 0x47CB74 -> setter 0xB8A9E2) also programs a frame stage at
 *       the engine block + 0xE000: +0x0C bit 0 on, +0x14 picture size, +0x18 its position x << 16 | y, +0x1C frame
 *       size (width << 16 | height), +0x20 Y and +0x24 two chroma words.  Still thumbnail: 160 x 106 at (0, 7) in
 *       160 x 120, colour 0, 0x800, 0x800 (black): the engine writes the whole frame.  [I] the field roles; [I] the
 *       colour words are 12-bit, [A] the low half of +0x24 is Cb.
 *   [I] pixels are two bytes, C then Y, C = Cb on even and Cr on odd pixels (the black fill word is 0x00800080).
 *   [O] unit table 0xE77EDC: twelve engines, at 0xF4040000 / 0xF4060000 / 0xF4070000 and the same three
 *       offsets in the next three 1 MiB steps (channels 0x62.., 0x76.., 0x8A.., 0x9E..).
 *   [O] handler table 0xE8BEF0 (INTID, handler) and each handler's engine object (0x52E6C0.., which call
 *       0xB89146, needing the status nibble of every port of the job): the job-end INTIDs below;
 *       [I] level = status AND enable.
 *   [I] write port +0x00 bit 3 reverses the direction (cp_rc_resize).
 *   [A] bilinear with the first sample on the first source pixel; the phase and filter words (+0x0C, +0x10, +0x20,
 *       +0x24) are [U] and unused.  [A] the job runs CP_RC_NS after the GO.  Any other job keeps GO, logged once.
 *       A job in flight is not part of a snapshot [A].
 */
#define CP_RC_NS        1000000         /* [A] duration of a job; the driver waits for the interrupt */
#define CP_RC_R_PORT    0x200
#define CP_RC_W_PORT    0x280
#define CP_RC_FILL      0x20
#define CP_RC_KWK       0xD000          /* the frame stage, from the engine page */
#define CP_RC_REVERSE   0x8
#define CP_RC_FORMAT    0x6
#define CP_RC_FORMAT_YC 0x2
#define CP_RC_MAX       0x2000          /* [A] bound on line bytes and lines before anything is allocated */

static const hwaddr cp_rc_page[] = {
    0xF4041000ULL, 0xF4141000ULL, 0xF4241000ULL, 0xF4341000ULL,
    0xF4061000ULL, 0xF4161000ULL, 0xF4261000ULL, 0xF4361000ULL,
    0xF4071000ULL, 0xF4171000ULL, 0xF4271000ULL, 0xF4371000ULL,
    0xF40B1000ULL, 0xF41B1000ULL, 0xF40C1000ULL, 0xF41C1000ULL,     /* DST of cores 0..3 */
};
static const uint8_t cp_rc_intid[] = {
    0x4C, 0x54, 0x5C, 0x64,
    0x4E, 0x56, 0x5E, 0x66,
    0x4F, 0x57, 0x5F, 0x67,
    0x38, 0x3A, 0x3C, 0x3E,
};
#define CP_RC_DST0      12              /* first DST engine: write port +0x380, the job is all on-chip links */
#define CP_RC_SCN0      8               /* first screennail resize */
#define CP_RC_LINK      0x800           /* port +0x00 [I]: the port is wired to another unit, not to memory */

static unsigned cp_rc_wport(unsigned n)
{
    return n < CP_RC_DST0 ? CP_RC_W_PORT : 0x380;
}
static qemu_irq cp_rc_irq[ARRAY_SIZE(cp_rc_page)];  /* file scope: the snapshot blob layout stays */
static uint32_t cp_rc_jobs;
static bool cp_rc_refused;

static bool cp_rc_bounded(const CpAicPort *p)
{
    return p->lb && !(p->lb & 3) && p->lb <= CP_RC_MAX && p->lines <= CP_RC_MAX && ((p->hi >> 8) & 3) != 2;
}

static const char *cp_rc_fill(const uint32_t *regs)
{
    g_autofree uint8_t *buf = NULL;
    CpAicPort p;

    cp_aic_port_get(regs, &p);
    if (!cp_rc_bounded(&p)) {
        return "fill geometry not decodable";
    }
    buf = g_malloc((size_t)p.lb * p.lines);
    for (size_t i = 0; i < (size_t)p.lb * p.lines; i += 4) {
        stl_le_p(buf + i, regs[0x0C / 4]);
    }
    return cp_aic_lines_rw(&p, buf, true);
}

/* n lines of packed 10-bit 4:2:2 (four samples per 5 bytes, see cp_develop) to two bytes per pixel and back. */
static void cp_rc_10to8(const uint8_t *in, uint8_t *out, uint32_t pixels)
{
    for (uint32_t x = 0; x + 2 <= pixels; x += 2, in += 5, out += 4) {
        uint64_t v = ldl_le_p(in) | (uint64_t)in[4] << 32;

        for (unsigned i = 0; i < 4; i++) {
            out[i] = v >> (10 * i + 2);
        }
    }
}

static void cp_rc_8to10(const uint8_t *in, uint8_t *out, uint32_t pixels)
{
    for (uint32_t x = 0; x + 2 <= pixels; x += 2, in += 4, out += 5) {
        uint64_t v = 0;

        for (unsigned i = 0; i < 4; i++) {
            v |= (uint64_t)(in[i] << 2) << (10 * i);
        }
        stl_le_p(out, v);
        out[4] = v >> 32;
    }
}

/*
 * A resize whose read port is an on-chip link (+0x00 bits 11 / 12): no memory holds its source, so the destination is
 * the scene at the scaler's destination size [A].  [O] movie mode: engines 8 and 9 each write 960 x 1080 in 1200-byte
 * lines 2400 bytes apart, 1200 bytes from each other: the two halves of a 1920 x 1080 plane of 10 bits per pixel,
 * the one plane VPH R4 reads; no other port writes a chroma plane.  [O] the display path sets the DCD decompressor up
 * for it, so [I] it is compressed YC, 4:2:2, with chroma inside.  [U] the codec.  [A] Our layout, five bytes per four
 * pixels: the two 4-bit YC pairs of cp_yc4_pack(), then one zero byte.
 */
static const char *cp_rc_link10(const uint32_t *wr, const uint32_t *sc, unsigned core)
{
    g_autofree uint8_t *dst = NULL;
    uint32_t dw = sc[0x2C / 4] >> 16, dh = sc[0x2C / 4] & 0xFFFF;
    uint32_t pitch, x0 = 0, width = dw;
    CpAicPort out;

    cp_aic_port_get(wr, &out);
    if (out.gap > 0 && out.gap <= CP_RC_MAX) {     /* a strip of a picture one pitch wide, at its address */
        pitch = out.lb + out.gap;
        width = pitch / 5 * 4;
    }
    if (!width || !(sc[0] & 1) || !cp_rc_bounded(&out) || (dw & 3) || dh != out.lines || out.lb != dw / 4 * 5) {
        return "link source: the write port is not a 10-bit plane of the scaler's size";
    }
    if (width != dw) {
        x0 = core * dw % width;         /* [I] core n writes strip n; a buffer need not be pitch aligned */
    }
    cp_scene_expose(0, CP_DGAIN_MOVIE);
    dst = g_malloc0((size_t)out.lb * dh);
    for (uint32_t y = 0, was = 0; y < dh; y++) {
        uint8_t *line = dst + (size_t)y * out.lb;
        unsigned sy = cp_scene_isp_y(y, dh);
        unsigned kind = cp_scene_row(sy) << 16 | cp_scene_row(sy + 1);

        if (y && kind == was) {
            memcpy(line, line - out.lb, out.lb);
            continue;
        }
        was = kind;
        for (uint32_t x = 0; x < dw; x += 2) {
            uint8_t rgb[2][3];

            cp_scene_isp(x0 + x, y, width, dh, rgb[0]);
            cp_scene_isp(x0 + x + 1, y, width, dh, rgb[1]);
            cp_yc4_pack(rgb, line + x / 4 * 5 + (x & 2));
        }
    }
    return cp_aic_lines_rw(&out, dst, true);
}

/* n pixels of the compressed 10-bit YC of the movie plane, in our layout (cp_rc_link10 [A]), to two bytes per pixel. */
static void cp_rc_yc4to8(const uint8_t *in, uint8_t *out, uint32_t pixels)
{
    for (uint32_t x = 0; x + 4 <= pixels; x += 4, in += 5, out += 8) {
        for (unsigned i = 0; i < 4; i++) {
            int c = 128 + ((int)(in[i] & 0xF) - 8) * 128 / 7;    /* inverse of cp_yc4_pack() */

            out[2 * i] = MIN(MAX(c, 0), 255);
            out[2 * i + 1] = (in[i] >> 4) * 17;
        }
    }
}

/*
 * [O] In movie mode the recording picture of the main pin is written by port +0x380 of 0xF4000000 and 0xF4100000
 * (the two halves of 3840 x 2160 compressed YC, 2400-byte strips of 4800-byte lines), once per picture, into a ring
 * of buffers.  The model does not draw 4K pictures nobody reads: it remembers the buffers (left half's address) and
 * draws one when a reader asks for it.  [A] The reader then sees the scene as it is at that time.  Not in the
 * checkpoint: the next picture names its buffer again.
 */
#define CP_REC_PORT     0xF4000380ULL
#define CP_REC_LINE     4800u
static uint32_t cp_rec_buf[8];
static unsigned cp_rec_next;

static void cp_rec_note(uint32_t addr)
{
    for (unsigned i = 0; i < ARRAY_SIZE(cp_rec_buf); i++) {
        if (cp_rec_buf[i] == addr) {
            return;
        }
    }
    cp_rec_buf[cp_rec_next++ % ARRAY_SIZE(cp_rec_buf)] = addr;
}

/* Draws the recording picture a read port is about to take, if that is what its buffer holds. */
static const char *cp_rec_render(const uint32_t *rd, uint32_t lines)
{
    uint32_t wr[0x30 / 4] = { 0 }, sc[0x30 / 4] = { 0 };

    for (unsigned i = 0; i < ARRAY_SIZE(cp_rec_buf); i++) {
        if (rd[0x20 / 4] && cp_rec_buf[i] == rd[0x20 / 4]) {
            wr[0x18 / 4] = rd[0x18 / 4];
            wr[0x20 / 4] = rd[0x20 / 4];
            wr[0x24 / 4] = CP_REC_LINE;
            wr[0x2C / 4] = lines - 1;
            sc[0] = 1;
            sc[0x2C / 4] = (CP_REC_LINE / 5 * 4) << 16 | lines;
            return cp_rc_link10(wr, sc, 0);
        }
    }
    return NULL;
}

/*
 * A load by the AP from a recording buffer (its video encoder, a6700-imola.c): the bytes of the one line it asks
 * for are drawn first, as above.  Lines of the same scene rows are drawn once per guest time.
 */
static void cp_rec_fill(uint64_t addr, uint32_t n)
{
    static uint8_t kept[2][CP_REC_LINE / 2];
    static uint64_t key[2];
    static int64_t at[2];

    for (unsigned i = 0; i < ARRAY_SIZE(cp_rec_buf); i++) {
        uint64_t off = addr - cp_rec_buf[i];
        uint32_t y = off / CP_REC_LINE, b = off % CP_REC_LINE, h = b / (CP_REC_LINE / 2);
        unsigned sy;
        uint64_t k;

        if (!cp_rec_buf[i] || addr < cp_rec_buf[i] || y >= 2160 || n != CP_REC_LINE / 2 || b % n) {
            continue;
        }
        cp_scene_expose(0, CP_DGAIN_MOVIE);
        sy = cp_scene_isp_y(y, 2160);
        k = 1ULL << 32 | cp_scene_row(sy) << 16 | cp_scene_row(sy + 1);
        if (key[h] != k || at[h] != qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)) {
            for (uint32_t j = 0; j < n / 5 * 4; j += 2) {
                uint32_t x = h * (n / 5 * 4) + j;
                uint8_t rgb[2][3];

                cp_scene_isp(x, y, CP_REC_LINE / 5 * 4, 2160, rgb[0]);
                cp_scene_isp(x + 1, y, CP_REC_LINE / 5 * 4, 2160, rgb[1]);
                cp_yc4_pack(rgb, kept[h] + j / 4 * 5 + (j & 2));
            }
            key[h] = k;
            at[h] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        }
        address_space_write(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED, kept[h], n);
        return;
    }
}

static const char *cp_rc_resize(const uint32_t *rd, const uint32_t *wr, const uint32_t *sc, const uint32_t *kwk)
{
    g_autofree uint8_t *src = NULL, *dst = NULL, *a = NULL, *b = NULL;
    uint8_t *pic;
    size_t pitch;
    uint32_t hstep = sc[0x18 / 4], vstep = sc[0x1C / 4], sw, sh, dw, dh, fw, fh, x0 = 0, y0 = 0;
    bool framed = kwk && (kwk[0x0C / 4] & 1);
    CpAicPort in, out;
    const char *why;

    cp_aic_port_get(rd, &in);
    cp_aic_port_get(wr, &out);
    /* [O] the scaler words give the pixel widths; a line of 2.5 bytes per pixel is 10-bit (still development) */
    uint32_t outw = framed ? kwk[0x1C / 4] >> 16 : sc[0x2C / 4] >> 16;
    bool deep = in.lb == (sc[0x28 / 4] >> 16) / 2 * 5 && out.lb == outw / 2 * 5;

    /*
     * [O size] a source line of 1.25 bytes per pixel into two bytes per pixel: the movie thumbnail, 3840 x 2160 to
     * 1280 x 720, from a picture of the video plane's compressed YC [I]
     */
    bool plane = in.lb == (sc[0x28 / 4] >> 16) / 4 * 5 && out.lb == outw * 2;

    sw = deep ? in.lb / 5 * 2 : plane ? in.lb / 5 * 4 : in.lb / 2, sh = in.lines;
    dw = deep ? out.lb / 5 * 2 : out.lb / 2, dh = out.lines;
    fw = dw, fh = dh;
    if (framed) {
        dw = sc[0x2C / 4] >> 16, dh = sc[0x2C / 4] & 0xFFFF;
        x0 = kwk[0x18 / 4] >> 16, y0 = kwk[0x18 / 4] & 0xFFFF;
        if (kwk[0x14 / 4] != sc[0x2C / 4] || kwk[0x1C / 4] != (fw << 16 | fh) || (x0 & 1) || x0 + dw > fw ||
            y0 + dh > fh) {
            return "frame stage and port geometry do not describe a framed resize";
        }
    } else if (sc[0x2C / 4] >> 16 == dw && (sc[0x2C / 4] & 0xFFFF) < dh) {
        /* [A] without the frame stage the engine writes the scaler's lines only */
        out.lines = fh = dh = sc[0x2C / 4] & 0xFFFF;
    }
    if (!(sc[0] & 1) || !cp_rc_bounded(&in) || !cp_rc_bounded(&out) || !hstep || !vstep ||
        sc[0x28 / 4] != (sw << 16 | sh) || sc[0x2C / 4] != (dw << 16 | dh)) {
        return "scaler and port geometry do not describe a resize";
    }
    src = g_malloc((size_t)in.lb * in.lines);
    dst = g_malloc((size_t)out.lb * out.lines);
    if (plane && in.lb == CP_REC_LINE) {
        why = cp_rec_render(rd, in.lines);
        if (why) {
            return why;
        }
    }
    why = cp_aic_lines_rw(&in, src, false);
    if (why) {
        return why;
    }
    if (deep) {
        if (wr[0] & CP_RC_REVERSE) {
            return "a mirrored 10-bit resize is not decoded";
        }
        a = g_malloc((size_t)sw * 2 * sh);
        for (uint32_t y = 0; y < sh; y++) {
            cp_rc_10to8(src + (size_t)y * in.lb, a + (size_t)y * sw * 2, sw);
        }
    }
    if (plane) {
        a = g_malloc((size_t)sw * 2 * sh);
        for (uint32_t y = 0; y < sh; y++) {
            cp_rc_yc4to8(src + (size_t)y * in.lb, a + (size_t)y * sw * 2, sw);
        }
    }
    if (deep) {
        pic = b = g_malloc((size_t)fw * 2 * fh);
        pitch = fw * 2;
    } else {
        pic = dst;
        pitch = out.lb;
    }
    if (framed) {
        const uint8_t luma = kwk[0x20 / 4] >> 4, c[2] = { kwk[0x24 / 4] >> 4, kwk[0x24 / 4] >> 20 };

        for (uint32_t y = 0; y < fh; y++) {
            for (uint32_t x = 0; x < fw; x++) {
                pic[(size_t)y * pitch + 2 * x] = c[x & 1];
                pic[(size_t)y * pitch + 2 * x + 1] = luma;
            }
        }
    }
    a6700_rc_scale(a ? a : src, a ? sw * 2 : in.lb, sw, sh, pic + (size_t)y0 * pitch + 2 * x0, pitch, dw, dh,
                   hstep, vstep);
    if (deep) {
        for (uint32_t y = 0; y < fh; y++) {
            cp_rc_8to10(pic + (size_t)y * pitch, dst + (size_t)y * out.lb, fw);
        }
    }
    if (wr[0] & CP_RC_REVERSE) {
        /*
         * [I] +0x00 bit 3: the port runs backwards from its start address, which is the line's last pixel
         * (display resize of playback: last pixel of the buffer, gap -608, a 180 degree turn), so a line
         * steps by gap - line bytes.  [A] Cb stays on even pixels.
         */
        for (uint32_t y = 0; y < fh; y++) {
            uint8_t *line = dst + (size_t)y * out.lb;
            g_autofree uint8_t *fwd = g_memdup2(line, out.lb);

            for (uint32_t x = 0; x < fw; x++) {
                uint8_t *d = line + 2 * (fw - 1 - x);

                d[0] = fwd[2 * ((x & ~1u) | ((fw - 1 - x) & 1))];
                d[1] = fwd[2 * x + 1];
            }
        }
        out.lo -= out.lb - 2;
        out.gap -= 2 * out.lb;
    }
    return cp_aic_lines_rw(&out, dst, true);
}

static uint32_t *cp_rc_regs[ARRAY_SIZE(cp_rc_page)];  /* an engine's page, followed by its scaler page */
static QEMUTimer *cp_rc_timer[ARRAY_SIZE(cp_rc_page)];

static void cp_rc_irq_update(unsigned n)
{
    qemu_set_irq(cp_rc_irq[n], (cp_rc_regs[n][0] & cp_rc_regs[n][8 / 4]) != 0);
}

/*
 * A resize fed by the sensor stream (movie mode) ends with the frame it processes: it takes the next frame that starts
 * after its GO [I].  The display path arms its count of the two halves only after it has set the job up
 * (DispImageProtector, 0x4B1BAC), so an end shortly after the GO leaves that count wrong for good.
 * The three words are in the boot checkpoint only, not in savevm rungs (nor is cp_dev_still).
 */
static uint32_t cp_rc_wait, cp_rc_taken, cp_rc_passed;     /* bit per engine */

static void cp_rc_frame(bool end)
{
    if (!end) {
        cp_rc_taken = cp_rc_wait;
        cp_rc_wait = 0;
        return;
    }
    for (unsigned n = 0; cp_rc_taken; n++, cp_rc_taken >>= 1) {
        if (cp_rc_taken & 1) {
            cp_rc_passed |= 1u << n;
            timer_mod(cp_rc_timer[n], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        }
    }
}

/* The job of one engine, from its registers as they stand CP_RC_NS after the GO. */
static void cp_rc_run(void *opaque)
{
    unsigned n = (uintptr_t)opaque;
    uint32_t *regs = cp_rc_regs[n], *rd = &regs[CP_RC_R_PORT >> 2], *wr = &regs[cp_rc_wport(n) >> 2];
    const uint32_t *sc = &regs[0x1000 >> 2];
    const char *why;
    bool fill;

    if (!(wr[0] & 1)) {
        cp_rc_wait &= ~(1u << n);   /* stopped before it ran: the next job waits for its own frame */
        cp_rc_taken &= ~(1u << n);
        cp_rc_passed &= ~(1u << n);
        return;
    }
    fill = wr[0] & CP_RC_FILL;
    if (fill) {
        why = cp_rc_fill(wr);
    } else if (!(rd[0] & 1)) {
        return;                     /* the read port is not started yet; its GO schedules the job again */
    } else if (rd[0] & CP_RC_LINK) {
        /* a unit of the development chain: nothing to read; only a memory destination gets a picture */
        why = NULL;
        if (!(wr[0] & CP_RC_LINK) && wr[9] * 4 == (sc[0x2C / 4] >> 16) * 5) {
            if (!(cp_rc_passed & (1u << n))) {
                cp_rc_wait |= 1u << n;
                return;
            }
            cp_rc_passed &= ~(1u << n);
            why = cp_rc_link10(wr, sc, (cp_rc_page[n] >> 20) & 3);   /* movie mode: the video layer */
        } else if (!(wr[0] & CP_RC_LINK)) {
            why = n >= CP_RC_SCN0 && n < CP_RC_SCN0 + 4 ?
                  cp_develop(cp_rc_page[n] + CP_RC_W_PORT, cp_rc_page[CP_RC_SCN0] + CP_RC_W_PORT,
                             CP_DEV_SCN_W, CP_DEV_SCN_H) :
                  "link source into memory on an engine that is not decoded";
        }
        if (n == CP_RC_DST0) {
            /* [A] the units in front of DST (TDL, the CamCore raw read ports) are done with their input */
            cp_dev_ports_idle(0xF40A0000ULL);
            cp_dev_ports_idle(CP_DEV_RAW_PORT - 0x200);
        }
    } else if ((rd[0] & CP_RC_FORMAT) != CP_RC_FORMAT_YC || (wr[0] & CP_RC_FORMAT) != CP_RC_FORMAT_YC) {
        why = "port format is not decoded";
    } else if ((rd[0] & (CP_RC_REVERSE | 0x10)) || (wr[0] & 0x10)) {
        why = "port direction is not decoded";
    } else {
        why = cp_rc_resize(rd, wr, sc, n < CP_RC_DST0 ? &regs[CP_RC_KWK >> 2] : NULL);
    }
    if (why) {
        if (!cp_rc_refused) {
            cp_rc_refused = true;
            error_printf("a6700-cp-rc: engine %u keeps GO: %s (read +0x00 %x %u x %u, write +0x00 %x %u x %u, "
                         "scaler %x %08x %08x %x %x)\n", n, why, rd[0], rd[9], rd[11] + 1, wr[0], wr[9], wr[11] + 1,
                         sc[0], sc[0x28 / 4], sc[0x2C / 4], sc[0x18 / 4], sc[0x1C / 4]);
        }
        return;
    }
    wr[0] &= ~1u;
    regs[0] |= 1u << (cp_rc_wport(n) - CP_RC_R_PORT) / 0x80 * 4;    /* the write port's nibble */
    if (!fill) {
        rd[0] &= ~1u;
        regs[0] |= 1u;
    }
    if (cp_rc_jobs++ < 16) {
        error_printf("a6700-cp-rc: %s done: space %u address 0x%08x, %u bytes x %u lines\n",
                     fill ? "fill" : "resize", (wr[6] >> 8) & 3, wr[8], wr[9], (wr[11] & 0xFFFF) + 1);
    }
    cp_rc_irq_update(n);
}

static bool cp_rc_write(CpRegs *r, hwaddr word, uint32_t v)
{
    hwaddr abs = r->base + word, page = abs & ~(hwaddr)0xFFF;
    uint32_t off = abs & 0xFFF, *regs;
    unsigned n = 0;

    if (abs == CP_REC_PORT && (v & 1)) {
        cp_rec_note(r->r[(word >> 2) + 0x20 / 4]);      /* the generic store takes the word */
        return false;
    }
    while (n < ARRAY_SIZE(cp_rc_page) && cp_rc_page[n] != page) {
        n++;
    }
    if (n == ARRAY_SIZE(cp_rc_page) || (off != 0 && off != 8 && off != CP_RC_R_PORT && off != cp_rc_wport(n))) {
        return false;
    }
    regs = &r->r[(page - r->base) >> 2];
    cp_rc_regs[n] = regs;
    if (off == 0) {
        regs[0] &= ~v;
    } else {
        r->r[word >> 2] = v;
    }
    if ((off == CP_RC_R_PORT || off == cp_rc_wport(n)) && (v & 1)) {
        timer_mod(cp_rc_timer[n], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CP_RC_NS);
    }
    cp_rc_irq_update(n);
    return true;
}

/*
 * [I] Port +0x1C bits 19:18 of an engine's ports select the start-address mask from the driver table 0x50AA00
 * {7, 1, 15, 0} (0x50A9D8, checked at 0xB453C8).  The display resizes of playback start the write port at the
 * last two-byte pixel of the buffer (address 6 mod 8), so the ports report code 1: two-byte alignment.
 */
static uint32_t cp_rc_read(const CpRegs *r, hwaddr word, uint32_t v)
{
    hwaddr abs = r->base + word, page = abs & ~(hwaddr)0xFFF;
    uint32_t off = abs & 0xFFF;

    for (unsigned n = 0; cp_cev && n < ARRAY_SIZE(cp_rc_page); n++) {
        if (cp_rc_page[n] == page && (off == CP_RC_R_PORT + 0x1C || off == CP_RC_W_PORT + 0x1C)) {
            return (v & ~(3u << 18)) | (1u << 18);
        }
    }
    return v;
}

/* Called before the generic store: write-1-to-clear status words and the enables.  True if handled. */
static bool cp_cev_write(CpRegs *r, hwaddr word, uint32_t v)
{
    hwaddr abs = r->base + word;
    bool w1c = false, enable = false;

    if (!cp_cev) {
        return false;
    }
    if (cp_rc_write(r, word, v)) {
        return true;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(cp_cev_load); i++) {
        if (abs == cp_cev_load[i]) {
            r->r[word >> 2] = v & ~1u;  /* load request: taken at once */
            return true;
        }
    }
    if (r == cp_cev_regs[CEV_LINK]) {
        if (word == CP_CEV_LANE_SET) {
            r->r[word >> 2] |= v;
            return true;
        }
        if (word == CP_CEV_LANE_CLR) {
            r->r[CP_CEV_LANE_SET >> 2] &= ~v;
        }
        return false;
    }
    if ((r->base >= 0xF3C10000ULL && r->base <= 0xF3C30000ULL && !(r->base & 0xFFFF)) ||
        r == cp_cev_regs[CP_CEV_L0_PAGE] || r == cp_cev_regs[CP_CEV_L0_PAGE + 1]) {
        w1c = word == CP_CEV_STAT || word == CP_CEV_STAT + 4;
        enable = word == CP_CEV_ENABLE;
    } else if (r == cp_cev_regs[CEV_PIG]) {
        w1c = word == CP_CEV_PIG_STAT || word == CP_FOPD0_STAT;
        enable = word == CP_CEV_PIG_ENABLE || word == CP_FOPD0_ENABLE;
    } else if (r == cp_cev_regs[CP_CEV_DST_PAGE] || r == cp_cev_regs[CP_CEV_DST_PAGE + 1]) {
        w1c = word == CP_CEV_DST_STAT;
        enable = word == CP_CEV_DST_ENABLE;
    }
    if (!w1c && !enable) {
        return false;
    }
    r->r[word >> 2] = w1c ? r->r[word >> 2] & ~v : v;
    if (enable && cp_cev->logged < 16) {
        cp_cev->logged++;
        error_printf("a6700-cp-camcore-events: enable 0x%" HWADDR_PRIx " = 0x%08x\n", abs, v);
    }
    cp_cev_lines(cp_cev);
    return true;
}

static void cp_cev_exit(Notifier *n, void *data)
{
    CpCev *m = cp_cev;

    error_printf("a6700-cp-camcore-events: exit: frames %u, status bits set %u, link port GO cleared %u, "
                 "DRAM port frames written %u, DSTLV port ends %u\n", m->frames, m->raised, m->go_cleared,
                 cp_cev_dma_frames, cp_cev_dst_ends);
}

static void cp_cev_create(DeviceState *gic)
{
    CpCev *m;
    A6700SnapBlob *b;

    if (!cp_camv || !cp_p2s || !cp_cev_regs[0] || !cp_cev_regs[CEV_PIG] || !cp_cev_regs[CEV_LINK]) {
        error_printf("sony-a6700-cp: cp-camcore-events=on stays inert: needs cp-camv-sync, cp-imager-p2s, "
                     "cp-slvsec and cp-camcore\n");
        return;
    }
    m = g_new0(CpCev, 1);
    m->irq_clv = qdev_get_gpio_in(gic, CP_CEV_CLV_INTID - 32);
    m->irq_pig = qdev_get_gpio_in(gic, CP_CEV_CAMLV_INTID - 32);
    if (cp_zpd) {
        cp_zpd->irq = qdev_get_gpio_in(gic, CP_ZPD_INTID - 32);
    }
    for (unsigned n = 0; n < 2; n++) {
        cp_cev_irq_dst[n] = qdev_get_gpio_in(gic, CP_CEV_DST_INTID + 2 * n - 32);
    }
    for (unsigned n = 0; n < 2; n++) {
        cp_cev_irq_l0[n] = qdev_get_gpio_in(gic, CP_CEV_L0_INTID + n - 32);
    }
    cp_cev_irq_fopd0 = qdev_get_gpio_in(gic, CP_FOPD0_INTID - 32);
    for (unsigned n = 0; n < 2; n++) {
        cp_idt_irq[n] = qdev_get_gpio_in(gic, CP_IDT_INTID + n - 32);
    }
    cp_idt_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_idt_end, NULL);
    cp_dcvp_irq = qdev_get_gpio_in(gic, CP_DCVP_INTID - 32);
    cp_dcvp_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_dcvp_end, NULL);
    for (unsigned k = 0; k < ARRAY_SIZE(cp_dev_unit); k++) {
        for (unsigned n = 0; n < 4; n++) {
            cp_dev_irq[k][n] = qdev_get_gpio_in(gic, cp_dev_unit[k].intid + 8 * n - 32);
        }
    }
    cp_dev_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_dev_end, NULL);
    cp_dev_gic = ARM_GIC_COMMON(gic);
    if (cp_isp) {
        cp_prc_irq = qdev_get_gpio_in(gic, CP_PRC_INTID - 32);
    }
    for (unsigned n = 0; n < ARRAY_SIZE(cp_rc_irq); n++) {
        cp_rc_irq[n] = qdev_get_gpio_in(gic, cp_rc_intid[n] - 32);
        cp_rc_timer[n] = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_rc_run, (void *)(uintptr_t)n);
    }
    m->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_cev_fire, m);
    b = a6700_snap_register("cp-camcore-events", 0, m, sizeof(*m));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCev, irq_clv));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCev, irq_pig));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCev, timer));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCev, exit_notifier));
    a6700_snap_timer(b, m->timer);
    cp_cev = m;
    m->exit_notifier.notify = cp_cev_exit;
    qemu_add_exit_notifier(&m->exit_notifier);
    error_printf("sony-a6700-cp: cp-camcore-events=on: per camera V of a streaming sensor, CLV PIG start/end "
                 "(INTID 0x34) and CamLV PIG start/end (INTID 0x6A) where enabled, link port GO cleared, DRAM "
                 "write ports filled from a static test-pattern scene [I/A]\n");
}

/*
 * cp-input (default on, =off): the body's rotary inputs and the touch panel, at the hardware level.
 * File scope, no saved state (input state only).  Firmware contracts from cpapp-b.bin:
 *  rear dial = TPU unit 4 (0xF100F000), control wheel = TPU unit 5 (0xF1010000): the jog manager (config Backup
 *    0x01060020/21 = units 4/5; 0x69B724) opens them in mode 4 (phase counting, TMDR +0x04) and polls the 16-bit
 *    counter +0x14; 1 count per detent with 16 detents (rear, value 22) and 4 counts per detent with 15 (wheel,
 *    value 24) [O].  A setter step is that many A/B edges; phase mode 1 counts each edge [I, sibling TPU].
 *  front dial = the FG capture block at 0xF48081E0 channel 0, position +0x08 (low 16 bits) / +0x0C, read by
 *    CBearFgRingDial (0x856F62), key code 0x10000013 [O code, I that this ring is the front dial].  One detent is
 *    one count: the ring's configuration in real RAM gives 21 counts per revolution (0x856D26: degrees in 8.8 =
 *    counts*92160/21 = 4388), and (4388*60+128)>>8 = 1028 is the value the camera reports per detent [O/I].
 *  Direction: positive = counter up = clockwise [A].
 *  touch = controller at 7-bit 0x20 on CP i2c0 (DW_apb_i2c 0xF1012000, INTID 429), INT on P17.20 (active low)
 *    [O CP driver 0x6AD132/0x6ACF30, Backup 0x0101003E, TAR 0x20 in run da-5].
 *    FocalTech-style map [I]: 0x02 TD_STATUS + two 6-byte
 *    points (XH bits 7:6 event 0 down, 1 up, 2 contact, 3 none; YH bits 7:4 id), 0x91 a counter the driver
 *    wants to change between reads, 0xA5 power mode.  Raw range 720x480; the driver scales to 640x480 [O].
 *    Every other register reads 0 [U].  Reset on P11.13; INT pulses once when the controller is ready (below).
 *  eye = proximity sensor at 7-bit 0x38 on i2c0 [O CP driver 0x67AE4A/0x67BB78; real RAM: it selects 0x38 and
 *    counts no transfer errors; I ROHM RPR-0521RS by address and map].  The driver writes MODE_CONTROL 0x41 /
 *    ALS_PS_CONTROL 0x42 and reads PS data 0x44/0x45.  Its INT output is P17.23 (EYE_DET), the pin the "eye" key
 *    drives: PS reads 0x0800 while that pin is low and PS_EN (0x41 bit 6) is set, else 0 [A levels; the driver
 *    takes more than 4000 as saturation, O 0x67BCA8].  Every other register reads what was written, else 0 [U].
 *  i2c0 controller (first 4 KiB of the cp-i2c window; i2c1..i2c4 stay plain storage): programmed registers live in
 *    the region's snapshotted words.  Modelled as DW_apb_i2c for every target address [I, DW databook]:
 *    IC_STATUS TFNF/TFE plus RFNE/RFF, IC_ENABLE_STATUS follows IC_ENABLE, TX_EMPTY whenever enabled, the
 *    interrupt registers and their read-to-clear words; IC_COMP_PARAM_1 0x000F0F00 (16/16 FIFOs) [A].  An
 *    address without a slave here ends in TX_ABRT (source 7B_ADDR_NOACK) and STOP_DET; whether the camera
 *    answers the CP's other i2c0 target 0x44 is [U].  FIFO, interrupt latches and touch state are not saved
 *    (input state) and are cleared with the machine reset.  =off leaves the whole window plain storage.
 */
/* test-block-begin: cp-input */
#define CP_TOUCH_ADDR 0x20
#define CP_EYE_ADDR 0x38
#define CP_EYE_PS_NEAR 0x0800   /* [A] a covered reading; above 4000 the driver takes it as saturated and rechecks */
#define CP_TOUCH_FIFO 16
#define CP_FG_PER_DETENT 1

typedef struct CpTouch {
    uint32_t *reg;                  /* the i2c0 window's stored words (saved with the region) */
    uint32_t latched, abrt;
    uint8_t rx[CP_TOUCH_FIFO];
    unsigned nrx;
    bool open, recv, have_ptr, aborted, read_frame;
    uint8_t ptr, pmode, beat;
    uint16_t x, y;
    uint8_t ev;                     /* 0 down, 1 up, 2 contact, 3 none */
    bool int_low;
    unsigned ncmd, nframe;          /* transfers to 0x20 and touch-report reads, for the cp-touch log line */
    uint8_t eye[0x100];             /* proximity sensor registers, as written */
    bool eye_near;                  /* EYE_DET pin low */
} CpTouch;

static CpTouch cp_tc = { .ev = 3 };

/* TPU phase counting: one A/B edge per count, only while running (+0x2C bit 0) in mode 4 (+0x04). */
static bool cp_dial_tpu_step(uint32_t *r, int counts)
{
    if (!(r[0x2C >> 2] & 1) || (r[0x04 >> 2] & 0xF) != 4) {
        return false;
    }
    r[0x14 >> 2] = (r[0x14 >> 2] & ~0xFFFFu) | ((r[0x14 >> 2] + counts) & 0xFFFF);
    return true;
}

static uint8_t cp_touch_reg(CpTouch *t, uint8_t a)
{
    bool down = t->ev == 0 || t->ev == 2;

    switch (a) {
    case 0x02: return down;
    case 0x03: return (t->ev << 6) | ((t->x >> 8) & 0xF);
    case 0x04: return t->x & 0xFF;
    case 0x05: return (t->y >> 8) & 0xF;                /* id 0 */
    case 0x06: return t->y & 0xFF;
    case 0x09: return 0xC0;                             /* second point: no event */
    case 0x0B: return 0xF0;
    case 0x91: return ++t->beat;
    case 0xA5: return t->pmode;
    default:   return 0;
    }
}

static uint8_t cp_eye_reg(const CpTouch *t, uint8_t a)
{
    if (a == 0x44 || a == 0x45) {
        uint16_t ps = t->eye_near && (t->eye[0x41] & 0x40) ? CP_EYE_PS_NEAR : 0;

        return a == 0x44 ? ps & 0xFF : ps >> 8;
    }
    return t->eye[a];
}

/* A frame was read: a press becomes a contact, a lift is gone. */
static void cp_touch_frame_done(CpTouch *t)
{
    t->ev = t->ev == 0 ? 2 : t->ev == 1 ? 3 : t->ev;
    t->int_low = false;
}

static void cp_touch_stop(CpTouch *t)
{
    t->open = t->have_ptr = false;
    if (t->read_frame) {
        t->read_frame = false;
        cp_touch_frame_done(t);
    }
}

/* IC_DATA_CMD write: bit 8 read, bit 9 STOP, bit 10 RESTART */
static void cp_touch_data_cmd(CpTouch *t, uint32_t cmd)
{
    bool recv = (cmd >> 8) & 1;

    unsigned addr = t->reg[0x04 >> 2] & 0x7F;

    if (!(t->reg[0x6C >> 2] & 1) || t->aborted) {
        return;
    }
    if (addr != CP_TOUCH_ADDR && addr != CP_EYE_ADDR) {
        t->abrt = 1u << 0;                              /* 7B_ADDR_NOACK */
        t->latched |= (1u << 6) | (1u << 9);
        t->aborted = true;
        return;
    }
    if (!t->open || (cmd & (1u << 10)) || recv != t->recv) {
        if (!recv) {
            t->have_ptr = false;
        }
        t->open = true;
        t->recv = recv;
        t->latched |= (1u << 10) | (1u << 8);
    }
    t->ncmd += addr == CP_TOUCH_ADDR;
    if (recv) {
        if (addr == CP_TOUCH_ADDR) {
            t->read_frame |= t->ptr == 0x02;
            t->nframe += t->ptr == 0x02;
        }
        if (t->nrx < CP_TOUCH_FIFO) {
            t->rx[t->nrx++] = addr == CP_EYE_ADDR ? cp_eye_reg(t, t->ptr) : cp_touch_reg(t, t->ptr);
            t->ptr++;
        } else {
            t->latched |= 1u << 1;
        }
    } else if (!t->have_ptr) {
        t->ptr = cmd & 0xFF;
        t->have_ptr = true;
    } else {
        if (addr == CP_EYE_ADDR) {
            t->eye[t->ptr] = cmd & 0xFF;
        } else if (t->ptr == 0xA5) {
            t->pmode = cmd & 0xFF;
        }
        t->ptr++;
    }
    if (cmd & (1u << 9)) {
        cp_touch_stop(t);
        t->latched |= 1u << 9;
    }
}

static uint32_t cp_touch_raw(const CpTouch *t)
{
    uint32_t raw = t->latched;

    if (t->reg[0x6C >> 2] & 1) {
        raw |= 1u << 4;                                 /* TX_EMPTY: commands run in the write */
    }
    if (t->nrx > (t->reg[0x38 >> 2] & 0xFF)) {
        raw |= 1u << 2;
    }
    return raw;
}

static bool cp_touch_irq_level(const CpTouch *t)
{
    return (cp_touch_raw(t) & t->reg[0x30 >> 2]) != 0;
}

static uint32_t cp_touch_i2c_read(CpTouch *t, unsigned off)
{
    switch (off) {
    case 0x10: {
        uint32_t b = 0;

        if (!t->nrx) {
            t->latched |= 1u << 0;
        } else {
            b = t->rx[0];
            memmove(t->rx, t->rx + 1, --t->nrx);
        }
        return b;
    }
    case 0x2C: return cp_touch_raw(t) & t->reg[0x30 >> 2];
    case 0x34: return cp_touch_raw(t);
    case 0x40: t->latched = 0; t->aborted = false; t->abrt = 0; return 0;
    case 0x44: t->latched &= ~(1u << 0); return 0;
    case 0x48: t->latched &= ~(1u << 1); return 0;
    case 0x4C: t->latched &= ~(1u << 3); return 0;
    case 0x54: t->latched &= ~(1u << 6); t->aborted = false; t->abrt = 0; return 0;
    case 0x5C: t->latched &= ~(1u << 8); return 0;
    case 0x60: t->latched &= ~(1u << 9); return 0;
    case 0x64: t->latched &= ~(1u << 10); return 0;
    case 0x70: return 6u | (t->nrx ? 8u : 0) | (t->nrx == CP_TOUCH_FIFO ? 16u : 0);
    case 0x74: return 0;
    case 0x78: return t->nrx;
    case 0x80: return t->abrt;
    case 0x9C: return t->reg[0x6C >> 2] & 1;
    case 0xF4: return 0x000F0F00;                       /* [A] FIFO depth 16/16 */
    default:   return t->reg[off >> 2];
    }
}

static void cp_touch_i2c_write(CpTouch *t, unsigned off, uint32_t v)
{
    if (off == 0x10) {
        cp_touch_data_cmd(t, v);
        return;
    }
    t->reg[off >> 2] = v;
    if (off == 0x6C && !(v & 1)) {
        cp_touch_stop(t);
        t->nrx = 0;
        t->latched = 0;
        t->aborted = false;
    }
}

/* "x,y,down|move|up" in panel coordinates; false with t unchanged when the request makes no sense. */
static bool cp_touch_request(CpTouch *t, const char *s)
{
    unsigned x, y;
    char what[8];
    bool down = t->ev == 0 || t->ev == 2;

    if (sscanf(s, "%u,%u,%7s", &x, &y, what) != 3 || x >= 720 || y >= 480) {
        return false;
    }
    if (!strcmp(what, "down")) {
        t->ev = 0;
    } else if (!strcmp(what, "move") && down) {
        t->ev = 2;
    } else if (!strcmp(what, "up") && down) {
        t->ev = 1;
    } else {
        return false;
    }
    t->x = x;
    t->y = y;
    t->int_low = true;
    return true;
}

/* "rear|wheel|front:+n|-n" -> dial index 0..2 and detents */
static bool cp_dial_token(const char *s, int *dial, int *detents)
{
    static const char *const name[3] = { "rear", "wheel", "front" };
    const char *colon = strchr(s, ':');
    char *end;
    long n;

    if (!colon) {
        return false;
    }
    n = strtol(colon + 1, &end, 10);
    if (end == colon + 1 || *end || !n || n < -32 || n > 32) {
        return false;
    }
    for (int i = 0; i < 3; i++) {
        if ((size_t)(colon - s) == strlen(name[i]) && !strncmp(s, name[i], colon - s)) {
            *dial = i;
            *detents = n;
            return true;
        }
    }
    return false;
}
/* test-block-end: cp-input */

static bool cp_input = true;
static uint32_t cp_fg_pos;                  /* FG channel 0 position */
static uint32_t *cp_dial_tpu_regs[2];       /* TPU units 4 (rear) and 5 (wheel) */
static qemu_irq cp_touch_i2c_irq;
static char *cp_input_last[2];
static uint32_t cp_gpioint_pin, cp_gpioint_seen;    /* port 17 levels, defined with cp-gpioint */

/* Machine reset: controller registers and the input devices' state go back to power-on. */
static void cp_touch_reset(void *opaque)
{
    uint32_t *reg = cp_tc.reg;

    memset(reg, 0, 0x1000);
    cp_tc = (CpTouch){ .ev = 3, .reg = reg };
    cp_fg_pos = 0;
}

static void cp_touch_lines(void)
{
    if (cp_touch_i2c_irq) {
        qemu_set_irq(cp_touch_i2c_irq, cp_touch_irq_level(&cp_tc));
    }
    if (cp_ctl_gpio) {
        qemu_set_irq(qdev_get_gpio_in(cp_ctl_gpio, 17 * 32 + 20), !cp_tc.int_low);
    }
}

/*
 * The driver pulses P11.13 high for 350 ms (Backup 0x00F90A2F/30 = port 11 pin 13; 0x6ACD12, 0x6ACD9E), keeps a
 * "waiting" flag 0x16E7580 and takes the next INT as "controller ready" without reading a frame (0x1E9BDE);
 * until then a touch is consumed [O].  So the controller pulses INT once after the release [I]; after 5 ms [A],
 * ahead of a suspend queued behind the enable, which holds the reset again (seen with 100 ms: no second pulse).
 * A pulse still due is not saved (input state).
 */
static QEMUTimer *cp_touch_boot_timer;
static int cp_touch_reset_pin;

static void cp_touch_boot_done(void *opaque)
{
    if (!cp_tc.int_low) {
        cp_tc.int_low = true;
        cp_touch_lines();
        cp_tc.int_low = false;
        cp_touch_lines();
    }
}

static void cp_touch_reset_line(void *opaque, int n, int level)
{
    if (level) {
        timer_del(cp_touch_boot_timer);
    } else if (cp_touch_reset_pin) {
        timer_mod(cp_touch_boot_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 5 * SCALE_MS);
    }
    cp_touch_reset_pin = level;
}

static uint64_t cp_regs_read(void *opaque, hwaddr off, unsigned size)
{
    CpRegs *s = opaque;
    uint32_t v = s->r[off >> 2];

    if (cp_input && s->base == 0xF1012000 && off < 0x1000) {
        bool was_low = cp_tc.int_low;

        v = cp_touch_i2c_read(&cp_tc, off & ~3ULL);
        if (was_low != cp_tc.int_low) {
            cp_touch_lines();
        } else if (cp_touch_i2c_irq) {
            qemu_set_irq(cp_touch_i2c_irq, cp_touch_irq_level(&cp_tc));
        }
        return (v >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
    }
    if (cp_input && s->base + (off & ~3ULL) == 0xF48081E8) {
        v = cp_fg_pos & 0xFFFF;
    } else if (cp_input && s->base + (off & ~3ULL) == 0xF48081EC) {
        v = cp_fg_pos >> 16;
    }

    if (cp_is_scu_pll(s->base + off) && (v & BIT(27))) {
        v |= BIT(24);
    }
    if (cp_scu_straps && s->setclr && s->base + (off & ~3ULL) == 0xF1388F10) {
        v = cp_scu_bootmode;                    /* E6700002: read-only BOOTMODE strap */
    }
    v = cp_mtg_status_derive(s, off & ~3ULL, v);    /* E9607: no-op unless cp-mtg-status=on */
    v = cp_camv_counter_read(s, off & ~3ULL, v);    /* E9767: no-op unless cp-camv-sync=on */
    v = cp_vphu2_counter_read(s, off & ~3ULL, v);   /* E9866: no-op unless cp-vph-u2-compare=on */
    v = cp_adc_read(s, off & ~3ULL, v);             /* E9870: no-op unless cp-adc=on */
    v = cp_tpu_read(s, off & ~3ULL, v);             /* E9870: no-op unless cp-tpu=on */
    v = cp_disp_latch_read(s, off & ~3ULL, v);      /* E9882: no-op unless cp-disp-latch=on */
    v = cp_vout_ready_read(s, off & ~3ULL, v);      /* E9883: no-op unless cp-vout-ready=on */
    v = cp_sa_read(s, off & ~3ULL, v);              /* E9870: no-op unless cp-idt-sa=on */
    v = cp_evr1_read(s, off & ~3ULL, v);            /* E9870: no-op unless cp-evsel-u1=on */
    v = cp_slvsec_read(s, off & ~3ULL, v);          /* cp-slvsec: no-op unless on */
    v = cp_p2s_read(s, off & ~3ULL, v);             /* cp-imager-p2s: no-op unless on */
    v = cp_rc_read(s, off & ~3ULL, v);              /* cp-camcore-events: resize port alignment code */
    if (cp_ddrc_cmd && s->base == A6700_DDRC_BASE) {
        v = a6700_ddrc_cmd_read(&cp_ddrc_cmd_st, s->r, off & ~3ULL, v);   /* plan W.1 */
    }
    return (v >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
}

/*
 * Log-only capture of the capture and video port programs (plan-CK step C): no behaviour change. Ports [O,
 * channel table 0x10E391C] CLV ch 41, 42, 44, 46..50, DST/TDL ch 51..72, DSTLV/TDLLV ch 73..83, and the VPH
 * readers R4 / R10. Printed: +0x00..+0x44 at the first 4 GO writes (+0x00 bit 0) and the first 8 writes of
 * +0x04 / +0x08 of each port. Register words only, no memory content.
 */
static const struct { uint32_t addr; const char *name; } cp_port_cap[] = {
    { 0xF3C22200, "ch41" }, { 0xF3C32200, "ch42" }, { 0xF3C32300, "ch44" }, { 0xF3C11400, "ch46" },
    { 0xF3C11480, "ch47" }, { 0xF3C22400, "ch48" }, { 0xF3C32380, "ch49" }, { 0xF3C32480, "ch50" },
    { 0xF40B1200, "ch51" }, { 0xF40B1300, "ch52" }, { 0xF40B1280, "ch53" }, { 0xF40B1380, "ch54" },
    { 0xF41B1200, "ch55" }, { 0xF41B1300, "ch56" }, { 0xF41B1280, "ch57" }, { 0xF41B1380, "ch58" },
    { 0xF40C1200, "ch59" }, { 0xF40C1300, "ch60" }, { 0xF40C1280, "ch61" }, { 0xF40C1380, "ch62" },
    { 0xF41C1200, "ch63" }, { 0xF41C1300, "ch64" }, { 0xF41C1280, "ch65" }, { 0xF41C1380, "ch66" },
    { 0xF40A0200, "ch67" }, { 0xF40A0280, "ch68" }, { 0xF40A0300, "ch69" }, { 0xF40A0380, "ch70" },
    { 0xF40A0400, "ch71" }, { 0xF40A0480, "ch72" }, { 0xF3C91200, "ch73" }, { 0xF3C91300, "ch74" },
    { 0xF3C91280, "ch75" }, { 0xF3C91380, "ch76" }, { 0xF3D91200, "ch77" }, { 0xF3D91300, "ch78" },
    { 0xF3D91280, "ch79" }, { 0xF3D91380, "ch80" }, { 0xF3C80200, "ch81" }, { 0xF3C80300, "ch82" },
    { 0xF3C80380, "ch83" }, { 0xF42A1400, "vph-R4" }, { 0xF42A4300, "vph-R10" },
};

static uint64_t cp_dmac_guest_pc(void);

static void cp_port_capture(CpRegs *s, hwaddr word, uint32_t v)
{
    static uint8_t go_seen[ARRAY_SIZE(cp_port_cap)], st_seen[ARRAY_SIZE(cp_port_cap)];
    uint32_t addr = s->base + word, reg = addr & 0x7F;
    bool go = reg == 0 && (v & 1);

    if (!go && reg != 0x4 && reg != 0x8) {
        return;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(cp_port_cap); i++) {
        if (cp_port_cap[i].addr != (addr & ~0x7FU)) {
            continue;
        }
        if (go && go_seen[i] < 4) {
            g_autoptr(GString) line = g_string_new(NULL);

            g_string_printf(line, "a6700-cp-port: %s GO#%u 0x%08x +00=%08x", cp_port_cap[i].name,
                            ++go_seen[i], addr, v);
            for (unsigned r = 4; r <= 0x44; r += 4) {
                g_string_append_printf(line, " +%02x=%08x", r, s->r[(word + r) >> 2]);
            }
            error_printf("%s pc=0x%08" PRIx64 "\n", line->str, cp_dmac_guest_pc());
        } else if (!go && st_seen[i] < 8) {
            st_seen[i]++;
            error_printf("a6700-cp-port: %s write +%02x=%08x pc=0x%08" PRIx64 "\n", cp_port_cap[i].name,
                         reg, v, cp_dmac_guest_pc());
        }
        return;
    }
}

/*
 * cp-f348-window: the line latch of CamCore SGC1 ch0 (Camera::CamCore::Sgc1, vtable 0xD349A4). Its stop (0x2668D0)
 * sets +0x1014 bit 0 and polls until the hardware clears it, then reads the current V line from +0x1018[13:0] and
 * stops only for 5 <= line < total - 2, or on 0x3FFF [O]. total is +0x1020[13:0] (the V length the driver wrote).
 * [I] the latch completes at once; 0x3FFF when +0x1000 bit 0 (run, 0x77474E) is clear.
 * [A] one SGC1 frame is one camera V of 900900 clocks of 54 MHz, phase from virtual time 0.
 * [U] +0x1018[29:16], which the firmware only stores, reads 0.
 */
static void cp_sgc1_written(CpRegs *s, hwaddr word)
{
    uint32_t total, line = 0x3FFF;

    if (s->base != 0xF3481000 || word != 0x14 || !(s->r[0x14 >> 2] & 1)) {
        return;
    }
    total = s->r[0x20 >> 2] & 0x3FFF;
    if ((s->r[0] & 1) && total) {
        uint64_t clocks = muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), 54000000, NANOSECONDS_PER_SECOND);

        line = muldiv64(clocks % 900900, total, 900900);
    }
    s->r[0x18 >> 2] = line;
    s->r[0x14 >> 2] &= ~1U;
}

static void cp_regs_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    CpRegs *s = opaque;
    hwaddr word = off & ~3ULL;
    uint32_t v = (uint32_t)val;

    if (size != 4) {
        unsigned shift = (off & 3) * 8;
        uint32_t mask = MAKE_64BIT_MASK(0, size * 8) << shift;

        v = (s->r[word >> 2] & ~mask) | (((uint32_t)val << shift) & mask);
    }
    if (cp_input && s->base == 0xF1012000 && off < 0x1000) {
        bool was_low = cp_tc.int_low;

        cp_tc.eye_near = cp_gpioint_seen & ~cp_gpioint_pin & (1u << 23);    /* reads run in the write */
        cp_touch_i2c_write(&cp_tc, word, v);
        if (was_low != cp_tc.int_low) {
            cp_touch_lines();
        } else if (cp_touch_i2c_irq) {
            qemu_set_irq(cp_touch_i2c_irq, cp_touch_irq_level(&cp_tc));
        }
        return;
    }
    cp_port_capture(s, word, v);
    if (cp_cev_write(s, word, v)) {     /* cp-camcore-events: no-op unless on */
        return;
    }
    if (cp_gap_write(s, word, v)) {    /* E9599: no-op unless a cp-hs-latch/-prc-ports/-scu-cmd/-adc-irq opt-in is on */
        return;
    }
    if (cp_vfx_write(s, word, v)) {     /* cp-vfxmix: no-op unless the option is on */
        return;
    }
    if (cp_scu_straps && s->setclr && s->base + word == 0xF1388F10) {
        return;                                 /* E6700002: BOOTMODE strap is read-only */
    }
    if (cp_cec && s->base == CP_CEC_BASE) {
        if (word == CP_CEC_STATUS) {
            s->r[word >> 2] &= ~((uint32_t)val << ((off & 3) * 8));
            return;
        }
        if (word == CP_CEC_TX_START && (v & 1)) {
            s->r[CP_CEC_STATUS >> 2] |= CP_CEC_ST_NACK;
            v &= ~1u;
        }
    }
    if (cp_dcvp_write(s, word, v) || cp_idt_write(s, word, v) || cp_dev_write(s, word, v) ||
        cp_cdet_write(s, word, v)) {       /* cp-camcore-events: no-op unless on */
        return;
    }
    if (cp_isp && s->base == CP_ISP_PORT_BASE) {    /* cp-isp: the PRC unit */
        if (word == CP_ISP_PORT_STATUS || word == CP_ISP_PORT_ENABLE) {
            s->r[word >> 2] = word == CP_ISP_PORT_STATUS ? s->r[word >> 2] & ~v : v;
            cp_prc_lines(s);
            return;
        }
        if (word == CP_ISP_PORT_ACTIVE && (v & 1)) {
            cp_prc_page = s;
        }
        if (word == CP_ISP_PORT_STOP && !v) {
            s->r[CP_ISP_PORT_ACTIVE >> 2] = 0;
            cp_prc_page = NULL;
        }
    }
    if (!s->setclr || cp_is_scu_pll(s->base + word) || cp_is_scu_plain(s->base + word)) {
        s->r[word >> 2] = v;
        if (cp_ddr_phy && s->base == A6700_DDRC_BASE) {
            a6700_ddrc_latch_write(s->r, word);     /* cp-ddr-phy: DDRC +0x44C latches (a6700-ddr.c) */
        }
        if (cp_ddrc_cmd && s->base == A6700_DDRC_BASE) {
            unsigned shift = (off & 3) * 8;
            uint32_t lane = (uint32_t)(MAKE_64BIT_MASK(0, size * 8) << shift);

            a6700_ddrc_cmd_write(&cp_ddrc_cmd_st, s->r, word, ((uint32_t)val << shift) & lane);   /* plan W.1 */
        }
        cp_mtg_written(s, word);    /* E9551: no-op unless cp-mtg-recv-tick=on */
        cp_vph_written(s, word);    /* E9598: no-op unless cp-vph-sync=on */
        cp_panel_written(s, word);  /* cp-panel: no-op unless the option and scanout-dir are set */
        cp_siox_written(s, word);   /* E9865: no-op unless cp-sio-xfer=on */
        cp_adc_written(s, word);    /* E9870: no-op unless cp-adc=on */
        cp_disp_latch_written(s, word); /* E9882: no-op unless cp-disp-latch=on */
        cp_sa_written(s, word);     /* E9870: no-op unless cp-idt-sa=on */
        cp_evr1_written(s, word);   /* E9870: no-op unless cp-evsel-u1=on */
        cp_camv_written(s, word);   /* E9767: no-op unless cp-camv-sync=on */
        cp_ref_written(s, word);    /* E9770: no-op unless cp-mtg-ref-tick=on */
        cp_camcore_written(s, word);    /* plan AG: no-op unless cp-camcore=on (+0x810 bits 0/16) */
        cp_p2s_written(s, word);        /* cp-imager-p2s: no-op unless on */
        cp_sgc1_written(s, word);       /* cp-f348-window: SGC1 ch0 line latch */
        return;
    }
    switch (word & 0xC) {
    case 0x0:
        s->r[word >> 2] = v;
        break;
    case 0x4:
        s->r[(word & ~0xFULL) >> 2] |= v;
        break;
    case 0x8:
        s->r[(word & ~0xFULL) >> 2] &= ~v;
        break;
    default:
        break;
    }
}

static const MemoryRegionOps cp_regs_ops = {
    .read = cp_regs_read,
    .write = cp_regs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/*
 * As cp_create_regs, at a chosen priority and snapshot instance id. The id is base >> 12 for every
 * window that owns its base; a lower-priority window behind other pages needs its own.
 */
static MemoryRegion *cp_create_regs_at(MemoryRegion *sysmem, const char *name, hwaddr base,
                                       hwaddr size, bool setclr, int priority, int snap_id)
{
    CpRegs *s = g_new0(CpRegs, 1);

    s->setclr = setclr;
    s->base = base;
    s->r = g_new0(uint32_t, size / 4);
    if (cp_ddr_phy && base == A6700_DDRC_BASE) {
        /*
         * cp-ddr-phy seed 0xF105A2CC [O data: readback copy 0xFE0933E0 -> MIS 0x7C5, live 05]: the
         * low byte only; bytes +1..+3 were not recovered and stay reset 0 [A].
         */
        s->r[0x2CC / 4] = 0x05;
    }
    memory_region_init_io(&s->mr, NULL, &cp_regs_ops, s, name, size);
    memory_region_add_subregion_overlap(sysmem, base, &s->mr, priority);
    for (unsigned i = 0; i < ARRAY_SIZE(cp_cev_page); i++) {
        /* the CPU reaches the region of the higher priority; cp-isp maps a lower one at some of these bases */
        if (cp_cev_page[i] == base && (priority > 0 || !cp_cev_regs[i])) {
            cp_cev_regs[i] = s;
        }
    }
    {
        /* E9413 snapshot state: the register words (one section per window base) */
        A6700SnapBlob *b = a6700_snap_register("cp-regs", snap_id, s, sizeof(*s));

        a6700_snap_keep(b, A6700_SNAP_FIELD(CpRegs, mr));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpRegs, r));
        a6700_snap_buf(b, s->r, size);
    }
    return &s->mr;
}

static MemoryRegion *cp_create_regs(MemoryRegion *sysmem, const char *name,
                                    hwaddr base, hwaddr size, bool setclr)
{
    return cp_create_regs_at(sysmem, name, base, size, setclr, 1, (int)(base >> 12));
}

/*
 * E9428 cp-dma330=on (default off; replaces the cp-dma-window storage pages): QEMU's pl330 at
 * 0xF1056000 / 0xF1057000, the AP machine's DMA330 pattern (sony-a6700.c a6700_create_pl330).
 * Driver contract [O, cpapp-b.bin]: the CP driver touches only DSR +0x0 (init 0xBD9C38),
 * INTEN +0x20 (read-modify-write, 0xBD9BD6/0xBD9394), DBGSTATUS +0xD00, DBGINST0/1 +0xD08/+0xD0C
 * and DBGCMD +0xD04 (0xBD9C08..0xBD9C1A; DBGINST0 = ch<<24 | 0xA2<<16 | ch<<8, i.e. DMAGO with
 * ns = 1), and in its ISR (0xBD98FC) INT_EVENT_RIS +0x24, INTCLR +0x2C and FSRC +0x34. No read of
 * CR0..CR4/CRD (+0xE00..+0xE14) exists in 0xBD9000..0xBDB800 [O-neg], so the configuration
 * properties only need 8 channels and 8 events. Interrupts [O image INTNO table, E9236]: channel
 * ISR n (n = 0..7) tests INT_EVENT_RIS bit n, so event n -> INTIDs 0x138 + n (ctrl 0) /
 * 0x159 + n (ctrl 1); the manager ISR reads FSRC, so the abort line -> INTID 0x158 / 0x179.
 * [A] PNS/INS all non-secure and manager non-secure at reset (as on the AP: the DMAGO ns bit is
 * set). The DMA master is the CP system address space (CP VA = PA for the code and data seen so
 * far [A]). The pages at 0xF1058000 / 0xF1059000 are two PL080 (hw/misc/a6700-pl080.c).
 */
static void cp_create_dma330(MemoryRegion *sysmem, DeviceState *gic)
{
    static const struct { hwaddr base; unsigned chan_intid, mgr_intid; } c[2] = {
        { CP_DMA0_BASE, 0x138, 0x158 },
        { CP_DMA1_BASE, 0x159, 0x179 },
    };

    for (unsigned k = 0; k < 2; k++) {
        DeviceState *dev = qdev_new("pl330");
        SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

        qdev_prop_set_uint32(dev, "num_chnls", 8);
        qdev_prop_set_uint8(dev, "num_periph_req", 32);
        qdev_prop_set_uint8(dev, "num_events", 8);
        qdev_prop_set_uint8(dev, "data_width", 64);
        qdev_prop_set_uint32(dev, "PNS", 0xFFFFFFFF);
        qdev_prop_set_uint32(dev, "INS", 0xFFFFFFFF);
        qdev_prop_set_uint8(dev, "mgr_ns_at_rst", 1);
        object_property_set_link(OBJECT(dev), "memory", OBJECT(sysmem), &error_abort);
        sysbus_realize_and_unref(sbd, &error_fatal);
        sysbus_mmio_map_overlap(sbd, 0, c[k].base, 1);  /* above the cp.unmapped catch-all */
        sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(gic, c[k].mgr_intid - 32));
        for (unsigned i = 0; i < 8; i++) {
            sysbus_connect_irq(sbd, i + 1, qdev_get_gpio_in(gic, c[k].chan_intid + i - 32));
        }
    }
    error_printf("sony-a6700-cp: cp-dma330=on (E9428): pl330 x2 at 0x%llx/0x%llx, events -> "
                 "INTID 312..319 / 345..352, abort -> 344 / 377\n", (unsigned long long)CP_DMA0_BASE,
                 (unsigned long long)CP_DMA1_BASE);
}

/* E9428 adam-stub: window, buffers, GPIO wiring and snapshot state (contract at cp_adam_*). */
static void cp_adam_create(SonyA6700CpState *s, MemoryRegion *sysmem, DeviceState *gpio)
{
    MemoryRegion *win = g_new0(MemoryRegion, 1);
    A6700SnapBlob *b;

    memset(&cp_adam, 0, sizeof(cp_adam));
    cp_adam_on = true;
    cp_adam_rdy_ns = s->adam_stub_rdy_ns;
    cp_adam_fe = g_malloc0(CP_ADAM_FE_SIZE);
    cp_adam_nb = g_malloc0(CP_ADAM_NB_SIZE);
    if (s->adam_stub_status && *s->adam_stub_status) {
        cp_adam_status_path = s->adam_stub_status;
        cp_adam_load_status(cp_adam_status_path);
    }
    cp_adam_rdy_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_adam_rdy_cb, NULL);
    cp_adam_p97 = qdev_get_gpio_in(gpio, 9 * 32 + 7);
    qdev_connect_gpio_out_named(gpio, "out", 8 * 32 + 4,
                                qemu_allocate_irq(cp_adam_boot_req, NULL, 0));
    memory_region_init_io(win, NULL, &cp_adam_win_ops, NULL, "cp-adam-window",
                          CP_ADAM_WIN_SIZE);
    memory_region_add_subregion_overlap(sysmem, CP_ADAM_WIN_BASE, win, 1);
    b = a6700_snap_register("cp-adam", 0, &cp_adam, sizeof(cp_adam));
    a6700_snap_buf(b, cp_adam_fe, CP_ADAM_FE_SIZE);
    a6700_snap_buf(b, cp_adam_nb, CP_ADAM_NB_SIZE);
    a6700_snap_timer(b, cp_adam_rdy_timer);
    error_printf("sony-a6700-cp: adam-stub=on (E9428/E9423 s5): P8.4 -> P9.7 after %u ns [A], "
                 "P9.4 = 1 [A]; STIG 0x65/0x72 config registers + CRC-32; window "
                 "0xD4000000..0xDBFFFFFF over cp.memcfg4; status %s\n", cp_adam_rdy_ns,
                 cp_adam_status_path ? cp_adam_status_path : "none (status reads refuse)");
}

/*
 * plan AI: two cortex-a7 cores in their own cpu-cluster (cluster-id 1: gdbstub pid 2, the loose CP
 * cores have the default pid). Both start powered off, so they hold until the boot release. MPIDR
 * Aff0 = 0/1 (MPIDR & 3 is the core id the app reads [I]). Realized after the CPU children.
 */
static void cp_adam_cpus_create(MemoryRegion *space)
{
    static const char *const names[CP_ADAM_NCPU] = { "adam-cpu0", "adam-cpu1" };
    DeviceState *cluster = qdev_new(TYPE_CPU_CLUSTER);

    Object *cpuobj[CP_ADAM_NCPU];

    qdev_prop_set_uint32(cluster, "cluster-id", 1);
    for (unsigned i = 0; i < CP_ADAM_NCPU; i++) {
        cpuobj[i] = object_new(ARM_CPU_TYPE_NAME("cortex-a7"));
        /*
         * plan AO: a Cortex-A7 always has the Security Extensions [O ARM TRM]; the app's NSACR accesses
         * (0x0FE67DF4/0x0FE67DFC) are UNDEF without them. The reset state is Secure SVC, which matches an INTROM
         * handoff [I]; the loader starts there with the MMU off [A].
         */
        object_property_set_bool(cpuobj[i], "has_el3", true, &error_abort);
        object_property_set_bool(cpuobj[i], "has_el2", false, &error_abort);
        /* plan AO [I]: TVAL 12000 = 1 ms tick; QEMU's default for this core is 62.5 MHz. Before realize. */
        object_property_set_int(cpuobj[i], "cntfrq", CP_ADAM_CNTFRQ, &error_abort);
        object_property_set_bool(cpuobj[i], "start-powered-off", true, &error_abort);
        object_property_set_uint(cpuobj[i], "mp-affinity", i, &error_abort);
        object_property_set_link(cpuobj[i], "memory", OBJECT(space), &error_abort);
        object_property_add_child(OBJECT(cluster), names[i], cpuobj[i]);
    }
    /*
     * The cluster is realized before its CPUs (as xlnx-zynqmp): realizing it assigns cluster_index 1,
     * which the vCPU realize bakes into the TB flags (tcg_cpu_init_cflags). A CPU realized first keeps
     * the unassigned index of the loose CP cores and would share their translated blocks, although
     * Adam 0x0FEC0000 and CP 0x0FEC0000 are different memory.
     */
    qdev_realize(cluster, NULL, &error_fatal);
    for (unsigned i = 0; i < CP_ADAM_NCPU; i++) {
        qdev_realize(DEVICE(cpuobj[i]), NULL, &error_fatal);
    }
    cp_adam_cpu0 = CPU(cpuobj[0]);
    for (unsigned i = 0; i < CP_ADAM_NCPU; i++) {
        cp_adam_cpu_all[i] = CPU(cpuobj[i]);   /* plan AI2: the GIC wiring reaches both cores */
    }
    error_printf("sony-a6700-cp: adam cores (plan AO): has_el3 (Secure SVC at reset [I]), cntfrq %u Hz [I], QEMU "
                 "tick %u ns (%.2f ns real) [A rounding]\n", CP_ADAM_CNTFRQ,
                 (unsigned)(NANOSECONDS_PER_SECOND / CP_ADAM_CNTFRQ), 1e9 / CP_ADAM_CNTFRQ);
}

static uint32_t cp_adam_npu_pending;        /* plan BJ: NPU interrupt bits, see the NPU front end below */
static void cp_adam_npu_irq_update(void);

static void cp_adam_real_reset(void *opaque)
{
    a6700_aspi_adam_reset();
    /* a machine reset starts the Adam boot again: the next first request releases CPU0 */
    timer_del(cp_adam_rdy_timer);
    cp_adam.boots = 0;
    cp_adam.entry = 0;
    cp_adam.sec_ok = 0;
    cp_adam.bootreq = 0;
    memset(cp_adam_regpage, 0, sizeof(cp_adam_regpage));
    cp_adam_status_seen = false;
    /* plan AI2: plain storage resets to 0 with the machine (the DDR and CP RAM keep their contents) */
    for (unsigned i = 0; i < CP_ADAM_NSTORE; i++) {
        memset(cp_adam_pages[i].buf, 0, cp_adam_pages[i].size);
    }
    /*
     * plan AX: NPU +0x030 = 0xD4 [I: the app's init (fn 0xFE322B8) reads register 0x30 through the kernel-driver READ_REG
     * (fn 0xFE36038) into [0xFEAF098] [O]; network create (fn 0xFE2E484) compares it with the NBG target word, 0xD4 in
     * all 15 blobs of the NB archive [O]; the value itself and that the driver reads 0x03000030 are [I]]
     */
    stl_le_p(cp_adam_pages[CP_ADAM_PAGE_NPU].buf + 0x30, 0xD4);
    cp_adam_npu_pending = 0;
    cp_adam_npu_irq_update();
    memset(cp_adam_ddrc, 0, CP_ADAM_DDRC_SIZE);
    memset(cp_adam_phy, 0, CP_ADAM_PHY_SIZE);
    memset(&cp_adam_dev, 0, sizeof(cp_adam_dev));
    /* plan AX: the port 3 latch and the interrupt block are zero again, so the wires to the CP read low: no false edge */
    cp_adam_hif_level = 0;
    cp_adam_hif_irq_out = 0;
    if (cp_adam_pin7_level) {
        cp_adam_pin7_level = false;
        qemu_set_irq(cp_adam_pin7_irq, 0);
    }
    cp_adam_pin6_driven = false;
}

/*
 * plan AO GPIO ports: six ports of 16 pins at 0x01005100..0x01005600 (stride 0x100) inside the one 0x01005000
 * storage page [O census 4: table fn 0xFE1DDC4, data 0x0FE7A3F8; driver fn 0xFE3C460..0xFE3C57C, 0xFE3BE20,
 * 0xFE3BD78/0xFE3BDCC]. Per port [O offsets, I semantics]:
 *   - +0x04 / +0x08 write 1 << pin = set / clear the output latch, the storage word at +0x00;
 *   - +0x24 / +0x28 set / clear the storage word at +0x20;
 *   - +0x10 reads the latch +0x00 back (loopback of the outputs): no direction register is decoded, so inputs
 *     without a wire read as the latch too; port 3 (0x01005400) pin 5 reads the CP wire level (plan AX);
 *   - the set / clear aliases read 0, as a6700-gpio and cp-gpioint [I];
 *   - everything else stays storage [U]. The pin interrupts of port 3 (INTID 0x20 + pin) are the block at
 *     0x01006000 (plan AX, below).
 * The Adam loader's patch writes at 0x01005120..0x01005660 [O census 4] go through the same decode.
 */

/*
 * plan AX: the Adam GPIO port 3 interrupt block, 8 words at 0x01006000, bit n = pin n of port 3 [O fn 0xFE3C2F8..0xFE3C772;
 * names [I]]: +0x00 MASK (1 = masked), +0x04 both-edge flag, +0x08 raw pin level (read only), +0x0C latched status
 * (read only), +0x10 CLEAR (write 1 clears status bit n, reads 0), +0x14 type bit 0, +0x18 type bit 1, +0x1C unused. Reset
 * 0 [A]. Type (+0x18, +0x14) = (0,1) high and (0,0) low [I: mode 1 is high level or rising edge, equivalent for a latched
 * pulse]. Status bit n latches whenever the condition holds, evaluated on every write to the block and on every
 * pin change, only for the wired pin (CP P0.6 -> pin 5 [I, high]; with cp-aspi CP P0.7 -> pin 4 [I]); an unwired input never meets a
 * condition [A], so pin 1 (mode 0) does not fire at attach. The GIC line n = status & !MASK, level, INTID 0x20 + n.
 * A wired pin with +0x04 set or type 2 or 3 is not configured on this image [O attach accepts mode 0 or 1]: logged, stop.
 */
/* test-block-begin: adam-hif */
static uint32_t cp_adam_hif_wired = 0x20u;    /* pin 5: HIF request; cp-aspi adds pin 4, the SPI request */
#define CP_ADAM_HIF_MASK    0
#define CP_ADAM_HIF_BOTH    1
#define CP_ADAM_HIF_RAW     2
#define CP_ADAM_HIF_STATUS  3
#define CP_ADAM_HIF_CLEAR   4
#define CP_ADAM_HIF_TYPE0   5
#define CP_ADAM_HIF_TYPE1   6

/* false: a wired pin has a type this image never configures */
static bool cp_adam_hif_eval(uint32_t *w, uint32_t level)
{
    bool ok = true;

    for (unsigned n = 0; n < 16; n++) {
        uint32_t bit = 1u << n;
        unsigned type = ((w[CP_ADAM_HIF_TYPE0] >> n) & 1) | (((w[CP_ADAM_HIF_TYPE1] >> n) & 1) << 1);

        if (!(cp_adam_hif_wired & bit)) {
            continue;
        }
        if ((w[CP_ADAM_HIF_BOTH] & bit) || type > 1) {
            ok = false;
        } else if (((level & bit) != 0) == (type == 1)) {
            w[CP_ADAM_HIF_STATUS] |= bit;
        }
    }
    return ok;
}

static uint32_t cp_adam_hif_irq(const uint32_t *w)
{
    return w[CP_ADAM_HIF_STATUS] & ~w[CP_ADAM_HIF_MASK] & 0x3Fu;
}

static uint32_t cp_adam_hif_read(const uint32_t *w, uint32_t level, unsigned i)
{
    switch (i) {
    case CP_ADAM_HIF_RAW:
        return level & 0xFFFFu;
    case CP_ADAM_HIF_CLEAR:
        return 0;
    default:
        return w[i];
    }
}

/* v is the new word; for CLEAR only the bits written as 1. false as cp_adam_hif_eval */
static bool cp_adam_hif_write(uint32_t *w, uint32_t level, unsigned i, uint32_t v)
{
    if (i == CP_ADAM_HIF_CLEAR) {
        w[CP_ADAM_HIF_STATUS] &= ~v;
    } else if (i != CP_ADAM_HIF_RAW && i != CP_ADAM_HIF_STATUS) {
        w[i] = v;
    }
    return cp_adam_hif_eval(w, level);
}

/* port 3 RDATA: the CP wire level for pin 5, the latch for the rest */
static uint32_t cp_adam_hif_rdata(uint32_t latch, uint32_t level)
{
    return (latch & ~cp_adam_hif_wired) | (level & cp_adam_hif_wired);
}
/* test-block-end: adam-hif */

#define CP_ADAM_PAGE_GPIOB  12      /* plan AX: index of the page at 0x01006000 */
#define CP_ADAM_P3_OFF      0x400   /* port 3 inside the 0x01005000 page */

static bool cp_adam_gpio_read(const uint8_t *buf, hwaddr off, unsigned size, uint64_t *v)
{
    hwaddr word = off & ~3ULL;
    uint32_t latch;

    if (off < CP_ADAM_GPIO_LO || off >= CP_ADAM_GPIO_HI) {
        return false;
    }
    switch (word & 0xFF) {
    case 0x04: case 0x08: case 0x24: case 0x28:
        *v = 0;
        return true;
    case 0x10:
        latch = ldl_le_p(buf + (off & ~0xFFULL));
        if ((off & ~0xFFULL) == CP_ADAM_P3_OFF) {
            latch = cp_adam_hif_rdata(latch, cp_adam_hif_level);
        }
        *v = (latch >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
        return true;
    }
    return false;
}

static void cp_adam_hif_load(uint32_t *w)
{
    for (unsigned i = 0; i < 8; i++) {
        w[i] = ldl_le_p(cp_adam_pages[CP_ADAM_PAGE_GPIOB].buf + i * 4);
    }
}

static void cp_adam_hif_store(const uint32_t *w)
{
    for (unsigned i = 0; i < 8; i++) {
        stl_le_p(cp_adam_pages[CP_ADAM_PAGE_GPIOB].buf + i * 4, w[i]);
    }
}

/* store the evaluated words and drive the GIC lines that changed; a bad type stops (fail closed) */
static void cp_adam_hif_commit(const uint32_t *w, bool ok, hwaddr addr, unsigned size, uint64_t val)
{
    uint32_t out = cp_adam_hif_irq(w);

    cp_adam_hif_store(w);
    for (unsigned n = 0; n < 6; n++) {
        if ((out ^ cp_adam_hif_irq_out) & (1u << n)) {
            qemu_set_irq(qdev_get_gpio_in(cp_adam_gic_dev, n), (out >> n) & 1);
        }
    }
    cp_adam_hif_irq_out = out;
    if (!ok) {
        cp_adam_unmapped("gpio-b pin type", addr, size, val);
    }
}

/* the CP output wired to port 3 pin @n (5) changed */
static void cp_adam_hif_pin(void *opaque, int n, int level)
{
    uint32_t w[8];

    cp_adam_hif_level = level ? cp_adam_hif_level | (1u << n) : cp_adam_hif_level & ~(1u << n);
    cp_adam_hif_load(w);
    cp_adam_hif_commit(w, cp_adam_hif_eval(w, cp_adam_hif_level), 0x01006000, 4, level);
}

static uint64_t cp_adam_hif_page_read(hwaddr off, unsigned size)
{
    uint32_t w[8];

    if (off >= 0x20) {
        return ldn_le_p(cp_adam_pages[CP_ADAM_PAGE_GPIOB].buf + off, size);
    }
    cp_adam_hif_load(w);
    return (cp_adam_hif_read(w, cp_adam_hif_level, off >> 2) >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
}

static void cp_adam_hif_page_write(hwaddr off, uint64_t val, unsigned size)
{
    uint32_t w[8], v, lane_mask = MAKE_64BIT_MASK(0, size * 8) << ((off & 3) * 8);
    uint32_t lane = ((uint32_t)val << ((off & 3) * 8)) & lane_mask;
    unsigned i = off >> 2;

    if (off >= 0x20) {
        stn_le_p(cp_adam_pages[CP_ADAM_PAGE_GPIOB].buf + off, size, val);
        return;
    }
    cp_adam_hif_load(w);
    v = i == CP_ADAM_HIF_CLEAR ? lane : (w[i] & ~lane_mask) | lane;
    cp_adam_hif_commit(w, cp_adam_hif_write(w, cp_adam_hif_level, i, v), 0x01006000 + off, size, val);
}

/* Adam port 3 pin 7 is the output to the CP (INTID 0x120 through plan AV's GPIOINT stage): follow the latch */
static void cp_adam_p3_sync(const uint8_t *buf)
{
    bool v = (ldl_le_p(buf + CP_ADAM_P3_OFF) >> 7) & 1;
    bool ready = (ldl_le_p(buf + CP_ADAM_P3_OFF) >> 6) & 1;

    /* cp-aspi: the SPI ready toggle. Adam's pin setup drives it high: no edge; from then on every change is one. */
    cp_adam_pin6_driven |= ready;
    if (cp_adam_pin6_irq && cp_adam_pin6_driven && ready != cp_adam_pin6_level) {
        cp_adam_pin6_level = ready;
        qemu_set_irq(cp_adam_pin6_irq, ready);
    }

    if (v != cp_adam_pin7_level) {
        cp_adam_pin7_level = v;
        qemu_set_irq(cp_adam_pin7_irq, v);
    }
}

static bool cp_adam_gpio_write(uint8_t *buf, hwaddr off, uint64_t val, unsigned size)
{
    hwaddr word = off & ~3ULL;
    unsigned shift = (off & 3) * 8;
    uint32_t lane = ((uint32_t)val << shift) & (MAKE_64BIT_MASK(0, size * 8) << shift);
    uint32_t reg = word & 0xFF;
    uint8_t *latch;
    uint32_t cur;

    if (off < CP_ADAM_GPIO_LO || off >= CP_ADAM_GPIO_HI) {
        return false;
    }
    switch (reg) {
    case 0x04: case 0x08: case 0x24: case 0x28:
        latch = buf + word - (reg & 0xF);   /* +0x00 or +0x20 of the port */
        cur = ldl_le_p(latch);
        stl_le_p(latch, (reg & 8) ? cur & ~lane : cur | lane);
        return true;
    }
    return false;
}

/*
 * plan BJ NPU front end (file-scope state, layout-neutral). The app's VIP driver submits a command buffer in fn 0xFE3AD88:
 * it appends LOAD_STATE 0x08010E01 = 0x44 (event 4) and END 0x10000000 when the buffer has none (0xFE3AE9C), writes the
 * buffer address to +0x654 and (size + 7) / 8 | 0x10000 to +0x3A4 (0xFE3AE78..0xFE3AE88) [O]. Its INTID 94 handler
 * 0xFE36CD0 reads +0x010 and, when non-zero, stores it as the status and sets event flag bit 1; the create's wait
 * (cmd 4, fn 0xFE375D0, 20000 ticks) and the boot init-states wait (100 ticks) sleep on that flag [O]. The Vivante FE
 * layout is [I]: opcode = word >> 27 (1 LOAD_STATE: count (25:16, 0 = 1024), state address (15:0), count data words, padded
 * to 8 bytes; 2 END; 3 NOP, 7 WAIT [I], 9 STALL [O: 0x48000000 + token 0x701 in the 274 shader buffers of the 15 networks of
 * default.nab]: 8 bytes; 8 LINK [O: the driver's builder 0xFE2FEC4 writes 0x40000000 | prefetch size, the target in the second
 * word]). This replaces the first guess (5 WAIT, 6 LINK, 7 STALL). A load of state 0xE01 raises interrupt bit (value & 0x1F) at
 * once [A timing]; the line is high while pending & +0x014 (enable) is non-zero; a read of +0x010 returns and clears the
 * pending bits [I].
 * The model computes nothing, so only a buffer without compute work completes (the NPU belongs to the `adam` model and its
 * `=off` control; it has no option of its own). Init set [O], the states the init-states buffers load: boot buffer (fn
 * 0xFE37CC8) 0xE12, 0xE21; network init buffer (section 0xFFFF, 0x28 bytes, identical in all 15 networks) 0x28A, 0xE13,
 * 0xE4E, 0xE4F, 0xE50; its trailer (section 0xFFFE, 4 of 15 networks) 0xE03; the driver's own event 0xE01 (0xFE3AE9C).
 * Compute kicks [O position in the network command buffers, name [I etnaviv register names]]: 0x248 (CL kicker, value
 * 0xBADABEEB, last load of every shader/PPU buffer), 0x428 and 0x429 (NN, after the instruction address 0xE4C), 0x42E (TP).
 * A buffer with a kick, a state outside the init set, an opcode not listed above, a start or LINK address outside Adam DDR or
 * SRAM or not 8-byte aligned, or a LINK loop that hits the iteration cap raises nothing (logged once per cause; the firmware's
 * own timeout and error path runs). The events apply only when the whole buffer was accepted. A fetch error raises bit 31 [I].
 */
#define CP_ADAM_NPU_INTID 94

static void cp_adam_npu_irq_update(void)
{
    uint32_t en = ldl_le_p(cp_adam_pages[CP_ADAM_PAGE_NPU].buf + 0x14);

    qemu_set_irq(qdev_get_gpio_in(cp_adam_gic_dev, CP_ADAM_NPU_INTID - 32), (cp_adam_npu_pending & en) != 0);
}

static bool cp_adam_npu_fetch(uint32_t addr, void *buf, unsigned len)
{
    return address_space_read(&cp_adam_as, addr, MEMTXATTRS_UNSPECIFIED, buf, len) == MEMTX_OK;
}

/* test-block-begin: adam-npu-fe */
#define CP_ADAM_NPU_FE_MAX (1u << 20)

enum { CP_NPU_REJ_OP, CP_NPU_REJ_STATE, CP_NPU_REJ_KICK_SH, CP_NPU_REJ_KICK_NN, CP_NPU_REJ_KICK_TP,
       CP_NPU_REJ_ADDR, CP_NPU_REJ_LOOP };
static uint32_t cp_adam_npu_logged;     /* bit per rejection cause: logged once */

static void cp_adam_npu_reject(unsigned cause, const char *what, uint32_t a, uint32_t b)
{
    if (!(cp_adam_npu_logged & (1u << cause))) {
        cp_adam_npu_logged |= 1u << cause;
        fprintf(stderr, "adam: NPU FE refuses the buffer: %s 0x%08x (0x%08x); no event, the firmware times out\n",
                what, a, b);
    }
}

/* [O] the states the init-states buffers load, see the comment above */
static bool cp_adam_npu_init_state(uint32_t s)
{
    switch (s) {
    case 0xE01: case 0xE03: case 0xE12: case 0xE13: case 0xE21: case 0x28A: case 0xE4E: case 0xE4F: case 0xE50:
        return true;
    }
    return false;
}

static bool cp_adam_npu_cmd_addr_ok(uint32_t a, unsigned size)
{
    return !(a & 7) && (cp_adam_in_ddr(a, size) || cp_adam_in_sram(a, size));
}

/* 0 = accepted (*events set), 1 = refused (no event), 2 = fetch error */
static int cp_adam_npu_fe_eval(uint32_t pc, uint32_t *events)
{
    uint32_t cmd[2], data[1024], ev = 0;
    bool ended = false;

    for (unsigned n = 0; n < CP_ADAM_NPU_FE_MAX; n++) {
        unsigned op;

        if (!cp_adam_npu_cmd_addr_ok(pc, 8)) {
            cp_adam_npu_reject(CP_NPU_REJ_ADDR, "command address", pc, 0);
            return 1;
        }
        if (!cp_adam_npu_fetch(pc, cmd, 8)) {
            fprintf(stderr, "adam: NPU FE fetch error at 0x%08x\n", pc);
            return 2;
        }
        cmd[0] = le32_to_cpu(cmd[0]);
        cmd[1] = le32_to_cpu(cmd[1]);
        op = cmd[0] >> 27;
        if (op == 1) {
            unsigned cnt = (cmd[0] >> 16) & 0x3FF, addr = cmd[0] & 0xFFFF;

            cnt = cnt ? cnt : 1024;
            data[0] = cpu_to_le32(cmd[1]);
            if (cnt > 1 && (!cp_adam_npu_cmd_addr_ok(pc + 8, (cnt - 1) * 4) ||
                            !cp_adam_npu_fetch(pc + 8, data + 1, (cnt - 1) * 4))) {
                if (!cp_adam_npu_cmd_addr_ok(pc + 8, (cnt - 1) * 4)) {
                    cp_adam_npu_reject(CP_NPU_REJ_ADDR, "state data address", pc + 8, cnt);
                    return 1;
                }
                fprintf(stderr, "adam: NPU FE fetch error at 0x%08x\n", pc + 8);
                return 2;
            }
            for (unsigned i = 0; i < cnt; i++) {
                uint32_t s = addr + i;

                if (s == 0x248) {
                    cp_adam_npu_reject(CP_NPU_REJ_KICK_SH, "shader/PPU kick, state", s, pc);
                } else if (s == 0x428 || s == 0x429) {
                    cp_adam_npu_reject(CP_NPU_REJ_KICK_NN, "NN kick, state", s, pc);
                } else if (s == 0x42E) {
                    cp_adam_npu_reject(CP_NPU_REJ_KICK_TP, "TP kick, state", s, pc);
                } else if (!cp_adam_npu_init_state(s)) {
                    cp_adam_npu_reject(CP_NPU_REJ_STATE, "state outside the init set", s, pc);
                } else {
                    if (s == 0xE01) {
                        ev |= 1u << (le32_to_cpu(data[i]) & 0x1F);
                    }
                    continue;
                }
                return 1;
            }
            pc += ((1 + cnt + 1) & ~1u) * 4;
        } else if (op == 2) {
            ended = true;
            break;
        } else if (op == 3 || op == 7 || op == 9) {
            pc += 8;
        } else if (op == 8) {
            pc = cmd[1];
        } else {
            cp_adam_npu_reject(CP_NPU_REJ_OP, "opcode word", cmd[0], pc);
            return 1;
        }
    }
    if (!ended) {
        cp_adam_npu_reject(CP_NPU_REJ_LOOP, "iteration cap reached at", pc, 0);
        return 1;
    }
    *events = ev;
    return 0;
}

/* run the buffer at @pc: the pending bits change only when it was accepted (or on a fetch error) */
static void cp_adam_npu_fe_apply(uint32_t pc, uint32_t *pending)
{
    uint32_t ev = 0;

    switch (cp_adam_npu_fe_eval(pc, &ev)) {
    case 0:
        *pending |= ev;
        break;
    case 2:
        *pending |= 1u << 31;
        break;
    }
}

/* a read of +0x010 returns and clears the pending bits [I] */
static uint32_t cp_adam_npu_ack(uint32_t *pending)
{
    uint32_t w = *pending;

    *pending = 0;
    return w;
}
/* test-block-end: adam-npu-fe */

static void cp_adam_npu_fe_run(void)
{
    cp_adam_npu_fe_apply(ldl_le_p(cp_adam_pages[CP_ADAM_PAGE_NPU].buf + 0x654), &cp_adam_npu_pending);
    cp_adam_npu_irq_update();
}

/*
 * plan AP: the derived registers of the NPU, JNP and AIF pages (the rest of each page is storage). The boot path
 * polls these statuses, so they read "idle" [O decode adam-npu-jnp.md]; plan BJ adds the interrupt source above:
 *   - NPU +0x004 idle: all 20 bits set (wait-idle tests (v & 0xFFFFF) == 0xFFFFF; the reset loop tests bit 0 set) [O];
 *   - NPU +0x000 clock control: the written value with bits 17:16 (IDLE_3D / IDLE_2D) set [I], as the reset loop
 *     requires (v & 0x30000) == 0x30000 [O];
 *   - NPU +0x010 interrupt acknowledge: read-to-clear, the pending event bits [I]; +0x388 reads 0 (reset loop: bit 0 clear is
 *     good [O]);
 *   - JNP +0x08 bit 0 and AIF +0x04 busy read 0 [O: init refuses on bit 0 set; AIF loops while non-zero].
 */
static bool cp_adam_npu_read(const CpAdamPage *p, hwaddr off, unsigned size, uint64_t *v)
{
    hwaddr word = off & ~3ULL;
    uint32_t w;

    if (p == &cp_adam_pages[CP_ADAM_PAGE_NPU]) {
        switch (word) {
        case 0x000:
            w = ldl_le_p(p->buf) | 0x30000;
            break;
        case 0x004:
            w = 0xFFFFFFFF;
            break;
        case 0x010:
            w = cp_adam_npu_ack(&cp_adam_npu_pending);
            cp_adam_npu_irq_update();
            break;
        case 0x388:
            w = 0;
            break;
        default:
            return false;
        }
    } else if (p == &cp_adam_pages[CP_ADAM_PAGE_JNP] && word == 0x08) {
        w = ldl_le_p(p->buf + word) & ~1u;
    } else if (p == &cp_adam_pages[CP_ADAM_PAGE_AIF] && word == 0x04) {
        w = 0;
    } else {
        return false;
    }
    *v = (w >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
    return true;
}

/* plan AI2: storage page access (plain bytes; the self-clearing request/ack word reads 0) */
static uint64_t cp_adam_page_read(void *opaque, hwaddr off, unsigned size)
{
    const CpAdamPage *p = opaque;
    uint64_t v;

    if (off + size > p->size) {
        return 0;
    }
    if (p->self_clear && off == 0x80) {
        return 0;   /* [I self-clear, O poll] 0x01033080 reads 0 at once after the write (+0x1B24 etc.) */
    }
    if (p == &cp_adam_pages[CP_ADAM_PAGE_GPIO] && cp_adam_gpio_read(p->buf, off, size, &v)) {
        return v;
    }
    if (p == &cp_adam_pages[CP_ADAM_PAGE_GPIOB]) {
        return cp_adam_hif_page_read(off, size);
    }
    if (cp_adam_npu_read(p, off, size, &v)) {
        return v;
    }
    return ldn_le_p(p->buf + off, size);
}

static void cp_adam_page_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    const CpAdamPage *p = opaque;

    if (off + size > p->size) {
        return;
    }
    if (p == &cp_adam_pages[CP_ADAM_PAGE_GPIOB]) {
        cp_adam_hif_page_write(off, val, size);
        return;
    }
    if (p != &cp_adam_pages[CP_ADAM_PAGE_GPIO] || !cp_adam_gpio_write(p->buf, off, val, size)) {
        stn_le_p(p->buf + off, size, val);
    }
    if (p == &cp_adam_pages[CP_ADAM_PAGE_NPU]) {
        if ((off & ~3ULL) == 0x14) {
            cp_adam_npu_irq_update();
        } else if ((off & ~3ULL) == 0x3A4 && (ldl_le_p(p->buf + 0x3A4) & 0x10000)) {
            cp_adam_npu_fe_run();
        }
    }
    if (p == &cp_adam_pages[CP_ADAM_PAGE_GPIO]) {
        cp_adam_p3_sync(p->buf);   /* plan AX: also the set / clear aliases 0x01005404 / 0x01005408 */
    }
}

static const MemoryRegionOps cp_adam_page_ops = {
    .read = cp_adam_page_read,
    .write = cp_adam_page_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/*
 * plan AI2 copy engine (loader +0x1680, called once from +0x20E0 with count << 1 [O]): +0x00 control,
 * +0x10 = length - 1, +0x14 source, +0x18 destination (= 0x02000000 + 2 x regaddr [O]), +0x1C/+0x20
 * fixed, +0x28 = 0x11100000 starts the copy, +0x30 bit 16 is the busy poll (loader +0x1778 expects 0).
 * The copy completes at once [A timing]; the registers are stored as written.
 * plan AW: the app's SPI open (0xFE3D046..0xFE3D060) read-modify-writes +0x28 and +0x58 (clears bits 0..1 and
 * bit 28). The copy starts only when bit 28 rises in a +0x28 write of exactly 0x11100000 [A: bit meaning not
 * decoded], so the app's writes never replay the loader's copy.
 */
static void cp_adam_dma_start(void)
{
    uint32_t len = cp_adam_dev.dma[0x10 / 4] + 1;
    uint32_t src = cp_adam_dev.dma[0x14 / 4], dst = cp_adam_dev.dma[0x18 / 4];
    g_autofree uint8_t *buf = NULL;
    MemTxResult r;

    if (len == 0 || len > CP_ADAM_DDR_SIZE) {
        cp_adam_unmapped("dma length", CP_ADAM_DMA_BASE + 0x10, 4, len);
        return;
    }
    buf = g_malloc(len);
    r = address_space_read(&cp_adam_as, src, MEMTXATTRS_UNSPECIFIED, buf, len);
    if (r == MEMTX_OK) {
        r = address_space_write(&cp_adam_as, dst, MEMTXATTRS_UNSPECIFIED, buf, len);
    }
    fprintf(stderr, "adam: DMA copy src=0x%08x dst=0x%08x len=0x%x result=%u\n", src, dst, len,
            (unsigned)r);
    if (r != MEMTX_OK) {
        cp_adam_unmapped("dma access", dst, len, r);
    }
}

static uint64_t cp_adam_dma_read(void *opaque, hwaddr off, unsigned size)
{
    uint32_t v;

    if (off >= sizeof(cp_adam_dev.dma)) {
        return 0;
    }
    v = cp_adam_dev.dma[off / 4];
    if (cp_aspi) {
        a6700_aspi_adam_dma_read(off);
    }
    if (off == 0x30) {
        v &= ~(1u << 16);   /* copy done at once: busy bit clear */
    }
    return v;
}

static void cp_adam_dma_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    if (off >= sizeof(cp_adam_dev.dma)) {
        return;
    }
    uint32_t old = cp_adam_dev.dma[off / 4];

    cp_adam_dev.dma[off / 4] = val;
    if (off == 0x28 && (uint32_t)val == 0x11100000u && !(old & 0x10000000u)) {
        cp_adam_dma_start();
    }
    if (cp_aspi) {
        a6700_aspi_adam_dma_write(off);
    }
}

static const MemoryRegionOps cp_adam_dma_ops = {
    .read = cp_adam_dma_read,
    .write = cp_adam_dma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * plan AI2 PHY APB (loader +0x1798 image writes, +0x15E8..+0x1674 mailbox). The firmware images are
 * stored as written; instances 1..3 (offsets 0x200000 and up) are plain storage, and the mailbox
 * compares below use exact instance-0 offsets, so they never match there. Mailbox [O]: MicroReset
 * D0099 written 0 (loader +0x3760, sequence +0x3748..+0x3770 and +0x3800) posts message 0x07 (D0032)
 * and sets D0004 bit 0 to 0; the loader reads it (+0x1614,
 * +0x1630), writes 0 to D0031 (+0x1648) and polls bit 0 = 1 (+0x1660). Message 0x07 is a labelled
 * stand-in for the PHY uC result [A]; D0034 is zero [U].
 */
static uint64_t cp_adam_phy_read(void *opaque, hwaddr off, unsigned size)
{
    uint64_t v;

    if (off + size > CP_ADAM_PHY_SIZE) {
        return 0;
    }
    v = ldn_le_p(cp_adam_phy + off, size);
    if (off <= CP_ADAM_PHY_D0004 && CP_ADAM_PHY_D0004 < off + size) {
        unsigned sh = 8 * (CP_ADAM_PHY_D0004 - off);

        v = (v & ~(1ULL << sh)) | ((uint64_t)!cp_adam_dev.phy_msg << sh);
    }
    return v;
}

static void cp_adam_phy_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    if (off + size > CP_ADAM_PHY_SIZE) {
        return;
    }
    stn_le_p(cp_adam_phy + off, size, val);
    if (off <= CP_ADAM_PHY_D0099 && CP_ADAM_PHY_D0099 < off + size &&
        ldn_le_p(cp_adam_phy + CP_ADAM_PHY_D0099, 2) == 0) {
        cp_adam_dev.phy_msg = 1;
        stw_le_p(cp_adam_phy + CP_ADAM_PHY_D0032, 0x07);   /* [A] training message 0x07 */
        stw_le_p(cp_adam_phy + CP_ADAM_PHY_D0034, 0);      /* [U] second word, zero */
        fprintf(stderr, "adam: PHY MicroReset release, message 0x07 posted (loader +0x3760)\n");
    }
    if (off <= CP_ADAM_PHY_D0031 && CP_ADAM_PHY_D0031 < off + size &&
        ldn_le_p(cp_adam_phy + CP_ADAM_PHY_D0031, 2) == 0) {
        cp_adam_dev.phy_msg = 0;   /* the ack (loader +0x1648), bit 0 reads 1 (+0x1660) */
    }
}

static const MemoryRegionOps cp_adam_phy_ops = {
    .read = cp_adam_phy_read,
    .write = cp_adam_phy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/*
 * plan AI2 DDR controller. Plain storage (reset 0) with the derived bits below; each names its
 * loader write->poll pairs. Meaning of every rule [U].
 */
static uint64_t cp_adam_ddrc_read(void *opaque, hwaddr off, unsigned size)
{
    uint32_t v;

    if (off >= CP_ADAM_DDRC_SIZE) {
        return 0;
    }
    v = ldl_le_p(cp_adam_ddrc + off);
    if (off == 0x7800) {
        /*
         * plan AK [I, T A]: bit 0 = dfi_init_complete. Reset 1; it reads 0 from a write to 0x03207548
         * that takes bit 16 (dfi_init_start) from 0 to 1 until CP_ADAM_DFI_INIT_NS later. Pairs: (a)
         * 0x1AC4 -> 0x1AD8 expects 0; (b) 0x1C8C -> 0x1CC4 expects 1; (c) 0x2638 -> 0x2654 expects 1
         * (live, helper 0x1404). (a) and (c) write the same 0x7548 value with the same 0x7504, 0x7508,
         * 0x7710 and 0x7310 state, so no stateless rule exists [O]. The 0x7504 set at 0x27A4 comes
         * before 0x2638, so the old "cleared before the poll" premise was wrong [O].
         */
        v = (v & ~1u) | (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) >= cp_adam_dev.dfi_complete_deadline);
    } else if (off == 0x7760) {
        /*
         * [O] bits 11:8 read 0 (poll 0x1A14, &0xF00 == 0); bits 7:4 = 1 when the last 0x03207710 write
         * has bit 8 set and bit 9 clear, else 0. Pairs: 0x1AA0 (0x100) -> 0x1AB0 (&0xF0 == 0x10);
         * 0x1CD8 (RMW 0x200, reads 0x300) -> 0x1CEC (&0xF0 == 0).
         */
        uint32_t w710 = ldl_le_p(cp_adam_ddrc + 0x7710);

        v = (v & ~0xFF0u) | ((((w710 >> 8) & 1) && !((w710 >> 9) & 1)) ? 0x10u : 0);
    } else if (off == 0x7680) {
        /*
         * plan AP [O app pairs, I request bit]: bit 31 reads 0, the command completes at once. The app writes
         * 0x87xxxxxx and polls (v & 0x80000000) == 0 through fn 0xFE439A8: 0xFE43BB2 -> 0xFE43BB4 and
         * 0xFE43BC2 -> 0xFE43BC6. The loader's pairs poll 0x7780 bit 0 instead (the write rule below).
         */
        v &= ~0x80000000u;
    }
    return v;
}

static void cp_adam_ddrc_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    if (off >= CP_ADAM_DDRC_SIZE) {
        return;
    }
    if (off == 0x7548 && ((val >> 16) & 1) && !((ldl_le_p(cp_adam_ddrc + 0x7548) >> 16) & 1)) {
        /* plan AK: dfi_init_start 0 -> 1 arms the handshake (the 0x7548 word itself stays storage) */
        cp_adam_dev.dfi_complete_deadline = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CP_ADAM_DFI_INIT_NS;
    }
    stl_le_p(cp_adam_ddrc + off, val);
    if (off == 0x7680) {
        /* [O pairs] 0x1A48 -> 0x1A58 and 0x1A64 -> 0x1A74 poll 0x7780 bit 0 = 1: the write sets it */
        stl_le_p(cp_adam_ddrc + 0x7780, ldl_le_p(cp_adam_ddrc + 0x7780) | 1);
    }
}

static const MemoryRegionOps cp_adam_ddrc_ops = {
    .read = cp_adam_ddrc_read,
    .write = cp_adam_ddrc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * plan AI2 UART output: the PL011 chardev of the Adam side. Each completed line goes to the CP log
 * as "adam-uart: <line>" (CR dropped, a line of 255 bytes is cut). No launcher option.
 */
#define TYPE_CHARDEV_CP_ADAM_UART "chardev-cp-adam-uart"
typedef struct CpAdamUartChardev {
    Chardev parent;
    char line[256];
    unsigned len;
} CpAdamUartChardev;

#define CP_ADAM_UART_CHARDEV(obj) \
    ((CpAdamUartChardev *)object_dynamic_cast(OBJECT(obj), TYPE_CHARDEV_CP_ADAM_UART))

static int cp_adam_uart_chr_write(Chardev *chr, const uint8_t *buf, int len)
{
    CpAdamUartChardev *u = CP_ADAM_UART_CHARDEV(chr);

    for (int i = 0; i < len; i++) {
        if (buf[i] == '\r') {
            continue;
        }
        if (buf[i] == '\n' || u->len == sizeof(u->line) - 1) {
            u->line[u->len] = '\0';
            fprintf(stderr, "adam-uart: %s\n", u->line);
            u->len = 0;
            if (buf[i] == '\n') {
                continue;
            }
        }
        u->line[u->len++] = buf[i];
    }
    return len;
}

#if A6700_QEMU_11
/* 11.1: returning true without CHR_EVENT_OPENED is the old be_opened = false */
static bool cp_adam_uart_chr_open(Chardev *chr, ChardevBackend *backend, Error **errp)
{
    return true;
}
#else
static void cp_adam_uart_chr_open(Chardev *chr, ChardevBackend *backend, bool *be_opened,
                                   Error **errp)
{
    *be_opened = false;
}
#endif

static void cp_adam_uart_class_init(ObjectClass *oc, A6700_CLASS_DATA *data)
{
    ChardevClass *cc = CHARDEV_CLASS(oc);

#if A6700_QEMU_11
    cc->chr_open = cp_adam_uart_chr_open;
#else
    cc->open = cp_adam_uart_chr_open;
#endif
    cc->chr_write = cp_adam_uart_chr_write;
}

static Chardev *cp_adam_uart_chardev(void)
{
    static const TypeInfo info = {
        .name = TYPE_CHARDEV_CP_ADAM_UART,
        .parent = TYPE_CHARDEV,
        .instance_size = sizeof(CpAdamUartChardev),
        .class_init = cp_adam_uart_class_init,
    };

    if (!object_class_by_name(TYPE_CHARDEV_CP_ADAM_UART)) {
        type_register_static(&info);
    }
    return qemu_chardev_new(NULL, TYPE_CHARDEV_CP_ADAM_UART, NULL, NULL, &error_fatal);
}

/*
 * plan AI2 SP804 (qdev "sp804"): both clocks 48 MHz [I]; the sysbus IRQ merges both timers. Plan AP: each timer's own
 * interrupt is the named GPIO output "timer-irq" (the sp804_timer_irq patch, series 0023).
 */
static DeviceState *cp_adam_sp804(MemoryRegion *space, uint32_t base)
{
    DeviceState *dev = qdev_new("sp804");

    qdev_prop_set_uint32(dev, "freq0", CP_ADAM_TIM_HZ);
    qdev_prop_set_uint32(dev, "freq1", CP_ADAM_TIM_HZ);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    memory_region_add_subregion(space, base, sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 0));
    return dev;
}

/*
 * plan AO PL330 (QEMU hw/dma/pl330.c) at 0x01007000 and 0x03004000 [O identity: the app driver fn 0xFE3E47C, "DMA330"
 * tk_dma330_*], instantiated as cp_create_dma330 does, with the Adam space as the DMA master (a stray address hits
 * the fail-closed catch-all). The boot path only issues DMAKILL through DBGINST0/1 and DBGCMD (fn 0xFE3FA08,
 * 0xFE3F9B0) [O]; the whole device is modelled for the later transfers (SPIM, DMACPY, NPU buffer moves). The app only
 * reads CR0..CR4/CRD (events bits 21:17, requests 16:12, channels 6:4), so there is nothing to decode: the
 * configuration is the cp-dma330 one [A]: 8 channels, 32 peripheral requests, 8 events, 64-bit data, PNS/INS
 * non-secure, manager non-secure at reset.
 * IRQs [A]: events 0 and 1 -> INTIDs intid0 and intid0 + 1, abort -> intid0 + 2 (91/92/93 and 142/143/144 [O INTIDs
 * 0x5B..0x5D and 0x8E..0x90 enabled in fn 0xFE3E47C]; 0x5D and 0x90 are the aborts [I], the rest of the split is [U]).
 * Events 2..7 and the peripheral request lines stay unwired [U].
 */
static void cp_adam_pl330(MemoryRegion *space, DeviceState *gic, hwaddr base, unsigned intid0)
{
    DeviceState *dev = qdev_new("pl330");
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    qdev_prop_set_uint32(dev, "num_chnls", 8);
    qdev_prop_set_uint8(dev, "num_periph_req", 32);
    qdev_prop_set_uint8(dev, "num_events", 8);
    qdev_prop_set_uint8(dev, "data_width", 64);
    qdev_prop_set_uint32(dev, "PNS", 0xFFFFFFFF);
    qdev_prop_set_uint32(dev, "INS", 0xFFFFFFFF);
    qdev_prop_set_uint8(dev, "mgr_ns_at_rst", 1);
    object_property_set_link(OBJECT(dev), "memory", OBJECT(space), &error_abort);
    sysbus_realize_and_unref(sbd, &error_fatal);
    memory_region_add_subregion(space, base, sysbus_mmio_get_region(sbd, 0));
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(gic, intid0 + 2 - 32));
    sysbus_connect_irq(sbd, 1, qdev_get_gpio_in(gic, intid0 - 32));
    sysbus_connect_irq(sbd, 2, qdev_get_gpio_in(gic, intid0 + 1 - 32));
}

/*
 * plan AO PL022 SSP (QEMU hw/ssi/pl022.c) at 0x01009000 and 0x0100A000 [I identity from the access pattern: DR +0x08,
 * SR +0x0C polled, RIS +0x18, ICR +0x20; "SPIM", fn 0xFE3CEA4, fn 0xFE3D68C..]. No slave is attached: the slaves and
 * the CS GPIO wiring are [U], and the boot path only writes [O]. QEMU's single IRQ -> intid [A]: INTID 65 for the first
 * and 71 for the second device (the census range 65..76, six per device); 66..70 and 72..76 stay unwired [U].
 */
static void cp_adam_pl022(MemoryRegion *space, DeviceState *gic, hwaddr base, unsigned intid)
{
    DeviceState *dev = qdev_new("pl022");
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    sysbus_realize_and_unref(sbd, &error_fatal);
    memory_region_add_subregion(space, base, sysbus_mmio_get_region(sbd, 0));
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(gic, intid - 32));
}

/*
 * plan AI2 (adam=on): the Adam devices and the CP 0xF8 RAM, after the Adam cores exist. The GIC has
 * num-cpu 2 and 192 INTIDs (QEMU arm_gic, revision 2); its IRQ/FIQ and the generic-timer PPIs of
 * each core are wired as the CP's (cp_adam_cpus_create order, PPI base as in the CP's wiring).
 * The copy engine uses cp_adam_as, the Adam space itself.
 */
static void cp_adam_devices_create(MemoryRegion *space, MemoryRegion *sysmem)
{
    DeviceState *gic = qdev_new(TYPE_ARM_GIC);
    SysBusDevice *gicbus = SYS_BUS_DEVICE(gic);
    DeviceState *uart;
    MemoryRegion *mr, *ddr, *f8;
    A6700SnapBlob *b;

    qdev_prop_set_uint32(gic, "revision", 2);
    qdev_prop_set_uint32(gic, "num-cpu", CP_ADAM_NCPU);
    qdev_prop_set_uint32(gic, "num-irq", CP_ADAM_NIRQ);
    qdev_prop_set_bit(gic, "has-security-extensions", false);
    /*
     * The Adam cores come after the 4 CP cores in QEMU's cpu_index order. arm_gic picks the banked CPU interface by
     * cpu_index - first-cpu-index. Without this property Adam CPU0's GICC_PMR/CTLR and its banked distributor words
     * (loader +0x0EA8..+0x1004) went to interface 4, so the loader's 1 ms tick never reached CPU0. Its `wfi` loop
     * waiting for boot 2 (+0x5F14) then never woke (run ao-acc3).
     */
    qdev_prop_set_uint32(gic, "first-cpu-index", CPU(cp_adam_cpu_all[0])->cpu_index);
    /*
     * plan AQ: the app's tick init (0xFE45F10..0xFE45F8C) sets INTID 27's Active bit through GICD_ISACTIVER, clears its
     * pending state, enables it and then writes GICC_EOIR = 27 with nothing in service [O]. A GIC-400 with EOImode 0
     * deactivates the ID on that write [I], so the tick runs; QEMU ignored the write and the tick (handler 0xFE65C48)
     * never ran (patch 0024 a6700-patch-gic_eoir_idle). Only this GIC; the CP and AP GICs keep QEMU's behaviour.
     */
    qdev_prop_set_bit(gic, "a6700-eoir-idle-deactivates", true);
    sysbus_realize_and_unref(gicbus, &error_fatal);
    cp_adam_gic_dev = gic;   /* plan AX: the port 3 pin interrupts, INTID 0x20 + pin */
    memory_region_add_subregion(space, CP_ADAM_GICD, sysbus_mmio_get_region(gicbus, 0));
    memory_region_add_subregion(space, CP_ADAM_GICC, sysbus_mmio_get_region(gicbus, 1));
    for (unsigned i = 0; i < CP_ADAM_NCPU; i++) {
        DeviceState *cpudev = DEVICE(cp_adam_cpu_all[i]);
        int ppibase = (CP_ADAM_NIRQ - GIC_INTERNAL) + i * GIC_INTERNAL + GIC_NR_SGIS;

        sysbus_connect_irq(gicbus, i, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(gicbus, i + CP_ADAM_NCPU, qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
        qdev_connect_gpio_out(cpudev, GTIMER_PHYS, qdev_get_gpio_in(gic, ppibase + 14));
        qdev_connect_gpio_out(cpudev, GTIMER_VIRT, qdev_get_gpio_in(gic, ppibase + 11));
        qdev_connect_gpio_out(cpudev, GTIMER_HYP, qdev_get_gpio_in(gic, ppibase + 10));
        qdev_connect_gpio_out(cpudev, GTIMER_SEC, qdev_get_gpio_in(gic, ppibase + 13));
    }

    /*
     * [O] SP804 #0 error delay (+0x20 timer 1 = INTID 52 is the VIP driver's 1-unit delay, plan AP), #1 the 1 ms tick
     * (timer 0 = INTID 53), #2 timebase, #3 (plan AP, only the NPU driver). Each timer has its own interrupt:
     * timer t of module m -> INTID 51 + 2m + t [O table 0xFE7AD04]; the combined IRQ of a module stays unwired.
     */
    for (unsigned m = 0; m < CP_ADAM_NTIM; m++) {
        DeviceState *tim = cp_adam_sp804(space, CP_ADAM_TIM_BASE + m * 0x1000);

        for (unsigned t = 0; t < 2; t++) {
            qdev_connect_gpio_out_named(tim, "timer-irq", t,
                                        qdev_get_gpio_in(gic, CP_ADAM_TIM_INTID + 2 * m + t - 32));
        }
    }

    /* [O] PL011 at 0x0100D000, output to the log (cp_adam_uart_chardev) */
    uart = qdev_new("pl011");
    qdev_prop_set_chr(uart, "chardev", cp_adam_uart_chardev());
    sysbus_realize_and_unref(SYS_BUS_DEVICE(uart), &error_fatal);
    memory_region_add_subregion(space, CP_ADAM_UART_BASE,
                                sysbus_mmio_get_region(SYS_BUS_DEVICE(uart), 0));

    address_space_init(&cp_adam_as, space, "adam");
    mr = g_new0(MemoryRegion, 1);
    memory_region_init_io(mr, NULL, &cp_adam_dma_ops, NULL, "adam.dma", 0x1000);
    memory_region_add_subregion(space, CP_ADAM_DMA_BASE, mr);

    /* plan AO: the app's DMA controllers and SSP controllers (cp_adam_pl330, cp_adam_pl022) */
    cp_adam_pl330(space, gic, CP_ADAM_PL330A, 91);
    cp_adam_pl330(space, gic, CP_ADAM_PL330B, 142);
    if (cp_aspi) {
        a6700_aspi_create_adam(space, gic, cp_adam_dev.dma, &cp_adam_as);
    } else {
        cp_adam_pl022(space, gic, CP_ADAM_SSP0, 65);
    }
    cp_adam_pl022(space, gic, CP_ADAM_SSP1, 71);

    for (unsigned i = 0; i < CP_ADAM_NSTORE; i++) {
        CpAdamPage *p = &cp_adam_pages[i];

        p->buf = g_malloc0(p->size);
        mr = g_new0(MemoryRegion, 1);
        memory_region_init_io(mr, NULL, &cp_adam_page_ops, p, p->name, p->size);
        memory_region_add_subregion(space, p->base, mr);
    }

    cp_adam_phy = g_malloc0(CP_ADAM_PHY_SIZE);
    mr = g_new0(MemoryRegion, 1);
    memory_region_init_io(mr, NULL, &cp_adam_phy_ops, NULL, "adam.phy", CP_ADAM_PHY_SIZE);
    memory_region_add_subregion(space, CP_ADAM_PHY_BASE, mr);

    cp_adam_ddrc = g_malloc0(CP_ADAM_DDRC_SIZE);
    mr = g_new0(MemoryRegion, 1);
    memory_region_init_io(mr, NULL, &cp_adam_ddrc_ops, NULL, "adam.ddrc", CP_ADAM_DDRC_SIZE);
    memory_region_add_subregion(space, CP_ADAM_DDRC_BASE, mr);

    /* [I] DDR as RAM (a QEMU RAM block, saved with the machine); no DDR init is modelled */
    ddr = g_new0(MemoryRegion, 1);
    memory_region_init_ram(ddr, NULL, "adam.ddr", CP_ADAM_DDR_SIZE, &error_fatal);
    memory_region_add_subregion(space, CP_ADAM_DDR_BASE, ddr);
    cp_adam_ddr = memory_region_get_ram_ptr(ddr);   /* plan AO: the window's NB archive writes (cp_adam_real_win_write) */

    /* [I] CP RAM 0xF8000000..0xF8FFFFFF: the buffer object pages of the CP's log (census 6) */
    f8 = g_new0(MemoryRegion, 1);
    memory_region_init_ram(f8, NULL, "cp.adam-buffers", CP_ADAM_CPRAM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, CP_ADAM_CPRAM_BASE, f8);

    b = a6700_snap_register("cp-adam", 4, &cp_adam_dev, sizeof(cp_adam_dev));
    for (unsigned i = 0; i < CP_ADAM_NSTORE; i++) {
        a6700_snap_buf(b, cp_adam_pages[i].buf, cp_adam_pages[i].size);
    }
    a6700_snap_buf(b, cp_adam_ddrc, CP_ADAM_DDRC_SIZE);
    a6700_snap_buf(b, cp_adam_phy, CP_ADAM_PHY_SIZE);
    error_printf("sony-a6700-cp: adam devices (plan AI2): GIC 0x%x/0x%x 192 INTIDs, SP804 x4 48 MHz, "
                 "PL011 0x%x (log), copy engine 0x%x, %u storage pages, PHY 8 MiB, DDRC 32 KiB, "
                 "DDR 256 MiB, CP RAM 0xF8000000 16 MiB\n", CP_ADAM_GICD, CP_ADAM_GICC,
                 CP_ADAM_UART_BASE, CP_ADAM_DMA_BASE, CP_ADAM_NSTORE);
    error_printf("sony-a6700-cp: adam app devices (plan AO): PL330 0x%x INTIDs 91/92 abort 93 and 0x%x 142/143 "
                 "abort 144 [A], PL022 0x%x INTID 65 and 0x%x INTID 71 [A] (no slave), GPIO ports "
                 "0x01005100..0x01005600 set/clear/loopback [I] (port 3 pin 5 reads the CP wire, pin interrupts plan AX), 0x01019000 storage [I]; "
                 "fail-closed: NPU front-end 0x03002000/0x03003000, 0x03100000\n",
                 CP_ADAM_PL330A, CP_ADAM_PL330B, CP_ADAM_SSP0, CP_ADAM_SSP1);
    error_printf("sony-a6700-cp: adam app devices (plan AP): SP804 x4 per-timer INTID 51 + 2m + t [O], NPU 0x03000000 "
                 "(INTID 94 not raised), JNP 0x0300C000 (140), AIF 0x0300D000 (141), key block 0x01018000 storage, "
                 "DDRC 0x03207680 bit 31 reads 0\n");
}

/*
 * plan AI adam=on: the Adam address space (SRAM buffer, register page, fail-closed catch-all), the
 * cluster above, the P8.4/P9.7 wiring of adam-stub (shared functions cp_adam_boot_req and
 * cp_adam_rdy_cb), and the CP window 0xD4000000..0xDBFFFFFF over the log-only memcfg4 device.
 * The catch-all stops on every device the model has not decoded (see cp_adam_unmapped).
 */
static void cp_adam_real_create(MemoryRegion *sysmem, DeviceState *gpio)
{
    MemoryRegion *space = g_new0(MemoryRegion, 1);
    MemoryRegion *catchall = g_new0(MemoryRegion, 1);
    MemoryRegion *sram = g_new0(MemoryRegion, 1);
    MemoryRegion *regs = g_new0(MemoryRegion, 1);
    MemoryRegion *win = g_new0(MemoryRegion, 1);
    A6700SnapBlob *b;

    memset(&cp_adam, 0, sizeof(cp_adam));
    memset(cp_adam_regpage, 0, sizeof(cp_adam_regpage));
    cp_adam_status_seen = false;
    cp_adam_real = true;
    cp_adam_rdy_ns = CP_ADAM_RDY_NS;
    cp_adam_fe = g_malloc0(CP_ADAM_FE_SIZE);
    cp_adam_rdy_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_adam_rdy_cb, NULL);
    cp_adam_p97 = qdev_get_gpio_in(gpio, 9 * 32 + 7);
    qdev_connect_gpio_out_named(gpio, "out", 8 * 32 + 4,
                                qemu_allocate_irq(cp_adam_boot_req, NULL, 0));
    /*
     * plan AX wires [O: CP pin setup 0x62B3BE, pulse 0x155FF8, Adam IRQ roles]: CP P0.6 (step 0x06 kick) -> Adam
     * port 3 pin 5 [I, high: IRQ5 / INTID 0x25 is the only intake that reads the OSPI mailbox; pin 4 is the SPI
     * memory service, whose getter 0xFE20210 only reads a frame]; Adam pin 7 -> CP input line 544
     * (port 0x11 pin 0, GIC INTID 0x120 through the GPIOINT stage). P8.5, P8.6, P9.11 and pin 4 stay unwired [U].
     */
    cp_adam_pin7_irq = qdev_get_gpio_in(gpio, 17 * 32 + 0);
    qdev_connect_gpio_out_named(gpio, "out", 0 * 32 + 6, qemu_allocate_irq(cp_adam_hif_pin, NULL, 5));
    if (cp_aspi) {
        cp_adam_hif_wired |= 1u << 4;
        cp_adam_pin6_irq = qdev_get_gpio_in(gpio, 17 * 32 + 4);
        cp_adam_pin6_level = true;              /* its reset level, CP_ASPI_READY_IDLE */
        qdev_connect_gpio_out_named(gpio, "out", 0 * 32 + 7, qemu_allocate_irq(cp_adam_hif_pin, NULL, 4));
    }

    memory_region_init(space, NULL, "adam-sysmem", 4 * GiB);
    memory_region_init_io(catchall, NULL, &cp_adam_unmapped_ops, NULL, "adam.unmapped",
                          4 * GiB);
    memory_region_add_subregion_overlap(space, 0, catchall, -1000);
    memory_region_init_ram_ptr(sram, NULL, "adam.sram", CP_ADAM_FE_SIZE, cp_adam_fe);
    memory_region_add_subregion(space, CP_ADAM_FE_BASE, sram);
    memory_region_init_io(regs, NULL, &cp_adam_rp_ops, NULL, "adam.regpage", CP_ADAM_REG_SIZE);
    memory_region_add_subregion(space, CP_ADAM_REG_BASE, regs);
    cp_adam_cpus_create(space);
    cp_adam_devices_create(space, sysmem);

    memory_region_init_io(win, NULL, &cp_adam_real_win_ops, NULL, "cp-adam-window",
                          CP_ADAM_WIN_SIZE);
    memory_region_add_subregion_overlap(sysmem, CP_ADAM_WIN_BASE, win, 1);
    qemu_register_reset(cp_adam_real_reset, NULL);
    b = a6700_snap_register("cp-adam", 0, &cp_adam, sizeof(cp_adam));
    a6700_snap_buf(b, cp_adam_fe, CP_ADAM_FE_SIZE);
    a6700_snap_timer(b, cp_adam_rdy_timer);
    a6700_snap_register("cp-adam", 1, cp_adam_regpage, sizeof(cp_adam_regpage));
    a6700_snap_register("cp-adam", 2, &cp_adam_status_seen, sizeof(cp_adam_status_seen));
    error_printf("sony-a6700-cp: adam=on (plan AI): 2 x cortex-a7 (cluster 1, held until the boot "
                 "request), SRAM 0x%x..0x%x [I], P8.4 -> P9.7 after %u ns [A], P9.4 = 1 [A], "
                 "window 0xD4000000..0xDBFFFFFF over the Adam bridge\n", CP_ADAM_FE_BASE,
                 CP_ADAM_FE_BASE + CP_ADAM_FE_SIZE - 1, cp_adam_rdy_ns);
}

/*
 * [A] A second view of an existing CpRegs storage (E9272 [I], E9277 §5). A
 * MemoryRegion has exactly one container, so one storage at two addresses is
 * expressed as a QEMU alias region with offset 0 that forwards every access
 * to the one storage's ops and array: no second register file is created, and
 * a write through either view reads back through the other. Used only for the
 * AIF/AIC pairs that both cp-tdlaif-ports and cp-camtdl-ports cover, and only
 * then (one pair = one storage at the AIF base, one alias at the AIC base).
 */
static void cp_alias_regs(MemoryRegion *sysmem, const char *name, hwaddr base,
                          MemoryRegion *orig, hwaddr size)
{
    MemoryRegion *alias = g_new0(MemoryRegion, 1);

    memory_region_init_alias(alias, NULL, name, orig, 0, size);
    memory_region_add_subregion_overlap(sysmem, base, alias, 1);
}

/*
 * [A] cp-zpd-window's one page (CP_ZPD_BASE above): plain stored words like
 * CpRegs, except the +0x904 status/ack word, which reads 0 and discards
 * writes (logged once, no storage). E9260 §4.2/§7: the only accessor
 * 0x772690 reads the word, writes it back and dispatches it, so a stored
 * write would be read back and re-dispatched on every poll. A discarded write
 * leaves the storage untouched, so a read-back can never re-arm that ack.
 */

/*
 * The ZPD pre-read events of one frame, part of cp-camcore-events (the still capture waits for the start:
 * flag 0x33 bit 0x20000, RawCallbackCamCoreStart_ReadZpdPre).
 *   [O] ZpdPreInterruption (vtable 0xD34704): subscribe 0x2666A8 writes its bit to +0x904 (clear) and ORs it
 *       into +0x908 (enable); ISR 0x772690 (interrupt table: INTID 0xA2) reads +0x904 and writes it back.
 *   [O] the ZPD controller subscribes bit 0 -> 0x262094 (calls the start callback) and bit 4 -> 0x2621B4
 *       (calls the end callback).  Each job arms write port +0x280 (86 lines of 0x1870 bytes).
 *   [I] bit 0 = the frame the armed job reads begins, bit 4 = it ended; level = status AND enable.  [A] the
 *       frame is a sensor frame of cp-camcore-events, start and end at its CLV start and end.  [U] the data
 *       format: nothing is written and no distance is measured.
 */
#define CP_ZPD_STAT         CP_ZPD_ACK_OFF
#define CP_ZPD_ENABLE       0x908
#define CP_ZPD_PRE_PORT     0x280
#define CP_ZPD_PRE_START    BIT(0)
#define CP_ZPD_PRE_END      BIT(4)

static void cp_zpd_lines(CpZpdPage *s)
{
    qemu_set_irq(s->irq, (s->r[CP_ZPD_STAT >> 2] & s->r[CP_ZPD_ENABLE >> 2]) != 0);
}

static void cp_zpd_frame(bool end)
{
    CpZpdPage *s = cp_zpd;

    if (!s || !s->irq) {
        return;
    }
    if (!end && (s->r[CP_ZPD_PRE_PORT >> 2] & 1)) {
        s->pre_running = true;
        s->r[CP_ZPD_STAT >> 2] |= CP_ZPD_PRE_START;
    } else if (end && s->pre_running) {
        s->pre_running = false;
        s->r[CP_ZPD_PRE_PORT >> 2] &= ~1u;
        s->r[CP_ZPD_STAT >> 2] |= CP_ZPD_PRE_END;
    }
    cp_zpd_lines(s);
}

static uint64_t cp_zpd_read(void *opaque, hwaddr off, unsigned size)
{
    CpZpdPage *s = opaque;
    uint32_t v = (off & ~3ULL) == CP_ZPD_ACK_OFF && !s->irq ? 0 : s->r[off >> 2];

    return (v >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
}

static void cp_zpd_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    CpZpdPage *s = opaque;
    hwaddr word = off & ~3ULL;
    uint32_t v = (uint32_t)val;

    if (word == CP_ZPD_STAT && s->irq) {
        s->r[word >> 2] &= ~v;          /* write 1 to clear */
        cp_zpd_lines(s);
        return;
    }
    if (word == CP_ZPD_ACK_OFF) {
        if (!s->ack_write_logged) {
            s->ack_write_logged = true;
            fprintf(stderr, "a6700-cp: zpd +0x904 write val=0x%08x discarded "
                    "(status/ack word reads 0, no storage)\n", v);
            fflush(stderr);
        }
        return;
    }
    if (size != 4) {
        unsigned shift = (off & 3) * 8;
        uint32_t mask = MAKE_64BIT_MASK(0, size * 8) << shift;

        v = (s->r[word >> 2] & ~mask) | (((uint32_t)val << shift) & mask);
    }
    if (cp_cev && (word == 0x200 || word == 0xC10)) {
        v &= ~1u;                       /* ZpdAif / ZpdPre load request, see cp_cev_load */
    }
    s->r[word >> 2] = v;
    if (word == CP_ZPD_ENABLE && s->irq) {
        cp_zpd_lines(s);
    }
}

static const MemoryRegionOps cp_zpd_ops = {
    .read = cp_zpd_read,
    .write = cp_zpd_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/*
 * cp-sgc-irq: the SGC frame interrupt of the CamCore group (still capture waits for it), and the still frame it
 * paces.
 *
 * [O] Driver: subscribe (0x266262..) clears its bits in status +0x48 (group A) / +0x4C (group B) and
 * ORs them into enable +0x50 / +0x54; the handler 0x7726A4 reads each status word and writes it back.
 * [O] Real CP RAM: handler 0x7726A5 sits in the interrupt table with INTID 48 [I: table layout]; the
 * SGC1 sequencer 0x7745D6 subscribes group A bit 0. 0x266AC4 starts SGC1 by writing +0x100C = 0x1000x.
 * [I] +0x100C bit 16 starts the SGC1 V generator; it runs while +0x1000 bit 0 (set by Sgc1 slot 2, 0x77474E) is
 * set: group A bit 0 at each frame start, group B bit 0 at the end of that frame's readout.  A frame of the live view (cp-camcore-events, camera V) anchors the
 * generator: A with its V, B 3/4 period later (as its CLV end, [A]).  Without one the generator runs on its own
 * [A] (period one 59.94 Hz frame [A]).
 *
 * The still frame (needs cp-camcore-events): [A] the sensor's still trigger is the next A at which a raw port is
 * armed: the firmware started W0 of CamCore0 (ch30, 0xF3411380) or CamCore1 (ch31, 0xF3511380), enabled its L0
 * PIG events (+0x70) and the sensor link is up.  It raises that L0's start event (bit 26, INTID 0x32/0x33), reads
 * out for lines / V total of the period ([I] V total = SGC1 +0x1020[13:0]), then writes the raw frame, raises the
 * end event (bit 27), ends the ports (W1, on chip to focus detection, too) and only then the generator's group B.
 * [O] The port words: line 0xC40, gap 0xC40, 4168 lines, space 1, start 0 and 0xC40: two halves of one 6272-byte
 * picture.  [O] the camera's raw files hold it as one 8 bit per pixel compressed strip of that size; [I] the port
 * data is that strip's format (a6700-arw2.h).  The picture is the sensor scene (test pattern).
 */
#define CP_SGC_INTID      48
#define CP_SGC_STATUS     0xF3480048ULL      /* +0x48 A, +0x4C B, +0x50 enable A, +0x54 enable B */
#define CP_SGC_RUN        0xF348100CULL
/*
 * [O] +0x1010 bit 0 is set before the run write +0x100C; a start with +0x100C bit 0 clear first requires it to read 0
 * ("SGC1 start failed" else, 0x266CE0).  [I] the hardware clears it when it takes the start: at once without
 * +0x100C bit 0, else at the next frame start.
 * [O] The stop (Sgc1::Deactivate 0x2668D0) sets both compares to none, writes 0x10000 to +0x100C (run bit still set,
 * no external V), then latches the line (+0x1014).  It waits until the line is 5 .. V total - 3 (or, with no line,
 * until +0x1010 bit 0 reads 0), clears +0x1000 and polls +0x1010 bit 16 without sleeping (0x266A34, slot 6).  It does
 * not clear the +0x100C run bit, and it does not touch the group at +0x000.
 * [I] bit 16 is "generator running"; after +0x1000 is cleared the current frame is completed and no new one starts
 * (the line window keeps the write away from a frame boundary).
 */
#define CP_SGC_ENABLE     0xF3481000ULL
#define CP_SGC_START      0xF3481010ULL
#define CP_SGC_BUSY_BIT   BIT(16)
#define CP_SGC_VTOTAL     0xF3481020ULL
/*
 * [O] the exposure request programs up to two general interrupts of SGC1 at a line of the frame (+0x1054 / +0x1050,
 * line in the low half, 0x3FFE3FFE = none; 0x774AC6, "Trans end" = readout transferred).  Their callbacks run from
 * XSYNC_CAM0_BLANK (INTID 0xBC, handler 0x772716, no status register: a pulse).  [I] the compare raises it.
 */
#define CP_SGC_COMPARE    0xF3481050ULL
#define CP_SGC_NO_COMPARE 0x3FFE3FFEu
#define CP_SGC_BLANK_INTID 0xBC
#define CP_SGC_RUN_BIT    BIT(16)
#define CP_SGC_PERIOD_NS  (1001 * NANOSECONDS_PER_SECOND / 60000)

typedef struct CpSgc {
    MemoryRegion status_mr, run_mr;
    QEMUTimer *timer;
    qemu_irq irq;
    uint32_t status[2], enable[2], run;
    uint32_t phase;             /* 0: next event is the period start, 1: the readout end */
} CpSgc;

/* file scope: the snapshot blob layout stays */
static CpSgc *cp_sgc;
static int64_t cp_sgc_readout_ns;
static qemu_irq cp_sgc_blank_irq;
static QEMUTimer *cp_sgc_blank_timer[2];

static void cp_sgc_blank(void *opaque)
{
    qemu_irq_pulse(cp_sgc_blank_irq);
}
static unsigned cp_still_busy;          /* bit per CamCore with a frame in readout */
static uint16_t cp_still_code[16384];

static const hwaddr cp_still_w0[2] = { 0xF3411380ULL, 0xF3511380ULL };     /* raw writers ch30, ch31 */
static const hwaddr cp_still_w1[2] = { 0xF3411400ULL, 0xF3511400ULL };     /* ch32, ch33, on chip */

static uint32_t *cp_still_port(hwaddr addr)
{
    CpRegs *r = cp_cev_at(addr);

    return r ? &r->r[(addr - r->base) >> 2] : NULL;
}

/* One raw write port's part of the frame; NULL when written, else why not. */
static const char *cp_still_write(const uint32_t *regs, const uint32_t *left, unsigned frame)
{
    g_autofree uint16_t *pix = NULL;
    g_autofree uint8_t *out = NULL;
    uint32_t width, x0, last_sy[2] = { UINT32_MAX, UINT32_MAX };
    CpAicPort p, l;

    cp_aic_port_get(regs, &p);
    cp_aic_port_get(left, &l);
    if (((p.hi >> 8) & 3) != 1 || p.gap < 0 || p.gap > 0x4000 || !p.lb || p.lb > 0x4000 ||
        p.lb % A6700_ARW2_SPAN || p.lines > 0x2000) {
        return "raw port geometry is not the decoded one";
    }
    width = p.lb + p.gap;
    /*
     * The strip's column: its address relative to the left strip's (port 0 is the left strip [O er-11]), which is the
     * frame buffer's start.  The buffer itself need not be a multiple of the pitch: the second of two quick shots gets
     * one at 0xd80000 [O er-7].
     */
    uint64_t pa = p.lo + ((uint64_t)(p.hi & 0xFF) << 24), la = l.lo + ((uint64_t)(l.hi & 0xFF) << 24);

    if (pa < la) {
        return "strip lies left of port 0's strip";
    }
    x0 = (pa - la) % width;
    if (x0 + p.lb > width || x0 % A6700_ARW2_SPAN) {
        return "strip does not fit its line pitch";
    }
    for (uint32_t y = 0; y < p.lines; y++) {
        int64_t pa = cp_aic_line_pa(&p, y);

        if (pa < 0 || !cp_aic_is_ram(pa, p.lb, true)) {
            return "address is not backed by memory";
        }
    }
    if (!cp_still_code[16383]) {
        a6700_arw2_table(cp_still_code);
    }
    cp_scene_frame = frame;
    cp_scene_expose(address_space_ldl_le(&address_space_memory, CP_SGC_VTOTAL, MEMTXATTRS_UNSPECIFIED, NULL) &
                    0x3FFF, 0);
    pix = g_new(uint16_t, p.lb);
    out = g_malloc(2 * (size_t)p.lb);       /* the last encoded line of each Bayer row parity */
    for (uint32_t y = 0; y < p.lines; y++) {
        uint8_t *line = out + (y & 1) * (size_t)p.lb;
        uint32_t sy = (uint64_t)y * CP_SCENE_H / p.lines;

        if (sy != last_sy[y & 1]) {
            for (uint32_t x = 0; x < p.lb; x++) {
                pix[x] = cp_scene_still_raw(x0 + x, y, width, p.lines);
            }
            a6700_arw2_line(pix, p.lb, line, cp_still_code);
            last_sy[y & 1] = sy;
        }
        if (address_space_write(&address_space_memory, (hwaddr)cp_aic_line_pa(&p, y), MEMTXATTRS_UNSPECIFIED,
                                line, p.lb) != MEMTX_OK) {
            return "memory write failed";
        }
    }
    return NULL;
}

/* A frame start of the generator: take a still frame if a raw port is armed.  Returns its readout time, else 0. */
static void cp_still_fopd(bool end);

static int64_t cp_still_start(void)
{
    CpRegs *link = cp_cev_regs[CEV_LINK];
    unsigned armed = 0;
    uint32_t lines = 0, vtotal;

    if (!cp_cev || cp_still_busy || !link || !(link->r[0x6D0 >> 2] & 1) || !link->r[CP_CEV_LANE_SET >> 2]) {
        return 0;
    }
    for (unsigned n = 0; n < 2; n++) {
        CpRegs *l0 = cp_cev_regs[CP_CEV_L0_PAGE + n];
        uint32_t *w = cp_still_port(cp_still_w0[n]);

        if (l0 && w && (w[0] & 1) && (l0->r[CP_CEV_ENABLE >> 2] & CP_CEV_CLV_BITS)) {
            armed |= 1u << n;
            lines = (w[11] & 0xFFFF) + 1;
        }
    }
    if (!armed) {
        return 0;
    }
    cp_still_busy = armed;
    for (unsigned n = 0; n < 2; n++) {
        if (armed & (1u << n)) {
            cp_cev_set(cp_cev_regs[CP_CEV_L0_PAGE + n], CP_CEV_STAT, CP_CEV_ENABLE, BIT(26));
        }
    }
    if (armed & 1) {
        cp_zpd_frame(false);            /* the ZPD pre-read of CamCore0's frame */
        cp_still_fopd(false);
    }
    cp_cev_lines(cp_cev);
    vtotal = address_space_ldl_le(&address_space_memory, CP_SGC_VTOTAL, MEMTXATTRS_UNSPECIFIED, NULL) & 0x3FFF;
    error_printf("a6700-cp-still: frame start, CamCore mask %u, %u lines of V total %u\n", armed, lines, vtotal);
    return vtotal > lines ? CP_SGC_PERIOD_NS * lines / vtotal : CP_SGC_PERIOD_NS * 3 / 4;
}

/* The FOPD job's Cam0 PIG events of the still frame (unit 0); at its end the source ports are consumed. */
static void cp_still_fopd(bool end)
{
    uint32_t *r0 = cp_still_port(0xF3580200ULL), *r1 = cp_still_port(0xF3580280ULL);

    cp_cev_set(cp_cev_regs[CEV_PIG], CP_FOPD0_STAT, CP_FOPD0_ENABLE, end ? BIT(29) : BIT(28));
    if (end && r0 && r1) {
        r0[0] &= ~1u;
        r1[0] &= ~1u;
    }
}

static void cp_still_end(void)
{
    if (cp_still_busy & 1) {
        cp_zpd_frame(true);
    }
    if (cp_scene_file) {
        cp_scene_load();        /* the picture of this readout, for every strip of it */
    }
    for (unsigned n = 0; n < 2; n++) {
        uint32_t *w = cp_still_port(cp_still_w0[n]), *w1 = cp_still_port(cp_still_w1[n]);
        const char *why;

        if (!(cp_still_busy & (1u << n))) {
            continue;
        }
        if (!w || !(w[0] & 1)) {
            continue;                   /* stopped within the frame */
        }
        why = cp_still_write(w, n ? cp_still_port(cp_still_w0[0]) : w, cp_cev->frames);
        if (why) {
            error_printf("a6700-cp-still: port 0x%" HWADDR_PRIx " keeps GO: %s\n", cp_still_w0[n], why);
            continue;
        }
        w[0] &= ~1u;
        if (w1 && (w1[0] & CP_CEV_PORT_LINK)) {
            w1[0] &= ~1u;
        }
        error_printf("a6700-cp-still: raw frame written by port 0x%" HWADDR_PRIx ", address 0x%08x, %u bytes x "
                     "%u lines\n", cp_still_w0[n], w[8], w[9], (w[11] & 0xFFFF) + 1);
        cp_cev_set(cp_cev_regs[CP_CEV_L0_PAGE + n], CP_CEV_STAT, CP_CEV_ENABLE, BIT(27));
    }
    if (cp_still_busy & 1) {
        cp_still_fopd(true);
        cp_prc_frame_end();
    }
    cp_still_busy = 0;
    cp_cev_lines(cp_cev);
}

/*
 * The CDET job of a still development (part of cp-camcore-events), split over two CamCore devices (0xF3820000,
 * 0xF3920000).  [O] its end is an IIF event in SGC status A (+0x48, INTID 48): handler table entries with mask
 * device bit (30 or 29) | bit 26 or 27 | bit 22 (lane 2) call the CdetController, bit 26 the start callback, bit 27
 * the end callback; the capture waits for both.  [O] the start writes are followed by +0x0A4 := 1 of each device
 * (written by no other job seen).  [I] that write starts the job; [I] bit 30 is device 0xF3820000.  [A] the events
 * come 1 ms and 5 ms later and need no enable in +0x50; no result is written (nothing detected).
 */
#define CP_CDET_GO          0x0A4
#define CP_CDET_EVENTS      (BIT(30) | BIT(29) | BIT(27) | BIT(26) | BIT(22))
static const hwaddr cp_cdet_dev[2] = { 0xF3820000ULL, 0xF3920000ULL };
static const hwaddr cp_cdet_port[2][7] = {      /* [O] the ports the job of each device starts */
    { 0xF382E200ULL, 0xF382E280ULL, 0xF382E300ULL, 0xF382E380ULL, 0xF3822200ULL, 0xF3822400ULL, 0xF3832200ULL },
    { 0xF3922200ULL, 0xF3922400ULL, 0xF3932200ULL },
};
static QEMUTimer *cp_cdet_timer[2];
static uint8_t cp_cdet_ending[2];

static void cp_sgc_update(CpSgc *m)
{
    qemu_set_irq(m->irq, ((m->status[0] & (m->enable[0] | CP_CDET_EVENTS)) | (m->status[1] & m->enable[1])) != 0);
}

static void cp_cdet_event(void *opaque)
{
    unsigned n = (uintptr_t)opaque;
    bool end = cp_cdet_ending[n];

    /* [I] the job's transfers are over: its ports drop GO (the next job's channel start refuses otherwise) */
    for (unsigned i = 0; end && i < ARRAY_SIZE(cp_cdet_port[n]) && cp_cdet_port[n][i]; i++) {
        uint32_t v = address_space_ldl_le(&address_space_memory, cp_cdet_port[n][i], MEMTXATTRS_UNSPECIFIED, NULL);

        address_space_stl_le(&address_space_memory, cp_cdet_port[n][i], v & ~1u, MEMTXATTRS_UNSPECIFIED, NULL);
    }
    cp_sgc->status[0] |= BIT(30 - n) | BIT(22) | (end ? BIT(27) : BIT(26));
    cp_sgc_update(cp_sgc);
    if (!end) {
        cp_cdet_ending[n] = 1;
        timer_mod(cp_cdet_timer[n], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 4 * SCALE_MS);
    }
}

static bool cp_cdet_write(CpRegs *s, hwaddr word, uint32_t v)
{
    for (unsigned n = 0; n < 2; n++) {
        if (cp_cdet_timer[n] && s->base + word == cp_cdet_dev[n] + CP_CDET_GO && (v & 1)) {
            cp_cdet_ending[n] = 0;
            timer_mod(cp_cdet_timer[n], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SCALE_MS);
        }
    }
    return false;
}

/* Hardware-owned bits of +0x1010: 0 start request (cleared when taken), 16 running. */
static void cp_sgc_start_bits(uint32_t clear, uint32_t set)
{
    uint32_t v = address_space_ldl_le(&address_space_memory, CP_SGC_START, MEMTXATTRS_UNSPECIFIED, NULL);

    if (((v & ~clear) | set) != v) {
        address_space_stl_le(&address_space_memory, CP_SGC_START, (v & ~clear) | set, MEMTXATTRS_UNSPECIFIED, NULL);
    }
}

/* The frame boundary after +0x1000 was cleared. */
static void cp_sgc_stop(CpSgc *m)
{
    static unsigned seen;

    timer_del(m->timer);
    for (unsigned n = 0; n < 2; n++) {
        timer_del(cp_sgc_blank_timer[n]);
    }
    cp_sgc_start_bits(CP_SGC_BUSY_BIT, 0);
    if (seen++ < 4) {
        error_printf("a6700-cp-sgc: SGC1 stopped at %" PRId64 " ns\n", qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    }
}

/* Group A at a frame start; the timer then ends the readout (group B). */
static void cp_sgc_frame_start(CpSgc *m, int64_t now)
{
    int64_t still;

    if (!(address_space_ldl_le(&address_space_memory, CP_SGC_ENABLE, MEMTXATTRS_UNSPECIFIED, NULL) & 1)) {
        cp_sgc_stop(m);
        return;
    }
    cp_sgc_start_bits(1, CP_SGC_BUSY_BIT);
    m->status[0] |= 1;
    cp_sgc_update(m);
    for (unsigned n = 0; n < 2; n++) {
        uint32_t at = address_space_ldl_le(&address_space_memory, CP_SGC_COMPARE + 4 * n, MEMTXATTRS_UNSPECIFIED,
                                           NULL);
        uint32_t total = address_space_ldl_le(&address_space_memory, CP_SGC_VTOTAL, MEMTXATTRS_UNSPECIFIED,
                                              NULL) & 0x3FFF;

        if (at && at != CP_SGC_NO_COMPARE && (at & 0xFFFF) < total) {
            timer_mod(cp_sgc_blank_timer[n], now + CP_SGC_PERIOD_NS * (at & 0xFFFF) / total);
        }
    }
    still = cp_still_start();
    cp_sgc_readout_ns = still ? still : CP_SGC_PERIOD_NS * 3 / 4;
    m->phase = 1;
    timer_mod(m->timer, now + cp_sgc_readout_ns);
}

/* A live view frame started (cp_cev_vsync): it is the generator's frame, unless a still is in readout. */
static void cp_sgc_vsync(int64_t now)
{
    if (cp_sgc && timer_pending(cp_sgc->timer) && !cp_still_busy) {
        cp_sgc_frame_start(cp_sgc, now);
    }
}

static void cp_sgc_tick(void *opaque)
{
    CpSgc *m = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (m->phase) {
        if (cp_still_busy) {
            cp_still_end();
        }
        m->status[1] |= 1;
        cp_sgc_update(m);
        m->phase = 0;
        timer_mod(m->timer, now + MAX(CP_SGC_PERIOD_NS - cp_sgc_readout_ns, CP_SGC_PERIOD_NS / 64));
    } else if (cp_cev && cp_cev_streaming()) {
        timer_mod(m->timer, now + CP_SGC_PERIOD_NS);    /* the next camera V starts the frame */
    } else {
        cp_sgc_frame_start(m, now);
    }
}

static uint64_t cp_sgc_status_read(void *opaque, hwaddr off, unsigned size)
{
    CpSgc *m = opaque;

    return off < 8 ? m->status[off / 4] : m->enable[off / 4 - 2];
}

static void cp_sgc_status_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    CpSgc *m = opaque;

    if (off < 8) {
        m->status[off / 4] &= ~(uint32_t)v;          /* write one to clear */
    } else {
        m->enable[off / 4 - 2] = v;
    }
    cp_sgc_update(m);
}

static uint64_t cp_sgc_run_read(void *opaque, hwaddr off, unsigned size)
{
    return ((CpSgc *)opaque)->run;
}

static void cp_sgc_run_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    CpSgc *m = opaque;

    m->run = v;
    if (!(v & 1)) {
        cp_sgc_start_bits(1, 0);        /* no external V to wait for */
    }
    if ((v & CP_SGC_RUN_BIT) && !timer_pending(m->timer)) {
        m->phase = 0;
        timer_mod(m->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CP_SGC_PERIOD_NS);
    }
}

static const MemoryRegionOps cp_sgc_status_ops = {
    .read = cp_sgc_status_read,
    .write = cp_sgc_status_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps cp_sgc_run_ops = {
    .read = cp_sgc_run_read,
    .write = cp_sgc_run_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* Over the plain cp-f348-window pages. */
static void cp_create_sgc(MemoryRegion *sysmem, DeviceState *gic)
{
    CpSgc *m = g_new0(CpSgc, 1);
    A6700SnapBlob *b;

    cp_sgc = m;
    m->irq = qdev_get_gpio_in(gic, CP_SGC_INTID - 32);
    cp_sgc_blank_irq = qdev_get_gpio_in(gic, CP_SGC_BLANK_INTID - 32);
    for (unsigned n = 0; n < 2; n++) {
        cp_sgc_blank_timer[n] = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_sgc_blank, NULL);
    }
    m->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_sgc_tick, m);
    for (unsigned n = 0; n < 2 && cp_camcore_events; n++) {
        cp_cdet_timer[n] = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_cdet_event, (void *)(uintptr_t)n);
    }
    memory_region_init_io(&m->status_mr, NULL, &cp_sgc_status_ops, m, "cp-sgc-status", 16);
    memory_region_add_subregion_overlap(sysmem, CP_SGC_STATUS, &m->status_mr, 1);
    memory_region_init_io(&m->run_mr, NULL, &cp_sgc_run_ops, m, "cp-sgc-run", 4);
    memory_region_add_subregion_overlap(sysmem, CP_SGC_RUN, &m->run_mr, 1);

    b = a6700_snap_register("cp-sgc", 0, m, sizeof(*m));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpSgc, status_mr));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpSgc, run_mr));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpSgc, timer));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpSgc, irq));
    a6700_snap_timer(b, m->timer);
}

static void cp_create_zpd(MemoryRegion *sysmem)
{
    CpZpdPage *s = g_new0(CpZpdPage, 1);

    s->r = g_new0(uint32_t, CP_ZPD_PAGE / 4);
    memory_region_init_io(&s->mr, NULL, &cp_zpd_ops, s, "cp-zpd-window",
                          CP_ZPD_PAGE);
    memory_region_add_subregion_overlap(sysmem, CP_ZPD_BASE, &s->mr, 1);
    cp_zpd = s;
    {
        A6700SnapBlob *b = a6700_snap_register("cp-zpd", 0, s, sizeof(*s));   /* E9413 */

        a6700_snap_keep(b, A6700_SNAP_FIELD(CpZpdPage, mr));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpZpdPage, r));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpZpdPage, irq));
        a6700_snap_buf(b, s->r, CP_ZPD_PAGE);
    }
}

/*
 * [A] cp-pcie-ep=respond: the four-byte handshake cell the loader waits on
 * (CP_PCIE_EP_* above). It is one 4-byte IO region and one alias of it at the
 * loader's 0x8_00107F00, so the 32-bit PA and the aliased view share one word.
 * Reads return JUMP while the stored word is STBY; every other read returns
 * the stored word. No interrupt, queue, link state or timing is modelled.
 */
typedef struct CpPcieEp {
    MemoryRegion mr;
    uint32_t word;
} CpPcieEp;

static uint64_t cp_pcie_ep_read(void *opaque, hwaddr off, unsigned size)
{
    CpPcieEp *s = opaque;
    uint32_t v = s->word;

    if (v == CP_PCIE_EP_STBY) {
        v = CP_PCIE_EP_JUMP;
    }
    return (v >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
}

static void cp_pcie_ep_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    CpPcieEp *s = opaque;
    unsigned shift = (off & 3) * 8;
    uint32_t mask = MAKE_64BIT_MASK(0, size * 8) << shift;

    s->word = (s->word & ~mask) | (((uint32_t)val << shift) & mask);
}

static const MemoryRegionOps cp_pcie_ep_ops = {
    .read = cp_pcie_ep_read,
    .write = cp_pcie_ep_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void cp_create_pcie_ep(MemoryRegion *sysmem)
{
    CpPcieEp *s = g_new0(CpPcieEp, 1);
    MemoryRegion *alias = g_new0(MemoryRegion, 1);

    memory_region_init_io(&s->mr, NULL, &cp_pcie_ep_ops, s, "cp.pcie-ep",
                          CP_PCIE_EP_SIZE);
    memory_region_add_subregion_overlap(sysmem, CP_PCIE_EP_ADDR, &s->mr, 1);
    memory_region_init_alias(alias, NULL, "cp.pcie-ep-alias", &s->mr, 0,
                             CP_PCIE_EP_SIZE);
    memory_region_add_subregion_overlap(sysmem, CP_PCIE_EP_ALIAS, alias, 1);
    a6700_snap_keep(a6700_snap_register("cp-pcie-ep", 0, s, sizeof(*s)),   /* E9413 */
                    A6700_SNAP_FIELD(CpPcieEp, mr));
}

/*
 * cp-gpioint (default on, =off leaves 0xF1030000 unmapped): the FUSB GPIO-interrupt block, the
 * page after the a6700-gpio model (CXD900XX_GPIO(19) = 0xF1030000) [O GPL
 * udif_usb_otg_gpioint.c:27-50]. Five 32-bit words: INV +0x00, TTS +0x10 (0 edge, 1 level),
 * HE +0x20, LE +0x30 and OEMASK +0x50. Each has a SET alias at +4 (OR) and a CLR alias at +8
 * (AND-NOT); the aliases read 0, as in a6700-gpio and the SCU. The OEMASK aliases +0x54/+0x58
 * are [I]. Reset 0 [A]. Other offsets read 0 and ignore writes (one log line). File-scope state (layout-neutral).
 *
 * plan AV: the block is a condition stage (there is no status or clear register, the GIC latches [O GPL driver, CP dump
 * 0x626AE4]).  Input bit n is port 17 pin n as a6700-gpio reports it (its irq outputs 0..23), raw = pin ^ INV.  TTS 0 (edge):
 * a rising raw edge with HE set or a falling one with LE set gives one pulse (high, then low) on output n; TTS 1 (level) [I]:
 * output = (raw & HE) | (!raw & LE).  OEMASK 0 holds output n low [A].  Output n is CP GIC INTID 0x120 + n [I: pins 15, 16, 17 =
 * INTIDs 0x12F, 0x130, 0x131, which the firmware enables at the link start 0x730250].  A change of a register or the first level
 * of a bit re-samples without a pulse [A].  The pulse is latched by the GIC when its ICFGR field says edge (the loader's
 * Backup records set it for these INTIDs).  Bits 24 and 25 are not wired [U].
 */
#define CP_GPIOINT_NPIN   24
#define CP_GPIOINT_INTID0 0x120

/* test-block-begin: cp-gpioint-stage */
static uint32_t cp_gpioint_reg[5];      /* INV, TTS, HE, LE, OEMASK */
static uint32_t cp_gpioint_pin;         /* port 17 levels as reported */
static uint32_t cp_gpioint_seen;        /* bits reported at least once */
static uint32_t cp_gpioint_prev;        /* raw level each bit was last evaluated at */
static qemu_irq cp_gpioint_out[CP_GPIOINT_NPIN];

/* One bit: resample = the level is taken as the new reference (no pulse). */
static void cp_gpioint_bit(unsigned n, bool resample)
{
    uint32_t m = 1u << n;
    bool raw = ((cp_gpioint_pin ^ cp_gpioint_reg[0]) & m) != 0;
    bool was = (cp_gpioint_prev & m) != 0;
    bool want = raw ? (cp_gpioint_reg[2] & m) : (cp_gpioint_reg[3] & m);
    bool oe = (cp_gpioint_reg[4] & m) != 0;

    cp_gpioint_prev = (cp_gpioint_prev & ~m) | (raw ? m : 0);
    if (cp_gpioint_reg[1] & m) {
        qemu_set_irq(cp_gpioint_out[n], oe && want);
    } else if (!resample && oe && want && raw != was) {
        qemu_set_irq(cp_gpioint_out[n], 1);
        qemu_set_irq(cp_gpioint_out[n], 0);
    } else {
        qemu_set_irq(cp_gpioint_out[n], 0);
    }
}

static void cp_gpioint_resample(void)
{
    for (unsigned n = 0; n < CP_GPIOINT_NPIN; n++) {
        cp_gpioint_bit(n, true);
    }
}

static void cp_gpioint_in(void *opaque, int n, int level)
{
    uint32_t m = 1u << n;

    cp_gpioint_pin = (cp_gpioint_pin & ~m) | (level ? m : 0);
    cp_gpioint_bit(n, !(cp_gpioint_seen & m));
    cp_gpioint_seen |= m;
}

static void cp_gpioint_reset(void *opaque)
{
    memset(cp_gpioint_reg, 0, sizeof(cp_gpioint_reg));
    cp_gpioint_seen = cp_gpioint_prev = 0;
    for (unsigned n = 0; n < CP_GPIOINT_NPIN; n++) {
        qemu_set_irq(cp_gpioint_out[n], 0);
    }
}
/* test-block-end: cp-gpioint-stage */

/* index of the register whose 16-byte group starts at grp, -1 when the block has none there */
static int cp_gpioint_group(hwaddr grp)
{
    switch (grp) {
    case 0x00: return 0;
    case 0x10: return 1;
    case 0x20: return 2;
    case 0x30: return 3;
    case 0x50: return 4;
    default:   return -1;
    }
}

static void cp_gpioint_unmodelled(hwaddr word)
{
    static bool logged;

    if (!logged) {
        logged = true;
        error_printf("cp-gpioint: first access to unmodelled +0x%x (reads 0, writes ignored)\n",
                     (unsigned)word);
    }
}

static uint64_t cp_gpioint_read(void *opaque, hwaddr off, unsigned size)
{
    hwaddr word = off & ~3ULL;
    int i = cp_gpioint_group(word & ~0xFULL);
    uint32_t v = 0;

    if (i < 0 || (word & 0xC) == 0xC) {
        cp_gpioint_unmodelled(word);
    } else if ((word & 0xC) == 0) {
        v = cp_gpioint_reg[i];
    }
    return (v >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
}

static void cp_gpioint_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    hwaddr word = off & ~3ULL;
    int i = cp_gpioint_group(word & ~0xFULL);
    unsigned shift = (off & 3) * 8;
    uint32_t mask = MAKE_64BIT_MASK(0, size * 8) << shift;
    uint32_t lane = ((uint32_t)val << shift) & mask;

    if (i < 0 || (word & 0xC) == 0xC) {
        cp_gpioint_unmodelled(word);
        return;
    }
    switch (word & 0xC) {
    case 0x0: cp_gpioint_reg[i] = (cp_gpioint_reg[i] & ~mask) | lane; break;
    case 0x4: cp_gpioint_reg[i] |= lane; break;
    case 0x8: cp_gpioint_reg[i] &= ~lane; break;
    }
    cp_gpioint_resample();
}

static const MemoryRegionOps cp_gpioint_ops = {
    .read = cp_gpioint_read,
    .write = cp_gpioint_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void cp_create_gpioint(MemoryRegion *sysmem, DeviceState *gpio, DeviceState *gic)
{
    MemoryRegion *mr = g_new0(MemoryRegion, 1);

    for (unsigned n = 0; n < CP_GPIOINT_NPIN; n++) {      /* plan AV: pin n -> the stage -> INTID 0x120 + n */
        cp_gpioint_out[n] = qdev_get_gpio_in(gic, CP_GPIOINT_INTID0 + n - 32);
        sysbus_connect_irq(SYS_BUS_DEVICE(gpio), n, qemu_allocate_irq(cp_gpioint_in, NULL, n));
    }
    qemu_register_reset(cp_gpioint_reset, NULL);

    memory_region_init_io(mr, NULL, &cp_gpioint_ops, NULL, "cp-gpioint", 0x1000);
    memory_region_add_subregion_overlap(sysmem, 0xF1030000ULL, mr, 1);
}

/* cp-link publish hooks, implemented with the link endpoint further below. */
static void cp_link_publish(CpLinkChardev *l, uint32_t off,
                            const uint8_t *bytes, uint32_t len);
static bool cp_link_publish_flush(CpLinkChardev *l);

/*
 * The opt-in cp-dmac-model device (contract comment at the CP_DMAC_* defines).
 * One CpDmac per machine, created by cp_create_dmac_model below; its peer
 * shadow is a plain buffer the model owns, deliberately never registered as a
 * guest MemoryRegion.
 */
typedef struct CpDmacCopy {
    uint64_t local;      /* resolved CP DRAM address */
    uint32_t shadow;     /* resolved peer shadow offset */
    uint32_t len;
} CpDmacCopy;

typedef struct CpDmac {
    MemoryRegion mr;
    uint32_t status[2];                    /* bank A/B: bit q done, 16+q abort */
    bool armed[2][CP_DMAC_NQUEUE];        /* kick latched (C5) */
    uint32_t slot[2][CP_DMAC_NQUEUE][CP_DMAC_SLOT_WORDS];
    uint8_t *peer;                         /* model-internal, never guest-mapped */
    CpLinkChardev *link;                   /* cp-link endpoint; NULL = off */
    qemu_irq irq;                          /* INTID 403, level */
    hwaddr logged[CP_MAX_LOGGED];          /* (off << 1)|is_write, logged once */
    unsigned nlogged;
} CpDmac;

static void cp_dmac_log(const char *fmt, ...) G_GNUC_PRINTF(1, 2);

static void cp_dmac_log(const char *fmt, ...)
{
    ARMCPU *cpu = ARM_CPU(current_cpu);
    CPUARMState *env = cpu ? &cpu->env : NULL;
    va_list ap;

    fputs("a6700-cp: cp-dmac: ", stderr);
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    /* Pin the guest that made the access, exactly as cp_unmapped does. */
    if (env) {
        if (is_a64(env)) {
            fprintf(stderr, " pc=0x%016" PRIx64, env->pc);
        } else {
            fprintf(stderr, " pc=0x%08x", env->regs[15]);
        }
    }
    fputc('\n', stderr);
    fflush(stderr);
}

static bool cp_dmac_first(CpDmac *s, hwaddr off, bool is_write)
{
    hwaddr key = (off << 1) | (is_write ? 1 : 0);
    unsigned i;

    for (i = 0; i < s->nlogged; i++) {
        if (s->logged[i] == key) {
            return false;
        }
    }
    if (s->nlogged == CP_MAX_LOGGED) {
        return false;
    }
    s->logged[s->nlogged++] = key;
    return true;
}

static void cp_dmac_unmodelled_read(CpDmac *s, hwaddr w)
{
    if (cp_dmac_first(s, w, false)) {
        cp_dmac_log("read of unmodelled word +0x%03llx -> 0 (logged once)",
                    (unsigned long long)w);
    }
}

static void cp_dmac_unmodelled_write(CpDmac *s, hwaddr w, uint32_t val)
{
    if (cp_dmac_first(s, w, true)) {
        cp_dmac_log("refused write of unmodelled word +0x%03llx val 0x%x "
                    "(no state change)", (unsigned long long)w, val);
    }
}

/* [O]/C10+C16: guest-owned ranges a peer-supplied bank-B destination refuses. */
static const struct {
    hwaddr start;
    uint64_t len;
    const char *name;
} cp_dmac_protected[] = {
    { 0x03F80000ULL, 0x00080000ULL, "ring pages" },
    { 0x011DFA00ULL, 0x60ULL, "command-list buffer" },
    { 0x011A729CULL, 0x19CULL, "DMAC config/context" },
    { 0x016ADE20ULL, 0x420ULL, "ring/send contexts and DMAC status table" },
    { 0x019CA558ULL, 0x20ULL, "link flags" },
};

static bool cp_dmac_ranges_overlap(uint64_t a, uint64_t alen,
                                   uint64_t b, uint64_t blen)
{
    return a < b + blen && b < a + alen;
}

/*
 * plan AO (G5): a CP local operand is any RAM-backed range in one region (cp.dram, memcfg2, memcfg3, memcfg4, the
 * cp-dram-window), the RAM test of spi0_mem_ram_any.  It was cp.dram [0, 0x10000000) alone; a buffer in the other CP
 * RAM was aborted by name while the firmware does not check the pull status (E9422).  The guest-owned ranges of
 * cp_dmac_protected[] stay refused for a bank-B destination.
 */
static bool cp_dmac_local_ok(uint64_t addr, uint32_t len)
{
    hwaddr xlat, l = len;
    MemoryRegion *mr;

    RCU_READ_LOCK_GUARD();
    mr = address_space_translate(&address_space_memory, addr, &xlat, &l, false, MEMTXATTRS_UNSPECIFIED);
    return memory_region_is_ram(mr) && !memory_region_is_rom(mr) && !memory_region_is_romd(mr) && l >= len;
}

/* C15: a peer operand's high word must be 8 and its page index 0..3. */
static bool cp_dmac_peer_off(uint64_t addr, uint32_t len, uint32_t *off)
{
    uint64_t low = addr & 0xFFFFFFFFULL;

    if ((addr >> 32) != 8 || low < 0x03F80000ULL || low >= 0x04000000ULL) {
        return false;
    }
    if (len > CP_DMAC_PEER_SIZE - (low - 0x03F80000ULL)) {
        return false;
    }
    *off = (uint32_t)(low - 0x03F80000ULL);
    return true;
}

/*
 * plan AM (b): with pcie-mem-link on and no cp-link chardev, the DMAC's peer is the AP's DRAM over the AP-CP link.
 * A peer bus address 0x8_xxxxxxxx (AP PA 0x4_xxxxxxxx [I]) is reached by reverse posted stores (bank A) and reverse
 * loads (bank B); the 512 KiB loopback shadow is not used on this path.  The cp-link harness keeps its shadow path.
 */
static bool cp_dmac_reverse(CpDmac *s)
{
    return !s->link && cp_pcie_mem_link && cp_spi0_dev != NULL;
}

/*
 * C15 (reverse): a peer address whose 32-bit low part and len stay below 4 GiB. The CP uses two forms for the same
 * AP DRAM word:
 *  - high word 8: its ring peer words (0x8_03F8xxxx), the bus's bit 35, which is the AP's bit 34 (E9240 2.1);
 *  - high word 4: the AP PA itself, which the AP puts into its request descriptors. Bank-B pulls use it, for example
 *    src 0x4_08A15A00 in run am-b4 [O]. It goes upstream to the root complex unchanged [I].
 * Both mean AP PA 0x4_ + low, and the link carries them in the 0x8_ form. Any other high word is refused, with no
 * remap.  plan AO: the decision is a6700_busform_to_ap, the one the AP's reverse check shares; the first use of each
 * (bank, high word) is logged once (G11).
 */
static bool cp_dmac_bus_low(unsigned bank, uint64_t addr, uint32_t len, uint32_t *low)
{
    static unsigned seen;       /* plan AO (G11): the first use of each (bank, high word) is logged once */
    unsigned bit = bank * 2 + (addr >> 32 == 8);
    uint64_t ap_pa;

    if (!a6700_busform_to_ap(true, addr, len, &ap_pa)) {
        return false;
    }
    *low = (uint32_t)ap_pa;
    if (!(seen & BIT(bit))) {
        seen |= BIT(bit);
        cp_dmac_log("first bank %c %s with bus high word 0x%x: bus 0x%llx len 0x%x -> AP PA 0x%llx",
                    bank ? 'B' : 'A', bank ? "load" : "store", (unsigned)(addr >> 32), (unsigned long long)addr, len,
                    (unsigned long long)ap_pa);
    }
    return true;
}

/* The guest PC of the access in progress, for the named link errors (as cp_dmac_log prints it). */
static uint64_t cp_dmac_guest_pc(void)
{
    ARMCPU *cpu = ARM_CPU(current_cpu);
    CPUARMState *env = cpu ? &cpu->env : NULL;

    if (!env) {
        return 0;
    }
    return is_a64(env) ? env->pc : env->regs[15];
}

static void cp_dmac_update_irq(CpDmac *s)
{
    qemu_set_irq(s->irq, s->status[0] != 0 || s->status[1] != 0);
}

/*
 * E9239 section 7.4 executor, two passes: validate the whole list first,
 * then the caller copies, so a refusal never moves a byte (C11). Returns
 * NULL with the copy plan filled into copies[] and *ncopies when the list
 * executes; otherwise a static reason string for the abort log.
 */
static const char *cp_dmac_plan(CpDmac *s, unsigned bank, uint64_t llp,
                                CpDmacCopy *copies, unsigned *ncopies)
{
    unsigned i, n = 0, k;
    bool reverse = cp_dmac_reverse(s);     /* plan AM: the peer is the AP's DRAM over the link */
    static char reason[160];

    if (!cp_dmac_local_ok(llp, 0x18)) {
        snprintf(reason, sizeof(reason),
                 "list entry 0 at 0x%llx is outside CP RAM",
                 (unsigned long long)llp);
        return reason;
    }
    for (i = 0; ; i++) {
        uint32_t entry[6];
        uint64_t ea, src, dst;
        uint32_t kind, len, off;

        if (i >= CP_DMAC_LIST_CAP) {
            snprintf(reason, sizeof(reason),
                     "no kind 6/9 terminator within %u entries",
                     (unsigned)CP_DMAC_LIST_CAP);
            return reason;
        }
        ea = llp + 0x18ULL * i;
        if (!cp_dmac_local_ok(ea, 0x18)) {
            snprintf(reason, sizeof(reason),
                     "list entry %u at 0x%llx is outside CP RAM",
                     i, (unsigned long long)ea);
            return reason;
        }
        address_space_rw(&address_space_memory, ea, MEMTXATTRS_UNSPECIFIED,
                         entry, 0x18, false);
        kind = entry[0];
        len = entry[1];
        src = (uint64_t)entry[2] | (uint64_t)entry[3] << 32;
        dst = (uint64_t)entry[4] | (uint64_t)entry[5] << 32;
        switch (kind) {
        case 6:
            *ncopies = n;
            return NULL;                /* stop/link element: no copy */
        case 1:
        case 9:
            break;                      /* data copies, 9 = last data element */
        default:
            snprintf(reason, sizeof(reason),
                     "entry %u kind %u is not 1, 9 or 6", i, kind);
            return reason;
        }
        if (len == 0 || len > CP_DMAC_MAX_LEN) {
            snprintf(reason, sizeof(reason),
                     "entry %u len 0x%x is 0 or above 0x100000", i, len);
            return reason;
        }
        if (bank == 0) {
            /* C9: bank A is local -> peer; a local dst is the loopback. */
            if (!cp_dmac_local_ok(src, len)) {
                snprintf(reason, sizeof(reason),
                         "entry %u src 0x%llx is not CP RAM",
                         i, (unsigned long long)src);
                return reason;
            }
            if (reverse) {
                if (!cp_dmac_bus_low(bank, dst, len, &off)) {
                    snprintf(reason, sizeof(reason),
                             "entry %u dst 0x%llx: high word is not 0x8 or 0x4 "
                             "(reverse rule 0x8_/0x4_xxxxxxxx = AP PA 0x4_xxxxxxxx; "
                             "no remap)", i, (unsigned long long)dst);
                    return reason;
                }
            } else if (!cp_dmac_peer_off(dst, len, &off)) {
                snprintf(reason, sizeof(reason),
                         "entry %u dst 0x%llx is not the peer page set "
                         "0x8_03f80000..0x8_03ffffff",
                         i, (unsigned long long)dst);
                return reason;
            }
            copies[n].local = src;
            copies[n].shadow = off;     /* reverse mode: the low 32 bits of the peer bus address */
        } else {
            /* C10: bank B is peer -> local, dst never guest-owned. */
            if (reverse) {
                if (!cp_dmac_bus_low(bank, src, len, &off)) {
                    snprintf(reason, sizeof(reason),
                             "entry %u src 0x%llx: high word is not 0x8 or 0x4 "
                             "(reverse rule 0x8_/0x4_xxxxxxxx = AP PA 0x4_xxxxxxxx; "
                             "no remap)", i, (unsigned long long)src);
                    return reason;
                }
            } else if (!cp_dmac_peer_off(src, len, &off)) {
                snprintf(reason, sizeof(reason),
                         "entry %u src 0x%llx is not the peer page set "
                         "0x8_03f80000..0x8_03ffffff",
                         i, (unsigned long long)src);
                return reason;
            }
            if (!cp_dmac_local_ok(dst, len)) {
                snprintf(reason, sizeof(reason),
                         "entry %u dst 0x%llx is not CP RAM",
                         i, (unsigned long long)dst);
                return reason;
            }
            for (k = 0; k < ARRAY_SIZE(cp_dmac_protected); k++) {
                if (cp_dmac_ranges_overlap(dst, len,
                                           cp_dmac_protected[k].start,
                                           cp_dmac_protected[k].len)) {
                    snprintf(reason, sizeof(reason),
                             "entry %u dst 0x%llx overlaps the guest-owned %s",
                             i, (unsigned long long)dst,
                             cp_dmac_protected[k].name);
                    return reason;
                }
            }
            copies[n].local = dst;
            copies[n].shadow = off;
        }
        copies[n].len = len;
        n++;
        if (kind == 9) {
            *ncopies = n;
            return NULL;                /* last data element: copy then break */
        }
    }
}

/*
 * plan AO (G6): bank A of the reverse mode (no shadow).  Each entry's local bytes leave as posted stores to the peer
 * bus address, in order (8/4/2/1-byte records, the split of the DW eDMA store); they are queued and leave at the CP's
 * stop, so the done bit that follows is posted behind them.  The queue is bounded (spi0_mem_free): while a chunk does
 * not fit, the rest of the list stays in cp_dmac_post and continues from a timer tick, one CP_DMAC_TICK of bytes per
 * tick at A6700_PCIE_RATE_BPS [A], instead of failing.  The done bit and INTID 403 come after the last entry.  With room
 * (the usual case) the whole list is posted at the doorbell, as before.  A refused store is named by the link and
 * stops the VM; the list ends there.  File-scope state (layout-neutral); one list at a time, a second bank-A issue
 * while it runs is refused.
 */
#define CP_DMAC_TICK  0x1000        /* bytes posted per timer tick: the AP engine's A6700_DW_CHUNK */
enum { CP_POST_DONE, CP_POST_WAIT, CP_POST_STOP };
static struct {
    bool active, short_logged;
    CpDmac *s;
    unsigned q, n, k;               /* queue, entries, current entry */
    uint32_t off;                   /* bytes of entry k already posted */
    uint64_t total, pc;             /* bytes posted, the issuing guest pc (names a refusal) */
    CpDmacCopy copies[CP_DMAC_LIST_CAP];
    QEMUTimer *timer;
} cp_dmac_post;

/* Posts from the cursor: at most `budget` bytes, and only while the queue has room for the next 256-byte chunk. */
static int cp_dmac_post_run(uint64_t budget)
{
    uint8_t buf[0x100];

    while (cp_dmac_post.k < cp_dmac_post.n) {
        const CpDmacCopy *c = &cp_dmac_post.copies[cp_dmac_post.k];
        uint64_t bus = 0x800000000ULL | c->shadow;      /* the planner keeps the low 32 bits */

        while (cp_dmac_post.off < c->len) {
            uint32_t off = cp_dmac_post.off, chunk = MIN(c->len - off, (uint32_t)sizeof(buf)), i = 0;

            if (!budget) {
                return CP_POST_WAIT;
            }
            if (a6700_spi0_mem_free() < DIV_ROUND_UP(chunk, A6700_SPI0_MEM_REC_BYTES)) {
                if (!cp_dmac_post.short_logged) {
                    cp_dmac_post.short_logged = true;
                    cp_dmac_log("bank A q %u: the posted-store queue is short at entry %u offset 0x%x; the rest of the "
                                "list continues from a timer tick (plan AO)", cp_dmac_post.q, cp_dmac_post.k, off);
                }
                return CP_POST_WAIT;
            }
            address_space_rw(&address_space_memory, c->local + off, MEMTXATTRS_UNSPECIFIED, buf, chunk, false);
            while (i < chunk) {
                uint32_t r = chunk - i, m = r >= 8 ? 8 : r >= 4 ? 4 : r >= 2 ? 2 : 1;

                if (!a6700_spi0_mem_write_rev(cp_spi0_dev, bus + off + i, ldn_le_p(buf + i, m), m,
                                              "dmac bank A", cp_dmac_post.pc)) {
                    return CP_POST_STOP;
                }
                i += m;
            }
            cp_dmac_post.off += chunk;
            budget -= MIN(budget, chunk);
        }
        cp_dmac_log("copy bank A entry %u: local 0x%08llx -> peer bus 0x%llx len 0x%x (posted, reverse link)",
                    cp_dmac_post.k, (unsigned long long)c->local, (unsigned long long)bus, c->len);
        cp_dmac_post.total += c->len;
        cp_dmac_post.k++;
        cp_dmac_post.off = 0;
    }
    return CP_POST_DONE;
}

/*
 * plan AM (b): bank B of the reverse mode: each entry is loaded from the AP's DRAM, A6700_SPI0_MEM_RD_REV_MAX bytes per
 * frame, and written into CP DRAM once the AP has answered (the completion follows the data).  A refused access is
 * named by the link and stops the VM; the copy stops there.
 */
static uint64_t cp_dmac_do_reverse(CpDmac *s, const CpDmacCopy *copies, unsigned n)
{
    uint64_t total = 0, pc = cp_dmac_guest_pc();
    unsigned k;

    for (k = 0; k < n; k++) {
        uint64_t local = copies[k].local;
        uint64_t bus = 0x800000000ULL | copies[k].shadow;   /* the planner keeps the low 32 bits */
        uint32_t len = copies[k].len, off = 0;
        uint8_t rbuf[A6700_SPI0_MEM_RD_REV_MAX];

        while (off < len) {
            uint32_t chunk = MIN(len - off, (uint32_t)sizeof(rbuf));

            if (!a6700_spi0_mem_read_rev(cp_spi0_dev, bus + off, chunk, rbuf, "dmac bank B", pc)) {
                return total;
            }
            address_space_rw(&address_space_memory, local + off, MEMTXATTRS_UNSPECIFIED, rbuf, chunk, true);
            off += chunk;
        }
        cp_dmac_log("copy bank B entry %u: peer bus 0x%llx -> local 0x%08llx len 0x%x (answered by the AP)",
                    k, (unsigned long long)bus, (unsigned long long)local, len);
        total += len;
    }
    return total;
}

static uint64_t cp_dmac_do_copies(CpDmac *s, unsigned bank,
                                  const CpDmacCopy *copies, unsigned n)
{
    uint8_t buf[0x100];
    uint64_t total = 0;
    unsigned k;

    for (k = 0; k < n; k++) {
        uint64_t local = copies[k].local;
        uint32_t shadow = copies[k].shadow, left = copies[k].len;

        while (left) {
            uint32_t chunk = MIN(left, (uint32_t)sizeof(buf));

            if (bank == 0) {
                address_space_rw(&address_space_memory, local,
                                 MEMTXATTRS_UNSPECIFIED, buf, chunk, false);
                memcpy(s->peer + shadow, buf, chunk);
            } else {
                memcpy(buf, s->peer + shadow, chunk);
                address_space_rw(&address_space_memory, local,
                                 MEMTXATTRS_UNSPECIFIED, buf, chunk, true);
            }
            local += chunk;
            shadow += chunk;
            left -= chunk;
        }
        if (bank == 0) {
            cp_dmac_log("copy bank A entry %u: local 0x%08llx -> peer shadow "
                        "0x%05x len 0x%x", k, (unsigned long long)copies[k].local,
                        copies[k].shadow, copies[k].len);
            /*
             * cp-link: the bytes the model just placed in its peer shadow are
             * what the peer page holds, so they leave as one ordered WRITE
             * frame part (space AP, PA 0x403f80000 + shadow offset).  The
             * frame is flushed after the whole list, and a refusal is visible
             * without changing the copy that already happened.
             */
            if (s->link) {
                cp_link_publish(s->link, copies[k].shadow,
                                s->peer + copies[k].shadow, copies[k].len);
            }
        } else {
            cp_dmac_log("copy bank B entry %u: peer shadow 0x%05x -> local "
                        "0x%08llx len 0x%x", k, copies[k].shadow,
                        (unsigned long long)copies[k].local, copies[k].len);
        }
        total += copies[k].len;
    }
    return total;
}

/*
 * cp-link-peer-pull=on (M6a, E9422 section 4; default off).  The AP request
 * slots the link applied into the CP ring (32-byte slot in a HIGH window,
 * u64 payload address +0, u32 len +8, flag +20 == 1, [A] layout of E9395)
 * are recorded here.  A bank-B list that the C10/C15 plan refuses is served
 * only if it is one kind-9 entry whose (src, len) equals such a slot exactly:
 * the CP then sends READ_REQ space AP_DRAM and withholds the done bit and
 * INTID 403 until the READ_RESP.  One outstanding pull.  File-static (one CP
 * machine per process) so CpDmac and its snapshot blob keep their layout.
 */
#define CP_PEER_PULL_NREQ 64
typedef struct CpPeerPull {
    bool on;
    struct {
        uint64_t addr;
        uint32_t len;
        uint32_t slot_pa;        /* CP ring PA of the slot part */
        uint32_t write_no;       /* inbound WRITE that carried it */
    } req[CP_PEER_PULL_NREQ];
    unsigned nreq;               /* total recorded; the table is a ring */
    bool busy;
    uint32_t id, next_id;
    unsigned q;
    uint64_t src, dst;
    uint32_t len;
    unsigned issued, done, refused, nomatch;
} CpPeerPull;
static CpPeerPull cp_peer_pull;

/*
 * cp-link-peer-pull-split=on (E9465; default off, needs cp-link-peer-pull).
 * One READ_RESP frame carries at most CP_LINK_MAX_PAYLOAD - 8 = 0xFF8 data
 * bytes, but the guest send core admits bodies up to 0x1000 (cpapp-b.bin
 * 0x5591AE, tools/research/a6700_link.py MAX_PAYLOAD) and libmpr
 * mpr::capidtbl sends a 0x1000-byte op-1 body to 0x92850750 (libmpr.so
 * 0x10e32c).  Without the flag such a slot is not recorded and its pull
 * aborts (E9465: the AP then waits forever on 0x8285074F).  With the flag a
 * slot of len 0xFF9..0x1000 is recorded and its single kind-9 pull is
 * carried as consecutive READ_REQ sub-ranges of at most 0xFF8 bytes (still
 * one outstanding READ_REQ); each chunk is written to CP DRAM on arrival and
 * the done bit and INTID 403 are raised only after the last one.  A refused
 * or short chunk aborts the whole pull as before.  Transport only: every
 * byte comes from AP DRAM, no value is created.  Not in vmstate: the pull
 * stays busy from the first READ_REQ to the last READ_RESP, which already
 * blocks pair snapshots.
 */
#define CP_PEER_PULL_CHUNK     (0x1000U - 8U)   /* READ_RESP data bound */
#define CP_PEER_PULL_SPLIT_MAX 0x1000U          /* guest send-core bound */
static struct {
    bool on;
    uint32_t off;            /* bytes of the outstanding pull already copied */
    unsigned splits, chunks;
} cp_peer_pull_split;

/* Record one inbound CP_RING slot part if it is an AP request slot. */
static void cp_peer_pull_note(uint64_t pa, const uint8_t *slot,
                              uint32_t write_no)
{
    uint32_t page_off = (uint32_t)((pa - 0x03F80000ULL) & 0x1FFFFU);
    uint64_t addr = ldq_le_p(slot);
    uint32_t len = ldl_le_p(slot + 8);
    uint32_t max = cp_peer_pull_split.on ? CP_PEER_PULL_SPLIT_MAX : 0xFF8U;
    unsigned i;

    /* HIGH window slots 0x2020..0x3CDF of a ring page, flag +20 == 1 */
    if (page_off < 0x2020U || page_off >= 0x3CE0U || slot[20] != 1) {
        return;
    }
    if (len == 0 || len > max) {
        error_printf("a6700-cp-peer-pull: slot CP PA 0x%" PRIx64 " (WRITE #%u) "
                     "addr 0x%" PRIx64 " len 0x%x: length outside 1..0x%x, "
                     "not recorded\n", pa, write_no, addr, len, max);
        return;
    }
    i = cp_peer_pull.nreq++ % CP_PEER_PULL_NREQ;
    cp_peer_pull.req[i].addr = addr;
    cp_peer_pull.req[i].len = len;
    cp_peer_pull.req[i].slot_pa = (uint32_t)pa;
    cp_peer_pull.req[i].write_no = write_no;
    error_printf("a6700-cp-peer-pull: AP request #%u recorded from WRITE #%u "
                 "slot CP PA 0x%" PRIx64 ": addr 0x%" PRIx64 " len 0x%x dst "
                 "0x%08x src 0x%08x\n", cp_peer_pull.nreq - 1, write_no, pa,
                 addr, len, ldl_le_p(slot + 12), ldl_le_p(slot + 16));
}

static bool cp_peer_pull_try(CpDmac *s, unsigned q, uint64_t llp,
                             const char *plan_reason);

/* The list is done: the done bit and the INTID 403 line, after the data (completion follows the data). */
static void cp_dmac_finish(CpDmac *s, unsigned bank, unsigned q, unsigned ncopies, uint64_t total)
{
    s->status[bank] |= 1u << q;
    cp_dmac_update_irq(s);
    cp_dmac_log("done bank %c q %u: %u entries, %llu bytes; status 0x%08x, "
                "INTID %d line %d", bank ? 'B' : 'A', q, ncopies,
                (unsigned long long)total, s->status[bank], CP_DMAC_INTID,
                s->status[0] != 0 || s->status[1] != 0);
}

/* plan AO (G6): one tick of a bank-A list that did not fit the posted-store queue. */
static void cp_dmac_post_fire(void *opaque)
{
    int rc = cp_dmac_post_run(CP_DMAC_TICK);

    if (rc == CP_POST_WAIT) {
        timer_mod(cp_dmac_post.timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  (int64_t)(CP_DMAC_TICK * 1000000000ULL / A6700_PCIE_RATE_BPS));
        return;
    }
    cp_dmac_post.active = false;
    cp_dmac_finish(cp_dmac_post.s, 0, cp_dmac_post.q, cp_dmac_post.n, cp_dmac_post.total);
}

static void cp_dmac_issue(CpDmac *s, unsigned bank, uint32_t q)
{
    CpDmacCopy copies[CP_DMAC_LIST_CAP];
    unsigned ncopies = 0;
    const char *reason;
    uint64_t llp, total;

    if (q >= CP_DMAC_NQUEUE) {
        cp_dmac_log("refused issue bank %c q %u: q is outside 0..7 "
                    "(no state change)", bank ? 'B' : 'A', q);
        return;
    }
    if (cp_peer_pull.on && bank == 1 && cp_peer_pull.busy) {
        cp_dmac_log("refused issue bank B q %u: peer pull id %u (q %u) still "
                    "waits for its READ_RESP (no queueing)", q,
                    cp_peer_pull.id, cp_peer_pull.q);
        return;
    }
    /* C13: the guest serialises submits; a second issue while the queue's
     * completion is uncleared is a protocol error, never queued. */
    if (s->status[bank] & ((1u << q) | (1u << (16 + q)))) {
        cp_dmac_log("refused issue bank %c q %u: a completion is still "
                    "uncleared (no queueing)", bank ? 'B' : 'A', q);
        return;
    }
    if (!s->armed[bank][q]) {
        cp_dmac_log("refused issue bank %c q %u: the queue was never kicked "
                    "(no state change)", bank ? 'B' : 'A', q);
        return;
    }
    if (bank == 0 && cp_dmac_post.active) {
        cp_dmac_log("refused issue bank A q %u: the list of q %u is still being posted (no queueing)",
                    q, cp_dmac_post.q);
        return;
    }
    /* C7: list mode only; the inline form (control 8) is never half-executed. */
    if (s->slot[bank][q][0] != 0x300) {
        cp_dmac_log("refused issue bank %c q %u: control 0x%08x is not the "
                    "list form 0x300 (not half-executed)",
                    bank ? 'B' : 'A', q, s->slot[bank][q][0]);
        return;
    }
    llp = s->slot[bank][q][7] | (uint64_t)s->slot[bank][q][8] << 32;
    cp_dmac_log("issue bank %c q %u", bank ? 'B' : 'A', q);
    reason = cp_dmac_plan(s, bank, llp, copies, &ncopies);
    if (reason && bank == 1 && cp_peer_pull.on &&
        cp_peer_pull_try(s, q, llp, reason)) {
        return;                         /* deferred: READ_RESP completes it */
    }
    if (reason) {
        s->status[bank] |= 1u << (16 + q);
        cp_dmac_update_irq(s);
        cp_dmac_log("abort bank %c q %u: %s; no copy performed; status 0x%08x, "
                    "INTID %d line %d", bank ? 'B' : 'A', q, reason,
                    s->status[bank], CP_DMAC_INTID,
                    s->status[0] != 0 || s->status[1] != 0);
        if (bank == 1 && cp_dmac_reverse(s)) {
            /*
             * plan AO (G5): the firmware does not check the pull status (E9422 [I]), so an aborted pull would go on
             * with an unfilled buffer, a silent data loss.  On the link it is a named stop (fail closed).
             */
            char what[256];

            snprintf(what, sizeof(what), "bank B q %u pull aborted: %s (the firmware ignores the pull status)",
                     q, reason);
            a6700_spi0_mem_fail(cp_spi0_dev, "pcie-mem-dmac-pull", what);
        }
        return;
    }
    if (bank == 0 && cp_dmac_reverse(s)) {
        /* plan AO (G6): posted with room at once, else the rest from a timer tick (cp_dmac_post_run) */
        memcpy(cp_dmac_post.copies, copies, ncopies * sizeof(copies[0]));
        cp_dmac_post.s = s;
        cp_dmac_post.q = q;
        cp_dmac_post.n = ncopies;
        cp_dmac_post.k = cp_dmac_post.off = 0;
        cp_dmac_post.total = 0;
        cp_dmac_post.pc = cp_dmac_guest_pc();
        cp_dmac_post.short_logged = false;
        if (cp_dmac_post_run(UINT64_MAX) == CP_POST_WAIT) {
            cp_dmac_post.active = true;
            if (!cp_dmac_post.timer) {
                cp_dmac_post.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_dmac_post_fire, NULL);
            }
            timer_mod(cp_dmac_post.timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      (int64_t)(CP_DMAC_TICK * 1000000000ULL / A6700_PCIE_RATE_BPS));
            return;                     /* the done bit and INTID 403 follow the last entry */
        }
        total = cp_dmac_post.total;
    } else {
        total = cp_dmac_reverse(s) ? cp_dmac_do_reverse(s, copies, ncopies)
                                   : cp_dmac_do_copies(s, bank, copies, ncopies);
    }
    if (bank == 0 && s->link && !cp_link_publish_flush(s->link)) {
        cp_dmac_log("bank A q %u: the peer link refused the WRITE frame; the "
                    "copy stays in the model shadow and nothing was published",
                    q);
    }
    cp_dmac_finish(s, bank, q, ncopies, total);
}

static uint32_t cp_dmac_word_read(CpDmac *s, hwaddr w)
{
    unsigned bank, q, block;

    if (w == 0x04c || w == 0x0a0) {
        return s->status[w == 0x0a0];
    }
    if ((w >= 0x128 && w < 0x148) || (w >= 0x168 && w < 0x188)) {
        bank = w >= 0x168;
        q = (w - (bank ? 0x168 : 0x128)) >> 2;
        return s->armed[bank][q] ? 1 : 0;
    }
    if (w >= 0x200 && w < CP_DMAC_WINDOW) {
        block = (w - 0x200) >> 8;
        return s->slot[block & 1][block >> 1][(w & 0xff) >> 2];
    }
    cp_dmac_unmodelled_read(s, w);
    return 0;
}

static void cp_dmac_word_write(CpDmac *s, hwaddr w, uint32_t val)
{
    unsigned bank, q, block;

    if (w == 0x010 || w == 0x030) {
        cp_dmac_issue(s, w == 0x030, val);
        return;
    }
    if (w == 0x04c || w == 0x0a0) {
        /* [I] The census reads the status words only (E9239 section 2.2). */
        if (cp_dmac_first(s, w, true)) {
            cp_dmac_log("refused write of read-only status word +0x%03llx "
                        "(no state change)", (unsigned long long)w);
        }
        return;
    }
    if (w == 0x058 || w == 0x0ac) {
        bank = w == 0x0ac;
        s->status[bank] &= ~val;        /* C2: exactly the written bits, never stored */
        cp_dmac_update_irq(s);
        cp_dmac_log("clear bank %c <- 0x%08x: status 0x%08x, INTID %d line %d",
                    bank ? 'B' : 'A', val, s->status[bank], CP_DMAC_INTID,
                    s->status[0] != 0 || s->status[1] != 0);
        return;
    }
    if ((w >= 0x128 && w < 0x148) || (w >= 0x168 && w < 0x188)) {
        bank = w >= 0x168;
        q = (w - (bank ? 0x168 : 0x128)) >> 2;
        if (val == 1) {
            s->armed[bank][q] = true;   /* C5: armed only, never a transfer */
            cp_dmac_log("kick bank %c q %u -> armed (no transfer)",
                        bank ? 'B' : 'A', q);
        } else if (cp_dmac_first(s, w, true)) {
            cp_dmac_log("refused kick bank %c q %u <- 0x%x: the firmware "
                        "writes 1 only", bank ? 'B' : 'A', q, val);
        }
        return;
    }
    if (w >= 0x200 && w < CP_DMAC_WINDOW) {
        block = (w - 0x200) >> 8;
        bank = block & 1;
        q = block >> 1;
        s->slot[bank][q][(w & 0xff) >> 2] = val;
        if ((w & 0xff) == 0) {
            cp_dmac_log("control bank %c q %u <- 0x%08x",
                        bank ? 'B' : 'A', q, val);
        }
        return;
    }
    cp_dmac_unmodelled_write(s, w, val);
}

static uint64_t cp_dmac_read(void *opaque, hwaddr off, unsigned size)
{
    CpDmac *s = opaque;

    /* [O] Every measured access is an aligned 4- or 8-byte word (ldr/str and
     * the strd of the llp pair at slot +0x1C). */
    if (size == 4 && (off & 3) == 0) {
        return cp_dmac_word_read(s, off);
    }
    if (size == 8 && (off & 3) == 0) {
        return cp_dmac_word_read(s, off)
               | (uint64_t)cp_dmac_word_read(s, off + 4) << 32;
    }
    if (cp_dmac_first(s, off, false)) {
        cp_dmac_log("refused read +0x%03llx size %u: not an aligned 4/8-byte "
                    "word -> 0", (unsigned long long)off, size);
    }
    return 0;
}

static void cp_dmac_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    CpDmac *s = opaque;

    if (size == 4 && (off & 3) == 0) {
        cp_dmac_word_write(s, off, (uint32_t)val);
        return;
    }
    if (size == 8 && (off & 3) == 0) {
        cp_dmac_word_write(s, off, (uint32_t)val);
        cp_dmac_word_write(s, off + 4, (uint32_t)(val >> 32));
        return;
    }
    if (cp_dmac_first(s, off, true)) {
        cp_dmac_log("refused write +0x%03llx size %u val 0x%llx: not an "
                    "aligned 4/8-byte word", (unsigned long long)off, size,
                    (unsigned long long)val);
    }
}

static const MemoryRegionOps cp_dmac_ops = {
    .read = cp_dmac_read,
    .write = cp_dmac_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 8 },
};

static CpDmac *cp_create_dmac_model(MemoryRegion *sysmem, qemu_irq irq)
{
    CpDmac *s = g_new0(CpDmac, 1);

    s->irq = irq;
    s->peer = g_malloc0(CP_DMAC_PEER_SIZE);
    memory_region_init_io(&s->mr, NULL, &cp_dmac_ops, s,
                          "cp.pcie-dmac-model", CP_DMAC_WINDOW);
    memory_region_add_subregion_overlap(sysmem, CP_DMAC_BASE, &s->mr, 1);
    {
        /* E9413 snapshot state: status, kicks, slots, the peer shadow (heap) */
        A6700SnapBlob *b = a6700_snap_register("cp-dmac", 0, s, sizeof(*s));

        a6700_snap_keep(b, A6700_SNAP_FIELD(CpDmac, mr));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpDmac, peer));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpDmac, link));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpDmac, irq));
        a6700_snap_buf(b, s->peer, CP_DMAC_PEER_SIZE);
    }
    cp_dmac_log("model on 0xF6780000: measured set 0x1200 bytes (C1-C16, "
                "fail-closed); peer shadow 0x80000 bytes separate from guest "
                "DRAM; INTID 403 line wired");
    return s;
}

/*
 * ---------------------------------------------------------------------------
 * cp-link=<chardev id>: the typed CP <-> AP link transport (E9254)
 * ---------------------------------------------------------------------------
 * Header, magic, version and the HELLO/ACK/NACK/ERROR bodies are those of
 * tools/research/a6700_link.py; WRITE/READ_REQ/READ_RESP/BELL are the shapes
 * docs/evidence/9241-a6700-cp-link-ap.md section 3 pins for the AP endpoint.
 * This side sends HELLO with role CP (2) and accepts only a peer HELLO with
 * role AP (1); no frame is applied before the handshake.  The outbound path
 * never waits for the peer: a short or refused qemu_chr_fe_write parks the
 * remainder in a bounded backlog that a 1 ms virtual-time timer retries, the
 * same non-blocking pattern as the AP endpoint (E9241 section 2.2/E9226 6.3),
 * and an overflow fails the link visibly instead of blocking the vCPU.
 *
 * Address spaces.  The wire's space names the receiver's memory, as on the AP
 * side (E9241 section 3.4):
 *
 *   CP_RING (0) + PA 0x03F8xxxx  -> the CP's own ring pages in guest DRAM
 *                                   (0x03F80000..0x03FFFFFF), never the shadow;
 *   AP (1)      + PA 0x403F8xxxx -> the model-internal peer shadow: the CP's
 *                                   copy of the AP page that the DMAC resolves
 *                                   from the 0x8_03F8xxxx peer operands, so a
 *                                   later bank-B list reads what the peer wrote;
 *   CP_POOL (2)                  -> READ_REQ only, served from CP DRAM.
 *
 * The two memories stay separate: a CP_RING write never reaches the shadow and
 * a shadow write never reaches guest DRAM (the loopback guard of E9215
 * section 8 and E9240 section 5.6).  A CP_RING write must not touch a word the
 * CP owns on its own page (E9240 section 5.4): the two heads, the two const
 * words and the two indices; the tails, slots and peer flags are writable.
 * The BELL frame raises the decoded AP doorbell line - INTID 290 for ch 0 and
 * 289 for ch 1, both edge, core 0 (E9240 section 1.3) - and nothing else ever
 * raises it: no status bit, no GPIO pin is derived from a frame.
 */
#define CP_LINK_MAGIC            0x4C41U     /* "AL", little endian */
#define CP_LINK_VERSION          1
#define CP_LINK_HEADER_SIZE      16
#define CP_LINK_MAX_PAYLOAD      0x1000      /* the CP send core's len <= 0x1000 */
#define CP_LINK_MIN_PAYLOAD      64
#define CP_LINK_RX_MAX           (CP_LINK_HEADER_SIZE + CP_LINK_MAX_PAYLOAD)

#define CP_LINK_F_HELLO          0x01
#define CP_LINK_F_ACK            0x02
#define CP_LINK_F_NACK           0x03
#define CP_LINK_F_ERROR          0x04
#define CP_LINK_F_BELL           0x20        /* Doorbell body: ch,kind,level */
#define CP_LINK_F_WRITE          0x30
#define CP_LINK_F_READ_REQ       0x31
#define CP_LINK_F_READ_RESP      0x32

#define CP_LINK_FLAG_ACK_REQ     0x0001U
#define CP_LINK_FLAG_MASK        0x0001U

#define CP_LINK_ROLE_AP          1
#define CP_LINK_ROLE_CP          2

#define CP_LINK_SPACE_CP_RING    0
#define CP_LINK_SPACE_AP         1
#define CP_LINK_SPACE_CP_POOL    2
#define CP_LINK_SPACE_AP_DRAM    3           /* E9422 4: CP READ_REQ of an AP request body */
#define CP_LINK_SPACE_CP_DRAM    4           /* E9594: AP icdt q=5 list data -> CP DRAM */

#define CP_LINK_MAX_PARTS        4
#define CP_LINK_PART_SIZE        16          /* {u64 pa, u32 len, u32 rsv} */
#define CP_LINK_WRITE_HDR        8           /* space, nparts, 6 reserved */
#define CP_LINK_READ_REQ_SIZE    24
#define CP_LINK_READ_RESP_HDR    8           /* id, status, len */
#define CP_LINK_BELL_SIZE        4

/* Bounded outbound backlog (the AP endpoint's bound and retry interval). */
#define CP_LINK_TXQ_MAX          (8 * 1024)
#define CP_LINK_TX_RETRY_NS      1000000ULL
/* [A] The doorbell line is held 1 ms so an edge- or level-configured GIC
 * input both see exactly one event; the decoded contract is edge (E9240 1.3). */
#define CP_LINK_BELL_HOLD_NS     1000000ULL

#define CP_LINK_RING_BASE        0x03F80000ULL
#define CP_LINK_RING_END         0x04000000ULL
#define CP_LINK_PAGE_SIZE        CP_DMAC_PEER_SIZE / 4     /* one 128 KiB page */
#define CP_LINK_AP_PAGE_BASE     0x403F80000ULL
#define CP_LINK_AP_PAGE_END      0x404000000ULL
#define CP_LINK_DRAM_SIZE        CP_DMAC_LOCAL_SIZE

/* [O] E9240 section 1.3: INTID 290 (ch 0) / 289 (ch 1), edge, core 0. */
#define CP_LINK_INTID_CH0        290
#define CP_LINK_INTID_CH1        289
/* The GIC's external input line is SPI = INTID - 32 (E9246 CP_DMAC_SPI). */
#define CP_LINK_SPI_CH0          (CP_LINK_INTID_CH0 - 32)
#define CP_LINK_SPI_CH1          (CP_LINK_INTID_CH1 - 32)

struct CpLinkChardev {
    CharBackend chr;
    CpDmac *dmac;               /* peer-shadow owner; NULL when the model is off */
    qemu_irq bell[2];           /* GIC input lines of INTID 290 / 289 */
    QEMUTimer *tx_timer;
    QEMUTimer *bell_timer[2];
    uint8_t rx[CP_LINK_RX_MAX];
    size_t rx_len;
    uint32_t tx_seq, rx_seq;
    bool opened, hello_sent, ready, failed;
    /*
     * Bounded outbound backlog.  Every send site runs under the BQL (the
     * chardev handlers, the DMAC issue path and the drain timer), so it needs
     * no lock of its own.
     */
    uint8_t txq[CP_LINK_TXQ_MAX];
    size_t txq_len;
    unsigned txq_frames;
    unsigned txq_overflows;
    /* one pending outbound WRITE batch (parts, then their bytes) */
    unsigned nparts;
    uint64_t part_pa[CP_LINK_MAX_PARTS];
    uint32_t part_len[CP_LINK_MAX_PARTS];
    uint8_t tx_data[CP_LINK_MAX_PAYLOAD];
    size_t tx_len;
    unsigned writes_in, writes_out, reads_served, bells_in, errors;
    unsigned shadow_writes, bad_writes;
    unsigned bell_count[2], bell_holds[2];
    struct CpLinkBellCtx {
        struct CpLinkChardev *l;
        unsigned ch;
    } bell_ctx[2];
    /*
     * E9413 pair snapshots (cp-link-snap=on).  `resume` is set by the load of a snapshot: the
     * next CHR_EVENT_OPENED reconnects the restored endpoint (sequence numbers kept, no HELLO)
     * instead of starting a new connection.  `snap_marker` is the control section's checked word.
     */
    bool snap;
    bool resume;
    uint32_t snap_marker;
};

/* [O] E9240 section 5.4: the words the CP owns on its own ring page. */
static const struct {
    uint32_t off;
    const char *name;
} cp_link_protected[] = {
    { 0x0000, "the LOW head word (no decoded writer: guest-owned)" },
    { 0x1CE0, "the LOW const word" },
    { 0x1CE4, "the LOW send index" },
    { 0x2000, "the HIGH head word" },
    { 0x3CE0, "the HIGH const word" },
    { 0x3CE4, "the HIGH receive index" },
};

static void cp_link_fail(CpLinkChardev *l, const char *why);

static void cp_link_failf(CpLinkChardev *l, const char *fmt, ...)
    G_GNUC_PRINTF(2, 3);

static void cp_link_failf(CpLinkChardev *l, const char *fmt, ...)
{
    char why[200];
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(why, sizeof(why), fmt, ap);
    va_end(ap);
    cp_link_fail(l, why);
}

static bool cp_link_txq_push(CpLinkChardev *l, const uint8_t *frame,
                             uint32_t len)
{
    if (l->txq_len + len > CP_LINK_TXQ_MAX) {
        return false;
    }
    memcpy(l->txq + l->txq_len, frame, len);
    l->txq_len += len;
    l->txq_frames++;
    if (l->txq_frames <= 8 || l->txq_frames % 100 == 0) {
        error_printf("a6700-cp-link: peer is not taking bytes: frame buffered "
                     "(%zu bytes pending, %u buffered so far)\n",
                     l->txq_len, l->txq_frames);
    }
    return true;
}

/*
 * F-142: host POLLOUT watch tag (one CP link endpoint per machine; a file
 * static keeps the CpLinkChardev snapshot layout).  The watch is a
 * main-loop source, so the backlog also drains while the machine is paused
 * at a lockstep boundary, where QEMU_CLOCK_VIRTUAL (the retry timer) stops.
 */
static guint cp_link_tx_watch;

static gboolean cp_link_txq_writable(void *do_not_use, GIOCondition cond,
                                     void *opaque);

static void cp_link_txq_drain(CpLinkChardev *l)
{
    while (l->txq_len && !l->failed && l->opened) {
        int n = qemu_chr_fe_write(&l->chr, l->txq, l->txq_len);

        if (n <= 0) {
            break;                /* EAGAIN, or the chardev died (CLOSED follows) */
        }
        memmove(l->txq, l->txq + n, l->txq_len - n);
        l->txq_len -= n;
    }
    if (l->txq_len && !l->failed && l->opened) {
        timer_mod(l->tx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  CP_LINK_TX_RETRY_NS);
        if (!cp_link_tx_watch) {
            cp_link_tx_watch = qemu_chr_fe_add_watch(
                &l->chr, G_IO_OUT | G_IO_HUP, cp_link_txq_writable, l);
        }
    }
}

static gboolean cp_link_txq_writable(void *do_not_use, GIOCondition cond,
                                     void *opaque)
{
    cp_link_tx_watch = 0;               /* G_SOURCE_REMOVE below; drain re-adds */
    cp_link_txq_drain(opaque);
    return G_SOURCE_REMOVE;
}

static void cp_link_txq_tick(void *opaque)
{
    cp_link_txq_drain(opaque);
}

static bool cp_link_send(CpLinkChardev *l, uint8_t type, const uint8_t *body,
                         uint32_t len)
{
    uint8_t frame[CP_LINK_RX_MAX];
    uint32_t total;
    int n;

    if (l->failed || !l->opened || len > CP_LINK_MAX_PAYLOAD) {
        return false;
    }
    stw_le_p(frame + 0, CP_LINK_MAGIC);
    frame[2] = CP_LINK_VERSION;
    frame[3] = type;
    stw_le_p(frame + 4, 0);                    /* flags: none set */
    stw_le_p(frame + 6, CP_LINK_HEADER_SIZE);
    stl_le_p(frame + 8, l->tx_seq);
    stl_le_p(frame + 12, len);
    memcpy(frame + CP_LINK_HEADER_SIZE, body, len);
    total = CP_LINK_HEADER_SIZE + len;

    if (l->txq_len) {
        /* Keep the stream in order: never write past a buffered frame. */
        if (!cp_link_txq_push(l, frame, total)) {
            goto overflow;
        }
    } else {
        n = qemu_chr_fe_write(&l->chr, frame, total);
        if (n < 0) {
            n = 0;                 /* EAGAIN: the whole frame is buffered */
        }
        if (n != (int)total && !cp_link_txq_push(l, frame + n, total - n)) {
            goto overflow;
        }
    }
    l->tx_seq++;
    a6700_runctl_event_g("link-tx", A6700_RC_PROGRESS);
    a6700_tbbarrier_note_tx();          /* P-003b: this epoch had link traffic */
    if (l->txq_len) {
        cp_link_txq_drain(l);
    }
    return true;

overflow:
    l->txq_overflows++;
    error_printf("a6700-cp-link: outbound backlog is full (%zu of %d bytes "
                 "pending, overflow %u): the %u-byte %s frame is refused and "
                 "the link is closed\n", l->txq_len, CP_LINK_TXQ_MAX,
                 l->txq_overflows, total,
                 type == CP_LINK_F_HELLO ? "HELLO" :
                 type == CP_LINK_F_ACK ? "ACK" :
                 type == CP_LINK_F_WRITE ? "WRITE" :
                 type == CP_LINK_F_READ_RESP ? "READ_RESP" :
                 type == CP_LINK_F_BELL ? "BELL" : "ERROR");
    l->failed = true;
    l->rx_len = 0;
    return false;
}

static void cp_link_send_error(CpLinkChardev *l, const char *why)
{
    uint8_t body[4 + 120];
    size_t n = strlen(why);

    if (n > sizeof(body) - 4) {
        n = sizeof(body) - 4;
    }
    stw_le_p(body + 0, 1);                     /* [A] code 1: protocol */
    stw_le_p(body + 2, n);
    memcpy(body + 4, why, n);
    cp_link_send(l, CP_LINK_F_ERROR, body, 4 + n);
}

/*
 * Page-relative offset of a CP_RING part, or a static reason.  The part must
 * lie inside one of the four 128 KiB pages and must not overlap a CP-owned
 * word of E9240 section 5.4.
 */
static const char *cp_link_cp_ring_off(uint64_t pa, uint32_t len,
                                       uint32_t *off)
{
    uint32_t page_off;
    unsigned i;

    if (pa < CP_LINK_RING_BASE || pa >= CP_LINK_RING_END) {
        return "PA is outside the CP ring pages 0x03f80000..0x03ffffff";
    }
    if (pa - CP_LINK_RING_BASE + len > CP_LINK_RING_END - CP_LINK_RING_BASE) {
        return "part runs past the last CP ring page";
    }
    page_off = (uint32_t)((pa - CP_LINK_RING_BASE) &
                          (CP_LINK_PAGE_SIZE - 1));
    if (page_off + len > CP_LINK_PAGE_SIZE) {
        return "part crosses a 128 KiB ring page boundary";
    }
    for (i = 0; i < ARRAY_SIZE(cp_link_protected); i++) {
        uint32_t w = cp_link_protected[i].off;

        if (page_off < w + 4 && w < page_off + len) {
            return cp_link_protected[i].name;
        }
    }
    *off = page_off;
    return NULL;
}

/*
 * E9594 cp-link-dram-write=on (default off): an inbound WRITE of space CP_DRAM
 * is the data of an AP dw-edma bank-A queue-5 list (icdt.ko), which on silicon
 * lands in CP DRAM as posted PCIe writes.  The model writes exactly the bytes
 * of the frame at the frame's CP physical address and nothing else: no
 * register, interrupt, status or reply is touched (the CP is told only by the
 * AP guest's own doorbell, a BELL frame).  Accepted only when the property is
 * on, the frame has one part, the part lies in 0x1B800000..0x3FFFFFFF (the CP
 * memcfg2 window [I], E9249/E9552) and the whole span is RAM in the CP's own
 * address space (so cp-dram-window must back it); anything else fails the link
 * visibly with no byte written.  The state is file-scope, not in
 * CpLinkChardev, so no saved struct changes size.
 */
#define CP_LINK_DRAM_LOW   0x1B800000ULL
#define CP_LINK_DRAM_HIGH  0x40000000ULL
static struct {
    bool on;
    unsigned frames;
    uint64_t bytes;
} cp_link_dram;

static bool cp_link_apply_dram(CpLinkChardev *l, unsigned n, const uint64_t *pa,
                               const uint32_t *len, const uint8_t *data)
{
    MemoryRegion *mr;
    hwaddr xaddr, xlen = len[0];

    if (!cp_link_dram.on) {
        cp_link_fail(l, "WRITE space CP_DRAM while cp-link-dram-write is off");
        return false;
    }
    if (n != 1) {
        cp_link_fail(l, "WRITE space CP_DRAM must carry exactly one part");
        return false;
    }
    if (pa[0] < CP_LINK_DRAM_LOW || pa[0] >= CP_LINK_DRAM_HIGH ||
        len[0] > CP_LINK_DRAM_HIGH - pa[0]) {
        cp_link_failf(l, "WRITE space CP_DRAM PA 0x%" PRIx64 " len %u is outside "
                      "0x%llx..0x%llx", pa[0], len[0],
                      (unsigned long long)CP_LINK_DRAM_LOW,
                      (unsigned long long)(CP_LINK_DRAM_HIGH - 1));
        return false;
    }
    {
        RCU_READ_LOCK_GUARD();
        mr = address_space_translate(&address_space_memory, pa[0], &xaddr,
                                     &xlen, true, MEMTXATTRS_UNSPECIFIED);
        if (!memory_region_is_ram(mr) || xlen < len[0]) {
            cp_link_failf(l, "WRITE space CP_DRAM PA 0x%" PRIx64 " len %u is not "
                          "backed by RAM in one region (cp-dram-window off?)",
                          pa[0], len[0]);
            return false;
        }
    }
    if (address_space_write(&address_space_memory, pa[0],
                            MEMTXATTRS_UNSPECIFIED, data, len[0]) != MEMTX_OK) {
        cp_link_failf(l, "WRITE space CP_DRAM PA 0x%" PRIx64 " len %u: the "
                      "memory write failed", pa[0], len[0]);
        return false;
    }
    cp_link_dram.frames++;
    cp_link_dram.bytes += len[0];
    if (cp_link_dram.frames <= 16 || cp_link_dram.frames % 64 == 0) {
        char hex[3 * 16 + 1];
        unsigned j, shown = MIN(len[0], 16U);

        for (j = 0; j < shown; j++) {
            snprintf(hex + j * 3, 4, "%02x ", data[j]);
        }
        hex[shown * 3] = '\0';
        error_printf("a6700-cp-link: DRAM-WRITE #%u [PA 0x%" PRIx64 " len %u] "
                     "(%" PRIu64 " bytes in total) first %u bytes: %s\n",
                     cp_link_dram.frames, pa[0], len[0], cp_link_dram.bytes,
                     shown, hex);
    }
    return true;
}

/*
 * All-or-nothing application of an inbound WRITE: every part is validated
 * (space, bounds, protected words) before any byte is written.  CP_RING lands
 * in guest DRAM, AP lands in the model's peer shadow.
 */
static bool cp_link_apply_write(CpLinkChardev *l, unsigned space,
                                const uint8_t *p, size_t plen)
{
    uint64_t pa[CP_LINK_MAX_PARTS];
    uint32_t len[CP_LINK_MAX_PARTS];
    uint32_t data_len = 0;
    const uint8_t *data;
    unsigned i, n;

    if (plen < CP_LINK_WRITE_HDR) {
        cp_link_fail(l, "WRITE body is shorter than 8 bytes");
        return false;
    }
    n = p[1];
    if (p[2] || p[3] || p[4] || p[5] || p[6] || p[7]) {
        cp_link_fail(l, "WRITE reserved bytes are not zero");
        return false;
    }
    if (n < 1 || n > CP_LINK_MAX_PARTS ||
        plen < CP_LINK_WRITE_HDR + n * CP_LINK_PART_SIZE) {
        cp_link_fail(l, "WRITE part count or length is invalid");
        return false;
    }
    data = p + CP_LINK_WRITE_HDR + n * CP_LINK_PART_SIZE;
    for (i = 0; i < n; i++) {
        const uint8_t *e = p + CP_LINK_WRITE_HDR + i * CP_LINK_PART_SIZE;

        pa[i] = ldq_le_p(e);
        len[i] = ldl_le_p(e + 8);
        if (ldl_le_p(e + 12) != 0) {
            cp_link_fail(l, "WRITE part reserved word is not zero");
            return false;
        }
        if (len[i] == 0 || len[i] > CP_LINK_MAX_PAYLOAD ||
            data_len > CP_LINK_MAX_PAYLOAD - len[i]) {
            cp_link_fail(l, "WRITE part length is invalid");
            return false;
        }
        data_len += len[i];
    }
    if (CP_LINK_WRITE_HDR + n * CP_LINK_PART_SIZE + data_len != plen) {
        cp_link_fail(l, "WRITE declares parts that do not match its body");
        return false;
    }
    if (space == CP_LINK_SPACE_CP_DRAM) {
        return cp_link_apply_dram(l, n, pa, len, data);
    }
    if (space != CP_LINK_SPACE_CP_RING && space != CP_LINK_SPACE_AP) {
        cp_link_failf(l, "WRITE space %u is neither CP_RING nor the AP peer "
                      "page", space);
        return false;
    }
    if (space == CP_LINK_SPACE_AP && !l->dmac) {
        cp_link_fail(l, "WRITE into the peer shadow while cp-dmac-model is "
                     "off: there is no shadow to write");
        return false;
    }
    for (i = 0; i < n; i++) {
        if (space == CP_LINK_SPACE_CP_RING) {
            uint32_t off;
            const char *why = cp_link_cp_ring_off(pa[i], len[i], &off);

            if (why) {
                cp_link_failf(l, "WRITE PA 0x%" PRIx64 " len %u is refused: %s",
                              pa[i], len[i], why);
                return false;
            }
        } else if (pa[i] < CP_LINK_AP_PAGE_BASE ||
                   pa[i] >= CP_LINK_AP_PAGE_END ||
                   pa[i] - CP_LINK_AP_PAGE_BASE + len[i] >
                   CP_DMAC_PEER_SIZE) {
            cp_link_failf(l, "WRITE PA 0x%" PRIx64 " len %u is outside the "
                          "peer page set 0x%llx..0x%llx", pa[i], len[i],
                          (unsigned long long)CP_LINK_AP_PAGE_BASE,
                          (unsigned long long)(CP_LINK_AP_PAGE_END - 1));
            return false;
        }
    }
    for (i = 0; i < n; i++) {
        if (space == CP_LINK_SPACE_CP_RING) {
            address_space_rw(&address_space_memory, pa[i],
                             MEMTXATTRS_UNSPECIFIED, (void *)data, len[i],
                             true);
            if (cp_peer_pull.on && len[i] == 32) {
                cp_peer_pull_note(pa[i], data, l->writes_in + 1);
            }
        } else {
            memcpy(l->dmac->peer + (pa[i] - CP_LINK_AP_PAGE_BASE), data,
                   len[i]);
            l->shadow_writes++;
        }
        data += len[i];
    }
    l->writes_in++;
    {
        unsigned j;
        char hex[3 * 32 + 1];
        const uint8_t *first = p + CP_LINK_WRITE_HDR +
                               n * CP_LINK_PART_SIZE;
        unsigned shown = MIN(len[0], 32U);

        for (j = 0; j < shown; j++) {
            snprintf(hex + j * 3, 4, "%02x ", first[j]);
        }
        hex[shown * 3] = '\0';
        error_printf("a6700-cp-link: WRITE #%u space %s parts %u:",
                     l->writes_in,
                     space == CP_LINK_SPACE_CP_RING ? "CP_RING" : "AP(shadow)",
                     n);
        for (j = 0; j < n; j++) {
            error_printf(" [PA 0x%" PRIx64 " len %u]", pa[j], len[j]);
        }
        error_printf(" first %u bytes: %s\n", shown, hex);
    }
    return true;
}

/* Answer one READ_REQ from CP DRAM (CP_RING ring pages or CP_POOL). */
static void cp_link_serve_read(CpLinkChardev *l, const uint8_t *p,
                               uint32_t plen)
{
    uint8_t body[CP_LINK_READ_RESP_HDR + CP_LINK_MAX_PAYLOAD];
    uint8_t *data = body + CP_LINK_READ_RESP_HDR;
    uint32_t id, len;
    unsigned space;
    uint64_t pa;

    if (plen != CP_LINK_READ_REQ_SIZE) {
        cp_link_fail(l, "READ_REQ body is not 24 bytes");
        return;
    }
    id = ldl_le_p(p);
    space = p[4];
    if (p[5] || p[6] || p[7] || ldl_le_p(p + 20) != 0) {
        cp_link_fail(l, "READ_REQ reserved bytes are not zero");
        return;
    }
    pa = ldq_le_p(p + 8);
    len = ldl_le_p(p + 16);
    if (space != CP_LINK_SPACE_CP_RING && space != CP_LINK_SPACE_CP_POOL) {
        cp_link_failf(l, "READ_REQ space %u is neither CP_RING nor CP_POOL",
                      space);
        return;
    }
    if (len == 0 || len > CP_LINK_MAX_PAYLOAD - CP_LINK_READ_RESP_HDR) {
        cp_link_failf(l, "READ_REQ length %u is outside 1..%u", len,
                      CP_LINK_MAX_PAYLOAD - CP_LINK_READ_RESP_HDR);
        return;
    }
    if (space == CP_LINK_SPACE_CP_RING) {
        if (pa < CP_LINK_RING_BASE || pa >= CP_LINK_RING_END ||
            len > CP_LINK_RING_END - pa) {
            cp_link_failf(l, "READ_REQ PA 0x%" PRIx64 " len %u is outside the "
                          "CP ring pages", pa, len);
            return;
        }
    } else if (pa >= CP_LINK_DRAM_SIZE || len > CP_LINK_DRAM_SIZE - pa) {
        cp_link_failf(l, "READ_REQ PA 0x%" PRIx64 " len %u is outside CP DRAM",
                      pa, len);
        return;
    }
    address_space_rw(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, data,
                     len, false);
    stl_le_p(body + 0, id);
    stw_le_p(body + 4, 0);                     /* status 0 = ok */
    stw_le_p(body + 6, len);
    l->reads_served++;
    if (!cp_link_send(l, CP_LINK_F_READ_RESP, body,
                      CP_LINK_READ_RESP_HDR + len)) {
        error_printf("a6700-cp-link: READ_RESP id %u could not be sent; the "
                     "request is unanswered\n", id);
        return;
    }
    error_printf("a6700-cp-link: READ_REQ id %u space %u PA 0x%" PRIx64
                 " len %u -> READ_RESP #%u\n", id, space, pa, len,
                 l->reads_served);
}

/*
 * cp-link-peer-pull (E9422 section 4): serve a bank-B list the plan refused
 * by a READ_REQ in space AP_DRAM, only for an exact (src, len) of a recorded
 * AP request slot.  Returns false (the caller aborts as before) otherwise.
 */
static bool cp_peer_pull_try(CpDmac *s, unsigned q, uint64_t llp,
                             const char *plan_reason)
{
    CpLinkChardev *l = s->link;
    uint8_t body[CP_LINK_READ_REQ_SIZE];
    uint32_t entry[6], kind, len;
    uint64_t src, dst;
    unsigned i, n, k;
    int match = -1;

    if (llp >= CP_DMAC_LOCAL_SIZE || llp + 0x18ULL > CP_DMAC_LOCAL_SIZE) {
        return false;
    }
    address_space_rw(&address_space_memory, llp, MEMTXATTRS_UNSPECIFIED,
                     entry, 0x18, false);
    kind = entry[0];
    len = entry[1];
    src = (uint64_t)entry[2] | (uint64_t)entry[3] << 32;
    dst = (uint64_t)entry[4] | (uint64_t)entry[5] << 32;
    if (kind != 9) {
        error_printf("a6700-cp-peer-pull: REFUSE q %u: entry 0 kind %u is not "
                     "a single kind-9 entry; old abort follows\n", q, kind);
        cp_peer_pull.nomatch++;
        return false;
    }
    n = MIN(cp_peer_pull.nreq, (unsigned)CP_PEER_PULL_NREQ);
    for (i = 0; i < n; i++) {
        if (cp_peer_pull.req[i].addr == src && cp_peer_pull.req[i].len == len) {
            match = (int)i;
            break;
        }
    }
    if (match < 0) {
        cp_peer_pull.nomatch++;
        error_printf("a6700-cp-peer-pull: REFUSE q %u: src 0x%" PRIx64 " len "
                     "0x%x is not an AP request slot (%u recorded); old abort "
                     "follows (%s)\n", q, src, len, cp_peer_pull.nreq,
                     plan_reason);
        return false;
    }
    if (!cp_dmac_local_ok(dst, len)) {
        cp_peer_pull.nomatch++;
        error_printf("a6700-cp-peer-pull: REFUSE q %u: dst 0x%" PRIx64 " len "
                     "0x%x is not CP DRAM; old abort follows\n", q, dst, len);
        return false;
    }
    for (k = 0; k < ARRAY_SIZE(cp_dmac_protected); k++) {
        if (cp_dmac_ranges_overlap(dst, len, cp_dmac_protected[k].start,
                                   cp_dmac_protected[k].len)) {
            cp_peer_pull.nomatch++;
            error_printf("a6700-cp-peer-pull: REFUSE q %u: dst 0x%" PRIx64
                         " overlaps the guest-owned %s; old abort follows\n",
                         q, dst, cp_dmac_protected[k].name);
            return false;
        }
    }
    if (!l || !l->ready || l->failed) {
        error_printf("a6700-cp-peer-pull: REFUSE q %u: the link is not ready; "
                     "old abort follows\n", q);
        return false;
    }
    cp_peer_pull.next_id++;
    stl_le_p(body + 0, cp_peer_pull.next_id);
    body[4] = CP_LINK_SPACE_AP_DRAM;
    body[5] = body[6] = body[7] = 0;
    stq_le_p(body + 8, src);
    /* E9465 split: the first chunk only; cp_peer_pull_resp asks for the rest */
    stl_le_p(body + 16, MIN(len, CP_PEER_PULL_CHUNK));
    stl_le_p(body + 20, 0);
    cp_peer_pull_split.off = 0;
    if (len > CP_PEER_PULL_CHUNK) {
        cp_peer_pull_split.splits++;
        cp_peer_pull_split.chunks++;
        error_printf("a6700-cp-peer-pull: SPLIT id %u q %u: len 0x%x > 0x%x; "
                     "chunk 1 AP DRAM 0x%" PRIx64 " len 0x%x (split %u)\n",
                     cp_peer_pull.next_id, q, len, CP_PEER_PULL_CHUNK, src,
                     CP_PEER_PULL_CHUNK, cp_peer_pull_split.splits);
    }
    if (!cp_link_send(l, CP_LINK_F_READ_REQ, body, sizeof(body))) {
        error_printf("a6700-cp-peer-pull: REFUSE q %u: READ_REQ id %u could "
                     "not be sent; old abort follows\n", q,
                     cp_peer_pull.next_id);
        return false;
    }
    cp_peer_pull.busy = true;
    cp_peer_pull.id = cp_peer_pull.next_id;
    cp_peer_pull.q = q;
    cp_peer_pull.src = src;
    cp_peer_pull.dst = dst;
    cp_peer_pull.len = len;
    cp_peer_pull.issued++;
    error_printf("a6700-cp-peer-pull: REQUEST id %u bank B q %u: AP DRAM 0x%"
                 PRIx64 " len 0x%x -> CP 0x%" PRIx64 " (AP request #%u from "
                 "WRITE #%u slot 0x%08x); done bit %u and INTID 403 withheld "
                 "until READ_RESP (issued %u)\n", cp_peer_pull.id, q, src, len,
                 dst, (unsigned)match, cp_peer_pull.req[match].write_no,
                 cp_peer_pull.req[match].slot_pa, q, cp_peer_pull.issued);
    return true;
}

/* The AP's answer to the outstanding peer pull: copy, then done or abort. */
static void cp_peer_pull_resp(CpLinkChardev *l, const uint8_t *p,
                              uint32_t plen)
{
    CpDmac *s = l->dmac;
    uint32_t id, status, len;
    unsigned q;
    char *sha;

    if (plen < CP_LINK_READ_RESP_HDR) {
        cp_link_fail(l, "READ_RESP is shorter than 8 bytes");
        return;
    }
    id = ldl_le_p(p);
    status = lduw_le_p(p + 4);
    len = lduw_le_p(p + 6);
    if (len != plen - CP_LINK_READ_RESP_HDR) {
        cp_link_fail(l, "READ_RESP length does not match its body");
        return;
    }
    if (!s || !cp_peer_pull.busy || id != cp_peer_pull.id) {
        cp_link_failf(l, "READ_RESP id %u matches no outstanding peer pull "
                      "(outstanding %s id %u)", id,
                      cp_peer_pull.busy ? "yes" : "no", cp_peer_pull.id);
        return;
    }
    q = cp_peer_pull.q;
    cp_peer_pull.busy = false;
    sha = a6700_sha256_hex(p + 8, len);
    /* E9465 split: each chunk must carry exactly the requested sub-range */
    if (status != 0 ||
        len != MIN(cp_peer_pull.len - cp_peer_pull_split.off,
                   CP_PEER_PULL_CHUNK)) {
        cp_peer_pull.refused++;
        s->status[1] |= 1u << (16 + q);
        cp_dmac_update_irq(s);
        error_printf("a6700-cp-peer-pull: REFUSED id %u q %u: status %u len "
                     "%u (expected %u) sha256 %s; abort bit %u, status "
                     "0x%08x, INTID %d line %d (refused %u)\n", id, q, status,
                     len, cp_peer_pull.len, sha, 16 + q, s->status[1],
                     CP_DMAC_INTID, s->status[0] != 0 || s->status[1] != 0,
                     cp_peer_pull.refused);
        g_free(sha);
        return;
    }
    address_space_rw(&address_space_memory,
                     cp_peer_pull.dst + cp_peer_pull_split.off,
                     MEMTXATTRS_UNSPECIFIED, (void *)(p + 8), len, true);
    if (cp_peer_pull.len > CP_PEER_PULL_CHUNK) {
        uint8_t body[CP_LINK_READ_REQ_SIZE];
        uint32_t next;

        cp_peer_pull_split.off += len;
        if (cp_peer_pull_split.off < cp_peer_pull.len) {
            next = MIN(cp_peer_pull.len - cp_peer_pull_split.off,
                       CP_PEER_PULL_CHUNK);
            cp_peer_pull.next_id++;
            stl_le_p(body + 0, cp_peer_pull.next_id);
            body[4] = CP_LINK_SPACE_AP_DRAM;
            body[5] = body[6] = body[7] = 0;
            stq_le_p(body + 8, cp_peer_pull.src + cp_peer_pull_split.off);
            stl_le_p(body + 16, next);
            stl_le_p(body + 20, 0);
            if (!cp_link_send(l, CP_LINK_F_READ_REQ, body, sizeof(body))) {
                cp_peer_pull.refused++;
                s->status[1] |= 1u << (16 + q);
                cp_dmac_update_irq(s);
                error_printf("a6700-cp-peer-pull: SPLIT id %u q %u: next "
                             "READ_REQ could not be sent; abort bit %u\n",
                             cp_peer_pull.next_id, q, 16 + q);
                g_free(sha);
                return;
            }
            cp_peer_pull.busy = true;
            cp_peer_pull.id = cp_peer_pull.next_id;
            cp_peer_pull_split.chunks++;
            error_printf("a6700-cp-peer-pull: SPLIT id %u q %u: chunk sha256 "
                         "%s len 0x%x copied; next id %u AP DRAM 0x%" PRIx64
                         " len 0x%x (offset 0x%x of 0x%x)\n", id, q, sha, len,
                         cp_peer_pull.id,
                         cp_peer_pull.src + cp_peer_pull_split.off, next,
                         cp_peer_pull_split.off, cp_peer_pull.len);
            g_free(sha);
            return;
        }
        /* last chunk: report the whole pulled body, read back from CP DRAM */
        g_free(sha);
        {
            g_autofree uint8_t *all = g_malloc(cp_peer_pull.len);

            address_space_rw(&address_space_memory, cp_peer_pull.dst,
                             MEMTXATTRS_UNSPECIFIED, all, cp_peer_pull.len,
                             false);
            sha = a6700_sha256_hex(all,
                                              cp_peer_pull.len);
        }
        len = cp_peer_pull.len;
    }
    cp_peer_pull.done++;
    s->status[1] |= 1u << q;
    cp_dmac_update_irq(s);
    {
        char hex[3 * 16 + 1];
        uint8_t first[16];
        unsigned j, shown = MIN(len, 16U);

        address_space_rw(&address_space_memory, cp_peer_pull.dst,
                         MEMTXATTRS_UNSPECIFIED, first, shown, false);
        for (j = 0; j < shown; j++) {
            snprintf(hex + j * 3, 4, "%02x ", first[j]);
        }
        hex[shown * 3] = '\0';
        error_printf("a6700-cp-peer-pull: DONE #%u id %u q %u: AP DRAM 0x%"
                     PRIx64 " len 0x%x -> CP 0x%" PRIx64 " sha256 %s first "
                     "%u bytes: %s; done bit %u, status 0x%08x, INTID %d line "
                     "%d\n", cp_peer_pull.done, id, q, cp_peer_pull.src, len,
                     cp_peer_pull.dst, sha, shown, hex, q, s->status[1],
                     CP_DMAC_INTID, s->status[0] != 0 || s->status[1] != 0);
    }
    g_free(sha);
}

static void cp_link_bell_lower(void *opaque)
{
    struct CpLinkBellCtx *ctx = opaque;

    qemu_set_irq(ctx->l->bell[ctx->ch], 0);
}

static void cp_link_bell(CpLinkChardev *l, unsigned ch)
{
    l->bell_count[ch]++;
    if (cp_pc_sampler_on && cp_pc_fast_until < 0) {
        /* E9364 log only: a 1 ms sampler window after the first bell. */
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

        cp_pc_fast_until = now + 2000000000LL;
        timer_mod(cp_pc_timer, now + 1000000LL);
    }
    /*
     * One rising edge per BELL frame.  The line is held 1 ms of virtual time
     * so a level-configured input would also see it; the decoded contract is
     * edge (E9240 1.3), and nothing else raises this line.
     */
    qemu_set_irq(l->bell[ch], 1);
    timer_mod(l->bell_timer[ch],
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CP_LINK_BELL_HOLD_NS);
    l->bell_holds[ch]++;
    error_printf("a6700-cp-link: BELL ch %u -> INTID %u (GIC input line %u), "
                 "edge; bell %u on this line\n", ch,
                 ch == 0 ? CP_LINK_INTID_CH0 : CP_LINK_INTID_CH1,
                 ch == 0 ? CP_LINK_SPI_CH0 : CP_LINK_SPI_CH1,
                 l->bell_count[ch]);
}

static void cp_link_handle(CpLinkChardev *l, uint8_t type, uint16_t flags,
                           uint32_t sequence, const uint8_t *p, uint32_t plen)
{
    (void)flags;
    if (sequence != l->rx_seq) {
        cp_link_fail(l, "frame sequence is not the expected one");
        return;
    }
    l->rx_seq++;
    a6700_runctl_event_g("link-rx", A6700_RC_PROGRESS);

    if (type == CP_LINK_F_HELLO) {
        uint32_t role, max_payload;

        if (l->hello_sent || plen != 8) {
            cp_link_fail(l, "HELLO is repeated or malformed");
            return;
        }
        role = ldl_le_p(p);
        max_payload = ldl_le_p(p + 4);
        if (role != CP_LINK_ROLE_AP ||
            max_payload < CP_LINK_MIN_PAYLOAD ||
            max_payload > CP_LINK_MAX_PAYLOAD) {
            cp_link_fail(l, "HELLO role or payload bound is not accepted");
            return;
        }
        l->hello_sent = true;
        l->ready = true;
        error_printf("a6700-cp-link: handshake open (AP role, max payload "
                     "%u)\n", max_payload);
        return;
    }
    if (!l->ready) {
        cp_link_fail(l, "frame before the HELLO handshake");
        return;
    }
    switch (type) {
    case CP_LINK_F_ACK:
        if (plen != 8 || ldl_le_p(p) >= l->tx_seq) {
            cp_link_fail(l, "ACK is malformed or names an unsent sequence");
        }
        return;
    case CP_LINK_F_NACK:
        if (plen != 8) {
            cp_link_fail(l, "NACK is malformed");
            return;
        }
        error_printf("a6700-cp-link: peer NACK sequence %u reason %u; link "
                     "closed\n", ldl_le_p(p), lduw_le_p(p + 4));
        l->failed = true;
        return;
    case CP_LINK_F_ERROR:
        if (plen < 4 || lduw_le_p(p + 2) != plen - 4) {
            cp_link_fail(l, "ERROR is malformed");
            return;
        }
        error_printf("a6700-cp-link: peer ERROR %u: %.*s; link closed\n",
                     lduw_le_p(p), (int)(plen - 4), (const char *)(p + 4));
        l->failed = true;
        return;
    case CP_LINK_F_WRITE:
        if (plen < 2) {
            cp_link_fail(l, "WRITE body is shorter than 2 bytes");
            return;
        }
        cp_link_apply_write(l, p[0], p, plen);
        return;
    case CP_LINK_F_READ_REQ:
        cp_link_serve_read(l, p, plen);
        return;
    case CP_LINK_F_READ_RESP:
        if (cp_peer_pull.on) {
            cp_peer_pull_resp(l, p, plen);
            return;
        }
        cp_link_fail(l, "READ_RESP from the peer: this endpoint sends no "
                     "READ_REQ");
        return;
    case CP_LINK_F_BELL:
        if (plen != CP_LINK_BELL_SIZE || p[0] > 1 ||
            (p[1] != 1 && p[1] != 2) || p[2] > 1 || p[3] != 0) {
            cp_link_fail(l, "BELL body is invalid");
            return;
        }
        l->bells_in++;
        cp_link_bell(l, p[0]);
        return;
    default:
        cp_link_fail(l, "unknown frame type");
        return;
    }
}

/* A malformed or contradictory frame is terminal for this connection. */
static void cp_link_fail(CpLinkChardev *l, const char *why)
{
    if (l->failed) {
        return;
    }
    l->errors++;
    error_printf("a6700-cp-link: ERROR: %s (error %u); no further frame is "
                 "applied\n", why, l->errors);
    cp_link_send_error(l, why);
    l->failed = true;
    l->rx_len = 0;
}

static int cp_link_can_read(void *opaque)
{
    CpLinkChardev *l = opaque;

    return sizeof(l->rx) - l->rx_len;
}

static void cp_link_read(void *opaque, const uint8_t *buf, int size)
{
    CpLinkChardev *l = opaque;

    if (l->failed || size <= 0) {
        return;
    }
    if ((size_t)size > sizeof(l->rx) - l->rx_len) {
        cp_link_fail(l, "receive buffer overflow");
        return;
    }
    memcpy(l->rx + l->rx_len, buf, size);
    l->rx_len += size;

    while (!l->failed && l->rx_len >= CP_LINK_HEADER_SIZE) {
        const uint8_t *h = l->rx;
        uint16_t magic = lduw_le_p(h);
        uint8_t version = h[2];
        uint8_t type = h[3];
        uint16_t flags = lduw_le_p(h + 4);
        uint16_t header_len = lduw_le_p(h + 6);
        uint32_t sequence = ldl_le_p(h + 8);
        uint32_t payload_len = ldl_le_p(h + 12);
        size_t frame_len;

        if (magic != CP_LINK_MAGIC) {
            cp_link_fail(l, "frame magic is not 0x4C41");
            break;
        }
        if (version != CP_LINK_VERSION) {
            cp_link_fail(l, "frame version is not 1");
            break;
        }
        if (header_len != CP_LINK_HEADER_SIZE) {
            cp_link_fail(l, "frame header length is not 16");
            break;
        }
        if (flags & ~CP_LINK_FLAG_MASK) {
            cp_link_fail(l, "frame has unknown flag bits");
            break;
        }
        if (payload_len > CP_LINK_MAX_PAYLOAD) {
            cp_link_fail(l, "frame payload exceeds 4096 bytes");
            break;
        }
        frame_len = CP_LINK_HEADER_SIZE + payload_len;
        if (l->rx_len < frame_len) {
            break;                 /* wait for the rest of the frame */
        }
        cp_link_handle(l, type, flags, sequence,
                       l->rx + CP_LINK_HEADER_SIZE, payload_len);
        if (!l->failed && (flags & CP_LINK_FLAG_ACK_REQ) &&
            type != CP_LINK_F_ACK) {
            uint8_t ack[8];

            stl_le_p(ack + 0, sequence);
            stl_le_p(ack + 4, 0);
            cp_link_send(l, CP_LINK_F_ACK, ack, sizeof(ack));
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

static void cp_link_event(void *opaque, QEMUChrEvent event)
{
    CpLinkChardev *l = opaque;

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
            l->txq_len = 0;
        }
        l->tx_seq = 0;
        l->rx_seq = 0;
        l->nparts = 0;
        l->tx_len = 0;
        stl_le_p(hello + 0, CP_LINK_ROLE_CP);
        stl_le_p(hello + 4, CP_LINK_MAX_PAYLOAD);
        error_printf("a6700-cp-link: chardev opened; sending HELLO (CP role, "
                     "max payload %u)\n", CP_LINK_MAX_PAYLOAD);
        cp_link_send(l, CP_LINK_F_HELLO, hello, sizeof(hello));
    } else if (event == CHR_EVENT_CLOSED) {
        l->opened = false;
        l->ready = false;
        l->rx_len = 0;
        if (l->txq_len) {
            error_printf("a6700-cp-link: discarding %zu backlog bytes the peer "
                         "never took; the link is closed\n", l->txq_len);
            l->txq_len = 0;
        }
        error_printf("a6700-cp-link: chardev closed; the peer is no longer "
                     "ready\n");
    }
}

/*
 * Queue one bank-A copy as a WRITE part (space AP, PA 0x403f80000 + offset).
 * A part that cannot be represented in one frame is refused visibly; the copy
 * the model already made stays in its own shadow.
 */
static void cp_link_publish(CpLinkChardev *l, uint32_t off,
                            const uint8_t *bytes, uint32_t len)
{
    if (!l->ready || l->failed) {
        error_printf("a6700-cp-link: bank-A publish of %u bytes while the peer "
                     "is not ready; no frame is sent (the copy stays in the "
                     "model shadow)\n", len);
        return;
    }
    if (l->nparts >= CP_LINK_MAX_PARTS || len > CP_LINK_MAX_PAYLOAD - l->tx_len) {
        error_printf("a6700-cp-link: bank-A publish of %u bytes does not fit "
                     "one WRITE frame (%u parts, %zu bytes buffered); refused "
                     "and not published\n", len, l->nparts, l->tx_len);
        return;
    }
    l->part_pa[l->nparts] = CP_LINK_AP_PAGE_BASE + off;
    l->part_len[l->nparts] = len;
    memcpy(l->tx_data + l->tx_len, bytes, len);
    l->tx_len += len;
    l->nparts++;
}

static bool cp_link_publish_flush(CpLinkChardev *l)
{
    uint8_t body[CP_LINK_MAX_PAYLOAD];
    uint32_t body_len;
    bool ok = true;
    unsigned i;

    if (l->nparts == 0) {
        return true;
    }
    body_len = CP_LINK_WRITE_HDR + l->nparts * CP_LINK_PART_SIZE + l->tx_len;
    body[0] = CP_LINK_SPACE_AP;
    body[1] = l->nparts;
    memset(body + 2, 0, CP_LINK_WRITE_HDR - 2);
    for (i = 0; i < l->nparts; i++) {
        uint8_t *e = body + CP_LINK_WRITE_HDR + i * CP_LINK_PART_SIZE;

        stq_le_p(e, l->part_pa[i]);
        stl_le_p(e + 8, l->part_len[i]);
        stl_le_p(e + 12, 0);
    }
    memcpy(body + CP_LINK_WRITE_HDR + l->nparts * CP_LINK_PART_SIZE,
           l->tx_data, l->tx_len);
    if (cp_link_send(l, CP_LINK_F_WRITE, body, body_len)) {
        l->writes_out++;
        error_printf("a6700-cp-link: WRITE #%u to the peer: %u parts, %zu "
                     "data bytes\n", l->writes_out, l->nparts, l->tx_len);
        for (i = 0; i < l->nparts; i++) {
            error_printf("a6700-cp-link:   part %u PA 0x%" PRIx64 " len %u\n",
                         i, l->part_pa[i], l->part_len[i]);
        }
    } else {
        ok = false;
    }
    l->nparts = 0;
    l->tx_len = 0;
    return ok;
}

/*
 * M5c (cp-link-bell-out): the CP rings the AP through the P18.3 (channel 0) /
 * P18.2 (channel 1) output latch, one read-and-invert toggle per call of
 * 0xBD2380 (E9407 3.1; call sites 0x55E8EC, 0x55FC52, 0x560478).  Mirror of the
 * AP's E9376 wire: every level change of the pin sends one link BELL frame
 * {ch, kind 1, level 1}; the AP raises P17.4 / INTID 92 on receipt.  A change
 * while the peer is not ready is counted and dropped, never queued.
 */
typedef struct CpLinkBellOutWire {
    CpLinkChardev *l;
    unsigned ch;
    unsigned sent, dropped;
    int last;
} CpLinkBellOutWire;

static void cp_link_bell_out_wire(void *opaque, int n, int level)
{
    CpLinkBellOutWire *w = opaque;
    uint8_t body[CP_LINK_BELL_SIZE] = { w->ch, 1, 1, 0 };

    if (!!level == w->last) {
        return;
    }
    w->last = !!level;
    if (!cp_link_send(w->l, CP_LINK_F_BELL, body, sizeof(body))) {
        w->dropped++;
        error_printf("a6700-cp-link: CP doorbell P18.%u -> %d with the peer "
                     "not ready: no BELL (dropped %u)\n", w->ch ? 2 : 3,
                     level, w->dropped);
        return;
    }
    w->sent++;
    error_printf("a6700-cp-link: CP doorbell P18.%u -> %d: BELL ch %u -> peer "
                 "(sent %u)\n", w->ch ? 2 : 3, level, w->ch, w->sent);
}

static CpLinkChardev *cp_link_chardev_create(const char *id, CpDmac *dmac,
                                             qemu_irq bell0, qemu_irq bell1)
{
    CpLinkChardev *l = g_new0(CpLinkChardev, 1);
    Chardev *chr = qemu_chr_find(id);
    Error *err = NULL;

    if (!chr) {
        error_report("cp-link=%s: no chardev with that id (add -chardev "
                     "...,id=%s)", id, id);
        exit(1);
    }
    l->dmac = dmac;
    /*
     * The pair: the link owns the peer shadow through l->dmac, and the DMAC
     * routes its bank-A copies to the link through dmac->link.  Without this
     * second assignment the copy path's "s->link" checks never pass and
     * cp_link_publish is never reached (E9280 section 11).  dmac is NULL when
     * cp-dmac-model is off, so the default configuration keeps link NULL.
     */
    if (dmac) {
        dmac->link = l;
    }
    l->bell[0] = bell0;
    l->bell[1] = bell1;
    if (!qemu_chr_fe_init(&l->chr, chr, &err)) {
        error_report_err(err);
        exit(1);
    }
    qemu_chr_fe_set_handlers(&l->chr, cp_link_can_read, cp_link_read,
                             cp_link_event, NULL, l, NULL, true);
    l->tx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_link_txq_tick, l);
    l->bell_ctx[0].l = l;
    l->bell_ctx[0].ch = 0;
    l->bell_ctx[1].l = l;
    l->bell_ctx[1].ch = 1;
    l->bell_timer[0] = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_link_bell_lower,
                                    &l->bell_ctx[0]);
    l->bell_timer[1] = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_link_bell_lower,
                                    &l->bell_ctx[1]);
    error_printf("a6700-cp-link: typed link backend on chardev '%s' "
                 "(HELLO role CP, WRITE/READ_REQ/READ_RESP/BELL/ERROR)\n", id);
    return l;
}

/*
 * E9413 pair snapshots (cp-link-snap=on).  The endpoint may be saved only while the link is
 * quiescent: open and ready, not failed, no partial inbound frame, no outbound backlog and no
 * half-built WRITE batch.  Anything else refuses the save (the migration blocker of the
 * default configuration, applied per save instead of per machine).  The harness checks the
 * frame-level side (sequence numbers equal on both ends, nothing held in the bridge, no READ_REQ
 * outstanding) before it asks for the save.
 */
#define CP_LINK_SNAP_MARKER 0x43504c4bU   /* "CPLK" */

static const char *cp_link_quiescent(CpLinkChardev *l)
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
    if (cp_peer_pull.on && cp_peer_pull.busy) {
        return "a peer pull waits for its READ_RESP";
    }
    return NULL;
}

static int cp_link_snap_pre_save(void *opaque)
{
    CpLinkChardev *l = opaque;
    const char *why = cp_link_quiescent(l);

    if (why) {
        error_report("a6700-cp-link: refusing the snapshot: %s (tx_seq %u rx_seq %u "
                     "rx_len %zu txq_len %zu nparts %u)", why, l->tx_seq, l->rx_seq,
                     l->rx_len, l->txq_len, l->nparts);
        return -EINVAL;
    }
    l->snap_marker = CP_LINK_SNAP_MARKER;
    return 0;
}

static int cp_link_snap_post_load(void *opaque, int version_id)
{
    CpLinkChardev *l = opaque;

    if (l->snap_marker != CP_LINK_SNAP_MARKER) {
        error_report("a6700-cp-link: snapshot control word 0x%08x is not 0x%08x; refusing "
                     "the load", l->snap_marker, CP_LINK_SNAP_MARKER);
        return -EINVAL;
    }
    l->resume = true;    /* the next CHR_EVENT_OPENED reconnects, no HELLO */
    return 0;
}

static const VMStateDescription vmstate_cp_link_ctl = {
    .name = "cp-link-ctl",
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = cp_link_snap_pre_save,
    .post_load = cp_link_snap_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(snap_marker, CpLinkChardev),
        VMSTATE_END_OF_LIST()
    }
};

static void cp_link_snap_register(CpLinkChardev *l)
{
    /* the control section first: its pre_save refuses before any link byte is written */
    A6700SnapBlob *b;

    vmstate_register(NULL, 0, &vmstate_cp_link_ctl, l);
    b = a6700_snap_register("cp-link", 0, l, sizeof(*l));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpLinkChardev, chr));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpLinkChardev, dmac));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpLinkChardev, bell));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpLinkChardev, tx_timer));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpLinkChardev, bell_timer));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpLinkChardev, bell_ctx));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpLinkChardev, opened));   /* the live connection */
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpLinkChardev, snap));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpLinkChardev, resume));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpLinkChardev, snap_marker));
    a6700_snap_timer(b, l->tx_timer);
    a6700_snap_timer(b, l->bell_timer[0]);
    a6700_snap_timer(b, l->bell_timer[1]);
    l->snap = true;
}

/* Read-only machine property cp-link-status (QMP qom-get): one JSON object for the harness. */
static char *cp_link_status_json(CpLinkChardev *l)
{
    const char *why;

    if (!l) {
        return g_strdup("{\"link\":false}");
    }
    why = cp_link_quiescent(l);
    return g_strdup_printf("{\"link\":true,\"snap\":%s,\"opened\":%s,\"ready\":%s,"
                           "\"failed\":%s,\"tx_seq\":%u,\"rx_seq\":%u,\"rx_len\":%zu,"
                           "\"txq_len\":%zu,\"nparts\":%u,\"resume\":%s,\"writes_in\":%u,"
                           "\"writes_out\":%u,\"reads_served\":%u,\"bells_in\":%u,"
                           "\"quiescent\":%s,\"why\":\"%s\"}",
                           l->snap ? "true" : "false", l->opened ? "true" : "false",
                           l->ready ? "true" : "false", l->failed ? "true" : "false",
                           l->tx_seq, l->rx_seq, l->rx_len, l->txq_len, l->nparts,
                           l->resume ? "true" : "false", l->writes_in, l->writes_out,
                           l->reads_served, l->bells_in, why ? "false" : "true",
                           why ? why : "");
}

/*
 * [A] One CpResetCtx per CPU: the reset PC is CP_ENTRY on the default AArch32
 * path and the loader link base on cp-loader-exec. The reset hook is the only
 * place the board sets the start PC; the loader's own eret sets the rest.
 */
typedef struct CpResetCtx {
    ARMCPU *cpu;
    uint64_t pc;
} CpResetCtx;

static void cp_reset(void *opaque)
{
    CpResetCtx *ctx = opaque;

    /* CPU reset (registered earlier) left EL3/SVC mode, IRQ/FIQ masked, MMU off. */
    cpu_set_pc(CPU(ctx->cpu), ctx->pc);
}

/*
 * Cortex-A53/A57 CPUECTLR (mrrc/mcrr p15, 1, c15). The a15 model lacks it; this
 * constant-zero stand-in (as QEMU's own a57 entry) lets the SMPEN set/readback run.
 */
static const ARMCPRegInfo cp_ectlr = {
    .name = "CPUECTLR", .state = ARM_CP_STATE_AA32, .cp = 15, .opc1 = 1,
    .crm = 15, .access = PL1_RW, .type = ARM_CP_CONST | ARM_CP_64BIT,
    .resetvalue = 0,
};

static bool cp_range_inside(hwaddr addr, size_t len, hwaddr base, uint64_t size)
{
    uint64_t end;

    if (addr < base || addr > base + size || len > base + size - addr) {
        return false;
    }
    end = addr + len;
    return end <= base + size && end >= addr;
}

static bool cp_preload_target_ok(hwaddr addr, size_t len, bool loader)
{
    for (size_t i = 0; i < ARRAY_SIZE(cp_ram); i++) {
        if (cp_range_inside(addr, len, cp_ram[i].base, cp_ram[i].size)) {
            return true;
        }
    }
    if (loader) {
        for (size_t i = 0; i < ARRAY_SIZE(cp_loader_ram); i++) {
            if (cp_range_inside(addr, len, cp_loader_ram[i].base,
                                cp_loader_ram[i].size)) {
                return true;
            }
        }
    }
    return false;
}

/*
 * Opt-in loader-state preload: semicolon-separated ADDR=PATH entries. A target
 * inside the CP image (for example the resource/window tables) is patched into
 * the image buffer before the image ROM blob is registered, because QEMU
 * rejects two overlapping ROM regions. Every other target becomes a reset-time
 * blob after the image and Backup loaders. The target must be inside cp_ram, or
 * inside cp_loader_ram with cp-loader=on; anything else is refused before QEMU
 * starts, never mapped silently.
 */
typedef struct CpPreload {
    hwaddr addr;
    uint8_t *data;
    size_t len;
    bool image_patch;
} CpPreload;

static void cp_preload_free(gpointer opaque)
{
    CpPreload *p = opaque;

    g_free(p->data);
    g_free(p);
}

static GPtrArray *cp_parse_preloads(SonyA6700CpState *s)
{
    GPtrArray *out = g_ptr_array_new_with_free_func(cp_preload_free);
    gchar **items;

    if (!s->preload) {
        return out;
    }
    items = g_strsplit(s->preload, ";", -1);
    for (guint i = 0; items[i]; i++) {
        char *item = items[i];
        char *eq, *end;
        unsigned long long addr;
        gchar *data;
        gsize len;
        GError *err = NULL;
        CpPreload *p;

        if (*item == '\0') {
            continue;
        }
        eq = strchr(item, '=');
        if (!eq) {
            error_report("sony-a6700-cp: cp-preload entry needs ADDR=PATH: %s",
                         item);
            exit(1);
        }
        *eq = '\0';
        errno = 0;
        addr = g_ascii_strtoull(item, &end, 0);
        if (errno || end == item || *end || addr > UINT32_MAX) {
            error_report("sony-a6700-cp: cp-preload bad address: %s", item);
            exit(1);
        }
        if (!g_file_get_contents(eq + 1, &data, &len, &err)) {
            error_report("sony-a6700-cp: cannot read %s: %s", eq + 1,
                         err->message);
            exit(1);
        }
        if (len == 0 || !cp_preload_target_ok(addr, len, s->loader)) {
            error_report("sony-a6700-cp: cp-preload 0x%llx+0x%zx is outside "
                         "mapped RAM (cp-loader=%s)", addr, len,
                         s->loader ? "on" : "off");
            exit(1);
        }
        p = g_new0(CpPreload, 1);
        p->addr = addr;
        p->data = (uint8_t *)data;
        p->len = len;
        g_ptr_array_add(out, p);
    }
    g_strfreev(items);
    return out;
}

/*
 * E9605 owner decision (2026-12-08): pure hardware models are default ON and
 * switchable with =off; stand-ins, probes, debug and boot-mode alternatives stay
 * opt-in.  A defaulted option whose prerequisite is absent stays inert with one
 * visible line; an explicit =on without its prerequisite still refuses.
 */
enum {
    CP_DEFON_BELL_OUT = 1u << 0,
    CP_DEFON_PEER_PULL = 1u << 1,
    CP_DEFON_PEER_PULL_SPLIT = 1u << 2,
    CP_DEFON_DRAM_WRITE = 1u << 3,
    CP_DEFON_VPH_SYNC = 1u << 4,
    CP_DEFON_VPH_PNL_FRAME = 1u << 5,
    CP_DEFON_VPH_LINE_FRAME = 1u << 6,
};
#define CP_DEFON2_SIO_WINDOW (1ull << 0)
#define CP_DEFON2_SIO_XFER (1ull << 1)
#define CP_DEFON2_SIO_PEER_BONOBO (1ull << 2)

static void cp_defon_resolve(SonyA6700CpState *s)
{
    bool link = s->cp_link && *s->cp_link;
    GString *inert = g_string_new("");

#define CP_DEFON_DROP(cond, flag, bit, name)                                 \
    do {                                                                     \
        if ((cond) && s->flag && !(s->defon_explicit & (bit))) {             \
            s->flag = false;                                                 \
            g_string_append(inert, " " name);                                \
        }                                                                    \
    } while (0)

    CP_DEFON_DROP(!link, cp_link_bell_out, CP_DEFON_BELL_OUT, "cp-link-bell-out");
    CP_DEFON_DROP(!link || !s->dmac_model, cp_link_peer_pull, CP_DEFON_PEER_PULL,
                  "cp-link-peer-pull");
    CP_DEFON_DROP(!s->cp_link_peer_pull, cp_link_peer_pull_split,
                  CP_DEFON_PEER_PULL_SPLIT, "cp-link-peer-pull-split");
    CP_DEFON_DROP(!link, cp_link_dram_write, CP_DEFON_DRAM_WRITE, "cp-link-dram-write");
    CP_DEFON_DROP(!s->vph_window, vph_sync, CP_DEFON_VPH_SYNC, "cp-vph-sync");
    /* After cp-vph-sync: the frame counter rides on its VPH_PNL pulse; a diagnostic pulse on input 15 owns it. */
    CP_DEFON_DROP(!s->vph_sync || s->evr_diag_input == CP_VPF_INPUT, vph_pnl_frame,
                  CP_DEFON_VPH_PNL_FRAME, "cp-vph-pnl-frame");
    /* After cp-vph-sync: the VPH_LINE frame counter rides on the same tick, gated on its own enable. */
    CP_DEFON_DROP(!s->vph_sync || s->evr_diag_input == CP_VLF_INPUT, vph_line_frame,
                  CP_DEFON_VPH_LINE_FRAME, "cp-vph-line-frame");
#define CP_DEFON2_DROP(cond, flag, bit, name)                                \
    do {                                                                     \
        if ((cond) && s->flag && !(s->defon2_explicit & (bit))) {            \
            s->flag = false;                                                 \
            g_string_append(inert, " " name);                                \
        }                                                                    \
    } while (0)
    CP_DEFON2_DROP(!s->cp_sio_window, cp_sio_xfer, CP_DEFON2_SIO_XFER, "cp-sio-xfer");
    CP_DEFON2_DROP(!s->cp_sio_xfer, cp_sio_peer_bonobo, CP_DEFON2_SIO_PEER_BONOBO, "cp-sio-peer-bonobo");
#undef CP_DEFON2_DROP
#undef CP_DEFON_DROP
    if (inert->len) {
        error_printf("sony-a6700-cp: default-on options inert (prerequisite absent, "
                     "not set explicitly):%s\n", inert->str);
    }
    g_string_free(inert, true);
}

static void sony_a6700_cp_init_body(MachineState *machine);

/*
 * E9789 co-sim front media contract. Models the CP-side front-board media
 * input edge that real hardware gives the board monitor when a card is
 * present at power-on. At guest front_media_ms after CP init the machine
 * writes the bytes an hardware input writer would leave behind:
 *   slot 6 of the front event slots (0x16B2150 + 6*0x10, E9787/E9788):
 *     +0x00 pending = 1, +0x03 route-B guard = 1, +0x0D event state = 1;
 *   route-B media buffer 0x10BA3B0 + 0x10..0x13 = {EnFlag RM2, rm1,
 *   rm2 port_state 1, rm3} (E9453 field names, same values as the AP-side
 *   LOOKAHEAD stand-in {02 00 00 02 00 02 00} notify).
 * From there everything is real firmware: Board_Monitor_Task 0xBFC908 ->
 * Board_Dispatch_Route_B 0xBFC644 -> Front_Media_Event_Handler 0xBFABAA ->
 * Front_Media_Notify_Send 0xBFACAC -> AP qid 0x8028017C. The arming setter
 * and the input-state writer are [U] in cpapp-b.bin (E9788), so this
 * contract stands in for the hardware side only; it never fabricates
 * AP-side behaviour and is not an AP-issued command.
 */
static void cp_front_media_fire(void *opaque)
{
    SonyA6700CpState *s = opaque;
    uint8_t one = 1;
    static const uint8_t media[4] = { 0x02, 0x00, 0x02, 0x00 };

    if (s->front_media_fired) {
        return;
    }
    s->front_media_fired = true;
    address_space_rw(&address_space_memory, 0x16B21B0,
                     MEMTXATTRS_UNSPECIFIED, &one, 1, true);
    address_space_rw(&address_space_memory, 0x16B21B3,
                     MEMTXATTRS_UNSPECIFIED, &one, 1, true);
    address_space_rw(&address_space_memory, 0x16B21BD,
                     MEMTXATTRS_UNSPECIFIED, &one, 1, true);
    address_space_rw(&address_space_memory, 0x10BA3C0,
                     MEMTXATTRS_UNSPECIFIED, (uint8_t *)media, sizeof(media), true);
    error_printf("a6700-cp: front media contract (E9789): slot 6 armed "
                 "(pending 0x16B21B0=1, route-B guard 0x16B21B3=1, event state "
                 "0x16B21BD=1) and media fields {02 00 02 00} (EnFlag RM2, rm2 "
                 "port_state 1) at 0x10BA3C0; firmware path 0xBFC908 -> "
                 "0xBFC644 -> 0xBFABAA -> 0xBFACAC -> AP qid 0x8028017C\n");
}

/*
 * E9813 standin-wake-cmd: OPT-IN STAND-IN, NOT A HARDWARE MODEL, NOT FIRMWARE
 * BEHAVIOUR.  Default off; no preset or rung sets it.  The daemon-wake
 * producer is proven absent from this firmware generation (E9810/E9812,
 * claim C9422), and playbook section 2c item 4 sanctions an opt-in stand-in:
 * at guest standin_wake_ms after init the model fabricates ONE AP command
 * slot on the CP ring, exactly in the shape the live E9572 receipts show for
 * real AP requests:
 *   - the 20-byte body {word0 = 1, 0, 0, 0, 0} into the model peer shadow at
 *     standin_wake_body_off (word0 = 1 is the CA display-wake id: dispatcher
 *     case 1 -> wake slot 0x731F68, E9809);
 *   - a 32-byte slot in guest DRAM at the position the consumer scan
 *     computes (E9815): the live ring tail at page+0x2004 is read, n =
 *     tail+1 is taken (tail >= 62 and the wrap edge are refused, E9240
 *     rule 5), and the descriptor is placed at HIGH_head + (((n<<2) &
 *     0x7FFFE0) | (n&7)) << 5 - the slot formula of the scan 0xBD25AE,
 *     verified against the E9572 AP-write log (f(51/52/53) = the logged
 *     0x3f83860/880/8a0).  The descriptor is {+0 u64 = 0x8_03F8xxxx peer
 *     operand of the body (C15 form, so the bank-B list reads the shadow
 *     locally, no READ_REQ), +8 u32 len = 0x14, +0xC u32 dst = 0x901502C7
 *     (board command queue), +0x10 u32 src = 0 ([A], the wake family does
 *     not reply), byte +20 = 1 (slot flag)};
 *   - the tail word at page+0x2004 advanced to n and the flag at page
 *     +0x3CE8 published 1 - the AP producer shape of E9240 section 5.4.
 *     Slot first, then tail/flag: the consumer only acts after the
 *     doorbell, so the burst order cannot race;
 *   - the BELL line (INTID 290 ch 0 / 289 ch 1), the same notification a
 *     real slot write raises.
 * Everything after that is guest code: ISR -> ring scan -> DMAC bank-B local
 * shadow read -> receive thread 0x55F42C alloc+post -> dispatcher 0x234768
 * case 1 -> wake slot 0x731F68 -> Display_Info_Msg_Send 0x73218C -> queue
 * 0x902804B6 -> Board_Daemon_Task 0x58FD94 wakes through its own osal path.
 * The message format is [O] from the receiver decodes (E9801/E9802/E9809,
 * E9572 receipts); the trigger and timing are [A].  A rung saved with this
 * option on belongs to a stand-in lineage and no claim about firmware
 * behaviour may rest on it alone.
 */
static void cp_standin_wake_bell_lower(void *opaque)
{
    qemu_set_irq(*(qemu_irq *)opaque, 0);
}

static void cp_standin_wake_fire(void *opaque)
{
    SonyA6700CpState *s = opaque;
    CpDmac *dmac = s->cp_dmac_ref;
    uint32_t body[5] = { 1, 0, 0, 0, 0 };
    uint64_t operand = (8ULL << 32) | (CP_LINK_RING_BASE + s->standin_wake_body_off);
    uint8_t slot[32];
    uint64_t slot_pa;
    uint32_t head = 0, tail = 0, n = 0, flag = 1;
    const char *tag = s->standin_wake_tag ? s->standin_wake_tag : "E9815";

    if (s->standin_wake_fired) {
        return;
    }
    s->standin_wake_fired = true;
    if (!dmac || !dmac->peer) {
        error_printf("a6700-cp: standin-wake-cmd FIRED but the DMAC shadow is "
                     "missing; nothing was written\n");
        return;
    }
    memcpy(dmac->peer + s->standin_wake_body_off, body, sizeof(body));
    memset(slot, 0, sizeof(slot));
    stn_le_p(slot, 8, operand);
    stl_le_p(slot + 8, 0x14);
    stl_le_p(slot + 12, 0x901502C7);
    stl_le_p(slot + 16, 0);
    slot[20] = 1;

    if (s->standin_wake_slot_pa) {
        /* Legacy E9813 diagnostic placement: fixed PA, the tail is NOT
         * advanced and the flag is NOT published, so delivery cannot
         * succeed (the E9813 negative result); kept only to reproduce the
         * E9813 receipt shape. */
        address_space_rw(&address_space_memory, s->standin_wake_slot_pa,
                         MEMTXATTRS_UNSPECIFIED, slot, sizeof(slot), true);
        if (s->standin_wake_irq) {
            qemu_set_irq(s->standin_wake_irq, 1);
            timer_mod(s->standin_wake_hold,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      CP_LINK_BELL_HOLD_NS);
        }
        error_printf("a6700-cp: standin-wake-cmd [STAND-IN, E9813 legacy "
                     "diagnostic]: slot at fixed CP PA 0x%x, tail not "
                     "advanced, delivery cannot succeed (E9813)\n",
                     s->standin_wake_slot_pa);
        return;
    }

    /* E9815: ring idx 0 is tail-driven (E9240 section 5.4).  The consumer
     * scan 0xBD25AE reads head = [page+0x2000], tail = [page+0x2004] and
     * computes slot = HIGH_head + (((n<<2) & 0x7FFFE0) | (n&7)) << 5 with
     * n = head+1; the producer advances the tail and writes the slot at
     * the new tail index.  Read the live words and place exactly where
     * the scan looks. */
    address_space_rw(&address_space_memory, CP_LINK_RING_BASE + 0x2000,
                     MEMTXATTRS_UNSPECIFIED, &head, sizeof(head), false);
    address_space_rw(&address_space_memory, CP_LINK_RING_BASE + 0x2004,
                     MEMTXATTRS_UNSPECIFIED, &tail, sizeof(tail), false);
    if (head != tail) {
        error_printf("a6700-cp: standin-wake-cmd [STAND-IN]: ring idx 0 is "
                     "not idle at fire time (head %u != tail %u); injecting "
                     "at the producer position anyway\n", head, tail);
    }
    if (tail >= 62) {
        error_printf("a6700-cp: standin-wake-cmd [STAND-IN]: live tail %u is "
                     "outside the protocol range 0..61; refusing (E9240 "
                     "rule 5: a jumping tail is refused, not wrapped)\n",
                     tail);
        return;
    }
    n = tail + 1;
    if (n >= 62) {
        error_printf("a6700-cp: standin-wake-cmd [STAND-IN]: ring wrap edge "
                     "(tail %u -> n %u; f(0) would hit the head word); "
                     "refusing\n", tail, n);
        return;
    }
    slot_pa = (uint64_t)CP_LINK_RING_BASE + 0x2000 +
              (((((uint32_t)n << 2) & 0x7FFFE0u) | (n & 7u)) << 5);
    address_space_rw(&address_space_memory, slot_pa,
                     MEMTXATTRS_UNSPECIFIED, slot, sizeof(slot), true);
    address_space_rw(&address_space_memory, CP_LINK_RING_BASE + 0x2004,
                     MEMTXATTRS_UNSPECIFIED, &n, sizeof(n), true);
    address_space_rw(&address_space_memory, CP_LINK_RING_BASE + 0x3CE8,
                     MEMTXATTRS_UNSPECIFIED, &flag, sizeof(flag), true);
    /* The same GIC line a BELL raises, held 1 ms like the link endpoint
     * (edge- and level-configured inputs both see exactly one event). */
    if (s->standin_wake_irq) {
        qemu_set_irq(s->standin_wake_irq, 1);
        timer_mod(s->standin_wake_hold, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  CP_LINK_BELL_HOLD_NS);
    }
    error_printf("a6700-cp: standin-wake-cmd [STAND-IN, %s]: live tail %u "
                 "-> n %u, slot at CP PA 0x%" PRIx64 " {len 0x14, dst "
                 "0x901502C7, src 0, flag 1}, tail advanced to %u, flag "
                 "+0x3CE8 published, body {1,0,0,0,0} at shadow off 0x%x "
                 "(operand 0x%" PRIx64 "), doorbell %s raised; expected "
                 "guest path: scan f(%u) -> receive thread -> dispatcher "
                 "case 1 -> wake slot 0x731F68 -> B6 -> daemon 0x58FD94\n",
                 tag, tail, n, slot_pa, n, s->standin_wake_body_off, operand,
                 s->standin_wake_irq ? "line" : "MISSING (no GIC line)", n);
}

/*
 * A log-only window (backlog CP-02/CP-03 pattern, "like the AP catch-all"): QEMU's
 * unimplemented-device ops -- reads answer zero and are logged under LOG_UNIMP,
 * writes are dropped and logged.  Mapped at priority -100, above the cp.unmapped
 * catch-all (-1000) so the fail-closed catch-all still wins everywhere else, and
 * below every modelled device (priority 0).
 */
static void cp_add_logonly_window(const char *name, hwaddr base, hwaddr size)
{
    DeviceState *dev = qdev_new(TYPE_UNIMPLEMENTED_DEVICE);

    qdev_prop_set_string(dev, "name", name);
    qdev_prop_set_uint64(dev, "size", size);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, base, -100);
}

/*
 * E9817 standin-wake-cmd2: SECOND opt-in stand-in fire.  At guest
 * standin_wake_ms2 the model re-arms the wake-guard byte pair the B7
 * receiver 0x731962 writes on a successful poll ([0x01A17846] = 1 and
 * [0x01A17847] = 1, E9816 decode [O]) and then re-enters the E9815
 * tail-driven producer for ONE more slot.  The vcom peer that would post
 * B7 on real hardware is absent in co-sim (E9811/E9812), so the re-arm
 * forces the state the missing producer would produce (playbook section
 * 2c item 1's forcing, inside the item 4 stand-in lineage): timing is
 * [A], format is [O].  Requires standin-wake-cmd (the first fire) and
 * compute mode (slot PA 0); rejected at init otherwise.  A rung saved
 * with this option on is stand-in lineage.
 */
static void cp_standin_wake_fire2(void *opaque)
{
    SonyA6700CpState *s = opaque;
    uint8_t one = 1;

    if (s->standin_wake_fired2) {
        return;
    }
    s->standin_wake_fired2 = true;
    /* Byte writes exactly like the receiver's strb #1 (E9816 decode);
     * CP bus PA, verified by the E9809 rung read. */
    address_space_rw(&address_space_memory, 0x01A17846,
                     MEMTXATTRS_UNSPECIFIED, &one, sizeof(one), true);
    address_space_rw(&address_space_memory, 0x01A17847,
                     MEMTXATTRS_UNSPECIFIED, &one, sizeof(one), true);
    if (s->standin_wake_rewind) {
        /* E9821 (E9820 decode [O]): the wake-slot handler 0x731F68 writes
         * the display descriptor index [0x016EFDDB] 2 -> 3 (0x731F7A) after
         * its first wake, so CA id-1 routes to the default handler 0x730D80
         * afterwards.  Restore the row the wake family lives in (row 2). */
        uint8_t ddb = 2;
        address_space_rw(&address_space_memory, 0x016EFDDB,
                         MEMTXATTRS_UNSPECIFIED, &ddb, sizeof(ddb), true);
        error_printf("a6700-cp: standin-wake-rewind [STAND-IN, E9821]: "
                     "descriptor index 0x016EFDDB rewound to 2\n");
    }
    error_printf("a6700-cp: standin-wake-cmd2 [STAND-IN, E9817]: guard "
                 "0x01A17846/0x01A17847 re-armed to 1 (the B7 receiver "
                 "0x731962 success shape, E9816 decode), firing the "
                 "second ring slot\n");
    /* Re-enter the E9815 producer verbatim: clear its one-shot latch.
     * Legacy fixed-PA mode is rejected at init with cmd2, so the
     * re-entry always takes the compute path. */
    s->standin_wake_fired = false;
    s->standin_wake_tag = "E9817";
    cp_standin_wake_fire(s);
    s->standin_wake_tag = NULL;
}

/* plan AF parallel-time (file-scope cp_parallel_time, copied to the core flag a6700_parallel_time at init) */
static bool cp_parallel_time = true;

/*
 * cp-isp: a 64 KiB CamCore container is storage below the modelled pages, so it is mapped only while the
 * models that own its pages are on; otherwise their first access stays unmapped (fail-closed).
 */
static bool cp_isp_container_owned(const SonyA6700CpState *s, hwaddr base)
{
    switch (base) {
    case 0xF3400000ULL:
        return s->camtdl_window;
    case 0xF3480000ULL:
        return s->f348_window;
    case 0xF3410000ULL:
        return cp_camcore && s->aif_window;
    case 0xF3510000ULL:
        return cp_camcore && s->aif_window2;
    case 0xF3C10000ULL:
        return cp_camcore && s->aif_family >= 1;
    case 0xF3820000ULL:
        return cp_camcore && s->aif_family >= 2 && s->camtdl_ports >= 2;
    case 0xF3920000ULL:
        return cp_camcore && s->aif_family >= 3;
    case 0xF3C20000ULL:
        return cp_camcore && s->aif_family >= 4;
    case 0xF3830000ULL:
        return cp_camcore && s->aif_family >= 5;
    case 0xF3930000ULL:
        return cp_camcore && s->aif_family >= 6;
    case 0xF3C30000ULL:
        return cp_camcore && s->aif_family >= 7;
    case 0xF3A20000ULL:
        return cp_camcore && s->tdlaif_ports >= 2;
    default:
        return cp_camcore;
    }
}

static void sony_a6700_cp_init(MachineState *machine)
{
    a6700_parallel_time = cp_parallel_time;   /* plan AF: before the vCPUs are created */
    a6700_models_apply(OBJECT(machine));    /* P-004 E1: models=none before the defaults resolve */
    cp_defon_resolve(SONY_A6700_CP_MACHINE(machine));
    cp_scene_open();            /* a missing or wrong cp-scene-file ends the start */
    sony_a6700_cp_init_body(machine);
}

static void sony_a6700_cp_init_body(MachineState *machine)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *catchall = g_new0(MemoryRegion, 1);
    DeviceState *gic = qdev_new(gic_class_name());
    SysBusDevice *gicbus = SYS_BUS_DEVICE(gic);
    DeviceState *timer;
    DeviceState *gpio;
    GError *err = NULL;
    GPtrArray *preloads;
    MemoryRegion *low_dram = NULL;
    CpDmac *dmac = NULL;
    uint8_t *data;
    gsize len;

    /*
     * cp-loader-exec is the AArch64 loader stage: cortex-a53 cores with
     * EL3/EL2, reset at the loader_spi.bin base. It needs the cp-loader
     * windows (the loader image, its tables and MIS live in 0xFE0...).
     *
     * Core count: every core resets at 0xFE049000 and the loader itself
     * decides what each one does from MPIDR (x19 = core id):
     *   - core 0 builds the EL3 tables, enables its MMU, writes the release
     *     mailbox at 0xFE005000 (byte +0x1c+cpu = 0 ready, word +0xc+4*cpu =
     *     entry) and runs the boot sequence;
     *   - cores 1..3 mark their own byte 0xFF and wait in the poll stub at
     *     0xFE0494C0 for that byte to read 0, then branch to the release word.
     * The loader releases twice: 0xFE049000 during the core-0 prologue (the
     * secondaries re-enter and park) and 0xFE0494F8 at the cpapp hand-off
     * (they eret to 0x00108000). cp-cores=1 is allowed and still reaches the
     * eret, but cpapp's four-slot boot-step barrier at 0x019E9614 can then
     * never complete; cp-cores=2..4 is the documented multi-core contract
     * [A]. The default (off) path keeps cortex-a15, no EL3/EL2 and CP_ENTRY.
     */
    if (s->loader_exec) {
        if (!s->loader) {
            error_report("sony-a6700-cp: cp-loader-exec=on requires cp-loader=on");
            exit(1);
        }
        machine->cpu_type = ARM_CPU_TYPE_NAME("cortex-a53");
    }
    if (cp_bootrom_on(s) && !s->loader_exec) {
        error_report("sony-a6700-cp: cp-bootrom needs cp-loader-exec=on (AArch64 EL3 cores, "
                     "loader eSRAM)");
        exit(1);
    }
    if (cp_scu_bootmode && !cp_scu_straps) {
        /* E6700005: with cp-scu-straps=off +0xF10 is plain storage, so cp-bootmode would be inert */
        error_report("sony-a6700-cp: cp-bootmode=0x%x needs cp-scu-straps=on (the read-only "
                     "BOOTMODE strap)", cp_scu_bootmode);
        exit(1);
    }
    if (s->spi0_slave && !s->loader_exec) {
        error_report("sony-a6700-cp: cp-spi0-slave needs cp-loader-exec=on (SPI0 exists only in "
                     "the loader stage map)");
        exit(1);
    }
    if (((s->spi0_link && *s->spi0_link) || (s->spi0_req && *s->spi0_req) ||
         (s->spi0_ack && *s->spi0_ack)) && !s->spi0_slave) {
        error_report("sony-a6700-cp: cp-spi0-link/-req/-ack need cp-spi0-slave=on");
        exit(1);
    }
    if (s->spi0_link && *s->spi0_link && !cp_scu_straps) {
        /* merge E6700003 + E6700005: the link's CP_BOOTMODE follow sets the read-only strap */
        error_report("sony-a6700-cp: cp-spi0-link needs cp-scu-straps=on (the AP CP_BOOTMODE "
                     "write sets the read-only BOOTMODE strap bit 2)");
        exit(1);
    }
    if (cp_spi0_boundary_apply && !(s->spi0_slave && s->spi0_link && *s->spi0_link && s->tb.quantum_ns)) {
        /* plan P.1: a defaulted option without its prerequisite is inert (one line); explicit is refused */
        if (cp_spi0_boundary_explicit) {
            error_report("sony-a6700-cp: spi0-boundary-apply=on needs cp-spi0-slave, cp-spi0-link and "
                         "timebase-quantum-ns (plan P.1)");
            exit(1);
        }
        if (s->spi0_slave) {
            error_printf("sony-a6700-cp: default-on options inert (prerequisite absent, not set "
                         "explicitly): spi0-boundary-apply\n");
        }
        cp_spi0_boundary_apply = false;
    }
    if (cp_spi0_boundary_apply && !cp_reset_hold) {
        /* plan P.1: cp-reset-hold=off resumes the CP from the SCU path (vm_start) without the launcher's cont */
        error_report("sony-a6700-cp: spi0-boundary-apply=on needs cp-reset-hold=on (set "
                     "spi0-boundary-apply=off with cp-reset-hold=off)");
        exit(1);
    }
    /* plan Q: defaulted options whose prerequisite is absent are inert (one line); explicit ones refuse */
    if (cp_pcie_prsnt_net && !(s->spi0_slave && s->spi0_link && *s->spi0_link && cp_spi0_boundary_apply)) {
        if (cp_pcie_prsnt_explicit) {
            error_report("sony-a6700-cp: pcie-prsnt-net=on needs cp-spi0-slave, cp-spi0-link and "
                         "spi0-boundary-apply (plan Q.1)");
            exit(1);
        }
        if (s->spi0_slave) {
            error_printf("sony-a6700-cp: default-on options inert (prerequisite absent, not set "
                         "explicitly): pcie-prsnt-net\n");
        }
        cp_pcie_prsnt_net = false;
    }
    if (cp_pcie_mem_link && !(s->spi0_slave && s->spi0_link && *s->spi0_link && cp_spi0_boundary_apply &&
                              cp_pcie_b_alias)) {
        if (cp_pcie_mem_explicit) {
            error_report("sony-a6700-cp: pcie-mem-link=on needs cp-spi0-slave, cp-spi0-link, "
                         "spi0-boundary-apply and cp-pcie-b-alias (plan Q.3)");
            exit(1);
        }
        if (s->spi0_slave) {
            error_printf("sony-a6700-cp: default-on options inert (prerequisite absent, not set "
                         "explicitly): pcie-mem-link\n");
        }
        cp_pcie_mem_link = false;
    }
    if (s->pcie_ep && !s->loader_exec) {
        error_report("sony-a6700-cp: cp-pcie-ep=respond requires cp-loader-exec=on "
                     "(the handshake belongs to the loader stage)");
        exit(1);
    }

    /*
     * plan AI adam (default on): the Adam cores need the OSPI slave (cp-ospi-model) and icount.
     * MTTCG claims one TCG context per vCPU, sized from -smp (= cp-cores), so the two Adam vCPUs
     * fit only in the single-thread round-robin of -icount. A defaulted option whose prerequisite
     * is absent stays inert (one line); an explicit one refuses. With adam on, adam-stub and
     * cp-ospi-nor (other Adam or CS0 slaves) refuse: set adam=off to use them.
     */
    if (cp_adam_model && !(s->ospi_model && icount_enabled())) {
        if (cp_adam_model_explicit) {
            error_report("sony-a6700-cp: adam=on needs cp-ospi-model=on and -icount (plan AI)");
            exit(1);
        }
        error_printf("sony-a6700-cp: default-on options inert (prerequisite absent, not set "
                     "explicitly): adam\n");
        cp_adam_model = false;
    }
    if (cp_adam_model && s->cp_cores + 2 > CP_ADAM_PT_MAX_CPUS) {
        error_report("sony-a6700-cp: adam=on needs cp-cores + 2 <= %d (PT_MAX_CPUS, plan AI)",
                     CP_ADAM_PT_MAX_CPUS);
        exit(1);
    }
    if (cp_adam_model && (s->adam_stub || s->ospi_nor)) {
        error_report("sony-a6700-cp: adam=on excludes adam-stub and cp-ospi-nor (one Adam slave "
                     "per run; set adam=off)");
        exit(1);
    }

    /* TCG sizes its per-thread contexts from -smp, so it must equal cp-cores. */
    if (machine->smp.cpus != s->cp_cores) {
        error_report("sony-a6700-cp: -smp %u must equal cp-cores %u",
                     machine->smp.cpus, s->cp_cores);
        exit(1);
    }
    qdev_prop_set_uint32(gic, "revision", 2);
    qdev_prop_set_uint32(gic, "num-cpu", s->cp_cores);
    qdev_prop_set_uint32(gic, "num-irq", CP_NUM_SPI + GIC_INTERNAL);
    /*
     * [A] The GIC stays non-security-extended in both modes: no loader-stage
     * access to 0xF13A1000 is measured yet, so enabling the GICv2 security
     * extensions with EL3 would add an unmeasured contract.
     */
    qdev_prop_set_bit(gic, "has-security-extensions", false);
    sysbus_realize_and_unref(gicbus, &error_fatal);
    sysbus_mmio_map(gicbus, 0, CP_GIC_DIST);
    sysbus_mmio_map(gicbus, 1, CP_GIC_CPU);

    /*
     * [A] The CP uses the same PBL timer layout as the AP (ctrl +0x0, flags +0x4,
     * 0xF1042000 + ch*0x1000, word accesses; 16 channels cover the code's ch <= 8).
     * Same IP block on the CP LSI is assumed, not proven. The registered
     * a6700-timer type is reused by name. The compare-match IRQ is wired only with
     * cp-timer-irq=on (CP_TIMER_INTID0 above); the default keeps the timer as plain
     * storage with no compare event, which is what every pre-E9224 receipt shows.
     */
    timer = qdev_new("a6700-timer");
    if (s->timer_irq) {
        qdev_prop_set_bit(timer, "compare-irq", true);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(timer), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(timer), 0, 0xF1042000ULL);
    if (s->timer_irq) {
        /*
         * [O] INTIDs from the image's static INTNO table (CP_TIMER_INTID0 above).
         * This is a delivery contract only: the counter, the ctrl/compare
         * programming and the ISR are the guest's. No clock rate, tick period or
         * ADC conversion is implied.
         */
        for (uint32_t i = 0; i < CP_TIMER_NIRQ; i++) {
            sysbus_connect_irq(SYS_BUS_DEVICE(timer), i,
                               qdev_get_gpio_in(gic, CP_TIMER_SPI0 + i));
        }
    }

    /*
     * TCG refuses aarch64=off on cortex-a53; the AArch32-only a15 is used on the
     * default path. QEMU builds MPIDR with Aff0 = cpu_index (8 cores per cluster),
     * which is the core number the image reads from CP15. All cores start at
     * 0x108000 together: [A] the real release mechanism is unknown. On
     * cp-loader-exec the cortex-a53 cores start in EL3 at 0xFE049000 and reach
     * cpapp only through the loader's own mailbox release and eret.
     */
    if (cp_pcie_b_alias) {
        /*
         * plan Q.2 (cp-pcie-b-alias, default on): the CPUs' view is sysmem (priority 0) plus, below it, the RAM
         * aliases at 0xB_0000_0000 + base (cp_pcie_b_alias_add).  Only the CPUs link this view, as plan L does
         * for the AP; sysmem and the other masters keep their decode.  The view spans 1 TiB, so 0xB_xxxxxxxx is in it.
         */
        MemoryRegion *cpu_all = g_new0(MemoryRegion, 1);

        cp_pcie_b_view = g_new0(MemoryRegion, 1);
        memory_region_init(cp_pcie_b_view, NULL, "cp.cpu-view", 1ULL << 40);
        memory_region_init_alias(cpu_all, NULL, "cp.cpu-view-all", sysmem, 0, 1ULL << 40);
        memory_region_add_subregion_overlap(cp_pcie_b_view, 0, cpu_all, 0);
        error_printf("sony-a6700-cp: cp-pcie-b-alias: CPUs see the RAM below 4 GiB at 0xB_0000_0000 + base "
                     "(plan Q.2, CPU view only)\n");
    }
    for (uint32_t i = 0; i < s->cp_cores; i++) {
        Object *cpuobj = object_new(machine->cpu_type);
        DeviceState *cpudev = DEVICE(cpuobj);
        int ppibase = CP_NUM_SPI + i * GIC_INTERNAL + GIC_NR_SGIS;
        CpResetCtx *rctx = g_new0(CpResetCtx, 1);

        object_property_set_bool(cpuobj, "has_el3", s->loader_exec, &error_fatal);
        object_property_set_bool(cpuobj, "has_el2", s->loader_exec, &error_fatal);
        if (!s->loader_exec) {
            /* AArch32 SVC on the default path. */
            define_one_arm_cp_reg(ARM_CPU(cpuobj), &cp_ectlr);
        }
        object_property_set_int(cpuobj, "reset-cbar", CP_GIC_CBAR, &error_fatal);
        /*
         * [I] 2 MHz: the image stores 0x1E8480 at 0x625104..0x625114 and 0x6252B4
         * (not shown to be written to CNTFRQ); the main machine also uses 2 MHz.
         * [O] The loader writes the same 0x1E8480 to CNTFRQ_EL0.
         */
        object_property_set_int(cpuobj, "cntfrq", 2000000, &error_fatal);
        if (cp_bootrom_on(s)) {
            /*
             * E6700003: the reset vector base the ROM's own RVBAR_EL3 read returns [W upstream
             * bootrom/README.md: the Cetus ROM base 0xFFFF0000 was found via RVBAR_EL3]; the
             * cp_reset handler below starts the cores at the same address.
             */
            object_property_set_int(cpuobj, "rvbar", CP_BOOTROM_BASE, &error_fatal);
        }
        if (cp_pcie_b_view) {
            object_property_set_link(cpuobj, "memory", OBJECT(cp_pcie_b_view), &error_abort);   /* plan Q.2 */
        }
        qdev_realize(cpudev, NULL, &error_fatal);
        if (cp_tlb_retention) {
            a6700_tlbret_enable(ARM_CPU(cpuobj));   /* plan V: AArch64 walks only (cp-loader-exec) */
        }
        sysbus_connect_irq(gicbus, i, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(gicbus, i + s->cp_cores,
                           qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
        /* Usual a15 PPI numbering (as QEMU virt). */
        qdev_connect_gpio_out(cpudev, GTIMER_PHYS, qdev_get_gpio_in(gic, ppibase + 14));
        qdev_connect_gpio_out(cpudev, GTIMER_VIRT, qdev_get_gpio_in(gic, ppibase + 11));
        qdev_connect_gpio_out(cpudev, GTIMER_HYP, qdev_get_gpio_in(gic, ppibase + 10));
        qdev_connect_gpio_out(cpudev, GTIMER_SEC, qdev_get_gpio_in(gic, ppibase + 13));
        rctx->cpu = ARM_CPU(cpuobj);
        rctx->pc = cp_bootrom_on(s) ? CP_BOOTROM_BASE
                   : s->loader_exec ? CP_LOADER_ENTRY : CP_ENTRY;
        cp_core_reset_pc = rctx->pc;
        qemu_register_reset(cp_reset, rctx);
    }

    cp_mmio.stop = s->mmio_stop;
    cp_mmio.trace = s->mmio_trace;
    memory_region_init_io(catchall, NULL, &cp_unmapped_ops, NULL, "cp.unmapped",
                          4 * GiB);
    memory_region_add_subregion_overlap(sysmem, 0, catchall, -1000);

    for (size_t i = 0; i < ARRAY_SIZE(cp_ram); i++) {
        MemoryRegion *mr;

        if (i == 3 && s->cp_memcfg4_device) {
            continue; /* CP-03: the log-only window below replaces the RAM row. */
        }
        mr = g_new0(MemoryRegion, 1);

        memory_region_init_ram(mr, NULL, cp_ram[i].name, cp_ram[i].size,
                               &error_fatal);
        memory_region_add_subregion(sysmem, cp_ram[i].base, mr);
        cp_pcie_b_alias_add(cp_ram[i].base, mr, cp_ram[i].size, 0);   /* plan Q.2 */
        if (i == 0) {
            low_dram = mr;
        }
    }
    if (s->cp_dram_ext) {
        /*
         * [A] (E9358, log-decoded) cp-dram-window=on: the window table row 1 (image VA 0xCD0980,
         * src 0x8_00000000, dst 0, len 0x80000000) backs PA [0, 0x80000000) as RAM, but the
         * model backs only cp.dram [0, 0x10000000). The CP's clear (memset at 0x612934 called
         * from 0x46DB50) runs past 0x10000000 to 0x10FFFFFC and its writes fall into the
         * catch-all. This adds the [0x10000000, 0x80000000) span as RAM at overlap priority -1,
         * so the existing regions keep their attributes and the catch-all is overridden only in
         * the gap (cp.memcfg2 at 0x1B800000 is kept).
         */
        MemoryRegion *ext = g_new0(MemoryRegion, 1);

        memory_region_init_ram(ext, NULL, "cp.dram-window", 0x70000000ULL, &error_fatal);
        memory_region_add_subregion_overlap(sysmem, 0x10000000ULL, ext, -1);
        cp_pcie_b_alias_add(0x10000000ULL, ext, 0x70000000ULL, -1);   /* plan Q.2 */
    }
    if (s->cp_memcfg4_device) {
        /*
         * [O] CP-03 (cp_mmu_live.md section 3): 0xD4000000..0xDFFFFFFF is Device,
         * XN, privileged RW live -- not cached normal memory.  The [A] RAM mapping
         * (cp.memcfg4) is replaced by a log-only window: reads answer zero and are
         * logged, writes are dropped and logged, like the a6700-soc catch-all.
         * The firmware makes no read of this window today (backlog impact note),
         * so no run-visible change; =off restores the [A] RAM row.
         */
        cp_add_logonly_window("cp.memcfg4-dev", 0xD4000000ULL, 0x0C000000ULL);
    }
    if (s->cp_live_windows) {
        /*
         * [O] CP-02 (cp_mmu_live.md section 3 item 2): the live CP MMU maps
         * 0xC0000000..0xC7FFFFFF (128 MiB WB), 0xC8000000..0xCFFFFFFF (128 MiB
         * Device) and 0xD0000000..0xD3FFFFFF (64 MiB RO Device).  The WB span is
         * RAM like the other DRAM rows; the Device span and the RO Device span are
         * log-only windows (reads zero, writes dropped and logged).  The RO span's
         * writes are the fail-closed trap: they never take effect and every one is
         * logged, so a run reveals firmware writing a read-only window.  =off
         * leaves all three fail-closed unmapped (the pre-CP-02 behaviour).
         */
        MemoryRegion *wb = g_new0(MemoryRegion, 1);

        memory_region_init_ram(wb, NULL, "cp.win-c000-wb", 0x08000000ULL,
                               &error_fatal);
        memory_region_add_subregion(sysmem, 0xC0000000ULL, wb);
        cp_pcie_b_alias_add(0xC0000000ULL, wb, 0x08000000ULL, 0);   /* plan Q.2 */
        cp_add_logonly_window("cp.win-c800-dev", 0xC8000000ULL, 0x08000000ULL);
        cp_add_logonly_window("cp.win-d000-ro", 0xD0000000ULL, 0x04000000ULL);
    }
    if (s->loader_exec) {
        /*
         * [O] The loader's EL3 tables map 0x8_00000000 (its stage-1 descriptor
         * list at file 0x2950 lists 0x800000000..0x800200000 and
         * 0x800200000..0x805000000), and the sequence touches 0x8_00107F00 and
         * 0x8_03E210FC. Both fall inside the first 256 MiB, so one alias of
         * cp_ram[0]'s head covers them; an access above 0x8_0FFFFFFF therefore
         * stays unmapped and is not silently answered.
         */
        MemoryRegion *alias = g_new0(MemoryRegion, 1);

        memory_region_init_alias(alias, NULL, "cp.dram-alias", low_dram, 0,
                                 CP_DRAM_ALIAS_SIZE);
        memory_region_add_subregion(sysmem, CP_DRAM_ALIAS, alias);
    }
    if (s->loader) {
        for (size_t i = 0; i < ARRAY_SIZE(cp_loader_ram); i++) {
            MemoryRegion *mr = g_new0(MemoryRegion, 1);

            memory_region_init_ram(mr, NULL, cp_loader_ram[i].name,
                                   cp_loader_ram[i].size, &error_fatal);
            memory_region_add_subregion(sysmem, cp_loader_ram[i].base, mr);
            cp_pcie_b_alias_add(cp_loader_ram[i].base, mr, cp_loader_ram[i].size, 0);   /* plan Q.2 */
        }
    }
    if (cp_bootrom_on(s)) {
        cp_bootrom_map(s, sysmem);
    }

    /* [A] SCU at the main machine's 0xF1388000 (RESET(4) SET/CLR seen at 0x344/0x348). */
    cp_create_regs(sysmem, "cp-scu", 0xF1388000, 0x1000, true);
    if (cp_ddrc_cmd && !cp_ddr_phy) {
        /* plan W.1: cp-ddrc-cmd runs on the DDRC block of cp-ddr-phy; a defaulted option is inert (one line) */
        if (cp_ddrc_cmd_explicit) {
            error_report("sony-a6700-cp: cp-ddrc-cmd=on needs cp-ddr-phy=on (plan W.1)");
            exit(1);
        }
        error_printf("sony-a6700-cp: default-on options inert (prerequisite absent, not set "
                     "explicitly): cp-ddrc-cmd\n");
        cp_ddrc_cmd = false;
    }
    if (cp_ddr_phy) {
        /* cp-ddr-phy (a6700-ddr.c): DDRC 0xF105A000 (+latches, +0x2CC seed), PHY and eFuse */
        cp_create_regs(sysmem, "cp-ddrc", A6700_DDRC_BASE, A6700_DDRC_SIZE, false);
        a6700_ddr_phy_map(true, cp_ddrc_cmd);   /* plan W.1.2/W.1.3: this PHY's SREF tail and +0x9F0 */
        a6700_efuse_map(true);
        if (cp_ddrc_cmd) {
            /*
             * plan W.1.4: the CP DDRC command state as its own E9413 blob. No pointer fields (no keep
             * ranges); registered only with cp-ddrc-cmd on (F-054), so cp-ddrc-cmd=off keeps the old layout.
             */
            a6700_snap_register("a6700-cp-ddrc-cmd", (int)(A6700_DDRC_BASE >> 12), &cp_ddrc_cmd_st,
                                sizeof(cp_ddrc_cmd_st));
        }
    }
    /*
     * [O] Clock/reset controller at 0xF5400000..0xF540FFFF. The accessors
     * 0xb55434..0xb554d8 read/write [0xF5400000 + 0|4|8 + off] and copy the value
     * into the shadow at 0x19C1FF4; the switch tables of 0x51ec50 / 0x51f2b0 enable
     * one module with bits 1, 4, 0x10 at +off and 1, 4 at +off+0x800 (offsets up to
     * ~0xEF0), and 0xb58572 read-modify-writes the control words at +0x8000..+0x8048.
     * Plain storage is [A]: no clock, reset or power sequence is modelled.
     */
    cp_create_regs(sysmem, "cp-clk", 0xF5400000, 0x10000, false);
    /*
     * [O] 0xF5410000..0xF5411FFF is the CP's main pipeline/register block (1228
     * static references over 678 functions; config words +0x808..+0xAF8 and
     * +0x1000..+0x164C are read-modify-written, e.g. 0x52c310/0x52c450, and the
     * selector at +0x1000 is written with 2/3 by 0xb7f32a). Plain storage is [A]:
     * no pipeline runs and no status bit is produced here.
     */
    {
        MemoryRegion *pipe_mr = cp_create_regs(sysmem, "cp-pipe", CP_MTG_PIPE_BASE, 0x2000, false);

        cp_mtg_status_on = s->mtg_status;     /* E9607: read-side derivation of 0xF5410800 bit 28 */
        if (s->mtg_recv_period_ns && !s->mtg_recv_tick) {
            error_report("sony-a6700-cp: cp-mtg-recv-period-ns needs cp-mtg-recv-tick=on");
            exit(1);
        }
        if (s->mtg_recv_tick) {
            cp_mtg_recv_create(container_of(pipe_mr, CpRegs, mr), gic, s->mtg_recv_period_ns);
        }
        if (s->vfxmix) {
            cp_vfx_create(sysmem, container_of(pipe_mr, CpRegs, mr), gic);
        }
        if (s->cp_panel) {
            if (!s->vph_sync || !s->cp_vph_ext_window) {
                error_printf("sony-a6700-cp: cp-panel=on inert: needs cp-vph-sync and cp-vph-ext-window\n");
            } else {
                cp_panel_create();
            }
        }
        if (s->evr_diag_input >= 0 && (!s->vph_sync || !s->evr_diag_period_ns)) {
            error_report("sony-a6700-cp: cp-evr-diag-pulse (DIAGNOSTIC STAND-IN) needs "
                         "cp-vph-sync=on (its status path) and cp-evr-diag-period-ns");
            exit(1);
        }
        if (s->vph_pnl_frame && !s->vph_sync) {
            error_report("sony-a6700-cp: cp-vph-pnl-frame needs cp-vph-sync=on (its VPH_PNL pulse "
                         "and unit-2 status path)");
            exit(1);
        }
        if (s->vph_pnl_frame && s->evr_diag_input == CP_VPF_INPUT) {
            error_report("sony-a6700-cp: cp-vph-pnl-frame and cp-evr-diag-pulse=%d both drive "
                         "unit-2 input %d; use one", CP_VPF_INPUT, CP_VPF_INPUT);
            exit(1);
        }
        if (s->vph_line_frame && !s->vph_sync) {
            error_report("sony-a6700-cp: cp-vph-line-frame needs cp-vph-sync=on (its tick and "
                         "unit-2 status path)");
            exit(1);
        }
        if (s->vph_line_frame && s->evr_diag_input == CP_VLF_INPUT) {
            error_report("sony-a6700-cp: cp-vph-line-frame and cp-evr-diag-pulse=%d both drive "
                         "unit-2 input %d; use one", CP_VLF_INPUT, CP_VLF_INPUT);
            exit(1);
        }
        if (s->vph_sync) {
            if (!s->vph_window) {
                error_report("sony-a6700-cp: cp-vph-sync needs cp-vph-window=on (the sync ISRs "
                             "write the +0x38 marker of the VPH block)");
                exit(1);
            }
            cp_vph_sync_pending_pipe = container_of(pipe_mr, CpRegs, mr);
        }
        if (s->camv_sync) {
            cp_camv_pending_pipe = container_of(pipe_mr, CpRegs, mr);
        }
        if (s->mtg_ref_tick) {  /* E9770 (opt-in until verified) */
            cp_mtg_ref_create(container_of(pipe_mr, CpRegs, mr), gic);
        }
    }
    /*
     * [A] Watchdog at 0xF1052000 (ctrl +0x0, timeout +0x4, counter +0x8, key +0xC,
     * status +0x10; decoded from 0x626EE0..0x626FE8): plain stored values, size
     * 0x1000 assumed. WDT EXPIRY/RESET IS NOT MODELLED: a CP or firmware hang
     * never triggers a watchdog reset here (known fidelity gap).
     */
    cp_create_regs(sysmem, "cp-wdt", 0xF1052000, 0x1000, false);
    /*
     * [A] PCIe PHY at 0xF11C0000 as plain stored values. The real PHY size
     * is unknown (the code uses offsets up to 0x20274); 0x40000 is assumed.
     * NOT modelled: PHY link-up or any hardware-set status bit, so a poll on
     * such a bit will spin.
     *
     * [A] The PCIe DMAC window at 0xF6780000 stays plain stored values (4
     * KiB, DesignWare-eDMA-like [I]) unless the opt-in cp-dmac-model below
     * replaces it with the E9239 C1-C16 contract (the CpDmac block): with
     * the model off the window is byte-identical to the E9228 receipts, no
     * DMA start/completion is answered and INTID 403 stays unwired, so a
     * poll on a hardware-set status bit will spin.
     */
    cp_create_regs(sysmem, "cp-pcie-phy", 0xF11C0000, 0x40000, false);
    if (s->dmac_model) {
        dmac = cp_create_dmac_model(sysmem, qdev_get_gpio_in(gic, CP_DMAC_SPI));
        SONY_A6700_CP_MACHINE(machine)->cp_dmac_ref = dmac;
    } else {
        cp_create_regs(sysmem, "cp-pcie-dmac", 0xF6780000, 0x1000, false);
    }
    if (s->pc_sample) {
        cp_pc_sample_start(s->pc_sample_probe, s->pc_sample_window);
    }
    if (s->rr_slice_ns) {
        cp_rr_slice_start(s->rr_slice_ns);
    }
    a6700_spin = (A6700Spin){ 0xbd1774, 0x5f976c, 0x33f015e76fc64821ULL };    /* the RTOS delay loop: a fifth of all TBs */
    a6700_timebase_start(&s->tb, "sony-a6700-cp");
    a6700_runctl_start(&s->rc, "sony-a6700-cp");
    if (s->ospi_flash && !s->ospi_model) {
        error_report("sony-a6700-cp: cp-ospi-flash=on needs cp-ospi-model=on");
        exit(1);
    }
    if (s->ospi_nor && (!s->ospi_flash || s->adam_stub)) {
        error_report("sony-a6700-cp: cp-ospi-nor=on needs cp-ospi-flash=on and excludes "
                     "adam-stub (one slave per run)");
        exit(1);
    }
    if (s->ospi_model) {
        MemoryRegion *ospi = g_new0(MemoryRegion, 1);

        cp_ospi_config = 0;
        memset(cp_ospi_words, 0, sizeof(cp_ospi_words));
        memset(&cp_ospi_nor, 0, sizeof(cp_ospi_nor));
        cp_ospi_nor_on = s->ospi_nor;
        cp_ospi_flash_on = s->ospi_flash;
        cp_ospi_stig_on = true;   /* plan AI: the STIG engine is part of cp-ospi-model */
        cp_ospi_cmd = 0;
        cp_ospi_rd_lo = 0;
        cp_ospi_rd_hi = 0;
        if (cp_ospi_flash_on) {
            cp_ospi_flash_load(s);
        }

        memory_region_init_io(ospi, NULL, &cp_ospi_ops, NULL, "cp-ospi", CP_OSPI_SIZE);
        memory_region_add_subregion_overlap(sysmem, CP_OSPI_BASE, ospi, 1);
        /* E9413 snapshot state of the controller (globals); the flash image is an input */
        a6700_snap_register("cp-ospi", 0, &cp_ospi_config, sizeof(cp_ospi_config));
        a6700_snap_register("cp-ospi", 1, cp_ospi_words, sizeof(cp_ospi_words));
        a6700_snap_register("cp-ospi", 2, &cp_ospi_cmd, sizeof(cp_ospi_cmd));
        a6700_snap_register("cp-ospi", 3, &cp_ospi_rd_lo, sizeof(cp_ospi_rd_lo));
        a6700_snap_register("cp-ospi", 4, &cp_ospi_rd_hi, sizeof(cp_ospi_rd_hi));
        if (s->ospi_nor) {
            MemoryRegion *ahb = g_new0(MemoryRegion, 1);

            /* above cp.memcfg4 RAM (0xD4000000..0xDFFFFFFF) and the catch-all */
            memory_region_init_io(ahb, NULL, &cp_ospi_ahb_ops, NULL, "cp-ospi-ahb",
                                  CP_OSPI_AHB_SIZE);
            memory_region_add_subregion_overlap(sysmem, CP_OSPI_AHB_BASE, ahb, 2);
            a6700_snap_register("cp-ospi", 5, &cp_ospi_nor, sizeof(cp_ospi_nor));
            /* E6700003: flash register state, own blob (exists only with cp-ospi-nor) */
            cp_ospi_nor_reg.cr = 0x07;  /* [A] datasheet default ODS = 111 */
            cp_ospi_nor_reg.cr2_mode = 0;
            cp_ospi_nor_reg.cr2_dc = 0;
            a6700_snap_register("cp-ospi", 6, &cp_ospi_nor_reg, sizeof(cp_ospi_nor_reg));
        }
    }
    /* E9413: catch-all log bookkeeping (first-seen addresses) and the PC sampler's timer */
    a6700_snap_register("cp-mmio", 0, &cp_mmio, sizeof(cp_mmio));
    if (s->pc_sample) {
        A6700SnapBlob *b = a6700_snap_register("cp-pc-sample", 0, &cp_pc_samples,
                                               sizeof(cp_pc_samples));

        a6700_snap_timer(b, cp_pc_timer);
        a6700_snap_register("cp-pc-sample", 1, &cp_pc_fast_until, sizeof(cp_pc_fast_until));
    }
    if (s->cp_link && *s->cp_link) {
        Error *blocker = NULL;

        /*
         * cp-link=<chardev id>: the typed CP <-> AP frame transport (contract
         * comment at the CP_LINK_* defines).  It needs the DMAC model for any
         * bank-A/B routing; without it the transport still serves WRITE,
         * READ_REQ and BELL, so the combination is logged, not refused.
         */
        if (!s->dmac_model) {
            error_printf("sony-a6700-cp: cp-link is on but cp-dmac-model is "
                         "off: the DMAC never routes, so no bank-A/B copy "
                         "reaches the link\n");
        }
        s->cp_link_dev = cp_link_chardev_create(
            s->cp_link, dmac,
            qdev_get_gpio_in(gic, CP_LINK_SPI_CH0),
            qdev_get_gpio_in(gic, CP_LINK_SPI_CH1));
        if (s->cp_link_snap) {
            /* E9413: endpoint in vmstate; each save is refused unless the link is quiescent */
            cp_link_snap_register(s->cp_link_dev);
        } else {
            error_setg(&blocker, "cp-link keeps the typed frame endpoint, the "
                       "outbound backlog and the peer-shadow writes outside "
                       "vmstate; snapshots are blocked");
            migrate_add_blocker(&blocker, &error_fatal);
        }
        error_printf("sony-a6700-cp: cp-link enabled (chardev '%s'): HELLO "
                     "role CP, WRITE into CP_RING or the AP peer shadow, "
                     "READ_REQ/READ_RESP from CP DRAM, BELL on INTID %d "
                     "(ch 0) / %d (ch 1); %s\n", s->cp_link,
                     CP_LINK_INTID_CH0, CP_LINK_INTID_CH1,
                     s->cp_link_snap ? "cp-link-snap=on: pair snapshots of a "
                     "quiescent link only (E9413)" : "snapshots blocked");
    } else if (s->cp_link_snap) {
        error_report("sony-a6700-cp: cp-link-snap=on needs cp-link");
        exit(1);
    }
    if (s->cp_link_peer_pull) {
        if (!s->cp_link_dev || !dmac) {
            error_report("sony-a6700-cp: cp-link-peer-pull=on needs cp-link "
                         "and cp-dmac-model=on");
            exit(1);
        }
        cp_peer_pull.on = true;
        if (s->cp_link_snap) {
            /* E9413: the slot table and the outstanding pull travel with a rung */
            a6700_snap_register("cp-peer-pull", 0, &cp_peer_pull,
                                sizeof(cp_peer_pull));
        }
        error_printf("sony-a6700-cp: cp-link-peer-pull=on (E9422 4): a bank-B "
                     "list whose kind-9 (src, len) equals an AP request slot "
                     "(HIGH window, flag +20 == 1) is served by READ_REQ space "
                     "AP_DRAM (%u); done bit and INTID 403 wait for the "
                     "READ_RESP; anything else keeps the abort\n",
                     CP_LINK_SPACE_AP_DRAM);
    }
    if (s->cp_link_dram_write) {
        if (!s->cp_link_dev) {
            error_report("sony-a6700-cp: cp-link-dram-write=on needs cp-link");
            exit(1);
        }
        cp_link_dram.on = true;
        error_printf("sony-a6700-cp: cp-link-dram-write=on (E9594): an AP WRITE "
                     "of space CP_DRAM (%u), one part inside 0x%llx..0x%llx and "
                     "backed by RAM, is written into guest memory as is; no "
                     "register, interrupt or reply is raised\n",
                     CP_LINK_SPACE_CP_DRAM,
                     (unsigned long long)CP_LINK_DRAM_LOW,
                     (unsigned long long)(CP_LINK_DRAM_HIGH - 1));
    }
    if (s->cp_link_peer_pull_split) {
        if (!s->cp_link_peer_pull) {
            error_report("sony-a6700-cp: cp-link-peer-pull-split=on needs "
                         "cp-link-peer-pull=on");
            exit(1);
        }
        cp_peer_pull_split.on = true;
        error_printf("sony-a6700-cp: cp-link-peer-pull-split=on (E9465): an AP "
                     "request slot of len 0x%x..0x%x is recorded and pulled as "
                     "READ_REQ chunks of at most 0x%x bytes; done bit and "
                     "INTID 403 after the last chunk\n", CP_PEER_PULL_CHUNK + 1,
                     CP_PEER_PULL_SPLIT_MAX, CP_PEER_PULL_CHUNK);
    }

    /*
     * [A] GPIO: the registered a6700-gpio type, by name, at the main machine's
     * 0xF101D000 + port*0x1000 (19 ports). The CP's accesses match its layout
     * (DIR +0x0, SET/CLR +0x4/+0x8, RDATA +0x10, INEN +0x20.., FUNC +0x30.., WDATA
     * +0x40/+0x44/+0x48); the same block on the CP LSI is assumed. External input
     * pins reset low and none is driven; its IRQ lines stay unwired (the CP's GPIO
     * INTIDs, e.g. 311 and 378..393, are not tied to pins by anything verified).
     */
    /*
     * Standard PL011 at the main machine's first UART address 0xF1000000 (0x1000 stride).
     * [W] ILCE-7M4-RE @38edb6da cetus/include/uart.h: the CP's channel 0 is a PL011 wired
     * to the multi-connector TX/RX pair, clocked before anything configures it, and nothing
     * else drives that line in a normal boot (E6700005: was "[A] same IP assumed"). [I] The
     * a6700 CP LSI is the same family; no a6700 observation of ch0 traffic is recorded.
     * Serial 0 goes to the -serial backend, IRQ unwired (INTID [U]).
     */
    pl011_create(0xF1000000ULL, NULL,
                 a6700_uart_tap_chardev(&s->uart_tap, 0, serial_hd(0)));
    if (cp_uart_pl011) {
        /*
         * E6700002 cp-uart (default on): channels 1..3 are PL011s too. [W] ILCE-7M4-RE @38edb6da
         * uart.h: UART_BASE(ch) = 0xF1000000 + ch*0x1000, UART_CHANNELS 4 (ch 4 at 0xF1004000 is
         * unclocked and aborts on the A7IV; here it stays in the fail-closed catch-all); the
         * driver programs IMSC/IBRD/FBRD/LCRH/ECR/ICR/CR (+0x38/0x24/0x28/0x2C/0x04/0x44/0x30)
         * and polls FR bit 5, all standard PL011 offsets. [O] cpapp-b.bin writes 0xF1001000
         * +0x30/+0x38 (CR/IMSC, INVENTORY C26), so ch1 is the channel the firmware uses; ch2/ch3
         * are not touched by cpapp or the loader [O-neg, cpmap "not in the map"] and are added
         * as the same IP so a first touch is not a fail-closed stop: ch2/ch3 rest on [W] + [I]
         * only, kept default-on by the owner's E6700002 decision ([A], listed for the owner in
         * E6700005; cp-uart=off is the control). [I] The CP LSI is the same
         * family (the a6700 CP ROM is unavailable). Output goes to serial_hd(ch) when the runner
         * passes more than one -serial (it passes one, so ch1..3 transmit into a pl011 with no
         * backend: bytes dropped); no receive data is injected. The uart tap (runctl-uart-*)
         * stays on ch0 only. INTIDs of CP ch1..3 are [U]: IRQ unwired.
         */
        for (unsigned ch = 1; ch < 4; ch++) {
            pl011_create(0xF1000000ULL + ch * 0x1000ULL, NULL, serial_hd(ch));
        }
        error_printf("sony-a6700-cp: cp-uart=on (E6700002): PL011 channels 1..3 at 0xF1001000/"
                     "2000/3000, output to -serial index 1..3 when given, IRQs unwired [U]\n");
    }

    /*
     * [A] Five DesignWare-I2C-like controllers i2c0..i2c4 at 0xF1012000 + n*0x1000
     * as plain stored values (DW register map is [I]; the DT names i2c0/i2c1 with
     * INTIDs 248/249; IRQs unwired). After IC_ENABLE (+0x6C) = 0 a real controller
     * reads IC_ENABLE_STATUS (+0x9C) bit 0 = 0, so the disable poll passing on a
     * stored zero is consistent. COMP_PARAM_1 (+0xF4), COMP_VERSION (+0xF8) and
     * COMP_TYPE (+0xFC) are IP-configuration constants we do not know and read 0
     * (a real DW I2C has COMP_TYPE 0x44570140; not invented): any code branching
     * on depths/type runs on an invented zero. Transfers, FIFOs and interrupts are
     * NOT modelled here: a poll on TFE/RFNE/ACTIVITY will spin or fail.  cp-input
     * models i2c0 (transfers, FIFO, INTID 429) over these words: see its comment.
     */
    MemoryRegion *i2c = cp_create_regs(sysmem, "cp-i2c", 0xF1012000, 5 * 0x1000, false);

    if (cp_input) {
        cp_tc.reg = ((CpRegs *)i2c->opaque)->r;
        qemu_register_reset(cp_touch_reset, NULL);
        cp_touch_i2c_irq = qdev_get_gpio_in(gic, 429 - 32);   /* [O] CP i2c0 INTID 0x1AD */
        error_printf("sony-a6700-cp: cp-input=on: touch controller 0x20 on i2c0 (INT P17.20), dials on TPU 4/5 "
                     "and FG 0xF48081E8 (cp-dial, cp-touch) [O/I/A]\n");
    }
    /*
     * [A] Scaffold windows reached only after the unit-config stream resolves
     * and INIT1 continues past 0xC0135E (run 040, diagnostic mmio-stop=off):
     * 0xF1040000 is pbl_adc channel 0 and 0xF1041000 is pbl_adc channel 1
     * (16-bit registers +0x00..+0x50 in each page; the helpers compute
     * 0xF1040000 + (ch << 12) + off, and no 0xF1050xxx register reference
     * exists in cpapp-b.bin, docs/A6700_CP_STREAM_LINK.md §1/§4.1). The
     * "boot_init_dsp_drv_uart : BACKUP READ ERROR" line is a separate BK4
     * group-0x76 lookup, not this block. 0xF4830000/0xF4840000/0xF4850000 are
     * the three 8-channel stream-link instances (+0xF8/+0x100 writes of
     * 0/0x3FF) and 0xF4930000 is their global control page (+0xE4..+0xEC
     * writes). Plain stored values are [A]: no ADC conversion, link transfer,
     * clock or reset behaviour is modelled, and a poll on a status bit that
     * only hardware sets will spin. Each block is one 4 KiB page until an
     * access proves a larger extent.
     */
    {
        MemoryRegion *adc0 = cp_create_regs(sysmem, "cp-adc0", 0xF1040000, 0x1000, false);
        MemoryRegion *adc1 = cp_create_regs(sysmem, "cp-adc1", 0xF1041000, 0x1000, false);

        if (s->cp_adc) {        /* E9870: supersedes the cp-adc-irq gap path */
            cp_adc_create(adc0, adc1, gic);
            if (s->gap_adc_irq) {
                error_printf("sony-a6700-cp: cp-adc=on supersedes cp-adc-irq (E9870)\n");
            }
        }
    }
    if (s->cp_reg_store) {
        /*
         * E9870 cp-reg-store: plain read/write storage (reads return the last write; no status,
         * interrupt or side effect) for pages the firmware touched in run e9866-m2-vph-timing-130k
         * that had no model and for which no sibling contract exists (unmodelled_cp.txt, E9867).
         * Semantics are [U]; a register that the firmware POLLS on such a page needs a real model.
         */
        static const struct { hwaddr base; const char *name; } pages[] = {
            { 0xF48A0000, "cp-store-f48a0" },   /* F48A block, contracts/f48a-block.md */
            { 0xF48A1000, "cp-store-f48a1" },
            { 0xF48A2000, "cp-store-f48a2" },
            { 0xF48A3000, "cp-store-f48a3" },   /* F48A block, contracts/f48a-block.md */
            { 0xF48A4000, "cp-store-f48a4" },
            { 0xF48A8000, "cp-store-f48a8" },
            { 0xF48AA000, "cp-store-f48aa" },
            { 0xF48AB000, "cp-store-f48ab" },
            { 0xF48AC000, "cp-store-f48ac" },
            { 0xF5412000, "cp-store-f5412" },   /* cp-pipe upper page, INTID 0x21 has no source */
            { 0xF1250000, "cp-store-f125" },    /* disp panel, poll on +0x0B0 bit 0 clear */
            { 0xF3003000, "cp-store-f3003" },
            /*
             * plan AH: the PBL AIC port arbiter 0xF3000000..0xF3003FFF [O]: three 253-entry word
             * tables (A/B/C) written by the setters FUN_00B44BE8.. as read-modify-write, read back
             * into a debug word, nothing branched on; the boot stop is 0xF30024A4 (Init_Detect
             * 0xB45860, port 182). F3010000 and F3015000 are PBL port pages written by task
             * 0x54F828 via 0xBA9332 [I]; F500E000 has no known owner, one constant store [A].
             */
            { 0xF3000000, "cp-store-f3000" },
            { 0xF3001000, "cp-store-f3001" },
            { 0xF3002000, "cp-store-f3002" },
            { 0xF3010000, "cp-store-f3010" },
            { 0xF3015000, "cp-store-f3015" },
            { 0xF500E000, "cp-store-f500e" },
            /* FB0000 records 0-5 of Ld Config REG: +0x000=0x10, +0x100=0x05040100, same shape in all
             * three; semantics [U] */
            { 0xF138E000, "cp-store-f138e" },
            { 0xF1393000, "cp-store-f1393" },
            { 0xF1394000, "cp-store-f1394" },
        };

        for (unsigned i = 0; i < ARRAY_SIZE(pages); i++) {
            cp_create_regs(sysmem, pages[i].name, pages[i].base, 0x1000, false);
        }
        if (!cp_uart_pl011) {
            /* +0x30/+0x38 (PL011 offsets, [I] then, [O] by upstream since E6700002): the cp-uart=off control */
            cp_create_regs(sysmem, "cp-store-f1001", 0xF1001000, 0x1000, false);
        }
        if (!s->cp_idt_sa) {
            /* plan AH: IDT SA block and APB RAM as storage; cp-idt-sa=on maps them with its model below */
            cp_create_regs(sysmem, "cp-store-f3590", CP_SA_BASE, 0x1000, false);
            cp_create_regs(sysmem, "cp-store-f3591", CP_SA_BASE + 0x1000, 0x1000, false);
        }
        if (!cp_cec) {
            cp_create_regs(sysmem, "cp-store-f481", CP_CEC_BASE, 0x1000, false);
        }
        if (!cp_hdmitx) {
            /* plan AL: 0xF128C000 is inside the cp-hdmitx window 0xF1280000..0xF129FFFF when cp-hdmitx=on */
            cp_create_regs(sysmem, "cp-store-f128c", 0xF128C000, 0x1000, false);
        }
        error_printf("sony-a6700-cp: cp-reg-store=on (E9870, plan AH): %zu pages as plain storage "
                     "(0xF48A0000/1000/2000/3000/4000/8000/A000/B000/C000, 0xF5412000, 0xF1250000, "
                     "0xF3000000/1000/2000, 0xF3003000, 0xF3010000, 0xF3015000, 0xF500E000, "
                     "0xF138E000, 0xF1393000, 0xF1394000%s%s%s%s); "
                     "semantics [U], no status/interrupt\n",
                     ARRAY_SIZE(pages) + (cp_uart_pl011 ? 0 : 1) + (s->cp_idt_sa ? 0 : 2) + (cp_hdmitx ? 0 : 1) +
                     (cp_cec ? 0 : 1),
                     cp_uart_pl011 ? "" : ", 0xF1001000 (cp-uart=off)",
                     s->cp_idt_sa ? "" : ", 0xF3590000/0xF3591000 (cp-idt-sa=off)",
                     cp_hdmitx ? "" : ", 0xF128C000 (cp-hdmitx=off)",
                     cp_cec ? "" : ", 0xF4810000 (cp-cec=off)");
    }
    if (cp_cec) {
        cp_create_regs(sysmem, "cp-cec", CP_CEC_BASE, 0x1000, false);
    }
    if (s->cp_idt_sa) {
        MemoryRegion *sa_mr = cp_create_regs(sysmem, "cp-idt-sa", CP_SA_BASE, 0x1000, false);

        cp_create_regs(sysmem, "cp-idt-sa-apb", CP_SA_BASE + 0x1000, 0x1000, false);
        cp_sa_create(sa_mr, gic);
    }
    if (cp_hdmitx) {
        /* plan AL [I/O/U], see cp_hdmitx above: 0xF128C000 is then mapped by this window, not cp-reg-store */
        cp_create_regs(sysmem, "cp-hdmitx", 0xF1280000, 0x20000, false);
        cp_create_regs(sysmem, "cp-hdmitx-f12c0", 0xF12C0000, 0x1000, false);
        cp_create_regs(sysmem, "cp-hdmitx-f1348", 0xF1348000, 0x1000, false);
    }
    if (s->cp_disp_latch) {
        cp_disp_latch_on = true;
        error_printf("sony-a6700-cp: cp-disp-latch=on (E9882): 0xF1250000 +0x0B0 ready bits {0x14,0x94,0xA94} by +0x0A4&3, "
                     "bit 0 reads 1 once after a +0x004 bit 0 write [A]; no interrupt; needs cp-reg-store for the page\n");
    }
    if (s->cp_vout_ready) {
        static Notifier vout_exit;

        cp_vout_ready_on = true;
        cp_create_regs(sysmem, "cp-vout1", 0xF1246000, 0x1000, false);
        cp_create_regs(sysmem, "cp-vout2", 0xF1247000, 0x1000, false);
        vout_exit.notify = cp_vout_ready_exit;
        qemu_add_exit_notifier(&vout_exit);
        error_printf("sony-a6700-cp: cp-vout-ready=on (E9883): video output units 0xF1246000 / 0xF1247000 as "
                     "plain storage, +0x010 bit 0 reads 1 when (+0x000 & 3) == 3 [A] (poll 0x00724028, 10 reads); "
                     "no interrupt\n");
    }
    if (s->cp_tpu) {
        cp_tpu_on = true;
        cp_create_regs(sysmem, "cp-tpu3", 0xF100E000, 0x1000, false);
        cp_dial_tpu_regs[0] = ((CpRegs *)cp_create_regs(sysmem, "cp-tpu4", 0xF100F000, 0x1000, false)->opaque)->r;
        cp_dial_tpu_regs[1] = ((CpRegs *)cp_create_regs(sysmem, "cp-tpu5", 0xF1010000, 0x1000, false)->opaque)->r;
        cp_create_regs(sysmem, "cp-tpu6", 0xF1011000, 0x1000, false);
        error_printf("sony-a6700-cp: cp-tpu=on (E9870, plan AH): PBL TPU counters units 3..6 "
                     "0xF100E000 / 0xF100F000 / 0xF1010000 / 0xF1011000 "
                     "as store-and-read-back registers (sibling cxd90045_tpu.c rules), counter "
                     "+0x14 reads 0 until written, status +0x10 reads 0, no interrupt, no pulse "
                     "source\n");
    }
    /* E9599 opt-ins (default off); see the comment above cp_gap_write() */
    cp_gap_hs_latch = s->gap_hs_latch;
    cp_gap_scu_cmd = s->gap_scu_cmd;
    cp_gap_prc_ports = s->gap_prc_ports;
    cp_gap_adc_irq = s->gap_adc_irq && !s->cp_adc;
    if (s->gap_prc_ports) {
        cp_create_regs(sysmem, "cp-prc-ports", 0xF35A1000, 0x1000, false);
    }
    if (cp_gap_adc_irq) {
        cp_gap_adc_line[0] = qdev_get_gpio_in(gic, 452 - 32);
        cp_gap_adc_line[1] = qdev_get_gpio_in(gic, 453 - 32);
    }
    {
        MemoryRegion *u0_mr = cp_create_regs(sysmem, "cp-dev-f483", CP_FRC0_BASE, 0x1000, false);

        if (s->camv_sync) {     /* E9767 (opt-in until verified) */
            cp_camv_create(cp_camv_pending_pipe, container_of(u0_mr, CpRegs, mr), gic,
                           s->camv_dmy);
        }
    }
    {
        MemoryRegion *u1_mr = cp_create_regs(sysmem, "cp-dev-f484", 0xF4840000, 0x1000, false);

        if (s->cp_evsel_u1) {   /* E9870 */
            cp_evr1_create(u1_mr, gic);
        }
    }
    {
        MemoryRegion *u2_mr = cp_create_regs(sysmem, "cp-dev-f485", CP_FRC2_BASE, 0x1000, false);

        if (s->vph_sync) {
            cp_vph_sync_create(cp_vph_sync_pending_pipe, container_of(u2_mr, CpRegs, mr), gic);
            if (s->evr_diag_input >= 0) {
                cp_evr_diag_create(cp_vphs, (uint32_t)s->evr_diag_input, s->evr_diag_period_ns);
            }
            cp_vphu2_create(s->vph_u2_compare, s->vph_sync_frame);     /* E9866 */
            if (s->vph_pnl_frame) {
                cp_vpf_create(cp_vphs);
            }
            if (s->vph_line_frame) {
                cp_vlf_create(cp_vphs);
            }
        }
    }
    cp_create_regs(sysmem, "cp-dev-f493", 0xF4930000, 0x1000, false);
    /* [A] The same stream-link accessor library continues at +0x4200..+0x4500. */
    {
        MemoryRegion *hs_mr = cp_create_regs(sysmem, "cp-hs", 0xF4800000, 0x10000, false);

        if (cp_imager_p2s) {
            cp_p2s_create(container_of(hs_mr, CpRegs, mr), gic);
        }
    }
    if (cp_slvsec) {
        static Notifier slvsec_exit;

        cp_create_regs(sysmem, "cp-slvsec-mphy", CP_MPHY_BASE, CP_MPHY_SIZE, false);
        cp_create_regs(sysmem, "cp-slvsec-link", CP_SLVLINK_BASE, CP_SLVLINK_SIZE, false);
        slvsec_exit.notify = cp_slvsec_exit;
        qemu_add_exit_notifier(&slvsec_exit);
        error_printf("sony-a6700-cp: cp-slvsec=on: SLVS-EC M-PHY 0xF1248000/0xF1248100 (+0x08 bit 25 follows bit 23 "
                     "[A], +0xD0 commands complete at once [A], lane RX valid stays 0 [I]) and link controller "
                     "0xF3490000 (plain storage, lock status stays 0 [I])\n");
    }
    if (s->cp_audio) {
        a6700_cpaudio_create(sysmem, 2);    /* above cp-store-f48a1 */
        cp_audio_fc_create(sysmem, 2);      /* above cp-store-f48ab */
        error_printf("sony-a6700-cp: cp-audio=on: audio DMA 0xF48A1000, 48 kHz, test tone as the microphone [A]\n");
    }
    if (s->cp_sacore) {
        cp_znr.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_znr_tick, NULL);
        vmstate_register(NULL, 0, &vmstate_cp_znr, &cp_znr);
        qemu_register_reset(cp_znr_reset, NULL);
        for (unsigned n = 0; n < 5; n++) {
            /* above cp-isp's plain storage at the same pages */
            cp_sacore_unit[n] = a6700_sabin_create(sysmem, CP_SACORE_BASE + n * CP_SACORE_STRIDE, 2,
                               qdev_get_gpio_in(gic, CP_SACORE_INTID + 3 * n - 32),
                               "a6700-cp-sacore", &vmstate_cp_sacore, 0, cp_sacore_run);
        }
        error_printf("sony-a6700-cp: cp-sacore=on: SA cores 0xF5440000..0xF5480000, job end at "
                     "command level (INTID 0x7F + 3 * core), no output produced [A]\n");
    }
    if (s->cp_jpeg) {
        /*
         * E9470 cp-jpeg=on (default off): the five codec units 0xF55A0000 + n * 0x10000
         * (INTID 0x8E + n, image INTNO table 0x00E8BD04) and the AIF port enable page
         * 0xF300B000; DMA master = CP system memory. Contract: hw/misc/a6700-cpjpeg.c.
         */
        DeviceState *jdev = qdev_new("a6700-cpjpeg");
        SysBusDevice *jsb = SYS_BUS_DEVICE(jdev);

        object_property_add_child(OBJECT(s), "cp-jpeg-dev", OBJECT(jdev));  /* qtest path */
        object_property_set_link(OBJECT(jdev), "dma", OBJECT(sysmem), &error_abort);
        sysbus_realize_and_unref(jsb, &error_fatal);
        for (unsigned n = 0; n < 5; n++) {
            sysbus_mmio_map_overlap(jsb, n, 0xF55A0000ULL + n * 0x10000ULL, 1);
            sysbus_connect_irq(jsb, n, qdev_get_gpio_in(gic, 0x8E + n - 32));
        }
        sysbus_mmio_map_overlap(jsb, 5, 0xF300B000ULL, 1);
        error_printf("sony-a6700-cp: cp-jpeg=on (E9470): JPEG units 0xF55A0000..0xF55EFFFF "
                     "(INTID 142..146), AIF enable page 0xF300B000, decode only\n");
    }
    if (s->cp_gpe) {
        /*
         * E9502 cp-gpe=fifo (default off): CP GPE units 0xF5500000 / 0xF5510000, 4 KiB each,
         * E9206 FIFO accounting only (E9495); no command execution, no status, no IRQ.
         * Contract: hw/misc/a6700-cpgpe.c.
         */
        DeviceState *gdev = qdev_new("a6700-cpgpe");
        SysBusDevice *gsb = SYS_BUS_DEVICE(gdev);

        bool gsync = !strcmp(s->cp_gpe, "sync");

        object_property_add_child(OBJECT(s), "cp-gpe-dev", OBJECT(gdev));  /* qtest path */
        if (gsync) {
            object_property_set_bool(OBJECT(gdev), "sync", true, &error_abort);
        }
        sysbus_realize_and_unref(gsb, &error_fatal);
        sysbus_mmio_map_overlap(gsb, 0, 0xF5500000ULL, 1);
        sysbus_mmio_map_overlap(gsb, 1, 0xF5510000ULL, 1);
        if (gsync) {
            /* E9503: unit u bank c -> INTID 0x7B + 2u + c (INTNO 0x00E8C298..), line INTID - 32 */
            for (unsigned i = 0; i < 4; i++) {
                sysbus_connect_irq(gsb, i, qdev_get_gpio_in(gic, 0x7B + i - 32));
            }
            error_printf("sony-a6700-cp: cp-gpe=sync (E9503): GPE units 0xF5500000/0xF5510000, "
                         "FIFO accounting depth 64, drain 1000 ns [A]; only the PE-unit sync "
                         "(PE[0] <- 1) and SP sync (0xD000) complete: status +0x14/+0x108, "
                         "W1C +0x10/+0x104, INTID 0x7B..0x7E level; CMF ring (+0x70..+0x80) "
                         "fill16/blit16 executed; other commands NOT executed\n");
        } else {
            error_printf("sony-a6700-cp: cp-gpe=fifo (E9502): GPE units 0xF5500000/0xF5510000, "
                         "FIFO accounting depth 64, drain 1000 ns [A], commands NOT executed\n");
        }
    }
    if (s->dma330) {
        /* E9428: an executing PL330 pair replaces the cp-dma-window storage pages */
        if (s->dma_window) {
            error_printf("sony-a6700-cp: cp-dma330=on replaces cp-dma-window\n");
        }
        cp_create_dma330(sysmem, gic);
        a6700_pl080_create(sysmem, gic);
        if (cp_aspi) {
            a6700_aspi_create_cp(sysmem, gic);
        }
    } else if (s->dma_window) {
        /*
         * [A] cp-dma-window: the two PL330/DMA330 controller pages the entry-0x96
         * initialiser (0xBD9C38) resets and probes at +0x0 (CP_DMA0_BASE above).
         * Plain storage, reset 0, no command execution and no completion IRQ; the
         * per-channel config page 0xF1058000 is deliberately not mapped.
         */
        cp_create_regs(sysmem, "cp-dma0", CP_DMA0_BASE, CP_DMA_PAGE, false);
        cp_create_regs(sysmem, "cp-dma1", CP_DMA1_BASE, CP_DMA_PAGE, false);
    }
    if (s->cp_sio_peer_bonobo && !s->cp_sio_xfer) {
        error_report("sony-a6700-cp: cp-sio-peer-bonobo needs cp-sio-xfer=on (the block completion it answers)");
        exit(1);
    }
    if (s->cp_sio_xfer && !s->cp_sio_window) {
        error_report("sony-a6700-cp: cp-sio-xfer needs cp-sio-window=on (the register storage)");
        exit(1);
    }
    if (s->cp_sio_window) {
        /*
         * E9848 cp-sio-window: the CP SIO register window 0xF1005000..0xF100B000
         * (six channel blocks, stride 0x1000; INVENTORY C13) as plain storage,
         * reset 0.  Plain storage alone does not complete a block.  E9862 corrects
         * the E9848 reading "driver never started": the firmware starts the SIO
         * driver through service 0x740017 (starts via 0x579C28/0xBDC212); the block
         * start and completion are the opt-in cp-sio-xfer (E9865).  The SIO INTIDs
         * 0x1BC..0x1C1 are wired only by cp-sio-xfer.
         */
        MemoryRegion *sio_mr = cp_create_regs(sysmem, "cp-sio-window", 0xF1005000, 0x6000, false);

        if (s->cp_sio_xfer) {   /* E9865 */
            cp_siox_create(container_of(sio_mr, CpRegs, mr), gic, s->cp_sio_idle);
        }
        if (cp_sio_link && !(cp_sio_link_chardev && *cp_sio_link_chardev && s->cp_sio_xfer && s->tb.quantum_ns)) {
            if (cp_sio_link_explicit) {
                error_report("sony-a6700-cp: cp-sio-link=on needs cp-sio-link-chardev, cp-sio-xfer and "
                             "timebase-quantum-ns (plan AR)");
                exit(1);
            }
            error_printf("sony-a6700-cp: default-on options inert (prerequisite absent, not set "
                         "explicitly): cp-sio-link\n");
            cp_sio_link = false;
        }
        if (cp_sio_link) {      /* plan AR: channel 5 is the a6700-sio device (role cp) over the window storage */
            DeviceState *dev = qdev_new(TYPE_A6700_SIO);
            Chardev *chr = qemu_chr_find(cp_sio_link_chardev);

            if (!chr) {
                error_report("cp-sio-link-chardev=%s: no chardev with that id", cp_sio_link_chardev);
                exit(1);
            }
            a6700_sio_set_boundary_apply(true);
            a6700_sio_set_xfer_time(true);
            a6700_sio_set_cut(cp_sio_cut_stop);
            qdev_prop_set_uint32(dev, "ch", 5);
            qdev_prop_set_string(dev, "role", "cp");
            qdev_prop_set_chr(dev, "chardev", chr);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
            memory_region_add_subregion_overlap(sysmem, CP_SIO_BASE + 5 * 0x1000,
                                                sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 0), 1);
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, qdev_get_gpio_in(gic, CP_SIO_INTID0 + 5 - 32));
            error_printf("sony-a6700-cp: cp-sio-link=on (plan AR): SIO channel 5 at 0x%llx is the master of the Darwin "
                         "link on chardev '%s', INTID %u\n", (unsigned long long)(CP_SIO_BASE + 5 * 0x1000),
                         cp_sio_link_chardev, CP_SIO_INTID0 + 5);
        }
        if (s->cp_sio_peer_bonobo) {   /* E9873 */
            cp_siop_create();
        }
        error_printf("sony-a6700-cp: cp-sio-window=on (E9848): SIO register window "
                     "0xF1005000..0xF100B000 (6 blocks stride 0x1000, C13) as plain "
                     "storage; blocks complete only with cp-sio-xfer (E9865), semantics "
                     "[U], no traffic fabricated\n");
    }
    if (s->vph_window) {
        /*
         * [A] cp-vph-window: the first VPH page 0xF42A0000 as plain storage
         * (CP_VPH_BASE above). One page only; the rest stays fail-closed.
         */
        cp_create_regs(sysmem, "cp-vph-status", CP_VPH_BASE, CP_VPH_PAGE, false);
    }
    if (s->cp_vph_ext_window) {
        /*
         * E9863 cp-vph-ext-window: VPH pages 0xF42A1000..0xF42AFFFF as plain
         * read/write storage (one region; its snapshot blob is keyed by base >> 12 =
         * 0xF42A1, distinct from cp-vph-status 0xF42A0).  Addresses are
         * firmware-derived (AIC plane read ports 0xF42A1280.., scaler config
         * 0xF42A6100.., reader config 0xF42AE10C.., E9480/E9481); register
         * semantics beyond read-back are [U]: no status bit, interrupt or GO.
         */
        cp_create_regs(sysmem, "cp-vph-ext", CP_VPH_BASE + 0x1000, 0xF000, false);
        error_printf("sony-a6700-cp: cp-vph-ext-window=on (E9863): VPH pages "
                     "0xF42A1000..0xF42AFFFF as plain storage; semantics "
                     "beyond read-back [U], no status/interrupt/GO\n");
    }
    if (s->aif_window) {
        /*
         * [A] cp-aif-window: the single AIF/AIC port register page the first
         * post-tsk_init task touches (CP_AIF_PORT0_BASE above). Plain storage,
         * reset 0, no status bit, no clock gate, no transfer. One page only:
         * the rest of the port family stays fail-closed.
         */
        cp_create_regs(sysmem, "cp-aif-port0", CP_AIF_PORT0_BASE, CP_AIF_PAGE, false);
    }
    if (s->aif_window2) {
        /*
         * [A] cp-aif-window2: the CAM1 AIF/AIC port register page, the
         * second page of the measured first-touch order (CP_AIF_PORT17_BASE
         * above, the stop of E9228 cp-run-116). Plain storage, reset 0, no
         * status bit, no clock gate, no transfer. One page only, behind its
         * own guard: the rest of the port family stays fail-closed.
         */
        cp_create_regs(sysmem, "cp-aif-port17", CP_AIF_PORT17_BASE, CP_AIF_PAGE, false);
    }
    for (unsigned i = 0; i < s->aif_family; i++) {
        /*
         * [A] cp-aif-family: the first s->aif_family pages of the measured
         * remaining order (cp_aif_family_bases above). Plain storage, reset 0,
         * no status bit, no clock gate, no transfer, no interrupt. Only the
         * pages below the measured count exist; the next one stays unmapped
         * and fail-closed (E9237 §8.2).
         */
        g_autofree char *name = g_strdup_printf("cp-aif-family%d", (int)i);

        cp_create_regs(sysmem, name, cp_aif_family_bases[i], CP_AIF_PAGE, false);
    }
    if (s->f348_window) {
        for (unsigned i = 0; i < CP_F348_WINDOW_PAGES; i++) {
            /*
             * [A] cp-f348-window: exactly the four measured sub-pages of the
             * CamCore IIF/SGC group (cp_f348_window_bases above; E9247 §7).
             * Plain storage, reset 0, no side effect, no status, no
             * interrupt, no clock, no transfer. One page at a time: the
             * 0xF3482000/0xF3484000 pages and everything above 0xF3485FFF
             * stay fail-closed.
             */
            g_autofree char *name = g_strdup_printf("cp-f348-window%d", (int)i);

            cp_create_regs(sysmem, name, cp_f348_window_bases[i], CP_F348_PAGE,
                           false);
        }
        if (s->sgc_irq) {
            cp_create_sgc(sysmem, gic);
        }
    }
    if (s->zpd_window) {
        /*
         * [A] cp-zpd-window: exactly the one measured ZPD CamCore page
         * 0xF5800000 (CP_ZPD_BASE above; E9260 §7). Plain storage, reset 0,
         * except the +0x904 status/ack word, which reads 0 and discards
         * writes; no other 0xF580 page is mapped, so 0xF5801000,
         * 0xF5807000 and 0xF5808000..0xF580FFFF stay fail-closed.
         */
        cp_create_zpd(sysmem);
    }
    if (s->camtdl_window) {
        /*
         * [A] cp-camtdl-window: exactly the one measured CamTdl control page
         * 0xF3400000 (CP_CAMTDL_BASE above; E9262 §7). Plain storage, reset 0,
         * no exception word and no side effect; no other 0xF340 page is
         * mapped, so 0xF3401000, 0xF3402000 and 0xF3403000..0xF340FFFF stay
         * fail-closed.
         */
        cp_create_regs(sysmem, "cp-camtdl-window", CP_CAMTDL_BASE, CP_CAMTDL_PAGE,
                       false);
    }
    MemoryRegion *aif_mr[CP_TDLAIF_PORTS_PAGES] = { 0 };

    for (unsigned i = 0; i < s->tdlaif_ports; i++) {
        /*
         * [A] cp-tdlaif-ports: the first s->tdlaif_ports pages of the
         * measured TDL group AIF order (cp_tdlaif_ports_bases above; E9264,
         * E9277 §6). One 4 KiB plain-storage region each, reset 0, writes
         * read back, no exception word and no side effect; page N+1 stays
         * fail-closed.
         * [I] (E9272 §2.3, E9277 §5) The storage kept here is the pair's one
         * register file: when cp-camtdl-ports covers the same group, the AIC
         * base below is mapped as an alias of this storage, never as a second
         * storage.
         */
        g_autofree char *name = g_strdup_printf("cp-tdlaif-ports%d", (int)i);

        aif_mr[i] = cp_create_regs(sysmem, name, cp_tdlaif_ports_bases[i],
                                   CP_TDLAIF_PORTS_PAGE, false);
    }
    for (unsigned i = 0; i < s->camtdl_ports; i++) {
        /*
         * [A] cp-camtdl-ports: the first s->camtdl_ports pages of the
         * measured AIC port family order (cp_camtdl_ports_bases above;
         * E9268 §7). One 4 KiB plain-storage region each, reset 0, writes
         * read back, no exception word and no side effect; page N+1 and the
         * sibling AIF pages stay fail-closed.
         * [I] (E9272 §2.3, E9277 §5) For a group whose AIF page is also
         * mapped, this page is the coupled alias of that one storage
         * (cp_alias_regs), so a word written through either view is read
         * through the other. The pair is matched by group index; groups 3 and
         * 4 (dual-role pages) have no separate AIF page and stay plain.
         */
        if (i < CP_TDLAIF_PORTS_PAGES && aif_mr[i]) {
            g_autofree char *name =
                g_strdup_printf("cp-camtdl-ports%d-alias", (int)i);

            cp_alias_regs(sysmem, name, cp_camtdl_ports_bases[i], aif_mr[i],
                          CP_TDLAIF_PORTS_PAGE);
            continue;
        }
        g_autofree char *name = g_strdup_printf("cp-camtdl-ports%d", (int)i);

        cp_create_regs(sysmem, name, cp_camtdl_ports_bases[i],
                       CP_CAMTDL_PORTS_PAGE, false);
    }
    if (cp_camcore && s->rdcl0_groups) {
        error_printf("sony-a6700-cp: cp-rdcl0-groups=%u ignored with cp-camcore=on (plan AG: "
                     "the same pages are in the cp-camcore family)\n", (unsigned)s->rdcl0_groups);
    }
    for (unsigned i = 0; !cp_camcore && i < s->rdcl0_groups; i++) {
        /*
         * [A] cp-rdcl0-groups: for each of the first N groups (E9291 §8.1),
         * exactly the two measured pages B (control, E9291 §4.1 entries
         * 1..11) and B + 0x2000 (sub-block page, entries 6..7). Plain
         * storage, reset 0, writes read back. Page B + 0x1000 is deliberately
         * not created here: it is the AIF port page of cp-aif-window /
         * cp-aif-window2, and this family never maps it.
         */
        g_autofree char *name = g_strdup_printf("cp-rdcl0-group%d", (int)i);
        g_autofree char *sub = g_strdup_printf("cp-rdcl0-group%d-sub", (int)i);

        cp_create_regs(sysmem, name, cp_rdcl0_group_bases[i], CP_RDCL0_PAGE,
                       false);
        cp_create_regs(sysmem, sub,
                       cp_rdcl0_group_bases[i] + CP_RDCL0_SUB_OFFSET,
                       CP_RDCL0_PAGE, false);
    }
    if (cp_camcore) {
        /*
         * [O/I] cp-camcore (plan AG, census §2-§4): the 64 pages of cp_camcore_pages above, each one
         * plain 4 KiB register file (reset 0, writes read back, byte and half writes merge). The
         * +0x810 word of the L2 pages is pinned by cp_camcore_written. Nothing else is non-storage.
         */
        for (unsigned i = 0; i < CP_CAMCORE_PAGES; i++) {
            g_autofree char *name = g_strdup_printf("cp-camcore%d", (int)i);

            cp_create_regs(sysmem, name, cp_camcore_pages[i], CP_CAMCORE_PAGE, false);
        }
    }
    if (cp_camcore_events) {
        cp_cev_create(gic);     /* after the camcore pages and the sensor models above */
    }
    if (cp_stp) {
        /*
         * [O/I] cp-stp (plan AJ): seven plain 0x2000 STP windows; +0x1000 (ACL_STP_REG_READY)
         * starts at 1, set on each created region as the DDRC word +0x2CC is seeded in cp_create_regs.
         */
        for (unsigned i = 0; i < CP_STP_UNITS; i++) {
            g_autofree char *name = g_strdup_printf("cp-stp%d", (int)i);
            MemoryRegion *mr = cp_create_regs(sysmem, name, CP_STP_BASE + i * CP_STP_STRIDE,
                                              CP_STP_SIZE, false);

            container_of(mr, CpRegs, mr)->r[CP_STP_READY_OFF / 4] = 1;
            container_of(mr, CpRegs, mr)->r[0x1400 / 4] = 1;     /* [A] see cp_stp_frame_end() */
        }
    }
    if (cp_isp) {
        for (unsigned n = 0; n < CP_ISP_CORES; n++) {
            for (unsigned i = 0; i < ARRAY_SIZE(cp_isp_subs); i++) {
                g_autofree char *name = g_strdup_printf("cp-isp-core%u-%x", n, cp_isp_subs[i]);

                cp_create_regs(sysmem, name, CP_ISP_CORE_BASE + n * CP_ISP_STRIDE +
                               cp_isp_subs[i] * (hwaddr)CP_ISP_SUB_SIZE, CP_ISP_SUB_SIZE, false);
            }
        }
        for (unsigned i = 0; i < ARRAY_SIZE(cp_isp_front); i++) {
            g_autofree char *name = g_strdup_printf("cp-isp-rc%u", i);

            cp_create_regs(sysmem, name, cp_isp_front[i], CP_ISP_SUB_SIZE, false);
        }
        for (unsigned i = 0; i < ARRAY_SIZE(cp_isp_f348); i++) {
            g_autofree char *name = g_strdup_printf("cp-isp-f348-%u", i);

            cp_create_regs(sysmem, name, cp_isp_f348[i], 0x1000, false);
        }
        for (unsigned i = 0; i < ARRAY_SIZE(cp_isp_camcore); i++) {
            g_autofree char *name = g_strdup_printf("cp-isp-cam%u", i);

            if (!cp_isp_container_owned(s, cp_isp_camcore[i])) {
                continue;               /* its pages stay fail-closed */
            }
            /* snapshot id above every base >> 12 value (20 bits) */
            cp_create_regs_at(sysmem, name, cp_isp_camcore[i], CP_ISP_SUB_SIZE, false, 0,
                              0x100000 | (int)(cp_isp_camcore[i] >> 12));
        }
        for (unsigned i = 0; i < ARRAY_SIZE(cp_isp_defect); i++) {
            g_autofree char *name = g_strdup_printf("cp-isp-defect%u", i);

            cp_create_regs(sysmem, name, cp_isp_defect[i].base, cp_isp_defect[i].size, false);
        }
        for (unsigned i = 0; i < ARRAY_SIZE(cp_isp_live); i++) {
            g_autofree char *name = g_strdup_printf("cp-isp-live%u", i);

            cp_create_regs(sysmem, name, cp_isp_live[i].base, cp_isp_live[i].size, false);
        }
        error_printf("sony-a6700-cp: cp-isp=on: image processing register space (7 cores F40..F46, "
                     "resizer units F35B/F35E/F3C9/F3D9/F3E9, F348 pages, CamCore containers, ZPD "
                     "F5801000..F580FFFF, port, motion, DCVP and monitor pages) as plain storage; "
                     "F35A0000 stop clears +0x110 [A]; no status, interrupt or image transfer\n");
    }
    if (s->loader_exec) {
        /*
         * [A] The loader's PCIe controller register traffic (diagnostic
         * cp-run-067, loader file 0x3268..0x32DC and 0x3470..0x3574):
         * 0xF6400000/08/0C/18/1C/2C/34/3C/710/80C/890 and 0xF6500010..24.
         * Two plain 4 KiB pages of stored values, no PCIe core, link, timer or
         * interrupt behaviour. Declared only in loader-exec mode so the default
         * AArch32 path and its fail-closed map are unchanged.
         */
        cp_create_regs(sysmem, "cp-loader-pcie0", 0xF6400000, 0x1000, false);
        cp_create_regs(sysmem, "cp-loader-pcie1", 0xF6500000, 0x1000, false);
        /*
         * E6700002 [W] SPI0 is an ARM PL022 at 0xF1017000 (DavidBuchanan314/ILCE-7M4-RE
         * 38edb6da: the Cetus ROM's SPI monitor drives it as a slave; the a6700 loader_nor.bin
         * "SPI:Slave initialize" path, spi_ctrl_slave_init, touches CR0 +0x0, CR1 +0x4, DR +0x8,
         * SR +0xC and CPSR +0x10 [O]). QEMU's pl022 is the controller only: nothing is attached
         * to its bus (the AP, which is the master on the camera, is not in a CP-only run) and its
         * interrupt line is not wired (INTID [U]). Loader stage only, so the default AArch32 map
         * and its snapshot layout are unchanged.
         */
        if (!s->spi0_slave) {
            sysbus_create_simple("pl022", 0xF1017000ULL, NULL);
        }   /* cp-spi0-slave: the a6700-spi0 slave is created after the GPIO block (E6700003) */
    }
    if (s->pcie_ep) {
        cp_create_pcie_ep(sysmem);
    }

    gpio = qdev_new("a6700-gpio");
    if (s->cp_link_bell_out && s->cp_link_dev) {
        /* [A] M5c: the latch is read back (RDATA = driven level) for P18.3/2. */
        qdev_prop_set_uint32(gpio, "p18-bell-mask", BIT(2) | BIT(3));
        qdev_prop_set_bit(gpio, "p18-latch-rdata", true);
    } else if (cp_pcie_mem_link && !s->cp_link_dev) {
        /* plan AM (Rev 2): the P18.3/2 latch is read back under pcie-mem-link without a cp-link chardev */
        qdev_prop_set_uint32(gpio, "p18-bell-mask", BIT(2) | BIT(3));
        qdev_prop_set_bit(gpio, "p18-latch-rdata", true);
    }
    {
        /*
         * reset-high list: E9428 [A] Adam BOOT_ERR P9.4 (active low [I]) reads 1 from reset (no
         * error); E9772 lens detect P17.21 reads 1 from reset (empty mount).
         */
        bool adam_boot = s->adam_stub || cp_adam_model;   /* plan AI: P9.4 = 1 for either Adam */
        /* a mounted lens holds P17.21 low; it needs the pin interrupts and the DMAC page */
        bool lens_on = cp_lens && s->cp_gpioint && s->dma330;
        bool detect_open = cp_lens_detect_open && !lens_on;
        g_autofree char *high = g_strdup_printf("%s%s%s%s%s%s%s", adam_boot ? "9.4" : "",
                                                adam_boot && detect_open ? "," : "",
                                                detect_open ?
                                                CP_LENS_DETECT_RESET_HIGH : "",
                                                adam_boot || detect_open ? "," : "",
                                                cp_input ? CP_TOUCH_INT_IDLE : "",
                                                cp_aspi ? CP_ASPI_READY_IDLE : "",
                                                CP_CTL_IDLE_HIGH);
        if (s->cp_sio_peer_bonobo) {    /* the Bonobo MCU's ready line, see cp_siop_status */
            char *with_bnb = g_strdup_printf("%s%s%s", high, *high ? "," : "", CP_SIOP_READY_PIN);

            g_free(high);
            high = with_bnb;
        }
        if (s->spi0_slave) {
            /* E6700003 [A]: the REQ input reads high (deasserted) until the AP drives it */
            char *with_req = g_strdup_printf("%s%s%s", high, *high ? "," : "",
                                             cp_spi0_pin_str(s->spi0_req, CP_SPI0_REQ_DEFAULT));

            g_free(high);
            high = with_req;
        }
        if (*high) {
            qdev_prop_set_string(gpio, "reset-high", high);
        }
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(gpio), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 0, 0xF101D000ULL);
    cp_ctl_gpio = gpio;
    if (cp_input) {
        cp_touch_boot_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_touch_boot_done, NULL);
        qdev_connect_gpio_out_named(gpio, "out", 11 * 32 + 13,
                                    qemu_allocate_irq(cp_touch_reset_line, NULL, 0));
    }
    if (s->cp_gpioint) {
        cp_create_gpioint(sysmem, gpio, gic);
    }
    {
        /*
         * [O] the CP LIF driver keeps its DMA buffers at 0xF6000000: transmit at +0 and three
         * receive buffers of 0x240 from +0x440 (pointers at 0x1939B4C / 0x1939C40); [I] on-chip
         * RAM, the size is [U] (one page covers the driver).  No =off control: it is plain RAM at the address the
         * driver uses (generic hardware, not a model); cp-lens=off keeps it too.
         */
        MemoryRegion *sram = g_new(MemoryRegion, 1);

        memory_region_init_ram(sram, NULL, "a6700-cp.sram-f6", 0x1000, &error_fatal);
        memory_region_add_subregion_overlap(sysmem, 0xF6000000, sram, 1);
    }
    if (cp_lens) {
        if (s->cp_gpioint && s->dma330) {
            cp_lens_v = true;
            a6700_lens_create(gpio, cp_lens_mf);
            /*
             * With a lens mounted the CP's Camera::ZPD sequencer (phase-detect AF) strobes
             * 0xF13B1F00 (0xB41132).  [U] unit: plain storage, so its completion poll (0xB40E3C,
             * 1000 reads) gives up as it logs, without an assert.  No AF result is produced.
             */
            cp_create_regs(sysmem, "cp-lens-zpd-strobe", 0xF13B1000, 0x1000, false);
        } else {
            error_printf("sony-a6700-cp: cp-lens inert: needs cp-gpioint and cp-dma330\n");
        }
    }
    if (cp_sio_link) {      /* plan AV: Darwin P09 is the input port 0x11 pin 0x10 (G2) */
        cp_link_line_irq = qdev_get_gpio_in(gpio, 17 * 32 + 16);
        cp_link_p24_irq = qdev_get_gpio_in(gpio, 5 * 32 + 5);
        cp_link_p1a_irq = qdev_get_gpio_in(gpio, 17 * 32 + 15);
        qdev_connect_gpio_out_named(gpio, "out", 11 * 32 + 26,
                                    qemu_allocate_irq(a6700_sio_cp_line, NULL, DW_LINE_CAP_REQ));
        qdev_connect_gpio_out_named(gpio, "out", 11 * 32 + 25,
                                    qemu_allocate_irq(a6700_sio_cp_line, NULL, DW_LINE_EXP_READY));
        a6700_sio_set_line_sink(cp_link_line);
    }
    if (s->spi0_slave) {
        cp_create_spi0(s, gpio, gic);
    }
    if (s->adam_stub) {
        if (!s->ospi_model || !s->ospi_flash || !s->dma330) {
            error_report("sony-a6700-cp: adam-stub=on needs cp-ospi-model=on, "
                         "cp-ospi-flash=on and cp-dma330=on (E9423 section 5)");
            exit(1);
        }
        cp_adam_create(s, sysmem, gpio);
    } else if (s->adam_stub_status) {
        error_report("sony-a6700-cp: adam-stub-status needs adam-stub=on");
        exit(1);
    }
    if (cp_adam_model) {
        cp_adam_real_create(sysmem, gpio);
    }
    if (s->cp_link_bell_out) {
        unsigned ch;

        if (!s->cp_link_dev) {
            error_printf("sony-a6700-cp: cp-link-bell-out is on but cp-link "
                         "is off: no BELL leaves\n");
        }
        for (ch = 0; s->cp_link_dev && ch < 2; ch++) {
            CpLinkBellOutWire *w = g_new0(CpLinkBellOutWire, 1);

            w->l = s->cp_link_dev;
            w->ch = ch;
            if (s->cp_link_snap) {
                /* E9413: the last level decides whether the next change is a toggle */
                a6700_snap_keep(a6700_snap_register("cp-link-bell-out", ch, w, sizeof(*w)),
                                A6700_SNAP_FIELD(CpLinkBellOutWire, l));
            }
            /* port 18, pin 3 (ch 0) / pin 2 (ch 1); 32 pins per port */
            qdev_connect_gpio_out_named(gpio, "out", 18 * 32 + (ch ? 2 : 3),
                                        qemu_allocate_irq(
                                            cp_link_bell_out_wire, w, 0));
        }
        error_printf("sony-a6700-cp: cp-link-bell-out=on: every P18.3 (ch 0) "
                     "and P18.2 (ch 1) level change sends one BELL frame\n");
    }

    preloads = cp_parse_preloads(s);
    /* E6700002: the flat image is optional when cp-bootrom maps the mask ROM (cores reset there) */
    if (!s->cp_image && !cp_bootrom_on(s)) {
        error_report("sony-a6700-cp: cp-image=<path> is required");
        exit(1);
    }
    if (s->cp_image) {
        if (!g_file_get_contents(s->cp_image, (gchar **)&data, &len, &err)) {
            error_report("sony-a6700-cp: cannot read %s: %s", s->cp_image,
                         err->message);
            exit(1);
        }
        if (CP_ENTRY + len > cp_ram[0].size) {
            error_report("sony-a6700-cp: image does not fit DRAM");
            exit(1);
        }
        for (guint i = 0; i < preloads->len; i++) {
            CpPreload *p = g_ptr_array_index(preloads, i);

            if (p->addr < CP_ENTRY + len && p->addr + p->len > CP_ENTRY) {
                if (!cp_range_inside(p->addr, p->len, CP_ENTRY, len)) {
                    error_report("sony-a6700-cp: cp-preload 0x%llx+0x%zx crosses "
                                 "the cp-image end", p->addr, p->len);
                    exit(1);
                }
                memcpy(data + (p->addr - CP_ENTRY), p->data, p->len);
                p->image_patch = true;
            }
        }
        rom_add_blob_fixed("cp-image", data, len, CP_ENTRY);
        g_free(data);
    }

    /*
     * Opt-in tomco.txt at PA 0x00100000 [O] (0x6007C8 does strncmp(0x100000,
     * "[TOMCO]", 7); cp-link-static.md). [A] The real boot loader places it
     * there. The parser uses C-string helpers and stops at a NUL; RAM after the
     * file is zero, so it is NUL-terminated without an explicit byte.
     */
    if (s->tomco) {
        if (!g_file_get_contents(s->tomco, (gchar **)&data, &len, &err)) {
            error_report("sony-a6700-cp: cannot read %s: %s", s->tomco,
                         err->message);
            exit(1);
        }
        if (len == 0 || CP_TOMCO_ADDR + len >= CP_ENTRY) {
            error_report("sony-a6700-cp: tomco must be 1..0x7fff bytes");
            exit(1);
        }
        rom_add_blob_fixed("cp-tomco", data, len, CP_TOMCO_ADDR);
        g_free(data);
    }

    /*
     * Opt-in Backup.bin at PA 0x04000000. [O] The CP's backup init (0x551F48 /
     * 0x551FC0) expects BK4 blocks there: "BK4" at +0xC, entry count at +0x10,
     * 6-byte entries at +0x100, next block at base + u32[+0x18] + u32[+0x1C]
     * rounded up to 4 KiB; the AP's Backup.bin has BK4 headers at file offsets 0
     * and 0xE4000 whose first word is 0x04000000 (its own load address). [A] The
     * real loader places the unmodified file here (it may also validate/patch it).
     * The file is only read.
     */
    if (s->backup) {
        if (!g_file_get_contents(s->backup, (gchar **)&data, &len, &err)) {
            error_report("sony-a6700-cp: cannot read %s: %s", s->backup,
                         err->message);
            exit(1);
        }
        if (len == 0 || CP_BACKUP_ADDR + len > CP_BACKUP_LIMIT) {
            error_report("sony-a6700-cp: backup must end below 0x%llx",
                         (unsigned long long)CP_BACKUP_LIMIT);
            exit(1);
        }
        rom_add_blob_fixed("cp-backup", data, len, CP_BACKUP_ADDR);
        g_free(data);
    }
    for (guint i = 0; i < preloads->len; i++) {
        CpPreload *p = g_ptr_array_index(preloads, i);
        char *name;

        if (p->image_patch) {
            continue;
        }
        name = g_strdup_printf("cp-preload-%u", i);
        rom_add_blob_fixed(name, p->data, p->len, p->addr);
        g_free(name);
    }
    g_ptr_array_free(preloads, true);

    /* E9789 co-sim front media contract: one-shot arm at guest ms. */
    if (s->front_media_ms) {
        QEMUTimer *fm_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                           cp_front_media_fire, s);
        timer_mod(fm_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                         (int64_t)s->front_media_ms * 1000000LL);
    }

    /* E9813 standin-wake-cmd: one-shot fabricated AP command slot at guest ms.
     * E9815: slot PA 0 (default) = computed from the live ring tail at fire
     * time; non-zero = legacy fixed-PA diagnostic placement. */
    if (s->standin_wake_ms) {
        if (!s->dmac_model || !s->cp_dmac_ref) {
            error_report("sony-a6700-cp: standin-wake-cmd (STAND-IN) needs "
                         "cp-dmac-model=on (the peer shadow is the body source)"
                         );
            exit(1);
        }
        if (s->standin_wake_slot_pa) {
            uint32_t page_off =
                (s->standin_wake_slot_pa - 0x03F80000ULL) & 0x1FFFFULL;
            if (page_off < 0x2020U || page_off >= 0x3CE0U) {
                error_report("sony-a6700-cp: standin-wake-cmd-slot-pa 0x%x is "
                             "outside a ring-page HIGH window (0x2020..0x3CDF); "
                             "the slot flag contract needs that window",
                             s->standin_wake_slot_pa);
                exit(1);
            }
        }
        if (s->standin_wake_body_off >= CP_DMAC_PEER_SIZE ||
            s->standin_wake_bell_ch > 1) {
            error_report("sony-a6700-cp: standin-wake-cmd body-off 0x%x or "
                         "bell-ch %u out of range (shadow is 0x%x bytes, ch "
                         "is 0..1)", s->standin_wake_body_off,
                         s->standin_wake_bell_ch, CP_DMAC_PEER_SIZE);
            exit(1);
        }
        s->standin_wake_irq = qdev_get_gpio_in(gic,
            s->standin_wake_bell_ch ? CP_LINK_SPI_CH1 : CP_LINK_SPI_CH0);
        s->standin_wake_hold = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                            cp_standin_wake_bell_lower,
                                            &s->standin_wake_irq);
        QEMUTimer *sw_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                           cp_standin_wake_fire, s);
        timer_mod(sw_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                         (int64_t)s->standin_wake_ms * 1000000LL);
        error_printf("sony-a6700-cp: standin-wake-cmd=%u [STAND-IN, E9815, not "
                     "a hardware model]: one fabricated AP command slot at "
                     "guest ms %u (%s, body shadow off 0x%x, BELL ch %u); "
                     "default off, never set by a preset\n",
                     s->standin_wake_ms, s->standin_wake_ms,
                     s->standin_wake_slot_pa ? "legacy fixed slot PA"
                                             : "slot computed from the live ring tail (E9240 5.4)",
                     s->standin_wake_body_off, s->standin_wake_bell_ch);
    }

    /* E9817 standin-wake-cmd2: second fire (guard re-arm + one more slot).
     * Requires the first fire and compute mode; the shared BELL/hold setup
     * of the first block above covers both fires (the two fire times are
     * validated apart, so the 1 ms hold timer cannot overlap). */
    if (s->standin_wake_ms2) {
        if (!s->standin_wake_ms) {
            error_report("sony-a6700-cp: standin-wake-cmd2 (STAND-IN) needs "
                         "standin-wake-cmd set to the first fire time");
            exit(1);
        }
        if (s->standin_wake_slot_pa) {
            error_report("sony-a6700-cp: standin-wake-cmd2 (STAND-IN) needs "
                         "compute mode (standin-wake-cmd-slot-pa 0); the "
                         "legacy fixed-PA diagnostic cannot deliver");
            exit(1);
        }
        if (s->standin_wake_ms2 <= s->standin_wake_ms) {
            error_report("sony-a6700-cp: standin-wake-cmd2 (%u) must be "
                         "after standin-wake-cmd (%u): the guard re-arm "
                         "only makes sense after the first wake consumed "
                         "the guard", s->standin_wake_ms2,
                         s->standin_wake_ms);
            exit(1);
        }
        QEMUTimer *sw2_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                            cp_standin_wake_fire2, s);
        timer_mod(sw2_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                         (int64_t)s->standin_wake_ms2 * 1000000LL);
        error_printf("sony-a6700-cp: standin-wake-cmd2=%u [STAND-IN, E9817, "
                     "not a hardware model]: at guest ms %u the machine "
                     "re-arms the wake guard 0x01A17846/47 to 1 (the B7 "
                     "receiver 0x731962 success shape, E9816 decode) and "
                     "fires ONE more tail-driven slot; the vcom peer that "
                     "would post B7 is absent in co-sim (E9811); default "
                     "off, never set by a preset\n",
                     s->standin_wake_ms2, s->standin_wake_ms2);
    }
}

static char *cp_get_image(Object *obj, Error **errp)
{
    return g_strdup(SONY_A6700_CP_MACHINE(obj)->cp_image);
}

static void cp_set_image(Object *obj, const char *value, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    g_free(s->cp_image);
    s->cp_image = g_strdup(value);
}

static char *cp_get_tomco(Object *obj, Error **errp)
{
    return g_strdup(SONY_A6700_CP_MACHINE(obj)->tomco);
}

static void cp_set_tomco(Object *obj, const char *value, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    g_free(s->tomco);
    s->tomco = g_strdup(value);
}

static char *cp_get_backup(Object *obj, Error **errp)
{
    return g_strdup(SONY_A6700_CP_MACHINE(obj)->backup);
}

static void cp_set_backup(Object *obj, const char *value, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    g_free(s->backup);
    s->backup = g_strdup(value);
}

static char *cp_get_preload(Object *obj, Error **errp)
{
    return g_strdup(SONY_A6700_CP_MACHINE(obj)->preload);
}

static void cp_set_preload(Object *obj, const char *value, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    g_free(s->preload);
    s->preload = g_strdup(value);
}

static bool cp_get_loader(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->loader;
}

static void cp_set_loader(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->loader = value;
}

static bool cp_get_loader_exec(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->loader_exec;
}

static void cp_set_loader_exec(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->loader_exec = value;
}

static char *cp_get_pcie_ep(Object *obj, Error **errp)
{
    return g_strdup(SONY_A6700_CP_MACHINE(obj)->pcie_ep ? "respond" : "");
}

static void cp_set_pcie_ep(Object *obj, const char *value, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    if (!value || !*value || !g_ascii_strcasecmp(value, "off") ||
        !g_ascii_strcasecmp(value, "none") ||
        !g_ascii_strcasecmp(value, "false")) {
        s->pcie_ep = false;
    } else if (!g_ascii_strcasecmp(value, "respond") ||
               !g_ascii_strcasecmp(value, "on") ||
               !g_ascii_strcasecmp(value, "true")) {
        s->pcie_ep = true;
    } else {
        error_setg(errp, "cp-pcie-ep must be 'respond' (or off/none): %s", value);
    }
}

static bool cp_get_mmio_stop(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->mmio_stop;
}

static void cp_set_mmio_stop(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->mmio_stop = value;
}

static char *cp_get_log_level(Object *obj, Error **errp)
{
    return g_strdup(a6700_logrl_full ? "full" : "summary");
}

static void cp_set_log_level(Object *obj, const char *value, Error **errp)
{
    if (!a6700_logrl_parse(value, &a6700_logrl_full)) {
        error_setg(errp, "log-level must be full or summary, got '%s'", value);
    }
    a6700_pl330_log_full = a6700_logrl_full;    /* the DMA330 exec lines (patch_pl330_exec_limit.py) */
}

static bool cp_get_mmio_trace(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->mmio_trace;
}

static void cp_set_mmio_trace(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->mmio_trace = value;
}

static bool cp_get_timer_irq(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->timer_irq;
}

static void cp_set_timer_irq(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->timer_irq = value;
}

static bool cp_get_dma_window(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->dma_window;
}

static void cp_set_dma_window(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->dma_window = value;
}

static bool cp_get_aif_window(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->aif_window;
}

static void cp_set_aif_window(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->aif_window = value;
}

static bool cp_get_aif_window2(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->aif_window2;
}

static bool cp_get_vph_window(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->vph_window;
}

static void cp_set_vph_window(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->vph_window = value;
}

static void cp_set_aif_window2(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->aif_window2 = value;
}

static void cp_get_aif_family(Object *obj, Visitor *v, const char *name, void *opaque,
                              Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->aif_family, errp);
}

static void cp_set_aif_family(Object *obj, Visitor *v, const char *name, void *opaque,
                              Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);
    uint32_t n;

    if (!visit_type_uint32(v, name, &n, errp)) {
        return;
    }
    if (n > CP_AIF_FAMILY_PAGES) {
        error_setg(errp, "cp-aif-family must be 0..%d", CP_AIF_FAMILY_PAGES);
        return;
    }
    s->aif_family = n;
}

static bool cp_get_f348_window(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->f348_window;
}

static void cp_set_f348_window(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->f348_window = value;
}

static bool cp_get_sgc_irq(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->sgc_irq;
}

static void cp_set_sgc_irq(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->sgc_irq = value;
}

static bool cp_get_zpd_window(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->zpd_window;
}

static void cp_set_zpd_window(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->zpd_window = value;
}

static bool cp_get_camtdl_window(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->camtdl_window;
}

static void cp_set_camtdl_window(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->camtdl_window = value;
}

static void cp_get_tdlaif_ports(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->tdlaif_ports, errp);
}

static void cp_set_tdlaif_ports(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);
    uint32_t n;

    if (!visit_type_uint32(v, name, &n, errp)) {
        return;
    }
    if (n > CP_TDLAIF_PORTS_PAGES) {
        error_setg(errp, "cp-tdlaif-ports must be 0..%d", CP_TDLAIF_PORTS_PAGES);
        return;
    }
    s->tdlaif_ports = n;
}

static void cp_get_camtdl_ports(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->camtdl_ports, errp);
}

static void cp_set_camtdl_ports(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);
    uint32_t n;

    if (!visit_type_uint32(v, name, &n, errp)) {
        return;
    }
    if (n > CP_CAMTDL_PORTS_PAGES) {
        error_setg(errp, "cp-camtdl-ports must be 0..%d", CP_CAMTDL_PORTS_PAGES);
        return;
    }
    s->camtdl_ports = n;
}

static void cp_get_rdcl0_groups(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->rdcl0_groups, errp);
}

static void cp_set_rdcl0_groups(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);
    uint32_t n;

    if (!visit_type_uint32(v, name, &n, errp)) {
        return;
    }
    if (n > CP_RDCL0_GROUPS) {
        error_setg(errp, "cp-rdcl0-groups must be 0..%d", CP_RDCL0_GROUPS);
        return;
    }
    s->rdcl0_groups = n;
}

static bool cp_get_dmac_model(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->dmac_model;
}

static void cp_set_dmac_model(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->dmac_model = value;
}

static bool cp_get_ospi_model(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->ospi_model;
}

static void cp_set_ospi_model(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->ospi_model = value;
}

/* E9599 gap opt-ins */
#define CP_GAP_PROP(field, name)                                              \
    static bool cp_get_##field(Object *obj, Error **errp)                     \
    {                                                                         \
        return SONY_A6700_CP_MACHINE(obj)->field;                             \
    }                                                                         \
    static void cp_set_##field(Object *obj, bool value, Error **errp)         \
    {                                                                         \
        SONY_A6700_CP_MACHINE(obj)->field = value;                            \
    }
CP_GAP_PROP(gap_hs_latch, "cp-hs-latch")
CP_GAP_PROP(gap_prc_ports, "cp-prc-ports")
CP_GAP_PROP(vfxmix, "cp-vfxmix")
CP_GAP_PROP(cp_panel, "cp-panel")

static char *cp_get_scanout_dir(Object *obj, Error **errp)
{
    return g_strdup(cp_scanout_dir);
}

static void cp_set_scanout_dir(Object *obj, const char *value, Error **errp)
{
    g_free(cp_scanout_dir);
    cp_scanout_dir = value && *value ? g_strdup(value) : NULL;
}
CP_GAP_PROP(gap_scu_cmd, "cp-scu-cmd")
CP_GAP_PROP(gap_adc_irq, "cp-adc-irq")

static bool cp_get_ospi_flash(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->ospi_flash;
}

static void cp_set_ospi_flash(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->ospi_flash = value;
}

static char *cp_get_pc_sample_window(Object *obj, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    return g_strdup(s->pc_sample_window ? s->pc_sample_window : "");
}

static void cp_set_pc_sample_window(Object *obj, const char *value, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    g_free(s->pc_sample_window);
    s->pc_sample_window = g_strdup(value);
}

static char *cp_get_pc_sample_probe(Object *obj, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    return g_strdup(s->pc_sample_probe ? s->pc_sample_probe : "");
}

static void cp_set_pc_sample_probe(Object *obj, const char *value, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    g_free(s->pc_sample_probe);
    s->pc_sample_probe = g_strdup(value);
}

static bool cp_get_dram_ext(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_dram_ext;
}

static void cp_set_dram_ext(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_dram_ext = value;
}

static bool cp_get_live_windows(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_live_windows;
}

static void cp_set_live_windows(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_live_windows = value;
}

static bool cp_get_memcfg4_device(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_memcfg4_device;
}

static void cp_set_memcfg4_device(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_memcfg4_device = value;
}

static bool cp_get_pc_sample(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->pc_sample;
}

static void cp_set_pc_sample(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->pc_sample = value;
}

static char *cp_get_scene_file(Object *obj, Error **errp)
{
    return g_strdup(cp_scene_path ? cp_scene_path : "");
}

static void cp_set_scene_file(Object *obj, const char *value, Error **errp)
{
    g_free(cp_scene_path);
    cp_scene_path = g_strdup(value);
}

static char *cp_get_ospi_flash_image(Object *obj, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    return g_strdup(s->ospi_flash_image ? s->ospi_flash_image : "");
}

static void cp_set_ospi_flash_image(Object *obj, const char *value, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    g_free(s->ospi_flash_image);
    s->ospi_flash_image = g_strdup(value);
}

static bool cp_get_ospi_nor(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->ospi_nor;
}

static void cp_set_ospi_nor(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->ospi_nor = value;
}

static char *cp_get_bootrom(Object *obj, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    return g_strdup(s->bootrom ? s->bootrom : "");
}

static void cp_set_bootrom(Object *obj, const char *value, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    g_free(s->bootrom);
    s->bootrom = g_strdup(value);
}

static bool cp_get_spi0_slave(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->spi0_slave;
}

static void cp_set_spi0_slave(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->spi0_slave = value;
}

/* E6700003 cp-spi0-link / cp-spi0-req / cp-spi0-ack string properties */
#define CP_STR_PROP(fn, field)                                                             \
static char *cp_get_##fn(Object *obj, Error **errp)                                        \
{                                                                                          \
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);                                      \
    return g_strdup(s->field ? s->field : "");                                             \
}                                                                                          \
static void cp_set_##fn(Object *obj, const char *value, Error **errp)                      \
{                                                                                          \
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);                                      \
    g_free(s->field);                                                                      \
    s->field = g_strdup(value ? value : "");                                               \
}
CP_STR_PROP(spi0_link, spi0_link)
CP_STR_PROP(spi0_req, spi0_req)
CP_STR_PROP(spi0_ack, spi0_ack)
#undef CP_STR_PROP

static char *cp_get_link(Object *obj, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    return g_strdup(s->cp_link ? s->cp_link : "");
}

static void cp_set_link(Object *obj, const char *value, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    g_free(s->cp_link);
    s->cp_link = g_strdup(value ? value : "");
}

static bool cp_get_link_bell_out(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_link_bell_out;
}

static void cp_set_link_bell_out(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->defon_explicit |= CP_DEFON_BELL_OUT;
    SONY_A6700_CP_MACHINE(obj)->cp_link_bell_out = value;
}

static bool cp_get_link_peer_pull(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_link_peer_pull;
}

static void cp_set_link_peer_pull(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->defon_explicit |= CP_DEFON_PEER_PULL;
    SONY_A6700_CP_MACHINE(obj)->cp_link_peer_pull = value;
}

static bool cp_get_link_peer_pull_split(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_link_peer_pull_split;
}

static void cp_set_link_peer_pull_split(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->defon_explicit |= CP_DEFON_PEER_PULL_SPLIT;
    SONY_A6700_CP_MACHINE(obj)->cp_link_peer_pull_split = value;
}

static bool cp_get_link_dram_write(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_link_dram_write;
}

static void cp_set_link_dram_write(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->defon_explicit |= CP_DEFON_DRAM_WRITE;
    SONY_A6700_CP_MACHINE(obj)->cp_link_dram_write = value;
}

static bool cp_get_link_snap(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_link_snap;
}

static void cp_set_link_snap(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_link_snap = value;
}

static char *cp_get_link_status(Object *obj, Error **errp)
{
    return cp_link_status_json(SONY_A6700_CP_MACHINE(obj)->cp_link_dev);
}

/*
 * E9880: the whole boundary sample in one qom-get (a6700-timebase.h).  plan Q: "pcie_mem" (the link's
 * received and applied stores, loads) and "prsnt" (this CP's PRSNT net level) when those options are on.
 */
static char *cp_get_timebase_boundary(Object *obj, Error **errp)
{
    char *extra = NULL;

    if (cp_spi0_dev && cp_pcie_mem_link) {
        char *mem = a6700_spi0_mem_json(cp_spi0_dev);

        extra = g_strdup_printf(",%s", mem);
        g_free(mem);
    }
    if (cp_spi0_dev && cp_pcie_prsnt_net) {
        char *old = extra;

        extra = g_strdup_printf("%s,\"prsnt\":%d", old ? old : "", a6700_spi0_prsnt_level(cp_spi0_dev));
        g_free(old);
    }
    if (cp_tlb_retention) {
        /* plan V: peak count of retained translations (CPU-wide maximum) */
        char *old = extra;

        extra = g_strdup_printf("%s,\"tlb_retention_peak\":%u", old ? old : "", a6700_tlbret_peak());
        g_free(old);
    }
    return a6700_timebase_boundary_json_x(cp_get_link_status(obj, errp), extra);
}

static void cp_get_standin_wake(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->standin_wake_ms,
                      errp);
}

static void cp_set_standin_wake(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    uint32_t value;

    visit_type_uint32(v, name, &value, errp);
    if (errp && *errp) {
        return;
    }
    SONY_A6700_CP_MACHINE(obj)->standin_wake_ms = value;
}

static bool cp_get_standin_wake_rewind(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->standin_wake_rewind;
}

static void cp_set_standin_wake_rewind(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->standin_wake_rewind = value;
}

static void cp_get_standin_wake_ms2(Object *obj, Visitor *v, const char *name,
                                    void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->standin_wake_ms2,
                      errp);
}

static void cp_set_standin_wake_ms2(Object *obj, Visitor *v, const char *name,
                                    void *opaque, Error **errp)
{
    uint32_t value;

    visit_type_uint32(v, name, &value, errp);
    if (errp && *errp) {
        return;
    }
    SONY_A6700_CP_MACHINE(obj)->standin_wake_ms2 = value;
}

static void cp_get_standin_wake_slot_pa(Object *obj, Visitor *v,
                                        const char *name, void *opaque,
                                        Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->standin_wake_slot_pa,
                      errp);
}

static void cp_set_standin_wake_slot_pa(Object *obj, Visitor *v,
                                        const char *name, void *opaque,
                                        Error **errp)
{
    uint32_t value;

    visit_type_uint32(v, name, &value, errp);
    if (errp && *errp) {
        return;
    }
    SONY_A6700_CP_MACHINE(obj)->standin_wake_slot_pa = value;
}

static void cp_get_standin_wake_body_off(Object *obj, Visitor *v,
                                         const char *name, void *opaque,
                                         Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->standin_wake_body_off,
                      errp);
}

static void cp_set_standin_wake_body_off(Object *obj, Visitor *v,
                                         const char *name, void *opaque,
                                         Error **errp)
{
    uint32_t value;

    visit_type_uint32(v, name, &value, errp);
    if (errp && *errp) {
        return;
    }
    SONY_A6700_CP_MACHINE(obj)->standin_wake_body_off = value;
}

static void cp_get_standin_wake_bell_ch(Object *obj, Visitor *v,
                                        const char *name, void *opaque,
                                        Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->standin_wake_bell_ch,
                      errp);
}

static void cp_set_standin_wake_bell_ch(Object *obj, Visitor *v,
                                        const char *name, void *opaque,
                                        Error **errp)
{
    uint32_t value;

    visit_type_uint32(v, name, &value, errp);
    if (errp && *errp) {
        return;
    }
    SONY_A6700_CP_MACHINE(obj)->standin_wake_bell_ch = value;
}

static void cp_get_cores(Object *obj, Visitor *v, const char *name, void *opaque,
                         Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->cp_cores, errp);
}

static void cp_set_cores(Object *obj, Visitor *v, const char *name, void *opaque,
                         Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);
    uint32_t n;

    if (!visit_type_uint32(v, name, &n, errp)) {
        return;
    }
    if (n < 1 || n > CP_MAX_CORES) {
        error_setg(errp, "cp-cores must be 1..%d", CP_MAX_CORES);
        return;
    }
    s->cp_cores = n;
}

static void cp_get_front_media(Object *obj, Visitor *v, const char *name, void *opaque,
                               Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->front_media_ms, errp);
}

static void cp_set_front_media(Object *obj, Visitor *v, const char *name, void *opaque,
                               Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);
    uint32_t value;

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    s->front_media_ms = value;
}

/* E9428 cp-dma330 / adam-stub / adam-stub-status / adam-stub-rdy-ns */
static bool cp_get_dma330(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->dma330;
}

static void cp_set_dma330(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->dma330 = value;
}

/* E9870 cp-adc */
static bool cp_get_cp_adc(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_adc;
}

static void cp_set_cp_adc(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_adc = value;
}

/*
 * cp-adc-port / cp-gpio-pin: runtime inputs of the user controls, tokens separated by '/'. File scope, no state.
 * cp-adc-port=<unit>.<port>=<value>   10-bit code, read by the next scan of that unit (0.11=0x200)
 * cp-gpio-pin=<port>.<pin>=<0|1>      pad level; goes through the a6700-gpio input line, so cp-gpioint sees the edge
 */
static char cp_ctl_last[2][256];     /* no heap pointer: the boot checkpoint refuses one */

static char *cp_get_ctl(Object *obj, int i)
{
    return g_strdup(cp_ctl_last[i]);
}

static void cp_set_ctl(const char *value, int i, Error **errp)
{
    g_auto(GStrv) tok = g_strsplit(value ? value : "", "/", -1);
    const char *name = i ? "cp-gpio-pin" : "cp-adc-port";

    if (i && !cp_ctl_gpio) {
        error_setg(errp, "%s: the GPIO block does not exist yet", name);
        return;
    }
    for (int k = 0; tok[k]; k++) {
        unsigned a, b, v;

        if (tok[k][0] && !(i ? cp_ctl_token(tok[k], 19, 32, 1, &a, &b, &v)
                             : cp_ctl_token(tok[k], 2, CP_ADC_NPORT, 0x3FF, &a, &b, &v))) {
            error_setg(errp, i ? "%s: '%s' is not <port>.<pin>=<0|1>"
                               : "%s: '%s' is not <unit 0..1>.<port 0..11>=<0..0x3FF>", name, tok[k]);
            return;
        }
    }
    for (int k = 0; tok[k]; k++) {
        unsigned a, b, v;

        if (!tok[k][0]) {
            continue;
        }
        if (i) {
            cp_ctl_token(tok[k], 19, 32, 1, &a, &b, &v);
            qemu_set_irq(qdev_get_gpio_in(cp_ctl_gpio, a * 32 + b), v);
        } else {
            cp_ctl_token(tok[k], 2, CP_ADC_NPORT, 0x3FF, &a, &b, &v);
            cp_adc_level[a][b] = v;
        }
    }
    g_strlcpy(cp_ctl_last[i], value ? value : "", sizeof(cp_ctl_last[i]));
}

static char *cp_get_adc_port(Object *obj, Error **errp)
{
    return cp_get_ctl(obj, 0);
}

static void cp_set_adc_port(Object *obj, const char *value, Error **errp)
{
    cp_set_ctl(value, 0, errp);
}

static char *cp_get_gpio_pin(Object *obj, Error **errp)
{
    return cp_get_ctl(obj, 1);
}

static void cp_set_gpio_pin(Object *obj, const char *value, Error **errp)
{
    cp_set_ctl(value, 1, errp);
    if (cp_gpioint_reg[2] | cp_gpioint_reg[3]) {    /* does the edge reach the GIC? (HE/LE/OEMASK of port 17) */
        error_printf("sony-a6700-cp: cp-gpio-pin %s: cp-gpioint HE 0x%x LE 0x%x OEMASK 0x%x\n", value,
                     cp_gpioint_reg[2], cp_gpioint_reg[3], cp_gpioint_reg[4]);
    }
}

/* cp-input (default on) and its runtime inputs; contract before cp_regs_read */
static bool cp_get_cp_input(Object *obj, Error **errp)
{
    return cp_input;
}

static void cp_set_cp_input(Object *obj, bool value, Error **errp)
{
    cp_input = value;
}

static char *cp_get_dial(Object *obj, Error **errp)
{
    return g_strdup(cp_input_last[0] ? cp_input_last[0] : "");
}

static void cp_set_dial(Object *obj, const char *value, Error **errp)
{
    int dial, n;

    if (!cp_input || !cp_dial_token(value, &dial, &n)) {
        error_setg(errp, "cp-dial: '%s' is not rear|wheel|front:+-1..32 (needs cp-input)", value);
        return;
    }
    if (dial == 2) {
        cp_fg_pos += n * CP_FG_PER_DETENT;
    } else if (!cp_dial_tpu_regs[dial] || !cp_dial_tpu_step(cp_dial_tpu_regs[dial], n * (dial ? 4 : 1))) {
        error_printf("sony-a6700-cp: cp-dial %s: TPU unit %d is not counting, edges lost\n", value, 4 + dial);
    }
    g_free(cp_input_last[0]);
    cp_input_last[0] = g_strdup(value);
}

static char *cp_get_touch(Object *obj, Error **errp)
{
    return g_strdup(cp_input_last[1] ? cp_input_last[1] : "");
}

static void cp_set_touch(Object *obj, const char *value, Error **errp)
{
    bool was_low = cp_tc.int_low;

    if (!cp_input || !cp_touch_request(&cp_tc, value)) {
        error_setg(errp, "cp-touch: '%s' is not x<720,y<480,down|move|up (move/up need a finger down)", value);
        return;
    }
    if (was_low && cp_ctl_gpio) {   /* an unread report: pulse INT so the new one has an edge */
        qemu_set_irq(qdev_get_gpio_in(cp_ctl_gpio, 17 * 32 + 20), 1);
    }
    cp_touch_lines();
    error_printf("sony-a6700-cp: cp-touch %s: cp-gpioint OEMASK 0x%x, i2c0 enable %u tar 0x%x mask 0x%x, "
                 "%u commands, %u report reads\n", value, cp_gpioint_reg[4], cp_tc.reg[0x6C >> 2] & 1,
                 cp_tc.reg[0x04 >> 2], cp_tc.reg[0x30 >> 2], cp_tc.ncmd, cp_tc.nframe);
    g_free(cp_input_last[1]);
    cp_input_last[1] = g_strdup(value);
}

/* E9870 cp-evsel-u1 */
static bool cp_get_cp_evsel_u1(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_evsel_u1;
}

static void cp_set_cp_evsel_u1(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_evsel_u1 = value;
}

/* E9870 cp-reg-store */
static bool cp_get_cp_reg_store(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_reg_store;
}

static void cp_set_cp_reg_store(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_reg_store = value;
}

static bool cp_get_cp_gpioint(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_gpioint;
}

static void cp_set_cp_gpioint(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_gpioint = value;
}

/* E6700002 cp-uart (default on; file-scope cp_uart_pl011, defined with its contract before cp_regs_read) */
static bool cp_get_cp_uart(Object *obj, Error **errp)
{
    return cp_uart_pl011;
}

static void cp_set_cp_uart(Object *obj, bool value, Error **errp)
{
    cp_uart_pl011 = value;
}

/* E6700005 cp-scu-straps (default on; file-scope cp_scu_straps, defined with its contract before cp_regs_read) */
static bool cp_get_cp_scu_straps(Object *obj, Error **errp)
{
    return cp_scu_straps;
}

static void cp_set_cp_scu_straps(Object *obj, bool value, Error **errp)
{
    cp_scu_straps = value;
}

/* cp-ddr-phy (default on; file-scope cp_ddr_phy, defined before cp_create_regs) */
static bool cp_get_cp_ddr_phy(Object *obj, Error **errp)
{
    return cp_ddr_phy;
}

static void cp_set_cp_ddr_phy(Object *obj, bool value, Error **errp)
{
    cp_ddr_phy = value;
}

/* cp-ddrc-cmd (default on; file-scope cp_ddrc_cmd, needs cp-ddr-phy): plan W.1 */
static bool cp_get_cp_ddrc_cmd(Object *obj, Error **errp)
{
    return cp_ddrc_cmd;
}

static void cp_set_cp_ddrc_cmd(Object *obj, bool value, Error **errp)
{
    cp_ddrc_cmd = value;
    cp_ddrc_cmd_explicit = true;
}

/* cp-camcore (default on; file-scope cp_camcore, plan AG) */
static bool cp_get_cp_camcore(Object *obj, Error **errp)
{
    return cp_camcore;
}

static void cp_set_cp_camcore(Object *obj, bool value, Error **errp)
{
    cp_camcore = value;
}

/* cp-slvsec, cp-imager-p2s (default on; file-scope, layout-neutral) */
static bool cp_get_cp_slvsec(Object *obj, Error **errp)
{
    return cp_slvsec;
}

static void cp_set_cp_slvsec(Object *obj, bool value, Error **errp)
{
    cp_slvsec = value;
}

static bool cp_get_cp_imager_p2s(Object *obj, Error **errp)
{
    return cp_imager_p2s;
}

static void cp_set_cp_imager_p2s(Object *obj, bool value, Error **errp)
{
    cp_imager_p2s = value;
}

/* cp-camcore-events (default on; file-scope, layout-neutral) */
static bool cp_get_cp_camcore_events(Object *obj, Error **errp)
{
    return cp_camcore_events;
}

static void cp_set_cp_camcore_events(Object *obj, bool value, Error **errp)
{
    cp_camcore_events = value;
}

/* cp-panel-video (default on; file-scope, layout-neutral) */
static bool cp_get_cp_panel_video(Object *obj, Error **errp)
{
    return cp_panel_video;
}

static void cp_set_cp_panel_video(Object *obj, bool value, Error **errp)
{
    cp_panel_video = value;
}

static bool cp_get_cp_panel_dcs(Object *obj, Error **errp)
{
    return cp_panel_dcs;
}

static void cp_set_cp_panel_dcs(Object *obj, bool value, Error **errp)
{
    cp_panel_dcs = value;
}

/* cp-isp (default on; file-scope, layout-neutral) */
static bool cp_get_cp_isp(Object *obj, Error **errp)
{
    return cp_isp;
}

static void cp_set_cp_isp(Object *obj, bool value, Error **errp)
{
    cp_isp = value;
}

/* cp-stp (default on; file-scope cp_stp, plan AJ) */
static bool cp_get_cp_stp(Object *obj, Error **errp)
{
    return cp_stp;
}

static void cp_set_cp_stp(Object *obj, bool value, Error **errp)
{
    cp_stp = value;
}

/* cp-hdmitx (default on; file-scope cp_hdmitx, plan AL) */
static bool cp_get_cp_hdmitx(Object *obj, Error **errp)
{
    return cp_hdmitx;
}

static void cp_set_cp_hdmitx(Object *obj, bool value, Error **errp)
{
    cp_hdmitx = value;
}

/* cp-cec (default on; file-scope cp_cec) */
static bool cp_get_cp_cec(Object *obj, Error **errp)
{
    return cp_cec;
}

static void cp_set_cp_cec(Object *obj, bool value, Error **errp)
{
    cp_cec = value;
}

/* cp-reset-hold (default on; file-scope cp_reset_hold, used by cp_spi0_scu) */
static bool cp_get_cp_reset_hold(Object *obj, Error **errp)
{
    return cp_reset_hold;
}

static void cp_set_cp_reset_hold(Object *obj, bool value, Error **errp)
{
    cp_reset_hold = value;
}

static bool cp_get_parallel_time(Object *obj, Error **errp)
{
    return cp_parallel_time;
}

static void cp_set_parallel_time(Object *obj, bool value, Error **errp)
{
    cp_parallel_time = value;
}

/* cp-tlb-retention (plan V; file-scope cp_tlb_retention, read at CPU creation) */
static bool cp_get_cp_tlb_retention(Object *obj, Error **errp)
{
    return cp_tlb_retention;
}

static void cp_set_cp_tlb_retention(Object *obj, bool value, Error **errp)
{
    cp_tlb_retention = value;
}

/* plan AR cp-sio-link (file-scope, resolved at init) and its harness socket cp-sio-link-chardev */
static bool cp_get_sio_link(Object *obj, Error **errp)
{
    return cp_sio_link;
}

static void cp_set_sio_link(Object *obj, bool value, Error **errp)
{
    cp_sio_link = value;
    cp_sio_link_explicit = true;
}

static char *cp_get_sio_link_chardev(Object *obj, Error **errp)
{
    return g_strdup(cp_sio_link_chardev ? cp_sio_link_chardev : "");
}

static void cp_set_sio_link_chardev(Object *obj, const char *value, Error **errp)
{
    g_free(cp_sio_link_chardev);
    cp_sio_link_chardev = g_strdup(value ? value : "");
}

/* plan P.1 spi0-boundary-apply (file-scope cp_spi0_boundary_apply, resolved at init) */
static bool cp_get_spi0_boundary_apply(Object *obj, Error **errp)
{
    return cp_spi0_boundary_apply;
}

static void cp_set_spi0_boundary_apply(Object *obj, bool value, Error **errp)
{
    cp_spi0_boundary_apply = value;
    cp_spi0_boundary_explicit = true;
}

/* plan Q options (file-scope, resolved at init): read the value; a set marks it explicit */
static bool cp_get_pcie_prsnt_net(Object *obj, Error **errp)
{
    return cp_pcie_prsnt_net;
}

static void cp_set_pcie_prsnt_net(Object *obj, bool value, Error **errp)
{
    cp_pcie_prsnt_net = value;
    cp_pcie_prsnt_explicit = true;
}

static bool cp_get_pcie_mem_link(Object *obj, Error **errp)
{
    return cp_pcie_mem_link;
}

static void cp_set_pcie_mem_link(Object *obj, bool value, Error **errp)
{
    cp_pcie_mem_link = value;
    cp_pcie_mem_explicit = true;
}

static bool cp_get_cp_pcie_b_alias(Object *obj, Error **errp)
{
    return cp_pcie_b_alias;
}

static void cp_set_cp_pcie_b_alias(Object *obj, bool value, Error **errp)
{
    cp_pcie_b_alias = value;
    cp_pcie_b_explicit = true;
}

/* plan P.1 spi0-apply: write true at a paused boundary (QMP qom-set); the read value is always false */
static bool cp_get_spi0_apply(Object *obj, Error **errp)
{
    return false;
}

static void cp_set_spi0_apply(Object *obj, bool value, Error **errp)
{
    const char *why;

    if (!value) {
        return;
    }
    if (!cp_spi0_dev) {
        error_setg(errp, "spi0-apply: no SPI0 slave on this machine (cp-spi0-slave, cp-spi0-link)");
        return;
    }
    why = a6700_spi0_apply(cp_spi0_dev);
    if (why) {
        error_setg(errp, "spi0-apply: %s", why);
    }
}

/* E6700002 cp-bootmode (file-scope cp_scu_bootmode): read-only SCU strap word +0xF10 */
static void cp_get_cp_bootmode(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    uint32_t value = cp_scu_bootmode;

    visit_type_uint32(v, name, &value, errp);
}

static void cp_set_cp_bootmode(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    uint32_t value;

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    cp_scu_bootmode = value;
}

/* E9870 cp-idt-sa */
static bool cp_get_cp_idt_sa(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_idt_sa;
}

static void cp_set_cp_idt_sa(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_idt_sa = value;
}

/* E9870 cp-tpu */
static bool cp_get_cp_disp_latch(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_disp_latch;
}

static void cp_set_cp_disp_latch(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_disp_latch = value;
}

static bool cp_get_cp_vout_ready(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_vout_ready;
}

static void cp_set_cp_vout_ready(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_vout_ready = value;
}

static bool cp_get_cp_tpu(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_tpu;
}

static void cp_set_cp_tpu(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_tpu = value;
}

/* E9863 cp-vph-ext-window */
static bool cp_get_vph_ext_window(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_vph_ext_window;
}

static void cp_set_vph_ext_window(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_vph_ext_window = value;
}

/* E9865 cp-sio-xfer, cp-sio-idle; E9866 cp-vph-u2-compare, cp-vph-sync-frame */
static bool cp_get_sio_xfer(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_sio_xfer;
}

static void cp_set_sio_xfer(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_sio_xfer = value;
    SONY_A6700_CP_MACHINE(obj)->defon2_explicit |= CP_DEFON2_SIO_XFER;
}

static void cp_get_sio_idle(Object *obj, Visitor *v, const char *name, void *opaque,
                            Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->cp_sio_idle, errp);
}

static void cp_set_sio_idle(Object *obj, Visitor *v, const char *name, void *opaque,
                            Error **errp)
{
    uint32_t n;

    if (!visit_type_uint32(v, name, &n, errp)) {
        return;
    }
    if (n > 0xFF) {
        error_setg(errp, "cp-sio-idle must be 0..255 (0xFF default, 0x00 the other candidate)");
        return;
    }
    SONY_A6700_CP_MACHINE(obj)->cp_sio_idle = n;
}

/* E9873 cp-sio-peer-bonobo */
static bool cp_get_sio_peer_bonobo(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_sio_peer_bonobo;
}

static void cp_set_sio_peer_bonobo(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_sio_peer_bonobo = value;
    SONY_A6700_CP_MACHINE(obj)->defon2_explicit |= CP_DEFON2_SIO_PEER_BONOBO;
}

static char *cp_get_camera_posture(Object *obj, Error **errp)
{
    return g_strdup(cp_siop_up > 0 ? "level" : cp_siop_up < 0 ? "inverted" : "off");
}

static void cp_set_camera_posture(Object *obj, const char *value, Error **errp)
{
    if (!strcmp(value, "level")) {
        cp_siop_up = 1;
    } else if (!strcmp(value, "inverted")) {
        cp_siop_up = -1;
    } else if (!strcmp(value, "off")) {
        cp_siop_up = 0;
    } else {
        error_setg(errp, "cp-camera-posture: level, inverted or off, not '%s'", value);
    }
}

static bool cp_get_vph_u2_compare(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->vph_u2_compare;
}

static void cp_set_vph_u2_compare(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->vph_u2_compare = value;
}

static bool cp_get_vph_sync_frame(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->vph_sync_frame;
}

static void cp_set_vph_sync_frame(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->vph_sync_frame = value;
}

/* E9848 cp-sio-window */
static bool cp_get_sio_window(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_sio_window;
}

static void cp_set_sio_window(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_sio_window = value;
    SONY_A6700_CP_MACHINE(obj)->defon2_explicit |= CP_DEFON2_SIO_WINDOW;
}

static bool cp_get_audio(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_audio;
}

static void cp_set_audio(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_audio = value;
}

static bool cp_get_sacore(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_sacore;
}

static void cp_set_sacore(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_sacore = value;
}

/* E9470 cp-jpeg */
static bool cp_get_jpeg(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_jpeg;
}

static void cp_set_jpeg(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_jpeg = value;
}

/* E9502/E9503 cp-gpe: "off" (default), "fifo" or "sync"; any other value is refused */
static char *cp_get_gpe(Object *obj, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    return g_strdup(s->cp_gpe ? s->cp_gpe : "off");
}

static void cp_set_gpe(Object *obj, const char *value, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    if (strcmp(value, "off") && strcmp(value, "fifo") && strcmp(value, "sync")) {
        error_setg(errp, "cp-gpe: '%s' is not one of off, fifo, sync", value);
        return;
    }
    g_free(s->cp_gpe);
    s->cp_gpe = strcmp(value, "off") ? g_strdup(value) : NULL;
}

static bool cp_get_adam_stub(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->adam_stub;
}

static void cp_set_adam_stub(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->adam_stub = value;
}

static char *cp_get_adam_stub_status(Object *obj, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    return g_strdup(s->adam_stub_status ? s->adam_stub_status : "");
}

static void cp_set_adam_stub_status(Object *obj, const char *value, Error **errp)
{
    SonyA6700CpState *s = SONY_A6700_CP_MACHINE(obj);

    g_free(s->adam_stub_status);
    s->adam_stub_status = g_strdup(value);
}

static void cp_get_adam_rdy_ns(Object *obj, Visitor *v, const char *name, void *opaque,
                               Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->adam_stub_rdy_ns, errp);
}

static void cp_set_adam_rdy_ns(Object *obj, Visitor *v, const char *name, void *opaque,
                               Error **errp)
{
    uint32_t n;

    if (!visit_type_uint32(v, name, &n, errp)) {
        return;
    }
    if (n == 0) {
        error_setg(errp, "adam-stub-rdy-ns must be > 0");
        return;
    }
    SONY_A6700_CP_MACHINE(obj)->adam_stub_rdy_ns = n;
}

/* plan AI adam (file-scope cp_adam_model; the explicit flag keeps an inert default silent) */
static bool cp_get_adam(Object *obj, Error **errp)
{
    return cp_adam_model;
}

static void cp_set_adam(Object *obj, bool value, Error **errp)
{
    cp_adam_model = value;
    cp_adam_model_explicit = true;
}

/* E9598 cp-vph-sync */
static bool cp_get_vph_sync(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->vph_sync;
}

static void cp_set_vph_sync(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->defon_explicit |= CP_DEFON_VPH_SYNC;
    SONY_A6700_CP_MACHINE(obj)->vph_sync = value;
}

/* E9644 cp-vph-pnl-frame (opt-in until verified) */
static bool cp_get_vph_pnl_frame(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->vph_pnl_frame;
}

static void cp_set_vph_pnl_frame(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->vph_pnl_frame = value;
    SONY_A6700_CP_MACHINE(obj)->defon_explicit |= CP_DEFON_VPH_PNL_FRAME;
}

/* E9797 cp-vph-line-frame (default on) */
static bool cp_get_vph_line_frame(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->vph_line_frame;
}

static void cp_set_vph_line_frame(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->vph_line_frame = value;
    SONY_A6700_CP_MACHINE(obj)->defon_explicit |= CP_DEFON_VPH_LINE_FRAME;
}

/*
 * E9772 cp-lens-detect-open (default on): the lens-detect line reads 1 from reset, the level of a
 * body with no lens on the mount.  Contract (prism-research evidence E9772, cpapp-b.bin):
 *   - LIF reads the line through 0xA2CA9E: GPIO read 0xBDB09A(port, pin) of the pair stored at
 *     0x1939BE4 / 0x1939BE8, inverted; 1 = lens on the mount (active low [O static]).
 *   - The pair comes from Backup ids 0x00F90AA4 / 0x00F90AA5 (init 0xA2C8AE); the camera's own
 *     values (map B) are port 17, pin 21 [O].
 *   - With the line low and no lens model, LIF powers the lens, gets no answer and parks in state
 *     0xF1 (detach retry); the capture status byte that gates the mode-sequencer command 0x23 of
 *     module 3 then stays 0.
 * [A] No lens is modelled, so the mount is empty; the pad then reads high (pull-up [I]).
 * File-scope so that the machine state layout is unchanged (emulators AGENTS.md section 10).
 */
static bool cp_lens_detect_open = true;

/* cp-lens (default on; =off: empty mount): contract in hw/misc/a6700-lens.c */
static bool cp_lens = true;

/*
 * cp-lens-mf (default on): the AF/MF switch of that lens stands at MF [A]; =off: at AF.  [O] the CP
 * reads it from its per-V block 7 (0x40141C).  MF until the lens focuses: in AF the CP confirms focus and
 * takes a still (cp-fopd-events), but the lens does not move and no detection data exists.
 */
static bool cp_lens_mf = true;

/*
 * cp-aspi (default on; =off: no SPI master, the CP stops at its first access): the CP's serial link to Adam's
 * PL022 with its DMA, hw/misc/a6700-aspi.c.  Board wires [I]: CP P0.7 (request pulse, pin ids 0x00F90B1E/1F, live
 * RAM) -> Adam port 3 pin 4 (the pin that starts its SPI service [O]); Adam port 3 pin 6 (ready toggle 0xFE1FF28 [O])
 * -> CP port 0x11 pin 4 (GPIOINT input 4, INTID 0x124, handler 0x62D977 [O]).
 */

static bool cp_get_aspi(Object *obj, Error **errp)
{
    return cp_aspi;
}

static void cp_set_aspi(Object *obj, bool value, Error **errp)
{
    cp_aspi = value;
}

static bool cp_get_lens_mf(Object *obj, Error **errp)
{
    return cp_lens_mf;
}

static void cp_set_lens_mf(Object *obj, bool value, Error **errp)
{
    cp_lens_mf = value;
}

static bool cp_get_opd(Object *obj, Error **errp)
{
    return cp_opd;
}

static void cp_set_opd(Object *obj, bool value, Error **errp)
{
    cp_opd = value;
}

static bool cp_get_dgain(Object *obj, Error **errp)
{
    return cp_dgain;
}

static void cp_set_dgain(Object *obj, bool value, Error **errp)
{
    cp_dgain = value;
}

static bool cp_get_fopd_events(Object *obj, Error **errp)
{
    return cp_fopd_events;
}

static void cp_set_fopd_events(Object *obj, bool value, Error **errp)
{
    cp_fopd_events = value;
}

static void cp_get_lens_scene(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &cp_lens_scene, errp);
}

static void cp_set_lens_scene(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &cp_lens_scene, errp);
}

static bool cp_get_lens(Object *obj, Error **errp)
{
    return cp_lens;
}

static void cp_set_lens(Object *obj, bool value, Error **errp)
{
    cp_lens = value;
}

static bool cp_get_lens_detect_open(Object *obj, Error **errp)
{
    return cp_lens_detect_open;
}

static void cp_set_lens_detect_open(Object *obj, bool value, Error **errp)
{
    cp_lens_detect_open = value;
}

/* cp-frc-2mhz (default on): see the contract at cp_frc_unit_ns(). */
static bool cp_get_frc_2mhz(Object *obj, Error **errp)
{
    return cp_frc_2mhz;
}

static void cp_set_frc_2mhz(Object *obj, bool value, Error **errp)
{
    cp_frc_2mhz = value;
}

/* E9770 cp-mtg-ref-tick (opt-in until verified) */
static bool cp_get_mtg_ref_tick(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->mtg_ref_tick;
}

static void cp_set_mtg_ref_tick(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->mtg_ref_tick = value;
}

/* E9767 cp-camv-sync (opt-in until verified) */
static bool cp_get_camv_dmy(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->camv_dmy;
}

static void cp_set_camv_dmy(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->camv_dmy = value;
}

static bool cp_get_camv_sync(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->camv_sync;
}

static void cp_set_camv_sync(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->camv_sync = value;
}

/* E9551 cp-mtg-recv-tick / cp-mtg-recv-period-ns */
static bool cp_get_mtg_recv_tick(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->mtg_recv_tick;
}

static void cp_set_mtg_recv_tick(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->mtg_recv_tick = value;
}

/* E9607 cp-mtg-status */
static bool cp_get_mtg_status(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->mtg_status;
}

static void cp_set_mtg_status(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->mtg_status = value;
}

static void cp_get_mtg_recv_period_ns(Object *obj, Visitor *v, const char *name,
                                      void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->mtg_recv_period_ns, errp);
}

static void cp_set_mtg_recv_period_ns(Object *obj, Visitor *v, const char *name,
                                      void *opaque, Error **errp)
{
    uint32_t n;

    if (!visit_type_uint32(v, name, &n, errp)) {
        return;
    }
    if (n != 0 && n < 100000) {
        error_setg(errp, "cp-mtg-recv-period-ns must be 0 (off) or >= 100000");
        return;
    }
    SONY_A6700_CP_MACHINE(obj)->mtg_recv_period_ns = n;
}

/* E9634 DIAGNOSTIC STAND-IN options (default off): unit-2 input -1 (off) or 0..31. */
static void cp_get_evr_diag_pulse(Object *obj, Visitor *v, const char *name,
                                  void *opaque, Error **errp)
{
    int32_t n = SONY_A6700_CP_MACHINE(obj)->evr_diag_input;

    visit_type_int32(v, name, &n, errp);
}

static void cp_set_evr_diag_pulse(Object *obj, Visitor *v, const char *name,
                                  void *opaque, Error **errp)
{
    int32_t n;

    if (!visit_type_int32(v, name, &n, errp)) {
        return;
    }
    if (n < -1 || n > 31) {
        error_setg(errp, "cp-evr-diag-pulse must be -1 (off) or a unit-2 event input 0..31");
        return;
    }
    SONY_A6700_CP_MACHINE(obj)->evr_diag_input = n;
}

static void cp_get_evr_diag_period_ns(Object *obj, Visitor *v, const char *name,
                                      void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->evr_diag_period_ns, errp);
}

static void cp_set_evr_diag_period_ns(Object *obj, Visitor *v, const char *name,
                                      void *opaque, Error **errp)
{
    uint32_t n;

    if (!visit_type_uint32(v, name, &n, errp)) {
        return;
    }
    if (n != 0 && (n < 100000 || n > 1000000000)) {
        error_setg(errp, "cp-evr-diag-period-ns must be 0 (off) or 100000..1000000000");
        return;
    }
    SONY_A6700_CP_MACHINE(obj)->evr_diag_period_ns = n;
}

/* E9432 cp-rr-slice-ns */
static void cp_get_rr_slice_ns(Object *obj, Visitor *v, const char *name, void *opaque,
                               Error **errp)
{
    visit_type_uint32(v, name, &SONY_A6700_CP_MACHINE(obj)->rr_slice_ns, errp);
}

static void cp_set_rr_slice_ns(Object *obj, Visitor *v, const char *name, void *opaque,
                               Error **errp)
{
    uint32_t n;

    if (!visit_type_uint32(v, name, &n, errp)) {
        return;
    }
    if (n != 0 && n < 10000) {
        error_setg(errp, "cp-rr-slice-ns must be 0 (off) or >= 10000");
        return;
    }
    SONY_A6700_CP_MACHINE(obj)->rr_slice_ns = n;
}

static void sony_a6700_cp_instance_init(Object *obj)
{
    SONY_A6700_CP_MACHINE(obj)->cp_cores = CP_MAX_CORES;
    SONY_A6700_CP_MACHINE(obj)->adam_stub_rdy_ns = 1000000;  /* E9428 [A] 1 ms */
    SONY_A6700_CP_MACHINE(obj)->loader = false;
    SONY_A6700_CP_MACHINE(obj)->loader_exec = false;
    SONY_A6700_CP_MACHINE(obj)->pcie_ep = false;
    SONY_A6700_CP_MACHINE(obj)->timer_irq = true;
    SONY_A6700_CP_MACHINE(obj)->dma_window = true;
    SONY_A6700_CP_MACHINE(obj)->aif_window = true;
    SONY_A6700_CP_MACHINE(obj)->aif_window2 = true;
    SONY_A6700_CP_MACHINE(obj)->vph_window = true;
    SONY_A6700_CP_MACHINE(obj)->cp_vph_ext_window = true;
    SONY_A6700_CP_MACHINE(obj)->cp_adc = true;
    SONY_A6700_CP_MACHINE(obj)->cp_tpu = true;
    SONY_A6700_CP_MACHINE(obj)->cp_disp_latch = true;       /* E9882 */
    SONY_A6700_CP_MACHINE(obj)->cp_vout_ready = true;       /* E9883 */
    SONY_A6700_CP_MACHINE(obj)->cp_reg_store = true;
    SONY_A6700_CP_MACHINE(obj)->cp_gpioint = true;
    SONY_A6700_CP_MACHINE(obj)->cp_evsel_u1 = true;
    SONY_A6700_CP_MACHINE(obj)->vph_u2_compare = true;      /* E9866 */
    SONY_A6700_CP_MACHINE(obj)->vph_sync_frame = true;      /* E9866 */
    SONY_A6700_CP_MACHINE(obj)->cp_sio_idle = 0x00;         /* E9865 [A] */
    SONY_A6700_CP_MACHINE(obj)->aif_family = 9;
    SONY_A6700_CP_MACHINE(obj)->f348_window = true;
    SONY_A6700_CP_MACHINE(obj)->sgc_irq = true;
    SONY_A6700_CP_MACHINE(obj)->zpd_window = true;
    SONY_A6700_CP_MACHINE(obj)->camtdl_window = true;
    SONY_A6700_CP_MACHINE(obj)->tdlaif_ports = 3;
    SONY_A6700_CP_MACHINE(obj)->camtdl_ports = 5;
    SONY_A6700_CP_MACHINE(obj)->rdcl0_groups = 0;
    SONY_A6700_CP_MACHINE(obj)->dmac_model = true;
    a6700_runctl_init_defaults(&SONY_A6700_CP_MACHINE(obj)->rc);
    SONY_A6700_CP_MACHINE(obj)->cp_link = g_strdup("");
    SONY_A6700_CP_MACHINE(obj)->mmio_stop = true;
    SONY_A6700_CP_MACHINE(obj)->mmio_trace = false;
    SONY_A6700_CP_MACHINE(obj)->ospi_model = true;
    SONY_A6700_CP_MACHINE(obj)->gap_hs_latch = true;
    SONY_A6700_CP_MACHINE(obj)->gap_prc_ports = true;
    SONY_A6700_CP_MACHINE(obj)->vfxmix = true;
    SONY_A6700_CP_MACHINE(obj)->cp_panel = true;
    SONY_A6700_CP_MACHINE(obj)->gap_scu_cmd = true;
    SONY_A6700_CP_MACHINE(obj)->gap_adc_irq = true;
    SONY_A6700_CP_MACHINE(obj)->ospi_flash = false;
    SONY_A6700_CP_MACHINE(obj)->pc_sample = false;
    SONY_A6700_CP_MACHINE(obj)->cp_dram_ext = true;
    SONY_A6700_CP_MACHINE(obj)->cp_live_windows = true;   /* CP-02, E9605 pattern */
    SONY_A6700_CP_MACHINE(obj)->cp_memcfg4_device = true; /* CP-03, E9605 pattern */
    SONY_A6700_CP_MACHINE(obj)->pc_sample_probe = g_strdup("");
    SONY_A6700_CP_MACHINE(obj)->pc_sample_window = g_strdup("");
    SONY_A6700_CP_MACHINE(obj)->ospi_flash_image = g_strdup("");
    SONY_A6700_CP_MACHINE(obj)->ospi_nor = false;     /* needs an image */
    SONY_A6700_CP_MACHINE(obj)->bootrom = g_strdup(""); /* needs a ROM input */
    /*
     * E9605 owner decision 2026-12-08: pure hardware models default ON (=off for
     * flag-off controls).  Kept off: cp-loader, cp-loader-exec (boot-mode
     * alternative needing the loader preloads), cp-pcie-ep (host-made JUMP answer),
     * adam-stub* (declared-script stand-in, excluded by adam), cp-ospi-flash (needs
     * an image), cp-rdcl0-groups, cp-mtg-recv-period-ns (PROBE), cp-rr-slice-ns,
     * cp-link-snap (harness-managed), mmio-stop (fail-closed guard), debug/trace.
     * plan AI: cp-dma330 is default on (cp-dma-window is its =off fallback), adam is default on.
     */
    SONY_A6700_CP_MACHINE(obj)->dma330 = true;
    SONY_A6700_CP_MACHINE(obj)->cp_jpeg = true;
    SONY_A6700_CP_MACHINE(obj)->cp_sacore = true;
    SONY_A6700_CP_MACHINE(obj)->cp_audio = true;
    SONY_A6700_CP_MACHINE(obj)->cp_gpe = g_strdup("sync");
    SONY_A6700_CP_MACHINE(obj)->mtg_recv_tick = true;
    SONY_A6700_CP_MACHINE(obj)->mtg_status = true;
    /* Owner decision 2026-12-10: hardware models are integrated default on (=off is the control). */
    SONY_A6700_CP_MACHINE(obj)->vph_pnl_frame = true;
    SONY_A6700_CP_MACHINE(obj)->vph_line_frame = true;
    SONY_A6700_CP_MACHINE(obj)->camv_sync = true;
    SONY_A6700_CP_MACHINE(obj)->camv_dmy = true;
    SONY_A6700_CP_MACHINE(obj)->mtg_ref_tick = true;
    SONY_A6700_CP_MACHINE(obj)->vph_sync = true;
    SONY_A6700_CP_MACHINE(obj)->cp_link_bell_out = true;
    SONY_A6700_CP_MACHINE(obj)->cp_link_peer_pull = true;
    SONY_A6700_CP_MACHINE(obj)->cp_link_peer_pull_split = true;
    SONY_A6700_CP_MACHINE(obj)->cp_link_dram_write = true;
    /* E9634 DIAGNOSTIC STAND-IN, default off (-1): cp-evr-diag-pulse, cp-evr-diag-period-ns. */
    SONY_A6700_CP_MACHINE(obj)->evr_diag_input = -1;
    /* E9813 STAND-IN, default off (0 ms); no preset or rung sets it. */
    SONY_A6700_CP_MACHINE(obj)->standin_wake_ms = 0;
    SONY_A6700_CP_MACHINE(obj)->standin_wake_ms2 = 0;   /* E9817: second fire, default off */
    SONY_A6700_CP_MACHINE(obj)->standin_wake_rewind = false;   /* E9821: default off */
    SONY_A6700_CP_MACHINE(obj)->standin_wake_slot_pa = 0;   /* E9815: 0 = compute from the live tail */
    SONY_A6700_CP_MACHINE(obj)->standin_wake_body_off = 0x1E000;
    SONY_A6700_CP_MACHINE(obj)->standin_wake_bell_ch = 0;
    /* 2026-12-13 owner decision: every frontier option is default-on; inert without prerequisite (a6700_defon_resolve) */
    SONY_A6700_CP_MACHINE(obj)->cp_sio_window = true;
    SONY_A6700_CP_MACHINE(obj)->cp_sio_xfer = true;
    SONY_A6700_CP_MACHINE(obj)->cp_sio_peer_bonobo = true;
}

A6700_TIMEBASE_DEFINE_PROPS(sony_a6700_cp, SonyA6700CpState)
A6700_RUNCTL_DEFINE_PROPS(sony_a6700_cp, SonyA6700CpState)
A6700_UART_TAP_DEFINE_PROPS(sony_a6700_cp, SonyA6700CpState)

static void sony_a6700_cp_class_init(ObjectClass *oc, A6700_CLASS_DATA *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Sony ILCE-6700 co-processor firmware research machine";
    mc->init = sony_a6700_cp_init;
    mc->max_cpus = CP_MAX_CORES;
    mc->default_cpus = CP_MAX_CORES;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a15");
    mc->default_ram_size = 0;
    mc->no_cdrom = true;
    mc->no_floppy = true;
    mc->no_parallel = true;

    object_class_property_add_str(oc, "cp-image", cp_get_image, cp_set_image);
    object_class_property_set_description(oc, "cp-image",
                                          "[param] Flat CP image loaded and entered at 0x00108000 "
                                          "(required unless cp-bootrom is set)");
    object_class_property_add(oc, "cp-cores", "uint32", cp_get_cores, cp_set_cores,
                              NULL, NULL);
    object_class_property_set_description(oc, "cp-cores",
                                          "[param] Number of CP cores, 1..4 (default 4)");
    object_class_property_add_str(oc, "tomco", cp_get_tomco, cp_set_tomco);
    object_class_property_set_description(oc, "tomco",
                                          "[param] File loaded at PA 0x00100000 before reset "
                                          "(default: none)");
    object_class_property_add_str(oc, "backup", cp_get_backup, cp_set_backup);
    object_class_property_set_description(oc, "backup",
                                          "[param] Backup.bin loaded at PA 0x04000000 "
                                          "before reset (default: none)");
    object_class_property_add_bool(oc, "cp-loader", cp_get_loader, cp_set_loader);
    object_class_property_set_description(oc, "cp-loader",
                                          "[stand-in] Map the 0xFE000000/0xFE800000 loader windows "
                                          "as 5 MiB RAM each (default: off, fail-closed)");
    object_class_property_add_bool(oc, "cp-loader-exec", cp_get_loader_exec,
                                   cp_set_loader_exec);
    object_class_property_set_description(oc, "cp-loader-exec",
                                          "[stand-in] Reset cortex-a53 cores at 0xFE049000 in EL3 with "
                                          "EL2, map 0x8_00000000 over the first 256 MiB of "
                                          "DRAM and let the loader eret to 0x00108000 "
                                          "(requires cp-loader=on; the loader releases "
                                          "cp-cores 2..4 through 0xFE005000; default: off)");
    object_class_property_add_str(oc, "cp-pcie-ep", cp_get_pcie_ep, cp_set_pcie_ep);
    object_class_property_set_description(oc, "cp-pcie-ep",
                                          "[param] Answer JUMP (0x504D554A) on reads of PA "
                                          "0x00107F00 while it holds STBY (0x59425453); "
                                          "'respond' enables it (requires cp-loader-exec=on; "
                                          "default: off)");
    object_class_property_add_str(oc, "cp-preload", cp_get_preload, cp_set_preload);
    object_class_property_set_description(oc, "cp-preload",
                                          "[param] Semicolon-separated ADDR=PATH reset-time blobs "
                                          "inside mapped RAM (default: none)");
    object_class_property_add_bool(oc, "mmio-stop", cp_get_mmio_stop,
                                   cp_set_mmio_stop);
    object_class_property_set_description(oc, "mmio-stop",
                                          "[stand-in] Exit 2 on the first unmapped access (default: on); "
                                          "off logs the first 64 distinct addresses and "
                                          "returns 0 (diagnostic only)");
    object_class_property_add_str(oc, "log-level", cp_get_log_level, cp_set_log_level);
    object_class_property_set_description(oc, "log-level",
                                          "[diagnostic] summary (default): high-frequency diagnostic lines "
                                          "(MMIO-TRACE) are written for the first 64 per "
                                          "(op, addr, pc), the DMA330 pl330-reg exec lines for "
                                          "the first 64 per (pc, op), later ones are counted and "
                                          "summarised at exit; full: every line, as before");
    object_class_property_add_bool(oc, "mmio-trace", cp_get_mmio_trace,
                                   cp_set_mmio_trace);
    object_class_property_set_description(oc, "mmio-trace",
                                          "[diagnostic] Log every catch-all access to stderr as an "
                                          "MMIO-TRACE line (default: off); logging only, the "
                                          "access result is unchanged");
    object_class_property_add_bool(oc, "cp-timer-irq", cp_get_timer_irq,
                                   cp_set_timer_irq);
    object_class_property_set_description(oc, "cp-timer-irq",
                                          "[model] Raise the PBL timer compare-match IRQ: the "
                                          "a6700-timer compare event on GIC INTIDs 413..428 "
                                          "(channels 0..15, the image's static INTNO table at "
                                          "0x00E8CB04) instead of plain storage with no "
                                          "compare event (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-dma-window", cp_get_dma_window,
                                   cp_set_dma_window);
    object_class_property_set_description(oc, "cp-dma-window",
                                          "[model] Map the two PL330/DMA330 controller pages "
                                          "0xF1056000/0xF1057000 (4 KiB each) as plain "
                                          "storage, reset 0 = idle, no command execution "
                                          "and no completion IRQ (default: on (E9605), =off for a control, fail-closed)");
    object_class_property_add_bool(oc, "cp-aif-window", cp_get_aif_window,
                                   cp_set_aif_window);
    object_class_property_set_description(oc, "cp-aif-window",
                                          "[model] Map the AIF/AIC port register page 0xF3411000 "
                                          "(4 KiB, port rows 6/16/30/32) as plain storage, "
                                          "reset 0, no status bit, no clock gate and no "
                                          "transfer; the other port pages stay unmapped "
                                          "(default: on (E9605), =off for a control, fail-closed)");
    object_class_property_add_bool(oc, "cp-aif-window2", cp_get_aif_window2,
                                   cp_set_aif_window2);
    object_class_property_set_description(oc, "cp-aif-window2",
                                          "[model] Map the AIF/AIC port register page 0xF3511000 "
                                          "(4 KiB, port rows 7/17/31/33, the CAM1 copy of "
                                          "the 0xF3411000 page) as plain storage, reset 0, "
                                          "no status bit, no clock gate and no transfer; "
                                          "independent from cp-aif-window, the other port "
                                          "pages stay unmapped (default: on (E9605), =off for a control, fail-closed)");
    object_class_property_add_bool(oc, "cp-vph-window", cp_get_vph_window,
                                   cp_set_vph_window);
    object_class_property_set_description(oc, "cp-vph-window",
                                          "[model] [A] Map the first VPH page 0xF42A0000 (4 KiB) as "
                                          "plain storage, reset 0, no status bit, no "
                                          "interrupt, no side effect; a placeholder, not a "
                                          "hardware contract (default: on (E9605), =off for a control, fail-closed)");
    object_class_property_add(oc, "cp-aif-family", "uint32", cp_get_aif_family,
                              cp_set_aif_family, NULL, NULL);
    object_class_property_set_description(oc, "cp-aif-family",
                                          "[param] Map the first N (0..9) pages of the measured "
                                          "remaining AIF/AIC port order 0xF3C11000, "
                                          "0xF3822000, 0xF3922000, 0xF3C22000, "
                                          "0xF3832000, 0xF3932000, 0xF3C32000, "
                                          "0xF3580000, 0xF3582000 as plain 4 KiB storage "
                                          "(reset 0, no status bit, no clock gate, no "
                                          "transfer); only the pages up to N exist, no "
                                          "wide window, page N+1 stays fail-closed "
                                          "(E9237 §8.2, E9245; default: 9 (E9605), 0 for a control)");
    object_class_property_add_bool(oc, "cp-sgc-irq", cp_get_sgc_irq, cp_set_sgc_irq);
    object_class_property_set_description(oc, "cp-sgc-irq",
                                          "[model] SGC1 frame interrupt (INTID 48 [I]): group A at a frame start, "
                                          "B at its readout end, anchored to the live view frame, else 59.94 Hz [A]; "
                                          "paces the still frame into the raw ports 0xF3411380/0xF3511380 "
                                          "(with cp-camcore-events) (default: on)");
    object_class_property_add_bool(oc, "cp-f348-window", cp_get_f348_window,
                                   cp_set_f348_window);
    object_class_property_set_description(oc, "cp-f348-window",
                                          "[model] Map exactly the four measured 4 KiB "
                                          "sub-pages of the CamCore IIF/SGC "
                                          "group 0xF3480000, 0xF3481000, "
                                          "0xF3483000, 0xF3485000 as plain "
                                          "storage (reset 0, no side effect, "
                                          "no status, no interrupt, no clock, "
                                          "no transfer); 0xF3482000, "
                                          "0xF3484000 and everything above "
                                          "0xF3485FFF stay fail-closed "
                                          "(E9247; default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-zpd-window", cp_get_zpd_window,
                                   cp_set_zpd_window);
    object_class_property_set_description(oc, "cp-zpd-window",
                                          "[model] Map exactly the one measured ZPD "
                                          "CamCore 4 KiB page 0xF5800000 "
                                          "(E9260) as plain storage, reset 0; "
                                          "the +0x904 status/ack word reads 0 "
                                          "and discards writes, and "
                                          "0xF5801000, 0xF5807000, "
                                          "0xF5808000..0xF580FFFF stay "
                                          "fail-closed (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-camtdl-window", cp_get_camtdl_window,
                                   cp_set_camtdl_window);
    object_class_property_set_description(oc, "cp-camtdl-window",
                                          "[model] Map exactly the one measured CamTdl "
                                          "control 4 KiB page 0xF3400000 "
                                          "(E9262) as plain storage, reset 0, "
                                          "writes read back, no exception word "
                                          "and no side effect; 0xF3401000, "
                                          "0xF3402000 and "
                                          "0xF3403000..0xF340FFFF stay "
                                          "fail-closed (default: on (E9605), =off for a control)");
    object_class_property_add(oc, "cp-tdlaif-ports", "uint32",
                              cp_get_tdlaif_ports, cp_set_tdlaif_ports,
                              NULL, NULL);
    object_class_property_set_description(oc, "cp-tdlaif-ports",
                                          "[param] Map the first N (0..3) pages of the "
                                          "measured TDL group AIF order "
                                          "0xF3A2E000, 0xF3A2F000, 0xF3A58000 "
                                          "(E9264, E9277) as plain 4 KiB "
                                          "storage, reset 0, writes read "
                                          "back, no exception word and no "
                                          "side effect; when cp-camtdl-ports "
                                          "covers the same group, the AIC "
                                          "page (0xF382E000, 0xF382F000, "
                                          "0xF3858000) is one alias of the "
                                          "same storage (E9272 [I], E9277 "
                                          "section 5); the hardware status, "
                                          "descriptor producer, transfer, "
                                          "clock and interrupt stay out "
                                          "(default: 3 (E9605), 0 for a control)");
    object_class_property_add(oc, "cp-camtdl-ports", "uint32",
                              cp_get_camtdl_ports, cp_set_camtdl_ports,
                              NULL, NULL);
    object_class_property_set_description(oc, "cp-camtdl-ports",
                                          "[param] Map the first N (0..5) pages of the "
                                          "measured AIC port family order "
                                          "0xF382E000, 0xF382F000, "
                                          "0xF3858000, 0xF40A0000, "
                                          "0xF3C80000 (E9268, E9266) as plain "
                                          "4 KiB storage, reset 0, writes "
                                          "read back, no exception word and "
                                          "no side effect; the hardware-set "
                                          "status bits, the AIF pages "
                                          "0xF3A2E000/0xF3A2F000/0xF3A58000 "
                                          "and any alias region stay out "
                                          "(default: 5 (E9605), 0 for a control)");
    object_class_property_add(oc, "cp-rdcl0-groups", "uint32",
                              cp_get_rdcl0_groups, cp_set_rdcl0_groups,
                              NULL, NULL);
    object_class_property_set_description(oc, "cp-rdcl0-groups",
                                          "[param] Map the first N (0..2) RdcL0 groups "
                                          "(E9291): group 0 at 0xF3410000 "
                                          "(CAM0) and group 1 at 0xF3510000 "
                                          "(CAM1), each as exactly two 4 KiB "
                                          "plain-storage pages B and B+0x2000, "
                                          "reset 0, writes read back, no side "
                                          "effect; B+0x1000 (the AIF port page) "
                                          "is never mapped by this property; "
                                          "ignored (one log line) while "
                                          "cp-camcore=on (plan AG) "
                                          "(default: 0/none)");
    object_class_property_add_bool(oc, "cp-hs-latch", cp_get_gap_hs_latch, cp_set_gap_hs_latch);
    object_class_property_set_description(oc, "cp-hs-latch",
        "[model] E9599: HS page 0xF48081E0 latch strobe self-clears at once (fn 0xA46F5A spin); default: on (E9605), =off for a control");
    object_class_property_add_bool(oc, "cp-prc-ports", cp_get_gap_prc_ports, cp_set_gap_prc_ports);
    object_class_property_set_description(oc, "cp-prc-ports",
        "[model] E9599: map 0xF35A1000 (PRC0 AIC port page) as plain storage; busy bit 31 of +0x204/+0x284 "
        "clears when the stop bit 30 is written; default: on (E9605), =off for a control");
    object_class_property_add_bool(oc, "cp-vfxmix", cp_get_vfxmix, cp_set_vfxmix);
    object_class_property_set_description(oc, "cp-vfxmix",
        "[model] VFXMIX plane mixers 0xF5540000/0xF5550000/0xF5560000: AIC ports R0/R1/W0 with GO/busy, "
        "W1C port status, done INTID 0x76+n, frame sync INTID 0xEF+n from MTG 0xF5410940+0x10n; "
        "transfers read R0/R1 from guest memory and write W0 (16 bpp R4G4B4A4 blend; undecoded modes and "
        "formats are refused by name); default: on, =off for a control");
    object_class_property_add_bool(oc, "cp-panel", cp_get_cp_panel, cp_set_cp_panel);
    object_class_property_set_description(oc, "cp-panel",
        "[model] panel picture: the buffer the CP latches in VPH OSD port R5 (0xF42A1480) at GO, scanned out at the "
        "VPH_PNL tick (needs cp-vph-sync, cp-vph-ext-window and scanout-dir) as rgba4444 over black; an unarmed "
        "port gives a black panel; default: on, =off for a control");
    object_class_property_add_bool(oc, "cp-panel-dcs", cp_get_cp_panel_dcs, cp_set_cp_panel_dcs);
    object_class_property_set_description(oc, "cp-panel-dcs",
        "[model] the rear panel obeys the DCS packets sent through 0xF1250000 +0x06C: address mode "
        "0x36 (bit 6 flips top/bottom, bit 7 left/right [I]) and display off / sleep in = black picture; "
        "needs cp-panel=on (default: on, =off for a control)");
    object_class_property_add_bool(oc, "cp-panel-video", cp_get_cp_panel_video, cp_set_cp_panel_video);
    object_class_property_set_description(oc, "cp-panel-video",
        "[model] video plane of cp-panel: VPH port R4 (0xF42A1400) with GO set is read at the VPH_PNL tick (address "
        "+0x18 bits 9:0 = bits 33:24, +0x20 = bits 23:0; line bytes +0x24, lines +0x2C), GO cleared, the plane "
        "scaled nearest into the window word 0xF42AE230 and the OSD blended over it. The camera's buffer is compressed "
        "YC (codec not decoded); declared stand-in layout [A]: one byte per pixel, 4:2:2 with 4 bits per component, "
        "BT.709 full range; last frame held; R10 not modelled. =off leaves R4 "
        "plain storage (GO stays set). Default on");
    object_class_property_add_str(oc, "scanout-dir", cp_get_scanout_dir, cp_set_scanout_dir);
    object_class_property_set_description(oc, "scanout-dir",
        "[param] directory of the panel picture files of cp-panel (surf0-*.raw/.json, draws.jsonl); "
        "default: none (cp-panel inert)");
    object_class_property_add_bool(oc, "cp-scu-cmd", cp_get_gap_scu_cmd, cp_set_gap_scu_cmd);
    object_class_property_set_description(oc, "cp-scu-cmd",
        "[model] E9599: SCU command block 0xF1388F40..F5F: +0xF48 write-1-to-clear status, completed by the "
        "go write +0xF50 bit 0 (fn 0xBEF642); default: on (E9605), =off for a control");
    object_class_property_add_bool(oc, "cp-adc-irq", cp_get_gap_adc_irq, cp_set_gap_adc_irq);
    object_class_property_set_description(oc, "cp-adc-irq",
        "[model] E9599: ADC0/1 start (+0x04 bit 0) completes at once, status +0x0C bit 0, clear bit 4, "
        "enable bit 8, level IRQ INTID 452/453; default: on (E9605), =off for a control");
    object_class_property_add_bool(oc, "cp-ospi-model", cp_get_ospi_model,
                                   cp_set_ospi_model);
    object_class_property_set_description(oc, "cp-ospi-model",
                                          "[model] Model the OctalSPI controller at 0xF1054000: "
                                          "CONFIG bit 31 idle reads 1, registers are plain storage "
                                          "except the producers 0x2C/0x40/0x60/0x68/0x6C (fail-closed), "
                                          "STIG engine at 0x90 dispatched by chip select (CS1: adam, "
                                          "CS0: cp-ospi-nor); default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-dma330", cp_get_dma330, cp_set_dma330);
    object_class_property_set_description(oc, "cp-dma330",
                                          "[model] E9428/plan AI: QEMU pl330 pair at 0xF1056000/0xF1057000 "
                                          "with the image's INTIDs (replaces cp-dma-window; "
                                          "cp-dma-window is the =off fallback); default: on");
    object_class_property_add_bool(oc, "cp-vph-ext-window", cp_get_vph_ext_window,
                                   cp_set_vph_ext_window);
    object_class_property_set_description(oc, "cp-vph-ext-window",
                                          "[model] E9863: VPH pages 0xF42A1000..0xF42AFFFF (AIC plane "
                                          "read ports 0xF42A1280.., scaler config 0xF42A6100.., "
                                          "reader config 0xF42AE10C..) as plain read/write storage, "
                                          "reset 0, no status bit, interrupt or GO bookkeeping "
                                          "[firmware-derived addresses, E9480/E9481; register "
                                          "semantics beyond read-back unknown] (default: on, =off "
                                          "for a control)");
    object_class_property_add_bool(oc, "cp-sio-xfer", cp_get_sio_xfer, cp_set_sio_xfer);
    object_class_property_set_description(oc, "cp-sio-xfer",
                                          "[model] E9865: CP SIO controller transfer completion on "
                                          "the cp-sio-window channels (needs cp-sio-window=on): a "
                                          "B+0x00 write that sets bit 29 starts a block of "
                                          "8*len*2*(div+1)/47e6 s (len from B+0x0C, div from "
                                          "B+0x14; 100 us fallback), at expiry the first len bytes "
                                          "of B+0x100.. become the bus idle level (cp-sio-idle) "
                                          "and GIC INTID 444+ch is raised while B+0x10 bit 24 is "
                                          "set; an ack write (bit 31/30) or a bit-29 clear drops "
                                          "it. Firmware-derived controller contract (E9862/E9865); "
                                          "bus idle level [A], ack self-clear [A], 8 bits per byte "
                                          "[A], no peer attached (default: on)");
    object_class_property_add_bool(oc, "cp-sio-peer-bonobo", cp_get_sio_peer_bonobo,
                                   cp_set_sio_peer_bonobo);
    object_class_property_set_description(oc, "cp-sio-peer-bonobo",
                                          "[model] E9873: the Bonobo (H8) MCU on SIO channel 4 (needs "
                                          "cp-sio-xfer=on): 40-byte status frames (centred carriage, "
                                          "ready line P11.9 high); download: replies to the "
                                          "0x0E/0x0F/0x0D frames with the running 16-bit word sum of the "
                                          "data received earlier (RX bytes 4,5) and cmd<<4 in byte 3 of "
                                          "0x0D frames, the values the CP reply parsers 0xA50490 and "
                                          "0xA50922 accept [A: not firmware-derived hardware]; other "
                                          "channels and unparsable frames keep the idle fill "
                                          "(default: on)");
    object_class_property_add_str(oc, "cp-camera-posture", cp_get_camera_posture, cp_set_camera_posture);
    object_class_property_set_description(oc, "cp-camera-posture",
                                          "[model] the acceleration vectors in the MCU status frames of "
                                          "cp-sio-peer-bonobo: level (default), inverted or off (zero "
                                          "vectors)");
    object_class_property_add(oc, "cp-sio-idle", "uint32", cp_get_sio_idle, cp_set_sio_idle,
                              NULL, NULL);
    object_class_property_set_description(oc, "cp-sio-idle",
                                          "[param] E9865: byte the cp-sio-xfer receive data "
                                          "window holds after a block with no peer attached "
                                          "(0..255; 0x00 default: the sibling a6400/a7c SIO model "
                                          "answers zeros when no peer exists, E7C bring-up 7.10; "
                                          "0xFF floating line stays selectable) [A] "
                                          "(default: 0)");
    object_class_property_add_bool(oc, "cp-vph-u2-compare", cp_get_vph_u2_compare,
                                   cp_set_vph_u2_compare);
    object_class_property_set_description(oc, "cp-vph-u2-compare",
                                          "[model] E9866: the unit-2 one-shot timer value is a "
                                          "compare value on the free-running FRC counter (+0xE0, "
                                          "origin at run start [A]) and the unit-2 sync event "
                                          "stores the counter in the channel latch (+0x20+4k), as "
                                          "cp-camv-sync does for unit 0 (the firmware arms "
                                          "latch+4170, then previous+4170); needs cp-vph-sync=on "
                                          "(default: on, =off for a control: relative delay)");
    object_class_property_add_bool(oc, "cp-vph-sync-frame", cp_get_vph_sync_frame,
                                   cp_set_vph_sync_frame);
    object_class_property_set_description(oc, "cp-vph-sync-frame",
                                          "[model] E9866: unit-2 sync inputs 24/25 fire once per "
                                          "frame, i.e. on every second VPH_PNL tick (33.366 ms; "
                                          "VPH_PNL, VFC2 and input 15 keep the tick period). The "
                                          "2:1 relation is inferred [I] from the firmware's timer "
                                          "slice design (8 x 4170 us, E9794); the PAL case "
                                          "(input 25, 40 ms) is not separately derived; needs "
                                          "cp-vph-sync=on (default: on, =off for a control)");
    object_class_property_add_bool(oc, "cp-adc", cp_get_cp_adc, cp_set_cp_adc);
    object_class_property_set_description(oc, "cp-adc",
        "[model] E9870: CP PBL ADC units 0xF1040000/0xF1041000 (INTID 452/453), a port of the AP "
        "a6700-pbl-adc model and of the sibling qemu-a6400 cxd90014_adc.c (same IP family, not "
        "vendor truth): +0x04 bit 0 start latches the 12 results (+0x14 + 4*port) of the +0x00 "
        "mask, busy +0x10 bit 0 for the latency, then done +0x0C bit 0 (read-only); +0x0C bit 4 "
        "ack strobe (not stored); level IRQ = done AND +0x0C bit 8; continuous mode +0x08 == 2 "
        "re-converts every 10 ms [I, sibling]; a6700-specific: 0x1000 stride, INTID 452+unit; "
        "[A] 1 us latency, [A] results read 0x3FF (released) except the idle control levels "
        "(bv-controls; cp-adc-port changes them); supersedes cp-adc-irq (default: on, =off restores cp-adc-irq)");
    object_class_property_add_str(oc, "cp-adc-port", cp_get_adc_port, cp_set_adc_port);
    object_class_property_set_description(oc, "cp-adc-port",
        "[harness] bv-controls: CP PBL ADC level per port, <unit>.<port>=<value> (10-bit, e.g. "
        "0.11=0x200) separated by '/'; read by the next scan of that unit (idle levels: lever "
        "Photo, dial S, monitor channels at the real sample, others 0x3FF)");
    object_class_property_add_str(oc, "cp-gpio-pin", cp_get_gpio_pin, cp_set_gpio_pin);
    object_class_property_set_description(oc, "cp-gpio-pin",
        "[harness] bv-controls: CP GPIO input level, <port>.<pin>=<0|1> separated by '/' (e.g. "
        "17.9=0); goes through the a6700-gpio input line and the cp-gpioint interrupt stage");
    object_class_property_add_bool(oc, "cp-input", cp_get_cp_input, cp_set_cp_input);
    object_class_property_set_description(oc, "cp-input",
        "[model] touch controller on CP i2c0 (0x20, INT P17.20), rear dial and control wheel on TPU units 4/5, "
        "front dial on the FG capture block; contracts from cpapp-b.bin (default: on, =off leaves the "
        "i2c0 and FG words plain storage)");
    object_class_property_add_str(oc, "cp-dial", cp_get_dial, cp_set_dial);
    object_class_property_set_description(oc, "cp-dial",
        "[harness] turn a dial: rear|wheel|front:+n|-n detents (positive = clockwise [A])");
    object_class_property_add_str(oc, "cp-touch", cp_get_touch, cp_set_touch);
    object_class_property_set_description(oc, "cp-touch",
        "[harness] finger on the panel: x,y,down|move|up in 720x480 panel coordinates");
    object_class_property_add_bool(oc, "cp-evsel-u1", cp_get_cp_evsel_u1, cp_set_cp_evsel_u1);
    object_class_property_set_description(oc, "cp-evsel-u1",
        "[model] E9870: event-router unit 1 at 0xF4840000, a mirror of the unit-2 model (same IP "
        "family as the sibling qemu-a6400 cxd90014_evsel.c, not vendor truth): status +0x04, "
        "write-1-to-clear +0x08, mask +0x0C, enable +0x10 -> level INTID 0x27 [I], timer status "
        "+0xF4/enable +0xF8/clear +0xFC -> level INTID 0x28 [I], one-shot timers +0x110+8k as "
        "compare values on the free-running FRC counter +0xE0 [A origin at run start]; no event "
        "source and no synthetic input events (default: on, =off restores the plain-storage page)");
    object_class_property_add_bool(oc, "cp-uart", cp_get_cp_uart, cp_set_cp_uart);
    object_class_property_set_description(oc, "cp-uart",
        "[model] E6700002: PL011 channels 1..3 at 0xF1001000/2000/3000 (channel 0 at 0xF1000000 "
        "is always a PL011); [W] the A7IV Cetus uart.h gives UART_BASE(ch) = 0xF1000000 + ch*0x1000 "
        "for 4 channels, [I] same IP on the a6700 CP LSI; a6700 [O] for ch1 only (cpapp CR/IMSC), "
        "ch2/ch3 default-on by owner decision without a6700 observation [A]; replaces the plain-storage stand-in "
        "0xF1001000 of cp-reg-store; output goes to the -serial backend of that index when given "
        "(otherwise dropped), IRQs unwired [U], no receive data (default: on, =off restores the "
        "stand-in page and leaves 0xF1002000/3000 in the fail-closed catch-all)");
    object_class_property_add(oc, "cp-bootmode", "uint32", cp_get_cp_bootmode, cp_set_cp_bootmode,
                              NULL, NULL);
    object_class_property_set_description(oc, "cp-bootmode",
        "[param] E6700002: value of the read-only SCU strap word 0xF1388F10 (BOOTMODE) [O A7IV Cetus "
        "ROM 0xFFFF1594: bit2 = SPI monitor, bit1 = raw NOR read without EXBL header; bit0 has no CP "
        "meaning here: upstream's 'bit 0 doubles as BOOT_SERIAL_IN' is the AP (Mira) BOOTMODE [W]]; "
        "[I] same strap on the a6700 CP LSI; default 0 = EXBL header NOR boot. "
        "Only a ROM boot (cp-bootrom) reads it; cpapp does not; a non-zero value needs cp-scu-straps=on");
    object_class_property_add_bool(oc, "cp-reset-hold", cp_get_cp_reset_hold, cp_set_cp_reset_hold);
    object_class_property_set_description(oc, "cp-reset-hold",
        "[model] E6700003 AP CP_RESET low (spi0-link): holds only the CP cores in reset (PSCI off, "
        "reset again at release to the reset PC); the CP devices, timers and virtual clock keep "
        "running, so the machine stays in lockstep. =off: the whole VM pauses (vm_stop) and a machine "
        "reset releases it (the pre-2026-12-14 behaviour). Default on");
    object_class_property_add_bool(oc, "parallel-time", cp_get_parallel_time,
                                   cp_set_parallel_time);
    object_class_property_set_description(oc, "parallel-time",
        "[model] plan AF parallel virtual time (patch_rr_parallel_time.py): with the round-robin icount "
        "each vCPU keeps its own clock inside a round of at most 10 us guest time, so the vCPUs' instructions "
        "no longer add up to one shared clock (the cores run in parallel on the camera); a halted vCPU woken "
        "by another runs again from the waker's time. Default on; =off: the upstream shared clock");
    object_class_property_add_bool(oc, "cp-tlb-retention", cp_get_cp_tlb_retention,
                                   cp_set_cp_tlb_retention);
    object_class_property_set_description(oc, "cp-tlb-retention",
        "[model] plan V (CP TLB retention, patch_cp_tlb_retention.py): the CP cores keep each "
        "stage-1 translation made with the MMU on until a TLBI covers it (per regime, VA, ASID; IS "
        "variants reach every CP core), across SCTLR/TTBR/TCR writes, not evicted [A]; a vCPU reset clears "
        "them; the divergence of a retained entry from the current tables is logged once per entry. Walks "
        "of AArch32 cores are not retained (the default cp-loader-exec=off path is unaffected). Default "
        "on; =off: QEMU's TLB behaviour (no retained entries)");
    object_class_property_add_bool(oc, "cp-sio-link", cp_get_sio_link, cp_set_sio_link);
    object_class_property_set_description(oc, "cp-sio-link",
        "[model] plan AR: the CP's SIO channel 5 (0xF100A000) is the SIO master of Darwin's MFS5 over a socket "
        "(a6700-sio role cp: the done latch, the answer at the end of the frame time, the cut stop at stamp + T); "
        "needs cp-sio-link-chardev, cp-sio-xfer and timebase-quantum-ns (a defaulted option is dropped with one "
        "line otherwise); default: on; =off: channel 5 keeps the cp-sio-xfer idle fill");
    object_class_property_add_str(oc, "cp-sio-link-chardev", cp_get_sio_link_chardev, cp_set_sio_link_chardev);
    object_class_property_set_description(oc, "cp-sio-link-chardev",
        "[harness] plan AR: chardev id of the CP<->Darwin SIO link (default: empty/off); Darwin's darwin-link-cp "
        "is the slave end");
    object_class_property_add_bool(oc, "spi0-boundary-apply", cp_get_spi0_boundary_apply,
                                   cp_set_spi0_boundary_apply);
    object_class_property_set_description(oc, "spi0-boundary-apply",
        "[model] plan P.1 (paused-time SPI0 link, cp-spi0-slave with cp-spi0-link): nothing is sent "
        "during an epoch, frames carry a sender stamp (HELLO version 2) and are taken by spi0-apply at "
        "the boundary; needs cp-reset-hold=on and timebase-quantum-ns; a defaulted option is dropped "
        "with one line otherwise; default: on; =off is the on-arrival link");
    object_class_property_add_bool(oc, "pcie-prsnt-net", cp_get_pcie_prsnt_net, cp_set_pcie_prsnt_net);
    object_class_property_set_description(oc, "pcie-prsnt-net",
        "[model] plan R.1 (PRSNT net, CP -> AP on the SPI0 link): the P0.21 net (WDATA when DIR is set, else 0 "
        "[A pull-down]) is sent as LINE id 2 on every change and at each HELLO; needs cp-spi0-slave, cp-spi0-link and spi0-boundary-apply "
        "(a defaulted option is dropped with one line otherwise); default: on; =off: no LINE id 2");
    object_class_property_add_bool(oc, "pcie-mem-link", cp_get_pcie_mem_link, cp_set_pcie_mem_link);
    object_class_property_set_description(oc, "pcie-mem-link",
        "[model] plan Q.3 / AM (the CP end of the AP-CP PCIe link over the SPI0 link): posted stores from the AP "
        "are applied to CP RAM at their AP stamps, loads are answered by the paused CP; CP -> AP posted stores and "
        "loads are queued for the AP's boundary (bus 0x8_xxxxxxxx = AP PA 0x4_xxxxxxxx); the doorbell lines "
        "P18.3/P18.2 -> AP P17.4/P17.3 and AP P18.9/P18.8 -> INTID 290/289 (without cp-link); HELLO version 4; "
        "needs cp-spi0-slave, cp-spi0-link, spi0-boundary-apply and cp-pcie-b-alias (a defaulted option is dropped "
        "with one line otherwise); default: on; =off: HELLO version 2");
    object_class_property_add_bool(oc, "cp-pcie-b-alias", cp_get_cp_pcie_b_alias, cp_set_cp_pcie_b_alias);
    object_class_property_set_description(oc, "cp-pcie-b-alias",
        "[model] plan Q.2: the CPUs also see the RAM below 4 GiB at 0xB_0000_0000 + base (CPU view only; "
        "MMIO and unmapped 0xB_ stay unmapped); default: on; =off: the CPUs' map is sysmem as before");
    object_class_property_add_bool(oc, "spi0-apply", cp_get_spi0_apply, cp_set_spi0_apply);
    object_class_property_set_description(oc, "spi0-apply",
        "[harness] plan P.1 trigger: write true while PAUSED at a boundary (QMP qom-set); refused while "
        "running; sends the held SPI0 frames and takes the queued ones; read is always false");
    object_class_property_add_bool(oc, "cp-ddr-phy", cp_get_cp_ddr_phy, cp_set_cp_ddr_phy);
    object_class_property_set_description(oc, "cp-ddr-phy",
        "[model] DDR controller/PHY contract (2026-12-14, CP DGU script SPI push path): DDRC "
        "0xF105A000..0xF105DFFF plain storage with the +0x44C latches and the 0xF105A2CC seed (low "
        "byte 0x05), DDR PHY 0xF105E000..0xF1061FFF (4 channels, B+0x400 status driven by B+0x050, "
        "readback seeds from the CP nor_ldr MIS) and eFuse 0xF13B8000..0xF13B8013 (read-only). Labels "
        "per a6700-ddr.c. =off leaves these windows in the cp.unmapped refusal (default: on)");
    object_class_property_add_bool(oc, "cp-camcore", cp_get_cp_camcore, cp_set_cp_camcore);
    object_class_property_set_description(oc, "cp-camcore",
        "[model] plan AG CamCore register space (census FUN_0077311A, cp-camcore-census.md): 64 CAM0/CAM1/CAM2/CLV "
        "pages F34xx/F35xx/F36xx/F38xx/F39xx/F3Axx/F3Cxx and F3581000 as plain 4 KiB 32-bit storage (reset 0, "
        "read back; plan AJ adds CAM2 and the +0x7000 LUT pages); the +0x810 word of F3830000/F3930000/"
        "F3A30000/F3C30000 stores its value with bits 0 and 16 cleared (FUN_00262E34 completes at once). "
        "B+0x1000 of the RdcL0 groups stays with cp-aif-window. Ignores cp-rdcl0-groups (one log line). "
        "=off: these pages stay unmapped (fail-closed, the stop at F3410158). Default on");
    object_class_property_add_bool(oc, "cp-isp", cp_get_cp_isp, cp_set_cp_isp);
    object_class_property_set_description(oc, "cp-isp",
        "[model] CP image processing register space F4n00000 (7 cores), resizer units F35B/F35E/F3C9/F3D9/F3E9 "
        "and F348 pages as plain storage, no status, interrupt or transfer (default on; off = unmapped)");
    object_class_property_add_bool(oc, "cp-slvsec", cp_get_cp_slvsec, cp_set_cp_slvsec);
    object_class_property_set_description(oc, "cp-slvsec",
        "[model] image sensor link: SLVS-EC M-PHY units 0xF1248000/0xF1248100 (CetusSlvsecMphy 0x38E3EC/0x38EA70/"
        "0x38EFAC: +0x08 bit 25 PLL ready follows bit 23 [A], +0xD0 lane commands complete at once [A], lane RX "
        "valid stays 0 until a sensor stream exists [I]) and the link controller page 0xF3490000 (plain storage, "
        "lock status stays 0 [I]; the start timeout stays visible). =off leaves both unmapped (fail-closed, the stop "
        "at 0xF1248008). Default on");
    object_class_property_add_bool(oc, "cp-imager-p2s", cp_get_cp_imager_p2s, cp_set_cp_imager_p2s);
    object_class_property_set_description(oc, "cp-imager-p2s",
        "[model] image sensor control channel: the P2S controller in the cp-hs window 0xF4800300/0x800/0x900 "
        "(INTID 36, frames {0x81, n, addr_hi, addr_lo, data} launched at the +0x800 write after the TX load [A]) "
        "with a 4 KiB sensor register file of what the firmware wrote [A]; never-written registers read 0 and are "
        "logged as [U], no sensor value is invented. =off leaves cp-hs plain storage with no interrupt. Default on");
    object_class_property_add_bool(oc, "cp-camcore-events", cp_get_cp_camcore_events, cp_set_cp_camcore_events);
    object_class_property_set_description(oc, "cp-camcore-events",
        "[model] events of one sensor frame at each camera V while the sensor is awake and the link is started: "
        "CLV L0..L2 PIG start/end (status 0xF3Cn0068 bits 26/27, INTID 0x34), CamLV PIG start/end (status "
        "0xF3580794 bits 28/29, INTID 0x6A), GO cleared on the on-chip link ports, the capture units' load "
        "request words read 0 (taken at once); at the frame end a DRAM write port of a started stage gets the "
        "scene of the simulated sensor, a test pattern (colour bars, grey ramp, frame, corner mark, a square that "
        "moves with the frame count) [A], "
        "reduced to the geometry of its registers: DSTLV W0 (the live view frame) in colour as YC 4:2:2 at one byte "
        "per pixel, any other port as luminance [A]; then GO is cleared; a DSTLV R0/W0 port end sets "
        "its status bit in the port group page 0xF3C91000/0xF3D91000 (W1C, enable +8) and raises INTID 0x42/0x44 "
        "[I/A], so the resize engine ends its job and starts the next; the focus detection ports AIF167/168/170 end with the "
        "frame too (GO cleared, no data written: the frame content is [U]); frame timing [A]. Also the units "
        "of a still development: IDT detection (banks 0x200/0x300), DCVP, CDET, SPC and MBL end their jobs after a "
        "fixed time and write NO output [A] (nothing detected, no table); a cp-rc job from link to link ends on every "
        "engine, DST among them, only clearing GO [A]; VFX and the screennail resize write the developed picture from "
        "the raw frame by a simple demosaic stand-in [A]; a job whose picture cannot be written stays unfinished. =off "
        "leaves these words plain storage with no interrupt and writes nothing. Default on");
    object_class_property_add_bool(oc, "cp-stp", cp_get_cp_stp, cp_set_cp_stp);
    object_class_property_set_description(oc, "cp-stp",
        "[model] plan AJ STP block (PBL STP engine, boot_init_stp, base table 0x119E5A0, E6700045): 7 units at "
        "0xF4030000 + n*0x100000 (n = 0..6), each a 0x2000 plain 32-bit storage window (reset 0, writes read "
        "back) with +0x1000 (ACL_STP_REG_READY) reset 1; no interrupt, job or status bit. Labels per "
        "sony-a6700-cp.c. =off: these pages stay unmapped (fail-closed) (default: on)");
    object_class_property_add_bool(oc, "cp-ddrc-cmd", cp_get_cp_ddrc_cmd, cp_set_cp_ddrc_cmd);
    object_class_property_set_description(oc, "cp-ddrc-cmd",
        "[model] plan W.1 CP DDRC command model (2026-12-15, the AP model of ddrc-cmd on the CP DDRC "
        "0xF105A000): WRMODE EXEC completes bit 26 after 10 ns, INTACK write-1-to-clear of bits 26, 5 "
        "and 4 (bit 4 is the group-C latch of each channel), LPCMD ENTER+SREF and LPSTATE; with the "
        "CP DDR PHY, B+0x9F0 bits 4 and 5 and the SREF tail rule (labels per a6700-ddr.c). Needs "
        "cp-ddr-phy=on (a defaulted option is inert without it). =off keeps the DDRC as plain storage "
        "(default: on)");
    object_class_property_add_bool(oc, "cp-scu-straps", cp_get_cp_scu_straps, cp_set_cp_scu_straps);
    object_class_property_set_description(oc, "cp-scu-straps",
        "[model] E6700002: SCU 0xF1388F10..F2F are plain words, +0xF10 BOOTMODE read-only (= cp-bootmode); "
        "[O A7IV Cetus ROM], [W] upstream scu.h, no a6700 observation (owner decision 2026-12-13: "
        "default-on exception) (default: on; =off (E6700005) restores the pre-E6700002 SET/CLR alias "
        "of those words and a writable +0xF10)");
    object_class_property_add_bool(oc, "cp-reg-store", cp_get_cp_reg_store, cp_set_cp_reg_store);
    object_class_property_set_description(oc, "cp-reg-store",
        "[model] E9870: plain read/write storage (reads return the last write, reset 0, no status, "
        "interrupt or side effect) for 21 pages the firmware touches with no model and no sibling "
        "contract: (0xF4810000 only when cp-cec=off), 0xF48A0000/1000/2000/3000/4000/8000/A000/B000/C000, 0xF5412000, 0xF1250000, "
        "(0xF128C000 only when cp-hdmitx=off), 0xF3000000/1000/2000 (PBL arbiter, plan AH), 0xF3003000, "
        "0xF3010000, 0xF3015000, 0xF500E000, 0xF138E000, 0xF1393000, 0xF1394000 (E9867 unmodelled list; "
        "0xF1001000 only with cp-uart=off, it is a PL011 otherwise; 0xF3590000/0xF3591000 with cp-idt-sa=off); "
        "register semantics [U], a "
        "polled register on these pages still needs a real model (default: on, =off restores "
        "the unmapped pages)");
    object_class_property_add_bool(oc, "cp-hdmitx", cp_get_cp_hdmitx, cp_set_cp_hdmitx);
    object_class_property_set_description(oc, "cp-hdmitx",
        "[model] plan AL HDMI TX device 0xF1280000..0xF129FFFF (E6700047): one 0x20000 plain 32-bit storage "
        "window with byte, halfword and word access (reset 0, writes read back); identity [I] from the "
        "hdmitx strings, extent [O] from the window descriptor. It replaces 0xF128C000 of cp-reg-store "
        "(that page is mapped there only with cp-hdmitx=off). 0xF12C0000 and 0xF1348000 are 0x1000 storage "
        "pages with owner [U] (mapped by the hdmitx probe 0xBEC7A0..0xBEC7C6, possibly shared). No "
        "interrupt, +0x420 completion status or PHY I2C engine is modelled (default: on, =off leaves "
        "these windows unmapped, fail-closed)");
    object_class_property_add_bool(oc, "cp-cec", cp_get_cp_cec, cp_set_cp_cec);
    object_class_property_set_description(oc, "cp-cec",
        "[model] HDMI CEC controller 0xF4810000: storage registers, status +0x180 write 1 to clear, a "
        "transmission (+0x044 bit 0) ends not acknowledged [A: nothing on the CEC line], no message is "
        "received (default: on, =off keeps the plain storage page of cp-reg-store)");
    object_class_property_add_bool(oc, "cp-gpioint", cp_get_cp_gpioint, cp_set_cp_gpioint);
    object_class_property_set_description(oc, "cp-gpioint",
        "[model] FUSB GPIO-interrupt block 0xF1030000 (GPL udif_usb_otg_gpioint.c:27-50): INV +0x00, "
        "TTS +0x10, HE +0x20, LE +0x30, OEMASK +0x50 as 32-bit words with SET (+4) and CLR (+8) aliases "
        "reading 0, OEMASK aliases +0x54/+0x58 [I], reset 0 [A]; other offsets read 0 and ignore writes; "
        "plan AV: a condition stage on port 17 pins 0..23 driving CP GIC INTID 0x120 + pin [I] (default: on, "
        "=off leaves 0xF1030000 unmapped and no pin interrupt)");
    object_class_property_add_bool(oc, "cp-idt-sa", cp_get_cp_idt_sa, cp_set_cp_idt_sa);
    object_class_property_set_description(oc, "cp-idt-sa",
        "[stand-in] E9870: IDT SA block 0xF3590000 (+ APB RAM page 0xF3591000) job model, INTIDs "
        "0x6C..0x72, a port of the null-SA skeleton of the sibling qemu-a6400 cxd90014_sa.c (same "
        "family, not vendor truth): seven banks X = 0x100/0x140/0x200/0x300/0x400/0x500/0x600, "
        "factor X+0x04 write-1-to-clear, mask X+0x08, level IRQ = factor & mask, X+0x00 and "
        "X+0x20..0x2C and +0x080/+0x084 read 0 [A]; +0x00C bit 0 / bit 16 starts job A / B "
        "(needs +0x000 bit 0) and completes after 100 us [A] with factor bit 0 and no result "
        "data (fabricates a completion without a DSP, interrupt behaviour unconfirmed); a6700 "
        "differences: seven banks, +0x00C command, no core id at +0x0F0 (default: off; off keeps both pages "
        "as plain storage from cp-reg-store, so no job completes)");
    object_class_property_add_bool(oc, "cp-disp-latch", cp_get_cp_disp_latch, cp_set_cp_disp_latch);
    object_class_property_set_description(oc, "cp-disp-latch",
        "[model] E9882: display output block 0xF1250000 status +0x0B0: ready bits {0x14,0x94,0xA94} chosen "
        "by +0x0A4&3 [O], bit 0 reads 1 once after a write of +0x004 with bit 0 set (mode change "
        "0x0072494E polls bit 0 then bit 2, 10 reads each; cp-reg-store left it at 0 so every mode change "
        "timed out) [A]; layout-neutral, no interrupt (default: on, =off restores plain storage)");
    object_class_property_add_bool(oc, "cp-vout-ready", cp_get_cp_vout_ready, cp_set_cp_vout_ready);
    object_class_property_set_description(oc, "cp-vout-ready",
        "[model] E9883: video output transmitter units 0xF1246000 / 0xF1247000 as plain storage with status "
        "+0x010 bit 0 reading 1 when (+0x000 & 3) == 3 [A]; the enable step 0x00724028 (mode-manager step 2, "
        "request 0x906607FF) polls it 10 times and returned 4 in every earlier run, leaving the EVF channel "
        "(DDS channel 2) at state (1, 1) [O]; no interrupt (default: on, =off restores the catch-all)");
    object_class_property_add_bool(oc, "cp-tpu", cp_get_cp_tpu, cp_set_cp_tpu);
    object_class_property_set_description(oc, "cp-tpu",
        "[model] E9870: PBL TPU counter units 3..6 0xF100E000/0xF100F000/0xF1010000/0xF1011000 (plan AH; "
        "pbl_tpu_get_data reads +0x14, "
        "pc 0xBDE9FC), a port of the store rules of the sibling qemu-a6400 cxd90045_tpu.c (same "
        "family, not vendor truth): writes to the 16-bit slots +0x00/04/08/0C/14/18/1C/20/24/28/2C/"
        "30/34 read back (counter +0x14 reads 0 until written, run bit +0x2C), status +0x10 reads 0 "
        "[I], other slots read 0; no interrupt, no pulse source; a6700-specific [A]: one channel "
        "per 0x1000 page (default: on, =off restores the unmapped pages)");
    object_class_property_add_bool(oc, "cp-sio-window", cp_get_sio_window,
                                   cp_set_sio_window);
    object_class_property_set_description(oc, "cp-sio-window",
                                          "[model] E9848: CP SIO register window 0xF1005000..0xF100B000 "
                                          "(six channel blocks, stride 0x1000; INTID 0x1BC..0x1C1; "
                                          "INVENTORY C13) as plain storage, reset 0 (block start "
                                          "and completion: cp-sio-xfer, E9865; the E9848 'driver "
                                          "never started' reading is superseded by E9862); "
                                          "per-register semantics stay [U], no protocol traffic "
                                          "fabricated; default: on");
    object_class_property_add_bool(oc, "cp-audio", cp_get_audio, cp_set_audio);
    object_class_property_set_description(oc, "cp-audio",
                                          "[model] CP audio DMA 0xF48A1000 (three ports): the "
                                          "address advances at 48 kHz while a port runs, capture "
                                          "is a test tone [A], no interrupt, no events; default: on, "
                                          "=off for a control");
    object_class_property_add_bool(oc, "cp-sacore", cp_get_sacore, cp_set_sacore);
    object_class_property_set_description(oc, "cp-sacore",
                                          "[model] CP SA / ZIMA cores 0xF5440000..0xF5480000: a "
                                          "known program ends a short load time after its start with its "
                                          "interrupt (INTID 0x7F + 3 * core); the microcode is "
                                          "not run and no output, level or detection is produced "
                                          "[A]; default: on, =off for a control");
    object_class_property_add_bool(oc, "cp-jpeg", cp_get_jpeg, cp_set_jpeg);
    object_class_property_set_description(oc, "cp-jpeg",
                                          "[model] E9470: CP hardware JPEG codec, decode path and baseline 4:2:2 "
                                          "encode of still captures (entropy coder a host one with the firmware's "
                                          "tables, not the unit's bit-exact output [A]; units "
                                          "0xF55A0000 + n*0x10000, INTID 0x8E + n, enable page "
                                          "0xF300B000); fail-closed; default: on (E9605), =off for a control");
    object_class_property_add_str(oc, "cp-gpe", cp_get_gpe, cp_set_gpe);
    object_class_property_set_description(oc, "cp-gpe",
                                          "[param] E9502: CP GPE units 0xF5500000/0xF5510000: fifo = "
                                          "E9206 FIFO accounting (free counts +0x0/+0x60, "
                                          "commands NOT executed, no status/IRQ); E9503: sync "
                                          "= fifo + PE-unit/SP sync completion, status "
                                          "+0x14/+0x108, W1C +0x10/+0x104, INTID 0x7B..0x7E; "
                                          "default: sync (E9605); cp-gpe=off for a control");
    object_class_property_add_bool(oc, "adam", cp_get_adam, cp_set_adam);
    object_class_property_set_description(oc, "adam",
                                          "[model] plan AI: the Adam unit as a real processor: "
                                          "two cortex-a7 cores (own cluster and SRAM 0x0FE00000) "
                                          "behind the OSPI slave on CS1 and the CP window 0xD4000000 "
                                          "(SRAM and DDR plain views, read requests over DDR); "
                                          "plan AX: Adam GPIO port 3 pin interrupts (INTID 0x20 + pin) "
                                          "wired to CP P0.6 -> pin 5 and pin 7 -> CP "
                                          "port 0x11 pin 0, NPU register 0x030 = 0xD4; "
                                          "needs cp-ospi-model and -icount; excludes adam-stub and "
                                          "cp-ospi-nor; default: on");
    object_class_property_add_bool(oc, "adam-stub", cp_get_adam_stub, cp_set_adam_stub);
    object_class_property_set_description(oc, "adam-stub",
                                          "[stand-in] E9428/E9423 s5: fail-closed Adam contract (GPIO "
                                          "P8.4/P9.7/P9.4, STIG config registers, direct "
                                          "window); needs cp-ospi-model, cp-ospi-flash, "
                                          "cp-dma330; default: off");
    object_class_property_add_str(oc, "adam-stub-status", cp_get_adam_stub_status,
                                  cp_set_adam_stub_status);
    object_class_property_set_description(oc, "adam-stub-status",
                                          "[param] E9428: declared [A] status script for Adam "
                                          "0x0101B004 (lines 'boot polls value'); without it "
                                          "a status read refuses");
    object_class_property_add(oc, "adam-stub-rdy-ns", "uint32", cp_get_adam_rdy_ns,
                              cp_set_adam_rdy_ns, NULL, NULL);
    object_class_property_set_description(oc, "adam-stub-rdy-ns",
                                          "[param] E9428 [A]: virtual ns from P8.4 rise to P9.7 "
                                          "(default 1000000)");
    object_class_property_add_bool(oc, "cp-mtg-recv-tick", cp_get_mtg_recv_tick,
                                   cp_set_mtg_recv_tick);
    object_class_property_set_description(oc, "cp-mtg-recv-tick",
                                          "[model] E9551: MTG RECV sync tick on CP INTID 0xFB (GIC "
                                          "input line 219): while bit 31 of 0xF5410A30 is set, "
                                          "one edge pulse per ((reg & 0x3FFFFF) + 1) clocks of "
                                          "54 MHz [I, E9648] and 0xF54115BC[23:0] += 1 per tick; the "
                                          "GIC input is set to edge [A]; no other register or "
                                          "reply (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-mtg-status", cp_get_mtg_status, cp_set_mtg_status);
    object_class_property_set_description(oc, "cp-mtg-status",
                                          "[model] E9607 [A]: MTG status bit 28 of 0xF5410800 (read by "
                                          "0xB7F510(0x1C) in the class-5 sync notify, E9606) reads "
                                          "1 while the MTG RECV sync is enabled (bit 31 of "
                                          "0xF5410A30); read side only, no other bit changed "
                                          "(default: on (E9605 policy), =off for a control)");
    object_class_property_add_bool(oc, "cp-vph-sync", cp_get_vph_sync, cp_set_vph_sync);
    object_class_property_set_description(oc, "cp-vph-sync",
                                          "[model] E9598: VPH vertical sync: while bit 31 of MTG VPH_PNL "
                                          "0xF54109A0 is set, one pulse per ((reg & 0x3FFFFFF) + 1) "
                                          "clocks of 54 MHz [I, E9648] on event input 24/25 [A] of the "
                                          "unit-2 event router 0xF4850000 (INTID 0x29) plus the "
                                          "unit-2 one-shot timers (INTID 0x2A); needs "
                                          "cp-vph-window=on (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-vph-pnl-frame", cp_get_vph_pnl_frame,
                                   cp_set_vph_pnl_frame);
    object_class_property_set_description(oc, "cp-vph-pnl-frame",
                                          "[model] E9644: each cp-vph-sync VPH_PNL pulse also advances "
                                          "MTG VFC2 0xF5411484[23:0] by 1 (while VFC_EN 0xF5411404 "
                                          "bit 2 is set) and pulses unit-2 router input 15 "
                                          "(sys-event 0); needs cp-vph-sync=on; refused with "
                                          "an explicit cp-evr-diag-pulse=15 (default: on, =off for a control)");
    object_class_property_add_bool(oc, "cp-vph-line-frame", cp_get_vph_line_frame,
                                   cp_set_vph_line_frame);
    object_class_property_set_description(oc, "cp-vph-line-frame",
                                          "[model] E9797: each cp-vph-sync tick also advances "
                                          "MTG VFC3 0xF54114BC[23:0] by 1 (while VPH_LINE "
                                          "0xF54109A8 bit 31 and VFC_EN 0xF5411404 bit 3 are set) "
                                          "and pulses unit-2 router input 16 (sys-event 1); needs "
                                          "cp-vph-sync=on (default: on, =off for a control)");
    object_class_property_add_bool(oc, "cp-camv-dmy", cp_get_camv_dmy, cp_set_camv_dmy);
    object_class_property_set_description(oc, "cp-camv-dmy",
        "[model] the dummy live view camera V: unit-0 event input 25 (handler 0x4CB300) pulses "
        "MTG_REG_CDC_DMYCAMLV_OFST +0x154 clocks after each camera V while DMYCAMLV +0x8C8 is "
        "enabled and SEL +0x150 is set [I, phase matches real CP RAM]; needs cp-camv-sync=on "
        "(default: on, =off for a control)");
    object_class_property_add_bool(oc, "cp-camv-sync", cp_get_camv_sync, cp_set_camv_sync);
    object_class_property_set_description(oc, "cp-camv-sync",
                                          "[model] E9767: camera V sync: while bit 31 of MTG CAM0_1 "
                                          "0xF5410888 is set, each period (54 MHz clocks [I]) advances MTG VFC0 "
                                          "0xF5411414[23:0] by 1 (while VFC_EN bit 0 is set) and "
                                          "pulses input 22 of the unit-0 event router 0xF4830000 "
                                          "(INTID 0x25) with the unit counter in the channel latch; "
                                          "the unit-0 timers compare against that counter (INTID "
                                          "0x26) (default: on, =off for a control)");
    object_class_property_add_bool(oc, "cp-mtg-ref-tick", cp_get_mtg_ref_tick,
                                   cp_set_mtg_ref_tick);
    object_class_property_set_description(oc, "cp-mtg-ref-tick",
                                          "[model] E9770: MTG reference V: while MTG_REG_REF_HD "
                                          "0xF5410008 / REF_24 0xF541000C hold a period, INTID 0xCA / "
                                          "0xCD pulse every half frame period (54 MHz clocks [I]) and "
                                          "the selected reference advances MTG VFC9 0xF541164C[23:0] "
                                          "by 1 (while VFC_EN bit 9 is set) (default: on, =off "
                                          "for a control)");
    object_class_property_add_bool(oc, "cp-lens", cp_get_lens, cp_set_lens);
    object_class_property_set_description(oc, "cp-lens",
                                          "[model] a generic 35 mm F2.8 lens mounted from power-on: "
                                          "P17.21, handshake, LIF protocol on the CP UART 0xF1001000 "
                                          "with DMA (default: on; off = empty mount)");
    object_class_property_add_bool(oc, "cp-opd", cp_get_opd, cp_set_opd);
    object_class_property_set_description(oc, "cp-opd",
                                          "[model] the OPD engine's 99 exposure zones, and picture brightness from "
                                          "the sensor's SHR and gain registers and the lens aperture (with "
                                          "cp-camcore-events) (default: on)");
    object_class_property_add_bool(oc, "cp-dgain", cp_get_dgain, cp_set_dgain);
    object_class_property_set_description(oc, "cp-dgain",
                                          "[model] the body's digital gain (+0x4410 of 0xF3C10000 live view, "
                                          "0xF3610000 movie) on the pictures; =off: sensor exposure only");
    object_class_property_add(oc, "cp-lens-scene", "uint32", cp_get_lens_scene, cp_set_lens_scene, NULL, NULL);
    object_class_property_set_description(oc, "cp-lens-scene",
                                          "[param] [A] distance of the scene as a lens focus position "
                                          "(default: 0x1700)");
    object_class_property_add_bool(oc, "cp-fopd-events", cp_get_fopd_events, cp_set_fopd_events);
    object_class_property_set_description(oc, "cp-fopd-events",
                                          "[model] focus detection start and end events per live view frame "
                                          "(with cp-camcore-events) (default: on)");
    object_class_property_add_bool(oc, "cp-aspi", cp_get_aspi, cp_set_aspi);
    object_class_property_set_description(oc, "cp-aspi",
        "[model] the CP's SPI master 0xF101C000 (DMA by the PL080) and Adam's slave PL022; default on");
    object_class_property_add_bool(oc, "cp-lens-mf", cp_get_lens_mf, cp_set_lens_mf);
    object_class_property_set_description(oc, "cp-lens-mf",
                                          "[model] [A] the AF/MF switch of the cp-lens lens at MF "
                                          "(default: on; off = AF)");
    object_class_property_add_bool(oc, "cp-lens-detect-open", cp_get_lens_detect_open,
                                   cp_set_lens_detect_open);
    object_class_property_set_description(oc, "cp-lens-detect-open",
                                          "[model] E9772: the lens-detect line P17.21 (Backup ids "
                                          "0xF90AA4 / 0xF90AA5, read inverted by LIF 0xA2CA9E) reads 1 "
                                          "from reset: empty mount, no lens is modelled (default: on, "
                                          "=off for a control)");
    object_class_property_add_bool(oc, "cp-frc-2mhz", cp_get_frc_2mhz, cp_set_frc_2mhz);
    object_class_property_set_description(oc, "cp-frc-2mhz",
                                          "[model] the event-router FRC counters (+0xE0) and compare "
                                          "timers count at 2 MHz (int_2khz_handler period 1000 = 500 "
                                          "us); =off keeps 1 us steps (default: on)");
    object_class_property_add(oc, "cp-mtg-recv-period-ns", "uint32", cp_get_mtg_recv_period_ns,
                              cp_set_mtg_recv_period_ns, NULL, NULL);
    object_class_property_set_description(oc, "cp-mtg-recv-period-ns",
                                          "[param] E9551 PROBE stand-in [A], not a device model: fixed "
                                          "tick period in ns from the first run instant even if "
                                          "the guest never sets bit 31 of 0xF5410A30; needs "
                                          "cp-mtg-recv-tick=on (0 = derive from the register, "
                                          "default)");
    object_class_property_add(oc, "cp-evr-diag-pulse", "int32", cp_get_evr_diag_pulse,
                              cp_set_evr_diag_pulse, NULL, NULL);
    object_class_property_set_description(oc, "cp-evr-diag-pulse",
                                          "[diagnostic] E9634 DIAGNOSTIC STAND-IN, NOT A HARDWARE MODEL: pulse "
                                          "unit-2 event input N (0..31) of 0xF4850000 through the "
                                          "cp-vph-sync status path, every cp-evr-diag-period-ns; "
                                          "needs cp-vph-sync=on and a period; the source of a real "
                                          "pulse is unknown [U] (E9626); -1 = off (default, never "
                                          "set by a preset)");
    object_class_property_add(oc, "cp-evr-diag-period-ns", "uint32", cp_get_evr_diag_period_ns,
                              cp_set_evr_diag_period_ns, NULL, NULL);
    object_class_property_set_description(oc, "cp-evr-diag-period-ns",
                                          "[diagnostic] E9634 DIAGNOSTIC STAND-IN: pulse period in ns for "
                                          "cp-evr-diag-pulse (100000..1000000000; 0 = off, "
                                          "default)");
    object_class_property_add(oc, "cp-rr-slice-ns", "uint32", cp_get_rr_slice_ns,
                              cp_set_rr_slice_ns, NULL, NULL);
    object_class_property_set_description(oc, "cp-rr-slice-ns",
                                          "[param] E9432: no-op virtual timer grid that bounds "
                                          "-icount round-robin slices so all cores start "
                                          "together (0 = off, default)");
    object_class_property_add_bool(oc, "cp-ospi-flash", cp_get_ospi_flash,
                                   cp_set_ospi_flash);
    object_class_property_set_description(oc, "cp-ospi-flash",
                                          "[stand-in] E9356: opt-in flash device behind the "
                                          "OctalSPI model (needs cp-ospi-model=on and "
                                          "cp-ospi-flash-image): STIG command engine at "
                                          "+0x90, RDSR result, PHY-ready at +0xBC; default: off");
    object_class_property_add_str(oc, "cp-pc-sample-window", cp_get_pc_sample_window,
                                  cp_set_pc_sample_window);
    object_class_property_set_description(oc, "cp-pc-sample-window",
                                          "[diagnostic] E9369 log only: START:END guest ns sampled every 1 ms");
    object_class_property_add_str(oc, "cp-pc-sample-probe", cp_get_pc_sample_probe,
                                  cp_set_pc_sample_probe);
    object_class_property_set_description(oc, "cp-pc-sample-probe",
                                          "[diagnostic] E9364 log only: semicolon list of guest addresses whose words are printed at each cp-pc-sample tick");
    object_class_property_add_bool(oc, "cp-dram-window", cp_get_dram_ext, cp_set_dram_ext);
    object_class_property_set_description(oc, "cp-dram-window",
                                          "[model] E9358 opt-in: back PA [0x10000000, 0x80000000) as RAM "
                                          "(window table row 1); default: on (E9605), =off for a control");
    object_class_property_add_bool(oc, "cp-live-windows", cp_get_live_windows, cp_set_live_windows);
    object_class_property_set_description(oc, "cp-live-windows",
                                          "[model] CP-02: map 0xC0000000..0xC7FFFFFF (WB RAM), "
                                          "0xC8000000..0xCFFFFFFF (Device) and 0xD0000000..0xD3FFFFFF "
                                          "(RO Device, writes trapped) from the live CP MMU table; "
                                          "default: on (E9605), =off leaves them fail-closed unmapped");
    object_class_property_add_bool(oc, "cp-memcfg4-device", cp_get_memcfg4_device, cp_set_memcfg4_device);
    object_class_property_set_description(oc, "cp-memcfg4-device",
                                          "[model] CP-03: 0xD4000000..0xDFFFFFFF is Device (XN) per the "
                                          "live CP MMU table, mapped log-only instead of RAM; "
                                          "default: on (E9605), =off restores the [A] RAM row");
    object_class_property_add_bool(oc, "cp-pc-sample", cp_get_pc_sample, cp_set_pc_sample);
    object_class_property_set_description(oc, "cp-pc-sample",
                                          "[diagnostic] E9358 log only: print the PC, LR, SP and the 16 bytes at PC "
                                          "of each CPU every 0.5 s of guest time; default: off");
    object_class_property_add_str(oc, "cp-scene-file", cp_get_scene_file, cp_set_scene_file);
    object_class_property_set_description(oc, "cp-scene-file",
                                          "[param] File with host pictures that the simulated sensor looks at "
                                          "(format: scene-webcam.swift; default: empty, the test pattern)");
    object_class_property_add_str(oc, "cp-ospi-flash-image", cp_get_ospi_flash_image,
                                  cp_set_ospi_flash_image);
    object_class_property_set_description(oc, "cp-ospi-flash-image",
                                          "[param] path to the constructed NOR image "
                                          "(tools/native/a6700-cp-exbl `nor`)");
    object_class_property_add_bool(oc, "cp-ospi-nor", cp_get_ospi_nor, cp_set_ospi_nor);
    object_class_property_set_description(oc, "cp-ospi-nor",
                                          "[stand-in] E6700002 boot-mode alternative: the cp-ospi-flash image is the NOR boot "
                                          "flash: STIG reads and the Cadence indirect read through "
                                          "the AHB window 0xDFFE0000 (needs cp-ospi-flash; excludes "
                                          "adam-stub); default: off");
    object_class_property_add_str(oc, "cp-bootrom", cp_get_bootrom, cp_set_bootrom);
    object_class_property_set_description(oc, "cp-bootrom",
                                          "[param] E6700002 boot-mode alternative: path to the 48 KiB CP mask ROM, mapped "
                                          "read-only at 0xFFFF0000; every core resets there (needs "
                                          "cp-loader-exec); default: \"\" (off)");
    object_class_property_add_bool(oc, "cp-spi0-slave", cp_get_spi0_slave, cp_set_spi0_slave);
    object_class_property_set_description(oc, "cp-spi0-slave",
                                          "[stand-in] E6700003 boot-mode alternative: SPI0 at 0xF1017000 is the "
                                          "slave-capable PL022 a6700-spi0 (QEMU's pl022 has no "
                                          "peripheral mode) with the REQ/ACK handshake pins on the "
                                          "GPIO block (needs cp-loader-exec); default: off");
    object_class_property_add_str(oc, "cp-spi0-link", cp_get_spi0_link, cp_set_spi0_link);
    object_class_property_set_description(oc, "cp-spi0-link",
                                          "[harness] E6700003: chardev id of the AP<->CP SPI0 link "
                                          "(the AP's spi0-link or the host harness "
                                          "tools.research.a6700_spi0_link); AP SCU CP_RESET/"
                                          "CP_BOOTMODE writes reset the CP and set BOOTMODE bit 2 "
                                          "[I]; needs cp-spi0-slave; blocks snapshots; default: "
                                          "\"\" (off)");
    object_class_property_add_str(oc, "cp-spi0-req", cp_get_spi0_req, cp_set_spi0_req);
    object_class_property_set_description(oc, "cp-spi0-req",
                                          "[param] E6700003: CP GPIO port.pin of the active-low REQ "
                                          "input (default \"\" = 17.8, LdrBkup 0xF909D1/D2 map B [O "
                                          "stock Backup, A map choice]); needs cp-spi0-slave");
    object_class_property_add_str(oc, "cp-spi0-ack", cp_get_spi0_ack, cp_set_spi0_ack);
    object_class_property_set_description(oc, "cp-spi0-ack",
                                          "[param] E6700003: CP GPIO port.pin of the active-low ACK "
                                          "output (default \"\" = 18.1, LdrBkup 0xF909CF/D0 map B [O "
                                          "stock Backup, A map choice]); needs cp-spi0-slave");
    object_class_property_add_bool(oc, "cp-dmac-model", cp_get_dmac_model,
                                   cp_set_dmac_model);
    object_class_property_set_description(oc, "cp-dmac-model",
                                          "[model] Replace the plain-storage PCIe DMAC "
                                          "window 0xF6780000 with the E9239 "
                                          "C1-C16 contract: measured register "
                                          "set (0x1200 bytes), W1C never "
                                          "stored, synchronous list executor, "
                                          "peer shadow separate from guest "
                                          "DRAM, INTID 403 completions, "
                                          "unmodelled words logged once and "
                                          "fail-closed (default: on (E9605), =off for a control, plain "
                                          "storage)");
    object_class_property_add_bool(oc, "cp-link-bell-out",
                                   cp_get_link_bell_out, cp_set_link_bell_out);
    object_class_property_set_description(oc, "cp-link-bell-out",
                                          "[model] M5c: every level change of the CP "
                                          "doorbell latch P18.3 (ch 0) / P18.2 "
                                          "(ch 1) sends one BELL frame to the AP; "
                                          "needs cp-link (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-link-peer-pull",
                                   cp_get_link_peer_pull, cp_set_link_peer_pull);
    object_class_property_set_description(oc, "cp-link-peer-pull",
                                          "[model] M6a (E9422 4): a bank-B list whose "
                                          "kind-9 (src, len) equals an AP request "
                                          "slot the link applied into the CP ring "
                                          "is served by READ_REQ space AP_DRAM; "
                                          "done bit and INTID 403 wait for the "
                                          "READ_RESP; needs cp-link and "
                                          "cp-dmac-model (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-link-peer-pull-split",
                                   cp_get_link_peer_pull_split,
                                   cp_set_link_peer_pull_split);
    object_class_property_set_description(oc, "cp-link-peer-pull-split",
                                          "[model] E9465: with cp-link-peer-pull, an AP "
                                          "request slot of len 0xFF9..0x1000 (the "
                                          "guest send-core bound) is recorded and "
                                          "pulled as READ_REQ chunks of at most "
                                          "0xFF8 bytes (the READ_RESP frame "
                                          "bound); done bit and INTID 403 after "
                                          "the last chunk (default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-link-dram-write",
                                   cp_get_link_dram_write, cp_set_link_dram_write);
    object_class_property_set_description(oc, "cp-link-dram-write",
                                          "[model] E9594: with cp-link, an AP WRITE of space "
                                          "CP_DRAM (the data of an AP icdt bank-A queue-5 "
                                          "list), one part inside 0x1B800000..0x3FFFFFFF and "
                                          "backed by RAM (cp-dram-window), is written into "
                                          "guest memory as is; no register, interrupt or "
                                          "reply is raised; anything else fails the link "
                                          "(default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-link-snap", cp_get_link_snap, cp_set_link_snap);
    object_class_property_set_description(oc, "cp-link-snap",
                                          "[harness] E9413: with cp-link, the link endpoint is in "
                                          "vmstate and a snapshot is allowed only while the "
                                          "link is quiescent (each save checks; default: off, "
                                          "cp-link blocks snapshots)");
    object_class_property_add_str(oc, "cp-link-status", cp_get_link_status, NULL);
    object_class_property_set_description(oc, "cp-link-status",
                                          "[harness] Read-only JSON: link endpoint state (sequence "
                                          "numbers, buffers, quiescence) for the harness");
    object_class_property_add_str(oc, "timebase-boundary", cp_get_timebase_boundary, NULL);
    object_class_property_set_description(oc, "timebase-boundary",
                                          "[harness] Read-only JSON (E9880): run state, vclock-ns, "
                                          "icount and cp-link-status in one qom-get, the "
                                          "lockstep boundary sample");
    object_class_property_add_str(oc, "cp-link", cp_get_link, cp_set_link);
    object_class_property_set_description(oc, "cp-link",
                                          "[harness] Chardev id of the typed CP<->AP link "
                                          "peer (default: empty/off). Frames are "
                                          "HELLO (role CP), WRITE, "
                                          "READ_REQ/READ_RESP, BELL and ERROR over a "
                                          "16-byte-header little-endian stream; "
                                          "WRITE into CP_RING applies to the CP ring "
                                          "pages in guest DRAM (CP-owned head/const/"
                                          "index words refused), WRITE into the AP "
                                          "page set feeds the model peer shadow, "
                                          "READ_REQ is answered from CP DRAM, BELL "
                                          "raises INTID 290 (ch 0) / 289 (ch 1) as "
                                          "an edge, and bank A/B copies of "
                                          "cp-dmac-model=on become WRITE frames; "
                                          "outbound frames never block the vCPU "
                                          "(bounded backlog, 1 ms drain timer); "
                                          "blocks snapshots");
    sony_a6700_cp_tb_class_props(oc);
    sony_a6700_cp_rc_class_props(oc);
    sony_a6700_cp_uart_tap_class_props(oc);
    object_class_property_add(oc, "cp-front-media", "uint32", cp_get_front_media,
                              cp_set_front_media, NULL, NULL);
    object_class_property_add(oc, "standin-wake-cmd", "uint32",
                              cp_get_standin_wake, cp_set_standin_wake,
                              NULL, NULL);
    object_class_property_set_description(oc, "standin-wake-cmd",
                                          "[stand-in] E9813: OPT-IN, NOT A HARDWARE MODEL. At "
                                          "this many guest ms after init the machine fabricates ONE AP "
                                          "command slot (body {1,0,0,0,0} in the peer shadow, 32-byte "
                                          "slot {peer-operand, len 0x14, dst 0x901502C7, src 0, flag "
                                          "1} at the tail-driven slot position computed from the live "
                                          "ring tail, tail advanced, flag +0x3CE8 published, BELL "
                                          "raised - E9240 section 5.4 producer shape, E9815) so the "
                                          "guest's own receive/dispatch/wake path re-fires the daemon "
                                          "wake; the producer is proven absent in this generation "
                                          "(E9812). Message format [O], trigger/timing [A]; a rung "
                                          "saved with it on is stand-in lineage (default: 0 = off)");
    object_class_property_add_bool(oc, "standin-wake-rewind", cp_get_standin_wake_rewind,
                                   cp_set_standin_wake_rewind);
    object_class_property_set_description(oc, "standin-wake-rewind",
                                          "[stand-in] E9821: OPT-IN, NOT A HARDWARE MODEL. With "
                                          "standin-wake-cmd2, also rewinds the display descriptor "
                                          "index [0x016EFDDB] to 2 at the second fire (the wake "
                                          "handler 0x731F68 advances it to 3 after the first wake, "
                                          "E9820), so the second id-1 command reaches the wake slot. "
                                          "Stand-in rung lineage.");
    object_class_property_add(oc, "standin-wake-cmd2", "uint32",
                              cp_get_standin_wake_ms2,
                              cp_set_standin_wake_ms2, NULL, NULL);
    object_class_property_set_description(oc, "standin-wake-cmd2",
                                          "[stand-in] E9817: OPT-IN, NOT A HARDWARE MODEL. At "
                                          "this many guest ms after init (must be after "
                                          "standin-wake-cmd, compute mode only) the machine re-arms "
                                          "the wake-guard pair 0x01A17846/0x01A17847 to 1 - the B7 "
                                          "receiver 0x731962 success shape (E9816 decode) - and "
                                          "fires ONE more tail-driven slot like standin-wake-cmd, "
                                          "because the vcom peer that would post B7 is absent in "
                                          "co-sim (E9811); the second daemon wake can then reach "
                                          "table[1] Board_Monitor_Task (state machine: table[0] "
                                          "returns state 1 by default, E9816). Format [O], timing "
                                          "[A]; a rung saved with it on is stand-in lineage "
                                          "(default: 0 = off)");
    object_class_property_add(oc, "standin-wake-cmd-slot-pa", "uint32",
                              cp_get_standin_wake_slot_pa,
                              cp_set_standin_wake_slot_pa, NULL, NULL);
    object_class_property_set_description(oc, "standin-wake-cmd-slot-pa",
                                          "[stand-in] E9815: 0 (default) = compute the slot from the "
                                          "live ring tail (E9240 section 5.4 tail-driven protocol); "
                                          "non-zero = legacy E9813 fixed-PA diagnostic placement "
                                          "(0x2020..0x3CDF page offset, tail NOT advanced, delivery "
                                          "cannot succeed)");
    object_class_property_add(oc, "standin-wake-cmd-body-off", "uint32",
                              cp_get_standin_wake_body_off,
                              cp_set_standin_wake_body_off, NULL, NULL);
    object_class_property_set_description(oc, "standin-wake-cmd-body-off",
                                          "[stand-in] E9813: peer-shadow offset of the 20-byte "
                                          "command body (default 0x1E000)");
    object_class_property_add(oc, "standin-wake-cmd-bell-ch", "uint32",
                              cp_get_standin_wake_bell_ch,
                              cp_set_standin_wake_bell_ch, NULL, NULL);
    object_class_property_set_description(oc, "standin-wake-cmd-bell-ch",
                                          "[stand-in] E9813: BELL channel of the notification "
                                          "(0 = INTID 290, 1 = INTID 289; default 0)");
    object_class_property_set_description(oc, "cp-front-media",
                                          "[param] E9789 co-sim front media: guest ms after CP "
                                          "init at which the machine arms front event slot 6 "
                                          "(pending/route-B guard/event state at 0x16B21B0/B3/BD) "
                                          "and writes the media fields {EnFlag RM2, rm2 port_state "
                                          "1} to the route-B buffer 0x10BA3C0; the real firmware "
                                          "then runs 0xBFC908 -> 0xBFC644 -> 0xBFABAA -> "
                                          "0xBFACAC -> AP qid 0x8028017C (default: 0 = off)");
    a6700_opts_class_init(oc);      /* P-004 E1: explicit-set tracking and models= (after every property) */
}

static const TypeInfo sony_a6700_cp_machine_type = {
    .name       = TYPE_SONY_A6700_CP_MACHINE,
    .parent     = TYPE_MACHINE,
    .instance_size = sizeof(SonyA6700CpState),
    .instance_init = sony_a6700_cp_instance_init,
    .class_init = sony_a6700_cp_class_init,
    .interfaces = A6700_MACHINE_INTERFACES,
};

static void sony_a6700_cp_machine_register(void)
{
    type_register_static(&sony_a6700_cp_machine_type);
}

type_init(sony_a6700_cp_machine_register)
