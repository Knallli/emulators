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
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "chardev/char-fe.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "qemu/timer.h"
#include "hw/boards.h"
#include "hw/irq.h"
#include "hw/loader.h"
#include "system/reset.h"
#include "hw/qdev-properties.h"
#include "system/system.h"
#include "system/runstate.h"
#include "qemu/host-utils.h"
#include "migration/blocker.h"
#include "exec/address-spaces.h"
#include "qemu/rcu.h"
#include "hw/char/pl011.h"
#include "hw/intc/arm_gic.h"
#include "hw/sysbus.h"
#include "target/arm/cpu.h"
#include "target/arm/gtimer.h"
#include "target/arm/cpregs.h"
#include "a6700-layout.h"     /* before any header that calls vmstate_register() */
#include "a6700-timebase.h"
#include "a6700-runctl.h"
#include "a6700-uart-tap.h"
#include "a6700-logrl.h"
#include "a6700-snap.h"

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
#define CP_TIMER_NIRQ   4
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
 */
#define CP_RDCL0_GROUPS 2
#define CP_RDCL0_PAGE   0x1000
#define CP_RDCL0_SUB_OFFSET 0x2000
static const hwaddr cp_rdcl0_group_bases[CP_RDCL0_GROUPS] = {
    0xF3410000ULL,
    0xF3510000ULL,
};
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
    bool gap_scu_cmd;        /* E9599 cp-scu-cmd */
    bool gap_adc_irq;        /* E9599 cp-adc-irq */
    bool cp_sio_window;      /* E9848 cp-sio-window: SIO register window (C13), inert */
    bool ospi_flash;
    char *ospi_flash_image;
    bool pc_sample;
    bool cp_dram_ext;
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
    bool dma330;             /* E9428: executing PL330 pair at 0xF1056000/0xF1057000 */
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
        a6700_logrl_flush();
        _exit(2);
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
 */
#define CP_OSPI_FLASH_ID_LO 0x003A80C2u

static bool cp_ospi_flash_on;
static uint32_t cp_ospi_cmd;        /* +0x90 as last written, bit 0 cleared */
static uint32_t cp_ospi_rd_lo;      /* +0xA0 */
static uint32_t cp_ospi_rd_hi;      /* +0xA4 */
static uint8_t *cp_ospi_flash_buf;  /* constructed NOR image, not yet read */
static size_t cp_ospi_flash_len;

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
        return cp_ospi_flash_on;
    default:
        return false;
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
 *   the controller's write opcode (+0x08 bits 7:0, CSPI_SetConfig case 0xD [O 0x16047E]) is 0x12.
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
static uint8_t *cp_adam_nb;          /* Adam 0x17800000..0x19FFFFFF */
static QEMUTimer *cp_adam_rdy_timer;
static qemu_irq cp_adam_p97;
static uint32_t cp_adam_rdy_ns = 1000000;  /* [A] Adam INTROM time is [U] */
static char *cp_adam_status_path;
static unsigned cp_adam_nstatus;
static struct { uint32_t boot; int64_t polls; uint32_t value; } cp_adam_status[CP_ADAM_MAX_STATUS];

static uint32_t cp_adam_pc(void)
{
    ARMCPU *cpu = current_cpu ? ARM_CPU(current_cpu) : NULL;

    if (!cpu) {
        return 0;
    }
    return is_a64(&cpu->env) ? (uint32_t)cpu->env.pc : cpu->env.regs[15];
}

/* Fail-closed stop; returns MEMTX_ERROR for an exact stop (runctl) after the log line. */
static MemTxResult cp_adam_refuse(const char *what, hwaddr cpaddr, uint32_t adam,
                                  uint64_t val, bool is_write)
{
    fprintf(stderr, "adam-stub: REFUSE %s pc=0x%08x adam=0x%08x val=0x%08" PRIx64 "\n",
            what, cp_adam_pc(), adam, val);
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
            p = cp_adam_nb + (base - CP_ADAM_NB_BASE);
        } else {
            p = cp_adam_fe + (base - CP_ADAM_FE_BASE);
        }
        /* hash from the region base to the highest written byte */
        sha = g_compute_checksum_for_data(G_CHECKSUM_SHA256, p, cp_adam.region_hi[r] - base);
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
    fprintf(stderr, "adam-stub: P9.7 <- 1 (BOOT_RDY [A], %u ns after P8.4)\n", cp_adam_rdy_ns);
}

static void cp_adam_boot_req(void *opaque, int n, int level)
{
    level = !!level;
    if ((uint32_t)level == cp_adam.p84) {
        return;
    }
    cp_adam.p84 = level;
    fprintf(stderr, "adam-stub: P8.4 %d -> boot_req pc=0x%08x\n", level, cp_adam_pc());
    if (level) {
        timer_mod(cp_adam_rdy_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + cp_adam_rdy_ns);
    } else {
        timer_del(cp_adam_rdy_timer);
        qemu_set_irq(cp_adam_p97, 0);
        fprintf(stderr, "adam-stub: P9.7 <- 0 (P8.4 low, reset [A])\n");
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
    fprintf(stderr, "adam-stub: REFUSE stig %s pc=0x%08x adam=0x%08x val=0x%08x\n", why,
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
            fprintf(stderr, "adam-stub: STIG op=0x72 addr=0x100 <- 0x%x (crc %s)\n", v,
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
        fprintf(stderr, "adam-stub: STIG op=0x65 addr=0x200 -> 0x%08x (crc read, %s)\n",
                *rd_lo, cp_adam.crc_armed ? "armed" : "not armed");
    }
    return CP_ADAM_STIG_DONE;
}

static void cp_ospi_flash_start(uint32_t cmd, uint64_t val)
{
    uint32_t op = cmd >> 24;
    bool rden = (cmd >> 23) & 1;
    uint32_t rdbytes = ((cmd >> 20) & 7) + 1;  /* [r4+4] = read bytes (0x161DFC..0x161E06) */
    uint32_t rd_lo;

    if (cp_mmio.trace) {
        cp_ospi_flash_trace_request();
    }
    cmd &= ~1u;  /* bit 0 is the start trigger, not stored */
    if (cp_adam_on) {  /* E9428: config registers 0x100/0x200 of the Adam slave */
        int r = cp_adam_stig(cmd, val, &rd_lo);

        if (r == CP_ADAM_STIG_REFUSED) {
            return;
        }
        if (r == CP_ADAM_STIG_DONE) {
            goto done;
        }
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
    fprintf(stderr, "a6700-cp: OSPI flash image %zu bytes loaded (E9356; read path "
            "not decoded)\n", len);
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
    } else if (cp_ospi_flash_on && word == 0x90) {
        v = cp_ospi_cmd & ~2u;  /* completed: bit 1 (in progress) clear */
    } else if (cp_ospi_flash_on && word == 0xA0) {
        v = cp_ospi_rd_lo;
    } else if (cp_ospi_flash_on && word == 0xA4) {
        v = cp_ospi_rd_hi;
    } else if (cp_ospi_flash_on && word == 0xBC) {
        v = (cp_ospi_words[0xB4 / 4] & BIT(30)) ? 0x8000 : 0;  /* PHY ready [A] */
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
    } else if (cp_ospi_flash_on && word == 0x90) {
        v = (cp_ospi_cmd & ~mask) | (((uint32_t)val << shift) & mask);
        if (v & 1) {
            cp_ospi_flash_start(v, val);  /* start trigger: executes at the write */
        } else {
            cp_ospi_cmd = v;  /* argument stage, no start */
        }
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
 *       0x104A = 33.36 ms = one 29.97 Hz frame, so the delay unit is 1 us [I].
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
 */
static uint32_t cp_vphs_set_status(CpVphSync *m, uint32_t in)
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
    cp_vphs_update_lines(m);
    return hit;
}

/* One sync pulse on event input @in of unit 2. */
static void cp_vphs_event(CpVphSync *m, uint32_t in, int64_t now)
{
    uint32_t hit = cp_vphs_set_status(m, in);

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
    hit = cp_vphs_set_status(f->vph, CP_VPF_INPUT);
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
    hit = cp_vphs_set_status(f->vph, CP_VLF_INPUT);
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
    cp_vphs_event(m, cp_vphs_input(m->last_period_ns), now);
    if (cp_vpf) {
        cp_vpf_frame(cp_vpf, now);          /* E9644: no-op unless cp-vph-pnl-frame=on */
    }
    if (cp_vph_line) {
        cp_vlf_frame(cp_vph_line, now);     /* E9797: no-op unless cp-vph-line-frame=on */
    }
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

        if (mode) {
            m->rtg_deadline[ch] = now + (int64_t)delay_us * 1000;
            cp_vphs_rtg_rearm(m);
            if (m->rtg_fires < 12) {
                error_printf("a6700-cp-vph-sync: unit 2 timer %d started: mode %u, %u us\n",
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
 *   [O] the firmware's own period of the CamV event is 33,366 us: the SyncTask timing record
 *       (pointer at 0x16A3CF4, rung e9590) holds +0x2C = 33366, +0x30 = 8341, +0x34 = 4170, CamV
 *       0x4CAB38 expects the int_HS count 7 at each event ("FW: HS jump" otherwise) and int_HS
 *       0x4D0458 re-arms itself 7 times at +0x34 = 4170 us.  Run e9767-c2 delivered the event
 *       every 16,683 us and the firmware took the "HS jump" branch 304 times in 304 events.
 *   [I] so one event on input 22 = 900,900 clocks of 27 MHz (33,366.67 us).  The 54 MHz reading
 *       of E9648 for VPH_PNL / RECV is not changed here; whether the camera generators run on
 *       half that clock or input 22 sees every second period is [U].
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
 * Nothing else is created: inputs other than 22, unit 1, every other register and all memory stay
 * as they are, and there is no reply.  The blob "cp-camv-sync" exists only with the option on.
 */
#define CP_CAMV_GEN_OFF         0x888       /* MTG CAM0_1 period/enable */
#define CP_CAMV_VFC_EN_OFF      0x1404      /* MTG_REG_VFC_EN */
#define CP_CAMV_CNT_OFF         0x1414      /* MTG_REG_VFC0_MAIN_L */
#define CP_FRC0_BASE            0xF4830000ULL
#define CP_FRC0_INTID           0x25        /* INT_NO_FRC0 */
#define CP_RTG0_INTID           0x26        /* INT_NO_RTG0 */
#define CP_CAMV_INPUT           22
#define CP_CAMV_CLK_HZ          27000000ULL /* E9794: 27 MHz anchored - firmware camera V record 33366 us = 900,900 / 27e6 (FUN_00b0b746 / FUN_00b0b682); E9648's 54 MHz reading is for VPH_PNL/RECV */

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
} CpCamV;

static CpCamV *cp_camv;
static CpRegs *cp_camv_pending_pipe;

static uint32_t cp_camv_period_ns(const CpCamV *m)
{
    uint64_t clocks = (uint64_t)(m->pipe_r[CP_CAMV_GEN_OFF >> 2] & 0x3FFFFFF) + 1;

    return muldiv64(clocks, NANOSECONDS_PER_SECOND, CP_CAMV_CLK_HZ);
}

static bool cp_camv_enabled(const CpCamV *m)
{
    return m->pipe_r[CP_CAMV_GEN_OFF >> 2] & BIT(31);
}

/* Unit-0 counter +0xE0 [A]: 1 us steps from the model's first run start. */
static uint32_t cp_camv_counter(CpCamV *m, int64_t now)
{
    if (!m->origin_set) {
        m->origin_set = true;
        m->origin_ns = now;
    }
    return (uint32_t)((now - m->origin_ns) / 1000);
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

static void cp_camv_tick(void *opaque)
{
    CpCamV *m = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t *cnt = &m->pipe_r[CP_CAMV_CNT_OFF >> 2];
    bool en = m->pipe_r[CP_CAMV_VFC_EN_OFF >> 2] & BIT(0);
    uint32_t hit = 0;
    int ch;

    if (!cp_camv_enabled(m)) {
        return;                 /* disabled between arm and expiry: no pulse, no re-arm */
    }
    m->last_period_ns = cp_camv_period_ns(m);
    m->ticks++;
    if (en) {
        *cnt = (*cnt & 0xFF000000u) | ((*cnt + 1) & 0x00FFFFFFu);
        m->counted++;
    }
    for (ch = 0; ch < 8; ch++) {
        if ((m->u0[0x10 >> 2] & BIT(ch)) && m->u0[(0x40 >> 2) + ch] == CP_CAMV_INPUT &&
            m->u0[(0x60 >> 2) + CP_CAMV_INPUT] != 0) {
            hit |= BIT(ch);
            m->u0[(0x20 >> 2) + ch] = cp_camv_counter(m, now);     /* channel latch */
        }
    }
    m->u0[0x04 >> 2] |= hit;
    cp_camv_update_lines(m);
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
                                  ((now - m->origin_ns) / 1000 + delta) * 1000;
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
    if (!cp_camv || r->base != CP_FRC0_BASE || word != 0xE0) {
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

static void cp_camv_create(CpRegs *pipe, CpRegs *u0, DeviceState *gic)
{
    CpCamV *m = g_new0(CpCamV, 1);
    A6700SnapBlob *b;

    m->pipe_r = pipe->r;
    m->u0 = u0->r;
    m->irq_frc = qdev_get_gpio_in(gic, CP_FRC0_INTID - 32);
    m->irq_rtg = qdev_get_gpio_in(gic, CP_RTG0_INTID - 32);
    m->tick_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_camv_tick, m);
    m->rtg_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_camv_rtg_fire, m);
    b = a6700_snap_register("cp-camv-sync", 0, m, sizeof(*m));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCamV, pipe_r));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCamV, u0));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCamV, irq_frc));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCamV, irq_rtg));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCamV, tick_timer));
    a6700_snap_keep(b, A6700_SNAP_FIELD(CpCamV, rtg_timer));
    a6700_snap_timer(b, m->tick_timer);
    a6700_snap_timer(b, m->rtg_timer);
    cp_camv = m;
    qemu_add_vm_change_state_handler(cp_camv_vm_state, m);
    error_printf("sony-a6700-cp: cp-camv-sync=on (E9767): MTG CAM0_1 0xF5410888 (27 MHz [I]) -> "
                 "VFC0 0xF5411414[23:0] += 1 [I] and unit-0 event input %u [A] -> INTID 0x25; "
                 "unit-0 counter +0xE0 (1 us [I], free-running [A]), channel latch and compare "
                 "timers -> INTID 0x26; no other register or reply; "
                 "opt-in until verified\n", CP_CAMV_INPUT);
}

/* E9772 cp-lens-detect-open: defined with its contract next to the property accessors. */
#define CP_LENS_DETECT_RESET_HIGH "17.21"
static bool cp_lens_detect_open;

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

    hit = cp_vphs_set_status(d->vph, d->input);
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
 *    value (v & 0x101) == 1 of the poll at 0xBEF680. Other words are plain.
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

static uint64_t cp_regs_read(void *opaque, hwaddr off, unsigned size)
{
    CpRegs *s = opaque;
    uint32_t v = s->r[off >> 2];

    if (cp_is_scu_pll(s->base + off) && (v & BIT(27))) {
        v |= BIT(24);
    }
    v = cp_mtg_status_derive(s, off & ~3ULL, v);    /* E9607: no-op unless cp-mtg-status=on */
    v = cp_camv_counter_read(s, off & ~3ULL, v);    /* E9767: no-op unless cp-camv-sync=on */
    return (v >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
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
    if (cp_gap_write(s, word, v)) {     /* E9599: no-op unless a cp-hs-latch/-prc-ports/-scu-cmd/-adc-irq opt-in is on */
        return;
    }
    if (!s->setclr || cp_is_scu_pll(s->base + word)) {
        s->r[word >> 2] = v;
        cp_mtg_written(s, word);    /* E9551: no-op unless cp-mtg-recv-tick=on */
        cp_vph_written(s, word);    /* E9598: no-op unless cp-vph-sync=on */
        cp_camv_written(s, word);   /* E9767: no-op unless cp-camv-sync=on */
        cp_ref_written(s, word);    /* E9770: no-op unless cp-mtg-ref-tick=on */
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

static MemoryRegion *cp_create_regs(MemoryRegion *sysmem, const char *name,
                                    hwaddr base, hwaddr size, bool setclr)
{
    CpRegs *s = g_new0(CpRegs, 1);

    s->setclr = setclr;
    s->base = base;
    s->r = g_new0(uint32_t, size / 4);
    memory_region_init_io(&s->mr, NULL, &cp_regs_ops, s, name, size);
    memory_region_add_subregion_overlap(sysmem, base, &s->mr, 1);
    {
        /* E9413 snapshot state: the register words (one section per window base) */
        A6700SnapBlob *b = a6700_snap_register("cp-regs", (int)(base >> 12), s, sizeof(*s));

        a6700_snap_keep(b, A6700_SNAP_FIELD(CpRegs, mr));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpRegs, r));
        a6700_snap_buf(b, s->r, size);
    }
    return &s->mr;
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
 * far [A]). The per-channel config page 0xF1058000 + ctrl*0x1000 + ch*0x20 + 0x100..0x110
 * (0xBDA084..0xBDA3BA write-then-read-back) is plain storage [A]: no meaning is attached.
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
    cp_create_regs(sysmem, "cp-dma330-chcfg", 0xF1058000, 0x2000, false);
    error_printf("sony-a6700-cp: cp-dma330=on (E9428): pl330 x2 at 0x%llx/0x%llx, events -> "
                 "INTID 312..319 / 345..352, abort -> 344 / 377; 0xF1058000 config pages as "
                 "storage [A]\n", (unsigned long long)CP_DMA0_BASE,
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
typedef struct CpZpdPage {
    MemoryRegion mr;
    uint32_t *r;
    bool ack_write_logged;
} CpZpdPage;

static uint64_t cp_zpd_read(void *opaque, hwaddr off, unsigned size)
{
    CpZpdPage *s = opaque;
    uint32_t v = (off & ~3ULL) == CP_ZPD_ACK_OFF ? 0 : s->r[off >> 2];

    return (v >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
}

static void cp_zpd_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    CpZpdPage *s = opaque;
    hwaddr word = off & ~3ULL;
    uint32_t v = (uint32_t)val;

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
    s->r[word >> 2] = v;
}

static const MemoryRegionOps cp_zpd_ops = {
    .read = cp_zpd_read,
    .write = cp_zpd_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void cp_create_zpd(MemoryRegion *sysmem)
{
    CpZpdPage *s = g_new0(CpZpdPage, 1);

    s->r = g_new0(uint32_t, CP_ZPD_PAGE / 4);
    memory_region_init_io(&s->mr, NULL, &cp_zpd_ops, s, "cp-zpd-window",
                          CP_ZPD_PAGE);
    memory_region_add_subregion_overlap(sysmem, CP_ZPD_BASE, &s->mr, 1);
    {
        A6700SnapBlob *b = a6700_snap_register("cp-zpd", 0, s, sizeof(*s));   /* E9413 */

        a6700_snap_keep(b, A6700_SNAP_FIELD(CpZpdPage, mr));
        a6700_snap_keep(b, A6700_SNAP_FIELD(CpZpdPage, r));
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

static bool cp_dmac_local_ok(uint64_t addr, uint32_t len)
{
    return addr < CP_DMAC_LOCAL_SIZE && len <= CP_DMAC_LOCAL_SIZE - addr;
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
    static char reason[160];

    if (llp >= CP_DMAC_LOCAL_SIZE) {
        snprintf(reason, sizeof(reason),
                 "list entry 0 at 0x%llx is outside CP DRAM",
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
        if (ea + 0x18ULL > CP_DMAC_LOCAL_SIZE) {
            snprintf(reason, sizeof(reason),
                     "list entry %u at 0x%llx is outside CP DRAM",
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
                         "entry %u src 0x%llx is not CP DRAM [0, 0x10000000)",
                         i, (unsigned long long)src);
                return reason;
            }
            if (!cp_dmac_peer_off(dst, len, &off)) {
                snprintf(reason, sizeof(reason),
                         "entry %u dst 0x%llx is not the peer page set "
                         "0x8_03f80000..0x8_03ffffff",
                         i, (unsigned long long)dst);
                return reason;
            }
            copies[n].local = src;
            copies[n].shadow = off;
        } else {
            /* C10: bank B is peer -> local, dst never guest-owned. */
            if (!cp_dmac_peer_off(src, len, &off)) {
                snprintf(reason, sizeof(reason),
                         "entry %u src 0x%llx is not the peer page set "
                         "0x8_03f80000..0x8_03ffffff",
                         i, (unsigned long long)src);
                return reason;
            }
            if (!cp_dmac_local_ok(dst, len)) {
                snprintf(reason, sizeof(reason),
                         "entry %u dst 0x%llx is not CP DRAM [0, 0x10000000)",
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
        return;
    }
    total = cp_dmac_do_copies(s, bank, copies, ncopies);
    if (bank == 0 && s->link && !cp_link_publish_flush(s->link)) {
        cp_dmac_log("bank A q %u: the peer link refused the WRITE frame; the "
                    "copy stays in the model shadow and nothing was published",
                    q);
    }
    s->status[bank] |= 1u << q;
    cp_dmac_update_irq(s);
    cp_dmac_log("done bank %c q %u: %u entries, %llu bytes; status 0x%08x, "
                "INTID %d line %d", bank ? 'B' : 'A', q, ncopies,
                (unsigned long long)total, s->status[bank], CP_DMAC_INTID,
                s->status[0] != 0 || s->status[1] != 0);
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
    sha = g_compute_checksum_for_data(G_CHECKSUM_SHA256, p + 8, len);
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
            sha = g_compute_checksum_for_data(G_CHECKSUM_SHA256, all,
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

static void sony_a6700_cp_init(MachineState *machine)
{
    a6700_models_apply(OBJECT(machine));    /* P-004 E1: models=none before the defaults resolve */
    cp_defon_resolve(SONY_A6700_CP_MACHINE(machine));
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
    if (s->pcie_ep && !s->loader_exec) {
        error_report("sony-a6700-cp: cp-pcie-ep=respond requires cp-loader-exec=on "
                     "(the handshake belongs to the loader stage)");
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
        qdev_realize(cpudev, NULL, &error_fatal);
        sysbus_connect_irq(gicbus, i, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(gicbus, i + s->cp_cores,
                           qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
        /* Usual a15 PPI numbering (as QEMU virt). */
        qdev_connect_gpio_out(cpudev, GTIMER_PHYS, qdev_get_gpio_in(gic, ppibase + 14));
        qdev_connect_gpio_out(cpudev, GTIMER_VIRT, qdev_get_gpio_in(gic, ppibase + 11));
        qdev_connect_gpio_out(cpudev, GTIMER_HYP, qdev_get_gpio_in(gic, ppibase + 10));
        qdev_connect_gpio_out(cpudev, GTIMER_SEC, qdev_get_gpio_in(gic, ppibase + 13));
        rctx->cpu = ARM_CPU(cpuobj);
        rctx->pc = s->loader_exec ? CP_LOADER_ENTRY : CP_ENTRY;
        qemu_register_reset(cp_reset, rctx);
    }

    cp_mmio.stop = s->mmio_stop;
    cp_mmio.trace = s->mmio_trace;
    memory_region_init_io(catchall, NULL, &cp_unmapped_ops, NULL, "cp.unmapped",
                          4 * GiB);
    memory_region_add_subregion_overlap(sysmem, 0, catchall, -1000);

    for (size_t i = 0; i < ARRAY_SIZE(cp_ram); i++) {
        MemoryRegion *mr = g_new0(MemoryRegion, 1);

        memory_region_init_ram(mr, NULL, cp_ram[i].name, cp_ram[i].size,
                               &error_fatal);
        memory_region_add_subregion(sysmem, cp_ram[i].base, mr);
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
        }
    }

    /* [A] SCU at the main machine's 0xF1388000 (RESET(4) SET/CLR seen at 0x344/0x348). */
    cp_create_regs(sysmem, "cp-scu", 0xF1388000, 0x1000, true);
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
    a6700_timebase_start(&s->tb, "sony-a6700-cp");
    a6700_runctl_start(&s->rc, "sony-a6700-cp");
    if (s->ospi_flash && !s->ospi_model) {
        error_report("sony-a6700-cp: cp-ospi-flash=on needs cp-ospi-model=on");
        exit(1);
    }
    if (s->ospi_model) {
        MemoryRegion *ospi = g_new0(MemoryRegion, 1);

        cp_ospi_config = 0;
        memset(cp_ospi_words, 0, sizeof(cp_ospi_words));
        cp_ospi_flash_on = s->ospi_flash;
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
     * [A] Standard PL011 at the main machine's first UART address 0xF1000000
     * (0x1000 stride), same IP assumed on the CP LSI; serial 0 goes to the
     * -serial backend, IRQ unwired.
     */
    pl011_create(0xF1000000ULL, NULL,
                 a6700_uart_tap_chardev(&s->uart_tap, 0, serial_hd(0)));

    /*
     * [A] Five DesignWare-I2C-like controllers i2c0..i2c4 at 0xF1012000 + n*0x1000
     * as plain stored values (DW register map is [I]; the DT names i2c0/i2c1 with
     * INTIDs 248/249; IRQs unwired). After IC_ENABLE (+0x6C) = 0 a real controller
     * reads IC_ENABLE_STATUS (+0x9C) bit 0 = 0, so the disable poll passing on a
     * stored zero is consistent. COMP_PARAM_1 (+0xF4), COMP_VERSION (+0xF8) and
     * COMP_TYPE (+0xFC) are IP-configuration constants we do not know and read 0
     * (a real DW I2C has COMP_TYPE 0x44570140; not invented): any code branching
     * on depths/type runs on an invented zero. Transfers, FIFOs and interrupts are
     * NOT modelled: a poll on TFE/RFNE/ACTIVITY will spin or fail.
     */
    cp_create_regs(sysmem, "cp-i2c", 0xF1012000, 5 * 0x1000, false);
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
    cp_create_regs(sysmem, "cp-adc0", 0xF1040000, 0x1000, false);
    cp_create_regs(sysmem, "cp-adc1", 0xF1041000, 0x1000, false);
    /* E9599 opt-ins (default off); see the comment above cp_gap_write() */
    cp_gap_hs_latch = s->gap_hs_latch;
    cp_gap_scu_cmd = s->gap_scu_cmd;
    cp_gap_prc_ports = s->gap_prc_ports;
    cp_gap_adc_irq = s->gap_adc_irq;
    if (s->gap_prc_ports) {
        cp_create_regs(sysmem, "cp-prc-ports", 0xF35A1000, 0x1000, false);
    }
    if (s->gap_adc_irq) {
        cp_gap_adc_line[0] = qdev_get_gpio_in(gic, 452 - 32);
        cp_gap_adc_line[1] = qdev_get_gpio_in(gic, 453 - 32);
    }
    {
        MemoryRegion *u0_mr = cp_create_regs(sysmem, "cp-dev-f483", CP_FRC0_BASE, 0x1000, false);

        if (s->camv_sync) {     /* E9767 (opt-in until verified) */
            cp_camv_create(cp_camv_pending_pipe, container_of(u0_mr, CpRegs, mr), gic);
        }
    }
    cp_create_regs(sysmem, "cp-dev-f484", 0xF4840000, 0x1000, false);
    {
        MemoryRegion *u2_mr = cp_create_regs(sysmem, "cp-dev-f485", CP_FRC2_BASE, 0x1000, false);

        if (s->vph_sync) {
            cp_vph_sync_create(cp_vph_sync_pending_pipe, container_of(u2_mr, CpRegs, mr), gic);
            if (s->evr_diag_input >= 0) {
                cp_evr_diag_create(cp_vphs, (uint32_t)s->evr_diag_input, s->evr_diag_period_ns);
            }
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
    cp_create_regs(sysmem, "cp-hs", 0xF4800000, 0x10000, false);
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
                         "W1C +0x10/+0x104, INTID 0x7B..0x7E level; other commands NOT "
                         "executed\n");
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
    if (s->cp_sio_window) {
        /*
         * E9848 cp-sio-window: the CP SIO register window 0xF1005000..0xF100B000
         * (six channel blocks, stride 0x1000; INVENTORY C13) as plain storage,
         * reset 0. INERT: the pbl_sio_* driver family is debug-command-only with
         * no boot caller (E9823), so firmware does not touch the window in
         * co-sim; per-register semantics stay [U] and no protocol traffic is
         * fabricated. The SIO INTIDs 0x1BC..0x1C1 are firmware-derived, but the
         * driver never enables them here, so no GIC wiring is added.
         */
        cp_create_regs(sysmem, "cp-sio-window", 0xF1005000, 0x6000, false);
        error_printf("sony-a6700-cp: cp-sio-window=on (E9848): SIO register window "
                     "0xF1005000..0xF100B000 (6 blocks stride 0x1000, C13) as plain "
                     "storage; INERT (pbl_sio_* debug-only, never started), semantics "
                     "[U], no traffic fabricated\n");
    }
    if (s->vph_window) {
        /*
         * [A] cp-vph-window: the first VPH page 0xF42A0000 as plain storage
         * (CP_VPH_BASE above). One page only; the rest stays fail-closed.
         */
        cp_create_regs(sysmem, "cp-vph-status", CP_VPH_BASE, CP_VPH_PAGE, false);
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
    for (unsigned i = 0; i < s->rdcl0_groups; i++) {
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
    }
    if (s->pcie_ep) {
        cp_create_pcie_ep(sysmem);
    }

    gpio = qdev_new("a6700-gpio");
    if (s->cp_link_bell_out && s->cp_link_dev) {
        /* [A] M5c: the latch is read back (RDATA = driven level) for P18.3/2. */
        qdev_prop_set_uint32(gpio, "p18-bell-mask", BIT(2) | BIT(3));
        qdev_prop_set_bit(gpio, "p18-latch-rdata", true);
    }
    {
        /*
         * reset-high list: E9428 [A] Adam BOOT_ERR P9.4 (active low [I]) reads 1 from reset (no
         * error); E9772 lens detect P17.21 reads 1 from reset (empty mount).
         */
        g_autofree char *high = g_strdup_printf("%s%s%s", s->adam_stub ? "9.4" : "",
                                                s->adam_stub && cp_lens_detect_open ? "," : "",
                                                cp_lens_detect_open ?
                                                CP_LENS_DETECT_RESET_HIGH : "");
        if (*high) {
            qdev_prop_set_string(gpio, "reset-high", high);
        }
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(gpio), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 0, 0xF101D000ULL);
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

    if (!s->cp_image) {
        error_report("sony-a6700-cp: cp-image=<path> is required");
        exit(1);
    }
    if (!g_file_get_contents(s->cp_image, (gchar **)&data, &len, &err)) {
        error_report("sony-a6700-cp: cannot read %s: %s", s->cp_image,
                     err->message);
        exit(1);
    }
    if (CP_ENTRY + len > cp_ram[0].size) {
        error_report("sony-a6700-cp: image does not fit DRAM");
        exit(1);
    }
    preloads = cp_parse_preloads(s);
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

static bool cp_get_pc_sample(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->pc_sample;
}

static void cp_set_pc_sample(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->pc_sample = value;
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

/* E9848 cp-sio-window */
static bool cp_get_sio_window(Object *obj, Error **errp)
{
    return SONY_A6700_CP_MACHINE(obj)->cp_sio_window;
}

static void cp_set_sio_window(Object *obj, bool value, Error **errp)
{
    SONY_A6700_CP_MACHINE(obj)->cp_sio_window = value;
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

static bool cp_get_lens_detect_open(Object *obj, Error **errp)
{
    return cp_lens_detect_open;
}

static void cp_set_lens_detect_open(Object *obj, bool value, Error **errp)
{
    cp_lens_detect_open = value;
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
    SONY_A6700_CP_MACHINE(obj)->aif_family = 9;
    SONY_A6700_CP_MACHINE(obj)->f348_window = true;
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
    SONY_A6700_CP_MACHINE(obj)->gap_scu_cmd = true;
    SONY_A6700_CP_MACHINE(obj)->gap_adc_irq = true;
    SONY_A6700_CP_MACHINE(obj)->ospi_flash = false;
    SONY_A6700_CP_MACHINE(obj)->pc_sample = false;
    SONY_A6700_CP_MACHINE(obj)->cp_dram_ext = true;
    SONY_A6700_CP_MACHINE(obj)->pc_sample_probe = g_strdup("");
    SONY_A6700_CP_MACHINE(obj)->pc_sample_window = g_strdup("");
    SONY_A6700_CP_MACHINE(obj)->ospi_flash_image = g_strdup("");
    /*
     * E9605 owner decision 2026-12-08: pure hardware models default ON (=off for
     * flag-off controls).  Kept off: cp-loader, cp-loader-exec (boot-mode
     * alternative needing the loader preloads), cp-pcie-ep (host-made JUMP answer),
     * cp-dma330 (alternative to cp-dma-window), adam-stub*, cp-ospi-flash (needs
     * an image), cp-rdcl0-groups, cp-mtg-recv-period-ns (PROBE), cp-rr-slice-ns,
     * cp-link-snap (harness-managed), mmio-stop (fail-closed guard), debug/trace.
     */
    SONY_A6700_CP_MACHINE(obj)->cp_jpeg = true;
    SONY_A6700_CP_MACHINE(obj)->cp_gpe = g_strdup("sync");
    SONY_A6700_CP_MACHINE(obj)->mtg_recv_tick = true;
    SONY_A6700_CP_MACHINE(obj)->mtg_status = true;
    /* Owner decision 2026-12-10: hardware models are integrated default on (=off is the control). */
    SONY_A6700_CP_MACHINE(obj)->vph_pnl_frame = true;
    SONY_A6700_CP_MACHINE(obj)->vph_line_frame = true;
    SONY_A6700_CP_MACHINE(obj)->camv_sync = true;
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
                                          "[param] Flat CP image loaded and entered at 0x00108000");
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
                                          "(op, addr, pc), later ones are counted and summarised "
                                          "at exit; full: every line, as before");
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
                                          "a6700-timer compare event on GIC INTIDs 413..416 "
                                          "(channels 0..3, the image's static INTNO table at "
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
                                          "is never mapped by this property "
                                          "(default: 0/none)");
    object_class_property_add_bool(oc, "cp-hs-latch", cp_get_gap_hs_latch, cp_set_gap_hs_latch);
    object_class_property_set_description(oc, "cp-hs-latch",
        "[model] E9599: HS page 0xF48081E0 latch strobe self-clears at once (fn 0xA46F5A spin); default: on (E9605), =off for a control");
    object_class_property_add_bool(oc, "cp-prc-ports", cp_get_gap_prc_ports, cp_set_gap_prc_ports);
    object_class_property_set_description(oc, "cp-prc-ports",
        "[model] E9599: map 0xF35A1000 (PRC0 AIC port page) as plain storage; busy bit 31 of +0x204/+0x284 "
        "clears when the stop bit 30 is written; default: on (E9605), =off for a control");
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
                                          "CONFIG bit 31 idle reads 1, the read-back "
                                          "verified words are plain storage, other offsets "
                                          "stay fail-closed; default: on (E9605), =off for a control)");
    object_class_property_add_bool(oc, "cp-dma330", cp_get_dma330, cp_set_dma330);
    object_class_property_set_description(oc, "cp-dma330",
                                          "[stand-in] E9428: QEMU pl330 pair at 0xF1056000/0xF1057000 "
                                          "with the image's INTIDs (replaces cp-dma-window); "
                                          "default: off");
    object_class_property_add_bool(oc, "cp-sio-window", cp_get_sio_window,
                                   cp_set_sio_window);
    object_class_property_set_description(oc, "cp-sio-window",
                                          "[model] E9848: CP SIO register window 0xF1005000..0xF100B000 "
                                          "(six channel blocks, stride 0x1000; INTID 0x1BC..0x1C1; "
                                          "INVENTORY C13) as plain storage, reset 0. INERT: the "
                                          "pbl_sio_* driver family is debug-command-only with no boot "
                                          "caller (E9823), so firmware never touches it in co-sim; "
                                          "per-register semantics stay [U], no protocol traffic "
                                          "fabricated; default: off");
    object_class_property_add_bool(oc, "cp-jpeg", cp_get_jpeg, cp_set_jpeg);
    object_class_property_set_description(oc, "cp-jpeg",
                                          "[model] E9470: CP hardware JPEG codec, decode path (units "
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
    object_class_property_add_bool(oc, "cp-camv-sync", cp_get_camv_sync, cp_set_camv_sync);
    object_class_property_set_description(oc, "cp-camv-sync",
                                          "[model] E9767: camera V sync: while bit 31 of MTG CAM0_1 "
                                          "0xF5410888 is set, each period (27 MHz clocks [I]) advances MTG VFC0 "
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
    object_class_property_add_bool(oc, "cp-lens-detect-open", cp_get_lens_detect_open,
                                   cp_set_lens_detect_open);
    object_class_property_set_description(oc, "cp-lens-detect-open",
                                          "[model] E9772: the lens-detect line P17.21 (Backup ids "
                                          "0xF90AA4 / 0xF90AA5, read inverted by LIF 0xA2CA9E) reads 1 "
                                          "from reset: empty mount, no lens is modelled (default: on, "
                                          "=off for a control)");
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
    object_class_property_add_bool(oc, "cp-pc-sample", cp_get_pc_sample, cp_set_pc_sample);
    object_class_property_set_description(oc, "cp-pc-sample",
                                          "[diagnostic] E9358 log only: print the PC, LR, SP and the 16 bytes at PC "
                                          "of each CPU every 0.5 s of guest time; default: off");
    object_class_property_add_str(oc, "cp-ospi-flash-image", cp_get_ospi_flash_image,
                                  cp_set_ospi_flash_image);
    object_class_property_set_description(oc, "cp-ospi-flash-image",
                                          "[param] path to the constructed NOR image "
                                          "(tools/research/a6700_nor_image.py)");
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
