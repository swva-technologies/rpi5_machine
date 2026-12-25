/*
 * The GIC-400's virtualisation: list registers, the virtual CPU interface
 * a guest uses as its GICC, and the maintenance interrupt.
 *
 * Copyright (c) 2026 A7om
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Registers from the Arm GIC Architecture Specification v2 (IHI 0048B),
 * chapter 5, at the offsets of the GIC-400 TRM (DDI 0471), table 3-1.
 */

#include <bm/exception.h>
#include <bm/gic.h>
#include <bm/io.h>
#include <bm/runtime.h>
#include <bm/test.h>
#include <bm/vm.h>

/* From the physical CPU interface */
#define GICH_OFFSET             0x2000
#define GICV_OFFSET             0x4000

#define GICH_HCR                0x000
#define GICH_VTR                0x004
#define GICH_VMCR               0x008
#define GICH_MISR               0x010
#define GICH_EISR0              0x020
#define GICH_ELSR0              0x030
#define GICH_APR                0x0f0
#define GICH_LR(n)              (0x100 + 4 * (n))

#define GICH_NUM_LRS            4

/* GICH_HCR; each condition's enable is the bit GICH_MISR reports it in */
#define HCR_EN                  BIT(0)
#define COND_EOI                BIT(0)          /* GICH_MISR only */
#define COND_U                  BIT(1)
#define COND_LRENP              BIT(2)
#define COND_NP                 BIT(3)
#define COND_GRP0_ENABLED       BIT(4)
#define COND_GRP0_DISABLED      BIT(5)
#define COND_GRP1_ENABLED       BIT(6)
#define COND_GRP1_DISABLED      BIT(7)
#define HCR_EOICOUNT(hcr)       ((hcr) >> 27)

#define LR_PHYS(intid)          ((uint32_t)(intid) << 10)
#define LR_EOI                  BIT(19)         /* without LR_HW */
#define LR_PRIO(prio)           (((uint32_t)(prio) >> 3) << 23)
#define LR_PENDING              BIT(28)
#define LR_ACTIVE               BIT(29)
#define LR_STATE                (LR_PENDING | LR_ACTIVE)
#define LR_HW                   BIT(31)

/* The virtual CPU interface as the guest sees it, and what it uses of it */
#define IPA_GICC                0x40000000ull
#define GICC_CTLR               0x00
#define GICC_PMR                0x04
#define GICC_IAR                0x0c
#define GICC_EOIR               0x10
#define GICC_CTLR_ENABLE0       BIT(0)
#define GICC_CTLR_ENABLE1       BIT(1)
#define GICC_CTLR_EOIMODE       BIT(9)          /* EL2's own interface */

#define GICD_ISACTIVER          0x300
#define PPI_MAINTENANCE         GIC_PPI(9)
#define PPI_VIRT                GIC_PPI(11)

#define VINTID                  40
#define VINTID_OTHER            41
#define ISR_I                   BIT(7)

static struct stage2 s2;
static struct vm vm;

static uint32_t gich_read(unsigned reg)
{
    return mmio_read32(bm_plat.gicc + GICH_OFFSET + reg);
}

static void gich_write(unsigned reg, uint32_t val)
{
    mmio_write32(bm_plat.gicc + GICH_OFFSET + reg, val);
}

/* No virtual interrupt, and the virtual interface as the guest wants it */
static void vgic_reset(uint32_t hcr)
{
    for (unsigned n = 0; n < GICH_NUM_LRS; n++) {
        gich_write(GICH_LR(n), 0);
    }
    gich_write(GICH_APR, 0);
    gich_write(GICH_HCR, hcr);
    mmio_write32(bm_plat.gicc + GICV_OFFSET + GICC_CTLR, GICC_CTLR_ENABLE0);
    mmio_write32(bm_plat.gicc + GICV_OFFSET + GICC_PMR, 0xff);
}

static void vgic_off(void)
{
    vgic_reset(0);
    mmio_write32(bm_plat.gicc + GICV_OFFSET + GICC_CTLR, 0);
}

static void guest_init(void)
{
    stage2_init(&s2, 1);
    stage2_map(&s2, IPA_GICC, bm_plat.gicc + GICV_OFFSET,
               STAGE2_READ | STAGE2_WRITE);
    vgic_reset(HCR_EN);
}

/* Run @fn(@arg) in the guest; its result, or ~0 if it did not return */
static uint64_t guest(vm_payload_t fn, uint64_t arg)
{
    vm_init(&vm, &s2, fn, arg);
    vm_run(&vm);
    return vm_returned(&vm) ? vm.x[0] : ~0ull;
}

static uint64_t guest_ack(uint64_t arg)
{
    (void)arg;
    return mmio_read32(IPA_GICC + GICC_IAR);
}

static uint64_t guest_eoi(uint64_t iar)
{
    mmio_write32(IPA_GICC + GICC_EOIR, iar);
    return 0;
}

static uint64_t guest_set_pmr(uint64_t pmr)
{
    mmio_write32(IPA_GICC + GICC_PMR, pmr);
    return 0;
}

static uint64_t guest_set_ctlr(uint64_t ctlr)
{
    mmio_write32(IPA_GICC + GICC_CTLR, ctlr);
    return 0;
}

/* What is pending for the guest behind its PSTATE masks */
static uint64_t guest_isr(uint64_t arg)
{
    (void)arg;
    isb();
    return read_sysreg(isr_el1);
}

static uint64_t guest_unmask_irq(uint64_t arg)
{
    __asm__ volatile("msr daifclr, #2; isb");
    return arg;
}

#define NEED_EL2() do {                                                 \
    if (current_el() != 2) {                                            \
        SKIP("runs at EL2 only");                                       \
    }                                                                   \
} while (0)

/*
 * A list register's interrupt reaches the guest's own IRQ vector, is
 * acknowledged and completed through the virtual interface, and its state
 * follows: pending, active, gone.
 */
TEST(vgic_inject, "vgic/inject")
{
    NEED_EL2();
    ASSERT_EQ((gich_read(GICH_VTR) & 0x3f) + 1, GICH_NUM_LRS);
    guest_init();
    ASSERT_EQ(gich_read(GICH_ELSR0), BIT(GICH_NUM_LRS) - 1);
    ASSERT_EQ(guest(guest_isr, 0), 0);
    ASSERT_EQ(guest(guest_unmask_irq, 5), 5);

    gich_write(GICH_LR(0), LR_PENDING | LR_PRIO(0xa0) | VINTID);
    ASSERT_EQ(gich_read(GICH_ELSR0), (BIT(GICH_NUM_LRS) - 1) & ~BIT(0));
    ASSERT_EQ(guest(guest_isr, 0), ISR_I);
    guest(guest_unmask_irq, 0);
    ASSERT(vm_took(&vm, EXC_IRQ));

    /* Not while the interface is off: the interrupt stays pending */
    gich_write(GICH_HCR, 0);
    ASSERT_EQ(guest(guest_isr, 0), 0);
    gich_write(GICH_HCR, HCR_EN);

    ASSERT_EQ(guest(guest_ack, 0), VINTID);
    ASSERT_EQ(gich_read(GICH_LR(0)) & LR_STATE, LR_ACTIVE);
    ASSERT_EQ(guest(guest_isr, 0), 0);
    ASSERT_EQ(guest(guest_ack, 0), GIC_SPURIOUS);
    ASSERT_EQ(guest(guest_eoi, VINTID), 0);
    ASSERT_EQ(gich_read(GICH_LR(0)) & LR_STATE, 0);
    ASSERT_EQ(gich_read(GICH_ELSR0), BIT(GICH_NUM_LRS) - 1);
    ASSERT_EQ(guest(guest_ack, 0), GIC_SPURIOUS);
    vgic_off();
}

/* The most urgent first; the guest's priority mask and running priority */
TEST(vgic_priority, "vgic/priority")
{
    NEED_EL2();
    guest_init();
    gich_write(GICH_LR(1), LR_PENDING | LR_PRIO(0xa0) | VINTID);
    ASSERT_EQ(guest(guest_set_pmr, 0xa0), 0);
    ASSERT_EQ(guest(guest_isr, 0), 0);
    ASSERT_EQ(guest(guest_ack, 0), GIC_SPURIOUS);
    ASSERT_EQ(guest(guest_set_pmr, 0xa8), 0);
    ASSERT_EQ(guest(guest_isr, 0), ISR_I);
    ASSERT_EQ(guest(guest_ack, 0), VINTID);

    /* It is preempted by a more urgent one, not by an equal one */
    gich_write(GICH_LR(2), LR_PENDING | LR_PRIO(0xa0) | (VINTID + 2));
    ASSERT_EQ(guest(guest_isr, 0), 0);
    gich_write(GICH_LR(3), LR_PENDING | LR_PRIO(0x40) | VINTID_OTHER);
    ASSERT_EQ(guest(guest_isr, 0), ISR_I);
    ASSERT_EQ(guest(guest_ack, 0), VINTID_OTHER);
    ASSERT_EQ(guest(guest_eoi, VINTID_OTHER), 0);
    ASSERT_EQ(guest(guest_isr, 0), 0);
    ASSERT_EQ(guest(guest_eoi, VINTID), 0);
    ASSERT_EQ(guest(guest_ack, 0), VINTID + 2);
    ASSERT_EQ(guest(guest_eoi, VINTID + 2), 0);
    ASSERT_EQ(gich_read(GICH_ELSR0), BIT(GICH_NUM_LRS) - 1);
    vgic_off();
}

/* What raises each condition from a state that does not */
static void raise_eoi(void)
{
    guest(guest_ack, 0);
    guest(guest_eoi, VINTID);
}

static void raise_empty(void)
{
    gich_write(GICH_LR(1), 0);
}

static void raise_not_present(void)
{
    guest(guest_ack, 0);
    /* EL2 takes the entry away before the guest completes it */
    gich_write(GICH_LR(0), 0);
    guest(guest_eoi, VINTID);
}

static void raise_none_pending(void)
{
    guest(guest_ack, 0);
}

static void raise_enable0(void)
{
    guest(guest_set_ctlr, GICC_CTLR_ENABLE0);
}

static void raise_enable1(void)
{
    guest(guest_set_ctlr, GICC_CTLR_ENABLE1);
}

static void raise_disable(void)
{
    guest(guest_set_ctlr, 0);
}

static const struct condition {
    const char *name;
    uint32_t misr;
    uint32_t ctlr;              /* the guest's GICC_CTLR before */
    uint32_t lr0, lr1;
    void (*raise)(void);
} conditions[] = {
    { "end of interrupt", COND_EOI, GICC_CTLR_ENABLE0,
      LR_PENDING | LR_EOI | VINTID, 0, raise_eoi },
    { "at most one entry", COND_U, GICC_CTLR_ENABLE0,
      LR_PENDING | VINTID, LR_PENDING | VINTID_OTHER, raise_empty },
    { "entry not present", COND_LRENP, GICC_CTLR_ENABLE0,
      LR_PENDING | VINTID, 0, raise_not_present },
    { "none pending", COND_NP, GICC_CTLR_ENABLE0,
      LR_PENDING | VINTID, 0, raise_none_pending },
    { "group 0 enabled", COND_GRP0_ENABLED, 0, 0, 0, raise_enable0 },
    { "group 0 disabled", COND_GRP0_DISABLED, GICC_CTLR_ENABLE0, 0, 0,
      raise_disable },
    { "group 1 enabled", COND_GRP1_ENABLED, 0, 0, 0, raise_enable1 },
    { "group 1 disabled", COND_GRP1_DISABLED, GICC_CTLR_ENABLE1, 0, 0,
      raise_disable },
};

/*
 * Each condition raises the maintenance interrupt, at EL2 and under its
 * own name, once it holds, not before, and only if it is enabled.
 */
TEST(vgic_maintenance, "vgic/maintenance")
{
    NEED_EL2();
    gic_enable(PPI_MAINTENANCE);
    for (unsigned i = 0; i < ARRAY_SIZE(conditions); i++) {
        const struct condition *c = &conditions[i];

        for (unsigned enabled = 0; enabled < 2; enabled++) {
            bool expected = enabled;
            uint32_t lr0 = c->lr0;

            /* An end of interrupt is asked for in the entry */
            if (c->misr == COND_EOI && !enabled) {
                lr0 &= ~LR_EOI;
            }
            guest_init();
            mmio_write32(bm_plat.gicc + GICV_OFFSET + GICC_CTLR, c->ctlr);
            gich_write(GICH_LR(0), lr0);
            gich_write(GICH_LR(1), c->lr1);
            gich_write(GICH_HCR, HCR_EN |
                       (enabled && c->misr != COND_EOI ? c->misr : 0));
            ASSERT_MSG(gich_read(GICH_MISR) == 0, "%s: MISR 0x%x before",
                       c->name, gich_read(GICH_MISR));
            ASSERT_MSG(!gic_is_pending(PPI_MAINTENANCE), "%s: early",
                       c->name);

            c->raise();
            ASSERT_MSG(gich_read(GICH_MISR) == (expected ? c->misr : 0),
                       "%s: MISR 0x%x", c->name, gich_read(GICH_MISR));
            if (expected) {
                uint32_t iar = gic_ack();

                ASSERT_MSG((iar & 0x3ff) == PPI_MAINTENANCE,
                           "%s: IAR 0x%x", c->name, iar);
                if (c->misr == COND_EOI) {
                    ASSERT_EQ(gich_read(GICH_EISR0), BIT(0));
                }
                if (c->misr == COND_LRENP) {
                    ASSERT_EQ(HCR_EOICOUNT(gich_read(GICH_HCR)), 1);
                }
                vgic_off();
                gic_eoi(iar);
            }
            ASSERT_MSG((gic_ack() & 0x3ff) == GIC_SPURIOUS, "%s: again",
                       c->name);
        }
    }
    vgic_off();
    gic_disable(PPI_MAINTENANCE);
}

static bool physically_active(unsigned intid)
{
    return mmio_read32(bm_plat.gicd + GICD_ISACTIVER + 4 * (intid / 32)) &
           BIT(intid % 32);
}

static uint64_t guest_finish_timer(uint64_t iar)
{
    write_sysreg(cntv_ctl_el0, 0);
    isb();
    return guest_eoi(iar);
}

/*
 * The guest's virtual timer, handed over: EL2 only drops the priority of
 * the physical interrupt, and the guest's completing the virtual one is
 * what deactivates it. An entry that is not linked leaves it active.
 */
TEST(vgic_hardware_linked, "vgic/hardware-linked")
{
    NEED_EL2();

    uint32_t ctlr = mmio_read32(bm_plat.gicc + GICC_CTLR);

    for (unsigned linked = 0; linked < 2; linked++) {
        guest_init();
        mmio_write32(bm_plat.gicc + GICC_CTLR, ctlr | GICC_CTLR_EOIMODE);
        gic_enable(PPI_VIRT);
        write_sysreg(cntv_cval_el0, 0);
        write_sysreg(cntv_ctl_el0, 1);
        isb();

        /* It ends the guest's run, and EL2 takes it */
        guest(guest_isr, 0);

        enum exc_kind kind = vm.kind;
        uint32_t iar = gic_ack();

        gic_eoi(iar);

        bool handed_over = physically_active(PPI_VIRT);

        gich_write(GICH_LR(0), LR_PENDING | LR_PRIO(0xa0) | PPI_VIRT |
                   (linked ? LR_HW | LR_PHYS(PPI_VIRT) : 0));

        uint64_t viar = guest(guest_ack, 0);
        bool still = physically_active(PPI_VIRT);
        uint64_t done = guest(guest_finish_timer, viar);
        bool after = physically_active(PPI_VIRT);
        uint32_t lr = gich_read(GICH_LR(0));

        write_sysreg(cntv_ctl_el0, 0);
        gic_disable(PPI_VIRT);
        mmio_write32(bm_plat.gicd + 0x380, BIT(PPI_VIRT));  /* ICACTIVER0 */
        gic_clear_pending(PPI_VIRT);
        mmio_write32(bm_plat.gicc + GICC_CTLR, ctlr);
        vgic_off();
        ASSERT_EQ(kind, EXC_IRQ);
        ASSERT_EQ(iar & 0x3ff, PPI_VIRT);
        ASSERT(handed_over);
        ASSERT_EQ(viar, PPI_VIRT);
        ASSERT(still);
        ASSERT_EQ(done, 0);
        ASSERT_EQ(lr & LR_STATE, 0);
        ASSERT_EQ(after, !linked);
    }
}
