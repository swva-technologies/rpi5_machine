/*
 * Arm generic timer tests.
 *
 * Copyright (c) 2026 A7om
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include <bm/exception.h>
#include <bm/gic.h>
#include <bm/test.h>
#include <bm/timer.h>
#include <bm/vm.h>

/* GIC-400 PPIs of the Cortex-A76 timers (bcm2712.dtsi "timer" node) */
#define PPI_SEC_PHYS            GIC_PPI(13)
#define PPI_NS_PHYS             GIC_PPI(14)
#define PPI_HYP_PHYS            GIC_PPI(10)
#define PPI_VIRT                GIC_PPI(11)

#define CNT_CTL_ENABLE          BIT(0)
#define CNT_CTL_IMASK           BIT(1)
#define CNT_CTL_ISTATUS         BIT(2)

/* The 54 MHz crystal (Raspberry Pi processor documentation, BCM2712) */
TEST(timer_frequency, "timer/frequency")
{
    ASSERT_EQ(counter_freq(), 54000000);
}

enum which_timer { TIMER_EL1_PHYS, TIMER_EL2_PHYS, TIMER_SEC_PHYS };

static void timer_write_ctl(enum which_timer t, uint64_t v)
{
    switch (t) {
    case TIMER_EL1_PHYS:
        write_sysreg(cntp_ctl_el0, v);
        break;
    case TIMER_EL2_PHYS:
        write_sysreg(cnthp_ctl_el2, v);
        break;
    case TIMER_SEC_PHYS:
        write_sysreg(cntps_ctl_el1, v);
        break;
    }
    isb();
}

static void timer_write_cval(enum which_timer t, uint64_t v)
{
    switch (t) {
    case TIMER_EL1_PHYS:
        write_sysreg(cntp_cval_el0, v);
        break;
    case TIMER_EL2_PHYS:
        write_sysreg(cnthp_cval_el2, v);
        break;
    case TIMER_SEC_PHYS:
        write_sysreg(cntps_cval_el1, v);
        break;
    }
}

static volatile unsigned timer_fired;
static volatile uint64_t timer_fired_at;

static void timer_handler(unsigned intid, void *arg)
{
    enum which_timer t = (enum which_timer)(uintptr_t)arg;

    (void)intid;
    timer_fired_at = counter_now();
    timer_fired++;
    timer_write_ctl(t, CNT_CTL_IMASK);      /* level-sensitive: silence it */
}

/* Fire @t 200 us from now and check it arrives, on time, exactly once */
static void check_timer_irq(enum which_timer t, unsigned intid)
{
    uint64_t cval = counter_now() + us_to_ticks(200);

    timer_fired = 0;
    irq_register(intid, timer_handler, (void *)(uintptr_t)t);
    gic_enable(intid);
    timer_write_cval(t, cval);
    timer_write_ctl(t, CNT_CTL_ENABLE);
    irq_unmask();

    bool fired = wait_until(timer_fired, 100000);

    irq_mask();
    timer_write_ctl(t, 0);
    gic_disable(intid);
    irq_unregister(intid);
    ASSERT(fired);
    ASSERT_GE(timer_fired_at, cval);
    ASSERT_EQ(timer_fired, 1);
}

TEST(timer_phys, "timer/el1-physical")
{
    check_timer_irq(TIMER_EL1_PHYS, PPI_NS_PHYS);
}

TEST(timer_hyp, "timer/el2-physical")
{
    if (current_el() != 2) {
        SKIP("runs at EL2 only");
    }
    check_timer_irq(TIMER_EL2_PHYS, PPI_HYP_PHYS);
}

TEST(timer_secure, "timer/secure-physical")
{
    if (current_el() != 3) {
        SKIP("runs at EL3 only");
    }
    check_timer_irq(TIMER_SEC_PHYS, PPI_SEC_PHYS);
}

/*
 * The timers of a guest: code at EL1 whose EL2 offsets the virtual count
 * and keeps the physical timer to itself.
 */
#define CNTHCTL_EL1PCTEN        BIT(0)          /* EL1 reads CNTPCT_EL0 */
#define CNTHCTL_EL1PCEN         BIT(1)          /* and uses CNTP_*_EL0 */

static struct stage2 s2;
static struct vm vm;

static uint64_t read_virtual_count(uint64_t arg)
{
    (void)arg;
    isb();
    return read_sysreg(cntvct_el0);
}

/* The guest's count is the physical one less CNTVOFF_EL2, wrapping */
TEST(timer_guest_offset, "timer/guest-offset")
{
    static const uint64_t offsets[] = { 0, 1000000000, -1000000000ull };

    if (current_el() != 2) {
        SKIP("runs at EL2 only");
    }
    stage2_init(&s2, 1);
    for (unsigned i = 0; i < ARRAY_SIZE(offsets); i++) {
        uint64_t before = counter_now();

        write_sysreg(cntvoff_el2, offsets[i]);
        vm_init(&vm, &s2, read_virtual_count, 0);
        vm_run(&vm);
        write_sysreg(cntvoff_el2, 0);

        uint64_t after = counter_now();

        ASSERT(vm_returned(&vm));
        ASSERT_LE(vm.x[0] + offsets[i] - before, after - before);
    }
}

static uint64_t arm_virtual_timer(uint64_t ticks)
{
    uint64_t deadline;

    isb();
    deadline = read_sysreg(cntvct_el0) + ticks;
    write_sysreg(cntv_cval_el0, deadline);
    write_sysreg(cntv_ctl_el0, CNT_CTL_ENABLE);
    isb();
    __asm__ volatile("mov x19, %0; 1: b 1b" : : "r"(deadline) : "x19");
    return 0;
}

/* The guest's virtual timer interrupts EL2, at its deadline and no sooner */
TEST(timer_guest_virtual, "timer/guest-virtual")
{
    if (current_el() != 2) {
        SKIP("runs at EL2 only");
    }

    uint64_t offset = counter_now() + 1000000000;

    write_sysreg(cntvoff_el2, offset);
    stage2_init(&s2, 1);
    vm_init(&vm, &s2, arm_virtual_timer, us_to_ticks(10000));
    gic_enable(PPI_VIRT);
    /* A timer that never fires must fail the test, not hang it */
    gic_enable(PPI_HYP_PHYS);
    timer_write_cval(TIMER_EL2_PHYS, timeout_us(100000));
    timer_write_ctl(TIMER_EL2_PHYS, CNT_CTL_ENABLE);
    vm_run(&vm);

    uint64_t now = counter_now() - offset;
    uint32_t iar = gic_ack();
    uint64_t ctl = read_sysreg(cntv_ctl_el0);

    write_sysreg(cntv_ctl_el0, 0);
    write_sysreg(cntvoff_el2, 0);
    timer_write_ctl(TIMER_EL2_PHYS, 0);
    gic_disable(PPI_HYP_PHYS);
    gic_disable(PPI_VIRT);
    gic_eoi(iar);
    ASSERT_EQ(vm.kind, EXC_IRQ);
    ASSERT_EQ(iar & 0x3ff, PPI_VIRT);
    ASSERT_EQ(ctl, CNT_CTL_ENABLE | CNT_CTL_ISTATUS);
    ASSERT_MSG((int64_t)(now - vm.x[19]) >= 0, "%lu ticks early",
               vm.x[19] - now);
}

/* ESR_EL2.ISS of a trapped system register access, less its Rt */
#define SYSREG_ISS(op0, op1, crn, crm, op2, read)                       \
    ((op0) << 20 | (op2) << 17 | (op1) << 14 | (crn) << 10 |            \
     (crm) << 1 | (read))
#define SYSREG_RT(esr)          (((esr) >> 5) & 0x1f)

#define READS(name, reg)                                                \
    static uint64_t name(uint64_t arg)                                  \
    {                                                                   \
        uint64_t val;                                                   \
                                                                        \
        (void)arg;                                                      \
        __asm__ volatile("mrs x7, " #reg "; mov %0, x7"                 \
                         : "=r"(val) : : "x7");                         \
        return val;                                                     \
    }

#define WRITES(name, reg)                                               \
    static uint64_t name(uint64_t arg)                                  \
    {                                                                   \
        __asm__ volatile("mov x7, %0; msr " #reg ", x7"                 \
                         : : "r"(arg) : "x7");                          \
        return 0;                                                       \
    }

READS(read_cntpct, cntpct_el0)
READS(read_cntp_tval, cntp_tval_el0)
READS(read_cntp_ctl, cntp_ctl_el0)
READS(read_cntp_cval, cntp_cval_el0)
WRITES(write_cntp_tval, cntp_tval_el0)
WRITES(write_cntp_ctl, cntp_ctl_el0)
WRITES(write_cntp_cval, cntp_cval_el0)
READS(read_cntvct, cntvct_el0)
READS(read_cntv_ctl, cntv_ctl_el0)

static const struct timer_access {
    const char *name;
    vm_payload_t fn;
    uint32_t enable;            /* the CNTHCTL_EL2 bit that lets it be */
    uint32_t iss;
} timer_accesses[] = {
    { "read CNTPCT", read_cntpct, CNTHCTL_EL1PCTEN,
      SYSREG_ISS(3, 3, 14, 0, 1, 1) },
    { "read CNTP_TVAL", read_cntp_tval, CNTHCTL_EL1PCEN,
      SYSREG_ISS(3, 3, 14, 2, 0, 1) },
    { "read CNTP_CTL", read_cntp_ctl, CNTHCTL_EL1PCEN,
      SYSREG_ISS(3, 3, 14, 2, 1, 1) },
    { "read CNTP_CVAL", read_cntp_cval, CNTHCTL_EL1PCEN,
      SYSREG_ISS(3, 3, 14, 2, 2, 1) },
    { "write CNTP_TVAL", write_cntp_tval, CNTHCTL_EL1PCEN,
      SYSREG_ISS(3, 3, 14, 2, 0, 0) },
    { "write CNTP_CTL", write_cntp_ctl, CNTHCTL_EL1PCEN,
      SYSREG_ISS(3, 3, 14, 2, 1, 0) },
    { "write CNTP_CVAL", write_cntp_cval, CNTHCTL_EL1PCEN,
      SYSREG_ISS(3, 3, 14, 2, 2, 0) },
    { "read CNTVCT", read_cntvct, 0, 0 },
    { "read CNTV_CTL", read_cntv_ctl, 0, 0 },
};

/*
 * Each of the two controls traps what it names and nothing else, and the
 * trap says which register, which way and through which general register.
 */
TEST(timer_guest_traps, "timer/guest-traps")
{
    if (current_el() != 2) {
        SKIP("runs at EL2 only");
    }

    uint64_t cnthctl = read_sysreg(cnthctl_el2);

    stage2_init(&s2, 1);
    for (uint32_t enabled = 0; enabled < 4; enabled++) {
        for (unsigned i = 0; i < ARRAY_SIZE(timer_accesses); i++) {
            const struct timer_access *a = &timer_accesses[i];
            bool traps = a->enable && !(enabled & a->enable);

            vm_init(&vm, &s2, a->fn, 0);
            write_sysreg(cnthctl_el2, enabled);
            vm_run(&vm);
            write_sysreg(cnthctl_el2, cnthctl);
            write_sysreg(cntp_ctl_el0, 0);
            isb();
            if (!traps) {
                ASSERT_MSG(vm_returned(&vm), "%s with CNTHCTL 0x%x: ESR 0x%lx",
                           a->name, enabled, vm.esr);
                continue;
            }
            ASSERT_MSG(vm.kind == EXC_SYNC &&
                       ESR_EC(vm.esr) == ESR_EC_SYSREG,
                       "%s with CNTHCTL 0x%x: ESR 0x%lx", a->name, enabled,
                       vm.esr);
            ASSERT_EQ(SYSREG_RT(vm.esr), 7);
            ASSERT_MSG((vm.esr & 0x1fffc1f) == a->iss, "%s: ESR 0x%lx",
                       a->name, vm.esr);
        }
    }
}
