/*
 * The Virtualization Host Extensions: an operating system at EL2 with its
 * programs at EL0 (HCR_EL2.E2H and TGE).
 *
 * Copyright (c) 2026 A7om
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * From the Arm Architecture Reference Manual (DDI 0487), D8.10.
 */

#include <bm/exception.h>
#include <bm/gic.h>
#include <bm/io.h>
#include <bm/test.h>
#include <bm/timer.h>
#include <bm/vm.h>

#define PPI_HYP_PHYS            GIC_PPI(10)     /* INTID 26 */
#define CNT_CTL_ENABLE          BIT(0)

static struct stage2 s2;
static struct vm vm;

#define NEED_EL2() do {                                                 \
    if (current_el() != 2) {                                            \
        SKIP("runs at EL2 only");                                       \
    }                                                                   \
} while (0)

static void host_on(void)
{
    write_sysreg(hcr_el2, HCR_RW | HCR_AMO | HCR_IMO | HCR_FMO | HCR_E2H |
                          HCR_TGE);
    isb();
}

static void host_off(void)
{
    write_sysreg(hcr_el2, HCR_RW | HCR_AMO | HCR_IMO | HCR_FMO);
    isb();
}

/*
 * The EL2&0 translation: the image to itself for EL2 alone; again at
 * ALIAS, read-only for EL0 as well; the interrupt controller for EL2.
 */
#define ALIAS                   0x40000000ull
#define UNMAPPED                0x80000000ull
#define DEVICES                 0x1040000000ull
#define IMAGE_BLOCKS            4               /* of 2 MiB */

#define PTE_BLOCK               1ull
#define PTE_TABLE               3ull
#define PTE_DEVICE              (1ull << 2)     /* MAIR attribute 1 */
#define PTE_EL0                 (1ull << 6)
#define PTE_RO                  (1ull << 7)
#define PTE_AF                  (1ull << 10)
#define PTE_XN                  (3ull << 53)
#define MAIR_NC_THEN_DEVICE     0x0044ull
#define TCR_T0SZ_39             (64 - 39)
#define TCR_EPD1                BIT64(23)
#define TCR_IPS_40              (2ull << 32)
#define SCTLR_M                 BIT64(0)

static uint64_t tables[3][512] __attribute__((aligned(PAGE_SIZE)));

static void translation_on(void)
{
    tables[0][0] = (uintptr_t)tables[1] | PTE_TABLE;
    tables[0][ALIAS >> 30] = (uintptr_t)tables[2] | PTE_TABLE;
    tables[0][DEVICES >> 30] = DEVICES | PTE_AF | PTE_XN | PTE_DEVICE |
                               PTE_BLOCK;
    for (uint64_t i = 0; i < IMAGE_BLOCKS; i++) {
        tables[1][i] = i << 21 | PTE_AF | PTE_BLOCK;
        tables[2][i] = i << 21 | PTE_AF | PTE_RO | PTE_EL0 | PTE_BLOCK;
    }
    /* By EL1's names, as an operating system written for EL1 would */
    write_sysreg(mair_el1, MAIR_NC_THEN_DEVICE);
    write_sysreg(tcr_el1, TCR_IPS_40 | TCR_EPD1 | TCR_T0SZ_39);
    write_sysreg(ttbr0_el1, (uintptr_t)tables[0]);
    __asm__ volatile("isb; dsb sy; tlbi vmalle1; dsb sy" ::: "memory");
    write_sysreg(sctlr_el1, read_sysreg(sctlr_el1) | SCTLR_M);
    isb();
}

static void translation_off(void)
{
    write_sysreg(sctlr_el1, read_sysreg(sctlr_el1) & ~SCTLR_M);
    __asm__ volatile("isb; tlbi vmalle1; dsb sy; isb" ::: "memory");
}

/* Programs for EL0; SVC gives EL2 what they have in x0 */
static __attribute__((naked)) uint64_t el0_load(uint64_t addr)
{
    __asm__("ldr x0, [x0]; svc #7; b .");
}

static __attribute__((naked)) uint64_t el0_store(uint64_t addr)
{
    __asm__("str x0, [x0]; svc #7; b .");
}

static __attribute__((naked)) uint64_t el0_loop(uint64_t arg)
{
    __asm__("b .");
}

static void el0_init(vm_payload_t fn, uint64_t arg)
{
    vm_init(&vm, &s2, fn, arg);
    vm.pstate = 0;                      /* EL0, nothing masked */
    vm.hcr = HCR_RW | HCR_AMO | HCR_IMO | HCR_FMO | HCR_E2H | HCR_TGE;
    vm.cptr = CPTR_NONE_E2H;
}

/* The program at ALIAS, under the EL2&0 translation */
static void el0_run(vm_payload_t fn, uint64_t arg)
{
    el0_init(fn, arg);
    vm.pc += ALIAS;
    host_on();
    translation_on();
    vm_run(&vm);
    translation_off();
    host_off();
}

static const uint64_t secret = 0x1122334455667788ull;

#define DFSC(esr)               ((esr) & 0x3f)
#define DFSC_TRANSLATION_L1     0x05
#define DFSC_PERMISSION_L2      0x0e
#define ISS_WNR                 BIT(6)

/*
 * EL0 runs under EL2's own tables, reaches what they give EL0 and nothing
 * else, and its system calls and faults are taken to EL2.
 */
TEST(vhe_el0, "vhe/el0")
{
    NEED_EL2();
    stage2_init(&s2, 1);

    el0_run(el0_load, (uintptr_t)&secret + ALIAS);
    ASSERT_EQ(vm.kind, EXC_SYNC);
    ASSERT_EQ(ESR_EC(vm.esr), ESR_EC_SVC64);
    ASSERT_EQ(vm.esr & 0xffff, 7);
    ASSERT_EQ(vm.x[0], secret);
    ASSERT_EQ(vm.pstate & 0xf, 0);

    el0_run(el0_load, (uintptr_t)&secret);
    ASSERT_EQ(ESR_EC(vm.esr), ESR_EC_DABT_LOWER);
    ASSERT_EQ(DFSC(vm.esr), DFSC_PERMISSION_L2);
    ASSERT_EQ(vm.far, (uintptr_t)&secret);

    el0_run(el0_store, (uintptr_t)&secret + ALIAS);
    ASSERT_EQ(ESR_EC(vm.esr), ESR_EC_DABT_LOWER);
    ASSERT_EQ(DFSC(vm.esr), DFSC_PERMISSION_L2);
    ASSERT(vm.esr & ISS_WNR);

    el0_run(el0_load, UNMAPPED);
    ASSERT_EQ(ESR_EC(vm.esr), ESR_EC_DABT_LOWER);
    ASSERT_EQ(DFSC(vm.esr), DFSC_TRANSLATION_L1);
    ASSERT_EQ(vm.far, UNMAPPED);
}

/*
 * EL1's name for a register means EL2's while E2H is set, and the _EL12
 * name means EL1's: flip a bit through each, and see the other's stand.
 */
#define CHECK_REDIRECTED(el1, el2, el12, bit) do {                      \
    uint64_t _2 = read_sysreg(el2), _1 = read_sysreg(el12);             \
    uint64_t _r2, _r1, _s2, _s1;                                        \
                                                                        \
    write_sysreg(el1, _2 ^ BIT64(bit));                                 \
    isb();                                                              \
    _r2 = read_sysreg(el2);                                             \
    _r1 = read_sysreg(el12);                                            \
    write_sysreg(el2, _2);                                              \
    write_sysreg(el12, _1 ^ BIT64(bit));                                \
    isb();                                                              \
    _s2 = read_sysreg(el1);                                             \
    _s1 = read_sysreg(el12);                                            \
    write_sysreg(el12, _1);                                             \
    isb();                                                              \
    if (!wrong && (_r2 != (_2 ^ BIT64(bit)) || _r1 != _1 ||             \
                   _s2 != _2 || _s1 != (_1 ^ BIT64(bit)))) {            \
        wrong = #el1;                                                   \
    }                                                                   \
} while (0)

TEST(vhe_redirect, "vhe/redirect")
{
    const char *wrong = NULL;

    NEED_EL2();

    uint64_t cptr = read_sysreg(cptr_el2);

    host_on();
    CHECK_REDIRECTED(sctlr_el1, sctlr_el2, sctlr_el12, 3);
    CHECK_REDIRECTED(cpacr_el1, cptr_el2, cpacr_el12, 20);
    CHECK_REDIRECTED(ttbr0_el1, ttbr0_el2, ttbr0_el12, 20);
    CHECK_REDIRECTED(ttbr1_el1, ttbr1_el2, ttbr1_el12, 20);
    CHECK_REDIRECTED(tcr_el1, tcr_el2, tcr_el12, 0);
    CHECK_REDIRECTED(spsr_el1, spsr_el2, spsr_el12, 28);
    CHECK_REDIRECTED(elr_el1, elr_el2, elr_el12, 2);
    CHECK_REDIRECTED(esr_el1, esr_el2, esr_el12, 0);
    CHECK_REDIRECTED(far_el1, far_el2, far_el12, 5);
    CHECK_REDIRECTED(mair_el1, mair_el2, mair_el12, 2);
    CHECK_REDIRECTED(vbar_el1, vbar_el2, vbar_el12, 20);
    CHECK_REDIRECTED(contextidr_el1, contextidr_el2, contextidr_el12, 0);
    CHECK_REDIRECTED(cntkctl_el1, cnthctl_el2, cntkctl_el12, 8);
    host_off();
    write_sysreg(cptr_el2, cptr);
    isb();
    ASSERT_MSG(!wrong, "%s", wrong);
}

/*
 * The timer that EL1's names program is EL2's: it interrupts a program at
 * EL0 as INTID 26, and EL1's own timer, by its _EL02 names, stays off.
 */
TEST(vhe_timer, "vhe/timer")
{
    NEED_EL2();
    stage2_init(&s2, 1);
    el0_init(el0_loop, 0);
    gic_enable(PPI_HYP_PHYS);
    write_sysreg(cntvoff_el2, 1000000000);
    host_on();

    uint64_t deadline = timeout_us(10000);

    write_sysreg(cntp_cval_el0, deadline);
    write_sysreg(cntp_ctl_el0, CNT_CTL_ENABLE);
    isb();

    uint64_t cval_el2 = read_sysreg(cnthp_cval_el2);
    uint64_t ctl_el1 = read_sysreg(cntp_ctl_el02);

    vm_run(&vm);

    uint64_t now = counter_now();
    uint64_t virt = read_sysreg(cntvct_el0);
    uint64_t later = counter_now();
    uint32_t iar = gic_ack();

    write_sysreg(cntp_ctl_el0, 0);
    host_off();
    write_sysreg(cntvoff_el2, 0);
    gic_disable(PPI_HYP_PHYS);
    gic_eoi(iar);
    ASSERT_EQ(cval_el2, deadline);
    ASSERT_EQ(ctl_el1 & CNT_CTL_ENABLE, 0);
    ASSERT_EQ(vm.kind, EXC_IRQ);
    ASSERT_EQ(iar & 0x3ff, PPI_HYP_PHYS);
    ASSERT_GE(now, deadline);
    /* CNTVOFF_EL2 does not apply to the host's virtual count */
    ASSERT_GE(virt, now);
    ASSERT_LE(virt, later);
}
