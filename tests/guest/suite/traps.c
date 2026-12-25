/*
 * The trap controls a hypervisor fixes for its guests: each bit alone
 * traps what it should, and without it the same instruction runs.
 *
 * Copyright (c) 2026 A7om
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Bits and syndromes from the Arm Architecture Reference Manual (DDI
 * 0487), D24.2: HCR_EL2, MDCR_EL2, CPTR_EL2 and ESR_EL2.
 */

#include <bm/exception.h>
#include <bm/gic.h>
#include <bm/io.h>
#include <bm/psci.h>
#include <bm/test.h>
#include <bm/timer.h>
#include <bm/vm.h>

#define HCR_SWIO                (1ull << 1)
#define HCR_VF                  (1ull << 6)
#define HCR_VI                  (1ull << 7)
#define HCR_VSE                 (1ull << 8)
#define HCR_FB                  (1ull << 9)
#define HCR_BSU_INNER           (1ull << 10)
#define HCR_TWI                 (1ull << 13)
#define HCR_TID3                (1ull << 18)
#define HCR_TSC                 (1ull << 19)
#define HCR_TIDCP               (1ull << 20)
#define HCR_TACR                (1ull << 21)
#define HCR_TSW                 (1ull << 22)
#define HCR_TLOR                (1ull << 35)

#define MDCR_HPMN               0x1full
#define MDCR_TPMCR              (1ull << 5)
#define MDCR_TPM                (1ull << 6)
#define MDCR_TDE                (1ull << 8)
#define MDCR_TDA                (1ull << 9)
#define MDCR_TDOSA              (1ull << 10)
#define MDCR_TDRA               (1ull << 11)

#define CPTR_TFP                (1ull << 10)    /* without HCR_EL2.E2H */
#define CPTR_FPEN_E2H           (3ull << 20)    /* with it: 0 traps */
#define CPACR_FPEN              (3ull << 20)

#define PPI_HYP_PHYS            GIC_PPI(10)

/* ISS of a conditional instruction executed in AArch64: CV, always */
#define ISS_ALWAYS              0x1e00000u

static struct stage2 s2;
static struct vm vm;

VM_READS(read_id_aa64pfr0, id_aa64pfr0_el1)
VM_READS(read_actlr, actlr_el1)
VM_READS(read_lorid, s3_0_c10_c4_7)
VM_READS(read_cpuactlr, s3_0_c15_c1_0)
VM_READS(read_mdscr, mdscr_el1)
VM_READS(read_oslsr, oslsr_el1)
VM_READS(read_mdrar, mdrar_el1)
VM_READS(read_pmcntenset, pmcntenset_el0)
VM_READS(read_pmcr, pmcr_el0)
VM_READS(read_fpcr, s3_3_c4_c4_0)            /* the assembler has no FP */

static uint64_t clean_set_way(uint64_t arg)
{
    __asm__ volatile("mov x7, %0; dc csw, x7" : : "r"(arg) : "x7");
    return 0;
}

static uint64_t call_firmware(uint64_t function)
{
    register uint64_t x0 __asm__("x0") = function;

    __asm__ volatile("smc #0" : "+r"(x0) : : "x1", "x2", "x3", "x4", "x5",
                     "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13",
                     "x14", "x15", "x16", "x17", "memory");
    return x0;
}

static uint64_t breakpoint(uint64_t arg)
{
    __asm__ volatile("brk #0x123");
    return arg;
}

static uint64_t wait_for_interrupt(uint64_t arg)
{
    __asm__ volatile("wfi");
    return arg;
}

static uint64_t read_isr(uint64_t arg)
{
    (void)arg;
    isb();
    return read_sysreg(isr_el1);
}

static const struct trap {
    const char *name;
    uint64_t hcr, mdcr;         /* the bit under test */
    vm_payload_t fn;
    uint64_t arg;
    uint32_t ec, iss;           /* ISS without the general register */
} traps[] = {
    { "TSC, SMC", HCR_TSC, 0, call_firmware, 0x84000000 /* PSCI_VERSION */,
      ESR_EC_SMC64, 0 },
    { "TID3, ID_AA64PFR0_EL1", HCR_TID3, 0, read_id_aa64pfr0, 0,
      ESR_EC_SYSREG, SYSREG_ISS(3, 0, 0, 4, 0, 1) },
    { "TIDCP, CPUACTLR_EL1", HCR_TIDCP, 0, read_cpuactlr, 0,
      ESR_EC_SYSREG, SYSREG_ISS(3, 0, 15, 1, 0, 1) },
    { "TACR, ACTLR_EL1", HCR_TACR, 0, read_actlr, 0,
      ESR_EC_SYSREG, SYSREG_ISS(3, 0, 1, 0, 1, 1) },
    { "TSW, DC CSW", HCR_TSW, 0, clean_set_way, 0,
      ESR_EC_SYSREG, SYSREG_ISS(1, 0, 7, 10, 2, 0) },
    { "TLOR, LORID_EL1", HCR_TLOR, 0, read_lorid, 0,
      ESR_EC_SYSREG, SYSREG_ISS(3, 0, 10, 4, 7, 1) },
    { "TDA, MDSCR_EL1", 0, MDCR_TDA, read_mdscr, 0,
      ESR_EC_SYSREG, SYSREG_ISS(2, 0, 0, 2, 2, 1) },
    { "TDOSA, OSLSR_EL1", 0, MDCR_TDOSA, read_oslsr, 0,
      ESR_EC_SYSREG, SYSREG_ISS(2, 0, 1, 1, 4, 1) },
    { "TDRA, MDRAR_EL1", 0, MDCR_TDRA, read_mdrar, 0,
      ESR_EC_SYSREG, SYSREG_ISS(2, 0, 1, 0, 0, 1) },
    /* TDE implies those three */
    { "TDE, MDSCR_EL1", 0, MDCR_TDE, read_mdscr, 0,
      ESR_EC_SYSREG, SYSREG_ISS(2, 0, 0, 2, 2, 1) },
    { "TDE, OSLSR_EL1", 0, MDCR_TDE, read_oslsr, 0,
      ESR_EC_SYSREG, SYSREG_ISS(2, 0, 1, 1, 4, 1) },
    { "TDE, MDRAR_EL1", 0, MDCR_TDE, read_mdrar, 0,
      ESR_EC_SYSREG, SYSREG_ISS(2, 0, 1, 0, 0, 1) },
    { "TPM, PMCNTENSET_EL0", 0, MDCR_TPM, read_pmcntenset, 0,
      ESR_EC_SYSREG, SYSREG_ISS(3, 3, 9, 12, 1, 1) },
    { "TPMCR, PMCR_EL0", 0, MDCR_TPMCR, read_pmcr, 0,
      ESR_EC_SYSREG, SYSREG_ISS(3, 3, 9, 12, 0, 1) },
};

#define NEED_EL2() do {                                                 \
    if (current_el() != 2) {                                            \
        SKIP("runs at EL2 only");                                       \
    }                                                                   \
} while (0)

/* A guest that calls @fn(@arg), under EL2 or, with @e2h, a host at EL2 */
static void prepare(vm_payload_t fn, uint64_t arg, bool e2h)
{
    vm_init(&vm, &s2, fn, arg);
    vm.mdcr &= MDCR_HPMN;
    if (e2h) {
        vm.hcr |= HCR_E2H;
        vm.cptr = CPTR_NONE_E2H;
    }
}

/* One bit at a time, with and without HCR_EL2.E2H */
TEST(traps_each_bit, "traps/each-bit")
{
    NEED_EL2();
    stage2_init(&s2, 1);
    for (unsigned i = 0; i < ARRAY_SIZE(traps); i++) {
        const struct trap *t = &traps[i];

        for (unsigned e2h = 0; e2h < 2; e2h++) {
            prepare(t->fn, t->arg, e2h);
            vm_run(&vm);
            ASSERT_MSG(vm_returned(&vm), "%s, bit clear, E2H %u: ESR 0x%lx",
                       t->name, e2h, vm.esr);

            prepare(t->fn, t->arg, e2h);
            vm.hcr |= t->hcr;
            vm.mdcr |= t->mdcr;
            vm_run(&vm);

            bool sysreg = t->ec == ESR_EC_SYSREG;
            uint32_t iss = sysreg ? ESR_SYSREG(vm.esr) : vm.esr & 0x1ffffff;

            ASSERT_MSG(vm.kind == EXC_SYNC && ESR_EC(vm.esr) == t->ec &&
                       iss == t->iss &&
                       (!sysreg || ESR_SYSREG_RT(vm.esr) == 7),
                       "%s, bit set, E2H %u: ESR 0x%lx", t->name, e2h,
                       vm.esr);
        }
    }
}

/*
 * A guest's breakpoint instruction is its own, also when EL2 traps the
 * debug registers, and EL2's only with MDCR_EL2.TDE.
 */
TEST(traps_breakpoint, "traps/breakpoint")
{
    NEED_EL2();
    stage2_init(&s2, 1);
    for (unsigned e2h = 0; e2h < 2; e2h++) {
        prepare(breakpoint, 0, e2h);
        vm.mdcr |= MDCR_TDA | MDCR_TDOSA | MDCR_TDRA;
        vm_run(&vm);
        ASSERT_MSG(vm_took(&vm, EXC_SYNC), "E2H %u: ESR 0x%lx", e2h, vm.esr);
        ASSERT_EQ(ESR_EC(read_sysreg(esr_el1)), ESR_EC_BRK64);
        ASSERT_EQ(read_sysreg(esr_el1) & 0xffff, 0x123);

        prepare(breakpoint, 0, e2h);
        vm.mdcr |= MDCR_TDE;
        vm_run(&vm);
        ASSERT_EQ(vm.kind, EXC_SYNC);
        ASSERT_EQ(ESR_EC(vm.esr), ESR_EC_BRK64);
        ASSERT_EQ(vm.esr & 0xffff, 0x123);

        /* EL2 is told of the instruction, not of the one after it */
        ASSERT_EQ(mmio_read32(vm.pc), 0xd4200000 | 0x123 << 5);
    }
}

/* TWI: a WFI that would wait traps, one with an interrupt pending runs */
TEST(traps_wfi, "traps/wfi")
{
    NEED_EL2();
    stage2_init(&s2, 1);
    for (unsigned e2h = 0; e2h < 2; e2h++) {
        prepare(wait_for_interrupt, 0, e2h);
        vm.hcr |= HCR_TWI;
        /* A WFI that waits must fail the test, not hang it */
        gic_enable(PPI_HYP_PHYS);
        write_sysreg(cnthp_cval_el2, timeout_us(20000));
        write_sysreg(cnthp_ctl_el2, 1);
        vm_run(&vm);
        write_sysreg(cnthp_ctl_el2, 0);
        gic_disable(PPI_HYP_PHYS);
        ASSERT_EQ(vm.kind, EXC_SYNC);
        ASSERT_EQ(ESR_EC(vm.esr), ESR_EC_WFX);
        ASSERT_EQ(vm.esr & 0x1ffffff, ISS_ALWAYS);

        prepare(wait_for_interrupt, 5, e2h);
        vm.hcr |= HCR_TWI | HCR_VI;
        vm_run(&vm);
        ASSERT(vm_returned(&vm));
        ASSERT_EQ(vm.x[0], 5);
    }
}

/* IMO, FMO and AMO: a guest has virtual interrupts only under them */
TEST(traps_virtual_interrupts, "traps/virtual-interrupts")
{
    static const struct {
        uint64_t route, inject;
        uint32_t isr;
    } kinds[] = {
        { HCR_IMO, HCR_VI, BIT(7) },
        { HCR_FMO, HCR_VF, BIT(6) },
        { HCR_AMO, HCR_VSE, BIT(8) },
    };

    NEED_EL2();
    stage2_init(&s2, 1);
    for (unsigned i = 0; i < ARRAY_SIZE(kinds); i++) {
        for (unsigned e2h = 0; e2h < 2; e2h++) {
            prepare(read_isr, 0, e2h);
            vm.hcr |= kinds[i].inject;
            vm_run(&vm);
            ASSERT(vm_returned(&vm));
            ASSERT_EQ(vm.x[0], kinds[i].isr);

            prepare(read_isr, 0, e2h);
            vm.hcr |= kinds[i].inject;
            vm.hcr &= ~kinds[i].route;
            vm_run(&vm);
            ASSERT(vm_returned(&vm));
            ASSERT_EQ(vm.x[0], 0);
        }
    }
}

/* CPTR_EL2 in both layouts, for a guest that has let itself use FP */
TEST(traps_floating_point, "traps/floating-point")
{
    NEED_EL2();
    stage2_init(&s2, 1);

    uint64_t cpacr = read_sysreg(cpacr_el1);

    write_sysreg(cpacr_el1, CPACR_FPEN);
    for (unsigned e2h = 0; e2h < 2; e2h++) {
        prepare(read_fpcr, 0, e2h);
        vm_run(&vm);
        ASSERT_MSG(vm_returned(&vm), "E2H %u: ESR 0x%lx", e2h, vm.esr);

        prepare(read_fpcr, 0, e2h);
        vm.cptr = e2h ? vm.cptr & ~CPTR_FPEN_E2H : vm.cptr | CPTR_TFP;
        vm_run(&vm);
        ASSERT_EQ(vm.kind, EXC_SYNC);
        ASSERT_EQ(ESR_EC(vm.esr), ESR_EC_FP);
        ASSERT_EQ(vm.esr & 0x1ffffff, ISS_ALWAYS);
    }
    write_sysreg(cpacr_el1, cpacr);
}

/* A guest counts as many event counters as MDCR_EL2.HPMN leaves it */
TEST(traps_event_counters, "traps/event-counters")
{
    NEED_EL2();
    stage2_init(&s2, 1);

    unsigned counters = (read_sysreg(pmcr_el0) >> 11) & 0x1f;

    ASSERT_EQ(counters, 6);
    for (unsigned n = 1; n <= counters; n++) {
        prepare(read_pmcr, 0, false);
        vm.mdcr = n;
        vm_run(&vm);
        ASSERT(vm_returned(&vm));
        ASSERT_EQ((vm.x[0] >> 11) & 0x1f, n);
    }
}

/*
 * What a guest does all the time, under every control above at once: its
 * own translation, vectors, caches and virtual timer stay its own.
 */
static uint64_t ordinary_kernel_work(uint64_t arg)
{
    uint64_t val = 0;

    write_sysreg(ttbr0_el1, 0);
    write_sysreg(ttbr1_el1, 0);
    write_sysreg(tcr_el1, 0);
    write_sysreg(mair_el1, 0);
    write_sysreg(contextidr_el1, 0);
    write_sysreg(sctlr_el1, read_sysreg(sctlr_el1));
    write_sysreg(vbar_el1, read_sysreg(vbar_el1));
    write_sysreg(tpidr_el1, arg);
    write_sysreg(cntv_ctl_el0, 0);
    write_sysreg(cntkctl_el1, read_sysreg(cntkctl_el1));
    __asm__ volatile("dsb ish; tlbi vmalle1is; tlbi vmalle1; ic iallu;"
                     "ic ivau, %0; dc cvau, %0; dc civac, %0; dsb ish; isb"
                     : : "r"(&val) : "memory");
    val = read_sysreg(cntvct_el0);
    val = read_sysreg(cntfrq_el0);
    val = read_sysreg(midr_el1);
    val = read_sysreg(mpidr_el1);
    val = read_sysreg(ctr_el0);
    val = read_sysreg(tpidr_el1);
    return val;
}

TEST(traps_run_free, "traps/run-free")
{
    NEED_EL2();
    stage2_init(&s2, 1);
    for (unsigned e2h = 0; e2h < 2; e2h++) {
        prepare(ordinary_kernel_work, 0x55, e2h);
        vm.hcr |= HCR_SWIO | HCR_FB | HCR_BSU_INNER | HCR_TWI | HCR_TID3 |
                  HCR_TSC | HCR_TIDCP | HCR_TACR | HCR_TSW | HCR_TLOR;
        vm.mdcr |= MDCR_TPMCR | MDCR_TPM | MDCR_TDE | MDCR_TDA |
                   MDCR_TDOSA | MDCR_TDRA;
        vm.cptr = e2h ? 0 : CPTR_NONE | CPTR_TFP;
        vm_run(&vm);
        ASSERT_MSG(vm_returned(&vm), "E2H %u: ESR 0x%lx at 0x%lx", e2h,
                   vm.esr, vm.pc);
        ASSERT_EQ(vm.x[0], 0x55);
    }
}
