/*
 * Second-stage translation: what EL2 learns from a guest's data abort, and
 * that translations belong to their VMID.
 *
 * Copyright (c) 2026 A7om
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Fields of ESR_EL2 and HPFAR_EL2 from the Arm Architecture Reference
 * Manual (DDI 0487), D24.2.
 */

#include <bm/exception.h>
#include <bm/io.h>
#include <bm/test.h>
#include <bm/vm.h>

/* A guest physical page in a 1 GiB that nothing maps, and the next two */
#define IPA                     0x40000000ull
#define IPA_NEXT                (IPA + PAGE_SIZE)
#define IPA_THIRD               (IPA + 2 * PAGE_SIZE)

/* ESR_EL2.ISS of a data abort */
#define ISS_ISV                 BIT(24)
#define ISS_SAS(esr)            (((esr) >> 22) & 3)
#define ISS_SSE                 BIT(21)
#define ISS_SRT(esr)            (((esr) >> 16) & 0x1f)
#define ISS_SF                  BIT(15)
#define ISS_AR                  BIT(14)
#define ISS_ACCESS              0x00ffc000u     /* bits 23:14 */
#define ISS_CM                  BIT(8)
#define ISS_S1PTW               BIT(7)
#define ISS_WNR                 BIT(6)
#define ISS_DFSC(esr)           ((esr) & 0x3f)
#define DFSC_TRANSLATION(level) (0x04 + (level))
#define DFSC_PERMISSION(level)  (0x0c + (level))

static struct stage2 s2, other_s2;
static struct vm vm, other_vm;
static uint64_t page[2][512] __attribute__((aligned(PAGE_SIZE)));

#define NEED_EL2() do {                                                 \
    if (current_el() != 2) {                                            \
        SKIP("runs at EL2 only");                                       \
    }                                                                   \
} while (0)

/* The guest physical page of the last abort: HPFAR_EL2.FIPA */
static uint64_t abort_page(const struct vm *v)
{
    return ((v->hpfar >> 4) & 0xfffffffull) << 12;
}

static bool aborted(const struct vm *v)
{
    return v->kind == EXC_SYNC && ESR_EC(v->esr) == ESR_EC_DABT_LOWER;
}

/*
 * A payload that makes one access, to the address it is given. A load's
 * register holds ones before it, so that what it leaves alone shows, and
 * is returned; a store's holds STORED.
 */
#define STORED                  0x1122334455667788ull

#define LOAD(name, insn, reg)                                           \
    static uint64_t name(uint64_t addr)                                 \
    {                                                                   \
        uint64_t val;                                                   \
                                                                        \
        __asm__ volatile("mov " reg ", #-1; " insn "; mov %0, " reg     \
                         : "=r"(val) : "r"(addr) : reg, "memory");      \
        return val;                                                     \
    }

#define STORE(name, insn, reg)                                          \
    static uint64_t name(uint64_t addr)                                 \
    {                                                                   \
        __asm__ volatile("mov " reg ", %1; " insn                       \
                         : : "r"(addr), "r"(STORED) : reg, "memory");   \
        return 0;                                                       \
    }

LOAD(ldrb, "ldrb w7, [%1]", "x7")
LOAD(ldrh, "ldrh w8, [%1]", "x8")
LOAD(ldr_w, "ldr w9, [%1]", "x9")
LOAD(ldr_x, "ldr x10, [%1]", "x10")
LOAD(ldrsb_w, "ldrsb w11, [%1]", "x11")
LOAD(ldrsb_x, "ldrsb x12, [%1]", "x12")
LOAD(ldrsh_w, "ldrsh w13, [%1]", "x13")
LOAD(ldrsh_x, "ldrsh x14, [%1]", "x14")
LOAD(ldrsw, "ldrsw x15, [%1]", "x15")
LOAD(ldar_w, "ldar w20, [%1]", "x20")
STORE(strb, "strb w21, [%0]", "x21")
STORE(strh, "strh w22, [%0]", "x22")
STORE(str_w, "str w23, [%0]", "x23")
STORE(str_x, "str x24, [%0]", "x24")
STORE(str_zero, "str xzr, [%0]", "x25")
STORE(stlr_x, "stlr x26, [%0]", "x26")

static const struct access {
    const char *name;
    vm_payload_t fn;
    uint8_t size_log2, reg;
    bool sign, sf, ordered, write;
} accesses[] = {
    { "ldrb",     ldrb,     0, 7, .write = false },
    { "ldrh",     ldrh,     1, 8, .write = false },
    { "ldr w",    ldr_w,    2, 9, .write = false },
    { "ldr x",    ldr_x,    3, 10, .sf = true },
    { "ldrsb w",  ldrsb_w,  0, 11, .sign = true },
    { "ldrsb x",  ldrsb_x,  0, 12, .sign = true, .sf = true },
    { "ldrsh w",  ldrsh_w,  1, 13, .sign = true },
    { "ldrsh x",  ldrsh_x,  1, 14, .sign = true, .sf = true },
    { "ldrsw",    ldrsw,    2, 15, .sign = true, .sf = true },
    { "ldar w",   ldar_w,   2, 20, .ordered = true },
    { "strb",     strb,     0, 21, .write = true },
    { "strh",     strh,     1, 22, .write = true },
    { "str w",    str_w,    2, 23, .write = true },
    { "str x",    str_x,    3, 24, .sf = true, .write = true },
    { "str xzr",  str_zero, 3, 31, .sf = true, .write = true },
    { "stlr x",   stlr_x,   3, 26, .sf = true, .ordered = true,
      .write = true },
};

/* What a load of @a leaves in its register, from @val in memory */
static uint64_t loaded(const struct access *a, uint64_t val)
{
    unsigned bits = 8u << a->size_log2;

    if (bits < 64) {
        val &= BIT64(bits) - 1;
        if (a->sign && (val >> (bits - 1))) {
            val |= ~(BIT64(bits) - 1);
        }
    }
    return a->sf ? val : (uint32_t)val;
}

/*
 * EL2 can complete a guest's device access from the abort alone: the
 * syndrome says the width, the register, its extension and the direction,
 * HPFAR_EL2 and FAR_EL2 the guest physical address.
 */
TEST(stage2_abort_syndrome, "stage2/abort-syndrome")
{
    const uint64_t device = 0xf1e2d3c4b5a69788ull;

    NEED_EL2();
    stage2_init(&s2, 1);
    for (unsigned i = 0; i < ARRAY_SIZE(accesses); i++) {
        const struct access *a = &accesses[i];
        uint64_t addr = IPA_NEXT + 0x120 + 8 * i;

        vm_init(&vm, &s2, a->fn, addr);
        vm_run(&vm);
        ASSERT_MSG(aborted(&vm), "%s: ESR 0x%lx", a->name, vm.esr);

        uint32_t esr = vm.esr;
        uint32_t want = ISS_ISV | (uint32_t)a->size_log2 << 22 |
                        (a->sign ? ISS_SSE : 0) | (uint32_t)a->reg << 16 |
                        (a->sf ? ISS_SF : 0) | (a->ordered ? ISS_AR : 0) |
                        (a->write ? ISS_WNR : 0) | DFSC_TRANSLATION(1);

        ASSERT_MSG((esr & 0x1ffffff) == want, "%s: ISS 0x%x, not 0x%x",
                   a->name, esr & 0x1ffffff, want);
        ASSERT_EQ(abort_page(&vm), IPA_NEXT);
        ASSERT_EQ(vm.far, addr);

        if (a->write) {
            ASSERT_EQ(a->reg == 31 ? STORED : vm.x[a->reg], STORED);
        } else {
            ASSERT_EQ(vm.x[a->reg], ~0ull);
            vm.x[a->reg] = loaded(a, device);
        }
        vm.pc += 4;
        vm_run(&vm);
        ASSERT_MSG(vm_returned(&vm), "%s: ESR 0x%lx", a->name, vm.esr);
        ASSERT_EQ(vm.x[0], a->write ? 0 : loaded(a, device));
    }
}

static uint64_t load_pair(uint64_t addr)
{
    __asm__ volatile("ldp x7, x8, [%0]" : : "r"(addr) : "x7", "x8", "memory");
    return 0;
}

static uint64_t load_writeback(uint64_t addr)
{
    __asm__ volatile("ldr x7, [%0], #8" : "+r"(addr) : : "x7", "memory");
    return addr;
}

/* An access the syndrome cannot describe says so, and changes nothing */
TEST(stage2_abort_undescribed, "stage2/abort-undescribed")
{
    static const vm_payload_t payloads[] = { load_pair, load_writeback };

    NEED_EL2();
    stage2_init(&s2, 1);
    for (unsigned i = 0; i < ARRAY_SIZE(payloads); i++) {
        vm_init(&vm, &s2, payloads[i], IPA);
        vm_run(&vm);
        ASSERT(aborted(&vm));
        ASSERT_EQ(vm.esr & (ISS_ISV | ISS_ACCESS | ISS_WNR), 0);
        ASSERT_EQ(abort_page(&vm), IPA);
        ASSERT_EQ(vm.x[0], IPA);

        /* Once the page is there the same instruction completes */
        page[0][0] = STORED;
        stage2_map(&s2, IPA, (uintptr_t)page[0], STAGE2_READ);
        vm_run(&vm);
        ASSERT(vm_returned(&vm));
        ASSERT_EQ(vm.x[7], STORED);
        stage2_map(&s2, IPA, 0, 0);
        stage2_invalidate_page(&s2, IPA);
    }
}

/* The fault's level, and a permission fault told from a missing page */
TEST(stage2_abort_status, "stage2/abort-status")
{
    NEED_EL2();
    stage2_init(&s2, 1);
    page[0][0] = 1;
    stage2_map(&s2, IPA, (uintptr_t)page[0], STAGE2_READ);
    stage2_map(&s2, IPA_NEXT, (uintptr_t)page[1], STAGE2_WRITE);

    vm_init(&vm, &s2, ldr_x, IPA_THIRD);
    vm_run(&vm);
    ASSERT(aborted(&vm));
    ASSERT_EQ(ISS_DFSC(vm.esr), DFSC_TRANSLATION(3));
    ASSERT_EQ(abort_page(&vm), IPA_THIRD);

    vm_init(&vm, &s2, ldr_x, IPA + 0x200000);
    vm_run(&vm);
    ASSERT(aborted(&vm));
    ASSERT_EQ(ISS_DFSC(vm.esr), DFSC_TRANSLATION(2));

    vm_init(&vm, &s2, str_x, IPA + 8);
    vm_run(&vm);
    ASSERT(aborted(&vm));
    ASSERT_EQ(ISS_DFSC(vm.esr), DFSC_PERMISSION(3));
    ASSERT(vm.esr & ISS_WNR);
    ASSERT_EQ(vm.far, IPA + 8);

    vm_init(&vm, &s2, ldr_x, IPA_NEXT);
    vm_run(&vm);
    ASSERT(aborted(&vm));
    ASSERT_EQ(ISS_DFSC(vm.esr), DFSC_PERMISSION(3));
    ASSERT(!(vm.esr & ISS_WNR));

    /* What the page does allow completes */
    vm_init(&vm, &s2, ldr_x, IPA);
    vm_run(&vm);
    ASSERT(vm_returned(&vm));
    ASSERT_EQ(vm.x[0], 1);
    vm_init(&vm, &s2, str_x, IPA_NEXT);
    vm_run(&vm);
    ASSERT(vm_returned(&vm));
    ASSERT_EQ(page[1][0], STORED);
}

/*
 * The payload's own translation: its first GiB to itself, the page at
 * VA_PAGE to IPA_NEXT, and below VA_WALK a table that stage 2 does not
 * map, at IPA_THIRD.
 */
#define VA_PAGE                 0x80005000ull
#define VA_WALK                 0xc0000000ull
#define S1_TABLE                0x3ull
#define S1_PAGE                 0x3ull
#define S1_BLOCK                0x1ull
#define S1_AF                   BIT64(10)
#define MAIR_NORMAL_NC          0x44ull
#define TCR_T0SZ_39             (64 - 39)
#define TCR_EPD1                BIT64(23)
#define TCR_IPS_40              (2ull << 32)
#define SCTLR_M                 BIT(0)

static uint64_t s1[3][512] __attribute__((aligned(PAGE_SIZE)));

static uint64_t load_translated(uint64_t addr)
{
    write_sysreg(mair_el1, MAIR_NORMAL_NC);
    write_sysreg(tcr_el1, TCR_IPS_40 | TCR_EPD1 | TCR_T0SZ_39);
    write_sysreg(ttbr0_el1, (uintptr_t)s1[0]);
    isb();
    write_sysreg(sctlr_el1, read_sysreg(sctlr_el1) | SCTLR_M);
    isb();
    return ldr_x(addr);
}

/* With both stages on, FAR_EL2 is virtual and HPFAR_EL2 guest physical */
TEST(stage2_abort_translated, "stage2/abort-translated")
{
    NEED_EL2();
    s1[0][0] = S1_AF | S1_BLOCK;
    s1[0][VA_PAGE >> 30] = (uintptr_t)s1[1] | S1_TABLE;
    s1[0][VA_WALK >> 30] = IPA_THIRD | S1_TABLE;
    s1[1][0] = (uintptr_t)s1[2] | S1_TABLE;
    s1[2][5] = IPA_NEXT | S1_AF | S1_PAGE;
    stage2_init(&s2, 1);

    vm_init(&vm, &s2, load_translated, VA_PAGE + 0x18);
    vm_run(&vm);
    ASSERT(aborted(&vm));
    ASSERT_EQ(vm.far, VA_PAGE + 0x18);
    ASSERT_EQ(abort_page(&vm), IPA_NEXT);
    ASSERT(vm.esr & ISS_ISV);
    ASSERT(!(vm.esr & ISS_S1PTW));

    page[0][3] = STORED;
    stage2_map(&s2, IPA_NEXT, (uintptr_t)page[0], STAGE2_READ);
    vm_run(&vm);
    ASSERT(vm_returned(&vm));
    ASSERT_EQ(vm.x[0], STORED);

    /* The walk itself aborts: the address is the table's */
    vm_init(&vm, &s2, load_translated, VA_WALK + 0x1008);
    vm_run(&vm);
    ASSERT(aborted(&vm));
    ASSERT_EQ(vm.far, VA_WALK + 0x1008);
    ASSERT_EQ(abort_page(&vm), IPA_THIRD);
    ASSERT(vm.esr & ISS_S1PTW);
    ASSERT(!(vm.esr & ISS_ISV));
}

/* The page at IPA as @v sees it */
static uint64_t seen_by(struct vm *v, struct stage2 *table)
{
    vm_init(v, table, ldr_x, IPA);
    vm_run(v);
    return vm_returned(v) ? v->x[0] : ~0ull;
}

/*
 * Two guests with a page each at the same address take turns, and nothing
 * is invalidated in between: a translation cached for one VMID must not
 * serve the other.
 */
TEST(stage2_vmid, "stage2/vmid")
{
    NEED_EL2();
    page[0][0] = 0xa;
    page[1][0] = 0xb;
    stage2_init(&s2, 1);
    stage2_init(&other_s2, 2);
    stage2_map(&s2, IPA, (uintptr_t)page[0], STAGE2_READ);
    stage2_map(&other_s2, IPA, (uintptr_t)page[1], STAGE2_READ);
    for (unsigned turn = 0; turn < 8; turn++) {
        ASSERT_EQ(seen_by(&vm, &s2), 0xa);
        ASSERT_EQ(seen_by(&other_vm, &other_s2), 0xb);
    }
}

/*
 * A page taken away and replaced: after the invalidation, by address or of
 * the whole VMID, the old one is out of reach. The other guest, which
 * ran in between, keeps its own.
 */
TEST(stage2_invalidate, "stage2/invalidate")
{
    NEED_EL2();
    page[0][0] = 0xa;
    page[1][0] = 0xb;
    for (unsigned whole = 0; whole < 2; whole++) {
        stage2_init(&s2, 1);
        stage2_init(&other_s2, 2);
        stage2_map(&s2, IPA, (uintptr_t)page[0], STAGE2_READ);
        stage2_map(&other_s2, IPA, (uintptr_t)page[0], STAGE2_READ);
        ASSERT_EQ(seen_by(&other_vm, &other_s2), 0xa);
        ASSERT_EQ(seen_by(&vm, &s2), 0xa);

        stage2_map(&s2, IPA, 0, 0);
        if (whole) {
            stage2_invalidate_all(&s2);
        } else {
            stage2_invalidate_page(&s2, IPA);
        }
        ASSERT_EQ(seen_by(&vm, &s2), ~0ull);
        ASSERT(aborted(&vm));
        stage2_map(&s2, IPA, (uintptr_t)page[1], STAGE2_READ);
        ASSERT_EQ(seen_by(&vm, &s2), 0xb);
        ASSERT_EQ(seen_by(&other_vm, &other_s2), 0xa);
    }
}
