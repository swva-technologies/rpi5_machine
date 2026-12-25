/*
 * Running code at EL1 under a stage-2 translation, as a guest of EL2.
 *
 * Copyright (c) 2026 A7om
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Descriptors and registers from the Arm Architecture Reference Manual
 * (DDI 0487), chapters D8 and D24.
 */

#include <bm/io.h>
#include <bm/runtime.h>
#include <bm/vm.h>

#define SCTLR_EL1_RES1          0x30d00800ull   /* MMU and caches off */
#define SPSR_EL1H               0x5
#define SPSR_DAIF               (0xfu << 6)

/*
 * A 39-bit input address starts at level 1 with one table; 4 KiB granule,
 * walks Non-cacheable like the EL2 accesses that write the tables, 40-bit
 * output addresses (Cortex-A76's PARange).
 */
#define VTCR_T0SZ               (64 - 39)
#define VTCR_SL0_LEVEL1         (1u << 6)
#define VTCR_PS_40              (2u << 16)
#define VTCR_RES1               (1u << 31)

#define DESC_VALID              BIT64(0)
#define DESC_TABLE              BIT64(1)        /* levels 1 and 2 */
#define DESC_PAGE               BIT64(1)        /* level 3 */
#define DESC_NORMAL_NC          (0x5ull << 2)
#define DESC_S2AP(access)       ((uint64_t)(access) << 6)
#define DESC_AF                 BIT64(10)
#define DESC_ADDR               0x0000fffffffff000ull
#define BLOCK_SIZE              0x200000ull

void vm_enter(const struct vm *vm);
void __attribute__((noreturn)) vm_leave(void);
extern char vm_vectors[], vm_return[];
extern char __stack_top[];

static struct vm *running;

static unsigned index_at(uint64_t ipa, unsigned level)
{
    return (ipa >> (39 - 9 * level)) & 0x1ff;
}

static uint64_t *next_table(struct stage2 *s2, uint64_t *entry)
{
    if (!(*entry & DESC_VALID)) {
        if (s2->used == STAGE2_TABLES) {
            bm_panic("stage2: out of tables");
        }
        *entry = (uintptr_t)s2->table[s2->used++] | DESC_TABLE | DESC_VALID;
    }
    return (uint64_t *)(uintptr_t)(*entry & DESC_ADDR);
}

void stage2_init(struct stage2 *s2, uint8_t vmid)
{
    for (unsigned t = 0; t < STAGE2_TABLES; t++) {
        for (unsigned i = 0; i < 512; i++) {
            s2->table[t][i] = 0;
        }
    }
    s2->used = 1;
    s2->vmid = vmid;

    /* The image starts at a 2 MiB boundary (link.ld) */
    for (uint64_t at = BLOCK_SIZE; at < (uintptr_t)__stack_top;
         at += BLOCK_SIZE) {
        uint64_t *l2 = next_table(s2, &s2->table[0][index_at(at, 1)]);

        l2[index_at(at, 2)] = at | DESC_AF | DESC_NORMAL_NC | DESC_VALID |
                              DESC_S2AP(STAGE2_READ | STAGE2_WRITE);
    }
    stage2_invalidate_all(s2);
}

void stage2_map(struct stage2 *s2, uint64_t ipa, uint64_t pa,
                unsigned access)
{
    uint64_t *l2 = next_table(s2, &s2->table[0][index_at(ipa, 1)]);
    uint64_t *l3 = next_table(s2, &l2[index_at(ipa, 2)]);

    l3[index_at(ipa, 3)] = !access ? 0 :
        (pa & DESC_ADDR) | DESC_AF | DESC_NORMAL_NC | DESC_PAGE | DESC_VALID |
        DESC_S2AP(access);
    dsb_sy();
}

static uint64_t vttbr(const struct stage2 *s2)
{
    return (uint64_t)s2->vmid << 48 | (uintptr_t)s2->table[0];
}

/* The TLB instructions work on the VMID that VTTBR_EL2 holds */
static uint64_t use_vmid(const struct stage2 *s2)
{
    uint64_t was = read_sysreg(vttbr_el2);

    dsb_sy();
    write_sysreg(vttbr_el2, vttbr(s2));
    isb();
    return was;
}

static void restore_vmid(uint64_t was)
{
    dsb_sy();
    write_sysreg(vttbr_el2, was);
    isb();
}

void stage2_invalidate_page(const struct stage2 *s2, uint64_t ipa)
{
    uint64_t was = use_vmid(s2);

    /* Stage 2 alone, then what combines it with stage 1 */
    __asm__ volatile("tlbi ipas2e1is, %0; dsb ish; tlbi vmalle1is"
                     : : "r"(ipa >> 12) : "memory");
    restore_vmid(was);
}

void stage2_invalidate_all(const struct stage2 *s2)
{
    uint64_t was = use_vmid(s2);

    __asm__ volatile("tlbi vmalls12e1is" ::: "memory");
    restore_vmid(was);
}

void vm_init(struct vm *vm, const struct stage2 *s2, vm_payload_t fn,
             uint64_t arg)
{
    if (current_el() != 2 || this_core() != 0) {
        bm_panic("vm_init: EL2 on core 0 only");
    }
    if (read_sysreg(hcr_el2) & HCR_E2H) {
        bm_panic("vm_init: the names of EL1's registers mean EL2's");
    }
    for (unsigned i = 0; i < ARRAY_SIZE(vm->x); i++) {
        vm->x[i] = 0;
    }
    vm->x[0] = arg;
    vm->x[30] = (uintptr_t)vm_return;
    vm->pc = (uintptr_t)fn;
    vm->pstate = SPSR_DAIF | SPSR_EL1H;
    vm->hcr = HCR_RW | HCR_AMO | HCR_IMO | HCR_FMO | HCR_VM;
    vm->mdcr = read_sysreg(mdcr_el2);
    vm->cptr = CPTR_NONE;
    vm->s2 = s2;

    write_sysreg(sctlr_el1, SCTLR_EL1_RES1);
    write_sysreg(vbar_el1, (uintptr_t)vm_vectors);
    write_sysreg(sp_el1, (uintptr_t)&vm->stack[ARRAY_SIZE(vm->stack)]);
    write_sysreg(vtcr_el2, VTCR_RES1 | VTCR_PS_40 | VTCR_SL0_LEVEL1 |
                           VTCR_T0SZ);
    isb();
}

void vm_run(struct vm *vm)
{
    uint64_t hcr = read_sysreg(hcr_el2);
    uint64_t mdcr = read_sysreg(mdcr_el2);
    uint64_t cptr = read_sysreg(cptr_el2);

    irq_mask();
    write_sysreg(vttbr_el2, vttbr(vm->s2));
    /*
     * Left as it is afterwards, as a hypervisor would: stage 2 has no
     * effect on EL2, and turning it off and on would have QEMU drop the
     * translations that a test of TLB invalidation needs cached.
     */
    write_sysreg(hcr_el2, vm->hcr);
    isb();                      /* E2H decides CPTR_EL2's layout */
    write_sysreg(cptr_el2, vm->cptr);
    write_sysreg(mdcr_el2, vm->mdcr);
    write_sysreg(elr_el2, vm->pc);
    write_sysreg(spsr_el2, vm->pstate);
    isb();
    running = vm;
    vm_enter(vm);
    running = NULL;
    write_sysreg(mdcr_el2, mdcr);
    if ((vm->hcr ^ hcr) & (HCR_E2H | HCR_TGE)) {
        write_sysreg(hcr_el2, (vm->hcr & ~(HCR_E2H | HCR_TGE)) |
                              (hcr & (HCR_E2H | HCR_TGE)));
        isb();
    }
    write_sysreg(cptr_el2, cptr);
    isb();
}

void vm_exit(struct exc_frame *frame, enum exc_kind kind, uint64_t esr,
             uint64_t far)
{
    struct vm *vm = running;

    if (!vm) {
        return;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(vm->x); i++) {
        vm->x[i] = frame->x[i];
    }
    vm->pc = frame->elr;
    vm->pstate = frame->spsr;
    vm->kind = kind;
    vm->esr = esr;
    vm->far = far;
    vm->hpfar = read_sysreg(hpfar_el2);
    vm_leave();
}

static bool ended_by_hvc(const struct vm *vm, unsigned imm)
{
    return vm->kind == EXC_SYNC && ESR_EC(vm->esr) == ESR_EC_HVC64 &&
           (vm->esr & 0xffff) == imm;
}

bool vm_returned(const struct vm *vm)
{
    return ended_by_hvc(vm, VM_HVC_RETURN);
}

bool vm_took(const struct vm *vm, enum exc_kind kind)
{
    return ended_by_hvc(vm, VM_HVC_VECTOR(EXC_FROM_CURRENT_SPX << 2 | kind));
}
