/*
 * Running code at EL1 under a stage-2 translation, as a guest of EL2.
 *
 * Copyright (c) 2026 A7om
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 *   static struct stage2 s2;
 *   static struct vm vm;
 *
 *   stage2_init(&s2, 1);
 *   vm_init(&vm, &s2, payload, 42);
 *   vm_run(&vm);                      // until something is taken to EL2
 *   ASSERT(vm_returned(&vm));         // payload(42) returned...
 *   ASSERT_EQ(vm.x[0], 7);            // ...7
 *
 * The payload is a function of the program. Stage 2 maps the program's
 * image to itself, so it finds its code, data and stack; it maps nothing
 * else until a test does.
 */

#ifndef BM_VM_H
#define BM_VM_H

/* HVC immediates with which code at EL1 ends a vm_run() */
#define VM_HVC_RETURN           0x7f0           /* the payload returned */
#define VM_HVC_VECTOR(n)        (0x7e0 + (n))   /* it took an exception */

#ifndef __ASSEMBLER__

#include <stdbool.h>
#include <stdint.h>

#include <bm/exception.h>

#define PAGE_SIZE               4096u

/* HCR_EL2 */
#define HCR_VM                  (1ull << 0)
#define HCR_FMO                 (1ull << 3)
#define HCR_IMO                 (1ull << 4)
#define HCR_AMO                 (1ull << 5)
#define HCR_TGE                 (1ull << 27)
#define HCR_RW                  (1ull << 31)
#define HCR_E2H                 (1ull << 34)

/* CPTR_EL2 that traps nothing, in the layout HCR_EL2.E2H selects */
#define CPTR_NONE               0x33ffull
#define CPTR_NONE_E2H           (3ull << 20)    /* FPEN */

/* A stage-2 table: 39-bit guest physical addresses, 4 KiB granule */
#define STAGE2_TABLES           8

struct stage2 {
    uint64_t table[STAGE2_TABLES][512] __attribute__((aligned(PAGE_SIZE)));
    unsigned used;
    uint8_t vmid;
};

enum stage2_access {
    STAGE2_READ  = 1,
    STAGE2_WRITE = 2,
};

/* The program's image mapped to itself and nothing else, under @vmid */
void stage2_init(struct stage2 *s2, uint8_t vmid);

/*
 * Map the page at @ipa to the one at @pa, as Normal memory a payload may
 * access as @access says; 0 unmaps it. Invalidates nothing: that is the
 * caller's, with the functions below.
 */
void stage2_map(struct stage2 *s2, uint64_t ipa, uint64_t pa,
                unsigned access);

/* Drop the translations of one page, or all, of @s2's VMID on every core */
void stage2_invalidate_page(const struct stage2 *s2, uint64_t ipa);
void stage2_invalidate_all(const struct stage2 *s2);

struct vm {
    uint64_t x[31];
    uint64_t pc, pstate;
    uint64_t hcr, mdcr, cptr;   /* HCR, MDCR and CPTR_EL2 while it runs */
    const struct stage2 *s2;
    uint64_t stack[256] __attribute__((aligned(16)));

    /* What ended the last vm_run() */
    enum exc_kind kind;
    uint64_t esr, far, hpfar;
};

typedef uint64_t (*vm_payload_t)(uint64_t arg);

/*
 * Prepare core 0's EL1 (MMU and caches off, vectors that report to EL2)
 * and @vm to call @fn(@arg) there with its exceptions masked, under stage 2
 * and with physical interrupts taken to EL2, but no other trap. From EL2,
 * with HCR_EL2.E2H clear.
 */
void vm_init(struct vm *vm, const struct stage2 *s2, vm_payload_t fn,
             uint64_t arg);

/*
 * Run @vm on core 0 until an exception is taken to EL2, and describe that
 * in @vm. Running it again resumes at vm->pc. An interrupt that ends the
 * run is left pending: nothing has acknowledged it. HCR_EL2 (but for E2H
 * and TGE), VTTBR_EL2 and EL1's registers stay as they are when it ends.
 */
void vm_run(struct vm *vm);

/* Whether the payload ended the run by returning; vm->x[0] is its result */
bool vm_returned(const struct vm *vm);

/*
 * Whether the payload took an exception to its own EL1; ESR_EL1, ELR_EL1
 * and FAR_EL1 describe it, and @kind says which it has to be.
 */
bool vm_took(const struct vm *vm, enum exc_kind kind);

/*
 * Payloads that read, return and write a system register, through x7: the
 * register that the syndrome of a trapped access names.
 */
#define VM_READS(name, reg)                                             \
    static uint64_t name(uint64_t arg)                                  \
    {                                                                   \
        uint64_t val;                                                   \
                                                                        \
        (void)arg;                                                      \
        __asm__ volatile("mrs x7, " #reg "; mov %0, x7"                 \
                         : "=r"(val) : : "x7");                         \
        return val;                                                     \
    }

#define VM_WRITES(name, reg)                                            \
    static uint64_t name(uint64_t arg)                                  \
    {                                                                   \
        __asm__ volatile("mov x7, %0; msr " #reg ", x7"                 \
                         : : "r"(arg) : "x7");                          \
        return 0;                                                       \
    }

/* Called by exception_dispatch(): does not return if a VM was running */
void vm_exit(struct exc_frame *frame, enum exc_kind kind, uint64_t esr,
             uint64_t far);

#endif /* __ASSEMBLER__ */

#endif /* BM_VM_H */
