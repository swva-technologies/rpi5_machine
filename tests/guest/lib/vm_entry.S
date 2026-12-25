/*
 * Entering and leaving code at EL1 (vm.c).
 *
 * Copyright (c) 2026 A7om
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * vm_enter() saves its caller's callee-saved registers and stack pointer
 * and drops to EL1 with the registers of the struct vm. An exception to
 * EL2 comes through the library's vectors, which call vm_exit(); that ends
 * with vm_leave(), which restores the saved context and returns from
 * vm_enter() on its caller's behalf. Only core 0 may use it: there is one
 * saved context.
 */

#include <bm/vm.h>

    .text

/* void vm_enter(const struct vm *vm); ELR_EL2 and SPSR_EL2 are set */
    .global vm_enter
vm_enter:
    ldr     x9, =vm_host
    stp     x19, x20, [x9, #0]
    stp     x21, x22, [x9, #16]
    stp     x23, x24, [x9, #32]
    stp     x25, x26, [x9, #48]
    stp     x27, x28, [x9, #64]
    stp     x29, x30, [x9, #80]
    mov     x10, sp
    str     x10, [x9, #96]
    mov     x30, x0
    ldp     x0, x1, [x30, #0]
    ldp     x2, x3, [x30, #16]
    ldp     x4, x5, [x30, #32]
    ldp     x6, x7, [x30, #48]
    ldp     x8, x9, [x30, #64]
    ldp     x10, x11, [x30, #80]
    ldp     x12, x13, [x30, #96]
    ldp     x14, x15, [x30, #112]
    ldp     x16, x17, [x30, #128]
    ldp     x18, x19, [x30, #144]
    ldp     x20, x21, [x30, #160]
    ldp     x22, x23, [x30, #176]
    ldp     x24, x25, [x30, #192]
    ldp     x26, x27, [x30, #208]
    ldp     x28, x29, [x30, #224]
    ldr     x30, [x30, #240]
    eret

/* void vm_leave(void) */
    .global vm_leave
vm_leave:
    ldr     x9, =vm_host
    ldp     x19, x20, [x9, #0]
    ldp     x21, x22, [x9, #16]
    ldp     x23, x24, [x9, #32]
    ldp     x25, x26, [x9, #48]
    ldp     x27, x28, [x9, #64]
    ldp     x29, x30, [x9, #80]
    ldr     x10, [x9, #96]
    mov     sp, x10
    ret

/* Where a payload returns to, at EL1 */
    .global vm_return
vm_return:
    hvc     #VM_HVC_RETURN
    b       .

/* The payload's vectors: each tells EL2 its number, as in start.S */
    .balign 0x800
    .global vm_vectors
vm_vectors:
    .irp    num, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15
    .balign 0x80
    hvc     #VM_HVC_VECTOR(\num)
    eret                            /* if EL2 resumes it */
    .endr

    .bss
    .balign 16
vm_host:
    .skip   13 * 8
