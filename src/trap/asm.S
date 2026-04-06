/**
 * RISC-V Supervisor-Mode Trap Handler (Assembly)
 *
 * Entry: _trap_vector
 * - Saves all GPRs and CSRs to TrapContext
 * - Calls Rust handler: _trap_handler_rust(&mut TrapContext)
 * - Restores all GPRs and CSRs
 * - Returns via sret
 *
 * CRITICAL: The register save/restore order MUST match TrapContext in context.rs
 *
 * Layout (33 x 8 bytes = 264 bytes):
 *   Offset | Register
 *   -------+---------
 *   0x00   | ra  (x1)
 *   0x08   | sp  (x2)
 *   0x10   | gp  (x3)
 *   0x18   | tp  (x4)
 *   0x20   | t0  (x5)
 *   0x28   | t1  (x6)
 *   0x30   | t2  (x7)
 *   0x38   | s0  (x8)
 *   0x40   | s1  (x9)
 *   0x48   | a0  (x10)
 *   0x50   | a1  (x11)
 *   0x58   | a2  (x12)
 *   0x60   | a3  (x13)
 *   0x68   | a4  (x14)
 *   0x70   | a5  (x15)
 *   0x78   | a6  (x16)
 *   0x80   | a7  (x17)
 *   0x88   | s2  (x18)
 *   0x90   | s3  (x19)
 *   0x98   | s4  (x20)
 *   0xA0   | s5  (x21)
 *   0xA8   | s6  (x22)
 *   0xB0   | s7  (x23)
 *   0xB8   | s8  (x24)
 *   0xC0   | s9  (x25)
 *   0xC8   | s10 (x26)
 *   0xD0   | s11 (x27)
 *   0xD8   | t3  (x28)
 *   0xE0   | t4  (x29)
 *   0xE8   | t5  (x30)
 *   0xF0   | t6  (x31)
 *   0xF8   | sepc
 *   0x100  | sstatus
 */

.section .text.trap
.align 4
.global _trap_vector

/**
 * Trap entry point
 *
 * sscratch holds a pointer to this hart's TrapContext (set by install_for_hart).
 *
 * Stack discipline:
 *   After saving all registers we restore sp to the original kernel stack
 *   (sscratch still holds original_sp at that point) and keep the TrapContext
 *   pointer in s1 (callee-saved).  This gives _trap_handler_rust a proper
 *   stack frame instead of writing into the TrapContext.
 */
_trap_vector:
    # Swap sp with sscratch.
    # Result: sp = TrapContext address, sscratch = original sp
    csrrw sp, sscratch, sp

    # ── Save all GPRs ──────────────────────────────────────────────────────
    sd x1,  0x00(sp)   # ra
    # x2 (sp) saved below from sscratch
    sd x3,  0x10(sp)   # gp
    sd x4,  0x18(sp)   # tp
    sd x5,  0x20(sp)   # t0
    sd x6,  0x28(sp)   # t1
    sd x7,  0x30(sp)   # t2
    sd x8,  0x38(sp)   # s0
    sd x9,  0x40(sp)   # s1
    sd x10, 0x48(sp)   # a0
    sd x11, 0x50(sp)   # a1
    sd x12, 0x58(sp)   # a2
    sd x13, 0x60(sp)   # a3
    sd x14, 0x68(sp)   # a4
    sd x15, 0x70(sp)   # a5
    sd x16, 0x78(sp)   # a6
    sd x17, 0x80(sp)   # a7
    sd x18, 0x88(sp)   # s2
    sd x19, 0x90(sp)   # s3
    sd x20, 0x98(sp)   # s4
    sd x21, 0xA0(sp)   # s5
    sd x22, 0xA8(sp)   # s6
    sd x23, 0xB0(sp)   # s7
    sd x24, 0xB8(sp)   # s8
    sd x25, 0xC0(sp)   # s9
    sd x26, 0xC8(sp)   # s10
    sd x27, 0xD0(sp)   # s11
    sd x28, 0xD8(sp)   # t3
    sd x29, 0xE0(sp)   # t4
    sd x30, 0xE8(sp)   # t5
    sd x31, 0xF0(sp)   # t6

    # Save original sp (still in sscratch)
    csrr t0, sscratch
    sd t0, 0x08(sp)

    # Save CSRs
    csrr t0, sepc
    sd t0, 0xF8(sp)
    csrr t0, sstatus
    sd t0, 0x100(sp)

    # ── Set up proper kernel stack for Rust handler ────────────────────────
    # s1 = TrapContext pointer (s1 already saved at 0x40(sp))
    # sscratch still holds original_sp — use it to restore a real stack.
    mv   s1, sp
    csrr sp, sscratch   # sp = original kernel stack

    # Call Rust trap handler with TrapContext pointer
    mv   a0, s1
    call _trap_handler_rust

    # Rust handler returned — restore sp to TrapContext
    mv   sp, s1

    # ── Restore CSRs ──────────────────────────────────────────────────────
    ld t0, 0x100(sp)
    csrw sstatus, t0

    ld t0, 0xF8(sp)
    csrw sepc, t0

    # ── Restore GPRs ──────────────────────────────────────────────────────
    ld x1,  0x00(sp)   # ra
    # sp restored last
    ld x3,  0x10(sp)   # gp
    ld x4,  0x18(sp)   # tp
    ld x5,  0x20(sp)   # t0
    ld x6,  0x28(sp)   # t1
    ld x7,  0x30(sp)   # t2
    ld x8,  0x38(sp)   # s0
    ld x9,  0x40(sp)   # s1
    ld x10, 0x48(sp)   # a0
    ld x11, 0x50(sp)   # a1
    ld x12, 0x58(sp)   # a2
    ld x13, 0x60(sp)   # a3
    ld x14, 0x68(sp)   # a4
    ld x15, 0x70(sp)   # a5
    ld x16, 0x78(sp)   # a6
    ld x17, 0x80(sp)   # a7
    ld x18, 0x88(sp)   # s2
    ld x19, 0x90(sp)   # s3
    ld x20, 0x98(sp)   # s4
    ld x21, 0xA0(sp)   # s5
    ld x22, 0xA8(sp)   # s6
    ld x23, 0xB0(sp)   # s7
    ld x24, 0xB8(sp)   # s8
    ld x25, 0xC0(sp)   # s9
    ld x26, 0xC8(sp)   # s10
    ld x27, 0xD0(sp)   # s11
    ld x28, 0xD8(sp)   # t3
    ld x29, 0xE0(sp)   # t4
    ld x30, 0xE8(sp)   # t5
    ld x31, 0xF0(sp)   # t6

    # ── Restore original sp ───────────────────────────────────────────────
    ld t0, 0x08(sp)
    csrw sscratch, t0
    csrrw sp, sscratch, sp

    sret

.global _trap_handler_rust
