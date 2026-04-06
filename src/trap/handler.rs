//! Trap handler trait and default implementation

use super::context::TrapContext;
use super::csr::*;

// Import SBI functions from root crate
// These are defined in main.rs and made available via #[no_mangle]
#[allow(improper_ctypes)]
extern "C" {
    fn sbi_puts(s: &str);
    fn sbi_put_hex(val: usize);
}

/// Action to take after handling a trap
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrapAction {
    /// Resume execution at sepc (same instruction)
    Resume,
    /// Resume execution at sepc + 4 (next instruction)
    ResumeNext,
    /// Terminate execution (infinite loop)
    Terminate,
}

/// Advance sepc past the current instruction, respecting compressed (2-byte) instructions.
///
/// RISC-V C extension: instructions with bits[1:0] != 0b11 are 2 bytes,
/// all others are 4 bytes.
#[inline(always)]
fn skip_insn(ctx: &mut TrapContext) {
    let lo: u16 = unsafe { (ctx.sepc as *const u16).read_volatile() };
    ctx.sepc += if lo & 0x3 == 0x3 { 4 } else { 2 };
}

/// Trait for handling traps and exceptions
///
/// Implementors can override specific trap handlers to customize behavior.
/// This trait uses `Sync` to ensure it's safe to share across harts.
pub trait TrapHandler: Sync {
    /// Main exception dispatcher
    ///
    /// Called when a synchronous exception occurs.
    /// The default implementation dispatches to specific handlers based on scause.
    fn handle_exception(&self, ctx: &mut TrapContext) -> TrapAction {
        let scause = ctx.scause();
        match scause.code {
            INSTRUCTION_ADDRESS_MISALIGNED => self.on_instruction_address_misaligned(ctx),
            INSTRUCTION_ACCESS_FAULT => self.on_instruction_access_fault(ctx),
            ILLEGAL_INSTRUCTION => self.on_illegal_instruction(ctx),
            BREAKPOINT => self.on_breakpoint(ctx),
            LOAD_ADDRESS_MISALIGNED => self.on_load_address_misaligned(ctx),
            LOAD_ACCESS_FAULT => self.on_load_access_fault(ctx),
            STORE_AMO_ADDRESS_MISALIGNED => self.on_store_address_misaligned(ctx),
            STORE_AMO_ACCESS_FAULT => self.on_store_access_fault(ctx),
            ECALL_FROM_UMODE => self.on_ecall_from_user(ctx),
            ECALL_FROM_SMODE => self.on_ecall_from_supervisor(ctx),
            INSTRUCTION_PAGE_FAULT => self.on_instruction_page_fault(ctx),
            LOAD_PAGE_FAULT => self.on_load_page_fault(ctx),
            STORE_AMO_PAGE_FAULT => self.on_store_page_fault(ctx),
            _ => self.on_unknown_exception(ctx),
        }
    }

    /// Main interrupt dispatcher
    ///
    /// Called when an interrupt occurs.
    /// The default implementation dispatches to specific handlers based on scause.
    fn handle_interrupt(&self, ctx: &mut TrapContext) -> TrapAction {
        let scause = ctx.scause();
        match scause.code {
            SUPERVISOR_SOFTWARE_INTERRUPT => self.on_software_interrupt(ctx),
            SUPERVISOR_TIMER_INTERRUPT => self.on_timer_interrupt(ctx),
            SUPERVISOR_EXTERNAL_INTERRUPT => self.on_external_interrupt(ctx),
            _ => self.on_unknown_interrupt(ctx),
        }
    }

    // ─────────────────────────────────────────────
    // Exception handlers (override points)
    // ─────────────────────────────────────────────

    fn on_instruction_address_misaligned(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_instruction_access_fault(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_illegal_instruction(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_breakpoint(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_load_address_misaligned(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_load_access_fault(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_store_address_misaligned(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_store_access_fault(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_ecall_from_user(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_ecall_from_supervisor(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_instruction_page_fault(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_load_page_fault(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_store_page_fault(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_unknown_exception(&self, ctx: &mut TrapContext) -> TrapAction;

    // ─────────────────────────────────────────────
    // Interrupt handlers (override points)
    // ─────────────────────────────────────────────

    fn on_software_interrupt(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_timer_interrupt(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_external_interrupt(&self, ctx: &mut TrapContext) -> TrapAction;
    fn on_unknown_interrupt(&self, ctx: &mut TrapContext) -> TrapAction;
}

// ═════════════════════════════════════════════════
// Default Trap Handler Implementation
// ═════════════════════════════════════════════════

/// Default trap handler with verbose diagnostics
///
/// This handler prints detailed information about traps including:
/// - Trap type and cause
/// - Exception PC (sepc)
/// - Trap value (stval) - faulting address for memory errors
/// - Key register values (ra, sp)
///
/// Most traps terminate execution by default.
pub struct DefaultTrapHandler;

impl DefaultTrapHandler {
    /// Handle a page fault without terminating the kernel.
    ///
    /// Logs a warning, records the fault in `crate::fault`, skips the
    /// faulting instruction and resumes — "kein Signal ist fatal".
    #[cfg(feature = "fault-recovery")]
    fn recover_page_fault(
        &self,
        kind: crate::fault::FaultKind,
        label: &str,
        ctx: &mut TrapContext,
    ) -> TrapAction {
        let va = read_stval();
        unsafe {
            sbi_puts("[WARN] ");
            sbi_puts(label);
            sbi_puts(" page fault: VA=0x");
            sbi_put_hex(va);
            sbi_puts(" PC=0x");
            sbi_put_hex(ctx.sepc);
            sbi_puts(" — recovered (fault-recovery)\n");
        }
        crate::fault::record(kind, va, ctx.sepc);
        skip_insn(ctx);
        TrapAction::Resume
    }

    /// Print a trap header with type information
    fn print_trap_header(&self, name: &str, ctx: &TrapContext) {
        unsafe {
            sbi_puts("\n=== ");
            sbi_puts(name);
            sbi_puts(" ===\n");
            sbi_puts("sepc:    0x");
            sbi_put_hex(ctx.sepc);
            sbi_puts("\n");
            sbi_puts("stval:   0x");
            sbi_put_hex(read_stval());
            sbi_puts("\n");
            sbi_puts("scause:  0x");
            sbi_put_hex(read_scause());
            sbi_puts("\n");
        }
    }

    /// Print key register values for debugging
    fn print_registers(&self, ctx: &TrapContext) {
        unsafe {
            sbi_puts("ra:      0x");
            sbi_put_hex(ctx.ra);
            sbi_puts("\n");
            sbi_puts("sp:      0x");
            sbi_put_hex(ctx.sp);
            sbi_puts("\n");
            sbi_puts("a0:      0x");
            sbi_put_hex(ctx.a0);
            sbi_puts("\n");
            sbi_puts("a1:      0x");
            sbi_put_hex(ctx.a1);
            sbi_puts("\n");
        }
    }

    /// Terminate with diagnostic output
    fn terminate_with_info(&self, name: &str, ctx: &TrapContext) -> TrapAction {
        self.print_trap_header(name, ctx);
        self.print_registers(ctx);
        unsafe {
            sbi_puts("\nKernel halted.\n");
        }
        TrapAction::Terminate
    }
}

impl TrapHandler for DefaultTrapHandler {
    fn on_instruction_address_misaligned(&self, ctx: &mut TrapContext) -> TrapAction {
        self.terminate_with_info("Instruction Address Misaligned", ctx)
    }

    fn on_instruction_access_fault(&self, ctx: &mut TrapContext) -> TrapAction {
        self.terminate_with_info("Instruction Access Fault", ctx)
    }

    fn on_illegal_instruction(&self, ctx: &mut TrapContext) -> TrapAction {
        self.terminate_with_info("Illegal Instruction", ctx)
    }

    fn on_breakpoint(&self, ctx: &mut TrapContext) -> TrapAction {
        self.print_trap_header("Breakpoint", ctx);
        unsafe {
            sbi_puts("Continuing...\n");
        }
        // Skip the ebreak instruction (advance by 4 bytes)
        skip_insn(ctx);
        TrapAction::Resume
    }

    fn on_load_address_misaligned(&self, ctx: &mut TrapContext) -> TrapAction {
        self.terminate_with_info("Load Address Misaligned", ctx)
    }

    fn on_load_access_fault(&self, ctx: &mut TrapContext) -> TrapAction {
        self.terminate_with_info("Load Access Fault", ctx)
    }

    fn on_store_address_misaligned(&self, ctx: &mut TrapContext) -> TrapAction {
        self.terminate_with_info("Store Address Misaligned", ctx)
    }

    fn on_store_access_fault(&self, ctx: &mut TrapContext) -> TrapAction {
        self.terminate_with_info("Store Access Fault", ctx)
    }

    fn on_ecall_from_user(&self, ctx: &mut TrapContext) -> TrapAction {
        self.print_trap_header("Ecall from U-Mode", ctx);
        self.print_registers(ctx);
        unsafe {
            sbi_puts("Note: No syscall handler installed\n");
        }
        TrapAction::Terminate
    }

    fn on_ecall_from_supervisor(&self, ctx: &mut TrapContext) -> TrapAction {
        // This shouldn't normally happen - kernel ecalls go to M-mode (SBI)
        self.terminate_with_info("Ecall from S-Mode", ctx)
    }

    fn on_instruction_page_fault(&self, ctx: &mut TrapContext) -> TrapAction {
        #[cfg(feature = "fault-recovery")]
        {
            return self.recover_page_fault(
                crate::fault::FaultKind::Instruction,
                "instruction",
                ctx,
            );
        }
        #[cfg(not(feature = "fault-recovery"))]
        self.terminate_with_info("Instruction Page Fault", ctx)
    }

    fn on_load_page_fault(&self, ctx: &mut TrapContext) -> TrapAction {
        #[cfg(feature = "fault-recovery")]
        {
            return self.recover_page_fault(crate::fault::FaultKind::Load, "load", ctx);
        }
        #[cfg(not(feature = "fault-recovery"))]
        self.terminate_with_info("Load Page Fault", ctx)
    }

    fn on_store_page_fault(&self, ctx: &mut TrapContext) -> TrapAction {
        #[cfg(feature = "fault-recovery")]
        {
            return self.recover_page_fault(crate::fault::FaultKind::Store, "store", ctx);
        }
        #[cfg(not(feature = "fault-recovery"))]
        self.terminate_with_info("Store Page Fault", ctx)
    }

    fn on_unknown_exception(&self, ctx: &mut TrapContext) -> TrapAction {
        unsafe {
            sbi_puts("\n=== Unknown Exception ===\n");
            sbi_puts("scause:  0x");
            sbi_put_hex(read_scause());
            sbi_puts(" (code: ");
            sbi_put_hex(ctx.scause_code());
            sbi_puts(")\n");
        }
        self.terminate_with_info("Unknown Exception", ctx)
    }

    // ─────────────────────────────────────────────
    // Interrupt Handlers
    // ─────────────────────────────────────────────

    fn on_software_interrupt(&self, _ctx: &mut TrapContext) -> TrapAction {
        unsafe {
            sbi_puts("[Software Interrupt]\n");
        }
        // Clear the interrupt (implementation depends on interrupt controller)
        // For now, just acknowledge and resume
        TrapAction::Resume
    }

    fn on_timer_interrupt(&self, _ctx: &mut TrapContext) -> TrapAction {
        unsafe {
            sbi_puts("[Timer Interrupt]\n");
        }
        // Clear timer interrupt by setting next timer to far future
        // This uses SBI TIME extension (EID=0x54494D45 "TIME", FID=0)
        unsafe {
            core::arch::asm!(
                "li a7, 0x54494D45",  // TIME extension
                "li a6, 0",            // set_timer function
                "li a0, -1",           // timer value = u64::MAX (disable)
                "ecall",
                out("a0") _,
                out("a6") _,
                out("a7") _,
            );
        }
        TrapAction::Resume
    }

    fn on_external_interrupt(&self, _ctx: &mut TrapContext) -> TrapAction {
        unsafe {
            sbi_puts("[External Interrupt]\n");
        }
        // External interrupt handling depends on platform interrupt controller (PLIC)
        // For now, just acknowledge
        TrapAction::Resume
    }

    fn on_unknown_interrupt(&self, ctx: &mut TrapContext) -> TrapAction {
        unsafe {
            sbi_puts("\n=== Unknown Interrupt ===\n");
            sbi_puts("scause:  0x");
            sbi_put_hex(read_scause());
            sbi_puts(" (code: ");
            sbi_put_hex(ctx.scause_code());
            sbi_puts(")\n");
        }
        TrapAction::Resume
    }
}

// ═════════════════════════════════════════════════
// Test Trap Handler (for self-diagnosis)
// ═════════════════════════════════════════════════

/// Trap handler for testing that doesn't terminate
///
/// This handler catches traps and resumes execution without printing
/// diagnostic info. It's designed for self-diagnosis mode where we
/// intentionally trigger traps to test the system.
pub struct TestTrapHandler;

impl TrapHandler for TestTrapHandler {
    fn on_illegal_instruction(&self, ctx: &mut TrapContext) -> TrapAction {
        // Skip the illegal instruction (advance by 4 bytes)
        skip_insn(ctx);
        TrapAction::Resume
    }

    fn on_breakpoint(&self, ctx: &mut TrapContext) -> TrapAction {
        // Skip the ebreak instruction
        skip_insn(ctx);
        TrapAction::Resume
    }

    fn on_load_address_misaligned(&self, ctx: &mut TrapContext) -> TrapAction {
        // Skip past the faulting instruction
        skip_insn(ctx);
        TrapAction::Resume
    }

    fn on_store_address_misaligned(&self, ctx: &mut TrapContext) -> TrapAction {
        // Skip past the faulting instruction
        skip_insn(ctx);
        TrapAction::Resume
    }

    fn on_instruction_address_misaligned(&self, ctx: &mut TrapContext) -> TrapAction {
        skip_insn(ctx);
        TrapAction::Resume
    }

    fn on_instruction_access_fault(&self, ctx: &mut TrapContext) -> TrapAction {
        skip_insn(ctx);
        TrapAction::Resume
    }

    fn on_load_access_fault(&self, ctx: &mut TrapContext) -> TrapAction {
        #[cfg(feature = "fault-recovery")]
        crate::fault::record(crate::fault::FaultKind::AccessLoad, read_stval(), ctx.sepc);
        skip_insn(ctx);
        TrapAction::Resume
    }

    fn on_store_access_fault(&self, ctx: &mut TrapContext) -> TrapAction {
        #[cfg(feature = "fault-recovery")]
        crate::fault::record(crate::fault::FaultKind::AccessStore, read_stval(), ctx.sepc);
        skip_insn(ctx);
        TrapAction::Resume
    }

    fn on_ecall_from_user(&self, ctx: &mut TrapContext) -> TrapAction {
        skip_insn(ctx);
        TrapAction::Resume
    }

    fn on_ecall_from_supervisor(&self, ctx: &mut TrapContext) -> TrapAction {
        skip_insn(ctx);
        TrapAction::Resume
    }

    fn on_instruction_page_fault(&self, ctx: &mut TrapContext) -> TrapAction {
        #[cfg(feature = "fault-recovery")]
        crate::fault::record(crate::fault::FaultKind::Instruction, read_stval(), ctx.sepc);
        skip_insn(ctx);
        TrapAction::Resume
    }

    fn on_load_page_fault(&self, ctx: &mut TrapContext) -> TrapAction {
        #[cfg(feature = "fault-recovery")]
        crate::fault::record(crate::fault::FaultKind::Load, read_stval(), ctx.sepc);
        skip_insn(ctx);
        TrapAction::Resume
    }

    fn on_store_page_fault(&self, ctx: &mut TrapContext) -> TrapAction {
        #[cfg(feature = "fault-recovery")]
        crate::fault::record(crate::fault::FaultKind::Store, read_stval(), ctx.sepc);
        skip_insn(ctx);
        TrapAction::Resume
    }

    fn on_unknown_exception(&self, ctx: &mut TrapContext) -> TrapAction {
        skip_insn(ctx);
        TrapAction::Resume
    }

    fn on_software_interrupt(&self, _ctx: &mut TrapContext) -> TrapAction {
        TrapAction::Resume
    }

    fn on_timer_interrupt(&self, _ctx: &mut TrapContext) -> TrapAction {
        // Clear timer interrupt
        unsafe {
            core::arch::asm!(
                "li a7, 0x54494D45",  // TIME extension
                "li a6, 0",            // set_timer function
                "li a0, -1",           // timer value = u64::MAX
                "ecall",
                out("a0") _,
                out("a6") _,
                out("a7") _,
            );
        }
        TrapAction::Resume
    }

    fn on_external_interrupt(&self, _ctx: &mut TrapContext) -> TrapAction {
        TrapAction::Resume
    }

    fn on_unknown_interrupt(&self, _ctx: &mut TrapContext) -> TrapAction {
        TrapAction::Resume
    }
}
