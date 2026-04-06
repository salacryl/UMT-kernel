//! Trap and exception handling module
//!
//! This module provides a trait-based, overridable trap handling system.
//! It can be completely disabled at compile time via the `trap-handling` feature flag.
//!
//! # Architecture
//!
//! - **TrapHandler trait**: Define custom trap behavior
//! - **DefaultTrapHandler**: Built-in handler with verbose diagnostics
//! - **TrapManager**: Manages trap contexts and handler installation
//! - **Assembly handler**: Low-level save/restore in `asm.S`
//!
//! # Multi-Hart Support
//!
//! Each hart gets its own TrapContext for isolation.
//! The sscratch CSR points to the hart's dedicated context.
//!
//! # Usage
//!
//! ```rust,ignore
//! use trap::*;
//!
//! static mut TRAP_MGR: TrapManager<DefaultTrapHandler> =
//!     TrapManager::new(DefaultTrapHandler);
//!
//! unsafe {
//!     TRAP_MGR.install_for_hart(hartid);
//! }
//! ```

pub mod context;
pub mod csr;
pub mod handler;

pub use context::TrapContext;
pub use handler::{DefaultTrapHandler, TestTrapHandler, TrapAction, TrapHandler};

use csr::{write_sscratch, write_stvec};

/// Maximum number of harts supported
///
/// This can be configured based on the target platform.
/// QEMU virt machine typically supports up to 8 harts.
pub const MAX_HARTS: usize = 8;

/// Trap manager with static handler dispatch
///
/// This structure manages trap contexts for all harts and provides
/// a type-safe way to install trap handlers.
///
/// The handler type `H` is determined at compile time, enabling
/// zero-cost abstraction through static dispatch.
pub struct TrapManager<H: TrapHandler> {
    handler: H,
    contexts: [TrapContext; MAX_HARTS],
}

impl<H: TrapHandler> TrapManager<H> {
    /// Create a new trap manager with the given handler
    ///
    /// This is `const fn` to allow static initialization.
    pub const fn new(handler: H) -> Self {
        Self {
            handler,
            contexts: [TrapContext::zero(); MAX_HARTS],
        }
    }

    /// Install trap handling for a specific hart
    ///
    /// This configures the trap vector and sscratch CSR for the given hart.
    ///
    /// # Safety
    ///
    /// - Must be called exactly once per hart during initialization
    /// - The `hartid` must be less than MAX_HARTS
    /// - The TrapManager must have a static lifetime
    /// - Must be called before enabling interrupts
    ///
    /// # Panics
    ///
    /// Panics if `hartid >= MAX_HARTS`
    pub unsafe fn install_for_hart(&mut self, hartid: usize) {
        assert!(
            hartid < MAX_HARTS,
            "hartid {} exceeds MAX_HARTS ({})",
            hartid,
            MAX_HARTS
        );

        // Set trap vector to point to assembly handler
        write_stvec(_trap_vector as usize);

        // Set sscratch to point to this hart's TrapContext
        let ctx_ptr = &mut self.contexts[hartid] as *mut TrapContext;
        write_sscratch(ctx_ptr as usize);

        // Store handler reference as trait object for dynamic dispatch
        // SAFETY: The TrapManager must be static (verified by caller requirement).
        // We transmute to 'static because Rust can't prove the lifetime.
        let handler_ref: &'static dyn TrapHandler =
            core::mem::transmute(&self.handler as &dyn TrapHandler);
        HANDLER_PTR = Some(handler_ref);
    }

    /// Get a reference to the trap handler
    pub fn handler(&self) -> &H {
        &self.handler
    }

    /// Get a reference to a hart's trap context
    ///
    /// # Panics
    ///
    /// Panics if `hartid >= MAX_HARTS`
    pub fn context(&self, hartid: usize) -> &TrapContext {
        assert!(hartid < MAX_HARTS);
        &self.contexts[hartid]
    }

    /// Get a mutable reference to a hart's trap context
    ///
    /// # Safety
    ///
    /// The caller must ensure no concurrent access to this context
    pub unsafe fn context_mut(&mut self, hartid: usize) -> &mut TrapContext {
        assert!(hartid < MAX_HARTS);
        &mut self.contexts[hartid]
    }
}

// ═════════════════════════════════════════════════
// Global handler pointer (for assembly callback)
// ═════════════════════════════════════════════════

/// Global pointer to the active trap handler (as trait object)
///
/// This is set by `install_for_hart()` and accessed by `_trap_handler_rust`.
/// We use a trait object for dynamic dispatch, allowing different handler types.
static mut HANDLER_PTR: Option<&'static dyn TrapHandler> = None;

// ═════════════════════════════════════════════════
// Assembly integration
// ═════════════════════════════════════════════════

// Include assembly trap handler directly via global_asm
core::arch::global_asm!(include_str!("asm.S"));

extern "C" {
    /// Assembly trap vector entry point
    ///
    /// This symbol is defined in `asm.S` and must be aligned to 4 bytes.
    fn _trap_vector();
}

/// Rust trap handler called from assembly
///
/// This is the bridge between the assembly handler and the Rust trait implementation.
///
/// # Safety
///
/// This function is only called from the assembly trap handler with a valid
/// TrapContext pointer. It must not be called directly from Rust code.
#[no_mangle]
unsafe extern "C" fn _trap_handler_rust(ctx: *mut TrapContext) {
    // Dereference the context pointer
    let ctx = &mut *ctx;

    // Get the handler as trait object for dynamic dispatch
    let handler = match HANDLER_PTR {
        Some(h) => h,
        None => {
            // No handler installed - this should never happen
            panic_no_handler(ctx);
        }
    };

    // Determine if this is an interrupt or exception and call appropriate handler
    #[cfg(feature = "metrics")]
    crate::metrics::inc(crate::metrics::Counter::Traps);

    let action = if ctx.is_interrupt() {
        handler.handle_interrupt(ctx)
    } else {
        handler.handle_exception(ctx)
    };

    // Apply the action
    match action {
        TrapAction::Resume => {
            // sepc is already set correctly, just return
        }
        TrapAction::ResumeNext => {
            // Advance sepc by 4 bytes (one instruction)
            ctx.sepc += 4;
        }
        TrapAction::Terminate => {
            // Halt the hart
            loop {
                core::arch::asm!("wfi");
            }
        }
    }
}

/// Panic handler for when no trap handler is installed
///
/// This should never be called if the TrapManager is used correctly.
fn panic_no_handler(_ctx: &TrapContext) -> ! {
    // We can't use sbi_puts here because it might not be available
    // Just halt the hart
    loop {
        unsafe {
            core::arch::asm!("wfi");
        }
    }
}
