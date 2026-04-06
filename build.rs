fn main() {
    // Assembly is now included via global_asm! in mod.rs
    // No need to compile separately with cc crate

    // Rebuild if assembly file changes
    println!("cargo:rerun-if-changed=src/trap/asm.S");

    // Always rebuild if build.rs changes
    println!("cargo:rerun-if-changed=build.rs");
}
