// Linker setup for the range-module firmware.
//
// Memory layout: cargo runs the linker from the workspace root, and the
// linker finds the repo-root memory.x there before any search path a build
// script adds (verified: a different memory.x in this directory had no
// effect on the image). The module therefore links with the FC's memory.x:
// code in flash bank 1 at 0x08000000, RAM in AXI SRAM at 0x24000000. That
// suits this firmware, and AXI SRAM is reachable by DMA1/DMA2 (DTCM is
// not). If the root memory.x ever moves RAM into DTCM, revisit this.

fn main() {
    let target = std::env::var("TARGET").unwrap_or_default();
    if target.starts_with("thumbv") {
        println!("cargo:rustc-link-arg-bins=--nmagic");
        println!("cargo:rustc-link-arg-bins=-Tlink.x");
        println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
    }
}
