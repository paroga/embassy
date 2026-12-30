//! Data cache maintenance for memory the core's DMA reads or writes.
//!
//! Cortex-M7 and Cortex-M55 cores can have a data cache, which the DMA doesn't see. The
//! operations work on whole 32-byte lines, the line size of both. While the cache is off (SCB
//! CCR.DC, which reads 0 on cores without one) they are only a barrier, and nothing on other
//! architectures.

/// Cache line size, and the alignment of what the DMA writes to.
pub(crate) const LINE: usize = 32;

#[cfg(target_arch = "arm")]
fn by_line(op: usize, ptr: *const u8, len: usize) {
    const CCR: *const u32 = 0xE000_ED14usize as _;
    // SAFETY: CCR is readable on every M-profile core, and the cache maintenance registers
    // exist where CCR.DC can be set.
    unsafe {
        // Also with the cache off: the DMA must see the writes before the register that starts it.
        core::arch::asm!("dsb sy", options(nostack, preserves_flags));
        if len == 0 || CCR.read_volatile() & (1 << 16) == 0 {
            return;
        }
        let end = ptr as usize + len;
        let mut addr = ptr as usize & !(LINE - 1);
        while addr < end {
            (op as *mut u32).write_volatile(addr as u32);
            addr += LINE;
        }
        core::arch::asm!("dsb sy", "isb", options(nostack, preserves_flags));
    }
}

/// Writes the lines covering `ptr..ptr + len` back to memory, so the DMA reads what the CPU
/// wrote.
pub(crate) fn clean(ptr: *const u8, len: usize) {
    #[cfg(target_arch = "arm")]
    by_line(0xE000_EF68, ptr, len); // DCCMVAC
    #[cfg(not(target_arch = "arm"))]
    let _ = (ptr, len);
}

/// Discards the lines covering `ptr..ptr + len`, so the CPU reads what the DMA wrote. Other
/// data in those lines is lost too.
pub(crate) fn invalidate(ptr: *const u8, len: usize) {
    #[cfg(target_arch = "arm")]
    by_line(0xE000_EF5C, ptr, len); // DCIMVAC
    #[cfg(not(target_arch = "arm"))]
    let _ = (ptr, len);
}
