//! Keeps the game from taking the screen back from the drone camera.
//!
//! While the drone is armed, the game sometimes stops the script cameras by itself (some of its
//! own scripts hand the screen back as they clean up), which cut to the character for a few
//! frames. This detours the game's `camBaseDirector::StopRendering` (the function the camera
//! commands use, verified for this build in VIper's layout table): while the drone is armed, a
//! stop asked of the script camera director is ignored. The mod lifts the guard before it gives
//! the screen back itself (disarm). Other directors, and every call while disarmed, go through
//! untouched.

use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

/// The script camera director being protected (0: none, the guard is off).
static GUARDED: AtomicUsize = AtomicUsize::new(0);
#[allow(dead_code)]
/// The original function (the detour's trampoline).
static ORIGINAL: AtomicUsize = AtomicUsize::new(0);
/// How many stops were ignored (read by the update for the log).
pub static BLOCKED: AtomicU32 = AtomicU32::new(0);
/// The blend (ms) of the last ignored stop.
pub static LAST_BLEND: AtomicU32 = AtomicU32::new(0);

#[cfg(all(target_os = "windows", target_arch = "x86_64", not(test)))]
mod imp {
    use super::*;
    use alloc::string::String;
    use core::ffi::c_void;
    use noclip::__private::rt::{engine, layout::game as g};

    /// `push r15; push r14; push rsi; push rdi; push rbp; push rbx; sub rsp, 0x28; test edx, edx`:
    /// 14 bytes of whole, position-independent instructions (the `jnz` after them is relative,
    /// so it stays in place; the trampoline's jump back keeps the flags `test` set).
    const PROLOGUE_LEN: usize = 14;

    unsafe extern "system" fn stop_rendering(dir: usize, blend_ms: u32, flag: u8) {
        let guarded = GUARDED.load(Ordering::Acquire);
        if guarded != 0 && dir == guarded {
            BLOCKED.fetch_add(1, Ordering::Relaxed);
            LAST_BLEND.store(blend_ms, Ordering::Relaxed);
            return;
        }
        let orig = ORIGINAL.load(Ordering::Acquire);
        if orig != 0 {
            let f: unsafe extern "system" fn(usize, u32, u8) = core::mem::transmute(orig);
            f(dir, blend_ms, flag);
        }
    }

    /// Installs the detour (once per game run). `Ok(true)` when installed by this call.
    pub fn install() -> Result<bool, String> {
        if ORIGINAL.load(Ordering::Acquire) != 0 {
            return Ok(false);
        }
        let site = g::CAM_DIRECTOR_STOP_RENDERING;
        if site.rva == 0 || site.bytes.len() < PROLOGUE_LEN {
            return Err(String::from("StopRendering is not known for this build"));
        }
        let base = noclip::hooks::game_base();
        if base == 0 {
            return Err(String::from("the game image is not linked"));
        }
        // SAFETY: the game image is mapped (base from the link), the prologue bytes come from
        // VIper's verified layout and are whole position-independent instructions, and
        // `stop_rendering` lives as long as this DLL (never unmapped while the game runs).
        let r = unsafe {
            noclip::hooks::detour_prologue(
                base,
                noclip::hooks::game_size(),
                site.rva,
                &site.bytes[..PROLOGUE_LEN],
                stop_rendering as *const c_void,
                Some(&ORIGINAL),
            )
        }?;
        if r.is_none() {
            return Err(String::from("StopRendering is already redirected by something else"));
        }
        Ok(true)
    }

    pub fn director() -> usize {
        engine::cam_director()
    }

    pub fn installed() -> bool {
        ORIGINAL.load(Ordering::Acquire) != 0
    }
}

#[cfg(not(all(target_os = "windows", target_arch = "x86_64", not(test))))]
mod imp {
    use alloc::string::String;
    pub fn install() -> Result<bool, String> {
        Ok(false)
    }
    pub fn director() -> usize {
        0
    }
    pub fn installed() -> bool {
        false
    }
}

pub use imp::install;

/// Turns the guard on (the drone camera is on screen) or off (before the mod stops it itself).
pub fn protect(on: bool) {
    let dir = if on && imp::installed() { imp::director() } else { 0 };
    GUARDED.store(dir, Ordering::Release);
}
