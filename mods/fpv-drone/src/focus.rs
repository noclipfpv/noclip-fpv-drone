//! Keeps the game window in front. After a flight with libfpv the character answered neither the
//! pad nor the keyboard: larp only feeds the game while its own window is the foreground one, and
//! a window of ours (libfpv's SDL helper, for instance) may take that place. This logs every change
//! of the foreground window inside the game's process and gives the place back to the game window.

use alloc::string::String;
use core::ffi::c_void;
use core::sync::atomic::{AtomicUsize, Ordering};

use noclip::host;

/// The game window (the foreground window of this process when the mod first looked).
static GAME: AtomicUsize = AtomicUsize::new(0);
/// The foreground window last seen.
static LAST: AtomicUsize = AtomicUsize::new(0);

type SetFg = unsafe extern "system" fn(*mut c_void) -> i32;
type ClassName = unsafe extern "system" fn(*mut c_void, *mut u16, i32) -> i32;

fn class_of(h: *mut c_void) -> String {
    let Some(f) = (unsafe { host::resolve_proc("user32.dll", "GetClassNameW") }) else { return String::from("?") };
    let f: ClassName = unsafe { core::mem::transmute(f) };
    let mut buf = [0u16; 128];
    let n = unsafe { f(h, buf.as_mut_ptr(), buf.len() as i32) }.max(0) as usize;
    char::decode_utf16(buf[..n.min(buf.len())].iter().copied()).map(|c| c.unwrap_or('?')).collect()
}

/// Remembers the game window, if it is in front now.
pub fn remember() {
    if GAME.load(Ordering::Relaxed) != 0 {
        return;
    }
    if let Some(h) = host::focused_window() {
        GAME.store(h as usize, Ordering::Relaxed);
        LAST.store(h as usize, Ordering::Relaxed);
        noclip::log!("noclip fpv drone: game window {:#x} ({})", h as usize, class_of(h));
    }
}

/// Logs foreground changes, and puts the game window back in front when another window of this
/// process took its place.
pub fn check() {
    let Some(api) = host::api() else { return };
    let fg = unsafe { (api.get_foreground_window)() };
    let game = GAME.load(Ordering::Relaxed);
    let last = LAST.swap(fg as usize, Ordering::Relaxed);
    if fg.is_null() || game == 0 || fg as usize == game {
        if fg as usize != last && fg as usize == game {
            noclip::log!("noclip fpv drone: the game window is in front again");
        }
        return;
    }
    let ours = host::focused_window().is_some();
    if fg as usize != last {
        if ours {
            noclip::log!("noclip fpv drone: another window of the game's process came in front: {:#x} ({}); giving the place back to the game window", fg as usize, class_of(fg));
        } else {
            noclip::log!("noclip fpv drone: another application is in front");
        }
    }
    if ours {
        if let Some(f) = unsafe { host::resolve_proc("user32.dll", "SetForegroundWindow") } {
            let f: SetFg = unsafe { core::mem::transmute(f) };
            unsafe { f(game as *mut c_void) };
        }
    }
}
