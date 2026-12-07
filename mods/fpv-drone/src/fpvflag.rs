//! Our answer to the game's "is the first-person camera active?" (`IS_FIRST_PERSON_CAMERA_ACTIVE`)
//! while the mod flies the game drone.
//!
//! The game answers from the camera that actually renders, so while our script camera renders it
//! always says "no": the race script then turns its OSD and screen effect on at every Y and never
//! off. While the mod flies, our own FPV state (toggled by Y) answers instead, so the script's OSD,
//! its effect and our camera switch together.
//!
//! The command's handler starts with 13 bytes of plain instructions, then a `js rel8` (its
//! "identify yourself" path). The entry gets a 14-byte jump to [`handler`]; the copy that runs the
//! original rebuilds the `js` as a long jump, so nothing of the original is lost. The original
//! bytes are put back when the mod unloads.

use core::ffi::c_void;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicUsize, Ordering};

use noclip::__private::rt::link::game_addr;
use noclip::__private::rt::win32;

use crate::rawpad;

/// IS_FIRST_PERSON_CAMERA_ACTIVE's handler (build 1.0.2.1).
const HANDLER_RVA: u32 = 0x03CD_41A0;
/// Its first 16 bytes: push rsi; push rdi; sub rsp,28h; cmp dword [rcx+10h],0; mov rsi,rcx; js +44h; ...
const PROLOGUE: [u8; 16] = [
    0x56, 0x57, 0x48, 0x83, 0xec, 0x28, 0x83, 0x79, 0x10, 0x00, 0x48, 0x89, 0xce, 0x78, 0x44, 0x48,
];
/// The plain instructions before the `js`.
const PLAIN: usize = 13;
/// Where the `js` goes and where the original continues after it.
const JS_TARGET: u32 = HANDLER_RVA + 15 + 0x44;
const CONTINUE: u32 = HANDLER_RVA + 15;
const JMP_LEN: usize = 14;

/// The copy that runs the original (0 = not installed).
static ORIGINAL: AtomicUsize = AtomicUsize::new(0);
/// 0 not tried, 1 installed, 2 refused.
static STATE: AtomicU8 = AtomicU8::new(0);
/// The mod flies the game drone: answer with our state.
static ACTIVE: AtomicBool = AtomicBool::new(false);
/// Our FPV view is on.
static FPV: AtomicBool = AtomicBool::new(false);
/// Y was down at the last look.
static Y_HELD: AtomicBool = AtomicBool::new(false);

#[repr(C)]
struct Ctx {
    args: *mut u64,
    result: *mut u64,
    arg_count: i32,
    result_count: u32,
}

fn jmp(to: usize) -> [u8; JMP_LEN] {
    let mut b = [0u8; JMP_LEN];
    b[..6].copy_from_slice(&[0xff, 0x25, 0, 0, 0, 0]);
    b[6..].copy_from_slice(&(to as u64).to_le_bytes());
    b
}

/// Looks at Y: a new press toggles our view. Whoever looks first (the race script through the
/// command, or the mod's update) sees the toggle, so the two never disagree.
fn poll() -> bool {
    let y = rawpad::any_button(rawpad::BUTTON_Y);
    let was = Y_HELD.swap(y, Ordering::Relaxed);
    if y && !was {
        FPV.fetch_xor(true, Ordering::Relaxed);
    }
    FPV.load(Ordering::Relaxed)
}

extern "C" fn handler(ctx: *mut Ctx) {
    // SAFETY: the game passes a command context; we only read its counts and write one result.
    unsafe {
        if ACTIVE.load(Ordering::Relaxed) && (*ctx).arg_count >= 0 && !(*ctx).result.is_null() {
            // the race script asks on the Y press and expects the view from BEFORE the switch (the
            // game switches after it): while Y is still down, answer the previous view
            let fpv = poll();
            let answer = if Y_HELD.load(Ordering::Relaxed) { !fpv } else { fpv };
            *(*ctx).result = answer as u64;
            return;
        }
        let f: extern "C" fn(*mut Ctx) = core::mem::transmute(ORIGINAL.load(Ordering::Acquire));
        f(ctx);
    }
}

/// Puts our handler in place (once). `false` when the game's code isn't the expected one.
pub fn install() -> bool {
    match STATE.load(Ordering::Relaxed) {
        1 => return true,
        2 => return false,
        _ => {}
    }
    let ok = unsafe { try_install() };
    STATE.store(if ok { 1 } else { 2 }, Ordering::Relaxed);
    if ok {
        noclip::log!("noclip fpv drone: first-person answer hooked");
    } else {
        noclip::log!("noclip fpv drone: first-person command not as expected (another game build?); not hooked");
    }
    ok
}

unsafe fn try_install() -> bool {
    let Some(api) = win32::api() else { return false };
    let target = game_addr(HANDLER_RVA);
    let actual = core::slice::from_raw_parts(target as *const u8, PROLOGUE.len());
    if actual != PROLOGUE {
        return false;
    }
    // the copy: 13 plain bytes; jns over; jmp JS_TARGET; jmp CONTINUE
    let page = (api.virtual_alloc)(core::ptr::null(), 4096, win32::MEM_COMMIT | win32::MEM_RESERVE, win32::PAGE_READWRITE) as *mut u8;
    if page.is_null() {
        return false;
    }
    let mut code = [0xccu8; PLAIN + 2 + 2 * JMP_LEN];
    code[..PLAIN].copy_from_slice(&PROLOGUE[..PLAIN]);
    code[PLAIN] = 0x79; // jns
    code[PLAIN + 1] = JMP_LEN as u8;
    code[PLAIN + 2..PLAIN + 2 + JMP_LEN].copy_from_slice(&jmp(game_addr(JS_TARGET)));
    code[PLAIN + 2 + JMP_LEN..].copy_from_slice(&jmp(game_addr(CONTINUE)));
    core::ptr::copy_nonoverlapping(code.as_ptr(), page, code.len());
    let mut old = 0u32;
    if (api.virtual_protect)(page as *const c_void, 4096, win32::PAGE_EXECUTE_READ, &mut old) == 0 {
        (api.virtual_free)(page.cast(), 0, win32::MEM_RELEASE);
        return false;
    }
    (api.flush_instruction_cache)((api.get_current_process)(), page as *const c_void, 4096);
    ORIGINAL.store(page as usize, Ordering::Release);
    write_code(target, &jmp(handler as *const () as usize))
}

unsafe fn write_code(at: usize, bytes: &[u8]) -> bool {
    let Some(api) = win32::api() else { return false };
    let mut old = 0u32;
    if (api.virtual_protect)(at as *const c_void, bytes.len(), win32::PAGE_EXECUTE_READWRITE, &mut old) == 0 {
        return false;
    }
    core::ptr::copy_nonoverlapping(bytes.as_ptr(), at as *mut u8, bytes.len());
    let mut unused = 0u32;
    (api.virtual_protect)(at as *const c_void, bytes.len(), old, &mut unused);
    (api.flush_instruction_cache)((api.get_current_process)(), at as *const c_void, bytes.len());
    true
}

/// Puts the game's own bytes back (when the mod unloads).
pub fn uninstall() {
    if STATE.load(Ordering::Relaxed) != 1 {
        return;
    }
    ACTIVE.store(false, Ordering::Relaxed);
    // SAFETY: restores the exact bytes checked at install time.
    if unsafe { write_code(game_addr(HANDLER_RVA), &PROLOGUE[..JMP_LEN]) } {
        STATE.store(0, Ordering::Relaxed);
        noclip::log!("noclip fpv drone: first-person answer unhooked");
    }
}

/// Starts (or stops) answering with our state; starting resets our view to `fpv`.
pub fn set_active(on: bool, fpv: bool) {
    if on {
        FPV.store(fpv, Ordering::Relaxed);
        Y_HELD.store(rawpad::any_button(rawpad::BUTTON_Y), Ordering::Relaxed);
    }
    ACTIVE.store(on, Ordering::Relaxed);
}

/// Our FPV view, after a look at Y.
pub fn fpv() -> bool {
    poll()
}
