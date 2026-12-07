//! Watches the game's own `FREEZE_ENTITY_POSITION` calls (v15).
//!
//! The race script freezes the DZY 200 in the air during the countdown and frees it at GO. While
//! the game holds the drone frozen, the mod must not move it (moving it before GO made the race
//! drop its gates). So the command's handler is detoured: every call is passed on untouched, and
//! the last value the game asked for each handle is remembered. The mod's own freezes go straight
//! to the original (see [`freeze_direct`]), so they are never mistaken for the game's.
//!
//! Same detour shape as `fpvflag`: 13 plain bytes, then a `js rel8`; the copy rebuilds the `js` as
//! a long jump. The original bytes are put back when the mod unloads.

use core::ffi::c_void;
use core::sync::atomic::{AtomicU32, AtomicU64, AtomicU8, AtomicUsize, Ordering};

use noclip::__private::rt::command::Handle;
use noclip::__private::rt::link::game_addr;
use noclip::__private::rt::win32;

/// FREEZE_ENTITY_POSITION's handler (build 1.0.2.1).
const HANDLER_RVA: u32 = 0x03C0_8A00;
/// push rsi; push rdi; sub rsp,38h; cmp dword [rcx+10h],0; mov rsi,rcx; js +39h; ...
const PROLOGUE: [u8; 16] = [
    0x56, 0x57, 0x48, 0x83, 0xec, 0x38, 0x83, 0x79, 0x10, 0x00, 0x48, 0x89, 0xce, 0x78, 0x39, 0x48,
];
const PLAIN: usize = 13;
const JS_TARGET: u32 = HANDLER_RVA + 15 + 0x39;
const CONTINUE: u32 = HANDLER_RVA + 15;
const JMP_LEN: usize = 14;

static ORIGINAL: AtomicUsize = AtomicUsize::new(0);
/// 0 not tried, 1 installed, 2 refused.
static STATE: AtomicU8 = AtomicU8::new(0);
/// The game's last call: handle (first slot), value (0/1), and a count of calls.
static LAST_HANDLE: AtomicU64 = AtomicU64::new(0);
static LAST_VALUE: AtomicU8 = AtomicU8::new(0);
pub static CALLS: AtomicU32 = AtomicU32::new(0);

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

extern "C" fn handler(ctx: *mut Ctx) {
    // SAFETY: the game passes a command context; we only read its arguments (handle in two
    // slots, the bool in the third) and then run the original.
    unsafe {
        if (*ctx).arg_count >= 3 && !(*ctx).args.is_null() {
            let a = (*ctx).args;
            let h = *a;
            let on = (*a.add(2) & 0xffff_ffff) != 0;
            LAST_HANDLE.store(h, Ordering::Relaxed);
            LAST_VALUE.store(on as u8, Ordering::Relaxed);
            CALLS.fetch_add(1, Ordering::Relaxed);
        }
        let f: extern "C" fn(*mut Ctx) = core::mem::transmute(ORIGINAL.load(Ordering::Acquire));
        f(ctx);
    }
}

pub fn installed() -> bool {
    STATE.load(Ordering::Relaxed) == 1
}

/// Puts the watch in place (once). `false` when the game's code isn't the expected one.
pub fn install() -> bool {
    match STATE.load(Ordering::Relaxed) {
        1 => return true,
        2 => return false,
        _ => {}
    }
    let ok = unsafe { try_install() };
    STATE.store(if ok { 1 } else { 2 }, Ordering::Relaxed);
    if ok {
        noclip::log!("noclip fpv drone: watching the game's FREEZE_ENTITY_POSITION (waits for the race countdown)");
    } else {
        noclip::log!("noclip fpv drone: FREEZE_ENTITY_POSITION not as expected (another game build?); countdown not watched");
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
    let page = (api.virtual_alloc)(core::ptr::null(), 4096, win32::MEM_COMMIT | win32::MEM_RESERVE, win32::PAGE_READWRITE) as *mut u8;
    if page.is_null() {
        return false;
    }
    let mut code = [0xccu8; PLAIN + 2 + 2 * JMP_LEN];
    code[..PLAIN].copy_from_slice(&PROLOGUE[..PLAIN]);
    code[PLAIN] = 0x79; // jns over the first long jump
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
    // SAFETY: restores the exact bytes checked at install time.
    if unsafe { write_code(game_addr(HANDLER_RVA), &PROLOGUE[..JMP_LEN]) } {
        STATE.store(0, Ordering::Relaxed);
    }
}

/// The original handler (for the mod's own freezes, so the watch never sees them), if installed.
pub fn original() -> Option<usize> {
    let orig = ORIGINAL.load(Ordering::Acquire);
    (orig != 0 && STATE.load(Ordering::Relaxed) == 1).then_some(orig)
}

/// The game's last freeze call: (handle first slot, frozen).
pub fn last() -> (u64, bool) {
    (LAST_HANDLE.load(Ordering::Relaxed), LAST_VALUE.load(Ordering::Relaxed) != 0)
}

/// Whether the game itself holds `h` frozen (its last call on it asked for frozen).
pub fn game_holds(h: Handle) -> bool {
    let (lh, on) = last();
    on && lh == h.0[0]
}
