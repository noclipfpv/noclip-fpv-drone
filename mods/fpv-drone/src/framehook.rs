//! One update of the mod per game frame.
//!
//! The mod normally runs from the game's cheat-input job, which runs only ~7-30 times a second
//! under larp: the drone and the camera then move in visible steps. Game scripts call script
//! commands every frame, inside the game's script update, so a few common commands get a hook:
//! after the original has answered, the first call of each frame runs one more step of the mod
//! ([`noclip::__private::step_again`]). Only while the drone is armed and the setting is on.
//! Which command is called how often is logged, so the list can shrink to the best one.
//!
//! A handler starts with plain instructions (pushes, `sub rsp`, the `cmp dword [rcx+10h], 0`
//! argument-count check, maybe a `mov reg, rcx`), then a `js` (its "identify yourself" path). Only
//! handlers whose plain part plus the `js` is at least 14 bytes are hooked: the entry gets a 14-byte
//! jump to a small stub; the copy that runs the original rebuilds the `js` as a long jump. The
//! original bytes are put back when the mod unloads.

use core::ffi::c_void;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering};

use noclip::__private::rt::layout::game as gm;
use noclip::__private::rt::layout::Command;
use noclip::__private::rt::link::game_addr;
use noclip::__private::rt::{sys, win32};

const JMP_LEN: usize = 14;
/// Calls closer than this belong to the same frame (caps the updates at ~400 a second).
const MIN_GAP_US: u64 = 1000;
/// Bytes of a copy: plain part (< 32) + jns + 2 long jumps, rounded.
const COPY_SIZE: usize = 64;
/// Bytes of an entry stub: mov edx, imm32; mov rax, imm64; jmp rax.
const STUB_SIZE: usize = 32;

const CANDIDATES: &[&Command] = &[
    &gm::GET_GAME_TIMER,
    &gm::GET_FRAME_TIME,
    &gm::PLAYER_PED_ID,
    &gm::GET_ENTITY_COORDS,
    &gm::IS_CONTROL_PRESSED,
    &gm::IS_CONTROL_JUST_PRESSED,
    &gm::IS_CONTROL_JUST_RELEASED,
    &gm::GET_CONTROL_NORMAL,
    &gm::DISABLE_CONTROL_ACTION,
    &gm::GET_CLOCK_HOURS,
    &gm::VDIST,
    &gm::GET_ENTITY_HEALTH,
    &gm::DOES_CAM_EXIST,
    &gm::GET_GAMEPLAY_CAM_COORD,
    &gm::GET_FINAL_RENDERED_CAM_COORD,
    &gm::GET_PLAYER_VEHICLE,
];
const N: usize = CANDIDATES.len();

/// The copies that run the originals (0 = not hooked).
static ORIGINAL: [AtomicUsize; N] = [const { AtomicUsize::new(0) }; N];
/// The original first bytes of each hooked handler, to put back.
static mut SAVED: [[u8; JMP_LEN]; N] = [[0; JMP_LEN]; N];
static INSTALLED: AtomicBool = AtomicBool::new(false);
static ACTIVE: AtomicBool = AtomicBool::new(false);
static INSIDE: AtomicBool = AtomicBool::new(false);
static LAST_US: AtomicU64 = AtomicU64::new(0);
static LAST_KEY: AtomicU64 = AtomicU64::new(u64::MAX);

/// The game timer (ms), read through the copy of GET_GAME_TIMER's original; a changing
/// placeholder when that command isn't hooked (then only the time gap separates frames).
fn game_timer() -> u64 {
    let f = ORIGINAL[0].load(Ordering::Acquire);
    if f == 0 {
        return sys::now_us() / 1000;
    }
    let mut r = [0u64; 4];
    let mut ctx = Ctx { args: r.as_mut_ptr(), result: r.as_mut_ptr(), arg_count: 0, result_count: 1 };
    // SAFETY: the copy of a handler that takes no argument and writes one result slot.
    unsafe {
        let f: extern "C" fn(*mut Ctx) = core::mem::transmute(f);
        f(&mut ctx);
    }
    r[0] & 0xffff_ffff
}

/// The last per-frame step ran less than `ms` ago.
pub fn recent(ms: u64) -> bool {
    is_active() && sys::now_us().wrapping_sub(LAST_US.load(Ordering::Relaxed)) < ms * 1000
}

/// We are inside a per-frame step.
pub fn in_step() -> bool {
    INSIDE.load(Ordering::Relaxed)
}
/// Since the last [`take_stats`]: calls of each command, steps run.
static CALLS: [AtomicU32; N] = [const { AtomicU32::new(0) }; N];
static STEPS: AtomicU32 = AtomicU32::new(0);
static THREAD: AtomicU32 = AtomicU32::new(0);
static BY: AtomicUsize = AtomicUsize::new(usize::MAX);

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

extern "C" fn handler(ctx: *mut Ctx, idx: u32) {
    let i = idx as usize;
    // SAFETY: the stub for `i` exists only once ORIGINAL[i] is set.
    unsafe {
        let f: extern "C" fn(*mut Ctx) = core::mem::transmute(ORIGINAL[i].load(Ordering::Acquire));
        f(ctx);
        if !ACTIVE.load(Ordering::Relaxed) || (*ctx).arg_count < 0 {
            return;
        }
    }
    if INSIDE.load(Ordering::Relaxed) || noclip::__private::rt::command::INVOKING.load(Ordering::Relaxed) > 0 {
        return; // the mod's own calls
    }
    CALLS[i].fetch_add(1, Ordering::Relaxed);
    let now = sys::now_us();
    // the game timer moves once per frame: a new value = a new frame
    let key = game_timer();
    if key == LAST_KEY.load(Ordering::Relaxed) || now.wrapping_sub(LAST_US.load(Ordering::Relaxed)) < MIN_GAP_US || INSIDE.swap(true, Ordering::Acquire) {
        return;
    }
    LAST_KEY.store(key, Ordering::Relaxed);
    LAST_US.store(now, Ordering::Relaxed);
    if noclip::__private::step_again() {
        STEPS.fetch_add(1, Ordering::Relaxed);
        THREAD.store(sys::thread_id(), Ordering::Relaxed);
        BY.store(i, Ordering::Relaxed);
    }
    INSIDE.store(false, Ordering::Release);
}

/// Per-frame steps on or off (armed and the setting on).
pub fn set_active(on: bool) {
    ACTIVE.store(on && INSTALLED.load(Ordering::Relaxed), Ordering::Relaxed);
}

pub fn is_active() -> bool {
    ACTIVE.load(Ordering::Relaxed)
}

/// Since the last call: steps run, thread of the last step, the command that ran the last step,
/// and the busiest commands as "NAME n/s" (rates over `secs`).
pub fn take_stats(secs: f32) -> (u32, u32, &'static str, alloc::string::String) {
    let mut counts: alloc::vec::Vec<(u32, usize)> = (0..N).map(|i| (CALLS[i].swap(0, Ordering::Relaxed), i)).filter(|c| c.0 > 0).collect();
    counts.sort_by(|a, b| b.0.cmp(&a.0));
    let mut s = alloc::string::String::new();
    for (n, i) in counts.iter().take(6) {
        if !s.is_empty() {
            s.push_str(", ");
        }
        s.push_str(&alloc::format!("{} {:.0}/s", CANDIDATES[*i].name, *n as f32 / secs.max(0.001)));
    }
    if s.is_empty() {
        s.push_str("no calls");
    }
    let by = BY.load(Ordering::Relaxed);
    (STEPS.swap(0, Ordering::Relaxed), THREAD.load(Ordering::Relaxed), if by < N { CANDIDATES[by].name } else { "-" }, s)
}

/// Where the handler's `js` sits: (plain length, js length, js target rva), when the handler starts
/// with instructions that can run from anywhere.
fn decode(b: &[u8], rva: u32) -> Option<(usize, usize, u32)> {
    let mut i = 0;
    loop {
        if i > 24 {
            return None;
        }
        match b[i] {
            0x50..=0x57 => i += 1,
            0x41 if (0x50..=0x57).contains(&b[i + 1]) => i += 2,
            0x48 if b[i + 1] == 0x83 && b[i + 2] == 0xec => i += 4,
            0x48 if b[i + 1] == 0x81 && b[i + 2] == 0xec => i += 7,
            0x83 if b[i + 1] == 0x79 && b[i + 2] == 0x10 && b[i + 3] == 0x00 => {
                i += 4;
                break;
            }
            _ => return None,
        }
    }
    if matches!(b[i], 0x48 | 0x49) && b[i + 1] == 0x89 && (b[i + 2] & 0xf8) == 0xc8 {
        i += 3;
    }
    let (len, target) = if b[i] == 0x78 {
        (2, rva as i64 + i as i64 + 2 + b[i + 1] as i8 as i64)
    } else if b[i] == 0x0f && b[i + 1] == 0x88 {
        let d = i32::from_le_bytes([b[i + 2], b[i + 3], b[i + 4], b[i + 5]]);
        (6, rva as i64 + i as i64 + 6 + d as i64)
    } else {
        return None;
    };
    (i + len >= JMP_LEN).then_some((i, len, target as u32))
}

/// Puts the hooks in place (once).
pub fn install() {
    if INSTALLED.load(Ordering::Relaxed) {
        return;
    }
    let n = unsafe { try_install() };
    INSTALLED.store(n > 0, Ordering::Relaxed);
    noclip::log!("noclip fpv drone: per-frame update: {} of {} script commands hooked", n, N);
}

unsafe fn try_install() -> usize {
    let Some(api) = win32::api() else { return 0 };
    let page = (api.virtual_alloc)(core::ptr::null(), 4096, win32::MEM_COMMIT | win32::MEM_RESERVE, win32::PAGE_READWRITE) as *mut u8;
    if page.is_null() {
        return 0;
    }
    let mut plan: [Option<usize>; N] = [None; N];
    for (k, c) in CANDIDATES.iter().enumerate() {
        let rva = c.handler.rva;
        let at = game_addr(rva);
        let b = core::slice::from_raw_parts(at as *const u8, 40);
        // the code must still be the verified one (no other hook on it)
        if !c.handler.bytes.is_empty() && &b[..c.handler.bytes.len().min(40)] != &c.handler.bytes[..c.handler.bytes.len().min(40)] {
            noclip::log!("noclip fpv drone: {} not hooked (code differs)", c.name);
            continue;
        }
        let Some((plain, jslen, target)) = decode(b, rva) else {
            noclip::log!("noclip fpv drone: {} not hooked (prologue {:02x?})", c.name, &b[..16]);
            continue;
        };
        let copy = page.add(k * COPY_SIZE);
        let mut code = [0xccu8; COPY_SIZE];
        code[..plain].copy_from_slice(&b[..plain]);
        code[plain] = 0x79; // jns over the first jump
        code[plain + 1] = JMP_LEN as u8;
        code[plain + 2..plain + 2 + JMP_LEN].copy_from_slice(&jmp(game_addr(target)));
        code[plain + 2 + JMP_LEN..plain + 2 + 2 * JMP_LEN].copy_from_slice(&jmp(game_addr(rva + (plain + jslen) as u32)));
        core::ptr::copy_nonoverlapping(code.as_ptr(), copy, COPY_SIZE);
        let stub = page.add(N * COPY_SIZE + k * STUB_SIZE);
        let mut s = [0xccu8; STUB_SIZE];
        s[0] = 0xba; // mov edx, k
        s[1..5].copy_from_slice(&(k as u32).to_le_bytes());
        s[5] = 0x48; // mov rax, handler
        s[6] = 0xb8;
        s[7..15].copy_from_slice(&(handler as *const () as u64).to_le_bytes());
        s[15] = 0xff; // jmp rax
        s[16] = 0xe0;
        core::ptr::copy_nonoverlapping(s.as_ptr(), stub, STUB_SIZE);
        SAVED[k].copy_from_slice(&b[..JMP_LEN]);
        plan[k] = Some(stub as usize);
    }
    let mut old = 0u32;
    if (api.virtual_protect)(page as *const c_void, 4096, win32::PAGE_EXECUTE_READ, &mut old) == 0 {
        return 0;
    }
    (api.flush_instruction_cache)((api.get_current_process)(), page as *const c_void, 4096);
    let mut n = 0;
    for k in 0..N {
        if let Some(stub) = plan[k] {
            ORIGINAL[k].store(page.add(k * COPY_SIZE) as usize, Ordering::Release);
            if write_code(game_addr(CANDIDATES[k].handler.rva), &jmp(stub)) {
                n += 1;
            } else {
                ORIGINAL[k].store(0, Ordering::Release);
            }
        }
    }
    n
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

/// Puts the game's own bytes back (when the mod unloads). The copies stay: a call may still be in one.
pub fn uninstall() {
    ACTIVE.store(false, Ordering::Relaxed);
    if !INSTALLED.swap(false, Ordering::Relaxed) {
        return;
    }
    for k in 0..N {
        if ORIGINAL[k].load(Ordering::Acquire) != 0 {
            unsafe {
                let saved = SAVED[k];
                write_code(game_addr(CANDIDATES[k].handler.rva), &saved);
            }
        }
    }
}
