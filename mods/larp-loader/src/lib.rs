//! noclip larp loader (step 2 of the larp port).
//!
//! An `xinput1_4.dll` placed in `larp\bin`: larp.exe imports XInput from it, so Windows loads it at
//! start, and every XInput call is passed on to the system's `xinput1_4.dll`. A worker thread then
//! does in memory what `viper-patch` does to the executable:
//!
//! 1. waits for the title image (`larp-image-*.dll`, build 1.0.2.1) and checks every site and
//!    vtable slot of `noclip_layout::game::SUPPORTED` (nothing is hooked on any mismatch);
//! 2. loads each `larp\mods\*.dll` (VIper-SDK mods: no imports, no entry point), in name order;
//! 3. fills each mod's `VIPER_LINK`: game base, the game's import slots (except
//!    `GetModuleFileNameW`, ours: it names `larp\game_scarlett_master.exe`, so mods keep their
//!    files in `larp\` and `larp\mods\`), `larp\mods\<name>.toml` as settings, and the chain
//!    (each mod continues into the next, the last into a trampoline that runs the handler);
//! 4. points `Cheat_ProcessPadInput` at the first mod (one aligned 8-byte write).
//!
//! Log: `larp\logs\noclip-loader.log`. Delete this DLL to run larp without mods.
//!
//! GPL-3.0-or-later, NoclipFPV.
#![no_std]
#![allow(non_snake_case, clippy::missing_safety_doc)]

use core::ffi::c_void;
use core::fmt::Write;
use core::sync::atomic::{AtomicU32, AtomicU64, AtomicUsize, Ordering::*};

// ---------------------------------------------------------------------------------------------
// Windows imports (raw-dylib: no import libraries needed)
// ---------------------------------------------------------------------------------------------
type H = *mut c_void;

#[link(name = "kernel32", kind = "raw-dylib")]
extern "system" {
    fn LoadLibraryW(name: *const u16) -> H;
    fn GetProcAddress(m: H, name: *const u8) -> *const c_void;
    fn GetSystemDirectoryW(buf: *mut u16, len: u32) -> u32;
    fn GetModuleFileNameW(m: H, buf: *mut u16, len: u32) -> u32;
    fn CreateThread(a: *const c_void, s: usize, f: unsafe extern "system" fn(*mut c_void) -> u32, p: *mut c_void, fl: u32, id: *mut u32) -> H;
    fn CloseHandle(h: H) -> i32;
    fn CreateFileW(n: *const u16, acc: u32, share: u32, sa: *const c_void, disp: u32, fl: u32, t: H) -> H;
    fn WriteFile(h: H, b: *const u8, n: u32, w: *mut u32, o: *const c_void) -> i32;
    fn Sleep(ms: u32);
    fn GetTickCount64() -> u64;
    fn GetCurrentProcess() -> H;
    fn GetCurrentProcessId() -> u32;
    fn K32EnumProcessModules(p: H, m: *mut H, cb: u32, need: *mut u32) -> i32;
    fn K32GetModuleBaseNameW(p: H, m: H, buf: *mut u16, len: u32) -> u32;
    fn VirtualAlloc(a: *const c_void, s: usize, t: u32, p: u32) -> *mut c_void;
    fn VirtualProtect(a: *const c_void, s: usize, p: u32, old: *mut u32) -> i32;
    fn FlushInstructionCache(p: H, a: *const c_void, s: usize) -> i32;
    fn GetLocalTime(st: *mut [u16; 8]);
}

// ---------------------------------------------------------------------------------------------
// Freestanding bits
// ---------------------------------------------------------------------------------------------
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        unsafe { Sleep(1000) }
    }
}
#[no_mangle]
pub static _fltused: i32 = 0;
#[no_mangle]
pub unsafe extern "C" fn memcpy(d: *mut u8, s: *const u8, n: usize) -> *mut u8 {
    let mut i = 0;
    while i < n {
        core::ptr::write_volatile(d.add(i), core::ptr::read_volatile(s.add(i)));
        i += 1;
    }
    d
}
#[no_mangle]
pub unsafe extern "C" fn memmove(d: *mut u8, s: *const u8, n: usize) -> *mut u8 {
    if (d as usize) < (s as usize) {
        return memcpy(d, s, n);
    }
    let mut i = n;
    while i > 0 {
        i -= 1;
        core::ptr::write_volatile(d.add(i), core::ptr::read_volatile(s.add(i)));
    }
    d
}
#[no_mangle]
pub unsafe extern "C" fn memset(d: *mut u8, c: i32, n: usize) -> *mut u8 {
    let mut i = 0;
    while i < n {
        core::ptr::write_volatile(d.add(i), c as u8);
        i += 1;
    }
    d
}
#[no_mangle]
pub unsafe extern "C" fn memcmp(a: *const u8, b: *const u8, n: usize) -> i32 {
    let mut i = 0;
    while i < n {
        let (x, y) = (core::ptr::read_volatile(a.add(i)), core::ptr::read_volatile(b.add(i)));
        if x != y {
            return x as i32 - y as i32;
        }
        i += 1;
    }
    0
}
// Stack probe (the MSVC routine's logic): touches each new page down to rsp - rax so the guard page
// commits the stack in order.
core::arch::global_asm!(
    ".globl __chkstk",
    "__chkstk:",
    "sub rsp, 0x10",
    "mov [rsp], r10",
    "mov [rsp + 8], r11",
    "xor r11, r11",
    "lea r10, [rsp + 0x18]",
    "sub r10, rax",
    "cmovb r10, r11",
    "mov r11, gs:[0x10]",
    "cmp r10, r11",
    "jae 3f",
    "and r10w, 0xF000",
    "2:",
    "lea r11, [r11 - 0x1000]",
    "mov byte ptr [r11], 0",
    "cmp r10, r11",
    "jne 2b",
    "3:",
    "mov r10, [rsp]",
    "mov r11, [rsp + 8]",
    "add rsp, 0x10",
    "ret",
);

// ---------------------------------------------------------------------------------------------
// Build 1.0.2.1 facts (from noclip-layout, GPL-3.0-or-later)
// ---------------------------------------------------------------------------------------------
const TIMESTAMP: u32 = 0x6AF7_83D4;
const SIZE_OF_IMAGE: u32 = 0x0B06_D000;
const CHEAT_RVA: usize = 0x01BA_E8B0;
const CHEAT_BYTES: [u8; 23] = [
    0x56, 0x57, 0x53, 0x48, 0x83, 0xec, 0x30, 0x8b, 0x35, 0x93, 0x56, 0xe0, 0x08, 0xb1, 0x01, 0x83, 0xce, 0x08, 0xe8, 0x49,
    0xea, 0x40, 0x03,
];

// ---------------------------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------------------------
static REAL: AtomicUsize = AtomicUsize::new(0); // HMODULE of system xinput1_4.dll
static SELF: AtomicUsize = AtomicUsize::new(0);
static XI_GET: AtomicU64 = AtomicU64::new(0);
static XI_SET: AtomicU64 = AtomicU64::new(0);
static XI_OTHER: AtomicU64 = AtomicU64::new(0);
static XI_CONNECTED: AtomicU32 = AtomicU32::new(0); // bit per slot, from results
// Written by the trampoline on the game's thread.
static mut HOOK_COUNT: u64 = 0;

// ---------------------------------------------------------------------------------------------
// Log
// ---------------------------------------------------------------------------------------------
static mut LOG: H = core::ptr::null_mut();
static mut LINE: [u8; 2048] = [0; 2048];
static mut LINE_LEN: usize = 0;

struct Line;
impl Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        unsafe {
            for &b in s.as_bytes() {
                if LINE_LEN < LINE.len() {
                    LINE[LINE_LEN] = b;
                    LINE_LEN += 1;
                }
            }
        }
        Ok(())
    }
}
macro_rules! log {
    ($($t:tt)*) => {{
        unsafe {
            LINE_LEN = 0;
            let mut st = [0u16; 8];
            GetLocalTime(&mut st);
            let _ = write!(Line, "{:02}:{:02}:{:02}.{:03} ", st[4], st[5], st[6], st[7]);
            let _ = write!(Line, $($t)*);
            let _ = Line.write_str("\r\n");
            if !LOG.is_null() && LOG as isize != -1 {
                let mut w = 0u32;
                WriteFile(LOG, core::ptr::addr_of!(LINE) as *const u8, LINE_LEN as u32, &mut w, core::ptr::null());
            }
        }
    }};
}

/// UTF-16 path buffer helper.
struct WBuf {
    b: [u16; 520],
    n: usize,
}
impl WBuf {
    const fn new() -> Self {
        WBuf { b: [0; 520], n: 0 }
    }
    fn push(&mut self, s: &str) {
        for c in s.encode_utf16() {
            if self.n < self.b.len() - 1 {
                self.b[self.n] = c;
                self.n += 1;
            }
        }
        self.b[self.n] = 0;
    }
    fn truncate_to_parent(&mut self) {
        while self.n > 0 && self.b[self.n - 1] != b'\\' as u16 {
            self.n -= 1;
        }
        if self.n > 0 {
            self.n -= 1;
        }
        self.b[self.n] = 0;
    }
}
struct WStr<'a>(&'a [u16]);
impl core::fmt::Display for WStr<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        for c in core::char::decode_utf16(self.0.iter().copied().take_while(|&c| c != 0)) {
            f.write_char(c.unwrap_or('?'))?;
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------------------------
// XInput pass-through
// ---------------------------------------------------------------------------------------------
unsafe fn real() -> H {
    let h = REAL.load(Acquire);
    if h != 0 {
        return h as H;
    }
    let mut p = WBuf::new();
    p.n = GetSystemDirectoryW(p.b.as_mut_ptr(), 400) as usize;
    p.push("\\xinput1_4.dll");
    let m = LoadLibraryW(p.b.as_ptr());
    REAL.store(m as usize, Release);
    m
}
unsafe fn proc_by_name(name: &[u8]) -> *const c_void {
    let m = real();
    if m.is_null() {
        return core::ptr::null();
    }
    GetProcAddress(m, name.as_ptr())
}
unsafe fn proc_by_ordinal(o: usize) -> *const c_void {
    let m = real();
    if m.is_null() {
        return core::ptr::null();
    }
    GetProcAddress(m, o as *const u8)
}
const ERROR_DEVICE_NOT_CONNECTED: u32 = 1167;

macro_rules! fwd {
    ($export:ident, $lookup:expr, ($($a:ident : $t:ty),*), $counter:ident, $fail:expr) => {
        #[no_mangle]
        pub unsafe extern "system" fn $export($($a: $t),*) -> u32 {
            $counter.fetch_add(1, Relaxed);
            static P: AtomicUsize = AtomicUsize::new(0);
            let mut f = P.load(Relaxed);
            if f == 0 {
                f = $lookup as usize;
                P.store(f, Relaxed);
            }
            if f == 0 {
                return $fail;
            }
            let f: unsafe extern "system" fn($($t),*) -> u32 = core::mem::transmute(f);
            f($($a),*)
        }
    };
}

#[no_mangle]
pub unsafe extern "system" fn XInputGetState(i: u32, s: *mut c_void) -> u32 {
    XI_GET.fetch_add(1, Relaxed);
    note_caller(0);
    static P: AtomicUsize = AtomicUsize::new(0);
    let mut f = P.load(Relaxed);
    if f == 0 {
        f = proc_by_name(b"XInputGetState\0") as usize;
        P.store(f, Relaxed);
    }
    if f == 0 {
        return ERROR_DEVICE_NOT_CONNECTED;
    }
    let f: unsafe extern "system" fn(u32, *mut c_void) -> u32 = core::mem::transmute(f);
    let r = f(i, s);
    if i < 4 {
        if r == 0 {
            XI_CONNECTED.fetch_or(1 << i, Relaxed);
        } else {
            XI_CONNECTED.fetch_and(!(1 << i), Relaxed);
        }
    }
    r
}
fwd!(real_set_state, proc_by_name(b"XInputSetState\0"), (i: u32, v: *mut c_void), XI_SET, ERROR_DEVICE_NOT_CONNECTED);
/// larp hands rumble to SDL, which calls this export directly. A mod that replaced larp.exe's own
/// `XInputSetState` import (Wheel support keeps the game's rumble for its force feedback) gets
/// every call through its replacement, which then calls the real function.
#[no_mangle]
pub unsafe extern "system" fn XInputSetState(i: u32, v: *mut c_void) -> u32 {
    let slot = LARP_SET_SLOT.load(Relaxed);
    if slot != 0 {
        let cur = core::ptr::read_volatile(slot as *const usize);
        if cur != 0 && cur != real_set_state as usize && cur != XInputSetState as usize {
            let f: unsafe extern "system" fn(u32, *mut c_void) -> u32 = core::mem::transmute(cur);
            return f(i, v);
        }
    }
    real_set_state(i, v)
}
/// larp.exe's import slots for XInputGetState / XInputSetState (0 until found).
static LARP_GET_SLOT: AtomicUsize = AtomicUsize::new(0);
static LARP_SET_SLOT: AtomicUsize = AtomicUsize::new(0);
fwd!(XInputGetCapabilities, proc_by_name(b"XInputGetCapabilities\0"), (i: u32, f: u32, c: *mut c_void), XI_OTHER, ERROR_DEVICE_NOT_CONNECTED);
fwd!(XInputGetBatteryInformation, proc_by_name(b"XInputGetBatteryInformation\0"), (i: u32, t: u8, b: *mut c_void), XI_OTHER, ERROR_DEVICE_NOT_CONNECTED);
fwd!(XInputGetKeystroke, proc_by_name(b"XInputGetKeystroke\0"), (i: u32, r: u32, k: *mut c_void), XI_OTHER, ERROR_DEVICE_NOT_CONNECTED);
fwd!(XInputGetAudioDeviceIds, proc_by_name(b"XInputGetAudioDeviceIds\0"), (i: u32, a: *mut u16, b: *mut u32, c: *mut u16, d: *mut u32), XI_OTHER, ERROR_DEVICE_NOT_CONNECTED);
#[no_mangle]
pub unsafe extern "system" fn noclip_ord100(i: u32, s: *mut c_void) -> u32 {
    XI_EX.fetch_add(1, Relaxed);
    note_caller(1);
    static P: AtomicUsize = AtomicUsize::new(0);
    let mut f = P.load(Relaxed);
    if f == 0 {
        f = proc_by_ordinal(100) as usize;
        P.store(f, Relaxed);
    }
    if f == 0 {
        return ERROR_DEVICE_NOT_CONNECTED;
    }
    let f: unsafe extern "system" fn(u32, *mut c_void) -> u32 = core::mem::transmute(f);
    let mut r = f(i, s);
    // SDL reads the pads through this ordinal. A mod that replaced larp.exe's own XInputGetState
    // import (Wheel support merges the wheel into pad 0 there) answers instead; the Guide button
    // (only GetStateEx has it) is kept from the real reading.
    let slot = LARP_GET_SLOT.load(Relaxed);
    if slot != 0 && !s.is_null() {
        let cur = core::ptr::read_volatile(slot as *const usize);
        if cur != 0 && cur != XInputGetState as usize {
            let guide = if r == 0 { core::ptr::read_unaligned((s as *const u8).add(4) as *const u16) & 0x400 } else { 0 };
            let g: unsafe extern "system" fn(u32, *mut c_void) -> u32 = core::mem::transmute(cur);
            r = g(i, s);
            if r == 0 && guide != 0 {
                let b = (s as *mut u8).add(4) as *mut u16;
                core::ptr::write_unaligned(b, core::ptr::read_unaligned(b) | guide);
            }
            XI_EX_ROUTED.fetch_add(1, Relaxed);
        }
    }
    if i < 4 && r == 0 {
        XI_EX_CONNECTED.fetch_or(1 << i, Relaxed);
    }
    r
}
static XI_EX_ROUTED: AtomicU64 = AtomicU64::new(0);
static XI_EX: AtomicU64 = AtomicU64::new(0);
static XI_EX_CONNECTED: AtomicU32 = AtomicU32::new(0);
/// Module base of a recent caller of XInputGetState (0) and XInputGetStateEx (1), sampled.
static CALLER: [AtomicUsize; 2] = [AtomicUsize::new(0), AtomicUsize::new(0)];
static CALLER_TICK: AtomicU32 = AtomicU32::new(0);
#[link(name = "kernel32", kind = "raw-dylib")]
extern "system" {
    fn RtlCaptureStackBackTrace(skip: u32, n: u32, out: *mut *mut c_void, hash: *mut u32) -> u16;
    fn GetModuleHandleExW(flags: u32, addr: *const u16, m: *mut H) -> i32;
}
#[inline(never)]
unsafe fn note_caller(which: usize) {
    if CALLER_TICK.fetch_add(1, Relaxed) % 512 != 0 {
        return;
    }
    let mut frames = [core::ptr::null_mut::<c_void>(); 2];
    // frame 0: XInputGetState(Ex) (we are inlined-never, so skip ourselves), frame 1: its caller
    if RtlCaptureStackBackTrace(1, 2, frames.as_mut_ptr(), core::ptr::null_mut()) < 2 {
        return;
    }
    let mut m: H = core::ptr::null_mut();
    // FROM_ADDRESS | UNCHANGED_REFCOUNT
    if GetModuleHandleExW(6, frames[1] as *const u16, &mut m) != 0 {
        CALLER[which].store(m as usize, Relaxed);
    }
}
/// The import slot of `func` from an `xinput*` DLL in the module at `base` (0 if none).
unsafe fn xinput_slot(base: usize, func: &[u8]) -> usize {
    let p = base as *const u8;
    let rd32 = |o: usize| core::ptr::read_unaligned(p.add(o) as *const u32) as usize;
    if core::ptr::read_unaligned(p as *const u16) != 0x5A4D {
        return 0;
    }
    let nt = rd32(0x3C);
    let imp = rd32(nt + 24 + 120);
    if imp == 0 {
        return 0;
    }
    let lower = |c: u8| c | 0x20;
    let mut d = imp;
    for _ in 0..512 {
        let name = rd32(d + 12);
        if name == 0 {
            break;
        }
        let n = p.add(name);
        if b"xinput".iter().enumerate().all(|(k, &c)| lower(*n.add(k)) == c) {
            let (int, iat) = (rd32(d), rd32(d + 16));
            let names = if int != 0 { int } else { iat };
            for k in 0..256 {
                let t = core::ptr::read_unaligned(p.add(names + 8 * k) as *const u64);
                if t == 0 {
                    break;
                }
                if t >> 63 == 0 {
                    let fname = p.add(t as usize + 2);
                    if func.iter().enumerate().all(|(j, &c)| *fname.add(j) == c) && *fname.add(func.len()) == 0 {
                        return base + iat + 8 * k;
                    }
                }
            }
        }
        d += 20;
    }
    0
}
unsafe fn module_name(m: usize) -> [u16; 260] {
    let mut name = [0u16; 260];
    if m != 0 {
        K32GetModuleBaseNameW(GetCurrentProcess(), m as H, name.as_mut_ptr(), 260);
    } else {
        name[0] = b'-' as u16;
    }
    name
}
fwd!(noclip_ord101, proc_by_ordinal(101), (i: u32, f: u32, o: *mut c_void), XI_OTHER, ERROR_DEVICE_NOT_CONNECTED);
fwd!(noclip_ord102, proc_by_ordinal(102), (i: u32), XI_OTHER, ERROR_DEVICE_NOT_CONNECTED);
fwd!(noclip_ord103, proc_by_ordinal(103), (i: u32), XI_OTHER, ERROR_DEVICE_NOT_CONNECTED);
fwd!(noclip_ord104, proc_by_ordinal(104), (i: u32, b: *mut c_void), XI_OTHER, ERROR_DEVICE_NOT_CONNECTED);
fwd!(noclip_ord108, proc_by_ordinal(108), (a: u32, i: u32, f: u32, c: *mut c_void), XI_OTHER, ERROR_DEVICE_NOT_CONNECTED);

#[no_mangle]
pub unsafe extern "system" fn XInputEnable(e: i32) {
    XI_OTHER.fetch_add(1, Relaxed);
    let f = proc_by_name(b"XInputEnable\0");
    if !f.is_null() {
        let f: unsafe extern "system" fn(i32) = core::mem::transmute(f);
        f(e)
    }
}

// ---------------------------------------------------------------------------------------------
// More Windows imports
// ---------------------------------------------------------------------------------------------
#[repr(C)]
struct FindData {
    attrs: u32,
    times: [u32; 6],
    size_high: u32,
    size_low: u32,
    reserved: [u32; 2],
    name: [u16; 260],
    alt: [u16; 14],
    extra: [u32; 3],
}
#[link(name = "kernel32", kind = "raw-dylib")]
extern "system" {
    fn LoadLibraryExW(name: *const u16, f: H, flags: u32) -> H;
    fn FindFirstFileW(p: *const u16, d: *mut FindData) -> H;
    fn FindNextFileW(h: H, d: *mut FindData) -> i32;
    fn FindClose(h: H) -> i32;
    fn ReadFile(h: H, b: *mut u8, n: u32, r: *mut u32, o: *const c_void) -> i32;
    fn GetLastError() -> u32;
}

// ---------------------------------------------------------------------------------------------
// The game's import slots for noclip_layout::IMPORTS (build 1.0.2.1, read from the executable's
// import table; larp binds these slots before the title runs).
// ---------------------------------------------------------------------------------------------
const IMPORT_SLOTS: [(&str, u32); 23] = [
    ("malloc", 0x067948f0),
    ("free", 0x067948e8),
    ("realloc", 0x067948f8),
    ("abort", 0x06794548),
    ("memcpy", 0x06794358),
    ("memmove", 0x06794360),
    ("memset", 0x06794368),
    ("memcmp", 0x06794350),
    ("__CxxFrameHandler3", 0x067942e8),
    ("CreateThread", 0x067934a0),
    ("GetCurrentThreadId", 0x067934b8),
    ("Sleep", 0x06793b98),
    ("AcquireSRWLockExclusive", 0x06793aa8),
    ("ReleaseSRWLockExclusive", 0x06793b00),
    ("QueryPerformanceCounter", 0x06793550),
    ("QueryPerformanceFrequency", 0x06793558),
    ("OutputDebugStringA", 0x06793be8),
    ("CreateFileW", 0x06793900),
    ("ReadFile", 0x06793970),
    ("WriteFile", 0x067939a0),
    ("FlushFileBuffers", 0x06793930),
    ("CloseHandle", 0x067939e0),
    ("GetModuleFileNameW", 0x06793518),
];

/// `larp\` with a trailing backslash, UTF-16, NUL-terminated.
static mut ROOT: WBuf = WBuf::new();

/// What the mods get for `GetModuleFileNameW`: for the main module, `<larp>\game_scarlett_master.exe`
/// (VIper takes the game folder from it); any other module as Windows says.
unsafe extern "system" fn mods_get_module_file_name(m: H, buf: *mut u16, len: u32) -> u32 {
    if !m.is_null() {
        return GetModuleFileNameW(m, buf, len);
    }
    let mut p = WBuf::new();
    for i in 0..ROOT.n {
        p.b[i] = ROOT.b[i];
    }
    p.n = ROOT.n;
    p.push("game_scarlett_master.exe");
    if len == 0 {
        return 0;
    }
    let n = p.n.min(len as usize - 1);
    for i in 0..n {
        *buf.add(i) = p.b[i];
    }
    *buf.add(n) = 0;
    n as u32
}
/// The import slot the mods read `GetModuleFileNameW` from.
static mut GMFN_SLOT: usize = 0;

// ---------------------------------------------------------------------------------------------
// Entry
// ---------------------------------------------------------------------------------------------
#[no_mangle]
pub unsafe extern "system" fn DllMain(h: H, reason: u32, _r: *mut c_void) -> i32 {
    if reason == 1 {
        SELF.store(h as usize, Relaxed);
        let t = CreateThread(core::ptr::null(), 0, worker, core::ptr::null_mut(), 0, core::ptr::null_mut());
        if !t.is_null() {
            CloseHandle(t);
        }
    }
    1
}

unsafe fn open_log() {
    // <larp>\bin\xinput1_4.dll -> <larp>\ ; log in <larp>\logs\
    let mut p = WBuf::new();
    p.n = GetModuleFileNameW(SELF.load(Relaxed) as H, p.b.as_mut_ptr(), 500) as usize;
    p.truncate_to_parent(); // bin
    p.truncate_to_parent(); // larp
    p.push("\\");
    ROOT = WBuf::new();
    for i in 0..p.n {
        ROOT.b[i] = p.b[i];
    }
    ROOT.n = p.n;
    p.push("logs\\noclip-loader.log");
    // GENERIC_WRITE, share read, CREATE_ALWAYS
    LOG = CreateFileW(p.b.as_ptr(), 0x4000_0000, 1, core::ptr::null(), 2, 0x80, core::ptr::null_mut());
    log!("noclip larp loader {} , pid {}, larp folder {}", env!("CARGO_PKG_VERSION"), GetCurrentProcessId(), WStr(&ROOT.b));
}

unsafe fn find_title() -> Option<(usize, [u16; 260])> {
    let mut mods = [core::ptr::null_mut::<c_void>(); 256];
    let mut need = 0u32;
    if K32EnumProcessModules(GetCurrentProcess(), mods.as_mut_ptr(), core::mem::size_of_val(&mods) as u32, &mut need) == 0 {
        return None;
    }
    let count = (need as usize / core::mem::size_of::<H>()).min(mods.len());
    let prefix: [u16; 11] = [108, 97, 114, 112, 45, 105, 109, 97, 103, 101, 45]; // "larp-image-"
    for &m in &mods[..count] {
        let mut name = [0u16; 260];
        let n = K32GetModuleBaseNameW(GetCurrentProcess(), m, name.as_mut_ptr(), 260) as usize;
        if n >= prefix.len() && name[..prefix.len()].iter().zip(prefix.iter()).all(|(a, b)| (a | 0x20) == (b | 0x20)) {
            return Some((m as usize, name));
        }
    }
    None
}

/// Checks every address VIper relies on, in memory (relocated). Returns the number of mismatches.
unsafe fn verify(base: usize) -> u32 {
    use noclip_layout::game::SUPPORTED as B;
    let mut bad = 0u32;
    let check = |name: &str, rva: u32, bytes: &[u8], bad: &mut u32| {
        let p = (base + rva as usize) as *const u8;
        let at = |i: usize| core::ptr::read_volatile(p.add(i));
        if bytes.iter().enumerate().all(|(i, &b)| at(i) == b) {
            return;
        }
        // larp rewrites every `mov r64, gs:[0x58]` (65 REX 8B ModRM 25 58 00 00 00) of the title into
        // a call to its TLS thunk, same length, same result. A site whose only differences sit in
        // such loads is the same code.
        // (A load cut off by the end of the signature counts too: its bytes there must start like one.)
        let tls_load = |i: usize| {
            const PAT: [Option<u8>; 9] = [Some(0x65), None, Some(0x8B), None, Some(0x25), Some(0x58), Some(0), Some(0), Some(0)];
            let n = (bytes.len() - i).min(9);
            n >= 1
                && at(i) == 0xE8
                && (n < 2 || bytes[i + 1] == 0x48 || bytes[i + 1] == 0x4C)
                && (0..n).all(|k| PAT[k].map_or(true, |v| bytes[i + k] == v))
        };
        let mut covered = [false; 64];
        let mut loads = 0;
        for i in 0..bytes.len().min(64) {
            if tls_load(i) {
                loads += 1;
                for k in i..(i + 9).min(bytes.len()) {
                    covered[k] = true;
                }
            }
        }
        let only_tls = bytes.iter().enumerate().all(|(i, &b)| at(i) == b || (i < 64 && covered[i]));
        if only_tls && loads > 0 {
            log!("  site {} at rva {:#x}: TLS load rewritten by larp (same code)", name, rva);
            return;
        }
        *bad += 1;
        log!("  MISMATCH site {} at rva {:#x}", name, rva);
        let mut buf = [0u8; 3 * 24];
        let hex = b"0123456789abcdef";
        let n = bytes.len().min(24);
        for i in 0..n {
            let b = at(i);
            buf[3 * i] = hex[(b >> 4) as usize];
            buf[3 * i + 1] = hex[(b & 15) as usize];
            buf[3 * i + 2] = b' ';
        }
        log!("    found: {}", core::str::from_utf8_unchecked(&buf[..3 * n]));
    };
    if !B.input_dispatch.shape_ok() {
        bad += 1;
        log!("  hook shape not usable");
    }
    check(B.input_dispatch.site.name, B.input_dispatch.site.rva, B.input_dispatch.site.bytes, &mut bad);
    let mut n = 1u32;
    for s in B.sites.iter().filter(|s| s.is_known()) {
        check(s.name, s.rva, s.bytes, &mut bad);
        n += 1;
    }
    for v in B.vtable_slots {
        let found = core::ptr::read_volatile((base + (v.vtable + v.slot) as usize) as *const u64);
        if found != (base + v.target as usize) as u64 {
            bad += 1;
            log!("  MISMATCH vtable slot {} (found {:#x})", v.name, found);
        }
        n += 1;
    }
    log!("checked {} sites and vtable slots: {} mismatch(es)", n, bad);
    bad
}

/// The address of export `name` of the image at `base`.
unsafe fn find_export(base: usize, name: &[u8]) -> Option<usize> {
    let p = base as *const u8;
    let rd16 = |o: usize| core::ptr::read_unaligned(p.add(o) as *const u16);
    let rd32 = |o: usize| core::ptr::read_unaligned(p.add(o) as *const u32) as usize;
    if rd16(0) != 0x5A4D {
        return None;
    }
    let nt = rd32(0x3C);
    if rd32(nt) != 0x4550 || rd16(nt + 24) != 0x20B {
        return None;
    }
    let (dir, dir_size) = (rd32(nt + 24 + 112), rd32(nt + 24 + 116));
    if dir == 0 || dir_size == 0 {
        return None;
    }
    let count = rd32(dir + 24);
    let (funcs, names, ordinals) = (rd32(dir + 28), rd32(dir + 32), rd32(dir + 36));
    for i in 0..count {
        let s = p.add(rd32(names + 4 * i));
        let mut k = 0;
        while k < name.len() && *s.add(k) == name[k] {
            k += 1;
        }
        if k != name.len() || *s.add(k) != 0 {
            continue;
        }
        let f = rd32(funcs + 4 * rd16(ordinals + 2 * i) as usize);
        if f == 0 || (dir..dir + dir_size).contains(&f) {
            return None;
        }
        return Some(base + f);
    }
    None
}

/// Mod file names found in `larp\mods` (sorted).
static mut NAMES: [[u16; 260]; 32] = [[0; 260]; 32];

fn wlen(s: &[u16]) -> usize {
    s.iter().position(|&c| c == 0).unwrap_or(s.len())
}
fn wless(a: &[u16], b: &[u16]) -> bool {
    let low = |c: u16| if (65..=90).contains(&c) { c + 32 } else { c };
    for i in 0..a.len().min(b.len()) {
        let (x, y) = (low(a[i]), low(b[i]));
        if x != y {
            return x < y;
        }
        if x == 0 {
            return false;
        }
    }
    false
}

unsafe fn list_mods() -> usize {
    let mut pat = WBuf::new();
    for i in 0..ROOT.n {
        pat.b[i] = ROOT.b[i];
    }
    pat.n = ROOT.n;
    pat.push("mods\\*.dll");
    let mut d: FindData = core::mem::zeroed();
    let h = FindFirstFileW(pat.b.as_ptr(), &mut d);
    if h.is_null() || h as isize == -1 {
        return 0;
    }
    let mut n = 0usize;
    loop {
        if d.attrs & 0x10 == 0 && n < 32 && d.name[0] != b'.' as u16 {
            NAMES[n] = d.name;
            n += 1;
        }
        if FindNextFileW(h, &mut d) == 0 {
            break;
        }
    }
    FindClose(h);
    // insertion sort
    for i in 1..n {
        let mut j = i;
        while j > 0 && wless(&NAMES[j], &NAMES[j - 1]) {
            NAMES.swap(j, j - 1);
            j -= 1;
        }
    }
    n
}

/// `larp\mods\<stem>.toml`, up to `max` bytes, into `out`; returns its length (0 if none).
unsafe fn read_settings(file: &[u16], out: &mut [u8]) -> usize {
    let mut p = WBuf::new();
    for i in 0..ROOT.n {
        p.b[i] = ROOT.b[i];
    }
    p.n = ROOT.n;
    p.push("mods\\");
    let len = wlen(file);
    let stem = if len > 4 { len - 4 } else { len };
    for &c in &file[..stem] {
        if p.n < p.b.len() - 1 {
            p.b[p.n] = c;
            p.n += 1;
        }
    }
    p.push(".toml");
    // GENERIC_READ, share read/write, OPEN_EXISTING
    let h = CreateFileW(p.b.as_ptr(), 0x8000_0000, 3, core::ptr::null(), 3, 0x80, core::ptr::null_mut());
    if h.is_null() || h as isize == -1 {
        return 0;
    }
    let mut total = 0usize;
    loop {
        let mut r = 0u32;
        if ReadFile(h, out.as_mut_ptr().add(total), (out.len() - total) as u32, &mut r, core::ptr::null()) == 0 || r == 0 {
            break;
        }
        total += r as usize;
        if total >= out.len() {
            break;
        }
    }
    CloseHandle(h);
    total
}

/// Executable memory within +-2 GiB of `site`.
unsafe fn alloc_near(site: usize) -> *mut u8 {
    let mut off = 0x10_0000usize;
    while off < 0x7000_0000 {
        for &a in &[site.wrapping_sub(off) & !0xffff, (site + off) & !0xffff] {
            let p = VirtualAlloc(a as *const c_void, 0x1000, 0x3000, 0x40);
            if !p.is_null() {
                return p as *mut u8;
            }
        }
        off += 0x10_0000;
    }
    core::ptr::null_mut()
}

static mut CONFIG: [u8; noclip_layout::CONFIG_SIZE + 1] = [0; noclip_layout::CONFIG_SIZE + 1];

struct Code {
    p: *mut u8,
    k: usize,
}
impl Code {
    unsafe fn put(&mut self, bytes: &[u8]) {
        for &b in bytes {
            *self.p.add(self.k) = b;
            self.k += 1;
        }
    }
}

unsafe extern "system" fn worker(_: *mut c_void) -> u32 {
    use noclip_layout::{link_offsets as lo, ABI_VERSION, CONFIG_SIZE, HOOK_EXPORT, IMPORTS, IMPORT_COUNT, LINK_MAGIC};
    open_log();
    let start = GetTickCount64();
    let _ = real();
    GMFN_SLOT = mods_get_module_file_name as usize;

    {
        #[link(name = "kernel32", kind = "raw-dylib")]
        extern "system" {
            fn GetModuleHandleW(n: *const u16) -> H;
        }
        let exe = GetModuleHandleW(core::ptr::null()) as usize;
        LARP_GET_SLOT.store(xinput_slot(exe, b"XInputGetState"), Relaxed);
        let set_slot = xinput_slot(exe, b"XInputSetState");
        // larp.exe's slot gets the plain pass-through, so a mod that replaces it and calls what it
        // found there reaches the real function (not our export, which would call the mod again).
        if set_slot != 0 {
            let mut old = 0u32;
            if VirtualProtect(set_slot as *const c_void, 8, 0x04, &mut old) != 0 {
                core::ptr::write_volatile(set_slot as *mut usize, real_set_state as usize);
                VirtualProtect(set_slot as *const c_void, 8, old, &mut old);
            }
        }
        LARP_SET_SLOT.store(set_slot, Relaxed);
        log!(
            "larp.exe XInput import slots: GetState {:#x}, SetState {:#x} (SDL's pad reads and rumble go through a mod's replacement of them)",
            LARP_GET_SLOT.load(Relaxed),
            LARP_SET_SLOT.load(Relaxed)
        );
    }
    let mod_count = list_mods();
    log!("{} mod(s) in {}mods\\", mod_count, WStr(&ROOT.b));
    for i in 0..mod_count {
        log!("  {}", WStr(&NAMES[i]));
    }
    if mod_count == 0 {
        log!("nothing to load: larp runs as usual");
        return 0;
    }

    // 1. The title image.
    let (base, name) = loop {
        if let Some(t) = find_title() {
            break t;
        }
        if GetTickCount64() - start > 15 * 60 * 1000 {
            log!("no larp-image-*.dll after 15 min: stopping");
            return 0;
        }
        Sleep(50);
    };
    let dos = base as *const u8;
    let e_lfanew = core::ptr::read_unaligned(dos.add(0x3c) as *const u32) as usize;
    let ts = core::ptr::read_unaligned(dos.add(e_lfanew + 8) as *const u32);
    let size = core::ptr::read_unaligned(dos.add(e_lfanew + 0x18 + 0x38) as *const u32);
    log!("title: {} at {:#x}, {} ms after start; timestamp {:#x}, SizeOfImage {:#x}", WStr(&name), base, GetTickCount64() - start, ts, size);
    if ts != TIMESTAMP || size != SIZE_OF_IMAGE {
        log!("not build 1.0.2.1: no mods");
        return 0;
    }

    // 2. Let larp bind the imports, then check every address.
    Sleep(5_000);
    if verify(base) != 0 {
        log!("the game differs from what VIper expects: no mods (larp runs as usual)");
        return 0;
    }
    for (i, (_, rva)) in IMPORT_SLOTS.iter().enumerate() {
        if core::ptr::read_volatile((base + *rva as usize) as *const usize) == 0 {
            log!("import slot {} (rva {:#x}) is empty: no mods", IMPORT_SLOTS[i].0, rva);
            return 0;
        }
    }

    // 3. Load the mods.
    let mut hooks = [0usize; 32];
    let mut links = [0usize; 32];
    let mut stems = [0usize; 32];
    let mut n = 0usize;
    for i in 0..mod_count {
        let mut path = WBuf::new();
        for k in 0..ROOT.n {
            path.b[k] = ROOT.b[k];
        }
        path.n = ROOT.n;
        path.push("mods\\");
        for &c in &NAMES[i][..wlen(&NAMES[i])] {
            path.b[path.n] = c;
            path.n += 1;
        }
        path.b[path.n] = 0;
        let m = LoadLibraryExW(path.b.as_ptr(), core::ptr::null_mut(), 0);
        if m.is_null() {
            log!("{}: not loaded (error {})", WStr(&NAMES[i]), GetLastError());
            continue;
        }
        let (Some(link), Some(hook)) = (find_export(m as usize, b"VIPER_LINK"), find_export(m as usize, HOOK_EXPORT.as_bytes())) else {
            log!("{}: not a VIper mod (no VIPER_LINK / {}), left out", WStr(&NAMES[i]), HOOK_EXPORT);
            continue;
        };
        let l = link as *const u8;
        if core::ptr::read_unaligned(l.add(lo::MAGIC) as *const u64) != LINK_MAGIC
            || core::ptr::read_unaligned(l.add(lo::ABI) as *const u32) != ABI_VERSION
            || core::ptr::read_unaligned(l.add(lo::LINKED) as *const u32) != 0
        {
            log!("{}: link block of another VIper ABI (or already linked), left out", WStr(&NAMES[i]));
            continue;
        }
        hooks[n] = hook;
        links[n] = link;
        stems[n] = i;
        log!("{}: loaded at {:#x}", WStr(&NAMES[i]), m as usize);
        n += 1;
    }
    if n == 0 {
        log!("no mod loaded: larp runs as usual");
        return 0;
    }

    // 4. Stubs near the hook site: the entry jump and the trampoline.
    let site = base + CHEAT_RVA;
    let page = alloc_near(site);
    if page.is_null() || site & 7 != 0 {
        log!("no memory near the title (or odd site): no mods");
        return 0;
    }
    let mut c = Code { p: page, k: 0 };
    // entry: jmp [rip+0] -> first mod's hook
    c.put(&[0xFF, 0x25, 0, 0, 0, 0]);
    c.put(&(hooks[0] as u64).to_le_bytes());
    // trampoline at +16: count, the handler's 7-byte prologue, jump to its 8th byte.
    c.k = 16;
    let tramp = page as usize + 16;
    c.put(&[0x48, 0xB8]);
    c.put(&(core::ptr::addr_of_mut!(HOOK_COUNT) as u64).to_le_bytes());
    c.put(&[0xF0, 0x48, 0xFF, 0x00]);
    c.put(&CHEAT_BYTES[..7]);
    c.put(&[0xFF, 0x25, 0, 0, 0, 0]);
    c.put(&((site + 7) as u64).to_le_bytes());
    // the slot holding our GetModuleFileNameW, for the mods
    c.k = 64;
    let gmfn_slot = page as usize + 64;
    c.put(&(GMFN_SLOT as u64).to_le_bytes());
    FlushInstructionCache(GetCurrentProcess(), page as *const c_void, 128);

    // 5. Fill the link blocks.
    let count = (n as u32).max(2);
    for j in 0..n {
        let l = links[j] as *mut u8;
        let resume = if j + 1 < n { hooks[j + 1] } else { tramp };
        core::ptr::write_unaligned(l.add(lo::GAME_BASE) as *mut u64, base as u64);
        core::ptr::write_unaligned(l.add(lo::HOOK_RESUME) as *mut u64, resume as u64);
        core::ptr::write_unaligned(l.add(lo::PAYLOAD_RVA) as *mut u32, 0);
        core::ptr::write_unaligned(l.add(lo::PAYLOAD_SIZE) as *mut u32, 0);
        core::ptr::write_unaligned(l.add(lo::GAME_TIMESTAMP) as *mut u32, ts);
        core::ptr::write_unaligned(l.add(lo::MODS) as *mut u32, j as u32 | count << 16);
        for (i, &(_, fname)) in IMPORTS.iter().enumerate().take(IMPORT_COUNT) {
            let slot = if fname == "GetModuleFileNameW" {
                gmfn_slot
            } else {
                match IMPORT_SLOTS.iter().find(|(nm, _)| *nm == fname) {
                    Some((_, rva)) => base + *rva as usize,
                    None => {
                        log!("import {} has no known slot: no mods", fname);
                        return 0;
                    }
                }
            };
            core::ptr::write_unaligned(l.add(lo::IMPORTS + 8 * i) as *mut u64, slot as u64);
        }
        let cfg_len = read_settings(&NAMES[stems[j]], &mut *core::ptr::addr_of_mut!(CONFIG));
        if cfg_len > CONFIG_SIZE {
            log!("{}: settings over 4 KiB, ignored", WStr(&NAMES[stems[j]]));
        }
        let cfg_len = if cfg_len > CONFIG_SIZE { 0 } else { cfg_len };
        let cfg = l.add(lo::CONFIG);
        for k in 0..CONFIG_SIZE {
            *cfg.add(k) = if k < cfg_len { CONFIG[k] } else { 0 };
        }
        core::ptr::write_volatile(l.add(lo::LINKED) as *mut u32, 1);
        log!("{}: linked as mod {} of {} ({} bytes of settings)", WStr(&NAMES[stems[j]]), j, count, cfg_len);
    }

    // 6. Point the handler at the first mod (one aligned 8-byte store).
    let rel = (page as isize) - (site as isize + 5);
    if rel < i32::MIN as isize || rel > i32::MAX as isize {
        log!("stub out of range: no mods");
        return 0;
    }
    let mut patch = core::ptr::read_volatile(site as *const u64).to_le_bytes();
    patch[0] = 0xE9;
    patch[1..5].copy_from_slice(&(rel as i32).to_le_bytes());
    let mut old = 0u32;
    if VirtualProtect(site as *const c_void, 8, 0x40, &mut old) == 0 {
        log!("VirtualProtect refused: no mods");
        return 0;
    }
    core::ptr::write_volatile(site as *mut u64, u64::from_le_bytes(patch));
    VirtualProtect(site as *const c_void, 8, old, &mut old);
    FlushInstructionCache(GetCurrentProcess(), site as *const c_void, 8);
    log!("hooked Cheat_ProcessPadInput at {:#x}: {} mod(s) run on each call", site, n);

    // 7. A line a minute.
    let mut last = 0u64;
    let (mut last_g, mut last_e, mut last_r) = (0u64, 0u64, 0u64);
    loop {
        Sleep(60_000);
        let c = core::ptr::read_volatile(core::ptr::addr_of!(HOOK_COUNT));
        let (g, e) = (XI_GET.load(Relaxed), XI_EX.load(Relaxed));
        let (cg, ce) = (module_name(CALLER[0].load(Relaxed)), module_name(CALLER[1].load(Relaxed)));
        log!(
            "t+{}s: {} handler calls/s through the mods; XInputGetState {}/s (pads {:#06b}, from {}), GetStateEx {}/s (pads {:#06b}, from {}, {}/s through a mod)",
            (GetTickCount64() - start) / 1000,
            (c - last) / 60,
            (g - last_g) / 60,
            XI_CONNECTED.load(Relaxed),
            WStr(&cg),
            (e - last_e) / 60,
            XI_EX_CONNECTED.swap(0, Relaxed),
            WStr(&ce),
            (XI_EX_ROUTED.load(Relaxed) - last_r) / 60
        );
        last_r = XI_EX_ROUTED.load(Relaxed);
        last = c;
        last_g = g;
        last_e = e;
    }
}
