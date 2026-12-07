//! libfpv's drone sound (motors, Betaflight's beeper, wind on the camera's microphone), played by
//! the mod itself through winmm's `waveOut` on the game's output device: a thread of its own pulls
//! `fpv_audio_read` (44.1 kHz, stereo, 4 x 512-frame buffers, as libfpv's docs advise).
//!
//! The thread plays silence when the mod stops updating (game paused, menu) or the drone is
//! paused, so the motors don't keep humming over a pause screen. It is stopped and joined before
//! libfpv's drone is deleted.

use core::ffi::c_void;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering};

use alloc::vec::Vec;

const RATE: u32 = 44_100;
const FRAMES: usize = 512;
const BUFFERS: usize = 4;
const WHDR_DONE: u32 = 1;
const WHDR_INQUEUE: u32 = 0x10;
const WAVE_MAPPER: u32 = 0xFFFF_FFFF;
/// Silence when the mod hasn't updated for this long (ms).
const STALE_MS: u64 = 300;

#[repr(C)]
struct WaveFormatEx {
    tag: u16,
    channels: u16,
    rate: u32,
    bytes_per_sec: u32,
    block_align: u16,
    bits: u16,
    cb_size: u16,
}

#[repr(C)]
struct WaveHdr {
    data: *mut u8,
    len: u32,
    recorded: u32,
    user: usize,
    flags: u32,
    loops: u32,
    next: *mut WaveHdr,
    reserved: usize,
}

type AudioConfigure = unsafe extern "C" fn(u32, u32) -> i32;
type AudioRead = unsafe extern "C" fn(*mut f32, u32) -> u32;

struct Api {
    open: unsafe extern "system" fn(*mut usize, u32, *const WaveFormatEx, usize, usize, u32) -> u32,
    prepare: unsafe extern "system" fn(usize, *mut WaveHdr, u32) -> u32,
    unprepare: unsafe extern "system" fn(usize, *mut WaveHdr, u32) -> u32,
    write: unsafe extern "system" fn(usize, *mut WaveHdr, u32) -> u32,
    reset: unsafe extern "system" fn(usize) -> u32,
    close: unsafe extern "system" fn(usize) -> u32,
    create_thread: unsafe extern "system" fn(*mut c_void, usize, unsafe extern "system" fn(*mut c_void) -> u32, *mut c_void, u32, *mut u32) -> usize,
    wait: unsafe extern "system" fn(usize, u32) -> u32,
    close_handle: unsafe extern "system" fn(usize) -> i32,
    sleep: unsafe extern "system" fn(u32),
    tick_count: unsafe extern "system" fn() -> u64,
}

fn wide(s: &str) -> Vec<u16> {
    s.encode_utf16().chain(core::iter::once(0)).collect()
}

unsafe fn proc(module: &str, name: &str) -> Option<usize> {
    noclip::host::resolve_proc(module, name).map(|p| p as usize).filter(|&p| p != 0)
}

impl Api {
    unsafe fn load() -> Option<Self> {
        if proc("winmm.dll", "waveOutOpen").is_none() {
            // larp.exe imports winmm, so it is normally there already
            let load: unsafe extern "system" fn(*const u16, usize, u32) -> usize = core::mem::transmute(proc("kernel32.dll", "LoadLibraryExW")?);
            let w = wide("winmm.dll");
            load(w.as_ptr(), 0, 0x800);
        }
        macro_rules! f {
            ($m:literal, $n:literal) => {
                core::mem::transmute(proc($m, $n)?)
            };
        }
        Some(Self {
            open: f!("winmm.dll", "waveOutOpen"),
            prepare: f!("winmm.dll", "waveOutPrepareHeader"),
            unprepare: f!("winmm.dll", "waveOutUnprepareHeader"),
            write: f!("winmm.dll", "waveOutWrite"),
            reset: f!("winmm.dll", "waveOutReset"),
            close: f!("winmm.dll", "waveOutClose"),
            create_thread: f!("kernel32.dll", "CreateThread"),
            wait: f!("kernel32.dll", "WaitForSingleObject"),
            close_handle: f!("kernel32.dll", "CloseHandle"),
            sleep: f!("kernel32.dll", "Sleep"),
            tick_count: f!("kernel32.dll", "GetTickCount64"),
        })
    }
}

/// What the audio thread needs (lives in a Box while the thread runs).
struct Shared {
    api: Api,
    read: AudioRead,
    device: usize,
}

static RUN: AtomicBool = AtomicBool::new(false);
static THREAD: AtomicUsize = AtomicUsize::new(0);
static SHARED: AtomicUsize = AtomicUsize::new(0);
/// Volume in percent (0..200).
static VOLUME: AtomicU32 = AtomicU32::new(100);
/// GetTickCount64 of the last mod update while sound should play (0 = silent).
static ALIVE_MS: AtomicU64 = AtomicU64::new(0);
static STARTED_LOGGED: AtomicBool = AtomicBool::new(false);

unsafe extern "system" fn thread(arg: *mut c_void) -> u32 {
    let sh = &*(arg as *const Shared);
    let mut pcm: Vec<i16> = alloc::vec![0; FRAMES * 2 * BUFFERS];
    let mut fl: Vec<f32> = alloc::vec![0.0; FRAMES * 2];
    let mut hdr: Vec<WaveHdr> = (0..BUFFERS)
        .map(|i| WaveHdr {
            data: pcm.as_mut_ptr().add(i * FRAMES * 2) as *mut u8,
            len: (FRAMES * 4) as u32,
            recorded: 0,
            user: 0,
            flags: 0,
            loops: 0,
            next: core::ptr::null_mut(),
            reserved: 0,
        })
        .collect();
    for h in hdr.iter_mut() {
        (sh.api.prepare)(sh.device, h, core::mem::size_of::<WaveHdr>() as u32);
    }
    // all buffers start free (not in the queue)
    while RUN.load(Ordering::Acquire) {
        let mut wrote = false;
        for (i, h) in hdr.iter_mut().enumerate() {
            if h.flags & WHDR_INQUEUE != 0 {
                continue;
            }
            // always pull, so libfpv's audio clock keeps up; output silence when stale
            (sh.read)(fl.as_mut_ptr(), FRAMES as u32);
            let alive = ALIVE_MS.load(Ordering::Relaxed);
            let now = (sh.api.tick_count)();
            let vol = if alive != 0 && now.saturating_sub(alive) < STALE_MS { VOLUME.load(Ordering::Relaxed) as f32 / 100.0 } else { 0.0 };
            let out = &mut pcm[i * FRAMES * 2..(i + 1) * FRAMES * 2];
            for (o, s) in out.iter_mut().zip(fl.iter()) {
                let v = (s * vol).clamp(-1.0, 1.0);
                *o = (v * 32767.0) as i16;
            }
            h.flags &= !WHDR_DONE;
            (sh.api.write)(sh.device, h, core::mem::size_of::<WaveHdr>() as u32);
            wrote = true;
        }
        if !wrote {
            (sh.api.sleep)(2);
        }
    }
    (sh.api.reset)(sh.device);
    for h in hdr.iter_mut() {
        (sh.api.unprepare)(sh.device, h, core::mem::size_of::<WaveHdr>() as u32);
    }
    drop(pcm);
    0
}

/// Starts the sound thread (no-op if it runs). `configure` / `read`: libfpv's functions.
pub fn start(configure: AudioConfigure, read: AudioRead) {
    if RUN.load(Ordering::Acquire) {
        return;
    }
    let Some(api) = (unsafe { Api::load() }) else {
        noclip::log!("noclip fpv drone: no winmm waveOut: no drone sound");
        return;
    };
    if unsafe { configure(RATE, 2) } != 0 {
        noclip::log!("noclip fpv drone: libfpv audio configure failed: no drone sound");
        return;
    }
    let fmt = WaveFormatEx { tag: 1, channels: 2, rate: RATE, bytes_per_sec: RATE * 4, block_align: 4, bits: 16, cb_size: 0 };
    let mut device = 0usize;
    let r = unsafe { (api.open)(&mut device, WAVE_MAPPER, &fmt, 0, 0, 0) };
    if r != 0 || device == 0 {
        noclip::log!("noclip fpv drone: waveOutOpen failed ({}): no drone sound", r);
        return;
    }
    let sh = alloc::boxed::Box::into_raw(alloc::boxed::Box::new(Shared { api, read, device }));
    RUN.store(true, Ordering::Release);
    let h = unsafe { ((*sh).api.create_thread)(core::ptr::null_mut(), 0, thread, sh as *mut c_void, 0, core::ptr::null_mut()) };
    if h == 0 {
        RUN.store(false, Ordering::Release);
        unsafe {
            ((*sh).api.close)(device);
            drop(alloc::boxed::Box::from_raw(sh));
        }
        noclip::log!("noclip fpv drone: could not start the sound thread");
        return;
    }
    THREAD.store(h, Ordering::Release);
    SHARED.store(sh as usize, Ordering::Release);
    if !STARTED_LOGGED.swap(true, Ordering::Relaxed) {
        noclip::log!("noclip fpv drone: libfpv drone sound on (waveOut 44.1 kHz stereo)");
    }
}

/// Stops and joins the sound thread.
pub fn stop() {
    if !RUN.swap(false, Ordering::AcqRel) {
        return;
    }
    let h = THREAD.swap(0, Ordering::AcqRel);
    let sh = SHARED.swap(0, Ordering::AcqRel) as *mut Shared;
    if sh.is_null() {
        return;
    }
    unsafe {
        if h != 0 {
            ((*sh).api.wait)(h, 2000);
            ((*sh).api.close_handle)(h);
        }
        ((*sh).api.close)((*sh).device);
        drop(alloc::boxed::Box::from_raw(sh));
    }
    ALIVE_MS.store(0, Ordering::Relaxed);
}

pub fn running() -> bool {
    RUN.load(Ordering::Acquire)
}

/// Called on each mod update: `playing` false = silence (paused, sound off).
pub fn alive(playing: bool, volume_percent: f32) {
    VOLUME.store(volume_percent.clamp(0.0, 200.0) as u32, Ordering::Relaxed);
    let sh = SHARED.load(Ordering::Acquire) as *const Shared;
    if sh.is_null() {
        return;
    }
    let now = if playing { unsafe { ((*sh).api.tick_count)() } } else { 0 };
    ALIVE_MS.store(now, Ordering::Relaxed);
}
