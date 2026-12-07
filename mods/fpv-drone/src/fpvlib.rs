//! libfpv (<https://github.com/hammerill/libfpv>, GPL-3.0-or-later): real Betaflight firmware in
//! the loop, on its own 1 kHz simulation thread, with the pilot's radio or gamepad read by its own
//! (hidden) SDL3. The mod only gives it the world (the game's line probe) and draws what it returns.
//!
//! `libfpv.dll` is a MinGW build with its runtimes linked in. It lives in
//! `mods\noclip-fpv-drone\libfpv\` (a sub-folder, so the loader doesn't take it for a mod) and
//! is loaded with kernel32's own `LoadLibraryExW` the first time the libfpv engine flies. Its
//! functions are looked up by name; the structs are read at the offsets of `libfpv.h` 1.5.4
//! (ABI 1), checked below with `struct_size`.
//!
//! The pilot's setup (radio mapping, Betaflight tune, quad preset) is libfpv's shared folder,
//! `%APPDATA%\libfpv`: what the pilot sets in libfpv's own demo (F8 there) or in Betaflight
//! Configurator (`ws://localhost:5761`) is what flies here.

use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;
use core::ffi::c_void;
use core::sync::atomic::{AtomicPtr, Ordering};

use noclip::Vec3;

use crate::fmath::*;
use crate::sim::World;

// --- libfpv.h, 1.5.4 / ABI 1 ---------------------------------------------------------------------

const ABI: u32 = 1;

const FPV_AXIS_POS_X: u32 = 0;
const FPV_AXIS_POS_Y: u32 = 2;
const FPV_AXIS_POS_Z: u32 = 4;
const FPV_LOG_INFO: u32 = 1;
const FPV_INIT_NO_LENS_DISTORTION: u32 = 1 << 3;

pub const FPV_DRONE_ARMED: u32 = 1 << 0;
pub const FPV_DRONE_FAILSAFE: u32 = 1 << 1;
pub const FPV_DRONE_CRASHED: u32 = 1 << 2;
pub const FPV_DRONE_TURTLE: u32 = 1 << 8;
pub const FPV_DRONE_OSD_DISABLED: u32 = 1 << 9;

/// sizeof / offsetof as MinGW x64 lays them out (checked with the header).
mod off {
    pub const CONFIG_SIZE: usize = 96;
    pub const CFG_DATA_DIR: usize = 8;
    pub const CFG_COORDS: usize = 16;
    pub const CFG_LOG: usize = 32;
    pub const CFG_LOG_USER: usize = 40;
    pub const CFG_LOG_LEVEL: usize = 48;
    pub const CFG_FLAGS: usize = 68;
    pub const CFG_HOST_NAME: usize = 72;
    pub const CFG_HOST_BUILD: usize = 80;
    pub const CFG_HOST_URL: usize = 88;

    pub const DESC_SIZE: usize = 56;
    pub const DESC_POSITION: usize = 16;
    pub const DESC_ROTATION: usize = 28;
    pub const DESC_PILOT: usize = 44;

    pub const FRAME_SIZE: usize = 4624;
    pub const FR_FLAGS: usize = 16;
    pub const FR_ARMING_TEXT: usize = 24;
    pub const FR_POSITION: usize = 120;
    pub const FR_ROTATION: usize = 132;
    pub const FR_VELOCITY: usize = 148;
    pub const FR_SPEED_KMH: usize = 172;
    pub const FR_ALTITUDE: usize = 176;
    pub const FR_CAMERA: usize = 180;
    pub const FR_CHASE_CAMERA: usize = 268;
    pub const FR_BATTERY: usize = 620;
    pub const FR_IMPACT_COUNT: usize = 660;
    pub const FR_OSD: usize = 1368;
    pub const FR_OSD_REVISION: usize = 1848;

    // fpv_camera
    pub const CAM_POSITION: usize = 0;
    pub const CAM_FORWARD: usize = 28;
    pub const CAM_UP: usize = 40;
    pub const CAM_FOV_Y: usize = 64;
    pub const CAM_NEAR: usize = 72;

    // fpv_battery_state
    pub const BAT_VOLTAGE: usize = 0;
    pub const BAT_CELL_VOLTAGE: usize = 4;

    // fpv_raycast_hit
    pub const HIT_DISTANCE: usize = 0;
    pub const HIT_NORMAL: usize = 4;
    pub const HIT_MATERIAL: usize = 16;
    pub const HIT_OBJECT: usize = 20;
}

pub const OSD_ROWS: usize = 16;
pub const OSD_COLS: usize = 30;

type LogFn = unsafe extern "C" fn(*mut c_void, u32, *const u8);
type RayFn = unsafe extern "C" fn(*mut c_void, *const f32, *const f32, f32, *mut u8) -> i32;

/// The libfpv functions the mod uses.
struct Api {
    abi_version: unsafe extern "C" fn() -> u32,
    version_string: unsafe extern "C" fn() -> *const u8,
    last_error: unsafe extern "C" fn() -> *const u8,
    global_config_defaults: unsafe extern "C" fn(*mut u8),
    shared_data_dir: unsafe extern "C" fn(*mut u8, u32) -> i32,
    global_init: unsafe extern "C" fn(*const u8) -> i32,
    is_initialized: unsafe extern "C" fn() -> i32,
    set_raycast: unsafe extern "C" fn(Option<RayFn>, *mut c_void),
    drone_desc_defaults: unsafe extern "C" fn(*mut u8),
    drone_create: unsafe extern "C" fn(*const u8, *mut *mut c_void) -> i32,
    drone_delete: unsafe extern "C" fn(*mut c_void) -> i32,
    drone_reset: unsafe extern "C" fn(*mut c_void, *const f32, *const f32) -> i32,
    drone_repair: unsafe extern "C" fn(*mut c_void) -> i32,
    drone_push: unsafe extern "C" fn(*mut c_void, *const f32, i32) -> i32,
    drone_set_pilot_position: unsafe extern "C" fn(*mut c_void, *const f32) -> i32,
    drone_tick: unsafe extern "C" fn(*mut c_void, f32, *mut u8) -> i32,
    set_paused: unsafe extern "C" fn(i32),
    set_time_scale: unsafe extern "C" fn(f32),
    input_set_channels: unsafe extern "C" fn(*const f32, u32),
    input_clear_channels: unsafe extern "C" fn(),
    audio_configure: unsafe extern "C" fn(u32, u32) -> i32,
    audio_read: unsafe extern "C" fn(*mut f32, u32) -> u32,
    set_view: unsafe extern "C" fn(u32),
}

/// Looks up `name` in the loaded libfpv.
unsafe fn sym(base: *const u8, name: &str) -> Result<usize, String> {
    match noclip::host::find_export(base, name) {
        Some(p) if !p.is_null() => Ok(p as usize),
        _ => Err(alloc::format!("libfpv.dll has no {name} (wrong version?)")),
    }
}

impl Api {
    unsafe fn load(base: *const u8) -> Result<Self, String> {
        macro_rules! f {
            ($n:literal) => {
                core::mem::transmute(sym(base, $n)?)
            };
        }
        Ok(Self {
            abi_version: f!("fpv_abi_version"),
            version_string: f!("fpv_version_string"),
            last_error: f!("fpv_last_error"),
            global_config_defaults: f!("fpv_global_config_defaults"),
            shared_data_dir: f!("fpv_shared_data_dir"),
            global_init: f!("fpv_global_init"),
            is_initialized: f!("fpv_is_initialized"),
            set_raycast: f!("fpv_world_set_raycast_callback"),
            drone_desc_defaults: f!("fpv_drone_desc_defaults"),
            drone_create: f!("fpv_drone_create"),
            drone_delete: f!("fpv_drone_delete"),
            drone_reset: f!("fpv_drone_reset"),
            drone_repair: f!("fpv_drone_repair"),
            drone_push: f!("fpv_drone_push"),
            drone_set_pilot_position: f!("fpv_drone_set_pilot_position"),
            drone_tick: f!("fpv_drone_tick"),
            set_paused: f!("fpv_set_paused"),
            set_time_scale: f!("fpv_set_time_scale"),
            input_set_channels: f!("fpv_input_set_channels"),
            input_clear_channels: f!("fpv_input_clear_channels"),
            audio_configure: f!("fpv_audio_configure"),
            audio_read: f!("fpv_audio_read"),
            set_view: f!("fpv_set_view"),
        })
    }
}

/// A C string libfpv returned (UTF-8, or close enough for a log line).
unsafe fn c_str(p: *const u8) -> String {
    if p.is_null() {
        return String::new();
    }
    let mut n = 0;
    while n < 1024 && *p.add(n) != 0 {
        n += 1;
    }
    String::from_utf8_lossy(core::slice::from_raw_parts(p, n)).into_owned()
}

fn wide(s: &str) -> Vec<u16> {
    s.encode_utf16().chain(core::iter::once(0)).collect()
}

// --- Callbacks -----------------------------------------------------------------------------------

/// libfpv's log, into the mod's log. Any thread (the log is locked).
unsafe extern "C" fn on_log(_: *mut c_void, level: u32, msg: *const u8) {
    let lvl = ["debug", "info", "warn", "error"].get(level as usize).copied().unwrap_or("?");
    noclip::log!("libfpv {}: {}", lvl, c_str(msg).trim_end());
}

/// The world the rays are cast in while the mod is inside a libfpv call (null otherwise).
static WORLD: AtomicPtr<c_void> = AtomicPtr::new(core::ptr::null_mut());

/// A ray of libfpv's: what the game's line probe hits. Host thread, inside libfpv calls only.
unsafe extern "C" fn on_ray(_: *mut c_void, origin: *const f32, dir: *const f32, max: f32, out: *mut u8) -> i32 {
    let w = WORLD.load(Ordering::Acquire) as *mut &mut dyn World;
    if w.is_null() || origin.is_null() || dir.is_null() || out.is_null() || !(max > 0.0) {
        return 0;
    }
    let o = Vec3::new(*origin, *origin.add(1), *origin.add(2));
    let d = Vec3::new(*dir, *dir.add(1), *dir.add(2));
    if !(o.is_finite() && d.is_finite()) {
        return 0;
    }
    let max = max.min(2000.0);
    let Some((at, n)) = (**w).sweep(o, o + norm(d) * max) else { return 0 };
    let dist = at.distance(o);
    if !(dist <= max) {
        return 0;
    }
    // the normal faces the ray's origin
    let n = if dot(n, d) > 0.0 { n * -1.0 } else { n };
    wf(out, off::HIT_DISTANCE, dist);
    wv(out, off::HIT_NORMAL, n);
    *out.add(off::HIT_MATERIAL) = 0;
    (out.add(off::HIT_OBJECT) as *mut u32).write_unaligned(0);
    1
}

unsafe fn wf(p: *mut u8, o: usize, v: f32) {
    (p.add(o) as *mut f32).write_unaligned(v)
}
unsafe fn wv(p: *mut u8, o: usize, v: Vec3) {
    wf(p, o, v.x);
    wf(p, o + 4, v.y);
    wf(p, o + 8, v.z);
}
fn rf(b: &[u8], o: usize) -> f32 {
    f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}
fn ru(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}
fn rv(b: &[u8], o: usize) -> Vec3 {
    Vec3::new(rf(b, o), rf(b, o + 4), rf(b, o + 8))
}
fn put(b: &mut [u8], o: usize, bytes: &[u8]) {
    b[o..o + bytes.len()].copy_from_slice(bytes);
}

fn dot(a: Vec3, b: Vec3) -> f32 {
    a.x * b.x + a.y * b.y + a.z * b.z
}

// --- Quaternions (x, y, z, w), host axes: right = +X, forward = +Y, up = +Z ----------------------

/// The quaternion that turns the host axes (X right, Y forward, Z up) onto (right, fwd, up).
pub fn quat_of(fwd: Vec3, up: Vec3) -> [f32; 4] {
    let (f, u) = orthonormal(fwd, up);
    let r = right_of(f, u);
    // rotation matrix columns: X -> r, Y -> f, Z -> u
    let (m00, m01, m02) = (r.x, f.x, u.x);
    let (m10, m11, m12) = (r.y, f.y, u.y);
    let (m20, m21, m22) = (r.z, f.z, u.z);
    let tr = m00 + m11 + m22;
    let q = if tr > 0.0 {
        let s = sqrt(tr + 1.0) * 2.0;
        [(m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s]
    } else if m00 > m11 && m00 > m22 {
        let s = sqrt(1.0 + m00 - m11 - m22) * 2.0;
        [0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s]
    } else if m11 > m22 {
        let s = sqrt(1.0 + m11 - m00 - m22) * 2.0;
        [(m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s]
    } else {
        let s = sqrt(1.0 + m22 - m00 - m11) * 2.0;
        [(m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s]
    };
    let n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if n > 1e-6 {
        [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
    } else {
        [0.0, 0.0, 0.0, 1.0]
    }
}

/// `v` turned by the quaternion `q`.
pub fn quat_rotate(q: [f32; 4], v: Vec3) -> Vec3 {
    let (x, y, z, w) = (q[0], q[1], q[2], q[3]);
    let u = Vec3::new(x, y, z);
    let t = cross(u, v) * 2.0;
    v + t * w + cross(u, t)
}

/// (fwd, up) of the quaternion `q`.
pub fn basis_of_quat(q: [f32; 4]) -> (Vec3, Vec3) {
    (quat_rotate(q, Vec3::new(0.0, 1.0, 0.0)), quat_rotate(q, Vec3::new(0.0, 0.0, 1.0)))
}

fn sqrt(x: f32) -> f32 {
    libm::sqrtf(x)
}

// --- The library ---------------------------------------------------------------------------------

/// What one tick of libfpv gives the mod.
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub flags: u32,
    pub pos: Vec3,
    pub vel: Vec3,
    pub fwd: Vec3,
    pub up: Vec3,
    pub speed_kmh: f32,
    pub altitude: f32,
    /// The FPV camera: position, forward, up, vertical field of view (deg), near plane.
    pub cam_pos: Vec3,
    pub cam_fwd: Vec3,
    pub cam_up: Vec3,
    pub cam_fov: f32,
    pub cam_near: f32,
    pub voltage: f32,
    pub cell_voltage: f32,
    pub impacts: u32,
}

impl Pose {
    pub fn armed(&self) -> bool {
        self.flags & FPV_DRONE_ARMED != 0
    }
}

pub struct Lib {
    api: Api,
    drone: *mut c_void,
    frame: Vec<u8>,
    /// Last arming text and flags logged.
    pub arming_text: String,
    pub logged_flags: u32,
    pub time_scale: f32,
    pub paused: bool,
    /// The view last passed to fpv_set_view.
    view: u32,
}

/// Where libfpv.dll is: `<larp>\mods\noclip-fpv-drone\libfpv\libfpv.dll`.
pub fn dll_path() -> String {
    let mut p = noclip::files::game_folder();
    p.push_str("mods\\noclip-fpv-drone\\libfpv\\libfpv.dll");
    p
}

/// The `data_dir` libfpv keeps (it is read during init only, but stays put anyway).
static mut DATA_DIR: [u8; 1024] = [0; 1024];
static HOST_NAME: &[u8] = b"Noclip FPV Drone (GTA VI, larp)\0";
static HOST_BUILD: &[u8] = concat!(env!("CARGO_PKG_VERSION"), "\0").as_bytes();
static HOST_URL: &[u8] = b"\0";

impl Lib {
    /// Loads libfpv.dll and starts libfpv (once per game session).
    pub fn start() -> Result<Self, String> {
        let path = dll_path();
        // kernel32's own loader: the game's import slot only loads the DLLs larp allows
        let load = unsafe { noclip::host::resolve_proc("kernel32.dll", "LoadLibraryExW") }.ok_or_else(|| String::from("no LoadLibraryExW"))?;
        let load: unsafe extern "system" fn(*const u16, usize, u32) -> usize = unsafe { core::mem::transmute(load) };
        let w = wide(&path);
        // LOAD_WITH_ALTERED_SEARCH_PATH: its own folder first for anything it needs
        let base = unsafe { load(w.as_ptr(), 0, 0x8) };
        if base == 0 {
            return Err(alloc::format!("could not load {path}"));
        }
        let api = unsafe { Api::load(base as *const u8)? };
        let abi = unsafe { (api.abi_version)() };
        let version = unsafe { c_str((api.version_string)()) };
        noclip::log!("noclip fpv drone: libfpv {} (ABI {}) loaded from {}", version, abi, path);
        if abi != ABI {
            return Err(alloc::format!("libfpv ABI {abi}, the mod knows ABI {ABI}"));
        }
        if unsafe { (api.is_initialized)() } == 0 {
            let mut cfg = vec![0u8; off::CONFIG_SIZE + 64];
            unsafe { (api.global_config_defaults)(cfg.as_mut_ptr()) };
            if ru(&cfg, 0) as usize != off::CONFIG_SIZE {
                return Err(alloc::format!("libfpv config is {} bytes, the mod knows {}", ru(&cfg, 0), off::CONFIG_SIZE));
            }
            let dir = unsafe { &mut *core::ptr::addr_of_mut!(DATA_DIR) };
            if unsafe { (api.shared_data_dir)(dir.as_mut_ptr(), dir.len() as u32) } != 0 {
                return Err(String::from("libfpv found no shared settings folder (%APPDATA%\\libfpv)"));
            }
            noclip::log!("noclip fpv drone: libfpv settings folder {}", unsafe { c_str(dir.as_ptr()) });
            put(&mut cfg, off::CFG_DATA_DIR, &(dir.as_ptr() as u64).to_le_bytes());
            // GTA: X east (right), Z up, Y north (forward), metres
            put(&mut cfg, off::CFG_COORDS, &FPV_AXIS_POS_X.to_le_bytes());
            put(&mut cfg, off::CFG_COORDS + 4, &FPV_AXIS_POS_Z.to_le_bytes());
            put(&mut cfg, off::CFG_COORDS + 8, &FPV_AXIS_POS_Y.to_le_bytes());
            put(&mut cfg, off::CFG_COORDS + 12, &1.0f32.to_le_bytes());
            put(&mut cfg, off::CFG_LOG, &(on_log as LogFn as usize as u64).to_le_bytes());
            put(&mut cfg, off::CFG_LOG_USER, &0u64.to_le_bytes());
            put(&mut cfg, off::CFG_LOG_LEVEL, &FPV_LOG_INFO.to_le_bytes());
            // no lens pass is drawn (yet): keep the chosen field of view
            let flags = ru(&cfg, off::CFG_FLAGS) | FPV_INIT_NO_LENS_DISTORTION;
            put(&mut cfg, off::CFG_FLAGS, &flags.to_le_bytes());
            put(&mut cfg, off::CFG_HOST_NAME, &(HOST_NAME.as_ptr() as u64).to_le_bytes());
            put(&mut cfg, off::CFG_HOST_BUILD, &(HOST_BUILD.as_ptr() as u64).to_le_bytes());
            put(&mut cfg, off::CFG_HOST_URL, &(HOST_URL.as_ptr() as u64).to_le_bytes());
            let r = unsafe { (api.global_init)(cfg.as_ptr()) };
            if r != 0 && r != -3 {
                return Err(alloc::format!("libfpv init failed ({}): {}", r, unsafe { c_str((api.last_error)()) }));
            }
            noclip::log!("noclip fpv drone: libfpv started (Betaflight on its own thread, radio and pad read by libfpv)");
        }
        unsafe { (api.set_raycast)(Some(on_ray as RayFn), core::ptr::null_mut()) };
        Ok(Self {
            api,
            drone: core::ptr::null_mut(),
            frame: vec![0u8; off::FRAME_SIZE + 256],
            arming_text: String::new(),
            logged_flags: u32::MAX,
            time_scale: 1.0,
            paused: false,
            view: u32::MAX,
        })
    }

    fn with_world<R>(world: &mut dyn World, f: impl FnOnce() -> R) -> R {
        let mut w: &mut dyn World = world;
        // SAFETY: the pointer is only used by on_ray, inside f, on this thread.
        WORLD.store(&mut w as *mut &mut dyn World as *mut c_void, Ordering::Release);
        let r = f();
        WORLD.store(core::ptr::null_mut(), Ordering::Release);
        r
    }

    fn err(&self, what: &str, r: i32) -> String {
        alloc::format!("libfpv {} failed ({}): {}", what, r, unsafe { c_str((self.api.last_error)()) })
    }

    pub fn has_drone(&self) -> bool {
        !self.drone.is_null()
    }

    /// Creates the drone (libfpv has one at most) resting at `pos`, facing `fwd`, pilot at `pilot`.
    pub fn create(&mut self, world: &mut dyn World, pos: Vec3, fwd: Vec3, up: Vec3, pilot: Vec3) -> Result<(), String> {
        self.delete();
        let mut desc = vec![0u8; off::DESC_SIZE + 64];
        unsafe { (self.api.drone_desc_defaults)(desc.as_mut_ptr()) };
        let q = quat_of(fwd, up);
        for (i, v) in [pos.x, pos.y, pos.z].iter().enumerate() {
            put(&mut desc, off::DESC_POSITION + 4 * i, &v.to_le_bytes());
        }
        for (i, v) in q.iter().enumerate() {
            put(&mut desc, off::DESC_ROTATION + 4 * i, &v.to_le_bytes());
        }
        for (i, v) in [pilot.x, pilot.y, pilot.z].iter().enumerate() {
            put(&mut desc, off::DESC_PILOT + 4 * i, &v.to_le_bytes());
        }
        let mut d: *mut c_void = core::ptr::null_mut();
        let api = &self.api;
        let r = Self::with_world(world, || unsafe { (api.drone_create)(desc.as_ptr(), &mut d) });
        if r != 0 || d.is_null() {
            return Err(self.err("drone create", r));
        }
        self.drone = d;
        self.view = u32::MAX;
        self.logged_flags = u32::MAX;
        self.arming_text.clear();
        Ok(())
    }

    pub fn delete(&mut self) {
        // the sound thread reads the drone's audio: stopped (joined) first
        crate::sound::stop();
        if !self.drone.is_null() {
            unsafe { (self.api.drone_delete)(self.drone) };
            self.drone = core::ptr::null_mut();
        }
    }

    /// Teleports the drone (zero velocity, then `vel` if not zero).
    pub fn reset(&mut self, world: &mut dyn World, pos: Vec3, fwd: Vec3, up: Vec3, vel: Vec3) -> Result<(), String> {
        if self.drone.is_null() {
            return Err(String::from("no libfpv drone"));
        }
        let p = [pos.x, pos.y, pos.z];
        let q = quat_of(fwd, up);
        let (api, d) = (&self.api, self.drone);
        let r = Self::with_world(world, || unsafe { (api.drone_reset)(d, p.as_ptr(), q.as_ptr()) });
        if r != 0 {
            return Err(self.err("drone reset", r));
        }
        if vel.length() > 0.01 && vel.is_finite() {
            let v = [vel.x, vel.y, vel.z];
            unsafe { (self.api.drone_push)(d, v.as_ptr(), 1) };
        }
        Ok(())
    }

    pub fn repair(&mut self) {
        if !self.drone.is_null() {
            unsafe { (self.api.drone_repair)(self.drone) };
        }
    }

    pub fn set_pilot(&mut self, at: Vec3) {
        if !self.drone.is_null() {
            let p = [at.x, at.y, at.z];
            unsafe { (self.api.drone_set_pilot_position)(self.drone, p.as_ptr()) };
        }
    }

    /// Starts libfpv's drone sound (motors, beeper) on the mod's own audio thread.
    pub fn start_sound(&mut self) {
        if !self.drone.is_null() {
            crate::sound::start(self.api.audio_configure, self.api.audio_read);
        }
    }

    /// The view on screen, for where libfpv hears the drone from: FPV (true) or chase.
    pub fn set_view(&mut self, fpv: bool) {
        let v = if fpv { 0 } else { 1 };
        if v != self.view {
            self.view = v;
            unsafe { (self.api.set_view)(v) };
        }
    }

    pub fn set_paused(&mut self, paused: bool) {
        if paused != self.paused {
            self.paused = paused;
            unsafe { (self.api.set_paused)(paused as i32) };
        }
    }

    /// Injects radio channels (AETR + AUX1.., -1..1); they win over the radio / pad while fresher
    /// than 0.5 s.
    pub fn set_channels(&mut self, ch: &[f32]) {
        unsafe { (self.api.input_set_channels)(ch.as_ptr(), ch.len() as u32) };
    }

    /// Gives the sticks back to the radio / pad.
    pub fn clear_channels(&mut self) {
        unsafe { (self.api.input_clear_channels)() };
    }

    pub fn set_time_scale(&mut self, s: f32) {
        let s = s.clamp(0.05, 4.0);
        if (s - self.time_scale).abs() > 1e-4 {
            self.time_scale = s;
            unsafe { (self.api.set_time_scale)(s) };
        }
    }

    /// One presentation tick (the simulation itself runs on libfpv's thread): the pose to draw.
    pub fn tick(&mut self, world: &mut dyn World, dt: f32) -> Result<Pose, String> {
        if self.drone.is_null() {
            return Err(String::from("no libfpv drone"));
        }
        let f = &mut self.frame;
        f.fill(0);
        put(f, 0, &(off::FRAME_SIZE as u32).to_le_bytes());
        let (api, d, fp) = (&self.api, self.drone, f.as_mut_ptr());
        let r = Self::with_world(world, || unsafe { (api.drone_tick)(d, dt.clamp(0.0, 0.25), fp) });
        if r != 0 {
            return Err(self.err("drone tick", r));
        }
        let b = &self.frame;
        let q = [rf(b, off::FR_ROTATION), rf(b, off::FR_ROTATION + 4), rf(b, off::FR_ROTATION + 8), rf(b, off::FR_ROTATION + 12)];
        let (fwd, up) = basis_of_quat(q);
        let cam = off::FR_CAMERA;
        Ok(Pose {
            flags: ru(b, off::FR_FLAGS),
            pos: rv(b, off::FR_POSITION),
            vel: rv(b, off::FR_VELOCITY),
            fwd,
            up,
            speed_kmh: rf(b, off::FR_SPEED_KMH),
            altitude: rf(b, off::FR_ALTITUDE),
            cam_pos: rv(b, cam + off::CAM_POSITION),
            cam_fwd: rv(b, cam + off::CAM_FORWARD),
            cam_up: rv(b, cam + off::CAM_UP),
            cam_fov: rf(b, cam + off::CAM_FOV_Y),
            cam_near: rf(b, cam + off::CAM_NEAR),
            voltage: rf(b, off::FR_BATTERY + off::BAT_VOLTAGE),
            cell_voltage: rf(b, off::FR_BATTERY + off::BAT_CELL_VOLTAGE),
            impacts: ru(b, off::FR_IMPACT_COUNT),
        })
    }

    /// Why Betaflight won't arm ("THROTTLE ANGLE"...), empty when it can.
    pub fn arming_disable_text(&self) -> String {
        let b = &self.frame[off::FR_ARMING_TEXT..off::FR_ARMING_TEXT + 96];
        let n = b.iter().position(|&c| c == 0).unwrap_or(b.len());
        String::from_utf8_lossy(&b[..n]).into_owned()
    }

    /// The Betaflight OSD of the last tick: 16 rows of 30 characters (Betaflight font codes),
    /// and its revision (changes whenever a character does).
    pub fn osd(&self) -> (&[u8], u32) {
        (&self.frame[off::FR_OSD..off::FR_OSD + OSD_ROWS * OSD_COLS], ru(&self.frame, off::FR_OSD_REVISION))
    }

    /// The chase camera libfpv suggests: (position, forward, up, fov).
    #[allow(dead_code)]
    pub fn chase_camera(&self) -> (Vec3, Vec3, Vec3, f32) {
        let c = off::FR_CHASE_CAMERA;
        let b = &self.frame;
        (rv(b, c + off::CAM_POSITION), rv(b, c + off::CAM_FORWARD), rv(b, c + off::CAM_UP), rf(b, c + off::CAM_FOV_Y))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Vec3, b: Vec3) -> bool {
        a.distance(b) < 1e-4
    }

    #[test]
    fn quaternion_round_trip() {
        let cases = [
            (Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)),
            (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0)),
            (norm(Vec3::new(0.3, 0.8, -0.5)), norm(Vec3::new(0.1, 0.4, 0.9))),
            (Vec3::new(0.0, 0.0, 1.0), Vec3::new(0.0, -1.0, 0.0)),
            (Vec3::new(0.0, -1.0, 0.0), Vec3::new(0.0, 0.0, -1.0)),
        ];
        for (f, u) in cases {
            let (f, u) = orthonormal(f, u);
            let (f2, u2) = basis_of_quat(quat_of(f, u));
            assert!(close(f, f2) && close(u, u2), "{f:?} {u:?} -> {f2:?} {u2:?}");
        }
    }

    #[test]
    fn identity_is_host_axes() {
        let q = quat_of(Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0));
        assert!((q[3] - 1.0).abs() < 1e-5);
    }
}
