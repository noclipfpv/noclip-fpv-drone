//! Debug switches for finding why the race gates disappear while the mod is loaded (v14).
//!
//! Each one turns off one thing the mod does to the game. They are read once at start from the
//! `[mod]` section of `mods\noclip_fpv_drone.toml` (key = "false" or false), all on by default,
//! and logged so the log says which test ran.

use core::sync::atomic::{AtomicBool, Ordering};

pub static AUTO_ARM: AtomicBool = AtomicBool::new(true);
pub static CAMERA_GUARD: AtomicBool = AtomicBool::new(true);
pub static FPV_HOOK: AtomicBool = AtomicBool::new(true);
pub static STREAMING_FOCUS: AtomicBool = AtomicBool::new(true);
pub static FREEZE: AtomicBool = AtomicBool::new(true);
pub static FLY_CONTROLS: AtomicBool = AtomicBool::new(true);
/// v15: leave the drone to the game while the race holds it frozen (countdown).
pub static WAIT_COUNTDOWN: AtomicBool = AtomicBool::new(true);

const ALL: [(&str, &AtomicBool); 7] = [
    ("debug_auto_arm", &AUTO_ARM),
    ("debug_camera_guard", &CAMERA_GUARD),
    ("debug_fpv_hook", &FPV_HOOK),
    ("debug_streaming_focus", &STREAMING_FOCUS),
    ("debug_freeze", &FREEZE),
    ("debug_fly_controls", &FLY_CONTROLS),
    ("debug_wait_countdown", &WAIT_COUNTDOWN),
];

pub fn on(f: &AtomicBool) -> bool {
    f.load(Ordering::Relaxed)
}

/// Reads the switches with `lookup` (key -> text) and logs them.
pub fn load(mut lookup: impl FnMut(&str) -> Option<alloc::string::String>) {
    for (k, f) in ALL {
        let v = match lookup(k) {
            Some(t) => !matches!(t.trim().trim_matches('"').to_ascii_lowercase().as_str(), "false" | "0" | "off" | "no"),
            None => true,
        };
        f.store(v, Ordering::Relaxed);
    }
    noclip::log!(
        "noclip fpv drone: debug switches: auto_arm={} camera_guard={} fpv_hook={} streaming_focus={} freeze={} fly_controls={} wait_countdown={}",
        on(&AUTO_ARM),
        on(&CAMERA_GUARD),
        on(&FPV_HOOK),
        on(&STREAMING_FOCUS),
        on(&FREEZE),
        on(&FLY_CONTROLS),
        on(&WAIT_COUNTDOWN)
    );
}
