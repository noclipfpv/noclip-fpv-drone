//! Reads the controller straight from Windows (XInput), before the game sees it.
//!
//! The game's control actions come with GTA VI's own stick dead zone (about a quarter of the
//! travel) and response curve, which a mod can't undo: fine for walking, far too coarse for an FPV
//! quad flown with a radio. VIctory reads the pads with `XInputGetState` from `xinput1_4.dll` and
//! passes the raw values to the game, so that DLL is loaded in the process: the mod calls the same
//! function and gets the sticks exactly as Windows reports them (a radio remapped as an Xbox 360
//! pad included), with no dead zone but the mod's own.

use core::sync::atomic::{AtomicUsize, Ordering};

use crate::sim::Axes;

/// `XINPUT_STATE`: packet number, then `XINPUT_GAMEPAD`.
#[repr(C)]
#[derive(Default)]
struct XInputState {
    packet: u32,
    buttons: u16,
    left_trigger: u8,
    right_trigger: u8,
    lx: i16,
    ly: i16,
    rx: i16,
    ry: i16,
}

type GetState = unsafe extern "system" fn(u32, *mut XInputState) -> u32;

/// `XInputGetState` once found (0: not looked up yet, 1: not available).
static GET_STATE: AtomicUsize = AtomicUsize::new(0);
const UNAVAILABLE: usize = 1;

fn get_state() -> Option<GetState> {
    let mut p = GET_STATE.load(Ordering::Acquire);
    if p == 0 {
        p = UNAVAILABLE;
        for dll in ["xinput1_4.dll", "xinput1_3.dll", "xinput9_1_0.dll"] {
            // SAFETY: looks up an export of a module already loaded in this Windows process.
            if let Some(f) = unsafe { noclip::host::resolve_proc(dll, "XInputGetState") } {
                p = f as usize;
                break;
            }
        }
        GET_STATE.store(p, Ordering::Release);
    }
    if p == UNAVAILABLE {
        None
    } else {
        // SAFETY: `p` is the address of XInputGetState, whose signature this is.
        Some(unsafe { core::mem::transmute::<usize, GetState>(p) })
    }
}

/// Whether direct reading works in this process.
pub fn available() -> bool {
    get_state().is_some()
}

fn read_slot(f: GetState, slot: u32) -> Option<Axes> {
    let mut s = XInputState::default();
    // SAFETY: `s` is a valid XINPUT_STATE for XInputGetState to fill.
    if unsafe { f(slot, &mut s) } != 0 {
        return None;
    }
    let v = |x: i16| (f32::from(x) / 32767.0).clamp(-1.0, 1.0);
    Some(Axes { left_x: v(s.lx), left_y: v(s.ly), right_x: v(s.rx), right_y: v(s.ry) })
}

/// The sticks of controller `slot` (0..=3), or of the first one connected when `slot` is `None`;
/// with the slot that answered. `None` when no controller answers.
pub fn read(slot: Option<u32>) -> Option<(Axes, u32)> {
    let f = get_state()?;
    match slot {
        Some(s) => read_slot(f, s.min(3)).map(|a| (a, s.min(3))),
        None => (0..4).find_map(|s| read_slot(f, s).map(|a| (a, s))),
    }
}

/// `XINPUT_GAMEPAD_Y`.
pub const BUTTON_Y: u16 = 0x8000;

/// Whether any connected controller holds one of `mask`'s buttons.
pub fn any_button(mask: u16) -> bool {
    let Some(f) = get_state() else { return false };
    (0..4).any(|slot| {
        let mut s = XInputState::default();
        // SAFETY: `s` is a valid XINPUT_STATE for XInputGetState to fill.
        unsafe { f(slot, &mut s) == 0 && s.buttons & mask != 0 }
    })
}
