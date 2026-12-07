//! Game script commands VIper's layout doesn't list yet, read from the drone race scripts
//! (`dronerace`, build 1.0.2.1). Each is checked before its first use: the handler must store the
//! command's own hash (`48 b9 <hash>`) where the scripts' build has it, else it is never called.

use core::sync::atomic::{AtomicU8, Ordering};

use noclip::__private::rt::command::{self as raw, Args, Handle};
use noclip::__private::rt::engine::rd;
use noclip::__private::rt::layout::{Command, Site};
use noclip::__private::rt::link::game_addr;
use noclip::Vec3;

struct Native {
    name: &'static str,
    hash: u64,
    handler: u32,
    movabs: u32,
    /// 0 unchecked, 1 good, 2 refused.
    state: AtomicU8,
}

impl Native {
    const fn new(name: &'static str, hash: u64, handler: u32, movabs: u32) -> Self {
        Self { name, hash, handler, movabs, state: AtomicU8::new(0) }
    }

    fn ok(&self) -> bool {
        match self.state.load(Ordering::Relaxed) {
            1 => true,
            2 => false,
            _ => {
                let a = game_addr(self.movabs);
                // SAFETY: reads 10 bytes of the game's code section.
                let good = unsafe {
                    rd::<u8>(a) == 0x48 && rd::<u8>(a + 1) == 0xb9 && rd::<u64>(a + 2) == self.hash
                };
                self.state.store(if good { 1 } else { 2 }, Ordering::Relaxed);
                if good {
                    noclip::log!("noclip fpv drone: game command {} found", self.name);
                } else {
                    noclip::log!("noclip fpv drone: game command {} not found at its address (another game build?); not used", self.name);
                }
                good
            }
        }
    }

    fn command(&self) -> Command {
        Command {
            name: self.name,
            hash: self.hash,
            handler: Site { name: self.name, rva: self.handler, bytes: &[0x56] },
            id: Site { name: self.name, rva: self.movabs, bytes: &[0x48, 0xb9] },
        }
    }

    /// Runs the command. `false` when it is not available.
    fn call(&self, a: &Args, results: u32) -> bool {
        self.call_ret(a, results).is_some()
    }

    /// Runs the command and returns its results. `None` when it is not available.
    fn call_ret(&self, a: &Args, results: u32) -> Option<raw::Results> {
        if !self.ok() {
            return None;
        }
        // SAFETY: the handler was checked to be this command's; the arguments follow the scripts'.
        Some(unsafe { raw::call(&self.command(), a, results) })
    }
}

static FREEZE_ENTITY_POSITION: Native = Native::new("FREEZE_ENTITY_POSITION", 0x294E_68AB_8261_0485, 0x03C0_8A00, 0x03C0_8A4B);
static IS_FIRST_PERSON_CAMERA_ACTIVE: Native = Native::new("IS_FIRST_PERSON_CAMERA_ACTIVE", 0xE391_F2AC_5DB3_E2CB, 0x03CD_41A0, 0x03CD_41F6);
static SET_ENTITY_ROTATION: Native = Native::new("SET_ENTITY_ROTATION", 0x0121_BBE1_6337_CEB2, 0x03C1_4D00, 0x03C1_4D5E);

/// Freezes (or frees) the entity's position, as the race countdown does: a frozen body gets no
/// physics step, so only what the mod writes moves it.
pub fn freeze(h: Handle, on: bool) -> bool {
    let mut a = Args::new();
    a.handle(h).bool(on);
    if let Some(orig) = crate::freezewatch::original() {
        if FREEZE_ENTITY_POSITION.ok() {
            // SAFETY: the copy of the checked handler; the arguments follow the scripts'.
            unsafe { raw::invoke(orig, &a, 0) };
            return true;
        }
    }
    FREEZE_ENTITY_POSITION.call(&a, 0)
}

/// Sets the entity's rotation: pitch, roll, yaw in radians, rotation order 2 (as the scripts do).
pub fn set_rotation(h: Handle, pitch: f32, roll: f32, yaw: f32) -> bool {
    let mut a = Args::new();
    a.handle(h).vec3(Vec3::new(pitch, roll, yaw)).i32(2).bool(false);
    SET_ENTITY_ROTATION.call(&a, 0)
}

/// Whether the game's own first-person view is on (for the race drone: its FPV view on Y), as the
/// race script asks it: `(1, 0, 0)`. `None` when the command is not available.
pub fn first_person_camera_active() -> Option<bool> {
    let mut a = Args::new();
    a.i32(1).i32(0).i32(0);
    IS_FIRST_PERSON_CAMERA_ACTIVE.call_ret(&a, 1).map(|r| r.bool())
}
