//! The game's own drone (the "DZY 200" of the drone races): when the player sits in it, the mod
//! flies it with the FPV physics instead of the game's controls.
//!
//! Found with the drone probe (2026-12-05): the race drone is a vehicle, model
//! `0xa63baa8e11cbbcff`, with the player seated in it; the race runs in the `dronerace` script and
//! the game flies it with the `INPUT_VEH_FLY_*` controls.
//!
//! Each update the mod disables those controls, steps its own simulation, then puts the vehicle
//! where the simulation says: its matrix (attitude), its position and its velocity (so the game's
//! physics and the race see a moving drone).

use noclip::controls::{self, Control};
use noclip::{Entity, Game, Result, Vec3};

use crate::sim::Drone;

/// The drone of the drone races ("DZY 200").
pub const DZY_200: u64 = 0xa63b_aa8e_11cb_bcff;

/// The game's drone controls, disabled while the mod flies the drone.
const FLY: [Control; 14] = [
    Control::named("INPUT_VEH_FLY_THROTTLE_UP"),
    Control::named("INPUT_VEH_FLY_THROTTLE_DOWN"),
    Control::named("INPUT_VEH_FLY_YAW_LEFT"),
    Control::named("INPUT_VEH_FLY_YAW_RIGHT"),
    Control::named("INPUT_VEH_FLY_ROLL_LR"),
    Control::named("INPUT_VEH_FLY_PITCH_UD"),
    Control::named("INPUT_VEH_FLY_ROLL_LEFT_ONLY"),
    Control::named("INPUT_VEH_FLY_ROLL_RIGHT_ONLY"),
    Control::named("INPUT_VEH_FLY_PITCH_UP_ONLY"),
    Control::named("INPUT_VEH_FLY_PITCH_DOWN_ONLY"),
    Control::named("INPUT_VEH_MOVE_LR"),
    Control::named("INPUT_VEH_MOVE_UD"),
    Control::named("INPUT_VEH_ACCELERATE"),
    Control::named("INPUT_VEH_BRAKE"),
];

/// The game drone the player sits in, if any.
pub fn current<'g>(g: &'g Game<'_>) -> Option<Entity<'g>> {
    let me = g.player().ok()?;
    // the vehicle handle is tied to the ped's borrow: go through the script handle
    let h = {
        let v = me.vehicle().ok()??;
        let e = v.entity();
        if e.model().ok()?.hash() != DZY_200 {
            return None;
        }
        e.handle().ok()?
    };
    g.entity_from_handle(h).ok()
}

/// Turns the game's own drone controls off for this frame.
pub fn disable_controls(g: &Game<'_>) {
    for c in FLY {
        controls::disable(g, c);
    }
}

/// Puts the vehicle where the simulated drone is. The vehicle is kept frozen (as the race
/// countdown does), so the game's own drone physics never moves it: only the position and the full
/// rotation the mod writes. The game's own cameras then follow it. Falls back to the matrix rows
/// and velocity when the game commands are missing.
pub fn drive(v: &Entity<'_>, d: &Drone) -> Result<()> {
    let h = v.handle()?;
    let frozen = crate::debug::on(&crate::debug::FREEZE) && crate::natives::freeze(h, true);
    v.set_position(d.pos)?;
    let r = crate::fmath::rotation_of(d.fwd, d.up);
    if !crate::natives::set_rotation(h, r.pitch, r.roll, r.yaw) {
        use noclip::__private::rt::engine::wr;
        use noclip::__private::rt::layout::game::entity;
        let right = d.right();
        let base = v.address();
        // SAFETY: a live entity looked up this update; three floats per matrix row.
        unsafe {
            for (off, r) in [(entity::RIGHT, right), (entity::FORWARD, d.fwd), (entity::UP, d.up)] {
                wr::<f32>(base + off, r.x);
                wr::<f32>(base + off + 4, r.y);
                wr::<f32>(base + off + 8, r.z);
            }
        }
    }
    if !frozen && d.vel.is_finite() && d.vel.length() <= 300.0 {
        let _ = v.set_velocity(d.vel);
    }
    Ok(())
}

/// Gives the vehicle back to the game's physics, moving at `vel`.
pub fn release(v: &Entity<'_>, vel: Vec3) {
    if let Ok(h) = v.handle() {
        crate::natives::freeze(h, false);
    }
    if vel.is_finite() && vel.length() <= 300.0 {
        let _ = v.activate_physics();
        let _ = v.set_velocity(vel);
    }
}

/// The vehicle's attitude as (forward, up).
pub fn attitude(v: &Entity<'_>) -> Option<(Vec3, Vec3)> {
    let b = v.basis().ok()?;
    Some((b[1], b[2]))
}

/// The game's camera rig for its drone: an object (no physics) the race script places 2 m behind
/// the drone (chase view) or at the drone (its FPV view on Y). The rendered camera sits on it.
pub const CAM_RIG: u64 = 0xc6fa_8aa8_5abc_6724;

/// Which of the game's two drone views the rig shows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RigView {
    Chase,
    Fpv,
}

/// The rig object near the drone, if any.
pub fn find_rig<'g>(g: &'g Game<'_>, near: Vec3) -> Option<Entity<'g>> {
    g.entities_near(noclip::EntityKind::Object, near, 6.0)
        .ok()?
        .into_iter()
        .find(|e| e.model().is_ok_and(|m| m.hash() == CAM_RIG))
}
