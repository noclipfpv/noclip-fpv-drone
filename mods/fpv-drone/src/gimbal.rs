//! Dual OP gimbal (DJI RS 4 Pro style): follow modes, per-axis max speed / smoothing / expo,
//! recentring, the Ronin roll drift, and the gimbal chain (pan, then roll, then tilt about the
//! camera's own right axis, so an underslung camera can tilt past straight down).
//!
//! Angles in degrees: yaw = heading (counter-clockwise, like the game's), pitch up positive,
//! roll right side down positive.

use noclip::Vec3;

use crate::fmath::*;
use crate::settings::Config;

/// Tilt range of the underslung gimbal (RS 4 Pro: 326 deg of mechanical tilt).
pub const TILT_MIN: f32 = -214.0;
pub const TILT_MAX: f32 = 112.0;
/// Sensor height (full frame in 16:9: 36 x 20.25 mm), to turn a focal length into a vertical FOV.
pub const SENSOR_HEIGHT_MM: f32 = 20.25;
/// Smoothing time constant (s) at 100.
const SMOOTHING_MAX_TAU: f32 = 1.5;

const RONIN_DRIFT_DEG_PER_G: f32 = 4.0;
const RONIN_DRIFT_MAX_DEG: f32 = 20.0;
const RONIN_DRIFT_TAU: f32 = 1.5;
const RONIN_DRIFT_SIGN: f32 = 1.0;

/// Which axes follow the drone body in each mode: (yaw, pitch, roll).
const FOLLOW: [(bool, bool, bool); 4] = [(false, false, false), (true, false, false), (true, true, false), (true, true, true)];

pub fn focal_to_fov(focal_mm: f32) -> f32 {
    deg(2.0 * atan(SENSOR_HEIGHT_MM / (2.0 * focal_mm.max(1.0))))
}

/// Smoothing factor for a 0..100 setting (0 = immediate, 100 = 1.5 s time constant).
pub fn smoothing_alpha(smoothing: f32, dt: f32) -> f32 {
    if smoothing <= 0.0 {
        return 1.0;
    }
    exp_alpha(dt, (smoothing / 100.0 * SMOOTHING_MAX_TAU).max(1e-3))
}

/// Gimbal speed (deg/s) for a stick position: expo curve, then max speed.
pub fn gimbal_rate(input: f32, max_speed: f32, expo: f32) -> f32 {
    (input * (1.0 - expo) + input * input * input * expo) * max_speed
}

/// A body attitude as gimbal angles (deg): (yaw, pitch, roll).
pub fn body_attitude(fwd: Vec3, up: Vec3) -> (f32, f32, f32) {
    let r = rotation_of(fwd, up);
    (deg(r.yaw), deg(r.pitch), deg(r.roll))
}

/// Camera forward / up for gimbal angles (deg): pan about the world up, roll about the panned
/// forward axis, then tilt about the camera's own right axis.
pub fn gimbal_basis(yaw: f32, pitch: f32, roll: f32) -> (Vec3, Vec3) {
    let look0 = Vec3::new(0.0, 1.0, 0.0);
    let right0 = Vec3::new(1.0, 0.0, 0.0);
    // innermost first: tilt about the default right axis, roll about the default look, pan
    let f = rotate(look0, right0, rad(pitch));
    let u = rotate(UP, right0, rad(pitch));
    let f = rotate(f, look0, rad(roll));
    let u = rotate(u, look0, rad(roll));
    let f = rotate(f, UP, rad(yaw));
    let u = rotate(u, UP, rad(yaw));
    orthonormal(f, u)
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Gimbal {
    /// Final angles (reference + operator offset).
    pub yaw: f32,
    pub pitch: f32,
    pub roll: f32,
    /// What the follow mode takes from the drone.
    ref_: (f32, f32, f32),
    /// What the operator added.
    off: (f32, f32, f32),
    speed: (f32, f32, f32),
    applied_mode: Option<u8>,
    /// At the start of a playback the follow modes start aligned with the drone.
    pub align: bool,
    pub recentering: bool,
    last_drone_yaw: f32,
    pub drift: f32,
}

impl Gimbal {
    pub fn reset(&mut self) {
        *self = Gimbal { align: true, ..Default::default() };
    }

    pub fn recenter(&mut self) {
        self.recentering = true;
    }

    /// Sets the final angles (from a recorded track), keeping the offsets consistent so that a
    /// new recording can start without a jump.
    pub fn set_from_track(&mut self, yaw: f32, pitch: f32, roll: f32) {
        self.yaw = yaw;
        self.pitch = pitch;
        self.roll = roll;
        self.speed = (0.0, 0.0, 0.0);
        self.recentering = false;
        self.off = (yaw - self.ref_.0, pitch - self.ref_.1, roll - self.ref_.2);
    }

    /// Updates the references from the drone attitude (follow modes). Call every step, before
    /// [`Gimbal::operate`] or [`Gimbal::set_from_track`].
    pub fn follow(&mut self, c: &Config, dt: f32, fwd: Vec3, up: Vec3) {
        let mode = c.gimbal_mode.min(3);
        let (fy, fp, fr) = FOLLOW[mode as usize];
        let (mut dy, dp, dr) = body_attitude(fwd, up);
        // looking straight up/down the heading is undefined: keep the last one
        if fwd.x.abs() + fwd.y.abs() < 0.1 {
            dy = self.last_drone_yaw;
        } else {
            self.last_drone_yaw = dy;
        }
        if self.applied_mode != Some(mode) {
            // first step or mode change: the camera must not move, the offsets take what the
            // references give up
            let (y, p, r) = (self.yaw, self.pitch, self.roll);
            self.ref_ = (
                if fy { y + wrap_deg(dy - y) } else { 0.0 },
                if fp { dp } else { 0.0 },
                if fr { r + wrap_deg(dr - r) } else { 0.0 },
            );
            self.off = if self.align { (0.0, 0.0, 0.0) } else { (y - self.ref_.0, p - self.ref_.1, r - self.ref_.2) };
            self.applied_mode = Some(mode);
            self.align = false;
        } else {
            let a = smoothing_alpha(c.gimbal_follow_speed, dt);
            let r = &mut self.ref_;
            r.0 = if fy { r.0 + wrap_deg(dy - r.0) * a } else { 0.0 };
            r.1 = if fp { r.1 + (dp - r.1) * a } else { 0.0 };
            r.2 = if fr { r.2 + wrap_deg(dr - r.2) * a } else { 0.0 };
        }
        self.compose();
    }

    /// The operator's sticks (pan = roll stick, tilt = pitch stick, roll = yaw stick), -1..1.
    pub fn operate(&mut self, c: &Config, dt: f32, pan_in: f32, tilt_in: f32, roll_in: f32, drone_fwd: Vec3, drone_up: Vec3) {
        let mode = c.gimbal_mode.min(3);
        let (fy, fp, fr) = FOLLOW[mode as usize];
        if pan_in != 0.0 || tilt_in != 0.0 || roll_in != 0.0 {
            self.recentering = false;
        }
        if self.recentering {
            let (dy, _, _) = body_attitude(drone_fwd, drone_up);
            let final_yaw = self.ref_.0 + self.off.0;
            let target_yaw = if fy { self.ref_.0 } else { final_yaw + wrap_deg(dy - final_yaw) };
            let target_pitch = if fp { self.ref_.1 } else { 0.0 };
            let target_roll = if fr { self.ref_.2 } else { 0.0 };
            let a = exp_alpha(dt, 0.12);
            let d = (
                (target_yaw - self.ref_.0) - self.off.0,
                (target_pitch - self.ref_.1) - self.off.1,
                (target_roll - self.ref_.2) - self.off.2,
            );
            self.off.0 += d.0 * a;
            self.off.1 += d.1 * a;
            self.off.2 += d.2 * a;
            self.speed = (0.0, 0.0, 0.0);
            if d.0.abs() < 0.3 && d.1.abs() < 0.3 && d.2.abs() < 0.3 {
                self.recentering = false;
            }
        } else {
            let tilt_sign = if c.invert_gimbal_tilt { 1.0 } else { -1.0 };
            // stick right pans right (heading decreases); stick forward tilts down
            let ty = -gimbal_rate(pan_in, c.gimbal_max_speed[0], c.gimbal_expo[0]);
            let tp = tilt_sign * gimbal_rate(tilt_in, c.gimbal_max_speed[1], c.gimbal_expo[1]);
            let tr = gimbal_rate(roll_in, c.gimbal_max_speed[2], c.gimbal_expo[2]);
            self.speed.0 += (ty - self.speed.0) * smoothing_alpha(c.gimbal_smoothing[0], dt);
            self.speed.1 += (tp - self.speed.1) * smoothing_alpha(c.gimbal_smoothing[1], dt);
            self.speed.2 += (tr - self.speed.2) * smoothing_alpha(c.gimbal_smoothing[2], dt);
            self.off.0 += self.speed.0 * dt;
            self.off.1 += self.speed.1 * dt;
            self.off.2 += self.speed.2 * dt;
        }
        // the tilt limit applies to the final angle
        self.off.1 = (self.ref_.1 + self.off.1).clamp(TILT_MIN, TILT_MAX) - self.ref_.1;
        self.compose();
    }

    fn compose(&mut self) {
        self.yaw = self.ref_.0 + self.off.0;
        self.pitch = self.ref_.1 + self.off.1;
        self.roll = self.ref_.2 + self.off.2;
    }

    /// Ronin roll drift (deg): the horizon drifts with the lateral specific force (what the
    /// gimbal's accelerometer feels), building up and fading with a 1.5 s time constant.
    pub fn update_drift(&mut self, dt: f32, spec: Option<Vec3>, level_right: Vec3) -> f32 {
        let target = match spec {
            Some(s) => (RONIN_DRIFT_SIGN * RONIN_DRIFT_DEG_PER_G * s.dot(level_right) / 9.8).clamp(-RONIN_DRIFT_MAX_DEG, RONIN_DRIFT_MAX_DEG),
            None => 0.0,
        };
        self.drift += (target - self.drift) * exp_alpha(dt, RONIN_DRIFT_TAU);
        self.drift
    }

    /// The camera orientation: (forward, up), with `drift` added to the roll.
    pub fn camera(&self, drift: f32) -> (Vec3, Vec3) {
        gimbal_basis(self.yaw, self.pitch, self.roll + drift)
    }
}
