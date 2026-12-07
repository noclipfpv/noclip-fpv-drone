//! The drone: FPV acro physics (thrust model, air drag with inflow, rates, collisions) and the
//! Inspire mode (the internal physics).
//!
//! Pure code: no game calls, so it can be tested on its own. The world is reached through
//! [`World`] (a line probe for collisions).

use noclip::Vec3;

use crate::fmath::*;
use crate::settings::Config;

/// Stick positions, after deadzone / inversion / stick mode.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sticks {
    /// Thrust command: 0..1 (or -1..1 in 3D mode).
    pub thrust: f32,
    /// Throttle stick centred, -1..1 (stick centre = 0): the Inspire climb command.
    pub climb: f32,
    /// -1..1, right positive.
    pub roll: f32,
    /// -1..1, stick forward positive (nose down / fly forward).
    pub pitch: f32,
    /// -1..1, right positive (clockwise seen from above).
    pub yaw: f32,
}

/// Where the drone can hit something.
pub trait World {
    /// What the segment `from` -> `to` hits first: (point, unit surface normal).
    fn sweep(&mut self, from: Vec3, to: Vec3) -> Option<(Vec3, Vec3)>;
}

/// No world: nothing to hit (tests).
#[cfg(test)]
pub struct Void;
#[cfg(test)]
impl World for Void {
    fn sweep(&mut self, _: Vec3, _: Vec3) -> Option<(Vec3, Vec3)> {
        None
    }
}

/// Inspire mode state.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Inspire {
    pub heading: Vec3,
    pub tilt_pitch: f32,
    pub tilt_roll: f32,
    /// Delayed + smoothed copy of the body pitch tilt: the camera holds the horizon with it.
    pub tilt_lag1: f32,
    pub tilt_lag: f32,
}

const INSPIRE_TILT_TAU: f32 = 0.25;
const INSPIRE_HORIZON_TAU: f32 = 0.05;
/// Largest physics step (s): the hook rate is irregular, the integration is not.
const MAX_SUBSTEP: f32 = 0.004;

#[derive(Clone, Debug, PartialEq)]
pub struct Drone {
    pub pos: Vec3,
    pub vel: Vec3,
    /// Body forward (where the nose points) and up (thrust axis).
    pub fwd: Vec3,
    pub up: Vec3,
    pub last_pos: Option<Vec3>,
    /// Specific force of the last step (what an accelerometer reads: thrust + drag, m/s2), for the
    /// Ronin drift.
    pub spec: Vec3,
    pub inspire: Option<Inspire>,
    sim_clock: f32,
}

/// Angular rate (deg/s) for a stick position (-1..1), Betaflight / Actual / KISS rates.
pub fn rate(c: &Config, axis: usize, input: f32) -> f32 {
    let a = input.abs();
    match c.rate_type {
        1 => {
            let (center, max, e) = (c.center_sensitivity[axis], c.max_rate[axis], c.actual_expo[axis]);
            let expo = a * (powf(input, 5.0) * e + input * (1.0 - e));
            let stick = (max - center).max(0.0);
            input * center + stick * expo
        }
        2 => {
            let (r, sup, curve) = (c.rc_rate[axis], c.super_rate[axis], c.expo[axis]);
            let use_rates = 1.0 / (1.0 - a * sup).clamp(0.01, 1.0);
            let cmd = (input * input * input * curve + input * (1.0 - curve)) * (r / 10.0);
            (2000.0 * use_rates * cmd).clamp(-1998.0, 1998.0)
        }
        _ => {
            let (mut rc, sup, e) = (c.rc_rate[axis], c.super_rate[axis], c.expo[axis]);
            let cmd = input * a * a * a * e + input * (1.0 - e);
            if rc > 2.0 {
                rc += 14.54 * (rc - 2.0);
            }
            let superf = 1.0 / (1.0 - a * sup).clamp(0.01, 1.0);
            200.0 * rc * cmd * superf
        }
    }
}

/// Propeller thrust (N) for one quad: the internal model (static thrust from prop size and
/// pitch, scaled down as the inflow speed approaches the prop's pitch speed).
pub fn thrust(c: &Config, throttle: f32, inflow: f32) -> f32 {
    if c.linear_acceleration {
        return throttle * c.motor_kv / 30.0;
    }
    let d = c.prop_diameter;
    let p = c.prop_pitch;
    let a = c.air_density * (PI * (0.0254 * d) * (0.0254 * d) / 4.0) * powf(d / (3.29547 * (p + 0.5)), 1.5) * 1.5 * 4.0;
    let full = c.motor_kv * c.battery_cells * 3.7;
    let max_rpm = (full * (5.4 / powf(d, 1.1))).min(full);
    let rpm = throttle * max_rpm;
    let max_ve = max_rpm * 0.0254 * (p + 0.5) / 60.0;
    let ve = rpm * 0.0254 * (p + 0.5) / 60.0;
    let ic = ((max_ve - inflow.abs()) / max_ve).max(0.2);
    a * (ve.abs() * ve) * ic
}

fn air_drag(c: &Config, vel: Vec3, inflow_coeff: f32) -> Vec3 {
    let density = 1.2 * c.air_density;
    let area_coeff = inflow_coeff + c.min_surface_area_coeff * (1.0 - inflow_coeff);
    let speed = vel.length();
    if speed < 1e-6 {
        return Vec3::ZERO;
    }
    vel * (-0.5 * density * speed * (2.5 * c.air_drag) * (c.drone_surface_area * area_coeff))
}

/// Smooth noise in [-1, 1]: layered sines with incommensurate frequencies.
fn layered_noise(t: f32, seed: f32, f: f32) -> f32 {
    (sin(t * f + seed) + 0.6 * sin(t * f * 2.31 + seed * 1.7) + 0.4 * sin(t * f * 4.97 + seed * 2.3)) / 2.0
}

/// Prop wash: (roll, pitch, yaw) angular rates, rad/s.
type Wash = (f32, f32, f32);

impl Drone {
    /// A drone at `pos`, body forward `fwd` (levelled to the horizon), moving at `vel`.
    pub fn new(pos: Vec3, fwd: Vec3, up: Vec3, vel: Vec3) -> Self {
        let (fwd, up) = orthonormal(fwd, up);
        Self {
            pos,
            vel,
            fwd,
            up,
            last_pos: None,
            spec: Vec3::ZERO,
            inspire: None,
            sim_clock: 0.0,
        }
    }

    pub fn right(&self) -> Vec3 {
        right_of(self.fwd, self.up)
    }

    /// Light turbulence (acceleration) and prop wash (angular rates). `None` when the simulation
    /// value is 0: then the flight is exactly the one without this feature.
    fn noise(&mut self, c: &Config, dt: f32, throttle: f32) -> Option<(Vec3, Wash)> {
        let k = (c.simulation_value / 100.0).clamp(0.0, 1.0);
        if k <= 0.0 {
            return None;
        }
        self.sim_clock += dt;
        let t = self.sim_clock;
        let gust = Vec3::new(layered_noise(t, 1.3, 0.9), layered_noise(t, 7.7, 1.1), layered_noise(t, 4.1, 1.3) * 0.5) * (1.6 * k);
        let descent = (-self.vel.z / 8.0).clamp(0.0, 1.0);
        let amount = k * (0.25 + 0.75 * throttle) * (1.0 + 1.5 * descent);
        let wash = (
            layered_noise(t, 2.9, 31.0) * rad(35.0) * amount,
            layered_noise(t, 5.3, 27.0) * rad(35.0) * amount,
            layered_noise(t, 9.1, 19.0) * rad(12.0) * amount,
        );
        Some((gust, wash))
    }

    /// Advances the drone by `dt` seconds (already scaled by the time setting). Physics runs in
    /// substeps; the collision sweep covers the whole move.
    pub fn step(&mut self, c: &Config, s: &Sticks, dt: f32, world: &mut dyn World, no_drag: bool, no_collision: bool) {
        if !(dt > 0.0) {
            return;
        }
        let n = ceil(dt / MAX_SUBSTEP).clamp(1.0, 200.0) as usize;
        let h = dt / n as f32;
        for _ in 0..n {
            if c.inspire_mode {
                self.step_inspire(c, s, h);
            } else {
                self.inspire = None;
                self.step_acro(c, s, h, no_drag);
            }
        }
        self.collide(c, world, no_drag, no_collision);
    }

    fn step_acro(&mut self, c: &Config, s: &Sticks, dt: f32, no_drag: bool) {
        let throttle = if c.throttle_mode == 2 { s.thrust.clamp(-1.0, 1.0) } else { s.thrust.clamp(0.0, 1.0) };
        let inflow_coeff = 1.0 - sin(angle_between(self.up, self.vel));
        let inflow = self.vel.length() * inflow_coeff;
        let thrust_force = self.up * thrust(c, throttle, inflow);
        let drag = if no_drag { Vec3::ZERO } else { air_drag(c, self.vel, inflow_coeff) };
        let force = thrust_force + drag;
        let mass = c.drone_mass.max(0.01);
        let mut accel = force * (1.0 / mass) + UP * (-9.8 * c.gravity);
        self.spec = force * (1.0 / mass);

        let wash = match self.noise(c, dt, throttle.abs()) {
            Some((gust, wash)) => {
                accel = accel + gust;
                Some(wash)
            }
            None => None,
        };

        self.vel = self.vel + accel * dt;
        self.pos = self.pos + self.vel * dt;

        // Rotation rates (deg/s) from the sticks, in the body axes
        let mut roll = rad(rate(c, 0, s.roll)) * dt;
        let mut pitch = rad(rate(c, 1, s.pitch)) * dt;
        let mut yaw = rad(rate(c, 2, s.yaw)) * dt;
        if let Some((wr, wp, wy)) = wash {
            roll += wr * dt;
            pitch += wp * dt;
            yaw += wy * dt;
        }
        let (fwd0, up0) = (self.fwd, self.up);
        let right0 = right_of(fwd0, up0);
        // pitch: stick forward = nose down (negative about the right axis)
        let mut f = rotate(fwd0, right0, -pitch);
        let mut u = rotate(up0, right0, -pitch);
        // roll: stick right = right side down (positive about the forward axis)
        f = rotate(f, fwd0, roll);
        u = rotate(u, fwd0, roll);
        // yaw: stick right = clockwise from above (negative about the body up axis)
        f = rotate(f, up0, -yaw);
        u = rotate(u, up0, -yaw);
        let (f, u) = orthonormal(f, u);
        self.fwd = f;
        self.up = u;
    }

    /// DJI Inspire 3 style: the sticks command velocities (pitch/roll = horizontal speed, throttle
    /// = climb speed, yaw = yaw rate); releasing them brakes to a hover. The body only tilts into
    /// the acceleration, the camera holds the horizon.
    fn step_inspire(&mut self, c: &Config, s: &Sticks, dt: f32) {
        let m = c.im();
        let st = self.inspire.get_or_insert_with(|| {
            let mut h = Vec3::new(self.fwd.x, self.fwd.y, 0.0);
            if h.length() < 0.2 {
                h = Vec3::new(0.0, 1.0, 0.0);
            }
            Inspire { heading: norm(h), tilt_pitch: 0.0, tilt_roll: 0.0, tilt_lag1: 0.0, tilt_lag: 0.0 }
        });
        let expo = c.inspire_expo[m];
        let shape = |x: f32| x * (1.0 - expo) + x * x * x * expo;

        // yaw: stick right = clockwise from above
        let yaw_rate = rad(shape(s.yaw) * c.inspire_yaw_rate[m]);
        st.heading = norm(rotate(st.heading, UP, -yaw_rate * dt));
        let heading = st.heading;
        let right = norm(cross(heading, UP));

        // target velocity from the sticks
        let vmax = c.inspire_max_speed[m];
        let mut target_h = heading * (shape(s.pitch) * vmax) + right * (shape(s.roll) * vmax);
        if target_h.length() > vmax {
            target_h = target_h * (vmax / target_h.length());
        }
        let target_v = shape(s.climb) * c.inspire_climb_speed[m];

        // first-order response toward it, limited
        let tau = c.inspire_response[m].max(0.05);
        let max_accel = c.inspire_max_accel[m];
        let v = self.vel;
        let mut ah = Vec3::new((target_h.x - v.x) / tau, (target_h.y - v.y) / tau, 0.0);
        if ah.length() > max_accel {
            ah = ah * (max_accel / ah.length());
        }
        let av = ((target_v - v.z) / tau).clamp(-max_accel * 0.6, max_accel * 0.6);
        let mut accel = Vec3::new(ah.x, ah.y, av);
        self.spec = accel + UP * (9.8 * c.gravity);

        let throttle_like = 0.5 + 0.5 * shape(s.climb).abs();
        let noise = self.noise(c, dt, throttle_like);
        if let Some((gust, _)) = noise {
            accel = accel + gust;
        }
        self.vel = self.vel + accel * dt;
        self.pos = self.pos + self.vel * dt;

        // body attitude: tilt into the acceleration, plus a small lean with the speed
        let st = self.inspire.as_mut().unwrap_or_else(|| unreachable!());
        let max_tilt = rad(c.inspire_max_tilt[m]);
        let tp_target = atan((ah.dot(heading) + self.vel.dot(heading) * 0.1) / 9.8).clamp(-max_tilt, max_tilt);
        let tr_target = atan((ah.dot(right) + self.vel.dot(right) * 0.1) / 9.8).clamp(-max_tilt, max_tilt);
        let a = exp_alpha(dt, INSPIRE_TILT_TAU);
        st.tilt_pitch += (tp_target - st.tilt_pitch) * a;
        st.tilt_roll += (tr_target - st.tilt_roll) * a;
        if let Some((_, (wr, wp, _))) = noise {
            st.tilt_pitch += wp * 0.25 * dt;
            st.tilt_roll += wr * 0.25 * dt;
        }
        // the camera counter-rotates the body pitch with a small delay (two smoothing stages)
        let la = exp_alpha(dt, INSPIRE_HORIZON_TAU);
        st.tilt_lag1 += (st.tilt_pitch - st.tilt_lag1) * la;
        st.tilt_lag += (st.tilt_lag1 - st.tilt_lag) * la;

        // nose down when accelerating forward, right side down when accelerating right
        let f = rotate(heading, right, -st.tilt_pitch);
        let u = rotate(UP, right, -st.tilt_pitch);
        let f2 = rotate(f, f, st.tilt_roll);
        let u2 = rotate(u, f, st.tilt_roll);
        let (f2, u2) = orthonormal(f2, u2);
        self.fwd = f2;
        self.up = u2;
    }

    /// Bounces off what the move since the last step went through (two passes, as in AC).
    fn collide(&mut self, c: &Config, world: &mut dyn World, no_drag: bool, no_collision: bool) {
        if let Some(last) = self.last_pos {
            // hovering / resting: barely moved, no probe (the movement adds up until it matters)
            if len2(self.pos - last) < 1e-6 {
                return;
            }
            if c.collision && !no_collision {
                for i in 0..2 {
                    let Some((point, normal)) = world.sweep(last, self.pos) else { break };
                    let n = norm(normal);
                    self.vel = self.vel - n * (self.vel.dot(n) * (1.0 + c.bounciness));
                    if !no_drag {
                        let along = exclude(norm(self.vel), n);
                        self.vel = self.vel - along * (self.vel.length() * c.ground_friction * 0.5).min(1.0);
                    }
                    if i == 0 {
                        self.pos = point + exclude(self.pos - point, n) + n * (1.0 / 500.0);
                    } else {
                        self.pos = last + (point - last) * 0.2;
                    }
                }
            }
        }
        self.last_pos = Some(self.pos);
    }

    /// Camera pitch offset (deg, up positive) the current mode wants: the FPV uptilt, or in the
    /// Inspire mode the horizon hold.
    pub fn camera_tilt(&self, c: &Config) -> f32 {
        match (&self.inspire, c.inspire_mode) {
            (Some(st), true) => c.inspire_camera_tilt + deg(st.tilt_lag),
            _ => c.camera_angle,
        }
    }
}

/// Applies a deadzone (percent) and rescales the rest of the travel to 0..1.
pub fn deadzone(v: f32, percent: f32) -> f32 {
    let d = (percent / 100.0).clamp(0.0, 0.99);
    if v.abs() < d {
        return 0.0;
    }
    v.signum() * (v.abs() - d) / (1.0 - d)
}

/// Raw stick axes, each -1..1 (x right positive, y up positive).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Axes {
    pub left_x: f32,
    pub left_y: f32,
    pub right_x: f32,
    pub right_y: f32,
}

/// The drone sticks from the raw axes and the input settings.
pub fn sticks(c: &Config, a: Axes) -> Sticks {
    let (mut thr, mut yaw, mut pitch, mut roll) = if c.stick_mode == 1 {
        (a.right_y, a.left_x, a.left_y, a.right_x)
    } else {
        (a.left_y, a.left_x, a.right_y, a.right_x)
    };
    if c.invert_throttle {
        thr = -thr;
    }
    if c.invert_yaw {
        yaw = -yaw;
    }
    if c.invert_pitch {
        pitch = -pitch;
    }
    if c.invert_roll {
        roll = -roll;
    }
    let thrust = match c.throttle_mode {
        1 => (thr.clamp(-1.0, 1.0) + 1.0) / 2.0,
        2 => thr.clamp(-1.0, 1.0),
        _ => thr.clamp(0.0, 1.0),
    };
    Sticks {
        thrust,
        climb: deadzone(thr.clamp(-1.0, 1.0), c.deadzone),
        roll: deadzone(roll.clamp(-1.0, 1.0), c.deadzone),
        pitch: deadzone(pitch.clamp(-1.0, 1.0), c.deadzone),
        yaw: deadzone(yaw.clamp(-1.0, 1.0), c.deadzone),
    }
}
