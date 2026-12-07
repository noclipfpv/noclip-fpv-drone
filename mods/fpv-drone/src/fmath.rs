//! Small math helpers: `libm` float functions (the mod is `no_std`), vector helpers on top of
//! VIper's `Vec3`, and the conversion from an orientation (right, forward, up) to the camera
//! `Rotation` the game takes.
//!
//! World axes (GTA VI, as VIper documents them): x east, y north, z up, right-handed.
//! A `Rotation` is pitch (nose up), roll (right side down), yaw (heading, 0 = north,
//! counter-clockwise), all in radians, applied yaw then pitch then roll.

use noclip::{Rotation, Vec3};

pub const UP: Vec3 = Vec3::new(0.0, 0.0, 1.0);
pub const PI: f32 = core::f32::consts::PI;

#[inline]
pub fn sin(x: f32) -> f32 {
    libm::sinf(x)
}
#[inline]
pub fn cos(x: f32) -> f32 {
    libm::cosf(x)
}
#[inline]
pub fn asin(x: f32) -> f32 {
    libm::asinf(x.clamp(-1.0, 1.0))
}
#[inline]
pub fn acos(x: f32) -> f32 {
    libm::acosf(x.clamp(-1.0, 1.0))
}
#[inline]
pub fn atan(x: f32) -> f32 {
    libm::atanf(x)
}
#[inline]
pub fn atan2(y: f32, x: f32) -> f32 {
    libm::atan2f(y, x)
}
#[inline]
pub fn exp(x: f32) -> f32 {
    libm::expf(x)
}
#[inline]
pub fn powf(x: f32, y: f32) -> f32 {
    libm::powf(x, y)
}
#[inline]
pub fn floor(x: f32) -> f32 {
    libm::floorf(x)
}
#[inline]
pub fn ceil(x: f32) -> f32 {
    libm::ceilf(x)
}

#[inline]
pub fn rad(deg: f32) -> f32 {
    deg * (PI / 180.0)
}
#[inline]
pub fn deg(rad: f32) -> f32 {
    rad * (180.0 / PI)
}

/// Wraps an angle in degrees to [-180, 180).
pub fn wrap_deg(d: f32) -> f32 {
    let r = libm::fmodf(d + 180.0, 360.0);
    (if r < 0.0 { r + 360.0 } else { r }) - 180.0
}

/// Wraps an angle in radians to (-π, π].
pub fn wrap_rad(a: f32) -> f32 {
    let mut a = libm::fmodf(a, 2.0 * PI);
    if a <= -PI {
        a += 2.0 * PI;
    } else if a > PI {
        a -= 2.0 * PI;
    }
    a
}

/// Frame-rate independent first order smoothing factor for a time constant `tau` (seconds).
#[inline]
pub fn exp_alpha(dt: f32, tau: f32) -> f32 {
    1.0 - exp(-dt / tau.max(1e-3))
}

#[inline]
pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x)
}

#[inline]
pub fn len2(v: Vec3) -> f32 {
    v.dot(v)
}

/// The unit vector along `v` (`v` itself when it is too short to have a direction).
pub fn norm(v: Vec3) -> Vec3 {
    let l = v.length();
    if l > 1e-9 {
        v * (1.0 / l)
    } else {
        v
    }
}

#[inline]
pub fn lerp(a: Vec3, b: Vec3, t: f32) -> Vec3 {
    a + (b - a) * t
}

/// `v` without its component along the unit vector `n`.
#[inline]
pub fn exclude(v: Vec3, n: Vec3) -> Vec3 {
    v - n * v.dot(n)
}

/// Rotates `v` about the unit vector `axis` by `angle` radians (right-hand rule: positive is
/// counter-clockwise looking down the axis).
pub fn rotate(v: Vec3, axis: Vec3, angle: f32) -> Vec3 {
    let (s, c) = (sin(angle), cos(angle));
    v * c + cross(axis, v) * s + axis * (axis.dot(v) * (1.0 - c))
}

/// Angle between two vectors (0 when one of them has no length).
pub fn angle_between(a: Vec3, b: Vec3) -> f32 {
    let l = a.length() * b.length();
    if l < 1e-9 {
        return 0.0;
    }
    let r = acos(a.dot(b) / l);
    if r.is_finite() {
        r
    } else {
        0.0
    }
}

/// Re-orthonormalizes a (forward, up) pair: forward kept, up made perpendicular to it.
pub fn orthonormal(fwd: Vec3, up: Vec3) -> (Vec3, Vec3) {
    let f = norm(fwd);
    let mut u = exclude(up, f);
    if len2(u) < 1e-8 {
        // up was along forward: take any perpendicular
        u = exclude(if f.z.abs() < 0.9 { UP } else { Vec3::new(0.0, 1.0, 0.0) }, f);
    }
    (f, norm(u))
}

/// Right vector of a (forward, up) orientation.
#[inline]
pub fn right_of(fwd: Vec3, up: Vec3) -> Vec3 {
    norm(cross(fwd, up))
}

/// Heading (radians, 0 = north, counter-clockwise) of a forward vector.
pub fn heading_of(f: Vec3) -> f32 {
    wrap_rad(atan2(-f.x, f.y))
}

/// The forward vector of a heading on the ground plane.
pub fn forward_of_heading(h: f32) -> Vec3 {
    Vec3::new(-sin(h), cos(h), 0.0)
}

/// The camera rotation of an orientation given as forward and up vectors (same decomposition
/// as VIper's `rotation_of`: yaw, then pitch, then roll).
pub fn rotation_of(fwd: Vec3, up: Vec3) -> Rotation {
    let (fwd, up) = orthonormal(fwd, up);
    let right = cross(fwd, up);
    let pitch = asin(fwd.z);
    let yaw = if fwd.x.abs() + fwd.y.abs() > 1e-4 {
        heading_of(fwd)
    } else {
        // straight up or down: the heading comes from the up vector
        let s = if fwd.z > 0.0 { -1.0 } else { 1.0 };
        heading_of(Vec3::new(up.x * s, up.y * s, 0.0))
    };
    let roll = atan2(-right.z, up.z);
    Rotation { pitch, roll, yaw }
}

/// The forward and up vectors of a camera rotation (inverse of [`rotation_of`]).
pub fn basis_of(r: Rotation) -> (Vec3, Vec3) {
    let yaw_f = forward_of_heading(r.yaw);
    let yaw_r = Vec3::new(cos(r.yaw), sin(r.yaw), 0.0);
    // pitch about the right axis
    let f = rotate(yaw_f, yaw_r, r.pitch);
    let u = rotate(UP, yaw_r, r.pitch);
    // roll about the forward axis (right side down positive)
    (f, rotate(u, f, r.roll))
}
