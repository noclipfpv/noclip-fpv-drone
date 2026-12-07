//! Recorded flights (Dual OP): frames of the drone over flight time, the gimbal track recorded
//! over them, Gyroflow-style zero-phase smoothing, and the text file format they are saved in.

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;

use noclip::Vec3;

use crate::fmath::*;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    pub t: f32,
    pub pos: Vec3,
    pub fwd: Vec3,
    pub up: Vec3,
    /// Specific force (accelerometer), for the Ronin drift.
    pub spec: Option<Vec3>,
}

/// One gimbal sample: final angles in degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GimbalSample {
    pub t: f32,
    pub yaw: f32,
    pub pitch: f32,
    pub roll: f32,
}

/// Resampling step of the Gyroflow smoothing.
const STAB_STEP: f32 = 1.0 / 60.0;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Flight {
    pub frames: Vec<Frame>,
    pub gimbal: Vec<GimbalSample>,
    /// Recorded in the Inspire mode (the FPV replay then holds the horizon like it did).
    pub inspire: Option<bool>,
    stab: Option<Stab>,
    track_stab: Option<TrackStab>,
}

#[derive(Clone, Debug, PartialEq)]
struct Stab {
    tau: f32,
    count0: usize,
    t0: f32,
    fwd: Vec<Vec3>,
    up: Vec<Vec3>,
}

#[derive(Clone, Debug, PartialEq)]
struct TrackStab {
    tau: f32,
    count0: usize,
    t0: f32,
    yaw: Vec<f32>,
    pitch: Vec<f32>,
    roll: Vec<f32>,
}

/// Last index `i` with `times(i) <= t`, between 0 and `n - 2` (0 when `n < 2`).
fn find_index(n: usize, t: f32, time: impl Fn(usize) -> f32) -> usize {
    if n < 2 {
        return 0;
    }
    let (mut lo, mut hi) = (0usize, n - 1);
    while lo + 1 < hi {
        let mid = (lo + hi) / 2;
        if time(mid) <= t {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

/// The drone state of a flight at time `t`: (position, forward, up, specific force).
pub type Pose = (Vec3, Vec3, Vec3, Option<Vec3>);

impl Flight {
    pub fn is_empty(&self) -> bool {
        self.frames.is_empty()
    }

    pub fn duration(&self) -> f32 {
        self.frames.last().map_or(0.0, |f| f.t)
    }

    pub fn clear(&mut self) {
        *self = Flight::default();
    }

    pub fn push(&mut self, f: Frame) {
        self.frames.push(f);
        self.stab = None;
    }

    /// The recorded drone at time `t` (interpolated; held at the ends).
    pub fn sample(&self, t: f32) -> Option<Pose> {
        let fr = &self.frames;
        let n = fr.len();
        if n == 0 {
            return None;
        }
        if n == 1 || t <= fr[0].t {
            let a = fr[0];
            return Some((a.pos, a.fwd, a.up, a.spec));
        }
        let i = find_index(n, t, |i| fr[i].t);
        let (a, b) = (fr[i], fr[i + 1]);
        let f = if b.t > a.t { ((t - a.t) / (b.t - a.t)).clamp(0.0, 1.0) } else { 0.0 };
        let spec = match (a.spec, b.spec) {
            (Some(x), Some(y)) => Some(lerp(x, y, f)),
            (s, _) => s,
        };
        let (fwd, up) = orthonormal(lerp(a.fwd, b.fwd, f), lerp(a.up, b.up, f));
        Some((lerp(a.pos, b.pos, f), fwd, up, spec))
    }

    /// The recorded attitude at `t`, smoothed forward and backward (zero phase, no lag) with a
    /// time constant `tau`, like Gyroflow does offline.
    pub fn stabilized(&mut self, t: f32, tau: f32) -> Option<(Vec3, Vec3)> {
        let n = self.frames.len();
        let stale = match &self.stab {
            Some(s) => s.count0 != n || (s.tau - tau).abs() > 1e-4,
            None => true,
        };
        if stale {
            self.stab = self.build_stab(tau);
        }
        let s = self.stab.as_ref()?;
        let count = s.fwd.len();
        let x = ((t - s.t0) / STAB_STEP).clamp(0.0, (count - 1) as f32);
        let i = floor(x) as usize;
        let j = (i + 1).min(count - 1);
        let f = x - i as f32;
        Some(orthonormal(lerp(s.fwd[i], s.fwd[j], f), lerp(s.up[i], s.up[j], f)))
    }

    fn build_stab(&self, tau: f32) -> Option<Stab> {
        let n = self.frames.len();
        if n < 2 {
            return None;
        }
        let (t0, t1) = (self.frames[0].t, self.frames[n - 1].t);
        if t1 <= t0 {
            return None;
        }
        let count = (floor((t1 - t0) / STAB_STEP) as usize + 1).min(60 * 60 * 30);
        let mut fwd = Vec::with_capacity(count);
        let mut up = Vec::with_capacity(count);
        for k in 0..count {
            let (_, f, u, _) = self.sample(t0 + k as f32 * STAB_STEP)?;
            fwd.push(f);
            up.push(u);
        }
        let a = exp_alpha(STAB_STEP, tau.max(0.02));
        smooth_vectors(&mut fwd, a);
        smooth_vectors(&mut up, a);
        Some(Stab { tau, count0: n, t0, fwd, up })
    }

    // --- gimbal track ---

    /// Records the gimbal at flight time `t`. Same time again (paused): the last sample is
    /// replaced. Time went back: everything from there on is recorded again.
    pub fn record_gimbal(&mut self, s: GimbalSample) {
        let g = &mut self.gimbal;
        if let Some(last) = g.last() {
            if s.t < last.t - 0.001 {
                while g.last().is_some_and(|l| l.t >= s.t) {
                    g.pop();
                }
            }
        }
        match g.last_mut() {
            Some(last) if s.t <= last.t => *last = s,
            _ => g.push(s),
        }
        self.track_stab = None;
    }

    pub fn gimbal_at(&self, t: f32) -> Option<(f32, f32, f32)> {
        let g = &self.gimbal;
        let n = g.len();
        if n == 0 {
            return None;
        }
        if n == 1 || t <= g[0].t {
            return Some((g[0].yaw, g[0].pitch, g[0].roll));
        }
        if t >= g[n - 1].t {
            return Some((g[n - 1].yaw, g[n - 1].pitch, g[n - 1].roll));
        }
        let i = find_index(n, t, |i| g[i].t);
        let (a, b) = (g[i], g[i + 1]);
        let f = if b.t > a.t { ((t - a.t) / (b.t - a.t)).clamp(0.0, 1.0) } else { 0.0 };
        Some((a.yaw + (b.yaw - a.yaw) * f, a.pitch + (b.pitch - a.pitch) * f, a.roll + (b.roll - a.roll) * f))
    }

    /// The gimbal track at `t`, Gyroflow smoothed.
    pub fn gimbal_stabilized(&mut self, t: f32, tau: f32) -> Option<(f32, f32, f32)> {
        let n = self.gimbal.len();
        let stale = match &self.track_stab {
            Some(s) => s.count0 != n || (s.tau - tau).abs() > 1e-4,
            None => true,
        };
        if stale {
            self.track_stab = self.build_track_stab(tau);
        }
        let Some(s) = self.track_stab.as_ref() else { return self.gimbal_at(t) };
        let count = s.yaw.len();
        let x = ((t - s.t0) / STAB_STEP).clamp(0.0, (count - 1) as f32);
        let i = floor(x) as usize;
        let j = (i + 1).min(count - 1);
        let f = x - i as f32;
        let l = |v: &Vec<f32>| v[i] + (v[j] - v[i]) * f;
        Some((l(&s.yaw), l(&s.pitch), l(&s.roll)))
    }

    fn build_track_stab(&self, tau: f32) -> Option<TrackStab> {
        let n = self.gimbal.len();
        if n < 2 {
            return None;
        }
        let (t0, t1) = (self.gimbal[0].t, self.gimbal[n - 1].t);
        if t1 <= t0 {
            return None;
        }
        let count = (floor((t1 - t0) / STAB_STEP) as usize + 1).min(60 * 60 * 30);
        let (mut yaw, mut pitch, mut roll) = (Vec::with_capacity(count), Vec::with_capacity(count), Vec::with_capacity(count));
        for k in 0..count {
            let (y, p, r) = self.gimbal_at(t0 + k as f32 * STAB_STEP)?;
            yaw.push(y);
            pitch.push(p);
            roll.push(r);
        }
        let a = exp_alpha(STAB_STEP, tau.max(0.02));
        for list in [&mut yaw, &mut pitch, &mut roll] {
            for i in 1..count {
                list[i] = list[i - 1] + (list[i] - list[i - 1]) * a;
            }
            for i in (0..count.saturating_sub(1)).rev() {
                list[i] = list[i + 1] + (list[i] - list[i + 1]) * a;
            }
        }
        Some(TrackStab { tau, count0: n, t0, yaw, pitch, roll })
    }

    // --- files ---

    /// The flight as text: a header line, then `f` lines (frames, at most 60 per second) and `g`
    /// lines (gimbal samples).
    pub fn to_text(&self) -> String {
        let mut out = String::new();
        out.push_str("viper_fpv_drone flight 1\n");
        if let Some(i) = self.inspire {
            out.push_str(if i { "inspire 1\n" } else { "inspire 0\n" });
        }
        let v = |v: Vec3| format!("{:.4} {:.4} {:.4}", v.x, v.y, v.z);
        let n = self.frames.len();
        let mut last_t = f32::NEG_INFINITY;
        for (i, f) in self.frames.iter().enumerate() {
            if i == 0 || i == n - 1 || f.t - last_t >= 1.0 / 60.0 {
                out.push_str(&format!("f {:.4} {} {} {}", f.t, v(f.pos), v(f.fwd), v(f.up)));
                if let Some(s) = f.spec {
                    out.push(' ');
                    out.push_str(&v(s));
                }
                out.push('\n');
                last_t = f.t;
            }
        }
        let n = self.gimbal.len();
        let mut last_t = f32::NEG_INFINITY;
        for (i, g) in self.gimbal.iter().enumerate() {
            if i == 0 || i == n - 1 || g.t - last_t >= 1.0 / 60.0 {
                out.push_str(&format!("g {:.4} {:.3} {:.3} {:.3}\n", g.t, g.yaw, g.pitch, g.roll));
                last_t = g.t;
            }
        }
        out
    }

    /// Reads a flight written by [`Flight::to_text`]. Bad lines are skipped.
    pub fn from_text(text: &str) -> Option<Flight> {
        let mut fl = Flight::default();
        let mut lines = text.lines();
        if !lines.next()?.starts_with("viper_fpv_drone flight") {
            return None;
        }
        for line in lines {
            let mut it = line.split_ascii_whitespace();
            let tag = it.next();
            let nums: Vec<f32> = it.filter_map(|x| x.parse::<f32>().ok()).filter(|v| v.is_finite()).collect();
            match tag {
                Some("inspire") if !nums.is_empty() => fl.inspire = Some(nums[0] != 0.0),
                Some("f") if nums.len() >= 10 => {
                    let v = |i: usize| Vec3::new(nums[i], nums[i + 1], nums[i + 2]);
                    let (fwd, up) = orthonormal(v(4), v(7));
                    fl.frames.push(Frame {
                        t: nums[0],
                        pos: v(1),
                        fwd,
                        up,
                        spec: if nums.len() >= 13 { Some(v(10)) } else { None },
                    });
                }
                Some("g") if nums.len() >= 4 => fl.gimbal.push(GimbalSample { t: nums[0], yaw: nums[1], pitch: nums[2], roll: nums[3] }),
                _ => {}
            }
        }
        if fl.frames.is_empty() {
            None
        } else {
            Some(fl)
        }
    }
}

/// Low-pass filters a list of unit vectors forward then backward (zero phase).
fn smooth_vectors(list: &mut [Vec3], a: f32) {
    let step = |prev: Vec3, raw: Vec3| {
        let v = prev + (raw - prev) * a;
        if v.length() < 1e-4 {
            raw
        } else {
            norm(v)
        }
    };
    let n = list.len();
    for i in 1..n {
        list[i] = step(list[i - 1], list[i]);
    }
    for i in (0..n.saturating_sub(1)).rev() {
        list[i] = step(list[i + 1], list[i]);
    }
}
