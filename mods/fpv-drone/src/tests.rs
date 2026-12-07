//! Off-game tests of the pure parts: rotations, rates, physics, Inspire mode, gimbal, flights,
//! settings. Run with the stub harness (`cargo test`), the game is not needed.

use super::*;
use crate::flight::{Flight, Frame, GimbalSample};
use crate::gimbal::{body_attitude, focal_to_fov, gimbal_basis, Gimbal};
use crate::settings::{self, Config};
use crate::sim::{deadzone, rate, sticks, thrust, Axes, Drone, Sticks, Void, World};

fn close(a: f32, b: f32, eps: f32) -> bool {
    (a - b).abs() <= eps
}
fn vclose(a: Vec3, b: Vec3, eps: f32) -> bool {
    a.distance(b) <= eps
}

#[test]
fn rotation_round_trip() {
    for &(p, r, y) in &[(0.0, 0.0, 0.0), (0.3, 0.0, 1.0), (-0.7, 0.4, -2.5), (1.2, -1.0, 3.0), (0.0, 2.5, 0.5)] {
        let rot = noclip::Rotation { pitch: p, roll: r, yaw: y };
        let (f, u) = basis_of(rot);
        let back = rotation_of(f, u);
        assert!(close(back.pitch, p, 1e-4), "pitch {p} -> {}", back.pitch);
        assert!(close(wrap_rad(back.yaw - y), 0.0, 1e-4), "yaw {y} -> {}", back.yaw);
        assert!(close(wrap_rad(back.roll - r), 0.0, 1e-4), "roll {r} -> {}", back.roll);
    }
}

#[test]
fn game_conventions() {
    // heading 0 looks north (+y); a positive heading turns left (counter-clockwise)
    let (f, _) = basis_of(noclip::Rotation::default());
    assert!(vclose(f, Vec3::new(0.0, 1.0, 0.0), 1e-5));
    let (f, _) = basis_of(noclip::Rotation { pitch: 0.0, roll: 0.0, yaw: PI / 2.0 });
    assert!(vclose(f, Vec3::new(-1.0, 0.0, 0.0), 1e-5), "{f:?}");
    // positive pitch looks up, positive roll puts the right side down
    let (f, u) = basis_of(noclip::Rotation { pitch: 0.3, roll: 0.0, yaw: 0.0 });
    assert!(f.z > 0.0 && u.y < 0.0);
    let (f, u) = basis_of(noclip::Rotation { pitch: 0.0, roll: 0.3, yaw: 0.0 });
    assert!(right_of(f, u).z < 0.0);
}

fn level_drone() -> Drone {
    Drone::new(Vec3::new(0.0, 0.0, 100.0), Vec3::new(0.0, 1.0, 0.0), UP, Vec3::ZERO)
}

fn fly(d: &mut Drone, c: &Config, s: Sticks, seconds: f32) {
    let steps = (seconds / 0.033) as usize;
    for _ in 0..steps {
        d.step(c, &s, 0.033, &mut Void, false, false);
    }
}

#[test]
fn falls_without_throttle_and_climbs_with_it() {
    let c = Config::default();
    let mut d = level_drone();
    fly(&mut d, &c, Sticks::default(), 1.0);
    assert!(d.pos.z < 96.0, "free fall: {}", d.pos.z);
    let mut d = level_drone();
    fly(&mut d, &c, Sticks { thrust: 1.0, ..Default::default() }, 1.0);
    assert!(d.pos.z > 105.0, "full throttle climbs: {}", d.pos.z);
    // thrust/weight of the default quad is sensible for a 5" 6S
    let tw = thrust(&c, 1.0, 0.0) / (c.drone_mass * 9.8);
    assert!(tw > 3.0 && tw < 20.0, "thrust/weight {tw}");
}

#[test]
fn terminal_velocity_is_bounded() {
    let c = Config::default();
    let mut d = level_drone();
    // full throttle, nose down 60 deg: fast but not unbounded
    let r = d.right();
    d.fwd = rotate(d.fwd, r, -1.05);
    d.up = rotate(d.up, r, -1.05);
    fly(&mut d, &c, Sticks { thrust: 1.0, ..Default::default() }, 20.0);
    let v = d.vel.length() * 3.6;
    assert!(v > 80.0 && v < 400.0, "speed {v} km/h");
}

#[test]
fn stick_directions() {
    let c = Config::default();
    // pitch forward: nose goes down
    let mut d = level_drone();
    fly(&mut d, &c, Sticks { thrust: 0.5, pitch: 0.5, ..Default::default() }, 0.1);
    assert!(d.fwd.z < -0.05, "{:?}", d.fwd);
    // roll right: right side down
    let mut d = level_drone();
    fly(&mut d, &c, Sticks { thrust: 0.5, roll: 0.5, ..Default::default() }, 0.1);
    assert!(d.right().z < -0.05);
    // yaw right: turns clockwise (toward +x from north)
    let mut d = level_drone();
    fly(&mut d, &c, Sticks { thrust: 0.5, yaw: 0.5, ..Default::default() }, 0.1);
    assert!(d.fwd.x > 0.05, "{:?}", d.fwd);
}

#[test]
fn rates_match_ac_fpv_pro() {
    let mut c = Config::default();
    // Betaflight rate 1, super 0.7, expo 0 at full stick: 200 / 0.3 = 666.7 deg/s
    assert!(close(rate(&c, 0, 1.0), 666.67, 0.1));
    assert!(close(rate(&c, 0, -1.0), -666.67, 0.1));
    assert!(close(rate(&c, 0, 0.0), 0.0, 1e-6));
    c.rate_type = 1; // Actual: center 182, max 667
    assert!(close(rate(&c, 0, 1.0), 667.0, 0.01));
    c.rate_type = 2; // KISS: rate 1, rc rate 0.7, curve 0
    assert!(close(rate(&c, 0, 1.0), 666.67, 0.1));
}

#[test]
fn deadzone_and_stick_modes() {
    assert_eq!(deadzone(0.04, 5.0), 0.0);
    assert!(close(deadzone(1.0, 5.0), 1.0, 1e-6));
    let mut c = Config::default();
    c.deadzone = 0.0;
    c.invert_pitch = false;
    let a = Axes { left_x: 0.1, left_y: 0.5, right_x: 0.3, right_y: -0.4 };
    let s = sticks(&c, a);
    assert!(close(s.thrust, 0.5, 1e-6) && close(s.yaw, 0.1, 1e-6) && close(s.roll, 0.3, 1e-6) && close(s.pitch, -0.4, 1e-6));
    // upper half: stick centre and below = no thrust
    assert_eq!(sticks(&c, Axes { left_y: -0.5, ..a }).thrust, 0.0);
    c.throttle_mode = 1;
    assert!(close(sticks(&c, Axes { left_y: 0.0, ..a }).thrust, 0.5, 1e-6));
    c.stick_mode = 1;
    let s = sticks(&c, a);
    assert!(close(s.pitch, 0.5, 1e-6) && close(s.thrust, (-0.4 + 1.0) / 2.0, 1e-6));
}

struct Floor;
impl World for Floor {
    fn sweep(&mut self, from: Vec3, to: Vec3) -> Option<(Vec3, Vec3)> {
        if from.z >= 0.0 && to.z < 0.0 {
            let t = from.z / (from.z - to.z);
            Some((lerp(from, to, t), UP))
        } else {
            None
        }
    }
}

#[test]
fn collides_with_the_ground() {
    let c = Config::default();
    let mut d = Drone::new(Vec3::new(0.0, 0.0, 5.0), Vec3::new(0.0, 1.0, 0.0), UP, Vec3::new(0.0, 0.0, -20.0));
    for _ in 0..120 {
        d.step(&c, &Sticks::default(), 0.033, &mut Floor, false, false);
        assert!(d.pos.z >= -1e-3, "went through the floor: {}", d.pos.z);
    }
    // and goes through with collisions off
    let mut d = Drone::new(Vec3::new(0.0, 0.0, 5.0), Vec3::new(0.0, 1.0, 0.0), UP, Vec3::new(0.0, 0.0, -20.0));
    for _ in 0..30 {
        d.step(&c, &Sticks::default(), 0.033, &mut Floor, false, true);
    }
    assert!(d.pos.z < -1.0);
}

#[test]
fn inspire_brakes_and_holds_horizon() {
    let mut c = Config::default();
    c.inspire_mode = true;
    let mut d = level_drone();
    fly(&mut d, &c, Sticks { pitch: 1.0, ..Default::default() }, 4.0);
    let v = d.vel.dot(Vec3::new(0.0, 1.0, 0.0));
    assert!(v > 30.0 && v <= 36.5, "Sport max speed 36: {v}");
    assert!(d.fwd.z < -0.02, "nose down while flying forward");
    // the camera tilts up by about what the body pitched down
    let body_pitch = deg(asin(d.fwd.z));
    let cam = body_pitch + d.camera_tilt(&c);
    assert!(cam.abs() < 3.0, "horizon held: body {body_pitch}, camera {cam}");
    fly(&mut d, &c, Sticks::default(), 6.0);
    assert!(d.vel.length() < 0.5, "brakes to a hover: {:?}", d.vel);
    assert!(close(d.pos.z, 100.0, 0.5), "holds altitude");
}

#[test]
fn gimbal_basis_and_attitude() {
    let (f, u) = gimbal_basis(0.0, 0.0, 0.0);
    assert!(vclose(f, Vec3::new(0.0, 1.0, 0.0), 1e-5) && vclose(u, UP, 1e-5));
    let (f, u) = gimbal_basis(30.0, -20.0, 0.0);
    let (y, p, r) = body_attitude(f, u);
    assert!(close(y, 30.0, 1e-3) && close(p, -20.0, 1e-3) && close(r, 0.0, 1e-3));
    // tilt past straight down (underslung top shot): looks down and backwards
    let (f, _) = gimbal_basis(0.0, -120.0, 0.0);
    assert!(f.z < -0.8 && f.y < 0.0);
    assert!(close(focal_to_fov(20.25 / 2.0), 90.0, 1e-3));
}

#[test]
fn gimbal_operator_and_follow() {
    let c = Config::default();
    let mut gb = Gimbal::default();
    gb.reset();
    let (fwd, up) = (Vec3::new(0.0, 1.0, 0.0), UP);
    for _ in 0..30 {
        gb.follow(&c, 0.033, fwd, up);
        gb.operate(&c, 0.033, 1.0, 0.0, 0.0, fwd, up);
    }
    assert!(gb.yaw < -20.0, "stick right pans right: {}", gb.yaw);
    for _ in 0..30 {
        gb.follow(&c, 0.033, fwd, up);
        gb.operate(&c, 0.033, 0.0, 1.0, 0.0, fwd, up);
    }
    assert!(gb.pitch < -20.0, "stick forward tilts down: {}", gb.pitch);
    gb.recenter();
    for _ in 0..90 {
        gb.follow(&c, 0.033, fwd, up);
        gb.operate(&c, 0.033, 0.0, 0.0, 0.0, fwd, up);
    }
    assert!(gb.yaw.abs() < 1.0 && gb.pitch.abs() < 1.0, "recentred: {} {}", gb.yaw, gb.pitch);
}

#[test]
fn flight_sampling_and_files() {
    let mut fl = Flight::default();
    for i in 0..=100 {
        let t = i as f32 * 0.02;
        let h = t * 0.5;
        fl.push(Frame { t, pos: Vec3::new(t, 2.0 * t, 10.0), fwd: forward_of_heading(h), up: UP, spec: Some(Vec3::new(1.0, 0.0, 9.8)) });
    }
    fl.inspire = Some(false);
    let (p, _, _, s) = fl.sample(1.01).unwrap();
    assert!(vclose(p, Vec3::new(1.01, 2.02, 10.0), 1e-4) && s.is_some());
    let (f, _) = fl.stabilized(1.0, 0.3).unwrap();
    assert!(close(heading_of(f), 0.5, 0.05), "zero-phase smoothing keeps a constant turn: {}", heading_of(f));
    fl.record_gimbal(GimbalSample { t: 0.0, yaw: 0.0, pitch: 0.0, roll: 0.0 });
    fl.record_gimbal(GimbalSample { t: 1.0, yaw: 10.0, pitch: -5.0, roll: 1.0 });
    fl.record_gimbal(GimbalSample { t: 0.5, yaw: 3.0, pitch: 0.0, roll: 0.0 }); // rewound: cut and re-recorded
    assert_eq!(fl.gimbal.len(), 2);
    let text = fl.to_text();
    let back = Flight::from_text(&text).unwrap();
    assert_eq!(back.inspire, Some(false));
    assert!(back.frames.len() >= 60 && back.frames.len() <= 101);
    assert!(close(back.duration(), 2.0, 1e-3));
    assert_eq!(back.gimbal.len(), 2);
    assert!(Flight::from_text("garbage").is_none());
}

#[test]
fn settings_round_trip() {
    let mut c = Config::default();
    c.rate_type = 1;
    c.camera_angle = 33.0;
    c.inspire_max_speed[0] = 9.0;
    c.ronin_drift = true;
    let saved = settings::save(&c);
    let keys: alloc::vec::Vec<_> = saved.iter().map(|(k, _)| *k).collect();
    for (i, k) in keys.iter().enumerate() {
        assert!(!keys[i + 1..].contains(k), "key {k} saved twice");
    }
    let (back, bad) = settings::load(|k| saved.iter().find(|(s, _)| *s == k).map(|(_, v)| v.clone()));
    assert_eq!(bad, 0);
    assert_eq!(back, c);
    // the launcher page writes choice names and quoted strings
    let (c2, bad) = settings::load(|k| match k {
        "rate_type" => Some(String::from("\"kiss\"")),
        "camera_fov" => Some(String::from("500")),
        "collision" => Some(String::from("off")),
        "drone_mass" => Some(String::from("heavy")),
        _ => None,
    });
    assert_eq!(bad, 1);
    assert_eq!(c2.rate_type, 2);
    assert_eq!(c2.camera_fov, 130.0);
    assert!(!c2.collision);
    assert_eq!(c2.drone_mass, Config::default().drone_mass);
}

#[test]
fn input_presets() {
    let mut c = Config::default();
    c.invert_roll = true;
    settings::apply_input_preset(&mut c, true);
    assert!(!c.invert_pitch && !c.invert_roll && c.deadzone == 0.0 && c.throttle_mode == 1);
    settings::apply_input_preset(&mut c, false);
    assert!(c.invert_pitch && c.deadzone == 5.0 && c.throttle_mode == 0);
    let keys: alloc::vec::Vec<_> = settings::input_values(&c).into_iter().map(|(k, _)| k).collect();
    for k in ["invert_pitch", "invert_roll", "invert_yaw", "invert_throttle", "throttle_mode", "deadzone", "stick_mode", "raw_input", "controller_slot"] {
        assert!(keys.contains(&k), "{k} not saved with the input settings");
    }
}

/// Prints the settings table as JSON for the launcher page (`cargo test dump_params -- --ignored --nocapture`).
#[test]
#[ignore]
fn dump_params() {
    use crate::settings::{Group, Kind, Show, PARAMS};
    let d = Config::default();
    let mut out = String::from("[\n");
    for p in PARAMS {
        let group = match p.group {
            Group::Drone => "Drone",
            Group::Rates => "Rates",
            Group::Camera => "Camera",
            Group::Input => "Input",
            Group::Inspire => "Inspire",
            Group::DualOp => "Dual OP",
        };
        let kind = match p.kind {
            Kind::Num { min, max, step, unit, decimals } => format!(
                "\"type\":\"num\",\"min\":{},\"max\":{},\"step\":{},\"unit\":\"{}\",\"decimals\":{}",
                min, max, step, unit.trim(), decimals
            ),
            Kind::Bool => String::from("\"type\":\"bool\""),
            Kind::Choice(o) => format!("\"type\":\"choice\",\"options\":[{}]", o.iter().map(|x| format!("\"{}\"", x)).collect::<alloc::vec::Vec<_>>().join(",")),
        };
        let show = match p.show {
            Show::Always => String::from("null"),
            Show::RateType(t) => format!("{{\"rate_type\":{}}}", t),
            Show::InspireMode(m) => format!("{{\"inspire_flight_mode\":{}}}", m),
        };
        out.push_str(&format!(
            "{{\"key\":\"{}\",\"label\":\"{}\",\"group\":\"{}\",{},\"def\":{},\"show\":{},\"help\":\"{}\"}},\n",
            p.key, p.label, group, kind, (p.get)(&d), show, p.help.replace('\\', "\\\\")
        ));
    }
    out.pop();
    out.pop();
    out.push_str("\n]");
    std::println!("PARAMS_JSON_START\n{}\nPARAMS_JSON_END", out);
}
