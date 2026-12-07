//! All the settings, with their defaults, in one table: the in-game menu, the save/load code and
//! the launcher page (`noclip_fpv_drone.ui.html`) are all driven by it.
//!
//! Every setting is a flat key of the mod's `[mod]` section (`mods\noclip_fpv_drone.toml`, which the
//! launcher page writes). Values changed in the in-game menu and saved there go to
//! `mods\noclip-fpv-drone\settings.toml`, which wins over the launcher file until they are
//! forgotten (menu: Settings > Forget in-game changes).

use alloc::format;
use alloc::string::String;

/// The settings as the simulation reads them.
#[derive(Clone, Debug, PartialEq)]
pub struct Config {
    // --- Drone / physics (internal model defaults) ---
    /// 0 internal, 1 libfpv (real Betaflight; its own radio/pad setup).
    pub physics_engine: u8,
    pub drone_mass: f32,
    pub prop_diameter: f32,
    pub prop_pitch: f32,
    pub motor_kv: f32,
    pub battery_cells: f32,
    pub air_density: f32,
    pub air_drag: f32,
    pub drone_surface_area: f32,
    pub min_surface_area_coeff: f32,
    pub gravity: f32,
    pub linear_acceleration: bool,
    pub time_scale: f32,
    pub collision: bool,
    pub bounciness: f32,
    pub ground_friction: f32,
    pub simulation_value: f32,
    pub launch_speed: f32,

    // --- Rates ---
    pub rate_type: u8, // 0 betaflight, 1 actual, 2 kiss
    /// Betaflight / KISS: rate, super, expo (KISS: curve), per axis [roll, pitch, yaw]
    pub rc_rate: [f32; 3],
    pub super_rate: [f32; 3],
    pub expo: [f32; 3],
    /// Actual: center sensitivity, max rate, expo
    pub center_sensitivity: [f32; 3],
    pub max_rate: [f32; 3],
    pub actual_expo: [f32; 3],

    // --- Camera ---
    pub camera_angle: f32,
    pub camera_fov: f32,
    /// Chase (third person) camera smoothing, 0..100 (0 = rigid).
    pub chase_smoothing: f32,
    /// The speed / altitude line in the game's hint box.
    pub osd: bool,
    /// The OSD in the FPV view: 0 clean, 1 the game's own (race drone), 2 Betaflight (libfpv).
    pub osd_mode: u8,
    /// Betaflight OSD font: 0 default, 1 bold.
    pub osd_font: u8,
    /// The game's race drone model: 0 stock (the game's own), 1 5inch (Noclip FPV Drone Replacement). Sets the camera distances.
    pub drone_model: u8,
    /// Hide the game's HUD while flying: 0 never, 1 in the FPV view, 2 always.
    pub hide_hud: u8,
    /// Update the drone and camera once per game frame (hook on a script command), not only ~30 times a second.
    pub frame_sync: bool,
    /// libfpv's drone sound (motors, Betaflight beeper).
    pub sound: bool,
    /// Its volume, percent (0..200).
    pub sound_volume: f32,

    // --- Input ---
    pub stick_mode: u8,    // 0 Mode 2, 1 Mode 1
    pub throttle_mode: u8, // 0 zero at centre, 1 full travel, 2 3D
    pub invert_throttle: bool,
    pub invert_roll: bool,
    pub invert_pitch: bool,
    pub invert_yaw: bool,
    pub deadzone: f32,
    pub hold_player: bool,
    pub raw_input: bool,
    pub controller_slot: u8, // 0 auto, 1..=4

    // --- Inspire mode ---
    pub inspire_mode: bool,
    pub inspire_flight_mode: u8, // 0 T, 1 N, 2 S
    /// Per flight mode [T, N, S]
    pub inspire_max_speed: [f32; 3],
    pub inspire_climb_speed: [f32; 3],
    pub inspire_yaw_rate: [f32; 3],
    pub inspire_response: [f32; 3],
    pub inspire_max_accel: [f32; 3],
    pub inspire_max_tilt: [f32; 3],
    pub inspire_expo: [f32; 3],
    pub inspire_camera_tilt: f32,
    pub inspire_camera_fov: f32,

    // --- Dual OP (gimbal operator on a recorded flight) ---
    pub dual_op: bool,
    pub gimbal_mode: u8, // 0 lock, 1 pan follow, 2 pan/tilt follow, 3 FPV
    /// [pan, tilt, roll]
    pub gimbal_max_speed: [f32; 3],
    pub gimbal_smoothing: [f32; 3],
    pub gimbal_expo: [f32; 3],
    pub gimbal_follow_speed: f32,
    pub invert_gimbal_tilt: bool,
    pub focal_length: f32,
    pub ronin_drift: bool,
    pub slow_motion: bool,
    pub slow_motion_factor: f32,
    pub gyroflow: bool,
    pub gyroflow_smoothness: f32,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            physics_engine: 1,
            drone_mass: 0.881,
            prop_diameter: 5.0,
            prop_pitch: 4.3,
            motor_kv: 1700.0,
            battery_cells: 6.0,
            air_density: 1.0,
            air_drag: 1.0,
            drone_surface_area: 0.015,
            min_surface_area_coeff: 0.4,
            gravity: 1.0,
            linear_acceleration: false,
            time_scale: 1.0,
            collision: true,
            bounciness: 0.1,
            ground_friction: 0.1,
            simulation_value: 0.0,
            launch_speed: 10.0,

            rate_type: 0,
            rc_rate: [1.0; 3],
            super_rate: [0.7; 3],
            expo: [0.0; 3],
            center_sensitivity: [182.0; 3],
            max_rate: [667.0; 3],
            actual_expo: [0.5; 3],

            camera_angle: 25.0,
            camera_fov: 75.0,
            chase_smoothing: 25.0,
            osd: false,
            osd_mode: 2,
            osd_font: 0,
            drone_model: 0,
            hide_hud: 1,
            frame_sync: true,
            sound: true,
            sound_volume: 100.0,

            stick_mode: 0,
            throttle_mode: 0,
            invert_throttle: false,
            invert_roll: false,
            invert_pitch: true,
            invert_yaw: false,
            deadzone: 5.0,
            hold_player: true,
            raw_input: true,
            controller_slot: 0,

            inspire_mode: false,
            inspire_flight_mode: 2,
            inspire_max_speed: [7.0, 20.0, 36.0],
            inspire_climb_speed: [3.0, 8.0, 12.0],
            inspire_yaw_rate: [30.0, 80.0, 100.0],
            inspire_response: [1.4, 0.9, 0.8],
            inspire_max_accel: [3.0, 6.0, 8.0],
            inspire_max_tilt: [12.0, 20.0, 25.0],
            inspire_expo: [0.5, 0.3, 0.3],
            inspire_camera_tilt: 0.0,
            inspire_camera_fov: 75.0,

            dual_op: false,
            gimbal_mode: 0,
            gimbal_max_speed: [120.0, 120.0, 60.0],
            gimbal_smoothing: [20.0; 3],
            gimbal_expo: [0.0; 3],
            gimbal_follow_speed: 25.0,
            invert_gimbal_tilt: false,
            focal_length: 20.0,
            ronin_drift: false,
            slow_motion: false,
            slow_motion_factor: 2.0,
            gyroflow: false,
            gyroflow_smoothness: 0.5,
        }
    }
}

impl Config {
    /// Index of the active Inspire flight mode (0 T, 1 N, 2 S).
    pub fn im(&self) -> usize {
        (self.inspire_flight_mode as usize).min(2)
    }
}

/// Menu pages a setting is shown on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Group {
    Drone,
    Rates,
    Camera,
    Input,
    Inspire,
    DualOp,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind {
    Num { min: f32, max: f32, step: f32, unit: &'static str, decimals: u8 },
    Bool,
    Choice(&'static [&'static str]),
}

/// When a setting is shown in the menu (some depend on the rate type or the Inspire mode).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Show {
    Always,
    RateType(u8),
    InspireMode(u8),
}

pub struct Param {
    pub key: &'static str,
    pub label: &'static str,
    pub group: Group,
    pub kind: Kind,
    pub show: Show,
    pub help: &'static str,
    pub get: fn(&Config) -> f32,
    pub set: fn(&mut Config, f32),
}

impl Param {
    pub fn visible(&self, c: &Config) -> bool {
        match self.show {
            Show::Always => true,
            Show::RateType(t) => c.rate_type == t,
            Show::InspireMode(m) => c.inspire_flight_mode == m,
        }
    }

    /// Clamps / rounds a value to what the setting accepts.
    pub fn sanitize(&self, v: f32) -> f32 {
        if !v.is_finite() {
            return (self.get)(&Config::default());
        }
        match self.kind {
            Kind::Num { min, max, .. } => v.clamp(min, max),
            Kind::Bool => {
                if v != 0.0 {
                    1.0
                } else {
                    0.0
                }
            }
            Kind::Choice(opts) => {
                let i = v as i32;
                i.clamp(0, opts.len() as i32 - 1) as f32
            }
        }
    }

    /// The value as the menu shows it.
    pub fn display(&self, c: &Config) -> String {
        let v = (self.get)(c);
        match self.kind {
            Kind::Num { unit, decimals, .. } => match decimals {
                0 => format!("{:.0}{}", v, unit),
                1 => format!("{:.1}{}", v, unit),
                2 => format!("{:.2}{}", v, unit),
                _ => format!("{:.3}{}", v, unit),
            },
            Kind::Bool => String::from(if v != 0.0 { "On" } else { "Off" }),
            Kind::Choice(opts) => String::from(opts[(v as usize).min(opts.len() - 1)]),
        }
    }

    /// The value as the in-game save keeps it. Choices are written as their index (a bare number
    /// needs no TOML quoting); [`Param::parse`] reads both the index and the name the launcher
    /// page writes.
    pub fn serialize(&self, c: &Config) -> String {
        let v = (self.get)(c);
        match self.kind {
            Kind::Num { .. } => format!("{}", v),
            Kind::Bool => String::from(if v != 0.0 { "true" } else { "false" }),
            Kind::Choice(opts) => format!("{}", (v as usize).min(opts.len() - 1)),
        }
    }

    /// Reads a value from its text in the config file (`None` if it doesn't parse).
    pub fn parse(&self, text: &str) -> Option<f32> {
        let t = text.trim().trim_matches('"');
        match self.kind {
            Kind::Num { .. } => t.parse::<f32>().ok().filter(|v| v.is_finite()),
            Kind::Bool => match t.to_ascii_lowercase().as_str() {
                "true" | "yes" | "on" | "1" => Some(1.0),
                "false" | "no" | "off" | "0" => Some(0.0),
                _ => None,
            },
            Kind::Choice(opts) => opts
                .iter()
                .position(|o| o.eq_ignore_ascii_case(t))
                .or_else(|| LEGACY_CHOICES.iter().find(|(k, n, _)| *k == self.key && n.eq_ignore_ascii_case(t)).map(|(_, _, i)| *i))
                .map(|i| i as f32)
                .or_else(|| t.parse::<f32>().ok()),
        }
    }
}

const fn num(min: f32, max: f32, step: f32, unit: &'static str, decimals: u8) -> Kind {
    Kind::Num { min, max, step, unit, decimals }
}

/// Choice names of earlier versions: (key, name, index).
const LEGACY_CHOICES: &[(&str, &str, usize)] = &[("throttle_mode", "upper_half", 0), ("throttle_mode", "full", 1)];

pub const OSD_MODES: &[&str] = &["clean", "game", "betaflight"];
pub const HIDE_HUD: &[&str] = &["never", "fpv", "always"];
pub const OSD_FONTS: &[&str] = &["default", "bold"];
pub const DRONE_MODELS: &[&str] = &["stock", "5inch"];
pub const PHYSICS_ENGINES: &[&str] = &["internal", "libfpv"];
pub const RATE_TYPES: &[&str] = &["betaflight", "actual", "kiss"];
pub const STICK_MODES: &[&str] = &["mode2", "mode1"];
pub const THROTTLE_MODES: &[&str] = &["zero_center", "full_travel", "3d"];
pub const CONTROLLER_SLOTS: &[&str] = &["auto", "1", "2", "3", "4"];
pub const INSPIRE_MODES: &[&str] = &["T", "N", "S"];
pub const INSPIRE_MODE_NAMES: [&str; 3] = ["Tripod", "Normal", "Sport"];
pub const GIMBAL_MODES: &[&str] = &["lock", "pan", "pantilt", "fpv"];
pub const GIMBAL_MODE_NAMES: [&str; 4] = ["Lock", "Pan follow", "Pan/Tilt follow", "FPV"];

/// A `Param` for one field (`$f` a plain field, or `$f[$i]` one element of an array field).
macro_rules! p {
    ($key:literal, $label:literal, $group:ident, $kind:expr, $show:expr, $help:literal, num $f:ident $([$i:literal])?) => {
        Param {
            key: $key,
            label: $label,
            group: Group::$group,
            kind: $kind,
            show: $show,
            help: $help,
            get: |c| c.$f $([$i])?,
            set: |c, v| c.$f $([$i])? = v,
        }
    };
    ($key:literal, $label:literal, $group:ident, $help:literal, bool $f:ident) => {
        Param {
            key: $key,
            label: $label,
            group: Group::$group,
            kind: Kind::Bool,
            show: Show::Always,
            help: $help,
            get: |c| if c.$f { 1.0 } else { 0.0 },
            set: |c, v| c.$f = v != 0.0,
        }
    };
    ($key:literal, $label:literal, $group:ident, $opts:expr, $help:literal, choice $f:ident) => {
        Param {
            key: $key,
            label: $label,
            group: Group::$group,
            kind: Kind::Choice($opts),
            show: Show::Always,
            help: $help,
            get: |c| c.$f as f32,
            set: |c, v| c.$f = v as u8,
        }
    };
}

const A: Show = Show::Always;
const BF: Show = Show::RateType(0);
const AC: Show = Show::RateType(1);
const KS: Show = Show::RateType(2);
const IT: Show = Show::InspireMode(0);
const IN: Show = Show::InspireMode(1);
const IS: Show = Show::InspireMode(2);

pub static PARAMS: &[Param] = &[
    // Drone
    p!("physics_engine", "Physics engine", Drone, PHYSICS_ENGINES, "libfpv: real Betaflight, radio and pad set up in libfpv (rates, preset, arm switch); internal: the settings below. Inspire mode always uses internal", choice physics_engine),
    p!("drone_mass", "Drone mass", Drone, num(0.1, 5.0, 0.01, " kg", 3), A, "All-up weight of the quad", num drone_mass),
    p!("prop_diameter", "Prop diameter", Drone, num(2.0, 10.0, 0.1, " in", 1), A, "Propeller diameter (inches)", num prop_diameter),
    p!("prop_pitch", "Prop pitch", Drone, num(1.0, 8.0, 0.1, " in", 1), A, "Propeller pitch (inches)", num prop_pitch),
    p!("motor_kv", "Motor KV", Drone, num(500.0, 4000.0, 50.0, " KV", 0), A, "Motor KV", num motor_kv),
    p!("battery_cells", "Battery cells", Drone, num(1.0, 8.0, 1.0, "S", 0), A, "LiPo cell count", num battery_cells),
    p!("air_density", "Air density", Drone, num(0.5, 1.5, 0.05, "", 2), A, "1 = sea level", num air_density),
    p!("air_drag", "Air drag", Drone, num(0.0, 3.0, 0.05, "", 2), A, "Drag coefficient multiplier", num air_drag),
    p!("drone_surface_area", "Surface area", Drone, num(0.005, 0.1, 0.001, " m2", 3), A, "Frontal area at full inflow", num drone_surface_area),
    p!("min_surface_area_coeff", "Min. area coefficient", Drone, num(0.0, 1.0, 0.05, "", 2), A, "Area left when flying flat into the wind", num min_surface_area_coeff),
    p!("gravity", "Gravity", Drone, num(0.0, 2.0, 0.05, " g", 2), A, "1 = Earth gravity", num gravity),
    p!("linear_acceleration", "Linear acceleration", Drone, "Simple thrust model (throttle x KV / 30)", bool linear_acceleration),
    p!("time_scale", "Time", Drone, num(0.1, 2.0, 0.05, "x", 2), A, "Speed of the drone simulation", num time_scale),
    p!("collision", "Collision", Drone, "Bounce off the map, vehicles and props", bool collision),
    p!("bounciness", "Bounciness", Drone, num(0.0, 1.0, 0.05, "", 2), A, "How much speed a bounce keeps", num bounciness),
    p!("ground_friction", "Ground friction", Drone, num(0.0, 1.0, 0.05, "", 2), A, "Speed lost sliding along a surface", num ground_friction),
    p!("simulation_value", "Simulation value", Drone, num(0.0, 100.0, 5.0, "", 0), A, "Light turbulence and prop wash (0 = off)", num simulation_value),
    p!("launch_speed", "Launch speed", Drone, num(0.0, 30.0, 1.0, " m/s", 0), A, "Upward speed when the drone is armed", num launch_speed),
    // Rates
    p!("rate_type", "Rates type", Rates, RATE_TYPES, "Betaflight, Actual or KISS rates", choice rate_type),
    p!("roll_rate", "Roll RC rate", Rates, num(0.1, 3.0, 0.01, "", 2), BF, "Betaflight RC rate", num rc_rate[0]),
    p!("roll_super", "Roll super rate", Rates, num(0.0, 0.99, 0.01, "", 2), BF, "Betaflight super rate", num super_rate[0]),
    p!("roll_expo", "Roll expo", Rates, num(0.0, 1.0, 0.01, "", 2), BF, "Betaflight expo", num expo[0]),
    p!("pitch_rate", "Pitch RC rate", Rates, num(0.1, 3.0, 0.01, "", 2), BF, "Betaflight RC rate", num rc_rate[1]),
    p!("pitch_super", "Pitch super rate", Rates, num(0.0, 0.99, 0.01, "", 2), BF, "Betaflight super rate", num super_rate[1]),
    p!("pitch_expo", "Pitch expo", Rates, num(0.0, 1.0, 0.01, "", 2), BF, "Betaflight expo", num expo[1]),
    p!("yaw_rate", "Yaw RC rate", Rates, num(0.1, 3.0, 0.01, "", 2), BF, "Betaflight RC rate", num rc_rate[2]),
    p!("yaw_super", "Yaw super rate", Rates, num(0.0, 0.99, 0.01, "", 2), BF, "Betaflight super rate", num super_rate[2]),
    p!("yaw_expo", "Yaw expo", Rates, num(0.0, 1.0, 0.01, "", 2), BF, "Betaflight expo", num expo[2]),
    p!("roll_rate", "Roll rate", Rates, num(0.1, 3.0, 0.01, "", 2), KS, "KISS rate", num rc_rate[0]),
    p!("roll_super", "Roll RC rate", Rates, num(0.0, 0.99, 0.01, "", 2), KS, "KISS RC rate", num super_rate[0]),
    p!("roll_expo", "Roll curve", Rates, num(0.0, 1.0, 0.01, "", 2), KS, "KISS RC curve", num expo[0]),
    p!("pitch_rate", "Pitch rate", Rates, num(0.1, 3.0, 0.01, "", 2), KS, "KISS rate", num rc_rate[1]),
    p!("pitch_super", "Pitch RC rate", Rates, num(0.0, 0.99, 0.01, "", 2), KS, "KISS RC rate", num super_rate[1]),
    p!("pitch_expo", "Pitch curve", Rates, num(0.0, 1.0, 0.01, "", 2), KS, "KISS RC curve", num expo[1]),
    p!("yaw_rate", "Yaw rate", Rates, num(0.1, 3.0, 0.01, "", 2), KS, "KISS rate", num rc_rate[2]),
    p!("yaw_super", "Yaw RC rate", Rates, num(0.0, 0.99, 0.01, "", 2), KS, "KISS RC rate", num super_rate[2]),
    p!("yaw_expo", "Yaw curve", Rates, num(0.0, 1.0, 0.01, "", 2), KS, "KISS RC curve", num expo[2]),
    p!("roll_center", "Roll center sensitivity", Rates, num(10.0, 1000.0, 5.0, " deg/s", 0), AC, "Actual rates", num center_sensitivity[0]),
    p!("roll_max_rate", "Roll max rate", Rates, num(10.0, 2000.0, 10.0, " deg/s", 0), AC, "Actual rates", num max_rate[0]),
    p!("roll_actual_expo", "Roll expo", Rates, num(0.0, 1.0, 0.01, "", 2), AC, "Actual rates", num actual_expo[0]),
    p!("pitch_center", "Pitch center sensitivity", Rates, num(10.0, 1000.0, 5.0, " deg/s", 0), AC, "Actual rates", num center_sensitivity[1]),
    p!("pitch_max_rate", "Pitch max rate", Rates, num(10.0, 2000.0, 10.0, " deg/s", 0), AC, "Actual rates", num max_rate[1]),
    p!("pitch_actual_expo", "Pitch expo", Rates, num(0.0, 1.0, 0.01, "", 2), AC, "Actual rates", num actual_expo[1]),
    p!("yaw_center", "Yaw center sensitivity", Rates, num(10.0, 1000.0, 5.0, " deg/s", 0), AC, "Actual rates", num center_sensitivity[2]),
    p!("yaw_max_rate", "Yaw max rate", Rates, num(10.0, 2000.0, 10.0, " deg/s", 0), AC, "Actual rates", num max_rate[2]),
    p!("yaw_actual_expo", "Yaw expo", Rates, num(0.0, 1.0, 0.01, "", 2), AC, "Actual rates", num actual_expo[2]),
    // Camera
    p!("camera_angle", "Camera angle", Camera, num(-30.0, 80.0, 1.0, " deg", 0), A, "FPV camera uptilt", num camera_angle),
    p!("camera_fov", "Camera FOV", Camera, num(30.0, 130.0, 1.0, " deg", 0), A, "Vertical field of view", num camera_fov),
    p!("chase_smoothing", "Chase camera smoothing", Camera, num(0.0, 100.0, 1.0, "", 0), A, "Third person view delay: 0 = rigid, 100 = 0.5 s (the FPV view stays rigid)", num chase_smoothing),
    p!("osd_mode", "OSD", Camera, OSD_MODES, "FPV view: clean (none), game (the race drone's own) or betaflight (the real Betaflight OSD, libfpv physics)", choice osd_mode),
    p!("osd_font", "OSD font", Camera, OSD_FONTS, "Betaflight OSD font", choice osd_font),
    p!("drone_model", "Race drone model", Camera, DRONE_MODELS, "stock: the game's own race drone (chase camera 2 m back). 5inch: the 220 mm model of Noclip FPV Drone Replacement (chase camera 1 m back)", choice drone_model),
    p!("hide_hud", "Hide game HUD", Camera, HIDE_HUD, "Takes the game's HUD (weapon, minimap...) off the screen while flying: never, in the FPV view, or always", choice hide_hud),
    p!("frame_sync", "Update every frame", Camera, "Moves the drone and the camera on every game frame (smooth). Off: only ~30 times a second, as before", bool frame_sync),
    p!("sound", "Drone sound", Camera, "libfpv's sound: motors, props and Betaflight's beeper (libfpv physics only)", bool sound),
    p!("sound_volume", "Drone sound volume", Camera, num(0.0, 200.0, 5.0, " %", 0), A, "Volume of libfpv's drone sound", num sound_volume),
    p!("osd", "Info hint", Camera, "Speed / altitude in the hint box", bool osd),
    // Input
    p!("stick_mode", "Stick mode", Input, STICK_MODES, "Mode 2: throttle/yaw left. Mode 1: throttle/roll right", choice stick_mode),
    p!("throttle_mode", "Throttle", Input, THROTTLE_MODES, "zero_center: 0% at the stick centre (upper half only). full_travel: 0% at the bottom, 50% at the centre. 3d: reversible", choice throttle_mode),
    p!("invert_throttle", "Invert throttle", Input, "", bool invert_throttle),
    p!("invert_roll", "Invert roll", Input, "", bool invert_roll),
    p!("invert_pitch", "Invert pitch", Input, "", bool invert_pitch),
    p!("invert_yaw", "Invert yaw", Input, "", bool invert_yaw),
    p!("deadzone", "Stick deadzone", Input, num(0.0, 30.0, 1.0, " %", 0), A, "Applied to roll, pitch and yaw", num deadzone),
    p!("raw_input", "Direct controller input", Input, "Reads the controller from Windows: no game dead zone (needed for radios)", bool raw_input),
    p!("controller_slot", "Controller", Input, CONTROLLER_SLOTS, "Which XInput controller (auto: the first connected)", choice controller_slot),
    p!("hold_player", "Hold player in place", Input, "Puts the character back where it stood while you fly", bool hold_player),
    // Inspire
    p!("inspire_mode", "Inspire mode", Inspire, "DJI Inspire 3 style GPS flight", bool inspire_mode),
    p!("inspire_flight_mode", "Flight mode", Inspire, INSPIRE_MODES, "T Tripod, N Normal, S Sport", choice inspire_flight_mode),
    p!("inspire_t_max_speed", "Max speed", Inspire, num(1.0, 40.0, 1.0, " m/s", 0), IT, "Tripod", num inspire_max_speed[0]),
    p!("inspire_t_climb_speed", "Climb speed", Inspire, num(0.5, 15.0, 0.5, " m/s", 1), IT, "Tripod", num inspire_climb_speed[0]),
    p!("inspire_t_yaw_rate", "Yaw rate", Inspire, num(5.0, 200.0, 5.0, " deg/s", 0), IT, "Tripod", num inspire_yaw_rate[0]),
    p!("inspire_t_response", "Response", Inspire, num(0.05, 3.0, 0.05, " s", 2), IT, "Tripod: time to reach the stick speed", num inspire_response[0]),
    p!("inspire_t_max_accel", "Max acceleration", Inspire, num(0.5, 15.0, 0.5, " m/s2", 1), IT, "Tripod", num inspire_max_accel[0]),
    p!("inspire_t_max_tilt", "Max tilt", Inspire, num(1.0, 45.0, 1.0, " deg", 0), IT, "Tripod", num inspire_max_tilt[0]),
    p!("inspire_t_expo", "Expo", Inspire, num(0.0, 1.0, 0.05, "", 2), IT, "Tripod", num inspire_expo[0]),
    p!("inspire_n_max_speed", "Max speed", Inspire, num(1.0, 40.0, 1.0, " m/s", 0), IN, "Normal", num inspire_max_speed[1]),
    p!("inspire_n_climb_speed", "Climb speed", Inspire, num(0.5, 15.0, 0.5, " m/s", 1), IN, "Normal", num inspire_climb_speed[1]),
    p!("inspire_n_yaw_rate", "Yaw rate", Inspire, num(5.0, 200.0, 5.0, " deg/s", 0), IN, "Normal", num inspire_yaw_rate[1]),
    p!("inspire_n_response", "Response", Inspire, num(0.05, 3.0, 0.05, " s", 2), IN, "Normal: time to reach the stick speed", num inspire_response[1]),
    p!("inspire_n_max_accel", "Max acceleration", Inspire, num(0.5, 15.0, 0.5, " m/s2", 1), IN, "Normal", num inspire_max_accel[1]),
    p!("inspire_n_max_tilt", "Max tilt", Inspire, num(1.0, 45.0, 1.0, " deg", 0), IN, "Normal", num inspire_max_tilt[1]),
    p!("inspire_n_expo", "Expo", Inspire, num(0.0, 1.0, 0.05, "", 2), IN, "Normal", num inspire_expo[1]),
    p!("inspire_s_max_speed", "Max speed", Inspire, num(1.0, 40.0, 1.0, " m/s", 0), IS, "Sport", num inspire_max_speed[2]),
    p!("inspire_s_climb_speed", "Climb speed", Inspire, num(0.5, 15.0, 0.5, " m/s", 1), IS, "Sport", num inspire_climb_speed[2]),
    p!("inspire_s_yaw_rate", "Yaw rate", Inspire, num(5.0, 200.0, 5.0, " deg/s", 0), IS, "Sport", num inspire_yaw_rate[2]),
    p!("inspire_s_response", "Response", Inspire, num(0.05, 3.0, 0.05, " s", 2), IS, "Sport: time to reach the stick speed", num inspire_response[2]),
    p!("inspire_s_max_accel", "Max acceleration", Inspire, num(0.5, 15.0, 0.5, " m/s2", 1), IS, "Sport", num inspire_max_accel[2]),
    p!("inspire_s_max_tilt", "Max tilt", Inspire, num(1.0, 45.0, 1.0, " deg", 0), IS, "Sport", num inspire_max_tilt[2]),
    p!("inspire_s_expo", "Expo", Inspire, num(0.0, 1.0, 0.05, "", 2), IS, "Sport", num inspire_expo[2]),
    p!("inspire_camera_tilt", "Camera tilt", Inspire, num(-90.0, 30.0, 1.0, " deg", 0), A, "Inspire camera tilt (horizon held)", num inspire_camera_tilt),
    p!("inspire_camera_fov", "Camera FOV", Inspire, num(10.0, 130.0, 1.0, " deg", 0), A, "Inspire camera vertical field of view", num inspire_camera_fov),
    // Dual OP
    p!("dual_op", "Dual OP", DualOp, "Records the flight; replay it with a gimbal operator", bool dual_op),
    p!("gimbal_mode", "Ronin mode", DualOp, GIMBAL_MODES, "lock / pan follow / pan-tilt follow / FPV", choice gimbal_mode),
    p!("gimbal_pan_max_speed", "Pan max speed", DualOp, num(5.0, 360.0, 5.0, " deg/s", 0), A, "", num gimbal_max_speed[0]),
    p!("gimbal_tilt_max_speed", "Tilt max speed", DualOp, num(5.0, 360.0, 5.0, " deg/s", 0), A, "", num gimbal_max_speed[1]),
    p!("gimbal_roll_max_speed", "Roll max speed", DualOp, num(5.0, 360.0, 5.0, " deg/s", 0), A, "", num gimbal_max_speed[2]),
    p!("gimbal_pan_smoothing", "Pan smoothing", DualOp, num(0.0, 100.0, 1.0, "", 0), A, "0 = immediate, 100 = 1.5 s", num gimbal_smoothing[0]),
    p!("gimbal_tilt_smoothing", "Tilt smoothing", DualOp, num(0.0, 100.0, 1.0, "", 0), A, "0 = immediate, 100 = 1.5 s", num gimbal_smoothing[1]),
    p!("gimbal_roll_smoothing", "Roll smoothing", DualOp, num(0.0, 100.0, 1.0, "", 0), A, "0 = immediate, 100 = 1.5 s", num gimbal_smoothing[2]),
    p!("gimbal_pan_expo", "Pan expo", DualOp, num(0.0, 1.0, 0.05, "", 2), A, "", num gimbal_expo[0]),
    p!("gimbal_tilt_expo", "Tilt expo", DualOp, num(0.0, 1.0, 0.05, "", 2), A, "", num gimbal_expo[1]),
    p!("gimbal_roll_expo", "Roll expo", DualOp, num(0.0, 1.0, 0.05, "", 2), A, "", num gimbal_expo[2]),
    p!("gimbal_follow_speed", "Follow speed", DualOp, num(0.0, 100.0, 1.0, "", 0), A, "How fast the followed axes trail the drone", num gimbal_follow_speed),
    p!("invert_gimbal_tilt", "Invert gimbal tilt", DualOp, "", bool invert_gimbal_tilt),
    p!("focal_length", "Focal length", DualOp, num(6.0, 200.0, 1.0, " mm", 0), A, "Full frame lens, for the gimbal and the FPV replay", num focal_length),
    p!("ronin_drift", "Ronin roll drift", DualOp, "Horizon drift under lateral G, like a RS 3 Pro", bool ronin_drift),
    p!("slow_motion", "Slow motion", DualOp, "Replays the flight slower (the gimbal stays real time)", bool slow_motion),
    p!("slow_motion_factor", "Slow motion factor", DualOp, num(1.0, 12.0, 0.5, "x", 1), A, "", num slow_motion_factor),
    p!("gyroflow", "Gyroflow", DualOp, "Zero-lag smoothing of the replayed attitude", bool gyroflow),
    p!("gyroflow_smoothness", "Gyroflow smoothness", DualOp, num(0.05, 3.0, 0.05, " s", 2), A, "", num gyroflow_smoothness),
];

/// Input presets: a gamepad (pitch inverted, 5 % dead zone, throttle zero at the stick centre)
/// or a radio (no inversion, no dead zone, throttle on the full travel).
pub fn apply_input_preset(c: &mut Config, radio: bool) {
    c.invert_throttle = false;
    c.invert_roll = false;
    c.invert_yaw = false;
    c.invert_pitch = !radio;
    c.deadzone = if radio { 0.0 } else { 5.0 };
    c.throttle_mode = if radio { 1 } else { 0 };
}

/// The Input settings as (key, text): what is saved automatically when they change.
pub fn input_values(c: &Config) -> alloc::vec::Vec<(&'static str, String)> {
    PARAMS.iter().filter(|p| p.group == Group::Input).map(|p| (p.key, p.serialize(c))).collect()
}

/// Reads every setting with `lookup` (key -> text), keeping the default for missing or bad ones.
pub fn load(mut lookup: impl FnMut(&str) -> Option<String>) -> (Config, usize) {
    let mut c = Config::default();
    let mut bad = 0;
    for p in PARAMS {
        if let Some(text) = lookup(p.key) {
            match p.parse(&text) {
                Some(v) => (p.set)(&mut c, p.sanitize(v)),
                None => bad += 1,
            }
        }
    }
    (c, bad)
}

/// Every setting as (key, text), each key once.
pub fn save(c: &Config) -> alloc::vec::Vec<(&'static str, String)> {
    let mut out: alloc::vec::Vec<(&'static str, String)> = alloc::vec::Vec::new();
    for p in PARAMS {
        if !out.iter().any(|(k, _)| *k == p.key) {
            out.push((p.key, p.serialize(c)));
        }
    }
    out
}
