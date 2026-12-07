//! Noclip FPV Drone for GTA VI (larp), by NoclipFPV: an FPV acro drone camera with quad physics (libfpv,
//! real Betaflight, or the internal model), an Inspire 3 style GPS mode, Dual OP (record a flight, then fly
//! the gimbal over it), and FPV physics and controls for the game's own drone in drone races.
//!
//! Default hotkeys (rebind in `[keys]` of `mods\noclip_fpv_drone.toml`). They are Ctrl chords so
//! they don't clash with VIper's trainer, which uses F4-F12:
//!
//! | Action                 | Default          | What it does                                    |
//! |------------------------|------------------|-------------------------------------------------|
//! | `toggle_drone`         | Ctrl+F6          | Arm / disarm (camera on / back to play)         |
//! | `game_drone_camera`    | Ctrl+Shift+U     | Game drone: game cameras <-> the mod FPV camera |
//! | `pause`                | Ctrl+F7          | Freeze the drone (the camera stays)             |
//! | `menu`                 | Ctrl+F8          | Settings menu                                   |
//! | `save_position`        | Ctrl+Shift+J     | Remember position, attitude and speed           |
//! | `teleport_to_position` | Ctrl+Shift+K     | Go back there                                   |
//! | `toggle_playback`      | Ctrl+F11         | Dual OP: start / stop the gimbal playback       |
//! | `fpv_replay`           | Shift+F11        | Dual OP: replay the flight from the FPV camera  |
//! | `clear_flight`         | Ctrl+Shift+F11   | Dual OP: forget the recorded flight             |
//! | `toggle_gimbal_record` | Ctrl+F12         | Dual OP: record the gimbal moves                |
//! | `gimbal_mode`          | Ctrl+Shift+F6    | Ronin mode: Lock / Pan / Pan-Tilt / FPV         |
//! | `gimbal_recenter`      | Ctrl+Shift+F7    | Bring the gimbal back in front of the drone     |
//! | `save_flight`          | Ctrl+Shift+L     | Save the recorded flight to a file              |
//! | `inspire_mode_t/n/s`   | Ctrl+1 / 2 / 3   | Inspire flight mode Tripod / Normal / Sport     |
//! | `toggle_inspire`       | Ctrl+4           | Inspire mode on / off                           |
//! | `toggle_collision`, `toggle_air_drag`, `arm`, `disarm` | (none) | bind them in `[keys]`   |
//!
//! Sticks are the game's own control actions (controller or keyboard/mouse, whatever the
//! bindings): Mode 2 = left stick throttle/yaw, right stick pitch/roll.

#![cfg_attr(not(test), no_std)]

extern crate alloc;

mod debug;
mod fmath;
mod flight;
mod focus;
mod fpvlib;
mod gamedrone;
mod gimbal;
mod guard;
mod menu;
mod natives;
mod osd;
mod fpvflag;
mod framehook;
mod freezewatch;
mod output;
mod rawpad;
mod settings;
mod sound;
mod sim;

use alloc::format;
use alloc::rc::Rc;
use alloc::string::String;
use alloc::vec::Vec;
use core::cell::RefCell;

use noclip::controls::{self, Control};
use noclip::query::Hits;
use noclip::{CameraView, Chord, Entity, Error, Flow, Game, Key, Mod, Result, ScriptHandle, Task, TaskId, Vec3};

use fmath::*;
use flight::{Flight, Frame, GimbalSample};
use gimbal::Gimbal;
use output::Output;
use settings::Config;
use sim::{Axes, Drone, Sticks};

noclip::register!(register);

/// What the recorded flight is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Playback {
    /// Free flight (recorded when Dual OP is on and the take isn't finished).
    Off,
    /// The recorded flight replays and the sticks fly the gimbal.
    DualOp,
    /// The recorded flight replays from the FPV camera (to capture the footage).
    FpvReplay,
}

pub(crate) struct State {
    pub cfg: Config,
    pub drone: Option<Drone>,
    pub out: Output,
    pub paused: bool,
    pub no_collision: bool,
    pub no_drag: bool,
    pub saved: Option<Drone>,
    pub flight: Flight,
    /// The live flight is being recorded (until playback starts or the flight is cleared).
    pub recording: bool,
    pub rec_time: f32,
    pub playback: Playback,
    pub play_t: f32,
    pub gimbal: Gimbal,
    pub gimbal_recording: bool,
    /// Where the character stood when the drone was armed (position, heading).
    pub hold: Option<(Vec3, f32)>,
    /// The stand-still task that keeps the character from walking with the sticks.
    pub hold_task: Option<Task>,
    pub hold_check: u64,
    /// Where and when the streaming focus was last moved.
    pub focus_at: Option<(Vec3, u64)>,
    /// How many times the game took the screen back (for the log).
    pub retakes: u32,
    /// Where the sticks came from on the last update (for the log): Some(slot) = direct XInput.
    pub input_src: Option<Option<u32>>,
    pub blocked_seen: u32,
    pub armed_at: u64,
    pub task_given_at: u64,
    pub last_us: Option<u64>,
    pub tick: Option<TaskId>,
    pub last_pos: Option<Vec3>,
    pub osd_next: u64,
    pub errors: u32,
    /// The game's own drone (drone races) that the mod is flying, if any.
    pub game_drone: Option<ScriptHandle>,
    /// The player disarmed while in the game's drone: don't take it again until they leave it.
    pub game_drone_declined: bool,
    /// Take over the game's drone automatically when the player sits in it.
    pub game_drone_auto: bool,
    /// In the game's drone, show the mod's own FPV camera instead of the game's cameras (third
    /// person, and its own FPV view on Y with its OSD). Off: the game's cameras stay.
    pub game_drone_own_camera: bool,
    /// The game's camera rig object for its drone, and the view it shows.
    pub rig: Option<ScriptHandle>,
    pub rig_view: gamedrone::RigView,
    /// The chase view's smoothed state: (camera forward, camera up, pivot position).
    pub chase: Option<(Vec3, Vec3, Vec3)>,
    /// Where the mod put the rig last (to tell the script's own moves from ours).
    pub rig_last: Option<Vec3>,
    pub rig_logged: u32,
    /// Write the full attitude on the game's drone (pitch and roll too). Off: heading only.
    pub full_attitude: bool,
    /// Y was held on the last update (for its press edge), and the timecycle index last seen.
    pub y_held: bool,
    pub tc_seen: Option<Option<u32>>,
    /// Last logged value of the game's first-person flag.
    pub fp_flag: Option<bool>,
    /// The race holds the game's drone frozen (countdown): the mod leaves it alone.
    pub waiting: bool,
    /// Race start: when the arm pulse (AUX1 off, then on, injected) started, while it runs.
    pub arm_pulse: Option<u64>,
    /// Where the game's drone was right after the mod last moved it (a change means the game moved it).
    pub driven_at: Option<Vec3>,
    /// After a race restart: the drone is held where the game put it until the countdown, or this time.
    pub restart_hold_until: Option<u64>,
    /// libfpv's camera uptilt (rad), read from its frame.
    pub fpv_uptilt: Option<f32>,
    /// libfpv, once loaded (it stays loaded for the session).
    pub fpv: Option<fpvlib::Lib>,
    /// Why libfpv couldn't start (then the internal physics fly).
    pub fpv_failed: Option<String>,
    /// libfpv flew the drone on the last update (off: the next libfpv update puts its drone where
    /// ours is first).
    pub fpv_on: bool,
    /// What libfpv drew on the last update.
    pub fpv_pose: Option<fpvlib::Pose>,
    pub fpv_pilot_next: u64,
    /// The Betaflight OSD movie.
    pub osd: osd::Osd,
    /// The game's movies on screen last seen (in the game's drone), and when they were read.
    pub movies_seen: Option<Vec<(String, usize)>>,
    pub movies_next: u64,
    /// The game's movies the mod took off the screen (put back when the drone is disarmed).
    pub hidden_movies: Vec<noclip::GameMovie>,
    /// The game's race OSD (drone_overlay) while the mod hides it (OSD set to clean / betaflight).
    pub hidden_osd: Vec<noclip::GameMovie>,
    /// Updates counted since `rate_since` (for the log).
    pub updates: u32,
    pub rate_since: u64,
}

pub(crate) type Shared = Rc<RefCell<State>>;

impl State {
    fn new() -> Self {
        Self {
            cfg: Config::default(),
            drone: None,
            out: Output::new(),
            paused: false,
            no_collision: false,
            no_drag: false,
            saved: None,
            flight: Flight::default(),
            recording: true,
            rec_time: 0.0,
            playback: Playback::Off,
            play_t: 0.0,
            gimbal: Gimbal::default(),
            gimbal_recording: false,
            hold: None,
            hold_task: None,
            hold_check: 0,
            focus_at: None,
            retakes: 0,
            input_src: None,
            blocked_seen: 0,
            armed_at: 0,
            task_given_at: 0,
            last_us: None,
            tick: None,
            last_pos: None,
            osd_next: 0,
            errors: 0,
            game_drone: None,
            game_drone_declined: false,
            game_drone_auto: true,
            game_drone_own_camera: false,
            rig: None,
            rig_view: gamedrone::RigView::Chase,
            chase: None,
            rig_last: None,
            rig_logged: 0,
            full_attitude: false,
            y_held: false,
            fp_flag: None,
            waiting: false,
            arm_pulse: None,
            driven_at: None,
            restart_hold_until: None,
            fpv_uptilt: None,
            tc_seen: None,
            fpv: None,
            fpv_failed: None,
            fpv_on: false,
            fpv_pose: None,
            fpv_pilot_next: 0,
            osd: osd::Osd::default(),
            movies_seen: None,
            movies_next: 0,
            hidden_movies: Vec::new(),
            hidden_osd: Vec::new(),
            updates: 0,
            rate_since: 0,
        }
    }

    pub fn armed(&self) -> bool {
        self.drone.is_some()
    }

    pub fn clear_flight(&mut self) {
        self.flight.clear();
        self.playback = Playback::Off;
        self.gimbal_recording = false;
        self.recording = true;
        self.rec_time = 0.0;
        self.play_t = 0.0;
        self.gimbal.drift = 0.0;
    }

    pub fn start_playback(&mut self, mode: Playback) -> bool {
        if self.flight.is_empty() || !self.cfg.dual_op {
            return false;
        }
        self.playback = mode;
        self.play_t = 0.0;
        self.recording = false;
        self.gimbal_recording = false;
        self.gimbal.reset();
        true
    }

    pub fn stop_playback(&mut self) {
        self.playback = Playback::Off;
        self.gimbal_recording = false;
    }

    pub fn toggle_gimbal_recording(&mut self) -> bool {
        if self.gimbal_recording {
            self.gimbal_recording = false;
        } else if self.cfg.dual_op && self.playback == Playback::DualOp && !self.flight.is_empty() {
            self.gimbal_recording = true;
        }
        self.gimbal_recording
    }

    pub fn set_inspire_mode(&mut self, m: u8) {
        self.cfg.inspire_flight_mode = m.min(2);
    }

    /// Whether libfpv should fly the drone (the Inspire mode is the internal physics' own).
    pub fn libfpv_wanted(&self) -> bool {
        self.cfg.physics_engine == 1 && !self.cfg.inspire_mode
    }

    /// Loads libfpv if needed. `false` (and the reason logged once) if it can't run.
    pub fn libfpv_ready(&mut self) -> bool {
        if self.fpv.is_some() {
            return true;
        }
        if self.fpv_failed.is_some() {
            return false;
        }
        focus::remember();
        match fpvlib::Lib::start() {
            Ok(l) => {
                self.fpv = Some(l);
                true
            }
            Err(e) => {
                noclip::log!("noclip fpv drone: libfpv unavailable, the internal physics fly: {}", e);
                self.fpv_failed = Some(e);
                false
            }
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Registration

fn register(m: &mut Mod) {
    m.author("NoclipFPV")
        .description("Noclip FPV Drone: FPV physics for the game's drone, acro physics, Inspire mode, Dual OP gimbal");
    let st: Shared = Rc::new(RefCell::new(State::new()));

    let s = st.clone();
    m.on_start(move |g| {
        load_settings(g, &mut s.borrow_mut());
        {
            let set = g.settings();
            debug::load(|k| set.get(k));
        }
        if debug::on(&debug::CAMERA_GUARD) {
            match guard::install() {
                Ok(true) => noclip::log!("noclip fpv drone: camera guard installed (the game can't take the screen back while the drone is armed)"),
                Ok(false) => {}
                Err(e) => noclip::log!("noclip fpv drone: camera guard not installed: {}", e),
            }
        } else {
            noclip::log!("noclip fpv drone: debug: camera guard NOT installed");
        }
        if debug::on(&debug::WAIT_COUNTDOWN) {
            freezewatch::install();
        }
        framehook::install();
        if debug::on(&debug::AUTO_ARM) {
            let w = s.clone();
            g.every(250, move |g| {
                focus::check();
                watch_game_drone(g, &w);
                Ok(Flow::Continue)
            });
        } else {
            noclip::log!("noclip fpv drone: debug: the game's drone is never taken over automatically (Ctrl+F6 still arms)");
        }
        Ok(())
    });
    let s = st.clone();
    m.on_unload(move |g| {
        let mut st = s.borrow_mut();
        if let Some(t) = st.tick.take() {
            g.cancel(t);
        }
        guard::protect(false);
        fpvflag::uninstall();
        framehook::uninstall();
        freezewatch::uninstall();
        st.out.stop_now(g);
        let _ = g.set_streaming_focus(None, 0);
        Ok(())
    });

    let ctrl = |k: Key| Chord::new(k).ctrl();
    let ctrl_shift = |k: Key| Chord::new(k).ctrl().shift();

    let s = st.clone();
    m.action("toggle_drone", ctrl(Key::F6), move |g| toggle(g, &s));
    let s = st.clone();
    m.action("game_drone_camera", ctrl_shift(Key::U), move |g| {
        let on = {
            let mut st = s.borrow_mut();
            st.game_drone_own_camera = !st.game_drone_own_camera;
            st.game_drone_own_camera
        };
        g.notify(if on { "Game drone: FPV camera only" } else { "Game drone: chase / FPV with Y" })
    });
    let s = st.clone();
    m.unbound_action("arm", move |g| if s.borrow().armed() { Ok(()) } else { toggle(g, &s) });
    let s = st.clone();
    m.unbound_action("disarm", move |g| if s.borrow().armed() { toggle(g, &s) } else { Ok(()) });

    let s = st.clone();
    m.action("pause", ctrl(Key::F7), move |g| {
        let mut st = s.borrow_mut();
        st.paused = !st.paused;
        g.notify(if st.paused { "Drone paused" } else { "Drone resumed" })
    });

    m.menu(ctrl(Key::F8), menu::DroneMenu::new(st.clone()));

    let s = st.clone();
    m.action("repair_drone", ctrl_shift(Key::R), move |g| {
        let mut st = s.borrow_mut();
        match st.fpv.as_mut().filter(|l| l.has_drone()) {
            Some(l) => {
                l.repair();
                g.notify("Drone repaired (new props, battery, motors)")
            }
            None => g.notify("Repair: only with the libfpv physics, drone armed"),
        }
    });

    let s = st.clone();
    m.action("save_position", ctrl_shift(Key::J), move |g| {
        let mut st = s.borrow_mut();
        let Some(d) = st.drone.clone() else { return g.notify("Drone not armed") };
        st.saved = Some(d);
        g.notify("Drone position saved")
    });
    let s = st.clone();
    m.action("teleport_to_position", ctrl_shift(Key::K), move |g| {
        let mut st = s.borrow_mut();
        let (Some(saved), true) = (st.saved.clone(), st.armed()) else { return g.notify("Nothing saved, or drone not armed") };
        let mut d = saved;
        d.last_pos = None;
        st.drone = Some(d);
        // libfpv: its drone goes there on the next update
        st.fpv_on = false;
        Ok(())
    });

    let s = st.clone();
    m.action("toggle_playback", ctrl(Key::F11), move |g| {
        let mut st = s.borrow_mut();
        if st.playback != Playback::Off {
            st.stop_playback();
            return g.notify("Playback stopped");
        }
        if !st.cfg.dual_op {
            return g.notify("Turn Dual OP on first (menu)");
        }
        if st.start_playback(Playback::DualOp) {
            g.notify("Dual OP playback: the sticks fly the gimbal")
        } else {
            g.notify("No recorded flight")
        }
    });
    let s = st.clone();
    m.action("fpv_replay", Chord::new(Key::F11).shift(), move |g| {
        let mut st = s.borrow_mut();
        if st.playback == Playback::FpvReplay {
            st.stop_playback();
            return g.notify("FPV replay stopped");
        }
        if st.start_playback(Playback::FpvReplay) {
            g.notify("FPV replay")
        } else {
            g.notify("No recorded flight (Dual OP records it)")
        }
    });
    let s = st.clone();
    m.action("clear_flight", ctrl_shift(Key::F11), move |g| {
        s.borrow_mut().clear_flight();
        g.notify("Recorded flight cleared: recording again")
    });
    let s = st.clone();
    m.action("toggle_gimbal_record", ctrl(Key::F12), move |g| {
        let on = s.borrow_mut().toggle_gimbal_recording();
        g.notify(if on { "Recording gimbal moves" } else { "Gimbal recording off (Dual OP playback needed)" })
    });
    let s = st.clone();
    m.action("gimbal_mode", ctrl_shift(Key::F6), move |g| {
        let mut st = s.borrow_mut();
        st.cfg.gimbal_mode = (st.cfg.gimbal_mode + 1) % 4;
        g.notify(&format!("Ronin mode: {}", settings::GIMBAL_MODE_NAMES[st.cfg.gimbal_mode as usize]))
    });
    let s = st.clone();
    m.action("gimbal_recenter", ctrl_shift(Key::F7), move |_| {
        let mut st = s.borrow_mut();
        if st.playback == Playback::DualOp {
            st.gimbal.recenter();
        }
        Ok(())
    });
    let s = st.clone();
    m.action("save_flight", ctrl_shift(Key::L), move |g| save_flight(g, &mut s.borrow_mut()));

    for (name, key, mode) in [("inspire_mode_t", Key::D1, 0u8), ("inspire_mode_n", Key::D2, 1), ("inspire_mode_s", Key::D3, 2)] {
        let s = st.clone();
        m.action(name, ctrl(key), move |g| {
            s.borrow_mut().set_inspire_mode(mode);
            g.notify(&format!("Inspire flight mode: {}", settings::INSPIRE_MODE_NAMES[mode as usize]))
        });
    }
    let s = st.clone();
    m.action("toggle_inspire", ctrl(Key::D4), move |g| {
        let mut st = s.borrow_mut();
        st.cfg.inspire_mode = !st.cfg.inspire_mode;
        let m = settings::INSPIRE_MODE_NAMES[st.cfg.im()];
        g.notify(&if st.cfg.inspire_mode { format!("Inspire mode on ({})", m) } else { String::from("Inspire mode off: FPV acro") })
    });
    let s = st.clone();
    m.unbound_action("toggle_collision", move |g| {
        let mut st = s.borrow_mut();
        st.no_collision = !st.no_collision;
        g.notify(if st.no_collision { "Collisions off" } else { "Collisions on" })
    });
    let s = st;
    m.unbound_action("toggle_air_drag", move |g| {
        let mut st = s.borrow_mut();
        st.no_drag = !st.no_drag;
        g.notify(if st.no_drag { "Air drag and friction off" } else { "Air drag and friction on" })
    });
}

// ---------------------------------------------------------------------------------------------
// Settings and flight files

pub(crate) fn load_settings(g: &Game<'_>, st: &mut State) {
    let s = g.settings();
    let (cfg, bad) = settings::load(|k| s.get(k));
    if bad > 0 {
        noclip::log!("noclip fpv drone: {} setting(s) could not be read; defaults kept for them", bad);
    }
    st.cfg = cfg;
}

pub(crate) fn save_settings(g: &Game<'_>, st: &State) -> Result<()> {
    let s = g.settings();
    for (k, v) in settings::save(&st.cfg) {
        s.set(k, v)?;
    }
    s.save()
}

/// Saves the Input settings (axis inversions, throttle mode, dead zone...) for the next sessions.
pub(crate) fn save_input_settings(g: &Game<'_>, st: &State) -> Result<()> {
    let s = g.settings();
    for (k, v) in settings::input_values(&st.cfg) {
        s.set(k, v)?;
    }
    s.save()
}

pub(crate) fn forget_settings(g: &Game<'_>, st: &mut State) -> Result<()> {
    let s = g.settings();
    for p in settings::PARAMS {
        let _ = s.remove(p.key)?;
    }
    s.save()?;
    load_settings(g, st);
    Ok(())
}

pub(crate) const FLIGHTS_DIR: &str = "flights";

/// The saved flights, by name (file name without `.txt`), sorted.
pub(crate) fn flight_files(g: &Game<'_>) -> alloc::vec::Vec<String> {
    let mut v: alloc::vec::Vec<String> = g
        .mod_files(FLIGHTS_DIR)
        .unwrap_or_default()
        .into_iter()
        .filter(|e| !e.is_dir && e.name.ends_with(".txt"))
        .map(|e| String::from(&e.name[..e.name.len() - 4]))
        .collect();
    v.sort();
    v
}

pub(crate) fn save_flight(g: &Game<'_>, st: &mut State) -> Result<()> {
    if st.flight.is_empty() {
        return g.notify("No recorded flight to save");
    }
    let used = flight_files(g);
    let mut n = 1;
    let name = loop {
        let candidate = format!("flight_{:03}", n);
        if !used.iter().any(|u| *u == candidate) {
            break candidate;
        }
        n += 1;
    };
    g.write_mod_file(&format!("{}/{}.txt", FLIGHTS_DIR, name), st.flight.to_text().as_bytes())?;
    g.notify(&format!("Flight saved: {} ({:.1} s)", name, st.flight.duration()))
}

pub(crate) fn load_flight(g: &Game<'_>, st: &mut State, name: &str) -> Result<()> {
    let text = g.read_mod_text(&format!("{}/{}.txt", FLIGHTS_DIR, name))?;
    let Some(fl) = Flight::from_text(&text) else {
        return g.notify(&format!("Could not read flight {}", name));
    };
    st.flight = fl;
    st.playback = Playback::Off;
    st.gimbal_recording = false;
    st.recording = false;
    st.play_t = 0.0;
    st.rec_time = st.flight.duration();
    g.notify(&format!("Flight {} loaded ({:.1} s)", name, st.flight.duration()))
}

// ---------------------------------------------------------------------------------------------
// Arm / disarm

pub(crate) fn toggle(g: &Game<'_>, shared: &Shared) -> Result<()> {
    let mut st = shared.borrow_mut();
    if st.armed() {
        if st.game_drone.is_some() {
            st.game_drone_declined = true;
        }
        disarm(g, &mut st);
        return g.notify("Drone disarmed");
    }
    let in_game_drone = gamedrone::current(g).is_some();
    if g.cameras_rendering() && !st.out.is_on() && !in_game_drone {
        return Err(Error::Refused("another mod's camera is on screen"));
    }
    let player = g.player()?;
    let view = g.gameplay_camera();
    let (cf, cu) = basis_of(view.rotation);
    // the body is the camera minus its uptilt
    let right = right_of(cf, cu);
    let tilt = rad(st.cfg.camera_angle);
    let fwd = rotate(cf, right, -tilt);
    let up = rotate(cu, right, -tilt);
    let base_vel = match player.vehicle() {
        Ok(Some(v)) => v.velocity().unwrap_or(Vec3::ZERO),
        _ => Vec3::ZERO,
    };
    let vel = base_vel + UP * st.cfg.launch_speed;
    st.drone = Some(Drone::new(view.position, fwd, up, vel));
    st.game_drone = None;
    if let Some(v) = gamedrone::current(g) {
        // in the game's drone: start from the drone itself, and fly it
        let (vf, vu) = gamedrone::attitude(&v).unwrap_or((fwd, up));
        let p = v.position()?;
        let vv = v.velocity().unwrap_or(Vec3::ZERO);
        st.drone = Some(Drone::new(p, vf, vu, vv));
        st.game_drone = v.handle().ok();
        st.rig_view = gamedrone::RigView::Chase;
        st.y_held = rawpad::any_button(rawpad::BUTTON_Y);
        if debug::on(&debug::FPV_HOOK) && fpvflag::install() {
            fpvflag::set_active(true, false);
        }
        noclip::log!("noclip fpv drone: flying the game's drone (DZY 200) at ({:.1}, {:.1}, {:.1})", p.x, p.y, p.z);
    }
    st.fpv_on = false;
    st.fpv_pose = None;
    if st.libfpv_wanted() && st.libfpv_ready() {
        let pilot = player.position().unwrap_or(view.position);
        let (ignore, spawn, sf, su, near) = match (st.game_drone, st.drone.as_ref()) {
            (Some(h), Some(d)) => (g.entity_from_handle(h).ok(), d.pos, d.fwd, d.up, Some(d.pos)),
            _ => {
                // free flight: the quad rests on the ground under the camera, facing where it looks
                let flat = Vec3::new(cf.x, cf.y, 0.0);
                let flat = if flat.length() > 1e-3 { norm(flat) } else { forward_of_heading(player.heading().unwrap_or(0.0)) };
                let ground = g
                    .raycast(view.position + UP * 1.0, view.position - UP * 300.0, Hits::MAP | Hits::VEHICLES | Hits::OBJECTS, Some(&player.entity()))
                    .ok()
                    .flatten()
                    .map(|h| h.position);
                (Some(player.entity()), ground.unwrap_or(view.position), flat, UP, None)
            }
        };
        let mut world = GameWorld { g, ignore, near };
        let r = st.fpv.as_mut().map(|l| l.create(&mut world, spawn, sf, su, pilot));
        match r {
            Some(Ok(())) => {
                st.drone = Some(Drone::new(spawn, sf, su, Vec3::ZERO));
                st.fpv_on = true;
                noclip::log!("noclip fpv drone: libfpv drone at ({:.1}, {:.1}, {:.1}); arm it with the radio / pad arm switch", spawn.x, spawn.y, spawn.z);
            }
            Some(Err(e)) => {
                noclip::log!("noclip fpv drone: {}; the internal physics fly", e);
                st.fpv_failed = Some(e);
            }
            None => {}
        }
    }
    st.hold = match (player.position(), player.heading()) {
        (Ok(p), Ok(h)) => Some((p, h)),
        _ => None,
    };
    st.hold_task = if st.cfg.hold_player && matches!(player.vehicle(), Ok(None)) { player.stand_still(None).ok() } else { None };
    st.hold_check = 0;
    st.input_src = None;
    st.armed_at = g.now_ms();
    st.task_given_at = st.armed_at;
    st.focus_at = None;
    st.waiting = false;
    st.paused = false;
    st.last_us = None;
    st.last_pos = None;
    st.chase = None;
    st.gimbal.drift = 0.0;
    if st.cfg.dual_op && st.flight.is_empty() {
        st.recording = true;
        st.rec_time = 0.0;
    }
    if let Err(e) = st.out.start(g, view) {
        st.drone = None;
        st.out.stop_now(g);
        return Err(e);
    }
    guard::protect(true);
    let s = shared.clone();
    st.tick = Some(g.every(1, move |g| {
        let mut st = s.borrow_mut();
        if !st.armed() {
            return Ok(Flow::Stop);
        }
        if let Err(e) = tick(g, &mut st) {
            st.errors += 1;
            if st.errors <= 5 {
                noclip::log!("noclip fpv drone: update failed: {}", e);
            }
            if e == Error::EntityGone || e == Error::NotInGame {
                disarm(g, &mut st);
                return Ok(Flow::Stop);
            }
        }
        Ok(Flow::Continue)
    }));
    drop(st);
    g.notify("Drone armed (Ctrl+F6 to disarm, Ctrl+F8 for the menu)")
}

fn disarm(g: &Game<'_>, st: &mut State) {
    noclip::log!("noclip fpv drone: drone mode off, back to the character");
    sound::stop();
    fpvflag::set_active(false, false);
    framehook::set_active(false);
    // lift the guard first: the mod gives the screen back itself
    guard::protect(false);
    if let Some(t) = st.tick.take() {
        g.cancel(t);
    }
    st.out.stop(g);
    let _ = g.set_streaming_focus(None, 0);
    if st.cfg.osd || st.fpv_on {
        let _ = g.clear_help_text();
    }
    if let Some(l) = st.fpv.as_mut() {
        l.delete();
    }
    st.osd.hide(g);
    st.movies_seen = None;
    show_hud(g, st);
    show_game_osd(g, st);
    stop_arm_pulse(st);
    st.driven_at = None;
    st.restart_hold_until = None;
    st.fpv_on = false;
    st.fpv_pose = None;
    if let Some(t) = st.hold_task.take() {
        t.cancel(g);
        let status = t.status(g);
        noclip::log!("noclip fpv drone: stand-still task cancelled (status now {:?})", status);
        // and every task the character still has, at once (the character couldn't walk after a
        // flight under larp)
        if let Ok(p) = g.player() {
            if matches!(p.vehicle(), Ok(None)) {
                match p.clear_tasks() {
                    Ok(()) => noclip::log!("noclip fpv drone: the character's tasks cleared"),
                    Err(e) => noclip::log!("noclip fpv drone: could not clear the character's tasks: {}", e),
                }
            }
        }
    }
    if let (Some(h), Some(d)) = (st.game_drone, st.drone.as_ref()) {
        if let Ok(v) = g.entity_from_handle(h) {
            gamedrone::release(&v, d.vel);
        }
    }
    st.drone = None;
    st.game_drone = None;
    st.rig = None;
    st.rig_last = None;
    st.hold = None;
    st.focus_at = None;
    st.gimbal_recording = false;
}

// ---------------------------------------------------------------------------------------------
// The update

/// The game's line probe, as the simulation's world.
struct GameWorld<'a, 'g> {
    g: &'a Game<'g>,
    ignore: Option<Entity<'a>>,
    /// Objects closer than 1.5 m to this point are parts of the drone itself (props, frame): not hit.
    near: Option<Vec3>,
}

impl sim::World for GameWorld<'_, '_> {
    fn sweep(&mut self, from: Vec3, to: Vec3) -> Option<(Vec3, Vec3)> {
        if from.distance(to) < 1e-4 {
            return None;
        }
        let hit = self.g.raycast(from, to, Hits::MAP | Hits::VEHICLES | Hits::OBJECTS, self.ignore.as_ref()).ok()??;
        if let (Some(c), Some(e)) = (self.near, hit.entity.as_ref()) {
            if e.kind() == noclip::EntityKind::Object && e.position().is_ok_and(|p| p.distance(c) < 1.5) {
                return None;
            }
        }
        Some((hit.position, hit.normal))
    }
}

const BLOCKED: [Control; 10] = [
    controls::JUMP,
    controls::ATTACK,
    controls::AIM,
    controls::SPRINT,
    controls::DUCK,
    controls::COVER,
    controls::ENTER,
    controls::PHONE,
    controls::RELOAD,
    controls::CONTEXT,
];

fn read_axes(g: &Game<'_>) -> Axes {
    let v = |c: Control| {
        let x = controls::value(g, c);
        if x.is_finite() {
            x.clamp(-1.0, 1.0)
        } else {
            0.0
        }
    };
    Axes {
        left_x: v(controls::MOVE_LR),
        left_y: -v(controls::MOVE_UD),
        right_x: v(controls::LOOK_LR),
        right_y: -v(controls::LOOK_UD),
    }
}

fn tick(g: &Game<'_>, st: &mut State) -> Result<()> {
    let now = g.now_ms();
    focus::check();
    framehook::set_active(st.cfg.frame_sync);
    // once per frame is enough: the cheat-input calls in between would move the drone mid-frame
    if framehook::recent(200) && !framehook::in_step() {
        return Ok(());
    }
    // microseconds: with one update per frame, whole milliseconds would make dt jitter
    let now_us = noclip::__private::rt::sys::now_us();
    let dt = match st.last_us {
        Some(l) => (now_us.saturating_sub(l) as f32 / 1_000_000.0).min(0.25),
        None => 0.0,
    };
    st.last_us = Some(now_us);
    let sim_dt = dt * st.cfg.time_scale;

    // the sticks: straight from Windows when possible (no game dead zone), else the game's controls
    let raw = if st.cfg.raw_input {
        let slot = if st.cfg.controller_slot == 0 { None } else { Some(u32::from(st.cfg.controller_slot) - 1) };
        rawpad::read(slot)
    } else {
        None
    };
    let src = raw.map(|(_, s)| s);
    if st.input_src != Some(src) {
        match src {
            Some(s) => noclip::log!("noclip fpv drone: sticks read directly from XInput controller {} (no game dead zone)", s + 1),
            None if st.cfg.raw_input && !rawpad::available() => noclip::log!("noclip fpv drone: XInput not found in the process; sticks read from the game's controls"),
            None if st.cfg.raw_input => noclip::log!("noclip fpv drone: no XInput controller answers; sticks read from the game's controls"),
            None => noclip::log!("noclip fpv drone: sticks read from the game's controls"),
        }
        st.input_src = Some(src);
    }
    let axes = match raw {
        Some((a, _)) => a,
        None => read_axes(g),
    };
    let sticks = sim::sticks(&st.cfg, axes);
    // the buttons the character would act on while the sticks fly the drone
    // (in the game's drone the buttons stay the game's: Y switches its cameras)
    if st.game_drone.is_none() {
        for c in BLOCKED {
            controls::disable(g, c);
        }
    }

    let player = g.player().ok();
    let game_drone = match st.game_drone {
        Some(h) => Some(g.entity_from_handle(h).map_err(|_| Error::EntityGone)?),
        None => None,
    };
    // the race holds its drone frozen until GO: don't move it before (that made the race drop
    // its gates); keep our drone on the game's until then
    let race_waiting = match (game_drone.as_ref(), debug::on(&debug::WAIT_COUNTDOWN)) {
        (Some(v), true) => v.handle().is_ok_and(|h| freezewatch::game_holds(h)),
        _ => false,
    };
    // after a race restart the game puts its drone back on the start line a few seconds before it
    // freezes it for the countdown: held there meanwhile, as during the countdown
    if race_waiting || game_drone.is_none() || st.restart_hold_until.is_some_and(|t| now >= t) {
        st.restart_hold_until = None;
    }
    let waiting = race_waiting || st.restart_hold_until.is_some();
    if waiting != st.waiting {
        let (lh, lv) = freezewatch::last();
        noclip::log!(
            "noclip fpv drone: {} (game freeze calls {}, last on {:#x} = {}, drone {:#x})",
            if waiting { "the race holds the drone frozen (countdown): waiting for GO" } else { "the race let the drone go: flying" },
            freezewatch::CALLS.load(core::sync::atomic::Ordering::Relaxed),
            lh,
            lv,
            game_drone.as_ref().and_then(|v| v.handle().ok()).map_or(0, |h| h.0[0])
        );
        st.waiting = waiting;
        st.last_pos = None;
        if waiting && st.libfpv_wanted() {
            st.arm_pulse = Some(now + RACE_ARM_DELAY);
        } else {
            stop_arm_pulse(st);
        }
    }
    // the race moved its drone (restart, checkpoint reset): the mod's drone goes there too. The
    // mod keeps the game's drone frozen at its own pose, so any jump is the game's.
    if waiting {
        st.driven_at = None;
    } else if let Some(prev) = st.driven_at.take() {
        if let (Some(v), Some(d)) = (game_drone.as_ref(), st.drone.as_ref()) {
            if let Ok(p) = v.position() {
                if p.is_finite() && p.distance(prev) > RACE_TELEPORT {
                    noclip::log!(
                        "noclip fpv drone: the game moved its drone {:.1} m, to ({:.1}, {:.1}, {:.1}) (race restart?): the drone follows",
                        p.distance(prev),
                        p.x,
                        p.y,
                        p.z
                    );
                    let (f0, u0) = (d.fwd, d.up);
                    let (vf, vu) = gamedrone::attitude(v).unwrap_or((f0, u0));
                    let (vf, vu) = if vf == vu { (f0, u0) } else { (vf, vu) };
                    st.drone = Some(Drone::new(p, vf, vu, Vec3::ZERO));
                    st.fpv_on = false; // libfpv's drone is reset there on its next update
                    st.restart_hold_until = Some(now + RESTART_HOLD);
                    st.last_pos = None;
                }
            }
        }
    }
    // during the countdown libfpv runs, holding the drone on the start line, so it can arm
    let hold_lib = waiting && st.libfpv_wanted() && st.libfpv_ready();
    if let Some(l) = st.fpv.as_mut() {
        l.set_paused(st.paused);
    }
    if waiting {
        // libfpv's drone goes where the game's is at GO
        if !hold_lib {
            st.fpv_on = false;
        }
        // once armed, nose down by the FPV camera's uptilt (the camera looks level at GO); level
        // before, as Betaflight won't arm tilted past small_angle
        let armed = hold_lib && st.fpv_pose.as_ref().is_some_and(|p| p.armed());
        let tilt = if armed { st.fpv_uptilt.unwrap_or(0.0) } else { 0.0 };
        if let Some(v) = game_drone.as_ref() {
            if let Ok(p) = v.position() {
                let (vf, vu) = gamedrone::attitude(v).unwrap_or((UP, UP));
                if let Some(d) = st.drone.as_ref() {
                    let (f0, u0) = (d.fwd, d.up);
                    let (vf, vu) = if vf == vu { (f0, u0) } else { (vf, vu) };
                    // level heading of the game's drone, then the tilt
                    let flat = Vec3::new(vf.x, vf.y, 0.0);
                    let (vf, vu) = if hold_lib && flat.length() > 1e-3 { (norm(flat), UP) } else { (vf, vu) };
                    let right = right_of(vf, vu);
                    st.drone = Some(Drone::new(p, rotate(vf, right, -tilt), rotate(vu, right, -tilt), Vec3::ZERO));
                }
            }
        }
        if hold_lib {
            arm_pulse_step(st, now);
        }
    }
    if game_drone.is_some() && !waiting && debug::on(&debug::FLY_CONTROLS) {
        gamedrone::disable_controls(g);
    }
    let ignore = match game_drone {
        Some(v) => Some(v),
        None => player.as_ref().map(|p| p.entity()),
    };

    if !st.paused && (!waiting || hold_lib) && dt > 0.0 {
        let replaying = st.cfg.dual_op && st.playback != Playback::Off && !st.flight.is_empty();
        if !replaying && st.playback != Playback::Off {
            st.playback = Playback::Off;
            st.gimbal_recording = false;
        }
        if replaying {
            st.fpv_on = false;
            replay_step(st, sim_dt, &sticks);
        } else {
            let near = st.drone.as_ref().map(|d| d.pos).filter(|_| game_drone.is_some());
            let mut world = GameWorld { g, ignore, near };
            let mut flown = false;
            if st.libfpv_wanted() && st.libfpv_ready() {
                match fpv_step(st, &mut world, dt, waiting) {
                    Ok(()) => flown = true,
                    Err(e) => {
                        noclip::log!("noclip fpv drone: {}; the internal physics fly", e);
                        if let Some(l) = st.fpv.as_mut() {
                            l.delete();
                        }
                        st.fpv_failed = Some(e);
                        st.fpv_on = false;
                    }
                }
            } else if st.fpv_on {
                // switched to the internal physics in flight: they go on from libfpv's pose
                st.fpv_on = false;
                st.fpv_pose = None;
                if let Some(l) = st.fpv.as_mut() {
                    l.set_paused(true);
                }
            }
            if !flown {
                let State { cfg, drone, no_drag, no_collision, .. } = &mut *st;
                if let Some(d) = drone.as_mut() {
                    d.step(cfg, &sticks, sim_dt, &mut world, *no_drag, *no_collision);
                }
            }
            if !waiting {
                record_step(st, sim_dt);
            }
        }
        // libfpv: where the pilot stands (line of sight, video range)
        if let (Some(l), Some(p)) = (st.fpv.as_mut(), player.as_ref()) {
            if st.fpv_on && now >= st.fpv_pilot_next {
                st.fpv_pilot_next = now + 1_000;
                if let Ok(at) = p.position() {
                    l.set_pilot(at);
                }
            }
        }
    }

    if let (Some(v), Some(d)) = (game_drone.as_ref(), st.drone.as_ref()) {
        if !waiting {
            gamedrone::drive(v, d)?;
            st.driven_at = v.position().ok();
        }
        if !st.game_drone_own_camera {
            // Y switches our view (the game's own first-person flag doesn't follow Y on this
            // drone); the flag is only logged, to learn how the game's OSD state behaves
            let y = rawpad::any_button(rawpad::BUTTON_Y);
            let fp = natives::first_person_camera_active();
            if fp != st.fp_flag {
                noclip::log!("noclip fpv drone: game first-person flag {:?}", fp);
                st.fp_flag = fp;
            }
            if debug::on(&debug::FPV_HOOK) && fpvflag::install() {
                // our answer to the game's first-person question decides (Y toggles it)
                let want = if fpvflag::fpv() { gamedrone::RigView::Fpv } else { gamedrone::RigView::Chase };
                if want != st.rig_view {
                    st.rig_view = want;
                    noclip::log!("noclip fpv drone: view {:?}", st.rig_view);
                }
            } else if y && !st.y_held {
                st.rig_view = match st.rig_view {
                    gamedrone::RigView::Chase => gamedrone::RigView::Fpv,
                    gamedrone::RigView::Fpv => gamedrone::RigView::Chase,
                };
                noclip::log!("noclip fpv drone: Y pressed, view {:?}", st.rig_view);
            }
            st.y_held = y;
        }
    }

    let (view, pos) = camera_view(st, dt);
    let vel = match (st.last_pos, dt > 0.0 && !st.paused) {
        (Some(p), true) => (pos - p) * (1.0 / dt.max(1e-3)),
        _ => Vec3::ZERO,
    };
    st.last_pos = Some(pos);
    let blocked = guard::BLOCKED.load(core::sync::atomic::Ordering::Relaxed);
    if blocked != st.blocked_seen {
        if st.blocked_seen < 20 {
            let dist = player.as_ref().and_then(|p| p.position().ok()).map_or(-1.0, |p| p.distance(pos));
            noclip::log!(
                "noclip fpv drone: the game asked to stop the drone camera ({} time(s) in all, blend {} ms, {:.0} m from the character); ignored",
                blocked,
                guard::LAST_BLEND.load(core::sync::atomic::Ordering::Relaxed),
                dist
            );
        }
        st.blocked_seen = blocked;
    }
    // the game can take the screen back for a moment: take it again as soon as it starts
    // blending out (state 2), not only once it is back on the gameplay camera (state 3)
    let state = noclip::__private::rt::engine::cam_render_state();
    if matches!(state, Some(2) | Some(3)) {
        st.retakes += 1;
        if st.retakes <= 20 {
            let dist = player.as_ref().and_then(|p| p.position().ok()).map_or(-1.0, |p| p.distance(pos));
            let since_task = now.saturating_sub(st.task_given_at);
            noclip::log!(
                "noclip fpv drone: the game took the screen back (camera state {}, {:.0} m from the character, {:.1} s after arming, stand-still task given {} ms ago, {} ms since the last update); showing the drone camera again",
                state.unwrap_or(9),
                dist,
                now.saturating_sub(st.armed_at) as f32 / 1000.0,
                since_task,
                (dt * 1000.0) as u32
            );
        }
        st.out.retake(g)?;
    }
    st.out.show(view)?;
    // load the world around the drone, wherever it flies (refreshed every second, or after 25 m)
    let refresh = match st.focus_at {
        Some((at, t)) => now.saturating_sub(t) >= 1_000 || at.distance(pos) > 25.0,
        None => true,
    };
    if refresh && debug::on(&debug::STREAMING_FOCUS) {
        let _ = g.set_streaming_focus(Some(pos), 5_000);
        st.focus_at = Some((pos, now));
    }

    if let (true, Some(p)) = (st.cfg.hold_player, player.as_ref()) {
        if matches!(p.vehicle(), Ok(None)) {
            // keep the stand-still task on (the game drops it at times)
            if now >= st.hold_check {
                st.hold_check = now + 500;
                let active = st.hold_task.is_some_and(|t| t.status(g).is_active());
                if !active {
                    st.hold_task = p.stand_still(None).ok();
                    st.task_given_at = now;
                }
            }
            // and if the character still got away, put it back
            if let (Some((hp, hh)), Ok(at)) = (st.hold, p.position()) {
                if at.distance(hp) > 2.0 {
                    let _ = p.teleport(hp);
                    let _ = p.set_heading(hh);
                }
            }
        }
    }

    let fpv_hint = match (st.fpv_on, st.fpv_pose.as_ref(), st.fpv.as_ref()) {
        (true, Some(p), Some(l)) if !p.armed() && st.cfg.osd_mode != osd::OSD_BETAFLIGHT => {
            let why = l.arming_disable_text();
            Some(if why.is_empty() { String::from("Betaflight: DISARMED (arm switch)") } else { format!("Betaflight: DISARMED ({})", why) })
        }
        (true, Some(p), Some(_)) if st.cfg.osd => {
            Some(format!("BETAFLIGHT  {:.0} km/h  ALT {:.0} m  {:.2}V", p.speed_kmh, p.altitude.max(0.0), p.cell_voltage))
        }
        _ => None,
    };
    if let (Some(t), true) = (fpv_hint.as_ref(), now >= st.osd_next) {
        st.osd_next = now + 250;
        let _ = g.help_text(t, 400);
    } else if st.cfg.osd && now >= st.osd_next {
        st.osd_next = now + 250;
        let speed = vel.length() * 3.6;
        let agl = g
            .raycast(pos, pos - UP * 1000.0, Hits::MAP, None)
            .ok()
            .flatten()
            .map_or(pos.z, |h| pos.z - h.position.z);
        let mode = if st.playback == Playback::DualOp {
            "DUAL OP"
        } else if st.playback == Playback::FpvReplay {
            "REPLAY"
        } else if st.cfg.inspire_mode {
            ["INSPIRE T", "INSPIRE N", "INSPIRE S"][st.cfg.im()]
        } else {
            "ACRO"
        };
        let rec = if st.gimbal_recording {
            "  REC GIMBAL"
        } else if st.cfg.dual_op && st.recording && st.playback == Playback::Off {
            "  REC"
        } else {
            ""
        };
        let _ = g.help_text(&format!("{}{}  {:.0} km/h  ALT {:.0} m", mode, rec, speed, agl), 400);
    }

    // the Betaflight OSD, in the FPV view only (not in the chase view, nor on a replay)
    let replaying = st.cfg.dual_op && st.playback != Playback::Off && !st.flight.is_empty();
    let fpv_view = !replaying && (st.game_drone.is_none() || st.game_drone_own_camera || st.rig_view == gamedrone::RigView::Fpv);
    {
        let State { cfg, fpv, fpv_on, fpv_pose, osd, .. } = &mut *st;
        let want = match (fpv.as_ref(), fpv_pose.as_ref()) {
            (Some(l), Some(p)) if *fpv_on && fpv_view && cfg.osd_mode == osd::OSD_BETAFLIGHT && p.flags & fpvlib::FPV_DRONE_OSD_DISABLED == 0 => {
                let (grid, rev) = l.osd();
                Some((grid, rev, cfg.osd_font))
            }
            _ => None,
        };
        osd.update(g, want);
    }

    // libfpv's drone sound, and the game's own drone sound off while it plays
    {
        let flying = st.fpv_on && st.fpv.as_ref().is_some_and(|l| l.has_drone());
        let want_sound = flying && st.cfg.sound;
        if want_sound {
            if let Some(l) = st.fpv.as_mut() {
                if !sound::running() {
                    l.start_sound();
                }
                l.set_view(fpv_view);
            }
        } else if sound::running() && !st.cfg.sound {
            sound::stop();
        }
        sound::alive(want_sound && !st.paused, st.cfg.sound_volume);
    }

    // the game's own drone OSD (race drone overlay): only in the "game" OSD setting. Off in the FPV
    // view otherwise, checked on every update so it never shows a frame over the Betaflight OSD.
    let hide_osd = fpv_view && st.cfg.osd_mode != osd::OSD_GAME;
    if hide_osd {
        for m in g.game_movies() {
            if GAME_OSD_MOVIES.contains(&m.name.as_str()) {
                g.hide_game_movie(&m);
                if !st.hidden_osd.iter().any(|h| h.component == m.component) {
                    noclip::log!("noclip fpv drone: game drone OSD \"{}\" hidden (OSD setting not \"game\")", m.name);
                    st.hidden_osd.push(m);
                }
            }
        }
    } else if !st.hidden_osd.is_empty() {
        show_game_osd(g, st);
    }

    // the game's HUD off the screen while flying (it can come back by itself: checked twice a second)
    let hide = match st.cfg.hide_hud {
        2 => true,
        1 => fpv_view,
        _ => false,
    };
    if !hide && !st.hidden_movies.is_empty() {
        show_hud(g, st);
    }
    if now >= st.movies_next {
        st.movies_next = now + 500;
        if hide {
            for m in g.game_movies() {
                if HUD_MOVIES.contains(&m.name.as_str()) {
                    g.hide_game_movie(&m);
                    if !st.hidden_movies.iter().any(|h| h.component == m.component) {
                        noclip::log!("noclip fpv drone: game HUD movie \"{}\" hidden while flying", m.name);
                        st.hidden_movies.push(m);
                    }
                }
            }
        }
        // the game's movies (to find the race drone's own OSD): logged when they change
        let seen = osd::movie_names(g);
        let names = |v: &Vec<(String, usize)>| v.iter().map(|(n, _)| n.as_str()).collect::<Vec<_>>().join(", ");
        if st.movies_seen.as_ref().map(names) != Some(names(&seen)) {
            noclip::log!("noclip fpv drone: game movies on screen ({:?} view): {}", st.rig_view, names(&seen));
            st.movies_seen = Some(seen);
        }
    }

    // how often the mod gets to update (for the log, every 30 s)
    st.updates += 1;
    if st.rate_since == 0 {
        st.rate_since = now;
    } else if now.saturating_sub(st.rate_since) >= 10_000 {
        let secs = now.saturating_sub(st.rate_since) as f32 / 1000.0;
        let (steps, thread, by, busiest) = framehook::take_stats(secs);
        noclip::log!(
            "noclip fpv drone: {:.0} updates/s over the last {:.0} s (per-frame hook {}: {:.0} steps/s on thread {}, last by {}; calls: {})",
            st.updates as f32 / secs,
            secs,
            if framehook::is_active() { "on" } else { "off" },
            steps as f32 / secs,
            thread,
            by,
            busiest
        );
        st.updates = 0;
        st.rate_since = now;
    }
    Ok(())
}

/// Live flight: adds the drone to the recorded flight (Dual OP).
fn record_step(st: &mut State, sim_dt: f32) {
    if !(st.cfg.dual_op && st.recording) {
        return;
    }
    let Some(d) = st.drone.as_ref() else { return };
    if st.flight.is_empty() {
        st.flight.inspire = Some(st.cfg.inspire_mode);
        st.rec_time = 0.0;
    } else {
        st.rec_time += sim_dt;
    }
    st.flight.push(Frame { t: st.rec_time, pos: d.pos, fwd: d.fwd, up: d.up, spec: Some(d.spec) });
}

/// Playback: the drone follows the recorded flight; in Dual OP the sticks fly the gimbal.
fn replay_step(st: &mut State, sim_dt: f32, sticks: &Sticks) {
    let speed = if st.cfg.slow_motion { 1.0 / st.cfg.slow_motion_factor.max(1.0) } else { 1.0 };
    st.play_t = (st.play_t + sim_dt * speed).max(0.0);
    let t = st.play_t;
    let Some((pos, mut fwd, mut up, spec)) = st.flight.sample(t) else { return };
    if st.cfg.gyroflow {
        if let Some((f, u)) = st.flight.stabilized(t, st.cfg.gyroflow_smoothness) {
            fwd = f;
            up = u;
        }
    }
    if let Some(d) = st.drone.as_mut() {
        d.pos = pos;
        d.fwd = fwd;
        d.up = up;
        d.vel = Vec3::ZERO;
        d.spec = spec.unwrap_or(Vec3::ZERO);
        d.last_pos = None;
        d.inspire = None;
    }
    if st.playback != Playback::DualOp {
        return;
    }
    // the gimbal runs in real time (slow motion only slows the flight)
    st.gimbal.follow(&st.cfg, sim_dt, fwd, up);
    if !st.flight.gimbal.is_empty() && !st.gimbal_recording {
        let angles = if st.cfg.gyroflow { st.flight.gimbal_stabilized(t, st.cfg.gyroflow_smoothness) } else { st.flight.gimbal_at(t) };
        if let Some((y, p, r)) = angles {
            st.gimbal.set_from_track(y, p, r);
        }
    } else {
        st.gimbal.operate(&st.cfg, sim_dt, sticks.roll, sticks.pitch, sticks.yaw, fwd, up);
        if st.gimbal_recording {
            let g = &st.gimbal;
            let s = GimbalSample { t, yaw: g.yaw, pitch: g.pitch, roll: g.roll };
            st.flight.record_gimbal(s);
        }
    }
    let level_right = norm(cross(forward_of_heading(rad(st.gimbal.yaw)), UP));
    if st.cfg.ronin_drift {
        st.gimbal.update_drift(sim_dt, spec, level_right);
    } else {
        st.gimbal.drift = 0.0;
    }
}

/// The camera for the current mode: (view, drone position).
fn camera_view(st: &mut State, dt: f32) -> (CameraView, Vec3) {
    if st.game_drone.is_some() && !st.game_drone_own_camera && st.rig_view == gamedrone::RigView::Chase {
        if let Some(v) = chase_view(st, dt) {
            return v;
        }
    }
    st.chase = None;
    let Some(d) = st.drone.as_ref() else {
        return (CameraView { position: Vec3::ZERO, rotation: noclip::Rotation::default(), fov: 60.0 }, Vec3::ZERO);
    };
    let cfg = &st.cfg;
    let replaying = cfg.dual_op && st.playback != Playback::Off && !st.flight.is_empty();
    if let (false, Some((cp, cf, cu, fov))) = (replaying, fpv_camera(st)) {
        // libfpv's FPV camera (its preset's uptilt and field of view); on the game's drone, at its nose
        let nose = if st.game_drone.is_some() { d.fwd * cam_forward(cfg) } else { Vec3::ZERO };
        let pos = cp + nose;
        return (CameraView { position: pos, rotation: rotation_of(cf, cu), fov: fov.clamp(1.0, 130.0) }, d.pos);
    }
    let (cf, cu, fov) = if replaying && st.playback == Playback::DualOp {
        let (f, u) = st.gimbal.camera(st.gimbal.drift);
        (f, u, gimbal::focal_to_fov(cfg.focal_length))
    } else {
        let right = d.right();
        let tilt = if replaying {
            // FPV replay: the camera behaves as in the mode the flight was recorded in
            if st.flight.inspire.unwrap_or(cfg.inspire_mode) {
                cfg.inspire_camera_tilt - deg(asin(d.fwd.z))
            } else {
                cfg.camera_angle
            }
        } else {
            d.camera_tilt(cfg)
        };
        let fov = if replaying {
            gimbal::focal_to_fov(cfg.focal_length)
        } else if cfg.inspire_mode {
            cfg.inspire_camera_fov
        } else {
            cfg.camera_fov
        };
        (rotate(d.fwd, right, rad(tilt)), rotate(d.up, right, rad(tilt)), fov)
    };
    // in the game's drone, sit the camera at the nose so the drone's own body stays out of view
    let nose = if st.game_drone.is_some() { d.fwd * cam_forward(cfg) } else { Vec3::ZERO };
    let pos = d.pos + d.up * 0.1 + nose;
    (CameraView { position: pos, rotation: rotation_of(cf, cu), fov: fov.clamp(1.0, 130.0) }, pos)
}

/// The chase view on our drone. It is set in the FPV camera's frame (the drone tilted up by the
/// camera angle, as the FPV view), so both views look the same way: behind and above along that
/// frame, looking a bit down at the drone. Its orientation trails the drone's by the chase smoothing
/// time (0 makes it rigid); it stays centred on the drone, so the drone holds its place on screen.
fn chase_view(st: &mut State, dt: f32) -> Option<(CameraView, Vec3)> {
    let d = st.drone.as_ref()?;
    let cfg = &st.cfg;
    let right = d.right();
    let tilt = rad(d.camera_tilt(cfg));
    let (tf, tu) = match fpv_camera(st) {
        Some((_, f, u, _)) => (f, u),
        None => (rotate(d.fwd, right, tilt), rotate(d.up, right, tilt)),
    };
    let target = d.pos;
    let tau = cfg.chase_smoothing.clamp(0.0, 100.0) / 100.0 * CHASE_SMOOTHING_MAX;
    let (cf, cu, pivot) = match st.chase {
        Some((f, u, p)) if tau > 0.0 && p.distance(target) < 25.0 => {
            let a = exp_alpha(dt.max(0.0), tau);
            let (mut f2, mut u2) = (f + (tf - f) * a, u + (tu - u) * a);
            if len2(f2) < 1e-4 || len2(u2) < 1e-4 {
                // a flip faster than the camera can follow: catch up
                (f2, u2) = (tf, tu);
            }
            let (f2, u2) = orthonormal(f2, u2);
            // the pivot stays on the drone: any lag there lets the drone slide in the frame, which
            // shows the uneven update steps as shaking
            (f2, u2, target)
        }
        _ => (tf, tu, target),
    };
    st.chase = Some((cf, cu, pivot));
    let (back, up) = chase_offset(cfg);
    let pos = pivot - cf * back + cu * up;
    let r = right_of(cf, cu);
    let t = rad(-GAME_CHASE_LOOK_DOWN);
    let (lf, lu) = (rotate(cf, r, t), rotate(cu, r, t));
    Some((CameraView { position: pos, rotation: rotation_of(lf, lu), fov: GAME_CHASE_FOV }, target))
}

/// The game's movies that make its HUD.
const HUD_MOVIES: &[&str] = &["hud", "minimap"];

/// The game's own drone OSD (drawn over the race drone's view).
const GAME_OSD_MOVIES: &[&str] = &["drone_overlay"];

/// Puts back the game's drone OSD.
fn show_game_osd(g: &Game<'_>, st: &mut State) {
    if !st.hidden_osd.is_empty() {
        noclip::log!("noclip fpv drone: game drone OSD shown again");
    }
    for m in st.hidden_osd.drain(..) {
        let _ = g.show_game_movie(&m);
    }
}

/// Puts back the game's movies the mod took off the screen.
fn show_hud(g: &Game<'_>, st: &mut State) {
    for m in st.hidden_movies.drain(..) {
        let _ = g.show_game_movie(&m);
    }
}

/// libfpv's FPV camera on the last update, if libfpv flies: (position, forward, up, fov).
fn fpv_camera(st: &State) -> Option<(Vec3, Vec3, Vec3, f32)> {
    let p = st.fpv_pose.as_ref().filter(|_| st.fpv_on)?;
    let ok = p.cam_pos.is_finite() && len2(p.cam_fwd) > 0.5 && len2(p.cam_up) > 0.5 && p.cam_fov > 1.0;
    ok.then(|| {
        let (f, u) = orthonormal(p.cam_fwd, p.cam_up);
        (p.cam_pos, f, u, p.cam_fov)
    })
}

/// One update of libfpv: puts its drone where ours is first if it wasn't flying it, then takes its
/// pose (the simulation runs on libfpv's own thread; this tick interpolates it and casts the rays).
/// Race start: how long after the countdown starts the arm pulse begins, and how long it injects
/// the arm switch off, then on (ms).
const RACE_ARM_DELAY: u64 = 300;
/// The game's drone moving more than this (m) since the mod last placed it (frozen) is the game
/// moving it.
const RACE_TELEPORT: f32 = 0.3;
/// How long the drone waits where the game put it for the countdown to start (ms).
const RESTART_HOLD: u64 = 8_000;
const RACE_ARM_OFF: u64 = 400;
const RACE_ARM_ON: u64 = 600;

/// Race start: arms Betaflight by injecting AUX1 off, then on, throttle idle, sticks centred (the
/// arm switch safety needs to see it off first). Stops as soon as the drone is armed. Afterwards the
/// radio / pad have the sticks again: an arm switch left off disarms, as on a real quad.
fn arm_pulse_step(st: &mut State, now: u64) {
    let Some(start) = st.arm_pulse else { return };
    let armed = st.fpv_pose.as_ref().is_some_and(|p| p.armed());
    let Some(l) = st.fpv.as_mut() else { return };
    if now < start || !l.has_drone() {
        return;
    }
    let t = now - start;
    if armed || t >= RACE_ARM_OFF + RACE_ARM_ON {
        noclip::log!(
            "noclip fpv drone: race start: {}",
            if armed { "drone armed" } else { "arm pulse sent, Betaflight did not arm" }
        );
        l.clear_channels();
        st.arm_pulse = None;
        return;
    }
    let aux1 = if t < RACE_ARM_OFF { -1.0 } else { 1.0 };
    l.set_channels(&[0.0, 0.0, -1.0, 0.0, aux1]);
}

/// Ends an arm pulse still running (channels back to the radio / pad).
fn stop_arm_pulse(st: &mut State) {
    if st.arm_pulse.take().is_some() {
        if let Some(l) = st.fpv.as_mut() {
            l.clear_channels();
        }
    }
}

/// One libfpv update. `hold`: the drone is held at the mod's pose (race countdown), reset on every
/// update.
fn fpv_step(st: &mut State, world: &mut GameWorld<'_, '_>, dt: f32, hold: bool) -> core::result::Result<(), String> {
    let Some((pos, fwd, up, vel)) = st.drone.as_ref().map(|d| (d.pos, d.fwd, d.up, d.vel)) else { return Ok(()) };
    let fpv_on = st.fpv_on;
    let scale = st.cfg.time_scale;
    let lib = st.fpv.as_mut().ok_or_else(|| String::from("libfpv not loaded"))?;
    if !lib.has_drone() {
        lib.create(world, pos, fwd, up, pos)?;
        lib.reset(world, pos, fwd, up, vel)?;
    } else if !fpv_on || hold {
        lib.reset(world, pos, fwd, up, if hold { Vec3::ZERO } else { vel })?;
    }
    lib.set_time_scale(scale);
    let p = lib.tick(world, dt)?;
    const LOGGED: u32 = fpvlib::FPV_DRONE_ARMED | fpvlib::FPV_DRONE_FAILSAFE | fpvlib::FPV_DRONE_CRASHED | fpvlib::FPV_DRONE_TURTLE;
    if p.flags & LOGGED != lib.logged_flags {
        noclip::log!(
            "noclip fpv drone: libfpv drone {}{}{}{}",
            if p.armed() { "ARMED" } else { "disarmed" },
            if p.flags & fpvlib::FPV_DRONE_FAILSAFE != 0 { ", FAILSAFE" } else { "" },
            if p.flags & fpvlib::FPV_DRONE_CRASHED != 0 { ", crashed (Ctrl+Shift+R repairs)" } else { "" },
            if p.flags & fpvlib::FPV_DRONE_TURTLE != 0 { ", turtle" } else { "" }
        );
        lib.logged_flags = p.flags & LOGGED;
    }
    let why = lib.arming_disable_text();
    if why != lib.arming_text {
        if !why.is_empty() {
            noclip::log!("noclip fpv drone: Betaflight won't arm: {}", why);
        }
        lib.arming_text = why;
    }
    st.fpv_on = true;
    // the camera's uptilt, from the body and camera axes
    if len2(p.cam_fwd) > 0.5 && len2(p.fwd) > 0.5 && len2(p.up) > 0.5 {
        let a = libm::atan2f(p.cam_fwd.dot(p.up), p.cam_fwd.dot(p.fwd));
        if a.is_finite() && a > -0.5 && a < 1.4 && st.fpv_uptilt.map_or(true, |o| (o - a).abs() > 0.01) {
            noclip::log!("noclip fpv drone: libfpv camera uptilt {:.0} deg", a.to_degrees());
            st.fpv_uptilt = Some(a);
        }
    }
    if let Some(d) = st.drone.as_mut() {
        if p.pos.is_finite() && len2(p.fwd) > 0.5 && len2(p.up) > 0.5 {
            let (f, u) = orthonormal(p.fwd, p.up);
            d.pos = p.pos;
            d.fwd = f;
            d.up = u;
            d.vel = if p.vel.is_finite() { p.vel } else { Vec3::ZERO };
            d.spec = Vec3::ZERO;
            d.inspire = None;
            d.last_pos = Some(p.pos);
        }
    }
    st.fpv_pose = Some(p);
    Ok(())
}

/// Chase smoothing at 100: the camera's time constant (s).
const CHASE_SMOOTHING_MAX: f32 = 0.5;
/// How far the chase camera looks down from the FPV camera's direction (deg).
const GAME_CHASE_LOOK_DOWN: f32 = 8.0;

/// The chase view's field of view: the game's 51 degrees.
const GAME_CHASE_FOV: f32 = 51.3;

/// The chase view's offset (back, up) in m, for the race drone model (setting `drone_model`):
/// stock (the game's own drone) 2 m back, 0.6 m up; 5inch (the 220 mm Replacement model) 1 m, 0.3 m.
fn chase_offset(cfg: &settings::Config) -> (f32, f32) {
    if cfg.drone_model == 1 { (1.0, 0.3) } else { (2.0, 0.6) }
}

/// How far ahead of the game drone's centre the FPV camera sits (m): 0.25 stock, 0.08 5inch.
fn cam_forward(cfg: &settings::Config) -> f32 {
    if cfg.drone_model == 1 { 0.08 } else { 0.25 }
}

/// Arms the mod when the player gets into the game's drone, and disarms when they leave it.
fn watch_game_drone(g: &Game<'_>, shared: &Shared) {
    let in_drone = gamedrone::current(g).is_some();
    let (armed, flying_it, declined, auto) = {
        let st = shared.borrow();
        (st.armed(), st.game_drone.is_some(), st.game_drone_declined, st.game_drone_auto)
    };
    if !in_drone {
        if declined {
            shared.borrow_mut().game_drone_declined = false;
        }
        if flying_it {
            noclip::log!("noclip fpv drone: the player left the game's drone; disarmed");
            let mut st = shared.borrow_mut();
            disarm(g, &mut st);
        }
        return;
    }
    if auto && !armed && !declined {
        match toggle(g, shared) {
            Ok(()) => {
                let _ = g.notify("FPV physics on the drone (Ctrl+F6 to give it back to the game)");
            }
            Err(e) => {
                let mut st = shared.borrow_mut();
                st.game_drone_declined = true;
                noclip::log!("noclip fpv drone: could not take over the game's drone: {}", e);
            }
        }
    }
}

#[cfg(test)]
mod tests;
