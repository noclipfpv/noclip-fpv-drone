//! The in-game menu (Ctrl+F8): arm, modes, every setting (driven by the settings table), and the
//! recorded flights. VIper menus have action, submenu and toggle rows; numbers are edited on a
//! small page of +/- rows.

use alloc::format;
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;

use noclip::menu::Event;
use noclip::{Game, Menu, MenuHandler, Page, Result, Row};

use crate::settings::{self, Config, Group, Kind, Param, PARAMS};
use crate::{Playback, Shared};

const MAIN: u32 = 1;
const GROUP_BASE: u32 = 10;
const FLIGHT: u32 = 30;
const LOAD: u32 = 31;

const GROUPS: [(Group, &str); 6] = [
    (Group::Drone, "Drone"),
    (Group::Rates, "Rates"),
    (Group::Camera, "Camera"),
    (Group::Input, "Input"),
    (Group::Inspire, "Inspire"),
    (Group::DualOp, "Dual OP"),
];

pub struct DroneMenu {
    st: Shared,
    /// The group page being shown, and the setting being edited.
    group: usize,
    editing: Option<&'static Param>,
    flights: Vec<String>,
    /// The Input settings as last saved (they are saved as soon as they change).
    saved_input: Option<Vec<(&'static str, String)>>,
}

/// Rows above the settings on the Input page.
const INPUT_PRESETS: usize = 2;

impl DroneMenu {
    pub fn new(st: Shared) -> Self {
        Self { st, group: 0, editing: None, flights: Vec::new(), saved_input: None }
    }

    fn main_rows(&self) -> Vec<Row> {
        let st = self.st.borrow();
        let c = &st.cfg;
        let mode = settings::INSPIRE_MODE_NAMES[c.im()];
        let mut rows = vec![
            Row::action(if st.armed() { "Disarm drone" } else { "Arm drone" })
                .detail(if st.armed() { "Armed" } else { "" })
                .description("Ctrl+F6"),
            Row::toggle("Pause drone", st.paused).description("Ctrl+F7: the drone freezes, the camera stays"),
            Row::toggle("Inspire mode", c.inspire_mode).detail(mode).description("DJI Inspire 3 style GPS flight (Ctrl+1/2/3: T/N/S)"),
            Row::toggle("Dual OP", c.dual_op).description("Records the flight; replay it with a gimbal operator"),
        ];
        for (_, name) in GROUPS {
            rows.push(Row::submenu(format!("{} settings", name)));
        }
        rows.push(Row::submenu("Recorded flight").detail(if st.flight.is_empty() {
            String::from("none")
        } else {
            format!("{:.1} s", st.flight.duration())
        }));
        rows.push(Row::action("Save settings").description("Keeps the menu changes for the next sessions"));
        rows.push(Row::action("Forget in-game changes").description("Back to the values in mods\\noclip_fpv_drone.toml"));
        rows
    }

    fn group_params(&self, c: &Config) -> Vec<&'static Param> {
        let g = GROUPS[self.group].0;
        PARAMS.iter().filter(|p| p.group == g && p.visible(c)).collect()
    }

    fn group_rows(&self) -> Vec<Row> {
        if let Some(p) = self.editing {
            return self.edit_rows(p);
        }
        let st = self.st.borrow();
        let c = &st.cfg;
        let mut rows = Vec::new();
        if self.presets() > 0 {
            rows.push(Row::action("Preset: gamepad").description("Pitch inverted, 5 % dead zone, throttle zero at the stick centre"));
            rows.push(Row::action("Preset: radio").description("No inversion, no dead zone, throttle on the full stick travel"));
        }
        rows.extend(self.group_params(c).into_iter().map(|p| {
            let row = match p.kind {
                Kind::Bool => Row::toggle(p.label, (p.get)(c) != 0.0),
                Kind::Choice(_) => Row::action(p.label).detail(p.display(c)),
                Kind::Num { .. } => Row::submenu(p.label).detail(p.display(c)),
            };
            row.description(p.help)
        }));
        rows
    }

    /// How many preset rows the current settings page starts with.
    fn presets(&self) -> usize {
        if GROUPS[self.group].0 == Group::Input {
            INPUT_PRESETS
        } else {
            0
        }
    }

    /// Saves the Input settings if they changed since the last save.
    fn autosave(&mut self, g: &Game<'_>) {
        let now = settings::input_values(&self.st.borrow().cfg);
        match &self.saved_input {
            None => self.saved_input = Some(now),
            Some(prev) if *prev == now => {}
            Some(_) => {
                if let Err(e) = crate::save_input_settings(g, &self.st.borrow()) {
                    noclip::log!("noclip fpv drone: input settings not saved: {}", e);
                }
                self.saved_input = Some(now);
            }
        }
    }

    /// The value editor, shown in place of the settings rows (VIper doesn't tell the menu when
    /// the player goes back a page, so the settings page itself is edited).
    fn edit_rows(&self, p: &'static Param) -> Vec<Row> {
        let c = self.st.borrow().cfg.clone();
        let step = match p.kind {
            Kind::Num { step, .. } => step,
            _ => 1.0,
        };
        let s = |k: f32| format!("{}", k * step);
        let value = p.display(&c);
        vec![
            Row::action(format!("+ {}", s(1.0))).detail(value.clone()).description(p.help),
            Row::action(format!("- {}", s(1.0))).detail(value.clone()),
            Row::action(format!("+ {}", s(10.0))).detail(value.clone()),
            Row::action(format!("- {}", s(10.0))).detail(value),
            Row::action("Reset to default").detail(p.display(&Config::default())),
            Row::action("Done"),
        ]
    }

    fn group_title(&self) -> String {
        match self.editing {
            Some(p) => format!("{} settings > {}", GROUPS[self.group].1, p.label),
            None => format!("{} settings", GROUPS[self.group].1),
        }
    }

    fn flight_rows(&self) -> Vec<Row> {
        let st = self.st.borrow();
        let playing = st.playback;
        vec![
            Row::action(if playing == Playback::DualOp { "Stop Dual OP playback" } else { "Start Dual OP playback" })
                .description("Ctrl+F11: the flight replays, the sticks fly the gimbal"),
            Row::action(if playing == Playback::FpvReplay { "Stop FPV replay" } else { "FPV replay" })
                .description("Shift+F11: the flight from the FPV camera"),
            Row::toggle("Record gimbal", st.gimbal_recording).description("Ctrl+F12, during the Dual OP playback"),
            Row::action("Clear gimbal track").detail(format!("{} samples", st.flight.gimbal.len())),
            Row::action("Clear flight").description("Ctrl+Shift+F11: recording starts again"),
            Row::action("Save flight").description("Ctrl+Shift+L: mods\\noclip-fpv-drone\\flights"),
            Row::submenu("Load flight"),
        ]
    }

    fn refresh(&self, menu: &mut Menu) {
        let Some(page) = menu.page_mut() else { return };
        match page.id {
            MAIN => page.set_rows(self.main_rows()),
            FLIGHT => page.set_rows(self.flight_rows()),
            id if (GROUP_BASE..GROUP_BASE + GROUPS.len() as u32).contains(&id) => {
                page.set_rows(self.group_rows());
                page.title = self.group_title();
            }
            _ => {}
        }
    }
}

impl MenuHandler for DroneMenu {
    fn open(&mut self, _g: &Game<'_>) -> Result<Page> {
        if self.saved_input.is_none() {
            self.saved_input = Some(settings::input_values(&self.st.borrow().cfg));
        }
        Ok(Page::new(MAIN, "Noclip FPV Drone", self.main_rows()))
    }

    fn event(&mut self, g: &Game<'_>, menu: &mut Menu, event: Event) -> Result<()> {
        if self.saved_input.is_none() {
            self.saved_input = Some(settings::input_values(&self.st.borrow().cfg));
        }
        let r = self.handle(g, menu, event);
        self.autosave(g);
        r
    }
}

impl DroneMenu {
    fn handle(&mut self, g: &Game<'_>, menu: &mut Menu, event: Event) -> Result<()> {
        match event {
            Event::Selected { page: MAIN, row } => match row {
                0 => {
                    menu.close();
                    crate::toggle(g, &self.st)?;
                }
                r if (4..4 + GROUPS.len()).contains(&r) => {
                    self.group = r - 4;
                    self.editing = None;
                    menu.push(Page::new(GROUP_BASE + self.group as u32, self.group_title(), self.group_rows()));
                }
                r if r == 4 + GROUPS.len() => menu.push(Page::new(FLIGHT, "Recorded flight", self.flight_rows())),
                r if r == 5 + GROUPS.len() => {
                    crate::save_settings(g, &self.st.borrow())?;
                    g.notify("Drone settings saved")?;
                }
                r if r == 6 + GROUPS.len() => {
                    crate::forget_settings(g, &mut self.st.borrow_mut())?;
                    // the reloaded values are the saved state now (no auto-save of the old ones)
                    self.saved_input = Some(settings::input_values(&self.st.borrow().cfg));
                    g.notify("In-game changes forgotten")?;
                    self.refresh(menu);
                }
                _ => {}
            },
            Event::Toggled { page: MAIN, row, on } => {
                {
                    let mut st = self.st.borrow_mut();
                    match row {
                        1 => st.paused = on,
                        2 => st.cfg.inspire_mode = on,
                        3 => {
                            st.cfg.dual_op = on;
                            if !on {
                                st.stop_playback();
                            }
                        }
                        _ => {}
                    }
                }
                self.refresh(menu);
            }

            Event::Selected { page, row } if self.editing.is_some() && (GROUP_BASE..GROUP_BASE + GROUPS.len() as u32).contains(&page) => {
                let Some(p) = self.editing else { return Ok(()) };
                let step = match p.kind {
                    Kind::Num { step, .. } => step,
                    _ => 1.0,
                };
                if row >= 5 {
                    self.editing = None;
                } else {
                    let mut st = self.st.borrow_mut();
                    let v = (p.get)(&st.cfg);
                    let nv = match row {
                        0 => v + step,
                        1 => v - step,
                        2 => v + step * 10.0,
                        3 => v - step * 10.0,
                        _ => (p.get)(&Config::default()),
                    };
                    // round to the step, so repeated presses don't drift
                    let nv = if row < 4 { libm::roundf(nv / step) * step } else { nv };
                    (p.set)(&mut st.cfg, p.sanitize(nv));
                }
                self.refresh(menu);
            }
            Event::Selected { page, row } if (GROUP_BASE..GROUP_BASE + GROUPS.len() as u32).contains(&page) => {
                let presets = self.presets();
                if row < presets {
                    settings::apply_input_preset(&mut self.st.borrow_mut().cfg, row == 1);
                    g.notify(if row == 1 { "Radio preset applied" } else { "Gamepad preset applied" })?;
                    self.refresh(menu);
                    return Ok(());
                }
                let params = self.group_params(&self.st.borrow().cfg);
                let Some(&p) = params.get(row - presets) else { return Ok(()) };
                match p.kind {
                    Kind::Choice(opts) => {
                        {
                            let mut st = self.st.borrow_mut();
                            let v = ((p.get)(&st.cfg) as usize + 1) % opts.len();
                            (p.set)(&mut st.cfg, v as f32);
                        }
                        self.refresh(menu);
                    }
                    Kind::Num { .. } => {
                        self.editing = Some(p);
                        self.refresh(menu);
                    }
                    Kind::Bool => {}
                }
            }
            Event::Toggled { page, row, on } if (GROUP_BASE..GROUP_BASE + GROUPS.len() as u32).contains(&page) => {
                let params = self.group_params(&self.st.borrow().cfg);
                if let Some(&p) = row.checked_sub(self.presets()).and_then(|r| params.get(r)) {
                    (p.set)(&mut self.st.borrow_mut().cfg, if on { 1.0 } else { 0.0 });
                }
                self.refresh(menu);
            }

            Event::Selected { page: FLIGHT, row } => {
                {
                    let mut st = self.st.borrow_mut();
                    match row {
                        0 => {
                            if st.playback == Playback::DualOp {
                                st.stop_playback();
                            } else if !st.cfg.dual_op {
                                g.notify("Turn Dual OP on first")?;
                            } else if !st.start_playback(Playback::DualOp) {
                                g.notify("No recorded flight")?;
                            }
                        }
                        1 => {
                            if st.playback == Playback::FpvReplay {
                                st.stop_playback();
                            } else if !st.start_playback(Playback::FpvReplay) {
                                g.notify("No recorded flight (turn Dual OP on and fly)")?;
                            }
                        }
                        3 => {
                            st.flight.gimbal.clear();
                            st.gimbal_recording = false;
                        }
                        4 => st.clear_flight(),
                        5 => crate::save_flight(g, &mut st)?,
                        6 => {
                            drop(st);
                            self.flights = crate::flight_files(g);
                            let rows = if self.flights.is_empty() {
                                vec![Row::action("(no saved flight)")]
                            } else {
                                self.flights.iter().map(|f| Row::action(f.clone())).collect()
                            };
                            menu.push(Page::new(LOAD, "Load flight", rows).with_search());
                            return Ok(());
                        }
                        _ => {}
                    }
                }
                self.refresh(menu);
            }
            Event::Toggled { page: FLIGHT, row: 2, .. } => {
                let on = self.st.borrow_mut().toggle_gimbal_recording();
                if !on {
                    g.notify("Gimbal recording needs the Dual OP playback")?;
                }
                self.refresh(menu);
            }

            Event::Search { page: LOAD, text } => {
                let t = text.to_ascii_lowercase();
                let rows = self.flights.iter().filter(|f| f.to_ascii_lowercase().contains(&t)).map(|f| Row::action(f.clone())).collect();
                if let Some(p) = menu.page_mut() {
                    p.set_rows(rows);
                }
            }
            Event::Selected { page: LOAD, row } => {
                let name = menu.page().and_then(|p| p.rows.get(row)).map(|r| r.label.clone());
                if let Some(name) = name.filter(|n| self.flights.contains(n)) {
                    crate::load_flight(g, &mut self.st.borrow_mut(), &name)?;
                    menu.close();
                }
            }

            Event::Closed => self.editing = None,
            _ => {}
        }
        Ok(())
    }
}
