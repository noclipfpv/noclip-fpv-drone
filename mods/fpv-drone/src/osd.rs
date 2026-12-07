//! The Betaflight OSD: the 30 x 16 character grid libfpv's Betaflight draws, shown by the mod's own
//! Scaleform movie (`osd/osd.gfx`, built from `osd/Osd.hx`) in Betaflight's MAX7456 font, drawn
//! as rectangles (an embedded-font version crashed the game's Scaleform on its first update).
//!
//! Also the game's own OSD on its race drone (the `dronerace` script shows it in the FPV view):
//! the game's movies on screen are logged when the view changes, to find which one it is.

use alloc::string::String;
use alloc::vec::Vec;

use noclip::{Game, GameMovie, Movie, MovieArg};

static OSD_GFX: &[u8] = include_bytes!("../osd/osd.gfx");

/// What the OSD setting asks for.
pub const OSD_CLEAN: u8 = 0;
pub const OSD_GAME: u8 = 1;
pub const OSD_BETAFLIGHT: u8 = 2;

#[derive(Default)]
pub struct Osd {
    movie: Option<Movie>,
    failed: bool,
    shown: bool,
    /// The grid, font and placement last sent.
    sent: Option<(u32, u8)>,
    errors: u32,
    logged: bool,
}

impl Osd {
    /// Shows `grid` (16 rows of 30 Betaflight font codes; `rev` changes with it) in the font
    /// `style` (0 default, 1 bold), or hides the OSD (`None`).
    pub fn update(&mut self, g: &Game<'_>, want: Option<(&[u8], u32, u8)>) {
        let Some((grid, rev, style)) = want else {
            self.hide(g);
            return;
        };
        if self.failed {
            return;
        }
        if self.movie.is_none() {
            match g.load_movie(OSD_GFX) {
                Ok(m) => {
                    noclip::log!("noclip fpv drone: Betaflight OSD movie loaded");
                    self.movie = Some(m);
                }
                Err(e) => {
                    noclip::log!("noclip fpv drone: the Betaflight OSD movie could not be loaded: {}", e);
                    self.failed = true;
                    return;
                }
            }
        }
        let Some(m) = self.movie.as_mut() else { return };
        if !self.shown {
            match m.show(g) {
                Ok(()) => {
                    self.shown = true;
                    self.sent = None;
                }
                Err(noclip::Error::NotReady) => return,
                Err(e) => {
                    self.errors += 1;
                    if self.errors <= 3 {
                        noclip::log!("noclip fpv drone: Betaflight OSD not shown: {}", e);
                    }
                    return;
                }
            }
        }
        if self.sent == Some((rev, style)) {
            return;
        }
        let text = grid_text(grid);
        // 4:3, the full screen height, centred (as goggles show an analog feed on a 16:9 screen)
        let (h, w) = (1080, 1440);
        let x = (1920 - w) / 2;
        let args = [MovieArg::Str(&text), MovieArg::Int(i32::from(style)), MovieArg::Int(x), MovieArg::Int(0), MovieArg::Int(w), MovieArg::Int(h)];
        match m.call(g, "root.noclip_osd", &args) {
            Ok(v) => {
                if !self.logged {
                    self.logged = true;
                    noclip::log!("noclip fpv drone: Betaflight OSD shown ({:?})", v);
                }
                self.sent = Some((rev, style))
            }
            Err(noclip::Error::NotReady) => {}
            Err(e) => {
                self.errors += 1;
                if self.errors <= 3 {
                    noclip::log!("noclip fpv drone: Betaflight OSD update failed: {}", e);
                }
            }
        }
    }

    pub fn hide(&mut self, g: &Game<'_>) {
        if !self.shown {
            return;
        }
        if let Some(m) = self.movie.as_mut() {
            let _ = m.call(g, "root.noclip_osd_hide", &[]);
            m.hide(g);
        }
        self.shown = false;
        self.sent = None;
    }
}

/// The grid as the movie takes it: rows separated by "\n", glyph c at U+E000 + c (trailing
/// blanks dropped).
fn grid_text(grid: &[u8]) -> String {
    let mut s = String::with_capacity(grid.len() * 3 + 16);
    for (i, row) in grid.chunks(30).enumerate() {
        if i > 0 {
            s.push('\n');
        }
        let end = row.iter().rposition(|&c| c != 0x20 && c != 0).map_or(0, |e| e + 1);
        for &c in &row[..end] {
            s.push(char::from_u32(0xE000 + u32::from(c)).unwrap_or(' '));
        }
    }
    s
}

/// The game's movies on screen, for the log: "name(order)" each.
pub fn movie_names(g: &Game<'_>) -> Vec<(String, usize)> {
    g.game_movies().into_iter().map(|m: GameMovie| (alloc::format!("{}({})", m.name, m.order), m.component)).collect()
}
