//! The pause menu (Escape, or Start on a pad) and the car setup screen in it.
//!
//! Offline the menu stops the world: the car, the opponents and the lap
//! clock wait. Online nothing can stop, so the car is held on its brakes
//! while the menu is up.
//!
//! The setup screen is the game's own page (setup.rs): its sections, its
//! sliders from the car's .carsetuplimits, its units and digits. As in the
//! game, a changed setup goes on the car in the pits: Apply puts the car in
//! its garage with the new setup on.
//!
//! The Graphics page is evoview's own (gfxset.rs): its changes show at once.

use crate::gfxset::{self, Gfx};
use crate::hud::{theme as t, Action, Hud, Weight};
use crate::setup::{Section, Sheet};

#[derive(Clone, Copy, PartialEq, Debug)]
enum Screen {
    Main,
    Setup,
    Graphics,
    Load,
    Places,
}

/// What the menu asks the drive loop to do.
#[derive(Debug)]
pub enum Cmd {
    /// open the setup screen: the loop builds the sheet (needs the car)
    OpenSetup,
    /// the pit strategy menu (pits.rs)
    PitMenu,
    /// back to the pits, as Home
    Pits,
    /// put this setup on the car, in the garage
    Apply(Vec<u8>),
    /// save a copy under evoview's setups folder, named
    SaveCopy(Vec<u8>),
    /// load this setup file into the sheet
    Load(std::path::PathBuf),
    /// free roam: drive on from this place (index into `places`)
    Teleport(usize),
    /// free roam: keep where the car is as a place
    SaveSpot,
    Quit,
}

#[derive(Clone, Copy, PartialEq)]
pub enum Nav {
    Up,
    Down,
    Left(bool),
    Right(bool),
    Ok,
    Back,
    PrevTab,
    NextTab,
}

pub struct Pause {
    pub open: bool,
    screen: Screen,
    row: usize,
    tab: usize,
    /// first row shown (the long sections scroll)
    scroll: usize,
    pub sheet: Option<Sheet>,
    /// the setups the Load screen lists
    loads: Vec<(std::path::PathBuf, String)>,
    msg: Option<(String, f32)>,
    pub online: bool,
    pub has_pits: bool,
    /// free roam (no laps, no penalties): the Places screen and saved spots
    pub freeroam: bool,
    /// where Places can put the car: (name, position, heading rad)
    pub places: Vec<(String, glam::Vec3, f32)>,
    /// the graphics settings as the page has them, and whether the loop has
    /// yet to put a change on (`take_graphics`)
    pub gfx: Gfx,
    gfx_new: bool,
}

const MAIN: [&str; 8] = ["Resume", "Car setup", "Graphics", "Places", "Save this spot", "Pit strategy", "Back to the pits", "Quit evoview"];

/// The graphics page's buttons.
const GFX_BUTTONS: [&str; 2] = ["Defaults", "Back"];

/// The setup screen's buttons under the sliders.
const BUTTONS: [&str; 5] = ["Apply in the pits", "Save a copy", "Load a setup", "Undo changes", "Back"];

impl Pause {
    pub fn new(online: bool, has_pits: bool) -> Pause {
        Pause { open: false, screen: Screen::Main, row: 0, tab: 0, scroll: 0, sheet: None, loads: Vec::new(), msg: None, online, has_pits,
                freeroam: false, places: Vec::new(), gfx: gfxset::now(), gfx_new: false }
    }

    /// Whether the world stands still (offline, menu up).
    pub fn freezes(&self) -> bool {
        crate::bench::held() || crate::edit::editing() || self.open && !self.online
    }

    pub fn toggle(&mut self) {
        self.open = !self.open;
        self.screen = Screen::Main;
        self.row = 0;
    }

    pub fn say(&mut self, s: impl Into<String>) {
        let s = s.into();
        println!("menu: {s}");
        self.msg = Some((s, 4.0));
    }

    pub fn tick(&mut self, dt: f32) {
        if let Some(m) = self.msg.as_mut() {
            m.1 -= dt;
            if m.1 <= 0.0 {
                self.msg = None;
            }
        }
    }

    /// The setup screen with this sheet (the loop built it on OpenSetup).
    pub fn show_setup(&mut self, sheet: Sheet) {
        self.sheet = Some(sheet);
        self.screen = Screen::Setup;
        self.row = 0;
        self.tab = 0;
        self.scroll = 0;
    }

    fn main_items(&self) -> Vec<usize> {
        (0..MAIN.len()).filter(|&i| match i {
            3 | 4 => self.freeroam,
            5 | 6 => self.has_pits,
            _ => true,
        }).collect()
    }

    fn sections(&self) -> Vec<Section> {
        self.sheet.as_ref().map_or(Vec::new(), |s| s.sections())
    }

    /// The current section's slider indexes into the sheet.
    fn rows(&self) -> Vec<usize> {
        let secs = self.sections();
        let Some(sec) = secs.get(self.tab.min(secs.len().saturating_sub(1))) else { return Vec::new() };
        self.sheet.as_ref().map_or(Vec::new(), |s| s.sliders.iter().enumerate().filter(|(_, r)| r.section == *sec).map(|(i, _)| i).collect())
    }

    pub fn nav(&mut self, n: Nav) -> Option<Cmd> {
        match self.screen {
            Screen::Main => {
                let items = self.main_items();
                match n {
                    Nav::Up => self.row = (self.row + items.len() - 1) % items.len(),
                    Nav::Down => self.row = (self.row + 1) % items.len(),
                    Nav::Back => self.open = false,
                    Nav::Ok => {
                        return match items[self.row.min(items.len() - 1)] {
                            0 => {
                                self.open = false;
                                None
                            }
                            1 => Some(Cmd::OpenSetup),
                            2 => {
                                self.screen = Screen::Graphics;
                                self.row = 0;
                                None
                            }
                            3 => {
                                if self.places.is_empty() {
                                    self.say("this track has no places yet: Save this spot adds one");
                                } else {
                                    self.screen = Screen::Places;
                                    self.row = 0;
                                    self.scroll = 0;
                                }
                                None
                            }
                            4 => Some(Cmd::SaveSpot),
                            5 => {
                                self.open = false;
                                Some(Cmd::PitMenu)
                            }
                            6 => {
                                self.open = false;
                                Some(Cmd::Pits)
                            }
                            _ => Some(Cmd::Quit),
                        };
                    }
                    _ => {}
                }
                None
            }
            Screen::Setup => {
                let rows = self.rows();
                let n_rows = rows.len() + BUTTONS.len();
                let secs = self.sections().len().max(1);
                match n {
                    Nav::Up => self.row = (self.row + n_rows - 1) % n_rows,
                    Nav::Down => self.row = (self.row + 1) % n_rows,
                    Nav::PrevTab | Nav::NextTab => {
                        self.tab = (self.tab + if n == Nav::NextTab { 1 } else { secs - 1 }) % secs;
                        self.row = 0;
                        self.scroll = 0;
                    }
                    Nav::Left(big) | Nav::Right(big) => {
                        if let (Some(&i), Some(s)) = (rows.get(self.row), self.sheet.as_mut()) {
                            let d = if matches!(n, Nav::Left(_)) { -1.0 } else { 1.0 };
                            s.sliders[i].nudge(d * if big { 10.0 } else { 1.0 });
                        } else if self.row >= rows.len() {
                            // on the buttons the arrows move along them
                            let b = self.row - rows.len();
                            let b = if matches!(n, Nav::Left(_)) { (b + BUTTONS.len() - 1) % BUTTONS.len() } else { (b + 1) % BUTTONS.len() };
                            self.row = rows.len() + b;
                        }
                    }
                    Nav::Back => {
                        self.screen = Screen::Main;
                        self.row = 1;
                    }
                    Nav::Ok => {
                        if self.row < rows.len() {
                            self.row = rows.len();
                            return None;
                        }
                        let sheet = self.sheet.as_mut()?;
                        match self.row - rows.len() {
                            0 => return Some(Cmd::Apply(sheet.encode())),
                            1 => return Some(Cmd::SaveCopy(sheet.encode())),
                            2 => {
                                self.loads = crate::setup::list(&sheet.car_screen);
                                self.screen = Screen::Load;
                                self.row = 0;
                                self.scroll = 0;
                                if self.loads.is_empty() {
                                    self.say("no saved setups for this car yet");
                                    self.screen = Screen::Setup;
                                }
                            }
                            3 => {
                                sheet.reset();
                                self.say("changes undone");
                            }
                            _ => {
                                self.screen = Screen::Main;
                                self.row = 1;
                            }
                        }
                    }
                }
                None
            }
            Screen::Graphics => {
                let n_rows = gfxset::N + GFX_BUTTONS.len();
                let back = |p: &mut Pause| {
                    p.screen = Screen::Main;
                    p.row = 2;
                };
                match n {
                    Nav::Up => self.row = (self.row + n_rows - 1) % n_rows,
                    Nav::Down => self.row = (self.row + 1) % n_rows,
                    Nav::Left(big) | Nav::Right(big) => {
                        let up = matches!(n, Nav::Right(_));
                        if self.row >= gfxset::N {
                            self.row = gfxset::N + (self.row - gfxset::N + 1) % GFX_BUTTONS.len();
                        } else if self.gfx.nudge(self.row, up, big) {
                            self.gfx_new = true;
                        }
                    }
                    Nav::Ok if self.row < gfxset::N => self.row = gfxset::N + 1,
                    Nav::Ok if self.row == gfxset::N => {
                        self.gfx.reset();
                        self.gfx_new = true;
                        self.say("the graphics settings are evoview's own again");
                    }
                    Nav::Ok | Nav::Back => back(self),
                    _ => {}
                }
                None
            }
            Screen::Load => {
                let n_rows = self.loads.len().max(1);
                match n {
                    Nav::Up => self.row = (self.row + n_rows - 1) % n_rows,
                    Nav::Down => self.row = (self.row + 1) % n_rows,
                    Nav::Back | Nav::Left(_) => {
                        self.screen = Screen::Setup;
                        self.row = 0;
                    }
                    Nav::Ok => {
                        let p = self.loads.get(self.row)?.0.clone();
                        self.screen = Screen::Setup;
                        self.row = 0;
                        return Some(Cmd::Load(p));
                    }
                    _ => {}
                }
                None
            }
            Screen::Places => {
                let n_rows = self.places.len().max(1);
                match n {
                    Nav::Up => self.row = (self.row + n_rows - 1) % n_rows,
                    Nav::Down => self.row = (self.row + 1) % n_rows,
                    Nav::Back | Nav::Left(_) => {
                        self.screen = Screen::Main;
                        self.row = 3;
                    }
                    Nav::Ok if self.row < self.places.len() => {
                        self.open = false;
                        self.screen = Screen::Main;
                        return Some(Cmd::Teleport(self.row));
                    }
                    _ => {}
                }
                None
            }
        }
    }

    /// The graphics settings, when they have changed since the last call.
    pub fn take_graphics(&mut self) -> Option<Gfx> {
        std::mem::take(&mut self.gfx_new).then(|| self.gfx.clone())
    }

    /// A click on one of the menu's hotspots.
    pub fn click(&mut self, id: u32) -> Option<Cmd> {
        match id {
            // tabs
            9000..=9099 => {
                self.tab = (id - 9000) as usize;
                self.row = 0;
                self.scroll = 0;
                None
            }
            _ => {
                let (row, part) = ((id / 4) as usize, id % 4);
                self.row = row;
                match part {
                    1 => self.nav(Nav::Left(false)),
                    2 => self.nav(Nav::Right(false)),
                    3 => self.nav(Nav::Ok),
                    _ => None,
                }
            }
        }
    }

    pub fn draw(&mut self, hud: &mut Hud, aspect: f32) {
        if !self.open {
            return;
        }
        // the world behind, dimmed
        hud.rect(0.0, 0.0, 1.0, 1.0, t::hex(0x0b0d11, 0.55));
        match self.screen {
            Screen::Main => self.draw_main(hud, aspect),
            Screen::Setup => self.draw_setup(hud, aspect),
            Screen::Graphics => self.draw_graphics(hud, aspect),
            Screen::Load => {
                let names: Vec<String> = self.loads.iter().map(|l| l.1.clone()).collect();
                self.draw_list(hud, aspect, "Load a setup", "Enter loads it into the sheet · Esc back", &names);
            }
            Screen::Places => {
                let names: Vec<String> = self.places.iter().map(|p| p.0.clone()).collect();
                self.draw_list(hud, aspect, "Places", "Enter drives on from there · Esc back", &names);
            }
        }
        if let Some((m, ttl)) = self.msg.as_ref() {
            let fs = 0.015;
            let a = ttl.min(1.0);
            let w = hud.label_w(m, fs, Weight::Semibold);
            let (bw, bh) = (w + 0.03 / aspect, hud.line_h(fs) + 0.016);
            hud.panel(0.5 - bw * 0.5, 0.9, bw, bh, 6.0, t::panel(0.95 * a), t::line(a));
            hud.label(m, 0.5 - w * 0.5, 0.9 + 0.008, fs, Weight::Semibold, t::fg(a));
        }
    }

    fn draw_main(&self, hud: &mut Hud, aspect: f32) {
        let items = self.main_items();
        let (fs, rh) = (0.02, 0.05);
        let w = 0.34 / aspect;
        let h = 0.1 + items.len() as f32 * rh + 0.03;
        let (x, y0) = (0.5 - w * 0.5, 0.5 - h * 0.5);
        hud.panel(x, y0, w, h, 8.0, t::panel(0.96), t::line(1.0));
        let px = 0.03 / aspect;
        hud.label(if self.online { "Menu" } else { "Paused" }, x + px, y0 + 0.03, fs * 1.4, Weight::Semibold, t::fg(1.0));
        if self.online {
            let s = "Online: the session goes on";
            let sw = hud.label_w(s, fs * 0.65, Weight::Regular);
            hud.label(s, x + w - px - sw, y0 + 0.042, fs * 0.65, Weight::Regular, t::dim(1.0));
        }
        let mut y = y0 + 0.1;
        for (k, &i) in items.iter().enumerate() {
            let sel = k == self.row.min(items.len() - 1);
            if sel {
                hud.round_rect(x + px * 0.5, y, w - px, rh - 0.008, 5.0, t::panel2(1.0));
                hud.round_rect(x + px * 0.5, y, hud.px_x(3.0), rh - 0.008, 1.5, t::accent(1.0));
            }
            hud.label(MAIN[i], x + px, y + (rh - 0.008 - hud.line_h(fs)) * 0.5, fs, if sel { Weight::Semibold } else { Weight::Regular },
                      if sel { t::fg(1.0) } else { t::dim(1.0) });
            hud.hotspot(x, y, w, rh - 0.008, Action::Pause(k as u32 * 4 + 3));
            y += rh;
        }
    }

    fn draw_setup(&mut self, hud: &mut Hud, aspect: f32) {
        let Some(sheet) = self.sheet.as_ref() else { return };
        let secs = sheet.sections();
        let rows = self.rows();
        let (fs, small, rh) = (0.0155, 0.012, 0.036);
        let w = (0.92 / aspect).min(0.62);
        let max_rows = 16usize;
        // keep the selected row in view
        if self.row < rows.len() {
            if self.row < self.scroll {
                self.scroll = self.row;
            } else if self.row >= self.scroll + max_rows {
                self.scroll = self.row + 1 - max_rows;
            }
        }
        let shown = rows.len().min(max_rows);
        let h = 0.075 + 0.05 + shown as f32 * rh + 0.02 + 0.055 + 0.02;
        let (x, y0) = (0.5 - w * 0.5, (0.5 - h * 0.5).max(0.03));
        hud.panel(x, y0, w, h, 8.0, t::panel(0.97), t::line(1.0));
        let px = 0.022 / aspect;
        let (ix, iw) = (x + px, w - px * 2.0);
        let mut y = y0 + 0.02;
        hud.label("Car setup", ix, y, fs * 1.35, Weight::Semibold, t::fg(1.0));
        let src = if sheet.dirty() { format!("{}  ·  changed", sheet.source) } else { sheet.source.clone() };
        let sw = hud.label_w(&src, small, Weight::Regular);
        hud.label(&src, ix + iw - sw, y + 0.008, small, Weight::Regular, if sheet.dirty() { t::gold(1.0) } else { t::dim(1.0) });
        y += 0.055;
        // the section tabs
        let mut tx = ix;
        for (k, s) in secs.iter().enumerate() {
            let name = s.name();
            let tw = hud.label_w(name, fs * 0.9, Weight::Semibold) + 0.02 / aspect;
            let sel = k == self.tab.min(secs.len().saturating_sub(1));
            hud.round_rect(tx, y, tw, 0.034, 5.0, if sel { t::accent(1.0) } else { t::well(1.0) });
            hud.label(name, tx + 0.01 / aspect, y + (0.034 - hud.line_h(fs * 0.9)) * 0.5, fs * 0.9, Weight::Semibold,
                      if sel { t::fg(1.0) } else { t::dim(1.0) });
            hud.hotspot(tx, y, tw, 0.034, Action::Pause(9000 + k as u32));
            tx += tw + 0.006 / aspect;
        }
        let tabs_hint = "Q / E: section";
        let hw = hud.label_w(tabs_hint, small * 0.9, Weight::Regular);
        hud.label(tabs_hint, ix + iw - hw, y + 0.008, small * 0.9, Weight::Regular, t::dim2(1.0));
        y += 0.05;
        // the sliders: group | label | ‹ value bar › | value
        let mut last_group = "";
        for (k, &i) in rows.iter().enumerate().skip(self.scroll).take(max_rows) {
            let s = &sheet.sliders[i];
            let sel = k == self.row;
            let group = if s.group != last_group { s.group } else { "" };
            last_group = s.group;
            if sel {
                hud.round_rect(ix - px * 0.4, y, iw + px * 0.8, rh - 0.004, 4.0, t::panel2(1.0));
                hud.round_rect(ix - px * 0.4, y, hud.px_x(3.0), rh - 0.004, 1.5, t::accent(1.0));
            }
            let ty = y + (rh - 0.004 - hud.line_h(fs * 0.9)) * 0.5;
            hud.label(group, ix + 0.004 / aspect, ty, small, Weight::Semibold, t::dim2(1.0));
            hud.label(&s.label, ix + iw * 0.2, ty, fs * 0.9, if sel { Weight::Semibold } else { Weight::Regular },
                      if sel { t::fg(1.0) } else { t::dim(1.0) });
            // the bar, from the centre for a ± slider
            let (bx, bw) = (ix + iw * 0.47, iw * 0.3);
            let bh = hud.px_y(6.0);
            let by = y + (rh - 0.004) * 0.5 - bh * 0.5;
            hud.round_rect(bx, by, bw, bh, 3.0, t::well(1.0));
            let f = s.frac();
            let fill = if s.changed() { t::gold(1.0) } else if sel { t::accent(1.0) } else { t::dim2(0.9) };
            if s.centred() {
                let (a, b) = if f >= 0.5 { (0.5, f) } else { (f, 0.5) };
                hud.round_rect(bx + bw * a, by, (bw * (b - a)).max(hud.px_x(2.0)), bh, 3.0, fill);
            } else {
                hud.round_rect(bx, by, (bw * f).max(hud.px_x(2.0)), bh, 3.0, fill);
            }
            // ‹ › click targets either side of the bar
            let aw = 0.022 / aspect;
            hud.label("‹", bx - aw * 0.8, ty, fs * 0.9, Weight::Semibold, t::dim(1.0));
            hud.label("›", bx + bw + aw * 0.35, ty, fs * 0.9, Weight::Semibold, t::dim(1.0));
            hud.hotspot(bx - aw, y, aw, rh - 0.004, Action::Pause(k as u32 * 4 + 1));
            hud.hotspot(bx + bw, y, aw, rh - 0.004, Action::Pause(k as u32 * 4 + 2));
            hud.hotspot(ix, y, bx - aw - ix, rh - 0.004, Action::Pause(k as u32 * 4));
            let v = s.shown();
            let vw = hud.label_w(&v, fs * 0.9, Weight::Semibold);
            hud.label(&v, ix + iw - vw, ty, fs * 0.9, Weight::Semibold, if s.changed() { t::gold(1.0) } else { t::fg(1.0) });
            y += rh;
        }
        if rows.len() > max_rows {
            let s = format!("{}-{} of {}", self.scroll + 1, (self.scroll + max_rows).min(rows.len()), rows.len());
            hud.label(&s, ix, y + 0.002, small * 0.9, Weight::Regular, t::dim2(1.0));
        }
        y += 0.02;
        hud.rect(x, hud.snap_y(y), w, hud.px_y(1.0), t::line(1.0));
        y += 0.014;
        // the buttons
        let mut bx = ix;
        for (b, name) in BUTTONS.iter().enumerate() {
            let bw = hud.label_w(name, fs * 0.9, Weight::Semibold) + 0.024 / aspect;
            let sel = self.row == rows.len() + b;
            let primary = b == 0;
            let fill = match (sel, primary) {
                (true, _) => t::accent(1.0),
                (false, true) => t::panel2(1.0),
                _ => t::well(1.0),
            };
            hud.round_rect(bx, y, bw, 0.038, 5.0, fill);
            hud.label(name, bx + 0.012 / aspect, y + (0.038 - hud.line_h(fs * 0.9)) * 0.5, fs * 0.9, Weight::Semibold,
                      if sel || primary { t::fg(1.0) } else { t::dim(1.0) });
            hud.hotspot(bx, y, bw, 0.038, Action::Pause((rows.len() + b) as u32 * 4 + 3));
            bx += bw + 0.008 / aspect;
        }
    }

    fn draw_graphics(&self, hud: &mut Hud, aspect: f32) {
        let (fs, small, rh) = (0.0165, 0.012, 0.043);
        let w = (0.8 / aspect).min(0.6);
        let h = 0.08 + gfxset::N as f32 * rh + 0.045 + 0.075;
        let (x, y0) = (0.5 - w * 0.5, 0.5 - h * 0.5);
        hud.panel(x, y0, w, h, 8.0, t::panel(0.97), t::line(1.0));
        let px = 0.022 / aspect;
        let (ix, iw) = (x + px, w - px * 2.0);
        hud.label("Graphics", ix, y0 + 0.02, fs * 1.3, Weight::Semibold, t::fg(1.0));
        let hint = "Arrows change it, at once  ·  Shift: bigger steps";
        let hw = hud.label_w(hint, small * 0.9, Weight::Regular);
        hud.label(hint, ix + iw - hw, y0 + 0.03, small * 0.9, Weight::Regular, t::dim2(1.0));
        let mut y = y0 + 0.075;
        for i in 0..gfxset::N {
            let (g, sel, on) = (&self.gfx, i == self.row, self.gfx.locked(i).is_none());
            if sel {
                hud.round_rect(ix - px * 0.4, y, iw + px * 0.8, rh - 0.005, 4.0, t::panel2(1.0));
                hud.round_rect(ix - px * 0.4, y, hud.px_x(3.0), rh - 0.005, 1.5, t::accent(1.0));
            }
            let ty = y + (rh - 0.005 - hud.line_h(fs)) * 0.5;
            hud.label(g.label(i), ix + 0.004 / aspect, ty, fs, if sel { Weight::Semibold } else { Weight::Regular }, if sel { t::fg(1.0) } else { t::dim(1.0) });
            let (bx, bw, aw) = (ix + iw * 0.38, iw * 0.36, 0.024 / aspect);
            if on {
                let bh = hud.px_y(6.0);
                let by = y + (rh - 0.005) * 0.5 - bh * 0.5;
                hud.round_rect(bx, by, bw, bh, 3.0, t::well(1.0));
                let fill = if g.changed(i) { t::gold(1.0) } else if sel { t::accent(1.0) } else { t::dim2(0.9) };
                hud.round_rect(bx, by, (bw * g.frac(i)).max(hud.px_x(3.0)), bh, 3.0, fill);
                hud.label("‹", bx - aw * 0.8, ty, fs, Weight::Semibold, t::dim(1.0));
                hud.label("›", bx + bw + aw * 0.35, ty, fs, Weight::Semibold, t::dim(1.0));
                hud.hotspot(bx - aw, y, aw, rh - 0.005, Action::Pause(i as u32 * 4 + 1));
                hud.hotspot(bx + bw, y, aw, rh - 0.005, Action::Pause(i as u32 * 4 + 2));
            }
            hud.hotspot(ix, y, bx - aw - ix, rh - 0.005, Action::Pause(i as u32 * 4));
            let v = g.shown(i);
            let vw = hud.label_w(&v, fs, Weight::Semibold);
            hud.label(&v, ix + iw - vw, ty, fs, Weight::Semibold, if !on { t::dim2(1.0) } else if g.changed(i) { t::gold(1.0) } else { t::fg(1.0) });
            y += rh;
        }
        // what the row does
        if self.row < gfxset::N {
            hud.label(&self.gfx.help(self.row), ix, y + 0.012, small, Weight::Regular, t::dim(1.0));
        }
        y += 0.045;
        hud.rect(x, hud.snap_y(y), w, hud.px_y(1.0), t::line(1.0));
        y += 0.016;
        let mut bx = ix;
        for (b, name) in GFX_BUTTONS.iter().enumerate() {
            let bw = hud.label_w(name, fs * 0.9, Weight::Semibold) + 0.028 / aspect;
            let sel = self.row == gfxset::N + b;
            hud.round_rect(bx, y, bw, 0.038, 5.0, if sel { t::accent(1.0) } else { t::well(1.0) });
            hud.label(name, bx + 0.014 / aspect, y + (0.038 - hud.line_h(fs * 0.9)) * 0.5, fs * 0.9, Weight::Semibold, if sel { t::fg(1.0) } else { t::dim(1.0) });
            hud.hotspot(bx, y, bw, 0.038, Action::Pause((gfxset::N + b) as u32 * 4 + 3));
            bx += bw + 0.008 / aspect;
        }
    }

    fn draw_list(&mut self, hud: &mut Hud, aspect: f32, title: &str, hint: &str, names: &[String]) {
        let (fs, rh) = (0.015, 0.036);
        let w = (0.8 / aspect).min(0.55);
        let max_rows = 16usize;
        if self.row < self.scroll {
            self.scroll = self.row;
        } else if self.row >= self.scroll + max_rows {
            self.scroll = self.row + 1 - max_rows;
        }
        let shown = names.len().min(max_rows);
        let h = 0.08 + shown as f32 * rh + 0.05;
        let (x, y0) = (0.5 - w * 0.5, 0.5 - h * 0.5);
        hud.panel(x, y0, w, h, 8.0, t::panel(0.97), t::line(1.0));
        let px = 0.022 / aspect;
        hud.label(title, x + px, y0 + 0.02, fs * 1.3, Weight::Semibold, t::fg(1.0));
        let hw = hud.label_w(hint, fs * 0.75, Weight::Regular);
        hud.label(hint, x + w - px - hw, y0 + 0.03, fs * 0.75, Weight::Regular, t::dim2(1.0));
        let mut y = y0 + 0.075;
        for (k, name) in names.iter().enumerate().skip(self.scroll).take(max_rows) {
            let sel = k == self.row;
            if sel {
                hud.round_rect(x + px * 0.6, y, w - px * 1.2, rh - 0.004, 4.0, t::panel2(1.0));
                hud.round_rect(x + px * 0.6, y, hud.px_x(3.0), rh - 0.004, 1.5, t::accent(1.0));
            }
            hud.label(name, x + px, y + (rh - 0.004 - hud.line_h(fs)) * 0.5, fs, if sel { Weight::Semibold } else { Weight::Regular },
                      if sel { t::fg(1.0) } else { t::dim(1.0) });
            hud.hotspot(x, y, w, rh - 0.004, Action::Pause(k as u32 * 4 + 3));
            y += rh;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn main_menu_moves_and_closes() {
        let mut p = Pause::new(false, true);
        p.toggle();
        assert!(p.freezes());
        p.nav(Nav::Down);
        assert!(matches!(p.nav(Nav::Ok), Some(Cmd::OpenSetup)));
        p.nav(Nav::Up);
        assert!(p.nav(Nav::Ok).is_none());
        assert!(!p.open);
        // online the world never stops
        let mut o = Pause::new(true, false);
        o.toggle();
        assert!(!o.freezes());
        // no pits, not free roam: Resume, Car setup, Graphics, Quit
        for _ in 0..3 {
            o.nav(Nav::Down);
        }
        assert!(matches!(o.nav(Nav::Ok), Some(Cmd::Quit)));
    }
    #[test]
    fn graphics_page_changes_and_comes_back() {
        let mut p = Pause::new(false, true);
        p.gfx = Gfx::default();
        p.toggle();
        p.nav(Nav::Down);
        p.nav(Nav::Down);
        assert!(p.nav(Nav::Ok).is_none() && p.screen == Screen::Graphics);
        // render scale: at its top, right does nothing, left takes 5 %
        p.nav(Nav::Right(false));
        assert!(p.take_graphics().is_none());
        p.nav(Nav::Left(false));
        assert_eq!(p.take_graphics().map(|g| g.shown(gfxset::SCALE)).as_deref(), Some("95 %"));
        assert!(p.take_graphics().is_none());
        // a click on the third row's right arrow
        p.click(gfxset::CAP as u32 * 4 + 2);
        assert_eq!(p.take_graphics().map(|g| g.cap()), Some(gfxset::Cap::Fps(30.0)));
        // Defaults, then Back: on Graphics in the menu again
        p.click(gfxset::N as u32 * 4 + 3);
        assert_eq!(p.take_graphics(), Some(Gfx::default()));
        p.click((gfxset::N as u32 + 1) * 4 + 3);
        assert!(p.screen == Screen::Main && p.nav(Nav::Ok).is_none() && p.screen == Screen::Graphics);
    }
}
