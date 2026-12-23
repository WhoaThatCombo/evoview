//! The graphics settings of the pause menu (pause.rs), kept in
//! %APPDATA%/evoview/graphics.cfg next to aids.cfg and wheel.cfg.
//!
//! Each has an EVOVIEW_* variable the renderer reads. At the start a saved
//! value goes into its variable when that was not given: one that was given
//! (ACECM's Drive page does) wins. A change in the menu shows at once and is
//! saved; what was given at launch wins again at the next start.
//!
//! Scripted runs (--bench, --drive-test, a shot) take nothing from the file:
//! they would measure the player's settings. EVOVIEW_GFX_SAVED=1: they do.

use std::path::PathBuf;

pub const SCALE: usize = 0;
pub const DETAIL: usize = 1;
pub const CAP: usize = 2;
pub const SHARPEN: usize = 3;
pub const BLUR: usize = 4;
pub const BRIGHT: usize = 5;
pub const N: usize = 6;

/// A row: its key in the file, its variable, its name on the page.
struct Row {
    key: &'static str,
    env: &'static str,
    label: &'static str,
    /// lowest, highest, step and default; the named values run from 0
    span: (i32, i32, i32, i32),
    names: &'static [&'static str],
}

const ROWS: [Row; N] = [
    Row { key: "render_scale", env: "EVOVIEW_RENDER_SCALE", label: "Render scale", span: (50, 100, 5, 100), names: &[] },
    Row { key: "scenery", env: "EVOVIEW_LOD_QUALITY", label: "Scenery detail", span: (0, 3, 1, 1), names: &["Low", "Medium", "High", "Ultra"] },
    Row { key: "frame_cap", env: "EVOVIEW_FPS_CAP", label: "Frame rate", span: (0, 5, 1, 0), names: &["Auto", "30", "60", "90", "120", "No cap"] },
    Row { key: "sharpening", env: "EVOVIEW_SHARPEN", label: "Sharpening", span: (0, 100, 5, 50), names: &[] },
    Row { key: "motion_blur", env: "EVOVIEW_MOTION_BLUR", label: "Motion blur", span: (0, 100, 5, 0), names: &[] },
    Row { key: "brightness", env: "EVOVIEW_BRIGHTNESS", label: "Brightness", span: (50, 150, 5, 100), names: &[] },
];

/// The variables that already say what the frame rate is to be.
const CAP_ENVS: [&str; 4] = ["EVOVIEW_FPS_CAP", "EVOVIEW_MAX_FPS", "EVOVIEW_DRIVE_FPS", "EVOVIEW_NOVSYNC"];

/// The frame rate asked for in the menu (or saved).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cap {
    /// evoview's own pacing
    Auto,
    /// at most this many, in whole refreshes of the screen
    Fps(f32),
    Off,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Gfx {
    v: [i32; N],
    /// what a variable given at launch said, shown as it is until the row is
    /// changed
    given: [Option<String>; N],
    /// DLSS or FSR sets the render scale
    pub upscaler: Option<&'static str>,
    /// the screen's refresh rate (0: not known)
    pub hz: f32,
}

impl Default for Gfx {
    fn default() -> Self {
        Gfx { v: std::array::from_fn(|i| ROWS[i].span.3), given: Default::default(), upscaler: None, hz: 0.0 }
    }
}

/// Row `i`'s value from its variable's text; None: not one the page has.
fn from_env(i: usize, s: &str) -> Option<i32> {
    let s = s.trim();
    let f = s.parse::<f32>().ok();
    let v = match i {
        DETAIL => return ROWS[i].names.iter().position(|n| n.eq_ignore_ascii_case(s)).map(|k| k as i32),
        CAP => match f? {
            x if x <= 0.0 => return Some(5),
            x => return ROWS[i].names.iter().position(|n| n.parse::<f32>().ok() == Some(x)).map(|k| k as i32),
        },
        // the shutter as a share of a 60 Hz frame: half of one is 100 %
        BLUR => f? * 200.0,
        _ => f? * 100.0,
    };
    let (lo, hi, ..) = ROWS[i].span;
    let r = v.round() as i32;
    ((v - r as f32).abs() < 0.01 && (lo..=hi).contains(&r)).then_some(r)
}

impl Gfx {
    pub fn get(&self, i: usize) -> i32 {
        self.v[i]
    }

    /// The text of row `i`'s variable for its value.
    pub fn env_value(&self, i: usize) -> String {
        let v = self.v[i];
        match i {
            DETAIL => ROWS[i].names[v as usize].to_lowercase(),
            CAP => match self.cap() {
                Cap::Auto => "auto".into(),
                Cap::Fps(f) => format!("{f}"),
                Cap::Off => "0".into(),
            },
            BLUR => format!("{}", v as f32 / 200.0),
            _ => format!("{}", v as f32 / 100.0),
        }
    }

    pub fn cap(&self) -> Cap {
        match self.v[CAP] {
            0 => Cap::Auto,
            5 => Cap::Off,
            k => Cap::Fps(ROWS[CAP].names[k as usize].parse().unwrap_or(60.0)),
        }
    }

    /// One step (`big`: two) down or up; whether anything changed.
    pub fn nudge(&mut self, i: usize, up: bool, big: bool) -> bool {
        if self.locked(i).is_some() {
            return false;
        }
        let (lo, hi, step, _) = ROWS[i].span;
        let d = step * if up { 1 } else { -1 } * if big && ROWS[i].names.is_empty() { 2 } else { 1 };
        // (off the grid by a variable's own value: to the next step on it)
        let v = self.v[i];
        let on = lo + (v - lo).div_euclid(step) * step;
        let v2 = if on != v && !up && !big { on } else { on + d };
        let new = v2.clamp(lo, hi);
        let changed = new != v || self.given[i].is_some() && from_env(i, self.given[i].as_deref().unwrap_or("")).is_none();
        if changed {
            self.v[i] = new;
            self.given[i] = None;
        }
        changed
    }

    pub fn reset(&mut self) {
        let d = Gfx::default();
        for i in 0..N {
            if self.locked(i).is_none() {
                self.v[i] = d.v[i];
                self.given[i] = None;
            }
        }
    }

    /// Is row `i` this page's to put on: not what a variable said at launch,
    /// nor the upscaler's?
    pub fn ours(&self, i: usize) -> bool {
        self.given[i].is_none() && self.locked(i).is_none()
    }

    /// Why row `i` cannot be changed here.
    pub fn locked(&self, i: usize) -> Option<&'static str> {
        self.upscaler.filter(|_| i == SCALE)
    }

    pub fn label(&self, i: usize) -> &'static str {
        ROWS[i].label
    }

    pub fn changed(&self, i: usize) -> bool {
        self.v[i] != ROWS[i].span.3 || self.given[i].is_some()
    }

    /// Where the row's bar stands, 0..1.
    pub fn frac(&self, i: usize) -> f32 {
        let (lo, hi, ..) = ROWS[i].span;
        (self.v[i] - lo) as f32 / (hi - lo) as f32
    }

    pub fn shown(&self, i: usize) -> String {
        if let Some(u) = self.locked(i) {
            return u.into();
        }
        if let Some(g) = self.given[i].as_ref().filter(|g| from_env(i, g).is_none()) {
            return g.clone();
        }
        match (ROWS[i].names.get(self.v[i] as usize), i) {
            (Some(n), _) => n.to_string(),
            (None, BLUR | SHARPEN) if self.v[i] == 0 => "Off".into(),
            _ => format!("{} %", self.v[i]),
        }
    }

    /// The line under the page for row `i`.
    pub fn help(&self, i: usize) -> String {
        if let Some(u) = self.locked(i) {
            return format!("{u} sets the render scale: its quality is picked before the start");
        }
        let given = if self.given[i].is_some() { "  ·  given at launch: that value wins at the next start too" } else { "" };
        let s = match i {
            SCALE => "The scene is drawn smaller and scaled up: the biggest saving. The cars' textures are at their sharpest after a restart".to_string(),
            DETAIL => "How far trees, crowds, grass and buildings keep their full shape".into(),
            CAP => match (self.cap(), self.hz) {
                (Cap::Auto, _) => "As many as this PC and screen run evenly".into(),
                (Cap::Fps(f), hz) if hz >= 20.0 => format!("Each frame stays for {} of the screen's {hz:.0} refreshes: {:.0} frames a second", refreshes(hz, f), hz / refreshes(hz, f)),
                (Cap::Fps(f), _) => format!("At most {f:.0} frames a second"),
                (Cap::Off, _) => "As fast as the screen takes them".into(),
            },
            SHARPEN => "Brings out fine detail; high values make grain".into(),
            BLUR => "Smears what moves, as a camera's shutter does".into(),
            _ => "Lifts or lowers the middle tones; black and white stay".into(),
        };
        s + given
    }

    /// `key value` lines; a value given at launch is not the player's.
    fn text(&self, old: &str) -> String {
        let mine = |l: &str| ROWS.iter().any(|r| l.split_whitespace().next() == Some(r.key));
        let mut out: Vec<String> = old.lines().filter(|l| !l.trim().is_empty() && !mine(l)).map(str::to_string).collect();
        for (i, r) in ROWS.iter().enumerate() {
            match self.given[i] {
                Some(_) => out.extend(old.lines().filter(|l| l.split_whitespace().next() == Some(r.key)).map(str::to_string)),
                None => out.push(format!("{} {}", r.key, self.env_value(i))),
            }
        }
        out.join("\n") + "\n"
    }

    /// The saved values, then those of variables given (`env`).
    fn read(text: &str, env: &dyn Fn(&str) -> Option<String>) -> Gfx {
        let mut g = Gfx::default();
        for (i, r) in ROWS.iter().enumerate() {
            let line = text.lines().find_map(|l| l.trim().split_once(char::is_whitespace).filter(|(k, _)| *k == r.key));
            if let Some(v) = line.and_then(|(_, v)| if v.trim() == "auto" { Some(0) } else { from_env(i, v) }) {
                g.v[i] = v;
            }
            let given = match i {
                CAP => CAP_ENVS.iter().find_map(|k| env(k).map(|v| if *k == "EVOVIEW_NOVSYNC" { "0".to_string() } else { v })),
                _ => env(r.env),
            };
            if let Some(s) = given {
                if let Some(v) = from_env(i, &s) {
                    g.v[i] = v;
                }
                g.given[i] = Some(s);
            }
        }
        g
    }

    /// Keep them (graphics.cfg).
    pub fn save(&self) -> std::io::Result<()> {
        let p = path().ok_or_else(|| std::io::Error::other("no APPDATA"))?;
        if let Some(d) = p.parent() {
            std::fs::create_dir_all(d)?;
        }
        let old = std::fs::read_to_string(&p).unwrap_or_default();
        std::fs::write(&p, self.text(&old))
    }

    /// Row `i`'s value into its variable, for what reads that every frame.
    pub fn publish(&self, i: usize) {
        crate::envc::set_var(ROWS[i].env, self.env_value(i));
    }
}

/// Refreshes of a `hz` screen each frame stays for, at most `fps` a second.
pub fn refreshes(hz: f32, fps: f32) -> f32 {
    (hz / fps.max(1.0) - 0.02).ceil().max(1.0)
}

fn path() -> Option<PathBuf> {
    crate::envc::var_os("APPDATA").map(|a| PathBuf::from(a).join("evoview").join("graphics.cfg"))
}

static NOW: std::sync::Mutex<Option<Gfx>> = std::sync::Mutex::new(None);

/// First thing in main: the saved values into the variables not given.
/// Before the upscalers', which set the render scale when nothing else has.
pub fn startup(args: &[String]) {
    let scripted = ["--bench", "--drive-test", "--shot", "--shots", "--ac1-sweep", "--sound-test"].iter().any(|a| args.iter().any(|b| b == a))
        && crate::envc::var("EVOVIEW_GFX_SAVED").map_or(true, |v| v == "0");
    let text = if scripted { String::new() } else { path().and_then(|p| std::fs::read_to_string(p).ok()).unwrap_or_default() };
    let mut g = Gfx::read(&text, &|k| crate::envc::var(k).ok());
    g.upscaler = if crate::dlss::wanted() { Some("DLSS") } else if crate::fsr::wanted() { Some("FSR") } else { None };
    for i in 0..N {
        if g.given[i].is_none() && g.v[i] != ROWS[i].span.3 && g.locked(i).is_none() {
            g.publish(i);
            println!("graphics: {} {} (saved)", ROWS[i].label.to_lowercase(), g.shown(i));
        }
    }
    *NOW.lock().unwrap_or_else(|e| e.into_inner()) = Some(g);
}

/// The settings evoview started with.
pub fn now() -> Gfx {
    NOW.lock().unwrap_or_else(|e| e.into_inner()).clone().unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn saved_values_come_back() {
        let none = |_: &str| None;
        let mut g = Gfx::read("", &none);
        assert_eq!(g, Gfx::default());
        assert!(g.nudge(SCALE, false, false) && g.nudge(SCALE, false, true));
        assert!(g.nudge(DETAIL, true, true) && g.nudge(CAP, true, false) && g.nudge(CAP, true, false));
        assert!(g.nudge(BLUR, true, false) && g.nudge(BRIGHT, true, false));
        assert_eq!((0..N).map(|i| g.shown(i)).collect::<Vec<_>>(), ["85 %", "High", "60", "50 %", "5 %", "105 %"]);
        assert_eq!((0..N).map(|i| g.env_value(i)).collect::<Vec<_>>(), ["0.85", "high", "60", "0.5", "0.025", "1.05"]);
        // a line of somebody else's stays
        let t = g.text("colour_blind 2\nrender_scale 0.5\n");
        assert!(t.starts_with("colour_blind 2\n") && !t.contains("0.5\nrender") && t.matches("render_scale").count() == 1);
        assert_eq!(Gfx::read(&t, &none), g);
        g.reset();
        assert_eq!(g, Gfx::default());
        assert_eq!(Gfx::read(&g.text(""), &none), g);
        // nonsense in the file: the defaults
        assert_eq!(Gfx::read("render_scale 9\nscenery potato\nframe_cap\n", &none), Gfx::default());
    }

    #[test]
    fn what_was_given_at_launch_wins() {
        let env = |k: &str| match k {
            "EVOVIEW_RENDER_SCALE" => Some("0.77".to_string()),
            "EVOVIEW_LOD_QUALITY" => Some("static".into()),
            "EVOVIEW_MAX_FPS" => Some("0".into()),
            _ => None,
        };
        let saved = "render_scale 0.6\nscenery low\nsharpening 0.3\n";
        let mut g = Gfx::read(saved, &env);
        assert_eq!((0..4).map(|i| g.shown(i)).collect::<Vec<_>>(), ["77 %", "static", "No cap", "30 %"]);
        assert!((0..N).filter(|&i| g.ours(i)).eq([SHARPEN, BLUR, BRIGHT]));
        assert!(g.help(SCALE).contains("given at launch") && !g.help(SHARPEN).contains("given"));
        // what the file held for them is kept while they are only given
        let t = g.text(saved);
        assert!(t.contains("render_scale 0.6\n") && t.contains("scenery low\n") && !t.contains("frame_cap"));
        // off the grid: to the next step either way; a value the page has not
        // got gives way to one it has
        assert!(g.nudge(SCALE, true, false));
        assert_eq!(g.shown(SCALE), "80 %");
        assert!(g.ours(SCALE) && !g.ours(DETAIL));
        assert!(g.nudge(DETAIL, false, false));
        assert_eq!(g.shown(DETAIL), "Low");
        assert!(g.text(saved).contains("render_scale 0.8\n"));
    }

    #[test]
    fn ends_and_locks_hold() {
        let mut g = Gfx::default();
        assert!(!g.nudge(SCALE, true, false));
        assert!(!g.nudge(BLUR, false, true));
        g.upscaler = Some("DLSS");
        assert!(!g.nudge(SCALE, false, false));
        assert_eq!(g.shown(SCALE), "DLSS");
        assert_eq!([refreshes(165.0, 60.0), refreshes(165.0, 90.0), refreshes(60.0, 60.0), refreshes(59.94, 60.0), refreshes(60.0, 120.0)], [3.0, 2.0, 1.0, 1.0, 1.0]);
        assert_eq!(refreshes(120.0, 60.0), 2.0);
    }
}
