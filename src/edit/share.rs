//! Sharing a map: the built track through ACECM, the project as one file
//! (packed.rs); and opening one that somebody sent.

use super::acecm::{Answer, Link};
use super::gui::Gui;
use super::packed::{self, Head};
use super::ui::GREEN;
use super::view::{Ask, Editor};
use crate::hud::{theme as t, Weight};
use std::path::{Path, PathBuf};
use std::thread::JoinHandle;

/// What was packed, or why not: the words, the file.
type Done = Result<(String, Option<PathBuf>), String>;

#[derive(Default)]
pub struct Share {
    job: Option<JoinHandle<Option<Done>>>,
    done: Option<Done>,
    /// the track is packed as soon as it is built
    pub then: bool,
}

impl Share {
    pub fn busy(&self) -> bool {
        self.job.is_some()
    }
}

impl Editor {
    pub fn share(&mut self) {
        self.share.done = None;
        self.ask = Some(Ask::Share);
        self.wake();
    }

    /// The finished track is the map as it is now.
    fn built_as_it_is(&self) -> bool {
        self.build.as_ref().is_some_and(|b| b.ok == Some(true) && b.of.same(&self.c.s))
    }

    /// The built track as one file, by ACECM; built first when it is not.
    pub fn share_track(&mut self) {
        // (a track made from one of the game's holds files of the game's)
        if self.c.locked {
            return self.c.warn("This map is made from one of the game's own tracks: share the project, it holds only your changes");
        }
        let Some(k) = Link::from_env() else { return self.c.warn("Start the editor from ACECM to pack a track") };
        if !self.built_as_it_is() {
            self.share.then = true;
            self.ask = None;
            return self.start_build();
        }
        let (id, name) = (self.c.s.meta_str("id").to_string(), self.c.s.meta_str("name").to_string());
        let dir = self.build.as_ref().map(|b| b.out.join(&id)).unwrap_or_default();
        self.ask = Some(Ask::Share);
        self.share.job = Some(std::thread::spawn(move || Some(k.share(&id, &name, &dir).map(|a: Answer| {
            (if a.message.is_empty() { "The track is packed. Send the file, or put it where people can get it.".into() } else { a.message }, a.file)
        }))));
        self.wake();
    }

    /// The project as one file; `to`: there, else the person is asked.
    pub fn share_project(&mut self, to: Option<PathBuf>) {
        self.pic_due();
        let (b, left) = match packed::pack(&self.c) {
            Ok(x) => x,
            Err(e) => { self.share.done = Some(Err(e)); return }
        };
        let name = format!("{}.{}", super::project::clean_id(self.c.s.meta_str("name")), packed::EXT);
        self.share.job = Some(std::thread::spawn(move || {
            let to = match to { Some(t) => t, None => super::bring::save_as(&name, packed::EXT)? };
            Some(std::fs::write(&to, &b).map_err(|e| format!("The file could not be written: {e}")).map(|_| {
                let mut m = format!("The map is packed ({}). Dropped on the editor's window, or on ACECM's, it opens.", if b.len() < 1_000_000 { format!("{} KB", b.len().div_ceil(1000)) } else { format!("{:.1} MB", b.len() as f32 / 1e6) });
                if !left.is_empty() {
                    m += &format!(" Left out, as they are no shapes or pictures: {}.", left.join(", "));
                }
                (m, Some(to))
            }))
        }));
        self.wake();
    }

    pub fn share_step(&mut self) {
        // the build it waited for
        if self.share.then && self.build.as_ref().is_some_and(|b| !b.busy()) {
            self.share.then = false;
            if self.built_as_it_is() {
                self.share_track();
            }
        }
        if self.share.job.is_some() {
            self.wake();
        }
        if self.share.job.as_ref().is_some_and(|j| j.is_finished()) {
            // (None: the window for the name was closed)
            let d = self.share.job.take().unwrap().join().unwrap_or_else(|_| Some(Err("It could not be packed".into())));
            println!("edit: packed: {d:?}");
            if d.is_some() {
                self.share.done = d;
            }
        }
    }

    pub fn share_box(&mut self, g: &mut Gui) {
        let s = g.s;
        let r = [(g.w - 620.0 * s) * 0.5, g.hh * 0.24, 620.0 * s, 330.0 * s];
        g.panel(r, 10.0);
        let (x, w) = (r[0] + 24.0 * s, r[2] - 48.0 * s);
        g.text("Share this map", x, r[1] + 18.0 * s, 18.0, Weight::Semibold, t::fg(1.0));
        let (link, busy) = (Link::from_env().is_some(), self.share.busy());
        let mut y = r[1] + 58.0 * s;
        let rows = [
            ("The track, to drive", if self.c.locked { "Not for a map made from one of the game's own tracks, as it would hold the game's files. Share the project below: whoever opens and builds it gets the same track." } else if link { "One .acemod file. Whoever has ACECM drops it on ACECM's window and drives." } else { "One .acemod file, made by ACECM: start the editor from there." }, if self.built_as_it_is() { "Pack the track" } else { "Build and pack" }, link && !self.c.locked),
            ("The project, to change", "One .acemap file for this editor: your map with your own shapes. Nothing of the game's files and no folder names of your PC are in it.", "Pack the project", true),
        ];
        let mut go = None;
        for (i, (name, about, what, can)) in rows.iter().enumerate() {
            let q = [x, y, w, 74.0 * s];
            g.round(q, 7.0, t::hex(0x242932, 1.0));
            g.text(name, x + 14.0 * s, y + 9.0 * s, 14.0, Weight::Semibold, t::fg(if *can { 1.0 } else { 0.6 }));
            g.wrap(about, x + 14.0 * s, y + 30.0 * s, w - 190.0 * s, 11.5, t::label(1.0));
            if *can && !busy && g.big_button([x + w - 162.0 * s, y + 19.0 * s, 148.0 * s, 36.0 * s], what, '\u{E72D}', if i == 0 { GREEN } else { t::hex(0x3a5f8a, 1.0) }) {
                go = Some(i);
            }
            y += 82.0 * s;
        }
        let mut show = None;
        if busy {
            g.text("Packing...", x, y + 6.0 * s, 13.0, Weight::Regular, t::label(1.0));
        }
        match &self.share.done {
            Some(Ok((m, f))) if !busy => {
                g.wrap(m, x, y + 4.0 * s, w, 12.5, t::ok(1.0));
                if f.is_some() && g.button([x, r[1] + r[3] - 46.0 * s, 150.0 * s, 32.0 * s], "Show the file", Some('\u{E838}'), false) {
                    show = f.clone();
                }
            }
            Some(Err(e)) if !busy => { g.wrap(e, x, y + 4.0 * s, w, 12.5, t::red(1.0)); }
            _ => {}
        }
        if g.button([r[0] + r[2] - 24.0 * s - 90.0 * s, r[1] + r[3] - 46.0 * s, 90.0 * s, 32.0 * s], "Close", None, false) {
            self.ask = None;
        }
        match go {
            Some(0) => self.share_track(),
            Some(_) => self.share_project(None),
            None => {}
        }
        if let Some(f) = show {
            show_file(&f);
        }
    }

    // ------------------------------------------------- a map somebody sent --

    /// A packed map was dropped on the window: what is it?
    pub fn coming_file(&mut self, f: PathBuf) {
        match packed::look(&f) {
            Ok(h) => {
                self.coming = Some(h);
                self.ask = Some(Ask::Coming);
            }
            Err(e) => self.c.warn(e),
        }
        self.wake();
    }

    pub fn coming_box(&mut self, g: &mut Gui) {
        let Some(h) = self.coming.clone() else { self.ask = None; return };
        let s = g.s;
        let there = h.base.as_ref().map_or(true, |b| self.figs.pkg.as_ref().is_some_and(|p| crate::laps::Src::open(p, b).is_some()));
        let r = [(g.w - 520.0 * s) * 0.5, g.hh * 0.32, 520.0 * s, 212.0 * s];
        g.panel(r, 10.0);
        let (x, w) = (r[0] + 24.0 * s, r[2] - 48.0 * s);
        g.line(if h.name.trim().is_empty() { "A map" } else { &h.name }, [x, r[1] + 16.0 * s, w, 26.0 * s], 18.0, Weight::Semibold, t::fg(1.0));
        let by = if h.author.trim().is_empty() { String::new() } else { format!("by {}: ", h.author) };
        g.line(&format!("{by}{} road{}, {} thing{}", h.roads, if h.roads == 1 { "" } else { "s" }, h.things, if h.things == 1 { "" } else { "s" }), [x, r[1] + 44.0 * s, w, 20.0 * s], 12.5, Weight::Regular, t::label(1.0));
        let y = r[1] + 70.0 * s;
        match &h.base {
            Some(b) if !there => { g.wrap(&format!("It is based on the track {b}, which is not installed on this PC. Install that first."), x, y, w, 12.5, t::red(1.0)); }
            _ => { g.wrap(if h.about.is_empty() { "It becomes a map of your own, beside the one that is open." } else { &h.about }, x, y, w, 12.5, t::label(1.0)); }
        }
        let names: &[&str] = if !there { &["Back"] } else if self.c.unsaved() { &["Save this map and open it", "Open it, do not save", "Back"] } else { &["Open it", "Back"] };
        let mut at = x;
        for n in names {
            let b = g.text_w(n, 12.5, Weight::Semibold) + 34.0 * s;
            if g.button([at, r[1] + r[3] - 50.0 * s, b, 32.0 * s], n, None, *n == names[0] && there) {
                (self.ask, self.coming) = (None, None);
                if n.starts_with("Save") {
                    self.save();
                }
                if *n != "Back" && !(n.starts_with("Save") && self.c.unsaved()) {
                    self.open_packed(&h);
                }
            }
            at += b + 8.0 * s;
        }
    }

    /// Unpacks it beside the map that is open, and starts the editor with it.
    fn open_packed(&mut self, h: &Head) {
        let into = self.c.dir.parent().map(Path::to_path_buf).unwrap_or_default();
        let made = packed::open(&h.file, &into).and_then(|d| {
            println!("edit: {} opens in {}", h.file.display(), d.display());
            if self.scripted() { Ok(()) } else { start_with(&d) }
        });
        match made {
            Ok(()) => {
                if self.c.unsaved() {
                    super::project::put_aside(Some(&self.c.s), &self.c.dir);
                }
                self.leave();
            }
            Err(e) => self.c.warn(e),
        }
    }
}

/// This very program with another map.
fn start_with(dir: &Path) -> Result<(), String> {
    start(dir, None)
}

/// This very program with the same map, another car, and the view as it is.
pub fn start_again(dir: &Path, car: &str, view: &str) -> Result<(), String> {
    start(dir, Some((car, view)))
}

fn start(dir: &Path, again: Option<(&str, &str)>) -> Result<(), String> {
    let mut args: Vec<std::ffi::OsString> = Vec::new();
    let mut it = std::env::args_os().skip(1);
    while let Some(a) = it.next() {
        match a.to_str() {
            Some("--edit") => { it.next(); args.extend(["--edit".into(), dir.as_os_str().to_owned()]); }
            Some("--edit-new" | "--edit-name") => { it.next(); }
            Some("--drive-car") if again.is_some() => { it.next(); }
            _ => args.push(a),
        }
    }
    let exe = std::env::current_exe().map_err(|e| e.to_string())?;
    let mut c = std::process::Command::new(exe);
    c.args(args);
    if let Some((car, view)) = again {
        c.args(["--drive-car", car]).env(super::cars::AGAIN, view);
    }
    c.spawn().map(|_| ()).map_err(|e| format!("The editor could not be started again: {e}"))
}

/// The file in its folder, in Windows' own window.
fn show_file(f: &Path) {
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        // (explorer takes the name only like this)
        let _ = std::process::Command::new("explorer.exe").raw_arg(format!("/select,\"{}\"", f.display())).spawn();
    }
    #[cfg(not(windows))]
    let _ = f;
}

/// Where maps that are opened from a file go: ACECM's folder for them, else
/// beside the file.
pub fn home(file: &Path) -> PathBuf {
    crate::envc::var_os("EVOVIEW_MAP_PROJECTS").map(PathBuf::from).or_else(|| Some(file.parent()?.join("evoview maps"))).unwrap_or_default()
}
