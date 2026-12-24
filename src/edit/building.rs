//! Build: the map goes to the builder, and from there into the game, with
//! every step told in the editor.

use super::acecm::{Answer, Link};
use super::check::check;
use super::gui::Gui;
use super::ui::GREEN;
use super::view::Editor;
use crate::hud::{theme as t, Weight};
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;

type Asked = Result<Answer, String>;

pub struct Build {
    pub lines: Arc<Mutex<Vec<String>>>,
    child: Option<std::process::Child>,
    /// how the builder ended
    pub ok: Option<bool>,
    pub since: std::time::Instant,
    took: f32,
    pub out: PathBuf,
    /// the map it was made from
    pub of: super::project::State,
    /// what "Check my map" had to say: to mend, to look at
    found: (usize, usize),
    link: Option<Link>,
    /// handing it to ACECM, and what that said
    handing: Option<JoinHandle<Asked>>,
    pub handed: Option<Asked>,
    /// "Drive it in EVO" was pressed
    starting: Option<JoinHandle<Asked>>,
    pub started: Option<Asked>,
}

/// " 42 % Laying the roads" -> 0.42 and the words.
pub fn progress(l: &str) -> Option<(f32, &str)> {
    let (n, what) = l.trim_start().split_once(" % ")?;
    Some((n.trim().parse::<f32>().ok().filter(|n| (0.0..=100.0).contains(n))? / 100.0, what.trim()))
}

impl Build {
    /// Something is still going on.
    pub fn busy(&self) -> bool {
        self.ok.is_none() || self.handing.is_some() || self.starting.is_some()
    }

    /// How far the build is; None when it is over.
    pub fn part(&self) -> Option<f32> {
        (self.ok.is_none() || self.handing.is_some()).then(|| self.share())
    }

    pub fn share(&self) -> f32 {
        self.lines.lock().unwrap().iter().rev().find_map(|l| progress(l).map(|p| p.0)).unwrap_or(0.0)
    }

    fn stage(&self) -> String {
        self.lines.lock().unwrap().iter().rev().find_map(|l| progress(l).map(|p| p.1.to_string())).unwrap_or_else(|| "Starting the builder".into())
    }
}

/// The builder's words that matter to a map maker: its notes.
fn notes(lines: &[String]) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    let mut steps = 0;
    for l in lines.iter().filter_map(|l| l.strip_prefix("note: ")) {
        // (the same thing at ten places is one thing)
        if l.starts_with("a step of") {
            steps += 1;
            if steps > 1 {
                continue;
            }
        }
        let mut c = l.chars();
        out.push(c.next().map_or(String::new(), |f| f.to_uppercase().chain(c).collect()));
    }
    if steps > 1 {
        out.push(format!("... and {} more such steps", steps - 1));
    }
    out
}

impl Editor {
    pub fn start_build(&mut self) {
        if self.build.as_ref().is_some_and(|b| b.busy()) {
            return;
        }
        if self.c.locked {
            return self.c.warn("This is one of the game's own tracks: it can be looked at and measured, not built from");
        }
        if let Err(e) = self.c.save() {
            return self.c.warn(e);
        }
        self.pic_due();
        self.ui.build_open = true;
        (self.ui.check, self.ui.before_build) = (None, false);
        self.steps.built = true;
        let found = check(&self.c);
        let bad = found.iter().filter(|f| f.bad).count();
        let lines = Arc::new(Mutex::new(Vec::new()));
        let out = crate::envc::var_os("EVOVIEW_MAP_OUT").map(PathBuf::from).unwrap_or_else(|| self.c.dir.join("build"));
        let mut b = Build {
            lines: lines.clone(), child: None, ok: None, since: std::time::Instant::now(), took: 0.0, out: out.clone(), of: self.c.s.clone(), found: (bad, found.len() - bad),
            link: Link::from_env(), handing: None, handed: None, starting: None, started: None,
        };
        let Some(exe) = crate::envc::var_os("EVOVIEW_MAP_BUILDER") else {
            lines.lock().unwrap().push("error: The map builder is not set up. Start the editor from ACECM, or set EVOVIEW_MAP_BUILDER to aceconv.exe.".into());
            b.ok = Some(false);
            self.build = Some(b);
            return;
        };
        let mut cmd = std::process::Command::new(&exe);
        cmd.args(["map", "build"]).arg(&self.c.dir).arg(&out).stdin(std::process::Stdio::null()).stdout(std::process::Stdio::piped()).stderr(std::process::Stdio::piped());
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            // no console window, and the editor goes before it
            cmd.creation_flags(0x0800_0000 | 0x0000_4000);
        }
        match cmd.spawn() {
            Ok(mut c) => {
                fn read(r: Option<impl std::io::Read + Send + 'static>, to: Arc<Mutex<Vec<String>>>) {
                    if let Some(r) = r {
                        std::thread::spawn(move || {
                            use std::io::BufRead;
                            for l in std::io::BufReader::new(r).lines().map_while(Result::ok) {
                                // (a progress line rewrites itself)
                                let l = l.rsplit('\r').next().unwrap_or("").to_string();
                                to.lock().unwrap().push(l);
                            }
                        });
                    }
                }
                read(c.stdout.take(), lines.clone());
                read(c.stderr.take(), lines);
                b.child = Some(c);
            }
            Err(e) => {
                lines.lock().unwrap().push(format!("error: {} could not be started: {e}", exe.to_string_lossy()));
                b.ok = Some(false);
            }
        }
        self.build = Some(b);
    }

    pub fn watch_build(&mut self) {
        let (id, name, dir) = (self.c.s.meta_str("id").to_string(), self.c.s.meta_str("name").to_string(), self.c.dir.clone());
        let Some(b) = self.build.as_mut() else { return };
        let mut said: Option<(String, bool)> = None;
        if b.ok.is_none() {
            if let Some(Ok(Some(st))) = b.child.as_mut().map(|c| c.try_wait()) {
                b.ok = Some(st.success());
                b.took = b.since.elapsed().as_secs_f32();
                println!("edit: the builder ended: {st}");
                if !st.success() {
                    said = Some(("The track could not be built: see the list".into(), true));
                } else if let Some(k) = b.link.clone() {
                    let built = b.out.join(&id);
                    b.handing = Some(std::thread::spawn(move || k.built(&id, &name, &dir, &built)));
                } else {
                    said = Some(("The track is built".into(), false));
                }
            }
        }
        if b.handing.as_ref().is_some_and(|j| j.is_finished()) {
            let a = b.handing.take().unwrap().join().unwrap_or_else(|_| Err("ACECM could not be asked".into()));
            println!("edit: ACECM: {a:?}");
            said = Some(match &a {
                Ok(a) if a.game => ("The track is in the game: load it there and it is the new one".into(), false),
                Ok(_) => ("The track is in the game".into(), false),
                Err(e) => (e.clone(), true),
            });
            b.handed = Some(a);
        }
        if b.starting.as_ref().is_some_and(|j| j.is_finished()) {
            let a = b.starting.take().unwrap().join().unwrap_or_else(|_| Err("ACECM could not be asked".into()));
            said = Some(match &a {
                Ok(a) => (if a.message.is_empty() { "EVO starts with your track".into() } else { a.message.clone() }, false),
                Err(e) => (e.clone(), true),
            });
            // (the game is to be seen, not this window)
            self.lower = a.is_ok();
            b.started = Some(a);
        }
        match said {
            Some((m, false)) => self.c.say(m),
            Some((m, true)) => self.c.warn(m),
            None => {}
        }
    }

    pub fn stop_build(&mut self) {
        if let Some(b) = self.build.as_mut().filter(|b| b.ok.is_none()) {
            if let Some(c) = b.child.as_mut() {
                let _ = c.kill();
                let _ = c.wait();
            }
            b.ok = Some(false);
            b.lines.lock().unwrap().push("Stopped".into());
        }
    }

    pub fn drive_in_evo(&mut self) {
        let id = self.c.s.meta_str("id").to_string();
        if let Some(b) = self.build.as_mut().filter(|b| b.starting.is_none()) {
            if let Some(k) = b.link.clone() {
                super::acecm::may_come_forward();
                b.starting = Some(std::thread::spawn(move || k.drive(&id)));
            }
        }
    }

    pub fn build_box(&mut self, g: &mut Gui) {
        let s = g.s;
        let r = [246.0 * s, g.hh - 330.0 * s, g.w - 246.0 * s - 318.0 * s, 288.0 * s];
        g.panel(r, 8.0);
        let Some(b) = &self.build else {
            self.ui.build_open = false;
            return;
        };
        let lines = b.lines.lock().unwrap().clone();
        let bad = |l: &str| { let l = l.to_lowercase(); l.contains("error") || l.contains("could not") || l.contains("missing argument") || l == "stopped" };
        let done = b.ok == Some(true) && b.handing.is_none();
        let failed = b.ok == Some(false) || matches!(b.handed, Some(Err(_)));
        let title = if failed { "Not finished".to_string() } else if done { format!("Ready in {:.0} s", b.took) } else { format!("Building... {:.0} s", b.since.elapsed().as_secs_f32()) };
        g.text(&title, r[0] + 16.0 * s, r[1] + 10.0 * s, 15.5, Weight::Semibold, if failed { t::red(1.0) } else if done { t::ok(1.0) } else { t::fg(1.0) });
        // ---- the buttons
        let (mut stop, mut shut, mut drive, mut more) = (false, false, false, false);
        let mut bx = r[0] + r[2] - 12.0 * s;
        let mut put = |w: f32| { bx -= w * s; let q = [bx, r[1] + 8.0 * s, w * s, 27.0 * s]; bx -= 6.0 * s; q };
        if b.ok.is_none() { stop = g.button(put(76.0), "Stop", None, false) }
        shut |= g.button(put(76.0), if b.ok.is_none() { "Hide" } else { "Close" }, None, false);
        more |= g.button(put(84.0), "Details", None, self.ui.build_details);
        if done && !failed && b.link.is_some() {
            let q = put(170.0);
            drive = g.big_button(q, if b.starting.is_some() { "Starting EVO..." } else { "Drive it in EVO" }, '\u{E768}', GREEN);
            g.tip(q, "Starts the game with this track, or tells you what to press when it is open");
        }
        let (x, top) = (r[0] + 16.0 * s, r[1] + 46.0 * s);
        if self.ui.build_details {
            // everything the builder said (its indented lines are figures for
            // whoever works on it)
            let n = ((r[3] - 58.0 * s) / (17.0 * s)) as usize;
            let list: Vec<&String> = lines.iter().filter(|l| !l.starts_with("  ") || progress(l).is_some() || bad(l)).collect();
            for (i, l) in list.iter().skip(list.len().saturating_sub(n)).enumerate() {
                let c = if bad(l) { t::red(1.0) } else if l.starts_with("note:") { t::gold(1.0) } else { t::label(1.0) };
                g.line(l, [x, top + i as f32 * 17.0 * s, r[2] - 32.0 * s, 17.0 * s], 12.0, Weight::Regular, c);
            }
        } else {
            // ---- the steps: 0 to come, 1 now, 2 done, 3 went wrong
            let found = match b.found { (0, 0) => "nothing to complain about".to_string(), (0, n) => format!("{n} thing{} only worth a look", if n == 1 { "" } else { "s" }), (n, _) => format!("{n} thing{} to mend, built all the same", if n == 1 { "" } else { "s" }) };
            let made = match b.ok { None => b.stage(), Some(true) => { let km = self.c.world.curves.iter().map(|c| c.len).sum::<f32>() / 1000.0; format!("{km:.1} km of road, {} things and places", self.c.s.objects.len()) } Some(false) => lines.iter().rev().find(|l| bad(l)).cloned().unwrap_or_else(|| "the builder stopped without a word".into()) };
            let into = match (&b.handed, &b.link) {
                (Some(Ok(a)), _) if !a.message.is_empty() => a.message.clone(),
                (Some(Ok(a)), _) => if a.game { "the game is open: it reads the new track the next time you load it" } else { "it is in the list of tracks" }.to_string(),
                (Some(Err(e)), _) => e.clone(),
                (None, Some(_)) => if b.handing.is_some() { "ACECM puts it there" } else { "goes in by itself when it is built" }.to_string(),
                (None, None) => format!("lies in {}", b.out.display()),
            };
            let steps = [
                ("Saved", "with a copy of the version before".to_string(), 2),
                ("Checked", found, 2),
                (if b.ok == Some(true) { "Built" } else { "Building" }, made, match b.ok { None => 1, Some(true) => 2, Some(false) => 3 }),
                (if b.link.is_some() { "In the game" } else { "Finished track" }, into, match (&b.handed, b.ok) { (Some(Err(_)), _) => 3, (Some(_), _) => 2, (None, Some(true)) => if b.handing.is_some() { 1 } else { 2 }, _ => 0 }),
            ];
            let steps = steps.into_iter().chain(b.started.as_ref().map(|a| match a {
                Ok(a) => ("EVO", if a.message.is_empty() { "starts with your track".to_string() } else { a.message.clone() }, 2),
                Err(e) => ("EVO", e.clone(), 3),
            })).collect::<Vec<_>>();
            let mut y = top;
            for (name, what, state) in &steps {
                let (icon, c) = match state { 0 => ('\u{EA3A}', t::dim2(1.0)), 1 => ('\u{E72A}', t::accent(1.0)), 2 => ('\u{E73E}', t::ok(1.0)), _ => ('\u{E711}', t::red(1.0)) };
                g.icon(icon, [x, y, 20.0 * s, 22.0 * s], 13.0, c);
                g.line(name, [x + 28.0 * s, y, 110.0 * s, 22.0 * s], 13.0, Weight::Semibold, if *state == 0 { t::dim(1.0) } else { t::fg(1.0) });
                g.line(what, [x + 142.0 * s, y, r[2] - 170.0 * s, 22.0 * s], 12.5, Weight::Regular, if *state == 3 { t::red(1.0) } else { t::label(if *state == 0 { 0.6 } else { 1.0 }) });
                y += 24.0 * s;
                if *state == 1 && b.ok.is_none() {
                    let q = [x + 142.0 * s, y + 1.0 * s, r[2] - 174.0 * s, 6.0 * s];
                    g.round(q, 3.0, t::hex(0x2a313c, 1.0));
                    g.round([q[0], q[1], q[2] * b.share().max(0.02), q[3]], 3.0, t::accent(1.0));
                    y += 13.0 * s;
                }
            }
            // ---- what it wants to be known
            let list = notes(&lines);
            if !list.is_empty() {
                y += 6.0 * s;
                g.title(x, y, "Good to know");
                y += 19.0 * s;
                let room = ((r[1] + r[3] - y - 6.0 * s) / (18.0 * s)).max(0.0) as usize;
                for (i, l) in list.iter().take(room).enumerate() {
                    let last = i + 1 == room && list.len() > room;
                    let l = if last { format!("... and {} more, see Details", list.len() - i) } else { l.clone() };
                    g.line(&l, [x + 28.0 * s, y, r[2] - 60.0 * s, 18.0 * s], 12.0, Weight::Regular, t::label(1.0));
                    y += 18.0 * s;
                }
            }
        }
        if more {
            self.ui.build_details = !self.ui.build_details;
        }
        if stop {
            self.stop_build();
        }
        if shut {
            self.ui.build_open = false;
        }
        if drive {
            self.drive_in_evo();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_builders_words() {
        assert_eq!(progress(" 42 % Laying the roads"), Some((0.42, "Laying the roads")));
        assert_eq!(progress("100 % Done"), Some((1.0, "Done")));
        assert!(progress("racing line 2859 m (closed), 100 % on the ground").is_none());
        let l: Vec<String> = ["note: a pit lane is laid out", "x", "note: a step of 0.6 m at 1, 2, 3", "note: a step of 0.7 m at 1, 2, 4", "note: a step of 0.7 m at 1, 2, 4"].map(String::from).to_vec();
        assert_eq!(notes(&l), ["A pit lane is laid out", "A step of 0.6 m at 1, 2, 3", "... and 2 more such steps"]);
    }
}
