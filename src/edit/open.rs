//! `evoview <content.kspkg> --edit <project folder>`: opens (or makes) a
//! map and hands it to the drive on a track, which the editor lives in.
//!
//!     --edit-new <template | a track's folder>   makes the project when it is not there
//!     --edit-name <name>       its name then (else the folder's)
//!     --edit-script <file>     runs commands (script.rs, view.rs) unseen, then ends:
//!                              exit code 1 when one failed; --size WxH the pictures' size
//!     --edit-make <file>       runs commands of script.rs without a window, saves, ends
//!     --drive-car <car>        the car Test drives

use super::project::{self, State};
use super::view::{Ask, Editor};
use super::{base, templates, Core, ON};
use crate::load::Loaded;
use crate::track::TrackEnv;
use std::path::{Path, PathBuf};
use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex};

/// The track name a map from nothing is loaded under (load.rs load_track_any).
pub const NEW: &str = "edit:new";

struct Given(Box<Editor>);
// SAFETY: made and taken on the main thread; it only passes through here
unsafe impl Send for Given {}
static GIVEN: Mutex<Option<Given>> = Mutex::new(None);

/// The editor for render::run (main.rs drive_on_track).
pub fn take() -> Option<Box<Editor>> {
    GIVEN.lock().unwrap().take().map(|g| g.0)
}

fn fail(e: impl std::fmt::Display) -> ! {
    eprintln!("edit: {e}");
    crate::outpipe::exit(1);
}

/// A word to somebody who double clicked a file and sees no window.
fn tell(m: &str) {
    #[cfg(windows)]
    {
        #[link(name = "user32")]
        extern "system" {
            fn MessageBoxW(owner: isize, text: *const u16, title: *const u16, kind: u32) -> i32;
        }
        let wide = |s: &str| s.encode_utf16().chain([0]).collect::<Vec<u16>>();
        let (m, title) = (wide(m), wide("evoview"));
        // SAFETY: both strings end in 0 and outlive the call
        unsafe { MessageBoxW(0, m.as_ptr(), title.as_ptr(), 0x30) };
    }
    #[cfg(not(windows))]
    let _ = m;
}

fn make(pkg: &Path, dir: &Path, what: &str, name: &str) -> Result<Core, String> {
    let id = project::clean_id(&dir.file_name().map_or("my_map".into(), |n| n.to_string_lossy().into_owned()));
    // (the builder's names for them)
    let what = match what { "small_circuit" => "circuit", "drift_lot" => "drift", w => w };
    let known = |t: &str| templates::TEMPLATES.iter().any(|k| k.0 == t) || t == "new";
    let mut c = if known(what) {
        templates::make(what, dir.to_path_buf(), &id, name)?
    } else {
        if crate::laps::Src::open(pkg, what).is_none() {
            // one only the builder has (a city block)
            if let Some(exe) = crate::envc::var_os("EVOVIEW_MAP_BUILDER") {
                let ok = std::process::Command::new(exe).args(["map", "new"]).arg(dir).args(["--name", name, "--template", what]).status().is_ok_and(|s| s.success());
                if ok && dir.join("map.json").is_file() {
                    return Ok(Core::new(dir.to_path_buf(), project::load(dir)?));
                }
            }
            return Err(format!("{what:?} is neither a template ({}) nor an installed track", templates::TEMPLATES.iter().map(|t| t.0).collect::<Vec<_>>().join(", ")));
        }
        Core::new(dir.to_path_buf(), State::blank(&id, name, Some(what)))
    };
    c.save()?;
    println!("edit: made {} from {what}", dir.display());
    Ok(c)
}

/// `--edit-make <script>`: runs script.rs commands on a project, saves it and
/// ends. No window, no game files: how ACECM makes a map of a real place.
/// One line for each command; exit code 1 and the reason when one failed.
pub fn unseen(dir: &str, script: &str) {
    let dir = PathBuf::from(dir);
    let text = std::fs::read_to_string(script).unwrap_or_else(|e| fail(format!("{script}: {e}")));
    let Some(_held) = project::hold(&dir) else { fail("this map is open in the editor") };
    let mut c = project::load(&dir).map(|s| Core::new(dir.clone(), s)).unwrap_or_else(|e| fail(e));
    for l in text.lines().map(str::trim).filter(|l| !l.is_empty()) {
        match super::script::run(&mut c, l) {
            Some(Ok(m)) => println!("made: {m}"),
            Some(Err(e)) => fail(e),
            None => fail(format!("{l}: no such command")),
        }
    }
    c.save().unwrap_or_else(|e| fail(e));
}

pub fn run(pkg: &PathBuf, base_pkg: Option<&Path>, dir: &str, flag: &dyn Fn(&str) -> Option<String>) {
    let dir = PathBuf::from(dir);
    // a packed map becomes a project of one's own first
    let dir = if dir.extension().is_some_and(|e| e.eq_ignore_ascii_case(super::packed::EXT)) {
        super::packed::open(&dir, &super::share::home(&dir)).unwrap_or_else(|e| {
            if flag("--edit-script").is_none() {
                tell(&format!("{} could not be opened.\n\n{e}", dir.file_name().unwrap_or_default().to_string_lossy()));
            }
            fail(e)
        })
    } else { dir };
    // (map.json itself may be named)
    let dir = if dir.is_file() { dir.parent().map(|p| p.to_path_buf()).unwrap_or(dir) } else { dir };
    let scripted = flag("--edit-script").is_some();
    let lost = |e: String| -> ! {
        if !scripted {
            tell(&e);
        }
        fail(e)
    };
    let mut said = None;
    let mut core = if dir.join("map.json").exists() {
        match project::load_or_older(&dir) {
            Ok((s, m)) => {
                said = m;
                Core::new(dir.clone(), s)
            }
            Err(e) => lost(format!("This map cannot be opened: {e}")),
        }
    } else {
        let what = flag("--edit-new").filter(|w| !w.starts_with("--")).unwrap_or_else(|| fail(format!("there is no map in {} (--edit-new new makes one)", dir.display())));
        let name = flag("--edit-name").unwrap_or_else(|| {
            let n = dir.file_name().map_or("My map".into(), |n| n.to_string_lossy().replace('_', " "));
            let mut c = n.chars();
            c.next().map_or("My map".into(), |f| f.to_uppercase().chain(c).collect())
        });
        make(pkg, &dir, &what, &name).unwrap_or_else(|e| fail(e))
    };
    ON.store(true, Ordering::Relaxed);
    let track = core.s.base_track().map_or(NEW.to_string(), str::to_string);
    if track != NEW {
        // the layout the map changes
        if let Some(l) = core.s.meta.get("layout").and_then(|l| l.get("id")).and_then(|v| v.as_str()).filter(|l| {
            let there = || crate::laps::Src::open(pkg, &track).is_some_and(|s| s.keys().iter().any(|k| k.eq_ignore_ascii_case(&format!("containers\\layout_{l}.scene"))));
            !l.is_empty() && crate::envc::var_os("EVOVIEW_LAYOUT").is_none() && there()
        }) {
            crate::envc::set_var("EVOVIEW_LAYOUT", l);
        }
        core.own = Arc::new(base::read(pkg, &track));
        core.locked = crate::load::list_tracks(pkg).is_ok_and(|t| t.iter().any(|t| t.eq_ignore_ascii_case(&track)));
        let line = crate::trackdrive::racing_line(pkg, &track);
        if line.len() > 2 {
            let closed = !crate::trackdrive::open_line(&line);
            core.world.guides = vec![Arc::new(guide(&line, closed))];
        }
    }
    let Some(held) = project::hold(&dir) else { lost("This map is open in another editor window already. Go on there, or close that one first.".into()) };
    if let Some(m) = said {
        println!("edit: {m}");
        core.warn(m);
    }
    let mut ed = Editor::new(core);
    ed.held_map = Some(held);
    ed.figs.pkg = Some(pkg.to_path_buf());
    if !scripted || crate::envc::var_os("EVOVIEW_EDIT_HOME").is_some() {
        // (a script neither knows nor changes what is remembered of a person)
        ed.known = super::extras::Known::load();
        ed.c.clip_file = ed.known.clip();
        ed.c.sets.extend(ed.known.sets_dir().map_or(Vec::new(), |d| super::sets::own(&d)));
        ed.steps.on = !scripted && !ed.known.steps_seen && ed.c.s.base_track().is_none() && ed.c.s.roads.is_empty() && ed.c.s.objects.is_empty();
    }
    if let Some(f) = flag("--edit-script") {
        let t = std::fs::read_to_string(&f).unwrap_or_else(|e| fail(format!("{f}: {e}")));
        ed.set_script(&t);
    } else if let Some(v) = crate::envc::var("EVOVIEW_EDIT_AGAIN").ok().filter(|v| !v.is_empty()) {
        // (cars.rs AGAIN: the same person at the same map, in another car)
        ed.again = Some(v);
        crate::envc::set_var("EVOVIEW_EDIT_AGAIN", "");
        if let Some(s) = project::unsaved(&dir) {
            ed.c.s = s;
            ed.c.commit("Changes from before");
        }
        ed.steps.on = false;
    } else if project::unsaved(&dir).is_some() {
        ed.ask = Some(Ask::Restore);
    }
    // a drive with nothing going on around it
    for (k, v) in [("EVOVIEW_FREEROAM", "1"), ("EVOVIEW_RIGCAR", "1"), ("EVOVIEW_AI", "0"),
                   // (the thin mist near the ground: at half size it left the far
                   // hills' edge in steps, at full size it costs a tenth of a frame)
                   ("EVOVIEW_FOG", "0")] {
        if crate::envc::var_os(k).is_none() {
            crate::envc::set_var(k, v);
        }
    }
    let car = match flag("--drive-car") {
        Some(c) => c,
        None => super::cars::first(&crate::load::list_package(pkg).unwrap_or_default(), None, ed.known.car.as_deref()),
    };
    ed.cars.now = car.clone();
    if ed.again.is_some() {
        let m = format!("Test drives the {} now", ed.car_name());
        ed.c.say(m);
    }
    println!("edit: {} ({}), {} thing(s), {} road(s); Test drives {car}", ed.c.s.meta_str("name"), if track == NEW { "from nothing" } else { &track }, ed.c.s.objects.len(), ed.c.s.roads.len());
    *GIVEN.lock().unwrap() = Some(Given(Box::new(ed)));
    // a script is drawn unseen, as a bench is
    let unseen = |k: &str| if scripted && k == "--bench" { Some("1000000".to_string()) } else { flag(k) };
    crate::drive_on_track(pkg, base_pkg, &track, &car, &unseen);
    if super::FAILED.load(Ordering::Relaxed) {
        crate::outpipe::exit(1);
    }
}

/// The base track's racing line as a curve things line up with.
fn guide(line: &[glam::Vec3], closed: bool) -> super::roads::Curve {
    let mut s = Vec::with_capacity(line.len() + 1);
    let mut at = 0.0;
    let n = line.len();
    for i in 0..n {
        let (a, b) = (line[if i > 0 { i - 1 } else if closed { n - 1 } else { 0 }], line[if i + 1 < n { i + 1 } else if closed { 0 } else { i }]);
        let f = glam::Vec3::new(b.x - a.x, 0.0, b.z - a.z).normalize_or(glam::Vec3::Z);
        s.push(super::roads::Sample { pos: line[i], fwd: f, right: project::right_of(f), width: 11.0, bank: 0.0, curv: 0.0, s: at, node: 0 });
        at += line[i].distance(line[(i + 1) % n]);
    }
    if closed {
        s.push(super::roads::Sample { s: at, ..s[0] });
    }
    super::roads::Curve { len: s.last().map_or(0.0, |s| s.s), s, closed }
}

/// The game's traffic vehicles, for driving the map among them (traffic.rs
/// says which): a track folder with nothing in it, loaded with them.
fn vehicles(pkg: &Path) -> Option<crate::asset::Car> {
    crate::traffic::wanted_meshes()?;
    let d = std::env::temp_dir().join(format!("evoview_edit_{}", std::process::id()));
    std::fs::create_dir_all(&d).ok()?;
    let t = std::time::Instant::now();
    let l = crate::load::load_track_dir_opts(&d, Some(pkg), Some(false));
    let _ = std::fs::remove_dir_all(&d);
    let mut car = l.map_err(|e| eprintln!("edit: no traffic vehicles: {e}")).ok()?.car;
    car.meshes.retain(|m| m.name.starts_with("traffic:"));
    println!("edit: {} part(s) of the traffic's vehicles in {:.1} s", car.meshes.len(), t.elapsed().as_secs_f32());
    (!car.meshes.is_empty() && !car.materials.is_empty()).then_some(car)
}

/// The world of a map from nothing: the game's sky, the map's place on
/// earth, and its ground to stand on. The editor draws the rest.
pub fn empty_track(pkg: &Path) -> Result<Loaded, String> {
    let mut env = TrackEnv::default();
    // (one material nothing wears: a scene without any has no track to it)
    let dummy = crate::asset::MaterialEntry { file: "edit".into(), path: "edit".into(), ..Default::default() };
    let (car, sky) = std::thread::scope(|s| {
        let sky = s.spawn(|| crate::load::BorrowedSky::read(pkg));
        (vehicles(pkg), sky.join().ok().flatten())
    });
    let mut car = car.unwrap_or_else(|| crate::asset::Car::from_parts(Vec::new(), Vec::new(), vec![dummy], Vec::<u8>::new()));
    if let Some(sky) = sky {
        let mut textures = std::mem::take(&mut car.textures);
        sky.put(&mut env, &mut textures, &mut |d| car.add_data(&d));
        car.textures = textures;
    }
    if let Some(g) = GIVEN.lock().unwrap().as_ref() {
        let c = &g.0.c;
        let f = |k: &str, d: f64| c.s.meta.get("place").and_then(|p| p.get(k)).and_then(|v| v.as_f64()).unwrap_or(d);
        (env.lat, env.lon, env.has_geo) = (f("lat", 50.3), f("lon", 6.9), true);
        // (its time zone goes by where it lies; Germany's in Europe)
        env.tz = match c.s.meta.get("place").and_then(|p| p.get("country")).and_then(|v| v.as_str()).unwrap_or("DE") {
            "IT" => 2, "BE" => 4, "ES" => 5, "FR" => 7, "NL" => 8, "GB" => 9, "HU" => 10, "AT" => 11, "AU" => 12, "ZA" => 14, "JP" => 16, "US" => 17, _ => 3,
        };
        crate::sky::place(env.lat, env.lon, env.tz);
        crate::sky::activate();
        let (col, defs) = crate::perf::time("edit: collision", || c.world.collision(None, &[], &c.s.objects, &c.lib));
        env.ground_y = c.world.probe(0.0, 0.0, f32::MAX).map_or(0.0, |h| h.p.y);
        env.collision = Some(col);
        env.surface_defs = defs;
    }
    env.n_materials = car.materials.len();
    car.track_env = Some(Box::new(env));
    Ok(Loaded { car, skeleton: crate::load::Skeleton::build(Vec::new()), animations: Vec::new() })
}
