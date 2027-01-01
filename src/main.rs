//! evoview - an Assetto Corsa EVO car viewer on Vulkan (via wgpu).
//!
//!     evoview <car-folder>                       interactive
//!     evoview <car-folder> --shot out.png        render one frame, headless
//!         [--size WxH] [--yaw R] [--pitch R] [--zoom F] [--at X,Y,Z]
//!         [--anim NAME] [--time SECONDS]
//!     evoview <pkg.kspkg> --car <id> [--base content.kspkg]
//!     evoview <pkg.kspkg> --track <folder> [--base content.kspkg]
//!     evoview <track-folder> --track [--freeroam|--circuit]
//!     evoview --replay <file.rpy>                 summarise a replay
//!     evoview --replay <file.rpy> --pkg content.kspkg
//!         [--time SECONDS] [--car N] [--shot out.png]
//!         [--view chase|onboard|side|orbit]       play it back
//!     --fly   start in free-look (tracks do this anyway)
//!     evoview <src> --car <id> --drive | --demo        drive mode on start
//!     evoview <src> --car <id> --demo T --shot out.png [--frames N --fps F]
//!     evoview <src> --car <id> --check report.json [--sheet dir|png]
//!     evoview --replay-car <file.rpy> --pkg content.kspkg [--car N]
//!         [--time T --shot out.png]   one recorded car drives the rig
//!
//! CONTROLS
//!   orbit mode (default)  drag to orbit, wheel to zoom
//!   F                     toggle free-look; press again to re-frame the car
//!   free-look             WASD move, Q/E (or Ctrl/Space) down/up,
//!                         hold either mouse button to look,
//!                         Shift fast, Alt slow, wheel sets fly speed
//!   [ / ]                 step through the car's animations
//!   P                     pause/resume playback, 0 returns to the rest pose
//!   replay                P play/pause, , . scrub, - = speed, R restart,
//!                         C camera (free/chase/onboard/side/orbit),
//!                         [ ] previous/next car, M mute the engine (the
//!                         onboard camera switches to the interior mix).
//!                         The overlay's buttons do the same with the mouse,
//!                         and the timeline can be clicked to seek. The window
//!                         title carries the playhead, car and speed.
//!   G                     toggle the studio floor (it also hides itself
//!                         automatically when the camera drops below it)
//!   L                     track lighting on/off (sun + shade vs flat albedo)
//!   H                     light switch: off / stage 1 (DRL) / 2 (low) / 3 (high)
//!                         of the car's .carlightingsystem (EVOVIEW_LIGHTS=0..3)
//!   B                     show/hide the seated driver (EVOVIEW_DRIVER=0 skips
//!                         loading it; =racing / =street force the outfit)
//!   N                     drive mode: off / keyboard / scripted demo (/ replay
//!                         with --replay-car). Driving: Up/I throttle, Down/K
//!                         brake, Left/J Right/L steer, Space handbrake, X/Z
//!                         gear up/down, Y wipers, T DRS, 1-9 doors / lids
//!                         (carrig.rs binds the clips, drive.rs is the model).
//!                         The effects follow the car state while driving
//!                         (fxstate.rs follow_car): brake lamps, dash, shift
//!                         LEDs, disc heat, backfire on lift-off, wheelspin smoke.
//!   effects (F-keys)      F1 key list, F2 night, F3 bloom, F4 dirt, F5 wet,
//!                         F6 disc temperature, F7 backfire, F8 tyre smoke,
//!                         F9 dust, F10 indicators, F11 rain/fog light,
//!                         F12 hot exhaust
//!   manual (not driving)  PageUp/PageDown rpm, Shift+PageUp/PageDown gear,
//!                         Home/End speed, Insert brake, Delete reverse
//!                         (render.rs KEYS is the full list, printed at start)
//!   Esc                   quit
//!
//! A car folder (content/cars/<id>) is read directly - meshes, textures,
//! materials, liveries, tyres and animations.

mod ac1;
mod asset;
mod boxprobe;
mod race;
mod mpcollide;
mod stress;
mod cluster;
mod motion;
mod carcull;
mod envc;
#[cfg(test)]
mod xckit;
mod dlss;
mod fsr;
mod install;
mod bench;
mod submit;
mod perf;
mod early;
mod splash;
mod ac1sound;
mod carfx;
mod carscript;
mod scriptsound;
mod carsound;
mod soundzone;
mod load;
mod parts;
mod numbers;
mod dyntrack;
mod rain;
mod rainfall;
mod pkg;
mod proto;
mod camera;
mod cull;
mod camfile;
mod lights;
mod livery;
mod contact;
mod material;
mod mipfill;
mod layers;
mod fmodsys;
mod hud;
mod grid;
mod gfxset;
mod grade;
mod render;
mod replay;
mod replayscene;
mod replayhud;
mod replaytiming;
mod director;
mod shot;
mod track;
mod mirrors;
mod probe;
mod driver;
mod edit;
mod carstate;
mod carphys;
mod tuning;
mod suspkin;
mod carrig;
mod drive;
mod fxstate;
mod fxdata;
mod dash;
mod dashcss;
mod dashgpu;
mod dashlay;
mod domjs;
mod js;
mod fxgpu;
mod vram;
mod particles;
mod check;
mod check_anim;
mod check_fx;
mod strict;
mod sky;
mod signals;
mod lampshadow;
mod skyamb;
mod taa;
mod ssr;
mod post;
mod cams;
mod headcam;
mod clouds;
mod skyclouds;
mod skycube;
mod skyfog;
mod weather;
mod trackdrive;
mod aidrv;
mod aigear;
mod ailaunch;
mod aiplan;
mod aislide;
mod racecraft;
mod wheeldraw;
mod tyreflex;
mod terrainsplat;
mod terrain;
mod decals;
mod planting;
mod hills;
mod shadowpatch;
mod stallwatch;
mod aids;
mod pits;
mod laps;
mod netrace;
mod lapsim;
mod sctm;
#[cfg(test)]
mod sctm_xcheck;
#[cfg(test)]
mod tyretherm_xcheck;
#[cfg(test)]
mod brakexc;
#[cfg(test)]
mod tcxc;
mod tyretherm;
mod ffb;
mod wheel;
mod pad;
mod padassist;
mod pause;
mod outpipe;
mod warm;
mod setup;
mod freeroam;
mod traffic;
mod evophys;
mod farmap;
mod damage;
mod rigcar;
mod carreset;
mod rigode;
mod rigwish;
mod groundode;
mod collide;
mod mp;
mod simprof;
mod simpool;
mod ode;

use std::path::PathBuf;

/// Printed for --help. Kept next to main so it cannot drift from the flags.
const HELP: &str = "evoview - an Assetto Corsa EVO car and track viewer (Vulkan, via wgpu)

USAGE
  evoview <car-folder>                    open a car, interactive
  evoview <car-folder> --shot out.png     render one frame, headless
  evoview <content.kspkg> --car <id>      read a car straight out of an archive
  evoview <track-folder> --track          open a track
  evoview <src> --materials               every material as a sphere, on a grid

MATERIAL SHEET
  --materials       replace the scene with one sphere per material, laid out
                    alphabetically and lit by the SAME shader path the real
                    content uses. Prints a legend whose row/column match the
                    picture, flagging fallback (F), alpha (A), cutout (C) and
                    cabin (I) materials. The fastest way to find the one
                    material that is wrong out of ninety.
  --materials-only <a,b,c>
                    narrow the sheet to materials whose name contains any of
                    these - a sheet of just the suspects.
  --grid-radius R   sphere radius in metres (default 1.5). Matters for
                    world-tiled and triplanar materials, which scale by world
                    size - a small ball shows a fraction of a tile.

VIEW
  --size WxH        output size for --shot          (default 1280x720)
  --yaw R --pitch R camera angles, radians
  --zoom F          higher is closer
  --anim NAME --time SECONDS
  --fly             start in free-look

CONTROLS
  drag orbit, wheel zoom, F free-look (WASD, Q/E, Shift fast, Alt slow)
  [ ] step animations, P pause, 0 rest pose, B driver on/off
  V / Shift+V       next / previous livery (title shows name and n/N)

DRIVE (N cycles off / drive / demo; --drive or --demo start in it)
  Up/I throttle, Down/K brake, Left/J Right/L steer, Space handbrake
  X / Z gear up / down, Y wipers, T DRS, 1-9 doors / hood / boot / roof
  H lights (pop-ups follow low beam). The car runs on a treadmill.
  --layout <id>     the track layout (layout_<id>: scenery, racing line and
                    spawn agree; nurburgring: nordschleife, gp_strecke, 24h,
                    sprint ...). Same as EVOVIEW_LAYOUT=<id>.
  --demo T --shot out.png        the scripted demo at T seconds, headless
      [--frames N --fps F]       a numbered frame sequence from T
  --check report.json [--sheet <dir | sheet.png>]
                    one report: animation (steer, travel, pedals, gears, every
                    clip, needles) + effects (every light function, LEDs, dash,
                    glow, exhaust, textures, glass); records {car, check,
                    severity, detail}; the sheet tiles key poses + effect renders

TRACK EDITOR
  --edit <project folder>   make or change a map (docs/TRACK_EDITOR.md)
  --edit-new <template | track folder>   with it: makes the project when it is
                    not there (new, circuit, touge, drift, straight, island,
                    or an installed track to change)
  --edit-script <file>      runs the editor by commands, unseen (src/edit/script.rs)

SETUPS (the car loads its stock setup, as the game does)
  --setup <file | name>   drive with one of your saved setups on top of it:
                    a .carsetup path, or a name under Saved Games/ACE/Car
                    Setups (\"lagua\", \"laguna seca/lagua\"). Prints what changed.
                    Same as EVOVIEW_SETUP=<file | name>.
  --list-setups [car]     your saved setups (path, car folder, track, name,
                    the car id it was saved for), tab-separated; then exit
  EVOVIEW_SETUP_FORCE=1   apply a setup saved for another car
  EVOVIEW_SETUP_TABLE=1   print every setup value, not just the changed ones
  EVOVIEW_NO_SETUP=1      neither: the bare car data

LIVERIES
  --list-liveries   print  stem<TAB>display name<TAB>race number  per visual
                    preset (default first) and exit
  stdin             a running viewer reads commands, one per line:
                      livery <stem | n | next | prev>     quit

SHARED ASSETS
  Tyres, paints and the studio environment come from YOUR install of the game.
  evoview ships no game content. It finds content.kspkg via Steam; override with
    EVOVIEW_KSPKG=<path to content.kspkg>

ENVIRONMENT
  EVOVIEW_KSPKG     path to content.kspkg (file or install folder)
  EVOVIEW_ASSETS    extra asset roots, ';' separated
  EVOVIEW_VISUAL    which visual preset (trim / livery) to wear
  EVOVIEW_PAINT     override the body colour
  EVOVIEW_DRIVER=0  no driver in the seat (=racing / =street force the outfit)
  EVOVIEW_MAX_FPS=N frame cap (default 60; 0 = uncapped, which --bench needs
                    for real numbers - tools/bench.py sets it)
  EVOVIEW_NOVSYNC=1 no vsync (still capped by EVOVIEW_MAX_FPS)
  EVOVIEW_TEX_LOD=N track texture detail: 0 full, 1 half (default: auto, full
                    resolution below 4K and half above)
  EVOVIEW_MAT_LOG=1 dump every material: albedo, resolved base colour, params
  EVOVIEW_MAT_HL=<s> paint materials whose name contains <s> magenta

EFFECTS (F1 lists every key; env vars for --shot, see fxstate.rs)
  F2 night  F3 bloom  F4 dirt  F5 wet  F6 disc temp  F7 backfire  F8 tyre smoke
  F9 dust  F10 indicators  F11 rain/fog light  F12 hot exhaust
  not driving: PageUp/Down rpm (Shift: gear), Home/End speed, Insert brake,
  Delete reverse. Driving (N): the car state drives all of these.
  EVOVIEW_LIGHTS EVOVIEW_BRAKE EVOVIEW_INDICATOR EVOVIEW_FOG EVOVIEW_GEAR
  EVOVIEW_RPM EVOVIEW_SPEED EVOVIEW_THROTTLE EVOVIEW_DISC_TEMP EVOVIEW_EXHAUST_TEMP
  EVOVIEW_DIRT EVOVIEW_WET EVOVIEW_NIGHT EVOVIEW_BACKFIRE EVOVIEW_BACKFIRE_TYPE
  EVOVIEW_SMOKE EVOVIEW_DUST EVOVIEW_BLOOM EVOVIEW_BLINK EVOVIEW_DASH_DUMP=<dir>

  --weather NAME    clear (as it is without one), scattered_clouds, broken_clouds,
                    overcast, damp, drizzle, rain, heavy_rain, custom; the
                    game's own (EVOVIEW_WEATHER=NAME does the same; EVOVIEW_RAIN=0..1
                    rain alone; EVOVIEW_SKY_MODEL=old evoview's first sky)
  --tod HH:MM       time of day at the track; --date YYYY-MM-DD the day
  EVOVIEW_PIT_LIGHT=red|green  the pit exit closed or open (red in a race)
  --version         print the version
";


/// Process start, for the headless first-frame timing (EVOVIEW_BENCH).
pub static T0: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();

/// When the main thread panics, one more line with the reason in it: ACECM
/// shows a failed drive's last line, and that was "panicked at render.rs:2486".
fn say_why() {
    let as_before = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |i| {
        as_before(i);
        if std::thread::current().name() == Some("main") {
            let p = i.payload();
            let why = p.downcast_ref::<String>().map(String::as_str).or_else(|| p.downcast_ref::<&str>().copied()).unwrap_or("an unknown fault");
            eprintln!("evoview could not go on: {why}");
        }
    }));
}

fn main() {
    T0.get_or_init(std::time::Instant::now);
    perf::mark_start();
    outpipe::start();
    say_why();
    warm::own();
    // the menu's saved graphics settings, where no variable says otherwise
    gfxset::startup(&std::env::args().collect::<Vec<_>>());
    // EVOVIEW_UPSCALER=dlss | fsr: its quality mode sets the render scale
    dlss::apply_render_scale();
    fsr::apply_render_scale();
    let args: Vec<String> = std::env::args().collect();
    // --host: an evonet server (mp/evonet.rs) - no window, no game install
    if args.iter().any(|a| a == "--host") {
        return mp::evonet::host(&args);
    }
    if args.iter().any(|a| a == "--evonet-bot") {
        return mp::evonet::bot(&args);
    }
    // --wheel-setup: map the wheel, pedals, paddles and H shifter (wheel.rs)
    if args.iter().any(|a| a == "--wheel-setup") {
        let i = args.iter().position(|a| a == "--wheel-setup").unwrap_or(0);
        let only: Vec<String> = args[i + 1..].iter().take_while(|a| !a.starts_with("--")).cloned().collect();
        return wheel::setup_wizard(&only);
    }
    // --tex-audit <content.kspkg | mod .kspkg | folder of loose files>:
    // every texture through the renderer's decoder (load::tex_audit)
    // --replay-info <a.rpy> [b.rpy ...]: one JSON line per replay - its track,
    // how much motion it holds, the cars in it - for a replay browser (ACECM)
    // --traffic-test <content.kspkg> <track> [secs]: free-roam traffic
    // headless (traffic.rs) - the lane graph's numbers, a run, lane maps
    if let Some(i) = args.iter().position(|a| a == "--traffic-test") {
        let secs = args.get(i + 3).and_then(|v| v.parse::<f32>().ok()).unwrap_or(120.0);
        traffic::test(std::path::Path::new(&args[i + 1]), &args[i + 2], secs);
        return;
    }
    // --mesh-info <content.kspkg> <entry.mesh>...: bones and batches of a mesh
    if let Some(i) = args.iter().position(|a| a == "--mesh-info") {
        let pk = pkg::Package::open(std::path::Path::new(&args[i + 1])).expect("package");
        for m in args[i + 2..].iter().take_while(|a| !a.starts_with("--")) {
            let key = m.replace('/', "\\").to_lowercase();
            let Some(e) = pk.by_path.get(&key).copied() else { println!("{m}: not found"); continue };
            let lods = load::read_mesh_lods(&pk.read(e));
            for (d, l) in &lods {
                let nv = l.positions.len() / 12;
                let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
                for v in l.positions.chunks_exact(12) {
                    for k in 0..3 {
                        let x = f32::from_le_bytes(v[k * 4..k * 4 + 4].try_into().unwrap());
                        lo[k] = lo[k].min(x); hi[k] = hi[k].max(x);
                    }
                }
                println!("{m} lod@{d}: {nv} verts, {} tris, bbox {lo:.2?}..{hi:.2?}", l.indices.len() / 3);
                println!("  bones: {:?}", l.bones.iter().map(|b| b.name.as_str()).collect::<Vec<_>>());
                println!("  batches: {:?}", l.batches.iter().map(|b| (b.name.as_str(), b.material.as_str(), b.count)).collect::<Vec<_>>());
                // vertex colour (raw, as stored): per channel its most common
                // non-zero values and where those vertices are (traffic props
                // mark their lamps with it)
                let col: &[f32] = bytemuck::cast_slice(&l.colors);
                if col.len() >= nv * 4 && nv > 0 {
                    let pos: &[f32] = bytemuck::cast_slice(&l.positions);
                    for ch in 0..4 {
                        let mut by: std::collections::BTreeMap<u32, (usize, [f32; 3], [f32; 3])> = Default::default();
                        for v in 0..nv {
                            let c = col[v * 4 + ch];
                            if c != 0.0 {
                                let e = by.entry(c.to_bits()).or_insert((0, [f32::MAX; 3], [f32::MIN; 3]));
                                e.0 += 1;
                                for k in 0..3 {
                                    e.1[k] = e.1[k].min(pos[v * 3 + k]);
                                    e.2[k] = e.2[k].max(pos[v * 3 + k]);
                                }
                            }
                        }
                        let mut top: Vec<_> = by.into_iter().collect();
                        top.sort_by(|a, b| b.1 .0.cmp(&a.1 .0));
                        for (bits, (n, lo, hi)) in top.iter().take(6) {
                            println!("  colour {} = {}: {n} verts, bbox {lo:.2?}..{hi:.2?}", ["r", "g", "b", "a"][ch], f32::from_bits(*bits));
                        }
                    }
                    // per batch: the vertex colours (rgb x 255, 2 decimals)
                    // its triangles use, most common first
                    for b in &l.batches {
                        let mut by: std::collections::BTreeMap<[i32; 3], usize> = Default::default();
                        let (s0, s1) = (b.start as usize, (b.start + b.count) as usize);
                        for &i in l.indices.get(s0..s1.min(l.indices.len())).unwrap_or(&[]) {
                            let v = i as usize;
                            let k = [0, 1, 2].map(|c| (col[v * 4 + c] * 25500.0).round() as i32);
                            *by.entry(k).or_default() += 1;
                        }
                        let mut top: Vec<_> = by.into_iter().collect();
                        top.sort_by(|a, b| b.1.cmp(&a.1));
                        let txt: Vec<String> = top.iter().take(8).map(|(k, n)| format!("({:.2} {:.2} {:.2}) x{n}", k[0] as f32 / 100.0, k[1] as f32 / 100.0, k[2] as f32 / 100.0)).collect();
                        println!("  batch {} rgb x255: {}", b.name, txt.join(", "));
                    }
                }
            }
        }
        return;
    }
    if let Some(i) = args.iter().position(|a| a == "--replay-info") {
        for p in args[i + 1..].iter().take_while(|a| !a.starts_with("--")) {
            let line = match replay::Replay::load(std::path::Path::new(p)) {
                Ok(r) => {
                    let cars: Vec<serde_json::Value> = (0..r.cars.len())
                        .filter(|&c| !r.is_placeholder(c))
                        .map(|c| serde_json::json!({
                            "model": r.cars[c].model.clone().unwrap_or_else(|| r.model.clone()),
                            "seconds": r.span(c).1 - r.span(c).0,
                        }))
                        .collect();
                    serde_json::json!({"file": p, "ok": true, "track": r.track, "model": r.model,
                                       "captured": r.captured(), "duration": r.duration, "cars": cars})
                }
                Err(e) => serde_json::json!({"file": p, "ok": false, "error": e}),
            };
            println!("REPLAYINFO {line}");
        }
        return;
    }
    if let Some(i) = args.iter().position(|a| a == "--mat-audit") {
        let target = args.get(i + 1).filter(|a| !a.starts_with("--")).or_else(|| args.get(1)).cloned().unwrap_or_default();
        return load::mat_audit(&PathBuf::from(target), track::KNOWN_SHADERS, material::CAR_SHADERS);
    }
    if let Some(i) = args.iter().position(|a| a == "--tex-audit") {
        let target = args.get(i + 1).filter(|a| !a.starts_with("--")).or_else(|| args.get(1)).cloned().unwrap_or_default();
        return load::tex_audit(&PathBuf::from(target));
    }
    if args.iter().any(|a| a == "--version" || a == "-V") {
        println!("evoview {}", env!("CARGO_PKG_VERSION"));
        return;
    }
    if args.iter().any(|a| a == "--help" || a == "-h") {
        print!("{}", HELP);
        return;
    }
    let flag = |name: &str| -> Option<String> {
        args.iter().position(|a| a == name).and_then(|i| args.get(i + 1)).cloned()
    };
    // --list-setups [car]: the player's saved setups (carphys.rs)
    if let Some(i) = args.iter().position(|a| a == "--list-setups") {
        return carphys::list_setups(args.get(i + 1).filter(|a| !a.starts_with("--")).map(|s| s.as_str()));
    }
    // --setup <file | name>: drive with one of the player's setups; the same
    // as EVOVIEW_SETUP, which every Physics::read sees (set before threads)
    // --layout <id>: the track layout (scenery, racing line, spawn); the
    // same as EVOVIEW_LAYOUT, which the loader and trackdrive read
    if let Some(l) = flag("--layout") {
        crate::envc::set_var("EVOVIEW_LAYOUT", l);
    }
    if let Some(s) = flag("--setup") {
        crate::envc::set_var("EVOVIEW_SETUP", s);
    }
    // --strict: draw what had to be guessed (strict.rs)
    if args.iter().any(|a| a == "--strict") {
        strict::set_on(true);
    }

    let path: PathBuf = args
        .get(1)
        .filter(|a| !a.starts_with("--"))
        .cloned()
        .unwrap_or_default()
        .into();

    // Probe the game's FMOD: load the banks for one car and report what events
    // and parameters they actually expose.
    // `--fmodprobe-all <model> --pkg content.kspkg`: every event of the car
    // bank and the shared banks, with its declared parameters
    // `--sound-test <model> --pkg content.kspkg [--wav out.wav]`: a scripted
    // drive through the car's sound, rendered offline (carsound.rs)
    if let Some(model) = flag("--sound-test") {
        let pkg = PathBuf::from(flag("--pkg").expect("--sound-test needs --pkg content.kspkg"));
        let out = PathBuf::from(flag("--wav").unwrap_or_else(|| format!("{model}_sound.wav")));
        return carsound::sound_test(&pkg, &model, &out);
    }
    if let Some(model) = flag("--sound-levels") {
        let pkg = PathBuf::from(flag("--pkg").expect("--sound-levels needs --pkg content.kspkg"));
        let out = PathBuf::from(flag("--wav").unwrap_or_else(|| "levels.wav".into()));
        let red = flag("--redline").and_then(|v| v.parse().ok()).unwrap_or(7000.0);
        return carsound::level_test(&pkg, &model, red, args.iter().any(|a| a == "--inside"), &out);
    }
    // `--ac1-sound-check [part of a name]`: every AC1 car's bank and its engine
    // events (ac1sound.rs)
    if let Some(want) = flag("--ac1-sound-check") {
        let pkg = PathBuf::from(flag("--pkg").expect("--ac1-sound-check needs --pkg content.kspkg"));
        return ac1sound::check(pkg.parent().unwrap_or(std::path::Path::new(".")), if want.starts_with("--") { "" } else { &want });
    }
    if let Some(file) = flag("--replay-sound") {
        let pkg = PathBuf::from(flag("--pkg").expect("--replay-sound needs --pkg content.kspkg"));
        let rep = replay::Replay::load(std::path::Path::new(&file)).expect("replay");
        let car = flag("--car").and_then(|v| v.parse().ok()).unwrap_or(0);
        let t = flag("--time").and_then(|v| v.parse().ok()).unwrap_or(30.0);
        let secs = flag("--secs").and_then(|v| v.parse().ok()).unwrap_or(20.0);
        let out = PathBuf::from(flag("--wav").unwrap_or_else(|| "replay_sound.wav".into()));
        return carsound::replay_sound_test(&pkg, &rep, car, t, secs, &out);
    }
    if let Some(model) = flag("--fmodprobe-all") {
        let pkg = PathBuf::from(flag("--pkg").expect("--fmodprobe-all needs --pkg content.kspkg"));
        let dir = pkg.parent().unwrap_or(std::path::Path::new(".")).to_path_buf();
        let p = pkg::Package::open(&pkg).expect("package");
        let grab = |name: &str| -> Vec<u8> {
            p.by_path.get(&format!("content\\sfx\\{name}")).copied().map(|e| p.read(e)).unwrap_or_default()
        };
        let master = grab("master_bank.bank");
        let strings = grab("master_bank.strings.bank");
        let car = grab(&format!("{}.bank", model.to_ascii_lowercase()));
        // EVOVIEW_PROBE_WAV=<file>: FMOD on its offline WAV writer, so the
        // probe opens no sound device
        let wavp = crate::envc::var("EVOVIEW_PROBE_WAV").ok().map(PathBuf::from);
        let mut f = fmodsys::Fmod::new_opts(&dir, wavp.as_deref()).expect("FMOD");
        let mut all: Vec<(String, Vec<String>)> = vec![(model.clone(), f.load_banks(&master, &strings, &car).expect("banks"))];
        for b in ["wheel", "wheel_hub", "turbo", "transmission", "gearbox", "brakes", "backfire", "bodywork",
                  "damage", "environment", "horn", "indicators", "effect_chain"] {
            let d = grab(&format!("{b}.bank"));
            match f.load_extra(&d) {
                Ok(ev) => all.push((b.to_string(), ev)),
                Err(e) => println!("{b}: {e}"),
            }
        }
        for (b, evs) in all {
            println!("== {b}: {} event(s)", evs.len());
            for e in evs {
                // (kind: FMOD_STUDIO_PARAMETER_TYPE, 0 = game controlled,
                // 1.. = automatic, set by FMOD itself)
                match f.event_info_kind(&e) {
                    Some((ps, d3)) => println!("   {e}{}  {}", if d3 { " [3D]" } else { "" },
                        ps.iter().map(|(n, lo, hi, d, k, _)| format!("{n}({lo}..{hi} ={d}{})", if *k != 0 { format!(" auto{k}") } else { String::new() }))
                            .collect::<Vec<_>>().join(" ")),
                    None => println!("   {e}  (no description)"),
                }
            }
        }
        println!("== global parameters: {:?}", f.global_params());
        // the VCAs the game's AudioManager drives (20260907 strings at
        // the AudioManager's VCA table) - set to 1 to see which exist
        for v in carsound::GAME_VCAS {
            println!("== {v}: {}", if f.vca_volume(v, 1.0) { "present" } else { "absent" });
        }
        f.release();
        return;
    }
    if let Some(model) = flag("--fmodprobe") {
        let pkg = flag("--pkg").map(PathBuf::from)
            .expect("--fmodprobe needs --pkg content.kspkg");
        return fmod_probe(&pkg, &model);
    }

    // `--replay-car <file.rpy> --pkg content.kspkg [--car N]`: one recorded car
    // in the studio, its steering, pedals, gears, wheel spin and suspension
    // driven by the recording (drive.rs ReplayFeed)
    if let Some(rp) = flag("--replay-car") {
        let pkg = PathBuf::from(flag("--pkg").expect("--replay-car needs --pkg content.kspkg"));
        let base = flag("--base").map(PathBuf::from);
        return replay_car(&PathBuf::from(rp), &pkg, base.as_deref(), &flag);
    }
    // `--replay-timing <file.rpy> --pkg content.kspkg [--time t]`: the
    // replay's laps and running order (replaytiming.rs) at t (default: the
    // end), printed - no window, no GPU
    if let Some(rp) = flag("--replay-timing") {
        let pkg = PathBuf::from(flag("--pkg").expect("--replay-timing needs --pkg content.kspkg"));
        let rep = match replay::Replay::load(std::path::Path::new(&rp)) {
            Ok(r) => r,
            Err(e) => {
                eprintln!("could not read replay {rp}: {e}");
                crate::outpipe::exit(1);
            }
        };
        println!("session {:?} on {:?}, server {:?}", rep.session, rep.track, rep.server);
        let Some(rt) = replaytiming::ReplayTiming::compute(&rep, &pkg) else {
            eprintln!("no timing line for this track");
            crate::outpipe::exit(1);
        };
        let t = flag("--time").and_then(|v| v.parse::<f32>().ok()).unwrap_or(rep.captured() - 0.1);
        let cars: Vec<usize> = (0..rep.cars.len()).filter(|&c| !rep.is_placeholder(c)).collect();
        // --director: the auto director's picks over the whole replay
        if std::env::args().any(|a| a == "--director") {
            let mut d = director::Director::new();
            let (mut cur, mut shot, mut tt) = (None, None, 0.0f32);
            while tt < rep.captured() {
                let rows = rt.rows(&cars, tt);
                if let Some(c) = d.car(&rows, &rep, tt, cur, rt.race) {
                    let p = rows.iter().position(|r| r.car == c).map_or(0, |p| p + 1);
                    let iv = rows.iter().find(|r| r.car == c).and_then(|r| r.interval);
                    println!("  {tt:7.1} s  car {c:<2} P{p:<2} {}{}", rep.cars[c].model.as_deref().unwrap_or(""),
                             iv.map_or(String::new(), |i| format!("  ({i:.2} s behind the car ahead)")));
                    cur = Some(c);
                }
                let s = d.shot(tt, true);
                if shot != Some(s) {
                    shot = Some(s);
                    if std::env::args().any(|a| a == "--shots") {
                        println!("  {tt:7.1} s    camera {s:?}");
                    }
                }
                tt += 0.5;
            }
            return;
        }
        let f = |v: Option<f32>| v.map_or("-".to_string(), |x| laps::fmt(x, 3));
        println!("at {t:.1} s ({}):", if rt.race { "race order" } else { "by best lap" });
        for (i, r) in rt.rows(&cars, t).iter().enumerate() {
            println!("  P{:<2} car {:<2} {:<34} laps {:>2}  last {:>9}  best {:>9}  gap {:>8}  int {:>8}{}",
                     i + 1, r.car, rep.cars[r.car].model.as_deref().unwrap_or(&rep.model), r.laps,
                     f(r.last), f(r.best), r.gap.map_or("-".into(), |g| format!("+{g:.3}")),
                     r.interval.map_or("-".into(), |g| format!("+{g:.3}")),
                     if r.down > 0 { format!("  {} lap(s) down", r.down) } else { String::new() });
        }
        return;
    }
    // the graphics device opens while the scene is read (early.rs), in a run
    // that ends in a window
    let early = |fly: bool, driving: bool| {
        if !args.iter().any(|a| ["--shot", "--check", "--load-only", "--list-liveries", "--drive-test", "--pit-test", "--setup-test"].contains(&a.as_str())) {
            // (the editor asks and says things of its own before its window)
            if flag("--bench").is_none() && flag("--edit").is_none() {
                splash::open(flag("--track").or_else(|| flag("--replay").map(|_| "replay".to_string())).as_deref(), flag("--drive-car").or_else(|| flag("--car")).as_deref());
            }
            if fly {
                vram::ask_early();
            }
            let track_ac1 = flag("--track").is_some_and(|t| ac1::is_ac1(&t));
            // (an editor script is drawn as a bench is: edit::open::run)
            early::start(flag("--bench").is_some_and(|v| v.parse::<f32>().is_ok()) || flag("--edit-script").is_some(), fly || args_has_fly(), driving, track_ac1);
        }
    };
    // `--replay <file>` alone summarises a .rpy; add `--pkg content.kspkg` to
    // load the track and cars it names and actually play it back.
    if let Some(rp) = flag("--replay") {
        let rp = PathBuf::from(rp);
        return match flag("--pkg") {
            Some(pkg) => {
                early(true, false);
                play_replay(&rp, &PathBuf::from(pkg), flag("--base").map(PathBuf::from))
            }
            None => dump_replay(&rp),
        };
    }

    // Shared assets (tyres, paints) that live outside a car folder. Defaults
    // to ./assets next to the viewer; override with EVOVIEW_ASSETS.
    let asset_roots: Vec<PathBuf> = crate::envc::var("EVOVIEW_ASSETS")
        .map(|v| v.split(';').map(PathBuf::from).collect())
        .unwrap_or_else(|_| Vec::new());

    let t0 = std::time::Instant::now();
    // A .kspkg is read IN PLACE: `evoview content.kspkg --car ks_toyota_ae86...`
    // extracts nothing to disk. Without --car it just lists what is inside.
    if path.extension().map(|e| e == "kspkg").unwrap_or(false) {
        let base = flag("--base").map(PathBuf::from);
        // `--edit <project folder>`: the track editor (src/edit)
        if let (Some(p), Some(f)) = (flag("--edit"), flag("--edit-make")) {
            return edit::open::unseen(&p, &f);
        }
        if let Some(p) = flag("--edit") {
            early(true, true);
            return edit::open::run(&path, base.as_deref(), &p, &flag);
        }
        // `--track <id> --drive-car <car>`: drive a car on the track
        // (trackdrive.rs). --drive-test SECONDS runs a scripted drive headless
        // and, with --shot, saves a chase-camera still at its end.
        // `--donut <track> [--car-id <car>] [--cars N]`: N cars drifting one
        // big shared donut, played back like a replay (EVOVIEW_DONUT="x,z,r"
        // moves it; default: the start of the racing line)
        if let Some(track_id) = flag("--donut") {
            return play_donut(&path, base, &track_id, &flag);
        }
        // `--convoy <track> --layout <l> --models a,b,c --cars N --at x,z
        // [--lead m] [--speed m/s] [--gap m]`: a pack of cars driving the
        // racing line two abreast, reaching the point --at after --lead m
        // `--lapsim <track> --car <id> [--layout <l>]`: an ideal lap from
        // the car's physics data (lapsim.rs)
        // --pkg-cat <entry> <out file>: one archive entry, decoded, to a file
        if let Some(i) = args.iter().position(|a| a == "--pkg-cat") {
            let key = args[i + 1].to_lowercase().replace('/', "\\");
            if let Ok(p) = pkg::Package::open_filtered(&path, &[key.as_str()]) {
                if let Some(e) = p.by_path.get(&key) {
                    let _ = std::fs::write(&args[i + 2], p.read(*e));
                    println!("wrote {}", args[i + 2]);
                } else {
                    println!("{key}: not in the archive");
                }
            }
            return;
        }
        // --pkg-grep <entry prefix> <text>: which archive entries contain a string
        if let Some(i) = args.iter().position(|a| a == "--pkg-grep") {
            let (pre, needle) = (args[i + 1].to_lowercase(), args[i + 2].as_bytes().to_vec());
            if let Ok(p) = pkg::Package::open_filtered(&path, &[pre.as_str()]) {
                let mut keys: Vec<_> = p.by_path.keys().cloned().collect();
                keys.sort();
                for k in keys {
                    let d = p.read(p.by_path[&k]);
                    let hits = d.windows(needle.len()).filter(|w| *w == &needle[..]).count();
                    if hits > 0 {
                        println!("PKGGREP {k} {hits}");
                    }
                }
            }
            return;
        }
        // [ac1 physics] --ac1-tyres / --ac1-check <car> [--track <ac1 track>]
        if ac1::diag(&path, &args, &flag) {
            return;
        }
        if args.iter().any(|a| a == "--sctm-dump") {
            return sctm::dump(&path);
        }
        if args.iter().any(|a| a == "--gearbox-table") {
            return rigcar::fleet_table(&path, base.as_deref());
        }
        if let Some(i) = args.iter().position(|a| a == "--aero-table") {
            return lapsim::aero_table(&path, base.as_deref(), &args[i + 1..]);
        }
        if let (Some(track_id), Some(car_id)) = (flag("--lapsim"), flag("--car")) {
            lapsim::run(&path, base.as_deref(), &track_id, flag("--layout").as_deref(), &car_id);
            return;
        }
        if let Some(track_id) = flag("--convoy") {
            return play_convoy(&path, base, &track_id, &flag);
        }
        if let (Some(track_id), Some(car_id)) = (flag("--track"), flag("--drive-car")) {
            early(true, true);
            return drive_on_track(&path, base.as_deref(), &track_id, &car_id, &flag);
        }
        if let Some(track_id) = flag("--track") {
            early(true, false);
            let world = if args.iter().any(|a| a == "--circuit") {
                Some(false)
            } else if args.iter().any(|a| a == "--freeroam") {
                Some(true)
            } else {
                None
            };
            // ac1: an AC1 track (src/ac1); EVO tracks as before
            let l = match match crate::ac1::parse(&track_id) {
                Some((f, layout)) => crate::ac1::track::load(&f, layout.as_deref(), Some(&path)),
                None => load::load_track_from_package_opts(&path, &track_id, base.as_deref(), world),
            } {
                Ok(l) => l,
                Err(e) => {
                    eprintln!("could not load track {track_id}: {e}");
                    crate::outpipe::exit(1);
                }
            };
            println!(
                "{track_id}: {} mesh(es), {} texture(s), {} material(s) in {:.2}s",
                l.car.meshes.len(), l.car.textures.len(), l.car.materials.len(),
                t0.elapsed().as_secs_f32());
            return run_or_shot(
                l.car, Some(l.skeleton), l.animations, &flag,
                render::ViewOpts {
                    start_fly: true,
                    ground: false,
                    title: format!("evoview - {track_id}"),
                    ..Default::default()
                },
            );
        }
        // ac1: an AC1 car in the showroom (src/ac1); no livery switcher -
        // EVOVIEW_AC1_SKIN picks the skin
        if let Some((folder, _)) = flag("--car").as_deref().and_then(crate::ac1::parse) {
            early(false, false);
            let l = crate::ac1::car_dir(&folder)
                .ok_or_else(|| format!("{folder}: not in the AC1 install"))
                .and_then(|d| load::car_dir_vfs(&d, &[]))
                .and_then(|mut v| load::load(&mut v));
            let l = l.unwrap_or_else(|e| {
                eprintln!("could not load ac1:{folder}: {e}");
                crate::outpipe::exit(1);
            });
            if args.iter().any(|a| a == "--load-only") {
                return;
            }
            let opts = render::ViewOpts { title: format!("evoview - ac1:{folder}"), ..Default::default() };
            return run_or_shot(l.car, Some(l.skeleton), l.animations, &flag, opts);
        }
        if let Some(car_id) = flag("--car") {
            early(false, false);
            let mut sw = match livery::Switcher::from_package(&path, &car_id, base.as_deref()) {
                Ok(s) => s,
                Err(e) => {
                    eprintln!("could not load {car_id}: {e}");
                    crate::outpipe::exit(1);
                }
            };
            if args.iter().any(|a| a == "--list-liveries") {
                return livery::print_list(&sw.list);
            }
            // (EVOVIEW_BENCH_LIVERY=1: `livery next` on a bench's stdin too)
            let interactive = flag("--shot").is_none() && flag("--check").is_none()
                && (flag("--bench").is_none() || crate::envc::var_os("EVOVIEW_BENCH_LIVERY").is_some());
            if interactive {
                sw.keep_textures();
            }
            let l = match sw.load() {
                Ok(l) => l,
                Err(e) => {
                    eprintln!("could not load {car_id}: {e}");
                    crate::outpipe::exit(1);
                }
            };
            println!(
                "{car_id}: {} mesh(es), {} texture(s), {} material(s) in {:.2}s (no extraction)",
                l.car.meshes.len(), l.car.textures.len(), l.car.materials.len(),
                t0.elapsed().as_secs_f32());
            if args.iter().any(|a| a == "--load-only") {
                return;
            }
            let opts = render::ViewOpts {
                title: format!("evoview - {car_id}"),
                livery: interactive.then_some(sw),
                ..Default::default()
            };
            return run_or_shot(l.car, Some(l.skeleton), l.animations, &flag, opts);
        }
        match (load::list_package(&path), load::list_tracks(&path)) {
            (Ok(cars), Ok(tracks)) => {
                println!("{} car(s), {} track(s) in {}:", cars.len(), tracks.len(), path.display());
                for c in &cars { println!("  car    {c}"); }
                for t in &tracks { println!("  track  {t}"); }
            }
            (Err(e), _) => eprintln!("{e}"),
            _ => {}
        }
        return;
    }

    if path.is_dir() && args.iter().any(|a| a == "--track") {
        early(true, false);
        let base = flag("--base").map(PathBuf::from);
        let world = if args.iter().any(|a| a == "--circuit") {
            Some(false)
        } else if args.iter().any(|a| a == "--freeroam") {
            Some(true)
        } else {
            None
        };
        let l = match load::load_track_dir_opts(&path, base.as_deref(), world) {
            Ok(l) => l,
            Err(e) => {
                eprintln!("could not load track folder {}: {e}", path.display());
                crate::outpipe::exit(1);
            }
        };
        println!(
            "{}: {} mesh(es), {} texture(s), {} material(s) in {:.2}s",
            path.display(), l.car.meshes.len(), l.car.textures.len(),
            l.car.materials.len(), t0.elapsed().as_secs_f32());
        return run_or_shot(
            l.car, Some(l.skeleton), l.animations, &flag,
            render::ViewOpts {
                start_fly: true,
                ground: false,
                title: format!("evoview - {}", path.file_name().and_then(|s| s.to_str()).unwrap_or("track")),
                ..Default::default()
            },
        );
    }

    let interactive = flag("--shot").is_none() && flag("--bench").is_none() && flag("--check").is_none();
    let mut switcher = None;
    let (car, skeleton, animations) = if path.is_dir() {
        early(false, false);
        let loaded = livery::Switcher::from_dir(&path, &asset_roots).and_then(|mut sw| {
            if args.iter().any(|a| a == "--list-liveries") {
                livery::print_list(&sw.list);
                crate::outpipe::exit(0);
            }
            if interactive {
                sw.keep_textures();
            }
            let l = sw.load()?;
            switcher = interactive.then_some(sw);
            Ok(l)
        });
        match loaded {
            Ok(l) => (l.car, Some(l.skeleton), l.animations),
            Err(e) => {
                eprintln!("could not load car folder {}: {e}", path.display());
                crate::outpipe::exit(1);
            }
        }
    } else {
        eprintln!("nothing to show{}", if path.as_os_str().is_empty() { String::new() } else { format!(": {} is not a folder", path.display()) });
        eprintln!("pass a car folder (content/cars/<id>), or content.kspkg with --car or --track");
        crate::outpipe::exit(1);
    };
    println!(
        "{}: {} mesh(es), {} texture(s), {} material(s) in {:.2}s",
        path.display(),
        car.meshes.len(),
        car.textures.len(),
        car.materials.len(),
        t0.elapsed().as_secs_f32()
    );
    if !animations.is_empty() {
        println!(
            "animations: {}",
            animations
                .iter()
                .map(|a| format!("{} ({}f)", a.name, a.frames))
                .collect::<Vec<_>>()
                .join(", ")
        );
    }

    let title = format!("evoview - {}",
        path.file_name().and_then(|s| s.to_str()).unwrap_or("car"));
    run_or_shot(car, skeleton, animations, &flag,
                render::ViewOpts { title, livery: switcher, ..Default::default() });
}

fn run_or_shot(
    car: asset::Car,
    skeleton: Option<load::Skeleton>,
    animations: Vec<load::Animation>,
    flag: &dyn Fn(&str) -> Option<String>,
    mut opts: render::ViewOpts,
) {
    // everything before the renderer starts: archive, decode, assembly
    perf::add("content load (wall)", perf::since_start());
    if args_has_fly() {
        opts.start_fly = true;
    }
    println!(
        "content: tyres={} rims={} anims={} bones={}",
        car.meshes.iter().filter(|m| m.name.starts_with("tyre_")).count(),
        car.meshes.iter().filter(|m| m.name.starts_with("rim_")).count(),
        animations.len(),
        skeleton.as_ref().map(|s| s.bones.len()).unwrap_or(0)
    );
    // --bench <seconds>: fixed orbit through the real renderer, then stats.
    if let Some(secs) = flag("--bench").and_then(|v| v.parse::<f32>().ok()) {
        let (width, height) = flag("--size")
            .and_then(|s| {
                let (a, b) = s.split_once('x')?;
                Some((a.parse().ok()?, b.parse().ok()?))
            })
            .unwrap_or((1600, 900));
        let name = flag("--car")
            .or_else(|| flag("--track"))
            .or_else(|| std::env::args().nth(1))
            .unwrap_or_default();
        let shot = flag("--bench-shot").map(PathBuf::from);
        opts.bench = Some(bench::Opts { seconds: secs, width, height, name, shot });
    }
    // --check report.json: sweep every input and report what looks broken
    // a track's --check: one headless frame builds every material, then the
    // guesses are the report (strict.rs)
    let track_check = flag("--check").filter(|_| car.track_env.is_some());
    if let Some(out) = flag("--check").filter(|_| car.track_env.is_none()) {
        let name = flag("--car").or_else(|| std::env::args().nth(1)).unwrap_or_default();
        // --sheet <dir | file.png> (look-anim's spelling) or --check-sheet
        let sheet = flag("--sheet").or_else(|| flag("--check-sheet")).map(PathBuf::from);
        check::run(car, skeleton, &name, &PathBuf::from(out), sheet.as_deref());
        return;
    }
    let shot_out = flag("--shot").or_else(|| track_check.as_ref()
        .map(|_| std::env::temp_dir().join("evoview_track_check.png").to_string_lossy().into_owned()));
    if let Some(out) = shot_out {
        let (w, h) = flag("--size")
            .and_then(|s| {
                let (a, b) = s.split_once('x')?;
                Some((a.parse().ok()?, b.parse().ok()?))
            })
            .unwrap_or((1600, 1000));
        // A contact sheet wants to be seen square on; an orbit angle wastes
        // most of the frame on foreshortening and hides the far columns.
        let (dy, dp) = if crate::grid::wanted() {
            (std::f32::consts::FRAC_PI_2, 0.0f32)
        } else {
            (2.5f32, 0.35f32)
        };
        let yaw = flag("--yaw").and_then(|v| v.parse().ok()).unwrap_or(dy);
        let pitch = flag("--pitch").and_then(|v| v.parse().ok()).unwrap_or(dp);
        // Zoom and a look-at point, so a detail can be inspected without
        // cropping a wide render down to a handful of pixels.
        // The framing margin is sized for a car with a wing and a shadow; a
        // flat sheet just wants to fill the frame.
        let dz = if crate::grid::wanted() { 1.7f32 } else { 1.0f32 };
        let zoom = flag("--zoom").and_then(|v| v.parse().ok()).unwrap_or(dz);
        let at = flag("--at").and_then(|s| {
            let v: Vec<f32> = s.split(',').filter_map(|x| x.parse().ok()).collect();
            (v.len() == 3).then(|| glam::Vec3::new(v[0], v[1], v[2]))
        });
        // --anim <substring> --time <seconds> renders a posed frame
        let pose = flag("--anim").and_then(|want| {
            let skel = skeleton.as_ref()?;
            let a = animations
                .iter()
                .find(|a| a.name.to_lowercase().contains(&want.to_lowercase()))?;
            let t = flag("--time").and_then(|v| v.parse().ok()).unwrap_or(0.5f32);
            println!("posing {} at {t}s ({} frames @ {} fps)", a.name, a.frames, a.fps);
            Some(skel.pose(Some(a), t))
        });
        // --cam: an absolute car-space camera (see camfile.rs) instead of the orbit
        let cockpit = car.fx.as_ref().and_then(|f| f.actor.cockpit_cam).map(|(p, _)| glam::Vec3::from(p));
        if let Some(c) = cockpit {
            println!("cockpit camera at ({:.3}, {:.3}, {:.3})", c.x, c.y, c.z);
        }
        let view = flag("--cam").map(|spec| camfile::view_from(&spec, w as f32 / h as f32, cockpit)
            .unwrap_or_else(|e| { eprintln!("{e}"); crate::outpipe::exit(2) }));
        // --demo T: the scripted drive at T seconds; --frames N --fps F turns
        // it into a numbered sequence (out-0000.png ...) from one upload
        let rig = skeleton.as_ref().and_then(|s| s.rig.as_deref());
        // a still with EVOVIEW_RPM / _SPEED / _GEAR set: the rig (needles,
        // shifter) posed for that state too, not only the effects and dash
        let pose = pose.or_else(|| {
            let rig = rig?;
            let st = fxstate::FxState::from_env();
            let set = ["EVOVIEW_RPM", "EVOVIEW_SPEED", "EVOVIEW_GEAR"].iter().any(|k| crate::envc::var_os(k).is_some());
            if !set {
                return None;
            }
            let mut inp = crate::carrig::Inputs::rest(rig.slots.len());
            inp.cs.rpm = st.rpm;
            inp.cs.speed_mps = st.speed_mps;
            inp.cs.gear = st.gear;
            inp.cs.throttle = st.throttle;
            inp.cs.brake = st.brake;
            inp.cs.rpm_limit = 7000.0;
            // the dash's stand-ins (dash.rs eval_binding, ac1 instruments)
            inp.fuel_l = 42.0;
            inp.water_c = 88.0;
            inp.oil_c = 102.0;
            println!("rig posed at {:.0} rpm, {:.0} km/h, gear {}", st.rpm, st.speed_mps * 3.6, st.gear);
            Some(rig.pose(&inp))
        });
        if let (Some(t), Some(rig)) = (flag("--demo").and_then(|v| v.parse::<f32>().ok()), rig) {
            let n: usize = flag("--frames").and_then(|v| v.parse().ok()).unwrap_or(1).max(1);
            let fps: f32 = flag("--fps").and_then(|v| v.parse().ok()).unwrap_or(30.0);
            let mut d = drive::Drive::new(rig);
            // the effects follow the car (fxstate.rs follow_car): pre-roll
            // in small steps so disc heat and blinkers have their history
            let mut fx = fxstate::FxState::from_env();
            let mut fxs = Vec::with_capacity(n);
            let mut now = 0.0f32;
            while now < t - 1e-4 {
                let step = (1.0 / 30.0f32).min(t - now);
                drive::demo_run(&mut d, rig, now, now + step);
                now += step;
                fx.time = now;
                fx.follow_car(&d.cs, step);
            }
            let outp = PathBuf::from(&out);
            let mut frames = Vec::with_capacity(n);
            for i in 0..n {
                if i > 0 {
                    let now = t + (i - 1) as f32 / fps;
                    drive::demo_run(&mut d, rig, now, now + 1.0 / fps);
                    fx.time = now + 1.0 / fps;
                    fx.follow_car(&d.cs, 1.0 / fps);
                }
                fxs.push(Some(fx));
                let inp = d.inputs(rig);
                let path = if n == 1 {
                    outp.clone()
                } else {
                    let stem = outp.file_stem().and_then(|s| s.to_str()).unwrap_or("frame");
                    outp.with_file_name(format!("{stem}-{i:04}.png"))
                };
                if i == 0 {
                    let (pd, rd) = d.attitude_deg();
                    println!("demo t={t:.2}s: {:.0} km/h, gear {}, {:.0} rpm, steer {:+.2}, thr {:.2} brk {:.2}, pitch {pd:+.2} roll {rd:+.2} deg",
                             d.cs.speed_mps * 3.6, d.cs.gear, d.cs.rpm, d.cs.steer, d.cs.throttle, d.cs.brake);
                }
                frames.push((Some(rig.pose(&inp)), path));
            }
            pollster::block_on(shot::shot_frames_fx(
                car, frames, fxs, Some(1.0 / fps), w, h, yaw, pitch, zoom, at, opts.start_fly, view));
            return;
        }
        pollster::block_on(shot::shot(
            car, &PathBuf::from(out), w, h, yaw, pitch, zoom, at, pose,
            opts.start_fly, view));
        if let Some(rep) = &track_check {
            let name = flag("--track").or_else(|| std::env::args().nth(1)).unwrap_or_default();
            strict::write_report(std::path::Path::new(rep), &name);
        }
    } else {
        opts.drive = if flag("--demo").is_some() || std::env::args().any(|a| a == "--demo") {
            2
        } else if std::env::args().any(|a| a == "--drive") {
            1
        } else {
            0
        };
        pollster::block_on(render::run(car, skeleton, animations, opts));
    }
}

fn replay_car(rp: &PathBuf, pkg: &PathBuf, base: Option<&std::path::Path>,
              flag: &dyn Fn(&str) -> Option<String>) {
    let rep = match replay::Replay::load(rp) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("could not read replay {}: {e}", rp.display());
            crate::outpipe::exit(1);
        }
    };
    let car = flag("--car").and_then(|v| v.parse::<usize>().ok()).unwrap_or_else(|| {
        (0..rep.cars.len()).find(|&i| !rep.is_placeholder(i) && rep.cars[i].model.is_some()).unwrap_or(0)
    });
    let model = rep.cars.get(car).and_then(|c| c.model.clone()).unwrap_or_else(|| rep.model.clone());
    println!("replay car {car}: {model}, {:.0}s", if car < rep.cars.len() { rep.span(car).1 } else { 0.0 });
    let l = match load::load_from_package(pkg, &model, base) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("could not load {model}: {e}");
            crate::outpipe::exit(1);
        }
    };
    if crate::envc::var_os("EVOVIEW_REPLAY_DUMP").is_some() {
        let span = if car < rep.cars.len() { rep.span(car).1 } else { 0.0 };
        let mut t = 0.0;
        while t < span {
            if let Some(tel) = rep.telemetry(car, t) {
                println!("t {t:6.1} v {:6.1} km/h wheel {:6.1} km/h stamp {:7.2} rpm {:6.0} gear {} steer {:+7.1} thr {:.2} brk {:.2}",
                         rep.speed(car, t) * 3.6, tel.wheel.iter().sum::<f32>() / 4.0 * 0.33 * 3.6, tel.time,
                         tel.rpm, tel.gear, tel.steer_deg, tel.throttle, tel.brake);
            }
            t += 2.0;
        }
        return;
    }
    let mut feed = drive::ReplayFeed::new(rep, car);
    let Some(rig) = l.skeleton.rig.as_deref() else {
        eprintln!("{model}: no rig");
        crate::outpipe::exit(1);
    };
    if let Some(out) = flag("--shot") {
        let t: f32 = flag("--time").and_then(|v| v.parse().ok()).unwrap_or(10.0);
        let n: usize = flag("--frames").and_then(|v| v.parse().ok()).unwrap_or(1).max(1);
        let fps: f32 = flag("--fps").and_then(|v| v.parse().ok()).unwrap_or(30.0);
        let (w, h) = flag("--size")
            .and_then(|s| {
                let (a, b) = s.split_once('x')?;
                Some((a.parse().ok()?, b.parse().ok()?))
            })
            .unwrap_or((1280, 800));
        let yaw = flag("--yaw").and_then(|v| v.parse().ok()).unwrap_or(2.5f32);
        let pitch = flag("--pitch").and_then(|v| v.parse().ok()).unwrap_or(0.35f32);
        let zoom = flag("--zoom").and_then(|v| v.parse().ok()).unwrap_or(1.0f32);
        let view = flag("--cam").map(|spec| camfile::view(&spec, w as f32 / h as f32)
            .unwrap_or_else(|e| { eprintln!("{e}"); crate::outpipe::exit(2) }));
        let mut d = drive::Drive::new(rig);
        // settle the springs on the seconds before
        let mut tt = (t - 3.0).max(0.0);
        while tt < t {
            feed.apply(&mut d, rig, tt, 1.0 / 60.0);
            tt += 1.0 / 60.0;
        }
        let outp = PathBuf::from(&out);
        let mut frames = Vec::new();
        for i in 0..n {
            if i > 0 {
                for _ in 0..2 {
                    tt += 0.5 / fps;
                    feed.apply(&mut d, rig, tt, 0.5 / fps);
                }
            }
            if i == 0 {
                println!("replay t={t:.2}s: {:.0} km/h, gear {}, {:.0} rpm, steer {:+.2}, thr {:.2} brk {:.2}",
                         d.cs.speed_mps * 3.6, d.cs.gear, d.cs.rpm, d.cs.steer, d.cs.throttle, d.cs.brake);
            }
            let path = if n == 1 {
                outp.clone()
            } else {
                let stem = outp.file_stem().and_then(|s| s.to_str()).unwrap_or("frame");
                outp.with_file_name(format!("{stem}-{i:04}.png"))
            };
            frames.push((Some(rig.pose(&d.inputs(rig))), path));
        }
        pollster::block_on(shot::shot_frames(l.car, frames, w, h, yaw, pitch, zoom, None, false, view));
        return;
    }
    let opts = render::ViewOpts {
        title: format!("evoview - {model} (replay car {car})"),
        drive: 3,
        replay_feed: Some(feed),
        ..Default::default()
    };
    pollster::block_on(render::run(l.car, Some(l.skeleton), l.animations, opts));
}

fn args_has_fly() -> bool {
    std::env::args().any(|a| a == "--fly")
}

/// Load one car's banks through the game's FMOD and print what they contain.
fn fmod_probe(pkg: &PathBuf, model: &str) {
    let dir = pkg.parent().unwrap_or(std::path::Path::new("."));
    let p = match pkg::Package::open(pkg) {
        Ok(p) => p,
        Err(e) => { eprintln!("{e}"); crate::outpipe::exit(1); }
    };
    let grab = |name: &str| -> Vec<u8> {
        match p.by_path.get(&format!("content\\sfx\\{name}")).copied() {
            Some(e) => p.read(e),
            None => { eprintln!("missing content\\sfx\\{name}"); Vec::new() }
        }
    };
    let master = grab("master_bank.bank");
    let strings = grab("master_bank.strings.bank");
    let car = grab(&format!("{}.bank", model.to_ascii_lowercase()));
    println!("banks: master {}B, strings {}B, {model} {}B",
             master.len(), strings.len(), car.len());
    let mut f = match fmodsys::Fmod::new(dir) {
        Ok(f) => f,
        Err(e) => { eprintln!("FMOD: {e}"); crate::outpipe::exit(1); }
    };
    match f.load_banks(&master, &strings, &car) {
        Ok(events) => {
            println!("{} event(s) in {model}:", events.len());
            for e in &events {
                println!("   {e}");
            }
            // Try the engine event and see which parameter names it takes.
            if let Some(ev) = events.iter().find(|e| e.contains("engine_ext"))
                .or_else(|| events.iter().find(|e| e.contains("engine")))
            {
                let cands = ["rpm", "RPM", "Rpm", "engine_rpm", "load", "Load",
                             "throttle", "Throttle", "gas", "gear", "Gear",
                             "speed", "Speed", "tyre_load", "limiter", "clutch",
                             "distance", "Distance", "boost", "turbo"];
                match f.play(ev, &cands) {
                    Ok(()) => {
                        println!("playing {ev}");
                        for name in f.params.clone() {
                            match f.param_range(&name) {
                                Some((lo, hi, def)) => println!(
                                    "  param {name:10} {lo:9.1} .. {hi:9.1}  default {def:.1}"),
                                None => println!("  param {name:10} (no range)"),
                            }
                        }
                        let g = f.global_params();
                        println!("{} global parameter(s):", g.len());
                        for (n, lo, hi) in g {
                            println!("  global {n:22} {lo:9.1} .. {hi:9.1}");
                        }
                    }
                    Err(e) => eprintln!("\ncould not play {ev}: {e}"),
                }
            }
        }
        Err(e) => eprintln!("bank load: {e}"),
    }
}

/// Load a replay's track and cars and play it back.
fn play_donut(pkg: &PathBuf, base: Option<PathBuf>, track: &str, flag: &dyn Fn(&str) -> Option<String>) {
    let t0 = std::time::Instant::now();
    let model = flag("--car-id").unwrap_or_else(|| "ks_toyota_supra_mkiv".into());
    let n: usize = flag("--cars").and_then(|v| v.parse().ok()).unwrap_or(5);
    let env3 = crate::envc::var("EVOVIEW_DONUT").ok().map(|s| s.split(',').filter_map(|x| x.trim().parse::<f32>().ok()).collect::<Vec<_>>());
    let (centre, radius) = match env3.as_deref() {
        Some([x, z, r]) => (glam::Vec3::new(*x, 0.0, *z), *r),
        _ => (trackdrive::spawn_point(pkg, track).map_or(glam::Vec3::ZERO, |p| p.0), 9.0),
    };
    let mut d = replay::Donut {
        centre, radius, speed: flag("--speed").and_then(|v| v.parse().ok()).unwrap_or(9.0), angle: 48.0, seconds: 30.0,
        wheelbase: 2.55, track_width: 1.52, tyre_radius: 0.33,
        variation: flag("--variation").and_then(|v| v.parse().ok()).unwrap_or(1.0),
    };
    // first flat, to load the track and cars; then again on the ground
    let flat = replay::Replay::donut(track, &model, n, &d, &|_, _| None);
    let scene = match replayscene::Scene::build(&flat, pkg, base.as_deref()) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("could not build the donut scene: {e}");
            crate::outpipe::exit(1);
        }
    };
    let rep = match scene.car.track_env.as_deref().and_then(|e| e.collision.as_ref().map(|c| (c, e.surface_defs.clone()))) {
        Some((c, defs)) => {
            let g = trackdrive::Ground::new(c, &defs);
            let top = 1.0e4;
            d.centre.y = g.probe(centre.x, centre.z, top).map_or(0.0, |h| h.y);
            replay::Replay::donut(track, &model, n, &d, &|x, z| g.probe(x, z, top).map(|h| h.y))
        }
        None => flat,
    };
    println!("donut: {n} x {model} on {track} round ({:.1}, {:.1}, {:.1}) r {radius} m, {:.1}s",
             d.centre.x, d.centre.y, d.centre.z, t0.elapsed().as_secs_f32());
    play_loaded(rep, scene, format!("donut on {track}"), pkg, base, flag);
}

fn play_convoy(pkg: &PathBuf, base: Option<PathBuf>, track: &str, flag: &dyn Fn(&str) -> Option<String>) {
    let t0 = std::time::Instant::now();
    let models: Vec<String> = flag("--models").unwrap_or_else(|| "ks_bmw_m4_gt3".into())
        .split(',').map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect();
    let n: usize = flag("--cars").and_then(|v| v.parse().ok()).unwrap_or(models.len());
    let line = trackdrive::racing_line_layout(pkg, track, flag("--layout").as_deref());
    if line.len() < 8 {
        eprintln!("no racing line for {track} (layout {:?})", flag("--layout"));
        crate::outpipe::exit(1);
    }
    let f2 = |name: &str, d: f32| flag(name).and_then(|v| v.parse::<f32>().ok()).unwrap_or(d);
    // start --lead metres before the line point nearest --at
    let mut acc = 0.0f32;
    let mut best = (f32::MAX, 0.0f32);
    let atp = flag("--at").map(|s| s.split(',').filter_map(|x| x.trim().parse::<f32>().ok()).collect::<Vec<_>>());
    for i in 0..line.len() {
        if let Some([x, z]) = atp.as_deref() {
            let d = (line[i].x - x).powi(2) + (line[i].z - z).powi(2);
            if d < best.0 {
                best = (d, acc);
            }
        }
        acc += (line[(i + 1) % line.len()] - line[i]).length();
    }
    let mut c = replay::Convoy {
        line, start_s: best.1 - f2("--lead", 60.0), speed: f2("--speed", 22.0), gap: f2("--gap", 11.0),
        seconds: f2("--seconds", 20.0), wheelbase: 2.65, track_width: 1.6, tyre_radius: 0.34,
    };
    let flat = replay::Replay::convoy(track, &models, n, &c, &|_, _, _| None);
    let scene = match replayscene::Scene::build(&flat, pkg, base.as_deref()) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("could not build the convoy scene: {e}");
            crate::outpipe::exit(1);
        }
    };
    // the cars' own footprint (the first model's wheels): an F2004 is
    // 3.1 m between the axles, not a GT3's 2.65
    if let Some(s) = scene.slots.first() {
        let w = s.centres;
        let wb = ((w[0].z + w[1].z) - (w[2].z + w[3].z)).abs() * 0.5;
        let tw = ((w[0].x - w[1].x).abs() + (w[2].x - w[3].x).abs()) * 0.5;
        if (1.5..4.5).contains(&wb) && (1.0..2.5).contains(&tw) {
            (c.wheelbase, c.track_width, c.tyre_radius) = (wb, tw, s.radius.clamp(0.25, 0.45));
            println!("convoy: footprint {wb:.2} m x {tw:.2} m, tyre r {:.2} ({})", c.tyre_radius, s.model);
        }
    }
    let rep = match scene.car.track_env.as_deref().and_then(|e| e.collision.as_ref().map(|col| (col, e.surface_defs.clone()))) {
        Some((col, defs)) => {
            let g = trackdrive::Ground::new(col, &defs);
            // the line itself on the ground too (it is recorded a little high)
            for p in c.line.iter_mut() {
                if let Some(h) = g.probe(p.x, p.z, p.y + 3.0) {
                    p.y = h.y;
                }
            }
            replay::Replay::convoy(track, &models, n, &c, &|x, z, top| g.probe(x, z, top).map(|h| h.y))
        }
        None => flat,
    };
    // EVOVIEW_LINE_DUMP: the grounded line every 10 m around --at (camera placing)
    if crate::envc::var_os("EVOVIEW_LINE_DUMP").is_some() {
        let mut acc = 0.0f32;
        let mut next = best.1 - 150.0;
        for i in 0..c.line.len() {
            if acc >= next && acc <= best.1 + 250.0 {
                let p = c.line[i];
                println!("LINE s {:+.0} ({:.1}, {:.1}, {:.1})", acc - best.1, p.x, p.y, p.z);
                next = acc + 10.0;
            }
            acc += (c.line[(i + 1) % c.line.len()] - c.line[i]).length();
        }
    }
    println!("convoy: {n} car(s) of {} model(s) on {track}, from {:.0} m, {:.1}s", models.len(), c.start_s, t0.elapsed().as_secs_f32());
    play_loaded(rep, scene, format!("convoy on {track}"), pkg, base, flag);
}

fn play_replay(path: &PathBuf, pkg: &PathBuf, base: Option<PathBuf>) {
    let rep = match replay::Replay::load(path) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("could not read replay {}: {e}", path.display());
            crate::outpipe::exit(1);
        }
    };
    println!(
        "{}: {} car(s) on {}, {:.0}s captured",
        path.file_name().and_then(|s| s.to_str()).unwrap_or("replay"),
        rep.cars.len(), rep.track.as_deref().unwrap_or("?"), rep.captured());
    let scene = match replayscene::Scene::build(&rep, pkg, base.as_deref()) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("could not build the replay scene: {e}");
            crate::outpipe::exit(1);
        }
    };
    let name = path.file_stem().and_then(|s| s.to_str()).unwrap_or("replay").to_string();
    let flag = |name: &str| -> Option<String> {
        let a: Vec<String> = std::env::args().collect();
        a.iter().position(|x| x == name).and_then(|i| a.get(i + 1)).cloned()
    };
    play_loaded(rep, scene, name, pkg, base, &flag);
}

fn play_loaded(rep: replay::Replay, mut scene: replayscene::Scene, name: String, pkg: &PathBuf,
               _base: Option<PathBuf>, flag: &dyn Fn(&str) -> Option<String>) {
    let t0 = std::time::Instant::now();
    for s in &scene.slots {
        println!("  {} x{}", s.model, s.cars.len());
    }
    let at = flag("--time").and_then(|v| v.parse::<f32>().ok()).unwrap_or(0.0);
    let wheels = replayscene::Wheels::build(&rep);
    scene.pose_at(&rep, &wheels, at);
    let focus = rep
        .cars
        .iter()
        .enumerate()
        .filter(|(i, _)| !rep.is_placeholder(*i))
        .filter_map(|(i, _)| rep.sample(i, at).map(|p| p.pos))
        // ⚠ A car can be sitting exactly at the origin at this instant even
        // though it drives later (spawning, or in the pits). Averaging those
        // in drags the camera off the pack and below the track.
        .filter(|p| p.length_squared() > 1.0)
        .fold((glam::Vec3::ZERO, 0.0f32), |(s, n), p| (s + p, n + 1.0));
    let mut focus = (focus.1 > 0.0).then(|| focus.0 / focus.1).or_else(|| scene.start_focus(&rep));
    // --car N centres on one driver instead of the pack, for looking at a
    // single car closely.
    if let Some(n) = flag("--car").and_then(|v| v.parse::<usize>().ok()) {
        if let Some(p) = rep.sample(n, at) {
            focus = Some(p.pos);
        }
    }
    if let Some(f) = focus {
        println!("cars centre on ({:.1}, {:.1}, {:.1}) at t={at}s", f.x, f.y, f.z);
    }
    println!("loaded in {:.1}s", t0.elapsed().as_secs_f32());

    // A still of the replay at `--time`, for checking playback without a human
    // watching the window.
    if let Some(out) = flag("--shot") {
        let (w, h) = flag("--size")
            .and_then(|s| {
                let (a, b) = s.split_once('x')?;
                Some((a.parse().ok()?, b.parse().ok()?))
            })
            .unwrap_or((1600, 1000));
        let eye = focus.unwrap_or(glam::Vec3::ZERO);
        // --view puts a follow camera on the car chosen by --car, so each
        // replay camera can be checked as a still.
        let view = flag("--view").and_then(|name| {
            let mode = match name.as_str() {
                "chase" => camera::Follow::Chase,
                "onboard" => camera::Follow::Onboard,
                "side" => camera::Follow::Side,
                "orbit" => camera::Follow::Orbit,
                _ => return None,
            };
            let ci = flag("--car").and_then(|v| v.parse::<usize>().ok()).unwrap_or(0);
            let p = rep.sample(ci, at)?;
            Some(mode.view_proj(w as f32 / h as f32, p.pos, p.forward, p.up, p.right, at))
        });
        pollster::block_on(shot::shot(
            scene.car, &PathBuf::from(out), w, h,
            flag("--yaw").and_then(|v| v.parse().ok()).unwrap_or(2.5f32),
            flag("--pitch").and_then(|v| v.parse().ok()).unwrap_or(0.35f32),
            flag("--zoom").and_then(|v| v.parse().ok()).unwrap_or(1.0f32),
            Some(eye), None, true, view));
        return;
    }
    let tv_cams = rep.track.as_deref().map(|t| cams::load_tv(pkg, t));
    // laps and the running order (EVOVIEW_REPLAY_TIMING=0: none)
    let timing = if crate::envc::var("EVOVIEW_REPLAY_TIMING").map_or(true, |v| v != "0") {
        replaytiming::ReplayTiming::compute(&rep, pkg).map(std::sync::Arc::new)
    } else {
        None
    };
    let title = format!("evoview - {name}");
    let bench = flag("--bench").and_then(|v| v.parse::<f32>().ok()).map(|secs| {
        let (width, height) = flag("--size").and_then(|s| {
            let (a, b) = s.split_once('x')?;
            Some((a.parse().ok()?, b.parse().ok()?))
        }).unwrap_or((1280, 720));
        bench::Opts { seconds: secs, width, height, name: name.clone(), shot: flag("--bench-shot").map(PathBuf::from) }
    });
    pollster::block_on(render::run(
        scene.car, None, Vec::new(),
        render::ViewOpts {
            start_fly: true,
            ground: false,
            title,
            playback: Some(render::Playback {
                replay: rep, slots: scene.slots, wheels, start: at, timing,
            }),
            drive: 0,
            replay_feed: None,
            pkg: Some(pkg.clone()),
            focus,
            bench,
            livery: None,
            track_drive: None,
            // the track's TV cameras, where it has them (replays open on them)
            tv: tv_cams.filter(|c| !c.is_empty()).map(cams::TvDirector::new),
            line_driver: None,
            car_id: None,
            track_id: None,
            freeroam: false,
            places: Vec::new(),
            pits: None,
            laps: None,
            race: None,
            ai_slots: Vec::new(),
            mp: None,
            edit: None,
        },
    ));
}

/// A car driven on a track: the track and the car merged into one scene, the
/// car's physics from its own data, the ground from the track's colliders.
fn drive_on_track(pkg: &PathBuf, base: Option<&std::path::Path>, track: &str, car_id: &str,
                  flag: &dyn Fn(&str) -> Option<String>) {
    let t0 = std::time::Instant::now();
    // --ai N / EVOVIEW_AI=N: opponents (race.rs), one model slot each
    let n_ai = stress::cars().unwrap_or_else(|| flag("--ai").and_then(|v| v.parse::<usize>().ok()).map_or_else(race::env_count, |n| n.min(race::NAMES.len())));
    load::RACE.store(n_ai > 0 || crate::envc::var("EVOVIEW_RACE_SET").is_ok_and(|v| v == "1"), std::sync::atomic::Ordering::Relaxed);
    // EVOVIEW_MP=host:port: online (mp.rs); the other players are drawn in
    // EVOVIEW_MP_CARS render slots (4) of EVOVIEW_AI_CARS or this car's model
    let mp_addr = crate::envc::var("EVOVIEW_MP").ok().filter(|v| !v.is_empty());
    // online: join first - the other players' cars decide what is loaded
    let mp = mp_addr.and_then(|addr| {
        // evonet (evoview's own server): any car evoview drives, AC1 included;
        // the others see our AC1 skin or our EVO car's final state
        if let Some(a) = mp::evonet::addr_of(&addr) {
            let name = crate::envc::var("EVOVIEW_MP_NAME").ok().map(|v| v.trim().chars().take(32).collect::<String>())
                .filter(|v| !v.is_empty())
                .or_else(|| mp::steam_user().map(|s| s.1).filter(|n| !n.is_empty()))
                .unwrap_or_else(|| "evoview driver".into());
            let look = if ac1::is_ac1(car_id) {
                ac1::parse(car_id).and_then(|(f, _)| ac1::car_dir(&f)).and_then(|d| ac1::car::pick_skin(&d))
                    .and_then(|p| p.file_name().map(|n| n.to_string_lossy().into_owned().into_bytes())).unwrap_or_default()
            } else {
                mp::car_final_state(pkg, car_id).map(|f| f.0).unwrap_or_default()
            };
            println!("mp: joining evonet {a} as {name:?} in {car_id}");
            return Some(mp::Mp::start_evonet(a.to_string(), name, car_id.to_string(), look));
        }
        let Some((fs, mech)) = mp::car_final_state(pkg, car_id) else {
            return Some(mp::Mp::failed(format!("could not join: no spawn preset (.carfinalstate) found for {car_id}")));
        };
        // EVOVIEW_MP_NAME (the evoview tab's Driver name), else the Steam
        // account signed in here; its id is who we join as
        let steam = mp::steam_user();
        let user = crate::envc::var("EVOVIEW_MP_USER").ok().filter(|v| !v.is_empty())
            .or_else(|| steam.as_ref().map(|s| s.0.clone()))
            .unwrap_or_else(|| "76561190000000000".into());
        let name = crate::envc::var("EVOVIEW_MP_NAME").ok().map(|v| v.trim().chars().take(32).collect::<String>())
            .filter(|v| !v.is_empty())
            .or_else(|| steam.as_ref().map(|s| s.1.clone()).filter(|n| !n.is_empty()))
            .unwrap_or_else(|| "evoview driver".into());
        println!("mp: joining {addr} as {name:?}");
        let m = mp::Mp::start(addr, user, name, fs, mech);
        // the aids reported until the frame loop takes over (render.rs): the
        // rig car's from the user's EVO assist preset; the simple drive model
        // is an automatic
        let a = carphys::Assists::read();
        let rig = crate::envc::var_os("EVOVIEW_RIGCAR").is_some();
        let manual = crate::envc::var_os("EVOVIEW_MANUAL").is_some();
        m.set_assists(mp::Assists {
            auto_gear: if rig { a.gear && !manual } else { true },
            auto_blip: !rig || a.blip,
            auto_clutch: !rig || a.clutch_changes,
            auto_clutch_on_start: !rig || a.clutch_start,
            auto_steer: 0.0,
        });
        Some(m)
    }).or_else(|| stress::joins().map(|(n, at, gap)| mp::Mp::fake(pkg, &stress::join_models(), n, at, gap, stress::join_swap())));
    // EVOVIEW_STRESS join=N: the stand-in session has no roster at start
    let real_mp = mp.as_ref().filter(|m| !m.is_fake());
    let (ai_models, ai_own) = match real_mp {
        Some(m) => {
            let r = mp_models(pkg, car_id, m);
            // the VRAM the other cars will take, kept from the track: each
            // listed player's own look, the spares' one, and the late joiners
            let own = r.1.iter().filter(|o| o.is_some()).count();
            let plain: std::collections::HashSet<&String> = r.0.iter().zip(&r.1).filter(|(_, o)| o.is_none()).map(|(m, _)| m).collect();
            vram::reserve_cars(own + plain.len(), mp::MAX_LATE);
            r
        }
        // EVOVIEW_AI_OWN=<file>: every opponent wears that CarFinalStateData
        // (a player's look captured online) - checks of the online liveries
        None => (race::models(car_id, n_ai), crate::envc::var("EVOVIEW_AI_OWN").ok()
            .and_then(|f| std::fs::read(f).ok()).map_or(Vec::new(), |b| vec![Some(b); n_ai])),
    };
    // online: the server's track, whatever the evoview tab had picked
    let server_track = real_mp.and_then(|m| m.track());
    let track: &str = match server_track.as_deref() {
        Some(t) if !t.eq_ignore_ascii_case(track) => {
            println!("mp: the server runs {t}; loading that instead of {track}");
            t
        }
        _ => track,
    };
    // online: the server's layout - its containers, and the layout id its
    // layout_<id>.scene names (the racing line and the name rules follow it)
    if let Some(m) = real_mp {
        let cs = m.containers();
        let lay = cs.iter().filter_map(|c| {
            let b = c.rsplit(['\\', '/']).next()?.to_lowercase();
            b.strip_prefix("layout_")?.strip_suffix(".scene").map(str::to_string)
        // the server's text into set_var (a NUL panicked the join)
        }).filter(|l| mp::ident_ok(l)).next();
        if let Some(l) = lay {
            println!("mp: the server runs layout {l}");
            crate::envc::set_var("EVOVIEW_LAYOUT", l);
        }
        *load::SESSION_CONTAINERS.write().unwrap() = cs;
        // evonet: the layout the server named (an EVO track's)
        if let Some(l) = m.net_layout().filter(|_| !ac1::is_ac1(track)) {
            println!("mp: the server runs layout {l}");
            crate::envc::set_var("EVOVIEW_LAYOUT", l);
        }
    }
    // the output size the VRAM plan counts on (vram.rs)
    let px = if flag("--bench").is_some() {
        flag("--size").and_then(|s| {
            let (a, b) = s.split_once('x')?;
            Some(a.parse::<u64>().ok()? * b.parse::<u64>().ok()?)
        }).unwrap_or(1280 * 720)
    } else {
        vram::screen_px()
    };
    vram::TARGET_PX.store(px, std::sync::atomic::Ordering::Relaxed);
    // free-roam traffic: its graph now, so the track load adds its vehicles
    if mp.is_none() {
        traffic::prepare(pkg, track, freeroam::enabled(track));
    }
    let (mut scene, mut car_vfs, ai_vfs, ai_place) = match replayscene::Scene::build_race(pkg, base, track, car_id, &ai_models, &ai_own) {
        Ok(s) => s,
        // [ac1 physics] AC1 content the scene loader cannot read: a physics-only scene
        Err(e) if ac1::is_ac1(track) || ac1::is_ac1(car_id) => match ac1::drive::scene(pkg, base, track, car_id) {
            Ok(s) => {
                println!("ac1: the scene loader said: {e}");
                s
            }
            Err(e2) => {
                eprintln!("could not load: {e}; ac1: {e2}");
                crate::outpipe::exit(1);
            }
        },
        Err(e) => {
            eprintln!("could not load: {e}");
            crate::outpipe::exit(1);
        }
    };
    crate::perf::stamp("scene built");
    // [ac1 physics] an AC1 car: physics + aero from its own data; an AC1 track's collision
    let ac1_car = ac1::drive::physics(pkg, car_id);
    ac1::drive::ensure_track_env(&mut scene, track);
    let phys = match &ac1_car { Some((p, _)) => Some(p.clone()), None => carphys::Physics::read(&mut car_vfs) };
    let phys_pits = phys.clone();
    let (aero, aero_maps, wing_dmg, drs) = match ac1_car {
        Some((_, a)) => a,
        None => phys.as_ref().map(|p| {
            let (k, dmg, drs) = lapsim::aero_full(&mut car_vfs, p);
            (k, lapsim::aero_maps(&mut car_vfs, p).map(std::sync::Arc::new), dmg, drs)
        }).unwrap_or_default(),
    };
    let env = scene.car.track_env.as_deref();
    let Some(coll) = env.and_then(|e| e.collision.as_ref()) else {
        eprintln!("{track}: no collision surfaces found");
        crate::outpipe::exit(1);
    };
    // built on a thread while the cars loaded (Scene::build_race)
    let ground = match scene.ground.take() {
        Some(g) => g,
        None => std::sync::Arc::new(trackdrive::Ground::new(coll, &env.map(|e| e.surface_defs.clone()).unwrap_or_default())),
    };
    crate::perf::stamp("player physics + ground");
    let mut slot = scene.slots[0].clone();
    // the player's tyres flex (tyreflex.rs; EVOVIEW_TYRE_FLEX=0: rigid, lifted)
    slot.tyre_flex = crate::tyreflex::on() && scene.car.tyre_flex.is_some();
    slot.flex = scene.car.tyre_flex.clone();
    // the opponents: each its own physics on its model's data
    let ai_rig = crate::envc::var("EVOVIEW_AI_RIG").map_or(crate::envc::var_os("EVOVIEW_RIGCAR").is_some(), |v| v != "0");
    let ai_ids: Vec<String> = ai_vfs.iter().map(|(id, _)| id.clone()).collect();
    let phys_ai: Vec<_> = ai_vfs.into_iter().map(|(id, mut vfs)| {
        // an AC1 opponent's from its own data, like the player's (it drove, and
        // sounded, with a made-up car's gears and revs)
        if ac1::is_ac1(&id) {
            return match ac1::cardata::load(pkg, &id) {
                Ok((p, a, _)) => (Some(p), a),
                Err(e) => {
                    println!("ac1 car {id}: {e}");
                    (None, Default::default())
                }
            };
        }
        let ph = carphys::Physics::read(&mut vfs);
        let (aero, dmg, drs) = ph.as_ref().map(|p| lapsim::aero_full(&mut vfs, p)).unwrap_or_default();
        let maps = ph.as_ref().and_then(|p| lapsim::aero_maps(&mut vfs, p)).map(std::sync::Arc::new);
        (ph, (aero, maps, dmg, drs))
    }).collect();
    let mut ai_cars = Vec::new();
    for &(mi, si, inst) in &ai_place {
        let (ph, aero) = &phys_ai[mi];
        let mut t = trackdrive::TrackDrive::with_model(ground.clone(), scene.slots[si].clone(), ph.clone(), ai_rig, false);
        // its tyres flexed from its own rig (tyreflex.rs; its model's tyres
        // tagged in replayscene tag_flex_tyres; EVOVIEW_TYRE_FLEX_AI=0: rigid)
        t.flex_inst = crate::tyreflex::ai_on() && t.slot.flex.is_some() && t.rig.is_some();
        if let Some((rc, _)) = t.rig.as_mut() {
            rc.aero = aero.0;
            rc.aero_maps = aero.1.clone();
            rc.damage.wings = aero.2.clone();
            rc.drs = aero.3;
            rc.water_flow = false;
        }
        ai_cars.push((t, si, inst));
    }
    let mut td = trackdrive::TrackDrive::with_model(ground, slot, phys, crate::envc::var_os("EVOVIEW_RIGCAR").is_some(), true);
    td.set_aero(aero);
    td.set_aero_maps(aero_maps);
    if let Some((rc, _)) = td.rig.as_mut() {
        rc.damage.wings = wing_dmg;
        rc.drs = drs;
    }
    let (at, yaw) = trackdrive::spawn_point(pkg, track).unwrap_or((glam::Vec3::ZERO, 0.0));
    // EVOVIEW_START=x,y,z[,heading deg]: start there (a spot seen online,
    // for offline A/B captures of it), or pit[:n], the track's n-th pit stop
    let (at, yaw) = crate::envc::var("EVOVIEW_START").ok().and_then(|v| {
        if let Some(n) = v.strip_prefix("pit") {
            let lane = pits::PitLane::load(pkg, track)?;
            let set = [lane.pits, lane.boxes].into_iter().find(|s| !s.is_empty())?;
            let s = &set[n.trim_start_matches(':').parse().unwrap_or(set.len() / 2) % set.len()];
            println!("start: pit stop {} at {:.1}, {:.1}, {:.1}, heading {:.0}", s.slot, s.pos.x, s.pos.y, s.pos.z, s.yaw.to_degrees());
            return Some((s.pos, s.yaw));
        }
        let n: Vec<f32> = v.split(',').filter_map(|x| x.trim().parse().ok()).collect();
        (n.len() >= 3).then(|| (glam::Vec3::new(n[0], n[1], n[2]), n.get(3).map_or(yaw, |d| d.to_radians())))
    }).unwrap_or((at, yaw));
    // free roam (freeroam.rs): no laps, no pit-lane penalties, Places in the menu
    let roam = freeroam::enabled(track);
    if roam {
        if crate::envc::var_os("EVOVIEW_PIT_RULES").is_none() {
            crate::envc::set_var("EVOVIEW_PIT_RULES", "off");
        }
        println!("free roam: no lap timing or pit-lane penalties; Esc > Places to move about");
    }
    let roam_start = (at, yaw);
    if !td.place(at, yaw) {
        eprintln!("no drivable surface at the spawn point ({:.0}, {:.0}, {:.0})", at.x, at.y, at.z);
    }
    // online: the pit box the server handed out
    // the stand-in session: every opponent is a net car, numbered from 1
    if let Some(m) = mp.as_ref().filter(|m| m.is_fake()) {
        m.set_ai(ai_models.iter().enumerate().map(|(k, c)| (c.clone(), Some(k as u16 + 1))).collect(), car_id);
    }
    let real_mp = mp.as_ref().filter(|m| !m.is_fake());
    // EVOVIEW_START online too, instead of the pit box (a scripted contact
    // test starts on the track): where the car was just put
    let start_set = crate::envc::var_os("EVOVIEW_START").is_some();
    let mp_spawn = real_mp.and_then(|m| if start_set { Some((td.pos, yaw)) } else { mp_spawn(pkg, track, m) });
    if let Some(m) = real_mp {
        match mp_spawn {
            Some((at, yaw)) => {
                if !td.place_from(at, yaw, 3.0) {
                    eprintln!("mp: no surface under the pit box ({:.1}, {:.1}, {:.1})", at.x, at.y, at.z);
                }
            }
            None => eprintln!("mp: no car from the server yet ({})", m.status()),
        }
        // EVOVIEW_MP_PLACE=<name>: on a free roam server, drive off from one of
        // the spots saved with Esc > Places (freeroam.rs) instead of the pit
        // box - the game's free roam map moves a car about the same way
        if roam || m.free_roam() {
            if let Some(want) = crate::envc::var("EVOVIEW_MP_PLACE").ok().map(|v| v.trim().trim_start_matches('★').trim().to_string()).filter(|v| !v.is_empty()) {
                match freeroam::saved(track).into_iter().find(|(n, _, _)| n.eq_ignore_ascii_case(&want)) {
                    Some((n, at, yaw)) if td.place_from(at, yaw, 3.0) => println!("mp: starting at {n} ({:.0}, {:.0}, {:.0})", at.x, at.y, at.z),
                    Some((n, ..)) => eprintln!("mp: no surface at {n}; staying in the pit box"),
                    None => eprintln!("mp: no saved place called {want:?} on this track; staying in the pit box"),
                }
            }
        }
    }
    crate::perf::stamp("opponents' physics, spawn");
    println!("{car_id} on {track}: spawned at ({:.1}, {:.1}, {:.1}) heading {:.0} deg, {:.1}s",
             td.pos.x, td.pos.y, td.pos.z, yaw.to_degrees(), t0.elapsed().as_secs_f32());
    if mp.is_some() {
        println!("mp: our car's origin is {:.3} m over its wheel centres (what the server is sent)",
                 -td.slot.centres.iter().map(|c| c.y).sum::<f32>() / 4.0);
    }
    // the pit lane, its rules and the car's pit data (pits.rs)
    let mut pits = phys_pits.as_ref().map(|p| {
        let mut car = pits::PitCar::load(&mut car_vfs, p);
        // the garage's wing / ride-height rows rebuild the aero from these
        car.aero_src = Some((car_vfs, p.clone()));
        let arb = td.rig.as_ref().map_or([0.0; 2], |(rc, _)| rc.arb());
        pits::Pits::new(pits::PitLane::load(pkg, track), pits::Rules::load(pkg), car, arb)
    });
    if let (Some(secs), Some(p)) = (flag("--pit-test").and_then(|v| v.parse::<f32>().ok()), pits.as_mut()) {
        pits::test(pkg, track, &mut td, p, secs, flag("--pit-script").as_deref().unwrap_or("stop"));
        return;
    }
    if let Some(p) = pits.as_mut() {
        pits::start(&mut td, p);
    }
    // Places also on a free roam server (Mp::free_roam): the stock track has
    // no free roam mod folder, so `roam` alone missed online Eifel
    let places = if roam || real_mp.is_some_and(|m| m.free_roam()) {
        freeroam::places(track, freeroam::table(pkg, track), Some(roam_start), pits.as_ref().and_then(|p| p.lane.as_ref()))
    } else {
        Vec::new()
    };
    // --setup-test: the setup screen's sheet for this car, every slider one
    // step up, applied the way the pause menu applies it (setup.rs)
    if flag("--setup-test").is_some() {
        let Some(pt) = pits.as_mut() else { eprintln!("setup-test: no pit data"); return };
        let names: Vec<String> = pt.car.compounds.iter().map(|c| c.name.clone()).collect();
        let (vfs, p) = pt.car.aero_src.as_mut().unwrap();
        let mut sh = match setup::sheet_for(vfs, p, &names, None) {
            Ok(s) => s,
            Err(e) => { eprintln!("setup-test: {e}"); return }
        };
        println!("setup-test: {} sliders from {} ({}), sections {:?}", sh.sliders.len(), sh.source, sh.car_screen, sh.sections());
        for s in &sh.sliders {
            println!("  {:12} {:16} {:28} {:>14}  [{} .. {} step {}{}]", s.section.name(), s.group, s.name, s.shown(), s.lim.min, s.lim.max, s.lim.step,
                     if s.lim.unit.is_empty() { String::new() } else { format!(" {}", s.lim.unit) });
        }
        for s in sh.sliders.iter_mut() {
            s.nudge(1.0);
        }
        let bytes = sh.encode();
        let before = td.rig.as_ref().map(|(rc, _)| rc.arb());
        match setup::apply_live(&mut td, pt, &bytes, track) {
            Ok(m) => println!("setup-test: {m}"),
            Err(e) => { eprintln!("setup-test: apply failed: {e}"); return }
        }
        let p2 = &pt.car.aero_src.as_ref().unwrap().1;
        println!("setup-test: now {} (user setup {}), arb {:?} -> {:?}, car at ({:.1}, {:.1}, {:.1})",
                 p2.setup_source, p2.user_setup, before, td.rig.as_ref().map(|(rc, _)| rc.arb()), td.pos.x, td.pos.y, td.pos.z);
        for _ in 0..240 {
            td.step(&trackdrive::Controls::default(), 1.0 / 60.0);
        }
        println!("setup-test: 4 s parked: speed {:.2} km/h, pos ({:.2}, {:.2}, {:.2}), finite {}", td.speed_kmh(), td.pos.x, td.pos.y, td.pos.z, td.pos.is_finite());
        return;
    }
    // lap timing (laps.rs); scripted drivers' laps are not saved as PBs
    let scripted = flag("--drive-test").is_some() || flag("--bench").is_some() || crate::envc::var_os("EVOVIEW_DRIVE_LINE").is_some();
    let mut laps = laps::Session::load(pkg, track, car_id, !scripted);
    // online always: without a Race nothing sent our car or drew a late
    // joiner (EVOVIEW_MP_SPARE=0 on an empty server: parked in the pit box)
    let mut race = (!ai_cars.is_empty() || mp.is_some()).then(|| {
        let (grid, places) = pits::PitLane::load(pkg, track).map(|l| (l.grid, l.pits)).unwrap_or_default();
        // a track with no AI racing line (touge mods, some new tracks): the
        // timing centre line, then the grid, so nothing divides by zero
        let mut line = trackdrive::racing_line(pkg, track);
        if line.len() < 2 {
            line = laps.as_ref().map(|s| s.track.center.pts.clone()).unwrap_or_default();
            if line.len() >= 2 {
                println!("racing line: none in the track data - the centre line instead");
            }
        }
        if line.len() < 2 {
            line = grid.iter().map(|s| s.pos).collect();
        }
        if line.len() < 2 {
            line = vec![glam::Vec3::ZERO, glam::Vec3::new(0.0, 0.0, 1000.0)];
        }
        let mut r = race::Race::new(line, ai_cars, &grid, laps.as_ref().and_then(|l| l.track.stage_ends()), places, &mut td);
        r.net = mp.is_some();
        // the opponents on the game's AI driver (aidrv.rs); EVOVIEW_AI=line:
        // evoview's line driver
        if aidrv::race_game_ai() && !r.net {
            let ids: Vec<&str> = ai_place.iter().filter_map(|&(mi, _, _)| ai_ids.get(mi)).map(|s| s.as_str()).collect();
            for (a, g) in r.ai.iter_mut().zip(aidrv::GameAi::load_all(pkg, track, &ids)) {
                a.drv.game = Some(Box::new(g));
            }
        }
        // online the server runs the session: no lights, no hold, no banner
        if r.net {
            r.go = Some(-10.0);
        } else {
            r.prepare_drivers();
        }
        r
    });
    // Race::new put the player on the grid: online, the server's pit box
    if let Some((at, yaw)) = mp_spawn {
        td.place_from(at, yaw, 3.0);
    }
    // EVOVIEW_AI_WARP=s: the race run on headless for s seconds first (the
    // player's car on the racing-line driver) - mid-race captures
    if let (Some(r), Some(w)) = (race.as_mut(), crate::envc::var("EVOVIEW_AI_WARP").ok().and_then(|v| v.parse::<f32>().ok())) {
        let mut d = trackdrive::LineDriver::new(trackdrive::racing_line(pkg, track));
        d.snap(td.pos);
        d.offset = race::lateral(&r.line, td.pos);
        d.pace = 0.95;
        let dt = 1.0 / 120.0;
        let mut t = 0.0;
        let warp_t0 = std::time::Instant::now();
        while t < w {
            if r.held() {
                d.rest();
            }
            let mut c = d.controls(&td, dt);
            r.filter_player(&mut c, td.speed_kmh());
            td.step(&c, dt);
            r.step(&mut td, dt);
            t += dt;
        }
        // the warp's steps are not frames: out of the per-frame figures
        println!("race: warp took {:.2} s for {} steps", warp_t0.elapsed().as_secs_f32(), (w / dt) as u32);
        crate::bench::cpu_reset();
        crate::simprof::reset();
        println!("race: warped {w:.0} s; order {:?}", r.race_order().iter().map(|(k, v)| format!("{} {v:.2}", r.name(*k))).collect::<Vec<_>>());
    }
    if let Some(secs) = flag("--drive-test").and_then(|v| v.parse::<f32>().ok()) {
        // follow the racing line unless --drive-script weave is asked for
        // (a track without a racing line - interns - gets the weave)
        let line = trackdrive::racing_line(pkg, track);
        if line.len() < 3 {
            println!("drive-test: {track} has no racing line; the scripted weave instead");
        }
        let mut driver = (flag("--drive-script").as_deref() != Some("weave") && line.len() >= 3)
            .then(|| trackdrive::LineDriver::new(line));
        // EVOVIEW_AI=game: the game's AI driver (aidrv.rs) drives
        if let Some(d) = driver.as_mut().filter(|_| aidrv::game_ai_on()) {
            d.game = aidrv::GameAi::load(pkg, track, car_id).map(Box::new);
            println!("drive-test: the game's AI driver {}", if d.game.is_some() { "on" } else { "unavailable (no line payloads)" });
        }
        // --wav out.wav: the racing-line drive through the car's sound,
        // rendered offline with a chase-camera listener
        if let Some(wav) = flag("--wav") {
            let mut driver = driver.expect("--wav needs the racing-line driver");
            let evs = scene.car.fx.as_ref().map_or(Vec::new(), |f| f.actor.audio_events.clone());
            let mut s = carsound::CarSound::new(pkg, car_id, &evs, None, Some(std::path::Path::new(&wav))).expect("sound");
            s.set_track(pkg, track);
            s.set_backfire(scene.car.fx.as_ref().and_then(|f| f.backfire.clone()));
            let dt = s.fmod.block_seconds();
            let mut t = 0.0f32;
            let onboard_ear = crate::envc::var("EVOVIEW_DRIVE_WAV_ONBOARD").map_or(false, |v| v == "1");
            // with --ai the race runs too and its nearest engines play
            if let Some(r) = race.as_ref() {
                driver.snap(td.pos);
                driver.offset = race::lateral(&r.line, td.pos);
            }
            // a scripted start for the sound (the rigid-body car):
            // EVOVIEW_DRIVE_COLD=1 the engine off at the start; and
            // EVOVIEW_DRIVE_STALL=t the key off at t s. Either way the car
            // is held on the brakes until it stands, its engine is down and
            // 1 s has passed, the key goes on and the line driver cranks it
            // (it presses the starter while the engine is down); held until
            // it runs.
            // EVOVIEW_DRIVE_OFF=t0,t1,m: the driver m metres off the line
            // (+ left) from t0 to t1 s (a kerb / gravel / wall excursion).
            let stall_at = crate::envc::var("EVOVIEW_DRIVE_STALL").ok().and_then(|v| v.parse::<f32>().ok());
            let off_win: Option<(f32, f32, f32)> = crate::envc::var("EVOVIEW_DRIVE_OFF").ok().and_then(|v| {
                let x: Vec<f32> = v.split(',').filter_map(|s| s.trim().parse().ok()).collect();
                (x.len() == 3).then(|| (x[0], x[1], x[2]))
            });
            let mut key_off: Option<f32> = None;
            let mut cranking = false;
            if crate::envc::var("EVOVIEW_DRIVE_COLD").is_ok_and(|v| v == "1") {
                if let Some((rc, _)) = td.rig.as_mut() {
                    rc.ignition(false);
                    rc.running = false;
                    rc.engine_w = 0.0;
                    key_off = Some(0.0);
                }
            }
            let mut stalled = false;
            while t < secs {
                if race.as_ref().map_or(false, |r| r.held()) {
                    driver.rest();
                }
                if let Some((t0, t1, m)) = off_win {
                    driver.offset_target = if t >= t0 && t < t1 { m } else { 0.0 };
                }
                if stall_at.is_some_and(|s| t >= s) && !stalled {
                    stalled = true;
                    if let Some((rc, _)) = td.rig.as_mut() {
                        rc.ignition(false);
                        key_off = Some(t);
                        println!("drive sound: key off at {t:.2} s");
                    }
                }
                let mut c = driver.controls(&td, dt);
                if let Some(t0) = key_off {
                    driver.rest();
                    c.throttle = 0.0;
                    c.brake = 1.0;
                    c.starter = false;
                    // (and the engine down under its minimum, so the
                    // starter has to bring it back - 8 s at most)
                    let down = td.rig.as_ref().map_or(true, |(rc, _)| rc.needs_starter());
                    if t - t0 >= 1.0 && td.speed_kmh().abs() < 1.0 && (down || t - t0 > 8.0) {
                        if let Some((rc, _)) = td.rig.as_mut() {
                            rc.ignition(true);
                        }
                        key_off = None;
                        cranking = true;
                        println!("drive sound: key on at {t:.2} s");
                    }
                } else if cranking {
                    driver.rest();
                    c.throttle = 0.0;
                    c.brake = 1.0;
                    if td.rig.as_ref().map_or(true, |(rc, _)| rc.running) {
                        cranking = false;
                        println!("drive sound: running at {t:.2} s");
                    }
                }
                if let Some(r) = race.as_ref() {
                    r.filter_player(&mut c, td.speed_kmh());
                }
                td.step(&c, dt);
                if let Some(r) = race.as_mut() {
                    r.step(&mut td, dt);
                }
                let mut f = td.sound_feed(c.handbrake);
                let p = td.pose();
                f.car_pos = (p.pos + p.up * 0.5).to_array();
                f.car_vel = (p.forward * td.vx).to_array();
                f.car_fwd = p.forward.to_array();
                f.car_up = p.up.to_array();
                f.cam_pos = (p.pos - p.forward * 6.0 + p.up * 2.0).to_array();
                // EVOVIEW_DRIVE_WAV_ONBOARD=1: the listener in the cockpit
                // (the interior mix: engine_int, wheel_int, wind)
                if onboard_ear {
                    f.cam_pos = (p.pos + p.up * 1.0).to_array();
                    f.onboard = true;
                }
                f.cam_fwd = p.forward.to_array();
                f.cam_up = p.up.to_array();
                if let Some(r) = race.as_ref() {
                    s.update_ai(&r.sound_cars(), f.cam_pos, dt);
                }
                s.contacts_from(&td);
                s.reflections_from(&td);
                s.update(&f, dt);
                t += dt;
            }
            println!("drive sound: {} hit / scrape event(s) started", s.hits_started);
            println!("drive sound: {} backfire(s) launched", s.backfires());
            s.stop_all();
            s.fmod.release();
            println!("drive sound: {wav} ({secs:.0} s)");
            return;
        }
        let online = mp.as_ref().filter(|m| !m.is_fake());
        match (race.as_mut(), driver) {
            // online: in real time against the other players (mpcollide.rs)
            (Some(r), Some(d)) if online.is_some() => {
                let lane = pits::PitLane::load(pkg, track);
                mpcollide::test_run(online.unwrap(), r, &mut td, d, secs, lane.as_ref());
            }
            (Some(r), Some(d)) => race::test_run(r, &mut td, d, secs),
            (_, driver) => {
                // EVOVIEW_PRINT_WHEELS=1 with a rig: the player's drawn
                // wheels against the physics every frame (wheeldraw.rs)
                let rig = scene.skeleton.as_ref().and_then(|s| s.rig.as_deref())
                    .filter(|_| crate::envc::var("EVOVIEW_PRINT_WHEELS").is_ok_and(|v| v == "1"));
                let mut chk = rig.map(wheeldraw::Check::new);
                let mut f = |td: &trackdrive::TrackDrive, dt: f32| {
                    if let (Some(c), Some(r)) = (chk.as_mut(), rig) {
                        c.frame(r, td, dt);
                    }
                };
                trackdrive::test_run(&mut td, secs, driver, laps.as_mut(), rig.is_some().then_some(&mut f as &mut dyn FnMut(&trackdrive::TrackDrive, f32)));
                if let Some(c) = chk.as_ref() {
                    if let Some(r) = rig {
                        c.report(r, &td);
                    }
                }
            }
        }
        // EVOVIEW_PRINT_WHEELS=1 (diagnostic): each drawn wheel's matrix
        // (TrackDrive::matrices) in the body's frame and in the world
        if crate::envc::var("EVOVIEW_PRINT_WHEELS").is_ok_and(|v| v == "1") {
            let (b, wm) = td.matrices();
            for k in 0..4 {
                let rel = b.inverse() * wm[k];
                println!("WHEELMAT {k} body {:?} | world {:?}", rel.to_cols_array(), wm[k].to_cols_array());
            }
            let scales = crate::tyreflex::scales(&scene.car);
            wheeldraw::ground_report(&scene.car, &td, "", scales);
            // and the opponents' (EVOVIEW_PRINT_WHEELS_AI=n: the first n, 2)
            if let Some(r) = race.as_ref() {
                let n = crate::envc::var("EVOVIEW_PRINT_WHEELS_AI").ok().and_then(|v| v.parse().ok()).unwrap_or(2);
                for (i, a) in r.ai.iter().enumerate().take(n) {
                    wheeldraw::ground_report(&scene.car, &a.td, &format!("ai{i} "), scales);
                }
            }
        }
        if let Some(out) = flag("--shot") {
            let (w, h) = flag("--size").and_then(|s| {
                let (a, b) = s.split_once('x')?;
                Some((a.parse().ok()?, b.parse().ok()?))
            }).unwrap_or((1280, 720));
            // bake the car where the drive ended, then a chase camera on it
            let (b, wm) = td.matrices();
            for &i in &td.slot.meshes {
                scene.car.meshes[i].xforms = vec![b.to_cols_array()];
            }
            for k in 0..4 {
                for &i in &td.slot.wheels[k] {
                    scene.car.meshes[i].xforms = vec![wm[k].to_cols_array()];
                }
            }
            let p = td.pose();
            let view = Some(camera::Follow::Chase.view_proj(w as f32 / h as f32, p.pos + p.up * 0.45,
                                                           p.forward, p.up, p.right, 0.0));
            pollster::block_on(shot::shot(scene.car, &PathBuf::from(out), w, h, 2.5, 0.35, 1.0,
                                          Some(p.pos), None, true, view));
        }
        return;
    }
    if scene.skeleton.is_none() {
        println!("  {car_id}: no rig; the body and wheels move, nothing else animates");
    }
    // EVOVIEW_RIG_LOG: where the rig's rest pose puts the hubs and the body
    // against their authored (bind) positions
    if let (Some(sk), true) = (scene.skeleton.as_ref(), crate::envc::var_os("EVOVIEW_RIG_LOG").is_some()) {
        if let Some(rig) = sk.rig.as_deref() {
            let mut d = drive::Drive::new(rig);
            d.follow(rig, &td.rig_feed(), false, 0.02);
            let pose = rig.pose(&d.inputs(rig));
            for (i, b) in sk.bones.iter().enumerate() {
                let n = b.name.to_uppercase();
                if n.starts_with("HUB_") || n.starts_with("TYRE_") || n.starts_with("WHEEL_") || n == "BODY" || n.starts_with("SUSP_") {
                    let w = load::mat_mul(&pose[i], &sk.bind[i]);
                    println!("RIG {:14} bind ({:6.3} {:6.3} {:6.3})  posed ({:6.3} {:6.3} {:6.3})", b.name,
                             sk.bind[i][12], sk.bind[i][13], sk.bind[i][14], w[12], w[13], w[14]);
                }
            }
        }
    }
    // --bench <s> [--bench-shot out.png]: the live loop offscreen, for
    // looking at what only shows while running (TAA, animation)
    let bench = flag("--bench").and_then(|v| v.parse::<f32>().ok()).map(|secs| {
        let (width, height) = flag("--size").and_then(|s| {
            let (a, b) = s.split_once('x')?;
            Some((a.parse().ok()?, b.parse().ok()?))
        }).unwrap_or((1280, 720));
        bench::Opts { seconds: secs, width, height, name: track.to_string(), shot: flag("--bench-shot").map(PathBuf::from) }
    });
    crate::perf::stamp("race set up, renderer starts");
    pollster::block_on(render::run(
        scene.car, scene.skeleton, scene.animations,
        render::ViewOpts {
            start_fly: true,
            ground: false,
            title: format!("evoview - {car_id} on {track}"),
            focus: Some(td.pos),
            pkg: Some(pkg.clone()),
            track_drive: Some(td),
            // (EVOVIEW_MP_TEST_VCAP=km/h: its speed capped, as in mpcollide::test_run)
            line_driver: crate::envc::var("EVOVIEW_DRIVE_LINE").ok().filter(|v| v != "0").map(|v| match v.split_once('/') {
                // <track>/<layout>: that one's line (the Nordschleife's on the
                // free roam map, which has the same coordinates)
                Some((t, l)) => trackdrive::racing_line_layout(pkg, t, Some(l)),
                None => trackdrive::racing_line(pkg, track),
            }).filter(|l| l.len() >= 3).map(|l| {
                let mut d = trackdrive::LineDriver::new(l);
                if let Some(v) = crate::envc::var("EVOVIEW_MP_TEST_VCAP").ok().and_then(|v| v.parse::<f32>().ok()) {
                    d.vcap = v / 3.6;
                }
                d
            }),
            // (none: the TV view is the chase one)
            tv: Some(cams::load_tv(pkg, track)).filter(|c| !c.is_empty()).map(cams::TvDirector::new),
            car_id: Some(car_id.to_string()),
            track_id: Some(track.to_string()),
            freeroam: roam,
            places,
            pits,
            laps: if roam { None } else { laps },
            race,
            ai_slots: scene.slots.iter().skip(1).cloned().collect(),
            mp,
            bench,
            edit: edit::open::take(),
            ..Default::default()
        },
    ));
}

/// Summarise a replay: what cars are in it, where they start, and how far each
/// one travels. Distance is the useful sanity check - a stream that decodes
/// with the wrong stride produces a wild, jittering total rather than a lap.
fn dump_replay(path: &PathBuf) {
    let t0 = std::time::Instant::now();
    let r = match replay::Replay::load(path) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("could not read replay {}: {e}", path.display());
            crate::outpipe::exit(1);
        }
    };
    // EVOVIEW_REPLAY_JERK=1: how smooth playback is - each car sampled at
    // 120 Hz over its whole stream, RMS of the position's third difference
    // (jerk, m/s^3) and its acceleration (m/s^2); a camera on the car shows
    // the jerk as judder (EVOVIEW_REPLAY_LERP=1 compares the straight lines)
    if crate::envc::var_os("EVOVIEW_REPLAY_JERK").is_some() {
        let h = 1.0 / 120.0f32;
        for ci in 0..r.cars.len() {
            let span = r.span(ci).1;
            let (mut js, mut acs): (Vec<f32>, Vec<f32>) = (Vec::new(), Vec::new());
            let mut q: Vec<glam::Vec3> = Vec::new();
            let mut t = 1.0;
            while t < span - 1.0 {
                if let Some(p) = r.sample(ci, t) {
                    q.push(p.pos);
                    let k = q.len();
                    // moving (> 18 km/h) and no reset or teleport in the window
                    if k >= 4 && (1..4).all(|m| { let s = (q[k - m] - q[k - m - 1]).length(); s > 5.0 * h && s < 120.0 * h }) {
                        js.push(((q[k - 1] - q[k - 2] * 3.0 + q[k - 3] * 3.0 - q[k - 4]) / (h * h * h)).length());
                        acs.push(((q[k - 1] - q[k - 2] * 2.0 + q[k - 3]) / (h * h)).length());
                    }
                } else {
                    q.clear();
                }
                t += h;
            }
            if !js.is_empty() {
                let pct = |v: &mut Vec<f32>, f: f32| { v.sort_by(|a, b| a.total_cmp(b)); v[((v.len() - 1) as f32 * f) as usize] };
                println!("  car {ci}: jerk p50 {:.0} p95 {:.0} m/s^3, accel p50 {:.1} p95 {:.1} m/s^2 ({} samples)",
                         pct(&mut js, 0.5), pct(&mut js, 0.95), pct(&mut acs, 0.5), pct(&mut acs, 0.95), js.len());
            }
        }
    }
    let wrapped = if r.captured() < r.duration - 5.0 { " (buffer wrapped)" } else { "" };
    println!(
        "v{} {} - {} car(s), {:.0}s session, {:.0}s captured{}, read in {:.2}s",
        r.version, r.model, r.cars.len(), r.duration, r.captured(), wrapped,
        t0.elapsed().as_secs_f32());
    for (i, c) in r.cars.iter().enumerate() {
        if r.is_placeholder(i) {
            println!("  car{i:2} {:32} (empty slot)", c.model.as_deref().unwrap_or("?"));
            continue;
        }
        let p = r.pose(i, 0);
        let mut dist = 0.0f32;
        let mut prev = p.pos;
        for f in 1..c.n_matrix as usize {
            let q = r.pose(i, f).pos;
            dist += prev.distance(q);
            prev = q;
        }
        let tel = r.telemetry(i, r.captured() * 0.15);
        let (a, b) = r.span(i);
        print!("  {:5.0}-{:5.0}s {:3.0}ms", a, b, (b - a) / (c.n_matrix.max(2) - 1) as f32 * 1000.0);
        println!(
            "  car{i:2} {:30} {:5}f {:6.0}m  start=({:7.1},{:6.1},{:7.1})  \
             @15%: {:5.0}rpm g{} {:3.0}km/h thr{:3.0}% brk{:3.0}% steer{:+5.0}deg",
            c.model.as_deref().unwrap_or("?"), c.n_matrix, dist,
            p.pos.x, p.pos.y, p.pos.z,
            tel.map_or(0.0, |t| t.rpm), tel.map_or(0, |t| t.gear),
            r.speed(i, r.captured() * 0.15) * 3.6,
            tel.map_or(0.0, |t| t.throttle * 100.0),
            tel.map_or(0.0, |t| t.brake * 100.0),
            tel.map_or(0.0, |t| t.steer_deg));
    }
}

/// Online (mp.rs): one opponent slot per other player, loaded with that
/// player's car in their own design and paints, then EVOVIEW_MP_SPARE (24)
/// spares of our car for players who join later. Every model on the server
/// (EVOVIEW_MP_MODELS caps it to the most common; 0 = all) and at most
/// EVOVIEW_MP_CARS (64) cars in all.
/// The pit box the server handed out, facing the way the track's own box
/// there does: the spawn transform's rotation has its own sign convention
/// (taken as is, the car stood backwards in most boxes).
fn mp_spawn(pkg: &PathBuf, track: &str, m: &mp::Mp) -> Option<(glam::Vec3, f32)> {
    // evonet: the n-th pit box (garage, else pit stop, else grid), so no two
    // players start in one; the track's own start when it has none
    if let Some(k) = m.pit_slot() {
        let lane = pits::PitLane::load(pkg, track);
        let spot = lane.as_ref().and_then(|l| {
            let mut set: Vec<&pits::Spot> = [&l.boxes, &l.pits, &l.grid].into_iter().find(|s| !s.is_empty())?.iter().collect();
            set.sort_by_key(|s| s.slot);
            set.get(k % set.len()).map(|s| (s.pos, s.yaw))
        });
        println!("mp: evonet pit {k}{}", if spot.is_none() { " (no pit boxes here: the track's start)" } else { "" });
        return spot.or_else(|| trackdrive::spawn_point(pkg, track));
    }
    let (at, yaw) = m.spawn()?;
    let lane = pits::PitLane::load(pkg, track);
    let near = lane.as_ref().and_then(|l| {
        l.boxes.iter().chain(&l.pits).chain(&l.grid)
            .map(|s| (s.pos.distance(at), s.yaw))
            .filter(|(d, _)| *d < 4.0)
            .min_by(|a, b| a.0.total_cmp(&b.0))
    });
    match near {
        Some((d, y)) => {
            println!("mp: pit box heading {:.0} deg from the track's box {d:.1} m away (server's said {:.0})", y.to_degrees(), yaw.to_degrees());
            Some((at, y))
        }
        None => Some((at, yaw)),
    }
}

fn mp_models(pkg: &PathBuf, car_id: &str, m: &mp::Mp) -> (Vec<String>, Vec<Option<Vec<u8>>>) {
    let env_n = |k: &str, d: usize| crate::envc::var(k).ok().and_then(|v| v.parse::<usize>().ok()).unwrap_or(d);
    let roster = m.wait_roster(12.0);
    // only cars this install has (a server's mod car would fail the load)
    let have = |c: &str| {
        if ac1::is_ac1(c) {
            return ac1::parse(c).and_then(|(f, _)| ac1::car_dir(&f)).is_some();
        }
        let dir = format!("content\\cars\\{}\\", c.to_lowercase());
        pkg::Package::open_filtered(pkg, &[&dir]).map_or(false, |p| !p.by_path.is_empty())
    };
    let mut count: std::collections::HashMap<String, usize> = Default::default();
    for r in &roster {
        *count.entry(r.1.to_lowercase()).or_default() += 1;
    }
    let mut common: Vec<(String, usize)> = count.into_iter().collect();
    common.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
    let mut allowed: std::collections::HashSet<String> = Default::default();
    for (c, _) in common {
        let cap = env_n("EVOVIEW_MP_MODELS", 0);
        if cap > 0 && allowed.len() >= cap {
            break;
        }
        if !c.is_empty() && have(&c) {
            allowed.insert(c);
        }
    }
    let mut ai: Vec<(String, Option<u16>)> = roster.iter()
        .map(|r| (if allowed.contains(&r.1.to_lowercase()) { r.1.to_lowercase() } else { car_id.to_string() }, Some(r.0)))
        .collect();
    ai.truncate(env_n("EVOVIEW_MP_CARS", 64));
    for _ in 0..env_n("EVOVIEW_MP_SPARE", 24) {
        ai.push((car_id.to_string(), None));
    }
    println!("mp: {} other car(s) on the server, {} model(s) loaded, {} spare slot(s)",
             roster.len(), allowed.len(), env_n("EVOVIEW_MP_SPARE", 24));
    for r in &roster {
        println!("  #{:<3} {:28} {}", r.0, r.1, r.2);
    }
    let models = ai.iter().map(|a| a.0.clone()).collect();
    // their own design and paints (only on their own model)
    let own = ai.iter().map(|a| a.1.filter(|_| a.0 != car_id || roster.iter().any(|r| Some(r.0) == a.1 && r.1.eq_ignore_ascii_case(car_id)))
        .and_then(|n| m.final_state(n))).collect();
    m.set_ai(ai, car_id);
    (models, own)
}
