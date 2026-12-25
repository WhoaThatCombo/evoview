//! A CSP car physics script (`script.lua` in an AC1 car's data), run live.
//!
//! CSP runs a car's Lua every physics step: the T-180s (ohyeah2389's) are
//! pushed by a jet, pulled to the ground, hopped by jump jacks and steered by
//! a servo per wheel, all of it in script. The same script runs here, once a
//! 3 ms step of the rigid-body car (rigcar.rs `script_step`), against
//! carscript.lua - a stand-in for CSP's API with the car's real state behind
//! it - and what it does to the car goes into the step: forces on the body,
//! torques on the wheels, the turbo's boost, the engine's torque, and through
//! the suspension's script-driven rods each wheel's own steering angle.
//!
//! The Lua has no files, processes, network or loading of code but the car's
//! own data files, and stops at a memory limit or when a step hangs; a script
//! that fails is dropped and the car drives on without it.
//! EVOVIEW_CAR_SCRIPT=0: no scripts. EVOVIEW_CAR_SCRIPT_LOG=1: what it does.

use mlua::{Function, HookTriggers, Lua, LuaOptions, StdLib, Table, Value, VmState};
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

const MEMORY: usize = 128 << 20;
/// Lua instructions one step (or the script's loading) may take.
const STEP_MAX: u64 = 5_000_000;
const HOOK: u32 = 20_000;

/// An AC1 data ini, lower-level than ac1::ini needs here.
type Ini = crate::ac1::ini::Ini;

/// What the script is made from (cardata.rs).
#[derive(Debug, Default)]
pub struct Source {
    pub folder: String,
    /// the car's .lua and .lut files by lower-case name
    pub data: BTreeMap<String, String>,
    pub mass: f32,
    /// car.ini GRAPHICS_OFFSET: the model's origin from the CG
    pub offset: [f32; 3],
    /// car.ini STEER_LOCK, degrees each way
    pub lock: f32,
    /// setup.ini items: section -> default value
    pub setup: Vec<(String, f32)>,
    /// the wheels' script-driven rods (AC order: LF RF LR RR), when all have them
    pub rods: Option<[Swivel; 4]>,
}

/// A wheel on a swivel that two script-driven rods turn (CSP's COSMIC
/// suspension): the script gives two controller inputs, the rods' lengths
/// follow, the angle is the one that fits both.
#[derive(Clone, Debug)]
pub struct Swivel {
    input: [usize; 2],
    /// rod n: input -> length change, m
    lut: [Vec<(f32, f32)>; 2],
    /// rod n: body end, wheel end (x inboard, z ahead)
    ends: [[[f32; 2]; 2]; 2],
}

fn at(l: &[(f32, f32)], x: f32) -> f32 {
    crate::ac1::ini::lut_at(l, x)
}

impl Swivel {
    fn read(data: &dyn Fn(&str) -> Option<String>, susp: &Ini, setup: &Ini, sec: &str, corner: &str) -> Option<Swivel> {
        let rod = |n: usize| -> Option<(usize, Vec<(f32, f32)>, [[f32; 2]; 2])> {
            let file = setup.get(&format!("DJ{n}_LENGTH_OFFSET_{corner}"), "EXT_CONTROLLER")?.trim().to_lowercase();
            let c = Ini::parse(data(&file)?.as_bytes());
            let input = c.get("CONTROLLER_0", "INPUT")?.trim().to_uppercase().strip_prefix("SCRIPT_")?.parse().ok().filter(|i| *i < 24)?;
            // the setup counts in 0.1 mm
            let lut = crate::ac1::ini::parse_inline_lut(c.get("CONTROLLER_0", "LUT")?.trim()).iter().map(|p| (p.0, p.1 * 1e-4)).collect();
            let end = |k: &str| susp.vec3(sec, &format!("DJ{n}_POS_{k}")).map(|p| [p[0], p[2]]);
            Some((input, lut, [end("A")?, end("B")?]))
        };
        let (a, b) = (rod(0)?, rod(1)?);
        Some(Swivel { input: [a.0, b.0], lut: [a.1, b.1], ends: [a.2, b.2] })
    }

    fn length(&self, n: usize, angle: f32) -> f32 {
        let ([ax, az], [bx, bz]) = (self.ends[n][0], self.ends[n][1]);
        let (s, c) = angle.sin_cos();
        (ax - (bx * c + bz * s)).hypot(az - (bz * c - bx * s))
    }

    /// The wheel's angle (rad, + its nose inboard) at two inputs, from the
    /// last one: it follows it round, past half a turn too.
    fn angle(&self, a: f32, b: f32, last: f32) -> f32 {
        let want = [self.length(0, 0.0) + at(&self.lut[0], a), self.length(1, 0.0) + at(&self.lut[1], b)];
        let miss = |t: f32| (0..2).map(|n| (self.length(n, t) - want[n]).powi(2)).sum::<f32>();
        let refine = |mut best: f32, mut step: f32| {
            while step > 2e-5 {
                for t in [best - step, best + step] {
                    if miss(t) < miss(best) {
                        best = t;
                    }
                }
                step *= 0.5;
            }
            best
        };
        let near = refine(last, 0.05);
        if miss(near) < 1e-5 {
            return near;
        }
        // a jump: all the way round, the turn nearest the last angle
        let tau = std::f32::consts::TAU;
        let start = (0..180).map(|d| (d as f32 * 2.0).to_radians()).min_by(|x, y| miss(*x).total_cmp(&miss(*y))).unwrap_or(0.0);
        let t = refine(start, 0.02);
        t + ((last - t) / tau).round() * tau
    }
}

impl Source {
    /// The script of a car's data; None without one (or EVOVIEW_CAR_SCRIPT=0).
    pub fn read(folder: &str, data: &BTreeMap<String, String>) -> Option<Source> {
        if !data.contains_key("script.lua") || crate::envc::var("EVOVIEW_CAR_SCRIPT").is_ok_and(|v| v == "0") {
            return None;
        }
        let ini = |n: &str| data.get(n).map(|t| Ini::parse(t.as_bytes())).unwrap_or_default();
        let (car, susp, setup) = (ini("car.ini"), ini("suspensions.ini"), ini("setup.ini"));
        let get = |n: &str| data.get(n).cloned();
        let rod = |s, c| Swivel::read(&get, &susp, &setup, s, c);
        let rods = match (rod("FRONT", "LF"), rod("FRONT", "RF"), rod("REAR", "LR"), rod("REAR", "RR")) {
            (Some(a), Some(b), Some(c), Some(d)) => Some([a, b, c, d]),
            _ => None,
        };
        // a setup item with a LUT counts its lines: DEFAULT is a line's number
        let items = setup.sections().iter().filter_map(|s| {
            let d = setup.f32(s, "DEFAULT").or(s.starts_with("CUSTOM_SCRIPT_ITEM").then_some(0.0))?;
            let lines = setup.get(s, "LUT").and_then(|f| data.get(&f.trim().to_lowercase()))
                .map(|t| t.lines().filter_map(|l| l.split_once('|')?.1.split(';').next()?.trim().parse::<f32>().ok()).collect::<Vec<_>>())
                .unwrap_or_default();
            Some((s.clone(), lines.get(d.max(0.0) as usize).copied().unwrap_or(d)))
        }).collect();
        Some(Source {
            folder: folder.to_string(),
            data: data.iter().filter(|(k, _)| k.ends_with(".lua") || k.ends_with(".lut")).map(|(k, v)| (k.clone(), v.clone())).collect(),
            mass: car.f32_or("BASIC", "TOTALMASS", 1000.0),
            offset: car.vec3("BASIC", "GRAPHICS_OFFSET").unwrap_or([0.0; 3]),
            lock: car.f32_or("CONTROLS", "STEER_LOCK", 450.0),
            setup: items,
            rods,
        })
    }
}

/// The buttons a script asks for, held.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Keys {
    /// afterburner (the DRS key)
    pub burner: bool,
    /// jump jacks: all, or one side's
    pub jacks: bool,
    pub jack_left: bool,
    pub jack_right: bool,
    pub jack_front: bool,
    pub jack_rear: bool,
    pub gear_up: bool,
    pub gear_down: bool,
}

impl Keys {
    /// The CSP names (controls.ini sections) of what is held.
    pub(crate) fn names(&self) -> [(&'static str, bool); 6] {
        [
            ("__EXT_LIGHT_B", self.burner),
            ("__EXT_LIGHT_A", self.jacks),
            ("__EXT_LIGHT_JUMPJACK_LEFT", self.jack_left),
            ("__EXT_LIGHT_JUMPJACK_RIGHT", self.jack_right),
            ("__EXT_LIGHT_JUMPJACK_FRONT", self.jack_front),
            ("__EXT_LIGHT_JUMPJACK_REAR", self.jack_rear),
        ]
    }
}

/// EVOVIEW_SCRIPT_KEYS=burner,jacks,left,right,front,rear: held all the time
/// (pictures of a jet without a hand on the keyboard).
pub fn env_keys() -> Keys {
    static K: std::sync::OnceLock<Keys> = std::sync::OnceLock::new();
    *K.get_or_init(|| {
        let v = crate::envc::var("EVOVIEW_SCRIPT_KEYS").unwrap_or_default().to_lowercase();
        let has = |n: &str| v.split(',').any(|x| x.trim() == n);
        Keys { burner: has("burner"), jacks: has("jacks"), jack_left: has("left"), jack_right: has("right"), jack_front: has("front"), jack_rear: has("rear"), ..Default::default() }
    })
}

/// The car as the script sees it (AC's axes: x left, y up, z ahead; steer,
/// slip and turning + right; wheels LF RF LR RR).
#[derive(Clone, Copy, Debug, Default)]
pub struct State {
    pub gas: f32,
    pub brake: f32,
    /// 1 = engaged
    pub clutch: f32,
    pub handbrake: f32,
    /// -1 .. 1 of the lock
    pub steer: f32,
    pub rpm: f32,
    /// -1 R, 0 N, 1 ..
    pub gear: i32,
    /// the model's origin in the world, and the car's axes there
    pub pos: [f32; 3],
    pub side: [f32; 3],
    pub up: [f32; 3],
    pub look: [f32; 3],
    pub v_local: [f32; 3],
    pub v_world: [f32; 3],
    pub w_local: [f32; 3],
    /// g, 1 up at rest
    pub g: [f32; 3],
    /// the ground under the car: normal, and normal . point
    pub ground: Option<([f32; 3], f32)>,
    /// spin rad/s, slip angle rad, normalised slip, load N, the road's torque
    /// N m, the force along the wheel (AC's sign: - when it drives)
    pub wheels: [[f32; 6]; 4],
}

impl State {
    pub(crate) fn list(&self, dt: f32, keys: &Keys) -> [f32; 65] {
        let mut o = [0.0; 65];
        let speed = (self.v_world.iter().map(|v| v * v).sum::<f32>()).sqrt() * 3.6;
        // a car is never quite still in AC, and scripts divide by its speed: a
        // 0 / 0 would stay in their controllers for good
        let mut v = self.v_local;
        if v[2].abs() < 1e-3 {
            v[2] = 1e-3f32.copysign(v[2]);
        }
        o[..8].copy_from_slice(&[dt, self.gas, self.brake, self.clutch, self.handbrake, self.steer, self.rpm, self.gear as f32]);
        for (i, v) in [self.pos, self.side, self.up, self.look, v, self.v_world, self.w_local, self.g].iter().enumerate() {
            o[8 + i * 3..11 + i * 3].copy_from_slice(v);
        }
        if let Some((n, d)) = self.ground {
            o[32..35].copy_from_slice(&n);
            o[35] = d;
            o[36] = 1.0;
        }
        o[38] = keys.gear_up as u32 as f32;
        o[39] = keys.gear_down as u32 as f32;
        o[40] = speed;
        for (i, w) in self.wheels.iter().enumerate() {
            o[41 + i * 6..47 + i * 6].copy_from_slice(w);
        }
        o
    }
}

/// What the script did to the car in a step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Push {
    /// force and torque about the CG, in the car's axes
    pub f: [f32; 3],
    pub m: [f32; 3],
    /// LF RF LR RR, N m
    pub wheel: [f32; 4],
    pub boost: Option<f32>,
    /// the engine's torque instead of its curve's
    pub engine: Option<f32>,
    pub extra: f32,
    pub clutch: f32,
    pub ffb: Option<f32>,
    /// each wheel's steering, rad, + right (LF RF LR RR)
    pub angles: Option<[f32; 4]>,
    /// its controller inputs (SCRIPT_0 ..)
    pub inputs: [f32; 24],
}

pub struct CarScript {
    src: Arc<Source>,
    #[cfg_attr(not(test), allow(dead_code))] // the tests run Lua in it
    lua: Lua,
    live: Function,
    reset: Function,
    down: Table,
    state: Table,
    used: Arc<AtomicU64>,
    last: [f32; 4],
    keys: Keys,
    pub push: Push,
    log: bool,
    n: u64,
    /// steps in a row whose forces were no numbers
    bad: u32,
}

pub(crate) fn short(e: mlua::Error) -> String {
    e.to_string().lines().next().unwrap_or("").trim().to_string()
}

const TEXT: mlua::chunk::ChunkMode = mlua::chunk::ChunkMode::Text;

/// The sandbox a car's Lua runs in, with carscript.lua loaded: the Lua, the
/// HOST table, and the instructions used (set to 0 before each call into it).
pub(crate) fn world(src: &Arc<Source>) -> mlua::Result<(Lua, Table, Arc<AtomicU64>)> {
    let lua = Lua::new_with(StdLib::MATH | StdLib::STRING | StdLib::TABLE | StdLib::COROUTINE, LuaOptions::default())?;
    lua.set_memory_limit(MEMORY)?;
    let used = Arc::new(AtomicU64::new(0));
    let u = used.clone();
    lua.set_global_hook(HookTriggers::new().every_nth_instruction(HOOK), move |_, _| {
        if u.fetch_add(HOOK as u64, Ordering::Relaxed) > STEP_MAX {
            return Err(mlua::Error::RuntimeError("the script takes too long".into()));
        }
        Ok(VmState::Continue)
    })?;
    let g = lua.globals();
    for k in ["dofile", "loadfile", "load", "loadstring", "collectgarbage", "io", "os", "package", "debug"] {
        g.set(k, Value::Nil)?;
    }
    g.get::<Table>("string")?.set("dump", Value::Nil)?;
    let host = lua.create_table()?;
    host.set("car", src.folder.as_str())?;
    host.set("mass", src.mass)?;
    host.set("offset", src.offset[1])?;
    host.set("lock", src.lock)?;
    let setup = lua.create_table()?;
    for (k, v) in &src.setup {
        let r = lua.create_table()?;
        r.set("value", *v)?;
        setup.set(k.as_str(), r)?;
    }
    host.set("setup", setup)?;
    let s = src.clone();
    host.set("lut", lua.create_function(move |_, f: String| Ok(s.data.get(&f.to_lowercase()).cloned()))?)?;
    lua.load(include_str!("carscript.lua")).set_name("=host").set_mode(TEXT).call::<()>(host.clone())?;
    // require: the car's own data files, each run once
    let done = lua.create_table()?;
    let s = src.clone();
    g.set("require", lua.create_function(move |lua, name: String| {
        let key = name.trim_start_matches("./").to_lowercase();
        if let Some(v) = done.get::<Option<Value>>(key.as_str())? {
            return Ok(v);
        }
        let Some(t) = s.data.get(&format!("{key}.lua")).or_else(|| s.data.get(&key)) else {
            return Err(mlua::Error::RuntimeError(format!("module {name} is not in the car's data")));
        };
        done.set(key.as_str(), true)?;
        let v: Value = lua.load(t.trim_start_matches('\u{feff}')).set_name(format!("={key}.lua")).set_mode(TEXT).call(())?;
        let v = if v.is_nil() { Value::Boolean(true) } else { v };
        done.set(key.as_str(), v.clone())?;
        Ok(v)
    })?)?;
    Ok((lua, host, used))
}

/// Runs one of the car's files, by its lower-case name.
pub(crate) fn run_file(lua: &Lua, src: &Source, name: &str) -> mlua::Result<()> {
    let t = src.data.get(name).ok_or_else(|| mlua::Error::RuntimeError(format!("no {name}")))?;
    lua.load(t.trim_start_matches('\u{feff}')).set_name(format!("={name}")).set_mode(TEXT).call::<()>(())
}

impl CarScript {
    pub fn new(src: &Arc<Source>) -> Result<CarScript, String> {
        Self::make(src).map_err(short)
    }

    fn make(src: &Arc<Source>) -> mlua::Result<CarScript> {
        let (lua, host, used) = world(src)?;
        run_file(&lua, src, "script.lua")?;
        Ok(CarScript {
            src: src.clone(),
            live: host.get("live")?,
            reset: host.get("reset")?,
            down: host.get("down")?,
            state: lua.create_table_with_capacity(65, 0)?,
            lua,
            used,
            last: [0.0; 4],
            keys: Keys::default(),
            push: Push { clutch: 1.0, ..Default::default() },
            log: crate::envc::var_os("EVOVIEW_CAR_SCRIPT_LOG").is_some(),
            n: 0,
            bad: 0,
        })
    }

    /// Whether its script turns the wheels.
    pub fn steers(&self) -> bool {
        self.src.rods.is_some()
    }

    pub fn offset(&self) -> [f32; 3] {
        self.src.offset
    }

    /// The car was put somewhere: the script starts over.
    pub fn restart(&mut self) {
        self.used.store(0, Ordering::Relaxed);
        self.last = [0.0; 4];
        self.push = Push { clutch: 1.0, ..Default::default() };
        if let Err(e) = self.reset.call::<()>(()) {
            eprintln!("car script {}: reset: {}", self.src.folder, short(e));
        }
    }

    pub fn step(&mut self, s: &State, keys: &Keys, dt: f32) -> Result<(), String> {
        self.used.store(0, Ordering::Relaxed);
        let p = self.run(s, keys, dt).map_err(short)?;
        if p.f.iter().chain(&p.m).chain(&p.wheel).any(|v| !v.is_finite()) {
            // (a step's 0 / 0 is not kept; a script that stays there starts over)
            self.push = Push { angles: self.push.angles, clutch: 1.0, ..Default::default() };
            self.bad += 1;
            if self.bad > 100 {
                self.bad = 0;
                self.restart();
            }
            return Ok(());
        }
        self.bad = 0;
        self.push = p;
        self.n += 1;
        if self.log && self.n % 100 == 0 {
            eprintln!("CARSCRIPT v {:.1?} g {:.2?} steer {:+.2} | f {:.0?} m {:.0?} wheel {:.0?} boost {:?} engine {:?} clutch {:.2} angles {:.1?} slip {:.2?} load {:.0?}",
                s.v_local, s.g, s.steer, p.f, p.m, p.wheel, p.boost, p.engine, p.clutch, p.angles.map(|a| a.map(f32::to_degrees)),
                s.wheels.map(|w| w[1]), s.wheels.map(|w| w[3]));
        }
        Ok(())
    }

    fn run(&mut self, s: &State, keys: &Keys, dt: f32) -> mlua::Result<Push> {
        if *keys != self.keys {
            for (n, on) in keys.names() {
                self.down.raw_set(n, on)?;
            }
            self.keys = *keys;
        }
        for (i, v) in s.list(dt, keys).iter().enumerate() {
            self.state.raw_seti(i + 1, *v)?;
        }
        let out: Table = self.live.call(&self.state)?;
        let mut v = [0.0f32; 39];
        for (i, o) in v.iter_mut().enumerate() {
            *o = out.raw_get(i + 1)?;
        }
        let some = |x: f32| x.is_finite().then_some(x);
        let mut inputs = [0.0; 24];
        inputs.copy_from_slice(&v[15..39]);
        let angles = self.src.rods.as_ref().map(|r| {
            let a: [f32; 4] = std::array::from_fn(|k| r[k].angle(inputs[r[k].input[0]], inputs[r[k].input[1]], self.last[k]));
            self.last = a;
            // inboard is right on the left wheels, left on the right ones
            [a[0], -a[1], a[2], -a[3]]
        });
        Ok(Push {
            f: [v[0], v[1], v[2]], m: [v[3], v[4], v[5]], wheel: [v[6], v[7], v[8], v[9]],
            boost: some(v[10]), engine: some(v[11]), extra: some(v[12]).unwrap_or(0.0), clutch: some(v[13]).unwrap_or(1.0), ffb: some(v[14]),
            angles, inputs,
        })
    }

    /// Bytes the script's Lua holds.
    #[cfg(test)]
    fn memory(&self) -> usize {
        self.lua.used_memory()
    }
}

/// EVOVIEW_RIG_PAD=1 EVOVIEW_RIG_SCRIPT=1: a scripted car on the pad - up to
/// speed, half and full steering held under power, straight again, a jump.
pub fn pad(rc: &mut crate::rigcar::RigCar) {
    use crate::trackdrive::Controls;
    let ground = &crate::rigcar::flat_pad();
    rc.auto_box = true;
    rc.place(glam::Vec3::new(0.0, 0.0, -1500.0), 0.0);
    let mut acc = 0.0;
    let mut t = 0.0f32;
    let t0 = std::time::Instant::now();
    let mut steps = 0u32;
    let y0 = rc.cg.y;
    let (mut worst, mut high) = (0.0f32, 0.0f32);
    let mut show = |what: &str, secs: f32, every: f32, f: &dyn Fn(f32, f32) -> Controls, rc: &mut crate::rigcar::RigCar| {
        let (end, mut next) = (t + secs, t);
        let start = t;
        while t < end {
            let v = rc.v.length() * 3.6;
            rc.step(&f(v, t - start), 0.01, ground, &mut acc);
            steps += 1;
            t += 0.01;
            let (vf, vl) = (rc.v.dot(rc.forward()), rc.v.dot(rc.left()));
            let slip = vl.atan2(vf).to_degrees();
            worst = worst.max(slip.abs().min(180.0));
            high = high.max(rc.cg.y - y0);
            if t >= next {
                next += every;
                let a = rc.script.as_ref().and_then(|s| s.push.angles).map(|a| a.map(|x| x.to_degrees().round()));
                let ffb = rc.script.as_ref().and_then(|s| s.push.ffb).unwrap_or(0.0);
                println!("SCRIPTPAD {what:8} t {t:5.1} ffb {ffb:+.2} (+ pushes left) {v:5.0} km/h slip {slip:+6.1} deg yaw {:+6.1} deg/s height {:+.2} m wheels (+ right) {a:?} on ground {}",
                    rc.w.y.to_degrees(), rc.cg.y - y0, rc.c.iter().filter(|c| c.on_ground).count());
            }
        }
    };
    let base = Controls { analog: true, ..Default::default() };
    let hold = move |v: f32, to: f32| ((to - v) * 0.05 + 0.15).clamp(0.0, 0.6);
    show("launch", 5.0, 1.0, &|v, _| Controls { throttle: hold(v, 150.0), ..base }, rc);
    show("half", 4.0, 0.5, &|v, _| Controls { throttle: hold(v, 150.0), steer: -0.5, ..base }, rc);
    show("straight", 2.0, 0.5, &|v, _| Controls { throttle: hold(v, 150.0), ..base }, rc);
    show("full", 5.0, 0.5, &|v, _| Controls { throttle: hold(v, 150.0), steer: -1.0, ..base }, rc);
    show("straight", 2.0, 0.5, &|v, _| Controls { throttle: hold(v, 150.0), ..base }, rc);
    show("jump", 2.5, 0.25, &|v, s| Controls { throttle: hold(v, 100.0), script: Keys { jacks: s < 1.0, ..Default::default() }, ..base }, rc);
    show("burner", 3.0, 1.0, &|_, _| Controls { throttle: 0.5, script: Keys { burner: true, ..Default::default() }, ..base }, rc);
    show("brake", 3.0, 1.0, &|_, _| Controls { brake: 0.6, ..base }, rc);
    drop(show);
    println!("SCRIPTPAD most slip {worst:.0} deg, highest {high:.2} m, {:.2} ms a 10 ms step, script {}",
        t0.elapsed().as_secs_f32() * 1000.0 / steps as f32, if rc.script.is_some() { "running" } else { "STOPPED" });
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car(lua: &str) -> Result<CarScript, String> {
        let mut data = BTreeMap::new();
        data.insert("script.lua".to_string(), lua.to_string());
        data.insert("part.lua".to_string(), "return { k = 3 }".to_string());
        data.insert("setup.ini".to_string(), "[CUSTOM_SCRIPT_ITEM_1]\nDEFAULT=2\nLUT=o.lut\n[CUSTOM_SCRIPT_ITEM_2]\nDEFAULT=9\n".to_string());
        data.insert("o.lut".to_string(), "a|0.5\nb|1\nc|7\n".to_string());
        data.insert("car.ini".to_string(), "[BASIC]\nGRAPHICS_OFFSET=0,-0.4,0\nTOTALMASS=800\n".to_string());
        CarScript::new(&Arc::new(Source::read("t", &data).unwrap()))
    }

    fn flat() -> State {
        State { clutch: 1.0, side: [1.0, 0.0, 0.0], up: [0.0, 1.0, 0.0], look: [0.0, 0.0, 1.0], ground: Some(([0.0, 1.0, 0.0], 0.0)), ..Default::default() }
    }

    #[test]
    fn the_script_sees_the_car_and_pushes_it() {
        let mut c = car("local p = require('part')\nlocal b = ac.ControlButton('__EXT_LIGHT_B')\nfunction script.update(dt)\n\
            ac.addForce(vec3(0, 0.5, -1), true, vec3(0, 0, 100 * p.k * ac.accessCarPhysics().gas), true)\n\
            ac.addForce(car.position, false, vec3(0, b:down() and 10 or 0, 0), false)\n\
            ac.addElectricTorque(ac.Wheel.RearLeft, ac.getScriptSetupValue('CUSTOM_SCRIPT_ITEM_1').value)\n\
            ac.accessCarPhysics().controllerInputs[4] = physics.raycastTrack(car.position + car.up, -car.up, 5)\n\
            ac.accessCarPhysics().controllerInputs[5] = ac.getScriptSetupValue('CUSTOM_SCRIPT_ITEM_2').value\nend").unwrap();
        // facing +x, 0.25 m over the ground
        let s = State { gas: 0.5, side: [0.0, 0.0, -1.0], look: [1.0, 0.0, 0.0], pos: [5.0, 0.25, 0.0], ..flat() };
        c.step(&s, &Keys { burner: true, ..Default::default() }, 0.003).unwrap();
        let p = c.push;
        assert_eq!((p.f, p.m[0]), ([0.0, 10.0, 150.0], 75.0));
        assert_eq!(p.wheel, [0.0, 0.0, 7.0, 0.0]);
        assert!((p.inputs[4] - 1.25).abs() < 1e-5 && p.inputs[5] == 9.0, "{:?}", p.inputs);
        c.step(&s, &Keys::default(), 0.003).unwrap();
        assert_eq!(c.push.f[1], 0.0);
    }

    #[test]
    fn it_stays_in_its_box_and_never_hangs() {
        for bad in ["io.open('x')", "os.execute('x')", "load('return 1')()", "require('../x')", "while true do end",
            "local t = {} while true do t[#t + 1] = ('x'):rep(1000000) end", "x = = 1"] {
            assert!(car(bad).is_err(), "{bad}");
        }
        let mut c = car("function script.update() while true do end end").unwrap();
        assert!(c.step(&flat(), &Keys::default(), 0.003).is_err());
        let mut c = car("function script.update() ac.addForce(vec3(), true, vec3(0/0, 0, 0), true) end").unwrap();
        c.step(&flat(), &Keys::default(), 0.003).unwrap();
        assert_eq!(c.push.f, [0.0; 3]);
        // and holds no more memory after a while
        let mut c = car("function script.update() ac.debug('x', vec3(1, 2, 3) * 2) end").unwrap();
        for _ in 0..2000 { c.step(&flat(), &Keys::default(), 0.003).unwrap(); }
        assert!(c.memory() < 20 << 20, "{}", c.memory());
    }

    #[test]
    fn a_wheel_goes_all_the_way_round() {
        let l = vec![(-1.0, -1.0), (1.0, 1.0)];
        let s = Swivel { input: [0, 1], lut: [l.clone(), l], ends: [[[0.0, 1.0], [0.0, 0.5]], [[1.0, 0.0], [0.0, 0.5]]] };
        let (mut last, mut want) = (0.0f32, 0.0f32);
        while want < 7.5 {
            want += 0.0105; // 200 deg/s
            let (x, z) = (0.5 * want.sin(), 0.5 * want.cos());
            last = s.angle(x.hypot(1.0 - z) - 0.5, (1.0 - x).hypot(z) - 1.25f32.sqrt(), last);
            assert!((last - want).abs() < 2e-3, "{want}: {last}");
        }
    }
}
