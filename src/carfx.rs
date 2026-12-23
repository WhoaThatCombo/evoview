//! What a CSP car's graphics script shows and plays: the jet's flames and
//! smoke, the glow of its hot parts, its turbines' sound.
//!
//! The T-180s' physics runs in carscript.rs. What one sees and hears of it
//! CSP leaves to a second script, `extension/<SCRIPT>` named by the car's
//! ext_config.ini ([SCRIPT_...]), which reads the physics script's controller
//! inputs and says each frame: this much flame there, that mesh so bright,
//! this event's `rpm` so high. The same script runs here, once a frame, in a
//! sandbox of its own (carscript.rs `world` + carfx.lua, the same limits),
//! and what it asks for goes to evoview's particles (particles.rs `Jet`), its
//! lamps (lights.rs Class::Ac1Script) and FMOD (scriptsound.rs).
//!
//! Only for a car whose physics script runs: other cars' scripts (displays,
//! doors) stay unread. EVOVIEW_CAR_FX=0: none. EVOVIEW_CAR_SCRIPT_LOG=1: what
//! it asks for, once a second.

use crate::ac1::ini::Ini;
use crate::carscript::{self, Keys, State};
use crate::particles::Jet;
use glam::{Mat4, Vec3};
use mlua::{Function, Lua, Table};
use std::collections::BTreeMap;
use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

/// Most glows a car may have (the LED colour rows of the fx block it uses).
pub const GLOWS: usize = 16;

#[derive(Debug)]
pub struct Source {
    car: Arc<carscript::Source>,
    /// the script's file, lower case
    main: String,
    /// the car's folder on disk (its sound bank)
    pub dir: std::path::PathBuf,
    /// what evoview turned the model by about x (ac1/car.rs), rad: the
    /// script's places are the model's own
    pub pitch: f32,
}

/// A `findMeshes` of the script: its filter, and whether the meshes get a
/// material of their own (else every mesh of that material glows with them).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshRef {
    pub filter: String,
    pub unique: bool,
}

/// A smoke emitter's settings (ac.Particles.Smoke).
#[derive(Clone, Copy, Debug, Default)]
pub struct SmokeDef {
    pub color: [f32; 3],
    pub alpha: f32,
    pub thickness: f32,
    pub life: f32,
    pub size: f32,
    pub spread: f32,
    pub grow: f32,
    pub rise: f32,
    pub fade_in: bool,
}

/// One flame:emit() (the car's axes, m, m/s).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Flame {
    pub color: [f32; 3],
    pub alpha: f32,
    pub size: f32,
    pub temp: f32,
    pub intensity: f32,
    pub pos: [f32; 3],
    pub vel: [f32; 3],
    pub amount: f32,
}

/// One smoke:emit().
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Smoke {
    pub def: usize,
    pub pos: [f32; 3],
    pub vel: [f32; 3],
    pub amount: f32,
}

/// An ac.AudioEvent as it stands this frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Sound {
    /// how often it was started; whether it still should play
    pub starts: u32,
    pub on: bool,
    pub volume: f32,
    /// x its volume from inside the car / from outside
    pub inside: f32,
    pub outside: f32,
    pub pos: [f32; 3],
    pub dir: [f32; 3],
    pub up: [f32; 3],
    /// (index into CarFx::params, value)
    pub params: Vec<(usize, f32)>,
}

/// What the script asked for in a frame.
#[derive(Clone, Debug, Default)]
pub struct Frame {
    pub flames: Vec<Flame>,
    pub smokes: Vec<Smoke>,
    /// ksEmissive per MeshRef
    pub glow: Vec<[f32; 3]>,
    /// per event of CarFx::events
    pub sounds: Vec<Sound>,
}

impl Frame {
    /// carfx.lua's list of records.
    fn read(v: &[f32]) -> Frame {
        let mut f = Frame::default();
        let mut i = 0;
        let v3 = |a: &[f32]| [a[0], a[1], a[2]];
        while i < v.len() {
            let len = match v[i] as u32 { 1 => 14, 2 => 8, 3 => 4, 4 => 15, 5 => 3, _ => return f };
            let Some(a) = v.get(i + 1..i + 1 + len) else { return f };
            let id = a[0].clamp(0.0, 255.0) as usize;
            match v[i] as u32 {
                1 => f.flames.push(Flame { color: v3(a), alpha: a[3], size: a[4], temp: a[5], intensity: a[6], pos: v3(&a[7..]), vel: v3(&a[10..]), amount: a[13] }),
                2 => f.smokes.push(Smoke { def: id, pos: v3(&a[1..]), vel: v3(&a[4..]), amount: a[7] }),
                3 => f.glow.push(v3(&a[1..]).map(|x| x.clamp(0.0, 1000.0))),
                4 => f.sounds.push(Sound { starts: a[1] as u32, on: a[2] > 0.0, volume: a[3].clamp(0.0, 4.0), inside: a[4].clamp(0.0, 10.0), outside: a[5].clamp(0.0, 10.0),
                    pos: v3(&a[6..]), dir: v3(&a[9..]), up: v3(&a[12..]), params: Vec::new() }),
                _ => if let Some(s) = f.sounds.get_mut(id) { s.params.push((a[1].max(0.0) as usize, a[2])) },
            }
            i += 1 + len;
        }
        f
    }
}

/// Whether CSP's mesh filter takes a name: names after commas, `?` any run of
/// characters.
pub fn matches(filter: &str, name: &str) -> bool {
    fn one(p: &[u8], n: &[u8]) -> bool {
        match p.split_first() {
            None => n.is_empty(),
            Some((b'?', rest)) => (0..=n.len()).any(|k| one(rest, &n[k..])),
            Some((c, rest)) => n.first().is_some_and(|x| x.eq_ignore_ascii_case(c)) && one(rest, &n[1..]),
        }
    }
    // (more wildcards than anyone writes would take for ever)
    filter.split(',').map(str::trim).any(|p| !p.is_empty() && p.matches('?').count() <= 4 && one(p.as_bytes(), name.as_bytes()))
}

impl Source {
    /// The graphics script of a car whose data has a physics script.
    pub fn read(dir: &Path, folder: &str, pitch: f32) -> Option<Arc<Source>> {
        let off = |k: &str| crate::envc::var(k).is_ok_and(|v| v == "0");
        if off("EVOVIEW_CAR_SCRIPT") || off("EVOVIEW_CAR_FX") {
            return None;
        }
        let ext = dir.join("extension");
        let cfg = Ini::parse(&std::fs::read(ext.join("ext_config.ini")).ok()?);
        crate::ac1::car::data_file(dir, "script.lua")?;
        let main = cfg.sections().iter().filter(|s| s.to_uppercase().starts_with("SCRIPT_")).find_map(|s| cfg.get(s, "SCRIPT"))?.trim().to_lowercase();
        let mut data = BTreeMap::new();
        for e in std::fs::read_dir(&ext).ok()?.flatten() {
            let n = e.file_name().to_string_lossy().to_lowercase();
            if (n.ends_with(".lua") || n.ends_with(".lut")) && e.metadata().is_ok_and(|m| m.is_file() && m.len() < 4 << 20) {
                data.insert(n, String::from_utf8_lossy(&std::fs::read(e.path()).ok()?).into_owned());
            }
        }
        let car = carscript::Source { folder: folder.to_string(), data, mass: 1000.0, lock: 450.0, ..Default::default() };
        Some(Arc::new(Source { car: Arc::new(car), main, dir: dir.to_path_buf(), pitch }))
    }
}

pub struct CarFx {
    pub src: Arc<Source>,
    // (kept: the functions below live in it)
    _lua: Lua,
    live: Function,
    down: Table,
    state: Table,
    more: Table,
    used: Arc<AtomicU64>,
    names: Table,
    pub meshes: Vec<MeshRef>,
    pub smokes: Vec<SmokeDef>,
    /// the FMOD events it made, and the parameters it sets, by name
    pub events: Vec<String>,
    pub params: Vec<String>,
    pub frame: Frame,
    log: bool,
    n: u32,
    spent: std::time::Duration,
}

impl CarFx {
    /// Loads and starts the script; the error says why it will not run.
    pub fn new(src: &Arc<Source>) -> Result<CarFx, String> {
        Self::make(src).map_err(carscript::short)
    }

    fn make(src: &Arc<Source>) -> mlua::Result<CarFx> {
        let (lua, host, used) = carscript::world(&src.car)?;
        lua.load(include_str!("carfx.lua")).set_name("=fxhost").set_mode(mlua::chunk::ChunkMode::Text).call::<()>(host.clone())?;
        carscript::run_file(&lua, &src.car, &src.main)?;
        let list = |k: &str| -> mlua::Result<Vec<Table>> { host.get::<Table>(k)?.sequence_values().collect() };
        let meshes = list("meshes")?.iter().map(|t| Ok(MeshRef { filter: t.get("filter")?, unique: t.get("unique")? })).collect::<mlua::Result<Vec<_>>>()?;
        let smokes = list("smokes")?.iter().map(|t| {
            let v: Vec<f32> = t.sequence_values().collect::<mlua::Result<_>>()?;
            Ok(SmokeDef { color: [v[0], v[1], v[2]], alpha: v[3], thickness: v[4], life: v[5], size: v[6], spread: v[7], grow: v[8], rise: v[9], fade_in: v[10] as u32 & 1 != 0 })
        }).collect::<mlua::Result<Vec<_>>>()?;
        let events = list("sounds")?.iter().map(|t| t.get("event")).collect::<mlua::Result<Vec<String>>>()?;
        Ok(CarFx {
            src: src.clone(),
            live: host.get("frame")?,
            down: host.get("down")?,
            names: host.get("params")?,
            state: lua.create_table_with_capacity(65, 0)?,
            more: lua.create_table_with_capacity(27, 0)?,
            _lua: lua,
            used,
            meshes,
            smokes,
            events,
            params: Vec::new(),
            frame: Frame::default(),
            log: crate::envc::var_os("EVOVIEW_CAR_SCRIPT_LOG").is_some(),
            n: 0,
            spent: Default::default(),
        })
    }

    /// A frame: the car, the physics script's controller inputs, the buttons.
    /// Err: the script failed and is to be dropped.
    pub fn step(&mut self, s: &State, inputs: &[f32; 24], keys: &Keys, lights: bool, dt: f32) -> Result<(), String> {
        let t0 = std::time::Instant::now();
        self.used.store(0, Ordering::Relaxed);
        self.frame = self.run(s, inputs, keys, lights, dt).map_err(carscript::short)?;
        self.spent += t0.elapsed();
        self.n += 1;
        if self.log && self.n % 60 == 0 {
            let f = &self.frame;
            eprintln!("CARFX {:.0} us a frame | inputs {:.2?} | flames {:?} | smoke {:?} | glow {:?}", self.spent.as_micros() as f64 / self.n as f64,
                &inputs[8..20], f.flames.iter().map(|x| (x.pos, x.vel, x.amount)).collect::<Vec<_>>(), f.smokes, f.glow);
        }
        Ok(())
    }

    /// The script's mean time a frame, microseconds.
    pub fn cost_us(&self) -> f32 {
        self.spent.as_micros() as f32 / self.n.max(1) as f32
    }

    fn run(&mut self, s: &State, inputs: &[f32; 24], keys: &Keys, lights: bool, dt: f32) -> mlua::Result<Frame> {
        for (n, on) in keys.names() {
            self.down.raw_set(n, on)?;
        }
        for (i, v) in s.list(dt, keys).iter().enumerate() {
            self.state.raw_seti(i + 1, *v)?;
        }
        for (i, v) in inputs.iter().copied().chain([lights, keys.burner, keys.jacks].map(|b| b as u32 as f32)).enumerate() {
            self.more.raw_seti(i + 1, v)?;
        }
        let (out, n): (Table, usize) = self.live.call((&self.state, &self.more))?;
        let v = (1..=n).map(|i| out.raw_get(i)).collect::<mlua::Result<Vec<f32>>>()?;
        if self.names.raw_len() > self.params.len() {
            self.params = self.names.sequence_values().collect::<mlua::Result<_>>()?;
        }
        Ok(Frame::read(&v))
    }

    /// The model's own axes -> the drawn car's.
    pub fn turn(&self) -> Mat4 {
        Mat4::from_rotation_x(self.src.pitch)
    }

    /// The flames as jets in the world: `body` the drawn car's matrix, `v`
    /// the car's velocity in its own axes. The flames of one exhaust are one.
    pub fn jets(&self, body: Mat4, v: [f32; 3]) -> Vec<Jet> {
        let m = body * self.turn();
        let mut l: Vec<([f32; 3], Jet)> = Vec::new();
        for f in &self.frame.flames {
            let k = f.amount.clamp(0.0, 4.0);
            let col = temp_rgb(f.temp) * Vec3::from(f.color) * f.alpha.clamp(0.0, 4.0);
            let e = k * (0.5 + 0.5 * f.intensity.clamp(0.0, 2.0));
            let j = match l.iter_mut().find(|j| j.0 == f.pos) {
                Some(j) => &mut j.1,
                None => {
                    l.push((f.pos, Jet::default()));
                    &mut l.last_mut().unwrap().1
                }
            };
            // CSP shows a particle where the car was a frame ago, and the
            // scripts put it that much ahead (0.01 s): taken back
            let p = Vec3::from(f.pos) - Vec3::from(v) * 0.01;
            j.pos = m.transform_point3(p);
            j.vel = m.transform_vector3(f.vel.into()).clamp_length_max(60.0);
            j.size = j.size.max(f.size.clamp(0.0, 10.0));
            j.amount += k;
            j.color += col * e;
        }
        l.into_iter().map(|x| x.1).collect()
    }
}

/// The colour of a flame of CSP's `temperatureMultiplier` ("from red to
/// blue"): a black body's, as linear light, all as bright as 1's.
/// ⚠ 1 taken as 2100 K, a sooty flame.
pub fn temp_rgb(k: f32) -> Vec3 {
    let t = (2100.0 * k.clamp(0.2, 20.0)).clamp(1000.0, 20000.0) / 100.0;
    // the usual fit to the black body's sRGB (Helland)
    let (r, g, b) = if t <= 66.0 {
        (255.0, 99.470_8 * t.ln() - 161.119_57, if t <= 19.0 { 0.0 } else { 138.517_73 * (t - 10.0).ln() - 305.044_8 })
    } else {
        (329.698_73 * (t - 60.0).powf(-0.133_204_76), 288.122_17 * (t - 60.0).powf(-0.075_514_85), 255.0)
    };
    let c = Vec3::new(r, g, b).clamp(Vec3::ZERO, Vec3::splat(255.0)).map(|x| (x / 255.0).powf(2.2));
    c * (0.42 / c.dot(Vec3::new(0.2126, 0.7152, 0.0722)).max(0.1))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car(lua: &str) -> Result<CarFx, String> {
        let mut data = BTreeMap::new();
        data.insert("g.lua".to_string(), lua.to_string());
        data.insert("where.lua".to_string(), "return { at = vec3(0, 0.5, -2) }".to_string());
        let car = carscript::Source { folder: "t".into(), data, ..Default::default() };
        CarFx::new(&Arc::new(Source { car: Arc::new(car), main: "g.lua".into(), dir: Default::default(), pitch: 0.0 }))
    }

    fn at() -> State {
        State { gas: 1.0, side: [1.0, 0.0, 0.0], up: [0.0, 1.0, 0.0], look: [0.0, 0.0, 1.0], v_local: [0.0, 0.0, 10.0], v_world: [0.0, 0.0, 10.0], ..Default::default() }
    }

    #[test]
    fn what_a_script_asks_for() {
        let mut c = car("local w = require('where')\nlocal phys = ac.getCarPhysics(0)\n\
            local f = ac.Particles.Flame({ color = rgbm(1, 0.5, 1, 1), size = 3, temperatureMultiplier = 8, flameIntensity = 1 })\n\
            local s = ac.Particles.Smoke({ color = rgbm(0.3, 0.3, 0.3, 0.1), life = 10, flags = ac.Particles.SmokeFlags.FadeIn })\n\
            local hot, bad = ac.findMeshes('Turbine_SUB3'), ac.findMeshes(nil):ensureUniqueMaterials()\n\
            local own = ac.findMeshes('A?'):ensureUniqueMaterials()\n\
            local e = ac.AudioEvent('/cars/' .. ac.getCarID(0) .. '/turbine', true, true)\n\
            e.volume, e.cameraInteriorMultiplier = 0.8, 0.5\n\
            e:setPosition(w.at, vec3(0, 1, 0), vec3(0, 0, -1)) e:start()\n\
            local l, was = ac.accessCarLight('LIGHT_1'), false\n\
            function script.update(dt)\n\
            l.intensity = 3\n\
            e:setParam('rpm', phys.scriptControllerInputs[10]):setParam('throttle', car.gas)\n\
            f:emit(w.at, vec3(0, 0, -3) + car.localVelocity * -0.35, phys.scriptControllerInputs[12]) f:emit(w.at, vec3(), 0)\n\
            s:emit(w.at, vec3(0, 0, -9), 0.2)\n\
            hot:setMaterialProperty('ksEmissive', vec3(2, 2, 4) * car.gas) own:setMaterialProperty('ksEmissive', rgb(1, 0/0, 0))\n\
            local j = ac.ControlButton('__EXT_LIGHT_JUMPJACK_LEFT'):down()\n\
            if was and not j then e:stop() end\n\
            was = j ac.somethingNew(1) f:unheardOf() ac.debug('x', 1) end").unwrap();
        assert_eq!(c.events, ["/cars/t/turbine"]);
        assert_eq!(c.meshes.iter().map(|m| (m.filter.as_str(), m.unique)).collect::<Vec<_>>(), [("Turbine_SUB3", false), ("", true), ("A?", true)]);
        assert!(c.smokes.len() == 1 && c.smokes[0].fade_in && c.smokes[0].life == 10.0);
        let mut x = [0.0; 24];
        (x[10], x[12]) = (9000.0, 0.7);
        c.step(&at(), &x, &Keys { jack_left: true, ..Default::default() }, false, 0.016).unwrap();
        let f = &c.frame;
        assert_eq!(f.flames, [Flame { color: [1.0, 0.5, 1.0], alpha: 1.0, size: 3.0, temp: 8.0, intensity: 1.0, pos: [0.0, 0.5, -2.0], vel: [0.0, 0.0, -6.5], amount: 0.7 }]);
        assert_eq!(f.smokes, [Smoke { def: 0, pos: [0.0, 0.5, -2.0], vel: [0.0, 0.0, -9.0], amount: 0.2 }]);
        assert_eq!(f.glow, [[2.0, 2.0, 4.0], [0.0; 3], [1.0, 0.0, 0.0]]);
        assert!(f.sounds[0].on && f.sounds[0].starts == 1 && f.sounds[0].inside == 0.5 && f.sounds[0].dir == [0.0, 1.0, 0.0]);
        let p: BTreeMap<_, _> = f.sounds[0].params.iter().map(|p| (c.params[p.0].as_str(), p.1)).collect();
        assert_eq!(p, [("rpm", 9000.0), ("throttle", 1.0)].into());
        // facing +z at the origin: the jet leaves behind it
        let j = c.jets(Mat4::IDENTITY, [0.0, 0.0, 10.0]);
        assert!(j.len() == 1 && (j[0].pos - Vec3::new(0.0, 0.5, -2.1)).length() < 1e-5 && j[0].vel.z < -6.0);
        c.step(&at(), &x, &Keys::default(), false, 0.016).unwrap();
        assert!(!c.frame.sounds[0].on);
    }

    #[test]
    fn it_stays_in_its_box() {
        for bad in ["io.open('x')", "require('../g')", "while true do end", "local t = {} while true do t[#t + 1] = ('x'):rep(1000000) end", "x = = 1"] {
            assert!(car(bad).is_err(), "{bad}");
        }
        assert!(car("function script.update() while true do end end").unwrap().step(&at(), &[0.0; 24], &Keys::default(), false, 0.01).is_err());
        // endless asking: cut off, not kept
        let mut c = car("local f = ac.Particles.Flame({})\nfunction script.update() for i = 1, 9999 do f:emit(vec3(i, 0, 0), vec3(), 1) end\n\
            ac.findMeshes('m' .. sim.frame) ac.AudioEvent('/e' .. sim.frame) ac.Particles.Smoke({}) end").unwrap();
        for _ in 0..100 { c.step(&at(), &[0.0; 24], &Keys::default(), false, 0.01).unwrap(); }
        assert!(c.frame.flames.len() < 400 && c.frame.glow.len() <= GLOWS && c.frame.sounds.len() <= 64);
    }

    #[test]
    fn mesh_filters() {
        assert!(matches("Mach6Turbine_SUB3", "mach6turbine_sub3") && matches("a, FumeeBody.002", "FumeeBody.002") && matches("Glow?", "GLOW_1") && matches("?SUB?", "x_SUB1"));
        assert!(!matches("", "x") && !matches("a", "ab") && !matches("Glow?1", "GLOW_2") && !matches("??????????", "aaaa"));
    }

    #[test]
    fn hotter_is_bluer() {
        let (a, b, c) = (temp_rgb(1.0), temp_rgb(2.5), temp_rgb(8.0));
        assert!(a.x > 0.8 && a.y < 0.5 && a.z < 0.1, "{a}");
        assert!(b.z > a.z && c.z > 1.5 * c.x, "{b} {c}");
    }
}
