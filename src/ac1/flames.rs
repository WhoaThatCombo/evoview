//! An AC1 car's exhaust flames: data/flames.ini (where the pipes are),
//! data/flame_presets.ini (what a flame is made of) and the car's
//! texture/flames, drawn as AC1 draws them (acs.exe with its acs.pdb:
//! Flames::loadFlames, update, drawFlame and the backfire handler).
//!
//! A backfire (ac1sound.rs `Backfire`) long enough after the last one burns
//! what gathered in the pipe: the START sprites, the LOOP ones while there is
//! fuel, then the END ones; sooner it only spits the FLASH ones. A sprite is a
//! billboard at its OFFSET (z along the pipe), SIZE half its side, RGB and
//! alpha x the car's INTENSITY. CSP's [EXHAUST_FLAMES] adds flames on flat
//! shifts, on the limiter and with anti-lag, [PARTICLES_FX_EXHAUST_FLAMES]
//! scales them.

use super::ini::Ini;
use crate::ac1sound::Backfire;
use crate::fxdata::{EmitterDef, ParticleMat};
use crate::particles::Instance;
use glam::{Mat4, Vec3};
use std::path::Path;

/// ⚠ AC1's sprites blend over the frame at INTENSITY; these add to it, this
/// much as bright, by eye.
const LIGHT: f32 = 0.8;

/// AC1's frames: its sprites' times count them.
const FPS: f32 = 60.0;

#[derive(Clone, Copy, Debug, PartialEq)]
struct Sprite {
    trigger: f32,
    offset: Vec3,
    size: f32,
    /// 0 flash (f*.dds), 1 body (x*), 2 tail (l*)
    kind: usize,
    color: [f32; 4],
}

#[derive(Clone, Copy, Debug)]
struct Pipe {
    at: Vec3,
    dir: Vec3,
    size: f32,
    left: bool,
}

/// CSP's extra reasons for a flame ([EXHAUST_FLAMES]).
#[derive(Clone, Copy, Debug, Default)]
struct Extra {
    /// intensity (0 off), gas and rpm thresholds, duration s, cooldown s, chance
    shift: [f32; 6],
    /// intensity (0 off), delay s, rpm
    limiter: [f32; 3],
    /// intensity (0 off), delay s, shortest and longest pause s, boost
    antilag: [f32; 5],
}

#[derive(Clone, Debug)]
pub struct Flames {
    pipes: Vec<Pipe>,
    /// coloured by CSP's COLOR_MULT: of the sprites only their shape counts
    /// (there is no blue in AC1's to colour)
    hue: bool,
    /// START, LOOP, END, FLASH
    sets: [Vec<Sprite>; 4],
    intensity: f32,
    /// frames a unit of fuel burns, and how long (s) it gathers before it is
    /// more than a flash
    burn: f32,
    threshold: f32,
    bf: Option<Backfire>,
    extra: Extra,
    /// the texture files, by kind
    pub textures: [Vec<String>; 3],
    /// their emitter defs, by kind: the first, how many
    defs: [(usize, usize); 3],
    /// what the model was turned about x, rad (ac1/car.rs)
    pub pitch: f32,
}

impl Flames {
    /// None: the car has none (AC1 wants both files and the textures).
    pub fn read(dir: &Path) -> Option<Flames> {
        let ini = |n: &str| super::car::data_file(dir, n).map(|t| Ini::parse(t.as_bytes()));
        let ext = std::fs::read(dir.join("extension/ext_config.ini")).map(|b| Ini::parse(&b)).unwrap_or_default();
        let mut f = Self::parse(&ini("flames.ini")?, &ini("flame_presets.ini")?, &ext)?;
        f.bf = Backfire::read(&ini("sounds.ini").unwrap_or_default());
        for e in std::fs::read_dir(dir.join("texture/flames")).ok()?.flatten() {
            let n = e.file_name().to_string_lossy().to_lowercase();
            if n.ends_with(".dds") || n.ends_with(".png") {
                f.textures[match n.as_bytes()[0] { b'f' => 0, b'l' => 2, _ => 1 }].push(n);
            }
        }
        f.textures.iter_mut().for_each(|t| {
            t.sort();
            t.truncate(8);
        });
        f.textures.iter().any(|t| !t.is_empty()).then_some(f)
    }

    fn parse(ini: &Ini, presets: &Ini, ext: &Ini) -> Option<Flames> {
        let mult = |k: &str| ext.f32_or("PARTICLES_FX_EXHAUST_FLAMES", k, 1.0).clamp(0.0, 10.0);
        let pipes: Vec<Pipe> = (0..32).map(|n| format!("FLAME_{n}")).take_while(|s| ini.has(s)).filter_map(|s| {
            Some(Pipe {
                at: Vec3::from(ini.vec3(&s, "POSITION")?),
                dir: Vec3::from(ini.vec3(&s, "DIRECTION").unwrap_or([0.0, 0.0, -1.0])).try_normalize()?,
                size: ini.f32_or(&s, "SIZE_MULT", 1.0) * mult("SIZE_MULT"),
                left: ini.f32_or(&s, "IS_LEFT", 0.0) != 0.0,
            })
        }).collect();
        let scale = presets.f32_or("HEADER", "SIZE_MULT", 1.0);
        // ⚠ CSP colours its own flames, white-hot ones: a coloured COLOR_MULT
        // (blue flames) is taken for the sprites' hue, its 4th number for their
        // strength, to 4
        let mut tint = ext.get("PARTICLES_FX_EXHAUST_FLAMES", "COLOR_MULT").map(|v| super::ini::floats(v)).filter(|v| v.len() >= 3).unwrap_or(vec![1.0; 3]);
        tint.iter_mut().for_each(|x| *x = x.clamp(0.0, 4.0));
        let hue = tint[..3].iter().any(|x| (x - tint[0]).abs() > 0.05);
        let strong = tint.get(3).copied().unwrap_or(1.0);
        let sets = ["START", "LOOP", "END", "FLASH"].map(|k| (0..16).map(|n| format!("PRESET_{k}_{n}")).take_while(|s| presets.has(s)).filter_map(|s| {
            let mut c = super::ini::floats(presets.get(&s, "RGB")?);
            if hue && c.len() >= 3 {
                let top = c[..3].iter().fold(0.0f32, |a, b| a.max(*b));
                c[..3].fill(top);
            }
            (c.len() >= 3).then(|| Sprite {
                trigger: presets.f32_or(&s, "TRIGGER", 0.0),
                offset: presets.vec3(&s, "OFFSET").unwrap_or([0.0; 3]).into(),
                size: presets.f32_or(&s, "SIZE", 0.1) * scale,
                kind: presets.f32_or(&s, "TYPE", 0.0).clamp(0.0, 2.0) as usize,
                color: [c[0] / 255.0 * tint[0], c[1] / 255.0 * tint[1], c[2] / 255.0 * tint[2], c.get(3).copied().unwrap_or(1.0) * strong],
            })
        }).collect::<Vec<_>>());
        if pipes.is_empty() || sets.iter().all(|s| s.is_empty()) {
            return None;
        }
        // (off unless the car says so: CSP's own defaults are not known here)
        let x = |k: &str, d: f32| ext.f32_or("EXHAUST_FLAMES", k, d);
        let on = |k: &str| if x(k, 0.0) > 0.0 { x(&format!("{k}_INTENSITY"), 1.0).clamp(0.0, 2.0) } else { 0.0 };
        Some(Flames {
            pipes,
            hue,
            sets,
            intensity: ini.f32_or("HEADER", "INTENSITY", 30.0) * mult("INTENSITY_MULT"),
            burn: ini.f32_or("HEADER", "BURN_FUEL_MULT", 10.0).clamp(0.1, 100.0),
            threshold: ini.f32_or("HEADER", "FLASH_THRESHOLD", 5.0),
            bf: None,
            extra: Extra {
                shift: [on("FLAT_SHIFT"), x("FLAT_SHIFT_GAS_THRESHOLD", 0.5), x("FLAT_SHIFT_RPM_THRESHOLD", 4000.0), x("FLAT_SHIFT_DURATION", 0.1), x("FLAT_SHIFT_COOLDOWN", 0.2), x("FLAT_SHIFT_PROBABILITY", 1.0)],
                limiter: [on("LIMITER"), x("LIMITER_DELAY", 0.1), x("LIMITER_RPM_THRESHOLD", 0.0)],
                antilag: [on("ANTILAG"), x("ANTILAG_DELAY", 0.1), x("ANTILAG_INTERVAL_MIN", 0.05).max(0.02), x("ANTILAG_INTERVAL_MAX", 0.15).max(0.02), x("ANTILAG_TURBO_THRESHOLD", 0.1)],
            },
            textures: Default::default(),
            defs: [(0, 0); 3],
            pitch: 0.0,
        })
    }

    /// An emitter def a texture, `index` finding one the loader took in.
    pub fn defs(&mut self, out: &mut Vec<EmitterDef>, index: &dyn Fn(&str) -> Option<usize>) {
        for (k, names) in self.textures.iter().enumerate() {
            let first = out.len();
            out.extend(names.iter().filter_map(|n| index(n).map(|i| EmitterDef {
                path: format!("ac1/flame/{n}"),
                material: ParticleMat { cols: 1.0, rows: 1.0, basecolor: [1.0; 4], color_tex: Some(i), additive: true, jet: true, grey: self.hue,
                    emissive: 1.0 / crate::fxgpu::FLAME_GAIN, depth_fade: 0.05, ..Default::default() },
                ..Default::default()
            })));
            self.defs[k] = (first, out.len() - first);
        }
    }

    pub fn pipes(&self) -> usize {
        self.pipes.len()
    }
}

/// What the car does, for its flames.
#[derive(Clone, Copy, Debug, Default)]
pub struct Drive {
    pub gas: f32,
    pub rpm: f32,
    pub gear: i32,
    pub limiter: bool,
    pub boost: f32,
}

/// The flames of a car as they burn.
pub struct Burning {
    pub f: Flames,
    /// 0 none, 1 START, 2 LOOP, 3 END / FLASH; frames into it
    state: u8,
    frame: f32,
    fuel: f32,
    flashing: bool,
    /// more flashes to come
    again: u32,
    strength: f32,
    /// frames of flame so far (textures and turning)
    n: u32,
    /// the fuel gathered: seconds since the last flame, to 10
    gathered: f32,
    gas: f32,
    gear: i32,
    shift_t: f32,
    lim_t: f32,
    lag_t: f32,
    rng: u32,
}

impl Burning {
    pub fn new(f: Flames) -> Burning {
        Burning { f, state: 0, frame: 0.0, fuel: 0.0, flashing: false, again: 0, strength: 1.0, n: 0, gathered: 10.0, gas: 0.0, gear: 0, shift_t: 9.0, lim_t: 0.0, lag_t: 0.0, rng: 0x9E37 }
    }

    fn rand(&mut self) -> f32 {
        self.rng = self.rng.wrapping_mul(1664525).wrapping_add(1013904223);
        (self.rng >> 8) as f32 / (1u32 << 24) as f32
    }

    /// AC1's backfire: the gathered fuel burns, or, too little, spits.
    pub fn backfire(&mut self) {
        if self.state != 0 {
            return;
        }
        let r = self.rand();
        (self.frame, self.strength) = (0.0, 1.0);
        if self.gathered > self.f.threshold {
            (self.state, self.flashing) = (1, false);
            self.fuel = self.gathered - self.f.threshold + 1.0 + r;
        } else {
            (self.state, self.flashing, self.frame) = (3, true, -5.0);
            self.again = (r * (self.f.threshold - self.gathered)) as u32;
        }
        if crate::envc::var_os("EVOVIEW_FLAME_LOG").is_some() {
            println!("FLAME {} after {:.1} s", if self.flashing { "flash" } else { "flame" }, self.gathered);
        }
        self.gathered = 0.0;
    }

    /// A backfire with all the fuel there can be (EVOVIEW_FLAME_TEST).
    pub fn full(&mut self) {
        self.gathered = 10.0;
        self.backfire();
    }

    /// CSP's: a flame of `secs`.
    fn flame(&mut self, secs: f32, strength: f32) {
        if self.state == 0 || self.flashing {
            (self.state, self.frame, self.flashing) = (1, 0.0, false);
            self.fuel = 0.0;
        }
        self.fuel = self.fuel.max(secs * FPS / self.f.burn);
        self.strength = strength;
    }

    pub fn step(&mut self, d: &Drive, dt: f32) {
        self.gathered = (self.gathered + dt).min(10.0);
        self.gas += (d.gas - self.gas) * (10.0 * dt).min(1.0);
        let gas = self.gas;
        if self.f.bf.as_mut().is_some_and(|b| b.step(gas, d.rpm, dt)) {
            self.backfire();
        }
        // ---- CSP's
        let x = self.f.extra;
        self.shift_t += dt;
        if d.gear > self.gear && self.gear > 0 && x.shift[0] > 0.0 && d.gas >= x.shift[1] && d.rpm >= x.shift[2] && self.shift_t > x.shift[4] && self.rand() <= x.shift[5] {
            self.shift_t = 0.0;
            self.flame(x.shift[3], x.shift[0]);
        }
        if d.gear != 0 {
            self.gear = d.gear;
        }
        self.lim_t = if d.limiter && d.rpm >= x.limiter[2] { self.lim_t + dt } else { 0.0 };
        if x.limiter[0] > 0.0 && self.lim_t > x.limiter[1] {
            self.flame(0.05, x.limiter[0]);
        }
        if x.antilag[0] > 0.0 && d.gas < 0.1 && d.boost > x.antilag[4] {
            self.lag_t -= dt;
            if self.lag_t <= 0.0 {
                self.flame(0.03, x.antilag[0]);
                self.lag_t = x.antilag[2] + (x.antilag[3] - x.antilag[2]).max(0.0) * self.rand();
            }
        } else {
            self.lag_t = x.antilag[1];
        }
        // ---- the flame's course
        if self.state == 0 {
            return;
        }
        let frames = dt * FPS;
        self.n += 1;
        self.frame += frames;
        let last = |s: &[Sprite]| s.iter().map(|s| s.trigger).fold(0.0, f32::max);
        match self.state {
            1 if self.frame > last(&self.f.sets[0]) + 1.0 => (self.state, self.frame) = (2, 0.0),
            2 => {
                self.fuel -= frames / self.f.burn;
                if self.fuel <= 0.0 {
                    (self.state, self.frame) = (3, 0.0);
                }
            }
            3 if self.frame > last(&self.f.sets[if self.flashing { 3 } else { 2 }]) => {
                if self.flashing && self.again > 0 {
                    self.again -= 1;
                    self.frame = -5.0;
                } else {
                    self.state = 0;
                }
            }
            _ => {}
        }
    }

    /// The sprites burning now, by emitter def, for the car's matrix.
    pub fn sprites(&self, body: Mat4) -> Vec<(usize, Instance)> {
        let mut out = Vec::new();
        if self.state == 0 {
            return out;
        }
        let m = body * Mat4::from_rotation_x(self.f.pitch);
        let set = &self.f.sets[if self.flashing { 3 } else { self.state as usize - 1 }];
        for p in &self.f.pipes {
            let up = if p.dir.y.abs() > 0.95 { Vec3::Z } else { Vec3::Y };
            let side = up.cross(-p.dir).normalize();
            let up = (-p.dir).cross(side);
            for s in set.iter().filter(|s| if self.state == 3 { self.frame <= s.trigger } else { self.frame >= s.trigger }) {
                let (first, count) = self.f.defs[s.kind];
                if count == 0 {
                    continue;
                }
                let at = m.transform_point3(p.at + side * s.offset.x + up * s.offset.y + p.dir * s.offset.z);
                let k = s.color[3] * self.f.intensity * LIGHT * self.strength;
                let turn = self.n as f32 * [0.0, 10.0, 20.0][s.kind] * if p.left { -1.0 } else { 1.0 };
                out.push((first + self.n as usize % count, Instance {
                    pos_size: [at.x, at.y, at.z, s.size * p.size],
                    misc: [turn.to_radians(), 0.0, 1.0, 0.0],
                    tint: [s.color[0] * k, s.color[1] * k, s.color[2] * k, 1.0],
                    vel: [0.0; 4],
                }));
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car(ext: &str) -> Burning {
        let ini = Ini::parse(b"[HEADER]\nINTENSITY=60\nBURN_FUEL_MULT=10\nFLASH_THRESHOLD=6\n[FLAME_0]\nPOSITION=-0.9,0.2,-0.5\nDIRECTION=-5,0,0\nSIZE_MULT=2\nIS_LEFT=0\n[FLAME_1]\nPOSITION=0.4,0.3,-2\nDIRECTION=0,0,-1\n");
        let pre = Ini::parse(b"[PRESET_START_0]\nTRIGGER=0\nOFFSET=0,0,0.1\nSIZE=0.05\nTYPE=0\nRGB=255,180,15,0.2\n[PRESET_LOOP_0]\nTRIGGER=0\nOFFSET=0,0,0.2\nSIZE=0.1\nTYPE=1\nRGB=128,50,0,0.1\n\
            [PRESET_END_0]\nTRIGGER=2\nOFFSET=0,0,0\nSIZE=0.06\nTYPE=1\nRGB=255,190,0,0.1\n[PRESET_FLASH_0]\nTRIGGER=2\nOFFSET=0,0,0.02\nSIZE=0.06\nTYPE=2\nRGB=255,150,0,0.03\n");
        let mut f = Flames::parse(&ini, &pre, &Ini::parse(ext.as_bytes())).unwrap();
        f.textures = [vec!["f1.dds".into()], vec!["x1.dds".into(), "x2.dds".into()], vec!["l1.dds".into()]];
        let mut d = Vec::new();
        f.defs(&mut d, &|_| Some(0));
        assert_eq!((d.len(), f.defs), (4, [(0, 1), (1, 2), (3, 1)]));
        Burning::new(f)
    }

    /// frames with a flame at all, and its largest sprite
    fn run(b: &mut Burning, d: Drive, secs: f32) -> (usize, f32) {
        let (mut n, mut big) = (0, 0.0f32);
        for _ in 0..(secs * 60.0) as i32 {
            b.step(&d, 1.0 / 60.0);
            let s = b.sprites(Mat4::IDENTITY);
            n += !s.is_empty() as usize;
            big = s.iter().map(|s| s.1.pos_size[3]).fold(big, f32::max);
        }
        (n, big)
    }

    #[test]
    fn a_backfire_burns_what_gathered() {
        let mut b = car("");
        b.backfire();
        b.step(&Drive::default(), 1.0 / 60.0);
        let s = b.sprites(Mat4::IDENTITY);
        // both pipes, the first 10 cm out along its own way, twice the size
        assert!(s.len() == 2 && (s[0].1.pos_size[0] + 1.0).abs() < 1e-5 && s[0].1.pos_size[3] == 0.1 && (s[1].1.pos_size[2] + 2.1).abs() < 1e-5);
        // 10 s gathered, 6 to be a flame: 5-6 units of 10 frames
        let (n, big) = run(&mut b, Drive::default(), 3.0);
        assert!((48..68).contains(&n) && big == 0.2, "{n} {big}");
        // again at once: only a spit
        b.backfire();
        let (n, big) = run(&mut b, Drive::default(), 3.0);
        assert!((5..60).contains(&n) && big == 0.12, "{n} {big}");
    }

    #[test]
    fn csp_flames() {
        let mut b = car("[EXHAUST_FLAMES]\nFLAT_SHIFT=1\nFLAT_SHIFT_DURATION=0.1\nFLAT_SHIFT_GAS_THRESHOLD=0.3\nFLAT_SHIFT_RPM_THRESHOLD=4000\nLIMITER=1\nLIMITER_DELAY=0.1\nANTILAG=1\n");
        let d = Drive { gas: 1.0, rpm: 6000.0, gear: 2, ..Default::default() };
        assert_eq!(run(&mut b, d, 1.0).0, 0);
        let n = run(&mut b, Drive { gear: 3, ..d }, 1.0).0;
        assert!((5..14).contains(&n), "{n}");
        assert_eq!(run(&mut b, Drive { gear: 2, ..d }, 1.0).0, 0);
        let n = run(&mut b, Drive { gear: 2, limiter: true, ..d }, 1.0).0;
        assert!(n > 45, "{n}");
        run(&mut b, d, 1.0);
        // anti-lag crackles off the throttle, with boost
        let n = run(&mut b, Drive { gas: 0.0, boost: 1.0, ..d }, 2.0).0;
        assert!((30..119).contains(&n), "{n}");
        assert_eq!(run(&mut b, Drive { gas: 0.0, ..d }, 1.0).0 / 10, 0);
        // blue ones
        let mut b = car("[PARTICLES_FX_EXHAUST_FLAMES]\nCOLOR_MULT =0.1,0.15,1,15\n");
        b.full();
        b.step(&Drive::default(), 1.0 / 60.0);
        let t = b.sprites(Mat4::IDENTITY)[0].1.tint;
        assert!((t[2] / t[0] - 10.0).abs() < 0.01 && (t[2] - 0.2 * 4.0 * 60.0 * LIGHT).abs() < 0.01, "{t:?}");
        assert_eq!(run(&mut car(""), Drive { gear: 3, limiter: true, ..d }, 1.0).0, 0);
    }
}
