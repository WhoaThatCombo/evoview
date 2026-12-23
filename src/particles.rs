//! CPU side of the car's particle effects: exhaust backfires, tyre smoke
//! and dust, simulated from the game's own emitter definitions
//! (`content/particles/**.particleemitter`, fxdata::EmitterDef).
//!
//! What is read and how it is used (ParticleEmitterData, Renderer.proto):
//! * emission: lifetime / speed / scale / roll-speed ranges (random per
//!   particle), `area_rotation` (the emission axis is local +Y rotated by
//!   it, then by the car's emitter transform), `axis_spread` (cone, rad),
//!   `area_size`, `burst_duration`, `gravity`.
//! * quality "high": `spawn_rate` (particles / s) and `capacity`.
//! * evolution over lifetime: alpha (curve), scale (end range; absolute when
//!   `over_absolute_value`), tint (curve4).
//! * evolution over strength: particles-per-second and alpha multipliers.
//!
//! Interpretation that the data does not spell out (documented guesses):
//! a curve-less "over lifetime" param lerps 1 -> random(end_range) over the
//! life; a tint curve whose G/B are zero is the material's
//! "Tint_TintRedChannelIsLifetime" channel (flipbook position), not a colour.

use crate::fxdata::{CarFx, EmitterDef, ET_BACKFIRE1, ET_CAR_DIRT, ET_CAR_GRASS, ET_CAR_SMOKE, ET_CAR_VAPOR,
                    ET_DEBRIS, ET_TYRE_DIRT, ET_TYRE_GRASS, ET_TYRE_SMOKE, ET_TYRE_SPLASH, ET_TYRE_VAPOR};

/// What one car is doing, for its effects. World-space particles: the car's
/// matrix places them, then they stay where they were laid down.
#[derive(Clone, Copy, Debug)]
pub struct CarIn {
    /// car mesh -> world
    pub xf: glam::Mat4,
    /// world velocity, m/s (debris inherits some of it)
    pub vel: glam::Vec3,
    /// tyre smoke 0..1 (the slide)
    pub smoke: f32,
    /// per wheel: car-space position, on grass 0..1, on dirt / gravel 0..1
    /// (a tyre emitter takes the nearest; all-zero positions = every wheel)
    pub wheels: [([f32; 3], f32, f32); 4],
    /// wet road 0..1 (tyre and body spray)
    pub wet: f32,
    /// body scraping the ground 0..1, and where (car space)
    pub scrape: f32,
    pub scrape_at: [f32; 3],
    pub throttle: f32,
    pub rpm: f32,
    /// how far from the camera, and is it not the car in focus (the game lets
    /// fewer particles go then, `GameEmit::share`)
    pub dist: f32,
    pub other: bool,
}

/// A jet's flame as it stands this frame, in the world (carfx.rs `jets`).
#[derive(Clone, Copy, Debug, Default)]
pub struct Jet {
    pub pos: glam::Vec3,
    /// how the gas streams away from the car, m/s
    pub vel: glam::Vec3,
    /// CSP's particle size and how much was emitted (0..~1.1)
    pub size: f32,
    pub amount: f32,
    /// linear light, x how bright
    pub color: glam::Vec3,
}

/// The emitter defs of a car's graphics script: its jets' flame and a puff
/// per smoke emitter. The flame is not simulated: `Jet::puffs`.
pub const JET_DEF: &str = "csp/jet";
const SMOKE_DEF: &str = "csp/smoke";

pub fn script_emitters(fx: &mut CarFx, smokes: &[crate::carfx::SmokeDef]) {
    use crate::fxdata::{Curve, CurveParam, ParticleMat};
    let mat = ParticleMat { cols: 1.0, rows: 1.0, basecolor: [1.0; 4], ..Default::default() };
    fx.emitter_defs.push(EmitterDef {
        path: JET_DEF.into(),
        material: ParticleMat { additive: true, jet: true, emissive: 1.0 / crate::fxgpu::FLAME_GAIN, depth_fade: 0.1, ..mat.clone() },
        ..Default::default()
    });
    // EVOVIEW_SCRIPT_SMOKE=k: that much thicker (the T-180s ask for a sixth of
    // CSP's own default: a haze one hardly sees)
    let thick = crate::envc::var("EVOVIEW_SCRIPT_SMOKE").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(1.0).max(0.0);
    for (i, s) in smokes.iter().enumerate() {
        let life = s.life.clamp(0.1, 30.0);
        let size = s.size.clamp(0.01, 10.0);
        let c = s.color.map(|x| x.clamp(0.0, 1.0));
        fx.emitter_defs.push(EmitterDef {
            path: format!("{SMOKE_DEF}{i}"),
            lifetime: [life * 0.7, life],
            scale: [size, size * 1.3],
            roll_speed: [-20.0, 20.0],
            axis_spread: 0.08 * s.spread.clamp(0.0, 10.0),
            alpha: [(s.alpha * s.thickness * thick).clamp(0.001, 1.0); 2],
            // ⚠ CSP's numbers have no unit: a growK of 1 as 10 cm more a second
            scale_life: CurveParam { enable: true, end_range: [size + 0.1 * s.grow.clamp(0.0, 20.0) * life; 2], absolute: true, ..Default::default() },
            alpha_life: CurveParam { enable: true, curve: vec![Curve(vec![(0.0, if s.fade_in { 0.0 } else { 1.0 }), (0.04, 1.0), (1.0, 0.0)])], ..Default::default() },
            tint: c.map(|x| x.max(0.001)),
            capacity: 300,
            drag: 3.0,
            rise: s.rise.clamp(-5.0, 5.0),
            material: mat.clone(),
            ..Default::default()
        });
    }
}

impl Jet {
    /// Its radius at the nozzle, its length (m) and how many puffs draw it.
    fn shape(&self) -> Option<(f32, f32, usize)> {
        let (a, speed) = (self.amount.min(3.0), self.vel.length());
        if a < 0.01 || self.size < 0.01 || speed < 0.01 {
            return None;
        }
        let r0 = 0.055 * self.size * (0.6 + 0.4 * a.min(1.0));
        let len = speed * (0.05 + 0.08 * a) + 0.32 * self.size * a;
        Some((r0, len, (len / (0.3 * r0)).clamp(10.0, 44.0) as usize))
    }

    /// Puffs a second down the flame.
    fn flow_rate(&self) -> f32 {
        self.shape().map_or(0.0, |(_, len, n)| (6.0 + self.vel.length() * 0.4) / len * n as f32)
    }

    /// The flame as a row of puffs along its axis, from the nozzle to the
    /// tip, streaming (`flow`, puffs gone by): it is as long and as steady at 300 km/h
    /// and 40 frames a second as at a stand, which particles let go one a
    /// frame are not.
    /// ⚠ Its length, width and brightness from CSP's numbers are guesses:
    /// the particles' life and what a size means are not documented.
    pub fn puffs(&self, flow: f32, out: &mut Vec<Instance>) {
        let Some((r0, len, n)) = self.shape() else { return };
        let (a, dir) = (self.amount.min(3.0), self.vel.normalize());
        let side = dir.cross(glam::Vec3::Y).normalize_or(glam::Vec3::X);
        let up = side.cross(dir);
        // (one enters and one leaves unseen)
        let (k0, phase) = (flow.floor(), flow.fract());
        for i in 0..n {
            let t = (i as f32 + phase) / n as f32;
            // the same puff all the way down
            let id = (i as f32 - k0).rem_euclid(4096.0);
            let wob = |s: f32| ((id * s).sin() * 43758.547).fract();
            let wide = r0 * (1.0 - 0.8 * t) * (0.8 + 0.2 * (t * 12.0).min(1.0));
            let shake = 0.35 * t * wide;
            let p = self.pos + dir * (t * len) + side * (wob(12.9898) * shake) + up * (wob(78.233) * shake);
            // the standing shock diamonds of a full afterburner
            let diamonds = 1.0 + 0.45 * smoothstep(0.55, 1.0, a) * (1.0 - t) * (std::f32::consts::TAU * t * len / (3.2 * r0)).cos();
            // (puffs overlap: the light per metre stays whatever their number)
            let k = (t * 10.0).min(1.0) * (1.0 - t).powf(1.4) * diamonds * (len / n as f32) / wide.max(1e-3);
            let c = self.color * (k * JET_LIGHT);
            // the tail burns cooler
            let c = c * glam::Vec3::new(1.0, 1.0 - 0.25 * t, 1.0 - 0.45 * t);
            out.push(Instance {
                pos_size: [p.x, p.y, p.z, wide * 1.6],
                misc: [id * 2.399, t, 1.0, 0.0],
                tint: [c.x, c.y, c.z, 1.0],
                vel: [0.0; 4],
            });
        }
    }
}

/// The light a car's jets throw on the road, as track.wgsl `beam_light` takes
/// it: place + 1, colour + 1 (not a headlight). ⚠ By eye.
pub fn jets_light(jets: &[Jet]) -> Option<[[f32; 4]; 2]> {
    let (mut p, mut c, mut n) = (glam::Vec3::ZERO, glam::Vec3::ZERO, 0.0f32);
    for (j, s) in jets.iter().filter_map(|j| Some((j, j.shape()?))) {
        p += j.pos + j.vel.normalize() * (s.1 * 0.3);
        c += j.color;
        n += 1.0;
    }
    if n == 0.0 {
        return None;
    }
    let (p, c) = (p / n, c * JET_ROAD);
    Some([[p.x, p.y, p.z, 1.0], [c.x, c.y, c.z, 1.0]])
}

const JET_ROAD: f32 = 1.5;

/// As `jets_light` for exhaust sprites.
pub fn sprites_light(s: &[(usize, Instance)]) -> Option<[[f32; 4]; 2]> {
    let n = s.len() as f32;
    let (mut p, mut c) = (glam::Vec3::ZERO, glam::Vec3::ZERO);
    for (_, i) in s {
        p += glam::Vec3::from_slice(&i.pos_size[..3]) / n.max(1.0);
        // (its light goes with its area; a jet's nozzle is ~0.2 m)
        c += glam::Vec3::from_slice(&i.tint[..3]) * (i.pos_size[3] / 0.2).powi(2) * 0.02;
    }
    (n > 0.0).then_some([[p.x, p.y, p.z, 1.0], [c.x, c.y, c.z, 1.0]])
}

/// ⚠ A flame's light per unit of amount, in the lamps' units (lights.rs: a lit
/// brake lamp ~30), by eye.
const JET_LIGHT: f32 = 16.0;

impl CarIn {
    pub fn at(xf: glam::Mat4, smoke: f32) -> CarIn {
        CarIn { xf, vel: glam::Vec3::ZERO, smoke, wheels: [([0.0; 3], 0.0, 0.0); 4], wet: 0.0,
                scrape: 0.0, scrape_at: [0.0; 3], throttle: 0.0, rpm: 0.0, dist: 0.0, other: false }
    }
}
use crate::fxstate::FxState;

#[derive(Clone, Copy, Debug)]
pub struct Particle {
    pub pos: [f32; 3],
    pub vel: [f32; 3],
    pub age: f32,
    pub life: f32,
    pub size0: f32,
    pub size_end: f32,
    pub alpha_end: f32,
    pub roll: f32,
    pub roll_speed: f32,
    pub strength: f32,
    pub def: usize,
    /// heavy particles (sparks, stones, debris: gravity down) bounce off
    /// this height - about the ground where they were thrown
    pub floor: f32,
    /// water mist (the tyre spray falls at 8 m/s^2): it settles on that
    /// floor and hangs there for its life instead of bouncing - bouncing
    /// cost it 30% of its life each time, so the trail died a car length
    /// behind the wheel
    pub settle: bool,
    /// the velocity it took from the car (a streak shows the rest)
    pub carried: [f32; 3],
}

/// One live instance as the GPU wants it: pos + size, roll / life / alpha,
/// tint.
#[derive(Clone, Copy, Debug, bytemuck::Pod, bytemuck::Zeroable)]
#[repr(C)]
pub struct Instance {
    pub pos_size: [f32; 4],
    pub misc: [f32; 4],
    pub tint: [f32; 4],
    /// xyz world velocity, w streak length in seconds of travel (0 = a
    /// round billboard): sparks are drawn as streaks along their motion,
    /// as the game draws them - a 2 cm dot is one pixel at 15 m
    pub vel: [f32; 4],
}

pub struct Sim {
    pub parts: Vec<Particle>,
    /// fractional spawn carry per (slot, def)
    carry: Vec<f32>,
    rng: u64,
    /// backfire currently playing: (car, slot index, emitter type, age)
    bursts: Vec<(usize, usize, u32, f32)>,
    last_backfire_age: f32,
    /// per car: last throttle (backfire on a lift)
    prev_throttle: Vec<f32>,
    /// the cars emitting. Empty = one car at the origin driven by FxState
    /// (showroom / driven car).
    pub cars: Vec<CarIn>,
    /// the player's jets this frame, and the smoke its script lets go: (def,
    /// place, velocity in the world, how much)
    pub jets: Vec<Jet>,
    /// an AC1 car's exhaust flames this frame (ac1/flames.rs): (def, sprite)
    pub sprites: Vec<(usize, Instance)>,
    pub script_smoke: Vec<(usize, glam::Vec3, glam::Vec3, f32)>,
    script_carry: f32,
    /// per jet: how many puffs have gone down it
    jet_flow: Vec<f32>,
    /// live particles per emitter def, kept by step / spawn_at (counting
    /// them per spawn was O(particles) each - with a field of AI cars
    /// smoking, thousands of spawns a frame)
    counts: Vec<usize>,
    /// EVOVIEW_SMOKE_RATE, read once a step
    more: f32,
}

impl Default for Sim {
    fn default() -> Self {
        Self { parts: Vec::new(), carry: Vec::new(), rng: 0x9E3779B97F4A7C15, bursts: Vec::new(),
               last_backfire_age: -1.0, prev_throttle: Vec::new(), cars: Vec::new(),
               jets: Vec::new(), sprites: Vec::new(), script_smoke: Vec::new(), script_carry: 0.0, jet_flow: Vec::new(),
               counts: Vec::new(), more: 1.0 }
    }
}

fn rot_xyz(v: [f32; 3], deg: [f32; 3]) -> [f32; 3] {
    let (ax, ay, az) = (deg[0].to_radians(), deg[1].to_radians(), deg[2].to_radians());
    let v = [v[0], v[1] * ax.cos() - v[2] * ax.sin(), v[1] * ax.sin() + v[2] * ax.cos()];
    let v = [v[0] * ay.cos() + v[2] * ay.sin(), v[1], -v[0] * ay.sin() + v[2] * ay.cos()];
    [v[0] * az.cos() - v[1] * az.sin(), v[0] * az.sin() + v[1] * az.cos(), v[2]]
}

impl Sim {
    fn rand(&mut self) -> f32 {
        // xorshift64*
        self.rng ^= self.rng >> 12;
        self.rng ^= self.rng << 25;
        self.rng ^= self.rng >> 27;
        ((self.rng.wrapping_mul(0x2545F4914F6CDD1D) >> 40) as f32) / (1u64 << 24) as f32
    }
    fn range(&mut self, r: [f32; 2]) -> f32 {
        let t = self.rand();
        r[0] + (r[1] - r[0]) * t
    }

    /// Which backfire emitter type this car fires: the visual probabilities
    /// (`visual_backfire_type_N_probability`) pick one.
    fn pick_backfire(&mut self, fx: &CarFx) -> u32 {
        let p = fx.backfire.as_ref().map(|b| b.visual_prob).unwrap_or([1.0, 0.0, 0.0, 0.0, 0.0]);
        let total: f32 = p.iter().sum();
        if total <= 0.0 {
            return ET_BACKFIRE1;
        }
        let mut x = self.rand() * total;
        for (i, w) in p.iter().enumerate() {
            if x < *w {
                return ET_BACKFIRE1 + i as u32;
            }
            x -= w;
        }
        ET_BACKFIRE1
    }

    fn spawn(&mut self, fx: &CarFx, slot: usize, di: usize, strength: f32, xf: glam::Mat4) {
        self.spawn_at(fx, slot, di, strength, xf, None, glam::Vec3::ZERO);
    }

    /// `at`: car-space emission point instead of the slot's; `inherit`: world
    /// velocity added to the particle's own.
    fn spawn_at(&mut self, fx: &CarFx, slot: usize, di: usize, strength: f32, xf: glam::Mat4,
                at: Option<[f32; 3]>, inherit: glam::Vec3) {
        let def: &EmitterDef = &fx.emitter_defs[di];
        let s = &fx.emitters[slot];
        let cap = if def.capacity > 0 { def.capacity as usize } else { 200 };
        let more = self.more.max(1.0);
        // debris (sparks: 10 000 / s) at its own capacity per car - at x4 a
        // pack scraping together would fill the whole particle buffer
        let per_car = if def.path.to_lowercase().contains("debris") || def.path.to_lowercase().contains("spark") { 1 } else { 4 };
        if self.counts.len() <= di {
            self.counts.resize(di + 1, 0);
        }
        if self.counts[di] as f32 >= (cap * per_car * self.cars.len().max(1)) as f32 * more {
            return;
        }
        self.counts[di] += 1;
        let def = def.clone();
        // emission axis: local +Y, by area_rotation, then the slot's transform
        let spread = def.axis_spread;
        let (a, b) = (self.rand() * std::f32::consts::TAU, self.rand().sqrt() * spread);
        let local = [b.sin() * a.cos(), b.cos(), b.sin() * a.sin()];
        let dir = rot_xyz(rot_xyz(local, def.area_rotation), s.rot);
        let speed = self.range(def.speed);
        let off = [ (self.rand() - 0.5) * def.area_size, 0.0, (self.rand() - 0.5) * def.area_size ];
        let off = rot_xyz(rot_xyz(off, def.area_rotation), s.rot);
        let mut life = self.range(def.lifetime).max(0.005);
        if let Some(c) = fx.emitter_defs[di].pps_strength.first() {
            let _ = c;
        }
        let size0 = self.range(def.scale).max(0.005);
        let end = if def.scale_life.enable { self.range(def.scale_life.end_range) } else { 1.0 };
        let size_end = if def.scale_life.absolute { end } else { size0 * end };
        let alpha_end = if def.alpha_life.enable { self.range(def.alpha_life.end_range) } else { 1.0 };
        let roll_speed = self.range(def.roll_speed).to_radians();
        life = life.max(0.01);
        let roll = self.rand() * std::f32::consts::TAU;
        let sp = at.unwrap_or(s.pos);
        let pos = xf.transform_point3(glam::Vec3::new(sp[0] + off[0], sp[1] + off[1], sp[2] + off[2]));
        let vel = xf.transform_vector3(glam::Vec3::new(dir[0], dir[1], dir[2]) * speed) + inherit;
        // heavy ones land about where the tyre / body meets the ground
        let floor = if def.gravity[1] < -1.0 { pos.y - 0.06 } else { f32::MIN };
        let settle = def.material.water > 0.0;
        // the game's: sizes in metres, x the strength's curves; nothing
        // stops it at the road (it fades there)
        let (mut size0, mut size_end, mut floor, mut vel) = (size0, size_end, floor, vel);
        if def.by_the_game() {
            let k = |c: &[crate::fxdata::Curve]| c.first().filter(|c| !c.is_empty()).map_or(1.0, |c| c.eval(strength));
            size_end = if def.scale_life.enable { end * k(&def.game.scale) } else { size0 * k(&def.game.scale) };
            size0 *= k(&def.game.scale);
            life = (life * k(&def.game.life) * if def.game.quality[0] > 0.0 { def.game.quality[0] } else { 1.0 }).max(0.01);
            vel = inherit + (vel - inherit) * k(&def.game.speed);
            floor = f32::MIN;
        }
        self.parts.push(Particle {
            pos: pos.into(),
            vel: vel.into(),
            age: 0.0, life, size0, size_end, alpha_end, roll, roll_speed, strength, def: di, floor, settle,
            carried: inherit.into(),
        });
    }

    /// Advance by `dt`: spawn what the state asks for, move and age the rest.
    pub fn step(&mut self, fx: &CarFx, st: &FxState, dt: f32) {
        let ns = fx.emitters.len();
        let nd = fx.emitter_defs.len().max(1);
        let showroom = self.cars.is_empty();
        self.more = crate::envc::var("EVOVIEW_SMOKE_RATE").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(1.0);
        self.counts.clear();
        self.counts.resize(nd, 0);
        for p in &self.parts {
            if let Some(c) = self.counts.get_mut(p.def) {
                *c += 1;
            }
        }
        let cars: Vec<CarIn> = if showroom {
            let mut c = CarIn::at(glam::Mat4::IDENTITY, st.smoke);
            for w in c.wheels.iter_mut() {
                w.2 = st.dust;
            }
            c.throttle = st.throttle;
            c.rpm = st.rpm;
            vec![c]
        } else {
            self.cars.clone()
        };
        let nc = cars.len();
        if self.carry.len() != ns * nd * nc {
            self.carry = vec![0.0; ns * nd * nc];
        }
        if self.prev_throttle.len() != nc {
            self.prev_throttle = cars.iter().map(|c| c.throttle).collect();
        }
        // ---- backfire triggers ----
        let manual = st.backfire_age >= 0.0
            && (self.last_backfire_age < 0.0 || st.backfire_age < self.last_backfire_age);
        self.last_backfire_age = st.backfire_age;
        for ci in 0..nc {
            // auto: lifting off the throttle above low_rpms (the game also
            // randomises with delay / variation; one burst per lift here)
            let (thr, rpm) = (cars[ci].throttle, cars[ci].rpm);
            let lift = self.prev_throttle[ci] > 0.5 && thr < 0.1
                && fx.backfire.as_ref().map_or(false, |b| rpm >= b.low_rpms && rpm >= b.min_rpms);
            self.prev_throttle[ci] = thr;
            if lift || (manual && ci == 0) {
                let t = match st.backfire_type {
                    Some(k) => ET_BACKFIRE1 + k.clamp(1, 5) - 1,
                    None => self.pick_backfire(fx),
                };
                for (i, s) in fx.emitters.iter().enumerate() {
                    if (2..=4).contains(&s.kind) {
                        self.bursts.push((ci, i, t, 0.0));
                    }
                }
            }
        }
        let bursts = std::mem::take(&mut self.bursts);
        let mut keep = Vec::new();
        for (ci, slot, ty, age) in bursts {
            let Some(car) = cars.get(ci) else { continue };
            let s = &fx.emitters[slot];
            let Some(&(_, di)) = s.defs.iter().find(|(t, _)| *t == ty).or(s.defs.first()) else { continue };
            let def = &fx.emitter_defs[di];
            let dur = if def.burst > 0.0 { def.burst } else { 0.2 };
            if age < dur {
                let rate = if def.spawn_rate > 0.0 { def.spawn_rate } else { 200.0 };
                let k = (ci * ns + slot) * nd + di;
                self.carry[k] += rate * dt;
                while self.carry[k] >= 1.0 {
                    self.carry[k] -= 1.0;
                    self.spawn_at(fx, slot, di, 1.0, car.xf, None, car.vel * 0.8);
                }
                keep.push((ci, slot, ty, age + dt));
            }
        }
        self.bursts = keep;
        // ---- tyres and body ----
        for (ci, car) in cars.iter().enumerate() {
        let speed = car.vel.length();
        // grass / dirt: the slide throws it; rolling over it only a little.
        // ⚠ The tyre packs' stones fly at 10-20 m/s straight up (the slots
        // have no rotation): at full strength a wheel on the grass verge was
        // a fountain to the treetops.
        let kick = smoothstep(1.5, 14.0, speed) * 0.8 * car.smoke;
        let (mut grass_avg, mut dirt_avg) = (0.0f32, 0.0f32);
        for w in &car.wheels {
            grass_avg += w.1 * 0.25;
            dirt_avg += w.2 * 0.25;
        }
        let known = car.wheels.iter().any(|w| w.0 != [0.0; 3]);
        for (slot, s) in fx.emitters.iter().enumerate() {
            if s.kind != 1 && s.kind != 0 {
                continue;
            }
            let rear = s.pos[2] < 0.0;
            // the wheel this tyre emitter rides on
            let (wg, wd, wpos) = if s.kind == 1 && known {
                let mut best = (f32::MAX, 0.0, 0.0, s.pos);
                for w in &car.wheels {
                    let d = (w.0[0] - s.pos[0]).powi(2) + (w.0[2] - s.pos[2]).powi(2);
                    if d < best.0 {
                        best = (d, w.1, w.2, w.0);
                    }
                }
                (best.1, best.2, best.3)
            } else {
                (grass_avg, dirt_avg, s.pos)
            };
            // standing water under this tyre (the track shader's puddles)
            let puddle = if s.kind == 1 && car.wet > 0.0 {
                let p = car.xf.transform_point3(glam::Vec3::from(wpos));
                crate::rain::puddle(p.x, p.z) * car.wet
            } else {
                0.0
            };
            for &(ty, di) in &s.defs {
                let def_path = &fx.emitter_defs[di].path;
                let strength = match (s.kind, ty) {
                    (1, ET_TYRE_SMOKE) if rear => car.smoke,
                    (1, ET_TYRE_GRASS) => wg * kick,
                    (1, ET_TYRE_DIRT) => wd * kick,
                    (1, ET_TYRE_VAPOR) => car.wet * smoothstep(3.0, 20.0, speed),
                    (1, ET_TYRE_SPLASH) => puddle * smoothstep(1.5, 12.0, speed),
                    // the body's dust trail: the car actually off on it (about
                    // half its wheels), not one tyre brushing the verge
                    (0, ET_CAR_GRASS) => smoothstep(0.4, 0.9, grass_avg) * smoothstep(6.0, 25.0, speed),
                    (0, ET_CAR_DIRT) => smoothstep(0.4, 0.9, dirt_avg) * smoothstep(6.0, 25.0, speed),
                    (0, ET_CAR_VAPOR) => car.wet * smoothstep(8.0, 30.0, speed),
                    // scraping: the pack's sparks only (glass, carbon and the
                    // impact puff are crash debris)
                    // ⚠ The game ships sparks only in the body's Debris set
                    // (with glass, carbon, impact smoke): crash debris. Scrape
                    // sparks are evoview's own idea - off unless
                    // EVOVIEW_SCRAPE_SPARKS=1 (they looked out of place).
                    (0, ET_DEBRIS) if def_path.to_lowercase().contains("spark")
                        && crate::envc::var_os("EVOVIEW_SCRAPE_SPARKS").is_some() => car.scrape,
                    (0, ET_CAR_SMOKE) => 0.0,
                    _ => 0.0,
                };
                // EVOVIEW_FX_OFF=40,60,...: emitter types switched off (finding
                // which effect is which)
                // EVOVIEW_FX_OFF_PATH=detail,splash: emitters off by path
                if strength <= 0.0 {
                    continue;
                }
                let off_path = crate::envc::var("EVOVIEW_FX_OFF_PATH").map_or(false, |v| {
                    v.split(',').any(|w| !w.is_empty() && def_path.to_lowercase().contains(&w.to_lowercase()))
                });
                if strength <= 0.0 || fx_off(ty) || off_path {
                    continue;
                }
                let def = &fx.emitter_defs[di];
                let game = def.by_the_game();
                // the game's strength of the spray (client exe 20260907
                // FUN_140d933c0 from the car presenter): the tyre's own speed
                // over the road, none at 30 km/h, all at 160, x how wet the
                // tyre is; the body's is the wetter rear tyre's
                // ⚠ the car's speed here, not the tyre's: no more of it in a
                // wheelspin
                let strength = if game && matches!(ty, ET_TYRE_VAPOR | ET_CAR_VAPOR) {
                    ((speed * 3.6 - 30.0) / 130.0).clamp(0.0, 1.0) * car.wet
                } else { strength };
                if strength <= 0.0 {
                    continue;
                }
                // EVOVIEW_SMOKE_RATE: more (or less) smoke than the emitter's own
                let mut rate = if def.spawn_rate > 0.0 { def.spawn_rate } else { 60.0 } * self.more;
                if let Some(c) = def.pps_strength.first().filter(|c| !c.is_empty()) {
                    rate *= c.eval(strength).max(0.0);
                    // the pack's 10 000 sparks / s is a crash's shower; a
                    // splitter on a kerb throws a spray (a fraction, after the
                    // strength curve, which is ~flat above 0.035; 0.1)
                    if ty == ET_DEBRIS {
                        rate *= 0.1;
                    }
                } else {
                    rate *= strength;
                }
                if game {
                    // no more than live at once in its own buffer
                    let life = (def.lifetime[0] + def.lifetime[1]) * 0.5 * def.game.life.first().map_or(1.0, |c| c.eval(strength));
                    rate = rate.min(def.capacity as f32 / life.max(0.05)) * def.game.share(car.dist, !car.other);
                }
                let k = (ci * ns + slot) * nd + di;
                self.carry[k] += rate * dt;
                let (at, inherit) = if ty == ET_DEBRIS {
                    (Some(car.scrape_at), car.vel * 0.85)
                } else if game {
                    (None, car.vel * def.game.inherit)
                } else if s.kind == 0 {
                    (None, car.vel * 0.3)
                } else {
                    (None, glam::Vec3::ZERO)
                };
                while self.carry[k] >= 1.0 {
                    self.carry[k] -= 1.0;
                    self.spawn_at(fx, slot, di, strength, car.xf, at, inherit);
                }
            }
        }
        }
        self.jet_flow.resize(self.jets.len(), 0.0);
        for (f, j) in self.jet_flow.iter_mut().zip(&self.jets) {
            *f = (*f + j.flow_rate() * dt) % 4096.0;
        }
        self.emit_script(fx, dt);
        // ---- integrate ----
        for p in &mut self.parts {
            let g = fx.emitter_defs[p.def].gravity;
            let (drag, rise) = (fx.emitter_defs[p.def].drag, fx.emitter_defs[p.def].rise);
            if drag > 0.0 {
                let k = (drag * dt).min(1.0);
                for (v, to) in p.vel.iter_mut().zip([0.0, rise, 0.0]) {
                    *v += (to - *v) * k;
                }
            }
            p.vel[0] += g[0] * dt;
            p.vel[1] += g[1] * dt;
            p.vel[2] += g[2] * dt;
            p.pos[0] += p.vel[0] * dt;
            p.pos[1] += p.vel[1] * dt;
            p.pos[2] += p.vel[2] * dt;
            if p.pos[1] < p.floor && p.vel[1] < 0.0 && p.settle {
                p.pos[1] = p.floor;
                p.vel[1] = 0.0;
            } else if p.pos[1] < p.floor && p.vel[1] < 0.0 {
                // a bounce, losing most of it to the road
                p.pos[1] = p.floor;
                p.vel[1] = -p.vel[1] * 0.3;
                p.vel[0] *= 0.6;
                p.vel[2] *= 0.6;
                p.age += (p.life - p.age) * 0.3;
            }
            p.roll += p.roll_speed * dt;
            p.age += dt;
        }
        self.parts.retain(|p| p.age < p.life);
    }

    /// The smoke a car's graphics script emitted this frame (carfx.rs).
    /// ⚠ CSP's `amount` as the share of a puff each 60th of a second.
    fn emit_script(&mut self, fx: &CarFx, dt: f32) {
        let Some(first) = fx.emitter_defs.iter().position(|d| d.path.starts_with(SMOKE_DEF)) else { return };
        for (def, at, vel, amount) in std::mem::take(&mut self.script_smoke) {
            let di = first + def;
            let Some(d) = fx.emitter_defs.get(di).cloned() else { continue };
            self.script_carry += amount.clamp(0.0, 4.0) * 60.0 * dt;
            while self.script_carry >= 1.0 {
                self.script_carry -= 1.0;
                if self.counts.get(di).map_or(true, |c| *c >= d.capacity as usize) {
                    continue;
                }
                self.counts[di] += 1;
                let sp = vel.length() * d.axis_spread;
                let off = glam::Vec3::new(self.rand() - 0.5, self.rand() - 0.5, self.rand() - 0.5) * sp;
                let pos = at + vel * (self.rand() * dt);
                let (life, size0) = (self.range(d.lifetime), self.range(d.scale));
                let (size_end, roll, roll_speed) = (self.range(d.scale_life.end_range), self.rand() * std::f32::consts::TAU, self.range(d.roll_speed).to_radians());
                self.parts.push(Particle {
                    pos: pos.into(), vel: (vel + off).into(), age: 0.0, life, size0, size_end, alpha_end: 0.0, roll, roll_speed,
                    strength: 1.0, def: di, floor: f32::MIN, settle: false, carried: [0.0; 3],
                });
            }
        }
    }

    /// The live particles of every emitter def, farthest first from `eye`:
    /// (distance squared, index), a list per def. Kept lists are reused.
    pub fn order(&self, fx: &CarFx, eye: [f32; 3], lists: &mut Vec<Vec<(f32, u32)>>) {
        lists.iter_mut().for_each(Vec::clear);
        lists.resize(fx.emitter_defs.len(), Vec::new());
        for (i, p) in self.parts.iter().enumerate() {
            let d = [p.pos[0] - eye[0], p.pos[1] - eye[1], p.pos[2] - eye[2]];
            if let Some(l) = lists.get_mut(p.def) {
                l.push((d[0] * d[0] + d[1] * d[1] + d[2] * d[2], i as u32));
            }
        }
        for l in lists {
            l.sort_unstable_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        }
    }

    /// Emitter def `di`'s particles to draw, back to front (`order`'s list).
    pub fn instances(&self, fx: &CarFx, di: usize, order: &[(f32, u32)]) -> Vec<Instance> {
        let def = &fx.emitter_defs[di];
        if def.material.jet && def.path != JET_DEF {
            return self.sprites.iter().filter(|s| s.0 == di).map(|s| s.1).collect();
        }
        if def.material.jet {
            let mut v = Vec::new();
            for (j, f) in self.jets.iter().zip(&self.jet_flow) {
                j.puffs(*f, &mut v);
            }
            return v;
        }
        // streak: ~60 ms of the spark's own flight (a camera's smear)
        let streak = if def.path.to_lowercase().contains("spark") { 0.06 } else { 0.0 };
        let sized = !def.scale_life.curve.iter().all(|c| c.is_empty());
        let game = def.by_the_game();
        order.iter().map(|&(d2, i)| {
            let p = &self.parts[i as usize];
            let t = (p.age / p.life).clamp(0.0, 1.0);
            let size = match def.scale_life.at(t, 0.0, 0) {
                // from the first size to the last along the curve - over the
                // life, or in seconds (over_absolute_value). ⚠ No curve: a
                // straight line
                _ if game => {
                    let x = if def.scale_life.absolute { p.age } else { t };
                    let k = if sized { def.scale_life.curve[0].eval(x) } else { x.min(1.0) };
                    // (its roll at birth is as random a number as any)
                    (p.size0 + (p.size_end - p.size0) * k).max(0.0) * def.game.near_size(d2.sqrt(), (p.roll_speed * 7.0 + p.life * 91.0).rem_euclid(1.0))
                }
                Some(_) if sized => {
                    p.size0 * def.scale_life.curve[0].eval(t).max(0.0)
                }
                Some(_) => p.size0 + (p.size_end - p.size0) * t,
                None => p.size0,
            };
            let mut alpha = if def.alpha[1] > 0.0 { (def.alpha[0] + def.alpha[1]) * 0.5 } else { 1.0 };
            match def.alpha_life.curve.first().filter(|c| !c.is_empty()) {
                Some(c) if def.alpha_life.enable => alpha *= c.eval(t),
                _ if def.alpha_life.enable => alpha *= 1.0 + (p.alpha_end - 1.0) * t,
                _ => {}
            }
            if let Some(c) = def.alpha_strength.first().filter(|c| !c.is_empty()) {
                alpha *= c.eval(p.strength).clamp(0.0, 1.0);
            }
            let mut tint = [def.tint[0], def.tint[1], def.tint[2], 1.0];
            // a red-only tint is the lifetime channel too (smoke emitters
            // set tint (1, 0, 0) with Tint_TintRedChannelIsLifetime off)
            if def.material.tint_is_life || (def.tint[1] == 0.0 && def.tint[2] == 0.0) {
                tint = [1.0, 1.0, 1.0, 1.0];
            } else if def.tint_life.enable && def.tint_life.curve.len() >= 3 {
                let tc = &def.tint_life.curve;
                let colour = !(tc[1].0.iter().all(|q| q.1 == 0.0) && tc[2].0.iter().all(|q| q.1 == 0.0));
                if colour {
                    // the curves ARE the colour when the base tint is black
                    // (sparks: base (0, 0, 0.013), curves white-hot -> orange
                    // -> out; multiplied they came out a faint purple)
                    let base_dark = tint[0] + tint[1] + tint[2] < 0.1;
                    let k = if base_dark { [1.0; 3] } else { [tint[0], tint[1], tint[2]] };
                    tint = [k[0] * tc[0].eval(t), k[1] * tc[1].eval(t), k[2] * tc[2].eval(t), 1.0];
                }
            }
            Instance {
                pos_size: [p.pos[0], p.pos[1], p.pos[2], size * 0.5],
                misc: [p.roll, t, alpha.clamp(0.0, 1.0), 0.0],
                tint,
                vel: [p.vel[0] - p.carried[0], p.vel[1] - p.carried[1], p.vel[2] - p.carried[2], streak],
            }
        }).collect()
    }

    /// Run from rest to `t` seconds with a fixed step (headless shots).
    pub fn warm(&mut self, fx: &CarFx, st: &FxState, t: f32) {
        let dt = 1.0 / 120.0;
        let mut s = *st;
        let steps = (t / dt).ceil() as i32;
        let start_bf = st.backfire_age;
        for i in 0..steps {
            let now = i as f32 * dt;
            s.time = st.time - t + now;
            // a backfire `start_bf` seconds before the shot
            s.backfire_age = if start_bf >= 0.0 && now >= t - start_bf { now - (t - start_bf) } else { -1.0 };
            self.step(fx, &s, dt);
        }
    }
}

fn smoothstep(a: f32, b: f32, x: f32) -> f32 {
    let t = ((x - a) / (b - a)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn fx_off(ty: u32) -> bool {
    crate::envc::var("EVOVIEW_FX_OFF").map_or(false, |v| v.split(',').any(|x| x.trim().parse::<u32>().ok() == Some(ty)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    #[test]
    fn a_jet_burns_steadily_behind_the_nozzle() {
        let j = Jet { pos: Vec3::new(0.0, 0.5, -2.0), vel: Vec3::new(0.0, 0.0, -20.0), size: 3.2, amount: 0.6, color: Vec3::ONE };
        let sum = |j: &Jet, flow: f32| {
            let mut v = Vec::new();
            j.puffs(flow, &mut v);
            assert!(!v.is_empty() && v.len() <= 44 && v.iter().all(|p| p.pos_size.iter().chain(&p.tint).chain(&p.misc).all(|x| x.is_finite())));
            // all of it behind the nozzle, narrowing
            assert!(v.iter().all(|p| p.pos_size[2] <= -1.99) && v[0].pos_size[3] > v[v.len() - 1].pos_size[3]);
            (v.iter().map(|p| p.tint[0] * p.pos_size[3].powi(2)).sum::<f32>(), v.iter().map(|p| -2.0 - p.pos_size[2]).fold(0.0, f32::max))
        };
        // as bright and as long whichever puffs are on their way
        let (a, long) = sum(&j, 0.0);
        for f in [0.3, 0.7, 12.2, 4095.9] {
            let (b, l) = sum(&j, f);
            assert!((b / a - 1.0).abs() < 0.12 && (l / long - 1.0).abs() < 0.12, "{f}: {b} {a}, {l} {long}");
        }
        // the afterburner on top: longer and brighter
        let (b, l) = sum(&Jet { amount: 1.1, color: Vec3::ONE * 2.0, ..j }, 0.0);
        assert!(b > 1.5 * a && l > 1.2 * long);
        let mut none = Vec::new();
        Jet { amount: 0.0, ..j }.puffs(0.0, &mut none);
        Jet { vel: Vec3::ZERO, ..j }.puffs(0.0, &mut none);
        assert!(none.is_empty() && jets_light(&[Jet::default()]).is_none() && jets_light(&[j]).unwrap()[1][3] == 1.0);
    }

    #[test]
    fn a_script_s_smoke_slows_rises_and_goes() {
        let mut fx = CarFx::default();
        script_emitters(&mut fx, &[crate::carfx::SmokeDef { color: [0.3; 3], alpha: 0.08, thickness: 1.0, life: 2.0, size: 0.1, spread: 1.0, grow: 3.0, rise: 0.5, fade_in: true }]);
        let (mut s, st) = (Sim::default(), FxState::default());
        for _ in 0..60 {
            s.script_smoke = vec![(0, Vec3::ZERO, Vec3::new(0.0, 0.0, -30.0), 0.2), (9, Vec3::ZERO, Vec3::ZERO, 1.0)];
            s.step(&fx, &st, 1.0 / 60.0);
        }
        assert!((8..=16).contains(&s.parts.len()), "{}", s.parts.len());
        for _ in 0..50 { s.step(&fx, &st, 1.0 / 60.0); }
        assert!(s.parts.iter().all(|p| p.vel[2] > -4.0 && p.vel[1] > 0.3 && p.pos[2] > -14.0));
        let mut lists = Vec::new();
        s.order(&fx, [0.0; 3], &mut lists);
        assert!(lists[1].len() == s.parts.len() && lists[1].windows(2).all(|w| w[0].0 >= w[1].0));
        assert_eq!(s.instances(&fx, 1, &lists[1]).len(), s.parts.len());
        for _ in 0..150 { s.step(&fx, &st, 1.0 / 60.0); }
        assert!(s.parts.is_empty());
    }
}
