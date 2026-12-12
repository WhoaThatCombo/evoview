//! Collision damage, as the game does it (decompile 20260907).
//!
//! Contact callback FUN_14222c1f0 (the car's ODE collision event):
//!   impact = closing speed along the contact normal, km/h
//!   rate   = physics_car+0x3b8 (the damage assist multiplier)
//!   if impact x rate > 180: the engine dies (FUN_14237a190: lifeLeft = -101)
//!   if impact > 5: d = 0.1 x rate x impact is added to ONE side zone
//!     (front / rear when |normal . car forward| > 0.86, else left / right)
//!     and to the centre zone.
//!   Zones: car+0x9178 front, 0x917c rear, 0x9180 left, 0x9184 right,
//!   0x9188 centre (CarInstrumentation damage_front..center f110-114).
//!   Then each suspension gets setDamage(mean of its two zones), only when
//!   both are above 0: FL (front, left), FR (front, right), RL (rear, left),
//!   RR (rear, right).
//!
//! Suspension setDamage FUN_142435f60 (vtable slot 0x80):
//!   if x > minVelocity: dmg = min((x - minVelocity) x gain, maxDamage)
//!   (SuspensionsData f4 SuspensionDamageData {1 minVelocity, 2 gain,
//!   3 maxDamage}). The steering step FUN_1424360e0 adds dir x dmg to the
//!   tie rod's rack offset (m), dir = +-1 chosen at random when the car is
//!   built: a bent car pulls to one side.
//!
//! Aero FUN_1423f8c50 (CL) / FUN_1423f89e0 (CD), per wing / downforce point
//! with damage_CL / damage_CD (WingData f16/f15, DownForceData f6/f7, one
//! value per zone front, rear, left, right), zones clamped to 0..100:
//!   f  = clamp(max_z (zone_z / 300)^2 x dmg_z x 300, 0, 1)
//!   CL x (1 - f), CD x (1 + f)
//!
//! Not found: the engine's over-rev / boost wear (EngineDamageData) - the
//! engine's lifeLeft (engine+0x2a8) is only reset, read and killed in this
//! build's decompile; gearbox damageRpmWindow likewise.

/// SuspensionsData f4
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SuspDamage {
    pub min_v: f32,
    pub gain: f32,
    pub max: f32,
}

/// one wing's (or body map's) share of the car's aero and its damage table
#[derive(Clone, Debug, Default)]
pub struct WingDamage {
    /// lift on the front / rear axle and drag, per (m/s)^2
    pub lift: [f32; 2],
    pub drag: f32,
    /// per zone front, rear, left, right
    pub cl: [f32; 4],
    pub cd: [f32; 4],
}

impl WingDamage {
    /// (CL loss, CD gain) fractions for these zones
    pub fn factors(&self, zones: &[f32; 5]) -> (f32, f32) {
        let f = |t: &[f32; 4]| {
            (0..4).map(|z| {
                let s = zones[z].clamp(0.0, 100.0) / 300.0;
                s * s * t[z] * 300.0
            }).fold(0.0f32, f32::max).clamp(0.0, 1.0)
        };
        (f(&self.cl), f(&self.cd))
    }
}

#[derive(Clone, Debug)]
pub struct Damage {
    /// front, rear, left, right, centre
    pub zones: [f32; 5],
    /// the assist multiplier (EVOVIEW_DAMAGE, default 1; 0 = off)
    pub rate: f32,
    pub susp: Option<SuspDamage>,
    /// per wheel, game order FL FR RL RR: rack offset, m
    pub susp_dmg: [f32; 4],
    /// per wheel +-1
    pub susp_dir: [f32; 4],
    pub wings: Vec<WingDamage>,
    /// the change to (front lift, rear lift, drag), from the wings
    pub aero_delta: [f32; 3],
    pub engine_dead: bool,
}

impl Default for Damage {
    fn default() -> Self {
        Damage::new(None, 0x9e37_79b9)
    }
}

impl Damage {
    pub fn new(susp: Option<SuspDamage>, seed: u32) -> Damage {
        let rate = crate::envc::var("EVOVIEW_DAMAGE").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(1.0);
        // the game: rand()/32767 x 100 < 50 ? -1 : 1, per suspension
        let mut s = seed | 1;
        let mut dir = [1.0f32; 4];
        for d in dir.iter_mut() {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            *d = if s % 100 < 50 { -1.0 } else { 1.0 };
        }
        Damage { zones: [0.0; 5], rate, susp, susp_dmg: [0.0; 4], susp_dir: dir, wings: Vec::new(), aero_delta: [0.0; 3], engine_dead: false }
    }

    pub fn reset(&mut self) {
        self.zones = [0.0; 5];
        self.susp_dmg = [0.0; 4];
        self.aero_delta = [0.0; 3];
        self.engine_dead = false;
    }

    /// One contact. `kmh`: closing speed along the normal (km/h, > 0 =
    /// into the car); `fwd_dot`: the normal . the car's forward axis;
    /// `front` / `left`: which end / side of the car it touched.
    /// True when it changed anything.
    pub fn hit(&mut self, kmh: f32, fwd_dot: f32, front: bool, left: bool) -> bool {
        if self.rate <= 0.0 || !(kmh > 0.0) {
            return false;
        }
        if kmh * self.rate > 180.0 && !self.engine_dead {
            self.engine_dead = true;
            println!("damage: {kmh:.0} km/h impact - the engine is dead");
        }
        if kmh <= 5.0 {
            return self.engine_dead;
        }
        let d = 0.1 * self.rate * kmh;
        let z = if fwd_dot.abs() > 0.86 { if front { 0 } else { 1 } } else if left { 2 } else { 3 };
        self.zones[z] += d;
        self.zones[4] += d;
        self.update();
        true
    }

    fn update(&mut self) {
        let zn = self.zones;
        if let Some(s) = self.susp {
            for (k, (a, b)) in [(0, 2), (0, 3), (1, 2), (1, 3)].into_iter().enumerate() {
                if zn[a] > 0.0 && zn[b] > 0.0 {
                    let x = 0.5 * (zn[a] + zn[b]);
                    if x > s.min_v {
                        self.susp_dmg[k] = ((x - s.min_v) * s.gain).min(s.max);
                    }
                }
            }
        }
        let mut d = [0.0f32; 3];
        for w in &self.wings {
            let (fl, fd) = w.factors(&zn);
            d[0] -= w.lift[0] * fl;
            d[1] -= w.lift[1] * fl;
            d[2] += w.drag * fd;
        }
        self.aero_delta = d;
    }

    /// the wheel's toe from its bent tie rod, rad (game order FL FR RL RR)
    pub fn toe(&self, k: usize, rack_per_rad: f32) -> f32 {
        if self.susp_dmg[k] == 0.0 {
            return 0.0;
        }
        self.susp_dir[k] * self.susp_dmg[k] / rack_per_rad.abs().max(0.03)
    }

    pub fn any(&self) -> bool {
        self.zones[4] > 0.0 || self.engine_dead
    }
}

/// SuspensionsData f4 from its bytes
pub fn read_susp(d: &[u8], a: usize, b: usize) -> Option<SuspDamage> {
    let mut s = SuspDamage { min_v: 0.0, gain: 0.0, max: 0.0 };
    crate::proto::fields(d, a, b, |f, v| match f {
        1 => s.min_v = v.f32(),
        2 => s.gain = v.f32(),
        3 => s.max = v.f32(),
        _ => {}
    });
    (s.gain > 0.0 && s.max > 0.0).then_some(s)
}

/// a repeated float field's values (packed or not) appended to `out`
pub fn push_floats(v: crate::proto::Val, d: &[u8], out: &mut Vec<f32>) {
    match v.range() {
        Some((a, b)) => {
            let mut i = a;
            while i + 4 <= b {
                out.push(f32::from_le_bytes([d[i], d[i + 1], d[i + 2], d[i + 3]]));
                i += 4;
            }
        }
        None => out.push(v.f32()),
    }
}

/// the first four of a zone table, missing entries 0
pub fn zone4(v: &[f32]) -> [f32; 4] {
    let mut o = [0.0; 4];
    for (i, x) in v.iter().take(4).enumerate() {
        o[i] = *x;
    }
    o
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn m4_numbers() {
        let mut d = Damage::new(Some(SuspDamage { min_v: 40.0, gain: 0.0004, max: 0.05 }), 7);
        d.rate = 1.0;
        // 4 km/h: nothing
        assert!(!d.hit(4.0, 1.0, true, false));
        // 100 km/h into the nose: 10 on the front and the centre
        assert!(d.hit(100.0, 1.0, true, false));
        assert_eq!(d.zones, [10.0, 0.0, 0.0, 0.0, 10.0]);
        assert!(!d.engine_dead);
        assert_eq!(d.susp_dmg, [0.0; 4]);
        // a 170 km/h side hit, left: both front-left zones > 0, mean 13.5 < 40
        d.hit(170.0, 0.1, true, true);
        assert_eq!(d.susp_dmg, [0.0; 4]);
        // many more: the front-left bends, capped
        for _ in 0..20 {
            d.hit(150.0, 0.1, true, true);
            d.hit(150.0, 0.95, true, false);
        }
        assert!(d.susp_dmg[0] > 0.0 && d.susp_dmg[0] <= 0.05);
        assert_eq!(d.susp_dmg[3], 0.0);
        // 200 km/h: the engine dies
        d.hit(200.0, 1.0, true, false);
        assert!(d.engine_dead);
    }

    #[test]
    fn wing_factor() {
        let w = WingDamage { lift: [1.0, 0.0], drag: 0.5, cl: [0.015; 4], cd: [0.01; 4] };
        // front zone 100: (1/3)^2 x 0.015 x 300 = 0.5
        let (fl, fd) = w.factors(&[100.0, 0.0, 0.0, 0.0, 0.0]);
        assert!((fl - 0.5).abs() < 1e-5);
        assert!((fd - 1.0 / 3.0).abs() < 1e-5);
    }
}
