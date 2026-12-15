//! A track's sound zones: the scene actors with a ZoneSoundData
//! (SceneActorData f50 -> ActorData f125: 1 zoneType 0 Ambient / 1 Reverb,
//! 7 event, 10 areaType 0 Sphere / 1 Polygon, 11 radius, 12 scale, 13
//! offset, 14 maxVolume, 15 zone {1 points, 22 renderHeight}, 22
//! onlyFocusedCar, 23 speedUpdate, 24 useFading, 27 isTrigger), and the
//! game's volume law for them.
//!
//! The game (20260907 FUN_141b8f550, run each frame from the AudioManager
//! update S ksAudio__AudioManager_141b8e4c0; 20261209 FUN_141d60f10):
//!   - type 0 (ambient): the volume at the listener sets the zone event's
//!     volume; the event sits at the zone's matrix (S FUN_141ba3b90 /
//!     AudioEvent_141b95000, every zone every frame, zero velocity).
//!   - type 1 (snapshot): the volume at the focused car (onlyFocusedCar; at
//!     every car otherwise); with it > 0 and no hood camera the car's
//!     zone flag is set with that volume (S FUN_141b9dab0 / D FUN_141d76140,
//!     all flags cleared first each frame). The largest volume over the
//!     zones whose event starts "snapshot:/snap_reverb" (kind 7) and
//!     "snapshot:/snap_underpass" (kind 8, S FUN_141b8deb0) goes to the
//!     global parameters 7 / 8 (S ksAudio__AudioManager_141b8fc00 /
//!     D FUN_141d61880).
//!   - the volume function S FUN_141ba2ea0 (D FUN_141d80ed0 ->
//!     FUN_141d7f2f0, the same law in the zone's own frame): sphere
//!     d = |zone - p|: without fading 1 inside the radius; with fading 1
//!     inside min(radius, radius scale.x), falling linearly to 0 at the
//!     larger of the two. Polygon: 0 under the lowest point or over the
//!     highest + renderHeight; without fading 1 inside (XZ even-odd,
//!     FUN_14287c660); with fading the outer polygon A (the points) and the
//!     inner B (the points scaled about their area centroid by (scale.x, 1,
//!     scale.y), FUN_14287b920 / FUN_14287b220, + offset (x, 0, y)): in
//!     both 1, in neither 0, else the edge distances dA, dB (FUN_14287acf0
//!     / FUN_14287af30): in A only dA / (dA + dB), in B only dB / (dA + dB)
//!     (FUN_14287cbe0). The result is maxVolume x clamp(v, 0, 1); with it
//!     > 0, not isTrigger and the event not playing, the event is started
//!     from 0 (FUN_141b94960). Nothing stops it again.
//!   - speedUpdate zones get "speed" = the focused car's speed in km/h
//!     (S FUN_141ba3be0 via FUN_141b90470, the HUD speed x 3.6 at
//!     0x14096aeef) when the game's state +0x24 is 2, else 0 (taken here
//!     as always 2: driving).

use crate::proto::{fields, text, Val};
use glam::{Mat4, Vec2, Vec3};

#[derive(Clone, Debug)]
pub struct Zone {
    pub name: String,
    /// 0 ambient, 1 reverb (a snapshot)
    pub kind: u32,
    pub event: String,
    pub polygon: bool,
    pub radius: f32,
    pub scale: [f32; 2],
    pub offset: [f32; 2],
    pub max_vol: f32,
    pub render_h: f32,
    pub focused_only: bool,
    pub speed_update: bool,
    pub fading: bool,
    pub trigger: bool,
    /// the zone's world matrix (container x node)
    pub m: Mat4,
    /// the points as placed (outer polygon), the inner polygon, both XZ;
    /// the points' world height range
    outer: Vec<Vec2>,
    inner: Vec<Vec2>,
    ymin: f32,
    ymax: f32,
}

/// The game's snapshot kinds (S FUN_141b8deb0): 7 reverb, 8 underpass.
pub fn snap_kind(event: &str) -> Option<u32> {
    if event.starts_with("snapshot:/snap_reverb") {
        Some(7)
    } else if event.starts_with("snapshot:/snap_underpass") {
        Some(8)
    } else {
        None
    }
}

/// The area centroid of a polygon (shoelace), the mean for a degenerate one.
fn centroid(p: &[Vec2]) -> Vec2 {
    let (mut a, mut c) = (0.0f32, Vec2::ZERO);
    for i in 0..p.len() {
        let (u, v) = (p[i], p[(i + 1) % p.len()]);
        let k = u.x * v.y - v.x * u.y;
        a += k;
        c += (u + v) * k;
    }
    if a.abs() < 1e-9 {
        return p.iter().copied().sum::<Vec2>() / p.len().max(1) as f32;
    }
    c / (3.0 * a)
}

/// Even-odd crossing test on XZ.
fn inside(p: Vec2, poly: &[Vec2]) -> bool {
    let mut c = false;
    let n = poly.len();
    let mut j = n.wrapping_sub(1);
    for i in 0..n {
        let (a, b) = (poly[i], poly[j]);
        if (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x {
            c = !c;
        }
        j = i;
    }
    c
}

/// The distance from `p` to the polygon's nearest edge (closed).
fn edge_dist(p: Vec2, poly: &[Vec2]) -> f32 {
    let mut best = f32::MAX;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        let ab = b - a;
        let t = ((p - a).dot(ab) / ab.length_squared().max(1e-12)).clamp(0.0, 1.0);
        best = best.min(p.distance(a + ab * t));
    }
    best
}

impl Zone {
    /// The zone's volume at `p` (S FUN_141ba2ea0, its value only).
    pub fn volume(&self, p: Vec3) -> f32 {
        let v = if !self.polygon {
            let d = self.m.w_axis.truncate().distance(p);
            if !self.fading {
                if d < self.radius { 1.0 } else { 0.0 }
            } else {
                let r1 = self.radius * self.scale[0];
                let (inn, out) = (self.radius.min(r1), self.radius.max(r1));
                let mut v = -1.0;
                if d < out {
                    v = 1.0;
                    if inn < d {
                        v = 1.0 - (d - inn) / (out - inn);
                    }
                }
                v
            }
        } else {
            if self.outer.len() < 3 || p.y < self.ymin || p.y > self.ymax + self.render_h {
                return 0.0;
            }
            let q = Vec2::new(p.x, p.z);
            let in_a = inside(q, &self.outer);
            if !self.fading {
                if in_a { 1.0 } else { 0.0 }
            } else {
                let in_b = inside(q, &self.inner);
                match (in_a, in_b) {
                    (false, false) => 0.0,
                    (true, true) => 1.0,
                    _ => {
                        let (da, db) = (edge_dist(q, &self.outer), edge_dist(q, &self.inner));
                        let s = (da + db).max(1e-9);
                        if !in_a { db / s } else { da / s }
                    }
                }
            }
        };
        self.max_vol * v.clamp(0.0, 1.0)
    }

    /// The zone's world position (its event's 3D position).
    pub fn pos(&self) -> Vec3 {
        self.m.w_axis.truncate()
    }
}

/// One ZoneSoundData at `m` (the actor's world matrix).
fn parse(d: &[u8], (a, b): (usize, usize), name: &str, m: Mat4) -> Zone {
    let mut z = Zone {
        name: name.to_string(), kind: 0, event: String::new(), polygon: false, radius: 0.0, scale: [0.0; 2], offset: [0.0; 2],
        max_vol: 0.0, render_h: 0.0, focused_only: false, speed_update: false, fading: false, trigger: false, m,
        outer: Vec::new(), inner: Vec::new(), ymin: 0.0, ymax: 0.0,
    };
    let v2 = |r: (usize, usize)| {
        let mut o = [0.0f32; 2];
        fields(d, r.0, r.1, |f, v| {
            if (1..=2).contains(&f) {
                o[f as usize - 1] = v.f32();
            }
        });
        o
    };
    let mut local: Vec<Vec3> = Vec::new();
    fields(d, a, b, |f, v| match (f, v) {
        (1, Val::Varint(n)) => z.kind = n as u32,
        (7, Val::Bytes(s, e)) => z.event = text(d, (s, e)),
        (10, Val::Varint(n)) => z.polygon = n == 1,
        (11, v) => z.radius = v.f32(),
        (12, Val::Bytes(s, e)) => z.scale = v2((s, e)),
        (13, Val::Bytes(s, e)) => z.offset = v2((s, e)),
        (14, v) => z.max_vol = v.f32(),
        (15, Val::Bytes(s, e)) => fields(d, s, e, |g, w| match (g, w) {
            (1, Val::Bytes(s, e)) => local.push(Vec3::from(crate::load::parse_transform(d, s, e).0)),
            (22, w) => z.render_h = w.f32(),
            _ => {}
        }),
        (22, Val::Varint(n)) => z.focused_only = n != 0,
        (23, Val::Varint(n)) => z.speed_update = n != 0,
        (24, Val::Varint(n)) => z.fading = n != 0,
        (27, Val::Varint(n)) => z.trigger = n != 0,
        _ => {}
    });
    if !local.is_empty() {
        let world: Vec<Vec3> = local.iter().map(|p| m.transform_point3(*p)).collect();
        z.ymin = world.iter().map(|p| p.y).fold(f32::MAX, f32::min);
        z.ymax = world.iter().map(|p| p.y).fold(f32::MIN, f32::max);
        z.outer = world.iter().map(|p| Vec2::new(p.x, p.z)).collect();
        let c = centroid(&local.iter().map(|p| Vec2::new(p.x, p.z)).collect::<Vec<_>>());
        z.inner = local.iter().map(|p| {
            let q = Vec3::new(c.x + (p.x - c.x) * z.scale[0] + z.offset[0], p.y, c.y + (p.z - c.y) * z.scale[1] + z.offset[1]);
            let w = m.transform_point3(q);
            Vec2::new(w.x, w.z)
        }).collect();
    }
    z
}

/// Every sound zone of a track: its top-level scenes' and the containers
/// they place (one level, like laps.rs; a container of another track's
/// folder - Eifel's Nurburgring ambience - is not read).
pub fn load(pkg: &std::path::Path, track: &str) -> Vec<Zone> {
    let mut out = Vec::new();
    let Some(src) = crate::laps::Src::open(pkg, track) else { return out };
    let pre = format!("content\\tracks\\{}\\", track.to_lowercase());
    let mut conts: Vec<(String, Mat4)> = Vec::new();
    for k in src.keys().into_iter().filter(|k| !k.contains('\\') && k.ends_with(".scene")) {
        let Some(d) = src.read(&k) else { continue };
        crate::laps::actors(&d, |name, node, r| {
            for z in crate::laps::sub(&d, r, 125) {
                out.push(parse(&d, z, name, node));
            }
            for c in crate::laps::sub(&d, r, 121) {
                if let Some(p) = crate::laps::sub(&d, c, 1).first() {
                    let p = text(&d, *p).to_lowercase().replace('/', "\\");
                    if let Some(rel) = p.strip_prefix(&pre) {
                        conts.push((rel.to_string(), node));
                    }
                }
            }
        });
    }
    conts.sort_by(|a, b| a.0.cmp(&b.0));
    conts.dedup_by(|a, b| a.0 == b.0);
    for (k, cm) in conts {
        let Some(d) = src.read(&k) else { continue };
        crate::laps::actors(&d, |name, node, r| {
            for z in crate::laps::sub(&d, r, 125) {
                out.push(parse(&d, z, name, cm * node));
            }
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn zone(polygon: bool, fading: bool) -> Zone {
        let local = [Vec3::new(-10.0, 0.0, -10.0), Vec3::new(10.0, 0.0, -10.0), Vec3::new(10.0, 0.0, 10.0), Vec3::new(-10.0, 0.0, 10.0)];
        let m = Mat4::from_translation(Vec3::new(100.0, 5.0, 0.0));
        let mut z = Zone {
            name: String::new(), kind: 1, event: "snapshot:/snap_underpass".into(), polygon, radius: 10.0, scale: [0.5, 0.5],
            offset: [0.0, 0.0], max_vol: 0.8, render_h: 4.0, focused_only: true, speed_update: false, fading, trigger: false, m,
            outer: Vec::new(), inner: Vec::new(), ymin: 0.0, ymax: 0.0,
        };
        let world: Vec<Vec3> = local.iter().map(|p| m.transform_point3(*p)).collect();
        z.ymin = 5.0;
        z.ymax = 5.0;
        z.outer = world.iter().map(|p| Vec2::new(p.x, p.z)).collect();
        z.inner = local.iter().map(|p| { let w = m.transform_point3(*p * Vec3::new(0.5, 1.0, 0.5)); Vec2::new(w.x, w.z) }).collect();
        z
    }

    /// The volume law against hand values of S FUN_141ba2ea0.
    #[test]
    fn soundxc_zone_volume() {
        // sphere, fading: 1 inside 5 m, 0.5 at 7.5 m, 0 past 10 m (x 0.8)
        let s = zone(false, true);
        let at = |x: f32| s.volume(Vec3::new(100.0 + x, 5.0, 0.0));
        assert!((at(4.0) - 0.8).abs() < 1e-6);
        assert!((at(7.5) - 0.4).abs() < 1e-6);
        assert_eq!(at(10.5), 0.0);
        // sphere, no fading: a step at the radius
        let s = zone(false, false);
        assert_eq!(s.volume(Vec3::new(109.0, 5.0, 0.0)), 0.8);
        assert_eq!(s.volume(Vec3::new(111.0, 5.0, 0.0)), 0.0);
        // polygon, fading: outer +-10, inner +-5: dA / (dA + dB) between
        let p = zone(true, true);
        let at = |x: f32, y: f32| p.volume(Vec3::new(100.0 + x, y, 0.0));
        assert!((at(0.0, 5.0) - 0.8).abs() < 1e-6);
        assert!((at(7.5, 5.0) - 0.4).abs() < 1e-6);
        assert!((at(9.0, 5.0) - 0.8 * 0.2).abs() < 1e-6);
        assert_eq!(at(11.0, 5.0), 0.0);
        // over the top (+ renderHeight 4) and under the bottom: 0
        assert_eq!(at(0.0, 9.5), 0.0);
        assert_eq!(at(0.0, 4.9), 0.0);
        assert!((at(0.0, 8.9) - 0.8).abs() < 1e-6);
        assert_eq!(snap_kind("snapshot:/snap_reverb"), Some(7));
        assert_eq!(snap_kind("snapshot:/snap_underpass"), Some(8));
        assert_eq!(snap_kind("event:/environment/crowd_mid"), None);
    }
}
