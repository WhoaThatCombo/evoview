//! Shadows of the lamps at night, as the game has them (a captured frame of
//! Imola: `spotTextures`, 8 maps): the nearest spots that cast shadows
//! (LightData f7), the driven car's head lights before them, get a depth map
//! each; every other lamp shines through walls. What moves is drawn into a
//! standing lamp's map each frame; what stands, the game bakes beside it
//! (`esmTextures`), here both are in the one map. ⚠ Not at the tracks whose
//! lamps name a baked map of their own (LightData f11, `shadow_cache`): in that
//! frame no lamp had a baked one and all 128 were empty, so walls and roofs
//! are in no lamp's way there, only cars (Casts::Movers).
//!
//! A track's lamp stands still, so its map is drawn once, when the lamp comes
//! among the nearest, one map a frame at most; those that shine on the driven
//! car every frame, and the two head lights' in turn (a map is looked up with
//! the view it was drawn from, so what stands still is right in either; both a
//! frame cost Spa 6 fps of 80). What casts is the scenery, with all the cars
//! into the maps drawn anew (but not the driven car into its own head lights').
//!
//! EVOVIEW_LAMP_SHADOWS=0 turns them off, EVOVIEW_LAMP_SHADOW_RES sets a map's
//! side (1024; the game's is 2048).

use glam::{Mat4, Vec3};

/// maps, the last HEADS of them the head lights'
pub const N: usize = 8;
pub const HEADS: usize = 2;
const FIXED: usize = N - HEADS;
/// lamps whose light falls on the driven car: drawn with it every frame
const LIVE: usize = crate::lights::MAX_SPOTS;
/// how many maps one frame may draw: a standing lamp's, those on the car, both
/// head lights'
pub const JOBS: usize = 1 + LIVE + HEADS;
const NEAR: f32 = 0.05;

pub fn wanted() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::envc::var("EVOVIEW_LAMP_SHADOWS").map_or(true, |v| v != "0") && !crate::edit::on())
}

pub fn dim() -> u32 {
    crate::envc::f32_or("EVOVIEW_LAMP_SHADOW_RES", 1024.0).clamp(64.0, 4096.0) as u32
}

/// What throws shadows in a lamp's light (LightData f7, and f11 anywhere on
/// the track).
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Casts {
    No,
    All,
    /// only what moves
    Movers,
}

impl Casts {
    /// A spot's mark in the lamps' buffer (track.wgsl Lamp ext.y).
    pub fn mark(self) -> f32 {
        match self {
            Casts::No => 1.0,
            Casts::Movers => 1.25,
            Casts::All => 1.5,
        }
    }
}

/// The whole cone of a lamp at `pos` that points along `dir`.
pub fn view(pos: Vec3, dir: Vec3, cos_outer: f32, reach: f32) -> Mat4 {
    let up = if dir.y.abs() > 0.99 { Vec3::Z } else { Vec3::Y };
    let fov = (2.0 * cos_outer.clamp(-1.0, 1.0).acos()).clamp(0.02, 2.9);
    Mat4::perspective_rh(fov, 1.0, NEAR, reach.max(1.0)) * Mat4::look_to_rh(pos, dir.normalize_or(Vec3::NEG_Y), up)
}

/// What the track's shader is told this frame (FrameUniform::spots).
#[derive(Clone, Copy)]
pub struct Told {
    pub vp: [[[f32; 4]; 4]; N],
    /// xy the numbers of the beams that have the last two maps (-1: none)
    pub heads: [f32; 4],
}

pub static TOLD: std::sync::Mutex<Told> = std::sync::Mutex::new(Told { vp: [[[0.0; 4]; 4]; N], heads: [-1.0, -1.0, 0.0, 0.0] });

/// The maps, and which lamp has which.
pub struct Maps {
    pub view: std::sync::Arc<wgpu::TextureView>,
    pub layers: Vec<wgpu::TextureView>,
    has: [Option<Has>; FIXED],
    /// where the head lights' maps were drawn from, and whose turn it is
    heads: [Option<(Vec3, Mat4)>; HEADS],
    turn: usize,
}

/// Whose a map is, and whether what stands in it now is right.
#[derive(Clone, Copy, PartialEq, Debug)]
struct Has {
    lamp: u32,
    drawn: bool,
    /// with the driven car in it
    car: bool,
}

/// A map to draw: which, its view, from where, and of what (render.rs jobs:
/// 0 all, 1 the scenery, 2 the cars, 5 all but the driven car).
pub struct Job {
    pub map: usize,
    pub vp: Mat4,
    pub at: Vec3,
    pub what: u8,
}

/// Give the `lamps` (nearest first) their maps: who has one keeps it. Returns
/// the lamps that lost theirs.
fn deal(has: &mut [Option<Has>], lamps: &[u32]) -> Vec<u32> {
    let mut lost = Vec::new();
    for h in has.iter_mut() {
        if let Some(l) = h.map(|h| h.lamp).filter(|l| !lamps.contains(l)) {
            lost.push(l);
            *h = None;
        }
    }
    for &l in lamps {
        if !has.iter().flatten().any(|h| h.lamp == l) {
            if let Some(h) = has.iter_mut().find(|h| h.is_none()) {
                *h = Some(Has { lamp: l, drawn: false, car: false });
            }
        }
    }
    lost
}

impl Maps {
    pub fn new(device: &wgpu::Device) -> Maps {
        let d = if wanted() { dim() } else { 1 };
        let tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("lamp shadows"),
            size: wgpu::Extent3d { width: d, height: d, depth_or_array_layers: N as u32 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let one = |k: usize| tex.create_view(&wgpu::TextureViewDescriptor {
            dimension: Some(wgpu::TextureViewDimension::D2),
            base_array_layer: k as u32,
            array_layer_count: Some(1),
            ..Default::default()
        });
        Maps {
            view: tex.create_view(&wgpu::TextureViewDescriptor { dimension: Some(wgpu::TextureViewDimension::D2Array), ..Default::default() }).into(),
            layers: (0..N).map(one).collect(),
            has: [None; FIXED],
            heads: [None; HEADS],
            turn: 0,
        }
    }

    /// Lamp `i`'s map and its view, once it is drawn.
    pub fn of(&self, i: usize) -> Option<(usize, [[f32; 4]; 4])> {
        let k = self.has.iter().position(|h| h.is_some_and(|h| h.lamp == i as u32 && h.drawn))?;
        Some((k, TOLD.lock().unwrap_or_else(|e| e.into_inner()).vp[k]))
    }

    /// This frame's maps to draw, and `tell` of every lamp whose map changed:
    /// its number and its map's (None: it has none any more). `lamps` as
    /// LampGrid::lamps has them, `car` where the driven car is.
    pub fn choose(&mut self, eye: Vec3, car: Option<Vec3>, lamps: &[[f32; 16]], beams: &[crate::track::Beam], night: bool,
                  mut tell: impl FnMut(usize, Option<usize>)) -> Vec<Job> {
        let mut told = Told { vp: [[[0.0; 4]; 4]; N], heads: [-1.0, -1.0, 0.0, 0.0] };
        let mut jobs = Vec::new();
        let night = night && wanted();
        let at = |l: &[f32; 16]| Vec3::new(l[0], l[1], l[2]);
        let mut near: Vec<(f32, u32)> = lamps.iter().enumerate().filter(|(_, l)| night && l[13] > 1.1)
            .map(|(i, l)| (at(l).distance(eye), i as u32)).collect();
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        near.truncate(FIXED);
        for l in deal(&mut self.has, &near.iter().map(|n| n.1).collect::<Vec<_>>()) {
            tell(l as usize, None);
        }
        // (the car is about 2.5 m round its middle)
        let on_car = |h: &Has| {
            let l = &lamps[h.lamp as usize];
            car.is_some_and(|c| at(l).distance(c) < l[3] + 2.5)
        };
        let (mut live, mut still) = (0, 0);
        for (k, h) in self.has.iter_mut().enumerate() {
            let Some(h) = h.as_mut() else { continue };
            let l = &lamps[h.lamp as usize];
            let vp = view(at(l), Vec3::new(l[8], l[9], l[10]), l[11], l[3]);
            told.vp[k] = vp.to_cols_array_2d();
            let with = on_car(h) && live < LIVE;
            let all = l[13] > 1.4;
            if !with && !all {
                // (nothing stands in its way)
                if h.drawn {
                    tell(h.lamp as usize, None);
                    h.drawn = false;
                }
                continue;
            }
            if !with && ((h.drawn && !h.car) || still > 0) {
                continue;
            }
            (live, still) = if with { (live + 1, still) } else { (live, still + 1) };
            jobs.push(Job { map: k, vp, at: at(l), what: if !with { 1 } else if all { 0 } else { 2 } });
            if !h.drawn {
                tell(h.lamp as usize, Some(k));
            }
            (h.drawn, h.car) = (true, with);
        }
        if night {
            let heads = beams.iter().enumerate().take(crate::track::PLAYER_BEAMS).filter(|(_, b)| b[3][2] > 0.5 && b[2][..3].iter().any(|c| *c > 0.0));
            for (n, (i, b)) in heads.take(HEADS).enumerate() {
                let p = Vec3::new(b[0][0], b[0][1], b[0][2]);
                // (4 m: more than two frames' travel, so the car was put elsewhere)
                let old = self.heads[n].filter(|h| self.turn != n && h.0.distance(p) < 4.0);
                let vp = old.map_or_else(|| {
                    let vp = view(p, Vec3::new(b[1][0], b[1][1], b[1][2]), b[1][3], b[0][3]);
                    jobs.push(Job { map: FIXED + n, vp, at: p, what: 5 });
                    self.heads[n] = Some((p, vp));
                    vp
                }, |h| h.1);
                told.vp[FIXED + n] = vp.to_cols_array_2d();
                told.heads[n] = i as f32;
            }
            self.turn = (self.turn + 1) % HEADS;
        } else {
            self.heads = [None; HEADS];
        }
        *TOLD.lock().unwrap_or_else(|e| e.into_inner()) = told;
        jobs
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_lamps_view_holds_its_cone() {
        let vp = view(Vec3::new(3.0, 8.0, 1.0), Vec3::new(0.0, -1.0, 0.0), 50f32.to_radians().cos(), 20.0);
        let p = vp.project_point3(Vec3::new(3.0, 0.0, 1.0));
        assert!(p.x.abs() < 1e-5 && p.y.abs() < 1e-5 && (0.0..1.0).contains(&p.z));
        // 49 degrees off is in, 51 is out
        let at = |d: f32| vp.project_point3(Vec3::new(3.0 + 8.0 * d.to_radians().tan(), 0.0, 1.0));
        assert!(at(49.0).truncate().abs().max_element() < 1.0 && at(51.0).truncate().abs().max_element() > 1.0);
    }

    #[test]
    fn a_lamp_keeps_its_map_while_it_is_near() {
        let mut has = [None; 3];
        assert_eq!(deal(&mut has, &[4, 7, 9]), Vec::<u32>::new());
        let who = |h: &[Option<Has>; 3]| h.map(|h| h.map(|h| h.lamp));
        assert_eq!(who(&has), [Some(4), Some(7), Some(9)]);
        has[2].as_mut().unwrap().drawn = true;
        // 7 goes, 5 comes in its place; 9 stays where it is, still drawn
        assert_eq!(deal(&mut has, &[9, 5, 4]), [7]);
        assert_eq!(who(&has), [Some(4), Some(5), Some(9)]);
        assert!(has[2].unwrap().drawn && !has[1].unwrap().drawn);
        assert_eq!(deal(&mut has, &[]).len(), 3);
        assert_eq!(who(&has), [None; 3]);
    }
}
