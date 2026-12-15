//! The tyre's drawn squash and sidewall bulge, as the game's tyre vertex
//! shader does it (the VehicleTyre VS, DXIL blob at file offset 0x03451970
//! of the 20261209 exe; shaderre dis/03451970.txt).
//!
//! The game, per vertex, after skinning and before the world matrix:
//!
//! ```text
//! m  = SampleLevel(FlexMask, uv0, mip 0)          (Tyre_Flex_Mask, BC7 linear)
//! V  = Code_VerticalDeformation    L = Code_LateralDeformation
//! B  = Code_BubbleEffect           s = saturate(V / 10)
//! x += (m.b L + V (m.g lerp(B, 0.1, s) + m.r lerp(1 - B, -0.1, s))) / 100
//! y += m.b V / 100
//! ```
//!
//! (bindlessVehicleTyres offsets 1928 L, 1932 V, 1936 B; normals untouched.)
//! The mask's blue is the bottom tread sector (u 0.29-0.71, peak at u 0.5,
//! which is straight down: the tyre meshes' u is atan2(z, y) / 2pi), red the
//! -x sidewall (v > 0.77) and green the +x one (v < 0.23). A positive V
//! moves the contact patch UP: the tyre flattens onto the road.
//!
//! The car presenter sets the three per wheel (0x140c39460 in 20261209,
//! setter 0x140e14a00; 0x140c9c980 in 20260907, setter 0x140d934d0):
//! V = PhysicsState vertical[i] x tyre_flex_vertical_scale (110),
//! L = lateral[i] x tyre_flex_lateral_scale (80), B = tyre_flex_bubble_effect
//! (0.25) - CarShadingGlobalSetting 305/306/307. vertical[i] is
//! max(tyre deflection, 0) in metres (20260907 FUN_142223700 writes it from
//! tyre+0x360, the deflection load / rate of 0x142372970, and the loaded
//! radius R - that same value beside it), so V = 110 x deflection and the
//! contact patch rises 1.1 x the physics deflection.
//!
//! The game's tyre mesh does not spin (its pixel shader scrolls the texture
//! by TyreAngle); ours does. So the shader here samples the mask at the
//! angle where the vertex now is about the hub, not at its own u - the same
//! thing for a still wheel. Three of the 159 tyre meshes carry u half a turn
//! round (tyre_325_30_19, tyre_305_30_19, tyre_175_50_13); each corner's
//! measured offset keeps what the game samples at that place.
//!
//! L, the lateral term: the presenter's lateral[i] is the PhysicsState's
//! copy of the tyre's carcass lateral deflection (m), not negated per side
//! (the same loop negates the aligning moment of the right-hand wheels):
//! 20261209 tyre+0x5a8 -> PhysicsState+0x630 (state fill 0x142465810, its
//! wheel loop) -> vehicle+0x45f0 (FUN_14114fd40) -> the presenter; the
//! shipped static carcass (FUN_142622ab0) writes it as the last step's
//! lateral force over lateralFlexK + the radial rate, the moving one
//! (FUN_142626e50) as its state. 20260907: tyre+0x550 (FUN_1423752f0, the
//! moving carcass, integrator FUN_14236f600: m x'' = F - K x - C v, F the
//! lateral force tyre+0x390) -> PhysicsState+0x668 (FUN_142223700) ->
//! vehicle+0x46a8 (FUN_1410aaf40). It points along the force, the hub's +x:
//! the car's left on all four wheels. The game's tyre mesh carries no bone
//! weights (no skin streams in its .mesh), so its shader pushes along the
//! tyre mesh's own x, and that x is the lettered sidewall's side - the
//! outside on both sides of the car (our right-hand tyres are turned about
//! y for it, load.rs). So the drawn tread moves with the carcass on the
//! left-hand wheels and against it on the right-hand ones, as the game
//! draws it (EVOVIEW_TYRE_FLEX_LAT).
//!
//! GPU data (shader.wgsl / tyreflex.wgsl): after the bone blocks in the
//! bone buffer, CORNERS corner matrices, then the 512 x 512 mask packed 16
//! texels a matrix. Entries 0-3 the player's car (its skinned tyres, LF RF
//! LR RR, tagged by bone index lane 3 = TAG + corner with weight 0:
//! skinning skips it); 4 x s + corner the opponents' model s (race slot s,
//! 1..63: their unskinned tyres, tagged TAG + 4 s + corner with all
//! weights 0, each wheel instance's facing z / w = -1 - V, L).
//! EVOVIEW_TYRE_FLEX=0: the rigid tyre (and the wheel lifted onto the road).

use glam::Vec3;

/// bone index lane 3 of a tyre vertex: TAG + its corner (LF RF LR RR)
pub const TAG: f32 = 4096.0;
/// the mask's edge as packed (texels)
pub const MASK: usize = 512;
/// corner entries after the bone blocks: the player's 4, then 4 for each
/// opponent model (race slots 1..63)
pub const CORNERS: usize = 256;
/// matrices after the bone blocks: the corners + the mask
pub const MATS: usize = CORNERS + MASK * MASK / 16;
/// The flex functions shader.wgsl and motion.wgsl share (they use the
/// `bones` storage buffer both declare)
pub const WGSL: &str = include_str!("tyreflex.wgsl");

/// EVOVIEW_TYRE_FLEX=0: no drawn flex (the rigid tyre, lifted onto the
/// road as before). ("dyn" there is rigcar's carcass mode and leaves this on.)
pub fn on() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_TYRE_FLEX").map_or(true, |v| v != "0"))
}

/// EVOVIEW_TYRE_FLEX_MESHFIT=0 (diagnostic): the flexed wheel drawn at the
/// physics hub exactly, without the shift by its mesh radius less the
/// physics radius
pub fn meshfit() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_TYRE_FLEX_MESHFIT").map_or(true, |v| v != "0"))
}

/// EVOVIEW_TYRE_FLEX_LAT: Code_LateralDeformation, the lateral scale x the
/// carcass's lateral deflection (RigCar::lat_flex, + the car's left), along
/// the tyre mesh's +x. Default (1): as the game, the same sign on all four
/// tyres (whose +x is outward on both sides: the tread moves with the
/// carcass on the left, against it on the right); 0: off (as before);
/// -1: negated; phys (diagnostic): the right-hand tyres negated, so every
/// tread moves with its carcass. Per corner LF RF LR RR.
pub fn lateral_sign(ci: usize) -> f32 {
    static V: std::sync::OnceLock<(f32, bool)> = std::sync::OnceLock::new();
    let (s, phys) = *V.get_or_init(|| match crate::envc::var("EVOVIEW_TYRE_FLEX_LAT").ok().as_deref() {
        Some("phys") => (1.0, true),
        Some(v) => (v.parse().unwrap_or(1.0), false),
        None => (1.0, false),
    });
    if phys && ci % 2 == 1 { -s } else { s }
}

/// EVOVIEW_TYRE_FLEX_AI=0: the opponents' tyres rigid and lifted onto the
/// road (as before); default: flexed from their own rig's tyres, as the
/// player's (only cars with the rig physics: EVOVIEW_RIGCAR / EVOVIEW_AI_RIG)
pub fn ai_on() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| on() && crate::envc::var("EVOVIEW_TYRE_FLEX_AI").map_or(true, |v| v != "0"))
}

/// EVOVIEW_TYRE_FLEX_MV=0: the motion-vector pass draws the tyres rigid
/// (as before); default: flexed as drawn, this frame's and last frame's
/// pose with this frame's V and L (motion.wgsl)
pub fn mv_on() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_TYRE_FLEX_MV").map_or(true, |v| v != "0"))
}

/// The race slot an opponent model's tyres can be tagged for (1..63)
pub fn slot_ok(si: usize) -> bool {
    si >= 1 && (si + 1) * 4 <= CORNERS
}

/// One corner's tyre as the load baked it into car (bind) space.
#[derive(Clone, Copy, Debug)]
pub struct Corner {
    /// the tyre's centre
    pub centre: Vec3,
    /// the mesh's +x (its lettered sidewall's side), unit
    pub axle: Vec3,
    /// u - angle / 2pi on the tread (0, or 0.5 for the meshes turned round)
    pub u_off: f32,
}

#[derive(Clone, Debug)]
pub struct TyreFlex {
    /// MASK x MASK, 0x40RRGGBB (the 0x40 keeps every word a normal float,
    /// so the bone buffer's f32 view of it is never a NaN or a denormal)
    pub mask: Vec<u32>,
    pub corners: [Option<Corner>; 4],
}

/// The shading settings' bubble, vertical and lateral scales (the shipped
/// 0.25 / 110 / 80 when the car has none read)
pub fn scales(car: &crate::asset::Car) -> [f32; 3] {
    match car.fx.as_ref().map(|f| &f.shading) {
        Some(s) if s.tyre_flex_vertical_scale > 0.0 =>
            [s.tyre_flex_bubble, s.tyre_flex_vertical_scale, s.tyre_flex_lateral_scale],
        _ => [0.25, 110.0, 80.0],
    }
}

/// Pack a decoded mask (texture2ddecoder's 0xAARRGGBB), resampled to MASK.
pub fn pack_mask(w: usize, h: usize, px: &[u32]) -> Option<Vec<u32>> {
    if w == 0 || h == 0 || px.len() < w * h {
        return None;
    }
    let mut out = vec![0u32; MASK * MASK];
    for y in 0..MASK {
        for x in 0..MASK {
            let p = px[(y * h / MASK) * w + x * w / MASK];
            out[y * MASK + x] = 0x4000_0000 | (p & 0x00ff_ffff);
        }
    }
    Some(out)
}

/// u - angle / 2pi over a raw tyre mesh's tread (its outer 40%), the
/// angle atan2(z, y) about its x axle: 0 on nearly every tyre mesh.
pub fn u_offset(pos: &[f32], uvs: &[f32]) -> f32 {
    let n = (pos.len() / 3).min(uvs.len() / 2);
    let r = |i: usize| pos[i * 3 + 1].hypot(pos[i * 3 + 2]);
    let rmax = (0..n).map(r).fold(0.0f32, f32::max);
    let (mut sx, mut sy) = (0.0f64, 0.0f64);
    for i in (0..n).filter(|&i| r(i) > 0.6 * rmax) {
        let a = pos[i * 3 + 2].atan2(pos[i * 3 + 1]) / std::f32::consts::TAU;
        let d = (uvs[i * 2] - a) as f64 * std::f64::consts::TAU;
        sx += d.cos();
        sy += d.sin();
    }
    if sx == 0.0 && sy == 0.0 {
        return 0.0;
    }
    (sy.atan2(sx) / std::f64::consts::TAU).rem_euclid(1.0) as f32
}

/// The mask at (u, v), bilinear, u wrapping and v clamped: (r, g, b) 0..1.
/// As shader.wgsl flex_mask.
pub fn sample(mask: &[u32], u: f32, v: f32) -> Vec3 {
    let n = MASK as f32;
    let x = u.rem_euclid(1.0) * n - 0.5;
    let y = (v * n - 0.5).clamp(0.0, n - 1.0);
    let (x0, y0) = (x.floor(), y.floor());
    let (fx, fy) = (x - x0, y - y0);
    let xi = |x: f32| (x as i32).rem_euclid(MASK as i32) as usize;
    let yi = |y: f32| (y as i32).clamp(0, MASK as i32 - 1) as usize;
    let t = |x: usize, y: usize| {
        let p = mask[y * MASK + x];
        Vec3::new(((p >> 16) & 255) as f32, ((p >> 8) & 255) as f32, (p & 255) as f32) / 255.0
    };
    let (a, b) = (xi(x0), xi(x0 + 1.0));
    let (c, d) = (yi(y0), yi(y0 + 1.0));
    let top = t(a, c).lerp(t(b, c), fx);
    let bot = t(a, d).lerp(t(b, d), fx);
    top.lerp(bot, fy)
}

/// The game's push for mask value m: (along the mesh's x, along its y), m.
pub fn push(m: Vec3, v: f32, l: f32, b: f32) -> (f32, f32) {
    let s = (v / 10.0).clamp(0.0, 1.0);
    let lerp = |a: f32, c: f32| a + s * (c - a);
    let dx = m.z * l + v * (m.y * lerp(b, 0.1) + m.x * lerp(1.0 - b, -0.1));
    (dx / 100.0, m.z * v / 100.0)
}

/// A skinned tyre point `p` flexed (as shader.wgsl tyre_flex): `centre` and
/// `axle` the corner's, already through the point's skin matrix; `uv_v` its
/// own v; the up the push and the angle go by is the car's, square to the axle.
pub fn flex_point(mask: &[u32], p: Vec3, centre: Vec3, axle: Vec3, u_off: f32, uv_v: f32, v: f32, l: f32, b: f32) -> Vec3 {
    let ax = axle.normalize_or_zero();
    let up = (Vec3::Y - ax * ax.y).normalize_or_zero();
    if up == Vec3::ZERO {
        return p;
    }
    let fz = ax.cross(up);
    let d = p - centre;
    let u = d.dot(fz).atan2(d.dot(up)) / std::f32::consts::TAU + u_off;
    let (dx, dy) = push(sample(mask, u, uv_v), v, l, b);
    p + ax * dx + up * dy
}

/// Each corner's (V, L) from a car's rig (LF RF LR RR): V = the vertical
/// scale x the tyre's deflection (rigcar Corner::defl, its load over its
/// rate: the game's tyre+0x360 20260907), 0 off the ground; L = the lateral
/// scale x its carcass's lateral deflection (RigCar::lat_flex) x
/// lateral_sign. None for every corner without the rig.
pub fn corner_values(td: &crate::trackdrive::TrackDrive, scales: [f32; 3]) -> [Option<(f32, f32)>; 4] {
    let Some((rc, _)) = td.rig.as_ref() else { return [None; 4] };
    std::array::from_fn(|ci| {
        let k = crate::wheeldraw::RIG_OF[ci];
        let c = &rc.c[k];
        let v = if c.on_ground { scales[1] * c.defl.max(0.0) } else { 0.0 };
        let l = lateral_sign(ci) * scales[2] * rc.lat_flex(k);
        Some((v, l))
    })
}

/// The four corner matrices for the bone buffer (column-major): col 0
/// (centre, 1 = on), col 1 (axle, V), col 2 (B, L, u offset, 0). `vl`: each
/// corner's (V, L), None = off. (An opponent model's: V and L 0 - its wheel
/// instances carry their own.)
pub fn corner_mats(f: &TyreFlex, vl: [Option<(f32, f32)>; 4], bubble: f32) -> [[f32; 16]; 4] {
    std::array::from_fn(|k| match (f.corners[k], vl[k]) {
        (Some(c), Some((v, l))) => [
            c.centre.x, c.centre.y, c.centre.z, 1.0,
            c.axle.x, c.axle.y, c.axle.z, v,
            bubble, l, c.u_off, 0.0,
            0.0, 0.0, 0.0, 0.0,
        ],
        _ => [0.0; 16],
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn push_matches_the_shader() {
        // the bottom of the tread (b = 1) rises by V / 100; at V 1.5 the
        // sidewall split is lerp(0.25, 0.1, 0.15) and lerp(0.75, -0.1, 0.15)
        let (dx, dy) = push(Vec3::new(0.0, 0.0, 1.0), 1.5, 0.0, 0.25);
        assert!(dx.abs() < 1e-7 && (dy - 0.015).abs() < 1e-7);
        let (dx, _) = push(Vec3::new(1.0, 1.0, 0.0), 1.5, 0.0, 0.25);
        let want = 1.5 * ((0.25 + 0.15 * (0.1 - 0.25)) + (0.75 + 0.15 * (-0.1 - 0.75))) / 100.0;
        assert!((dx - want).abs() < 1e-7);
    }

    #[test]
    fn bottom_rises_by_the_mask() {
        // a mask all blue: the bottom point of a tyre at the origin rises
        let mask = vec![0x4000_00ffu32; MASK * MASK];
        let p = flex_point(&mask, Vec3::new(0.0, -0.3, 0.0), Vec3::ZERO, Vec3::X, 0.0, 0.5, 1.1, 0.0, 0.25);
        assert!((p.y - (-0.3 + 0.011)).abs() < 1e-6);
    }

    #[test]
    fn lateral_moves_the_tread_along_the_axle() {
        // L moves the bottom tread (b = 1) along the mesh's +x by L / 100:
        // on a right-hand tyre (axle -X, turned) toward the car's right
        let mask = vec![0x4000_00ffu32; MASK * MASK];
        let p = flex_point(&mask, Vec3::new(0.0, -0.3, 0.0), Vec3::ZERO, -Vec3::X, 0.0, 0.5, 0.0, 1.6, 0.25);
        assert!((p.x - (-0.016)).abs() < 1e-6 && (p.y + 0.3).abs() < 1e-6);
        assert!(slot_ok(1) && slot_ok(63) && !slot_ok(64) && !slot_ok(0));
    }

    #[test]
    fn u_offset_of_a_ring() {
        let mut pos = Vec::new();
        let mut uvs = Vec::new();
        for i in 0..64 {
            let a = i as f32 / 64.0 * std::f32::consts::TAU;
            pos.extend_from_slice(&[0.0, a.cos() * 0.3, a.sin() * 0.3]);
            uvs.extend_from_slice(&[(i as f32 / 64.0 + 0.5).rem_euclid(1.0), 0.5]);
        }
        assert!((u_offset(&pos, &uvs) - 0.5).abs() < 1e-4);
    }
}
