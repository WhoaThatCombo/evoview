// SPDX-License-Identifier: GPL-3.0-or-later
// The file layout follows rustyAC's port of AC's AISpline loader
// (crates/rustyac-physics/src/track/spline.rs, AiSpline::parse_with /
// parse_fast), written down again here for evoview: points and the per-point
// speed / track-edge payload only.

//! An AC1 AI line (`ai/fast_lane.ai`, `ai/pit_lane.ai`), the binary
//! `AISpline` file:
//!
//! ```text
//! version >= 7:
//!   i32 version, u32 count, u32 lap time ms, i32 sample count,
//!   count x { f32 x, y, z, f32 length, i32 tag }                (20 B)
//!   u32 payload count,
//!   payloads x { f32 speed m/s, gas, brake, obsolete lat g, radius,
//!                side left, side right, camber, direction,
//!                normal x, y, z, length, forward x, y, z, i32 unused,
//!                f32 grade }                                    (72 B)
//!   [i32 has grid, grid ...]
//! version 3..6 (no payload block): count x { f32 x, y, z, [f32 (v < 5)],
//!   speed, gas, [brake (v >= 6)], lat g, radius, side l, side r,
//!   camber, direction, normal x, y, z, length }
//! ```
//!
//! Positions are AC1 world coordinates (the track kn5's), which evoview uses
//! as they are.

use glam::Vec3;

#[derive(Clone, Debug, Default)]
pub struct AiLine {
    pub version: i32,
    pub points: Vec<Vec3>,
    /// m/s the recording lap went through each point (0 when unknown)
    pub speed: Vec<f32>,
    /// room to the left / right track edge, m (0 when unknown)
    pub sides: Vec<[f32; 2]>,
    pub lap_ms: u32,
}

struct R<'a> {
    b: &'a [u8],
    at: usize,
}

impl R<'_> {
    fn u32(&mut self) -> Option<u32> {
        let v = u32::from_le_bytes(self.b.get(self.at..self.at + 4)?.try_into().ok()?);
        self.at += 4;
        Some(v)
    }
    fn i32(&mut self) -> Option<i32> {
        self.u32().map(|v| v as i32)
    }
    fn f32(&mut self) -> Option<f32> {
        self.u32().map(f32::from_bits)
    }
    fn v3(&mut self) -> Option<Vec3> {
        Some(Vec3::new(self.f32()?, self.f32()?, self.f32()?))
    }
}

pub fn parse(bytes: &[u8]) -> Result<AiLine, String> {
    let mut r = R { b: bytes, at: 0 };
    let short = || "the AI line is cut short".to_string();
    let version = r.i32().ok_or_else(short)?;
    let count = r.u32().ok_or_else(short)? as usize;
    let lap_ms = r.u32().ok_or_else(short)?;
    let mut out = AiLine { version, lap_ms, ..Default::default() };
    if version >= 7 {
        let _samples = r.i32().ok_or_else(short)?;
        if count.saturating_mul(20) > bytes.len() {
            return Err(format!("the AI line says it has {count} points, more than the file holds"));
        }
        for _ in 0..count {
            out.points.push(r.v3().ok_or_else(short)?);
            let _len = r.f32();
            let _tag = r.i32();
        }
        let pc = r.u32().unwrap_or(0) as usize;
        if pc.saturating_mul(72) <= bytes.len() {
            for _ in 0..pc {
                let Some(speed) = r.f32() else { break };
                let (_gas, _brake, _latg, _radius) = (r.f32(), r.f32(), r.f32(), r.f32());
                let (l, rr) = (r.f32().unwrap_or(0.0), r.f32().unwrap_or(0.0));
                for _ in 0..11 {
                    r.f32();
                }
                out.speed.push(speed);
                out.sides.push([l, rr]);
            }
        }
    } else if version >= 3 {
        if count.saturating_mul(28) > bytes.len() {
            return Err(format!("the AI line says it has {count} points, more than the file holds"));
        }
        for _ in 0..count {
            let p = r.v3().ok_or_else(short)?;
            if version < 5 {
                r.f32();
            }
            let speed = r.f32().ok_or_else(short)?;
            r.f32(); // gas
            if version >= 6 {
                r.f32(); // brake
            }
            r.f32(); // lat g
            r.f32(); // radius
            let (l, rr) = (r.f32().ok_or_else(short)?, r.f32().ok_or_else(short)?);
            for _ in 0..6 {
                r.f32(); // camber, direction, normal xyz, length
            }
            out.points.push(p);
            out.speed.push(speed);
            out.sides.push([l, rr]);
        }
    } else if count > 0 {
        return Err(format!("AI line version {version} (older than any shipped track)"));
    }
    if out.speed.len() != out.points.len() {
        out.speed.resize(out.points.len(), 0.0);
        out.sides.resize(out.points.len(), [0.0; 2]);
    }
    Ok(out)
}

/// A line's points thinned to about `step` m apart (the AI line is every
/// ~1 m; evoview's racing-line driver and lap timing want fewer).
pub fn thin(pts: &[Vec3], step: f32) -> Vec<Vec3> {
    thin_ix(pts, step).into_iter().map(|i| pts[i]).collect()
}

/// Which points `thin` keeps.
pub fn thin_ix(pts: &[Vec3], step: f32) -> Vec<usize> {
    let mut out: Vec<usize> = Vec::new();
    for (i, p) in pts.iter().enumerate() {
        if out.last().map_or(true, |&q| pts[q].distance(*p) >= step) {
            out.push(i);
        }
    }
    // a closed lap: the last point is not a near-copy of the first
    if out.len() > 3 && pts[0].distance(pts[*out.last().unwrap()]) < step * 0.5 {
        out.pop();
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v7(points: &[[f32; 3]]) -> Vec<u8> {
        let mut b = Vec::new();
        b.extend(7i32.to_le_bytes());
        b.extend((points.len() as u32).to_le_bytes());
        b.extend(95000u32.to_le_bytes());
        b.extend(0i32.to_le_bytes());
        for (i, p) in points.iter().enumerate() {
            for c in p {
                b.extend(c.to_le_bytes());
            }
            b.extend((i as f32).to_le_bytes());
            b.extend((i as i32).to_le_bytes());
        }
        b.extend((points.len() as u32).to_le_bytes());
        for i in 0..points.len() {
            let mut pay = [0f32; 18];
            pay[0] = 30.0 + i as f32;
            pay[5] = 5.0;
            pay[6] = 6.0;
            for v in pay {
                b.extend(v.to_le_bytes());
            }
        }
        b.extend(0i32.to_le_bytes());
        b
    }

    #[test]
    fn version_7() {
        let l = parse(&v7(&[[0.0, 1.0, 2.0], [3.0, 4.0, 5.0], [6.0, 7.0, 8.0]])).unwrap();
        assert_eq!(l.version, 7);
        assert_eq!(l.lap_ms, 95000);
        assert_eq!(l.points, vec![Vec3::new(0.0, 1.0, 2.0), Vec3::new(3.0, 4.0, 5.0), Vec3::new(6.0, 7.0, 8.0)]);
        assert_eq!(l.speed, vec![30.0, 31.0, 32.0]);
        assert_eq!(l.sides[1], [5.0, 6.0]);
    }

    #[test]
    fn short_and_old() {
        assert!(parse(&[7, 0, 0]).is_err());
        let mut b = v7(&[[0.0; 3]; 2]);
        b[4] = 200; // claims 200 points
        assert!(parse(&b).is_err());
        // an old empty line is fine
        let mut e = Vec::new();
        e.extend(2i32.to_le_bytes());
        e.extend(0u32.to_le_bytes());
        e.extend(0u32.to_le_bytes());
        assert_eq!(parse(&e).unwrap().points.len(), 0);
    }

    #[test]
    fn thinning() {
        let pts: Vec<Vec3> = (0..101).map(|i| Vec3::new(i as f32 * 0.5, 0.0, 0.0)).collect();
        let t = thin(&pts, 2.0);
        assert_eq!(t.len(), 26);
        assert!((t[1].x - 2.0).abs() < 1e-6);
    }
}
