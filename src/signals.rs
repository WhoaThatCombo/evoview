//! What the game does with a track's props and lamps once a session runs,
//! and the track's files do not say: the flags and signals of the race
//! control, and which colour each copy of a prop takes.
//!
//! A `MarshalData` actor (f137 of an ActorData) is a post of the race
//! control: a marshal with a flag, a light panel, the light at the pit exit.
//! It has a mesh, and the panels name the lamps that shine with them. All of
//! them are dark until a flag is out; the pit exit is green.

use crate::asset::MaterialEntry;
use crate::proto::{fields, Val};
use std::collections::HashSet;

/// The colours of the `Semaphore` shader's LEDs (ColorLed*, 041c8c30), as the
/// stock signals have them (the lamps beside them: GREEN_LAMP).
const GREEN: [f32; 3] = [0.0, 1.0, 0.8714];
const RED: [f32; 3] = [1.0, 0.0, 0.0];
/// The colour of the lamp beside a green one, off a captured frame of Imola at
/// night. ⚠ It shines as strongly as its file says, 2.5 there: by two pictures
/// it was taken for 160, and flooded the pit exit.
const GREEN_LAMP: [f32; 3] = [0.0, 1.0, 0.9412];

/// The pit exit is closed, as the game has it in a race (its pictures of one at
/// Imola): with opponents, or by EVOVIEW_PIT_LIGHT=red / green.
fn pit_red() -> bool {
    static RED: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *RED.get_or_init(|| match crate::envc::var("EVOVIEW_PIT_LIGHT") {
        Ok(v) => v == "red",
        Err(_) => {
            let ai = std::env::args().skip_while(|a| a != "--ai").nth(1).and_then(|n| n.parse::<usize>().ok());
            ai.unwrap_or_else(crate::race::env_count) > 0
        }
    })
}

/// Whether a vertex of the pit exit's signal is of the lamp that is on: the
/// `Semaphore` shader (03bcc170) tells its lamps by the vertex colour, red r,
/// green g, yellow b. ⚠ All of them lit made three lamps of one.
pub fn pit_lamp(c: [f32; 4]) -> bool {
    c[if pit_red() { 0 } else { 1 }] > 0.0
}

/// A `Semaphore` material as its shader reads it: the names without a layer
/// (the Base_* ones beside them are the editor's), and lit by the race
/// control alone - `lit`: the pit exit's, else dark. ⚠ Drawn as authored the
/// start lights of Spa were 24 white discs, those of Brands Hatch red.
pub fn plain(e: &mut MaterialEntry, lit: bool) {
    let own = |k: &str| !["Base_", "Red_", "Green_", "Blue_", "Detail_", "Splatmap_", "Vertex_", "Pigment_", "Modulation_Base",
        "Modulation_Red", "Modulation_Green", "Modulation_Blue"].iter().any(|p| k.starts_with(p));
    e.params.retain(|k, _| own(k));
    e.colors.retain(|k, _| own(k));
    let has = |n: &str| e.params.get(n).map_or(false, |v| *v > 0.5);
    let keep: Vec<&str> = [("HasBaseColorMap", "txDiffuse"), ("HasNormalMap", "NormalMap"), ("HasRoughnessMap", "RoughnessMap"),
        ("HasEmissiveMap", "EmissiveMap"), ("HasMetalnessMap", "MetalnessMap")].iter().filter(|(f, _)| has(f)).map(|(_, s)| *s).collect();
    e.slots.retain(|k, _| keep.contains(&k.as_str()));
    // (none given is black)
    e.colors.entry("Basecolor".into()).or_insert_with(|| vec![0.0, 0.0, 0.0, 1.0]);
    if lit {
        let (name, c) = if pit_red() { ("ColorLedRed", RED) } else { ("ColorLedGreen", GREEN) };
        let c = e.colors.get(name).cloned().unwrap_or_else(|| c.to_vec());
        e.colors.insert("EmissiveColor".into(), c);
    }
}

/// The lamps of the race control, over all the scenes of a track.
#[derive(Default)]
pub struct Lamps {
    /// lamps a panel or a semaphore names, by their actors' guids
    panel: HashSet<u64>,
    /// those of the pit exit
    pit: HashSet<u64>,
    /// where the pit exit's posts stand
    pit_at: Vec<glam::Vec3>,
    /// the meshes of those at the origin (their vertices have the place)
    pit_mesh: Vec<String>,
}

impl Lamps {
    /// Notes the lamps the marshals' posts of one scene file name.
    pub fn scan(&mut self, d: &[u8]) {
        each_post(d, |post, at| {
            fields(d, post.0, post.1, |f, v| {
                // f11 Digital, f12 Pitlane: { repeated fixed64 volumetric_light_guids = 2 }
                let (11 | 12, Some((s, e))) = (f, v.range()) else { return };
                if f == 12 && at != glam::Vec3::ZERO {
                    self.pit_at.push(at);
                } else if f == 12 {
                    fields(d, post.0, post.1, |g, w| if let (5, Val::Bytes(a, b)) = (g, w) {
                        self.pit_mesh.push(String::from_utf8_lossy(&d[a..b]).replace('\\', "/"));
                    });
                }
                let set = if f == 12 { &mut self.pit } else { &mut self.panel };
                fields(d, s, e, |g, w| match (g, w) {
                    (2, Val::F64(x)) => { set.insert(x.to_bits()); }
                    (2, Val::Bytes(a, b)) => set.extend(d[a..b].chunks_exact(8).map(|c| u64::from_le_bytes(c.try_into().unwrap()))),
                    _ => {}
                });
            });
        });
    }

    /// Looks up where the posts at the origin stand, once all is scanned.
    pub fn place(&mut self, mut mesh: impl FnMut(&str) -> Option<glam::Vec3>) {
        for m in std::mem::take(&mut self.pit_mesh) {
            self.pit_at.extend(mesh(&m));
        }
    }

    /// The colour the lamp of this actor has: its own (None for a lamp that is
    /// off). `at` its place in its scene file, `tagged`: starting_lights or
    /// gameplay_light. ⚠ A post in a container names its lamp by a number made
    /// of the container's and the lamp's, how is unknown (Spa, Suzuka's west
    /// circuit): there it is the coloured one within 3 m.
    pub fn colour(&self, guid: [u64; 2], at: glam::Vec3, tagged: bool, own: [f32; 3]) -> Option<[f32; 3]> {
        let near = || own[1] < 0.1 && self.pit_at.iter().any(|p| p.distance(at) < 3.0);
        if guid.iter().any(|g| self.pit.contains(g)) || near() {
            Some(if pit_red() { RED } else { GREEN_LAMP })
        } else if tagged || guid.iter().any(|g| self.panel.contains(g)) {
            None
        } else {
            Some(own)
        }
    }
}

/// The MarshalData of every actor of a scene file, and where it stands.
fn each_post(d: &[u8], mut f: impl FnMut((usize, usize), glam::Vec3)) {
    fields(d, 0, d.len(), |a, v| {
        let (2, Some((s, e))) = (a, v.range()) else { return };
        let (mut post, mut at) = (None, [0.0; 3]);
        fields(d, s, e, |b, w| match (b, w.range()) {
            (4, Some((s, e))) => at = crate::load::parse_transform(d, s, e).0,
            (50, Some((s, e))) => fields(d, s, e, |c, x| if let (137, Some(r)) = (c, x.range()) { post = Some(r) }),
            _ => {}
        });
        if let Some(r) = post {
            f(r, at.into());
        }
    });
}

/// Whether an actor's tag says its lamp is a signal's.
pub fn is_signal_tag(tag: &[u8]) -> bool {
    tag == b"starting_lights" || tag == b"gameplay_light"
}

/// The number the game gives each copy of a prop, modulo 24: its colour
/// variant is that modulo 8 (Pigment_ColorVar0..7), the channel of its colour
/// mask - which garment of a spectator has the colour - modulo 3. The client's
/// own (0x141e9f910 and 0x141e9cda0 of 20260907, 0x1420dc460 of 20261209): the
/// copies in the order of `curve` over the box round them all, equal ones as
/// the file has them; 8192 of them and 128 groups to a buffer, which starts at
/// a multiple of 128 of the frame's (seen in a capture) with a header and one
/// entry per 64 copies. ⚠ Which multiple goes by the order the meshes came off
/// the disk: taken as 0, so the mask's channel may be another.
/// (All 39 123 copies of the 126 sets of Imola that were tried have the number
/// of the captured frame.) `at` the copies' matrices, `lo` / `hi` the
/// box the mesh's file states (load.rs read_box).
pub fn numbers(at: &[[f32; 16]], lo: [f32; 3], hi: [f32; 3]) -> Vec<u8> {
    let (mut a, mut b) = ([f32::MAX; 2], [f32::MIN; 2]);
    for m in at {
        for (k, ax) in [0usize, 2].into_iter().enumerate() {
            let (mut mn, mut mx) = (m[12 + ax], m[12 + ax]);
            for i in 0..3 {
                let (p, q) = (m[i * 4 + ax] * lo[i], m[i * 4 + ax] * hi[i]);
                mn += p.min(q);
                mx += p.max(q);
            }
            a[k] = a[k].min(mn);
            b[k] = b[k].max(mx);
        }
    }
    let q = |v: f32, k: usize| (v - a[k]) / (b[k] - a[k]).max(1e-6);
    let mut order: Vec<(f32, u32)> = at.iter().enumerate().map(|(i, m)| (curve(q(m[12], 0), q(m[14], 1), 16), i as u32)).collect();
    order.sort_unstable_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    let mut out = vec![0u8; at.len()];
    for part in order.chunks(8192) {
        let head = 1 + part.len().div_ceil(64);
        for (r, (_, i)) in part.iter().enumerate() {
            out[*i as usize] = ((head + r) % 24) as u8;
        }
    }
    out
}

/// The place of (x, y), 0..1 each, along a Hilbert curve of `n` steps, 0..1.
/// ⚠ In single precision as the game adds it up: over a crowd that lines two
/// kilometres of a track people half a metre apart come out the same.
fn curve(x: f32, y: f32, n: u32) -> f32 {
    if n == 0 {
        return 0.0;
    }
    let (x, y, at) = match (x < 0.5, y < 0.5) {
        (true, true) => (y + y, x + x, 0.0),
        (true, false) => (x + x, (y - 0.5) + (y - 0.5), 0.25),
        (false, false) => ((x - 0.5) + (x - 0.5), (y - 0.5) + (y - 0.5), 0.5),
        (false, true) => ((0.5 - y) + (0.5 - y), (1.0 - x) + (1.0 - x), 0.75),
    };
    curve(x, y, n - 1) * 0.25 + at
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 50 columns at Imola (x, z, yaw) and their numbers in a frame's buffer.
    #[test]
    fn copies_are_numbered_along_the_curve() {
        let cols: [(f32, f32, f32); 50] = [
            (-312.57, -28.35, -31.3), (-310.71, -27.22, 55.0), (-309.53, -28.91, 58.7), (-308.39, -30.77, 58.7), (-307.25, -32.64, 58.7),
            (-306.11, -34.51, 58.7), (-304.98, -36.38, 58.6), (-303.84, -38.25, 58.9), (-302.71, -40.12, 58.9), (-301.58, -41.99, 58.9),
            (-300.45, -43.87, 58.9), (-299.32, -45.74, 58.9), (-298.20, -47.61, 59.1), (-297.07, -49.49, 59.2), (-295.95, -51.37, 59.2),
            (-294.84, -53.25, 59.2), (-293.72, -55.13, 59.7), (-292.61, -57.02, 59.7), (-291.51, -58.90, 59.7), (-290.41, -60.79, 59.7),
            (-289.31, -62.68, 59.7), (-288.20, -64.57, 59.7), (-287.10, -66.46, 59.7), (-286.00, -68.35, 59.7), (-284.89, -70.24, 59.7),
            (-283.79, -72.12, 59.7), (-282.69, -74.01, 60.0), (-281.60, -75.91, 60.0), (-280.50, -77.80, 60.0), (-279.41, -79.69, 60.0),
            (-278.32, -81.59, 59.9), (-277.22, -83.48, 60.2), (-276.13, -85.38, 62.6), (-275.13, -87.32, 62.1), (-274.10, -89.25, 66.9),
            (-273.25, -91.26, 74.7), (-272.67, -93.37, 74.3), (-272.08, -95.48, 74.3), (-271.49, -97.59, 74.3), (-270.89, -99.69, 75.3),
            (-270.34, -101.81, 75.2), (-269.78, -103.92, 75.2), (-269.23, -106.04, 75.2), (-268.67, -108.15, 75.2), (-268.11, -110.27, 75.2),
            (-267.55, -112.38, 75.2), (-266.99, -114.50, 75.2), (-266.43, -116.61, 75.2), (-265.87, -118.72, 75.2), (-265.31, -120.84, 75.2),
        ];
        let want = [2, 3, 5, 4, 6, 9, 8, 7, 11, 10, 15, 12, 13, 14, 21, 22, 19, 20, 18, 17, 16, 23, 24, 25, 26, 27, 28, 40, 39, 36, 38, 37, 35, 34, 33, 29, 32, 30, 31, 41, 46, 45, 44, 43, 42, 49, 48, 47, 50, 51];
        let at: Vec<[f32; 16]> = cols.iter().map(|&(x, z, a)| crate::load::trs([x, 0.0, z], [0.0, a, 0.0], [1.0; 3]).to_cols_array()).collect();
        let got = numbers(&at, [0.0, -3.07, -0.336], [2.179, 0.0, 0.0]);
        // (the places are rounded to a centimetre here)
        let wrong = got.iter().zip(want).filter(|(g, w)| **g as usize != w % 24).count();
        assert!(wrong <= 4, "{wrong} of 50: {got:?}");
    }

    #[test]
    fn copies_at_one_place_are_numbered_as_the_file_has_them() {
        let at = |x: f32| crate::load::trs([x, 0.0, x], [0.0; 3], [1.0; 3]).to_cols_array();
        let b = ([-0.3, 0.0, -0.3], [0.3, 1.8, 0.3]);
        // (a header and one group: the first is number 2)
        assert_eq!(numbers(&[at(9.0), at(1.0), at(5.0), at(5.0), at(7.0)], b.0, b.1), [6, 2, 3, 4, 5]);
        // past 8192 copies the next buffer starts, with a header of its own
        let row: Vec<[f32; 16]> = (0..8194).map(|i| at(i as f32)).collect();
        let n = numbers(&row, b.0, b.1);
        assert_eq!([n[0], n[8191], n[8192], n[8193]], [((1 + 128) % 24) as u8, ((1 + 128 + 8191) % 24) as u8, 2, 3]);
        // what is less than a few parts in ten million of the box apart is one place
        assert_eq!(curve(0.7, 0.3, 16), curve(0.7 + 1e-8, 0.3, 16));
    }

    #[test]
    fn a_signal_is_dark_until_the_race_control_says_so() {
        let mut e = MaterialEntry { shader: Some("Semaphore".into()), ..Default::default() };
        for (k, v) in [("Base_EmissiveIntensity", 75.0), ("EmissiveIntensity", 2.0), ("HasBaseColorMap", 1.0)] {
            e.params.insert(k.into(), v);
        }
        e.colors.insert("Base_EmissiveColor".into(), vec![1.0; 4]);
        e.colors.insert("ColorLedGreen".into(), vec![0.0, 1.0, 0.5, 0.0]);
        e.slots.insert("txDiffuse".into(), 1);
        e.slots.insert("Base_BaseColorMap".into(), 2);
        let mut lit = e.clone();
        plain(&mut e, false);
        assert_eq!(e.color(&["Base_EmissiveColor", "EmissiveColor"], [0.0; 4]), [0.0; 4]);
        assert_eq!(e.slot(&["Base_BaseColorMap", "txDiffuse"]), Some(1));
        assert_eq!(e.color(&["Base_Basecolor", "Basecolor"], [1.0; 4])[..3], [0.0; 3]);
        plain(&mut lit, true);
        assert_eq!(lit.color(&["EmissiveColor"], [0.0; 4])[..3], [0.0, 1.0, 0.5]);
        let mut l = Lamps::default();
        l.panel.insert(7);
        l.pit.insert(8);
        l.pit_at.push(glam::Vec3::X);
        let far = glam::Vec3::Y * 9.0;
        assert_eq!(l.colour([7, 0], far, false, [1.0; 3]), None);
        assert_eq!(l.colour([3, 8], far, true, [1.0; 3]), Some(GREEN_LAMP));
        assert_eq!(l.colour([9, 0], far, true, [1.0; 3]), None);
        assert_eq!(l.colour([9, 0], far, false, [1.0, 0.5, 0.2]), Some([1.0, 0.5, 0.2]));
        assert_eq!(l.colour([9, 0], glam::Vec3::ZERO, false, [0.7, 0.0, 1.0]), Some(GREEN_LAMP));
        assert_eq!(l.colour([9, 0], glam::Vec3::ZERO, false, [1.0, 0.5, 0.2]), Some([1.0, 0.5, 0.2]));
    }
}
