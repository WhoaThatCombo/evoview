//! The lamps a car's CSP config lights: `[EMISSIVE_<KIND>_n]` sections of
//! `<car>/extension/ext_config.ini`, or of the install's own file for the car
//! (extension/config/cars). lights.ini knows headlamps and brakes only, and
//! most modded cars leave dummy names in it: of 348 cars with brake lamps in
//! lights.ini, 114 had no such mesh, and 104 of those name them here. The
//! indicators and reversing lamps of an AC1 car are only here.
//!
//! Read: LIGHT, HIGHBEAM, BRAKE, TURNSIGNAL_LEFT / _RIGHT, REVERSE, by mesh,
//! node or `material:` name with `?` wildcards. ⚠ Not read: `{ .. }` filter
//! expressions, [CustomEmissive]'s masks (one mesh for several lamps), LAG,
//! blinking patterns and what follows other inputs.

use super::csp::{color, read, wild, Section};
use std::path::Path;

type Rgb = Option<[f32; 3]>;

/// What a lamp shows, each while its switch is on (AC1 emissive units).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Glow {
    /// the lamps on, the pedal up
    pub light: Rgb,
    pub brake: Rgb,
    pub high: Rgb,
    pub left: Rgb,
    pub right: Rgb,
    pub reverse: Rgb,
}

impl Glow {
    /// `o`'s colours over these.
    pub fn over(&mut self, o: &Glow) {
        for (a, b) in [(&mut self.light, o.light), (&mut self.brake, o.brake), (&mut self.high, o.high),
                       (&mut self.left, o.left), (&mut self.right, o.right), (&mut self.reverse, o.reverse)] {
            if b.is_some() {
                *a = b;
            }
        }
    }

    pub fn dark(&self) -> bool {
        *self == Glow::default()
    }
}

#[derive(Clone, Debug)]
pub struct CspLamp {
    names: Vec<String>,
    materials: Vec<String>,
    pub glow: Glow,
}

impl CspLamp {
    /// By the names of a mesh and the nodes above it, or its material's.
    pub fn takes(&self, nodes: &[String], material: &str) -> bool {
        self.names.iter().any(|p| nodes.iter().any(|n| wild(p, n))) || self.materials.iter().any(|p| wild(p, material))
    }
}

/// The lamps of the car in `dir`.
pub fn lamps(dir: &Path) -> Vec<CspLamp> {
    if crate::envc::var("EVOVIEW_AC1_CSP_LAMPS").is_ok_and(|v| v == "0") {
        return Vec::new();
    }
    let id = dir.file_name().unwrap_or_default().to_string_lossy().into_owned();
    // <install>/content/cars/<car>
    let patch = dir.ancestors().nth(3).unwrap_or(dir).join("extension/config/cars");
    let files = [dir.join("extension/ext_config.ini"), patch.join(format!("{id}.ini")),
                 patch.join(format!("kunos/{id}.ini")), patch.join(format!("loaded/{id}.ini"))];
    let mut s = Vec::new();
    if let Some(p) = files.iter().find(|p| p.is_file()) {
        read(p, &[patch], 0, &mut s);
    }
    s.iter().filter_map(lamp).collect()
}

fn lamp(s: &Section) -> Option<CspLamp> {
    let kind = s.name.to_ascii_uppercase();
    let kind = kind.strip_prefix("EMISSIVE_")?;
    let kind = kind.trim_end_matches(|c: char| c.is_ascii_digit() || c == '.').trim_end_matches('_');
    if !s.active() {
        return None;
    }
    let c = |k: &str| s.get(k).and_then(color).map(|c| c.map(|v| v.max(0.0))).filter(|c| c.iter().any(|v| *v > 0.0));
    let mut glow = Glow::default();
    match kind {
        "LIGHT" => glow.light = c("COLOR"),
        "HIGHBEAM" => glow.high = c("COLOR"),
        "REVERSE" => glow.reverse = c("COLOR"),
        "TURNSIGNAL_LEFT" => glow.left = c("COLOR"),
        "TURNSIGNAL_RIGHT" => glow.right = c("COLOR"),
        "BRAKE" => {
            // an INPUT of its own (hard braking, g-force: a flash) falls back
            // to this under plain braking
            glow.brake = if s.get("INPUT").is_some() { c("FALLBACK_BRAKES_COLOR") } else { c("COLOR") };
            glow.light = c("FALLBACK_HEADLIGHTS_COLOR").or_else(|| c("OFF_COLOR"));
        }
        _ => return None,
    }
    if glow.dark() {
        return None;
    }
    let mut l = CspLamp { names: Vec::new(), materials: Vec::new(), glow };
    let v = s.get("NAME").or_else(|| s.get("MESHES")).filter(|v| !v.contains('{'))?;
    for w in v.split(',').map(|w| w.trim().trim_matches(|c| c == '\'' || c == '"')).filter(|w| !w.is_empty()) {
        match w.split_once(':') {
            Some((k, r)) if k.eq_ignore_ascii_case("material") => l.materials.push(r.trim().into()),
            Some((k, r)) if k.eq_ignore_ascii_case("mesh") => l.names.push(r.trim().into()),
            Some(_) => {}
            None => l.names.push(w.into()),
        }
    }
    (!l.names.is_empty() || !l.materials.is_empty()).then_some(l)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_cars_csp_lamps() {
        let d = std::env::temp_dir().join(format!("evoview_csplamps_{}", std::process::id()));
        std::fs::create_dir_all(d.join("extension")).unwrap();
        std::fs::write(d.join("extension/ext_config.ini"), "\
[EMISSIVE_BRAKE_...]\nNAME=TAIL_04, TAIL_12\nCOLOR=50, 0, 0,5\nOFF_COLOR=8,0,0\n\
[EMISSIVE_BRAKE_...]\nNAME=flash\nCOLOR=9,0,0\nINPUT=G_FORCE\nINPUT_THRESHOLD=0.95\n\
[EMISSIVE_TURNSIGNAL_LEFT_0]\nNAME=material:amber?\nCOLOR=100,30,-20,2 ; amber\n\
[EMISSIVE_REVERSE_0]\nNAME=rev\nCOLOR=10\nACTIVE=0\n\
[EMISSIVE_ABS_0]\nNAME=TAIL_04\nCOLOR=1,1,1\n").unwrap();
        let l = lamps(&d);
        let _ = std::fs::remove_dir_all(&d);
        assert_eq!(l.len(), 2, "{l:?}");
        assert_eq!(l[0].glow, Glow { brake: Some([250.0, 0.0, 0.0]), light: Some([8.0, 0.0, 0.0]), ..Default::default() });
        assert_eq!(l[1].glow.left, Some([200.0, 60.0, 0.0]));
        assert!(l[0].takes(&["mesh7".into(), "tail_12".into()], "x") && !l[0].takes(&["TAIL_1".into()], "TAIL_12"));
        assert!(l[1].takes(&[], "Amber_L") && !l[1].takes(&["amber_l".into()], "red"));
    }
}
