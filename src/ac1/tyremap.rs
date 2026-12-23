//! AC1 tyre -> the closest EVO tyre ("EVO handling": the forces come from
//! EVO's own SCTM model and compound data, never from AC1's tyre model).
//!
//! EVO keeps its compounds as families of sizes under
//! content\cars\common_phsx\tyres\ (eco 1.08, road 1.15, supercar 1.22,
//! hypercar 1.34, racing_slicks 1.47, racing_slicks\historic_formula 1.47,
//! vintage ~1.10, racing_wet, f1_*): one grip model per family, a .tyre per
//! size (its Fz0 scales with the width). An AC1 compound picks
//! 1. the FAMILY, one for both axles, by the friction it holds at the car's
//!    static loads (`mu`: the axles' mean by their weight, x 0.98), as the
//!    car converter does:
//!    - 1.70 and up f1_2004, 1.45 and up (or a tyre named a slick)
//!      racing_slicks, under 1.12 eco, 1.32 road, 1.40 supercar, else
//!      hypercar;
//!    - vintage:   vintage; racing_slicks\historic_formula when mu >= 1.35
//!                 (the 60s / 70s formula cars' "GP67" etc.)
//!    - wet:       racing_wet
//! 2. the SIZE in that family: the least |width - w| + |radius - r|.
//! The chosen .tyre gives its heat, wear, pressure and how grip fades with
//! sliding speed; the AC1 tyre's own grip, peak angle, fall past the peak,
//! size and carcass go in (cardata.rs).
//!
//! EVOVIEW_AC1_TYRE=<part of an EVO .tyre path>: force that compound on
//! both axles (A/B checks).

use crate::proto::{fields, Val};
use std::path::Path;

/// AC1's tyre classes as evoview maps them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class {
    Street,
    Semislick,
    Slick,
    Vintage,
    Wet,
}

impl Class {
    pub fn name(self) -> &'static str {
        match self {
            Class::Street => "street",
            Class::Semislick => "semislick",
            Class::Slick => "slick",
            Class::Vintage => "vintage",
            Class::Wet => "wet",
        }
    }
}

/// An AC1 compound's class from its names and peak grip (DY0).
pub fn ac1_class(name: &str, short: &str, dy0: f32) -> Class {
    let n = name.to_ascii_lowercase();
    let s = short.to_ascii_lowercase();
    if n.contains("wet") || n.contains("rain") || n.contains("inter") || s == "w" {
        Class::Wet
    } else if n.contains("vintage") || s == "v" || n.starts_with("gp6") || n.starts_with("gp7") {
        Class::Vintage
    } else if n.contains("semi") || s == "sm" || n.contains("trofeo") || n.contains("r888") || n.contains("cup2") {
        Class::Semislick
    } else if n.contains("slick") {
        Class::Slick
    } else if n.contains("hard") || n.contains("medium") || n.contains("soft") {
        // a compound named by hardness: a slick by its grip, else a
        // semislick (the drift / street-spec mods' "Medium")
        if dy0 >= 1.45 { Class::Slick } else { Class::Semislick }
    } else if n.contains("street") || n.contains("road") || n.contains("eco") || s == "st" || s == "sv" {
        Class::Street
    } else if dy0 >= 1.5 {
        Class::Slick
    } else if dy0 >= 1.33 {
        Class::Semislick
    } else {
        Class::Street
    }
}

/// The EVO family an AC1 compound of class `c` with peak friction `mu` at
/// its static load maps to (the folder under common_phsx\tyres\).
pub fn family(c: Class, mu: f32) -> &'static str {
    match c {
        Class::Wet => "racing_wet",
        Class::Vintage if mu >= 1.35 => "racing_slicks\\historic_formula",
        Class::Vintage => "vintage",
        // (the car converter's rule: tyres.rs class_of)
        _ if mu >= 1.70 => "f1_2004",
        Class::Slick => "racing_slicks",
        _ if mu >= 1.45 => "racing_slicks",
        _ if mu < 1.12 => "eco",
        _ if mu < 1.32 => "road",
        _ if mu < 1.40 => "supercar",
        _ => "hypercar",
    }
}

/// One EVO compound file.
#[derive(Clone, Debug)]
pub struct EvoTyre {
    /// archive path, lower case, backslashes
    pub path: String,
    /// the folder under common_phsx\tyres\ ("road", "racing_slicks\historic_formula")
    pub family: String,
    pub width: f32,
    pub radius: f32,
    pub dy0: f32,
    pub fz0: f32,
    pub ls_y: f32,
}

impl EvoTyre {
    /// A rain compound: by its family, or by its name in the f1 ones, where
    /// it is as wide and as tall as the slick beside it.
    pub fn rain(&self) -> bool {
        let file = self.path.rsplit('\\').next().unwrap_or("");
        self.family.contains("wet") || file.contains("_wet_") || file.contains("_inter_")
    }

    /// Peak lateral friction at load `fz` (the game's D0 (Fz / Fz0)^(ls - 1)).
    pub fn mu(&self, fz: f32) -> f32 {
        let ls = if self.ls_y > 0.3 && self.ls_y <= 1.2 { self.ls_y } else { 0.85 };
        self.dy0 * (fz.max(50.0) / self.fz0).powf(ls - 1.0)
    }
}

fn sub(d: &[u8], a: usize, b: usize, want: u32) -> Option<(usize, usize)> {
    let mut hit = None;
    fields(d, a, b, |f, v| if f == want && hit.is_none() { hit = v.range() });
    hit
}

fn f32_in(d: &[u8], r: Option<(usize, usize)>, want: u32) -> Option<f32> {
    let (a, b) = r?;
    let mut hit = None;
    fields(d, a, b, |f, v| if f == want { if let Val::F32(x) = v { hit = Some(x) } });
    hit
}

pub const ROOT: &str = "content\\cars\\common_phsx\\tyres\\";

/// The common_phsx tyres (test and variant files left out).
pub fn catalogue(pkg: &crate::pkg::Package) -> Vec<EvoTyre> {
    let mut keys: Vec<&String> = pkg.by_path.keys().filter(|k| k.starts_with(ROOT) && k.ends_with(".tyre")).collect();
    keys.sort();
    let mut out = Vec::new();
    for k in keys {
        let file = k.rsplit('\\').next().unwrap_or("");
        if file.contains("test") || file.contains("ntm") || file.contains("_cup") {
            continue;
        }
        let rel = &k[ROOT.len()..];
        let family = rel.rsplit_once('\\').map_or("", |(f, _)| f).to_string();
        let d = pkg.read(pkg.by_path[k]);
        let n = d.len();
        let geo = sub(&d, 0, n, 3);
        let model = sub(&d, 0, n, 4);
        let dy0 = f32_in(&d, model, 1).unwrap_or(0.0);
        let fz0 = f32_in(&d, model, 5).unwrap_or(0.0);
        if dy0 <= 0.3 || fz0 <= 100.0 {
            continue;
        }
        out.push(EvoTyre {
            path: k.clone(),
            family,
            width: f32_in(&d, geo, 1).unwrap_or(0.0),
            radius: f32_in(&d, geo, 2).unwrap_or(0.0),
            dy0,
            fz0,
            ls_y: f32_in(&d, model, 3).unwrap_or(0.85),
        });
    }
    out
}

/// What an AC1 compound asks for.
#[derive(Clone, Debug)]
pub struct Want {
    pub class: Class,
    pub width: f32,
    pub radius: f32,
    /// AC1 peak friction at the static corner load
    pub mu: f32,
}

/// The best EVO compound for `w` (EVOVIEW_AC1_TYRE forces one), and the
/// family asked for.
pub fn pick<'a>(cat: &'a [EvoTyre], w: &Want) -> Option<&'a EvoTyre> {
    if let Ok(f) = crate::envc::var("EVOVIEW_AC1_TYRE") {
        let f = f.to_ascii_lowercase().replace('/', "\\");
        if let Some(t) = cat.iter().find(|t| t.path.contains(&f)) {
            return Some(t);
        }
        eprintln!("ac1: EVOVIEW_AC1_TYRE={f}: no such EVO tyre; matching instead");
    }
    let fam = family(w.class, w.mu);
    let size = |t: &EvoTyre| (t.width - w.width).abs() + (t.radius - w.radius).abs();
    let best = |list: &mut dyn Iterator<Item = &'a EvoTyre>| list.min_by(|a, b| size(a).partial_cmp(&size(b)).unwrap_or(std::cmp::Ordering::Equal));
    // the family (an F1 family: its medium compound)
    let in_fam = |t: &&EvoTyre| t.family == fam && (fam.contains("wet") || !t.rain()) && (!fam.starts_with("f1_202") || t.path.contains("_med_"));
    best(&mut cat.iter().filter(in_fam))
        // a family this install lacks: the nearest grip of any dry family
        .or_else(|| best(&mut cat.iter().filter(|t| !t.rain())))
}

/// `--ac1-tyres`: the EVO catalogue as the matcher sees it.
pub fn print_catalogue(pkg_path: &Path) {
    let Ok(p) = crate::pkg::Package::open_filtered(pkg_path, &[ROOT]) else {
        eprintln!("ac1: cannot open {}", pkg_path.display());
        return;
    };
    let cat = catalogue(&p);
    println!("{} EVO tyre file(s):", cat.len());
    for t in &cat {
        println!("  {:32} w {:.3} r {:.3} dy0 {:.3} fz0 {:5.0} ls {:.3}  {}", t.family, t.width, t.radius, t.dy0, t.fz0, t.ls_y, t.path);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn evo(family: &str, file: &str, w: f32, r: f32, dy0: f32) -> EvoTyre {
        EvoTyre { path: format!("{ROOT}{family}\\{file}"), family: family.into(), width: w, radius: r, dy0, fz0: 3000.0, ls_y: 0.85 }
    }

    #[test]
    fn classes_and_families() {
        assert_eq!(ac1_class("Street", "ST", 1.25), Class::Street);
        assert_eq!(ac1_class("Street90S", "SV", 1.22), Class::Street);
        assert_eq!(ac1_class("Semislicks", "SM", 1.31), Class::Semislick);
        assert_eq!(ac1_class("Slick Soft", "S", 1.67), Class::Slick);
        assert_eq!(ac1_class("Slicks", "H", 1.57), Class::Slick);
        assert_eq!(ac1_class("GP67", "V", 1.45), Class::Vintage);
        assert_eq!(ac1_class("Wet", "W", 1.4), Class::Wet);
        assert_eq!(ac1_class("Michelin Pilot", "MP", 1.20), Class::Street);
        assert_eq!(ac1_class("Medium", "M", 1.37), Class::Semislick);
        assert_eq!(ac1_class("Medium", "M", 1.62), Class::Slick);
        assert_eq!(family(Class::Street, 1.10), "eco");
        assert_eq!(family(Class::Street, 1.23), "road");
        assert_eq!(family(Class::Semislick, 1.35), "supercar");
        assert_eq!(family(Class::Slick, 1.65), "racing_slicks");
        assert_eq!(family(Class::Slick, 1.95), "f1_2004");
        assert_eq!(family(Class::Vintage, 1.45), "racing_slicks\\historic_formula");
    }

    #[test]
    fn picks_family_then_size() {
        let cat = vec![
            evo("road", "road_205.tyre", 0.205, 0.31, 1.15),
            evo("road", "road_305.tyre", 0.305, 0.34, 1.15),
            evo("supercar", "sc_205.tyre", 0.205, 0.31, 1.22),
            evo("racing_slicks", "slick_300.tyre", 0.30, 0.34, 1.47),
            evo("racing_slicks", "slick_200.tyre", 0.20, 0.30, 1.47),
            evo("hypercar", "hc_225.tyre", 0.225, 0.31, 1.34),
            evo("racing_wet", "wet_300.tyre", 0.30, 0.34, 1.40),
        ];
        let mx5 = Want { class: Class::Street, width: 0.205, radius: 0.308, mu: 1.23 };
        assert_eq!(pick(&cat, &mx5).unwrap().path, format!("{ROOT}road\\road_205.tyre"));
        let gt3 = Want { class: Class::Slick, width: 0.31, radius: 0.355, mu: 1.67 };
        assert_eq!(pick(&cat, &gt3).unwrap().path, format!("{ROOT}racing_slicks\\slick_300.tyre"));
        let semi = Want { class: Class::Semislick, width: 0.205, radius: 0.308, mu: 1.42 };
        assert_eq!(pick(&cat, &semi).unwrap().path, format!("{ROOT}hypercar\\hc_225.tyre"));
        // no vintage family here: the nearest dry size of any family
        let v = Want { class: Class::Vintage, width: 0.20, radius: 0.30, mu: 1.1 };
        assert!(!pick(&cat, &v).unwrap().path.contains("wet"));
    }
}
