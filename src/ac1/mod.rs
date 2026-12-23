//! Assetto Corsa (2014) content, read as it is - no conversion step.
//!
//! An AC1 car or track is named `ac1:<folder>` wherever evoview takes a car
//! or a track (`--drive-car ac1:ks_mazda_mx5_nd`, `--track
//! ac1:ks_nordschleife/nordschleife`: a track's layout after a slash). The
//! files are read with the vendored rustyac-content crate (kn5 models,
//! data.acd, models.ini); evoview's own renderer draws them and its EVO
//! handling drives them.
//!
//! Layout of this module (who owns what):
//! - `mod.rs` (this file): the install, the `ac1:` names.
//! - visuals: kn5 -> evoview scene (meshes, node transforms, materials,
//!   textures) for cars and tracks.
//! - physics: data.acd -> evoview's car model (EVO handling); a track's
//!   collision, surfaces, spawn points, pits, racing line.

use std::path::{Path, PathBuf};

// visuals (kn5 -> evoview scene)
pub mod aero;
pub mod ai;
pub mod car;
pub mod csp;
pub mod csplamps;
pub mod driver;
pub mod flames;
pub mod instruments;
pub mod jpeg;
pub mod kn5dec;
pub mod kn5scene;
pub mod material;
pub mod texture;
pub mod track;

pub mod cardata;
pub mod drive;
pub mod fastlane;
pub mod hybrid;
pub mod ini;
pub mod makeline;
pub mod sweep;
pub mod tc2;
pub mod trackdata;
pub mod tyremap;

/// The physics side's command-line checks (no window, no GPU):
/// `--ac1-tyres` lists the EVO tyre catalogue the AC1 tyres are matched
/// against; `--ac1-check <ac1 car>` prints the car as evoview's physics
/// sees it; `--ac1-track <ac1 track>` its ground, spawn, timing and line.
/// True when one ran.
pub fn diag(pkg: &Path, args: &[String], flag: &dyn Fn(&str) -> Option<String>) -> bool {
    if args.iter().any(|a| a == "--ac1-tyres") {
        tyremap::print_catalogue(pkg);
        return true;
    }
    if let Some(car) = flag("--ac1-check") {
        cardata::print_check(pkg, &car);
        return true;
    }
    // `--ac1-sweep [part of a name...]`: the library driven on a flat pad
    if let Some(i) = args.iter().position(|a| a == "--ac1-sweep") {
        sweep::run(pkg, &args[i + 1..]);
        return true;
    }
    // `--ac1-file <ac1 car> <file>`: one of its data files as evoview reads it;
    // a `*` for the car: that file (or files) of them all
    if let Some(car) = flag("--ac1-file") {
        let i = args.iter().position(|a| a == "--ac1-file").unwrap_or(0);
        // `--ac1-file "*" <file>...`: every car's, each after a line `### <car> <file>`
        if car == "*" {
            let dir = install().map(|r| r.join("content").join("cars")).unwrap_or_default();
            for d in std::fs::read_dir(dir).into_iter().flatten().flatten().map(|e| e.path()).filter(|p| p.is_dir()) {
                let Ok(f) = cardata::Files::open(&d) else { continue };
                for n in args.iter().skip(i + 2) {
                    if let Some(t) = f.get(n) {
                        println!("### {} {n}\n{}", d.file_name().unwrap_or_default().to_string_lossy(), String::from_utf8_lossy(t));
                    }
                }
            }
            return true;
        }
        let file = args.get(i + 2).cloned().unwrap_or_default();
        match cardata::car_folder(&car).ok().and_then(|d| car::data_file(&d, &file)) {
            Some(t) => println!("{t}"),
            None => eprintln!("ac1-file: {car} {file}: not found"),
        }
        return true;
    }
    // `--ac1-lamps [part of a name...]`: which lamps of the cars are found
    if let Some(i) = args.iter().position(|a| a == "--ac1-lamps") {
        car::lamp_check(&args[i + 1..]);
        return true;
    }
    if let Some(track) = flag("--ac1-probe") {
        let i = args.iter().position(|a| a == "--ac1-probe").unwrap_or(0);
        let f = |k: usize| args.get(i + k).and_then(|v| v.parse::<f32>().ok()).unwrap_or(0.0);
        track::probe(track.strip_prefix(PREFIX).unwrap_or(&track), f(2), f(3));
        return true;
    }
    if let Some(track) = flag("--ac1-track") {
        trackdata::print_check(&track);
        return true;
    }
    false
}

/// The prefix that marks an AC1 car or track name.
pub const PREFIX: &str = "ac1:";

/// An AC1 name's folder (and a track's layout): `ac1:ks_nordschleife/nordschleife`
/// -> ("ks_nordschleife", Some("nordschleife")). None when `name` is not an
/// AC1 name or its folder part is not a plain folder name.
pub fn parse(name: &str) -> Option<(String, Option<String>)> {
    let rest = name.strip_prefix(PREFIX)?;
    let (folder, layout) = match rest.split_once(['/', '\\']) {
        Some((f, l)) => (f, Some(l)),
        None => (rest, None),
    };
    let ok = |s: &str| !s.is_empty() && s != "." && s != ".." && !s.contains([':', '/', '\\', '\0']);
    if !ok(folder) || layout.map_or(false, |l| !ok(l)) {
        return None;
    }
    Some((folder.to_string(), layout.map(str::to_string)))
}

/// Whether `name` names AC1 content.
pub fn is_ac1(name: &str) -> bool {
    name.starts_with(PREFIX)
}

/// The Assetto Corsa install: EVOVIEW_AC1_ROOT, else the usual Steam
/// folders and every Steam library listed in libraryfolders.vdf.
pub fn install() -> Option<PathBuf> {
    if let Some(p) = crate::envc::var("EVOVIEW_AC1_ROOT").ok().filter(|v| !v.is_empty()) {
        let p = PathBuf::from(p);
        return p.join("content").is_dir().then_some(p);
    }
    let steam = [r"C:\Program Files (x86)\Steam", r"C:\Program Files\Steam"];
    let mut libs: Vec<PathBuf> = steam.iter().map(PathBuf::from).collect();
    for s in steam {
        if let Ok(t) = std::fs::read_to_string(Path::new(s).join(r"steamapps\libraryfolders.vdf")) {
            for line in t.lines() {
                let l = line.trim();
                if let Some(v) = l.strip_prefix("\"path\"") {
                    let v = v.trim().trim_matches('"').replace("\\\\", "\\");
                    libs.push(PathBuf::from(v));
                }
            }
        }
    }
    libs.into_iter()
        .map(|l| l.join(r"steamapps\common\assettocorsa"))
        .find(|p| p.join("content").is_dir())
}

/// `content/cars/<folder>` of the install.
pub fn car_dir(folder: &str) -> Option<PathBuf> {
    let d = install()?.join("content").join("cars").join(folder);
    d.is_dir().then_some(d)
}

/// `content/tracks/<folder>` of the install.
pub fn track_dir(folder: &str) -> Option<PathBuf> {
    let d = install()?.join("content").join("tracks").join(folder);
    d.is_dir().then_some(d)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names() {
        assert_eq!(parse("ac1:ks_mazda_mx5_nd"), Some(("ks_mazda_mx5_nd".into(), None)));
        assert_eq!(parse("ac1:ks_nordschleife/nordschleife"), Some(("ks_nordschleife".into(), Some("nordschleife".into()))));
        assert_eq!(parse("ks_mazda_mx5_nd"), None);
        assert_eq!(parse("ac1:../x"), None);
        assert_eq!(parse("ac1:a/.."), None);
        assert_eq!(parse("ac1:"), None);
    }
}
