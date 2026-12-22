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
pub mod car;
pub mod driver;
pub mod instruments;
pub mod kn5scene;
pub mod material;
pub mod texture;
pub mod track;

pub mod cardata;
pub mod drive;
pub mod fastlane;
pub mod ini;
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
    // `--ac1-file <ac1 car> <file>`: one of its data files as evoview reads it
    if let Some(car) = flag("--ac1-file") {
        let file = args.iter().position(|a| a == "--ac1-file").and_then(|i| args.get(i + 2)).cloned().unwrap_or_default();
        match cardata::car_folder(&car).ok().and_then(|d| car::data_file(&d, &file)) {
            Some(t) => println!("{t}"),
            None => eprintln!("ac1-file: {car} {file}: not found"),
        }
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

/// An error for a kn5 its author protected (CSP's kn5 encryption: the marker,
/// the tree's end and a format number close the file). Such a file reads
/// without complaint, but its vertices are scrambled: a protected track's
/// collision became 600 million walls and ran out of memory.
pub fn refuse_protected(kn5: &Path) -> Result<(), String> {
    use std::io::{Read, Seek, SeekFrom};
    let tail = (|| {
        let mut f = std::fs::File::open(kn5).ok()?;
        let n = f.metadata().ok()?.len();
        f.seek(SeekFrom::Start(n.saturating_sub(64))).ok()?;
        let mut b = Vec::new();
        f.read_to_end(&mut b).ok()?;
        Some(b)
    })();
    const MARK: &[u8] = b"__AC_SHADERS_PATCH_KN5ENC";
    if tail.is_some_and(|b| b.windows(MARK.len()).any(|w| w == MARK)) {
        let name = kn5.file_name().unwrap_or_default().to_string_lossy();
        return Err(format!("{name} is protected by its author (CSP kn5 encryption), evoview cannot open it"));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn protected_kn5_is_refused() {
        let p = std::env::temp_dir().join(format!("evoview_prot_{}.kn5", std::process::id()));
        std::fs::write(&p, b"sc6969....geometry").unwrap();
        assert!(refuse_protected(&p).is_ok());
        std::fs::write(&p, b"sc6969....__AC_SHADERS_PATCH_KN5ENC_v1__\x01\0\0\0\x01\0\0\0").unwrap();
        assert!(refuse_protected(&p).is_err());
        let _ = std::fs::remove_file(&p);
        // a missing file is someone else's error
        assert!(refuse_protected(&p).is_ok());
    }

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
