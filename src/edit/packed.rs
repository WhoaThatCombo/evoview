//! A map as one file, `.acemap`, for somebody else to look at or go on with.
//!
//! It is an ordinary zip: `map.json`, the ground, the map's picture and the
//! map maker's own shapes (`assets/`). Nothing else goes in: no backups, no
//! built track, nothing of the game's files, no path of the PC it was made
//! on, nothing a camera wrote into a picture. What comes in is a stranger's
//! file: only those names are taken, in a folder of their own, and only as
//! much of it as a map can be.

use super::project::{self, State};
use super::Core;
use flate2::{read::DeflateDecoder, write::DeflateEncoder, Compression, Crc};
use serde_json::{json, Value};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};

pub const EXT: &str = "acemap";
/// what a shape can be made of
const ASSETS: &[&str] = &["obj", "mtl", "glb", "gltf", "bin", "png", "jpg", "jpeg", "tga"];
const MOST_FILES: usize = 4000;
const MOST_ONE: u64 = 300 << 20;
const MOST_ALL: u64 = 1 << 30;
const MOST_JSON: u64 = 64 << 20;

// ---------------------------------------------------------------- the zip --

fn zip(files: &[(String, Vec<u8>)]) -> Result<Vec<u8>, String> {
    let (mut out, mut dir) = (Vec::new(), Vec::new());
    for (name, b) in files {
        let mut crc = Crc::new();
        crc.update(b);
        let mut z = DeflateEncoder::new(Vec::new(), Compression::new(6));
        let c = z.write_all(b).and_then(|_| z.finish()).map_err(|e| e.to_string())?;
        let at = u32::try_from(out.len()).ok().filter(|_| b.len() < u32::MAX as usize).ok_or("The map is too big for one file")?;
        // (no date: the same map makes the same file. Bit 11: names are UTF-8)
        let mut head = Vec::new();
        for v in [20u16, 0x800, 8, 0, 0x21] { head.extend(v.to_le_bytes()) }
        for v in [crc.sum(), c.len() as u32, b.len() as u32] { head.extend(v.to_le_bytes()) }
        head.extend((name.len() as u16).to_le_bytes());
        head.extend(0u16.to_le_bytes());
        out.extend(b"PK\x03\x04");
        out.extend(&head);
        out.extend(name.as_bytes());
        out.extend(&c);
        dir.extend(b"PK\x01\x02");
        dir.extend(20u16.to_le_bytes());
        dir.extend(&head);
        dir.extend([0u8; 10]);
        dir.extend(at.to_le_bytes());
        dir.extend(name.as_bytes());
    }
    let at = u32::try_from(out.len()).map_err(|_| "The map is too big for one file")?;
    let n = files.len() as u16;
    let long = dir.len() as u32;
    out.extend(dir);
    out.extend(b"PK\x05\x06\0\0\0\0");
    out.extend(n.to_le_bytes());
    out.extend(n.to_le_bytes());
    out.extend(long.to_le_bytes());
    out.extend(at.to_le_bytes());
    out.extend(0u16.to_le_bytes());
    Ok(out)
}

struct Entry {
    name: String,
    packed: bool,
    crc: u32,
    size: u64,
    at: usize,
    long: usize,
}

fn list(b: &[u8]) -> Result<Vec<Entry>, String> {
    let odd = || "This is no map file, or it is damaged".to_string();
    let u16_at = |i: usize| b.get(i..i + 2).map(|x| u16::from_le_bytes([x[0], x[1]]) as usize).ok_or_else(odd);
    let u32_at = |i: usize| b.get(i..i + 4).map(|x| u32::from_le_bytes([x[0], x[1], x[2], x[3]]) as usize).ok_or_else(odd);
    let end = (b.len().saturating_sub(66_000)..b.len().saturating_sub(21)).rev().find(|i| b[*i..].starts_with(b"PK\x05\x06")).ok_or_else(odd)?;
    let (n, mut i) = (u16_at(end + 10)?, u32_at(end + 16)?);
    if n > MOST_FILES {
        return Err("There are too many files in it for a map".into());
    }
    let mut out = Vec::new();
    for _ in 0..n {
        if !b.get(i..).is_some_and(|x| x.starts_with(b"PK\x01\x02")) {
            return Err(odd());
        }
        let (how, name_len) = (u16_at(i + 10)?, u16_at(i + 28)?);
        let name = std::str::from_utf8(b.get(i + 46..i + 46 + name_len).ok_or_else(odd)?).map_err(|_| odd())?.replace('\\', "/");
        let head = u32_at(i + 42)?;
        let at = head.checked_add(30 + u16_at(head + 26)? + u16_at(head + 28)?).ok_or_else(odd)?;
        let long = u32_at(i + 20)?;
        if (how == 0 || how == 8) && at.checked_add(long).is_some_and(|e| e <= b.len()) {
            out.push(Entry { name, packed: how == 8, crc: u32_at(i + 16)? as u32, size: u32_at(i + 24)? as u64, at, long });
        }
        i += 46 + name_len + u16_at(i + 30)? + u16_at(i + 32)?;
    }
    Ok(out)
}

fn unzip(b: &[u8], e: &Entry, most: u64) -> Result<Vec<u8>, String> {
    let bad = || format!("{} in it is damaged", e.name);
    let raw = &b[e.at..e.at + e.long];
    let mut out = Vec::new();
    // (never more than it may be, whatever it says of itself)
    let most = most.min(e.size.saturating_add(1));
    if e.packed { DeflateDecoder::new(raw).take(most).read_to_end(&mut out) } else { raw.take(most).read_to_end(&mut out) }.map_err(|_| bad())?;
    let mut c = Crc::new();
    c.update(&out);
    if out.len() as u64 != e.size || c.sum() != e.crc {
        return Err(bad());
    }
    Ok(out)
}

/// A name a map file may have, as it is written here.
fn wanted(name: &str) -> Option<&str> {
    if matches!(name, "map.json" | "terrain.f32" | "terrain.u8" | "preview.png") {
        return Some(name);
    }
    let rest = name.strip_prefix("assets/")?;
    let ext = rest.rsplit_once('.')?.1.to_lowercase();
    let fine = |p: &str| {
        let stem = p.split('.').next().unwrap_or("").trim().to_lowercase();
        // (names Windows keeps for itself)
        let own = matches!(stem.as_str(), "con" | "prn" | "aux" | "nul") || (stem.len() == 4 && (stem.starts_with("com") || stem.starts_with("lpt")));
        !p.is_empty() && p.len() < 120 && !own && !p.starts_with([' ', '.']) && !p.ends_with([' ', '.']) && !p.contains(|c: char| c.is_control() || r#"<>:"|?*\"#.contains(c))
    };
    (ASSETS.contains(&ext.as_str()) && rest.split('/').count() <= 4 && rest.split('/').all(fine)).then_some(name)
}

// ----------------------------------------------------- nothing of this PC --

/// `s` without a path of somebody's PC in it, if there is one: from where it
/// begins to the last folder in it.
fn homely(s: &str) -> Option<String> {
    let b = s.as_bytes();
    let slash = |i: usize| matches!(b.get(i), Some(b'\\' | b'/'));
    let begins = |i: usize| -> bool {
        let fresh = i == 0 || !b[i - 1].is_ascii_alphanumeric();
        (fresh && b[i].is_ascii_alphabetic() && b.get(i + 1) == Some(&b':') && slash(i + 2) && !(b.get(i + 2) == Some(&b'/') && b.get(i + 3) == Some(&b'/')))
            || (fresh && b[i..].starts_with(b"\\\\") && b.get(i + 2).is_some_and(|c| c.is_ascii_alphanumeric()))
            || (fresh && [&b"file:"[..], b"/home/", b"/Users/", b"/mnt/"].iter().any(|p| b[i..].starts_with(p)))
    };
    let from = (0..b.len()).find(|i| begins(*i))?;
    let to = (from..b.len()).rev().find(|i| slash(*i))?;
    Some(format!("{}{}", &s[..from], &s[to + 1..]))
}

fn clean_json(v: &mut Value) {
    match v {
        Value::String(s) => while let Some(t) = homely(s) { *s = t },
        Value::Array(a) => a.iter_mut().for_each(clean_json),
        Value::Object(o) => o.values_mut().for_each(clean_json),
        _ => {}
    }
}

/// A picture without what a camera or a program wrote beside it (where it was
/// taken, whose program it is).
fn clean_picture(b: &[u8]) -> Option<Vec<u8>> {
    if b.starts_with(b"\x89PNG\r\n\x1a\n") {
        let (mut out, mut i) = (b[..8].to_vec(), 8);
        while i + 12 <= b.len() {
            let n = u32::from_be_bytes(b[i..i + 4].try_into().unwrap()) as usize;
            let end = i.checked_add(12 + n).filter(|e| *e <= b.len())?;
            let kind = &b[i + 4..i + 8];
            if kind[0].is_ascii_uppercase() || matches!(kind, b"tRNS" | b"gAMA" | b"sRGB" | b"cHRM") {
                out.extend(&b[i..end]);
            }
            if kind == b"IEND" {
                return Some(out);
            }
            i = end;
        }
        None
    } else if b.starts_with(&[0xff, 0xd8]) {
        let (mut out, mut i) = (b[..2].to_vec(), 2);
        while i + 4 <= b.len() {
            if b[i] != 0xff {
                return None;
            }
            // (from the first scan on it is the picture itself)
            if b[i + 1] == 0xda {
                out.extend(&b[i..]);
                return Some(out);
            }
            let end = i + 2 + u16::from_be_bytes([b[i + 2], b[i + 3]]) as usize;
            if end > b.len() {
                return None;
            }
            // APP1.. (but Adobe's 14, which says how the colours are kept)
            // and words
            if !(matches!(b[i + 1], 0xe1..=0xef) && b[i + 1] != 0xee) && b[i + 1] != 0xfe {
                out.extend(&b[i..end]);
            }
            i = end;
        }
        None
    } else {
        None
    }
}

/// An own shape's file as it may leave this PC; None: better not at all.
fn clean(name: &str, b: Vec<u8>) -> Option<Vec<u8>> {
    let json = |b: &[u8]| -> Option<Vec<u8>> {
        let mut v: Value = serde_json::from_slice(b).ok()?;
        clean_json(&mut v);
        serde_json::to_vec(&v).ok()
    };
    match name.rsplit('.').next()?.to_lowercase().as_str() {
        "png" | "jpg" | "jpeg" => clean_picture(&b),
        "gltf" => json(&b),
        "glb" => {
            // (the words are its first part)
            let u = |i: usize| b.get(i..i + 4).map(|x| u32::from_le_bytes(x.try_into().unwrap()) as usize);
            if !b.starts_with(b"glTF") || b.get(16..20) != Some(b"JSON") {
                return None;
            }
            let n = u(12)?;
            let mut j = json(b.get(20..20usize.checked_add(n)?)?)?;
            while j.len() % 4 != 0 {
                j.push(b' ');
            }
            let rest = &b[20 + n..];
            let mut out = b[..8].to_vec();
            out.extend(((20 + j.len() + rest.len()) as u32).to_le_bytes());
            out.extend((j.len() as u32).to_le_bytes());
            out.extend(b"JSON");
            out.extend(&j);
            out.extend(rest);
            Some(out)
        }
        "obj" | "mtl" => {
            let t = String::from_utf8_lossy(&b);
            Some(t.lines().filter(|l| !l.trim_start().starts_with('#')).map(|l| { let mut l = l.to_string(); while let Some(q) = homely(&l) { l = q } l + "\n" }).collect::<String>().into_bytes())
        }
        _ => Some(b),
    }
}

// ------------------------------------------------------------ out and in --

fn assets(dir: &Path, at: &str, out: &mut Vec<(String, PathBuf)>) {
    for e in std::fs::read_dir(dir).into_iter().flatten().flatten() {
        let name = format!("{at}{}", e.file_name().to_string_lossy());
        match e.file_type() {
            Ok(t) if t.is_dir() && at.matches('/').count() < 4 => assets(&e.path(), &format!("{name}/"), out),
            Ok(t) if t.is_file() => out.push((name, e.path())),
            _ => {}
        }
    }
    out.sort();
}

/// The map as it is now, packed; and which of its own files stayed out.
pub fn pack(c: &Core) -> Result<(Vec<u8>, Vec<String>), String> {
    let mut s = super::figures::for_builder(&c.s, &c.world);
    if let Some(t) = &mut s.terrain {
        (t.heights, t.paint) = ("terrain.f32".into(), "terrain.u8".into());
    }
    let mut v = s.to_json();
    v.as_object_mut().map(|m| m.remove("packed"));
    clean_json(&mut v);
    let mut files = vec![("map.json".to_string(), serde_json::to_vec_pretty(&v).map_err(|e| e.to_string())?)];
    files.extend(s.terrain.iter().flat_map(|t| t.files()));
    if let Some(p) = std::fs::read(c.dir.join("preview.png")).ok().and_then(|b| clean_picture(&b)) {
        files.push(("preview.png".into(), p));
    }
    let mut left = Vec::new();
    let mut own = Vec::new();
    assets(&c.dir.join("assets"), "assets/", &mut own);
    for (name, p) in own {
        let small = std::fs::metadata(&p).is_ok_and(|m| m.len() < MOST_ONE);
        match Some(()).filter(|_| small && wanted(&name).is_some()).and_then(|_| clean(&name, std::fs::read(&p).ok()?)) {
            Some(b) => files.push((name, b)),
            None => left.push(name.trim_start_matches("assets/").to_string()),
        }
    }
    if files.len() > MOST_FILES || files.iter().map(|f| f.1.len() as u64).sum::<u64>() > MOST_ALL {
        return Err("The map with its own shapes is too big for one file".into());
    }
    Ok((zip(&files)?, left))
}

/// What a map file says of itself.
#[derive(Clone, Debug, PartialEq)]
pub struct Head {
    pub file: PathBuf,
    pub name: String,
    pub author: String,
    pub about: String,
    /// the installed track it is based on
    pub base: Option<String>,
    pub roads: usize,
    pub things: usize,
}

fn whole(file: &Path) -> Result<Vec<u8>, String> {
    let n = std::fs::metadata(file).map_err(|e| format!("The file cannot be read: {e}"))?.len();
    if n > MOST_ALL {
        return Err("The file is too big for a map".into());
    }
    std::fs::read(file).map_err(|e| format!("The file cannot be read: {e}"))
}

fn map_of(b: &[u8], l: &[Entry]) -> Result<Value, String> {
    let e = l.iter().find(|e| e.name == "map.json").ok_or("There is no map in this file")?;
    let v: Value = serde_json::from_slice(&unzip(b, e, MOST_JSON)?).map_err(|_| "The map in this file is damaged")?;
    if v.get("format").and_then(|f| f.as_str()) != Some("acecm-map") {
        return Err("There is no map in this file".into());
    }
    Ok(v)
}

pub fn look(file: &Path) -> Result<Head, String> {
    let b = whole(file)?;
    let v = map_of(&b, &list(&b)?)?;
    let s = |k: &str| v.get(k).and_then(|x| x.as_str()).unwrap_or("").chars().filter(|c| !c.is_control()).take(200).collect::<String>();
    let n = |k: &str| v.get(k).and_then(|x| x.as_array()).map_or(0, |a| a.iter().filter(|o| o.get("of").is_none()).count());
    let base = v.get("base").filter(|b| b.get("kind").and_then(|k| k.as_str()) == Some("track")).and_then(|b| b.get("folder")?.as_str().map(|t| t.chars().take(80).collect()));
    Ok(Head { file: file.into(), name: s("name"), author: s("author"), about: s("description"), base, roads: n("roads"), things: n("objects") })
}

/// Makes a project of it in `into`; the same file again: the one it made
/// before. Returns the project's folder.
pub fn open(file: &Path, into: &Path) -> Result<PathBuf, String> {
    // (ACECM says where the game's own-made tracks are)
    open_beside(file, into, crate::envc::var_os("EVOVIEW_MAP_TRACKS").map(PathBuf::from).as_deref())
}

fn open_beside(file: &Path, into: &Path, tracks: Option<&Path>) -> Result<PathBuf, String> {
    let b = whole(file)?;
    let l = list(&b)?;
    let mut v = map_of(&b, &l)?;
    let mark = format!("{:016x}", b.iter().fold(0xcbf2_9ce4_8422_2325u64, |h, x| (h ^ *x as u64).wrapping_mul(0x0100_0000_01b3)));
    let name = v.get("name").and_then(|n| n.as_str()).unwrap_or("map").chars().take(60).collect::<String>();
    let id = project::clean_id(&name);
    std::fs::create_dir_all(into).map_err(|e| format!("could not make {}: {e}", into.display()))?;
    // the maps that are here: a folder's name says nothing about the id
    let mut used = Vec::new();
    for d in std::fs::read_dir(into).into_iter().flatten().flatten().map(|e| e.path()) {
        let Some(m) = std::fs::read(d.join("map.json")).ok().and_then(|b| serde_json::from_slice::<Value>(&b).ok()) else { continue };
        if m.get("packed").and_then(|p| p.as_str()) == Some(&mark) {
            return Ok(d);
        }
        used.extend(m.get("id").and_then(|i| i.as_str()).map(String::from));
    }
    let free = |q: &String| !used.contains(q) && !into.join(q).exists() && !tracks.is_some_and(|t| t.join(q).exists());
    let id = std::iter::once(id.clone()).chain((2..).map(|n| format!("{id}_{n}"))).find(free).unwrap_or(id);
    let dir = into.join(&id);
    // (its id is the game's name for it: one nobody here has)
    v["id"] = json!(id);
    v["packed"] = json!(mark);
    let part = into.join(format!("{id}.part"));
    let _ = std::fs::remove_dir_all(&part);
    let made = (|| -> Result<(), String> {
        let put = |name: &str, b: &[u8]| {
            let p = part.join(name);
            std::fs::create_dir_all(p.parent().unwrap_or(&part)).and_then(|_| std::fs::write(&p, b)).map_err(|e| format!("could not write {}: {e}", p.display()))
        };
        put("map.json", &serde_json::to_vec_pretty(&v).map_err(|e| e.to_string())?)?;
        let mut all = 0;
        for e in l.iter().filter(|e| e.name != "map.json") {
            let Some(name) = wanted(&e.name) else { continue };
            let f = unzip(&b, e, MOST_ONE)?;
            all += f.len() as u64;
            if all > MOST_ALL {
                return Err("There is more in this file than a map can be".into());
            }
            put(name, &f)?;
        }
        // (is it a map one can open?)
        project::load(&part).map(|_: State| ())
    })();
    if let Err(e) = made.and_then(|_| std::fs::rename(&part, &dir).map_err(|e| format!("could not make {}: {e}", dir.display()))) {
        let _ = std::fs::remove_dir_all(&part);
        return Err(e);
    }
    Ok(dir)
}

#[cfg(test)]
mod tests {
    use super::super::{script::run_all, templates};
    use super::*;

    #[test]
    fn paths_of_a_pc_go() {
        for (a, b) in [(r"C:\Users\some one\tex\a.png", "a.png"), ("map_Kd D:/work/my tex/b.png", "map_Kd b.png"), (r"\\server\share\c.png", "c.png"), ("file:///C:/x/d.png", "d.png"), ("/home/me/e.png", "e.png")] {
            assert_eq!(homely(a).as_deref(), Some(b), "{a}");
        }
        for a in ["event:/environment/crowd", "content\\characters\\x.mesh", "https://example.com/a", "A road: 3/4 done", "tex/a.png", "12:/30", "", "C:"] {
            assert!(homely(a).is_none(), "{a}");
        }
    }

    #[test]
    fn a_map_goes_out_and_comes_in() {
        let mut c = templates::make("circuit", project::tmp("pack"), "pack", "Mine & yours").unwrap();
        run_all(&mut c, "mark zebra 0 -340\npoints herd 300 300 360 300 360 360 300 360").unwrap();
        c.s.set_meta("description", json!(r"made of C:\Users\some one\maps\land.tif"));
        c.commit("x");
        c.save().unwrap();
        let a = c.dir.join("assets");
        std::fs::create_dir_all(a.join("sub")).unwrap();
        std::fs::write(a.join("t.mtl"), "# by C:\\Users\\some one\\x.blend\nnewmtl a\nmap_Kd C:\\Users\\some one\\t.png\n").unwrap();
        std::fs::write(a.join("sub").join("n.bin"), [1u8, 2, 3]).unwrap();
        std::fs::write(a.join("notes.docx"), "private").unwrap();
        std::fs::write(a.join("game.kspkg"), "no").unwrap();
        // a picture with words in it
        let mut png = Vec::new();
        {
            let mut e = png::Encoder::new(&mut png, 2, 2);
            e.set_color(png::ColorType::Rgb);
            e.add_text_chunk("Author".into(), "some one".into()).unwrap();
            e.write_header().unwrap().write_image_data(&[9; 12]).unwrap();
        }
        std::fs::write(a.join("t.png"), &png).unwrap();
        std::fs::create_dir_all(c.dir.join("backup")).unwrap();
        let (b, left) = pack(&c).unwrap();
        assert_eq!(left, ["game.kspkg", "notes.docx"]);
        assert_eq!(pack(&c).unwrap().0, b, "the same map, the same file");
        let l = list(&b).unwrap();
        for e in &l {
            let f = unzip(&b, e, MOST_ONE).unwrap();
            assert!(!f.windows(8).any(|w| w == b"some one"), "{}", e.name);
            assert!(!e.name.contains("backup") && !e.name.contains('\\'));
        }
        // to another PC
        let d = project::tmp("pack_in");
        std::fs::create_dir_all(&d).unwrap();
        let f = d.join("x.acemap");
        std::fs::write(&f, &b).unwrap();
        let h = look(&f).unwrap();
        assert_eq!((h.name.as_str(), h.about.as_str(), h.roads, h.things, h.base.clone()), ("Mine & yours", "made of land.tif", c.s.roads.len(), c.s.objects.len(), None));
        let p = open(&f, &d.join("maps")).unwrap();
        assert!(p.ends_with("mine_yours"));
        let m = Core::new(p.clone(), project::load(&p).unwrap());
        assert_eq!((m.s.objects.len(), m.s.roads.len(), m.s.meta_str("id")), (c.s.objects.len(), c.s.roads.len(), "mine_yours"));
        assert_eq!(m.s.terrain.as_ref().unwrap().files(), c.s.terrain.as_ref().unwrap().files());
        assert!(p.join("assets/sub/n.bin").is_file() && p.join("assets/t.png").is_file());
        let paint = c.s.objects.iter().map(|o| o.s("asset")).find(|a| a.starts_with("mark_")).unwrap();
        assert!(m.lib.get(paint).is_some() && p.join(format!("assets/{paint}.obj")).is_file());
        // the same again is the same; another map of that name is not
        assert_eq!(open(&f, &d.join("maps")).unwrap(), p);
        c.s.set_meta("author", json!("me"));
        std::fs::write(&f, pack(&c).unwrap().0).unwrap();
        assert!(open(&f, &d.join("maps")).unwrap().ends_with("mine_yours_2"));
        // a map with that id in a folder of another name, and a track in the game
        let into = d.join("named");
        std::fs::create_dir_all(into.join("Mine & yours")).unwrap();
        std::fs::write(into.join("Mine & yours").join("map.json"), r#"{"id": "mine_yours"}"#).unwrap();
        std::fs::create_dir_all(d.join("tracks").join("mine_yours_2")).unwrap();
        let q = open_beside(&f, &into, Some(&d.join("tracks"))).unwrap();
        assert!(q.ends_with("mine_yours_3") && project::load(&q).unwrap().meta_str("id") == "mine_yours_3");
        assert_eq!(open_beside(&f, &into, Some(&d.join("tracks"))).unwrap(), q);
        std::fs::remove_dir_all(&c.dir).unwrap();
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn a_strangers_file_stays_in_its_folder() {
        let d = project::tmp("pack_bad");
        std::fs::create_dir_all(&d).unwrap();
        let map = |t: Value| { let mut m = State::blank("x", "x", None).to_json(); if !t.is_null() { m["terrain"] = t; } serde_json::to_vec(&m).unwrap() };
        let put = |files: &[(&str, Vec<u8>)]| { let f = d.join("a").join("b.acemap"); std::fs::create_dir_all(d.join("a")).unwrap(); std::fs::write(&f, zip(&files.iter().map(|f| (f.0.to_string(), f.1.clone())).collect::<Vec<_>>()).unwrap()).unwrap(); f };
        let maps = d.join("a").join("maps");
        let f = put(&[("map.json", map(Value::Null)), ("../out.png", vec![1]), ("assets/../../out.obj", vec![1]), ("assets/C:/out.obj", vec![1]), ("assets\\..\\..\\out.obj", vec![1]), ("/assets/out.obj", vec![1]), ("assets/con.obj", vec![1]), ("assets/run.exe", vec![1]), ("assets/ok.obj", vec![1])]);
        let p = open(&f, &maps).unwrap();
        let mut got = Vec::new();
        assets(&p, "", &mut got);
        assert_eq!(got.iter().map(|g| g.0.as_str()).collect::<Vec<_>>(), ["assets/ok.obj", "map.json"]);
        assert_eq!(std::fs::read_dir(&d).unwrap().count(), 1);
        // a ground that would be read from elsewhere, or is not there: no map, and nothing left behind
        for t in ["../../secret", "C:\\x", "terrain.f32"] {
            let f = put(&[("map.json", map(json!({"nx": 3, "nz": 3, "cell": 2.0, "heights": t}))) ]);
            assert!(open(&f, &maps).is_err());
        }
        assert_eq!(std::fs::read_dir(&maps).unwrap().count(), 1);
        // more than it says
        let mut b = zip(&[("map.json".into(), vec![b' '; 1 << 20])]).unwrap();
        let i = b.windows(4).rposition(|w| w == b"PK\x01\x02").unwrap();
        b[i + 24..i + 28].copy_from_slice(&100u32.to_le_bytes());
        assert!(unzip(&b, &list(&b).unwrap()[0], MOST_ONE).is_err());
        // cut short or with a byte changed: an error, never a crash
        let b = zip(&[("map.json".into(), map(Value::Null))]).unwrap();
        for n in 0..b.len() {
            let mut x = b.clone();
            x[n] ^= 0x55;
            for b in [&b[..n], &x] {
                if let Ok(l) = list(b) { let _ = l.iter().map(|e| unzip(b, e, 1 << 20)).count(); }
            }
        }
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn pictures_and_models_lose_what_is_nobodys_business() {
        let mut j = vec![0xff, 0xd8, 0xff, 0xe0, 0, 4, 1, 2, 0xff, 0xe1, 0, 9];
        j.extend(b"GPS here");
        j.truncate(j.len() - 1);
        j.extend([0xff, 0xfe, 0, 4, b'm', b'e', 0xff, 0xda, 0, 2, 7, 7, 0xff, 0xd9]);
        assert_eq!(clean_picture(&j).unwrap(), [0xff, 0xd8, 0xff, 0xe0, 0, 4, 1, 2, 0xff, 0xda, 0, 2, 7, 7, 0xff, 0xd9]);
        assert!(clean_picture(&j[..15]).is_none() && clean("a.png", vec![1, 2]).is_none());
        let words = br#"{"images":[{"uri":"C:\\Users\\some one\\a.png"}]}"#;
        let mut g = b"glTF\x02\0\0\0".to_vec();
        g.extend(((20 + words.len() + 5) as u32).to_le_bytes());
        g.extend((words.len() as u32).to_le_bytes());
        g.extend(b"JSON");
        g.extend(words);
        g.extend(b"REST!");
        let c = clean("a.glb", g).unwrap();
        assert_eq!(u32::from_le_bytes(c[8..12].try_into().unwrap()) as usize, c.len());
        assert!(c.ends_with(b"REST!") && !c.windows(4).any(|w| w == b"some") && c.windows(5).any(|w| w == b"a.png"));
    }
}
