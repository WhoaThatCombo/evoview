//! Free roam: drive a track with no session around it - no lap timing, no
//! pit-lane penalties, the clock running - and move about it through the
//! pause menu's Places.
//!
//! The game's own free roam (content\seasondefinitions\free_roam.
//! seasondefinition, system\freeroam_spawns.table) is built for its Eifel
//! map, which is not shipped; its places are all there. So evoview takes
//! the places a track has: its start, the grid, the pit stops and the
//! garages (pits.rs), plus spots the driver saved (%APPDATA%\evoview\
//! places\<track>.json).
//!
//! On: EVOVIEW_FREEROAM=1 (0 off), or by itself for a map made for it (its
//! ui\track_decl.json or track_builder.json says "freeroam": true).

use glam::Vec3;
use std::path::PathBuf;

/// A mod track's folder (Saved Games\ACE\mods\content\tracks\<id>), if any.
fn mod_dir(track: &str) -> Option<PathBuf> {
    let d = std::path::Path::new(track);
    if d.is_dir() {
        return Some(d.to_path_buf());
    }
    let p = PathBuf::from(crate::envc::var_os("USERPROFILE")?).join("Saved Games").join("ACE").join("mods").join("content").join("tracks").join(track);
    p.is_dir().then_some(p)
}

/// Whether this drive is free roam.
pub fn enabled(track: &str) -> bool {
    match crate::envc::var("EVOVIEW_FREEROAM").ok().as_deref() {
        Some("0") => return false,
        Some(v) if !v.is_empty() => return true,
        _ => {}
    }
    let Some(dir) = mod_dir(track) else { return false };
    ["ui/track_decl.json", "track_builder.json"].iter().any(|f| {
        std::fs::read_to_string(dir.join(f)).ok()
            .and_then(|t| serde_json::from_str::<serde_json::Value>(&t).ok())
            .and_then(|v| v.get("freeroam").and_then(|b| b.as_bool()))
            .unwrap_or(false)
    })
}

fn file(track: &str) -> Option<PathBuf> {
    let id = std::path::Path::new(track).file_name()?.to_string_lossy().to_string();
    let id: String = id.chars().map(|c| if c.is_alphanumeric() || "-_.".contains(c) { c } else { '_' }).collect();
    Some(PathBuf::from(crate::envc::var_os("APPDATA")?).join("evoview").join("places").join(format!("{id}.json")))
}

/// The spots the driver saved on this track.
pub fn saved(track: &str) -> Vec<(String, Vec3, f32)> {
    let Some(t) = file(track).and_then(|p| std::fs::read_to_string(p).ok()) else { return Vec::new() };
    let Ok(serde_json::Value::Array(a)) = serde_json::from_str::<serde_json::Value>(&t) else { return Vec::new() };
    a.iter().filter_map(|e| {
        let name = e.get("name")?.as_str()?.to_string();
        let p = e.get("pos")?.as_array()?;
        let pos = Vec3::new(p.first()?.as_f64()? as f32, p.get(1)?.as_f64()? as f32, p.get(2)?.as_f64()? as f32);
        let yaw = e.get("yaw")?.as_f64()? as f32;
        (pos.is_finite() && yaw.is_finite()).then_some((name, pos, yaw))
    }).collect()
}

/// Keep where the car is; returns the name it got ("Spot 3").
pub fn save(track: &str, pos: Vec3, yaw: f32) -> std::io::Result<String> {
    let p = file(track).ok_or_else(|| std::io::Error::other("no APPDATA"))?;
    let mut all = saved(track);
    let name = format!("Spot {}", all.len() + 1);
    all.push((name.clone(), pos, yaw));
    let v: Vec<serde_json::Value> = all.iter().map(|(n, p, y)| serde_json::json!({"name": n, "pos": [p.x, p.y, p.z], "yaw": y})).collect();
    std::fs::create_dir_all(p.parent().unwrap())?;
    std::fs::write(&p, serde_json::to_string_pretty(&v)?)?;
    Ok(name)
}

/// Every place on the track, in the order Places lists them: the saved
/// spots (newest first), the start, the grid, the pit stops, the garages.
pub fn places(track: &str, start: Option<(Vec3, f32)>, lane: Option<&crate::pits::PitLane>) -> Vec<(String, Vec3, f32)> {
    let mut v: Vec<(String, Vec3, f32)> = saved(track).into_iter().rev().map(|(n, p, y)| (format!("★ {n}"), p, y)).collect();
    if let Some((p, y)) = start {
        v.push(("Start".into(), p, y));
    }
    if let Some(l) = lane {
        let mut add = |what: &str, spots: &[crate::pits::Spot]| {
            let mut s: Vec<_> = spots.to_vec();
            s.sort_by_key(|s| s.slot);
            for sp in s {
                v.push((format!("{what} {}", sp.slot + 1), sp.pos, sp.yaw));
            }
        };
        add("Grid", &l.grid);
        add("Pit stop", &l.pits);
        add("Garage", &l.boxes);
    }
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn save_and_list() {
        let dir = std::env::temp_dir().join(format!("evoview_places_{}", std::process::id()));
        crate::envc::set_var("APPDATA", &dir);
        let t = "test_track_places";
        assert!(saved(t).is_empty());
        assert_eq!(save(t, Vec3::new(1.0, 2.0, 3.0), 0.5).unwrap(), "Spot 1");
        assert_eq!(save(t, Vec3::new(4.0, 5.0, 6.0), -1.0).unwrap(), "Spot 2");
        let all = places(t, Some((Vec3::ZERO, 0.0)), None);
        assert_eq!(all.iter().map(|p| p.0.as_str()).collect::<Vec<_>>(), ["★ Spot 2", "★ Spot 1", "Start"]);
        assert_eq!(all[0].1, Vec3::new(4.0, 5.0, 6.0));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
