//! What main.rs's drive (drive_on_track) calls for AC1 content: the
//! player's physics from an AC1 car's data, the collision of an AC1 track,
//! and - while Scene::build_race cannot load AC1 content itself - a scene
//! with what the physics needs (an AC1 car without its kn5 meshes; an AC1
//! track's collision without its look).

use super::{cardata, is_ac1, trackdata};
use crate::carphys::Physics;
use crate::load::Vfs;
use crate::replayscene::{Scene, Slot};
use glam::Vec3;
use std::path::Path;

/// An AC1 car's physics and aero; None for an EVO car. An AC1 car that cannot be read ends the run.
pub fn physics(pkg: &Path, car: &str) -> Option<(Physics, crate::lapsim::AeroSet)> {
    if !is_ac1(car) {
        return None;
    }
    match cardata::load(pkg, car) {
        Ok((p, a, x)) => {
            println!("ac1 car {car}: {:.0} kg, {} gears, tyres {} | {}", p.mass, p.gears.len(), x.tyre_map[0], x.tyre_map[1]);
            for n in &p.notes {
                println!("ac1 car: {n}");
            }
            Some((p, a))
        }
        Err(e) => {
            eprintln!("ac1 car {car}: {e}");
            crate::outpipe::exit(1);
        }
    }
}

/// An AC1 track's collision and surfaces into the scene when the scene has
/// none (a look-only AC1 track from the renderer's loader).
pub fn ensure_track_env(scene: &mut Scene, track: &str) {
    if !is_ac1(track) || scene.car.track_env.as_ref().map_or(false, |e| e.collision.is_some()) {
        return;
    }
    match trackdata::load(track) {
        Ok(t) => {
            let env = scene.car.track_env.get_or_insert_with(Default::default);
            // the height the clouds and the haze are measured from
            let v = &t.collision.verts;
            let step = (v.len() / 4096).max(1);
            let ys: Vec<f32> = v.iter().step_by(step).map(|p| p[1]).collect();
            env.ground_y = ys.iter().sum::<f32>() / ys.len().max(1) as f32;
            // (its haze stays as light as it was before the game's 0.1, and
            // is not laid over the sky: it ends in a flat horizon, no hills)
            env.air = crate::skyfog::Place { haze: 0.04, start: 500.0, sky: 500.0, haze_y: env.ground_y, fog_y: env.ground_y, ..Default::default() };
            env.collision = Some(t.collision());
            env.surface_defs = t.defs.clone();
            scene.ground = None;
        }
        Err(e) => eprintln!("ac1 track {track}: {e}"),
    }
}

/// A car slot with no meshes, its wheels at the AC1 car's centres.
pub fn bare_slot(model: &str, centres: [Vec3; 4], radius: f32) -> Slot {
    Slot {
        model: model.to_string(),
        meshes: Vec::new(),
        wheels: Default::default(),
        centres,
        axles: [Vec3::X; 4],
        radius,
        radii: [0.0; 4],
        offset: Vec3::ZERO,
        cars: Vec::new(),
        skel: None,
        cockpit: None,
        cams: Vec::new(),
        audio: Vec::new(),
        lods: Vec::new(),
        slip: None,
        tyre_flex: false,
        flex: None,
        parts: Vec::new(),
        part_rig: None,
        contact: Vec::new(),
    }
}

pub type Built = (Scene, Vfs, Vec<(String, Vfs)>, Vec<(usize, usize, usize)>);

/// Scene::build_race's stand-in for AC1 content (no opponents): the track's
/// collision (an EVO track as build_race loads it) and the player's slot
/// (an EVO car with its look, an AC1 car without).
pub fn scene(pkg: &Path, base: Option<&Path>, track: &str, car: &str) -> Result<Built, String> {
    let ac1_env = if is_ac1(track) {
        let t = trackdata::load(track)?;
        Some(crate::track::TrackEnv { collision: Some(t.collision()), surface_defs: t.defs.clone(), ..Default::default() })
    } else {
        None
    };
    let (mut scene_car, slot, vfs) = if is_ac1(car) {
        let (p, _, x) = cardata::load(pkg, car)?;
        let dir = cardata::car_folder(car)?;
        let slot = bare_slot(car, x.anchors, p.tyre_radius.unwrap_or(0.31));
        let c = match ac1_env {
            Some(_) => crate::asset::Car::from_parts(Vec::new(), Vec::new(), Vec::new(), Vec::<u8>::new()),
            None => crate::load::load_track_any(pkg, track, base).map_err(|e| format!("track {track}: {e}"))?.car,
        };
        (c, slot, Vfs::folder(&dir, &[]))
    } else {
        // an EVO car on an AC1 track: the car with its look, the track
        // without
        let (c, slot) = crate::replayscene::load_net_car(pkg, base, car, None, "player")?;
        (c, slot, crate::load::package_vfs(pkg, car, base)?)
    };
    if let Some(env) = ac1_env {
        scene_car.track_env = Some(Box::new(env));
    }
    println!("ac1: physics-only scene (the AC1 look comes from the renderer's loader)");
    let scene = Scene { car: scene_car, slots: vec![slot], skeleton: None, animations: Vec::new(), ground: None };
    Ok((scene, vfs, Vec::new(), Vec::new()))
}
