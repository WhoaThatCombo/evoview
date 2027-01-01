//! Every kind of thing that can be put on a map: its name, how it is put
//! down, what can be set on it (docs/TRACK_EDITOR.md has the fields).

use super::project::{num, vec, Object};
use glam::Vec3;
use serde_json::{json, Value};

/// How a kind is put down and drawn.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Shape {
    /// where a car stands
    Car,
    /// something standing on the ground
    Point,
    /// across the road, from `left` to `right`
    Line,
    /// three lines across the road
    Lines3,
    /// an outline
    Area,
    /// along points
    Path,
    /// a camera looking somewhere
    Camera,
    /// a flight of the camera
    Flight,
}

#[derive(Clone, Copy, PartialEq)]
pub enum Edit {
    /// from, to, step, unit
    Num(f32, f32, f32, &'static str),
    Int(i64, i64),
    /// a place in a row: kept from 0, shown from 1
    Order,
    Yes,
    Text,
    Pick(&'static [(&'static str, &'static str)]),
    Colour,
    /// an id of the library
    Asset,
    /// several ids of it
    Assets,
}

pub struct Field {
    pub key: &'static str,
    pub name: &'static str,
    pub edit: Edit,
}

const fn f(key: &'static str, name: &'static str, edit: Edit) -> Field {
    Field { key, name, edit }
}

pub struct Kind {
    pub id: &'static str,
    /// one of them, several of them
    pub name: &'static str,
    pub many: &'static str,
    pub group: &'static str,
    /// Segoe MDL2 Assets
    pub icon: char,
    pub colour: u32,
    pub shape: Shape,
    pub fields: &'static [Field],
    /// what it is for
    pub about: &'static str,
}

pub const PLACE_TYPES: &[(&str, &str)] = &[("parking", "Car park"), ("gas", "Petrol station"), ("garage", "Garage"), ("landmark", "Sight")];
/// What people do, and the cars that can be parked: the builder's own lists
/// (its people.rs).
pub const POSES: &[(&str, &str)] = &[("stand", "Standing"), ("sit", "Sitting"), ("cheer", "Cheering"), ("fan", "Fan"), ("flag", "Waving a flag"), ("phone", "On the phone"),
    ("film", "Filming"), ("talk", "Talking"), ("walk", "Walking"), ("dog", "With a dog"), ("marshal", "Marshal"), ("photographer", "Photographer"), ("worker", "Road worker"), ("medic", "Medic"), ("mechanic", "Mechanic")];
pub const MODELS: &[(&str, &str)] = &[("", "Any car"), ("golf", "VW Golf"), ("audi", "Audi Sportback"), ("bmw", "BMW coupe"), ("bmw_e30", "BMW M3 E30"), ("fiat", "Fiat 695"), ("hyundai", "Hyundai i30"),
    ("mercedes", "Mercedes A45"), ("nissan", "Nissan GT-R"), ("porsche", "Porsche 911"), ("toyota", "Toyota GR86"), ("van", "Van"), ("truck", "Truck"), ("truck_low", "Truck, low"), ("camper", "Camper")];

/// How long and how high a parked car stands next to a usual one.
pub fn model_size(id: &str) -> (f32, f32) {
    match id { "van" => (1.3, 1.65), "truck" | "truck_low" => (1.45, 1.9), "camper" => (1.75, 2.0), "fiat" => (0.84, 1.05), _ => (1.0, 1.0) }
}

const ORDER: Field = f("order", "Number", Edit::Order);
const SEED: Field = f("seed", "Mix", Edit::Int(0, 9999));
const SOLID: Field = f("solid", "Cars hit it", Edit::Yes);

pub const KINDS: &[Kind] = &[
    Kind { id: "pit_spot", name: "Pit place", many: "Pit places", group: "Start and pits", icon: '\u{E90F}', colour: 0x4aa3e2, shape: Shape::Car, fields: &[ORDER], about: "where a car stops in the pits" },
    Kind { id: "grid_spot", name: "Grid place", many: "Grid places", group: "Start and pits", icon: '\u{E80A}', colour: 0xe2b04a, shape: Shape::Car, fields: &[ORDER], about: "where a car starts the race, number 1 is in front" },
    Kind { id: "hotlap_start", name: "Hot lap start", many: "Hot lap starts", group: "Start and pits", icon: '\u{E916}', colour: 0xd96bd0, shape: Shape::Car, fields: &[], about: "where a hot lap begins, before the start line" },
    Kind { id: "freeroam_place", name: "Free roam place", many: "Free roam places", group: "Free roam", icon: '\u{E707}', colour: 0x57b37c, shape: Shape::Car, fields: &[f("name", "Name", Edit::Text), f("type", "What it is", Edit::Pick(PLACE_TYPES))], about: "a place to start from on the free roam map" },
    Kind { id: "start_line", name: "Start line", many: "Start lines", group: "Lines and zones", icon: '\u{E7C1}', colour: 0xffffff, shape: Shape::Line, fields: &[], about: "the lap time starts here" },
    Kind { id: "finish_line", name: "Finish line", many: "Finish lines", group: "Lines and zones", icon: '\u{E7C1}', colour: 0xe5534b, shape: Shape::Line, fields: &[], about: "only where the end is not the start: a hill climb" },
    Kind { id: "sector_line", name: "Sector line", many: "Sector lines", group: "Lines and zones", icon: '\u{E7C1}', colour: 0xe2d04a, shape: Shape::Line, fields: &[f("order", "Sector", Edit::Int(1, 9))], about: "a time in between" },
    Kind { id: "pit_zone", name: "Pit speed zone", many: "Pit speed zones", group: "Lines and zones", icon: '\u{E81E}', colour: 0x4aa3e2, shape: Shape::Area, fields: &[f("speed_kmh", "Speed limit", Edit::Num(20.0, 200.0, 5.0, "km/h"))], about: "the area with the pit speed limit" },
    Kind { id: "drs_zone", name: "DRS zone", many: "DRS zones", group: "Lines and zones", icon: '\u{E945}', colour: 0x57b37c, shape: Shape::Lines3, fields: &[], about: "where the rear wing may open" },
    Kind { id: "tv_camera", name: "TV camera", many: "TV cameras", group: "Cameras", icon: '\u{E714}', colour: 0xe07a3a, shape: Shape::Camera, fields: &[
        f("fov_near", "View, car close", Edit::Num(3.0, 90.0, 1.0, "deg")), f("fov_far", "View, car far", Edit::Num(1.0, 90.0, 1.0, "deg")),
        f("from", "From", Edit::Num(0.0, 50000.0, 10.0, "m")), f("to", "To", Edit::Num(0.0, 50000.0, 10.0, "m")), f("set", "Set", Edit::Int(1, 9))], about: "films the cars in replays" },
    Kind { id: "flyover_camera", name: "Flyover", many: "Flyovers", group: "Cameras", icon: '\u{E7AD}', colour: 0xb98ae0, shape: Shape::Flight, fields: &[f("name", "Name", Edit::Text)], about: "a camera flight shown before a session" },
    Kind { id: "prop", name: "Thing", many: "Things", group: "Things", icon: '\u{E7B8}', colour: 0xb9c0ca, shape: Shape::Point, fields: &[
        f("asset", "What", Edit::Asset), f("scale", "Size", Edit::Num(0.1, 20.0, 0.05, "x")), f("pitch", "Tilt forward", Edit::Num(-90.0, 90.0, 1.0, "deg")),
        f("roll", "Tilt sideways", Edit::Num(-90.0, 90.0, 1.0, "deg")), SOLID], about: "one thing from the library" },
    Kind { id: "line_of_props", name: "Row of things", many: "Rows of things", group: "Things", icon: '\u{E8FD}', colour: 0x9fb4c8, shape: Shape::Path, fields: &[
        f("asset", "What", Edit::Asset), f("spacing", "Every", Edit::Num(0.5, 200.0, 0.5, "m")), SOLID], about: "fences, guard rails, lamps, trees in a line" },
    Kind { id: "scatter", name: "Wood", many: "Woods", group: "Things", icon: '\u{EC0A}', colour: 0x6fa04a, shape: Shape::Area, fields: &[
        f("assets", "What", Edit::Assets), f("per_100m2", "How dense (on 100 m2)", Edit::Num(0.05, 30.0, 0.05, "")), SEED], about: "trees, bushes or rocks over an area" },
    Kind { id: "water", name: "Lake", many: "Lakes and rivers", group: "Water", icon: '\u{EB42}', colour: 0x4f9fc8, shape: Shape::Area, fields: &[f("deep", "How deep", Edit::Num(0.3, 10.0, 0.1, "m"))], about: "click round its shore; drag it up or down for the level" },
    Kind { id: "stream", name: "Stream", many: "Streams", group: "Water", icon: '\u{EB42}', colour: 0x4f9fc8, shape: Shape::Path, fields: &[f("width", "Width", Edit::Num(1.0, 60.0, 0.5, "m")), f("deep", "How deep", Edit::Num(0.2, 5.0, 0.1, "m"))], about: "click along it: it runs down from its higher end" },
    Kind { id: "scenery", name: "The track's own", many: "The track's own things", group: "Changed on the track", icon: '\u{E7B8}', colour: 0xc8a27a, shape: Shape::Point, fields: &[f("scale", "Size", Edit::Num(0.1, 10.0, 0.05, "x"))], about: "a thing of the track, moved or copied" },
    Kind { id: "clear_area", name: "Cleared area", many: "Cleared areas", group: "Changed on the track", icon: '\u{E75C}', colour: 0xe5534b, shape: Shape::Area, fields: &[
        f("plants", "Trees and grass go", Edit::Yes), f("things", "Things go", Edit::Yes), f("people", "People go", Edit::Yes), f("walls", "Walls open", Edit::Yes)], about: "takes away what the track has here" },
    Kind { id: "light", name: "Light", many: "Lights", group: "Lights", icon: '\u{E793}', colour: 0xffd66b, shape: Shape::Point, fields: &[
        f("color", "Colour", Edit::Colour), f("lumens", "Brightness", Edit::Num(50.0, 200000.0, 50.0, "lm")), f("radius", "Reaches", Edit::Num(1.0, 200.0, 1.0, "m")),
        f("cone", "Cone", Edit::Num(5.0, 360.0, 5.0, "deg")), f("night_only", "Only at night", Edit::Yes)], about: "lights the ground at night" },
    Kind { id: "person", name: "Person", many: "People", group: "People and cars", icon: '\u{E77B}', colour: 0xe09a7a, shape: Shape::Point, fields: &[f("pose", "Pose", Edit::Pick(POSES))], about: "somebody watching" },
    Kind { id: "crowd", name: "Crowd", many: "Crowds", group: "People and cars", icon: '\u{E716}', colour: 0xe09a7a, shape: Shape::Area, fields: &[
        f("pose", "Pose", Edit::Pick(POSES)), f("per_100m2", "People on 100 m2", Edit::Num(0.5, 200.0, 0.5, "")), SEED, f("heard", "Is heard", Edit::Yes)], about: "many people in an area" },
    Kind { id: "walkway", name: "Walking place", many: "Walking places", group: "People and cars", icon: '\u{E805}', colour: 0xe0b27a, shape: Shape::Path, fields: &[f("every", "A group every", Edit::Num(8.0, 500.0, 1.0, "m")), SEED], about: "people walk up and down along a line" },
    Kind { id: "figure", name: "Animal", many: "Animals", group: "Animals", icon: '\u{E7ED}', colour: 0xb7c47a, shape: Shape::Point, fields: &[f("what", "What", Edit::Pick(super::figures::ANIMAL_NAMES))], about: "cows, deer, a dancing tube man" },
    Kind { id: "herd", name: "Herd", many: "Herds", group: "Animals", icon: '\u{E7ED}', colour: 0xb7c47a, shape: Shape::Area, fields: &[
        f("what", "What", Edit::Pick(super::figures::HERDS)), f("per_100m2", "On 100 m2", Edit::Num(0.05, 5.0, 0.05, "")), SEED, f("heard", "Is heard", Edit::Yes)], about: "animals grazing on a meadow" },
    Kind { id: "parked_car", name: "Parked car", many: "Parked cars", group: "People and cars", icon: '\u{E804}', colour: 0x8fa3b8, shape: Shape::Car, fields: &[f("model", "Car", Edit::Pick(MODELS))], about: "stands there, cars hit it" },
    Kind { id: "sound", name: "Sound", many: "Sounds", group: "Sounds", icon: '\u{E767}', colour: 0x7ac0c8, shape: Shape::Point, fields: &[f("event", "Sound", Edit::Pick(super::sounds::NAMES)), f("volume", "How loud", Edit::Num(0.1, 4.0, 0.1, "x")), f("radius", "Heard within", Edit::Num(1.0, 1000.0, 5.0, "m"))], about: "a sound that comes from here" },
    // (a way to draw a crowd: it is a crowd once it is there)
    Kind { id: "fence_crowd", name: "People at a fence", many: "Crowds", group: "People and cars", icon: '\u{E902}', colour: 0xe09a7a, shape: Shape::Path, fields: &[], about: "draw along the fence: they stand behind it" },
];

/// What is not in the table (a newer editor's).
pub const UNKNOWN: Kind = Kind { id: "", name: "Unknown", many: "Others", group: "Others", icon: '\u{E9CE}', colour: 0x97a0ad, shape: Shape::Point, fields: &[], about: "kept as it is" };

pub fn kind(id: &str) -> &'static Kind {
    KINDS.iter().find(|k| k.id == id).unwrap_or(&UNKNOWN)
}

pub fn index(id: &str) -> usize {
    KINDS.iter().position(|k| k.id == id).unwrap_or(KINDS.len())
}

/// A new thing of a kind with everything it needs set to something usable.
pub fn make(id: &str, pos: Vec3, yaw: f32) -> Object {
    let mut o = Object::new(id, pos, yaw);
    let set: Vec<(&str, Value)> = match id {
        "pit_spot" | "grid_spot" => vec![("order", json!(0))],
        "sector_line" => vec![("order", json!(1))],
        "freeroam_place" => vec![("name", json!("New place")), ("type", json!("parking")),
                                 ("spots", json!([[num(pos.x), num(pos.y), num(pos.z), num(o.yaw)]]))],
        "pit_zone" => vec![("speed_kmh", json!(80.0))],
        "tv_camera" => vec![("target", json!("car")), ("fov_near", json!(40.0)), ("fov_far", json!(8.0)), ("set", json!(1))],
        "flyover_camera" => vec![("name", json!("Flyover")), ("keys", json!([]))],
        "prop" => vec![("asset", json!("")), ("scale", json!(1.0)), ("pitch", json!(0.0)), ("roll", json!(0.0)), ("solid", json!(true))],
        "line_of_props" => vec![("asset", json!("")), ("spacing", json!(4.0)), ("solid", json!(true))],
        "scatter" => vec![("assets", json!([])), ("per_100m2", json!(1.0)), ("seed", json!(1))],
        "water" => vec![("deep", json!(1.8))],
        "stream" => vec![("width", json!(3.0)), ("deep", json!(0.5))],
        "clear_area" => vec![("plants", json!(true)), ("things", json!(true)), ("people", json!(true)), ("walls", json!(true))],
        "light" => vec![("color", json!([1.0, 0.85, 0.6])), ("lumens", json!(8000.0)), ("radius", json!(25.0)), ("cone", json!(120.0)), ("night_only", json!(true))],
        "person" => vec![("pose", json!("stand"))],
        "crowd" => vec![("pose", json!("cheer")), ("per_100m2", json!(25.0)), ("seed", json!(1))],
        "walkway" => vec![("every", json!(25.0)), ("seed", json!(1))],
        "figure" => vec![("what", json!("cow"))],
        "herd" => vec![("what", json!("cows")), ("per_100m2", json!(0.4)), ("seed", json!(1))],
        "parked_car" => vec![("model", json!(""))],
        "sound" => vec![("event", json!(super::sounds::SOUNDS[1].event)), ("radius", json!(super::sounds::SOUNDS[1].radius)), ("volume", json!(1.0))],
        _ => vec![],
    };
    for (k, v) in set {
        o.set(k, v);
    }
    o
}

/// A line across the road: its ends, and the thing's place in the middle.
pub fn across(o: &mut Object, left: Vec3, right: Vec3) {
    o.set("left", vec(left));
    o.set("right", vec(right));
    o.pos = (left + right) * 0.5;
}

/// What the list and the labels call a thing.
pub fn label(o: &Object, lib: &super::library::Library) -> String {
    let k = kind(&o.kind);
    match o.kind.as_str() {
        "pit_spot" | "grid_spot" | "sector_line" => format!("{} {}", k.name, o.f("order", 0.0) as i64 + (o.kind != "sector_line") as i64),
        "freeroam_place" | "flyover_camera" if !o.s("name").is_empty() => o.s("name").to_string(),
        "prop" | "line_of_props" => lib.get(o.s("asset")).map_or_else(|| k.name.to_string(), |(_, a)| if k.shape == Shape::Path { format!("Row: {}", a.name) } else { a.name.clone() }),
        "scenery" => super::scenery::title(o.s("mesh")),
        "parked_car" if !o.s("model").is_empty() => MODELS.iter().find(|m| m.0 == o.s("model")).map_or(o.s("model"), |m| m.1).to_string(),
        "figure" => super::figures::ANIMALS.iter().find(|m| m.0 == o.s("what")).map_or(k.name, |m| m.1).to_string(),
        "person" if o.s("pose") != "stand" => POSES.iter().find(|m| m.0 == o.s("pose")).map_or(k.name, |m| m.1).to_string(),
        "sound" => super::sounds::sound(o.s("event")).map_or(k.name, |s| s.name).to_string(),
        "water" if o.list("course").len() > 1 => format!("River {}", o.id.trim_start_matches(|c: char| c.is_ascii_alphabetic())),
        _ if k.id.is_empty() => format!("{} ({})", k.name, o.kind),
        _ => format!("{} {}", k.name, o.id.trim_start_matches(|c: char| c.is_ascii_alphabetic())).trim().to_string(),
    }
}
