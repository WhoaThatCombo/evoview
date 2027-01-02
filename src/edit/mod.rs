//! The track editor (docs/TRACK_EDITOR.md): `--edit <project folder>`.
//!
//! It is a layer over the drive on a track (main.rs drive_on_track): the car
//! stands still and out of sight while the map is edited, Test puts it on
//! the road and hands it over, Escape takes it back. render.rs calls in at a
//! few places (`Editor` in view.rs), everything else is here.
//!
//! - project.rs  the map as kept in map.json, and saving it
//! - undo.rs     steps back and forward
//! - terrain.rs, roads.rs (curve.rs), world.rs  the ground and the roads
//! - kinds.rs, library.rs, things.rs  what can be put down, and its shapes
//! - water.rs, waters.rs  lakes, rivers and streams in the ground
//! - ops.rs, auto.rs  what the tools do to the map
//! - script.rs   the same by name, for --edit-script and the tests
//! - view.rs, tools.rs, ui.rs, gpu.rs  the camera, the mouse, the panels, the drawing

pub mod acecm;
pub mod auto;
pub mod base;
pub mod between;
pub mod bring;
pub mod building;
pub mod cars;
pub mod check;
pub mod curve;
pub mod extras;
pub mod figures;
pub mod gpu;
pub mod kinds;
pub mod gui;
pub mod land;
pub mod lanes;
pub mod library;
pub mod look;
pub mod marks;
pub mod mesh;
pub mod open;
pub mod ops;
pub mod packed;
pub mod osm;
pub mod project;
pub mod putting;
pub mod racing;
pub mod roads;
pub mod roadwork;
pub mod scenery;
pub mod script;
pub mod sets;
pub mod share;
pub mod templates;
pub mod sounds;
pub mod spans;
pub mod terrain;
pub mod tour;
pub mod things;
pub mod tools;
pub mod ui;
pub mod undo;
pub mod view;
pub mod water;
pub mod waters;
pub mod world;

use glam::Vec3;
use library::Library;
use project::State;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use undo::Undo;
use world::World;

/// The map is being edited (not driven): the world stands still (pause.rs).
static EDITING: AtomicBool = AtomicBool::new(false);
/// A script's command failed: the exit code.
static FAILED: AtomicBool = AtomicBool::new(false);
/// There is an editor in this run at all.
static ON: AtomicBool = AtomicBool::new(false);

pub fn editing() -> bool {
    EDITING.load(Ordering::Relaxed)
}

pub fn on() -> bool {
    ON.load(Ordering::Relaxed)
}

/// Something picked.
#[derive(Clone, PartialEq, Eq, Hash, Debug)]
pub enum Sel {
    Object(String),
    Road(String),
    /// a road's n-th point
    Node(String, usize),
    /// a thing's n-th point (Object::points)
    Point(String, usize),
}

impl Sel {
    /// The thing or road it is, or is part of.
    pub fn id(&self) -> &str {
        match self {
            Sel::Object(i) | Sel::Road(i) | Sel::Node(i, _) | Sel::Point(i, _) => i,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Tool {
    Select,
    /// put down a kind (its number in kinds::KINDS)
    Place(usize),
    Brush(terrain::Brush),
    Ramp,
    Road,
    /// paint on the road (its number in marks::MARKS)
    Mark(usize),
    /// a crossing or a roundabout (roadwork::PIECES)
    Piece(usize),
    /// a set of things (its number in Core::sets)
    Set(usize),
    /// things strewn with a brush
    Strew,
    /// a pit lane: where it leaves the lap, then where it comes back
    Pits,
}

/// What the tools are set to.
#[derive(Clone, Debug)]
pub struct Opts {
    pub radius: f32,
    pub strength: f32,
    pub hard: f32,
    pub paint: u8,
    /// roads::PRESETS
    pub preset: usize,
    pub asset: String,
    pub row_asset: String,
    pub row_every: f32,
    /// a row: metres beside the road (None: where it is clicked)
    pub scatter: Vec<String>,
    pub per_100m2: f32,
    /// how many places one click puts down
    pub count: u32,
    pub apart: f32,
    pub model: String,
    /// what a person does; which animal; what a herd is
    pub pose: String,
    pub animal: String,
    pub herd: String,
    /// which sound (its number in sounds::SOUNDS)
    pub sound: usize,
    /// how deep people stand behind a fence
    pub depth: f32,
    /// things follow the ground when moved
    pub stick: bool,
    pub ramp_width: f32,
    /// things snap to road edges and to each other
    pub snap: bool,
    /// the lap's racing line is shown
    pub line: bool,
}

impl Default for Opts {
    fn default() -> Opts {
        Opts {
            radius: 30.0, strength: 0.5, hard: 0.2, paint: 2, preset: 0, asset: "tree_oak".into(), row_asset: "armco".into(), row_every: 0.0,
            scatter: vec!["tree_oak".into(), "tree_beech".into(), "bush".into()], per_100m2: 1.0, count: 1, apart: 8.0, model: String::new(), pose: "stand".into(), animal: "cow".into(), herd: "cows".into(), sound: 1, depth: 3.0, stick: true, ramp_width: 12.0, snap: false, line: false,
        }
    }
}

/// The map being edited, and everything about editing it that is not the
/// window: this part runs without one (script.rs, the tests).
pub struct Core {
    pub dir: PathBuf,
    pub s: State,
    pub saved: State,
    pub undo: Undo,
    pub sel: Vec<Sel>,
    pub tool: Tool,
    pub opts: Opts,
    pub world: World,
    pub lib: Library,
    /// points of a line, an area or a road not finished yet
    pub draft: Vec<Vec3>,
    /// the road being drawn, and whether at its start
    pub drawing: Option<(String, bool)>,
    /// copied things
    pub clip: sets::Set,
    /// map.json as we read or wrote it last
    pub disk: Option<(std::time::SystemTime, u64)>,
    /// where they are kept for the next map, too
    pub clip_file: Option<PathBuf>,
    /// the sets to put down: those that come with it, then the own ones
    pub sets: Vec<sets::Set>,
    /// what happened, for the message line: the text, whether it is a problem
    pub said: Option<(String, bool)>,
    /// what the base track has of its own (base.rs)
    pub own: Arc<Vec<base::Own>>,
    /// the base is one of the game's own tracks: the built map goes on using
    /// the game's files, so it is shared as a project only
    pub locked: bool,
    /// the window brings `world` up to date itself, on a thread
    pub lazy: bool,
}

impl Core {
    pub fn new(dir: PathBuf, s: State) -> Core {
        let lib = Library::load(&dir);
        let mut opts = Opts::default();
        // (the builder's library may know other names)
        let first = |g: &str, have: &str| lib.get(have).map(|(_, a)| a).or_else(|| lib.assets.iter().find(|a| a.group == g)).or(lib.assets.first()).map(|a| a.id.clone()).unwrap_or_default();
        opts.asset = first("Plants", "tree_oak");
        opts.row_asset = first("Barriers", "armco");
        opts.scatter.retain(|a| lib.get(a).is_some());
        if opts.scatter.is_empty() {
            opts.scatter.push(opts.asset.clone());
        }
        let mut c = Core {
            undo: Undo::new(&s), saved: s.clone(), s, dir, sel: Vec::new(), tool: Tool::Select, opts, world: World::new(), lib,
            draft: Vec::new(), drawing: None, clip: Default::default(), disk: None, clip_file: None, sets: Vec::new(), said: None, own: Default::default(), locked: false, lazy: false,
        };
        c.disk = project::seen(&c.dir);
        c.need_marks();
        c.sets = sets::delivered(&|a| c.lib.get(a).is_some());
        c.world.sync(&c.s);
        c
    }

    pub fn say(&mut self, t: impl Into<String>) {
        self.said = Some((t.into(), false));
    }

    pub fn warn(&mut self, t: impl Into<String>) {
        self.said = Some((t.into(), true));
    }

    /// One undo step of what was changed.
    pub fn commit(&mut self, name: &str) -> bool {
        self.fresh();
        self.undo.commit(name, &self.s, &self.sel)
    }

    /// The world as the map is now (unless the window sees to it).
    pub fn fresh(&mut self) {
        if !self.lazy || self.world.curves.len() != self.s.roads.len() {
            self.world.sync(&self.s);
        }
    }

    /// Back to the last step: a drag given up.
    pub fn revert(&mut self) {
        self.s = self.undo.last().clone();
        self.world.sync(&self.s);
    }

    pub fn undo(&mut self) -> bool {
        self.revert();
        self.stop_drawing();
        match self.undo.undo() {
            Some((n, s, sel)) => {
                (self.s, self.sel) = (s, sel);
                self.world.sync(&self.s);
                self.say(format!("Undone: {n}"));
                true
            }
            None => {
                self.say("Nothing to undo");
                false
            }
        }
    }

    pub fn redo(&mut self) -> bool {
        self.revert();
        match self.undo.redo() {
            Some((n, s, sel)) => {
                (self.s, self.sel) = (s, sel);
                self.world.sync(&self.s);
                self.say(format!("Done again: {n}"));
                true
            }
            None => {
                self.say("Nothing to do again");
                false
            }
        }
    }

    pub fn unsaved(&self) -> bool {
        !self.s.same(&self.saved)
    }

    pub fn save(&mut self) -> Result<(), String> {
        // (written by something else since: that version is kept)
        let other = self.disk.is_some() && self.disk != project::seen(&self.dir);
        project::save(&figures::for_builder(&self.s, &self.world), &self.dir, other)?;
        self.disk = project::seen(&self.dir);
        marks::write(&self.s, &self.dir).map_err(|e| format!("The road paint could not be written: {e}"))?;
        self.saved = self.s.clone();
        Ok(())
    }

    pub fn stop_drawing(&mut self) {
        self.draft.clear();
        self.drawing = None;
    }

    pub fn set_tool(&mut self, t: Tool) {
        if t != self.tool {
            self.stop_drawing();
            self.tool = t;
        }
    }
}
