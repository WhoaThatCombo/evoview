//! The editor's window side: the camera, the keys, a frame of it, driving
//! the map and building it. render.rs calls `start`, `event`, `frame`,
//! `draw` and `after`; the mouse on the map is tools.rs, the panels ui.rs.

use super::gpu::{Draw3, Overlay};
use super::gui::{Input, Keep};
use super::project::yaw_of;
use super::things::{Body, Things};
use super::{library, tools, ui, Core, Sel, EDITING};
use crate::hud::Hud;
use crate::track::{Collision, SurfaceDef};
use crate::trackdrive::{Ground, TrackDrive};
use glam::{Mat4, Vec3};
use std::collections::HashSet;
use std::path::PathBuf;
use std::sync::atomic::Ordering;
use std::sync::Arc;
use winit::event::{ElementState, MouseButton, MouseScrollDelta, WindowEvent};
use winit::keyboard::{KeyCode, PhysicalKey};

/// The camera: flying, or looking straight down.
pub struct Cam {
    pub pos: Vec3,
    /// radians; 0 looks along +z
    pub yaw: f32,
    pub pitch: f32,
    pub fov: f32,
    /// metres a second
    pub speed: f32,
    vel: Vec3,
    /// from above: the metres seen from top to bottom
    pub top: Option<f32>,
    /// on its way somewhere: from, to, how far (0..1)
    way: Option<((Vec3, f32, f32), (Vec3, f32, f32), f32)>,
}

const TOP_FOV: f32 = 0.6;
/// The editor's own view, up and down (radians).
pub const OWN_FOV: f32 = 0.87;

impl Cam {
    fn new() -> Cam {
        Cam { pos: Vec3::new(0.0, 40.0, -80.0), yaw: 0.0, pitch: -0.4, fov: OWN_FOV, speed: 40.0, vel: Vec3::ZERO, top: None, way: None }
    }

    pub fn fwd(&self) -> Vec3 {
        if self.top.is_some() {
            return Vec3::NEG_Y;
        }
        let (c, s) = (self.pitch.cos(), self.pitch.sin());
        Vec3::new(self.yaw.sin() * c, s, self.yaw.cos() * c)
    }

    pub fn right(&self) -> Vec3 {
        if self.top.is_some() { Vec3::NEG_X } else { self.fwd().cross(Vec3::Y).normalize_or(Vec3::X) }
    }

    pub fn up(&self) -> Vec3 {
        if self.top.is_some() { Vec3::Z } else { self.right().cross(self.fwd()) }
    }

    pub fn look_at(&mut self, eye: Vec3, at: Vec3) {
        let d = (at - eye).normalize_or(Vec3::Z);
        (self.pos, self.yaw, self.pitch) = (eye, d.x.atan2(d.z), d.y.clamp(-1.0, 1.0).asin().clamp(-1.54, 1.54));
        self.way = None;
        self.top = None;
        self.vel = Vec3::ZERO;
    }

    fn angle(&self) -> f32 {
        if self.top.is_some() { TOP_FOV } else { self.fov }
    }

    pub fn near(&self) -> f32 {
        match self.top {
            // (the hills are nearer than the ground looked at)
            Some(h) => (h * 0.4).max(1.0),
            None => 0.2,
        }
    }

    pub fn eye(&self) -> Vec3 {
        match self.top {
            Some(h) => self.pos + Vec3::Y * (h * 0.5 / (TOP_FOV * 0.5).tan()),
            None => self.pos,
        }
    }

    pub fn view_proj(&self, aspect: f32) -> Mat4 {
        Mat4::perspective_infinite_rh(self.angle(), aspect, self.near()) * Mat4::look_to_rh(self.eye(), self.fwd(), self.up())
    }

    /// The way from the eye through a spot of the picture (0..1, y down).
    pub fn ray(&self, x: f32, y: f32, aspect: f32) -> Vec3 {
        let t = (self.angle() * 0.5).tan();
        (self.fwd() + self.right() * ((x * 2.0 - 1.0) * t * aspect) + self.up() * ((1.0 - y * 2.0) * t)).normalize()
    }

    /// Metres a pixel covers at a distance.
    pub fn metres_a_pixel(&self, p: Vec3, h: f32) -> f32 {
        let d = (p - self.eye()).dot(self.fwd()).max(0.1);
        2.0 * d * (self.angle() * 0.5).tan() / h
    }

    /// Glides to a view.
    pub fn go(&mut self, eye: Vec3, at: Vec3) {
        let from = (self.pos, self.yaw, self.pitch);
        let top = self.top.is_some();
        self.look_at(eye, at);
        if !top {
            let to = (self.pos, self.yaw, self.pitch);
            (self.pos, self.yaw, self.pitch) = from;
            self.way = Some((from, to, 0.0));
        }
    }

    pub fn moving(&self) -> bool {
        self.way.is_some() || self.vel.length() > 0.02
    }
}

/// What render.rs has to know after a frame of the editor.
pub struct Frame {
    /// the editor's camera; None while driving
    pub view: Option<(Mat4, Vec3)>,
    /// what throws shadows has changed
    pub shadows: bool,
    /// the driving has just begun: the chase camera
    pub drive: bool,
    /// ... and the car is to follow this line by itself
    pub line: Option<Vec<Vec3>>,
    /// the traffic starts over: on these lanes (None: the track's own), so much of it
    pub traffic: Option<(Option<crate::traffic::Net>, f32)>,
    pub quit: bool,
    /// the window makes room for the game
    pub lower: bool,
    /// the weather changes: so much rain, at once
    pub rain: Option<f32>,
    /// the track's own scenery, when some of it is moved or gone
    pub scenery: Option<super::scenery::Changes>,
    /// the map's sounds, when they are others
    pub sounds: Option<Vec<crate::soundzone::Zone>>,
    /// the map as the game shows it, new (look.rs)
    pub look: Option<Box<super::look::Swap>>,
    /// other parts of it are left out
    pub look_mask: bool,
    /// away with it
    pub look_off: bool,
    /// its spare copies, for what it has not
    pub stand: Option<Vec<(f32, usize, Mat4)>>,
}

struct Gpu {
    hud: Hud,
    overlay: Overlay,
}

#[derive(Clone, PartialEq, Debug)]
pub enum Ask {
    /// changes from last time were not saved
    Restore,
    Quit,
    /// sharing the map; a map somebody sent (share.rs)
    Share,
    Coming,
    /// the car for test drives (cars.rs)
    Car,
    /// the older versions of the map
    Versions,
    /// the first start's tour, which step (tour.rs)
    Tour(u8),
}

/// The map brought up to date on a thread: a long road dragged about takes
/// longer to make than a frame.
struct Ahead {
    world: super::world::World,
    things: Things,
    tiles: super::gpu::Tiles,
}

type GroundJob = std::thread::JoinHandle<(u64, Arc<Ground>, f32)>;

pub struct Editor {
    pub c: Core,
    pub cam: Cam,
    pub inp: Input,
    pub held: HashSet<KeyCode>,
    pub keep: Keep,
    pub t: tools::Mouse,
    pub ui: ui::Ui,
    pub d3: Draw3,
    pub things: Things,
    gpu: Option<Gpu>,
    pub size: (u32, u32),
    /// driving the map
    pub driving: bool,
    /// Test was pressed: as soon as the ground is ready
    pub starting: bool,
    /// the car drives the lap by itself (scripts)
    pub auto: bool,
    base: Option<Collision>,
    defs: Vec<SurfaceDef>,
    ground: Option<GroundJob>,
    /// the traffic's lanes being made for a drive
    lanes: Option<std::thread::JoinHandle<crate::traffic::Net>>,
    /// the map the car's ground was made from
    ground_of: u64,
    solid_rev: u64,
    pub build: Option<super::building::Build>,
    pub ask: Option<Ask>,
    pub steps: super::extras::Steps,
    pub known: super::extras::Known,
    pub lift: Option<super::extras::Lift>,
    /// a place to show on the map this frame
    pub mark: Option<Vec3>,
    /// land or roads being brought in from a file (bring.rs)
    pub bring: Option<super::bring::Bring>,
    pub picking: Option<std::thread::JoinHandle<Option<PathBuf>>>,
    pub play: Option<(String, f32)>,
    /// the TV cameras following a car round
    pub tv: Option<super::putting::Tv>,
    pub tv_said: String,
    /// the lap's racing line, of which state of the roads
    pub line: Option<(u64, Arc<super::racing::RaceLine>)>,
    /// the line the AI is to drive
    pub auto_line: Option<Arc<super::racing::RaceLine>>,
    pub laps: super::racing::Laps,
    pub seed: u64,
    /// the roads and the ground the lamps were gathered for
    lamps_rev: u64,
    /// nobody else has this map open
    pub held_map: Option<super::project::Held>,
    /// older versions: when, where, roads and things
    pub versions: Vec<(u64, PathBuf, usize, usize)>,
    /// an autosave that did not work: said once
    unsafe_now: Arc<std::sync::Mutex<Option<String>>>,
    told_unsafe: bool,
    /// the map is heard while it is edited; the state it was made from
    pub listen: bool,
    heard: Option<super::project::State>,
    /// a wheel or a pad drives: its driver knows the way
    pub by_hand: bool,
    /// seconds driven, and where it began
    drove: (f32, Option<Vec3>),
    pub share: super::share::Share,
    pub coming: Option<super::packed::Head>,
    /// the game was started: this window goes down
    pub lower: bool,
    /// the game's people, animals and cars, as they come
    pub figs: super::figures::Figures,
    /// falling rain, 0..1; to be told to the picture
    pub rain: f32,
    rain_due: bool,
    /// the light before the map's picture was taken
    pic_was: (f64, f32),
    /// how many of the library's shapes the GPU has
    shapes: usize,
    script: Option<Script>,
    pub fps: f32,
    /// the lamps are on the GPU
    lit: bool,
    /// making a road anew takes longer than a frame has
    heavy: bool,
    ahead: Option<(u64, std::thread::JoinHandle<Ahead>)>,
    /// a drag is over: to be finished once the map is up to date
    ending: Option<&'static str>,
    /// the map's picture (preview.png) is older than the map
    pic_due: bool,
    /// frames of it drawn, unseen
    pic: Option<u32>,
    pic_rt: Option<Arc<wgpu::Texture>>,
    /// it was night, and the picture is by day
    pic_night: bool,
    /// closed: gone once the picture is made
    leaving: bool,
    pub cars: super::cars::Cars,
    /// the map as the game shows it
    pub look: super::look::Look,
    /// it was switched off: out of the scene with it
    look_gone: bool,
    /// the base track's things, which of them the map leaves out, and what
    /// that was made from
    pub scenery: Arc<super::scenery::Scenery>,
    pub scenery_gone: HashSet<String>,
    scenery_of: Option<super::project::State>,
    scenery_now: super::scenery::Changes,
    /// where the editor before this one looked from
    pub again: Option<String>,
    /// frames since the shadows were drawn anew
    since: u32,
    /// frames still to draw: what is on the screen is settled after them
    awake: u32,
    pub shadows: bool,
    pub quit: bool,
    saved_at: std::time::Instant,
    autosaved: super::project::State,
    pub toast: f32,
    /// a picture to write once this frame is done
    shot: Option<PathBuf>,
    /// the TV camera looked through
    pub through: Option<String>,
    /// seconds spent on: panels, mouse, map, things, shapes, lines (a script's `times`)
    prof: [f32; 6],
    prof_was: [f32; 6],
    /// where the car is, for a script's log
    car_said: String,
}

/// A script being run, a command after the other.
struct Script {
    lines: Vec<(usize, String)>,
    at: usize,
    wait: u32,
    failed: u32,
    /// mouse and key commands spread over frames
    queue: Vec<Input>,
    times: Vec<f32>,
    /// the same frames: seconds in each part of the editor
    parts: Vec<[f32; 6]>,
    clock: std::time::Instant,
    ran: f32,
    /// nobody touches anything until then: it should stop drawing
    rest: Option<std::time::Instant>,
}

impl Editor {
    pub fn new(c: Core) -> Editor {
        let mut cam = Cam::new();
        let (eye, at) = super::templates::first_view(&c);
        cam.look_at(eye, at);
        Editor {
            autosaved: c.s.clone(), c, cam, inp: Input::default(), held: HashSet::new(), keep: Keep::default(), t: tools::Mouse::default(), ui: ui::Ui::default(),
            d3: Draw3::default(), things: Things::default(), gpu: None, size: (1280, 720), driving: false, starting: false, auto: false, base: None, defs: Vec::new(),
            ground: None, lanes: None, ground_of: 0, solid_rev: 1, build: None, ask: None, tv: None, tv_said: String::new(), line: None, auto_line: None, laps: Default::default(), seed: 0x9E37_79B9_7F4A_7C15, listen: false, heard: None, lamps_rev: 0, held_map: None, versions: Vec::new(), unsafe_now: Default::default(), told_unsafe: false, by_hand: false, drove: (0.0, None), share: Default::default(), coming: None, lower: false, figs: Default::default(), rain: 0.0, rain_due: false, pic_was: (0.0, 0.0), shapes: 0, steps: Default::default(), known: Default::default(), lift: None, mark: None, bring: None, picking: None, play: None, script: None, fps: 60.0, lit: false, heavy: false, ahead: None, ending: None, pic_due: false, pic: None, pic_rt: None, pic_night: false, leaving: false, cars: Default::default(), look: Default::default(), look_gone: false, again: None, scenery: Default::default(), scenery_gone: Default::default(), scenery_of: None, scenery_now: Default::default(), since: 0, awake: 90, shadows: true, quit: false,
            saved_at: std::time::Instant::now(), toast: 0.0, shot: None, car_said: String::new(), prof: [0.0; 6], prof_was: [0.0; 6], through: None,
        }
    }

    pub fn set_script(&mut self, text: &str) {
        let lines = text.lines().enumerate().map(|(n, l)| (n + 1, l.split('#').next().unwrap_or("").trim().to_string())).filter(|l| !l.1.is_empty()).collect();
        self.script = Some(Script { lines, at: 0, wait: 30, failed: 0, queue: Vec::new(), times: Vec::new(), parts: Vec::new(), clock: std::time::Instant::now(), ran: 0.0, rest: None });
    }

    pub fn scripted(&self) -> bool {
        self.script.is_some()
    }

    /// Takes over from the loader: the pipelines, and what the base track is
    /// driven on.
    pub fn start(&mut self, device: &wgpu::Device, queue: &Arc<wgpu::Queue>, format: wgpu::TextureFormat, env: Option<&crate::track::TrackEnv>, td: Option<&mut TrackDrive>) {
        self.gpu = Some(Gpu { hud: Hud::new(device, format), overlay: Overlay::new(device, format) });
        let based = self.c.s.base_track().is_some();
        if let (Some(e), true) = (env, based) {
            self.base = e.collision.clone();
            self.defs = e.surface_defs.clone();
        }
        if let Some(td) = td {
            if based {
                self.c.world.base = Some(td.ground.clone());
                // (its roads lie on it: made again with it there)
                self.c.world.roads.clear();
                self.c.world.level = td.pos.y;
                self.ground_of = self.solid_rev;
            }
            put_away(td);
        }
        // (the sun where the game has it: by the track's place and the hour)
        crate::sky::activate();
        let grey = super::mesh::rgb(0x9aa3ad);
        super::gpu::scene(|s| {
            s.set_queue(queue.clone());
            for (i, a) in self.c.lib.assets.iter().enumerate() {
                s.body(device, Body::Asset(i as u32), &a.mesh);
            }
            s.body(device, Body::Car, &library::car_mesh(grey));
            s.body(device, Body::Person, &library::person_mesh(grey));
            s.body(device, Body::Camera, &library::camera_mesh(grey));
            let mut m = super::mesh::Mesh::default();
            m.ball(Vec3::ZERO, Vec3::splat(0.22), 1, 0.0, [1.0; 3], super::mesh::mat::GLOW);
            s.body(device, Body::Bulb, &m);
        });
        self.shapes = self.c.lib.assets.len();
        // (with the ground there, not in the air over it)
        let (eye, at) = super::templates::first_view(&self.c);
        self.cam.look_at(eye, at);
        if let Some(v) = self.again.take() {
            self.view_as(&v);
        }
        EDITING.store(true, Ordering::Relaxed);
    }

    /// The map is made from a track there was.
    pub fn based(&self) -> bool {
        self.c.s.base_track().is_some()
    }

    /// The map as the game shows it, or the simple view.
    pub fn game_look(&mut self, on: bool) {
        if on {
            self.look.on = self.look.can();
        } else {
            self.look.off();
            super::gpu::scene(|s| s.set_mask(None));
            (self.lit, self.shadows, self.look_gone) = (false, true, true);
        }
        self.known.plain = !on;
        if !self.scripted() {
            self.known.save();
        }
        self.wake();
    }

    /// What the look of the map is drawn with (render.rs).
    pub fn look_from(&mut self, g: super::look::Gfx) {
        self.look.own = self.c.dir.clone();
        let on = !self.scripted() && !self.known.plain;
        self.look.adds = self.based();
        self.look.start(g, on);
    }

    /// Something to show: keep drawing for a while.
    pub fn wake(&mut self) {
        self.awake = self.awake.max(45);
    }

    /// The sounds of the map, when they changed since they were last asked
    /// for and somebody hears them.
    fn sounds(&mut self) -> Option<Vec<crate::soundzone::Zone>> {
        let still = self.heard.as_ref().is_some_and(|h| std::sync::Arc::ptr_eq(&h.objects, &self.c.s.objects));
        if still || !(self.listen || self.driving) || self.inp.left {
            return None;
        }
        self.heard = Some(self.c.s.clone());
        Some(super::sounds::zones(&super::figures::for_builder(&self.c.s, &self.c.world)))
    }

    /// Nothing moves and nothing was touched: this frame need not be drawn.
    pub fn idle(&self) -> bool {
        let still = self.script.as_ref().map_or(true, |s| s.rest.is_some_and(|t| t > std::time::Instant::now()));
        !self.driving && self.awake == 0 && self.picking.is_none() && still && !self.listen && !self.share.busy() && !self.share.then && !self.figs.busy() && self.rain == 0.0 && !self.autosave_due() && !self.pic_wanted() && self.pic.is_none() && !self.look.due(&self.c.s)
    }

    /// A window event; true when it was the editor's.
    pub fn event(&mut self, e: &WindowEvent) -> bool {
        if self.scripted() {
            return matches!(e, WindowEvent::KeyboardInput { .. } | WindowEvent::MouseInput { .. } | WindowEvent::MouseWheel { .. } | WindowEvent::CursorMoved { .. });
        }
        // (being asked to draw is no reason to draw)
        if !matches!(e, WindowEvent::RedrawRequested) {
            self.wake();
            if self.pic.is_some() && !self.leaving && matches!(e, WindowEvent::KeyboardInput { .. } | WindowEvent::MouseInput { .. } | WindowEvent::MouseWheel { .. }) {
                self.picture_end();
            }
        }
        // closing the window during a drive: back to the map first, and asked
        if self.driving && matches!(e, WindowEvent::CloseRequested) && self.c.unsaved() {
            self.inp.keys.push(KeyCode::Escape);
            self.ask = Some(Ask::Quit);
            return true;
        }
        if self.driving {
            // the drive has the keys, but for the way back
            if let WindowEvent::KeyboardInput { event, .. } = e {
                if let (PhysicalKey::Code(KeyCode::Escape | KeyCode::F5), ElementState::Pressed, false) = (event.physical_key, event.state, event.repeat) {
                    self.inp.keys.push(KeyCode::Escape);
                    return true;
                }
            }
            return false;
        }
        match e {
            WindowEvent::CloseRequested => {
                if self.c.unsaved() && self.ask != Some(Ask::Quit) {
                    self.ask = Some(Ask::Quit);
                    return true;
                }
                // (closed again while it was asked: kept all the same)
                if self.c.unsaved() {
                    super::project::put_aside(Some(&self.c.s), &self.c.dir);
                }
                if self.pic_due && !self.leaving {
                    self.leave();
                    return true;
                }
                self.quit = true;
                false
            }
            WindowEvent::DroppedFile(p) => {
                self.bring_file(p.clone());
                true
            }
            WindowEvent::Focused(false) => {
                self.held.clear();
                (self.inp.ctrl, self.inp.shift, self.inp.alt) = (false, false, false);
                false
            }
            WindowEvent::KeyboardInput { event, .. } => {
                let down = event.state == ElementState::Pressed;
                if let PhysicalKey::Code(k) = event.physical_key {
                    match k {
                        KeyCode::ControlLeft | KeyCode::ControlRight => self.inp.ctrl = down,
                        KeyCode::ShiftLeft | KeyCode::ShiftRight => self.inp.shift = down,
                        KeyCode::AltLeft | KeyCode::AltRight => self.inp.alt = down,
                        _ => {}
                    }
                    if down {
                        self.held.insert(k);
                        self.inp.keys.push(k);
                    } else {
                        self.held.remove(&k);
                    }
                }
                if down {
                    if let Some(t) = event.text.as_ref() {
                        self.inp.text.extend(t.chars().filter(|c| !c.is_control()));
                    }
                }
                true
            }
            WindowEvent::MouseInput { state, button, .. } => {
                let down = *state == ElementState::Pressed;
                match button {
                    MouseButton::Left => {
                        self.inp.left = down;
                        if down {
                            self.inp.click = true;
                            self.inp.double = self.t.last_click.is_some_and(|(t, p)| t.elapsed().as_millis() < 380 && (p[0] - self.inp.m[0]).hypot(p[1] - self.inp.m[1]) < 6.0);
                            self.t.last_click = if self.inp.double { None } else { Some((std::time::Instant::now(), self.inp.m)) };
                        } else {
                            self.inp.up = true;
                        }
                    }
                    MouseButton::Right => {
                        self.inp.right = down;
                        if down { self.inp.rclick = true } else { self.inp.rup = true }
                    }
                    MouseButton::Middle => self.inp.middle = down,
                    _ => {}
                }
                true
            }
            WindowEvent::CursorMoved { position, .. } => {
                self.inp.m = [position.x as f32, position.y as f32];
                true
            }
            WindowEvent::MouseWheel { delta, .. } => {
                self.inp.wheel += match delta {
                    MouseScrollDelta::LineDelta(_, y) => *y,
                    MouseScrollDelta::PixelDelta(p) => p.y as f32 / 60.0,
                };
                true
            }
            _ => false,
        }
    }

    pub fn aspect(&self) -> f32 {
        self.size.0 as f32 / self.size.1.max(1) as f32
    }

    /// Where a spot of the map is on the screen, pixels.
    pub fn on_screen(&self, p: Vec3) -> Option<[f32; 2]> {
        let c = self.cam.view_proj(self.aspect()) * p.extend(1.0);
        (c.w > self.cam.near()).then(|| [(c.x / c.w * 0.5 + 0.5) * self.size.0 as f32, (0.5 - c.y / c.w * 0.5) * self.size.1 as f32])
    }

    pub fn mouse_ray(&self) -> (Vec3, Vec3) {
        (self.cam.eye(), self.cam.ray(self.inp.m[0] / self.size.0 as f32, self.inp.m[1] / self.size.1 as f32, self.aspect()))
    }

    /// One frame.
    pub fn frame(&mut self, device: &wgpu::Device, dt: f32, size: (u32, u32), td: Option<&mut TrackDrive>) -> Frame {
        self.size = size;
        self.awake = self.awake.saturating_sub(1);
        self.fps += (1.0 / dt.max(1e-4) - self.fps) * 0.05;
        let mut f = Frame { scenery: None, view: None, shadows: false, drive: false, line: None, traffic: None, quit: false, look: None, look_mask: false, look_off: std::mem::take(&mut self.look_gone), stand: None, lower: false, rain: std::mem::take(&mut self.rain_due).then_some(self.rain), sounds: None };
        if self.t.drag.is_none() {
            self.c.undo.note(&self.c.sel);
        }
        if self.picture_step(&mut f) {
            return f;
        }
        self.run_script(dt);
        if let Some(td) = td.as_ref().filter(|_| self.driving && self.script.is_some()) {
            self.car_said = format!("at ({:.1}, {:.1}, {:.1}), {:.0} km/h", td.pos.x, td.pos.y, td.pos.z, td.speed_kmh());
        }
        if self.driving {
            if self.inp.keys.contains(&KeyCode::Escape) {
                if let Some(td) = td {
                    self.back_from(td);
                    f.traffic = Some((None, 0.0));
                }
            } else {
                self.inp.keys.clear();
                if let Some(p) = td.as_ref().map(|t| t.pos) {
                    let from = *self.drove.1.get_or_insert(p);
                    // (the keys stay up until it has got going)
                    if p.distance(from) > 8.0 || self.drove.0 < 6.0 {
                        self.drove.0 += dt;
                    }
                    if let Some(t) = self.laps.step(p, dt) {
                        println!("edit: a lap in {}", super::racing::clock(t));
                    }
                }
                self.driving_hud();
                return f;
            }
        } else if let Some(td) = td {
            f.drive = self.test_step(td);
            if f.drive {
                f.shadows = true;
                self.heard = None;
                f.sounds = self.sounds();
                let k = self.c.s.meta.get("traffic").and_then(|t| t.get("density")).and_then(|v| v.as_f64()).unwrap_or(1.0) as f32;
                let net = self.lanes.take().and_then(|j| j.join().ok());
                // (a map with neither roads for it nor a track of its own has none)
                f.traffic = Some((net, k * crate::traffic::quantity_from_env().unwrap_or(1.0)));
                if std::mem::take(&mut self.auto) {
                    f.line = self.auto_line.take().map(|l| l.p.clone()).or_else(|| self.c.lap_line().map(|(_, l)| l.s.iter().step_by(3).map(|s| s.pos).collect()));
                }
                let mut items = self.items();
                self.figs.stand_in(&mut items);
                super::gpu::scene(|s| (s.items, s.loose, s.hot) = (items, 0, Vec::new()));
                self.clear_input();
                return f;
            }
        }
        // the panels first: what the mouse does there is not for the map
        let mut clock = std::time::Instant::now();
        let mut lap = |p: &mut [f32; 6], k: usize| {
            let n = std::time::Instant::now();
            p[k] += (n - std::mem::replace(&mut clock, n)).as_secs_f32();
        };
        let mut gpu = self.gpu.take();
        if let Some(g) = gpu.as_mut() {
            g.hud.begin(size.0, size.1);
            self.panels(&mut g.hud, dt);
            self.steps_box(&mut g.hud, dt);
            self.check_box(&mut g.hud, dt);
            self.profile_box(&mut g.hud, dt);
            self.bring_box(&mut g.hud, dt);
        }
        self.gpu = gpu;
        self.bring_step();
        lap(&mut self.prof, 0);
        if self.inp.click || !self.inp.keys.is_empty() {
            if let Some(n) = self.ending.take() {
                self.c.end_move(n);
            }
        }
        if self.keep.typing.is_none() && self.ask.is_none() && self.bring.is_none() {
            self.keys();
            self.fly(dt);
        }
        if self.through.is_some() && self.c.tool != super::Tool::Select {
            // (a tool is used with one's own eyes: a flyover's view as well)
            self.look_out();
        }
        self.d3.clear();
        self.mouse(dt);
        self.play_step(dt);
        self.tv_step(dt);
        self.draw_line();
        lap(&mut self.prof, 1);
        // what is drawn of the map
        let (mut edited, mut moved, mut tiles) = (false, false, Default::default());
        if let Some((rev, j)) = self.ahead.take() {
            if !j.is_finished() {
                self.ahead = Some((rev, j));
            } else if let (Ok(a), true) = (j.join(), rev == self.c.world.rev) {
                (self.c.world, self.things, tiles) = (a.world, a.things, a.tiles);
                (edited, moved) = (true, true);
            }
        }
        let fits = self.c.world.fits(&self.c.s);
        if self.heavy && !fits.0 && self.c.world.curves.len() == self.c.s.roads.len() {
            // a long road: on a thread, the view is a frame or two behind it
            if self.ahead.is_none() {
                let (mut world, mut things, s) = (self.c.world.clone(), self.things.clone(), self.c.s.clone());
                let lib = library::Library { assets: self.c.lib.assets.clone() };
                self.ahead = Some((world.rev, std::thread::spawn(move || {
                    let was = world.ground.clone();
                    world.sync(&s);
                    things.sync(&s.objects, &lib, &world);
                    let tiles = world.ground.as_ref().map_or(Default::default(), |g| super::gpu::tiles_ahead(was.as_ref(), g));
                    Ahead { world, things, tiles }
                })));
            }
            self.wake();
        } else {
            let t = std::time::Instant::now();
            edited |= self.c.world.sync(&self.c.s);
            lap(&mut self.prof, 2);
            self.heavy |= !fits.0 && t.elapsed().as_secs_f32() > 0.004;
            moved |= self.things.sync(&self.c.s.objects, &self.c.lib, &self.c.world);
            lap(&mut self.prof, 3);
            if let Some(n) = self.ending.take() {
                self.c.lazy = self.heavy;
                self.c.end_move(n);
                self.c.lazy = false;
                self.wake();
            }
        }
        if edited || moved {
            self.solid_rev += 1;
            self.wake();
        }
        // the map as the game shows it, and where it is another one by now
        let held = self.inp.left || self.t.drag.is_some() || self.ahead.is_some();
        let (look, turned) = self.look.step(&self.c.s, &self.c.world, &self.things, self.solid_rev, &self.ui.hidden, held);
        if look.is_some() || turned {
            super::gpu::scene(|s| s.set_mask(super::look::mask()));
            // (its lamps and the editor's)
            self.lit = false;
            self.shadows = true;
            self.wake();
        }
        (f.look, f.look_mask) = (look.map(Box::new), turned);
        let sea = self.c.s.meta.get("sea_level").and_then(|v| v.as_f64()).map(|v| v as f32);
        let mut items = self.items();
        let mut sh = std::mem::take(&mut self.shadows) || moved;
        // the lamps shine as they are put down
        let roads = std::mem::replace(&mut self.lamps_rev, self.c.world.rev) != self.c.world.rev;
        let lamps = (moved || roads || !self.lit).then(|| self.things.lamps(&self.c.s.objects, &self.c.lib, &self.c.world));
        self.lit = true;
        self.figs.stand_in(&mut items);
        let (mut loose, hot) = (self.t.ghosts.len(), self.hot_items());
        f.stand = self.look.stand_ins(&mut items, &mut loose, &self.c.lib);
        sh |= f.stand.is_some();
        let came = self.figs.step();
        if !came.is_empty() {
            self.wake();
        }
        super::gpu::scene(|s| {
            came.iter().for_each(|(k, m)| s.body(device, Body::Figure(*k), m));
            // shapes that came since: road paint in a new width
            for (i, a) in self.c.lib.assets.iter().enumerate().skip(self.shapes) {
                s.body(device, Body::Asset(i as u32), &a.mesh);
            }
            if let Some(l) = lamps {
                s.set_lamps(l);
            }
            sh |= s.sync(device, &self.c.world, sea, tiles);
            (s.items, s.loose, s.hot) = (items, loose, hot);
        });
        self.shapes = self.c.lib.assets.len();
        // while something is dragged the shadows follow every few frames
        // (a long road: now and then)
        self.since += 1;
        if sh && self.inp.left && self.since < if self.heavy { 20 } else { 6 } {
            self.shadows = true;
            sh = false;
        }
        if sh {
            self.since = 0;
        }
        f.shadows = sh;
        lap(&mut self.prof, 4);
        // (a flyover and the TV cameras show the map as the game will)
        if !self.filming() {
            self.draw_map(sea);
            self.labels();
        }
        lap(&mut self.prof, 5);
        self.autosave();
        self.make_ground();
        self.watch_build();
        self.share_step();
        self.cars_step();
        f.scenery = self.scenery_step();
        f.shadows |= f.scenery.is_some() && !self.inp.left;
        self.tour_step();
        f.sounds = self.sounds();
        f.lower = std::mem::take(&mut self.lower);
        if self.cam.moving() || self.starting || self.play.is_some() || self.tv.is_some() || self.build.as_ref().is_some_and(|b| b.busy()) || !self.held.is_empty() || self.inp.left || self.inp.right {
            self.wake();
        }
        self.clear_input();
        f.view = Some((self.cam.view_proj(self.aspect()), self.cam.eye()));
        f.quit = self.quit;
        f
    }

    pub fn with_hud(&mut self, f: impl FnOnce(&mut Editor, &mut Hud)) {
        if let Some(mut g) = self.gpu.take() {
            f(self, &mut g.hud);
            self.gpu = Some(g);
        }
    }

    /// A flyover or the TV cameras are played.
    pub fn filming(&self) -> bool {
        self.play.is_some() || self.tv.is_some()
    }

    fn clear_input(&mut self) {
        let i = &mut self.inp;
        (i.click, i.up, i.rclick, i.rup, i.double, i.wheel) = (false, false, false, false, false, 0.0);
        i.text.clear();
        i.keys.clear();
    }

    /// Every shape on the map with its colour: what is picked is lit, a
    /// hidden group is left out.
    fn items(&self) -> Vec<(Body, Mat4, [f32; 4])> {
        let picked: HashSet<&str> = self.c.sel.iter().map(|s| s.id()).collect();
        let hot = self.t.hover.as_ref().map(|s| s.id());
        let mut out = Vec::new();
        for o in self.c.s.objects.iter() {
            let k = super::kinds::kind(&o.kind);
            // driving: only what is really there
            let mark = (k.shape == super::kinds::Shape::Car && o.kind != "parked_car") || k.shape == super::kinds::Shape::Camera || o.kind == "light";
            if if self.driving || self.pic.is_some() || self.filming() { mark } else { self.ui.hidden.contains(k.group) } {
                continue;
            }
            let on = picked.contains(o.id.as_str());
            for i in self.things.of(&o.id) {
                // (looked through, a camera is not in its own way)
                if i.body == Body::Camera && i.at.w_axis.truncate().distance(self.cam.eye()) < 1.5 {
                    continue;
                }
                let mut t = i.tint;
                if on && self.pic.is_none() && !self.filming() {
                    t = [1.6, 0.75, 0.15, t[3].max(0.55)];
                } else if hot == Some(o.id.as_str()) {
                    // (a whole wood lit up is too much)
                    let k = if matches!(o.kind.as_str(), "scatter" | "crowd") { 0.08 } else { 0.3 };
                    t = [t[0] * 1.5 + 0.15, t[1] * 1.5 + 0.15, t[2] * 1.5 + 0.15, t[3].max(k)];
                }
                out.push((i.body, i.at, t));
            }
        }
        out.extend(self.t.ghosts.iter().copied());
        out
    }

    /// The shapes of what is picked or under the mouse, lit up.
    fn hot_items(&mut self) -> Vec<(Body, Mat4, [f32; 4])> {
        if !self.look.shown() || self.driving || self.pic.is_some() || self.filming() {
            return Vec::new();
        }
        let hot = self.t.hover.as_ref().map(|s| (s.id(), [1.0, 1.0, 1.0, 0.25]));
        let mut out: Vec<_> = self.c.sel.iter().map(|s| (s.id(), [1.6, 0.75, 0.15, 0.55])).chain(hot)
            .flat_map(|(id, t)| self.things.of(id).iter().map(move |i| (i.body, i.at, t))).collect();
        self.figs.stand_in(&mut out);
        out
    }

    /// Over the finished picture: lines and handles, then the panels.
    pub fn draw(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, enc: &mut wgpu::CommandEncoder, view: &wgpu::TextureView, depth: Option<&wgpu::TextureView>) {
        if self.pic.is_some() {
            return;
        }
        let (vp, near, size, driving) = (self.cam.view_proj(self.aspect()), self.cam.near(), self.size, self.driving);
        if let Some(g) = self.gpu.as_mut() {
            if !driving {
                g.overlay.draw(device, queue, enc, view, depth, vp, near, size, &self.d3);
            }
            let n = g.hud.upload(device, queue);
            g.hud.overlay(enc, view, n);
        }
    }

    // -------------------------------------------------------- the camera --

    fn fly(&mut self, dt: f32) {
        // (an eased way: slow, fast, slow)
        if let Some((a, b, t)) = self.cam.way.take() {
            let t = t + dt / 0.45;
            let e = { let t = t.min(1.0); t * t * (3.0 - 2.0 * t) };
            let dy = (b.1 - a.1 + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI;
            (self.cam.pos, self.cam.yaw, self.cam.pitch) = (a.0.lerp(b.0, e), a.1 + dy * e, a.2 + (b.2 - a.2) * e);
            if t < 1.0 {
                self.cam.way = Some((a, b, t));
            }
        }
        let on = |k: KeyCode| !self.inp.ctrl && self.held.contains(&k);
        let (mut d, c) = (Vec3::ZERO, &self.cam);
        let ahead = if c.top.is_some() { Vec3::Z } else { c.fwd() };
        for (k, v) in [(KeyCode::KeyW, ahead), (KeyCode::ArrowUp, ahead), (KeyCode::KeyS, -ahead), (KeyCode::ArrowDown, -ahead),
                       (KeyCode::KeyD, c.right()), (KeyCode::ArrowRight, c.right()), (KeyCode::KeyA, -c.right()), (KeyCode::ArrowLeft, -c.right()),
                       (KeyCode::KeyE, Vec3::Y), (KeyCode::KeyQ, Vec3::NEG_Y)] {
            if on(k) {
                d += v;
            }
        }
        let fast = if self.inp.shift { 4.0 } else if self.inp.alt { 0.2 } else { 1.0 };
        let speed = match self.cam.top {
            Some(h) => h * 0.9,
            None => self.cam.speed,
        };
        if d != Vec3::ZERO {
            self.cam.way = None;
        }
        let want = d.normalize_or_zero() * speed * fast;
        self.cam.vel += (want - self.cam.vel) * (1.0 - (-dt * 14.0).exp());
        if self.cam.vel.length() < 0.01 {
            self.cam.vel = Vec3::ZERO;
        }
        match self.cam.top {
            Some(h) => {
                let up = self.cam.vel.y / speed.max(1.0);
                self.cam.pos += Vec3::new(self.cam.vel.x, 0.0, self.cam.vel.z) * dt;
                self.cam.top = Some((h * (1.0 + up * dt * 1.5)).clamp(20.0, 20_000.0));
            }
            None => self.cam.pos += self.cam.vel * dt,
        }
        // not under the ground
        if self.cam.top.is_none() && self.cam.way.is_none() {
            if let Some(h) = self.c.world.probe(self.cam.pos.x, self.cam.pos.z, self.cam.pos.y + 1.0) {
                self.cam.pos.y = self.cam.pos.y.max(h.p.y + 0.4);
            } else if let Some((y, ..)) = self.c.world.ground.as_ref().and_then(|g| g.sample(self.cam.pos.x, self.cam.pos.z)) {
                self.cam.pos.y = self.cam.pos.y.max(y + 0.4);
            }
        }
    }

    /// Looks at what is picked (or, with nothing picked, at everything).
    pub fn focus(&mut self) {
        self.look_out();
        let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        let mut take = |p: Vec3, r: f32| {
            lo = lo.min(p - Vec3::splat(r));
            hi = hi.max(p + Vec3::splat(r));
        };
        for s in &self.c.sel {
            match s {
                Sel::Object(i) | Sel::Point(i, _) => if let Some(o) = self.c.s.object(i) {
                    take(o.pos, 3.0);
                    o.points().into_iter().for_each(|p| take(p, 1.0));
                },
                Sel::Road(i) => self.c.s.road(i).into_iter().flat_map(|r| r.nodes.iter()).for_each(|n| take(n.pos, 5.0)),
                Sel::Node(i, n) => self.c.s.road(i).and_then(|r| r.nodes.get(*n)).into_iter().for_each(|n| take(n.pos, 12.0)),
            }
        }
        if self.c.sel.is_empty() {
            self.c.s.roads.iter().flat_map(|r| r.nodes.iter()).for_each(|n| take(n.pos, 5.0));
            self.c.world.guides.iter().flat_map(|g| g.s.iter()).for_each(|n| take(n.pos, 5.0));
            self.c.s.objects.iter().for_each(|o| take(o.pos, 3.0));
        }
        if lo.x > hi.x {
            return;
        }
        let (mid, r) = ((lo + hi) * 0.5, (hi - lo).length() * 0.5);
        if let Some(h) = self.cam.top.as_mut() {
            *h = (r * 2.4).max(30.0);
            self.cam.pos = mid;
            return;
        }
        let mut f = self.cam.fwd();
        f.y = f.y.clamp(-0.8, -0.35);
        let d = (r * 1.15 / (self.cam.fov * 0.5).tan()).max(7.0);
        let mut eye = mid - f.normalize() * d;
        if let Some(h) = self.c.world.probe(eye.x, eye.z, f32::MAX) {
            eye.y = eye.y.max(h.p.y + 2.0);
        }
        self.cam.go(eye, mid);
        self.wake();
    }

    /// The mouse let go of what it moved. A long road is finished when the
    /// thread is done with it.
    pub fn end_drag(&mut self, name: &'static str) {
        if self.heavy && !self.c.world.fits(&self.c.s).0 {
            self.ending = Some(name);
        } else {
            self.c.end_move(name);
        }
    }

    /// Counts up with every change of the map.
    pub fn solid_rev(&self) -> u64 {
        self.solid_rev << 20 | self.c.undo.steps() as u64 & 0xf_ffff
    }

    pub fn is_night(&self) -> bool {
        !(6.0 * 60.0..20.0 * 60.0).contains(&crate::sky::clock().minutes)
    }

    /// Day or night over the map, to see its lamps.
    pub fn day_night(&mut self) {
        self.light(if self.is_night() { 14.5 * 60.0 } else { 22.5 * 60.0 }, self.rain);
    }

    /// The time of day and the weather over the map (nothing of the map's).
    pub fn light(&mut self, minutes: f64, rain: f32) {
        let mut c = crate::sky::clock();
        if (c.minutes - minutes).abs() > 0.01 {
            c.minutes = minutes.rem_euclid(1440.0);
            crate::sky::set(c);
            crate::sky::activate();
        }
        if rain != self.rain {
            (self.rain, self.rain_due) = (rain, true);
        }
        self.shadows = true;
        self.awake = 120;
    }

    /// The first road is drawn from above: from the grass one sees nothing of
    /// where it goes.
    pub fn first_road(&mut self) {
        if self.c.s.roads.is_empty() && self.c.s.base_track().is_none() && self.cam.top.is_none() {
            self.toggle_top();
            self.cam.top = Some(650.0);
        }
    }

    pub fn toggle_top(&mut self) {
        self.look_out();
        match self.cam.top {
            None => {
                let f = self.cam.fwd();
                let at = self.c.world.ray(self.cam.pos, f).map_or(self.cam.pos + f * 60.0, |h| h.p);
                let h = (at.distance(self.cam.pos) * 1.2).clamp(60.0, 4000.0);
                self.cam.way = None;
                (self.cam.pos, self.cam.top) = (at, Some(h));
            }
            Some(h) => {
                let (at, d) = (self.c.world.drop(self.cam.pos + Vec3::Y * 500.0), h * 0.75);
                let f = Vec3::new(self.cam.yaw.sin(), 0.0, self.cam.yaw.cos());
                self.cam.look_at(at - f * d * 0.8 + Vec3::Y * d * 0.6, at);
            }
        }
        self.wake();
    }

    /// The camera where a TV camera of the map stands, looking as it does.
    pub fn look_through(&mut self, id: &str) {
        if let Some(o) = self.c.s.object(id).cloned() {
            let at = super::things::target(&o, &self.c.world);
            self.cam.go(o.pos, at);
            self.cam.fov = o.f("fov_near", 40.0).to_radians().clamp(0.05, 1.6);
            self.through = Some(id.into());
            self.c.say("Through this camera (move the view, then \"Put it here\")");
        }
    }

    /// A TV camera (or the start of a flyover) put where the view is.
    pub fn put_here(&mut self, id: &str) {
        let (p, f) = (self.cam.pos, self.cam.fwd());
        self.c.s.edit(id, |o| {
            o.pos = p;
            o.yaw = yaw_of(f);
        });
        self.look_out();
        self.c.share_cameras();
        self.c.commit("Put the camera here");
    }

    /// Out of a TV camera, back to the editor's own eyes.
    pub fn look_out(&mut self) {
        if self.through.take().is_some() {
            self.cam.fov = OWN_FOV;
        }
    }

    fn play_step(&mut self, dt: f32) {
        let Some((id, t)) = self.play.clone() else { return };
        let keys = self.c.s.object(&id).map(|o| tools::flight(o)).unwrap_or_default();
        let end = keys.last().map_or(0.0, |k| k.3);
        if keys.len() < 2 || t > end {
            self.play = None;
            self.c.say("The flyover is over");
            return;
        }
        let (p, l, fov) = tools::flight_at(&keys, t);
        self.cam.look_at(p, l);
        self.cam.fov = fov.to_radians().clamp(0.1, 1.6);
        self.play = Some((id, t + dt));
        if self.inp.rclick || self.inp.keys.contains(&KeyCode::Escape) {
            self.play = None;
        }
        if self.play.is_none() {
            self.cam.fov = OWN_FOV;
        }
    }

    // ------------------------------------------------------- the keyboard --

    fn keys(&mut self) {
        use KeyCode as K;
        for k in self.inp.keys.clone() {
            let (ctrl, shift) = (self.inp.ctrl, self.inp.shift);
            // the list of keys, a flyover playing: only their own keys
            if self.ui.help && !matches!(k, K::Escape | K::F1) || self.play.is_some() && k != K::Space {
                continue;
            }
            match (ctrl, k) {
                (true, K::KeyZ) if shift => { self.c.redo(); }
                (true, K::KeyZ) => { self.c.undo(); }
                (true, K::KeyY) => { self.c.redo(); }
                (true, K::KeyS) => self.save(),
                (true, K::KeyC) => { self.c.copy(); }
                (true, K::KeyX) => { if self.c.copy() > 0 { self.c.delete(); } }
                (true, K::KeyV) => match self.t.at {
                    Some(h) => { self.c.paste(h.p); }
                    None => self.c.warn("Point at the map first"),
                },
                (true, K::KeyD) => { self.c.duplicate(); }
                (true, K::KeyA) => {
                    self.c.sel = self.c.s.objects.iter().filter(|o| !self.ui.hidden.contains(super::kinds::kind(&o.kind).group)).map(|o| Sel::Object(o.id.clone())).collect();
                    self.c.tool = super::Tool::Select;
                }
                (false, K::Delete) => { self.c.delete(); }
                (false, K::Backspace) => self.step_back(),
                (false, K::KeyF) => self.focus(),
                (false, K::KeyT) => self.toggle_top(),
                (false, K::KeyN) => self.day_night(),
                (false, K::KeyM) => { let r = self.cam.right(); self.c.mirror(r); }
                (false, K::KeyP) => self.ui.profile = !self.ui.profile,
                (false, K::KeyG) => {
                    self.c.opts.stick = !self.c.opts.stick;
                    let t = if self.c.opts.stick { "Things follow the ground when moved" } else { "Things keep their height when moved" };
                    self.c.say(t);
                }
                (false, K::End) => self.c.to_ground(),
                (false, K::KeyR) => self.c.turn_by(if shift { -15.0 } else { 15.0 }),
                (false, K::PageUp) => self.c.move_by(Vec3::Y * if shift { 1.0 } else { 0.1 }, true),
                (false, K::PageDown) => self.c.move_by(Vec3::NEG_Y * if shift { 1.0 } else { 0.1 }, true),
                (false, K::KeyL) => {
                    if let Some(Sel::Object(i)) = self.c.sel.first().cloned() {
                        self.look_through(&i);
                    }
                }
                (false, K::KeyH) => self.ui.off = !self.ui.off,
                (false, K::F1) => self.ui.help = !self.ui.help,
                (false, K::F5) if shift => self.ai_lap(),
                (false, K::F6) => self.show_cars(),
                (false, K::F5) => self.test(),
                (false, K::F9) => self.do_named("build"),
                (false, K::BracketLeft) => self.c.opts.radius = (self.c.opts.radius / 1.2).max(2.0),
                (false, K::BracketRight) => self.c.opts.radius = (self.c.opts.radius * 1.2).min(400.0),
                (false, K::Space) => self.space(),
                (false, K::Enter | K::NumpadEnter) => self.finish(),
                (false, K::Escape) => self.escape(),
                (false, K::Digit1) => self.c.set_tool(super::Tool::Select),
                (false, K::Digit2) => self.do_named("tool_road"),
                (false, K::Digit3) => self.c.set_tool(super::Tool::Brush(super::terrain::Brush::Raise)),
                _ => {}
            }
        }
    }

    pub fn save(&mut self) {
        match self.c.save() {
            Ok(()) => {
                self.c.say("Saved");
                self.pic_due = true;
            }
            Err(e) => {
                // somewhere at least: beside the settings, which may be on another disk
                let copy = self.known.rescue_dir().map(|d| d.join(format!("{}_{}", self.c.s.meta_str("id"), std::process::id()))).filter(|d| super::project::save(&self.c.s, d, false).is_ok());
                self.c.warn(match copy { Some(d) => format!("{e}. A copy of the map as it is now is in {}", d.display()), None => e });
            }
        }
    }

    pub fn leave(&mut self) {
        if self.pic_due && self.gpu.is_some() {
            self.leaving = true;
        } else {
            self.quit = true;
        }
    }

    // ---------------------------------------------------- the map's picture --

    /// Now is a good moment for it.
    fn pic_wanted(&self) -> bool {
        let calm = !self.scripted() && self.awake == 0 && self.ask.is_none() && self.bring.is_none() && self.keep.typing.is_none() && self.c.tool == super::Tool::Select && self.ahead.is_none();
        self.pic_due && (calm || self.leaving) && !self.driving
    }

    pub fn pic_due(&mut self) {
        self.pic_due = true;
    }

    /// preview.png of the project, for ACECM's page: a good view of the map
    /// with nothing of the editor in it. Drawn into a texture nobody sees, in
    /// a moment nothing is touched. True while it is being made.
    fn picture_step(&mut self, f: &mut Frame) -> bool {
        const TAKE: u32 = 8;
        if self.pic.is_none() {
            if !self.pic_wanted() {
                return false;
            }
            self.pic = Some(0);
            let m = crate::sky::clock().minutes;
            self.pic_night = !(9.0 * 60.0..18.0 * 60.0).contains(&m) || self.rain > 0.0;
            f.shadows = true;
            if self.pic_night {
                self.pic_was = (m, self.rain);
                self.light(14.5 * 60.0, 0.0);
            }
        }
        let n = self.pic.unwrap();
        self.pic = Some(n + 1);
        // (the light takes a moment to settle after a night)
        let take = if self.pic_night { TAKE + 40 } else { TAKE };
        if n <= take {
            let (eye, at) = super::templates::postcard(&self.c);
            let mut cam = Cam::new();
            cam.look_at(eye, at);
            f.view = Some((cam.view_proj(self.aspect()), eye));
            if n == 0 {
                let mut items = self.items();
                self.figs.stand_in(&mut items);
                super::gpu::scene(|s| s.items = items);
            }
            return true;
        }
        if n == take + 1 && self.leaving {
            self.quit = true;
        }
        if n == take + 1 {
            f.shadows = true;
            if std::mem::take(&mut self.pic_night) {
                self.light(self.pic_was.0, self.pic_was.1);
            }
            self.shadows = false;
        }
        if n > take + TAKE {
            self.picture_end();
        }
        false
    }

    fn picture_end(&mut self) {
        (self.pic, self.pic_rt, self.shadows) = (None, None, true);
        if std::mem::take(&mut self.pic_night) {
            self.light(self.pic_was.0, self.pic_was.1);
        }
        self.wake();
    }

    fn picture_taking(&self) -> bool {
        self.pic == Some(if self.pic_night { 49 } else { 9 })
    }

    /// Where an unseen frame is drawn.
    pub fn picture_target(&mut self, device: &wgpu::Device, w: u32, h: u32, format: wgpu::TextureFormat) -> Option<Arc<wgpu::Texture>> {
        self.pic?;
        if self.pic_rt.as_ref().map_or(true, |t| (t.width(), t.height()) != (w, h)) {
            self.pic_rt = Some(Arc::new(device.create_texture(&wgpu::TextureDescriptor {
                label: Some("map picture"), size: wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 }, mip_level_count: 1, sample_count: 1,
                dimension: wgpu::TextureDimension::D2, format, view_formats: &[],
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC | wgpu::TextureUsages::TEXTURE_BINDING,
            })));
        }
        self.pic_rt.clone()
    }

    /// The finished picture, made small and written beside the window.
    fn write_picture(&mut self, w: u32, h: u32, px: Vec<u8>) {
        self.pic_due = false;
        let to = self.c.dir.join("preview.png");
        let job = move || {
            let (ow, oh) = (640u32, 360u32);
            // the middle of it, 16 : 9
            let (cw, ch) = if w * 9 > h * 16 { (h as f32 * 16.0 / 9.0, h as f32) } else { (w as f32, w as f32 * 9.0 / 16.0) };
            let (x0, y0) = ((w as f32 - cw) * 0.5, (h as f32 - ch) * 0.5);
            let lin = |v: u8| (v as f32 / 255.0).powf(2.2);
            let mut out = vec![255u8; (ow * oh * 4) as usize];
            for y in 0..oh {
                for x in 0..ow {
                    let (ax, bx) = ((x0 + cw * x as f32 / ow as f32) as u32, (x0 + cw * (x + 1) as f32 / ow as f32) as u32);
                    let (ay, by) = ((y0 + ch * y as f32 / oh as f32) as u32, (y0 + ch * (y + 1) as f32 / oh as f32) as u32);
                    let (mut s, mut n) = ([0.0f32; 3], 0.0f32);
                    for v in ay..by.max(ay + 1).min(h) {
                        for u in ax..bx.max(ax + 1).min(w) {
                            let i = ((v * w + u) * 4) as usize;
                            (0..3).for_each(|k| s[k] += lin(px[i + k]));
                            n += 1.0;
                        }
                    }
                    let i = ((y * ow + x) * 4) as usize;
                    (0..3).for_each(|k| out[i + k] = ((s[k] / n.max(1.0)).powf(1.0 / 2.2) * 255.0 + 0.5) as u8);
                }
            }
            // (whole or not at all: the page may be reading it)
            let part = to.with_extension("part");
            crate::shot::write_png(&part, ow, oh, &out);
            if std::fs::rename(&part, &to).is_err() {
                let _ = std::fs::remove_file(&part);
            }
        };
        if self.leaving { job() } else { drop(std::thread::spawn(job)) }
    }

    fn autosave_due(&self) -> bool {
        self.saved_at.elapsed().as_secs() >= 30 && !self.scripted() && self.c.unsaved() && !self.autosaved.same(&self.c.s)
    }

    fn autosave(&mut self) {
        if let Some(e) = self.unsafe_now.lock().unwrap().take().filter(|_| !self.told_unsafe) {
            self.told_unsafe = true;
            self.c.warn(format!("Your changes cannot be kept safe meanwhile: {e}. Save the map somewhere with room"));
        }
        if self.inp.left || !self.autosave_due() {
            return;
        }
        self.keep_safe();
    }

    /// The map as it is, beside the saved one: at any moment there may be no
    /// other.
    fn keep_safe(&mut self) {
        if self.scripted() || !self.c.unsaved() || self.autosaved.same(&self.c.s) {
            return;
        }
        self.saved_at = std::time::Instant::now();
        self.autosaved = self.c.s.clone();
        // (beside the window: a big ground takes a moment to write)
        let (s, d) = (self.c.s.clone(), self.c.dir.clone());
        let (after, bad) = (super::project::saves(), self.unsafe_now.clone());
        std::thread::spawn(move || if let Err(e) = super::project::autosave(&s, &d, after) {
            eprintln!("edit: {e}");
            *bad.lock().unwrap() = Some(e);
        });
    }

    // ----------------------------------------------------------- driving --

    /// One of the track's things becomes the map's.
    pub fn take_thing(&mut self, i: usize) {
        let Some(p) = self.scenery.list.get(i) else { return };
        let k = super::scenery::key(&p.path, p.at.w_axis.truncate());
        self.c.take_scenery(self.scenery.object(i), k);
        self.wake();
    }

    /// What is changed about the track's scenery, when that is not what is
    /// drawn already.
    fn scenery_step(&mut self) -> Option<super::scenery::Changes> {
        if self.scenery.list.is_empty() {
            return None;
        }
        let same = self.scenery_of.as_ref().is_some_and(|s| Arc::ptr_eq(&s.objects, &self.c.s.objects) && Arc::ptr_eq(&s.removed, &self.c.s.removed) && Arc::ptr_eq(&s.roads, &self.c.s.roads));
        if same {
            return None;
        }
        let any = |s: &super::project::State| !s.roads.is_empty() || s.objects.iter().any(|o| matches!(o.kind.as_str(), "scenery" | "clear_area")) || s.removed.iter().any(|r| r.contains(" @ "));
        let due = any(&self.c.s) || self.scenery_of.as_ref().is_some_and(any);
        let was_due = self.scenery_of.is_some();
        self.scenery_of = Some(self.c.s.clone());
        if !(due || !was_due && !self.scenery_now.areas.is_empty()) {
            return None;
        }
        self.scenery_gone = self.c.s.removed.iter().cloned().collect();
        let mown = self.c.world.curves.iter().flat_map(|c| super::scenery::mown(c)).collect();
        let was = std::mem::take(&mut self.scenery_now.areas);
        self.scenery_now = self.scenery.changes(&self.c.s, mown);
        // (a million tufts of grass are not gone through while an outline or a
        // road is dragged: once it is let go)
        if self.inp.left && was != self.scenery_now.areas {
            self.scenery_now.areas = was;
            self.scenery_of = None;
        }
        self.solid_rev += 1;
        self.wake();
        Some(self.scenery_now.clone())
    }

    /// The driving ground made again on a thread once the map rests.
    fn make_ground(&mut self) {
        if self.ground_of == self.solid_rev || self.ground.is_some() || !(self.starting || self.awake < 5) {
            return;
        }
        let (rev, w, objs, base, defs) = (self.solid_rev, self.c.world.clone(), self.c.s.objects.clone(), self.base.clone(), self.defs.clone());
        let (things, ch) = (self.scenery.clone(), self.scenery_now.clone());
        // (the library is not cloned: its shapes are)
        let lib = library::Library { assets: self.c.lib.assets.clone() };
        self.ground = std::thread::Builder::new().name("edit ground".into()).spawn(move || {
            let t = std::time::Instant::now();
            let base = base.map(|b| if ch.list.is_empty() && ch.areas.is_empty() { b } else { things.solid(&b, &ch) });
            let (c, d) = w.collision(base.as_ref(), &defs, &objs, &lib);
            let g = Arc::new(Ground::new(&c, &d));
            (rev, g, t.elapsed().as_secs_f32())
        }).ok();
    }

    /// Drives the map: as soon as its ground is ready.
    pub fn test(&mut self) {
        // (nothing is kept while it is driven, and the physics is another program)
        self.keep_safe();
        self.look_out();
        self.c.stop_drawing();
        self.starting = true;
        let plan = super::lanes::plan(&self.c);
        if plan.is_some() || self.c.s.base_track().is_none() {
            self.lanes = Some(std::thread::spawn(move || {
                let t = std::time::Instant::now();
                let n = crate::traffic::Net::from_scene(&plan.map_or(Vec::new(), |p| p.scene()));
                if !n.lanes.is_empty() {
                    println!("edit: traffic in {:.2} s: {}", t.elapsed().as_secs_f32(), n.report());
                }
                n
            }));
        }
        self.wake();
    }

    fn test_step(&mut self, td: &mut TrackDrive) -> bool {
        if self.ground.as_ref().is_some_and(|g| g.is_finished()) {
            if let Some(Ok((rev, g, s))) = self.ground.take().map(|j| j.join()) {
                println!("edit: the ground to drive on made in {s:.2} s");
                td.ground = g;
                self.ground_of = rev;
            }
        }
        if !self.starting || self.ground_of != self.solid_rev || self.lanes.as_ref().is_some_and(|j| !j.is_finished()) {
            return false;
        }
        self.starting = false;
        let ai = if self.auto { self.ai_place() } else { None };
        let Some((at, yaw)) = ai.or_else(|| self.test_place()) else {
            self.c.warn("There is no ground or road here to drive on: point the view at one");
            return false;
        };
        if !td.place_from(at, yaw.to_radians(), 1.5) {
            self.c.warn("The car finds no ground there");
            return false;
        }
        println!("edit: driving from ({:.1}, {:.1}, {:.1}), heading {yaw:.0}", td.pos.x, td.pos.y, td.pos.z);
        self.held.clear();
        self.laps = super::racing::Laps::new(&self.c);
        (self.by_hand, self.drove) = (self.auto, (0.0, None));
        self.driving = true;
        self.steps.driven = true;
        EDITING.store(false, Ordering::Relaxed);
        true
    }

    /// Where a drive starts: a picked place, else the road looked at, else
    /// the ground there.
    fn test_place(&self) -> Option<(Vec3, f32)> {
        if let Some(o) = self.c.sel.first().and_then(|s| self.c.s.object(s.id())).filter(|o| super::kinds::kind(&o.kind).shape == super::kinds::Shape::Car && o.kind != "parked_car") {
            return Some((o.pos, o.yaw));
        }
        let f = self.cam.fwd();
        let ahead = self.c.world.ray(self.cam.eye(), f).filter(|h| h.on != super::world::On::Nothing).map(|h| h.p)
            .or_else(|| self.c.world.probe(self.cam.pos.x, self.cam.pos.z, f32::MAX).map(|h| h.p));
        let at = ahead.or_else(|| self.c.lap_line().map(|l| l.1.s[0].pos))?;
        let look = if self.cam.top.is_some() { Vec3::new(self.cam.yaw.sin(), 0.0, self.cam.yaw.cos()) } else { f };
        // a yard one looks at is meant; from open country it is the nearest road
        let yard = self.c.s.terrain.as_ref().and_then(|t| t.sample(at.x, at.z)).is_some_and(|s| matches!(s.2, 6 | 7));
        let under = Vec3::new(self.cam.pos.x, at.y, self.cam.pos.z);
        let road = self.c.world.along(at, if yard { 25.0 } else { 300.0 }).or_else(|| self.c.world.along(under, if yard { 0.0 } else { 300.0 }));
        Some(match road {
            // the way looked, on the right of a road with two directions
            Some(s) => {
                let back = s.fwd.dot(look) < 0.0;
                let one_way = self.c.s.roads.iter().zip(&self.c.world.curves).find(|(_, c)| c.nearest(s.pos).is_some_and(|(i, u, _)| c.lerp(i, u).pos.distance(s.pos) < 0.1)).map_or(true, |(r, _)| r.lanes.1 == 0);
                let back = back && !one_way;
                let side = if one_way { 0.0 } else { s.width * 0.25 * if back { -1.0 } else { 1.0 } };
                (s.at(side, 0.0), yaw_of(if back { -s.fwd } else { s.fwd }))
            }
            None => (at, yaw_of(Vec3::new(look.x, 0.0, look.z).normalize_or(Vec3::Z))),
        })
    }

    fn back_from(&mut self, td: &mut TrackDrive) {
        let (p, f) = (td.pos, td.forward());
        let f = Vec3::new(f.x, 0.0, f.z).normalize_or(Vec3::Z);
        self.cam.look_at(p - f * 9.0 + Vec3::Y * 4.0, p + f * 6.0);
        put_away(td);
        self.driving = false;
        self.shadows = true;
        self.held.clear();
        EDITING.store(true, Ordering::Relaxed);
        self.c.say("Back at the car's place");
        self.wake();
    }

    fn driving_hud(&mut self) {
        let size = self.size;
        let laps = self.laps.clone();
        // the keys, until somebody has driven a while with them
        let keys = if self.by_hand { 0.0 } else { (14.0 - self.drove.0).clamp(0.0, 1.0) };
        self.with_hud(|_, hud| {
            hud.begin(size.0, size.1);
            ui::driving(hud, size, &laps, keys);
        });
    }

    // ----------------------------------------------------------- scripts --

    /// The script's next commands, until one needs a frame.
    fn run_script(&mut self, dt: f32) {
        let Some(mut s) = self.script.take() else { return };
        // (by the clock: a script's steps are even whatever a frame takes)
        let now = std::time::Instant::now();
        s.times.push((now - std::mem::replace(&mut s.clock, now)).as_secs_f32());
        let p = std::mem::replace(&mut self.prof_was, self.prof);
        s.parts.push(std::array::from_fn(|k| self.prof[k] - p[k]));
        s.ran += dt;
        if self.ending.is_some() {
            // (a drag still being finished)
            self.script = Some(s);
            return;
        }
        if self.shot.is_some() {
            // (taken after this frame)
            self.script = Some(s);
            return;
        }
        if !s.queue.is_empty() {
            let i = s.queue.remove(0);
            self.inp = i;
            self.script = Some(s);
            return;
        }
        if let Some(t) = s.rest {
            if t > now {
                self.script = Some(s);
                return;
            }
            println!("EDIT rest: {} frame(s) drawn", s.times.len());
            s.rest = None;
        }
        if s.wait > 0 {
            s.wait -= 1;
            self.script = Some(s);
            return;
        }
        while s.at < s.lines.len() {
            let (n, l) = s.lines[s.at].clone();
            s.at += 1;
            let w: Vec<&str> = l.split_whitespace().collect();
            let f = |i: usize| w.get(i).and_then(|v| v.parse::<f32>().ok()).unwrap_or(0.0);
            let mut base = self.inp.clone();
            (base.click, base.up, base.rclick, base.rup, base.double, base.wheel) = Default::default();
            base.keys.clear();
            base.text.clear();
            let mut stop = true;
            let mut bad: Option<String> = None;
            match w[0] {
                "wait" => s.wait = f(1).max(1.0) as u32,
                "rest" => {
                    s.times.clear();
                    s.parts.clear();
                    s.rest = Some(std::time::Instant::now() + std::time::Duration::from_secs_f32(f(1).clamp(0.5, 60.0)));
                }
                "cam" => {
                    let near = |x: f32, y: f32, z: f32| Vec3::new(x, y + self.c.world.probe(x, z, f32::MAX).map_or(0.0, |h| h.p.y), z);
                    // (heights over the ground there)
                    let (a, b) = (near(f(1), f(2), f(3)), near(f(4), f(5), f(6)));
                    self.cam.look_at(a, b);
                }
                // (as it is, not over the ground: into a tunnel)
                "eye" => {
                    self.cam.top = None;
                    self.cam.look_at(Vec3::new(f(1), f(2), f(3)), Vec3::new(f(4), f(5), f(6)));
                }
                "top" => {
                    self.cam.pos = Vec3::new(f(1), 0.0, f(2));
                    self.cam.pos.y = self.c.world.probe(f(1), f(2), f32::MAX).map_or(0.0, |h| h.p.y);
                    self.cam.top = Some(f(3).max(20.0));
                }
                // the angle of view, up and down, degrees
                "fov" => self.cam.fov = f(1).clamp(5.0, 120.0).to_radians(),
                "focus" => self.focus(),
                "shot" => {
                    let p = PathBuf::from(w[1..].join(" "));
                    let p = if p.is_absolute() { p } else { crate::envc::var_os("EVOVIEW_EDIT_SHOTS").map(PathBuf::from).unwrap_or_else(|| self.c.dir.clone()).join(p) };
                    self.shot = Some(p);
                }
                // pixels, or a place on the map: mouse @x,z
                "mouse" | "click" | "press" | "release" | "rclick" | "double" => {
                    let m = match w.get(1).and_then(|p| p.strip_prefix('@')) {
                        Some(p) => {
                            let q: Vec<f32> = p.split(',').filter_map(|v| v.parse().ok()).collect();
                            let g = self.c.world.drop(Vec3::new(q[0], 1.0e5, q[1]));
                            self.on_screen(g + Vec3::Y * q.get(2).copied().unwrap_or(0.0))
                        }
                        // (or a spot on the handles: ^x,0.8 ^z ^y; ^t,30 the ring at 30 degrees)
                        None if w.get(1).is_some_and(|p| p.starts_with('^')) => self.handle_spot(&w[1][1..]),
                        // (or parts of the picture: %0.5,0.5)
                        None if w.get(1).is_some_and(|p| p.starts_with('%')) => {
                            let q: Vec<f32> = w[1][1..].split(',').filter_map(|v| v.parse().ok()).collect();
                            (q.len() == 2).then(|| [q[0] * self.size.0 as f32, q[1] * self.size.1 as f32])
                        }
                        None if w.len() > 2 => Some([f(1), f(2)]),
                        None => Some(self.inp.m),
                    };
                    match m {
                        None => bad = Some("that place is behind the camera".into()),
                        Some(m) => {
                            let mv = Input { m, ..base.clone() };
                            s.queue.push(mv.clone());
                            let dn = Input { left: true, click: true, double: w[0] == "double", ..mv.clone() };
                            let up = Input { left: false, up: true, ..mv.clone() };
                            match w[0] {
                                "click" | "double" => s.queue.extend([dn, up, Input { left: false, ..mv }]),
                                "press" => s.queue.extend([dn, Input { left: true, ..mv }]),
                                "release" => s.queue.extend([up, Input { left: false, ..mv }]),
                                "rclick" => s.queue.extend([Input { right: true, rclick: true, ..mv.clone() }, Input { right: false, rup: true, ..mv.clone() }, Input { right: false, ..mv }]),
                                _ => {}
                            }
                        }
                    }
                }
                "wheel" => s.queue.extend([Input { wheel: f(1), ..base.clone() }, base]),
                "hold" => {
                    // ctrl, shift, alt or none, until the next one
                    self.inp.ctrl = w.contains(&"ctrl");
                    self.inp.shift = w.contains(&"shift");
                    self.inp.alt = w.contains(&"alt");
                }
                "key" => match w.get(1).and_then(|k| key_named(k)) {
                    Some(k) => s.queue.extend([Input { keys: vec![k], ..base.clone() }, base]),
                    None => bad = Some("no such key".into()),
                },
                "type" => s.queue.extend([Input { text: w[1..].join(" "), ..base.clone() }, base]),
                "ui" => {
                    match w.get(1).copied() {
                        Some("group") => self.ui.group = f(2) as usize,
                        Some("open") => { self.keep.open.insert(w[2..].join(" ")); }
                        Some("help") => self.ui.help = !self.ui.help,
                        Some("hide") => self.ui.off = !self.ui.off,
                        _ => bad = Some("ui: group, open, help or hide".into()),
                    }
                }
                // the map's picture now (preview.png)
                "picture" => {
                    (self.pic_due, self.pic) = (true, Some(0));
                    self.shadows = true;
                    s.wait = 30;
                }
                // land or roads from a file, by its box
                "file" => self.bring_file(PathBuf::from(l.split_once(' ').map_or("", |x| x.1.trim()))),
                "read" => {
                    if matches!(self.bring, Some(super::bring::Bring::Reading(..))) {
                        s.at -= 1;
                        s.wait = 5;
                    }
                }
                // the map as the game shows it: gamelook on | off
                "gamelook" => {
                    if w.get(1) == Some(&"off") { self.game_look(false) } else if self.look.can() { self.game_look(true) } else { bad = Some("there is no builder (EVOVIEW_MAP_BUILDER)".into()) }
                }
                "steps" => self.steps.on = true,
                "light" => self.light(f(1) as f64 * 60.0, f(2)),
                "lightbox" => self.ui.light = !self.ui.light,
                "ailap" => self.ai_lap(),
                "tv" => self.play_cameras(),
                "keepset" => self.keep_set(l.split_once(' ').map_or("", |x| x.1)),
                "aiopt" => self.c.opts.line = w.get(1) != Some(&"0"),
                "details" => self.ui.build_details = !self.ui.build_details,
                "check" => self.check_now(),
                "listen" => self.listen = !self.listen,
                "tour" => self.ask = Some(Ask::Tour(f(1) as u8)),
                "versions" => self.show_versions(),
                // takething <x> <z> [part of its name]: the nearest of the track's things
                "takething" => {
                    let p = Vec3::new(f(1), 0.0, f(2));
                    let n = w.get(3).copied().unwrap_or("");
                    let i = (0..self.scenery.list.len()).filter(|i| self.scenery.list[*i].path.to_lowercase().contains(n))
                        .min_by(|a, b| { let d = |i: &usize| super::ops::flat(self.scenery.list[*i].at.w_axis.truncate(), p); d(a).total_cmp(&d(b)) });
                    match i {
                        Some(i) => { println!("edit: took {} at {:.1?}", self.scenery.list[i].path, self.scenery.list[i].at.w_axis.truncate()); self.take_thing(i) }
                        None => bad = Some("no such thing".into()),
                    }
                }
                "cars" => self.show_cars(),
                "usecar" => self.take_car(w.get(1).copied().unwrap_or("")),
                "share" => self.share(),
                "sharetrack" => self.share_track(),
                "packto" => self.share_project(Some(l.split_once(' ').map_or("", |x| x.1.trim()).into())),
                "ask" => self.ask = Some(if w.get(1) == Some(&"restore") { Ask::Restore } else { Ask::Quit }),
                "autosave" => {
                    if let Err(e) = super::project::autosave(&self.c.s, &self.c.dir, super::project::saves()) {
                        bad = Some(e);
                    }
                }
                "test" => {
                    self.auto = w.get(1) == Some(&"auto");
                    self.test();
                }
                // seconds of driving: the car goes by itself (EVOVIEW_DRIVE_LINE)
                "drive" => {
                    if self.driving {
                        s.wait = (f(1) * 60.0) as u32;
                        println!("EDIT car {}", self.car_said);
                    } else { bad = Some("not driving".into()) }
                }
                "back" => s.queue.push(Input { keys: vec![KeyCode::Escape], ..base }),
                "until" => {
                    // until driving | built, 60 s at most
                    let done = match w.get(1).copied() {
                        Some("driving") => self.driving,
                        Some("gamelook") => self.look.current(&self.c.s) && !self.look.busy() || !self.look.wanted(&self.c.s),
                        Some("built") => self.build.as_ref().map_or(true, |b| !b.busy()),
                        _ => true,
                    };
                    if !done && s.ran < 1800.0 {
                        s.at -= 1;
                        s.wait = 5;
                    }
                }
                "built" => {
                    if let Some(b) = &self.build {
                        b.lines.lock().unwrap().iter().for_each(|l| println!("BUILD {l}"));
                        if b.ok != Some(true) {
                            bad = Some("the build failed".into());
                        }
                    }
                }
                "build" => self.start_build(),
                "evo" => self.drive_in_evo(),
                "look" => {
                    let id = w.get(1).copied().unwrap_or("").to_string();
                    self.look_through(&id);
                    s.wait = 40;
                }
                "view" => {
                    // the camera's view into a flyover
                    let (p, f) = (self.cam.pos, self.cam.fwd());
                    let fov = self.cam.fov.to_degrees();
                    let id = w.get(1).map(|s| s.to_string());
                    let at = self.c.world.ray(p, f).map_or(p + f * 60.0, |h| h.p);
                    println!("  {}", self.c.flyover_key(id.as_deref(), p, at, fov));
                }
                // frame times since the last one
                "times" => {
                    let mut v = std::mem::take(&mut s.times);
                    let parts = std::mem::take(&mut s.parts);
                    let mut slow: Vec<usize> = (5.min(v.len())..v.len()).filter(|i| v[*i] > 0.016).collect();
                    slow.sort_by(|a, b| v[*b].total_cmp(&v[*a]));
                    let slow: Vec<String> = slow.iter().take(4).map(|&i| format!("frame {i}: {:.0} ms, the editor's part {:.1} {:.1?}", v[i] * 1e3, parts[i].iter().sum::<f32>() * 1e3, parts[i].map(|p| (p * 1e4).round() / 10.0))).collect();
                    v.drain(..v.len().min(5));
                    v.sort_by(|a, b| a.total_cmp(b));
                    if !v.is_empty() {
                        let mean = v.iter().sum::<f32>() / v.len() as f32;
                        let (d, t) = super::gpu::scene(|s| s.drawn).unwrap_or_default();
                        println!("EDIT times {}: {} frames, mean {:.2} ms, 95 % {:.2} ms, worst {:.2} ms; the map {d} draws, {} k triangles", w[1..].join(" "), v.len(), mean * 1e3,
                                 v[(v.len() - 1) * 95 / 100] * 1e3, v[v.len() - 1] * 1e3, t / 1000);
                        slow.iter().for_each(|l| println!("     slow: {l}"));
                        self.prof_was = [0.0; 6];
                        let p = std::mem::take(&mut self.prof).map(|p| p * 1e3 / v.len() as f32);
                        println!("     editor: panels {:.2}, mouse {:.2}, map {:.2}, things {:.2}, shapes {:.2}, lines {:.2} ms a frame", p[0], p[1], p[2], p[3], p[4], p[5]);
                    }
                }
                "quit" => {
                    s.at = s.lines.len();
                }
                _ => {
                    stop = false;
                    match super::script::run(&mut self.c, &l) {
                        Some(Ok(r)) => println!("EDIT {n}: {l}{}", if r.is_empty() { String::new() } else { format!(" -> {r}") }),
                        Some(Err(e)) => bad = Some(e),
                        None => bad = Some("no such command".into()),
                    }
                }
            }
            if let Some(e) = bad {
                println!("EDIT FAILED line {n}: {l}: {e}");
                s.failed += 1;
            }
            if stop && s.at < s.lines.len() {
                self.script = Some(s);
                return;
            }
        }
        if self.shot.is_none() && s.queue.is_empty() && s.wait == 0 && s.rest.is_none() {
            println!("EDIT script done: {} command(s), {} failed", s.lines.len(), s.failed);
            if s.failed > 0 {
                super::FAILED.store(true, Ordering::Relaxed);
            }
            self.quit = true;
        }
        self.script = Some(s);
    }

    /// After the frame went to the GPU: a script's picture of it.
    pub fn after(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, target: &wgpu::Texture) {
        if let (true, Some(t)) = (self.picture_taking(), self.pic_rt.clone()) {
            let (w, h, mut px) = crate::fxgpu::read_rgba(device, queue, &t);
            if matches!(t.format(), wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb) {
                px.chunks_exact_mut(4).for_each(|p| p.swap(0, 2));
            }
            self.write_picture(w, h, px);
        }
        if let Some(p) = self.shot.take() {
            let (w, h, mut px) = crate::fxgpu::read_rgba(device, queue, target);
            if matches!(target.format(), wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb) {
                px.chunks_exact_mut(4).for_each(|p| p.swap(0, 2));
            }
            crate::shot::write_png(&p, w, h, &px);
            if let Some(s) = self.script.as_mut() {
                // (writing the picture is not a slow frame)
                s.clock = std::time::Instant::now();
            }
        }
    }
}

/// The car out of sight, its wheels with it: 90 km off (`nudge` keeps to the
/// level).
fn put_away(td: &mut TrackDrive) {
    td.nudge(Vec3::new(90_000.0 - td.pos.x, 0.0, 0.0), -td.vel(), 0.0);
}

fn key_named(n: &str) -> Option<KeyCode> {
    use KeyCode as K;
    Some(match n.to_ascii_lowercase().as_str() {
        "esc" => K::Escape, "enter" => K::Enter, "space" => K::Space, "delete" => K::Delete, "backspace" => K::Backspace, "tab" => K::Tab,
        "f" => K::KeyF, "t" => K::KeyT, "n" => K::KeyN, "m" => K::KeyM, "p" => K::KeyP, "r" => K::KeyR, "g" => K::KeyG, "l" => K::KeyL, "h" => K::KeyH, "z" => K::KeyZ, "y" => K::KeyY, "c" => K::KeyC,
        "v" => K::KeyV, "d" => K::KeyD, "a" => K::KeyA, "s" => K::KeyS, "x" => K::KeyX, "f1" => K::F1, "f5" => K::F5, "f9" => K::F9, "end" => K::End,
        "pageup" => K::PageUp, "pagedown" => K::PageDown, "[" => K::BracketLeft, "]" => K::BracketRight, "1" => K::Digit1, "2" => K::Digit2, "3" => K::Digit3,
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_mouse_ray_and_the_screen_agree() {
        let mut c = Cam::new();
        for top in [None, Some(500.0)] {
            c.look_at(Vec3::new(10.0, 60.0, -30.0), Vec3::new(40.0, 0.0, 70.0));
            c.top = top;
            let a = 16.0 / 9.0;
            for (x, y) in [(0.5, 0.5), (0.1, 0.8), (0.93, 0.35)] {
                let p = c.eye() + c.ray(x, y, a) * 180.0;
                let q = c.view_proj(a) * p.extend(1.0);
                assert!((q.x / q.w * 0.5 + 0.5 - x).abs() < 1e-3 && (0.5 - q.y / q.w * 0.5 - y).abs() < 1e-3, "{top:?} {x} {y}: {q:?}");
            }
        }
        // from above north (+z) is up and +x on the left
        assert!(c.up().z > 0.99 && c.right().x < -0.99);
    }
}
