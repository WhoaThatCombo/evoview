//! `--bench <seconds>`: render a fixed camera orbit, then print frame and
//! load statistics and exit.
//!
//! It drives the REAL interactive renderer (render::run), not a copy, so any
//! pass a feature adds there is measured automatically. Bench mode only
//! changes: the window size, the present mode (no vsync), the camera (a fixed
//! orbit), and it asks for timestamp queries when the adapter has them.
//!
//! The last line printed is `BENCH_JSON {...}` for tools/bench.py.

use std::time::Instant;

pub struct Opts {
    pub seconds: f32,
    pub width: u32,
    pub height: u32,
    pub name: String,
    /// `--bench-shot out.png`: save the FIRST frame (camera at its start
    /// angle), to check that a speed-up did not change the picture.
    pub shot: Option<std::path::PathBuf>,
}

/// Warm-up excluded from the statistics: pipeline first-use, residency.
const WARMUP_S: f32 = 1.0;
/// Readback slots for timestamp results, so the CPU never waits on the GPU.
const SLOTS: usize = 4;
/// Timestamps per frame: begin, up to MARKS - 2 `mark`s, end.
const MARKS: usize = 48;
/// A slot's place in the resolve buffer (its alignment).
const STRIDE: u64 = ((MARKS * 8) as u64).div_ceil(wgpu::QUERY_RESOLVE_BUFFER_ALIGNMENT) * wgpu::QUERY_RESOLVE_BUFFER_ALIGNMENT;

/// EVOVIEW_BENCH_HOLD=N: from frame N on the world stands still and only the
/// frames after it has settled count: one frame's cost, over and over (at
/// two sizes: what of it is pixels, what vertices).
/// EVOVIEW_BENCH_AB=KEY=value with it: the switch is taken in and out every
/// AB_BLOCK frames, and the report gives the cost with and without it, from
/// one run on one frame. --bench-shot then saves the held frame _a (without),
/// _b (with) and _a2 (without again: what differs by itself).
/// ⚠ KEY must be read every frame, not once.
struct Hold {
    at: u64,
    ab: Option<(String, String)>,
}

/// Frames for TAA and the probe to settle, and those a switch stays for: a
/// multiple of the jitter's 8, the probe's 6 faces and the mirrors' turns.
const SETTLE: u64 = 96;
const AB_BLOCK: u64 = 48;

fn hold() -> Option<&'static Hold> {
    static H: std::sync::OnceLock<Option<Hold>> = std::sync::OnceLock::new();
    H.get_or_init(|| Some(Hold {
        at: crate::envc::var("EVOVIEW_BENCH_HOLD").ok()?.parse().ok()?,
        ab: crate::envc::var("EVOVIEW_BENCH_AB").ok().and_then(|v| v.split_once('=').map(|(k, v)| (k.to_string(), v.to_string()))),
    })).as_ref()
}

impl Hold {
    /// (with the switch?, does the frame count?) for frame `f`.
    fn frame(&self, f: u64) -> (bool, bool) {
        let Some(k) = f.checked_sub(self.at + SETTLE) else { return (false, false) };
        (self.ab.is_some() && k / AB_BLOCK % 2 == 1, self.ab.is_none() || k % AB_BLOCK >= AB_BLOCK / 3)
    }

    /// The name of the picture frame `f` makes.
    fn shot(&self, f: u64) -> Option<&'static str> {
        let k = f.checked_sub(self.at + SETTLE)?;
        [("_a", 1), ("_b", 2), ("_a2", 3)].iter().find(|s| k == s.1 * AB_BLOCK - 1).map(|s| s.0).filter(|s| self.ab.is_some() || *s == "_a")
    }
}

/// The frame being made (for `held`).
static FRAME: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Two runs draw the same pictures: with EVOVIEW_FIXED_DT, but not while the
/// GPU is timed on a held frame (EVOVIEW_BENCH_HOLD): the picture waits for
/// each frame's readback. EVOVIEW_EXACT=0 / 1: said outright.
pub fn exact() -> bool {
    static E: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *E.get_or_init(|| match crate::envc::var("EVOVIEW_EXACT").as_deref() {
        Ok("0") => false,
        Ok("1") => true,
        _ => crate::envc::var_os("EVOVIEW_FIXED_DT").is_some() && crate::envc::var_os("EVOVIEW_BENCH_HOLD").is_none(),
    })
}

/// Does the world stand still (EVOVIEW_BENCH_HOLD)?
pub fn held() -> bool {
    hold().map_or(false, |h| FRAME.load(std::sync::atomic::Ordering::Relaxed) >= h.at)
}

struct Slot {
    readback: wgpu::Buffer,
    /// Some(rx) while a map is in flight.
    pending: Option<std::sync::mpsc::Receiver<Result<(), wgpu::BufferAsyncError>>>,
    /// timestamps written into it
    n: usize,
    /// each mark written into it, in the order the GPU runs them: (its
    /// timestamp's index in the slot, label). A segment runs from the mark
    /// before it (or the frame's start, index 0) to its own.
    labels: Vec<(usize, &'static str)>,
    /// `Hold::frame` of its frame
    kind: (bool, bool),
}

struct Gpu {
    set: std::sync::Arc<wgpu::QuerySet>,
    resolve: wgpu::Buffer,
    slots: Vec<Slot>,
    period_ns: f32,
    /// slot written this frame, if any
    current: Option<usize>,
}

/// The frame being encoded, for `mark` on any thread: the passes are
/// recorded on several threads, each into its own encoder (render.rs), so a
/// mark takes the next free timestamp wherever it is called and remembers
/// it per thread; the render thread strings the threads' marks together in
/// the order their command buffers are submitted (`marks_take` /
/// `marks_append`).
static TS: std::sync::Mutex<Option<(std::sync::Arc<wgpu::QuerySet>, usize)>> = std::sync::Mutex::new(None);
/// timestamps written this frame so far
static WRITTEN: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
/// this frame's marks in GPU order (see `Slot::labels`)
static ORDER: std::sync::Mutex<Vec<(usize, &'static str)>> = std::sync::Mutex::new(Vec::new());

thread_local! {
    /// marks this thread wrote and has not handed over yet
    static PENDING: std::cell::RefCell<Vec<(usize, &'static str)>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// The marks this thread wrote since its last take, in order: a worker
/// returns them with its command buffer.
pub fn marks_take() -> Vec<(usize, &'static str)> {
    PENDING.with(|p| std::mem::take(&mut *p.borrow_mut()))
}

/// Marks of a command buffer submitted after everything appended so far.
pub fn marks_append(m: Vec<(usize, &'static str)>) {
    if !m.is_empty() {
        if let Ok(mut o) = ORDER.lock() {
            o.extend(m);
        }
    }
}

/// This thread's marks so far go before whatever is appended next.
pub fn marks_flush() {
    marks_append(marks_take());
}

thread_local! {
    /// The bench's timestamp state while a frame is being encoded, so a pass
    /// inside another module (taa.rs, ...) can `bench::mark` its own steps.
    static GPU: std::cell::RefCell<Option<Gpu>> = const { std::cell::RefCell::new(None) };
}

/// Track draw calls and triangles submitted per view (track.rs
/// draw_phase_view: 0 main, 1 mirror, 2 probe, 3 rear camera), summed over
/// the run: a count the GPU sharing with a game cannot blur.
static DRAWS: [std::sync::atomic::AtomicU64; 4] = [const { std::sync::atomic::AtomicU64::new(0) }; 4];
static TRIS: [std::sync::atomic::AtomicU64; 4] = [const { std::sync::atomic::AtomicU64::new(0) }; 4];

pub fn count_draws(view: usize, draws: u64, tris: u64) {
    use std::sync::atomic::Ordering::Relaxed;
    if let (Some(d), Some(t)) = (DRAWS.get(view), TRIS.get(view)) {
        d.fetch_add(draws, Relaxed);
        t.fetch_add(tris, Relaxed);
    }
}

/// Things counted per frame under a name (`count("car draws main", n)`,
/// once per pass - not per draw), printed per frame.
static COUNTS: std::sync::Mutex<Vec<(&'static str, u64)>> = std::sync::Mutex::new(Vec::new());

pub fn count(label: &'static str, n: u64) {
    if let Ok(mut v) = COUNTS.lock() {
        match v.iter_mut().find(|e| e.0 == label) {
            Some(e) => e.1 += n,
            None => v.push((label, n)),
        }
    }
}

/// CPU time spent in named scopes over the run (`let _t = cpu("x");`),
/// printed per frame. Cheap enough to leave in: one Instant per scope.
static CPU: std::sync::Mutex<Vec<(&'static str, f64)>> = std::sync::Mutex::new(Vec::new());

pub struct CpuScope(&'static str, Instant);

pub fn cpu(label: &'static str) -> CpuScope {
    CpuScope(label, Instant::now())
}

impl Drop for CpuScope {
    fn drop(&mut self) {
        let ms = self.1.elapsed().as_secs_f64() * 1e3;
        if let Ok(mut v) = CPU.lock() {
            match v.iter_mut().find(|e| e.0 == self.0) {
                Some(e) => e.1 += ms,
                None => v.push((self.0, ms)),
            }
        }
    }
}

/// Forget the scopes so far: the race's headless warp (EVOVIEW_AI_WARP) runs
/// thousands of sim steps before the first frame, and they were counted
/// into the per-frame figures ("ai physics" read 8x too high).
pub fn cpu_reset() {
    if let Ok(mut v) = CPU.lock() {
        v.clear();
    }
}

/// What a frame took in (new plants, terrain, a new grid), for the
/// EVOVIEW_BENCH_HITCH lines.
pub fn note(what: impl FnOnce() -> String) {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if *ON.get_or_init(|| crate::envc::var_os("EVOVIEW_BENCH_HITCH").is_some()) {
        if let Ok(mut n) = NOTES.lock() {
            n.push_str(&what());
            n.push_str("; ");
        }
    }
}

static NOTES: std::sync::Mutex<String> = std::sync::Mutex::new(String::new());

/// What the system did up to now: this thread's cycles, the process's page
/// faults, and all cores' idle and total time (100 ns).
#[derive(Clone, Copy, Default)]
struct Sys {
    cycles: u64,
    faults: u32,
    idle: u64,
    total: u64,
}

#[cfg(windows)]
fn sys_now() -> Sys {
    #[repr(C)]
    #[derive(Default)]
    struct Pmc {
        cb: u32,
        faults: u32,
        rest: [usize; 8],
    }
    #[link(name = "kernel32")]
    extern "system" {
        fn GetCurrentThread() -> isize;
        fn GetCurrentProcess() -> isize;
        fn QueryThreadCycleTime(thread: isize, cycles: *mut u64) -> i32;
        fn GetSystemTimes(idle: *mut u64, kernel: *mut u64, user: *mut u64) -> i32;
        fn K32GetProcessMemoryInfo(process: isize, out: *mut Pmc, size: u32) -> i32;
    }
    let (mut c, mut idle, mut kernel, mut user) = (0u64, 0u64, 0u64, 0u64);
    let mut m = Pmc { cb: std::mem::size_of::<Pmc>() as u32, ..Default::default() };
    // SAFETY: each call fills the locals it is given; the handles are the
    // pseudo handles of this thread and process
    unsafe {
        QueryThreadCycleTime(GetCurrentThread(), &mut c);
        GetSystemTimes(&mut idle, &mut kernel, &mut user);
        K32GetProcessMemoryInfo(GetCurrentProcess(), &mut m, m.cb);
    }
    Sys { cycles: c, faults: m.faults, idle, total: kernel + user }
}

#[cfg(not(windows))]
fn sys_now() -> Sys {
    Sys::default()
}

/// EVOVIEW_BENCH_HITCH=ms: each frame slower than that is printed with the
/// CPU scopes that grew most in it (what a hitch was spent on), how much of
/// it this thread ran at all (the rest it waited, or other programs had the
/// cores), its page faults and how busy the machine was.
fn hitch(frame: u64, t: f32, ms: f64) {
    crate::stallwatch::beat(frame);
    static LIMIT: std::sync::OnceLock<Option<f64>> = std::sync::OnceLock::new();
    static PREV: std::sync::Mutex<Vec<(&'static str, f64)>> = std::sync::Mutex::new(Vec::new());
    let Some(limit) = *LIMIT.get_or_init(|| crate::envc::var("EVOVIEW_BENCH_HITCH").ok().and_then(|v| v.parse().ok())) else { return };
    static SYS: std::sync::Mutex<(Sys, f64)> = std::sync::Mutex::new((Sys { cycles: 0, faults: 0, idle: 0, total: 0 }, 0.0));
    let now = CPU.lock().map(|v| v.clone()).unwrap_or_default();
    let mut prev = PREV.lock().unwrap();
    let mut sys = SYS.lock().unwrap();
    let notes = NOTES.lock().map(|mut n| std::mem::take(&mut *n)).unwrap_or_default();
    let (was, at) = (sys.0, sys_now());
    // (cycles a ms, from the frame that was busiest)
    let cycles = at.cycles.saturating_sub(was.cycles) as f64;
    if was.cycles > 0 && ms > 1.0 {
        sys.1 = sys.1.max(cycles / ms);
    }
    if ms > limit {
        let mut d: Vec<(&str, f64)> = now.iter()
            .map(|(l, v)| (*l, v - prev.iter().find(|p| p.0 == *l).map_or(0.0, |p| p.1)))
            .filter(|x| x.1 > 1.0).collect();
        d.sort_by(|a, b| b.1.total_cmp(&a.1));
        let top: Vec<String> = d.iter().take(16).map(|(l, v)| format!("{l} {v:.1}")).collect();
        let busy = 100.0 * (1.0 - at.idle.saturating_sub(was.idle) as f64 / at.total.saturating_sub(was.total).max(1) as f64);
        // (the time of day too, UTC, to lay beside other programs' logs)
        let c = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs() % 86400);
        let m = crate::perf::mem_now();
        println!("hitch: frame {frame} at {t:.2} s, {:02}:{:02}:{:02}: {ms:.1} ms, this thread ran {:.0} ms of it, {} page faults, machine {busy:.0} % busy, took in: {notes}[{}] mem {} free {} ws, vram {} of {} + {} shared",
                 c / 3600, c / 60 % 60, c % 60, cycles / sys.1.max(1.0), at.faults.wrapping_sub(was.faults), top.join(", "),
                 m.free, m.ws, m.vram, m.budget, m.shared);
    }
    // the same every five seconds, so what led up to a hang can be seen
    static NEXT: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    if t as u32 >= NEXT.load(std::sync::atomic::Ordering::Relaxed) {
        NEXT.store(t as u32 / 5 * 5 + 5, std::sync::atomic::Ordering::Relaxed);
        println!("mem: {t:.0} s {:?}", crate::perf::mem_now());
    }
    sys.0 = at;
    *prev = now;
}

/// GPU time since the previous mark (or the frame start) is reported as
/// `label`. A no-op outside --bench or without timestamp queries. Labels
/// are matched by name, so a mark may be skipped on some frames.
pub fn mark(enc: &mut wgpu::CommandEncoder, label: &'static str) {
    use std::sync::atomic::Ordering::Relaxed;
    let Ok(ts) = TS.lock() else { return };
    let Some((set, i)) = ts.as_ref() else { return };
    let k = WRITTEN.fetch_add(1, Relaxed);
    if k >= MARKS - 1 {
        WRITTEN.fetch_sub(1, Relaxed);
        return;
    }
    enc.write_timestamp(set, (i * MARKS + k) as u32);
    PENDING.with(|p| p.borrow_mut().push((k, label)));
}

/// Drop the timestamp queries and readback buffers while the device is
/// alive: left in the thread-local they are freed by the TLS destructors at
/// process exit, after the Vulkan driver is gone (segfault, exit code 139).
pub fn release() {
    let _ = GPU.try_with(|g| g.borrow_mut().take());
    if let Ok(mut ts) = TS.lock() {
        *ts = None;
    }
}

impl Drop for Bench {
    fn drop(&mut self) {
        release();
    }
}

pub struct Bench {
    pub opts: Opts,
    start: Option<Instant>,
    last: Option<Instant>,
    cpu_ms: Vec<f64>,
    gpu_ms: Vec<f64>,
    /// per `mark` segment: (label, ms samples)
    seg_ms: Vec<(&'static str, Vec<f64>)>,
    /// EVOVIEW_BENCH_AB: without / with the switch - each frame's total, and
    /// the sums per segment
    ab_ms: [Vec<f64>; 2],
    ab_seg: Vec<(&'static str, [f64; 2])>,
    vram_peak: u64,
    vram_t: Option<Instant>,
    pub load_s: f64,
    pub info: Vec<(&'static str, f64)>,
    /// heaviest meshes by instanced triangles, printed (not in the JSON)
    pub top: Vec<(f64, String)>,
    frame: u64,
    in_flight: std::collections::VecDeque<wgpu::SubmissionIndex>,
    readback: Option<(wgpu::Buffer, u32, u32, u32, bool)>,
    shot_index: Option<u64>,
    shot_name: Option<&'static str>,
}

/// Features bench mode would like. Normal runs request none of these.
pub fn features(adapter: &wgpu::Adapter) -> wgpu::Features {
    let want = wgpu::Features::TIMESTAMP_QUERY | wgpu::Features::TIMESTAMP_QUERY_INSIDE_ENCODERS;
    if adapter.features().contains(want) {
        want
    } else {
        wgpu::Features::empty()
    }
}

/// Uncapped presentation, so frame time measures the renderer, not vsync.
pub fn present_mode(caps: &wgpu::SurfaceCapabilities) -> wgpu::PresentMode {
    [wgpu::PresentMode::Immediate, wgpu::PresentMode::Mailbox]
        .into_iter()
        .find(|m| caps.present_modes.contains(m))
        .unwrap_or(wgpu::PresentMode::Fifo)
}

impl Bench {
    pub fn new(opts: Opts, device: &wgpu::Device, queue: &wgpu::Queue) -> Self {
        let gpu = device
            .features()
            .contains(wgpu::Features::TIMESTAMP_QUERY_INSIDE_ENCODERS)
            .then(|| {
                let size = SLOTS as u64 * STRIDE;
                Gpu {
                    set: std::sync::Arc::new(device.create_query_set(&wgpu::QuerySetDescriptor {
                        label: Some("bench ts"),
                        ty: wgpu::QueryType::Timestamp,
                        count: (SLOTS * MARKS) as u32,
                    })),
                    resolve: device.create_buffer(&wgpu::BufferDescriptor {
                        label: Some("bench resolve"),
                        size,
                        usage: wgpu::BufferUsages::QUERY_RESOLVE | wgpu::BufferUsages::COPY_SRC,
                        mapped_at_creation: false,
                    }),
                    slots: (0..SLOTS)
                        .map(|_| Slot {
                            readback: device.create_buffer(&wgpu::BufferDescriptor {
                                label: Some("bench readback"),
                                size: (MARKS * 8) as u64,
                                usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                                mapped_at_creation: false,
                            }),
                            pending: None,
                            n: 0,
                            labels: Vec::new(),
                            kind: (false, true),
                        })
                        .collect(),
                    period_ns: queue.get_timestamp_period(),
                    current: None,
                }
            });
        println!(
            "bench: {}s at {}x{}, GPU timing {}",
            opts.seconds, opts.width, opts.height,
            if gpu.is_some() { "via timestamp queries" } else { "unavailable (CPU frame time only)" });
        GPU.with(|g| *g.borrow_mut() = gpu);
        Bench {
            opts,
            start: None,
            last: None,
            cpu_ms: Vec::new(),
            gpu_ms: Vec::new(),
            seg_ms: Vec::new(),
            ab_ms: Default::default(),
            ab_seg: Vec::new(),
            vram_peak: 0,
            vram_t: None,
            load_s: 0.0,
            info: Vec::new(),
            top: Vec::new(),
            frame: 0,
            in_flight: Default::default(),
            readback: None,
            shot_index: None,
            shot_name: None,
        }
    }

    /// Seconds since the first frame; drives the camera.
    pub fn t(&self) -> f32 {
        // frame 0 is the --bench-shot frame; pin it to the start angle
        if self.frame == 0 {
            return 0.0;
        }
        self.start.map_or(0.0, |s| s.elapsed().as_secs_f32())
    }

    /// The orbit angle at time t: one full turn every 8 s.
    pub fn yaw(&self, base: f32) -> f32 {
        // EVOVIEW_BENCH_YAW_STEP=deg: that many degrees a frame instead, so
        // two runs reach the same angle at the same frame (A/B captures in
        // motion, whatever the frame rate)
        if let Some(d) = crate::envc::var("EVOVIEW_BENCH_YAW_STEP").ok().and_then(|v| v.parse::<f32>().ok()) {
            return base + (self.frame as f32 * d).to_radians();
        }
        base + self.t() * std::f32::consts::TAU / 8.0
    }

    /// Call right after the frame's command encoder is created.
    /// Frames begun before this one.
    pub fn frame(&self) -> u64 {
        self.frame
    }

    pub fn begin(&mut self, enc: &mut wgpu::CommandEncoder) {
        let now = Instant::now();
        if self.start.is_none() {
            self.start = Some(now);
            // time to first frame: process start to the first encoder
            self.load_s = crate::perf::since_start();
            crate::perf::stamp("first frame");
        }
        if let Some(l) = self.last {
            if self.t() > WARMUP_S {
                let ms = now.duration_since(l).as_secs_f64() * 1e3;
                self.cpu_ms.push(ms);
                hitch(self.frame, self.t(), ms);
            }
        }
        self.last = Some(now);
        GPU.with(|g| {
            let mut g = g.borrow_mut();
            let Some(g) = g.as_mut() else { return };
            g.current = g.slots.iter().position(|s| s.pending.is_none());
            let _ = marks_take();
            if let Ok(mut o) = ORDER.lock() {
                o.clear();
            }
            if let Some(i) = g.current {
                enc.write_timestamp(&g.set, (i * MARKS) as u32);
                g.slots[i].labels.clear();
                g.slots[i].kind = hold().map_or((false, true), |h| h.frame(self.frame));
                WRITTEN.store(1, std::sync::atomic::Ordering::Relaxed);
            }
            if let Ok(mut ts) = TS.lock() {
                *ts = g.current.map(|i| (g.set.clone(), i));
            }
        });
    }

    /// GPU time since the previous mark (or the frame start) is reported
    /// as `label`. Call between passes.
    pub fn mark(&mut self, enc: &mut wgpu::CommandEncoder, label: &'static str) {
        mark(enc, label);
    }

    /// Call just before `enc.finish()`.
    pub fn end(&mut self, enc: &mut wgpu::CommandEncoder, device: &wgpu::Device, tex: &wgpu::Texture) {
        // EVOVIEW_BENCH_SHOT_FRAME=N: save frame N instead of the first (TAA
        // and animation only show after some frames)
        let at = crate::envc::var("EVOVIEW_BENCH_SHOT_FRAME").ok().and_then(|v| v.parse().ok()).unwrap_or(0u64);
        // EVOVIEW_BENCH_SHOT_COUNT=K: K frames in a row from there, saved as
        // <shot>_0.png .. (flicker checks)
        let count = crate::envc::var("EVOVIEW_BENCH_SHOT_COUNT").ok().and_then(|v| v.parse().ok()).unwrap_or(1u64);
        // EVOVIEW_BENCH_SHOT_STEP=S: every S-th frame of those K (a whole drive)
        let step = crate::envc::var("EVOVIEW_BENCH_SHOT_STEP").ok().and_then(|v| v.parse().ok()).unwrap_or(1u64).max(1);
        let held = hold().map(|h| h.shot(self.frame));
        if held.map_or(self.frame >= at && self.frame < at + count && (self.frame - at) % step == 0, |s| s.is_some()) && self.opts.shot.is_some() {
            self.shot_index = if count > 1 { Some(self.frame - at) } else { None };
            self.shot_name = held.flatten();
            let (w, h) = (tex.width(), tex.height());
            let padded = (w * 4).div_ceil(256) * 256;
            let buf = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("bench shot"),
                size: (padded * h) as u64,
                usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                mapped_at_creation: false,
            });
            enc.copy_texture_to_buffer(
                tex.as_image_copy(),
                wgpu::ImageCopyBuffer {
                    buffer: &buf,
                    layout: wgpu::ImageDataLayout {
                        offset: 0,
                        bytes_per_row: Some(padded),
                        rows_per_image: Some(h),
                    },
                },
                tex.size(),
            );
            let bgra = matches!(tex.format(),
                wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb);
            self.readback = Some((buf, w, h, padded, bgra));
        }
        self.frame += 1;
        FRAME.store(self.frame, std::sync::atomic::Ordering::Relaxed);
        if let Some((h, (k, v))) = hold().and_then(|h| h.ab.as_ref().map(|ab| (h, ab))) {
            let (was, is) = (h.frame(self.frame - 1).0, h.frame(self.frame).0);
            if is && !was {
                crate::envc::set_var(k, v);
            } else if was && !is {
                crate::envc::remove_var(k);
            }
        }
        if matches!(self.frame, 1 | 2 | 10 | 100) {
            crate::perf::vram_note(&format!("frame {}", self.frame));
            if self.frame == 100 {
                crate::perf::ram_map("frame 100", true);
            }
        }
        GPU.with(|g| {
            let mut g = g.borrow_mut();
            let Some(g) = g.as_mut() else { return };
            let Some(i) = g.current else { return };
            // no mark after this one: the frame's timestamps are counted
            if let Ok(mut ts) = TS.lock() {
                *ts = None;
            }
            marks_flush();
            if let Ok(mut o) = ORDER.lock() {
                g.slots[i].labels = std::mem::take(&mut *o);
            }
            let n = WRITTEN.load(std::sync::atomic::Ordering::Relaxed);
            enc.write_timestamp(&g.set, (i * MARKS + n) as u32);
            let q = (i * MARKS) as u32;
            let off = i as u64 * STRIDE;
            enc.resolve_query_set(&g.set, q..q + n as u32 + 1, &g.resolve, off);
            enc.copy_buffer_to_buffer(&g.resolve, off, &g.slots[i].readback, 0, (n as u64 + 1) * 8);
            g.slots[i].n = n + 1;
        });
    }

    /// Writes the --bench-shot PNG once its frame is submitted. Blocks once.
    pub fn after_present(&mut self, device: &wgpu::Device) {
        let Some((buf, w, h, padded, bgra)) = self.readback.take() else { return };
        let Some(mut path) = self.opts.shot.clone() else { return };
        if let Some(k) = self.shot_index {
            let stem = path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
            path.set_file_name(format!("{stem}_{k}.png"));
        }
        if let Some(s) = self.shot_name {
            let stem = path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
            path.set_file_name(format!("{stem}{s}.png"));
        }
        let slice = buf.slice(..);
        slice.map_async(wgpu::MapMode::Read, |_| {});
        device.poll(wgpu::Maintain::Wait);
        let data = slice.get_mapped_range();
        let mut px = Vec::with_capacity((w * h * 4) as usize);
        for row in 0..h as usize {
            let r = &data[row * padded as usize..row * padded as usize + w as usize * 4];
            for p in r.chunks_exact(4) {
                if bgra {
                    px.extend_from_slice(&[p[2], p[1], p[0], 255]);
                } else {
                    px.extend_from_slice(&[p[0], p[1], p[2], 255]);
                }
            }
        }
        drop(data);
        buf.unmap();
        let ok = std::fs::File::create(&path).ok().and_then(|f| {
            let mut e = png::Encoder::new(std::io::BufWriter::new(f), w, h);
            e.set_color(png::ColorType::Rgba);
            e.set_depth(png::BitDepth::Eight);
            e.write_header().ok()?.write_image_data(&px).ok()
        });
        match ok {
            Some(()) => println!("bench shot: {}", path.display()),
            None => eprintln!("bench shot: cannot write {}", path.display()),
        }
        // the blocking readback must not count as a frame
        self.last = Some(Instant::now());
    }

    /// Call after `queue.submit`. Returns true once the run is over.
    ///
    /// Offscreen there is no swapchain to hold the CPU back, so it would run
    /// unboundedly ahead of the GPU and pile up command buffers (GBs within
    /// seconds). At most two frames stay in flight, like a no-vsync swapchain.
    pub fn after_submit(&mut self, device: &wgpu::Device, submitted: wgpu::SubmissionIndex) -> bool {
        self.in_flight.push_back(submitted);
        let wait = cpu("gpu wait");
        while self.in_flight.len() > 2 {
            let oldest = self.in_flight.pop_front().unwrap();
            device.poll(wgpu::Maintain::WaitForSubmissionIndex(oldest));
        }
        drop(wait);
        let warm = self.start.map_or(false, |s| s.elapsed().as_secs_f32() > WARMUP_S);
        let mut done_frames: Vec<(f64, Vec<(&'static str, f64)>, bool)> = Vec::new();
        GPU.with(|g| {
            let mut g = g.borrow_mut();
            let Some(g) = g.as_mut() else { return };
            if let Some(i) = g.current.take() {
                let (tx, rx) = std::sync::mpsc::channel();
                g.slots[i]
                    .readback
                    .slice(..)
                    .map_async(wgpu::MapMode::Read, move |r| {
                        let _ = tx.send(r);
                    });
                g.slots[i].pending = Some(rx);
            }
            device.poll(wgpu::Maintain::Poll);
            let period = g.period_ns as f64;
            for s in g.slots.iter_mut() {
                let done = match s.pending.as_ref().map(|rx| rx.try_recv()) {
                    Some(Ok(r)) => Some(r.is_ok()),
                    _ => None,
                };
                if let Some(ok) = done {
                    if ok {
                        let ts: Vec<u64> = {
                            let d = s.readback.slice(..).get_mapped_range();
                            (0..s.n).map(|k| u64::from_le_bytes(d[k * 8..k * 8 + 8].try_into().unwrap())).collect()
                        };
                        s.readback.unmap();
                        let ms = |a: u64, b: u64| b.saturating_sub(a) as f64 * period / 1e6;
                        if warm && s.kind.1 && ts.len() >= 2 && ts[ts.len() - 1] > ts[0] {
                            // each segment ends at its mark; the last runs to the end ("rest")
                            let mut segs = Vec::with_capacity(s.labels.len() + 1);
                            let mut at = 0;
                            for &(k, l) in s.labels.iter().filter(|m| m.0 < ts.len()) {
                                segs.push((l, ms(ts[at], ts[k])));
                                at = k;
                            }
                            segs.push(("rest", ms(ts[at], ts[ts.len() - 1])));
                            done_frames.push((ms(ts[0], ts[ts.len() - 1]), segs, s.kind.0));
                        }
                    }
                    s.pending = None;
                }
            }
        });
        for (total, segs, with) in done_frames {
            self.gpu_ms.push(total);
            if hold().map_or(false, |h| h.ab.is_some()) {
                self.ab_ms[with as usize].push(total);
                for &(l, v) in &segs {
                    match self.ab_seg.iter_mut().find(|f| f.0 == l) {
                        Some(f) => f.1[with as usize] += v,
                        None => self.ab_seg.push((l, if with { [0.0, v] } else { [v, 0.0] })),
                    }
                }
            }
            // EVOVIEW_BENCH_TREND=s: the GPU mean of each s-second window and
            // the VRAM then - whether a long run slows as it fills
            {
                static WIN: std::sync::Mutex<Option<(std::time::Instant, f64, u32, u32)>> = std::sync::Mutex::new(None);
                static EVERY: std::sync::OnceLock<Option<f32>> = std::sync::OnceLock::new();
                if let Some(every) = *EVERY.get_or_init(|| crate::envc::var("EVOVIEW_BENCH_TREND").ok().and_then(|v| v.parse().ok())) {
                    let mut w = WIN.lock().unwrap();
                    let e = w.get_or_insert((std::time::Instant::now(), 0.0, 0, 0));
                    e.1 += total;
                    e.2 += 1;
                    if e.0.elapsed().as_secs_f32() >= every {
                        e.3 += 1;
                        // the passes that grew most since the last window, ms a frame
                        static PREV: std::sync::Mutex<Vec<(&'static str, f64)>> = std::sync::Mutex::new(Vec::new());
                        let mut prev = PREV.lock().unwrap();
                        let sums: Vec<(&'static str, f64)> = self.seg_ms.iter().map(|(l, v)| (*l, v.iter().sum::<f64>())).collect();
                        let mut d: Vec<(&str, f64)> = sums.iter()
                            .map(|(l, v)| (*l, (v - prev.iter().find(|p| p.0 == *l).map_or(0.0, |p| p.1)) / e.2 as f64))
                            .collect();
                        d.sort_by(|a, b| b.1.total_cmp(&a.1));
                        *prev = sums;
                        let top: Vec<String> = d.iter().take(6).map(|(l, v)| format!("{l} {v:.1}")).collect();
                        let ours = crate::perf::vram_bytes().map_or(0.0, |b| b as f64 / 1048576.0);
                        // (the other processes': the card less what is free for us)
                        let others = crate::perf::vram_free_for_us().map_or(0.0, |(f, t)| (t as f64 - f as f64) / 1048576.0);
                        println!("trend: {:>4.0} s  gpu {:5.1} ms over {} frame(s)  vram {ours:.0} MB, others {others:.0} MB  [{}]",
                                 e.3 as f32 * every, e.1 / e.2 as f64, e.2, top.join(", "));
                        *e = (std::time::Instant::now(), 0.0, 0, e.3);
                    }
                }
            }
            // per frame, summed by label (a label may appear more than once)
            let mut frame: Vec<(&'static str, f64)> = Vec::new();
            for (l, v) in segs {
                match frame.iter_mut().find(|f| f.0 == l) {
                    Some(f) => f.1 += v,
                    None => frame.push((l, v)),
                }
            }
            for (l, v) in frame {
                match self.seg_ms.iter_mut().find(|f| f.0 == l) {
                    Some(f) => f.1.push(v),
                    None => self.seg_ms.push((l, vec![v])),
                }
            }
        }
        // The OS counter costs ~1 ms; sample it once a second, not per frame.
        if self.vram_t.map_or(true, |t| t.elapsed().as_secs_f32() >= 1.0) {
            self.vram_t = Some(Instant::now());
            if let Some(v) = crate::perf::vram_bytes() {
                self.vram_peak = self.vram_peak.max(v);
            }
        }
        // a frame sequence (EVOVIEW_BENCH_SHOT_COUNT > 1) ends the run once saved
        let seq = crate::envc::var("EVOVIEW_BENCH_SHOT_COUNT").ok().and_then(|v| v.parse::<u64>().ok()).filter(|&c| c > 1).map(|c| {
            c + crate::envc::var("EVOVIEW_BENCH_SHOT_FRAME").ok().and_then(|v| v.parse::<u64>().ok()).unwrap_or(0)
        });
        // EVOVIEW_BENCH_FRAMES=N: over after frame N, however long it took (the
        // same drive at any speed)
        if let Some(n) = crate::envc::var("EVOVIEW_BENCH_FRAMES").ok().and_then(|v| v.parse::<u64>().ok()) {
            return self.frame >= n;
        }
        self.t() >= self.opts.seconds + WARMUP_S || seq.map_or(false, |end| self.frame > end + 2)
    }

    pub fn report(&self) {
        let stats = |v: &[f64]| -> Option<(f64, f64, f64)> {
            if v.is_empty() {
                return None;
            }
            let mut s = v.to_vec();
            s.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let mean = s.iter().sum::<f64>() / s.len() as f64;
            let pct = |p: f64| s[((s.len() - 1) as f64 * p).round() as usize];
            Some((mean, pct(0.5), pct(0.99)))
        };
        let (ws, commit, ws_now) = crate::perf::ram();
        let mb = |b: u64| b as f64 / (1024.0 * 1024.0);
        println!("---- bench: {} ----", self.opts.name);
        println!("load: {:.2}s wall", self.load_s);
        for (n, s, c) in crate::perf::phases() {
            println!("  {n:24} {:8.1} ms  ({c} call(s))", s * 1e3);
        }
        for (n, b) in crate::perf::bytes() {
            println!("  {n:24} {:8.1} MB", b as f64 / 1e6);
        }
        let line = |label: &str, v: Option<(f64, f64, f64)>| match v {
            Some((m, p50, p99)) => println!(
                "{label}: mean {m:.3} ms  p50 {p50:.3}  p99 {p99:.3}"),
            None => println!("{label}: n/a"),
        };
        line(&format!("cpu frame ({} frames)", self.cpu_ms.len()), stats(&self.cpu_ms));
        // hitches (late joins, streaming): the worst frame and how many missed 30 fps
        let worst = self.cpu_ms.iter().copied().fold(0.0f64, f64::max);
        let over = |ms: f64| self.cpu_ms.iter().filter(|&&v| v > ms).count();
        println!("cpu frame worst {worst:.1} ms; {} frame(s) > 33 ms, {} > 50 ms, {} > 100 ms", over(33.3), over(50.0), over(100.0));
        line(&format!("gpu frame ({} frames)", self.gpu_ms.len()), stats(&self.gpu_ms));
        let nf = self.gpu_ms.len().max(1) as f64;
        for (l, v) in &self.seg_ms {
            // per frame: a pass that skips frames counts them as 0
            let pf = v.iter().sum::<f64>() / nf;
            match stats(v) {
                Some((m, p50, p99)) => println!("  gpu {l:>14}: per frame {pf:.3} ms  (when run: mean {m:.3}  p50 {p50:.3}  p99 {p99:.3}, {} frames)", v.len()),
                None => println!("  gpu {l:>14}: n/a"),
            }
        }
        if let (Some((k, val)), [a, b]) = (hold().and_then(|h| h.ab.as_ref()), &self.ab_ms) {
            if let (Some(x), Some(y)) = (stats(a), stats(b)) {
                println!("AB {k}={val}: gpu mean {:.3} -> {:.3} ({:+.3}) p50 {:.3} -> {:.3} ({:+.3}) ms, {} + {} frames", x.0, y.0, y.0 - x.0, x.1, y.1, y.1 - x.1, a.len(), b.len());
                for (l, v) in &self.ab_seg {
                    let (p, q) = (v[0] / a.len() as f64, v[1] / b.len() as f64);
                    if (p - q).abs() > 0.015 {
                        println!("AB   {l:>18} {p:7.3} -> {q:7.3} ({:+.3})", q - p);
                    }
                }
            }
        }
        if let Ok(v) = CPU.lock() {
            let frames = self.frame.max(1) as f64;
            for (l, ms) in v.iter() {
                println!("  cpu {l:>14}: per frame {:.3} ms", ms / frames);
            }
        }
        crate::simprof::report(self.frame, (0, 0));
        {
            use std::sync::atomic::Ordering::Relaxed;
            let frames = self.frame.max(1) as f64;
            for (k, name) in ["main", "mirror", "probe", "rear cam"].iter().enumerate() {
                let d = DRAWS[k].load(Relaxed) as f64 / frames;
                let t = TRIS[k].load(Relaxed) as f64 / frames;
                if d > 0.0 {
                    println!("  track draws {name:>9}: {d:8.0} draws/frame  {:8.2} Mtri/frame", t / 1e6);
                }
            }
        }
        if let Ok(v) = COUNTS.lock() {
            let frames = self.frame.max(1) as f64;
            for (l, n) in v.iter() {
                println!("  count {l:>18}: per frame {:.1}", *n as f64 / frames);
            }
        }
        println!("vram: {:.0} MB   peak RAM: {:.0} MB working set, {:.0} MB commit; {:.0} MB working set while rendering",
                 mb(self.vram_peak), mb(ws), mb(commit), mb(ws_now));
        for (k, v) in &self.info {
            println!("  {k}: {v}");
        }
        println!("heaviest meshes:");
        for (t, n) in &self.top {
            println!("  {:7.2} Mtri  {n}", t / 1e6);
        }

        let js = |v: Option<(f64, f64, f64)>| match v {
            Some((m, a, b)) => format!("{{\"mean\":{m:.4},\"p50\":{a:.4},\"p99\":{b:.4}}}"),
            None => "null".into(),
        };
        let phases: Vec<String> = crate::perf::phases()
            .iter()
            .map(|(n, s, _)| format!("\"{n}\":{:.4}", s))
            .collect();
        let info: Vec<String> = self.info.iter().map(|(k, v)| format!("\"{k}\":{v}")).collect();
        // per-pass GPU means, in pass order
        let segs: Vec<String> = self.seg_ms.iter()
            .map(|(l, v)| format!("\"{l}\":{:.4}", v.iter().sum::<f64>() / self.gpu_ms.len().max(1) as f64))
            .collect();
        println!(
            "BENCH_JSON {{\"name\":\"{}\",\"size\":\"{}x{}\",\"seconds\":{},\"load_s\":{:.4},\
             \"phases_s\":{{{}}},\"frames\":{},\"cpu_ms\":{},\"gpu_ms\":{},\"gpu_pass_ms\":{{{}}},\
             \"cpu_worst_ms\":{:.2},\"cpu_over33\":{},\"vram_mb\":{:.1},\"peak_ws_mb\":{:.1},\"peak_commit_mb\":{:.1},\"ws_mb\":{:.1},\"info\":{{{}}}}}",
            self.opts.name.replace('\\', "/").replace('"', ""),
            self.opts.width, self.opts.height, self.opts.seconds, self.load_s,
            phases.join(","), self.cpu_ms.len(), js(stats(&self.cpu_ms)),
            js(stats(&self.gpu_ms)), segs.join(","), worst, over(33.3), mb(self.vram_peak), mb(ws), mb(commit), mb(ws_now),
            info.join(","));
    }
}

/// EVOVIEW_DET_LOG=1 (see render.rs): a hash of `v`'s bits joins this
/// frame's DET line, so two runs' logs show which state parted first.
pub fn det(label: &str, v: &[f32]) {
    if det_on() {
        let h = v.iter().fold(0xcbf29ce484222325u64, |h, x| (h ^ x.to_bits() as u64).wrapping_mul(0x100000001b3));
        if let Ok(mut s) = DET.lock() {
            s.push_str(&format!(" {label} {h:016x}"));
        }
    }
}

pub fn det_on() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::envc::var_os("EVOVIEW_DET_LOG").is_some())
}

static DET: std::sync::Mutex<String> = std::sync::Mutex::new(String::new());

/// What `det` gathered since the last call.
pub fn det_take() -> String {
    DET.lock().map(|mut s| std::mem::take(&mut *s)).unwrap_or_default()
}

/// FNV over bytes, eight at a time (the DET / DS lines).
pub fn det_bytes(d: &[u8]) -> u64 {
    d.chunks(8).fold(0xcbf29ce484222325u64, |h, c| {
        let mut b = [0u8; 8];
        b[..c.len()].copy_from_slice(c);
        (h ^ u64::from_le_bytes(b)).wrapping_mul(0x100000001b3)
    })
}
