//! The graphics device, opened while the scene is still being read.
//!
//! Vulkan's instance and device take 0.7 to 0.9 s to open and need nothing of
//! the scene, so a thread opens them as the load starts and `render::run`
//! takes them over. The thread cannot ask for an adapter that shows on the
//! window (there is none yet): `run` checks that, and opens its own as before
//! where it does not fit. EVOVIEW_EARLY_GPU=0: not at all.
//!
//! On the first start of a build, or with a new driver, the same thread then
//! makes every pipeline once (render::rehearse), so its shaders are compiled
//! while the scene is read, not after; %APPDATA%/evoview/shaders.txt remembers
//! for which that is done. EVOVIEW_REHEARSE=0: never, 1: at every start.

pub struct Gpu {
    pub instance: wgpu::Instance,
    pub adapter: wgpu::Adapter,
    pub device: std::sync::Arc<wgpu::Device>,
    pub queue: std::sync::Arc<wgpu::Queue>,
    /// the textures that went up while they were read (`uploader`)
    pub textures: crate::material::TexCache,
    /// opened by dlss.rs, with NGX's extensions
    pub dlss: bool,
    /// what it was opened for (`start`)
    asked: (bool, bool),
}

type Job = (std::sync::mpsc::Receiver<Gpu>, std::thread::JoinHandle<()>);
static JOB: std::sync::Mutex<Option<Job>> = std::sync::Mutex::new(None);
static REHEARSAL: std::sync::Mutex<Option<std::thread::JoinHandle<()>>> = std::sync::Mutex::new(None);

pub fn instance() -> wgpu::Instance {
    // Vulkan explicitly: pinning the backend keeps behaviour identical rather
    // than silently falling back to DX12 on some machines.
    wgpu::Instance::new(wgpu::InstanceDescriptor { backends: wgpu::Backends::VULKAN, ..Default::default() })
}

/// The device of `run`: `bench` counts its passes' time, `fly` is a track
/// (DLSS may want its own).
pub fn device(adapter: &wgpu::Adapter, bench: bool, fly: bool) -> Result<(wgpu::Device, wgpu::Queue, bool), wgpu::RequestDeviceError> {
    // BC1/BC7 come straight from the game; without this feature they cannot
    // be uploaded at all and every texture would need CPU decompression.
    let desc = wgpu::DeviceDescriptor {
        label: Some("device"),
        required_features: wgpu::Features::TEXTURE_COMPRESSION_BC
            // SSR's R32Float Hi-Z under auto layouts (ssr.rs)
            | (adapter.features() & wgpu::Features::FLOAT32_FILTERABLE)
            // geometry a small card has no room for (vram::geometry_in_ram)
            | (adapter.features() & wgpu::Features::MAPPABLE_PRIMARY_BUFFERS)
            | if bench { crate::bench::features(adapter) } else { wgpu::Features::empty() }
            // FSR (fsr.rs) runs its fp16 shaders wherever the GPU has them
            // and takes the feature as enabled
            | if crate::fsr::wanted() { adapter.features() & wgpu::Features::SHADER_F16 } else { wgpu::Features::empty() },
        required_limits: crate::render::limits(adapter),
        memory_hints: crate::render::memory_hints(),
    };
    // EVOVIEW_UPSCALER=dlss on a track: the device carries NGX's extensions
    // (dlss.rs); None falls back to the plain device and TAA
    if let Some((d, q)) = if fly { crate::dlss::request_device(adapter, &desc) } else { None } {
        return Ok((d, q, true));
    }
    pollster::block_on(adapter.request_device(&desc, None)).map(|(d, q)| (d, q, false))
}

/// Begin opening the device for a `run` with these options; `driving` and
/// `ac1` (one of its tracks) say which shaders it will want.
pub fn start(bench: bool, fly: bool, driving: bool, ac1: bool) {
    let off = |v: &str| crate::envc::var(v).is_ok_and(|v| v == "0");
    if off("EVOVIEW_EARLY_GPU") {
        return;
    }
    let (tell, got) = std::sync::mpsc::channel();
    if let Ok(mut u) = UP.0.lock() {
        *u = Up::Opening;
    }
    let rehearse = !off("EVOVIEW_REHEARSE");
    let always = crate::envc::var("EVOVIEW_REHEARSE").is_ok_and(|v| v == "1");
    let job = std::thread::Builder::new().name("early gpu".into()).spawn(move || {
        // (a driver that panics here must not leave the loaders waiting)
        struct Closed;
        impl Drop for Closed {
            fn drop(&mut self) {
                if UP.0.lock().is_ok_and(|u| matches!(*u, Up::Opening)) {
                    set_uploader(None);
                }
            }
        }
        let _closed = Closed;
        let opened = crate::perf::time("device (early thread)", || {
            let instance = instance();
            let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::HighPerformance,
                compatible_surface: None,
                force_fallback_adapter: false,
            }))?;
            let (device, queue, dlss) = device(&adapter, bench, fly).ok()?;
            Some(Gpu { instance, adapter, device: device.into(), queue: queue.into(), textures: Default::default(), dlss, asked: (bench, fly) })
        });
        // the scene's uploads keep their staging small (material::stage)
        crate::material::FIRST_LOAD.store(true, std::sync::atomic::Ordering::Relaxed);
        set_uploader(opened.as_ref().map(|g| Uploader { device: g.device.clone(), queue: g.queue.clone(), cache: g.textures.clone() }));
        let Some(gpu) = opened else { return };
        let (device, queue, dlss) = (gpu.device.clone(), gpu.queue.clone(), gpu.dlss);
        let info = gpu.adapter.get_info();
        let _ = tell.send(gpu);
        if !rehearse {
            return;
        }
        let set = ["EVOVIEW_UPSCALER", "EVOVIEW_TRACK_MSAA", "EVOVIEW_SSR"].map(|v| crate::envc::var(v).unwrap_or_default().to_lowercase());
        let mut made = Made::read(&format!("{} {} {}", info.name, info.driver, info.driver_info));
        let what = format!("{fly} {driving} {dlss} {ac1} {set:?}");
        if always || !made.of.contains(&what) {
            crate::perf::time("pipelines (early thread)", || crate::render::rehearse(&device, &queue, fly, driving, dlss, ac1));
            made.add(what);
        }
    });
    match (JOB.lock(), job) {
        (Ok(mut j), Ok(job)) => *j = Some((got, job)),
        _ => set_uploader(None),
    }
}

/// Is a window's device being opened, or open and not taken over yet? (A run
/// that ends in a still or a test has none, and reads all it is given.)
pub fn on() -> bool {
    UP.0.lock().is_ok_and(|u| !matches!(*u, Up::No))
}

/// What this build's pipelines were made for with this driver: the driver
/// keeps them, by program, until one of the two changes.
struct Made {
    file: Option<std::path::PathBuf>,
    /// the first line: the build and the driver
    by: String,
    of: Vec<String>,
}

impl Made {
    fn read(driver: &str) -> Made {
        let file = crate::envc::var_os("APPDATA").map(|a| std::path::Path::new(&a).join("evoview").join("shaders.txt"));
        let exe = std::env::current_exe().unwrap_or_default();
        let when = std::fs::metadata(&exe).ok().and_then(|m| Some((m.len(), m.modified().ok()?.duration_since(std::time::UNIX_EPOCH).ok()?.as_secs())));
        Self::parse(file, format!("{} {when:?} {driver}", exe.display()).replace('\n', " "))
    }

    fn parse(file: Option<std::path::PathBuf>, by: String) -> Made {
        let text = file.as_ref().and_then(|f| std::fs::read_to_string(f).ok()).unwrap_or_default();
        let mut lines = text.lines();
        let of = if lines.next() == Some(by.as_str()) { lines.map(str::to_string).collect() } else { Vec::new() };
        Made { file, by, of }
    }

    fn add(&mut self, what: String) {
        if !self.of.contains(&what) {
            self.of.push(what);
        }
        if let Some(f) = &self.file {
            let _ = f.parent().map(std::fs::create_dir_all);
            let _ = std::fs::write(f, format!("{}\n{}\n", self.by, self.of.join("\n")));
        }
    }
}

/// For load.rs: a texture goes to the graphics card as it is read, beside the
/// next ones' reading, and is not held in memory until the renderer starts.
#[derive(Clone)]
pub struct Uploader {
    pub device: std::sync::Arc<wgpu::Device>,
    pub queue: std::sync::Arc<wgpu::Queue>,
    pub cache: crate::material::TexCache,
}

enum Up {
    No,
    Opening,
    Open(Uploader),
}
static UP: (std::sync::Mutex<Up>, std::sync::Condvar) = (std::sync::Mutex::new(Up::No), std::sync::Condvar::new());

fn set_uploader(u: Option<Uploader>) {
    if let Ok(mut up) = UP.0.lock() {
        *up = u.map_or(Up::No, Up::Open);
    }
    UP.1.notify_all();
}

/// The device being opened, once it is open; None where there is none, or the
/// renderer has it already.
pub fn uploader() -> Option<Uploader> {
    let mut up = UP.0.lock().ok()?;
    loop {
        match &*up {
            Up::No => return None,
            Up::Open(u) => return Some(u.clone()),
            Up::Opening => up = UP.1.wait(up).ok()?,
        }
    }
}

/// What `start` opened, once it is there; None: nothing that fits.
pub fn take(bench: bool, fly: bool) -> Option<Gpu> {
    let (got, job) = JOB.lock().ok()?.take()?;
    let gpu = got.recv().ok().filter(|g| g.asked == (bench, fly));
    set_uploader(None);
    if let Ok(mut r) = REHEARSAL.lock() {
        *r = Some(job);
    }
    gpu
}

/// Wait for the pipelines still being made: `run` would only compile the
/// same ones a second time beside them.
pub fn rehearsed() {
    if let Some(j) = REHEARSAL.lock().ok().and_then(|mut r| r.take()) {
        crate::perf::time("pipelines (wait)", || {
            let _ = j.join();
        });
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn remembers_what_was_made() {
        let f = std::env::temp_dir().join(format!("evoview_made_{}.txt", std::process::id()));
        let read = |by: &str| super::Made::parse(Some(f.clone()), by.to_string());
        let mut m = read("build 1, driver 1");
        assert!(m.of.is_empty());
        m.add("a car".into());
        m.add("a drive".into());
        m.add("a car".into());
        assert_eq!(read("build 1, driver 1").of, ["a car", "a drive"]);
        // another build or driver: nothing of it is made
        assert!(read("build 1, driver 2").of.is_empty());
        let _ = std::fs::remove_file(&f);
    }
}
