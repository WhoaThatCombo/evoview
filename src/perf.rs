//! Load-phase timers and process memory probes for `--bench`.
//!
//! Timers are always on: one mutex lock per call, a few thousand calls on the
//! biggest track, which is noise next to the work being timed. Phases that run
//! on worker threads ACCUMULATE thread time, so a parallel phase can exceed
//! the wall-clock load time - that is the point, it shows the work done.

use std::sync::Mutex;
use std::time::Instant;

static START: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();

/// Call first thing in main; `since_start` measures from here.
pub fn mark_start() {
    let _ = START.set(Instant::now());
    ram_sampler();
}

/// EVOVIEW_RAM_LOG=1: a thread that samples the process's memory every
/// 50 ms and prints each new high (+100 MB) of working set or commit, so a
/// load-time peak can be placed between the `load @` stamps.
fn ram_sampler() {
    if crate::envc::var_os("EVOVIEW_RAM_LOG").is_none() {
        return;
    }
    let _ = std::thread::Builder::new().name("ram log".into()).spawn(|| {
        let (mut hi_ws, mut hi_c) = (0u64, 0u64);
        loop {
            let (ws, c) = ram_now();
            if ws > hi_ws + (100 << 20) || c > hi_c + (100 << 20) {
                hi_ws = hi_ws.max(ws);
                hi_c = hi_c.max(c);
                println!("RAMS @ {:7.2} s: ws {} commit {} MB", since_start(), ws >> 20, c >> 20);
            }
            std::thread::sleep(std::time::Duration::from_millis(50));
        }
    });
}

pub fn since_start() -> f64 {
    START.get().map_or(0.0, |s| s.elapsed().as_secs_f64())
}

static PHASES: Mutex<Vec<(&'static str, f64, u32)>> = Mutex::new(Vec::new());

pub fn add(name: &'static str, secs: f64) {
    crate::splash::over(name);
    let mut p = PHASES.lock().unwrap();
    match p.iter_mut().find(|e| e.0 == name) {
        Some(e) => {
            e.1 += secs;
            e.2 += 1;
        }
        None => p.push((name, secs, 1)),
    }
}

/// EVOVIEW_BOOT_LOG=1 (or EVOVIEW_LOAD_LOG=1): the start-up as a timeline -
/// `stamp`s, every timed phase's end and the VRAM checkpoints, in seconds
/// since process start.
fn load_log() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| ["EVOVIEW_BOOT_LOG", "EVOVIEW_LOAD_LOG"].iter().any(|v| crate::envc::var_os(v).is_some()))
}

/// The steps of one job, one after the other: `lap(name)` books the time
/// since the last one (phases, and the timeline from 20 ms).
pub struct Laps(Instant);

impl Laps {
    pub fn new() -> Laps {
        Laps(Instant::now())
    }

    pub fn lap(&mut self, name: &'static str) {
        let s = self.0.elapsed().as_secs_f64();
        add(name, s);
        if load_log() && s > 0.02 {
            stamp(&format!("{name} ({s:.2} s)"));
        }
        self.0 = Instant::now();
    }
}

/// A start-up checkpoint (EVOVIEW_LOAD_LOG=1).
pub fn stamp(what: &str) {
    crate::splash::over(what);
    if load_log() {
        if crate::envc::var_os("EVOVIEW_RAM_LOG").is_some() {
            let (ws, c) = ram_now();
            println!("load @ {:7.2} s: {what} [ws {} commit {} MB]", since_start(), ws >> 20, c >> 20);
            ram_map(what, false);
        } else {
            println!("load @ {:7.2} s: {what}", since_start());
        }
    }
}

/// Time `f` under `name`.
pub fn time<T>(name: &'static str, f: impl FnOnce() -> T) -> T {
    let t = Instant::now();
    let r = f();
    add(name, t.elapsed().as_secs_f64());
    if load_log() && t.elapsed().as_secs_f64() > 0.02 {
        stamp(&format!("{name} ({:.2} s)", t.elapsed().as_secs_f64()));
    }
    r
}

/// EVOVIEW_VRAM_LOG=1: this process's dedicated VRAM after a step (a PDH
/// query over every process: ~ms, startup checkpoints only).
pub fn vram_note(what: &str) {
    stamp(what);
    ram_map(what, true);
    if crate::envc::var_os("EVOVIEW_VRAM_LOG").is_some() {
        if let Some(v) = vram_bytes() {
            println!("vram: {:.0} MB after {what}", v as f64 / 1048576.0);
        }
    }
}

static BYTES: Mutex<Vec<(&'static str, u64)>> = Mutex::new(Vec::new());

/// Count bytes moved under `name` (reported in MB beside the timings).
pub fn add_bytes(name: &'static str, n: u64) {
    let mut b = BYTES.lock().unwrap();
    match b.iter_mut().find(|e| e.0 == name) {
        Some(e) => e.1 += n,
        None => b.push((name, n)),
    }
}

pub fn bytes() -> Vec<(&'static str, u64)> {
    BYTES.lock().unwrap().clone()
}

/// (name, seconds, calls) in first-seen order.
pub fn phases() -> Vec<(&'static str, f64, u32)> {
    PHASES.lock().unwrap().clone()
}

/// Process memory: (peak working set, peak commit) in bytes.
pub fn peak_ram() -> (u64, u64) {
    let m = ram();
    (m.0, m.1)
}

/// Process memory: (peak working set, peak commit, current working set).
#[cfg(windows)]
pub fn ram() -> (u64, u64, u64) {
    #[repr(C)]
    #[derive(Default)]
    struct Pmc {
        cb: u32,
        faults: u32,
        peak_ws: usize,
        ws: usize,
        qpp: usize,
        qp: usize,
        qpnp: usize,
        qnp: usize,
        pagefile: usize,
        peak_pagefile: usize,
    }
    extern "system" {
        fn GetCurrentProcess() -> isize;
        fn K32GetProcessMemoryInfo(p: isize, c: *mut Pmc, cb: u32) -> i32;
    }
    let mut c = Pmc { cb: std::mem::size_of::<Pmc>() as u32, ..Default::default() };
    // SAFETY: plain Win32 call filling a correctly sized struct.
    let ok = unsafe { K32GetProcessMemoryInfo(GetCurrentProcess(), &mut c, c.cb) };
    if ok == 0 {
        return (0, 0, 0);
    }
    CUR_COMMIT.store(c.pagefile as u64, std::sync::atomic::Ordering::Relaxed);
    (c.peak_ws as u64, c.peak_pagefile as u64, c.ws as u64)
}
#[cfg(not(windows))]
pub fn ram() -> (u64, u64, u64) {
    (0, 0, 0)
}

/// EVOVIEW_RAM_LOG=1: what the process has committed, by kind, and its
/// largest allocations (a size is often enough to tell whose it is).
#[cfg(windows)]
pub fn ram_map(what: &str, full: bool) {
    if crate::envc::var_os("EVOVIEW_RAM_LOG").is_none() {
        return;
    }
    #[repr(C)]
    struct Mbi {
        base: usize,
        alloc_base: usize,
        alloc_protect: u32,
        partition: u16,
        size: usize,
        state: u32,
        protect: u32,
        kind: u32,
    }
    extern "system" {
        fn VirtualQuery(addr: usize, buf: *mut Mbi, len: usize) -> usize;
    }
    let mut allocs: Vec<(usize, u64, u32)> = Vec::new();
    let mut addr = 0x10000usize;
    let mut m: Mbi = unsafe { std::mem::zeroed() };
    // SAFETY: VirtualQuery fills a correctly sized struct for any address.
    while unsafe { VirtualQuery(addr, &mut m, std::mem::size_of::<Mbi>()) } != 0 {
        if m.state == 0x1000 {
            match allocs.last_mut() {
                Some(a) if a.0 == m.alloc_base => a.1 += m.size as u64,
                _ => allocs.push((m.alloc_base, m.size as u64, m.kind)),
            }
        }
        addr = m.base + m.size;
    }
    let sum = |k: u32| allocs.iter().filter(|a| a.2 == k).map(|a| a.1).sum::<u64>() >> 20;
    if !full {
        // a plain stamp: the five largest private allocations
        let mut big: Vec<u64> = allocs.iter().filter(|a| a.2 == 0x20000).map(|a| a.1 >> 20).collect();
        big.sort_unstable_by(|a, b| b.cmp(a));
        big.truncate(5);
        println!("RAMMAP {what}: largest private allocations {big:?} MB");
        return;
    }
    #[cfg(feature = "ram-trace")]
    ramtrace::dump(what);
    println!("RAMMAP {what}: committed private {} MB, mapped {} MB, image {} MB in {} allocations", sum(0x20000), sum(0x40000), sum(0x1000000), allocs.len());
    let mut hist = [(0u64, 0u32); 8];
    for a in allocs.iter().filter(|a| a.2 == 0x20000) {
        let b = [1u64 << 20, 4 << 20, 16 << 20, 64 << 20, 256 << 20, 1 << 30, 4 << 30].iter().position(|&l| a.1 < l).unwrap_or(7);
        hist[b].0 += a.1;
        hist[b].1 += 1;
    }
    println!("RAMMAP private by size (<1M <4M <16M <64M <256M <1G <4G more): {}",
             hist.iter().map(|h| format!("{} MB x{}", h.0 >> 20, h.1)).collect::<Vec<_>>().join(", "));
    allocs.sort_by(|a, b| b.1.cmp(&a.1));
    if what != "frame 100" {
        return;
    }
    for a in allocs.iter().take(40) {
        println!("RAMMAP   {:8.1} MB  {}  at {:#x}", a.1 as f64 / 1048576.0,
                 match a.2 { 0x20000 => "private", 0x40000 => "mapped", _ => "image" }, a.0);
    }
}
#[cfg(not(windows))]
pub fn ram_map(_: &str, _: bool) {}

/// `--features ram-trace`: every live heap block of 2 MB or more with the
/// call stack that allocated it, as offsets into the executable. Build with
/// `cargo rustc --release --features ram-trace -- -C link-arg=-Wl,-Map=evoview.map`
/// and feed the bench log and the map to tools/ramtrace.py.
#[cfg(all(windows, feature = "ram-trace"))]
pub mod ramtrace {
    use std::alloc::{GlobalAlloc, Layout, System};
    use std::sync::atomic::{AtomicBool, Ordering};
    const MIN: usize = 2 << 20;
    const SLOTS: usize = 8192;
    const DEPTH: usize = 28;
    static LOCK: AtomicBool = AtomicBool::new(false);
    /// bytes live in blocks of every size
    static LIVE: std::sync::atomic::AtomicIsize = std::sync::atomic::AtomicIsize::new(0);
    static mut RECS: [(usize, usize, [usize; DEPTH]); SLOTS] = [(0, 0, [0; DEPTH]); SLOTS];
    extern "system" {
        fn RtlCaptureStackBackTrace(skip: u32, n: u32, out: *mut usize, hash: *mut u32) -> u16;
        fn GetModuleHandleW(name: *const u16) -> usize;
    }
    fn locked<T>(f: impl FnOnce() -> T) -> T {
        while LOCK.swap(true, Ordering::Acquire) {
            std::hint::spin_loop();
        }
        let r = f();
        LOCK.store(false, Ordering::Release);
        r
    }
    #[allow(static_mut_refs)]
    unsafe fn put(p: *mut u8, n: usize) {
        if p.is_null() || n < MIN {
            return;
        }
        let mut f = [0usize; DEPTH];
        RtlCaptureStackBackTrace(2, DEPTH as u32, f.as_mut_ptr(), std::ptr::null_mut());
        locked(|| {
            if let Some(r) = RECS.iter_mut().find(|r| r.0 == 0) {
                *r = (p as usize, n, f);
            }
        });
    }
    #[allow(static_mut_refs)]
    unsafe fn del(p: *mut u8, n: usize) {
        if n >= MIN {
            locked(|| {
                if let Some(r) = RECS.iter_mut().find(|r| r.0 == p as usize) {
                    r.0 = 0;
                }
            });
        }
    }
    struct Tracing;
    unsafe impl GlobalAlloc for Tracing {
        unsafe fn alloc(&self, l: Layout) -> *mut u8 {
            let p = System.alloc(l);
            LIVE.fetch_add(l.size() as isize, Ordering::Relaxed);
            put(p, l.size());
            p
        }
        unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 {
            let p = System.alloc_zeroed(l);
            LIVE.fetch_add(l.size() as isize, Ordering::Relaxed);
            put(p, l.size());
            p
        }
        unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
            LIVE.fetch_sub(l.size() as isize, Ordering::Relaxed);
            del(p, l.size());
            System.dealloc(p, l)
        }
        unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
            LIVE.fetch_add(n as isize - l.size() as isize, Ordering::Relaxed);
            del(p, l.size());
            let q = System.realloc(p, l, n);
            put(q, n);
            q
        }
    }
    #[global_allocator]
    static A: Tracing = Tracing;

    #[allow(static_mut_refs)]
    pub fn dump(what: &str) {
        let base = unsafe { GetModuleHandleW(std::ptr::null()) };
        let recs: Vec<(usize, usize, [usize; DEPTH])> = locked(|| unsafe { RECS.iter().filter(|r| r.0 != 0).copied().collect() });
        println!("RAMTRACE {what}: {} live block(s) of 2 MB or more, {} MB; the heap holds {} MB in all",
                 recs.len(), recs.iter().map(|r| r.1).sum::<usize>() >> 20, LIVE.load(Ordering::Relaxed) >> 20);
        for r in &recs {
            let f: Vec<String> = r.2.iter().take_while(|&&a| a != 0).map(|a| format!("{:x}", a.wrapping_sub(base))).collect();
            println!("RAMTRACE {} {:#x} {}", r.1, r.0, f.join(" "));
        }
    }
}

static CUR_COMMIT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Process memory right now: (working set, commit).
pub fn ram_now() -> (u64, u64) {
    let (_, _, ws) = ram();
    (ws, CUR_COMMIT.load(std::sync::atomic::Ordering::Relaxed))
}

/// Dedicated VRAM this process holds, from the OS GPU counters
/// (`\GPU Process Memory(pid_N_*)\Dedicated Usage`). wgpu 22 has no memory
/// report on Vulkan, and these are what Task Manager shows. Covers every
/// adapter the process touched.
pub fn vram_bytes() -> Option<u64> {
    let prefix = format!("pid_{}_", std::process::id());
    pdh_counter("\\GPU Process Memory(*)\\Dedicated Usage")
        .map(|v| v.iter().filter(|(n, _)| n.starts_with(&prefix)).map(|(_, b)| b).sum())
}

/// Dedicated VRAM the busiest GPU has in use by EVERY process
/// (`\GPU Adapter Memory(*)\Dedicated Usage`): with `vram_bytes`, what the
/// rest of the desktop (browsers, overlays, wallpaper) holds.
#[allow(dead_code)]
pub fn vram_adapter_used() -> Option<u64> {
    pdh_counter("\\GPU Adapter Memory(*)\\Dedicated Usage").and_then(|v| v.iter().map(|(_, b)| *b).max())
}

/// Dedicated VRAM other processes hold, and the largest GPU's size: how much
/// is really free. ⚠ Not DXGI's QueryVideoMemoryInfo budget - that stays at
/// ~94% of the card however much the desktop holds (11.2 of 12 GB with 2 GB
/// used elsewhere), and going past what is physically free pages every pass
/// over PCIe: a 50-player lobby went from 14 to 340 ms a frame at +70 MB.
pub fn vram_free_for_us() -> Option<(u64, u64)> {
    let (total, luid) = largest_adapter()?;
    // all three numbers off the one adapter (its LUID is in the counters'
    // instance names): the busiest adapter's use, minus our use on every
    // adapter, against the largest one's size mixed three GPUs on a
    // dual-GPU laptop. Counters without the LUID: as before.
    let on = |n: &String| n.to_ascii_lowercase().contains(&luid);
    let adapter = pdh_counter("\\GPU Adapter Memory(*)\\Dedicated Usage")?;
    let ours_all = pdh_counter("\\GPU Process Memory(*)\\Dedicated Usage").unwrap_or_default();
    let prefix = format!("pid_{}_", std::process::id());
    let ours = |f: &dyn Fn(&String) -> bool| ours_all.iter().filter(|(n, _)| n.starts_with(&prefix) && f(n)).map(|(_, b)| b).sum::<u64>();
    let others = match adapter.iter().filter(|(n, _)| on(n)).map(|(_, b)| *b).max() {
        Some(used) => used.saturating_sub(ours(&on)),
        None => adapter.iter().map(|(_, b)| *b).max()?.saturating_sub(ours(&|_| true)),
    };
    Some((total.saturating_sub(others), total))
}

/// One PDH counter's instances: (instance name, value).
#[cfg(windows)]
fn pdh_counter(path: &str) -> Option<Vec<(String, u64)>> {
    #[repr(C)]
    struct Item {
        name: *const u16,
        status: u32,
        value: i64, // union; PDH_FMT_LARGE reads the i64 arm
    }
    static PDH: std::sync::OnceLock<Option<libloading::Library>> = std::sync::OnceLock::new();
    let lib = system32(&PDH, "pdh.dll")?;
    // SAFETY: the documented PDH signatures
    #[allow(non_snake_case)]
    let (PdhOpenQueryW, PdhAddEnglishCounterW, PdhCollectQueryData, PdhGetFormattedCounterArrayW, PdhCloseQuery) = unsafe {
        (
            *lib.get::<unsafe extern "system" fn(*const u16, usize, *mut isize) -> u32>(b"PdhOpenQueryW").ok()?,
            *lib.get::<unsafe extern "system" fn(isize, *const u16, usize, *mut isize) -> u32>(b"PdhAddEnglishCounterW").ok()?,
            *lib.get::<unsafe extern "system" fn(isize) -> u32>(b"PdhCollectQueryData").ok()?,
            *lib.get::<unsafe extern "system" fn(isize, u32, *mut u32, *mut u32, *mut Item) -> u32>(b"PdhGetFormattedCounterArrayW").ok()?,
            *lib.get::<unsafe extern "system" fn(isize) -> u32>(b"PdhCloseQuery").ok()?,
        )
    };
    const PDH_FMT_LARGE: u32 = 0x400;
    const PDH_MORE_DATA: u32 = 0x8000_07D2;
    let path: Vec<u16> = path.encode_utf16().chain(std::iter::once(0)).collect();
    // SAFETY: standard PDH query sequence; the item buffer is sized by PDH's
    // own first call and kept alive while the names it points into are read.
    unsafe {
        let mut q = 0isize;
        if PdhOpenQueryW(std::ptr::null(), 0, &mut q) != 0 {
            return None;
        }
        let mut c = 0isize;
        let mut out = None;
        if PdhAddEnglishCounterW(q, path.as_ptr(), 0, &mut c) == 0
            && PdhCollectQueryData(q) == 0
        {
            let (mut size, mut count) = (0u32, 0u32);
            let r = PdhGetFormattedCounterArrayW(
                c, PDH_FMT_LARGE, &mut size, &mut count, std::ptr::null_mut());
            if r == PDH_MORE_DATA && size > 0 {
                let mut buf = vec![0u64; (size as usize).div_ceil(8)];
                let items = buf.as_mut_ptr() as *mut Item;
                if PdhGetFormattedCounterArrayW(c, PDH_FMT_LARGE, &mut size, &mut count, items)
                    == 0
                {
                    let mut v = Vec::with_capacity(count as usize);
                    for i in 0..count as usize {
                        let it = &*items.add(i);
                        let mut n = 0;
                        while *it.name.add(n) != 0 {
                            n += 1;
                        }
                        // PDH_CSTATUS_VALID_DATA 0 / NEW_DATA 1; anything
                        // else is no reading
                        if it.status > 1 {
                            continue;
                        }
                        let name = String::from_utf16_lossy(std::slice::from_raw_parts(it.name, n));
                        v.push((name, it.value.max(0) as u64));
                    }
                    out = Some(v);
                }
            }
        }
        PdhCloseQuery(q);
        out
    }
}
#[cfg(not(windows))]
fn pdh_counter(_: &str) -> Option<Vec<(String, u64)>> {
    None
}

/// ⚠ pdh.dll / dxgi.dll were static imports, resolved from the exe's folder
/// first (neither is a KnownDLL): a stray ReShade-style dxgi.dll there was
/// loaded into every run. System32 only, on first use.
#[cfg(windows)]
fn system32(cell: &'static std::sync::OnceLock<Option<libloading::Library>>, name: &str) -> Option<&'static libloading::Library> {
    const LOAD_LIBRARY_SEARCH_SYSTEM32: u32 = 0x800;
    cell.get_or_init(|| {
        // SAFETY: a system DLL with no special init requirements
        unsafe { libloading::os::windows::Library::load_with_flags(name, LOAD_LIBRARY_SEARCH_SYSTEM32) }.ok().map(Into::into)
    }).as_ref()
}

/// What Windows says of memory right now, in MB (cheap: no counters).
#[derive(Clone, Copy, Default, Debug)]
#[allow(dead_code)]
pub struct MemNow {
    /// RAM nobody uses, and what this process has in RAM
    pub free: u64,
    pub ws: u64,
    /// the VRAM Windows would let us have, and what we have of it
    pub budget: u64,
    pub vram: u64,
    /// system memory the graphics card uses for us: staging, and what did not
    /// fit in its own
    pub shared: u64,
}

pub fn mem_now() -> MemNow {
    let mut m = MemNow { ws: ram().2 >> 20, ..Default::default() };
    #[cfg(windows)]
    {
        #[repr(C)]
        #[derive(Default)]
        struct Status {
            len: u32,
            load: u32,
            rest: [u64; 7],
        }
        extern "system" {
            fn GlobalMemoryStatusEx(s: *mut Status) -> i32;
        }
        let mut s = Status { len: std::mem::size_of::<Status>() as u32, ..Default::default() };
        // SAFETY: fills the struct it is given
        if unsafe { GlobalMemoryStatusEx(&mut s) } != 0 {
            m.free = s.rest[1] >> 20;
        }
        if let Some(v) = video_memory() {
            (m.budget, m.vram, m.shared) = (v[0] >> 20, v[1] >> 20, v[2] >> 20);
        }
    }
    m
}

/// This process's [budget, use] of the largest GPU's own memory and its use of
/// system memory (IDXGIAdapter3::QueryVideoMemoryInfo; microseconds).
#[cfg(windows)]
pub fn video_memory() -> Option<[u64; 3]> {
    use std::ffi::c_void;
    #[repr(C)]
    struct Guid(u32, u16, u16, [u8; 8]);
    type Query = unsafe extern "system" fn(*mut c_void, *const Guid, *mut *mut c_void) -> i32;
    type Info = unsafe extern "system" fn(*mut c_void, u32, u32, *mut [u64; 4]) -> i32;
    // SAFETY: a COM object's vtable, one of its own slots
    let vt = |o: *mut c_void, i: usize| unsafe { *(*(o as *const *const usize)).add(i) };
    // the adapter as IDXGIAdapter3, kept for the run
    static A: std::sync::OnceLock<Option<usize>> = std::sync::OnceLock::new();
    let a = (*A.get_or_init(|| {
        with_adapter(|a, _| {
            let iid = Guid(0x645967a4, 0x1392, 0x4310, [0xa7, 0x98, 0x80, 0x53, 0xce, 0x3e, 0x93, 0xfd]);
            let mut out = std::ptr::null_mut();
            // SAFETY: IUnknown::QueryInterface of a live adapter
            let q: Query = unsafe { std::mem::transmute(vt(a, 0)) };
            (unsafe { q(a, &iid, &mut out) } == 0 && !out.is_null()).then_some(out as usize)
        }).flatten()
    }))? as *mut c_void;
    let (mut own, mut sys) = ([0u64; 4], [0u64; 4]);
    // SAFETY: IDXGIAdapter3 slot 14, on the reference kept above
    unsafe {
        let f: Info = std::mem::transmute(vt(a, 14));
        if f(a, 0, 0, &mut own) != 0 || f(a, 0, 1, &mut sys) != 0 {
            return None;
        }
    }
    Some([own[0], own[1], sys[1]])
}
#[cfg(not(windows))]
pub fn video_memory() -> Option<[u64; 3]> {
    None
}

/// The largest GPU's dedicated memory (DXGI adapter descriptions).
#[allow(dead_code)]
pub fn vram_total() -> Option<u64> {
    largest_adapter().map(|a| a.0)
}

/// The largest GPU: its dedicated memory, and its LUID as the GPU counters
/// name it (`luid_0x<high>_0x<low>`, lower case).
#[cfg(windows)]
fn largest_adapter() -> Option<(u64, String)> {
    with_adapter(|_, d| d.clone())
}

/// `f` of the GPU with the most memory of its own: the adapter, and (that
/// memory, its LUID as the counters spell it).
#[cfg(windows)]
fn with_adapter<T>(f: impl FnOnce(*mut std::ffi::c_void, &(u64, String)) -> T) -> Option<T> {
    #[repr(C)]
    struct Guid(u32, u16, u16, [u8; 8]);
    #[repr(C)]
    struct Desc1 {
        description: [u16; 128],
        vendor: u32,
        device: u32,
        subsys: u32,
        revision: u32,
        dedicated_video: usize,
        dedicated_system: usize,
        shared_system: usize,
        luid: u64,
        flags: u32,
    }
    static DXGI: std::sync::OnceLock<Option<libloading::Library>> = std::sync::OnceLock::new();
    let lib = system32(&DXGI, "dxgi.dll")?;
    // SAFETY: the documented signature
    #[allow(non_snake_case)]
    let CreateDXGIFactory1 = unsafe {
        *lib.get::<unsafe extern "system" fn(*const Guid, *mut *mut std::ffi::c_void) -> i32>(b"CreateDXGIFactory1").ok()?
    };
    type EnumAdapters1 = unsafe extern "system" fn(*mut std::ffi::c_void, u32, *mut *mut std::ffi::c_void) -> i32;
    type GetDesc1 = unsafe extern "system" fn(*mut std::ffi::c_void, *mut Desc1) -> i32;
    type Release = unsafe extern "system" fn(*mut std::ffi::c_void) -> u32;
    // IDXGIFactory1
    let iid = Guid(0x770aae78, 0xf26f, 0x4dba, [0xa8, 0x29, 0x25, 0x3c, 0x83, 0xd1, 0xb3, 0x87]);
    // SAFETY: COM calls through the documented vtable slots (IDXGIFactory1
    // EnumAdapters1 = 12, IDXGIAdapter1 GetDesc1 = 10, Release = 2); every
    // object obtained is released.
    unsafe {
        let mut fac = std::ptr::null_mut();
        if CreateDXGIFactory1(&iid, &mut fac) != 0 || fac.is_null() {
            return None;
        }
        let vt = |o: *mut std::ffi::c_void, i: usize| *(*(o as *const *const usize)).add(i);
        let mut best = (0u64, String::new());
        let mut kept = std::ptr::null_mut();
        for i in 0.. {
            let mut a = std::ptr::null_mut();
            let e: EnumAdapters1 = std::mem::transmute(vt(fac, 12));
            if e(fac, i, &mut a) != 0 || a.is_null() {
                break;
            }
            let mut d: Desc1 = std::mem::zeroed();
            let g: GetDesc1 = std::mem::transmute(vt(a, 10));
            if g(a, &mut d) == 0 && d.dedicated_video as u64 > best.0 {
                best = (d.dedicated_video as u64, format!("luid_0x{:08x}_0x{:08x}", (d.luid >> 32) as u32, d.luid as u32));
                std::mem::swap(&mut a, &mut kept);
            }
            if !a.is_null() {
                let r: Release = std::mem::transmute(vt(a, 2));
                r(a);
            }
        }
        let out = (best.0 > 0 && !kept.is_null()).then(|| f(kept, &best));
        if !kept.is_null() {
            let r: Release = std::mem::transmute(vt(kept, 2));
            r(kept);
        }
        let r: Release = std::mem::transmute(vt(fac, 2));
        r(fac);
        out
    }
}
#[cfg(not(windows))]
fn largest_adapter() -> Option<(u64, String)> {
    None
}
