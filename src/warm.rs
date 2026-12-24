//! The code in memory before it is needed.
//!
//! Windows reads a program's code from the disk a few pages at a time, when
//! it first runs. A function that is hardly ever called (a lock's slow path, a
//! rare draw, a corner of the graphics driver) is read in the middle of a
//! drive, and while another program keeps that disk busy the frame waits for
//! it: 0.42 s measured, the submit thread standing on such a function's first
//! byte. So a thread reads through it once: evoview's own as it starts (20 MB),
//! the graphics driver's and FMOD's once the first frames are drawn.
//! EVOVIEW_WARM=0: not at all.
//!
//! ⚠ Not with PrefetchVirtualMemory: it holds the process's memory lock while
//! the disk reads, and every thread that needed a page stood still with it: a
//! frame of 1.2 s of its own making. A plain read waits alone. And not with
//! background priority: a thread that needs the same page would wait for a
//! read that comes after everybody else's.

#[cfg(not(windows))]
pub fn own() {}
#[cfg(not(windows))]
pub fn libraries() {}

/// evoview's own code, from the start on.
#[cfg(windows)]
pub fn own() {
    thread(0, |k, _| k == 0);
}

/// The graphics driver's and the sound's, a few seconds from now.
#[cfg(windows)]
pub fn libraries() {
    // (NVIDIA, AMD, Intel; not their shader compilers: the shaders are made)
    const OURS: [&str; 5] = ["nvoglv", "amdvlk", "igvk", "fmod", "vulkan-1"];
    thread(2000, |k, name| k > 0 && OURS.iter().any(|o| name.starts_with(o)));
}

#[cfg(windows)]
fn thread(wait_ms: u64, which: fn(usize, &str) -> bool) {
    if crate::envc::var("EVOVIEW_WARM").is_ok_and(|v| v == "0") {
        return;
    }
    let _ = std::thread::Builder::new().name("code".into()).spawn(move || {
        std::thread::sleep(std::time::Duration::from_millis(wait_ms));
        let t = std::time::Instant::now();
        let read: usize = modules().into_iter().enumerate().filter(|(k, m)| which(*k, &m.2)).map(|(_, m)| fetch(m.0, m.1)).sum();
        crate::perf::stamp(&format!("{} MB of code read ahead in {:.2} s", read >> 20, t.elapsed().as_secs_f32()));
    });
}

/// (address, bytes, name in small letters) of the exe and of every library
/// loaded, the exe first.
#[cfg(windows)]
fn modules() -> Vec<(usize, usize, String)> {
    let mut h = [0usize; 1024];
    let mut n = 0u32;
    // SAFETY: Win32 calls on this process, into the arrays they are given
    unsafe {
        let me = GetCurrentProcess();
        if K32EnumProcessModules(me, h.as_mut_ptr(), std::mem::size_of_val(&h) as u32, &mut n) == 0 {
            return Vec::new();
        }
        h[..(n as usize / 8).min(h.len())].iter().filter_map(|&m| {
            // MODULEINFO: base, size (32 bits), entry point
            let mut i = [0usize; 3];
            let mut w = [0u16; 128];
            let k = K32GetModuleBaseNameW(me, m, w.as_mut_ptr(), w.len() as u32) as usize;
            (K32GetModuleInformation(me, m, i.as_mut_ptr(), 24) != 0)
                .then(|| (i[0], i[1] as u32 as usize, String::from_utf16_lossy(&w[..k.min(w.len())]).to_lowercase()))
        }).collect()
    }
}

/// Read it through, 64 KB at a time; the bytes there were.
#[cfg(windows)]
fn fetch(at: usize, bytes: usize) -> usize {
    let mut b = vec![0u8; 64 << 10];
    let mut sum = 0;
    for off in (0..bytes).step_by(b.len()) {
        let mut got = 0usize;
        // SAFETY: into a buffer of ours. (By the system and not by a pointer:
        // a library that is unloaded meanwhile, or a page that may not be read,
        // only makes the call fail)
        unsafe { ReadProcessMemory(GetCurrentProcess(), at + off, b.as_mut_ptr(), b.len().min(bytes - off), &mut got) };
        sum += got;
    }
    sum
}

#[cfg(windows)]
#[link(name = "kernel32")]
extern "system" {
    fn GetCurrentProcess() -> isize;
    fn ReadProcessMemory(p: isize, from: usize, to: *mut u8, n: usize, got: *mut usize) -> i32;
    fn K32EnumProcessModules(p: isize, m: *mut usize, bytes: u32, need: *mut u32) -> i32;
    fn K32GetModuleInformation(p: isize, m: usize, info: *mut usize, bytes: u32) -> i32;
    fn K32GetModuleBaseNameW(p: isize, m: usize, name: *mut u16, n: u32) -> u32;
}

#[cfg(all(test, windows))]
mod tests {
    #[test]
    fn finds_and_reads_its_own_code() {
        let m = super::modules();
        let f = super::modules as *const () as usize;
        assert!(m.len() > 5 && f >= m[0].0 && f < m[0].0 + m[0].1 && m.iter().any(|x| x.2 == "ntdll.dll"), "{m:x?}");
        assert!(super::fetch(m[0].0, m[0].1) > m[0].1 / 2);
        // an address with nothing there
        assert_eq!(super::fetch(0x10, 4096), 0);
    }
}
