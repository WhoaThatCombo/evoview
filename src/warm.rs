//! The code in memory before it is needed.
//!
//! Windows reads a program's code from the disk a few pages at a time, when
//! it first runs. A function that is hardly ever called (a lock's slow path, a
//! rare draw, a corner of the graphics driver) is read in the middle of a
//! drive, and while another program keeps that disk busy the frame waits for
//! it: 0.42 s measured, the submit thread standing on such a function's first
//! byte. So a thread asks for all of it: evoview's own (20 MB) as it starts, and
//! the libraries' once the first frames are drawn. What was read stays in
//! Windows' file cache at least. EVOVIEW_WARM=0: not at all.

#[cfg(not(windows))]
pub fn own() {}
#[cfg(not(windows))]
pub fn libraries() {}

fn on() -> bool {
    crate::envc::var("EVOVIEW_WARM").map_or(true, |v| v != "0")
}

/// evoview's own code, from the start on.
#[cfg(windows)]
pub fn own() {
    if on() {
        let _ = std::thread::Builder::new().name("code".into()).spawn(|| modules().first().into_iter().for_each(|m| fetch(&[*m])));
    }
}

/// The driver's, FMOD's and Windows' (some 200 to 400 MB with NVIDIA's),
/// a few seconds from now, behind any other program's reading.
#[cfg(windows)]
pub fn libraries() {
    if !on() {
        return;
    }
    let _ = std::thread::Builder::new().name("code".into()).spawn(|| {
        std::thread::sleep(std::time::Duration::from_secs(2));
        // SAFETY: this thread's own priority (0x10000: background, its disk
        // reads too)
        unsafe { SetThreadPriority(GetCurrentThread(), 0x0001_0000) };
        let t = std::time::Instant::now();
        let m = modules();
        // (a module at a time: the next only when this one is there)
        for k in 1..m.len() {
            fetch(&m[k..k + 1]);
        }
        crate::perf::stamp(&format!("the libraries' code read ({} of them, {} MB, {:.1} s)", m.len(), m.iter().map(|x| x.1).sum::<usize>() >> 20, t.elapsed().as_secs_f32()));
    });
}

/// (address, bytes) of the exe and of every library loaded, the exe first.
#[cfg(windows)]
fn modules() -> Vec<(usize, usize)> {
    let mut h = [0usize; 1024];
    let mut n = 0u32;
    // SAFETY: Win32 calls on this process, into the arrays they are given
    unsafe {
        let me = GetCurrentProcess();
        if K32EnumProcessModules(me, h.as_mut_ptr(), std::mem::size_of_val(&h) as u32, &mut n) == 0 {
            return Vec::new();
        }
        h[..(n as usize / 8).min(h.len())].iter().filter_map(|&m| {
            // MODULEINFO: base, size, entry point
            let mut i = [0usize; 3];
            (K32GetModuleInformation(me, m, i.as_mut_ptr(), 24) != 0).then_some((i[0], i[1] as u32 as usize))
        }).collect()
    }
}

#[cfg(windows)]
fn fetch(ranges: &[(usize, usize)]) {
    if !ranges.is_empty() {
        // SAFETY: WIN32_MEMORY_RANGE_ENTRY is (address, bytes); a range that is
        // no longer mapped only makes the call fail
        unsafe { PrefetchVirtualMemory(GetCurrentProcess(), ranges.len(), ranges.as_ptr(), 0) };
    }
}

#[cfg(windows)]
#[link(name = "kernel32")]
extern "system" {
    fn GetCurrentProcess() -> isize;
    fn GetCurrentThread() -> isize;
    fn SetThreadPriority(t: isize, p: i32) -> i32;
    fn PrefetchVirtualMemory(p: isize, n: usize, r: *const (usize, usize), flags: u32) -> i32;
    fn K32EnumProcessModules(p: isize, m: *mut usize, bytes: u32, need: *mut u32) -> i32;
    fn K32GetModuleInformation(p: isize, m: usize, info: *mut usize, bytes: u32) -> i32;
}

#[cfg(all(test, windows))]
mod tests {
    #[test]
    fn finds_and_fetches_its_own_code() {
        let m = super::modules();
        let f = super::modules as *const () as usize;
        assert!(m.len() > 5 && f >= m[0].0 && f < m[0].0 + m[0].1, "{m:x?}");
        // SAFETY: as in `fetch`
        assert_ne!(unsafe { super::PrefetchVirtualMemory(super::GetCurrentProcess(), 1, m.as_ptr(), 0) }, 0);
    }
}
