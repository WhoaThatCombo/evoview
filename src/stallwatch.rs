//! Where a frame hangs: EVOVIEW_STALL_STACK=<ms>.
//!
//! A thread watches the render thread's heartbeat. While a frame has taken
//! longer than that, it stops each of the process's threads for a moment and
//! copies its stack, then prints the return addresses on it, as
//! `module+offset` (tools/stall_names.py turns the exe's into function names
//! with `nm`). Not a true unwind: every value that points into code is
//! listed, stale ones too. For finding stalls only, so it is not in a normal
//! build: `cargo build --release --features stalls`.

#[cfg(not(all(windows, feature = "stalls")))]
pub fn beat(_: u64) {}

#[cfg(all(windows, feature = "stalls"))]
pub fn beat(frame: u64) {
    imp::beat(frame);
}

#[cfg(all(windows, feature = "stalls"))]
mod imp {
    use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

    static FRAME: AtomicU64 = AtomicU64::new(0);
    /// ms since the start at the last beat, and the render thread's id
    static AT: AtomicU64 = AtomicU64::new(0);
    static RENDER: AtomicU64 = AtomicU64::new(0);

    #[link(name = "kernel32")]
    extern "system" {
        fn GetCurrentThreadId() -> u32;
        fn GetCurrentProcessId() -> u32;
        fn GetCurrentProcess() -> isize;
        fn OpenThread(access: u32, inherit: i32, id: u32) -> isize;
        fn SuspendThread(t: isize) -> u32;
        fn ResumeThread(t: isize) -> u32;
        fn GetThreadContext(t: isize, ctx: *mut Ctx) -> i32;
        fn CloseHandle(h: isize) -> i32;
        fn ReadProcessMemory(p: isize, from: u64, to: *mut u8, n: usize, got: *mut usize) -> i32;
        fn CreateToolhelp32Snapshot(flags: u32, pid: u32) -> isize;
        fn Thread32First(s: isize, e: *mut Entry) -> i32;
        fn Thread32Next(s: isize, e: *mut Entry) -> i32;
        fn GetModuleHandleExW(flags: u32, addr: u64, out: *mut u64) -> i32;
        fn GetModuleFileNameW(m: u64, out: *mut u16, n: u32) -> u32;
        fn GetThreadDescription(t: isize, out: *mut *mut u16) -> i32;
        fn LocalFree(p: *mut u16) -> isize;
    }

    /// CONTEXT (x64): the flags at 0x30, rsp 0x98, rip 0xf8
    #[repr(C, align(16))]
    struct Ctx([u8; 1232]);

    #[repr(C)]
    #[derive(Default, Clone, Copy)]
    struct Entry {
        size: u32,
        usage: u32,
        tid: u32,
        pid: u32,
        rest: [u32; 3],
    }

    const STACK: usize = 24 << 10;

    fn now_ms() -> u64 {
        (crate::perf::since_start() * 1000.0) as u64
    }

    pub fn beat(frame: u64) {
        static LIMIT: std::sync::OnceLock<u64> = std::sync::OnceLock::new();
        let limit = *LIMIT.get_or_init(|| {
            let ms = crate::envc::var("EVOVIEW_STALL_STACK").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
            if ms > 0 {
                RENDER.store(unsafe { GetCurrentThreadId() } as u64, Relaxed);
                AT.store(now_ms(), Relaxed);
                let _ = std::thread::Builder::new().name("stall watch".into()).spawn(move || watch(ms));
            }
            ms
        });
        if limit > 0 {
            FRAME.store(frame, Relaxed);
            AT.store(now_ms(), Relaxed);
        }
    }

    fn watch(limit: u64) {
        let mut next = limit;
        let mut seen = u64::MAX;
        loop {
            std::thread::sleep(std::time::Duration::from_millis(8));
            let (f, for_ms) = (FRAME.load(Relaxed), now_ms().saturating_sub(AT.load(Relaxed)));
            if f != seen {
                (seen, next) = (f, limit);
            }
            if for_ms >= next && next < limit * 8 {
                // (again at twice the time, if it still hangs)
                next *= 2;
                sample(f, for_ms);
            }
        }
    }

    /// `module+offset` of a code address
    fn place(a: u64) -> Option<String> {
        let mut m = 0u64;
        // SAFETY: by address, without taking a reference; the buffer is ours
        unsafe {
            if a < 0x10000 || GetModuleHandleExW(4 | 2, a, &mut m) == 0 || m == 0 {
                return None;
            }
            let mut w = [0u16; 260];
            let n = GetModuleFileNameW(m, w.as_mut_ptr(), 260) as usize;
            let s = String::from_utf16_lossy(&w[..n]);
            Some(format!("{}+{:x}", s.rsplit('\\').next().unwrap_or(""), a - m))
        }
    }

    fn sample(frame: u64, ms: u64) {
        let me = unsafe { GetCurrentThreadId() };
        let render = RENDER.load(Relaxed) as u32;
        let mut buf = vec![0u8; STACK];
        // SAFETY: plain Win32 calls on this process's own threads. ⚠ Nothing
        // may allocate or lock while a thread is stopped: it could hold the
        // heap's lock.
        unsafe {
            let snap = CreateToolhelp32Snapshot(4, 0);
            let mut e = Entry { size: 28, ..Default::default() };
            let mut ids = Vec::new();
            let mut ok = Thread32First(snap, &mut e);
            while ok != 0 {
                if e.pid == GetCurrentProcessId() && e.tid != me {
                    ids.push(e.tid);
                }
                ok = Thread32Next(snap, &mut e);
            }
            CloseHandle(snap);
            ids.sort_by_key(|t| *t != render);
            println!("stall: frame {frame}, {ms} ms so far, {} threads", ids.len());
            for t in ids {
                let h = OpenThread(0x0002 | 0x0008 | 0x0040, 0, t);
                if h == 0 {
                    continue;
                }
                let mut c = Ctx([0; 1232]);
                c.0[0x30..0x34].copy_from_slice(&0x0010_0003u32.to_le_bytes());
                let mut got = 0usize;
                let (mut rip, mut rsp) = (0u64, 0u64);
                if SuspendThread(h) != u32::MAX {
                    if GetThreadContext(h, &mut c) != 0 {
                        rip = u64::from_le_bytes(c.0[0xf8..0x100].try_into().unwrap());
                        rsp = u64::from_le_bytes(c.0[0x98..0xa0].try_into().unwrap());
                        // (less near the stack's top: a page at a time)
                        while got < STACK && ReadProcessMemory(GetCurrentProcess(), rsp + got as u64, buf[got..].as_mut_ptr(), 4096 - ((rsp as usize + got) & 4095).min(4095), &mut 0) != 0 {
                            got += 4096 - ((rsp as usize + got) & 4095).min(4095);
                            if STACK - got < 4096 {
                                break;
                            }
                        }
                    }
                    ResumeThread(h);
                }
                let mut name = String::new();
                let mut p: *mut u16 = std::ptr::null_mut();
                if GetThreadDescription(h, &mut p) >= 0 && !p.is_null() {
                    let n = (0..64).take_while(|&i| *p.add(i) != 0).count();
                    name = String::from_utf16_lossy(std::slice::from_raw_parts(p, n));
                    LocalFree(p);
                }
                CloseHandle(h);
                let most = if t == render { 90 } else { 14 };
                let on: Vec<String> = buf[..got].chunks_exact(8).filter_map(|v| place(u64::from_le_bytes(v.try_into().unwrap()))).take(most).collect();
                println!("stall:   {} {t} {name:?} at {} rsp {rsp:x}: {}", if t == render { "RENDER" } else { "thread" },
                         place(rip).unwrap_or_default(), on.join(" "));
            }
        }
    }
}
