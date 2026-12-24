//! What evoview prints, written to its log by a thread of its own.
//!
//! ACECM starts evoview with a file for its output, and a line printed in the
//! middle of a frame waited until Windows had written it: nothing on a quiet
//! disk, but 50 ms to 4 s while another program kept that disk busy (measured
//! on the free roam map, a build running beside it). From the first frame on
//! the lines go into a pipe held in memory, and this thread writes them out.
//!
//! Only where the output is a file: a console and another program's pipe (the
//! server's hello, the tests) stay as they are. What is still in the pipe is
//! written when the process ends the normal way. ⚠ Not if it is killed or
//! crashes: the last milliseconds of lines are lost then (errors go to
//! stderr, which stays direct). EVOVIEW_OUT_THREAD=0: as before.

#[cfg(not(windows))]
pub fn start() {}

#[cfg(windows)]
pub fn start() {
    if crate::envc::var("EVOVIEW_OUT_THREAD").is_ok_and(|v| v == "0") {
        return;
    }
    // SAFETY: Win32 calls on this process's own handles
    unsafe {
        let file = GetStdHandle(STDOUT);
        if file == 0 || file == -1 || GetFileType(file) != DISK || PIPE.lock().map_or(true, |p| p.is_some()) {
            return;
        }
        let (mut r, mut w) = (0isize, 0isize);
        if CreatePipe(&mut r, &mut w, std::ptr::null(), SIZE) == 0 {
            return;
        }
        let made = std::thread::Builder::new().name("output".into()).spawn(move || {
            let mut b = vec![0u8; 64 << 10];
            let mut n = 0u32;
            while ReadFile(r, b.as_mut_ptr(), b.len() as u32, &mut n, std::ptr::null_mut()) != 0 && n > 0 {
                let mut done = 0u32;
                WriteFile(file, b.as_ptr(), n, &mut done, std::ptr::null_mut());
            }
        });
        if let Ok(t) = made {
            if let Ok(mut p) = PIPE.lock() {
                *p = Some((t, file, w));
            }
            SetStdHandle(STDOUT, w);
            atexit(stop);
        }
    }
}

/// How much may wait to be written before printing waits again.
#[cfg(windows)]
const SIZE: u32 = 4 << 20;
#[cfg(windows)]
const STDOUT: u32 = -11i32 as u32;
#[cfg(windows)]
const DISK: u32 = 1;

/// The thread, the log's handle and the pipe's end we print into.
#[cfg(windows)]
static PIPE: std::sync::Mutex<Option<(std::thread::JoinHandle<()>, isize, isize)>> = std::sync::Mutex::new(None);

/// The process ends: back to the file, and what is left written out.
#[cfg(windows)]
extern "C" fn stop() {
    let Some((t, file, w)) = PIPE.lock().ok().and_then(|mut p| p.take()) else { return };
    // SAFETY: the handles made in `start`; the thread ends when the last
    // end to write with is closed and the pipe is empty
    unsafe {
        SetStdHandle(STDOUT, file);
        CloseHandle(w);
    }
    // (not for ever: a disk that does not answer must not keep the process)
    let until = std::time::Instant::now() + std::time::Duration::from_secs(5);
    while !t.is_finished() && std::time::Instant::now() < until {
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
}

#[cfg(windows)]
extern "C" {
    fn atexit(f: extern "C" fn()) -> i32;
}

#[cfg(windows)]
#[link(name = "kernel32")]
extern "system" {
    fn GetStdHandle(which: u32) -> isize;
    fn SetStdHandle(which: u32, h: isize) -> i32;
    fn GetFileType(h: isize) -> u32;
    fn CreatePipe(r: *mut isize, w: *mut isize, security: *const u8, size: u32) -> i32;
    fn ReadFile(h: isize, to: *mut u8, n: u32, got: *mut u32, o: *mut u8) -> i32;
    fn WriteFile(h: isize, from: *const u8, n: u32, done: *mut u32, o: *mut u8) -> i32;
    fn CloseHandle(h: isize) -> i32;
}
