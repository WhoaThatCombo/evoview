//! What evoview prints, written to its log by a thread of its own.
//!
//! ACECM starts evoview with a file for its output, and a line printed in the
//! middle of a frame waited until Windows had written it: nothing on a quiet
//! disk, but 50 ms to 4 s while another program kept that disk busy (measured
//! on the free roam map, a build running beside it). So the lines go into a
//! pipe held in memory, and this thread writes them out. A line that cannot be
//! written (the disk is full) is dropped: `println!` itself panics then, and
//! evoview ended before its window was there, without a word.
//!
//! Only where the output is a file: a console and another program's pipe (the
//! server's hello, the tests) stay as they are. Errors take the same way when
//! they go to the same file, so the lines keep their order. What is still in
//! the pipe is written when the process ends, a panic's message too. ⚠ Not if
//! it is killed or crashes: the last milliseconds of lines are lost then.
//! ⚠ Nor by `std::process::exit`: on Windows it ends the process there and then,
//! this thread with it, and the reason for the exit is what was printed last.
//! So: `outpipe::exit`, everywhere.
//! EVOVIEW_OUT_THREAD=0: as before.

#[cfg(not(windows))]
pub fn start() {}

/// Call before anything is printed.
#[cfg(windows)]
pub fn start() {
    if crate::envc::var("EVOVIEW_OUT_THREAD").is_ok_and(|v| v == "0") {
        return;
    }
    // SAFETY: Win32 calls on this process's own handles
    unsafe {
        let (out, err) = (GetStdHandle(STDOUT), GetStdHandle(STDERR));
        let Some(id) = disk_file(out) else { return };
        if PIPE.lock().map_or(true, |p| p.is_some()) {
            return;
        }
        let (mut r, mut w) = (0isize, 0isize);
        if CreatePipe(&mut r, &mut w, std::ptr::null(), SIZE) == 0 {
            return;
        }
        let made = std::thread::Builder::new().name("output".into()).spawn(move || {
            drain(r, |b| {
                let mut done = 0u32;
                WriteFile(out, b.as_ptr(), b.len() as u32, &mut done, std::ptr::null_mut());
            });
        });
        if let Ok(t) = made {
            let err = (disk_file(err) == Some(id)).then_some(err);
            if let Ok(mut p) = PIPE.lock() {
                *p = Some((t, out, err, w));
            }
            SetStdHandle(STDOUT, w);
            if err.is_some() {
                SetStdHandle(STDERR, w);
            }
            atexit(stop);
        }
    }
}

/// `std::process::exit`, with what was printed written out first.
pub fn exit(code: i32) -> ! {
    #[cfg(windows)]
    stop();
    std::process::exit(code)
}

/// How much may wait to be written before printing waits again.
#[cfg(windows)]
const SIZE: u32 = 4 << 20;
#[cfg(windows)]
const STDOUT: u32 = -11i32 as u32;
#[cfg(windows)]
const STDERR: u32 = -12i32 as u32;

/// What comes out of the pipe's end `r`, until the other one is closed.
/// ⚠ Not until nothing was read: a write of no bytes (`eprintln!` makes them for
/// an empty piece) reads as nothing, and all that followed it was lost.
#[cfg(windows)]
unsafe fn drain(r: isize, mut to: impl FnMut(&[u8])) {
    let mut b = vec![0u8; 64 << 10];
    let mut n = 0u32;
    while ReadFile(r, b.as_mut_ptr(), b.len() as u32, &mut n, std::ptr::null_mut()) != 0 {
        if n > 0 {
            to(&b[..n as usize]);
        }
    }
}

/// Which file on a disk `h` is (its volume and number there), if it is one.
#[cfg(windows)]
unsafe fn disk_file(h: isize) -> Option<(u32, u32, u32)> {
    if h == 0 || h == -1 || GetFileType(h) != 1 {
        return None;
    }
    // BY_HANDLE_FILE_INFORMATION: the volume at 28, the file's number at 44
    let mut i = [0u32; 13];
    (GetFileInformationByHandle(h, i.as_mut_ptr()) != 0).then_some((i[7], i[11], i[12]))
}

/// The thread, the handles the lines went to and the pipe's end we print into.
#[cfg(windows)]
static PIPE: std::sync::Mutex<Option<(std::thread::JoinHandle<()>, isize, Option<isize>, isize)>> = std::sync::Mutex::new(None);

/// The process ends: back to the file, and what is left written out.
#[cfg(windows)]
extern "C" fn stop() {
    let Some((t, out, err, w)) = PIPE.lock().ok().and_then(|mut p| p.take()) else { return };
    // SAFETY: the handles made in `start`; the thread ends when the last
    // end to write with is closed and the pipe is empty
    unsafe {
        SetStdHandle(STDOUT, out);
        if let Some(e) = err {
            SetStdHandle(STDERR, e);
        }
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
    fn GetFileInformationByHandle(h: isize, out: *mut u32) -> i32;
    fn CreatePipe(r: *mut isize, w: *mut isize, security: *const u8, size: u32) -> i32;
    fn ReadFile(h: isize, to: *mut u8, n: u32, got: *mut u32, o: *mut u8) -> i32;
    fn WriteFile(h: isize, from: *const u8, n: u32, done: *mut u32, o: *mut u8) -> i32;
    fn CloseHandle(h: isize) -> i32;
}

#[cfg(all(test, windows))]
mod tests {
    use super::*;

    #[test]
    fn a_write_of_nothing_is_not_the_end() {
        let (mut r, mut w) = (0isize, 0isize);
        // SAFETY: a pipe of this test's own, both ends used as made
        unsafe {
            assert_ne!(CreatePipe(&mut r, &mut w, std::ptr::null(), SIZE), 0);
            let t = std::thread::spawn(move || {
                let mut got = Vec::new();
                drain(r, |b| got.extend_from_slice(b));
                got
            });
            for part in ["could not load: ", "", "the reason", "", "\n"] {
                let mut n = 0;
                assert_ne!(WriteFile(w, part.as_ptr(), part.len() as u32, &mut n, std::ptr::null_mut()), 0);
                std::thread::sleep(std::time::Duration::from_millis(5));
            }
            CloseHandle(w);
            assert_eq!(t.join().unwrap(), b"could not load: the reason\n");
        }
    }
}
