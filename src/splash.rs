//! The window that says what is being loaded, from a tenth of a second after
//! the start until the first frame is on the screen: a big track takes 10 to
//! 60 s from a cold disk, and nothing at all showed until it was done.
//!
//! A plain Win32 window with a thread and a message loop of its own, so it
//! keeps painting while every other thread is busy. Never in a bench, a
//! capture or a headless run. EVOVIEW_SPLASH=0: none.

use std::sync::atomic::{AtomicIsize, AtomicU32, Ordering::Relaxed};
use std::sync::Mutex;

/// How far each step of a load brings the bar once it is done, and what comes
/// after it (the names: perf.rs laps and stamps).
const TRACK: [(&str, f32, &str); 9] = [
    ("track: setup", 0.03, "Reading the track"),
    ("track: scene files", 0.10, "Reading its models"),
    ("track: static meshes", 0.28, "Reading its trees and objects"),
    ("track: instanced meshes", 0.42, "Reading its textures"),
    ("track: textures", 0.72, "Building the scene"),
    ("scene built", 0.80, "Setting up the car"),
    ("race set up, renderer starts", 0.84, "Sending it to the graphics card"),
    ("scene upload", 0.90, "Sending it to the graphics card"),
    ("track materials", 0.96, "Almost there"),
];
const CAR: [(&str, f32, &str); 4] = [
    ("car: meshes", 0.25, "Reading its textures"),
    ("car: textures", 0.60, "Building the car"),
    ("car: rest", 0.80, "Sending it to the graphics card"),
    ("scene upload", 0.95, "Almost there"),
];

static WINDOW: AtomicIsize = AtomicIsize::new(0);
static OF_TRACK: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
/// the bar, in thousandths
static DONE: AtomicU32 = AtomicU32::new(0);
static TEXT: Mutex<(String, &'static str)> = Mutex::new((String::new(), ""));

/// "ks_bmw_m4_gt3" as a name to read.
pub fn title(id: &str) -> String {
    let id = id.rsplit(['/', '\\', ':']).next().unwrap_or(id);
    let words: Vec<String> = id.trim_start_matches("ks_").split('_').filter(|w| !w.is_empty()).map(|w| {
        // (short ones and those with a figure in them are model names)
        if w.len() <= 3 || w.bytes().any(|b| b.is_ascii_digit()) {
            return w.to_uppercase();
        }
        let mut c = w.chars();
        c.next().map_or(String::new(), |f| f.to_uppercase().chain(c).collect())
    }).collect();
    words.join(" ")
}

/// A step of the load is over.
pub fn over(name: &str) {
    if WINDOW.load(Relaxed) == 0 {
        return;
    }
    let steps: &[_] = if OF_TRACK.load(Relaxed) { &TRACK } else { &CAR };
    let Some(&(_, done, next)) = steps.iter().find(|s| s.0 == name) else { return };
    let done = (done * 1000.0) as u32;
    if DONE.fetch_max(done, Relaxed) < done {
        if let Ok(mut t) = TEXT.lock() {
            t.1 = next;
        }
    }
}

pub fn open(track: Option<&str>, car: Option<&str>) {
    if crate::envc::var("EVOVIEW_SPLASH").is_ok_and(|v| v == "0") {
        return;
    }
    OF_TRACK.store(track.is_some(), Relaxed);
    let names: Vec<String> = [track, car].into_iter().flatten().map(title).collect();
    if let Ok(mut t) = TEXT.lock() {
        *t = (names.join("  -  "), if track.is_some() { "Reading the track" } else { "Reading the car" });
    }
    #[cfg(windows)]
    {
        let (tell, up) = std::sync::mpsc::channel();
        if std::thread::Builder::new().name("loading window".into()).spawn(move || win::run(&tell)).is_ok() {
            let _ = up.recv();
        }
    }
}

/// Over the main window, which has just been made.
pub fn front() {
    #[cfg(windows)]
    win::front();
}

/// The first picture is there. True: this window had the keys, and the main
/// one has to take them before it goes (else another program gets them).
pub fn has_keys() -> bool {
    #[cfg(windows)]
    return win::has_keys();
    #[cfg(not(windows))]
    false
}

pub fn close() {
    #[cfg(windows)]
    win::close();
}

#[cfg(windows)]
mod win {
    use super::*;
    use std::ffi::c_void;

    const W: i32 = 460;
    const H: i32 = 132;

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct Rect { l: i32, t: i32, r: i32, b: i32 }
    #[repr(C)]
    struct Class {
        size: u32, style: u32, proc_: unsafe extern "system" fn(isize, u32, usize, isize) -> isize, a: i32, b: i32,
        instance: isize, icon: isize, cursor: isize, brush: isize, menu: *const u16, name: *const u16, small: isize,
    }
    #[repr(C)]
    #[derive(Default)]
    struct Msg { hwnd: isize, msg: u32, w: usize, l: isize, time: u32, x: i32, y: i32, private: u32 }
    #[repr(C)]
    struct Paint { dc: isize, erase: i32, rect: Rect, restore: i32, inc: i32, reserved: [u8; 32] }

    #[link(name = "user32")]
    extern "system" {
        fn RegisterClassExW(c: *const Class) -> u16;
        fn CreateWindowExW(ex: u32, class: *const u16, name: *const u16, style: u32, x: i32, y: i32, w: i32, h: i32, parent: isize, menu: isize, instance: isize, p: *const c_void) -> isize;
        fn DefWindowProcW(h: isize, m: u32, w: usize, l: isize) -> isize;
        fn GetMessageW(m: *mut Msg, h: isize, a: u32, b: u32) -> i32;
        fn DispatchMessageW(m: *const Msg) -> isize;
        fn PostMessageW(h: isize, m: u32, w: usize, l: isize) -> i32;
        fn PostQuitMessage(c: i32);
        fn DestroyWindow(h: isize) -> i32;
        fn GetForegroundWindow() -> isize;
        fn SetTimer(h: isize, id: usize, ms: u32, f: *const c_void) -> usize;
        fn InvalidateRect(h: isize, r: *const Rect, erase: i32) -> i32;
        fn BeginPaint(h: isize, p: *mut Paint) -> isize;
        fn EndPaint(h: isize, p: *const Paint) -> i32;
        fn GetClientRect(h: isize, r: *mut Rect) -> i32;
        fn FillRect(dc: isize, r: *const Rect, brush: isize) -> i32;
        fn DrawTextW(dc: isize, s: *const u16, n: i32, r: *mut Rect, f: u32) -> i32;
        fn GetSystemMetrics(i: i32) -> i32;
        fn GetDpiForSystem() -> u32;
        fn SetProcessDpiAwarenessContext(c: isize) -> i32;
        fn SetWindowPos(h: isize, after: isize, x: i32, y: i32, w: i32, he: i32, f: u32) -> i32;
        fn LoadCursorW(i: isize, n: usize) -> isize;
    }
    #[link(name = "gdi32")]
    extern "system" {
        fn CreateSolidBrush(c: u32) -> isize;
        fn DeleteObject(o: isize) -> i32;
        fn CreateFontW(h: i32, w: i32, e: i32, o: i32, weight: i32, i: u32, u: u32, s: u32, cs: u32, op: u32, cp: u32, q: u32, pf: u32, face: *const u16) -> isize;
        fn SelectObject(dc: isize, o: isize) -> isize;
        fn SetTextColor(dc: isize, c: u32) -> u32;
        fn SetBkMode(dc: isize, m: i32) -> i32;
    }

    fn wide(s: &str) -> Vec<u16> {
        s.encode_utf16().chain([0]).collect()
    }

    /// The picture, on any device context (the test draws it into a bitmap).
    pub(super) unsafe fn paint(dc: isize, w: i32, h: i32) {
        let (name, step) = TEXT.lock().map(|t| (t.0.clone(), t.1)).unwrap_or_default();
        let at = |v: i32| v * h / H;
        let fill = |r: Rect, c: u32| {
            let b = CreateSolidBrush(c);
            FillRect(dc, &r, b);
            DeleteObject(b);
        };
        fill(Rect { l: 0, t: 0, r: w, b: h }, 0x1e1a18);
        SetBkMode(dc, 1);
        let text = |s: &str, y: i32, px: i32, weight: i32, c: u32| {
            let f = CreateFontW(-at(px), 0, 0, 0, weight, 0, 0, 0, 1, 0, 0, 5, 0, wide("Segoe UI").as_ptr());
            let old = SelectObject(dc, f);
            SetTextColor(dc, c);
            let mut r = Rect { l: at(24), t: at(y), r: w - at(24), b: at(y + px + 12) };
            // one line, cut with "..." where it is too long
            DrawTextW(dc, wide(s).as_ptr(), -1, &mut r, 0x20 | 0x8000 | 0x800);
            SelectObject(dc, old);
            DeleteObject(f);
        };
        text(&name, 20, 21, 600, 0xf0f0f0);
        text(step, 58, 14, 400, 0xb0a8a0);
        let bar = Rect { l: at(24), t: at(96), r: w - at(24), b: at(102) };
        fill(bar, 0x3a3430);
        let len = (bar.r - bar.l) as i64 * DONE.load(Relaxed).max(20) as i64 / 1000;
        fill(Rect { r: bar.l + len as i32, ..bar }, 0x4a7ae8);
    }

    unsafe extern "system" fn message(h: isize, m: u32, w: usize, l: isize) -> isize {
        match m {
            // WM_PAINT
            0x0f => {
                let mut p: Paint = std::mem::zeroed();
                let dc = BeginPaint(h, &mut p);
                let mut r = Rect::default();
                GetClientRect(h, &mut r);
                paint(dc, r.r, r.b);
                EndPaint(h, &p);
                0
            }
            // WM_TIMER: painted again when the bar has moved
            0x113 => {
                static SHOWN: AtomicU32 = AtomicU32::new(0);
                let d = DONE.load(Relaxed);
                if SHOWN.swap(d, Relaxed) != d {
                    InvalidateRect(h, std::ptr::null(), 0);
                }
                0
            }
            // WM_CLOSE from Alt+F4 stays (the load goes on), ours goes
            0x10 if w == 1 => {
                DestroyWindow(h);
                0
            }
            0x10 | 0x14 => 1,
            // WM_DESTROY
            2 => {
                PostQuitMessage(0);
                0
            }
            _ => DefWindowProcW(h, m, w, l),
        }
    }

    pub fn run(tell: &std::sync::mpsc::Sender<()>) {
        // SAFETY: a window class, a window and its loop, all of this thread;
        // the strings outlive the calls that read them
        unsafe {
            // (per monitor, version 2: what winit asks for next)
            SetProcessDpiAwarenessContext(-4);
            let name = wide("evoview loading");
            let c = Class { size: std::mem::size_of::<Class>() as u32, style: 0, proc_: message, a: 0, b: 0, instance: 0, icon: 0,
                            cursor: LoadCursorW(0, 32514), brush: 0, menu: std::ptr::null(), name: name.as_ptr(), small: 0 };
            RegisterClassExW(&c);
            let dpi = GetDpiForSystem().max(96) as i32;
            let (w, h) = (W * dpi / 96, H * dpi / 96);
            // WS_POPUP | WS_VISIBLE
            let hwnd = CreateWindowExW(0, name.as_ptr(), wide("evoview - loading").as_ptr(), 0x9000_0000,
                                       (GetSystemMetrics(0) - w) / 2, (GetSystemMetrics(1) - h) / 2, w, h, 0, 0, 0, std::ptr::null());
            WINDOW.store(hwnd, Relaxed);
            let _ = tell.send(());
            if hwnd == 0 {
                return;
            }
            SetTimer(hwnd, 1, 100, std::ptr::null());
            let mut m = Msg::default();
            while GetMessageW(&mut m, 0, 0, 0) > 0 {
                DispatchMessageW(&m);
            }
            WINDOW.store(0, Relaxed);
        }
    }

    pub fn front() {
        let h = WINDOW.load(Relaxed);
        if h != 0 {
            // SAFETY: a stale handle is refused. SWP_NOSIZE | NOMOVE |
            // NOACTIVATE | ASYNCWINDOWPOS
            unsafe { SetWindowPos(h, 0, 0, 0, 0, 0, 0x1 | 0x2 | 0x10 | 0x4000) };
        }
    }

    pub fn has_keys() -> bool {
        let h = WINDOW.load(Relaxed);
        // SAFETY: takes nothing
        h != 0 && unsafe { GetForegroundWindow() } == h
    }

    pub fn close() {
        let h = WINDOW.swap(0, Relaxed);
        if h != 0 {
            // SAFETY: as above
            unsafe { PostMessageW(h, 0x10, 1, 0) };
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn names_to_read() {
        assert_eq!(super::title("ks_bmw_m4_gt3"), "BMW M4 GT3");
        assert_eq!(super::title("brands_hatch"), "Brands Hatch");
        assert_eq!(super::title("ac1:ks_nordschleife"), "Nordschleife");
    }

    /// EVOVIEW_SPLASH_PNG=<file>: the window's picture, drawn into a bitmap.
    #[test]
    #[cfg(windows)]
    fn picture() {
        use std::ffi::c_void;
        #[repr(C)]
        struct Info { size: u32, w: i32, h: i32, planes: u16, bits: u16, rest: [u32; 6] }
        #[link(name = "gdi32")]
        extern "system" {
            fn CreateCompatibleDC(dc: isize) -> isize;
            fn CreateDIBSection(dc: isize, i: *const Info, u: u32, p: *mut *mut c_void, s: isize, o: u32) -> isize;
            fn SelectObject(dc: isize, o: isize) -> isize;
            fn DeleteDC(dc: isize) -> i32;
        }
        let (w, h) = (690, 198);
        *super::TEXT.lock().unwrap() = ("Nurburgring  -  BMW M4 GT3".into(), "Reading its textures");
        super::DONE.store(420, super::Relaxed);
        // SAFETY: a memory bitmap of w x h, 4 bytes a pixel, read before its
        // context goes
        let px = unsafe {
            let dc = CreateCompatibleDC(0);
            let (i, mut p) = (Info { size: 40, w, h: -h, planes: 1, bits: 32, rest: [0; 6] }, std::ptr::null_mut());
            SelectObject(dc, CreateDIBSection(dc, &i, 0, &mut p, 0, 0));
            super::win::paint(dc, w, h);
            let v = std::slice::from_raw_parts(p as *const u8, (w * h * 4) as usize).to_vec();
            DeleteDC(dc);
            v
        };
        let rgba: Vec<u8> = px.chunks_exact(4).flat_map(|p| [p[2], p[1], p[0], 255]).collect();
        // the bar: full to 42 %, empty after it
        let at = |x: i32, y: i32| { let o = ((y * w + x) * 4) as usize; [rgba[o], rgba[o + 1], rgba[o + 2]] };
        assert_eq!((at(60, 148), at(600, 148)), ([0xe8, 0x7a, 0x4a], [0x30, 0x34, 0x3a]));
        if let Ok(f) = std::env::var("EVOVIEW_SPLASH_PNG") {
            crate::shot::write_png(std::path::Path::new(&f), w as u32, h as u32, &rgba);
        }
    }
}
