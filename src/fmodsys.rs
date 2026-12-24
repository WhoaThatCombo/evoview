//! Playing car audio through the game's own FMOD.
//!
//! Reimplementing the mix by hand does not work: the banks are only the raw
//! material, and what makes them sound like the game is FMOD Studio's event
//! graph - separate interior and exterior engine layers, filters, curves,
//! distance attenuation and spatialisation, with turbo, transmission, backfire
//! and wheel banks layered on top. The game's `AudioData` schema lists those as
//! separate systems.
//!
//! So this does not reimplement anything. It loads `fmod.dll` and
//! `fmodstudio.dll` out of the user's own game folder, hands FMOD the same
//! banks the game uses, and drives the same event parameters from the replay.
//! Nothing of FMOD's is shipped with evoview - it is loaded from the install
//! that already has it.
//!
//! ⚠ Bank load ORDER matters: the master bank and its strings bank first, then
//! the car. FMOD cannot resolve an event path without the strings bank.

use std::ffi::{c_char, c_int, c_uint, c_void, CStr, CString};
use std::path::Path;

use libloading::{Library, Symbol};

/// 2.3.13, as the digits appear: 0x0002_03_13. `System_Create` rejects a
/// header version that does not match the library.
const FMOD_VERSION: c_uint = 0x0002_0313;

type Sys = *mut c_void;
pub type Bank = *mut c_void;
type Desc = *mut c_void;
pub type Inst = *mut c_void;

/// FMOD_3D_ATTRIBUTES: position, velocity, forward, up. FMOD is left-handed
/// (+X right, +Y up, +Z forward); callers pass the viewer's right-handed
/// vectors through `lh`.
#[repr(C)]
#[derive(Clone, Copy)]
struct Attr3 {
    pos: [f32; 3],
    vel: [f32; 3],
    fwd: [f32; 3],
    up: [f32; 3],
}

fn lh(v: [f32; 3]) -> [f32; 3] {
    [v[0], v[1], -v[2]]
}

/// FMOD drops the whole placement when `up` is not square to `fwd` (a chase
/// camera on a slope with a plain up was left at the origin: silence).
fn attr3(pos: [f32; 3], vel: [f32; 3], fwd: [f32; 3], up: [f32; 3]) -> Attr3 {
    let (f, u) = (glam::Vec3::from(fwd), glam::Vec3::from(up));
    let up = if f.dot(u).abs() > 1e-3 { (u - f * f.dot(u)).normalize_or(u).to_array() } else { up };
    Attr3 { pos: lh(pos), vel: lh(vel), fwd: lh(fwd), up: lh(up) }
}

pub struct Fmod {
    // Kept alive: unloading the libraries would invalidate every pointer.
    _core: Library,
    studio: Library,
    system: Sys,
    inst: Option<Inst>,
    desc: Option<Desc>,
    /// Banks stay loaded for the life of the process; the car bank is swapped.
    car_bank: Option<Bank>,
    /// the master and strings banks are in
    base_loaded: bool,
    /// Studio_System_Release has run (`release`, or Drop)
    released: std::sync::atomic::AtomicBool,
    /// EVOVIEW_SND_SET=name=value,name=skip,...: a parameter forced to a
    /// value or never set (measuring what one input does to a render)
    over: Vec<(String, Option<f32>)>,
    pub event: String,
    pub params: Vec<String>,
}

impl Drop for Fmod {
    /// ⚠ Release the studio system BEFORE the two libraries unload (the
    /// fields drop after this): dropped without it - a failed bank load in
    /// CarSound::new, or at exit - FMOD's mixer / studio threads kept
    /// running in unmapped code.
    fn drop(&mut self) {
        self.release();
    }
}

macro_rules! sym {
    ($lib:expr, $name:literal, $t:ty) => {
        unsafe {
            let s: Symbol<$t> = $lib
                .get($name)
                .map_err(|e| format!("{}: {e}", String::from_utf8_lossy($name)))?;
            *s
        }
    };
}

/// FMOD_STUDIO_PARAMETER_DESCRIPTION. Confirmed correct for 2.3.13 by reading
/// a known event's ranges back and getting sensible numbers (gear 0-8,
/// speed 0-500) rather than garbage.
#[repr(C)]
struct ParamDesc {
    name: *const c_char,
    id1: c_uint,
    id2: c_uint,
    minimum: f32,
    maximum: f32,
    defaultvalue: f32,
    kind: c_int,
    flags: c_uint,
    guid: [u8; 16],
}

fn ck(r: c_int, what: &str) -> Result<(), String> {
    if r == 0 { Ok(()) } else { Err(format!("{what} failed: FMOD_RESULT {r}")) }
}

impl Fmod {
    /// `dir` is the game folder holding fmod.dll / fmodstudio.dll.
    pub fn new(dir: &Path) -> Result<Fmod, String> {
        Self::new_opts(dir, None)
    }

    /// `wav`: render offline into that file instead of the sound card
    /// (FMOD_OUTPUTTYPE_WAVWRITER_NRT; every `update` mixes one block), for
    /// checking a mix without speakers.
    pub fn new_opts(dir: &Path, wav: Option<&Path>) -> Result<Fmod, String> {
        // Load the core by absolute path FIRST: fmodstudio.dll depends on it,
        // and this way the loader finds the copy we mean rather than searching.
        // ⚠ A relative `--pkg content.kspkg` gave the dir "": the bare name
        // `fmod.dll` was then searched for (exe folder, System32, ...).
        let dir = if dir.as_os_str().is_empty() { Path::new(".") } else { dir };
        let dir = &std::path::absolute(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        let core = unsafe { Library::new(dir.join("fmod.dll")) }
            .map_err(|e| format!("fmod.dll: {e}"))?;
        let studio = unsafe { Library::new(dir.join("fmodstudio.dll")) }
            .map_err(|e| format!("fmodstudio.dll: {e}"))?;

        let create = sym!(studio, b"FMOD_Studio_System_Create",
                          unsafe extern "C" fn(*mut Sys, c_uint) -> c_int);
        let init = sym!(studio, b"FMOD_Studio_System_Initialize",
                        unsafe extern "C" fn(Sys, c_int, c_uint, c_uint, *mut c_void) -> c_int);
        let mut system: Sys = std::ptr::null_mut();
        ck(unsafe { create(&mut system, FMOD_VERSION) }, "System_Create")?;
        // owned from here: an error below releases the system (Drop) rather
        // than leaking it with its threads running
        let fm = Fmod {
            _core: core,
            studio,
            system,
            inst: None,
            desc: None,
            car_bank: None,
            base_loaded: false,
            released: std::sync::atomic::AtomicBool::new(false),
            over: crate::envc::var("EVOVIEW_SND_SET").ok().map_or(Vec::new(), |v| v.split(',').filter_map(|kv| {
                let (k, x) = kv.split_once('=')?;
                Some((k.trim().to_string(), x.trim().parse::<f32>().ok()))
            }).collect()),
            event: String::new(),
            params: Vec::new(),
        };
        let (core, studio) = (&fm._core, &fm.studio);
        let wav_c = wav.and_then(|p| CString::new(p.to_string_lossy().as_ref()).ok());
        if wav_c.is_some() {
            let core_of = sym!(studio, b"FMOD_Studio_System_GetCoreSystem",
                               unsafe extern "C" fn(Sys, *mut Sys) -> c_int);
            let set_out = sym!(core, b"FMOD_System_SetOutput", unsafe extern "C" fn(Sys, c_int) -> c_int);
            let mut cs: Sys = std::ptr::null_mut();
            ck(unsafe { core_of(system, &mut cs) }, "GetCoreSystem")?;
            // 5 = FMOD_OUTPUTTYPE_WAVWRITER_NRT
            ck(unsafe { set_out(cs, 5) }, "SetOutput")?;
        }
        // 512 virtual channels; offline: synchronous studio updates
        // (FMOD_STUDIO_INIT_SYNCHRONOUS_UPDATE 4 - 1 is LIVEUPDATE, which
        // opened the profiler's TCP port) and the core mixing from update
        // (FMOD_INIT_MIX_FROM_UPDATE 2)
        let (sf, cf, extra) = match wav_c.as_ref() {
            Some(c) => (4, 2, c.as_ptr() as *mut c_void),
            None => (0, 0, std::ptr::null_mut()),
        };
        // The game's system (20260907 AudioManager init near line 6874828):
        // setSoftwareChannels(AudioEngineData max_channel = 256), Studio
        // initialize with 2048 virtual channels and FMOD_INIT_VOL0_BECOMES_
        // VIRTUAL (0x20000; with 3D_RIGHTHANDED, 0x20004). FMOD's default is
        // 64 real voices: with a wheel and brake sound per wheel the lowest
        // went virtual - the wind fell silent. EVOVIEW_SND_SYS=0: 512
        // virtual, 64 real, no vol0 flag, as before.
        let game_sys = crate::envc::var("EVOVIEW_SND_SYS").map_or(true, |v| v != "0");
        let (max_ch, cf) = if game_sys {
            let core_of = sym!(studio, b"FMOD_Studio_System_GetCoreSystem",
                               unsafe extern "C" fn(Sys, *mut Sys) -> c_int);
            let soft = sym!(core, b"FMOD_System_SetSoftwareChannels", unsafe extern "C" fn(Sys, c_int) -> c_int);
            let mut cs: Sys = std::ptr::null_mut();
            ck(unsafe { core_of(system, &mut cs) }, "GetCoreSystem")?;
            ck(unsafe { soft(cs, 256) }, "SetSoftwareChannels")?;
            (2048, cf | 0x20000)
        } else {
            (512, cf)
        };
        ck(unsafe { init(system, max_ch, sf, cf, extra) }, "System_Initialize")?;

        // ⚠ The banks reference the game's own DSP plugins, and loading one
        // without them fails with FMOD_ERR_PLUGIN_MISSING (54). They have to be
        // registered on the CORE system before any bank is loaded.
        let core_of = sym!(studio, b"FMOD_Studio_System_GetCoreSystem",
                           unsafe extern "C" fn(Sys, *mut Sys) -> c_int);
        let mut coresys: Sys = std::ptr::null_mut();
        ck(unsafe { core_of(system, &mut coresys) }, "GetCoreSystem")?;
        let load_plugin = sym!(core, b"FMOD_System_LoadPlugin",
                               unsafe extern "C" fn(Sys, *const c_char, *mut c_uint, c_uint) -> c_int);
        for name in ["fmod_distance_filter.dll", "fmod_gain.dll", "resonanceaudio.dll"] {
            let p = dir.join(name);
            if !p.is_file() {
                continue;
            }
            if let Ok(c) = CString::new(p.to_string_lossy().as_ref()) {
                let mut h: c_uint = 0;
                let r = unsafe { load_plugin(coresys, c.as_ptr(), &mut h, 0) };
                if r != 0 {
                    eprintln!("FMOD: plugin {name} did not load (result {r})");
                }
            }
        }

        Ok(fm)
    }

    fn load_bank(&self, data: &[u8]) -> Result<Bank, String> {
        let f = sym!(self.studio, b"FMOD_Studio_System_LoadBankMemory",
                     unsafe extern "C" fn(Sys, *const u8, c_int, c_int, c_uint, *mut Bank) -> c_int);
        let mut b: Bank = std::ptr::null_mut();
        // mode 0 = FMOD_STUDIO_LOAD_MEMORY (FMOD copies, so no alignment rule),
        // flags 0 = FMOD_STUDIO_LOAD_BANK_NORMAL (blocking).
        ck(unsafe { f(self.system, data.as_ptr(), data.len() as c_int, 0, 0, &mut b) },
           "LoadBankMemory")?;
        Ok(b)
    }

    /// `load_extra` without waiting: FMOD loads the bank on its own thread
    /// (FMOD_STUDIO_LOAD_BANK_NONBLOCKING); `bank_events` says when it is in.
    /// A blocking load of an opponent's engine bank was 25-50 ms of the
    /// render thread when an online player joined in a model not yet heard.
    pub fn load_extra_async(&mut self, data: &[u8]) -> Result<Bank, String> {
        let f = sym!(self.studio, b"FMOD_Studio_System_LoadBankMemory",
                     unsafe extern "C" fn(Sys, *const u8, c_int, c_int, c_uint, *mut Bank) -> c_int);
        let mut b: Bank = std::ptr::null_mut();
        // mode 0 = FMOD_STUDIO_LOAD_MEMORY (copied), flags 1 = NONBLOCKING
        ck(unsafe { f(self.system, data.as_ptr(), data.len() as c_int, 0, 1, &mut b) },
           "LoadBankMemory")?;
        Ok(b)
    }

    /// A `load_extra_async` bank's event paths once it has loaded; None while
    /// it is still loading.
    pub fn bank_events(&self, bank: Bank) -> Option<Result<Vec<String>, String>> {
        let state = (|| Ok::<_, String>(sym!(self.studio, b"FMOD_Studio_Bank_GetLoadingState",
                         unsafe extern "C" fn(Bank, *mut c_int) -> c_int)))();
        let state = match state {
            Ok(f) => f,
            Err(e) => return Some(Err(e)),
        };
        let mut st: c_int = 0;
        // FMOD_STUDIO_LOADING_STATE: 2 loading, 3 loaded, 4 error
        let r = unsafe { state(bank, &mut st) };
        match (r, st) {
            (0, 2) => None,
            (0, 3) => Some(self.events(bank)),
            _ => Some(Err(format!("bank load failed: FMOD_RESULT {r}, state {st}"))),
        }
    }

    /// A bank from its file, its samples read from there as they are wanted;
    /// `later`: on FMOD's own thread (`bank_events` says when).
    pub fn load_file(&self, path: &Path, later: bool) -> Result<Bank, String> {
        let f = sym!(self.studio, b"FMOD_Studio_System_LoadBankFile",
                     unsafe extern "C" fn(Sys, *const c_char, c_uint, *mut Bank) -> c_int);
        let c = CString::new(path.to_string_lossy().as_ref()).map_err(|e| e.to_string())?;
        let mut b: Bank = std::ptr::null_mut();
        // flags 1 = FMOD_STUDIO_LOAD_BANK_NONBLOCKING
        ck(unsafe { f(self.system, c.as_ptr(), later as c_uint, &mut b) }, "LoadBankFile")?;
        Ok(b)
    }

    pub fn unload(&self, bank: Bank) {
        if let Ok(f) = unsafe { self.studio.get::<unsafe extern "C" fn(Bank) -> c_int>(b"FMOD_Studio_Bank_Unload") } {
            unsafe { f(bank) };
        }
    }

    /// Load one more bank (the shared ones: wheel, turbo, environment ...);
    /// returns its event paths. Banks stay loaded.
    pub fn load_extra(&mut self, data: &[u8]) -> Result<Vec<String>, String> {
        let b = self.load_bank(data)?;
        self.events(b)
    }

    /// Every parameter an event declares: (name, min, max, default), and
    /// whether the event is 3D. Uses the 2.3.13 description layout
    /// (verified: ranges read back sane, see ParamDesc).
    pub fn event_info(&self, event: &str) -> Option<(Vec<(String, f32, f32, f32)>, bool)> {
        self.event_info_kind(event).map(|(ps, d3)| (ps.into_iter().map(|p| (p.0, p.1, p.2, p.3)).collect(), d3))
    }

    /// `event_info` with each parameter's FMOD_STUDIO_PARAMETER_TYPE (0 game
    /// controlled; 1.. automatic - distance, cone angle, orientation, ... -
    /// which FMOD sets itself and SetParameterByName refuses) and flags.
    pub fn event_info_kind(&self, event: &str) -> Option<(Vec<(String, f32, f32, f32, i32, u32)>, bool)> {
        let get: Symbol<unsafe extern "C" fn(Sys, *const c_char, *mut Desc) -> c_int> =
            unsafe { self.studio.get(b"FMOD_Studio_System_GetEvent") }.ok()?;
        let count: Symbol<unsafe extern "C" fn(Desc, *mut c_int) -> c_int> =
            unsafe { self.studio.get(b"FMOD_Studio_EventDescription_GetParameterDescriptionCount") }.ok()?;
        let byidx: Symbol<unsafe extern "C" fn(Desc, c_int, *mut ParamDesc) -> c_int> =
            unsafe { self.studio.get(b"FMOD_Studio_EventDescription_GetParameterDescriptionByIndex") }.ok()?;
        let is3d: Symbol<unsafe extern "C" fn(Desc, *mut c_int) -> c_int> =
            unsafe { self.studio.get(b"FMOD_Studio_EventDescription_Is3D") }.ok()?;
        let c = CString::new(event).ok()?;
        let mut d: Desc = std::ptr::null_mut();
        if unsafe { get(self.system, c.as_ptr(), &mut d) } != 0 {
            return None;
        }
        let mut n: c_int = 0;
        unsafe { count(d, &mut n) };
        let mut out = Vec::new();
        for i in 0..n {
            let mut pd: ParamDesc = unsafe { std::mem::zeroed() };
            if unsafe { byidx(d, i, &mut pd) } == 0 && !pd.name.is_null() {
                let nm = unsafe { CStr::from_ptr(pd.name) }.to_string_lossy().into_owned();
                out.push((nm, pd.minimum, pd.maximum, pd.defaultvalue, pd.kind, pd.flags));
            }
        }
        let mut t: c_int = 0;
        unsafe { is3d(d, &mut t) };
        Some((out, t != 0))
    }

    /// Master + strings alone, once.
    pub fn load_base(&mut self, master: &[u8], strings: &[u8]) -> Result<(), String> {
        if !self.base_loaded {
            self.load_bank(master)?;
            self.load_bank(strings)?;
            self.base_loaded = true;
        }
        Ok(())
    }

    /// Load master + strings once, then a car bank. Returns the event paths the
    /// car bank provides.
    pub fn load_banks(&mut self, master: &[u8], strings: &[u8], car: &[u8])
                      -> Result<Vec<String>, String> {
        self.load_base(master, strings)?;
        // the previous car's engine kept running, and loading a car again
        // (A -> B -> A) failed as already loaded: its playing instance goes,
        // then its bank
        if let Some(old) = self.car_bank.take() {
            if let Some(i) = self.inst.take() {
                self.stop_release_now(i);
            }
            self.desc = None;
            if let Ok(f) = unsafe { self.studio.get::<unsafe extern "C" fn(Bank) -> c_int>(b"FMOD_Studio_Bank_Unload") } {
                unsafe { f(old) };
            }
        }
        let b = self.load_bank(car)?;
        self.car_bank = Some(b);
        self.events(b)
    }

    fn events(&self, bank: Bank) -> Result<Vec<String>, String> {
        let count = sym!(self.studio, b"FMOD_Studio_Bank_GetEventCount",
                         unsafe extern "C" fn(Bank, *mut c_int) -> c_int);
        let list = sym!(self.studio, b"FMOD_Studio_Bank_GetEventList",
                        unsafe extern "C" fn(Bank, *mut Desc, c_int, *mut c_int) -> c_int);
        let path = sym!(self.studio, b"FMOD_Studio_EventDescription_GetPath",
                        unsafe extern "C" fn(Desc, *mut c_char, c_int, *mut c_int) -> c_int);
        let mut n: c_int = 0;
        ck(unsafe { count(bank, &mut n) }, "GetEventCount")?;
        let mut v: Vec<Desc> = vec![std::ptr::null_mut(); n.max(0) as usize];
        let mut got: c_int = 0;
        if n > 0 {
            ck(unsafe { list(bank, v.as_mut_ptr(), n, &mut got) }, "GetEventList")?;
        }
        let mut out = Vec::new();
        let mut buf = vec![0i8; 512];
        for d in v.iter().take(got.max(0) as usize) {
            let mut r: c_int = 0;
            if unsafe { path(*d, buf.as_mut_ptr() as *mut c_char, 512, &mut r) } == 0 {
                let s = unsafe { CStr::from_ptr(buf.as_ptr() as *const c_char) };
                out.push(s.to_string_lossy().into_owned());
            }
        }
        Ok(out)
    }

    /// Start one event by path and remember which parameters it accepts.
    ///
    /// Parameter names are discovered by TRYING them rather than by reading
    /// FMOD's parameter-description struct: that struct's layout changes
    /// between FMOD versions, and a wrong guess there is a silent memory bug,
    /// whereas a wrong name here is just a non-zero result code.
    pub fn play(&mut self, event: &str, candidates: &[&str]) -> Result<(), String> {
        let get = sym!(self.studio, b"FMOD_Studio_System_GetEvent",
                       unsafe extern "C" fn(Sys, *const c_char, *mut Desc) -> c_int);
        let mk = sym!(self.studio, b"FMOD_Studio_EventDescription_CreateInstance",
                      unsafe extern "C" fn(Desc, *mut Inst) -> c_int);
        let start = sym!(self.studio, b"FMOD_Studio_EventInstance_Start",
                         unsafe extern "C" fn(Inst) -> c_int);
        let setp = sym!(self.studio, b"FMOD_Studio_EventInstance_SetParameterByName",
                        unsafe extern "C" fn(Inst, *const c_char, f32, c_int) -> c_int);
        let c = CString::new(event).map_err(|e| e.to_string())?;
        let mut d: Desc = std::ptr::null_mut();
        ck(unsafe { get(self.system, c.as_ptr(), &mut d) }, "GetEvent")?;
        let mut i: Inst = std::ptr::null_mut();
        ck(unsafe { mk(d, &mut i) }, "CreateInstance")?;
        ck(unsafe { start(i) }, "EventInstance_Start")?;
        // the instance this one replaces (an onboard <-> outside swap):
        // left running, frozen at its last speed / gear / volume
        if let Some(old) = self.inst.take() {
            self.stop_release_now(old);
        }
        self.params.clear();
        for name in candidates {
            if let Ok(cn) = CString::new(*name) {
                if unsafe { setp(i, cn.as_ptr(), 0.0, 1) } == 0 {
                    self.params.push((*name).to_string());
                }
            }
        }
        self.inst = Some(i);
        self.desc = Some(d);
        self.event = event.to_string();
        Ok(())
    }

    /// Seconds of audio one `update` mixes in offline (WAV writer) mode:
    /// the core's DSP block length over its sample rate.
    pub fn block_seconds(&self) -> f32 {
        let (Ok(core_of), Ok(bs), Ok(fmt)) = (
            unsafe { self.studio.get::<unsafe extern "C" fn(Sys, *mut Sys) -> c_int>(b"FMOD_Studio_System_GetCoreSystem") },
            unsafe { self._core.get::<unsafe extern "C" fn(Sys, *mut c_uint, *mut c_int) -> c_int>(b"FMOD_System_GetDSPBufferSize") },
            unsafe { self._core.get::<unsafe extern "C" fn(Sys, *mut c_int, *mut c_int, *mut c_int) -> c_int>(b"FMOD_System_GetSoftwareFormat") },
        ) else { return 1024.0 / 48000.0 };
        let mut cs: Sys = std::ptr::null_mut();
        let (mut len, mut num, mut rate, mut mode, mut raw) = (0u32, 0i32, 0i32, 0i32, 0i32);
        unsafe {
            core_of(self.system, &mut cs);
            bs(cs, &mut len, &mut num);
            fmt(cs, &mut rate, &mut mode, &mut raw);
        }
        if len == 0 || rate == 0 { 1024.0 / 48000.0 } else { len as f32 / rate as f32 }
    }

    /// Shut FMOD down (finalises a WAV writer's header). The Fmod must not
    /// be used afterwards. Once only (Drop calls it too).
    pub fn release(&self) {
        if self.released.swap(true, std::sync::atomic::Ordering::Relaxed) || self.system.is_null() {
            return;
        }
        if let Ok(f) = unsafe { self.studio.get::<unsafe extern "C" fn(Sys) -> c_int>(b"FMOD_Studio_System_Release") } {
            unsafe { f(self.system) };
        }
    }

    /// Stop an instance at once and release it.
    fn stop_release_now(&self, i: Inst) {
        self.stop(i);
        if let Ok(f) = unsafe { self.studio.get::<unsafe extern "C" fn(Inst) -> c_int>(b"FMOD_Studio_EventInstance_Release") } {
            unsafe { f(i) };
        }
    }

    /// Start an event and hand its instance back (several can play at once:
    /// engine, tyres, wind, ambience ...).
    pub fn spawn(&self, event: &str) -> Option<Inst> {
        let get: Symbol<unsafe extern "C" fn(Sys, *const c_char, *mut Desc) -> c_int> =
            unsafe { self.studio.get(b"FMOD_Studio_System_GetEvent") }.ok()?;
        let mk: Symbol<unsafe extern "C" fn(Desc, *mut Inst) -> c_int> =
            unsafe { self.studio.get(b"FMOD_Studio_EventDescription_CreateInstance") }.ok()?;
        let start: Symbol<unsafe extern "C" fn(Inst) -> c_int> =
            unsafe { self.studio.get(b"FMOD_Studio_EventInstance_Start") }.ok()?;
        let c = CString::new(event).ok()?;
        let mut d: Desc = std::ptr::null_mut();
        if unsafe { get(self.system, c.as_ptr(), &mut d) } != 0 {
            return None;
        }
        let mut i: Inst = std::ptr::null_mut();
        if unsafe { mk(d, &mut i) } != 0 || unsafe { start(i) } != 0 {
            return None;
        }
        Some(i)
    }

    /// An instance of an event, not started (a one-shot the game starts on
    /// demand: the hit pool).
    pub fn create(&self, event: &str) -> Option<Inst> {
        let get: Symbol<unsafe extern "C" fn(Sys, *const c_char, *mut Desc) -> c_int> =
            unsafe { self.studio.get(b"FMOD_Studio_System_GetEvent") }.ok()?;
        let mk: Symbol<unsafe extern "C" fn(Desc, *mut Inst) -> c_int> =
            unsafe { self.studio.get(b"FMOD_Studio_EventDescription_CreateInstance") }.ok()?;
        let c = CString::new(event).ok()?;
        let mut d: Desc = std::ptr::null_mut();
        if unsafe { get(self.system, c.as_ptr(), &mut d) } != 0 {
            return None;
        }
        let mut i: Inst = std::ptr::null_mut();
        if unsafe { mk(d, &mut i) } != 0 {
            return None;
        }
        Some(i)
    }

    /// (Re)start an instance from the top.
    pub fn start(&self, i: Inst) {
        if let Ok(f) = unsafe { self.studio.get::<unsafe extern "C" fn(Inst) -> c_int>(b"FMOD_Studio_EventInstance_Start") } {
            unsafe { f(i) };
        }
    }

    /// Whether an instance still plays (its playback state is not
    /// FMOD_STUDIO_PLAYBACK_STOPPED, 2).
    pub fn playing(&self, i: Inst) -> bool {
        let Ok(f) = (unsafe { self.studio.get::<unsafe extern "C" fn(Inst, *mut c_int) -> c_int>(b"FMOD_Studio_EventInstance_GetPlaybackState") }) else { return false };
        let mut st: c_int = 2;
        let r = unsafe { f(i, &mut st) };
        r == 0 && st != 2
    }

    /// Set a parameter on one instance; false if the event has no such name.
    pub fn pset(&self, i: Inst, name: &str, value: f32) -> bool {
        let mut value = value;
        if let Some((_, o)) = self.over.iter().find(|o| o.0 == name) {
            match o {
                Some(x) => value = *x,
                None => return false,
            }
        }
        let (Ok(f), Ok(c)) = (unsafe { self.studio.get::<unsafe extern "C" fn(Inst, *const c_char, f32, c_int) -> c_int>(
            b"FMOD_Studio_EventInstance_SetParameterByName") }, CString::new(name)) else { return false };
        unsafe { f(i, c.as_ptr(), value, 0) == 0 }
    }

    pub fn pvol(&self, i: Inst, v: f32) {
        if let Ok(f) = unsafe { self.studio.get::<unsafe extern "C" fn(Inst, f32) -> c_int>(b"FMOD_Studio_EventInstance_SetVolume") } {
            unsafe { f(i, v) };
        }
    }

    pub fn pitch(&self, i: Inst, v: f32) {
        if let Ok(f) = unsafe { self.studio.get::<unsafe extern "C" fn(Inst, f32) -> c_int>(b"FMOD_Studio_EventInstance_SetPitch") } {
            unsafe { f(i, v) };
        }
    }

    /// Place an instance in the world (right-handed viewer space, metres).
    pub fn p3d(&self, i: Inst, pos: [f32; 3], vel: [f32; 3], fwd: [f32; 3], up: [f32; 3]) {
        if let Ok(f) = unsafe { self.studio.get::<unsafe extern "C" fn(Inst, *const Attr3) -> c_int>(b"FMOD_Studio_EventInstance_Set3DAttributes") } {
            let a = attr3(pos, vel, fwd, up);
            unsafe { f(i, &a) };
        }
    }

    /// The listener (the camera).
    pub fn listener(&self, pos: [f32; 3], vel: [f32; 3], fwd: [f32; 3], up: [f32; 3]) {
        if let Ok(f) = unsafe { self.studio.get::<unsafe extern "C" fn(Sys, c_int, *const Attr3, *const [f32; 3]) -> c_int>(
            b"FMOD_Studio_System_SetListenerAttributes") } {
            let a = attr3(pos, vel, fwd, up);
            unsafe { f(self.system, 0, &a, std::ptr::null()) };
        }
    }

    pub fn stop(&self, i: Inst) {
        if let Ok(f) = unsafe { self.studio.get::<unsafe extern "C" fn(Inst, c_int) -> c_int>(b"FMOD_Studio_EventInstance_Stop") } {
            // 1 = FMOD_STUDIO_STOP_IMMEDIATE
            unsafe { f(i, 1) };
        }
    }

    /// Stop letting the event's own release play out; it can start again.
    pub fn stop_fade(&self, i: Inst) {
        if let Ok(f) = unsafe { self.studio.get::<unsafe extern "C" fn(Inst, c_int) -> c_int>(b"FMOD_Studio_EventInstance_Stop") } {
            // 0 = FMOD_STUDIO_STOP_ALLOWFADEOUT
            unsafe { f(i, 0) };
        }
    }

    /// Whether an event ends by itself.
    pub fn oneshot(&self, event: &str) -> bool {
        let (Ok(get), Ok(one), Ok(c)) = (
            unsafe { self.studio.get::<unsafe extern "C" fn(Sys, *const c_char, *mut Desc) -> c_int>(b"FMOD_Studio_System_GetEvent") },
            unsafe { self.studio.get::<unsafe extern "C" fn(Desc, *mut c_int) -> c_int>(b"FMOD_Studio_EventDescription_IsOneshot") },
            CString::new(event),
        ) else { return false };
        let (mut d, mut r): (Desc, c_int) = (std::ptr::null_mut(), 0);
        unsafe { get(self.system, c.as_ptr(), &mut d) == 0 && one(d, &mut r) == 0 && r != 0 }
    }

    /// Every loaded bank's samples now, waited for: an offline render runs
    /// ahead of FMOD's loader thread, and its events never got to start.
    pub fn load_samples(&self) {
        let (Ok(count), Ok(list), Ok(load), Ok(flush)) = (
            unsafe { self.studio.get::<unsafe extern "C" fn(Sys, *mut c_int) -> c_int>(b"FMOD_Studio_System_GetBankCount") },
            unsafe { self.studio.get::<unsafe extern "C" fn(Sys, *mut Bank, c_int, *mut c_int) -> c_int>(b"FMOD_Studio_System_GetBankList") },
            unsafe { self.studio.get::<unsafe extern "C" fn(Bank) -> c_int>(b"FMOD_Studio_Bank_LoadSampleData") },
            unsafe { self.studio.get::<unsafe extern "C" fn(Sys) -> c_int>(b"FMOD_Studio_System_FlushSampleLoading") },
        ) else { return };
        let mut n: c_int = 0;
        unsafe { count(self.system, &mut n) };
        let mut v: Vec<Bank> = vec![std::ptr::null_mut(); n.max(0) as usize];
        let mut got: c_int = 0;
        unsafe {
            list(self.system, v.as_mut_ptr(), n, &mut got);
            for b in v.into_iter().take(got.max(0) as usize) {
                load(b);
            }
            flush(self.system);
        }
    }

    /// Stop letting the event's own release play out (an AI car leaving
    /// earshot), then release it: FMOD frees it once it has stopped.
    pub fn stop_release(&self, i: Inst) {
        if let Ok(f) = unsafe { self.studio.get::<unsafe extern "C" fn(Inst, c_int) -> c_int>(b"FMOD_Studio_EventInstance_Stop") } {
            // 0 = FMOD_STUDIO_STOP_ALLOWFADEOUT
            unsafe { f(i, 0) };
        }
        if let Ok(f) = unsafe { self.studio.get::<unsafe extern "C" fn(Inst) -> c_int>(b"FMOD_Studio_EventInstance_Release") } {
            unsafe { f(i) };
        }
    }

    /// (min, max, default) for one parameter of the playing event.
    ///
    /// ⚠ This reads FMOD's parameter-description struct, whose layout is
    /// version-specific. It is only used to REPORT ranges, never to drive
    /// anything, so a layout that drifts shows up as silly numbers in a probe
    /// rather than as corrupted audio.
    pub fn param_range(&self, name: &str) -> Option<(f32, f32, f32)> {
        let d = self.desc?;
        let f: Symbol<unsafe extern "C" fn(Desc, *const c_char, *mut ParamDesc) -> c_int> =
            unsafe { self.studio.get(b"FMOD_Studio_EventDescription_GetParameterDescriptionByName") }
                .ok()?;
        let c = CString::new(name).ok()?;
        let mut pd: ParamDesc = unsafe { std::mem::zeroed() };
        if unsafe { f(d, c.as_ptr(), &mut pd) } != 0 {
            return None;
        }
        Some((pd.minimum, pd.maximum, pd.defaultvalue))
    }

    /// Every GLOBAL parameter the loaded banks define, with its range.
    ///
    /// The engine event itself only exposes gear/speed/limiter/boost - rpm is
    /// not among them - so the things that actually drive the note live at
    /// system scope. The game's AudioData schema calls these
    /// `GlobalParametersEnum`.
    pub fn global_params(&self) -> Vec<(String, f32, f32)> {
        let mut out = Vec::new();
        let (Ok(count), Ok(byidx)) = (
            unsafe { self.studio.get::<unsafe extern "C" fn(Sys, *mut c_int) -> c_int>(
                b"FMOD_Studio_System_GetParameterDescriptionCount") },
            unsafe { self.studio.get::<unsafe extern "C" fn(Sys, c_int, *mut ParamDesc) -> c_int>(
                b"FMOD_Studio_System_GetParameterDescriptionByIndex") },
        ) else { return out };
        let mut n: c_int = 0;
        if unsafe { count(self.system, &mut n) } != 0 {
            return out;
        }
        for i in 0..n {
            let mut pd: ParamDesc = unsafe { std::mem::zeroed() };
            if unsafe { byidx(self.system, i, &mut pd) } == 0 && !pd.name.is_null() {
                let nm = unsafe { CStr::from_ptr(pd.name) }.to_string_lossy().into_owned();
                out.push((nm, pd.minimum, pd.maximum));
            }
        }
        out
    }

    /// Set a global (system-scope) parameter.
    /// A global parameter by name; false when FMOD refuses it.
    pub fn set_global(&self, name: &str, value: f32) -> bool {
        if let (Ok(f), Ok(c)) = (
            unsafe { self.studio.get::<unsafe extern "C" fn(Sys, *const c_char, f32, c_int) -> c_int>(
                b"FMOD_Studio_System_SetParameterByName") },
            CString::new(name),
        ) {
            return unsafe { f(self.system, c.as_ptr(), value, 0) } == 0;
        }
        false
    }

    /// Set a VCA's volume by path ("vca:/vca_main" ...); false if the
    /// loaded banks have no such VCA. The game's AudioManager applies its
    /// audio settings this way (20260907 FUN_141b8c2c0 / FUN_141b88810,
    /// "set vca from {} to {}").
    pub fn vca_volume(&self, path: &str, v: f32) -> bool {
        let (Ok(get), Ok(set), Ok(c)) = (
            unsafe { self.studio.get::<unsafe extern "C" fn(Sys, *const c_char, *mut *mut c_void) -> c_int>(b"FMOD_Studio_System_GetVCA") },
            unsafe { self.studio.get::<unsafe extern "C" fn(*mut c_void, f32) -> c_int>(b"FMOD_Studio_VCA_SetVolume") },
            CString::new(path),
        ) else { return false };
        let mut vca: *mut c_void = std::ptr::null_mut();
        if unsafe { get(self.system, c.as_ptr(), &mut vca) } != 0 || vca.is_null() {
            return false;
        }
        unsafe { set(vca, v) == 0 }
    }

    pub fn set(&self, name: &str, value: f32) {
        let (Some(i), Ok(f)) = (self.inst, std::panic::catch_unwind(|| {
            let s: Symbol<unsafe extern "C" fn(Inst, *const c_char, f32, c_int) -> c_int> =
                unsafe { self.studio.get(b"FMOD_Studio_EventInstance_SetParameterByName") }
                    .expect("SetParameterByName");
            unsafe { *s }
        })) else { return };
        if let Ok(c) = CString::new(name) {
            unsafe { f(i, c.as_ptr(), value, 0) };
        }
    }

    pub fn set_volume(&self, v: f32) {
        if let Some(i) = self.inst {
            if let Ok(s) = unsafe {
                self.studio.get::<unsafe extern "C" fn(Inst, f32) -> c_int>(
                    b"FMOD_Studio_EventInstance_SetVolume")
            } {
                unsafe { s(i, v) };
            }
        }
    }

    /// FMOD does its mixing on its own thread but needs this called regularly
    /// to process commands and parameter changes.
    pub fn update(&self) {
        if let Ok(s) = unsafe {
            self.studio.get::<unsafe extern "C" fn(Sys) -> c_int>(b"FMOD_Studio_System_Update")
        } {
            unsafe { s(self.system) };
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn placements_fmod_takes() {
        let f = glam::Vec3::new(0.3, -0.05, 0.95).normalize();
        let a = super::attr3([1.0, 2.0, 3.0], [0.0; 3], f.to_array(), [0.0, 1.0, 0.0]);
        let (g, u) = (glam::Vec3::from(a.fwd), glam::Vec3::from(a.up));
        assert!(g.dot(u).abs() < 1e-5 && (u.length() - 1.0).abs() < 1e-5 && u.y > 0.99 && a.pos == [1.0, 2.0, -3.0]);
        assert_eq!(super::attr3([0.0; 3], [0.0; 3], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]).up, [0.0, 1.0, 0.0]);
    }
}
