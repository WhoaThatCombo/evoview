//! The process environment, read through a cache.
//!
//! evoview is configured by ~550 `EVOVIEW_*` lookups, many of them inside
//! the frame loop (per car, per pass, per uniform). On Windows each
//! `std::env::var` takes the environment lock, asks the OS and converts
//! UTF-16, and a sampled 53-car replay frame spent ~9% of its CPU there.
//! Values are cached per key on first read.
//!
//! ⚠ Every change to the environment must go through `set_var` /
//! `remove_var` here, which drop the key from the cache - evoview sets a
//! few variables itself (a look while loading an AI car, the render scale
//! DLSS / FSR pick, the driving defaults). Iterating `std::env::vars()` is
//! not cached.

use std::cell::RefCell;
use std::collections::HashMap;
use std::env::VarError;
use std::ffi::{OsStr, OsString};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::RwLock;

/// A switch read once a run, for the ones the physics asks for hundreds of
/// times a step. ⚠ Only for keys evoview never sets itself.
macro_rules! once {
    ($k:literal, $t:ty, $f:expr) => {{
        static V: std::sync::OnceLock<$t> = std::sync::OnceLock::new();
        V.get_or_init(|| {
            let f: fn(Option<String>) -> $t = $f;
            f(crate::envc::var($k).ok())
        })
    }};
}

/// `once`: is the switch there at all?
macro_rules! is_set {
    ($k:literal) => { *crate::envc::once!($k, bool, |v| v.is_some()) };
}

/// `once`: on unless it says 0.
macro_rules! not_off {
    ($k:literal) => { *crate::envc::once!($k, bool, |v| v.map_or(true, |v| v != "0")) };
}

pub(crate) use {is_set, not_off, once};

/// A number, `d` where it is unset or none.
pub fn f32_or(k: &str, d: f32) -> f32 {
    var(k).ok().and_then(|v| v.parse().ok()).unwrap_or(d)
}

/// Bumped by every change: a thread's own copies (`NEAR`) are good while it
/// stands still.
static GEN: AtomicU64 = AtomicU64::new(1);

/// One key a thread has looked up: the value, and GEN then.
struct Near {
    gen: u64,
    key: OsString,
    val: Option<OsString>,
}

const NEAR_SLOTS: usize = 1024;

thread_local! {
    /// This thread's copies, by where the key's text lies (nearly every key
    /// is a literal). The shared map's lock and hash were 5 % of the race's
    /// physics, asked for a few dozen switches a car a step.
    static NEAR: RefCell<Vec<Option<Near>>> = const { RefCell::new(Vec::new()) };
}

static CACHE: RwLock<Option<HashMap<OsString, Option<OsString>>>> = RwLock::new(None);

/// `std::env::var_os`, cached.
pub fn var_os<K: AsRef<OsStr>>(key: K) -> Option<OsString> {
    let k = key.as_ref();
    let gen = GEN.load(Ordering::Acquire);
    let at = ((k.as_encoded_bytes().as_ptr() as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15) >> 54) as usize;
    // (the text is compared too: a key built on the heap can lie where another lay)
    let known = NEAR.try_with(|n| n.try_borrow().ok().and_then(|n| {
        n.get(at)?.as_ref().filter(|e| e.gen == gen && e.key == k).map(|e| e.val.clone())
    }));
    if let Ok(Some(v)) = known {
        return v;
    }
    let v = shared(k);
    let _ = NEAR.try_with(|n| if let Ok(mut n) = n.try_borrow_mut() {
        if n.is_empty() {
            n.resize_with(NEAR_SLOTS, || None);
        }
        n[at] = Some(Near { gen, key: k.to_os_string(), val: v.clone() });
    });
    v
}

fn shared(k: &OsStr) -> Option<OsString> {
    if let Ok(c) = CACHE.read() {
        if let Some(v) = c.as_ref().and_then(|m| m.get(k)) {
            return v.clone();
        }
    }
    // ⚠ the OS read under the write lock: read unlocked, a `set_var` on
    // another thread could land between the read and the insert, and the
    // stale value was then cached for good
    let Ok(mut c) = CACHE.write() else { return std::env::var_os(k) };
    let m = c.get_or_insert_with(HashMap::new);
    if let Some(v) = m.get(k) {
        return v.clone();
    }
    let v = std::env::var_os(k);
    m.insert(k.to_os_string(), v.clone());
    v
}

/// `std::env::var`, cached (the same errors).
pub fn var<K: AsRef<OsStr>>(key: K) -> Result<String, VarError> {
    match var_os(key) {
        Some(s) => s.into_string().map_err(VarError::NotUnicode),
        None => Err(VarError::NotPresent),
    }
}

/// The OS change and the cache entry under one lock, the entry set to the
/// new value (not just dropped: a reader that raced the change re-cached
/// the old one).
fn store(k: &OsStr, v: Option<&OsStr>) {
    let mut c = CACHE.write().unwrap_or_else(|p| p.into_inner());
    match v {
        Some(v) => std::env::set_var(k, v),
        None => std::env::remove_var(k),
    }
    c.get_or_insert_with(HashMap::new).insert(k.to_os_string(), v.map(OsStr::to_os_string));
    GEN.fetch_add(1, Ordering::Release);
}

/// `std::env::set_var`, keeping the cache true.
pub fn set_var<K: AsRef<OsStr>, V: AsRef<OsStr>>(key: K, value: V) {
    store(key.as_ref(), Some(value.as_ref()));
}

/// `std::env::remove_var`, keeping the cache true.
pub fn remove_var<K: AsRef<OsStr>>(key: K) {
    store(key.as_ref(), None);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn follows_set_and_remove() {
        let k = "EVOVIEW_ENVC_TEST_KEY";
        remove_var(k);
        assert!(var(k).is_err());
        set_var(k, "1.5");
        assert_eq!(var(k).as_deref(), Ok("1.5"));
        set_var(k, "2");
        assert_eq!(var(k).as_deref(), Ok("2"));
        assert_eq!(var_os(k), Some(OsString::from("2")));
        remove_var(k);
        assert_eq!(var(k), Err(VarError::NotPresent));
        assert_eq!(var_os(k), None);
        // another thread's change is seen by this one's copy
        std::thread::spawn(move || set_var(k, "3")).join().unwrap();
        assert_eq!(var(k).as_deref(), Ok("3"));
        remove_var(k);
        // two keys in the same place, one after the other
        let mut s = String::from("EVOVIEW_ENVC_TEST_A");
        set_var("EVOVIEW_ENVC_TEST_A", "a");
        assert_eq!(var(&s).as_deref(), Ok("a"));
        s.replace_range(s.len() - 1.., "B");
        assert!(var(&s).is_err());
        remove_var("EVOVIEW_ENVC_TEST_A");
    }
}
