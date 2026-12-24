//! Reading a Kunos `.kspkg` archive directly.
//!
//! The game ships every car inside `content.kspkg` (~74 GB). Extracting a car
//! folder just to look at it costs 200-800 MB on disk per car, so the viewer
//! reads the archive in place instead: index once, then pull the handful of
//! entries a car actually needs.
//!
//! LAYOUT
//!     [data region: file bytes, XOR'd with the engine key; each file's key
//!      phase RESETS TO 0 at its own start]
//!     [fixed 64 MiB table: one 256-byte bucket per path, same phase reset,
//!      phase taken relative to the TABLE'S OWN start]
//!
//! Bucket: [0..n] NUL-terminated path, [240..244] u32 size,
//!         [248..256] u64 offset. ⚠ The high dword is load-bearing - this
//!         archive's offsets exceed 2^32.
//!
//! ⚠ `.texturemips` are stored UNENCRYPTED - the engine streams mip pages
//! straight off disk. Decrypting them like everything else yields noise that
//! looks exactly like a de-tiling bug.

use std::collections::HashMap;
use std::fs::File;
use std::path::Path;

const KEY: [u8; 8] = [0xc1, 0x35, 0x11, 0x7d, 0xa9, 0x21, 0x97, 0x9f];
const BUCKET: usize = 256;
const TABLE: u64 = 64 * 1024 * 1024;

#[derive(Clone, Copy)]
pub struct Entry {
    pub offset: u64,
    pub size: u32,
    /// stored as-is rather than XOR'd (`.texturemips`)
    pub plain: bool,
}

/// Where the entries of an archive laid over this one (`lay_over`) begin: its
/// n-th byte is at LAID + n. Far past the end of any file.
const LAID: u64 = 1 << 52;

/// EVOVIEW_MOD_PKG=<file.kspkg>: a car's package laid over the game's, read
/// where it is - to drive a mod car that is not installed, as `--drive-car <its id>`.
fn lay_over() -> Option<&'static Path> {
    static P: std::sync::OnceLock<Option<std::path::PathBuf>> = std::sync::OnceLock::new();
    P.get_or_init(|| crate::envc::var_os("EVOVIEW_MOD_PKG").filter(|p| !p.is_empty()).map(Into::into)).as_deref()
}

/// An archive's open file, one handle a thread: Windows does the reads of
/// one handle one after the other, however many threads ask.
struct Handles {
    path: std::path::PathBuf,
    first: File,
    more: [std::sync::OnceLock<Option<File>>; 15],
    /// the archive laid over it
    over: Option<std::sync::Arc<Handles>>,
}

fn stamp_of(f: &File) -> Option<(u64, std::time::SystemTime)> {
    let m = f.metadata().ok()?;
    Some((m.len(), m.modified().ok()?))
}

impl Handles {
    fn new(path: &Path, first: File) -> std::sync::Arc<Handles> {
        std::sync::Arc::new(Handles { path: path.to_path_buf(), first, more: Default::default(), over: None })
    }

    /// Fill `buf` from `offset` of this archive, or of the one laid over it.
    fn fill(&self, buf: &mut [u8], offset: u64) -> bool {
        match &self.over {
            Some(o) if offset >= LAID => read_at(o.mine(), buf, offset - LAID),
            _ => read_at(self.mine(), buf, offset),
        }
    }

    /// This thread's.
    fn mine(&self) -> &File {
        static NEXT: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
        thread_local!(static SLOT: usize = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed));
        match SLOT.with(|s| *s) % 16 {
            0 => &self.first,
            // (a file put in its place meanwhile is not the one indexed)
            k => self.more[k - 1].get_or_init(|| {
                let same = |a: &File, b: &File| Some(stamp_of(a)? == stamp_of(b)?);
                File::open(&self.path).ok().filter(|f| same(f, &self.first) == Some(true))
            }).as_ref().unwrap_or(&self.first),
        }
    }
}

#[derive(Clone)]
pub struct Package {
    file: std::sync::Arc<Handles>,
    /// full lowercase entry path -> entry
    pub by_path: HashMap<String, Entry>,
    /// `open_whole`: every entry, in place of `by_path`
    pub whole: Option<Index>,
}

/// A plain (unencrypted) entry's bytes, readable in parts after the archive
/// it came from is gone (its own handle on the file).
pub struct PlainSlice {
    file: std::sync::Arc<Handles>,
    offset: u64,
    size: u64,
}

impl PlainSlice {
    pub fn open_file(p: &std::path::Path) -> Option<PlainSlice> {
        let file = File::open(p).ok()?;
        let size = file.metadata().ok()?.len();
        Some(PlainSlice { file: Handles::new(p, file), offset: 0, size })
    }

    /// bytes `start..start + len`, None past the end or on a failed read
    pub fn read(&self, start: u64, len: usize) -> Option<Vec<u8>> {
        if start.checked_add(len as u64)? > self.size {
            return None;
        }
        let mut v = vec![0u8; len];
        self.file.fill(&mut v, self.offset + start).then_some(v)
    }
}

/// Fill `buf` from `offset` without moving a shared file cursor.
fn read_at(f: &File, buf: &mut [u8], offset: u64) -> bool {
    #[cfg(windows)]
    {
        use std::os::windows::fs::FileExt;
        let mut done = 0usize;
        while done < buf.len() {
            match f.seek_read(&mut buf[done..], offset + done as u64) {
                Ok(0) | Err(_) => return false,
                Ok(n) => done += n,
            }
        }
        true
    }
    #[cfg(not(windows))]
    {
        use std::os::unix::fs::FileExt;
        f.read_exact_at(buf, offset).is_ok()
    }
}

/// EVOVIEW_IO_LOG=<file>: each read of an archive (start s, seconds taken,
/// offset, bytes, thread).
fn io_log(offset: u64, bytes: usize, from: std::time::Instant) {
    static TO: std::sync::OnceLock<Option<std::sync::Mutex<std::io::BufWriter<File>>>> = std::sync::OnceLock::new();
    let to = TO.get_or_init(|| crate::envc::var("EVOVIEW_IO_LOG").ok().and_then(|p| File::create(p).ok()).map(|f| std::sync::Mutex::new(std::io::BufWriter::new(f))));
    if let Some(mut f) = to.as_ref().and_then(|f| f.lock().ok()) {
        use std::io::Write;
        let took = from.elapsed().as_secs_f64();
        let _ = writeln!(f, "{:.6} {took:.6} {offset} {bytes} {:?}", crate::perf::since_start() - took, std::thread::current().id());
        let _ = f.flush();
    }
}

fn dexor(buf: &mut [u8], phase: usize) {
    for (i, b) in buf.iter_mut().enumerate() {
        *b ^= KEY[(i + phase) % 8];
    }
}

/// An entry lies wholly inside the data region (before the table).
fn entry_fits(offset: u64, size: u32, table_start: u64) -> bool {
    offset.checked_add(size as u64).map_or(false, |end| end <= table_start)
}

impl Package {
    pub fn open(path: &Path) -> Result<Self, String> {
        Self::open_filtered(path, &[])
    }

    /// Open, keeping only entries whose path starts with one of `prefixes`
    /// (case-insensitive, backslash form). An empty list keeps everything.
    ///
    /// An archive's table (64 MB, ~100k entries) is read once a run: a drive
    /// opens the game's package some forty times, each for a few files.
    pub fn open_filtered(path: &Path, prefixes: &[&str]) -> Result<Self, String> {
        let over = lay_over().filter(|o| *o != path && path.file_name().is_some_and(|n| n.eq_ignore_ascii_case("content.kspkg")));
        Self::open_laid(path, prefixes, over)
    }

    /// `open_filtered`, with the entries of the archive `over` before its own.
    fn open_laid(path: &Path, prefixes: &[&str], over: Option<&Path>) -> Result<Self, String> {
        let over = over.map(|o| Self::open_laid(o, prefixes, None)).transpose()?;
        crate::perf::time("archive index", || {
            let file = File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
            let index = index_of(path, &file)?;
            let mut by_path = HashMap::new();
            if prefixes.is_empty() {
                by_path.extend(index.iter().cloned());
            }
            for q in prefixes {
                let q = q.to_ascii_lowercase();
                let from = index.partition_point(|e| e.0.as_str() < q.as_str());
                by_path.extend(index[from..].iter().take_while(|e| e.0.starts_with(&q)).cloned());
            }
            let mut file = Handles::new(path, file);
            if let (Some(o), Some(h)) = (over, std::sync::Arc::get_mut(&mut file)) {
                by_path.extend(o.by_path.into_iter().map(|(k, e)| (k, Entry { offset: LAID + e.offset, ..e })));
                h.over = Some(o.file);
            }
            Ok(Package { file, by_path, whole: None })
        })
    }

    /// All of the archive, as the shared index and no `by_path` of its own
    /// (100k names copied): for load.rs, which makes its own table of it.
    pub fn open_whole(path: &Path) -> Result<Self, String> {
        if lay_over().is_some() {
            return Self::open(path);
        }
        crate::perf::time("archive index", || {
            let file = File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
            let index = index_of(path, &file)?;
            Ok(Package { file: Handles::new(path, file), by_path: HashMap::new(), whole: Some(index) })
        })
    }

    /// Is there an entry that starts with `prefix` (lowercase, backslashes)
    /// and is as `ok` wants it?
    pub fn any_under(&self, prefix: &str, ok: impl Fn(&str) -> bool) -> bool {
        match &self.whole {
            Some(ix) => {
                let from = ix.partition_point(|e| e.0.as_str() < prefix);
                ix[from..].iter().take_while(|e| e.0.starts_with(prefix)).any(|e| ok(&e.0))
            }
            None => self.by_path.keys().any(|k| k.starts_with(prefix) && ok(k)),
        }
    }
}

/// Every file entry of an archive, by its lowercase path, sorted.
pub type Index = std::sync::Arc<Vec<(String, Entry)>>;

/// The archive's index: the one read before if the file is still the same
/// (path, length, time written), else read now. (Others wait for the read
/// rather than do it again; a mod reopened after a change is read anew.)
fn index_of(path: &Path, file: &File) -> Result<Index, String> {
    type Known = (std::path::PathBuf, u64, Option<std::time::SystemTime>, Index);
    static KNOWN: std::sync::Mutex<Vec<Known>> = std::sync::Mutex::new(Vec::new());
    let meta = file.metadata().map_err(|e| e.to_string())?;
    let (len, time) = (meta.len(), meta.modified().ok());
    let mut known = KNOWN.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(k) = known.iter().find(|k| k.0 == path && k.1 == len && k.2 == time) {
        return Ok(k.3.clone());
    }
    let index: Index = std::sync::Arc::new(read_index(file, len)?);
    known.retain(|k| k.0 != path);
    known.push((path.to_path_buf(), len, time, index.clone()));
    Ok(index)
}

/// The table at the archive's end, read and decoded by several threads.
fn read_index(file: &File, total: u64) -> Result<Vec<(String, Entry)>, String> {
    if total <= TABLE {
        return Err("file is too small to be a .kspkg".into());
    }
    let table_start = total - TABLE;
    const PIECE: usize = 4 << 20;
    let n = TABLE as usize / PIECE;
    let next = std::sync::atomic::AtomicUsize::new(0);
    let mut pieces: Vec<(usize, Result<Vec<(String, Entry)>, String>)> = std::thread::scope(|s| {
        let work: Vec<_> = (0..8).map(|_| s.spawn(|| {
            let (mut buf, mut out) = (vec![0u8; PIECE], Vec::new());
            loop {
                let k = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                if k >= n {
                    return out;
                }
                let ok = read_at(file, &mut buf, table_start + (k * PIECE) as u64);
                out.push((k, if ok { Ok(read_buckets(&buf, table_start)) } else { Err("its table cannot be read".to_string()) }));
            }
        })).collect();
        work.into_iter().flat_map(|t| t.join().unwrap_or_else(|e| std::panic::resume_unwind(e))).collect()
    });
    pieces.sort_by_key(|p| p.0);
    let mut out: Vec<(String, Entry)> = Vec::new();
    for (_, p) in pieces {
        out.append(&mut p?);
    }
    // (a path twice: the later bucket's, as a map would have it. Each piece
    // is sorted already: the sort only merges them)
    out.sort_by(|a, b| a.0.cmp(&b.0));
    out.reverse();
    out.dedup_by(|a, b| a.0 == b.0);
    out.reverse();
    Ok(out)
}

/// The entries of a piece of the table that starts on a key's first byte,
/// sorted.
fn read_buckets(buf: &[u8], table_start: u64) -> Vec<(String, Entry)> {
    let mut out: Vec<(String, Entry)> = Vec::new();
    for raw in buf.chunks_exact(BUCKET) {
        // an empty bucket: zeros, which the key's own bytes are. Skipping
        // them before decrypting is what keeps indexing quick.
        if raw[..8] == KEY {
            continue;
        }
        let mut dec = [0u8; BUCKET];
        dec.copy_from_slice(raw);
        dexor(&mut dec, 0);
        let end = match dec.iter().position(|&c| c == 0) {
            Some(0) | None => continue,
            Some(e) => e,
        };
        let Ok(p) = std::str::from_utf8(&dec[..end]) else { continue };
        if !p.contains('\\') {
            continue;
        }
        let size = u32::from_le_bytes(dec[240..244].try_into().unwrap());
        if size == 0 {
            continue;               // directory entry
        }
        let offset = u64::from_le_bytes(dec[248..256].try_into().unwrap());
        // ⚠ only entries inside the data region: a corrupt or hostile
        // one had `read` zero-allocate up to 4 GB before failing
        if !entry_fits(offset, size, table_start) {
            continue;
        }
        let low = p.to_lowercase();
        let plain = low.ends_with(".texturemips");
        out.push((low, Entry { offset, size, plain }));
    }
    out.sort_by(|a, b| a.0.cmp(&b.0));
    out
}

impl Package {
    /// Read one entry. Positional (no shared seek cursor), so it takes
    /// `&self` and several threads can read the same archive at once.
    pub fn read(&self, e: Entry) -> Vec<u8> {
        let mut v = vec![0u8; e.size as usize];
        let t = std::time::Instant::now();
        if !self.file.fill(&mut v, e.offset) {
            return Vec::new();
        }
        crate::perf::add("pkg io", t.elapsed().as_secs_f64());
        crate::perf::add_bytes("pkg io", v.len() as u64);
        io_log(e.offset, v.len(), t);
        if !e.plain {
            let t = std::time::Instant::now();
            dexor(&mut v, 0);
            crate::perf::add("pkg dexor", t.elapsed().as_secs_f64());
        }
        v
    }

    /// `len` bytes of the archive from `offset`, as they lie there: several
    /// entries that are neighbours in one read (load.rs read_batch).
    pub fn read_run(&self, offset: u64, len: usize) -> Option<Vec<u8>> {
        let mut v = vec![0u8; len];
        let t = std::time::Instant::now();
        if !self.file.fill(&mut v, offset) {
            return None;
        }
        crate::perf::add("pkg io", t.elapsed().as_secs_f64());
        crate::perf::add_bytes("pkg io", len as u64);
        io_log(offset, len, t);
        Some(v)
    }

    /// The archive from `offset`, `len` long, but only these parts of it
    /// read; the rest is zero.
    pub fn read_parts(&self, offset: u64, len: usize, parts: &[(usize, usize)]) -> Option<Vec<u8>> {
        let mut v = vec![0u8; len];
        let t = std::time::Instant::now();
        let mut n = 0;
        for &(a, b) in parts {
            if !self.file.fill(v.get_mut(a..b)?, offset + a as u64) {
                return None;
            }
            n += b - a;
        }
        crate::perf::add("pkg io", t.elapsed().as_secs_f64());
        crate::perf::add_bytes("pkg io", n as u64);
        io_log(offset, n, t);
        Some(v)
    }

    /// An entry's bytes out of such a run, from `start` on.
    pub fn unpack(e: Entry, start: usize, raw: &mut [u8]) {
        if !e.plain {
            dexor(raw, start % 8);
        }
    }

    /// A plain entry as a slice of its own (None for an encrypted one).
    pub fn plain_slice(&self, e: Entry) -> Option<PlainSlice> {
        if !e.plain {
            return None;
        }
        Some(PlainSlice { file: self.file.clone(), offset: e.offset, size: e.size as u64 })
    }

    /// `read`, but only bytes `start..` of a plain (unencrypted) entry are
    /// read; the ones before stay zero. A texture's skipped top mips are the
    /// front of its `.texturemips`, and most of its bytes (load.rs).
    pub fn read_from(&self, e: Entry, start: usize) -> Vec<u8> {
        if !e.plain || start == 0 || start >= e.size as usize {
            return self.read(e);
        }
        let mut v = vec![0u8; e.size as usize];
        let t = std::time::Instant::now();
        if !self.file.fill(&mut v[start..], e.offset + start as u64) {
            return Vec::new();
        }
        crate::perf::add("pkg io", t.elapsed().as_secs_f64());
        crate::perf::add_bytes("pkg io", (v.len() - start) as u64);
        io_log(e.offset + start as u64, v.len() - start, t);
        v
    }

    /// Every track folder that has static meshes. `common_assets` is shared
    /// kit, not a circuit.
    pub fn tracks(&self) -> Vec<String> {
        let mut out: Vec<String> = self
            .by_path
            .keys()
            .filter(|p| {
                let low = p.to_lowercase();
                low.starts_with("content\\tracks\\")
                    && low.ends_with(".mesh")
                    && !low.contains("\\common_assets\\")
            })
            .filter_map(|p| p.split('\\').nth(2).map(|s| s.to_string()))
            .filter(|c| !c.eq_ignore_ascii_case("common_assets"))
            .collect();
        out.sort();
        out.dedup();
        out
    }

    /// Every car id in the archive that actually has geometry.
    pub fn cars(&self) -> Vec<String> {
        let mut out: Vec<String> = self
            .by_path
            .keys()
            .filter(|p| p.starts_with("content\\cars\\") && p.contains("\\meshes\\")
                && p.ends_with(".mesh"))
            .filter_map(|p| p.split('\\').nth(2).map(|s| s.to_string()))
            .filter(|c| !c.starts_with("common"))
            .collect();
        out.sort();
        out.dedup();
        out
    }
}

#[cfg(test)]
mod tests {
    use super::entry_fits;

    /// An archive of its own making: read once, filtered by prefix whatever the
    /// case, read anew when it changes.
    #[test]
    fn index_kept_and_filtered() {
        let make = |names: &[&str]| {
            let mut data: Vec<u8> = vec![0; 64];
            let table = data.len();
            for ph in 0..super::TABLE as usize / super::BUCKET {
                let mut b = [0u8; super::BUCKET];
                if let Some(n) = names.get(ph) {
                    b[..n.len()].copy_from_slice(n.as_bytes());
                    b[240..244].copy_from_slice(&(10 + ph as u32).to_le_bytes());
                }
                super::dexor(&mut b, 0);
                data.extend_from_slice(&b);
            }
            assert_eq!(data.len() - table, super::TABLE as usize);
            data
        };
        let f = std::env::temp_dir().join(format!("evoview_index_{}.kspkg", std::process::id()));
        std::fs::write(&f, make(&["Content\\B\\two.x", "content\\a\\one.texturemips", "content\\b\\two.x", "content\\bc\\z.x"])).unwrap();
        let keys = |p: &super::Package| { let mut k: Vec<(String, u32)> = p.by_path.iter().map(|(k, e)| (k.clone(), e.size)).collect(); k.sort(); k };
        let all = super::Package::open(&f).unwrap();
        assert_eq!(keys(&all), [("content\\a\\one.texturemips".to_string(), 11), ("content\\b\\two.x".into(), 12), ("content\\bc\\z.x".into(), 13)]);
        assert!(all.by_path["content\\a\\one.texturemips"].plain);
        let some = super::Package::open_filtered(&f, &["CONTENT\\b\\", "content\\zz"]).unwrap();
        assert_eq!(keys(&some), [("content\\b\\two.x".to_string(), 12)]);
        let mut other = make(&["content\\n\\new.x"]);
        other.insert(0, 0);
        std::fs::write(&f, other).unwrap();
        assert_eq!(keys(&super::Package::open(&f).unwrap()), [("content\\n\\new.x".to_string(), 10)]);
        // another laid over it: its files are read from it and win
        let g = f.with_extension("over.kspkg");
        let mut mine = make(&["content\\n\\own.texturemips", "content\\n\\new.x"]);
        mine[..64].fill(7);
        std::fs::write(&g, mine).unwrap();
        let p = super::Package::open_laid(&f, &["content\\n\\"], Some(&g)).unwrap();
        assert_eq!(keys(&p), [("content\\n\\new.x".to_string(), 11), ("content\\n\\own.texturemips".into(), 10)]);
        assert_eq!(p.read(p.by_path["content\\n\\own.texturemips"]), [7; 10]);
        drop(p);
        let _ = (std::fs::remove_file(&f), std::fs::remove_file(&g));
    }

    #[test]
    fn entries_must_fit_the_data_region() {
        assert!(entry_fits(0, 100, 100));
        assert!(!entry_fits(1, 100, 100));
        assert!(!entry_fits(u64::MAX, 2, u64::MAX));
        assert!(!entry_fits(u64::MAX - 1, u32::MAX, 1 << 40));
    }
}
