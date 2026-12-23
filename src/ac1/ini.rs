//! Assetto Corsa (2014) ini and lut files, read the way the game reads them
//! (the rules of rustyAC's port of AC's `INIReader`, crates/rustyac-physics
//! src/data/ini.rs - written afresh here, the parsing rules only):
//!
//! - a line holding both `[` and `]` anywhere is a section header (even in a
//!   comment);
//! - `;` and `//` start a comment;
//! - a repeated section header empties the section; a repeated key keeps its
//!   first non-empty value;
//! - numbers are read like C `strtod`: the leading number, the rest ignored
//!   (`0.53 ; front share` is 0.53, `abc` is 0).
//!
//! A `.lut` is `x|y` per line (comments as above).

use std::collections::HashMap;

#[derive(Clone, Debug, Default)]
pub struct Ini {
    /// section -> key -> value (upper-case section and key names as written)
    sections: HashMap<String, HashMap<String, String>>,
    /// section names in file order (first appearance)
    order: Vec<String>,
}

/// The text before a comment.
fn strip_comment(line: &str) -> &str {
    let mut end = line.len();
    if let Some(i) = line.find(';') {
        end = end.min(i);
    }
    if let Some(i) = line.find("//") {
        end = end.min(i);
    }
    &line[..end]
}

/// C `strtod` on the start of `s` (after blanks): the longest leading
/// number, 0 when there is none.
pub fn leading_f32(s: &str) -> Option<f32> {
    let s = s.trim_start();
    let b = s.as_bytes();
    let mut i = 0;
    if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
        i += 1;
    }
    let d0 = i;
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
    }
    if i < b.len() && b[i] == b'.' {
        i += 1;
        while i < b.len() && b[i].is_ascii_digit() {
            i += 1;
        }
    }
    if i == d0 || (i == d0 + 1 && b[d0] == b'.') {
        return None;
    }
    // an exponent only when digits follow it
    if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
        let mut j = i + 1;
        if j < b.len() && (b[j] == b'+' || b[j] == b'-') {
            j += 1;
        }
        let e0 = j;
        while j < b.len() && b[j].is_ascii_digit() {
            j += 1;
        }
        if j > e0 {
            i = j;
        }
    }
    s[..i].parse::<f32>().ok()
}

impl Ini {
    pub fn parse(bytes: &[u8]) -> Ini {
        let text = String::from_utf8_lossy(bytes.strip_prefix(&[0xef, 0xbb, 0xbf]).unwrap_or(bytes)).into_owned();
        let mut ini = Ini::default();
        let mut cur: Option<String> = None;
        for raw in text.lines() {
            // a header wins even inside a comment (AC's quirk)
            if let (Some(a), Some(b)) = (raw.find('['), raw.find(']')) {
                if a < b {
                    let name = raw[a + 1..b].trim().to_string();
                    if !ini.order.contains(&name) {
                        ini.order.push(name.clone());
                    }
                    // a repeated header empties the section
                    ini.sections.insert(name.clone(), HashMap::new());
                    cur = Some(name);
                    continue;
                }
            }
            let line = strip_comment(raw);
            let Some(eq) = line.find('=') else { continue };
            let Some(sec) = cur.as_ref() else { continue };
            let key = line[..eq].trim().to_string();
            let val = line[eq + 1..].trim().to_string();
            let s = ini.sections.get_mut(sec).unwrap();
            match s.get(&key) {
                Some(v) if !v.is_empty() => {}
                _ => {
                    s.insert(key, val);
                }
            }
        }
        ini
    }

    pub fn has(&self, section: &str) -> bool {
        self.sections.contains_key(section)
    }

    /// Section names in file order.
    pub fn sections(&self) -> &[String] {
        &self.order
    }

    pub fn get(&self, section: &str, key: &str) -> Option<&str> {
        self.sections.get(section)?.get(key).map(|s| s.as_str())
    }

    pub fn str_or(&self, section: &str, key: &str, d: &str) -> String {
        self.get(section, key).filter(|v| !v.is_empty()).unwrap_or(d).to_string()
    }

    pub fn f32(&self, section: &str, key: &str) -> Option<f32> {
        self.get(section, key).and_then(leading_f32)
    }

    pub fn f32_or(&self, section: &str, key: &str, d: f32) -> f32 {
        self.f32(section, key).unwrap_or(d)
    }

    /// `x, y, z` (missing parts 0).
    pub fn vec3(&self, section: &str, key: &str) -> Option<[f32; 3]> {
        let v = self.get(section, key)?;
        let mut out = [0.0f32; 3];
        let mut any = false;
        for (o, p) in out.iter_mut().zip(v.split(',')) {
            if let Some(x) = leading_f32(p) {
                *o = x;
                any = true;
            }
        }
        any.then_some(out)
    }
}

/// A `.lut`: `x|y` lines, sorted by x.
/// The numbers of `1, 0.5, 2`.
pub fn floats(v: &str) -> Vec<f32> {
    v.split(',').filter_map(leading_f32).collect()
}

pub fn parse_lut(bytes: &[u8]) -> Vec<(f32, f32)> {
    let text = String::from_utf8_lossy(bytes);
    let mut out: Vec<(f32, f32)> = text.lines().filter_map(|l| {
        let l = strip_comment(l);
        let (a, b) = l.split_once('|')?;
        Some((leading_f32(a)?, leading_f32(b)?))
    }).collect();
    out.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    out
}

/// A value an ini gives inline as a curve: `(|0=1|100=0.5|)` (AC's
/// inline lut form).
pub fn parse_inline_lut(v: &str) -> Vec<(f32, f32)> {
    let v = v.trim().trim_start_matches('(').trim_end_matches(')');
    let mut out: Vec<(f32, f32)> = v.split('|').filter_map(|p| {
        let (a, b) = p.split_once('=')?;
        Some((leading_f32(a)?, leading_f32(b)?))
    }).collect();
    out.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    out
}

/// Linear interpolation in a sorted lut, clamped at the ends.
pub fn lut_at(l: &[(f32, f32)], x: f32) -> f32 {
    match l.len() {
        0 => 0.0,
        1 => l[0].1,
        _ => {
            if x <= l[0].0 {
                return l[0].1;
            }
            for w in l.windows(2) {
                if x <= w[1].0 {
                    let t = (x - w[0].0) / (w[1].0 - w[0].0).max(1e-6);
                    return w[0].1 + (w[1].1 - w[0].1) * t;
                }
            }
            l[l.len() - 1].1
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_like_strtod() {
        assert_eq!(leading_f32("0.53\t\t; front"), Some(0.53));
        assert_eq!(leading_f32(" -0.15 "), Some(-0.15));
        assert_eq!(leading_f32("1e3x"), Some(1000.0));
        assert_eq!(leading_f32("2e"), Some(2.0));
        assert_eq!(leading_f32("abc"), None);
        assert_eq!(leading_f32("."), None);
        assert_eq!(leading_f32(".5"), Some(0.5));
    }

    #[test]
    fn sections_keys_and_quirks() {
        let ini = Ini::parse(b"[HEADER]\nVERSION=2 ; v\n[BASIC]\nWHEELBASE=2.310 ; m\nCG_LOCATION=0.53\nX=\nX=4\nX=5\n[FRONT]\nPOS=0.38, 0.12 ,-0.13\nK=1 ; [deg]\nLOST=1\n");
        assert_eq!(ini.f32("HEADER", "VERSION"), Some(2.0));
        assert_eq!(ini.f32("BASIC", "WHEELBASE"), Some(2.31));
        // first non-empty value wins
        assert_eq!(ini.f32("BASIC", "X"), Some(4.0));
        // `[deg]` in the comment started a section: FRONT has POS only
        assert_eq!(ini.vec3("FRONT", "POS"), Some([0.38, 0.12, -0.13]));
        assert_eq!(ini.f32("FRONT", "LOST"), None);
        assert_eq!(ini.f32("deg", "LOST"), Some(1.0));
        assert!(ini.has("FRONT"));
    }

    #[test]
    fn luts() {
        let l = parse_lut(b"0|100\n1000|110 ; x\n\n500|105\n");
        assert_eq!(l, vec![(0.0, 100.0), (500.0, 105.0), (1000.0, 110.0)]);
        assert_eq!(lut_at(&l, 750.0), 107.5);
        assert_eq!(lut_at(&l, -5.0), 100.0);
        assert_eq!(lut_at(&l, 5000.0), 110.0);
        assert_eq!(parse_inline_lut("(|0=1|100=0.5|)"), vec![(0.0, 1.0), (100.0, 0.5)]);
    }
}
