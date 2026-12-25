//! Talking with ACECM when it started the editor: a finished map goes into
//! the game, and "Drive it in EVO" starts it there.
//!
//! ACECM gives its address in EVOVIEW_ACECM, `http://127.0.0.1:<port>/<path>`
//! (the path may hold a token). Only this PC is ever spoken to. Everything is
//! JSON; an answer has `ok` and, for people, `message`.
//!
//! | | sent | answer besides |
//! |---|---|---|
//! | `GET <address>/state` | | `game`: the game is running |
//! | `POST <address>/built` | `id`, `name`, `project` (folder), `dir` (the built track) | `game` |
//! | `POST <address>/drive` | `id` | |
//! | `POST <address>/share` | `id`, `name`, `dir` (the built track) | `file`: the .acemod it made |

use serde_json::{json, Value};
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::Duration;

#[derive(Clone, Debug, PartialEq)]
pub struct Link {
    host: String,
    path: String,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Answer {
    pub ok: bool,
    pub message: String,
    pub game: bool,
    pub file: Option<std::path::PathBuf>,
    pub cars: Value,
}

impl Link {
    pub fn from_env() -> Option<Link> {
        Link::new(&crate::envc::var("EVOVIEW_ACECM").ok()?)
    }

    /// None for anything that is not this PC.
    pub fn new(url: &str) -> Option<Link> {
        let rest = url.trim().strip_prefix("http://")?;
        let (host, path) = rest.split_once('/').unwrap_or((rest, ""));
        let (name, port) = host.rsplit_once(':')?;
        port.parse::<u16>().ok()?;
        let clean = |s: &str| s.bytes().all(|b| b.is_ascii_graphic());
        (matches!(name, "127.0.0.1" | "localhost" | "[::1]") && clean(path)).then(|| Link { host: host.into(), path: format!("/{}", path.trim_end_matches('/')) })
    }

    fn ask(&self, what: &str, body: Option<Value>, wait: u64) -> Result<Answer, String> {
        let e = |e: std::io::Error| format!("ACECM does not answer: {e}");
        let to = self.host.to_socket_addrs().map_err(e)?.find(|a| a.ip().is_loopback()).ok_or("ACECM is not on this PC")?;
        let mut s = TcpStream::connect_timeout(&to, Duration::from_secs(3)).map_err(e)?;
        s.set_read_timeout(Some(Duration::from_secs(wait))).map_err(e)?;
        s.set_write_timeout(Some(Duration::from_secs(5))).map_err(e)?;
        let b = body.as_ref().map_or(String::new(), |b| b.to_string());
        let path = format!("{}/{what}", self.path.trim_end_matches('/'));
        let head = format!("{} {path} HTTP/1.1\r\nHost: {}\r\nConnection: close\r\nAccept: application/json\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n",
            if body.is_some() { "POST" } else { "GET" }, self.host, b.len());
        s.write_all(head.as_bytes()).and_then(|_| s.write_all(b.as_bytes())).map_err(e)?;
        let mut r = Vec::new();
        s.take(1 << 20).read_to_end(&mut r).map_err(e)?;
        read(&r)
    }

    pub fn state(&self) -> Result<Answer, String> {
        self.ask("state", None, 5)
    }

    /// (the answer may take as long as copying a track does)
    pub fn built(&self, id: &str, name: &str, project: &std::path::Path, dir: &std::path::Path) -> Result<Answer, String> {
        self.ask("built", Some(json!({"id": id, "name": name, "project": project.display().to_string(), "dir": dir.display().to_string()})), 120)
    }

    /// (packing a big track takes its time)
    pub fn share(&self, id: &str, name: &str, dir: &std::path::Path) -> Result<Answer, String> {
        self.ask("share", Some(json!({"id": id, "name": name, "dir": dir.display().to_string()})), 600)
    }

    /// All one can drive on this PC, with their names.
    pub fn cars(&self) -> Result<Vec<super::cars::Entry>, String> {
        let a = self.ask("cars", Some(json!({})), 60)?;
        Ok(a.cars.as_array().into_iter().flatten().filter_map(|c| {
            let s = |k: &str| c.get(k).and_then(|v| v.as_str()).unwrap_or("").trim().to_string();
            let is = |k: &str| c.get(k).and_then(|v| v.as_bool()).unwrap_or(false);
            let (id, name) = (s("id"), s("name"));
            (!id.is_empty()).then(|| super::cars::Entry { name: if name.is_empty() { crate::splash::title(&id) } else { name }, what: if is("ac1") { "AC1" } else if is("mod") { "mod" } else { "" }, id })
        }).collect())
    }

    pub fn drive(&self, id: &str) -> Result<Answer, String> {
        self.ask("drive", Some(json!({"id": id})), 60)
    }
}

/// An HTTP answer with a JSON body, whole or in chunks.
fn read(b: &[u8]) -> Result<Answer, String> {
    let odd = || "ACECM gave an answer this editor does not understand".to_string();
    let cut = b.windows(4).position(|w| w == b"\r\n\r\n").ok_or_else(odd)?;
    let head = String::from_utf8_lossy(&b[..cut]).to_lowercase();
    let code: u32 = head.split_whitespace().nth(1).and_then(|c| c.parse().ok()).ok_or_else(odd)?;
    let mut body = b[cut + 4..].to_vec();
    if head.contains("transfer-encoding: chunked") {
        let (mut out, mut at) = (Vec::new(), 0);
        while let Some(e) = body[at..].windows(2).position(|w| w == b"\r\n") {
            let n = usize::from_str_radix(String::from_utf8_lossy(&body[at..at + e]).split(';').next().unwrap_or("").trim(), 16).map_err(|_| odd())?;
            let from = at + e + 2;
            if n == 0 {
                break;
            }
            out.extend_from_slice(body.get(from..from.checked_add(n).ok_or_else(odd)?).ok_or_else(odd)?);
            at = from + n + 2;
            if at > body.len() {
                break;
            }
        }
        body = out;
    }
    if code == 404 {
        return Err("This ACECM is older than the editor and does not know this yet".into());
    }
    let v: Value = serde_json::from_slice(&body).map_err(|_| odd())?;
    let a = Answer {
        ok: v.get("ok").and_then(|v| v.as_bool()).unwrap_or(code == 200),
        message: v.get("message").or(v.get("error")).and_then(|v| v.as_str()).unwrap_or("").to_string(),
        game: v.get("game").and_then(|v| v.as_bool()).unwrap_or(false),
        file: v.get("file").and_then(|v| v.as_str()).filter(|f| !f.is_empty()).map(Into::into),
        cars: v.get("cars").cloned().unwrap_or(Value::Null),
    };
    if a.ok { Ok(a) } else { Err(if a.message.is_empty() { format!("ACECM could not do it ({code})") } else { a.message }) }
}

/// The game may come before the editor's window: Windows lets only the
/// program in front give that away.
pub fn may_come_forward() {
    #[cfg(windows)]
    {
        #[link(name = "user32")]
        extern "system" {
            fn AllowSetForegroundWindow(process: u32) -> i32;
        }
        // (ASFW_ANY)
        unsafe { AllowSetForegroundWindow(u32::MAX) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    #[test]
    fn only_this_pc_is_spoken_to() {
        assert_eq!(Link::new("http://127.0.0.1:8123/map/tok/"), Some(Link { host: "127.0.0.1:8123".into(), path: "/map/tok".into() }));
        assert!(Link::new("http://localhost:80").is_some());
        for u in ["https://127.0.0.1:1/", "http://example.com:80/x", "http://127.0.0.1.example.com:80/", "http://127.0.0.1/x", "http://127.0.0.1:99999/", "http://127.0.0.1:80/a b", ""] {
            assert!(Link::new(u).is_none(), "{u}");
        }
    }

    #[test]
    fn it_asks_and_understands() {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let at = l.local_addr().unwrap();
        let j = std::thread::spawn(move || {
            let mut seen = Vec::new();
            for a in ["HTTP/1.1 200 OK\r\nContent-Length: 48\r\n\r\n{\"ok\":true,\"message\":\"In the game\",\"game\":true}  ",
                      "HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n5\r\n{\"ok\"\r\n7\r\n:false,\r\n12\r\n\"message\":\"Full\"} \r\n0\r\n\r\n", "HTTP/1.1 404 Not Found\r\n\r\n"] {
                let (mut s, _) = l.accept().unwrap();
                let mut b = [0u8; 4096];
                let mut got = String::new();
                while !got.contains("\r\n\r\n") || (got.starts_with("POST") && !got.ends_with('}')) {
                    let n = s.read(&mut b).unwrap();
                    got += &String::from_utf8_lossy(&b[..n]);
                }
                seen.push(got);
                s.write_all(a.as_bytes()).unwrap();
            }
            seen
        });
        let k = Link::new(&format!("http://{at}/maps/t0k")).unwrap();
        let a = k.built("m1", "My map", std::path::Path::new("p"), std::path::Path::new("d")).unwrap();
        assert!(a.game && a.message == "In the game");
        assert_eq!(k.drive("m1").unwrap_err(), "Full");
        assert!(k.state().unwrap_err().contains("older"));
        let s = j.join().unwrap();
        assert!(s[0].starts_with("POST /maps/t0k/built HTTP/1.1\r\n") && s[0].contains("\"id\":\"m1\"") && s[1].starts_with("POST /maps/t0k/drive") && s[2].starts_with("GET /maps/t0k/state"));
        for n in 0..60 {
            let _ = read(&b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\nffffffffffffffff\r\nxx"[..n]);
        }
    }
}
