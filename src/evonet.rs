//! evonet: evoview's own multiplayer - a small server (`evoview --host`) and
//! the client side of `Mp` for it. Unlike the game's dedicated server it
//! names cars and tracks by string, so AC1 content (`ac1:<folder>`) and EVO
//! content share a session; nothing is checked against content.kspkg.
//!
//! Netcode:
//! - TCP carries control as length-prefixed JSON (u32 LE + body): hello /
//!   welcome / join / leave / chat / ping.
//! - UDP carries car state at the server's rate (30 Hz default). Each packet
//!   holds the newest state AND the one before, so a single lost packet
//!   costs nothing. The server relays a packet to every other player as it
//!   arrives (no tick to wait for) after checking it came from its owner.
//! - Clock sync, NTP style: the client pings, keeps the 16 latest samples
//!   and takes the offset of the quickest round trip (its error is at most
//!   half that trip), then slews toward newer quick samples at 2 ms a step.
//!   Every state is stamped in SERVER time, so all remote cars are played at
//!   one common moment - two cars side by side stay side by side. (The game
//!   protocol stamps with each sender's own clock; evoview has to guess a
//!   per-car offset there.)
//! - Playback delay adapts to the measured lateness of packets (95th
//!   percentile, plus half a send interval), between 35 and 350 ms: a clean
//!   LAN plays ~40 ms behind, a jittery route as far back as it needs to stay
//!   interpolating. Past the newest state a car is carried on (dead
//!   reckoning) for at most 0.25 s, by Hist::at.
//! - Contacts (mpcollide.rs): each client pushes only its own car out of the
//!   others, against where they are now (newest state carried on), and
//!   sends the car it hit a UDP hit (impulse, contact point); the server
//!   passes it to that car's owner only, who applies it unless it saw the
//!   contact itself. Older clients and servers ignore the packet kind, so
//!   PROTO stays 1 (contacts are then one-sided).
//!
//! - Outside a session: a TCP `info` (instead of hello) gets the server's
//!   name, track, allowed cars and players with their laps, and the
//!   connection closes; a UDP INFO_Q datagram (`EVONET?`, padded to
//!   INFO_Q_BYTES) gets the short form back, never larger than the question
//!   (no amplification) - LAN discovery by broadcast. `admin` (from loopback
//!   only, with the key the host was started with in EVOVIEW_EVONET_ADMIN)
//!   kicks a player or says something to everyone.
//! - Players report their laps (`lap`: ms, valid, pit); the server keeps
//!   each one's count, last and best, announces personal bests in chat and
//!   lists them in `info` (the host's leaderboard).
//! - Sessions (`--race-laps N`, with `--practice MIN` / `--qualify MIN`
//!   before it): practice -> qualifying -> race -> results, then round
//!   again. The server sends `session` on every change (and in the welcome):
//!   kind, start / end / lights-out in server time, race laps, the grid (ids
//!   in order, from qualifying's best laps) and, in a race, the order (laps
//!   done, when the last one was) and at the end the results. Clients put
//!   themselves on their grid slot and hold until lights out on the shared
//!   clock. Older clients ignore the message (PROTO stays 1). An empty
//!   server waits at the start of the first session.
//!
//! Address form for the client: EVOVIEW_MP=evonet://host:port (or evonet:host:port).

use super::*;
use serde_json::{json, Value};
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpListener, ToSocketAddrs};

pub const PROTO: u64 = 1;
pub const DEFAULT_PORT: u16 = 9750;
/// largest TCP message (a hello carries a car's look, a few KB as hex)
const MAX_MSG: usize = 512 * 1024;
/// largest look (CarFinalStateData) a player may send
const MAX_LOOK: usize = 128 * 1024;

const K_BIND: u8 = 1;
const K_PING: u8 = 2;
const K_PONG: u8 = 3;
const K_BIND_OK: u8 = 4;
const K_STATE: u8 = 0x10;
const K_HIT: u8 = 0x11;
/// `[K_HIT, from u16, to u16, t f64, impulse 3 f32, point 3 f32, mass f32]`
const HIT_BYTES: usize = 41;
/// one state on the wire: t f64, pos/ypr/vel 9 f32, rpm u16, gear u8,
/// throttle u8, brake u8, steer i16, wheel f32
const STATE_BYTES: usize = 55;
/// LAN discovery: the question (`EVONET?` + zero padding to INFO_Q_BYTES)
/// and the answer (INFO_R + compact JSON, at most INFO_Q_BYTES in all)
const K_INFO_Q: u8 = 0x20;
const K_INFO_R: u8 = 0x21;
pub const INFO_Q_BYTES: usize = 512;
/// laps reported outside 10 s .. 2 h are not laps
const LAP_MS: std::ops::RangeInclusive<u64> = 10_000..=7_200_000;

/// The UDP discovery question.
#[cfg(test)]
pub fn info_query() -> Vec<u8> {
    let mut b = vec![0u8; INFO_Q_BYTES];
    b[0] = K_INFO_Q;
    b[1..8].copy_from_slice(b"EVONET?");
    b
}

/// The server address of an evonet EVOVIEW_MP value, None for a game server.
pub fn addr_of(mp: &str) -> Option<&str> {
    mp.strip_prefix("evonet://").or_else(|| mp.strip_prefix("evonet:"))
}

/// A car or track name a peer may hand us: a plain EVO id, or
/// `ac1:<folder>[/<layout>]` with plain folder names.
pub fn content_ok(s: &str) -> bool {
    let plain = |p: &str| (1..=100).contains(&p.len()) && p != "." && p != ".."
        && p.chars().all(|c| c.is_ascii_alphanumeric() || "_-. ".contains(c));
    match s.strip_prefix("ac1:") {
        Some(rest) => {
            let mut it = rest.split('/');
            it.next().is_some_and(plain) && it.next().map_or(true, plain) && it.next().is_none()
        }
        None => (1..=100).contains(&s.len()) && s.chars().all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-'),
    }
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

fn unhex(s: &str) -> Option<Vec<u8>> {
    if s.len() % 2 != 0 || s.len() > MAX_LOOK * 2 {
        return None;
    }
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(s.get(i..i + 2)?, 16).ok()).collect()
}

fn write_msg(s: &mut TcpStream, v: &Value) -> std::io::Result<()> {
    let b = serde_json::to_vec(v)?;
    let mut f = (b.len() as u32).to_le_bytes().to_vec();
    f.extend_from_slice(&b);
    s.write_all(&f)
}

fn read_msg(s: &mut TcpStream) -> std::io::Result<Value> {
    let mut h = [0u8; 4];
    s.read_exact(&mut h)?;
    let n = u32::from_le_bytes(h) as usize;
    if n > MAX_MSG {
        return Err(std::io::Error::other(format!("message too large ({n} bytes)")));
    }
    let mut b = vec![0; n];
    s.read_exact(&mut b)?;
    serde_json::from_slice(&b).map_err(std::io::Error::other)
}

fn put_state(b: &mut Vec<u8>, t: f64, s: &CarState) {
    b.extend_from_slice(&t.to_le_bytes());
    for v in [s.pos, s.ypr, s.vel] {
        for c in v.to_array() {
            b.extend_from_slice(&c.to_le_bytes());
        }
    }
    b.extend_from_slice(&s.rpm.to_le_bytes());
    b.push(s.gear);
    b.push((s.throttle.clamp(0.0, 1.0) * 255.0).round() as u8);
    b.push((s.brake.clamp(0.0, 1.0) * 255.0).round() as u8);
    b.extend_from_slice(&((s.steer.clamp(-1.0, 1.0) * 32767.0).round() as i16).to_le_bytes());
    b.extend_from_slice(&s.wheel.to_le_bytes());
}

fn get_state(p: &[u8]) -> Option<(f64, CarState)> {
    if p.len() < STATE_BYTES {
        return None;
    }
    let f = |o: usize| f32::from_le_bytes([p[o], p[o + 1], p[o + 2], p[o + 3]]);
    let v = |o: usize| Vec3::new(f(o), f(o + 4), f(o + 8));
    let t = f64::from_le_bytes(p[0..8].try_into().ok()?);
    let (pos, ypr, vel) = (v(8), v(20), v(32));
    let wheel = f(51);
    // a peer's bytes: nothing non-finite or absurd reaches the scene
    if !(t.is_finite() && pos.is_finite() && ypr.is_finite() && vel.is_finite() && wheel.is_finite())
        || pos.abs().max_element() > 1e5 || ypr.abs().max_element() > 100.0 || vel.length() > 200.0 {
        return None;
    }
    Some((t, CarState {
        pos,
        ypr,
        vel,
        rpm: u16::from_le_bytes([p[44], p[45]]),
        gear: p[46].min(12),
        throttle: p[47] as f32 / 255.0,
        brake: p[48] as f32 / 255.0,
        steer: i16::from_le_bytes([p[49], p[50]]) as f32 / 32767.0,
        wheel: wheel.clamp(-1000.0, 1000.0),
    }))
}

/// `[K_STATE, id u16, seq u32, n u8, n x state]`, newest first.
pub fn state_packet(id: u16, seq: u32, states: &[(f64, CarState)]) -> Vec<u8> {
    let mut b = Vec::with_capacity(8 + STATE_BYTES * states.len());
    b.push(K_STATE);
    b.extend_from_slice(&id.to_le_bytes());
    b.extend_from_slice(&seq.to_le_bytes());
    b.push(states.len().min(4) as u8);
    for (t, s) in states.iter().take(4) {
        put_state(&mut b, *t, s);
    }
    b
}

/// (sender id, seq, states newest first)
pub fn parse_state(p: &[u8]) -> Option<(u16, u32, Vec<(f64, CarState)>)> {
    if p.len() < 8 || p[0] != K_STATE {
        return None;
    }
    let id = u16::from_le_bytes([p[1], p[2]]);
    let seq = u32::from_le_bytes([p[3], p[4], p[5], p[6]]);
    let n = (p[7] as usize).min(4);
    if p.len() < 8 + n * STATE_BYTES {
        return None;
    }
    let v: Vec<_> = (0..n).filter_map(|i| get_state(&p[8 + i * STATE_BYTES..])).collect();
    (!v.is_empty()).then_some((id, seq, v))
}

/// A contact one player's car had with another's, for the other to apply:
/// the impulse on the hit car (N s, world), where (world), when (server
/// time) and the hitting car's mass (the hit car's view of it).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    pub from: u16,
    pub to: u16,
    pub t: f64,
    pub imp: Vec3,
    pub cp: Vec3,
    pub mass: f32,
}

pub fn hit_packet(h: &Hit) -> Vec<u8> {
    let mut b = Vec::with_capacity(HIT_BYTES);
    b.push(K_HIT);
    b.extend_from_slice(&h.from.to_le_bytes());
    b.extend_from_slice(&h.to.to_le_bytes());
    b.extend_from_slice(&h.t.to_le_bytes());
    for c in h.imp.to_array().into_iter().chain(h.cp.to_array()).chain([h.mass]) {
        b.extend_from_slice(&c.to_le_bytes());
    }
    b
}

/// A peer's hit: None if short or not finite (the receiver checks it
/// against its own car before using it).
pub fn parse_hit(p: &[u8]) -> Option<Hit> {
    if p.len() < HIT_BYTES || p[0] != K_HIT {
        return None;
    }
    let f = |o: usize| f32::from_le_bytes([p[o], p[o + 1], p[o + 2], p[o + 3]]);
    let h = Hit {
        from: u16::from_le_bytes([p[1], p[2]]),
        to: u16::from_le_bytes([p[3], p[4]]),
        t: f64::from_le_bytes(p[5..13].try_into().ok()?),
        imp: Vec3::new(f(13), f(17), f(21)),
        cp: Vec3::new(f(25), f(29), f(33)),
        mass: f(37),
    };
    (h.t.is_finite() && h.imp.is_finite() && h.cp.is_finite() && h.mass.is_finite()).then_some(h)
}

// ---- the client's netcode state (in Shared) --------------------------------

/// evonet's half of the session state: the clock, the playback delay and
/// what the welcome said.
pub(super) struct Net {
    /// server seconds - local seconds (local = Shared.epoch)
    pub off: f64,
    pub synced: bool,
    /// recent (round trip, offset) samples
    samples: std::collections::VecDeque<(f64, f64)>,
    /// how far behind server time remote cars are played (s)
    pub delay: f64,
    /// recent lateness of arriving states: server-now minus their stamp (s)
    late: std::collections::VecDeque<f64>,
    late_at: Option<Instant>,
    pub rate: f64,
    pub pit: usize,
    pub layout: Option<String>,
}

impl Net {
    fn new(rate: f64, pit: usize, layout: Option<String>) -> Net {
        Net { off: 0.0, synced: false, samples: Default::default(), delay: 0.1, late: Default::default(),
              late_at: None, rate, pit, layout }
    }

    #[cfg(test)]
    pub fn test(delay: f64) -> Net {
        Net { synced: true, delay, ..Net::new(30.0, 0, None) }
    }

    /// A pong: sent at local `c0`, back at local `c1`, the server's clock `s`.
    fn pong(&mut self, c0: f64, c1: f64, s: f64) {
        let rtt = c1 - c0;
        if !(0.0..5.0).contains(&rtt) || !s.is_finite() {
            return;
        }
        self.samples.push_back((rtt, s + rtt * 0.5 - c1));
        while self.samples.len() > 16 {
            self.samples.pop_front();
        }
        let best = self.samples.iter().copied().min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
        if !self.synced {
            self.off = best.1;
            self.synced = true;
        } else {
            self.off += (best.1 - self.off).clamp(-0.002, 0.002);
        }
    }

    /// A state stamped `t` arrived at server-now `now`: its lateness feeds the
    /// playback delay (recomputed twice a second).
    fn arrived(&mut self, now: f64, t: f64) {
        self.late.push_back(now - t);
        while self.late.len() > 240 {
            self.late.pop_front();
        }
        if self.late_at.map_or(true, |a| a.elapsed() > Duration::from_millis(500)) && self.late.len() >= 10 {
            self.late_at = Some(Instant::now());
            let mut v: Vec<f64> = self.late.iter().copied().collect();
            v.sort_by(|a, b| a.total_cmp(b));
            let p95 = v[(v.len() * 95 / 100).min(v.len() - 1)];
            let target = (p95 + 0.5 / self.rate.max(1.0) + 0.008).clamp(0.035, 0.35);
            // quick to back off (no starving), slow to tighten
            let k = if target > self.delay { 0.6 } else { 0.15 };
            self.delay += (target - self.delay) * k;
        }
    }
}

// ---- client -----------------------------------------------------------------

/// Join an evonet server: fills `sh` exactly as the game protocol's `run`
/// does (roster, remotes, chat, clock), so the rest of evoview is unchanged.
/// `look`: our car's CarFinalStateData (an EVO car) or skins folder name (an
/// AC1 car), shown to the others.
pub(super) fn run(addr: &str, name: &str, car: &str, look: &[u8], sh: &Arc<Mutex<Shared>>) -> Result<(), String> {
    let sa: SocketAddr = addr.to_socket_addrs().map_err(|e| format!("{addr}: {e}"))?
        .next().ok_or_else(|| format!("{addr}: no address"))?;
    let mut tcp = TcpStream::connect_timeout(&sa, Duration::from_secs(5)).map_err(|e| format!("connect {addr}: {e}"))?;
    tcp.set_nodelay(true).ok();
    tcp.set_write_timeout(Some(Duration::from_secs(5))).ok();
    let password = crate::envc::var("EVOVIEW_MP_PASSWORD").unwrap_or_default();
    write_msg(&mut tcp, &json!({"t": "hello", "proto": PROTO, "name": name, "car": car,
        "look": hex(&look[..look.len().min(MAX_LOOK)]), "password": password}))
        .map_err(|e| format!("hello: {e}"))?;
    tcp.set_read_timeout(Some(Duration::from_secs(10))).ok();
    let w = read_msg(&mut tcp).map_err(|e| format!("no welcome: {e}"))?;
    if w["t"] == "refused" {
        return Err(format!("refused: {}", w["why"].as_str().unwrap_or("no reason")));
    }
    if w["t"] != "welcome" {
        return Err("not an evonet server".into());
    }
    let id = w["id"].as_u64().unwrap_or(0) as u16;
    let token = w["token"].as_u64().unwrap_or(0) as u32;
    let track = w["track"].as_str().unwrap_or("").to_string();
    if !content_ok(&track) {
        return Err(format!("the server's track {track:?} is not a usable name"));
    }
    let layout = w["layout"].as_str().filter(|l| ident_ok(l)).map(String::from);
    let rate = w["rate"].as_f64().unwrap_or(30.0).clamp(5.0, 120.0);
    let pit = w["pit"].as_u64().unwrap_or(0) as usize;
    println!("evonet: joined {:?} as #{id}: track {track}{}, {} Hz, pit {pit}",
             w["name"].as_str().unwrap_or(""), layout.as_deref().map_or(String::new(), |l| format!(" layout {l}")), rate);
    {
        let mut g = sh.lock().unwrap();
        g.slot = id;
        g.track = Some(track);
        g.net = Some(Net::new(rate, pit, layout));
        let tod = w["tod"].as_array();
        let date = w["date"].as_array();
        let num = |a: Option<&Vec<Value>>, i: usize, d: f64| a.and_then(|a| a.get(i)).and_then(|v| v.as_f64()).unwrap_or(d);
        g.clock = Some((num(tod, 0, 780.0), num(tod, 1, 1.0),
                        (num(date, 0, 2024.0) as i32, num(date, 1, 8.0) as u32, num(date, 2, 15.0) as u32)));
        g.world = Some((w["time"].as_f64().unwrap_or(0.0), Instant::now()));
        g.mode_start = 0.0;
        for p in w["players"].as_array().into_iter().flatten() {
            add_player(&mut g, p);
        }
        g.listed = g.roster.keys().copied().collect();
        g.status = format!("driving: evonet #{id}");
        if w["session"].is_object() {
            g.session = Some(w["session"].clone());
            g.session_seq = g.session_seq.wrapping_add(1);
        }
        if let Some(m) = w["motd"].as_str().filter(|m| !m.is_empty()) {
            g.chat.push_back((Instant::now(), String::new(), clean(m, 200), 4));
        }
    }
    // TCP in: its own thread (blocking reads)
    let mut rd = tcp.try_clone().map_err(|e| e.to_string())?;
    rd.set_read_timeout(Some(Duration::from_secs(30))).ok();
    let gone = Arc::new(Mutex::new(None::<String>));
    let gone2 = gone.clone();
    let sh2 = sh.clone();
    std::thread::Builder::new().name("evonet-tcp".into()).spawn(move || {
        let why = loop {
            match read_msg(&mut rd) {
                Ok(m) => {
                    let mut g = sh2.lock().unwrap_or_else(|p| p.into_inner());
                    match m["t"].as_str() {
                        Some("join") => {
                            add_player(&mut g, &m["player"]);
                            if let Some(n) = m["player"]["id"].as_u64() {
                                let n = n as u16;
                                if !g.listed.contains(&n) {
                                    g.listed.push(n);
                                }
                            }
                        }
                        Some("leave") => {
                            if let Some(n) = m["id"].as_u64().map(|n| n as u16) {
                                let who = g.roster.remove(&n).map(|r| r.1).unwrap_or_default();
                                g.listed.retain(|x| *x != n);
                                g.remotes.remove(&n);
                                g.hist.remove(&n);
                                g.states.remove(&n);
                                *g.gen.entry(n).or_default() += 1;
                                g.loaded.remove(&n);
                                g.loading.remove(&n);
                                if !who.is_empty() {
                                    g.chat.push_back((Instant::now(), String::new(), format!("{who} left"), 4));
                                }
                            }
                        }
                        Some("chat") => {
                            let from = clean(m["name"].as_str().unwrap_or(""), 32);
                            let text = clean(m["text"].as_str().unwrap_or(""), 200);
                            let kind = m["kind"].as_u64().unwrap_or(0).min(5) as u32;
                            g.chat.push_back((Instant::now(), from, text, kind));
                            while g.chat.len() > 50 {
                                g.chat.pop_front();
                            }
                        }
                        Some("session") => {
                            g.session = Some(m);
                            g.session_seq = g.session_seq.wrapping_add(1);
                        }
                        Some("bye") => break format!("the server closed: {}", m["why"].as_str().unwrap_or("")),
                        Some("kicked") => break clean(m["why"].as_str().unwrap_or("kicked by the host"), 200),
                        _ => {}
                    }
                }
                Err(e) => break format!("connection lost: {e}"),
            }
        };
        *gone2.lock().unwrap() = Some(why);
    }).map_err(|e| e.to_string())?;

    let udp = UdpSocket::bind((bind_ip(), 0)).map_err(|e| e.to_string())?;
    udp.connect(sa).map_err(|e| e.to_string())?;
    udp.set_nonblocking(true).ok();
    let epoch = *sh.lock().unwrap().epoch.get_or_insert_with(Instant::now);
    let local = || epoch.elapsed().as_secs_f64();
    let started = Instant::now();
    let (mut bound, mut last_bind, mut last_ping, mut last_send, mut last_keep) = (false, None::<Instant>, None::<Instant>, Instant::now(), Instant::now());
    let mut seq: u32 = 0;
    let mut prev: Option<(f64, CarState)> = None;
    let mut buf = [0u8; 2048];
    let send_every = Duration::from_secs_f64(1.0 / rate);
    let mut imp = Impair::from_env();
    loop {
        if let Some(why) = gone.lock().unwrap().take() {
            return Err(why);
        }
        // UDP in
        loop {
            let n = match udp.recv(&mut buf) {
                Ok(n) => n,
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => 0,
                Err(e) if e.kind() == std::io::ErrorKind::ConnectionReset => 0,
                Err(e) => return Err(format!("udp: {e}")),
            };
            let pkt = match imp.as_mut() {
                Some(im) => {
                    if n > 0 {
                        im.add(&buf[..n]);
                    }
                    match im.take() {
                        Some(p) => p,
                        None => break,
                    }
                }
                None if n == 0 => break,
                None => buf[..n].to_vec(),
            };
            let (p, n) = (&pkt[..], pkt.len());
            match p.first() {
                Some(&K_BIND_OK) => bound = true,
                Some(&K_PONG) if n >= 17 => {
                    let c0 = f64::from_le_bytes(p[1..9].try_into().unwrap());
                    let s = f64::from_le_bytes(p[9..17].try_into().unwrap());
                    let mut g = sh.lock().unwrap();
                    if let Some(net) = g.net.as_mut() {
                        net.pong(c0, local(), s);
                    }
                }
                Some(&K_STATE) => {
                    let Some((from, _, states)) = parse_state(p) else { continue };
                    if from == id {
                        continue;
                    }
                    let now_l = local();
                    let mut g = sh.lock().unwrap();
                    if !g.roster.contains_key(&from) {
                        continue;
                    }
                    let now_s = now_l + g.net.as_ref().map_or(0.0, |n| n.off);
                    if let Some(net) = g.net.as_mut() {
                        net.arrived(now_s, states[0].0);
                    }
                    let h = g.hist.entry(from).or_insert_with(|| Hist { buf: Default::default(), off: 0.0, play: None });
                    for (t, st) in states.iter().rev() {
                        h.push(now_s, *t, *st);
                    }
                    g.remotes.insert(from, Remote { state: states[0].1, at: Instant::now() });
                }
                Some(&K_HIT) => {
                    let Some(h) = parse_hit(p) else { continue };
                    let mut g = sh.lock().unwrap();
                    if h.to == id && h.from != id && g.roster.contains_key(&h.from) && g.hits_in.len() < 64 {
                        g.hits_in.push(h);
                    }
                }
                _ => {}
            }
        }
        // bind our UDP address to our id (until acknowledged)
        if !bound && last_bind.map_or(true, |t| t.elapsed() > Duration::from_millis(250)) {
            last_bind = Some(Instant::now());
            let mut b = vec![K_BIND];
            b.extend_from_slice(&id.to_le_bytes());
            b.extend_from_slice(&token.to_le_bytes());
            udp.send(&b).ok();
        }
        // clock pings: 4 a second for the first 3 s, then one a second
        let ping_gap = if started.elapsed() < Duration::from_secs(3) { 250 } else { 1000 };
        if bound && last_ping.map_or(true, |t| t.elapsed() > Duration::from_millis(ping_gap)) {
            last_ping = Some(Instant::now());
            let mut b = vec![K_PING];
            b.extend_from_slice(&local().to_le_bytes());
            udp.send(&b).ok();
        }
        // our car, at the server's rate, stamped in server time
        if last_send.elapsed() >= send_every {
            last_send += send_every;
            if last_send.elapsed() > send_every * 4 {
                last_send = Instant::now();
            }
            let (me, me_t, off, synced) = {
                let g = sh.lock().unwrap();
                (g.me, g.me_t, g.net.as_ref().map_or(0.0, |n| n.off), g.net.as_ref().map_or(false, |n| n.synced))
            };
            // a state not newer than the last one sent is not sent again
            let fresh = prev.map_or(true, |p| me_t + off > p.0 + 1e-4);
            if let (Some(me), true, true, true) = (me, synced, bound, fresh) {
                let now = (me_t + off, me);
                seq = seq.wrapping_add(1);
                let mut v = vec![now];
                v.extend(prev);
                udp.send(&state_packet(id, seq, &v)).ok();
                prev = Some(now);
            }
        }
        // contacts we had, to the cars we hit
        let hits: Vec<Hit> = std::mem::take(&mut sh.lock().unwrap().hits_out);
        if bound {
            for mut h in hits {
                h.from = id;
                udp.send(&hit_packet(&h)).ok();
            }
        }
        // chat out, laps out, keepalive
        let said: Vec<String> = std::mem::take(&mut sh.lock().unwrap().say);
        for t in said {
            write_msg(&mut tcp, &json!({"t": "chat", "text": t})).map_err(|e| format!("chat: {e}"))?;
        }
        for (ms, valid, pit) in crate::laps::take_reports() {
            write_msg(&mut tcp, &json!({"t": "lap", "ms": ms, "valid": valid, "pit": pit})).map_err(|e| format!("lap: {e}"))?;
        }
        if last_keep.elapsed() > Duration::from_secs(5) {
            last_keep = Instant::now();
            write_msg(&mut tcp, &json!({"t": "ping"})).map_err(|e| format!("connection lost: {e}"))?;
        }
        std::thread::sleep(Duration::from_millis(2));
    }
}

/// EVOVIEW_NET_IMPAIR=`loss=0.1,jitter=60,lag=40`: received UDP is dropped
/// (fraction), delayed by `lag` ms plus up to `jitter` ms (so reordered) -
/// a bad route on loopback, to try the netcode against.
struct Impair {
    loss: f64,
    jitter: f64,
    lag: f64,
    rng: u64,
    q: Vec<(Instant, Vec<u8>)>,
}

impl Impair {
    fn from_env() -> Option<Impair> {
        Self::parse(&crate::envc::var("EVOVIEW_NET_IMPAIR").ok()?)
    }

    fn parse(v: &str) -> Option<Impair> {
        let mut im = Impair { loss: 0.0, jitter: 0.0, lag: 0.0, rng: 0x9e3779b97f4a7c15, q: Vec::new() };
        for kv in v.split(',') {
            let (k, x) = kv.split_once('=')?;
            let x: f64 = x.trim().parse().ok()?;
            match k.trim() {
                "loss" => im.loss = x.clamp(0.0, 0.9),
                "jitter" => im.jitter = x.max(0.0),
                "lag" => im.lag = x.max(0.0),
                _ => {}
            }
        }
        Some(im)
    }

    fn rand(&mut self) -> f64 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 7;
        self.rng ^= self.rng << 17;
        (self.rng >> 11) as f64 / (1u64 << 53) as f64
    }

    fn add(&mut self, p: &[u8]) {
        if self.rand() < self.loss {
            return;
        }
        let ms = self.lag + self.rand() * self.jitter;
        self.q.push((Instant::now() + Duration::from_secs_f64(ms / 1000.0), p.to_vec()));
    }

    fn take(&mut self) -> Option<Vec<u8>> {
        let now = Instant::now();
        let i = self.q.iter().position(|q| q.0 <= now)?;
        Some(self.q.swap_remove(i).1)
    }
}

/// A roster entry from a welcome or a join: {id, name, car, look (hex)}.
fn add_player(g: &mut Shared, p: &Value) {
    let (Some(n), Some(car)) = (p["id"].as_u64(), p["car"].as_str()) else { return };
    if !content_ok(car) || n == 0 || n > u16::MAX as u64 {
        return;
    }
    let name = clean(p["name"].as_str().unwrap_or(""), 32);
    let look = p["look"].as_str().and_then(unhex).unwrap_or_default();
    g.set_car(n as u16, car.to_string(), name, look);
}

// ---- server -----------------------------------------------------------------

struct Player {
    name: String,
    car: String,
    look: String,
    tcp: TcpStream,
    udp: Option<SocketAddr>,
    token: u32,
    pit: usize,
    joined: Instant,
    /// laps reported, the last one and the best valid one (ms)
    laps: u32,
    last_ms: Option<u64>,
    best_ms: Option<u64>,
}

/// A player's best lap kept after he leaves (the board survives a rejoin).
#[derive(Clone)]
struct Best {
    name: String,
    car: String,
    ms: u64,
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Kind {
    Practice,
    Qualify,
    Race,
    Results,
}

impl Kind {
    fn name(self) -> &'static str {
        match self {
            Kind::Practice => "practice",
            Kind::Qualify => "qualify",
            Kind::Race => "race",
            Kind::Results => "results",
        }
    }
}

/// A car on the race's grid.
#[derive(Clone, Debug)]
struct Racer {
    id: u16,
    /// the player's token: the id may be a newcomer's once he has gone
    token: u32,
    name: String,
    car: String,
    laps: u32,
    /// server time of his last lap (the race's start before the first)
    at: f64,
    best: Option<u64>,
    finished: bool,
    gone: bool,
}

/// The session the server is in (sessions on: `--race-laps`).
struct Sess {
    kind: Kind,
    start: f64,
    /// practice / qualifying / results: when it ends
    end: Option<f64>,
    /// a race's lights out
    go: Option<f64>,
    /// a race: the grid, in grid order
    racers: Vec<Racer>,
    /// when the winner crossed the line
    won: Option<f64>,
    /// qualifying: best valid lap per player id (+ token)
    qual: HashMap<u16, (u32, u64)>,
    results: Vec<Value>,
}

impl Sess {
    fn new(kind: Kind, now: f64, sc: &Sched) -> Sess {
        let end = match kind {
            Kind::Practice => Some(now + sc.practice_min * 60.0),
            Kind::Qualify => Some(now + sc.qualify_min * 60.0),
            Kind::Results => Some(now + sc.results_secs),
            Kind::Race => None,
        };
        Sess { kind, start: now, end, go: None, racers: Vec::new(), won: None, qual: HashMap::new(), results: Vec::new() }
    }
}

/// The race order: laps done (more first), then who did his last one
/// first; cars that left at the back.
fn order_of(racers: &[Racer]) -> Vec<Racer> {
    let mut v = racers.to_vec();
    v.sort_by(|a, b| a.gone.cmp(&b.gone).then(b.laps.cmp(&a.laps)).then(a.at.total_cmp(&b.at)));
    v
}

/// Session lengths (HostCfg). Off unless race_laps > 0.
#[derive(Clone, Debug)]
pub struct Sched {
    pub practice_min: f64,
    pub qualify_min: f64,
    pub race_laps: u32,
    /// results on screen before the next round
    pub results_secs: f64,
    /// a race's lights: the first red this long after the grid is called
    pub grid_secs: f64,
}

impl Default for Sched {
    fn default() -> Sched {
        Sched { practice_min: 0.0, qualify_min: 0.0, race_laps: 0, results_secs: 45.0, grid_secs: 8.0 }
    }
}

impl Sched {
    fn on(&self) -> bool {
        self.race_laps > 0
    }

    fn first(&self) -> Kind {
        if self.practice_min > 0.0 { Kind::Practice } else if self.qualify_min > 0.0 { Kind::Qualify } else { Kind::Race }
    }

    fn after(&self, k: Kind) -> Kind {
        match k {
            Kind::Practice if self.qualify_min > 0.0 => Kind::Qualify,
            Kind::Practice | Kind::Qualify => Kind::Race,
            Kind::Race => Kind::Results,
            Kind::Results => self.first(),
        }
    }
}

struct Srv {
    players: HashMap<u16, Player>,
    t0: Instant,
    /// best valid lap per driver name, this server's run
    board: Vec<Best>,
    sess: Option<Sess>,
}

impl Srv {
    fn now(&self) -> f64 {
        self.t0.elapsed().as_secs_f64()
    }

    /// The `info` answer: what a browser lists and the host's panel shows.
    fn info(&self, cfg: &HostCfg) -> Value {
        let mut players: Vec<Value> = self.players.iter().map(|(id, p)| json!({"id": id, "name": p.name, "car": p.car,
            "laps": p.laps, "last_ms": p.last_ms, "best_ms": p.best_ms, "secs": p.joined.elapsed().as_secs()})).collect();
        players.sort_by_key(|p| p["id"].as_u64());
        let mut board = self.board.clone();
        board.sort_by_key(|b| b.ms);
        json!({"t": "info", "proto": PROTO, "name": cfg.name, "track": cfg.track, "layout": cfg.layout,
            "max": cfg.max, "password": !cfg.password.is_empty(), "cars": cfg.cars, "motd": cfg.motd,
            "tod": [cfg.tod.0, cfg.tod.1], "rate": cfg.rate, "uptime": self.t0.elapsed().as_secs(), "players": players,
            "board": board.iter().take(50).map(|b| json!({"name": b.name, "car": b.car, "ms": b.ms})).collect::<Vec<_>>(),
            "sessions": cfg.sched.on().then(|| json!({"practice_min": cfg.sched.practice_min, "qualify_min": cfg.sched.qualify_min,
                "race_laps": cfg.sched.race_laps})),
            "session": self.session_msg(cfg)})
    }

    /// The `session` message: null with sessions off. Times are server time
    /// (`now` too, for a browser without a synced clock).
    fn session_msg(&self, cfg: &HostCfg) -> Value {
        let Some(s) = self.sess.as_ref() else { return Value::Null };
        let order: Vec<Value> = self.order().iter().map(|r| json!({"id": r.id, "name": r.name, "car": r.car, "laps": r.laps,
            "at": r.at, "best_ms": r.best, "done": r.finished, "gone": r.gone})).collect();
        json!({"t": "session", "kind": s.kind.name(), "start": s.start, "end": s.end, "go": s.go, "red": s.go.map(|_| s.start + cfg.sched.grid_secs), "now": self.now(),
            "laps": cfg.sched.race_laps, "grid": s.racers.iter().map(|r| r.id).collect::<Vec<_>>(),
            "order": order, "results": s.results, "won": s.won})
    }

    fn order(&self) -> Vec<Racer> {
        self.sess.as_ref().map_or(Vec::new(), |s| order_of(&s.racers))
    }

    /// Into session `kind`, now: told to everyone.
    fn begin(&mut self, kind: Kind, cfg: &HostCfg) {
        let now = self.now();
        let sc = &cfg.sched;
        let mut s = Sess::new(kind, now, sc);
        let old = self.sess.take();
        let say;
        match kind {
            Kind::Practice => {
                say = format!("Practice: {}", mins(sc.practice_min));
            }
            Kind::Qualify => {
                say = format!("Qualifying: {} - your best lap sets your grid slot", mins(sc.qualify_min));
            }
            Kind::Race => {
                // the grid: qualifying's best laps, then the board's, then
                // who joined first
                let qual = old.as_ref().map(|o| &o.qual);
                let mut ids: Vec<(u16, &Player)> = self.players.iter().map(|(i, p)| (*i, p)).collect();
                let key = |id: u16, p: &Player| -> (u64, u64, u64) {
                    let q = qual.and_then(|q| q.get(&id)).filter(|q| q.0 == p.token).map_or(u64::MAX, |q| q.1);
                    let b = self.board.iter().find(|b| b.name == p.name).map_or(u64::MAX, |b| b.ms);
                    (q, b, u64::MAX - p.joined.elapsed().as_millis() as u64)
                };
                ids.sort_by_key(|(i, p)| key(*i, p));
                s.racers = ids.iter().map(|(i, p)| Racer { id: *i, token: p.token, name: p.name.clone(), car: p.car.clone(), laps: 0,
                    at: 0.0, best: None, finished: false, gone: false }).collect();
                // the first red after grid_secs, one a second, out 0.4..2.4 s after the fifth
                let r = (self.t0.elapsed().subsec_nanos() % 1000) as f64 / 1000.0;
                let go = now + sc.grid_secs + 4.0 + 0.4 + 2.0 * r;
                s.go = Some(go);
                for r in s.racers.iter_mut() {
                    r.at = go;
                }
                say = format!("Race: {} lap{} - to the grid", sc.race_laps, if sc.race_laps == 1 { "" } else { "s" });
            }
            Kind::Results => {
                if let Some(o) = old.as_ref() {
                    let go = o.go.unwrap_or(now);
                    s.racers = o.racers.clone();
                    s.won = o.won;
                    s.go = o.go;
                    s.results = order_of(&s.racers).iter().enumerate().map(|(k, r)| json!({"pos": k + 1, "id": r.id, "name": r.name, "car": r.car,
                        "laps": r.laps, "ms": r.finished.then(|| ((r.at - go) * 1000.0).round() as u64), "best_ms": r.best,
                        "status": if r.finished { "finished" } else if r.gone { "left" } else { "not finished" }})).collect();
                }
                let top: Vec<String> = s.results.iter().take(3).map(|r| format!("{}. {}", r["pos"], r["name"].as_str().unwrap_or(""))).collect();
                say = if top.is_empty() { "Results".into() } else { format!("Results: {}", top.join("  ")) };
            }
        }
        println!("evonet: session {} ({} player(s))", kind.name(), self.players.len());
        self.sess = Some(s);
        let m = self.session_msg(cfg);
        self.broadcast(&m, None);
        self.broadcast(&json!({"t": "chat", "name": "", "text": say, "kind": 4}), None);
    }

    /// The session clock: ends, the race's finish, an empty server.
    fn tick(&mut self, cfg: &HostCfg) {
        if !cfg.sched.on() {
            return;
        }
        let now = self.now();
        let first = cfg.sched.first();
        // nobody here: wait at the start of the first session (a race-only
        // server: none until someone joins)
        if self.players.is_empty() {
            self.sess = (first != Kind::Race).then(|| Sess::new(first, now, &cfg.sched));
            return;
        }
        let Some(s) = self.sess.as_mut() else {
            self.begin(first, cfg);
            return;
        };
        match s.kind {
            Kind::Practice | Kind::Qualify | Kind::Results => {
                if s.end.map_or(false, |e| now >= e) {
                    let next = cfg.sched.after(s.kind);
                    self.begin(next, cfg);
                }
            }
            Kind::Race => {
                let mut changed = false;
                for r in s.racers.iter_mut() {
                    let here = self.players.get(&r.id).map_or(false, |p| p.token == r.token);
                    if !here && !r.gone && !r.finished {
                        r.gone = true;
                        changed = true;
                    }
                }
                let go = s.go.unwrap_or(s.start);
                let all_in = s.racers.iter().all(|r| r.finished || r.gone);
                // after the winner: 1.5 of his average lap, at least a minute
                let grace = s.won.map(|w| ((w - go) / cfg.sched.race_laps.max(1) as f64 * 1.5).max(60.0));
                let late = s.won.zip(grace).map_or(false, |(w, g)| now > w + g);
                let stuck = now > go + cfg.sched.race_laps as f64 * 900.0 + 60.0;
                if changed {
                    let m = self.session_msg(cfg);
                    self.broadcast(&m, None);
                }
                if all_in || late || stuck {
                    self.begin(Kind::Results, cfg);
                }
            }
        }
    }

    /// A lap in the session: qualifying's best, the race's count.
    fn session_lap(&mut self, id: u16, token: u32, ms: u64, valid: bool, pit: bool, cfg: &HostCfg) {
        let now = self.now();
        let Some(s) = self.sess.as_mut() else { return };
        match s.kind {
            Kind::Qualify if valid && !pit => {
                let e = s.qual.entry(id).or_insert((token, u64::MAX));
                if e.0 != token {
                    *e = (token, u64::MAX);
                }
                e.1 = e.1.min(ms);
            }
            Kind::Race if s.go.map_or(false, |g| now > g) => {
                let laps = cfg.sched.race_laps;
                let won = s.won;
                let most = s.racers.iter().map(|o| o.laps).max().unwrap_or(0);
                let Some(r) = s.racers.iter_mut().find(|r| r.id == id && r.token == token && !r.finished && !r.gone) else { return };
                r.laps += 1;
                r.at = now;
                if valid && !pit {
                    r.best = Some(r.best.map_or(ms, |b| b.min(ms)));
                }
                let mut say = None;
                if r.laps >= laps || won.is_some() {
                    r.finished = true;
                    if won.is_none() {
                        s.won = Some(now);
                        say = Some(format!("{} wins!", r.name));
                    }
                } else if r.laps + 1 == laps && won.is_none() && most < r.laps {
                    say = Some("Last lap".to_string());
                }
                let m = self.session_msg(cfg);
                self.broadcast(&m, None);
                if let Some(t) = say {
                    self.broadcast(&json!({"t": "chat", "name": "", "text": t, "kind": 4}), None);
                }
            }
            _ => {}
        }
    }

    /// The UDP discovery answer: no player list, cut to fit the question.
    fn short_info(&self, cfg: &HostCfg) -> Vec<u8> {
        let mut name: String = cfg.name.chars().take(48).collect();
        loop {
            let v = json!({"name": name, "track": cfg.track, "layout": cfg.layout, "port": cfg.port,
                "players": self.players.len(), "max": cfg.max, "password": !cfg.password.is_empty(), "proto": PROTO});
            let mut b = vec![K_INFO_R];
            b.extend_from_slice(v.to_string().as_bytes());
            if b.len() <= INFO_Q_BYTES || name.is_empty() {
                b.truncate(INFO_Q_BYTES);
                return b;
            }
            name.pop();
        }
    }

    /// Send to every player but `except`; a write that fails is left to that
    /// player's own thread to notice.
    fn broadcast(&mut self, v: &Value, except: Option<u16>) {
        for (id, p) in self.players.iter_mut() {
            if Some(*id) != except {
                let _ = write_msg(&mut p.tcp, v);
            }
        }
    }
}

#[derive(Clone)]
pub struct HostCfg {
    pub port: u16,
    pub track: String,
    pub layout: Option<String>,
    pub name: String,
    pub password: String,
    pub max: usize,
    pub rate: f64,
    /// start of day (minutes), time multiplier
    pub tod: (f64, f64),
    /// allowed cars (empty: any)
    pub cars: Vec<String>,
    pub motd: String,
    /// EVOVIEW_EVONET_ADMIN: the key `admin` messages need (empty: none)
    pub admin_key: String,
    /// practice / qualifying / race (off unless race laps are set)
    pub sched: Sched,
}

/// `evoview --host [--port N] --track T [--layout L] [--server-name S]
/// [--password P] [--max N] [--rate HZ] [--tod HH:MM] [--time-mult X]
/// [--cars a,b,...] [--motd TEXT] [--race-laps N [--practice MIN]
/// [--qualify MIN] [--results SECS]]`: run an evonet server (no window, no
/// game install needed) until killed.
pub fn host(args: &[String]) {
    let flag = |k: &str| args.iter().position(|a| a == k).and_then(|i| args.get(i + 1)).cloned();
    let tod = flag("--tod").and_then(|t| {
        let (h, m) = t.split_once(':')?;
        Some(h.parse::<f64>().ok()? * 60.0 + m.parse::<f64>().ok()?)
    }).unwrap_or(13.0 * 60.0);
    let cfg = HostCfg {
        port: flag("--port").and_then(|v| v.parse().ok()).unwrap_or(DEFAULT_PORT),
        track: flag("--track").unwrap_or_default(),
        layout: flag("--layout").filter(|l| !l.is_empty()),
        name: flag("--server-name").unwrap_or_else(|| "evoview server".into()),
        password: flag("--password").unwrap_or_default(),
        max: flag("--max").and_then(|v| v.parse().ok()).unwrap_or(24).clamp(1, 200),
        rate: flag("--rate").and_then(|v| v.parse().ok()).unwrap_or(30.0f64).clamp(5.0, 120.0),
        tod: (tod.clamp(0.0, 1439.0), flag("--time-mult").and_then(|v| v.parse().ok()).unwrap_or(1.0f64).clamp(0.0, 100.0)),
        cars: flag("--cars").map(|c| c.split(',').map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect()).unwrap_or_default(),
        motd: flag("--motd").unwrap_or_default(),
        admin_key: crate::envc::var("EVOVIEW_EVONET_ADMIN").unwrap_or_default(),
        sched: Sched {
            practice_min: flag("--practice").and_then(|v| v.parse().ok()).unwrap_or(0.0f64).clamp(0.0, 600.0),
            qualify_min: flag("--qualify").and_then(|v| v.parse().ok()).unwrap_or(0.0f64).clamp(0.0, 600.0),
            race_laps: flag("--race-laps").and_then(|v| v.parse().ok()).unwrap_or(0u32).min(500),
            results_secs: flag("--results").and_then(|v| v.parse().ok()).unwrap_or(45.0f64).clamp(5.0, 600.0),
            ..Sched::default()
        },
    };
    if let Err(e) = serve(cfg) {
        eprintln!("evonet server: {e}");
        crate::outpipe::exit(1);
    }
}

/// Listen address. Tests stay on loopback: a socket on every interface
/// makes Windows Firewall prompt for each new test exe path.
/// EVOVIEW_NET_LOCAL=1: this PC only, for a whole session (host, players and
/// bots).
pub(crate) fn bind_ip() -> &'static str {
    if cfg!(test) || crate::envc::var("EVOVIEW_NET_LOCAL").is_ok_and(|v| v != "0") { "127.0.0.1" } else { "0.0.0.0" }
}

pub fn serve(cfg: HostCfg) -> Result<(), String> {
    if !content_ok(&cfg.track) {
        return Err(format!("--track {:?}: give an EVO track id or ac1:<folder>[/<layout>]", cfg.track));
    }
    if let Some(l) = cfg.layout.as_deref().filter(|l| !ident_ok(l)) {
        return Err(format!("--layout {l:?} is not a layout id"));
    }
    let tcp = TcpListener::bind((bind_ip(), cfg.port)).map_err(|e| format!("TCP port {}: {e}", cfg.port))?;
    let udp = UdpSocket::bind((bind_ip(), cfg.port)).map_err(|e| format!("UDP port {}: {e}", cfg.port))?;
    println!("evonet server {:?}: port {} (TCP+UDP), track {}{}, up to {} players, {} Hz",
             cfg.name, cfg.port, cfg.track, cfg.layout.as_deref().map_or(String::new(), |l| format!(" layout {l}")), cfg.max, cfg.rate);
    let first = (cfg.sched.on() && cfg.sched.first() != Kind::Race).then(|| Sess::new(cfg.sched.first(), 0.0, &cfg.sched));
    let srv = Arc::new(Mutex::new(Srv { players: HashMap::new(), t0: Instant::now(), board: Vec::new(), sess: first }));
    if cfg.sched.on() {
        println!("evonet: sessions: practice {} min, qualifying {} min, race {} laps", cfg.sched.practice_min, cfg.sched.qualify_min, cfg.sched.race_laps);
        let (srv, cfg) = (srv.clone(), cfg.clone());
        std::thread::Builder::new().name("evonet-session".into()).spawn(move || loop {
            std::thread::sleep(Duration::from_millis(200));
            srv.lock().unwrap().tick(&cfg);
        }).map_err(|e| e.to_string())?;
    }
    {
        let srv = srv.clone();
        let udp = udp.try_clone().map_err(|e| e.to_string())?;
        let cfg = cfg.clone();
        std::thread::Builder::new().name("evonet-udp".into()).spawn(move || udp_loop(&udp, &srv, &cfg)).map_err(|e| e.to_string())?;
    }
    for s in tcp.incoming() {
        let Ok(s) = s else { continue };
        let (srv, cfg) = (srv.clone(), cfg.clone());
        std::thread::Builder::new().name("evonet-client".into()).spawn(move || {
            let peer = s.peer_addr().map(|a| a.to_string()).unwrap_or_default();
            if let Err(e) = client(s, &srv, &cfg) {
                println!("evonet: {peer}: {e}");
            }
        }).ok();
    }
    Ok(())
}

fn udp_loop(udp: &UdpSocket, srv: &Mutex<Srv>, cfg: &HostCfg) {
    let mut buf = [0u8; 2048];
    loop {
        let (n, from) = match udp.recv_from(&mut buf) {
            Ok(x) => x,
            // Windows reports an earlier send's ICMP "port unreachable" here
            Err(_) => continue,
        };
        let p = &buf[..n];
        match p.first() {
            // LAN discovery: answered no larger than asked
            Some(&K_INFO_Q) if n >= INFO_Q_BYTES && &p[1..8] == b"EVONET?" => {
                let b = srv.lock().unwrap().short_info(cfg);
                let _ = udp.send_to(&b, from);
            }
            Some(&K_BIND) if n >= 7 => {
                let id = u16::from_le_bytes([p[1], p[2]]);
                let token = u32::from_le_bytes([p[3], p[4], p[5], p[6]]);
                let mut g = srv.lock().unwrap();
                if let Some(pl) = g.players.get_mut(&id).filter(|pl| pl.token == token) {
                    pl.udp = Some(from);
                    let _ = udp.send_to(&[K_BIND_OK], from);
                }
            }
            Some(&K_PING) if n >= 9 => {
                // answered for bound players only (no reflection off us)
                let g = srv.lock().unwrap();
                if g.players.values().any(|pl| pl.udp == Some(from)) {
                    let mut b = vec![K_PONG];
                    b.extend_from_slice(&p[1..9]);
                    b.extend_from_slice(&g.now().to_le_bytes());
                    let _ = udp.send_to(&b, from);
                }
            }
            // a contact: to the hit car's owner only, from the hitter's own
            // bound address
            Some(&K_HIT) if n >= HIT_BYTES => {
                let Some(h) = parse_hit(p) else { continue };
                let g = srv.lock().unwrap();
                if h.from == h.to || g.players.get(&h.from).and_then(|pl| pl.udp) != Some(from) {
                    continue;
                }
                if let Some(a) = g.players.get(&h.to).and_then(|pl| pl.udp) {
                    let _ = udp.send_to(&p[..HIT_BYTES], a);
                }
            }
            Some(&K_STATE) if n >= 8 + STATE_BYTES => {
                let id = u16::from_le_bytes([p[1], p[2]]);
                let g = srv.lock().unwrap();
                // only from the address its owner bound
                if g.players.get(&id).and_then(|pl| pl.udp) != Some(from) {
                    continue;
                }
                for (other, pl) in g.players.iter() {
                    if *other != id {
                        if let Some(a) = pl.udp {
                            let _ = udp.send_to(p, a);
                        }
                    }
                }
            }
            _ => {}
        }
    }
}

fn client(mut s: TcpStream, srv: &Mutex<Srv>, cfg: &HostCfg) -> Result<(), String> {
    s.set_nodelay(true).ok();
    s.set_read_timeout(Some(Duration::from_secs(10))).ok();
    s.set_write_timeout(Some(Duration::from_secs(3))).ok();
    let hello = read_msg(&mut s).map_err(|e| format!("no hello: {e}"))?;
    let refuse = |s: &mut TcpStream, why: &str| -> Result<(), String> {
        let _ = write_msg(s, &json!({"t": "refused", "why": why}));
        Err(format!("refused: {why}"))
    };
    // a browser's question, outside any session
    if hello["t"] == "info" {
        let v = srv.lock().unwrap().info(cfg);
        let _ = write_msg(&mut s, &v);
        return Ok(());
    }
    if hello["t"] == "admin" {
        let local = s.peer_addr().map_or(false, |a| a.ip().is_loopback());
        if cfg.admin_key.is_empty() || !local || hello["key"].as_str() != Some(cfg.admin_key.as_str()) {
            return refuse(&mut s, "not allowed");
        }
        let r = admin(&hello, srv, cfg);
        let _ = write_msg(&mut s, &r);
        return Ok(());
    }
    if hello["t"] != "hello" {
        return refuse(&mut s, "expected a hello");
    }
    if hello["proto"].as_u64() != Some(PROTO) {
        return refuse(&mut s, "a different evonet version - update evoview");
    }
    let name = clean(hello["name"].as_str().unwrap_or("").trim(), 32);
    let car = hello["car"].as_str().unwrap_or("").to_string();
    let look = hello["look"].as_str().unwrap_or("").to_string();
    if name.is_empty() {
        return refuse(&mut s, "no driver name");
    }
    if !content_ok(&car) {
        return refuse(&mut s, "that car name is not valid");
    }
    if !cfg.cars.is_empty() && !cfg.cars.iter().any(|c| c.eq_ignore_ascii_case(&car)) {
        return refuse(&mut s, &format!("this server does not allow {car}; it allows {}", cfg.cars.join(", ")));
    }
    if look.len() > MAX_LOOK * 2 || unhex(&look).is_none() {
        return refuse(&mut s, "car look too large or malformed");
    }
    if !cfg.password.is_empty() && hello["password"].as_str() != Some(cfg.password.as_str()) {
        return refuse(&mut s, "wrong password");
    }
    let (id, token) = {
        let mut g = srv.lock().unwrap();
        if g.players.len() >= cfg.max {
            drop(g);
            return refuse(&mut s, "the server is full");
        }
        let id = (1..=u16::MAX).find(|i| !g.players.contains_key(i)).ok_or("no id free")?;
        let pit = (0..).find(|k| !g.players.values().any(|p| p.pit == *k)).unwrap_or(0);
        let token = {
            let mut h: u64 = 0xcbf29ce484222325;
            for b in format!("{:?}{id}{name}", Instant::now()).bytes().chain(g.now().to_le_bytes()) {
                h = (h ^ b as u64).wrapping_mul(0x100000001b3);
            }
            (h ^ (h >> 32)) as u32
        };
        let others: Vec<Value> = g.players.iter().map(|(i, p)| json!({"id": i, "name": p.name, "car": p.car, "look": p.look})).collect();
        let welcome = json!({"t": "welcome", "id": id, "token": token, "name": cfg.name, "track": cfg.track,
            "layout": cfg.layout, "rate": cfg.rate, "pit": pit, "tod": [cfg.tod.0, cfg.tod.1], "date": [2024, 8, 15],
            "time": g.now(), "players": others, "motd": cfg.motd, "session": g.session_msg(cfg)});
        // the welcome first, under the lock: nothing (another join) can reach
        // this client before it
        write_msg(&mut s, &welcome).map_err(|e| format!("welcome: {e}"))?;
        let me = json!({"id": id, "name": name, "car": car, "look": look});
        g.broadcast(&json!({"t": "join", "player": me}), None);
        g.broadcast(&json!({"t": "chat", "name": "", "text": format!("{name} joined in {car}"), "kind": 4}), None);
        let w = s.try_clone().map_err(|e| e.to_string())?;
        g.players.insert(id, Player { name: name.clone(), car: car.clone(), look, tcp: w, udp: None, token, pit,
                                      joined: Instant::now(), laps: 0, last_ms: None, best_ms: None });
        println!("evonet: #{id} {name:?} joined in {car} (pit {pit}); {} player(s)", g.players.len());
        (id, token)
    };
    let r = (|| -> Result<(), String> {
        // the client pings every 5 s
        s.set_read_timeout(Some(Duration::from_secs(20))).ok();
        loop {
            let m = read_msg(&mut s).map_err(|e| match e.kind() {
                std::io::ErrorKind::UnexpectedEof | std::io::ErrorKind::ConnectionReset
                | std::io::ErrorKind::ConnectionAborted => "disconnected".to_string(),
                std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock => "timed out".to_string(),
                _ => format!("dropped ({e})"),
            })?;
            match m["t"].as_str() {
                Some("chat") => {
                    let text = clean(m["text"].as_str().unwrap_or("").trim(), 200);
                    if !text.is_empty() {
                        srv.lock().unwrap().broadcast(&json!({"t": "chat", "name": name, "text": text, "kind": 0}), None);
                    }
                }
                // answered on the player's shared stream, under the lock, so
                // it never interleaves with a broadcast; a quiet session's
                // client would otherwise time out its reads (30 s)
                Some("ping") => {
                    let mut g = srv.lock().unwrap();
                    if let Some(p) = g.players.get_mut(&id) {
                        let _ = write_msg(&mut p.tcp, &json!({"t": "pong"}));
                    }
                }
                // a lap the player's own timer finished (laps.rs)
                Some("lap") => {
                    let Some(ms) = m["ms"].as_u64().filter(|ms| LAP_MS.contains(ms)) else { continue };
                    let pit = m["pit"].as_bool().unwrap_or(false);
                    let valid = m["valid"].as_bool().unwrap_or(false) && !pit;
                    let mut g = srv.lock().unwrap();
                    if g.players.get(&id).map_or(true, |p| p.token != token) {
                        continue;
                    }
                    g.session_lap(id, token, ms, valid, pit, cfg);
                    let Some(p) = g.players.get_mut(&id) else { continue };
                    p.laps += 1;
                    p.last_ms = Some(ms);
                    let pb = valid && p.best_ms.map_or(true, |b| ms < b);
                    if pb {
                        p.best_ms = Some(ms);
                    }
                    let car = p.car.clone();
                    println!("evonet: #{id} {name:?} lap {} {}{}", p.laps, fmt_ms(ms), if valid { "" } else { " (invalid)" });
                    if pb {
                        let fastest = g.board.iter().all(|b| ms < b.ms || b.name == name);
                        match g.board.iter_mut().find(|b| b.name == name) {
                            Some(b) if ms < b.ms => { b.ms = ms; b.car = car; }
                            Some(_) => {}
                            None => g.board.push(Best { name: name.clone(), car, ms }),
                        }
                        let text = if fastest { format!("{name} set the fastest lap: {}", fmt_ms(ms)) }
                                   else { format!("{name}: personal best {}", fmt_ms(ms)) };
                        g.broadcast(&json!({"t": "chat", "name": "", "text": text, "kind": 4}), None);
                    }
                }
                Some("bye") => return Ok(()),
                _ => {}
            }
        }
    })();
    let mut g = srv.lock().unwrap();
    // ⚠ only our own entry: a kick removed us already, and the id may be a
    // newcomer's by now
    if g.players.get(&id).map_or(true, |p| p.token != token) {
        return Ok(());
    }
    g.players.remove(&id);
    g.broadcast(&json!({"t": "leave", "id": id}), None);
    println!("evonet: #{id} {name:?} left ({}); {} player(s)", r.as_ref().err().map_or("quit", |e| e.as_str()), g.players.len());
    Ok(())
}

/// "10 minutes"
fn mins(m: f64) -> String {
    if m == m.round() { format!("{} minute{}", m, if m == 1.0 { "" } else { "s" }) } else { format!("{m:.1} minutes") }
}

/// 1:45.320
fn fmt_ms(ms: u64) -> String {
    format!("{}:{:02}.{:03}", ms / 60_000, ms / 1000 % 60, ms % 1000)
}

/// An `admin` message from the host's own PC (ACECM): `kick` {id, text}
/// drops a player (told why first), `say` {text} speaks to everyone.
fn admin(m: &Value, srv: &Mutex<Srv>, cfg: &HostCfg) -> Value {
    let mut g = srv.lock().unwrap();
    let text = clean(m["text"].as_str().unwrap_or("").trim(), 200);
    match m["cmd"].as_str() {
        Some("kick") => {
            let id = m["id"].as_u64().unwrap_or(0) as u16;
            let Some(p) = g.players.get_mut(&id) else { return json!({"ok": false, "error": "no such player"}) };
            let why = if text.is_empty() { "kicked by the host".to_string() } else { format!("kicked by the host: {text}") };
            let _ = write_msg(&mut p.tcp, &json!({"t": "chat", "name": "", "text": why, "kind": 4}));
            let _ = write_msg(&mut p.tcp, &json!({"t": "kicked", "why": why}));
            let _ = p.tcp.shutdown(std::net::Shutdown::Both);
            let name = p.name.clone();
            // gone now, not when his read thread notices (a blocked read on
            // Windows does not wake for the shutdown of another handle)
            g.players.remove(&id);
            println!("evonet: #{id} {name:?} kicked; {} player(s)", g.players.len());
            g.broadcast(&json!({"t": "leave", "id": id}), None);
            g.broadcast(&json!({"t": "chat", "name": "", "text": format!("{name} was kicked"), "kind": 4}), None);
            json!({"ok": true})
        }
        Some("say") if !text.is_empty() => {
            println!("evonet: host says {text:?}");
            g.broadcast(&json!({"t": "chat", "name": cfg.name.clone(), "text": text, "kind": 0}), None);
            json!({"ok": true})
        }
        _ => json!({"ok": false, "error": "unknown command"}),
    }
}

/// `evoview --evonet-bot <host:port> [--car C] [--name N] [--speed M/S]
/// [--secs S] [--start M] [--stop-at M]`: a headless player that joins and
/// drives the server track's racing line at a steady speed (an AC1 track's
/// fast_lane.ai; a circle elsewhere) - a second car to test a server with,
/// no second PC needed. `--start`: from M metres along the line; `--stop-at`:
/// at M metres it lets go and rolls to a stop, then is a free body that the
/// other players' hits (mpcollide.rs) shove about.
pub fn bot(args: &[String]) {
    let flag = |k: &str| args.iter().position(|a| a == k).and_then(|i| args.get(i + 1)).cloned();
    let Some(addr) = flag("--evonet-bot") else { return };
    let car = flag("--car").unwrap_or_else(|| "ac1:ks_mazda_mx5_nd".into());
    let name = flag("--name").unwrap_or_else(|| "evonet bot".into());
    let speed: f32 = flag("--speed").and_then(|v| v.parse().ok()).unwrap_or(30.0);
    let secs: f64 = flag("--secs").and_then(|v| v.parse().ok()).unwrap_or(600.0);
    let start_m: f32 = flag("--start").and_then(|v| v.parse().ok()).unwrap_or(0.0);
    let stop_at: Option<f32> = flag("--stop-at").and_then(|v| v.parse().ok());
    let m = Mp::start_evonet(addr.trim_start_matches("evonet://").to_string(), name, car, Vec::new());
    let t0 = Instant::now();
    let track = loop {
        if let Some(t) = m.track() {
            break t;
        }
        if let Some(e) = m.lost() {
            eprintln!("bot: {e}");
            return;
        }
        if t0.elapsed() > Duration::from_secs(10) {
            eprintln!("bot: no welcome");
            return;
        }
        std::thread::sleep(Duration::from_millis(50));
    };
    let line: Vec<Vec3> = if crate::ac1::is_ac1(&track) {
        crate::ac1::trackdata::load(&track).map(|t| t.racing_line()).unwrap_or_default()
    } else {
        Vec::new()
    };
    let line = if line.len() > 10 {
        line
    } else {
        (0..360).map(|i| { let a = (i as f32).to_radians(); Vec3::new(60.0 * a.cos(), 0.0, 60.0 * a.sin()) }).collect()
    };
    // cumulative distance, closed loop
    let mut cum = vec![0.0f32];
    for i in 1..=line.len() {
        let d = line[i % line.len()].distance(line[i - 1]);
        cum.push(cum[i - 1] + d);
    }
    let len = *cum.last().unwrap();
    println!("bot: driving {track}'s line ({len:.0} m) at {speed} m/s");
    let at = |s: f32| {
        let s = s.rem_euclid(len);
        let i = cum.partition_point(|c| *c <= s).saturating_sub(1).min(line.len() - 1);
        let (a, b) = (line[i], line[(i + 1) % line.len()]);
        let f = ((s - cum[i]) / (cum[i + 1] - cum[i]).max(1e-3)).clamp(0.0, 1.0);
        (a.lerp(b, f), (b - a).normalize_or_zero())
    };
    let start = Instant::now();
    // after --stop-at: a free body (mpcollide's numbers for a mid-size car)
    let mut free: Option<crate::mpcollide::Body> = None;
    let mut last = Instant::now();
    let mut said = 0.0f32;
    while start.elapsed().as_secs_f64() < secs {
        if let Some(e) = m.lost() {
            eprintln!("bot: {e}");
            return;
        }
        let dt = last.elapsed().as_secs_f32().min(0.05);
        last = Instant::now();
        let s = start_m + start.elapsed().as_secs_f32() * speed;
        if let (None, Some(stop)) = (free.as_ref(), stop_at) {
            if s >= stop {
                let (pos, dir) = at(s);
                free = Some(crate::mpcollide::Body { pos: pos + Vec3::Y * 0.3, yaw: dir.x.atan2(dir.z), vel: dir * speed, yaw_rate: 0.0,
                                                     mass: 1300.0, iz: crate::mpcollide::iz(1300.0, 2.6), fp: (0.95, 2.3, -2.2) });
                println!("bot: letting go at {stop:.0} m ({:.1}, {:.1})", pos.x, pos.z);
            }
        }
        let st = match free.as_mut() {
            Some(b) => {
                // the others' hits on us, checked as a client checks them
                for h in m.take_hits() {
                    let sender = m.remotes().into_iter().find(|r| r.0 == h.from).map(|r| crate::mpcollide::Body {
                        pos: r.1.state.pos, vel: r.1.state.vel, yaw: -r.1.state.ypr.x, ..*b });
                    match crate::mpcollide::hit_effect(b, sender.as_ref(), &h) {
                        Some((dv, dr)) => {
                            b.vel += dv;
                            b.yaw_rate += dr;
                            println!("bot: hit from #{} at {:.2} s: +{:.2} m/s, turn {:+.2} rad/s; now {:.1} km/h", h.from,
                                     start.elapsed().as_secs_f32(), dv.length(), dr, b.vel.length() * 3.6);
                        }
                        None => println!("bot: hit from #{} not believed: {h:?}", h.from),
                    }
                }
                // tyres scrubbing it down: 8 m/s^2, the spin dying away
                let v = b.vel.length();
                b.vel *= (v - 8.0 * dt).max(0.0) / v.max(1e-6);
                b.yaw_rate *= (-3.0 * dt).exp();
                b.pos += b.vel * dt;
                b.yaw += b.yaw_rate * dt;
                // on the road: the height of the line's nearest point (a car
                // shoved up a hill stayed at its old height, under the road)
                if let Some(q) = line.iter().min_by(|p, q| {
                    let d = |a: &Vec3| (a.x - b.pos.x).powi(2) + (a.z - b.pos.z).powi(2);
                    d(p).total_cmp(&d(q))
                }) {
                    b.pos.y = q.y + 0.3;
                }
                said += dt;
                if said >= 1.0 && v > 0.05 {
                    said = 0.0;
                    println!("bot: rolling {:.1} km/h at ({:.1}, {:.1}), heading {:.0} deg", v * 3.6, b.pos.x, b.pos.z, b.yaw.to_degrees());
                }
                CarState { pos: b.pos, ypr: Vec3::new(-b.yaw, 0.0, 0.0), vel: b.vel, rpm: 900, gear: 1, wheel: v / 0.31, ..Default::default() }
            }
            None => {
                let (pos, dir) = at(s);
                let yaw = dir.x.atan2(dir.z);
                CarState { pos: pos + Vec3::Y * 0.3, ypr: Vec3::new(-yaw, 0.0, 0.0), vel: dir * speed, rpm: 5500, gear: 3,
                           throttle: 0.6, wheel: speed / 0.31, ..Default::default() }
            }
        };
        m.set_me(st);
        std::thread::sleep(Duration::from_millis(8));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn state_round_trip() {
        let s = CarState { pos: Vec3::new(1.5, -2.0, 3000.25), ypr: Vec3::new(0.3, -0.1, 0.05), vel: Vec3::new(40.0, 0.0, -3.0),
                           rpm: 7200, gear: 4, throttle: 1.0, brake: 0.0, steer: -0.25, wheel: 120.0 };
        let p = state_packet(7, 99, &[(12.5, s), (12.466, s)]);
        assert_eq!(p.len(), 8 + 2 * STATE_BYTES);
        let (id, seq, v) = parse_state(&p).unwrap();
        assert_eq!((id, seq, v.len()), (7, 99, 2));
        assert_eq!(v[0].0, 12.5);
        assert_eq!(v[0].1.pos, s.pos);
        assert_eq!(v[0].1.gear, 4);
        assert!((v[0].1.steer + 0.25).abs() < 1e-4);
        // a NaN from a peer is dropped
        let mut bad = p.clone();
        bad[8 + 8..8 + 12].copy_from_slice(&f32::NAN.to_le_bytes());
        assert_eq!(parse_state(&bad).unwrap().2.len(), 1);
    }

    #[test]
    fn names() {
        assert!(content_ok("ks_bmw_m4_gt3") && content_ok("ac1:ks_brands_hatch/gp") && content_ok("ac1:Brooklyn Park"));
        assert!(!content_ok("ac1:../x") && !content_ok("ac1:a/b/c") && !content_ok("..\\x") && !content_ok("c:x") && !content_ok(""));
        assert_eq!(addr_of("evonet://1.2.3.4:9750"), Some("1.2.3.4:9750"));
        assert_eq!(addr_of("1.2.3.4:9600"), None);
        assert_eq!(unhex(&hex(b"abc\x00\xff")).unwrap(), b"abc\x00\xff");
    }

    #[test]
    fn clock_takes_quickest_sample() {
        let mut n = Net::new(30.0, 0, None);
        n.pong(0.0, 0.200, 100.15); // slow, asymmetric
        n.pong(1.0, 1.020, 101.01); // quick: offset ~100.0
        assert!((n.off - 100.15 - 0.1 + 0.2).abs() < 1e-9 || n.synced);
        // the quick sample wins, by slewing 2 ms a step from the first
        for k in 0..100 {
            let c0 = 2.0 + k as f64;
            n.pong(c0, c0 + 0.02, c0 + 0.01 + 100.0);
        }
        assert!((n.off - 100.0).abs() < 0.003, "{}", n.off);
    }

    #[test]
    fn delay_follows_jitter() {
        let mut n = Net::new(30.0, 0, None);
        for k in 0..200 {
            n.late_at = None;
            n.arrived(k as f64, k as f64 - 0.02 - if k % 10 == 0 { 0.08 } else { 0.0 });
        }
        // 10 % of packets 80 ms late: p95 covers them
        assert!(n.delay > 0.1 && n.delay < 0.13, "{}", n.delay);
    }

    /// info, LAN discovery, lap reports and the board, admin kick and say.
    #[test]
    fn info_discovery_laps_admin() {
        let port = 39950 + (std::process::id() % 40) as u16;
        let cfg = HostCfg { port, track: "ac1:magione".into(), layout: None, name: "board test".into(), password: "pw".into(), sched: Sched::default(),
                            max: 4, rate: 30.0, tod: (600.0, 1.0), cars: vec!["ac1:abarth500".into()], motd: "hi".into(),
                            admin_key: "k3y".into() };
        std::thread::spawn(move || serve(cfg));
        std::thread::sleep(Duration::from_millis(200));
        let addr = format!("127.0.0.1:{port}");
        let ask = |v: Value| -> Value {
            let mut t = TcpStream::connect(&addr).unwrap();
            write_msg(&mut t, &v).unwrap();
            read_msg(&mut t).unwrap()
        };
        let i = ask(json!({"t": "info"}));
        assert_eq!(i["name"], "board test");
        assert_eq!(i["password"], true);
        assert_eq!(i["cars"][0], "ac1:abarth500");
        // discovery: answered, never larger than the question; a short
        // question gets nothing
        let u = UdpSocket::bind("127.0.0.1:0").unwrap();
        u.set_read_timeout(Some(Duration::from_millis(500))).ok();
        u.send_to(&info_query(), &addr).unwrap();
        let mut b = [0u8; 2048];
        let n = u.recv(&mut b).unwrap();
        assert!(n <= INFO_Q_BYTES && b[0] == K_INFO_R);
        let j: Value = serde_json::from_slice(&b[1..n]).unwrap();
        assert_eq!(j["port"], port);
        u.send_to(&info_query()[..64], &addr).unwrap();
        assert!(u.recv(&mut b).is_err());
        // a player: laps, the board
        let mut p = TcpStream::connect(&addr).unwrap();
        write_msg(&mut p, &json!({"t": "hello", "proto": PROTO, "name": "Ann", "car": "ac1:abarth500", "look": "", "password": "pw"})).unwrap();
        let w = read_msg(&mut p).unwrap();
        assert_eq!(w["t"], "welcome");
        let id = w["id"].as_u64().unwrap();
        for (ms, valid) in [(95_000u64, true), (93_500, false), (94_250, true), (5, true)] {
            write_msg(&mut p, &json!({"t": "lap", "ms": ms, "valid": valid})).unwrap();
        }
        std::thread::sleep(Duration::from_millis(200));
        let i = ask(json!({"t": "info"}));
        assert_eq!(i["players"][0]["laps"], 3);
        assert_eq!(i["players"][0]["best_ms"], 94_250);
        assert_eq!(i["board"][0]["ms"], 94_250);
        // admin: refused without the key, then a kick
        assert_eq!(ask(json!({"t": "admin", "key": "no", "cmd": "say", "text": "x"}))["t"], "refused");
        assert_eq!(ask(json!({"t": "admin", "key": "k3y", "cmd": "say", "text": "hello"}))["ok"], true);
        assert_eq!(ask(json!({"t": "admin", "key": "k3y", "cmd": "kick", "id": id}))["ok"], true);
        p.set_read_timeout(Some(Duration::from_secs(2))).ok();
        let mut kicked = false;
        while let Ok(m) = read_msg(&mut p) {
            kicked |= m["t"] == "kicked";
        }
        assert!(kicked);
        std::thread::sleep(Duration::from_millis(200));
        let i = ask(json!({"t": "info"}));
        assert_eq!(i["players"].as_array().unwrap().len(), 0);
        assert_eq!(i["board"][0]["name"], "Ann");
    }

    /// Sessions: practice -> qualifying (sets the grid) -> race (laps after
    /// lights out count, the winner, the rest finish their lap) -> results
    /// -> practice again. (The five reds take 4.4 s from grid_secs on: they
    /// begin before the grid does here, so that nobody waits for them.)
    #[test]
    fn sessions_round() {
        let port = 39990 + (std::process::id() % 5) as u16;
        let sched = Sched { practice_min: 0.01, qualify_min: 0.02, race_laps: 2, results_secs: 1.0, grid_secs: -3.5 };
        let cfg = HostCfg { port, track: "ac1:magione".into(), layout: None, name: "s".into(), password: String::new(), sched,
                            max: 4, rate: 30.0, tod: (600.0, 1.0), cars: vec![], motd: String::new(), admin_key: String::new() };
        std::thread::spawn(move || serve(cfg));
        std::thread::sleep(Duration::from_millis(200));
        let addr = format!("127.0.0.1:{port}");
        // a player: its messages gathered on a thread
        let join = |name: &str| {
            let mut t = TcpStream::connect(&addr).unwrap();
            write_msg(&mut t, &json!({"t": "hello", "proto": PROTO, "name": name, "car": "ac1:abarth500", "look": ""})).unwrap();
            let w = read_msg(&mut t).unwrap();
            assert_eq!(w["t"], "welcome");
            let got = Arc::new(Mutex::new(vec![w["session"].clone()]));
            let (mut rd, g2) = (t.try_clone().unwrap(), got.clone());
            std::thread::spawn(move || while let Ok(m) = read_msg(&mut rd) {
                if m["t"] == "session" {
                    g2.lock().unwrap().push(m);
                }
            });
            (t, w["id"].as_u64().unwrap(), got)
        };
        let (mut a, ida, ga) = join("Ann");
        let (mut b, idb, _gb) = join("Bob");
        let latest = |g: &Arc<Mutex<Vec<Value>>>| g.lock().unwrap().last().cloned().unwrap_or(Value::Null);
        let wait = |g: &Arc<Mutex<Vec<Value>>>, kind: &str| {
            for _ in 0..200 {
                if latest(g)["kind"] == kind {
                    return latest(g);
                }
                std::thread::sleep(Duration::from_millis(50));
            }
            panic!("no {kind} session: {}", latest(g));
        };
        assert_eq!(latest(&ga)["kind"], "practice");
        let lap = |t: &mut TcpStream, ms: u64, valid: bool| write_msg(t, &json!({"t": "lap", "ms": ms, "valid": valid, "pit": false})).unwrap();
        // qualifying: Bob quicker
        wait(&ga, "qualify");
        lap(&mut a, 61_000, true);
        lap(&mut b, 60_000, true);
        lap(&mut a, 59_000, false);
        let r = wait(&ga, "race");
        assert_eq!(r["grid"], json!([idb, ida]));
        assert_eq!(r["laps"], 2);
        // a lap before lights out does not count
        lap(&mut a, 60_000, true);
        let go = r["go"].as_f64().unwrap();
        while latest(&ga)["now"].as_f64().unwrap_or(0.0) < 0.0 {}
        std::thread::sleep(Duration::from_secs_f64((go - r["now"].as_f64().unwrap()).max(0.0) + 0.2));
        lap(&mut a, 62_000, true);
        lap(&mut a, 61_500, true);
        std::thread::sleep(Duration::from_millis(150));
        let s = latest(&ga);
        assert!(s["won"].is_number(), "{s}");
        assert_eq!(s["order"][0]["id"], ida);
        assert_eq!(s["order"][0]["laps"], 2);
        lap(&mut b, 63_000, true);
        let res = wait(&ga, "results");
        let rs = res["results"].as_array().unwrap();
        assert_eq!(rs[0]["name"], "Ann");
        assert_eq!(rs[0]["status"], "finished");
        assert_eq!(rs[0]["best_ms"], 61_500);
        assert_eq!(rs[1]["name"], "Bob");
        assert_eq!(rs[1]["laps"], 1);
        assert_eq!(rs[1]["status"], "finished");
        let (rows, you) = crate::netrace::results_rows(rs, idb as u16);
        assert_eq!(you, Some(1));
        assert_eq!(rows[1][4], "+1 lap");
        wait(&ga, "practice");
    }

    /// A server and two clients on loopback: the welcome, the roster, and a
    /// state relayed from one to the other with server-time stamps.
    #[test]
    fn loopback_session() {
        let port = 39750 + (std::process::id() % 200) as u16;
        let cfg = HostCfg { port, track: "ac1:magione".into(), layout: None, name: "t".into(), password: String::new(), sched: Sched::default(),
                            max: 4, rate: 30.0, tod: (600.0, 1.0), cars: Vec::new(), motd: String::new(), admin_key: String::new() };
        std::thread::spawn(move || serve(cfg));
        std::thread::sleep(Duration::from_millis(200));
        let addr = format!("127.0.0.1:{port}");
        let a = Arc::new(Mutex::new(Shared::default()));
        let b = Arc::new(Mutex::new(Shared::default()));
        let (a1, b1, a2, b2) = (addr.clone(), addr.clone(), a.clone(), b.clone());
        std::thread::spawn(move || run(&a1, "A", "ac1:ks_mazda_mx5_nd", b"00_red", &a2));
        std::thread::sleep(Duration::from_millis(300));
        std::thread::spawn(move || run(&b1, "B", "ks_bmw_m4_gt3", &[1, 2, 3], &b2));
        let st = CarState { pos: Vec3::new(10.0, 1.0, 20.0), vel: Vec3::new(5.0, 0.0, 0.0), ..Default::default() };
        let t = Instant::now();
        while t.elapsed() < Duration::from_secs(5) {
            {
                let mut g = a.lock().unwrap();
                g.me_t = g.epoch.get_or_insert_with(Instant::now).elapsed().as_secs_f64();
                g.me = Some(st);
            }
            if b.lock().unwrap().remotes.contains_key(&1) {
                break;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        let gb = b.lock().unwrap();
        assert_eq!(gb.track.as_deref(), Some("ac1:magione"));
        assert_eq!(gb.roster.get(&1).map(|r| r.0.as_str()), Some("ac1:ks_mazda_mx5_nd"));
        assert_eq!(gb.states.get(&1).map(|s| s.as_slice()), Some(&b"00_red"[..]));
        let r = gb.remotes.get(&1).expect("A's state reached B");
        assert_eq!(r.state.pos, st.pos);
        assert!(gb.net.as_ref().unwrap().synced);
        drop(gb);
        let ga = a.lock().unwrap();
        assert_eq!(ga.roster.get(&2).map(|r| r.1.as_str()), Some("B"));
        assert_eq!(ga.net.as_ref().unwrap().pit, 0);
    }

    #[test]
    fn hit_round_trip() {
        let h = Hit { from: 3, to: 9, t: 1234.5, imp: Vec3::new(-2500.0, 0.0, 800.0), cp: Vec3::new(10.0, 1.0, -3.5), mass: 1240.0 };
        let p = hit_packet(&h);
        assert_eq!(p.len(), HIT_BYTES);
        assert_eq!(parse_hit(&p), Some(h));
        assert!(parse_hit(&p[..HIT_BYTES - 1]).is_none());
        let mut bad = p.clone();
        bad[13..17].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(parse_hit(&bad).is_none());
    }

    /// A hit from A for B reaches B, through the server, and only B; one
    /// claiming to be from B (A's address) is dropped.
    #[test]
    fn hit_relayed_to_its_car_only() {
        let port = 39700 + (std::process::id() % 40) as u16;
        let cfg = HostCfg { port, track: "x".into(), layout: None, name: "t".into(), password: String::new(), sched: Sched::default(),
                            max: 4, rate: 30.0, tod: (600.0, 1.0), cars: Vec::new(), motd: String::new(), admin_key: String::new() };
        std::thread::spawn(move || serve(cfg));
        std::thread::sleep(Duration::from_millis(200));
        let addr = format!("127.0.0.1:{port}");
        let sh: Vec<Arc<Mutex<Shared>>> = (0..3).map(|_| Arc::new(Mutex::new(Shared::default()))).collect();
        for (k, s) in sh.iter().enumerate() {
            let (a, s) = (addr.clone(), s.clone());
            std::thread::spawn(move || run(&a, &format!("P{k}"), "x", &[], &s));
            std::thread::sleep(Duration::from_millis(250));
        }
        // bound and synced (pings answered)
        let t = Instant::now();
        while t.elapsed() < Duration::from_secs(3) && !sh.iter().all(|s| s.lock().unwrap().net.as_ref().map_or(false, |n| n.synced)) {
            std::thread::sleep(Duration::from_millis(20));
        }
        let h = Hit { from: 0, to: 2, t: 5.0, imp: Vec3::new(1000.0, 0.0, 0.0), cp: Vec3::ZERO, mass: 1300.0 };
        sh[0].lock().unwrap().hits_out.push(h);
        // a forged sender (A's id, another address): dropped by the server
        let u = UdpSocket::bind("127.0.0.1:0").unwrap();
        u.send_to(&hit_packet(&Hit { from: 1, imp: Vec3::new(0.0, 0.0, 9.0), ..h }), ("127.0.0.1", port)).unwrap();
        let t = Instant::now();
        while t.elapsed() < Duration::from_secs(2) && sh[1].lock().unwrap().hits_in.is_empty() {
            std::thread::sleep(Duration::from_millis(10));
        }
        std::thread::sleep(Duration::from_millis(100));
        let got = std::mem::take(&mut sh[1].lock().unwrap().hits_in);
        assert_eq!(got, vec![Hit { from: 1, ..h }]);
        assert!(sh[2].lock().unwrap().hits_in.is_empty());
        assert!(sh[0].lock().unwrap().hits_in.is_empty());
    }

    /// The netcode against a bad route: A laps a 60 m circle at 40 m/s
    /// (~0.7 g of turning: a sharp corner); B receives through 10 % loss,
    /// 40 ms lag and 0-80 ms jitter. Measured: how far from A's true position
    /// (at the playback's server time) B draws it, and how much of the time
    /// B had to guess past the newest state. Run with --ignored --nocapture.
    #[test]
    #[ignore]
    fn impaired_route() {
        let port = 39950 + (std::process::id() % 40) as u16;
        let cfg = HostCfg { port, track: "x".into(), layout: None, name: "t".into(), password: String::new(), sched: Sched::default(),
                            max: 4, rate: 30.0, tod: (600.0, 1.0), cars: Vec::new(), motd: String::new(), admin_key: String::new() };
        std::thread::spawn(move || serve(cfg));
        std::thread::sleep(Duration::from_millis(200));
        let addr = format!("127.0.0.1:{port}");
        let imp = std::env::var("EVONET_TEST_IMPAIR").unwrap_or_else(|_| "loss=0.1,lag=40,jitter=80".into());
        let a = Arc::new(Mutex::new(Shared::default()));
        let b = Arc::new(Mutex::new(Shared::default()));
        let (a1, b1, a2, b2) = (addr.clone(), addr.clone(), a.clone(), b.clone());
        std::thread::spawn(move || run(&a1, "A", "x", &[], &a2));
        std::thread::sleep(Duration::from_millis(200));
        crate::envc::set_var("EVOVIEW_NET_IMPAIR", &imp);
        std::thread::spawn(move || run(&b1, "B", "x", &[], &b2));
        std::thread::sleep(Duration::from_millis(300));
        crate::envc::remove_var("EVOVIEW_NET_IMPAIR");
        let (r, v) = (60.0f32, 40.0f32);
        let w = v / r;
        let truth = |t: f64| {
            let th = (t as f32) * w;
            let pos = Vec3::new(r * th.cos(), 0.0, r * th.sin());
            let vel = Vec3::new(-r * w * th.sin(), 0.0, r * w * th.cos());
            CarState { pos, vel, ypr: Vec3::new(-(vel.x.atan2(vel.z)), 0.0, 0.0), ..Default::default() }
        };
        let t0 = Instant::now();
        let (mut errs, mut extrap, mut n) = (Vec::new(), 0, 0);
        while t0.elapsed() < Duration::from_secs(12) {
            // A: its car at its own estimate of server time
            {
                let mut g = a.lock().unwrap();
                let t = g.epoch.get_or_insert_with(Instant::now).elapsed().as_secs_f64();
                let now = t + g.net.as_ref().map_or(0.0, |n| n.off);
                g.me = Some(truth(now));
                g.me_t = t;
            }
            if t0.elapsed() > Duration::from_secs(4) {
                let g = b.lock().unwrap();
                let now = g.epoch.map_or(0.0, |e| e.elapsed().as_secs_f64());
                let (off, delay) = g.net.as_ref().map_or((0.0, 0.1), |n| (n.off, n.delay));
                let t = now + off - delay;
                if let Some(h) = g.hist.get(&1) {
                    if let Some(st) = h.at(t) {
                        errs.push(st.pos.distance(truth(t).pos));
                        n += 1;
                        if h.buf.back().map_or(true, |l| l.0 < t) {
                            extrap += 1;
                        }
                    }
                }
            }
            std::thread::sleep(Duration::from_millis(4));
        }
        errs.sort_by(|a, b| a.total_cmp(b));
        let pct = |p: usize| errs[(errs.len() * p / 100).min(errs.len() - 1)];
        let delay = b.lock().unwrap().net.as_ref().unwrap().delay;
        println!("impair {imp}: {n} samples; error median {:.3} m, p95 {:.3} m, max {:.3} m; playback delay {:.0} ms; extrapolating {:.1} % of frames",
                 pct(50), pct(95), errs.last().unwrap(), delay * 1000.0, extrap as f64 * 100.0 / n as f64);
        assert!(n > 500);
        assert!(pct(95) < 0.5, "p95 {}", pct(95));
    }
}
