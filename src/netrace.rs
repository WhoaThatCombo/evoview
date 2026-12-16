//! An evonet server's sessions on the client (evonet.rs `session`):
//! practice and qualifying show their clock; a race puts our car on its
//! grid slot, holds it under the lights on the server's clock and times
//! lap 1 from lights out; the results go up in a table. Fills Race::net_hud.

use crate::race::{NetHud, Race};
use serde_json::Value;

#[derive(Default)]
pub struct NetRace {
    seen: u32,
    s: Value,
    /// the race (its start time) we were put on the grid for
    placed: Option<f64>,
}

/// 9:41 (minutes:seconds), 0:00 past the end
fn clock(secs: f64) -> String {
    let s = secs.max(0.0).ceil() as u64;
    format!("{}:{:02}", s / 60, s % 60)
}

/// 1:23.456, an hour or more as 1:02:03.456
fn lap(ms: u64) -> String {
    if ms >= 3_600_000 {
        format!("{}:{:02}:{:02}.{:03}", ms / 3_600_000, ms / 60_000 % 60, ms / 1000 % 60, ms % 1000)
    } else {
        format!("{}:{:02}.{:03}", ms / 60_000, ms / 1000 % 60, ms % 1000)
    }
}

fn car_name(c: &str) -> String {
    let c = c.strip_prefix("ac1:").unwrap_or(c);
    let mut s: String = c.chars().take(22).collect();
    if c.chars().count() > 22 {
        s.push('…');
    }
    s
}

/// The results rows (place, driver, car, laps, time or gap, best lap) and
/// our row.
pub fn results_rows(res: &[Value], me: u16) -> (Vec<[String; 6]>, Option<usize>) {
    let win = res.first();
    let (wlaps, wms) = (win.and_then(|w| w["laps"].as_u64()).unwrap_or(0), win.and_then(|w| w["ms"].as_u64()));
    let mut you = None;
    let rows = res.iter().enumerate().map(|(i, r)| {
        if r["id"].as_u64() == Some(me as u64) {
            you = Some(i);
        }
        let laps = r["laps"].as_u64().unwrap_or(0);
        let time = match (r["status"].as_str(), r["ms"].as_u64()) {
            (Some("finished"), Some(ms)) if i == 0 => lap(ms),
            (Some("finished"), Some(ms)) if laps == wlaps => wms.map_or(lap(ms), |w| format!("+{:.3}", ms.saturating_sub(w) as f64 / 1000.0)),
            (Some("finished"), _) => {
                let d = wlaps.saturating_sub(laps);
                format!("+{d} lap{}", if d == 1 { "" } else { "s" })
            }
            (Some("left"), _) => "Left".into(),
            _ => "Not finished".into(),
        };
        let name: String = r["name"].as_str().unwrap_or("").chars().take(20).collect();
        [r["pos"].to_string(), name, car_name(r["car"].as_str().unwrap_or("")), laps.to_string(), time,
         r["best_ms"].as_u64().map_or("-".into(), lap)]
    }).collect();
    (rows, you)
}

impl NetRace {
    /// Each frame online, after the network's cars are placed.
    pub fn frame(&mut self, m: &crate::mp::Mp, r: &mut Race, td: &mut crate::trackdrive::TrackDrive,
                 laps: Option<&mut crate::laps::Session>, grid: &[crate::pits::Spot]) {
        let seq = m.session_seq();
        if seq != self.seen {
            self.seen = seq;
            if let Some(v) = m.session() {
                self.s = v;
            }
        }
        let kind = self.s["kind"].as_str().unwrap_or("").to_string();
        let Some(now) = m.server_now().filter(|_| !kind.is_empty()) else {
            r.net_free();
            r.net_hud = None;
            return;
        };
        let me = m.slot();
        let f = |k: &str| self.s[k].as_f64();
        let grid_ids: Vec<u16> = self.s["grid"].as_array().map_or(Vec::new(), |a| a.iter().filter_map(|v| v.as_u64()).map(|v| v as u16).collect());
        let slot = grid_ids.iter().position(|&i| i == me);
        let total = self.s["laps"].as_u64().unwrap_or(0);
        let mut hud = NetHud::default();
        match kind.as_str() {
            "practice" | "qualify" => {
                r.net_free();
                let name = if kind == "practice" { "Practice" } else { "Qualifying" };
                hud.banner = match f("end") {
                    Some(e) => format!("{name}   {}", clock(e - now)),
                    None => name.to_string(),
                };
                if kind == "qualify" {
                    hud.banner.push_str("   ·   your best lap sets your grid slot");
                }
            }
            "race" => {
                let (start, go, red) = (f("start"), f("go"), f("red"));
                match (start, go, red, slot) {
                    (Some(start), Some(go), Some(red), Some(k)) => {
                        if self.placed != Some(start) {
                            self.placed = Some(start);
                            let (p, yaw) = r.grid_spot(grid, k, grid_ids.len());
                            if !td.place_from(p, yaw, 2.0) {
                                td.place(p, yaw);
                            }
                            r.go = None;
                            println!("netrace: race of {total} laps, on the grid P{} of {}", k + 1, grid_ids.len());
                        }
                        if r.net_race(red, go, now) {
                            println!("netrace: lights out");
                            if let Some(l) = laps {
                                l.race_start();
                            }
                        }
                    }
                    _ => r.net_free(),
                }
                let order: Vec<&Value> = self.s["order"].as_array().map_or(Vec::new(), |a| a.iter().collect());
                let n = order.iter().filter(|o| o["gone"] != true).count().max(1);
                let pos = order.iter().position(|o| o["id"].as_u64() == Some(me as u64));
                let won = self.s["won"].is_number();
                if go.map_or(true, |g| now < g) {
                    hud.banner = match slot {
                        Some(k) => format!("Race   {total} laps   ·   grid P{} of {}", k + 1, grid_ids.len()),
                        None => "A race is starting   ·   you join the next one".into(),
                    };
                    hud.tone = 1;
                } else if let (Some(p), true) = (pos, slot.is_some()) {
                    let o = order[p];
                    let done = o["laps"].as_u64().unwrap_or(0);
                    if o["done"] == true {
                        hud.banner = format!("Finished   P{} of {n}", p + 1);
                        hud.tone = 2;
                    } else if won {
                        hud.banner = format!("Chequered flag - finish this lap   P{} of {n}", p + 1);
                        hud.tone = 1;
                    } else {
                        let now_lap = (done + 1).min(total);
                        hud.banner = format!("Lap {now_lap}/{total}   ·   P{} of {n}", p + 1);
                        hud.tone = if now_lap == total { 1 } else { 0 };
                    }
                } else {
                    let lead = order.first().and_then(|o| o["laps"].as_u64()).unwrap_or(0);
                    hud.banner = format!("Race in progress   ·   lap {}/{total}   ·   you join the next one", (lead + 1).min(total));
                }
            }
            "results" => {
                r.net_free();
                let res: Vec<Value> = self.s["results"].as_array().cloned().unwrap_or_default();
                let (rows, you) = results_rows(&res, me);
                hud.results = rows;
                hud.you = you;
                hud.title = match you {
                    Some(0) => "You won!".into(),
                    Some(i) => format!("Race result   ·   you finished P{}", i + 1),
                    None => "Race result".into(),
                };
                hud.banner = match f("end") {
                    Some(e) => format!("Next session in {}", clock(e - now)),
                    None => "Results".into(),
                };
            }
            _ => r.net_free(),
        }
        r.net_hud = Some(hud);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn rows() {
        let res = vec![
            json!({"pos": 1, "id": 3, "name": "A", "car": "ac1:ks_mazda_mx5_nd", "laps": 5, "ms": 500_000, "best_ms": 98_000, "status": "finished"}),
            json!({"pos": 2, "id": 1, "name": "B", "car": "x", "laps": 5, "ms": 501_250, "best_ms": 99_000, "status": "finished"}),
            json!({"pos": 3, "id": 2, "name": "C", "car": "x", "laps": 4, "ms": 510_000, "best_ms": null, "status": "finished"}),
            json!({"pos": 4, "id": 4, "name": "D", "car": "x", "laps": 2, "ms": null, "best_ms": null, "status": "left"}),
        ];
        let (r, you) = results_rows(&res, 1);
        assert_eq!(you, Some(1));
        assert_eq!(r[0][4], "8:20.000");
        assert_eq!(r[0][2], "ks_mazda_mx5_nd");
        assert_eq!(r[1][4], "+1.250");
        assert_eq!(r[2][4], "+1 lap");
        assert_eq!(r[2][5], "-");
        assert_eq!(r[3][4], "Left");
        assert_eq!(clock(61.2), "1:02");
    }
}
