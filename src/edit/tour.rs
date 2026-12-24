//! The first start: three things to know, each shown on the window itself.
//! Skipped at any of them it is over; it never comes back by itself.

use super::gui::Gui;
use super::view::{Ask, Editor};
use crate::hud::{theme as t, Weight};
use winit::keyboard::KeyCode as K;

const STEPS: u8 = 3;

impl Editor {
    /// Once, when nothing else is asked.
    pub fn tour_step(&mut self) {
        // (a script is only shown it when it asks)
        if self.scripted() && crate::envc::var_os("EVOVIEW_EDIT_TOUR").is_none() {
            return;
        }
        if self.known.tour_due() && self.ask.is_none() && self.bring.is_none() && !self.driving {
            // (seen as soon as it is shown: closing the window ends it too)
            self.known.tour_seen = true;
            self.known.save();
            self.ask = Some(Ask::Tour(0));
        }
    }

    pub fn tour_box(&mut self, g: &mut Gui, n: u8) {
        let s = g.s;
        let all = [0.0, 0.0, g.w, g.hh];
        g.panels.push(all);
        // what it is about stays bright
        let lit = match n {
            0 => None,
            1 => Some([198.0 * s, 0.0, (g.w * 0.56).min(700.0 * s), 57.0 * s]),
            _ => Some([g.w - 214.0 * s, 4.0 * s, 208.0 * s, 48.0 * s]),
        };
        let dark = [0.0, 0.0, 0.0, 0.62];
        match lit {
            None => g.rect(all, dark),
            Some(q) => {
                for r in [[0.0, 0.0, q[0], g.hh], [q[0] + q[2], 0.0, g.w - q[0] - q[2], g.hh], [q[0], 0.0, q[2], q[1]], [q[0], q[1] + q[3], q[2], g.hh - q[1] - q[3]]] {
                    g.rect(r, dark);
                }
                // a line round it
                let p = 2.0 * s;
                for r in [[q[0], q[1], q[2], p], [q[0], q[1] + q[3] - p, q[2], p], [q[0], q[1], p, q[3]], [q[0] + q[2] - p, q[1], p, q[3]]] {
                    g.rect(r, t::accent(1.0));
                }
            }
        }
        let (title, text): (&str, &[(&str, &str)]) = match n {
            0 => ("Look round", &[("Right button", "hold it and move the mouse to look"), ("W A S D", "fly, while the right button is held; Shift is faster"), ("Wheel", "closer and farther"), ("T", "the map from above, and back")]),
            1 => ("Draw and put down", &[("Tools", "up here: roads, the ground, things, people, lights"), ("Click", "puts something down; hold and drag turns it"), ("Select", "to pick things, move them and change them on the right"), ("Ctrl+Z", "takes anything back, as often as you like")]),
            _ => ("Drive it, build it", &[("Test", "drives the map at once, here (F5). Esc comes back"), ("Build", "makes the track for the game"), ("Share", "in the panel on the right: a file for others"), ("F1", "all keys, and this once more")]),
        };
        let bw = 480.0 * s;
        let r = match lit {
            None => [(g.w - bw) * 0.5, g.hh * 0.3, bw, 236.0 * s],
            Some(q) => [(q[0] + q[2] * 0.5 - bw * 0.5).clamp(12.0 * s, g.w - bw - 12.0 * s), q[1] + q[3] + 18.0 * s, bw, 236.0 * s],
        };
        g.panel(r, 10.0);
        let x = r[0] + 24.0 * s;
        g.text(title, x, r[1] + 16.0 * s, 18.0, Weight::Semibold, t::fg(1.0));
        let mut y = r[1] + 54.0 * s;
        for (k, what) in text {
            let kw = g.text_w(k, 12.0, Weight::Semibold) + 14.0 * s;
            g.round([x, y, kw, 22.0 * s], 4.0, t::hex(0x39414e, 1.0));
            g.centre(k, [x, y, kw, 22.0 * s], 12.0, Weight::Semibold, t::fg(1.0));
            g.line(what, [x + 100.0 * s, y, r[2] - 130.0 * s, 22.0 * s], 12.5, Weight::Regular, t::label(1.0));
            y += 29.0 * s;
        }
        // how far, and on
        for i in 0..STEPS {
            g.round([x + i as f32 * 17.0 * s, r[1] + r[3] - 30.0 * s, 11.0 * s, 4.0 * s], 2.0, if i == n { t::accent(1.0) } else { t::hex(0x3a424f, 1.0) });
        }
        let last = n + 1 == STEPS;
        let b = |k: f32, w: f32| [r[0] + r[2] - k * s, r[1] + r[3] - 46.0 * s, w * s, 32.0 * s];
        let on = g.big_button(b(124.0, 104.0), if last { "Start" } else { "Next" }, '\u{E76C}', t::accent(0.95)) || g.i.keys.iter().any(|k| matches!(k, K::Enter | K::NumpadEnter | K::Space));
        let over = (!last && g.button(b(206.0, 74.0), "Skip", None, false)) || g.i.keys.contains(&K::Escape);
        if over {
            self.ask = None;
        } else if on {
            self.ask = if last { None } else { Some(Ask::Tour(n + 1)) };
        }
    }
}
