//! Back and forward through what was done. A tool changes the map as it
//! likes while the mouse is down; `commit` then makes one step of all of it.

use super::project::State;
use super::Sel;

/// The most steps kept.
const MAX: usize = 400;

struct Step {
    name: String,
    /// the map and what was picked before the step
    before: State,
    sel: Vec<Sel>,
}

pub struct Undo {
    back: Vec<Step>,
    fwd: Vec<Step>,
    /// the map after the last step
    last: State,
    last_sel: Vec<Sel>,
}

impl Undo {
    pub fn new(s: &State) -> Undo {
        Undo { back: Vec::new(), fwd: Vec::new(), last: s.clone(), last_sel: Vec::new() }
    }

    /// One step called `name` of everything changed since the last one.
    /// False: nothing was.
    pub fn commit(&mut self, name: &str, s: &State, sel: &[Sel]) -> bool {
        if s.same(&self.last) {
            self.last_sel = sel.to_vec();
            return false;
        }
        let before = std::mem::replace(&mut self.last, s.clone());
        self.back.push(Step { name: name.into(), before, sel: std::mem::replace(&mut self.last_sel, sel.to_vec()) });
        if self.back.len() > MAX {
            self.back.remove(0);
        }
        self.fwd.clear();
        true
    }

    /// The map as it was after the last step (a drag given up).
    pub fn last(&self) -> &State {
        &self.last
    }

    pub fn undo(&mut self) -> Option<(String, State, Vec<Sel>)> {
        let st = self.back.pop()?;
        let now = std::mem::replace(&mut self.last, st.before.clone());
        let sel = std::mem::replace(&mut self.last_sel, st.sel.clone());
        self.fwd.push(Step { name: st.name.clone(), before: now, sel });
        Some((st.name, st.before, st.sel))
    }

    pub fn redo(&mut self) -> Option<(String, State, Vec<Sel>)> {
        let st = self.fwd.pop()?;
        let now = std::mem::replace(&mut self.last, st.before.clone());
        let sel = std::mem::replace(&mut self.last_sel, st.sel.clone());
        self.back.push(Step { name: st.name.clone(), before: now, sel });
        Some((st.name, st.before, st.sel))
    }

    /// What is picked now, between two steps: undoing the next one picks it
    /// again.
    pub fn note(&mut self, sel: &[Sel]) {
        if self.last_sel != sel {
            self.last_sel = sel.to_vec();
        }
    }

    pub fn steps(&self) -> usize {
        self.back.len()
    }

    /// Makes one step called `name` of everything after the first `from`.
    pub fn join(&mut self, from: usize, name: &str) {
        if self.back.len() > from {
            self.back.truncate(from + 1);
            self.back[from].name = name.into();
        }
    }

    /// What Undo and Redo would take back or do again.
    pub fn names(&self) -> (Option<&str>, Option<&str>) {
        (self.back.last().map(|s| s.name.as_str()), self.fwd.last().map(|s| s.name.as_str()))
    }
}
