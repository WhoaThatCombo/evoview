//! Open Dynamics Engine 0.15.2, ported to Rust (BSD-3-Clause upstream; see
//! THIRD-PARTY-NOTICES.md). AC EVO's physics runs on a Kunos build of ODE
//! 0.15.x: double precision, OPCODE trimeshes, QuickStep.
//!
//! The port follows ODE's code expression by expression so the results
//! match the C library bit for bit; tools/ode_oracle checks that against
//! the real 0.15.2 built from source.
//!
//! The port is of the library, not of what evoview calls: the joints, shapes
//! and spaces nothing asks for yet are here and tested as well.
#![allow(dead_code)]

pub mod api;
pub mod collision;
pub mod joints;
pub mod joints2;
pub mod math;
pub mod opcode;
pub mod quickstep;
pub mod volume;
pub mod world;
#[cfg(test)]
mod oracle;

pub use math::Mass;
pub use world::{BodyId, GroupId, JointId, World};
