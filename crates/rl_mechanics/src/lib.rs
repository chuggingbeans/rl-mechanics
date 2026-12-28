//! # rl_mechanics
//!
//! Engine-agnostic Rocket League mechanics core: car movement, boost accounting, jump /
//! double-jump / dodge, aerial control, ball physics + bounces and boost pad data.
//!
//! * **Pure Rust**, only dependency is `glam` for math. No engine crates, no assets.
//! * **Deterministic**: fixed timestep (120 Hz default), no RNG, no I/O.
//! * **Ported from RocketSim** (MIT, <https://github.com/ZealanL/RocketSim>); every constant in
//!   [`consts`] cites the upstream `file:line`.
//!
//! ## Status
//!
//! | Task | Scope | State |
//! |------|-------|-------|
//! | 1 | Workspace scaffold, state/config/consts, boost example | done |
//! | 2 | Car movement (throttle / steer / ground) + RocketSim reference fixture | done |
//! | 3 | Jump / double-jump / dodge, aerial control | done |
//! | 4 | Ball physics + bounces | done |
//! | 5 | Unit-conversion layer, `CollisionWorld` trait, `Simulation` facade | done |
//! | 6 | Skate 3 CE plugin adapter via C ABI | pending |
//! | 7 | Porting guide | pending |
//!
//! ```no_run
//! use rl_mechanics::{step_car, CarControls, CarState, MechanicsConfig};
//!
//! let cfg = MechanicsConfig::default();
//! let dt = cfg.tick_dt();
//! let mut car = CarState::default();
//! car.boost.amount = cfg.boost.max;
//! let controls = CarControls::boost_only();
//! for _ in 0..cfg.ticks(2.0) {
//!     step_car(&mut car, &controls, &cfg, dt);
//! }
//! ```

#![forbid(unsafe_code)]

pub mod collision;
pub mod config;
pub mod consts;
pub mod sim;
pub mod simulation;
pub mod state;
pub mod units;

pub use collision::{CollisionWorld, FlatFloor, Plane, PlaneWorld, RayHit, SphereHit};
pub use config::{AirConfig, BallConfig, BoostConfig, HandlingConfig, MechanicsConfig};
pub use sim::{curve, step_ball, step_ball_with, step_boost, step_car, step_car_with};
pub use simulation::Simulation;
pub use state::{ArenaState, BallState, BoostPad, BoostPadKind, BoostState, CarControls, CarState};
pub use units::Units;

