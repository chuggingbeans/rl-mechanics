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
//! | 1 | Workspace scaffold, state/config/consts, boost example | ✅ done |
//! | 2 | Car movement (throttle / steer / ground) + RocketSim reference fixture | ✅ done |
//! | 3 | Boost, jump / double-jump / dodge, aerial control | ⏳ |
//! | 4 | Ball physics + bounces | ⏳ |
//! | 5 | Unit-conversion layer, config knobs, `CollisionWorld` trait | ⏳ |
//! | 6 | One engine adapter via C ABI | ⏳ |
//! | 7 | Porting guide | ⏳ |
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

pub mod config;
pub mod consts;
pub mod sim;
pub mod state;

pub use config::{BoostConfig, HandlingConfig, MechanicsConfig};
pub use sim::{curve, step_ball, step_boost, step_car};
pub use state::{ArenaState, BallState, BoostPad, BoostPadKind, BoostState, CarControls, CarState};
