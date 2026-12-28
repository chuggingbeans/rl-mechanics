//! # rl_mechanics
//!
//! Engine-agnostic Rocket League mechanics core: car movement, boost accounting, jump /
//! double-jump / dodge, aerial control, ball physics + bounces, boost pad data, car hitboxes and
//! car-ball contact (real Octane/Dominus boxes and RocketSim's extra hit impulse).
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
//! | 6 | Car hitboxes (Octane / Dominus) + car-ball contact | done |
//! | 7 | Wall/steep-surface driving and `SoccarArena` | done |
//! | 8 | Flip resets via all-four-wheels ball contact | done |
//!
//! Engine adapters live in their own repositories and depend on this core; the Skate 3 Community
//! Edition plugin is at <https://github.com/chuggingbeans/rl-mechanics-skate3>.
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

pub mod arena;
pub mod collision;
pub mod config;
pub mod consts;
pub mod hitbox;
pub mod sim;
pub mod simulation;
pub mod state;
pub mod units;

pub use arena::SoccarArena;
pub use collision::{CollisionWorld, FlatFloor, Plane, PlaneWorld, RayHit, SphereHit};
pub use config::{AirConfig, BallConfig, BoostConfig, HandlingConfig, MechanicsConfig};
pub use hitbox::{collide_car_ball, BallHitResult, BallHitTracker, BoxContact, CarHitbox};
pub use sim::{curve, step_ball, step_ball_with, step_boost, step_car, step_car_with, try_stick_to_wall};
pub use consts::WALL_STICK_MIN_SPEED;
pub use simulation::Simulation;
pub use state::{ArenaState, BallState, BoostPad, BoostPadKind, BoostState, CarControls, CarState};
pub use units::Units;

