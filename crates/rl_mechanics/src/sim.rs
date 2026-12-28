//! Fixed-timestep step functions.
//!
//! Task 1 scope: boost accounting + boost thrust (ported from RocketSim `Car::_UpdateBoost`,
//! `RocketSim/src/Sim/Car/Car.cpp:500-547`). Throttle/steer/ground handling (Task 2),
//! jump/double-jump/dodge/aerial control (Task 3) and real ball physics (Task 4) are ported
//! in later tasks; their entries here are explicit placeholders.

use crate::config::{BoostConfig, MechanicsConfig};
use crate::state::{BallState, BoostState, CarControls, CarState};

/// Advance the boost tank/timers by one tick and return whether the car boosts this tick.
///
/// Port of `Car::_UpdateBoost` (`RocketSim/src/Sim/Car/Car.cpp:500-547`):
/// * `Car.cpp:502-520` — boost only starts/continues while `amount > 0`; a press lasts at least
///   `BOOST_MIN_TIME` (0.1 s, `RLConst.h:58`) even if the button is released (`Car.cpp:506`).
/// * `Car.cpp:522-527` — `boosting_time` counts up while boosting, resets otherwise.
/// * `Car.cpp:529-537` — while boosting: drain `boost.used_per_second * dt` (clamped at 0),
///   `time_since_boosted = 0`; the caller applies `accel_ground`/`accel_air` along the forward dir.
/// * `Car.cpp:537-544` — otherwise `time_since_boosted += dt` and, if recharge is enabled and the
///   delay elapsed, add `recharge_per_second * dt`.
/// * `Car.cpp:545` — clamp to `BOOST_MAX`.
pub fn step_boost(boost: &mut BoostState, boost_requested: bool, cfg: &BoostConfig, dt: f32) -> bool {
    let has_boost = boost.amount > 0.0; // Car.cpp:502

    if has_boost {
        if boost.is_boosting {
            if boost_requested || boost.boosting_time < cfg.min_time {
                boost.is_boosting = true;
            } else {
                boost.is_boosting = false;
            }
        } else if boost_requested {
            boost.is_boosting = true;
        }
    } else {
        boost.is_boosting = false;
    }

    if boost.is_boosting {
        boost.boosting_time += dt;
    } else {
        boost.boosting_time = 0.0;
    }

    if boost.is_boosting {
        boost.amount = (boost.amount - cfg.used_per_second * dt).max(0.0);
        boost.time_since_boosted = 0.0;
    } else {
        boost.time_since_boosted += dt;
        if cfg.recharge_enabled && boost.time_since_boosted >= cfg.recharge_delay {
            boost.amount += cfg.recharge_per_second * dt;
        }
    }

    boost.amount = boost.amount.min(cfg.max);
    boost.is_boosting
}

/// Step one car by `dt` seconds.
///
/// **Task 1 (current):** boost accounting + boost thrust only.
/// * Boost drain / flags: [`step_boost`] (`Car.cpp:500-547`).
/// * Thrust (`Car.cpp:530-533`): while boosting, accelerate along the car's forward axis by
///   `boost.accel_ground` when `is_on_ground`, else `boost.accel_air` (`RLConst.h:59-60`).
/// * Supersonic flag: forward speed >= `supersonic_start_speed` (`RLConst.h:69`).
///
/// **Not yet ported:** throttle/steer/ground grip (Task 2); jump, double jump, dodge, air
/// control (Task 3). Those controls are ignored in this build.
pub fn step_car(car: &mut CarState, controls: &CarControls, cfg: &MechanicsConfig, dt: f32) {
    let boosting = step_boost(&mut car.boost, controls.boost, &cfg.boost, dt);

    if boosting {
        let accel = if car.is_on_ground { cfg.boost.accel_ground } else { cfg.boost.accel_air };
        car.vel += car.forward() * (accel * dt);
    }

    car.is_supersonic = car.forward_speed() >= cfg.supersonic_start_speed;

    // Position integration (placeholder until Task 2/3 replace it with the ported step).
    car.pos += car.vel * dt;
}

/// Step the ball by `dt` seconds.
///
/// **Placeholder for Task 4.** Only semi-implicit Euler under gravity is applied here so the
/// API is usable; the real Rocket League ball physics (drag, bounces, restitution, spin,
/// `BALL_MAX_SPEED` clamp) is ported in Task 4 and will replace this body.
pub fn step_ball(ball: &mut BallState, cfg: &MechanicsConfig, dt: f32) {
    ball.vel += cfg.gravity * dt;
    ball.pos += ball.vel * dt;
}
