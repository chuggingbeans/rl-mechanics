//! Fixed-timestep step functions.
//!
//! * Task 1: boost accounting + boost thrust (`Car::_UpdateBoost`, `RocketSim/src/Sim/Car/Car.cpp:499-547`).
//! * Task 2: ground driving — throttle / brake / coast, steering curves, powerslide (handbrake) and
//!   lateral grip, ported from `Car::_UpdateWheels` (`Car.cpp:352-498`) with RocketSim's curves
//!   (`RLConst.h:418-494`) and effective accelerations derived from `btVehicleRL.cpp`.
//! * Tasks 3/4 (jump, double jump, dodge, air control, full ball physics) are ported later.

use glam::{Quat, Vec3};

use crate::config::{BoostConfig, MechanicsConfig};
use crate::consts::*;
use crate::state::{BallState, BoostState, CarControls, CarState};

/// Piecewise-linear curve lookup, clamped at both ends (`LinearPieceCurve::GetOutput` in RocketSim).
pub fn curve(points: &[(f32, f32)], x: f32) -> f32 {
    if points.is_empty() {
        return 0.0;
    }
    if x <= points[0].0 {
        return points[0].1;
    }
    let last = points[points.len() - 1];
    if x >= last.0 {
        return last.1;
    }
    for w in points.windows(2) {
        let (x0, y0) = w[0];
        let (x1, y1) = w[1];
        if x >= x0 && x <= x1 {
            let t = (x - x0) / (x1 - x0);
            return y0 + (y1 - y0) * t;
        }
    }
    last.1
}

#[inline]
fn sign(x: f32) -> f32 {
    if x > 0.0 {
        1.0
    } else if x < 0.0 {
        -1.0
    } else {
        0.0
    }
}

/// Advance the boost tank/timers by one tick and return whether the car boosts this tick.
///
/// Port of `Car::_UpdateBoost` (`RocketSim/src/Sim/Car/Car.cpp:499-547`):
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
/// **Grounded (`is_on_ground == true`) — Task 2:** full Rocket League ground handling:
/// throttle / brake / coast (`Car.cpp:371-411`), steering angle curve and handbrake powerslide
/// blend (`Car.cpp:416-427`, `RLConst.h:418-443`), drive-speed torque curve (`RLConst.h:447-453`),
/// lateral grip cut by the handbrake (`RLConst.h:483-487`), boost thrust (`Car.cpp:529-533,
/// RLConst.h:59-60`), speed clamps (`Car.cpp:188-191`) and the supersonic flag with its maintain
/// window (`Car.cpp:156-175`, `RLConst.h:69-76`).
///
/// **Airborne (`is_on_ground == false`):** gravity + boost thrust only until Task 3 adds jump,
/// double jump, dodge and air control.
///
/// Ground contact is assumed to be a flat floor at the car's current `pos.z` for now; engine
/// supplied ground/wall queries (`CollisionWorld`) arrive in Task 5.
pub fn step_car(car: &mut CarState, controls: &CarControls, cfg: &MechanicsConfig, dt: f32) {
    // `Car.cpp:374`: the boost button only counts as throttle while the tank still has boost at
    // the start of the tick (before `step_boost` drains it).
    let boost_engine = controls.boost && car.boost.amount > 0.0;
    let boosting = step_boost(&mut car.boost, controls.boost, &cfg.boost, dt);

    if car.is_on_ground {
        ground_step(car, controls, cfg, boosting, boost_engine, dt);
    } else {
        car.vel += cfg.gravity * dt;
        if boosting {
            car.vel += car.forward() * (cfg.boost.accel_air * dt);
        }
        let sp = car.vel.length();
        if sp > cfg.car_max_speed {
            car.vel *= cfg.car_max_speed / sp;
        }
        car.pos += car.vel * dt;
    }

    update_supersonic(car, cfg, dt);
}

/// Ground handling for one tick on a flat floor.
fn ground_step(
    car: &mut CarState,
    controls: &CarControls,
    cfg: &MechanicsConfig,
    boosting: bool,
    boost_engine: bool,
    dt: f32,
) {
    let h = &cfg.handling;

    // Current heading (yaw about +Z, CCW positive).
    let f0 = car.forward();
    let mut yaw = f0.y.atan2(f0.x);
    let fwd = Vec3::new(yaw.cos(), yaw.sin(), 0.0);
    let mut v_long = car.vel.dot(fwd);

    // Powerslide value ramps up while handbrake is held and decays otherwise (Car.cpp:361-367).
    let hb_rate = if controls.handbrake { POWERSLIDE_RISE_RATE } else { -POWERSLIDE_FALL_RATE };
    car.handbrake_val = (car.handbrake_val + hb_rate * dt).clamp(0.0, 1.0);

    // Holding boost sets realThrottle = 1 (`Car.cpp:374-375`). This uses the boost *button*,
    // while the boost thrust below uses `is_boosting` (which outlasts the button by BOOST_MIN_TIME).
    let real_throttle = if boost_engine { 1.0 } else { controls.throttle.clamp(-1.0, 1.0) };
    let mut engine_throttle = real_throttle;
    let mut real_brake = 0.0f32;

    if !controls.handbrake {
        if real_throttle.abs() >= THROTTLE_DEADZONE {
            // Opposite throttle at speed = full brake; engine throttle is cut (`Car.cpp:385-395`).
            if v_long.abs() > STOPPING_FORWARD_VEL && sign(real_throttle) != sign(v_long) {
                real_brake = 1.0;
                if v_long.abs() > BRAKING_NO_THROTTLE_SPEED_THRESH {
                    engine_throttle = 0.0;
                }
            }
        } else {
            // Coasting: 0.15 brake above the stopping speed, full brake below it (`Car.cpp:396-402`).
            engine_throttle = 0.0;
            real_brake = if v_long.abs() < STOPPING_FORWARD_VEL { 1.0 } else { COASTING_BRAKE_FACTOR };
        }
    }

    // Steering angle from the speed curve; handbrake blends toward the powerslide curve (Car.cpp:416-427).
    let speed = v_long.abs();
    let mut steer_angle = curve(STEER_ANGLE_FROM_SPEED_CURVE, speed);
    if car.handbrake_val > 0.0 {
        let ps = curve(POWERSLIDE_STEER_ANGLE_FROM_SPEED_CURVE, speed);
        steer_angle += (ps - steer_angle) * car.handbrake_val;
    }
    let delta = steer_angle * controls.steer.clamp(-1.0, 1.0);

    // Yaw rate of a single-track vehicle with RocketSim's steering curve. The low-speed gain is a
    // calibration constant fitted against the RocketSim fixture (see HandlingConfig docs).
    let gain = h.steer_gain_low_speed
        + (1.0 - h.steer_gain_low_speed) * (speed / h.steer_gain_full_speed).min(1.0);
    let omega = (v_long * delta.tan() / h.wheelbase * gain).clamp(-CAR_MAX_ANG_SPEED, CAR_MAX_ANG_SPEED);
    yaw += omega * dt;

    // New body frame: the world velocity is re-projected, so turning at speed creates lateral slip.
    let fwd = Vec3::new(yaw.cos(), yaw.sin(), 0.0);
    let left = Vec3::new(-yaw.sin(), yaw.cos(), 0.0);
    v_long = car.vel.x * fwd.x + car.vel.y * fwd.y;
    let mut v_lat = car.vel.x * left.x + car.vel.y * left.y;
    let v_long_before = v_long;

    // Boost thrust along the forward axis (`Car.cpp:529-533`, `RLConst.h:59`).
    if boosting {
        v_long += cfg.boost.accel_ground * dt;
    }

    // Engine / brake (`Car.cpp:378-411`; rolling friction in `btVehicleRL.cpp:340-375`).
    if engine_throttle != 0.0 {
        let scale = curve(DRIVE_SPEED_TORQUE_FACTOR_CURVE, v_long.abs());
        v_long += engine_throttle * h.throttle_accel * scale * dt;
    } else if real_brake > 0.0 {
        let dv = h.brake_accel * real_brake * dt;
        v_long = if v_long.abs() <= dv { 0.0 } else { v_long - dv * sign(v_long) };
    }

    // Turning scrub: a steered, gripping car loses forward speed (calibrated against the fixture).
    if controls.steer != 0.0 && v_long_before.abs() > 50.0 {
        let scrub = h.turn_scrub * v_long_before.abs() * omega.abs() * dt * (1.0 - 0.5 * car.handbrake_val);
        v_long = sign(v_long) * (v_long.abs() - scrub).max(0.0);
    }

    // Lateral grip: full grip cancels sideways velocity quickly; the handbrake cuts it to 0.1x
    // (`RLConst.h:483-487`, `Car.cpp:461-466`), so the car slides and spins (powerslide).
    let grip = h.grip_rate * (1.0 - (1.0 - h.handbrake_grip_factor) * car.handbrake_val);
    v_lat *= (-grip * dt).exp();

    // Rebuild velocity and clamp to the maximum car speed (`Car.cpp:188-191`).
    let mut vel = fwd * v_long + left * v_lat;
    vel.z = 0.0;
    let sp = vel.length();
    if sp > cfg.car_max_speed {
        vel *= cfg.car_max_speed / sp;
    }
    car.vel = vel;

    // On the flat floor the body stays upright; yaw about +Z is the whole orientation.
    car.rot = Quat::from_rotation_z(yaw);
    car.ang_vel = Vec3::new(0.0, 0.0, omega);
    car.pos += car.vel * dt;
}

/// Supersonic flag with the maintain window (`Car::_PostTickUpdate`, `Car.cpp:156-175`,
/// `RLConst.h:69-76`): once supersonic, it holds down to `SUPERSONIC_MAINTAIN_MIN_SPEED` for up to
/// `SUPERSONIC_MAINTAIN_MAX_TIME` seconds.
fn update_supersonic(car: &mut CarState, cfg: &MechanicsConfig, dt: f32) {
    let speed_sq = car.vel.length_squared();
    if car.is_supersonic && car.supersonic_time < SUPERSONIC_MAINTAIN_MAX_TIME {
        car.is_supersonic = speed_sq >= SUPERSONIC_MAINTAIN_MIN_SPEED * SUPERSONIC_MAINTAIN_MIN_SPEED;
    } else {
        car.is_supersonic = speed_sq >= cfg.supersonic_start_speed * cfg.supersonic_start_speed;
    }
    if car.is_supersonic {
        car.supersonic_time += dt;
    } else {
        car.supersonic_time = 0.0;
    }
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
