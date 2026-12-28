//! Boost + thrust reference tests.
//!
//! Task 1 numbers were closed-form from the stock constants; since Task 2 the car on the ground
//! uses the full Rocket League ground handling (boost also forces full throttle, RocketSim
//! `Car.cpp:373-375`), so the ground-boost expectations here follow the RocketSim fixture
//! (`tests/fixtures/task2_octane.csv`, scenario `throttle_boost`). Word-for-word trajectory
//! comparison against the fixture is in `car_ground_reference.rs`.

use glam::{Quat, Vec3};
use rl_mechanics::{
    consts, step_boost, step_car, BoostConfig, CarControls, CarState, MechanicsConfig,
};

fn full_tank_ground_car() -> CarState {
    let mut car = CarState {
        is_on_ground: true,
        ..CarState::default()
    };
    car.boost.amount = consts::BOOST_MAX;
    car
}

fn assert_close(actual: f32, expected: f32, tol: f32, what: &str) {
    assert!(
        (actual - expected).abs() <= tol,
        "{what}: got {actual}, expected {expected} ± {tol}"
    );
}

#[test]
fn boost_for_2s_drains_tank_and_hits_top_speed() {
    let cfg = MechanicsConfig::default();
    let dt = cfg.tick_dt();
    let mut car = full_tank_ground_car();
    let controls = CarControls::boost_only();

    for _ in 0..cfg.ticks(2.0) {
        step_car(&mut car, &controls, &cfg, dt);
    }

    // BOOST_MAX = 100 (RLConst.h:56), BOOST_USED_PER_SECOND = 100/3 (RLConst.h:57)
    assert_close(car.boost.amount, 100.0 - (100.0 / 3.0) * 2.0, 1e-3, "boost after 2 s");
    // Boost also forces full throttle (Car.cpp:373-375); RocketSim fixture @2.0 s: 2300.0 uu/s.
    assert_close(car.forward_speed(), 2300.0, 1.0, "ground boost speed after 2 s");
    assert!(car.boost.is_boosting);
    assert!(car.is_supersonic, "2300 uu/s > 2200 uu/s supersonic threshold (RLConst.h:69)");
    assert!(car.pos.x > 0.0, "car should have moved forward along +X");
    assert_close(car.vel.y, 0.0, 1e-4, "no lateral velocity");
    assert_close(car.vel.z, 0.0, 1e-6, "no vertical velocity on the ground");
}

#[test]
fn full_tank_lasts_three_seconds_then_boost_cuts_off() {
    let cfg = MechanicsConfig::default();
    let dt = cfg.tick_dt();
    let mut car = full_tank_ground_car();
    let controls = CarControls::boost_only();

    // 3.0 s of boost drains a full tank (RLConst.h:57: BOOST_MAX / 3 per second).
    for _ in 0..cfg.ticks(3.0) {
        step_car(&mut car, &controls, &cfg, dt);
    }
    assert_close(car.boost.amount, 0.0, 1e-4, "boost empty after 3 s");
    assert!(car.boost.is_boosting, "boost is still applied on the tick it empties (Car.cpp:502)");
    assert_close(car.forward_speed(), 2300.0, 1.0, "speed capped at CAR_MAX_SPEED (RLConst.h:53)");
    assert!(car.is_supersonic);

    // The next tick has no boost left: the throttle is released, so the car starts coasting
    // (COASTING_BRAKE_FACTOR 0.15, RLConst.h:88).
    step_car(&mut car, &controls, &cfg, dt);
    assert!(!car.boost.is_boosting);
    assert_close(car.boost.amount, 0.0, 1e-4, "boost stays empty");
    let coast_drop = 0.15 * consts::BRAKE_ACCEL * dt;
    assert_close(car.forward_speed(), 2300.0 - coast_drop, 6.0, "coasting after boost ends");
}

#[test]
fn air_boost_uses_air_acceleration() {
    let mut cfg = MechanicsConfig::default();
    cfg.gravity = Vec3::ZERO; // isolate the boost thrust from the Task 3 placeholder gravity
    let dt = cfg.tick_dt();
    let mut car = full_tank_ground_car();
    car.is_on_ground = false;
    car.pos.z = 500.0; // airborne above the flat floor
    let controls = CarControls::boost_only();
    for _ in 0..cfg.ticks(2.0) {
        step_car(&mut car, &controls, &cfg, dt);
    }
    // BOOST_ACCEL_AIR = 3175/3 uu/s² (RLConst.h:60); airborne there is no engine force (Task 3 adds air control).
    assert_close(car.forward_speed(), 3175.0 / 3.0 * 2.0, 0.5, "air boost speed after 2 s");
}

#[test]
fn boost_follows_car_orientation() {
    let cfg = MechanicsConfig::default();
    let dt = cfg.tick_dt();
    let mut car = full_tank_ground_car();
    // Face world +Y (rotate +X onto +Y: +90° about Z).
    car.rot = Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
    let controls = CarControls::boost_only();
    for _ in 0..cfg.ticks(2.0) {
        step_car(&mut car, &controls, &cfg, dt);
    }
    assert_close(car.vel.x, 0.0, 1e-2, "no thrust along world X");
    assert_close(car.vel.y, 2300.0, 2.0, "thrust along car forward (+Y), capped at CAR_MAX_SPEED");
    assert!(car.pos.y > 0.0);
    assert_close(car.pos.x, 0.0, 1e-2, "no sideways drift");
}

#[test]
fn boost_min_time_keeps_thrust_after_release() {
    // Car.cpp:506: a press stays active for at least BOOST_MIN_TIME (0.1 s, RLConst.h:58).
    let bcfg = BoostConfig::default();
    let dt = 1.0 / 120.0;
    let mut boost = rl_mechanics::BoostState::full();

    // Press for 2 ticks, then release.
    assert!(step_boost(&mut boost, true, &bcfg, dt));
    assert!(step_boost(&mut boost, true, &bcfg, dt));
    let mut on_ticks = 2u32;
    for _ in 0..40 {
        let on = step_boost(&mut boost, false, &bcfg, dt);
        if !on {
            break;
        }
        on_ticks += 1;
    }
    assert_eq!(on_ticks, 12, "boost stays on for BOOST_MIN_TIME = 0.1 s = 12 ticks at 120 Hz");
    assert!(!boost.is_boosting);
    assert_close(boost.boosting_time, 0.0, 1e-6, "boosting_time resets when boost stops");

    // A tap in the full car: RocketSim fixture `tap_boost` @0.5 s → boost 96.667, car at rest ~12.8 uu ahead.
    let cfg = MechanicsConfig::default();
    let mut car = CarState { is_on_ground: true, ..CarState::default() };
    car.boost.amount = 100.0;
    let mut tap = CarControls::boost_only();
    for tick in 0..60 {
        tap.boost = tick < 2;
        step_car(&mut car, &tap, &cfg, dt);
    }
    assert_close(car.boost.amount, 100.0 - 0.1 * (100.0 / 3.0), 0.05, "tap boost spent 0.1 s of boost");
    assert!(!car.boost.is_boosting);
    assert_close(car.pos.x, 12.8, 2.0, "tap-boost roll-out distance (fixture tap_boost)");
    assert_close(car.forward_speed(), 0.0, 2.0, "coast brake brings the car to rest");
}

#[test]
fn boost_recharge_mutator_waits_for_delay() {
    let mut bcfg = BoostConfig::default();
    bcfg.recharge_enabled = true; // MutatorConfig.h:65
    let dt = 1.0 / 120.0;
    let mut boost = rl_mechanics::BoostState::with_amount(0.0);

    // 0.5 s after the last boost: recharge only applies once RECHARGE_BOOST_DELAY (0.25 s) passed.
    for _ in 0..60 {
        step_boost(&mut boost, false, &bcfg, dt);
    }
    // Expected: about (0.5 - 0.25) s * 10/s = 2.5 boost.
    assert!(boost.amount > 2.0 && boost.amount <= 2.6, "recharged amount {}", boost.amount);
    assert_close(boost.amount, 10.0 * 0.25, 0.15, "recharge after delay");
}

#[test]
fn config_override_changes_behavior_without_code_changes() {
    let mut cfg = MechanicsConfig::default();
    cfg.boost.used_per_second = 50.0;
    cfg.boost.accel_ground = 500.0;
    cfg.handling.throttle_accel = 0.0; // isolate the boost thrust from the engine
    cfg.tick_rate = 60.0;

    let dt = cfg.tick_dt();
    let mut car = full_tank_ground_car();
    let controls = CarControls::boost_only();
    for _ in 0..cfg.ticks(2.0) {
        step_car(&mut car, &controls, &cfg, dt);
    }
    assert_eq!(cfg.ticks(2.0), 120, "60 Hz * 2 s");
    assert_close(car.boost.amount, 0.0, 1e-4, "50/s drains 100 in 2 s");
    assert_close(car.forward_speed(), 500.0 * 2.0, 1e-2, "overridden boost accel");
    assert!(!car.is_supersonic, "1000 uu/s stays subsonic");
}

#[test]
fn simulation_is_deterministic() {
    let cfg = MechanicsConfig::default();
    let dt = cfg.tick_dt();
    let run = || {
        let mut car = full_tank_ground_car();
        let controls = CarControls { boost: true, throttle: 1.0, steer: 0.3, ..Default::default() };
        for _ in 0..240 {
            step_car(&mut car, &controls, &cfg, dt);
        }
        (car.pos, car.vel, car.boost.amount.to_bits(), car.is_supersonic, car.rot)
    };
    let a = run();
    let b = run();
    assert_eq!(a.2, b.2, "boost bits identical");
    assert_eq!(a.3, b.3, "supersonic flag identical");
    assert_eq!(a.0.to_array().map(f32::to_bits), b.0.to_array().map(f32::to_bits));
    assert_eq!(a.1.to_array().map(f32::to_bits), b.1.to_array().map(f32::to_bits));
    assert_eq!(a.4.to_array().map(f32::to_bits), b.4.to_array().map(f32::to_bits));
}

#[test]
fn default_config_matches_cited_stock_constants() {
    let cfg = MechanicsConfig::default();
    assert_eq!(cfg.tick_rate, 120.0); // Arena.h:111
    assert_eq!(cfg.gravity, Vec3::new(0.0, 0.0, -650.0)); // RLConst.h:12
    assert_eq!(cfg.car_max_speed, 2300.0); // RLConst.h:53
    assert_eq!(cfg.ball_max_speed, 6000.0); // RLConst.h:54
    assert_eq!(cfg.boost.max, 100.0); // RLConst.h:56
    assert_eq!(cfg.boost.used_per_second, 100.0 / 3.0); // RLConst.h:57
    assert_eq!(cfg.boost.min_time, 0.1); // RLConst.h:58
    assert_eq!(cfg.boost.accel_ground, 2975.0 / 3.0); // RLConst.h:59
    assert_eq!(cfg.boost.accel_air, 3175.0 / 3.0); // RLConst.h:60
    assert_eq!(cfg.boost.spawn_amount, 100.0 / 3.0); // RLConst.h:61
    assert_eq!(cfg.boost.recharge_per_second, 10.0); // RLConst.h:63
    assert_eq!(cfg.boost.recharge_delay, 0.25); // RLConst.h:64
    assert_eq!(cfg.supersonic_start_speed, 2200.0); // RLConst.h:69
    assert!(!cfg.boost.recharge_enabled); // MutatorConfig.h:65
    assert_eq!(CarState::default().boost.amount, 100.0 / 3.0); // spawn boost, RLConst.h:61
    // Task 2 handling constants
    assert_eq!(cfg.handling.throttle_accel, 1600.0); // derived from RLConst.h:84
    assert_eq!(cfg.handling.brake_accel, 3500.0); // derived from RLConst.h:85
    assert_eq!(cfg.handling.wheelbase, 85.0); // Octane, CarConfig.cpp:63,74
    assert_eq!(cfg.handling.handbrake_grip_factor, 0.1); // RLConst.h:483-487
    assert_eq!(consts::CAR_MAX_ANG_SPEED, 5.5); // RLConst.h:66
}
