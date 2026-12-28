//! Task 8 tests: Rocket League flip resets via all-four-wheels ball contact.

use glam::Vec3;
use rl_mechanics::{
    collide_car_ball, step_car_with, BallHitTracker, BallState, CarHitbox, CarState, MechanicsConfig,
    CarControls, FlatFloor,
};

#[test]
fn all_four_wheels_touching_rearms_flip() {
    let hitbox = CarHitbox::octane();
    let cfg = MechanicsConfig::default();
    let mut car = CarState::default();
    car.is_on_ground = false;
    car.pos = Vec3::ZERO;
    let mut ball = BallState::default();
    ball.pos = Vec3::new(8.75, 0.0, 20.755);
    let mut tracker = BallHitTracker::default();

    let res = collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 0)
        .expect("contact");
    assert!(res.flip_reset);

    // Re-armed state.
    assert!(!car.has_jumped);
    assert!(!car.has_double_jumped);
    assert!(!car.has_flipped);
    assert!(!car.is_flipping);
    assert!(!car.is_jumping);
    assert_eq!(car.flip_time, 0.0);
    assert_eq!(car.jump_time, 0.0);
    assert_eq!(car.air_time_since_jump, 0.0);
    assert!(!car.is_on_ground);

    // A fresh flip is possible again.
    let mut controls = CarControls::default();
    controls.jump = true;
    controls.yaw = 1.0;
    controls.pitch = -1.0;
    step_car_with(&mut car, &controls, &cfg, &FlatFloor, cfg.tick_dt());
    assert!(car.has_flipped, "expected a dodge after re-arm");
}

#[test]
fn used_jump_and_flip_can_flip_again_after_reset() {
    let hitbox = CarHitbox::octane();
    let cfg = MechanicsConfig::default();
    let mut car = CarState::default();
    car.is_on_ground = false;
    car.has_jumped = true;
    car.has_double_jumped = true;
    car.has_flipped = true;
    car.is_flipping = false;
    car.flip_time = 1.0;
    car.jump_time = 1.0;
    car.air_time_since_jump = 0.5;
    car.pos = Vec3::ZERO;
    let mut ball = BallState::default();
    ball.pos = Vec3::new(8.75, 0.0, 20.755);
    let mut tracker = BallHitTracker::default();

    let res = collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 0)
        .expect("contact");
    assert!(res.flip_reset);
    assert!(!car.has_jumped && !car.has_double_jumped && !car.has_flipped);

    let mut controls = CarControls::default();
    controls.jump = true;
    controls.yaw = 1.0;
    controls.pitch = -1.0;
    step_car_with(&mut car, &controls, &cfg, &FlatFloor, cfg.tick_dt());
    assert!(car.has_flipped);
}

#[test]
fn only_two_wheels_touching_does_not_reset() {
    let hitbox = CarHitbox::octane();
    let cfg = MechanicsConfig::default();
    let mut car = CarState::default();
    car.is_on_ground = false;
    car.pos = Vec3::ZERO;
    let mut ball = BallState::default();
    // Far forward: only the front wheels are within reach.
    ball.pos = Vec3::new(100.0, 0.0, 20.755);
    let before = car.clone();
    let mut tracker = BallHitTracker::default();

    let res = collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 0);
    // Either no contact at all, or a hit without a flip reset.
    match res {
        None => {}
        Some(r) => assert!(!r.flip_reset, "unexpected flip reset"),
    }
    // State unchanged (no reset).
    assert_eq!(car.has_jumped, before.has_jumped);
    assert_eq!(car.has_flipped, before.has_flipped);
}

#[test]
fn on_ground_touching_wheels_does_not_reset() {
    let hitbox = CarHitbox::octane();
    let cfg = MechanicsConfig::default();
    let mut car = CarState::default(); // is_on_ground = true
    car.pos = Vec3::ZERO;
    let mut ball = BallState::default();
    ball.pos = Vec3::new(8.75, 0.0, 20.755);
    let mut tracker = BallHitTracker::default();

    let res = collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 0)
        .expect("contact");
    assert!(!res.flip_reset);
    assert!(car.is_on_ground);
}

#[test]
fn second_reset_after_using_flip_works() {
    let hitbox = CarHitbox::octane();
    let cfg = MechanicsConfig::default();

    // First reset + flip.
    let mut car = CarState::default();
    car.is_on_ground = false;
    car.pos = Vec3::ZERO;
    let mut ball = BallState::default();
    ball.pos = Vec3::new(8.75, 0.0, 20.755);
    let mut tracker = BallHitTracker::default();
    let res = collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 0).unwrap();
    assert!(res.flip_reset);

    let mut controls = CarControls::default();
    controls.jump = true;
    controls.yaw = 1.0;
    controls.pitch = -1.0;
    step_car_with(&mut car, &controls, &cfg, &FlatFloor, cfg.tick_dt());
    assert!(car.has_flipped);

    // Second attempt: airborne again, touch ball -> reset again.
    car.is_on_ground = false;
    car.pos = Vec3::ZERO;
    let mut ball = BallState::default();
    ball.pos = Vec3::new(8.75, 0.0, 20.755);
    let res = collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 5).unwrap();
    assert!(res.flip_reset);
    assert!(!car.has_flipped);
}