//! Task 6 tests: car hitboxes (Octane / Dominus) and car–ball contact mechanics.
//!
//! Hitbox numbers: RocketSim `Sim/Car/CarConfig/CarConfig.cpp:20-50` (true box = RocketSim's
//! `HITBOX_SIZES` minus Bullet's 2.5 uu margin) and public Rocket League hitbox data
//! (<https://rl.source.gs/hitboxes/>). Car–ball impulse: `Sim/Ball/Ball.cpp:237-291` and
//! `RLConst.h:28-35, 135-139, 496-503`.

use glam::{Quat, Vec3};
use rl_mechanics::consts::*;
use rl_mechanics::{
    collide_car_ball, BallHitTracker, BallState, CarHitbox, CarState, MechanicsConfig,
};

fn close(a: f32, b: f32, eps: f32) -> bool {
    (a - b).abs() <= eps
}

#[test]
fn hitbox_presets_match_published_rl_and_rocketsim_values() {
    // Octane: 118.01 x 84.20 x 36.16, forward 13.88, elevation 20.75 (rl.source.gs); RocketSim's
    // HITBOX_SIZES include the 2.5 uu Bullet margin: 120.507 x 86.6994 x 38.6591.
    let o = CarHitbox::octane();
    assert_eq!(o.name, "Octane");
    assert!(
        close(o.length, 118.007, 1e-3) && close(o.length + CAR_HITBOX_BULLET_MARGIN, 120.507, 1e-3)
    );
    assert!(
        close(o.width, 84.1994, 1e-3) && close(o.width + CAR_HITBOX_BULLET_MARGIN, 86.6994, 1e-3)
    );
    assert!(
        close(o.height, 36.1591, 1e-3) && close(o.height + CAR_HITBOX_BULLET_MARGIN, 38.6591, 1e-3)
    );
    assert!(close(o.forward_offset, 13.8757, 1e-4) && close(o.elevation, 20.755, 1e-4));
    assert_eq!((o.front_wheel_radius, o.back_wheel_radius), (12.5, 15.0));
    // Rounded public table values.
    assert!(
        close(o.length, 118.01, 0.01)
            && close(o.width, 84.20, 0.01)
            && close(o.height, 36.16, 0.01)
    );

    // Dominus: 127.93 x 83.28 x 31.30, forward 9, elevation 15.75; RocketSim: 130.427 x 85.7799 x 33.8.
    let d = CarHitbox::dominus();
    assert_eq!(d.name, "Dominus");
    assert!(
        close(d.length, 127.927, 1e-3) && close(d.length + CAR_HITBOX_BULLET_MARGIN, 130.427, 1e-3)
    );
    assert!(
        close(d.width, 83.2799, 1e-3) && close(d.width + CAR_HITBOX_BULLET_MARGIN, 85.7799, 1e-3)
    );
    assert!(close(d.height, 31.3, 1e-4) && close(d.height + CAR_HITBOX_BULLET_MARGIN, 33.8, 1e-3));
    assert_eq!((d.forward_offset, d.elevation), (9.0, 15.75));
    assert_eq!((d.front_wheel_radius, d.back_wheel_radius), (12.0, 13.5));

    // Dominus is longer/lower, Octane taller/wider and sits further forward.
    assert!(d.length > o.length && d.height < o.height && d.width < o.width);
    assert!(o.forward_offset > d.forward_offset && o.elevation > d.elevation);
}

#[test]
fn hitbox_center_and_corners_follow_car_pose() {
    let o = CarHitbox::octane();
    assert_eq!(o.half_extents(), Vec3::new(59.0035, 42.0997, 18.07955));
    let c = o.center(Vec3::ZERO, Quat::IDENTITY);
    assert!(close(c.x, 13.8757, 1e-4) && c.y == 0.0 && close(c.z, 20.755, 1e-4));

    // Axis-aligned box extents around the car origin at rest on the ground (identity).
    let corners = o.corners(Vec3::new(100.0, 200.0, 0.0), Quat::IDENTITY);
    let min_x = corners.iter().map(|p| p.x).fold(f32::MAX, f32::min);
    let max_x = corners.iter().map(|p| p.x).fold(f32::MIN, f32::max);
    let min_y = corners.iter().map(|p| p.y).fold(f32::MAX, f32::min);
    let max_y = corners.iter().map(|p| p.y).fold(f32::MIN, f32::max);
    let min_z = corners.iter().map(|p| p.z).fold(f32::MAX, f32::min);
    let max_z = corners.iter().map(|p| p.z).fold(f32::MIN, f32::max);
    assert!(close(max_x - min_x, o.length, 1e-3));
    assert!(close(max_y - min_y, o.width, 1e-3));
    assert!(close(max_z - min_z, o.height, 1e-3));
    assert!(close(min_x, 100.0 + 13.8757 - 59.0035, 1e-3));
    assert!(close(max_x, 100.0 + 13.8757 + 59.0035, 1e-3));
    assert!(close(min_z, 20.755 - 18.07955, 1e-3) && close(max_z, 20.755 + 18.07955, 1e-3));
    assert!(close(min_y, 200.0 - 42.0997, 1e-3) && close(max_y, 200.0 + 42.0997, 1e-3));

    // Yaw +90 deg: the box turns with the car (forward +X -> +Y).
    let rot = Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
    let c = o.center(Vec3::new(10.0, 0.0, 0.0), rot);
    assert!(close(c.x, 10.0, 1e-3) && close(c.y, 13.8757, 1e-3) && close(c.z, 20.755, 1e-3));
    let corners = o.corners(Vec3::ZERO, rot);
    let span_x = corners.iter().map(|p| p.x).fold(f32::MIN, f32::max)
        - corners.iter().map(|p| p.x).fold(f32::MAX, f32::min);
    let span_y = corners.iter().map(|p| p.y).fold(f32::MIN, f32::max)
        - corners.iter().map(|p| p.y).fold(f32::MAX, f32::min);
    assert!(
        close(span_x, o.width, 1e-3) && close(span_y, o.length, 1e-3),
        "rotated box: {span_x} x {span_y}"
    );

    // Local corners: 8 distinct points, symmetric about the local centre.
    let lc = o.local_corners();
    let mean = lc.iter().fold(Vec3::ZERO, |a, &b| a + b) / 8.0;
    assert!((mean - o.local_center()).length() < 1e-3);
}

#[test]
fn signed_distance_and_closest_point() {
    let d = CarHitbox::dominus();
    let pos = Vec3::new(50.0, -20.0, 10.0);
    let rot = Quat::from_rotation_z(0.7);
    let center = d.center(pos, rot);
    let up = rot * Vec3::Z;
    let fwd = rot * Vec3::X;
    // 12 uu above the top face.
    let top = center + up * (d.height * 0.5 + 12.0);
    assert!(close(d.signed_distance(pos, rot, top), 12.0, 1e-3));
    assert!((d.closest_point(pos, rot, top) - (center + up * (d.height * 0.5))).length() < 1e-3);
    // 7 uu in front of the front face.
    let front = center + fwd * (d.length * 0.5 + 7.0);
    assert!(close(d.signed_distance(pos, rot, front), 7.0, 1e-3));
    assert!((d.closest_point(pos, rot, front) - (center + fwd * (d.length * 0.5))).length() < 1e-3);
    // Inside, 3 uu from the front face: closest point of a box to an interior point is itself.
    let inside = center + fwd * (d.length * 0.5 - 3.0);
    assert!(close(d.signed_distance(pos, rot, inside), -3.0, 1e-3));
    assert!((d.closest_point(pos, rot, inside) - inside).length() < 1e-3);
    // Far corner region: distance to the corner point.
    let corner = center + (fwd + rot * Vec3::Y) * 100.0 + up * 100.0;
    let expected =
        (Vec3::new(d.length * 0.5, d.width * 0.5, d.height * 0.5) - Vec3::splat(100.0)).length();
    assert!(close(d.signed_distance(pos, rot, corner), expected, 1e-2));

    // A point inside the ball's reach of the surface is a contact, otherwise not.
    let out_radius = center + up * (d.height * 0.5 + 50.0);
    assert!(d.sphere_contact(pos, rot, out_radius, 91.25).is_some());
    let far = center + up * (d.height * 0.5 + 150.0);
    assert!(d.sphere_contact(pos, rot, far, 91.25).is_none());
}

#[test]
fn sphere_contact_normals_depth_and_point() {
    let o = CarHitbox::octane();
    let rot = Quat::from_rotation_z(0.4);
    let pos = Vec3::new(10.0, 20.0, 0.0);
    let center = o.center(pos, rot);
    let fwd = rot * Vec3::X;
    let up = rot * Vec3::Z;
    let lat = rot * Vec3::Y;
    let r = 91.25;

    // Ball resting on the roof, 10 uu sunk in.
    let top_z = o.height * 0.5;
    let c = o
        .sphere_contact(pos, rot, center + up * (top_z + r - 10.0), r)
        .expect("roof contact");
    assert!(
        (c.normal - up).length() < 1e-4,
        "roof normal {:?}",
        c.normal
    );
    assert!(close(c.depth, 10.0, 1e-3), "roof depth {}", c.depth);
    assert!((c.point - (center + up * top_z)).length() < 1e-3);
    // Touching exactly (distance == radius) still reports a zero-depth contact.
    let c = o
        .sphere_contact(pos, rot, center + up * (top_z + r), r)
        .expect("tangent contact");
    assert!(c.depth.abs() < 1e-3);

    // Ball against the nose.
    let c = o
        .sphere_contact(pos, rot, center + fwd * (o.length * 0.5 + r - 5.0), r)
        .expect("nose contact");
    assert!((c.normal - fwd).length() < 1e-4);
    assert!(close(c.depth, 5.0, 1e-3));

    // Ball against the side.
    let c = o
        .sphere_contact(pos, rot, center + lat * (o.width * 0.5 + r - 3.0), r)
        .expect("side contact");
    assert!((c.normal - lat).length() < 1e-4);
    assert!(close(c.depth, 3.0, 1e-3));

    // Diagonal contact: sphere near the top-front edge -> normal normalised, depth along it.
    let p = center + (fwd + up).normalize() * (r + 80.0);
    assert!(
        o.sphere_contact(pos, rot, p, r).is_none(),
        "edge outside radius"
    );
    let p = center + fwd * (o.length * 0.5 + 30.0) + up * (o.height * 0.5 + 30.0);
    let dist = (Vec3::new(30.0, 0.0, 30.0)).length();
    let c = o.sphere_contact(pos, rot, p, r).expect("edge contact");
    assert!(close(c.depth, r - dist, 1e-3));
    assert!(c.normal.dot(fwd) > 0.6 && c.normal.dot(up) > 0.6);

    // Sphere centre inside the box: pushed out through the nearest face.
    let c = o
        .sphere_contact(pos, rot, center, r)
        .expect("inside contact");
    assert!(
        (c.normal - up).length() < 1e-4,
        "nearest face is the roof (smallest half extent)"
    );
    assert!(close(c.depth, r + o.height * 0.5, 1e-3));

    let d = CarHitbox::dominus();
    let c = d
        .sphere_contact(
            Vec3::ZERO,
            Quat::IDENTITY,
            d.center(Vec3::ZERO, Quat::IDENTITY) + Vec3::new(d.length * 0.5 - 2.0, 1.0, 1.0),
            r,
        )
        .expect("inside front");
    assert!(
        (c.normal - Vec3::X).length() < 1e-4,
        "inside near the front face -> +X: {:?}",
        c.normal
    );
    assert!(close(c.depth, r + 2.0, 1e-3));
}

fn setup_front_hit(
    hitbox: &CarHitbox,
    car_speed: f32,
    ball_vel: Vec3,
) -> (CarState, BallState, MechanicsConfig) {
    let cfg = MechanicsConfig::default();
    let mut car = CarState::default();
    car.vel = Vec3::new(car_speed, 0.0, 0.0);
    // Ball centre 10 uu inside the nose, centred on the box height.
    let front_x = hitbox.forward_offset + hitbox.length * 0.5 + cfg.ball.radius - 10.0;
    let mut ball = BallState::default();
    ball.pos = Vec3::new(front_x, 0.0, hitbox.elevation);
    ball.vel = ball_vel;
    (car, ball, cfg)
}

#[test]
fn car_ball_contact_equalises_velocity_and_adds_rl_extra_impulse() {
    let hitbox = CarHitbox::octane();
    let (mut car, mut ball, cfg) = setup_front_hit(&hitbox, 1000.0, Vec3::ZERO);
    let mut tracker = BallHitTracker::default();

    let res =
        collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 0).expect("contact");
    assert!((res.normal - Vec3::X).length() < 1e-4);
    assert!(close(res.normal_speed, -1000.0, 1e-2));
    assert!(close(res.depth, 10.0, 1e-3));

    // Ball pushed out of the box: centre exactly at nose + radius.
    let nose_x = hitbox.forward_offset + hitbox.length * 0.5 + cfg.ball.radius;
    assert!(
        close(ball.pos.x, nose_x, 1e-2),
        "ball pushed out: {}",
        ball.pos.x
    );

    // Contact impulse (e = 0, masses 30 vs 180): both end at 1000 * 180/210 = 857.1428.
    let equalised = 1000.0 * CAR_MASS_BT / (CAR_MASS_BT + BALL_MASS_BT);
    assert!(close(car.vel.x, equalised, 0.05), "car vel {}", car.vel.x);

    // Extra hit impulse: rel speed 1000 -> curve factor 0.6222, hit dir ~ (0.9974, 0, 0.0723).
    let factor = rl_mechanics::curve(BALL_CAR_EXTRA_IMPULSE_FACTOR_CURVE, 1000.0);
    assert!(close(factor, 0.62222, 1e-4), "curve(1000) = {factor}");
    let extra = res.extra_hit_vel.expect("extra impulse");
    assert!(tracker.last_extra_impulse_tick == Some(0));
    assert!(
        close(extra.length(), 1000.0 * factor, 0.05),
        "extra length {}",
        extra.length()
    );
    assert!(
        close(extra.x, 1000.0 * factor * 0.99736, 0.5),
        "extra x {}",
        extra.x
    );
    assert!(
        close(extra.z, 1000.0 * factor * 0.07231, 0.5),
        "extra z {}",
        extra.z
    );
    assert!(extra.y.abs() < 1e-3);
    assert!(
        close(ball.vel.x, equalised + extra.x, 0.05),
        "ball vel x {}",
        ball.vel.x
    );
    assert!(close(ball.vel.z, extra.z, 0.05));
    assert!(
        ball.vel.x > car.vel.x * 1.6,
        "ball leaves faster than the car: {} vs {}",
        ball.vel.x,
        car.vel.x
    );

    // At most one extra impulse per two ticks (`Ball.cpp:254-255`).
    let before = ball.vel;
    let res = collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 1)
        .expect("tangent contact");
    assert!(
        res.extra_hit_vel.is_none(),
        "no extra impulse on the next tick"
    );
    assert_eq!(ball.vel, before, "ball velocity untouched while separating");
    let res =
        collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 2).expect("contact");
    assert!(
        res.extra_hit_vel.is_some(),
        "extra impulse allowed again two ticks later"
    );
    assert!(tracker.last_extra_impulse_tick == Some(2));
}

#[test]
fn car_ball_impulse_direction_and_speed_curve() {
    // Slow nudge: factor 0.65 plateau below 500 uu/s.
    let hitbox = CarHitbox::dominus();
    let (mut car, mut ball, cfg) = setup_front_hit(&hitbox, 300.0, Vec3::ZERO);
    let mut tracker = BallHitTracker::default();
    let res = collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 0).unwrap();
    let extra = res.extra_hit_vel.unwrap();
    assert!(
        close(extra.length(), 300.0 * 0.65, 0.5),
        "300 uu/s -> 0.65 factor: {extra:?}"
    );

    // Fast hit: factor falls along the curve 0.65 -> 0.55 @2300 -> 0.30 @4600.
    let (mut car, mut ball, cfg) = setup_front_hit(&hitbox, 2300.0, Vec3::ZERO);
    let mut tracker = BallHitTracker::default();
    let res = collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 0).unwrap();
    let extra = res.extra_hit_vel.unwrap();
    assert!(
        close(extra.length(), 2300.0 * 0.55, 1.5),
        "2300 uu/s -> 0.55 factor: {extra:?}"
    );
    // Hit direction is pulled toward the car's forward axis (+X) rather than pure radial.
    assert!(extra.x > extra.length() * 0.9, "mostly forward: {extra:?}");

    // Relative speed cap 4600: a 6000 uu/s hit behaves like 4600.
    let (mut car, mut ball, cfg) = setup_front_hit(&hitbox, 6000.0, Vec3::ZERO);
    let mut tracker = BallHitTracker::default();
    let res = collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 0).unwrap();
    let extra = res.extra_hit_vel.unwrap();
    assert!(
        extra.length() <= 4600.0 * 0.30 + 1.0,
        "capped relative speed: {extra:?}"
    );
    assert!(
        ball.vel.length() <= cfg.ball_max_speed + 1e-2,
        "ball speed clamp: {}",
        ball.vel.length()
    );

    // Side hit: ball overlapping the right (+Y) side of a still car; the ball is pushed +Y, the
    // car is nudged -Y, and the extra impulse points mostly toward the hit side.
    let mut car = CarState::default();
    let mut ball = BallState::default();
    ball.pos = Vec3::new(
        hitbox.forward_offset,
        hitbox.width * 0.5 + cfg.ball.radius - 8.0,
        hitbox.elevation,
    );
    ball.vel = Vec3::new(0.0, -800.0, 0.0);
    let mut tracker = BallHitTracker::default();
    let res = collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 0).unwrap();
    assert!(res.normal.y > 0.99, "side normal +Y: {:?}", res.normal);
    let extra = res.extra_hit_vel.unwrap();
    assert!(
        extra.y > 400.0 && extra.y > extra.x.abs(),
        "extra impulse toward +Y: {extra:?}"
    );
    assert!(car.vel.y < 0.0, "car pushed the other way: {:?}", car.vel);

    // Ball dropped on the roof: the contact removes the downward speed and the extra impulse
    // pops it upward (and slightly forward).
    let mut car = CarState::default();
    let mut ball = BallState::default();
    let top = hitbox.elevation + hitbox.height * 0.5;
    ball.pos = Vec3::new(hitbox.forward_offset, 0.0, top + cfg.ball.radius - 6.0);
    ball.vel = Vec3::new(0.0, 0.0, -500.0);
    let mut tracker = BallHitTracker::default();
    let res = collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 0).unwrap();
    assert!(res.normal.z > 0.999, "roof normal +Z: {:?}", res.normal);
    let extra = res.extra_hit_vel.unwrap();
    assert!(ball.vel.z > 200.0, "ball popped up: {}", ball.vel.z);
    assert!(extra.z > extra.x.abs(), "mostly vertical pop: {extra:?}");
    assert!(extra.x > 0.0, "pulled slightly forward (+X): {extra:?}");
}

#[test]
fn car_ball_ignores_distant_ball_and_respects_rotation() {
    let hitbox = CarHitbox::octane();
    let cfg = MechanicsConfig::default();
    let mut tracker = BallHitTracker::default();
    let mut car = CarState::default();
    let mut ball = BallState {
        pos: Vec3::new(0.0, 500.0, 500.0),
        vel: Vec3::new(10.0, 0.0, -20.0),
        ang_vel: Vec3::new(1.0, 2.0, 3.0),
    };
    let car_before = car.clone();
    let ball_before = ball.clone();
    assert!(collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 0).is_none());
    assert_eq!(car, car_before);
    assert_eq!(ball, ball_before);
    assert_eq!(tracker.last_extra_impulse_tick, None);

    // Yaw the car 90 degrees so its nose points along +Y: a ball in front is at +Y.
    let mut car = CarState::default();
    car.rot = Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
    car.vel = Vec3::new(0.0, 800.0, 0.0);
    let front_y = hitbox.forward_offset + hitbox.length * 0.5 + cfg.ball.radius - 5.0;
    let mut ball = BallState::default();
    ball.pos = Vec3::new(0.0, front_y, hitbox.elevation);
    let res = collide_car_ball(&mut car, &mut ball, &hitbox, &cfg, &mut tracker, 0)
        .expect("front contact after yaw");
    assert!(
        (res.normal - Vec3::Y).length() < 1e-3,
        "normal follows the rotated nose: {:?}",
        res.normal
    );
    let extra = res.extra_hit_vel.unwrap();
    assert!(
        extra.y > 400.0 && extra.y > extra.x.abs(),
        "extra hit follows +Y: {extra:?}"
    );
    assert!(
        ball.vel.y > car.vel.y,
        "ball thrown forward: {:?} vs {:?}",
        ball.vel,
        car.vel
    );
}
