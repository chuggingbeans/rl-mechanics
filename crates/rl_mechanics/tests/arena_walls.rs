use glam::Vec3;
use rl_mechanics::{
    step_ball_with, step_car_with, try_stick_to_wall, BallState, CarControls, CarState,
    CollisionWorld, MechanicsConfig, PlaneWorld, RayHit, SoccarArena, SphereHit, BoostPadKind,
    WALL_STICK_MIN_SPEED,
};

#[test]
fn arena_raycast_down_hits_floor() {
    let arena = SoccarArena::standard();
    for (x, y) in [(0.0, 0.0), (1000.0, -500.0), (-2000.0, 3000.0), (5000.0, 4000.0)] {
        let hit = arena.raycast(Vec3::new(x, y, 500.0), Vec3::NEG_Z, 1000.0).expect("floor hit");
        assert!((hit.point.z).abs() < 1e-3, "z={}", hit.point.z);
        assert_eq!(hit.normal, Vec3::Z);
    }
    let hit = arena.raycast(Vec3::new(0.0, 0.0, 3000.0), Vec3::NEG_Z, 1000.0);
    assert!(hit.is_none());
}

#[test]
fn arena_ball_bounces_floor_like_flat_floor() {
    let c = MechanicsConfig::default();
    let dt = c.tick_dt();
    let arena = SoccarArena::standard();
    let mut a = BallState { pos: Vec3::new(0.0, 0.0, 500.0), vel: Vec3::new(100.0, 50.0, 0.0), ang_vel: Vec3::ZERO };
    let mut b = a;
    for _ in 0..240 {
        step_ball_with(&mut a, &c, &arena, dt);
        step_ball_with(&mut b, &c, &rl_mechanics::FlatFloor, dt);
    }
    assert!((a.pos - b.pos).length() < 1e-2, "pos {:?} vs {:?}", a.pos, b.pos);
    assert!((a.vel - b.vel).length() < 1e-2, "vel {:?} vs {:?}", a.vel, b.vel);
}

#[test]
fn arena_ball_bounces_end_wall_outside_goal() {
    let c = MechanicsConfig::default();
    let dt = c.tick_dt();
    let r = c.ball.radius;
    let arena = SoccarArena::standard();
    let mut ball = BallState { pos: Vec3::new(4000.0, 2500.0, 500.0), vel: Vec3::new(1200.0, 0.0, 0.0), ang_vel: Vec3::ZERO };
    let mut max_x = f32::MIN;
    let mut bounced = false;
    for _ in 0..200 {
        let vx_before = ball.vel.x;
        step_ball_with(&mut ball, &c, &arena, dt);
        max_x = max_x.max(ball.pos.x);
        if vx_before > 0.0 && ball.vel.x < 0.0 {
            bounced = true;
        }
    }
    assert!(max_x <= 5120.0 - r + 0.1, "max_x={max_x}");
    assert!(bounced, "ball should bounce off end wall");
    assert!(ball.vel.x < 0.0);
    // restitution ~0.6: rebound speed roughly 0.6 * approach
    assert!(ball.vel.x > -1200.0 && ball.vel.x < -500.0, "restitution ~0.6: {}", ball.vel.x);
}

#[test]
fn arena_ball_bounces_side_wall_and_ceiling() {
    let c = MechanicsConfig::default();
    let dt = c.tick_dt();
    let r = c.ball.radius;
    let arena = SoccarArena::standard();
    // side wall
    let mut ball = BallState { pos: Vec3::new(0.0, 3000.0, 500.0), vel: Vec3::new(0.0, 1200.0, 0.0), ang_vel: Vec3::ZERO };
    let mut max_y = f32::MIN;
    let mut bounced_side = false;
    for _ in 0..200 {
        let vy_before = ball.vel.y;
        step_ball_with(&mut ball, &c, &arena, dt);
        max_y = max_y.max(ball.pos.y);
        if vy_before > 0.0 && ball.vel.y < 0.0 { bounced_side = true; }
    }
    assert!(max_y <= 4096.0 - r + 0.1, "max_y={max_y}");
    assert!(bounced_side, "side wall bounce");
    // ceiling
    let mut ball = BallState { pos: Vec3::new(0.0, 0.0, r), vel: Vec3::new(0.0, 0.0, 900.0), ang_vel: Vec3::ZERO };
    let mut max_z = ball.pos.z;
    let mut bounced_ceil = false;
    for _ in 0..200 {
        let vz_before = ball.vel.z;
        step_ball_with(&mut ball, &c, &arena, dt);
        max_z = max_z.max(ball.pos.z);
        if vz_before > 0.0 && ball.vel.z < 0.0 { bounced_ceil = true; }
    }
    assert!(max_z <= 2044.0 - r + 0.1, "max_z={max_z}");
    assert!(bounced_ceil, "ceiling bounce");
}

#[test]
fn arena_goal_back_wall() {
    let c = MechanicsConfig::default();
    let dt = c.tick_dt();
    let r = c.ball.radius;
    let arena = SoccarArena::standard();
    let mut ball = BallState { pos: Vec3::new(5000.0, 0.0, 300.0), vel: Vec3::new(1200.0, 0.0, 0.0), ang_vel: Vec3::ZERO };
    let mut crossed = false;
    let mut hit_back = false;
    for _ in 0..200 {
        step_ball_with(&mut ball, &c, &arena, dt);
        if ball.pos.x > 5120.0 { crossed = true; }
        if ball.vel.x < -100.0 && ball.pos.x > 5500.0 { hit_back = true; }
    }
    assert!(crossed, "crossed goal line");
    assert!(hit_back, "hit back wall");
    assert!(ball.pos.x <= 6000.0 - r + 0.1);
}

#[test]
fn arena_pads_counts_symmetry() {
    let arena = SoccarArena::standard();
    let pads = arena.pads();
    let big = pads.iter().filter(|(_, k)| *k == BoostPadKind::Big).count();
    let small = pads.iter().filter(|(_, k)| *k == BoostPadKind::Small).count();
    assert_eq!(big, 6);
    assert_eq!(small, 28);
    for (p, _) in &pads {
        let opp = Vec3::new(-p.x, -p.y, p.z);
        assert!(pads.iter().any(|(q, _)| (q - opp).length() < 1e-3), "missing opposite for {:?}", p);
    }
    for (p, _) in &pads {
        assert!(p.x.abs() <= 5120.0 + 1e-3 && p.y.abs() <= 4096.0 + 1e-3);
        assert!((p.z).abs() < 1e-3);
    }
}

#[test]
fn arena_pads_spacing_and_inset() {
    let arena = SoccarArena::standard();
    let pads = arena.pads();
    for (p, _) in &pads {
        assert!(p.x.abs() <= 4820.0, "x too close to wall: {:?}", p);
        assert!(p.y.abs() <= 3796.0, "y too close to wall: {:?}", p);
    }
    for i in 0..pads.len() {
        for j in i + 1..pads.len() {
            let d = (pads[i].0 - pads[j].0).length();
            assert!(d >= 200.0 - 1e-3, "pads too close: {:?} {:?} d={}", pads[i].0, pads[j].0, d);
        }
    }
    // no small pad coincides with a big pad
    let bigs: Vec<Vec3> = pads.iter().filter(|(_, k)| *k == BoostPadKind::Big).map(|(p, _)| *p).collect();
    for (p, k) in &pads {
        if *k == BoostPadKind::Small {
            for b in &bigs {
                assert!((*p - *b).length() > 1e-3, "small on big: {:?}", p);
            }
        }
    }
}

#[test]
fn arena_car_drive_jump() {
    let c = MechanicsConfig::default();
    let dt = c.tick_dt();
    let arena = SoccarArena::standard();
    let mut car = CarState { pos: Vec3::new(0.0, 0.0, 0.0), is_on_ground: true, ..Default::default() };
    let throttle = CarControls { throttle: 1.0, ..Default::default() };
    for _ in 0..60 { step_car_with(&mut car, &throttle, &c, &arena, dt); assert!(car.is_on_ground); }
    step_car_with(&mut car, &CarControls { jump: true, ..Default::default() }, &c, &arena, dt);
    assert!(!car.is_on_ground);
    for _ in 0..400 {
        step_car_with(&mut car, &CarControls::default(), &c, &arena, dt);
        if car.is_on_ground { break; }
    }
    assert!(car.is_on_ground);
}

#[test]
fn arena_car_sticks_side_wall() {
    let c = MechanicsConfig::default();
    let dt = c.tick_dt();
    let arena = SoccarArena::standard();
    let hw = SoccarArena::FIELD_HALF_WIDTH;
    let up = Vec3::NEG_Y;
    let mut car = CarState { pos: Vec3::new(0.0, hw, 0.0), vel: Vec3::new(0.0, 1600.0, 0.0), is_on_ground: true, ..Default::default() };
    assert!(try_stick_to_wall(&mut car, Vec3::NEG_Y, &c));
    car.vel = Vec3::new(0.0, 0.0, 1200.0);
    let start_z = car.pos.z;
    for _ in 0..(c.ticks(1.0) as usize) {
        step_car_with(&mut car, &CarControls { throttle: 1.0, ..Default::default() }, &c, &arena, dt);
        assert!(car.is_on_ground, "stays grounded");
        assert!((car.up() - up).length() < 1e-3, "up stays wall normal");
    }
    assert!(car.pos.z > start_z, "height increased");
}

#[test]
fn wall_stick_basic() {
    let c = MechanicsConfig::default();
    let mut car = CarState { pos: Vec3::ZERO, vel: Vec3::new(0.0, 1600.0, 0.0), is_on_ground: true, ..Default::default() };
    let stuck = try_stick_to_wall(&mut car, Vec3::NEG_Y, &c);
    assert!(stuck);
    assert!(car.is_on_ground);
    assert!((car.up() - Vec3::NEG_Y).length() < 1e-3);
    assert!((car.forward() - Vec3::Z).length() < 1e-3);
    // slow approach does not stick
    let mut car2 = CarState { pos: Vec3::ZERO, vel: Vec3::new(0.0, 200.0, 0.0), is_on_ground: true, ..Default::default() };
    assert!(!try_stick_to_wall(&mut car2, Vec3::NEG_Y, &c));
    // ceiling normal does not stick
    let mut car3 = CarState { pos: Vec3::ZERO, vel: Vec3::new(0.0, 0.0, -1600.0), is_on_ground: true, ..Default::default() };
    assert!(!try_stick_to_wall(&mut car3, Vec3::new(0.0, 0.0, -1.0), &c));
    // airborne car does not stick
    let mut car4 = CarState { pos: Vec3::ZERO, vel: Vec3::new(0.0, 1600.0, 0.0), is_on_ground: false, ..Default::default() };
    assert!(!try_stick_to_wall(&mut car4, Vec3::NEG_Y, &c));
}

struct CurvedWorld;
impl CollisionWorld for CurvedWorld {
    fn raycast(&self, origin: Vec3, direction: Vec3, max_distance: f32) -> Option<RayHit> {
        let dir = direction.normalize_or_zero();
        if dir == Vec3::ZERO { return None; }
        let r = 1000.0f32;
        let mut best: Option<RayHit> = None;
        if dir.z < -1e-6 {
            let t = -origin.z / dir.z;
            if t >= 0.0 && t <= max_distance {
                let p = origin + dir * t;
                if p.x <= r + 1e-3 {
                    let cand = RayHit { distance: t, point: p, normal: Vec3::Z };
                    if best.map_or(true, |b| t < b.distance) { best = Some(cand); }
                }
            }
        }
        let a = dir.x * dir.x + dir.z * dir.z;
        if a > 1e-12 {
            let b = 2.0 * (origin.x * dir.x + (origin.z - r) * dir.z);
            let c = origin.x * origin.x + (origin.z - r) * (origin.z - r) - r * r;
            let disc = b * b - 4.0 * a * c;
            if disc >= 0.0 {
                let sq = disc.sqrt();
                for &t in &[(-b - sq) / (2.0 * a), (-b + sq) / (2.0 * a)] {
                    if t < 0.0 || t > max_distance { continue; }
                    let p = origin + dir * t;
                    if p.x < -1e-3 || p.x > r + 1e-3 || p.z < -1e-3 || p.z > r + 1e-3 { continue; }
                    let normal = Vec3::new(-p.x, 0.0, r - p.z).normalize_or_zero();
                    if normal == Vec3::ZERO { continue; }
                    let cand = RayHit { distance: t, point: p, normal };
                    if best.map_or(true, |b| t < b.distance - 1e-9) { best = Some(cand); }
                }
            }
        }
        if dir.x.abs() > 1e-6 {
            let t = (r - origin.x) / dir.x;
            if t >= 0.0 && t <= max_distance {
                let p = origin + dir * t;
                if p.z >= r - 1e-3 && p.z <= 5000.0 {
                    let cand = RayHit { distance: t, point: p, normal: Vec3::NEG_X };
                    if best.map_or(true, |b| t < b.distance - 1e-9) { best = Some(cand); }
                }
            }
        }
        best
    }
    fn sweep_sphere(&self, _from: Vec3, _to: Vec3, _radius: f32) -> Option<SphereHit> { None }
}

#[test]
fn wall_driving_curved_ramp() {
    let c = MechanicsConfig::default();
    let dt = c.tick_dt();
    let world = CurvedWorld;
    let mut car = CarState { pos: Vec3::new(-50.0, 0.0, 0.0), is_on_ground: true, ..Default::default() };
    car.boost.amount = 100.0;
    let ctrl = CarControls { throttle: 1.0, boost: true, ..Default::default() };
    let mut min_dot = 1.0f32;
    let mut max_speed = 0.0f32;
    let mut grounded_all = true;
    for _ in 0..150 {
        step_car_with(&mut car, &ctrl, &c, &world, dt);
        if !car.is_on_ground { grounded_all = false; }
        let dot = car.up().dot(if car.pos.x < 1e-3 { Vec3::Z } else if car.pos.x > 999.9 { Vec3::NEG_X } else { Vec3::new(-car.pos.x, 0.0, 1000.0 - car.pos.z).normalize_or_zero() });
        if dot.is_finite() { min_dot = min_dot.min(dot); }
        if car.is_on_ground { max_speed = max_speed.max(car.vel.length()); }
    }
    assert!(grounded_all, "car should stay grounded through curve");
    assert!(min_dot > 0.99, "up should match surface normal: min_dot={}", min_dot);
    assert!(car.pos.x > 900.0, "reached vertical wall: x={}", car.pos.x);
    assert!(car.pos.z > 500.0, "climbed: z={}", car.pos.z);
    assert!(max_speed > 1000.0, "speed > 1000: {}", max_speed);

    let mut back_on_floor = false;
    for _ in 0..2000 {
        step_car_with(&mut car, &CarControls::default(), &c, &world, dt);
        if car.is_on_ground && car.pos.z < 50.0 { back_on_floor = true; break; }
        if !car.is_on_ground { break; }
    }
    assert!(back_on_floor, "gravity should bring car back to floor");
}

#[test]
fn wall_driving_vertical_initial() {
    let c = MechanicsConfig::default();
    let dt = c.tick_dt();
    let world = PlaneWorld::floor(0.0).with_wall(Vec3::ZERO, Vec3::X);
    let up = Vec3::X;
    let mut car = CarState { pos: Vec3::new(1.0, 0.0, 500.0), vel: Vec3::new(-1600.0, 0.0, 0.0), is_on_ground: true, ..Default::default() };
    assert!(try_stick_to_wall(&mut car, Vec3::X, &c));
    car.vel = Vec3::new(0.0, 0.0, 1200.0);
    for _ in 0..(c.ticks(2.0) as usize) {
        step_car_with(&mut car, &CarControls { throttle: 1.0, ..Default::default() }, &c, &world, dt);
        assert!(car.is_on_ground, "stays grounded");
        assert!((car.up() - up).length() < 1e-3, "up stays wall normal");
    }
    assert!(car.pos.z > 500.0, "height increased: {}", car.pos.z);
    let peak = car.pos.z;
    for _ in 0..400 {
        step_car_with(&mut car, &CarControls::default(), &c, &world, dt);
        assert!(car.is_on_ground, "stays grounded while sliding");
    }
    assert!(car.pos.z < peak, "slides down: {} < {}", car.pos.z, peak);
}

#[test]
fn const_name() {
    assert_eq!(WALL_STICK_MIN_SPEED, 550.0);
}