use glam::Vec3;
use rl_mechanics::{
    step_ball_with, step_car_with, try_stick_to_wall, BallState, CarControls, CarState,
    CollisionWorld, MechanicsConfig, RayHit, SoccarArena, SphereHit, WALL_STICK_MIN_SPEED,
};

#[test]
fn arena_raycast_down_hits_floor() {
    let arena = SoccarArena::standard();
    for (x, y) in [(0.0,0.0),(1000.0,-500.0),(-2000.0,3000.0),(5000.0,4000.0)] {
        let hit = arena.raycast(Vec3::new(x,y,500.0), Vec3::NEG_Z, 1000.0).expect("floor hit");
        assert!((hit.point.z).abs() < 1e-3, "z={}", hit.point.z);
        assert_eq!(hit.normal, Vec3::Z);
    }
    let hit = arena.raycast(Vec3::new(0.0,0.0,3000.0), Vec3::NEG_Z, 1000.0);
    assert!(hit.is_none());
}

#[test]
fn arena_ball_bounces_wall() {
    let c = MechanicsConfig::default();
    let dt = c.tick_dt();
    let r = c.ball.radius;
    let arena = SoccarArena::standard();
    let mut ball = BallState { pos: Vec3::new(4000.0,2000.0,500.0), vel: Vec3::new(1200.0,0.0,0.0), ang_vel: Vec3::ZERO };
    let mut max_x = f32::MIN;
    for _ in 0..200 { step_ball_with(&mut ball, &c, &arena, dt); max_x = max_x.max(ball.pos.x); }
    assert!(max_x <= 5120.0 - r + 0.1, "max_x={max_x}");
    assert!(ball.vel.x < 0.0, "bounced back: {}", ball.vel.x);
}

#[test]
fn arena_goal_back_wall() {
    let c = MechanicsConfig::default();
    let dt = c.tick_dt();
    let r = c.ball.radius;
    let arena = SoccarArena::standard();
    let mut ball = BallState { pos: Vec3::new(5000.0,0.0,300.0), vel: Vec3::new(1200.0,0.0,0.0), ang_vel: Vec3::ZERO };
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
    let big = pads.iter().filter(|(_,k)| *k == rl_mechanics::BoostPadKind::Big).count();
    let small = pads.iter().filter(|(_,k)| *k == rl_mechanics::BoostPadKind::Small).count();
    assert_eq!(big, 6);
    assert_eq!(small, 28);
    for (p,_) in &pads {
        let opp = Vec3::new(-p.x, -p.y, p.z);
        assert!(pads.iter().any(|(q,_)| (q-opp).length() < 1e-3), "missing opposite for {:?}", p);
    }
    for (p,_) in &pads {
        assert!(p.x.abs() <= 5120.0 + 1e-3 && p.y.abs() <= 4096.0 + 1e-3);
        assert!((p.z).abs() < 1e-3);
    }
}

#[test]
fn arena_car_drive_jump() {
    let c = MechanicsConfig::default();
    let dt = c.tick_dt();
    let arena = SoccarArena::standard();
    let mut car = CarState { pos: Vec3::new(0.0,0.0,0.0), is_on_ground: true, ..Default::default() };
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
fn wall_stick_basic() {
    let c = MechanicsConfig::default();
    let mut car = CarState { pos: Vec3::ZERO, vel: Vec3::new(0.0,1600.0,0.0), is_on_ground: true, ..Default::default() };
    let stuck = try_stick_to_wall(&mut car, Vec3::NEG_Y, &c);
    assert!(stuck);
    assert!(car.is_on_ground);
    assert!((car.up() - Vec3::NEG_Y).length() < 1e-3);
    // forward points up wall: up-tangent for normal -Y is normalize(Z - (-Y)*(Z·-Y)) = Z (since dot 0) => +Z
    assert!((car.forward() - Vec3::Z).length() < 1e-3);
    // slow approach does not stick
    let mut car2 = CarState { pos: Vec3::ZERO, vel: Vec3::new(0.0,200.0,0.0), is_on_ground: true, ..Default::default() };
    assert!(!try_stick_to_wall(&mut car2, Vec3::NEG_Y, &c));
}

struct CurvedWorld;
impl CollisionWorld for CurvedWorld {
    fn raycast(&self, origin: Vec3, direction: Vec3, max_distance: f32) -> Option<RayHit> {
        let dir = direction.normalize_or_zero();
        if dir == Vec3::ZERO { return None; }
        let r = 1000.0f32;
        let mut best: Option<RayHit> = None;
        // Flat floor for x < r (covers approach and under ramp; nearest wins).
        {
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
        }
        // Circular arc: x^2 + (z-r)^2 = r^2, x in [0,r], z in [0,r].
        {
            let a = dir.x*dir.x + dir.z*dir.z;
            if a > 1e-12 {
                let b = 2.0 * (origin.x*dir.x + (origin.z - r)*dir.z);
                let c = origin.x*origin.x + (origin.z - r)*(origin.z - r) - r*r;
                let disc = b*b - 4.0*a*c;
                if disc >= 0.0 {
                    let sq = disc.sqrt();
                    for &t in &[(-b - sq)/(2.0*a), (-b + sq)/(2.0*a)] {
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
        }
        // Vertical wall at x = r for z >= r.
        {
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
    let mut car = CarState { pos: Vec3::new(-50.0,0.0,0.0), is_on_ground: true, ..Default::default() };
    car.boost.amount = 100.0;
    let ctrl = CarControls { throttle: 1.0, boost: true, ..Default::default() };
    let mut min_dot = 1.0f32;
    let mut max_speed = 0.0f32;
    let mut grounded_all = true;
    for tick in 0..150 {
        step_car_with(&mut car, &ctrl, &c, &world, dt);
        if !car.is_on_ground { grounded_all = false; }
        // check up matches surface normal roughly
        // compute expected normal at car pos x
        let x = car.pos.x.clamp(0.0, 1000.0);
        let _ = x;
        // use car up
        let dot = car.up().dot(if x < 1e-3 { Vec3::Z } else if x > 999.9 { Vec3::NEG_X } else { Vec3::new(-car.pos.x, 0.0, 1000.0 - car.pos.z).normalize_or_zero() });
        if dot.is_finite() { min_dot = min_dot.min(dot); }
        if car.is_on_ground { max_speed = max_speed.max(car.vel.length()); }
        if tick < 5 || tick % 50 == 0 {
            println!("tick {} x={:.1} z={:.1} grounded={} up={:?} speed={:.1}", tick, car.pos.x, car.pos.z, car.is_on_ground, car.up(), car.vel.length());
        }
    }
    println!("grounded_all={} min_dot={} max_speed={}", grounded_all, min_dot, max_speed);
    assert!(grounded_all, "car should stay grounded through curve");
    assert!(min_dot > 0.99, "up should match surface normal: min_dot={}", min_dot);
    // climbed onto vertical section with speed > 1000
    assert!(car.pos.x > 900.0, "reached vertical wall: x={}", car.pos.x);
    assert!(car.pos.z > 500.0, "climbed: z={}", car.pos.z);
    assert!(max_speed > 1000.0, "speed > 1000: {}", max_speed);

    // no input: gravity pulls back down
    let mut down_speeds = Vec::new();
    for i in 0..200 {
        step_car_with(&mut car, &CarControls::default(), &c, &world, dt);
        down_speeds.push(car.vel.dot(Vec3::NEG_Z));
        if i % 20 == 0 { println!("noinput {} x={:.1} z={:.1} grounded={} vel={:?}", i, car.pos.x, car.pos.z, car.is_on_ground, car.vel); }
    }
    // should eventually reach floor again
    let mut back_on_floor = false;
    for i in 0..2000 {
        step_car_with(&mut car, &CarControls::default(), &c, &world, dt);
        if i % 200 == 0 { println!("backloop {} x={:.1} z={:.1} grounded={}", i, car.pos.x, car.pos.z, car.is_on_ground); }
        if car.is_on_ground && car.pos.z < 50.0 { back_on_floor = true; break; }
        if !car.is_on_ground { println!("airborne at {} z={:.1}", i, car.pos.z); break; }
    }
    println!("back_on_floor={}", back_on_floor);
    assert!(back_on_floor, "gravity should bring car back to floor");
}

#[test]
fn wall_driving_vertical_initial() {
    let c = MechanicsConfig::default();
    let dt = c.tick_dt();
    let world = rl_mechanics::PlaneWorld::floor(0.0).with_wall(Vec3::ZERO, Vec3::X);
    let up = Vec3::X;
    let mut car = CarState { pos: Vec3::new(1.0,0.0,500.0), vel: Vec3::new(-1600.0,0.0,0.0), is_on_ground: true, ..Default::default() };
    assert!(try_stick_to_wall(&mut car, Vec3::X, &c));
    car.vel = Vec3::new(0.0,0.0,1200.0);
    let mut max_z = car.pos.z;
    for _ in 0..(c.ticks(2.0) as usize) {
        step_car_with(&mut car, &CarControls { throttle: 1.0, ..Default::default() }, &c, &world, dt);
        assert!(car.is_on_ground, "stays grounded");
        assert!((car.up() - up).length() < 1e-3, "up stays wall normal");
        max_z = max_z.max(car.pos.z);
    }
    assert!(car.pos.z > 500.0, "height increased: {}", car.pos.z);
    // no throttle slides down (height eventually decreases)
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
