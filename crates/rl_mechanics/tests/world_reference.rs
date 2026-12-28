//! Task 5 tests: `Units` conversions, `CollisionWorld` implementations (`FlatFloor`,
//! `PlaneWorld` and a custom host world) and the `Simulation` facade.
//!
//! The flat-floor reference behaviour itself is covered by the Task 2–4 fixtures; here we check
//! that the world abstraction reproduces it, that walls/ceilings/raised floors work, and that
//! engine-facing unit conversion is consistent.

use glam::{Quat, Vec3};
use rl_mechanics::{
    step_ball, step_ball_with, step_car, step_car_with, BallState, CarControls, CarState,
    CollisionWorld, FlatFloor, MechanicsConfig, Plane, PlaneWorld, RayHit, Simulation, SphereHit,
    Units,
};

fn cfg() -> MechanicsConfig {
    MechanicsConfig::default()
}

// ---------------------------------------------------------------------------------------------
// FlatFloor vs PlaneWorld::floor(0)
// ---------------------------------------------------------------------------------------------

#[test]
fn flat_floor_matches_plane_floor_for_car_and_ball() {
    let c = cfg();
    let dt = c.tick_dt();
    let plane = PlaneWorld::floor(0.0);

    // Car: full throttle with a steer phase (ground snapping, grip, yaw).
    let mut a = CarState::default();
    let mut b = CarState::default();
    for tick in 0..360 {
        let ctl = CarControls {
            throttle: 1.0,
            steer: if tick < 180 { 0.0 } else { 0.6 },
            jump: tick == 60 || tick == 62,
            ..Default::default()
        };
        step_car(&mut a, &ctl, &c, dt);
        step_car_with(&mut b, &ctl, &c, &plane, dt);
        assert!(
            (a.pos - b.pos).length() < 1e-3,
            "tick {tick}: pos {:?} vs {:?}",
            a.pos,
            b.pos
        );
        assert!(
            (a.vel - b.vel).length() < 1e-3,
            "tick {tick}: vel {:?} vs {:?}",
            a.vel,
            b.vel
        );
        assert_eq!(a.is_on_ground, b.is_on_ground, "tick {tick}: ground flag");
    }

    // Ball: arc throw with spin and bounces (sweep + friction coupling).
    let mut ba = BallState {
        pos: Vec3::new(-2000.0, 0.0, c.ball.radius),
        vel: Vec3::new(900.0, 200.0, 700.0),
        ang_vel: Vec3::new(1.5, -2.0, 0.3),
    };
    let mut bb = ba;
    for tick in 0..360 {
        step_ball(&mut ba, &c, dt);
        step_ball_with(&mut bb, &c, &plane, dt);
        assert!(
            (ba.pos - bb.pos).length() < 1e-3,
            "tick {tick}: ball pos {:?} vs {:?}",
            ba.pos,
            bb.pos
        );
        assert!(
            (ba.vel - bb.vel).length() < 1e-3,
            "tick {tick}: ball vel {:?} vs {:?}",
            ba.vel,
            bb.vel
        );
        assert!(
            (ba.ang_vel - bb.ang_vel).length() < 1e-3,
            "tick {tick}: ball spin"
        );
    }

    // FlatFloor and PlaneWorld(floor 0) answer identical raw queries.
    for (origin, dir, max) in [
        (Vec3::new(3.0, 4.0, 25.0), Vec3::NEG_Z, 100.0),
        (Vec3::new(3.0, 4.0, 25.0), Vec3::NEG_Z, 10.0),
        (Vec3::new(3.0, 4.0, 25.0), Vec3::X, 100.0),
        (Vec3::new(3.0, 4.0, 0.0), Vec3::NEG_Z, 100.0),
    ] {
        let fa = FlatFloor.raycast(origin, dir, max);
        let pa = plane.raycast(origin, dir, max);
        match (fa, pa) {
            (None, None) => {}
            (Some(x), Some(y)) => {
                assert!(
                    (x.distance - y.distance).abs() < 1e-5
                        && x.normal == y.normal
                        && (x.point - y.point).length() < 1e-4
                );
            }
            other => panic!("raycast mismatch for {origin:?} {dir:?}: {other:?}"),
        }
    }
    let r = c.ball.radius;
    for (from, to) in [
        (
            Vec3::new(0.0, 0.0, r + 300.0),
            Vec3::new(50.0, 0.0, r - 5.0),
        ),
        (
            Vec3::new(0.0, 0.0, r + 300.0),
            Vec3::new(50.0, 0.0, r + 10.0),
        ),
        (Vec3::new(0.0, 0.0, r), Vec3::new(80.0, 0.0, r)),
        (Vec3::new(0.0, 0.0, r + 2.0), Vec3::new(80.0, 0.0, r + 2.0)),
    ] {
        let fa = FlatFloor.sweep_sphere(from, to, r);
        let pa = plane.sweep_sphere(from, to, r);
        match (fa, pa) {
            (None, None) => {}
            (Some(x), Some(y)) => {
                assert!(
                    (x.fraction - y.fraction).abs() < 1e-6,
                    "fraction {:?} vs {:?}",
                    x,
                    y
                );
                assert!((x.center - y.center).length() < 1e-4 && x.normal == y.normal);
            }
            other => panic!("sweep mismatch for {from:?}->{to:?}: {other:?}"),
        }
    }
}

// ---------------------------------------------------------------------------------------------
// PlaneWorld queries + wall/ceiling bounces
// ---------------------------------------------------------------------------------------------

#[test]
fn plane_world_raycasts_hit_the_nearest_plane() {
    let world = PlaneWorld::floor(10.0)
        .with_wall(Vec3::new(400.0, 0.0, 0.0), Vec3::NEG_X)
        .with_ceiling(2000.0);
    assert_eq!(world.planes.len(), 3);
    assert_eq!(
        Plane::new(Vec3::ZERO, Vec3::new(0.0, 0.0, 5.0)).normal,
        Vec3::Z
    );

    // Floor hit.
    let hit = world
        .raycast(Vec3::new(0.0, 0.0, 50.0), Vec3::NEG_Z, 100.0)
        .expect("floor hit");
    assert!(
        (hit.distance - 40.0).abs() < 1e-4
            && (hit.point - Vec3::new(0.0, 0.0, 10.0)).length() < 1e-4
    );
    assert_eq!(hit.normal, Vec3::Z);

    // Ceiling hit (from below), out of range when too short.
    let hit = world
        .raycast(Vec3::new(0.0, 0.0, 10.0), Vec3::Z, 3000.0)
        .expect("ceiling hit");
    assert!((hit.distance - 1990.0).abs() < 1e-3 && hit.normal == Vec3::NEG_Z);
    assert!(world
        .raycast(Vec3::new(0.0, 0.0, 10.0), Vec3::Z, 100.0)
        .is_none());

    // Wall hit: solid beyond +X, normal points back into the free space (-X).
    let hit = world
        .raycast(Vec3::new(100.0, 0.0, 500.0), Vec3::X, 500.0)
        .expect("wall hit");
    assert!((hit.distance - 300.0).abs() < 1e-4 && hit.normal == Vec3::NEG_X);
    assert!(world
        .raycast(Vec3::new(100.0, 0.0, 500.0), Vec3::NEG_X, 500.0)
        .is_none());
    // A diagonal ray towards the floor corner reports the closer (floor) hit.
    let hit = world
        .raycast(
            Vec3::new(350.0, 0.0, 60.0),
            Vec3::new(1.0, 0.0, -1.0),
            1000.0,
        )
        .expect("hit");
    assert_eq!(hit.normal, Vec3::Z, "floor is reached before the wall");

    // Sweep: free path, floor contact, wall contact.
    let r = 91.25;
    assert!(world
        .sweep_sphere(Vec3::new(0.0, 0.0, 500.0), Vec3::new(100.0, 0.0, 480.0), r)
        .is_none());
    let hit = world
        .sweep_sphere(Vec3::new(0.0, 0.0, 200.0), Vec3::new(0.0, 0.0, 0.0), r)
        .expect("floor sweep");
    assert_eq!(hit.normal, Vec3::Z);
    assert!(
        (hit.center.z - (10.0 + r)).abs() < 1e-3,
        "sphere rests at floor_z + radius: {}",
        hit.center.z
    );
    let hit = world
        .sweep_sphere(Vec3::new(0.0, 0.0, 500.0), Vec3::new(600.0, 0.0, 500.0), r)
        .expect("wall sweep");
    assert_eq!(hit.normal, Vec3::NEG_X);
    assert!(
        (hit.center.x - (400.0 - r)).abs() < 1e-3,
        "sphere stops one radius short of the wall: {}",
        hit.center.x
    );
}

#[test]
fn ball_bounces_off_a_wall_with_restitution_and_friction_spin() {
    let c = cfg();
    let dt = c.tick_dt();
    let r = c.ball.radius;
    let wall_x = 400.0;
    let world = PlaneWorld::floor(0.0)
        .with_wall(Vec3::new(wall_x, 0.0, 0.0), Vec3::NEG_X)
        .with_ceiling(4000.0);
    // Throw the ball left-to-right high above the floor so only the wall is in play.
    let mut ball = BallState {
        pos: Vec3::new(0.0, 0.0, 500.0),
        vel: Vec3::new(1200.0, 0.0, 0.0),
        ang_vel: Vec3::ZERO,
    };
    let mut max_x = f32::MIN;
    let mut max_z = f32::MIN;
    for _ in 0..80 {
        step_ball_with(&mut ball, &c, &world, dt);
        max_x = max_x.max(ball.pos.x);
        max_z = max_z.max(ball.pos.z);
    }
    // The ball never crosses the wall surface.
    assert!(
        max_x <= wall_x - r + 0.05,
        "ball center must stay one radius from the wall, max_x={max_x}"
    );
    // It comes back: vx = -0.6 * approach speed (BALL_RESTITUTION, RLConstraints.h:47) minus drag.
    assert!(ball.vel.x < -650.0, "rebounded along -X: {}", ball.vel.x);
    assert!(ball.vel.x > -780.0, "restitution ~0.6: {}", ball.vel.x);
    // Wall friction on the falling contact velocity gives the ball spin (about -Y).
    assert!(
        ball.ang_vel.y < -0.5,
        "wall friction spun the ball: {:?}",
        ball.ang_vel
    );
    // Away from the wall again, still well above the floor.
    assert!(
        ball.pos.x < 100.0 && ball.pos.z > r + 100.0,
        "final ball {:?} vel {:?}",
        ball.pos,
        ball.vel
    );
    assert!(max_z <= 500.01);

    // The same throw without the wall keeps going straight.
    let mut free = BallState {
        pos: Vec3::new(0.0, 0.0, 500.0),
        vel: Vec3::new(1200.0, 0.0, 0.0),
        ang_vel: Vec3::ZERO,
    };
    let free_world = PlaneWorld::floor(0.0);
    for _ in 0..80 {
        step_ball_with(&mut free, &c, &free_world, dt);
    }
    assert!(
        free.pos.x > 750.0 && free.vel.x > 1150.0,
        "free throw keeps going: {:?} {:?}",
        free.pos,
        free.vel
    );
}

#[test]
fn ball_bounces_off_a_ceiling() {
    let c = cfg();
    let dt = c.tick_dt();
    let r = c.ball.radius;
    let ceiling_z = 600.0;
    let world = PlaneWorld::floor(0.0).with_ceiling(ceiling_z);
    let mut ball = BallState {
        pos: Vec3::new(0.0, 0.0, r),
        vel: Vec3::new(0.0, 0.0, 900.0),
        ang_vel: Vec3::ZERO,
    };
    let mut max_z = ball.pos.z;
    let mut bounced = false;
    for _ in 0..120 {
        step_ball_with(&mut ball, &c, &world, dt);
        max_z = max_z.max(ball.pos.z);
        if ball.vel.z < -100.0 {
            bounced = true;
        }
    }
    // Never pushes through the ceiling (center limit = ceiling - radius).
    assert!(
        max_z <= ceiling_z - r + 0.05,
        "ball center reached {max_z}, ceiling limit {}",
        ceiling_z - r
    );
    assert!(
        bounced,
        "ball must rebound downward after hitting the ceiling"
    );
    // Rebound speed ~0.6 * ~500 uu/s upward, then gravity pulls it further down.
    assert!(
        ball.vel.z < -250.0,
        "rebounding ball velocity {:?}",
        ball.vel
    );
    // Still in the air after 1 s (it was bounced at ~0.59 s from z≈509 with ~-310 uu/s).
    assert!(ball.pos.z > r && ball.pos.z < ceiling_z - r);
}

// ---------------------------------------------------------------------------------------------
// Raised floor + ledge (custom host world)
// ---------------------------------------------------------------------------------------------

#[test]
fn car_drives_jumps_and_lands_on_a_raised_floor() {
    let c = cfg();
    let dt = c.tick_dt();
    let floor_z = 50.0;
    let world = PlaneWorld::floor(floor_z);

    // Drive first, staying glued to the raised floor.
    let mut car = CarState {
        pos: Vec3::new(0.0, 0.0, floor_z),
        is_on_ground: true,
        ..Default::default()
    };
    let throttle = CarControls {
        throttle: 1.0,
        ..Default::default()
    };
    for tick in 0..120 {
        step_car_with(&mut car, &throttle, &c, &world, dt);
        assert!(
            car.is_on_ground,
            "still driving on the floor at tick {tick}"
        );
        assert!(
            (car.pos.z - floor_z).abs() < 1e-3,
            "tick {tick}: z={} (floor {floor_z})",
            car.pos.z
        );
    }
    assert!(
        car.forward_speed() > 1000.0 && car.pos.x > 300.0,
        "car drove forward: speed {} x {}",
        car.forward_speed(),
        car.pos.x
    );

    // Jump and hold: rises and leaves the floor.
    let jump = CarControls {
        jump: true,
        ..Default::default()
    };
    for _ in 0..20 {
        step_car_with(&mut car, &jump, &c, &world, dt);
    }
    assert!(!car.is_on_ground, "airborne after jump");
    assert!(
        car.pos.z > floor_z + 40.0,
        "jumped up from the raised floor: z={}",
        car.pos.z
    );
    let mut peak = car.pos.z;
    let mut landed_at = None;
    for tick in 0..400 {
        step_car_with(&mut car, &CarControls::default(), &c, &world, dt);
        peak = peak.max(car.pos.z);
        if car.is_on_ground {
            landed_at = Some(tick);
            break;
        }
    }
    assert!(
        peak > floor_z + 100.0,
        "jump peak above raised floor: {peak}"
    );
    assert!(landed_at.is_some(), "car came back down");
    assert!(
        (car.pos.z - floor_z).abs() < 1e-3,
        "landed on the raised floor: z={}",
        car.pos.z
    );
    assert!(
        car.vel.z.abs() < 1e-3,
        "vertical speed cancelled on landing: {}",
        car.vel.z
    );

    // The same floor bounces the ball at floor_z + radius.
    let r = c.ball.radius;
    let mut ball = BallState {
        pos: Vec3::new(0.0, 0.0, floor_z + r + 200.0),
        ..Default::default()
    };
    let mut min_z = f32::MAX;
    let mut max_rebound_vz = 0.0f32;
    for _ in 0..300 {
        step_ball_with(&mut ball, &c, &world, dt);
        min_z = min_z.min(ball.pos.z);
        max_rebound_vz = max_rebound_vz.max(ball.vel.z);
    }
    assert!(
        min_z >= floor_z + r - 0.01,
        "ball stays above the raised floor: min z={min_z}"
    );
    assert!(
        max_rebound_vz > 200.0,
        "ball bounced on the raised floor: vz={max_rebound_vz}"
    );
}

/// Host world with a floor that only exists for `x <= edge_x` (a ledge). Implements
/// `CollisionWorld` directly, like an engine adapter would.
struct LedgeWorld {
    edge_x: f32,
    floor_z: f32,
}

impl CollisionWorld for LedgeWorld {
    fn raycast(&self, origin: Vec3, direction: Vec3, max_distance: f32) -> Option<RayHit> {
        let d = direction.normalize_or_zero();
        if d.z >= -1e-6 {
            return None;
        }
        let t = (self.floor_z - origin.z) / d.z;
        if t < 0.0 || t > max_distance {
            return None;
        }
        let p = origin + d * t;
        if p.x <= self.edge_x {
            Some(RayHit {
                distance: t,
                point: p,
                normal: Vec3::Z,
            })
        } else {
            None
        }
    }

    fn sweep_sphere(&self, from: Vec3, to: Vec3, radius: f32) -> Option<SphereHit> {
        let s0 = from.z - self.floor_z - radius;
        let ds = to.z - from.z;
        let fraction = if s0 <= 0.0 {
            if ds < -1e-6 {
                0.0
            } else {
                return None;
            }
        } else if ds < 0.0 && s0 + ds <= 0.0 {
            s0 / -ds
        } else {
            return None;
        };
        let center = from + (to - from) * fraction;
        if center.x > self.edge_x {
            return None;
        }
        Some(SphereHit {
            fraction,
            center,
            point: Vec3::new(center.x, center.y, self.floor_z),
            normal: Vec3::Z,
        })
    }
}

#[test]
fn car_drives_off_a_ledge_and_falls() {
    let c = cfg();
    let dt = c.tick_dt();
    let world = LedgeWorld {
        edge_x: 60.0,
        floor_z: 0.0,
    };
    let mut car = CarState {
        pos: Vec3::new(0.0, 0.0, 0.0),
        is_on_ground: true,
        ..Default::default()
    };
    let throttle = CarControls {
        throttle: 1.0,
        ..Default::default()
    };
    let mut last_grounded_tick = 0;
    let mut went_airborne = false;
    for tick in 0..240 {
        step_car_with(&mut car, &throttle, &c, &world, dt);
        if car.is_on_ground {
            last_grounded_tick = tick;
            assert!(
                (car.pos.z - world.floor_z).abs() < 1e-3,
                "grounded on the ledge: z={}",
                car.pos.z
            );
        } else {
            went_airborne = true;
        }
    }
    assert!(went_airborne, "car leaves the ground when the ledge ends");
    assert!(
        last_grounded_tick < 100,
        "car should pass the 60 uu ledge quickly (last grounded tick {last_grounded_tick})"
    );
    assert!(
        !car.is_on_ground && car.pos.x > world.edge_x,
        "car is past the ledge and falling"
    );
    assert!(
        car.pos.z < -100.0,
        "fallen well below the ledge height: z={}",
        car.pos.z
    );
    assert!(
        car.vel.z < -300.0,
        "still accelerating downward: vz={}",
        car.vel.z
    );

    // A ball thrown across the edge also falls instead of bouncing in mid-air.
    let r = c.ball.radius;
    let mut ball = BallState {
        pos: Vec3::new(0.0, 0.0, r),
        vel: Vec3::new(900.0, 0.0, 200.0),
        ang_vel: Vec3::ZERO,
    };
    for _ in 0..120 {
        step_ball_with(&mut ball, &c, &world, dt);
    }
    assert!(
        ball.pos.x > world.edge_x && ball.pos.z < 0.0,
        "ball fell off the ledge: {:?}",
        ball.pos
    );
}

// ---------------------------------------------------------------------------------------------
// Terrain: slopes, steps and robust landings
// ---------------------------------------------------------------------------------------------

/// Flat floor strips along +X: `strips[i] = (start_x, floor_z)`, sorted by `start_x` (a kerb or
/// low ledge is two strips). A downward ray that starts touching or inside the floor returns
/// `None`, like a physics engine's sweep for a probe that is already in contact (the real Skate 3
/// host does this), which is what made the old landing check fall through the map.
struct StripWorld {
    strips: Vec<(f32, f32)>,
}

impl StripWorld {
    fn floor_at(&self, x: f32) -> f32 {
        let mut z = self.strips[0].1;
        for &(start, h) in &self.strips {
            if x >= start {
                z = h;
            }
        }
        z
    }
}

impl CollisionWorld for StripWorld {
    fn raycast(&self, origin: Vec3, direction: Vec3, max_distance: f32) -> Option<RayHit> {
        let d = direction.normalize_or_zero();
        if d.z >= -1e-6 || d.x.abs() > 1e-6 || d.y.abs() > 1e-6 {
            return None; // these tests only send vertical probes
        }
        let h = self.floor_at(origin.x);
        if origin.z <= h {
            return None; // starts touching or inside the solid
        }
        let t = (origin.z - h) / -d.z;
        if t > max_distance {
            return None;
        }
        Some(RayHit {
            distance: t,
            point: Vec3::new(origin.x, origin.y, h),
            normal: Vec3::Z,
        })
    }

    fn sweep_sphere(&self, from: Vec3, to: Vec3, radius: f32) -> Option<SphereHit> {
        let h = self.floor_at(from.x);
        let s0 = from.z - radius - h;
        if s0 <= 0.0 {
            return None;
        }
        let ds = to.z - from.z;
        if ds < 0.0 && s0 + ds <= 0.0 {
            let fraction = s0 / -ds;
            let center = from + (to - from) * fraction;
            return Some(SphereHit {
                fraction,
                center,
                point: Vec3::new(center.x, center.y, h),
                normal: Vec3::Z,
            });
        }
        None
    }
}

/// Plane rising along +X at `angle` (rad): ground normal and the orientation of a car facing
/// uphill aligned to it.
fn uphill_slope(angle: f32) -> (Vec3, Quat) {
    let n = Vec3::new(-angle.sin(), 0.0, angle.cos());
    (n, Quat::from_rotation_y(-angle))
}

#[test]
fn car_drives_on_slopes_aligned_to_the_ground_normal() {
    let c = cfg();
    let dt = c.tick_dt();
    let throttle = CarControls { throttle: 1.0, ..Default::default() };
    let angle = 20.0f32.to_radians();

    // Flat reference with the same throttle.
    let mut flat = CarState { is_on_ground: true, ..Default::default() };
    for _ in 0..120 {
        step_car_with(&mut flat, &throttle, &c, &FlatFloor, dt);
    }
    let flat_speed = flat.vel.length();

    // Uphill: the car stays on the plane, its body follows the normal and gravity slows the climb.
    let (n, rot) = uphill_slope(angle);
    let world = PlaneWorld { planes: vec![Plane::new(Vec3::ZERO, n)] };
    let mut climber = CarState { pos: Vec3::ZERO, rot, is_on_ground: true, ..Default::default() };
    for tick in 0..120 {
        let ctl = CarControls { steer: if tick >= 60 { 0.3 } else { 0.0 }, ..throttle };
        step_car_with(&mut climber, &ctl, &c, &world, dt);
        assert!(climber.is_on_ground, "uphill: grounded at tick {tick}");
        assert!((climber.up() - n).length() < 1e-3, "uphill tick {tick}: up {:?} vs normal {:?}", climber.up(), n);
        assert!(climber.pos.dot(n).abs() < 1e-1, "uphill tick {tick}: on the plane (signed distance {})", climber.pos.dot(n));
    }
    assert!(climber.pos.z > 20.0, "climbed the slope: {:?}", climber.pos);
    assert!(climber.vel.length() < flat_speed - 15.0, "gravity slowed the climb: {} vs flat {}", climber.vel.length(), flat_speed);

    // Downhill: the same throttle goes faster, and coasting from rest rolls downhill.
    let (nd, rotd) = uphill_slope(-angle);
    let world_d = PlaneWorld { planes: vec![Plane::new(Vec3::ZERO, nd)] };
    let mut descender = CarState { pos: Vec3::ZERO, rot: rotd, is_on_ground: true, ..Default::default() };
    for tick in 0..120 {
        step_car_with(&mut descender, &throttle, &c, &world_d, dt);
        assert!(descender.is_on_ground, "downhill: grounded at tick {tick}");
        assert!((descender.up() - nd).length() < 1e-3, "downhill tick {tick}: up {:?} vs normal {:?}", descender.up(), nd);
    }
    assert!(descender.vel.length() > flat_speed + 15.0, "gravity sped up the descent: {} vs flat {}", descender.vel.length(), flat_speed);
    assert!(descender.pos.x > 0.0 && descender.pos.z < -20.0, "descended the slope: {:?}", descender.pos);

    let mut roller = CarState { pos: Vec3::ZERO, rot: rotd, is_on_ground: true, vel: Vec3::new(600.0, 0.0, 0.0), ..Default::default() };
    for _ in 0..60 {
        step_car_with(&mut roller, &CarControls::default(), &c, &world_d, dt);
    }
    let mut flat_roller = CarState { is_on_ground: true, vel: Vec3::new(600.0, 0.0, 0.0), ..Default::default() };
    for _ in 0..60 {
        step_car_with(&mut flat_roller, &CarControls::default(), &c, &FlatFloor, dt);
    }
    assert!(roller.vel.length() > flat_roller.vel.length() + 50.0, "coasting downhill keeps more speed ({} vs flat {})", roller.vel.length(), flat_roller.vel.length());

    // A jump from the slope pushes off along the surface normal and lands back on the plane.
    let mut jumper = CarState { pos: Vec3::ZERO, rot, is_on_ground: true, ..Default::default() };
    step_car_with(&mut jumper, &CarControls { jump: true, ..Default::default() }, &c, &world, dt);
    assert!(!jumper.is_on_ground, "jump leaves the slope");
    let mut landed = false;
    for _ in 0..400 {
        step_car_with(&mut jumper, &CarControls::default(), &c, &world, dt);
        if jumper.is_on_ground {
            landed = true;
            break;
        }
    }
    assert!(landed, "landed back on the slope: {:?}", jumper.pos);
    assert!(jumper.pos.dot(n).abs() < 1e-1 && (jumper.up() - n).length() < 1e-3, "landed aligned to the slope: up {:?}", jumper.up());
}

#[test]
fn ground_probe_climbs_low_steps_and_bridges_small_drops() {
    let c = cfg();
    let dt = c.tick_dt();
    // Flat, then an 18 uu (18 cm) kerb-like step up, then a 12 uu step down.
    let world = StripWorld { strips: vec![(0.0, 0.0), (40.0, 18.0), (140.0, 6.0)] };
    let mut car = CarState { pos: Vec3::ZERO, is_on_ground: true, ..Default::default() };
    let throttle = CarControls { throttle: 1.0, ..Default::default() };
    let mut saw_top = false;
    let mut saw_lower = false;
    for tick in 0..360 {
        step_car_with(&mut car, &throttle, &c, &world, dt);
        let expected = world.floor_at(car.pos.x);
        assert!(car.is_on_ground, "glued to the steps at tick {tick} (x={}, z={})", car.pos.x, car.pos.z);
        assert!(
            (car.pos.z - expected).abs() < 0.05,
            "tick {tick}: z={} expected {expected} at x={}",
            car.pos.z,
            car.pos.x
        );
        if (40.0..100.0).contains(&car.pos.x) && car.pos.z > 17.9 {
            saw_top = true;
        }
        if car.pos.x > 160.0 && (car.pos.z - 6.0).abs() < 0.05 {
            saw_lower = true;
        }
    }
    assert!(saw_top, "climbed the 18 uu step: {:?}", car.pos);
    assert!(saw_lower && car.pos.x > 200.0, "stepped down 12 uu and kept driving: {:?}", car.pos);
}

#[test]
fn landing_works_when_the_probe_starts_touching_or_slightly_buried() {
    let c = cfg();
    let dt = c.tick_dt();
    let world = StripWorld { strips: vec![(0.0, 0.0)] }; // flat floor that ignores touching rays

    // A falling car that ends a tick at/below the surface still lands: the landing ray starts
    // above the previous position, so it finds the floor even though the origin is on/inside it.
    let mut car = CarState {
        pos: Vec3::ZERO,
        vel: Vec3::new(400.0, 0.0, -30.0),
        is_on_ground: false,
        ..Default::default()
    };
    step_car_with(&mut car, &CarControls::default(), &c, &world, dt);
    assert!(car.is_on_ground, "landed on a floor at the origin: pos {:?} vel {:?}", car.pos, car.vel);
    assert!(car.pos.z.abs() < 1e-3, "on the surface: z={}", car.pos.z);
    assert!(car.vel.z.abs() < 1e-3, "no downward speed after landing: {}", car.vel.z);

    // A free fall from 120 uu: stays airborne, then lands on the floor.
    let mut car = CarState { pos: Vec3::new(0.0, 0.0, 120.0), is_on_ground: false, ..Default::default() };
    let mut air_ticks = 0;
    for _ in 0..300 {
        step_car_with(&mut car, &CarControls::default(), &c, &world, dt);
        if car.is_on_ground {
            break;
        }
        air_ticks += 1;
    }
    assert!(air_ticks > 10, "fell for a while before landing: {air_ticks} ticks");
    assert!(car.is_on_ground && car.pos.z.abs() < 1e-3, "landed on the floor: pos {:?} vel {:?}", car.pos, car.vel);
}

// ---------------------------------------------------------------------------------------------
// Units
// ---------------------------------------------------------------------------------------------

fn reflect_y(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.z, v.y)
}

#[test]
fn units_convert_lengths_speeds_positions_and_directions() {
    let u = Units::STOCK;
    assert_eq!(Units::default(), Units::STOCK);
    assert_eq!(u.meters_per_uu, 0.01);
    assert!((u.meters(1000.0) - 10.0).abs() < 1e-6);
    assert!((u.uu(10.0) - 1000.0).abs() < 1e-4);
    assert!((u.meters_per_second(2300.0) - 23.0).abs() < 1e-5);
    assert!((u.meters_per_second_sq(-650.0) + 6.5).abs() < 1e-6);

    let big = Units::new(0.02);
    assert!((big.meters(1000.0) - 20.0).abs() < 1e-5);
    assert!((big.uu(20.0) - 1000.0).abs() < 1e-3);

    // +Y-up engine (Unity/Godot style): core (x, y, z) uu -> engine (x, z, y) metres.
    let p = Vec3::new(100.0, 200.0, 300.0);
    let e = u.pos_to_engine_yup(p);
    assert_eq!(e, [1.0, 3.0, 2.0]);
    assert!((u.pos_from_engine_yup(e) - p).length() < 1e-3);
    let v = Vec3::new(1500.0, -250.0, 600.0);
    assert_eq!(u.vec_to_engine_yup(v), [15.0, 6.0, -2.5]);
    let dir = Vec3::new(0.6, 0.8, 0.0);
    assert_eq!(u.dir_to_engine_yup(dir), [0.6, 0.0, 0.8]);
    assert!((u.dir_from_engine_yup(u.dir_to_engine_yup(dir)) - dir).length() < 1e-6);

    // +Z-up engine (Unreal style): metres, same axes.
    let z = u.pos_to_engine_zup(p);
    assert_eq!(z, [1.0, 2.0, 3.0]);
    assert!((u.pos_from_engine_zup(z) - p).length() < 1e-3);
}

#[test]
fn units_rotation_conversion_is_consistent_with_position_mapping() {
    let u = Units::STOCK;
    let rots = [
        Quat::IDENTITY,
        Quat::from_rotation_z(0.645), // yaw toward +Y
        Quat::from_rotation_y(-0.35), // pitch (RocketSim pitch axis)
        Quat::from_rotation_x(1.13),  // roll about forward axis
        (Quat::from_rotation_z(0.8) * Quat::from_rotation_y(0.45) * Quat::from_rotation_x(-0.6))
            .normalize(),
    ];
    let vectors = [
        Vec3::X,
        Vec3::Y,
        Vec3::Z,
        Vec3::new(1.0, 2.0, 3.0).normalize(),
        Vec3::new(-0.3, 0.7, -0.2),
    ];
    for &q in &rots {
        let qe = u.rot_to_engine_yup(q);
        for &v in &vectors {
            // The engine quaternion must rotate the mapped vector to the mapped rotated vector:
            // S(q * v) == qe * S(v).
            let lhs = reflect_y(q * v);
            let rhs = qe * reflect_y(v);
            assert!(
                (lhs - rhs).length() < 1e-5,
                "q={q:?} v={v:?}: lhs={lhs:?} rhs={rhs:?}"
            );
        }
        let back = u.rot_from_engine_yup(qe);
        let dot = back.dot(q).abs();
        assert!((dot - 1.0).abs() < 1e-5, "round trip q={q:?} back={back:?}");
    }
    // Sanity: a core yaw about +Z becomes a rotation about the engine's up (+Y) with the
    // opposite right-handed sign (the position map swaps two axes).
    let yaw = Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
    let e = u.rot_to_engine_yup(yaw);
    let r = e * Vec3::new(1.0, 0.0, 0.0);
    assert!(
        (r - Vec3::new(0.0, 0.0, 1.0)).length() < 1e-5,
        "yaw takes +X to +Z in engine y-up: {r:?}"
    );
}

// ---------------------------------------------------------------------------------------------
// Simulation facade + config overrides
// ---------------------------------------------------------------------------------------------

#[test]
fn simulation_facade_steps_car_and_ball() {
    let mut sim = Simulation::new(MechanicsConfig::default(), FlatFloor);
    assert_eq!(sim.tick, 0);
    assert_eq!(sim.dt(), 1.0 / 120.0);
    let r = sim.cfg.ball.radius;
    // Ball resting on the floor.
    sim.ball.pos = Vec3::new(500.0, -200.0, r);
    sim.car.boost.amount = 100.0;
    sim.step_n(&CarControls::boost_only(), 240); // 2 s at 120 Hz
    assert_eq!(sim.tick, 240);
    assert!(
        (sim.car.forward_speed() - 2300.0).abs() < 1.0,
        "boost reaches max speed: {}",
        sim.car.forward_speed()
    );
    assert!(sim.car.pos.x > 2000.0, "car travelled: x={}", sim.car.pos.x);
    assert!(
        sim.car.boost.amount < 60.0,
        "boost drained: {}",
        sim.car.boost.amount
    );
    assert_eq!(sim.car.pos.z, 0.0);
    assert!(
        (sim.ball.pos.z - r).abs() < 1e-3,
        "resting ball stays at radius: {}",
        sim.ball.pos.z
    );
    assert!(
        sim.ball.vel.length() < 1e-3,
        "resting ball has no velocity: {:?}",
        sim.ball.vel
    );

    // Stepping one tick at a time equals step_n.
    let mut sim_b = Simulation::new(MechanicsConfig::default(), FlatFloor);
    sim_b.ball.pos = Vec3::new(500.0, -200.0, r);
    sim_b.car.boost.amount = 100.0;
    for _ in 0..240 {
        sim_b.step(&CarControls::boost_only());
    }
    assert_eq!(sim_b.car.pos, sim.car.pos);
    assert_eq!(sim_b.ball.pos, sim.ball.pos);

    // A different world (raised floor) goes through the same facade.
    let mut raised = Simulation::new(MechanicsConfig::default(), PlaneWorld::floor(120.0));
    raised.car.pos = Vec3::new(0.0, 0.0, 120.0);
    raised.car.is_on_ground = true;
    raised.ball.pos = Vec3::new(0.0, 0.0, 120.0 + r);
    raised.car.boost.amount = 100.0;
    raised.step_n(&CarControls::boost_only(), 120);
    assert!(
        (raised.car.pos.z - 120.0).abs() < 1e-3,
        "car on raised floor z={}",
        raised.car.pos.z
    );
    assert!(
        (raised.ball.pos.z - (120.0 + r)).abs() < 1e-3,
        "ball on raised floor z={}",
        raised.ball.pos.z
    );
}

#[test]
fn config_overrides_retune_simulation_and_units_do_not_change_physics() {
    // Units are presentation-only: changing the scale must not alter the simulation.
    let mut scaled_cfg = MechanicsConfig::default();
    scaled_cfg.units = Units::new(0.05);
    let mut stock = Simulation::new(MechanicsConfig::default(), FlatFloor);
    let mut scaled = Simulation::new(scaled_cfg, FlatFloor);
    stock.car.boost.amount = 100.0;
    scaled.car.boost.amount = 100.0;
    stock.ball.pos = Vec3::new(0.0, 0.0, 200.0);
    scaled.ball.pos = stock.ball.pos;
    let ctl = CarControls {
        throttle: 1.0,
        steer: 0.5,
        ..Default::default()
    };
    stock.step_n(&ctl, 180);
    scaled.step_n(&ctl, 180);
    assert_eq!(stock.car.pos, scaled.car.pos);
    assert_eq!(stock.car.vel, scaled.car.vel);
    assert_eq!(stock.ball.pos, scaled.ball.pos);
    // Each simulation converts its own (identical) uu position with its own unit scale.
    assert!((stock.cfg.units.meters(stock.car.pos.x) - 0.01 * stock.car.pos.x).abs() < 1e-3);
    assert!((scaled.cfg.units.meters(scaled.car.pos.x) - 0.05 * stock.car.pos.x).abs() < 1e-2);

    // Tick-rate override changes dt and tick counts.
    let mut fast = MechanicsConfig::default();
    fast.tick_rate = 240.0;
    assert!((fast.tick_dt() - 1.0 / 240.0).abs() < 1e-6);
    assert_eq!(fast.ticks(2.0), 480);
    assert_eq!(MechanicsConfig::default().ticks(2.0), 240);

    // Gravity override: stronger gravity makes a falling ball hit the floor faster.
    let time_to_floor = |g: f32| {
        let mut cfg = MechanicsConfig::default();
        cfg.gravity = Vec3::new(0.0, 0.0, g);
        let dt = cfg.tick_dt();
        let mut ball = BallState {
            pos: Vec3::new(0.0, 0.0, 2000.0 + cfg.ball.radius),
            ..Default::default()
        };
        for tick in 1..=2000 {
            step_ball(&mut ball, &cfg, dt);
            if ball.pos.z <= cfg.ball.radius + 1e-3 && ball.vel.z.abs() > 1.0 {
                return tick;
            }
        }
        panic!("ball never reached the floor under gravity {g}");
    };
    let stock_ticks = time_to_floor(-650.0);
    let strong_ticks = time_to_floor(-1300.0);
    assert!(
        strong_ticks < stock_ticks,
        "stronger gravity lands sooner: {strong_ticks} vs {stock_ticks}"
    );

    // Boost config override: zero boost thrust removes the boost kick while holding the boost
    // button still counts as full throttle (`Car.cpp:374-375`, `realThrottle = 1`), so the car
    // rolls up to throttle speed (~1000 uu/s in 1 s) instead of ~2300 uu/s.
    let mut no_boost_thrust = MechanicsConfig::default();
    no_boost_thrust.boost.accel_ground = 0.0;
    no_boost_thrust.boost.accel_air = 0.0;
    let mut coast = Simulation::new(no_boost_thrust.clone(), FlatFloor);
    coast.car.boost.amount = 100.0;
    coast.step_n(&CarControls::boost_only(), 120);
    assert!(
        coast.car.forward_speed() > 600.0 && coast.car.forward_speed() < 1300.0,
        "boost button = throttle without boost thrust: {}",
        coast.car.forward_speed()
    );
    assert!(coast.car.boost.amount < 100.0, "boost still drains");

    // Zeroing throttle as well leaves no thrust at all.
    let mut weak = no_boost_thrust.clone();
    weak.handling.throttle_accel = 0.0;
    let mut sim = Simulation::new(weak, FlatFloor);
    sim.car.boost.amount = 100.0;
    sim.step_n(&CarControls::boost_only(), 120);
    assert!(
        sim.car.forward_speed() < 1.0,
        "zero thrust: {}",
        sim.car.forward_speed()
    );
    assert!(sim.car.boost.amount < 100.0, "boost still drains");
}
