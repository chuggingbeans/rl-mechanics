//! Task 4 reference tests: ball physics vs RocketSim.
//!
//! Fixture: `tests/fixtures/task4_ball.csv`, recorded from RocketSim v2.2.1 + Bullet (soccar ball,
//! flat floor, 120 Hz): columns scenario,tick,t,x,y,z,vx,vy,vz,wx,wy,wz.
//!
//! The fixture's ball rests at z = 93.15 uu (`BALL_REST_Z`, radius + Bullet contact margin); the
//! core's rest height is the pure radius 91.25 uu, so reference heights are shifted by −1.9 uu.
//!
//! Bullet resolves mesh contacts with its sequential-impulse solver, which can delay a bounce by
//! one tick at the contact boundary. Velocity/angular-velocity comparisons therefore skip the
//! ticks right around a reference bounce; positions are compared on every tick.

use glam::Vec3;
use rl_mechanics::{step_ball, BallConfig, BallState, MechanicsConfig};
use std::collections::HashMap;

const REST_OFFSET: f32 = rl_mechanics::consts::BALL_REST_Z - rl_mechanics::consts::BALL_COLLISION_RADIUS_SOCCAR;

#[derive(Debug, Clone)]
struct Row {
    tick: u32,
    pos: Vec3,
    vel: Vec3,
    ang: Vec3,
}

const FIXTURE: &str = include_str!("fixtures/task4_ball.csv");

fn fixture() -> HashMap<String, Vec<Row>> {
    let mut map: HashMap<String, Vec<Row>> = HashMap::new();
    for line in FIXTURE.lines().skip(1) {
        let c: Vec<&str> = line.split(',').collect();
        if c.len() < 12 {
            continue;
        }
        let f = |i: usize| -> f32 { c[i].parse().unwrap() };
        let row = Row {
            tick: c[1].parse().unwrap(),
            pos: Vec3::new(f(3), f(4), f(5) - REST_OFFSET),
            vel: Vec3::new(f(6), f(7), f(8)),
            ang: Vec3::new(f(9), f(10), f(11)),
        };
        map.entry(c[0].to_string()).or_default().push(row);
    }
    map
}

fn initial_state(scenario: &str) -> BallState {
    let r = rl_mechanics::consts::BALL_COLLISION_RADIUS_SOCCAR;
    let (pos, vel, ang) = match scenario {
        "drop" => (Vec3::new(0.0, 0.0, r + 1500.0), Vec3::new(0.0, 0.0, -1.0), Vec3::ZERO),
        "throw" => (Vec3::new(-2000.0, 0.0, r), Vec3::new(1500.0, 0.0, 0.0), Vec3::ZERO),
        "throw_arc" => (Vec3::new(-2500.0, 0.0, r), Vec3::new(900.0, 200.0, 700.0), Vec3::ZERO),
        "throw_spin_back" => (Vec3::new(-2000.0, 0.0, r), Vec3::new(1200.0, 0.0, 0.0), Vec3::new(0.0, -6.0, 0.0)),
        "throw_spin_top" => (Vec3::new(-2000.0, 0.0, r), Vec3::new(1200.0, 0.0, 0.0), Vec3::new(0.0, 6.0, 0.0)),
        "max_speed" => (Vec3::new(-2000.0, 0.0, r), Vec3::new(8000.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 20.0)),
        "bounce_spin" => (Vec3::new(0.0, 0.0, r + 600.0), Vec3::ZERO, Vec3::new(3.0, 0.0, 0.0)),
        _ => unreachable!("unknown scenario {scenario}"),
    };
    BallState { pos, vel, ang_vel: ang }
}

/// Ticks in the reference within `radius` of a bounce (vertical velocity reverses or the velocity
/// jumps abruptly), where Bullet's contact solver may act one tick earlier or later than the core.
fn bounce_neighborhood(rows: &[Row], radius: u32) -> Vec<u32> {
    let mut bounces = Vec::new();
    for w in rows.windows(2) {
        let (a, b) = (&w[0], &w[1]);
        let flip = a.vel.z < -30.0 && b.vel.z > 10.0;
        let jump = (b.vel - a.vel).length() > 120.0 && a.pos.z < 400.0;
        if flip || jump {
            bounces.push(b.tick);
        }
    }
    let mut out = Vec::new();
    for b in bounces {
        for t in b.saturating_sub(radius)..=b + radius {
            out.push(t);
        }
    }
    out
}

struct Summary {
    pos: f32,
    vel: f32,
    ang: f32,
    ticks: usize,
}

fn compare(rows: &[Row], scenario: &str) -> (Vec<(Row, BallState)>, Summary) {
    let cfg = MechanicsConfig::default();
    let dt = cfg.tick_dt();
    let mut ball = initial_state(scenario);
    let skip = bounce_neighborhood(rows, 4);
    let mut samples = Vec::new();
    let mut sum = Summary { pos: 0.0, vel: 0.0, ang: 0.0, ticks: 0 };
    let mut ri = 0;
    let max_tick = rows.last().unwrap().tick;
    for tick in 0..=max_tick {
        if tick > 0 {
            step_ball(&mut ball, &cfg, dt);
        }
        while ri < rows.len() && rows[ri].tick == tick {
            let r = &rows[ri];
            let pe = (ball.pos - r.pos).length();
            sum.pos = sum.pos.max(pe);
            if !skip.contains(&tick) {
                sum.vel = sum.vel.max((ball.vel - r.vel).length());
                sum.ang = sum.ang.max((ball.ang_vel - r.ang).length());
                sum.ticks += 1;
            }
            samples.push((r.clone(), ball));
            ri += 1;
        }
    }
    (samples, sum)
}

fn check(rows: &[Row], scenario: &str, max_pos: f32, max_vel: f32, max_ang: f32) -> Vec<(Row, BallState)> {
    let (samples, s) = compare(rows, scenario);
    eprintln!(
        "{scenario:<16} pos={:.2}/{max_pos} uu   vel={:.2}/{max_vel} uu/s   ang={:.3}/{max_ang} rad/s   (vel/ang on {} non-bounce ticks)",
        s.pos, s.vel, s.ang, s.ticks
    );
    assert!(s.pos <= max_pos, "{scenario}: max position error {:.2} uu (limit {max_pos})", s.pos);
    assert!(s.vel <= max_vel, "{scenario}: max velocity error {:.2} uu/s (limit {max_vel})", s.vel);
    assert!(s.ang <= max_ang, "{scenario}: max angular-velocity error {:.3} rad/s (limit {max_ang})", s.ang);
    samples
}

#[test]
fn drop_bounces_match_rocketsim() {
    let fx = fixture();
    let samples = check(&fx["drop"], "drop", 12.0, 25.0, 0.05);
    // First impact: the ball is falling at ~1050 uu/s and rebounds at ~0.6x (BALL_RESTITUTION, RLConst.h:47).
    let impact = samples
        .iter()
        .zip(samples.iter().skip(1))
        .find(|(a, b)| a.1.vel.z < -300.0 && b.1.vel.z > 50.0)
        .expect("ball bounces");
    let ratio = impact.1 .1.vel.z / -impact.0 .1.vel.z;
    assert!((ratio - 0.6).abs() < 0.08, "restitution ratio {ratio:.3} (≈0.6)");
    // It keeps bouncing and stays inside the floor (never sinks more than a millimetre below the rest height).
    let r = rl_mechanics::consts::BALL_COLLISION_RADIUS_SOCCAR;
    assert!(samples.iter().all(|(_, b)| b.pos.z >= r - 0.01), "ball never tunnels through the floor");
}

#[test]
fn flat_throw_rolls_and_matches_rocketsim() {
    let fx = fixture();
    let samples = check(&fx["throw"], "throw", 10.0, 8.0, 0.05);
    let last = &samples.last().unwrap().1;
    // Sliding on the floor converts into a roll: the fixture ends at vx ≈ 716.7 uu/s with ω capped at 6 rad/s.
    assert!((last.vel.x - 716.7).abs() < 8.0, "final roll speed {}", last.vel.x);
    assert!((last.ang_vel.y - 6.0).abs() < 0.05, "spin at BALL_MAX_ANG_SPEED cap: {}", last.ang_vel.y);
}

#[test]
fn arc_and_spin_throws_match_rocketsim() {
    let fx = fixture();
    let arc = check(&fx["throw_arc"], "throw_arc", 14.0, 25.0, 0.05);
    check(&fx["throw_spin_back"], "throw_spin_back", 10.0, 8.0, 0.05);
    check(&fx["throw_spin_top"], "throw_spin_top", 10.0, 8.0, 0.05);
    // The arcing ball bounces forward and ends moving in +x/+y like the fixture (586.7, 130.4) uu/s.
    let last = &arc.last().unwrap().1;
    assert!((last.vel.x - 586.7).abs() < 12.0 && (last.vel.y - 130.4).abs() < 12.0, "arc final vel {:?}", last.vel);
}

#[test]
fn max_speed_and_max_spin_clamps_match_rocketsim() {
    let fx = fixture();
    let samples = check(&fx["max_speed"], "max_speed", 3.0, 3.0, 0.1);
    let first = &samples.iter().find(|(r, _)| r.tick == 2).unwrap().1;
    // |vel| clamped to BALL_MAX_SPEED (6000, RLConst.h:54), |ang_vel| clamped to BALL_MAX_ANG_SPEED (6, RLConst.h:44).
    assert!(first.vel.length() <= 6000.0 + 1e-3, "speed clamp {}", first.vel.length());
    assert!((first.vel.length() - 6000.0).abs() < 30.0, "fast ball: {}", first.vel.length());
    assert!(first.ang_vel.length() <= 6.0 + 1e-4, "spin clamp {}", first.ang_vel.length());
}

#[test]
fn spin_curves_the_bounce_like_rocketsim() {
    let fx = fixture();
    let samples = check(&fx["bounce_spin"], "bounce_spin", 10.0, 30.0, 0.08);
    let last = &samples.last().unwrap().1;
    // Side spin about +X makes the bounced ball veer toward -Y (fixture: vy ≈ -75.6 uu/s, final y ≈ -87).
    assert!(last.vel.y < -50.0, "spin-induced sideways velocity {}", last.vel.y);
    assert!((last.vel.y - (-75.6)).abs() < 15.0, "sideways velocity {} vs fixture -75.6", last.vel.y);
    assert!((last.pos.y - (-87.1)).abs() < 15.0, "sideways drift {} vs fixture -87.1", last.pos.y);
}

#[test]
fn ball_config_override_retunes_the_ball() {
    let dt = 1.0 / 120.0;
    let run = |cfg: &MechanicsConfig| {
        let r = cfg.ball.radius;
        let mut ball = BallState { pos: Vec3::new(0.0, 0.0, r + 500.0), ..Default::default() };
        // Drop from 500 uu: the first impact happens after ~0.55 s (66 ticks); track the highest rebound speed.
        let mut max_up = 0.0f32;
        for tick in 0..240 {
            step_ball(&mut ball, cfg, dt);
            if tick > 60 {
                max_up = max_up.max(ball.vel.z);
            }
        }
        max_up
    };
    let stock = run(&MechanicsConfig::default());
    assert!(stock > 200.0, "stock restitution bounces (rebound {stock} uu/s)");
    let mut dead = MechanicsConfig::default();
    dead.ball.restitution = 0.0;
    let dead_v = run(&dead);
    assert!(dead_v < 8.0, "no restitution → no rebound, got {dead_v}");
    let mut bouncy = MechanicsConfig::default();
    bouncy.ball.restitution = 0.95;
    let bouncy_v = run(&bouncy);
    assert!(bouncy_v > stock * 1.3, "more restitution → higher rebound: {bouncy_v} vs {stock}");

    let mut heavy = MechanicsConfig::default();
    heavy.ball.drag = 0.5;
    let mut b1 = BallState { pos: Vec3::new(0.0, 0.0, 1000.0), vel: Vec3::new(500.0, 0.0, 0.0), ..Default::default() };
    let mut b2 = b1;
    for _ in 0..120 {
        step_ball(&mut b1, &MechanicsConfig::default(), dt);
        step_ball(&mut b2, &heavy, dt);
    }
    assert!(b2.vel.x < b1.vel.x * 0.8, "more drag slows the ball: {} vs {}", b2.vel.x, b1.vel.x);

    let _ = BallConfig::default();
}
