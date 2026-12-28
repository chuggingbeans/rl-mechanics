//! Task 3 reference tests: jump, double jump, dodge (flip) and aerial control vs RocketSim.
//!
//! Fixture: `tests/fixtures/task3_octane.csv`, recorded from RocketSim v2.2.1 + Bullet (Octane,
//! flat floor, 120 Hz). The fixture starts the car resting at z = 17 uu (`CAR_SPAWN_REST_Z`,
//! `RLConst.h:141`); the core's flat floor is z = 0, so reference heights are shifted by −17.

use glam::{Quat, Vec3};
use rl_mechanics::{step_car, CarControls, CarState, MechanicsConfig};
use std::collections::HashMap;

#[derive(Debug, Clone)]
struct Row {
    tick: u32,
    x: f32,
    y: f32,
    z: f32,
    vx: f32,
    vy: f32,
    vz: f32,
    fx: f32,
    fy: f32,
    fz: f32,
    ux: f32,
    uy: f32,
    uz: f32,
    wx: f32,
    wy: f32,
    wz: f32,
    on_ground: bool,
    has_flipped: bool,
    has_jumped: bool,
}

const REST_Z: f32 = 17.0; // CAR_SPAWN_REST_Z, RLConst.h:141

const FIXTURE: &str = include_str!("fixtures/task3_octane.csv");

fn fixture() -> HashMap<String, Vec<Row>> {
    let mut map: HashMap<String, Vec<Row>> = HashMap::new();
    for line in FIXTURE.lines().skip(1) {
        let c: Vec<&str> = line.split(',').collect();
        if c.len() < 28 {
            continue;
        }
        let f = |i: usize| -> f32 { c[i].parse().unwrap() };
        let row = Row {
            tick: c[1].parse().unwrap(),
            x: f(3), y: f(4), z: f(5),
            vx: f(6), vy: f(7), vz: f(8),
            fx: f(9), fy: f(10), fz: f(11),
            ux: f(15), uy: f(16), uz: f(17),
            wx: f(18), wy: f(19), wz: f(20),
            on_ground: c[21] == "1",
            has_flipped: c[26] == "1",
            has_jumped: c[24] == "1",
        };
        map.entry(c[0].to_string()).or_default().push(row);
    }
    map
}

fn controls_for(scenario: &str, t: u32) -> CarControls {
    let mut c = CarControls::default();
    match scenario {
        "jump_tap" => c.jump = t < 2,
        "jump_hold" => c.jump = t < 40,
        "double_jump" => c.jump = t < 2 || (29..31).contains(&t),
        "dodge_forward" => {
            c.jump = t < 2 || (19..22).contains(&t);
            c.pitch = if (19..30).contains(&t) { -1.0 } else { 0.0 };
        }
        "dodge_back" => {
            c.jump = t < 2 || (19..22).contains(&t);
            c.pitch = if (19..30).contains(&t) { 1.0 } else { 0.0 };
        }
        "dodge_yaw_pos" => {
            c.jump = t < 2 || (19..22).contains(&t);
            c.yaw = if (19..30).contains(&t) { 1.0 } else { 0.0 };
        }
        "dodge_yaw_neg" => {
            c.jump = t < 2 || (19..22).contains(&t);
            c.yaw = if (19..30).contains(&t) { -1.0 } else { 0.0 };
        }
        "air_pitch" => {
            c.jump = t < 2;
            c.pitch = if (10..70).contains(&t) { 1.0 } else { 0.0 };
        }
        "air_yaw" => {
            c.jump = t < 2;
            c.yaw = if (10..70).contains(&t) { 1.0 } else { 0.0 };
        }
        "air_roll" => {
            c.jump = t < 2;
            c.roll = if (10..70).contains(&t) { 1.0 } else { 0.0 };
        }
        "air_throttle" => {
            c.jump = t < 2;
            c.throttle = if (10..70).contains(&t) { 1.0 } else { 0.0 };
        }
        _ => unreachable!("unknown scenario {scenario}"),
    }
    c
}

fn run_scenario(rows: &[Row], scenario: &str) -> Vec<(Row, CarState)> {
    let cfg = MechanicsConfig::default();
    let dt = cfg.tick_dt();
    let mut car = CarState {
        pos: Vec3::new(-3000.0, 3500.0, 0.0),
        is_on_ground: true,
        ..CarState::default()
    };
    let max_tick = rows.iter().map(|r| r.tick).max().unwrap();
    let mut out = Vec::new();
    let mut ri = 0;
    while ri < rows.len() && rows[ri].tick == 0 {
        out.push((rows[ri].clone(), car.clone()));
        ri += 1;
    }
    for tick in 1..=max_tick {
        let ctl = controls_for(scenario, tick - 1);
        step_car(&mut car, &ctl, &cfg, dt);
        while ri < rows.len() && rows[ri].tick == tick {
            out.push((rows[ri].clone(), car.clone()));
            ri += 1;
        }
    }
    out
}

fn angle_between(a: Vec3, b: Vec3) -> f32 {
    a.normalize_or_zero().dot(b.normalize_or_zero()).clamp(-1.0, 1.0).acos().to_degrees()
}

#[derive(Debug, Default, Clone, Copy)]
struct ErrSummary {
    pos: f32,
    vel: f32,
    fwd_deg: f32,
    up_deg: f32,
    ang_vel: f32,
    ground_mismatch: u32,
}

fn errors(samples: &[(Row, CarState)]) -> Vec<(u32, ErrSummary)> {
    samples
        .iter()
        .map(|(r, s)| {
            let ref_fwd = Vec3::new(r.fx, r.fy, r.fz);
            let ref_up = Vec3::new(r.ux, r.uy, r.uz);
            let ref_vel = Vec3::new(r.vx, r.vy, r.vz);
            let ref_w = Vec3::new(r.wx, r.wy, r.wz);
            let model_pos = Vec3::new(s.pos.x - r.x, s.pos.y - r.y, (s.pos.z + REST_Z) - r.z);
            let e = ErrSummary {
                pos: model_pos.length(),
                vel: (s.vel - ref_vel).length(),
                fwd_deg: angle_between(s.forward(), ref_fwd),
                up_deg: angle_between(s.up(), ref_up),
                ang_vel: (s.ang_vel - ref_w).length(),
                ground_mismatch: if s.is_on_ground == r.on_ground { 0 } else { 1 },
            };
            (r.tick, e)
        })
        .collect()
}

fn run(rows: &[Row], scenario: &str) -> (Vec<(Row, CarState)>, ErrSummary) {
    let samples = run_scenario(rows, scenario);
    let mut m = ErrSummary::default();
    for (_, e) in errors(&samples) {
        m.pos = m.pos.max(e.pos);
        m.vel = m.vel.max(e.vel);
        m.fwd_deg = m.fwd_deg.max(e.fwd_deg);
        m.up_deg = m.up_deg.max(e.up_deg);
        m.ang_vel = m.ang_vel.max(e.ang_vel);
        m.ground_mismatch += e.ground_mismatch;
    }
    (samples, m)
}

fn check(rows: &[Row], scenario: &str, max_pos: f32, max_vel: f32, max_angle: f32, max_ang_vel: f32) -> Vec<(Row, CarState)> {
    let (samples, m) = run(rows, scenario);
    eprintln!(
        "{scenario:<15} pos={:.1}/{max_pos} vel={:.1}/{max_vel} fwd={:.1}/{max_angle} deg up={:.1} angvel={:.2}/{max_ang_vel} ground_mismatch={}",
        m.pos, m.vel, m.fwd_deg, m.up_deg, m.ang_vel, m.ground_mismatch
    );
    assert!(m.pos <= max_pos, "{scenario}: max position error {:.1} uu (limit {max_pos})", m.pos);
    assert!(m.vel <= max_vel, "{scenario}: max velocity error {:.1} uu/s (limit {max_vel})", m.vel);
    assert!(m.fwd_deg <= max_angle && m.up_deg <= max_angle, "{scenario}: orientation error fwd={:.1} up={:.1} deg (limit {max_angle})", m.fwd_deg, m.up_deg);
    assert!(m.ang_vel <= max_ang_vel, "{scenario}: max angular-velocity error {:.2} rad/s (limit {max_ang_vel})", m.ang_vel);
    samples
}

/// Compare only the ticks up to (and including) `until_tick`: used for dodges, where the real car
/// then hits the floor with its 3D hitbox (nose/tail/wheels) and Bullet resolves contact & bounce,
/// while this core only lands the car origin (box-vs-floor collisions come with Task 5's
/// CollisionWorld). Within the flight window the model matches RocketSim closely.
fn check_until(rows: &[Row], scenario: &str, until_tick: u32, max_pos: f32, max_vel: f32, max_angle: f32, max_ang_vel: f32) -> Vec<(Row, CarState)> {
    let window: Vec<Row> = rows.iter().filter(|r| r.tick <= until_tick).cloned().collect();
    let (samples, m) = run(&window, scenario);
    eprintln!(
        "{scenario:<15} [t<={until_tick}] pos={:.1}/{max_pos} vel={:.1}/{max_vel} fwd={:.1}/{max_angle} deg up={:.1} angvel={:.2}/{max_ang_vel}",
        m.pos, m.vel, m.fwd_deg, m.up_deg, m.ang_vel
    );
    assert!(m.pos <= max_pos, "{scenario}: max position error {:.1} uu (limit {max_pos}) up to tick {until_tick}", m.pos);
    assert!(m.vel <= max_vel, "{scenario}: max velocity error {:.1} uu/s (limit {max_vel})", m.vel);
    assert!(m.fwd_deg <= max_angle && m.up_deg <= max_angle, "{scenario}: orientation error fwd={:.1} up={:.1} deg (limit {max_angle})", m.fwd_deg, m.up_deg);
    assert!(m.ang_vel <= max_ang_vel, "{scenario}: max angular-velocity error {:.2} rad/s (limit {max_ang_vel})", m.ang_vel);
    samples
}

#[test]
fn jump_tap_matches_rocketsim() {
    let fx = fixture();
    let samples = check(&fx["jump_tap"], "jump_tap", 5.0, 12.0, 1.5, 0.5);
    let last = samples.last().unwrap();
    assert!(!last.1.is_on_ground, "still airborne at 0.75 s");
    assert!(last.1.has_jumped && last.0.has_jumped, "jump flag set");
}

#[test]
fn jump_hold_matches_rocketsim() {
    let fx = fixture();
    let samples = check(&fx["jump_hold"], "jump_hold", 6.0, 12.0, 1.5, 0.5);
    let peak_hold = samples.iter().max_by(|a, b| a.1.pos.z.partial_cmp(&b.1.pos.z).unwrap()).unwrap();
    assert!(peak_hold.1.pos.z > 200.0, "full held jump gets high, z={}", peak_hold.1.pos.z);
}

#[test]
fn double_jump_matches_rocketsim() {
    let fx = fixture();
    let samples = check(&fx["double_jump"], "double_jump", 6.0, 14.0, 1.5, 0.5);
    let last = samples.last().unwrap();
    assert!(last.1.has_double_jumped, "double jump flag set");
    assert!(!last.1.has_flipped);
}

#[test]
fn forward_and_back_dodges_match_rocketsim() {
    let fx = fixture();
    // Windows end before the real car's 3D hitbox hits the floor (forward nose-dive: tick ~49;
    // backward tail-dive: tick ~82). The flat-floor core only lands the car origin, so box-vs-floor
    // contact and the resulting bounces are out of scope until Task 5's CollisionWorld.
    let fwd = check_until(&fx["dodge_forward"], "dodge_forward", 48, 12.0, 35.0, 6.0, 0.6);
    let back = check_until(&fx["dodge_back"], "dodge_back", 80, 25.0, 35.0, 8.0, 0.6);
    // Forward dodge throws the car forward (+X), back dodge backward (-X) from a standstill.
    assert!(fwd.last().unwrap().1.pos.x > -2990.0, "forward dodge moved forward: {}", fwd.last().unwrap().1.pos.x);
    assert!(back.last().unwrap().1.pos.x < -3250.0, "back dodge moved backward: {}", back.last().unwrap().1.pos.x);
    assert!(fwd.last().unwrap().1.has_flipped && back.last().unwrap().1.has_flipped);
    assert!(fwd.last().unwrap().0.has_flipped && back.last().unwrap().0.has_flipped, "fixture dodges are flips");
    assert!(!fwd.last().unwrap().1.has_double_jumped);
}

#[test]
fn side_dodges_match_rocketsim() {
    let fx = fixture();
    // Side dodges stay airborne until the full roll finishes (~tick 138); compare through tick 130.
    let pos = check_until(&fx["dodge_yaw_pos"], "dodge_yaw_pos", 130, 8.0, 12.0, 3.0, 0.4);
    let neg = check_until(&fx["dodge_yaw_neg"], "dodge_yaw_neg", 130, 8.0, 12.0, 3.0, 0.4);
    // yaw +1 dodge goes toward +Y, yaw -1 toward -Y (fixture: +4036 vs 2964 at 1.25 s).
    assert!(pos.last().unwrap().1.pos.y > 3900.0, "left-ish dodge: {}", pos.last().unwrap().1.pos.y);
    assert!(neg.last().unwrap().1.pos.y < 3100.0, "right-ish dodge: {}", neg.last().unwrap().1.pos.y);
    // Both side dodges end up back on the flat floor once the roll is done.
    let full_pos = run_scenario(&fx["dodge_yaw_pos"], "dodge_yaw_pos");
    assert!(full_pos.last().unwrap().1.is_on_ground, "lands after the side dodge");
}

#[test]
fn air_pitch_yaw_roll_match_rocketsim() {
    let fx = fixture();
    let p = check(&fx["air_pitch"], "air_pitch", 5.0, 12.0, 12.0, 0.8);
    let y = check(&fx["air_yaw"], "air_yaw", 5.0, 12.0, 12.0, 0.8);
    let r = check(&fx["air_roll"], "air_roll", 5.0, 12.0, 12.0, 0.9);
    // Pitch input rotates the nose down/up (forward.z becomes clearly non-zero), yaw turns the heading,
    // roll banks the up vector while the heading stays put.
    assert!(p.last().unwrap().1.forward().z > 0.5, "pitch+1 raises the nose (fixture forward.z = 0.77): {}", p.last().unwrap().1.forward().z);
    assert!(y.last().unwrap().1.forward().y.abs() > 0.6, "yaw turned the heading: {:?}", y.last().unwrap().1.forward());
    // Roll rotates the up vector about the forward axis while the forward vector stays put.
    let r_last = &r.last().unwrap().1;
    assert!(r_last.up().z < -0.8, "roll banked the car about its forward axis (fixture up.z = -0.97): up={:?}", r_last.up());
    assert!(r_last.forward().x > 0.9, "roll keeps the heading: fwd={:?}", r_last.forward());
}

#[test]
fn air_throttle_matches_rocketsim() {
    let fx = fixture();
    let samples = check(&fx["air_throttle"], "air_throttle", 5.0, 12.0, 1.5, 0.5);
    let last = samples.last().unwrap();
    // THROTTLE_AIR_ACCEL = 200/3 uu/s² for 0.5 s → ~33 uu/s of forward speed (fixture 34.7).
    assert!(last.1.vel.x > 25.0, "air throttle pushed forward: {}", last.1.vel.x);
}

#[test]
fn air_config_override_retunes_jump_and_dodge() {
    let dt = 1.0 / 120.0;
    let run_jump = |cfg: &MechanicsConfig| {
        let mut car = CarState { pos: Vec3::ZERO, is_on_ground: true, ..CarState::default() };
        let ctl = CarControls { jump: true, ..Default::default() };
        for _ in 0..10 {
            step_car(&mut car, &ctl, cfg, dt);
        }
        (car.pos.z, car.vel.z)
    };
    let (z_stock, _) = run_jump(&MechanicsConfig::default());
    let mut weak = MechanicsConfig::default();
    weak.air.jump_accel = 0.0;
    weak.air.jump_immediate_force = 150.0;
    let (z_weak, _) = run_jump(&weak);
    assert!(z_weak < z_stock * 0.7, "weaker jump config gives lower jump: {z_weak} vs {z_stock}");

    // Rotating the car before the jump sends it along its own up axis.
    let mut cfg = MechanicsConfig::default();
    cfg.gravity = Vec3::ZERO;
    let mut car = CarState { pos: Vec3::ZERO, is_on_ground: true, ..CarState::default() };
    car.rot = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2); // up now points toward -Y? (rotated about X)
    let up = car.up();
    step_car(&mut car, &CarControls { jump: true, ..Default::default() }, &cfg, dt);
    let v_perp = car.vel - up * car.vel.dot(up);
    assert!(car.vel.dot(up) > 0.0, "jump impulse along the car's up axis");
    assert!(v_perp.length() < 1e-3, "no jump velocity off the up axis: {v_perp:?}");
}

