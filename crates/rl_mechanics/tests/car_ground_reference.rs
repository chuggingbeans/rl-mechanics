//! Task 2 reference tests: ground car movement compared against RocketSim.
//!
//! Fixture: `tests/fixtures/task2_octane.csv` — produced by running the real RocketSim
//! (ZealanL/RocketSim v2.2.1 + Bullet, via rocketsim-rs) at 120 Hz with an Octane on a flat
//! floor. The generator is a dev-only tool and is not part of this crate; the CSV is the
//! reference. Columns: scenario,tick,t,x,y,z,vx,vy,vz,fx,fy,fz,on_ground,wheels,boost,boosting,
//! supersonic,handbrake.
//!
//! Tolerances are per scenario and documented next to each assertion: straight-line scenarios
//! hold within ~1-2 % of speed / a few dozen uu of position, steering within ~10-15 deg of yaw,
//! and the handbrake powerslide is checked qualitatively (the single-track model does not
//! reproduce Bullet's full four-wheel slip dynamics).

use glam::Vec3;
use rl_mechanics::{step_car, CarControls, CarState, MechanicsConfig};
use std::collections::HashMap;

#[derive(Debug, Clone)]
struct Row {
    tick: u32,
    x: f32,
    y: f32,
    vx: f32,
    vy: f32,
    fx: f32,
    fy: f32,
    boost: f32,
    handbrake_val: f32,
    supersonic: bool,
}

const FIXTURE: &str = include_str!("fixtures/task2_octane.csv");

fn fixture() -> HashMap<String, Vec<Row>> {
    let mut map: HashMap<String, Vec<Row>> = HashMap::new();
    for line in FIXTURE.lines().skip(1) {
        let c: Vec<&str> = line.split(',').collect();
        if c.len() < 18 {
            continue;
        }
        let row = Row {
            tick: c[1].parse().unwrap(),
            x: c[3].parse().unwrap(),
            y: c[4].parse().unwrap(),
            vx: c[6].parse().unwrap(),
            vy: c[7].parse().unwrap(),
            fx: c[9].parse().unwrap(),
            fy: c[10].parse().unwrap(),
            boost: c[14].parse().unwrap(),
            supersonic: c[16] == "1",
            handbrake_val: c[17].parse().unwrap(),
        };
        map.entry(c[0].to_string()).or_default().push(row);
    }
    map
}

fn controls_for(scenario: &str, tick_index: u32) -> CarControls {
    let mut c = CarControls::default();
    match scenario {
        "throttle_full" => c.throttle = 1.0,
        "throttle_boost" => {
            c.throttle = 1.0;
            c.boost = true;
        }
        "coast" => c.throttle = if tick_index < 180 { 1.0 } else { 0.0 },
        "brake" => c.throttle = if tick_index < 180 { 1.0 } else { -1.0 },
        "steer_from_rest" => {
            c.throttle = 1.0;
            c.steer = 1.0;
        }
        "steer_at_speed" => {
            c.throttle = 1.0;
            c.boost = tick_index < 150;
            c.steer = if tick_index < 150 { 0.0 } else { 1.0 };
        }
        "handbrake_turn" => {
            c.throttle = 1.0;
            c.steer = if tick_index < 150 { 0.0 } else { 1.0 };
            c.handbrake = tick_index >= 150;
        }
        "reverse" => c.throttle = -1.0,
        "tap_boost" => c.boost = tick_index < 2,
        _ => unreachable!("unknown scenario {scenario}"),
    }
    c
}

fn initial_car(scenario: &str) -> CarState {
    let mut car = CarState {
        // Core convention (Task 5): the flat-floor rest height of the car origin is z = 0.
        pos: Vec3::new(-3000.0, 3500.0, 0.0),
        is_on_ground: true,
        ..CarState::default()
    };
    car.boost.amount = match scenario {
        "throttle_boost" | "steer_at_speed" | "tap_boost" => 100.0,
        _ => 0.0,
    };
    car
}

fn run_scenario(rows: &[Row], scenario: &str) -> Vec<(Row, CarState)> {
    let cfg = MechanicsConfig::default();
    let dt = cfg.tick_dt();
    let mut car = initial_car(scenario);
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

fn yaw_deg(fx: f32, fy: f32) -> f32 {
    fy.atan2(fx).to_degrees()
}

fn wrap_deg(d: f32) -> f32 {
    (d + 180.0).rem_euclid(360.0) - 180.0
}

struct Err {
    pos: f32,
    speed: f32,
    yaw: f32,
}

fn errors(samples: &[(Row, CarState)]) -> Vec<(u32, Err)> {
    samples
        .iter()
        .map(|(r, s)| {
            let f = s.forward();
            let fspd = s.vel.dot(f);
            let ref_fspd = r.vx * r.fx + r.vy * r.fy;
            let e = Err {
                pos: ((s.pos.x - r.x).powi(2) + (s.pos.y - r.y).powi(2)).sqrt(),
                speed: (fspd - ref_fspd).abs(),
                yaw: wrap_deg(yaw_deg(f.x, f.y) - yaw_deg(r.fx, r.fy)).abs(),
            };
            (r.tick, e)
        })
        .collect()
}

fn max_err(samples: &[(Row, CarState)]) -> (f32, f32, f32) {
    let mut m = (0.0f32, 0.0f32, 0.0f32);
    for (_, e) in errors(samples) {
        m.0 = m.0.max(e.pos);
        m.1 = m.1.max(e.speed);
        m.2 = m.2.max(e.yaw);
    }
    m
}

fn check(rows: &[Row], scenario: &str, max_pos: f32, max_speed: f32, max_yaw: f32) -> Vec<(Row, CarState)> {
    let samples = run_scenario(rows, scenario);
    let (mp, ms, my) = max_err(&samples);
    assert!(
        mp <= max_pos && ms <= max_speed && my <= max_yaw,
        "{scenario}: max errors pos={mp:.1} uu (limit {max_pos}), speed={ms:.1} uu/s (limit {max_speed}), yaw={my:.1} deg (limit {max_yaw})"
    );
    samples
}

#[test]
fn throttle_full_matches_rocketsim() {
    let fx = fixture();
    let rows = &fx["throttle_full"];
    let samples = check(rows, "throttle_full", 20.0, 20.0, 0.01);
    let last = samples.last().unwrap();
    // Terminal forward speed from DRIVE_SPEED_TORQUE_FACTOR_CURVE (RLConst.h:447-453): 1410 uu/s.
    assert!((last.1.forward_speed() - 1410.0).abs() < 3.0, "top speed {}", last.1.forward_speed());
    assert!(!last.1.is_supersonic);
}

#[test]
fn throttle_boost_matches_rocketsim() {
    let fx = fixture();
    let rows = &fx["throttle_boost"];
    let samples = check(rows, "throttle_boost", 25.0, 25.0, 0.01);
    for (r, s) in &samples {
        assert!((s.boost.amount - r.boost).abs() < 0.5, "boost at tick {}: {} vs {}", r.tick, s.boost.amount, r.boost);
        if r.tick >= 180 {
            assert_eq!(s.is_supersonic, r.supersonic, "supersonic flag at tick {}", r.tick);
        }
    }
    let last = samples.last().unwrap();
    assert!((last.1.forward_speed() - 2300.0).abs() < 1.0, "CAR_MAX_SPEED cap (RLConst.h:53)");
}

#[test]
fn coast_and_brake_match_rocketsim() {
    let fx = fixture();
    check(&fx["coast"], "coast", 20.0, 20.0, 0.01);
    check(&fx["brake"], "brake", 25.0, 45.0, 0.01);
}

#[test]
fn reverse_matches_rocketsim() {
    let fx = fixture();
    let samples = check(&fx["reverse"], "reverse", 20.0, 20.0, 0.01);
    let last = samples.last().unwrap();
    assert!(last.1.forward_speed() < -1100.0, "reversing, got {}", last.1.forward_speed());
}

#[test]
fn steer_from_rest_matches_rocketsim() {
    let fx = fixture();
    let rows = &fx["steer_from_rest"];
    let samples = check(rows, "steer_from_rest", 170.0, 45.0, 18.0);
    // +steer turns left (yaw increases, toward +Y): by 0.75 s the car has moved toward +Y, and
    // after the U-turn it comes back around toward -X.
    let at_075 = samples.iter().find(|(r, _)| r.tick == 90).unwrap();
    let last = samples.last().unwrap();
    assert!(at_075.1.pos.y > 3600.0, "turned toward +Y, y={}", at_075.1.pos.y);
    assert!(last.1.pos.x < -3000.0, "came back around toward -X, x={}", last.1.pos.x);
}

#[test]
fn steer_at_speed_matches_rocketsim() {
    let fx = fixture();
    let rows = &fx["steer_at_speed"];
    let samples = check(rows, "steer_at_speed", 120.0, 100.0, 12.0);
    // Turning at speed scrubs forward speed: from ~1865 uu/s at 1.25 s the fixture drops to ~1416 by 2.75 s.
    let at_125 = samples.iter().find(|(r, _)| r.tick == 150).unwrap();
    let last = samples.last().unwrap();
    let drop = at_125.1.forward_speed() - last.1.forward_speed();
    assert!(drop > 250.0 && drop < 600.0, "turn scrub speed drop {drop} uu/s");
}

#[test]
fn handbrake_powerslide_slides_and_spins() {
    let fx = fixture();
    let rows = &fx["handbrake_turn"];
    let samples = run_scenario(rows, "handbrake_turn");
    let at = |tick: u32| &samples.iter().find(|(r, _)| r.tick == tick).unwrap().1;
    let s150 = at(150);
    let s180 = at(180);
    let s210 = at(210);
    let s240 = at(240);

    // The handbrake value ramps at POWERSLIDE_RISE_RATE = 5/s (RLConst.h:81) and reaches 1 in 0.2 s.
    let r180 = &samples.iter().find(|(r, _)| r.tick == 180).unwrap().0;
    assert!(r180.handbrake_val > 0.99, "fixture handbrake_value is 1 by tick 180");
    assert!((s180.handbrake_val - 1.0).abs() < 0.05, "handbrake_val {}", s180.handbrake_val);

    // Yaw: compared loosely with the fixture (single-track approximation of Bullet's 4-wheel slide).
    let yaw180 = yaw_deg(s180.forward().x, s180.forward().y);
    let yaw240 = yaw_deg(s240.forward().x, s240.forward().y).rem_euclid(360.0);
    assert!((yaw180 - 28.8).abs() < 22.0, "yaw after 0.25 s of handbrake: {yaw180:.1} (fixture 28.8)");
    assert!(yaw240 > 120.0, "car spins far more than a normal turn: yaw240={yaw240:.1}");

    // Sliding: large sideways body velocity while powersliding.
    let left = Vec3::new(-s210.forward().y, s210.forward().x, 0.0);
    let v_lat = s210.vel.dot(left).abs();
    assert!(v_lat > 150.0, "sliding sideways, |v_lat|={v_lat:.1}");

    // Speed is scrubbed hard by the slide: forward speed at 2.0 s is well below the 1129 uu/s entry speed.
    let fspd150 = s150.forward_speed();
    let fspd240 = s240.forward_speed();
    assert!(fspd150 > 1000.0 && fspd240 < 0.6 * fspd150, "fspd150={fspd150:.1} fspd240={fspd240:.1}");
}

#[test]
fn tap_boost_matches_rocketsim() {
    let fx = fixture();
    let rows = &fx["tap_boost"];
    let samples = run_scenario(rows, "tap_boost");
    let (r, s) = samples.last().unwrap();
    assert!((s.boost.amount - r.boost).abs() < 0.15, "boost {} vs {}", s.boost.amount, r.boost);
    assert!((s.pos.x - r.x).abs() < 3.0 && (s.pos.y - r.y).abs() < 0.5, "pos {} vs ({},{})", s.pos.x, r.x, r.y);
    assert!(s.forward_speed().abs() < 3.0, "came to rest, got {}", s.forward_speed());
}

#[test]
fn handling_config_override_retunes_the_car() {
    // Same controls, different HandlingConfig → different behaviour, no code changes.
    let dt = 1.0 / 120.0;
    let drive = |cfg: &MechanicsConfig| {
        let mut car = CarState { pos: Vec3::ZERO, is_on_ground: true, ..CarState::default() };
        let ctl = CarControls { throttle: 1.0, steer: 1.0, ..Default::default() };
        for _ in 0..120 {
            step_car(&mut car, &ctl, cfg, dt);
        }
        car
    };
    let stock = drive(&MechanicsConfig::default());

    let mut slow_steer = MechanicsConfig::default();
    slow_steer.handling.wheelbase = 170.0; // double the wheelbase halves the yaw rate
    let wide = drive(&slow_steer);
    let yaw_stock = stock.forward().y.atan2(stock.forward().x);
    let yaw_wide = wide.forward().y.atan2(wide.forward().x);
    assert!(yaw_wide < yaw_stock * 0.75, "yaw stock {yaw_stock:.2} wide {yaw_wide:.2}");

    let mut weak = MechanicsConfig::default();
    weak.handling.throttle_accel = 800.0;
    let slow = drive(&weak);
    assert!(slow.pos.x.abs() < stock.pos.x.abs() * 0.9 || slow.forward_speed() < stock.forward_speed() * 0.9);
}
