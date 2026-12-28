//! Example: a car holds boost on the ground for 2.0 seconds and prints its state every 0.25 s.
//!
//! Run with: `cargo run --example boost_2s -p rl_mechanics`
//!
//! Since Task 2 (ground movement) the boost also counts as full throttle, like RocketSim's
//! `Car.cpp:373-375` (`if (controls.boost && boost > 0) realThrottle = 1`). Reference values from
//! the RocketSim fixture `tests/fixtures/task2_octane.csv` (scenario `throttle_boost`, Octane,
//! flat floor, 120 Hz):
//! * boost after 2.0 s: `100 - (100/3) * 2 = 33.333` (`RLConst.h:56-57`)
//! * forward speed after 2.0 s: `2300.0 uu/s` — the `CAR_MAX_SPEED` cap (`RLConst.h:53`)
//! * supersonic from ~1.6 s on (`SUPERSONIC_START_SPEED = 2200`, `RLConst.h:69`)

use glam::Vec3;
use rl_mechanics::{step_car, CarControls, CarState, MechanicsConfig};

fn main() {
    let cfg = MechanicsConfig::default();
    let dt = cfg.tick_dt();
    let total_ticks = cfg.ticks(2.0);
    let print_every = cfg.ticks(0.25);

    // Car on the ground, facing world +X, full tank.
    let mut car = CarState {
        pos: Vec3::ZERO,
        is_on_ground: true,
        ..CarState::default()
    };
    car.boost.amount = cfg.boost.max;
    let controls = CarControls::boost_only();

    println!(
        "rl_mechanics — ground boost for 2.0 s @ {:.0} Hz (dt = {:.6} s, {} ticks)",
        cfg.tick_rate, dt, total_ticks
    );
    println!(
        "{:>5}  {:>6}  {:>10}  {:>15}  {:>13}  {:>9}  {:>10}",
        "tick", "t (s)", "boost", "speed (uu/s)", "x (uu)", "boosting", "supersonic"
    );

    for tick in 1..=total_ticks {
        step_car(&mut car, &controls, &cfg, dt);
        if tick % print_every == 0 || tick == 1 {
            println!(
                "{:>5}  {:>6.3}  {:>10.3}  {:>15.3}  {:>13.2}  {:>9}  {:>10}",
                tick,
                tick as f32 * dt,
                car.boost.amount,
                car.forward_speed(),
                car.pos.x,
                car.boost.is_boosting,
                car.is_supersonic
            );
        }
    }

    let expected_boost = cfg.boost.max - cfg.boost.used_per_second * 2.0;
    println!();
    println!(
        "final @ t = 2.000 s: boost = {:.4} (reference {:.4}), forward speed = {:.3} uu/s (reference 2300.000 uu/s), \
         supersonic = {}",
        car.boost.amount,
        expected_boost,
        car.forward_speed(),
        car.is_supersonic
    );
    println!(
        "with stock 1 uu = 1 cm that is {:.2} m/s; the unit-conversion layer lands in Task 5",
        car.forward_speed() * 0.01
    );
}
