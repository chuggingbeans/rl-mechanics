//! Task 1 example: a car holds boost on the ground for 2.0 seconds and prints its state.
//!
//! Run with: `cargo run --example boost_2s -p rl_mechanics`
//!
//! Reference values (stock Rocket League constants, cited in `src/consts.rs`):
//! * boost drain: `BOOST_USED_PER_SECOND = 100/3` (`RLConst.h:57`) → after 2 s: 100 - 66.667 = 33.333
//! * ground boost accel: `BOOST_ACCEL_GROUND = 2975/3` (`RLConst.h:59`) → after 2 s: 1983.333 uu/s
//! * still below `SUPERSONIC_START_SPEED` (2200, `RLConst.h:69`) after 2 s.

use glam::Vec3;
use rl_mechanics::{consts, step_car, CarControls, CarState, MechanicsConfig};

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
        "rl_mechanics — Task 1 example: ground boost for 2.0 s @ {:.0} Hz (dt = {:.6} s, {} ticks)",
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
    let expected_speed = cfg.boost.accel_ground * 2.0;
    println!();
    println!(
        "final @ t = 2.000 s: boost = {:.4} (reference {:.4}), forward speed = {:.4} uu/s (reference {:.4} uu/s), \
         supersonic = {}",
        car.boost.amount,
        expected_boost,
        car.forward_speed(),
        expected_speed,
        car.is_supersonic
    );
    println!(
        "with stock 1 uu = 1 cm that is {:.2} m/s; the unit-conversion layer lands in Task 5",
        car.forward_speed() * 0.01
    );
    let _ = consts::BOOST_MAX; // constants are re-exported for downstream crates
}
