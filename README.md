# rl-mechanics

Engine-agnostic **Rust** framework that reproduces Rocket League's core mechanics — car movement,
boost, jump / double-jump / dodge, aerial control and ball physics — so it can be dropped into any
engine (Unity, Unreal, Godot, custom) as a gameplay layer. Pure Rust core, **no engine dependencies,
no Rocket League assets, no RNG, deterministic fixed timestep**.

> **Status: Task 4 of 7 done.** Workspace, state/config/constants, boost, **ground car movement**
> (throttle / brake / coast / steering / handbrake), **jump / double jump / dodge / aerial control**
> and **ball physics + bounces** are in place and validated against RocketSim reference trajectories.
> The unit/`CollisionWorld` layer (Task 5) and the Skate 3 CE plugin adapter (Task 6, see
> [`docs/SKATE3_PLUGIN.md`](docs/SKATE3_PLUGIN.md)) come next.

## Quick start

```bash
cargo test -p rl_mechanics                      # 32 tests: boost, ground, jumps/dodges/air, ball vs RocketSim
cargo run --example boost_2s -p rl_mechanics    # car holds boost on the ground for 2 s
```

`boost_2s` final line (stock values, 120 Hz):

```
final @ t = 2.000 s: boost = 33.3331 (reference 33.3333), forward speed = 2300.000 uu/s (reference 2300.000 uu/s), supersonic = true
```

## Layout

```
crates/rl_mechanics/                 pure Rust core (only dependency: glam math)
  src/consts.rs                      every ported constant + curve, each citing RocketSim file:line
  src/config.rs                      MechanicsConfig / BoostConfig / HandlingConfig (overridable)
  src/state.rs                       CarState, BallState, BoostState, ArenaState, CarControls, BoostPad
  src/sim.rs                         step_car, step_ball, step_boost
  examples/boost_2s.rs               example binary
  tests/boost_reference.rs           boost accounting / thrust / latch / recharge tests
  tests/car_ground_reference.rs      throttle, boost, coast, brake, reverse, steering, handbrake vs RocketSim
  tests/air_reference.rs             jump, double jump, forward/back/side dodges, pitch/yaw/roll, air throttle vs RocketSim
  tests/ball_reference.rs            drop bounces, roll-out, arcs, spin-curved bounces, speed/spin clamps vs RocketSim
  tests/fixtures/task2_octane.csv    RocketSim v2.2.1 ground reference trajectories (Octane, flat floor, 120 Hz)
  tests/fixtures/task3_octane.csv    RocketSim v2.2.1 jump/dodge/aerial reference trajectories
  tests/fixtures/task4_ball.csv      RocketSim v2.2.1 ball reference trajectories
docs/CITATIONS.md                    constant -> upstream file:line table (+ fitted constants)
docs/SKATE3_PLUGIN.md                Skate 3 CE plugin adapter design (Task 6 target)
```

Later tasks add `rl_mechanics_unity` / `_unreal` / `_godot` or `_skate3` as **separate adapter crates**;
the core never knows about them.

## Conventions

* **Units:** Rocket League unreal units (`uu`), 1 uu = 1 cm in the stock game; seconds for time.
  The unit-conversion layer (`Units` trait / configurable metres-per-uu and tick rate) is Task 5.
* **Axes:** world Z up; body frame **+X forward, +Y left, +Z up** (right-handed). Identity rotation =
  upright facing world +X. `+steer` turns left (yaw increases, toward +Y) — same sense as RocketSim.
* **Timestep:** fixed `dt = 1 / tick_rate`, default 120 Hz.
* **Step signatures:**
  `step_car(&mut CarState, &CarControls, &MechanicsConfig, dt)`,
  `step_ball(&mut BallState, &MechanicsConfig, dt)`,
  `step_boost(&mut BoostState, bool /*requested*/, &BoostConfig, dt) -> bool`.

## What is ported

**Task 1 — boost accounting + thrust** (`Car::_UpdateBoost`, `RocketSim/src/Sim/Car/Car.cpp:499-547`):
boost start/continue logic, `BOOST_MIN_TIME` latch, `boosting_time`, drain (`BOOST_USED_PER_SECOND`),
recharge delay/rate (mutator, off by default), clamp to `BOOST_MAX`; thrust along forward
(`BOOST_ACCEL_GROUND`/`BOOST_ACCEL_AIR`); boost counts as full throttle (`Car.cpp:374-375`).

**Task 2 — ground car movement** (`Car::_UpdateWheels`, `Car.cpp:352-498`):
* throttle / brake / coast rules (`Car.cpp:371-411`): deadzone, counter-throttle = full brake,
  coasting brake 0.15 × brake with hard stop below 25 uu/s;
* `DRIVE_SPEED_TORQUE_FACTOR_CURVE` (1.0 → 0.1 @1400 → 0 @1410) → 1410 uu/s terminal throttle speed;
* steering angle curve + powerslide blend by `handbrake_val` (rise 5/s, fall 2/s);
* handbrake cuts lateral grip to 0.1× → the car slides and spins;
* effective ground accelerations derived from RocketSim's wheel-impulse math:
  throttle **1600 uu/s²**, brake **3500 uu/s²** (coast 525 uu/s²);
* `CAR_MAX_SPEED` 2300 cap, `CAR_MAX_ANG_SPEED` 5.5 rad/s, supersonic flag with maintain window.

**Still placeholders / later tasks:** airborne path (gravity + boost thrust only — Task 3 adds jump,
double jump, dodge, air control), `step_ball` (gravity + Euler — Task 4), flat-floor ground contact
(no world colliders until Task 5's `CollisionWorld`).

### Fidelity vs RocketSim (`tests/fixtures/task2_octane.csv`, Octane, 120 Hz, flat floor)

| Scenario | Max position error (test limit) | Max forward-speed error (limit) | Max yaw error (limit) |
|---|---|---|---|
| full throttle 3 s | 4 uu (20) | 12 uu/s (20) | 0° (0.01°) |
| throttle + boost 3 s | 18 uu (25) | 12 uu/s (25) | 0° (0.01°) |
| coast after 1.5 s | 10 uu (20) | 12 uu/s (20) | 0° (0.01°) |
| brake → reverse | ≤ 25 uu (25) | ≤ 45 uu/s (45) | 0° (0.01°) |
| reverse from rest | 6 uu (20) | 14 uu/s (20) | 0° (0.01°) |
| steer from rest 2.5 s | 144 uu (170) | ≤ 45 uu/s (45) | ≤ 18° (18°) |
| steer at speed 2.75 s | 56 uu (120) | ≤ 100 uu/s (100) | ≤ 12° (12°) |
| tap boost + roll-out | ≤ 3 uu (3) | < 3 uu/s (3) | 0° |
| handbrake powerslide | qualitative (slides, spins > 120°, scrubs speed) | | |

**Task 3 fidelity vs RocketSim** (`tests/fixtures/task3_octane.csv`, 11 scenarios):

| Scenario | Max position error | Max velocity error | Max orientation / ang-vel error |
|---|---|---|---|
| jump tap / hold / double jump | 3.9?4.5 uu | 5.5?6.8 uu/s | 1.0? / 0.05 rad/s |
| forward dodge (to tick 48, before nose hits floor) | 1.5 uu | 5.5 uu/s | 0.5? / 0.05 rad/s |
| backward dodge (to tick 80) | 1.7 uu | 5.5 uu/s | 0.5? / 0.05 rad/s |
| side dodges +yaw / ?yaw (to tick 130, before landing) | 2.1 uu | 5.5 uu/s | 0.5? / 0.05 rad/s |
| air pitch / yaw / roll (0.75 s) | 3.9 uu | 5.5 uu/s | 1.4? / 0.06 rad/s |
| air throttle (0.75 s) | 4.0 uu | 5.8 uu/s | 1.0? / 0.05 rad/s |

**Task 4 fidelity vs RocketSim** (`tests/fixtures/task4_ball.csv`, 7 scenarios; velocity/spin errors
measured on all ticks except the single bounce ticks where Bullet's contact solver lags one tick):

| Scenario | Max position error | Max velocity error (non-bounce ticks) | Max spin error |
|---|---|---|---|
| drop from 1500 uu, repeated bounces (3.5 s) | 6.6 uu | 5.6 uu/s | 0.000 rad/s |
| flat throw 1500 uu/s ? rolls (3 s) | 5.9 uu | 0.2 uu/s | 0.001 rad/s |
| arc throw with spin-free bounce (3 s) | 7.9 uu | 10.2 uu/s | 0.000 rad/s |
| topspin / backspin throws (3 s) | 5.0 uu | 0.2 uu/s | 0.003 rad/s |
| side-spin drop (spin-curved bounce, 2.5 s) | 4.1 uu | 5.5 uu/s | 0.000 rad/s |
| max speed 8000 uu/s + spin 20 rad/s (0.25 s) | 0.5 uu | 0.01 uu/s | 0.000 rad/s |

The fixtures were produced by running the real RocketSim (ZealanL/RocketSim **v2.2.1** + Bullet, via
`rocketsim-rs`) on a generated flat-floor collision mesh (no Rocket League assets involved; the
generator tool stays out of this repo).

`HandlingConfig` fields marked *calibrated* in `src/config.rs` (`steer_gain_low_speed`,
`steer_gain_full_speed`, `grip_rate`, `turn_scrub`) are approximations fitted to that fixture, not
upstream RL constants; everything else is a cited RocketSim constant or derived from one.

## Configuration

All knobs live in `MechanicsConfig` with stock defaults; override fields to retune without touching
core math:

```rust
let mut cfg = MechanicsConfig::default();
cfg.boost.used_per_second = 50.0;      // full tank now lasts 2 s
cfg.handling.wheelbase = 170.0;        // lazier steering
cfg.handling.throttle_accel = 800.0;   // slower acceleration
cfg.handling.grip_rate = 12.0;         // looser rear end
cfg.tick_rate = 60.0;                  // dt = 1/60
```

## Provenance & licence

* Mechanics constants, curves and step logic are ported from [RocketSim](https://github.com/ZealanL/RocketSim)
  (MIT) and cross-checked against [rocketsim-rs](https://github.com/VirxEC/rocketsim-rs) (MIT).
  Every constant cites `file:line`; see [`docs/CITATIONS.md`](docs/CITATIONS.md).
* No Rocket League assets, map data, collision meshes or asset loaders are included or loaded — math
  and data only.
* This project is MIT licensed (see `LICENSE`) and is not affiliated with Psyonix / Epic Games.

## Roadmap

- [x] **Task 1** — workspace scaffold, state/config/consts, boost example, reference tests
- [x] **Task 2** — car movement (throttle / steer / ground) + RocketSim reference fixture
- [ ] **Task 3** — boost + jump / double-jump / dodge + aerial control
- [ ] **Task 4** — ball physics + bounces
- [ ] **Task 5** — unit-conversion layer + config + `CollisionWorld` trait
- [ ] **Task 6** — Skate 3 CE plugin adapter via C ABI (`docs/SKATE3_PLUGIN.md`)
- [ ] **Task 7** — porting guide
