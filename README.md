# rl-mechanics

Engine-agnostic **Rust** framework that reproduces Rocket League's core mechanics — car movement,
boost, jump / double-jump / dodge, aerial control and ball physics — so it can be dropped into any
engine (Unity, Unreal, Godot, custom) as a gameplay layer. Pure Rust core, **no engine dependencies,
no Rocket League assets, no RNG, deterministic fixed timestep**.

> **Status: Task 1 of 7 (scaffold).** The workspace, state/config/constants, boost accounting and
> the boosting example are in place. Car movement, jumps/dodges, aerial control and the full ball
> physics are ported in Tasks 2–4 (see the roadmap below).

## Quick start

```bash
cargo test -p rl_mechanics                      # unit + reference tests
cargo run --example boost_2s -p rl_mechanics    # car holds boost on the ground for 2 s
```

`boost_2s` output (stock values, 120 Hz):

```
final @ t = 2.000 s: boost = 33.3331 (reference 33.3333), forward speed = 1983.3380 uu/s (reference 1983.3334 uu/s), supersonic = false
```

## Layout

```
crates/rl_mechanics/          pure Rust core (only dependency: glam math)
  src/consts.rs               every ported constant, each citing RocketSim file:line
  src/config.rs               MechanicsConfig / BoostConfig (stock defaults, fully overridable)
  src/state.rs                CarState, BallState, BoostState, ArenaState, CarControls, BoostPad
  src/sim.rs                  step_car, step_ball, step_boost
  examples/boost_2s.rs        Task 1 example binary
  tests/boost_reference.rs    reference tests for boost accounting + thrust
docs/CITATIONS.md             constant -> upstream file:line table
```

Later tasks add `rl_mechanics_unity` / `_unreal` / `_godot` as **separate adapter crates** (Task 6);
the core never knows about them.

## Conventions

* **Units:** Rocket League unreal units (`uu`), 1 uu = 1 cm in the stock game; seconds for time.
  The unit-conversion layer (`Units` trait / configurable metres-per-uu and tick rate) is Task 5.
* **Axes:** world Z up; body frame **+X forward, +Y left, +Z up** (right-handed). Identity rotation =
  upright facing world +X.
* **Timestep:** fixed `dt = 1 / tick_rate`, default 120 Hz.
* **Step signatures:**
  `step_car(&mut CarState, &CarControls, &MechanicsConfig, dt)`,
  `step_ball(&mut BallState, &MechanicsConfig, dt)`,
  `step_boost(&mut BoostState, bool /*requested*/, &BoostConfig, dt) -> bool`.

## What Task 1 ports (and what it does not)

Ported from RocketSim `Car::_UpdateBoost` (`RocketSim/src/Sim/Car/Car.cpp:500-547`):

* boost start/continue logic, `BOOST_MIN_TIME` latch, `boosting_time`, drain (`BOOST_USED_PER_SECOND`),
  recharge delay/rate (mutator, off by default), clamp to `BOOST_MAX`;
* boost thrust along the car's forward axis (`BOOST_ACCEL_GROUND` on the ground, `BOOST_ACCEL_AIR`
  airborne) and the supersonic flag (`SUPERSONIC_START_SPEED`);
* placeholder position integration and a placeholder `step_ball` (gravity + Euler only).

Not yet ported (later tasks): throttle/steer/ground grip and drag (Task 2), jump / double-jump /
dodge / aerial control (Task 3), real ball physics — drag, bounce, restitution, spin (Task 4),
unit layer + `CollisionWorld` trait (Task 5).

## Configuration

All knobs live in `MechanicsConfig` with stock defaults; override fields to retune without touching
core math:

```rust
let mut cfg = MechanicsConfig::default();
cfg.boost.used_per_second = 50.0;   // full tank now lasts 2 s
cfg.boost.accel_ground = 500.0;
cfg.tick_rate = 60.0;               // dt = 1/60
```

## Provenance & licence

* Mechanics constants and step logic are ported from [RocketSim](https://github.com/ZealanL/RocketSim)
  (MIT) and cross-checked against [rocketsim-rs](https://github.com/VirxEC/rocketsim-rs) (MIT).
  Every constant cites `file:line`; see [`docs/CITATIONS.md`](docs/CITATIONS.md).
* No Rocket League assets, map data, collision meshes or asset loaders are included or loaded — math
  and data only.
* This project is MIT licensed (see `LICENSE`) and is not affiliated with Psyonix / Epic Games.

## Roadmap

- [x] **Task 1** — workspace scaffold, state/config/consts, boost example, reference tests
- [ ] **Task 2** — car movement (throttle / steer / ground) + RocketSim reference fixture
- [ ] **Task 3** — boost + jump / double-jump / dodge + aerial control
- [ ] **Task 4** — ball physics + bounces
- [ ] **Task 5** — unit-conversion layer + config + `CollisionWorld` trait
- [ ] **Task 6** — engine adapter via C ABI (engine + unit scale to be confirmed)
- [ ] **Task 7** — porting guide
