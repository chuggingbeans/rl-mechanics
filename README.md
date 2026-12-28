# rl-mechanics

Engine-agnostic **Rust** framework that reproduces Rocket League's core mechanics — car movement,
boost, jump / double-jump / dodge, aerial control and ball physics — so it can be dropped into any
engine (Unity, Unreal, Godot, custom) as a gameplay layer. Pure Rust core, **no engine dependencies,
no Rocket League assets, no RNG, deterministic fixed timestep**.

> **Status: Task 8 of 8 done (framework side).** Workspace, state/config/constants, boost,
> **ground car movement** (throttle / brake / coast / steering / handbrake), **jump / double jump /
> dodge / aerial control**, **ball physics + bounces**, the **unit-conversion layer** (`Units`), a
> host-agnostic **`CollisionWorld`** abstraction, a **`Simulation`** facade, and the real **car
> hitboxes + car–ball contact** (Octane/Dominus boxes, RocketSim's extra hit impulse) are in place.
> Physics is validated against RocketSim reference trajectories; the world / units / hitbox layers
> have their own tests. Engine adapters live in their own repositories: the Skate 3 Community
> Edition plugin is at <https://github.com/chuggingbeans/rl-mechanics-skate3>.

## Quick start

```bash
cargo test -p rl_mechanics                      # 70 tests + 2 doctests: RocketSim fixtures, hitboxes/car-ball, worlds, terrain, units, Simulation, wall driving, SoccarArena, flip resets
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
  src/config.rs                      MechanicsConfig / BoostConfig / HandlingConfig / AirConfig / BallConfig / Units
  src/state.rs                       CarState, BallState, BoostState, ArenaState, CarControls, BoostPad
  src/sim.rs                         step_car(_with), step_ball(_with), step_boost
  src/arena.rs                       SoccarArena: self-contained RL soccar arena collision world + boost pads
  src/collision.rs                   CollisionWorld trait, RayHit, SphereHit, FlatFloor, Plane, PlaneWorld
  src/simulation.rs                  Simulation<W> facade (config + world + car + ball + arena, step / step_n)
  src/units.rs                       Units: metres-per-uu scale + +Y-up / +Z-up engine frame helpers
  src/hitbox.rs                      CarHitbox (Octane/Dominus presets, OBB math) + collide_car_ball (RL hit impulse)
  examples/boost_2s.rs               example binary
  tests/boost_reference.rs           boost accounting / thrust / latch / recharge tests
  tests/car_ground_reference.rs      throttle, boost, coast, brake, reverse, steering, handbrake vs RocketSim
  tests/air_reference.rs             jump, double jump, forward/back/side dodges, pitch/yaw/roll, air throttle vs RocketSim
  tests/ball_reference.rs            drop bounces, roll-out, arcs, spin-curved bounces, speed/spin clamps vs RocketSim
  tests/world_reference.rs           FlatFloor/PlaneWorld, wall & ceiling bounces, raised floor, ledge, Units, Simulation, slopes
  tests/arena_walls.rs               wall driving, curved ramp, try_stick_to_wall, SoccarArena pads/bounces
  tests/hitbox_reference.rs          Octane/Dominus hitbox values, box contact geometry, car-ball impulse + curve
  tests/flip_reset.rs                flip resets: all-four-wheels ball contact re-arms jump/dodge
  tests/fixtures/task2_octane.csv    RocketSim v2.2.1 ground reference trajectories (Octane, flat floor, 120 Hz)
  tests/fixtures/task3_octane.csv    RocketSim v2.2.1 jump/dodge/aerial reference trajectories
  tests/fixtures/task4_ball.csv      RocketSim v2.2.1 ball reference trajectories
docs/CITATIONS.md                    constant -> upstream file:line table (+ fitted constants)
```

Engine adapters are **separate repositories/crates** that depend on this core; the core never knows
about them. The Skate 3 Community Edition plugin lives at
<https://github.com/chuggingbeans/rl-mechanics-skate3>.

## Conventions

* **Units:** the simulation runs in Rocket League unreal units (`uu`, stock 1 uu = 0.01 m) and
  seconds, so ported constants stay exact. `Units` (also stored in `MechanicsConfig::units`)
  converts at the engine boundary: `meters` / `uu`, `meters_per_second`, `meters_per_second_sq`,
  `pos_to_engine_yup` / `pos_from_engine_yup` (`+Y` up: `(x, z, y) * meters_per_uu`, Unity/Godot),
  `pos_to_engine_zup` / `pos_from_engine_zup` (`+Z` up, Unreal), direction helpers and the
  consistent quaternion conjugation for the +Y-up frame. Units are presentation-only — they never
  change simulation results.
* **Axes:** world +Z up; **+X forward, +Y toward the car's right-hand side** (RocketSim's frame:
  positive steer / yaw turns toward +Y). Identity rotation = upright facing +X. Rest heights on
  the built-in flat floor `z = 0`: grounded car origin at `z = 0`, resting ball centre at
  `z = radius` (91.25).
* **Timestep:** fixed `dt = 1 / tick_rate`, default 120 Hz (`cfg.tick_dt()`, `cfg.ticks(seconds)`).
* **Step signatures:**
  `step_car(&mut CarState, &CarControls, &MechanicsConfig, dt)`,
  `step_car_with(&mut CarState, &CarControls, &MechanicsConfig, &dyn CollisionWorld, dt)`,
  `step_ball(&mut BallState, &MechanicsConfig, dt)`,
  `step_ball_with(&mut BallState, &MechanicsConfig, &dyn CollisionWorld, dt)`,
  `step_boost(&mut BoostState, bool /*requested*/, &BoostConfig, dt) -> bool`.
  `Simulation::new(cfg, world)` bundles config + world + car + ball + arena and advances both
  bodies via `step(&CarControls)` / `step_n(&controls, ticks)`.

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

**Task 3 — jump, double jump, dodge (flip), aerial control** (see [`docs/CITATIONS.md`](docs/CITATIONS.md)):
ground jump (`JUMP_IMMEDIATE_FORCE` + sustained `JUMP_ACCEL`, 0.62 pre-min scale, 0.2 s max hold,
landing reset pad), double jump inside 1.25 s, dodge/flip with direction- and speed-scaled
impulses, dodge torque (260 side / 224 forward rad/s² for 0.65 s), flip-cancel, post-flip pitch
lock, flip vertical damping, air-control torques + damping, air throttle, air boost, gravity,
orientation integration and end-of-tick `CAR_MAX_SPEED` / `CAR_MAX_ANG_SPEED` clamps.

**Task 4 — ball physics + bounces** (`Sim/Ball/Ball.cpp`, `Sim/MutatorConfig/MutatorConfig.cpp`):
soccar sphere **radius 91.25 uu**, gravity -650, Bullet linear damping `v *= (1 - 0.03)^dt`,
bounce with restitution **0.6** and Coulomb friction **0.35** on the contact-point slip
`v + w x (-r n)` with solid-sphere inertia (sliding turns into rolling, spin curves bounces),
end-of-tick clamps `|vel| <= 6000 uu/s`, `|w| <= 6 rad/s`.

**Task 5 — units, `CollisionWorld`, `Simulation` facade** (plumbing, no new RL constants):
* `Units` — metres-per-uu scale (stock `0.01`), length/speed/acceleration conversions and
  engine-frame helpers (+Y-up `(x, z, y)` with matching quaternion conjugation, +Z-up unchanged).
* `CollisionWorld` trait — the only thing the core needs from a host engine:
  `raycast(origin, dir, max_distance) -> Option<RayHit>` and
  `sweep_sphere(from, to, radius) -> Option<SphereHit>`, all in core uu / +Z-up coordinates.
  Built-ins: `FlatFloor` (infinite floor at `z = 0`, the default for `step_car` / `step_ball`) and
  `PlaneWorld` (a floor plus any walls/ceilings — arena boxes, ramps via planes, tests).
* Car ground contact: `step_car_with` probes the drivable surface under the car origin with a
  downward ray (normal within 60° of +Z) and snaps to it, or goes airborne when there is nothing
  below (driving off a ledge). The probe starts 30 uu above the car and reaches 25 uu below it, so
  kerbs / low steps are climbed, downhill slopes keep the wheels planted, and a drop deeper than
  that leaves the car airborne. On slopes the ground frame follows the terrain normal (the body
  pitches/rolls with it), driving forces act in the tangent plane and gravity pulls along the
  slope — on flat ground this is exactly the RocketSim flat-field behaviour. Landings cast a
  downward ray starting slightly above the previous position so fast falls cannot tunnel and a
  probe that begins touching or inside the surface still lands.
* Ball world contact: `step_ball_with` sweeps the sphere from its previous to its new position;
  the first contact the sphere moves into resolves the bounce with the Task 4 restitution /
  friction / spin math against the hit normal (walls, ceilings, floors). Resting contact keeps
  tangential travel and pushes the ball back out.
* `Simulation<W>` — owns config + world + car + ball + arena + tick counter and steps both bodies
  at the fixed tick rate (`step`, `step_n`); works with any `W: CollisionWorld`, including a
  host engine's own world type.

**Task 6 — car hitboxes + car–ball contact** (`src/hitbox.rs`; RocketSim
`Sim/Car/CarConfig/CarConfig.cpp:20-50`, `Sim/Ball/Ball.cpp:237-291`, `RLConst.h:28-35, 135-139,
496-503`):
* `CarHitbox::OCTANE` / `CarHitbox::DOMINUS` — the real Rocket League hitboxes in uu: **Octane**
  118.007 × 84.1994 × 36.1591, centre **13.8757** forward and **20.755** up, wheels 12.5 / 15.0;
  **Dominus** 127.927 × 83.2799 × 31.3, centre **9.0** forward and **15.75** up, wheels 12.0 / 13.5
  (RocketSim's `HITBOX_SIZES` include Bullet's 2.5 uu margin; the real box is that minus 2.5;
  offsets match public RL hitbox data).
* OBB helpers: `center`, `corners` (8 world-space corners), `signed_distance`, `closest_point`,
  and `sphere_contact` returning the box→sphere normal, penetration depth and contact point
  (handles outside and inside contact).
* `collide_car_ball(car, ball, hitbox, cfg, tracker, tick)` — resolves a ball overlapping the
  car box: pushes the ball out, applies the contact impulse with the real mass ratio
  `m_car : m_ball = 180 : 30` and `CARBALL_COLLISION_RESTITUTION = 0.0`, then adds RocketSim's
  **extra hit impulse** (`Ball::_OnHit`): relative speed capped at 4600 uu/s, hit direction
  `normalize(rel_pos * (1, 1, 0.35))` pulled 65 % toward the car's forward axis, factor curve
  `0.65` (0..500) → `0.55` (2300) → `0.30` (4600), at most once per two ticks, applied after the
  contact impulse like RocketSim's velocity cache; ball speed clamped to 6000 uu/s.

**Task 7 — wall / steep-surface driving & `SoccarArena`** (`src/sim.rs`, `src/arena.rs`,
`src/consts.rs`):
* Ground probe follows the car's up axis (`-car.up()`), so a car can drive up a continuous curve
  from flat ground onto a vertical wall; drivability accepts `normal·up_prev > 0.5` or `normal.z > -0.2`.
* Air landings accept any surface with `normal.z > -0.2` (steep ramps), flat-floor landings unchanged.
* `try_stick_to_wall(car, wall_normal, cfg)` (re-exported) hands a fast car onto a wall: keeps speed,
  faces up the wall, grounds it (model const `WALL_STICK_MIN_SPEED = 550` uu/s, a model parameter).
* `SoccarArena` implements `CollisionWorld` against the standard soccar arena (10240 × 8192 uu,
  ceiling 2044, goal openings 1786 × 642.775, depth 880) Boost pads use a symmetric model layout (6 big + 28 small) approximating RL soccar pads; coordinates are not verified RL values.

**Task 8 — flip resets** (`src/hitbox.rs`, `src/state.rs`): while airborne, if the ball touches
all four wheel spheres (distance from ball centre to wheel centre <= `ball.radius + wheel.radius`,
wheel positions from `CarConfig.cpp` `FRONT_WHEELS_OFFSET` / `BACK_WHEELS_OFFSET`), the car's
jump/flip state is re-armed (`has_jumped`, `has_double_jumped`, `has_flipped`, `is_flipping`,
`is_jumping`, `flip_time`, `jump_time`, `flip_rel_torque` cleared, `air_time_since_jump = 0`),
keeping `is_on_ground = false` and adding no extra impulse (the ball still receives the normal
hitbox contact impulse). Reported as `BallHitResult.flip_reset`. Only triggers on actual contact
that tick; no trigger on the ground. RocketSim only exposes `HasFlipReset`/`GotFlipReset` queries
and does not simulate ball-based resets, so this is a model mechanic; wheel offsets are cited from
`CarConfig.cpp`.

**Still placeholders / later tasks:** the car ground model lands the car origin (3D chassis/wheel
box vs world contacts, e.g. hitbox corner sweeps against a host `CollisionWorld`, is left to the
adapter), auto-flip / auto-roll on partial wheel contact, sloped-surface alignment of the car,
car–car collisions, and ball spin/friction plus car rotation from car–ball hits.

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
| jump tap / hold / double jump | 3.9-4.5 uu | 5.5-6.8 uu/s | 1.0 deg / 0.05 rad/s |
| forward dodge (to tick 48, before nose hits floor) | 1.5 uu | 5.5 uu/s | 0.5 deg / 0.05 rad/s |
| backward dodge (to tick 80) | 1.7 uu | 5.5 uu/s | 0.5 deg / 0.05 rad/s |
| side dodges +yaw / -yaw (to tick 130, before landing) | 2.1 uu | 5.5 uu/s | 0.5 deg / 0.05 rad/s |
| air pitch / yaw / roll (0.75 s) | 3.9 uu | 5.5 uu/s | 1.4 deg / 0.06 rad/s |
| air throttle (0.75 s) | 4.0 uu | 5.8 uu/s | 1.0 deg / 0.05 rad/s |

**Task 4 fidelity vs RocketSim** (`tests/fixtures/task4_ball.csv`, 7 scenarios; velocity/spin errors
measured on all ticks except the single bounce ticks where Bullet's contact solver lags one tick):

| Scenario | Max position error | Max velocity error (non-bounce ticks) | Max spin error |
|---|---|---|---|
| drop from 1500 uu, repeated bounces (3.5 s) | 6.6 uu | 5.6 uu/s | 0.000 rad/s |
| flat throw 1500 uu/s -> rolls (3 s) | 5.9 uu | 0.2 uu/s | 0.001 rad/s |
| arc throw with spin-free bounce (3 s) | 7.9 uu | 10.2 uu/s | 0.000 rad/s |
| topspin / backspin throws (3 s) | 5.0 uu | 0.2 uu/s | 0.003 rad/s |
| side-spin drop (spin-curved bounce, 2.5 s) | 4.1 uu | 5.5 uu/s | 0.000 rad/s |
| max speed 8000 uu/s + spin 20 rad/s (0.25 s) | 0.5 uu | 0.01 uu/s | 0.000 rad/s |

**Task 5 — world & units tests** (`tests/world_reference.rs`, no new fixtures): `FlatFloor` and
`PlaneWorld::floor(0)` give identical car/ball trajectories and raw query results (the RocketSim
fixtures above still hold through the world layer); wall bounce (restitution 0.6 along the
normal, friction-induced spin), ceiling bounce, raised-floor driving + jump/landing at `z = 50`,
ball bouncing on a raised floor, and driving/throwing off a ledge through a custom host
`CollisionWorld`; `Units` scale and frame round-trips plus quaternion consistency
`S(q * v) == q' * S(v)`; `Simulation` facade (2 s boost reaches 2300 uu/s, raised-floor world)
and config overrides (tick rate, gravity, zero thrust, boost button acting as throttle), and that
changing `units` never changes simulation output.

**Task 6 — hitbox & car–ball tests** (`tests/hitbox_reference.rs`): presets equal the published
RL / RocketSim values (and RocketSim's values minus the 2.5 uu margin); box centre, 8 corners and
rotated poses; signed distance / closest point; sphere contact normals, depth and point for roof,
nose, side, edge, inside and tangent cases; car–ball velocity exchange from the 180:30 mass ratio
plus the extra impulse (curve factor 0.622 at 1000 uu/s, 0.55 at 2300, 4600 cap), the two-tick
cooldown, rotated-car hits, side hits, roof pop-ups, and no-op when the ball is out of reach.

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
cfg.ball.restitution = 0.8;            // bouncier ball
cfg.air.jump_accel = 1000.0;           // floatier jumps
cfg.units = rl_mechanics::Units::new(0.02); // 1 uu = 2 cm in the target engine (presentation only)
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
- [x] **Task 3** — jump / double-jump / dodge + aerial control (+ RocketSim fixture)
- [x] **Task 4** — ball physics + bounces (+ RocketSim fixture)
- [x] **Task 5** — unit-conversion layer + `CollisionWorld` trait + `Simulation` facade (+ world/units tests)
- [x] **Task 6** — car hitboxes (Octane/Dominus) + car–ball contact with RocketSim's extra hit impulse (+ hitbox tests)
- [ ] **Task 7** — porting guide

The Skate 3 Community Edition plugin adapter (spawn car/ball, enter/exit, camera, HUD, world
collision, pack build) lives in its own repository: <https://github.com/chuggingbeans/rl-mechanics-skate3>.
