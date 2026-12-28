# Ported constants & logic — upstream citations

Upstream source of truth: **RocketSim** by ZealanL (MIT), `src/` tree at
`https://github.com/ZealanL/RocketSim` (paths below are relative to the repo root).
Mirror used for cross-checks: **rocketsim-rs** by VirxEC (MIT), `src/consts.rs` is generated
from the same `RLConst.h`.

All values are Rocket League unreal units (`uu`, 1 uu = 1 cm in the stock game).

## Constants (`crates/rl_mechanics/src/consts.rs`)

| Rust constant | Value | Upstream citation (`RocketSim/src/...`) |
|---|---|---|
| `GRAVITY_Z` | `-650.0` | `RLConst.h:12` (`GRAVITY_Z = -650.f`); default `Sim/MutatorConfig/MutatorConfig.h:18` |
| `CAR_MAX_SPEED` | `2300.0` | `RLConst.h:53` (`CAR_MAX_SPEED = 2300.f`) |
| `BALL_MAX_SPEED` | `6000.0` | `RLConst.h:54` (`BALL_MAX_SPEED = 6000.f`) |
| `BOOST_MAX` | `100.0` | `RLConst.h:56` (`BOOST_MAX = 100.f`) |
| `BOOST_USED_PER_SECOND` | `100.0 / 3.0` | `RLConst.h:57` (`BOOST_USED_PER_SECOND = BOOST_MAX / 3`) |
| `BOOST_MIN_TIME` | `0.1` | `RLConst.h:58` (`BOOST_MIN_TIME = 0.1f`) |
| `BOOST_ACCEL_GROUND` | `2975.0 / 3.0` | `RLConst.h:59` (`BOOST_ACCEL_GROUND = 2975/3.f`) |
| `BOOST_ACCEL_AIR` | `3175.0 / 3.0` | `RLConst.h:60` (`BOOST_ACCEL_AIR = 3175/3.f`) |
| `BOOST_SPAWN_AMOUNT` | `100.0 / 3.0` | `RLConst.h:61` (`BOOST_SPAWN_AMOUNT = BOOST_MAX / 3`); default `MutatorConfig.h:52` |
| `RECHARGE_BOOST_PER_SECOND` | `10.0` | `RLConst.h:63` (`RECHARGE_BOOST_PER_SECOND = 10`) |
| `RECHARGE_BOOST_DELAY` | `0.25` | `RLConst.h:64` (`RECHARGE_BOOST_DELAY = 0.25f`) |
| `SUPERSONIC_START_SPEED` | `2200.0` | `RLConst.h:69` (`SUPERSONIC_START_SPEED = 2200.f`) |
| `BOOST_AMOUNT_BIG` | `100.0` | `RLConst.h:266` (`BOOST_AMOUNT_BIG = 100`) |
| `BOOST_AMOUNT_SMALL` | `12.0` | `RLConst.h:267` (`BOOST_AMOUNT_SMALL = 12`) |
| `DEFAULT_TICK_RATE` | `120.0` | `Sim/Arena/Arena.h:111` (`tickRate = 120`); `Sim/Arena/Arena.cpp:424` (`tickTime = 1 / tickRate`) |

Config defaults (`crates/rl_mechanics/src/config.rs`) cite the same lines plus:
`Sim/MutatorConfig/MutatorConfig.h:42-44` (boost accel / drain defaults) and
`Sim/MutatorConfig/MutatorConfig.h:65` (`rechargeBoostEnabled = false`).

## Step logic

| Rust function | Upstream | What is mirrored |
|---|---|---|
| `step_boost` (`src/sim.rs`) | `RocketSim/src/Sim/Car/Car.cpp:499-547` (`Car::_UpdateBoost`) | `hasBoost` gate (`:502`), `BOOST_MIN_TIME` latch (`:506`), `boosting_time` (`:522-527`), drain + `time_since_boosted = 0` (`:530-535`), recharge delay/rate (`:537-544`), clamp to `BOOST_MAX` (`:545`) |
| `step_car` boost thrust (`src/sim.rs`) | `Car.cpp:529-533` | `applyCentralForce((isOnGround ? boostAccelGround : boostAccelAir) * forwardDir * mass)` → acceleration along forward (`RLConst.h:59-60`) |
| `ground_step` throttle/brake/coast (`src/sim.rs`) | `Car.cpp:371-411` (`Car::_UpdateWheels`) | boost counts as throttle while the button is held & tank > 0 (`:374-375`), deadzone (`:387-402`), counter-throttle → full brake & engine cut (`:389-395`), coasting brake 0.15 / full stop below `STOPPING_FORWARD_VEL` (`:396-402`), drive speed torque curve (`:377`, `:404`) |
| `ground_step` steering (`src/sim.rs`) | `Car.cpp:362-367`, `:416-427` | powerslide value ramp `±POWERSLIDE_RISE/FALL_RATE`, steer angle curve blended toward powerslide curve by handbrake value, multiplied by steer input |
| `ground_step` lateral grip / powerslide (`src/sim.rs`) | `Car.cpp:461-466`, `btVehicleRL.cpp:306-380` | handbrake scales lateral friction by `HANDBRAKE_LAT_FRICTION_FACTOR` (0.1) → sliding/spinning; model uses lateral velocity damping instead of Bullet's bilateral impulse solver |
| `update_supersonic` (`src/sim.rs`) | `Car.cpp:156-175` (`Car::_PostTickUpdate`) | supersonic threshold `SUPERSONIC_START_SPEED`, maintain window (`SUPERSONIC_MAINTAIN_MIN_SPEED` for `SUPERSONIC_MAINTAIN_MAX_TIME`) |
| speed clamp | `Car.cpp:188-191` (`Car::_FinishPhysicsTick`) | `|vel| ≤ CAR_MAX_SPEED`, `|ang_vel| ≤ CAR_MAX_ANG_SPEED` |

### Effective accelerations (derived from RocketSim wheel-impulse math, not new constants)

| Rust constant | Value | Derivation |
|---|---|---|
| `THROTTLE_ACCEL` | `1600 uu/s²` | 4 wheels × `THROTTLE_TORQUE_AMOUNT` (mass·400, `RLConst.h:84`) × `UU_TO_BT` (`BulletLink.h:15`) × `BT_TO_UU` (`BulletLink.h:12`) / `CAR_MASS_BT` (`RLConst.h:28`); matches `Car.cpp:404` + `btVehicleRL.cpp:370-375` |
| `BRAKE_ACCEL` | `3500 uu/s²` | `4/3 × BRAKE_TORQUE_AMOUNT` (mass·(14.25+1/3), `RLConst.h:85`) × `UU_TO_BT` × `BT_TO_UU`; matches `Car.cpp:405` + `btVehicleRL.cpp:362-375`; coasting = 0.15× = 525 uu/s² (`RLConst.h:88`) |

### Task 2 constants & curves

| Rust item | Value | Upstream citation (`RocketSim/src/...`) |
|---|---|---|
| `CAR_MASS_BT` | `180.0` | `RLConst.h:28` |
| `UU_TO_BT` / `BT_TO_UU` | `1/50` / `50` | `BulletLink.h:15` / `BulletLink.h:12` |
| `CAR_MAX_ANG_SPEED` | `5.5` | `RLConst.h:66` |
| `SUPERSONIC_MAINTAIN_MIN_SPEED` | `2100.0` | `RLConst.h:73` |
| `SUPERSONIC_MAINTAIN_MAX_TIME` | `1.0` | `RLConst.h:76` |
| `POWERSLIDE_RISE_RATE` / `POWERSLIDE_FALL_RATE` | `5.0` / `2.0` | `RLConst.h:81` / `RLConst.h:82` |
| `THROTTLE_TORQUE_AMOUNT` | `CAR_MASS_BT * 400` | `RLConst.h:84` |
| `BRAKE_TORQUE_AMOUNT` | `CAR_MASS_BT * (14.25 + 1/3)` | `RLConst.h:85` |
| `STOPPING_FORWARD_VEL` | `25.0` | `RLConst.h:87` |
| `COASTING_BRAKE_FACTOR` | `0.15` | `RLConst.h:88` |
| `BRAKING_NO_THROTTLE_SPEED_THRESH` | `0.01` | `RLConst.h:89` |
| `THROTTLE_DEADZONE` | `0.001` | `RLConst.h:90` |
| `STEER_ANGLE_FROM_SPEED_CURVE` | 6 points | `RLConst.h:418-427` |
| `POWERSLIDE_STEER_ANGLE_FROM_SPEED_CURVE` | 2 points | `RLConst.h:438-443` |
| `DRIVE_SPEED_TORQUE_FACTOR_CURVE` | 3 points | `RLConst.h:447-453` |
| `HANDBRAKE_LAT_FRICTION_FACTOR` | `0.1` | `RLConst.h:483-487` (used `Car.cpp:462`) |
| `OCTANE_WHEELBASE` | `85.0` (+51.25 − −33.75) | `Sim/Car/CarConfig/CarConfig.cpp:63,74` |
| `OCTANE_FRONT_WHEEL_RADIUS` / `OCTANE_BACK_WHEEL_RADIUS` | `12.5` / `15.0` | `CarConfig.cpp:43` / `CarConfig.cpp:48` |

### Calibration constants (NOT upstream RL values — fitted to the RocketSim fixture)

| `HandlingConfig` field | Default | Meaning |
|---|---|---|
| `steer_gain_low_speed` | `1.30` | yaw-rate gain at standstill that fades to 1.0 by `steer_gain_full_speed` (compensates for the single-track model vs. Bullet's 4-wheel yaw at low speed) |
| `steer_gain_full_speed` | `1000 uu/s` | speed where the low-speed steer gain reaches 1.0 |
| `grip_rate` | `25 /s` | lateral velocity damping rate at full grip |
| `turn_scrub` | `0.05` | forward-speed scrubbing while turning (`k·|v|·|ω|`) |

## Task 2 reference fixture

`crates/rl_mechanics/tests/fixtures/task2_octane.csv` — 8 scenarios + `tap_boost` recorded from the
real RocketSim (**v2.2.1** + Bullet, built through `rocketsim-rs`, 120 Hz, Octane, flat floor,
ball parked out of the way). Columns: `scenario,tick,t,x,y,z,vx,vy,vz,fx,fy,fz,on_ground,wheels,boost,
boosting,supersonic,handbrake`. The generator (dev-only, not shipped) ran the real C++ simulator;
the CSV is the contract the tests assert against (tolerances in `tests/car_ground_reference.rs`).

## Explicit placeholders (not yet a RocketSim port)

| Rust function | State | Planned task |
|---|---|---|
| `step_car` airborne branch | gravity + boost thrust only | Task 3 (jump, double jump, dodge, air control) |
| `step_car` ground contact | flat floor at the car's current `pos.z` | Task 5 (`CollisionWorld`) |
| `step_ball` | gravity + semi-implicit Euler only | Task 4 (drag, bounce, restitution, spin) |

## Reference values (boost tests)

`crates/rl_mechanics/tests/boost_reference.rs`:

* 2.0 s ground boost from a full tank @120 Hz → boost `33.3333`, forward speed `2300.0 uu/s`
  (throttle + boost, `CAR_MAX_SPEED` cap), supersonic `true`;
* 3.0 s → tank empty, speed `2300.0`, boost turns off the next tick and the car starts coasting;
* airborne 2 s with gravity zeroed → boost-only speed `2116.6667 uu/s` (`BOOST_ACCEL_AIR`);
* tap-boost (2 ticks held) → thrust stays on for exactly 12 ticks (0.1 s), spends 3.333 boost,
  car rolls ~12.8 uu and coasts to rest (matches fixture `tap_boost`);
* recharge mutator: +10/s after the 0.25 s delay (`RLConst.h:63-64`).
