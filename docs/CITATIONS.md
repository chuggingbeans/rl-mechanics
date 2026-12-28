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
| `step_boost` (`src/sim.rs`) | `RocketSim/src/Sim/Car/Car.cpp:500-547` (`Car::_UpdateBoost`) | `hasBoost` gate (`:502`), `BOOST_MIN_TIME` latch (`:506`), `boosting_time` (`:522-527`), drain + `time_since_boosted = 0` (`:530-535`), recharge delay/rate (`:537-544`), clamp to `BOOST_MAX` (`:545`) |
| `step_car` boost thrust (`src/sim.rs`) | `Car.cpp:531-533` | `applyCentralForce(isOnGround ? boostAccelGround : boostAccelAir * forwardDir * mass)` → acceleration `accel_ground`/`accel_air` along forward (`RLConst.h:59-60`) |

## Explicit placeholders (not yet a RocketSim port)

| Rust function | State | Planned task |
|---|---|---|
| `step_car` position integration | `pos += vel * dt` | replaced by car movement port (Task 2/3) |
| `step_ball` | gravity + semi-implicit Euler only | Task 4 (drag, bounce, restitution, spin) |

## Reference values (Task 1 tests)

`crates/rl_mechanics/tests/boost_reference.rs` asserts closed-form values derived from the cited
constants:

* 2.0 s ground boost from a full tank @120 Hz → boost `33.3333`, forward speed `1983.3333 uu/s`,
  supersonic `false`;
* 3.0 s → boost `0`, speed `2975.0 uu/s`, supersonic `true`, boost turns off the next tick;
* airborne 2.0 s → speed `2116.6667 uu/s`;
* tap-boost (2 ticks held, released) → thrust stays on for exactly 12 ticks (0.1 s) → `99.1667 uu/s`.

Fixture files extracted from live RocketSim runs are added with Tasks 2–4.
