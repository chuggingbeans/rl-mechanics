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

## Task 3 constants (`crates/rl_mechanics/src/consts.rs` + `AirConfig`)

| Rust constant | Value | Upstream citation (`RocketSim/src/...`) |
|---|---|---|
| `THROTTLE_AIR_ACCEL` | `200/3` | `RLConst.h:92`, `Car.cpp:679-681` |
| `JUMP_ACCEL` / `JUMP_IMMEDIATE_FORCE` | `4375/3` / `875/3` | `RLConst.h:94` / `RLConst.h:95`, `Car.cpp:566-567, 589` |
| `JUMP_MIN_TIME` / `JUMP_RESET_TIME_PAD` / `JUMP_MAX_TIME` | `0.025` / `1/40` / `0.2` | `RLConst.h:96` / `:97` / `:98` |
| `JUMP_PRE_MIN_ACCEL_SCALE` | `0.62` | `Car.cpp:577` |
| `DOUBLEJUMP_MAX_DELAY` | `1.25` | `RLConst.h:99`, `Car.cpp:703` |
| `DODGE_DEADZONE` | `0.5` | `Sim/Car/CarConfig/CarConfig.h:37`, `Car.cpp:705-706` |
| `FLIP_Z_DAMP_120` / `FLIP_Z_DAMP_START` / `FLIP_Z_DAMP_END` | `0.35` / `0.15` / `0.21` | `RLConst.h:102` / `:103` / `:104`, `Car.cpp:768-771` |
| `FLIP_TORQUE_TIME` | `0.65` | `RLConst.h:105`, `Car.cpp:615, 766` |
| `FLIP_PITCHLOCK_EXTRA_TIME` | `0.3` | `RLConst.h:108`, `Car.cpp:653` |
| `FLIP_INITIAL_VEL_SCALE` | `500` | `RLConst.h:109`, `Car.cpp:737` |
| `FLIP_TORQUE_X` / `FLIP_TORQUE_Y` | `260` / `224` | `RLConst.h:110` / `:111`, `Car.cpp:628-630` |
| `FLIP_FORWARD/SIDE/BACKWARD_IMPULSE_MAX_SPEED_SCALE` | `1.0` / `1.9` / `2.5` | `RLConst.h:112` / `:113` / `:114`, `Car.cpp:739-741` |
| `FLIP_BACKWARD_IMPULSE_SCALE_X` | `16/15` | `RLConst.h:115`, `Car.cpp:744` |
| `CAR_TORQUE_SCALE` | `2*pi/65536*1000` | `RLConst.h:124`, `Car.cpp:660, 673` |
| `CAR_AIR_CONTROL_TORQUE` | `[130, 95, 400]` | `RLConst.h:150`, `Car.cpp:658-660` |
| `CAR_AIR_CONTROL_DAMPING` | `[30, 20, 50]` | `RLConst.h:151`, `Car.cpp:667-672` |

### Task 3 logic

| Rust (`src/sim.rs`) | Upstream | Mirrored |
|---|---|---|
| ground jump start | `Car.cpp:551-571` | jump-reset rule (`:551-560`), immediate impulse (`:566-567`) |
| `air_step` jump force | `Car.cpp:573-595` | min-time / button-held continuation, 0.62 pre-min scale, `jump_time` counter |
| `air_step` dodge/double jump | `Car.cpp:684-797` | air-time bookkeeping, 1.25 s window, dodge deadzone, dodge impulse scaling, `flipRelTorque`, double-jump impulse, flip z-damp, flip timers |
| `air_step` angular phase | `Car.cpp:597-683` | flip torque, flip-cancel pitch scaling, air-control torque/damping, pitch lock after flip |
| `air_step` integration | `Car.cpp:188-203` + Bullet `btRigidBody::integrateVelocities` | torque applied before orientation integration; `|ang_vel| <= 5.5`, `|vel| <= 2300` clamped at end of tick |
| `air_step` air forces | `Car.cpp:679-681`, `Car.cpp:529-533`, gravity | air throttle, air boost, gravity |

### Task 3 fixture

`crates/rl_mechanics/tests/fixtures/task3_octane.csv` - 11 scenarios recorded from RocketSim v2.2.1
(Octane, flat floor, 120 Hz): `jump_tap`, `jump_hold`, `double_jump`, `dodge_forward`, `dodge_back`,
`dodge_yaw_pos`, `dodge_yaw_neg`, `air_pitch`, `air_yaw`, `air_roll`, `air_throttle`. Dodge
comparisons stop before the real car's 3D hitbox touches the floor (nose/tail/wheels); box-vs-floor
collision response is still not modelled (Task 5's `CollisionWorld` lands the car at its origin,
not at the body box).

## Task 4 constants (`crates/rl_mechanics/src/consts.rs` + `BallConfig`)

| Rust constant | Value | Upstream citation (`RocketSim/src/...`) |
|---|---|---|
| `BALL_MASS_BT` | `30` (`CAR_MASS_BT / 6`) | `RLConst.h:29` |
| `BALL_REST_Z` | `93.15` | `RLConst.h:43` (fixture offset; our floor rest = radius) |
| `BALL_COLLISION_RADIUS_SOCCAR` | `91.25` | `RLConst.h:117`, `Sim/MutatorConfig/MutatorConfig.cpp:10-21` |
| `BALL_MAX_ANG_SPEED` | `6.0` | `RLConst.h:44`, `Ball.cpp:135-136` |
| `BALL_DRAG` | `0.03` | `RLConst.h:45`, `Ball.cpp:96` (`m_linearDamping`) |
| `BALL_FRICTION` | `0.35` | `RLConst.h:46`, `Ball.cpp:97` |
| `BALL_RESTITUTION` | `0.6` | `RLConst.h:47`, `Ball.cpp:98` |
| `BALL_MAX_SPEED` (Task 1) | `6000` | `RLConst.h:54`, `Ball.cpp:130-131` |
| `BallConfig::restitution_min_speed` | `20` uu/s | calibrated: resting-contact bounce cutoff (Bullet contact solver behaves like this) |

### Task 4 logic

| Rust (`src/sim.rs`) | Upstream | Mirrored |
|---|---|---|
| `step_ball` gravity + damping | `RLConst.h:12,45`, `Ball.cpp:96`, Bullet `btRigidBody::applyDamping` | `v += g dt`; `v *= (1 - drag)^dt`; angular damping 0 (`btRigidBody.h:150`) |
| `step_ball` floor contact | `Ball.cpp:97-98` + Bullet contact solver (`btSequentialImpulseConstraintSolver`, sphere-mesh) | normal restitution `0.6`, Coulomb friction `0.35` on contact slip `v + w x (-r n)`, solid-sphere inertia `2/5 m r^2`; plain plane instead of Bullet's triangle mesh + margins |
| `step_ball` clamps | `Ball.cpp:126-138` | `|vel| <= ballMaxSpeed`, `|w| <= 6` |

`crates/rl_mechanics/tests/fixtures/task4_ball.csv` - 7 scenarios recorded from RocketSim v2.2.1
(no cars, flat floor, 120 Hz): `drop`, `throw`, `throw_arc`, `throw_spin_back`, `throw_spin_top`,
`max_speed`, `bounce_spin`.

## Task 5 — units, world queries and facade (design layer, no new RL constants)

| Rust item | Upstream / design source | Notes |
|---|---|---|
| `Units::STOCK` (`meters_per_uu = 0.01`) | Rocket League scale: `BulletLink.h:15` (`UU_TO_BT = 1/50`) and `:12` (`BT_TO_UU = 50`) | 1 uu = 1 cm stock; presentation-only, never touches simulation math |
| `Units::pos_to_engine_yup` / `pos_from_engine_yup` | engine frame mapping | core `(x, y, z)` uu -> engine `(x, z, y) * meters_per_uu` (+Y up: Unity/Godot); quaternion conjugation by the swap reflection: `q' = (-x, -z, -y, w)`, so `S(q v) = q' S(v)` |
| `Units::pos_to_engine_zup` / `pos_from_engine_zup` | engine frame mapping | same axes, metres (+Z up: Unreal) |
| `CollisionWorld::raycast`, `CollisionWorld::sweep_sphere` | abstraction over RocketSim's Bullet world (`btCollisionWorld` ray tests, `btSphereShape` sweeps) | host engine answers in core uu / +Z-up coords; `FlatFloor` and `PlaneWorld` are analytic reference implementations (`src/collision.rs`) |
| `step_car_with` ground probe + landing | RocketSim drives on 4 Bullet wheel raycasts + suspension (`Car.cpp:352-498` `_UpdateWheels`, `Sim/btVehicleRL/btVehicleRL.cpp:306-380`) | simplified to one downward ray under the car origin: probe up 30 uu / snap down 25 uu (`GROUND_PROBE_UP`, `GROUND_SNAP_DOWN` in `sim.rs`; terrain model parameters, not RL constants); floor accepted when `normal.z >= 0.5`; on slopes the ground frame follows the normal (`align_to_normal`), forces act in the tangent plane and gravity's tangential component pulls along the slope (zero on flat ground, so the flat-floor fixtures are unchanged); landing ray starts `LANDING_SKIN_UP` 8 uu above the previous position and ends 1 uu below the new one, at the new x/y; car lands at its origin, no box/wheel contacts |
| `step_ball_with` sphere sweep bounce | Bullet sphere-mesh contact (`Ball.cpp:90-115` + sequential-impulse solver) | sweep finds the first contact the sphere moves into; bounce applies the Task 4 restitution/friction/spin math against the hit normal; resting contact (`fraction == 0`) keeps tangential travel and pushes out; same `restitution_min_speed` cutoff; `FlatFloor` is the default (`step_ball`) |
| `Simulation<W>::step` | `Arena::Step` (`Sim/Arena/Arena.cpp:689`) | one fixed tick: car then ball, deterministic, no RNG |

`crates/rl_mechanics/tests/world_reference.rs` covers: `FlatFloor` vs `PlaneWorld::floor(0)`
equivalence and raw query equivalence, plane queries, wall bounce (restitution + friction spin),
ceiling bounce, raised floor drive + jump + landing, ball on a raised floor, ledge fall via a
custom host `CollisionWorld`, `Units` conversions and rotation consistency, `Simulation` facade
and config overrides.

## Task 6 — car hitboxes and car–ball contact

### Hitboxes (`CarHitbox` presets in `src/hitbox.rs`)

| Car | Length (uu) | Width (uu) | Height (uu) | Forward offset | Elevation | Front / back wheel radius |
|---|---|---|---|---|---|---|
| Octane | `118.007` | `84.1994` | `36.1591` | `13.8757` | `20.755` | `12.5` / `15.0` |
| Dominus | `127.927` | `83.2799` | `31.3` | `9.0` | `15.75` | `12.0` / `13.5` |

* RocketSim source: `Sim/Car/CarConfig/CarConfig.cpp:21-22` (`HITBOX_SIZES` Octane `120.507 x
  86.6994 x 38.6591`, Dominus `130.427 x 85.7799 x 33.8`), `:31-33` (`HITBOX_OFFSETS` Octane
  `(13.8757, 0, 20.755)`, Dominus `(9, 0, 15.75)`), `:42-50` wheel radii. RocketSim constructs the
  collision shape as `btBoxShape((config.hitboxSize * UU_TO_BT) / 2)` (`Car.cpp:210`); its sizes
  include a 2.5 uu Bullet margin per axis (`CAR_HITBOX_BULLET_MARGIN`), so the real box is
  RocketSim's size minus 2.5 (`118.007 x 84.1994 x 36.1591` etc.).
* Public Rocket League hitbox tables agree: <https://rl.source.gs/hitboxes/> (Octane
  `118.01 x 84.2 x 36.16`, forward `13.88`, above `20.75`; Dominus `127.93 x 83.28 x 31.3`,
  forward `9`, above `15.75`), Liquipedia `List_of_car_stats`, RL.Fandom `Body_Type`
  (`118.0074 x 84.19941 x 36.15907`, `127.9268 x 83.27995 x 31.3`).
* The hitbox centre sits at `(forward_offset, 0, elevation)` in car-local space (+X forward, +Y
  lateral, +Z up, origin at the ground contact). `corners` / `signed_distance` / `closest_point` /
  `sphere_contact` are analytic queries on that box.

### Car–ball contact constants (`src/consts.rs`)

| Rust constant | Value | Upstream citation (`RocketSim/src/...`) |
|---|---|---|
| `CAR_MASS_BT` / `BALL_MASS_BT` | `180` / `30` | `RLConst.h:28` / `:29` (`CAR_MASS_BT / 6`) |
| `CAR_COLLISION_FRICTION` / `CAR_COLLISION_RESTITUTION` | `0.3` / `0.1` | `RLConst.h:31-32`, `Car.cpp:234-235` |
| `CARBALL_COLLISION_FRICTION` / `CARBALL_COLLISION_RESTITUTION` | `2.0` / `0.0` | `RLConst.h:34-35`, `Ball.cpp:244-245` |
| `CARWORLD_COLLISION_FRICTION` / `CARWORLD_COLLISION_RESTITUTION` | `0.3` / `0.3` | `RLConst.h:37-38` |
| `BALL_CAR_EXTRA_IMPULSE_Z_SCALE` | `0.35` | `RLConst.h:135`, `Ball.cpp:272-273` |
| `BALL_CAR_EXTRA_IMPULSE_FORWARD_SCALE` | `0.65` | `RLConst.h:136`, `Ball.cpp:276-277` |
| `BALL_CAR_EXTRA_IMPULSE_MAXDELTAVEL_UU` | `4600` | `RLConst.h:138`, `Ball.cpp:267` |
| `BALL_CAR_EXTRA_IMPULSE_FACTOR_CURVE` | `(0,0.65) (500,0.65) (2300,0.55) (4600,0.30)` | `RLConst.h:496-503`, `Ball.cpp:278` |
| `CAR_HITBOX_BULLET_MARGIN` | `2.5` | `CarConfig.cpp:20-22` vs real hitbox (Bullet box margin, `Car.cpp:210`) |

### Task 6 logic

| Rust (`src/hitbox.rs`) | Upstream | Mirrored |
|---|---|---|
| `CarHitbox::sphere_contact` | Bullet box-sphere contact (`btBoxShape`, `Car.cpp:210`) | analytic OBB vs sphere: outside contact normal/depth/point, inside contact through the nearest face |
| `collide_car_ball` contact impulse | `Arena::_BtCallback_OnCarBallCollision` (`Sim/Arena/Arena.cpp:316-321`) → `Ball::_OnHit` (`Sim/Ball/Ball.cpp:237-250`) + Bullet solver | masses 180:30, restitution 0.0 (`CARBALL_COLLISION_RESTITUTION`), normal impulse on both bodies; ball pushed out of the box |
| `collide_car_ball` extra hit impulse | `Ball::_OnHit` (`Ball.cpp:252-283`) + `Ball::_FinishPhysicsTick` cache (`Ball.cpp:252-291`), cooldown `tickCount > last + 1` | `relSpeed = min(|relVel|, 4600)`, `hitDir = normalize(relPos * (1, 1, 0.35))`, pulled 65 % toward the car's forward axis, `hitDir * relSpeed * curve(relSpeed)` added to the ball after the contact impulse, once per two ticks, speed clamped to 6000 |
| `collide_car_ball` ball rotation | Bullet angular impulse from car–ball friction | **not modelled** (ball spin from the hit is unchanged) |
| car rotation from ball hit | Bullet applies impulse at the contact point on the car box | **not modelled** (car linear velocity only) |

`crates/rl_mechanics/tests/hitbox_reference.rs` covers the presets, OBB geometry, every contact
case and the car–ball impulse + curve + cooldown. It is not yet compared against a RocketSim
car–ball fixture (RocketSim's result also depends on Bullet's contact solver and the car's full
rigid body).

## Task 7 — wall / steep-surface driving and `SoccarArena`

### Wall driving (`src/sim.rs`, `src/consts.rs`) — model parameters, not RL constants

| Rust item | Value | Notes |
|---|---|---|
| `WALL_STICK_MIN_SPEED` | `550.0` uu/s | model parameter: minimum approach speed into a wall for `try_stick_to_wall` to hand the car onto the wall |
| ground probe axis | `-car.up()` | follows the car's up axis; flat ground (up = +Z) is identical to the previous world -Z probe |
| ground probe drivability | `normal·up_prev > 0.5` OR `normal.z > -0.2` | continuous-curve follow + already-on-wall / slight overhang contact; flat ceiling only via continuous transition |
| air landing acceptance | `normal.z > -0.2` | was `normal.z >= 0.5`; steep ramps now landable |
| `try_stick_to_wall` | — | model behaviour: project velocity onto wall plane, use wall up-tangent `normalize(Z - n (Z·n))` for head-on/sideways hits, ground the car, remove normal velocity, clamp to `CAR_MAX_SPEED` |

`GROUND_PROBE_UP` (30), `GROUND_SNAP_DOWN` (25), `LANDING_SKIN_UP` (8) remain model parameters (terrain),
unchanged from Task 5.

### `SoccarArena` (`src/arena.rs`) — dimensions

Standard soccar arena (model parameters; cite RocketSim/RL arena data where available):
field 10240 × 8192 uu (X ∈ [-5120, 5120], Y ∈ [-4096, 4096]), ceiling 2044 uu; goal opening
1786 × 642.775 uu; goal depth 880 uu (back wall at |X| = 6000). Rectangular box (no curved corners)
in this version. Boost pads: 6 big (100) + 28 small (12), symmetric about field centre, on the floor.

### Flip resets (`src/hitbox.rs`) — model mechanic (RL rule, not simulated by RocketSim)

RocketSim exposes only `CarState::HasFlipReset()` / `GotFlipReset()` (`Car.cpp:313-317`) queries and
does **not** simulate ball-based flip resets, so this is a model mechanic following the Rocket
League rule: a car in the air that touches the ball with all four wheels gets its flip/jump back.

| Rust item | Rule / source | Notes |
|---|---|---|
| trigger condition | `!car.is_on_ground` AND all four wheel spheres touch the ball | wheel contact = `distance(ball centre, wheel centre) <= ball.radius + wheel.radius` |
| wheel positions | `CarConfig.cpp` `FRONT_WHEELS_OFFSET` / `BACK_WHEELS_OFFSET` (`:63, 74` for Octane) | stored as `CarHitbox::front_wheels_offset` / `back_wheels_offset` (and `front_wheel_{x,y,z}` / `back_wheel_{x,y,z}`); Octane `(51.25, ±25.90, 20.755)` and `(-33.75, ±29.50, 20.755)`; Dominus `(50.30, ±31.10, 15.75)` and `(-34.75, ±33.00, 15.75)` |
| wheel radii | `CarConfig.cpp` `FRONT_WHEEL_RADS` / `BACK_WHEEL_RADS` (`:43, 48`) | `CarHitbox::front_wheel_radius` / `back_wheel_radius` |
| state reset | clear `has_jumped`, `has_double_jumped`, `has_flipped`, `is_flipping`, `is_jumping`, `flip_time`, `jump_time`, `flip_rel_torque`; set `air_time_since_jump = 0.0` | keeps `is_on_ground = false`; no impulse added to the car; ball still gets the normal hitbox contact impulse |
| report | `BallHitResult.flip_reset: bool` | `true` only on an actual all-wheel contact that tick; `false` otherwise (including on the ground) |
| window | none — triggers on each new all-wheel touch | after using the new flip, touching again with all four wheels resets once more |

Wheel offsets are cited from `CarConfig.cpp`; the contact model (sphere-vs-sphere per wheel) is a
model approximation documented here.

## Explicit placeholders (not yet a RocketSim port)

| Rust function | State | Planned task |
|---|---|---|
| `step_car` ground/floor contact | plane/ray probe at the car origin via `CollisionWorld` (floor, raised floors, ledges); no 3D chassis/wheel box vs world, no wheel suspension, no auto-flip/auto-roll, no slope alignment; adapters layer hitbox hull sweeps on top | adapters / later |
| ball vs walls/ceilings/floors | sphere sweep against the `CollisionWorld` normal (floor by default, any plane/mesh the host returns) | done (Task 5) |
| car–ball hits | `collide_car_ball` — real hitbox, mass ratio, RL extra hit impulse, speed clamp; car spin/friction and car rotation from the hit not modelled | done (Task 6), refinements later |
| car–car collisions | not modelled (only one car in the core) | later |

## Reference values (boost tests)

`crates/rl_mechanics/tests/boost_reference.rs`:

* 2.0 s ground boost from a full tank @120 Hz → boost `33.3333`, forward speed `2300.0 uu/s`
  (throttle + boost, `CAR_MAX_SPEED` cap), supersonic `true`;
* 3.0 s → tank empty, speed `2300.0`, boost turns off the next tick and the car starts coasting;
* airborne 2 s with gravity zeroed → boost-only speed `2116.6667 uu/s` (`BOOST_ACCEL_AIR`);
* tap-boost (2 ticks held) → thrust stays on for exactly 12 ticks (0.1 s), spends 3.333 boost,
  car rolls ~12.8 uu and coasts to rest (matches fixture `tap_boost`);
* recharge mutator: +10/s after the 0.25 s delay (`RLConst.h:63-64`).
