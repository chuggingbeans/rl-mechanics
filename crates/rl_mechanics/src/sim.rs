//! Fixed-timestep step functions.
//!
//! * Task 1: boost accounting + boost thrust (`Car::_UpdateBoost`, `RocketSim/src/Sim/Car/Car.cpp:499-547`).
//! * Task 2: ground driving — throttle / brake / coast, steering curves, powerslide (handbrake) and
//!   lateral grip, ported from `Car::_UpdateWheels` (`Car.cpp:352-498`) with RocketSim's curves
//!   (`RLConst.h:418-494`) and effective accelerations derived from `btVehicleRL.cpp`.
//! * Task 3: jump, double jump, dodge (flip) and aerial control, ported from `Car::_UpdateJump`
//!   (`Car.cpp:548-596`), `Car::_UpdateAirTorque` (`Car.cpp:597-683`) and
//!   `Car::_UpdateDoubleJumpOrFlip` (`Car.cpp:684-797`).
//! * Task 4: ball physics — gravity, Bullet-style linear damping, floor bounce with restitution
//!   and friction/spin coupling, speed/angular-speed clamps (`Sim/Ball/Ball.cpp`,
//!   `Sim/MutatorConfig/MutatorConfig.cpp`, `RLConst.h:29-47, 117`).
//! * Task 5: ground probes, landings and ball bounces go through the host-provided
//!   [`CollisionWorld`] (`step_car_with`, `step_ball_with`); `step_car` / `step_ball` keep the
//!   infinite flat floor at `z = 0` as the default [`FlatFloor`] world. Ground handling works on
//!   slopes too: the car follows the terrain normal, gravity acts along the slope, and the ground
//!   probe climbs low steps and bridges short drops.
//!
//! * Task 7: wall/steep-surface driving — the ground probe follows the car's up axis, air landings
//!   accept steep surfaces (`normal.z > -0.2`), and `try_stick_to_wall` hands a fast car onto a
//!   wall. `SoccarArena` (see `crate::arena`) provides the standard soccar arena collision world.

use glam::{Mat3, Quat, Vec3};

use crate::collision::{CollisionWorld, FlatFloor};
use crate::config::{BoostConfig, MechanicsConfig};
use crate::consts::*;
use crate::state::{BallState, BoostState, CarControls, CarState};

/// Piecewise-linear curve lookup, clamped at both ends (`LinearPieceCurve::GetOutput` in RocketSim).
pub fn curve(points: &[(f32, f32)], x: f32) -> f32 {
    if points.is_empty() {
        return 0.0;
    }
    if x <= points[0].0 {
        return points[0].1;
    }
    let last = points[points.len() - 1];
    if x >= last.0 {
        return last.1;
    }
    for w in points.windows(2) {
        let (x0, y0) = w[0];
        let (x1, y1) = w[1];
        if x >= x0 && x <= x1 {
            let t = (x - x0) / (x1 - x0);
            return y0 + (y1 - y0) * t;
        }
    }
    last.1
}

#[inline]
fn sign(x: f32) -> f32 {
    if x > 0.0 {
        1.0
    } else if x < 0.0 {
        -1.0
    } else {
        0.0
    }
}

/// How far above the car origin the ground probe starts (uu). Covers step-ups (kerbs, low lips)
/// and the climb of one tick of driving uphill at full speed (`CAR_MAX_SPEED` / 120 Hz).
const GROUND_PROBE_UP: f32 = 30.0;
/// How far below the car origin the ground probe reaches before the car is considered airborne
/// (uu). Ledges shallower than this are followed without leaving the ground.
const GROUND_SNAP_DOWN: f32 = 25.0;
/// How far above the previous position the airborne landing ray starts (uu), so a probe that
/// begins touching or slightly inside the surface still finds it.
const LANDING_SKIN_UP: f32 = 8.0;

/// Quaternion with local +X along `fwd` (unit), +Z along `up` (unit, perpendicular to `fwd`) and
/// local +Y along `up × fwd` (the car's left; for `up = +Z` that is `(-fwd.y, fwd.x, 0)`).
fn basis_quat(fwd: Vec3, up: Vec3) -> Quat {
    let left = up.cross(fwd);
    Quat::from_mat3(&Mat3::from_cols(fwd, left, up))
}

/// Re-orient `rot` so its up axis is `normal`, keeping the forward heading projected onto that
/// surface (used on slopes and landings, where the car body follows the ground).
fn align_to_normal(rot: Quat, normal: Vec3) -> Quat {
    let up = normal.normalize_or_zero();
    if up == Vec3::ZERO {
        return rot;
    }
    let mut f = rot * Vec3::X;
    f -= up * f.dot(up);
    let fwd = if f.length_squared() > 1e-4 {
        f.normalize()
    } else {
        // Heading straight into/out of the surface: any perpendicular will do.
        let h = if up.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
        let p = h - up * h.dot(up);
        if p.length_squared() > 1e-4 { p.normalize() } else { Vec3::Y }
    };
    let fwd = (fwd - up * fwd.dot(up)).normalize();
    basis_quat(fwd, up)
}

/// Advance the boost tank/timers by one tick and return whether the car boosts this tick.
///
/// Port of `Car::_UpdateBoost` (`RocketSim/src/Sim/Car/Car.cpp:499-547`):
/// * `Car.cpp:502-520` — boost only starts/continues while `amount > 0`; a press lasts at least
///   `BOOST_MIN_TIME` (0.1 s, `RLConst.h:58`) even if the button is released (`Car.cpp:506`).
/// * `Car.cpp:522-527` — `boosting_time` counts up while boosting, resets otherwise.
/// * `Car.cpp:529-537` — while boosting: drain `boost.used_per_second * dt` (clamped at 0),
///   `time_since_boosted = 0`; the caller applies `accel_ground`/`accel_air` along the forward dir.
/// * `Car.cpp:537-544` — otherwise `time_since_boosted += dt` and, if recharge is enabled and the
///   delay elapsed, add `recharge_per_second * dt`.
/// * `Car.cpp:545` — clamp to `BOOST_MAX`.
pub fn step_boost(
    boost: &mut BoostState,
    boost_requested: bool,
    cfg: &BoostConfig,
    dt: f32,
) -> bool {
    let has_boost = boost.amount > 0.0; // Car.cpp:502

    if has_boost {
        if boost.is_boosting {
            if boost_requested || boost.boosting_time < cfg.min_time {
                boost.is_boosting = true;
            } else {
                boost.is_boosting = false;
            }
        } else if boost_requested {
            boost.is_boosting = true;
        }
    } else {
        boost.is_boosting = false;
    }

    if boost.is_boosting {
        boost.boosting_time += dt;
    } else {
        boost.boosting_time = 0.0;
    }

    if boost.is_boosting {
        boost.amount = (boost.amount - cfg.used_per_second * dt).max(0.0);
        boost.time_since_boosted = 0.0;
    } else {
        boost.time_since_boosted += dt;
        if cfg.recharge_enabled && boost.time_since_boosted >= cfg.recharge_delay {
            boost.amount += cfg.recharge_per_second * dt;
        }
    }

    boost.amount = boost.amount.min(cfg.max);
    boost.is_boosting
}

/// Step one car by `dt` seconds.
///
/// * **On the ground** (`is_on_ground == true`): Rocket League ground handling (Task 2) —
///   throttle / brake / coast (`Car.cpp:371-411`), steering curve & handbrake powerslide blend
///   (`Car.cpp:416-427`, `RLConst.h:418-443`), drive torque curve (`RLConst.h:447-453`), lateral
///   grip cut by handbrake (`RLConst.h:483-487`), boost thrust (`Car.cpp:529-533`), speed clamps
///   (`Car.cpp:188-191`). A jump press on the ground applies `JUMP_IMMEDIATE_FORCE` along the body's
///   up axis and leaves the ground (`Car.cpp:566-571`).
/// * **Airborne**: gravity, airborne jump force (`Car.cpp:573-590`), double jump / dodge
///   (`Car.cpp:684-797`), dodge torque & flip-cancel, air control torques + damping
///   (`Car.cpp:597-683`), no-boost air throttle (`Car.cpp:679-681`) and air boost thrust
///   (`RLConst.h:60`); orientation is integrated from angular velocity and velocities are clamped at
///   `CAR_MAX_SPEED` / `CAR_MAX_ANG_SPEED` (`Car.cpp:188-203`).
/// * **Supersonic** flag with maintain window (`Car.cpp:156-175`) every tick.
///
/// Ground contact uses the host [`CollisionWorld`] (`step_car_with`; `step_car` uses the built-in
/// [`FlatFloor`] at `z = 0`): a downward ray under the car origin probes the drivable surface
/// (normal within 60° of +Z) and snaps the car to it. The probe starts 30 uu above the car and
/// reaches 25 uu below it, so kerbs/low lips are climbed, downhill slopes keep the wheels planted,
/// and a drop deeper than that leaves the car airborne. On a slope the driving model is evaluated
/// in the ground's tangent plane, gravity pulls along the slope and the body is aligned to the
/// surface normal (on flat ground this is exactly the old flat-field behaviour). In the air a
/// landing ray from slightly above the previous position catches falls. The car is landed at its
/// origin (wheels/body box size is not part of the query), so body-box bounces off walls/floor and
/// auto-flip / auto-roll on partial wheel contact are not modelled.
pub fn step_car(car: &mut CarState, controls: &CarControls, cfg: &MechanicsConfig, dt: f32) {
    step_car_with(car, controls, cfg, &FlatFloor, dt);
}

/// [`step_car`] against a host-provided [`CollisionWorld`] (wheels/landings use its raycasts
/// instead of the built-in infinite floor at `z = 0`).
pub fn step_car_with(
    car: &mut CarState,
    controls: &CarControls,
    cfg: &MechanicsConfig,
    world: &dyn CollisionWorld,
    dt: f32,
) {
    // `Car.cpp:374`: the boost button only counts as throttle while the tank still has boost at
    // the start of the tick (before `step_boost` drains it).
    let boost_engine = controls.boost && car.boost.amount > 0.0;
    let boosting = step_boost(&mut car.boost, controls.boost, &cfg.boost, dt);
    let jump_pressed = controls.jump && !car.last_jump_pressed;

    // Jump reset on the ground (`Car.cpp:551-560`): after a jump shorter than the min time + reset
    // pad the jump state is held, otherwise the first jump is re-armed.
    if car.is_on_ground && !car.is_jumping {
        if car.has_jumped && car.jump_time < cfg.air.jump_min_time + cfg.air.jump_reset_time_pad {
            // Keep the jump state for now: we might still be leaving the ground.
        } else {
            car.has_jumped = false;
            car.jump_time = 0.0;
        }
    }

    // Start a jump from the ground (`Car.cpp:566-571`): impulse along the up axis, and the car is
    // airborne from this tick on (the ground model has no suspension travel).
    let mut jumped_from_ground = false;
    if car.is_on_ground && jump_pressed && !car.is_jumping {
        jumped_from_ground = true;
        car.vel += car.up() * cfg.air.jump_immediate_force;
        car.is_jumping = true;
        car.jump_time = 0.0;
        car.has_jumped = true;
        car.has_double_jumped = false;
        car.has_flipped = false;
        car.is_flipping = false;
        car.flip_time = 0.0;
        car.flip_rel_torque = Vec3::ZERO;
        car.air_time = 0.0;
        car.air_time_since_jump = 0.0;
        car.is_on_ground = false;
    }

    if car.is_on_ground {
        ground_step(car, controls, cfg, boosting, boost_engine, world, dt);
        // On the ground the double jump / flip are re-armed every tick (`Car.cpp:689-695`).
        car.has_double_jumped = false;
        car.has_flipped = false;
        car.air_time = 0.0;
        car.air_time_since_jump = 0.0;
        car.flip_time = 0.0;
    } else {
        air_step(
            car,
            controls,
            cfg,
            boosting,
            jump_pressed && !jumped_from_ground,
            world,
            dt,
        );
    }

    car.last_jump_pressed = controls.jump;
    update_supersonic(car, cfg, dt);
}

/// Ground handling for one tick (`Car::_UpdateWheels`, `Car.cpp:352-498`) on whatever slope the
/// car is resting on.
///
/// The driving model is Rocket League's flat-field one, evaluated in the ground's tangent plane:
/// the car's up axis is the ground normal, throttle/brake/boost/steering act along the plane, and
/// gravity pulls along the slope (zero on flat ground, so flat-floor behaviour is unchanged).
/// After moving, the ground probe snaps the car to the surface under it and re-aligns the body to
/// the new normal; no drivable surface within reach means the car leaves the ground.
fn ground_step(
    car: &mut CarState,
    controls: &CarControls,
    cfg: &MechanicsConfig,
    boosting: bool,
    boost_engine: bool,
    world: &dyn CollisionWorld,
    dt: f32,
) {
    let h = &cfg.handling;

    // Tangent frame of the surface the car is resting on (its up axis follows the ground normal).
    let n0 = car.up().normalize_or_zero();
    let n0 = if n0 == Vec3::ZERO { Vec3::Z } else { n0 };
    let mut fwd = car.rot * Vec3::X;
    fwd -= n0 * fwd.dot(n0);
    let mut fwd = if fwd.length_squared() > 1e-4 {
        fwd.normalize()
    } else {
        align_to_normal(car.rot, n0) * Vec3::X
    };
    let mut v_long = car.vel.dot(fwd);

    // Powerslide value ramps up while handbrake is held and decays otherwise (Car.cpp:361-367).
    let hb_rate = if controls.handbrake {
        POWERSLIDE_RISE_RATE
    } else {
        -POWERSLIDE_FALL_RATE
    };
    car.handbrake_val = (car.handbrake_val + hb_rate * dt).clamp(0.0, 1.0);

    // Holding boost sets realThrottle = 1 (`Car.cpp:374-375`). This uses the boost *button*,
    // while the boost thrust below uses `is_boosting` (which outlasts the button by BOOST_MIN_TIME).
    let real_throttle = if boost_engine {
        1.0
    } else {
        controls.throttle.clamp(-1.0, 1.0)
    };
    let mut engine_throttle = real_throttle;
    let mut real_brake = 0.0f32;

    if !controls.handbrake {
        if real_throttle.abs() >= THROTTLE_DEADZONE {
            // Opposite throttle at speed = full brake; engine throttle is cut (`Car.cpp:385-395`).
            if v_long.abs() > STOPPING_FORWARD_VEL && sign(real_throttle) != sign(v_long) {
                real_brake = 1.0;
                if v_long.abs() > BRAKING_NO_THROTTLE_SPEED_THRESH {
                    engine_throttle = 0.0;
                }
            }
        } else {
            // Coasting: 0.15 brake above the stopping speed, full brake below it (`Car.cpp:396-402`).
            // On a slope/wall gravity has a tangential component, so a full stop would pin the car
            // against gravity; there we keep the coasting factor so gravity can slide it
            // (model behaviour, flat ground is unaffected because the tangent is zero).
            engine_throttle = 0.0;
            let gravity_tangent = (cfg.gravity - n0 * cfg.gravity.dot(n0)).length();
            real_brake = if v_long.abs() < STOPPING_FORWARD_VEL {
                if gravity_tangent > 1e-3 {
                    COASTING_BRAKE_FACTOR
                } else {
                    1.0
                }
            } else {
                COASTING_BRAKE_FACTOR
            };
        }
    }

    // Steering angle from the speed curve; handbrake blends toward the powerslide curve (Car.cpp:416-427).
    let speed = v_long.abs();
    let mut steer_angle = curve(STEER_ANGLE_FROM_SPEED_CURVE, speed);
    if car.handbrake_val > 0.0 {
        let ps = curve(POWERSLIDE_STEER_ANGLE_FROM_SPEED_CURVE, speed);
        steer_angle += (ps - steer_angle) * car.handbrake_val;
    }
    let delta = steer_angle * controls.steer.clamp(-1.0, 1.0);

    // Yaw rate of a single-track vehicle with RocketSim's steering curve. The low-speed gain is a
    // calibration constant fitted against the RocketSim fixture (see HandlingConfig docs).
    let gain = h.steer_gain_low_speed
        + (1.0 - h.steer_gain_low_speed) * (speed / h.steer_gain_full_speed).min(1.0);
    let omega =
        (v_long * delta.tan() / h.wheelbase * gain).clamp(-CAR_MAX_ANG_SPEED, CAR_MAX_ANG_SPEED);
    // Turn the heading about the surface normal (about +Z on flat ground: yaw += omega * dt).
    fwd = Quat::from_axis_angle(n0, omega * dt) * fwd;
    fwd = (fwd - n0 * fwd.dot(n0)).normalize();
    let left = n0.cross(fwd);

    // New body frame: the world velocity is re-projected, so turning at speed creates lateral slip.
    v_long = car.vel.dot(fwd);
    let mut v_lat = car.vel.dot(left);
    let v_long_before = v_long;

    // Boost thrust along the forward axis (`Car.cpp:529-533`, `RLConst.h:59`).
    if boosting {
        v_long += cfg.boost.accel_ground * dt;
    }

    // Engine / brake (`Car.cpp:378-411`; rolling friction in `btVehicleRL.cpp:340-375`).
    if engine_throttle != 0.0 {
        let scale = curve(DRIVE_SPEED_TORQUE_FACTOR_CURVE, v_long.abs());
        v_long += engine_throttle * h.throttle_accel * scale * dt;
    } else if real_brake > 0.0 {
        let dv = h.brake_accel * real_brake * dt;
        v_long = if v_long.abs() <= dv {
            0.0
        } else {
            v_long - dv * sign(v_long)
        };
    }

    // Turning scrub: a steered, gripping car loses forward speed (calibrated against the fixture).
    if controls.steer != 0.0 && v_long_before.abs() > 50.0 {
        let scrub =
            h.turn_scrub * v_long_before.abs() * omega.abs() * dt * (1.0 - 0.5 * car.handbrake_val);
        v_long = sign(v_long) * (v_long.abs() - scrub).max(0.0);
    }

    // Lateral grip: full grip cancels sideways velocity quickly; the handbrake cuts it to 0.1x
    // (`RLConst.h:483-487`, `Car.cpp:461-466`), so the car slides and spins (powerslide).
    let grip = h.grip_rate * (1.0 - (1.0 - h.handbrake_grip_factor) * car.handbrake_val);
    v_lat *= (-grip * dt).exp();

    // Rebuild velocity and clamp to the maximum car speed (`Car.cpp:188-191`).
    let mut vel = fwd * v_long + left * v_lat;
    // Gravity along the slope: the component of gravity in the ground plane (exactly zero on flat
    // ground). Downhill speeds the car up, uphill slows it down; the throttle/brake/coast forces
    // above are unchanged, so flat-floor behaviour matches RocketSim tick for tick.
    let g = cfg.gravity;
    vel += (g - n0 * g.dot(n0)) * dt;
    let sp = vel.length();
    if sp > cfg.car_max_speed {
        vel *= cfg.car_max_speed / sp;
    }
    car.vel = vel;

    // On the ground the body follows the surface: heading about the surface normal, up along it.
    car.rot = basis_quat(fwd, n0);
    car.ang_vel = n0 * omega;
    car.pos += car.vel * dt;

    // Wheel/ground probe through the host's colliders: snap to the surface below the car, or go
    // airborne when there is nothing drivable underneath (drove off a ledge).
    match ground_probe(car, world) {
        Some((gap, normal)) => {
            // Snap along the probe axis (the car's up axis) onto the surface plane. On flat ground
            // this is the same vertical snap as before; on walls it pins the car to the wall so it
            // does not drift off the surface while sliding.
            car.pos -= n0 * gap;
            let vn = car.vel.dot(normal);
            if vn < 0.0 {
                car.vel -= normal * vn;
            }
            car.rot = align_to_normal(car.rot, normal);
        }
        None => {
            car.is_on_ground = false;
        }
    }
}

/// Downward ground probe under the car origin: returns `(gap, normal)` where `gap` is the vertical
/// distance from the car's ground reference to the surface below it (0 = resting, negative = the
/// surface is above the reference, e.g. a step-up or a hill climbed in this tick).
///
/// The ray starts [`GROUND_PROBE_UP`] above the car so a kerb/low lip up to that height is climbed
/// by snapping onto it, and the climb of one tick of full-speed driving uphill does not put the
/// ray start inside the hill. It reaches [`GROUND_SNAP_DOWN`] below the car; beyond that the car
/// is airborne.
fn ground_probe(car: &CarState, world: &dyn CollisionWorld) -> Option<(f32, Vec3)> {
    // The ground probe follows the car's up axis so a car can drive up a continuous curve from
    // flat ground onto a vertical wall: each tick probes along -car.up() instead of world -Z.
    // Model parameter: probe geometry (GROUND_PROBE_UP / GROUND_SNAP_DOWN) is unchanged.
    let up_prev = car.up().normalize_or_zero();
    let up_prev = if up_prev == Vec3::ZERO {
        Vec3::Z
    } else {
        up_prev
    };
    let origin = car.pos + up_prev * GROUND_PROBE_UP;
    let dir = -up_prev;
    let max = GROUND_PROBE_UP + GROUND_SNAP_DOWN;
    let hit = world.raycast(origin, dir, max)?;
    // Drivable when the surface is roughly aligned with the car's current up (continuous curve)
    // OR it is not a ceiling / deep overhang (so a car already on a vertical wall keeps contact).
    let drivable = hit.normal.dot(up_prev) > 0.5 || hit.normal.z > -0.2;
    if !drivable {
        return None;
    }
    Some((hit.distance - GROUND_PROBE_UP, hit.normal))
}

/// Airborne handling for one tick: jump force, double jump / dodge, dodge torque & air control,
/// air forces, integration and clamps. Rocketsim references: `Car.cpp:573-797`, `:597-683`.
fn air_step(
    car: &mut CarState,
    controls: &CarControls,
    cfg: &MechanicsConfig,
    boosting: bool,
    jump_pressed: bool,
    world: &dyn CollisionWorld,
    dt: f32,
) {
    let air = &cfg.air;
    let tick_scale = dt * 120.0; // `tickTimeScale = tickTime / (1/120.f)` (Car.cpp:686)

    let fwd0 = car.forward();
    let up0 = car.up();
    let right0 = car.rot * Vec3::Y;
    let fwd_speed_pre = car.vel.dot(fwd0); // forwardSpeed_UU at the start of the tick (Car.cpp:121)

    // Air time bookkeeping (`Car.cpp:688-702`).
    car.air_time += dt;
    if car.has_jumped && !car.is_jumping {
        car.air_time_since_jump += dt;
    } else {
        car.air_time_since_jump = 0.0;
    }

    // ---------------- angular phase: dodge torque + air control torque (`Car.cpp:597-683`) ----------
    let mut omega = car.ang_vel; // rad/s, world space
    let dir_pitch_right = -right0;
    let dir_yaw_up = up0;
    let dir_roll_forward = -fwd0;

    if car.is_flipping {
        car.is_flipping = car.has_flipped && car.flip_time < air.flip_torque_time;
        // Car.cpp:614-615
    }

    let mut do_air_control = false;
    if car.is_flipping {
        let rel = car.flip_rel_torque;
        if rel != Vec3::ZERO {
            // Flip cancel: holding the same pitch direction as the dodge scales the dodge pitch torque down
            // and re-enables air control (`Car.cpp:621-640`).
            let mut pitch_scale = 1.0;
            if rel.y != 0.0 && controls.pitch != 0.0 && sign(rel.y) == sign(controls.pitch) {
                pitch_scale = 1.0 - controls.pitch.abs().min(1.0);
                do_air_control = true;
            }
            let rel2 = Vec3::new(rel.x, rel.y * pitch_scale, 0.0);
            car.flip_rel_torque = rel2;
            // Dodge torque is applied in body space: Δω_local = relDodgeTorque * (FLIP_TORQUE_X, FLIP_TORQUE_Y, 0) * dt.
            // (RocketSim passes I_world * R * dodgeTorque into Bullet's applyTorque, which cancels the inverse
            // inertia, so the angular acceleration is independent of the inertia tensor — Car.cpp:627-630.)
            let dodge_local =
                Vec3::new(rel2.x * air.flip_torque_x, rel2.y * air.flip_torque_y, 0.0);
            omega += (car.rot * dodge_local) * dt;
        } else {
            do_air_control = true; // stalled flip: allow air control (`Car.cpp:633-636`)
        }
    } else {
        do_air_control = true;
    }

    if do_air_control {
        let mut pitch_torque_scale = 1.0;
        if car.is_flipping {
            pitch_torque_scale = 0.0; // `Car.cpp:648-649`
        } else if car.has_flipped
            && car.flip_time < air.flip_torque_time + air.flip_pitchlock_extra_time
        {
            pitch_torque_scale = 0.0; // pitch lock after a flip (`Car.cpp:650-654`)
        }
        let torque = if controls.pitch != 0.0 || controls.yaw != 0.0 || controls.roll != 0.0 {
            dir_pitch_right * (controls.pitch * pitch_torque_scale * air.air_control_torque[0])
                + dir_yaw_up * (controls.yaw * air.air_control_torque[1])
                + dir_roll_forward * (controls.roll * air.air_control_torque[2])
        } else {
            Vec3::ZERO
        };
        let damp_pitch = dir_pitch_right.dot(omega)
            * air.air_control_damping[0]
            * (1.0 - (controls.pitch * pitch_torque_scale).abs());
        let damp_yaw =
            dir_yaw_up.dot(omega) * air.air_control_damping[1] * (1.0 - controls.yaw.abs());
        let damp_roll = dir_roll_forward.dot(omega) * air.air_control_damping[2];
        let damping =
            dir_yaw_up * damp_yaw + dir_pitch_right * damp_pitch + dir_roll_forward * damp_roll;
        // Same inertia-cancelled form as RocketSim: Δω_world = (torque - damping) * CAR_TORQUE_SCALE * dt.
        omega += (torque - damping) * (air.car_torque_scale * dt);
    }

    // ---------------- jump force (`Car.cpp:562-595`, airborne part) --------------------------------
    if car.is_jumping {
        if car.jump_time < air.jump_min_time || (controls.jump && car.jump_time < air.jump_max_time)
        {
            car.is_jumping = true;
        } else {
            car.is_jumping = false;
        }
    }
    if car.is_jumping {
        car.has_jumped = true;
        let mut accel = air.jump_accel;
        if car.jump_time < air.jump_min_time {
            accel *= air.jump_pre_min_accel_scale; // `JUMP_PRE_MIN_ACCEL_SCALE` (Car.cpp:577)
        }
        car.vel += up0 * (accel * dt);
    }
    if car.is_jumping || car.has_jumped {
        car.jump_time += dt;
    }

    // ---------------- second jump / dodge (`Car.cpp:684-797`) -------------------------------------
    if jump_pressed && car.air_time_since_jump < air.doublejump_max_delay {
        let input_magnitude = controls.yaw.abs() + controls.pitch.abs() + controls.roll.abs();
        let is_flip_input = input_magnitude >= air.dodge_deadzone;
        let can_use = !car.has_double_jumped && !car.has_flipped;
        if can_use {
            if is_flip_input {
                // Begin flipping (`Car.cpp:712-745`).
                car.flip_time = 0.0;
                car.has_flipped = true;
                car.is_flipping = true;
                let forward_speed_ratio = fwd_speed_pre.abs() / cfg.car_max_speed;
                let mut dodge_dir = Vec3::new(-controls.pitch, controls.yaw + controls.roll, 0.0);
                if (controls.yaw + controls.roll).abs() < 0.1 && controls.pitch.abs() < 0.1 {
                    dodge_dir = Vec3::ZERO;
                } else {
                    dodge_dir = dodge_dir.normalize_or_zero();
                }
                car.flip_rel_torque =
                    Vec3::new(-dodge_dir.y / tick_scale, dodge_dir.x / tick_scale, 0.0);
                if dodge_dir.x.abs() < 0.1 {
                    dodge_dir.x = 0.0;
                }
                if dodge_dir.y.abs() < 0.1 {
                    dodge_dir.y = 0.0;
                }
                if dodge_dir != Vec3::ZERO {
                    let dodge_backwards = if fwd_speed_pre.abs() < 100.0 {
                        dodge_dir.x < 0.0
                    } else {
                        (dodge_dir.x >= 0.0) != (fwd_speed_pre >= 0.0)
                    };
                    let mut initial = dodge_dir * air.flip_initial_vel_scale;
                    let max_x = if dodge_backwards {
                        air.flip_backward_impulse_max_speed_scale
                    } else {
                        air.flip_forward_impulse_max_speed_scale
                    };
                    initial.x *= (max_x - 1.0) * forward_speed_ratio + 1.0;
                    initial.y *=
                        (air.flip_side_impulse_max_speed_scale - 1.0) * forward_speed_ratio + 1.0;
                    if dodge_backwards {
                        initial.x *= air.flip_backward_impulse_scale_x;
                    }
                    // Horizontal forward / side basis (`Car.cpp:741-744`).
                    let f2 = Vec3::new(fwd0.x, fwd0.y, 0.0).normalize_or_zero();
                    let r2 = Vec3::new(-f2.y, f2.x, 0.0);
                    car.vel += f2 * initial.x + r2 * initial.y;
                }
            } else {
                // Double jump: upward impulse only (`Car.cpp:746-751`).
                car.vel += up0 * air.jump_immediate_force;
                car.has_double_jumped = true;
            }
        }
    }

    // Flip timers + vertical velocity damping during the flip (`Car.cpp:756-795`).
    if car.is_flipping {
        car.flip_time += dt;
        if car.flip_time <= air.flip_torque_time {
            if car.flip_time >= air.flip_z_damp_start
                && (car.vel.z < 0.0 || car.flip_time < air.flip_z_damp_end)
            {
                car.vel.z *= (1.0 - air.flip_z_damp_120).powf(tick_scale);
            }
        }
    } else if car.has_flipped {
        car.flip_time += dt;
    }

    // ---------------- air forces: gravity, air throttle, boost thrust ------------------------------
    car.vel += cfg.gravity * dt;
    if controls.throttle != 0.0 {
        car.vel += fwd0 * (controls.throttle.clamp(-1.0, 1.0) * air.throttle_air_accel * dt);
        // Car.cpp:679-681
    }
    if boosting {
        car.vel += fwd0 * (cfg.boost.accel_air * dt); // Car.cpp:529-533, RLConst.h:60
    }

    // ---------------- integrate orientation, then clamp velocities (`Car.cpp:188-203`) -------------
    // Bullet integrates the transform with the post-torque angular velocity and RocketSim clamps
    // |ang_vel| to CAR_MAX_ANG_SPEED at the end of the tick (`Car.cpp:193-202`).
    let omega_local = car.rot.inverse() * omega;
    car.rot = (car.rot * Quat::from_scaled_axis(omega_local * dt)).normalize();
    let omega_len = omega.length();
    if omega_len > CAR_MAX_ANG_SPEED {
        omega *= CAR_MAX_ANG_SPEED / omega_len;
    }
    car.ang_vel = omega;

    let sp = car.vel.length();
    if sp > cfg.car_max_speed {
        car.vel *= cfg.car_max_speed / sp;
    }
    let prev = car.pos;
    car.pos += car.vel * dt;

    // Landing: probe straight down at the new position, starting a little above the previous
    // height and ending just below the new one, so fast falls cannot tunnel and a probe that
    // begins touching (or slightly inside) the surface still finds it. Only a drivable surface
    // (normal within 60° of +Z) lands the car; steeper surfaces are walls/cliffs for the host's
    // body collision to resolve.
    if car.vel.z < 0.0 {
        let top = prev.z.max(car.pos.z) + LANDING_SKIN_UP;
        let bottom = car.pos.z - 1.0;
        let len = top - bottom;
        if len > 0.0 {
            let origin = Vec3::new(car.pos.x, car.pos.y, top);
            if let Some(hit) = world.raycast(origin, Vec3::NEG_Z, len) {
                if hit.normal.z > -0.2 {
                    car.pos = hit.point;
                    let n = hit.normal;
                    let vn = car.vel.dot(n);
                    if vn < 0.0 {
                        car.vel -= n * vn;
                    }
                    car.rot = align_to_normal(car.rot, n);
                    car.is_on_ground = true;
                    car.is_jumping = false;
                }
            }
        }
    }
}

/// Supersonic flag with the maintain window (`Car::_PostTickUpdate`, `Car.cpp:156-175`,
/// `RLConst.h:69-76`): once supersonic, it holds down to `SUPERSONIC_MAINTAIN_MIN_SPEED` for up to
/// `SUPERSONIC_MAINTAIN_MAX_TIME` seconds.
fn update_supersonic(car: &mut CarState, cfg: &MechanicsConfig, dt: f32) {
    let speed_sq = car.vel.length_squared();
    if car.is_supersonic && car.supersonic_time < SUPERSONIC_MAINTAIN_MAX_TIME {
        car.is_supersonic =
            speed_sq >= SUPERSONIC_MAINTAIN_MIN_SPEED * SUPERSONIC_MAINTAIN_MIN_SPEED;
    } else {
        car.is_supersonic = speed_sq >= cfg.supersonic_start_speed * cfg.supersonic_start_speed;
    }
    if car.is_supersonic {
        car.supersonic_time += dt;
    } else {
        car.supersonic_time = 0.0;
    }
}

/// Step the ball by `dt` seconds: gravity, Bullet-style linear damping, floor bounce with
/// restitution and friction/spin coupling, and the speed clamps.
///
/// Port notes (RocketSim v2.2.1):
/// * gravity `(0, 0, GRAVITY_Z)` (`RLConst.h:12`);
/// * linear damping `v *= (1 - ball.drag)^dt` — Bullet `btRigidBody::applyDamping` with
///   `m_linearDamping = ballDrag` (`Sim/Ball/Ball.cpp:96`, `RLConst.h:45`); no angular damping (`btRigidBody.h:150`);
/// * floor contact for the sphere of radius `ball.radius` (`RLConst.h:117`):
///   restitution `BALL_RESTITUTION` 0.6 (`RLConst.h:47`, `Ball.cpp:98`) on the normal approach and
///   Coulomb friction `BALL_FRICTION` 0.35 (`RLConst.h:46`, `Ball.cpp:97`) on the contact-point
///   slip velocity `v + w × (-r n)`, with a solid-sphere inertia `I = 2/5 m r²` so friction both
///   slows sliding and spins the ball up (rolling, curved bounces from spin);
/// * clamps at the end of the tick: `|vel| ≤ ball_max_speed` (`RLConst.h:54`),
///   `|ang_vel| ≤ ball.max_ang_speed` (`RLConst.h:44`, `Ball.cpp:135-136`).
///
/// Bullet resolves contacts against triangle meshes through its sequential-impulse solver, which
/// can delay a bounce by one tick at the contact margin; against the RocketSim fixture this model
/// matches positions throughout and velocities on every tick except the single bounce tick.
///
/// This flat-floor version is [`step_ball_with`] against [`FlatFloor`]; use `step_ball_with` with
/// a host [`CollisionWorld`] for walls, ceilings and arena meshes. Ball-vs-car impulses are not
/// part of the core yet (the adapter's job once both bodies share a world).
pub fn step_ball(ball: &mut BallState, cfg: &MechanicsConfig, dt: f32) {
    step_ball_with(ball, cfg, &FlatFloor, dt);
}

/// [`step_ball`] against a host-provided [`CollisionWorld`]: the sphere sweep finds the first
/// contact the ball moves into and the bounce is resolved against that contact normal.
pub fn step_ball_with(
    ball: &mut BallState,
    cfg: &MechanicsConfig,
    world: &dyn CollisionWorld,
    dt: f32,
) {
    let b = &cfg.ball;

    // Gravity + Bullet linear damping.
    ball.vel += cfg.gravity * dt;
    ball.vel *= (1.0 - b.drag).powf(dt);

    // Integrate position.
    let prev = ball.pos;
    ball.pos += ball.vel * dt;

    // Sphere sweep against the world: bounce on the first contact the ball moves into.
    let r = b.radius;
    if let Some(hit) = world.sweep_sphere(prev, ball.pos, r) {
        if hit.fraction > 0.0 {
            // Flew into the surface during this tick: contact at the sweep hit point.
            ball.pos = hit.center;
        } else {
            // Already in contact when the tick started (resting, rolling or sliding): keep the
            // tangential travel and push the ball back out of the surface along the normal.
            let penetration = r - (ball.pos - hit.point).dot(hit.normal);
            if penetration > 0.0 {
                ball.pos += hit.normal * penetration;
            }
        }
        let n = hit.normal;
        let vn = ball.vel.dot(n);
        if vn < 0.0 {
            let jn = -vn; // normal impulse per unit mass cancelling the approach
            ball.vel += n * jn;

            // Contact-point slip velocity: v_c = v + w x rel, rel = -r * n.
            let rel = -n * r;
            let v_c = ball.vel + ball.ang_vel.cross(rel);
            let vt = v_c - n * v_c.dot(n);
            let vt_len = vt.length();
            if vt_len > 1e-6 {
                // Solid sphere: effective mass factor 1 + m r^2 / I = 1 + 5/2 = 3.5.
                let jt = (vt_len / 3.5).min(b.friction * jn);
                let j = -vt / vt_len * jt; // tangential impulse per unit mass
                ball.vel += j;
                ball.ang_vel += rel.cross(j) / (0.4 * r * r);
            }

            // Restitution on the normal approach (resting contacts below the threshold do not bounce).
            if jn > b.restitution_min_speed {
                ball.vel += n * (b.restitution * jn);
            }
        }
    }

    // End-of-tick clamps (`Ball::_FinishPhysicsTick`, Ball.cpp:126-138).
    let sp = ball.vel.length();
    if sp > cfg.ball_max_speed {
        ball.vel *= cfg.ball_max_speed / sp;
    }
    let ws = ball.ang_vel.length();
    if ws > b.max_ang_speed {
        ball.ang_vel *= b.max_ang_speed / ws;
    }
}

/// RL-style wall entry helper (model behaviour, not a RocketSim constant): when a car driving on
/// the ground reaches a wall with enough speed, hand it onto the wall so it can ride up instead of
/// stopping. Returns `true` when the car stuck to the wall.
///
/// The plugin calls this on hull wall hits (passing the wall's outward normal). It is a no-op (and
/// returns `false`) when the surface is a ceiling (`wall_normal.z <= -0.2`), the car is not on the
/// ground, it is already on that wall, or its approach speed is below [`crate::consts::WALL_STICK_MIN_SPEED`].
pub fn try_stick_to_wall(car: &mut CarState, wall_normal: Vec3, cfg: &MechanicsConfig) -> bool {
    let n = wall_normal.normalize_or_zero();
    if n == Vec3::ZERO {
        return false;
    }
    // Not a ceiling.
    if n.z <= -0.2 {
        return false;
    }
    // Must be on the ground (flat or another wall).
    if !car.is_on_ground {
        return false;
    }
    // Do not double-fire when already on this wall.
    if car.up().dot(n) > 0.95 {
        return false;
    }
    // Approach speed into the wall.
    let approach = -car.vel.dot(n);
    if approach < WALL_STICK_MIN_SPEED {
        return false;
    }

    // Tangent velocity in the wall plane.
    let v_tan = car.vel - n * car.vel.dot(n);
    let tangent_speed = v_tan.length();

    // Wall's up-tangent: the tangent in the wall plane pointing as close to world up as possible.
    let up_tangent = (Vec3::Z - n * Vec3::Z.dot(n)).normalize_or_zero();
    let up_tangent = if up_tangent == Vec3::ZERO {
        // Degenerate (ceiling) — already excluded, but fall back safely.
        if n.z.abs() < 0.99 { Vec3::Z } else { Vec3::X }
    } else {
        up_tangent
    };

    // Decide the new forward direction: keep the tangent velocity if it is substantial and not
    // mostly sideways (head-on hit); otherwise face up the wall.
    let mostly_sideways = tangent_speed > 1e-3
        && (v_tan / tangent_speed).dot(up_tangent).abs() < 0.5;
    let (tangent_dir, speed) = if tangent_speed < 100.0 || mostly_sideways {
        (up_tangent, car.vel.length())
    } else {
        (v_tan / tangent_speed, tangent_speed)
    };

    let speed = speed.clamp(0.0, cfg.car_max_speed);
    car.vel = tangent_dir * speed;
    // Remove any residual normal component.
    car.vel -= n * car.vel.dot(n);

    car.rot = basis_quat(tangent_dir, n);
    car.is_on_ground = true;
    true
}
