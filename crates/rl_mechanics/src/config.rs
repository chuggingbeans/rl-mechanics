//! Tunable mechanics configuration. Defaults are the stock Rocket League values ported from RocketSim.

use glam::Vec3;

use crate::consts::*;

/// Boost tuning knobs. Defaults mirror RocketSim's `MutatorConfig`
/// (`RocketSim/src/Sim/MutatorConfig/MutatorConfig.h:42-52`).
#[derive(Debug, Clone, PartialEq)]
pub struct BoostConfig {
    /// Tank size (`BOOST_MAX`, `RLConst.h:56`).
    pub max: f32,
    /// Drain per second while boosting (`RLConst.h:57`).
    pub used_per_second: f32,
    /// Minimum boost duration per press (`RLConst.h:58`).
    pub min_time: f32,
    /// Ground boost acceleration, uu/s² (`RLConst.h:59`).
    pub accel_ground: f32,
    /// Air boost acceleration, uu/s² (`RLConst.h:60`).
    pub accel_air: f32,
    /// Boost amount on spawn (`RLConst.h:61`).
    pub spawn_amount: f32,
    /// Boost recharge mutator (`MutatorConfig.h:65`, default off).
    pub recharge_enabled: bool,
    /// Recharge rate per second (`RLConst.h:63`).
    pub recharge_per_second: f32,
    /// Recharge delay after boosting stops (`RLConst.h:64`).
    pub recharge_delay: f32,
}

impl Default for BoostConfig {
    fn default() -> Self {
        Self {
            max: BOOST_MAX,
            used_per_second: BOOST_USED_PER_SECOND,
            min_time: BOOST_MIN_TIME,
            accel_ground: BOOST_ACCEL_GROUND,
            accel_air: BOOST_ACCEL_AIR,
            spawn_amount: BOOST_SPAWN_AMOUNT,
            recharge_enabled: false,
            recharge_per_second: RECHARGE_BOOST_PER_SECOND,
            recharge_delay: RECHARGE_BOOST_DELAY,
        }
    }
}

/// Ground driving / steering knobs (Task 2).
///
/// The RocketSim original runs a Bullet raycast vehicle (`btVehicleRL`) with 4 wheel contact
/// patches; this engine-agnostic core uses a single-track (bicycle) model with the same Rocket
/// League curves and the effective accelerations derived from RocketSim's wheel impulse code.
/// Values marked *calibrated* are not upstream RL constants — they were fitted to the RocketSim
/// reference fixture in `tests/fixtures/task2_octane.csv`.
#[derive(Debug, Clone, PartialEq)]
pub struct HandlingConfig {
    /// Full-throttle acceleration, uu/s² (`THROTTLE_ACCEL` = 1600, derived from `RLConst.h:84`).
    pub throttle_accel: f32,
    /// Full-brake deceleration, uu/s² (`BRAKE_ACCEL` = 3500, derived from `RLConst.h:85`).
    pub brake_accel: f32,
    /// Wheelbase, uu (Octane: 85, `CarConfig.cpp:63,74`).
    pub wheelbase: f32,
    /// Yaw-rate gain at standstill (calibrated: 1.30).
    pub steer_gain_low_speed: f32,
    /// Speed (uu/s) at which the low-speed steer gain fades to 1.0 (calibrated: 1000).
    pub steer_gain_full_speed: f32,
    /// Lateral velocity damping rate on full grip, 1/s (calibrated: 25).
    pub grip_rate: f32,
    /// Lateral grip multiplier while powersliding (`HANDBRAKE_LAT_FRICTION_FACTOR` = 0.1, `RLConst.h:483-487`).
    pub handbrake_grip_factor: f32,
    /// Scrubbing deceleration coefficient while turning (calibrated: 0.05; decel = k·|v|·|ω|).
    pub turn_scrub: f32,
}

impl Default for HandlingConfig {
    fn default() -> Self {
        Self {
            throttle_accel: THROTTLE_ACCEL,
            brake_accel: BRAKE_ACCEL,
            wheelbase: OCTANE_WHEELBASE,
            steer_gain_low_speed: 1.30,
            steer_gain_full_speed: 1000.0,
            grip_rate: 25.0,
            handbrake_grip_factor: HANDBRAKE_LAT_FRICTION_FACTOR,
            turn_scrub: 0.05,
        }
    }
}

/// All mechanics knobs in one place. Start from `MechanicsConfig::default()` (stock Rocket League
/// values) and override what you need; no code changes are required to retune the feel.
#[derive(Debug, Clone, PartialEq)]
pub struct MechanicsConfig {
    /// Fixed simulation rate in Hz (`DEFAULT_TICK_RATE` = 120).
    pub tick_rate: f32,
    /// Gravity vector, uu/s² (`(0, 0, GRAVITY_Z)` by default, `RLConst.h:12`).
    pub gravity: Vec3,
    /// Forward speed cap, uu/s (`RLConst.h:53`).
    pub car_max_speed: f32,
    /// Ball speed cap, uu/s (`RLConst.h:54`).
    pub ball_max_speed: f32,
    /// Speed at which the car is flagged supersonic, uu/s (`RLConst.h:69`).
    pub supersonic_start_speed: f32,
    /// Boost knobs.
    pub boost: BoostConfig,
    /// Ground driving / steering knobs.
    pub handling: HandlingConfig,
}

impl Default for MechanicsConfig {
    fn default() -> Self {
        Self {
            tick_rate: DEFAULT_TICK_RATE,
            gravity: Vec3::new(0.0, 0.0, GRAVITY_Z),
            car_max_speed: CAR_MAX_SPEED,
            ball_max_speed: BALL_MAX_SPEED,
            supersonic_start_speed: SUPERSONIC_START_SPEED,
            boost: BoostConfig::default(),
            handling: HandlingConfig::default(),
        }
    }
}

impl MechanicsConfig {
    /// Seconds per fixed tick (`1 / tick_rate`). RocketSim: `Arena.cpp:424`.
    pub fn tick_dt(&self) -> f32 {
        1.0 / self.tick_rate
    }

    /// Number of whole ticks covering `seconds` at this tick rate.
    pub fn ticks(&self, seconds: f32) -> u32 {
        (seconds * self.tick_rate).round().max(0.0) as u32
    }
}
