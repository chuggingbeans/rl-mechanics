//! Tunable mechanics configuration. Defaults are the stock Rocket League values ported from RocketSim.

use glam::Vec3;

use crate::consts::*;
use crate::units::Units;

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

/// Jump, dodge and aerial control knobs (Task 3). Defaults are the stock Rocket League values
/// cited in `consts.rs` (`RLConst.h:92-115, 124, 149-151`).
#[derive(Debug, Clone, PartialEq)]
pub struct AirConfig {
    /// No-boost air throttle acceleration, uu/s² (`RLConst.h:92`).
    pub throttle_air_accel: f32,
    /// Sustained jump acceleration, uu/s² (`RLConst.h:94`).
    pub jump_accel: f32,
    /// Instant jump / double-jump velocity, uu/s (`RLConst.h:95`).
    pub jump_immediate_force: f32,
    /// Minimum jump duration, s (`RLConst.h:96`).
    pub jump_min_time: f32,
    /// Landing jump-reset padding, s (`RLConst.h:97`).
    pub jump_reset_time_pad: f32,
    /// Maximum jump hold, s (`RLConst.h:98`).
    pub jump_max_time: f32,
    /// Jump force scale before `jump_min_time` (`Car.cpp:577`).
    pub jump_pre_min_accel_scale: f32,
    /// Second-jump window, s (`RLConst.h:99`).
    pub doublejump_max_delay: f32,
    /// Directional input threshold for dodge vs double jump (`CarConfig.h:37`).
    pub dodge_deadzone: f32,
    /// Flip torque duration, s (`RLConst.h:105`).
    pub flip_torque_time: f32,
    /// Pitch-lock after a flip, s (`RLConst.h:108`).
    pub flip_pitchlock_extra_time: f32,
    /// Dodge initial speed, uu/s (`RLConst.h:109`).
    pub flip_initial_vel_scale: f32,
    /// Side (roll) dodge angular acceleration, rad/s² (`RLConst.h:110`).
    pub flip_torque_x: f32,
    /// Forward/back (pitch) dodge angular acceleration, rad/s² (`RLConst.h:111`).
    pub flip_torque_y: f32,
    /// Dodge speed scaling (`RLConst.h:112-115`).
    pub flip_forward_impulse_max_speed_scale: f32,
    /// `RLConst.h:113`.
    pub flip_side_impulse_max_speed_scale: f32,
    /// `RLConst.h:114`.
    pub flip_backward_impulse_max_speed_scale: f32,
    /// `RLConst.h:115`.
    pub flip_backward_impulse_scale_x: f32,
    /// Flip vertical damping factor per 120 Hz tick (`RLConst.h:102-104`).
    pub flip_z_damp_120: f32,
    /// `RLConst.h:103`.
    pub flip_z_damp_start: f32,
    /// `RLConst.h:104`.
    pub flip_z_damp_end: f32,
    /// Air-control scale (`RLConst.h:124`).
    pub car_torque_scale: f32,
    /// Air-control torque [pitch, yaw, roll] (`RLConst.h:150`).
    pub air_control_torque: [f32; 3],
    /// Air-control damping [pitch, yaw, roll] (`RLConst.h:151`).
    pub air_control_damping: [f32; 3],
}

impl Default for AirConfig {
    fn default() -> Self {
        Self {
            throttle_air_accel: THROTTLE_AIR_ACCEL,
            jump_accel: JUMP_ACCEL,
            jump_immediate_force: JUMP_IMMEDIATE_FORCE,
            jump_min_time: JUMP_MIN_TIME,
            jump_reset_time_pad: JUMP_RESET_TIME_PAD,
            jump_max_time: JUMP_MAX_TIME,
            jump_pre_min_accel_scale: JUMP_PRE_MIN_ACCEL_SCALE,
            doublejump_max_delay: DOUBLEJUMP_MAX_DELAY,
            dodge_deadzone: DODGE_DEADZONE,
            flip_torque_time: FLIP_TORQUE_TIME,
            flip_pitchlock_extra_time: FLIP_PITCHLOCK_EXTRA_TIME,
            flip_initial_vel_scale: FLIP_INITIAL_VEL_SCALE,
            flip_torque_x: FLIP_TORQUE_X,
            flip_torque_y: FLIP_TORQUE_Y,
            flip_forward_impulse_max_speed_scale: FLIP_FORWARD_IMPULSE_MAX_SPEED_SCALE,
            flip_side_impulse_max_speed_scale: FLIP_SIDE_IMPULSE_MAX_SPEED_SCALE,
            flip_backward_impulse_max_speed_scale: FLIP_BACKWARD_IMPULSE_MAX_SPEED_SCALE,
            flip_backward_impulse_scale_x: FLIP_BACKWARD_IMPULSE_SCALE_X,
            flip_z_damp_120: FLIP_Z_DAMP_120,
            flip_z_damp_start: FLIP_Z_DAMP_START,
            flip_z_damp_end: FLIP_Z_DAMP_END,
            car_torque_scale: CAR_TORQUE_SCALE,
            air_control_torque: CAR_AIR_CONTROL_TORQUE,
            air_control_damping: CAR_AIR_CONTROL_DAMPING,
        }
    }
}

/// Ball physics knobs (Task 4). Defaults are the stock soccar values cited in `consts.rs`.
#[derive(Debug, Clone, PartialEq)]
pub struct BallConfig {
    /// Collision radius, uu (`BALL_COLLISION_RADIUS_SOCCAR` = 91.25, `RLConst.h:117`).
    pub radius: f32,
    /// Bullet linear damping (`BALL_DRAG` = 0.03, `RLConst.h:45`, `Ball.cpp:96`).
    pub drag: f32,
    /// Floor/wall friction coefficient (`BALL_FRICTION` = 0.35, `RLConst.h:46`).
    pub friction: f32,
    /// Bounce restitution (`BALL_RESTITUTION` = 0.6, `RLConst.h:47`).
    pub restitution: f32,
    /// Maximum angular speed, rad/s (`BALL_MAX_ANG_SPEED` = 6, `RLConst.h:44`).
    pub max_ang_speed: f32,
    /// Approach speed (uu/s) below which floor contacts no longer bounce (resting contact).
    /// Calibration: prevents micro-bounces on resting contacts, like Bullet's contact solver.
    pub restitution_min_speed: f32,
}

impl Default for BallConfig {
    fn default() -> Self {
        Self {
            radius: BALL_COLLISION_RADIUS_SOCCAR,
            drag: BALL_DRAG,
            friction: BALL_FRICTION,
            restitution: BALL_RESTITUTION,
            max_ang_speed: BALL_MAX_ANG_SPEED,
            restitution_min_speed: 20.0,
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
    /// Jump / dodge / aerial control knobs.
    pub air: AirConfig,
    /// Ball physics knobs.
    pub ball: BallConfig,
    /// Real-world scale & frame conversion for engines (presentation only: never changes the
    /// simulation math).
    pub units: Units,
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
            air: AirConfig::default(),
            ball: BallConfig::default(),
            units: Units::STOCK,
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
