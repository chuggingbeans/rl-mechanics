//! Plain-data state structs. No engine types, no RNG, no I/O.
//!
//! Conventions:
//! * Positions/velocities are in Rocket League units (`uu`, 1 uu = 1 cm in the stock game) and
//!   seconds; engine-facing scale/frame conversion lives in [`crate::units::Units`] (Task 5).
//! * Body/world frame: **+X forward, +Y toward the car's right-hand side (RocketSim's frame:
//!   positive steer / yaw turn toward +Y), +Z up**. `CarState::forward()` is `rot * +X`.
//! * Rest heights against the built-in flat floor at `z = 0`: a grounded car origin sits at
//!   `z = 0` (wheel contact), a resting ball centre sits at `z = ball.radius` (91.25).

use glam::{Quat, Vec3};

use crate::consts::{BOOST_MAX, BOOST_SPAWN_AMOUNT};

/// Driver inputs for one car, sampled per tick (`RocketSim/src/Sim/CarControls.h`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct CarControls {
    /// Forward/backward throttle, -1.0..=1.0.
    pub throttle: f32,
    /// Steering, -1.0 (left) ..= 1.0 (right).
    pub steer: f32,
    /// Pitch (air control), -1.0..=1.0.
    pub pitch: f32,
    /// Yaw (air control), -1.0..=1.0.
    pub yaw: f32,
    /// Roll (air control), -1.0..=1.0.
    pub roll: f32,
    /// Jump / double-jump / dodge button.
    pub jump: bool,
    /// Boost button.
    pub boost: bool,
    /// Handbrake / powerslide.
    pub handbrake: bool,
}

impl CarControls {
    /// Only the boost button held, everything else neutral.
    pub fn boost_only() -> Self {
        Self { boost: true, ..Self::default() }
    }
}

/// Boost tank + timers, mirroring RocketSim's per-car boost fields
/// (`CarState` in `RocketSim/src/Sim/Car/Car.h`; updated by `Car::_UpdateBoost`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoostState {
    /// Current boost amount, 0.0..=100.0.
    pub amount: f32,
    /// Whether the car is actively boosting this tick.
    pub is_boosting: bool,
    /// How long the current boost press has been active (s); enforces `BOOST_MIN_TIME`.
    pub boosting_time: f32,
    /// Time since the car last boosted (s); drives the recharge delay.
    pub time_since_boosted: f32,
}

impl BoostState {
    /// A full tank.
    pub fn full() -> Self {
        Self { amount: BOOST_MAX, ..Self::default() }
    }

    /// A tank with `amount` boost (clamped to 0..=100).
    pub fn with_amount(amount: f32) -> Self {
        Self { amount: amount.clamp(0.0, BOOST_MAX), ..Self::default() }
    }
}

impl Default for BoostState {
    /// Stock spawn state: `BOOST_SPAWN_AMOUNT` (33.33), not boosting. RocketSim `MutatorConfig.h:52`.
    fn default() -> Self {
        Self {
            amount: BOOST_SPAWN_AMOUNT,
            is_boosting: false,
            boosting_time: 0.0,
            time_since_boosted: 0.0,
        }
    }
}

/// One skater's physics state.
#[derive(Debug, Clone, PartialEq)]
pub struct CarState {
    /// World position of the car body origin, uu.
    pub pos: Vec3,
    /// World orientation. Identity = upright, facing world +X.
    pub rot: Quat,
    /// Linear velocity, uu/s.
    pub vel: Vec3,
    /// World-space angular velocity, rad/s.
    pub ang_vel: Vec3,
    /// Whether at least one wheel touches the ground (physics step, not collision mesh).
    pub is_on_ground: bool,
    /// Supersonic flag (set from forward speed, `RLConst.h:69`).
    pub is_supersonic: bool,
    /// Boost tank and timers.
    pub boost: BoostState,
    /// Jump/dodge state (Task 3).
    pub has_jumped: bool,
    /// Whether the jump button is currently extending a jump.
    pub is_jumping: bool,
    /// Time spent in the current jump (s).
    pub jump_time: f32,
    /// Whether a double jump was used since leaving the ground.
    pub has_double_jumped: bool,
    /// Whether a dodge (flip) was used since leaving the ground.
    pub has_flipped: bool,
    /// Whether a dodge (flip) is in progress.
    pub is_flipping: bool,
    /// Time since the current dodge started (s).
    pub flip_time: f32,
    /// Remaining relative dodge torque in body space (`Car.cpp:729, 624-630`); decays when flip-cancelling.
    pub flip_rel_torque: Vec3,
    /// Time spent airborne (s).
    pub air_time: f32,
    /// Time since the jump finished while airborne (s), for the double-jump window.
    pub air_time_since_jump: f32,
    /// Whether the jump button was held on the previous tick (for press-edge detection).
    pub last_jump_pressed: bool,
    /// Powerslide / handbrake value, 0..=1 (`Car.cpp:361-367`).
    pub handbrake_val: f32,
    /// How long the car has been supersonic (s), for the supersonic maintain window (`Car.cpp:158-172`).
    pub supersonic_time: f32,
}

impl Default for CarState {
    fn default() -> Self {
        Self {
            pos: Vec3::ZERO,
            rot: Quat::IDENTITY,
            vel: Vec3::ZERO,
            ang_vel: Vec3::ZERO,
            is_on_ground: true,
            is_supersonic: false,
            boost: BoostState::default(),
            has_jumped: false,
            is_jumping: false,
            jump_time: 0.0,
            has_double_jumped: false,
            has_flipped: false,
            is_flipping: false,
            flip_time: 0.0,
            flip_rel_torque: Vec3::ZERO,
            air_time: 0.0,
            air_time_since_jump: 0.0,
            last_jump_pressed: false,
            handbrake_val: 0.0,
            supersonic_time: 0.0,
        }
    }
}

impl CarState {
    /// Body forward axis in world space (local +X).
    #[inline]
    pub fn forward(&self) -> Vec3 {
        self.rot * Vec3::X
    }

    /// Body up axis in world space (local +Z).
    #[inline]
    pub fn up(&self) -> Vec3 {
        self.rot * Vec3::Z
    }

    /// Signed speed along the car's forward axis, uu/s.
    #[inline]
    pub fn forward_speed(&self) -> f32 {
        self.vel.dot(self.forward())
    }
}

/// Ball state. Full RL ball physics (drag, bounces, spin) is ported in Task 4.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct BallState {
    /// World position of the ball centre, uu.
    pub pos: Vec3,
    /// Linear velocity, uu/s.
    pub vel: Vec3,
    /// Angular velocity, rad/s.
    pub ang_vel: Vec3,
}

/// Boost pad kind (values only; pickup logic is out of scope for Task 1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoostPadKind {
    /// 100 boost, `BOOST_AMOUNT_BIG` (`RLConst.h:266`).
    Big,
    /// 12 boost, `BOOST_AMOUNT_SMALL` (`RLConst.h:267`).
    Small,
}

/// A boost pad as pure data: position + active flag (no mesh, no pickup logic yet).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoostPad {
    /// Pad centre, uu.
    pub pos: Vec3,
    /// Big or small pad.
    pub kind: BoostPadKind,
    /// Whether the pad is currently available.
    pub active: bool,
}

/// Minimal arena state: boost pads only (arena collision meshes are explicitly out of scope).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ArenaState {
    /// Boost pad positions and active flags.
    pub boost_pads: Vec<BoostPad>,
}

impl ArenaState {
    /// Add a pad to the arena (data only).
    pub fn add_pad(&mut self, pos: Vec3, kind: BoostPadKind) -> &mut Self {
        self.boost_pads.push(BoostPad { pos, kind, active: true });
        self
    }
}
