//! Convenience facade tying config, world, car, ball and arena data together (Task 5).

use crate::collision::CollisionWorld;
use crate::config::MechanicsConfig;
use crate::sim::{step_ball_with, step_car_with};
use crate::state::{ArenaState, BallState, CarControls, CarState};

/// One fixed-timestep simulation world: configuration + host colliders + state.
///
/// ```
/// use rl_mechanics::{CarControls, FlatFloor, MechanicsConfig, Simulation};
///
/// let mut sim = Simulation::new(MechanicsConfig::default(), FlatFloor);
/// sim.car.boost.amount = 100.0;
/// sim.step_n(&CarControls::boost_only(), 240); // 2 s at 120 Hz
/// assert!((sim.car.forward_speed() - 2300.0).abs() < 1.0);
/// ```
#[derive(Debug, Clone)]
pub struct Simulation<W: CollisionWorld> {
    /// Mechanics + units configuration.
    pub cfg: MechanicsConfig,
    /// Host-provided collision queries.
    pub world: W,
    /// Player car.
    pub car: CarState,
    /// The ball.
    pub ball: BallState,
    /// Minimal arena data (boost pads).
    pub arena: ArenaState,
    /// Ticks simulated so far.
    pub tick: u64,
}

impl<W: CollisionWorld> Simulation<W> {
    /// New simulation: default (stock) car/ball/arena state, car grounded on the origin.
    pub fn new(cfg: MechanicsConfig, world: W) -> Self {
        Self {
            cfg,
            world,
            car: CarState::default(),
            ball: BallState::default(),
            arena: ArenaState::default(),
            tick: 0,
        }
    }

    /// Fixed timestep, `1 / tick_rate` seconds.
    #[inline]
    pub fn dt(&self) -> f32 {
        self.cfg.tick_dt()
    }

    /// Advance the car and the ball by one fixed tick.
    pub fn step(&mut self, controls: &CarControls) {
        let dt = self.cfg.tick_dt();
        step_car_with(&mut self.car, controls, &self.cfg, &self.world, dt);
        step_ball_with(&mut self.ball, &self.cfg, &self.world, dt);
        self.tick += 1;
    }

    /// Advance `ticks` ticks with the same controls.
    pub fn step_n(&mut self, controls: &CarControls, ticks: u32) {
        for _ in 0..ticks {
            self.step(controls);
        }
    }
}
