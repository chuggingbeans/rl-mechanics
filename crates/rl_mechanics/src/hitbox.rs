//! Car hitboxes and car–ball contact (Task 6).
//!
//! Rocket League cars all collide as one of six boxes, but the box sits at a different offset
//! inside each car. The sizes below are the real in-game box extents (`length × width × height`,
//! Rocket League units) with the centre offset in car-local space (**+X forward, +Y lateral,
//! +Z up**, origin at the wheel contact point):
//!
//! | Car | Length | Width | Height | Forward | Elevation | Front wheel | Back wheel |
//! |---|---|---|---|---|---|---|---|
//! | Octane | 118.007 | 84.1994 | 36.1591 | 13.8757 | 20.755 | 12.5 | 15.0 |
//! | Dominus | 127.927 | 83.2799 | 31.3 | 9.0 | 15.75 | 12.0 | 13.5 |
//!
//! Sources:
//! * RocketSim `Sim/Car/CarConfig/CarConfig.cpp:20-40` — `HITBOX_SIZES` / `HITBOX_OFFSETS`; the
//!   entries there include Bullet's 2.5 uu box margin (`Car.cpp:210` `btBoxShape`), so the real
//!   box is RocketSim's value minus [`CAR_HITBOX_BULLET_MARGIN`] on every axis; offsets are
//!   unchanged. Wheel radii `:42-50`.
//! * Public Rocket League hitbox data: <https://rl.source.gs/hitboxes/> (Octane
//!   `118.01 × 84.2 × 36.16`, forward `13.88`, above `20.75`; Dominus `127.93 × 83.28 × 31.3`,
//!   forward `9`, above `15.75`).
//!
//! The box is used for:
//! * [`CarHitbox::corners`] — hull sample points for car-vs-world sweeps (adapter side);
//! * [`CarHitbox::sphere_contact`] + [`collide_car_ball`] — the ball–car contact, including
//!   RocketSim's "extra hit impulse" (`Sim/Ball/Ball.cpp:237-291`, `RLConst.h:135-139, 496-503`)
//!   that gives Rocket League hits their characteristic punch.
//!
//! Engine adapters size and place their visual car models to this box (length = hitbox length,
//! centre aligned to the hitbox centre, wheels on the ground) and can use [`CarHitbox::corners`]
//! for car-vs-world collision.

use glam::{Quat, Vec3};

use crate::config::MechanicsConfig;
use crate::consts::*;
use crate::sim::curve;
use crate::state::{BallState, CarState};

/// One car's collision box and wheel sizes, Rocket League units (`uu`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarHitbox {
    /// Display name ("Octane", "Dominus").
    pub name: &'static str,
    /// Box length along the car's forward axis (local X), uu.
    pub length: f32,
    /// Box width across the car (local Y), uu.
    pub width: f32,
    /// Box height (local Z), uu.
    pub height: f32,
    /// Forward offset of the box centre from the car origin, uu (`HITBOX_OFFSETS.x`).
    pub forward_offset: f32,
    /// Height of the box centre above the car origin (ground contact), uu (`HITBOX_OFFSETS.z`).
    pub elevation: f32,
    /// Front wheel radius, uu (`FRONT_WHEEL_RADS`).
    pub front_wheel_radius: f32,
    /// Back wheel radius, uu (`BACK_WHEEL_RADS`).
    pub back_wheel_radius: f32,
}

impl CarHitbox {
    /// **Octane** hitbox — `HITBOX_SIZES[0] - 2.5` = `120.507 - 2.5`, `86.6994 - 2.5`, `38.6591 - 2.5`;
    /// `HITBOX_OFFSETS[0]` = `(13.8757, 0, 20.755)`; wheels `12.5 / 15.0`
    /// (`CarConfig.cpp:21, 32, 43, 48`; rl.source.gs rounds to `118.01 × 84.2 × 36.16`, `13.88`, `20.75`).
    pub const OCTANE: Self = Self {
        name: "Octane",
        length: 118.007,
        width: 84.1994,
        height: 36.1591,
        forward_offset: 13.8757,
        elevation: 20.755,
        front_wheel_radius: 12.5,
        back_wheel_radius: 15.0,
    };

    /// **Dominus** hitbox — `HITBOX_SIZES[1] - 2.5` = `130.427 - 2.5`, `85.7799 - 2.5`, `33.8 - 2.5`;
    /// `HITBOX_OFFSETS[1]` = `(9.0, 0, 15.75)`; wheels `12.0 / 13.5`
    /// (`CarConfig.cpp:22, 33, 43, 48`; rl.source.gs rounds to `127.93 × 83.28 × 31.3`, `9`, `15.75`).
    pub const DOMINUS: Self = Self {
        name: "Dominus",
        length: 127.927,
        width: 83.2799,
        height: 31.3,
        forward_offset: 9.0,
        elevation: 15.75,
        front_wheel_radius: 12.0,
        back_wheel_radius: 13.5,
    };

    /// Octane preset.
    #[inline]
    pub const fn octane() -> Self {
        Self::OCTANE
    }

    /// Dominus preset.
    #[inline]
    pub const fn dominus() -> Self {
        Self::DOMINUS
    }

    /// Half extents (local X/Y/Z), uu.
    #[inline]
    pub fn half_extents(&self) -> Vec3 {
        Vec3::new(self.length * 0.5, self.width * 0.5, self.height * 0.5)
    }

    /// Box centre in car-local space, uu.
    #[inline]
    pub fn local_center(&self) -> Vec3 {
        Vec3::new(self.forward_offset, 0.0, self.elevation)
    }

    /// Box centre in world space, uu.
    #[inline]
    pub fn center(&self, car_pos: Vec3, rot: Quat) -> Vec3 {
        car_pos + rot * self.local_center()
    }

    /// The 8 box corners in world space, uu.
    ///
    /// Corner order: `(-x,-y,-z), (-x,-y,+z), (-x,+y,-z), (-x,+y,+z), (+x,-y,-z), (+x,-y,+z),
    /// (+x,+y,-z), (+x,+y,+z)`.
    pub fn corners(&self, car_pos: Vec3, rot: Quat) -> [Vec3; 8] {
        let he = self.half_extents();
        let c = self.local_center();
        let mut out = [Vec3::ZERO; 8];
        let mut i = 0;
        for sx in [-1.0f32, 1.0] {
            for sy in [-1.0f32, 1.0] {
                for sz in [-1.0f32, 1.0] {
                    out[i] = car_pos + rot * (c + Vec3::new(sx * he.x, sy * he.y, sz * he.z));
                    i += 1;
                }
            }
        }
        out
    }

    /// The 8 box corners in car-local space (relative to the car origin), uu.
    pub fn local_corners(&self) -> [Vec3; 8] {
        self.corners(Vec3::ZERO, Quat::IDENTITY)
    }

    /// Closest point of the box to `point` (both world space), uu.
    pub fn closest_point(&self, car_pos: Vec3, rot: Quat, point: Vec3) -> Vec3 {
        let local = rot.inverse() * (point - car_pos);
        let c = self.local_center();
        let he = self.half_extents();
        let clamped = Vec3::new(
            local.x.clamp(c.x - he.x, c.x + he.x),
            local.y.clamp(c.y - he.y, c.y + he.y),
            local.z.clamp(c.z - he.z, c.z + he.z),
        );
        car_pos + rot * clamped
    }

    /// Signed distance from `point` (world) to the box surface (negative = inside), uu.
    pub fn signed_distance(&self, car_pos: Vec3, rot: Quat, point: Vec3) -> f32 {
        let local = rot.inverse() * (point - car_pos) - self.local_center();
        let he = self.half_extents();
        let q = Vec3::new(
            local.x.abs() - he.x,
            local.y.abs() - he.y,
            local.z.abs() - he.z,
        );
        let outside = Vec3::new(q.x.max(0.0), q.y.max(0.0), q.z.max(0.0)).length();
        let inside = q.x.max(q.y).max(q.z).min(0.0);
        outside + inside
    }

    /// Contact between a sphere (centre `center` world, `radius`) and the box.
    ///
    /// Returns the outward normal (box surface → sphere), the penetration depth along that
    /// normal (push the sphere by `normal * depth` to resolve) and the contact point on the box.
    pub fn sphere_contact(
        &self,
        car_pos: Vec3,
        rot: Quat,
        center: Vec3,
        radius: f32,
    ) -> Option<BoxContact> {
        if radius <= 0.0 {
            return None;
        }
        let local = rot.inverse() * (center - car_pos);
        let c = self.local_center();
        let he = self.half_extents();
        let rel = local - c;
        let closest_rel = Vec3::new(
            rel.x.clamp(-he.x, he.x),
            rel.y.clamp(-he.y, he.y),
            rel.z.clamp(-he.z, he.z),
        );
        let diff = rel - closest_rel;
        let dist_sq = diff.length_squared();
        // Everything is computed through the car rotation, so exact tangency can land a hair
        // outside the radius: keep a tiny tolerance and clamp the depth at zero.
        let r_eff = radius + 1e-3 * radius.max(1.0);
        if dist_sq > r_eff * r_eff {
            return None;
        }
        let normal_local;
        let depth;
        let point_local;
        if dist_sq > 1e-10 {
            let dist = dist_sq.sqrt();
            normal_local = diff / dist;
            depth = (radius - dist).max(0.0);
            point_local = c + closest_rel;
        } else {
            // Sphere centre is inside the box: leave through the nearest face.
            let gap_x = he.x - rel.x.abs();
            let gap_y = he.y - rel.y.abs();
            let gap_z = he.z - rel.z.abs();
            let mut p = closest_rel;
            if gap_x <= gap_y && gap_x <= gap_z {
                let sx = if rel.x >= 0.0 { 1.0 } else { -1.0 };
                normal_local = Vec3::new(sx, 0.0, 0.0);
                depth = radius + gap_x;
                p.x = c.x + sx * he.x;
            } else if gap_y <= gap_z {
                let sy = if rel.y >= 0.0 { 1.0 } else { -1.0 };
                normal_local = Vec3::new(0.0, sy, 0.0);
                depth = radius + gap_y;
                p.y = c.y + sy * he.y;
            } else {
                let sz = if rel.z >= 0.0 { 1.0 } else { -1.0 };
                normal_local = Vec3::new(0.0, 0.0, sz);
                depth = radius + gap_z;
                p.z = c.z + sz * he.z;
            }
            point_local = p;
        }
        Some(BoxContact {
            normal: (rot * normal_local).normalize_or_zero(),
            depth,
            point: car_pos + rot * point_local,
        })
    }

    /// Distance from the box surface (negative inside) to a point, and closest point.
    pub fn distance_and_closest(&self, car_pos: Vec3, rot: Quat, point: Vec3) -> (f32, Vec3) {
        (
            self.signed_distance(car_pos, rot, point),
            self.closest_point(car_pos, rot, point),
        )
    }
}

/// A sphere-vs-box contact.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoxContact {
    /// Unit normal pointing out of the box toward the sphere centre.
    pub normal: Vec3,
    /// Penetration depth along `normal`: `sphere_center += normal * depth` resolves it.
    pub depth: f32,
    /// Contact point on the box surface.
    pub point: Vec3,
}

/// Per-car memory for RocketSim's ball-hit bookkeeping (`Car::_internalState.ballHitInfo`,
/// `Sim/Ball/Ball.cpp:252-291`; only the "extra impulse" cooldown matters here).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BallHitTracker {
    /// Simulation tick when the last extra ball-hit impulse was applied
    /// (`tickCountWhenExtraImpulseApplied`, `Ball.cpp:254`).
    pub last_extra_impulse_tick: Option<u64>,
}

/// What happened in one car–ball contact step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BallHitResult {
    /// Contact normal (box → ball).
    pub normal: Vec3,
    /// Penetration depth before resolution, uu.
    pub depth: f32,
    /// Relative velocity along the normal before resolution, uu/s (negative = approaching).
    pub normal_speed: f32,
    /// Extra impulse velocity added to the ball this tick, uu/s (RocketSim `extraHitVel`).
    pub extra_hit_vel: Option<Vec3>,
}

/// Resolve a ball overlapping the car's hitbox, including RocketSim's extra hit impulse.
///
/// Port of the car–ball contact pieces RocketSim applies on top of Bullet:
/// * contact geometry is the car box (`btBoxShape`, `Car.cpp:210`) against the ball sphere
///   (radius `cfg.ball.radius`, `RLConst.h:117`);
/// * mass ratio `m_ball / m_car = 1/6` (`RLConst.h:28-29`), restitution
///   `CARBALL_COLLISION_RESTITUTION` 0.0 (`RLConst.h:35`, `Ball.cpp:245`) — so the contact
///   impulse equalises normal velocities;
/// * **extra hit impulse** (`Ball::_OnHit`, `Ball.cpp:252-283`): at most once per two ticks,
///   relative speed is capped at 4600 uu/s, the hit direction is `normalize(rel_pos * (1, 1,
///   0.35))` pulled 65 % toward the car's forward axis, and the velocity added to the ball is
///   `hit_dir * rel_speed * curve(0.65 @ 0..500, 0.55 @ 2300, 0.30 @ 4600)`. RocketSim caches it
///   and adds it at the end of the tick (`Ball.cpp:280`, `Ball::_FinishPhysicsTick`), which is
///   what this function does after the contact impulse.
/// * ball speed is clamped to `cfg.ball_max_speed` afterwards (`Ball.cpp:126-131`).
///
/// The ball is pushed out of the box along the contact normal by the penetration depth. Car
/// rotation is not changed (the impulse updates the car's linear velocity only). Ball friction /
/// spin from the hit is not modelled (`CARBALL_COLLISION_FRICTION` is unused).
///
/// Returns `None` when the ball is not touching the box.
pub fn collide_car_ball(
    car: &mut CarState,
    ball: &mut BallState,
    hitbox: &CarHitbox,
    cfg: &MechanicsConfig,
    tracker: &mut BallHitTracker,
    tick: u64,
) -> Option<BallHitResult> {
    let radius = cfg.ball.radius;
    let contact = hitbox.sphere_contact(car.pos, car.rot, ball.pos, radius)?;

    // Velocities and relative position before anything is changed (RocketSim's callback runs
    // during collision detection, before Bullet's solver).
    let rel_vel_before = ball.vel - car.vel;
    let rel_pos_before = ball.pos - car.pos;
    let normal_speed = rel_vel_before.dot(contact.normal);

    // Position correction: push the ball out of the box (the car is the heavy body).
    ball.pos += contact.normal * contact.depth;

    // Contact impulse, masses m_car : m_ball = 6 : 1, e = 0 (`CARBALL_COLLISION_RESTITUTION`).
    if normal_speed < 0.0 {
        let inv_mass_sum = 1.0 / BALL_MASS_BT + 1.0 / CAR_MASS_BT;
        let j = -(1.0 + CARBALL_COLLISION_RESTITUTION) * normal_speed / inv_mass_sum;
        ball.vel += contact.normal * (j / BALL_MASS_BT);
        car.vel -= contact.normal * (j / CAR_MASS_BT);
    }

    // Extra hit impulse (`Ball::_OnHit`, `Ball.cpp:252-283`): one per two ticks while in contact.
    let allowed = match tracker.last_extra_impulse_tick {
        None => true,
        Some(last) => tick > last + 1,
    };
    let mut extra_hit_vel = None;
    if allowed {
        tracker.last_extra_impulse_tick = Some(tick);
        let rel_speed = rel_vel_before
            .length()
            .min(BALL_CAR_EXTRA_IMPULSE_MAXDELTAVEL_UU);
        if rel_speed > 0.0 {
            // `hitDir = normalize(relPos * (1, 1, 0.35))` (`Ball.cpp:272-273`).
            let scaled = Vec3::new(
                rel_pos_before.x,
                rel_pos_before.y,
                rel_pos_before.z * BALL_CAR_EXTRA_IMPULSE_Z_SCALE,
            );
            let mut hit_dir = scaled.normalize_or_zero();
            if hit_dir != Vec3::ZERO {
                // `forwardDirAdjustment = forward * dot(hitDir, forward) * (1 - 0.65)` (`Ball.cpp:276-277`).
                let fwd = car.forward();
                let adjust = fwd * hit_dir.dot(fwd) * (1.0 - BALL_CAR_EXTRA_IMPULSE_FORWARD_SCALE);
                hit_dir = (hit_dir - adjust).normalize_or_zero();
                let factor = curve(BALL_CAR_EXTRA_IMPULSE_FACTOR_CURVE, rel_speed);
                let added = hit_dir * (rel_speed * factor);
                ball.vel += added;
                extra_hit_vel = Some(added);
            }
        }
    }

    // Ball speed clamp after the impulse cache is applied (`Ball.cpp:126-131`).
    let sp = ball.vel.length();
    if sp > cfg.ball_max_speed {
        ball.vel *= cfg.ball_max_speed / sp;
    }

    Some(BallHitResult {
        normal: contact.normal,
        depth: contact.depth,
        normal_speed,
        extra_hit_vel,
    })
}
