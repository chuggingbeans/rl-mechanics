//! Collision abstraction (Task 5): the core never loads meshes; the host engine answers queries
//! through [`CollisionWorld`]. Engine adapters (for example the Skate 3 Community Edition plugin
//! in its own repository, over the game's sphere sweep) implement it over their physics scenes,
//! and headless tests use the built-in [`FlatFloor`] / [`PlaneWorld`].

use glam::Vec3;

/// A ray hit against the world.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RayHit {
    /// Distance along the (unit) ray direction.
    pub distance: f32,
    /// Hit point in world space.
    pub point: Vec3,
    /// Surface normal at the hit, pointing toward the ray origin.
    pub normal: Vec3,
}

/// A sphere sweep hit: the first contact the sphere moves *into* (contacts it moves away from or
/// along are ignored, so a body resting on a surface can slide along it — same contract as Skate
/// 3 CE's `S3PluginHost::sweep`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SphereHit {
    /// 0..=1 along the swept path where the sphere made contact.
    pub fraction: f32,
    /// Sphere center at contact (`from + (to - from) * fraction`).
    pub center: Vec3,
    /// Contact point on the surface.
    pub point: Vec3,
    /// Unit surface normal, pointing out of the surface toward the sphere.
    pub normal: Vec3,
}

/// Queries the core needs from the host engine's colliders.
///
/// All coordinates are core-space Rocket League units (uu, +Z up); the adapter converts from and
/// to the engine's own world through [`crate::units::Units`].
pub trait CollisionWorld {
    /// Cast a ray from `origin` along `direction` (need not be normalized; `max_distance` is in uu)
    /// and return the closest hit within `max_distance`.
    fn raycast(&self, origin: Vec3, direction: Vec3, max_distance: f32) -> Option<RayHit>;

    /// Sweep a sphere of `radius` from `from` to `to`; return the first contact the sphere moves
    /// into, or `None` if the way is free.
    fn sweep_sphere(&self, from: Vec3, to: Vec3, radius: f32) -> Option<SphereHit>;
}

/// Infinite flat floor at `z = 0` (normal +Z) — the default world used by the flat-floor
/// [`crate::step_car`] / [`crate::step_ball`] helpers and all Task 1-4 reference tests.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FlatFloor;

impl CollisionWorld for FlatFloor {
    fn raycast(&self, origin: Vec3, direction: Vec3, max_distance: f32) -> Option<RayHit> {
        let dir = direction.normalize_or_zero();
        if dir.z >= -1e-6 {
            return None;
        }
        let t = -origin.z / dir.z;
        if t >= 0.0 && t <= max_distance {
            Some(RayHit {
                distance: t,
                point: origin + dir * t,
                normal: Vec3::Z,
            })
        } else {
            None
        }
    }

    fn sweep_sphere(&self, from: Vec3, to: Vec3, radius: f32) -> Option<SphereHit> {
        let s0 = from.z - radius;
        let ds = to.z - from.z;
        let fraction = if s0 <= 0.0 {
            if ds < -1e-6 {
                0.0
            } else {
                return None;
            }
        } else if ds < 0.0 && s0 + ds <= 0.0 {
            s0 / -ds
        } else {
            return None;
        };
        let center = from + (to - from) * fraction;
        Some(SphereHit {
            fraction,
            center,
            point: Vec3::new(center.x, center.y, 0.0),
            normal: Vec3::Z,
        })
    }
}

/// A solid half-space boundary: points with `(p - point) · normal < 0` are inside the solid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plane {
    /// Any point on the plane.
    pub point: Vec3,
    /// Outward unit normal (pointing into the free space).
    pub normal: Vec3,
}

impl Plane {
    /// Plane through `point` with normal `normal` (normalized here).
    pub fn new(point: Vec3, normal: Vec3) -> Self {
        Self {
            point,
            normal: normal.normalize_or_zero(),
        }
    }
}

/// A convex world made of planes: a floor plus any walls/ceilings (good for tests, a simple box
/// arena, or an engine that only exposes plane colliders).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PlaneWorld {
    /// Planes bounding the free space.
    pub planes: Vec<Plane>,
}

impl PlaneWorld {
    /// Floor plane at height `floor_z` (normal +Z).
    pub fn floor(floor_z: f32) -> Self {
        Self {
            planes: vec![Plane::new(Vec3::new(0.0, 0.0, floor_z), Vec3::Z)],
        }
    }

    /// Add a wall: solid on the side opposite `normal`, passing through `point`.
    pub fn with_wall(mut self, point: Vec3, normal: Vec3) -> Self {
        self.planes.push(Plane::new(point, normal));
        self
    }

    /// Add a ceiling plane at height `ceiling_z` (normal -Z).
    pub fn with_ceiling(mut self, ceiling_z: f32) -> Self {
        self.planes
            .push(Plane::new(Vec3::new(0.0, 0.0, ceiling_z), Vec3::NEG_Z));
        self
    }
}

impl CollisionWorld for PlaneWorld {
    fn raycast(&self, origin: Vec3, direction: Vec3, max_distance: f32) -> Option<RayHit> {
        let dir = direction.normalize_or_zero();
        if dir == Vec3::ZERO {
            return None;
        }
        let mut best: Option<RayHit> = None;
        for p in &self.planes {
            let denom = dir.dot(p.normal);
            if denom >= -1e-6 {
                continue; // parallel or moving away from this plane's solid side
            }
            let t = (p.point - origin).dot(p.normal) / denom;
            if t >= 0.0 && t <= max_distance && best.map_or(true, |b| t < b.distance) {
                best = Some(RayHit {
                    distance: t,
                    point: origin + dir * t,
                    normal: p.normal,
                });
            }
        }
        best
    }

    fn sweep_sphere(&self, from: Vec3, to: Vec3, radius: f32) -> Option<SphereHit> {
        let delta = to - from;
        let mut best: Option<SphereHit> = None;
        for p in &self.planes {
            let s0 = (from - p.point).dot(p.normal) - radius; // clearance of the sphere to the plane
            let ds = delta.dot(p.normal);
            let fraction = if s0 <= 0.0 {
                // Already touching/penetrating: a barrier only if moving into the plane.
                if ds < -1e-6 {
                    0.0
                } else {
                    continue;
                }
            } else if ds < 0.0 && s0 + ds <= 0.0 {
                // Crosses the plane's contact offset during the sweep.
                s0 / -ds
            } else {
                continue;
            };
            if best.map_or(true, |b| fraction < b.fraction) {
                let center = from + delta * fraction;
                best = Some(SphereHit {
                    fraction,
                    center,
                    point: center - p.normal * radius,
                    normal: p.normal,
                });
            }
        }
        best
    }
}
