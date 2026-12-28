//! Self-contained Rocket League soccar arena collision world (`SoccarArena`) — Task 7.
//!
//! Pure, deterministic, engine-agnostic: implements [`crate::collision::CollisionWorld`] against
//! finite rectangle plane patches (floor, ceiling, side walls split around the goal openings, goal
//! box interior) plus the standard boost pad layout. No curved corners in this version (the arena
//! is a rectangular box).

use glam::Vec3;

use crate::collision::{CollisionWorld, RayHit, SphereHit};
use crate::state::BoostPadKind;

/// Tiny epsilon for patch bounds tests (uu).
const PATCH_EPS: f32 = 1e-2;

// --- Arena dimensions (uu) ---------------------------------------------------------------

/// Field half-length along X: X ∈ [-5120, 5120] (full length 10240).
/// Source: RocketSim/RL soccar arena dimensions (model parameter where not cited).
pub const FIELD_HALF_LENGTH: f32 = 5120.0;
/// Field half-width along Y: Y ∈ [-4096, 4096] (full width 8192).
pub const FIELD_HALF_WIDTH: f32 = 4096.0;
/// Ceiling height along Z.
pub const CEILING_Z: f32 = 2044.0;
/// Half of the goal opening width: goal opening Y ∈ [-893, 893] (full width 1786).
pub const GOAL_HALF_WIDTH: f32 = 893.0;
/// Goal opening height along Z.
pub const GOAL_HEIGHT: f32 = 642.775;
/// Goal depth: goal back wall at |X| = 6000 (880 uu behind the goal line at |X| = 5120).
pub const GOAL_DEPTH: f32 = 880.0;
/// Goal back wall X coordinate magnitude.
pub const GOAL_BACK_X: f32 = 6000.0;

/// A finite rectangular plane patch.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Patch {
    normal: Vec3,
    point: Vec3,
    // Allowed ranges per world axis (fixed axis has min==max).
    x_range: (f32, f32),
    y_range: (f32, f32),
    z_range: (f32, f32),
}

impl Patch {
    fn new(point: Vec3, normal: Vec3, x_range: (f32, f32), y_range: (f32, f32), z_range: (f32, f32)) -> Self {
        Self {
            normal: normal.normalize_or_zero(),
            point,
            x_range,
            y_range,
            z_range,
        }
    }
}

fn in_patch(p: Vec3, patch: &Patch) -> bool {
    let in_range = |v: f32, r: (f32, f32)| -> bool {
        let (lo, hi) = r;
        if (hi - lo).abs() <= PATCH_EPS {
            (v - lo).abs() <= 1.0 // fixed axis: allow small slop
        } else {
            v >= lo - PATCH_EPS && v <= hi + PATCH_EPS
        }
    };
    in_range(p.x, patch.x_range) && in_range(p.y, patch.y_range) && in_range(p.z, patch.z_range)
}

/// Self-contained Rocket League soccar arena collision world.
///
/// Patches are built once by [`SoccarArena::standard`] and stored here so the hot
/// `CollisionWorld` query path does not allocate per query.
#[derive(Debug, Clone, PartialEq)]
pub struct SoccarArena {
    patches: Vec<Patch>,
}

impl SoccarArena {
    pub const FIELD_HALF_LENGTH: f32 = FIELD_HALF_LENGTH;
    pub const FIELD_HALF_WIDTH: f32 = FIELD_HALF_WIDTH;
    pub const CEILING_Z: f32 = CEILING_Z;
    pub const GOAL_HALF_WIDTH: f32 = GOAL_HALF_WIDTH;
    pub const GOAL_HEIGHT: f32 = GOAL_HEIGHT;
    pub const GOAL_DEPTH: f32 = GOAL_DEPTH;
    pub const GOAL_BACK_X: f32 = GOAL_BACK_X;

    pub fn standard() -> Self {
        Self {
            patches: Self::build_patches(),
        }
    }

    fn build_patches() -> Vec<Patch> {
        let hl = FIELD_HALF_LENGTH;
        let hw = FIELD_HALF_WIDTH;
        let cz = CEILING_Z;
        let ghw = GOAL_HALF_WIDTH;
        let gh = GOAL_HEIGHT;
        let gbx = GOAL_BACK_X;

        let mut patches = Vec::new();

        // Floor (field).
        patches.push(Patch::new(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::Z,
            (-hl, hl),
            (-hw, hw),
            (0.0, 0.0),
        ));
        // Floor (goal boxes).
        for &sx in &[-1.0f32, 1.0] {
            let (xlo, xhi) = if sx > 0.0 {
                (sx * hl, sx * gbx)
            } else {
                (sx * gbx, sx * hl)
            };
            patches.push(Patch::new(
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::Z,
                (xlo, xhi),
                (-ghw, ghw),
                (0.0, 0.0),
            ));
        }
        // Ceiling (field).
        patches.push(Patch::new(
            Vec3::new(0.0, 0.0, cz),
            Vec3::NEG_Z,
            (-hl, hl),
            (-hw, hw),
            (cz, cz),
        ));

        // Side walls along Y = ±half_width (full length of field).
        for &sy in &[-1.0f32, 1.0] {
            let n = if sy > 0.0 { Vec3::NEG_Y } else { Vec3::Y };
            patches.push(Patch::new(
                Vec3::new(0.0, sy * hw, 0.0),
                n,
                (-hl, hl),
                (sy * hw, sy * hw),
                (0.0, cz),
            ));
        }

        // End walls at X = ±hl, split around the goal opening.
        for &sx in &[-1.0f32, 1.0] {
            let wall_x = sx * hl;
            let n = if sx > 0.0 { Vec3::NEG_X } else { Vec3::X };
            // Left/right panels: Y outside goal width, full height.
            for &(ylo, yhi) in &[(-hw, -ghw), (ghw, hw)] {
                patches.push(Patch::new(
                    Vec3::new(wall_x, 0.0, 0.0),
                    n,
                    (wall_x, wall_x),
                    (ylo, yhi),
                    (0.0, cz),
                ));
            }
            // Top panel above the goal opening.
            patches.push(Patch::new(
                Vec3::new(wall_x, 0.0, 0.0),
                n,
                (wall_x, wall_x),
                (-ghw, ghw),
                (gh, cz),
            ));
        }

        // Goal box interior patches.
        for &sx in &[-1.0f32, 1.0] {
            let xlo = sx * hl;
            let xhi = sx * gbx;
            let (xmin, xmax) = if sx > 0.0 { (xlo, xhi) } else { (xhi, xlo) };
            // Back wall.
            patches.push(Patch::new(
                Vec3::new(sx * gbx, 0.0, 0.0),
                if sx > 0.0 { Vec3::NEG_X } else { Vec3::X },
                (sx * gbx, sx * gbx),
                (-ghw, ghw),
                (0.0, gh),
            ));
            // Side walls of goal box.
            for &sy in &[-1.0f32, 1.0] {
                let n = if sy > 0.0 { Vec3::NEG_Y } else { Vec3::Y };
                patches.push(Patch::new(
                    Vec3::new(0.0, sy * ghw, 0.0),
                    n,
                    (xmin, xmax),
                    (sy * ghw, sy * ghw),
                    (0.0, gh),
                ));
            }
            // Roof of goal box.
            patches.push(Patch::new(
                Vec3::new(0.0, 0.0, gh),
                Vec3::NEG_Z,
                (xmin, xmax),
                (-ghw, ghw),
                (gh, gh),
            ));
        }

        patches
    }

    pub fn pads(&self) -> Vec<(Vec3, BoostPadKind)> {
        let mut pads: Vec<(Vec3, BoostPadKind)> = Vec::new();
        // 6 big pads (100 boost): 4 corners inset + 2 mid-field sides. Symmetric model layout
        // approximating the RL soccar pads (NOT verified RL coordinates).
        let big_positions = [
            (3584.0, 2304.0),
            (3584.0, -2304.0),
            (-3584.0, 2304.0),
            (-3584.0, -2304.0),
            (0.0, 3072.0),
            (0.0, -3072.0),
        ];
        for (x, y) in big_positions {
            pads.push((Vec3::new(x, y, 0.0), BoostPadKind::Big));
        }
        // 28 small pads (12 boost): 14 bases + their central opposites. Chosen so every pad sits
        // at least 300 uu inside the walls (|x| <= 4820, |y| <= 3796) and no pad lands on a big pad
        // or within 200 uu of another pad. Symmetric model layout (approximation).
        let small_bases = [
            (1024.0, 0.0),
            (0.0, 1024.0),
            (2048.0, 1024.0),
            (2048.0, -1024.0),
            (3072.0, 0.0),
            (0.0, 2048.0),
            (3072.0, 2048.0),
            (3072.0, -2048.0),
            (1024.0, 3072.0),
            (4096.0, 0.0),
            (4096.0, 2048.0),
            (4096.0, -2048.0),
            (2048.0, 3072.0),
            (1024.0, 2048.0),
        ];
        for (x, y) in small_bases {
            pads.push((Vec3::new(x, y, 0.0), BoostPadKind::Small));
            pads.push((Vec3::new(-x, -y, 0.0), BoostPadKind::Small));
        }
        pads
    }
}

impl CollisionWorld for SoccarArena {
    fn raycast(&self, origin: Vec3, direction: Vec3, max_distance: f32) -> Option<RayHit> {
        let dir = direction.normalize_or_zero();
        if dir == Vec3::ZERO {
            return None;
        }
        let mut best: Option<RayHit> = None;
        for patch in &self.patches {
            let denom = dir.dot(patch.normal);
            if denom >= -1e-6 {
                continue;
            }
            let t = (patch.point - origin).dot(patch.normal) / denom;
            if t < 0.0 || t > max_distance {
                continue;
            }
            let p = origin + dir * t;
            if !in_patch(p, &patch) {
                continue;
            }
            if best.map_or(true, |b| t < b.distance - 1e-9) {
                best = Some(RayHit {
                    distance: t,
                    point: p,
                    normal: patch.normal,
                });
            }
        }
        best
    }

    fn sweep_sphere(&self, from: Vec3, to: Vec3, radius: f32) -> Option<SphereHit> {
        let delta = to - from;
        let mut best: Option<SphereHit> = None;
        for patch in &self.patches {
            let s0 = (from - patch.point).dot(patch.normal) - radius;
            let ds = delta.dot(patch.normal);
            let fraction = if s0 <= 0.0 {
                if ds < -1e-6 {
                    0.0
                } else {
                    continue;
                }
            } else if ds < 0.0 && s0 + ds <= 0.0 {
                s0 / -ds
            } else {
                continue;
            };
            let center = from + delta * fraction;
            let point = center - patch.normal * radius;
            if !in_patch(point, &patch) {
                continue;
            }
            if best.map_or(true, |b| fraction < b.fraction - 1e-9) {
                best = Some(SphereHit {
                    fraction,
                    center,
                    point,
                    normal: patch.normal,
                });
            }
        }
        best
    }
}