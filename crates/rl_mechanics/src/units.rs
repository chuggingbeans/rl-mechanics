//! Unit-conversion layer (Task 5).
//!
//! The whole simulation runs in Rocket League units (`uu`) and seconds, so all ported constants
//! stay exact. Engines with their own scale/frame convert at the boundary through [`Units`]:
//!
//! * `meters_per_uu` — real-world metres per RL unit (stock Rocket League: 1 uu = 0.01 m, i.e.
//!   1 uu = 1 cm);
//! * helpers for engine frames that use **metres and +Y up** (Unity, Unreal's Z-up uses
//!   `to_engine_zup`, Godot uses `to_engine_yup`): core `(x, y, z)` → engine `(x, z, y) * scale`.
//!
//! Changing `Units` never changes the simulation itself — only the numbers handed to the engine.

use glam::{Quat, Vec3};

/// World-scale and frame conversion for engines. Add it to [`crate::MechanicsConfig`] or keep one
/// next to your adapter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Units {
    /// Real-world metres per Rocket League unit. Stock Rocket League: `0.01` (1 uu = 1 cm).
    pub meters_per_uu: f32,
}

impl Default for Units {
    fn default() -> Self {
        Self::STOCK
    }
}

impl Units {
    /// Stock Rocket League scale: 1 uu = 1 cm.
    pub const STOCK: Self = Self {
        meters_per_uu: 0.01,
    };

    /// Create units with a custom metres-per-uu scale (e.g. `0.02` for a twice-as-large world).
    pub const fn new(meters_per_uu: f32) -> Self {
        Self { meters_per_uu }
    }

    /// A length in uu → metres.
    #[inline]
    pub fn meters(&self, uu: f32) -> f32 {
        uu * self.meters_per_uu
    }

    /// A length in metres → uu.
    #[inline]
    pub fn uu(&self, meters: f32) -> f32 {
        meters / self.meters_per_uu
    }

    /// A velocity in uu/s → metres/s.
    #[inline]
    pub fn meters_per_second(&self, uu_per_s: f32) -> f32 {
        uu_per_s * self.meters_per_uu
    }

    /// An acceleration in uu/s² → metres/s².
    #[inline]
    pub fn meters_per_second_sq(&self, uu_per_s2: f32) -> f32 {
        uu_per_s2 * self.meters_per_uu
    }

    /// Core position (uu, +Z up) → engine position in metres, **+Y up** (Unity, Godot):
    /// `(x, z, y) * meters_per_uu`.
    #[inline]
    pub fn pos_to_engine_yup(&self, p: Vec3) -> [f32; 3] {
        let s = self.meters_per_uu;
        [p.x * s, p.z * s, p.y * s]
    }

    /// Engine position (metres, +Y up) → core position (uu, +Z up).
    #[inline]
    pub fn pos_from_engine_yup(&self, m: [f32; 3]) -> Vec3 {
        let s = self.meters_per_uu;
        Vec3::new(m[0] / s, m[2] / s, m[1] / s)
    }

    /// Core vector/direction (uu) → engine vector (metres, +Y up).
    #[inline]
    pub fn vec_to_engine_yup(&self, v: Vec3) -> [f32; 3] {
        self.pos_to_engine_yup(v)
    }

    /// Core direction (unit) → engine direction (+Y up, unit).
    #[inline]
    pub fn dir_to_engine_yup(&self, d: Vec3) -> [f32; 3] {
        [d.x, d.z, d.y]
    }

    /// Engine direction (+Y up) → core direction.
    #[inline]
    pub fn dir_from_engine_yup(&self, d: [f32; 3]) -> Vec3 {
        Vec3::new(d[0], d[2], d[1])
    }

    /// Core position (uu, +Z up) → engine position in metres, **+Z up** (Unreal):
    /// `(x, y, z) * meters_per_uu`.
    #[inline]
    pub fn pos_to_engine_zup(&self, p: Vec3) -> [f32; 3] {
        let s = self.meters_per_uu;
        [p.x * s, p.y * s, p.z * s]
    }

    /// Engine position (metres, +Z up) → core position (uu, +Z up).
    #[inline]
    pub fn pos_from_engine_zup(&self, m: [f32; 3]) -> Vec3 {
        let s = self.meters_per_uu;
        Vec3::new(m[0] / s, m[1] / s, m[2] / s)
    }

    /// Convert a core orientation to a **+Y-up** engine frame. The position mapping
    /// `(x, y, z) -> (x, z, y)` is a reflection (it swaps two axes), so a rotation about axis
    /// `a` by `θ` becomes a rotation about `(a.x, a.z, a.y)` by `-θ`: `q' = (-x, -z, -y, w)`
    /// (same rotation as `(x, z, y, -w)`). This is the conjugation `S R S⁻¹` that keeps
    /// `S(q · v) == q' · S(v)` for every vector `v`.
    #[inline]
    pub fn rot_to_engine_yup(&self, q: Quat) -> Quat {
        Quat::from_xyzw(-q.x, -q.z, -q.y, q.w)
    }

    /// Inverse of [`Units::rot_to_engine_yup`] (the same conjugation — it is an involution).
    #[inline]
    pub fn rot_from_engine_yup(&self, q: Quat) -> Quat {
        Quat::from_xyzw(-q.x, -q.z, -q.y, q.w)
    }
}
