//! Tire model: Pacejka magic formula with combined slip, compounds, sizes
//! and load sensitivity.
//!
//! The magic formula gives a force that is nearly linear at small slip,
//! reaches a peak, then falls slightly at large slip (sliding friction).

/// Wheel load where a tire reaches its rated peak friction, N.
pub const REFERENCE_LOAD_N: f64 = 3500.0;

/// Parameters for one tire compound.
#[derive(Clone, Copy, Debug)]
pub struct TireParams {
    /// Peak friction coefficient on dry asphalt at the reference load.
    pub mu: f64,
    /// Longitudinal stiffness factor (magic formula B).
    pub b_long: f64,
    /// Longitudinal shape factor (magic formula C).
    pub c_long: f64,
    /// Longitudinal curvature factor (magic formula E).
    pub e_long: f64,
    /// Lateral stiffness factor (magic formula B).
    pub b_lat: f64,
    /// Lateral shape factor (magic formula C).
    pub c_lat: f64,
    /// Lateral curvature factor (magic formula E).
    pub e_lat: f64,
    /// Rolling resistance coefficient.
    pub rolling_resistance: f64,
    /// Load sensitivity exponent. Grip falls as load rises above the reference.
    pub load_sensitivity: f64,
    /// Camber thrust stiffness, force per radian of lean per newton of load.
    pub camber_stiffness: f64,
}

impl Default for TireParams {
    fn default() -> Self {
        TireCompound::Street.params()
    }
}

/// Compound classes from road tires to racing slicks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TireCompound {
    /// Street tire. Lowest grip, longest life, highest rolling resistance.
    Street,
    /// Sport tire. More grip, a little firmer.
    Sport,
    /// Semi-slick (track day) tire. High grip, less load sensitivity.
    SemiSlick,
    /// Racing slick. Highest grip, least rolling resistance, least load sensitivity.
    Slick,
}

impl TireCompound {
    /// Tire model parameters for this compound.
    pub fn params(self) -> TireParams {
        match self {
            TireCompound::Street => TireParams {
                mu: 1.0,
                b_long: 12.0,
                c_long: 1.65,
                e_long: 0.6,
                b_lat: 9.0,
                c_lat: 1.45,
                e_lat: 0.55,
                rolling_resistance: 0.015,
                load_sensitivity: 0.12,
                camber_stiffness: 0.45,
            },
            TireCompound::Sport => TireParams {
                mu: 1.12,
                b_long: 12.5,
                c_long: 1.62,
                e_long: 0.55,
                b_lat: 9.5,
                c_lat: 1.42,
                e_lat: 0.52,
                rolling_resistance: 0.013,
                load_sensitivity: 0.10,
                camber_stiffness: 0.50,
            },
            TireCompound::SemiSlick => TireParams {
                mu: 1.28,
                b_long: 13.0,
                c_long: 1.58,
                e_long: 0.50,
                b_lat: 10.0,
                c_lat: 1.38,
                e_lat: 0.48,
                rolling_resistance: 0.012,
                load_sensitivity: 0.08,
                camber_stiffness: 0.55,
            },
            TireCompound::Slick => TireParams {
                mu: 1.48,
                b_long: 13.5,
                c_long: 1.54,
                e_long: 0.45,
                b_lat: 10.5,
                c_lat: 1.34,
                e_lat: 0.44,
                rolling_resistance: 0.011,
                load_sensitivity: 0.06,
                camber_stiffness: 0.60,
            },
        }
    }
}

/// Tire size from sidewall markings, for example 225/45 R18.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TireSize {
    /// Section width, mm.
    pub width_mm: f64,
    /// Sidewall height as a percent of width (45 = 45%).
    pub aspect_ratio: f64,
    /// Rim diameter, inches.
    pub rim_diameter_in: f64,
}

impl TireSize {
    /// Create a size from sidewall markings.
    pub fn new(width_mm: f64, aspect_ratio: f64, rim_diameter_in: f64) -> Self {
        Self { width_mm, aspect_ratio, rim_diameter_in }
    }

    /// Outer tire radius, m.
    pub fn radius_m(&self) -> f64 {
        self.rim_diameter_in * 0.0254 * 0.5
            + self.width_mm / 1000.0 * self.aspect_ratio / 100.0
    }

    /// Section width, m.
    pub fn width_m(&self) -> f64 {
        self.width_mm / 1000.0
    }
}

impl Default for TireSize {
    fn default() -> Self {
        Self { width_mm: 225.0, aspect_ratio: 45.0, rim_diameter_in: 18.0 }
    }
}

/// One tire: size and compound. Used per axle on `VehicleParams`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TireSpec {
    pub size: TireSize,
    pub compound: TireCompound,
}

impl Default for TireSpec {
    fn default() -> Self {
        Self { size: TireSize::default(), compound: TireCompound::Street }
    }
}

impl TireSpec {
    /// Create a tire from size and compound.
    pub fn new(size: TireSize, compound: TireCompound) -> Self {
        Self { size, compound }
    }

    /// Set the compound.
    pub fn with_compound(mut self, compound: TireCompound) -> Self {
        self.compound = compound;
        self
    }

    /// Set the size.
    pub fn with_size(mut self, size: TireSize) -> Self {
        self.size = size;
        self
    }

    /// Outer tire radius, m.
    pub fn radius_m(&self) -> f64 {
        self.size.radius_m()
    }

    /// Wheel rotating inertia, including rim and tire, kg*m^2.
    pub fn wheel_inertia(&self) -> f64 {
        let r = self.radius_m();
        let wheel_mass = 8.0 + 220.0 * r * self.size.width_m();
        0.5 * wheel_mass * r * r
    }

    /// Tire model parameters for the compound.
    pub fn params(&self) -> TireParams {
        self.compound.params()
    }
}

/// The magic formula `D * sin(C * atan(B * x - E * (B * x - atan(B * x))))`.
pub fn magic_formula(x: f64, b: f64, c: f64, e: f64, d: f64) -> f64 {
    let bx = b * x;
    d * (c * (bx - e * (bx - bx.atan())).atan()).sin()
}

/// Tire forces in the wheel frame. `x` points along the wheel heading, `y` to its left.
#[derive(Clone, Copy, Debug, Default)]
pub struct TireForce {
    pub fx: f64,
    pub fy: f64,
    /// Maximum friction force `effective_mu * Fz` used for the combined-slip limit.
    pub limit: f64,
}

impl TireParams {
    /// Friction coefficient at this load. Grip falls as load rises above
    /// [`REFERENCE_LOAD_N`], so doubling the load gives less than double force.
    pub fn effective_mu(&self, fz: f64) -> f64 {
        if fz <= 0.0 {
            return self.mu;
        }
        let ratio = (REFERENCE_LOAD_N / fz).clamp(0.25, 4.0);
        (self.mu * ratio.powf(self.load_sensitivity)).min(self.mu * 1.25)
    }

    /// Peak friction force for this load, N.
    fn peak_force(&self, fz: f64) -> f64 {
        self.effective_mu(fz) * fz
    }

    /// Peak longitudinal force for a given slip ratio (no friction limit).
    pub fn longitudinal_force(&self, slip_ratio: f64, fz: f64) -> f64 {
        let d = self.peak_force(fz);
        magic_formula(slip_ratio, self.b_long, self.c_long, self.e_long, d)
    }

    /// Peak lateral force for a given slip angle in radians (no friction limit).
    pub fn lateral_force(&self, slip_angle: f64, fz: f64) -> f64 {
        let d = self.peak_force(fz);
        -magic_formula(slip_angle, self.b_lat, self.c_lat, self.e_lat, d)
    }

    /// Camber thrust force, N. `camber` is positive when the wheel top leans
    /// toward the positive lateral axis (+y of the tire frame). The force
    /// pushes toward the lean.
    pub fn camber_thrust(&self, camber: f64, fz: f64) -> f64 {
        self.camber_stiffness * camber * fz
    }

    /// Combined-slip tire force with a friction circle (zero camber).
    ///
    /// * `slip_ratio` - longitudinal slip, positive when the wheel spins faster than the road.
    /// * `slip_angle` - angle between the wheel heading and its velocity, radians.
    /// * `fz`         - vertical load on this tire, newtons.
    pub fn combined_force(&self, slip_ratio: f64, slip_angle: f64, fz: f64) -> TireForce {
        self.combined_force_camber(slip_ratio, slip_angle, 0.0, fz)
    }

    /// Combined-slip tire force with wheel camber and a friction circle.
    /// `camber` uses the same lateral sign as `slip_angle` (+y of the tire frame).
    pub fn combined_force_camber(
        &self,
        slip_ratio: f64,
        slip_angle: f64,
        camber: f64,
        fz: f64,
    ) -> TireForce {
        if fz <= 0.0 {
            return TireForce::default();
        }
        let limit = self.peak_force(fz);
        let mut fx = self.longitudinal_force(slip_ratio, fz);
        let mut fy = self.lateral_force(slip_angle, fz) + self.camber_thrust(camber, fz);
        // Friction circle: scale both forces down if their vector sum is too large.
        let ratio = ((fx * fx + fy * fy).sqrt()) / limit;
        if ratio > 1.0 {
            fx /= ratio;
            fy /= ratio;
        }
        TireForce { fx, fy, limit }
    }
}
