//! Clean car setup specs: chassis, suspension, steering and brakes.
//!
//! [`VehicleParams`](crate::vehicle::VehicleParams) combines these specs with
//! the front and rear [`TireSpec`](crate::tire::TireSpec), the engine and the
//! gearbox. Every spec keeps the values of the default car.

use crate::math::Vec3;

/// Chassis and body properties.
#[derive(Clone, Debug)]
pub struct ChassisSpec {
    /// Total mass, kg.
    pub mass: f64,
    /// Diagonal body inertia: x = roll, y = pitch, z = yaw, kg*m^2.
    pub inertia: Vec3,
    /// Distance from front axle to rear axle, m.
    pub wheelbase: f64,
    /// Distance between left and right wheels, m.
    pub track_width: f64,
    /// Fraction of the weight on the front axle at rest, 0..1.
    pub front_weight_bias: f64,
    /// Aerodynamic drag area, Cd*A, m^2.
    pub drag_area: f64,
    /// Aerodynamic downforce area, Cl*A, m^2.
    pub downforce_area: f64,
    /// Air density, kg/m^3.
    pub air_density: f64,
    /// Gravity, m/s^2.
    pub gravity: f64,
    /// Distance the center of gravity is below the wheel hardpoints at rest, m.
    /// A low engine or body gives a positive value.
    pub cg_drop: f64,
}

impl Default for ChassisSpec {
    fn default() -> Self {
        Self {
            mass: 1400.0,
            inertia: Vec3::new(450.0, 1900.0, 2100.0),
            wheelbase: 2.6,
            track_width: 1.55,
            front_weight_bias: 0.55,
            drag_area: 0.65,
            downforce_area: 0.8,
            air_density: 1.225,
            gravity: 9.81,
            cg_drop: 0.0,
        }
    }
}

/// Suspension properties.
#[derive(Clone, Debug)]
pub struct SuspensionSpec {
    /// Suspension length at zero force, m.
    pub rest_length: f64,
    /// Compression where the bump stop starts, m.
    pub max_travel: f64,
    /// Front spring rate, N/m.
    pub spring_front: f64,
    /// Rear spring rate, N/m.
    pub spring_rear: f64,
    /// Front damper rate, N*s/m.
    pub damper_front: f64,
    /// Rear damper rate, N*s/m.
    pub damper_rear: f64,
    /// Upper clamp for one wheel load, N.
    pub max_force: f64,
    /// Front anti-roll bar rate: force per metre of left-right compression difference, N/m.
    pub anti_roll_front: f64,
    /// Rear anti-roll bar rate, N/m.
    pub anti_roll_rear: f64,
    /// Front bump stop rate at first contact, N/m. It rises with more compression.
    pub bump_stop_front: f64,
    /// Rear bump stop rate at first contact, N/m.
    pub bump_stop_rear: f64,
    /// Front static camber, radians. Negative means the wheel top leans inward.
    pub camber_front: f64,
    /// Rear static camber, radians.
    pub camber_rear: f64,
    /// Extra negative front camber per metre of compression, rad/m.
    pub camber_gain_front: f64,
    /// Extra negative rear camber per metre of compression, rad/m.
    pub camber_gain_rear: f64,
    /// Front toe, radians. Positive is toe-in (wheels point toward the car center).
    pub toe_front: f64,
    /// Rear toe, radians.
    pub toe_rear: f64,
}

impl Default for SuspensionSpec {
    fn default() -> Self {
        let deg = std::f64::consts::PI / 180.0;
        Self {
            rest_length: 0.25,
            max_travel: 0.13,
            spring_front: 35000.0,
            spring_rear: 30000.0,
            damper_front: 3500.0,
            damper_rear: 3000.0,
            max_force: 25000.0,
            anti_roll_front: 7000.0,
            anti_roll_rear: 3500.0,
            bump_stop_front: 175000.0,
            bump_stop_rear: 150000.0,
            camber_front: -0.5 * deg,
            camber_rear: -0.3 * deg,
            camber_gain_front: 0.08,
            camber_gain_rear: 0.08,
            toe_front: 0.0,
            toe_rear: 0.0,
        }
    }
}

impl SuspensionSpec {
    /// Progressive bump stop force beyond normal travel, N.
    /// The rate rises linearly with the excess travel, so deeper hits are much harder.
    pub fn bump_stop_force(&self, wheel: usize, raw_compression: f64) -> f64 {
        let over = raw_compression - self.max_travel;
        if over <= 0.0 || self.max_travel <= 0.0 {
            return 0.0;
        }
        let rate = if wheel < 2 { self.bump_stop_front } else { self.bump_stop_rear };
        rate * over * (1.0 + over / self.max_travel)
    }
}

/// Steering properties.
#[derive(Clone, Debug)]
pub struct SteeringSpec {
    /// Maximum steering angle at low speed, radians.
    pub max_angle: f64,
    /// Steering reduction with speed, 1/(m/s).
    pub speed_falloff: f64,
    /// Ackermann factor: 0 = parallel wheels, 1 = full geometric Ackermann.
    pub ackermann: f64,
}

impl Default for SteeringSpec {
    fn default() -> Self {
        Self { max_angle: 0.55, speed_falloff: 0.04, ackermann: 1.0 }
    }
}

/// Brake properties.
#[derive(Clone, Debug)]
pub struct BrakeSpec {
    /// Maximum brake torque per front wheel, Nm.
    pub torque_front: f64,
    /// Maximum brake torque per rear wheel, Nm.
    pub torque_rear: f64,
    /// Handbrake torque per rear wheel, Nm.
    pub handbrake_torque_rear: f64,
}

impl Default for BrakeSpec {
    fn default() -> Self {
        Self { torque_front: 1700.0, torque_rear: 950.0, handbrake_torque_rear: 1700.0 }
    }
}
