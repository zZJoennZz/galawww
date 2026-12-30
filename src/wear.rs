//! Wear and condition for car parts.
//!
//! Condition runs from 1.0 (new) down to 0.0 (fully worn). Each part
//! starts at full condition, so a new car drives exactly as before.
//! Worn parts lose a set share of their performance.

use crate::math::clamp;

/// Condition of a new part.
pub const NEW_CONDITION: f64 = 1.0;

/// Wear rates and performance factors for worn parts.
#[derive(Clone, Debug)]
pub struct WearSpec {
    /// Tire condition loss per metre rolled, 1/m.
    pub tire_roll_wear: f64,
    /// Tire condition loss per metre of slipping travel, 1/m.
    pub tire_slip_wear: f64,
    /// Brake condition loss per joule of brake work, 1/J.
    pub brake_wear_per_joule: f64,
    /// Engine condition loss per second at full throttle and redline, 1/s.
    pub engine_wear_per_second: f64,
    /// Grip factor of a fully worn tire. New tires have factor 1.
    pub worn_tire_grip: f64,
    /// Brake torque factor of a fully worn brake. New brakes have factor 1.
    pub worn_brake_torque: f64,
    /// Engine torque factor of a fully worn engine. New engines have factor 1.
    pub worn_engine_torque: f64,
}

impl Default for WearSpec {
    fn default() -> Self {
        Self {
            tire_roll_wear: 2.5e-8,
            tire_slip_wear: 1.0e-5,
            brake_wear_per_joule: 3.0e-9,
            engine_wear_per_second: 1.0e-6,
            worn_tire_grip: 0.60,
            worn_brake_torque: 0.50,
            worn_engine_torque: 0.60,
        }
    }
}

impl WearSpec {
    /// Grip factor for a tire at `condition`, 1 = new.
    pub fn tire_grip(&self, condition: f64) -> f64 {
        blend(self.worn_tire_grip, condition)
    }

    /// Brake torque factor for a brake at `condition`, 1 = new.
    pub fn brake_torque(&self, condition: f64) -> f64 {
        blend(self.worn_brake_torque, condition)
    }

    /// Engine torque factor for an engine at `condition`, 1 = new.
    pub fn engine_torque(&self, condition: f64) -> f64 {
        blend(self.worn_engine_torque, condition)
    }
}

/// Linear blend from a worn part factor at 0 to 1 at full condition.
fn blend(worn: f64, condition: f64) -> f64 {
    let c = clamp(condition, 0.0, 1.0);
    1.0 - (1.0 - worn) * (1.0 - c)
}

/// Current condition of the wear parts, 0..1 (1 = new).
#[derive(Clone, Copy, Debug)]
pub struct PartConditions {
    /// Tire condition per wheel, in the order FL, FR, RL, RR.
    pub tires: [f64; 4],
    /// Brake condition per wheel, in the order FL, FR, RL, RR.
    pub brakes: [f64; 4],
    /// Engine condition.
    pub engine: f64,
}

impl Default for PartConditions {
    fn default() -> Self {
        Self::full()
    }
}

impl PartConditions {
    /// All parts at full condition.
    pub fn full() -> Self {
        Self {
            tires: [NEW_CONDITION; 4],
            brakes: [NEW_CONDITION; 4],
            engine: NEW_CONDITION,
        }
    }

    /// Remove condition from one tire. Keeps the value in 0..1.
    pub fn wear_tire(&mut self, wheel: usize, amount: f64) {
        self.tires[wheel] = wear_down(self.tires[wheel], amount);
    }

    /// Remove condition from one brake. Keeps the value in 0..1.
    pub fn wear_brake(&mut self, wheel: usize, amount: f64) {
        self.brakes[wheel] = wear_down(self.brakes[wheel], amount);
    }

    /// Remove condition from the engine. Keeps the value in 0..1.
    pub fn wear_engine(&mut self, amount: f64) {
        self.engine = wear_down(self.engine, amount);
    }
}

fn wear_down(condition: f64, amount: f64) -> f64 {
    (condition - amount.max(0.0)).clamp(0.0, 1.0)
}
