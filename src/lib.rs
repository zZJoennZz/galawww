//! carphys - a small physics engine for car driving simulators.
//!
//! Contents:
//! * [`math`] - vectors and quaternions.
//! * [`tire`] - Pacejka magic formula with a friction circle for combined slip.
//! * [`car`] - setup specs for chassis, suspension, steering and brakes.
//! * [`drivetrain`] - engine torque curve, clutch, gearbox, automatic shifting.
//! * [`engine`] - engine layouts (inline, V, flat) with derived engine and car data.
//! * [`tuning`] - data-driven engine tuning parts and stacked changes.
//! * [`materials`] - block, head, crank and body materials from production cars.
//! * [`wear`] - condition and wear rates for tires, brakes and engine.
//! * [`vehicle`] - rigid body car with four raycast wheels and spring/damper suspension.
//!
//! Basic use:
//! ```
//! use carphys::{Input, Vehicle, VehicleParams};
//!
//! let mut car = Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0);
//! let input = Input::driving(1.0, 0.0); // full throttle, no steering
//! for _ in 0..600 {
//!     car.step(&input, 1.0 / 60.0);
//! }
//! let t = car.telemetry();
//! assert!(t.speed > 10.0);
//! ```

pub mod car;
pub mod drivetrain;
pub mod engine;
pub mod materials;
pub mod math;
pub mod tire;
pub mod tuning;
pub mod vehicle;
pub mod wear;

pub use car::{BrakeSpec, ChassisSpec, SteeringSpec, SuspensionSpec};
pub use drivetrain::{Drivetrain, EngineParams, GearboxParams};
pub use engine::{EngineBuild, EngineLayout, EngineSpec};
pub use materials::{BodyMaterial, CrankMaterial, HeadType, Material};
pub use math::{Quat, Vec3};
pub use tire::{TireCompound, TireForce, TireParams, TireSize, TireSpec, REFERENCE_LOAD_N};
pub use tuning::{EngineTuning, TuningPart};
pub use vehicle::{GearMode, Input, Telemetry, Vehicle, VehicleParams, WheelState};
pub use wear::{PartConditions, WearSpec, NEW_CONDITION};
