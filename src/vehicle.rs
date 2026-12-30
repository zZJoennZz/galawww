//! Rigid-body vehicle model with four raycast wheels, springs and tires.
//!
//! Body frame: x forward, y left, z up. World frame: z up, ground is the z = 0 plane.
//! All values are SI units.

use crate::car::{BrakeSpec, ChassisSpec, SteeringSpec, SuspensionSpec};
use crate::drivetrain::{Drivetrain, DrivetrainOutput, EngineParams, GearboxParams};
use crate::math::{clamp, Quat, Vec3};
use crate::tire::{TireForce, TireSpec};
use crate::wear::{PartConditions, WearSpec};

/// Wheel indices.
pub const FL: usize = 0;
pub const FR: usize = 1;
pub const RL: usize = 2;
pub const RR: usize = 3;

/// Largest physics substep, seconds.
pub const MAX_SUBSTEP: f64 = 1.0 / 1000.0;
/// Traction control starts to cut throttle at this driven-wheel slip ratio.
const TC_SLIP_START: f64 = 0.14;
/// Traction control cuts all throttle at this driven-wheel slip ratio.
const TC_SLIP_FULL: f64 = 0.40;
/// ABS keeps wheel spin at this fraction of road speed.
const ABS_ROLL_RATIO: f64 = 0.90;
/// ABS works above this speed, m/s.
const ABS_MIN_SPEED: f64 = 2.0;
/// Stability control starts to brake above this yaw rate error, rad/s.
const ESC_YAW_ERROR_START: f64 = 0.08;
/// Stability control applies full brake torque at this yaw rate error, rad/s.
const ESC_YAW_ERROR_FULL: f64 = 0.30;
/// Stability control works above this speed, m/s.
const ESC_MIN_SPEED: f64 = 4.0;
/// Stability control brake torque as a fraction of the wheel's full brake torque.
const ESC_BRAKE_FRACTION: f64 = 1.0;

/// Gear selection mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GearMode {
    /// The gearbox picks forward gears by itself.
    Auto,
    /// Fixed gear: -1 reverse, 0 neutral, 1.. = forward gear.
    Manual(i32),
}

/// Driver input for one step.
#[derive(Clone, Copy, Debug)]
pub struct Input {
    /// Throttle pedal, 0..1.
    pub throttle: f64,
    /// Brake pedal, 0..1.
    pub brake: f64,
    /// Steering, -1 (right) .. 1 (left).
    pub steer: f64,
    /// Handbrake, 0..1 (locks the rear wheels).
    pub handbrake: f64,
    /// Gear selection.
    pub gear: GearMode,
    /// Traction control. Cuts throttle when a driven wheel spins too much.
    pub traction_control: bool,
    /// Anti-lock brakes. Limits brake torque so a wheel does not lock.
    pub abs: bool,
    /// Stability control. Brakes one wheel when the car slides in a corner.
    pub stability_control: bool,
}

impl Default for Input {
    fn default() -> Self {
        Self {
            throttle: 0.0,
            brake: 0.0,
            steer: 0.0,
            handbrake: 0.0,
            gear: GearMode::Auto,
            traction_control: false,
            abs: false,
            stability_control: false,
        }
    }
}

impl Input {
    /// Input with only the given throttle and steer.
    pub fn driving(throttle: f64, steer: f64) -> Self {
        Self { throttle, steer, ..Default::default() }
    }

    /// Input with only the brake pressed.
    pub fn braking(brake: f64) -> Self {
        Self { brake, ..Default::default() }
    }
}

/// Static description of a car, built from clean specs.
#[derive(Clone, Debug)]
pub struct VehicleParams {
    /// Chassis and body properties.
    pub chassis: ChassisSpec,
    /// Suspension properties.
    pub suspension: SuspensionSpec,
    /// Steering properties.
    pub steering: SteeringSpec,
    /// Brake properties.
    pub brakes: BrakeSpec,
    /// Front axle tire.
    pub front_tire: TireSpec,
    /// Rear axle tire.
    pub rear_tire: TireSpec,
    /// Engine parameters.
    pub engine: EngineParams,
    /// Gearbox parameters.
    pub gearbox: GearboxParams,
    /// Driven wheels, in the order FL, FR, RL, RR.
    pub driven: [bool; 4],
    /// Wear rates and worn-part performance factors.
    pub wear: WearSpec,
}

impl Default for VehicleParams {
    fn default() -> Self {
        Self {
            chassis: ChassisSpec::default(),
            suspension: SuspensionSpec::default(),
            steering: SteeringSpec::default(),
            brakes: BrakeSpec::default(),
            front_tire: TireSpec::default(),
            rear_tire: TireSpec::default(),
            engine: EngineParams {
                idle_rpm: 900.0,
                redline_rpm: 6800.0,
                torque_curve: vec![
                    (1000.0, 220.0),
                    (2500.0, 320.0),
                    (4500.0, 350.0),
                    (6000.0, 310.0),
                    (6800.0, 250.0),
                ],
                inertia: 0.25,
                friction_torque: 18.0,
                idle_gain: 0.35,
            },
            gearbox: GearboxParams {
                gear_ratios: vec![3.2, 2.1, 1.45, 1.0, 0.8],
                reverse_ratio: -3.2,
                final_drive: 3.7,
                efficiency: 0.9,
                upshift_rpm: 6200.0,
                downshift_rpm: 2400.0,
                shift_time: 0.25,
                clutch_capacity: 550.0,
                launch_rpm: 2200.0,
                clutch_slip_scale: 5.0,
            },
            driven: [false, false, true, true],
            wear: WearSpec::default(),
        }
    }
}

impl VehicleParams {
    /// Tire spec for one wheel (0 = FL, 1 = FR, 2 = RL, 3 = RR).
    pub fn tire(&self, wheel: usize) -> &TireSpec {
        if wheel < 2 { &self.front_tire } else { &self.rear_tire }
    }

    /// Outer tire radius of one wheel, m.
    pub fn wheel_radius(&self, wheel: usize) -> f64 {
        self.tire(wheel).radius_m()
    }

    /// Wheel rotating inertia of one wheel, kg*m^2.
    pub fn wheel_inertia(&self, wheel: usize) -> f64 {
        self.tire(wheel).wheel_inertia()
    }

    /// Mean radius of the driven wheels, m. Uses all wheels if none is driven.
    pub fn driven_wheel_radius(&self) -> f64 {
        let mut sum = 0.0;
        let mut count = 0usize;
        for i in 0..4 {
            if self.driven[i] {
                sum += self.wheel_radius(i);
                count += 1;
            }
        }
        if count == 0 {
            0.5 * (self.front_tire.radius_m() + self.rear_tire.radius_m())
        } else {
            sum / count as f64
        }
    }

    /// Rolling resistance coefficient weighted by static axle load.
    pub fn rolling_resistance(&self) -> f64 {
        let bias = self.chassis.front_weight_bias;
        bias * self.front_tire.params().rolling_resistance
            + (1.0 - bias) * self.rear_tire.params().rolling_resistance
    }

    /// Nominal peak friction coefficient weighted by static axle load.
    pub fn peak_mu(&self) -> f64 {
        let bias = self.chassis.front_weight_bias;
        bias * self.front_tire.params().mu + (1.0 - bias) * self.rear_tire.params().mu
    }

    /// Camber of one wheel at the given compression, radians.
    /// Negative camber means the wheel top leans toward the car center.
    pub fn wheel_camber(&self, wheel: usize, compression: f64) -> f64 {
        let s = &self.suspension;
        if wheel < 2 {
            s.camber_front - s.camber_gain_front * compression
        } else {
            s.camber_rear - s.camber_gain_rear * compression
        }
    }

    /// Toe angle added to one wheel heading, radians.
    /// Positive toe is toe-in: both wheels point toward the car center.
    pub fn wheel_toe(&self, wheel: usize) -> f64 {
        let toe = if wheel < 2 { self.suspension.toe_front } else { self.suspension.toe_rear };
        if wheel == FL || wheel == RL {
            -toe
        } else {
            toe
        }
    }

    /// Front wheel steering angles (left, right) for a center steering angle.
    /// Blends from parallel steering (`ackermann = 0`) to full geometric
    /// Ackermann (`ackermann = 1`), where the inner wheel turns more.
    pub fn front_steer_angles(&self, center_angle: f64) -> (f64, f64) {
        if center_angle.abs() < 1e-12 {
            return (0.0, 0.0);
        }
        let c = &self.chassis;
        let tan_d = center_angle.tan();
        let k = (c.track_width * tan_d.abs() / (2.0 * c.wheelbase)).min(0.95);
        let inner = (tan_d / (1.0 - k)).atan();
        let outer = (tan_d / (1.0 + k)).atan();
        let (left_geom, right_geom) = if center_angle > 0.0 {
            (inner, outer)
        } else {
            (outer, inner)
        };
        let ack = self.steering.ackermann.clamp(0.0, 1.0);
        let blend = |geom: f64| center_angle + ack * (geom - center_angle);
        (blend(left_geom), blend(right_geom))
    }

    /// Hardpoint positions of the wheels in the body frame, relative to the center of gravity.
    pub fn wheel_positions(&self) -> [Vec3; 4] {
        let c = &self.chassis;
        let a = c.wheelbase * (1.0 - c.front_weight_bias);
        let b = c.wheelbase * c.front_weight_bias;
        let h = c.track_width * 0.5;
        let z = c.cg_drop;
        [
            Vec3::new(a, h, z),
            Vec3::new(a, -h, z),
            Vec3::new(-b, h, z),
            Vec3::new(-b, -h, z),
        ]
    }

    /// Static compression of one wheel at rest, m.
    pub fn static_compression(&self, wheel: usize) -> f64 {
        let c = &self.chassis;
        let s = &self.suspension;
        if wheel < 2 {
            c.mass * c.gravity * c.front_weight_bias * 0.5 / s.spring_front
        } else {
            c.mass * c.gravity * (1.0 - c.front_weight_bias) * 0.5 / s.spring_rear
        }
    }
}

/// State of one wheel.
#[derive(Clone, Copy, Debug, Default)]
pub struct WheelState {
    /// Wheel spin speed, rad/s (positive = rolling forward).
    pub spin: f64,
    /// Suspension compression, m.
    pub compression: f64,
    /// Vertical load on this wheel, N.
    pub load: f64,
    /// Longitudinal slip ratio.
    pub slip_ratio: f64,
    /// Slip angle, radians.
    pub slip_angle: f64,
    /// True when the wheel touches the ground.
    pub grounded: bool,
}

/// Telemetry snapshot returned after each call to [`Vehicle::step`].
#[derive(Clone, Copy, Debug, Default)]
pub struct Telemetry {
    pub time: f64,
    /// Signed forward speed, m/s.
    pub speed: f64,
    /// Forward speed, km/h.
    pub speed_kph: f64,
    pub rpm: f64,
    pub gear: i32,
    pub wheel_loads: [f64; 4],
    pub slip_ratios: [f64; 4],
    pub slip_angles: [f64; 4],
    /// Wheel spin speeds, rad/s.
    pub wheel_spin: [f64; 4],
    /// Grounded state of each wheel.
    pub grounded: [bool; 4],
    /// Longitudinal acceleration in the body frame, m/s^2 (gravity excluded).
    pub long_accel: f64,
    /// Lateral acceleration in the body frame, m/s^2 (positive = to the left).
    pub lat_accel: f64,
    /// Yaw rate, rad/s (positive = turning left).
    pub yaw_rate: f64,
    /// Roll angle, radians (positive = right side down).
    pub roll: f64,
    /// Pitch angle, radians (positive = nose up).
    pub pitch: f64,
    /// Tire condition per wheel, 1 = new (FL, FR, RL, RR).
    pub tire_conditions: [f64; 4],
    /// Brake condition per wheel, 1 = new (FL, FR, RL, RR).
    pub brake_conditions: [f64; 4],
    /// Engine condition, 1 = new.
    pub engine_condition: f64,
}

/// A simulated car.
#[derive(Clone, Debug)]
pub struct Vehicle {
    pub params: VehicleParams,
    pub drivetrain: Drivetrain,
    /// Center of gravity position in the world, m.
    pub pos: Vec3,
    /// Velocity in the world frame, m/s.
    pub vel: Vec3,
    /// Orientation, body frame to world frame.
    pub q: Quat,
    /// Angular velocity in the body frame, rad/s.
    pub omega: Vec3,
    pub wheels: [WheelState; 4],
    /// Current wear condition of tires, brakes and engine, 1 = new.
    pub conditions: PartConditions,
    pub time: f64,
    body_accel: Vec3,
}

impl Vehicle {
    /// Create a car at `(x, y, 0)` with the given yaw angle, resting on the ground.
    pub fn new(params: VehicleParams, x: f64, y: f64, yaw: f64) -> Self {
        let comp_f = params.static_compression(FL);
        let comp_r = params.static_compression(RL);
        let mean_radius = 0.5 * (params.front_tire.radius_m() + params.rear_tire.radius_m());
        let z = params.suspension.rest_length + mean_radius
            - 0.5 * (comp_f + comp_r)
            - params.chassis.cg_drop;
        let drivetrain = Drivetrain::new(params.engine.clone(), params.gearbox.clone());
        let mut wheels = [WheelState::default(); 4];
        for (i, w) in wheels.iter_mut().enumerate() {
            w.compression = params.static_compression(i);
            let c = &params.chassis;
            w.load = if i < 2 {
                c.mass * c.gravity * c.front_weight_bias * 0.5
            } else {
                c.mass * c.gravity * (1.0 - c.front_weight_bias) * 0.5
            };
            w.grounded = true;
        }
        Self {
            params,
            drivetrain,
            pos: Vec3::new(x, y, z),
            vel: Vec3::ZERO,
            q: Quat::from_yaw(yaw),
            omega: Vec3::ZERO,
            wheels,
            conditions: PartConditions::full(),
            time: 0.0,
            body_accel: Vec3::ZERO,
        }
    }

    /// Advance the car by `dt` seconds. The step is split into small substeps.
    pub fn step(&mut self, input: &Input, dt: f64) -> Telemetry {
        if dt > 0.0 {
            let n = (dt / MAX_SUBSTEP).ceil().max(1.0) as usize;
            let h = dt / n as f64;
            for _ in 0..n {
                self.substep(input, h);
            }
            self.time += dt;
        }
        self.telemetry()
    }

    /// Current telemetry without advancing the simulation.
    pub fn telemetry(&self) -> Telemetry {
        let fwd = self.q.rotate(Vec3::X);
        let speed = self.vel.dot(fwd);
        let right = self.q.rotate(-Vec3::Y);
        let mut t = Telemetry {
            time: self.time,
            speed,
            speed_kph: speed * 3.6,
            rpm: self.drivetrain.rpm(),
            gear: self.drivetrain.gear,
            long_accel: self.body_accel.x,
            lat_accel: self.body_accel.y,
            yaw_rate: self.omega.z,
            roll: right.z.clamp(-1.0, 1.0).asin(),
            pitch: fwd.z.clamp(-1.0, 1.0).asin(),
            tire_conditions: self.conditions.tires,
            brake_conditions: self.conditions.brakes,
            engine_condition: self.conditions.engine,
            ..Default::default()
        };
        for i in 0..4 {
            t.wheel_loads[i] = self.wheels[i].load;
            t.slip_ratios[i] = self.wheels[i].slip_ratio;
            t.slip_angles[i] = self.wheels[i].slip_angle;
            t.wheel_spin[i] = self.wheels[i].spin;
            t.grounded[i] = self.wheels[i].grounded;
        }
        t
    }

    fn substep(&mut self, input: &Input, h: f64) {
        let dt = h;
        let k_gravity = self.params.chassis.gravity;
        let up = self.q.rotate(Vec3::Z);
        let fwd = self.q.rotate(Vec3::X);
        let speed = self.vel.dot(fwd);

        // Speed-sensitive steering.
        let steer_angle = self.params.steering.max_angle * clamp(input.steer, -1.0, 1.0)
            / (1.0 + self.params.steering.speed_falloff * speed.abs());

        // Stability control: compare actual yaw rate with the yaw rate the
        // steering asks for (capped by tire grip). Brake one wheel to correct.
        let mut esc_wheel = 4usize;
        let mut esc_torque = 0.0;
        if input.stability_control && speed.abs() > ESC_MIN_SPEED {
            let v = speed.abs();
            let max_yaw = 0.9 * self.params.peak_mu() * self.params.chassis.gravity / v;
            let desired_yaw =
                (v * steer_angle.tan() / self.params.chassis.wheelbase).clamp(-max_yaw, max_yaw);
            let error = desired_yaw - self.omega.z;
            if error.abs() > ESC_YAW_ERROR_START {
                let amount = ((error.abs() - ESC_YAW_ERROR_START)
                    / (ESC_YAW_ERROR_FULL - ESC_YAW_ERROR_START))
                    .clamp(0.0, 1.0);
                // Oversteer: brake the front wheel opposite the slide.
                // Understeer: brake the rear wheel on the steering side.
                let oversteer = self.omega.z.abs() > desired_yaw.abs();
                let left = error > 0.0;
                esc_wheel = match (oversteer, left) {
                    (true, true) => FL,
                    (true, false) => FR,
                    (false, true) => RL,
                    (false, false) => RR,
                };
                let full = if esc_wheel < 2 {
                    self.params.brakes.torque_front
                } else {
                    self.params.brakes.torque_rear
                };
                esc_torque = amount * full * ESC_BRAKE_FRACTION;
            }
        }

        // Traction control: cut throttle when a driven wheel spins too much.
        let mut ctrl = *input;
        if input.traction_control && input.throttle > 0.0 {
            let mut max_slip = f64::NEG_INFINITY;
            for i in 0..4 {
                if self.params.driven[i] && self.wheels[i].grounded {
                    max_slip = max_slip.max(self.wheels[i].slip_ratio);
                }
            }
            if max_slip > TC_SLIP_START {
                let cut = ((max_slip - TC_SLIP_START) / (TC_SLIP_FULL - TC_SLIP_START))
                    .clamp(0.0, 1.0);
                ctrl.throttle = input.throttle * (1.0 - cut);
            }
        }

        // Drivetrain.
        let mut driven_count = 0usize;
        let mut driven_omega_sum = 0.0;
        for i in 0..4 {
            if self.params.driven[i] {
                driven_count += 1;
                driven_omega_sum += self.wheels[i].spin;
            }
        }
        let driven_omega = if driven_count > 0 { driven_omega_sum / driven_count as f64 } else { 0.0 };
        let n_driven = driven_count.max(1) as f64;
        let mut drive: DrivetrainOutput = self.drivetrain.step(&ctrl, driven_omega, speed, dt);

        let p = &self.params;
        let conditions = self.conditions;
        drive.drive_torque *= p.wear.engine_torque(conditions.engine);
        let mut force = Vec3::new(0.0, 0.0, -p.chassis.mass * k_gravity);
        let mut torque = Vec3::ZERO;
        let omega_world = self.q.rotate(self.omega);
        let positions = p.wheel_positions();
        let brake_input = clamp(input.brake, 0.0, 1.0);
        let handbrake_input = clamp(input.handbrake, 0.0, 1.0);
        let mut r_c_all = [Vec3::ZERO; 4];
        let mut grounded_all = [false; 4];
        let mut comp_all = [0.0; 4];
        let mut fz_all = [0.0; 4];

        // Pass 1: spring, damper and bump stop at each wheel.
        for i in 0..4 {
            let is_front = i < 2;
            let tire_spec = p.tire(i);
            let radius = tire_spec.radius_m();
            let r_hp = self.q.rotate(positions[i]);
            let hp_world = self.pos + r_hp;
            let spring = if is_front { p.suspension.spring_front } else { p.suspension.spring_rear };
            let damper = if is_front { p.suspension.damper_front } else { p.suspension.damper_rear };

            let dist = if up.z > 0.2 { hp_world.z / up.z } else { f64::INFINITY };
            let raw_comp = p.suspension.rest_length + radius - dist;
            let grounded = raw_comp > 0.0 && dist.is_finite();
            let comp = clamp(raw_comp, 0.0, p.suspension.max_travel);

            let mut fz = 0.0;
            if grounded {
                // Compression rate: positive while the suspension compresses.
                let v_hp = self.vel + omega_world.cross(r_hp);
                let rate = -v_hp.dot(up);
                let bump = p.suspension.bump_stop_force(i, raw_comp);
                fz = (spring * comp + bump + damper * rate).clamp(0.0, p.suspension.max_force);
            }

            // Contact point below the hardpoint.
            let wheel_bottom = (p.suspension.rest_length + radius).min(dist);
            r_c_all[i] = r_hp - up * wheel_bottom;
            grounded_all[i] = grounded;
            comp_all[i] = comp;
            fz_all[i] = fz;
        }

        // Anti-roll bars: move load across an axle when the two sides differ.
        for axle in 0..2 {
            let l = axle * 2;
            let r = l + 1;
            if grounded_all[l] && grounded_all[r] {
                let rate = if axle == 0 {
                    p.suspension.anti_roll_front
                } else {
                    p.suspension.anti_roll_rear
                };
                let transfer = rate * (comp_all[l] - comp_all[r]);
                fz_all[l] = (fz_all[l] + transfer).clamp(0.0, p.suspension.max_force);
                fz_all[r] = (fz_all[r] - transfer).clamp(0.0, p.suspension.max_force);
            }
        }

        // Pass 2: tire and wheel forces.
        let (steer_left, steer_right) = p.front_steer_angles(steer_angle);
        let mut tire_wear = [0.0; 4];
        let mut brake_wear = [0.0; 4];
        for i in 0..4 {
            let driven = p.driven[i];
            let is_front = i < 2;
            let tire_spec = p.tire(i);
            let mut tire = tire_spec.params();
            let grip = p.wear.tire_grip(conditions.tires[i]);
            tire.mu *= grip;
            tire.camber_stiffness *= grip;
            let radius = tire_spec.radius_m();
            let wheel_inertia = tire_spec.wheel_inertia();
            let r_c = r_c_all[i];
            let grounded = grounded_all[i];
            let comp = comp_all[i];
            let fz = fz_all[i];

            let delta = if is_front {
                if i == FL {
                    steer_left
                } else {
                    steer_right
                }
            } else {
                0.0
            } + p.wheel_toe(i);
            let (sd, cd) = delta.sin_cos();
            let h_w = self.q.rotate(Vec3::new(cd, sd, 0.0));
            let l_w = self.q.rotate(Vec3::new(-sd, cd, 0.0));
            let v_c = self.vel + omega_world.cross(r_c);
            let v_long = v_c.dot(h_w);
            let v_lat = v_c.dot(l_w);

            // Camber is positive toward +l_w. Body lean tilts both wheels the
            // same way. Static camber is negative inward, so the right side
            // flips sign when mapped into the +l_w frame.
            let body_lean = -l_w.dot(Vec3::new(0.0, 0.0, 1.0)).clamp(-1.0, 1.0).asin();
            let side = if i == FL || i == RL { 1.0 } else { -1.0 };
            let camber = body_lean + side * p.wheel_camber(i, comp);

            let mut tf = TireForce::default();
            let mut slip_ratio = 0.0;
            let mut slip_angle = 0.0;
            let mut spin = self.wheels[i].spin;
            let brake_scale = p.wear.brake_torque(conditions.brakes[i]);
            let pedal_torque = brake_input
                * if is_front { p.brakes.torque_front } else { p.brakes.torque_rear }
                * brake_scale
                + if i == esc_wheel { esc_torque * brake_scale } else { 0.0 };
            let handbrake_torque = if is_front {
                0.0
            } else {
                handbrake_input * p.brakes.handbrake_torque_rear * brake_scale
            };
            let t_drive = if driven { drive.drive_torque / n_driven } else { 0.0 };
            let mut applied_brake = 0.0;

            if grounded {
                let v_ref = v_long.abs().max(1.0);
                slip_angle = v_lat.atan2(v_long.abs().max(0.5));
                slip_ratio = (spin * radius - v_long) / v_ref;
                tf = tire.combined_force_camber(slip_ratio, slip_angle, camber, fz);
                tf.fx -= tire.rolling_resistance * fz * clamp(v_long, -1.0, 1.0);

                // Effective wheel inertia, with the engine reflected through the gearbox.
                let mut i_eff = wheel_inertia;
                if driven && drive.ratio.abs() > 0.0 && drive.clutch_engagement > 0.0 {
                    i_eff += p.engine.inertia * drive.ratio * drive.ratio / n_driven * drive.clutch_engagement;
                }

                let t_net = t_drive - tf.fx * radius;
                // Implicit wheel step: treat the tire force as linear near the
                // current slip. This keeps the wheel stable at low speed.
                let stiffness = tire.effective_mu(fz) * fz * tire.c_long * tire.b_long / v_ref;
                let denom = 1.0 + dt * radius * radius * stiffness / i_eff;
                let spin_new = spin + dt * t_net / i_eff / denom;
                let mut locked = false;
                let mut brake_torque = pedal_torque + handbrake_torque;
                if input.abs && pedal_torque > 0.0 && v_long.abs() > ABS_MIN_SPEED {
                    // ABS limits the pedal brake so the wheel keeps rolling near
                    // ABS_ROLL_RATIO × road speed. The handbrake is not controlled.
                    let target_spin = ABS_ROLL_RATIO * v_long / radius;
                    let room = (spin_new - target_spin) * v_long.signum();
                    let pedal = if room <= 0.0 {
                        0.0
                    } else {
                        pedal_torque.min(room * i_eff / dt)
                    };
                    brake_torque = pedal + handbrake_torque;
                }
                applied_brake = brake_torque;
                if brake_torque > 0.0 {
                    let dw = brake_torque * dt / i_eff;
                    if spin_new.abs() <= dw {
                        spin = 0.0;
                        locked = true;
                    } else {
                        spin = spin_new - spin_new.signum() * dw;
                    }
                } else {
                    spin = spin_new;
                }

                if locked {
                    // A locked wheel slides: full slip in the direction of travel.
                    slip_ratio = clamp(-v_long / v_ref, -1.0, 1.0);
                    tf = tire.combined_force_camber(slip_ratio, slip_angle, camber, fz);
                    tf.fx -= 0.5 * tire.rolling_resistance * fz * clamp(v_long, -1.0, 1.0);
                }
            } else {
                // Airborne wheel: free spin, brakes still act.
                let spin_new = spin + dt * t_drive / wheel_inertia;
                let dw = (pedal_torque + handbrake_torque) * dt / wheel_inertia;
                spin = if spin_new.abs() <= dw { 0.0 } else { spin_new - spin_new.signum() * dw };
            }
            spin = clamp(spin, -1500.0, 1500.0);

            if grounded {
                let roll = v_long.abs();
                let slip_speed = (spin * radius - v_long).abs() + v_lat.abs();
                tire_wear[i] = dt
                    * (p.wear.tire_roll_wear * roll + p.wear.tire_slip_wear * slip_speed);
                let brake_power = applied_brake * roll / radius;
                brake_wear[i] = dt * p.wear.brake_wear_per_joule * brake_power;
            }

            self.wheels[i] = WheelState { spin, compression: comp, load: fz, slip_ratio, slip_angle, grounded };

            if grounded {
                let f_world = up * fz + h_w * tf.fx + l_w * tf.fy;
                force += f_world;
                torque += self.q.unrotate(r_c.cross(f_world));
            }
        }

        // Wear from this step: tire travel and slip, brake work, engine load.
        for i in 0..4 {
            self.conditions.wear_tire(i, tire_wear[i]);
            self.conditions.wear_brake(i, brake_wear[i]);
        }
        let rpm_frac =
            (self.drivetrain.rpm() / self.drivetrain.engine.redline_rpm).clamp(0.0, 1.2);
        let engine_wear = p.wear.engine_wear_per_second
            * dt
            * clamp(ctrl.throttle, 0.0, 1.0)
            * rpm_frac
            * rpm_frac;
        self.conditions.wear_engine(engine_wear);

        // Aerodynamics: drag and downforce.
        let speed3 = self.vel.length();
        if speed3 > 1e-6 {
            force -= self.vel * (0.5 * p.chassis.air_density * p.chassis.drag_area * speed3);
        }
        let vh2 = self.vel.x * self.vel.x + self.vel.y * self.vel.y;
        force -= up * (0.5 * p.chassis.air_density * p.chassis.downforce_area * vh2);

        // Integrate the rigid body.
        let accel = force * (1.0 / p.chassis.mass);
        self.vel += accel * dt;
        self.pos += self.vel * dt;

        let inertia = p.chassis.inertia;
        let iw = Vec3::new(inertia.x * self.omega.x, inertia.y * self.omega.y, inertia.z * self.omega.z);
        let gyro = self.omega.cross(iw);
        let dw = Vec3::new(
            (torque.x - gyro.x) / inertia.x,
            (torque.y - gyro.y) / inertia.y,
            (torque.z - gyro.z) / inertia.z,
        );
        self.omega += dw * dt;

        let wq = Quat { w: 0.0, x: self.omega.x, y: self.omega.y, z: self.omega.z };
        let dq = self.q.mul(wq);
        self.q = Quat {
            w: self.q.w + 0.5 * dt * dq.w,
            x: self.q.x + 0.5 * dt * dq.x,
            y: self.q.y + 0.5 * dt * dq.y,
            z: self.q.z + 0.5 * dt * dq.z,
        }
        .normalized();

        // Proper acceleration (gravity removed) in the body frame, for telemetry.
        self.body_accel =
            self.q.unrotate(force * (1.0 / p.chassis.mass) + Vec3::new(0.0, 0.0, k_gravity));
    }
}
