//! Drivetrain: engine torque curve, clutch, gearbox and automatic shifting.

use crate::math::{clamp, smoothstep};
use crate::vehicle::{GearMode, Input};

const TAU: f64 = std::f64::consts::TAU;

/// Engine parameters.
#[derive(Clone, Debug)]
pub struct EngineParams {
    /// Idle speed, rpm.
    pub idle_rpm: f64,
    /// Rev limiter speed, rpm.
    pub redline_rpm: f64,
    /// Torque curve as (rpm, torque Nm) points, sorted by rpm.
    pub torque_curve: Vec<(f64, f64)>,
    /// Rotating inertia of engine and flywheel, kg*m^2.
    pub inertia: f64,
    /// Friction torque at zero throttle and idle speed, Nm.
    pub friction_torque: f64,
    /// Idle governor gain, Nm per rpm below idle.
    pub idle_gain: f64,
}

impl EngineParams {
    /// Full-throttle torque from the curve, linear between points.
    pub fn peak_torque_at_rpm(&self, rpm: f64) -> f64 {
        let pts = &self.torque_curve;
        if pts.is_empty() {
            return 0.0;
        }
        if rpm <= pts[0].0 {
            return pts[0].1;
        }
        for w in pts.windows(2) {
            let (r0, t0) = w[0];
            let (r1, t1) = w[1];
            if rpm <= r1 {
                return t0 + (t1 - t0) * (rpm - r0) / (r1 - r0);
            }
        }
        pts[pts.len() - 1].1
    }

    /// Engine torque for a throttle position in `[0, 1]`.
    pub fn torque(&self, rpm: f64, throttle: f64) -> f64 {
        let throttle = clamp(throttle, 0.0, 1.0);
        let mut t = self.peak_torque_at_rpm(rpm) * throttle;
        // Engine braking when the throttle is closed.
        t -= self.friction_torque * (1.0 - throttle) * clamp(rpm / self.idle_rpm, 0.0, 1.5);
        // Idle governor: adds torque only below idle speed.
        if rpm < self.idle_rpm {
            t += (self.idle_rpm - rpm) * self.idle_gain;
        }
        // Rev limiter: cut torque above redline.
        if rpm > self.redline_rpm {
            t = t.min(-10.0);
        }
        t
    }
}

/// Clutch, gearbox and differential parameters.
#[derive(Clone, Debug)]
pub struct GearboxParams {
    /// Forward gear ratios, first to last.
    pub gear_ratios: Vec<f64>,
    /// Reverse gear ratio (negative).
    pub reverse_ratio: f64,
    /// Final drive ratio.
    pub final_drive: f64,
    /// Drivetrain efficiency, 0..1.
    pub efficiency: f64,
    /// Automatic upshift speed, rpm.
    pub upshift_rpm: f64,
    /// Automatic downshift speed, rpm.
    pub downshift_rpm: f64,
    /// Time the clutch is open during a shift, seconds.
    pub shift_time: f64,
    /// Maximum clutch torque, Nm.
    pub clutch_capacity: f64,
    /// Engine speed where the clutch is fully engaged, rpm.
    pub launch_rpm: f64,
    /// Speed difference that saturates the clutch, rad/s.
    pub clutch_slip_scale: f64,
}

/// Result of one drivetrain step.
#[derive(Clone, Copy, Debug, Default)]
pub struct DrivetrainOutput {
    /// Total torque at the driven wheels, Nm.
    pub drive_torque: f64,
    /// Current gear ratio including final drive (0 in neutral).
    pub ratio: f64,
    /// Clutch engagement, 0..1.
    pub clutch_engagement: f64,
    /// True while the gearbox changes gear.
    pub shifting: bool,
}

/// Engine and gearbox state.
#[derive(Clone, Debug)]
pub struct Drivetrain {
    pub engine: EngineParams,
    pub gearbox: GearboxParams,
    /// Engine speed, rad/s.
    pub engine_omega: f64,
    /// 0 = neutral, 1.. = forward gears, -1 = reverse.
    pub gear: i32,
    /// Remaining shift time, seconds.
    pub shift_timer: f64,
}

impl Drivetrain {
    pub fn new(engine: EngineParams, gearbox: GearboxParams) -> Self {
        let engine_omega = engine.idle_rpm * TAU / 60.0;
        Self { engine, gearbox, engine_omega, gear: 1, shift_timer: 0.0 }
    }

    /// Engine speed in rpm.
    pub fn rpm(&self) -> f64 {
        self.engine_omega * 60.0 / TAU
    }

    /// Number of forward gears.
    pub fn forward_gears(&self) -> i32 {
        self.gearbox.gear_ratios.len() as i32
    }

    /// Total gear ratio for the current gear (0 in neutral).
    pub fn total_ratio(&self) -> f64 {
        let g = &self.gearbox;
        if self.gear == 0 {
            0.0
        } else if self.gear < 0 {
            g.reverse_ratio * g.final_drive
        } else {
            g.gear_ratios[(self.gear - 1) as usize] * g.final_drive
        }
    }

    /// Advance the drivetrain by `dt` seconds.
    ///
    /// * `wheel_omega` - mean spin speed of the driven wheels, rad/s.
    /// * `speed`       - signed forward speed of the car, m/s.
    pub fn step(&mut self, input: &Input, wheel_omega: f64, speed: f64, dt: f64) -> DrivetrainOutput {
        let g = self.gearbox.clone();
        let top = g.gear_ratios.len() as i32;

        match input.gear {
            GearMode::Manual(target) => {
                let target = clamp(target as f64, -1.0, top as f64) as i32;
                if target != self.gear {
                    self.gear = target;
                    self.shift_timer = g.shift_time;
                }
            }
            GearMode::Auto => {
                if self.gear < 0 && input.throttle > 0.1 && speed > -0.5 {
                    self.gear = 1;
                    self.shift_timer = g.shift_time;
                } else if self.gear == 0 {
                    self.gear = 1;
                    self.shift_timer = g.shift_time;
                } else if self.gear > 0 && self.shift_timer <= 0.0 {
                    let ratio = g.gear_ratios[(self.gear - 1) as usize] * g.final_drive;
                    let wheel_rpm = wheel_omega * ratio * 60.0 / TAU;
                    if wheel_rpm > g.upshift_rpm && self.gear < top {
                        self.gear += 1;
                        self.shift_timer = g.shift_time;
                    } else if wheel_rpm < g.downshift_rpm && self.gear > 1 {
                        self.gear -= 1;
                        self.shift_timer = g.shift_time * 0.5;
                    }
                }
            }
        }

        if self.shift_timer > 0.0 {
            self.shift_timer = (self.shift_timer - dt).max(0.0);
        }
        let shifting = self.shift_timer > 0.0;
        let ratio = self.total_ratio();
        let rpm = self.rpm();

        let engagement = if shifting || self.gear == 0 {
            0.0
        } else {
            smoothstep(self.engine.idle_rpm * 1.02, g.launch_rpm, rpm)
        };
        let capacity = g.clutch_capacity * engagement;
        let omega_in = wheel_omega * ratio;
        let clutch_torque = if engagement > 0.0 {
            capacity * ((self.engine_omega - omega_in) / g.clutch_slip_scale).tanh()
        } else {
            0.0
        };

        let engine_torque = self.engine.torque(rpm, input.throttle);
        self.engine_omega = (self.engine_omega + dt * (engine_torque - clutch_torque) / self.engine.inertia).max(0.0);

        let drive_torque = if shifting { 0.0 } else { clutch_torque * ratio * g.efficiency };

        DrivetrainOutput { drive_torque, ratio: if shifting { 0.0 } else { ratio }, clutch_engagement: if shifting { 0.0 } else { engagement }, shifting }
    }
}
