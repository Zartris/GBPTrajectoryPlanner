//! Post-GBP dynamic constraints.
//!
//! These are NOT part of the factor graph. GBP solves for trajectory positions,
//! and we extract a raw velocity from (s1 - s0) / dt. This module applies
//! physical feasibility constraints (accel, jerk, speed limits) AFTER the GBP
//! solution, ensuring the robot can physically follow the planned trajectory.
//!
//! In the future, these constraints could be integrated into the factor graph
//! as higher-order dynamics factors with state [s, v, a] instead of just [s].
//! For now, post-processing is simpler and gives correct behavior.

/// Physical dynamic constraints for velocity smoothing.
/// Applied after GBP extracts raw velocity from the factor graph.
#[derive(Clone, Debug)]
pub struct DynamicConstraints {
    /// Maximum acceleration (m/s²)
    pub max_accel: f32,
    /// Maximum jerk — rate of acceleration change (m/s³)
    pub max_jerk: f32,
    /// Maximum speed (m/s) — typically from edge.speed.max
    ///
    /// This is the configured hardware cap.
    pub max_speed: f32,
    /// Minimum allowed velocity (slightly negative allows creep-back).
    pub v_min: f32,

    // Internal state
    last_velocity: f32,
    last_accel: f32,
    edge_speed_limit: f32,
}

impl DynamicConstraints {
    pub fn new(max_accel: f32, max_jerk: f32, max_speed: f32, v_min: f32) -> Self {
        Self {
            max_accel,
            max_jerk,
            max_speed,
            v_min,
            last_velocity: 0.0,
            last_accel: 0.0,
            edge_speed_limit: f32::MAX,
        }
    }

    /// Apply the current edge's speed limit in addition to the hardware cap.
    pub fn set_edge_speed_limit(&mut self, edge_speed_limit: f32) {
        self.edge_speed_limit = edge_speed_limit;
    }

    /// Maximum commandable speed after applying both speed limits.
    pub fn effective_max_speed(&self) -> f32 {
        self.max_speed.min(self.edge_speed_limit)
    }

    /// Apply jerk, acceleration, and speed limits to the raw GBP velocity.
    ///
    /// `raw_velocity`: the velocity extracted from the GBP factor graph (s1 - s0) / dt
    /// `dt`: time since last call (typically 0.02s for 50 Hz)
    ///
    /// Returns the constrained velocity that the robot should actually command.
    pub fn apply(&mut self, raw_velocity: f32, dt: f32) -> f32 {
        if dt <= 0.0 {
            return self.last_velocity;
        }

        // Desired acceleration to reach raw_velocity
        let desired_accel = (raw_velocity - self.last_velocity) / dt;

        // Jerk limit: clamp rate of acceleration change
        let jerk = (desired_accel - self.last_accel) / dt;
        let clamped_jerk = jerk.clamp(-self.max_jerk, self.max_jerk);
        let accel = self.last_accel + clamped_jerk * dt;

        // Acceleration limit
        let clamped_accel = accel.clamp(-self.max_accel, self.max_accel);

        // Integrate to velocity, clamp to [v_min, max_speed].
        // v_min allows slow reverse creep for merge overshoot recovery.
        let v_min = self.v_min;
        let velocity = (self.last_velocity + clamped_accel * dt).clamp(v_min, self.effective_max_speed());

        self.last_accel = clamped_accel;
        self.last_velocity = velocity;

        velocity
    }

    /// Current velocity (for diagnostics).
    pub fn velocity(&self) -> f32 { self.last_velocity }

    /// Current acceleration (for diagnostics).
    pub fn accel(&self) -> f32 { self.last_accel }

    /// Reset state (e.g. on trajectory change).
    pub fn reset(&mut self) {
        self.last_velocity = 0.0;
        self.last_accel = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn respects_max_speed() {
        let mut dc = DynamicConstraints::new(10.0, 100.0, 2.5, -0.3);
        // With high accel/jerk limits, should reach max_speed quickly
        for _ in 0..200 {
            dc.apply(10.0, 0.02); // request way above max
        }
        assert!((dc.velocity() - 2.5).abs() < 0.01, "v={}", dc.velocity());
    }

    #[test]
    fn respects_accel_limit() {
        let mut dc = DynamicConstraints::new(2.5, 1000.0, 10.0, -0.3);
        // With high jerk but limited accel, velocity should increase by at most 2.5 * dt per step
        let v = dc.apply(10.0, 0.02);
        assert!(v <= 2.5 * 0.02 + 0.001, "v={} expected <= {}", v, 2.5 * 0.02);
    }

    #[test]
    fn smooth_ramp_up() {
        let mut dc = DynamicConstraints::new(2.5, 5.0, 2.5, -0.3);
        let mut velocities = [0.0f32; 10];
        for velocity in velocities.iter_mut() {
            *velocity = dc.apply(2.5, 0.02);
        }
        // Each velocity should be >= previous (monotone ramp-up to target)
        for i in 1..10 {
            assert!(velocities[i] >= velocities[i-1] - 0.001,
                "v[{}]={} < v[{}]={}", i, velocities[i], i-1, velocities[i-1]);
        }
    }

    #[test]
    fn zero_velocity_stays_zero() {
        let mut dc = DynamicConstraints::new(2.5, 5.0, 2.5, -0.3);
        let v = dc.apply(0.0, 0.02);
        assert!(v.abs() < 0.001);
    }
}
