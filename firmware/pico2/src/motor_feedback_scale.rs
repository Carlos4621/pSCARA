//! Conversiones nominales del banco con el encoder en el eje articular.

use core::f64::consts::TAU;

use as5048a::registers::COUNTS_PER_REVOLUTION;

pub(crate) const FULL_STEPS_PER_MOTOR_REVOLUTION: u16 = 200;
pub(crate) const NOMINAL_MICROSTEPS_PER_FULL_STEP: u16 = 16;
const MICROSTEPS_PER_MOTOR_REVOLUTION: f64 =
    FULL_STEPS_PER_MOTOR_REVOLUTION as f64 * NOMINAL_MICROSTEPS_PER_FULL_STEP as f64;

#[derive(Clone, Copy)]
pub(crate) struct JointFeedbackScale {
    motor_turns_per_joint_turn: f64,
}

impl JointFeedbackScale {
    /// La relación es el número de vueltas del motor por vuelta de la articulación.
    pub(crate) fn new(motor_turns_per_joint_turn: f64) -> Option<Self> {
        let scale = Self {
            motor_turns_per_joint_turn,
        };
        (motor_turns_per_joint_turn > 0.0
            && scale.microsteps_per_joint_radian().is_normal()
            && scale.counts_per_microstep().is_normal())
        .then_some(scale)
    }

    pub(crate) fn microsteps_per_joint_revolution(self) -> f64 {
        MICROSTEPS_PER_MOTOR_REVOLUTION * self.motor_turns_per_joint_turn
    }

    pub(crate) fn microsteps_per_joint_radian(self) -> f64 {
        self.microsteps_per_joint_revolution() / TAU
    }

    pub(crate) fn counts_per_microstep(self) -> f64 {
        f64::from(COUNTS_PER_REVOLUTION) / self.microsteps_per_joint_revolution()
    }

    pub(crate) fn counts_for_microsteps(self, microsteps: f64) -> f64 {
        microsteps * self.counts_per_microstep()
    }

    pub(crate) fn microsteps_for_counts(self, counts: f64) -> f64 {
        counts / self.counts_per_microstep()
    }

    pub(crate) fn joint_radians_for_microsteps(self, microsteps: f64) -> f64 {
        // Es la inversa de la escala que recibe JointToStepsConverter.
        microsteps / self.microsteps_per_joint_radian()
    }

    pub(crate) fn joint_degrees_for_counts(self, counts: f64) -> f64 {
        360.0 * (counts / f64::from(COUNTS_PER_REVOLUTION))
    }

    pub(crate) fn motor_degrees_for_microsteps(self, microsteps: f64) -> f64 {
        360.0 * (microsteps / MICROSTEPS_PER_MOTOR_REVOLUTION)
    }
}

#[cfg(test)]
#[path = "../tests/motor_feedback_scale.rs"]
mod tests;
