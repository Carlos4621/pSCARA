use super::*;

fn assert_close(actual: f64, expected: f64) {
    let tolerance = 1e-12 * expected.abs().max(1.0);
    assert!(
        (actual - expected).abs() <= tolerance,
        "actual={actual}, expected={expected}"
    );
}

#[test]
fn four_motor_turns_are_one_joint_and_encoder_turn() {
    let scale = JointFeedbackScale::new(4.0).unwrap();

    assert_eq!(scale.microsteps_per_joint_revolution(), 12_800.0);
    assert_eq!(scale.counts_per_microstep(), 1.28);
    assert_eq!(scale.counts_for_microsteps(12_800.0), 16_384.0);
    assert_eq!(scale.microsteps_for_counts(16_384.0), 12_800.0);
    assert_eq!(scale.motor_degrees_for_microsteps(12_800.0), 1_440.0);
    assert_eq!(scale.joint_degrees_for_counts(16_384.0), 360.0);
    assert_close(scale.joint_radians_for_microsteps(12_800.0), TAU);
}

#[test]
fn converts_each_bench_displacement_and_its_inverse() {
    let scale = JointFeedbackScale::new(4.0).unwrap();

    for (microsteps, counts, motor_degrees, joint_degrees) in [
        (-800.0, -1024.0, -90.0, -22.5),
        (-400.0, -512.0, -45.0, -11.25),
        (-1.0, -1.28, -0.1125, -0.028125),
        (0.0, 0.0, 0.0, 0.0),
        (1.0, 1.28, 0.1125, 0.028125),
        (400.0, 512.0, 45.0, 11.25),
        (800.0, 1024.0, 90.0, 22.5),
    ] {
        let joint_radians = scale.joint_radians_for_microsteps(microsteps);
        assert_close(scale.counts_for_microsteps(microsteps), counts);
        assert_close(scale.microsteps_for_counts(counts), microsteps);
        assert_close(
            scale.motor_degrees_for_microsteps(microsteps),
            motor_degrees,
        );
        assert_close(scale.joint_degrees_for_counts(counts), joint_degrees);
        assert_close(joint_radians.to_degrees(), joint_degrees);
        assert_close(
            joint_radians * scale.microsteps_per_joint_radian(),
            microsteps,
        );
    }
}

#[test]
fn measured_counts_convert_back_to_fractional_equivalent_microsteps() {
    let scale = JointFeedbackScale::new(4.0).unwrap();

    for counts in [
        -16_385.0, -930.0, -116.0, -1.0, 0.0, 1.0, 116.0, 930.0, 16_385.0,
    ] {
        assert_close(
            scale.counts_for_microsteps(scale.microsteps_for_counts(counts)),
            counts,
        );
    }
    assert_close(scale.microsteps_for_counts(116.0), 90.625);
    assert_close(scale.joint_degrees_for_counts(116.0), 2.548828125);
}

#[test]
fn each_joint_uses_its_own_reduction_and_motor_angle_keeps_its_units() {
    let first = JointFeedbackScale::new(2.0).unwrap();
    let second = JointFeedbackScale::new(5.0).unwrap();

    assert_eq!(first.microsteps_per_joint_revolution(), 6_400.0);
    assert_eq!(second.microsteps_per_joint_revolution(), 16_000.0);
    assert_close(first.counts_for_microsteps(400.0), 1024.0);
    assert_close(second.counts_for_microsteps(-400.0), -409.6);
    assert_close(first.microsteps_for_counts(1024.0), 400.0);
    assert_close(second.microsteps_for_counts(-409.6), -400.0);
    assert_close(first.joint_radians_for_microsteps(400.0).to_degrees(), 22.5);
    assert_close(
        second.joint_radians_for_microsteps(-400.0).to_degrees(),
        -9.0,
    );
    assert_eq!(first.motor_degrees_for_microsteps(400.0), 45.0);
    assert_eq!(second.motor_degrees_for_microsteps(-400.0), -45.0);
}

#[test]
fn rejects_nonphysical_ratios_and_unrepresentable_scales() {
    for invalid in [
        -1.0,
        -0.0,
        0.0,
        f64::NAN,
        f64::NEG_INFINITY,
        f64::INFINITY,
        f64::from_bits(1),
        f64::MAX,
    ] {
        assert!(JointFeedbackScale::new(invalid).is_none(), "{invalid}");
    }
    assert!(JointFeedbackScale::new(0.5).is_some());
}
