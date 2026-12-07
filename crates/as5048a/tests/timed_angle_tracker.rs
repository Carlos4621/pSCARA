use core::f64::consts::{FRAC_PI_2, PI, TAU};

use as5048a::{
    AngleTrackingConfig, AngleTrackingError, TimedAngleTracker, TimedAngleTrackingError,
    TrackingState,
};

use TimedAngleTrackingError::{
    Angle, InvalidConfiguration, NonMonotonicTimestamp, SampleIntervalExceeded, TrackingLost,
};

fn new_tracker(initial_raw: u16, timestamp_us: u64, max_interval_us: u64) -> TimedAngleTracker {
    let config = AngleTrackingConfig::new(max_interval_us).unwrap();
    TimedAngleTracker::new(initial_raw, timestamp_us, config).unwrap()
}

const fn tracking_snapshot(tracker: &TimedAngleTracker) -> (TrackingState, bool, u64) {
    (
        tracker.state(),
        tracker.is_tracking(),
        tracker.last_timestamp_us(),
    )
}

fn assert_tracking(tracker: &TimedAngleTracker, timestamp_us: u64, counts: i64) {
    assert_eq!(
        tracking_snapshot(tracker),
        (TrackingState::Tracking, true, timestamp_us)
    );
    assert_eq!(tracker.accumulated_counts(), Ok(counts));
}

fn assert_lost(tracker: &TimedAngleTracker, last_timestamp_us: u64) {
    assert_eq!(
        tracking_snapshot(tracker),
        (TrackingState::Lost, false, last_timestamp_us)
    );
    assert_eq!(tracker.accumulated_counts(), Err(TrackingLost));
    assert_eq!(tracker.radians(), Err(TrackingLost));
    assert_eq!(tracker.degrees(), Err(TrackingLost));
}

#[test]
fn explicit_interval_must_be_positive_and_accepts_u64_max() {
    assert_eq!(
        AngleTrackingConfig::new(0).unwrap_err(),
        InvalidConfiguration
    );
    for interval in [1, 50_000, u64::MAX] {
        assert_eq!(
            AngleTrackingConfig::new(interval)
                .unwrap()
                .max_sample_interval_us(),
            interval
        );
    }
}

#[test]
fn velocity_must_be_finite_and_strictly_positive() {
    for velocity in [
        f64::NEG_INFINITY,
        -f64::MAX,
        -1.0,
        -f64::from_bits(1),
        -0.0,
        0.0,
        f64::INFINITY,
        f64::NAN,
    ] {
        assert_eq!(
            AngleTrackingConfig::from_max_angular_velocity(velocity, 0.5).unwrap_err(),
            InvalidConfiguration,
            "velocity={velocity:?}"
        );
    }
}

#[test]
fn safety_factor_must_be_strictly_between_zero_and_one() {
    for factor in [
        f64::NEG_INFINITY,
        -1.0,
        -f64::from_bits(1),
        -0.0,
        0.0,
        1.0,
        1.5,
        f64::INFINITY,
        f64::NAN,
    ] {
        assert_eq!(
            AngleTrackingConfig::from_max_angular_velocity(PI, factor).unwrap_err(),
            InvalidConfiguration,
            "factor={factor:?}"
        );
    }

    let just_below_one = f64::from_bits(1.0f64.to_bits() - 1);
    assert!(AngleTrackingConfig::from_max_angular_velocity(PI, just_below_one).is_ok());
}

#[test]
fn velocity_config_matches_the_conservative_rpm_examples() {
    let cases = [
        (60.0, 250_000),
        (120.0, 125_000),
        (300.0, 50_000),
        (600.0, 25_000),
        (1000.0, 15_000),
        (1500.0, 10_000),
    ];

    for (rpm, expected_us) in cases {
        let rad_per_s = rpm * TAU / 60.0;
        let config = AngleTrackingConfig::from_max_angular_velocity(rad_per_s, 0.5).unwrap();
        assert_eq!(config.max_sample_interval_us(), expected_us, "rpm={rpm}");
    }
}

#[test]
fn fractional_intervals_are_floored_before_they_are_used() {
    let velocity = FRAC_PI_2 * 1_000_000.0 / 1.9;
    let config = AngleTrackingConfig::from_max_angular_velocity(velocity, 0.5).unwrap();
    assert_eq!(config.max_sample_interval_us(), 1);

    let mut tracker = TimedAngleTracker::new(1000, 0, config).unwrap();
    assert_eq!(tracker.update(1001, 1), Ok(1));
    assert_eq!(tracker.update(1002, 3), Err(SampleIntervalExceeded));
    assert_lost(&tracker, 1);
}

#[test]
fn interval_of_one_microsecond_is_valid_and_smaller_values_are_rejected() {
    let boundary_velocity = FRAC_PI_2 * 1_000_000.0;
    let faster = f64::from_bits(boundary_velocity.to_bits() + 1);
    let exact = AngleTrackingConfig::from_max_angular_velocity(boundary_velocity, 0.5).unwrap();
    assert_eq!(exact.max_sample_interval_us(), 1);
    for velocity in [faster, f64::MAX] {
        assert_eq!(
            AngleTrackingConfig::from_max_angular_velocity(velocity, 0.5).unwrap_err(),
            InvalidConfiguration
        );
    }
}

#[test]
fn conversion_rejects_two_to_the_sixty_four_and_larger_intervals() {
    let boundary_velocity = FRAC_PI_2 * 1_000_000.0 / (u64::MAX as f64);
    let just_faster = f64::from_bits(boundary_velocity.to_bits() + 1);
    let just_slower = f64::from_bits(boundary_velocity.to_bits() - 1);
    let below_limit = AngleTrackingConfig::from_max_angular_velocity(just_faster, 0.5).unwrap();
    assert_eq!(below_limit.max_sample_interval_us(), u64::MAX - 2047);

    for velocity in [
        boundary_velocity,
        just_slower,
        f64::MIN_POSITIVE,
        f64::from_bits(1),
    ] {
        assert_eq!(
            AngleTrackingConfig::from_max_angular_velocity(velocity, 0.5).unwrap_err(),
            InvalidConfiguration
        );
    }
}

#[test]
fn two_positive_subnormal_inputs_can_produce_a_valid_interval() {
    let smallest_positive = f64::from_bits(1);
    let config =
        AngleTrackingConfig::from_max_angular_velocity(smallest_positive, smallest_positive)
            .unwrap();
    assert_eq!(config.max_sample_interval_us(), 3_141_592);
}

#[test]
fn construction_starts_tracking_a_valid_relative_origin() {
    let tracker = new_tracker(16_383, 12_345, 50_000);

    assert_tracking(&tracker, 12_345, 0);
    assert_eq!(tracker.radians(), Ok(0.0));
    assert_eq!(tracker.degrees(), Ok(0.0));
}

#[test]
fn construction_rejects_invalid_initial_readings() {
    let config = AngleTrackingConfig::new(50_000).unwrap();
    for raw in [16_384, u16::MAX] {
        assert_eq!(
            TimedAngleTracker::new(raw, 0, config).unwrap_err(),
            Angle(AngleTrackingError::InvalidRawAngle)
        );
    }
}

#[test]
fn updates_inside_and_exactly_at_the_limit_advance_the_timestamp() {
    let mut tracker = new_tracker(15_000, 10_000, 50_000);
    assert_eq!(tracker.update(16_000, 59_999), Ok(1000));
    assert_tracking(&tracker, 59_999, 1000);

    assert_eq!(tracker.update(616, 109_999), Ok(2000));
    assert_tracking(&tracker, 109_999, 2000);
}

#[test]
fn late_update_by_one_microsecond_loses_tracking() {
    let mut tracker = new_tracker(1000, 0, 50_000);
    assert_eq!(tracker.update(2000, 50_000), Ok(1000));

    assert_eq!(tracker.update(3000, 100_001), Err(SampleIntervalExceeded));
    assert_lost(&tracker, 50_000);
}

#[test]
fn duplicate_and_earlier_samples_preserve_the_last_valid_sample() {
    let mut tracker = new_tracker(1000, 0, 50_000);
    assert_eq!(tracker.update(1100, 10_000), Ok(100));

    for timestamp in [10_000, 9999, 0] {
        assert_eq!(tracker.update(4000, timestamp), Err(NonMonotonicTimestamp));
        assert_tracking(&tracker, 10_000, 100);
    }

    assert_eq!(tracker.update(1200, 60_000), Ok(200));
}

#[test]
fn a_rejected_angle_does_not_change_the_position_or_timestamp() {
    let mut tracker = new_tracker(1000, 0, 50_000);
    assert_eq!(tracker.update(1100, 50_000), Ok(100));

    assert_eq!(
        tracker.update(16_384, 60_000),
        Err(Angle(AngleTrackingError::InvalidRawAngle))
    );
    assert_tracking(&tracker, 50_000, 100);
    assert_eq!(tracker.update(1200, 100_000), Ok(200));
}

#[test]
fn consecutive_invalid_angles_do_not_extend_the_deadline() {
    let mut tracker = new_tracker(1000, 0, 100_000);
    assert_eq!(tracker.update(2000, 50_000), Ok(1000));
    for timestamp in [75_000, 100_000, 150_000] {
        assert_eq!(
            tracker.update(u16::MAX, timestamp),
            Err(Angle(AngleTrackingError::InvalidRawAngle))
        );
        assert_tracking(&tracker, 50_000, 1000);
    }

    assert_eq!(tracker.update(3000, 150_001), Err(SampleIntervalExceeded));
    assert_lost(&tracker, 50_000);
}

#[test]
fn an_invalid_angle_after_the_deadline_still_loses_tracking() {
    let mut tracker = new_tracker(1000, 0, 50_000);

    assert_eq!(tracker.update(16_384, 50_001), Err(SampleIntervalExceeded));
    assert_lost(&tracker, 0);
}

#[test]
fn either_direction_of_an_ambiguous_half_turn_loses_tracking() {
    for (previous, ambiguous) in [(0, 8192), (8192, 0)] {
        let mut tracker = new_tracker(previous + 1, 0, 50_000);
        assert_eq!(tracker.update(previous, 10_000), Ok(-1));

        assert_eq!(
            tracker.update(ambiguous, 20_000),
            Err(Angle(AngleTrackingError::AmbiguousDisplacement))
        );
        assert_lost(&tracker, 10_000);
    }
}

#[test]
fn lost_tracking_rejects_later_updates_and_checks_until_reset() {
    let mut tracker = new_tracker(1000, 100, 10);
    assert_eq!(tracker.update(2000, 111), Err(SampleIntervalExceeded));

    for timestamp in [0, 100, 105, u64::MAX] {
        assert_eq!(tracker.update(1001, timestamp), Err(TrackingLost));
        assert_eq!(tracker.check_timeout(timestamp), Err(TrackingLost));
        assert_lost(&tracker, 100);
    }
}

#[test]
fn explicit_reset_restores_tracking_at_a_new_relative_origin() {
    let mut tracker = new_tracker(1000, 100, 10);
    assert_eq!(tracker.update(1100, 105), Ok(100));
    assert_eq!(tracker.check_timeout(116), Err(SampleIntervalExceeded));

    tracker.reset(16_383, 5).unwrap();
    assert_tracking(&tracker, 5, 0);
    assert_eq!(tracker.update(0, 15), Ok(1));
}

#[test]
fn invalid_reset_preserves_tracking_or_lost_state() {
    let mut tracker = new_tracker(1000, 100, 10);
    assert_eq!(tracker.update(1100, 105), Ok(100));

    assert_eq!(
        tracker.reset(16_384, 200),
        Err(Angle(AngleTrackingError::InvalidRawAngle))
    );
    assert_tracking(&tracker, 105, 100);
    assert_eq!(tracker.update(1200, 115), Ok(200));

    assert_eq!(tracker.check_timeout(126), Err(SampleIntervalExceeded));
    assert_eq!(
        tracker.reset(u16::MAX, 500),
        Err(Angle(AngleTrackingError::InvalidRawAngle))
    );
    assert_lost(&tracker, 115);
}

#[test]
fn timeout_checks_allow_the_latest_timestamp_and_do_not_advance_it() {
    let mut tracker = new_tracker(1000, 0, 100_000);
    assert_eq!(tracker.update(2000, 50_000), Ok(1000));

    for timestamp in [50_000, 100_000, 150_000, 150_000] {
        assert_eq!(tracker.check_timeout(timestamp), Ok(()));
        assert_tracking(&tracker, 50_000, 1000);
    }

    assert_eq!(tracker.check_timeout(150_001), Err(SampleIntervalExceeded));
    assert_lost(&tracker, 50_000);
}

#[test]
fn a_timeout_check_before_the_last_sample_preserves_tracking() {
    let mut tracker = new_tracker(1000, 0, 50_000);
    assert_eq!(tracker.update(2000, 50_000), Ok(1000));

    assert_eq!(tracker.check_timeout(49_999), Err(NonMonotonicTimestamp));
    assert_tracking(&tracker, 50_000, 1000);
    assert_eq!(tracker.update(2001, 100_000), Ok(1001));
}

#[test]
fn timeout_can_lose_tracking_without_any_new_samples() {
    let mut tracker = new_tracker(1000, 100, 50_000);
    assert_eq!(tracker.check_timeout(50_101), Err(SampleIntervalExceeded));
    assert_lost(&tracker, 100);
}

#[test]
fn explicitly_resetting_while_tracking_replaces_the_reference_and_timestamp() {
    let mut tracker = new_tracker(1000, 100, 50_000);
    assert_eq!(tracker.update(2000, 50_100), Ok(1000));

    tracker.reset(8000, u64::MAX - 1).unwrap();
    assert_tracking(&tracker, u64::MAX - 1, 0);
    assert_eq!(tracker.update(7999, u64::MAX), Ok(-1));
}

#[test]
fn multivuelta_tracking_preserves_signed_position_through_zero_crossings() {
    for turns in [-100i64, -4, 4, 100] {
        let mut tracker = new_tracker(15_000, 0, 50_000);
        let mut raw = 15_000i64;
        let mut counts = 0i64;
        let mut timestamp = 0u64;
        let step = turns.signum() * 2048;

        for _ in 0..(turns.unsigned_abs() * 8) {
            raw = (raw + step).rem_euclid(16_384);
            counts += step;
            timestamp += 50_000;
            assert_eq!(tracker.update(raw as u16, timestamp), Ok(counts));
        }

        assert_tracking(&tracker, timestamp, turns * 16_384);
        assert_eq!(tracker.degrees(), Ok(turns as f64 * 360.0));
    }
}

#[test]
fn valid_position_queries_return_degrees_and_radians() {
    let mut tracker = new_tracker(16_000, 0, 50_000);

    assert_eq!(tracker.update(3712, 50_000), Ok(4096));
    assert_eq!(tracker.degrees(), Ok(90.0));
    assert_eq!(tracker.radians(), Ok(FRAC_PI_2));
}

#[test]
fn timestamps_near_u64_max_use_elapsed_time_without_adding_a_deadline() {
    let mut tracker = new_tracker(16_383, u64::MAX - 3, 50_000);
    assert_eq!(tracker.check_timeout(u64::MAX - 1), Ok(()));
    assert_eq!(tracker.update(0, u64::MAX), Ok(1));
    assert_eq!(tracker.check_timeout(u64::MAX), Ok(()));

    assert_eq!(tracker.update(1, u64::MAX), Err(NonMonotonicTimestamp));
    assert_eq!(tracker.update(1, 0), Err(NonMonotonicTimestamp));
    assert_eq!(tracker.check_timeout(0), Err(NonMonotonicTimestamp));
    assert_tracking(&tracker, u64::MAX, 1);
}

#[test]
fn u64_max_timestamp_can_be_at_the_limit_or_one_microsecond_past_it() {
    let mut exactly = new_tracker(1000, u64::MAX - 2, 2);
    assert_eq!(exactly.update(1001, u64::MAX), Ok(1));

    let mut late = new_tracker(1000, u64::MAX - 2, 1);
    assert_eq!(late.check_timeout(u64::MAX), Err(SampleIntervalExceeded));
    assert_lost(&late, u64::MAX - 2);
}

#[test]
fn the_full_u64_timestamp_span_can_equal_the_maximum_interval() {
    let mut tracker = new_tracker(0, 0, u64::MAX);

    assert_eq!(tracker.check_timeout(u64::MAX), Ok(()));
    assert_eq!(tracker.update(16_383, u64::MAX), Ok(-1));
    assert_tracking(&tracker, u64::MAX, -1);
}
