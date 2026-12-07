use as5048a::{AngleTracker, AngleTrackingError};

const fn state(tracker: &AngleTracker) -> (u16, i64) {
    (tracker.previous_raw(), tracker.accumulated_counts())
}

#[test]
fn every_valid_initial_reading_sets_a_relative_zero() {
    for raw in 0..=16_383 {
        let tracker = AngleTracker::new(raw).unwrap();

        assert_eq!(state(&tracker), (raw, 0));
    }
}

#[test]
fn constructor_rejects_every_reading_outside_the_14_bit_range() {
    for raw in 16_384..=u16::MAX {
        assert_eq!(
            AngleTracker::new(raw).unwrap_err(),
            AngleTrackingError::InvalidRawAngle
        );
    }
}

#[test]
fn update_applies_the_expected_signed_displacements() {
    let cases = [
        (100, 200, 100),
        (200, 100, -100),
        (16_383, 0, 1),
        (0, 16_383, -1),
        (16_000, 500, 884),
        (500, 16_000, -884),
        (8000, 8000, 0),
    ];

    for (previous, raw, expected) in cases {
        let mut tracker = AngleTracker::new(previous).unwrap();

        assert_eq!(tracker.update(raw), Ok(expected), "{previous} -> {raw}");
        assert_eq!(state(&tracker), (raw, expected));
    }
}

#[test]
fn every_possible_direct_difference_has_the_expected_circular_displacement() {
    for direct in -16_383i64..=16_383 {
        let previous = (-direct).max(0) as u16;
        let raw = direct.max(0) as u16;
        let circular = (direct + 8192).rem_euclid(16_384) - 8192;
        let expected = if circular == -8192 {
            Err(AngleTrackingError::AmbiguousDisplacement)
        } else {
            Ok(circular)
        };
        let mut tracker = AngleTracker::new(previous).unwrap();

        assert_eq!(tracker.update(raw), expected, "{previous} -> {raw}");
        if let Ok(counts) = expected {
            assert_eq!(state(&tracker), (raw, counts));
        } else {
            assert_eq!(state(&tracker), (previous, 0));
        }
    }
}

#[test]
fn half_turn_in_either_direction_preserves_the_last_valid_state() {
    for (previous, ambiguous) in [(0, 8192), (8192, 0)] {
        let mut tracker = AngleTracker::new(previous + 1).unwrap();
        assert_eq!(tracker.update(previous), Ok(-1));

        assert_eq!(
            tracker.update(ambiguous),
            Err(AngleTrackingError::AmbiguousDisplacement)
        );
        assert_eq!(state(&tracker), (previous, -1));
        assert_eq!(tracker.update(previous + 1), Ok(0));
    }
}

#[test]
fn invalid_updates_and_resets_preserve_a_nonzero_state() {
    let mut tracker = AngleTracker::new(100).unwrap();
    assert_eq!(tracker.update(200), Ok(100));

    for raw in 16_384..=u16::MAX {
        assert_eq!(
            tracker.update(raw),
            Err(AngleTrackingError::InvalidRawAngle)
        );
        assert_eq!(state(&tracker), (200, 100));
        assert_eq!(tracker.reset(raw), Err(AngleTrackingError::InvalidRawAngle));
        assert_eq!(state(&tracker), (200, 100));
    }

    assert_eq!(tracker.update(201), Ok(101));
}

#[test]
fn resetting_to_a_valid_reading_replaces_the_origin() {
    let mut tracker = AngleTracker::new(100).unwrap();
    assert_eq!(tracker.update(200), Ok(100));

    tracker.reset(16_383).unwrap();
    assert_eq!(state(&tracker), (16_383, 0));
    assert_eq!(tracker.update(0), Ok(1));
}

#[test]
fn update_stays_continuous_through_both_wrap_directions() {
    let mut tracker = AngleTracker::new(16_380).unwrap();
    let samples = [
        (16_382, 2),
        (16_383, 3),
        (0, 4),
        (5, 9),
        (10, 14),
        (5, 9),
        (16_383, 3),
    ];

    for (raw, accumulated) in samples {
        assert_eq!(tracker.update(raw), Ok(accumulated));
        assert_eq!(state(&tracker), (raw, accumulated));
    }
}

fn advance_revolutions(tracker: &mut AngleTracker, turns: i32) {
    let step = i64::from(turns.signum()) * 2048;
    let mut raw = i64::from(tracker.previous_raw());
    let mut expected = tracker.accumulated_counts();

    for _ in 0..(turns.unsigned_abs() * 8) {
        raw = (raw + step).rem_euclid(16_384);
        expected += step;
        assert_eq!(tracker.update(raw as u16), Ok(expected));
    }
}

#[test]
fn tracker_accumulates_one_four_and_one_hundred_revolutions_in_both_directions() {
    for turns in [-100, -4, -1, 1, 4, 100] {
        let mut tracker = AngleTracker::new(15_000).unwrap();
        advance_revolutions(&mut tracker, turns);

        assert_eq!(state(&tracker), (15_000, i64::from(turns) * 16_384));
    }
}

#[test]
fn opposite_revolutions_cancel_exactly() {
    let mut tracker = AngleTracker::new(616).unwrap();
    advance_revolutions(&mut tracker, 100);
    assert_eq!(tracker.accumulated_counts(), 1_638_400);
    advance_revolutions(&mut tracker, -100);

    assert_eq!(state(&tracker), (616, 0));
}

#[test]
fn degrees_and_radians_represent_the_signed_relative_angle_across_turns() {
    let mut tracker = AngleTracker::new(16_000).unwrap();
    assert_eq!((tracker.degrees(), tracker.radians()), (0.0, 0.0));

    assert_eq!(tracker.update(3712), Ok(4096));
    assert_eq!(tracker.degrees(), 90.0);
    assert_eq!(tracker.radians(), core::f64::consts::FRAC_PI_2);

    advance_revolutions(&mut tracker, -1);
    assert_eq!(tracker.degrees(), -270.0);
    assert_eq!(tracker.radians(), -3.0 * core::f64::consts::FRAC_PI_2);
}
