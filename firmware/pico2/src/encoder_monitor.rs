use as5048a::{
    AngleTrackingConfig, As5048a, Diagnostics, DriverError, ProtocolError, TimedAngleTracker,
    TimedAngleTrackingError, TrackingState,
};
use embedded_hal::{delay::DelayNs, digital::InputPin, spi::SpiDevice};
use rp235x_hal::{
    gpio::{FunctionSio, Pin, PinId, PullType, SioOutput},
    timer::{CopyableTimer0, Timer},
};

use crate::as5048a_spi_device::ChipSelectPin;

impl<I: PinId, P: PullType> ChipSelectPin for Pin<I, FunctionSio<SioOutput>, P> {
    fn is_high(&mut self) -> Result<bool, Self::Error> {
        self.as_input().is_high()
    }
}

#[derive(Clone, Copy)]
pub(crate) struct MinimumDelay(pub(crate) Timer<CopyableTimer0>);

impl DelayNs for MinimumDelay {
    fn delay_ns(&mut self, ns: u32) {
        if ns != 0 {
            // Un tick extra cubre la fase inicial incierta del contador de 1 MHz.
            self.0.delay_us(ns.div_ceil(1_000) + 1);
        }
    }
}

#[derive(Clone, Copy, Default, defmt::Format)]
pub(crate) struct Counters {
    pub(crate) samples: u64,
    successful_reads: u64,
    parity_errors: u64,
    ef_errors: u64,
    spi_errors: u64,
    invalid_magnetic_diagnostics: u64,
    rejected_samples: u64,
    skipped_samples: u64,
    timing_errors: u64,
    tracking_losses: u64,
}

#[cfg(feature = "motor-feedback-bringup")]
impl Counters {
    pub(crate) fn since(self, start: Self) -> Self {
        Self {
            samples: self.samples - start.samples,
            successful_reads: self.successful_reads - start.successful_reads,
            parity_errors: self.parity_errors - start.parity_errors,
            ef_errors: self.ef_errors - start.ef_errors,
            spi_errors: self.spi_errors - start.spi_errors,
            invalid_magnetic_diagnostics: self.invalid_magnetic_diagnostics
                - start.invalid_magnetic_diagnostics,
            rejected_samples: self.rejected_samples - start.rejected_samples,
            skipped_samples: self.skipped_samples - start.skipped_samples,
            timing_errors: self.timing_errors - start.timing_errors,
            tracking_losses: self.tracking_losses - start.tracking_losses,
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) struct Reading {
    pub(crate) timestamp: u64,
    pub(crate) raw: Option<u16>,
    pub(crate) diagnostics: Option<Diagnostics>,
    pub(crate) magnitude: Option<u16>,
    pub(crate) accumulated: Option<i64>,
    pub(crate) fresh: bool,
    state: Option<TrackingState>,
    sample_age_us: Option<u64>,
    pub(crate) tracking_error: Option<TimedAngleTrackingError>,
}

impl Reading {
    pub(crate) fn state_name(self) -> &'static str {
        match self.state {
            Some(TrackingState::Tracking) => "Tracking",
            Some(TrackingState::Lost) => "Lost",
            None => "Uninitialized",
        }
    }

    pub(crate) fn sample_age_us(self) -> Option<u64> {
        self.sample_age_us
    }
}

pub(crate) struct Sample<E> {
    pub(crate) reading: Reading,
    pub(crate) errors: [Option<DriverError<E>>; 3],
}

pub(crate) struct EncoderMonitor {
    config: AngleTrackingConfig,
    tracker: Option<TimedAngleTracker>,
    pub(crate) counters: Counters,
}

impl EncoderMonitor {
    pub(crate) fn new(config: AngleTrackingConfig) -> Self {
        Self {
            config,
            tracker: None,
            counters: Counters::default(),
        }
    }

    pub(crate) fn is_tracking(&self) -> bool {
        self.tracker
            .as_ref()
            .is_some_and(TimedAngleTracker::is_tracking)
    }

    #[cfg(feature = "motor-feedback-bringup")]
    pub(crate) fn reference(&mut self, reading: Reading) -> Result<(), TimedAngleTrackingError> {
        match (self.tracker.as_mut(), reading.raw.filter(|_| reading.fresh)) {
            (Some(tracker), Some(raw)) => tracker.reset(raw, reading.timestamp),
            _ => Err(TimedAngleTrackingError::TrackingLost),
        }
    }

    fn record_read<T, E>(
        &mut self,
        result: Result<T, DriverError<E>>,
    ) -> (Option<T>, Option<DriverError<E>>) {
        match result {
            Ok(value) => {
                self.counters.successful_reads += 1;
                (Some(value), None)
            }
            Err(error) => {
                self.record_error(&error);
                (None, Some(error))
            }
        }
    }

    pub(crate) fn record_error<E>(&mut self, error: &DriverError<E>) {
        match error {
            DriverError::Spi(_) => self.counters.spi_errors += 1,
            DriverError::Protocol(ProtocolError::InvalidParity) => self.counters.parity_errors += 1,
            DriverError::Protocol(ProtocolError::SensorErrorFlag) => self.counters.ef_errors += 1,
            DriverError::Protocol(ProtocolError::InvalidDiagnosticValue) => {
                self.counters.invalid_magnetic_diagnostics += 1;
            }
            DriverError::Protocol(ProtocolError::InvalidRegisterAddress) => {}
        }
    }

    fn record_sample<E>(
        &mut self,
        timestamp: u64,
        angle: Result<u16, DriverError<E>>,
        diagnostics: Result<u16, DriverError<E>>,
        magnitude: Result<u16, DriverError<E>>,
    ) -> Sample<E> {
        let (angle, angle_error) = self.record_read(angle);
        let (diagnostics, diagnostics_error) = self.record_read(
            diagnostics.and_then(|raw| Diagnostics::new(raw).map_err(DriverError::Protocol)),
        );
        let (magnitude, magnitude_error) = self.record_read(magnitude);
        let healthy = diagnostics.as_ref().is_some_and(Diagnostics::is_healthy);
        if diagnostics.is_some() && !healthy {
            self.counters.invalid_magnetic_diagnostics += 1;
        }
        let mut reading =
            self.record_position(timestamp, angle, healthy && magnitude.is_some(), false);
        reading.diagnostics = diagnostics;
        reading.magnitude = magnitude;
        Sample {
            reading,
            errors: [angle_error, diagnostics_error, magnitude_error],
        }
    }

    fn track_sample(
        &mut self,
        timestamp: u64,
        raw: Option<u16>,
    ) -> Result<bool, TimedAngleTrackingError> {
        match (self.tracker.as_mut(), raw) {
            (Some(tracker), Some(raw)) => tracker.update(raw, timestamp).map(|_| true),
            (Some(tracker), None) => tracker.check_timeout(timestamp).map(|()| false),
            (None, Some(raw)) => {
                self.tracker = Some(TimedAngleTracker::new(raw, timestamp, self.config)?);
                Ok(true)
            }
            (None, None) => Ok(false),
        }
    }

    fn record_tracking_error(&mut self, error: TimedAngleTrackingError) {
        if matches!(
            error,
            TimedAngleTrackingError::NonMonotonicTimestamp
                | TimedAngleTrackingError::SampleIntervalExceeded
        ) {
            self.counters.timing_errors += 1;
        }
    }

    #[cfg(feature = "motor-feedback-bringup")]
    pub(crate) fn check_timeout(&mut self, timestamp: u64) -> bool {
        if let Some(tracker) = self.tracker.as_mut()
            && tracker.is_tracking()
            && let Err(error) = tracker.check_timeout(timestamp)
        {
            self.record_tracking_error(error);
            self.counters.tracking_losses += 1;
            return false;
        }
        true
    }

    fn record_position(
        &mut self,
        timestamp: u64,
        raw: Option<u16>,
        eligible: bool,
        skipped: bool,
    ) -> Reading {
        let was_tracking = self.is_tracking();
        let (fresh, tracking_error) = match self.track_sample(timestamp, raw.filter(|_| eligible)) {
            Ok(fresh) => (fresh, None),
            Err(error) => {
                self.record_tracking_error(error);
                (false, Some(error))
            }
        };
        if was_tracking && !self.is_tracking() {
            self.counters.tracking_losses += 1;
        }
        if skipped {
            self.counters.skipped_samples += 1;
        } else if !fresh {
            self.counters.rejected_samples += 1;
        }
        self.counters.samples += 1;

        let tracker = self.tracker.as_ref();
        Reading {
            timestamp,
            raw,
            diagnostics: None,
            magnitude: None,
            accumulated: tracker.and_then(|tracker| tracker.accumulated_counts().ok()),
            fresh,
            state: tracker.map(TimedAngleTracker::state),
            sample_age_us: tracker
                .and_then(|tracker| timestamp.checked_sub(tracker.last_timestamp_us())),
            tracking_error,
        }
    }
}

pub(crate) fn sample_pair<S1: SpiDevice<u16>, S2: SpiDevice<u16>>(
    timer: Timer<CopyableTimer0>,
    first: &mut As5048a<S1, MinimumDelay>,
    second: &mut As5048a<S2, MinimumDelay>,
    [monitor1, monitor2]: &mut [EncoderMonitor; 2],
    pause_first: bool,
) -> (Sample<S1::Error>, Sample<S2::Error>) {
    let timestamp1 = timer.get_counter().ticks();
    let angle1 = (!pause_first).then(|| first.read_angle());
    let timestamp2 = timer.get_counter().ticks();
    let angle2 = second.read_angle();
    let diagnostics1 = (!pause_first).then(|| first.read_diagnostics());
    let diagnostics2 = second.read_diagnostics();
    let magnitude1 = (!pause_first).then(|| first.read_magnitude());
    let magnitude2 = second.read_magnitude();
    let first = match (angle1, diagnostics1, magnitude1) {
        (Some(angle), Some(diagnostics), Some(magnitude)) => {
            monitor1.record_sample(timestamp1, angle, diagnostics, magnitude)
        }
        _ => Sample {
            reading: monitor1.record_position(timestamp1, None, false, true),
            errors: [None, None, None],
        },
    };
    let second = monitor2.record_sample(timestamp2, angle2, diagnostics2, magnitude2);
    (first, second)
}

pub(crate) fn log_sample_errors<E: core::fmt::Debug>(encoder: u8, sample: &Sample<E>) {
    for (operation, error) in ["ANGLE", "DIAGNOSTICS", "MAGNITUDE"]
        .into_iter()
        .zip(&sample.errors)
    {
        if let Some(error) = error {
            defmt::warn!(
                "ENC{=u8} t={=u64} us {=str}: {:?}",
                encoder,
                sample.reading.timestamp,
                operation,
                defmt::Debug2Format(error)
            );
        }
    }
    if let Some(error) = sample.reading.tracking_error
        && error != TimedAngleTrackingError::TrackingLost
    {
        defmt::warn!(
            "ENC{=u8} t={=u64} us tracking_error={:?}",
            encoder,
            sample.reading.timestamp,
            defmt::Debug2Format(&error)
        );
    }
}
