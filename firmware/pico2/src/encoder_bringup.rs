use core::fmt::Debug;

use as5048a::{
    AngleTrackingConfig, As5048a, Diagnostics, DriverError, ProtocolError, TimedAngleTracker,
    TimedAngleTrackingError, TrackingState, registers::COUNTS_PER_REVOLUTION,
};
use embedded_hal::{delay::DelayNs, digital::InputPin, spi::MODE_1};
use rp235x_hal::{
    self as hal, Clock, Spi,
    clocks::init_clocks_and_plls,
    fugit::RateExtU32,
    gpio::{FunctionSio, FunctionSpi, Pin, PinId, PinState, PullType, SioOutput},
    pac,
    timer::{CopyableTimer0, Timer},
};

use crate::as5048a_spi_device::{As5048aSpiDevice, ChipSelectPin, SharedSpiBus};

const STARTUP_DELAY_MS: u32 = 100;
const SAMPLE_PERIOD_US: u64 = 50_000;
const MAX_SAMPLE_INTERVAL_US: u64 = 100_000;
const SAMPLES_PER_REPORT: u64 = 1_000_000 / SAMPLE_PERIOD_US;

const ENABLE_MASK: u32 = 1 << 6;
const STEP_MASK: u32 = (1 << 2) | (1 << 4);
const CS_MASK: u32 = (1 << 17) | (1 << 20);

impl<I: PinId, P: PullType> ChipSelectPin for Pin<I, FunctionSio<SioOutput>, P> {
    fn is_high(&mut self) -> Result<bool, Self::Error> {
        self.as_input().is_high()
    }
}

#[derive(Clone, Copy)]
struct MinimumDelay(Timer<CopyableTimer0>);

impl DelayNs for MinimumDelay {
    fn delay_ns(&mut self, ns: u32) {
        if ns != 0 {
            // Un tick extra cubre la fase inicial incierta del contador de 1 MHz.
            self.0.delay_us(ns.div_ceil(1_000) + 1);
        }
    }
}

#[derive(Default, defmt::Format)]
struct Counters {
    samples: u64,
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

struct EncoderMonitor {
    encoder: u8,
    config: AngleTrackingConfig,
    tracker: Option<TimedAngleTracker>,
    counters: Counters,
}

impl EncoderMonitor {
    fn new(encoder: u8, config: AngleTrackingConfig) -> Self {
        Self {
            encoder,
            config,
            tracker: None,
            counters: Counters::default(),
        }
    }

    fn is_tracking(&self) -> bool {
        self.tracker
            .as_ref()
            .is_some_and(TimedAngleTracker::is_tracking)
    }

    fn record_read<T, E: Debug>(
        &mut self,
        timestamp: u64,
        register: &str,
        result: Result<T, DriverError<E>>,
    ) -> Option<T> {
        match result {
            Ok(raw) => {
                self.counters.successful_reads += 1;
                Some(raw)
            }
            Err(error) => {
                self.record_error(timestamp, register, &error);
                None
            }
        }
    }

    fn record_error<E: Debug>(&mut self, timestamp: u64, operation: &str, error: &DriverError<E>) {
        match error {
            DriverError::Spi(_) => self.counters.spi_errors += 1,
            DriverError::Protocol(ProtocolError::InvalidParity) => self.counters.parity_errors += 1,
            DriverError::Protocol(ProtocolError::SensorErrorFlag) => self.counters.ef_errors += 1,
            DriverError::Protocol(ProtocolError::InvalidDiagnosticValue) => {
                self.counters.invalid_magnetic_diagnostics += 1;
            }
            DriverError::Protocol(ProtocolError::InvalidRegisterAddress) => {}
        }
        defmt::warn!(
            "ENC{=u8} t={=u64} us {=str}: {:?}",
            self.encoder,
            timestamp,
            operation,
            defmt::Debug2Format(error)
        );
    }

    fn record_sample<E: Debug>(
        &mut self,
        timestamp: u64,
        angle: Result<u16, DriverError<E>>,
        diagnostics: Result<u16, DriverError<E>>,
        magnitude: Result<u16, DriverError<E>>,
    ) {
        let angle = self.record_read(timestamp, "ANGLE", angle);
        let diagnostics = self.record_read(
            timestamp,
            "DIAGNOSTICS",
            diagnostics.and_then(|raw| Diagnostics::new(raw).map_err(DriverError::Protocol)),
        );
        let magnitude = self.record_read(timestamp, "MAGNITUDE", magnitude);
        let healthy = diagnostics.as_ref().is_some_and(Diagnostics::is_healthy);
        if let Some(diagnostics) = diagnostics {
            if !healthy {
                self.counters.invalid_magnetic_diagnostics += 1;
            }
            defmt::info!(
                "ENC{=u8} t={=u64} us diag={=u16:#06x} AGC={=u8} OCF={=bool} COF={=bool} COMP_LOW={=bool} COMP_HIGH={=bool} MAG_RAW={:?}",
                self.encoder,
                timestamp,
                diagnostics.raw(),
                diagnostics.agc(),
                diagnostics.ocf(),
                diagnostics.cof(),
                diagnostics.comp_low(),
                diagnostics.comp_high(),
                magnitude,
            );
        }
        self.record_position(timestamp, angle, healthy && magnitude.is_some(), false);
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

    fn record_position(&mut self, timestamp: u64, raw: Option<u16>, eligible: bool, skipped: bool) {
        let was_tracking = self.is_tracking();
        let fresh = match self.track_sample(timestamp, raw.filter(|_| eligible)) {
            Ok(fresh) => fresh,
            Err(error) => {
                if matches!(
                    error,
                    TimedAngleTrackingError::NonMonotonicTimestamp
                        | TimedAngleTrackingError::SampleIntervalExceeded
                ) {
                    self.counters.timing_errors += 1;
                }
                if error != TimedAngleTrackingError::TrackingLost {
                    defmt::warn!(
                        "ENC{=u8} t={=u64} us tracking_error={:?}",
                        self.encoder,
                        timestamp,
                        defmt::Debug2Format(&error)
                    );
                }
                false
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

        let tracker = self.tracker.as_ref();
        let state = match tracker.map(TimedAngleTracker::state) {
            Some(TrackingState::Tracking) => "Tracking",
            Some(TrackingState::Lost) => "Lost",
            None => "Uninitialized",
        };
        let position = tracker.map(TimedAngleTracker::accumulated_counts);
        let accumulated = position.and_then(Result::ok);
        let position_error = position.and_then(Result::err);
        let relative_deg = tracker.and_then(|tracker| tracker.degrees().ok());
        let relative_rad = tracker.and_then(|tracker| tracker.radians().ok());
        let revolutions =
            accumulated.map(|counts| counts as f64 / f64::from(COUNTS_PER_REVOLUTION));
        let sample_age_us =
            tracker.and_then(|tracker| timestamp.checked_sub(tracker.last_timestamp_us()));
        defmt::info!(
            "ENC{=u8} t={=u64} us raw={:?} accumulated={:?} relative_deg={:?} relative_rad={:?} revolutions={:?} state={=str} fresh={=bool} sample_age_us={:?} position_error={:?}",
            self.encoder,
            timestamp,
            raw,
            accumulated,
            relative_deg,
            relative_rad,
            revolutions,
            state,
            fresh,
            sample_age_us,
            defmt::Debug2Format(&position_error)
        );

        self.counters.samples += 1;
        if self.counters.samples.is_multiple_of(SAMPLES_PER_REPORT) {
            defmt::info!(
                "ENC{=u8} t={=u64} us counters={:?}",
                self.encoder,
                timestamp,
                self.counters
            );
        }
    }
}

#[cfg(feature = "encoder-tracking-timeout-test")]
enum TimeoutTest {
    Waiting(Option<u64>),
    Paused(u64),
    Finished,
}

#[cfg(feature = "encoder-tracking-timeout-test")]
impl TimeoutTest {
    fn pause_first(&mut self, timestamp: u64, both_tracking: bool) -> bool {
        const WARMUP_US: u64 = 5_000_000;
        const PAUSE_US: u64 = 250_000;

        match self {
            Self::Waiting(start) => {
                if !both_tracking {
                    *start = None;
                    return false;
                }
                if timestamp - *start.get_or_insert(timestamp) < WARMUP_US {
                    return false;
                }
                *self = Self::Paused(timestamp);
                defmt::info!("ENC1 t={=u64} us timeout_test=paused", timestamp);
                true
            }
            Self::Paused(start) if timestamp - *start < PAUSE_US => true,
            Self::Paused(start) => {
                defmt::info!(
                    "ENC1 t={=u64} us timeout_test=resumed pause_us={=u64}",
                    timestamp,
                    timestamp - *start
                );
                *self = Self::Finished;
                false
            }
            Self::Finished => false,
        }
    }
}

fn check_idle_outputs() {
    // SAFETY: la lectura volátil de GPIO_IN no modifica las salidas.
    let levels = unsafe { (&*pac::SIO::ptr()).gpio_in().read().bits() };
    assert_eq!(
        levels & (ENABLE_MASK | STEP_MASK | CS_MASK),
        ENABLE_MASK | CS_MASK,
        "GP6 y CSn deben estar en HIGH y las señales STEP en LOW"
    );
}

pub fn run(xosc_hz: u32) -> ! {
    let mut pac = pac::Peripherals::take().unwrap();
    let sio = hal::Sio::new(pac.SIO);
    let pins = hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );

    let mut enable = pins.gpio6.into_push_pull_output_in_state(PinState::High);
    let mut step_1 = pins.gpio2.into_push_pull_output_in_state(PinState::Low);
    let mut step_2 = pins.gpio4.into_push_pull_output_in_state(PinState::Low);
    let mut cs1 = pins.gpio17.into_push_pull_output_in_state(PinState::High);
    let mut cs2 = pins.gpio20.into_push_pull_output_in_state(PinState::High);
    enable.set_input_enable(true);
    step_1.set_input_enable(true);
    step_2.set_input_enable(true);
    cs1.set_input_enable(true);
    cs2.set_input_enable(true);
    check_idle_outputs();

    let mut watchdog = hal::Watchdog::new(pac.WATCHDOG);
    let clocks = init_clocks_and_plls(
        xosc_hz,
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut watchdog,
    )
    .expect("no se pudieron inicializar los relojes");
    let timer = Timer::new_timer0(pac.TIMER0, &mut pac.RESETS, &clocks);
    let mut delay = MinimumDelay(timer);

    let miso = pins.gpio16.into_function::<FunctionSpi>();
    let sck = pins.gpio18.into_function::<FunctionSpi>();
    let mosi = pins.gpio19.into_function::<FunctionSpi>();
    let baud_rate = 1.MHz();
    let spi = Spi::<_, _, _, 16>::new(pac.SPI0, (mosi, miso, sck)).init(
        &mut pac.RESETS,
        clocks.peripheral_clock.freq(),
        baud_rate,
        MODE_1,
    );
    let shared = SharedSpiBus::new(spi);
    let mut encoder1 = As5048a::new(As5048aSpiDevice::new(&shared, cs1, delay), delay);
    let mut encoder2 = As5048a::new(As5048aSpiDevice::new(&shared, cs2, delay), delay);
    let tracking_config = AngleTrackingConfig::new(MAX_SAMPLE_INTERVAL_US).unwrap();
    let mut monitor1 = EncoderMonitor::new(1, tracking_config);
    let mut monitor2 = EncoderMonitor::new(2, tracking_config);
    #[cfg(feature = "encoder-tracking-timeout-test")]
    let mut timeout_test = TimeoutTest::Waiting(None);

    defmt::info!("Encoder dual multi-turn bring-up");
    defmt::info!(
        "Seguimiento a 20 Hz, max_sample_interval_us={=u64}",
        MAX_SAMPLE_INTERVAL_US
    );
    defmt::info!("SPI0: {=u32} Hz, MODE_1, 16 bits", baud_rate.to_Hz());
    defmt::info!("MISO=GP16 MOSI=GP19 SCK=GP18");
    defmt::info!("CSn1=GP17 CSn2=GP20, reposo HIGH");
    defmt::info!("Drivers desactivados: GP6 HIGH, STEP1 y STEP2 LOW");

    delay.delay_ms(STARTUP_DELAY_MS);
    for (timestamp, result, monitor) in [
        (
            timer.get_counter().ticks(),
            encoder1.clear_error(),
            &mut monitor1,
        ),
        (
            timer.get_counter().ticks(),
            encoder2.clear_error(),
            &mut monitor2,
        ),
    ] {
        match result {
            Ok(raw) => defmt::info!(
                "ENC{=u8} t={=u64} us Error register: {=u16:#06x}",
                monitor.encoder,
                timestamp,
                raw
            ),
            Err(error) => monitor.record_error(timestamp, "clear_error", &error),
        }
    }

    loop {
        if shared.is_faulted() {
            defmt::error!("SPI0 bloqueado por un fallo al confirmar CSn en HIGH");
            loop {
                cortex_m::asm::wfi();
            }
        }
        check_idle_outputs();
        let timestamp1 = timer.get_counter().ticks();
        #[cfg(feature = "encoder-tracking-timeout-test")]
        let pause_first =
            timeout_test.pause_first(timestamp1, monitor1.is_tracking() && monitor2.is_tracking());
        #[cfg(not(feature = "encoder-tracking-timeout-test"))]
        let pause_first = false;
        let angle1 = (!pause_first).then(|| encoder1.read_angle());
        let timestamp2 = timer.get_counter().ticks();
        let angle2 = encoder2.read_angle();
        let diagnostics1 = (!pause_first).then(|| encoder1.read_diagnostics());
        let diagnostics2 = encoder2.read_diagnostics();
        let magnitude1 = (!pause_first).then(|| encoder1.read_magnitude());
        let magnitude2 = encoder2.read_magnitude();

        if let (Some(angle), Some(diagnostics), Some(magnitude)) =
            (angle1, diagnostics1, magnitude1)
        {
            monitor1.record_sample(timestamp1, angle, diagnostics, magnitude);
        } else {
            monitor1.record_position(timestamp1, None, false, true);
        }
        monitor2.record_sample(timestamp2, angle2, diagnostics2, magnitude2);

        let elapsed = timer.get_counter().ticks().wrapping_sub(timestamp1);
        delay.delay_us(SAMPLE_PERIOD_US.saturating_sub(elapsed) as u32);
    }
}
