use core::fmt::Debug;

use as5048a::{
    AngleTrackingConfig, As5048a, TimedAngleTrackingError, registers::COUNTS_PER_REVOLUTION,
};
use embedded_hal::{delay::DelayNs, spi::MODE_1};
use rp235x_hal::{
    self as hal, Clock, Spi,
    clocks::init_clocks_and_plls,
    fugit::RateExtU32,
    gpio::{FunctionSpi, PinState},
    pac,
    timer::Timer,
};

use crate::as5048a_spi_device::{As5048aSpiDevice, SharedSpiBus};

use crate::encoder_monitor::{
    EncoderMonitor, MinimumDelay, Sample, log_sample_errors, sample_pair,
};

const STARTUP_DELAY_MS: u32 = 100;
const SAMPLE_PERIOD_US: u64 = 50_000;
const MAX_SAMPLE_INTERVAL_US: u64 = 100_000;
const SAMPLES_PER_REPORT: u64 = 1_000_000 / SAMPLE_PERIOD_US;

const ENABLE_MASK: u32 = 1 << 6;
const STEP_MASK: u32 = (1 << 2) | (1 << 4);
const CS_MASK: u32 = (1 << 17) | (1 << 20);

fn log_sample<E: Debug>(encoder: u8, sample: &Sample<E>, monitor: &EncoderMonitor) {
    log_sample_errors(encoder, sample);
    let reading = sample.reading;
    if let Some(diagnostics) = reading.diagnostics {
        defmt::info!(
            "ENC{=u8} t={=u64} us diag={=u16:#06x} AGC={=u8} OCF={=bool} COF={=bool} COMP_LOW={=bool} COMP_HIGH={=bool} MAG_RAW={:?}",
            encoder,
            reading.timestamp,
            diagnostics.raw(),
            diagnostics.agc(),
            diagnostics.ocf(),
            diagnostics.cof(),
            diagnostics.comp_low(),
            diagnostics.comp_high(),
            reading.magnitude,
        );
    }
    let revolutions = reading
        .accumulated
        .map(|counts| counts as f64 / f64::from(COUNTS_PER_REVOLUTION));
    let relative_deg = revolutions.map(|turns| turns * 360.0);
    let relative_rad = revolutions.map(|turns| turns * core::f64::consts::TAU);
    let position_error =
        (reading.state_name() == "Lost").then_some(TimedAngleTrackingError::TrackingLost);
    defmt::info!(
        "ENC{=u8} t={=u64} us raw={:?} accumulated={:?} relative_deg={:?} relative_rad={:?} revolutions={:?} state={=str} fresh={=bool} sample_age_us={:?} position_error={:?}",
        encoder,
        reading.timestamp,
        reading.raw,
        reading.accumulated,
        relative_deg,
        relative_rad,
        revolutions,
        reading.state_name(),
        reading.fresh,
        reading.sample_age_us(),
        defmt::Debug2Format(&position_error)
    );
    if monitor.counters.samples.is_multiple_of(SAMPLES_PER_REPORT) {
        defmt::info!(
            "ENC{=u8} t={=u64} us counters={:?}",
            encoder,
            reading.timestamp,
            monitor.counters
        );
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
    let mut monitors = core::array::from_fn(|_| EncoderMonitor::new(tracking_config));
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
    let timestamp = timer.get_counter().ticks();
    for (index, (result, monitor)) in [encoder1.clear_error(), encoder2.clear_error()]
        .into_iter()
        .zip(&mut monitors)
        .enumerate()
    {
        let encoder = index as u8 + 1;
        match result {
            Ok(raw) => defmt::info!(
                "ENC{=u8} t={=u64} us Error register: {=u16:#06x}",
                encoder,
                timestamp,
                raw
            ),
            Err(error) => {
                monitor.record_error(&error);
                defmt::warn!(
                    "ENC{=u8} t={=u64} us clear_error: {:?}",
                    encoder,
                    timestamp,
                    defmt::Debug2Format(&error)
                );
            }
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
            timeout_test.pause_first(timestamp1, monitors.iter().all(EncoderMonitor::is_tracking));
        #[cfg(not(feature = "encoder-tracking-timeout-test"))]
        let pause_first = false;
        let (first, second) = sample_pair(
            timer,
            &mut encoder1,
            &mut encoder2,
            &mut monitors,
            pause_first,
        );
        log_sample(1, &first, &monitors[0]);
        log_sample(2, &second, &monitors[1]);

        let elapsed = timer.get_counter().ticks().wrapping_sub(timestamp1);
        delay.delay_us(SAMPLE_PERIOD_US.saturating_sub(elapsed) as u32);
    }
}
