use core::fmt::Debug;

use as5048a::{As5048a, DriverError, ProtocolError, registers::COUNTS_PER_REVOLUTION};
use embedded_hal::{delay::DelayNs, spi::MODE_1};
use rp235x_hal::{
    self as hal, Clock, Spi,
    clocks::init_clocks_and_plls,
    fugit::RateExtU32,
    gpio::{FunctionSpi, PinState},
    pac,
    timer::{CopyableTimer0, Timer},
};

use crate::as5048a_spi_device::As5048aSpiDevice;

const SAMPLE_PERIOD_MS: u32 = 50;
const STARTUP_DELAY_MS: u32 = 100;
const SAMPLE_PERIOD_US: u64 = SAMPLE_PERIOD_MS as u64 * 1_000;
const SAMPLES_PER_REPORT: u64 = 1_000 / SAMPLE_PERIOD_MS as u64;

const ENABLE_MASK: u32 = 1 << 6;
const STEP_MASK: u32 = (1 << 2) | (1 << 4);
const CS_MASK: u32 = (1 << 17) | (1 << 20);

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

#[derive(defmt::Format)]
struct Diagnostics {
    raw: u16,
    agc: u8,
    ocf: bool,
    cof: bool,
    comp_low: bool,
    comp_high: bool,
}

impl From<u16> for Diagnostics {
    fn from(raw: u16) -> Self {
        Self {
            raw,
            agc: (raw & 0x00FF) as u8,
            ocf: raw & (1 << 8) != 0,
            cof: raw & (1 << 9) != 0,
            comp_low: raw & (1 << 10) != 0,
            comp_high: raw & (1 << 11) != 0,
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
}

impl Counters {
    fn record_read<E: Debug>(
        &mut self,
        timestamp: u64,
        register: &str,
        result: Result<u16, DriverError<E>>,
    ) -> Option<u16> {
        match result {
            Ok(raw) => {
                self.successful_reads += 1;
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
            DriverError::Spi(_) => self.spi_errors += 1,
            DriverError::Protocol(ProtocolError::InvalidParity) => self.parity_errors += 1,
            DriverError::Protocol(ProtocolError::SensorErrorFlag) => self.ef_errors += 1,
            DriverError::Protocol(ProtocolError::InvalidRegisterAddress) => {}
        }
        defmt::warn!(
            "t={=u64} us {=str}: {:?}",
            timestamp,
            operation,
            defmt::Debug2Format(error)
        );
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
    let mut timer = Timer::new_timer0(pac.TIMER0, &mut pac.RESETS, &clocks);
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
    let device = As5048aSpiDevice::new(spi, cs1, delay);
    let mut encoder = As5048a::new(device, delay);
    let mut counters = Counters::default();

    defmt::info!("Encoder bring-up");
    defmt::info!("SPI0: {=u32} Hz, MODE_1, 16 bits", baud_rate.to_Hz());
    defmt::info!("MISO=GP16 MOSI=GP19 SCK=GP18");
    defmt::info!("CSn1=GP17 CSn2=GP20 HIGH");
    defmt::info!("Drivers desactivados: GP6 HIGH, STEP1 y STEP2 LOW");

    delay.delay_ms(STARTUP_DELAY_MS);
    let timestamp = timer.get_counter().ticks();
    match encoder.clear_error() {
        Ok(raw) => defmt::info!("t={=u64} us Error register: {=u16:#06x}", timestamp, raw),
        Err(error) => counters.record_error(timestamp, "clear_error", &error),
    }

    loop {
        check_idle_outputs();
        let timestamp = timer.get_counter().ticks();
        let angle = counters.record_read(timestamp, "ANGLE", encoder.read_angle());
        let diagnostics = counters
            .record_read(timestamp, "DIAGNOSTICS", encoder.read_diagnostics())
            .map(Diagnostics::from);
        let magnitude = counters.record_read(timestamp, "MAGNITUDE", encoder.read_magnitude());
        let diagnostic_allows_measurements = diagnostics.as_ref().is_some_and(|d| d.ocf && !d.cof);
        let degrees = angle
            .filter(|_| diagnostic_allows_measurements)
            .map(|raw| f64::from(raw) * 360.0 / f64::from(COUNTS_PER_REVOLUTION));

        if diagnostics
            .as_ref()
            .is_some_and(|d| !d.ocf || d.cof || d.comp_low || d.comp_high)
        {
            counters.invalid_magnetic_diagnostics += 1;
        }
        defmt::info!(
            "t={=u64} us raw={:?} angle_deg={:?} diag={:?} MAG_RAW={:?} diag_valida_angle_mag={=bool}",
            timestamp,
            angle,
            degrees,
            diagnostics,
            magnitude,
            diagnostic_allows_measurements
        );

        counters.samples += 1;
        if counters.samples.is_multiple_of(SAMPLES_PER_REPORT) {
            defmt::info!("t={=u64} us counters={:?}", timestamp, counters);
        }

        let elapsed = timer.get_counter().ticks().wrapping_sub(timestamp);
        timer.delay_us(SAMPLE_PERIOD_US.saturating_sub(elapsed) as u32);
    }
}
