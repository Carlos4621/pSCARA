use core::fmt::Debug;

use as5048a::{As5048a, DriverError, ProtocolError, registers::COUNTS_PER_REVOLUTION};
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

const SAMPLE_PERIOD_MS: u32 = 50;
const STARTUP_DELAY_MS: u32 = 100;
const SAMPLE_PERIOD_US: u64 = SAMPLE_PERIOD_MS as u64 * 1_000;
const SAMPLES_PER_REPORT: u64 = 1_000 / SAMPLE_PERIOD_MS as u64;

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
    encoder: u8,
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
        let diagnostics = self
            .record_read(timestamp, "DIAGNOSTICS", diagnostics)
            .map(Diagnostics::from);
        let magnitude = self.record_read(timestamp, "MAGNITUDE", magnitude);
        let diagnostic_allows_measurements = diagnostics.as_ref().is_some_and(|d| d.ocf && !d.cof);
        let degrees = angle
            .filter(|_| diagnostic_allows_measurements)
            .map(|raw| f64::from(raw) * 360.0 / f64::from(COUNTS_PER_REVOLUTION));

        if diagnostics
            .as_ref()
            .is_some_and(|d| !d.ocf || d.cof || d.comp_low || d.comp_high)
        {
            self.invalid_magnetic_diagnostics += 1;
        }
        defmt::info!(
            "ENC{=u8} t={=u64} us raw={:?} angle_deg={:?} diag={:?} MAG_RAW={:?} diag_valida_angle_mag={=bool}",
            self.encoder,
            timestamp,
            angle,
            degrees,
            diagnostics,
            magnitude,
            diagnostic_allows_measurements
        );

        self.samples += 1;
        if self.samples.is_multiple_of(SAMPLES_PER_REPORT) {
            defmt::info!(
                "ENC{=u8} t={=u64} us counters={:?}",
                self.encoder,
                timestamp,
                self
            );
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
    let shared = SharedSpiBus::new(spi);
    let mut encoder1 = As5048a::new(As5048aSpiDevice::new(&shared, cs1, delay), delay);
    let mut encoder2 = As5048a::new(As5048aSpiDevice::new(&shared, cs2, delay), delay);
    let mut counters1 = Counters {
        encoder: 1,
        ..Counters::default()
    };
    let mut counters2 = Counters {
        encoder: 2,
        ..Counters::default()
    };

    defmt::info!("Encoder dual bring-up");
    defmt::info!("SPI0: {=u32} Hz, MODE_1, 16 bits", baud_rate.to_Hz());
    defmt::info!("MISO=GP16 MOSI=GP19 SCK=GP18");
    defmt::info!("CSn1=GP17 CSn2=GP20, reposo HIGH");
    defmt::info!("Drivers desactivados: GP6 HIGH, STEP1 y STEP2 LOW");

    delay.delay_ms(STARTUP_DELAY_MS);
    for (timestamp, result, counters) in [
        (
            timer.get_counter().ticks(),
            encoder1.clear_error(),
            &mut counters1,
        ),
        (
            timer.get_counter().ticks(),
            encoder2.clear_error(),
            &mut counters2,
        ),
    ] {
        match result {
            Ok(raw) => defmt::info!(
                "ENC{=u8} t={=u64} us Error register: {=u16:#06x}",
                counters.encoder,
                timestamp,
                raw
            ),
            Err(error) => counters.record_error(timestamp, "clear_error", &error),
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
        let angle1 = encoder1.read_angle();
        let timestamp2 = timer.get_counter().ticks();
        let angle2 = encoder2.read_angle();
        let diagnostics1 = encoder1.read_diagnostics();
        let diagnostics2 = encoder2.read_diagnostics();
        let magnitude1 = encoder1.read_magnitude();
        let magnitude2 = encoder2.read_magnitude();

        counters1.record_sample(timestamp1, angle1, diagnostics1, magnitude1);
        counters2.record_sample(timestamp2, angle2, diagnostics2, magnitude2);

        let elapsed = timer.get_counter().ticks().wrapping_sub(timestamp1);
        timer.delay_us(SAMPLE_PERIOD_US.saturating_sub(elapsed) as u32);
    }
}
