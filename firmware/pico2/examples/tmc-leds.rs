#![no_std]
#![no_main]

use defmt_rtt as _;
use embedded_hal::{
    delay::DelayNs,
    digital::{OutputPin, PinState as OutputState},
};
use panic_probe as _;
use rp235x_hal::{self as hal, clocks::init_clocks_and_plls, entry, gpio::PinState, pac};

const HALF_PERIOD_MS: u32 = 500;

#[unsafe(link_section = ".start_block")]
#[used]
static IMAGE_DEF: hal::block::ImageDef = hal::block::ImageDef::secure_exe();

#[unsafe(link_section = ".bi_entries")]
#[used]
static PICOTOOL_ENTRIES: [hal::binary_info::EntryAddr; 2] = [
    hal::binary_info::rp_program_name!(c"tmc-leds"),
    hal::binary_info::rp_program_description!(c"Pico 2 TMC2209 LED test (motor outputs disabled)"),
];

#[entry]
fn main() -> ! {
    let mut pac = pac::Peripherals::take().unwrap();
    let sio = hal::Sio::new(pac.SIO);
    let pins = hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );

    // EN es activo en bajo en el TMC2209. Mantenerlo alto durante toda la prueba.
    let _enable = pins.gpio6.into_push_pull_output_in_state(PinState::High);
    let mut step_1 = pins.gpio2.into_push_pull_output_in_state(PinState::Low);
    let mut dir_1 = pins.gpio3.into_push_pull_output_in_state(PinState::Low);
    let mut step_2 = pins.gpio4.into_push_pull_output_in_state(PinState::Low);
    let mut dir_2 = pins.gpio5.into_push_pull_output_in_state(PinState::Low);

    let mut watchdog = hal::Watchdog::new(pac.WATCHDOG);
    let clocks = init_clocks_and_plls(
        12_000_000,
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut watchdog,
    )
    .unwrap();
    let mut timer = hal::Timer::new_timer0(pac.TIMER0, &mut pac.RESETS, &clocks);

    loop {
        // DIR bajo enciende F (verde), DIR alto enciende B (rojo).
        for direction in [OutputState::Low, OutputState::High] {
            dir_1.set_state(direction).unwrap();
            dir_2.set_state(direction).unwrap();
            timer.delay_ms(HALF_PERIOD_MS);

            // S (amarillo) permanece encendido mientras STEP está alto.
            step_1.set_high().unwrap();
            step_2.set_high().unwrap();
            timer.delay_ms(HALF_PERIOD_MS);
            step_1.set_low().unwrap();
            step_2.set_low().unwrap();
        }
    }
}
