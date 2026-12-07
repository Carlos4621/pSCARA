#![no_std]
#![no_main]

#[cfg(all(
    feature = "encoder-bringup",
    any(
        feature = "motor-bringup",
        feature = "motion-controller-bench",
        feature = "planner-stages-bench",
        feature = "transition-estimation-bench",
        feature = "wokwi-test"
    )
))]
compile_error!("encoder-bringup no se puede combinar con otros bancos de pruebas");

#[cfg(all(feature = "encoder-bringup", feature = "adafruit-feather-rp2350"))]
compile_error!("encoder-bringup requiere el mapa de pines de la Pico 2");

#[cfg(any(feature = "encoder-bringup", feature = "motor-feedback-bringup"))]
mod as5048a_spi_device;
#[cfg(any(feature = "encoder-bringup", feature = "motor-feedback-bringup"))]
mod encoder_monitor;
#[cfg(feature = "motor-feedback-bringup")]
mod motor_feedback_bringup;
#[cfg(feature = "motor-feedback-bringup")]
mod motor_feedback_scale;

#[cfg(all(
    feature = "motor-feedback-bringup",
    any(
        feature = "encoder-bringup",
        feature = "motor-bringup",
        feature = "motion-controller-bench",
        feature = "planner-stages-bench",
        feature = "transition-estimation-bench",
        feature = "wokwi-test",
        feature = "adafruit-feather-rp2350"
    )
))]
compile_error!("motor-feedback-bringup requiere la Pico 2 y es un banco independiente");
#[cfg(feature = "encoder-bringup")]
mod encoder_bringup;

#[cfg(all(
    feature = "motor-bringup",
    any(feature = "motion-controller-bench", feature = "wokwi-test")
))]
compile_error!(
    "motor-bringup no se puede combinar con los bancos del controlador, watchdog o Wokwi"
);
#[cfg(all(feature = "motor-bringup", feature = "adafruit-feather-rp2350"))]
compile_error!("motor-bringup requiere el mapa de pines de la Pico 2");

#[cfg(not(any(
    feature = "motion-controller-bench",
    feature = "motor-bringup",
    feature = "motor-feedback-bringup",
    feature = "wokwi-test"
)))]
#[cfg(not(feature = "encoder-bringup"))]
mod benchmark;
#[cfg(feature = "wokwi-pio-test")]
#[cfg(not(feature = "encoder-bringup"))]
mod cpu_executor;
#[cfg(not(feature = "wokwi-pio-test"))]
#[cfg(not(feature = "encoder-bringup"))]
mod dma_command_buffer;
#[cfg(not(feature = "wokwi-pio-test"))]
#[allow(
    dead_code,
    reason = "la prueba de banco usa el ejecutor DMA por bloques"
)]
#[cfg(not(feature = "encoder-bringup"))]
mod dma_executor;
#[cfg(not(feature = "wokwi-pio-test"))]
#[cfg(not(feature = "encoder-bringup"))]
mod dma_pair;
#[cfg(all(
    any(
        feature = "motion-controller-bench",
        feature = "motor-bringup",
        feature = "motor-feedback-bringup"
    ),
    not(feature = "wokwi-test")
))]
#[cfg(not(feature = "encoder-bringup"))]
mod driver_enable;
#[cfg(all(
    feature = "motion-controller-bench",
    not(any(
        feature = "driver-enable-bench",
        feature = "motor-bringup",
        feature = "motor-feedback-bringup",
        feature = "watchdog-bench",
        feature = "wokwi-test"
    ))
))]
#[cfg(not(feature = "encoder-bringup"))]
mod motion_controller_bench;
#[cfg(all(
    feature = "motor-bringup",
    not(any(feature = "motion-controller-bench", feature = "wokwi-test"))
))]
#[cfg(not(feature = "encoder-bringup"))]
mod motor_bringup;
#[cfg(all(
    any(
        feature = "motion-controller-bench",
        feature = "motor-bringup",
        feature = "motor-feedback-bringup"
    ),
    not(any(feature = "watchdog-bench", feature = "wokwi-test"))
))]
#[cfg(not(feature = "encoder-bringup"))]
mod rp2350_motion_controller;
#[cfg(not(feature = "wokwi-pio-test"))]
#[cfg(not(feature = "encoder-bringup"))]
mod streaming_dma_executor;
#[cfg(all(
    feature = "transition-estimation-bench",
    not(any(
        feature = "motion-controller-bench",
        feature = "motor-bringup",
        feature = "wokwi-test"
    ))
))]
#[cfg(not(feature = "encoder-bringup"))]
mod transition_estimation_benchmark;
#[cfg(all(feature = "watchdog-bench", not(feature = "wokwi-test")))]
#[cfg(not(feature = "encoder-bringup"))]
mod watchdog_bench;
#[cfg(all(
    any(
        feature = "watchdog-bench",
        feature = "motor-bringup",
        feature = "motor-feedback-bringup"
    ),
    not(feature = "wokwi-test")
))]
#[cfg(not(feature = "encoder-bringup"))]
mod watchdog_config;
#[cfg(feature = "wokwi-test")]
#[cfg(not(feature = "encoder-bringup"))]
mod wokwi_test;

#[cfg(not(any(
    feature = "motion-controller-bench",
    feature = "motor-bringup",
    feature = "motor-feedback-bringup",
    feature = "wokwi-test"
)))]
#[cfg(not(feature = "encoder-bringup"))]
use benchmark::{
    SYNTHETIC_INITIAL_LEVELS, command_checksum, measure_execution, synthetic_step_commands,
};
// Estas variantes seleccionan otro banco aunque la dependencia quede activada.
#[cfg(all(
    feature = "motion-controller-bench",
    any(feature = "watchdog-bench", feature = "wokwi-test")
))]
#[cfg(not(feature = "encoder-bringup"))]
use controller as _;
use defmt_rtt as _;
#[cfg(not(feature = "wokwi-pio-test"))]
#[cfg(not(feature = "encoder-bringup"))]
use dma_command_buffer::DmaCommandBuffer;
#[cfg(not(any(
    feature = "motion-controller-bench",
    feature = "motor-bringup",
    feature = "motor-feedback-bringup",
    feature = "wokwi-test"
)))]
#[cfg(not(feature = "encoder-bringup"))]
use embedded_hal::delay::DelayNs;
#[cfg(all(
    feature = "motion-controller-bench",
    not(any(
        feature = "driver-enable-bench",
        feature = "motor-bringup",
        feature = "motor-feedback-bringup",
        feature = "watchdog-bench",
        feature = "wokwi-test"
    ))
))]
#[cfg(not(feature = "encoder-bringup"))]
use embedded_hal::digital::InputPin;
#[cfg(not(any(
    feature = "motor-bringup",
    feature = "motor-feedback-bringup",
    feature = "watchdog-bench",
    feature = "wokwi-test"
)))]
#[cfg(not(feature = "encoder-bringup"))]
use embedded_hal::digital::OutputPin;
#[cfg(not(any(
    feature = "motion-controller-bench",
    feature = "motor-bringup",
    feature = "motor-feedback-bringup",
    feature = "wokwi-test"
)))]
#[cfg(not(feature = "encoder-bringup"))]
use executor::{PioCommandWord, PioExecutionConfig, prepare_pio_trajectory};
#[cfg(not(any(
    feature = "motion-controller-bench",
    feature = "motor-bringup",
    feature = "motor-feedback-bringup",
    feature = "wokwi-test"
)))]
#[cfg(not(feature = "encoder-bringup"))]
use kinematics::JointAngles;
use panic_probe as _;
#[cfg(not(any(
    feature = "motion-controller-bench",
    feature = "motor-bringup",
    feature = "motor-feedback-bringup",
    feature = "wokwi-test"
)))]
#[cfg(not(feature = "encoder-bringup"))]
use planner::{
    CoordinatedJointPathProfiles, JointAccelerationLimits, JointToStepsConverter,
    JointVelocityLimits, PinOperationBatch, StepDirTiming, StepDirection, StepTimeBase,
    TimedCoordinatedJointPathProfiles,
};
#[cfg(not(feature = "wokwi-pio-test"))]
#[cfg(not(feature = "encoder-bringup"))]
use rp235x_hal::dma::DMAExt;
#[cfg(not(feature = "wokwi-test"))]
#[cfg(not(feature = "encoder-bringup"))]
use rp235x_hal::gpio::PinState as GpioPinState;
use rp235x_hal::{self as hal, entry};
#[cfg(not(feature = "encoder-bringup"))]
use rp235x_hal::{Clock, clocks::init_clocks_and_plls, gpio::FunctionPio0, pac, pio::PIOExt};
#[cfg(not(feature = "wokwi-pio-test"))]
#[cfg(not(feature = "encoder-bringup"))]
use streaming_dma_executor::StreamingDmaExecutor;
#[cfg(feature = "encoder-bringup")]
use {executor as _, pio_proc as _};

const XOSC_HZ: u32 = 12_000_000;
#[cfg(not(feature = "encoder-bringup"))]
const PIO_HZ: u32 = 1_000_000;
#[cfg(not(feature = "encoder-bringup"))]
const BLOCK_CAPACITY: usize = 128;
#[cfg(all(
    not(feature = "wokwi-test"),
    any(
        not(feature = "adafruit-feather-rp2350"),
        feature = "driver-enable-bench",
        feature = "motor-bringup",
        feature = "motor-feedback-bringup",
        feature = "watchdog-bench"
    )
))]
#[cfg(not(feature = "encoder-bringup"))]
const ENABLE_ACTIVE_LOW: bool = true;
#[cfg(not(any(
    feature = "motion-controller-bench",
    feature = "motor-bringup",
    feature = "motor-feedback-bringup",
    feature = "wokwi-test"
)))]
#[cfg(not(feature = "encoder-bringup"))]
const PULSE_COUNT: usize = 10_000;
#[cfg(not(any(
    feature = "driver-enable-bench",
    feature = "motor-bringup",
    feature = "motor-feedback-bringup",
    feature = "watchdog-bench",
    feature = "wokwi-test"
)))]
#[cfg(not(feature = "encoder-bringup"))]
const PREPARED_CAPACITY: usize = 8_192;
#[cfg(not(any(
    feature = "motion-controller-bench",
    feature = "motor-bringup",
    feature = "motor-feedback-bringup",
    feature = "wokwi-test"
)))]
#[cfg(not(feature = "encoder-bringup"))]
const BENCH_SEPARATION_MS: u32 = 1_000;
#[cfg(feature = "wokwi-test")]
#[cfg(not(feature = "encoder-bringup"))]
const _: () = {
    assert!(PIO_HZ as u64 == scara_wokwi::PIO_HZ);
    assert!(BLOCK_CAPACITY == scara_wokwi::BLOCK_WORDS);
};

#[unsafe(link_section = ".start_block")]
#[used]
static IMAGE_DEF: hal::block::ImageDef = hal::block::ImageDef::secure_exe();

#[unsafe(link_section = ".bi_entries")]
#[used]
static PICOTOOL_ENTRIES: [hal::binary_info::EntryAddr; 3] = [
    hal::binary_info::rp_cargo_bin_name!(),
    hal::binary_info::rp_cargo_version!(),
    #[cfg(feature = "encoder-bringup")]
    hal::binary_info::rp_program_description!(c"SCARA Pico 2 AS5048A encoder bring-up"),
    #[cfg(not(feature = "encoder-bringup"))]
    #[cfg(all(feature = "adafruit-feather-rp2350", not(feature = "wokwi-test")))]
    hal::binary_info::rp_program_description!(
        c"SCARA STEP/DIR performance benchmark (Adafruit Feather RP2350, A0-A3)"
    ),
    #[cfg(not(feature = "encoder-bringup"))]
    #[cfg(not(any(
        feature = "adafruit-feather-rp2350",
        feature = "motor-bringup",
        feature = "wokwi-test"
    )))]
    hal::binary_info::rp_program_description!(c"SCARA STEP/DIR performance benchmark"),
    #[cfg(not(feature = "encoder-bringup"))]
    #[cfg(all(
        feature = "motor-bringup",
        not(any(feature = "adafruit-feather-rp2350", feature = "wokwi-test"))
    ))]
    hal::binary_info::rp_program_description!(c"SCARA Pico 2 motor bring-up"),
    #[cfg(not(feature = "encoder-bringup"))]
    #[cfg(feature = "wokwi-test")]
    hal::binary_info::rp_program_description!(c"SCARA Pico 2 STEP/DIR capture scenarios"),
];

#[cfg(feature = "encoder-bringup")]
#[entry]
fn main() -> ! {
    encoder_bringup::run(XOSC_HZ)
}

#[cfg(not(feature = "encoder-bringup"))]
#[entry]
fn main() -> ! {
    let mut pac = pac::Peripherals::take().unwrap();
    let mut watchdog = hal::Watchdog::new(pac.WATCHDOG);
    let clocks = init_clocks_and_plls(
        XOSC_HZ,
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut watchdog,
    )
    .expect("no se pudieron inicializar los relojes");
    let system_clock_hz = clocks.system_clock.freq().to_Hz();
    #[cfg(feature = "wokwi-test")]
    assert_eq!(system_clock_hz, scara_wokwi::SYSTEM_CLOCK_HZ);
    assert!(system_clock_hz.is_multiple_of(PIO_HZ));
    let divisor = u16::try_from(system_clock_hz / PIO_HZ).unwrap();
    assert_ne!(divisor, 0);
    let timer = hal::Timer::new_timer0(pac.TIMER0, &mut pac.RESETS, &clocks);
    let sio = hal::Sio::new(pac.SIO);
    let pins = hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );
    #[cfg(all(
        not(feature = "wokwi-test"),
        any(
            not(feature = "adafruit-feather-rp2350"),
            feature = "driver-enable-bench",
            feature = "motor-bringup",
            feature = "watchdog-bench"
        )
    ))]
    let _enable_pin = {
        let disabled = if cfg!(any(
            feature = "watchdog-bench",
            feature = "motor-bringup",
            feature = "motor-feedback-bringup"
        )) || ENABLE_ACTIVE_LOW
        {
            GpioPinState::High
        } else {
            GpioPinState::Low
        };
        let mut pin = pins.gpio6.into_push_pull_output_in_state(disabled);
        pin.set_input_enable(true);
        pin
    };
    defmt::info!(
        "clk_sys={} Hz, PIO={} Hz, divisor={}",
        system_clock_hz,
        PIO_HZ,
        divisor
    );
    // PIO usa cuatro GPIO consecutivos, en el orden STEP 1, DIR 1, STEP 2, DIR 2.
    #[cfg(all(feature = "adafruit-feather-rp2350", not(feature = "wokwi-test")))]
    let (_status_led, step_1, dir_1, step_2, dir_2) = (
        pins.gpio7,
        pins.gpio26,
        pins.gpio27,
        pins.gpio28,
        pins.gpio29,
    );
    #[cfg(not(any(feature = "adafruit-feather-rp2350", feature = "wokwi-test")))]
    let (_status_led, step_1, dir_1, step_2, dir_2) =
        (pins.gpio25, pins.gpio2, pins.gpio3, pins.gpio4, pins.gpio5);
    #[cfg(feature = "wokwi-test")]
    let (marker_pin, step_1, dir_1, step_2, dir_2) =
        (pins.gpio6, pins.gpio2, pins.gpio3, pins.gpio4, pins.gpio5);
    #[cfg(not(any(
        feature = "motor-bringup",
        feature = "motor-feedback-bringup",
        feature = "watchdog-bench",
        feature = "wokwi-test"
    )))]
    let mut led = _status_led.into_push_pull_output_in_state(GpioPinState::Low);
    let output_gpios = [
        step_1.id().num,
        dir_1.id().num,
        step_2.id().num,
        dir_2.id().num,
    ];
    let mut step_1 = step_1.into_function::<FunctionPio0>();
    let _dir_1 = dir_1.into_function::<FunctionPio0>();
    let mut step_2 = step_2.into_function::<FunctionPio0>();
    let _dir_2 = dir_2.into_function::<FunctionPio0>();
    step_1.set_input_enable(true);
    step_2.set_input_enable(true);

    let (mut pio, sm0, _sm1, _, _) = pac.PIO0.split(&mut pac.RESETS);
    let program = pio_proc::pio_file!(
        "../../crates/executor/pio/step_dir.pio",
        select_program("step_dir")
    );
    let installed = pio.install(&program.program).unwrap();
    #[cfg(feature = "wokwi-pio-test")]
    let executor = cpu_executor::CpuExecutor::new(sm0, installed, output_gpios, divisor);
    #[cfg(not(feature = "wokwi-pio-test"))]
    let executor = {
        let dma = pac.DMA.split(&mut pac.RESETS);
        let storage_a =
            cortex_m::singleton!(: [u32; BLOCK_CAPACITY] = [0; BLOCK_CAPACITY]).unwrap();
        let storage_b =
            cortex_m::singleton!(: [u32; BLOCK_CAPACITY] = [0; BLOCK_CAPACITY]).unwrap();
        StreamingDmaExecutor::new(
            sm0,
            installed,
            dma.ch0,
            dma.ch1,
            DmaCommandBuffer::new(storage_a),
            DmaCommandBuffer::new(storage_b),
            output_gpios,
            divisor,
        )
    };

    #[cfg(feature = "wokwi-test")]
    {
        use hal::pio::{PIOBuilder, PinDir, PinState, ShiftDirection};

        let marker = marker_pin.into_function::<FunctionPio0>().id().num;
        let program = pio_proc::pio_asm!("pull block", "out pins, 1");
        let installed = pio.install(&program.program).unwrap();
        let (mut marker_sm, _, mut marker_tx) = PIOBuilder::from_installed_program(installed)
            .out_pins(marker, 1)
            .out_shift_direction(ShiftDirection::Right)
            .clock_divisor_fixed_point(divisor, 0)
            .build(_sm1);
        marker_sm.set_pins([(marker, PinState::Low)]);
        marker_sm.set_pindirs([(marker, PinDir::Output)]);
        let _marker_sm = marker_sm.start();
        wokwi_test::run(executor, pio, timer, |high| {
            assert!(marker_tx.write(u32::from(high)));
        });
    }
    #[cfg(all(feature = "watchdog-bench", not(feature = "wokwi-test")))]
    watchdog_bench::run(
        (executor, pio, timer),
        watchdog,
        pac.PSM,
        _enable_pin,
        pins.gpio8.into_push_pull_output_in_state(GpioPinState::Low),
    );
    #[cfg(all(
        feature = "motor-bringup",
        not(any(feature = "motion-controller-bench", feature = "wokwi-test"))
    ))]
    motor_bringup::run(
        (executor, pio, timer),
        watchdog,
        pac.PSM,
        _enable_pin,
        u64::from(system_clock_hz),
    );
    #[cfg(feature = "motor-feedback-bringup")]
    {
        use embedded_hal::spi::MODE_1;
        use hal::fugit::RateExtU32;
        use hal::gpio::FunctionSpi;

        let mut cs1 = pins
            .gpio17
            .into_push_pull_output_in_state(GpioPinState::High);
        let mut cs2 = pins
            .gpio20
            .into_push_pull_output_in_state(GpioPinState::High);
        cs1.set_input_enable(true);
        cs2.set_input_enable(true);
        let miso = pins.gpio16.into_function::<FunctionSpi>();
        let sck = pins.gpio18.into_function::<FunctionSpi>();
        let mosi = pins.gpio19.into_function::<FunctionSpi>();
        let spi = hal::Spi::<_, _, _, 16>::new(pac.SPI0, (mosi, miso, sck)).init(
            &mut pac.RESETS,
            clocks.peripheral_clock.freq(),
            1_u32.MHz(),
            MODE_1,
        );
        motor_feedback_bringup::run(
            (executor, pio, timer),
            watchdog,
            pac.PSM,
            _enable_pin,
            u64::from(system_clock_hz),
            (spi, cs1, cs2),
        );
    }
    #[cfg(not(any(
        feature = "motor-bringup",
        feature = "motor-feedback-bringup",
        feature = "watchdog-bench",
        feature = "wokwi-test"
    )))]
    {
        #[cfg(feature = "driver-enable-bench")]
        rp2350_motion_controller::driver_enable_bench::run(
            (executor, pio, timer),
            u64::from(system_clock_hz),
            _enable_pin,
            if ENABLE_ACTIVE_LOW {
                driver_enable::EnablePolarity::ActiveLow
            } else {
                driver_enable::EnablePolarity::ActiveHigh
            },
            [1 << output_gpios[0], 1 << output_gpios[2]],
            // Solo se lee la entrada de los pads. El controlador conserva sus salidas.
            || unsafe { (*pac::SIO::ptr()).gpio_in().read().bits() },
        );
        #[cfg(all(
            feature = "motion-controller-bench",
            not(feature = "driver-enable-bench")
        ))]
        motion_controller_bench::run((executor, pio, timer), u64::from(system_clock_hz), || {
            let first_low = step_1.as_input().is_low().unwrap();
            let second_low = step_2.as_input().is_low().unwrap();
            first_low && second_low
        });
        #[cfg(not(feature = "motion-controller-bench"))]
        run_benchmark(executor, pio, timer);
        led.set_high().unwrap();
    }
    #[cfg(any(
        not(any(
            feature = "watchdog-bench",
            feature = "motor-bringup",
            feature = "motor-feedback-bringup"
        )),
        feature = "wokwi-test"
    ))]
    loop {
        cortex_m::asm::wfi();
    }
}

#[cfg(not(feature = "encoder-bringup"))]
#[cfg(not(any(
    feature = "motion-controller-bench",
    feature = "motor-bringup",
    feature = "motor-feedback-bringup",
    feature = "wokwi-test"
)))]
fn run_benchmark(
    mut executor: StreamingDmaExecutor,
    mut pio: hal::pio::PIO<pac::PIO0>,
    mut timer: hal::timer::Timer<hal::timer::CopyableTimer0>,
) {
    #[cfg(feature = "transition-estimation-bench")]
    transition_estimation_benchmark::enable_cycle_counter();

    defmt::info!("DMA/PIO sintetico: {} pulsos por motor", PULSE_COUNT);
    for frequency in [1_000u64, 5_000, 10_000, 20_000, 50_000] {
        let half_period_cycles = u64::from(PIO_HZ) / (2 * frequency);
        defmt::info!(
            "Frecuencia solicitada={} Hz, semiperiodo={} ciclos",
            frequency,
            half_period_cycles
        );
        match synthetic_step_commands(PULSE_COUNT, half_period_cycles) {
            Ok(commands) => {
                executor = measure_execution(
                    executor,
                    &mut pio,
                    &timer,
                    commands,
                    SYNTHETIC_INITIAL_LEVELS,
                );
            }
            Err(error) => defmt::warn!(
                "Generacion sintetica fallida: {:?}",
                defmt::Debug2Format(&error)
            ),
        }
        timer.delay_ms(BENCH_SEPARATION_MS);
    }

    let config = PioExecutionConfig {
        timebase: StepTimeBase::new(100_000).unwrap(),
        timing: StepDirTiming::new(10_000, 10_000, 10_000, 10_000).unwrap(),
        pio_frequency_hz: u64::from(PIO_HZ),
        initial_first_direction: StepDirection::Negative,
        initial_second_direction: StepDirection::Positive,
        first_positive_is_high: true,
        second_positive_is_high: true,
    };
    let steps_per_radian = (200.0 * 16.0 * 4.0) / core::f64::consts::TAU;
    let converter = JointToStepsConverter::new(steps_per_radian, steps_per_radian).unwrap();
    let points = [
        JointAngles::new(0.0, 0.0).unwrap(),
        JointAngles::new(1.0, -0.75).unwrap(),
    ];
    let speeds = [0.0; 2];
    let acceleration_limits = JointAccelerationLimits::new(10.0, 10.0).unwrap();
    let mut boundaries = [0; 2];
    let mut operations = [PinOperationBatch::new(0); 64];
    let storage = cortex_m::singleton!(: [PioCommandWord; PREPARED_CAPACITY] =
        [PioCommandWord::END; PREPARED_CAPACITY])
    .unwrap();

    defmt::info!("Planificador: {} micropasos/rad", steps_per_radian);
    for velocity in [0.5, 1.0, 2.0, 4.0] {
        defmt::info!("Limite de velocidad={} rad/s", velocity);
        let velocity_limits = JointVelocityLimits::new(velocity, velocity).unwrap();
        let profiles = match CoordinatedJointPathProfiles::new(
            &points,
            &speeds,
            &velocity_limits,
            &acceleration_limits,
        )
        .and_then(TimedCoordinatedJointPathProfiles::new)
        {
            Ok(profiles) => profiles,
            Err(error) => {
                defmt::warn!(
                    "Construccion de perfiles fallida: {:?}",
                    defmt::Debug2Format(&error)
                );
                continue;
            }
        };

        let preparation_started = timer.get_counter().ticks();
        let prepared = match prepare_pio_trajectory(
            profiles,
            converter,
            config,
            &mut boundaries,
            &mut operations,
            storage,
        ) {
            Ok(prepared) => prepared,
            Err(error) => {
                defmt::warn!("Preparacion fallida: {:?}", defmt::Debug2Format(&error));
                continue;
            }
        };
        let preparation_elapsed = timer
            .get_counter()
            .ticks()
            .wrapping_sub(preparation_started);
        defmt::info!(
            "Preparacion={} us, palabras={}, ciclos={}, duracion={} s",
            preparation_elapsed,
            prepared.len(),
            prepared.frame_cycles(),
            prepared.duration_seconds(),
        );
        defmt::info!("Checksum PIO={}", command_checksum(prepared.commands()));

        defmt::info!("Trayectoria con palabras preparadas en RAM");
        executor = measure_execution(
            executor,
            &mut pio,
            &timer,
            prepared.iter(),
            prepared.initial_levels(),
        );
        #[cfg(feature = "transition-estimation-bench")]
        transition_estimation_benchmark::measure(profiles, converter, config.timebase)
            .expect("fallo al comparar las busquedas de transiciones");

        #[cfg(feature = "planner-stages-bench")]
        benchmark::measure_planner_stages(
            &timer,
            profiles,
            converter,
            config,
            &mut boundaries,
            &mut operations,
        )
        .expect("fallo al medir las etapas del planificador");

        timer.delay_ms(BENCH_SEPARATION_MS);
    }

    defmt::info!("Benchmark terminado");
}
