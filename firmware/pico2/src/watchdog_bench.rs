use core::sync::atomic::{AtomicU32, Ordering};

use embedded_hal::{delay::DelayNs, digital::OutputPin};
use executor::{PioCommandWord, PioExecutionConfig, PreparedPioTrajectory, prepare_pio_trajectory};
use kinematics::JointAngles;
use planner::{
    CoordinatedJointPathProfiles, JointAccelerationLimits, JointToStepsConverter,
    JointVelocityLimits, PinOperationBatch, StepDirTiming, StepDirection, StepTimeBase,
    TimedCoordinatedJointPathProfiles,
};
use rp235x_hal::{
    Watchdog,
    fugit::MicrosDurationU32,
    pac,
    pio::PIO,
    timer::{CopyableTimer0, Timer},
    watchdog::ScratchRegister::Scratch0,
};

use crate::{
    PIO_HZ,
    driver_enable::{DriverEnable, EnablePolarity},
    streaming_dma_executor::{StreamingDmaExecutor, StreamingPoll},
};

const WATCHDOG_US: u32 = 100_000;
const PREPARATION_WATCHDOG_US: u32 = 5_000_000;
const CHECK_INTERVAL_US: u32 = 10_000;
const TEST_A_DURATION_US: u64 = 3_000_000;
const BLOCK_AFTER_US: u64 = 250_000;
const MOTION_TIMEOUT_US: u64 = 2_000_000;
const SIGNAL_TIMING_NS: u64 = 10_000;
const SETUP_GUARD_US: u64 = SIGNAL_TIMING_NS.div_ceil(1_000) + 1;
const STORAGE_CAPACITY: usize = 512;
const ENABLE_MASK: u32 = 1 << 6;

const TEST_A: u32 = 0x5343_4101;
const STOPPED: u32 = 0x5343_4102;
const PREPARING_B: u32 = 0x5343_4103;
const RUNNING_B: u32 = 0x5343_4104;
const BLOCKED_B: u32 = 0x5343_4105;
const AUTHORIZE_B: u32 = 0x5343_4152;

// El depurador escribe en RAM. El arranque y la espera descartan órdenes anteriores.
#[unsafe(no_mangle)]
static WATCHDOG_BENCH_AUTHORIZE_B: AtomicU32 = AtomicU32::new(0);

pub fn run(
    (mut executor, mut pio, mut timer): (
        StreamingDmaExecutor,
        PIO<pac::PIO0>,
        Timer<CopyableTimer0>,
    ),
    mut watchdog: Watchdog,
    psm: pac::PSM,
    enable_pin: impl OutputPin,
    mut block_marker: impl OutputPin,
) -> ! {
    let mut driver = DriverEnable::new(enable_pin, EnablePolarity::ActiveLow).unwrap();
    let reason = watchdog_registers().reason().read();
    let previous_phase = watchdog.read_scratch(Scratch0);
    start_watchdog(&mut watchdog, &psm, WATCHDOG_US);
    check_disabled(&driver);

    match (reason.timer().bit(), reason.force().bit(), previous_phase) {
        (false, false, 0 | STOPPED) => {
            watchdog.write_scratch(Scratch0, TEST_A);
            defmt::info!("Prueba A: ENABLE desactivado, watchdog de 100 ms durante 3 s");
            let started = timer.get_counter().ticks();
            loop {
                timer.delay_us(CHECK_INTERVAL_US);
                check_disabled(&driver);
                let time_left = watchdog_registers().ctrl().read().time().bits();
                assert!(
                    (1..WATCHDOG_US).contains(&time_left),
                    "el contador del watchdog debe decrementar entre recargas"
                );
                watchdog.feed();
                if timer.get_counter().ticks().wrapping_sub(started) >= TEST_A_DURATION_US {
                    break;
                }
            }
            defmt::info!("Prueba A: 3 s sin reinicio con ENABLE desactivado");
        }
        (true, false, BLOCKED_B) => {
            defmt::info!("Prueba B: reinicio por expiracion del watchdog, ENABLE desactivado");
        }
        (timer_reset, forced_reset, phase) => {
            defmt::warn!(
                "Reinicio inesperado: fase=0x{=u32:x}, watchdog_timer={}, watchdog_force={}",
                phase,
                timer_reset,
                forced_reset
            );
        }
    }

    let storage = cortex_m::singleton!(: [PioCommandWord; STORAGE_CAPACITY] =
        [PioCommandWord::END; STORAGE_CAPACITY])
    .unwrap();
    loop {
        watchdog.write_scratch(Scratch0, STOPPED);
        WATCHDOG_BENCH_AUTHORIZE_B.store(0, Ordering::Relaxed);
        defmt::info!(
            "ENABLE desactivado; autoriza B por SWD escribiendo 0x{=u32:x} en 0x{=u32:x}",
            AUTHORIZE_B,
            WATCHDOG_BENCH_AUTHORIZE_B.as_ptr() as u32
        );
        loop {
            check_disabled(&driver);
            if WATCHDOG_BENCH_AUTHORIZE_B.load(Ordering::Relaxed) == AUTHORIZE_B {
                WATCHDOG_BENCH_AUTHORIZE_B.store(0, Ordering::Relaxed);
                break;
            }
            watchdog.feed();
            timer.delay_us(CHECK_INTERVAL_US);
        }
        executor = run_test_b(
            (executor, &mut pio, &timer),
            &mut watchdog,
            &psm,
            &mut driver,
            &mut block_marker,
            storage,
        );
    }
}

fn run_test_b(
    (executor, pio, timer): (
        StreamingDmaExecutor,
        &mut PIO<pac::PIO0>,
        &Timer<CopyableTimer0>,
    ),
    watchdog: &mut Watchdog,
    psm: &pac::PSM,
    driver: &mut DriverEnable<impl OutputPin>,
    block_marker: &mut impl OutputPin,
    storage: &mut [PioCommandWord],
) -> StreamingDmaExecutor {
    watchdog.write_scratch(Scratch0, PREPARING_B);
    start_watchdog(watchdog, psm, PREPARATION_WATCHDOG_US);
    let trajectory = prepare_trajectory(storage);
    let required_us = BLOCK_AFTER_US + u64::from(WATCHDOG_US);
    assert!(
        trajectory.frame_cycles() > required_us * u64::from(PIO_HZ) / 1_000_000,
        "la trayectoria debe durar más que la supervisión y el timeout del watchdog"
    );
    check_disabled(driver);
    defmt::info!(
        "Prueba B: trayectoria en RAM, {} palabras, {} ciclos PIO",
        trajectory.len(),
        trajectory.frame_cycles()
    );
    let initial_levels = trajectory.initial_levels();

    watchdog.write_scratch(Scratch0, RUNNING_B);
    start_watchdog(watchdog, psm, WATCHDOG_US);
    driver.enable().unwrap();
    let mut active = match executor.start_guarded(
        pio,
        timer,
        trajectory.into_commands(),
        initial_levels,
        MOTION_TIMEOUT_US,
        SETUP_GUARD_US,
    ) {
        Ok(active) => active,
        Err((executor, error)) => {
            driver.disable().unwrap();
            defmt::error!(
                "Prueba B: error al iniciar PIO: {:?}",
                defmt::Debug2Format(&error)
            );
            return executor;
        }
    };
    loop {
        active = match active.poll(pio, timer) {
            StreamingPoll::Pending(active) => active,
            StreamingPoll::Finished { executor, report } => {
                driver.disable().unwrap();
                defmt::error!(
                    "Prueba B: PIO terminó antes del bloqueo: {:?}",
                    defmt::Debug2Format(&report.result)
                );
                return executor;
            }
        };
        if active
            .running_elapsed_us(timer)
            .is_some_and(|elapsed| elapsed >= BLOCK_AFTER_US)
        {
            assert!(!enable_is_high(), "GP6 debe indicar ENABLE activo");
            watchdog.write_scratch(Scratch0, BLOCKED_B);
            watchdog.feed();
            block_marker.set_high().unwrap();
            loop {
                core::hint::spin_loop();
            }
        }
        watchdog.feed();
    }
}

fn start_watchdog(watchdog: &mut Watchdog, psm: &pac::PSM, period_us: u32) {
    watchdog.pause_on_debug(false);
    watchdog.start(MicrosDurationU32::from_ticks(period_us));

    // rp235x-hal 0.3 escribe una máscara de 17 bits. Usar los 25 bits de
    // PSM_WDSEL del RP2350 como en Pico SDK, excepto los dos osciladores.
    psm.wdsel()
        .write(|w| unsafe { w.bits(0x01ff_ffff).xosc().clear_bit().rosc().clear_bit() });
}

fn watchdog_registers() -> &'static pac::watchdog::RegisterBlock {
    // SAFETY: se usa solo para lecturas volátiles de REASON y CTRL.
    unsafe { &*pac::WATCHDOG::ptr() }
}

fn enable_is_high() -> bool {
    // SAFETY: se lee el pad GPIO sin modificar la salida controlada por DriverEnable.
    unsafe { (&*pac::SIO::ptr()).gpio_in().read().bits() & ENABLE_MASK != 0 }
}

fn check_disabled(driver: &DriverEnable<impl OutputPin>) {
    assert!(
        !driver.is_enabled() && enable_is_high(),
        "GP6 debe indicar ENABLE desactivado"
    );
}

fn prepare_trajectory(storage: &mut [PioCommandWord]) -> PreparedPioTrajectory<'_> {
    let config = PioExecutionConfig {
        timebase: StepTimeBase::new(100_000).unwrap(),
        timing: StepDirTiming::new(
            SIGNAL_TIMING_NS,
            SIGNAL_TIMING_NS,
            SIGNAL_TIMING_NS,
            SIGNAL_TIMING_NS,
        )
        .unwrap(),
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
        JointAngles::new(0.05, 0.0).unwrap(),
    ];
    let velocity = JointVelocityLimits::new(0.1, 0.1).unwrap();
    let acceleration = JointAccelerationLimits::new(0.5, 0.5).unwrap();
    let profiles =
        CoordinatedJointPathProfiles::new(&points, &[0.0; 2], &velocity, &acceleration).unwrap();
    prepare_pio_trajectory(
        TimedCoordinatedJointPathProfiles::new(profiles).unwrap(),
        converter,
        config,
        &mut [0; 2],
        &mut [PinOperationBatch::new(0); 64],
        storage,
    )
    .unwrap()
}
