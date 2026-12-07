use core::{
    f64::consts::{FRAC_PI_2, FRAC_PI_8, TAU},
    sync::atomic::{AtomicU32, Ordering},
};

use embedded_hal::{delay::DelayNs, digital::OutputPin};
use executor::{PioCommandWord, PioExecutionConfig};
use kinematics::{JointAngles, Scara};
use planner::{
    CoordinatedJointPathProfiles, JointAccelerationLimits, JointToStepsConverter,
    JointVelocityLimits, MotorSteps, PinOperationBatch, StepDirTiming, StepDirection, StepTimeBase,
    TimedCoordinatedJointPathProfiles,
};
use rp235x_hal::{
    Watchdog, pac,
    pio::PIO,
    timer::{CopyableTimer0, Timer},
    watchdog::ScratchRegister::Scratch0,
};

use crate::{
    PIO_HZ,
    driver_enable::{DriverEnable, EnablePolarity},
    rp2350_motion_controller::{
        DriverState, MotionError, MotionExecutionReport, Rp2350MotionController,
    },
    streaming_dma_executor::StreamingDmaExecutor,
    watchdog_config::{start_watchdog, watchdog_registers},
};

const FIRST_ARM_LENGTH_MM: f64 = 100.0;
const SECOND_ARM_LENGTH_MM: f64 = 100.0;
const MOTOR_STEPS_PER_REVOLUTION: f64 = 200.0;
const MICROSTEPS: f64 = 16.0;
const GEAR_RATIO: f64 = 4.0;
const STEPS_PER_RADIAN: f64 = MOTOR_STEPS_PER_REVOLUTION * MICROSTEPS * GEAR_RATIO / TAU;
const SEQUENTIAL_QUARTER_TURNS: bool = cfg!(feature = "motor-bringup-sequential");
const WAYPOINTS_RAD: [[f64; 2]; 3] = if SEQUENTIAL_QUARTER_TURNS {
    [[0.0, 0.0], [FRAC_PI_2, 0.0], [FRAC_PI_2, FRAC_PI_2]]
} else {
    [[0.0, 0.0], [FRAC_PI_8, -FRAC_PI_8 / 2.0], [0.0, 0.0]]
};
const MAX_VELOCITY: f64 = 0.1;
const MAX_ACCELERATION: f64 = 0.5;
const EXECUTION_TIMEOUT_US: u64 = if SEQUENTIAL_QUARTER_TURNS {
    40_000_000
} else {
    12_000_000
};
const PREPARATION_TIMEOUT_US: u32 = 5_000_000;
const WATCHDOG_US: u32 = 100_000;
const STABILIZATION_MS: u32 = 200;
const CHECK_INTERVAL_MS: u32 = 10;
const STORAGE_CAPACITY: usize = if SEQUENTIAL_QUARTER_TURNS {
    16_384
} else {
    8_192
};
const ENABLE_MASK: u32 = 1 << 6;
const AUTHORIZE_MOVEMENT: u32 = 0x5343_4153;
const ORIGIN: MotorSteps = MotorSteps {
    first: 0,
    second: 0,
};
const TARGET: MotorSteps = if SEQUENTIAL_QUARTER_TURNS {
    MotorSteps {
        first: 3_200,
        second: 3_200,
    }
} else {
    ORIGIN
};

const WAITING: u32 = 0x5343_4201;
const STABILIZING: u32 = 0x5343_4202;
const PREPARING: u32 = 0x5343_4203;
const RUNNING: u32 = 0x5343_4204;
const DISABLING: u32 = 0x5343_4205;
const STOPPED: u32 = 0x5343_4206;

#[unsafe(no_mangle)]
static MOTOR_BRINGUP_AUTHORIZE: AtomicU32 = AtomicU32::new(0);

enum BringupError {
    Motion(MotionError),
    InvalidEnableLevel,
}

impl From<MotionError> for BringupError {
    fn from(error: MotionError) -> Self {
        Self::Motion(error)
    }
}

pub(crate) fn run(
    (executor, pio, mut timer): (StreamingDmaExecutor, PIO<pac::PIO0>, Timer<CopyableTimer0>),
    mut watchdog: Watchdog,
    psm: pac::PSM,
    enable_pin: impl OutputPin,
    system_clock_hz: u64,
) -> ! {
    let reset_reason = watchdog_registers().reason().read();
    let previous_phase = watchdog.read_scratch(Scratch0);
    start_watchdog(&mut watchdog, &psm, WATCHDOG_US);
    let driver = DriverEnable::new(enable_pin, EnablePolarity::ActiveLow).unwrap();
    require_disabled_pad();
    defmt::info!("Driver desactivado");
    if reset_reason.timer().bit() || reset_reason.force().bit() {
        defmt::warn!(
            "Reinicio por watchdog: fase previa=0x{=u32:x}, expiracion={}, forzado={}",
            previous_phase,
            reset_reason.timer().bit(),
            reset_reason.force().bit()
        );
        if reset_reason.timer().bit() && previous_phase == PREPARING {
            defmt::error!(
                "La preparacion excedio la ventana de {} us",
                PREPARATION_TIMEOUT_US
            );
            stop_disabled(&mut watchdog, &mut timer);
        }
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
    let converter = JointToStepsConverter::new(STEPS_PER_RADIAN, STEPS_PER_RADIAN).unwrap();
    let mut motion = match Rp2350MotionController::new(
        (executor, pio, timer, driver),
        converter,
        config,
        system_clock_hz,
    ) {
        Ok(motion) => motion,
        Err((_, error)) => panic!("no se pudo construir el controlador: {error:?}"),
    };
    let points = WAYPOINTS_RAD.map(|[first, second]| JointAngles::new(first, second).unwrap());
    let scara = Scara::new(FIRST_ARM_LENGTH_MM, SECOND_ARM_LENGTH_MM).unwrap();
    for (index, angles) in points.iter().copied().enumerate() {
        let point = scara.forward(angles).unwrap();
        defmt::info!(
            "Punto nominal {} del extremo (mm): ({}, {})",
            index,
            point.x(),
            point.y()
        );
    }
    let velocity = JointVelocityLimits::new(MAX_VELOCITY, MAX_VELOCITY).unwrap();
    let acceleration = JointAccelerationLimits::new(MAX_ACCELERATION, MAX_ACCELERATION).unwrap();
    let profiles =
        CoordinatedJointPathProfiles::new(&points, &[0.0; 3], &velocity, &acceleration).unwrap();
    let profiles = TimedCoordinatedJointPathProfiles::new(profiles).unwrap();
    let storage = cortex_m::singleton!(: [PioCommandWord; STORAGE_CAPACITY] =
        [PioCommandWord::END; STORAGE_CAPACITY])
    .unwrap();

    require_disabled_pad();
    watchdog.write_scratch(Scratch0, PREPARING);
    start_watchdog(&mut watchdog, &psm, PREPARATION_TIMEOUT_US);
    defmt::info!("Watchdog de preparacion: {} us", PREPARATION_TIMEOUT_US);
    let started = timer.get_counter().ticks();
    let staged_target = motion.stage_trajectory(
        profiles,
        &mut [0; 4],
        &mut [PinOperationBatch::new(0); 64],
        storage,
    );
    let preparation_us = timer.get_counter().ticks().wrapping_sub(started);
    start_watchdog(&mut watchdog, &psm, WATCHDOG_US);
    require_disabled_pad();
    defmt::info!("Watchdog de movimiento: {} us", WATCHDOG_US);
    if preparation_us >= u64::from(PREPARATION_TIMEOUT_US) {
        defmt::error!("Preparacion fuera de plazo");
        stop_disabled(&mut watchdog, &mut timer);
    }
    match staged_target {
        Ok(target) if target == TARGET => {}
        Ok(target) => {
            defmt::error!(
                "Objetivo preparado inesperado: ({}, {})",
                target.first,
                target.second
            );
            stop_disabled(&mut watchdog, &mut timer);
        }
        Err(error) => {
            defmt::error!("Preparacion: {:?}", defmt::Debug2Format(&error));
            stop_disabled(&mut watchdog, &mut timer);
        }
    }
    defmt::info!("Preparacion de trayectoria completada");
    defmt::info!("Objetivo: ({}, {})", TARGET.first, TARGET.second);
    defmt::info!("Tiempo de preparacion: {} us", preparation_us);

    MOTOR_BRINGUP_AUTHORIZE.store(0, Ordering::Relaxed);
    watchdog.write_scratch(Scratch0, WAITING);
    defmt::info!(
        "Esperando autorizacion: escribe 0x{=u32:x} por SWD en 0x{=u32:x}",
        AUTHORIZE_MOVEMENT,
        MOTOR_BRINGUP_AUTHORIZE.as_ptr() as u32
    );
    loop {
        require_disabled_pad();
        watchdog.feed();
        if MOTOR_BRINGUP_AUTHORIZE.load(Ordering::Relaxed) == AUTHORIZE_MOVEMENT {
            MOTOR_BRINGUP_AUTHORIZE.store(0, Ordering::Relaxed);
            break;
        }
        timer.delay_ms(CHECK_INTERVAL_MS);
    }
    defmt::info!("Movimiento autorizado");

    // Tanto el éxito como cualquier error pasan por la deshabilitación antes del informe.
    let result = move_once(&mut motion, &mut watchdog, &mut timer);
    let final_position = motion.commanded_position();
    watchdog.write_scratch(Scratch0, DISABLING);
    let disable_result = motion.disable_drivers();
    let driver_disabled = disable_result.is_ok()
        && motion.driver_state() == DriverState::Disabled
        && !motion.driver_disable_failed()
        && enable_is_high();

    let execution_ok = log_result(result);
    let expected_position = final_position == Some(TARGET);
    match final_position {
        Some(position) => defmt::info!(
            "Posicion comandada: ({}, {})",
            position.first,
            position.second
        ),
        None => defmt::info!("Posicion comandada: None"),
    }
    defmt::info!(
        "Deshabilitacion: {:?}",
        defmt::Debug2Format(&disable_result)
    );
    if !driver_disabled {
        defmt::error!("ENABLE no pudo confirmarse desactivado; watchdog sin recarga");
        wait_for_watchdog_reset();
    }

    defmt::info!("Driver desactivado");
    if execution_ok && expected_position {
        defmt::info!("Prueba terminada");
    } else {
        defmt::error!("Prueba terminada con fallo");
    }
    stop_disabled(&mut watchdog, &mut timer);
}

fn move_once(
    motion: &mut Rp2350MotionController<'_, impl OutputPin>,
    watchdog: &mut Watchdog,
    timer: &mut Timer<CopyableTimer0>,
) -> Result<MotionExecutionReport, BringupError> {
    watchdog.write_scratch(Scratch0, STABILIZING);
    motion.enable_drivers()?;
    defmt::info!("Driver habilitado");
    for _ in 0..(STABILIZATION_MS / CHECK_INTERVAL_MS) {
        timer.delay_ms(CHECK_INTERVAL_MS);
        if enable_is_high() {
            return Err(BringupError::InvalidEnableLevel);
        }
        watchdog.feed();
    }

    motion.reference_position(ORIGIN)?;
    defmt::info!("Referencia relativa: (0, 0)");
    motion.accept_staged()?;
    watchdog.feed();

    watchdog.write_scratch(Scratch0, RUNNING);
    motion.start(EXECUTION_TIMEOUT_US)?;
    defmt::info!("Estado: Running");
    loop {
        match motion.poll()? {
            Some(report) => return Ok(report),
            None => watchdog.feed(),
        }
    }
}

fn log_result(result: Result<MotionExecutionReport, BringupError>) -> bool {
    match result {
        Ok(report) => {
            defmt::info!(
                "Ejecucion: {:?}",
                defmt::Debug2Format(&report.execution.result)
            );
            if let Some(error) = report.disable_error {
                defmt::error!(
                    "Fallo de deshabilitacion durante poll: {:?}",
                    defmt::Debug2Format(&error)
                );
            }
            report.execution.result.is_ok() && report.disable_error.is_none()
        }
        Err(error) => {
            match error {
                BringupError::Motion(error) => {
                    defmt::error!("Movimiento: {:?}", defmt::Debug2Format(&error))
                }
                BringupError::InvalidEnableLevel => defmt::error!("GP6 no indica ENABLE activo"),
            }
            false
        }
    }
}

fn enable_is_high() -> bool {
    // SAFETY: lectura volátil del pad GP6 sin modificar la salida.
    unsafe { (&*pac::SIO::ptr()).gpio_in().read().bits() & ENABLE_MASK != 0 }
}

fn require_disabled_pad() {
    if !enable_is_high() {
        defmt::error!("GP6 no indica ENABLE desactivado; watchdog sin recarga");
        wait_for_watchdog_reset();
    }
}

fn stop_disabled(watchdog: &mut Watchdog, timer: &mut Timer<CopyableTimer0>) -> ! {
    watchdog.write_scratch(Scratch0, STOPPED);
    loop {
        require_disabled_pad();
        watchdog.feed();
        timer.delay_ms(CHECK_INTERVAL_MS);
    }
}

fn wait_for_watchdog_reset() -> ! {
    loop {
        core::hint::spin_loop();
    }
}
