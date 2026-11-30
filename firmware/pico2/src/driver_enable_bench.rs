use core::cell::Cell;

use controller::{ControllerError, ControllerFault, ControllerState};
use embedded_hal::digital::{ErrorKind, ErrorType, OutputPin};
use executor::{PioCommandWord, PioExecutionConfig};
use kinematics::JointAngles;
use planner::{
    CoordinatedJointPathProfiles, JointAccelerationLimits, JointToStepsConverter,
    JointVelocityLimits, MotorSteps, PinOperationBatch, StepDirTiming, StepDirection, StepTimeBase,
    TimedCoordinatedJointPathProfiles,
};
use rp235x_hal::{
    pac::PIO0,
    pio::PIO,
    timer::{CopyableTimer0, Timer},
};

use super::{DriverState, MotionError, MotionExecutionReport, Rp2350MotionController};
use crate::{
    PIO_HZ,
    dma_executor::PioExecutionError,
    driver_enable::{DriverEnable, EnablePolarity},
    streaming_dma_executor::StreamingDmaExecutor,
};

const ENABLE_MASK: u32 = 1 << 6;
const ORIGIN: MotorSteps = MotorSteps {
    first: 0,
    second: 0,
};
const INVALID_STATE: MotionError = MotionError::Controller(ControllerError::InvalidState);
const MOTION_TIMEOUT_US: u64 = 2_000_000;
const INTERRUPT_AFTER_US: u64 = 250_000;
const STORAGE_CAPACITY: usize = 512;

struct ProbePin<'a, P> {
    pin: P,
    fail_writes: &'a Cell<bool>,
}

impl<P: OutputPin> ErrorType for ProbePin<'_, P> {
    type Error = ErrorKind;
}

impl<P: OutputPin> OutputPin for ProbePin<'_, P> {
    fn set_low(&mut self) -> Result<(), Self::Error> {
        self.set_state(false.into())
    }

    fn set_high(&mut self) -> Result<(), Self::Error> {
        self.set_state(true.into())
    }

    fn set_state(&mut self, state: embedded_hal::digital::PinState) -> Result<(), Self::Error> {
        if self.fail_writes.get() {
            return Err(ErrorKind::Other);
        }
        self.pin.set_state(state).map_err(|_| ErrorKind::Other)
    }
}

struct Signals<F> {
    read: F,
    steps: [u32; 2],
    polarity: EnablePolarity,
}

impl<F: Fn() -> u32> Signals<F> {
    fn enabled(&self, gpio: u32) -> bool {
        let high = gpio & ENABLE_MASK != 0;
        high == (self.polarity == EnablePolarity::ActiveHigh)
    }

    fn check_disabled(&self) {
        assert!(
            !self.enabled((self.read)()),
            "GP6 debe indicar ENABLE desactivado"
        );
    }

    fn check_stopped(&self, timer: &Timer<CopyableTimer0>) {
        let stop = timer.get_counter().ticks();
        let mut samples = 0u32;
        loop {
            let gpio = (self.read)();
            assert!(!self.enabled(gpio));
            assert_eq!(gpio & (self.steps[0] | self.steps[1]), 0);
            samples += 1;
            if timer.get_counter().ticks().wrapping_sub(stop) >= 10_000 {
                break;
            }
        }
        defmt::info!(
            "ENABLE desactivado y ambos STEP en LOW, {} lecturas GPIO en 10 ms",
            samples
        );
    }
}

#[derive(Clone, Copy)]
enum Scenario {
    Motor1,
    Motor2,
    DisabledStart,
    DisableReady,
    CancelPreload,
    CancelRunning,
    DisableRunning,
    Timeout,
    CancelGpioFailure,
    TimeoutGpioFailure,
}

pub fn run<P: OutputPin>(
    (executor, pio, timer): (StreamingDmaExecutor, PIO<PIO0>, Timer<CopyableTimer0>),
    system_clock_hz: u64,
    enable_pin: P,
    polarity: EnablePolarity,
    steps: [u32; 2],
    read: impl Fn() -> u32,
) {
    let signals = Signals {
        read,
        steps,
        polarity,
    };
    signals.check_disabled();
    defmt::info!("GP6 desactivado tras inicializar el GPIO");
    let fail_writes = Cell::new(false);
    let pin = ProbePin {
        pin: enable_pin,
        fail_writes: &fail_writes,
    };
    let driver = DriverEnable::new(pin, polarity).unwrap();
    let mut resources = (executor, pio, timer, driver);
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
    let velocity = JointVelocityLimits::new(0.1, 0.1).unwrap();
    let acceleration = JointAccelerationLimits::new(0.5, 0.5).unwrap();
    let storage = cortex_m::singleton!(: [PioCommandWord; STORAGE_CAPACITY] =
        [PioCommandWord::END; STORAGE_CAPACITY])
    .unwrap();

    for scenario in [
        Scenario::Motor1,
        Scenario::Motor2,
        Scenario::DisabledStart,
        Scenario::DisableReady,
        Scenario::CancelPreload,
        Scenario::CancelRunning,
        Scenario::DisableRunning,
        Scenario::Timeout,
        Scenario::CancelGpioFailure,
        Scenario::TimeoutGpioFailure,
    ] {
        let mut motion =
            match Rp2350MotionController::new(resources, converter, config, system_clock_hz) {
                Ok(motion) => motion,
                Err((_, error)) => panic!("no se pudo construir el controlador: {error:?}"),
            };
        motion.disable_drivers().unwrap();
        assert_eq!(motion.state(), ControllerState::Unreferenced);
        assert_eq!(motion.driver_state(), DriverState::Disabled);
        assert_eq!(
            motion.reference_position(ORIGIN),
            Err(MotionError::DriversDisabled)
        );
        signals.check_disabled();
        motion.enable_drivers().unwrap();
        assert_eq!(motion.driver_state(), DriverState::Enabled);
        assert!(signals.enabled((signals.read)()));
        if matches!(scenario, Scenario::Motor1) {
            fail_writes.set(true);
            let enable_result = motion.enable_drivers();
            let reference_result = motion.reference_position(ORIGIN);
            fail_writes.set(false);
            motion.disable_drivers().unwrap();
            assert_eq!(enable_result, Err(MotionError::DriverEnableFailure));
            assert_eq!(reference_result, Err(MotionError::DriverEnableFailure));
            signals.check_disabled();
            motion.enable_drivers().unwrap();
            defmt::info!("Fallo GPIO al habilitar: referencia bloqueada hasta recuperar ENABLE");
        }
        motion.reference_position(ORIGIN).unwrap();

        let second = matches!(scenario, Scenario::Motor2);
        let end = if second { (0.0, 0.05) } else { (0.05, 0.0) };
        let points = [
            JointAngles::new(0.0, 0.0).unwrap(),
            JointAngles::new(end.0, end.1).unwrap(),
        ];
        let profiles =
            CoordinatedJointPathProfiles::new(&points, &[0.0; 2], &velocity, &acceleration)
                .unwrap();
        motion
            .prepare(
                TimedCoordinatedJointPathProfiles::new(profiles).unwrap(),
                &mut [0; 2],
                &mut [PinOperationBatch::new(0); 64],
                storage,
            )
            .unwrap();
        assert_eq!(motion.enable_drivers(), Err(INVALID_STATE));

        let fault = match scenario {
            Scenario::Motor1 | Scenario::Motor2 => {
                check_completed_move(&mut motion, &signals, second);
                ControllerFault::PositionLost
            }
            Scenario::DisabledStart => {
                // Simula ENABLE desactivado durante Ready para probar la guarda defensiva.
                motion.driver_enable.disable().unwrap();
                let before = motion.state();
                let result = motion.start(MOTION_TIMEOUT_US);
                let after = motion.state();
                if matches!(after, ControllerState::Running { .. }) {
                    motion.disable_drivers().unwrap();
                    panic!("arrancó con ENABLE desactivado");
                }
                motion.discard_prepared().unwrap();
                motion.invalidate_position().unwrap();
                assert_eq!(result, Err(MotionError::DriversDisabled));
                assert_eq!(after, before);
                signals.check_disabled();
                defmt::info!("Arranque en Ready con ENABLE desactivado: DriversDisabled");
                ControllerFault::PositionLost
            }
            Scenario::DisableReady => {
                motion.disable_drivers().unwrap();
                assert_eq!(motion.target_position(), None);
                defmt::info!("Deshabilitacion en Ready descarta la trayectoria");
                ControllerFault::PositionLost
            }
            _ => check_interruption(&mut motion, &signals, &fail_writes, scenario),
        };
        assert_eq!(motion.state(), ControllerState::Fault { reason: fault });
        assert_eq!(motion.commanded_position(), None);
        assert_eq!(motion.enable_drivers(), Err(INVALID_STATE));
        assert_eq!(motion.start(MOTION_TIMEOUT_US), Err(INVALID_STATE));
        assert_eq!(motion.driver_state(), DriverState::Disabled);
        assert!(!motion.driver_disable_failed());
        signals.check_disabled();
        if matches!(scenario, Scenario::CancelRunning) {
            signals.check_stopped(&timer);
        }
        motion.disable_drivers().unwrap();
        assert_eq!(motion.state(), ControllerState::Fault { reason: fault });
        motion.clear_fault().unwrap();
        assert_eq!(motion.state(), ControllerState::Unreferenced);
        assert_eq!(motion.driver_state(), DriverState::Disabled);
        assert_eq!(
            motion.reference_position(ORIGIN),
            Err(MotionError::DriversDisabled)
        );
        assert_eq!(motion.start(MOTION_TIMEOUT_US), Err(INVALID_STATE));
        signals.check_disabled();
        defmt::info!("Fallo conservado hasta clear_fault, ENABLE sigue desactivado");

        resources = match motion.into_resources() {
            Ok(resources) => resources,
            Err(mut motion) => {
                let _ = motion.disable_drivers();
                panic!("se intentaron recuperar recursos durante el movimiento");
            }
        };
    }
    signals.check_stopped(&timer);
    defmt::info!("Benchmark terminado");
}

fn check_completed_move(
    motion: &mut Rp2350MotionController<'_, impl OutputPin>,
    signals: &Signals<impl Fn() -> u32>,
    second: bool,
) {
    let expected = if second { [0, 102] } else { [102, 0] };
    let target = MotorSteps {
        first: expected[0],
        second: expected[1],
    };
    assert_eq!(motion.target_position(), Some(target));
    motion.start(MOTION_TIMEOUT_US).unwrap();

    let mut edges = [0; 2];
    let mut previous = (signals.read)();
    let mut enable_held = true;
    let report = loop {
        let current = (signals.read)();
        let rising = current & !previous;
        for (count, mask) in edges.iter_mut().zip(signals.steps) {
            *count += i64::from(rising & mask != 0);
        }
        enable_held &= signals.enabled(current);
        previous = current;
        if let Some(report) = poll(motion) {
            break report;
        }
    };
    let enabled_after = signals.enabled((signals.read)());
    let logical_enabled_after = motion.driver_state();
    let position = motion.commanded_position();
    motion.disable_drivers().unwrap();
    signals.check_disabled();
    assert_eq!(report.execution.result, Ok(()));
    assert_eq!(report.disable_error, None);
    assert_eq!(edges, expected);
    assert!(enable_held && enabled_after);
    assert_eq!(logical_enabled_after, DriverState::Enabled);
    assert_eq!(position, Some(target));
    defmt::info!(
        "Movimiento de 0,05 rad, flancos STEP ({}, {}), ENABLE activo hasta deshabilitar en Idle",
        edges[0],
        edges[1],
    );
}

fn check_interruption(
    motion: &mut Rp2350MotionController<'_, impl OutputPin>,
    signals: &Signals<impl Fn() -> u32>,
    fail_writes: &Cell<bool>,
    scenario: Scenario,
) -> ControllerFault {
    let gpio_failure = matches!(
        scenario,
        Scenario::CancelGpioFailure | Scenario::TimeoutGpioFailure
    );
    let timeout = matches!(scenario, Scenario::Timeout | Scenario::TimeoutGpioFailure);
    motion
        .start(if timeout {
            INTERRUPT_AFTER_US
        } else {
            MOTION_TIMEOUT_US
        })
        .unwrap();
    if matches!(scenario, Scenario::DisableRunning) {
        let elapsed = wait_for_high_step(motion, signals);
        motion.disable_drivers().unwrap();
        assert_eq!((signals.read)() & (signals.steps[0] | signals.steps[1]), 0);
        defmt::info!(
            "Deshabilitacion solicitada durante STEP alto a los {} us",
            elapsed
        );
        return ControllerFault::Cancelled;
    }
    let (report, expected_error, fault) = if timeout {
        fail_writes.set(gpio_failure);
        let report = loop {
            if let Some(report) = poll(motion) {
                break report;
            }
        };
        (
            report,
            PioExecutionError::Timeout,
            ControllerFault::ExecutionFailed,
        )
    } else {
        let elapsed = if matches!(scenario, Scenario::CancelPreload) {
            motion.running_elapsed_us()
        } else {
            Some(wait_for_high_step(motion, signals))
        };
        fail_writes.set(gpio_failure);
        let report = motion.cancel().unwrap();
        if matches!(scenario, Scenario::CancelPreload) {
            assert_eq!(elapsed, None);
        }
        defmt::info!(
            "Cancelacion, tiempo de PIO activo: {:?}",
            defmt::Debug2Format(&elapsed)
        );
        (
            report,
            PioExecutionError::Cancelled,
            ControllerFault::Cancelled,
        )
    };
    let gpio = (signals.read)();
    if gpio_failure {
        let failed = motion.driver_disable_failed();
        let fault_after_failure = motion.state();
        let recovered_while_failing = motion.clear_fault();
        fail_writes.set(false);
        motion.disable_drivers().unwrap();
        assert!(failed);
        assert_eq!(
            fault_after_failure,
            ControllerState::Fault { reason: fault }
        );
        assert_eq!(
            recovered_while_failing,
            Err(MotionError::DriverEnableFailure)
        );
        assert_eq!(report.disable_error, Some(MotionError::DriverEnableFailure));
        assert!(signals.enabled(gpio));
        defmt::info!(
            "Fallo GPIO inyectado: STEP en LOW, error GPIO registrado y reintento exitoso"
        );
    } else {
        assert_eq!(report.disable_error, None);
        assert!(!signals.enabled(gpio));
    }
    assert_eq!(report.execution.result, Err(expected_error));
    assert_eq!(gpio & (signals.steps[0] | signals.steps[1]), 0);
    defmt::info!(
        "Resultado PIO: {:?}",
        defmt::Debug2Format(&report.execution.result)
    );
    fault
}

fn wait_for_high_step(
    motion: &mut Rp2350MotionController<'_, impl OutputPin>,
    signals: &Signals<impl Fn() -> u32>,
) -> u64 {
    loop {
        if let Some(elapsed) = motion.running_elapsed_us()
            && elapsed >= INTERRUPT_AFTER_US
            && (signals.read)() & signals.steps[0] != 0
        {
            return elapsed;
        }
        if poll(motion).is_some() {
            let _ = motion.disable_drivers();
            panic!("PIO terminó antes de cancelar con STEP en HIGH");
        }
    }
}

fn poll(motion: &mut Rp2350MotionController<'_, impl OutputPin>) -> Option<MotionExecutionReport> {
    match motion.poll() {
        Ok(report) => report,
        Err(error) => {
            let _ = motion.disable_drivers();
            panic!("fallo al supervisar PIO: {error:?}");
        }
    }
}
