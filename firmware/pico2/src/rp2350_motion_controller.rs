use controller::{ControllerError, ControllerFault, ControllerState, MotionController};
use embedded_hal::digital::OutputPin;
use executor::{
    ExecutorError, PioCommandWord, PioExecutionConfig, PreparedPioCommands, PreparedPioTrajectory,
    prepare_pio_trajectory,
};
use planner::{
    JointToStepsConverter, MotorSteps, PinOperationBatch, TimedCoordinatedJointPathProfiles,
};
use rp235x_hal::{
    pac::PIO0,
    pio::PIO,
    timer::{CopyableTimer0, Timer},
};

use crate::{
    dma_executor::PioExecutionError,
    driver_enable::DriverEnable,
    streaming_dma_executor::{
        ActiveStreamingExecution, StreamingDmaExecutor, StreamingExecutionReport, StreamingPoll,
    },
};

#[cfg(feature = "driver-enable-bench")]
#[path = "driver_enable_bench.rs"]
pub(crate) mod driver_enable_bench;

pub type MotionResources<P> = (
    StreamingDmaExecutor,
    PIO<PIO0>,
    Timer<CopyableTimer0>,
    DriverEnable<P>,
);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriverState {
    Disabled,
    Enabled,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotionError {
    Controller(ControllerError),
    Preparation(ExecutorError),
    Execution(PioExecutionError),
    FrequencyMismatch,
    InterMoveGuard,
    DriversDisabled,
    DriverEnableFailure,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MotionExecutionReport {
    pub execution: StreamingExecutionReport,
    /// Error al solicitar la deshabilitación después de un fallo o cancelación.
    pub disable_error: Option<MotionError>,
}

impl From<ControllerError> for MotionError {
    fn from(error: ControllerError) -> Self {
        Self::Controller(error)
    }
}

impl From<ExecutorError> for MotionError {
    fn from(error: ExecutorError) -> Self {
        Self::Preparation(error)
    }
}

impl From<PioExecutionError> for MotionError {
    fn from(error: PioExecutionError) -> Self {
        Self::Execution(error)
    }
}

#[must_use = "llama a poll hasta finalizar o a cancel antes de abandonar el controlador"]
pub struct Rp2350MotionController<'a, P: OutputPin> {
    controller: MotionController,
    driver_enable: DriverEnable<P>,
    driver_disable_failed: bool,
    executor: Option<StreamingDmaExecutor>,
    // MotionController debe estar en Ready para consumir esta trayectoria.
    trajectory: Option<PreparedPioTrajectory<'a>>,
    active: Option<ActiveStreamingExecution<PreparedPioCommands<'a>>>,
    pio: PIO<PIO0>,
    timer: Timer<CopyableTimer0>,
    converter: JointToStepsConverter,
    config: PioExecutionConfig,
    last_stop_us: Option<u64>,
}

impl<'a, P: OutputPin> Rp2350MotionController<'a, P> {
    pub fn new(
        resources: MotionResources<P>,
        converter: JointToStepsConverter,
        config: PioExecutionConfig,
        system_clock_hz: u64,
    ) -> Result<Self, (MotionResources<P>, MotionError)> {
        let (executor, pio, timer, mut driver_enable) = resources;
        let divisor = u64::from(executor.clock_divisor());
        let valid_frequency = divisor != 0
            && system_clock_hz != 0
            && system_clock_hz.is_multiple_of(divisor)
            && system_clock_hz / divisor == config.pio_frequency_hz;
        if !valid_frequency {
            return Err((
                (executor, pio, timer, driver_enable),
                MotionError::FrequencyMismatch,
            ));
        }
        if driver_enable.is_enabled() && driver_enable.disable().is_err() {
            return Err((
                (executor, pio, timer, driver_enable),
                MotionError::DriverEnableFailure,
            ));
        }

        Ok(Self {
            controller: MotionController::new(),
            driver_enable,
            driver_disable_failed: false,
            executor: Some(executor),
            trajectory: None,
            active: None,
            pio,
            timer,
            converter,
            config,
            last_stop_us: None,
        })
    }

    pub fn state(&self) -> ControllerState {
        self.controller.state()
    }

    /// Estado de la última orden aceptada por el GPIO.
    pub fn driver_state(&self) -> DriverState {
        if self.driver_enable.is_enabled() {
            DriverState::Enabled
        } else {
            DriverState::Disabled
        }
    }

    /// Indica que la última solicitud de deshabilitación al GPIO falló.
    pub fn driver_disable_failed(&self) -> bool {
        self.driver_disable_failed
    }

    pub fn enable_drivers(&mut self) -> Result<(), MotionError> {
        if !matches!(
            self.state(),
            ControllerState::Unreferenced | ControllerState::Idle { .. }
        ) {
            return Err(ControllerError::InvalidState.into());
        }
        if self.driver_disable_failed {
            return Err(MotionError::DriverEnableFailure);
        }
        if self.driver_enable.enable().is_err() {
            let _ = self.disable_drivers();
            return Err(MotionError::DriverEnableFailure);
        }
        Ok(())
    }

    pub fn disable_drivers(&mut self) -> Result<(), MotionError> {
        if matches!(self.state(), ControllerState::Running { .. }) {
            let report = self.cancel()?;
            if let Some(error) = report.disable_error {
                return Err(error);
            }
            return match report.execution.result {
                Err(PioExecutionError::Cancelled) => Ok(()),
                result => result.map_err(Into::into),
            };
        }
        let disabled = self.drive_disabled();
        self.trajectory = None;
        if matches!(
            self.state(),
            ControllerState::Idle { .. } | ControllerState::Ready { .. }
        ) {
            self.controller.invalidate_position()?;
        }
        disabled
    }

    pub fn commanded_position(&self) -> Option<MotorSteps> {
        self.controller.commanded_position()
    }

    #[cfg(feature = "motion-controller-bench")]
    pub fn target_position(&self) -> Option<MotorSteps> {
        self.controller.target_position()
    }

    pub fn reference_position(&mut self, position: MotorSteps) -> Result<(), MotionError> {
        self.require_enabled()?;
        self.controller.reference_position(position)?;
        Ok(())
    }

    #[cfg(feature = "motion-controller-bench")]
    pub fn clear_fault(&mut self) -> Result<(), MotionError> {
        if !matches!(self.state(), ControllerState::Fault { .. }) {
            return Err(ControllerError::InvalidState.into());
        }
        if self.driver_disable_failed {
            self.drive_disabled()?;
        }
        self.controller.clear_fault()?;
        Ok(())
    }

    #[cfg(feature = "motion-controller-bench")]
    pub fn discard_prepared(&mut self) -> Result<(), MotionError> {
        self.controller.discard_prepared()?;
        self.trajectory = None;
        Ok(())
    }

    #[cfg(feature = "motion-controller-bench")]
    pub fn invalidate_position(&mut self) -> Result<(), MotionError> {
        if !matches!(
            self.state(),
            ControllerState::Idle { .. } | ControllerState::Ready { .. }
        ) {
            return Err(ControllerError::InvalidState.into());
        }
        self.disable_drivers()
    }

    #[cfg(feature = "motion-controller-bench")]
    pub fn prepare(
        &mut self,
        profiles: TimedCoordinatedJointPathProfiles<'_>,
        boundaries: &mut [u64],
        operations: &mut [PinOperationBatch],
        storage: &'a mut [PioCommandWord],
    ) -> Result<(), MotionError> {
        if !matches!(self.state(), ControllerState::Idle { .. }) {
            return Err(ControllerError::InvalidState.into());
        }

        let trajectory = self.plan_trajectory(profiles, boundaries, operations, storage)?;
        self.controller.accept_prepared(&trajectory)?;
        self.trajectory = Some(trajectory);
        Ok(())
    }

    /// Guarda los comandos y devuelve su destino sin referenciar ni armar el controlador.
    #[cfg(feature = "motor-bringup")]
    pub(crate) fn stage_trajectory(
        &mut self,
        profiles: TimedCoordinatedJointPathProfiles<'_>,
        boundaries: &mut [u64],
        operations: &mut [PinOperationBatch],
        storage: &'a mut [PioCommandWord],
    ) -> Result<MotorSteps, MotionError> {
        if self.driver_disable_failed {
            return Err(MotionError::DriverEnableFailure);
        }
        if self.state() != ControllerState::Unreferenced || self.driver_enable.is_enabled() {
            return Err(ControllerError::InvalidState.into());
        }

        self.trajectory = None;
        let trajectory = self.plan_trajectory(profiles, boundaries, operations, storage)?;
        let target = trajectory.target_position();
        self.trajectory = Some(trajectory);
        Ok(target)
    }

    /// Valida el origen contra la referencia que registró MotionController.
    #[cfg(feature = "motor-bringup")]
    pub(crate) fn accept_staged(&mut self) -> Result<(), MotionError> {
        self.require_enabled()?;
        let trajectory = self
            .trajectory
            .as_ref()
            .ok_or(ControllerError::InvalidState)?;
        self.controller.accept_prepared(trajectory)?;
        Ok(())
    }

    #[cfg(feature = "motor-feedback-bringup")]
    pub(crate) fn accept_prepared(
        &mut self,
        trajectory: PreparedPioTrajectory<'a>,
    ) -> Result<(), MotionError> {
        self.require_enabled()?;
        self.controller.accept_prepared(&trajectory)?;
        self.trajectory = Some(trajectory);
        Ok(())
    }

    pub(crate) fn plan_trajectory(
        &self,
        profiles: TimedCoordinatedJointPathProfiles<'_>,
        boundaries: &mut [u64],
        operations: &mut [PinOperationBatch],
        storage: &'a mut [PioCommandWord],
    ) -> Result<PreparedPioTrajectory<'a>, MotionError> {
        Ok(prepare_pio_trajectory(
            profiles,
            self.converter,
            self.config,
            boundaries,
            operations,
            storage,
        )?)
    }

    pub fn start(&mut self, timeout_us: u64) -> Result<(), MotionError> {
        if !matches!(self.state(), ControllerState::Ready { .. }) {
            return Err(ControllerError::InvalidState.into());
        }
        self.require_enabled()?;
        let now = self.timer.get_counter().ticks();
        if let Some(last_stop) = self.last_stop_us
            && now.wrapping_sub(last_stop) < self.inter_move_guard_us()
        {
            return Err(MotionError::InterMoveGuard);
        }
        let setup_guard = self.initial_setup_guard_us();
        self.controller.start()?;
        let trajectory = self
            .trajectory
            .take()
            .expect("Ready requiere una trayectoria");
        let executor = self.executor.take().expect("Ready requiere un ejecutor");
        let initial_levels = trajectory.initial_levels();
        match executor.start_guarded(
            &mut self.pio,
            &self.timer,
            trajectory.into_commands(),
            initial_levels,
            timeout_us,
            setup_guard,
        ) {
            Ok(active) => {
                self.active = Some(active);
                Ok(())
            }
            Err((executor, error)) => {
                let _ = self.drive_disabled();
                self.restore_executor(executor);
                self.controller
                    .finish_failure(ControllerFault::ExecutionFailed)
                    .expect("el controlador debe estar en Running");
                Err(error.into())
            }
        }
    }

    #[cfg(feature = "motion-controller-bench")]
    pub fn running_elapsed_us(&self) -> Option<u64> {
        self.active.as_ref()?.running_elapsed_us(&self.timer)
    }

    pub fn poll(&mut self) -> Result<Option<MotionExecutionReport>, MotionError> {
        if !matches!(self.state(), ControllerState::Running { .. }) {
            return Err(ControllerError::InvalidState.into());
        }

        let active = self
            .active
            .take()
            .expect("Running requiere una ejecución activa");
        match active.poll(&mut self.pio, &self.timer) {
            StreamingPoll::Pending(active) => {
                self.active = Some(active);
                Ok(None)
            }
            StreamingPoll::Finished { executor, report } => {
                let disable_error = if report.result.is_err() {
                    self.drive_disabled().err()
                } else {
                    None
                };
                self.restore_executor(executor);
                if report.result.is_ok() {
                    self.controller.finish_success()?;
                } else {
                    self.controller
                        .finish_failure(ControllerFault::ExecutionFailed)?;
                }
                Ok(Some(MotionExecutionReport {
                    execution: report,
                    disable_error,
                }))
            }
        }
    }

    pub fn cancel(&mut self) -> Result<MotionExecutionReport, MotionError> {
        if !matches!(self.state(), ControllerState::Running { .. }) {
            return Err(ControllerError::InvalidState.into());
        }

        let disable_error = self.drive_disabled().err();
        let active = self
            .active
            .take()
            .expect("Running requiere una ejecución activa");
        let (executor, report) = active.cancel();
        self.restore_executor(executor);
        let reason = match report.result {
            Err(PioExecutionError::Cancelled) => ControllerFault::Cancelled,
            _ => ControllerFault::ExecutionFailed,
        };
        self.controller.finish_failure(reason)?;
        Ok(MotionExecutionReport {
            execution: report,
            disable_error,
        })
    }

    /// Consume un controlador detenido para reutilizar sus recursos en otro caso del banco.
    #[cfg(feature = "motion-controller-bench")]
    #[allow(
        clippy::result_large_err,
        reason = "devuelve el controlador activo intacto y sin asignar memoria"
    )]
    pub(crate) fn into_resources(self) -> Result<MotionResources<P>, Self> {
        if self.active.is_some() {
            return Err(self);
        }
        let executor = self
            .executor
            .expect("un controlador detenido conserva el ejecutor");
        Ok((executor, self.pio, self.timer, self.driver_enable))
    }

    fn drive_disabled(&mut self) -> Result<(), MotionError> {
        let result = self
            .driver_enable
            .disable()
            .map_err(|_| MotionError::DriverEnableFailure);
        self.driver_disable_failed = result.is_err();
        result
    }

    fn require_enabled(&self) -> Result<(), MotionError> {
        if self.driver_disable_failed {
            return Err(MotionError::DriverEnableFailure);
        }
        if !self.driver_enable.is_enabled() {
            return Err(MotionError::DriversDisabled);
        }
        Ok(())
    }

    fn restore_executor(&mut self, executor: StreamingDmaExecutor) {
        self.executor = Some(executor);
        self.last_stop_us = Some(self.timer.get_counter().ticks());
    }

    fn inter_move_guard_us(&self) -> u64 {
        guard_us(
            self.config
                .timing
                .dir_hold_ns()
                .max(self.config.timing.step_low_ns()),
        )
    }

    fn initial_setup_guard_us(&self) -> u64 {
        guard_us(
            self.config
                .timing
                .dir_setup_ns()
                .max(self.config.timing.step_low_ns()),
        )
    }
}

fn guard_us(nanoseconds: u64) -> u64 {
    nanoseconds.div_ceil(1000) + 1
}
