use core::sync::atomic::{AtomicU32, Ordering};

use as5048a::{AngleTrackingConfig, As5048a, registers::COUNTS_PER_REVOLUTION};
use embedded_hal::{
    delay::DelayNs,
    digital::OutputPin,
    spi::{SpiBus, SpiDevice},
};
use executor::{PioCommandWord, PioExecutionConfig, PreparedPioTrajectory};
use kinematics::JointAngles;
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
    as5048a_spi_device::{As5048aSpiDevice, ChipSelectPin, SharedSpiBus},
    driver_enable::{DriverEnable, EnablePolarity},
    encoder_monitor::{
        Counters, EncoderMonitor, MinimumDelay, Reading, log_sample_errors, sample_pair,
    },
    motor_feedback_scale::{
        FULL_STEPS_PER_MOTOR_REVOLUTION, JointFeedbackScale, NOMINAL_MICROSTEPS_PER_FULL_STEP,
    },
    rp2350_motion_controller::{DriverState, MotionError, Rp2350MotionController},
    streaming_dma_executor::StreamingDmaExecutor,
    watchdog_config::{start_watchdog, watchdog_registers},
};

const SAMPLE_PERIOD_US: u64 = 10_000;
const MAX_SAMPLE_INTERVAL_US: u64 = 50_000;
const REPORT_PERIOD_US: u64 = 50_000;
const STABILIZATION_US: u64 = 200_000;
const SETTLE_US: u64 = 500_000;
const EXECUTION_TIMEOUT_US: u64 = 12_000_000;
const PREPARATION_WATCHDOG_US: u32 = 5_000_000;
const WATCHDOG_US: u32 = 100_000;
const WORDS_PER_LEG: usize = 4096;

// Vueltas de motor por vuelta articular, en el orden GP2/ENC1 y GP4/ENC2.
const MOTOR_TURNS_PER_JOINT_TURN: [f64; 2] = [4.0, 4.0];
const ENABLE_MASK: u32 = 1 << 6;
const STEP_MASK: u32 = (1 << 2) | (1 << 4);
const CS_MASK: u32 = (1 << 17) | (1 << 20);
const AUTHORIZE_MOVEMENT: u32 = 0x5343_4153;
const TARGETS: [[i64; 2]; 7] = [
    [0, 0],
    [400, 0],
    [0, 0],
    [0, 400],
    [0, 0],
    [800, -400],
    [0, 0],
];
const LEGS: usize = TARGETS.len() - 1;
const ORIGIN: MotorSteps = steps(TARGETS[0]);

// La fase queda en scratch para diagnosticar un reinicio mientras GP6 estaba activo.
const PREPARING: u32 = 0x5343_4601;
const WAITING: u32 = 0x5343_4602;
const STABILIZING: u32 = 0x5343_4603;
const RUNNING: u32 = 0x5343_4604;
const DISABLING: u32 = 0x5343_4605;
const STOPPED: u32 = 0x5343_4606;

#[unsafe(no_mangle)]
static MOTOR_FEEDBACK_AUTHORIZE: AtomicU32 = AtomicU32::new(0);

#[derive(Debug, defmt::Format, Clone, Copy, PartialEq, Eq)]
enum EncoderDirection {
    Normal,
    Inverted,
}

impl EncoderDirection {
    fn sign(self) -> f64 {
        match self {
            Self::Normal => 1.0,
            Self::Inverted => -1.0,
        }
    }
}

#[derive(Debug)]
enum FeedbackError {
    Motion(MotionError),
    FeedbackLost,
    SpiBusFaulted,
    MissingFreshReading,
    UnexpectedEnableLevel,
    UnexpectedIdleLevels,
    UnexpectedPreparedSteps,
    UnexpectedCommandedPosition,
    MissingDirection,
}

impl From<MotionError> for FeedbackError {
    fn from(error: MotionError) -> Self {
        Self::Motion(error)
    }
}

const fn steps([first, second]: [i64; 2]) -> MotorSteps {
    MotorSteps { first, second }
}

fn gpio_levels() -> u32 {
    // SAFETY: GPIO_IN solo refleja el nivel de los pads.
    unsafe { (*pac::SIO::ptr()).gpio_in().read().bits() }
}

fn check_enable(enabled: bool) -> Result<(), FeedbackError> {
    if (gpio_levels() & ENABLE_MASK == 0) == enabled {
        Ok(())
    } else {
        Err(FeedbackError::UnexpectedEnableLevel)
    }
}

fn check_idle_pads() -> Result<(), FeedbackError> {
    if gpio_levels() & (ENABLE_MASK | STEP_MASK | CS_MASK) == ENABLE_MASK | CS_MASK {
        Ok(())
    } else {
        Err(FeedbackError::UnexpectedIdleLevels)
    }
}

fn verify_pulses(trajectory: &PreparedPioTrajectory<'_>, expected: [i64; 2]) -> bool {
    let mut previous = trajectory.initial_levels();
    let mut signed = [0; 2];
    let mut pulses = [0; 2];
    for levels in trajectory
        .commands()
        .iter()
        .filter_map(PioCommandWord::levels)
    {
        for (axis, step_bit, dir_bit) in [(0, 1, 2), (1, 4, 8)] {
            if levels & step_bit != 0 && previous & step_bit == 0 {
                pulses[axis] += 1;
                signed[axis] += if levels & dir_bit != 0 { 1 } else { -1 };
            }
        }
        previous = levels;
    }
    signed == expected && pulses == expected.map(i64::abs) && previous & 0b0101 == 0
}

fn prepare<'a>(
    motion: &Rp2350MotionController<'a, impl OutputPin>,
    scales: [JointFeedbackScale; 2],
    storage: &'a mut [[PioCommandWord; WORDS_PER_LEG]; LEGS],
    watchdog: &mut Watchdog,
    timer: Timer<CopyableTimer0>,
) -> Result<[Option<PreparedPioTrajectory<'a>>; LEGS], FeedbackError> {
    let velocity = JointVelocityLimits::new(0.1, 0.1).unwrap();
    let acceleration = JointAccelerationLimits::new(0.5, 0.5).unwrap();
    let mut prepared = [const { None }; LEGS];
    for (index, (words, slot)) in storage.iter_mut().zip(&mut prepared).enumerate() {
        check_enable(false)?;
        watchdog.feed();
        let started = timer.get_counter().ticks();
        let start = TARGETS[index];
        let end = TARGETS[index + 1];
        let points = [start, end].map(|[first, second]| {
            JointAngles::new(
                scales[0].joint_radians_for_microsteps(first as f64),
                scales[1].joint_radians_for_microsteps(second as f64),
            )
            .unwrap()
        });
        let profiles =
            CoordinatedJointPathProfiles::new(&points, &[0.0; 2], &velocity, &acceleration)
                .unwrap();
        let profiles = TimedCoordinatedJointPathProfiles::new(profiles).unwrap();
        let trajectory = motion.plan_trajectory(
            profiles,
            &mut [0; 3],
            &mut [PinOperationBatch::new(0); 64],
            words,
        )?;
        let delta = [end[0] - start[0], end[1] - start[1]];
        if trajectory.start_position() != steps(start)
            || trajectory.target_position() != steps(end)
            || !verify_pulses(&trajectory, delta)
        {
            return Err(FeedbackError::UnexpectedPreparedSteps);
        }
        defmt::info!(
            "prepared leg={} delta_steps={:?} target={:?} words={} preparation_us={}",
            index + 1,
            delta,
            end,
            trajectory.commands().len(),
            timer.get_counter().ticks() - started
        );
        *slot = Some(trajectory);
    }
    Ok(prepared)
}

#[derive(Clone, Copy, Default)]
struct Acquisition {
    max_duration_us: u64,
    max_intervals_us: [u64; 2],
    max_gap_since_valid_us: [u64; 2],
    omitted: u64,
}

#[derive(Clone, Copy, Default)]
struct Noise([Option<(i64, i64)>; 2]);

impl Noise {
    fn record(&mut self, readings: [Reading; 2]) {
        for (bounds, reading) in self.0.iter_mut().zip(readings) {
            if let Some(counts) = reading.accumulated.filter(|_| reading.fresh) {
                *bounds = Some(bounds.map_or((counts, counts), |(min, max)| {
                    (min.min(counts), max.max(counts))
                }));
            }
        }
    }

    fn spans(self) -> [Option<i64>; 2] {
        self.0.map(|bounds| bounds.map(|(min, max)| max - min))
    }
}

struct Feedback<S1, S2, F> {
    encoders: (As5048a<S1, MinimumDelay>, As5048a<S2, MinimumDelay>),
    bus_faulted: F,
    timer: Timer<CopyableTimer0>,
    monitors: [EncoderMonitor; 2],
    latest: Option<[Reading; 2]>,
    last_valid_us: [Option<u64>; 2],
    next_us: u64,
    next_report_us: u64,
    acquisition: Acquisition,
}

impl<S1: SpiDevice<u16>, S2: SpiDevice<u16>, F: Fn() -> bool> Feedback<S1, S2, F> {
    fn now(&self) -> u64 {
        self.timer.get_counter().ticks()
    }

    fn restart_acquisition(&mut self) {
        // Las muestras de preparación no se usan para el origen relativo.
        let config = AngleTrackingConfig::new(MAX_SAMPLE_INTERVAL_US).unwrap();
        self.monitors = core::array::from_fn(|_| EncoderMonitor::new(config));
        self.latest = None;
        self.last_valid_us = [None; 2];
        self.next_us = self.now();
        self.next_report_us = self.next_us;
    }

    fn tick(&mut self, report: bool) -> Result<Option<[Reading; 2]>, FeedbackError> {
        let now = self.now();
        if now < self.next_us {
            // Los rechazos no desplazan el plazo de la última muestra válida.
            let mut expired = false;
            for (axis, last) in self.last_valid_us.into_iter().enumerate() {
                if let Some(last) = last
                    && now - last > MAX_SAMPLE_INTERVAL_US
                    && !self.monitors[axis].check_timeout(now)
                {
                    self.acquisition.max_gap_since_valid_us[axis] = now - last;
                    expired = true;
                }
            }
            if expired {
                return Err(FeedbackError::FeedbackLost);
            }
            return Ok(None);
        }
        let omitted = (now - self.next_us) / SAMPLE_PERIOD_US;
        self.acquisition.omitted += omitted;
        self.next_us += (omitted + 1) * SAMPLE_PERIOD_US;
        let previous = self.latest;
        let (first, second) = sample_pair(
            self.timer,
            &mut self.encoders.0,
            &mut self.encoders.1,
            &mut self.monitors,
            false,
        );
        self.acquisition.max_duration_us = self.acquisition.max_duration_us.max(self.now() - now);
        let readings = [first.reading, second.reading];
        for (axis, reading) in readings.iter().enumerate() {
            if let Some(previous) = previous {
                self.acquisition.max_intervals_us[axis] = self.acquisition.max_intervals_us[axis]
                    .max(reading.timestamp - previous[axis].timestamp);
            }
            if let Some(last) = self.last_valid_us[axis] {
                self.acquisition.max_gap_since_valid_us[axis] =
                    self.acquisition.max_gap_since_valid_us[axis].max(reading.timestamp - last);
            }
            if reading.fresh {
                self.last_valid_us[axis] = Some(reading.timestamp);
            }
        }
        self.latest = Some(readings);

        if (self.bus_faulted)() {
            return Err(FeedbackError::SpiBusFaulted);
        }
        if self.monitors.iter().any(|monitor| !monitor.is_tracking()) {
            return Err(FeedbackError::FeedbackLost);
        }
        if report && now >= self.next_report_us {
            self.next_report_us +=
                ((now - self.next_report_us) / REPORT_PERIOD_US + 1) * REPORT_PERIOD_US;
            log_sample_errors(1, &first);
            log_sample_errors(2, &second);
            for (index, reading) in readings.into_iter().enumerate() {
                defmt::info!(
                    "feedback t_us={} ENC{} raw={:?} accumulated={:?} fresh={} state={} age_us={:?} diag={:?} mag={:?}",
                    reading.timestamp,
                    index + 1,
                    reading.raw,
                    reading.accumulated,
                    reading.fresh,
                    reading.state_name(),
                    reading.sample_age_us(),
                    reading.diagnostics.map(|diag| diag.raw()),
                    reading.magnitude
                );
            }
        }
        Ok(Some(readings))
    }

    fn wait(
        &mut self,
        duration_us: u64,
        enabled: bool,
        watchdog: &mut Watchdog,
    ) -> Result<Noise, FeedbackError> {
        let deadline = self.now() + duration_us;
        let mut noise = Noise::default();
        while self.now() < deadline {
            check_enable(enabled)?;
            if let Some(readings) = self.tick(enabled)? {
                noise.record(readings);
            }
            watchdog.feed();
        }
        Ok(noise)
    }

    fn next_fresh(&mut self, watchdog: &mut Watchdog) -> Result<[Reading; 2], FeedbackError> {
        let deadline = self.now() + MAX_SAMPLE_INTERVAL_US;
        while self.now() < deadline {
            check_enable(true)?;
            if let Some(readings) = self.tick(true)?
                && readings.iter().all(|reading| reading.fresh)
            {
                return Ok(readings);
            }
            watchdog.feed();
        }
        Err(FeedbackError::MissingFreshReading)
    }

    fn latest_fresh(&self) -> Result<[Reading; 2], FeedbackError> {
        self.latest
            .filter(|readings| {
                let now = self.now();
                readings
                    .iter()
                    .all(|reading| reading.fresh && now - reading.timestamp <= SAMPLE_PERIOD_US * 2)
            })
            .ok_or(FeedbackError::MissingFreshReading)
    }

    fn counters(&self) -> [Counters; 2] {
        self.monitors.each_ref().map(|monitor| monitor.counters)
    }

    fn log_stats(&self, start: [Counters; 2]) {
        let Acquisition {
            max_duration_us,
            max_intervals_us,
            max_gap_since_valid_us,
            omitted,
        } = self.acquisition;
        defmt::info!(
            "acquisition max_duration_us={} max_sample_intervals_us={:?} max_gap_since_valid_us={:?} omitted={}",
            max_duration_us,
            max_intervals_us,
            max_gap_since_valid_us,
            omitted
        );
        for (index, (end, start)) in self.counters().into_iter().zip(start).enumerate() {
            defmt::info!("ENC{} counters={:?}", index + 1, end.since(start));
        }
    }
}

fn measure(
    scales: [JointFeedbackScale; 2],
    measured: [i64; 2],
    delta: [i64; 2],
    directions: &mut [Option<EncoderDirection>; 2],
    noise: [Noise; 2],
    test: usize,
) {
    for (axis, direction) in directions.iter_mut().enumerate() {
        let raw = measured[axis];
        let scale = scales[axis];
        let microsteps = delta[axis] as f64;
        let expected = scale.counts_for_microsteps(microsteps);
        let noise_span: i64 = noise
            .into_iter()
            .filter_map(|window| window.spans()[axis])
            .sum();
        if ((test == 1 && axis == 0) || (test == 3 && axis == 1)) && raw.abs() > noise_span {
            *direction = Some(if raw > 0 {
                EncoderDirection::Normal
            } else {
                EncoderDirection::Inverted
            });
        }
        let calibrated = direction.map(|dir| raw as f64 * dir.sign());
        let error = calibrated.map(|counts| expected - counts);
        defmt::info!(
            "result leg={} ENC{} expected_counts={} measured_counts={} direction={:?} calibrated_counts={:?} error_counts={:?} error_microsteps={:?}",
            test,
            axis + 1,
            expected,
            raw,
            *direction,
            calibrated,
            error,
            error.map(|counts| scale.microsteps_for_counts(counts))
        );
        defmt::info!(
            "angles leg={} ENC{} commanded_motor_degrees={} expected_joint_degrees={} measured_joint_degrees={:?} error_joint_degrees={:?}",
            test,
            axis + 1,
            scale.motor_degrees_for_microsteps(microsteps),
            scale.joint_degrees_for_counts(expected),
            calibrated.map(|counts| scale.joint_degrees_for_counts(counts)),
            error.map(|counts| scale.joint_degrees_for_counts(counts))
        );
    }
}

fn positions(readings: [Reading; 2]) -> Result<[i64; 2], FeedbackError> {
    match readings.map(|reading| reading.accumulated) {
        [Some(first), Some(second)] => Ok([first, second]),
        _ => Err(FeedbackError::MissingFreshReading),
    }
}

fn exercise<'a>(
    motion: &mut Rp2350MotionController<'a, impl OutputPin>,
    feedback: &mut Feedback<impl SpiDevice<u16>, impl SpiDevice<u16>, impl Fn() -> bool>,
    watchdog: &mut Watchdog,
    scales: [JointFeedbackScale; 2],
    prepared: [Option<PreparedPioTrajectory<'a>>; LEGS],
    stats_start: &mut [Counters; 2],
) -> Result<(), FeedbackError> {
    watchdog.write_scratch(Scratch0, STABILIZING);
    *stats_start = feedback.counters();
    feedback.acquisition = Acquisition::default();
    motion.enable_drivers()?;
    check_enable(true)?;
    defmt::info!("drivers enabled GP6=LOW");
    feedback.wait(STABILIZATION_US, true, watchdog)?;
    let reference = feedback.next_fresh(watchdog)?;
    for (monitor, reading) in feedback.monitors.iter_mut().zip(reference) {
        monitor
            .reference(reading)
            .map_err(|_| FeedbackError::FeedbackLost)?;
    }
    motion.reference_position(ORIGIN)?;
    defmt::info!(
        "relative reference established after stabilization_us={} raw={:?}",
        STABILIZATION_US,
        reference.map(|reading| reading.raw)
    );
    let mut before = feedback.wait(SETTLE_US, true, watchdog)?;
    defmt::info!(
        "initial energized noise_peak_to_peak_counts={:?}",
        before.spans()
    );
    feedback.log_stats(*stats_start);

    let mut directions = [None; 2];
    for (index, trajectory) in prepared.into_iter().enumerate() {
        let test = index + 1;
        *stats_start = feedback.counters();
        feedback.acquisition = Acquisition::default();
        let target = TARGETS[test];
        let start = TARGETS[index];
        let delta = [target[0] - start[0], target[1] - start[1]];
        let baseline = positions(feedback.latest_fresh()?)?;
        defmt::info!(
            "leg={} start_steps={:?} delta_steps={:?} target_steps={:?} baseline_counts={:?}",
            test,
            start,
            delta,
            target,
            baseline
        );
        let trajectory = trajectory.ok_or(FeedbackError::UnexpectedPreparedSteps)?;
        motion.accept_prepared(trajectory)?;
        watchdog.write_scratch(Scratch0, RUNNING);
        check_enable(true)?;
        motion.start(EXECUTION_TIMEOUT_US)?;
        let started = feedback.now();
        let report = loop {
            check_enable(true)?;
            feedback.tick(true)?;
            if let Some(report) = motion.poll()? {
                break report;
            }
            watchdog.feed();
        };
        if let Some(error) = report.disable_error {
            return Err(error.into());
        }
        report.execution.result.map_err(MotionError::from)?;
        if motion.commanded_position() != Some(steps(target)) {
            return Err(FeedbackError::UnexpectedCommandedPosition);
        }
        defmt::info!(
            "completed leg={} execution_us={} blocks={} final_queued={}",
            test,
            feedback.now() - started,
            report.execution.blocks_queued,
            report.execution.final_queued
        );
        let mut after = feedback.wait(SETTLE_US, true, watchdog)?;
        let settled = feedback.next_fresh(watchdog)?;
        after.record(settled);
        let end = positions(settled)?;
        defmt::info!(
            "settled leg={} elapsed_us={} final_counts={:?} noise_before_counts_pp={:?} noise_after_counts_pp={:?}",
            test,
            SETTLE_US,
            end,
            before.spans(),
            after.spans()
        );
        measure(
            scales,
            [end[0] - baseline[0], end[1] - baseline[1]],
            delta,
            &mut directions,
            [before, after],
            test,
        );
        feedback.log_stats(*stats_start);
        before = after;
    }

    if directions.iter().any(Option::is_none) {
        return Err(FeedbackError::MissingDirection);
    }
    Ok(())
}

pub(crate) fn run(
    (executor, pio, timer): (StreamingDmaExecutor, PIO<pac::PIO0>, Timer<CopyableTimer0>),
    mut watchdog: Watchdog,
    psm: pac::PSM,
    enable_pin: impl OutputPin,
    system_clock_hz: u64,
    (spi, cs1, cs2): (impl SpiBus<u16>, impl ChipSelectPin, impl ChipSelectPin),
) -> ! {
    let reason = watchdog_registers().reason().read();
    let previous_phase = watchdog.read_scratch(Scratch0);
    start_watchdog(&mut watchdog, &psm, WATCHDOG_US);
    if check_enable(false).is_err() {
        wait_for_watchdog();
    }
    let executor = executor.with_idle_outputs();
    if reason.timer().bit() || reason.force().bit() {
        defmt::error!(
            "watchdog reset previous_phase=0x{=u32:x} timer={} forced={} GP6=HIGH",
            previous_phase,
            reason.timer().bit(),
            reason.force().bit()
        );
        stop_disabled(timer, &mut watchdog);
    }

    defmt::info!(
        "motor feedback bring-up SPI0=1000000Hz MODE_1 16bit acquisition=100Hz RTT=20Hz max_sample_interval_us={} watchdog_us={}",
        MAX_SAMPLE_INTERVAL_US,
        WATCHDOG_US
    );
    let driver = DriverEnable::new(enable_pin, EnablePolarity::ActiveLow).unwrap();
    let config = PioExecutionConfig {
        timebase: StepTimeBase::new(100_000).unwrap(),
        timing: StepDirTiming::new(10_000, 10_000, 10_000, 10_000).unwrap(),
        pio_frequency_hz: u64::from(PIO_HZ),
        initial_first_direction: StepDirection::Negative,
        initial_second_direction: StepDirection::Positive,
        first_positive_is_high: true,
        second_positive_is_high: true,
    };
    let [Some(first_scale), Some(second_scale)] =
        MOTOR_TURNS_PER_JOINT_TURN.map(JointFeedbackScale::new)
    else {
        defmt::error!("invalid mechanical transmission");
        stop_disabled(timer, &mut watchdog);
    };
    let scales = [first_scale, second_scale];
    defmt::info!(
        "configuration motor_full_steps_per_rev={} driver_microsteps_per_full_step_nominal={} driver_microsteps_confirmed=false encoder_counts_per_joint_rev={}",
        FULL_STEPS_PER_MOTOR_REVOLUTION,
        NOMINAL_MICROSTEPS_PER_FULL_STEP,
        COUNTS_PER_REVOLUTION
    );
    for (axis, scale) in scales.into_iter().enumerate() {
        defmt::info!(
            "configuration ENC{} motor_turns_per_joint_turn={} microsteps_per_joint_rev={} counts_per_microstep={}",
            axis + 1,
            MOTOR_TURNS_PER_JOINT_TURN[axis],
            scale.microsteps_per_joint_revolution(),
            scale.counts_per_microstep()
        );
    }
    let converter = JointToStepsConverter::new(
        first_scale.microsteps_per_joint_radian(),
        second_scale.microsteps_per_joint_radian(),
    )
    .unwrap();
    let mut motion = Rp2350MotionController::new(
        (executor, pio, timer, driver),
        converter,
        config,
        system_clock_hz,
    )
    .unwrap_or_else(|(_, error)| panic!("controlador: {error:?}"));
    let shared = SharedSpiBus::new(spi);
    let delay = MinimumDelay(timer);
    let mut encoders = (
        As5048a::new(As5048aSpiDevice::new(&shared, cs1, delay), delay),
        As5048a::new(As5048aSpiDevice::new(&shared, cs2, delay), delay),
    );
    // Deja arrancar los AS5048A con el watchdog ya activo.
    for _ in 0..10 {
        watchdog.feed();
        let mut timer = timer;
        timer.delay_ms(10);
    }
    let first_clear = encoders.0.clear_error();
    let second_clear = encoders.1.clear_error();
    defmt::info!(
        "AS5048A startup clear_error ENC1={:?} ENC2={:?}",
        defmt::Debug2Format(&first_clear),
        defmt::Debug2Format(&second_clear)
    );
    let config = AngleTrackingConfig::new(MAX_SAMPLE_INTERVAL_US).unwrap();
    let mut feedback = Feedback {
        encoders,
        bus_faulted: || shared.is_faulted(),
        timer,
        monitors: core::array::from_fn(|_| EncoderMonitor::new(config)),
        latest: None,
        last_valid_us: [None; 2],
        next_us: timer.get_counter().ticks(),
        next_report_us: 0,
        acquisition: Acquisition::default(),
    };

    let storage = cortex_m::singleton!(
        : [[PioCommandWord; WORDS_PER_LEG]; LEGS] = [[PioCommandWord::END; WORDS_PER_LEG]; LEGS]
    )
    .unwrap();
    let mut stats_start = feedback.counters();
    let result = (|storage: &'static mut [[PioCommandWord; WORDS_PER_LEG]; LEGS]| {
        check_idle_pads()?;
        feedback.wait(50_000, false, &mut watchdog)?;
        feedback.latest_fresh()?;
        defmt::info!("both encoders healthy, drivers disabled GP6=HIGH");
        watchdog.write_scratch(Scratch0, PREPARING);
        start_watchdog(&mut watchdog, &psm, PREPARATION_WATCHDOG_US);
        let prepared = prepare(&motion, scales, storage, &mut watchdog, timer);
        start_watchdog(&mut watchdog, &psm, WATCHDOG_US);
        let prepared = prepared?;
        feedback.restart_acquisition();
        stats_start = feedback.counters();
        feedback.wait(50_000, false, &mut watchdog)?;
        feedback.latest_fresh()?;

        MOTOR_FEEDBACK_AUTHORIZE.store(0, Ordering::Relaxed);
        watchdog.write_scratch(Scratch0, WAITING);
        defmt::info!(
            "waiting for SWD authorization token=0x{=u32:x} address=0x{=u32:x}",
            AUTHORIZE_MOVEMENT,
            MOTOR_FEEDBACK_AUTHORIZE.as_ptr() as u32
        );
        while MOTOR_FEEDBACK_AUTHORIZE.load(Ordering::Relaxed) != AUTHORIZE_MOVEMENT {
            check_idle_pads()?;
            feedback.tick(false)?;
            watchdog.feed();
            let mut timer = timer;
            timer.delay_us(1_000);
        }
        MOTOR_FEEDBACK_AUTHORIZE.store(0, Ordering::Relaxed);
        check_idle_pads()?;
        feedback.latest_fresh()?;
        defmt::info!("movement authorized");
        exercise(
            &mut motion,
            &mut feedback,
            &mut watchdog,
            scales,
            prepared,
            &mut stats_start,
        )
    })(storage);

    watchdog.write_scratch(Scratch0, DISABLING);
    let disable = motion.disable_drivers();
    let disabled = motion.driver_state() == DriverState::Disabled
        && !motion.driver_disable_failed()
        && check_enable(false).is_ok();
    let reference_invalidated = motion.commanded_position().is_none();
    let step_low = gpio_levels() & STEP_MASK == 0;
    if !disabled {
        defmt::error!("cannot confirm driver disable GP6; watchdog recovery");
        wait_for_watchdog();
    }
    watchdog.feed();
    defmt::info!(
        "drivers disabled GP6=HIGH step_low={} reference_invalidated={} disable_result={:?}",
        step_low,
        reference_invalidated,
        defmt::Debug2Format(&disable)
    );
    match result {
        Ok(()) if step_low && reference_invalidated && disable.is_ok() => {
            defmt::info!("motor feedback sequence complete");
        }
        Ok(()) => defmt::error!("motor feedback stopped; cleanup verification failed"),
        Err(error) => {
            match error {
                FeedbackError::Motion(error) => defmt::error!(
                    "motor feedback aborted motion={:?}",
                    defmt::Debug2Format(&error)
                ),
                error => defmt::error!(
                    "motor feedback aborted reason={:?}",
                    defmt::Debug2Format(&error)
                ),
            }
            feedback.log_stats(stats_start);
        }
    }
    stop_disabled(timer, &mut watchdog)
}

fn stop_disabled(mut timer: Timer<CopyableTimer0>, watchdog: &mut Watchdog) -> ! {
    MOTOR_FEEDBACK_AUTHORIZE.store(0, Ordering::Relaxed);
    watchdog.write_scratch(Scratch0, STOPPED);
    loop {
        if check_enable(false).is_err() {
            wait_for_watchdog();
        }
        watchdog.feed();
        timer.delay_ms(10);
    }
}

fn wait_for_watchdog() -> ! {
    loop {
        cortex_m::asm::wfi();
    }
}
