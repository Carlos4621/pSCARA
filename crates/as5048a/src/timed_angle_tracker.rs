//! Supervisión temporal de la posición multivuelta del encoder.

use crate::{AngleTracker, AngleTrackingError, TimedAngleTrackingError};

/// Límite inclusivo del tiempo entre muestras válidas.
#[derive(Debug, Clone, Copy)]
pub struct AngleTrackingConfig {
    max_sample_interval_us: u64,
}

impl AngleTrackingConfig {
    /// Usa un intervalo máximo de al menos un microsegundo.
    pub fn new(max_sample_interval_us: u64) -> Result<Self, TimedAngleTrackingError> {
        if max_sample_interval_us == 0 {
            return Err(TimedAngleTrackingError::InvalidConfiguration);
        }
        Ok(Self {
            max_sample_interval_us,
        })
    }

    /// Calcula el intervalo máximo a partir de una cota física positiva y finita
    /// en rad/s y un factor de seguridad estrictamente entre cero y uno.
    /// El intervalo se redondea hacia abajo a microsegundos enteros.
    pub fn from_max_angular_velocity(
        max_velocity_rad_s: f64,
        safety_factor: f64,
    ) -> Result<Self, TimedAngleTrackingError> {
        if !max_velocity_rad_s.is_finite()
            || max_velocity_rad_s <= 0.0
            || !(safety_factor > 0.0 && safety_factor < 1.0)
        {
            return Err(TimedAngleTrackingError::InvalidConfiguration);
        }

        // Dividir primero conserva la precisión cuando ambos parámetros son subnormales.
        let interval_us =
            (safety_factor / max_velocity_rad_s) * (core::f64::consts::PI * 1_000_000.0);
        // u64::MAX se redondea a 2^64 como f64. Ese límite es exclusivo.
        if !(1.0..u64::MAX as f64).contains(&interval_us) {
            return Err(TimedAngleTrackingError::InvalidConfiguration);
        }

        Self::new(interval_us as u64)
    }

    /// Devuelve el intervalo máximo en microsegundos.
    pub const fn max_sample_interval_us(&self) -> u64 {
        self.max_sample_interval_us
    }
}

/// Estado de la referencia multivuelta.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrackingState {
    /// Las muestras aceptadas conservan la referencia.
    Tracking,
    /// La referencia se perdió y requiere un restablecimiento explícito.
    Lost,
}

/// Seguimiento multivuelta supervisado con marcas de tiempo en microsegundos.
///
/// La validez temporal se comprueba al llamar a [`Self::update`] o
/// [`Self::check_timeout`]. Las consultas devuelven la última posición aceptada
/// mientras el estado sea [`TrackingState::Tracking`].
#[derive(Debug)]
pub struct TimedAngleTracker {
    tracker: AngleTracker,
    config: AngleTrackingConfig,
    last_timestamp_us: u64,
    state: TrackingState,
}

impl TimedAngleTracker {
    /// Inicia el seguimiento con una lectura válida como origen relativo.
    pub fn new(
        initial_raw: u16,
        timestamp_us: u64,
        config: AngleTrackingConfig,
    ) -> Result<Self, TimedAngleTrackingError> {
        Ok(Self {
            tracker: AngleTracker::new(initial_raw).map_err(TimedAngleTrackingError::Angle)?,
            config,
            last_timestamp_us: timestamp_us,
            state: TrackingState::Tracking,
        })
    }

    /// Incorpora una lectura con una marca estrictamente posterior a la última aceptada.
    /// El intervalo puede ser igual al máximo. Una muestra rechazada conserva
    /// la última marca válida.
    pub fn update(&mut self, raw: u16, timestamp_us: u64) -> Result<i64, TimedAngleTrackingError> {
        if self.check_interval(timestamp_us)? == 0 {
            return Err(TimedAngleTrackingError::NonMonotonicTimestamp);
        }

        let counts = self
            .tracker
            .update(raw)
            .map_err(|error| self.record_angle_error(error))?;
        self.last_timestamp_us = timestamp_us;
        Ok(counts)
    }

    /// Comprueba el tiempo transcurrido desde la última lectura aceptada.
    /// Permite consultar en la misma marca temporal sin incorporarla como muestra.
    pub fn check_timeout(&mut self, timestamp_us: u64) -> Result<(), TimedAngleTrackingError> {
        self.check_interval(timestamp_us).map(|_| ())
    }

    /// Inicia una nueva referencia relativa con la lectura y marca especificadas.
    /// Si la lectura es inválida, conserva el estado anterior.
    pub fn reset(&mut self, raw: u16, timestamp_us: u64) -> Result<(), TimedAngleTrackingError> {
        self.tracker
            .reset(raw)
            .map_err(TimedAngleTrackingError::Angle)?;
        self.last_timestamp_us = timestamp_us;
        self.state = TrackingState::Tracking;
        Ok(())
    }

    /// Devuelve el estado actual de la referencia.
    pub const fn state(&self) -> TrackingState {
        self.state
    }

    /// Indica si la referencia multivuelta sigue disponible.
    pub const fn is_tracking(&self) -> bool {
        matches!(self.state, TrackingState::Tracking)
    }

    /// Devuelve la marca temporal de la última lectura aceptada.
    pub const fn last_timestamp_us(&self) -> u64 {
        self.last_timestamp_us
    }

    /// Devuelve la posición válida acumulada en cuentas.
    pub fn accumulated_counts(&self) -> Result<i64, TimedAngleTrackingError> {
        self.ensure_tracking()?;
        Ok(self.tracker.accumulated_counts())
    }

    /// Devuelve la posición válida acumulada en radianes.
    pub fn radians(&self) -> Result<f64, TimedAngleTrackingError> {
        self.ensure_tracking()?;
        Ok(self.tracker.radians())
    }

    /// Devuelve la posición válida acumulada en grados.
    pub fn degrees(&self) -> Result<f64, TimedAngleTrackingError> {
        self.ensure_tracking()?;
        Ok(self.tracker.degrees())
    }

    fn ensure_tracking(&self) -> Result<(), TimedAngleTrackingError> {
        if !self.is_tracking() {
            return Err(TimedAngleTrackingError::TrackingLost);
        }
        Ok(())
    }

    fn check_interval(&mut self, timestamp_us: u64) -> Result<u64, TimedAngleTrackingError> {
        self.ensure_tracking()?;
        let elapsed_us = timestamp_us
            .checked_sub(self.last_timestamp_us)
            .ok_or(TimedAngleTrackingError::NonMonotonicTimestamp)?;
        if elapsed_us > self.config.max_sample_interval_us() {
            self.state = TrackingState::Lost;
            return Err(TimedAngleTrackingError::SampleIntervalExceeded);
        }
        Ok(elapsed_us)
    }

    fn record_angle_error(&mut self, error: AngleTrackingError) -> TimedAngleTrackingError {
        if matches!(
            error,
            AngleTrackingError::AmbiguousDisplacement | AngleTrackingError::AccumulationOverflow
        ) {
            self.state = TrackingState::Lost;
        }
        TimedAngleTrackingError::Angle(error)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accumulation_overflow_marks_the_reference_lost() {
        let config = AngleTrackingConfig::new(50_000).unwrap();
        let mut tracker = TimedAngleTracker::new(1000, 0, config).unwrap();
        assert_eq!(tracker.update(2000, 50_000), Ok(1000));

        // El acumulador llega a sus límites en las pruebas de AngleTracker.
        // Aquí se verifica la política temporal ante ese error.
        assert_eq!(
            tracker.record_angle_error(AngleTrackingError::AccumulationOverflow),
            TimedAngleTrackingError::Angle(AngleTrackingError::AccumulationOverflow)
        );
        assert_eq!(tracker.state(), TrackingState::Lost);
        assert_eq!(tracker.last_timestamp_us(), 50_000);
        assert_eq!(
            tracker.accumulated_counts(),
            Err(TimedAngleTrackingError::TrackingLost)
        );
    }
}
