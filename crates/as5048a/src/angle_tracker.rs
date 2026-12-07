//! Desenrollado angular de las cuentas del encoder.

use crate::{AngleTrackingError, registers::COUNTS_PER_REVOLUTION};

const REVOLUTION: i32 = COUNTS_PER_REVOLUTION as i32;
const HALF_REVOLUTION: i32 = REVOLUTION / 2;

/// Posición multivuelta del eje medido respecto de una lectura inicial.
///
/// Para interpretar los desplazamientos correctamente, el eje debe girar menos
/// de media revolución entre dos lecturas válidas. Cuando se pierde esa
/// garantía, el llamador puede fijar otro origen relativo con [`Self::reset`].
///
/// ```
/// use as5048a::{AngleTracker, AngleTrackingError};
///
/// let mut tracker = AngleTracker::new(15_000)?;
/// tracker.update(16_000)?;
/// tracker.update(616)?;
/// assert_eq!(tracker.accumulated_counts(), 2000);
/// # Ok::<(), AngleTrackingError>(())
/// ```
#[derive(Debug)]
pub struct AngleTracker {
    previous_raw: u16,
    accumulated_counts: i64,
}

impl AngleTracker {
    /// Establece `initial_raw` como el origen de cero cuentas.
    pub fn new(initial_raw: u16) -> Result<Self, AngleTrackingError> {
        validate_raw(initial_raw)?;
        Ok(Self {
            previous_raw: initial_raw,
            accumulated_counts: 0,
        })
    }

    /// Incorpora una lectura y devuelve la posición acumulada en cuentas.
    /// Un error conserva la lectura anterior y la posición acumulada.
    pub fn update(&mut self, raw: u16) -> Result<i64, AngleTrackingError> {
        validate_raw(raw)?;

        let delta = i32::from(raw) - i32::from(self.previous_raw);
        if delta.abs() == HALF_REVOLUTION {
            return Err(AngleTrackingError::AmbiguousDisplacement);
        }

        let delta = if delta > HALF_REVOLUTION {
            delta - REVOLUTION
        } else if delta < -HALF_REVOLUTION {
            delta + REVOLUTION
        } else {
            delta
        };
        let accumulated = self
            .accumulated_counts
            .checked_add(i64::from(delta))
            .ok_or(AngleTrackingError::AccumulationOverflow)?;

        self.previous_raw = raw;
        self.accumulated_counts = accumulated;
        Ok(accumulated)
    }

    /// Devuelve la posición relativa acumulada en cuentas enteras.
    pub const fn accumulated_counts(&self) -> i64 {
        self.accumulated_counts
    }

    /// Devuelve la última lectura aceptada, incluida la usada como origen.
    pub const fn previous_raw(&self) -> u16 {
        self.previous_raw
    }

    /// Convierte la posición relativa acumulada a radianes.
    pub fn radians(&self) -> f64 {
        self.accumulated_counts as f64 * (core::f64::consts::TAU / f64::from(COUNTS_PER_REVOLUTION))
    }

    /// Convierte la posición relativa acumulada a grados.
    pub fn degrees(&self) -> f64 {
        self.accumulated_counts as f64 * (360.0 / f64::from(COUNTS_PER_REVOLUTION))
    }

    /// Establece un nuevo origen de cero cuentas a partir de una lectura válida.
    pub fn reset(&mut self, raw: u16) -> Result<(), AngleTrackingError> {
        *self = Self::new(raw)?;
        Ok(())
    }
}

fn validate_raw(raw: u16) -> Result<(), AngleTrackingError> {
    if u32::from(raw) >= COUNTS_PER_REVOLUTION {
        return Err(AngleTrackingError::InvalidRawAngle);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn positive_overflow_preserves_the_previous_state() {
        let mut tracker = AngleTracker {
            previous_raw: 0,
            accumulated_counts: i64::MAX - 1,
        };

        assert_eq!(tracker.update(1), Ok(i64::MAX));
        assert_eq!(
            tracker.update(2),
            Err(AngleTrackingError::AccumulationOverflow)
        );
        assert_eq!(tracker.previous_raw(), 1);
        assert_eq!(tracker.accumulated_counts(), i64::MAX);
        assert_eq!(tracker.update(0), Ok(i64::MAX - 1));
    }

    #[test]
    fn negative_overflow_preserves_the_previous_state() {
        let mut tracker = AngleTracker {
            previous_raw: 0,
            accumulated_counts: i64::MIN + 1,
        };

        assert_eq!(tracker.update(16_383), Ok(i64::MIN));
        assert_eq!(
            tracker.update(16_382),
            Err(AngleTrackingError::AccumulationOverflow)
        );
        assert_eq!(tracker.previous_raw(), 16_383);
        assert_eq!(tracker.accumulated_counts(), i64::MIN);
        assert_eq!(tracker.update(0), Ok(i64::MIN + 1));
    }
}
