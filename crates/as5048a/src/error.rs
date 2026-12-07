//! Errores del protocolo, del transporte SPI y del seguimiento angular.

/// Error al construir un comando o validar una respuesta del AS5048A.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProtocolError {
    /// La dirección no cabe en los 14 bits del campo de registro.
    InvalidRegisterAddress,
    /// La respuesta tiene un número impar de bits en uno.
    InvalidParity,
    /// El sensor reportó un error de comunicación mediante el bit EF.
    SensorErrorFlag,
    /// El valor del registro de diagnóstico excede su campo de 14 bits.
    InvalidDiagnosticValue,
}

/// Fallo de una operación del driver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriverError<E> {
    /// El dispositivo SPI devolvió un error de transporte.
    Spi(E),
    /// La dirección o la respuesta incumplió el protocolo del sensor.
    Protocol(ProtocolError),
}

impl<E> From<ProtocolError> for DriverError<E> {
    fn from(error: ProtocolError) -> Self {
        Self::Protocol(error)
    }
}

/// Error al establecer o actualizar la referencia angular.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AngleTrackingError {
    /// La lectura excede el rango de 14 bits del encoder.
    InvalidRawAngle,
    /// Dos lecturas están separadas exactamente por media revolución.
    AmbiguousDisplacement,
    /// La nueva posición acumulada rebasa el rango de `i64`.
    AccumulationOverflow,
}

/// Error de configuración, muestreo o referencia del seguimiento temporal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimedAngleTrackingError {
    /// El intervalo máximo o los parámetros para calcularlo son inválidos.
    InvalidConfiguration,
    /// La marca retrocede respecto de la última muestra válida o la duplica al actualizar.
    NonMonotonicTimestamp,
    /// Se superó el intervalo máximo desde la última muestra válida.
    SampleIntervalExceeded,
    /// Se perdió la referencia multivuelta y hace falta un restablecimiento explícito.
    TrackingLost,
    /// Falló la validación o la acumulación de la lectura angular.
    Angle(AngleTrackingError),
}
