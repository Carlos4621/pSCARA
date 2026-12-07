//! Errores del protocolo y del transporte SPI.

/// Error al construir un comando o validar una respuesta del AS5048A.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProtocolError {
    /// La dirección no cabe en los 14 bits del campo de registro.
    InvalidRegisterAddress,
    /// La respuesta tiene un número impar de bits en uno.
    InvalidParity,
    /// El sensor reportó un error de comunicación mediante el bit EF.
    SensorErrorFlag,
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
