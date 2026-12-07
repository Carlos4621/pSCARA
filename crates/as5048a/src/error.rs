//! Errores al codificar o decodificar una trama.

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
