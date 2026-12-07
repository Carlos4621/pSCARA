//! Codificación de comandos de lectura y validación de respuestas.

use crate::ProtocolError;

/// Bit de paridad de la trama.
pub const PARITY_MASK: u16 = 0x8000;
/// Bit de lectura en un comando.
pub const READ_MASK: u16 = 0x4000;
/// Bit de error (EF) en una respuesta.
pub const ERROR_MASK: u16 = 0x4000;
/// Campo de 14 bits para la dirección o los datos.
pub const DATA_MASK: u16 = 0x3FFF;

/// Comprueba la paridad par de los 16 bits de la palabra.
pub const fn has_even_parity(word: u16) -> bool {
    word.count_ones() & 1 == 0
}

/// Ajusta el bit 15 para obtener paridad par y conserva los 15 bits inferiores.
pub const fn with_even_parity(word: u16) -> u16 {
    let word = word & !PARITY_MASK;
    if has_even_parity(word) {
        word
    } else {
        word | PARITY_MASK
    }
}

/// Construye un comando de lectura para una dirección en `0x0000..=0x3FFF`.
pub const fn build_read_command(address: u16) -> Result<u16, ProtocolError> {
    if address > DATA_MASK {
        return Err(ProtocolError::InvalidRegisterAddress);
    }

    Ok(with_even_parity(address | READ_MASK))
}

/// Extrae los 14 bits de datos después de validar la paridad y el bit EF,
/// en ese orden.
pub const fn decode_response(word: u16) -> Result<u16, ProtocolError> {
    if !has_even_parity(word) {
        return Err(ProtocolError::InvalidParity);
    }
    if word & ERROR_MASK != 0 {
        return Err(ProtocolError::SensorErrorFlag);
    }

    Ok(word & DATA_MASK)
}
