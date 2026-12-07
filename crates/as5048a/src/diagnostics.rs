//! Interpretación del registro de diagnóstico y ganancia automática.

use crate::{ProtocolError, protocol::DATA_MASK};

/// Valor de 14 bits del registro de diagnóstico del AS5048A.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Diagnostics {
    raw: u16,
}

impl Diagnostics {
    /// Valida el valor de datos devuelto por `read_diagnostics`.
    pub fn new(raw: u16) -> Result<Self, ProtocolError> {
        if raw > DATA_MASK {
            return Err(ProtocolError::InvalidDiagnosticValue);
        }
        Ok(Self { raw })
    }

    /// Devuelve el valor completo de 14 bits, incluidos los bits reservados.
    pub const fn raw(&self) -> u16 {
        self.raw
    }

    /// Devuelve la ganancia automática en el rango `0..=255`.
    pub const fn agc(&self) -> u8 {
        (self.raw & 0x00FF) as u8
    }

    /// Indica que terminó la compensación de offset.
    pub const fn ocf(&self) -> bool {
        self.raw & (1 << 8) != 0
    }

    /// Indica un desbordamiento del CORDIC.
    pub const fn cof(&self) -> bool {
        self.raw & (1 << 9) != 0
    }

    /// Indica que el campo magnético es demasiado fuerte.
    pub const fn comp_low(&self) -> bool {
        self.raw & (1 << 10) != 0
    }

    /// Indica que el campo magnético es demasiado débil.
    pub const fn comp_high(&self) -> bool {
        self.raw & (1 << 11) != 0
    }

    /// Indica que terminó la compensación y que el CORDIC produjo un ángulo válido.
    pub const fn is_angle_valid(&self) -> bool {
        self.ocf() && !self.cof()
    }

    /// Indica que las dos banderas de campo magnético están desactivadas.
    pub const fn is_magnetic_field_valid(&self) -> bool {
        !self.comp_low() && !self.comp_high()
    }

    /// Indica que el ángulo y el campo magnético cumplen sus validaciones.
    pub const fn is_healthy(&self) -> bool {
        self.is_angle_valid() && self.is_magnetic_field_valid()
    }
}
