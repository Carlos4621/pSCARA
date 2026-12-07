//! Direcciones de registro de 14 bits y constantes del encoder.

/// Trama completa para un comando sin operación.
pub const NOP: u16 = 0x0000;

/// Dirección del registro de errores. Su lectura limpia la bandera EF.
pub const CLEAR_ERROR_REGISTER: u16 = 0x0001;
/// Dirección del registro de diagnóstico y control automático de ganancia.
pub const DIAGNOSTICS_REGISTER: u16 = 0x3FFD;
/// Dirección del registro de magnitud.
pub const MAGNITUDE_REGISTER: u16 = 0x3FFE;
/// Dirección del registro de ángulo.
pub const ANGLE_REGISTER: u16 = 0x3FFF;

/// Número de cuentas angulares en una revolución completa.
pub const COUNTS_PER_REVOLUTION: u32 = 16_384;
