//! Acceso al encoder mediante un dispositivo SPI de `embedded-hal`.

use embedded_hal::{delay::DelayNs, spi::SpiDevice};

use crate::{
    DriverError, ProtocolError,
    protocol::{DATA_MASK, build_read_command, decode_response, has_even_parity},
    registers::{
        ANGLE_REGISTER, CLEAR_ERROR_REGISTER, DIAGNOSTICS_REGISTER, MAGNITUDE_REGISTER, NOP,
    },
};

/// Driver de un AS5048A con un dispositivo SPI y un temporizador propios.
///
/// El `SpiDevice` debe usar modo SPI 1, palabras de 16 bits, MSB primero y
/// CSn activo en bajo. También debe garantizar los tiempos de establecimiento y
/// mantenimiento de CSn respecto al reloj. El driver deja pasar 1 µs después
/// de cada transacción, incluso si esta devuelve un error.
pub struct As5048a<SPI, DELAY> {
    spi: SPI,
    delay: DELAY,
}

impl<SPI, DELAY> As5048a<SPI, DELAY>
where
    SPI: SpiDevice<u16>,
    DELAY: DelayNs,
{
    /// Guarda el dispositivo y el temporizador para las operaciones posteriores.
    pub const fn new(spi: SPI, delay: DELAY) -> Self {
        Self { spi, delay }
    }

    /// Devuelve el dispositivo SPI y el temporizador.
    pub fn release(self) -> (SPI, DELAY) {
        (self.spi, self.delay)
    }

    fn transfer_frame(&mut self, command: u16) -> Result<u16, DriverError<SPI::Error>> {
        let mut frame = [command];
        let result = self.spi.transfer_in_place(&mut frame);

        self.delay.delay_us(1);

        result.map_err(DriverError::Spi)?;
        Ok(frame[0])
    }

    /// Lee los 14 bits de datos de un registro en dos transacciones.
    ///
    /// La primera respuesta corresponde al comando anterior. La segunda
    /// contiene el registro solicitado y se valida antes de devolver sus datos.
    /// Para consultar [`CLEAR_ERROR_REGISTER`], usa [`Self::clear_error`],
    /// que admite EF en la respuesta de ese registro y verifica la limpieza.
    pub fn read_register(&mut self, address: u16) -> Result<u16, DriverError<SPI::Error>> {
        let command = build_read_command(address)?;
        self.transfer_frame(command)?;
        let response = self.transfer_frame(NOP)?;

        Ok(decode_response(response)?)
    }

    /// Lee el ángulo en cuentas enteras de 14 bits.
    pub fn read_angle(&mut self) -> Result<u16, DriverError<SPI::Error>> {
        self.read_register(ANGLE_REGISTER)
    }

    /// Lee la magnitud reportada por el sensor.
    pub fn read_magnitude(&mut self) -> Result<u16, DriverError<SPI::Error>> {
        self.read_register(MAGNITUDE_REGISTER)
    }

    /// Lee las banderas de diagnóstico y el valor de ganancia automática.
    pub fn read_diagnostics(&mut self) -> Result<u16, DriverError<SPI::Error>> {
        self.read_register(DIAGNOSTICS_REGISTER)
    }

    /// Lee el registro de errores y verifica que la bandera EF se haya limpiado.
    ///
    /// La segunda trama puede traer EF activo junto al registro de errores.
    /// Tras validar su paridad, una tercera trama confirma que EF esté inactivo.
    pub fn clear_error(&mut self) -> Result<u16, DriverError<SPI::Error>> {
        let command = build_read_command(CLEAR_ERROR_REGISTER)?;
        self.transfer_frame(command)?;
        let response = self.transfer_frame(NOP)?;

        if !has_even_parity(response) {
            return Err(ProtocolError::InvalidParity.into());
        }
        let error_register = response & DATA_MASK;

        decode_response(self.transfer_frame(NOP)?)?;
        Ok(error_register)
    }
}
