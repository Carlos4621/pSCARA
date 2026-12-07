#![no_std]

//! Driver y protocolo SPI de 16 bits del encoder AS5048A.
//!
//! Cada instancia de [`As5048a`] usa un [`embedded_hal::spi::SpiDevice`] con
//! su propio CSn. Varios dispositivos pueden compartir el mismo bus SPI.

pub mod driver;
pub mod error;
pub mod protocol;
pub mod registers;

pub use driver::As5048a;
pub use error::{DriverError, ProtocolError};
