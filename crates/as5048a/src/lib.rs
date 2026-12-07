#![no_std]

//! Protocolo de tramas SPI de 16 bits del encoder AS5048A.
//!
//! La respuesta a un comando de lectura se recibe durante la siguiente trama.
//! Para obtenerla, el transporte puede enviar [`registers::NOP`] en una
//! transacción SPI independiente y pasar la palabra recibida a
//! [`protocol::decode_response`].

pub mod error;
pub mod protocol;
pub mod registers;

pub use error::ProtocolError;
