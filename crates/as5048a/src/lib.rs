#![no_std]

//! Driver SPI y seguimiento angular multivuelta del encoder AS5048A.
//!
//! Cada instancia de [`As5048a`] usa un [`embedded_hal::spi::SpiDevice`] con
//! su propio CSn. Varios dispositivos pueden compartir el mismo bus SPI.
//! [`AngleTracker`] acumula la posición relativa a partir de las lecturas de ángulo.
//! [`TimedAngleTracker`] comprueba la validez temporal de ese seguimiento.

pub mod angle_tracker;
pub mod diagnostics;
pub mod driver;
pub mod error;
pub mod protocol;
pub mod registers;
pub mod timed_angle_tracker;

pub use angle_tracker::AngleTracker;
pub use diagnostics::Diagnostics;
pub use driver::As5048a;
pub use error::{AngleTrackingError, DriverError, ProtocolError, TimedAngleTrackingError};
pub use timed_angle_tracker::{AngleTrackingConfig, TimedAngleTracker, TrackingState};
