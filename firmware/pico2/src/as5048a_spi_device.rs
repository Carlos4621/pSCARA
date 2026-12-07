use core::cell::{Cell, RefCell};

use embedded_hal::{
    delay::DelayNs,
    digital::{self, OutputPin},
    spi::{self, Operation, SpiBus, SpiDevice},
};

#[cfg(test)]
#[path = "../tests/shared_spi_device.rs"]
mod tests;

const CS_DELAY_US: u32 = 1;

#[derive(Debug)]
pub enum SpiDeviceError<BUS, CS> {
    Bus(BUS),
    ChipSelect(CS),
    ChipSelectStillLow,
    BusBusy,
    BusFaulted,
}

impl<BUS: spi::Error, CS: digital::Error> spi::Error for SpiDeviceError<BUS, CS> {
    fn kind(&self) -> spi::ErrorKind {
        match self {
            Self::Bus(error) => error.kind(),
            Self::ChipSelect(_) | Self::ChipSelectStillLow | Self::BusFaulted => {
                spi::ErrorKind::ChipSelectFault
            }
            Self::BusBusy => spi::ErrorKind::Other,
        }
    }
}

/// Bus local a un núcleo. Un fallo de deselección bloquea el bus hasta reiniciar.
pub struct SharedSpiBus<BUS> {
    bus: RefCell<BUS>,
    faulted: Cell<bool>,
}

impl<BUS> SharedSpiBus<BUS> {
    pub const fn new(bus: BUS) -> Self {
        Self {
            bus: RefCell::new(bus),
            faulted: Cell::new(false),
        }
    }

    pub fn is_faulted(&self) -> bool {
        self.faulted.get()
    }
}

/// Salida CSn con lectura del nivel del pin, además de la escritura.
pub trait ChipSelectPin: OutputPin {
    fn is_high(&mut self) -> Result<bool, Self::Error>;
}

/// Dispositivo SPI con una salida CSn inicialmente alta y acceso al bus compartido.
pub struct As5048aSpiDevice<'a, BUS, CS, DELAY> {
    shared: &'a SharedSpiBus<BUS>,
    cs: CS,
    delay: DELAY,
}

impl<'a, BUS, CS, DELAY> As5048aSpiDevice<'a, BUS, CS, DELAY> {
    pub const fn new(shared: &'a SharedSpiBus<BUS>, cs: CS, delay: DELAY) -> Self {
        Self { shared, cs, delay }
    }
}

impl<BUS: SpiBus<u16>, CS: OutputPin, DELAY> spi::ErrorType
    for As5048aSpiDevice<'_, BUS, CS, DELAY>
{
    type Error = SpiDeviceError<BUS::Error, CS::Error>;
}

impl<BUS: SpiBus<u16>, CS: ChipSelectPin, DELAY: DelayNs> SpiDevice<u16>
    for As5048aSpiDevice<'_, BUS, CS, DELAY>
{
    fn transaction(&mut self, operations: &mut [Operation<'_, u16>]) -> Result<(), Self::Error> {
        if self.shared.is_faulted() {
            return Err(SpiDeviceError::BusFaulted);
        }
        let mut bus = self
            .shared
            .bus
            .try_borrow_mut()
            .map_err(|_| SpiDeviceError::BusBusy)?;

        let operations_result = self
            .cs
            .set_low()
            .map_err(SpiDeviceError::ChipSelect)
            .and_then(|()| {
                self.delay.delay_us(CS_DELAY_US);
                execute_operations(&mut *bus, &mut self.delay, operations)
                    .map_err(SpiDeviceError::Bus)
            });

        let flush_result = bus.flush().map_err(SpiDeviceError::Bus);
        self.delay.delay_us(CS_DELAY_US);
        let deselect_result = self.cs.set_high().map_err(SpiDeviceError::ChipSelect);
        self.delay.delay_us(CS_DELAY_US);
        let deselect_result = deselect_result.and_then(|()| {
            match self.cs.is_high().map_err(SpiDeviceError::ChipSelect)? {
                true => Ok(()),
                false => Err(SpiDeviceError::ChipSelectStillLow),
            }
        });
        if deselect_result.is_err() {
            self.shared.faulted.set(true);
        }
        drop(bus);

        // La primera falla conserva prioridad mientras se completa la deselección.
        operations_result.and(flush_result).and(deselect_result)
    }
}

fn execute_operations<BUS: SpiBus<u16>>(
    bus: &mut BUS,
    delay: &mut impl DelayNs,
    operations: &mut [Operation<'_, u16>],
) -> Result<(), BUS::Error> {
    for operation in operations {
        match operation {
            Operation::Read(words) => bus.read(words)?,
            Operation::Write(words) => bus.write(words)?,
            Operation::Transfer(read, write) => bus.transfer(read, write)?,
            Operation::TransferInPlace(words) => bus.transfer_in_place(words)?,
            Operation::DelayNs(ns) => {
                bus.flush()?;
                delay.delay_ns(*ns);
            }
        }
    }
    Ok(())
}
