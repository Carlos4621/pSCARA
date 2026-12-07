use embedded_hal::{
    delay::DelayNs,
    digital::{self, OutputPin},
    spi::{self, Operation, SpiBus, SpiDevice},
};

const CS_DELAY_US: u32 = 1;

#[derive(Debug)]
pub enum SpiDeviceError<BUS, CS> {
    Bus(BUS),
    ChipSelect(CS),
}

impl<BUS: spi::Error, CS: digital::Error> spi::Error for SpiDeviceError<BUS, CS> {
    fn kind(&self) -> spi::ErrorKind {
        match self {
            Self::Bus(error) => error.kind(),
            Self::ChipSelect(_) => spi::ErrorKind::ChipSelectFault,
        }
    }
}

/// Dispositivo SPI que posee el bus y una salida CSn inicialmente alta.
pub struct As5048aSpiDevice<BUS, CS, DELAY> {
    bus: BUS,
    cs: CS,
    delay: DELAY,
}

impl<BUS, CS, DELAY> As5048aSpiDevice<BUS, CS, DELAY> {
    pub const fn new(bus: BUS, cs: CS, delay: DELAY) -> Self {
        Self { bus, cs, delay }
    }
}

impl<BUS: SpiBus<u16>, CS: OutputPin, DELAY> spi::ErrorType for As5048aSpiDevice<BUS, CS, DELAY> {
    type Error = SpiDeviceError<BUS::Error, CS::Error>;
}

impl<BUS: SpiBus<u16>, CS: OutputPin, DELAY: DelayNs> SpiDevice<u16>
    for As5048aSpiDevice<BUS, CS, DELAY>
{
    fn transaction(&mut self, operations: &mut [Operation<'_, u16>]) -> Result<(), Self::Error> {
        let operations_result = self
            .cs
            .set_low()
            .map_err(SpiDeviceError::ChipSelect)
            .and_then(|()| {
                self.delay.delay_us(CS_DELAY_US);
                self.execute_operations(operations)
                    .map_err(SpiDeviceError::Bus)
            });

        let flush_result = self.bus.flush().map_err(SpiDeviceError::Bus);
        self.delay.delay_us(CS_DELAY_US);
        let deselect_result = self.cs.set_high().map_err(SpiDeviceError::ChipSelect);
        self.delay.delay_us(CS_DELAY_US);

        // La primera falla conserva prioridad mientras se completa la deselección.
        operations_result.and(flush_result).and(deselect_result)
    }
}

impl<BUS: SpiBus<u16>, CS, DELAY: DelayNs> As5048aSpiDevice<BUS, CS, DELAY> {
    fn execute_operations(
        &mut self,
        operations: &mut [Operation<'_, u16>],
    ) -> Result<(), BUS::Error> {
        for operation in operations {
            match operation {
                Operation::Read(words) => self.bus.read(words)?,
                Operation::Write(words) => self.bus.write(words)?,
                Operation::Transfer(read, write) => self.bus.transfer(read, write)?,
                Operation::TransferInPlace(words) => self.bus.transfer_in_place(words)?,
                Operation::DelayNs(ns) => {
                    self.bus.flush()?;
                    self.delay.delay_ns(*ns);
                }
            }
        }
        Ok(())
    }
}
