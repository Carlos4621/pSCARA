use std::{cell::RefCell, collections::VecDeque, rc::Rc};

use as5048a::{As5048a, DriverError, ProtocolError};
use embedded_hal::{
    delay::DelayNs,
    spi::{Error, ErrorKind, ErrorType, Operation, SpiDevice},
};

#[derive(Debug, PartialEq, Eq)]
struct MockError(u8);

impl Error for MockError {
    fn kind(&self) -> ErrorKind {
        ErrorKind::Other
    }
}

#[derive(Debug)]
enum Event {
    Transfer {
        command: u16,
        result: Result<u16, MockError>,
    },
    Delay,
}

#[derive(Clone)]
struct Script(Rc<RefCell<VecDeque<Event>>>);

impl Script {
    fn new(transfers: impl IntoIterator<Item = (u16, Result<u16, MockError>)>) -> Self {
        let events = transfers
            .into_iter()
            .flat_map(|(command, result)| [Event::Transfer { command, result }, Event::Delay])
            .collect();
        Self(Rc::new(RefCell::new(events)))
    }

    fn next(&self) -> Event {
        self.0
            .borrow_mut()
            .pop_front()
            .expect("unexpected SPI transaction or delay")
    }

    fn assert_done(&self) {
        let remaining = self.0.borrow();
        assert!(remaining.is_empty(), "pending events: {remaining:?}");
    }

    fn encoder(&self) -> As5048a<MockSpi, MockDelay> {
        As5048a::new(MockSpi(self.clone()), MockDelay(self.clone()))
    }
}

struct MockSpi(Script);

impl ErrorType for MockSpi {
    type Error = MockError;
}

impl SpiDevice<u16> for MockSpi {
    fn transaction(&mut self, operations: &mut [Operation<'_, u16>]) -> Result<(), Self::Error> {
        let [Operation::TransferInPlace(frame)] = operations else {
            panic!("a transaction must contain exactly one in-place SPI operation");
        };
        let [word] = &mut **frame else {
            panic!("a transaction must transfer exactly one 16-bit word");
        };

        let Event::Transfer { command, result } = self.0.next() else {
            panic!("SPI transaction started before the delay");
        };
        assert_eq!(*word, command);
        *word = result?;
        Ok(())
    }
}

struct MockDelay(Script);

impl DelayNs for MockDelay {
    fn delay_ns(&mut self, ns: u32) {
        assert_eq!(ns, 1_000);
        assert!(matches!(self.0.next(), Event::Delay), "unexpected delay");
    }
}

#[test]
fn construction_and_release_preserve_the_resources_without_io() {
    const fn create(spi: MockSpi, delay: MockDelay) -> As5048a<MockSpi, MockDelay> {
        As5048a::new(spi, delay)
    }

    let spi = Script::new([]);
    let delay = Script::new([]);
    let encoder = create(MockSpi(spi.clone()), MockDelay(delay.clone()));
    let (MockSpi(released_spi), MockDelay(released_delay)) = encoder.release();

    assert!(Rc::ptr_eq(&spi.0, &released_spi.0));
    assert!(Rc::ptr_eq(&delay.0, &released_delay.0));
    spi.assert_done();
    delay.assert_done();
}

#[test]
fn read_angle_discards_the_previous_response_and_returns_8192_counts() {
    let script = Script::new([(0xFFFF, Ok(0x4000)), (0x0000, Ok(0xA000))]);
    let mut encoder = script.encoder();

    assert_eq!(encoder.read_angle(), Ok(8192));
    script.assert_done();
}

#[test]
fn read_magnitude_and_diagnostics_select_the_expected_registers() {
    let script = Script::new([
        (0x7FFE, Ok(0x0000)),
        (0x0000, Ok(0x8001)),
        (0x7FFD, Ok(0xFFFF)),
        (0x0000, Ok(0x3FFF)),
    ]);
    let mut encoder = script.encoder();

    assert_eq!(encoder.read_magnitude(), Ok(1));
    assert_eq!(encoder.read_diagnostics(), Ok(16_383));
    script.assert_done();
}

#[test]
fn read_register_supports_address_zero_and_other_valid_addresses() {
    let cases = [(0x0000, 0xC000, 0x0000), (0x1234, 0x5234, 0x3FFF)];

    for (address, command, data) in cases {
        let script = Script::new([(command, Ok(0x8001)), (0x0000, Ok(data))]);
        let mut encoder = script.encoder();

        assert_eq!(encoder.read_register(address), Ok(data));
        script.assert_done();
    }
}

#[test]
fn invalid_register_addresses_leave_spi_and_delay_idle() {
    let script = Script::new([]);
    let mut encoder = script.encoder();

    for address in 0x4000..=u16::MAX {
        assert_eq!(
            encoder.read_register(address),
            Err(DriverError::Protocol(ProtocolError::InvalidRegisterAddress)),
            "{address:#06X}"
        );
    }
    script.assert_done();
}

#[test]
fn normal_reads_propagate_protocol_errors_without_recovery() {
    let cases = [
        (0x0001, ProtocolError::InvalidParity),
        (0x4000, ProtocolError::InvalidParity),
        (0xC000, ProtocolError::SensorErrorFlag),
    ];

    for (response, error) in cases {
        let script = Script::new([(0xFFFF, Ok(0x0000)), (0x0000, Ok(response))]);
        let mut encoder = script.encoder();

        assert_eq!(encoder.read_angle(), Err(DriverError::Protocol(error)));
        script.assert_done();
    }
}

#[test]
fn read_failure_on_the_command_delays_and_skips_the_response_frame() {
    let script = Script::new([(0xFFFF, Err(MockError(1)))]);
    let mut encoder = script.encoder();

    assert_eq!(encoder.read_angle(), Err(DriverError::Spi(MockError(1))));
    script.assert_done();
}

#[test]
fn read_failure_on_the_response_delays_and_returns_the_spi_error() {
    let script = Script::new([(0xFFFF, Ok(0x0000)), (0x0000, Err(MockError(2)))]);
    let mut encoder = script.encoder();

    assert_eq!(encoder.read_angle(), Err(DriverError::Spi(MockError(2))));
    script.assert_done();
}

#[test]
fn clear_error_accepts_either_ef_state_in_the_error_register_response() {
    let cases = [(0x4007, 7), (0x8007, 7), (0xFFFF, 16_383), (0x0000, 0)];

    for (error_register, data) in cases {
        let script = Script::new([
            (0x4001, Ok(0x4000)),
            (0x0000, Ok(error_register)),
            (0x0000, Ok(0x8001)),
        ]);
        let mut encoder = script.encoder();

        assert_eq!(encoder.clear_error(), Ok(data));
        script.assert_done();
    }
}

#[test]
fn clear_error_rejects_odd_parity_in_the_error_register_response() {
    let script = Script::new([(0x4001, Ok(0x0000)), (0x0000, Ok(0x4003))]);
    let mut encoder = script.encoder();

    assert_eq!(
        encoder.clear_error(),
        Err(DriverError::Protocol(ProtocolError::InvalidParity))
    );
    script.assert_done();
}

#[test]
fn clear_error_validates_parity_then_ef_in_the_confirmation_frame() {
    let cases = [
        (0x4000, ProtocolError::InvalidParity),
        (0xC000, ProtocolError::SensorErrorFlag),
    ];

    for (confirmation, error) in cases {
        let script = Script::new([
            (0x4001, Ok(0x0000)),
            (0x0000, Ok(0x4007)),
            (0x0000, Ok(confirmation)),
        ]);
        let mut encoder = script.encoder();

        assert_eq!(encoder.clear_error(), Err(DriverError::Protocol(error)));
        script.assert_done();
    }
}

#[test]
fn clear_error_failure_on_the_command_delays_and_stops() {
    let script = Script::new([(0x4001, Err(MockError(1)))]);
    let mut encoder = script.encoder();

    assert_eq!(encoder.clear_error(), Err(DriverError::Spi(MockError(1))));
    script.assert_done();
}

#[test]
fn clear_error_failure_on_the_register_response_delays_and_stops() {
    let script = Script::new([(0x4001, Ok(0x0000)), (0x0000, Err(MockError(2)))]);
    let mut encoder = script.encoder();

    assert_eq!(encoder.clear_error(), Err(DriverError::Spi(MockError(2))));
    script.assert_done();
}

#[test]
fn clear_error_failure_on_confirmation_delays_and_returns_the_spi_error() {
    let script = Script::new([
        (0x4001, Ok(0x0000)),
        (0x0000, Ok(0x4007)),
        (0x0000, Err(MockError(3))),
    ]);
    let mut encoder = script.encoder();

    assert_eq!(encoder.clear_error(), Err(DriverError::Spi(MockError(3))));
    script.assert_done();
}
