use std::cell::{Cell, RefCell};

use as5048a::As5048a;
use embedded_hal::{digital, spi};

use super::{As5048aSpiDevice, ChipSelectPin, SharedSpiBus, SpiDeviceError};
use embedded_hal::{delay::DelayNs, digital::OutputPin, spi::SpiDevice};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Fault {
    Transfer,
    Flush,
    SetHigh,
    ReadPin,
}

impl spi::Error for Fault {
    fn kind(&self) -> spi::ErrorKind {
        spi::ErrorKind::Other
    }
}

impl digital::Error for Fault {
    fn kind(&self) -> digital::ErrorKind {
        digital::ErrorKind::Other
    }
}

#[derive(Debug, PartialEq, Eq)]
enum Event {
    Low(usize),
    High(usize),
    ReadPin(usize),
    DelayNs(u32),
    Transfer(usize, u16),
    Flush,
}

use Event::*;

struct Fixture {
    levels: Cell<[bool; 2]>,
    events: RefCell<Vec<Event>>,
}

impl Fixture {
    fn new() -> Self {
        Self {
            levels: Cell::new([true, true]),
            events: RefCell::new(Vec::new()),
        }
    }

    fn record(&self, event: Event) {
        assert_ne!(self.levels.get(), [false, false], "both devices selected");
        self.events.borrow_mut().push(event);
    }

    fn cs(&self, id: usize) -> MockCs<'_> {
        MockCs {
            fixture: self,
            id,
            fault: None,
            stuck_low: false,
            on_confirm: None,
        }
    }

    fn bus(&self) -> SharedSpiBus<MockBus<'_>> {
        SharedSpiBus::new(MockBus {
            fixture: self,
            pending: [0; 2],
            fault: None,
        })
    }
}

struct MockCs<'a> {
    fixture: &'a Fixture,
    id: usize,
    fault: Option<Fault>,
    stuck_low: bool,
    on_confirm: Option<&'a dyn Fn()>,
}

impl MockCs<'_> {
    fn set_level(&mut self, high: bool) {
        let mut levels = self.fixture.levels.get();
        levels[self.id] = high;
        self.fixture.levels.set(levels);
    }
}

impl digital::ErrorType for MockCs<'_> {
    type Error = Fault;
}

impl OutputPin for MockCs<'_> {
    fn set_low(&mut self) -> Result<(), Fault> {
        self.set_level(false);
        self.fixture.record(Low(self.id));
        Ok(())
    }

    fn set_high(&mut self) -> Result<(), Fault> {
        self.fixture.record(High(self.id));
        if self.fault == Some(Fault::SetHigh) {
            return Err(Fault::SetHigh);
        }
        self.set_level(!self.stuck_low);
        Ok(())
    }
}

impl ChipSelectPin for MockCs<'_> {
    fn is_high(&mut self) -> Result<bool, Fault> {
        self.fixture.record(ReadPin(self.id));
        if let Some(confirm) = self.on_confirm {
            confirm();
        }
        if self.fault == Some(Fault::ReadPin) {
            return Err(Fault::ReadPin);
        }
        Ok(self.fixture.levels.get()[self.id])
    }
}

struct MockBus<'a> {
    fixture: &'a Fixture,
    pending: [u16; 2],
    fault: Option<Fault>,
}

impl spi::ErrorType for MockBus<'_> {
    type Error = Fault;
}

impl spi::SpiBus<u16> for MockBus<'_> {
    fn read(&mut self, _: &mut [u16]) -> Result<(), Fault> {
        panic!("unexpected read")
    }

    fn write(&mut self, _: &[u16]) -> Result<(), Fault> {
        panic!("unexpected write")
    }

    fn transfer(&mut self, _: &mut [u16], _: &[u16]) -> Result<(), Fault> {
        panic!("unexpected transfer")
    }

    fn transfer_in_place(&mut self, words: &mut [u16]) -> Result<(), Fault> {
        let [word] = words else {
            panic!("expected one word")
        };
        let id = match self.fixture.levels.get() {
            [false, true] => 0,
            [true, false] => 1,
            other => panic!("expected exactly one device selected: {other:?}"),
        };
        self.fixture.record(Transfer(id, *word));
        if self.fault == Some(Fault::Transfer) {
            return Err(Fault::Transfer);
        }
        let response = match *word {
            0xFFFF => [0xA000, 0x9000][id],
            0x0000 => 0,
            unexpected => panic!("unexpected command {unexpected:#06x}"),
        };
        *word = core::mem::replace(&mut self.pending[id], response);
        Ok(())
    }

    fn flush(&mut self) -> Result<(), Fault> {
        self.fixture.record(Flush);
        if self.fault == Some(Fault::Flush) {
            return Err(Fault::Flush);
        }
        Ok(())
    }
}

#[derive(Clone, Copy)]
struct MockDelay<'a>(&'a Fixture);

impl DelayNs for MockDelay<'_> {
    fn delay_ns(&mut self, ns: u32) {
        self.0.record(DelayNs(ns));
    }
}

#[test]
fn each_transaction_selects_only_its_device_and_preserves_the_guard_times() {
    let f = Fixture::new();
    let shared = f.bus();
    for id in 0..2 {
        let mut device = As5048aSpiDevice::new(&shared, f.cs(id), MockDelay(&f));
        device.transfer_in_place(&mut [0xFFFF]).unwrap();
        assert_eq!(f.levels.get(), [true, true]);
        assert_eq!(
            f.events.take(),
            [
                Low(id),
                DelayNs(1_000),
                Transfer(id, 0xFFFF),
                Flush,
                DelayNs(1_000),
                High(id),
                DelayNs(1_000),
                ReadPin(id),
            ]
        );
    }
}

#[test]
fn alternating_reads_preserve_each_sensor_response() {
    let f = Fixture::new();
    let shared = f.bus();
    let delay = MockDelay(&f);
    let mut first = As5048a::new(As5048aSpiDevice::new(&shared, f.cs(0), delay), delay);
    let mut second = As5048a::new(As5048aSpiDevice::new(&shared, f.cs(1), delay), delay);
    for _ in 0..3 {
        assert_eq!(first.read_angle().unwrap(), 8192);
        assert_eq!(second.read_angle().unwrap(), 4096);
    }
    assert_eq!(f.levels.get(), [true, true]);
}

#[test]
fn occupied_bus_returns_busy_without_toggling_either_cs() {
    let f = Fixture::new();
    let shared = f.bus();
    let mut device = As5048aSpiDevice::new(&shared, f.cs(0), MockDelay(&f));
    let held = shared.bus.borrow_mut();
    assert!(matches!(
        device.transfer_in_place(&mut [0xFFFF]),
        Err(SpiDeviceError::BusBusy)
    ));
    assert_eq!(f.levels.get(), [true, true]);
    assert!(f.events.borrow().is_empty());
    drop(held);
    device.transfer_in_place(&mut [0xFFFF]).unwrap();
}

#[test]
fn the_other_device_cannot_borrow_until_deselection_is_confirmed() {
    let f = Fixture::new();
    let shared = f.bus();
    let delay = MockDelay(&f);
    let second = RefCell::new(As5048aSpiDevice::new(&shared, f.cs(1), delay));
    let confirm = || {
        assert!(matches!(
            second.borrow_mut().transfer_in_place(&mut [0x0000]),
            Err(SpiDeviceError::BusBusy)
        ));
    };
    let mut cs = f.cs(0);
    cs.on_confirm = Some(&confirm);
    As5048aSpiDevice::new(&shared, cs, delay)
        .transfer_in_place(&mut [0xFFFF])
        .unwrap();
    assert!(!f.events.borrow().contains(&Low(1)));
    second
        .borrow_mut()
        .transfer_in_place(&mut [0x0000])
        .unwrap();
}

#[test]
fn a_spi_failure_still_deselects_and_allows_the_other_device() {
    for fault in [Fault::Transfer, Fault::Flush] {
        let f = Fixture::new();
        let shared = f.bus();
        shared.bus.borrow_mut().fault = Some(fault);
        let delay = MockDelay(&f);
        let mut first = As5048aSpiDevice::new(&shared, f.cs(0), delay);
        let mut second = As5048aSpiDevice::new(&shared, f.cs(1), delay);
        assert!(
            matches!(first.transfer_in_place(&mut [0xFFFF]), Err(SpiDeviceError::Bus(error)) if error == fault)
        );
        assert_eq!(
            f.events.take(),
            [
                Low(0),
                DelayNs(1_000),
                Transfer(0, 0xFFFF),
                Flush,
                DelayNs(1_000),
                High(0),
                DelayNs(1_000),
                ReadPin(0)
            ]
        );
        assert_eq!(f.levels.get(), [true, true]);
        shared.bus.borrow_mut().fault = None;
        second.transfer_in_place(&mut [0xFFFF]).unwrap();
    }
}

#[test]
fn unconfirmed_deselection_blocks_both_devices_without_touching_either_cs() {
    for (fault, stuck_low) in [
        (Some(Fault::SetHigh), false),
        (Some(Fault::ReadPin), false),
        (None, true),
    ] {
        let f = Fixture::new();
        let shared = f.bus();
        let mut failed_cs = f.cs(0);
        failed_cs.fault = fault;
        failed_cs.stuck_low = stuck_low;
        let delay = MockDelay(&f);
        let mut first = As5048aSpiDevice::new(&shared, failed_cs, delay);
        let mut second = As5048aSpiDevice::new(&shared, f.cs(1), delay);

        match (first.transfer_in_place(&mut [0xFFFF]).unwrap_err(), fault) {
            (SpiDeviceError::ChipSelect(actual), Some(expected)) => assert_eq!(actual, expected),
            (SpiDeviceError::ChipSelectStillLow, None) => {}
            (actual, expected) => {
                panic!("unexpected result: {actual:?}, injected GPIO error {expected:?}")
            }
        }
        assert!(shared.is_faulted());
        let levels = f.levels.get();
        f.events.take();
        assert!(matches!(
            second.transfer_in_place(&mut [0xFFFF]),
            Err(SpiDeviceError::BusFaulted)
        ));
        assert!(matches!(
            first.transfer_in_place(&mut [0xFFFF]),
            Err(SpiDeviceError::BusFaulted)
        ));
        assert_eq!(f.levels.get(), levels);
        assert!(f.events.borrow().is_empty());
    }
}

#[test]
fn a_simultaneous_bus_and_gpio_error_still_blocks_the_bus() {
    let f = Fixture::new();
    let shared = f.bus();
    shared.bus.borrow_mut().fault = Some(Fault::Transfer);
    let mut cs = f.cs(0);
    cs.fault = Some(Fault::SetHigh);
    let mut device = As5048aSpiDevice::new(&shared, cs, MockDelay(&f));
    assert!(matches!(
        device.transfer_in_place(&mut [0xFFFF]),
        Err(SpiDeviceError::Bus(Fault::Transfer))
    ));
    assert!(shared.is_faulted());
}
