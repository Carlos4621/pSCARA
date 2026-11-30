use embedded_hal::digital::OutputPin;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnablePolarity {
    ActiveLow,
    #[cfg_attr(
        not(feature = "driver-enable-bench"),
        allow(dead_code, reason = "configurable en el banco con GPIO")
    )]
    ActiveHigh,
}

pub struct DriverEnable<P: OutputPin> {
    pin: P,
    polarity: EnablePolarity,
    enabled: bool,
}

impl<P: OutputPin> DriverEnable<P> {
    pub fn new(pin: P, polarity: EnablePolarity) -> Result<Self, P::Error> {
        let mut driver = Self {
            pin,
            polarity,
            enabled: false,
        };
        driver.disable()?;
        Ok(driver)
    }

    pub fn enable(&mut self) -> Result<(), P::Error> {
        match self.polarity {
            EnablePolarity::ActiveLow => self.pin.set_low()?,
            EnablePolarity::ActiveHigh => self.pin.set_high()?,
        }
        self.enabled = true;
        Ok(())
    }

    pub fn disable(&mut self) -> Result<(), P::Error> {
        match self.polarity {
            EnablePolarity::ActiveLow => self.pin.set_high()?,
            EnablePolarity::ActiveHigh => self.pin.set_low()?,
        }
        self.enabled = false;
        Ok(())
    }

    /// Último estado solicitado con éxito al GPIO.
    pub fn is_enabled(&self) -> bool {
        self.enabled
    }
}

impl<P: OutputPin> Drop for DriverEnable<P> {
    fn drop(&mut self) {
        let _ = self.disable();
    }
}
