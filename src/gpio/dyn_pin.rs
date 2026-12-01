//! `DynPin`: a pin whose function and pull are configured at runtime.

use super::*;

/// A pin configured at runtime.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DynPin {
    pub(super) id: u8,
}

impl DynPin {
    /// Creates a handle for GPIO `id`.
    ///
    /// # Safety
    /// The caller must not create aliasing handles for the same pin, or
    /// must accept that they interfere.
    pub const unsafe fn new_unchecked(id: u8) -> Self {
        Self { id }
    }

    /// GPIO number.
    pub const fn id(&self) -> u8 {
        self.id
    }

    /// Selects the function.
    pub fn set_function(&mut self, f: Function) {
        raw::set_function(self.id, f);
    }

    /// Current function.
    pub fn function(&self) -> Function {
        raw::function(self.id)
    }

    /// Selects the pull.
    pub fn set_pull(&mut self, p: Pull) {
        raw::set_pull(self.id, p);
    }

    /// Current pull.
    pub fn pull(&self) -> Pull {
        raw::pull(self.id)
    }

    /// Writes the output latch.
    pub fn write(&mut self, high: bool) {
        raw::write(self.id, high);
    }

    /// Reads the level.
    pub fn read(&self) -> bool {
        raw::read(self.id)
    }

    /// Enables or disables detection of `event`.
    pub fn set_event(&mut self, event: Event, enable: bool) {
        raw::set_event(self.id, event, enable);
    }

    /// Whether an event is latched.
    pub fn event_pending(&self) -> bool {
        raw::event_pending(self.id)
    }

    /// Waits for a latched event and clears it, see
    /// [`raw::wait_event`] (`async` feature).
    #[cfg(feature = "async")]
    pub async fn wait_event(&mut self) {
        raw::wait_event(self.id()).await
    }

    /// Clears the latched event.
    pub fn clear_event(&mut self) {
        raw::clear_event(self.id);
    }
}

/// Errors of [`DynPin`] as an `embedded-hal` pin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DynPinError {
    /// The pin is not configured for this operation.
    WrongFunction(Function),
}

impl embedded_hal::digital::Error for DynPinError {
    fn kind(&self) -> embedded_hal::digital::ErrorKind {
        embedded_hal::digital::ErrorKind::Other
    }
}

impl embedded_hal::digital::ErrorType for DynPin {
    type Error = DynPinError;
}

impl DynPin {
    fn expect(&self, f: Function) -> Result<(), DynPinError> {
        match self.function() {
            x if x == f => Ok(()),
            x => Err(DynPinError::WrongFunction(x)),
        }
    }
}

impl embedded_hal::digital::OutputPin for DynPin {
    fn set_high(&mut self) -> Result<(), DynPinError> {
        self.expect(Function::Output)?;
        self.write(true);
        Ok(())
    }

    fn set_low(&mut self) -> Result<(), DynPinError> {
        self.expect(Function::Output)?;
        self.write(false);
        Ok(())
    }
}

impl embedded_hal::digital::InputPin for DynPin {
    fn is_high(&mut self) -> Result<bool, DynPinError> {
        Ok(self.read())
    }

    fn is_low(&mut self) -> Result<bool, DynPinError> {
        Ok(!self.read())
    }
}
