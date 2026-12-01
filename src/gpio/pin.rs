//! Typestate pins: `Pin`, its function and pull states, the `Gpio*` ids and `Pins`.

use super::*;
use crate::typelevel::Sealed;
use core::convert::Infallible;
use core::marker::PhantomData;

/// Pin identity.
pub trait PinId: Sealed {
    /// GPIO number.
    const ID: u8;
}

/// Pin function typestate.
pub trait FunctionType: Sealed {
    /// The function, or `None` for [`FunctionUnknown`].
    const FUNCTION: Option<Function>;
}

/// Pull typestate.
pub trait PullType: Sealed {
    /// The pull, or `None` for [`PullUnknown`].
    const PULL: Option<Pull>;
}

macro_rules! function_types {
    ($($(#[$m:meta])* $name:ident => $f:expr,)*) => {$(
        $(#[$m])*
        #[derive(Debug)]
        pub struct $name;
        impl Sealed for $name {}
        impl FunctionType for $name {
            const FUNCTION: Option<Function> = $f;
        }
    )*};
}

function_types! {
    /// Function as left by the boot firmware, not yet configured.
    FunctionUnknown => None,
    /// Input.
    FunctionInput => Some(Function::Input),
    /// Push-pull output.
    FunctionOutput => Some(Function::Output),
    /// ALT0.
    FunctionAlt0 => Some(Function::Alt0),
    /// ALT1.
    FunctionAlt1 => Some(Function::Alt1),
    /// ALT2.
    FunctionAlt2 => Some(Function::Alt2),
    /// ALT3.
    FunctionAlt3 => Some(Function::Alt3),
    /// ALT4.
    FunctionAlt4 => Some(Function::Alt4),
    /// ALT5.
    FunctionAlt5 => Some(Function::Alt5),
}

macro_rules! pull_types {
    ($($(#[$m:meta])* $name:ident => $p:expr,)*) => {$(
        $(#[$m])*
        #[derive(Debug)]
        pub struct $name;
        impl Sealed for $name {}
        impl PullType for $name {
            const PULL: Option<Pull> = $p;
        }
    )*};
}

pull_types! {
    /// Pull as left by the boot firmware.
    PullUnknown => None,
    /// No pull resistor.
    PullNone => Some(Pull::None),
    /// Pull-up.
    PullUp => Some(Pull::Up),
    /// Pull-down.
    PullDown => Some(Pull::Down),
}

/// A GPIO pin with its function `F` and pull `P` in the type.
#[derive(Debug)]
pub struct Pin<I: PinId, F: FunctionType, P: PullType> {
    _marker: PhantomData<(I, F, P)>,
}

impl<I: PinId, F: FunctionType, P: PullType> Sealed for Pin<I, F, P> {}

impl<I: PinId, F: FunctionType, P: PullType> Pin<I, F, P> {
    const fn new() -> Self {
        Self {
            _marker: PhantomData,
        }
    }

    /// GPIO number.
    pub const fn id(&self) -> u8 {
        I::ID
    }

    /// Switches the function.
    pub fn into_function<F2: FunctionType>(self) -> Pin<I, F2, P> {
        if let Some(f) = F2::FUNCTION {
            raw::set_function(I::ID, f);
        }
        Pin::new()
    }

    /// Switches the pull resistor.
    pub fn into_pull_type<P2: PullType>(self) -> Pin<I, F, P2> {
        if let Some(p) = P2::PULL {
            raw::set_pull(I::ID, p);
        }
        Pin::new()
    }

    /// Input without pull resistor.
    pub fn into_floating_input(self) -> Pin<I, FunctionInput, PullNone> {
        self.into_pull_type().into_function()
    }

    /// Input with pull-up.
    pub fn into_pull_up_input(self) -> Pin<I, FunctionInput, PullUp> {
        self.into_pull_type().into_function()
    }

    /// Input with pull-down.
    pub fn into_pull_down_input(self) -> Pin<I, FunctionInput, PullDown> {
        self.into_pull_type().into_function()
    }

    /// Push-pull output, starting low.
    pub fn into_push_pull_output(self) -> Pin<I, FunctionOutput, PullNone> {
        self.into_push_pull_output_in_state(false)
    }

    /// Push-pull output, starting at `high` without a glitch: the latch is
    /// written before the pin becomes an output.
    pub fn into_push_pull_output_in_state(self, high: bool) -> Pin<I, FunctionOutput, PullNone> {
        raw::write(I::ID, high);
        self.into_pull_type().into_function()
    }

    /// Switches to ALT0, keeping the pull.
    pub fn into_alt0(self) -> Pin<I, FunctionAlt0, P> {
        self.into_function()
    }

    /// Switches to ALT1, keeping the pull.
    pub fn into_alt1(self) -> Pin<I, FunctionAlt1, P> {
        self.into_function()
    }

    /// Switches to ALT2, keeping the pull.
    pub fn into_alt2(self) -> Pin<I, FunctionAlt2, P> {
        self.into_function()
    }

    /// Switches to ALT3, keeping the pull.
    pub fn into_alt3(self) -> Pin<I, FunctionAlt3, P> {
        self.into_function()
    }

    /// Switches to ALT4, keeping the pull.
    pub fn into_alt4(self) -> Pin<I, FunctionAlt4, P> {
        self.into_function()
    }

    /// Switches to ALT5, keeping the pull.
    pub fn into_alt5(self) -> Pin<I, FunctionAlt5, P> {
        self.into_function()
    }

    /// Converts to a runtime-configured pin.
    pub fn into_dyn(self) -> DynPin {
        DynPin { id: I::ID }
    }

    /// Enables or disables detection of `event`.
    pub fn set_event(&mut self, event: Event, enable: bool) {
        raw::set_event(I::ID, event, enable);
    }

    /// Disables all event detection and clears the latched event.
    pub fn clear_all_events(&mut self) {
        for e in Event::ALL {
            raw::set_event(I::ID, e, false);
        }
        raw::clear_event(I::ID);
    }

    /// Whether an event is latched.
    pub fn event_pending(&self) -> bool {
        raw::event_pending(I::ID)
    }

    /// Waits for a latched event and clears it, see
    /// [`raw::wait_event`] (`async` feature).
    #[cfg(feature = "async")]
    pub async fn wait_event(&mut self) {
        raw::wait_event(self.id()).await
    }

    /// Clears the latched event.
    pub fn clear_event(&mut self) {
        raw::clear_event(I::ID);
    }

    /// Reads the pin level, whatever the function.
    pub fn is_high_raw(&self) -> bool {
        raw::read(I::ID)
    }
}

impl<I: PinId, P: PullType> Pin<I, FunctionOutput, P> {
    /// Drives the pin high.
    pub fn set_high(&mut self) {
        raw::write(I::ID, true);
    }

    /// Drives the pin low.
    pub fn set_low(&mut self) {
        raw::write(I::ID, false);
    }

    /// Inverts the output.
    pub fn toggle(&mut self) {
        raw::write(I::ID, !raw::read(I::ID));
    }
}

impl<I: PinId, F: FunctionType, P: PullType> embedded_hal::digital::ErrorType for Pin<I, F, P> {
    type Error = Infallible;
}

impl<I: PinId, P: PullType> embedded_hal::digital::OutputPin for Pin<I, FunctionOutput, P> {
    fn set_high(&mut self) -> Result<(), Infallible> {
        raw::write(I::ID, true);
        Ok(())
    }

    fn set_low(&mut self) -> Result<(), Infallible> {
        raw::write(I::ID, false);
        Ok(())
    }
}

/// The state is read back from the pin level (GPLEV): the BCM2711 has no
/// readable output latch. On a shorted or heavily loaded pin the two differ.
impl<I: PinId, P: PullType> embedded_hal::digital::StatefulOutputPin for Pin<I, FunctionOutput, P> {
    fn is_set_high(&mut self) -> Result<bool, Infallible> {
        Ok(raw::read(I::ID))
    }

    fn is_set_low(&mut self) -> Result<bool, Infallible> {
        Ok(!raw::read(I::ID))
    }
}

impl<I: PinId, P: PullType> embedded_hal::digital::InputPin for Pin<I, FunctionInput, P> {
    fn is_high(&mut self) -> Result<bool, Infallible> {
        Ok(raw::read(I::ID))
    }

    fn is_low(&mut self) -> Result<bool, Infallible> {
        Ok(!raw::read(I::ID))
    }
}

macro_rules! pins {
    ($($Id:ident $field:ident $n:literal,)*) => {
        $(
            #[doc = concat!("GPIO", stringify!($n), ".")]
            #[derive(Debug)]
            pub struct $Id;
            impl Sealed for $Id {}
            impl PinId for $Id {
                const ID: u8 = $n;
            }
        )*

        /// All GPIOs, in the state the boot firmware left them.
        #[derive(Debug)]
        pub struct Pins {
            $(
                #[doc = concat!("GPIO", stringify!($n), ".")]
                pub $field: Pin<$Id, FunctionUnknown, PullUnknown>,
            )*
        }

        impl Pins {
            /// Splits the GPIO block into pins. Does not touch the hardware.
            pub fn new(_gpio: GPIO) -> Self {
                Self {
                    $($field: Pin::new(),)*
                }
            }
        }
    };
}

pins! {
    Gpio0 gpio0 0, Gpio1 gpio1 1, Gpio2 gpio2 2, Gpio3 gpio3 3,
    Gpio4 gpio4 4, Gpio5 gpio5 5, Gpio6 gpio6 6, Gpio7 gpio7 7,
    Gpio8 gpio8 8, Gpio9 gpio9 9, Gpio10 gpio10 10, Gpio11 gpio11 11,
    Gpio12 gpio12 12, Gpio13 gpio13 13, Gpio14 gpio14 14, Gpio15 gpio15 15,
    Gpio16 gpio16 16, Gpio17 gpio17 17, Gpio18 gpio18 18, Gpio19 gpio19 19,
    Gpio20 gpio20 20, Gpio21 gpio21 21, Gpio22 gpio22 22, Gpio23 gpio23 23,
    Gpio24 gpio24 24, Gpio25 gpio25 25, Gpio26 gpio26 26, Gpio27 gpio27 27,
    Gpio28 gpio28 28, Gpio29 gpio29 29, Gpio30 gpio30 30, Gpio31 gpio31 31,
    Gpio32 gpio32 32, Gpio33 gpio33 33, Gpio34 gpio34 34, Gpio35 gpio35 35,
    Gpio36 gpio36 36, Gpio37 gpio37 37, Gpio38 gpio38 38, Gpio39 gpio39 39,
    Gpio40 gpio40 40, Gpio41 gpio41 41, Gpio42 gpio42 42, Gpio43 gpio43 43,
    Gpio44 gpio44 44, Gpio45 gpio45 45, Gpio46 gpio46 46, Gpio47 gpio47 47,
    Gpio48 gpio48 48, Gpio49 gpio49 49, Gpio50 gpio50 50, Gpio51 gpio51 51,
    Gpio52 gpio52 52, Gpio53 gpio53 53, Gpio54 gpio54 54, Gpio55 gpio55 55,
    Gpio56 gpio56 56, Gpio57 gpio57 57,
}

/// Declares which pin/function pairs can carry a peripheral signal:
/// `valid_pins!(TxPin<UART0>: Gpio14 => FunctionAlt0, Gpio32 => FunctionAlt3);`
/// implements `TxPin<UART0>` for `Pin<Gpio14, FunctionAlt0, P>` (any pull)
/// and so on.
#[macro_export]
#[doc(hidden)]
macro_rules! valid_pins {
    ($Trait:ident<$Periph:ty>: $($Id:ident => $F:ident),+ $(,)?) => {$(
        impl<P: $crate::gpio::PullType> $Trait<$Periph>
            for $crate::gpio::Pin<$crate::gpio::$Id, $crate::gpio::$F, P> {}
    )+};
}
