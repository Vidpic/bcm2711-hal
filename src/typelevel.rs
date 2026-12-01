//! Type-level helpers.

/// Seals traits so they can only be implemented inside this crate.
pub trait Sealed {}

impl<A> Sealed for (A,) {}
impl<A, B> Sealed for (A, B) {}
impl<A, B, C> Sealed for (A, B, C) {}
impl<A, B, C, D> Sealed for (A, B, C, D) {}

/// Stands in for a signal that is not wired (e.g. the RX line of a
/// transmit-only UART, or MISO of a write-only SPI bus).
#[derive(Debug, Default, Clone, Copy)]
pub struct NoPin;
impl Sealed for NoPin {}
