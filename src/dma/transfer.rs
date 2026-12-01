//! Running transfers that own their channel and buffers.

#[cfg(feature = "async")]
use super::async_irq;
use super::{Channel, Dma4Channel, DmaChannel, Error};
use crate::cache;

/// What a transfer start returns: the running transfer, or the error with
/// the channel and both ends handed back.
pub type StartResult<CH, S, D> = Result<Transfer<CH, S, D>, (Error, (CH, S, D))>;

/// Polling of a channel that is running a [`Transfer`].
pub trait TransferChannel: DmaChannel {
    /// `Ok(true)` when done, `Ok(false)` while running, `Err` on a bus
    /// error (the channel is reset).
    fn poll_transfer(&mut self) -> Result<bool, Error>;
}

impl<const N: u8> TransferChannel for Channel<N> {
    fn poll_transfer(&mut self) -> Result<bool, Error> {
        self.poll()
    }
}

impl<const N: u8> TransferChannel for Dma4Channel<N> {
    fn poll_transfer(&mut self) -> Result<bool, Error> {
        self.poll()
    }
}

/// A running transfer. Owns the channel and both ends until it finishes.
///
/// Dropping it without [`Transfer::wait`] or [`Transfer::abort`] aborts
/// the transfer first, so the buffers are never written after they are
/// released.
#[derive(Debug)]
pub struct Transfer<CH: TransferChannel, S, D> {
    parts: Option<(CH, S, D)>,
    /// Destination memory to invalidate on completion.
    dst: Option<(*mut u8, usize)>,
    result: Option<Result<(), Error>>,
}

impl<CH: TransferChannel, S, D> Transfer<CH, S, D> {
    pub(super) fn new(ch: CH, src: S, dst: D, dst_mem: Option<(*mut u8, usize)>) -> Self {
        Self {
            parts: Some((ch, src, dst)),
            dst: dst_mem,
            result: None,
        }
    }

    fn channel(&mut self) -> &mut CH {
        &mut self.parts.as_mut().unwrap().0
    }

    /// Whether the transfer has finished (successfully or not).
    pub fn is_done(&mut self) -> bool {
        if self.result.is_some() {
            return true;
        }
        match self.channel().poll_transfer() {
            Ok(false) => false,
            Ok(true) => {
                self.finish(Ok(()));
                true
            }
            Err(e) => {
                self.finish(Err(e));
                true
            }
        }
    }

    fn finish(&mut self, r: Result<(), Error>) {
        if let Some((p, len)) = self.dst.take() {
            cache::invalidate(p, len);
        }
        self.result = Some(r);
    }

    /// Waits for the end and returns the result with the channel and both
    /// ends.
    pub fn wait(mut self) -> (Result<(), Error>, (CH, S, D)) {
        while !self.is_done() {
            core::hint::spin_loop();
        }
        let r = self.result.take().unwrap();
        (r, self.parts.take().unwrap())
    }

    /// Clears the channel's interrupt flag (from an interrupt handler).
    pub fn ack_interrupt(&mut self) {
        self.channel().ack_interrupt();
    }

    /// Waits for the end without blocking the executor and returns the
    /// result with the channel and both ends (`async` feature). Polled,
    /// or woken by the channel's interrupt once [`async_irq::enable`]
    /// covers the channel.
    ///
    /// A bus error that stalls the channel raises no interrupt; wrap the
    /// call in a timeout of your executor when that matters.
    #[cfg(feature = "async")]
    pub async fn wait_async(mut self) -> (Result<(), Error>, (CH, S, D)) {
        crate::asynch::wait_irq_or_poll(
            &async_irq::WAKERS[CH::ID as usize],
            || async_irq::owns(CH::ID),
            || {},
            || self.is_done().then_some(()),
        )
        .await;
        let r = self.result.take().unwrap();
        (r, self.parts.take().unwrap())
    }

    /// Stops the transfer and returns the channel and both ends.
    pub fn abort(mut self) -> (CH, S, D) {
        self.channel().abort();
        let _ = self.dst.take();
        self.parts.take().unwrap()
    }
}

impl<CH: TransferChannel, S, D> Drop for Transfer<CH, S, D> {
    fn drop(&mut self) {
        if let Some((ch, _, _)) = self.parts.as_mut()
            && self.result.is_none()
        {
            ch.abort();
        }
    }
}
