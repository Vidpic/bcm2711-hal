//! Mailbox registers, property message buffers and the single-tag call.

use super::Error;
use crate::arch_timer;
use crate::cache;
use crate::pac::{MBOX, Mmio, Peripheral, bus_address};

const READ: usize = 0x00;
const STATUS: usize = 0x18;
const WRITE: usize = 0x20;
const FULL: u32 = 1 << 31;
const EMPTY: u32 = 1 << 30;
const CHANNEL_PROPERTY: u32 = 8;

const REQUEST: u32 = 0;
const RESPONSE_OK: u32 = 0x8000_0000;
const RESPONSE_ERROR: u32 = 0x8000_0001;

/// Largest value buffer of a single-tag [`call`], in words.
pub const MAX_VALUE_WORDS: usize = 64;

/// Position of a tag inside a [`PropertyMessage`], for reading its
/// response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TagHandle {
    /// Word offset of the tag header.
    offset: usize,
    tag: u32,
}

/// A property message with several tags, processed by the firmware in
/// order within one mailbox call. `N` is the buffer size in words
/// (including the 2-word header and the end tag).
///
/// ```no_run
/// # use bcm2711_hal::mailbox::{PropertyMessage, tag};
/// let mut msg = PropertyMessage::<32>::new();
/// let rev = msg.add(tag::FIRMWARE_REVISION, &[], 1).unwrap();
/// let model = msg.add(tag::BOARD_MODEL, &[], 1).unwrap();
/// msg.send().unwrap();
/// let revision = msg.response(rev).unwrap()[0];
/// let model = msg.response(model).unwrap()[0];
/// ```
#[repr(C, align(64))]
#[derive(Debug)]
pub struct PropertyMessage<const N: usize> {
    buf: [u32; N],
    /// Words used, excluding the end tag.
    len: usize,
}

impl<const N: usize> Default for PropertyMessage<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> PropertyMessage<N> {
    /// An empty message.
    pub const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 2,
        }
    }

    /// Appends `tag` with the request values `request` and a value buffer
    /// of `value_words` words (at least `request.len()`; the firmware
    /// writes the response there).
    pub fn add(
        &mut self,
        tag: u32,
        request: &[u32],
        value_words: usize,
    ) -> Result<TagHandle, Error> {
        let value_words = value_words.max(request.len());
        let offset = self.len;
        // header (3) + values + end tag (1)
        if offset + 3 + value_words + 1 > N {
            return Err(Error::TooLong);
        }
        self.buf[offset] = tag;
        self.buf[offset + 1] = (value_words * 4) as u32;
        self.buf[offset + 2] = (request.len() * 4) as u32;
        let values = &mut self.buf[offset + 3..offset + 3 + value_words];
        values.fill(0);
        values[..request.len()].copy_from_slice(request);
        self.len = offset + 3 + value_words;
        Ok(TagHandle { offset, tag })
    }

    /// Words used so far (including the header, excluding the end tag).
    pub fn len(&self) -> usize {
        self.len
    }

    /// Whether no tag has been added.
    pub fn is_empty(&self) -> bool {
        self.len == 2
    }

    /// Sends the message and waits for the reply.
    pub fn send(&mut self) -> Result<(), Error> {
        self.send_with(|buf| critical_section::with(|_| exchange(buf)))
    }

    /// [`send`](Self::send) without a critical section, for the runtime
    /// before `main`: one core, IRQs masked, nothing else uses the mailbox.
    #[cfg(feature = "rt")]
    pub(crate) fn send_unlocked(&mut self) -> Result<(), Error> {
        self.send_with(exchange)
    }

    fn send_with(
        &mut self,
        xfer: impl FnOnce(&mut [u32]) -> Result<(), Error>,
    ) -> Result<(), Error> {
        let total = self.len + 1;
        self.buf[0] = (total * 4) as u32;
        self.buf[1] = REQUEST;
        self.buf[self.len] = 0;
        xfer(&mut self.buf[..])?;
        match self.buf[1] {
            RESPONSE_OK => Ok(()),
            RESPONSE_ERROR => Err(Error::ParseError),
            other => Err(Error::TagNotHandled(other)),
        }
    }

    /// Response values of `handle` (the part the firmware filled in), after
    /// [`send`](Self::send).
    pub fn response(&self, handle: TagHandle) -> Result<&[u32], Error> {
        let o = handle.offset;
        if self.buf[o] != handle.tag {
            return Err(Error::TagNotHandled(handle.tag));
        }
        let code = self.buf[o + 2];
        if code & 0x8000_0000 == 0 {
            return Err(Error::TagNotHandled(handle.tag));
        }
        let capacity = (self.buf[o + 1] / 4) as usize;
        let words = ((code & 0x7FFF_FFFF) as usize).div_ceil(4).min(capacity);
        Ok(&self.buf[o + 3..o + 3 + words])
    }

    /// Response length in bytes as reported by the firmware for `handle`
    /// (may exceed the value buffer, e.g. for the command line).
    pub fn response_len(&self, handle: TagHandle) -> Result<usize, Error> {
        let code = self.buf[handle.offset + 2];
        if code & 0x8000_0000 == 0 {
            return Err(Error::TagNotHandled(handle.tag));
        }
        Ok((code & 0x7FFF_FFFF) as usize)
    }

    /// The value buffer of `handle` as bytes (for string and byte-array
    /// responses).
    pub fn response_bytes(&self, handle: TagHandle) -> Result<&[u8], Error> {
        let len = self.response_len(handle)?;
        let capacity = self.buf[handle.offset + 1] as usize;
        let values = &self.buf[handle.offset + 3..handle.offset + 3 + capacity / 4];
        // SAFETY: u32 -> u8 view of initialised memory.
        let bytes =
            unsafe { core::slice::from_raw_parts(values.as_ptr() as *const u8, values.len() * 4) };
        Ok(&bytes[..len.min(capacity)])
    }
}

/// Words of a single-tag message with [`MAX_VALUE_WORDS`] of values.
const SINGLE: usize = MAX_VALUE_WORDS + 6;

/// Sends a single-tag property request and copies the response values into
/// `response`. Returns the response length in bytes as reported by the
/// firmware.
pub fn call(tag: u32, request: &[u32], response: &mut [u32]) -> Result<usize, Error> {
    let value_words = request.len().max(response.len());
    if value_words > MAX_VALUE_WORDS {
        return Err(Error::TooLong);
    }
    let mut msg = PropertyMessage::<SINGLE>::new();
    let h = msg.add(tag, request, value_words)?;
    msg.send()?;
    let len = msg.response_len(h)?;
    let values = msg.response(h)?;
    let words = values.len().min(response.len());
    response[..words].copy_from_slice(&values[..words]);
    Ok(len)
}

fn regs() -> Mmio {
    MBOX::regs()
}

fn exchange(buf: &mut [u32]) -> Result<(), Error> {
    let timeout = arch_timer::Duration::millis(100);
    let ptr = buf.as_mut_ptr() as *mut u8;
    let len = core::mem::size_of_val(buf);
    cache::clean_invalidate(ptr, len);
    let addr = bus_address(ptr as usize).ok_or(Error::TooLong)?;
    let message = (addr & !0xF) | CHANNEL_PROPERTY;

    let start = arch_timer::now();
    while regs().read(STATUS) & FULL != 0 {
        if arch_timer::now() - start > timeout {
            return Err(Error::Timeout);
        }
    }
    regs().write(WRITE, message);
    loop {
        while regs().read(STATUS) & EMPTY != 0 {
            if arch_timer::now() - start > timeout {
                return Err(Error::Timeout);
            }
        }
        if regs().read(READ) == message {
            cache::invalidate(ptr, len);
            return Ok(());
        }
    }
}

pub(super) fn get1(tag: u32, request: &[u32]) -> Result<u32, Error> {
    let mut r = [0u32; 2];
    call(tag, request, &mut r)?;
    Ok(r[0])
}

pub(super) fn get_second(tag: u32, arg: u32) -> Result<u32, Error> {
    let mut r = [0u32; 2];
    call(tag, &[arg], &mut r)?;
    Ok(r[1])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mailbox::tag;

    #[test]
    fn single_tag_message() {
        let mut m = PropertyMessage::<16>::new();
        let h = m.add(tag::GET_CLOCK_RATE, &[4], 2).unwrap();
        assert_eq!(h.offset, 2);
        assert_eq!(m.len(), 7);
        assert_eq!(&m.buf[2..7], &[tag::GET_CLOCK_RATE, 8, 4, 4, 0]);
    }

    #[test]
    fn multi_tag_message_and_response() {
        let mut m = PropertyMessage::<32>::new();
        let a = m.add(tag::FIRMWARE_REVISION, &[], 1).unwrap();
        let b = m
            .add(tag::FRAMEBUFFER_SET_PHYSICAL_WIDTH_HEIGHT, &[640, 480], 2)
            .unwrap();
        assert_eq!(b.offset, 6);
        // Simulate the firmware's answer.
        m.buf[a.offset + 2] = 0x8000_0004;
        m.buf[a.offset + 3] = 1234;
        m.buf[b.offset + 2] = 0x8000_0008;
        assert_eq!(m.response(a).unwrap(), &[1234]);
        assert_eq!(m.response(b).unwrap(), &[640, 480]);
        // Unanswered tag.
        let c = m.add(tag::BOARD_MODEL, &[], 1).unwrap();
        assert_eq!(m.response(c), Err(Error::TagNotHandled(tag::BOARD_MODEL)));
    }

    #[test]
    fn message_too_long() {
        let mut m = PropertyMessage::<8>::new();
        assert_eq!(m.add(tag::BOARD_MODEL, &[], 4), Err(Error::TooLong));
        assert!(m.add(tag::BOARD_MODEL, &[], 2).is_ok());
    }

    #[test]
    fn response_bytes() {
        let mut m = PropertyMessage::<16>::new();
        let h = m.add(tag::GET_COMMAND_LINE, &[], 4).unwrap();
        m.buf[h.offset + 2] = 0x8000_0005;
        m.buf[h.offset + 3] = u32::from_le_bytes(*b"abcd");
        m.buf[h.offset + 4] = u32::from_le_bytes(*b"e\0\0\0");
        assert_eq!(m.response_bytes(h).unwrap(), b"abcde");
    }
}
