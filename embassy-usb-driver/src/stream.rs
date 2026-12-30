//! Readers and writers of device endpoints, see [`EndpointOut::into_reader`] and
//! [`EndpointIn::into_writer`].

use crate::{Endpoint, EndpointError, EndpointIn, EndpointInfo, EndpointOut, HeldRing};

/// Transfers received on an OUT endpoint into a ring, see [`EndpointOut::into_reader`].
///
/// It's still the endpoint: the [`Endpoint`] methods work as on the endpoint itself.
pub trait EndpointReader: Endpoint {
    /// Wait for the next transfer and return it, as [`EndpointOut::read_transfer`] would read
    /// it into a buffer of `max_len` bytes (see [`EndpointOut::into_reader`]).
    ///
    /// The reader holds the transfers it returns: each stays valid, and its room in the ring
    /// reserved, until [`clear`](Self::clear). `Err(EndpointError::BufferOverflow)` means that
    /// the held transfers leave no room for another one: nothing more comes in until some are
    /// cleared. `Err(EndpointError::Disabled)` means the endpoint is disabled: the transfers
    /// held stay, and once it's enabled again, the reader goes on.
    async fn next(&mut self) -> Result<&[u8], EndpointError>;

    /// Free the transfers [`next`](Self::next) returned, except the one it returned last if
    /// `keep_last`. A caller that takes one transfer at a time clears each once done with it.
    ///
    /// The transfers freed must no longer be used: the reader receives into their room again.
    fn clear(&mut self, keep_last: bool);

    /// The transfer [`next`](Self::next) returned last, while it's held: so a caller can work
    /// through a transfer over several calls of its own.
    fn last(&self) -> Option<&[u8]>;
}

/// Transfers sent on an IN endpoint, from a ring, see [`EndpointIn::into_writer`].
///
/// It's still the endpoint: the [`Endpoint`] methods work as on the endpoint itself.
pub trait EndpointWriter: Endpoint {
    /// Send `buf` as one transfer, as [`EndpointIn::write_transfer`] does.
    async fn write(&mut self, buf: &[u8], needs_zlp: bool) -> Result<(), EndpointError>;

    /// Send a transfer that `fill` writes in place, as [`write`](Self::write) does with a
    /// transfer it copies: once there is room, `fill` gets a buffer of `max_len` bytes, whose
    /// contents are unspecified, and returns the length of the transfer it wrote there, at
    /// most `max_len`.
    ///
    /// `Err(EndpointError::BufferOverflow)` without calling `fill` if `max_len` doesn't fit in
    /// the ring, or for an isochronous endpoint, in a service interval. Dropping the future
    /// before it's done drops `fill` uncalled, or the transfer it wrote.
    async fn write_with(
        &mut self,
        max_len: usize,
        needs_zlp: bool,
        fill: impl FnOnce(&mut [u8]) -> usize,
    ) -> Result<(), EndpointError>;
}

/// [`EndpointReader`] for drivers that receive only while the caller waits: each
/// [`next`](EndpointReader::next) call is one [`EndpointOut::read_transfer`].
///
/// It holds the transfers until [`EndpointReader::clear`] one after the other in the ring,
/// wrapping around to its start, each at a multiple of 4 bytes.
pub struct EndpointRequestReader<'r, E: EndpointOut> {
    ep: E,
    ring: &'r mut [u8],
    max_len: usize,
    held: HeldRing,
}

impl<'r, E: EndpointOut> EndpointRequestReader<'r, E> {
    /// Receive on `ep` into `ring`, transfers of up to `max_len` bytes each: `ring` must hold
    /// as many as the caller holds, one at least.
    pub fn new(ep: E, ring: &'r mut [u8], max_len: usize) -> Self {
        let held = HeldRing::new(ring.len(), 4);
        Self {
            ep,
            ring,
            max_len,
            held,
        }
    }
}

impl<E: EndpointOut> Endpoint for EndpointRequestReader<'_, E> {
    fn info(&self) -> EndpointInfo {
        self.ep.info()
    }

    async fn wait_enabled(&mut self) {
        self.ep.wait_enabled().await
    }

    fn is_enabled(&self) -> bool {
        self.ep.is_enabled()
    }

    fn frame_number(&self) -> Option<u16> {
        self.ep.frame_number()
    }

    async fn set_stalled(&mut self, stalled: bool) {
        self.ep.set_stalled(stalled).await
    }

    fn is_stalled(&self) -> bool {
        self.ep.is_stalled()
    }
}

impl<E: EndpointOut> EndpointReader for EndpointRequestReader<'_, E> {
    async fn next(&mut self) -> Result<&[u8], EndpointError> {
        let Some(at) = self.held.room(self.max_len) else {
            return Err(EndpointError::BufferOverflow);
        };
        let n = self.ep.read_transfer(&mut self.ring[at..at + self.max_len]).await?;
        let n = n.min(self.max_len);
        self.held.hold(at, n);
        Ok(&self.ring[at..at + n])
    }

    fn clear(&mut self, keep_last: bool) {
        self.held.clear(keep_last);
    }

    fn last(&self) -> Option<&[u8]> {
        let (at, len) = self.held.last()?;
        Some(&self.ring[at..at + len])
    }
}

/// [`EndpointWriter`] for drivers that send only while the caller waits: each
/// [`write`](EndpointWriter::write) call is one [`EndpointIn::write_transfer`].
/// [`write_with`](EndpointWriter::write_with) fills the transfer in the ring first.
pub struct EndpointRequestWriter<'r, E: EndpointIn> {
    ep: E,
    ring: &'r mut [u8],
}

impl<'r, E: EndpointIn> EndpointRequestWriter<'r, E> {
    /// Send on `ep`. [`write_with`](EndpointWriter::write_with) fills the transfer in `ring`,
    /// which must hold the longest one.
    pub fn new(ep: E, ring: &'r mut [u8]) -> Self {
        Self { ep, ring }
    }
}

impl<E: EndpointIn> Endpoint for EndpointRequestWriter<'_, E> {
    fn info(&self) -> EndpointInfo {
        self.ep.info()
    }

    async fn wait_enabled(&mut self) {
        self.ep.wait_enabled().await
    }

    fn is_enabled(&self) -> bool {
        self.ep.is_enabled()
    }

    fn frame_number(&self) -> Option<u16> {
        self.ep.frame_number()
    }

    async fn set_stalled(&mut self, stalled: bool) {
        self.ep.set_stalled(stalled).await
    }

    fn is_stalled(&self) -> bool {
        self.ep.is_stalled()
    }
}

impl<E: EndpointIn> EndpointWriter for EndpointRequestWriter<'_, E> {
    async fn write(&mut self, buf: &[u8], needs_zlp: bool) -> Result<(), EndpointError> {
        self.ep.write_transfer(buf, needs_zlp).await
    }

    async fn write_with(
        &mut self,
        max_len: usize,
        needs_zlp: bool,
        fill: impl FnOnce(&mut [u8]) -> usize,
    ) -> Result<(), EndpointError> {
        let Some(buf) = self.ring.get_mut(..max_len) else {
            return Err(EndpointError::BufferOverflow);
        };
        let n = fill(buf).min(max_len);
        self.ep.write_transfer(&buf[..n], needs_zlp).await
    }
}
