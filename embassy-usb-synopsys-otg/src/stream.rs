//! [`EndpointReader`] and [`EndpointWriter`] that, in DMA mode, have the core move the data
//! straight to and from the caller's ring.

use core::cmp::min;
use core::future::poll_fn;
use core::sync::atomic::Ordering;
use core::task::Poll;

use embassy_usb_driver::{
    Endpoint as _, EndpointError, EndpointIn as _, EndpointInfo, EndpointOut as _, EndpointReader, EndpointType,
    EndpointWriter, HeldRing,
};

use crate::{
    EP_OUT_BUFFER_EMPTY, Endpoint, In, Out, SharedRawMutex, abort_in_endpoint, abort_out_endpoint, arm_out_dma_at,
    dcache, flush_tx_fifo,
};

/// The part of `ring` that starts and ends on a cache line, with its lines written back and
/// discarded: the CPU doesn't write it, so no dirty line can be evicted over what the core wrote.
fn line_aligned(ring: &mut [u8]) -> &mut [u8] {
    let skip = ring.as_ptr().align_offset(dcache::LINE).min(ring.len());
    let ring = &mut ring[skip..];
    let len = ring.len() / dcache::LINE * dcache::LINE;
    let ring = &mut ring[..len];
    dcache::clean(ring.as_ptr(), len);
    dcache::invalidate(ring.as_ptr(), len);
    ring
}

/// The [`EndpointReader`] of an OUT endpoint, see
/// [`EndpointOut::into_reader`](embassy_usb_driver::EndpointOut::into_reader).
///
/// In DMA mode, the core writes each transfer to the ring, and the next one is armed as soon as
/// one is complete: the ring should hold two transfers of `max_len` bytes, plus 32 bytes for the
/// alignment to cache lines, and the core must reach it. Otherwise, each
/// [`next`](EndpointReader::next) call is a [`read_transfer`](embassy_usb_driver::EndpointOut::read_transfer)
/// into the ring.
///
/// Don't leak it with [`core::mem::forget`]: in DMA mode, the core writes to the ring until the
/// reader is dropped, also after the borrow of the ring ends.
pub struct OtgReader<'d, 'r, M: SharedRawMutex> {
    ep: Endpoint<'d, Out, M>,
    ring: &'r mut [u8],
    max_len: usize,
    held: HeldRing,
    /// DMA mode: the transfer coming in at `ring[at..]`, with `got` bytes there already.
    pending: Option<(usize, usize)>,
}

impl<'d, 'r, M: SharedRawMutex> OtgReader<'d, 'r, M> {
    pub(crate) fn new(ep: Endpoint<'d, Out, M>, ring: &'r mut [u8], max_len: usize) -> Self {
        let ring = line_aligned(ring);
        let held = HeldRing::new(ring.len(), dcache::LINE);
        Self {
            ep,
            ring,
            max_len,
            held,
            pending: None,
        }
    }

    /// Arms the endpoint for the pending transfer, or for a new one after the held ones, unless
    /// it's armed or has data. Returns false if the held transfers leave no room.
    fn arm(&mut self, max_len: usize, hw_max: usize, max_packet_size: usize) -> bool {
        let (at, got) = match self.pending {
            Some(pending) => pending,
            None => match self.held.room(max_len) {
                Some(at) => (at, 0),
                None => return false,
            },
        };
        let st = self.ep.state;
        let index = self.ep.info.addr.index();
        let len = min(max_len - got, hw_max);
        let addr = self.ring.as_ptr() as usize + at + got;
        let armed = self.ep.mutex.lock(|| {
            if st.out_armed.load(Ordering::Acquire) || st.out_size.load(Ordering::Acquire) != EP_OUT_BUFFER_EMPTY {
                return false;
            }
            arm_out_dma_at(
                self.ep.regs,
                st,
                index,
                addr,
                len as u32,
                (len / max_packet_size) as u16,
            );
            true
        });
        if armed {
            self.pending = Some((at, got));
        }
        true
    }

    async fn next_dma(&mut self) -> Result<&[u8], EndpointError> {
        let st = self.ep.state;
        let max_packet_size = usize::from(self.ep.max_packet_size());
        let max_len = (self.max_len / max_packet_size).max(1) * max_packet_size;
        // `out_size` is a u16, with `EP_OUT_BUFFER_EMPTY` reserved.
        let hw_max =
            min(self.ep.max_transfer_len(), usize::from(EP_OUT_BUFFER_EMPTY - 1)) / max_packet_size * max_packet_size;

        loop {
            let ready = poll_fn(|cx| {
                st.out_waker.register(cx.waker());
                if !st.out_enabled.load(Ordering::Acquire) {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                // The interrupt handler stores `out_size` before it clears `out_armed`.
                if !st.out_armed.load(Ordering::Acquire) || st.out_size.load(Ordering::Acquire) != EP_OUT_BUFFER_EMPTY {
                    Poll::Ready(Ok(()))
                } else {
                    Poll::Pending
                }
            })
            .await;
            if let Err(e) = ready {
                // What came of a transfer is lost with the endpoint's configuration.
                self.pending = None;
                return Err(e);
            }

            let len = st.out_size.load(Ordering::Acquire);
            if len == EP_OUT_BUFFER_EMPTY {
                if !self.arm(max_len, hw_max, max_packet_size) {
                    return Err(EndpointError::BufferOverflow);
                }
                continue;
            }

            let len = usize::from(len);
            let armed_len = st.out_dma_len.load(Ordering::Relaxed) as usize;
            let addr = st.out_dma_addr.load(Ordering::Relaxed) as usize;
            let ring = self.ring.as_ptr() as usize;
            let (at, got) = match self.pending {
                Some((at, got)) if addr == ring + at + got => (at, got),
                // The endpoint was disabled and enabled since: what came before is lost.
                Some((at, _)) => (at, 0),
                None => match self.held.room(max_len) {
                    Some(at) => (at, 0),
                    // The data stays for a `next` call after a `clear`.
                    None => return Err(EndpointError::BufferOverflow),
                },
            };
            let mut take = min(len, max_len - got);
            if addr == ring + at + got {
                // The core wrote it, past the data cache.
                dcache::invalidate(addr as *const u8, take);
            } else {
                // The endpoint's own buffer, which it is armed for when it's enabled, or what
                // `read_transfer` left there.
                let pos = usize::from(st.out_read.load(Ordering::Relaxed));
                dcache::invalidate(addr as *const u8, len);
                take = min(len - pos, max_len);
                let dst = &mut self.ring[at..][..take];
                // SAFETY: the core is done with it until the endpoint is armed again.
                dst.copy_from_slice(unsafe { core::slice::from_raw_parts((addr + pos) as *const u8, take) });
                dcache::clean(dst.as_ptr(), take);
                if pos + take < len {
                    // The rest is for the next call.
                    st.out_read.store((pos + take) as u16, Ordering::Relaxed);
                    self.pending = None;
                    self.held.hold(at, take);
                    return Ok(&self.ring[at..at + take]);
                }
            }
            st.out_size.store(EP_OUT_BUFFER_EMPTY, Ordering::Release);

            let got = got + take;
            // A short packet, or a ZLP, ends the transfer before what was armed.
            if len < armed_len || got >= max_len {
                self.pending = None;
                self.held.hold(at, got);
                // Receive the next one while the caller works on this one.
                self.arm(max_len, hw_max, max_packet_size);
                return Ok(&self.ring[at..at + got]);
            }
            self.pending = Some((at, got));
        }
    }
}

impl<M: SharedRawMutex> Drop for OtgReader<'_, '_, M> {
    fn drop(&mut self) {
        // Stop the core before the ring is gone.
        let st = self.ep.state;
        // A disabled endpoint is stopped, and the core's clock may be off.
        if self.pending.is_some() && st.out_enabled.load(Ordering::Acquire) && st.out_armed.load(Ordering::Acquire) {
            let addr = st.out_dma_addr.load(Ordering::Relaxed) as usize;
            if self.ring.as_ptr_range().contains(&(addr as *const u8)) {
                abort_out_endpoint(self.ep.regs, self.ep.info.addr.index());
                st.out_armed.store(false, Ordering::Release);
            }
        }
    }
}

impl<M: SharedRawMutex> embassy_usb_driver::Endpoint for OtgReader<'_, '_, M> {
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

impl<M: SharedRawMutex> EndpointReader for OtgReader<'_, '_, M> {
    async fn next(&mut self) -> Result<&[u8], EndpointError> {
        // Whether the core moves the data is known once the bus is enabled, before any endpoint.
        if !self.ep.is_enabled() {
            return Err(EndpointError::Disabled);
        }
        if self.ep.dma() && self.ep.info.ep_type != EndpointType::Isochronous {
            return self.next_dma().await;
        }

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

/// The [`EndpointWriter`] of an IN endpoint, see
/// [`EndpointIn::into_writer`](embassy_usb_driver::EndpointIn::into_writer).
///
/// In DMA mode, the core sends what [`write_with`](EndpointWriter::write_with) fills straight
/// from the ring, while the caller fills the next transfer in the other half: the ring should
/// hold two of the longest transfers, plus 32 bytes for the alignment to cache lines, and the
/// core must reach it. Otherwise, the transfer is filled in the ring and passed to
/// [`write_transfer`](embassy_usb_driver::EndpointIn::write_transfer).
///
/// Don't leak it with [`core::mem::forget`]: in DMA mode, the core may still send from the ring,
/// also after the borrow of the ring ends.
pub struct OtgWriter<'d, 'r, M: SharedRawMutex> {
    ep: Endpoint<'d, In, M>,
    ring: &'r mut [u8],
    /// DMA mode: the half of the ring to fill next.
    half: usize,
    /// DMA mode: the core may read the ring for the transfer started last.
    sending: bool,
    /// DMA mode: the transfer started last may span both halves.
    whole: bool,
}

impl<'d, 'r, M: SharedRawMutex> OtgWriter<'d, 'r, M> {
    pub(crate) fn new(ep: Endpoint<'d, In, M>, ring: &'r mut [u8]) -> Self {
        let ring = line_aligned(ring);
        Self {
            ep,
            ring,
            half: 0,
            sending: false,
            whole: false,
        }
    }
}

impl<M: SharedRawMutex> Drop for OtgWriter<'_, '_, M> {
    fn drop(&mut self) {
        // Stop the core before the ring is gone.
        let regs = self.ep.regs;
        let index = self.ep.info.addr.index();
        if self.sending && self.ep.state.in_enabled.load(Ordering::Acquire) && regs.diepctl(index).read().epena() {
            let tx_fifo = regs.diepctl(index).read().txfnum();
            self.ep.mutex.lock(|| abort_in_endpoint(regs, index));
            flush_tx_fifo(regs, tx_fifo);
            self.ep.state.in_waker.wake();
        }
    }
}

impl<M: SharedRawMutex> embassy_usb_driver::Endpoint for OtgWriter<'_, '_, M> {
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

impl<M: SharedRawMutex> EndpointWriter for OtgWriter<'_, '_, M> {
    async fn write(&mut self, buf: &[u8], needs_zlp: bool) -> Result<(), EndpointError> {
        // From the endpoint's own buffer, once the core is done with the ring.
        if self.sending {
            self.ep.wait_in_idle().await?;
            self.sending = false;
        }
        self.ep.write_transfer(buf, needs_zlp).await
    }

    async fn write_with(
        &mut self,
        max_len: usize,
        needs_zlp: bool,
        fill: impl FnOnce(&mut [u8]) -> usize,
    ) -> Result<(), EndpointError> {
        if max_len > self.ring.len() {
            return Err(EndpointError::BufferOverflow);
        }
        // Whether the core moves the data is known once the bus is enabled, before any endpoint.
        let dma = self.ep.is_enabled() && self.ep.dma() && self.ep.info.ep_type != EndpointType::Isochronous;
        if !dma {
            let buf = &mut self.ring[..max_len];
            let n = fill(buf).min(max_len);
            return self.ep.write_transfer(&buf[..n], needs_zlp).await;
        }

        // Each half is free once the transfer from the other half has started: that one waited
        // for the one before, from this half, to complete.
        let half_len = self.ring.len() / 2 / dcache::LINE * dcache::LINE;
        let mut next_half = self.half ^ 1;
        let at = if max_len <= half_len && !self.whole {
            self.half * half_len
        } else {
            // Too long for a half, or after one that was: wait for the core to be done with the
            // ring.
            self.ep.wait_in_idle().await?;
            self.whole = max_len > half_len;
            next_half = if self.whole { 0 } else { 1 };
            0
        };
        let buf = &mut self.ring[at..at + max_len];
        let n = fill(buf).min(max_len);
        dcache::clean(buf.as_ptr(), n);

        let max_packet_size = usize::from(self.ep.max_packet_size());
        let chunk = self.ep.max_transfer_len();
        let mut pos = 0;
        loop {
            let len = min(n - pos, chunk);
            self.ep.wait_in_idle().await?;
            self.sending = true;
            self.ep.start_dma(buf[pos..].as_ptr(), len);
            // Not before: if this is dropped while it waits, the core still sends the other half.
            self.half = next_half;
            pos += len;
            if pos == n {
                break;
            }
        }
        if needs_zlp && n != 0 && n.is_multiple_of(max_packet_size) {
            self.ep.wait_in_idle().await?;
            self.ep.start_dma(buf.as_ptr(), 0);
        }
        Ok(())
    }
}
