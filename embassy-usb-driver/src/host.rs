//! USB host driver traits and data types.

use core::marker::PhantomData;
use core::time::Duration;

use crate::{EndpointInfo, EndpointType, Speed};

/// Speed of a low- or full-speed device reached through split transactions
/// (USB 2.0 §11.14) or a `PRE` prefix (USB 1.1 §11.8.6).
///
/// High-speed devices are not valid split targets; split metadata only applies
/// to devices operating at low or full speed behind a hub.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SplitSpeed {
    /// 1.5 Mbit/s
    Low,
    /// 12 Mbit/s
    Full,
}

/// Per-pipe information necessary to encode a split-transaction token
/// (USB 2.0 §11.14) or a legacy full-speed `PRE` packet (USB 1.1 §11.8.6).
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SplitInfo {
    hub_addr: u8,
    port: u8,
    device_speed: SplitSpeed,
}

impl SplitInfo {
    /// Create a new [`SplitInfo`].
    ///
    /// `hub_addr` is the USB address of the hub that owns the Transaction
    /// Translator; `port` is the 1-based port number on that hub where the
    /// target device is attached; `device_speed` is the speed of that target
    /// device ([`SplitSpeed::Low`] or [`SplitSpeed::Full`] only).
    pub const fn new(hub_addr: u8, port: u8, device_speed: SplitSpeed) -> Self {
        Self {
            hub_addr,
            port,
            device_speed,
        }
    }

    /// USB address of the hub that owns the Transaction Translator.
    pub const fn hub_addr(self) -> u8 {
        self.hub_addr
    }

    /// 1-based port number on the hub where the target device is attached.
    pub const fn port(self) -> u8 {
        self.port
    }

    /// Speed of the split target device (low or full only).
    pub const fn device_speed(self) -> SplitSpeed {
        self.device_speed
    }
}

/// Errors returned by [`UsbPipe`] operations.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum PipeError {
    /// The packet is too long to fit in the buffer.
    BufferOverflow,

    /// CRC or other hardware-level framing error.
    BadResponse,

    /// The device sent more data than expected (babble).
    Babble,

    /// Data toggle sequence mismatch detected.
    DataToggleError,

    /// Transaction was canceled
    Canceled,

    /// The device endpoint is stalled.
    Stall,

    /// Device did not respond in time
    Timeout,

    /// Device disconnected
    Disconnected,

    /// The host driver can't do this transfer on this pipe, for example a single transfer on a
    /// pipe it only streams on (see [`UsbPipe::into_reader`]).
    Unsupported,
}

/// Device has been attached/detached
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum DeviceEvent {
    /// Indicates a root-device has become attached
    Connected(Speed),

    /// Indicates that a device has been detached
    Disconnected,

    /// Root port overcurrent protection tripped.
    Overcurrent,
}

/// Indicates type of error of Host interface
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum HostError {
    /// A pipe-level transfer error occurred.
    PipeError(PipeError),
    /// The control request was not acknowledged by the device.
    RequestFailed,
    /// A descriptor returned by the device could not be parsed.
    InvalidDescriptor,
    /// No free device slots available.
    OutOfSlots,
    /// No free host pipes available.
    OutOfPipes,
    /// The addressed device does not exist.
    NoSuchDevice,
    /// Insufficient memory for the requested operation.
    InsufficientMemory,
    /// An unspecified error with a static description.
    Other(&'static str),
}

impl From<PipeError> for HostError {
    fn from(value: PipeError) -> Self {
        HostError::PipeError(value)
    }
}

/// Set of USB device addresses, 0 to 127.
#[derive(Copy, Clone, Default, Eq, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct AddressSet(u128);

#[allow(missing_docs)]
impl AddressSet {
    pub const fn new() -> Self {
        Self(0)
    }

    pub fn is_empty(&self) -> bool {
        self.0 == 0
    }

    pub fn insert(&mut self, addr: u8) {
        self.0 |= Self::bit(addr);
    }

    pub fn union(&mut self, addrs: Self) {
        self.0 |= addrs.0;
    }

    pub fn exclude(self, addrs: Self) -> Self {
        Self(self.0 & !addrs.0)
    }

    pub fn contains(&self, addr: u8) -> bool {
        self.0 & Self::bit(addr) != 0
    }

    fn bit(addr: u8) -> u128 {
        1u128.checked_shl(addr.into()).unwrap_or(0)
    }
}

impl IntoIterator for AddressSet {
    type Item = u8;
    type IntoIter = AddressSetIter;

    fn into_iter(self) -> AddressSetIter {
        AddressSetIter(self.0)
    }
}

/// Iterates set-bits in [`AddressSet`] in ascending order.
pub struct AddressSetIter(u128);

impl Iterator for AddressSetIter {
    type Item = u8;

    fn next(&mut self) -> Option<u8> {
        if self.0 == 0 {
            return None;
        }
        let addr = self.0.trailing_zeros() as u8;
        self.0 &= self.0 - 1;
        Some(addr)
    }
}

/// Pipe allocator trait for USB host drivers.
///
/// Implementations are expected to back allocator state with `'d`-lifetime
/// storage (typically statics or user-provided `&'d` buffers), not with
/// fields on the controller struct.
pub trait UsbHostAllocator<'d>: Sized + Clone {
    /// Pipe implementation produced by this allocator.
    type Pipe<T: pipe::Type, D: pipe::Direction>: UsbPipe<T, D> + 'd;

    /// Allocate a pipe for communication with a device endpoint.
    ///
    /// This can be a scarce resource; for one-off requests please scope the
    /// pipe so that it is dropped after completion.
    ///
    /// `split` — when `Some`, every transfer on this pipe is routed as a
    /// split transaction through the specified hub's TT (USB 2.0 §11.14), or
    /// as a legacy `PRE` packet on full-speed controllers (USB 1.1 §11.8.6).
    /// Pass `None` when the device is reached directly (host at the same
    /// speed as the device, or the device is high-speed).
    fn alloc_pipe<T: pipe::Type, D: pipe::Direction>(
        &self,
        addr: u8,
        endpoint: &EndpointInfo,
        split: Option<SplitInfo>,
    ) -> Result<Self::Pipe<T, D>, HostError>;

    /// Called when the devices in `addrs` are removed.
    ///
    /// This allows the allocator to release any resources, and specifically
    /// to fail any pipes that have active transactions. Called on root-port
    /// detach and on hub-removal, before the addresses are freed.
    ///
    fn device_removed(&self, _addrs: AddressSet) {}
}

/// Packets received on an IN pipe back to back, into a ring, see [`UsbPipe::into_reader`].
///
/// Each [`next`](Self::next) returns one packet; this is not a byte stream like
/// `embedded_io::Read`.
pub trait UsbPipeReader {
    /// Wait for the next packet and return it.
    ///
    /// The stream holds the packets it returns: each stays valid, and its slot reserved, until
    /// [`clear`](Self::clear). So a caller can collect many packets, for example to have a DMA
    /// gather them; the ring must hold all of them, and those that arrive meanwhile.
    /// `Err(PipeError::BufferOverflow)` means that the held packets fill the ring: nothing
    /// more comes in until some are cleared.
    ///
    /// Packets that were lost before the next one (a transaction error, a missed service
    /// interval, a full ring) are reported first, as one `Err(PipeError::BadResponse)` per
    /// gap; the next call returns the packet. `Err(PipeError::Disconnected)` ends the stream.
    async fn next(&mut self) -> Result<&[u8], PipeError>;

    /// Free the slots of the packets [`next`](Self::next) returned, except the one it returned
    /// last if `keep_last`. A caller that takes one packet at a time clears each once done
    /// with it.
    ///
    /// The packets freed must no longer be used: the stream receives into their slots again.
    fn clear(&mut self, keep_last: bool);
}

/// [`UsbPipeReader`] for drivers that receive only while the caller waits: each
/// [`next`](UsbPipeReader::next) call is one [`UsbPipe::request_in`].
///
/// It holds the packets until [`UsbPipeReader::clear`] one after the other in `ring`, wrapping
/// around to its start, each at a multiple of 4 bytes.
///
/// `T` and `D` are the type parameters of the pipe: [`pipe::Bulk`] or [`pipe::Isochronous`], and
/// [`pipe::In`].
pub struct UsbPipeRequestReader<'r, T: pipe::IsBulkOrIsochronous, D: pipe::IsIn, P: UsbPipe<T, D>> {
    pipe: P,
    ring: &'r mut [u8],
    max_len: usize,
    /// Held packets, the one `next` returned last included: `count` of them from `head` on.
    /// The next one goes to `tail` or later.
    head: usize,
    tail: usize,
    count: usize,
    /// The held packets go on from `head` to the end of the ring, then from its start to `tail`.
    wrapped: bool,
    /// Where the packet `next` returned last starts.
    last: usize,
    _pipe: PhantomData<(T, D)>,
}

impl<'r, T: pipe::IsBulkOrIsochronous, D: pipe::IsIn, P: UsbPipe<T, D>> UsbPipeRequestReader<'r, T, D, P> {
    /// Receive on `pipe` into `ring`. `max_len` is the most bytes a packet can have, the max
    /// packet size of the endpoint: `ring` must hold as many packets as the caller holds, one
    /// at least.
    pub fn new(pipe: P, ring: &'r mut [u8], max_len: usize) -> Self {
        Self {
            pipe,
            ring,
            max_len,
            head: 0,
            tail: 0,
            count: 0,
            wrapped: false,
            last: 0,
            _pipe: PhantomData,
        }
    }

    /// Where the next packet goes: the first room for `max_len` bytes after the held packets.
    fn room(&mut self) -> Option<usize> {
        let len = self.ring.len();
        if self.count == 0 {
            (self.head, self.tail, self.wrapped) = (0, 0, false);
            return (self.max_len <= len).then_some(0);
        }
        if self.wrapped {
            return (self.head - self.tail >= self.max_len).then_some(self.tail);
        }
        if len - self.tail >= self.max_len {
            Some(self.tail)
        } else if self.head >= self.max_len {
            self.wrapped = true;
            Some(0)
        } else {
            None
        }
    }
}

impl<T: pipe::IsBulkOrIsochronous, D: pipe::IsIn, P: UsbPipe<T, D>> UsbPipeReader
    for UsbPipeRequestReader<'_, T, D, P>
{
    async fn next(&mut self) -> Result<&[u8], PipeError> {
        let wrapped = self.wrapped;
        let Some(at) = self.room() else {
            return Err(PipeError::BufferOverflow);
        };
        let n = match self.pipe.request_in(&mut self.ring[at..at + self.max_len]).await {
            Ok(n) => n.min(self.max_len),
            Err(e) => {
                self.wrapped = wrapped;
                return Err(e);
            }
        };
        if self.count == 0 {
            self.head = at;
        }
        self.count += 1;
        self.last = at;
        self.tail = (at + n.next_multiple_of(4)).min(self.ring.len());
        Ok(&self.ring[at..at + n])
    }

    fn clear(&mut self, keep_last: bool) {
        if keep_last && self.count > 0 {
            // The last packet is the newest: it ends at `tail`, without wrapping.
            (self.head, self.count, self.wrapped) = (self.last, 1, false);
        } else {
            self.count = 0;
        }
    }
}

/// Packets sent on an OUT pipe back to back, from a ring, see [`UsbPipe::into_writer`].
///
/// Each [`write`](Self::write) queues one packet; this is not a byte stream like
/// `embedded_io::Write`.
pub trait UsbPipeWriter {
    /// Queue `packet` to go out after the packets queued before it. Waits while the stream's
    /// ring is full.
    ///
    /// On an isochronous pipe, each packet goes out in a service interval of its own, and a
    /// service interval that comes while nothing is queued goes out empty. `packet` must fit
    /// in one service interval of the endpoint. `Err(PipeError::Disconnected)` ends the stream.
    ///
    /// Dropping the future before it's done drops the packet, but no other.
    async fn write(&mut self, packet: &[u8]) -> Result<(), PipeError>;

    /// Queue a packet that `fill` writes in place, as [`write`](Self::write) does with a
    /// packet it copies: once there is room, `fill` gets a buffer of `max_len` bytes, whose
    /// contents are unspecified, and returns the length of the packet it wrote there, at most
    /// `max_len`.
    ///
    /// `max_len` must fit in one service interval of the endpoint, and in the room the stream
    /// has for a packet; `Err(PipeError::BufferOverflow)` otherwise, without calling `fill`.
    /// Dropping the future before it's done drops `fill` uncalled, or the packet it wrote.
    async fn write_with(&mut self, max_len: usize, fill: impl FnOnce(&mut [u8]) -> usize) -> Result<(), PipeError>;

    /// Wait until the queued packets have gone out. A stream that waits for more packets
    /// before it starts sending starts now.
    ///
    /// Dropping the stream drops what is still queued: flush it first to send everything.
    async fn flush(&mut self) -> Result<(), PipeError>;
}

/// [`UsbPipeWriter`] for drivers that send only while the caller waits: each
/// [`write`](UsbPipeWriter::write) call is one [`UsbPipe::request_out`].
/// [`write_with`](UsbPipeWriter::write_with) fills the packet in `ring` first.
///
/// `T` and `D` are the type parameters of the pipe: [`pipe::Bulk`] or [`pipe::Isochronous`], and
/// [`pipe::Out`].
pub struct UsbPipeRequestWriter<'r, T: pipe::IsBulkOrIsochronous, D: pipe::IsOut, P: UsbPipe<T, D>> {
    pipe: P,
    ring: &'r mut [u8],
    _pipe: PhantomData<(T, D)>,
}

impl<'r, T: pipe::IsBulkOrIsochronous, D: pipe::IsOut, P: UsbPipe<T, D>> UsbPipeRequestWriter<'r, T, D, P> {
    /// Send on `pipe`. [`write_with`](UsbPipeWriter::write_with) fills the packet in `ring`,
    /// which must hold one packet.
    pub fn new(pipe: P, ring: &'r mut [u8]) -> Self {
        Self {
            pipe,
            ring,
            _pipe: PhantomData,
        }
    }
}

impl<T: pipe::IsBulkOrIsochronous, D: pipe::IsOut, P: UsbPipe<T, D>> UsbPipeWriter
    for UsbPipeRequestWriter<'_, T, D, P>
{
    async fn write(&mut self, packet: &[u8]) -> Result<(), PipeError> {
        self.pipe.request_out(packet, false).await
    }

    async fn write_with(&mut self, max_len: usize, fill: impl FnOnce(&mut [u8]) -> usize) -> Result<(), PipeError> {
        let Some(buf) = self.ring.get_mut(..max_len) else {
            return Err(PipeError::BufferOverflow);
        };
        let len = fill(buf).min(max_len);
        self.pipe.request_out(&self.ring[..len], false).await
    }

    async fn flush(&mut self) -> Result<(), PipeError> {
        // Each write is done once it returns.
        Ok(())
    }
}

/// Main USB host controller trait.
///
/// Covers the bus-level operations that must be serialised on a single
/// controller instance (root-port event waiting, bus reset). Pipe allocation
/// lives on the companion [`UsbHostAllocator`] trait.
///
/// Implemented by the HAL.
pub trait UsbHostController<'d>: Sized {
    /// Pipe allocator associated with this controller.
    type Allocator: UsbHostAllocator<'d>;

    /// Return an allocator handle.
    ///
    /// Callers may keep the handle and use it to allocate pipes concurrently
    /// with [`wait_for_device_event`](Self::wait_for_device_event)
    /// or [`bus_reset`](Self::bus_reset).
    fn allocator(&self) -> Self::Allocator;

    /// Wait for a root-port attach/detach.
    ///
    /// On attach, the implementation must drive a bus reset to completion
    /// before returning and must report the speed that the device settled
    /// on after reset.
    async fn wait_for_device_event(&mut self) -> DeviceEvent;

    /// Force a bus reset on the root port.
    ///
    /// Invalidates every pipe currently allocated against addresses other
    /// than 0. Used to recover from a misbehaving device or to force
    /// re-enumeration without unplug.
    async fn bus_reset(&mut self);
}

/// Type-level pipe markers for endpoint type and direction.
///
/// These structs and traits are used as generic parameters on [`UsbPipe`]
/// to statically enforce correct endpoint type and direction at compile time.
///
/// All marker traits are sealed — they cannot be implemented outside this crate.
pub mod pipe {
    use super::EndpointType;

    mod sealed {
        pub trait Sealed {}
    }

    /// Marker trait for the endpoint transfer type of a pipe.
    pub trait Type: sealed::Sealed + 'static {
        /// Returns the [`EndpointType`] this marker represents.
        fn ep_type() -> EndpointType;
    }

    /// Marker for a control endpoint pipe.
    pub struct Control {}
    /// Marker for an interrupt endpoint pipe.
    pub struct Interrupt {}
    /// Marker for a bulk endpoint pipe.
    pub struct Bulk {}
    /// Marker for an isochronous endpoint pipe.
    pub struct Isochronous {}

    impl sealed::Sealed for Control {}
    impl sealed::Sealed for Interrupt {}
    impl sealed::Sealed for Bulk {}
    impl sealed::Sealed for Isochronous {}

    impl Type for Control {
        fn ep_type() -> EndpointType {
            EndpointType::Control
        }
    }
    impl Type for Interrupt {
        fn ep_type() -> EndpointType {
            EndpointType::Interrupt
        }
    }
    impl Type for Bulk {
        fn ep_type() -> EndpointType {
            EndpointType::Bulk
        }
    }
    impl Type for Isochronous {
        fn ep_type() -> EndpointType {
            EndpointType::Isochronous
        }
    }

    /// Trait bound satisfied only by [`Control`] pipes.
    #[diagnostic::on_unimplemented(message = "This is not a CONTROL pipe")]
    pub trait IsControl: Type {}
    impl IsControl for Control {}

    /// Trait bound satisfied only by [`Interrupt`] pipes.
    #[diagnostic::on_unimplemented(message = "This is not an INTERRUPT pipe")]
    pub trait IsInterrupt: Type {}
    impl IsInterrupt for Interrupt {}

    /// Trait bound satisfied only by [`Bulk`] or [`Interrupt`] pipes.
    #[diagnostic::on_unimplemented(message = "This is not a BULK or INTERRUPT pipe")]
    pub trait IsBulkOrInterrupt: Type {}
    impl IsBulkOrInterrupt for Bulk {}
    impl IsBulkOrInterrupt for Interrupt {}

    /// Trait bound satisfied only by [`Bulk`] or [`Isochronous`] pipes.
    #[diagnostic::on_unimplemented(message = "This is not a BULK or ISOCHRONOUS pipe")]
    pub trait IsBulkOrIsochronous: Type {}
    impl IsBulkOrIsochronous for Bulk {}
    impl IsBulkOrIsochronous for Isochronous {}

    /// Marker trait for the transfer direction of a pipe.
    pub trait Direction: sealed::Sealed + 'static {
        /// Returns `true` if this direction supports IN (device-to-host) transfers.
        fn is_in() -> bool;
        /// Returns `true` if this direction supports OUT (host-to-device) transfers.
        fn is_out() -> bool;
    }

    /// Marker for an IN-only (device-to-host) pipe.
    pub struct In {}
    /// Marker for an OUT-only (host-to-device) pipe.
    pub struct Out {}
    /// Marker for a bidirectional pipe (used for control endpoints).
    pub struct InOut {}

    impl sealed::Sealed for In {}
    impl sealed::Sealed for Out {}
    impl sealed::Sealed for InOut {}

    impl Direction for In {
        fn is_in() -> bool {
            true
        }
        fn is_out() -> bool {
            false
        }
    }
    impl Direction for Out {
        fn is_in() -> bool {
            false
        }
        fn is_out() -> bool {
            true
        }
    }
    impl Direction for InOut {
        fn is_in() -> bool {
            true
        }
        fn is_out() -> bool {
            true
        }
    }

    /// Trait bound satisfied by directions that support IN transfers.
    #[diagnostic::on_unimplemented(message = "This is not an IN pipe")]
    pub trait IsIn: Direction {}
    impl IsIn for In {}
    impl IsIn for InOut {}

    /// Trait bound satisfied by directions that support OUT transfers.
    #[diagnostic::on_unimplemented(message = "This is not an OUT pipe")]
    pub trait IsOut: Direction {}
    impl IsOut for Out {}
    impl IsOut for InOut {}
}

/// Timeouts applied to a control pipe's NAK-retry behaviour.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct TimeoutConfig {
    /// Maximum response timeout for transactions with a Data Stage.
    pub data_timeout: Duration,

    /// Maximum response timeout for transactions without a Data Stage.
    pub no_data_timeout: Duration,
}

impl Default for TimeoutConfig {
    fn default() -> Self {
        TimeoutConfig {
            data_timeout: Duration::from_millis(500),
            no_data_timeout: Duration::from_millis(50),
        }
    }
}

/// ## USB Pipes
/// These contain the required information to send a packet correctly to a device endpoint.
/// The information is carried with the pipe on creation (see [`UsbHostAllocator::alloc_pipe`]).
///
/// It is up to the HAL's driver how to implement concurrent requests, some hardware IP may allow for multiple hardware channels
///  while others may only have a single channel which needs to be multiplexed in software, while others still use DMA request linked-lists.
/// Any of these are compatible with the UsbPipe with varying degrees of sync primitives required.
///
/// ### NAK handling
/// Implementations must retry on NAK if appropriate for the transfer type.
/// - For **control** transfers, the implementation should retry until the configurable timeout expires (see [`UsbPipe::set_timeout`]).
/// - For **bulk** transfers, the implementation must retry indefinitely. Use `embassy_time::with_timeout` around the future to impose a deadline; dropping the future must abort the transfer.
/// - For **interrupt** transfers, a NAK indicates no data is available; the implementation should poll again at the next interval.
///
/// ### Data toggle
/// Implementations are responsible for maintaining the data toggle sequence for bulk and interrupt endpoints.
/// The toggle is initialized to DATA0 when the pipe is allocated and should advance after each successful transfer.
///
/// ### Cancellation
/// All transfer methods (`control_in`, `control_out`, `request_in`, `request_out`) are asynchronous.
/// If the returned future is dropped before completion, the implementation must abort the in-progress
/// transfer and leave the pipe in a consistent state for future requests.
pub trait UsbPipe<T: pipe::Type, D: pipe::Direction> {
    /// Send IN control request.
    ///
    /// Returns the number of bytes received into `buf`.
    async fn control_in(&mut self, setup: &[u8; 8], buf: &mut [u8]) -> Result<usize, PipeError>
    where
        T: pipe::IsControl,
        D: pipe::IsIn;

    /// Send OUT control request
    async fn control_out(&mut self, setup: &[u8; 8], buf: &[u8]) -> Result<(), PipeError>
    where
        T: pipe::IsControl,
        D: pipe::IsOut;

    /// Send IN request of type other from control
    /// For interrupt pipes this will return the result of the next successful interrupt poll
    async fn request_in(&mut self, buf: &mut [u8]) -> Result<usize, PipeError>
    where
        D: pipe::IsIn;

    /// Send OUT request of type other from control
    /// ensure_transaction_end: Send a zero length packet at the end of transaction if last packet is of max size.
    async fn request_out(&mut self, buf: &[u8], ensure_transaction_end: bool) -> Result<(), PipeError>
    where
        D: pipe::IsOut;

    /// Configure the timeouts of this pipe.
    fn set_timeout(&mut self, timeout: TimeoutConfig)
    where
        T: pipe::IsControl;

    /// Reset the host-side data toggle on this pipe to DATA0.
    ///
    /// The caller must invoke this method after:
    ///
    /// - `CLEAR_FEATURE(ENDPOINT_HALT)` successfully clears a functional
    ///   stall on this endpoint.
    /// - `SET_CONFIGURATION` succeeds (all non-control endpoints on the
    ///   affected interfaces must be reset).
    /// - `SET_INTERFACE` succeeds (all non-control endpoints on the
    ///   affected interface must be reset).
    fn reset_data_toggle(&mut self)
    where
        T: pipe::IsBulkOrInterrupt;

    /// Reader of a bulk or isochronous IN pipe, returned by [`into_reader`](Self::into_reader).
    ///
    /// Drivers that can't receive without the caller use [`UsbPipeRequestReader`].
    type Reader<'r>: UsbPipeReader
    where
        Self: 'r,
        T: pipe::IsBulkOrIsochronous,
        D: pipe::IsIn;

    /// Receive on this isochronous IN pipe continuously, one packet per service interval,
    /// into the slots of `ring`. A bulk IN pipe can be read the same way, one packet at a time.
    ///
    /// [`request_in`](Self::request_in) receives one packet per call, so a packet whose service
    /// interval passes while the caller is busy is lost. A stream keeps receiving into `ring` in
    /// the meantime: the caller only has to keep up on average. Drivers divide `ring` into slots
    /// of one packet each, so it should hold several packets; how many at least, and how much
    /// room each takes, is up to the driver. A driver that can't receive on its own returns a
    /// [`UsbPipeRequestReader`], as drivers typically do for bulk pipes.
    ///
    /// Reception starts with the first [`UsbPipeReader::next`] call. Dropping the stream stops it
    /// and frees the pipe.
    fn into_reader<'r>(self, ring: &'r mut [u8]) -> Result<Self::Reader<'r>, HostError>
    where
        Self: Sized + 'r,
        T: pipe::IsBulkOrIsochronous,
        D: pipe::IsIn;

    /// Writer of a bulk or isochronous OUT pipe, returned by [`into_writer`](Self::into_writer).
    ///
    /// Drivers that can't send without the caller use [`UsbPipeRequestWriter`].
    type Writer<'r>: UsbPipeWriter
    where
        Self: 'r,
        T: pipe::IsBulkOrIsochronous,
        D: pipe::IsOut;

    /// Send on this isochronous OUT pipe continuously, one packet per service interval, from
    /// the slots of `ring`. A bulk OUT pipe can be written the same way, one packet at a time.
    ///
    /// [`request_out`](Self::request_out) sends one packet per call, and the time until the
    /// next call can make the device miss service intervals. A stream queues the packets in
    /// `ring` and sends them on its own, so the caller only has to keep the queue from running
    /// empty. Drivers divide `ring` into slots of one packet each; how many it should hold, and
    /// how much room each takes, is up to the driver. A driver that can't send on its own
    /// returns a [`UsbPipeRequestWriter`], as drivers typically do for bulk pipes. That one only
    /// fills the packets of [`UsbPipeWriter::write_with`] in `ring`: it must hold one packet.
    ///
    /// Dropping the stream stops it, drops what is still queued (see [`UsbPipeWriter::flush`]),
    /// and frees the pipe.
    fn into_writer<'r>(self, ring: &'r mut [u8]) -> Result<Self::Writer<'r>, HostError>
    where
        Self: Sized + 'r,
        T: pipe::IsBulkOrIsochronous,
        D: pipe::IsOut;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn address_set_iterates_in_order() {
        let mut set = AddressSet::default();
        for addr in [127, 3, 0, 64, 3] {
            set.insert(addr);
        }
        assert!(set.contains(64) && !set.contains(65));
        assert!(!AddressSet::default().contains(0));
        assert!(set.into_iter().eq([0, 3, 64, 127]));
    }

    #[test]
    fn address_set_ignores_out_of_range() {
        let mut set = AddressSet::default();
        set.insert(128);
        set.insert(255);
        assert!(set.into_iter().next().is_none() && !set.contains(200));
    }
}
