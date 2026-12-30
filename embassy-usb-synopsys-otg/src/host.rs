//! USB Host mode driver for Synopsys DWC2 OTG controllers.

use core::cell::UnsafeCell;
use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::waitqueue::AtomicWaker;
use embassy_usb_driver::host::{
    AddressSet, DeviceEvent, HostError, PipeError, SplitInfo, SplitSpeed, TimeoutConfig, UsbHostAllocator,
    UsbHostController, UsbPipe, UsbPipeReader, UsbPipeRequestReader, UsbPipeWriter, pipe,
};
use embassy_usb_driver::{EndpointInfo, EndpointType, Speed};
use portable_atomic::{AtomicBool, AtomicPtr, AtomicU8, AtomicU16, AtomicUsize, Ordering};

use crate::otg_v1::{Otg, vals};
use crate::{PhyType, SharedRawMutex};

// Per-channel event flags, OR'd into an AtomicU16 mailbox by the ISR.
const EV_XFRC: u16 = 1 << 0;
const EV_STALL: u16 = 1 << 1;
const EV_NAK: u16 = 1 << 2;
const EV_NYET: u16 = 1 << 3;
const EV_TXERR: u16 = 1 << 4;
const EV_BBERR: u16 = 1 << 5;
const EV_FRMOR: u16 = 1 << 6;
const EV_DTERR: u16 = 1 << 7;
const EV_CHH: u16 = 1 << 8;
const EV_DISCONNECT: u16 = 1 << 9;
/// A multi-packet IN transfer needs its next IN request posted, and the request queue was full.
const EV_REARM: u16 = 1 << 10;
/// A received packet didn't fit in the buffer.
const EV_OVERFLOW: u16 = 1 << 11;
/// DMA mode: the core's DMA got an AHB error.
const EV_AHBERR: u16 = 1 << 12;
/// Descriptor DMA mode: three transaction errors in a row.
const EV_XCS_XACT: u16 = 1 << 13;
/// Descriptor DMA mode: an inactive descriptor.
const EV_BNA: u16 = 1 << 14;

/// HCINT.NYET bit (not exposed by the PAC struct).
const HCINT_NYET_MASK: u32 = 1 << 6;
/// HCINT.AHBERR bit, and HCINTMSK.AHBERRM (not exposed by the PAC structs).
const HCINT_AHBERR_MASK: u32 = 1 << 2;
/// GHWCFG2.OTG_ARCH: the core has an internal DMA.
const GHWCFG2_OTG_ARCH_INTERNAL_DMA: u32 = 2;
/// GHWCFG4.DESC_DMA: the core supports scatter/gather (descriptor) DMA.
const GHWCFG4_DESC_DMA: u32 = 1 << 30;
/// HCINT.BNA: the channel reached a descriptor that isn't active.
const HCINT_BNA_MASK: u32 = 1 << 11;
/// HCINT.XCS_XACT: descriptor DMA, the core gave up after three transaction errors in a row.
const HCINT_XCS_XACT_MASK: u32 = 1 << 12;

/// The CPU moves the data through the FIFOs (slave mode).
const DMA_NONE: u8 = 0;
/// The core's DMA moves the data of one transfer at a time (buffer DMA mode).
const DMA_BUFFER: u8 = 1;
/// The core's DMA works through lists of transfer descriptors (scatter/gather DMA mode).
const DMA_DESC: u8 = 2;

/// Alignment and size granularity of the DMA memory regions. A descriptor list must be aligned
/// to 512 bytes (Linux' dwc2 driver allocates them like that).
const DMA_REGION_ALIGN: usize = 512;
/// Start of a channel's bounce buffer in its region, after its descriptor.
const DMA_BOUNCE_OFFSET: usize = 32;

/// Descriptor DMA: offsets of a transfer's descriptor and data in the channel's DMA region.
#[derive(Clone, Copy)]
struct DescLayout {
    desc: usize,
    data: usize,
}
/// Entries of the frame list.
const FRAME_LIST_LEN: usize = 64;

/// Descriptor status quadlet: active, the core owns it.
const DESC_A: u32 = 1 << 31;
/// Descriptor status quadlet: the transfer failed (DESC_STS = PKTERR).
const DESC_STS_MASK: u32 = 0b11 << 28;
/// Descriptor status quadlet: last descriptor of the list.
const DESC_EOL: u32 = 1 << 26;
/// Descriptor status quadlet: interrupt (XFRC) when done.
const DESC_IOC: u32 = 1 << 25;
/// Descriptor status quadlet: a SETUP packet.
const DESC_SUP: u32 = 1 << 24;
/// Descriptor status quadlet: bytes to transfer, and after an IN transfer the bytes not received.
const DESC_NBYTES_MASK: u32 = 0x1_ffff;
/// [`DESC_NBYTES_MASK`] of isochronous descriptors.
const DESC_ISO_NBYTES_MASK: u32 = 0xfff;
/// GAHBCFG.HBSTLEN: INCR4 bursts, as ST's HAL uses.
const HBSTLEN_INCR4: u8 = 0b0011;

enum ChannelEvent {
    None,
    /// No valid response: timeout, CRC or bit stuffing error.
    XactErr,
    Complete,
    Nak,
    Nyet,
    Halted,
    Error(PipeError),
}

// Port event bitflags (OR'd together, not mutually exclusive).
const PORT_EVENT_CONNECTED: u8 = 1 << 0;
const PORT_EVENT_DISCONNECTED: u8 = 1 << 1;
const PORT_EVENT_ENABLED: u8 = 1 << 2;
const PORT_EVENT_OVERCURRENT: u8 = 1 << 3;

/// Per-channel state for interrupt communication.
struct ChannelState {
    waker: AtomicWaker,
    /// Accumulated `EV_*` event flags.
    result: AtomicU16,
    /// Buffer pointer for RX FIFO reads.
    rx_buffer: UnsafeCell<*mut u8>,
    /// Number of bytes received into the buffer.
    rx_count: UnsafeCell<usize>,
    /// Buffer capacity.
    rx_capacity: UnsafeCell<usize>,
    allocated: AtomicBool,
    /// The channel's task waits for a SOF.
    wait_sof: AtomicBool,
    /// Isochronous IN stream that the interrupt handler receives into.
    ring: IsoRing,
}

/// State of an [`OtgPipeReader`], shared with the interrupt handler.
///
/// The ring is divided into `slots` slots of `slot_size` bytes: a 4-byte header (packet length,
/// and [`SLOT_GAP`] if packets were lost before it) and room for one packet. The interrupt
/// handler fills slot `head` and advances `head`; the stream reads slot `tail` and advances
/// `tail` once the caller is done with it. Slots `tail..head` hold packets. One slot always
/// stays free, so `head == tail` means empty.
///
/// The fields in `UnsafeCell`s are only accessed by the interrupt handler, or with interrupts
/// disabled while `active` is false.
struct IsoRing {
    active: AtomicBool,
    head: AtomicU16,
    tail: AtomicU16,
    base: UnsafeCell<*mut u8>,
    slot_size: UnsafeCell<u16>,
    slots: UnsafeCell<u16>,
    /// Bytes per service interval: max packet size times transactions.
    transfer_size: UnsafeCell<u16>,
    /// Transactions per service interval.
    transactions: UnsafeCell<u8>,
    /// Data PID of the first packet of a service interval.
    dpid: UnsafeCell<u8>,
    interval: UnsafeCell<u16>,
    /// The (micro)frame of the next service interval, or [`NO_FRAME`] before the first.
    next_frame: UnsafeCell<u16>,
    /// A halt was requested and its CHH hasn't arrived yet.
    halting: UnsafeCell<bool>,
    /// Packets were lost since the last one stored.
    gap: UnsafeCell<bool>,
    /// How the core moves the data, see [`HostStateFields::dma_mode`].
    mode: UnsafeCell<u8>,
    /// Descriptor DMA: the descriptor list, `n_desc` descriptors of two words, indexed by
    /// (micro)frame number.
    desc: UnsafeCell<*mut u32>,
    n_desc: UnsafeCell<u16>,
    /// Descriptor DMA: what descriptors receive into while no slot is free.
    discard: UnsafeCell<*mut u8>,
    /// Descriptor DMA: the slot the next armed descriptor gets. Slots `head..arm` are armed.
    arm: UnsafeCell<u16>,
    /// Descriptor DMA: the (micro)frame of the oldest armed descriptor, and how many are armed,
    /// one per service interval.
    done_frame: UnsafeCell<u16>,
    armed: UnsafeCell<u16>,
    /// Descriptor DMA: descriptors per batch; the last one of a batch interrupts.
    batch: UnsafeCell<u16>,
    /// An [`OtgPipeWriter`]: the stream fills slot `head`, descriptors send slots
    /// `tail..arm`, and slots `arm..head` are queued.
    out: UnsafeCell<bool>,
}

impl IsoRing {
    const fn new() -> Self {
        Self {
            active: AtomicBool::new(false),
            head: AtomicU16::new(0),
            tail: AtomicU16::new(0),
            base: UnsafeCell::new(core::ptr::null_mut()),
            slot_size: UnsafeCell::new(0),
            slots: UnsafeCell::new(0),
            transfer_size: UnsafeCell::new(0),
            transactions: UnsafeCell::new(1),
            dpid: UnsafeCell::new(0),
            interval: UnsafeCell::new(1),
            next_frame: UnsafeCell::new(NO_FRAME),
            halting: UnsafeCell::new(false),
            gap: UnsafeCell::new(false),
            mode: UnsafeCell::new(DMA_NONE),
            desc: UnsafeCell::new(core::ptr::null_mut()),
            n_desc: UnsafeCell::new(0),
            discard: UnsafeCell::new(core::ptr::null_mut()),
            arm: UnsafeCell::new(0),
            done_frame: UnsafeCell::new(0),
            armed: UnsafeCell::new(0),
            batch: UnsafeCell::new(1),
            out: UnsafeCell::new(false),
        }
    }
}

/// [`IsoRing::next_frame`] before the first packet. Frame numbers are 14 bits.
const NO_FRAME: u16 = 0xffff;
/// Size of a ring slot's header.
const SLOT_HEADER: usize = 4;
/// Ring slot header flag: packets were lost before this one.
const SLOT_GAP: u32 = 1 << 31;

// SAFETY: Buffer access is synchronized between ISR and poll_fn via result atomic.
unsafe impl Send for ChannelState {}
unsafe impl Sync for ChannelState {}

struct HostStateFields {
    port_waker: AtomicWaker,
    port_event: AtomicU8,
    port_speed: AtomicU8,
    device_generation: [AtomicU8; 128],
    /// How the core moves the data: [`DMA_NONE`], [`DMA_BUFFER`] or [`DMA_DESC`].
    dma_mode: AtomicU8,
    /// The memory of [`OtgHost::with_dma`], aligned to [`DMA_REGION_ALIGN`]: the frame list,
    /// then a region of `dma_region_size` bytes per channel.
    dma_base: AtomicPtr<u8>,
    dma_region_size: AtomicUsize,
    /// Sizes of the non-periodic and periodic TX FIFOs in words, 0 before the host is
    /// initialized.
    nptx_fifo_words: AtomicU16,
    ptx_fifo_words: AtomicU16,
}

/// Storage object for USB host driver state. Create one per OTG instance.
pub struct HostStateStorage<const CH_COUNT: usize, M = CriticalSectionRawMutex>
where
    M: SharedRawMutex,
{
    channels: [ChannelState; CH_COUNT],
    fields: HostStateFields,
    mutex: M,
}

impl<const CH_COUNT: usize, M> HostStateStorage<CH_COUNT, M>
where
    M: SharedRawMutex,
{
    /// Create a new host state.
    pub const fn new(mutex: M) -> Self {
        Self {
            channels: [const {
                ChannelState {
                    waker: AtomicWaker::new(),
                    result: AtomicU16::new(0),
                    rx_buffer: UnsafeCell::new(core::ptr::null_mut()),
                    rx_count: UnsafeCell::new(0),
                    rx_capacity: UnsafeCell::new(0),
                    allocated: AtomicBool::new(false),
                    wait_sof: AtomicBool::new(false),
                    ring: IsoRing::new(),
                }
            }; CH_COUNT],
            fields: HostStateFields {
                port_waker: AtomicWaker::new(),
                port_event: AtomicU8::new(0),
                port_speed: AtomicU8::new(0),
                device_generation: [const { AtomicU8::new(0) }; 128],
                dma_mode: AtomicU8::new(DMA_NONE),
                dma_base: AtomicPtr::new(core::ptr::null_mut()),
                dma_region_size: AtomicUsize::new(0),
                nptx_fifo_words: AtomicU16::new(0),
                ptx_fifo_words: AtomicU16::new(0),
            },
            mutex,
        }
    }

    /// Borrow this [`HostStateStorage`] as a [`HostState`] for [`OtgHostInstance`].
    pub fn as_host_state(&self) -> HostState<'_, M> {
        HostState {
            channels: self.channels.as_slice(),
            fields: &self.fields,
            mutex: self.mutex.share(),
        }
    }
}

/// Type-erased view of [`HostState`] for [`OtgHostInstance`], [`OtgHost`], [`on_host_interrupt`], and pipes.
///
/// Build from [`HostState::as_host_state`].
pub struct HostState<'d, M = CriticalSectionRawMutex>
where
    M: SharedRawMutex,
{
    channels: &'d [ChannelState],
    fields: &'d HostStateFields,
    mutex: M,
}

impl<'d, M> Clone for HostState<'d, M>
where
    M: SharedRawMutex,
{
    fn clone(&self) -> Self {
        Self {
            channels: self.channels,
            fields: self.fields,
            mutex: self.mutex.share(),
        }
    }
}

impl<'d, M> HostState<'d, M>
where
    M: SharedRawMutex,
{
    /// Returns the number of host channels supported by this state.
    pub fn channel_count(&self) -> usize {
        self.channels.len()
    }
}

/// Hardware-dependent host configuration.
pub struct OtgHostInstance<'d, M = CriticalSectionRawMutex>
where
    M: SharedRawMutex,
{
    /// The USB peripheral registers.
    pub regs: Otg,
    /// Shared host driver state from [`HostState::as_host_state`].
    pub state: HostState<'d, M>,
    /// FIFO depth in words.
    pub fifo_depth_words: u16,
    /// The PHY type.
    pub phy_type: PhyType,
}

impl<'d, M> Clone for OtgHostInstance<'d, M>
where
    M: SharedRawMutex,
{
    fn clone(&self) -> Self {
        Self {
            regs: self.regs,
            state: self.state.clone(),
            fifo_depth_words: self.fifo_depth_words,
            phy_type: self.phy_type,
        }
    }
}

/// The device is gone, or the core disabled its port: end the transfers and streams in flight right
/// away. While one runs, nobody may be waiting in `wait_for_device_event`.
fn port_disconnected<M: SharedRawMutex>(state: &HostState<'_, M>) {
    state
        .fields
        .port_event
        .fetch_or(PORT_EVENT_DISCONNECTED, Ordering::Release);
    for ch in state.channels {
        if ch.allocated.load(Ordering::Relaxed) {
            ch.result.fetch_or(EV_DISCONNECT, Ordering::Release);
            ch.waker.wake();
        }
    }
}

/// Handle host-mode interrupts.
///
/// # Safety
/// Must be called from the USB OTG interrupt handler when the controller is in host mode.
pub unsafe fn on_host_interrupt<M>(r: Otg, state: &HostState<'_, M>)
where
    M: SharedRawMutex,
{
    let gintsts = r.gintsts().read();
    let ch_count = state.channels.len();

    // Clear SOF interrupt immediately to avoid flooding.
    if gintsts.sof() {
        r.gintsts().write(|w| w.set_sof(true));
        let mut needed = false;
        for (i, ch) in state.channels.iter().enumerate() {
            if ch.wait_sof.swap(false, Ordering::AcqRel) {
                ch.waker.wake();
            }
            // In descriptor DMA mode, the core arms the stream's channel by itself.
            if ch.ring.active.load(Ordering::Acquire) && unsafe { *ch.ring.mode.get() } != DMA_DESC {
                unsafe { ring_arm(r, i, ch) };
                needed = true;
            }
        }
        // Nobody needs the next one: mask it until somebody does (see `enable_sof`). The tasks
        // just woken set `wait_sof` again if they keep waiting.
        if !needed && !state.channels.iter().any(|ch| ch.wait_sof.load(Ordering::Acquire)) {
            r.gintmsk().modify(|w| w.set_sofm(false));
        }
    }

    // Host port interrupt
    if gintsts.hprtint() {
        let hprt = r.hprt().read();

        if hprt.pcdet() {
            // Port connect detected
            state
                .fields
                .port_event
                .fetch_or(PORT_EVENT_CONNECTED, Ordering::Release);
            state.fields.port_waker.wake();
        }

        if hprt.penchng() {
            if hprt.pena() {
                // Port enabled - read speed
                let speed = match hprt.pspd() {
                    0b00 => 2, // High speed
                    0b01 => 0, // Full speed
                    0b10 => 1, // Low speed
                    _ => 0,    // Default to full speed
                };
                state.fields.port_speed.store(speed, Ordering::Release);
                state.fields.port_event.fetch_or(PORT_EVENT_ENABLED, Ordering::Release);
            } else {
                // Port disabled
                port_disconnected(state);
            }
            state.fields.port_waker.wake();
        }

        if hprt.pocchng() {
            if hprt.poca() {
                state
                    .fields
                    .port_event
                    .fetch_or(PORT_EVENT_OVERCURRENT, Ordering::Release);
                state.fields.port_waker.wake();
            }
        }

        // Clear W1C bits by writing back only the status bits, preserving non-W1C fields.
        // HPRT W1C safety: we must NOT write 1 to pena (would disable port).
        hprt_clear_interrupts(r);
    }

    // Disconnect interrupt
    if gintsts.discint() {
        r.gintsts().write(|w| w.set_discint(true)); // clear
        port_disconnected(state);
        state.fields.port_waker.wake();
    }

    // RX FIFO non-empty (IN data received). In DMA mode, the DMA empties it.
    let mode = state.fields.dma_mode.load(Ordering::Relaxed);
    while mode == DMA_NONE && r.gintsts().read().rxflvl() {
        let status = r.grxstsp().read();
        let ch_num = status.epnum() as usize; // In host mode, epnum field is channel number
        let len = status.bcnt() as usize;
        trace!(
            "otg-host: rxfifo ch={} pktsts={} bcnt={} dpid={}",
            ch_num,
            status.pktstsh().to_bits(),
            len,
            status.dpid().to_bits(),
        );

        if ch_num >= ch_count {
            // Discard unexpected data
            let words = (len + 3) / 4;
            for _ in 0..words {
                r.fifo(0).read();
            }
            continue;
        }

        match status.pktstsh() {
            vals::Pktstsh::IN_DATA_RX => {
                // A high-bandwidth isochronous IN: the next packet of the microframe follows right
                // away, so request it before draining this one (see the re-arm below). DATA0 is
                // the last packet of the microframe. Only for a transfer still waiting for its
                // packets, and not while the channel is being disabled: that would cancel the
                // disable.
                let hcchar = r.hcchar(ch_num).read();
                let waiting = !unsafe { *state.channels[ch_num].rx_buffer.get() }.is_null();
                if status.dpid() != vals::Dpid::DATA0
                    && hcchar.eptyp() == vals::Eptyp::ISOCHRONOUS
                    && waiting
                    && !hcchar.chdis()
                    && r.hctsiz(ch_num).read().pktcnt() > 0
                    && queue_space(r, ch_num) > 0
                {
                    r.hcchar(ch_num).modify(|w| {
                        w.set_chena(true);
                        w.set_chdis(false);
                    });
                }
                // Read data from FIFO into channel buffer
                let ch_state = &state.channels[ch_num];
                let buf_ptr = unsafe { *ch_state.rx_buffer.get() };
                let count = unsafe { *ch_state.rx_count.get() };
                let capacity = unsafe { *ch_state.rx_capacity.get() };

                let available = capacity.saturating_sub(count);
                let to_copy = len.min(available);

                if !buf_ptr.is_null() && to_copy > 0 {
                    let dst = unsafe { buf_ptr.add(count) };
                    let mut remaining = to_copy;
                    let mut offset = 0;
                    while remaining >= 4 {
                        let word = r.fifo(0).read().0;
                        unsafe {
                            core::ptr::copy_nonoverlapping(word.to_ne_bytes().as_ptr(), dst.add(offset), 4);
                        }
                        offset += 4;
                        remaining -= 4;
                    }
                    if remaining > 0 {
                        let word = r.fifo(0).read().0;
                        unsafe {
                            core::ptr::copy_nonoverlapping(word.to_ne_bytes().as_ptr(), dst.add(offset), remaining);
                        }
                    }
                    unsafe {
                        *ch_state.rx_count.get() = count + to_copy;
                    }

                    // Discard any remaining bytes we couldn't store (buffer was smaller than packet)
                    if to_copy < len {
                        ch_state.result.fetch_or(EV_OVERFLOW, Ordering::Release);
                        ch_state.waker.wake();
                        // We already read ceil(to_copy/4) words; drain the rest.
                        let words_read = (to_copy + 3) / 4;
                        let total_words = (len + 3) / 4;
                        for _ in words_read..total_words {
                            r.fifo(0).read();
                        }
                    }
                } else {
                    // Discard all data if buffer full or null
                    if !buf_ptr.is_null() && len > 0 {
                        ch_state.result.fetch_or(EV_OVERFLOW, Ordering::Release);
                        ch_state.waker.wake();
                    }
                    let words = (len + 3) / 4;
                    for _ in 0..words {
                        r.fifo(0).read();
                    }
                }
            }
            vals::Pktstsh::IN_DATA_DONE | vals::Pktstsh::DATA_TOGGLE_ERR | vals::Pktstsh::CHANNEL_HALTED => {
                // These don't have FIFO data to read
            }
            _ => {
                // Unknown status, discard any data
                let words = (len + 3) / 4;
                for _ in 0..words {
                    r.fifo(0).read();
                }
            }
        }

        // Slave-mode multi-packet IN quirk: after each received data packet
        // the DWC2 core dequeues this channel from its transaction scheduler
        // even though HCCHAR.CHENA stays at 1 and HCTSIZ.PKTCNT > 0. Writing
        // CHENA=1 again re-queues the channel for the next IN token. Without
        // this, multi-packet bulk/interrupt IN transfers stop after the
        // first packet. In DMA modes the core self-schedules; STM32 OTG
        // runs in slave mode so software must re-arm per packet.
        //
        // Each re-arm posts a request, which needs a free entry in the request queue
        // (RM0090 §35.6.4). When there is none, the channel's task posts it when there is.
        //
        // Isochronous channels were re-armed before draining, if at all: a high-bandwidth
        // isochronous IN ends with a DATA0 packet, even when the device sends fewer packets than
        // the channel's multi count.
        if ch_num < ch_count && matches!(status.pktstsh(), vals::Pktstsh::IN_DATA_RX) {
            let hctsiz = r.hctsiz(ch_num).read();
            let iso = r.hcchar(ch_num).read().eptyp() == vals::Eptyp::ISOCHRONOUS;
            if hctsiz.pktcnt() > 0 && !iso {
                if queue_space(r, ch_num) > 0 {
                    r.hcchar(ch_num).modify(|w| {
                        w.set_chena(true);
                        w.set_chdis(false);
                    });
                } else {
                    state.channels[ch_num].result.fetch_or(EV_REARM, Ordering::Release);
                    state.channels[ch_num].waker.wake();
                }
            }
        }
    }

    // Host channel interrupts
    if gintsts.hcint() {
        let haint = r.haint().read().haint();

        for ch in 0..ch_count {
            if haint & (1 << ch) != 0 {
                let hcint = r.hcint(ch).read();

                // Accumulate every bit; NAK and the auto-halt CHH can co-occur.
                let mut events: u16 = 0;
                if hcint.xfrc() {
                    events |= EV_XFRC;
                }
                if hcint.stall() {
                    events |= EV_STALL;
                }
                if hcint.bberr() {
                    events |= EV_BBERR;
                }
                if hcint.txerr() {
                    events |= EV_TXERR;
                }
                if hcint.dterr() {
                    events |= EV_DTERR;
                }
                if hcint.frmor() {
                    events |= EV_FRMOR;
                }
                if hcint.0 & HCINT_NYET_MASK != 0 {
                    events |= EV_NYET;
                }
                if hcint.nak() {
                    events |= EV_NAK;
                }
                if hcint.chh() {
                    events |= EV_CHH;
                }
                if hcint.0 & HCINT_AHBERR_MASK != 0 {
                    events |= EV_AHBERR;
                }
                if hcint.0 & HCINT_XCS_XACT_MASK != 0 {
                    events |= EV_XCS_XACT;
                }
                if hcint.0 & HCINT_BNA_MASK != 0 {
                    events |= EV_BNA;
                }

                trace!(
                    "otg-host: hcint ch={} raw={:#010x} -> events={:#06x}",
                    ch, hcint.0, events
                );

                // Clear all channel interrupts
                r.hcint(ch).write_value(hcint);

                let ch_state = &state.channels[ch];
                if ch_state.ring.active.load(Ordering::Acquire) {
                    match mode {
                        DMA_DESC => unsafe { ring_event_desc(r, ch, ch_state, events) },
                        DMA_BUFFER => unsafe { ring_event_dma(r, ch, ch_state, events) },
                        _ => unsafe { ring_event(r, ch, ch_state, events) },
                    }
                    continue;
                }

                if events != 0 {
                    state.channels[ch].result.fetch_or(events, Ordering::Release);
                    state.channels[ch].waker.wake();
                }
            }
        }
    }
}

/// Unmask the SOF interrupt, 8000 per second at high speed. The handler masks it again on the
/// first SOF that no channel needs: one waiting for a frame (`wait_sof`), or an isochronous IN
/// stream that the handler arms every service interval (not in descriptor DMA mode).
///
/// Set `wait_sof` or activate the stream first, so that the handler doesn't mask it again in
/// between.
fn enable_sof(r: Otg) {
    critical_section::with(|_| r.gintmsk().modify(|w| w.set_sofm(true)));
}

/// Request a halt of the enabled channel `ch`.
fn halt(r: Otg, ch: usize) {
    r.hcchar(ch).modify(|w| {
        w.set_chena(true);
        w.set_chdis(true);
    });
}

/// Free entries in the request queue that channel `ch`'s transactions go to.
///
/// In slave mode, enabling an IN channel, disabling a channel, and writing an OUT packet to the
/// TX FIFO each post a request, which is lost if the queue is full.
fn queue_space(r: Otg, ch: usize) -> usize {
    match r.hcchar(ch).read().eptyp() {
        vals::Eptyp::INTERRUPT | vals::Eptyp::ISOCHRONOUS => r.hptxsts().read().ptxqsav() as usize,
        _ => r.hnptxsts().read().nptqxsav() as usize,
    }
}

/// The first service interval at or after frame `next`, in the phase of `expected`: the one after
/// the last served, which may be long past.
fn service_frame(expected: u16, next: u16, interval: u16) -> u16 {
    if expected.wrapping_sub(next) & FRAME_MASK <= interval {
        return expected; // still ahead
    }
    let late = next.wrapping_sub(expected) & FRAME_MASK;
    expected.wrapping_add(late.div_ceil(interval) * interval) & FRAME_MASK
}

/// Isochronous IN stream: arm channel `ch` for the next (micro)frame if it is a service interval
/// and a slot is free. Called by the interrupt handler on every SOF and after every packet.
///
/// # Safety
/// Must be called from the interrupt handler, with the ring active.
unsafe fn ring_arm(r: Otg, ch: usize, state: &ChannelState) {
    let ring = &state.ring;
    unsafe {
        // Also not while the last transfer is outstanding: in buffer DMA mode the channel has
        // halted (CHENA is 0) before its interrupt is handled, and the handler serves the SOF
        // first.
        let hcchar = r.hcchar(ch).read();
        if *ring.halting.get() {
            if hcchar.chena() && !hcchar.chdis() && queue_space(r, ch) > 0 {
                // There was no room for the request to halt it.
                halt(r, ch);
            }
            return;
        }
        if hcchar.chena() || !(*state.rx_buffer.get()).is_null() {
            return;
        }
        let next = r.hfnum().read().frnum().wrapping_add(1) & FRAME_MASK;
        let expected = *ring.next_frame.get();
        let interval = *ring.interval.get();
        let target = if expected == NO_FRAME {
            next
        } else {
            service_frame(expected, next, interval)
        };
        if target != next {
            return; // A later SOF arms it.
        }

        let slots = *ring.slots.get();
        let head = ring.head.load(Ordering::Relaxed);
        // The DMA posts the requests itself.
        let dma = *ring.mode.get() == DMA_BUFFER;
        if (head + 1) % slots == ring.tail.load(Ordering::Acquire) || (!dma && queue_space(r, ch) == 0) {
            // Full, or no room to post the request: this interval is lost.
            *ring.gap.get() |= expected != NO_FRAME;
            return;
        }
        if expected != NO_FRAME && target != expected {
            *ring.gap.get() = true;
        }
        *ring.next_frame.get() = target.wrapping_add(interval) & FRAME_MASK;

        let size = *ring.transfer_size.get();
        let slot = (*ring.base.get()).add(head as usize * *ring.slot_size.get() as usize);
        *state.rx_buffer.get() = slot.add(SLOT_HEADER);
        *state.rx_count.get() = 0;
        *state.rx_capacity.get() = size as usize;
        r.hctsiz(ch).write(|w| {
            w.set_xfrsiz(size as u32);
            w.set_pktcnt(*ring.transactions.get() as u16);
            w.set_dpid(*ring.dpid.get());
        });
        if dma {
            // The slot is free, so whatever the cache holds of it is stale. Slots are whole
            // cache lines (see `OtgPipeReader::new`).
            dcache::invalidate(slot, *ring.slot_size.get() as usize);
            r.hcdma(ch)
                .write_value(crate::otg_v1::regs::Hcdma(slot.add(SLOT_HEADER) as u32));
        }
        r.hcchar(ch).modify(|w| {
            w.set_oddfrm(target & 1 == 1);
            w.set_chena(true);
            w.set_chdis(false);
        });
    }
}

/// Isochronous IN stream: handle the channel events of channel `ch`.
///
/// # Safety
/// Must be called from the interrupt handler, with the ring active.
unsafe fn ring_event(r: Otg, ch: usize, state: &ChannelState, events: u16) {
    let ring = &state.ring;
    unsafe {
        if events & EV_CHH != 0 {
            *ring.halting.get() = false;
        }
        let armed = !(*state.rx_buffer.get()).is_null();
        if armed && events & (EV_XFRC | EV_TXERR | EV_BBERR | EV_FRMOR | EV_DTERR) != 0 {
            // Set by the RX FIFO handling when the packet didn't fit.
            let overflow = state.result.fetch_and(!EV_OVERFLOW, Ordering::AcqRel) & EV_OVERFLOW != 0;
            if events & EV_XFRC != 0 && !overflow {
                let slot = (*state.rx_buffer.get()).sub(SLOT_HEADER);
                let gap = if core::mem::take(&mut *ring.gap.get()) {
                    SLOT_GAP
                } else {
                    0
                };
                (slot as *mut u32).write(*state.rx_count.get() as u32 | gap);
                let head = ring.head.load(Ordering::Relaxed);
                ring.head.store((head + 1) % *ring.slots.get(), Ordering::Release);
                state.waker.wake();
            } else {
                *ring.gap.get() = true;
            }
            *state.rx_buffer.get() = core::ptr::null_mut();
            *state.rx_capacity.get() = 0;
            // After an error the channel stays enabled until halted.
            // With no room to post the request, a later SOF halts it.
            if r.hcchar(ch).read().chena() {
                if queue_space(r, ch) > 0 {
                    halt(r, ch);
                }
                *ring.halting.get() = true;
                return;
            }
        }
        ring_arm(r, ch, state);
    }
}

/// Isochronous IN stream in DMA mode: handle the channel events of channel `ch`.
///
/// The channel interrupts once it has halted, at the end of each service interval, with the
/// status bits of how it went.
///
/// # Safety
/// Must be called from the interrupt handler, with the ring active.
unsafe fn ring_event_dma(r: Otg, ch: usize, state: &ChannelState, events: u16) {
    let ring = &state.ring;
    unsafe {
        let buffer = *state.rx_buffer.get();
        if events & EV_CHH == 0 {
            // After an AHB error, the channel stays enabled until halted.
            if events & EV_AHBERR != 0 && r.hcchar(ch).read().chena() {
                halt(r, ch);
            }
            return;
        }
        if buffer.is_null() {
            return;
        }
        if events & EV_XFRC != 0 {
            let size = *ring.transfer_size.get() as u32;
            let len = size.saturating_sub(r.hctsiz(ch).read().xfrsiz());
            let slot = buffer.sub(SLOT_HEADER);
            // Drop what the CPU may have fetched while the DMA wrote.
            dcache::invalidate(slot, *ring.slot_size.get() as usize);
            let gap = if core::mem::take(&mut *ring.gap.get()) {
                SLOT_GAP
            } else {
                0
            };
            (slot as *mut u32).write(len | gap);
            let head = ring.head.load(Ordering::Relaxed);
            ring.head.store((head + 1) % *ring.slots.get(), Ordering::Release);
            state.waker.wake();
        } else {
            // Transaction error, babble, frame overrun, data toggle or AHB error.
            *ring.gap.get() = true;
        }
        *state.rx_buffer.get() = core::ptr::null_mut();
        ring_arm(r, ch, state);
    }
}

/// Isochronous IN stream in descriptor DMA mode: batches of descriptors armed ahead of the core.
const DESC_STREAM_BATCHES: u16 = 2;

/// Isochronous IN stream in descriptor DMA mode: the descriptor of (micro)frame `frame`. The
/// core picks a descriptor by the frame number.
///
/// # Safety
/// The stream's descriptor list must be set up.
unsafe fn ring_desc(ring: &IsoRing, frame: u16) -> *mut u32 {
    unsafe {
        let idx = frame & (*ring.n_desc.get() - 1);
        (*ring.desc.get()).add(idx as usize * 2)
    }
}

/// Isochronous IN stream in descriptor DMA mode: arm descriptors until
/// [`DESC_STREAM_BATCHES`] batches are armed.
///
/// Each descriptor gets the next free slot, or the discard buffer while none is free. A batch is
/// whole cache lines of descriptors ahead of the one the core works on, so writing them back
/// doesn't overwrite what the core wrote.
///
/// # Safety
/// Must be called from the interrupt handler, or with interrupts disabled, with the ring set up.
unsafe fn ring_fill_desc(ring: &IsoRing) {
    unsafe {
        let step = *ring.interval.get();
        let batch = *ring.batch.get();
        let slots = *ring.slots.get();
        let slot_size = *ring.slot_size.get() as usize;
        let size = *ring.transfer_size.get() as u32;
        while *ring.armed.get() < batch * DESC_STREAM_BATCHES {
            let n = *ring.armed.get();
            let frame = (*ring.done_frame.get()).wrapping_add(n * step) & FRAME_MASK;
            let arm = *ring.arm.get();
            let buf = if (arm + 1) % slots != ring.tail.load(Ordering::Acquire) {
                *ring.arm.get() = (arm + 1) % slots;
                let slot = (*ring.base.get()).add(arm as usize * slot_size);
                // The slot is free, so whatever the cache holds of it is stale.
                dcache::invalidate(slot, slot_size);
                slot.add(SLOT_HEADER)
            } else {
                *ring.discard.get()
            };
            let ioc = if (frame / step) % batch == batch - 1 {
                DESC_IOC
            } else {
                0
            };
            let d = ring_desc(ring, frame);
            d.add(1).write_volatile(buf as u32);
            d.write_volatile(DESC_A | ioc | size);
            dcache::clean(d as *const u8, 8);
            *ring.armed.get() = n + 1;
        }
    }
}

/// Isochronous IN stream in descriptor DMA mode: hand the armed descriptors the core is done
/// with to the stream, oldest first. With `all`, the channel has halted, and every armed
/// descriptor goes, whether the core got to it or not.
///
/// A descriptor with a slot fills slot `head`: slots are armed in the order of the descriptors.
/// A slot that got nothing holds an empty packet flagged [`SLOT_GAP`].
///
/// Returns `false` if the core skipped an armed descriptor.
///
/// # Safety
/// Must be called from the interrupt handler, or with interrupts disabled, with the ring set up.
unsafe fn ring_retire_desc(r: Otg, state: &ChannelState, all: bool) -> bool {
    let ring = &state.ring;
    unsafe {
        let now = r.hfnum().read().frnum();
        let step = *ring.interval.get();
        let slots = *ring.slots.get();
        let slot_size = *ring.slot_size.get() as usize;
        let size = *ring.transfer_size.get() as u32;
        while *ring.armed.get() > 0 {
            let frame = *ring.done_frame.get();
            let d = ring_desc(ring, frame);
            dcache::invalidate(d as *const u8, 8);
            let status = d.read_volatile();
            let buf = d.add(1).read_volatile() as *mut u8;
            let done = status & DESC_A == 0;
            if !done && !all {
                // Still to come, or in the works: the core writes the descriptor back after the
                // (micro)frame.
                let behind = now.wrapping_sub(frame) & FRAME_MASK;
                if behind <= 1 || behind > FRAME_MASK / 2 {
                    break;
                }
                return false;
            }
            let good = done && status & DESC_STS_MASK == 0;
            if !good {
                *ring.gap.get() = true;
            }
            if buf != *ring.discard.get() {
                let head = ring.head.load(Ordering::Relaxed);
                let slot = (*ring.base.get()).add(head as usize * slot_size);
                let len = if good {
                    let len = size - (status & DESC_ISO_NBYTES_MASK).min(size);
                    // Drop what the CPU may have fetched of the packet while the DMA wrote. The
                    // rest of the slot isn't the packet's: arming the slot invalidated it all.
                    dcache::invalidate(slot, SLOT_HEADER + len as usize);
                    len
                } else {
                    0
                };
                let gap = if core::mem::take(&mut *ring.gap.get()) {
                    SLOT_GAP
                } else {
                    0
                };
                (slot as *mut u32).write(len | gap);
                ring.head.store((head + 1) % slots, Ordering::Release);
                state.waker.wake();
            } else {
                *ring.gap.get() = true;
            }
            *ring.done_frame.get() = frame.wrapping_add(step) & FRAME_MASK;
            *ring.armed.get() -= 1;
        }
        true
    }
}

/// Isochronous OUT stream in descriptor DMA mode: arm descriptors until
/// [`DESC_STREAM_BATCHES`] batches are armed.
///
/// Each descriptor sends the next queued packet, or an empty one while none is queued.
///
/// # Safety
/// Must be called from the interrupt handler, or with interrupts disabled, with the ring set up.
unsafe fn ring_fill_desc_out(ring: &IsoRing) {
    unsafe {
        let step = *ring.interval.get();
        let batch = *ring.batch.get();
        let slots = *ring.slots.get();
        let slot_size = *ring.slot_size.get() as usize;
        while *ring.armed.get() < batch * DESC_STREAM_BATCHES {
            let n = *ring.armed.get();
            let frame = (*ring.done_frame.get()).wrapping_add(n * step) & FRAME_MASK;
            let arm = *ring.arm.get();
            let (buf, len) = if arm != ring.head.load(Ordering::Acquire) {
                *ring.arm.get() = (arm + 1) % slots;
                let slot = (*ring.base.get()).add(arm as usize * slot_size);
                (slot.add(SLOT_HEADER), (slot as *const u32).read())
            } else {
                (*ring.discard.get(), 0)
            };
            let ioc = if (frame / step) % batch == batch - 1 {
                DESC_IOC
            } else {
                0
            };
            let d = ring_desc(ring, frame);
            d.add(1).write_volatile(buf as u32);
            d.write_volatile(DESC_A | ioc | len);
            dcache::clean(d as *const u8, 8);
            *ring.armed.get() = n + 1;
        }
    }
}

/// Isochronous OUT stream in descriptor DMA mode: free the slots of the armed descriptors the
/// core is done with, oldest first. With `all`, the channel has halted, and every armed
/// descriptor goes, sent or not.
///
/// Returns `false` if the core skipped an armed descriptor.
///
/// # Safety
/// Must be called from the interrupt handler, or with interrupts disabled, with the ring set up.
unsafe fn ring_retire_desc_out(r: Otg, state: &ChannelState, all: bool) -> bool {
    let ring = &state.ring;
    unsafe {
        let now = r.hfnum().read().frnum();
        let step = *ring.interval.get();
        let slots = *ring.slots.get();
        while *ring.armed.get() > 0 {
            let frame = *ring.done_frame.get();
            let d = ring_desc(ring, frame);
            dcache::invalidate(d as *const u8, 8);
            let status = d.read_volatile();
            let buf = d.add(1).read_volatile() as *mut u8;
            if status & DESC_A != 0 && !all {
                let behind = now.wrapping_sub(frame) & FRAME_MASK;
                if behind <= 1 || behind > FRAME_MASK / 2 {
                    break;
                }
                return false;
            }
            if buf != *ring.discard.get() {
                let tail = ring.tail.load(Ordering::Relaxed);
                ring.tail.store((tail + 1) % slots, Ordering::Release);
                state.waker.wake();
            }
            *ring.done_frame.get() = frame.wrapping_add(step) & FRAME_MASK;
            *ring.armed.get() -= 1;
        }
        true
    }
}

/// Isochronous IN stream in descriptor DMA mode: clear the descriptor list, arm the first
/// batches from a few (micro)frames ahead on, and enable the channel, which is halted.
///
/// # Safety
/// Must be called from the interrupt handler, or with interrupts disabled, with the ring set up
/// and its armed descriptors retired.
unsafe fn ring_start_desc(r: Otg, ch: usize, ring: &IsoRing) {
    unsafe {
        let n_desc = *ring.n_desc.get();
        let desc = *ring.desc.get();
        for i in 0..n_desc as usize * 2 {
            desc.add(i).write_volatile(0);
        }
        dcache::clean(desc as *const u8, n_desc as usize * 8);

        // Start at a batch boundary, a millisecond ahead at high speed: whole cache lines of
        // descriptors the core hasn't looked at yet.
        let high_speed = n_desc == DESC_LIST_HS;
        let step = *ring.interval.get() as u32;
        let unit = step * *ring.batch.get() as u32;
        let lead = if high_speed { 10 } else { 2 };
        let now = r.hfnum().read().frnum() as u32;
        *ring.done_frame.get() = ((now + lead).div_ceil(unit) * unit) as u16 & FRAME_MASK;
        *ring.armed.get() = 0;
        if *ring.out.get() {
            *ring.arm.get() = ring.tail.load(Ordering::Relaxed);
            ring_fill_desc_out(ring);
        } else {
            *ring.arm.get() = ring.head.load(Ordering::Relaxed);
            ring_fill_desc(ring);
        }

        r.hctsiz(ch).write(|w| {
            w.set_dpid(*ring.dpid.get());
            w.set_ntdl((n_desc - 1) as u8);
            w.set_schedinfo(schedule_info(step as u16, high_speed));
        });
        r.hcdma(ch).write_value(crate::otg_v1::regs::Hcdma(desc as u32));
        r.hcchar(ch).modify(|w| {
            w.set_chena(true);
            w.set_chdis(false);
        });
    }
}

/// Isochronous IN stream in descriptor DMA mode: handle the channel events of channel `ch`.
///
/// The last descriptor of each batch interrupts (XFRC): the handler hands the completed ones to
/// the stream, and arms the next batch. If the core skipped one, the list is out of step with
/// it: the handler halts the channel, and starts over once it has halted, as it does after the
/// core halted it because a descriptor wasn't ready (BNA). After any other halt (an AHB error,
/// a bus reset) the stream stops, and ends for its caller with [`PipeError::Disconnected`].
///
/// # Safety
/// Must be called from the interrupt handler, with the ring active.
unsafe fn ring_event_desc(r: Otg, ch: usize, state: &ChannelState, events: u16) {
    let ring = &state.ring;
    unsafe {
        let out = *ring.out.get();
        if events & EV_CHH != 0 {
            let ours = core::mem::take(&mut *ring.halting.get());
            if out {
                ring_retire_desc_out(r, state, true);
            } else {
                ring_retire_desc(r, state, true);
            }
            if events & EV_AHBERR == 0 && (ours || events & EV_BNA != 0) {
                ring_start_desc(r, ch, ring);
            } else {
                ring.active.store(false, Ordering::Release);
                state.result.fetch_or(events & EV_AHBERR, Ordering::Release);
                state.waker.wake();
            }
            return;
        }
        if *ring.halting.get() || events & EV_XFRC == 0 {
            return;
        }
        let in_step = if out {
            ring_retire_desc_out(r, state, false)
        } else {
            ring_retire_desc(r, state, false)
        };
        if in_step {
            if out {
                ring_fill_desc_out(ring);
            } else {
                ring_fill_desc(ring);
            }
        } else {
            *ring.halting.get() = true;
            r.hcchar(ch).modify(|w| {
                w.set_chena(true);
                w.set_chdis(true);
            });
        }
    }
}

/// The error of a stream that the interrupt handler stopped (see [`ring_event_desc`]):
/// [`PipeError::Disconnected`], which ends a stream.
fn stopped_error(state: &ChannelState) -> PipeError {
    if state.result.load(Ordering::Acquire) & EV_AHBERR != 0 {
        error!("otg-host: DMA AHB error, is the ring in memory the DMA can reach?");
    }
    PipeError::Disconnected
}

/// Isochronous IN stream in descriptor DMA mode: descriptors per batch, for a service interval
/// of `interval` (micro)frames: a batch spans 8 (micro)frames, 1 ms at high speed, and fills
/// at least a cache line of descriptors. The core interrupts once per batch, so a longer batch
/// means fewer interrupts, but more slots in flight.
fn desc_batch(interval: u16) -> u16 {
    (8 / interval.max(1)).max(1)
}

/// Descriptors of the list of a high-speed isochronous channel: one per microframe of 32
/// frames. Full-speed lists have one per frame of [`FRAME_LIST_LEN`] frames.
const DESC_LIST_HS: u16 = 256;

/// HCTSIZ.SCHED_INFO: the microframes of a frame a high-speed periodic channel is serviced in,
/// every `interval` microframes. Full-speed channels: all of them.
fn schedule_info(interval: u16, high_speed: bool) -> u8 {
    match interval {
        _ if !high_speed => 0xff,
        1 => 0xff,
        2 => 0x55,
        4 => 0x11,
        _ => 0x01,
    }
}

/// Descriptor DMA: add channel `ch` to, or remove it from, frame list entries: every `every`th
/// from `first` on.
///
/// # Safety
/// The frame list must be set up (descriptor DMA mode).
unsafe fn frame_list_update<M: SharedRawMutex>(
    state: &HostState<'_, M>,
    ch: usize,
    first: usize,
    every: usize,
    on: bool,
) {
    let list = state.fields.dma_base.load(Ordering::Relaxed) as *mut u32;
    let every = every.clamp(1, FRAME_LIST_LEN);
    state.mutex.lock(|| {
        let mut i = first % FRAME_LIST_LEN;
        loop {
            // SAFETY: the frame list has FRAME_LIST_LEN entries, and the lock serializes updates.
            unsafe {
                let e = list.add(i);
                let v = e.read_volatile();
                e.write_volatile(if on { v | 1 << ch } else { v & !(1 << ch) });
            }
            i += every;
            if i >= FRAME_LIST_LEN {
                break;
            }
        }
        dcache::clean(list as *const u8, FRAME_LIST_LEN * 4);
    });
}

/// Clear HPRT W1C interrupt bits without accidentally clearing pena.
fn hprt_clear_interrupts(r: Otg) {
    // Read current value, then write back with W1C status bits set and pena cleared
    // to avoid accidentally disabling the port.
    r.hprt().modify(|w| {
        // Clear the W1C status bits
        let pcdet = w.pcdet();
        let penchng = w.penchng();
        let pocchng = w.pocchng();

        // First, clear all W1C bits to 0 (don't accidentally clear them)
        w.set_pcdet(false);
        w.set_penchng(false);
        w.set_pocchng(false);
        w.set_pena(false); // NEVER write 1 to pena (it would disable the port)

        // Now set only the ones that were actually set (to clear them)
        w.set_pcdet(pcdet);
        w.set_penchng(penchng);
        w.set_pocchng(pocchng);
    });
}

/// Read HPRT for modification, masking W1C bits to prevent accidental clears.
fn hprt_read_safe(r: Otg) -> u32 {
    let val = r.hprt().read().0;
    // Mask out W1C bits: pcdet(1), penchng(3), pena(2), pocchng(5)
    val & !(0x2E)
}

/// USB OTG Host Driver.
pub struct OtgHost<'d, M = CriticalSectionRawMutex>
where
    M: SharedRawMutex,
{
    instance: OtgHostInstance<'d, M>,
    inited: bool,
}

impl<'d, M> OtgHost<'d, M>
where
    M: SharedRawMutex,
{
    /// Create a new OTG host driver. The CPU moves the data through the core's FIFOs.
    pub fn new(instance: OtgHostInstance<'d, M>) -> Self {
        let fields = &instance.state.fields;
        fields.dma_base.store(core::ptr::null_mut(), Ordering::Relaxed);
        fields.dma_region_size.store(0, Ordering::Relaxed);
        fields.dma_mode.store(DMA_NONE, Ordering::Relaxed);
        Self {
            instance,
            inited: false,
        }
    }

    /// Move the data by DMA, if the core has an internal DMA (high-speed cores usually do):
    /// in scatter/gather (descriptor) DMA mode where the core supports it, else in buffer DMA
    /// mode. Without a DMA, and if `buffer` is too small, the CPU moves the data as without this.
    ///
    /// `buffer` holds the frame list of the periodic schedule (512 bytes), and one region per
    /// host channel, of the rest divided evenly and in multiples of 512 bytes. A region holds
    /// the channel's DMA descriptor (32 bytes), and the bounce buffer the DMA reads from and
    /// writes to for every transfer but isochronous IN streams, which it receives into the
    /// stream's ring directly. The bounce buffer must hold the max packet size of the channel's
    /// pipe: 512 bytes for high-speed bulk pipes, up to 1024 for high-speed interrupt pipes, so
    /// regions of 512 bytes serve control and full-speed pipes, and 1 KB regions the others.
    /// Longer transfers go through the bounce buffer in steps.
    ///
    /// The regions are aligned to 512 bytes, so the bytes of `buffer` before a 512-byte boundary
    /// go unused: align it, with `#[repr(align(512))]` on a wrapper struct, for example.
    ///
    /// `buffer`, and the rings of isochronous IN streams, must be in memory the core's DMA can
    /// reach: not in the DTCM of an STM32H7, for example. On Cortex-M cores with a data cache,
    /// the driver cleans and invalidates the cache lines of the memory it hands to the DMA.
    ///
    /// In descriptor DMA mode, isochronous pipes only stream ([`UsbPipe::into_reader`],
    /// [`UsbPipe::into_writer`]): their `request_in` and `request_out` return
    /// [`PipeError::Unsupported`].
    ///
    /// # Panics
    /// If the host has already started (the core only takes DMA mode before its first transfer).
    pub fn with_dma(self, buffer: &'d mut [u8]) -> Self {
        assert!(!self.inited, "otg-host: DMA must be set up before the host starts");
        let channels = self.instance.state.channels.len().max(1);
        let skip = buffer.as_ptr().align_offset(DMA_REGION_ALIGN).min(buffer.len());
        let buffer = &mut buffer[skip..];
        let size = (buffer.len().saturating_sub(DMA_REGION_ALIGN) / channels) & !(DMA_REGION_ALIGN - 1);
        let fields = &self.instance.state.fields;
        fields.dma_base.store(buffer.as_mut_ptr(), Ordering::Relaxed);
        fields.dma_region_size.store(size, Ordering::Relaxed);
        self
    }

    /// Waits until a connection has been stable for 100 ms (USB 2.0 §7.1.7.3, TATTDB).
    ///
    /// A device can bounce on the contacts as it is plugged in, and the host must not reset the port
    /// before that settles. Any connect or disconnect event during the 100 ms restarts the wait.
    ///
    /// Returns `false` if the device is gone at the end of it.
    async fn wait_connection_stable(&mut self) -> bool {
        const T_ATTDB_MS: u64 = 100;
        let state = &self.instance.state;
        loop {
            embassy_time::Timer::after_millis(T_ATTDB_MS).await;

            let events = state
                .fields
                .port_event
                .fetch_and(!(PORT_EVENT_CONNECTED | PORT_EVENT_DISCONNECTED), Ordering::AcqRel);
            let settled = events & (PORT_EVENT_CONNECTED | PORT_EVENT_DISCONNECTED) == 0;

            if self.instance.regs.hprt().read().pcsts() {
                if settled {
                    return true;
                }
                // The line changed, so the 100 ms starts over.
                continue;
            }

            // The device is gone. This function consumed the port event above, so hand the
            // disconnect back: `wait_for_device_event` is what wakes the channels with
            // `EV_DISCONNECT`, and it has to see this to wake a transfer that was in flight.
            // Swallowing it here would leave that transfer waiting for some later disconnect.
            state
                .fields
                .port_event
                .fetch_or(PORT_EVENT_DISCONNECTED, Ordering::Release);
            state.fields.port_waker.wake();
            return false;
        }
    }

    async fn configure_as_host(&self) {
        let r = self.instance.regs;
        let phy_type = self.instance.phy_type;

        // Wait for AHB bus to be idle before configuring registers.
        while !r.grstctl().read().ahbidl() {}

        // Configure GCCFG for host mode based on core version.
        // The register layout varies across DWC2 revisions; use CID to select.
        let core_id = r.cid().read().0;
        match core_id {
            0x0000_1000 | 0x0000_1100 | 0x0000_1200 => {
                // v1 cores (STM32F2/F4): power up internal transceiver, disable VBUS sensing.
                r.gccfg_v1().modify(|w| {
                    w.set_pwrdwn(phy_type.internal());
                    w.set_novbussens(true);
                    w.set_vbusasen(false);
                    w.set_vbusbsen(false);
                });
            }
            0x0000_2000 | 0x0000_2100 | 0x0000_2300 | 0x0000_3000 | 0x0000_3100 => {
                // v2/v3 cores (STM32F446/H7): power up PHY, disable VBUS detection.
                r.gccfg_v2().modify(|w| {
                    w.set_pwrdwn(phy_type.internal() && !phy_type.high_speed());
                    w.set_phyhsen(phy_type.internal() && phy_type.high_speed());
                    w.set_vbden(false);
                });
            }
            0x0000_5000 | 0x0000_6100 => {
                // v5 cores (STM32U5/WBA): enable host pull-downs, clear VBUS override.
                r.gccfg_v3().modify(|w| {
                    w.set_forcehostpd(true);
                    w.set_vbvaloval(false);
                    w.set_vbvaloven(false);
                });
            }
            _ => {} // Unknown core; rely on HAL-layer configuration.
        }

        r.gusbcfg().modify(|w| {
            // Force host mode
            w.set_fhmod(true);
            w.set_fdmod(false);
            // Enable internal full-speed PHY
            w.set_physel(phy_type.internal() && !phy_type.high_speed());
        });

        // Wait for host mode to take effect. The RM says at least 25ms, but it can take
        // longer (~63ms measured on STM32F429 OTG_HS). Host registers must not be accessed
        // before this, writes to them are lost.
        while !r.gintsts().read().cmod() {
            embassy_time::Timer::after_millis(1).await;
        }
    }

    fn init_host(&self) {
        let r = self.instance.regs;
        let fields = &self.instance.state.fields;

        // DMA needs an internal DMA, and a region per channel. The mode is chosen here, once:
        // the core only takes GAHBCFG.DMAEN and HCFG.DESCDMA before its channels have been used.
        let region_size = fields.dma_region_size.load(Ordering::Relaxed);
        let has_dma = (r.hwcfg2().read().0 >> 3) & 0b11 == GHWCFG2_OTG_ARCH_INTERNAL_DMA;
        let mode = if fields.dma_base.load(Ordering::Relaxed).is_null() || !has_dma {
            DMA_NONE
        } else if region_size < DMA_REGION_ALIGN {
            warn!(
                "otg-host: DMA buffer needs 512 B, and 512 B for each of {} channels, from a 512-byte boundary on: slave mode",
                self.instance.state.channels.len()
            );
            DMA_NONE
        } else if r.hwcfg4().read().0 & GHWCFG4_DESC_DMA != 0 {
            DMA_DESC
        } else {
            DMA_BUFFER
        };
        fields.dma_mode.store(mode, Ordering::Relaxed);
        let dma = mode != DMA_NONE;
        debug!(
            "otg-host: {} mode",
            match mode {
                DMA_DESC => "descriptor DMA",
                DMA_BUFFER => "buffer DMA",
                _ => "slave",
            }
        );

        // Ensure PHY clock is running (clear any power/clock gating).
        r.pcgcctl().write_value(Default::default());

        // Configure HCFG: set PHY clock.
        // fslspcs=0: 30/60 MHz (HS PHY); fslspcs=1: 48 MHz (FS PHY).
        r.hcfg().modify(|w| {
            w.set_fslspcs(if self.instance.phy_type.high_speed() { 0 } else { 1 });
        });

        if mode == DMA_DESC {
            // An empty periodic schedule: channels add themselves to the frame list while they
            // have periodic transfers.
            let list = fields.dma_base.load(Ordering::Relaxed) as *mut u32;
            for i in 0..FRAME_LIST_LEN {
                // SAFETY: the frame list is the start of the DMA memory, which the host owns.
                unsafe { list.add(i).write_volatile(0) };
            }
            dcache::clean(list as *const u8, FRAME_LIST_LEN * 4);
            r.hflbaddr().write(|w| w.set_hflbaddr(list as u32));
            r.hcfg().modify(|w| {
                w.set_descdma(true);
                w.set_frlistlen(vals::FrameListLen::LEN64);
                w.set_perschedena(true);
            });
        }

        // Configure FIFO sizes for host mode. Each TX FIFO gets a quarter of the FIFO RAM, at most
        // one high-speed bulk packet (512 bytes) for the non-periodic one and one 1024-byte
        // packet for the periodic one; the RX FIFO gets the rest.
        //
        // In DMA mode, the core keeps its per-channel DMA state at the end of the FIFO RAM, from
        // GDFIFOCFG.EPINFOBASE on. Isochronous IN of 3 × 1024 bytes per microframe then needs an
        // RX FIFO of about 700 words: with less, the core silently drops the start of some
        // microframes' data (seen on STM32N6, with 952 words left for the FIFOs, at 696 words
        // and not at 668). So the periodic TX FIFO only holds 512-byte packets in DMA mode.
        // Cores before 2.91a don't have GDFIFOCFG: it reads 0.
        let epinfo_base = (r.gdfifocfg().read() >> 16) as u16;
        let total = if dma && epinfo_base != 0 {
            epinfo_base.min(self.instance.fifo_depth_words)
        } else {
            self.instance.fifo_depth_words
        };
        let nptx_size = (total / 4).min(128);
        let ptx_size = (total / 4).min(if dma { 128 } else { 256 });
        let rx_size = total - nptx_size - ptx_size;
        fields.nptx_fifo_words.store(nptx_size, Ordering::Relaxed);
        fields.ptx_fifo_words.store(ptx_size, Ordering::Relaxed);

        self.instance.state.mutex.lock(|| {
            r.grxfsiz().modify(|w| w.set_rxfd(rx_size));

            // Non-periodic TX FIFO (used for control and bulk OUT)
            r.hnptxfsiz().write(|w| {
                w.set_sa(rx_size);
                w.set_fd(nptx_size);
            });

            // Periodic TX FIFO (used for interrupt and isochronous)
            r.hptxfsiz().write(|w| {
                w.set_sa(rx_size + nptx_size);
                w.set_fd(ptx_size);
            });

            // Flush all FIFOs
            r.grstctl().write(|w| {
                w.set_rxfflsh(true);
                w.set_txfflsh(true);
                w.set_txfnum(0x10); // Flush all TX FIFOs
            });
        });

        // Wait for flush to complete
        while {
            let x = r.grstctl().read();
            x.rxfflsh() || x.txfflsh()
        } {}

        // Power the port
        let safe_val = hprt_read_safe(r);
        r.hprt().write(|w| {
            w.0 = safe_val;
            w.set_ppwr(true);
        });

        // Clear all pending interrupts
        r.gintsts().write_value(crate::otg_v1::regs::Gintsts(0xFFFF_FFFF));

        // Enable host-mode interrupts
        r.gintmsk().write(|w| {
            w.set_prtim(true); // Port interrupt
            w.set_hcim(true); // Host channel interrupt
            w.set_discint(true); // Disconnect interrupt
            w.set_rxflvlm(!dma); // RX FIFO non-empty; the DMA empties it in DMA mode
            // SOF: unmasked while a periodic transfer needs it (see `enable_sof`).
        });

        // Enable global interrupt
        r.gahbcfg().write(|w| {
            w.set_gint(true);
            if dma {
                w.set_hbstlen(HBSTLEN_INCR4);
                w.set_dmaen(true);
            }
        });
    }
}

/// Pipe allocator handle for [`OtgHost`].
///
/// Obtained from [`UsbHostController::allocator`]. Holds only handles to the
/// controller's `'d`-borrowed state, so it can be freely cloned and retained by
/// class drivers independently of the controller's `&mut` borrow.
pub struct OtgHostAllocator<'d, M = CriticalSectionRawMutex>
where
    M: SharedRawMutex,
{
    regs: Otg,
    state: HostState<'d, M>,
}

impl<'d, M> Clone for OtgHostAllocator<'d, M>
where
    M: SharedRawMutex,
{
    fn clone(&self) -> Self {
        Self {
            regs: self.regs,
            state: self.state.clone(),
        }
    }
}

impl<'d, M> UsbHostAllocator<'d> for OtgHostAllocator<'d, M>
where
    M: SharedRawMutex + 'd,
{
    type Pipe<T: pipe::Type, D: pipe::Direction> = Channel<'d, T, D, M>;

    fn device_removed(&self, addrs: AddressSet) {
        for addr in addrs {
            self.state.fields.device_generation[addr as usize].fetch_add(1, Ordering::AcqRel);
        }
        for ch in self.state.channels {
            if ch.allocated.load(Ordering::Acquire) {
                ch.waker.wake();
            }
        }
    }

    fn alloc_pipe<T: pipe::Type, D: pipe::Direction>(
        &self,
        addr: u8,
        endpoint: &EndpointInfo,
        split: Option<SplitInfo>,
    ) -> Result<Self::Pipe<T, D>, HostError> {
        // High-bandwidth endpoints: the channel's multi count does the extra transactions, but the
        // OUT direction would have to queue several packets per microframe in the TX FIFO.
        if endpoint.additional_transactions != 0 && !(T::ep_type() == EndpointType::Isochronous && D::is_in()) {
            return Err(HostError::Other(
                "high-speed additional transactions only supported for isochronous IN",
            ));
        }

        let ep_number = endpoint.addr.index() as u8;
        let max_packet_size = endpoint.max_packet_size;

        // An OUT packet must fit in its TX FIFO: the core sends it from there in one piece.
        if !D::is_in() && T::ep_type() != EndpointType::Control {
            let fifo = if matches!(T::ep_type(), EndpointType::Interrupt | EndpointType::Isochronous) {
                &self.state.fields.ptx_fifo_words
            } else {
                &self.state.fields.nptx_fifo_words
            };
            let words = fifo.load(Ordering::Relaxed) as usize;
            if words != 0 && max_packet_size as usize > words * 4 {
                return Err(HostError::Other("max packet size larger than the TX FIFO"));
            }
        }

        // DMA mode: every packet goes through the channel's bounce buffer, but those of
        // isochronous streams that have them in their ring: IN pipes, and in descriptor DMA mode
        // OUT pipes too. A single isochronous IN transfer fails if its packet doesn't fit.
        let dma_mode = self.state.fields.dma_mode.load(Ordering::Relaxed);
        if dma_mode != DMA_NONE
            && !(T::ep_type() == EndpointType::Isochronous && (D::is_in() || dma_mode == DMA_DESC))
            && max_packet_size as usize
                > self
                    .state
                    .fields
                    .dma_region_size
                    .load(Ordering::Relaxed)
                    .saturating_sub(DMA_BOUNCE_OFFSET)
        {
            return Err(HostError::Other(
                "max packet size larger than the DMA buffer per channel",
            ));
        }

        // Read root-port speed from port_speed atomic (stored by ISR)
        let speed_code = self.state.fields.port_speed.load(Ordering::Acquire);

        let is_low_speed = match split {
            // Behind a hub the root port reports the *hub's* speed, so the
            // target device's speed has to come from the split metadata.
            Some(_) if speed_code == 2 => {
                // A high-speed root port reaches LS/FS devices only through
                // real split transactions (HCSPLT plus start/complete-split
                // scheduling), which this driver does not implement. Fail
                // loudly instead of emitting tokens the device can't see.
                return Err(HostError::Other("high-speed split transactions not supported"));
            }
            Some(split) => split.device_speed() == SplitSpeed::Low,
            None => speed_code == 1,
        };

        // In microframes at high speed, like the frame number the core counts: frames otherwise.
        let interval = if speed_code == 2 {
            endpoint.interval.microframes()
        } else {
            endpoint.interval.frames()
        };

        let max_ch = self.state.channels.len();
        // Find a free channel using atomic CAS
        for i in 0..max_ch {
            if self.state.channels[i]
                .allocated
                .compare_exchange(false, true, Ordering::AcqRel, Ordering::Relaxed)
                .is_ok()
            {
                self.state.channels[i].result.store(0, Ordering::Release);

                return Ok(Channel {
                    regs: self.regs,
                    state: self.state.clone(),
                    index: i,
                    device_address: addr,
                    device_generation: self.state.fields.device_generation[addr as usize].load(Ordering::Acquire),
                    ep_number,
                    max_packet_size,
                    transactions: 1 + endpoint.additional_transactions.min(2),
                    interval_frames: interval.clamp(1, FRAME_MASK as u32 / 2) as u16,
                    next_frame: None,
                    is_low_speed,
                    data_toggle: false,
                    toggle_lost: false,
                    timeout: TimeoutConfig::default(),
                    phantom: PhantomData,
                });
            }
        }

        Err(HostError::OutOfPipes)
    }
}

impl<'d, M> UsbHostController<'d> for OtgHost<'d, M>
where
    M: SharedRawMutex + 'd,
{
    type Allocator = OtgHostAllocator<'d, M>;

    fn allocator(&self) -> Self::Allocator {
        OtgHostAllocator {
            regs: self.instance.regs,
            state: self.instance.state.clone(),
        }
    }

    async fn wait_for_device_event(&mut self) -> DeviceEvent {
        // Lazily initialize the host hardware on first call.
        if !self.inited {
            self.configure_as_host().await;
            self.init_host();
            self.inited = true;
        }

        loop {
            // Wait for CONNECTED or DISCONNECTED event.
            let event = poll_fn(|cx| {
                let state = &self.instance.state;
                state.fields.port_waker.register(cx.waker());

                let ev = state.fields.port_event.load(Ordering::Acquire);
                if ev & PORT_EVENT_OVERCURRENT != 0 {
                    state
                        .fields
                        .port_event
                        .fetch_and(!PORT_EVENT_OVERCURRENT, Ordering::AcqRel);
                    return Poll::Ready(PORT_EVENT_OVERCURRENT);
                }

                if ev & PORT_EVENT_DISCONNECTED != 0 {
                    state
                        .fields
                        .port_event
                        .fetch_and(!PORT_EVENT_DISCONNECTED, Ordering::AcqRel);
                    // Wake all channels to signal disconnection
                    for ch in state.channels {
                        if ch.allocated.load(Ordering::Relaxed) {
                            ch.result.fetch_or(EV_DISCONNECT, Ordering::Release);
                            ch.waker.wake();
                        }
                    }

                    return Poll::Ready(PORT_EVENT_DISCONNECTED);
                }
                if ev & PORT_EVENT_CONNECTED != 0 {
                    state
                        .fields
                        .port_event
                        .fetch_and(!PORT_EVENT_CONNECTED, Ordering::AcqRel);
                    return Poll::Ready(PORT_EVENT_CONNECTED);
                }
                Poll::Pending
            })
            .await;

            if event == PORT_EVENT_DISCONNECTED {
                return DeviceEvent::Disconnected;
            }

            // Connected: let the connection settle, then perform bus reset.
            if !self.wait_connection_stable().await {
                continue;
            }
            self.bus_reset().await;

            // Now wait for ENABLED or DISCONNECTED.
            let enabled_event = poll_fn(|cx| {
                let state = &self.instance.state;
                state.fields.port_waker.register(cx.waker());

                let ev = state.fields.port_event.load(Ordering::Acquire);
                if ev & PORT_EVENT_OVERCURRENT != 0 {
                    state
                        .fields
                        .port_event
                        .fetch_and(!PORT_EVENT_OVERCURRENT, Ordering::AcqRel);
                    return Poll::Ready(PORT_EVENT_OVERCURRENT);
                }
                if ev & PORT_EVENT_DISCONNECTED != 0 {
                    state
                        .fields
                        .port_event
                        .fetch_and(!PORT_EVENT_DISCONNECTED, Ordering::AcqRel);
                    for ch in state.channels {
                        if ch.allocated.load(Ordering::Relaxed) {
                            ch.result.fetch_or(EV_DISCONNECT, Ordering::Release);
                            ch.waker.wake();
                        }
                    }
                    return Poll::Ready(PORT_EVENT_DISCONNECTED);
                }
                if ev & PORT_EVENT_ENABLED != 0 {
                    state.fields.port_event.fetch_and(!PORT_EVENT_ENABLED, Ordering::AcqRel);
                    return Poll::Ready(PORT_EVENT_ENABLED);
                }
                Poll::Pending
            })
            .await;

            match enabled_event {
                PORT_EVENT_ENABLED => {
                    let speed_code = self.instance.state.fields.port_speed.load(Ordering::Acquire);
                    let speed = match speed_code {
                        0 => Speed::Full,
                        1 => Speed::Low,
                        2 => Speed::High,
                        _ => Speed::Full,
                    };

                    // Program the frame interval for the detected device speed.
                    // The PHY clock rate determines the HFIR value. A frame lasts FRIVL + 1
                    // PHY clocks, so 1 ms is:
                    //   HS PHY, 8-bit UTMI+ or ULPI: 60 MHz → HFIR = 59999 for FS, 7499 for HS
                    //   HS PHY, 16-bit UTMI+:        30 MHz → HFIR = 29999 for FS, 3749 for HS
                    //   Internal FS PHY:             48 MHz → HFIR = 47999 for FS
                    let r = self.instance.regs;
                    let phy_type = self.instance.phy_type;
                    let clocks_per_ms = if !phy_type.high_speed() {
                        48_000
                    } else if r.gusbcfg().read().phyif() {
                        30_000
                    } else {
                        60_000
                    };
                    let frame = match speed {
                        // A microframe of 125 us.
                        Speed::High => clocks_per_ms / 8,
                        // Both FS and LS use 1 ms frame intervals.
                        _ => clocks_per_ms,
                    };
                    r.hfir().write(|w| w.set_frivl(frame - 1));

                    return DeviceEvent::Connected(speed);
                }
                PORT_EVENT_OVERCURRENT => {
                    return DeviceEvent::Overcurrent;
                }

                _ => {
                    // Disconnected while waiting for enable; loop and wait again.
                    return DeviceEvent::Disconnected;
                }
            }
        }
    }

    async fn bus_reset(&mut self) {
        let r = self.instance.regs;
        let ch_count = self.instance.state.channels.len();

        // Halt any still-active hardware channels left over from a
        // previous session (e.g. interrupt endpoints that were polling
        // when the device disconnected). Their streams end.
        for ch in 0..ch_count {
            critical_section::with(|_| {
                let state = &self.instance.state.channels[ch];
                if state.ring.active.swap(false, Ordering::AcqRel) {
                    // SAFETY: the interrupt handler can't run.
                    unsafe { *state.rx_buffer.get() = core::ptr::null_mut() };
                    state.waker.wake();
                }
                if r.hcchar(ch).read().chena() {
                    halt(r, ch);
                }
            });
        }

        // Brief wait for channel halts to take effect.
        embassy_time::Timer::after_millis(2).await;

        // Clear all channel interrupts and mask them.
        for ch in 0..ch_count {
            r.hcint(ch).write_value(crate::otg_v1::regs::Hcint(0xFFFF_FFFF));
        }
        r.haintmsk().write(|w| w.set_haintm(0));

        // Flush RX and TX FIFOs to discard any stale data from the
        // previous device session.
        r.grstctl().write(|w| {
            w.set_rxfflsh(true);
            w.set_txfflsh(true);
            w.set_txfnum(0x10); // all TX FIFOs
        });
        while {
            let x = r.grstctl().read();
            x.rxfflsh() || x.txfflsh()
        } {}

        // Assert reset on the port.
        let safe_val = hprt_read_safe(r);
        r.hprt().write(|w| {
            w.0 = safe_val;
            w.set_prst(true);
            w.set_ppwr(true);
        });

        // USB spec requires reset to be held for at least 10ms; use 50ms to be safe.
        embassy_time::Timer::after_millis(50).await;

        // De-assert reset.
        let safe_val = hprt_read_safe(r);
        r.hprt().write(|w| {
            w.0 = safe_val;
            w.set_prst(false);
            w.set_ppwr(true);
        });

        // Wait for the device to recover after reset de-assertion.
        embassy_time::Timer::after_millis(20).await;
    }
}

/// A USB host channel for performing transfers.
///
/// The channel is automatically released when dropped.
pub struct Channel<'d, T, D, M = CriticalSectionRawMutex>
where
    T: pipe::Type,
    D: pipe::Direction,
    M: SharedRawMutex,
{
    regs: Otg,
    state: HostState<'d, M>,
    index: usize,
    device_address: u8,
    device_generation: u8,
    ep_number: u8,
    max_packet_size: u16,
    /// Transactions per (micro)frame: 2 or 3 for high-bandwidth isochronous IN, else 1.
    transactions: u8,
    /// Periodic pipes: the service interval, in microframes at high speed, else in frames.
    interval_frames: u16,
    /// Isochronous pipes: the frame of the next service interval.
    next_frame: Option<u16>,
    is_low_speed: bool,
    data_toggle: bool,
    /// A transfer was dropped after it started, so `data_toggle` may be stale: the hardware
    /// has the right one.
    toggle_lost: bool,
    /// Control pipes: how long a transfer may take.
    timeout: TimeoutConfig,
    phantom: PhantomData<(T, D)>,
}

/// Stops a channel whose transfer is dropped before it's done.
///
/// Otherwise the channel keeps polling the device, and takes (and loses) the data the device
/// sends for the next transfer, and the interrupt handler keeps writing to the dropped buffer.
struct AbortGuard<'a> {
    regs: Otg,
    index: usize,
    state: &'a ChannelState,
    armed: bool,
}

impl AbortGuard<'_> {
    fn disarm(mut self) {
        self.armed = false;
    }
}

impl Drop for AbortGuard<'_> {
    fn drop(&mut self) {
        if !self.armed {
            return;
        }
        // The interrupt handler can't run in between, so it sees either the buffer or none.
        unsafe {
            *self.state.rx_buffer.get() = core::ptr::null_mut();
            *self.state.rx_capacity.get() = 0;
            *self.state.rx_count.get() = 0;
        }
        let r = self.regs;
        if r.hcchar(self.index).read().chena() {
            r.hcchar(self.index).modify(|w| {
                w.set_chena(true);
                w.set_chdis(true);
            });
        }
    }
}

// SAFETY: Channel only accesses its own state in the shared HostState. It holds a handle to the
// shared lock, so the handle must be `Send`.
unsafe impl<T, D, M> Send for Channel<'_, T, D, M>
where
    T: pipe::Type,
    D: pipe::Direction,
    M: SharedRawMutex + Send,
{
}

impl<T, D, M> Drop for Channel<'_, T, D, M>
where
    T: pipe::Type,
    D: pipe::Direction,
    M: SharedRawMutex,
{
    fn drop(&mut self) {
        let r = self.regs;
        let ch = self.index;

        // Request the hardware to halt this channel. We can't wait for
        // completion (Drop is synchronous), but the halt ensures the
        // controller stops issuing tokens for this endpoint. Any
        // resulting CHH interrupt is harmless — we mask it below.
        let hcchar = r.hcchar(ch).read();
        if hcchar.chena() {
            r.hcchar(ch).modify(|w| {
                w.set_chena(true);
                w.set_chdis(true);
            });
        }

        // Take it off the periodic schedule.
        if self.state.fields.dma_mode.load(Ordering::Relaxed) == DMA_DESC
            && matches!(T::ep_type(), EndpointType::Interrupt | EndpointType::Isochronous)
        {
            // SAFETY: descriptor DMA mode has a frame list.
            unsafe { frame_list_update(&self.state, ch, 0, 1, false) };
        }

        // Mask this channel's interrupt so the ISR won't deliver stale
        // results to whatever gets allocated at this index next.
        self.state.mutex.lock(|| {
            r.haintmsk().modify(|w| {
                w.set_haintm(w.haintm() & !(1 << ch));
            });
        });

        // Clear any pending channel interrupts.
        r.hcint(ch).write_value(crate::otg_v1::regs::Hcint(0xFFFF_FFFF));

        self.state.channels[ch].result.store(0, Ordering::Release);
        self.state.channels[ch].allocated.store(false, Ordering::Release);
    }
}

impl<'d, T, D, M> Channel<'d, T, D, M>
where
    T: pipe::Type,
    D: pipe::Direction,
    M: SharedRawMutex,
{
    /// Bytes an isochronous IN pipe receives per service interval at most.
    fn iso_transfer_size(&self) -> u16 {
        self.max_packet_size * self.transactions as u16
    }

    /// Data PID of the first isochronous packet in a (micro)frame: a high-bandwidth endpoint sends
    /// DATA2, DATA1, DATA0 for 3 packets and DATA1, DATA0 for 2 (USB 2.0 §5.9.2). Full-speed and
    /// other isochronous packets are DATA0.
    fn iso_dpid(&self) -> u8 {
        match self.transactions {
            3 => vals::Dpid::DATA2,
            2 => vals::Dpid::DATA1,
            _ => vals::Dpid::DATA0,
        }
        .to_bits()
    }

    /// How the core moves the data: [`DMA_NONE`], [`DMA_BUFFER`] or [`DMA_DESC`].
    fn dma_mode(&self) -> u8 {
        self.state.fields.dma_mode.load(Ordering::Relaxed)
    }

    /// The core moves the data by DMA.
    fn dma(&self) -> bool {
        self.dma_mode() != DMA_NONE
    }

    /// The device is a high-speed device. The driver reaches devices at the speed of the root
    /// port only.
    fn high_speed(&self) -> bool {
        self.state.fields.port_speed.load(Ordering::Relaxed) == 2
    }

    /// DMA mode: this channel's region of the DMA memory.
    fn dma_region(&self) -> *mut u8 {
        let fields = &self.state.fields;
        let size = fields.dma_region_size.load(Ordering::Relaxed);
        let base = fields.dma_base.load(Ordering::Relaxed);
        base.wrapping_add(DMA_REGION_ALIGN + self.index * size)
    }

    /// DMA mode: this channel's bounce buffer, and its size.
    fn bounce(&self) -> (*mut u8, usize) {
        let size = self.state.fields.dma_region_size.load(Ordering::Relaxed);
        (
            self.dma_region().wrapping_add(DMA_BOUNCE_OFFSET),
            size.saturating_sub(DMA_BOUNCE_OFFSET),
        )
    }

    fn set_dma_address(&self, addr: *const u8) {
        self.regs
            .hcdma(self.index)
            .write_value(crate::otg_v1::regs::Hcdma(addr as u32));
    }

    fn abort_guard(&self) -> AbortGuard<'d> {
        let channels: &'d [ChannelState] = self.state.channels;
        AbortGuard {
            regs: self.regs,
            index: self.index,
            state: &channels[self.index],
            armed: true,
        }
    }

    /// The data PID for the next bulk or interrupt transaction.
    ///
    /// After a dropped transfer, it's what the hardware got to: the device may have acknowledged
    /// some of its packets.
    async fn next_dpid(&mut self) -> Result<u8, PipeError> {
        if T::ep_type() == EndpointType::Isochronous {
            return Ok(self.iso_dpid());
        }
        if self.toggle_lost {
            self.halt_channel().await?;
            self.data_toggle = self.regs.hctsiz(self.index).read().dpid() == vals::Dpid::DATA1.to_bits();
            self.toggle_lost = false;
        }
        Ok(if self.data_toggle {
            vals::Dpid::DATA1
        } else {
            vals::Dpid::DATA0
        }
        .to_bits())
    }

    /// In descriptor DMA mode, the core takes an isochronous channel's descriptor from a list
    /// indexed by the (micro)frame, a frame ahead: a single transfer would need a list of its
    /// own. Only the streams of [`UsbPipe::into_reader`] and [`UsbPipe::into_writer`] have one.
    fn check_single_iso(&self) -> Result<(), PipeError> {
        if T::ep_type() == EndpointType::Isochronous && self.dma_mode() == DMA_DESC {
            return Err(PipeError::Unsupported);
        }
        Ok(())
    }

    /// Isochronous pipes: waits until the frame before the next service interval, so a
    /// transaction set up now goes out in it.
    ///
    /// A transaction goes out in every `2^(bInterval-1)` frames (USB 2.0 §5.6.4), not in the
    /// frames in between. If the caller is late, the transaction goes out in the next service
    /// interval, keeping their phase.
    ///
    /// Fails if the device is gone, as there may be no more frames then.
    async fn wait_service_interval(&mut self) -> Result<(), PipeError> {
        let r = self.regs;
        let interval = self.interval_frames;
        let mut target = self.next_frame;
        let res = poll_fn(|cx| {
            let ch_state = &self.state.channels[self.index];
            ch_state.waker.register(cx.waker());
            if self.is_removed() || ch_state.result.load(Ordering::Acquire) & EV_DISCONNECT != 0 {
                ch_state.wait_sof.store(false, Ordering::Release);
                return Poll::Ready(Err(PipeError::Disconnected));
            }
            ch_state.wait_sof.store(true, Ordering::Release);
            enable_sof(r);
            let next = r.hfnum().read().frnum().wrapping_add(1) & FRAME_MASK;
            let t = service_frame(target.unwrap_or(next), next, interval);
            target = Some(t);
            if t != next {
                return Poll::Pending;
            }
            ch_state.wait_sof.store(false, Ordering::Release);
            Poll::Ready(Ok(()))
        })
        .await;
        self.next_frame = target.map(|t| t.wrapping_add(interval) & FRAME_MASK);
        res
    }

    fn is_removed(&self) -> bool {
        self.state.fields.device_generation[self.device_address as usize].load(Ordering::Acquire)
            != self.device_generation
    }

    fn configure_channel(&self, dir_in: bool, ep_type: EndpointType, pktcnt: u16, xfrsiz: u32, dpid: u8) {
        let r = self.regs;
        let ch = self.index;
        trace!(
            "otg-host: configure ch={} dir_in={} ep_type={} dad={} ep={} mps={} pktcnt={} xfrsiz={} dpid={} lsdev={}",
            ch,
            dir_in,
            ep_type as u8,
            self.device_address,
            self.ep_number,
            self.max_packet_size,
            pktcnt,
            xfrsiz,
            dpid,
            self.is_low_speed,
        );

        // The channel must be halted (see `halt_channel`) before calling this:
        // the DWC2 does not clear CHENA after an IN transfer completes, and
        // writing HCCHAR/HCTSIZ while the channel is active is undefined.

        // Configure channel characteristics
        let is_periodic = matches!(ep_type, EndpointType::Interrupt | EndpointType::Isochronous);
        r.hcchar(ch).write(|w| {
            w.set_mpsiz(self.max_packet_size);
            w.set_epnum(self.ep_number);
            w.set_epdir(dir_in);
            w.set_lsdev(self.is_low_speed);
            w.set_eptyp(match ep_type {
                EndpointType::Control => vals::Eptyp::CONTROL,
                EndpointType::Isochronous => vals::Eptyp::ISOCHRONOUS,
                EndpointType::Bulk => vals::Eptyp::BULK,
                EndpointType::Interrupt => vals::Eptyp::INTERRUPT,
            });
            w.set_dad(self.device_address);
            // Multi-Count must be ≥ 1 per the DWC2 programming guide; MC = 0 is
            // reserved even for non-periodic channels where the field has no
            // scheduling meaning.
            w.set_mcnt(if is_periodic { self.transactions } else { 1 });
            if is_periodic {
                // Schedule on the opposite frame parity so the transfer starts on the next SOF.
                let current_frame = r.hfnum().read().frnum();
                w.set_oddfrm(current_frame & 1 == 0);
            }
        });

        // Configure transfer size
        r.hctsiz(ch).write(|w| {
            w.set_xfrsiz(xfrsiz);
            w.set_pktcnt(pktcnt);
            w.set_dpid(dpid);
        });

        // Enable channel interrupt mask. In DMA mode, the channel halts at the end of every
        // transfer, and after anything the software has to handle: the CHH comes with the
        // status bits.
        if self.dma_mode() == DMA_DESC {
            // The core halts the channel after errors, AHB errors included. Isochronous
            // channels keep running after a descriptor: they interrupt when one is done.
            r.hcintmsk(ch).write(|w| {
                w.set_chhm(true);
                w.set_xfrcm(ep_type == EndpointType::Isochronous);
            });
        } else if self.dma() {
            r.hcintmsk(ch).write(|w| {
                w.set_chhm(true);
                w.0 |= HCINT_AHBERR_MASK;
            });
        } else {
            r.hcintmsk(ch).write(|w| {
                w.set_xfrcm(true);
                w.set_chhm(true);
                w.set_stallm(true);
                w.set_nakm(true);
                // HCINTMSK bit 6: NYET response (HS bulk OUT PING protocol).
                // Named `nyet` (no `m` suffix) in the PAC.
                w.set_nyet(true);
                w.set_txerrm(true);
                w.set_bberrm(true);
                w.set_frmorm(true);
                w.set_dterrm(true);
            });
        }

        // Enable this channel in HAINTMSK (critical section guards the RMW against concurrent alloc_pipe)
        self.state.mutex.lock(|| {
            r.haintmsk().modify(|w| {
                w.set_haintm(w.haintm() | (1 << ch));
            });
        });

        // Clear any pending channel interrupts
        r.hcint(ch).write_value(crate::otg_v1::regs::Hcint(0xFFFF_FFFF));

        // Clear result
        self.state.channels[ch].result.store(0, Ordering::Release);
    }

    fn enable_channel(&self) {
        let r = self.regs;
        let ch = self.index;
        r.hcchar(ch).modify(|w| {
            w.set_chena(true);
            w.set_chdis(false);
        });
    }

    /// Enables an IN channel, which posts an IN request, once the request queue has room.
    async fn enable_in_channel(&self) {
        let r = self.regs;
        let ch = self.index;
        if self.dma() {
            // The DMA posts the requests itself.
            self.enable_channel();
            return;
        }
        loop {
            // The interrupt handler posts requests too.
            let posted = critical_section::with(|_| {
                if queue_space(r, ch) == 0 {
                    return false;
                }
                self.enable_channel();
                true
            });
            if posted {
                return;
            }
            yield_now().await;
        }
    }

    /// Halt and wait for the CHH confirming it. No-op if already disabled (no CHH would
    /// be raised, so awaiting one would park forever). Drops any pending channel events.
    ///
    /// CHENA reads 0 before the CHH arrives: in slave mode it is raised once the ISR has
    /// popped the "channel halted" entry from the RX FIFO. Re-enabling the channel before
    /// that would let the late CHH halt the next transaction.
    async fn halt_channel(&self) -> Result<(), PipeError> {
        let r = self.regs;
        let ch = self.index;
        if r.hcchar(ch).read().chena() {
            r.hcintmsk(ch).modify(|w| w.set_chhm(true));
            self.state.mutex.lock(|| {
                r.haintmsk().modify(|w| {
                    w.set_haintm(w.haintm() | (1 << ch));
                });
            });
            // The disable request needs a free entry in the request queue. While there is
            // none, flush the channel's posted requests, which frees some (RM0090 §35.13.5,
            // "Halting a channel"). In DMA mode, the core takes it as is.
            if self.dma() {
                r.hcchar(ch).modify(|w| {
                    w.set_chena(true);
                    w.set_chdis(true);
                });
            } else {
                while !critical_section::with(|_| {
                    let space = queue_space(r, ch) > 0;
                    r.hcchar(ch).modify(|w| {
                        w.set_chena(space);
                        w.set_chdis(true);
                    });
                    space
                }) {
                    yield_now().await;
                }
            }
            loop {
                let events = self.wait_for_result().await;
                if events & EV_DISCONNECT != 0 {
                    return Err(PipeError::Disconnected);
                }
                if events & EV_CHH != 0 {
                    break;
                }
            }
        }
        r.hcint(ch).write_value(crate::otg_v1::regs::Hcint(0xFFFF_FFFF));
        self.state.channels[ch].result.store(0, Ordering::Release);
        Ok(())
    }

    fn write_fifo(&self, data: &[u8]) {
        let r = self.regs;
        let ch = self.index;

        let mut chunks = data.chunks_exact(4);
        for chunk in &mut chunks {
            let word = u32::from_ne_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
            r.fifo(ch).write_value(crate::otg_v1::regs::Fifo(word));
        }
        let rem = chunks.remainder();
        if !rem.is_empty() {
            let mut word_bytes = [0u8; 4];
            word_bytes[..rem.len()].copy_from_slice(rem);
            let word = u32::from_ne_bytes(word_bytes);
            r.fifo(ch).write_value(crate::otg_v1::regs::Fifo(word));
        }
    }

    fn setup_rx_buffer(&self, buf: &mut [u8]) {
        let ch_state = &self.state.channels[self.index];
        unsafe {
            *ch_state.rx_buffer.get() = buf.as_mut_ptr();
            *ch_state.rx_count.get() = 0;
            *ch_state.rx_capacity.get() = buf.len();
        }
    }

    fn clear_rx_buffer(&self) {
        let ch_state = &self.state.channels[self.index];
        unsafe {
            *ch_state.rx_buffer.get() = core::ptr::null_mut();
            *ch_state.rx_count.get() = 0;
            *ch_state.rx_capacity.get() = 0;
        }
    }

    fn rx_count(&self) -> usize {
        unsafe { *self.state.channels[self.index].rx_count.get() }
    }

    async fn wait_for_result(&self) -> u16 {
        poll_fn(|cx| {
            let ch_state = &self.state.channels[self.index];
            ch_state.waker.register(cx.waker());

            if self.is_removed() {
                let hcchar = self.regs.hcchar(self.index).read();
                if hcchar.chena() {
                    self.regs.hcchar(self.index).modify(|w| {
                        w.set_chena(true);
                        w.set_chdis(true);
                    });
                }
                return Poll::Ready(EV_DISCONNECT);
            }

            let events = ch_state.result.swap(0, Ordering::AcqRel);
            if events != 0 {
                Poll::Ready(events)
            } else {
                Poll::Pending
            }
        })
        .await
    }

    /// Reduce an event mask to one action, by priority (errors/disconnect win
    /// over NAK/CHH so a NAK|CHH combo retries instead of reporting disconnect).
    fn classify_events(events: u16) -> ChannelEvent {
        if events & EV_DISCONNECT != 0 {
            ChannelEvent::Error(PipeError::Disconnected)
        } else if events & EV_OVERFLOW != 0 {
            ChannelEvent::Error(PipeError::BufferOverflow)
        } else if events & EV_STALL != 0 {
            ChannelEvent::Error(PipeError::Stall)
        } else if events & EV_DTERR != 0 {
            ChannelEvent::Error(PipeError::DataToggleError)
        } else if events & EV_BBERR != 0 {
            ChannelEvent::Error(PipeError::Babble)
        } else if events & EV_FRMOR != 0 {
            ChannelEvent::Error(PipeError::BadResponse)
        } else if events & EV_TXERR != 0 {
            ChannelEvent::XactErr
        } else if events & EV_XFRC != 0 {
            ChannelEvent::Complete
        } else if events & EV_NYET != 0 {
            ChannelEvent::Nyet
        } else if events & EV_NAK != 0 {
            ChannelEvent::Nak
        } else if events & EV_CHH != 0 {
            ChannelEvent::Halted
        } else {
            ChannelEvent::None
        }
    }

    /// DMA mode: reduce the status bits of a halted channel to one action.
    ///
    /// The bits come in together when the channel halts. A completed transfer can carry the NAK
    /// or NYET bits of the retries the core did by itself, so completion goes first, as in
    /// Linux' dwc2 driver.
    fn classify_dma_events(events: u16) -> ChannelEvent {
        if events & EV_DISCONNECT != 0 {
            ChannelEvent::Error(PipeError::Disconnected)
        } else if events & EV_XFRC != 0 {
            ChannelEvent::Complete
        } else if events & EV_STALL != 0 {
            ChannelEvent::Error(PipeError::Stall)
        } else if events & EV_AHBERR != 0 {
            error!("otg-host: DMA AHB error, is the buffer in memory the DMA can reach?");
            ChannelEvent::Error(PipeError::BadResponse)
        } else if events & EV_TXERR != 0 {
            ChannelEvent::XactErr
        } else if events & EV_BBERR != 0 {
            ChannelEvent::Error(PipeError::Babble)
        } else if events & EV_FRMOR != 0 {
            ChannelEvent::Error(PipeError::BadResponse)
        } else if events & EV_DTERR != 0 {
            ChannelEvent::Error(PipeError::DataToggleError)
        } else if events & EV_NYET != 0 {
            ChannelEvent::Nyet
        } else if events & EV_NAK != 0 {
            ChannelEvent::Nak
        } else if events & EV_CHH != 0 {
            // A periodic transfer the core couldn't fit into its (micro)frame.
            ChannelEvent::Halted
        } else {
            ChannelEvent::None
        }
    }

    /// DMA mode: [`do_out_transfer_inner`](Self::do_out_transfer_inner).
    ///
    /// The data goes through the channel's bounce buffer, as much of it at a time as fits in
    /// whole packets. The core retries NAKed control and bulk packets, and sends PINGs after
    /// NYETs, by itself; the channel halts for everything else. HCTSIZ then holds how many
    /// packets went through and the next PID, and the transfer resumes after them.
    async fn do_out_transfer_dma(&mut self, ep_type: EndpointType, data: &[u8], dpid: u8) -> Result<(), PipeError> {
        let r = self.regs;
        let ch = self.index;
        let mps = self.max_packet_size as usize;
        let (bounce, bounce_size) = self.bounce();
        let chunk_max = if mps <= bounce_size {
            bounce_size / mps * mps
        } else if data.len() <= bounce_size {
            bounce_size
        } else {
            // A packet can't be split.
            return Err(PipeError::BufferOverflow);
        };

        let mut offset = 0;
        let mut dpid = dpid;
        let mut do_ping = false;
        let mut xact_errors = 0;
        loop {
            let len = (data.len() - offset).min(chunk_max);
            let pkts = len.div_ceil(mps).max(1);
            self.halt_channel().await?;
            // SAFETY: the bounce buffer is this channel's, the channel is halted, and `len` fits.
            unsafe { core::ptr::copy_nonoverlapping(data[offset..].as_ptr(), bounce, len) };
            dcache::clean(bounce, len);

            // Packets of this chunk the device has acknowledged.
            let mut done = 0;
            loop {
                if self.is_removed() {
                    return Err(PipeError::Disconnected);
                }
                self.halt_channel().await?;
                let sent = (done * mps).min(len);
                self.configure_channel(false, ep_type, (pkts - done) as u16, (len - sent) as u32, dpid);
                if do_ping {
                    r.hctsiz(ch).modify(|w| w.set_doping(true));
                }
                self.set_dma_address(bounce.wrapping_add(sent));
                self.enable_channel();
                do_ping = false;

                let events = self.wait_for_result().await;
                match Self::classify_dma_events(events) {
                    ChannelEvent::Complete => {
                        xact_errors = 0;
                        if (pkts - done) % 2 == 1 {
                            dpid = toggle_dpid(dpid);
                        }
                        break;
                    }
                    ChannelEvent::XactErr
                        if ep_type == EndpointType::Isochronous || xact_errors + 1 >= MAX_XACT_ERRORS =>
                    {
                        return Err(PipeError::BadResponse);
                    }
                    ev @ (ChannelEvent::Nak
                    | ChannelEvent::Nyet
                    | ChannelEvent::Halted
                    | ChannelEvent::None
                    | ChannelEvent::XactErr) => {
                        match ev {
                            ChannelEvent::Nyet => do_ping = true,
                            ChannelEvent::XactErr => xact_errors += 1,
                            ChannelEvent::Nak => xact_errors = 0,
                            _ => {}
                        }
                        self.halt_channel().await?;
                        let hctsiz = r.hctsiz(ch).read();
                        done = pkts - (hctsiz.pktcnt() as usize).min(pkts - done);
                        dpid = hctsiz.dpid();
                        yield_now().await;
                    }
                    ChannelEvent::Error(e) => return Err(e),
                }
            }

            offset += len;
            if offset >= data.len() {
                return Ok(());
            }
        }
    }

    /// DMA mode: [`do_in_transfer_inner`](Self::do_in_transfer_inner).
    ///
    /// The DMA writes whole packets, so the data goes through the channel's bounce buffer, as
    /// many packets at a time as fit. The core retries NAKed control and bulk packets by itself;
    /// the channel halts for everything else.
    async fn do_in_transfer_dma(
        &mut self,
        ep_type: EndpointType,
        buf: &mut [u8],
        dpid: u8,
    ) -> Result<usize, PipeError> {
        let r = self.regs;
        let ch = self.index;
        let mps = self.max_packet_size as usize;
        let (bounce, bounce_size) = self.bounce();
        let is_periodic = matches!(ep_type, EndpointType::Interrupt | EndpointType::Isochronous);

        let mut received = 0;
        let mut dpid = dpid;
        let mut xact_errors = 0;
        loop {
            let want = buf.len() - received;
            // The transfer size of an IN transfer is whole packets.
            let (pkts, xfer) = match ep_type {
                EndpointType::Isochronous => (self.transactions as usize, self.iso_transfer_size() as usize),
                EndpointType::Interrupt => (1, mps),
                _ => {
                    let pkts = want.div_ceil(mps).clamp(1, (bounce_size / mps).max(1));
                    (pkts, pkts * mps)
                }
            };
            if xfer > bounce_size {
                return Err(PipeError::BufferOverflow);
            }

            if self.is_removed() {
                return Err(PipeError::Disconnected);
            }
            self.halt_channel().await?;
            // Dirty lines would overwrite what the DMA writes once they're evicted.
            dcache::invalidate(bounce, xfer);
            self.configure_channel(true, ep_type, pkts as u16, xfer as u32, dpid);
            self.set_dma_address(bounce);
            self.enable_channel();

            let events = self.wait_for_result().await;
            let (n, complete) = match Self::classify_dma_events(events) {
                ChannelEvent::Complete => {
                    xact_errors = 0;
                    (xfer.saturating_sub(r.hctsiz(ch).read().xfrsiz() as usize), true)
                }
                ChannelEvent::XactErr if ep_type == EndpointType::Isochronous || xact_errors + 1 >= MAX_XACT_ERRORS => {
                    return Err(PipeError::BadResponse);
                }
                ev @ (ChannelEvent::Nak
                | ChannelEvent::Nyet
                | ChannelEvent::Halted
                | ChannelEvent::None
                | ChannelEvent::XactErr) => {
                    match ev {
                        ChannelEvent::XactErr => xact_errors += 1,
                        ChannelEvent::Nak => xact_errors = 0,
                        _ => {}
                    }
                    self.halt_channel().await?;
                    // The packets that came in before the halt, and the PID of the next one.
                    let hctsiz = r.hctsiz(ch).read();
                    if ep_type != EndpointType::Isochronous {
                        dpid = hctsiz.dpid();
                    }
                    yield_now().await;
                    let got = if is_periodic {
                        0
                    } else {
                        xfer.saturating_sub(hctsiz.xfrsiz() as usize)
                    };
                    (got, false)
                }
                ChannelEvent::Error(e) => return Err(e),
            };

            if n > 0 {
                // Drop what the CPU may have fetched while the DMA wrote.
                dcache::invalidate(bounce, n);
                if n > want {
                    return Err(PipeError::BufferOverflow);
                }
                // SAFETY: the DMA wrote `n` bytes to the bounce buffer, and they fit in `buf`.
                unsafe { core::ptr::copy_nonoverlapping(bounce, buf[received..].as_mut_ptr(), n) };
                received += n;
            }
            if complete {
                // A short packet ends the transfer, as does a full buffer.
                if is_periodic || n < xfer || received == buf.len() {
                    return Ok(received);
                }
                dpid = r.hctsiz(ch).read().dpid();
            }
        }
    }

    /// Descriptor DMA: where in this channel's region the descriptor and the `len` bytes of
    /// data of a transfer go; `None` if they don't fit.
    fn desc_layout(&self, len: usize) -> Option<DescLayout> {
        let size = self.state.fields.dma_region_size.load(Ordering::Relaxed);
        (DMA_BOUNCE_OFFSET + len <= size).then_some(DescLayout {
            desc: 0,
            data: DMA_BOUNCE_OFFSET,
        })
    }

    /// Descriptor DMA: run one descriptor of `len` bytes from or to the bounce buffer, and wait
    /// until the core is done with it. Returns the channel events, and the descriptor's status
    /// quadlet as the core wrote it back.
    ///
    /// The core retries NAKed and failed control and bulk transactions by itself, and halts the
    /// channel when the descriptor is done, or after a STALL, babble or three transaction
    /// errors in a row. Interrupt transfers go on the periodic schedule, in the frames of the
    /// endpoint's interval.
    async fn run_desc(
        &mut self,
        ep_type: EndpointType,
        dir_in: bool,
        layout: DescLayout,
        len: usize,
        dpid: u8,
    ) -> Result<(u16, u32), PipeError> {
        let r = self.regs;
        let ch = self.index;
        let data = self.dma_region().wrapping_add(layout.data);
        let desc = self.dma_region().wrapping_add(layout.desc) as *mut u32;
        let high_speed = self.high_speed();

        self.halt_channel().await?;
        let setup = ep_type == EndpointType::Control && dpid == vals::Dpid::SETUP.to_bits();
        // SAFETY: the descriptor is this channel's, and the channel is halted.
        unsafe {
            desc.add(1).write_volatile(data as u32);
            desc.write_volatile(DESC_A | DESC_IOC | DESC_EOL | if setup { DESC_SUP } else { 0 } | len as u32);
        }
        dcache::clean(desc as *const u8, 8);
        self.configure_channel(dir_in, ep_type, 1, 0, dpid);

        // The (micro)frames of the periodic schedule, and the frame list entries.
        let interval = self.interval_frames as usize;
        let periodic = match ep_type {
            EndpointType::Interrupt => {
                let every = if high_speed { interval.div_ceil(8) } else { interval };
                // Frame list entries go in powers of two.
                let every = 1 << every.clamp(1, FRAME_LIST_LEN).ilog2();
                Some((0, every, schedule_info(interval as u16, high_speed)))
            }
            _ => None,
        };
        r.hctsiz(ch).write(|w| {
            w.set_dpid(dpid);
            w.set_ntdl(0);
            w.set_schedinfo(periodic.map_or(0, |(_, _, s)| s));
        });
        if let Some((first, every, _)) = periodic {
            // SAFETY: descriptor DMA mode has a frame list.
            unsafe { frame_list_update(&self.state, ch, first, every, true) };
        }
        r.hcdma(ch).write_value(crate::otg_v1::regs::Hcdma(desc as u32));
        self.enable_channel();

        let events = self.wait_for_result().await;
        if let Some((first, every, _)) = periodic {
            // SAFETY: as above.
            unsafe { frame_list_update(&self.state, ch, first, every, false) };
        }
        dcache::invalidate(desc as *const u8, 8);
        // SAFETY: the core is done with the descriptor.
        let status = unsafe { desc.read_volatile() };
        Ok((events, status))
    }

    /// Descriptor DMA: reduce the events and the descriptor status of a transfer to one action.
    fn classify_desc_events(events: u16, status: u32) -> ChannelEvent {
        if events & EV_DISCONNECT != 0 {
            ChannelEvent::Error(PipeError::Disconnected)
        } else if events & EV_XFRC != 0 && status & (DESC_A | DESC_STS_MASK) == 0 {
            ChannelEvent::Complete
        } else if events & EV_STALL != 0 {
            ChannelEvent::Error(PipeError::Stall)
        } else if events & EV_AHBERR != 0 {
            error!("otg-host: DMA AHB error, is the buffer in memory the DMA can reach?");
            ChannelEvent::Error(PipeError::BadResponse)
        } else if events & (EV_XCS_XACT | EV_BNA) != 0 {
            ChannelEvent::Error(PipeError::BadResponse)
        } else if events & EV_BBERR != 0 {
            ChannelEvent::Error(PipeError::Babble)
        } else if events & EV_DTERR != 0 {
            ChannelEvent::Error(PipeError::DataToggleError)
        } else if events & EV_FRMOR != 0 {
            ChannelEvent::Error(PipeError::BadResponse)
        } else if events & EV_TXERR != 0 || status & DESC_STS_MASK != 0 {
            ChannelEvent::XactErr
        } else if events & EV_NYET != 0 {
            ChannelEvent::Nyet
        } else if events & EV_NAK != 0 {
            ChannelEvent::Nak
        } else if events & EV_CHH != 0 {
            ChannelEvent::Halted
        } else {
            ChannelEvent::None
        }
    }

    /// Descriptor DMA: [`do_out_transfer_inner`](Self::do_out_transfer_inner). The data goes
    /// through the bounce buffer, as much of it at a time as fits in whole packets.
    async fn do_out_transfer_desc(&mut self, ep_type: EndpointType, data: &[u8], dpid: u8) -> Result<(), PipeError> {
        let r = self.regs;
        let ch = self.index;
        let mps = self.max_packet_size as usize;
        let (_, bounce_size) = self.bounce();
        let is_periodic = matches!(ep_type, EndpointType::Interrupt | EndpointType::Isochronous);
        let chunk_max = if mps <= bounce_size {
            bounce_size / mps * mps
        } else if data.len() <= bounce_size {
            bounce_size
        } else {
            return Err(PipeError::BufferOverflow);
        };

        let mut offset = 0;
        let mut dpid = dpid;
        let mut xact_errors = 0;
        loop {
            if self.is_removed() {
                return Err(PipeError::Disconnected);
            }
            let len = (data.len() - offset).min(chunk_max);
            let layout = self.desc_layout(len).ok_or(PipeError::BufferOverflow)?;
            let bounce = self.dma_region().wrapping_add(layout.data);
            self.halt_channel().await?;
            // SAFETY: the region is this channel's, the channel is halted, and `len` fits.
            unsafe { core::ptr::copy_nonoverlapping(data[offset..].as_ptr(), bounce, len) };
            dcache::clean(bounce, len);

            let (events, status) = self.run_desc(ep_type, false, layout, len, dpid).await?;
            match Self::classify_desc_events(events, status) {
                ChannelEvent::Complete => {
                    xact_errors = 0;
                    offset += len;
                    if offset >= data.len() {
                        return Ok(());
                    }
                    dpid = r.hctsiz(ch).read().dpid();
                }
                ChannelEvent::XactErr if ep_type == EndpointType::Isochronous || xact_errors + 1 >= MAX_XACT_ERRORS => {
                    return Err(PipeError::BadResponse);
                }
                // Periodic transfers halt on NAK; try again in the next service interval.
                ev @ (ChannelEvent::Nak
                | ChannelEvent::Nyet
                | ChannelEvent::Halted
                | ChannelEvent::None
                | ChannelEvent::XactErr)
                    if is_periodic =>
                {
                    match ev {
                        ChannelEvent::XactErr => xact_errors += 1,
                        ChannelEvent::Nak => xact_errors = 0,
                        _ => {}
                    }
                    yield_now().await;
                }
                ChannelEvent::Error(e) => return Err(e),
                _ => return Err(PipeError::BadResponse),
            }
        }
    }

    /// Descriptor DMA: [`do_in_transfer_inner`](Self::do_in_transfer_inner). The DMA writes
    /// whole packets, so the data goes through the bounce buffer, as many packets at a time as
    /// fit.
    async fn do_in_transfer_desc(
        &mut self,
        ep_type: EndpointType,
        buf: &mut [u8],
        dpid: u8,
    ) -> Result<usize, PipeError> {
        let r = self.regs;
        let ch = self.index;
        let mps = self.max_packet_size as usize;
        let (_, bounce_size) = self.bounce();
        let is_periodic = ep_type == EndpointType::Interrupt;

        let mut received = 0;
        let mut dpid = dpid;
        let mut xact_errors = 0;
        loop {
            if self.is_removed() {
                return Err(PipeError::Disconnected);
            }
            let want = buf.len() - received;
            // An IN descriptor is whole packets.
            let xfer = match ep_type {
                EndpointType::Interrupt => mps,
                _ => want.div_ceil(mps).clamp(1, (bounce_size / mps).max(1)) * mps,
            };
            if xfer > bounce_size {
                return Err(PipeError::BufferOverflow);
            }
            let layout = self.desc_layout(xfer).ok_or(PipeError::BufferOverflow)?;
            let bounce = self.dma_region().wrapping_add(layout.data);
            self.halt_channel().await?;
            // Dirty lines would overwrite what the DMA writes once they're evicted.
            dcache::invalidate(bounce, xfer);

            let (events, status) = self.run_desc(ep_type, true, layout, xfer, dpid).await?;
            match Self::classify_desc_events(events, status) {
                ChannelEvent::Complete => {
                    xact_errors = 0;
                    let n = xfer - ((status & DESC_NBYTES_MASK) as usize).min(xfer);
                    if n > 0 {
                        // Drop what the CPU may have fetched while the DMA wrote.
                        dcache::invalidate(bounce, n);
                        if n > want {
                            return Err(PipeError::BufferOverflow);
                        }
                        // SAFETY: the DMA wrote `n` bytes to the bounce buffer, and they fit.
                        unsafe { core::ptr::copy_nonoverlapping(bounce, buf[received..].as_mut_ptr(), n) };
                        received += n;
                    }
                    // A short packet ends the transfer, as does a full buffer.
                    if is_periodic || n < xfer || received == buf.len() {
                        return Ok(received);
                    }
                    dpid = r.hctsiz(ch).read().dpid();
                }
                ChannelEvent::XactErr if ep_type == EndpointType::Isochronous || xact_errors + 1 >= MAX_XACT_ERRORS => {
                    return Err(PipeError::BadResponse);
                }
                // Periodic transfers halt on NAK; try again in the next service interval.
                ev @ (ChannelEvent::Nak
                | ChannelEvent::Nyet
                | ChannelEvent::Halted
                | ChannelEvent::None
                | ChannelEvent::XactErr)
                    if is_periodic =>
                {
                    match ev {
                        ChannelEvent::XactErr => xact_errors += 1,
                        ChannelEvent::Nak => xact_errors = 0,
                        _ => {}
                    }
                    yield_now().await;
                }
                ChannelEvent::Error(e) => return Err(e),
                _ => return Err(PipeError::BadResponse),
            }
        }
    }

    /// Execute an OUT transfer on this channel, retrying indefinitely on NAK/NYET.
    ///
    /// Per USB spec, NAK is a legitimate "try again" response with no
    /// time bound; the caller is responsible for cancelling on its own
    /// deadline if one is needed. Disconnect is still surfaced via
    /// [`PipeError::Disconnected`].
    ///
    /// In slave mode the data must fit in the TX FIFO and request queue, so it is sent in
    /// chunks of what is free there. When the device NAKs, the core drops the rest of the
    /// chunk; HCTSIZ then holds how many packets went through and the next PID, and the
    /// transfer resumes from the first packet that was not acknowledged.
    async fn do_out_transfer(&mut self, ep_type: EndpointType, data: &[u8], dpid: u8) -> Result<(), PipeError> {
        let guard = self.abort_guard();
        let r = self.do_out_transfer_inner(ep_type, data, dpid).await;
        guard.disarm();
        r
    }

    async fn do_out_transfer_inner(&mut self, ep_type: EndpointType, data: &[u8], dpid: u8) -> Result<(), PipeError> {
        if self.is_removed() {
            return Err(PipeError::Disconnected);
        }
        match self.dma_mode() {
            DMA_DESC => return self.do_out_transfer_desc(ep_type, data, dpid).await,
            DMA_BUFFER => return self.do_out_transfer_dma(ep_type, data, dpid).await,
            _ => {}
        }
        let r = self.regs;
        let ch = self.index;
        let mps = self.max_packet_size as usize;
        let is_periodic = matches!(ep_type, EndpointType::Interrupt | EndpointType::Isochronous);

        let mut offset = 0;
        let mut dpid = dpid;
        // `do_ping` survives across retries: on NYET from a HS device we
        // must issue a PING token before the next OUT, but configure_channel
        // rewrites HCTSIZ each iteration so we re-assert it here.
        let mut do_ping = false;
        let mut xact_errors = 0;
        loop {
            if self.is_removed() {
                return Err(PipeError::Disconnected);
            }
            self.halt_channel().await?;

            // Each packet written to the FIFO posts a request. Check for room and write in one
            // go, as the interrupt handler posts requests too.
            let posted = critical_section::with(|_| {
                let (free_words, free_requests) = if is_periodic {
                    let sts = r.hptxsts().read();
                    (sts.ptxfsavl() as usize, sts.ptxqsav() as usize)
                } else {
                    let sts = r.hnptxsts().read();
                    (sts.nptxfsav() as usize, sts.nptqxsav() as usize)
                };
                let max_pkts = (free_words * 4 / mps).min(free_requests);
                if max_pkts == 0 {
                    return None;
                }

                let remaining = data.len() - offset;
                let pkts = remaining.div_ceil(mps).clamp(1, max_pkts);
                let len = remaining.min(pkts * mps);

                self.configure_channel(false, ep_type, pkts as u16, len as u32, dpid);
                if do_ping {
                    r.hctsiz(ch).modify(|w| w.set_doping(true));
                }
                self.enable_channel();
                self.write_fifo(&data[offset..offset + len]);
                Some((pkts, len))
            });
            let Some((pkts, len)) = posted else {
                // Other channels are using the FIFO or the request queue.
                yield_now().await;
                continue;
            };
            do_ping = false;

            let events = self.wait_for_result().await;
            match Self::classify_events(events) {
                ChannelEvent::Complete => {
                    xact_errors = 0;
                    offset += len;
                    if offset == data.len() {
                        return Ok(());
                    }
                    if pkts % 2 == 1 {
                        dpid = toggle_dpid(dpid);
                    }
                }
                ChannelEvent::XactErr if ep_type == EndpointType::Isochronous || xact_errors + 1 >= MAX_XACT_ERRORS => {
                    return Err(PipeError::BadResponse);
                }
                ev @ (ChannelEvent::Nak
                | ChannelEvent::Nyet
                | ChannelEvent::Halted
                | ChannelEvent::None
                | ChannelEvent::XactErr) => {
                    match ev {
                        ChannelEvent::Nyet => do_ping = true,
                        ChannelEvent::XactErr => xact_errors += 1,
                        ChannelEvent::Nak => xact_errors = 0,
                        _ => {}
                    }
                    self.halt_channel().await?;
                    let hctsiz = r.hctsiz(ch).read();
                    let sent = pkts - hctsiz.pktcnt() as usize;
                    offset += len.min(sent * mps);
                    dpid = hctsiz.dpid();
                    yield_now().await;
                }
                ChannelEvent::Error(e) => return Err(e),
            }
        }
    }

    /// Execute an IN transfer on this channel, retrying indefinitely on NAK.
    ///
    /// Per USB spec, NAK is a legitimate "try again" response with no
    /// time bound; the caller is responsible for cancelling on its own
    /// deadline if one is needed. Disconnect is still surfaced via
    /// [`PipeError::Disconnected`].
    async fn do_in_transfer(&mut self, ep_type: EndpointType, buf: &mut [u8], dpid: u8) -> Result<usize, PipeError> {
        let guard = self.abort_guard();
        let r = self.do_in_transfer_inner(ep_type, buf, dpid).await;
        guard.disarm();
        r
    }

    async fn do_in_transfer_inner(
        &mut self,
        ep_type: EndpointType,
        buf: &mut [u8],
        dpid: u8,
    ) -> Result<usize, PipeError> {
        if self.is_removed() {
            return Err(PipeError::Disconnected);
        }
        match self.dma_mode() {
            DMA_DESC => return self.do_in_transfer_desc(ep_type, buf, dpid).await,
            DMA_BUFFER => return self.do_in_transfer_dma(ep_type, buf, dpid).await,
            _ => {}
        }
        // For interrupt/isochronous endpoints, only request one packet per transfer.
        // The device sends at most one packet per (micro)frame.
        let is_periodic = matches!(ep_type, EndpointType::Interrupt | EndpointType::Isochronous);
        let xfer_size = if ep_type == EndpointType::Isochronous {
            (buf.len() as u32).min(self.iso_transfer_size() as u32)
        } else if is_periodic {
            (buf.len() as u32).min(self.max_packet_size as u32)
        } else {
            buf.len() as u32
        };
        let pktcnt: u16 = if ep_type == EndpointType::Isochronous {
            xfer_size.div_ceil(self.max_packet_size as u32).max(1) as u16
        } else if is_periodic {
            1
        } else if buf.is_empty() {
            1
        } else {
            ((buf.len() as u32 + self.max_packet_size as u32 - 1) / self.max_packet_size as u32) as u16
        };

        self.halt_channel().await?;
        self.setup_rx_buffer(&mut buf[..xfer_size as usize]);
        self.configure_channel(true, ep_type, pktcnt, xfer_size, dpid);
        self.enable_in_channel().await;

        let mut xact_errors = 0;
        let res = loop {
            let events = self.wait_for_result().await;
            if events == EV_REARM {
                // The next packet's request didn't fit in the queue.
                self.enable_in_channel().await;
                continue;
            }
            match Self::classify_events(events) {
                ChannelEvent::Complete => break Ok(self.rx_count()),
                ChannelEvent::XactErr if ep_type == EndpointType::Isochronous || xact_errors + 1 >= MAX_XACT_ERRORS => {
                    break Err(PipeError::BadResponse);
                }
                ev @ (ChannelEvent::Nak
                | ChannelEvent::Nyet
                | ChannelEvent::Halted
                | ChannelEvent::None
                | ChannelEvent::XactErr) => {
                    match ev {
                        ChannelEvent::XactErr => xact_errors += 1,
                        ChannelEvent::Nak => xact_errors = 0,
                        _ => {}
                    }
                    // Periodic channels auto-halt after NAK; settle before retry.
                    // Non-periodic ones are halted and re-enabled without touching HCTSIZ,
                    // so a transfer NAKed after some packets resumes where it stopped
                    // instead of restarting with a stale data toggle.
                    if let Err(e) = self.halt_channel().await {
                        break Err(e);
                    }
                    yield_now().await;
                    if self.is_removed() {
                        break Err(PipeError::Disconnected);
                    }
                    if is_periodic {
                        self.setup_rx_buffer(&mut buf[..xfer_size as usize]);
                        self.configure_channel(true, ep_type, pktcnt, xfer_size, dpid);
                    }
                    self.enable_in_channel().await;
                }
                ChannelEvent::Error(e) => break Err(e),
            }
        };
        self.clear_rx_buffer();
        res
    }

    async fn write_transfer(&mut self, buf: &[u8]) -> Result<(), PipeError> {
        self.check_single_iso()?;
        let dpid = self.next_dpid().await?;
        if T::ep_type() == EndpointType::Isochronous {
            self.wait_service_interval().await?;
        }
        // Until the transfer is done. After an error, the hardware knows which packets went
        // through.
        self.toggle_lost = true;
        self.do_out_transfer(T::ep_type(), buf, dpid).await?;
        self.toggle_lost = false;
        let mps = self.max_packet_size as usize;
        let packets = if buf.is_empty() { 1 } else { buf.len().div_ceil(mps) };
        if packets & 1 != 0 {
            self.data_toggle = !self.data_toggle;
        }
        Ok(())
    }

    /// Perform a control IN transfer (SETUP -> DATA IN -> STATUS OUT).
    async fn do_control_in(&mut self, setup: &[u8], buf: &mut [u8]) -> Result<usize, PipeError> {
        // SETUP phase
        self.do_out_transfer(EndpointType::Control, setup, vals::Dpid::SETUP.to_bits())
            .await?;

        // A request without a data stage has an IN status stage, whatever its direction
        // (USB 2.0 §8.5.3, Figure 8-37).
        if buf.is_empty() {
            self.do_in_transfer(EndpointType::Control, &mut [], vals::Dpid::DATA1.to_bits())
                .await?;
            return Ok(0);
        }

        // DATA IN phase
        let mut offset = 0;
        let mut toggle = true; // DATA1
        while offset < buf.len() {
            let dpid = if toggle { vals::Dpid::DATA1 } else { vals::Dpid::DATA0 };
            let remaining = &mut buf[offset..];
            let chunk_size = remaining.len().min(self.max_packet_size as usize);
            let n = self
                .do_in_transfer(EndpointType::Control, &mut remaining[..chunk_size], dpid.to_bits())
                .await?;
            offset += n;
            toggle = !toggle;
            if n < self.max_packet_size as usize {
                break;
            }
        }

        // STATUS phase: OUT ZLP with DATA1
        self.do_out_transfer(EndpointType::Control, &[], vals::Dpid::DATA1.to_bits())
            .await?;

        Ok(offset)
    }

    /// Perform a control OUT transfer (SETUP -> DATA OUT -> STATUS IN).
    async fn do_control_out(&mut self, setup: &[u8], data: &[u8]) -> Result<(), PipeError> {
        // SETUP phase
        self.do_out_transfer(EndpointType::Control, setup, vals::Dpid::SETUP.to_bits())
            .await?;

        if !data.is_empty() {
            // DATA OUT phase
            let mut offset = 0;
            let mut toggle = true; // DATA1
            while offset < data.len() {
                let dpid = if toggle { vals::Dpid::DATA1 } else { vals::Dpid::DATA0 };
                let remaining = &data[offset..];
                let chunk_size = remaining.len().min(self.max_packet_size as usize);
                self.do_out_transfer(EndpointType::Control, &remaining[..chunk_size], dpid.to_bits())
                    .await?;
                offset += chunk_size;
                toggle = !toggle;
            }

            // STATUS phase: IN ZLP with DATA1
            let mut status_buf = [0u8; 0];
            self.do_in_transfer(EndpointType::Control, &mut status_buf, vals::Dpid::DATA1.to_bits())
                .await?;
        } else {
            // A request without a data stage has an IN status stage, whatever its direction
            // (USB 2.0 §8.5.3, Figure 8-37).
            self.do_in_transfer(EndpointType::Control, &mut [], vals::Dpid::DATA1.to_bits())
                .await?;
        }

        Ok(())
    }
}

impl<'d, T, D, M> UsbPipe<T, D> for Channel<'d, T, D, M>
where
    T: pipe::Type,
    D: pipe::Direction,
    M: SharedRawMutex,
{
    async fn control_in(&mut self, setup: &[u8; 8], buf: &mut [u8]) -> Result<usize, PipeError>
    where
        T: pipe::IsControl,
        D: pipe::IsIn,
    {
        let timeout = if buf.is_empty() {
            self.timeout.no_data_timeout
        } else {
            self.timeout.data_timeout
        };
        with_timeout(timeout, self.do_control_in(setup, buf)).await
    }

    async fn control_out(&mut self, setup: &[u8; 8], buf: &[u8]) -> Result<(), PipeError>
    where
        T: pipe::IsControl,
        D: pipe::IsOut,
    {
        let timeout = if buf.is_empty() {
            self.timeout.no_data_timeout
        } else {
            self.timeout.data_timeout
        };
        with_timeout(timeout, self.do_control_out(setup, buf)).await
    }

    async fn request_in(&mut self, buf: &mut [u8]) -> Result<usize, PipeError>
    where
        D: pipe::IsIn,
    {
        self.check_single_iso()?;
        let dpid = self.next_dpid().await?;
        let mps = self.max_packet_size as usize;
        // A periodic transfer is what the endpoint sends in one service interval.
        let max = match T::ep_type() {
            EndpointType::Interrupt => buf.len().min(mps),
            EndpointType::Isochronous => buf.len().min(self.iso_transfer_size() as usize),
            _ => buf.len(),
        };
        if T::ep_type() == EndpointType::Isochronous {
            self.wait_service_interval().await?;
        }
        // Until the transfer is done. After an error, the hardware knows which packets went
        // through.
        self.toggle_lost = true;
        let n = self.do_in_transfer(T::ep_type(), buf, dpid).await?;
        self.toggle_lost = false;
        // DWC2 toggles DPID internally for every packet in a multi-packet
        // transfer; reflect that in our stored toggle. A transfer that ends before
        // the buffer is full ends with a short packet, which is a ZLP if all the
        // others were full.
        let packets = if n == 0 {
            1
        } else {
            n / mps + (n % mps != 0 || n < max) as usize
        };
        if packets & 1 != 0 {
            self.data_toggle = !self.data_toggle;
        }
        Ok(n)
    }

    async fn request_out(&mut self, buf: &[u8], ensure_transaction_end: bool) -> Result<(), PipeError>
    where
        D: pipe::IsOut,
    {
        self.write_transfer(buf).await?;
        let mps = self.max_packet_size as usize;
        // Isochronous data has no transfers to end.
        if ensure_transaction_end
            && T::ep_type() != EndpointType::Isochronous
            && !buf.is_empty()
            && buf.len() % mps == 0
        {
            self.write_transfer(&[]).await?;
        }
        Ok(())
    }

    fn set_timeout(&mut self, timeout: TimeoutConfig) {
        self.timeout = timeout;
    }

    fn reset_data_toggle(&mut self) {
        self.data_toggle = false;
        self.toggle_lost = false;
    }

    type Reader<'r>
        = OtgPipeReader<'d, 'r, T, D, M>
    where
        Self: 'r,
        T: pipe::IsBulkOrIsochronous,
        D: pipe::IsIn;

    fn into_reader<'r>(self, ring: &'r mut [u8]) -> Result<Self::Reader<'r>, HostError>
    where
        Self: 'r,
        T: pipe::IsBulkOrIsochronous,
        D: pipe::IsIn,
    {
        if T::ep_type() != EndpointType::Isochronous {
            let max_len = self.max_packet_size as usize;
            return Ok(OtgPipeReader(ReaderKind::Request(UsbPipeRequestReader::new(
                self, ring, max_len,
            ))));
        }
        Ok(OtgPipeReader(ReaderKind::Iso(IsoReader::new(self, ring)?)))
    }

    type Writer<'r>
        = OtgPipeWriter<'d, 'r, T, D, M>
    where
        Self: 'r,
        T: pipe::IsBulkOrIsochronous,
        D: pipe::IsOut;

    fn into_writer<'r>(self, ring: &'r mut [u8]) -> Result<Self::Writer<'r>, HostError>
    where
        Self: 'r,
        T: pipe::IsBulkOrIsochronous,
        D: pipe::IsOut,
    {
        OtgPipeWriter::new(self, ring)
    }
}

/// Dpid extension for SETUP token.
impl vals::Dpid {
    /// SETUP PID (value 3 = MDATA, used for SETUP token in host mode).
    const SETUP: Self = Self::MDATA;
}

/// The PID following `dpid` in a DATA0/DATA1 sequence.
fn toggle_dpid(dpid: u8) -> u8 {
    if dpid == vals::Dpid::DATA0.to_bits() {
        vals::Dpid::DATA1.to_bits()
    } else if dpid == vals::Dpid::DATA1.to_bits() {
        vals::Dpid::DATA0.to_bits()
    } else {
        dpid
    }
}

/// Runs a control transfer, failing it with [`PipeError::Timeout`] if it takes longer than
/// `timeout`. Dropping it stops the channel.
async fn with_timeout<R>(
    timeout: core::time::Duration,
    f: impl core::future::Future<Output = Result<R, PipeError>>,
) -> Result<R, PipeError> {
    let timeout = embassy_time::Duration::from_micros(timeout.as_micros().try_into().unwrap_or(u64::MAX));
    embassy_time::with_timeout(timeout, f)
        .await
        .unwrap_or(Err(PipeError::Timeout))
}

/// Transaction errors in a row after which a transfer fails (USB 2.0 §5.8.5, the host retries a
/// transaction up to three times).
const MAX_XACT_ERRORS: u8 = 3;

/// Bulk or isochronous IN stream of the OTG host, see [`UsbPipe::into_reader`].
///
/// On a bulk pipe, each [`next`](UsbPipeReader::next) is one
/// [`request_in`](UsbPipe::request_in), as with [`UsbPipeRequestReader`]. The rest is about
/// isochronous pipes.
///
/// The packets land in the slots of the ring. Each slot takes the bytes of one service interval
/// (the max packet size, times the transactions per microframe) plus 4, rounded up to a
/// multiple of 4, or of 32 with DMA; the ring needs at least 3 slots. One slot always stays
/// free, so a ring of `n` slots buffers `n - 1` packets, those the caller holds included.
///
/// In slave and buffer DMA mode, the interrupt handler arms the channel for every service
/// interval, as soon as the previous packet is in and while a slot is free.
///
/// In descriptor DMA mode, the core receives on its own from a descriptor list that the stream
/// takes from the start of the ring (2 KB at high speed, 512 B at full speed, aligned to its
/// size), followed by one discard slot for packets that find no free slot. The interrupt
/// handler refills the list in batches of up to 8 packets and keeps two batches armed, so up to
/// 16 slots are in flight: the ring should hold that many more.
///
/// Don't leak it with [`core::mem::forget`]: the core keeps receiving into the ring until
/// dropping the reader halts the channel, also after the borrow of the ring ends.
///
/// `T` and `D` are the type parameters of the pipe it was made from: [`pipe::Bulk`] or
/// [`pipe::Isochronous`], and [`pipe::In`].
pub struct OtgPipeReader<'d, 'r, T, D, M = CriticalSectionRawMutex>(ReaderKind<'d, 'r, T, D, M>)
where
    T: pipe::IsBulkOrIsochronous,
    D: pipe::IsIn,
    M: SharedRawMutex;

enum ReaderKind<'d, 'r, T, D, M>
where
    T: pipe::IsBulkOrIsochronous,
    D: pipe::IsIn,
    M: SharedRawMutex,
{
    Iso(IsoReader<'d, 'r, T, D, M>),
    Request(UsbPipeRequestReader<'r, T, D, Channel<'d, T, D, M>>),
}

impl<T: pipe::IsBulkOrIsochronous, D: pipe::IsIn, M: SharedRawMutex> UsbPipeReader for OtgPipeReader<'_, '_, T, D, M> {
    async fn next(&mut self) -> Result<&[u8], PipeError> {
        match &mut self.0 {
            ReaderKind::Iso(r) => r.next().await,
            ReaderKind::Request(r) => r.next().await,
        }
    }

    fn clear(&mut self, keep_last: bool) {
        match &mut self.0 {
            ReaderKind::Iso(r) => r.clear(keep_last),
            ReaderKind::Request(r) => r.clear(keep_last),
        }
    }
}

/// The isochronous part of [`OtgPipeReader`].
struct IsoReader<'d, 'r, T, D, M>
where
    T: pipe::IsBulkOrIsochronous,
    D: pipe::IsIn,
    M: SharedRawMutex,
{
    pipe: Channel<'d, T, D, M>,
    base: *mut u8,
    slot_size: u16,
    slots: u16,
    /// Descriptor DMA: the descriptor list, its length, and the discard buffer, at the start
    /// of the ring.
    desc: *mut u32,
    n_desc: u16,
    discard: *mut u8,
    started: bool,
    /// The caller has the packet in slot `read`.
    held: bool,
    /// The slot of the packet the caller has, or of the next one. Slots from `ring.tail` to
    /// it are the caller's, until `clear`.
    read: u16,
    /// The slot of the packet `next` returned last, which `clear` keeps if asked to. It can
    /// be before `read` once `next` has returned an error since.
    last: Option<u16>,
    _ring: PhantomData<&'r mut [u8]>,
}

// SAFETY: the ring is borrowed mutably for `'r`, and the channel is `Send`.
unsafe impl<T: pipe::IsBulkOrIsochronous, D: pipe::IsIn, M: SharedRawMutex + Send> Send for IsoReader<'_, '_, T, D, M> {}

impl<'d, 'r, T: pipe::IsBulkOrIsochronous, D: pipe::IsIn, M: SharedRawMutex> IsoReader<'d, 'r, T, D, M> {
    fn new(pipe: Channel<'d, T, D, M>, ring: &'r mut [u8]) -> Result<Self, HostError> {
        // Slot headers are written as words. In DMA mode, a slot is whole cache lines, so
        // invalidating it doesn't touch its neighbors.
        let align = if pipe.dma() { dcache::LINE } else { 4 };
        let slot_size = (SLOT_HEADER + pipe.iso_transfer_size() as usize).next_multiple_of(align);

        // Descriptor DMA: the descriptor list goes first, aligned to its size, then the buffer
        // that descriptors receive into while no slot is free.
        let (mut desc, mut n_desc, mut discard) = (core::ptr::null_mut(), 0, core::ptr::null_mut());
        let mut ring = ring;
        if pipe.dma_mode() == DMA_DESC {
            n_desc = if pipe.high_speed() {
                DESC_LIST_HS
            } else {
                FRAME_LIST_LEN as u16
            };
            let step = pipe.interval_frames as usize;
            if step * desc_batch(pipe.interval_frames) as usize * DESC_STREAM_BATCHES as usize > n_desc as usize {
                return Err(HostError::Other("isochronous interval too long for descriptor DMA"));
            }
            let list = n_desc as usize * 8;
            let skip = ring.as_ptr().align_offset(list);
            if ring.len() < skip + list + slot_size {
                return Err(HostError::InsufficientMemory);
            }
            let (head, rest) = core::mem::take(&mut ring).split_at_mut(skip + list + slot_size);
            desc = head[skip..].as_mut_ptr() as *mut u32;
            discard = head[skip + list..].as_mut_ptr();
            ring = rest;
        }

        let skip = ring.as_ptr().align_offset(align).min(ring.len());
        let ring = &mut ring[skip..];
        let slots = (ring.len() / slot_size).min(u16::MAX as usize);
        if slots < 3 {
            return Err(HostError::InsufficientMemory);
        }
        Ok(Self {
            base: ring.as_mut_ptr(),
            slot_size: slot_size as u16,
            slots: slots as u16,
            desc,
            n_desc,
            discard,
            pipe,
            started: false,
            held: false,
            read: 0,
            last: None,
            _ring: PhantomData,
        })
    }

    fn state(&self) -> &ChannelState {
        &self.pipe.state.channels[self.pipe.index]
    }

    async fn start(&mut self) -> Result<(), PipeError> {
        let ch = &mut self.pipe;
        if ch.is_removed() {
            return Err(PipeError::Disconnected);
        }
        ch.halt_channel().await?;
        let size = ch.iso_transfer_size();
        let (transactions, dpid) = (ch.transactions, ch.iso_dpid());
        ch.configure_channel(true, EndpointType::Isochronous, transactions as u16, size as u32, dpid);
        let mode = ch.dma_mode();
        let (base, slot_size, slots, interval) = (self.base, self.slot_size, self.slots, ch.interval_frames);
        let r = ch.regs;
        let index = ch.index;
        if mode == DMA_DESC {
            // The core services the channel in the frames of the frame list, and the
            // microframes of HCTSIZ.SCHED_INFO.
            let every = if ch.high_speed() {
                (interval as usize).div_ceil(8)
            } else {
                interval as usize
            };
            // SAFETY: descriptor DMA mode has a frame list.
            unsafe { frame_list_update(&ch.state, index, 0, every, true) };
        }
        let state = &ch.state.channels[index];
        critical_section::with(|_| {
            let ring = &state.ring;
            // SAFETY: the ring is inactive, and the interrupt handler can't run.
            unsafe {
                *ring.base.get() = base;
                *ring.slot_size.get() = slot_size;
                *ring.slots.get() = slots;
                *ring.transfer_size.get() = size;
                *ring.transactions.get() = transactions;
                *ring.dpid.get() = dpid;
                *ring.interval.get() = interval;
                *ring.next_frame.get() = NO_FRAME;
                *ring.halting.get() = false;
                *ring.gap.get() = false;
                *ring.mode.get() = mode;
                *ring.desc.get() = self.desc;
                *ring.n_desc.get() = self.n_desc;
                *ring.discard.get() = self.discard;
                *ring.batch.get() = desc_batch(interval);
                *ring.out.get() = false;
            }
            ring.head.store(0, Ordering::Relaxed);
            ring.tail.store(0, Ordering::Relaxed);
            ring.active.store(true, Ordering::Release);
            // SAFETY: interrupts are disabled, so this runs as if in the handler.
            unsafe {
                if mode == DMA_DESC {
                    ring_start_desc(r, index, ring);
                } else {
                    ring_arm(r, index, state);
                    enable_sof(r);
                }
            }
        });
        self.started = true;
        Ok(())
    }
}

impl<T: pipe::IsBulkOrIsochronous, D: pipe::IsIn, M: SharedRawMutex> UsbPipeReader for IsoReader<'_, '_, T, D, M> {
    async fn next(&mut self) -> Result<&[u8], PipeError> {
        if !self.started {
            self.start().await?;
        }
        let held = core::mem::take(&mut self.held);
        let mut tail = self.read;
        if held {
            tail = (tail + 1) % self.slots;
            self.read = tail;
        }
        // The interrupt handler leaves the slot before `ring.tail` empty: when the caller holds
        // all the others, it has nothing to receive into.
        if (tail + 1) % self.slots == self.state().ring.tail.load(Ordering::Relaxed) {
            return Err(PipeError::BufferOverflow);
        }
        poll_fn(|cx| {
            let state = self.state();
            state.waker.register(cx.waker());
            if self.pipe.is_removed() || state.result.load(Ordering::Acquire) & EV_DISCONNECT != 0 {
                return Poll::Ready(Err(PipeError::Disconnected));
            }
            if state.ring.head.load(Ordering::Acquire) != tail {
                return Poll::Ready(Ok(()));
            }
            if !state.ring.active.load(Ordering::Acquire) {
                return Poll::Ready(Err(stopped_error(state)));
            }
            Poll::Pending
        })
        .await?;

        // SAFETY: slot `tail` is filled, and the interrupt handler leaves it alone until `tail`
        // moves past it.
        unsafe {
            let slot = self.base.add(tail as usize * self.slot_size as usize);
            let header = (slot as *const u32).read();
            if header & SLOT_GAP != 0 {
                if header == SLOT_GAP {
                    // Nothing came in: done with the slot.
                    self.held = true;
                } else {
                    (slot as *mut u32).write(header & !SLOT_GAP);
                }
                return Err(PipeError::BadResponse);
            }
            self.held = true;
            self.last = Some(tail);
            let len = (header as usize).min(self.slot_size as usize - SLOT_HEADER);
            Ok(core::slice::from_raw_parts(slot.add(SLOT_HEADER), len))
        }
    }

    fn clear(&mut self, keep_last: bool) {
        // Free the slots up to `read`, and the one the caller has, but with `keep_last` none
        // from the packet `next` returned last on.
        if self.held {
            self.held = false;
            self.read = (self.read + 1) % self.slots;
        }
        let tail = match self.last {
            Some(last) if keep_last => last,
            _ => {
                self.last = None;
                self.read
            }
        };
        self.state().ring.tail.store(tail, Ordering::Release);
    }
}

impl<T: pipe::IsBulkOrIsochronous, D: pipe::IsIn, M: SharedRawMutex> Drop for IsoReader<'_, '_, T, D, M> {
    fn drop(&mut self) {
        let r = self.pipe.regs;
        let index = self.pipe.index;
        let state = self.state();
        critical_section::with(|_| {
            state.ring.active.store(false, Ordering::Release);
            // SAFETY: the interrupt handler can't run; with no buffer it discards what it receives.
            unsafe {
                *state.rx_buffer.get() = core::ptr::null_mut();
                *state.rx_capacity.get() = 0;
                *state.rx_count.get() = 0;
            }
            if r.hcchar(index).read().chena() {
                r.hcchar(index).modify(|w| {
                    w.set_chena(true);
                    w.set_chdis(true);
                });
            }
        });
        // The DMA writes to the ring until the channel has halted, which takes at most the rest
        // of the (micro)frame. The ring's borrow ends with this.
        if self.pipe.dma() {
            let start = embassy_time::Instant::now();
            while r.hcchar(index).read().chena() && start.elapsed() < embassy_time::Duration::from_millis(2) {}
        }
        if self.started && self.pipe.dma_mode() == DMA_DESC {
            // SAFETY: descriptor DMA mode has a frame list.
            unsafe { frame_list_update(&self.pipe.state, index, 0, 1, false) };
        }
        // Dropping the channel masks its interrupts and frees it.
    }
}

/// Bulk or isochronous OUT stream of the OTG host, see [`UsbPipe::into_writer`].
///
/// In descriptor DMA mode, the core sends on its own from a descriptor list that the stream
/// takes from the start of the ring (2 KB at high speed, 512 B at full speed, aligned to its
/// size), followed by a small buffer for empty packets, then the slots. Each slot takes the
/// bytes of one service interval plus 4, rounded up to a multiple of 32; the ring needs at
/// least 3. Sending starts once the queue is full, or on [`flush`](UsbPipeWriter::flush); the
/// interrupt handler arms the queued packets in batches of up to 8 service intervals and keeps
/// two batches armed, so up to 16 slots are in flight. It arms a batch as soon as the previous
/// one is sent, before the caller can queue into the slots that freed up: the ring should hold
/// another batch or more, 24 slots or more, or some service intervals get an empty packet, as
/// do those for which nothing is queued.
///
/// On a bulk pipe, and in slave and buffer DMA mode, each [`write`](UsbPipeWriter::write) is one
/// [`request_out`](UsbPipe::request_out), as with [`UsbPipeRequestWriter`](embassy_usb_driver::host::UsbPipeRequestWriter),
/// and [`write_with`](UsbPipeWriter::write_with) fills the packet at the start of the ring first.
///
/// Don't leak it with [`core::mem::forget`]: in descriptor DMA mode, the core keeps sending
/// from the ring until dropping the writer halts the channel, also after the borrow of the
/// ring ends.
///
/// `T` and `D` are the type parameters of the pipe it was made from: [`pipe::Bulk`] or
/// [`pipe::Isochronous`], and [`pipe::Out`].
pub struct OtgPipeWriter<'d, 'r, T, D, M = CriticalSectionRawMutex>
where
    T: pipe::IsBulkOrIsochronous,
    D: pipe::IsOut,
    M: SharedRawMutex,
{
    pipe: Channel<'d, T, D, M>,
    /// Descriptor DMA: the slots, and the descriptor list and empty-packet buffer before them.
    /// Null in the other modes.
    base: *mut u8,
    slot_size: u16,
    slots: u16,
    desc: *mut u32,
    n_desc: u16,
    discard: *mut u8,
    /// Bulk pipes, and slave and buffer DMA mode: the ring, where `write_with` fills a packet.
    /// Empty otherwise.
    scratch: &'r mut [u8],
    started: bool,
    _ring: PhantomData<&'r mut [u8]>,
}

// SAFETY: the ring is borrowed mutably for `'r`, and the channel is `Send`.
unsafe impl<T: pipe::IsBulkOrIsochronous, D: pipe::IsOut, M: SharedRawMutex + Send> Send
    for OtgPipeWriter<'_, '_, T, D, M>
{
}

impl<'d, 'r, T: pipe::IsBulkOrIsochronous, D: pipe::IsOut, M: SharedRawMutex> OtgPipeWriter<'d, 'r, T, D, M> {
    fn new(pipe: Channel<'d, T, D, M>, ring: &'r mut [u8]) -> Result<Self, HostError> {
        let mut stream = Self {
            pipe,
            base: core::ptr::null_mut(),
            slot_size: 0,
            slots: 0,
            desc: core::ptr::null_mut(),
            n_desc: 0,
            discard: core::ptr::null_mut(),
            scratch: &mut [],
            started: false,
            _ring: PhantomData,
        };
        if T::ep_type() != EndpointType::Isochronous || stream.pipe.dma_mode() != DMA_DESC {
            stream.scratch = ring;
            return Ok(stream);
        }
        let pipe = &stream.pipe;
        let slot_size = (SLOT_HEADER + pipe.iso_transfer_size() as usize).next_multiple_of(dcache::LINE);
        let n_desc = if pipe.high_speed() {
            DESC_LIST_HS
        } else {
            FRAME_LIST_LEN as u16
        };
        let step = pipe.interval_frames as usize;
        if step * desc_batch(pipe.interval_frames) as usize * DESC_STREAM_BATCHES as usize > n_desc as usize {
            return Err(HostError::Other("isochronous interval too long for descriptor DMA"));
        }
        // The descriptor list, aligned to its size, a cache line for empty packets, then the
        // slots.
        let list = n_desc as usize * 8;
        let skip = ring.as_ptr().align_offset(list);
        let head = skip + list + dcache::LINE;
        if ring.len() < head {
            return Err(HostError::InsufficientMemory);
        }
        let slots = ((ring.len() - head) / slot_size).min(u16::MAX as usize);
        if slots < 3 {
            return Err(HostError::InsufficientMemory);
        }
        stream.desc = ring[skip..].as_mut_ptr() as *mut u32;
        stream.discard = ring[skip + list..].as_mut_ptr();
        stream.base = ring[head..].as_mut_ptr();
        stream.slot_size = slot_size as u16;
        stream.slots = slots as u16;
        stream.n_desc = n_desc;
        // The ring is inactive: the stream fills it from slot 0 on until it starts.
        let ring = &stream.state().ring;
        ring.head.store(0, Ordering::Relaxed);
        ring.tail.store(0, Ordering::Relaxed);
        Ok(stream)
    }

    fn state(&self) -> &ChannelState {
        &self.pipe.state.channels[self.pipe.index]
    }

    async fn start(&mut self) -> Result<(), PipeError> {
        let ch = &mut self.pipe;
        if ch.is_removed() {
            return Err(PipeError::Disconnected);
        }
        ch.halt_channel().await?;
        let size = ch.iso_transfer_size();
        let dpid = ch.iso_dpid();
        ch.configure_channel(false, EndpointType::Isochronous, 1, size as u32, dpid);
        let (interval, r, index) = (ch.interval_frames, ch.regs, ch.index);
        let every = if ch.high_speed() {
            (interval as usize).div_ceil(8)
        } else {
            interval as usize
        };
        // SAFETY: descriptor DMA mode has a frame list.
        unsafe { frame_list_update(&ch.state, index, 0, every, true) };
        let (base, slot_size, slots, desc, n_desc, discard) = (
            self.base,
            self.slot_size,
            self.slots,
            self.desc,
            self.n_desc,
            self.discard,
        );
        let state = &self.pipe.state.channels[index];
        critical_section::with(|_| {
            let ring = &state.ring;
            // SAFETY: the ring is inactive, and the interrupt handler can't run. The stream
            // filled slots `0..head` before starting.
            unsafe {
                *ring.base.get() = base;
                *ring.slot_size.get() = slot_size;
                *ring.slots.get() = slots;
                *ring.transfer_size.get() = size;
                *ring.transactions.get() = 1;
                *ring.dpid.get() = dpid;
                *ring.interval.get() = interval;
                *ring.next_frame.get() = NO_FRAME;
                *ring.halting.get() = false;
                *ring.gap.get() = false;
                *ring.mode.get() = DMA_DESC;
                *ring.desc.get() = desc;
                *ring.n_desc.get() = n_desc;
                *ring.discard.get() = discard;
                *ring.batch.get() = desc_batch(interval);
                *ring.out.get() = true;
            }
            ring.active.store(true, Ordering::Release);
            // SAFETY: interrupts are disabled, so this runs as if in the handler.
            unsafe { ring_start_desc(r, index, ring) };
        });
        self.started = true;
        Ok(())
    }
}

impl<T: pipe::IsBulkOrIsochronous, D: pipe::IsOut, M: SharedRawMutex> UsbPipeWriter for OtgPipeWriter<'_, '_, T, D, M> {
    async fn write(&mut self, packet: &[u8]) -> Result<(), PipeError> {
        if self.base.is_null() {
            return self.pipe.request_out(packet, false).await;
        }
        self.write_with(packet.len(), |buf| {
            buf.copy_from_slice(packet);
            packet.len()
        })
        .await
    }

    async fn write_with(&mut self, max_len: usize, fill: impl FnOnce(&mut [u8]) -> usize) -> Result<(), PipeError> {
        if self.base.is_null() {
            let Some(buf) = self.scratch.get_mut(..max_len) else {
                return Err(PipeError::BufferOverflow);
            };
            let len = fill(buf).min(max_len);
            return self.pipe.request_out(&self.scratch[..len], false).await;
        }
        if max_len > self.slot_size as usize - SLOT_HEADER || max_len > self.pipe.iso_transfer_size() as usize {
            return Err(PipeError::BufferOverflow);
        }
        let slots = self.slots;
        let full = |s: &Self| {
            let ring = &s.state().ring;
            (ring.head.load(Ordering::Relaxed) + 1) % slots == ring.tail.load(Ordering::Acquire)
        };
        if !self.started && full(self) {
            self.start().await?;
        }
        poll_fn(|cx| {
            let state = self.state();
            state.waker.register(cx.waker());
            if self.pipe.is_removed() || state.result.load(Ordering::Acquire) & EV_DISCONNECT != 0 {
                return Poll::Ready(Err(PipeError::Disconnected));
            }
            if self.started && !state.ring.active.load(Ordering::Acquire) {
                return Poll::Ready(Err(stopped_error(state)));
            }
            if full(self) {
                return Poll::Pending;
            }
            Poll::Ready(Ok(()))
        })
        .await?;
        let ring = &self.state().ring;
        let head = ring.head.load(Ordering::Relaxed);
        // SAFETY: slot `head` is free: the interrupt handler doesn't touch it until `head` moves
        // past it, and `max_len` fits.
        unsafe {
            let slot = self.base.add(head as usize * self.slot_size as usize);
            let len = fill(core::slice::from_raw_parts_mut(slot.add(SLOT_HEADER), max_len)).min(max_len);
            (slot as *mut u32).write(len as u32);
            dcache::clean(slot, SLOT_HEADER + len);
        }
        ring.head.store((head + 1) % slots, Ordering::Release);
        Ok(())
    }

    async fn flush(&mut self) -> Result<(), PipeError> {
        if self.base.is_null() {
            // Each write is done once it returns.
            return Ok(());
        }
        let empty = |s: &Self| {
            let ring = &s.state().ring;
            ring.head.load(Ordering::Relaxed) == ring.tail.load(Ordering::Acquire)
        };
        if empty(self) {
            return Ok(());
        }
        if !self.started {
            self.start().await?;
        }
        poll_fn(|cx| {
            let state = self.state();
            state.waker.register(cx.waker());
            if self.pipe.is_removed() || state.result.load(Ordering::Acquire) & EV_DISCONNECT != 0 {
                return Poll::Ready(Err(PipeError::Disconnected));
            }
            if empty(self) {
                return Poll::Ready(Ok(()));
            }
            if !state.ring.active.load(Ordering::Acquire) {
                return Poll::Ready(Err(stopped_error(state)));
            }
            Poll::Pending
        })
        .await
    }
}

impl<T: pipe::IsBulkOrIsochronous, D: pipe::IsOut, M: SharedRawMutex> Drop for OtgPipeWriter<'_, '_, T, D, M> {
    fn drop(&mut self) {
        if !self.started {
            return;
        }
        let r = self.pipe.regs;
        let index = self.pipe.index;
        let state = self.state();
        critical_section::with(|_| {
            state.ring.active.store(false, Ordering::Release);
            if r.hcchar(index).read().chena() {
                r.hcchar(index).modify(|w| {
                    w.set_chena(true);
                    w.set_chdis(true);
                });
            }
        });
        // The DMA reads the ring until the channel has halted, which takes at most the rest of
        // the (micro)frame. The ring's borrow ends with this.
        let start = embassy_time::Instant::now();
        while r.hcchar(index).read().chena() && start.elapsed() < embassy_time::Duration::from_millis(2) {}
        // SAFETY: descriptor DMA mode has a frame list.
        unsafe { frame_list_update(&self.pipe.state, index, 0, 1, false) };
        // Dropping the channel masks its interrupts and frees it.
    }
}

/// Frame numbers wrap around at this (HFNUM.FRNUM).
const FRAME_MASK: u16 = 0x3fff;

/// Data cache maintenance for memory the core's DMA reads or writes.
///
/// Cortex-M7 and Cortex-M55 cores can have a data cache, which the DMA doesn't see. The
/// operations work on whole 32-byte lines, the line size of both, and do nothing while the
/// cache is off (SCB CCR.DC, which reads 0 on cores without one) or on other architectures.
mod dcache {
    /// Cache line size, and the alignment of what the DMA writes to.
    pub(super) const LINE: usize = 32;

    #[cfg(target_arch = "arm")]
    fn by_line(op: usize, ptr: *const u8, len: usize) {
        const CCR: *const u32 = 0xE000_ED14usize as _;
        // SAFETY: CCR is readable on every M-profile core, and the cache maintenance registers
        // exist where CCR.DC can be set.
        unsafe {
            if len == 0 || CCR.read_volatile() & (1 << 16) == 0 {
                return;
            }
            core::arch::asm!("dsb sy", options(nostack, preserves_flags));
            let end = ptr as usize + len;
            let mut addr = ptr as usize & !(LINE - 1);
            while addr < end {
                (op as *mut u32).write_volatile(addr as u32);
                addr += LINE;
            }
            core::arch::asm!("dsb sy", "isb", options(nostack, preserves_flags));
        }
    }

    /// Writes the lines covering `ptr..ptr + len` back to memory, so the DMA reads what the CPU
    /// wrote.
    pub(super) fn clean(ptr: *const u8, len: usize) {
        #[cfg(target_arch = "arm")]
        by_line(0xE000_EF68, ptr, len); // DCCMVAC
        #[cfg(not(target_arch = "arm"))]
        let _ = (ptr, len);
    }

    /// Discards the lines covering `ptr..ptr + len`, so the CPU reads what the DMA wrote. Other
    /// data in those lines is lost too.
    pub(super) fn invalidate(ptr: *const u8, len: usize) {
        #[cfg(target_arch = "arm")]
        by_line(0xE000_EF5C, ptr, len); // DCIMVAC
        #[cfg(not(target_arch = "arm"))]
        let _ = (ptr, len);
    }
}

/// Yield to the executor, allowing other tasks to run.
async fn yield_now() {
    let mut yielded = false;
    poll_fn(|cx| {
        if yielded {
            Poll::Ready(())
        } else {
            yielded = true;
            cx.waker().wake_by_ref();
            Poll::Pending
        }
    })
    .await
}

#[cfg(test)]
mod tests {
    extern crate std;

    use core::future::Future;
    use core::pin::pin;
    use core::task::{Context, Poll};
    use std::sync::Arc;
    use std::task::Wake;

    use embassy_usb_driver::{Direction, EndpointAddress, EndpointInterval};

    use super::*;

    #[derive(Default)]
    struct Woken(AtomicBool);

    impl Wake for Woken {
        fn wake(self: Arc<Self>) {
            self.0.store(true, Ordering::Relaxed);
        }
    }

    /// Wait for a packet of an isochronous stream, and let the interrupt handler handle what
    /// `event` sets in the registers. Nobody calls `wait_for_device_event`.
    fn stream_ends_on(event: fn(Otg)) {
        // The register block of the core, in RAM.
        let mut regs = std::vec![0u32; 0x1000 / 4];
        let regs = unsafe { Otg::from_ptr(regs.as_mut_ptr() as *mut ()) };
        let storage = HostStateStorage::<2>::new(CriticalSectionRawMutex::new());
        let state = storage.as_host_state();
        let alloc = OtgHostAllocator {
            regs,
            state: state.clone(),
        };
        let endpoint = EndpointInfo::new(
            EndpointAddress::from_parts(1, Direction::In),
            EndpointType::Isochronous,
            64,
            EndpointInterval::from_ms(1),
        );
        let pipe = alloc
            .alloc_pipe::<pipe::Isochronous, pipe::In>(1, &endpoint, None)
            .unwrap();
        let mut ring = std::vec![0u32; 256];
        let ring = unsafe { core::slice::from_raw_parts_mut(ring.as_mut_ptr() as *mut u8, 1024) };
        let mut stream = pipe.into_reader(ring).unwrap();

        let woken = Arc::new(Woken::default());
        let waker = woken.clone().into();
        let mut cx = Context::from_waker(&waker);
        let mut next = pin!(stream.next());
        assert!(next.as_mut().poll(&mut cx).is_pending());

        // An interrupt without news of the port does not end the stream.
        unsafe { on_host_interrupt(regs, &state) };
        assert!(next.as_mut().poll(&mut cx).is_pending());
        woken.0.store(false, Ordering::Relaxed);

        event(regs);
        unsafe { on_host_interrupt(regs, &state) };
        assert!(woken.0.load(Ordering::Relaxed));
        assert!(matches!(
            next.as_mut().poll(&mut cx),
            Poll::Ready(Err(PipeError::Disconnected))
        ));
        // `wait_for_device_event` still gets to know.
        assert_ne!(
            state.fields.port_event.load(Ordering::Relaxed) & PORT_EVENT_DISCONNECTED,
            0
        );
    }

    #[test]
    fn a_disconnect_ends_a_stream() {
        stream_ends_on(|r| r.gintsts().write(|w| w.set_discint(true)));
    }

    #[test]
    fn a_disabled_port_ends_a_stream() {
        stream_ends_on(|r| {
            r.hprt().write(|w| w.set_penchng(true));
            r.gintsts().write(|w| w.set_hprtint(true));
        });
    }

    #[test]
    fn service_frames_keep_their_phase() {
        assert_eq!(service_frame(100, 100, 8), 100);
        assert_eq!(service_frame(108, 101, 8), 108);
        // Missed: the next interval.
        assert_eq!(service_frame(100, 101, 8), 108);
        assert_eq!(service_frame(100, 108, 8), 108);
        assert_eq!(service_frame(100, 101, 1), 101);
        // Over the wrap of the frame number.
        assert_eq!(service_frame(3, FRAME_MASK - 1, 8), 3);
        assert_eq!(service_frame(FRAME_MASK - 3, 0, 8), 4);
        // Missed by more than half the frame numbers: not ahead by the rest.
        for late in [0x1fff, 0x2000, 0x2001, 0x3000] {
            let frame = service_frame(100, 100 + late, 8);
            assert!(frame.wrapping_sub(100 + late) & FRAME_MASK < 8);
            assert_eq!(frame % 8, 100 % 8);
        }
    }
}
