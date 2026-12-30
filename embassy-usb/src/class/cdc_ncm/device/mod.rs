//! CDC-NCM class implementation, aka Ethernet over USB.
//!
//! # Compatibility
//!
//! Windows: NOT supported in Windows 10 (though there's apparently a driver you can install?). Supported out of the box in Windows 11.
//!
//! Linux: Well-supported since forever.
//!
//! macOS: Supported. We declare the D0 `bmNetworkCapabilities` bit with no actual filtering,
//! otherwise macOS intermittently leaves the data interface disabled (Apple bug r.170072016).
//!
//! Android: Support for CDC-NCM is spotty and varies across manufacturers.
//!
//! - On Pixel 4a, it refused to work on Android 11, worked on Android 12.
//! - if the host's MAC address has the "locally-administered" bit set (bit 1 of first byte),
//!   it doesn't work! The "Ethernet tethering" option in settings doesn't get enabled.
//!   This is due to regex spaghetti: <https://android.googlesource.com/platform/frameworks/base/+/refs/tags/android-mainline-12.0.0_r84/core/res/res/values/config.xml#417>
//!   and this nonsense in the linux kernel: <https://github.com/torvalds/linux/blob/c00c5e1d157bec0ef0b0b59aa5482eb8dc7e8e49/drivers/net/usb/usbnet.c#L1751-L1757>

use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicU16, AtomicU32, Ordering};

use crate::control::{self, InResponse, OutResponse, Recipient, Request, RequestType};
use crate::driver::{Driver, Endpoint, EndpointError, EndpointIn, EndpointOut, EndpointReader, EndpointWriter};
use crate::types::{InterfaceNumber, StringIndex};
use crate::{Builder, EndpointOptions, Handler, InterfaceHandler};

pub mod embassy_net;

/// This should be used as `device_class` when building the `UsbDevice`.
pub const USB_CLASS_CDC: u8 = 0x02;

const USB_CLASS_CDC_DATA: u8 = 0x0a;
const CDC_SUBCLASS_NCM: u8 = 0x0d;

const CDC_PROTOCOL_NONE: u8 = 0x00;
const CDC_PROTOCOL_NTB: u8 = 0x01;

const CS_INTERFACE: u8 = 0x24;
const CDC_TYPE_HEADER: u8 = 0x00;
const CDC_TYPE_UNION: u8 = 0x06;
const CDC_TYPE_ETHERNET: u8 = 0x0F;
const CDC_TYPE_NCM: u8 = 0x1A;

const REQ_SEND_ENCAPSULATED_COMMAND: u8 = 0x00;
//const REQ_GET_ENCAPSULATED_COMMAND: u8 = 0x01;
//const REQ_SET_ETHERNET_MULTICAST_FILTERS: u8 = 0x40;
//const REQ_SET_ETHERNET_POWER_MANAGEMENT_PATTERN_FILTER: u8 = 0x41;
//const REQ_GET_ETHERNET_POWER_MANAGEMENT_PATTERN_FILTER: u8 = 0x42;
const REQ_SET_ETHERNET_PACKET_FILTER: u8 = 0x43;
//const REQ_GET_ETHERNET_STATISTIC: u8 = 0x44;
const REQ_GET_NTB_PARAMETERS: u8 = 0x80;
//const REQ_GET_NET_ADDRESS: u8 = 0x81;
//const REQ_SET_NET_ADDRESS: u8 = 0x82;
//const REQ_GET_NTB_FORMAT: u8 = 0x83;
//const REQ_SET_NTB_FORMAT: u8 = 0x84;
//const REQ_GET_NTB_INPUT_SIZE: u8 = 0x85;
const REQ_SET_NTB_INPUT_SIZE: u8 = 0x86;
//const REQ_GET_MAX_DATAGRAM_SIZE: u8 = 0x87;
//const REQ_SET_MAX_DATAGRAM_SIZE: u8 = 0x88;
//const REQ_GET_CRC_MODE: u8 = 0x89;
//const REQ_SET_CRC_MODE: u8 = 0x8A;

//const NOTIF_MAX_PACKET_SIZE: u16 = 8;
//const NOTIF_POLL_INTERVAL: u8 = 20;

/// bmNetworkCapabilities D0. Claiming it also works around a macOS bug (Apple's r.170072016) that
/// leaves the data interface disabled if the function declares no capabilities.
const NCAP_ETH_PACKET_FILTER: u8 = 1 << 0;

/// The smallest maximum NTB size a function may have (CDC NCM 1.0, §6.2.1).
const NTB_MIN_SIZE: usize = 2048;
/// The largest NTB16, whose lengths are 16-bit, rounded down to a multiple of 4.
const NTB16_MAX_SIZE: usize = 0xfffc;
/// The ring size of [`State`] by default: two NTBs of 2048 bytes, and a cache line to align them to.
pub const DEFAULT_RING_SIZE: usize = 2 * NTB_MIN_SIZE + 32;
/// The most datagrams in an NTB that the class sends.
const MAX_DATAGRAMS: usize = 32;
const NTH16_LEN: usize = 12;

/// The NTB size that a ring of `ring_len` bytes holds two of: whole high-speed packets, as the
/// endpoint reader receives whole packets, so that it doesn't split an NTB of this size in two.
const fn ntb_size(ring_len: usize) -> usize {
    const PACKET: usize = 512;
    let size = (ring_len - 32) / 2;
    let size = if size > NTB16_MAX_SIZE { NTB16_MAX_SIZE } else { size };
    size / PACKET * PACKET
}

/// The length of an NDP16 with `count` datagrams, and the entry that ends them.
const fn ndp16_len(count: usize) -> usize {
    8 + 4 * (count + 1)
}

type Reader<'d, D> = <<D as Driver<'d>>::EndpointOut as EndpointOut>::Reader<'d>;
type Writer<'d, D> = <<D as Driver<'d>>::EndpointIn as EndpointIn>::Writer<'d>;
const SIG_NTH: u32 = 0x484d_434e;
const SIG_NDP_NO_FCS: u32 = 0x304d_434e;
const SIG_NDP_WITH_FCS: u32 = 0x314d_434e;

const ALTERNATE_SETTING_DISABLED: u8 = 0x00;
const ALTERNATE_SETTING_ENABLED: u8 = 0x01;

struct NtbParameters {
    length: u16,
    formats_supported: u16,
    in_params: NtbParametersDir,
    out_params: NtbParametersDir,
}

impl NtbParameters {
    const LEN: usize = 28;

    /// The NTB Parameter Structure (CDC NCM 1.0, §6.2.1): each field little-endian.
    fn to_le_bytes(&self) -> [u8; Self::LEN] {
        let mut bytes = [0; Self::LEN];
        let mut at = 0;
        let mut put = |field: &[u8]| {
            bytes[at..at + field.len()].copy_from_slice(field);
            at += field.len();
        };
        put(&self.length.to_le_bytes());
        put(&self.formats_supported.to_le_bytes());
        for dir in [&self.in_params, &self.out_params] {
            put(&dir.max_size.to_le_bytes());
            put(&dir.divisor.to_le_bytes());
            put(&dir.payload_remainder.to_le_bytes());
            put(&dir.out_alignment.to_le_bytes());
            put(&dir.max_datagram_count.to_le_bytes());
        }
        bytes
    }
}

struct NtbParametersDir {
    max_size: u32,
    divisor: u16,
    payload_remainder: u16,
    out_alignment: u16,
    max_datagram_count: u16,
}

/// Configuration for [`CdcNcmClass`].
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct Config {
    /// MAC address of the host side of the link, reported to the host.
    pub mac_address: [u8; 6],
    /// Options for the bulk OUT endpoint, which receives the packets the host sends.
    pub out_endpoint_options: EndpointOptions,
    /// Options for the bulk IN endpoint, which sends packets to the host.
    pub in_endpoint_options: EndpointOptions,
    /// The most datagrams the host may put in one NTB it sends, at least 1. 1 by default.
    ///
    /// More let the host send several packets per USB transfer. But Linux then holds each NTB
    /// for up to `tx_timer_usecs` (400 µs by default) to fill it: each packet to the device,
    /// TCP ACKs too, arrives that much later. With TCP from the device to the host, that can
    /// halve the throughput, for a gain of about 10% the other way. The device always puts as
    /// many packets in its NTBs as it has queued.
    pub out_max_datagrams: u16,
}

impl Config {
    /// Create a configuration with the given MAC address and default endpoint options.
    pub const fn new(mac_address: [u8; 6]) -> Self {
        Self {
            mac_address,
            out_endpoint_options: EndpointOptions::new(),
            in_endpoint_options: EndpointOptions::new(),
            out_max_datagrams: 1,
        }
    }
}

/// Internal state for the CDC-NCM class.
///
/// `RING` is the size of each of the two rings that the NTBs are received into and sent from:
/// they hold two NTBs each, so that the driver can receive or send one while the class works on
/// the other, and a cache line to align them to. The NTBs are `(RING - 32) / 2` bytes rounded
/// down to a multiple of 512, at least 2048, at most 65024. Bigger NTBs carry more datagrams per USB transfer. With a driver that
/// moves the data by DMA, the `State` must be in memory that the DMA reaches.
pub struct State<'a, const RING: usize = DEFAULT_RING_SIZE> {
    control: MaybeUninit<Control<'a>>,
    shared: ControlShared,
    rx_ring: [u8; RING],
    tx_ring: [u8; RING],
}

impl<'a, const RING: usize> Default for State<'a, RING> {
    fn default() -> Self {
        Self::new()
    }
}

impl<'a, const RING: usize> State<'a, RING> {
    /// Create a new `State`.
    pub fn new() -> Self {
        const { core::assert!(RING >= DEFAULT_RING_SIZE, "the rings must hold two NTBs of 2048 bytes") };
        Self {
            control: MaybeUninit::uninit(),
            shared: ControlShared {
                mac_addr: [0; 6],
                ntb_size: ntb_size(RING),
                out_max_datagrams: 1,
                in_max_size: AtomicU32::new(ntb_size(RING) as u32),
                in_max_datagrams: AtomicU16::new(0),
            },
            rx_ring: [0; RING],
            tx_ring: [0; RING],
        }
    }
}

/// Shared data between Control and `CdcAcmClass`
struct ControlShared {
    mac_addr: [u8; 6],
    /// The size of the NTBs in both directions.
    ntb_size: usize,
    /// See [`Config::out_max_datagrams`].
    out_max_datagrams: u16,
    /// The largest IN NTB and the most datagrams in it that the host takes, from
    /// SET_NTB_INPUT_SIZE. 0 datagrams for no limit.
    in_max_size: AtomicU32,
    in_max_datagrams: AtomicU16,
}

impl ControlShared {
    fn reset_input_size(&self) {
        self.in_max_size.store(self.ntb_size as u32, Ordering::Relaxed);
        self.in_max_datagrams.store(0, Ordering::Relaxed);
    }
}

struct Control<'a> {
    mac_addr_string: StringIndex,
    shared: &'a ControlShared,
    mac_addr_str: [u8; 12],
    comm_if: InterfaceNumber,
    data_if: InterfaceNumber,
}

impl<'d> Handler for Control<'d> {
    fn reset(&mut self) {
        self.shared.reset_input_size();
    }

    fn set_alternate_setting(&mut self, iface: InterfaceNumber, alternate_setting: u8) {
        if iface != self.data_if {
            return;
        }

        match alternate_setting {
            ALTERNATE_SETTING_ENABLED => info!("ncm: interface enabled"),
            ALTERNATE_SETTING_DISABLED => info!("ncm: interface disabled"),
            _ => unreachable!(),
        }
    }

    fn control_out(&mut self, req: control::Request, data: &[u8]) -> Option<OutResponse> {
        if (req.request_type, req.recipient, req.index)
            != (RequestType::Class, Recipient::Interface, self.comm_if.0 as u16)
        {
            return None;
        }

        match req.request {
            REQ_SEND_ENCAPSULATED_COMMAND => {
                // We don't actually support encapsulated commands but pretend we do for standards
                // compatibility.
                Some(OutResponse::Accepted)
            }
            REQ_SET_ETHERNET_PACKET_FILTER => {
                // Inhibiting packets is optional per [USBECM12], so we accept any filter, keep
                // forwarding everything, and leave the host to filter in software.
                if req.length != 0 {
                    return Some(OutResponse::Rejected);
                }
                info!("ncm: host set packet filter to {:04x}", req.value);
                Some(OutResponse::Accepted)
            }
            REQ_SET_NTB_INPUT_SIZE => {
                // dwNtbInMaxSize, then optionally wNtbInMaxDatagrams and a reserved field
                // (CDC NCM 1.0, §6.2.7).
                let (size, datagrams) = match data.len() {
                    4 => (u32::from_le_bytes(data[0..4].try_into().unwrap()), 0),
                    8 => (
                        u32::from_le_bytes(data[0..4].try_into().unwrap()),
                        u16::from_le_bytes(data[4..6].try_into().unwrap()),
                    ),
                    _ => return Some(OutResponse::Rejected),
                };
                if (size as usize) < NTB_MIN_SIZE {
                    return Some(OutResponse::Rejected);
                }
                let size = size.min(self.shared.ntb_size as u32);
                info!(
                    "ncm: host takes IN NTBs of up to {} bytes, {} datagrams",
                    size, datagrams
                );
                self.shared.in_max_size.store(size, Ordering::Relaxed);
                self.shared.in_max_datagrams.store(datagrams, Ordering::Relaxed);
                Some(OutResponse::Accepted)
            }
            _ => Some(OutResponse::Rejected),
        }
    }

    fn control_in<'a>(&'a mut self, req: Request, buf: &'a mut [u8]) -> Option<InResponse<'a>> {
        if (req.request_type, req.recipient, req.index)
            != (RequestType::Class, Recipient::Interface, self.comm_if.0 as u16)
        {
            return None;
        }

        match req.request {
            REQ_GET_NTB_PARAMETERS => {
                let res = NtbParameters {
                    length: NtbParameters::LEN as _,
                    formats_supported: 1, // only 16bit,
                    in_params: NtbParametersDir {
                        max_size: self.shared.ntb_size as _,
                        divisor: 4,
                        payload_remainder: 0,
                        out_alignment: 4,
                        max_datagram_count: 0, // not used
                    },
                    out_params: NtbParametersDir {
                        max_size: self.shared.ntb_size as _,
                        divisor: 4,
                        payload_remainder: 0,
                        out_alignment: 4,
                        max_datagram_count: self.shared.out_max_datagrams,
                    },
                };
                let bytes = res.to_le_bytes();
                let Some(buf) = buf.get_mut(..bytes.len()) else {
                    warn!("Control buffer too small for the NTB parameters.");
                    return Some(InResponse::Rejected);
                };
                buf.copy_from_slice(&bytes);
                Some(InResponse::Accepted(buf))
            }
            _ => Some(InResponse::Rejected),
        }
    }

    fn get_string(&mut self, index: StringIndex, _lang_id: u16) -> Option<&str> {
        if index == self.mac_addr_string {
            let mac_addr = self.shared.mac_addr;
            let s = &mut self.mac_addr_str;
            for i in 0..12 {
                let n = (mac_addr[i / 2] >> ((1 - i % 2) * 4)) & 0xF;
                s[i] = match n {
                    0x0..=0x9 => b'0' + n,
                    0xA..=0xF => b'A' + n - 0xA,
                    _ => unreachable!(),
                }
            }

            Some(unsafe { core::str::from_utf8_unchecked(s) })
        } else {
            None
        }
    }
}

impl<'d> InterfaceHandler for Control<'d> {
    fn owns(&self, iface: InterfaceNumber) -> bool {
        iface == self.comm_if || iface == self.data_if
    }
}

/// CDC-NCM class
pub struct CdcNcmClass<'d, D: Driver<'d>> {
    comm_if: InterfaceNumber,
    comm_ep: D::EndpointIn,

    read_ep: Reader<'d, D>,
    write_ep: Writer<'d, D>,

    shared: &'d ControlShared,
}

impl<'d, D: Driver<'d>> CdcNcmClass<'d, D> {
    /// Create a new CDC NCM class.
    pub fn new<const RING: usize>(
        builder: &mut Builder<'d, D>,
        state: &'d mut State<'d, RING>,
        config: Config,
    ) -> Self {
        let Config {
            mac_address,
            out_endpoint_options,
            in_endpoint_options,
            out_max_datagrams,
        } = config;
        state.shared.mac_addr = mac_address;
        state.shared.out_max_datagrams = out_max_datagrams.max(1);

        let mut func = builder.function(USB_CLASS_CDC, CDC_SUBCLASS_NCM, CDC_PROTOCOL_NONE);

        // Control interface
        let mut iface = func.interface();
        let mac_addr_string = iface.string();
        let comm_if = iface.interface_number();
        let mut alt = iface.alt_setting(USB_CLASS_CDC, CDC_SUBCLASS_NCM, CDC_PROTOCOL_NONE, None);

        alt.descriptor(
            CS_INTERFACE,
            &[
                CDC_TYPE_HEADER, // bDescriptorSubtype
                0x10,
                0x01, // bcdCDC (1.10)
            ],
        );
        alt.descriptor(
            CS_INTERFACE,
            &[
                CDC_TYPE_UNION,        // bDescriptorSubtype
                comm_if.into(),        // bControlInterface
                u8::from(comm_if) + 1, // bSubordinateInterface
            ],
        );
        alt.descriptor(
            CS_INTERFACE,
            &[
                CDC_TYPE_ETHERNET,      // bDescriptorSubtype
                mac_addr_string.into(), // iMACAddress
                0,                      // bmEthernetStatistics
                0,                      // |
                0,                      // |
                0,                      // |
                0xea,                   // wMaxSegmentSize = 1514
                0x05,                   // |
                0,                      // wNumberMCFilters
                0,                      // |
                0,                      // bNumberPowerFilters
            ],
        );
        alt.descriptor(
            CS_INTERFACE,
            &[
                CDC_TYPE_NCM,           // bDescriptorSubtype
                0x00,                   // bcdNCMVersion
                0x01,                   // |
                NCAP_ETH_PACKET_FILTER, // bmNetworkCapabilities
            ],
        );

        let comm_ep = alt.endpoint_interrupt_in(None, 8, 255);

        // Data interface
        let mut iface = func.interface();
        let data_if = iface.interface_number();
        let _alt = iface.alt_setting(USB_CLASS_CDC_DATA, 0x00, CDC_PROTOCOL_NTB, None);
        let mut alt = iface.alt_setting(USB_CLASS_CDC_DATA, 0x00, CDC_PROTOCOL_NTB, None);
        let read_ep = alt.endpoint_bulk_out(None, out_endpoint_options);
        let write_ep = alt.endpoint_bulk_in(None, in_endpoint_options);

        drop(func);

        let State {
            control,
            shared,
            rx_ring,
            tx_ring,
        } = state;
        let shared = &*shared;
        let control = control.write(Control {
            mac_addr_string,
            shared,
            mac_addr_str: [0; 12],
            comm_if,
            data_if,
        });
        builder.interface_handler(control);

        CdcNcmClass {
            comm_if,
            comm_ep,
            read_ep: read_ep.into_reader(rx_ring, shared.ntb_size),
            write_ep: write_ep.into_writer(tx_ring),
            shared,
        }
    }

    /// Split the class into a sender and receiver.
    ///
    /// This allows concurrently sending and receiving packets from separate tasks.
    pub fn split(self) -> (Sender<'d, D>, Receiver<'d, D>) {
        (
            Sender {
                write_ep: self.write_ep,
                seq: 0,
                shared: self.shared,
            },
            Receiver {
                comm_if: self.comm_if,
                comm_ep: self.comm_ep,
                read_ep: self.read_ep,
                cursor: None,
            },
        )
    }
}

/// An NTB16 being built: the datagrams one after the other after the NTH, each on a multiple of
/// 4 bytes, and the NDP after them, once their number is known.
pub struct NtbWriter<'a> {
    buf: &'a mut [u8],
    /// Where the last datagram ends.
    end: usize,
    entries: [(u16, u16); MAX_DATAGRAMS],
    count: usize,
    max_count: usize,
}

impl<'a> NtbWriter<'a> {
    fn new(buf: &'a mut [u8], max_count: usize) -> Self {
        Self {
            buf,
            end: NTH16_LEN,
            entries: [(0, 0); MAX_DATAGRAMS],
            count: 0,
            max_count: max_count.min(MAX_DATAGRAMS),
        }
    }

    /// The length of the longest datagram that an NTB of `size` bytes holds alone.
    fn max_datagram_len(size: usize) -> usize {
        (size - ndp16_len(1)) / 4 * 4 - NTH16_LEN
    }

    /// Adds `datagram` to the NTB. Returns false, and adds nothing, if it doesn't fit, or is
    /// empty: an empty one would end the datagrams.
    pub fn push(&mut self, datagram: &[u8]) -> bool {
        let at = self.end.next_multiple_of(4);
        let end = at + datagram.len();
        if datagram.is_empty()
            || self.count == self.max_count
            || end.next_multiple_of(4) + ndp16_len(self.count + 1) > self.buf.len()
        {
            return false;
        }
        self.buf[self.end..at].fill(0);
        self.buf[at..end].copy_from_slice(datagram);
        self.entries[self.count] = (at as u16, datagram.len() as u16);
        self.count += 1;
        self.end = end;
        true
    }

    /// The number of datagrams in the NTB.
    pub fn len(&self) -> usize {
        self.count
    }

    /// Whether the NTB holds no datagram.
    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// Writes the NTH and the NDP, and returns the length of the NTB.
    fn finish(self, seq: u16) -> usize {
        let ndp = self.end.next_multiple_of(4);
        let ndp_len = ndp16_len(self.count);
        let len = ndp + ndp_len;
        let buf = &mut self.buf[..len];
        buf[self.end..ndp].fill(0);

        buf[0..4].copy_from_slice(&SIG_NTH.to_le_bytes());
        buf[4..6].copy_from_slice(&(NTH16_LEN as u16).to_le_bytes()); // wHeaderLength
        buf[6..8].copy_from_slice(&seq.to_le_bytes()); // wSequence
        buf[8..10].copy_from_slice(&(len as u16).to_le_bytes()); // wBlockLength
        buf[10..12].copy_from_slice(&(ndp as u16).to_le_bytes()); // wNdpIndex

        let ndp = &mut buf[ndp..];
        ndp[0..4].copy_from_slice(&SIG_NDP_NO_FCS.to_le_bytes());
        ndp[4..6].copy_from_slice(&(ndp_len as u16).to_le_bytes()); // wLength
        ndp[6..8].fill(0); // wNextNdpIndex
        let (entries, _) = ndp[8..].as_chunks_mut::<4>();
        // The entries, then the one that ends the datagrams.
        let datagrams = self.entries[..self.count].iter().copied().chain([(0, 0)]);
        for ((index, len), entry) in datagrams.zip(entries) {
            entry[0..2].copy_from_slice(&index.to_le_bytes()); // wDatagramIndex
            entry[2..4].copy_from_slice(&len.to_le_bytes()); // wDatagramLength
        }
        len
    }
}

/// CDC NCM class packet sender.
///
/// You can obtain a `Sender` with [`CdcNcmClass::split`]
pub struct Sender<'d, D: Driver<'d>> {
    write_ep: Writer<'d, D>,
    seq: u16,
    shared: &'d ControlShared,
}

impl<'d, D: Driver<'d>> Sender<'d, D> {
    /// The size of the next NTB, below what the host takes: an NTB of exactly that size would end
    /// its transfer without a ZLP, and one is always sent after a whole number of packets.
    fn ntb_capacity(&self) -> usize {
        self.shared.in_max_size.load(Ordering::Relaxed) as usize - 1
    }

    /// The length of the longest packet that [`write_packet`](Self::write_packet) sends.
    pub fn max_packet_len(&self) -> usize {
        NtbWriter::max_datagram_len(self.ntb_capacity())
    }

    /// Write a packet.
    ///
    /// This waits until the packet is successfully stored in the CDC-NCM endpoint buffers.
    pub async fn write_packet(&mut self, data: &[u8]) -> Result<(), EndpointError> {
        if data.len() > self.max_packet_len() {
            return Err(EndpointError::BufferOverflow);
        }
        self.write_packets(|ntb| {
            ntb.push(data);
        })
        .await
    }

    /// Write several packets in one NTB: `fill` [`push`](NtbWriter::push)es as many as fit.
    ///
    /// The host gets them in one USB transfer, which costs less than one per packet on both sides.
    pub async fn write_packets(&mut self, fill: impl FnOnce(&mut NtbWriter<'_>)) -> Result<(), EndpointError> {
        let seq = self.seq;
        self.seq = self.seq.wrapping_add(1);
        let size = self.ntb_capacity();
        let max_datagrams = match self.shared.in_max_datagrams.load(Ordering::Relaxed) {
            0 => MAX_DATAGRAMS,
            n => usize::from(n),
        };

        // Build the NTB where the driver sends it from, and send it as one transfer, which ends
        // with a short packet or a ZLP.
        self.write_ep
            .write_with(size, true, |buf| {
                let mut ntb = NtbWriter::new(buf, max_datagrams);
                fill(&mut ntb);
                ntb.finish(seq)
            })
            .await
    }
}

/// Where the next datagram of an NTB is: its entry in an NDP.
#[derive(Clone, Copy)]
struct Cursor {
    ndp: usize,
    entry: usize,
    /// The number of NDPs so far, to stop at a loop of them.
    ndps: u8,
}

fn le_u16(buf: &[u8], at: usize) -> Option<usize> {
    Some(u16::from_le_bytes(buf.get(at..at + 2)?.try_into().unwrap()).into())
}

impl Cursor {
    /// The first datagram of `ntb`, or `None` if its NTH is not valid.
    fn new(ntb: &[u8]) -> Option<Self> {
        let Some(nth) = ntb.get(..NTH16_LEN) else {
            warn!("Received too short NTB");
            return None;
        };
        let sig = u32::from_le_bytes(nth[0..4].try_into().unwrap());
        if sig != SIG_NTH {
            warn!("Received bad NTH sig.");
            return None;
        }
        Self::at_ndp(ntb, le_u16(nth, 10)?, 0)
    }

    fn at_ndp(ntb: &[u8], ndp: usize, ndps: u8) -> Option<Self> {
        if ndps == 8 {
            warn!("NTB with more than 8 NDPs.");
            return None;
        }
        let Some(header) = ntb.get(ndp..ndp + 8) else {
            warn!("NTH has an NDP pointer out of range.");
            return None;
        };
        let sig = u32::from_le_bytes(header[0..4].try_into().unwrap());
        if sig != SIG_NDP_NO_FCS && sig != SIG_NDP_WITH_FCS {
            warn!("Received bad NDP sig.");
            return None;
        }
        Some(Self {
            ndp,
            entry: ndp + 8,
            ndps: ndps + 1,
        })
    }

    /// The next datagram of `ntb`, or `None` once there is none.
    fn next<'a>(&mut self, ntb: &'a [u8]) -> Option<&'a [u8]> {
        loop {
            let ndp_end = self.ndp + le_u16(ntb, self.ndp + 4)?;
            // An entry with a zero index or length ends the datagrams, and so does the NDP's end.
            let (index, len) = if self.entry + 4 <= ndp_end {
                (le_u16(ntb, self.entry)?, le_u16(ntb, self.entry + 2)?)
            } else {
                (0, 0)
            };
            self.entry += 4;
            if index == 0 || len == 0 {
                let next = le_u16(ntb, self.ndp + 6)?;
                if next == 0 {
                    return None;
                }
                *self = Self::at_ndp(ntb, next, self.ndps)?;
                continue;
            }
            let datagram = ntb.get(index..index + len);
            if datagram.is_none() {
                warn!("NDP has a datagram pointer out of range.");
            }
            return datagram;
        }
    }
}

/// CDC NCM class packet receiver.
///
/// You can obtain a `Receiver` with [`CdcNcmClass::split`]
pub struct Receiver<'d, D: Driver<'d>> {
    comm_if: InterfaceNumber,
    comm_ep: D::EndpointIn,
    read_ep: Reader<'d, D>,
    /// The next datagram of the NTB that the reader holds, if it has more.
    cursor: Option<Cursor>,
}

impl<'d, D: Driver<'d>> Receiver<'d, D> {
    /// Write a network packet.
    ///
    /// This waits until a packet is successfully received from the endpoint buffers.
    pub async fn read_packet(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        loop {
            if self.cursor.is_none() {
                // The NTB stays in the reader's ring until its datagrams are taken.
                let ntb = self.read_ep.next().await?;
                self.cursor = Cursor::new(ntb);
                if self.cursor.is_none() {
                    self.read_ep.clear(false);
                    continue;
                }
            }
            let ntb = self.read_ep.last().unwrap_or(&[]);
            let Some(datagram) = self.cursor.as_mut().and_then(|cursor| cursor.next(ntb)) else {
                self.cursor = None;
                self.read_ep.clear(false);
                continue;
            };
            let Some(buf) = buf.get_mut(..datagram.len()) else {
                warn!("Received datagram longer than the buffer, dropped.");
                continue;
            };
            buf.copy_from_slice(datagram);
            return Ok(datagram.len());
        }
    }

    /// Waits for the USB host to enable this interface
    pub async fn wait_connection(&mut self) -> Result<(), EndpointError> {
        // What is left of an NTB is from before.
        self.cursor = None;
        self.read_ep.clear(false);
        loop {
            self.read_ep.wait_enabled().await;
            self.comm_ep.wait_enabled().await;

            let buf = [
                0xA1, //bmRequestType
                0x00, //bNotificationType = NETWORK_CONNECTION
                0x01, // wValue = connected
                0x00,
                self.comm_if.into(), // wIndex = communication interface
                0x00,
                0x00, // wLength
                0x00,
            ];
            match self.comm_ep.write_transfer(&buf, false).await {
                Ok(()) => break, // Done!
                Err(_) => {}     // Got disabled again, wait again.
            }
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::vec;
    use std::vec::Vec;

    use embassy_futures::block_on;

    use super::*;
    use crate::device::test_utils::{TestDriver, TestEndpoint, TestIo};
    use crate::driver::{EndpointError, EndpointType};

    const RING: usize = DEFAULT_RING_SIZE;
    const NTB: usize = ntb_size(RING);

    fn shared() -> ControlShared {
        ControlShared {
            mac_addr: [0; 6],
            ntb_size: NTB,
            out_max_datagrams: 1,
            in_max_size: AtomicU32::new(NTB as u32),
            in_max_datagrams: AtomicU16::new(0),
        }
    }

    /// An NTB16 as a host sends it: NDPs at the given offsets, each with the given datagrams
    /// (offset, length), and the next NDP chained after it. Datagram bytes count from 0.
    fn ntb_with(ndps: &[(usize, &[(usize, usize)])], block: usize) -> Vec<u8> {
        let mut ntb = vec![0; block];
        ntb[0..4].copy_from_slice(&SIG_NTH.to_le_bytes());
        ntb[4..6].copy_from_slice(&12u16.to_le_bytes()); // wHeaderLength
        ntb[8..10].copy_from_slice(&(block as u16).to_le_bytes()); // wBlockLength
        ntb[10..12].copy_from_slice(&(ndps[0].0 as u16).to_le_bytes()); // wNdpIndex
        for (n, &(ndp, datagrams)) in ndps.iter().enumerate() {
            let next = ndps.get(n + 1).map_or(0, |next| next.0);
            ntb[ndp..ndp + 4].copy_from_slice(&SIG_NDP_NO_FCS.to_le_bytes());
            ntb[ndp + 4..ndp + 6].copy_from_slice(&(ndp16_len(datagrams.len()) as u16).to_le_bytes());
            ntb[ndp + 6..ndp + 8].copy_from_slice(&(next as u16).to_le_bytes());
            for (k, &(index, len)) in datagrams.iter().enumerate() {
                let entry = ndp + 8 + 4 * k;
                ntb[entry..entry + 2].copy_from_slice(&(index as u16).to_le_bytes());
                ntb[entry + 2..entry + 4].copy_from_slice(&(len as u16).to_le_bytes());
                for (i, byte) in ntb[index..index + len].iter_mut().enumerate() {
                    *byte = i as u8;
                }
            }
        }
        ntb
    }

    /// One NTB16 with a single datagram of `len` bytes, the NDP before it.
    fn ntb(len: usize) -> Vec<u8> {
        ntb_with(&[(12, &[(28, len)])], 28 + len)
    }

    #[test]
    fn network_connection_names_the_communication_interface() {
        // Communication interface 2 (its data interface would be 3), as in a composite device.
        let state = TestIo::default();
        let (mut rx_ring, mut tx_ring) = ([0; RING], [0; RING]);
        let shared = shared();
        let (_, mut receiver) = CdcNcmClass::<TestDriver> {
            comm_if: InterfaceNumber(2),
            comm_ep: TestEndpoint::new(&state, 0x81, EndpointType::Interrupt, 16),
            read_ep: TestEndpoint::new(&state, 0x02, EndpointType::Bulk, 64).into_reader(&mut rx_ring, NTB),
            write_ep: TestEndpoint::new(&state, 0x82, EndpointType::Bulk, 64).into_writer(&mut tx_ring),
            shared: &shared,
        }
        .split();
        block_on(receiver.wait_connection()).unwrap();
        // NetworkConnection, connected: wIndex is the communication interface (CDC 1.2 §6.3.1).
        assert_eq!(state.writes(0x81)[0].0, [0xa1, 0x00, 0x01, 0x00, 2, 0x00, 0x00, 0x00]);
    }

    fn control<'a>(shared: &'a ControlShared) -> Control<'a> {
        Control {
            mac_addr_string: StringIndex(4),
            shared,
            mac_addr_str: [0; 12],
            comm_if: InterfaceNumber(0),
            data_if: InterfaceNumber(1),
        }
    }

    // GET_NTB_PARAMETERS to the communication interface, wLength = 28.
    const GET_NTB_PARAMETERS: [u8; 8] = [0xa1, REQ_GET_NTB_PARAMETERS, 0, 0, 0, 0, 28, 0];

    #[test]
    fn ntb_parameters_are_the_spec_structure_in_little_endian() {
        let shared = shared();
        let mut control = control(&shared);
        let mut buf = [0; 64];
        let Some(InResponse::Accepted(res)) = control.control_in(Request::parse(&GET_NTB_PARAMETERS), &mut buf) else {
            panic!("rejected");
        };
        // CDC NCM 1.0 §6.2.1: wLength, bmNtbFormatsSupported, then the IN and OUT fields.
        #[rustfmt::skip]
        assert_eq!(res, [
            28, 0, 1, 0,
            0x00, 0x08, 0, 0, 4, 0, 0, 0, 4, 0, 0, 0,
            0x00, 0x08, 0, 0, 4, 0, 0, 0, 4, 0, 1, 0,
        ]);
    }

    #[test]
    fn ntb_size_follows_the_ring() {
        assert_eq!(ntb_size(DEFAULT_RING_SIZE), 2048);
        assert_eq!(ntb_size(2 * 16384 + 32), 16384);
        assert_eq!(ntb_size(2 * 3000 + 32), 2560);
        assert_eq!(ntb_size(1 << 20), 65024);
    }

    #[test]
    fn ntb_parameters_never_write_past_a_short_control_buffer() {
        // The application sizes the control buffer; one shorter than the 28-byte structure
        // must be refused, not written past.
        let shared = shared();
        let mut control = control(&shared);
        let mut storage = [0xaa; 64];
        let res = control.control_in(Request::parse(&GET_NTB_PARAMETERS), &mut storage[..20]);
        assert!(matches!(res, Some(InResponse::Rejected)));
        assert!(storage[20..].iter().all(|&b| b == 0xaa));
    }

    #[test]
    fn set_ntb_input_size_limits_the_in_ntbs_until_a_reset() {
        let shared = shared();
        let mut control = control(&shared);
        let set = |len: u8| Request::parse(&[0x21, REQ_SET_NTB_INPUT_SIZE, 0, 0, 0, 0, len, 0]);
        // Smaller than the spec's minimum, or the wrong length: refused.
        let res = control.control_out(set(4), &1024u32.to_le_bytes());
        assert!(matches!(res, Some(OutResponse::Rejected)));
        assert!(matches!(
            control.control_out(set(2), &[0, 8]),
            Some(OutResponse::Rejected)
        ));
        // dwNtbInMaxSize and wNtbInMaxDatagrams; bigger than ours is cut to ours.
        let mut data = [0; 8];
        data[0..4].copy_from_slice(&4096u32.to_le_bytes());
        data[4..6].copy_from_slice(&3u16.to_le_bytes());
        assert!(matches!(
            control.control_out(set(8), &data),
            Some(OutResponse::Accepted)
        ));
        assert_eq!(shared.in_max_size.load(Ordering::Relaxed), NTB as u32);
        assert_eq!(shared.in_max_datagrams.load(Ordering::Relaxed), 3);
        control.reset();
        assert_eq!(shared.in_max_datagrams.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn ntb_writer_puts_the_datagrams_on_multiples_of_4_and_the_ndp_after_them() {
        let mut buf = [0xee; 128];
        let mut ntb = NtbWriter::new(&mut buf, MAX_DATAGRAMS);
        assert!(ntb.push(&[1; 5]));
        assert!(ntb.push(&[2; 3]));
        let len = ntb.finish(0x0102);
        // NTH, datagrams at 12 and 20, the NDP at 24 with two entries and the end.
        assert_eq!(len, 24 + 20);
        #[rustfmt::skip]
        assert_eq!(buf[..len], [
            b'N', b'C', b'M', b'H', 12, 0, 0x02, 0x01, 44, 0, 24, 0,
            1, 1, 1, 1, 1, 0, 0, 0,
            2, 2, 2, 0,
            b'N', b'C', b'M', b'0', 20, 0, 0, 0, 12, 0, 5, 0, 20, 0, 3, 0, 0, 0, 0, 0,
        ]);
    }

    #[test]
    fn ntb_writer_refuses_what_doesnt_fit() {
        let mut buf = [0; 60];
        let mut ntb = NtbWriter::new(&mut buf, 2);
        // 12 + 32 bytes, then 16 of NDP: exactly 60.
        assert!(!ntb.push(&[0; 37]));
        assert!(ntb.push(&[0; 32]));
        // Another needs 4 more bytes of NDP. An empty one would end the NDP.
        assert!(!ntb.push(&[0; 1]));
        assert!(!ntb.push(&[]));
        let mut buf = [0; 128];
        let mut ntb = NtbWriter::new(&mut buf, 2);
        assert!(ntb.push(&[0; 4]) && ntb.push(&[0; 4]));
        // The host's limit on the datagrams.
        assert!(!ntb.push(&[0; 4]));
        assert_eq!(ntb.len(), 2);
        // The longest datagram alone fits, one byte more doesn't.
        let max = NtbWriter::max_datagram_len(2047);
        let mut buf = [0; 2047];
        assert!(!NtbWriter::new(&mut buf, 1).push(&[0; 2048][..max + 1]));
        assert!(NtbWriter::new(&mut buf, 1).push(&[0; 2048][..max]));
    }

    fn sender<'a>(state: &'a TestIo, ring: &'a mut [u8], shared: &'a ControlShared) -> Sender<'a, TestDriver> {
        Sender {
            write_ep: TestEndpoint::new(state, 0x82, EndpointType::Bulk, 64).into_writer(ring),
            seq: 7,
            shared,
        }
    }

    #[test]
    fn write_packet_sends_the_ntb_as_one_transfer() {
        let state = TestIo::default();
        let mut ring = [0; RING];
        let shared = shared();
        let mut sender = sender(&state, &mut ring, &shared);
        let data: [u8; 100] = core::array::from_fn(|i| i as u8);
        block_on(sender.write_packet(&data)).unwrap();
        let writes = state.writes(0x82);
        assert_eq!(writes.len(), 1);
        let (bytes, needs_zlp) = &writes[0];
        assert!(*needs_zlp);
        assert_eq!(bytes.len(), 12 + 100 + 16);
        assert_eq!(&bytes[6..8], &7u16.to_le_bytes()); // wSequence
        assert_eq!(&bytes[12..112], &data);
    }

    #[test]
    fn write_packets_sends_several_in_one_ntb_and_never_a_full_one() {
        let state = TestIo::default();
        let mut ring = [0; RING];
        let shared = shared();
        let mut sender = sender(&state, &mut ring, &shared);
        let mut pushed = 0;
        block_on(sender.write_packets(|ntb| {
            while ntb.push(&[0x55; 100]) {
                pushed += 1;
            }
        }))
        .unwrap();
        let writes = state.writes(0x82);
        assert_eq!(writes.len(), 1);
        // The host takes 2048 bytes: an NTB of that size would need no ZLP, and get one.
        let len = writes[0].0.len();
        assert!(len < NTB && len + 104 + 4 > NTB - 1, "{len}");
        assert_eq!(pushed, 19);
    }

    #[test]
    fn write_packet_refuses_a_datagram_longer_than_the_ntb() {
        let state = TestIo::default();
        let mut ring = [0; RING];
        let shared = shared();
        let mut sender = sender(&state, &mut ring, &shared);
        let data = [0; NTB];
        assert_eq!(block_on(sender.write_packet(&data)), Err(EndpointError::BufferOverflow));
        let data = vec![0; sender.max_packet_len() + 1];
        assert_eq!(block_on(sender.write_packet(&data)), Err(EndpointError::BufferOverflow));
        let data = vec![0; sender.max_packet_len()];
        assert_eq!(block_on(sender.write_packet(&data)), Ok(()));
        assert_eq!(state.writes(0x82).len(), 1);
    }

    /// `read_packet` into `buf` `reads` times, the host sending `ntbs`.
    fn receive(ntbs: &[Vec<u8>], reads: usize, buf: &mut [u8]) -> Vec<Result<usize, EndpointError>> {
        let state = TestIo::default();
        for ntb in ntbs {
            state.push_read(0x02, ntb);
        }
        let mut ring = [0; RING];
        let mut receiver = Receiver::<TestDriver> {
            comm_if: InterfaceNumber(0),
            comm_ep: TestEndpoint::new(&state, 0x81, EndpointType::Interrupt, 16),
            read_ep: TestEndpoint::new(&state, 0x02, EndpointType::Bulk, 64).into_reader(&mut ring, NTB),
            cursor: None,
        };
        (0..reads).map(|_| block_on(receiver.read_packet(buf))).collect()
    }

    #[test]
    fn read_packet_copies_a_datagram_that_fits() {
        let mut buf = [0; 64];
        assert_eq!(receive(&[ntb(64)], 1, &mut buf), [Ok(64)]);
        assert!(buf.iter().enumerate().all(|(i, &b)| b == i as u8));
    }

    #[test]
    fn read_packet_drops_a_datagram_longer_than_the_buffer_and_returns_the_next() {
        // The host decides the datagram length: one longer than `buf` must not panic, and the
        // receiver goes on with the next NTB, as it does with the other datagrams it cannot use.
        let mut buf = [0; 64];
        assert_eq!(receive(&[ntb(65), ntb(40)], 1, &mut buf), [Ok(40)]);
        assert!(buf[..40].iter().enumerate().all(|(i, &b)| b == i as u8));
    }

    #[test]
    fn read_packet_returns_each_datagram_of_each_ndp() {
        // Two NDPs, chained, after the datagrams, as Linux puts them; then an NTB of one.
        let ntbs = [ntb_with(&[(60, &[(12, 10), (24, 20)]), (80, &[(44, 3)])], 96), ntb(7)];
        let mut buf = [0; 64];
        assert_eq!(receive(&ntbs, 4, &mut buf), [Ok(10), Ok(20), Ok(3), Ok(7)]);
    }

    #[test]
    fn read_packet_stops_at_a_bad_ndp_and_a_loop_of_ndps() {
        let mut bad = ntb_with(&[(12, &[(28, 5)]), (40, &[(48, 4)])], 60);
        bad[40] = b'X';
        // An NDP that names itself as the next.
        let mut looping = ntb_with(&[(12, &[(28, 5)])], 40);
        looping[18..20].copy_from_slice(&12u16.to_le_bytes());
        let mut buf = [0; 64];
        let ntbs = [bad, looping, ntb(9)];
        // The datagrams of a loop come again 8 times, then the reader stops it.
        let res = receive(&ntbs, 10, &mut buf);
        assert_eq!(res[0], Ok(5));
        assert!(res[1..9].iter().all(|r| *r == Ok(5)));
        assert_eq!(res[9], Ok(9));
    }
}
