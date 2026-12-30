//! The presses of a button, sent to the host over a vendor-specific isochronous endpoint, each
//! with the time it happened in the camera's clock.
//!
//! A function of two vendor-specific (class 0xFF) interfaces, like a USB Audio Class one:
//!
//! - The control interface (subclass 1) has no endpoint. It answers vendor requests on the
//!   control pipe, addressed to it (recipient interface, `wIndex` its number):
//!
//!   | `bRequest`                  | Data stage, device to host                                  |
//!   |-----------------------------|-------------------------------------------------------------|
//!   | 1, `GET_CLOCK_FREQUENCY`    | 4 bytes: the frequency of the device clock in Hz            |
//!   | 2, `GET_STATE`              | 4 bytes: 1 if pressed, 0 if released; 0; presses, 16 bits  |
//!
//! - The streaming interface (subclass 2) has an alternate setting 0 without endpoint, the
//!   default, which takes no bandwidth, and an alternate setting 1 with an isochronous IN
//!   endpoint polled every millisecond. The host selects setting 1 to receive the events, and
//!   setting 0 to stop. While it doesn't listen, the events are dropped.
//!
//! Each event is one 16-byte packet: a UVC payload header (UVC 1.5 §2.4.3.3) with a PTS and an
//! SCR, then the event.
//!
//! | Bytes  | Field                                                                    |
//! |--------|--------------------------------------------------------------------------|
//! | 0      | `bHeaderLength`: 12                                                      |
//! | 1      | `bmHeaderInfo`: EOH, EOF, PTS and SCR; FID toggles from event to event   |
//! | 2..6   | PTS: when the button changed, in the device clock                        |
//! | 6..10  | SCR STC: the device clock just before the packet was queued              |
//! | 10..12 | SCR SOF: the 11-bit USB frame number when STC was read                   |
//! | 12     | 1 if the button is now pressed, 0 if released                            |
//! | 13     | reserved, 0                                                              |
//! | 14..16 | the number of presses so far, wrapping at 16 bits                        |
//!
//! All numbers are little-endian. With the same clock as the UVC camera's, the PTS of an event
//! compares directly to those of the video frames, and the host maps both to its own clock in
//! the same way.

use core::sync::atomic::{AtomicBool, AtomicU16, Ordering};

use embassy_stm32::exti::ExtiInput;
use embassy_stm32::mode::Async;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::Timer;
use embassy_usb::control::{InResponse, Recipient, Request, RequestType};
use embassy_usb::descriptor::{SynchronizationType, UsageType};
use embassy_usb::driver::{Driver, EndpointIn, EndpointInterval};
use embassy_usb::types::InterfaceNumber;
use embassy_usb::{Builder, EndpointOptions, Handler};

const CLASS_VENDOR: u8 = 0xFF;
const SUBCLASS_CONTROL: u8 = 1;
const SUBCLASS_STREAMING: u8 = 2;
const GET_CLOCK_FREQUENCY: u8 = 1;
const GET_STATE: u8 = 2;

/// The packet of an event.
const PACKET_LEN: usize = 16;
const HEADER_LEN: u8 = 12;
const FID: u8 = 1 << 0;
const EOF: u8 = 1 << 1;
const PTS: u8 = 1 << 2;
const SCR: u8 = 1 << 3;
const EOH: u8 = 1 << 7;
/// How long the button bounces.
const DEBOUNCE_MS: u64 = 20;

/// A change of the button.
#[derive(Clone, Copy)]
pub struct Event {
    /// When it changed, in the device clock.
    pub time: u32,
    pub pressed: bool,
    /// The number of presses so far.
    pub presses: u16,
}

static EVENTS: Channel<CriticalSectionRawMutex, Event, 8> = Channel::new();
/// The state of the button, for `GET_STATE`.
static PRESSED: AtomicBool = AtomicBool::new(false);
static PRESSES: AtomicU16 = AtomicU16::new(0);

/// Whether the button is pressed, debounced.
pub fn pressed() -> bool {
    PRESSED.load(Ordering::Relaxed)
}

/// How often the button was pressed, wrapping at 16 bits.
#[allow(dead_code)]
pub fn presses() -> u16 {
    PRESSES.load(Ordering::Relaxed)
}

/// The handler of the control interface.
pub struct State {
    control: Control,
}

impl State {
    pub const fn new() -> Self {
        Self {
            control: Control {
                interface: InterfaceNumber(0),
                clock_frequency: 0,
            },
        }
    }
}

struct Control {
    interface: InterfaceNumber,
    clock_frequency: u32,
}

impl Handler for Control {
    fn control_in<'a>(&'a mut self, req: Request, buf: &'a mut [u8]) -> Option<InResponse<'a>> {
        if req.request_type != RequestType::Vendor
            || req.recipient != Recipient::Interface
            || req.index != u16::from(self.interface.0)
        {
            return None;
        }
        let data = match req.request {
            GET_CLOCK_FREQUENCY => self.clock_frequency.to_le_bytes(),
            GET_STATE => {
                let presses = PRESSES.load(Ordering::Relaxed).to_le_bytes();
                [PRESSED.load(Ordering::Relaxed) as u8, 0, presses[0], presses[1]]
            }
            _ => return Some(InResponse::Rejected),
        };
        let len = data.len().min(buf.len()).min(usize::from(req.length));
        buf[..len].copy_from_slice(&data[..len]);
        Some(InResponse::Accepted(&buf[..len]))
    }
}

/// Adds the function to `builder`, with the clock of the timestamps counting at
/// `clock_frequency` Hz, and returns the endpoint of its streaming interface.
pub fn new<'d, D: Driver<'d>>(
    builder: &mut Builder<'d, D>,
    state: &'d mut State,
    clock_frequency: u32,
) -> D::EndpointIn {
    let mut func = builder.function(CLASS_VENDOR, SUBCLASS_CONTROL, 0);

    // Control: requests only.
    let mut iface = func.interface();
    let control = iface.interface_number();
    iface.alt_setting(CLASS_VENDOR, SUBCLASS_CONTROL, 0, None);

    // Streaming: nothing in setting 0; the endpoint in setting 1.
    let mut iface = func.interface();
    iface.alt_setting(CLASS_VENDOR, SUBCLASS_STREAMING, 0, None);
    let mut alt = iface.alt_setting(CLASS_VENDOR, SUBCLASS_STREAMING, 0, None);
    let endpoint = alt.endpoint_isochronous_in_interval(
        None,
        PACKET_LEN as u16,
        EndpointInterval::from_ms(1),
        SynchronizationType::Asynchronous,
        UsageType::DataEndpoint,
        &[],
        EndpointOptions::new(),
    );
    drop(func);

    state.control = Control {
        interface: control,
        clock_frequency,
    };
    builder.handler(&mut state.control);
    endpoint
}

/// Watches `button`, which reads high while pressed, and queues its changes, timestamped with
/// `clock`.
pub async fn watch(mut button: ExtiInput<'static, Async>, clock: fn() -> u32) -> ! {
    let mut pressed = button.is_high();
    PRESSED.store(pressed, Ordering::Relaxed);
    let mut presses: u16 = 0;
    loop {
        if pressed {
            button.wait_for_low().await;
        } else {
            button.wait_for_high().await;
        }
        let time = clock();
        pressed = !pressed;
        if pressed {
            presses = presses.wrapping_add(1);
        }
        PRESSED.store(pressed, Ordering::Relaxed);
        PRESSES.store(presses, Ordering::Relaxed);
        // Dropped if the host doesn't take them.
        let _ = EVENTS.try_send(Event { time, pressed, presses });
        Timer::after_millis(DEBOUNCE_MS).await;
        // A change while it bounced is the next event.
    }
}

/// Sends the events while the host listens on `endpoint`, with an SCR from `clock`.
pub async fn send<E: EndpointIn>(mut endpoint: E, clock: fn() -> u32) -> ! {
    let mut fid = false;
    let mut sof = 0;
    loop {
        let event = EVENTS.receive().await;
        if !endpoint.is_enabled() {
            continue;
        }
        fid = !fid;
        let mut packet = [0u8; PACKET_LEN];
        packet[0] = HEADER_LEN;
        packet[1] = EOH | EOF | PTS | SCR | if fid { FID } else { 0 };
        packet[2..6].copy_from_slice(&event.time.to_le_bytes());
        // The clock and the frame number together, with no interrupt in between, as close to the
        // transfer as possible.
        let (stc, number) = critical_section::with(|_| (clock(), endpoint.frame_number()));
        sof = number.unwrap_or(sof) & 0x7FF;
        packet[6..10].copy_from_slice(&stc.to_le_bytes());
        packet[10..12].copy_from_slice(&sof.to_le_bytes());
        packet[12] = event.pressed as u8;
        packet[14..16].copy_from_slice(&event.presses.to_le_bytes());
        let _ = endpoint.write_transfer(&packet, false).await;
    }
}
