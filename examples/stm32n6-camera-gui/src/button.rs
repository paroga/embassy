//! The USER button of the board, from the `GET_STATE` request of its vendor-specific function
//! (see `../stm32n6/src/button_events.rs`), or over the network from its `button` command,
//! asked every 10 ms.

use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use crate::net::Link;

pub struct Event {
    pub time: Instant,
    pub pressed: bool,
    pub presses: u16,
}

#[derive(Default)]
pub struct Shared {
    pub connected: bool,
    pub pressed: bool,
    pub presses: u16,
    /// Newest last.
    pub log: Vec<Event>,
    pub error: Option<String>,
}

/// Watch the button, over USB, or over `net` while it holds a link; `repaint` is called on each
/// change.
pub fn watch(repaint: impl Fn() + Send + 'static, net: Arc<Mutex<Option<Link>>>) -> Arc<Mutex<Shared>> {
    let shared = Arc::new(Mutex::new(Shared::default()));
    let s = shared.clone();
    thread::spawn(move || {
        loop {
            let link = net.lock().unwrap().clone();
            let result = match link {
                Some(link) => poll_net(&s, &repaint, &link, &net),
                None => poll(&s, &repaint).map_err(|e| e.to_string()),
            };
            match result {
                Ok(()) => {}
                Err(e) => {
                    let mut s = s.lock().unwrap();
                    s.connected = false;
                    s.error = Some(e);
                    drop(s);
                    repaint();
                }
            }
            thread::sleep(Duration::from_millis(500));
        }
    });
    shared
}

/// Ask the UVC camera for the state of its button, until it fails.
#[cfg(target_os = "android")]
fn poll(s: &Mutex<Shared>, repaint: &impl Fn()) -> Result<(), String> {
    let camera = crate::uvc::camera().ok_or("no board")?;
    let mut first = true;
    loop {
        let (pressed, presses) = camera.button().map_err(|e| e.to_string())?;
        update(s, repaint, pressed, presses, first);
        first = false;
        thread::sleep(Duration::from_millis(10));
    }
}

/// Without a UVC camera to ask, wait for a link.
#[cfg(not(any(target_os = "linux", target_os = "android")))]
fn poll(_: &Mutex<Shared>, _: &impl Fn()) -> Result<(), &'static str> {
    Err("no board")
}

/// Ask the board for the state of its button, until it fails.
#[cfg(target_os = "linux")]
fn poll(s: &Mutex<Shared>, repaint: &impl Fn()) -> rusb::Result<()> {
    const VID: u16 = 0xc0de;
    const PID: u16 = 0xcafe;
    const CLASS_VENDOR: u8 = 0xff;
    const SUBCLASS_CONTROL: u8 = 1;
    const GET_STATE: u8 = 2;

    let handle = rusb::open_device_with_vid_pid(VID, PID).ok_or(rusb::Error::NoDevice)?;
    let config = handle.device().active_config_descriptor()?;
    let intf = config
        .interfaces()
        .flat_map(|i| i.descriptors())
        .find(|d| d.class_code() == CLASS_VENDOR && d.sub_class_code() == SUBCLASS_CONTROL)
        .ok_or(rusb::Error::NotFound)?
        .interface_number();
    let request = rusb::request_type(
        rusb::Direction::In,
        rusb::RequestType::Vendor,
        rusb::Recipient::Interface,
    );
    let mut first = true;
    loop {
        let mut buf = [0u8; 4];
        let n = handle.read_control(request, GET_STATE, 0, intf.into(), &mut buf, Duration::from_millis(200))?;
        if n < 4 {
            return Err(rusb::Error::Io);
        }
        let pressed = buf[0] != 0;
        let presses = u16::from_le_bytes([buf[2], buf[3]]);
        update(s, repaint, pressed, presses, first);
        first = false;
        thread::sleep(Duration::from_millis(10));
    }
}

/// Ask the board over `link` for the state of its button, until it fails, or `net` holds
/// another link: then this one goes, for the board takes one at a time.
fn poll_net(s: &Mutex<Shared>, repaint: &impl Fn(), link: &Link, net: &Mutex<Option<Link>>) -> Result<(), String> {
    let mut first = true;
    loop {
        if !net.lock().unwrap().as_ref().is_some_and(|l| l.same(link)) {
            return Ok(());
        }
        let (pressed, presses) = link.button().map_err(|e| e.to_string())?;
        update(s, repaint, pressed, presses, first);
        first = false;
        thread::sleep(Duration::from_millis(10));
    }
}

/// Take the state of the button, and log a change. The first state is logged only if pressed.
fn update(s: &Mutex<Shared>, repaint: &impl Fn(), pressed: bool, presses: u16, first: bool) {
    let mut st = s.lock().unwrap();
    let changed = !st.connected || pressed != st.pressed || presses != st.presses;
    if changed {
        if !first || pressed {
            st.log.push(Event {
                time: Instant::now(),
                pressed,
                presses,
            });
        }
        st.connected = true;
        st.error = None;
        st.pressed = pressed;
        st.presses = presses;
        drop(st);
        repaint();
    }
}
