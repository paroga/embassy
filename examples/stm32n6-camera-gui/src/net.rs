//! The board as a USB network adapter (`camera_usb_sim` with the USER button held at its
//! start): its H.264 stream on a TCP port, and its commands on another, a line each (see
//! `tcp_control_task` there). The GUI finds both by DNS-SD, as the service `_n6-camera._tcp`,
//! with the port of the commands in the TXT record, `control=5001`; on iOS, which keeps
//! multicast from apps without an entitlement, by the board's name. Else it tries the board's
//! fixed address.

use std::io::{self, BufRead, BufReader, Write};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::Duration;
#[cfg(not(target_os = "ios"))]
use std::time::Instant;

#[cfg(not(target_os = "ios"))]
const SERVICE: &str = "_n6-camera._tcp.local.";
/// How long to look for the board.
#[cfg(not(target_os = "ios"))]
const BROWSE_TIME: Duration = Duration::from_millis(1500);
/// The address of the board, and the ports of its stream and its commands.
const ADDRESS: Ipv4Addr = Ipv4Addr::new(192, 168, 7, 2);
const VIDEO_PORT: u16 = 5000;
const CONTROL_PORT: u16 = 5001;
/// The environment variable with the IP address of the board, not to look for it.
const ADDRESS_VAR: &str = "N6_CAMERA";

/// The board's stream and commands.
pub struct Board {
    pub video: SocketAddr,
    pub control: SocketAddr,
}

impl Board {
    fn at(ip: IpAddr) -> Self {
        Self {
            video: SocketAddr::new(ip, VIDEO_PORT),
            control: SocketAddr::new(ip, CONTROL_PORT),
        }
    }
}

/// Find the board, and connect to its commands.
pub fn connect() -> io::Result<(Link, Board)> {
    let board = match std::env::var(ADDRESS_VAR) {
        Ok(ip) => Board::at(ip.parse().map_err(io::Error::other)?),
        Err(_) => discover().unwrap_or(Board::at(ADDRESS.into())),
    };
    let link = Link::connect(&board).map_err(|e| io::Error::new(e.kind(), format!("{}: {e}", board.control)))?;
    Ok((link, board))
}

/// Look for the board by its name, which the system's resolver asks for by multicast DNS.
#[cfg(target_os = "ios")]
fn discover() -> io::Result<Board> {
    use std::net::ToSocketAddrs;
    ("n6-camera.local", VIDEO_PORT)
        .to_socket_addrs()?
        .find(SocketAddr::is_ipv4)
        .map(|a| Board::at(a.ip()))
        .ok_or_else(|| io::ErrorKind::NotFound.into())
}

/// Look for the board by DNS-SD, for up to `BROWSE_TIME`.
#[cfg(not(target_os = "ios"))]
fn discover() -> io::Result<Board> {
    let mdns = mdns_sd::ServiceDaemon::new().map_err(io::Error::other)?;
    let events = mdns.browse(SERVICE).map_err(io::Error::other)?;
    let end = Instant::now() + BROWSE_TIME;
    let mut found = None;
    while let Some(left) = end.checked_duration_since(Instant::now()) {
        let Ok(event) = events.recv_timeout(left) else {
            break;
        };
        let mdns_sd::ServiceEvent::ServiceResolved(service) = event else {
            continue;
        };
        // IPv4: the IPv6 address is link-local, and needs the interface.
        let Some(&ip) = service.get_addresses_v4().iter().next() else {
            continue;
        };
        let control = service
            .get_property_val_str("control")
            .and_then(|p| p.parse().ok())
            .unwrap_or(CONTROL_PORT);
        found = Some(Board {
            video: SocketAddr::new(IpAddr::V4(ip), service.get_port()),
            control: SocketAddr::new(IpAddr::V4(ip), control),
        });
        break;
    }
    let _ = mdns.shutdown();
    found.ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, format!("no {SERVICE} found by DNS-SD")))
}

/// The command connection, which the GUI and the button's thread share.
#[derive(Clone)]
pub struct Link(Arc<Mutex<BufReader<TcpStream>>>);

impl Link {
    /// Connect to the commands of `board`.
    fn connect(board: &Board) -> io::Result<Self> {
        let stream = TcpStream::connect_timeout(&board.control, Duration::from_millis(500))?;
        stream.set_read_timeout(Some(Duration::from_secs(1)))?;
        stream.set_write_timeout(Some(Duration::from_secs(1)))?;
        stream.set_nodelay(true)?;
        Ok(Self(Arc::new(Mutex::new(BufReader::new(stream)))))
    }

    /// Whether `other` is this link, not another connection.
    pub fn same(&self, other: &Link) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }

    /// Send `line`, and return the answer, or an error for `error`.
    fn command(&self, line: &str) -> io::Result<String> {
        let mut conn = self.0.lock().unwrap();
        conn.get_mut().write_all(format!("{line}\n").as_bytes())?;
        let mut answer = String::new();
        if conn.read_line(&mut answer)? == 0 {
            return Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                "the board closed the connection",
            ));
        }
        match answer.trim() {
            "error" => Err(io::Error::other(format!("the board refused {line:?}"))),
            a => Ok(a.to_owned()),
        }
    }

    /// The frame sizes the board offers, largest first.
    pub fn sizes(&self) -> Vec<(u32, u32)> {
        let Ok(answer) = self.command("sizes") else {
            return Vec::new();
        };
        let mut sizes: Vec<(u32, u32)> = answer
            .split_whitespace()
            .filter_map(|s| s.split_once('x'))
            .filter_map(|(w, h)| Some((w.parse().ok()?, h.parse().ok()?)))
            .collect();
        sizes.sort_by(|a, b| b.cmp(a));
        sizes
    }

    /// Stream frames of `size` from the next one on.
    pub fn set_size(&self, (width, height): (u32, u32)) -> io::Result<()> {
        self.command(&format!("size {width}x{height}")).map(drop)
    }

    /// Whether the USER button is pressed, and how often it was.
    pub fn button(&self) -> io::Result<(bool, u16)> {
        let answer = self.command("button")?;
        let mut words = answer.split_whitespace().map(|w| w.parse::<u16>().ok());
        match (words.next().flatten(), words.next().flatten()) {
            (Some(pressed), Some(presses)) => Ok((pressed != 0, presses)),
            _ => Err(io::Error::other(format!("unexpected answer {answer:?}"))),
        }
    }
}

impl crate::controls::Controls for Link {
    fn get(&self, selector: u8) -> io::Result<u32> {
        let answer = self.command(&format!("get {selector}"))?;
        answer.parse().map_err(io::Error::other)
    }

    fn set(&self, selector: u8, value: u32) -> io::Result<()> {
        self.command(&format!("set {selector} {value}")).map(drop)
    }
}
