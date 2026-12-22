//! Find the serial port the monitor is on when no `--port` is given.
//!
//! Only FTDI USB bridges (vendor 0x0403) and Pico-Dev carts are opened:
//! opening a port toggles DTR, which resets an Arduino or drops an ESP32
//! into its bootloader, and the PINGs would land on whatever is attached.
//! Each candidate gets PINGs at one rate, without the resync zeros
//! [`Session::ping`] sends, and the one port that answers is the answer.
//!
//! The Pico-Dev firmware keeps the Pico SDK's stock USB identity, ids and
//! strings alike, so any RP2040 board whose firmware does the same looks
//! like one. Those ports are PINGed only when no FTDI port answers.

use std::time::Duration;

use serialport::{SerialPortInfo, SerialPortType, UsbPortInfo};
use thiserror::Error;
use tokio::sync::oneshot;
use tokio::task::JoinSet;
use tokio::time::{Instant, timeout_at};

use crate::session::{Session, deadline_after};
use crate::transport::SerialTransport;

/// FTDI's USB vendor id.
pub const FTDI_VID: u16 = 0x0403;

/// The Pico SDK's USB serial port on an RP2040, which a Pico-Dev also is:
/// vendor and product id.
pub const PICO_ID: (u16, u16) = (0x2e8a, 0x000a);

/// Opening a Pico SDK serial port at this rate reboots the board into its
/// bootloader.
const PICO_RESET_BAUD: u32 = 1200;

/// Once one port has answered, how much longer the others get to answer,
/// so that two monitors are reported as two.
pub const SETTLE: Duration = Duration::from_secs(1);

#[derive(Debug, Error, PartialEq, Eq)]
pub enum ProbeError {
    #[error("listing serial ports: {0}")]
    List(String),
    #[error(
        "no FTDI serial port (USB vendor 0403) or Pico-Dev (USB id 2e8a:000a) found; \
         pass --port DEV"
    )]
    NoCandidate,
    #[error(
        "{} is a Pico, and at {PICO_RESET_BAUD} baud opening it would reboot it into its \
         bootloader, so it was left alone; pass another --baud",
        .0.join(", ")
    )]
    PicoAtResetBaud(Vec<String>),
    #[error(
        "no PONG at {baud} baud on any port tried ({}); check the console is on and \
         the monitor running, pass --baud if it listens at another rate, or --port DEV",
        .tried.join(", ")
    )]
    NoAnswer { baud: u32, tried: Vec<String> },
    #[error("the monitor answers on several ports ({}); pick one with --port", .0.join(", "))]
    Several(Vec<String>),
}

/// The USB ports among `ports` that `wanted` accepts, by name, sorted.
fn usb_ports(ports: &[SerialPortInfo], wanted: impl Fn(&UsbPortInfo) -> bool) -> Vec<String> {
    let mut names: Vec<String> = ports
        .iter()
        .filter(|p| matches!(&p.port_type, SerialPortType::UsbPort(u) if wanted(u)))
        .map(|p| p.port_name.clone())
        .collect();
    names.sort();
    names.dedup();
    // macOS lists a device under both names: keep one, or it answers twice.
    let all = names.clone();
    names.retain(|n| match n.strip_prefix("/dev/tty.") {
        Some(dev) => !all.contains(&format!("/dev/cu.{dev}")),
        None => true,
    });
    names
}

/// The ports among `ports` to PING at `baud`, in groups: a group is tried
/// only when no port of the one before it answered.
pub fn candidates(ports: &[SerialPortInfo], baud: u32) -> [Vec<String>; 2] {
    [
        usb_ports(ports, |u| u.vid == FTDI_VID),
        usb_ports(ports, |u| {
            (u.vid, u.pid) == PICO_ID && baud != PICO_RESET_BAUD
        }),
    ]
}

/// What PINGing one port came to.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Outcome {
    Pong,
    Silent,
    /// The port did not open or the link failed: the message.
    Failed(String),
}

/// The port to use, given what each candidate came to.
pub fn choose(baud: u32, results: &[(String, Outcome)]) -> Result<String, ProbeError> {
    let answered: Vec<String> = results
        .iter()
        .filter(|(_, o)| *o == Outcome::Pong)
        .map(|(n, _)| n.clone())
        .collect();
    match answered.as_slice() {
        [one] => Ok(one.clone()),
        [] if results.is_empty() => Err(ProbeError::NoCandidate),
        [] => Err(ProbeError::NoAnswer {
            baud,
            tried: results
                .iter()
                .map(|(n, o)| match o {
                    Outcome::Failed(e) => format!("{n}: {e}"),
                    _ => n.clone(),
                })
                .collect(),
        }),
        _ => Err(ProbeError::Several(answered)),
    }
}

async fn ping_port(name: String, baud: u32, wait: Duration) -> (String, Outcome) {
    let deadline = deadline_after(wait);
    // Opening blocks, and the runtime has one thread: open on a thread of
    // its own, so a port that hangs in open cannot hold up the others or
    // the deadline. A port that opens after the deadline is closed again
    // when the thread's send fails.
    let (tx, rx) = oneshot::channel();
    let path = name.clone();
    let spawned = std::thread::Builder::new()
        .name("probe-open".into())
        .spawn(move || {
            let _ = tx.send(SerialTransport::open(&path, baud));
        });
    if let Err(e) = spawned {
        return (name, Outcome::Failed(e.to_string()));
    }
    let io = match timeout_at(deadline, rx).await {
        Ok(Ok(Ok(io))) => io,
        Ok(Ok(Err(e))) => return (name, Outcome::Failed(e.to_string())),
        Ok(Err(_)) => return (name, Outcome::Failed("open failed".into())),
        Err(_) => return (name, Outcome::Failed("open did not return".into())),
    };
    let mut s = Session::new(io);
    let left = deadline.saturating_duration_since(Instant::now());
    let outcome = match s.probe_ping(left).await {
        Ok(true) => Outcome::Pong,
        Ok(false) => Outcome::Silent,
        Err(e) => Outcome::Failed(e.to_string()),
    };
    (name, outcome)
}

/// Return the port the monitor answers on at `baud`, PINGing each group of
/// [`candidates`] for up to `wait`.
pub async fn find(baud: u32, wait: Duration) -> Result<String, ProbeError> {
    let ports = serialport::available_ports().map_err(|e| ProbeError::List(e.to_string()))?;
    let found = find_among(&candidates(&ports, baud), baud, wait).await;
    found.map_err(|e| name_skipped_pico(e, &ports, baud))
}

/// With no other port to try, say which Pico was not opened and why.
fn name_skipped_pico(e: ProbeError, ports: &[SerialPortInfo], baud: u32) -> ProbeError {
    let picos = usb_ports(ports, |u| (u.vid, u.pid) == PICO_ID);
    if e == ProbeError::NoCandidate && baud == PICO_RESET_BAUD && !picos.is_empty() {
        return ProbeError::PicoAtResetBaud(picos);
    }
    e
}

async fn find_among(
    groups: &[Vec<String>],
    baud: u32,
    wait: Duration,
) -> Result<String, ProbeError> {
    let mut results = Vec::new();
    for names in groups.iter().filter(|g| !g.is_empty()) {
        results.extend(ping_all(names, baud, wait).await);
        if results.iter().any(|(_, o)| *o == Outcome::Pong) {
            break;
        }
    }
    choose(baud, &results)
}

/// PING `names` at `baud` for up to `wait`, all at once; after the first
/// PONG the rest get [`SETTLE`] more, then count as silent.
async fn ping_all(names: &[String], baud: u32, wait: Duration) -> Vec<(String, Outcome)> {
    crate::transport::link_log(&format!("probing ports: {names:?}"));
    let mut set = JoinSet::new();
    for name in names {
        set.spawn(ping_port(name.clone(), baud, wait));
    }
    let mut results: Vec<(String, Outcome)> = Vec::new();
    let mut cutoff: Option<Instant> = None;
    loop {
        let next = match cutoff {
            Some(at) => match timeout_at(at, set.join_next()).await {
                Ok(n) => n,
                Err(_) => break,
            },
            None => set.join_next().await,
        };
        let Some(joined) = next else { break };
        let (name, outcome) = match joined {
            Ok(r) => r,
            Err(e) => (String::from("?"), Outcome::Failed(e.to_string())),
        };
        if outcome == Outcome::Pong && cutoff.is_none() {
            cutoff = Some(deadline_after(SETTLE));
        }
        results.push((name, outcome));
    }
    set.abort_all();
    // Ports cut off by the settle window were not heard from.
    for name in names {
        if !results.iter().any(|(n, _)| n == name) {
            results.push((name.clone(), Outcome::Silent));
        }
    }
    results.sort_by(|a, b| a.0.cmp(&b.0));
    for (n, o) in &results {
        crate::transport::link_log(&format!("probe {n}: {o:?}"));
    }
    results
}

#[cfg(test)]
mod tests {
    use super::*;

    fn usb(name: &str, vid: u16, pid: u16) -> SerialPortInfo {
        SerialPortInfo {
            port_name: name.into(),
            port_type: SerialPortType::UsbPort(UsbPortInfo {
                vid,
                pid,
                serial_number: None,
                manufacturer: None,
                product: None,
            }),
        }
    }

    #[test]
    fn only_ftdi_and_pico_ports_are_candidates() {
        let ports = [
            usb("/dev/ttyACM3", 0x2e8a, 0x000a), // Pico-Dev
            usb("/dev/ttyUSB1", FTDI_VID, 0x6014),
            usb("/dev/ttyACM0", 0x2341, 0x0043), // Arduino
            usb("/dev/ttyACM1", 0x2e8a, 0x000c), // Raspberry Pi debug probe
            usb("/dev/ttyACM2", 0x2341, 0x000a), // the Pico's product id, another vendor
            usb("/dev/ttyUSB2", 0x10c4, 0xea60), // CP210x, as on ESP32 boards
            SerialPortInfo {
                port_name: "/dev/ttyS0".into(),
                port_type: SerialPortType::PciPort,
            },
            usb("/dev/ttyUSB0", FTDI_VID, 0x6001),
        ];
        let [ftdi, pico] = candidates(&ports, 115200);
        assert_eq!(ftdi, ["/dev/ttyUSB0", "/dev/ttyUSB1"]);
        assert_eq!(pico, ["/dev/ttyACM3"]);
    }

    #[test]
    fn a_macos_device_is_one_candidate() {
        let ports = [
            usb("/dev/tty.usbmodem101", 0x2e8a, 0x000a),
            usb("/dev/cu.usbmodem101", 0x2e8a, 0x000a),
            usb("/dev/tty.usbserial-A", FTDI_VID, 0x6001),
            usb("/dev/cu.usbserial-A", FTDI_VID, 0x6001),
        ];
        let [ftdi, pico] = candidates(&ports, 115200);
        assert_eq!(ftdi, ["/dev/cu.usbserial-A"]);
        assert_eq!(pico, ["/dev/cu.usbmodem101"]);
    }

    #[test]
    fn a_pico_is_never_opened_at_its_reset_rate() {
        let ports = [
            usb("/dev/ttyACM0", 0x2e8a, 0x000a),
            usb("/dev/ttyUSB0", FTDI_VID, 0x6001),
        ];
        let [ftdi, pico] = candidates(&ports, 1200);
        assert_eq!(ftdi, ["/dev/ttyUSB0"]);
        assert!(pico.is_empty());
    }

    fn r(n: &str, o: Outcome) -> (String, Outcome) {
        (n.into(), o)
    }

    #[test]
    fn one_answer_is_chosen() {
        let res = [
            r("/dev/ttyUSB0", Outcome::Silent),
            r("/dev/ttyUSB1", Outcome::Pong),
        ];
        assert_eq!(choose(115200, &res), Ok("/dev/ttyUSB1".into()));
    }

    #[test]
    fn no_candidates_and_no_answer_are_different_errors() {
        assert_eq!(choose(115200, &[]), Err(ProbeError::NoCandidate));
        let pico = [usb("/dev/ttyACM0", 0x2e8a, 0x000a)];
        let skipped = name_skipped_pico(ProbeError::NoCandidate, &pico, 1200);
        assert!(skipped.to_string().contains("/dev/ttyACM0 is a Pico"));
        let none = name_skipped_pico(ProbeError::NoCandidate, &[], 1200);
        assert_eq!(none, ProbeError::NoCandidate);
        let res = [
            r("/dev/ttyUSB0", Outcome::Silent),
            r("/dev/ttyUSB1", Outcome::Failed("Permission denied".into())),
        ];
        let e = choose(9600, &res);
        assert_eq!(
            e,
            Err(ProbeError::NoAnswer {
                baud: 9600,
                tried: vec![
                    "/dev/ttyUSB0".into(),
                    "/dev/ttyUSB1: Permission denied".into()
                ],
            })
        );
        let msg = e.map_err(|e| e.to_string()).err().unwrap_or_default();
        assert!(msg.contains("9600 baud"), "{msg}");
        assert!(msg.contains("/dev/ttyUSB1: Permission denied"), "{msg}");
    }

    #[test]
    fn several_answers_are_listed_not_guessed() {
        let res = [
            r("/dev/ttyUSB0", Outcome::Pong),
            r("/dev/ttyUSB1", Outcome::Pong),
        ];
        let e = choose(115200, &res);
        assert_eq!(
            e,
            Err(ProbeError::Several(vec![
                "/dev/ttyUSB0".into(),
                "/dev/ttyUSB1".into()
            ]))
        );
    }

    #[cfg(target_os = "linux")]
    mod ptys {
        use super::*;
        use crate::frame::encode_frame;
        use crate::proto::PONG;
        use serialport::{SerialPort, TTYPort};
        use std::io::{Read, Write};
        use std::sync::Arc;
        use std::sync::atomic::{AtomicUsize, Ordering};

        /// A port with something behind it: its name and how many bytes it
        /// was sent. `answers` makes that something a monitor.
        fn port(answers: bool) -> (String, Arc<AtomicUsize>, TTYPort) {
            let (mut far, near) = TTYPort::pair().expect("pty pair");
            let name = near.name().expect("pty name");
            far.set_timeout(Duration::from_millis(20)).expect("timeout");
            let got = Arc::new(AtomicUsize::new(0));
            let count = got.clone();
            std::thread::spawn(move || {
                let mut buf = [0u8; 64];
                let started = std::time::Instant::now();
                while started.elapsed() < Duration::from_secs(10) {
                    let Ok(n) = far.read(&mut buf) else { continue };
                    count.fetch_add(n, Ordering::SeqCst);
                    if answers && n > 0 {
                        let pong = encode_frame(PONG, &[2]).expect("frame");
                        let _ = far.write_all(&pong);
                    }
                }
            });
            (name, got, near)
        }

        /// For a port that never answers.
        const WAIT: Duration = Duration::from_millis(600);
        /// For one that does: long enough for a busy machine.
        const LONG: Duration = Duration::from_secs(8);

        #[tokio::test]
        async fn a_pico_is_found_when_no_ftdi_port_answers() {
            let (ftdi, _, _keep_ftdi) = port(false);
            let (pico, _, _keep_pico) = port(true);
            let found = find_among(&[vec![ftdi], vec![pico.clone()]], 115200, WAIT).await;
            assert_eq!(found, Ok(pico));
        }

        #[tokio::test]
        async fn a_pico_is_found_with_no_ftdi_port_at_all() {
            let (pico, _, _keep) = port(true);
            let found = find_among(&[vec![], vec![pico.clone()]], 115200, LONG).await;
            assert_eq!(found, Ok(pico));
        }

        #[tokio::test]
        async fn a_pico_gets_no_bytes_when_an_ftdi_port_answers() {
            let (ftdi, sent, _keep_ftdi) = port(true);
            let (pico, stray, _keep_pico) = port(true);
            let found = find_among(&[vec![ftdi.clone()], vec![pico]], 115200, LONG).await;
            assert_eq!(found, Ok(ftdi));
            assert!(sent.load(Ordering::SeqCst) > 0);
            assert_eq!(stray.load(Ordering::SeqCst), 0);
        }

        #[tokio::test]
        async fn ports_of_both_groups_are_named_when_none_answers() {
            let (ftdi, _, _keep_ftdi) = port(false);
            let (pico, _, _keep_pico) = port(false);
            let found = find_among(&[vec![ftdi.clone()], vec![pico.clone()]], 9600, WAIT).await;
            assert_eq!(
                found,
                Err(ProbeError::NoAnswer {
                    baud: 9600,
                    tried: vec![ftdi, pico],
                })
            );
        }
    }
}
