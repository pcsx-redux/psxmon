//! Byte links a session runs over: a serial port, a TCP connection, or an
//! in-memory pipe for tests.

use std::io;
use std::pin::Pin;
use std::sync::Arc;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};
use std::sync::mpsc as std_mpsc;
use std::task::{Context, Poll};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use serialport::SerialPort;
use tokio::io::{AsyncRead, AsyncWrite, DuplexStream, ReadBuf};
use tokio::net::TcpStream;
use tokio::sync::{mpsc, oneshot};

static LINK_LOG: AtomicBool = AtomicBool::new(false);
static LINK_LOG_START: OnceLock<Instant> = OnceLock::new();

/// Log link events to stderr from now on: bytes each way, modem-line
/// results, line rates (`-v`).
pub fn set_link_log(on: bool) {
    LINK_LOG_START.get_or_init(Instant::now);
    LINK_LOG.store(on, Ordering::Relaxed);
}

pub fn link_log_on() -> bool {
    LINK_LOG.load(Ordering::Relaxed)
}

/// One `-v` link line, stamped with milliseconds since logging started.
pub fn link_log(msg: &str) {
    if link_log_on() {
        let ms = LINK_LOG_START
            .get_or_init(Instant::now)
            .elapsed()
            .as_millis();
        eprintln!("psxmon: link {ms:>6} ms: {msg}");
    }
}

/// The most bytes of one read or write shown in hex.
const LOG_BYTES: usize = 48;

fn log_bytes(dir: &str, data: &[u8]) {
    if !link_log_on() {
        return;
    }
    let shown = data.get(..LOG_BYTES.min(data.len())).unwrap_or_default();
    let mut s = String::with_capacity(shown.len().saturating_mul(3));
    for b in shown {
        s.push_str(&format!("{b:02x} "));
    }
    let rest = data.len().saturating_sub(shown.len());
    if rest > 0 {
        s.push_str(&format!("... +{rest}"));
    }
    link_log(&format!("{dir} {:>5} B  {}", data.len(), s.trim_end()));
}

/// An async byte link with a settable line rate.
pub trait Transport: AsyncRead + AsyncWrite + Unpin + Send {
    /// Change the host side's line rate on the open link.
    fn set_baud_rate(&mut self, baud: u32) -> io::Result<()>;
    fn baud_rate(&self) -> u32;
    /// A byte link, where bytes lost inside a frame leave the monitor
    /// reading the rest of that frame's LEN words out of what follows. False
    /// on the ATCONS word channel, which hunts for the SYNC word instead.
    fn byte_stream(&self) -> bool {
        true
    }
    /// The most bytes that may be sent before the far end has read any, when
    /// sending more could wedge the port. None for no such limit.
    fn unread_limit(&self) -> Option<usize> {
        None
    }
    /// Drop what the far end has not read, and start again from an empty
    /// port. Only does something where [`Transport::unread_limit`] is set.
    /// Opening a port can block, so the result comes later; None when there
    /// is nothing to wait for.
    fn renew(&mut self) -> io::Result<Option<Renewal>> {
        Ok(None)
    }
}

/// Resolves once [`Transport::renew`] is done.
pub type Renewal = oneshot::Receiver<io::Result<()>>;

/// How long the I/O thread blocks in one read before it looks at its
/// command queue again: the most a write waits on an idle link.
const POLL: Duration = Duration::from_millis(2);

/// The most the I/O thread writes before it drains what has arrived. Picked
/// by loading a 1.8 MB PS-EXE over an FT232H: on Linux a whole bulk frame
/// per write is 13% faster than 256 or 4096 bytes; on Windows 256 is the
/// fastest of the three.
const WRITE_CHUNK: usize = if cfg!(windows) { 256 } else { 16384 };

/// How long a write may get nowhere before its data is given up. A UART
/// always makes progress; a FIFO (an FT232H cart) stops once it is full and
/// nothing on the console reads it.
const STALL: Duration = Duration::from_secs(5);

/// The same once the session is gone and only the close is left.
const STALL_CLOSING: Duration = Duration::from_secs(1);

/// How much an FTDI chip on Windows can be sent with nobody reading it: two
/// USB packets fit in the chip. With a third one outstanding the driver
/// (2.12.36.20, FT232H) never finishes closing the port, and the process
/// stays, killed or not, until Windows restarts. Clearing the port first
/// does not help; opening it anew empties the chip. A write of
/// [`WRITE_CHUNK`] or less is at least one packet, so the limits are two of
/// those at high speed, and two packets at full speed.
#[cfg(any(windows, test))]
fn ftdi_unread_limit(vid: u16, pid: u16) -> Option<usize> {
    match (vid, pid) {
        // High speed, 512-byte packets: FT232H, FT4232H.
        (0x0403, 0x6014 | 0x6011) => Some(500),
        // Full speed, 64-byte packets, or a chip that may be either.
        (0x0403, _) => Some(120),
        _ => None,
    }
}

/// [`ftdi_unread_limit`] of the open port `path`.
#[cfg(windows)]
fn unread_limit_of(path: &str) -> Option<usize> {
    let path = path.strip_prefix(r"\\.\").unwrap_or(path);
    let ports = serialport::available_ports().ok()?;
    ports.iter().find_map(|p| match &p.port_type {
        serialport::SerialPortType::UsbPort(u) if p.port_name.eq_ignore_ascii_case(path) => {
            ftdi_unread_limit(u.vid, u.pid)
        }
        _ => None,
    })
}

#[cfg(not(windows))]
fn unread_limit_of(_path: &str) -> Option<usize> {
    None
}

/// Something else may hold the port for a moment after it closes.
const REOPEN_TRIES: u32 = 5;
const REOPEN_PAUSE: Duration = Duration::from_millis(50);

/// How long dropping the transport, or changing its rate, waits for a reopen
/// that is under way.
const REOPEN_CLOSING: Duration = Duration::from_secs(2);

enum Cmd {
    /// Close the port and open the named one at this rate.
    Reopen(String, u32, oneshot::Sender<io::Result<()>>),
    Write(Vec<u8>),
    Flush(oneshot::Sender<()>),
    SetBaud(u32, std_mpsc::Sender<io::Result<()>>),
}

/// A serial port, 8N1, no flow control on the host side.
///
/// One OS thread owns the blocking port: it reads with a short timeout and
/// hands what arrives to the async side over a channel, and between reads it
/// runs the writes and rate changes queued by the async side, in order. An
/// async read is then only a channel receive, so dropping one (a timed-out
/// `wait_frame`) never touches the port.
pub struct SerialTransport {
    rx: mpsc::UnboundedReceiver<io::Result<Vec<u8>>>,
    chunk: Vec<u8>,
    pos: usize,
    cmd: Option<std_mpsc::Sender<Cmd>>,
    flush: Option<oneshot::Receiver<()>>,
    thread: Option<JoinHandle<()>>,
    /// Set when the session is gone: the thread stops waiting on writes.
    closing: Arc<AtomicBool>,
    /// The reopens asked for and not done yet. One may never return.
    reopening: Arc<AtomicUsize>,
    baud: u32,
    /// The port's name and [`Transport::unread_limit`], where it has one.
    limited: Option<(String, usize)>,
    _timer: FineTimer,
}

/// Let a write take what fits and return. The serialport crate waits for
/// room, but leaves the port in blocking mode, where a write longer than
/// that room does not return until the device has taken all of it.
#[cfg(unix)]
fn partial_writes(port: &serialport::TTYPort) -> io::Result<()> {
    use std::os::fd::AsRawFd;
    // SAFETY: fcntl on a descriptor `port` keeps open, with no pointers.
    let r = unsafe { libc::fcntl(port.as_raw_fd(), libc::F_SETFL, libc::O_NONBLOCK) };
    if r == -1 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

/// Ask the driver to hand over what arrives without waiting for more. An FTDI
/// chip keeps a packet that isn't full for its latency timer, 16 ms on Linux
/// unless asked otherwise, and every PCDRV call ends in such a packet. Drivers
/// without the setting refuse and work as before. It stays on the port, as
/// `setserial low_latency` does, until the cable is unplugged.
#[cfg(target_os = "linux")]
fn low_latency(port: &serialport::TTYPort) -> io::Result<()> {
    use std::os::fd::AsRawFd;
    const ASYNC_LOW_LATENCY: libc::c_int = 1 << 13;
    /// `struct serial_struct` of linux/serial.h.
    #[repr(C)]
    struct SerialStruct {
        kind: libc::c_int,
        line: libc::c_int,
        port: libc::c_uint,
        irq: libc::c_int,
        flags: libc::c_int,
        rest: [usize; 8],
    }
    let mut s = SerialStruct {
        kind: 0,
        line: 0,
        port: 0,
        irq: 0,
        flags: 0,
        rest: [0; 8],
    };
    let fd = port.as_raw_fd();
    // SAFETY: both calls get a struct at least as large as the kernel's, and
    // `port` keeps the descriptor open.
    unsafe {
        if libc::ioctl(fd, libc::TIOCGSERIAL, &mut s) == -1 {
            return Err(io::Error::last_os_error());
        }
        if s.flags & ASYNC_LOW_LATENCY != 0 {
            return Ok(());
        }
        s.flags |= ASYNC_LOW_LATENCY;
        if libc::ioctl(fd, libc::TIOCSSERIAL, &s) == -1 {
            return Err(io::Error::last_os_error());
        }
    }
    Ok(())
}

/// Opens the named port at a rate.
type Opener = fn(&str, u32) -> io::Result<Box<dyn SerialPort>>;

fn open_port(path: &str, baud: u32) -> io::Result<Box<dyn SerialPort>> {
    let port = serialport::new(path, baud)
        .data_bits(serialport::DataBits::Eight)
        .parity(serialport::Parity::None)
        .stop_bits(serialport::StopBits::One)
        .flow_control(serialport::FlowControl::None)
        .timeout(POLL)
        .open_native()
        .map_err(io::Error::from)?;
    #[cfg(unix)]
    partial_writes(&port)?;
    #[cfg(target_os = "linux")]
    match low_latency(&port) {
        Ok(()) => link_log("low latency: set"),
        Err(e) => link_log(&format!("low latency: refused ({e})")),
    }
    let mut port: Box<dyn SerialPort> = Box::new(port);
    link_log(&format!("opened {path} at {baud} baud"));
    raise_modem_lines(&mut port, "after open");
    port.clear(serialport::ClearBuffer::All)
        .map_err(io::Error::from)?;
    Ok(port)
}

impl SerialTransport {
    pub fn open(path: &str, baud: u32) -> io::Result<Self> {
        let mut link = Self::from_port(open_port(path, baud)?, baud)?;
        link.limited = unread_limit_of(path).map(|n| (path.to_owned(), n));
        Ok(link)
    }

    /// Run a session over an open port whose read timeout is short.
    pub fn from_port(port: Box<dyn SerialPort>, baud: u32) -> io::Result<Self> {
        Self::with_opener(port, baud, open_port)
    }

    /// [`SerialTransport::from_port`], reopening the port with `open`.
    fn with_opener(port: Box<dyn SerialPort>, baud: u32, open: Opener) -> io::Result<Self> {
        let (tx, rx) = mpsc::unbounded_channel();
        let (cmd, cmds) = std_mpsc::channel();
        let closing = Arc::new(AtomicBool::new(false));
        let reopening = Arc::new(AtomicUsize::new(0));
        let thread = std::thread::Builder::new()
            .name("serial-io".into())
            .spawn({
                let closing = Arc::clone(&closing);
                let reopening = Arc::clone(&reopening);
                move || io_thread(port, &tx, &cmds, &closing, &reopening, open)
            })?;
        Ok(SerialTransport {
            rx,
            chunk: Vec::new(),
            pos: 0,
            cmd: Some(cmd),
            flush: None,
            thread: Some(thread),
            closing,
            reopening,
            baud,
            limited: None,
            _timer: FineTimer::new(),
        })
    }

    fn command(&self, c: Cmd) -> io::Result<()> {
        self.cmd
            .as_ref()
            .and_then(|q| q.send(c).ok())
            .ok_or_else(closed)
    }
}

/// 1 ms Windows timer ticks while a serial port is open. At the default
/// 15.6 ms tick the I/O thread's [`POLL`] read timeout lasts a whole tick,
/// and each bulk frame waits that long behind it: loads over an FT232H ran
/// at ~530 kB/s with the default tick and ~990 kB/s with this. Nothing on
/// other systems.
struct FineTimer {
    #[cfg(windows)]
    set: bool,
}

impl FineTimer {
    #[cfg(windows)]
    fn new() -> Self {
        // SAFETY: a plain Win32 call with no pointers, undone in Drop.
        let r = unsafe { windows_sys::Win32::Media::timeBeginPeriod(1) };
        link_log(&format!(
            "timer period 1 ms: {}",
            if r == 0 { "set" } else { "refused" }
        ));
        FineTimer { set: r == 0 }
    }

    #[cfg(not(windows))]
    fn new() -> Self {
        FineTimer {}
    }
}

#[cfg(windows)]
impl Drop for FineTimer {
    fn drop(&mut self) {
        if self.set {
            // SAFETY: ends the request `new` made.
            unsafe {
                windows_sys::Win32::Media::timeEndPeriod(1);
            }
        }
    }
}

/// The PS1 transmits only while the host holds RTS up (its CTS). On Windows
/// every SetCommState, which a rate change goes through, re-applies the
/// DCB's RTS_CONTROL_DISABLE and drops RTS, so this runs after each one too.
/// `-v` logs both results. A refused RTS is reported without `-v` too,
/// except where the device has no modem lines at all (a pty: ENOTTY).
fn raise_modem_lines(port: &mut Box<dyn SerialPort>, when: &str) {
    let rts = port.write_request_to_send(true);
    let dtr = port.write_data_terminal_ready(true);
    let show = |r: &serialport::Result<()>| match r {
        Ok(()) => "ok".to_string(),
        Err(e) => format!("failed ({e})"),
    };
    link_log(&format!(
        "{when}: RTS on {}, DTR on {}",
        show(&rts),
        show(&dtr)
    ));
    if let Err(e) = &rts
        && !link_log_on()
        && !no_modem_lines(e)
    {
        eprintln!("psxmon: {when}: raising RTS failed ({e}); the PS1 only sends while RTS is up");
    }
}

/// The device has no modem lines to set (a pty: ENOTTY, which nix describes
/// as "Not a typewriter"), as opposed to refusing.
fn no_modem_lines(e: &serialport::Error) -> bool {
    e.description.contains("Not a typewriter") || e.description.contains("Inappropriate ioctl")
}

fn closed() -> io::Error {
    io::Error::new(io::ErrorKind::BrokenPipe, "serial I/O thread has stopped")
}

fn transient(e: &io::Error) -> bool {
    matches!(
        e.kind(),
        io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
    )
}

/// Pass on what `read` returned. False when the thread should stop.
fn deliver(
    got: io::Result<usize>,
    buf: &[u8],
    tx: &mpsc::UnboundedSender<io::Result<Vec<u8>>>,
) -> bool {
    match got {
        Ok(0) => false,
        Ok(n) => {
            let got = buf.get(..n).unwrap_or_default();
            log_bytes("<", got);
            tx.send(Ok(got.to_vec())).is_ok()
        }
        Err(e) if transient(&e) => true,
        Err(e) => {
            let _ = tx.send(Err(e));
            false
        }
    }
}

/// Read what is already buffered, without waiting. False to stop.
fn drain(
    port: &mut Box<dyn SerialPort>,
    buf: &mut [u8],
    tx: &mpsc::UnboundedSender<io::Result<Vec<u8>>>,
) -> bool {
    let ready = port
        .bytes_to_read()
        .ok()
        .and_then(|n| usize::try_from(n).ok())
        .unwrap_or(0);
    if ready == 0 {
        return true;
    }
    let want = ready.min(buf.len());
    let got = port.read(buf.get_mut(..want).unwrap_or_default());
    deliver(got, buf, tx)
}

/// Write all of `data`, draining input between chunks so a long write does
/// not overrun the receive buffer. A write that gets nowhere for [`STALL`]
/// is given up and reported as timed out; while `stalled`, the ones after
/// it are given up at once. False to stop.
fn write_out(
    port: &mut Box<dyn SerialPort>,
    mut data: &[u8],
    buf: &mut [u8],
    tx: &mpsc::UnboundedSender<io::Result<Vec<u8>>>,
    closing: &AtomicBool,
    stalled: &mut bool,
) -> bool {
    let mut moved = Instant::now();
    let mut queued = u32::MAX;
    while !data.is_empty() {
        let take = data.len().min(WRITE_CHUNK);
        match port.write(data.get(..take).unwrap_or_default()) {
            Ok(0) => {}
            Ok(n) => {
                moved = Instant::now();
                *stalled = false;
                log_bytes(">", data.get(..n).unwrap_or_default());
                data = data.get(n..).unwrap_or_default();
            }
            Err(e) if transient(&e) => {}
            Err(e) => {
                let _ = tx.send(Err(e));
                return false;
            }
        }
        if !drain(port, buf, tx) {
            return false;
        }
        // A slow line takes nothing new while the OS sends what it holds.
        if moved.elapsed() > POLL {
            let left = port.bytes_to_write().unwrap_or(0);
            if left < queued {
                moved = Instant::now();
            }
            queued = left;
        }
        let limit = if *stalled {
            Duration::ZERO
        } else if closing.load(Ordering::Relaxed) {
            STALL_CLOSING
        } else {
            STALL
        };
        if !data.is_empty() && moved.elapsed() >= limit {
            let _ = port.clear(serialport::ClearBuffer::Output);
            if !*stalled {
                *stalled = true;
                link_log(&format!("write stalled, {} bytes given up", data.len()));
                let _ = tx.send(Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "the port takes no more data: nothing on the console is reading it",
                )));
            }
            return true;
        }
    }
    true
}

fn io_thread(
    mut port: Box<dyn SerialPort>,
    tx: &mpsc::UnboundedSender<io::Result<Vec<u8>>>,
    cmds: &std_mpsc::Receiver<Cmd>,
    closing: &AtomicBool,
    reopening: &AtomicUsize,
    open: Opener,
) {
    let mut buf = vec![0u8; 4096];
    let mut stalled = false;
    loop {
        loop {
            match cmds.try_recv() {
                Ok(Cmd::Write(data)) => {
                    if !write_out(&mut port, &data, &mut buf, tx, closing, &mut stalled) {
                        return;
                    }
                }
                Ok(Cmd::Flush(done)) => {
                    let _ = done.send(());
                }
                Ok(Cmd::Reopen(path, baud, done)) => {
                    // The port has one owner: close it before opening it.
                    drop(port);
                    let mut tries = REOPEN_TRIES;
                    let opened = loop {
                        tries = tries.saturating_sub(1);
                        match open(&path, baud) {
                            Err(_) if tries > 0 => std::thread::sleep(REOPEN_PAUSE),
                            r => break r,
                        }
                    };
                    port = match opened {
                        Ok(p) => p,
                        Err(e) => {
                            let _ = done.send(Err(e));
                            return;
                        }
                    };
                    stalled = false;
                    reopening.fetch_sub(1, Ordering::Relaxed);
                    let _ = done.send(Ok(()));
                }
                Ok(Cmd::SetBaud(baud, done)) => {
                    let r = port.set_baud_rate(baud).map_err(io::Error::from);
                    link_log(&format!(
                        "rate {baud}: {}",
                        r.as_ref()
                            .map_or_else(|e| format!("failed ({e})"), |()| "set".into())
                    ));
                    raise_modem_lines(&mut port, &format!("after rate {baud}"));
                    let _ = done.send(r);
                }
                Err(std_mpsc::TryRecvError::Empty) => break,
                Err(std_mpsc::TryRecvError::Disconnected) => return,
            }
        }
        let got = port.read(&mut buf);
        if !deliver(got, &buf, tx) {
            return;
        }
    }
}

impl Drop for SerialTransport {
    fn drop(&mut self) {
        // The thread sees the closed queue after at most one read timeout
        // and closes the port. If it is stuck in a write it gives that up.
        self.closing.store(true, Ordering::Relaxed);
        self.cmd = None;
        if let Some(t) = self.thread.take() {
            // An open that hangs must not hang the caller too: leave that
            // thread behind. It closes the port if it ever gets it.
            let limit = Instant::now().checked_add(REOPEN_CLOSING);
            while self.reopening.load(Ordering::Relaxed) > 0 && !t.is_finished() {
                if limit.is_none_or(|l| Instant::now() >= l) {
                    return;
                }
                std::thread::sleep(POLL);
            }
            let _ = t.join();
        }
    }
}

impl Transport for SerialTransport {
    fn set_baud_rate(&mut self, baud: u32) -> io::Result<()> {
        // Queued behind the writes before it, so a frame sent at the old
        // rate goes out at the old rate. Bytes read before the change are
        // already in the channel.
        let (done, wait) = std_mpsc::channel();
        self.command(Cmd::SetBaud(baud, done))?;
        if self.reopening.load(Ordering::Relaxed) > 0 {
            // This caller blocks, and the reopen before it may never return.
            wait.recv_timeout(REOPEN_CLOSING).map_err(|e| match e {
                std_mpsc::RecvTimeoutError::Timeout => io::Error::new(
                    io::ErrorKind::TimedOut,
                    "the port is still being opened again",
                ),
                std_mpsc::RecvTimeoutError::Disconnected => closed(),
            })??;
        } else {
            wait.recv().map_err(|_| closed())??;
        }
        self.baud = baud;
        Ok(())
    }

    fn baud_rate(&self) -> u32 {
        self.baud
    }

    fn unread_limit(&self) -> Option<usize> {
        self.limited.as_ref().map(|(_, n)| *n)
    }

    fn renew(&mut self) -> io::Result<Option<Renewal>> {
        let Some((path, _)) = &self.limited else {
            return Ok(None);
        };
        let (done, wait) = oneshot::channel();
        self.reopening.fetch_add(1, Ordering::Relaxed);
        self.command(Cmd::Reopen(path.clone(), self.baud, done))?;
        Ok(Some(wait))
    }
}

impl AsyncRead for SerialTransport {
    fn poll_read(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &mut ReadBuf<'_>,
    ) -> Poll<io::Result<()>> {
        let this = &mut *self;
        while this.pos >= this.chunk.len() {
            match this.rx.poll_recv(cx) {
                Poll::Pending => return Poll::Pending,
                // The thread stopped at end of file.
                Poll::Ready(None) => return Poll::Ready(Ok(())),
                Poll::Ready(Some(Err(e))) => return Poll::Ready(Err(e)),
                Poll::Ready(Some(Ok(bytes))) => {
                    this.chunk = bytes;
                    this.pos = 0;
                }
            }
        }
        let rest = this.chunk.get(this.pos..).unwrap_or_default();
        let n = rest.len().min(buf.remaining());
        buf.put_slice(rest.get(..n).unwrap_or_default());
        this.pos = this.pos.saturating_add(n);
        Poll::Ready(Ok(()))
    }
}

impl AsyncWrite for SerialTransport {
    fn poll_write(
        self: Pin<&mut Self>,
        _cx: &mut Context<'_>,
        buf: &[u8],
    ) -> Poll<io::Result<usize>> {
        Poll::Ready(self.command(Cmd::Write(buf.to_vec())).map(|()| buf.len()))
    }

    /// Ready once the I/O thread has handed every earlier write to the OS, or
    /// given it up: the next read then fails with the reason.
    fn poll_flush(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<io::Result<()>> {
        let this = &mut *self;
        if this.flush.is_none() {
            let (done, wait) = oneshot::channel();
            this.command(Cmd::Flush(done))?;
            this.flush = Some(wait);
        }
        let Some(wait) = this.flush.as_mut() else {
            return Poll::Ready(Ok(()));
        };
        match Pin::new(wait).poll(cx) {
            Poll::Pending => Poll::Pending,
            Poll::Ready(r) => {
                this.flush = None;
                Poll::Ready(r.map_err(|_| closed()))
            }
        }
    }

    fn poll_shutdown(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<io::Result<()>> {
        self.poll_flush(cx)
    }
}

/// The `HOST:PORT` of a `--port` that names a TCP link: `tcp:HOST:PORT` or
/// `tcp://HOST:PORT`. None for any other port.
pub fn parse_tcp_port(port: &str) -> Option<&str> {
    port.strip_prefix("tcp://")
        .or_else(|| port.strip_prefix("tcp:"))
}

/// A TCP connection to something that bridges to the monitor's byte stream:
/// PCSX-Redux's SIO1 server, or a serial-to-TCP bridge. The line rate is the
/// far end's business, so there is none here.
pub struct TcpTransport {
    io: TcpStream,
}

impl TcpTransport {
    /// Connect to `addr` (`HOST:PORT`; an IPv6 host in brackets).
    pub async fn connect(addr: &str) -> io::Result<Self> {
        let io = TcpStream::connect(addr).await?;
        // Frames are small and each waits for its reply.
        io.set_nodelay(true)?;
        Ok(TcpTransport { io })
    }
}

impl Transport for TcpTransport {
    fn set_baud_rate(&mut self, _baud: u32) -> io::Result<()> {
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "a TCP link has no line rate",
        ))
    }

    /// 0: the link has no line rate.
    fn baud_rate(&self) -> u32 {
        0
    }
}

impl AsyncRead for TcpTransport {
    fn poll_read(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &mut ReadBuf<'_>,
    ) -> Poll<io::Result<()>> {
        Pin::new(&mut self.io).poll_read(cx, buf)
    }
}

impl AsyncWrite for TcpTransport {
    fn poll_write(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &[u8],
    ) -> Poll<io::Result<usize>> {
        Pin::new(&mut self.io).poll_write(cx, buf)
    }
    fn poll_flush(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<io::Result<()>> {
        Pin::new(&mut self.io).poll_flush(cx)
    }
    fn poll_shutdown(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<io::Result<()>> {
        Pin::new(&mut self.io).poll_shutdown(cx)
    }
}

/// One end of an in-memory byte pipe. The host end's line rate is shared
/// with whoever holds the other end (a simulator can garble bytes when the
/// two sides disagree on it).
pub struct MemTransport {
    io: DuplexStream,
    baud: Arc<AtomicU32>,
}

impl MemTransport {
    /// A connected pair: (host end, device end, the host end's rate cell).
    pub fn pair(baud: u32) -> (MemTransport, DuplexStream, Arc<AtomicU32>) {
        let (a, b) = tokio::io::duplex(1 << 16);
        let cell = Arc::new(AtomicU32::new(baud));
        (
            MemTransport {
                io: a,
                baud: cell.clone(),
            },
            b,
            cell,
        )
    }
}

impl Transport for MemTransport {
    fn set_baud_rate(&mut self, baud: u32) -> io::Result<()> {
        self.baud.store(baud, Ordering::SeqCst);
        Ok(())
    }

    fn baud_rate(&self) -> u32 {
        self.baud.load(Ordering::SeqCst)
    }
}

impl AsyncRead for MemTransport {
    fn poll_read(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &mut ReadBuf<'_>,
    ) -> Poll<io::Result<()>> {
        Pin::new(&mut self.io).poll_read(cx, buf)
    }
}

impl AsyncWrite for MemTransport {
    fn poll_write(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &[u8],
    ) -> Poll<io::Result<usize>> {
        Pin::new(&mut self.io).poll_write(cx, buf)
    }
    fn poll_flush(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<io::Result<()>> {
        Pin::new(&mut self.io).poll_flush(cx)
    }
    fn poll_shutdown(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<io::Result<()>> {
        Pin::new(&mut self.io).poll_shutdown(cx)
    }
}

/// Any transport, chosen at run time (a serial port, TCP, or the ATCONS
/// card).
impl<T: Transport + ?Sized> Transport for Box<T> {
    fn set_baud_rate(&mut self, baud: u32) -> io::Result<()> {
        (**self).set_baud_rate(baud)
    }

    fn baud_rate(&self) -> u32 {
        (**self).baud_rate()
    }

    fn byte_stream(&self) -> bool {
        (**self).byte_stream()
    }

    fn unread_limit(&self) -> Option<usize> {
        (**self).unread_limit()
    }

    fn renew(&mut self) -> io::Result<Option<Renewal>> {
        (**self).renew()
    }
}

#[cfg(all(test, unix))]
mod tests {
    use std::io::{Read, Write};
    use std::time::{Duration, Instant};

    use serialport::{SerialPort, TTYPort};
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio::time::timeout;

    use super::{
        POLL, STALL, STALL_CLOSING, SerialTransport, TcpTransport, Transport, ftdi_unread_limit,
        open_port, parse_tcp_port, partial_writes,
    };
    use crate::session::Session;

    fn open_or_hang(path: &str, baud: u32) -> std::io::Result<Box<dyn SerialPort>> {
        if path == "hangs" {
            std::thread::sleep(Duration::from_secs(20));
        }
        open_port(path, baud)
    }

    /// A reopen that hangs behind one that worked holds up neither a rate
    /// change nor the drop.
    #[tokio::test]
    async fn hanging_reopen_behind_a_good_one() {
        let (_far, mut near) = TTYPort::pair().expect("pty pair");
        near.set_timeout(POLL).expect("timeout");
        let path = near.name().expect("pty name");
        let mut link =
            SerialTransport::with_opener(Box::new(near), 9600, open_or_hang).expect("transport");
        link.limited = Some((path, 120));
        let first = link
            .renew()
            .expect("renew")
            .expect("a port that has a limit");
        link.set_baud_rate(19200).expect("rate after a reopen");
        first.await.expect("reopen").expect("port");

        let given_up = link.renew().expect("renew");
        drop(given_up);
        link.limited = Some(("hangs".into(), 120));
        let _hanging = link.renew().expect("renew");
        std::thread::sleep(Duration::from_millis(500));
        let start = Instant::now();
        let err = link.set_baud_rate(9600).expect_err("rate during a reopen");
        assert_eq!(err.kind(), std::io::ErrorKind::TimedOut);
        drop(link);
        assert!(
            start.elapsed() < Duration::from_secs(10),
            "{:?}",
            start.elapsed()
        );
    }

    /// A read abandoned at its deadline leaves the link usable: the next
    /// read gets the bytes, writes still go out, and so does a rate change.
    #[tokio::test]
    async fn timed_out_read_then_read() {
        let (mut far, mut near) = TTYPort::pair().expect("pty pair");
        near.set_timeout(POLL).expect("timeout");
        far.set_timeout(Duration::from_secs(2)).expect("timeout");
        let mut link = SerialTransport::from_port(Box::new(near), 9600).expect("transport");
        let mut buf = [0u8; 16];

        let idle = timeout(Duration::from_millis(50), link.read(&mut buf)).await;
        assert!(idle.is_err(), "read with nothing sent returned {idle:?}");

        far.write_all(b"hello").expect("far write");
        let n = timeout(Duration::from_secs(2), link.read(&mut buf))
            .await
            .expect("read after timeout")
            .expect("read");
        assert_eq!(buf.get(..n), Some(&b"hello"[..]));

        link.set_baud_rate(115_200).expect("rate");
        assert_eq!(link.baud_rate(), 115_200);
        link.write_all(b"ping").await.expect("write");
        link.flush().await.expect("flush");
        let mut got = [0u8; 4];
        far.read_exact(&mut got).expect("far read");
        assert_eq!(&got, b"ping");

        let idle = timeout(Duration::from_millis(50), link.read(&mut buf)).await;
        assert!(idle.is_err(), "read with nothing sent returned {idle:?}");
        far.write_all(b"again").expect("far write");
        let mut got = [0u8; 5];
        timeout(Duration::from_secs(2), link.read_exact(&mut got))
            .await
            .expect("read after second timeout")
            .expect("read");
        assert_eq!(&got, b"again");
    }

    /// Nobody reads the far end: a ping ends at its deadline, a write is
    /// given up as timed out, and closing does not wait on what is left.
    #[tokio::test]
    async fn unread_port_does_not_hang() {
        let (far, mut near) = TTYPort::pair().expect("pty pair");
        near.set_timeout(POLL).expect("timeout");
        partial_writes(&near).expect("nonblocking");
        let mut link = SerialTransport::from_port(Box::new(near), 115_200).expect("transport");
        link.write_all(&[0u8; 65536]).await.expect("queued");
        let mut s = Session::new(link);
        let start = Instant::now();
        let ponged = timeout(STALL, s.ping(Duration::from_secs(1), &[]))
            .await
            .expect("ping returned");
        assert!(!ponged.expect("ping"), "PONG from nobody");
        let started = start.elapsed();
        assert!(started < Duration::from_secs(2), "ping took {started:?}");
        drop(s);
        let took = start.elapsed();
        assert!(
            took < started + STALL_CLOSING * 3,
            "close took {took:?} after {started:?}"
        );
        drop(far);
    }

    /// The same for a write once the session is up: it fails as timed out,
    /// and the link works again when the far end reads.
    #[tokio::test]
    async fn stalled_write_is_reported() {
        let (mut far, mut near) = TTYPort::pair().expect("pty pair");
        near.set_timeout(POLL).expect("timeout");
        partial_writes(&near).expect("nonblocking");
        far.set_timeout(Duration::from_millis(200))
            .expect("timeout");
        let mut link = SerialTransport::from_port(Box::new(near), 115_200).expect("transport");
        link.write_all(&[0u8; 65536]).await.expect("queued");
        let mut buf = [0u8; 4096];
        let e = timeout(STALL * 2, link.read(&mut buf))
            .await
            .expect("report in time")
            .expect_err("stall");
        assert_eq!(e.kind(), std::io::ErrorKind::TimedOut);

        while far.read(&mut buf).is_ok_and(|n| n > 0) {}
        link.write_all(b"ping").await.expect("write");
        link.flush().await.expect("flush");
        let mut got = [0u8; 4];
        far.read_exact(&mut got).expect("far read");
        assert_eq!(&got, b"ping");
    }

    #[test]
    fn unread_limits() {
        assert_eq!(ftdi_unread_limit(0x0403, 0x6014), Some(500)); // FT232H
        assert_eq!(ftdi_unread_limit(0x0403, 0x6001), Some(120)); // FT232R, FT245R
        assert_eq!(ftdi_unread_limit(0x2e8a, 0x000a), None); // Pico-Dev
    }

    #[test]
    fn tcp_port_forms() {
        assert_eq!(parse_tcp_port("tcp:127.0.0.1:6699"), Some("127.0.0.1:6699"));
        assert_eq!(parse_tcp_port("tcp://host:1"), Some("host:1"));
        assert_eq!(parse_tcp_port("tcp:[::1]:6699"), Some("[::1]:6699"));
        assert_eq!(parse_tcp_port("/dev/ttyUSB0"), None);
        assert_eq!(parse_tcp_port("atcons"), None);
    }

    /// Bytes go both ways over TCP, and a rate change is refused.
    #[tokio::test]
    async fn tcp_round_trip_and_no_rate() {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
            .await
            .expect("bind");
        let addr = listener.local_addr().expect("addr").to_string();
        let far = tokio::spawn(async move {
            let (mut sock, _) = listener.accept().await.expect("accept");
            let mut got = [0u8; 4];
            sock.read_exact(&mut got).await.expect("far read");
            sock.write_all(b"pong").await.expect("far write");
            got
        });
        let mut link = TcpTransport::connect(&addr).await.expect("connect");
        assert_eq!(link.baud_rate(), 0);
        assert!(link.set_baud_rate(115_200).is_err());
        link.write_all(b"ping").await.expect("write");
        link.flush().await.expect("flush");
        let mut got = [0u8; 4];
        timeout(Duration::from_secs(2), link.read_exact(&mut got))
            .await
            .expect("reply in time")
            .expect("read");
        assert_eq!(&got, b"pong");
        assert_eq!(&far.await.expect("far"), b"ping");
    }
}
