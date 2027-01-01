//! psxmon: command-line host for the PS1 debug monitor.

use std::io::{IsTerminal, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant as StdInstant};

use anyhow::{Context, Result, bail};
use clap::{Args, Parser, Subcommand};
use gdbstub::stub::DisconnectReason;
use psxmon::console::ConsoleLines;
use psxmon::crash::{self, Symbols};
use psxmon::gdb::MonTarget;
use psxmon::pcdrv::{NetPolicy, PcdrvServer, Quota, parse_net_target};
use psxmon::proto::{
    self, CAP_LZ4, CAP_SLOT, CAP_STOP, CAP_VRAM, CAP_WATCHDOG, HELLO, STOP, STOP_EXIT, STOP_FAULT,
    STOP_INTERRUPT,
};
use psxmon::rate::RateMeter;
use psxmon::screen;
use psxmon::session::{LoadOptions, Session, SessionError, deadline_after};
use psxmon::transport::{self, parse_tcp_port};
use psxmon::{
    AtconsTransport, SerialTransport, TcpTransport, Transport, atcons, bios, exe, h2700, iso, lz4,
    probe,
};

/// A session on whichever link --port names.
type MonSession = Session<Box<dyn Transport>>;

/// Largest target exit code passed through as the process exit status;
/// anything above it (or negative) exits with this value.
const EXIT_CODE_MAX: u8 = 123;
/// Exit status when the target did not stop before --timeout.
const EXIT_TIMEOUT: u8 = 124;
/// Exit status on a host, link or protocol error.
const EXIT_ERROR: u8 = 125;
/// Exit status when the target stopped without exiting (fault, breakpoint).
const EXIT_STOPPED: u8 = 126;

#[derive(Parser)]
#[command(
    name = "psxmon",
    version,
    about = "Host tool for the PS1 debug monitor"
)]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Args)]
struct Link {
    /// Serial device the monitor is on; `tcp:HOST:PORT` (or
    /// `tcp://HOST:PORT`) for a TCP link such as PCSX-Redux's SIO1 server;
    /// or `atcons[:BASE]` for the DTL-H2700's ISA card (base 0x1340 by
    /// default; x86 Linux, root). Left out (and no `PSXMON_PORT`), every
    /// FTDI USB serial port is PINGed at --baud, then every Pico-Dev if
    /// none answers, and the one that answers is used; no other kind of
    /// port is opened.
    #[arg(long, env = "PSXMON_PORT")]
    port: Option<String>,
    /// Line rate the monitor listens at after boot (not used on TCP or
    /// ATCONS).
    #[arg(long, default_value_t = 115200)]
    baud: u32,
    /// SIO1 reload to switch to after attaching (9 = 230400, 5 = 414720
    /// nominal; the host uses the true rate, 235200 and 423360).
    #[arg(long, value_name = "RELOAD")]
    fast_reload: Option<u16>,
    /// Seconds to PING for before giving up on the monitor (with no --port,
    /// on the FTDI ports and then on the Pico-Devs).
    #[arg(long, value_name = "SECS", default_value_t = 5.0)]
    attach_timeout: f64,
    /// Log to stderr: the rates tried and their outcome, and on a serial
    /// port every byte each way (hex), the RTS/DTR results at open and after
    /// each rate change. `run` adds load details and PCDRV calls, `gdb`
    /// stops, steps and breakpoints.
    #[arg(short, long)]
    verbose: bool,
}

#[derive(Args)]
struct RunArgs {
    /// Program to run (PS-EXE, ELF, CPE or PSF).
    file: PathBuf,
    #[command(flatten)]
    link: Link,
    /// Send the program LZ4-compressed when the monitor supports it (default).
    #[arg(long, overrides_with = "no_lz4")]
    lz4: bool,
    /// Send the program uncompressed.
    #[arg(long, overrides_with = "lz4")]
    no_lz4: bool,
    /// Longest LZ4 match copy per sequence.
    #[arg(long, value_name = "BYTES", default_value_t = lz4::DEFAULT_MAX_MATCH)]
    max_match: usize,
    /// Serve PCDRV file I/O from this directory.
    #[arg(long, value_name = "DIR")]
    pcdrv: Option<PathBuf>,
    /// Let the program open TCP connections with PCopen("tcp://HOST:PORT").
    #[arg(long)]
    pcdrv_net: bool,
    /// Allow only this HOST:PORT for --pcdrv-net, as the program writes it;
    /// repeatable.
    #[arg(long, value_name = "HOST:PORT", requires = "pcdrv_net", value_parser = net_target)]
    pcdrv_net_allow: Vec<String>,
    /// Seconds to let the program run. Without it, run until the program
    /// exits or stops, or psxmon is interrupted.
    #[arg(long, value_name = "SECS")]
    timeout: Option<f64>,
    /// Exit as soon as the target starts, leaving it running, instead of
    /// waiting for it to stop. The same as `--timeout 0`. PCDRV and console
    /// output are not served after this.
    #[arg(long)]
    detach: bool,
    /// ELF to take symbols from for a crash report (default: the program,
    /// when it is an ELF).
    #[arg(long, value_name = "FILE")]
    elf: Option<PathBuf>,
    /// Send RUN's features word: bit 0 keeps a board watchdog kicked while
    /// the program runs. Without it the monitor uses its default (kicked).
    #[arg(long, value_name = "N")]
    features: Option<u16>,
    /// Take a picture of the running program, as the `screenshot` command
    /// does, and let it go on.
    #[arg(long, value_name = "FILE", conflicts_with = "detach")]
    screenshot: Option<PathBuf>,
    /// Seconds after the start of the program at which --screenshot takes it.
    #[arg(
        long,
        value_name = "SECS",
        requires = "screenshot",
        default_value_t = 5.0
    )]
    screenshot_at: f64,
}

#[derive(Args)]
struct GdbArgs {
    /// Program to load (PS-EXE, ELF, CPE or PSF); gdb finds it halted on its
    /// first instruction. Without it, gdb attaches to whatever program the
    /// monitor has halted.
    file: Option<PathBuf>,
    #[command(flatten)]
    link: Link,
    /// Address to accept the gdb connection on.
    #[arg(long, value_name = "ADDR", default_value = "127.0.0.1:3333")]
    listen: String,
    /// Send the program uncompressed.
    #[arg(long)]
    no_lz4: bool,
    /// Longest LZ4 match copy per sequence.
    #[arg(long, value_name = "BYTES", default_value_t = lz4::DEFAULT_MAX_MATCH)]
    max_match: usize,
    /// Serve PCDRV file I/O from this directory.
    #[arg(long, value_name = "DIR")]
    pcdrv: Option<PathBuf>,
    /// Let the program open TCP connections with PCopen("tcp://HOST:PORT").
    #[arg(long)]
    pcdrv_net: bool,
    /// Allow only this HOST:PORT for --pcdrv-net, as the program writes it;
    /// repeatable.
    #[arg(long, value_name = "HOST:PORT", requires = "pcdrv_net", value_parser = net_target)]
    pcdrv_net_allow: Vec<String>,
    /// Run every single step on the target (plant a break, CONT, stop)
    /// instead of simulating it on the host where possible. Also set by
    /// PSXMON_STEP_SIM=0.
    #[arg(long)]
    real_step: bool,
}

#[derive(Subcommand)]
enum Cmd {
    /// Upload a program, run it, stream its console text to stdout, serve
    /// PCDRV, and exit with its exit code.
    Run(RunArgs),
    /// Serve one gdb remote connection (target remote HOST:PORT) to the
    /// target, optionally loading a program first. Console text goes to
    /// stdout and PCDRV is served, as with `run`.
    Gdb(GdbArgs),
    /// Reboot the console through the monitor: mask interrupts and jump to
    /// the BIOS at 0xBFC00000. Needs a monitor that answers ping.
    Reset {
        #[command(flatten)]
        link: Link,
    },
    /// Print the monitor's protocol version, capabilities and BIOS.
    Ping {
        #[command(flatten)]
        link: Link,
    },
    /// Read target memory to a file.
    Dump {
        #[arg(value_parser = parse_u32)]
        addr: u32,
        #[arg(value_parser = parse_u32)]
        len: u32,
        #[arg(short, long, value_name = "FILE")]
        output: PathBuf,
        #[command(flatten)]
        link: Link,
    },
    /// Download the target's VRAM to a file. The monitor saves the
    /// raw VRAM contents to ram at 0x80080000. If any memory write
    /// operation overwrites this area, the VRAM dump may be corrupted.
    Getvram {
        /// Output file (default: vram.bin, or vram.png with --png).
        #[arg(short, long, value_name = "FILE")]
        output: Option<PathBuf>,
        /// Write a PNG, 1024x512 or the --crop size, decoding the data as
        /// 16-bit 1555 pixels (the mask bit is ignored), instead of the raw bytes.
        #[arg(long)]
        png: bool,
        /// With --png, crop to WxH+X+Y pixels (offsets default to 0).
        #[arg(long, value_name = "WxH+X+Y", requires = "png", value_parser = parse_crop)]
        crop: Option<Crop>,
        /// Write the picture that was on screen as a PNG (default screen.png), in
        /// the display mode the program left. Which buffer was shown is a GUESS:
        /// the other likely buffers go to FILE-alt1.png and FILE-alt2.png.
        #[arg(long, conflicts_with_all = ["png", "crop"])]
        screen: bool,
        #[command(flatten)]
        link: Link,
    },
    /// Take a picture of a running program, as a PNG, and let it go on. For
    /// programs that have psyqo's own monitor, with Monitor::registerStop()
    /// and Monitor::registerVRAMCapture(), after takeOverKernel().
    Screenshot {
        #[arg(short, long, value_name = "FILE", default_value = "screenshot.png")]
        output: PathBuf,
        /// All of the VRAM, 1024x512 as 16-bit pixels, instead of the display.
        #[arg(long)]
        vram: bool,
        #[command(flatten)]
        link: Link,
    },
    /// Write a file into target memory.
    Write {
        #[arg(value_parser = parse_u32)]
        addr: u32,
        file: PathBuf,
        #[command(flatten)]
        link: Link,
    },
    /// Build an H2700 flash image: STOCK, a dump of the cart's own flash or
    /// the FLASH27 kit's H2700.IMG, with the OpenBIOS monitor (MONITOR, the
    /// openbios-h2700 ELF from a release) in its code cave and the entry
    /// jump pointed at it.
    PatchH2700 {
        stock: PathBuf,
        monitor: PathBuf,
        #[arg(short, long, value_name = "FILE")]
        output: PathBuf,
    },
    /// Reset the DTL-H2700's PS1 through its ISA card (x86 Linux, root).
    /// Mode 7 boots the monitor in the flash cave, other modes the stock
    /// BIOS. Then connect the card's host side and, in mode 7, copy the
    /// boot's console text to stdout until the monitor's HELLO.
    H2700Reset {
        /// Reset mode.
        #[arg(long, default_value_t = 7)]
        mode: u8,
        /// The card: atcons or atcons:BASE.
        #[arg(long, default_value = "atcons")]
        port: String,
        /// Reset only; leave the card's host side closed.
        #[arg(long)]
        no_connect: bool,
        /// Seconds to wait for the monitor's HELLO after a mode 7 reset (0:
        /// do not wait).
        #[arg(long, value_name = "SECS", default_value_t = 5.0)]
        console: f64,
    },
    /// Build a bootable disc image from EXE, a PS-EXE, as PSX.EXE: the same
    /// `.bin` as PCSX-Redux's exe2iso, plus a `.cue` next to it.
    Mkdisc {
        exe: PathBuf,
        /// The `.bin` to write; the `.cue` gets the same name.
        #[arg(short, long, value_name = "FILE")]
        output: PathBuf,
        /// License for sectors 0-15: an SDK file (2336-byte sectors) or the
        /// start of a raw 2352-byte image. Without it they are zeroed.
        #[arg(long, value_name = "FILE")]
        license: Option<PathBuf>,
        /// Leave out the 150 blank sectors after the end of the volume.
        #[arg(long)]
        no_pad: bool,
    },
}

fn parse_u32(s: &str) -> std::result::Result<u32, String> {
    let r = match s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Some(hex) => u32::from_str_radix(&hex.replace('_', ""), 16),
        None => s.replace('_', "").parse(),
    };
    r.map_err(|e| format!("{s}: {e}"))
}

fn seconds(secs: f64, what: &str) -> Result<Duration> {
    Duration::try_from_secs_f64(secs).with_context(|| format!("{what}: bad number of seconds"))
}

/// Whether `run` should start the target and exit without waiting for it to
/// stop: `--detach`, or `--timeout 0` (fire-and-forget).
fn detaches(detach: bool, timeout: Option<f64>) -> bool {
    detach || timeout == Some(0.0)
}

/// With no --timeout, `run` waits for the stop in slices of this length.
const FOREVER_SLICE: Duration = Duration::from_secs(3600);

/// How long to PING at each rate other than --baud before trying the next.
const PROBE_WAIT: Duration = Duration::from_secs(1);
/// How long a running program gets to stop for --screenshot: it looks for a
/// STOP once per frame, or after the PCDRV call it is in.
const STOP_WAIT: Duration = Duration::from_secs(3);

/// How long to wait for a HELLO pending on the ATCONS card before PINGing.
const HELLO_WAIT: Duration = Duration::from_millis(300);

async fn attach(link: &Link) -> Result<MonSession> {
    transport::set_link_log(link.verbose);
    let port = match &link.port {
        Some(port) => port.clone(),
        None => {
            let wait = seconds(link.attach_timeout, "--attach-timeout")?;
            let port = probe::find(link.baud, wait).await?;
            eprintln!("psxmon: monitor found on {port}");
            port
        }
    };
    if let Some(base) = atcons::parse_port(&port) {
        return attach_atcons(link, base.map_err(anyhow::Error::msg)?).await;
    }
    if let Some(addr) = parse_tcp_port(&port) {
        return attach_tcp(link, addr).await;
    }
    let io = SerialTransport::open(&port, link.baud).with_context(|| format!("opening {port}"))?;
    let mut s: MonSession = Session::new(Box::new(io));
    // A monitor an earlier SET_BAUD left at a faster rate does not answer at
    // --baud, so fall back to the rates it can have been left at: the boot
    // rate, reload 9, and whatever --fast-reload names, each at the rate
    // SIO1 really sends at.
    let mut rates = vec![link.baud, proto::sio1_rate(18), proto::sio1_true_rate(9)];
    rates.extend(link.fast_reload.map(proto::sio1_true_rate));
    let mut seen = Vec::new();
    rates.retain(|r| {
        let fresh = !seen.contains(r);
        seen.push(*r);
        fresh
    });
    let first_wait = seconds(link.attach_timeout, "--attach-timeout")?;
    let Some(rate) = s.attach_at(&rates, first_wait, PROBE_WAIT).await? else {
        bail!("no PONG from the monitor on {port} at {rates:?} baud");
    };
    if rate != link.baud {
        eprintln!("psxmon: monitor answered at {rate} baud, not {}", link.baud);
    }
    // Anything before the first PONG is boot or line noise, not program text.
    s.take_text();
    if let Some(reload) = link.fast_reload {
        let rate = s.negotiate_rate(reload).await?;
        if rate != proto::sio1_true_rate(reload) {
            eprintln!("psxmon: reload {reload} did not answer, staying at {rate} baud");
        }
    }
    Ok(s)
}

/// Attach over TCP: PING until PONG. The far end owns the line rate, so
/// there is no rate to probe or change.
async fn attach_tcp(link: &Link, addr: &str) -> Result<MonSession> {
    if link.fast_reload.is_some() {
        bail!("--fast-reload: a TCP link has no line rate");
    }
    let io = TcpTransport::connect(addr)
        .await
        .with_context(|| format!("connecting to {addr}"))?;
    let mut s: MonSession = Session::new(Box::new(io));
    let wait = seconds(link.attach_timeout, "--attach-timeout")?;
    if !s.ping(wait, &[]).await? {
        bail!("no PONG from the monitor at {addr}");
    }
    // Anything before the first PONG is boot text, not the program's.
    s.take_text();
    Ok(s)
}

/// Attach on the ATCONS card: read the HELLO the monitor may have left in
/// the word channel at start-up (a later reader would otherwise take it for
/// a reply), then PING.
async fn attach_atcons(link: &Link, base: u16) -> Result<MonSession> {
    if link.fast_reload.is_some() {
        bail!("--fast-reload: ATCONS has no line rate");
    }
    let io = AtconsTransport::open(base)
        .with_context(|| format!("opening the ATCONS card at 0x{base:04x}"))?;
    let mut s: MonSession = Session::new(Box::new(io));
    s.wait_frame(&[HELLO], deadline_after(HELLO_WAIT)).await?;
    let wait = seconds(link.attach_timeout, "--attach-timeout")?;
    if !s.ping(wait, &[]).await? {
        bail!("no PONG from the monitor on the ATCONS card at 0x{base:04x}");
    }
    s.take_text();
    Ok(s)
}

/// Reset the H2700's PS1 through the card, and with mode 7 show the boot's
/// console text and wait for the monitor's HELLO.
async fn h2700_reset(port: &str, mode: u8, connect: bool, console: f64) -> Result<ExitCode> {
    let base = atcons::parse_port(port)
        .with_context(|| format!("{port}: not an ATCONS port (want atcons[:BASE])"))?
        .map_err(anyhow::Error::msg)?;
    let mut ports = atcons::IoPorts::open(base)
        .with_context(|| format!("opening the ATCONS card at 0x{base:04x}"))?;
    let reply = atcons::reset_card(&mut ports, mode, connect);
    eprintln!("psxmon: reset the card at 0x{base:04x} into mode {mode}");
    if !connect {
        return Ok(ExitCode::SUCCESS);
    }
    if mode != 7 || console <= 0.0 {
        match reply {
            Some(r) => eprintln!("psxmon: connect reply 0x{r:02x}"),
            None => eprintln!("psxmon: no connect reply"),
        }
        return Ok(ExitCode::SUCCESS);
    }
    let mut sink = stdout_console();
    // Under the monitor the "reply" is the first byte of the boot's console
    // text (the stock BIOS answers the connect byte; OpenBIOS takes it as a
    // keypress).
    if let Some(r) = reply {
        sink(&[r]);
    }
    let mut s = Session::new(AtconsTransport::with_ports(ports));
    s.set_console(Some(sink));
    let deadline = deadline_after(seconds(console, "--console")?);
    match s.wait_frame(&[HELLO], deadline).await? {
        Some(h) => {
            let w = |i: usize| h.words.get(i).copied().unwrap_or(0);
            let bios = u32::from(w(2)) | (u32::from(w(3)) << 16);
            eprintln!(
                "psxmon: HELLO protocol {} caps {} bios 0x{bios:08x} {}",
                w(0),
                describe_caps(w(1)),
                bios::bios_name(bios)
            );
            Ok(ExitCode::SUCCESS)
        }
        None => bail!("no HELLO from the monitor within {console} s"),
    }
}

fn describe_caps(caps: u16) -> String {
    let mut names = vec![];
    if caps & CAP_LZ4 != 0 {
        names.push("lz4");
    }
    if caps & CAP_STOP != 0 {
        names.push("stop");
    }
    if caps & CAP_SLOT != 0 {
        names.push("slot");
    }
    if caps & CAP_WATCHDOG != 0 {
        names.push("watchdog");
    }
    if caps & CAP_VRAM != 0 {
        names.push("vram");
    }
    format!(
        "0x{caps:04x} ({})",
        if names.is_empty() {
            "none".into()
        } else {
            names.join(", ")
        }
    )
}

/// Where `reset` puts [`RESET_STUB`]: the usual program start, clear of the
/// monitor's core (kernel cave) and of the retail loader (0x801C0000).
const RESET_STUB_ADDR: u32 = 0x8001_0000;

/// RUN enters the target with interrupts enabled (PROTOCOL.md: the monitor's
/// RUN SR), and WRITE_MEM stores bytes, so the masking runs on the target:
/// word stores to I_MASK and I_STAT, SR to 0, then into the BIOS.
const RESET_STUB: [u32; 7] = [
    0x3c08_1f80, // lui   t0, 0x1f80
    0xad00_1074, // sw    zero, 0x1074(t0)   I_MASK
    0xad00_1070, // sw    zero, 0x1070(t0)   I_STAT
    0x4080_6000, // mtc0  zero, $12          SR
    0x3c08_bfc0, // lui   t0, 0xbfc0
    0x0100_0008, // jr    t0
    0x0000_0000, // nop
];

async fn reset(link: Link) -> Result<ExitCode> {
    let mut s = attach(&link).await?;
    let stub: Vec<u8> = RESET_STUB.iter().flat_map(|w| w.to_le_bytes()).collect();
    s.write_mem(RESET_STUB_ADDR, &stub).await?;
    s.run(RESET_STUB_ADDR, 0, 0).await?;
    eprintln!("psxmon: reset: jumped to 0xbfc00000");
    Ok(ExitCode::SUCCESS)
}

async fn ping(link: Link) -> Result<ExitCode> {
    let s = attach(&link).await?;
    match s.version {
        Some(v) => println!("protocol {v}"),
        None => println!("protocol unknown"),
    }
    println!("caps {}", describe_caps(s.caps));
    match s.bios {
        Some(b) => println!("bios 0x{b:08x} {}", bios::bios_name(b)),
        None => println!("bios not reported"),
    }
    Ok(ExitCode::SUCCESS)
}

/// `--pcdrv-net-allow` values: HOST:PORT with a numeric port.
fn net_target(text: &str) -> std::result::Result<String, String> {
    parse_net_target(text)
        .map(|_| text.to_owned())
        .map_err(|e| e.to_string())
}

/// The PCDRV server `--pcdrv` and `--pcdrv-net` ask for, if any.
fn pcdrv_server(
    dir: Option<PathBuf>,
    net: bool,
    allow: Vec<String>,
) -> Result<Option<PcdrvServer>> {
    let mut server = match dir {
        Some(dir) => PcdrvServer::new(&dir, Quota::default())
            .with_context(|| format!("PCDRV dir {}", dir.display()))?,
        None if net => PcdrvServer::without_files(Quota::default()),
        None => return Ok(None),
    };
    server.set_net(NetPolicy {
        enabled: net,
        allow,
    });
    Ok(Some(server))
}

/// The picture `run --screenshot` still has to take.
struct Shot {
    path: PathBuf,
    /// When to send STOP, or once that is done, to say that nothing came of it.
    next: tokio::time::Instant,
    /// Set once STOP is sent: how long the run goes on for it at least. A STOP
    /// answered after the end would leave the program stopped.
    asked: Option<tokio::time::Instant>,
}

/// When the run ends: at the end of --timeout, or with the wait for the stop
/// that --screenshot has asked for.
fn run_end(end: Option<tokio::time::Instant>, shot: Option<&Shot>) -> Option<tokio::time::Instant> {
    let asked = shot.and_then(|s| s.asked);
    end.map(|end| asked.map_or(end, |asked| end.max(asked)))
}

async fn run(args: RunArgs) -> Result<ExitCode> {
    let RunArgs {
        file,
        link,
        lz4: _,
        no_lz4,
        max_match,
        pcdrv,
        pcdrv_net,
        pcdrv_net_allow,
        timeout,
        detach,
        elf,
        features,
        screenshot,
        screenshot_at,
    } = args;
    // --timeout 0 is the fire-and-forget case, the same as --detach.
    let detach = detaches(detach, timeout);
    let verbose = link.verbose;
    let lz4 = !no_lz4;
    if max_match < 7 {
        bail!("--max-match must be at least 7");
    }
    let limit = timeout.map(|t| seconds(t, "--timeout")).transpose()?;
    let shot_after = seconds(screenshot_at, "--screenshot-at")?;
    if screenshot.is_some() && limit.is_some_and(|limit| limit <= shot_after) {
        bail!("--screenshot-at {screenshot_at} is not before the end of --timeout");
    }
    let image = exe::load(&file).with_context(|| format!("loading {}", file.display()))?;
    let syms = symbols(elf.as_deref(), &file)?;
    let mut server = pcdrv_server(pcdrv, pcdrv_net, pcdrv_net_allow)?;
    let mut s = attach(&link).await?;
    s.verbose = verbose;
    let opts = LoadOptions {
        lz4,
        max_match,
        ..Default::default()
    };
    // A progress line only where someone watches it, and not under -v,
    // whose own lines would break it up.
    let show_progress = std::io::stderr().is_terminal() && !verbose;
    let t0 = StdInstant::now();
    let meter = Arc::new(Mutex::new(RateMeter::default()));
    // Bytes on the link before this segment, and in all of them.
    let mut link_base: usize = 0;
    let mut image_bytes: usize = 0;
    let mut any_lz4 = false;
    let nsegs = image.segments.len();
    for (i, seg) in image.segments.iter().enumerate() {
        let mut show = show_progress.then(|| {
            let what = if nsegs > 1 {
                format!("0x{:08x} ({}/{nsegs})", seg.addr, i.saturating_add(1))
            } else {
                format!("0x{:08x}", seg.addr)
            };
            progress_line(what)
        });
        let m = Arc::clone(&meter);
        let base = link_base;
        s.progress = Some(Box::new(move |sent: usize, total: usize| {
            m.lock()
                .unwrap_or_else(PoisonError::into_inner)
                .record(t0.elapsed(), base.saturating_add(sent));
            if let Some(p) = show.as_mut() {
                p(sent, total);
            }
        }));
        let st = s.load(seg.addr, &seg.data, &opts).await;
        s.progress = None;
        if show_progress {
            clear_line();
        }
        let st = st?;
        link_base = link_base.saturating_add(st.lz4_bytes.unwrap_or(st.bytes));
        image_bytes = image_bytes.saturating_add(st.bytes);
        any_lz4 |= st.lz4_bytes.is_some();
        if verbose {
            let how = st
                .lz4_bytes
                .map_or("plain".to_string(), |n| format!("lz4 {n} bytes"));
            eprintln!(
                "psxmon: loaded {} bytes at 0x{:08x} ({how})",
                st.bytes, seg.addr
            );
        }
    }
    eprintln!(
        "{}",
        load_summary(
            image_bytes,
            link_base,
            any_lz4,
            t0.elapsed(),
            &meter.lock().unwrap_or_else(PoisonError::into_inner)
        )
    );
    if verbose {
        eprintln!(
            "psxmon: load took {} ms {}; run pc=0x{:08x} gp=0x{:08x} sp=0x{:08x}",
            t0.elapsed().as_millis(),
            match s.transport().baud_rate() {
                0 => format!("on {}", link.port.as_deref().unwrap_or_default()),
                b => format!("at {b} baud"),
            },
            image.pc,
            image.gp,
            image.sp
        );
    }
    s.set_console(Some(stdout_console()));
    s.run_with_features(image.pc, image.gp, image.sp, features)
        .await?;
    if detach {
        if let Some(sv) = server.as_mut() {
            sv.close_all();
        }
        eprintln!("psxmon: started, target running (detached)");
        return Ok(ExitCode::SUCCESS);
    }
    let mut end = limit.map(deadline_after);
    let mut shot = screenshot.map(|path| Shot {
        path,
        next: deadline_after(shot_after),
        asked: None,
    });
    let result = loop {
        let deadline = run_end(end, shot.as_ref()).unwrap_or_else(|| deadline_after(FOREVER_SLICE));
        let wake = shot.as_ref().map_or(deadline, |s| deadline.min(s.next));
        let r = s.run_until_stop(wake, server.as_mut()).await?;
        if let Some(stop) = &r.stop {
            // The stop can come late: the program may have been busy.
            match shot.take_if(|s| s.asked.is_some() && stop.reason == STOP_INTERRUPT) {
                Some(shot) => {
                    end_console_line();
                    let stopped = tokio::time::Instant::now();
                    if let Err(e) = take_screenshot(&mut s, &shot.path, false).await {
                        eprintln!("psxmon: no screenshot: {e:#}");
                    }
                    s.cont().await?;
                    // The program did not run meanwhile.
                    end = end.and_then(|end| end.checked_add(stopped.elapsed()));
                    continue;
                }
                None => break r,
            }
        }
        let now = tokio::time::Instant::now();
        if let Some(shot) = shot.as_mut().filter(|s| now >= s.next) {
            if shot.asked.is_some() {
                eprintln!(
                    "psxmon: no screenshot yet: the program does not stop, see psyqo::Monitor::registerStop()"
                );
                shot.next = deadline_after(FOREVER_SLICE);
            } else {
                s.send(STOP, &[]).await?;
                shot.next = deadline_after(STOP_WAIT);
                shot.asked = Some(shot.next);
            }
        }
        if run_end(end, shot.as_ref()).is_some_and(|end| now >= end) {
            break r;
        }
    };
    if let Some(sv) = server.as_mut() {
        sv.close_all();
    }
    end_console_line();
    Ok(match (result.stop, result.exit_code) {
        (_, Some(code)) => {
            eprintln!("psxmon: exit code {code} (0x{code:x})");
            ExitCode::from(exit_status(code))
        }
        (Some(stop), None) => {
            debug_assert_ne!(stop.reason, STOP_EXIT);
            eprintln!(
                "psxmon: target stopped: {} at 0x{:08x}, a=0x{:08x} b=0x{:08x}",
                stop.reason_name(),
                stop.epc,
                stop.a,
                stop.b
            );
            if stop.reason == STOP_FAULT {
                eprint!("{}", crash::gather(&mut s, stop).await.report(&syms));
            }
            ExitCode::from(EXIT_STOPPED)
        }
        (None, None) => {
            eprintln!("psxmon: timed out after {} s", timeout.unwrap_or_default());
            ExitCode::from(EXIT_TIMEOUT)
        }
    })
}

/// Symbols for a crash report: from `elf` when given (an error if it cannot
/// be read), else from the program when it is an ELF, else none.
fn symbols(elf: Option<&Path>, program: &Path) -> Result<Symbols> {
    if let Some(path) = elf {
        let file = std::fs::read(path).with_context(|| format!("reading {}", path.display()))?;
        let syms =
            exe::elf_symbols(&file).with_context(|| format!("symbols from {}", path.display()))?;
        return Ok(Symbols::new(syms));
    }
    Ok(std::fs::read(program)
        .ok()
        .and_then(|f| exe::elf_symbols(&f).ok())
        .map(Symbols::new)
        .unwrap_or_default())
}

/// The target's console text as it goes to stdout, shared with
/// [`end_console_line`].
static CONSOLE: Mutex<Option<ConsoleLines>> = Mutex::new(None);

fn write_stdout(bytes: &[u8]) {
    if bytes.is_empty() {
        return;
    }
    let mut out = std::io::stdout().lock();
    let _ = out.write_all(bytes);
    let _ = out.flush();
}

/// The target's console text to stdout: raw when stdout is piped, so logs
/// and expected-output files see exactly the target's bytes, and with
/// [`psxmon::console::TTY_PREFIX`] on each line when it is a terminal. Under `-v`, whole
/// lines only, so link lines never land inside one.
fn stdout_console() -> psxmon::session::Console {
    let lines = ConsoleLines::new(std::io::stdout().is_terminal(), transport::link_log_on());
    *CONSOLE.lock().unwrap_or_else(PoisonError::into_inner) = Some(lines);
    Box::new(|bytes: &[u8]| {
        let out = CONSOLE
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .as_mut()
            .map(|c| c.feed(bytes));
        write_stdout(&out.unwrap_or_default());
    })
}

/// Write out what the target's text left held or open, so psxmon's closing
/// message starts on a line of its own.
fn end_console_line() {
    let out = CONSOLE
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .as_mut()
        .map(ConsoleLines::finish);
    write_stdout(&out.unwrap_or_default());
}

/// Whether stderr takes escape sequences. Always on outside Windows; on
/// Windows, only once [`enable_vt`] has turned on virtual terminal
/// processing for the console.
static VT: AtomicBool = AtomicBool::new(!cfg!(windows));

/// The width a line is blanked to when escape sequences are unavailable.
const PLAIN_WIDTH: usize = 79;

/// Turn on escape sequence processing for the stderr console, where the
/// progress line goes. cmd.exe and older consoles print them literally
/// otherwise. On failure the progress line is redrawn with spaces instead.
#[cfg(windows)]
fn enable_vt() {
    use windows_sys::Win32::Foundation::INVALID_HANDLE_VALUE;
    use windows_sys::Win32::System::Console::{
        ENABLE_PROCESSED_OUTPUT, ENABLE_VIRTUAL_TERMINAL_PROCESSING, GetConsoleMode, GetStdHandle,
        STD_ERROR_HANDLE, SetConsoleMode,
    };
    // SAFETY: plain Win32 calls on the process's own stderr handle; `mode`
    // outlives the call that writes it.
    let ok = unsafe {
        let h = GetStdHandle(STD_ERROR_HANDLE);
        let mut mode = 0;
        !h.is_null()
            && h != INVALID_HANDLE_VALUE
            && GetConsoleMode(h, &mut mode) != 0
            && SetConsoleMode(
                h,
                mode | ENABLE_PROCESSED_OUTPUT | ENABLE_VIRTUAL_TERMINAL_PROCESSING,
            ) != 0
    };
    VT.store(ok, Ordering::Relaxed);
}

#[cfg(not(windows))]
fn enable_vt() {}

/// Blank the current stderr line and return to its start.
fn clear_line() {
    if VT.load(Ordering::Relaxed) {
        eprint!("\r\x1b[K");
    } else {
        eprint!("\r{:PLAIN_WIDTH$}\r", "");
    }
}

/// The line printed after every load: what went over, how long it took, and
/// the link's average and peak rates (wire bytes, so compressed under LZ4).
fn load_summary(
    image_bytes: usize,
    link_bytes: usize,
    lz4: bool,
    took: Duration,
    meter: &RateMeter,
) -> String {
    let kbs = |r: Option<f64>| r.map_or("-".to_string(), |r| format!("{:.0}", r / 1000.0));
    let link = if lz4 {
        format!(" ({link_bytes} on the link with LZ4)")
    } else {
        String::new()
    };
    format!(
        "psxmon: loaded {image_bytes} bytes{link} in {} ms: {} kB/s average, {} kB/s peak",
        took.as_millis(),
        kbs(meter.average()),
        kbs(meter.peak())
    )
}

/// A progress callback that redraws one stderr line for the upload of
/// `what`, with the link rate since the upload started.
fn progress_line(what: String) -> psxmon::session::Progress {
    let start = StdInstant::now();
    Box::new(move |sent: usize, total: usize| {
        let pct = sent.saturating_mul(100).checked_div(total).unwrap_or(100);
        let secs = start.elapsed().as_secs_f64();
        let rate = if secs > 0.0 {
            format!(", {:.0} kB/s", sent as f64 / secs / 1000.0)
        } else {
            String::new()
        };
        let line = format!("psxmon: uploading {what}: {pct}% of {total} bytes{rate}");
        if VT.load(Ordering::Relaxed) {
            eprint!("\r\x1b[K{line}");
        } else {
            eprint!("\r{line:<PLAIN_WIDTH$}");
        }
    })
}

fn gdb(args: GdbArgs) -> Result<ExitCode> {
    let GdbArgs {
        file,
        link,
        listen,
        no_lz4,
        max_match,
        pcdrv,
        pcdrv_net,
        pcdrv_net_allow,
        real_step,
    } = args;
    let verbose = link.verbose;
    if max_match < 7 {
        bail!("--max-match must be at least 7");
    }
    let image = file
        .as_ref()
        .map(|f| exe::load(f).with_context(|| format!("loading {}", f.display())))
        .transpose()?;
    let server = pcdrv_server(pcdrv, pcdrv_net, pcdrv_net_allow)?;
    // Bind first, so a busy port fails before the target is touched.
    let listener =
        std::net::TcpListener::bind(&listen).with_context(|| format!("listening on {listen}"))?;
    // gdbstub's event loop blocks, so the session gets a runtime of its own
    // that each target operation drives with block_on.
    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()?;
    let mut s = rt.block_on(attach(&link))?;
    s.verbose = verbose;
    s.set_console(Some(stdout_console()));
    let mut t = MonTarget::new(rt, s, server);
    t.verbose = verbose;
    t.step_sim = !real_step && psxmon::gdb::step_sim_from_env();
    if let Some(img) = &image {
        let opts = LoadOptions {
            lz4: !no_lz4,
            max_match,
            ..Default::default()
        };
        t.start_program(img, &opts)?;
        eprintln!(
            "psxmon: program loaded, halted at its entry 0x{:08x}",
            img.pc
        );
    } else if !t.has_context()? {
        eprintln!(
            "psxmon: the monitor has no halted program: gdb will read zeroed registers \
             and cannot continue or step"
        );
    }
    eprintln!("psxmon: waiting for gdb on {listen}");
    let (conn, peer) = listener.accept().context("accepting the gdb connection")?;
    conn.set_nodelay(true)?;
    eprintln!("psxmon: gdb connected from {peer}");
    let reason = t.serve(conn)?;
    end_console_line();
    if let Some(sv) = t.pcdrv_mut() {
        sv.close_all();
    }
    Ok(match (reason, t.exit_code) {
        (_, Some(code)) => {
            eprintln!("psxmon: exit code {code} (0x{code:x})");
            ExitCode::from(exit_status(code))
        }
        (DisconnectReason::Kill, None) => {
            eprintln!("psxmon: gdb killed the session; target left halted");
            ExitCode::SUCCESS
        }
        (_, None) => {
            eprintln!("psxmon: gdb detached; target left halted");
            ExitCode::SUCCESS
        }
    })
}

async fn dump(addr: u32, len: u32, output: PathBuf, link: Link) -> Result<ExitCode> {
    let mut s = attach(&link).await?;
    let data = s.read_mem(addr, len).await?;
    std::fs::write(&output, &data[..len as usize])
        .with_context(|| format!("writing {}", output.display()))?;
    eprintln!(
        "psxmon: read {len} bytes at 0x{addr:08x} to {}",
        output.display()
    );
    Ok(ExitCode::SUCCESS)
}

const VRAM_ADDR: u32 = 0x8008_0000;
const VRAM_WIDTH: u32 = 1024;
const VRAM_HEIGHT: u32 = 512;
const VRAM_BYTES: u32 = 0x10_0000;

/// A VRAM sub-rectangle in pixels.
#[derive(Clone, Copy)]
struct Crop {
    w: u32,
    h: u32,
    x: u32,
    y: u32,
}

impl Crop {
    const FULL: Self = Self {
        w: VRAM_WIDTH,
        h: VRAM_HEIGHT,
        x: 0,
        y: 0,
    };
}

/// Parse WxH+X+Y (the offsets are optional and default to 0) and check that
/// the rectangle is non-empty and inside the 1024x512 surface.
fn parse_crop(s: &str) -> Result<Crop, String> {
    let bad = || format!("expected WxH+X+Y, got {s:?}");
    let num = |t: &str| t.parse::<u32>().map_err(|_| bad());
    let (w, rest) = s.split_once('x').ok_or_else(bad)?;
    let mut parts = rest.split('+');
    let h = parts.next().ok_or_else(bad)?;
    let x = parts.next().map_or(Ok(0), num)?;
    let y = parts.next().map_or(Ok(0), num)?;
    if parts.next().is_some() {
        return Err(bad());
    }
    let c = Crop {
        w: num(w)?,
        h: num(h)?,
        x,
        y,
    };
    let fits = c.x.checked_add(c.w).is_some_and(|r| r <= VRAM_WIDTH)
        && c.y.checked_add(c.h).is_some_and(|b| b <= VRAM_HEIGHT);
    if c.w == 0 || c.h == 0 || !fits {
        return Err(format!(
            "crop {s:?} is empty or outside the {VRAM_WIDTH}x{VRAM_HEIGHT} surface"
        ));
    }
    Ok(c)
}

/// Expand a 5-bit channel to 8 bits, replicating the top bits into the low.
fn expand5(v: u16) -> u8 {
    let v = u8::try_from(v & 0x1f).unwrap_or(0);
    (v << 3) | (v >> 2)
}

/// Decode the crop rectangle of little-endian 1555 pixels (R in bits 0-4,
/// G 5-9, B 10-14) to opaque RGB8.
fn vram_to_rgb(raw: &[u8], crop: Crop) -> Vec<u8> {
    raw.chunks(VRAM_WIDTH as usize * 2)
        .skip(crop.y as usize)
        .take(crop.h as usize)
        .flat_map(|row| {
            row.as_chunks::<2>()
                .0
                .iter()
                .skip(crop.x as usize)
                .take(crop.w as usize)
        })
        .flat_map(|&p| {
            let px = u16::from_le_bytes(p);
            [expand5(px), expand5(px >> 5), expand5(px >> 10)]
        })
        .collect()
}

fn write_png(path: &Path, rgb: &[u8], crop: Crop) -> Result<()> {
    let file =
        std::fs::File::create(path).with_context(|| format!("writing {}", path.display()))?;
    let mut enc = png::Encoder::new(std::io::BufWriter::new(file), crop.w, crop.h);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    let ctx = || format!("writing {}", path.display());
    let mut writer = enc.write_header().with_context(ctx)?;
    writer.write_image_data(rgb).with_context(ctx)?;
    writer.finish().with_context(ctx)
}

async fn getvram(
    output: Option<PathBuf>,
    png: bool,
    crop: Option<Crop>,
    screen: bool,
    link: Link,
) -> Result<ExitCode> {
    if screen {
        return getscreen(output, link).await;
    }
    if !png {
        let output = output.unwrap_or_else(|| PathBuf::from("vram.bin"));
        return dump(VRAM_ADDR, VRAM_BYTES, output, link).await;
    }
    let output = output.unwrap_or_else(|| PathBuf::from("vram.png"));
    let crop = crop.unwrap_or(Crop::FULL);
    let mut s = attach(&link).await?;
    let data = s.read_mem(VRAM_ADDR, VRAM_BYTES).await?;
    let raw = data
        .get(..VRAM_BYTES as usize)
        .context("short read from target")?;
    write_png(&output, &vram_to_rgb(raw, crop), crop)?;
    eprintln!(
        "psxmon: read {VRAM_BYTES} bytes at 0x{VRAM_ADDR:08x} to {}",
        output.display()
    );
    Ok(ExitCode::SUCCESS)
}

/// `getvram --screen`: the guessed on-screen picture, plus the other candidates.
async fn getscreen(output: Option<PathBuf>, link: Link) -> Result<ExitCode> {
    let output = output.unwrap_or_else(|| PathBuf::from("screen.png"));
    let mut s = attach(&link).await?;
    let block = s.read_mem(screen::STATE_ADDR, screen::STATE_LEN).await?;
    let state = screen::GpuState::parse(&block).context(
        "no GPU state at 0x80180000: the monitor predates it, or a program has overwritten it",
    )?;
    let data = s.read_mem(VRAM_ADDR, VRAM_BYTES).await?;
    let vram = data
        .get(..VRAM_BYTES as usize)
        .context("short read from target")?;
    let mode = state.mode();
    eprintln!(
        "psxmon: display {}x{} {}-bit{}{}, drawing area at {},{}",
        mode.width,
        mode.height,
        if mode.depth24 { 24 } else { 15 },
        if mode.interlaced { " interlaced" } else { "" },
        if mode.pal { " PAL" } else { "" },
        state.draw_x,
        state.draw_y
    );
    if !mode.display_on {
        eprintln!(
            "psxmon: the display was off, so the screen was black; \
             writing the buffers it would have shown anyway"
        );
    }
    let size = Crop {
        w: mode.width,
        h: mode.height,
        x: 0,
        y: 0,
    };
    for (i, c) in screen::candidates(&state, vram).iter().enumerate() {
        let path = if i == 0 {
            output.clone()
        } else {
            alt_path(&output, i)
        };
        write_png(&path, &screen::picture(vram, c.x, c.y, &mode), size)?;
        let what = match c.why {
            screen::Why::Neighbour => "the neighbour buffer closest to the one being drawn",
            screen::Why::DrawBuffer => "the buffer being drawn",
            screen::Why::DrawArea => "the drawing area's corner",
        };
        let label = if i == 0 { "guess" } else { "alternative" };
        eprintln!(
            "psxmon: {label}: VRAM {},{} ({what}) to {}",
            c.x,
            c.y,
            path.display()
        );
    }
    Ok(ExitCode::SUCCESS)
}

/// The display, or all of the VRAM, of a halted program to a PNG.
async fn take_screenshot(s: &mut MonSession, output: &Path, vram: bool) -> Result<()> {
    // The monitor in the program has its own capabilities.
    if !s.ping(PROBE_WAIT, &[]).await? {
        bail!("no PONG from the program");
    }
    if s.caps & CAP_VRAM == 0 {
        bail!("the program does not offer its VRAM, see psyqo::Monitor::registerVRAMCapture()");
    }
    let ([x, y, w, h], stat) = if vram {
        ([0, 0, 1024, 512], 0)
    } else {
        s.get_display().await?
    };
    let depth24 = screen::Mode::from_gpustat(stat).depth24;
    let raw = s.read_vram(x, y, w, h).await?;
    let width = u32::from(w);
    let size = Crop {
        w: if depth24 {
            width.wrapping_mul(2) / 3
        } else {
            width
        },
        h: u32::from(h),
        x: 0,
        y: 0,
    };
    write_png(output, &screen::region(&raw, depth24), size)?;
    eprintln!("psxmon: {}x{} to {}", size.w, size.h, output.display());
    Ok(())
}

/// `screenshot`: attaching stops a program that looks for a STOP, since the
/// first byte of a PING is one to it.
async fn screenshot(output: &Path, vram: bool, link: Link) -> Result<ExitCode> {
    let mut s = attach(&link).await?;
    let taken = take_screenshot(&mut s, output, vram).await;
    // Whatever came of it, the program goes on. After a crash it can't.
    match s.cont().await {
        Err(SessionError::Monitor { .. }) => {}
        r => r?,
    }
    taken?;
    Ok(ExitCode::SUCCESS)
}

/// `screen.png` -> `screen-alt1.png`.
fn alt_path(output: &Path, i: usize) -> PathBuf {
    let stem = output
        .file_stem()
        .map_or_else(|| "screen".into(), |s| s.to_string_lossy().into_owned());
    output.with_file_name(format!("{stem}-alt{i}.png"))
}

async fn write(addr: u32, file: PathBuf, link: Link) -> Result<ExitCode> {
    let data = std::fs::read(&file).with_context(|| format!("reading {}", file.display()))?;
    let mut s = attach(&link).await?;
    s.write_mem(addr, &data).await?;
    eprintln!("psxmon: wrote {} bytes at 0x{addr:08x}", data.len());
    Ok(ExitCode::SUCCESS)
}

fn patch_h2700(stock: &Path, monitor: &Path, output: &Path) -> Result<ExitCode> {
    let stock_bytes =
        std::fs::read(stock).with_context(|| format!("reading {}", stock.display()))?;
    let mon = exe::load(monitor).with_context(|| format!("loading {}", monitor.display()))?;
    let img = h2700::patch(&stock_bytes, &mon).with_context(|| stock.display().to_string())?;
    std::fs::write(output, img).with_context(|| format!("writing {}", output.display()))?;
    eprintln!(
        "psxmon: {}: monitor {} bytes, entry 0x{:08x}",
        output.display(),
        mon.total_bytes(),
        mon.pc
    );
    Ok(ExitCode::SUCCESS)
}

fn mkdisc(exe_path: &Path, output: &Path, license: Option<&Path>, pad: bool) -> Result<ExitCode> {
    let exe = std::fs::read(exe_path).with_context(|| format!("reading {}", exe_path.display()))?;
    let lic = license
        .map(|p| std::fs::read(p).with_context(|| format!("reading {}", p.display())))
        .transpose()?;
    let bin =
        iso::build(&exe, lic.as_deref(), pad).with_context(|| exe_path.display().to_string())?;
    let bin_name = output
        .file_name()
        .with_context(|| format!("{} has no file name", output.display()))?
        .to_string_lossy();
    let cue_path = output.with_extension("cue");
    let cue = format!("FILE \"{bin_name}\" BINARY\n  TRACK 01 MODE2/2352\n    INDEX 01 00:00:00\n");
    std::fs::write(output, &bin).with_context(|| format!("writing {}", output.display()))?;
    std::fs::write(&cue_path, cue).with_context(|| format!("writing {}", cue_path.display()))?;
    eprintln!(
        "psxmon: {}: {} sectors, PSX.EXE {} bytes, cue {}",
        output.display(),
        bin.len() / iso::SECTOR_RAW,
        exe.len(),
        cue_path.display()
    );
    Ok(ExitCode::SUCCESS)
}

/// The process exit status for a target exit code: the code itself when it
/// is 0..=123, else 123, so it never reads as one of psxmon's own statuses.
fn exit_status(code: u32) -> u8 {
    u8::try_from(code)
        .ok()
        .filter(|&c| c <= EXIT_CODE_MAX)
        .unwrap_or(EXIT_CODE_MAX)
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    enable_vt();
    let result = match cli.cmd {
        Cmd::Gdb(args) => gdb(args),
        cmd => tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .map_err(anyhow::Error::from)
            .and_then(|rt| rt.block_on(dispatch(cmd))),
    };
    // Text the target left held or open, whichever way the command ended.
    end_console_line();
    result.unwrap_or_else(|e| {
        eprintln!("psxmon: {e:#}");
        ExitCode::from(EXIT_ERROR)
    })
}

async fn dispatch(cmd: Cmd) -> Result<ExitCode> {
    match cmd {
        // Runs its own runtime; main() calls it outside this one.
        Cmd::Gdb(_) => bail!("gdb cannot run inside the async dispatcher"),
        Cmd::Run(args) => run(args).await,
        Cmd::Ping { link } => ping(link).await,
        Cmd::Reset { link } => reset(link).await,
        Cmd::Dump {
            addr,
            len,
            output,
            link,
        } => dump(addr, len, output, link).await,
        Cmd::Screenshot { output, vram, link } => screenshot(&output, vram, link).await,
        Cmd::Getvram {
            output,
            png,
            crop,
            screen,
            link,
        } => getvram(output, png, crop, screen, link).await,
        Cmd::Write { addr, file, link } => write(addr, file, link).await,
        Cmd::PatchH2700 {
            stock,
            monitor,
            output,
        } => patch_h2700(&stock, &monitor, &output),
        Cmd::H2700Reset {
            mode,
            port,
            no_connect,
            console,
        } => h2700_reset(&port, mode, !no_connect, console).await,
        Cmd::Mkdisc {
            exe,
            output,
            license,
            no_pad,
        } => mkdisc(&exe, &output, license.as_deref(), !no_pad),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exit_status_passes_small_codes_and_caps_the_rest() {
        assert_eq!(exit_status(0), 0);
        assert_eq!(exit_status(42), 42);
        assert_eq!(exit_status(123), 123);
        assert_eq!(exit_status(124), EXIT_CODE_MAX);
        assert_eq!(exit_status(20000), EXIT_CODE_MAX);
        assert_eq!(exit_status(u32::MAX), EXIT_CODE_MAX);
        assert_eq!(parse_u32("0x8001_0000"), Ok(0x8001_0000));
        assert_eq!(parse_u32("4096"), Ok(4096));
        assert!(parse_u32("0x1_0000_0000").is_err());
    }

    #[test]
    fn detach_is_the_flag_or_a_zero_timeout() {
        assert!(detaches(true, None));
        assert!(detaches(false, Some(0.0)));
        assert!(detaches(true, Some(5.0)));
        assert!(!detaches(false, None));
        assert!(!detaches(false, Some(5.0)));
        // A non-zero timeout is not a detach.
        assert!(!detaches(false, Some(0.001)));
    }
}
