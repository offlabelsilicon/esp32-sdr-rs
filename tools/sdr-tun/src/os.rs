//! Minimal POSIX OS layer for `sdr-tun` (raw serial/USB-JTAG, Linux `/dev/net/tun`,
//! macOS `utun`, `poll(2)`, and `SIGINT`/`SIGTERM` shutdown flag).
//!
//! All `unsafe` FFI calls are confined strictly to this module; the rest of `sdr-tun`
//! is 100% safe Rust.

#![allow(unsafe_code)]

use std::ffi::CString;
use std::io;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd, RawFd};
use std::sync::atomic::{AtomicBool, Ordering};

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

extern "C" fn handle_signal(_sig: libc::c_int) {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
}

/// Installs `SIGINT` and `SIGTERM` handlers so rollbackable tuning always cleans up.
pub fn install_signal_handlers() {
    // SAFETY: `handle_signal` is an async-signal-safe `extern "C"` function that only sets an `AtomicBool`.
    unsafe {
        libc::signal(
            libc::SIGINT,
            handle_signal as *const () as libc::sighandler_t,
        );
        libc::signal(
            libc::SIGTERM,
            handle_signal as *const () as libc::sighandler_t,
        );
    }
}

/// Returns `true` once `SIGINT` or `SIGTERM` has been received.
pub fn stop_requested() -> bool {
    STOP_REQUESTED.load(Ordering::SeqCst)
}

/// Raw non-blocking serial / USB-Serial-JTAG file descriptor.
pub struct SerialPort {
    fd: OwnedFd,
}

impl SerialPort {
    /// Opens `path` in raw 8N1 non-blocking mode at `baud` bps (Linux & macOS).
    pub fn open(path: &str, baud: u32) -> io::Result<Self> {
        let cpath = CString::new(path)
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "invalid path"))?;
        // SAFETY: `cpath` is a NUL-terminated C string; `open` returns a new fd or -1.
        let raw_fd = unsafe {
            libc::open(
                cpath.as_ptr(),
                libc::O_RDWR | libc::O_NOCTTY | libc::O_NONBLOCK,
            )
        };
        if raw_fd < 0 {
            return Err(io::Error::last_os_error());
        }
        // SAFETY: `raw_fd >= 0` is a newly opened, uniquely owned POSIX file descriptor.
        let fd = unsafe { OwnedFd::from_raw_fd(raw_fd) };

        // SAFETY: `libc::termios` is a plain C struct safe to zero-initialize before `tcgetattr`.
        let mut tio: libc::termios = unsafe { std::mem::zeroed() };
        // SAFETY: `fd` is open and `&raw mut tio` points to a valid `libc::termios`.
        if unsafe { libc::tcgetattr(fd.as_raw_fd(), &raw mut tio) } != 0 {
            return Err(io::Error::last_os_error());
        }

        // SAFETY: `tio` is an initialized `libc::termios` struct.
        unsafe { libc::cfmakeraw(&raw mut tio) };
        tio.c_cflag |= libc::CLOCAL | libc::CREAD;
        // Disable HUPCL so closing the serial port never drops DTR/RTS into ESP32 reset/bootloader.
        tio.c_cflag &= !(libc::PARENB | libc::CSTOPB | libc::CRTSCTS | libc::HUPCL);
        tio.c_cc[libc::VMIN] = 0;
        tio.c_cc[libc::VTIME] = 0;

        #[cfg(target_os = "linux")]
        {
            let speed = match baud {
                115_200 => libc::B115200,
                230_400 => libc::B230400,
                460_800 => libc::B460800,
                921_600 => libc::B921600,
                1_500_000 => libc::B1500000,
                2_000_000 => libc::B2000000,
                3_000_000 => libc::B3000000,
                4_000_000 => libc::B4000000,
                _ => {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidInput,
                        format!("unsupported Linux baud rate {baud}"),
                    ));
                }
            };
            // SAFETY: `tio` is valid; `cfsetispeed`/`cfsetospeed` only update speed fields in `tio`.
            unsafe {
                libc::cfsetispeed(&raw mut tio, speed);
                libc::cfsetospeed(&raw mut tio, speed);
            }
            // SAFETY: `fd` is open and `&raw const tio` points to a valid `libc::termios`.
            if unsafe { libc::tcsetattr(fd.as_raw_fd(), libc::TCSANOW, &raw const tio) } != 0 {
                return Err(io::Error::last_os_error());
            }
        }

        #[cfg(target_os = "macos")]
        {
            const IOSSIOSPEED: libc::c_ulong = 0x8004_5402;
            // Set standard 115200 first, then apply exact custom speed via IOSSIOSPEED.
            // SAFETY: `tio` is valid; `cfsetispeed`/`cfsetospeed` only update speed fields in `tio`.
            unsafe {
                libc::cfsetispeed(&raw mut tio, libc::B115200);
                libc::cfsetospeed(&raw mut tio, libc::B115200);
            }
            // SAFETY: `fd` is open and `&raw const tio` points to a valid `libc::termios`.
            if unsafe { libc::tcsetattr(fd.as_raw_fd(), libc::TCSANOW, &raw const tio) } != 0 {
                return Err(io::Error::last_os_error());
            }
            let speed: libc::speed_t = libc::speed_t::from(baud);
            // SAFETY: `IOSSIOSPEED` expects a pointer to `libc::speed_t` on an open macOS TTY fd.
            if unsafe { libc::ioctl(fd.as_raw_fd(), IOSSIOSPEED, &raw const speed) } != 0 {
                return Err(io::Error::last_os_error());
            }
        }

        // Deassert DTR and RTS so CH343/CP2102 ESP32 devkits stay cleanly in normal run mode.
        let modem_bits: libc::c_int = libc::TIOCM_DTR | libc::TIOCM_RTS;
        // SAFETY: `TIOCMBIC` expects a pointer to `libc::c_int`; `fd` is an open TTY fd.
        unsafe {
            libc::ioctl(fd.as_raw_fd(), libc::TIOCMBIC as _, &raw const modem_bits);
            libc::tcflush(fd.as_raw_fd(), libc::TCIOFLUSH);
        }

        Ok(Self { fd })
    }

    pub fn raw_fd(&self) -> RawFd {
        self.fd.as_raw_fd()
    }

    pub fn try_read(&self, buf: &mut [u8]) -> io::Result<usize> {
        // SAFETY: `self.fd` is open and `buf` is valid for writes of `buf.len()` bytes.
        let n = unsafe { libc::read(self.fd.as_raw_fd(), buf.as_mut_ptr().cast(), buf.len()) };
        if n < 0 {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::WouldBlock {
                return Ok(0);
            }
            return Err(err);
        }
        Ok(n as usize)
    }

    pub fn write_all_blocking(&self, mut data: &[u8]) -> io::Result<()> {
        while !data.is_empty() {
            // SAFETY: `self.fd` is open and `data` is valid for reads of `data.len()` bytes.
            let n = unsafe { libc::write(self.fd.as_raw_fd(), data.as_ptr().cast(), data.len()) };
            if n < 0 {
                let err = io::Error::last_os_error();
                if err.kind() == io::ErrorKind::WouldBlock
                    || err.kind() == io::ErrorKind::Interrupted
                {
                    let mut pfd = libc::pollfd {
                        fd: self.fd.as_raw_fd(),
                        events: libc::POLLOUT,
                        revents: 0,
                    };
                    // SAFETY: `&raw mut pfd` points to a valid 1-element `libc::pollfd`.
                    unsafe { libc::poll(&raw mut pfd, 1, 5) };
                    continue;
                }
                return Err(err);
            }
            data = &data[n as usize..];
        }
        Ok(())
    }
}

/// Cross-platform Layer-3 TUN interface (Linux `/dev/net/tun` or macOS `utun`).
pub struct TunDevice {
    fd: OwnedFd,
    name: String,
}

impl TunDevice {
    /// Opens or creates a Layer-3 TUN device (`name_hint` e.g. `"sdr0"` on Linux,
    /// ignored or `"utun"` auto-assigned on macOS).
    #[cfg(target_os = "linux")]
    pub fn open(name_hint: &str) -> io::Result<Self> {
        const IFF_TUN: libc::c_short = 0x0001;
        const IFF_NO_PI: libc::c_short = 0x1000;
        const TUNSETIFF: libc::c_ulong = 0x4004_54ca;

        #[repr(C)]
        struct IfReq {
            ifr_name: [u8; libc::IFNAMSIZ],
            ifr_flags: libc::c_short,
            _pad: [u8; 22],
        }

        let path = CString::new("/dev/net/tun").expect("valid path");
        // SAFETY: `path` is a valid NUL-terminated C string; `open` returns a new fd or -1.
        let raw_fd = unsafe { libc::open(path.as_ptr(), libc::O_RDWR | libc::O_NONBLOCK) };
        if raw_fd < 0 {
            return Err(io::Error::last_os_error());
        }
        // SAFETY: `raw_fd >= 0` is a newly opened, uniquely owned POSIX file descriptor.
        let fd = unsafe { OwnedFd::from_raw_fd(raw_fd) };

        let mut ifr = IfReq {
            ifr_name: [0u8; libc::IFNAMSIZ],
            ifr_flags: IFF_TUN | IFF_NO_PI,
            _pad: [0u8; 22],
        };
        let bytes = name_hint.as_bytes();
        let copy_len = bytes.len().min(libc::IFNAMSIZ - 1);
        ifr.ifr_name[..copy_len].copy_from_slice(&bytes[..copy_len]);

        // SAFETY: `TUNSETIFF` expects a pointer to `#[repr(C)] IfReq` on `/dev/net/tun`.
        if unsafe { libc::ioctl(fd.as_raw_fd(), TUNSETIFF as _, &raw mut ifr) } < 0 {
            return Err(io::Error::last_os_error());
        }

        let nul = ifr
            .ifr_name
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(ifr.ifr_name.len());
        let name = String::from_utf8_lossy(&ifr.ifr_name[..nul]).into_owned();
        Ok(Self { fd, name })
    }

    #[cfg(target_os = "macos")]
    pub fn open(_name_hint: &str) -> io::Result<Self> {
        const SYSPROTO_CONTROL: libc::c_int = 2;
        const AF_SYS_CONTROL: u16 = 2;
        const CTLIOCGINFO: libc::c_ulong = 0xc064_4e03;
        const UTUN_OPT_IFNAME: libc::c_int = 2;

        #[repr(C)]
        struct CtlInfo {
            ctl_id: u32,
            ctl_name: [u8; 96],
        }

        #[repr(C)]
        struct SockAddrCtl {
            sc_len: u8,
            sc_family: u8,
            ss_sysaddr: u16,
            sc_id: u32,
            sc_unit: u32,
            sc_reserved: [u32; 5],
        }

        // SAFETY: Valid macOS `PF_SYSTEM` control socket arguments; returns fd or -1.
        let raw_fd = unsafe { libc::socket(libc::PF_SYSTEM, libc::SOCK_DGRAM, SYSPROTO_CONTROL) };
        if raw_fd < 0 {
            return Err(io::Error::last_os_error());
        }
        // SAFETY: `raw_fd >= 0` is a newly created, uniquely owned socket descriptor.
        let fd = unsafe { OwnedFd::from_raw_fd(raw_fd) };

        let mut info = CtlInfo {
            ctl_id: 0,
            ctl_name: [0u8; 96],
        };
        let ctl = b"com.apple.net.utun_control";
        info.ctl_name[..ctl.len()].copy_from_slice(ctl);
        // SAFETY: `CTLIOCGINFO` expects a pointer to `#[repr(C)] CtlInfo` on a `SYSPROTO_CONTROL` socket.
        if unsafe { libc::ioctl(fd.as_raw_fd(), CTLIOCGINFO, &raw mut info) } < 0 {
            return Err(io::Error::last_os_error());
        }

        let addr = SockAddrCtl {
            sc_len: std::mem::size_of::<SockAddrCtl>() as u8,
            sc_family: libc::AF_SYSTEM as u8,
            ss_sysaddr: AF_SYS_CONTROL,
            sc_id: info.ctl_id,
            sc_unit: 0, // kernel assigns next free utunN
            sc_reserved: [0; 5],
        };
        // SAFETY: `addr` is a valid `#[repr(C)] SockAddrCtl` whose exact byte size is passed to `connect`.
        if unsafe {
            libc::connect(
                fd.as_raw_fd(),
                (&raw const addr).cast::<libc::sockaddr>(),
                std::mem::size_of::<SockAddrCtl>() as libc::socklen_t,
            )
        } < 0
        {
            return Err(io::Error::last_os_error());
        }

        // SAFETY: `fd` is an open socket descriptor; `F_GETFL`/`F_SETFL` take no pointer arguments.
        let flags = unsafe { libc::fcntl(fd.as_raw_fd(), libc::F_GETFL) };
        if flags >= 0 {
            // SAFETY: `fd` is open and `flags | O_NONBLOCK` is a valid file-status flag bitmask.
            unsafe { libc::fcntl(fd.as_raw_fd(), libc::F_SETFL, flags | libc::O_NONBLOCK) };
        }

        let mut name_buf = [0u8; 64];
        let mut name_len = name_buf.len() as libc::socklen_t;
        // SAFETY: `name_buf` is valid for writes up to `name_len` bytes, and `&raw mut name_len` is valid.
        if unsafe {
            libc::getsockopt(
                fd.as_raw_fd(),
                SYSPROTO_CONTROL,
                UTUN_OPT_IFNAME,
                name_buf.as_mut_ptr().cast(),
                &raw mut name_len,
            )
        } < 0
        {
            return Err(io::Error::last_os_error());
        }
        let nul = name_buf
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(name_len as usize);
        let name = String::from_utf8_lossy(&name_buf[..nul]).into_owned();
        Ok(Self { fd, name })
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn raw_fd(&self) -> RawFd {
        self.fd.as_raw_fd()
    }

    /// Reads one raw IPv4/IPv6 packet into `out` (stripping macOS 4-byte `utun` AF header).
    pub fn try_read_packet(&self, out: &mut [u8]) -> io::Result<usize> {
        #[cfg(target_os = "linux")]
        {
            // SAFETY: `self.fd` is open and `out` is valid for writes of `out.len()` bytes.
            let n = unsafe { libc::read(self.fd.as_raw_fd(), out.as_mut_ptr().cast(), out.len()) };
            if n < 0 {
                let err = io::Error::last_os_error();
                if err.kind() == io::ErrorKind::WouldBlock {
                    return Ok(0);
                }
                return Err(err);
            }
            Ok(n as usize)
        }
        #[cfg(target_os = "macos")]
        {
            let mut tmp = [0u8; 2_048];
            let max_n = tmp.len().min(out.len().saturating_add(4));
            // SAFETY: `self.fd` is open and `max_n <= tmp.len()`.
            let n = unsafe { libc::read(self.fd.as_raw_fd(), tmp.as_mut_ptr().cast(), max_n) };
            if n < 0 {
                let err = io::Error::last_os_error();
                if err.kind() == io::ErrorKind::WouldBlock {
                    return Ok(0);
                }
                return Err(err);
            }
            let n = n as usize;
            if n <= 4 {
                return Ok(0);
            }
            let plen = n - 4;
            out[..plen].copy_from_slice(&tmp[4..n]);
            Ok(plen)
        }
    }

    /// Writes one raw IPv4/IPv6 packet into the TUN interface (prepending macOS AF header).
    pub fn write_packet(&self, pkt: &[u8]) -> io::Result<()> {
        if pkt.is_empty() {
            return Ok(());
        }
        #[cfg(target_os = "linux")]
        {
            // SAFETY: `self.fd` is open and `pkt` is valid for reads of `pkt.len()` bytes.
            let n = unsafe { libc::write(self.fd.as_raw_fd(), pkt.as_ptr().cast(), pkt.len()) };
            if n < 0 {
                let err = io::Error::last_os_error();
                if err.kind() == io::ErrorKind::WouldBlock {
                    return Ok(());
                }
                return Err(err);
            }
            Ok(())
        }
        #[cfg(target_os = "macos")]
        {
            let af: u32 = match pkt[0] >> 4 {
                4 => libc::AF_INET as u32,
                6 => libc::AF_INET6 as u32,
                _ => return Ok(()),
            };
            let mut tmp = [0u8; 2_048];
            if pkt.len() + 4 > tmp.len() {
                return Ok(());
            }
            tmp[0..4].copy_from_slice(&af.to_be_bytes());
            tmp[4..4 + pkt.len()].copy_from_slice(pkt);
            // SAFETY: `self.fd` is open and `pkt.len() + 4 <= tmp.len()`.
            let n = unsafe { libc::write(self.fd.as_raw_fd(), tmp.as_ptr().cast(), pkt.len() + 4) };
            if n < 0 {
                let err = io::Error::last_os_error();
                if err.kind() == io::ErrorKind::WouldBlock {
                    return Ok(());
                }
                return Err(err);
            }
            Ok(())
        }
    }
}

/// Polls `(serial_fd, optional_tun_fd)` for readability up to `timeout_ms`.
/// Returns `(serial_ready, tun_ready)`.
pub fn poll_fds(serial_fd: RawFd, tun_fd: Option<RawFd>, timeout_ms: i32) -> (bool, bool) {
    let mut pfds = [
        libc::pollfd {
            fd: serial_fd,
            events: libc::POLLIN,
            revents: 0,
        },
        libc::pollfd {
            fd: tun_fd.unwrap_or(-1),
            events: if tun_fd.is_some() { libc::POLLIN } else { 0 },
            revents: 0,
        },
    ];
    let nfds: libc::nfds_t = if tun_fd.is_some() { 2 } else { 1 };
    // SAFETY: `pfds` holds 2 initialized `libc::pollfd` entries and `nfds <= 2`.
    let rc = unsafe { libc::poll(pfds.as_mut_ptr(), nfds, timeout_ms) };
    if rc <= 0 {
        return (false, false);
    }
    (
        (pfds[0].revents & libc::POLLIN) != 0,
        tun_fd.is_some() && (pfds[1].revents & libc::POLLIN) != 0,
    )
}
