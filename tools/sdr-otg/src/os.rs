//! Minimal POSIX raw serial I/O and signal handling for `sdr-otg`.
//!
//! All `unsafe` FFI calls are confined strictly to this module; the rest of `sdr-otg`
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

pub fn stop_requested() -> bool {
    STOP_REQUESTED.load(Ordering::SeqCst)
}

/// Raw non-blocking USB-OTG CDC-ACM serial port.
pub struct SerialPort {
    fd: OwnedFd,
}

impl SerialPort {
    /// Opens `path` in raw 8N1 non-blocking mode with `HUPCL` disabled so closing never resets ESP32-S3.
    pub fn open(path: &str) -> io::Result<Self> {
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
        tio.c_cflag &= !(libc::PARENB | libc::CSTOPB | libc::CRTSCTS | libc::HUPCL);
        tio.c_cc[libc::VMIN] = 0;
        tio.c_cc[libc::VTIME] = 0;

        // SAFETY: `tio` is valid; `cfsetispeed`/`cfsetospeed` only mutate speed fields in `tio`.
        unsafe {
            libc::cfsetispeed(&raw mut tio, libc::B115200);
            libc::cfsetospeed(&raw mut tio, libc::B115200);
        }
        // SAFETY: `fd` is open and `&raw const tio` points to a valid `libc::termios`.
        if unsafe { libc::tcsetattr(fd.as_raw_fd(), libc::TCSANOW, &raw const tio) } != 0 {
            return Err(io::Error::last_os_error());
        }
        // SAFETY: `fd` is a valid open TTY file descriptor.
        unsafe {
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
            if err.kind() == io::ErrorKind::WouldBlock || err.kind() == io::ErrorKind::Interrupted {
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
                    let _ = poll_fd(self.fd.as_raw_fd(), libc::POLLOUT, 50)?;
                    continue;
                }
                return Err(err);
            }
            data = &data[n as usize..];
        }
        Ok(())
    }

    pub fn send_cmd(&self, cmd: &str) -> io::Result<()> {
        self.write_all_blocking(cmd.as_bytes())?;
        self.write_all_blocking(b"\n")
    }

    pub fn drain_for_ms(&self, ms: u64) {
        let deadline = std::time::Instant::now() + std::time::Duration::from_millis(ms);
        let mut scratch = [0u8; 16_384];
        while std::time::Instant::now() < deadline {
            let rem = deadline
                .saturating_duration_since(std::time::Instant::now())
                .as_millis()
                .min(25) as i32;
            if let Ok(true) = poll_fd(self.fd.as_raw_fd(), libc::POLLIN, rem) {
                let _ = self.try_read(&mut scratch);
            }
        }
    }
}

pub fn poll_fd(fd: RawFd, events: libc::c_short, timeout_ms: i32) -> io::Result<bool> {
    let mut pfd = libc::pollfd {
        fd,
        events,
        revents: 0,
    };
    // SAFETY: `&raw mut pfd` points to a valid 1-element `libc::pollfd`.
    let rc = unsafe { libc::poll(&raw mut pfd, 1, timeout_ms) };
    if rc < 0 {
        let err = io::Error::last_os_error();
        if err.kind() == io::ErrorKind::Interrupted {
            return Ok(false);
        }
        return Err(err);
    }
    Ok(rc > 0 && (pfd.revents & events) != 0)
}

pub fn poll_two(fd_a: RawFd, fd_b: RawFd, timeout_ms: i32) -> io::Result<(bool, bool, bool, bool)> {
    let mut pfds = [
        libc::pollfd {
            fd: fd_a,
            events: libc::POLLIN,
            revents: 0,
        },
        libc::pollfd {
            fd: fd_b,
            events: libc::POLLIN,
            revents: 0,
        },
    ];
    // SAFETY: `pfds` holds 2 initialized `libc::pollfd` entries.
    let rc = unsafe { libc::poll(pfds.as_mut_ptr(), 2, timeout_ms) };
    if rc < 0 {
        let err = io::Error::last_os_error();
        if err.kind() == io::ErrorKind::Interrupted {
            return Ok((false, false, false, false));
        }
        return Err(err);
    }
    Ok((
        (pfds[0].revents & libc::POLLIN) != 0,
        (pfds[1].revents & libc::POLLIN) != 0,
        (pfds[0].revents & (libc::POLLHUP | libc::POLLERR)) != 0,
        (pfds[1].revents & (libc::POLLHUP | libc::POLLERR)) != 0,
    ))
}
