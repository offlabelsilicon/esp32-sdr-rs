//! Pluggable host transport traits (`HostTransport`, `ByteStream`), generic
//! `CobsTransport` (for UART and USB-Serial-JTAG), and 2-phase `SpiFrameHeader`
//! for 20–40 Mbps SPI Slave DMA links.

use crate::cobs::{CobsError, CobsStreamDecoder, encode_framed_packet, max_encoded_len};
use crate::protocol::MAX_RPC_FRAME;

/// Errors surfaced by a [`HostTransport`] implementation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TransportError<E> {
    /// Underlying peripheral I/O error.
    Io(E),
    /// Framing or CRC error on an incoming packet.
    Framing(CobsError),
}

/// Abstract framed RPC transport between host and radio firmware.
pub trait HostTransport {
    /// Backend-specific error type.
    type Error;

    /// Non-blocking poll for one complete decoded RPC frame into `buf`.
    /// Returns `Ok(Some(slice))` when a valid frame was received, `Ok(None)` if
    /// no complete frame is ready yet.
    ///
    /// # Errors
    /// Returns a transport or framing error.
    fn try_read_frame<'a>(&mut self, buf: &'a mut [u8]) -> Result<Option<&'a [u8]>, Self::Error>;

    /// Encodes and writes one complete RPC response/event frame.
    ///
    /// # Errors
    /// Returns a transport or buffer error.
    fn write_frame(&mut self, frame: &[u8]) -> Result<(), Self::Error>;
}

/// Minimal non-blocking byte stream (implemented by UART0, USB-Serial-JTAG, or ring buffers).
pub trait ByteStream {
    /// Stream I/O error type.
    type Error;

    /// Reads one byte without blocking (`Ok(None)` when RX FIFO is empty).
    ///
    /// # Errors
    /// Returns peripheral RX errors.
    fn try_read_byte(&mut self) -> Result<Option<u8>, Self::Error>;

    /// Writes all bytes in `data` to the host link.
    ///
    /// # Errors
    /// Returns peripheral TX errors.
    fn write_all(&mut self, data: &[u8]) -> Result<(), Self::Error>;
}

/// Worst-case wire buffer size for [`CobsTransport`] (`COBS(MAX_RPC_FRAME + 2 CRC) + 0x00`).
pub const DEFAULT_COBS_WIRE_BUF: usize = max_encoded_len(MAX_RPC_FRAME + 2) + 1;

/// Generic zero-heap COBS + CRC-16 [`HostTransport`] over any [`ByteStream`]
/// (`UART`, `USB-Serial-JTAG`, or in-memory test pipe).
pub struct CobsTransport<S, const WIRE_CAP: usize = DEFAULT_COBS_WIRE_BUF> {
    /// Underlying byte stream peripheral.
    pub stream: S,
    rx_dec: CobsStreamDecoder<WIRE_CAP>,
    tx_wire: [u8; WIRE_CAP],
}

impl<S, const WIRE_CAP: usize> CobsTransport<S, WIRE_CAP> {
    /// Wraps `stream` in a COBS + CRC-16 framed transport.
    #[must_use]
    pub const fn new(stream: S) -> Self {
        Self {
            stream,
            rx_dec: CobsStreamDecoder::new(),
            tx_wire: [0; WIRE_CAP],
        }
    }

    /// Consumes the transport and returns the inner stream.
    #[must_use]
    pub fn into_inner(self) -> S {
        self.stream
    }
}

impl<S: ByteStream, const WIRE_CAP: usize> HostTransport for CobsTransport<S, WIRE_CAP> {
    type Error = TransportError<S::Error>;

    fn try_read_frame<'a>(&mut self, buf: &'a mut [u8]) -> Result<Option<&'a [u8]>, Self::Error> {
        // Drain up to WIRE_CAP bytes per poll so a continuous noisy stream cannot starve RX.
        for _ in 0..WIRE_CAP {
            let Some(byte) = self.stream.try_read_byte().map_err(TransportError::Io)? else {
                return Ok(None);
            };
            match self.rx_dec.push_byte(byte, buf) {
                Ok(Some(n)) => return Ok(Some(&buf[..n])),
                Ok(None) => {}
                Err(e) => return Err(TransportError::Framing(e)),
            }
        }
        Ok(None)
    }

    fn write_frame(&mut self, frame: &[u8]) -> Result<(), Self::Error> {
        let n = encode_framed_packet(frame, &mut self.tx_wire).map_err(TransportError::Framing)?;
        self.stream
            .write_all(&self.tx_wire[..n])
            .map_err(TransportError::Io)
    }
}

/// Leading magic byte for 2-phase fixed-header SPI Slave DMA transactions.
pub const SPI_MAGIC: u8 = 0xA5;

/// Fixed 4-byte Phase-1 header for 2-phase SPI Slave DMA framing.
///
/// Protocol:
/// 1. Slave asserts `DATA_READY` GPIO (or host initiates command) and clocks a 4-byte
///    [`SpiFrameHeader`]: `[magic = 0xA5][flags: u8][payload_len: u16 LE]`.
/// 2. Host clocks exactly `payload_len + 2` bytes (`[rpc_frame...][crc16_le]`) in Phase 2
///    DMA, keeping bus utilization near full 20–40 Mbps SPI clock speed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SpiFrameHeader {
    /// Bit 0 = host-to-slave command present, Bit 1 = slave-to-host response/event ready.
    pub flags: u8,
    /// Payload length in bytes (excluding trailing 2-byte LE CRC-16-CCITT).
    pub payload_len: u16,
}

impl SpiFrameHeader {
    /// Fixed wire size in bytes (`4`).
    pub const WIRE_LEN: usize = 4;
    /// Flag indicating a valid host command follows in Phase 2.
    pub const FLAG_HOST_CMD: u8 = 1 << 0;
    /// Flag indicating a valid slave response/event follows in Phase 2.
    pub const FLAG_SLAVE_DATA: u8 = 1 << 1;

    /// Encodes to 4 wire bytes.
    #[must_use]
    pub const fn to_bytes(self) -> [u8; Self::WIRE_LEN] {
        let l = self.payload_len.to_le_bytes();
        [SPI_MAGIC, self.flags, l[0], l[1]]
    }

    /// Decodes from 4 wire bytes (`None` if magic byte != `0xA5`).
    #[must_use]
    pub const fn from_bytes(b: &[u8; Self::WIRE_LEN]) -> Option<Self> {
        if b[0] != SPI_MAGIC {
            return None;
        }
        Some(Self {
            flags: b[1],
            payload_len: u16::from_le_bytes([b[2], b[3]]),
        })
    }
}
