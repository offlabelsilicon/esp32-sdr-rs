//! Borrow-safe packet endpoint, standalone wrapper, and multi-protocol radio mux.
//!
//! All protocols (Layer 4A external interop and Layer 4B `sdr-link`) expose the
//! universal [`PacketEndpoint`] data plane while keeping strongly typed protocol
//! configuration in `Self::Config`. Passing `radio: &mut R` per call allows
//! [`RadioMux`] to own one radio and multiple protocol endpoints under
//! `#![forbid(unsafe_code)]` with pure static dispatch.

use crate::modem::RxMeta;
use crate::radio::Radio;

/// Aggregate packet-layer counters maintained by a [`PacketEndpoint`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LinkStats {
    /// Successfully transmitted frames (acknowledged when ACK mode is enabled).
    pub tx_ok: u32,
    /// Retransmission attempts performed.
    pub tx_retries: u32,
    /// Transmissions that failed or exhausted retries.
    pub tx_fail: u32,
    /// CRC-verified frames received.
    pub rx_ok: u32,
    /// Frames rejected due to CRC/integrity failure.
    pub rx_crc_err: u32,
    /// Most recent round-trip time in microseconds (`0` if unmeasured).
    pub last_rtt_us: u32,
    /// RF metadata of the most recently received frame.
    pub last_meta: RxMeta,
}

/// Outcome of a single [`PacketEndpoint::send`] call.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TxReport {
    /// `true` if a matching ACK/Auto-ACK was received.
    pub acked: bool,
    /// Number of retries executed before completion (`0` = succeeded on first try).
    pub retries: u8,
    /// Measured round-trip time in microseconds (`0` if unacknowledged).
    pub rtt_us: u32,
    /// Peer-reported SNR in 1/16 dB steps when piggybacked in ACK.
    pub peer_snr_db_q4: Option<i16>,
}

/// Universal packet-level interface shared across Layer 4A and Layer 4B protocols.
pub trait PacketEndpoint<R: Radio> {
    /// Protocol-native destination/source address type (`[u8; 5]`, `u8`, `u16`, ...).
    type Addr: Copy + Eq;
    /// Strongly typed protocol configuration (channel, profile, sync, crypto, etc.).
    type Config: Copy;
    /// Endpoint error type.
    type Error;

    /// Applies `cfg` to the endpoint and underlying `radio`.
    ///
    /// # Errors
    /// Returns an error if hardware tuning/gain configuration or validation fails.
    fn configure(&mut self, radio: &mut R, cfg: Self::Config) -> Result<(), Self::Error>;

    /// Returns the active protocol configuration.
    fn config(&self) -> Self::Config;

    /// Transmits `payload` to `dst` using `radio`.
    ///
    /// # Errors
    /// Returns an error if TX is disabled, payload exceeds protocol MTU, or link fails.
    fn send(
        &mut self,
        radio: &mut R,
        dst: Self::Addr,
        payload: &[u8],
    ) -> Result<TxReport, Self::Error>;

    /// Polls `radio` for up to `budget_us`, invoking `on_msg` for each verified packet.
    ///
    /// Returning `false` from `on_msg` stops polling immediately (so single-packet
    /// helpers like [`RadioMux::recv_a`] do not burn their remaining budget).
    fn poll_rx(
        &mut self,
        radio: &mut R,
        budget_us: u32,
        on_msg: impl FnMut(Self::Addr, &[u8], RxMeta) -> bool,
    ) -> usize;

    /// Returns cumulative link statistics.
    fn stats(&self) -> LinkStats;
}

/// Blanket implementation allowing `&'static mut E` (e.g. from `ConstStaticCell` in `.bss`)
/// to be placed directly inside [`StandaloneLink`] or [`RadioMux`] with zero stack copies.
impl<R: Radio, E: PacketEndpoint<R>> PacketEndpoint<R> for &mut E {
    type Addr = E::Addr;
    type Config = E::Config;
    type Error = E::Error;

    fn configure(&mut self, radio: &mut R, cfg: Self::Config) -> Result<(), Self::Error> {
        (**self).configure(radio, cfg)
    }

    fn config(&self) -> Self::Config {
        (**self).config()
    }

    fn send(
        &mut self,
        radio: &mut R,
        dst: Self::Addr,
        payload: &[u8],
    ) -> Result<TxReport, Self::Error> {
        (**self).send(radio, dst, payload)
    }

    fn poll_rx(
        &mut self,
        radio: &mut R,
        budget_us: u32,
        on_msg: impl FnMut(Self::Addr, &[u8], RxMeta) -> bool,
    ) -> usize {
        (**self).poll_rx(radio, budget_us, on_msg)
    }

    fn stats(&self) -> LinkStats {
        (**self).stats()
    }
}

/// Ergonomic single-protocol wrapper owning both `radio` and `endpoint`.
pub struct StandaloneLink<R, E> {
    /// Owned radio HAL backend.
    pub radio: R,
    /// Owned packet endpoint state.
    pub endpoint: E,
}

impl<R: Radio, E: PacketEndpoint<R>> StandaloneLink<R, E> {
    /// Wraps `(radio, endpoint)` into a standalone link handle.
    #[must_use]
    pub const fn new(radio: R, endpoint: E) -> Self {
        Self { radio, endpoint }
    }

    /// Configures the endpoint and underlying radio.
    ///
    /// # Errors
    /// Propagates [`PacketEndpoint::configure`] errors.
    pub fn configure(&mut self, cfg: E::Config) -> Result<(), E::Error> {
        self.endpoint.configure(&mut self.radio, cfg)
    }

    /// Sends `payload` to `dst`.
    ///
    /// # Errors
    /// Propagates [`PacketEndpoint::send`] errors.
    pub fn send(&mut self, dst: E::Addr, payload: &[u8]) -> Result<TxReport, E::Error> {
        self.endpoint.send(&mut self.radio, dst, payload)
    }

    /// Polls for incoming packets up to `budget_us` (`false` from `on_msg` exits early).
    pub fn poll_rx(
        &mut self,
        budget_us: u32,
        on_msg: impl FnMut(E::Addr, &[u8], RxMeta) -> bool,
    ) -> usize {
        self.endpoint.poll_rx(&mut self.radio, budget_us, on_msg)
    }

    /// Returns cumulative link statistics.
    #[must_use]
    pub fn stats(&self) -> LinkStats {
        self.endpoint.stats()
    }
}

/// Borrow-safe multi-protocol radio multiplexer owning one [`Radio`] and two
/// independent [`PacketEndpoint`] states (e.g. `CC2510 + Zigbee` or `CC2510 + sdr-link`).
pub struct RadioMux<R, A, B> {
    /// Shared radio HAL backend.
    pub radio: R,
    /// Protocol endpoint A (e.g. leaf tags).
    pub port_a: A,
    /// Protocol endpoint B (e.g. backhaul or second protocol).
    pub port_b: B,
}

impl<R: Radio, A: PacketEndpoint<R>, B: PacketEndpoint<R>> RadioMux<R, A, B> {
    /// Creates a new two-port multiplexer over `radio`.
    #[must_use]
    pub const fn new(radio: R, port_a: A, port_b: B) -> Self {
        Self {
            radio,
            port_a,
            port_b,
        }
    }

    /// Polls Port A for at most one packet (exiting immediately on arrival), copying
    /// its payload into `out` and releasing `&mut self.radio` so the caller can
    /// immediately call [`Self::send_b`] without borrow conflicts.
    pub fn recv_a(&mut self, budget_us: u32, out: &mut [u8]) -> Option<(A::Addr, usize, RxMeta)> {
        let mut got = None;
        let _ = self
            .port_a
            .poll_rx(&mut self.radio, budget_us, |src, pay, meta| {
                let n = pay.len().min(out.len());
                out[..n].copy_from_slice(&pay[..n]);
                got = Some((src, n, meta));
                false
            });
        got
    }

    /// Polls Port B for at most one packet (exiting immediately on arrival), copying
    /// its payload into `out` before releasing `&mut self.radio`.
    pub fn recv_b(&mut self, budget_us: u32, out: &mut [u8]) -> Option<(B::Addr, usize, RxMeta)> {
        let mut got = None;
        let _ = self
            .port_b
            .poll_rx(&mut self.radio, budget_us, |src, pay, meta| {
                let n = pay.len().min(out.len());
                out[..n].copy_from_slice(&pay[..n]);
                got = Some((src, n, meta));
                false
            });
        got
    }

    /// Transmits `payload` on Port A.
    ///
    /// # Errors
    /// Propagates Port A [`PacketEndpoint::send`] errors.
    pub fn send_a(&mut self, dst: A::Addr, payload: &[u8]) -> Result<TxReport, A::Error> {
        self.port_a.send(&mut self.radio, dst, payload)
    }

    /// Transmits `payload` on Port B.
    ///
    /// # Errors
    /// Propagates Port B [`PacketEndpoint::send`] errors.
    pub fn send_b(&mut self, dst: B::Addr, payload: &[u8]) -> Result<TxReport, B::Error> {
        self.port_b.send(&mut self.radio, dst, payload)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::radio::RadioCaps;
    use crate::sample::{Sample, SampleTime};

    struct DummyRadio;
    impl Radio for DummyRadio {
        type Error = ();
        fn caps(&self) -> RadioCaps {
            RadioCaps {
                target: "dummy",
                has_tx: true,
                freq_min_khz: 2_400_000,
                freq_max_khz: 2_483_000,
                rx_rate_hz: 16_000_000,
                tx_rate_hz: 40_000_000,
                max_burst_samples: 16_383,
            }
        }
        fn now(&self) -> SampleTime {
            SampleTime(0)
        }
        fn tune_khz(&mut self, _: u32) -> Result<(), ()> {
            Ok(())
        }
        fn set_rx_gain_pct(&mut self, _: Option<u8>) -> Result<(), ()> {
            Ok(())
        }
        fn receive(&mut self, _: Option<SampleTime>, _: &mut [Sample]) -> Result<SampleTime, ()> {
            Ok(SampleTime(0))
        }
        fn transmit(&mut self, _: Option<SampleTime>, _: &[Sample]) -> Result<(), ()> {
            Ok(())
        }
    }

    struct MockEndpoint {
        rx_payload: [u8; 8],
        rx_len: usize,
        sent_count: u32,
        last_sent: [u8; 8],
        last_sent_len: usize,
    }

    impl PacketEndpoint<DummyRadio> for MockEndpoint {
        type Addr = u16;
        type Config = u32;
        type Error = ();

        fn configure(&mut self, radio: &mut DummyRadio, cfg: u32) -> Result<(), ()> {
            radio.tune_khz(cfg)
        }
        fn config(&self) -> u32 {
            2_475_000
        }
        fn send(&mut self, _: &mut DummyRadio, _: u16, payload: &[u8]) -> Result<TxReport, ()> {
            let n = payload.len().min(self.last_sent.len());
            self.last_sent[..n].copy_from_slice(&payload[..n]);
            self.last_sent_len = n;
            self.sent_count += 1;
            Ok(TxReport {
                acked: true,
                ..TxReport::default()
            })
        }
        fn poll_rx(
            &mut self,
            _: &mut DummyRadio,
            _: u32,
            mut on_msg: impl FnMut(u16, &[u8], RxMeta) -> bool,
        ) -> usize {
            if self.rx_len == 0 {
                return 0;
            }
            let _keep = on_msg(0x0012, &self.rx_payload[..self.rx_len], RxMeta::default());
            self.rx_len = 0;
            1
        }
        fn stats(&self) -> LinkStats {
            LinkStats {
                tx_ok: self.sent_count,
                ..LinkStats::default()
            }
        }
    }

    #[test]
    fn radio_mux_forwards_between_ports_without_borrow_conflict() {
        let ep_a = MockEndpoint {
            rx_payload: *b"TEMP22.4",
            rx_len: 8,
            sent_count: 0,
            last_sent: [0; 8],
            last_sent_len: 0,
        };
        let ep_b = MockEndpoint {
            rx_payload: [0; 8],
            rx_len: 0,
            sent_count: 0,
            last_sent: [0; 8],
            last_sent_len: 0,
        };
        let mut mux = RadioMux::new(DummyRadio, ep_a, ep_b);
        let mut buf = [0u8; 32];
        let (src, n, _) = mux.recv_a(20_000, &mut buf).expect("packet on port A");
        assert_eq!(src, 0x0012);
        let rep = mux.send_b(0x0000, &buf[..n]).expect("forwarded on port B");
        assert!(rep.acked);
        assert_eq!(
            &mux.port_b.last_sent[..mux.port_b.last_sent_len],
            b"TEMP22.4"
        );
    }

    #[test]
    fn standalone_link_ergonomics() {
        let ep = MockEndpoint {
            rx_payload: [0; 8],
            rx_len: 0,
            sent_count: 0,
            last_sent: [0; 8],
            last_sent_len: 0,
        };
        let mut link = StandaloneLink::new(DummyRadio, ep);
        link.configure(2_475_000).expect("configured");
        let rep = link.send(0x0000, b"PING").expect("sent");
        assert!(rep.acked);
        assert_eq!(link.stats().tx_ok, 1);
    }
}
