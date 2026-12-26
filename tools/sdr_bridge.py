#!/usr/bin/env python3
"""Host client for the `esp32-sdr-rs` `sdr-bridge` binary RPC protocol (COBS + CRC-16 LE).

Drives an `ESP32-S3` running the `bridge` firmware over UART (`921,600` baud) or native
USB-Serial-JTAG, providing typed access to:
- Global radio commands: `ping()`, `caps()`, `tune()`, `set_gain()`, `scan_spectrum()`
- Tri-port `RadioMux`:
  - Port 0 (`ProtoId.CC2510`): TI CC2510 (`250k`, `500k`, `TURBO-1M/2M/4M/10M/20M`)
  - Port 1 (`ProtoId.SDR_LINK`): `sdr-link` (`MCS 2..=7` MSK + OFDM + AES-128-CCM)
  - Port 2 (`ProtoId.ZIGBEE`): IEEE 802.15.4 `250 kbps` O-QPSK DSSS + Imm-ACK
"""

from __future__ import annotations

import argparse
import struct
import time
from dataclasses import dataclass
from enum import IntEnum
from typing import Protocol

import serial

GLOBAL_PORT = 0xFF


class Opcode(IntEnum):
    """Wire RPC opcodes matching `crates/sdr-bridge/src/protocol.rs`."""

    PING = 0x01
    CAPS = 0x02
    TUNE = 0x03
    SET_GAIN = 0x04
    SEND = 0x10
    POLL_RX = 0x11
    GET_STATS = 0x12
    SET_PROTO_CONFIG = 0x20
    GET_PROTO_CONFIG = 0x21
    SCAN_SPECTRUM = 0x30

    OK = 0x80
    ERR = 0x81
    CAPS_RESP = 0x82
    SEND_RESP = 0x90
    RX_EVENT = 0x91
    STATS_RESP = 0x92
    PROTO_CONFIG_RESP = 0xA1
    SPECTRUM_RESP = 0xB0


# Matches `sdr_core::DEFAULT_RX_GAIN_PCT`: targets hardware gain index 30 of 0..=82
# on ESP32-S3 (~30 dB above minimum) to avoid close-range ADC saturation while
# preserving clean block-floating-point FFT headroom.
DEFAULT_RX_GAIN_PCT: int = 37


class ProtoId(IntEnum):
    """Wire protocol identifiers supported by `sdr-bridge`."""

    CC2510 = 1
    ESB = 2
    SDR_LINK = 3
    ZIGBEE = 4


class SerialLike(Protocol):
    """Minimal serial-port interface (satisfied by `serial.Serial` and test doubles)."""

    timeout: float | None

    @property
    def in_waiting(self) -> int: ...

    def read(self, size: int = 1) -> bytes: ...

    def write(self, data: bytes) -> int | None: ...

    def flush(self) -> None: ...

    def reset_input_buffer(self) -> None: ...

    def close(self) -> None: ...


def crc16_ccitt(data: bytes) -> int:
    """Computes CRC-16-CCITT (polynomial `0x1021`, init `0xFFFF`, MSB-first)."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    """Encodes `data` with Consistent Overhead Byte Stuffing (no `0x00` bytes in output)."""
    if not data:
        return b"\x01"
    out = bytearray()
    code_idx = 0
    out.append(0)
    code = 1
    for b in data:
        if b == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code_idx = len(out)
                out.append(0)
                code = 1
    out[code_idx] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    """Decodes a COBS frame (without its trailing `0x00` delimiter)."""
    if not data:
        raise ValueError("empty COBS frame")
    out = bytearray()
    idx = 0
    n = len(data)
    while idx < n:
        code = data[idx]
        if code == 0:
            raise ValueError("unexpected zero in COBS")
        idx += 1
        run = code - 1
        if idx + run > n:
            raise ValueError("truncated COBS block")
        for _ in range(run):
            b = data[idx]
            if b == 0:
                raise ValueError("zero inside COBS run")
            out.append(b)
            idx += 1
        if code < 0xFF and idx < n:
            out.append(0)
    return bytes(out)


def frame_packet(rpc: bytes) -> bytes:
    """Appends LE CRC-16-CCITT, COBS-encodes, and terminates with `0x00`."""
    crc = struct.pack("<H", crc16_ccitt(rpc))
    return cobs_encode(rpc + crc) + b"\x00"


def unframe_packet(wire: bytes) -> bytes:
    """COBS-decodes a single packet and validates its trailing LE CRC-16-CCITT."""
    raw = cobs_decode(wire.rstrip(b"\x00"))
    if len(raw) < 2:
        raise ValueError("truncated framed packet")
    pay, crc_bytes = raw[:-2], raw[-2:]
    got_crc: int = struct.unpack("<H", crc_bytes)[0]
    if got_crc != crc16_ccitt(pay):
        raise ValueError(f"CRC mismatch: got 0x{got_crc:04x}")
    return pay


@dataclass(frozen=True)
class RadioCaps:
    """Capabilities reported by the attached radio firmware."""

    target: str
    has_tx: bool
    num_ports: int
    freq_min_khz: int
    freq_max_khz: int
    rx_rate_hz: int
    tx_rate_hz: int


@dataclass(frozen=True)
class TxReport:
    """Result of a single port transmit RPC."""

    acked: bool
    retries: int
    rtt_us: int
    peer_snr_db: float | None


@dataclass(frozen=True)
class RxPacket:
    """Decoded packet received from a bridge port."""

    port_id: int
    src: bytes
    rssi_dbm: int
    snr_db: float
    cfo_khz: int
    payload: bytes


@dataclass(frozen=True)
class Cc2510Config:
    """Wire configuration for Port 0 (`ProtoId.CC2510`)."""

    channel: int
    profile_id: int
    sync16: int
    net_id: int
    rx_gain: int | None
    tx_amp: int


@dataclass(frozen=True)
class SdrLinkConfig:
    """Wire configuration for Port 1 (`ProtoId.SDR_LINK`)."""

    freq_khz: int
    net_id: int
    node_addr: int
    mcs: int
    ack_mode: int
    rx_gain: int | None
    tx_amp: int


@dataclass(frozen=True)
class ZigbeeConfig:
    """Wire configuration for Port 2 (`ProtoId.ZIGBEE`)."""

    channel: int
    pan_id: int
    short_addr: int
    auto_ack: bool
    rx_gain: int | None
    tx_amp: int


ProtoConfig = Cc2510Config | SdrLinkConfig | ZigbeeConfig


class SdrBridge:
    """COBS + CRC-16 framed RPC client for the `esp32-sdr-rs` `bridge` firmware."""

    def __init__(
        self,
        port: str | None = None,
        baud: int = 921_600,
        timeout: float = 1.0,
        *,
        transport: SerialLike | None = None,
        sync_delay_s: float = 0.05,
    ) -> None:
        if transport is not None:
            self.ser: SerialLike = transport
        elif port is not None:
            self.ser = serial.Serial(port, baud, timeout=timeout)
        else:
            raise ValueError("either `port` or `transport` must be provided")

        self._seq = 0
        self._rx_buf = bytearray()
        if sync_delay_s > 0:
            time.sleep(sync_delay_s)
        self.ser.reset_input_buffer()
        self.ser.write(b"\x00")
        self.ser.flush()

    def close(self) -> None:
        """Closes the underlying serial transport."""
        self.ser.close()

    def __enter__(self) -> SdrBridge:
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFF
        return self._seq

    def _rpc(self, opcode: int, port_id: int, payload: bytes = b"") -> tuple[int, int, int, bytes]:
        seq = self._next_seq()
        req = bytes([opcode, port_id, seq]) + payload
        self.ser.write(frame_packet(req))
        self.ser.flush()

        deadline = time.monotonic() + (self.ser.timeout or 1.0)
        while time.monotonic() < deadline:
            while True:
                delim = self._rx_buf.find(0)
                if delim == -1:
                    break
                frame = bytes(self._rx_buf[:delim])
                del self._rx_buf[: delim + 1]
                if not frame:
                    continue
                try:
                    raw = unframe_packet(frame)
                except ValueError:
                    continue
                if len(raw) >= 3 and raw[2] == seq:
                    return raw[0], raw[1], raw[2], raw[3:]

            avail = self.ser.in_waiting
            chunk = self.ser.read(avail if avail > 0 else 1)
            if chunk:
                self._rx_buf.extend(chunk)
        raise TimeoutError(f"RPC opcode=0x{opcode:02x} seq={seq} timed out")

    def ping(self, payload: bytes = b"PING") -> bytes:
        """Echoes `payload` through the bridge to verify framing and liveness."""
        op, _, _, pay = self._rpc(Opcode.PING, GLOBAL_PORT, payload)
        if op != Opcode.OK:
            raise RuntimeError(f"ping failed: op=0x{op:02x} pay={pay!r}")
        return pay

    def caps(self) -> RadioCaps:
        """Queries SoC target, TX support, port count, frequency bounds, and sample rates."""
        op, _, _, pay = self._rpc(Opcode.CAPS, GLOBAL_PORT)
        if op != Opcode.CAPS_RESP or len(pay) < 18:
            raise RuntimeError(f"caps failed: op=0x{op:02x}")
        has_tx, ports, fmin, fmax, rx_hz, tx_hz = struct.unpack("<BBIIII", pay[:18])
        return RadioCaps(
            target=pay[18:].decode("utf-8", "replace"),
            has_tx=bool(has_tx),
            num_ports=ports,
            freq_min_khz=fmin,
            freq_max_khz=fmax,
            rx_rate_hz=rx_hz,
            tx_rate_hz=tx_hz,
        )

    def tune(self, freq_khz: int) -> None:
        """Tunes the shared radio Local Oscillator to `freq_khz`."""
        op, _, _, pay = self._rpc(Opcode.TUNE, GLOBAL_PORT, struct.pack("<I", freq_khz))
        if op != Opcode.OK:
            raise RuntimeError(f"tune failed: op=0x{op:02x} status={pay!r}")

    def set_gain(self, gain_pct: int | None) -> None:
        """Sets manual RX gain (`0..=100%`) or hardware AGC (`None`)."""
        val = 0xFF if gain_pct is None else max(0, min(100, gain_pct))
        op, _, _, pay = self._rpc(Opcode.SET_GAIN, GLOBAL_PORT, bytes([val]))
        if op != Opcode.OK:
            raise RuntimeError(f"set_gain failed: op=0x{op:02x} status={pay!r}")

    def scan_spectrum(self) -> list[tuple[int, float]]:
        """Runs an 83-bin 2.4 GHz ISM spectrum sweep (`2400..=2482 MHz`), returning `(MHz, dB)`."""
        op, _, _, pay = self._rpc(Opcode.SCAN_SPECTRUM, GLOBAL_PORT)
        if op != Opcode.SPECTRUM_RESP or len(pay) != 83 * 2:
            raise RuntimeError(f"scan_spectrum failed: op=0x{op:02x} len={len(pay)}")
        vals = struct.unpack("<83h", pay)
        return [(2400 + i, v / 16.0) for i, v in enumerate(vals)]

    def set_cc2510_config(
        self,
        port_id: int = 0,
        channel: int = 75,
        profile_id: int = 2,
        sync16: int = 0xD391,
        net_id: int = 0x1337,
        rx_gain: int | None = DEFAULT_RX_GAIN_PCT,
        tx_amp: int = 192,
    ) -> None:
        """Configures Port 0 (`CC2510`)."""
        g = 0xFF if rx_gain is None else rx_gain
        cfg = struct.pack("<BBHHBB", channel, profile_id, sync16, net_id, g, tx_amp)
        op, _, _, pay = self._rpc(Opcode.SET_PROTO_CONFIG, port_id, bytes([ProtoId.CC2510]) + cfg)
        if op != Opcode.OK:
            raise RuntimeError(f"set_cc2510_config failed: op=0x{op:02x} status={pay!r}")

    def set_sdr_link_config(
        self,
        port_id: int = 1,
        freq_khz: int = 2_475_000,
        net_id: int = 0x1337,
        node_addr: int = 0x0012,
        mcs: int = 3,
        ack_mode: int = 1,
        rx_gain: int | None = DEFAULT_RX_GAIN_PCT,
        tx_amp: int = 184,
    ) -> None:
        """Configures Port 1 (`sdr-link`)."""
        g = 0xFF if rx_gain is None else rx_gain
        cfg = struct.pack("<IHHBBBB", freq_khz, net_id, node_addr, mcs, ack_mode, g, tx_amp)
        op, _, _, pay = self._rpc(Opcode.SET_PROTO_CONFIG, port_id, bytes([ProtoId.SDR_LINK]) + cfg)
        if op != Opcode.OK:
            raise RuntimeError(f"set_sdr_link_config failed: op=0x{op:02x} status={pay!r}")

    def set_zigbee_config(
        self,
        port_id: int = 2,
        channel: int = 26,
        pan_id: int = 0x1A2B,
        short_addr: int = 0x0001,
        auto_ack: bool = True,
        rx_gain: int | None = DEFAULT_RX_GAIN_PCT,
        tx_amp: int = 192,
    ) -> None:
        """Configures Port 2 (`IEEE 802.15.4 / Zigbee`)."""
        g = 0xFF if rx_gain is None else rx_gain
        cfg = struct.pack("<BHHBBB", channel, pan_id, short_addr, int(auto_ack), g, tx_amp)
        op, _, _, pay = self._rpc(Opcode.SET_PROTO_CONFIG, port_id, bytes([ProtoId.ZIGBEE]) + cfg)
        if op != Opcode.OK:
            raise RuntimeError(f"set_zigbee_config failed: op=0x{op:02x} status={pay!r}")

    def get_proto_config(self, port_id: int) -> ProtoConfig:
        """Reads back the active protocol configuration for `port_id` (`0`, `1`, or `2`)."""
        op, _, _, pay = self._rpc(Opcode.GET_PROTO_CONFIG, port_id)
        if op != Opcode.PROTO_CONFIG_RESP or not pay:
            raise RuntimeError(f"get_proto_config failed: op=0x{op:02x} pay={pay!r}")
        proto = pay[0]
        body = pay[1:]
        if proto == ProtoId.CC2510 and len(body) >= 8:
            ch, prof, sync16, net_id, g, amp = struct.unpack("<BBHHBB", body[:8])
            return Cc2510Config(
                channel=ch,
                profile_id=prof,
                sync16=sync16,
                net_id=net_id,
                rx_gain=None if g == 0xFF else g,
                tx_amp=amp,
            )
        if proto == ProtoId.SDR_LINK and len(body) >= 12:
            freq, net_id, addr, mcs, ack_mode, g, amp = struct.unpack("<IHHBBBB", body[:12])
            return SdrLinkConfig(
                freq_khz=freq,
                net_id=net_id,
                node_addr=addr,
                mcs=mcs,
                ack_mode=ack_mode,
                rx_gain=None if g == 0xFF else g,
                tx_amp=amp,
            )
        if proto == ProtoId.ZIGBEE and len(body) >= 8:
            ch, pan, addr, auto_ack, g, amp = struct.unpack("<BHHBBB", body[:8])
            return ZigbeeConfig(
                channel=ch,
                pan_id=pan,
                short_addr=addr,
                auto_ack=bool(auto_ack),
                rx_gain=None if g == 0xFF else g,
                tx_amp=amp,
            )
        raise RuntimeError(f"unknown or truncated proto config: proto={proto} len={len(body)}")

    def send(self, port_id: int, dst: bytes, payload: bytes) -> TxReport:
        """Transmits `payload` to `dst` via `port_id` and returns the link-layer `TxReport`."""
        body = bytes([len(dst)]) + dst + payload
        op, _, _, pay = self._rpc(Opcode.SEND, port_id, body)
        if op == Opcode.ERR:
            raise RuntimeError(f"send error status={pay[0] if pay else -1}")
        if op != Opcode.SEND_RESP or len(pay) < 8:
            raise RuntimeError(f"unexpected send resp: op=0x{op:02x}")
        acked, retries, rtt_us, snr_q4 = struct.unpack("<BBIh", pay[:8])
        return TxReport(
            acked=bool(acked),
            retries=retries,
            rtt_us=rtt_us,
            peer_snr_db=None if snr_q4 == -32768 else snr_q4 / 16.0,
        )

    def poll_rx(self, port_id: int, budget_us: int = 20_000) -> RxPacket | None:
        """Listens on `port_id` for up to `budget_us` us, returning one packet or `None`."""
        op, pid, _, pay = self._rpc(Opcode.POLL_RX, port_id, struct.pack("<I", budget_us))
        if op == Opcode.OK:
            return None
        if op != Opcode.RX_EVENT or len(pay) < 6:
            raise RuntimeError(f"poll_rx error: op=0x{op:02x} pay={pay!r}")
        slen = pay[0]
        src = pay[1 : 1 + slen]
        rssi, snr_q4, cfo_khz = struct.unpack("<bhh", pay[1 + slen : 6 + slen])
        return RxPacket(
            port_id=pid,
            src=src,
            rssi_dbm=rssi,
            snr_db=snr_q4 / 16.0,
            cfo_khz=cfo_khz,
            payload=pay[6 + slen :],
        )

    def get_stats(self, port_id: int) -> dict[str, int | float]:
        """Returns cumulative TX/RX link statistics for `port_id`."""
        op, _, _, pay = self._rpc(Opcode.GET_STATS, port_id)
        if op != Opcode.STATS_RESP or len(pay) < 29:
            raise RuntimeError(f"get_stats failed: op=0x{op:02x}")
        tx_ok, tx_ret, tx_fail, rx_ok, rx_crc, rtt, rssi, snr_q4, cfo = struct.unpack(
            "<IIIIIIbhh", pay[:29]
        )
        return {
            "tx_ok": tx_ok,
            "tx_retries": tx_ret,
            "tx_fail": tx_fail,
            "rx_ok": rx_ok,
            "rx_crc_err": rx_crc,
            "last_rtt_us": rtt,
            "rssi_dbm": rssi,
            "snr_db": snr_q4 / 16.0,
            "cfo_khz": cfo,
        }


def main() -> None:
    """Command-line smoke test against a connected `bridge` device."""
    ap = argparse.ArgumentParser(description="sdr-bridge live host CLI")
    ap.add_argument("port", help="Serial device path (e.g. /dev/ttyACM0 or /dev/cu.usbmodem*)")
    ap.add_argument("--baud", type=int, default=921_600)
    ap.add_argument("--mcs", type=int, default=3, help="sdr-link MCS (2..7)")
    ap.add_argument("--count", type=int, default=5, help="Packets to send")
    ap.add_argument("--zigbee", action="store_true", help="Test Port 2 IEEE 802.15.4 + Imm-ACK")
    args = ap.parse_args()

    with SdrBridge(args.port, args.baud, timeout=1.5) as br:
        print("ping:", br.ping(b"SDR-BRIDGE-OK"))
        caps = br.caps()
        print("caps:", caps)
        for pid in range(caps.num_ports):
            print(f"port[{pid}] cfg:", br.get_proto_config(pid))

        t0 = time.monotonic()
        bins = br.scan_spectrum()
        dt_ms = (time.monotonic() - t0) * 1000.0
        quiet = min(bins, key=lambda x: x[1])
        busy = max(bins, key=lambda x: x[1])
        print(
            f"spectrum83 ({dt_ms:.1f} ms): quiet={quiet[0]}MHz ({quiet[1]:.1f} dB) "
            f"busy={busy[0]}MHz ({busy[1]:.1f} dB, +{busy[1] - quiet[1]:.1f} dB)"
        )

        if args.zigbee:
            br.set_zigbee_config(
                port_id=2, channel=26, pan_id=0x1A2B, short_addr=0x0001, auto_ack=True
            )
            acked = 0
            for i in range(args.count):
                try:
                    rep = br.send(2, struct.pack("<H", 0x0002), f"ZIGBEE-PY-{i:02d}".encode())
                    acked += int(rep.acked)
                    print(
                        f"  zb_tx[{i}] ch26 acked={rep.acked} "
                        f"retries={rep.retries} rtt={rep.rtt_us}us"
                    )
                except RuntimeError as e:
                    print(f"  zb_tx[{i}] err={e}")
            print(f"zigbee summary: {acked}/{args.count} Imm-ACKed, stats={br.get_stats(2)}")
            return

        br.set_sdr_link_config(port_id=1, freq_khz=2_475_000, mcs=args.mcs, ack_mode=1)
        acked = 0
        for i in range(args.count):
            try:
                rep = br.send(1, struct.pack("<H", 0x0000), f"HOST-PY-{i:02d}".encode())
                acked += int(rep.acked)
                print(
                    f"  tx[{i}] mcs={args.mcs} acked={rep.acked} retries={rep.retries} "
                    f"rtt={rep.rtt_us}us peer_snr={rep.peer_snr_db}dB"
                )
            except RuntimeError as e:
                print(f"  tx[{i}] err={e}")
        print(f"sdr-link summary: {acked}/{args.count} ACKed, stats={br.get_stats(1)}")


if __name__ == "__main__":
    main()
