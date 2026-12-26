"""Unit tests for the `sdr_bridge` COBS/CRC-16 framing and RPC client."""

from __future__ import annotations

import struct
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from sdr_bridge import (
    Cc2510Config,
    Opcode,
    ProtoId,
    SdrBridge,
    SdrLinkConfig,
    ZigbeeConfig,
    cobs_decode,
    cobs_encode,
    crc16_ccitt,
    frame_packet,
    unframe_packet,
)


class FakeBridgeSerial:
    """In-memory loopback transport emulating the tri-port `sdr-bridge` firmware."""

    def __init__(self) -> None:
        self.timeout: float | None = 0.5
        self._rx = bytearray()
        self._tx = bytearray()
        self.closed = False

    @property
    def in_waiting(self) -> int:
        return len(self._rx)

    def read(self, size: int = 1) -> bytes:
        chunk = bytes(self._rx[:size])
        del self._rx[:size]
        return chunk

    def write(self, data: bytes) -> int:
        self._tx.extend(data)
        while True:
            delim = self._tx.find(0)
            if delim == -1:
                break
            raw_frame = bytes(self._tx[:delim])
            del self._tx[: delim + 1]
            if not raw_frame:
                continue
            self._handle_rpc(unframe_packet(raw_frame))
        return len(data)

    def flush(self) -> None:
        pass

    def reset_input_buffer(self) -> None:
        self._rx.clear()

    def close(self) -> None:
        self.closed = True

    def _reply(self, op: int, port_id: int, seq: int, body: bytes = b"") -> None:
        self._rx.extend(frame_packet(bytes([op, port_id, seq]) + body))

    def _handle_rpc(self, rpc: bytes) -> None:
        op, port_id, seq, pay = rpc[0], rpc[1], rpc[2], rpc[3:]
        if op == Opcode.PING:
            self._reply(Opcode.OK, port_id, seq, pay)
        elif op == Opcode.CAPS:
            body = struct.pack("<BBIIII", 1, 3, 1_842_000, 2_790_000, 16_000_000, 40_000_000)
            self._reply(Opcode.CAPS_RESP, port_id, seq, body + b"esp32s3")
        elif op == Opcode.SCAN_SPECTRUM:
            bins = struct.pack("<83h", *[-480 + i * 2 for i in range(83)])
            self._reply(Opcode.SPECTRUM_RESP, port_id, seq, bins)
        elif op == Opcode.GET_PROTO_CONFIG:
            if port_id == 0:
                cfg = struct.pack("<BBHHBB", 75, 2, 0xD391, 0x1337, 50, 192)
                self._reply(Opcode.PROTO_CONFIG_RESP, port_id, seq, bytes([ProtoId.CC2510]) + cfg)
            elif port_id == 1:
                cfg = struct.pack("<IHHBBBB", 2_475_000, 0x1337, 0x0012, 3, 1, 50, 184)
                self._reply(Opcode.PROTO_CONFIG_RESP, port_id, seq, bytes([ProtoId.SDR_LINK]) + cfg)
            else:
                cfg = struct.pack("<BHHBBB", 26, 0x1A2B, 0x0001, 1, 0xFF, 192)
                self._reply(Opcode.PROTO_CONFIG_RESP, port_id, seq, bytes([ProtoId.ZIGBEE]) + cfg)
        elif op == Opcode.SEND:
            body = struct.pack("<BBIh", 1, 0, 850, 19 * 16)
            self._reply(Opcode.SEND_RESP, port_id, seq, body)
        elif op == Opcode.POLL_RX:
            src = struct.pack("<H", 0x0002)
            body = bytes([len(src)]) + src + struct.pack("<bhh", -45, 20 * 16, -3) + b"HELLO"
            self._reply(Opcode.RX_EVENT, port_id, seq, body)
        elif op == Opcode.GET_STATS:
            body = struct.pack("<IIIIIIbhh", 10, 1, 0, 9, 0, 900, -44, 18 * 16, 2)
            self._reply(Opcode.STATS_RESP, port_id, seq, body)
        else:
            self._reply(Opcode.OK, port_id, seq)


def test_crc16_ccitt_standard_vector() -> None:
    assert crc16_ccitt(b"123456789") == 0x29B1


@pytest.mark.parametrize(
    "payload",
    [
        b"",
        b"\x00",
        b"\x00\x00\x00",
        b"hello\x00world",
        bytes(range(1, 255)) + b"\x00" + bytes(range(1, 256)),
    ],
)
def test_cobs_and_framing_roundtrip(payload: bytes) -> None:
    enc = cobs_encode(payload)
    assert 0 not in enc
    assert cobs_decode(enc) == payload

    wired = frame_packet(payload)
    assert wired.endswith(b"\x00")
    assert 0 not in wired[:-1]
    assert unframe_packet(wired) == payload


def test_unframe_rejects_bad_crc() -> None:
    wired = bytearray(frame_packet(b"TEST"))
    wired[1] ^= 0x01
    with pytest.raises(ValueError, match="CRC mismatch"):
        unframe_packet(bytes(wired))


def test_sdr_bridge_full_rpc_suite() -> None:
    fake = FakeBridgeSerial()
    with SdrBridge(transport=fake, sync_delay_s=0.0) as br:
        assert br.ping(b"OK") == b"OK"
        caps = br.caps()
        assert caps.target == "esp32s3"
        assert caps.has_tx is True
        assert caps.num_ports == 3

        bins = br.scan_spectrum()
        assert len(bins) == 83
        assert bins[0][0] == 2400
        assert bins[-1][0] == 2482

        assert br.get_proto_config(0) == Cc2510Config(75, 2, 0xD391, 0x1337, 50, 192)
        assert br.get_proto_config(1) == SdrLinkConfig(2_475_000, 0x1337, 0x0012, 3, 1, 50, 184)
        assert br.get_proto_config(2) == ZigbeeConfig(26, 0x1A2B, 0x0001, True, None, 192)

        rep = br.send(1, b"\x00\x00", b"DATA")
        assert rep.acked is True
        assert rep.rtt_us == 850
        assert rep.peer_snr_db == 19.0

        pkt = br.poll_rx(1)
        assert pkt is not None
        assert pkt.payload == b"HELLO"
        assert pkt.snr_db == 20.0
        assert pkt.cfo_khz == -3

        stats = br.get_stats(1)
        assert stats["tx_ok"] == 10
        assert stats["snr_db"] == 18.0
    assert fake.closed is True
