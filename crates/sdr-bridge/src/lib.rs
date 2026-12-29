//! `sdr-bridge` — Pluggable `#![no_std]`, zero-heap, zero-float host modem
//! transport (`UART` / `USB-Serial-JTAG` COBS + CRC-16, and 2-phase `SPI` Slave
//! framing) plus compact Little-Endian binary RPC router over [`sdr_core::PacketEndpoint`]
//! and [`sdr_core::RadioMux`].
//!
//! Autonomous bare-metal nodes never need to compile this crate; host-attached
//! gateways (Python, Linux SBCs, automation controllers) opt in cleanly.
#![no_std]

pub mod cobs;
pub mod modem;
pub mod ncm;
pub mod protocol;
pub mod router;
pub mod transport;

pub use modem::{
    MAX_MODEM_RAW_MSG, MAX_MODEM_WIRE_FRAME, ModemConfig, ModemDevMsg, ModemErrCode, ModemHostMsg,
    ModemMsgKind, ModemStatus, ModemTelemetry, decode_dev_msg, decode_framed_dev_msg,
    decode_host_msg, encode_dev_msg, encode_host_msg,
};
pub use ncm::{
    ETH_HDR_LEN, EthL3Action, EthL3Shim, NCM_ETH_MAX_SEGMENT, NCM_IP_MTU, NCM_MAX_DATAGRAMS,
    NCM_NTB_MAX_SIZE, NTB_PARAMETERS_LEN, Ntb16Builder, Ntb16Decoder, Ntb16Params, PureTcpAck,
    TcpFlowKey, encode_network_connection, encode_speed_change, parse_pure_tcp_ack,
    peek_ntb16_block_len, tcp_flow_key,
};

pub use cobs::{
    CobsError, CobsStreamDecoder, cobs_decode, cobs_encode, decode_framed_packet,
    encode_framed_packet, max_encoded_len,
};
pub use protocol::{
    BridgeStatus, Cc2510WireCfg, MAX_RPC_FRAME, MAX_RPC_PAYLOAD, Opcode, ProtoId, RPC_HDR_LEN,
    RpcHeader, SdrLinkWireCfg, ZigbeeWireCfg, decode_rpc_header, encode_caps_resp, encode_err_resp,
    encode_ok_resp, encode_rx_event, encode_send_resp, encode_spectrum_resp, encode_stats_resp,
};
pub use router::{BridgeHandler, BridgeRouter, dispatch_one};
pub use transport::{
    ByteStream, CobsTransport, HostTransport, SPI_MAGIC, SpiFrameHeader, TransportError,
};
