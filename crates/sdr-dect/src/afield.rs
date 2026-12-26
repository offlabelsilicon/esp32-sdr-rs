//! EN 300 175-3 A-field R-CRC16, header, and tail (`Nt`/`Qt`/`Pt`/`Mt`/`Ct`) helpers.
//!
//! Ported from `esp-dect` (`components/dect_phy/dect_mac.c`, `GPL-3.0-or-later`).

/// A-field tail identification (`TA` field, bits `a0..a2`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum TailType {
    /// C-channel data (packet number 0).
    Ct0 = 0,
    /// C-channel data (packet number 1).
    Ct1 = 1,
    /// Connectionless `Nt` identity.
    NtCl = 2,
    /// `Nt` identity (40-bit RFPI).
    Nt = 3,
    /// `Qt` system information and multiframe number.
    Qt = 4,
    /// Escape tail.
    Esc = 5,
    /// `Mt` MAC layer control.
    Mt = 6,
    /// `Pt` paging tail.
    Pt = 7,
}

impl TailType {
    /// Decodes a 3-bit `TA` value.
    #[must_use]
    pub const fn from_u8(v: u8) -> Self {
        match v & 7 {
            0 => Self::Ct0,
            1 => Self::Ct1,
            2 => Self::NtCl,
            3 => Self::Nt,
            4 => Self::Qt,
            5 => Self::Esc,
            6 => Self::Mt,
            _ => Self::Pt,
        }
    }

    /// Short display label for logs.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Ct0 => "Ct0",
            Self::Ct1 => "Ct1",
            Self::NtCl => "NtCL",
            Self::Nt => "Nt",
            Self::Qt => "Qt",
            Self::Esc => "Esc",
            Self::Mt => "Mt",
            Self::Pt => "Pt",
        }
    }
}

/// Parsed 8-bit A-field header (`a0..a7`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AHeader {
    /// Tail identification (`a0..a2`).
    pub ta: TailType,
    /// `Q1` control bit (`a3`).
    pub q1: bool,
    /// B-field identification (`a4..a6`; `7` = no B-field).
    pub ba: u8,
    /// `Q2` control bit (`a7`).
    pub q2: bool,
}

impl AHeader {
    /// Parses the A-field header byte `a[0]`.
    #[must_use]
    pub const fn parse(a: &[u8; 8]) -> Self {
        Self {
            ta: TailType::from_u8(a[0] >> 5),
            q1: ((a[0] >> 4) & 1) != 0,
            ba: (a[0] >> 1) & 7,
            q2: (a[0] & 1) != 0,
        }
    }

    /// Encodes the A-field header byte `a[0]`.
    #[must_use]
    pub const fn encode(self) -> u8 {
        ((self.ta as u8) << 5)
            | (if self.q1 { 0x10 } else { 0 })
            | ((self.ba & 7) << 1)
            | (if self.q2 { 1 } else { 0 })
    }
}

/// Parsed `Qt` Static System Information (`Qh = 0` or `1`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct QtSsi {
    /// Normal/reverse slot flag.
    pub nr: u8,
    /// Slot number (`0..=11`).
    pub sn: u8,
    /// Start position.
    pub sp: u8,
    /// Escape bit.
    pub esc: u8,
    /// Number of transceivers.
    pub txs: u8,
    /// Extended carrier info flag.
    pub mc: u8,
    /// 10-bit RF carrier availability bitmap.
    pub rfcars: u16,
    /// Current carrier number.
    pub cn: u8,
    /// Primary receiver scan carrier number.
    pub pscn: u8,
}

/// Computes the EN 300 175-3 A-field R-CRC16 over `a[0..6]`.
///
/// Generator `x^16 + x^10 + x^8 + x^7 + x^3 + 1` (`0x0589`), init `0`, final XOR `0x0001`.
#[must_use]
pub const fn rcrc16(a: &[u8; 6]) -> u16 {
    let mut crc: u16 = 0;
    let mut i = 0;
    while i < 6 {
        let mut b = 0;
        while b < 8 {
            let bit = ((a[i] >> (7 - b)) & 1) as u16;
            let top = (crc >> 15) & 1;
            crc <<= 1;
            if (top ^ bit) != 0 {
                crc ^= 0x0589;
            }
            b += 1;
        }
        i += 1;
    }
    crc ^ 0x0001
}

/// Writes the R-CRC16 into `a[6..8]`.
pub const fn afield_seal(a: &mut [u8; 8]) {
    let hdr = [a[0], a[1], a[2], a[3], a[4], a[5]];
    let c = rcrc16(&hdr);
    a[6] = (c >> 8) as u8;
    a[7] = c as u8;
}

/// Returns `true` if `a[6..8]` matches the computed R-CRC16 of `a[0..6]`.
#[must_use]
pub const fn afield_crc_ok(a: &[u8; 8]) -> bool {
    let hdr = [a[0], a[1], a[2], a[3], a[4], a[5]];
    let got = ((a[6] as u16) << 8) | (a[7] as u16);
    rcrc16(&hdr) == got
}

/// Extracts the 40-bit A-field tail (`a[1..6]`) as a big-endian integer.
#[must_use]
pub const fn afield_tail40(a: &[u8; 8]) -> u64 {
    ((a[1] as u64) << 32)
        | ((a[2] as u64) << 24)
        | ((a[3] as u64) << 16)
        | ((a[4] as u64) << 8)
        | (a[5] as u64)
}

#[inline]
const fn tbits(tail: u64, from: u32, len: u32) -> u32 {
    ((tail >> (40 - from - len)) & ((1u64 << len) - 1)) as u32
}

/// Parses `Qt` Static System Information (`Qh == 0 || Qh == 1`) from a 40-bit tail.
#[must_use]
pub const fn parse_qt_ssi(tail: u64) -> Option<QtSsi> {
    let qh = tbits(tail, 0, 4);
    if qh > 1 {
        return None;
    }
    Some(QtSsi {
        nr: tbits(tail, 4, 1) as u8,
        sn: tbits(tail, 5, 4) as u8,
        sp: tbits(tail, 9, 2) as u8,
        esc: tbits(tail, 11, 1) as u8,
        txs: tbits(tail, 12, 2) as u8,
        mc: tbits(tail, 14, 1) as u8,
        rfcars: tbits(tail, 15, 10) as u16,
        cn: tbits(tail, 26, 6) as u8,
        pscn: tbits(tail, 34, 6) as u8,
    })
}

/// Parses the 24-bit Multiframe Number (`Qh == 6`) from a `Qt` 40-bit tail.
#[must_use]
pub const fn parse_qt_mfn(tail: u64) -> Option<u32> {
    if tbits(tail, 0, 4) != 6 {
        return None;
    }
    Some(tbits(tail, 16, 24))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rcrc_seal_and_verify() {
        let mut a = [0x6E, 0x00, 0x12, 0x34, 0x56, 0x78, 0x00, 0x00];
        afield_seal(&mut a);
        assert!(afield_crc_ok(&a));
        assert_eq!(AHeader::parse(&a).ta, TailType::Nt);
        assert_eq!(AHeader::parse(&a).ba, 7);
        assert_eq!(afield_tail40(&a), 0x00_1234_5678);

        a[3] ^= 0x01;
        assert!(!afield_crc_ok(&a));
    }

    #[test]
    fn qt_mfn_parse() {
        let tail = (6u64 << 36) | 0x0012_3456;
        assert_eq!(parse_qt_mfn(tail), Some(0x0012_3456));
        assert_eq!(parse_qt_ssi(tail), None);
    }
}
