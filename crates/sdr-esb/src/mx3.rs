//! MX3 Air Mouse 8-byte ESB HID report decoder.

/// Decoded 8-byte MX3 Air Mouse payload (1 Mbps ESB HID report).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mx3Report {
    /// 8-bit monotonic 125 Hz tick counter (`0..=255`).
    pub seq: u8,
    /// Mouse button bitmask (`bit 0` = Left, `bit 1` = Right, `bit 2` = Middle).
    pub mouse_btn: u8,
    /// System power toggle bit (`pay[1] & 0x20`).
    pub sys_power: bool,
    /// 10-bit USB HID Consumer Page (`0x0C`) usage ID (`0` if none).
    pub consumer: u16,
    /// USB HID Keyboard modifier bitmask (`0x02` = Left Shift).
    pub kbd_mod: u8,
    /// USB HID Keyboard usage ID (`0x04..=0x65`, `0x73` = F24, `0xFF` = `www.`, `0xFE` = `.com`).
    pub kbd_key: u8,
    /// Signed air-mouse gyro delta X.
    pub dx: i8,
    /// Signed air-mouse gyro delta Y.
    pub dy: i8,
    /// Scroll wheel / reserved byte.
    pub wheel: i8,
}

impl Mx3Report {
    /// Example placeholder 5-byte ESB address (nRF24L01+ reset default).
    ///
    /// Replace this with your own remote's paired 5-byte ESB address.
    pub const DEFAULT_ADDR: [u8; 5] = [0xE7, 0xE7, 0xE7, 0xE7, 0xE7];
    /// Default nRF24 channel (`2424 MHz`).
    pub const DEFAULT_CH: u8 = 24;

    /// Parses an 8-byte MX3 ESB payload. Returns `None` if `payload.len() != 8`.
    #[must_use]
    pub const fn parse(payload: &[u8]) -> Option<Self> {
        if payload.len() != 8 {
            return None;
        }
        let b1 = payload[1];
        let cons_hi = ((b1 >> 6) & 0x03) as u16;
        let consumer = (cons_hi << 8) | (payload[2] as u16);
        Some(Self {
            seq: payload[0],
            mouse_btn: b1 & 0x07,
            sys_power: (b1 & 0x20) != 0,
            consumer,
            kbd_mod: payload[3],
            kbd_key: payload[4],
            dx: payload[5] as i8,
            dy: payload[6] as i8,
            wheel: payload[7] as i8,
        })
    }

    /// True if no button, consumer key, keyboard key, or gyro movement is active.
    #[must_use]
    pub const fn is_idle(&self) -> bool {
        self.mouse_btn == 0
            && !self.sys_power
            && self.consumer == 0
            && self.kbd_mod == 0
            && self.kbd_key == 0
            && self.dx == 0
            && self.dy == 0
            && self.wheel == 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decode_verified_mx3_vectors() {
        // VOL_UP (0x00E9)
        let r = Mx3Report::parse(&[0xCC, 0x00, 0xE9, 0x00, 0x00, 0x00, 0x00, 0x00]).unwrap();
        assert_eq!(r.seq, 0xCC);
        assert_eq!(r.consumer, 0x00E9);
        assert!(!r.is_idle());

        // AC_SEARCH (0x0221)
        let r = Mx3Report::parse(&[0x48, 0x80, 0x21, 0x00, 0x00, 0x00, 0x00, 0x00]).unwrap();
        assert_eq!(r.consumer, 0x0221);

        // Shift + '/' ('?')
        let r = Mx3Report::parse(&[0x18, 0x00, 0x00, 0x02, 0x38, 0x00, 0x00, 0x00]).unwrap();
        assert_eq!(r.kbd_mod, 0x02);
        assert_eq!(r.kbd_key, 0x38);

        // Left click + gyro (+5, -2)
        let r = Mx3Report::parse(&[0x78, 0x01, 0x00, 0x00, 0x00, 0x05, 0xFE, 0x00]).unwrap();
        assert_eq!(r.mouse_btn, 1);
        assert_eq!((r.dx, r.dy), (5, -2));

        // Power toggle
        let r = Mx3Report::parse(&[0x58, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]).unwrap();
        assert!(r.sys_power);
    }
}
