//! Bluetooth Low Energy Channel Selection Algorithms (`CSA #1` and `CSA #2`).
//!
//! Pure `#![no_std]`, `#![forbid(unsafe_code)]` implementations of:
//! - Bluetooth Core Spec Vol 6, Part B, §4.5.8.2 (`CSA #1` remapping table)
//! - Bluetooth Core Spec Vol 6, Part B, §4.5.8.3.2 (`CSA #2` event channel mapping)
//!
//! Used by both host protocol tools and bare-metal ESP32-S3 RW-BLE dynamic AFH.

/// Default 37-channel BLE data channel map (all data channels `0..=36` enabled).
pub const FULL_CHMAP_37: [u8; 5] = [0xFF, 0xFF, 0xFF, 0xFF, 0x1F];

/// Counts the number of enabled BLE data channels (`0..=37`) in a 5-byte channel map.
#[must_use]
pub fn count_chmap_bits(chmap: &[u8; 5]) -> usize {
    let mut n = 0usize;
    for ch in 0..37usize {
        if (chmap[ch / 8] & (1u8 << (ch % 8))) != 0 {
            n += 1;
        }
    }
    n
}

#[inline]
fn perm16(v: u16) -> u16 {
    let lo = (v as u8).reverse_bits();
    let hi = ((v >> 8) as u8).reverse_bits();
    u16::from(lo) | (u16::from(hi) << 8)
}

#[inline]
fn mam16(a: u16, b: u16) -> u16 {
    a.wrapping_mul(17).wrapping_add(b)
}

/// Bluetooth Core Spec Vol 6, Part B, §4.5.8.3.2 Channel Selection Algorithm #2 (Event Mapping).
///
/// Computes the physical BLE data channel (`0..=36`) for connection event `counter`,
/// Access Address `aa`, and 5-byte channel map `chmap`.
#[must_use]
pub fn csa2_channel(counter: u16, aa: u32, chmap: &[u8; 5]) -> u8 {
    let ch_id = ((aa >> 16) as u16) ^ (aa as u16);
    let mut x = counter ^ ch_id;
    for _ in 0..3 {
        x = mam16(perm16(x), ch_id);
    }
    let prn_e = x ^ ch_id;
    let unmapped = (prn_e % 37) as u8;
    if (chmap[usize::from(unmapped) / 8] & (1u8 << (usize::from(unmapped) % 8))) != 0 {
        return unmapped;
    }
    let used = count_chmap_bits(chmap);
    if used == 0 {
        return unmapped;
    }
    let idx = ((used * usize::from(prn_e)) >> 16) % used;
    let mut seen = 0usize;
    for ch in 0..37usize {
        if (chmap[ch / 8] & (1u8 << (ch % 8))) != 0 {
            if seen == idx {
                return ch as u8;
            }
            seen += 1;
        }
    }
    unmapped
}

/// Bluetooth Core Spec Vol 6, Part B, §4.5.8.2 Channel Selection Algorithm #1 remapping.
///
/// Returns `unmapped` directly when enabled in `chmap`, otherwise selects
/// `remappingIndex = unmapped mod N` from the ascending table of enabled channels.
#[must_use]
pub fn csa1_remap(unmapped: u8, chmap: &[u8; 5]) -> u8 {
    let u = usize::from(unmapped);
    if u < 37 && (chmap[u / 8] & (1u8 << (u % 8))) != 0 {
        return unmapped;
    }
    let used = count_chmap_bits(chmap);
    if used == 0 {
        return 0;
    }
    let target = u % used;
    let mut seen = 0usize;
    for ch in 0..37usize {
        if (chmap[ch / 8] & (1u8 << (ch % 8))) != 0 {
            if seen == target {
                return ch as u8;
            }
            seen += 1;
        }
    }
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csa2_matches_core_spec_vol6_part_c_sample_data_1_and_2() {
        // Bluetooth Core Spec Vol 6, Part C, §3.1 Sample Data 1:
        // AA = 0x8E89BED6 -> channelIdentifier = 0x305F, all 37 channels used.
        let aa = 0x8E89_BED6u32;
        assert_eq!(count_chmap_bits(&FULL_CHMAP_37), 37);
        assert_eq!(csa2_channel(0, aa, &FULL_CHMAP_37), 25);
        assert_eq!(csa2_channel(1, aa, &FULL_CHMAP_37), 20);
        assert_eq!(csa2_channel(2, aa, &FULL_CHMAP_37), 6);
        assert_eq!(csa2_channel(3, aa, &FULL_CHMAP_37), 21);

        // Bluetooth Core Spec Vol 6, Part C, §3.2 Sample Data 2:
        // 9 used channels: {9, 10, 21, 22, 23, 33, 34, 35, 36}.
        let map9: [u8; 5] = [0x00, 0x06, 0xE0, 0x00, 0x1E];
        assert_eq!(count_chmap_bits(&map9), 9);
        assert_eq!(csa2_channel(6, aa, &map9), 23);
        assert_eq!(csa2_channel(7, aa, &map9), 9);
        assert_eq!(csa2_channel(8, aa, &map9), 34);

        // Verify remapping never emits a disabled channel across 512 events.
        for ev in 0..512u16 {
            let ch = usize::from(csa2_channel(ev, aa, &map9));
            assert!(ch < 37);
            assert_ne!(map9[ch / 8] & (1u8 << (ch % 8)), 0);
        }
    }

    #[test]
    fn csa1_remap_handles_full_reduced_and_empty_maps() {
        for ch in 0..37u8 {
            assert_eq!(csa1_remap(ch, &FULL_CHMAP_37), ch);
        }
        // Reduced 4-channel map: {2, 5, 11, 36}.
        let map4: [u8; 5] = [(1 << 2) | (1 << 5), 1 << (11 - 8), 0, 0, 1 << (36 - 32)];
        assert_eq!(count_chmap_bits(&map4), 4);
        assert_eq!(csa1_remap(2, &map4), 2);
        assert_eq!(csa1_remap(5, &map4), 5);
        assert_eq!(csa1_remap(11, &map4), 11);
        assert_eq!(csa1_remap(36, &map4), 36);
        // Unmapped channels remap via `unmapped % 4` into [2, 5, 11, 36].
        assert_eq!(csa1_remap(0, &map4), 2);
        assert_eq!(csa1_remap(1, &map4), 5);
        assert_eq!(csa1_remap(3, &map4), 36);
        assert_eq!(csa1_remap(4, &map4), 2);
        assert_eq!(csa1_remap(6, &map4), 11);
        assert_eq!(csa1_remap(0, &[0; 5]), 0);
    }
}
