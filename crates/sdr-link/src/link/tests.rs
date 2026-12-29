use sdr_core::{ISM_BINS, RxMeta, Spectrum83};

use crate::frame::{
    CsaExt, FrameFlags, LinkKey, MAX_WIRE_LEN, Mcs, ROOT_ADDR, decode_frame, encode_frame,
};

use super::{
    AdaptiveChannelManager, ChannelPolicy, LinkConfig, LinkController, LinkNonceError, SackRxWindow,
};

#[test]
fn negotiated_mcs_steps_up_on_high_snr_and_steps_down_on_low_snr() {
    let cfg_a = LinkConfig::auto_adaptive(0x1337, 0x0012);
    let cfg_b = LinkConfig::auto_adaptive(0x1337, ROOT_ADDR);
    let mut node_a = LinkController::new(cfg_a, Mcs::Msk2m, 0);
    let mut node_b = LinkController::new(cfg_b, Mcs::Msk2m, 0);

    let mut wire = [0u8; MAX_WIRE_LEN];
    let high_meta = RxMeta {
        snr_db_q4: 22 * 16, // +22 dB SNR -> comfortably above MSK-4M (14 + 5 = 19 dB)
        ..RxMeta::default()
    };

    for _ in 0..6 {
        let hdr = node_a.prepare_data_header(ROOT_ADDR, 4).expect("hdr");
        let n = encode_frame(&hdr, b"PING", None, &mut wire).expect("enc");
        let rx_data = decode_frame(&wire[..n], None).expect("dec");
        let (ack_hdr, ack_pay, b_commit) =
            node_b.prepare_ack_for(&rx_data, high_meta).expect("ack");
        let na = encode_frame(&ack_hdr, &ack_pay, None, &mut wire).expect("enc ack");
        if let Some(m) = b_commit {
            node_b.apply_committed_mcs(m);
        }
        let rx_ack = decode_frame(&wire[..na], None).expect("dec ack");
        let _ = node_a.on_ack_received(&rx_ack, high_meta, hdr.seq, 900);
    }
    assert_eq!(node_a.current_mcs(), Mcs::Msk4m);
    assert_eq!(node_b.current_mcs(), Mcs::Msk4m);

    // Drop SNR to +10 dB (< MSK-4M floor 14 + 2 = 16 dB) -> step down to MSK-2M.
    let mid_meta = RxMeta {
        snr_db_q4: 10 * 16,
        ..RxMeta::default()
    };
    for _ in 0..2 {
        let hdr = node_a.prepare_data_header(ROOT_ADDR, 4).expect("hdr");
        let n = encode_frame(&hdr, b"PING", None, &mut wire).expect("enc");
        let rx_data = decode_frame(&wire[..n], None).expect("dec");
        let (ack_hdr, ack_pay, b_commit) = node_b.prepare_ack_for(&rx_data, mid_meta).expect("ack");
        let na = encode_frame(&ack_hdr, &ack_pay, None, &mut wire).expect("enc ack");
        if let Some(m) = b_commit {
            node_b.apply_committed_mcs(m);
        }
        let rx_ack = decode_frame(&wire[..na], None).expect("dec ack");
        let _ = node_a.on_ack_received(&rx_ack, mid_meta, hdr.seq, 1_100);
    }
    assert_eq!(node_a.current_mcs(), Mcs::Msk2m);
    assert_eq!(node_b.current_mcs(), Mcs::Msk2m);

    // 3 timeouts -> automatic step-down to MCS 2 (MSK-1M-FEC).
    assert_eq!(node_a.on_tx_timeout(), None);
    assert_eq!(node_a.on_tx_timeout(), None);
    assert_eq!(node_a.on_tx_timeout(), Some(Mcs::Msk1mFec));
    assert_eq!(node_a.current_mcs(), Mcs::Msk1mFec);
}

#[test]
fn epoch_reservation_is_enforced_and_sliding_anti_replay_supports_out_of_order() {
    let mut cfg = LinkConfig::auto_adaptive(0x1337, 0x0012);
    cfg.key = Some(LinkKey::new([0xAB; 16]));
    let mut ctrl = LinkController::new(cfg, Mcs::Msk2m, 1);
    ctrl.set_tx_seq_for_test(0xFFFF);
    assert!(ctrl.needs_epoch_reservation());

    // Final sequence number in epoch 1 succeeds.
    let h_last = ctrl.prepare_data_header(ROOT_ADDR, 0).expect("seq 0xFFFF");
    assert_eq!(h_last.epoch, Some(1));
    assert_eq!(h_last.seq, 0xFFFF);

    // Crossing into epoch 2 without reserving must fail closed.
    assert_eq!(
        ctrl.prepare_data_header(ROOT_ADDR, 0),
        Err(LinkNonceError::EpochNotReserved)
    );

    // After persisting epoch 2, TX resumes cleanly in epoch 2.
    ctrl.acknowledge_epoch_reserved(2);
    assert!(!ctrl.needs_epoch_reservation());
    let h_ep2 = ctrl.prepare_data_header(ROOT_ADDR, 0).expect("epoch 2");
    assert_eq!(h_ep2.epoch, Some(2));
    assert_eq!(h_ep2.seq, 0);

    // Exhausted u32::MAX epoch must never wrap to 0.
    let mut max_ctrl = LinkController::new(cfg, Mcs::Msk2m, u32::MAX);
    max_ctrl.set_tx_seq_for_test(0xFFFF);
    let _ = max_ctrl.prepare_data_header(ROOT_ADDR, 0).expect("last");
    assert_eq!(
        max_ctrl.prepare_data_header(ROOT_ADDR, 0),
        Err(LinkNonceError::EpochExhausted)
    );

    // Sliding 64-bit anti-replay accepts out-of-order frames (SACK) and rejects duplicates.
    let mut rx_ctrl = LinkController::new(cfg, Mcs::Msk2m, 1);
    let h_seq = |seq: u16| {
        let mut h = h_ep2;
        h.seq = seq;
        h
    };
    assert!(rx_ctrl.accept_replay_window(&h_seq(10)));
    assert!(rx_ctrl.accept_replay_window(&h_seq(12))); // skip 11
    assert!(rx_ctrl.accept_replay_window(&h_seq(11))); // out-of-order 11 accepted
    assert!(!rx_ctrl.accept_replay_window(&h_seq(11))); // duplicate rejected
    assert!(!rx_ctrl.accept_replay_window(&h_seq(12))); // duplicate rejected
    assert!(rx_ctrl.accept_replay_window(&h_seq(80))); // advances window
    assert!(!rx_ctrl.accept_replay_window(&h_seq(15))); // older than 64 behind -> rejected
}

#[test]
fn sack_16_packet_window_recovers_selective_drops_with_ccm_safety() {
    let mut cfg_a = LinkConfig::auto_full(0x1337, 0x0012);
    let mut cfg_b = LinkConfig::auto_full(0x1337, ROOT_ADDR);
    let key = LinkKey::new([0x5Au8; 16]);
    if cfg!(feature = "crypto-ccm") {
        cfg_a.key = Some(key);
        cfg_b.key = Some(key);
    }
    let key_opt = cfg_a.key;

    let mut node_a = LinkController::new(cfg_a, Mcs::Ofdm64Qam, 7);
    let mut node_b = LinkController::new(cfg_b, Mcs::Ofdm64Qam, 7);
    let mut rx_win = SackRxWindow::new();

    // Start an 8-packet burst on MCS 7; simulate dropping slots 2 and 5.
    let mut tx_win = node_a.begin_sack_burst(ROOT_ADDR, 8).expect("burst");
    let mut wire = [0u8; MAX_WIRE_LEN];
    let mut cached_slot2 = [0u8; MAX_WIRE_LEN];
    let mut cached_slot2_len = 0usize;

    for slot in 0..8u8 {
        let hdr = tx_win.header_for_slot(slot, 4);
        assert_eq!(hdr.flags.has(FrameFlags::FRAG), slot < 7);
        let pay = [b'S', b'A', b'C', slot];
        let n = encode_frame(&hdr, &pay, key_opt.as_ref(), &mut wire).expect("enc");
        if slot == 2 {
            cached_slot2[..n].copy_from_slice(&wire[..n]);
            cached_slot2_len = n;
            continue;
        }
        if slot == 5 {
            continue;
        }
        let dec = decode_frame(&wire[..n], key_opt.as_ref()).expect("dec");
        assert!(node_b.accept_replay_window(&dec.hdr));
        assert!(rx_win.record_rx(dec.hdr.seq));
    }

    assert_eq!(rx_win.base_seq(), 2);
    assert_eq!(rx_win.bitmap(), (1 << 1) | (1 << 2) | (1 << 4) | (1 << 5));

    let meta = RxMeta {
        snr_db_q4: 24 * 16,
        ..RxMeta::default()
    };
    let (sack_hdr, sack_pay, _) = node_b
        .prepare_sack_for(
            0x0012,
            &rx_win,
            meta,
            None,
            sdr_core::RxMeta::default().snr_db_q4 as i8,
        )
        .expect("sack");
    assert!(sack_hdr.flags.has(FrameFlags::SACK));
    assert_eq!(sack_hdr.seq, 0);
    let ns = encode_frame(&sack_hdr, &sack_pay, key_opt.as_ref(), &mut wire).expect("enc sack");
    let dec_sack = decode_frame(&wire[..ns], key_opt.as_ref()).expect("dec sack");
    let (newly, _, _) = node_a.on_sack_received(&dec_sack, meta, &mut tx_win, 1_400);
    assert_eq!(newly, 6);
    assert_eq!(tx_win.missing_mask(), (1 << 2) | (1 << 5));
    assert!(!tx_win.is_complete());

    // Selectively retransmit only slots 2 and 5 -> slot 2 must be byte-for-byte identical.
    for slot in [2u8, 5u8] {
        let hdr = tx_win.header_for_slot(slot, 4);
        let pay = [b'S', b'A', b'C', slot];
        let n = encode_frame(&hdr, &pay, key_opt.as_ref(), &mut wire).expect("re-enc");
        if slot == 2 {
            assert_eq!(&wire[..n], &cached_slot2[..cached_slot2_len]);
        }
        let dec = decode_frame(&wire[..n], key_opt.as_ref()).expect("re-dec");
        assert!(node_b.accept_replay_window(&dec.hdr));
        assert!(rx_win.record_rx(dec.hdr.seq));
    }

    assert_eq!(rx_win.base_seq(), 8);
    assert_eq!(rx_win.bitmap(), 0);
    let (final_hdr, final_pay, _) = node_b
        .prepare_sack_for(0x0012, &rx_win, meta, None, crate::frame::SNR_UNKNOWN)
        .expect("sack2");
    assert_eq!(final_hdr.seq, 1);
    let ns2 = encode_frame(&final_hdr, &final_pay, key_opt.as_ref(), &mut wire).expect("sack2");
    let dec_final = decode_frame(&wire[..ns2], key_opt.as_ref()).expect("dec sack2");
    assert_eq!(
        node_a
            .on_sack_received(&dec_final, meta, &mut tx_win, 900)
            .0,
        2
    );
    assert!(tx_win.is_complete());
    assert_eq!(tx_win.acked_count(), 8);
}

#[test]
fn adaptive_channel_manager_ewma_timed_cooldown_and_coordinated_csa() {
    let policy = ChannelPolicy::Adaptive {
        home_ch: 75,
        scan_interval_s: 30,
        cooldown_s: 60,
    };
    let mut mgr = AdaptiveChannelManager::from_policy(policy);
    assert_eq!(mgr.active_ch(), 75);
    assert!(mgr.needs_scan(0));

    let mut spec = Spectrum83::new();
    for i in 0..ISM_BINS {
        spec.frames[i] = 16;
        spec.power_db_q4[i] = if i < 65 {
            800
        } else if (77..=79).contains(&i) {
            240
        } else {
            400
        };
    }
    mgr.update_from_spectrum(&spec, 10);
    assert!(!mgr.needs_scan(20));
    assert!(mgr.needs_scan(40));

    assert_eq!(mgr.recommend_switch(1, 66, 81, 4, 10), Some(78));

    mgr.mark_degraded(78, 15);
    assert!(mgr.is_in_cooldown(78, 15));
    assert!(mgr.is_in_cooldown(78, 74));
    assert!(!mgr.is_in_cooldown(78, 75));
    assert_ne!(mgr.select_best_channel(1, 66, 81, 20), 78);

    for _ in 0..8 {
        mgr.update_from_spectrum(&spec, 80);
    }
    assert_eq!(mgr.select_best_channel(1, 66, 81, 80), 78);

    let mut cfg_a = LinkConfig::auto_full(0x1337, 0x0012);
    let mut cfg_b = LinkConfig::auto_full(0x1337, ROOT_ADDR);
    cfg_a.channel_policy = policy;
    cfg_b.channel_policy = policy;
    let key = LinkKey::new([0x33u8; 16]);
    if cfg!(feature = "crypto-ccm") {
        cfg_a.key = Some(key);
        cfg_b.key = Some(key);
    }
    let key_opt = cfg_a.key;

    let mut node_a = LinkController::new(cfg_a, Mcs::Msk2m, 2);
    let mut node_b = LinkController::new(cfg_b, Mcs::Msk2m, 2);
    node_a.schedule_csa(78, 3);

    let mut wire = [0u8; MAX_WIRE_LEN];
    let meta = RxMeta {
        snr_db_q4: 18 * 16,
        ..RxMeta::default()
    };

    for step in (1u8..=3).rev() {
        let hdr = node_a.prepare_data_header(ROOT_ADDR, 4).expect("hdr");
        assert_eq!(
            hdr.csa,
            Some(CsaExt {
                ch_next: 78,
                csa_count: step
            })
        );
        let n = encode_frame(&hdr, b"HOP!", key_opt.as_ref(), &mut wire).expect("enc");
        let dec = decode_frame(&wire[..n], key_opt.as_ref()).expect("dec");
        let (ack_hdr, ack_pay, _) = node_b.prepare_ack_for(&dec, meta).expect("ack");
        let na = encode_frame(&ack_hdr, &ack_pay, key_opt.as_ref(), &mut wire).expect("ack");

        let peer_sw = dec.hdr.csa.and_then(|c| node_b.on_csa_received(c));
        let dec_ack = decode_frame(&wire[..na], key_opt.as_ref()).expect("dec ack");
        let _ = node_a.on_ack_received(&dec_ack, meta, hdr.seq, 750);
        let node_sw = node_a.commit_csa_on_ack(hdr.seq);

        if step == 1 {
            assert_eq!(peer_sw, Some(78));
            assert_eq!(node_sw, Some(78));
        } else {
            assert_eq!(peer_sw, None);
            assert_eq!(node_sw, None);
        }
    }
    assert_eq!(node_a.active_ch(), 78);
    assert_eq!(node_b.active_ch(), 78);
    assert_eq!(node_a.active_freq_khz(), 2_478_000);

    assert_eq!(node_a.rescue_home_channel(), Some(75));
    assert_eq!(node_b.rescue_home_channel(), Some(75));
    assert_eq!(node_a.active_freq_khz(), 2_475_000);
}

#[test]
fn q4_snr_ema_does_not_drift_under_symmetric_jitter_and_fast_attacks_fades() {
    let cfg = LinkConfig::auto_adaptive(0x1337, 0x0012);
    let mut ctrl = LinkController::new(cfg, Mcs::Msk4m, 0);

    // Seed at 22 dB, then feed 40 frames of symmetric ±2 dB jitter around 22 dB.
    ctrl.record_rx_data(RxMeta {
        snr_db_q4: 22 * 16,
        ..RxMeta::default()
    });
    for i in 0..40 {
        let sample_db = if i % 2 == 0 { 20 } else { 24 };
        ctrl.record_rx_data(RxMeta {
            snr_db_q4: sample_db * 16,
            ..RxMeta::default()
        });
        assert!(
            (21..=23).contains(&ctrl.last_rx_snr_db()),
            "symmetric jitter drifted SNR to {}",
            ctrl.last_rx_snr_db()
        );
    }
    assert_eq!(ctrl.last_rx_snr_db(), 22);

    // Genuine >= 8 dB sudden fade (22 dB -> 10 dB) must trigger fast-attack in one frame.
    ctrl.record_rx_data(RxMeta {
        snr_db_q4: 10 * 16,
        ..RxMeta::default()
    });
    assert!(
        ctrl.last_rx_snr_db() < Mcs::Msk4m.min_snr_db(),
        "fast-attack fade should drop below floor, got {}",
        ctrl.last_rx_snr_db()
    );
}

#[test]
fn mcs_mask_helpers_navigate_sparse_and_contiguous_ladders() {
    assert_eq!(Mcs::mask_range(Mcs::CssSf8, Mcs::Ofdm64Qam), 0xFF);
    assert_eq!(Mcs::mask_range(Mcs::Ofdm64Qam, Mcs::Ofdm64Qam), 0x80);
    assert_eq!(Mcs::mask_range(Mcs::Msk4m, Mcs::Msk1mFec), 0b0001_1100);
    assert_eq!(Mcs::MASK_PACKET_DEFAULT, 0b1110_1100);
    assert_eq!(Mcs::MASK_LOW_LATENCY_MSK, 0b0001_1100);

    // Sparse ladder: 2 -> 4 -> 7
    let sparse = Mcs::Msk1mFec.bit() | Mcs::Msk4m.bit() | Mcs::Ofdm64Qam.bit();
    assert_eq!(Mcs::min_in_mask(sparse), Some(Mcs::Msk1mFec));
    assert_eq!(Mcs::max_in_mask(sparse), Some(Mcs::Ofdm64Qam));
    assert_eq!(Mcs::Msk1mFec.step_up_in_mask(sparse), Some(Mcs::Msk4m));
    assert_eq!(Mcs::Msk4m.step_up_in_mask(sparse), Some(Mcs::Ofdm64Qam));
    assert_eq!(Mcs::Ofdm64Qam.step_up_in_mask(sparse), None);
    assert_eq!(Mcs::Ofdm64Qam.step_down_in_mask(sparse), Some(Mcs::Msk4m));
    assert_eq!(Mcs::Msk4m.step_down_in_mask(sparse), Some(Mcs::Msk1mFec));
    assert_eq!(Mcs::Msk1mFec.step_down_in_mask(sparse), None);

    // Clamping snaps to self if enabled, else nearest lower enabled bit, else anchor.
    assert_eq!(Mcs::Msk4m.clamp_to_mask(sparse), Mcs::Msk4m);
    assert_eq!(Mcs::Ofdm16Qam.clamp_to_mask(sparse), Mcs::Msk4m);
    assert_eq!(Mcs::Msk2m.clamp_to_mask(sparse), Mcs::Msk1mFec);
    assert_eq!(Mcs::CssSf8.clamp_to_mask(sparse), Mcs::Msk1mFec);

    // Single-bit mask produces Fixed; empty mask defensively falls back to CssSf8.
    assert_eq!(
        super::McsPolicy::from_mask(Mcs::Msk4m.bit()),
        super::McsPolicy::Fixed(Mcs::Msk4m)
    );
    assert_eq!(
        super::McsPolicy::from_mask(0),
        super::McsPolicy::Fixed(Mcs::CssSf8)
    );
}

#[test]
fn mcs_mask_controls_climb_step_down_timeout_and_rejects_disallowed_peer_hint() {
    let mut wire = [0u8; MAX_WIRE_LEN];
    let hi_meta = RxMeta {
        snr_db_q4: 26 * 16,
        ..RxMeta::default()
    };

    // 1. Default packet-radio mask (2,3,5,6,7): climbs 3 -> 5 (skipping 4), rejects hint=4,
    //    and steps down on timeout from 5 -> 3 (skipping 4).
    let mut cfg_pkt = LinkConfig::auto_full(0x1337, 0x0012);
    cfg_pkt.mcs_policy = super::McsPolicy::from_mask(Mcs::MASK_PACKET_DEFAULT);
    cfg_pkt.up_streak_threshold = 2;
    cfg_pkt.max_retries = 2;
    let mut cfg_peer = cfg_pkt;
    cfg_peer.node_addr = ROOT_ADDR;

    let mut a = LinkController::new(cfg_pkt, Mcs::Msk4m, 0);
    assert_eq!(a.current_mcs(), Mcs::Msk2m); // clamped down from disallowed Msk4m
    let mut b = LinkController::new(cfg_peer, Mcs::Msk2m, 0);

    for _ in 0..4 {
        let hdr = a.prepare_data_header(ROOT_ADDR, 4).expect("hdr");
        let n = encode_frame(&hdr, b"DATA", None, &mut wire).expect("enc");
        let rx_d = decode_frame(&wire[..n], None).expect("dec");
        let (ack_h, ack_p, b_commit) = b.prepare_ack_for(&rx_d, hi_meta).expect("ack");
        let na = encode_frame(&ack_h, &ack_p, None, &mut wire).expect("enc ack");
        if let Some(m) = b_commit {
            b.apply_committed_mcs(m);
        }
        let rx_a = decode_frame(&wire[..na], None).expect("dec ack");
        let _ = a.on_ack_received(&rx_a, hi_meta, hdr.seq, 500);
    }
    assert_eq!(a.current_mcs(), Mcs::OfdmQpsk);
    assert_eq!(b.current_mcs(), Mcs::OfdmQpsk);

    // A peer requesting disallowed Msk4m must NOT receive MCS_COMMIT.
    let mut bad_hdr = a.prepare_data_header(ROOT_ADDR, 4).expect("bad hdr");
    bad_hdr.peer_mcs_hint = Mcs::Msk4m;
    let n = encode_frame(&bad_hdr, b"DATA", None, &mut wire).expect("enc bad");
    let rx_bad = decode_frame(&wire[..n], None).expect("dec bad");
    let (ack_h, _, b_commit) = b.prepare_ack_for(&rx_bad, hi_meta).expect("ack bad");
    assert!(!ack_h.flags.has(FrameFlags::MCS_COMMIT));
    assert_eq!(b_commit, None);
    assert_eq!(b.current_mcs(), Mcs::OfdmQpsk);

    // Timeout step-down from OfdmQpsk skips disallowed Msk4m straight to Msk2m.
    assert_eq!(a.on_tx_timeout(), None);
    assert_eq!(a.on_tx_timeout(), Some(Mcs::Msk2m));
    assert_eq!(a.current_mcs(), Mcs::Msk2m);

    // 2. Low-latency MSK mask (2,3,4): climbs 2 -> 3 -> 4 and caps at Msk4m at 26 dB SNR.
    let mut cfg_msk = cfg_pkt;
    cfg_msk.mcs_policy = super::McsPolicy::from_mask(Mcs::MASK_LOW_LATENCY_MSK);
    let mut cfg_msk_b = cfg_msk;
    cfg_msk_b.node_addr = ROOT_ADDR;
    let mut ma = LinkController::new(cfg_msk, Mcs::Msk1mFec, 0);
    let mut mb = LinkController::new(cfg_msk_b, Mcs::Msk1mFec, 0);
    for _ in 0..10 {
        let hdr = ma.prepare_data_header(ROOT_ADDR, 4).expect("hdr");
        let n = encode_frame(&hdr, b"FAST", None, &mut wire).expect("enc");
        let rx_d = decode_frame(&wire[..n], None).expect("dec");
        let (ack_h, ack_p, commit) = mb.prepare_ack_for(&rx_d, hi_meta).expect("ack");
        let na = encode_frame(&ack_h, &ack_p, None, &mut wire).expect("enc ack");
        if let Some(m) = commit {
            mb.apply_committed_mcs(m);
        }
        let rx_a = decode_frame(&wire[..na], None).expect("dec ack");
        let _ = ma.on_ack_received(&rx_a, hi_meta, hdr.seq, 500);
    }
    assert_eq!(ma.current_mcs(), Mcs::Msk4m);
    assert_eq!(mb.current_mcs(), Mcs::Msk4m);

    // 3. Explicit full MSK+OFDM ladder (2..=7): climbs through Msk4m when enabled,
    //    and on a 10 dB fade from OfdmQpsk skips higher-floor Msk4m straight to Msk2m.
    let mut cfg_full = cfg_pkt;
    cfg_full.mcs_policy = super::McsPolicy::auto_range(Mcs::Msk1mFec, Mcs::Ofdm64Qam);
    let mut fa = LinkController::new(cfg_full, Mcs::Msk2m, 0);
    let mut fb = LinkController::new(
        LinkConfig {
            node_addr: ROOT_ADDR,
            ..cfg_full
        },
        Mcs::Msk2m,
        0,
    );
    let mut saw_msk4m = false;
    for _ in 0..8 {
        let hdr = fa.prepare_data_header(ROOT_ADDR, 4).expect("hdr");
        let n = encode_frame(&hdr, b"FULL", None, &mut wire).expect("enc");
        let rx_d = decode_frame(&wire[..n], None).expect("dec");
        let (ack_h, ack_p, commit) = fb.prepare_ack_for(&rx_d, hi_meta).expect("ack");
        let na = encode_frame(&ack_h, &ack_p, None, &mut wire).expect("enc ack");
        if let Some(m) = commit {
            fb.apply_committed_mcs(m);
        }
        let rx_a = decode_frame(&wire[..na], None).expect("dec ack");
        let _ = fa.on_ack_received(&rx_a, hi_meta, hdr.seq, 500);
        if fa.current_mcs() == Mcs::Msk4m {
            saw_msk4m = true;
        }
    }
    assert!(
        saw_msk4m,
        "explicit full mask 2..=7 must visit Msk4m on climb"
    );
    assert_eq!(fa.current_mcs(), Mcs::OfdmQpsk);

    // 10 dB fade from OfdmQpsk (12 dB floor): 26 -> 14 dB fast-attack, then normal EMA below 12 dB;
    // must step straight to Msk2m (9 dB) rather than uncoded Msk4m (14 dB floor).
    for _ in 0..5 {
        fa.record_rx_data(RxMeta {
            snr_db_q4: 10 * 16,
            ..RxMeta::default()
        });
    }
    assert!(fa.last_rx_snr_db() < Mcs::OfdmQpsk.min_snr_db());
    assert_eq!(fa.desired_mcs(), Mcs::Msk2m);
}

#[test]
fn mcs_mask_rejects_disallowed_commits_and_higher_floor_step_down() {
    let mut wire = [0u8; MAX_WIRE_LEN];
    let hi_meta = RxMeta {
        snr_db_q4: 26 * 16,
        ..RxMeta::default()
    };

    let mut cfg_a = LinkConfig::auto_full(0x1337, 0x0012);
    cfg_a.mcs_policy = super::McsPolicy::from_mask(Mcs::MASK_PACKET_DEFAULT);
    let mut cfg_b = cfg_a;
    cfg_b.node_addr = ROOT_ADDR;

    let mut node_a = LinkController::new(cfg_a, Mcs::OfdmQpsk, 0);
    let mut node_b = LinkController::new(cfg_b, Mcs::OfdmQpsk, 0);

    // Misconfigured peer forcing MCS_COMMIT for disallowed Msk4m in ACK -> None + no shift.
    let data_hdr = node_a.prepare_data_header(ROOT_ADDR, 4).expect("hdr");
    let n = encode_frame(&data_hdr, b"DATA", None, &mut wire).expect("enc");
    let rx_data = decode_frame(&wire[..n], None).expect("dec");
    let (mut ack_h, ack_p, _) = node_b.prepare_ack_for(&rx_data, hi_meta).expect("ack");
    ack_h.flags = FrameFlags(ack_h.flags.0 | FrameFlags::MCS_COMMIT);
    ack_h.peer_mcs_hint = Mcs::Msk4m;
    let na = encode_frame(&ack_h, &ack_p, None, &mut wire).expect("enc ack");
    let ack_reply = decode_frame(&wire[..na], None).expect("dec ack");
    assert_eq!(
        node_a.on_ack_received(&ack_reply, hi_meta, data_hdr.seq, 500),
        None
    );
    assert_eq!(node_a.current_mcs(), Mcs::OfdmQpsk);

    // Same for SACK carrying MCS_COMMIT for disallowed Msk4m -> None + no shift.
    let mut tx_win = node_a.begin_sack_burst(ROOT_ADDR, 1).expect("burst");
    let mut rx_win = SackRxWindow::new();
    let _ = rx_win.record_rx(tx_win.base_seq());
    let (mut sack_h, sack_p, _) = node_b
        .prepare_sack_for(0x0012, &rx_win, hi_meta, None, 26)
        .expect("sack");
    sack_h.flags = FrameFlags(sack_h.flags.0 | FrameFlags::MCS_COMMIT);
    sack_h.peer_mcs_hint = Mcs::Msk4m;
    let ns = encode_frame(&sack_h, &sack_p, None, &mut wire).expect("enc sack");
    let selective_reply = decode_frame(&wire[..ns], None).expect("dec sack");
    let (_, committed_mcs, _) =
        node_a.on_sack_received(&selective_reply, hi_meta, &mut tx_win, 500);
    assert_eq!(committed_mcs, None);
    assert_eq!(node_a.current_mcs(), Mcs::OfdmQpsk);

    // Mask with only {Msk4m (14 dB), OfdmQpsk (12 dB)}: fading below 12 dB on OfdmQpsk
    // must stay on OfdmQpsk rather than stepping down into higher-floor uncoded Msk4m.
    let mut cfg_45 = cfg_a;
    cfg_45.mcs_policy = super::McsPolicy::from_mask(Mcs::Msk4m.bit() | Mcs::OfdmQpsk.bit());
    let mut c45 = LinkController::new(cfg_45, Mcs::OfdmQpsk, 0);
    c45.record_rx_data(RxMeta {
        snr_db_q4: 10 * 16,
        ..RxMeta::default()
    });
    assert_eq!(c45.desired_mcs(), Mcs::OfdmQpsk);
}
