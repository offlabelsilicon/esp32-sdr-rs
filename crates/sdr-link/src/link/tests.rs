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
