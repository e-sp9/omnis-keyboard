//! Regression tests for delayed pin writes, ADC acquisition intervals and
//! supply changes. A timestamp can be one tick early even without an ISR.
use omnis_core::{
    light::*,
    power::{Link as BusLink, Monitor, Reading, Source},
};

const T: u64 = 1_000_000;
const GEN: u32 = 73;

fn sample(kind: Measurement, mv: u16, at: u64) -> Sample {
    Sample {
        kind,
        mv: Some(Reading::mv(mv)),
        sampled_start_us: at,
        sampled_end_us: at + 100,
        supply_gen: GEN,
    }
}

fn permit(reading: Sample) -> Permit {
    Permit {
        sample: Some(reading),
        supply_gen: GEN,
        pf_high: true,
        usb: matches!(reading.kind, Measurement::Usb(_)),
        bus: true,
        calibrated: true,
        quiet: true,
        ..Permit::default()
    }
}

fn write(seq: &mut Sequencer, now: u64, p: Permit, latency: u64) -> Pins {
    seq.drive(&LAMP, now, true, 1000, p.gate(now), |_| {
        (true, now + latency)
    })
    .pins
}

#[test]
fn boot_and_replayed_cell_cannot_pass_tx_checks() {
    for kind in [Measurement::Rest, Measurement::Periodic] {
        assert_eq!(permit(sample(kind, 1500, T - 100)).gate(T), Gate::SHUT);
    }
    for kind in [Measurement::Tx, Measurement::Bench] {
        let cell = permit(sample(kind, 1150, T - 100));
        let mut s = Sequencer::new(0);
        for tick in [0, 1310, 1311, 1344] {
            let now = T + tick * 1_000_000 / 32_768;
            assert_eq!(cell.gate(now).sampled, T - 100);
            let pins = write(&mut s, now, cell, 0);
            assert!(pins.enable && pins.ticks == 0 && s.strict());
        }
        assert_eq!(write(&mut s, T + 61_000, cell, 0), Pins::DARK);
    }
}

#[test]
fn each_boundary_uses_write_completion_and_start_of_next_acquisition() {
    for (kind, mv) in [
        (Measurement::Tx, 1150),
        (Measurement::Bench, 1150),
        (Measurement::Usb(Source::Qualified), 4915),
    ] {
        let at = |start| permit(sample(kind, mv, start));
        let mut seq = Sequencer::new(0);
        assert!(write(&mut seq, T, at(T - 100), 500).enable);
        let rise = T + 500;
        assert_eq!(seq.rise(), Some(rise));
        let settle = rise + guarded(40_000);
        assert!(settle >= rise + 40_031);
        assert_eq!(seq.sample_due(&LAMP), Some(settle));
        let early = T + 1320 * 1_000_000 / 32_768;
        assert_eq!(early - rise, 39_783);
        assert_eq!(write(&mut seq, early + 100, at(early), 0).ticks, 0);
        // Completion is late enough, acquisition start is not.
        assert_eq!(write(&mut seq, settle + 120, at(settle - 1), 0).ticks, 0);
        let first = settle + 150;
        assert_eq!(write(&mut seq, first, at(settle), 500).ticks, 1000);
        let pulse = first + 500;
        let check = pulse + guarded(1_000);
        assert!(check >= pulse + 1_031);
        assert_eq!(seq.sample_due(&LAMP), Some(check));
        for stale in [settle, first + 1_000, pulse + 1_000, check - 1] {
            assert_eq!(write(&mut seq, check + 100, at(stale), 0).ticks, 1000);
            assert!(seq.strict());
        }
        write(&mut seq, check + 101, at(check), 0);
        assert!(!seq.strict());
        let off = 2 * T;
        seq.drive(&LAMP, off, false, 0, Gate::SHUT, |_| (true, off + 500));
        let restart = off + 500 + guarded(350_000);
        assert!(restart >= off + 500 + 350_031);
        for now in [2_350_006, off + 500 + 350_000, restart - 1] {
            assert_eq!(write(&mut seq, now, at(now - 100), 0), Pins::DARK)
        }
        assert!(write(&mut seq, restart, at(restart - 100), 0).enable)
    }
}

#[test]
fn a_failed_pwm_start_cannot_commit_a_pulse() {
    let mut seq = Sequencer::new(0);
    write(
        &mut seq,
        T,
        permit(sample(Measurement::Tx, 1300, T - 100)),
        0,
    );
    let late = T + 42_000;
    let step = seq.drive(&LAMP, late, true, 1000, Gate::OPEN, |pins| {
        assert_eq!(pins.ticks, 1000);
        (false, late + 500)
    });
    assert!(!step.shown && !seq.lit() && !seq.strict());
    assert_eq!(step.pins, Pins::DARK);
    assert_eq!(
        write(
            &mut seq,
            late + 350_000,
            permit(sample(Measurement::Tx, 1300, late)),
            0
        ),
        Pins::DARK
    )
}

#[test]
fn renewed_eligibility_needs_a_complete_acquisition_in_one_generation() {
    for kind in [
        Measurement::Tx,
        Measurement::Bench,
        Measurement::Usb(Source::Qualified),
    ] {
        let s = sample(kind, 5000, T);
        let fresh = permit(s);
        assert!(fresh.gate(T + 100).start);
        assert!(!s.current(T + 99, GEN));
        assert!(
            !Sample {
                sampled_end_us: T - 1,
                ..s
            }
            .current(T + 100, GEN)
        );
        // A supply IRQ during DMA, after the previous level check, or
        // while publishing, including a brief unplug/replug.
        for change in [1, 2] {
            let generation = GEN + change;
            assert!(!s.current(T + 100, generation));
            let irq = Permit {
                supply_gen: generation,
                ..fresh
            };
            assert_eq!(irq.gate(T + 100), Gate::SHUT);
            let after = Sample {
                supply_gen: generation,
                ..sample(kind, 5000, T + 110)
            };
            assert!(
                Permit {
                    sample: Some(after),
                    ..irq
                }
                .gate(T + 210)
                .start
            );
        }
        for invalid in [
            Permit {
                transition: true,
                ..fresh
            },
            Permit {
                usb: !fresh.usb,
                ..fresh
            },
            Permit {
                suspended: true,
                ..fresh
            },
        ] {
            assert_eq!(invalid.gate(T + 100), Gate::SHUT)
        }
    }
    let cell = permit(sample(Measurement::Tx, 1300, T));
    assert_eq!(
        Permit {
            pf_high: false,
            ..cell
        }
        .gate(T + 100),
        Gate::SHUT
    );
}

#[test]
fn last_vbus_sample_at_write_wins_without_an_intervening_cut() {
    let kind = Measurement::Usb(Source::Qualified);
    let mut w = BusWatch::new();
    let before = permit(sample(kind, 5000, T));
    let old = w.observe(Some(MEASURED), Some(Reading::mv(5000)), false, false);
    assert!(old.start && before.gate(T + 100).start);
    let low = MEASURED.start - 1;
    let update = w.observe(Some(MEASURED), Some(Reading::mv(low)), false, false);
    assert!(!update.start && !update.off);
    let latest = permit(sample(kind, low, T + 100));
    assert_eq!(latest.supply_gen, before.supply_gen);
    for p in [
        latest,
        Permit {
            calibrated: false,
            ..before
        },
        Permit {
            bus: false,
            ..before
        },
    ] {
        assert_eq!(write(&mut Sequencer::new(0), T + 200, p, 0), Pins::DARK);
    }
}

#[test]
fn qualified_source_drops_on_the_second_low_or_miss() {
    // Without a test load there is no retry: the lamp and D+ each count
    // two lows in a row, a missed reading counting as one.
    for (mv, late) in [
        (Some(MEASURED.start - 1), false),
        (None, false),
        (Some(4950), true),
    ] {
        let reading = if late { None } else { mv.map(Reading::mv) };
        let mut w = BusWatch::new();
        assert!(!w.observe(Some(MEASURED), reading, true, true).off);
        assert!(w.observe(Some(MEASURED), reading, true, true).off);
    }
    let mut m = Monitor::default();
    assert_eq!(m.observe(Source::Qualified, None, false), BusLink::Keep);
    assert_eq!(
        m.observe(Source::Qualified, Some(Reading::mv(4625)), false),
        BusLink::Disconnect
    );
    for other in [Source::Unknown, Source::Detached] {
        assert_eq!(
            Monitor::default().observe(other, Some(Reading::mv(5000)), false),
            BusLink::Disconnect
        );
    }
}

#[test]
fn falling_edge_after_watch_snapshot_never_retires_the_optical_wait() {
    for now in [50_000, u64::from(u32::MAX) - 2] {
        let fell = now + 31;
        assert_eq!(dark_elapsed(now, fell), 0);
        for elapsed in [0, 31, 349_999, 350_000, guarded(350_000) - 1] {
            assert!(dark_elapsed(fell + elapsed, fell) < OPTICAL_AFTER_LIGHT_US)
        }
        assert_eq!(
            dark_elapsed(fell + guarded(350_000), fell),
            OPTICAL_AFTER_LIGHT_US
        );
    }
}

fn left(usb: bool) -> Light {
    let mut l = Light::new(
        false,
        &LAMP,
        Boot {
            reset: Reset::Fault,
            lit: false,
            usb,
            mv: Some(1149),
        },
    );
    l.bus(usb);
    l.quiet(true);
    l
}

#[test]
fn low_cache_does_not_drop_profile_and_an_old_answer_cannot_start_its_replacement() {
    let mut l = left(false);
    l.pressed(Key::Profile, 2010);
    l.link(
        Link {
            profile: 1,
            ..Link::START
        },
        2010,
    );
    assert!(!l.poll(2010).power);
    let id = l.request_id().unwrap();
    l.cell(Some(1300), Some(id));
    assert!(l.poll(2011).power);
    let mut l = left(false);
    for profile in [1, 2] {
        l.pressed(Key::Profile, 2010);
        l.link(
            Link {
                profile,
                ..Link::START
            },
            2010,
        );
        assert!(!l.poll(2010).power);
    }
    let next = l.request_id().unwrap();
    assert_ne!(id, next);
    l.cell(Some(1300), Some(id));
    assert!(!l.poll(2011).power);
    l.cell(Some(1149), Some(next));
    assert!(!l.poll(2012).power && !l.wants_cell());
}

#[test]
fn disconnect_ends_the_peer_flash_and_remaining_blinks() {
    let mut l = left(true);
    l.peer_battery(true);
    assert!(l.poll(2000).power);
    assert_eq!(l.poll(2040).level, DIM);
    l.peer_battery(false);
    for t in [2050, 2120, 2520, 3000, 3080, 602000] {
        assert!(!l.poll(t).power && !l.showing_peer())
    }
    l.peer_battery(true);
    assert!(l.poll(602001).power);
}

#[test]
fn require_tx_and_an_adc_burst_finishing_before_packet_end() {
    // A 1M packet with 12 bytes after the access address: END at +136 µs.
    assert!(tx_window(1000, 1040, 1136, 1096));
    for (ready, addr, end, adc) in [
        (1000, 1100, 1180, 1096),
        (1000, 1040, 1096, 1096),
        (1000, 1024, 1044, 1045),
        (1000, 1040, u32::MAX, 1096),
        (1000, u32::MAX, 1136, 1096),
        (1000, 1040, 1136, u32::MAX),
        (1000, 1040, 1136, 995),
        (u32::MAX, 40, 136, 96),
        // Shorter than eight 10 µs acquisitions, or longer than eight
        // conversions can take: not the configured burst.
        (1000, 1040, 1136, 1042),
        (1000, 1040, 1136, 1078),
        (1000, 1040, 1136, 1101),
    ] {
        assert!(!tx_window(ready, addr, end, adc));
    }
    assert!(tx_window(1000, 1040, 1136, 1079));
    assert!(tx_window(1000, 1040, 1136, 1100));
}
#[test]
fn burst_fits_long_packets_at_both_phys_and_never_an_empty_pdu() {
    // (PHY, µs to the access address, µs per byte after it)
    for (phy, address, byte) in [("1M", 40, 8), ("2M", 24, 4)] {
        // From the PDU header to the CRC: 2 + payload + 3 bytes.
        for payload in 0..=40u32 {
            let end = 1000 + address + byte * (2 + payload + 3);
            for burst in TX_BURST_US.0..=TX_BURST_US.1 {
                let ok = tx_window(1000, 1000 + address, end, 1000 + burst);
                assert_eq!(ok, 1000 + burst < end, "{phy} {payload} {burst}");
            }
        }
        // An empty PDU ends no later than the eight acquisitions alone, so
        // every real burst, which adds the conversions, ends after it.
        let empty = address + byte * 5;
        assert!(empty <= 8 * 10, "{phy}");
        for burst in 8 * 10..=TX_BURST_US.1 {
            assert!(!tx_window(1000, 1000 + address, 1000 + empty, 1000 + burst));
        }
        // A typical 96 µs burst fits from 8 bytes after the address at
        // 1M and 19 at 2M.
        let fits = (1..64).find(|n| address + byte * n > 96).unwrap();
        assert_eq!(fits, if phy == "1M" { 8 } else { 19 });
    }
    // Eight 10 µs acquisitions and eight conversions under 2 µs each,
    // with one timer tick either way.
    assert_eq!(TX_BURST_US, (8 * 10 - 1, 8 * (10 + 2) + 4));
}
