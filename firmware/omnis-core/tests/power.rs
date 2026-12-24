use omnis_core::calibration::Gains;
use omnis_core::power::*;
const fn r(mv: u16) -> Reading {
    Reading::mv(mv)
}
fn supply(usb: bool) -> Supply {
    Supply {
        usb,
        ready: usb,
        pf_high: true,
        attached: false,
        transition: false,
        suspended: false,
    }
}
fn stop(usb: bool) -> Stop {
    let v = r(if usb { 4834 } else { 0 });
    Stop {
        supply: supply(usb),
        source: Source::Qualified,
        previous: Some(v),
        age: 5279,
        before: v,
        after: v,
        first: r(if usb { 3146 } else { 2731 }),
        last: r(if usb { 3146 } else { 2750 }),
        sensor: r(SENSOR_MV.0),
        cycles: 468,
    }
}
#[test]
fn only_periodic_cell_telemetry_can_enable_the_divider_on_usb() {
    use omnis_core::light::Measurement::*;
    for kind in [Bench, Rest, Tx, Periodic] {
        assert!(kind.allows_adc_en(supply(false)));
        assert_eq!(kind.allows_adc_en(supply(true)), kind == Periodic);
        for usb in [false, true] {
            assert!(!kind.allows_adc_en(Supply {
                transition: true,
                ..supply(usb)
            }));
            assert!(!kind.allows_adc_en(Supply {
                suspended: true,
                ..supply(usb)
            }));
        }
        assert!(!kind.allows_adc_en(Supply {
            pf_high: false,
            ..supply(false)
        }));
    }
    assert!(!Usb(Source::Qualified).allows_adc_en(supply(true)));
}

#[test]
fn battery_limits_require_consecutive_valid_samples() {
    let mut b = Battery::default();
    for _ in 0..2 {
        assert!(b.update(1100, false).unwrap() > 5);
    }
    assert_eq!(b.update(1101, false), Some(5));
    assert_eq!(b.update(1150, false), Some(30));
    for _ in 0..2 {
        b.update(1100, false);
    }
    assert_eq!(b.update(1100, false), Some(0));
    assert_eq!(b.update(1100, true), Some(5));
    assert_eq!(b.update(0, true), None);
    assert_ne!(b.update(1100, false), Some(0));
}
#[test]
fn nominal_channels_and_saturation() {
    assert_eq!(Channel::System.mv(3072), Some(2700));
    assert_eq!(Channel::Sensor.mv(1623), Some(1900));
    assert_eq!(Channel::Battery.mv(2500), Some(1100));
    assert_eq!(Channel::Usb.mv(1418), Some(4627));
    assert_eq!(Channel::Usb.mv(4095), None);
}
#[test]
fn both_sides_of_usb_rise_even_before_detect() {
    let b = stop(false);
    assert!(b.valid());
    assert!(
        !Stop {
            before: r(120),
            ..b
        }
        .valid()
    );
    assert!(!Stop { after: r(120), ..b }.valid());
    assert!(!Stop { after: r(21), ..b }.valid());
    assert!(
        Stop {
            before: r(99),
            after: r(119),
            ..b
        }
        .valid()
    );
}
#[test]
fn pre_cut_and_write_reserve_are_distinct() {
    let b = stop(false);
    assert!(!Stop { cycles: 469, ..b }.valid());
    assert!(!Stop { last: r(2749), ..b }.valid());
    assert!(b.hold(14, r(2750), 12));
    assert!(!b.hold(500, r(2750), 12));
    assert!(!b.hold(14, r(2550), 12));
    assert!(!b.hold(14, r(2750), 100));
    let usb = stop(true);
    assert!(usb.valid());
    assert!(usb.hold(100, r(3211), 12));
    assert!(
        !Stop {
            supply: Supply {
                pf_high: false,
                ..usb.supply
            },
            ..usb
        }
        .hold(0, r(3333), 0)
    );
}
#[test]
fn static_gate_connects_and_holds_from_the_keep_limit() {
    let burst = |v: u16, odd: Option<u16>| {
        let mut b = [Some(r(v)); CONNECT_SAMPLES];
        b[3] = odd.map(r);
        b
    };
    let (keep, max) = (VBUS_KEEP_MV, VBUS_MAX_MV);
    assert_eq!((keep, max, CONNECT_SAMPLES), (4630, 5214, 8));
    let q = |b| Source::qualify(true, b);
    assert_eq!(q(burst(keep, Some(keep))), Source::Qualified);
    assert_eq!(q(burst(max, Some(max))), Source::Qualified);
    assert_eq!(q(burst(5000, Some(keep - 1))), Source::Unknown);
    assert_eq!(q(burst(5000, Some(max + 1))), Source::Unknown);
    assert_eq!(q(burst(5000, None)), Source::Unknown);
    // No calibration, no D+, however good the readings look.
    assert_eq!(
        Source::qualify(false, burst(5000, Some(5000))),
        Source::Unknown
    );
    // Connecting never needs less than holding: every reading that can
    // pass the burst is one the monitor keeps, and none below the keep
    // limit passes.
    for v in 4000..=5400 {
        let window = (keep..=max).contains(&v);
        assert_eq!(q([Some(r(v)); CONNECT_SAMPLES]), {
            if window {
                Source::Qualified
            } else {
                Source::Unknown
            }
        });
        assert_eq!(Source::Qualified.keep(r(v)), window);
        let mut m = Monitor::default();
        let held = (0..3).all(|_| m.observe(Source::Qualified, Some(r(v)), false) == Link::Keep);
        assert_eq!(held, window, "{v}");
        for other in [Source::Unknown, Source::Detached] {
            assert!(!other.keep(r(v)));
            let mut m = Monitor::default();
            assert_eq!(m.observe(other, Some(r(v)), false), Link::Disconnect);
        }
    }
}
#[test]
fn usb_limits_follow_the_board_formula() {
    // The board's limit for a step of `ma` in 0.1 µV: 4,350 mV, 103.5423
    // mV of reading error after calibration, 11.558 mV of fall at 1 V/s,
    // the step through 4.100 Ω (host and cable up to 2.500 Ω, board and
    // harness up to 0.590 Ω, 1.010 Ω more on the board), 51 mV of further
    // drop and 1 mV for rounding.
    let limit = |ma_x100: u64| -> u64 {
        43_500_000 + 1_035_423 + 115_580 + ma_x100 * 4_100 / 10 + 510_000 + 10_000
    };
    let mv = |v: u64| v.div_ceil(10_000);
    // D+ keep at 27.5 mA: 4,629.8503 mV, so 4,630 mV.
    assert_eq!(limit(2_750), 46_298_503);
    // That step counts the radio at 0 dBm at most.
    const { assert!(TX_POWER_DBM <= 0) };
    assert_eq!(u64::from(VBUS_KEEP_MV), mv(limit(2_750)));
    // A reading of 4,629.8503 mV, or anything else below 4,630 mV, fails.
    assert!(u64::from(VBUS_KEEP_MV - 1) * 10_000 < limit(2_750));
    // Optical start with D+ attached, 77.92 mA: 4,836.5723 mV. The board
    // keeps 4,839 mV.
    assert_eq!(limit(7_792), 48_365_723);
    assert_eq!(SENSOR_START_MV, 4839);
    assert!(u64::from(SENSOR_START_MV) >= mv(limit(7_792)));
    // The lamp: 37.5 mA to start, 4,670.8503 mV, and 30.5 mA lit,
    // 4,642.1503 mV.
    let l = omnis_core::light::MEASURED;
    assert_eq!((limit(3_750), limit(3_050)), (46_708_503, 46_421_503));
    assert_eq!(
        (u64::from(l.start), u64::from(l.keep)),
        (mv(limit(3_750)), mv(limit(3_050)))
    );
    assert_eq!((l.start, l.keep), (4671, 4643));
    // The lamp's own limits stay above the keep limit, so it goes dark
    // before D+ drops.
    const { assert!(omnis_core::light::MEASURED.keep > VBUS_KEEP_MV) };
    // The stop window and the top of every window.
    assert_eq!((STOP_VBUS_MV, VBUS_MAX_MV), ((4834, 5214), 5214));
}
#[test]
fn usb_limits_compare_the_exact_value() {
    // The review's case: calibration code 1532, nominal 4,999 mV, tester
    // 4,956 mV. Code 1431 is 4,629.448 mV after the gain. Rounding twice
    // read it as 4,630 mV.
    let g = Gains::derive(false, [3300, 4999, 1300, 0], [3300, 4956, 1300, 0]).unwrap();
    let ppm = g.ppm(Channel::Usb);
    assert_eq!(ppm, 991_398);
    let v = Reading::convert(Channel::Usb, 1431, ppm).unwrap();
    assert_eq!((v.floor(), v.ceil()), (4629, 4630));
    assert!(!v.at_least(4630) && v.at_most(4630));
    // Around the keep limit, at this gain and at the gain bounds, the last
    // refused code and the first accepted one, exactly.
    for ppm in [940_000, 991_398, 1_000_000, 1_060_000] {
        let exact = |c: i16| u128::from(c as u16) * 13_366 * u128::from(ppm);
        let unit = 4096 * 1_000_000u128;
        let first = (0..4095i16)
            .find(|&c| exact(c) >= u128::from(VBUS_KEEP_MV) * unit)
            .unwrap();
        for (code, ok) in [(first - 1, false), (first, true)] {
            let v = Reading::convert(Channel::Usb, code, ppm).unwrap();
            assert_eq!(vbus_ok(v), ok, "{ppm} {code}");
            assert_eq!(Source::Qualified.keep(v), ok);
            assert_eq!(supply(true).flash_ok(r(2781), v, true), ok);
            assert_eq!(
                Source::qualify(true, [Some(v); CONNECT_SAMPLES]) == Source::Qualified,
                ok
            );
        }
    }
}
#[test]
fn readings_never_round_in_their_own_favour() {
    // Each comparison equals the exact product compared with the limit,
    // for every code, channel and a spread of gains.
    for c in omnis_core::calibration::CHANNELS {
        let (num, den) = c.scale();
        for ppm in [940_000u32, 990_596, 1_000_000, 1_031_217, 1_060_000] {
            for code in 0..4095i16 {
                let v = Reading::convert(c, code, ppm).unwrap();
                let n = u128::from(code as u16) * u128::from(num) * u128::from(ppm);
                let d = u128::from(den) * 4096 * 1_000_000;
                for t in [
                    v.floor(),
                    v.floor() + 1,
                    v.ceil(),
                    v.ceil().saturating_sub(1),
                ] {
                    let limit = u128::from(t) * d;
                    assert_eq!(v.at_least(t), n >= limit);
                    assert_eq!(v.at_most(t), n <= limit);
                }
                assert!(v.ceil() - v.floor() <= 1);
                assert_eq!(v.floor() == v.ceil(), n % d == 0);
            }
        }
    }
    assert_eq!(Reading::convert(Channel::Usb, 4095, 1_000_000), None);
    assert_eq!(Reading::convert(Channel::Usb, -33, 1_000_000), None);
    assert_eq!(Reading::convert(Channel::Usb, -1, 1_000_000), Some(r(0)));
    // The cell's mean of eight codes, rounded down once.
    let sum = 8 * 3409 + 3;
    let m = Reading::mean(Channel::Battery, sum, 8, 1_000_000).unwrap();
    assert_eq!(u32::from(m.floor()), sum * 1802 / (4096 * 8));
}
#[test]
fn sensor_start_on_attached_usb_needs_4839() {
    let usb = Supply {
        attached: true,
        ..supply(true)
    };
    assert_eq!(SENSOR_START_MV, 4839);
    assert!(!Source::Unknown.start(usb, r(5100)));
    assert!(!Source::Detached.start(usb, r(5100)));
    assert!(!Source::Qualified.start(usb, r(4838)));
    assert!(Source::Qualified.start(usb, r(4839)));
    assert!(Source::Qualified.start(usb, r(5214)));
    assert!(!Source::Qualified.start(usb, r(5215)));
    // Without D+ only the supply state matters.
    assert!(Source::Unknown.start(supply(true), r(4700)));
    assert!(Source::Unknown.start(supply(false), r(0)));
}
#[test]
fn condition_b_needs_fresh_unbroken_supply() {
    let u = stop(true);
    assert!(u.valid());
    assert!(
        !Stop {
            previous: None,
            ..u
        }
        .valid()
    );
    assert!(!Stop { age: 5280, ..u }.valid());
    assert!(
        !Stop {
            source: Source::Unknown,
            ..u
        }
        .valid()
    );
    assert!(
        !Stop {
            first: r(3145),
            ..u
        }
        .valid()
    );
    assert!(
        !Stop {
            after: r(4833),
            ..u
        }
        .valid()
    );
    assert!(
        !Stop {
            before: r(5215),
            ..u
        }
        .valid()
    );
    let (lo, hi) = SENSOR_MV;
    assert!(
        !Stop {
            sensor: r(hi + 1),
            ..u
        }
        .valid()
    );
    assert!(Stop { sensor: r(hi), ..u }.valid());
    assert!(
        !Stop {
            sensor: r(lo - 1),
            ..u
        }
        .valid()
    );
    assert!(Stop { sensor: r(lo), ..u }.valid());
}
#[test]
fn simultaneous_flags_require_clear_readback_then_new_event() {
    for (resume, sof) in [(false, true), (true, false)] {
        let mut s = Suspend::default();
        assert!(s.observe(true, true, true));
        assert!(s.asleep);
        assert!(s.observe(false, false, true));
        assert!(s.asleep);
        assert!(!s.observe(false, false, false));
        assert!(s.asleep);
        s.observe(false, resume, sof);
        assert!(!s.asleep);
    }
}
#[test]
fn every_word_rechecks_deadline() {
    let mut slack = 290;
    for _ in 0..3 {
        assert!(word_fits(slack));
        slack -= 45
    }
    assert!(!word_fits(slack));
    assert!(!word_fits(199));
    assert!(word_fits(200));
    assert!(timely(100));
    assert!(!timely(101));
}
#[test]
fn erase_requires_new_supply_and_no_suspend() {
    let keep = VBUS_KEEP_MV;
    assert!(supply(true).flash_ok(r(2781), r(keep), true));
    assert!(!supply(true).flash_ok(r(2781), r(keep - 1), true));
    assert!(supply(true).flash_ok(r(2781), r(5214), true));
    assert!(!supply(true).flash_ok(r(2781), r(5215), true));
    assert!(!supply(true).flash_ok(r(2780), r(5000), true));
    assert!(!supply(false).flash_ok(r(2740), r(0), true));
    assert!(supply(false).flash_ok(r(2741), r(0), true));
    assert!(!supply(false).flash_ok(r(2741), r(120), true));
    assert!(
        !Supply {
            suspended: true,
            ..supply(true)
        }
        .flash_ok(r(3300), r(5000), true)
    );
    // No USB flash work on the normal images without a sealed record. On
    // battery the voltage check and, on the left, the comparator stand.
    assert!(!supply(true).flash_ok(r(3300), r(5000), false));
    assert!(supply(false).flash_ok(r(2741), r(0), false));
}

#[test]
fn zero_offsets_valid_but_faults_are_not() {
    for c in omnis_core::calibration::CHANNELS {
        for raw in -32..=0 {
            assert_eq!(c.mv(raw), Some(0))
        }
        for raw in [i16::MIN, -33, 4095, i16::MAX] {
            assert_eq!(c.mv(raw), None)
        }
    }
}
#[test]
fn calibration_is_side_specific_and_sealed() {
    use omnis_core::calibration::*;
    let g = Gains::derive(true, [3200, 4850, 1250, 1850], [3300, 5000, 1300, 1900]).unwrap();
    for (i, c) in CHANNELS.into_iter().enumerate() {
        let (m, want) = (
            [3200u64, 4850, 1250, 1850][i],
            [3300u64, 5000, 1300, 1900][i],
        );
        assert_eq!(u64::from(g.ppm(c)), (want * 1_000_000 + m / 2) / m)
    }
    // The optical reference must lie where a good rail can read.
    let (lo, hi) = SENSOR_REFERENCE_MV;
    assert_eq!((lo, hi), (1838, 1962));
    let at = |v: u16| {
        Gains::derive(true, [3200, 4850, 1250, 1900], [3300, 5000, 1300, v.into()]).is_some()
    };
    assert!(at(lo) && at(hi) && !at(lo - 1) && !at(hi + 1));
    let words = g.encode(true);
    assert_eq!(Gains::decode(true, words), Some(g));
    assert_eq!(Gains::decode(false, words), None);
    for i in 0..WORDS {
        for bit in 0..32 {
            let mut bad = words;
            bad[i] ^= 1 << bit;
            assert_eq!(Gains::decode(true, bad), None)
        }
    }
    assert!(Gains::derive(true, [3200, 4850, 1250, 0], [3300, 5000, 1300, 1900]).is_none());
    assert!(Gains::derive(true, [3000, 4850, 1250, 1850], [3300, 5000, 1300, 1900]).is_none());
    assert!(Gains::derive(false, [3200, 4850, 1250, 0], [3300, 5000, 1300, 0]).is_some());
    assert!(!recalibrate(100, 139));
    assert!(recalibrate(100, 140));
    assert!(recalibrate(30, -10))
}
#[test]
fn usb_gate_waits_for_an_operation_after_removal() {
    let mut g = OpticalGate::default();
    assert!(!g.update(true, true));
    assert!(!g.update(false, false));
    assert!(g.update(false, true));
    assert!(g.update(false, false));
    assert!(!g.update(true, false));
    assert!(!g.update(false, false))
}
#[test]
fn consecutive_low_and_deadline_drop_d_plus() {
    let mut m = Monitor::default();
    let src = Source::Qualified;
    assert_eq!(m.observe(src, None, false), Link::Keep);
    assert_eq!(m.observe(src, None, false), Link::Disconnect);
    let mut m = Monitor::default();
    let low = Some(r(VBUS_KEEP_MV - 1));
    let keep = Some(r(VBUS_KEEP_MV));
    assert_eq!(m.observe(src, low, false), Link::Keep);
    assert_eq!(m.observe(src, Some(r(5000)), false), Link::Keep);
    assert_eq!(m.observe(src, low, false), Link::Keep);
    assert_eq!(m.observe(src, low, false), Link::Disconnect);
    assert_eq!(m.observe(src, Some(r(5000)), true), Link::Disconnect);
    // Without the test load there is no dropout retest above the floor.
    assert_eq!(m.observe(src, Some(r(4700)), false), Link::Keep);
    assert_eq!(m.observe(src, keep, false), Link::Keep);
    assert_eq!(m.observe(src, keep, false), Link::Keep);
    assert_eq!(m.observe(src, Some(r(5215)), false), Link::Disconnect);
}

#[test]
fn elapsed_and_sample_age_include_the_slowest_clock() {
    let b = Stop {
        last: r(2787),
        ..stop(false)
    };
    assert!(b.hold(210, r(2787), 15));
    assert!(!b.hold(210, r(2787), 45));
    assert!(!b.hold(u32::MAX, r(2787), 0));
    assert!(!b.hold(0, r(2787), u32::MAX));
}

#[test]
fn store_deadline_preserves_both_voltage_limits_across_wrap() {
    let cut = u32::MAX - 149;
    let start = cut - 100;
    let b = Stop {
        last: r(2787),
        ..stop(false)
    };
    // Cut voltage dominates when the sample is late, live voltage when early.
    for sample_offset in [0, 100, 172, 173, 180, 217, 218] {
        let sampled = cut.wrapping_add(sample_offset);
        let window = b.store_window(start, 19_744, cut, sampled, r(2787));
        for age in 0..=220 {
            let now = sampled.wrapping_add(age);
            assert_eq!(
                window.is_some_and(|w| w.allows(now)),
                age <= 44 && sample_offset + age <= 217
            );
        }
    }
    let window = b.store_window(start, 130, cut, cut + 10, r(2787)).unwrap();
    assert!(window.allows(cut + 30));
    assert!(!window.allows(cut + 31));
    assert!(b.store_window(start, 109, cut, cut + 10, r(2787)).is_none());
}
#[test]
fn detached_close_requires_usb_voltage_and_both_system_samples() {
    let b = Stop {
        source: Source::Detached,
        ..stop(true)
    };
    assert!(b.valid());
    assert!(
        !Stop {
            first: r(3145),
            ..b
        }
        .valid()
    );
    assert!(!Stop { last: r(3145), ..b }.valid());
    assert!(
        !Stop {
            previous: Some(r(4833)),
            ..b
        }
        .valid()
    );
    assert!(
        !Stop {
            before: r(4833),
            ..b
        }
        .valid()
    );
    assert!(
        !Stop {
            after: r(4833),
            ..b
        }
        .valid()
    );
    assert!(
        !Stop {
            supply: Supply {
                attached: true,
                ..b.supply
            },
            ..b
        }
        .valid()
    );
    assert!(
        !Stop {
            supply: Supply {
                pf_high: false,
                ..b.supply
            },
            ..b
        }
        .valid()
    );
    assert!(
        !Stop {
            supply: Supply {
                usb: false,
                ..b.supply
            },
            ..b
        }
        .valid()
    );
}

#[test]
fn inverted_deadline_matches_direct_voltage_budget() {
    // Independent forward calculation. Exercise the 31/34 mV boundary,
    // both clock rounding directions and the strict 2360 mV floor.
    for usb in [false, true] {
        for last in [2750, 2787, 2830, 2831, 3113, 3146, 3333] {
            let b = Stop {
                last: r(last),
                ..stop(usb)
            };
            let worst = |v: u16| i64::from(v) * 1000 - if v <= 2830 { 31000 } else { 34000 };
            let at_cut = worst(last) - if usb { 5 * 25760 } else { 5 * 3800 };
            let finish = |t: u32| i64::from(((t + 1) * 100).div_ceil(92)) + 55;
            for elapsed in 0..=512 {
                let planned = at_cut - 25 * 3800 - (finish(elapsed) - 25) * 1056;
                for (age, fresh) in [
                    (0, 2590),
                    (27, 2717),
                    (27, 2718),
                    (44, 2787),
                    (45, 2787),
                    (15, last),
                ] {
                    let live = worst(fresh) - finish(age) * 3800;
                    assert_eq!(
                        b.hold(elapsed, r(fresh), age),
                        at_cut >= 2_700_000 && planned > 2_360_000 && live > 2_360_000
                    );
                }
            }
        }
    }
}

#[test]
fn sensor_reading_uses_the_143_over_1143_divider() {
    let (low, total) = SENSOR_DIVIDER;
    assert_eq!((low, total), (143, 1143));
    assert!((f64::from(low) / f64::from(total) - 0.125_109_36).abs() < 1e-8);
    // Independent of the implementation: 0.6 V full scale at the pin,
    // through the divider ratio 143/1143, rounded to the nearest mV.
    let ratio = 143.0 / 1143.0;
    let lsb = 600.0 / 4096.0 / ratio;
    let mut last = 0;
    for raw in 0..4095i16 {
        let mv = Channel::Sensor.mv(raw).unwrap();
        assert_eq!(f64::from(mv), (f64::from(raw) * lsb).round(), "{raw}");
        assert!(mv >= last && mv - last <= 2);
        last = mv;
    }
    assert_eq!(Channel::Sensor.mv(4094), Some(4793));
    // Each window edge falls on a code within one step of the true voltage.
    for edge in [100, 1745, 1769, 1842, 1958, 2029, 2081, 2100] {
        let code = (0..4095i16)
            .find(|&r| Channel::Sensor.mv(r).unwrap() >= edge)
            .unwrap();
        assert!(Channel::Sensor.mv(code - 1).unwrap() < edge);
        assert!(
            (f64::from(code) * lsb - f64::from(edge)).abs() < lsb,
            "{edge}"
        );
    }
    // A true rail voltage reads back to within 1 mV across the 1.9 V
    // regulator tolerance without converter errors.
    let read = |true_mv: f64| Channel::Sensor.mv((true_mv / lsb).round() as i16).unwrap();
    for true_mv in [1769, 1842, 1900, 1958, 2029, 2100] {
        assert!(read(f64::from(true_mv)).abs_diff(true_mv) <= 1, "{true_mv}");
    }
}
#[test]
fn acquisition_time_covers_each_source_resistance() {
    // Nordic SAADC table: acquisition time in us, largest source in kohm.
    let limit = |us: u8| {
        [(3, 10), (5, 40), (10, 100), (15, 200), (20, 400), (40, 800)]
            .into_iter()
            .find(|&(t, _)| t == us)
            .map(|(_, k)| f64::from(k) * 1e3)
            .unwrap()
    };
    assert_eq!(Channel::Battery.acquisition_us(), 10);
    assert_eq!(Channel::Sensor.acquisition_us(), 20);
    assert_eq!(Channel::System.acquisition_us(), 3);
    assert_eq!(Channel::Usb.acquisition_us(), 3);
    // The cell input without a buffer: divider and series resistor. The
    // former 3 us covers only 10 kohm.
    let cell: f64 = 37_989.0;
    assert!(limit(Channel::Battery.acquisition_us()) / cell > 2.63);
    assert!(limit(3) < cell);
    // The sensor divider seen from AIN1, about 125.1 kohm.
    let rail: f64 = 125_109.0;
    assert!(limit(Channel::Sensor.acquisition_us()) >= rail);
}
#[test]
fn left_blocks_flash_below_pof_and_right_keeps_it_off() {
    // POFCON: POF on, THRESHOLD 12 (2.5 V), on the left only.
    assert_eq!(pofcon(false), 0x19);
    assert_eq!(pofcon(true), 0);
    let (low, high) = POF_MV;
    assert_eq!((low, high), (2375, 2625));
    // Between the reset threshold (2.360 V at most) and the battery rail
    // (2.818 V at least).
    assert!(low > 2360 && high < 2818);
    // On battery the left starts flash work only from a 2741 mV reading,
    // at least 2710 mV with the 31 mV error, so above the whole band.
    let left = supply(false);
    assert!(!left.flash_ok(r(2740), r(0), true) && left.flash_ok(r(2741), r(0), true));
    assert!(2741 - 31 > high);
    // The right's stop record is budgeted to finish while the rail falls to
    // 2.360 V. This close passes the budget although the rail may end it
    // inside the band, where an enabled comparator would block the word.
    let b = Stop {
        last: r(2750),
        ..stop(false)
    };
    assert!(b.hold(184, r(2750), 12) && !b.hold(185, r(2750), 12));
    let finish = |t: u32| ((t + 1) * 100).div_ceil(92) + 55;
    let planned = (2750 - 31) * 1000 - 5 * 3800 - 25 * 3800 - (finish(184) - 25) * 1056;
    let live = (2750 - 31) * 1000 - finish(12) * 3800;
    assert_eq!((planned, live), (2_360_008, 2_453_000));
    assert!(planned < u32::from(low) * 1000 && live < u32::from(high) * 1000);
}
#[test]
fn open_pins_stay_disconnected_and_pf_n_is_right_only() {
    use omnis_core::pins::*;
    assert_eq!((SPARE, PF_N), (pin(0, 26), pin(0, 27)));
    assert_eq!(open(false), &[SPARE, PF_N]);
    assert_eq!(open(true), &[SPARE]);
    // PIN_CNF: input, input buffer disconnected, no pull, no sense.
    assert_eq!(DISCONNECTED, 1 << 1);
    // GPIOTE CONFIG[1]: event on PF_N, both edges, right only.
    assert_eq!(pf_event(true), 1 | 27 << 8 | 3 << 16);
    assert_eq!(pf_event(false), 0);
    let both = [
        R0, R1, R2, R3, C0_IO, C1_IO, C2_IO, C3_IO, C4_IO, RESET_N, VBAT_SENSE, VBUS_MON, ADC_EN,
    ];
    let left = [C5_IO, ENC_A, ENC_B, ENC_PU_A, ENC_PU_B];
    let right = [
        PF_N, SENS_MON, SCLK_MCU, SDIO_MCU, NCS_MCU, MOTION_MCU, SENS_EN, SDIO_DIR,
    ];
    for p in open(false) {
        assert!(!both.contains(p) && !left.contains(p));
    }
    for p in open(true) {
        assert!(!both.contains(p) && !right.contains(p));
    }
    // The left reports PF_N high for its missing pin, so its battery supply
    // stays usable on the voltage check alone.
    assert!(supply(false).usable());
}

/// Error model for one SENS_MON conversion, after the board's budget. The
/// calibration and every later reading draw each term on their own, in
/// either direction, so their errors can add instead of cancel.
mod model {
    /// 1 LSB12 at the rail, in mV.
    pub const LSB: f64 = 600.0 * 1143.0 / 143.0 / 4096.0;
    /// Per conversion, in LSB12: offset after TASKS_CALIBRATEOFFSET
    /// (±2 LSB10), INL 4.7 LSB12, half a code of quantisation.
    pub const CODES: f64 = 8.0 + 4.7 + 0.5;
    /// Sample-and-hold charge, 2.5 pF against at least 7.65 nF, with the
    /// capacitor left anywhere between 0 and 0.6 V at the pin, at the rail.
    pub const SAMPLE_MV: f64 = LSB * 4096.0 * 2.5 / (7650.0 + 2.5);
    /// Leakage change of 10 nA through the 125.11 kΩ divider, at the rail.
    pub const LEAK_MV: f64 = 10.0;
    /// SAADC gain and divider drift over 0 to 40 °C.
    pub const DRIFT: f64 = 0.005 + 0.001_093_6;
    /// SAADC gain error (gain 1, −3 % to +4 %) times the divider ratio
    /// (−0.17485 % to +0.17511 %), the part the calibration takes out.
    pub const GAIN: (f64, f64) = (0.97 * (1.0 - 0.001_748_5), 1.04 * (1.0 + 0.001_751_1));
    /// Tester error: 0.1 % + 2 mV, then the last digit.
    pub fn tester(v: f64) -> f64 {
        v * 0.001 + 2.0 + 0.5
    }
    /// The codes one conversion of a true rail `v` can give.
    pub fn codes(gain: f64, v: f64, leak: f64, drift: f64) -> (i16, i16) {
        let err = CODES + gain * (SAMPLE_MV + leak) / LSB;
        let lo = gain * (1.0 - drift) * v / LSB - err;
        let hi = gain * (1.0 + drift) * v / LSB + err;
        ((lo - 1e-6).ceil() as i16, (hi + 1e-6).floor() as i16)
    }
    pub fn gains() -> impl Iterator<Item = f64> {
        (0..=60).map(|i| GAIN.0 + (GAIN.1 - GAIN.0) * f64::from(i) / 60.0)
    }
}

/// The lowest and highest optical gain (ppm) the bench can store when the
/// true rail is `vc` and the converter's gain is `gain`.
fn stored(gain: f64, vc: f64) -> Option<(u32, u32)> {
    let (lo, hi) = model::codes(gain, vc, 0.0, 0.0);
    let t = model::tester(vc);
    let (rlo, rhi) = SENSOR_REFERENCE_MV;
    let refs = (
        ((vc - t - 1e-6).ceil() as u32).max(rlo.into()),
        ((vc + t + 1e-6).floor() as u32).min(rhi.into()),
    );
    if refs.0 > refs.1 {
        return None;
    }
    let ppm = |code: i16, r: u32| {
        let m = u32::from(Channel::Sensor.mv(code)?);
        Some(
            Gains::derive(true, [3300, 5000, 1300, m], [3300, 5000, 1300, r])?.ppm(Channel::Sensor),
        )
    };
    Some((ppm(hi, refs.0)?, ppm(lo, refs.1)?))
}

/// The lowest and highest reading a true rail `vo` can give after any
/// calibration `stored` allows, `None` where no code exists (a fault).
fn reads(gain: f64, vo: f64, (low, high): (u32, u32)) -> (Option<Reading>, Option<Reading>) {
    let (lo, hi) = model::codes(gain, vo, model::LEAK_MV, model::DRIFT);
    let at = |code: i16, ppm| Reading::convert(Channel::Sensor, code.clamp(0, 4095), ppm);
    (at(lo, low), at(hi, high))
}

#[test]
fn sensor_window_holds_against_opposite_calibration_and_use_errors() {
    let (lo, hi) = SENSOR_MV;
    assert_eq!((lo, hi), (1769, 2029));
    // Every true rail a tester reading in SENSOR_REFERENCE_MV can stand for.
    let vcs: Vec<f64> = (0..=40)
        .map(|i| 1833.0 + (1967.0 - 1833.0) * f64::from(i) / 40.0)
        .collect();
    let mut margins = [u16::MAX; 4];
    let mut cases = 0u32;
    for gain in model::gains() {
        for &vc in &vcs {
            let Some(g) = stored(gain, vc) else { continue };
            cases += 1;
            // A good rail, 1,840 to 1,958 mV, always passes.
            for vo in 1840..=1958 {
                let (low, high) = reads(gain, f64::from(vo), g);
                let (low, high) = (low.unwrap(), high.unwrap());
                assert!(
                    low.within(SENSOR_MV) && high.within(SENSOR_MV),
                    "{gain} {vc} {vo}"
                );
                margins[0] = margins[0].min(low.floor() - lo);
                margins[1] = margins[1].min(hi - high.ceil());
            }
            // At or below 1,700 mV, always refused: even the highest reading
            // is under the lower limit.
            for vo in (0..=1700).step_by(10) {
                let high = reads(gain, f64::from(vo), g).1.unwrap();
                assert!(!high.at_least(lo), "{gain} {vc} {vo}");
                margins[2] = margins[2].min(lo - high.floor());
            }
            // At or above 2,100 mV, always refused: even the lowest reading
            // is over the upper limit, or no reading exists.
            for vo in (2100..=4800).step_by(10) {
                if let Some(low) = reads(gain, f64::from(vo), g).0 {
                    assert!(!low.at_most(hi), "{gain} {vc} {vo}");
                    margins[3] = margins[3].min(low.ceil() - hi);
                }
            }
        }
    }
    assert!(cases > 1000);
    // Whole mV of room on each side: pass low, pass high, refuse low,
    // refuse high. The scratch model with exact fractions gives 11.9, 7.7,
    // 10.9 and 7.1 mV.
    println!("margins {margins:?}");
    assert!(margins.iter().all(|&m| m >= 6), "{margins:?}");
    // The old window fails this: a rail at 2,100 mV could read 2,037 mV.
    let worst = model::gains()
        .flat_map(|g| vcs.iter().filter_map(move |&vc| Some((g, stored(g, vc)?))))
        .filter_map(|(g, s)| reads(g, 2100.0, s).0)
        .map(Reading::floor)
        .min()
        .unwrap();
    assert!(worst < 2050, "{worst}");
}

#[test]
fn gain_one_window_passes_every_good_rail_before_calibration() {
    let (lo, hi) = SENSOR_RAW_MV;
    assert_eq!((lo, hi), (1745, 2081));
    // The review's two cases: 1,842 mV read 3 % low and 1,958 mV read 4 %
    // high at gain 1.0, both locked out by the old 1,801 to 1,998 mV.
    for (code, mv) in [(1526, 1787), (1739, 2036)] {
        let v = Reading::convert(Channel::Sensor, code, 1_000_000).unwrap();
        assert_eq!(Channel::Sensor.mv(code), Some(mv));
        assert!(v.within(SENSOR_RAW_MV));
        assert!(!v.within((1801, 1998)));
    }
    let one = (1_000_000, 1_000_000);
    for gain in model::gains() {
        for vo in 1842..=1958 {
            let (low, high) = reads(gain, f64::from(vo), one);
            assert!(low.unwrap().within(SENSOR_RAW_MV), "{gain} {vo}");
            assert!(high.unwrap().within(SENSOR_RAW_MV), "{gain} {vo}");
        }
        // A shorted rail and one at 2.2 V, where the board's transient
        // limit is, are refused whatever the converter's gain.
        assert!(!reads(gain, 0.0, one).1.unwrap().at_least(lo));
        assert!(reads(gain, 2200.0, one).0.is_none_or(|v| !v.at_most(hi)));
    }
    // The sealed limits are narrower on both sides.
    assert!(SENSOR_MV.0 > lo && SENSOR_MV.1 < hi);
}

#[test]
fn a_battery_permit_never_carries_over_to_usb() {
    // The review's case: an unsealed right is permitted on battery at
    // 3,000 mV with 0 mV of VBUS, then USB comes. The right sees no
    // transition and the supply stays usable, so only the grant refuses.
    let battery = supply(false);
    assert!(battery.on_battery());
    assert!(battery.flash_ok(r(3000), r(0), false));
    let grant = Grant::new(battery, 7);
    assert!(grant.holds(battery, 7));
    let usb = supply(true);
    assert!(usb.usable() && !usb.transition && !usb.on_battery());
    assert!(!grant.holds(usb, 7));
    // A new permit on USB is refused without a sealed record.
    assert!(!usb.flash_ok(r(3250), r(5000), false));
    // Any edge in between advances the generation, even if the supply
    // looks the same again.
    assert!(!grant.holds(battery, 8));
    for changed in [
        Supply {
            pf_high: false,
            ..battery
        },
        Supply {
            transition: true,
            ..battery
        },
        Supply {
            suspended: true,
            ..battery
        },
    ] {
        assert!(!grant.holds(changed, 7));
    }
    // A permit on USB does not carry over to the battery either.
    let on_usb = Grant::new(usb, 3);
    assert!(on_usb.holds(usb, 3));
    assert!(!on_usb.holds(battery, 3));
}
/// One periodic reading and, if a packet qualified, one M_load.
fn judge(b: &mut Battery, rest: u16, load: Option<u16>) -> Option<u8> {
    b.update(under_load(Some(rest), load, false).unwrap(), false)
}
#[test]
fn warning_and_stop_judge_the_load_reading() {
    // The review's case: 1,200 mV between bursts and 1,090 mV during one.
    // The periodic value alone reads 40 %. The TX reading stops.
    let mut b = Battery::default();
    for _ in 0..2 {
        assert_eq!(judge(&mut b, 1200, Some(1090)), Some(18));
    }
    assert_eq!(judge(&mut b, 1200, Some(1090)), Some(0));
    // Under 1,150 mV under load warns after three.
    let mut b = Battery::default();
    for _ in 0..2 {
        assert_eq!(judge(&mut b, 1250, Some(1149)), Some(29));
    }
    assert_eq!(judge(&mut b, 1250, Some(1149)), Some(5));
}
#[test]
fn no_burst_in_the_window_never_hides_a_low_cell() {
    // Idle or unconnected: no packet went out, or only short ones. The
    // periodic value less the burst's drop stands in.
    assert_eq!(under_load(Some(1200), None, false), Some(1200 - TX_SAG_MV));
    // A cell at or below 1,100 mV at rest always counts as empty, and so
    // does one that would reach it under a burst.
    for rest in [0, 900, 1100, 1100 + TX_SAG_MV] {
        let mut b = Battery::default();
        for _ in 0..2 {
            assert_ne!(judge(&mut b, rest, None), Some(0));
        }
        assert_eq!(judge(&mut b, rest, None), Some(0), "{rest}");
    }
    // One that would fall under 1,150 mV under a burst warns.
    let mut b = Battery::default();
    for _ in 0..2 {
        judge(&mut b, 1150 + TX_SAG_MV - 1, None);
    }
    assert_eq!(judge(&mut b, 1150 + TX_SAG_MV - 1, None), Some(5));
    // A TX reading above the periodic one cannot raise it.
    assert_eq!(under_load(Some(1120), Some(1180), false), Some(1120));
    // A failed periodic reading keeps a valid TX reading. Both failed is
    // no reading.
    assert_eq!(under_load(None, Some(1120), false), Some(1120));
    assert_eq!(under_load(None, None, false), None);
    // On USB the battery never stops the device and the periodic value
    // alone warns.
    assert_eq!(under_load(Some(1120), Some(1000), true), Some(1120));
    assert_eq!(under_load(None, Some(1000), true), None);
}
