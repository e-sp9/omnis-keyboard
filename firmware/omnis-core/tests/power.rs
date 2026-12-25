use omnis_core::calibration::{
    CAPTURE_TEMP, DIE_MAX_AGE_US, DIE_START_LEFT_US, Die, Gains, MODEL_SPAN, RUN_SPAN, START_SPAN,
    STOP_SPAN, TEMP_ERROR, holds,
};
use omnis_core::power::*;
const fn r(mv: u16) -> Reading {
    Reading::mv(mv)
}
fn supply(usb: bool) -> Supply {
    Supply {
        usb,
        ready: usb,
        low: false,
        attached: false,
        transition: false,
        suspended: false,
    }
}
fn stop(usb: bool) -> Stop {
    let v = r(if usb { 4834 } else { 0 });
    Stop {
        supply: supply(usb),
        before: v,
        after: v,
        first: r(if usb { 3146 } else { 2750 }),
        last: r(if usb { 3146 } else { 2750 }),
        sensor: r(SENSOR_MV.0),
        cycles: 468,
        calibrated_at: Some(96),
        die: [Some(96 + RUN_SPAN), Some(96 - RUN_SPAN)],
    }
}
#[test]
fn only_the_periodic_cell_reading_is_taken_on_usb() {
    use omnis_core::light::Measurement::*;
    for kind in [Rest, Periodic, Light] {
        assert!(kind.allowed(supply(false)));
        assert_eq!(kind.allowed(supply(true)), kind == Periodic);
        for usb in [false, true] {
            for bad in [
                Supply {
                    transition: true,
                    ..supply(usb)
                },
                Supply {
                    suspended: true,
                    ..supply(usb)
                },
                Supply {
                    low: true,
                    ..supply(usb)
                },
            ] {
                assert!(!kind.allowed(bad));
            }
        }
    }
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
fn a_cell_near_its_end_is_read_again_at_once() {
    let mut b = Battery::default();
    b.update(1101, false);
    assert!(!b.doubtful());
    // From the first reading at the limit on, the next one follows after a
    // second instead of a minute. The third stops the half.
    for stopped in [false, false, true] {
        assert_eq!(b.update(1100, false) == Some(0), stopped);
        assert!(b.doubtful());
    }
    b.update(1200, false);
    assert!(!b.doubtful());
    b.update(0, true);
    assert!(!b.doubtful());
    const { assert!(CELL_RECHECK_S < CELL_EVERY_S && 2 * CELL_RECHECK_S <= 2) };
}
#[test]
fn boot_and_stop_limits_hold_with_the_converter_error() {
    // The worst error of one reading after a one-point calibration at
    // 1.50 V, every term added in the same direction. In converter steps:
    // ±2 LSB10 of offset, 4.7 LSB12 of INL and half a step, both at the
    // calibration and at the reading. The mean of eight takes none of them
    // away. In proportion to the cell: 0.5 % of gain drift and 0.46 % of
    // divider drift over 25 K, and at the calibration the tester's 0.1 %.
    // Fixed: 10 mV of leakage change, and the tester's 2 mV + 0.5 mV.
    let (num, den) = Channel::Battery.scale();
    let steps = 13.2 * f64::from(num) / f64::from(den) / 4096.0;
    let error = |mv: f64| steps + (steps + 1.5 + 2.5) * mv / 1500.0 + mv * (0.005 + 0.0046) + 10.0;
    assert!((60.0..63.0).contains(&error(1150.0)));
    // A cell that boots has about 1.10 V: at least 1.08 V in the worst case.
    let boot = f64::from(omnis_core::light::FAINT_MV);
    assert!(boot - error(boot) >= 1080.0);
    // The last reading that does not count towards empty. Even then, and
    // with the drop of a radio burst on top, the cell has over 1.0 V.
    let run = f64::from(1101 + TX_SAG_MV);
    assert!(run - error(run) - f64::from(TX_SAG_MV) > 1000.0);
}
#[test]
fn nominal_channels_and_saturation() {
    assert_eq!(Channel::System.mv(3072), Some(2700));
    assert_eq!(Channel::Sensor.mv(1623), Some(1900));
    // The cell through its 1:11 divider: 0.6 V at the pin is 6.6 V.
    assert_eq!(Channel::Battery.mv(683), Some(1101));
    assert_eq!(Channel::Battery.mv(1024), Some(1650));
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
        assert!(!Source::Unknown.keep(r(v)));
        let mut m = Monitor::default();
        assert_eq!(
            m.observe(Source::Unknown, Some(r(v)), false),
            Link::Disconnect
        );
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
    // The top of every window.
    assert_eq!(VBUS_MAX_MV, 5214);
}
#[test]
fn usb_limits_compare_the_exact_value() {
    // The review's case: calibration code 1532, nominal 4,999 mV, tester
    // 4,956 mV. Code 1431 is 4,629.448 mV after the gain. Rounding twice
    // read it as 4,630 mV.
    let g = Gains::derive(false, [3300, 4999, 1300, 0], [3300, 4956, 1300, 0], 0).unwrap();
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
    let sum = 8 * 931 + 3;
    let m = Reading::mean(Channel::Battery, sum, 8, 1_000_000).unwrap();
    assert_eq!(u32::from(m.floor()), sum * 6600 / (4096 * 8));
}
#[test]
fn no_stop_with_usb_ever_closes_clean() {
    // No voltage excuses it: a low, a rising or a perfect VBUS, both VSYS
    // readings from the cell, both from USB, or a changeover in between.
    for (before, after) in [
        (0, 0),
        (3400, 3400),
        (4000, 5000),
        (4400, 4400),
        (4834, 4834),
        (5000, 5000),
        (5000, 4949),
        (5300, 5300),
    ] {
        for first in [2750, 3050, 3145, 3146, 3333] {
            for last in [2750, 3050, 3145, 3146, 3333] {
                let s = Stop {
                    before: r(before),
                    after: r(after),
                    first: r(first),
                    last: r(last),
                    ..stop(true)
                };
                assert!(!s.valid(), "{before} {after} {first} {last}");
                // VBUS_MON alone refuses it too, with no USB detected.
                let quiet = Stop {
                    supply: supply(false),
                    ..s
                };
                assert_eq!(quiet.valid(), after == 0);
            }
        }
    }
    let b = stop(false);
    assert!(b.valid());
    // Never with D+ attached, after a warning or after any USB edge, even
    // when every level is back to what it was.
    for supply in [
        Supply {
            attached: true,
            ..b.supply
        },
        Supply {
            low: true,
            ..b.supply
        },
        Supply {
            transition: true,
            ..b.supply
        },
        Supply {
            suspended: true,
            ..b.supply
        },
    ] {
        assert!(!Stop { supply, ..b }.valid());
    }
    let (lo, hi) = SENSOR_MV;
    for (mv, ok) in [(lo - 1, false), (lo, true), (hi, true), (hi + 1, false)] {
        assert_eq!(Stop { sensor: r(mv), ..b }.valid(), ok);
    }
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
    let g = Gains::derive(true, [3200, 4850, 1250, 1850], [3300, 5000, 1300, 1900], 96).unwrap();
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
        Gains::derive(
            true,
            [3200, 4850, 1250, 1900],
            [3300, 5000, 1300, v.into()],
            96,
        )
        .is_some()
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
    assert!(Gains::derive(true, [3200, 4850, 1250, 0], [3300, 5000, 1300, 1900], 96).is_none());
    assert!(Gains::derive(true, [3000, 4850, 1250, 1850], [3300, 5000, 1300, 1900], 96).is_none());
    // The left has no optics and stores no temperature.
    let left = Gains::derive(false, [3200, 4850, 1250, 0], [3300, 5000, 1300, 0], -7).unwrap();
    assert_eq!(left.temperature(), 0);
    assert_eq!(Gains::decode(false, left.encode(false)), Some(left));
    // The right stores the one of the capture, inside its range only.
    let (cold, warm) = CAPTURE_TEMP;
    assert_eq!((cold, warm), (60, 120));
    for (t, ok) in [
        (cold - 1, false),
        (cold, true),
        (97, true),
        (warm, true),
        (warm + 1, false),
        (0, false),
        (65535, false),
        (i32::MIN, false),
    ] {
        let g = Gains::derive(true, [3200, 4850, 1250, 1850], [3300, 5000, 1300, 1900], t);
        assert_eq!(g.map(Gains::temperature), ok.then_some(t), "{t}");
        // Nor does a sealed record with another one decode.
        let mut w = words;
        (w[10], w[11]) = (t as u32, !(t as u32));
        assert_eq!(Gains::decode(true, w).is_some(), ok, "{t}");
    }
    // A record of the older format, without a temperature, is no record.
    let mut old = [u32::MAX; WORDS];
    old[..10].copy_from_slice(&words[..10]);
    old[10] = 0x4144_4302;
    assert_eq!(Gains::decode(true, old), None);
    assert!(!recalibrate(100, 139));
    assert!(recalibrate(100, 140));
    assert!(recalibrate(30, -10))
}
#[test]
fn usb_gate_waits_for_an_operation_after_removal() {
    let mut g = OpticalGate::default();
    assert!(!g.update(true, true, Some(true)));
    assert!(!g.update(false, false, Some(true)));
    assert!(g.update(false, true, Some(true)));
    assert!(g.update(false, false, Some(true)));
    assert!(!g.update(true, false, Some(true)));
    assert!(!g.update(false, false, Some(true)))
}
#[test]
fn a_key_counts_from_the_update_after_the_die_came_back() {
    for away in [None, Some(false)] {
        let mut g = OpticalGate::default();
        // Before the first reading, and in the update that brings it.
        assert!(g.update(false, true, None) && g.update(false, false, Some(true)));
        assert!(OpticalGate::default().update(false, true, Some(true)));
        assert!(!g.update(false, true, away));
        assert!(!g.update(false, true, Some(true)));
        assert!(!g.update(false, false, Some(true)));
        assert!(g.update(false, true, Some(true)));
        assert!(g.update(false, false, Some(true)));
    }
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
            let at_cut = worst(last) - 5 * 3800;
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
    for edge in [100, 1729, 1769, 1842, 1958, 2029, 2100] {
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
    // Neither input has a buffer. The source resistance of the cell's
    // divider needs 10 us and that of the sensor's 20 us.
    let (cell, rail) = (91_000.0, 126_000.0);
    assert!(limit(Channel::Battery.acquisition_us()) >= cell && limit(5) < cell);
    assert!(limit(Channel::Sensor.acquisition_us()) >= rail && limit(10) < rail);
}
#[test]
fn both_sides_block_flash_and_cut_below_the_power_fail_threshold() {
    // POFCON: POF on, THRESHOLD 12 (2.5 V). There is no side argument.
    assert_eq!(POFCON, 0x19);
    let (low, high) = POF_MV;
    assert_eq!((low, high), (2375, 2625));
    // The warning comes well above the brown-out reset (1.63 V at most) and
    // below the battery rail (2.818 V at least).
    assert!(low > 1630 && high < 2818);
    // Flash work on battery starts only from a 2741 mV reading, at least
    // 2710 mV with the 31 mV error, so above the whole band. The optics
    // and the lamp end on a reading below 2750 mV, before the warning.
    let cell = supply(false);
    assert!(!cell.flash_ok(r(2740), r(0), true) && cell.flash_ok(r(2741), r(0), true));
    assert!(2741 - 31 > high);
    const { assert!(SYSTEM_MIN_MV > 2741) };
    assert_eq!(cell.threshold(), SYSTEM_MIN_MV);
    // A warning takes the supply away from everything that depends on it.
    for usb in [false, true] {
        let warned = Supply {
            low: true,
            ..supply(usb)
        };
        assert!(!warned.usable() && !warned.on_battery());
        assert!(!warned.flash_ok(r(3300), r(if usb { 5000 } else { 0 }), true));
        assert!(!warned.same_session(supply(usb)) && !supply(usb).same_session(warned));
        assert!(supply(usb).same_session(supply(usb)));
    }
    // The close is budgeted down to 2.360 V, inside the band. NVMC refuses
    // a word there, the record stays open and the next boot locks.
    let b = Stop {
        last: r(2750),
        ..stop(false)
    };
    assert!(b.hold(184, r(2750), 12) && !b.hold(185, r(2750), 12));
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
    /// Sample-and-hold charge against the divider's capacitor, with the
    /// sampling one left anywhere between 0 and 0.6 V at the pin, at the rail.
    pub const SAMPLE_MV: f64 = LSB * 4096.0 * 2.5 / (7650.0 + 2.5);
    /// Leakage change of 10 nA through the divider, at the rail.
    pub const LEAK_MV: f64 = 10.0;
    /// Upper arm of the divider over its total, the weight of an error in
    /// either arm.
    const ARM: f64 = 1000.0 / 1143.0;
    /// SAADC gain drift of 0.02 %/K, and the divider at 100 ppm/K for the
    /// upper arm and 25 ppm/K for the lower one, `kelvin` away from the
    /// calibration.
    pub fn drift(kelvin: f64) -> f64 {
        kelvin * (200e-6 + ARM * 125e-6)
    }
    /// SAADC gain error (gain 1, −3 % to +4 %) times the divider ratio (1 %
    /// and 0.1 % arms), the part the calibration takes out.
    pub const GAIN: (f64, f64) = (0.97 * (1.0 - ARM * 0.011), 1.04 * (1.0 + ARM * 0.0112));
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
    /// The converter gain at `i` of `n` steps across `GAIN`.
    pub fn gain(i: u32, n: u32) -> f64 {
        GAIN.0 + (GAIN.1 - GAIN.0) * f64::from(i) / f64::from(n)
    }
    pub fn gains() -> impl Iterator<Item = f64> {
        (0..=60).map(|i| gain(i, 60))
    }
}

/// The gain the bench stores for one captured code and tester reading.
fn sealed_ppm(code: i16, reference: u32) -> Option<u32> {
    let m = u32::from(Channel::Sensor.mv(code)?);
    let g = Gains::derive(
        true,
        [3300, 5000, 1300, m],
        [3300, 5000, 1300, reference],
        96,
    )?;
    Some(g.ppm(Channel::Sensor))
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
    Some((sealed_ppm(hi, refs.0)?, sealed_ppm(lo, refs.1)?))
}

/// The lowest and highest reading a true rail `vo` can give after any
/// calibration `stored` allows, at the edge of the temperature model. `None`
/// where no code exists (a fault).
fn reads(gain: f64, vo: f64, (low, high): (u32, u32)) -> (Option<Reading>, Option<Reading>) {
    let drift = model::drift(f64::from(MODEL_SPAN) / 4.0);
    let (lo, hi) = model::codes(gain, vo, model::LEAK_MV, drift);
    let at = |code: i16, ppm| Reading::convert(Channel::Sensor, code.clamp(0, 4095), ppm);
    (at(lo, low), at(hi, high))
}

/// Room in mV, never rounded: a good rail over the lower and under the upper
/// limit, 1,700 mV under the lower one and 2,100 mV over the upper one.
/// Negative means that the window fails.
type Margins = [f64; 4];
fn worst(a: Margins, b: Margins) -> Margins {
    core::array::from_fn(|i| a[i].min(b[i]))
}
/// The lowest reading decides the first and the last margin.
fn low_margins(gain: f64, kelvin: f64, ppm: u32) -> [f64; 2] {
    let read = |vo| {
        let code = model::codes(gain, vo, model::LEAK_MV, model::drift(kelvin)).0;
        exact(code, ppm)
    };
    [
        read(1840.0) - f64::from(SENSOR_MV.0),
        read(2100.0) - f64::from(SENSOR_MV.1),
    ]
}
/// The highest reading decides the other two.
fn high_margins(gain: f64, kelvin: f64, ppm: u32) -> [f64; 2] {
    let read = |vo| {
        let code = model::codes(gain, vo, model::LEAK_MV, model::drift(kelvin)).1;
        exact(code, ppm)
    };
    [
        f64::from(SENSOR_MV.1) - read(1958.0),
        f64::from(SENSOR_MV.0) - read(1700.0),
    ]
}
/// The value the firmware judges, code × scale × gain. The product stays
/// below 2^53, so only the last division rounds.
fn exact(code: i16, ppm: u32) -> f64 {
    let (num, den) = Channel::Sensor.scale();
    (f64::from(code) * f64::from(num) * f64::from(ppm)) / (f64::from(den) * 4096e6)
}

/// The worst margins over a grid of `gains` × `rails` steps of converter
/// gain and true rail at the calibration.
fn grid_margins(gains: u32, rails: u32, kelvin: f64) -> (Margins, u32) {
    let next = std::sync::atomic::AtomicU32::new(0);
    let work = || {
        let (mut m, mut cases) = ([f64::MAX; 4], 0);
        loop {
            let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if i > gains {
                return (m, cases);
            }
            let gain = model::gain(i, gains);
            for j in 0..=rails {
                let vc = 1833.0 + (1967.0 - 1833.0) * f64::from(j) / f64::from(rails);
                let Some((low, high)) = stored(gain, vc) else {
                    continue;
                };
                cases += 1;
                let [a, d] = low_margins(gain, kelvin, low);
                let [b, c] = high_margins(gain, kelvin, high);
                m = worst(m, [a, b, c, d]);
            }
        }
    };
    std::thread::scope(|s| {
        let threads: Vec<_> = (0..std::thread::available_parallelism().map_or(1, |n| n.get()))
            .map(|_| s.spawn(work))
            .collect();
        threads
            .into_iter()
            .map(|t| t.join().unwrap())
            .fold(([f64::MAX; 4], 0), |(m, n), (a, k)| (worst(m, a), n + k))
    })
}

/// The worst margins over every converter gain and calibration rail, not
/// only those on a grid. The calibration is a whole code and a whole mV of
/// the tester, so there are finitely many. Each one bounds the converter
/// gain that can have given it, and a reading only moves one way with the
/// gain, so the ends of that range are the worst cases.
fn margins(kelvin: f64) -> Margins {
    use model::{CODES, GAIN, LSB, SAMPLE_MV};
    let mut m = [f64::MAX; 4];
    for reference in u32::from(SENSOR_REFERENCE_MV.0)..=u32::from(SENSOR_REFERENCE_MV.1) {
        // True rails that the tester can show as `reference`.
        let r = f64::from(reference);
        let (vmin, vmax) = ((r - 2.5) / 1.001 - 1e-6, (r + 2.5) / 0.999 + 1e-6);
        for code in 1300..2000i16 {
            let c = f64::from(code);
            let least = (c - CODES) * LSB / (vmax + SAMPLE_MV) * (1.0 - 1e-8);
            let most = (c + CODES) * LSB / (vmin - SAMPLE_MV) * (1.0 + 1e-8);
            if least > GAIN.1 || most < GAIN.0 {
                continue;
            }
            let Some(ppm) = sealed_ppm(code, reference) else {
                continue;
            };
            let [a, d] = low_margins(least.max(GAIN.0), kelvin, ppm);
            let [b, c] = high_margins(most.min(GAIN.1), kelvin, ppm);
            m = worst(m, [a, b, c, d]);
        }
    }
    m
}

#[test]
fn sensor_window_holds_against_opposite_calibration_and_use_errors() {
    let (lo, hi) = SENSOR_MV;
    assert_eq!((lo, hi), (1769, 2029));
    // The firmware lets the die move this far, by a sensor that may be off
    // by 5 °C each time: together the 25 K of the model.
    assert_eq!((RUN_SPAN, TEMP_ERROR, MODEL_SPAN), (60, 40, 100));
    let span = f64::from(RUN_SPAN + TEMP_ERROR) / 4.0;
    assert_eq!(span, 25.0);
    // At every change up to that, each side keeps room.
    let mut last = [f64::MAX; 4];
    for kelvin in 0..=25 {
        let m = margins(f64::from(kelvin));
        assert!(m.iter().all(|&v| v > 0.0), "{kelvin} K: {m:?}");
        assert!((0..4).all(|i| m[i] <= last[i]), "{kelvin} K: {m:?}");
        last = m;
    }
    println!("margins at {span} K: {last:.4?} mV");
    // Every rail in between and beyond, through the firmware's comparison.
    for gain in model::gains() {
        for vc in (1834..=1966).step_by(6) {
            let Some(g) = stored(gain, f64::from(vc)) else {
                continue;
            };
            for vo in 1840..=1958 {
                let (low, high) = reads(gain, f64::from(vo), g);
                assert!(low.unwrap().within(SENSOR_MV), "{gain} {vc} {vo}");
                assert!(high.unwrap().within(SENSOR_MV), "{gain} {vc} {vo}");
            }
            for vo in (0..=1700).step_by(20) {
                let high = reads(gain, f64::from(vo), g).1.unwrap();
                assert!(!high.at_least(lo), "{gain} {vc} {vo}");
            }
            // The lowest reading is over the limit, or no reading exists.
            for vo in (2100..=4800).step_by(20) {
                let low = reads(gain, f64::from(vo), g).0;
                assert!(low.is_none_or(|v| !v.at_most(hi)), "{gain} {vc} {vo}");
            }
        }
    }
}
#[test]
fn a_dense_grid_never_finds_less_room_than_the_bound() {
    // The review's grid, 6,001 converter gains by 1,341 calibration rails.
    let (grid, cases) = grid_margins(6000, 1340, 25.0);
    let bound = margins(25.0);
    println!("{cases} cases: grid {grid:.4?} mV, bound {bound:.4?} mV");
    assert!(cases > 6_000_000);
    assert!((0..4).all(|i| 0.0 < bound[i] && bound[i] <= grid[i]));
}
#[test]
fn the_window_needs_the_temperature_limit() {
    // The review's case at 30 K: a 2,100 mV rail reads 2,028.8 mV and
    // passes. The reading stands for the lowest code of the model.
    let ppm = sealed_ppm(1537, 1851).unwrap();
    assert_eq!((Channel::Sensor.mv(1537), ppm), (Some(1800), 1_028_333));
    let v = Reading::convert(Channel::Sensor, 1685, ppm).unwrap();
    assert!(v.within(SENSOR_MV) && (v.floor(), v.ceil()) == (2028, 2029));
    let code = |kelvin| model::codes(0.960_993_178, 2100.0, model::LEAK_MV, model::drift(kelvin)).0;
    assert_eq!(code(30.0), 1685);
    assert!(margins(30.0)[3] < 0.0);
    // With the change the firmware allows, the same calibration refuses it.
    let v = Reading::convert(Channel::Sensor, code(25.0), ppm).unwrap();
    assert!(!v.at_most(SENSOR_MV.1));
    // Neither the reading nor the calibration tells. The last checks must
    // refuse it by the temperature, known and within 15 K before and after.
    let hot = Stop {
        sensor: Reading::convert(Channel::Sensor, 1685, ppm).unwrap(),
        calibrated_at: Some(60),
        die: [Some(60); 2],
        ..stop(false)
    };
    assert!(hot.valid());
    for bad in [None, Some(60 + 80), Some(60 + RUN_SPAN + 1)] {
        for die in [[bad, Some(60)], [Some(60), bad], [bad; 2]] {
            let s = Stop { die, ..hot };
            assert!(!s.warranted() && !s.valid(), "{die:?}");
        }
    }
    for calibrated_at in [None, Some(CAPTURE_TEMP.0 - 1), Some(CAPTURE_TEMP.1 + 1)] {
        let s = Stop {
            calibrated_at,
            die: [calibrated_at; 2],
            ..hot
        };
        assert!(!s.valid(), "{calibrated_at:?}");
    }
    // The die may read 15 K away at most, and 30 K is far outside.
    for at in CAPTURE_TEMP.0..=CAPTURE_TEMP.1 {
        for now in -160..=340 {
            let d: i32 = now - at;
            assert_eq!(holds(at, now, RUN_SPAN), d.abs() <= 60);
            assert_eq!(holds(at, now, STOP_SPAN), d.abs() <= 56);
            assert_eq!(holds(at, now, START_SPAN), d.abs() <= 52);
            // Within the hard limit the die is between 0 and 45 °C.
            assert!(!holds(at, now, RUN_SPAN) || (0..=180).contains(&now));
        }
    }
    assert!(!holds(96, i32::MIN, RUN_SPAN) && !holds(96, i32::MAX, RUN_SPAN));
    // A record from outside the capture range never holds.
    assert!(!holds(59, 60, RUN_SPAN) && !holds(121, 120, RUN_SPAN));
}
#[test]
fn a_die_reading_lasts_ten_seconds_from_its_own_time() {
    // Also where the clock wraps.
    for at in [0, 5_000_000, u32::MAX - 5_000_000, u32::MAX] {
        let d = Die { raw: -7, at };
        for (age, want) in [
            (0, Some(-7)),
            (DIE_MAX_AGE_US, Some(-7)),
            (DIE_MAX_AGE_US + 1, None),
            (60_000_000, None),
        ] {
            assert_eq!(d.current(at.wrapping_add(age)), want, "{at} {age}");
        }
        // A start needs 100 ms more: at most 9.9 s.
        assert_eq!(DIE_MAX_AGE_US - DIE_START_LEFT_US, 9_900_000);
        for (age, want) in [
            (0, Some(-7)),
            (9_900_000, Some(-7)),
            (9_900_001, None),
            (DIE_MAX_AGE_US, None),
            (u32::MAX, None),
        ] {
            let now = at.wrapping_add(age);
            assert_eq!(d.lasting(now, DIE_START_LEFT_US), want, "{at} {age}");
        }
    }
}
#[test]
fn a_start_called_off_is_judged_by_an_absent_rail_alone() {
    let b = Stop {
        sensor: r(99),
        calibrated_at: None,
        die: [None; 2],
        ..stop(false)
    };
    assert!(b.never_powered() && !b.valid());
    for bad in [
        Stop {
            sensor: r(100),
            ..b
        },
        Stop { last: r(2749), ..b },
        Stop {
            first: r(2749),
            ..b
        },
        Stop {
            before: r(120),
            ..b
        },
        Stop { after: r(21), ..b },
        Stop { cycles: 469, ..b },
        Stop {
            supply: supply(true),
            ..b
        },
    ] {
        assert!(!bad.never_powered(), "{bad:?}");
    }
    // Running optics never pass as absent.
    assert!(!stop(false).never_powered());
}

#[test]
fn gain_one_window_passes_every_good_rail_before_calibration() {
    let (lo, hi) = SENSOR_RAW_MV;
    assert_eq!((lo, hi), (1729, 2100));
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
        // A shorted rail and one at 2.24 V are refused whatever the
        // converter's gain.
        assert!(!reads(gain, 0.0, one).1.unwrap().at_least(lo));
        assert!(reads(gain, 2240.0, one).0.is_none_or(|v| !v.at_most(hi)));
    }
    // The sealed limits are narrower on both sides.
    assert!(SENSOR_MV.0 > lo && SENSOR_MV.1 < hi);
}

#[test]
fn a_battery_permit_never_carries_over_to_usb() {
    // The review's case: an unsealed right is permitted on battery at
    // 3,000 mV with 0 mV of VBUS, then USB comes. Once the power task has
    // cleared the edge the supply is usable again, so only the grant refuses.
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
            low: true,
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
fn judge(b: &mut Battery, rest: u16) -> Option<u8> {
    b.update(under_load(Some(rest), false).unwrap(), false)
}
#[test]
fn warning_and_stop_judge_the_cell_under_load() {
    // No reading shows the drop during a burst, so it is taken off.
    assert_eq!(under_load(Some(1200), false), Some(1200 - TX_SAG_MV));
    // A cell at or below 1,100 mV at rest always counts as empty, and so
    // does one that would reach it under a burst.
    for rest in [0, 900, 1100, 1100 + TX_SAG_MV] {
        let mut b = Battery::default();
        for _ in 0..2 {
            assert_ne!(judge(&mut b, rest), Some(0));
        }
        assert_eq!(judge(&mut b, rest), Some(0), "{rest}");
    }
    // One that would fall under 1,150 mV under a burst warns.
    let mut b = Battery::default();
    for _ in 0..2 {
        judge(&mut b, 1150 + TX_SAG_MV - 1);
    }
    assert_eq!(judge(&mut b, 1150 + TX_SAG_MV - 1), Some(5));
    // A failed reading is no reading. On USB the cell never stops the
    // device and carries no load.
    assert_eq!(under_load(None, false), None);
    assert_eq!(under_load(Some(1120), true), Some(1120));
}
