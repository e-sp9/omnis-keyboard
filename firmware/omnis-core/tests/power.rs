use omnis_core::calibration::{
    CAPTURE_TEMP, Capture, DIE_MAX_AGE_US, DIE_START_LEFT_US, Die, Gains, Point, RUN_SPAN,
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
        first: r(if usb { 3146 } else { SYSTEM_MIN_MV }),
        last: r(if usb { 3146 } else { SYSTEM_MIN_MV }),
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
        assert!(b.update(EMPTY_MV, false).unwrap() > 5);
    }
    assert_eq!(b.update(EMPTY_MV + 1, false), Some(5));
    assert_eq!(b.update(FAINT_MV, false), Some(38));
    for _ in 0..2 {
        b.update(EMPTY_MV, false);
    }
    assert_eq!(b.update(EMPTY_MV, false), Some(0));
    assert_eq!(b.update(EMPTY_MV, true), Some(5));
    assert_eq!(b.update(CELL_ABSENT_MV, true), Some(5));
    assert_eq!(b.update(CELL_ABSENT_MV - 1, true), None);
    assert_eq!(b.update(0, true), None);
    assert_ne!(b.update(EMPTY_MV, false), Some(0));
}
#[test]
fn a_cell_near_its_end_is_read_again_at_once() {
    let mut b = Battery::default();
    b.update(EMPTY_MV + 1, false);
    assert!(!b.doubtful());
    // From the first reading at the limit on, the next one follows after a
    // second instead of a minute. The third stops the half.
    for stopped in [false, false, true] {
        assert_eq!(b.update(EMPTY_MV, false) == Some(0), stopped);
        assert!(b.doubtful());
    }
    b.update(1200, false);
    assert!(!b.doubtful());
    b.update(0, true);
    assert!(!b.doubtful());
    const { assert!(CELL_RECHECK_S < CELL_EVERY_S && 2 * CELL_RECHECK_S <= 2) };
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
    let least = r(SYSTEM_MIN_MV);
    let under = Stop {
        last: r(SYSTEM_MIN_MV - 1),
        ..b
    };
    assert!(!under.valid() && !under.hold(0, r(3000), 0));
    assert!(b.hold(14, least, 12));
    assert!(!b.hold(500, least, 12));
    assert!(!b.hold(14, r(2550), 12));
    assert!(!b.hold(14, least, 100));
}
#[test]
fn the_burst_asks_for_more_than_the_monitor() {
    let burst = |v: u16, odd: Option<u16>| {
        let mut b = [Some(r(v)); CONNECT_SAMPLES];
        b[3] = odd.map(r);
        b
    };
    let (connect, keep, max) = (VBUS_CONNECT_MV, VBUS_KEEP_MV, VBUS_MAX_MV);
    assert_eq!((connect, keep, max, CONNECT_SAMPLES), (4465, 4375, 5380, 8));
    let q = |b| Source::qualify(true, b);
    assert_eq!(q(burst(connect, Some(connect))), Source::Qualified);
    assert_eq!(q(burst(max, Some(max))), Source::Qualified);
    assert_eq!(q(burst(5000, Some(connect - 1))), Source::Unknown);
    assert_eq!(q(burst(5000, Some(max + 1))), Source::Unknown);
    assert_eq!(q(burst(5000, None)), Source::Unknown);
    // No calibration, no D+, however good the readings look.
    assert_eq!(
        Source::qualify(false, burst(5000, Some(5000))),
        Source::Unknown
    );
    // The burst comes before the load of D+. So every reading that passes it
    // holds with 90 mV to spare, and none below the keep limit ever does.
    assert_eq!(connect - keep, 90);
    for v in 4000..=5500 {
        let held = (keep..=max).contains(&v);
        let connected = held && v >= connect;
        assert_eq!(q([Some(r(v)); CONNECT_SAMPLES]), {
            if connected {
                Source::Qualified
            } else {
                Source::Unknown
            }
        });
        assert_eq!(Source::Qualified.keep(r(v)), held);
        let mut m = Monitor::default();
        let kept = (0..3).all(|_| m.observe(Source::Qualified, Some(r(v)), false) == Link::Keep);
        assert_eq!(kept, held, "{v}");
        assert!(!Source::Unknown.keep(r(v)));
        let mut m = Monitor::default();
        assert_eq!(
            m.observe(Source::Unknown, Some(r(v)), false),
            Link::Disconnect
        );
    }
}
#[test]
fn the_radio_never_asks_for_more_than_0_dbm() {
    // The load of an ordinary port is counted with this output at most.
    const { assert!(TX_POWER_DBM <= 0) };
}
#[test]
fn usb_limits_compare_the_exact_value() {
    // Nominal 4,999 mV, tester 4,950 mV. The code just below the keep limit
    // comes to less than 1 mV under it: rounding twice would let it pass.
    let c = Capture {
        system: 3272,
        usb: Point {
            nominal: 4999,
            tester: 4950,
        },
        ..Capture::default()
    };
    let ppm = Gains::derive(false, c).unwrap().ppm(Channel::Usb);
    assert_eq!(ppm, 990_198);
    // Around both limits, at this gain and at the gain bounds, the last
    // refused code and the first accepted one, exactly.
    for ppm in [910_000, ppm, 1_000_000, 1_090_000] {
        let exact = |c: i16| u128::from(c as u16) * 13_366 * u128::from(ppm);
        let unit = 4096 * 1_000_000u128;
        let first = |mv: u16| {
            (0..4095i16)
                .find(|&c| exact(c) >= u128::from(mv) * unit)
                .unwrap()
        };
        let read = |code| Reading::convert(Channel::Usb, code, ppm).unwrap();
        let keep = first(VBUS_KEEP_MV);
        for (code, ok) in [(keep - 1, false), (keep, true)] {
            let v = read(code);
            assert_eq!(vbus_ok(v), ok, "{ppm} {code}");
            assert_eq!(Source::Qualified.keep(v), ok);
            assert_eq!(supply(true).flash_ok(r(FLASH_USB_MV), v, true), ok);
        }
        let connect = first(VBUS_CONNECT_MV);
        for (code, ok) in [(connect - 1, false), (connect, true)] {
            let burst = [Some(read(code)); CONNECT_SAMPLES];
            assert_eq!(Source::qualify(true, burst) == Source::Qualified, ok);
        }
    }
}
#[test]
fn readings_never_round_in_their_own_favour() {
    // Each comparison equals the exact product compared with the limit,
    // for every code, channel and a spread of gains.
    for c in omnis_core::calibration::CHANNELS {
        let (num, den) = c.scale();
        for ppm in [910_000u32, 990_596, 1_000_000, 1_031_217, 1_090_000] {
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
        for first in [SYSTEM_MIN_MV, 3050, 3145, 3146, 3333] {
            for last in [SYSTEM_MIN_MV, 3050, 3145, 3146, 3333] {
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
    let (cell, usb) = (r(FLASH_MV), r(FLASH_USB_MV));
    assert!(supply(true).flash_ok(usb, r(keep), true));
    assert!(!supply(true).flash_ok(usb, r(keep - 1), true));
    assert!(supply(true).flash_ok(usb, r(VBUS_MAX_MV), true));
    assert!(!supply(true).flash_ok(usb, r(VBUS_MAX_MV + 1), true));
    assert!(!supply(true).flash_ok(r(FLASH_USB_MV - 1), r(5000), true));
    assert!(!supply(false).flash_ok(r(FLASH_MV - 1), r(0), true));
    assert!(supply(false).flash_ok(cell, r(0), true));
    assert!(!supply(false).flash_ok(cell, r(VBUS_ABSENT_MV), true));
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
    assert!(supply(false).flash_ok(cell, r(0), false));
    // The slot adds the source for whatever is plugged in, so a refused save
    // waits for that as well.
    for (usb, attached, source, sealed, ok) in [
        (false, false, Source::Unknown, false, true),
        (true, true, Source::Qualified, true, true),
        (true, true, Source::Unknown, true, false),
        (true, true, Source::Qualified, false, false),
        (false, true, Source::Unknown, true, false),
    ] {
        let supply = Supply {
            attached,
            ..supply(usb)
        };
        let (sys, bus) = (r(FLASH_USB_MV), r(if usb { 5000 } else { 0 }));
        assert_eq!(supply.store_ok(source, sys, bus, sealed), ok);
        assert!(!supply.store_ok(source, r(FLASH_MV - 1), bus, sealed))
    }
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
    let point = |nominal, tester| Point { nominal, tester };
    let good = Capture {
        system: 3200,
        usb: point(4850, 5000),
        sensor: point(1850, 1900),
        temperature: 96,
    };
    let g = Gains::derive(true, good).unwrap();
    // The system voltage is compared with the regulator's own value, and
    // the cell, which is not in, keeps its nominal gain.
    for (c, m, want) in [
        (Channel::System, 3200u64, SYSTEM_REFERENCE_MV.into()),
        (Channel::Usb, 4850, 5000),
        (Channel::Sensor, 1850, 1900),
        (Channel::Battery, 1, 1),
    ] {
        assert_eq!(u64::from(g.ppm(c)), (want * 1_000_000 + m / 2) / m)
    }
    // The references must lie where a good board can read.
    assert_eq!(SENSOR_REFERENCE_MV, (1818, 1981));
    assert_eq!(VBUS_REFERENCE_MV, (4600, 5200));
    for right in [false, true] {
        let usb = |v| {
            let usb = point(4850, v);
            Gains::derive(right, Capture { usb, ..good }).is_some()
        };
        assert!(usb(4600) && usb(5200) && !usb(4599) && !usb(5201));
        let sensor = |v| {
            let sensor = point(1900, v);
            Gains::derive(right, Capture { sensor, ..good }).is_some()
        };
        assert!(sensor(1818) && sensor(1981));
        assert_eq!(sensor(1817), !right);
        assert_eq!(sensor(1982), !right);
    }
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
    // Nor does a well-formed record with a gain that no board needs. The one
    // of the battery channel is fixed.
    for (word, lo, hi) in [
        (2, 940_000, 1_060_000),
        (4, 910_000, 1_090_000),
        (6, 1_000_000, 1_000_000),
        (8, 920_000, 1_080_000),
    ] {
        for (ppm, ok) in [(lo - 1, false), (lo, true), (hi, true), (hi + 1, false)] {
            let mut w = words;
            (w[word], w[word + 1]) = (ppm, !ppm);
            assert_eq!(Gains::decode(true, w).is_some(), ok, "{word} {ppm}");
        }
    }
    // The left has no optics and stores no temperature.
    let left = Capture {
        sensor: Point::default(),
        temperature: -7,
        ..good
    };
    assert_eq!(Gains::derive(true, left), None);
    let left = Gains::derive(false, left).unwrap();
    assert_eq!(left.temperature(), 0);
    assert_eq!(Gains::decode(false, left.encode(false)), Some(left));
    // The right stores the one of the capture, inside its range only.
    let (cold, warm) = CAPTURE_TEMP;
    assert_eq!((cold, warm), (72, 112));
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
        let at = Capture {
            temperature: t,
            ..good
        };
        let g = Gains::derive(true, at);
        assert_eq!(g.map(Gains::temperature), ok.then_some(t), "{t}");
        // Nor does a sealed record with another one decode.
        let mut w = words;
        (w[10], w[11]) = (t as u32, !(t as u32));
        assert_eq!(Gains::decode(true, w).is_some(), ok, "{t}");
    }
    // Records of the older formats are none: without a temperature, and with
    // an optical gain captured without the zero reading.
    let mut old = [u32::MAX; WORDS];
    old[..10].copy_from_slice(&words[..10]);
    old[10] = 0x4144_4302;
    assert_eq!(Gains::decode(true, old), None);
    let mut old = words;
    old[12] = 0x4144_4303;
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
    // One good reading in between starts the count again.
    assert_eq!(m.observe(src, Some(r(4700)), false), Link::Keep);
    assert_eq!(m.observe(src, keep, false), Link::Keep);
    assert_eq!(m.observe(src, keep, false), Link::Keep);
    assert_eq!(
        m.observe(src, Some(r(VBUS_MAX_MV + 1)), false),
        Link::Disconnect
    );
}

#[test]
fn elapsed_and_sample_age_include_the_slowest_clock() {
    let b = Stop {
        last: r(2787),
        ..stop(false)
    };
    assert!(b.hold(210, r(2787), 15));
    assert!(!b.hold(210, r(2787), 51));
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
    for sample_offset in [0, 100, 189, 190, 200, 240, 241] {
        let sampled = cut.wrapping_add(sample_offset);
        let window = b.store_window(start, 19_744, cut, sampled, r(2787));
        for age in 0..=250 {
            let now = sampled.wrapping_add(age);
            assert_eq!(
                window.is_some_and(|w| w.allows(now)),
                age <= 50 && sample_offset + age <= 240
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
    // Independent forward calculation, with both clock rounding directions
    // and the strict 2275 mV floor.
    for usb in [false, true] {
        for last in [2724, 2725, 2787, 2830, 3113, 3146, 3333] {
            let b = Stop {
                last: r(last),
                ..stop(usb)
            };
            // What the budget of the calibration leaves of a reading.
            let worst = |v: u16| i64::from(v) * 973 - 13_000;
            let at_cut = worst(last) - 5 * 3800;
            let finish = |t: u32| i64::from(((t + 1) * 100).div_ceil(92)) + 55;
            for elapsed in 0..=512 {
                let planned = at_cut - 25 * 3800 - (finish(elapsed) - 25) * 1056;
                for (age, fresh) in [
                    (0, 2570),
                    (0, 2585),
                    (35, 2725),
                    (36, 2725),
                    (50, 2787),
                    (51, 2787),
                    (15, last),
                ] {
                    let live = worst(fresh) - finish(age) * 3800;
                    assert_eq!(
                        b.hold(elapsed, r(fresh), age),
                        last >= SYSTEM_MIN_MV && planned > 2_275_000 && live > 2_275_000,
                        "{last} {elapsed} {age} {fresh}"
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
    for edge in [100, 1734, 1769, 1840, 1958, 2028, 2100] {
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
    for true_mv in [1769, 1840, 1900, 1958, 2028, 2100] {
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
    // Flash work on battery starts only above the whole band, whatever the
    // error of the reading. The optics and the lamp end a little earlier, so
    // also before the warning.
    let cell = supply(false);
    let least = r(FLASH_MV);
    assert!(!cell.flash_ok(r(FLASH_MV - 1), r(0), true) && cell.flash_ok(least, r(0), true));
    assert!(least_system(FLASH_MV) > u32::from(high) * 1000);
    const { assert!(SYSTEM_MIN_MV > FLASH_MV) };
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
    // The close is budgeted down to 2.275 V, just below the band and far
    // above the 1.7 V the flash needs. NVMC refuses a word there, the record
    // stays open and the next boot locks.
    let (b, last) = (stop(false), r(SYSTEM_MIN_MV));
    assert!(b.hold(188, last, 12) && !b.hold(189, last, 12));
}

#[test]
fn the_last_checks_need_the_temperature_of_the_calibration() {
    // Neither the reading nor the calibration tells, so a good reading does
    // not count without the die, known and within 10 K before and after.
    let at = CAPTURE_TEMP.0;
    let good = Stop {
        sensor: r(1900),
        calibrated_at: Some(at),
        die: [Some(at); 2],
        ..stop(false)
    };
    assert!(good.valid());
    for bad in [None, Some(at + 80), Some(at + RUN_SPAN + 1)] {
        for die in [[bad, Some(at)], [Some(at), bad], [bad; 2]] {
            let s = Stop { die, ..good };
            assert!(!s.warranted() && !s.valid(), "{die:?}");
        }
    }
    for calibrated_at in [None, Some(CAPTURE_TEMP.0 - 1), Some(CAPTURE_TEMP.1 + 1)] {
        let s = Stop {
            calibrated_at,
            die: [calibrated_at; 2],
            ..good
        };
        assert!(!s.valid(), "{calibrated_at:?}");
    }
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
        Stop {
            last: r(SYSTEM_MIN_MV - 1),
            ..b
        },
        Stop {
            first: r(SYSTEM_MIN_MV - 1),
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
    // A cell at or below the limit at rest always counts as empty, and so
    // does one that would reach it under a burst.
    for rest in [0, 900, EMPTY_MV, EMPTY_MV + TX_SAG_MV] {
        let mut b = Battery::default();
        for _ in 0..2 {
            assert_ne!(judge(&mut b, rest), Some(0));
        }
        assert_eq!(judge(&mut b, rest), Some(0), "{rest}");
    }
    // One that would fall under `FAINT_MV` under a burst warns.
    let mut b = Battery::default();
    for _ in 0..2 {
        judge(&mut b, FAINT_MV + TX_SAG_MV - 1);
    }
    assert_eq!(judge(&mut b, FAINT_MV + TX_SAG_MV - 1), Some(5));
    // A failed reading is no reading. On USB the cell never stops the
    // device and carries no load.
    assert_eq!(under_load(None, false), None);
    assert_eq!(under_load(Some(1120), true), Some(1120));
}

/// The numbers of `battery.ts` in Omnis Studio, so both show the same.
#[test]
fn the_level_of_a_cell_follows_its_chemistry() {
    let at = [1160, 1175, 1201, 1237, 1250, 1287, 1349, 1399, 1449, 1501];
    for (chemistry, expected) in [
        (Chemistry::NiMh, [12, 19, 31, 56, 65, 82, 94, 100, 100, 100]),
        (
            Chemistry::Alkaline,
            [12, 16, 22, 31, 34, 42, 56, 69, 82, 91],
        ),
        (Chemistry::Linear, [15, 19, 25, 34, 38, 47, 62, 75, 87, 100]),
    ] {
        let levels = at.map(|mv| chemistry.level(Some(50), mv));
        assert_eq!(levels, expected.map(Some), "{chemistry:?}");
        // Empty, low and absent are for the voltage alone to say.
        for found in [None, Some(0), Some(5)] {
            assert!(at.iter().all(|&mv| chemistry.level(found, mv) == found))
        }
        // It never looks low or empty for another reason, and it rises.
        let all: Vec<_> = (0..2000).map(|mv| chemistry.level(Some(6), mv)).collect();
        assert!(all.is_sorted() && all[0] == Some(6) && all[1999] == Some(100))
    }
}
