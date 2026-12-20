use omnis_core::power::*;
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
    let v = if usb { 4834 } else { 0 };
    Stop {
        supply: supply(usb),
        source: Source::Bounded,
        previous: Some(v),
        age: 5279,
        before: v,
        after: v,
        first: if usb { 3146 } else { 2731 },
        last: if usb { 3146 } else { 2750 },
        sensor: 1750,
        cycles: 468,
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
fn nominal_channels_and_saturation() {
    assert_eq!(Channel::System.mv(3072), Some(2700));
    assert_eq!(Channel::Sensor.mv(1692), Some(1900));
    assert_eq!(Channel::Battery.mv(2500), Some(1100));
    assert_eq!(Channel::Usb.mv(1418), Some(4627));
    assert_eq!(Channel::Usb.mv(4095), None);
}
#[test]
fn both_sides_of_usb_rise_even_before_detect() {
    let b = stop(false);
    assert!(b.valid());
    assert!(!Stop { before: 120, ..b }.valid());
    assert!(!Stop { after: 120, ..b }.valid());
    assert!(!Stop { after: 21, ..b }.valid());
    assert!(
        Stop {
            before: 99,
            after: 119,
            ..b
        }
        .valid()
    );
}
#[test]
fn pre_cut_and_write_reserve_are_distinct() {
    let b = stop(false);
    assert!(!Stop { cycles: 469, ..b }.valid());
    assert!(!Stop { last: 2749, ..b }.valid());
    assert!(b.hold(14, 2750, 12));
    assert!(!b.hold(500, 2750, 12));
    assert!(!b.hold(14, 2550, 12));
    assert!(!b.hold(14, 2750, 100));
    let usb = Stop {
        source: Source::Regulated,
        ..stop(true)
    };
    assert!(usb.valid());
    assert!(usb.hold(100, 3211, 12));
    assert!(
        !Stop {
            supply: Supply {
                pf_high: false,
                ..usb.supply
            },
            ..usb
        }
        .hold(0, 3333, 0)
    );
}
#[test]
fn dropout_crossing_is_inconclusive() {
    assert_eq!(Source::measure(4890, 4770, 4890), Source::Unknown);
    assert_eq!(Source::measure(4786, 4785, 4786), Source::Unknown);
    assert_eq!(Source::measure(4785, 4700, 4785), Source::Bounded);
    assert_eq!(Source::measure(4770, 4500, 4700), Source::Unknown);
    assert_eq!(Source::measure(4990, 4910, 5000), Source::Regulated);
    assert!(!Source::Regulated.keep(4785));
    let usb = Supply {
        attached: true,
        ..supply(true)
    };
    assert!(!Source::Unknown.start(usb, 5100));
    assert!(!Source::Regulated.start(usb, 5100));
    assert!(!Source::Bounded.start(usb, 4918));
    assert!(Source::Bounded.start(usb, 4919));
    assert!(Source::Unknown.start(supply(true), 4700));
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
    assert!(!Stop { first: 3145, ..u }.valid());
    assert!(!Stop { after: 4833, ..u }.valid());
    assert!(!Stop { before: 5215, ..u }.valid());
    assert!(!Stop { sensor: 2051, ..u }.valid());
    assert!(Stop { sensor: 2050, ..u }.valid());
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
    assert!(supply(true).flash_ok(2781, 4626));
    assert!(!supply(true).flash_ok(2781, 4625));
    assert!(!supply(false).flash_ok(2740, 0));
    assert!(supply(false).flash_ok(2741, 0));
    assert!(
        !Supply {
            suspended: true,
            ..supply(true)
        }
        .flash_ok(3300, 5000)
    );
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
        assert_eq!(
            g.apply(c, [3200, 4850, 1250, 1850][i]),
            [3300, 5000, 1300, 1900][i]
        )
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
fn consecutive_low_and_deadline_distinct_from_dropout() {
    let mut m = Monitor::default();
    let src = Source::Regulated;
    assert_eq!(m.observe(src, None, false, false), Link::Keep);
    assert_eq!(m.observe(src, None, false, false), Link::Disconnect);
    let mut m = Monitor::default();
    assert_eq!(m.observe(src, Some(4625), false, false), Link::Keep);
    assert_eq!(m.observe(src, Some(5000), false, false), Link::Keep);
    assert_eq!(m.observe(src, Some(4625), false, false), Link::Keep);
    assert_eq!(m.observe(src, Some(4625), false, false), Link::Disconnect);
    assert_eq!(m.observe(src, Some(5000), true, false), Link::Disconnect);
    assert_eq!(m.observe(src, Some(4700), false, false), Link::Retry);
    assert_eq!(
        m.observe(Source::Bounded, Some(4626), false, false),
        Link::Keep
    );
}

#[test]
fn elapsed_and_sample_age_include_the_slowest_clock() {
    let b = Stop {
        last: 2787,
        ..stop(false)
    };
    assert!(b.hold(210, 2787, 15));
    assert!(!b.hold(210, 2787, 45));
    assert!(!b.hold(u32::MAX, 2787, 0));
    assert!(!b.hold(0, 2787, u32::MAX));
}

#[test]
fn store_deadline_preserves_both_voltage_limits_across_wrap() {
    let cut = u32::MAX - 149;
    let start = cut - 100;
    let b = Stop {
        last: 2787,
        ..stop(false)
    };
    // Cut voltage dominates when the sample is late, live voltage when early.
    for sample_offset in [0, 100, 172, 173, 180, 217, 218] {
        let sampled = cut.wrapping_add(sample_offset);
        let window = b.store_window(start, 19_744, cut, sampled, 2787);
        for age in 0..=220 {
            let now = sampled.wrapping_add(age);
            assert_eq!(
                window.is_some_and(|w| w.allows(now)),
                age <= 44 && sample_offset + age <= 217
            );
        }
    }
    let window = b.store_window(start, 130, cut, cut + 10, 2787).unwrap();
    assert!(window.allows(cut + 30));
    assert!(!window.allows(cut + 31));
    assert!(b.store_window(start, 109, cut, cut + 10, 2787).is_none());
}
#[test]
fn detached_close_requires_usb_voltage_and_both_system_samples() {
    let b = Stop {
        source: Source::Detached,
        ..stop(true)
    };
    assert!(b.valid());
    assert!(!Stop { first: 3145, ..b }.valid());
    assert!(!Stop { last: 3145, ..b }.valid());
    assert!(
        !Stop {
            previous: Some(4833),
            ..b
        }
        .valid()
    );
    assert!(!Stop { before: 4833, ..b }.valid());
    assert!(!Stop { after: 4833, ..b }.valid());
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
            let b = Stop { last, ..stop(usb) };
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
                        b.hold(elapsed, fresh, age),
                        at_cut >= 2_700_000 && planned > 2_360_000 && live > 2_360_000
                    );
                }
            }
        }
    }
}
#[test]
fn lit_lamp_raises_the_d_plus_hold_threshold() {
    use omnis_core::light::KEEP_LIT_MV;
    for src in [Source::Bounded, Source::Regulated] {
        let floor = if src == Source::Regulated { 4786 } else { 4626 };
        let mut m = Monitor::default();
        let below = KEEP_LIT_MV - 1;
        assert_eq!(m.observe(src, Some(below), false, true), Link::Keep);
        assert_eq!(m.observe(src, Some(below), false, true), Link::Disconnect);
        // Dark, the same reading holds a bounded source.
        let mut m = Monitor::default();
        let dark = if below < floor {
            Link::Retry
        } else {
            Link::Keep
        };
        assert_eq!(m.observe(src, Some(below), false, false), dark);
        assert_eq!(m.observe(src, Some(below), false, false), dark);
        let mut m = Monitor::default();
        for _ in 0..4 {
            let mv = Some(KEEP_LIT_MV);
            let expected = if src == Source::Regulated {
                Link::Retry
            } else {
                Link::Keep
            };
            assert_eq!(m.observe(src, mv, false, true), expected);
        }
    }
}
