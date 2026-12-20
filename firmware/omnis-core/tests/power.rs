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
        source: Source::Qualified,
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
    assert_eq!(Channel::Sensor.mv(1623), Some(1900));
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
    let usb = stop(true);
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
fn static_gate_connects_and_holds_at_4630() {
    let burst = |v: u16, odd: Option<u16>| {
        let mut r = [Some(v); CONNECT_SAMPLES];
        r[3] = odd;
        r
    };
    assert_eq!(
        (VBUS_KEEP_MV, VBUS_MAX_MV, CONNECT_SAMPLES),
        (4630, 5214, 8)
    );
    assert_eq!(Source::qualify(burst(4630, Some(4630))), Source::Qualified);
    assert_eq!(Source::qualify(burst(5214, Some(5214))), Source::Qualified);
    assert_eq!(Source::qualify(burst(5000, Some(4629))), Source::Unknown);
    assert_eq!(Source::qualify(burst(5000, Some(5215))), Source::Unknown);
    assert_eq!(Source::qualify(burst(5000, None)), Source::Unknown);
    // Connecting never needs less than holding: every reading that can
    // pass the burst is one the monitor keeps, and none below 4630 passes.
    for v in 4000..=5400 {
        let window = (4630..=5214).contains(&v);
        assert_eq!(Source::qualify([Some(v); CONNECT_SAMPLES]), {
            if window {
                Source::Qualified
            } else {
                Source::Unknown
            }
        });
        assert_eq!(Source::Qualified.keep(v), window);
        let mut m = Monitor::default();
        let held = (0..3).all(|_| m.observe(Source::Qualified, Some(v), false) == Link::Keep);
        assert_eq!(held, window, "{v}");
        for other in [Source::Unknown, Source::Detached] {
            assert!(!other.keep(v));
            let mut m = Monitor::default();
            assert_eq!(m.observe(other, Some(v), false), Link::Disconnect);
        }
    }
}
#[test]
fn sensor_start_on_attached_usb_needs_4839() {
    let usb = Supply {
        attached: true,
        ..supply(true)
    };
    assert_eq!(SENSOR_START_MV, 4839);
    assert!(!Source::Unknown.start(usb, 5100));
    assert!(!Source::Detached.start(usb, 5100));
    assert!(!Source::Qualified.start(usb, 4838));
    assert!(Source::Qualified.start(usb, 4839));
    assert!(Source::Qualified.start(usb, 5214));
    assert!(!Source::Qualified.start(usb, 5215));
    // Without D+ only the supply state matters.
    assert!(Source::Unknown.start(supply(true), 4700));
    assert!(Source::Unknown.start(supply(false), 0));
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
    assert!(supply(true).flash_ok(2781, 4630));
    assert!(!supply(true).flash_ok(2781, 4629));
    assert!(supply(true).flash_ok(2781, 5214));
    assert!(!supply(true).flash_ok(2781, 5215));
    assert!(!supply(true).flash_ok(2780, 5000));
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
fn consecutive_low_and_deadline_drop_d_plus() {
    let mut m = Monitor::default();
    let src = Source::Qualified;
    assert_eq!(m.observe(src, None, false), Link::Keep);
    assert_eq!(m.observe(src, None, false), Link::Disconnect);
    let mut m = Monitor::default();
    assert_eq!(m.observe(src, Some(4629), false), Link::Keep);
    assert_eq!(m.observe(src, Some(5000), false), Link::Keep);
    assert_eq!(m.observe(src, Some(4629), false), Link::Keep);
    assert_eq!(m.observe(src, Some(4629), false), Link::Disconnect);
    assert_eq!(m.observe(src, Some(5000), true), Link::Disconnect);
    // Without the test load there is no dropout retest above the floor.
    assert_eq!(m.observe(src, Some(4700), false), Link::Keep);
    assert_eq!(m.observe(src, Some(4630), false), Link::Keep);
    assert_eq!(m.observe(src, Some(4630), false), Link::Keep);
    assert_eq!(m.observe(src, Some(5215), false), Link::Disconnect);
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
    for edge in [100, 1750, 1801, 1842, 1958, 1998, 2050, 2100] {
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
    // regulator tolerance, and 2.10 V still reads above the 2050 mV trip.
    let read = |true_mv: f64| Channel::Sensor.mv((true_mv / lsb).round() as i16).unwrap();
    for true_mv in [1750, 1801, 1842, 1900, 1958, 1998, 2050, 2100] {
        assert!(read(f64::from(true_mv)).abs_diff(true_mv) <= 1, "{true_mv}");
    }
    assert!(read(2100.0) > 2050);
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
    assert!(!left.flash_ok(2740, 0) && left.flash_ok(2741, 0));
    assert!(2741 - 31 > high);
    // The right's stop record is budgeted to finish while the rail falls to
    // 2.360 V. This close passes the budget although the rail may end it
    // inside the band, where an enabled comparator would block the word.
    let b = Stop {
        last: 2750,
        ..stop(false)
    };
    assert!(b.hold(184, 2750, 12) && !b.hold(185, 2750, 12));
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
