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
    assert!(b.hold(0, 45, 0));
    assert!(!b.hold(45, 45, 0));
    assert!(!b.hold(0, 45, 100));
    assert!(!stop(true).hold(0, 45, 0));
    assert!(Stop { last: 3100, ..b }.hold(40, 45, 50));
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
