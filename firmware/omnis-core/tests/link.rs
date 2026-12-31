//! What the hands tell each other, and when they switch themselves off.
use omnis_core::{
    config::{Block, Config, SLEEP},
    link::{Health, Rule},
    power::Chemistry,
};

#[test]
fn a_rule_goes_through_the_number_of_a_layer_and_no_real_layer_is_one() {
    let mut seen = Vec::new();
    for sleep in SLEEP {
        for chemistry in Chemistry::ALL {
            let rule = Rule { sleep, chemistry };
            assert_eq!(Rule::decode(rule.encode()), Some(rule));
            seen.push(rule.encode())
        }
    }
    let known: Vec<u8> = (0..=255).filter(|&l| Rule::decode(l).is_some()).collect();
    assert_eq!(known, seen);
    assert!(seen.iter().all(|&l| l >= 0x80));
}

#[test]
fn a_hand_switches_off_after_the_minutes_of_the_setting() {
    // As before the setting: 30 minutes.
    let rule = Rule::default();
    assert_eq!(rule.sleep, Config::default().sleep());
    assert!(!rule.ends(1_799_999_999) && rule.ends(1_800_000_000));
    for (sleep, end) in [(5, 300), (10, 600), (15, 900), (30, 1800), (60, 3600)] {
        let mut config = Config::default();
        let default = config.sleep() == sleep;
        assert_eq!(
            config.set_block(Block::Power, 0, &[0, sleep]),
            Some(!default)
        );
        let sleep = config.sleep();
        let rule = Rule { sleep, ..rule };
        assert!(!rule.ends(end * 1_000_000 - 1) && rule.ends(end * 1_000_000));
    }
    let never = Rule { sleep: 0, ..rule };
    assert!(!never.ends(u32::MAX))
}

#[test]
fn the_health_of_the_right_hand_goes_through_a_motion() {
    for (millivolts, optical, rule) in [(0, 0, 0x80), (1234, 6, 0x9f), (u16::MAX, 8, 0xff)] {
        let health = Health {
            millivolts,
            optical,
            rule,
        };
        assert_eq!(Health::decode(health.encode()), health)
    }
}
