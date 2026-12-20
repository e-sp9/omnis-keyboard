//! The pin sequence shared by the normal image and the bench, its gates and
//! the cutoff arithmetic.
use omnis_core::light::*;

const SETTLE: u64 = LAMP.settle_ms as u64 * 1000;
const RELEASE: u64 = LAMP.release_ms as u64 * 1000;
const CAP: u64 = CAP_MS * 1000;
const FLOOR: u16 = 25;

struct Rng(u64);
impl Rng {
    fn next(&mut self, n: u64) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0 % n
    }
}

/// Physical pin levels over time, checked against the board's rules after
/// every step.
#[derive(Default)]
struct Trace {
    enable: bool,
    ticks: u16,
    rise: Option<u64>,
    /// When the PWM last stopped while the enable stayed high.
    stopped: Option<u64>,
    rises: usize,
    /// Rise and fall of the last enable pulse.
    last: Option<(u64, u64)>,
}
impl Trace {
    fn apply(&mut self, t: u64, step: &Step, gate: Gate, power: bool) {
        let p = step.pins;
        assert!(p.enable || p.ticks == 0, "PWM with the enable low at {t}");
        assert!(
            p.ticks == 0 || (FLOOR..=LAMP.top).contains(&p.ticks),
            "duty {} at {t}",
            p.ticks
        );
        if p.enable && !self.enable {
            assert!(gate.start && power, "rose without a start at {t}");
            self.rise = Some(t);
            self.rises += 1;
        }
        if p.ticks > 0 {
            let on = t - self.rise.unwrap();
            assert!(on >= SETTLE, "PWM {on} us after the rise");
            self.stopped = None
        } else if self.ticks > 0 {
            self.stopped = Some(t)
        }
        if !p.enable && self.enable {
            let rise = self.rise.unwrap();
            let emergency = !gate.keep || t - rise >= CAP;
            if !emergency {
                // Planned: the PWM stopped at least 28 ms before.
                let quiet = t - self.stopped.unwrap_or(rise);
                assert!(quiet >= RELEASE, "enable fell {quiet} us after PWM");
            }
            self.last = Some((rise, t));
            self.rise = None;
            self.stopped = None
        }
        if !gate.keep {
            assert_eq!(p, omnis_core::light::Pins::DARK, "closed gate at {t}");
        }
        self.enable = p.enable;
        self.ticks = p.ticks
    }
}

#[test]
fn pwm_starts_160_ms_after_the_actual_rise_however_it_is_polled() {
    // The bench asks for a duty at once; the lamp task polls late or early.
    for seed in 1..=200u64 {
        let mut rng = Rng(0x9e37_79b9_7f4a_7c15 ^ seed);
        let mut seq = Sequencer::new();
        let mut pins = Trace::default();
        let start = rng.next(1 << 40);
        let mut t = start;
        let ticks = 1 + rng.next(600) as u16;
        let mut first = None;
        while t - start < 4_000_000 {
            let step = seq.step(&LAMP, t, true, ticks, Gate::OPEN);
            pins.apply(t, &step, Gate::OPEN, true);
            if step.pins.ticks > 0 && first.is_none() {
                first = Some(t - pins.rise.unwrap())
            }
            t += 1 + rng.next(if seed % 2 == 0 { 2_000 } else { 40_000 })
        }
        assert!(first.unwrap() >= SETTLE);
        assert_eq!(pins.rises, 1);
    }
    // The wake hint lands exactly on the end of the settling wait.
    let mut seq = Sequencer::new();
    let step = seq.step(&LAMP, 7, true, 375, Gate::OPEN);
    assert_eq!(
        step.pins,
        omnis_core::light::Pins {
            enable: true,
            ticks: 0
        }
    );
    assert_eq!(step.wake, Some(SETTLE));
    let step = seq.step(&LAMP, 7 + SETTLE - 1, true, 375, Gate::OPEN);
    assert_eq!((step.pins.ticks, step.wake), (0, Some(1)));
    let step = seq.step(&LAMP, 7 + SETTLE, true, 375, Gate::OPEN);
    assert_eq!(step.pins.ticks, 375);
}

#[test]
fn duty_is_zero_or_at_least_five_percent() {
    assert_eq!(LAMP.floor_ticks(), FLOOR);
    assert_eq!(
        u32::from(FLOOR) * 1000,
        u32::from(LAMP.floor) * u32::from(LAMP.top)
    );
    for wanted in 0..=u16::MAX {
        let shown = LAMP.pulse(wanted);
        assert!(shown == 0 || (FLOOR..=LAMP.top).contains(&shown));
        assert_eq!(shown == 0, wanted == 0);
    }
    // Fades: every level above zero is at least the floor.
    for level in 0..=FULL {
        let ticks = LAMP.cue_ticks(level);
        assert_eq!(ticks == 0, level == 0);
        assert!(ticks == 0 || ticks >= FLOOR);
    }
    // 2 kHz, inside 1 kHz to 5 kHz.
    let hz = 16_000_000 >> LAMP.prescaler;
    assert_eq!(hz / u32::from(LAMP.top), 2_000);
}

#[test]
fn planned_turn_off_stops_pwm_then_lowers_the_enable_28_ms_later() {
    let mut seq = Sequencer::new();
    seq.step(&LAMP, 0, true, 375, Gate::OPEN);
    let lit = seq.step(&LAMP, SETTLE, true, 375, Gate::OPEN);
    assert_eq!(lit.pins.ticks, 375);
    let t = SETTLE + 500_000;
    let off = seq.step(&LAMP, t, false, 0, Gate::OPEN);
    assert_eq!(
        off.pins,
        omnis_core::light::Pins {
            enable: true,
            ticks: 0
        }
    );
    assert_eq!(off.wake, Some(RELEASE));
    let held = seq.step(&LAMP, t + RELEASE - 1, false, 0, Gate::OPEN);
    assert!(held.pins.enable && held.pins.ticks == 0);
    let dark = seq.step(&LAMP, t + RELEASE, false, 0, Gate::OPEN);
    assert_eq!(dark.pins, omnis_core::light::Pins::DARK);
    assert!(dark.shown && !seq.lit());
    // A late poll ends it just the same, never earlier.
    let mut seq = Sequencer::new();
    seq.step(&LAMP, 0, true, 0, Gate::OPEN);
    seq.step(&LAMP, 1_000, false, 0, Gate::OPEN);
    let late = seq.step(&LAMP, 90_000, false, 0, Gate::OPEN);
    assert_eq!(late.pins, omnis_core::light::Pins::DARK);
}

#[test]
fn closed_gate_or_cap_lowers_both_pins_in_the_same_step() {
    for t in [0, 1, SETTLE - 1, SETTLE, SETTLE + 1_000_000] {
        let mut seq = Sequencer::new();
        seq.step(&LAMP, 0, true, 375, Gate::OPEN);
        let keep_only = Gate {
            start: false,
            keep: true,
        };
        assert!(seq.step(&LAMP, t, true, 375, keep_only).pins.enable);
        let cut = seq.step(&LAMP, t, true, 375, Gate::SHUT);
        assert_eq!(cut.pins, omnis_core::light::Pins::DARK);
        assert!(!cut.shown && !cut.capped);
        // No restart while the gate stays closed to a start.
        let again = seq.step(&LAMP, t + 1, true, 375, keep_only);
        assert_eq!(again.pins, omnis_core::light::Pins::DARK);
    }
    // The cap counts from the rise, at once and also when polled late.
    for poll in [1, 7_919, 400_000] {
        let mut seq = Sequencer::new();
        let mut pins = Trace::default();
        let mut t = 123;
        loop {
            let step = seq.step(&LAMP, t, true, 500, Gate::OPEN);
            pins.apply(t, &step, Gate::OPEN, true);
            if !step.pins.enable {
                assert!(step.capped && !step.shown);
                assert!(t - 123 >= CAP && t - 123 < CAP + poll);
                break;
            }
            assert!(t - 123 < CAP);
            t += poll
        }
    }
}

#[test]
fn light_again_before_the_enable_falls_needs_no_new_settling() {
    let mut seq = Sequencer::new();
    seq.step(&LAMP, 0, true, 100, Gate::OPEN);
    seq.step(&LAMP, SETTLE, true, 100, Gate::OPEN);
    seq.step(&LAMP, SETTLE + 10_000, false, 0, Gate::OPEN);
    let again = seq.step(&LAMP, SETTLE + 20_000, true, 100, Gate::OPEN);
    assert_eq!(again.pins.ticks, 100);
    assert_eq!(seq.rise(), Some(0));
    // Once the enable has fallen, the full wait comes back.
    let mut seq = Sequencer::new();
    seq.step(&LAMP, 0, true, 100, Gate::OPEN);
    seq.step(&LAMP, SETTLE, false, 0, Gate::OPEN);
    seq.step(&LAMP, SETTLE + RELEASE, false, 0, Gate::OPEN);
    let t = SETTLE + RELEASE + 1;
    let fresh = seq.step(&LAMP, t, true, 100, Gate::OPEN);
    assert_eq!((fresh.pins.ticks, seq.rise()), (0, Some(t)));
    // An outside cut leaves it dark until the next start.
    seq.cut();
    assert!(!seq.lit());
}

#[test]
fn random_requests_and_gates_keep_every_pin_rule() {
    let mut rng = Rng(0x2545_f491_4f6c_dd1d);
    let mut seq = Sequencer::new();
    let mut pins = Trace::default();
    let mut t = 0u64;
    let (mut power, mut ticks, mut gate) = (false, 0, Gate::OPEN);
    let mut high = 0u64;
    for _ in 0..2_000_000 {
        match rng.next(400) {
            0 => power = !power,
            1 => ticks = rng.next(700) as u16,
            2 => {
                gate = Gate {
                    start: rng.next(3) != 0,
                    keep: rng.next(8) != 0,
                };
                gate.start &= gate.keep
            }
            _ => (),
        }
        let step = seq.step(&LAMP, t, power, ticks, gate);
        pins.apply(t, &step, gate, power);
        if step.pins.enable {
            high = t - pins.rise.unwrap()
        }
        assert!(high < CAP);
        let gap = 1 + rng.next(1_500);
        t += gap;
    }
    assert!(pins.rises > 100);
}

#[test]
fn same_tick_and_wrapping_clock_never_trip_the_cutoff() {
    let cutoff = (CUTOFF_MS * 1000) as u32;
    // The old check stored `rise | 1`; in the same RTC tick that read as a
    // rise one microsecond in the future and wrapped to 4294967295.
    for rise in [2_000_000u32, 2_000_001, 0, 1, u32::MAX - 1, u32::MAX] {
        assert_eq!(since(rise, rise), Some(0));
        assert!(!overdue(rise, rise));
        assert!(!overdue(rise.wrapping_add(cutoff - 1), rise));
        assert!(overdue(rise.wrapping_add(cutoff), rise));
        // A rise stored after `now` was read is never late.
        for ahead in [1, 30, 31, 1_000_000, 0x7fff_ffff] {
            assert_eq!(since(rise, rise.wrapping_add(ahead)), None);
            assert!(!overdue(rise, rise.wrapping_add(ahead)));
        }
    }
    // Across the 32-bit wrap.
    let rise = u32::MAX - 999;
    assert_eq!(since(rise.wrapping_add(5_000), rise), Some(5_000));
    assert!(!overdue(3_000_000, rise));
    assert!(overdue(rise.wrapping_add(cutoff + 7), rise));
    // The sequencer works in 64-bit microseconds: a step in the rise's own
    // tick, even or odd, keeps the lamp on.
    for rise in [2_000_000u64, 2_000_001, u64::from(u32::MAX), u64::MAX / 4] {
        let mut seq = Sequencer::new();
        let first = seq.step(&LAMP, rise, true, 375, Gate::OPEN);
        let same = seq.step(&LAMP, rise, true, 375, Gate::OPEN);
        assert!(first.pins.enable && same.pins.enable && !same.capped);
        assert_eq!(seq.rise(), Some(rise));
    }
}

#[test]
fn cutoff_layers_stay_inside_five_seconds() {
    // Pattern end, sequencer cap, RTC2 and power task, absolute limit.
    let longest = SETTLE / 1000 + Cue::Seeking.duration() + u64::from(LAMP.release_ms);
    assert_eq!(longest, 3_988);
    assert!(longest < CUE_MS + u64::from(LAMP.release_ms));
    const { assert!(CUE_MS + LAMP.release_ms as u64 <= CAP_MS) };
    const { assert!(CAP_MS < CUTOFF_MS && CUTOFF_MS < MAX_ON_MS) };
    // RTC2 at 32.768 kHz, started in the same masked section as the rise.
    // Starting and clearing take up to one tick each.
    assert_eq!(CUTOFF_TICKS, 157_286);
    let latest_us = (u64::from(CUTOFF_TICKS) + 2) * 1_000_000 / 32_768;
    assert!(latest_us <= 4_800_062);
    // 199 ms are left for interrupt latency and flash stalls.
    assert!(MAX_ON_MS * 1000 - latest_us > 199_000);
    const { assert!(CUTOFF_TICKS < 1 << 24) };
}

#[test]
fn gate_follows_the_supply() {
    let battery = |cell| Permit {
        cell,
        ..Permit::default()
    };
    assert_eq!(battery(None).gate(), Gate::SHUT);
    assert_eq!(battery(Some(FAINT_MV - 1)).gate(), Gate::SHUT);
    assert_eq!(battery(Some(FAINT_MV)).gate(), Gate::OPEN);
    // USB: a start needs the plug-in checks, a lit lamp does not.
    let usb = |bus| Permit {
        usb: true,
        bus,
        ..Permit::default()
    };
    assert_eq!(usb(true).gate(), Gate::OPEN);
    assert_eq!(
        usb(false).gate(),
        Gate {
            start: false,
            keep: true
        }
    );
    // Anything that forbids light closes both.
    for p in [
        Permit {
            suspended: true,
            ..usb(true)
        },
        Permit {
            held: true,
            ..usb(true)
        },
        Permit {
            dead: true,
            ..usb(true)
        },
        Permit {
            held: true,
            ..battery(Some(1500))
        },
        Permit {
            dead: true,
            ..battery(Some(1500))
        },
    ] {
        assert_eq!(p.gate(), Gate::SHUT, "{p:?}");
    }
}

#[test]
fn usb_start_waits_for_the_plug_in_checks_and_vbus() {
    // (plugged for 1 s, checks done, D+ connected, last VBUS_MON) -> start.
    for (plugged, checked, connected, vbus, ok) in [
        (false, true, false, None, false),
        (true, false, false, None, false),
        (true, true, false, None, true),
        (true, true, true, None, false),
        (true, true, true, Some(START_LIGHT_MV - 1), false),
        (true, true, true, Some(START_LIGHT_MV), true),
        (true, true, false, Some(4_000), true),
    ] {
        assert_eq!(bus_ready(plugged, checked, connected, vbus), ok);
    }
    assert_eq!(PLUG_MS, 1_000);
}

/// The lamp task as the device runs it: the cue, then the sequencer, woken
/// at the earlier of the two hints.
#[test]
fn every_cue_on_the_pins_keeps_the_board_rules() {
    let cues = [
        Cue::Greeting,
        Cue::Seeking,
        Cue::Profile(3),
        Cue::Output(Output::Usb),
        Cue::Output(Output::Ble),
        Cue::Battery(Cell::Own),
        Cue::Battery(Cell::Peer),
    ];
    for cue in cues {
        let mut seq = Sequencer::new();
        let mut pins = Trace::default();
        let mut t = 0u64;
        let mut flashes = 0;
        let mut was = false;
        loop {
            let at = t / 1000;
            let frame = if at < SETTLE / 1000 {
                Some((0, SETTLE / 1000 - at))
            } else {
                cue.sample(at - SETTLE / 1000)
            };
            let (power, level) = frame.map_or((false, 0), |f| (true, f.0));
            let step = seq.step(&LAMP, t, power, LAMP.cue_ticks(level), Gate::OPEN);
            pins.apply(t, &step, Gate::OPEN, power);
            let now = step.pins.ticks > 0;
            flashes += usize::from(now && !was);
            was = now;
            if !step.pins.enable && frame.is_none() {
                break;
            }
            t += 100
        }
        // One enable pulse per cue: settle, pattern, planned turn-off.
        assert_eq!(pins.rises, 1);
        let (rise, fall) = pins.last.unwrap();
        assert_eq!(
            fall - rise,
            SETTLE + cue.duration() * 1000 + RELEASE,
            "{cue:?}"
        );
        assert!(fall - rise < CUTOFF_MS * 1000);
        assert!(flashes >= 1);
    }
}
