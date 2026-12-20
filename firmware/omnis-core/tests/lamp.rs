//! The pin sequence shared by the normal image and the bench, its gates and
//! the cutoff arithmetic.
use omnis_core::{
    light::*,
    power::{CONNECT_SAMPLES, Channel, Reading, Source, VBUS_KEEP_MV},
};
const fn r(mv: u16) -> Reading {
    Reading::mv(mv)
}

const SETTLE: u64 = guarded(LAMP.settle_ms as u64 * 1000);
const RESTART: u64 = guarded(RESTART_AFTER_LIGHT_US);

// No write latency in the ideal trace. Hardware timing tests supply
// delayed completion times to Sequencer::drive directly.
trait InstantWrite {
    fn step(&mut self, hw: &Hardware, t: u64, power: bool, ticks: u16, gate: Gate) -> Step;
}
impl InstantWrite for Sequencer {
    fn step(&mut self, hw: &Hardware, t: u64, power: bool, ticks: u16, gate: Gate) -> Step {
        self.drive(hw, t, power, ticks, gate, |_| (true, t))
    }
}
const PERIOD: u64 = guarded(1_000);
const CAP: u64 = CAP_MS * 1000;
const FLOOR: u16 = 10;
const LIT: Pins = Pins {
    enable: true,
    ticks: 0,
};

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
struct Trace {
    enable: bool,
    ticks: u16,
    rise: Option<u64>,
    /// When the PWM first ran in this rise.
    pulse: Option<u64>,
    fell: u64,
    rises: usize,
    /// Rise and fall of the last enable pulse.
    last: Option<(u64, u64)>,
}
impl Trace {
    /// `fell`: when both pins were low at the start, as at reset.
    fn new(fell: u64) -> Self {
        Self {
            enable: false,
            ticks: 0,
            rise: None,
            pulse: None,
            fell,
            rises: 0,
            last: None,
        }
    }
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
            assert!(gate.quiet, "rose while the radio may send at {t}");
            let quiet = t - self.fell;
            assert!(quiet >= RESTART, "rose {quiet} us after the fall");
            self.rise = Some(t);
            self.pulse = None;
            self.rises += 1;
        }
        if p.enable {
            let on = t - self.rise.unwrap();
            if p.ticks > 0 {
                assert!(on >= SETTLE, "PWM {on} us after the rise");
                if self.pulse.is_none() {
                    // The first pulse needs a sample from after the wait.
                    assert!(gate.start && gate.sampled >= self.rise.unwrap() + SETTLE);
                    self.pulse = Some(t)
                }
            } else {
                // Never high in the dark but while it settles.
                assert!(self.pulse.is_none(), "enable high at zero duty at {t}");
                assert!(on < SETTLE + START_WAIT_US + 1_000, "settled for {on} us");
            }
        }
        if !p.enable && self.enable {
            self.last = Some((self.rise.unwrap(), t));
            self.rise = None;
            self.fell = t
        }
        if !gate.keep {
            assert_eq!(p, Pins::DARK, "closed gate at {t}");
        }
        // A burst may overlap only a lamp past its first full PWM period.
        if p.enable && !gate.quiet {
            assert!(
                self.pulse.is_some_and(|first| t >= first + PERIOD),
                "starting while the radio may send at {t}"
            );
        }
        self.enable = p.enable;
        self.ticks = p.ticks
    }
}

#[test]
fn pwm_starts_40_ms_after_the_actual_rise_however_it_is_polled() {
    // The bench asks for a duty at once; the lamp task polls late or early.
    for seed in 1..=200u64 {
        let mut rng = Rng(0x9e37_79b9_7f4a_7c15 ^ seed);
        let start = RESTART + rng.next(1 << 40);
        let mut seq = Sequencer::new(0);
        let mut pins = Trace::new(0);
        let mut t = start;
        let ticks = 1 + rng.next(1_000) as u16;
        let mut first = None;
        while t - start < 4_000_000 {
            let step = seq.step(&LAMP, t, true, ticks, Gate::OPEN);
            pins.apply(t, &step, Gate::OPEN, true);
            if step.pins.ticks > 0 && first.is_none() {
                first = Some(t - pins.rise.unwrap())
            }
            t += 1 + rng.next(if seed % 2 == 0 { 2_000 } else { 15_000 })
        }
        assert!(first.unwrap() >= SETTLE);
        assert_eq!(pins.rises, 1);
    }
    // The wake hint lands exactly on the end of the settling wait.
    let t0 = RESTART + 7;
    let mut seq = Sequencer::new(0);
    let step = seq.step(&LAMP, t0, true, 375, Gate::OPEN);
    assert_eq!((step.pins, step.wake), (LIT, Some(SETTLE)));
    assert!(seq.strict());
    let step = seq.step(&LAMP, t0 + SETTLE - 1, true, 375, Gate::OPEN);
    assert_eq!((step.pins.ticks, step.wake), (0, Some(1)));
    let step = seq.step(&LAMP, t0 + SETTLE, true, 375, Gate::OPEN);
    assert_eq!((step.pins.ticks, step.wake), (375, Some(PERIOD)));
}

#[test]
fn duty_is_zero_or_at_least_one_percent_at_1_khz() {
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
    // 1 kHz, one tick per microsecond: 1% is a 10 us pulse. Level FULL and
    // a 1000 permille bench duty fill the period, a constant high.
    let hz = 16_000_000 >> LAMP.prescaler;
    assert_eq!(hz / u32::from(LAMP.top), 1_000);
    assert_eq!((LAMP.period_us(), hz), (1_000, 1_000_000));
    assert_eq!(LAMP.cue_ticks(FULL), LAMP.top);
    assert_eq!(LAMP.duty_ticks(1000), LAMP.top);
    assert_eq!(LAMP.duty_ticks(10), FLOOR);
}

/// A sequencer whose PWM runs past the first period, at `t`.
fn running(t: u64) -> Sequencer {
    let mut seq = Sequencer::new(0);
    let rise = t - SETTLE - PERIOD;
    seq.step(&LAMP, rise, true, 375, Gate::OPEN);
    seq.step(&LAMP, rise + SETTLE, true, 375, Gate::OPEN);
    let kept = seq.step(&LAMP, t, true, 375, Gate::OPEN);
    assert!(kept.pins.ticks == 375 && !seq.strict());
    seq
}

#[test]
fn every_turn_off_lowers_both_pins_at_once() {
    let t = 1_000_000;
    // Planned: power no longer wanted, or a zero compare value.
    for (power, ticks) in [(false, 375), (false, 0), (true, 0)] {
        let mut seq = running(t);
        let off = seq.step(&LAMP, t + 1, power, ticks, Gate::OPEN);
        assert_eq!(off.pins, Pins::DARK);
        assert!(off.shown && !off.capped && !seq.lit());
    }
    // Also while settling, before the first pulse.
    let mut seq = Sequencer::new(0);
    seq.step(&LAMP, t, true, 375, Gate::OPEN);
    let off = seq.step(&LAMP, t + 5_000, false, 0, Gate::OPEN);
    assert_eq!(off.pins, Pins::DARK);
    // A closed gate, settling or lit.
    for at in [0, 1, SETTLE - 1, SETTLE, SETTLE + 1_000_000] {
        let mut seq = Sequencer::new(0);
        for before in [0, SETTLE, SETTLE + PERIOD] {
            if before == 0 || before < at {
                seq.step(&LAMP, t + before, true, 375, Gate::OPEN);
            }
        }
        let keep_only = Gate {
            start: false,
            ..Gate::OPEN
        };
        assert!(seq.step(&LAMP, t + at, true, 375, keep_only).pins.enable);
        let cut = seq.step(&LAMP, t + at, true, 375, Gate::SHUT);
        assert_eq!(cut.pins, Pins::DARK);
        assert!(!cut.shown && !cut.capped);
        // No restart while the gate stays closed to a start.
        let again = seq.step(&LAMP, t + at + 400_000, true, 375, keep_only);
        assert_eq!(again.pins, Pins::DARK);
        assert!(!again.shown);
    }
    // The cap counts from the rise, at once and also when polled late.
    for poll in [1, 7_919, 400_000] {
        let mut seq = Sequencer::new(0);
        let mut pins = Trace::new(0);
        let start = 400_123;
        let mut t = start;
        loop {
            let step = seq.step(&LAMP, t, true, 500, Gate::OPEN);
            pins.apply(t, &step, Gate::OPEN, true);
            if !step.pins.enable {
                assert!(step.capped && !step.shown);
                assert!(t - start >= CAP && t - start < CAP + poll);
                break;
            }
            assert!(t - start < CAP);
            t += poll
        }
    }
}

#[test]
fn light_again_waits_350_ms_after_the_fall_and_settles_again() {
    // From reset: both pins low at 5 ms.
    let mut seq = Sequencer::new(5_000);
    let early = seq.step(&LAMP, 5_000 + RESTART - 1, true, 100, Gate::OPEN);
    assert_eq!(
        (early.pins, early.wake, early.shown),
        (Pins::DARK, Some(1), true)
    );
    let t = 5_000 + RESTART;
    assert_eq!(seq.step(&LAMP, t, true, 100, Gate::OPEN).pins, LIT);
    seq.step(&LAMP, t + SETTLE, true, 100, Gate::OPEN);
    // Dark again, then asked at once: the wait comes back in full, and so
    // does the settling.
    let fall = t + SETTLE + 10_000;
    assert_eq!(seq.step(&LAMP, fall, false, 0, Gate::OPEN).pins, Pins::DARK);
    for gap in [1, 100_000, RESTART - 1] {
        let wait = seq.step(&LAMP, fall + gap, true, 100, Gate::OPEN);
        assert_eq!(wait.pins, Pins::DARK);
        assert_eq!(wait.wake, Some(RESTART - gap));
        assert!(wait.shown);
    }
    let again = fall + RESTART;
    let fresh = seq.step(&LAMP, again, true, 100, Gate::OPEN);
    assert_eq!((fresh.pins, seq.rise()), (LIT, Some(again)));
    // An outside cut counts from when the lamp task saw it.
    seq.cut(again + 5);
    assert!(!seq.lit());
    let wait = seq.step(&LAMP, again + 6, true, 100, Gate::OPEN);
    assert_eq!(wait.wake, Some(RESTART - 1));
}

#[test]
fn start_limits_hold_through_settling_and_the_first_period() {
    let t = 1_000_000;
    let sampled = |at| Gate {
        sampled: at,
        ..Gate::OPEN
    };
    let mut seq = Sequencer::new(0);
    seq.step(&LAMP, t, true, 375, sampled(t - 1));
    // The wait is over, but the last sample came before its end.
    let early = seq.step(
        &LAMP,
        t + SETTLE + 2_000,
        true,
        375,
        sampled(t + SETTLE - 1),
    );
    assert_eq!(early.pins, LIT);
    assert!(early.wake.unwrap() <= 1_000);
    // A sample that fails the start limit holds the PWM too.
    let low = Gate {
        start: false,
        ..sampled(t + SETTLE + 3_000)
    };
    assert_eq!(
        seq.step(&LAMP, t + SETTLE + 3_000, true, 375, low).pins,
        LIT
    );
    let first = t + SETTLE + 4_000;
    let go = seq.step(&LAMP, first, true, 375, sampled(first));
    assert_eq!(go.pins.ticks, 375);
    assert!(seq.strict());
    // The start limits stay through the first period and until a later
    // sample meets them, the PWM running meanwhile.
    let mid = seq.step(
        &LAMP,
        first + PERIOD,
        true,
        375,
        sampled(first + PERIOD - 1),
    );
    assert!(mid.pins.ticks == 375 && seq.strict());
    seq.step(
        &LAMP,
        first + PERIOD + 1,
        true,
        375,
        sampled(first + PERIOD),
    );
    assert!(!seq.strict() && seq.lit());
    // Without such a sample the lamp gives up after `START_WAIT_US`.
    let mut seq = Sequencer::new(0);
    seq.step(&LAMP, t, true, 375, Gate::OPEN);
    let stale = sampled(t);
    let held = seq.step(&LAMP, t + SETTLE + START_WAIT_US - 1, true, 375, stale);
    assert_eq!(held.pins, LIT);
    let gone = seq.step(&LAMP, t + SETTLE + START_WAIT_US, true, 375, stale);
    assert!(gone.pins == Pins::DARK && !gone.shown);
    let mut seq = Sequencer::new(0);
    seq.step(&LAMP, t, true, 375, Gate::OPEN);
    let first = t + SETTLE;
    seq.step(&LAMP, first, true, 375, Gate::OPEN);
    let stale = sampled(first);
    let held = seq.step(&LAMP, first + PERIOD + START_WAIT_US - 1, true, 375, stale);
    assert!(held.pins.ticks == 375 && seq.strict());
    let gone = seq.step(&LAMP, first + PERIOD + START_WAIT_US, true, 375, stale);
    assert!(gone.pins == Pins::DARK && !gone.shown);
    // Asked to settle at zero duty, it does not wait for ever either.
    let mut seq = Sequencer::new(0);
    seq.step(&LAMP, t, true, 0, Gate::OPEN);
    let held = seq.step(&LAMP, t + SETTLE + START_WAIT_US - 1, true, 0, Gate::OPEN);
    assert_eq!(held.pins, LIT);
    let gone = seq.step(&LAMP, t + SETTLE + START_WAIT_US, true, 0, Gate::OPEN);
    assert_eq!(gone.pins, Pins::DARK);
}

#[test]
fn random_requests_and_gates_keep_every_pin_rule() {
    let mut rng = Rng(0x2545_f491_4f6c_dd1d);
    let mut seq = Sequencer::new(0);
    let mut pins = Trace::new(0);
    let mut t = 0u64;
    let (mut power, mut ticks) = (false, 0);
    let (mut start, mut keep, mut sampled, mut quiet) = (true, true, 0, true);
    let mut high = 0u64;
    for _ in 0..2_000_000 {
        match rng.next(400) {
            0 => power = !power,
            1 => ticks = rng.next(1_200) as u16,
            2 => {
                start = rng.next(3) != 0;
                keep = rng.next(8) != 0;
            }
            3 => quiet = rng.next(4) != 0,
            _ => (),
        }
        // A new supply sample about every 5 ms, or none for a while.
        if rng.next(5_000) < 4 {
            sampled = t
        }
        let gate = Gate {
            start: start && keep,
            keep,
            sampled,
            quiet,
        };
        let step = seq.step(&LAMP, t, power, ticks, gate);
        pins.apply(t, &step, gate, power);
        if step.pins.enable {
            high = t - pins.rise.unwrap()
        }
        assert!(high < CAP);
        assert_eq!(seq.lit(), step.pins.enable);
        t += 1 + rng.next(1_500);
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
        let mut seq = Sequencer::new(0);
        let first = seq.step(&LAMP, rise, true, 375, Gate::OPEN);
        let same = seq.step(&LAMP, rise, true, 375, Gate::OPEN);
        assert!(first.pins.enable && same.pins.enable && !same.capped);
        assert_eq!(seq.rise(), Some(rise));
    }
}

#[test]
fn cutoff_layers_stay_inside_five_seconds() {
    // The longest enable pulse is the greeting's, settling included.
    let longest = SETTLE / 1000 + Cue::Greeting.duration();
    assert_eq!(longest, 1_540);
    // Every cue ends before the cue cap, the sequencer cap, RTC2 and the
    // power task, and the absolute limit.
    assert_eq!(SETTLE / 1000 + Cue::Seeking.duration(), 3_840);
    assert_eq!(SETTLE / 1000 + Cue::Profile(MAX_PROFILE).duration(), 3_800);
    const { assert!(CUE_MS <= CAP_MS) };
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
    let now = 9_000_000;
    let at = now - 3_000;
    let sample = |kind, mv: Option<u16>| {
        Some(Sample {
            kind,
            mv: mv.map(Reading::mv),
            sampled_start_us: at,
            sampled_end_us: at + 100,
            supply_gen: 0,
        })
    };
    let battery = |mv| Permit {
        pf_high: true,
        sample: sample(Measurement::Tx, mv),
        quiet: true,
        ..Permit::default()
    };
    let open = Gate {
        sampled: at,
        ..Gate::OPEN
    };
    assert_eq!(battery(None).gate(now), Gate::SHUT);
    assert_eq!(battery(Some(FAINT_MV - 1)).gate(now), Gate::SHUT);
    assert_eq!(battery(Some(FAINT_MV)).gate(now), open);
    let usb = |bus, high| Permit {
        usb: true,
        bus,
        calibrated: true,
        sample: sample(
            Measurement::Usb(Source::Qualified),
            Some(if high { 5000 } else { 4660 }),
        ),
        ..Permit::default()
    };
    assert_eq!(usb(true, true).gate(now), open);
    assert_eq!(
        usb(true, false).gate(now),
        Gate {
            start: false,
            ..open
        }
    );
    assert_eq!(usb(false, true).gate(now), Gate::SHUT);
    // Anything that forbids light closes both.
    for p in [
        Permit {
            suspended: true,
            ..usb(true, true)
        },
        Permit {
            held: true,
            ..usb(true, true)
        },
        Permit {
            dead: true,
            ..usb(true, true)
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
        let g = p.gate(now);
        assert!(!g.start && !g.keep, "{p:?}");
    }
}

#[test]
fn battery_start_needs_the_radio_held_off() {
    let now = 9_000_000;
    let cell = |kind| Sample {
        kind,
        mv: Some(r(1500)),
        sampled_start_us: now - 3_000,
        sampled_end_us: now - 2_900,
        supply_gen: 0,
    };
    // A normal image runs the radio: on battery no start, whatever the
    // cell reads under TX. On USB the radio does not matter.
    let radio = Permit {
        pf_high: true,
        sample: Some(cell(Measurement::Tx)),
        ..Permit::default()
    };
    assert!(!radio.quiet);
    let g = radio.gate(now);
    assert!(!g.start && !g.quiet && g.keep, "{g:?}");
    let usb = Permit {
        usb: true,
        bus: true,
        calibrated: true,
        sample: Some(Sample {
            kind: Measurement::Usb(Source::Qualified),
            mv: Some(r(5000)),
            ..cell(Measurement::Tx)
        }),
        ..Permit::default()
    };
    let g = usb.gate(now);
    assert!(g.start && g.quiet, "{g:?}");
    // The bench has no radio.
    let bench = Permit {
        sample: Some(cell(Measurement::Bench)),
        quiet: true,
        ..radio
    };
    assert!(bench.gate(now).start);
    // Steps every 100 us for 10 s with the cell at 1,500 mV: never lit.
    let mut seq = Sequencer::new(0);
    let mut pins = Trace::new(0);
    for t in (now..now + 10_000_000).step_by(100) {
        let gate = radio.gate(t);
        let step = seq.step(&LAMP, t, true, 500, gate);
        pins.apply(t, &step, gate, true);
        assert_eq!(step.pins, Pins::DARK);
        assert!(!step.shown);
    }
    assert_eq!(pins.rises, 0);
    // Losing the exclusion while settling or in the first period darkens
    // at once. Past the first period, after the recheck, bursts may come.
    let loud = Gate {
        quiet: false,
        ..Gate::OPEN
    };
    let rise = 1_000_000;
    for at in [0, SETTLE - 1, SETTLE, SETTLE + PERIOD - 1] {
        let mut seq = Sequencer::new(0);
        seq.step(&LAMP, rise, true, 500, Gate::OPEN);
        if at >= SETTLE {
            let first = seq.step(&LAMP, rise + SETTLE, true, 500, Gate::OPEN);
            assert_eq!(first.pins.ticks, 500);
        }
        let cut = seq.step(&LAMP, rise + at, true, 500, loud);
        assert_eq!(cut.pins, Pins::DARK, "{at}");
        assert!(!cut.shown && !seq.lit());
    }
    let mut seq = Sequencer::new(0);
    seq.step(&LAMP, rise, true, 500, Gate::OPEN);
    seq.step(&LAMP, rise + SETTLE, true, 500, Gate::OPEN);
    let kept = seq.step(&LAMP, rise + SETTLE + PERIOD, true, 500, Gate::OPEN);
    assert!(kept.pins.enable && !seq.strict());
    let lit = seq.step(&LAMP, rise + SETTLE + PERIOD + 1, true, 500, loud);
    assert_eq!(lit.pins.ticks, 500);
    // Without the exclusion the enable never rises, even with a start.
    let mut seq = Sequencer::new(0);
    assert_eq!(seq.step(&LAMP, rise, true, 500, loud).pins, Pins::DARK);
}

#[test]
fn usb_light_needs_the_connect_burst_and_d_plus() {
    // (plugged for 1 s, connect burst passed, D+ connected) -> light.
    for (plugged, tested, connected, ok) in [
        (false, true, true, false),
        (true, false, true, false),
        (true, true, false, false),
        (true, true, true, true),
    ] {
        assert_eq!(bus_ready(plugged, tested, connected), ok);
    }
    assert_eq!(PLUG_MS, 1_000);
    // Limits for a qualified source. No light from any other source.
    assert_eq!(usb_limits(Source::Qualified), Some(MEASURED));
    assert_eq!(usb_limits(Source::Unknown), None);
    assert_eq!(usb_limits(Source::Detached), None);
    assert_eq!(
        (MEASURED.start, MEASURED.keep, MEASURED.lows),
        (4_671, 4_643, 2)
    );
    // Both stay above the D+ monitor's own limit, so the lamp goes dark
    // first.
    const { assert!(MEASURED.keep > VBUS_KEEP_MV) };
    // The burst behind `tested` passes only with a sealed calibration, so
    // without one the lamp has no USB limits at all.
    let good = [Some(r(5_000)); CONNECT_SAMPLES];
    assert_eq!(usb_limits(Source::qualify(false, good)), None);
    assert_eq!(usb_limits(Source::qualify(true, good)), Some(MEASURED));
    // The limits compare the exact calibrated value: 4,670.x mV is not
    // 4,671 mV, and 4,642.x mV is not 4,643 mV.
    let just_below = |mv: u16| {
        (990_000..1_010_000)
            .step_by(7)
            .flat_map(|ppm| (1400..1500).map(move |c| (c, ppm)))
            .map(|(c, ppm)| Reading::convert(Channel::Usb, c, ppm).unwrap())
            .find(|v| v.floor() == mv - 1 && v.ceil() == mv)
            .unwrap()
    };
    for mv in [MEASURED.start, MEASURED.keep] {
        let v = just_below(mv);
        assert!(!v.at_least(mv) && v.at_most(mv));
    }
    let l = Some(MEASURED);
    let mut w = BusWatch::new();
    assert!(
        !w.observe(l, Some(just_below(MEASURED.start)), false, false)
            .start
    );
    for _ in 0..2 {
        assert!(!w.observe(l, Some(r(MEASURED.keep)), true, false).off);
    }
    assert!(
        !w.observe(l, Some(just_below(MEASURED.keep)), true, false)
            .off
    );
    assert!(
        w.observe(l, Some(just_below(MEASURED.keep)), true, false)
            .off
    );
}

#[test]
fn vbus_watch_counts_its_own_lows() {
    let v = |start, off| Verdict { start, off };
    for (limits, source) in [(MEASURED, Source::Qualified)] {
        let l = usb_limits(source);
        let lows = usize::from(limits.lows);
        // Dark: a reading only decides whether a start may come.
        let mut w = BusWatch::new();
        assert_eq!(
            w.observe(l, Some(r(limits.start)), false, false),
            v(true, false)
        );
        assert_eq!(
            w.observe(l, Some(r(limits.start - 1)), false, false),
            v(false, false)
        );
        assert_eq!(w.observe(l, None, false, false), v(false, false));
        // Settling and first period: the start limit, inclusive. A missed
        // reading counts as low.
        for low in [Some(r(limits.start - 1)), None] {
            let mut w = BusWatch::new();
            for i in 1..=lows {
                assert_eq!(w.observe(l, low, true, true).off, i == lows, "{limits:?}");
            }
            let mut w = BusWatch::new();
            assert_eq!(
                w.observe(l, Some(r(limits.start)), true, true),
                v(true, false)
            );
        }
        // Lit: the keep limit, inclusive. A good reading resets the count.
        let mut w = BusWatch::new();
        for _ in 0..5 {
            assert!(!w.observe(l, Some(r(limits.keep)), true, false).off);
        }
        let below = Some(r(limits.keep - 1));
        if lows == 2 {
            assert!(!w.observe(l, below, true, false).off);
            assert!(!w.observe(l, Some(r(limits.keep)), true, false).off);
            assert!(!w.observe(l, below, true, false).off);
        }
        assert!(w.observe(l, below, true, false).off);
    }
    // No limits: a lit lamp goes dark, a dark one may not start.
    let mut w = BusWatch::new();
    assert_eq!(w.observe(None, Some(r(5_000)), true, false), v(false, true));
    assert_eq!(
        w.observe(None, Some(r(5_000)), false, false),
        v(false, false)
    );
}

/// The lamp task as the device runs it: the cue, then the sequencer, woken
/// at the earlier of the two hints.
#[test]
fn every_cue_on_the_pins_keeps_the_board_rules() {
    let cues: Vec<(Cue, usize)> = vec![
        (Cue::Greeting, 1),
        (Cue::Seeking, 3),
        (Cue::Profile(3), 3),
        (Cue::Profile(MAX_PROFILE), 8),
        (Cue::Output(Output::Usb), 1),
        (Cue::Output(Output::Ble), 2),
        (Cue::Battery(Cell::Own), 2),
        (Cue::Battery(Cell::Peer), 3),
    ];
    for (cue, count) in cues {
        for pause in cue.pauses() {
            assert_eq!(pause, PAUSE_MS);
        }
        let mut seq = Sequencer::new(0);
        let mut pins = Trace::new(0);
        let start = 2_000_000;
        let mut t = start;
        let mut pulses = vec![];
        loop {
            let at = (t - start) / 1000;
            let frame = if at < SETTLE / 1000 {
                Some((true, 0))
            } else {
                cue.sample(at - SETTLE / 1000).map(|(level, left)| {
                    if level == 0 && left > SETTLE / 1000 {
                        (false, 0)
                    } else {
                        (true, level)
                    }
                })
            };
            let (power, level) = frame.unwrap_or((false, 0));
            let step = seq.step(&LAMP, t, power, LAMP.cue_ticks(level), Gate::OPEN);
            pins.apply(t, &step, Gate::OPEN, power);
            assert!(step.shown, "{cue:?} refused at {t}");
            if let Some((rise, fall)) = pins.last.take() {
                pulses.push((rise, fall))
            }
            if !step.pins.enable && frame.is_none() {
                break;
            }
            t += 100
        }
        // One enable pulse per flash, each with its settling wait, at least
        // 350 ms apart.
        assert_eq!(pins.rises, count, "{cue:?}");
        assert_eq!(pulses.len(), count, "{cue:?}");
        assert_eq!(pulses[0].0, start);
        assert!(pulses.iter().all(|(rise, fall)| fall - rise < 1_600_000));
        for pair in pulses.windows(2) {
            assert!(pair[1].0 - pair[0].1 >= RESTART);
        }
        let end = pulses.last().unwrap().1 - start;
        assert_eq!(end, 40_000 + cue.duration() * 1000, "{cue:?}");
    }
}
