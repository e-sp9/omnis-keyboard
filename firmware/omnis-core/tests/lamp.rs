//! The charge pump's edge order, the sequencer shared by the normal image
//! and the bench, and the cutoff arithmetic.
use omnis_core::light::*;

const RESTART: u64 = guarded(RESTART_AFTER_LIGHT_US);
const CAP: u64 = CAP_MS * 1000;

struct Rng(u64);
impl Rng {
    fn next(&mut self, n: u64) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0 % n
    }
}

/// The rule itself, written out without the implementation: which half
/// cycle may follow which.
const ALLOWED: [(Pump, Pump); 7] = [
    (Pump::Low, Pump::Low),
    (Pump::Low, Pump::Charge),
    (Pump::Charge, Pump::Charge),
    (Pump::Charge, Pump::Lift),
    (Pump::Lift, Pump::Lift),
    (Pump::Lift, Pump::Charge),
    // The only way to stop: both outputs fall together at the end of the
    // high half of LED_PUMP.
    (Pump::Lift, Pump::Low),
];

/// Pin levels as the PWM peripheral makes them, tick by tick, from the
/// words it loads. Counter up, one word per cycle, two channel groups.
struct Pwm {
    pins: (bool, bool),
    edges: usize,
}
impl Pwm {
    fn new() -> Self {
        Self {
            pins: (false, false),
            edges: 0,
        }
    }
    /// Set both pins at the same instant, checking the board's rule.
    fn set(&mut self, led_on: bool, led_pump: bool) {
        let next = (led_on, led_pump);
        if next == self.pins {
            return;
        }
        self.edges += 1;
        let half = |(on, pump)| Pump::from_levels(on, pump).expect("LED_PUMP high alone");
        let pair = (half(self.pins), half(next));
        assert!(ALLOWED.contains(&pair), "{pair:?}");
        self.pins = next
    }
    fn cycle(&mut self, word: u32) {
        for tick in 0..CYCLE_TICKS {
            let level = |compare: u16| {
                let reached = tick >= compare & 0x7fff;
                if compare & 0x8000 != 0 {
                    !reached
                } else {
                    reached
                }
            };
            self.set(level(word as u16), level((word >> 16) as u16))
        }
    }
    /// STOP: the running cycle ends, then both pins go to their latches.
    fn stop(&mut self) {
        self.set(false, false)
    }
}
fn period(lit: u16) -> &'static [u32] {
    &TABLE[window(lit)..][..usize::from(CYCLES)]
}

#[test]
fn pump_edges_follow_the_board_order_and_nothing_else() {
    let all = [Pump::Low, Pump::Charge, Pump::Lift];
    for last in all {
        for next in all {
            assert_eq!(
                next.may_follow(last),
                ALLOWED.contains(&(last, next)),
                "{last:?} to {next:?}"
            );
        }
    }
    // LED_ON alone falling after a low half of LED_PUMP.
    assert!(!Pump::Low.may_follow(Pump::Charge));
    // Starting with LED_PUMP high, before anything is charged.
    assert!(!Pump::Lift.may_follow(Pump::Low));
    assert_eq!(Pump::from_levels(false, true), None);
}

#[test]
fn wrong_orders_are_detected() {
    // (LED_ON, LED_PUMP) compare values, as the PWM loads them.
    let word = |on: u16, pump: u16| u32::from(on) | u32::from(pump) << 16;
    let (top, half) = (CYCLE_TICKS, CYCLE_TICKS / 2);
    let lit = word(0x8000 | top, half);
    let dark = word(0x8000, 0x7fff);
    assert_eq!(halves(lit), Some([Pump::Charge, Pump::Lift]));
    assert_eq!(halves(dark), Some([Pump::Low, Pump::Low]));
    assert!(ordered(Pump::Low, &[dark, lit, lit, dark, lit]));
    // LED_PUMP high first and low second, the usual polarity: the cycle
    // ends on a low half, so stopping there drops LED_ON alone.
    let reversed = word(0x8000 | top, 0x8000 | half);
    assert_eq!(halves(reversed), Some([Pump::Lift, Pump::Charge]));
    assert!(!ordered(Pump::Low, &[reversed]));
    assert!(!ordered(Pump::Lift, &[reversed]));
    // LED_ON falls in the middle of the cycle, or a tick away from the
    // edge of LED_PUMP.
    for on in [half, half - 1, half + 1, top - 1] {
        assert!(!ordered(Pump::Low, &[word(0x8000 | on, half)]), "{on}");
    }
    // LED_PUMP switches with LED_ON low, or never switches.
    assert!(!ordered(Pump::Low, &[word(0x8000, half)]));
    assert!(!ordered(Pump::Low, &[word(0x8000 | top, 0x7fff)]));
    // The first cycle must not rise from dark with both at once.
    assert!(!ordered(Pump::Low, &[word(0x8000 | top, 0)]));
    // A lit cycle cannot follow one that ended charging.
    assert!(!ordered(Pump::Charge, &[dark]));
}

#[test]
fn every_brightness_and_every_change_keeps_the_order_on_the_pins() {
    assert_eq!(CYCLE_TICKS, 160, "100 kHz from 16 MHz");
    assert_eq!((CYCLES, TABLE.len()), (100, 200), "1 kHz dimming");
    for lit in 0..=CYCLES {
        assert!(ordered(Pump::Low, period(lit)));
        let mut pwm = Pwm::new();
        period(lit).iter().for_each(|&w| pwm.cycle(w));
        pwm.stop();
        // Two instants with an edge in every lit cycle, and one stop.
        assert_eq!(pwm.edges, 2 * usize::from(lit) + usize::from(lit > 0));
        let on = period(lit).iter().filter(|&&w| w == TABLE[0]).count();
        assert_eq!(on, usize::from(lit));
    }
    // Any brightness after any other, and a stop after any cycle.
    let mut rng = Rng(0x2545_f491_4f6c_dd1d);
    for _ in 0..200 {
        let mut pwm = Pwm::new();
        for _ in 0..1 + rng.next(4) {
            let words = period(rng.next(u64::from(CYCLES) + 1) as u16);
            words.iter().for_each(|&w| pwm.cycle(w));
        }
        let words = period(rng.next(u64::from(CYCLES) + 1) as u16);
        for &w in &words[..rng.next(u64::from(CYCLES)) as usize] {
            pwm.cycle(w)
        }
        pwm.stop();
        assert_eq!(pwm.pins, (false, false));
    }
    assert_eq!(window(u16::MAX), 0);
}

#[test]
fn both_pins_are_always_driven() {
    for cnf in [LED_ON_CNF, LED_PUMP_CNF] {
        assert_eq!(cnf & 0b11, 0b11, "output with the input buffer off");
        assert_eq!(cnf >> 2 & 0b11, 0, "no pull");
        assert_eq!(cnf >> 16, 0, "no sense");
    }
    assert_eq!(LED_ON_CNF >> 8 & 0b111, 0, "S0S1");
    assert_eq!(LED_PUMP_CNF >> 8 & 0b111, 3, "H0H1");
}

/// The pump over time, checked against the sequencer's rules after every
/// step.
struct Trace {
    rise: Option<u64>,
    fell: u64,
    /// Start and end of every lit period.
    lit: Vec<(u64, u64)>,
}
impl Trace {
    fn new(fell: u64) -> Self {
        Self {
            rise: None,
            fell,
            lit: vec![],
        }
    }
    fn step(&mut self, seq: &mut Sequencer, t: u64, cycles: u16, allowed: bool) -> Step {
        let step = seq.drive(t, cycles, allowed, |_| (true, t));
        assert!(step.cycles == 0 || step.cycles == cycles.min(CYCLES));
        assert_eq!(seq.lit(), step.cycles > 0);
        match (self.rise, step.cycles) {
            (None, 1..) => {
                assert!(allowed, "lit without a permit at {t}");
                assert!(t - self.fell >= RESTART, "only {} us dark", t - self.fell);
                self.rise = Some(t)
            }
            (Some(_), 1..) => assert!(allowed, "lit on without a permit at {t}"),
            (Some(rise), 0) => {
                self.lit.push((rise, t));
                self.rise = None;
                self.fell = t
            }
            _ => (),
        }
        step
    }
}

#[test]
fn every_turn_off_stops_the_pump_in_the_same_step() {
    let t = 1_000_000;
    let lit = || {
        let mut seq = Sequencer::new(0);
        assert_eq!(seq.drive(t, 50, true, |_| (true, t)).cycles, 50);
        seq
    };
    for (cycles, allowed, shown) in [(0, true, true), (0, false, true), (50, false, false)] {
        let mut seq = lit();
        let mut written = None;
        let off = seq.drive(t + 1, cycles, allowed, |n| {
            written = Some(n);
            (true, t + 1)
        });
        assert_eq!(written, Some(0));
        assert_eq!((off.cycles, off.shown, off.capped), (0, shown, false));
        assert!(!seq.lit());
        // A permit that comes back does not shorten the wait.
        let again = seq.drive(t + 2, 50, true, |_| (true, t + 2));
        assert_eq!((again.cycles, again.wake), (0, Some(RESTART - 1)));
    }
    // The cap counts from the start, at once and also when polled late.
    for poll in [1, 7_919, 400_000] {
        let mut seq = lit();
        let mut now = t;
        loop {
            now += poll;
            let step = seq.drive(now, 50, true, |_| (true, now));
            if step.cycles == 0 {
                assert!(step.capped && !step.shown);
                assert!(now - t >= CAP && now - t < CAP + poll);
                break;
            }
            assert!(now - t < CAP);
            assert_eq!(step.wake, Some(CAP - (now - t)));
        }
    }
}

#[test]
fn light_again_waits_350_ms_by_the_slowest_clock() {
    // An RC clock 5 % fast counts 367.5 ms in 350 ms.
    assert_eq!(RESTART, 350_000 + 31 + 17_500);
    // From reset: both pins low at 5 ms.
    let mut seq = Sequencer::new(5_000);
    let mut at = |t, cycles| seq.drive(t, cycles, true, |_| (true, t));
    let early = at(5_000 + RESTART - 1, 10);
    assert_eq!(
        (early.cycles, early.wake, early.shown),
        (0, Some(1), true),
        "still wanted"
    );
    let t = 5_000 + RESTART;
    assert_eq!(at(t, 10).cycles, 10);
    let fall = t + 10_000;
    assert_eq!(at(fall, 0).cycles, 0);
    for gap in [1, 100_000, RESTART - 1] {
        assert_eq!(at(fall + gap, 10).wake, Some(RESTART - gap));
    }
    let again = fall + RESTART;
    assert_eq!(at(again, 10).cycles, 10);
    // A cut from outside counts from when it was made.
    seq.cut(again + 5);
    assert_eq!(seq, Sequencer::Dark { fell: again + 5 });
    // One that finds the lamp dark does not move the time.
    seq.cut(again + 500);
    assert_eq!(seq, Sequencer::Dark { fell: again + 5 });
}

#[test]
fn random_requests_and_permits_keep_every_rule() {
    let mut lit = 0;
    for seed in 1..=60u64 {
        let mut rng = Rng(0x9e37_79b9_7f4a_7c15 ^ seed);
        let mut seq = Sequencer::new(0);
        let mut pins = Trace::new(0);
        let (mut t, mut cycles, mut allowed) = (0, 0, true);
        for _ in 0..20_000 {
            t += 1 + rng.next(20_000);
            if rng.next(20) == 0 {
                cycles = rng.next(3) as u16 * rng.next(80) as u16
            }
            if rng.next(60) == 0 {
                allowed = rng.next(4) > 0
            }
            pins.step(&mut seq, t, cycles, allowed);
        }
        for &(rise, fall) in &pins.lit {
            assert!(fall - rise < CAP + 20_000)
        }
        lit += pins.lit.len()
    }
    assert!(lit > 1_000);
}

#[test]
fn same_tick_and_wrapping_clock_never_trip_the_cutoff() {
    let cutoff = (CUTOFF_MS * 1000) as u32;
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
}

#[test]
fn cutoff_layers_stay_inside_five_seconds_with_an_rc_clock() {
    // Every cue ends before the cue cap, the sequencer cap, RTC2 and the
    // power task, and the absolute limit.
    assert_eq!(Cue::Greeting.duration(), 1_500);
    assert_eq!(Cue::Seeking.duration(), 3_800);
    assert_eq!(Cue::Profile(MAX_PROFILE).duration(), 3_760);
    const { assert!(CUE_MS <= CAP_MS && CAP_MS < CUTOFF_MS && CUTOFF_MS < MAX_ON_MS) };
    // RTC2 at 32.768 kHz, started in the same masked section as the pump.
    // Starting and clearing take up to one tick each. The oscillator may
    // run 5 % slow.
    assert_eq!(CLOCK_ERROR_PPM, 50_000);
    let slowest = 32_768.0 * 0.95;
    let latest_ms = f64::from(CUTOFF_TICKS + 2) * 1000.0 / slowest;
    assert!(latest_ms < 4_948.0, "{latest_ms}");
    // At least 50 ms are left for interrupt latency and flash stalls.
    assert!(MAX_ON_MS as f64 - latest_ms > 50.0);
    // The sequencer's own cap comes first by the same clock.
    const { assert!(CUTOFF_TICKS < 1 << 24) };
}

/// The lamp task as the device runs it: the cue, then the sequencer.
#[test]
fn every_cue_on_the_pins_keeps_the_board_rules() {
    let cues = [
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
        let mut seq = Sequencer::new(0);
        let mut pins = Trace::new(0);
        let start = 2_000_000;
        let mut t = start;
        while let Some((level, _)) = cue.sample((t - start) / 1000) {
            let step = pins.step(&mut seq, t, cue_cycles(level), true);
            assert!(step.shown, "{cue:?} refused at {t}");
            assert_eq!(step.cycles > 0, level > 0, "{cue:?} waits at {t}");
            t += 100
        }
        pins.step(&mut seq, t, 0, true);
        assert_eq!(t, start + cue.duration() * 1000);
        assert_eq!(pins.lit.len(), count, "{cue:?}");
        assert!(pins.lit.iter().all(|(rise, fall)| fall - rise <= 1_500_000));
    }
}
