use omnis_core::{light::*, pins::*, power::Battery};

const AWAKE: Boot = Boot {
    reset: Reset::Wake,
    lit: false,
    usb: false,
    mv: Some(1400),
};
const LEAD: u64 = LAMP.settle_ms as u64;
/// The first millisecond at which the lamp may light.
const T0: usize = BOOT_MS as usize;
const ADVERTISING: Link = Link {
    radio: Radio::Advertising,
    ..Link::START
};
const CONNECTED: Link = Link {
    radio: Radio::Connected,
    ..Link::START
};

/// One sample per millisecond: (enable, level).
struct Sim {
    light: Light,
    now: u64,
    trace: Vec<(bool, u16)>,
    /// The next reading and how many readings the lamp asked for.
    mv: Option<u16>,
    asked: usize,
    answer: bool,
}
impl Sim {
    fn new(right: bool, hw: &Hardware, boot: Boot) -> Self {
        let mut light = Light::new(right, hw, boot);
        light.bus(boot.usb);
        // An image that keeps the radio quiet through every start, as the
        // bench does. `radio_keeps_battery_cues_dark` covers the others.
        light.quiet(true);
        Self {
            light,
            now: 0,
            trace: vec![],
            mv: boot.mv,
            asked: 0,
            answer: true,
        }
    }
    /// A periodic reading updates the warning.
    fn battery(&mut self, mv: Option<u16>) {
        self.light.battery(mv);
        self.reading(mv)
    }
    /// A new reading of the cell that permits light, `None` for a failed one.
    fn reading(&mut self, mv: Option<u16>) {
        self.mv = mv;
        self.light.cell(mv, self.light.request_id())
    }
    /// The power task revokes the permit; later readings find `mv`.
    fn revoke(&mut self, mv: Option<u16>) {
        self.mv = mv;
        self.light.cell(None, None)
    }
    /// USB with its plug-in checks done.
    fn usb(&mut self, on: bool) {
        self.light.usb(on);
        self.light.bus(on)
    }
    fn left(boot: Boot) -> Self {
        Self::new(false, &LAMP, boot)
    }
    /// A left hand whose greeting has finished.
    fn settled() -> Self {
        let mut sim = Self::left(AWAKE);
        sim.run(5_000);
        assert_eq!(sim.sessions().len(), 1);
        sim.trace.clear();
        sim
    }
    /// Three readings in a row between the two limits: the cell is low.
    fn low_cell(&mut self) {
        for _ in 0..WARN_SAMPLES {
            self.battery(Some(FAINT_MV + 30))
        }
    }
    fn run(&mut self, ms: u64) {
        for _ in 0..ms {
            let mut f = self.light.poll(self.now);
            if self.light.wants_cell() && self.answer {
                // Taken with the lamp dark. The reading wakes the lamp task
                // again within the same millisecond.
                assert!(!f.power);
                self.asked += 1;
                self.reading(self.mv);
                f = self.light.poll(self.now);
                assert!(!self.light.wants_cell());
            }
            assert!(f.power || f.level == 0, "level without power");
            self.trace.push((f.power, f.level));
            self.now += 1
        }
    }
    /// The user's profile key, with the new host already connected.
    fn switch_profile(&mut self, profile: u8) {
        self.switch_to(Link {
            profile,
            ..CONNECTED
        })
    }
    fn switch_to(&mut self, link: Link) {
        self.light.pressed(Key::Profile, self.now);
        self.light.link(link, self.now)
    }
    /// Start and length of each period with the enable high.
    fn pulses(&self) -> Vec<(usize, usize)> {
        spans(&self.trace, |s| s.0)
    }
    /// Start and length of each cue: enable pulses less than `GAP_MS`
    /// apart belong to the same one.
    fn sessions(&self) -> Vec<(usize, usize)> {
        let mut out: Vec<(usize, usize)> = vec![];
        for (start, len) in self.pulses() {
            match out.last_mut() {
                Some(last) if start - (last.0 + last.1) < GAP_MS as usize => {
                    last.1 = start + len - last.0
                }
                _ => out.push((start, len)),
            }
        }
        out
    }
    /// Start and length of each period with LED current.
    fn flashes(&self) -> Vec<(usize, usize)> {
        spans(&self.trace, |s| s.1 > 0)
    }
    fn peak(&self) -> u16 {
        self.trace.iter().map(|s| s.1).max().unwrap_or(0)
    }
    fn dark(&self) -> bool {
        self.sessions().is_empty()
    }
}
fn spans<T>(trace: &[T], on: impl Fn(&T) -> bool) -> Vec<(usize, usize)> {
    let mut out: Vec<(usize, usize)> = vec![];
    let mut previous = false;
    for (i, sample) in trace.iter().enumerate() {
        let now = on(sample);
        if now && !previous {
            out.push((i, 0))
        }
        if now {
            out.last_mut().unwrap().1 += 1
        }
        previous = now
    }
    out
}
fn every_cue() -> Vec<Cue> {
    let mut cues = vec![
        Cue::Greeting,
        Cue::Seeking,
        Cue::Output(Output::Usb),
        Cue::Output(Output::Ble),
        Cue::Battery(Cell::Own),
        Cue::Battery(Cell::Peer),
    ];
    cues.extend((0..=u8::MAX).map(Cue::Profile));
    cues
}

#[test]
fn every_cue_ends_within_the_cap() {
    for cue in every_cue() {
        // Settling wait, then the cue. Each dark pause lowers the enable
        // for longer than the board's wait before the next rise.
        assert!(LEAD + cue.duration() < CUE_MS);
        assert!(LEAD + cue.duration() <= 3_840);
        for pause in cue.pauses() {
            assert!(u64::from(pause - LAMP.settle_ms) * 1000 >= RESTART_AFTER_LIGHT_US + 10_000);
        }
        assert_eq!(cue.sample(cue.duration()), None);
        assert_eq!(cue.sample(cue.duration() - 1).map(|s| s.1), Some(1));
    }
    assert_eq!(Cue::Greeting.duration(), 1_500);
    assert_eq!(Cue::Seeking.duration(), 3_800);
}

#[test]
fn cap_cuts_a_cue_that_would_run_long() {
    // A misconfigured settling time must not keep the enable high.
    let slow = Hardware {
        settle_ms: 6_000,
        ..LAMP
    };
    let mut sim = Sim::new(false, &slow, AWAKE);
    sim.run(20_000);
    assert_eq!(sim.sessions(), [(T0, CUE_MS as usize)]);
    assert_eq!(sim.peak(), 0);
}

#[test]
fn random_events_never_break_the_cap_or_the_gap() {
    for right in [false, true] {
        let mut sim = Sim::new(right, &LAMP, AWAKE);
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let mut random = |n: u64| {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed % n
        };
        let (mut held, mut lit) = (false, 0u64);
        for _ in 0..400_000 {
            if random(150) == 0 {
                let now = sim.now;
                match random(8) {
                    0 => sim.light.pressed(Key::Profile, now),
                    1 => sim.light.pressed(Key::Output, now),
                    2 | 3 => sim.light.link(
                        Link {
                            radio: [Radio::Idle, Radio::Advertising, Radio::Connected]
                                [random(3) as usize],
                            profile: random(3) as u8,
                            prefers: [Output::Usb, Output::Ble][random(2) as usize],
                            usb_ready: random(2) == 0,
                        },
                        now,
                    ),
                    4 => sim.battery(Some(1100 + random(200) as u16)),
                    5 => sim.light.peer_battery(random(2) == 0),
                    6 => sim.usb(random(4) == 0),
                    _ => {
                        held = random(4) == 0;
                        sim.light.hold(held)
                    }
                }
            }
            sim.run(1);
            lit = if sim.light.lit() { lit + 1 } else { 0 };
            assert!(lit <= CUE_MS);
            assert!(!(held && sim.trace.last().unwrap().0));
        }
        let sessions = sim.sessions();
        assert!(sessions.len() >= if right { 1 } else { 50 });
        assert!(sessions.iter().all(|s| s.1 as u64 <= CUE_MS));
        for pair in sessions.windows(2) {
            assert!((pair[1].0 - pair[0].0 - pair[0].1) as u64 >= GAP_MS);
        }
    }
}

#[test]
fn wake_times_reproduce_the_millisecond_timeline() {
    let script = |sim: &mut Sim| match sim.now {
        700 => sim.switch_to(Link {
            profile: 2,
            ..ADVERTISING
        }),
        2_600 => sim.low_cell(),
        9_000 => sim.light.link(CONNECTED, 9_000),
        _ => (),
    };
    let mut fine = Sim::left(AWAKE);
    let mut sparse = Light::new(false, &LAMP, AWAKE);
    sparse.quiet(true);
    let (mut frame, mut due) = (Frame::DARK, 0);
    for now in 0..700_000 {
        script(&mut fine);
        fine.run(1);
        let event = matches!(now, 700 | 2_600 | 9_000);
        if event {
            let mut proxy = Sim {
                light: sparse,
                now,
                trace: vec![],
                mv: None,
                asked: 0,
                answer: true,
            };
            script(&mut proxy);
            sparse = proxy.light
        }
        if event || now >= due {
            frame = sparse.poll(now);
            due = frame.wake.map_or(u64::MAX, |ms| now + ms);
            assert_ne!(frame.wake, Some(0));
            if sparse.wants_cell() {
                // The power task's reading wakes the lamp task.
                sparse.cell(AWAKE.mv, sparse.request_id());
                frame = sparse.poll(now);
                due = frame.wake.map_or(u64::MAX, |ms| now + ms);
            }
        }
        let (power, level) = fine.trace[now as usize];
        assert_eq!(frame.power, power, "at {now} ms");
        assert!(frame.level > 0 || level == 0, "at {now} ms");
    }
    // Greeting, profile 3, seeking, then a warning every ten minutes.
    assert_eq!(fine.sessions().len(), 5);
    assert_eq!(fine.flashes().len(), 11);
}

#[test]
fn shutdown_darkens_at_once_and_for_good() {
    let mut sim = Sim::left(AWAKE);
    sim.run(BOOT_MS + 500);
    assert!(sim.light.lit() && sim.peak() == FULL);
    sim.light.shutdown();
    sim.trace.clear();
    sim.run(1);
    sim.switch_profile(1);
    sim.low_cell();
    sim.light.peer_battery(true);
    sim.light.hold(false);
    sim.run(1_300_000);
    assert!(sim.dark() && !sim.light.lit());
    assert_eq!(sim.light.poll(sim.now), Frame::DARK);
}

#[test]
fn hold_darkens_and_drops_what_was_queued() {
    let mut sim = Sim::left(AWAKE);
    sim.run(BOOT_MS + 500);
    sim.light.hold(true);
    sim.trace.clear();
    sim.run(1);
    sim.switch_profile(1);
    sim.run(5_000);
    assert!(sim.dark());
    sim.light.hold(false);
    sim.run(5_000);
    assert!(sim.dark(), "a cue requested during the hold is stale");
    sim.switch_profile(2);
    sim.run(5_000);
    assert_eq!(sim.flashes().len(), 3);
}

#[test]
fn greeting_restarts_after_a_brief_hold_at_boot() {
    // The power task asks for a dark lamp a few milliseconds in.
    let mut sim = Sim::left(AWAKE);
    sim.run(BOOT_MS + 12);
    sim.light.hold(true);
    sim.run(3);
    sim.light.hold(false);
    sim.run(10_000);
    let lead = LEAD as usize;
    assert_eq!(
        sim.sessions(),
        [(T0, 12), (T0 + 12 + GAP_MS as usize, lead + 1_500)]
    );
    // A greeting that was already bright is not shown twice.
    let mut sim = Sim::left(AWAKE);
    sim.run(BOOT_MS + GREET_RETRY_MS);
    sim.light.hold(true);
    sim.run(3);
    sim.light.hold(false);
    sim.run(10_000);
    assert_eq!(sim.sessions().len(), 1);
    // A hold from the start only postpones it.
    let mut sim = Sim::left(AWAKE);
    sim.light.hold(true);
    sim.run(BOOT_MS + 700);
    sim.light.hold(false);
    sim.run(10_000);
    assert_eq!(sim.sessions(), [(T0 + 700, lead + 1_500)]);
    // A hold that outlasts the first seconds leaves no late greeting.
    for release in [GREET_UNTIL_MS, 60_000] {
        let mut sim = Sim::left(AWAKE);
        sim.light.hold(true);
        sim.run(release + 1);
        sim.light.hold(false);
        sim.run(10_000);
        assert!(sim.dark());
    }
    let mut sim = Sim::left(AWAKE);
    sim.light.hold(true);
    sim.run(GREET_UNTIL_MS);
    sim.light.hold(false);
    sim.run(10_000);
    assert_eq!(sim.sessions().len(), 1);
}

#[test]
fn greeting_needs_a_clean_start_and_a_healthy_cell() {
    let greets = |boot: Boot| {
        let mut sim = Sim::left(boot);
        sim.run(10_000);
        match sim.sessions()[..] {
            [] => false,
            [(T0, len)] => {
                assert_eq!(len as u64, LEAD + 1_500);
                assert_eq!(sim.flashes().len(), 1);
                true
            }
            _ => panic!("greeting repeated"),
        }
    };
    for reset in [Reset::Supply, Reset::Pin, Reset::Wake] {
        assert!(greets(Boot { reset, ..AWAKE }));
    }
    assert!(!greets(Boot {
        reset: Reset::Fault,
        ..AWAKE
    }));
    let weak = |mv| Boot { mv, ..AWAKE };
    assert!(greets(weak(Some(GREET_MV))));
    assert!(!greets(weak(Some(GREET_MV - 1))));
    assert!(!greets(weak(None)));
    assert!(greets(Boot {
        usb: true,
        mv: None,
        ..AWAKE
    }));
    // A fault or a weak cell only skips the greeting.
    for boot in [
        Boot {
            reset: Reset::Fault,
            ..AWAKE
        },
        weak(Some(FAINT_MV)),
    ] {
        let mut sim = Sim::left(boot);
        sim.run(1_000);
        sim.switch_profile(1);
        sim.run(3_000);
        assert_eq!(sim.flashes().len(), 2);
    }
}

#[test]
fn reset_reason_register_is_decoded() {
    assert_eq!(Reset::from_reason(0), Reset::Supply);
    assert_eq!(Reset::from_reason(1), Reset::Pin);
    // OFF: a GPIO DETECT, that is a key, woke the chip from System OFF.
    assert_eq!(Reset::from_reason(1 << 16), Reset::Key);
    assert_eq!(Reset::from_reason(1 << 16 | 1 << 20 | 1), Reset::Key);
    for wake in 17..=20 {
        assert_eq!(Reset::from_reason(1 << wake), Reset::Wake);
        assert_eq!(Reset::from_reason(1 << wake | 1), Reset::Wake);
    }
    for fault in 1..=3 {
        assert_eq!(Reset::from_reason(1 << fault), Reset::Fault);
        assert_eq!(Reset::from_reason(1 << fault | 1 << 16 | 1), Reset::Fault);
    }
}

#[test]
fn brownout_with_the_lamp_on_keeps_it_dark_on_battery() {
    let boot = Boot {
        reset: Reset::Supply,
        lit: true,
        ..AWAKE
    };
    let mut sim = Sim::left(boot);
    sim.run(1_000);
    sim.switch_profile(1);
    sim.low_cell();
    sim.light.peer_battery(true);
    sim.run(700_000);
    assert!(sim.dark() && sim.light.locked());
    // USB carries the load, so the cell cannot sag.
    sim.light.peer_battery(false);
    sim.usb(true);
    sim.switch_profile(2);
    sim.run(3_000);
    assert_eq!(sim.flashes().len(), 3);
    assert!(!sim.light.locked());
    // The note alone is not a brownout after another kind of reset.
    for reset in [Reset::Pin, Reset::Wake] {
        let mut sim = Sim::left(Boot { reset, ..boot });
        sim.run(3_000);
        assert_eq!(sim.sessions().len(), 1);
    }
}

#[test]
fn nothing_lights_while_the_input_capacitor_charges() {
    // Every kind of request in the first two seconds waits for 2 s.
    for usb in [false, true] {
        let mut sim = Sim::left(Boot { usb, ..AWAKE });
        sim.run(100);
        sim.light.pressed(Key::Output, sim.now);
        sim.switch_to(Link {
            profile: 1,
            prefers: Output::Ble,
            ..ADVERTISING
        });
        sim.low_cell();
        sim.light.peer_battery(true);
        sim.run(20_000);
        assert!(sim.trace[..T0].iter().all(|s| !s.0 && s.1 == 0));
        // On battery the greeting fails its 1200 mV test. The next
        // request needs a separate reading on the next poll.
        assert_eq!(sim.sessions()[0].0, T0 + usize::from(!usb));
        assert!(sim.sessions().len() >= 3);
    }
    // A reset without a greeting waits just the same.
    let mut sim = Sim::left(Boot {
        reset: Reset::Fault,
        ..AWAKE
    });
    sim.switch_profile(1);
    sim.run(5_000);
    assert_eq!(sim.sessions(), [(T0, LEAD as usize + 640)]);
}

#[test]
fn cell_below_the_replace_level_gets_no_cue_at_all() {
    let mut sim = Sim::left(Boot {
        mv: Some(FAINT_MV - 1),
        ..AWAKE
    });
    sim.run(1_000);
    sim.switch_profile(1);
    for _ in 0..5 {
        sim.battery(Some(FAINT_MV - 1))
    }
    sim.light.peer_battery(true);
    sim.run(1_300_000);
    assert!(sim.dark());
    // At the replace level itself every cue but the greeting is allowed.
    sim.light.peer_battery(false);
    sim.battery(Some(FAINT_MV));
    sim.switch_profile(2);
    sim.run(2_000);
    assert_eq!(sim.flashes().len(), 3);
}

#[test]
fn own_cell_warning_comes_before_the_replace_level() {
    let warns = |readings: &[u16], usb: bool| {
        let mut sim = Sim::settled();
        sim.usb(usb);
        for &mv in readings {
            sim.battery(Some(mv));
            sim.run(60_000)
        }
        match sim.flashes().len() {
            0 => false,
            2 => true,
            n => panic!("{n} flashes"),
        }
    };
    assert!(warns(&[1199, 1175, 1150], false));
    assert!(!warns(&[1199, 1175, 1150], true), "USB carries the load");
    assert!(!warns(&[1200, 1200, 1200], false));
    assert!(!warns(&[1149, 1149, 1149], false), "too low to light");
    assert!(!warns(&[1199, 1199], false), "three readings in a row");
    assert!(!warns(&[1199, 1199, 1200, 1199, 1199], false));
    assert!(!warns(&[1199, 1199, 1149, 1199, 1199], false));
}

#[test]
fn battery_warning_is_dim_brief_and_ten_minutes_apart() {
    let mut sim = Sim::settled();
    for minute in 0..35 {
        sim.battery(Some(1180));
        sim.run(60_000);
        assert_eq!(sim.dark(), minute < 2, "third reading in a row");
    }
    let sessions = sim.sessions();
    assert_eq!(sessions.len(), 4);
    assert_eq!(sessions[0].0, 2 * 60_000);
    for pair in sessions.windows(2) {
        assert_eq!((pair[1].0 - pair[0].0) as u64, WARN_EVERY_MS);
    }
    assert!(sessions.iter().all(|s| s.1 as u64 == LEAD + 560));
    assert_eq!(sim.flashes().len(), 8);
    assert!(sim.flashes().iter().all(|f| f.1 == 80));
    assert_eq!(sim.peak(), DIM);
    // A healthy reading in between ends the warning without resetting
    // the ten minutes.
    sim.trace.clear();
    sim.battery(Some(1250));
    sim.run(60_000);
    sim.low_cell();
    sim.run(WARN_EVERY_MS);
    assert_eq!(sim.sessions().len(), 1);
}

#[test]
fn each_hand_warns_for_its_own_cell_and_left_for_both() {
    let mut right = Sim::new(true, &LAMP, AWAKE);
    right.run(5_000);
    right.trace.clear();
    right.light.peer_battery(true);
    right.run(2_000);
    assert!(right.dark());
    right.low_cell();
    right.run(2_000);
    assert_eq!(right.flashes().len(), 2);

    let mut left = Sim::settled();
    left.light.peer_battery(true);
    left.low_cell();
    left.run(WARN_EVERY_MS);
    // Own cell with two blinks first, the right-hand cell with three after.
    let sessions = left.sessions();
    assert_eq!(sessions.len(), 2);
    assert_eq!(left.flashes().len(), 2 + 3);
    assert!(sessions[0].1 < sessions[1].1);
    assert_eq!(
        (sessions[1].0 - sessions[0].0 - sessions[0].1) as u64,
        GAP_MS
    );
}

#[test]
fn profile_number_is_the_blink_count() {
    for profile in 0..MAX_PROFILE {
        let mut sim = Sim::settled();
        let stored = Link {
            profile: profile + 1,
            ..CONNECTED
        };
        sim.light.link(stored, sim.now);
        sim.switch_profile(profile);
        sim.run(5_000);
        let flashes = sim.flashes();
        assert_eq!(flashes.len(), usize::from(profile) + 1);
        assert!(flashes.iter().all(|f| f.1 == 120));
        let every = 120 + usize::from(PAUSE_MS);
        assert!(flashes.windows(2).all(|p| p[1].0 - p[0].0 == every));
        assert_eq!(sim.peak(), FULL);
        assert_eq!(sim.sessions().len(), 1);
    }
    let mut sim = Sim::settled();
    sim.switch_profile(u8::MAX);
    sim.run(MAX_ON_MS);
    assert_eq!(sim.flashes().len(), usize::from(MAX_PROFILE));
}

#[test]
fn settings_loaded_at_boot_are_not_user_actions() {
    let mut sim = Sim::settled();
    let stored = Link {
        profile: 2,
        prefers: Output::Ble,
        ..CONNECTED
    };
    sim.light.link(stored, sim.now);
    sim.run(5_000);
    assert!(sim.dark());
    // A key press explains a change for two seconds only.
    sim.light.pressed(Key::Profile, sim.now);
    sim.light.pressed(Key::Output, sim.now);
    sim.run(ARMED_MS + 1);
    sim.light.link(Link::START, sim.now);
    sim.run(5_000);
    assert!(sim.dark());
}

#[test]
fn output_switch_shows_usb_and_ble_differently() {
    let show = |prefers| {
        let mut sim = Sim::settled();
        let other = if prefers == Output::Usb {
            Output::Ble
        } else {
            Output::Usb
        };
        let link = Link {
            prefers: other,
            usb_ready: true,
            ..CONNECTED
        };
        sim.light.link(link, sim.now);
        sim.light.pressed(Key::Output, sim.now);
        sim.light.link(Link { prefers, ..link }, sim.now);
        sim.run(5_000);
        assert_eq!(sim.sessions().len(), 1);
        sim
    };
    let usb = show(Output::Usb);
    assert_eq!(usb.flashes(), [(LEAD as usize, 800)]);
    assert!(
        usb.trace[LEAD as usize..][..800]
            .iter()
            .all(|s| s.1 == FULL)
    );
    let ble = show(Output::Ble);
    assert_eq!(ble.flashes().len(), 2);
    assert!(ble.trace.iter().filter(|s| s.1 == FULL).count() < 40);
}

#[test]
fn user_action_cuts_the_running_cue() {
    let mut sim = Sim::left(AWAKE);
    sim.run(BOOT_MS + 500);
    sim.switch_profile(1);
    sim.run(5_000);
    let sessions = sim.sessions();
    assert_eq!(sessions[0], (T0, 500));
    assert_eq!(sessions[1].0 as u64, BOOT_MS + 500 + GAP_MS);
    assert_eq!(spans(&sim.trace[T0 + 900..], |s| s.1 > 0)[..2].len(), 2);
    // A second switch replaces the first before it is shown.
    let mut sim = Sim::settled();
    sim.switch_profile(1);
    sim.run(LEAD + 40);
    sim.switch_profile(2);
    sim.run(100);
    sim.light.pressed(Key::Profile, sim.now);
    sim.light.link(CONNECTED, sim.now);
    sim.run(5_000);
    let flashes: Vec<_> = sim.flashes().iter().map(|f| f.1).collect();
    assert_eq!(flashes, [40, 120]);
}

#[test]
fn ambient_cues_wait_for_the_running_cue() {
    // Advertising starts during the greeting and is shown after it.
    let mut sim = Sim::left(AWAKE);
    sim.run(10);
    sim.light.link(ADVERTISING, sim.now);
    sim.run(2_500);
    sim.low_cell();
    sim.run(12_000);
    let sessions = sim.sessions();
    let lead = LEAD as usize;
    assert_eq!(
        sessions,
        [
            (T0, lead + 1_500),
            (T0 + lead + 1_900, lead + 3_800),
            (T0 + 2 * lead + 6_100, lead + 560)
        ]
    );
    // The host connects before the greeting ends: nothing left to say.
    let mut sim = Sim::left(AWAKE);
    sim.light.link(ADVERTISING, 0);
    sim.run(1_000);
    sim.light.link(CONNECTED, sim.now);
    sim.run(10_000);
    assert_eq!(sim.sessions().len(), 1);
}

#[test]
fn seeking_follows_the_radio() {
    let mut sim = Sim::settled();
    sim.light.link(ADVERTISING, sim.now);
    sim.run(5_000);
    assert_eq!(sim.sessions(), [(0, (LEAD + 3_800) as usize)]);
    assert_eq!(sim.flashes().len(), 3);
    assert_eq!(sim.peak(), SOFT);

    // It stops when the host connects.
    let mut sim = Sim::settled();
    sim.light.link(ADVERTISING, sim.now);
    sim.run(1_200);
    sim.light.link(CONNECTED, sim.now);
    sim.run(5_000);
    // The first pulse ended at 1040 ms; the host came during the pause.
    assert_eq!(sim.sessions(), [(0, 1_040)]);

    // A flapping link shows it once a minute at most.
    sim.trace.clear();
    for _ in 0..5 {
        sim.light.link(ADVERTISING, sim.now);
        sim.run(5_000);
        sim.light.link(CONNECTED, sim.now);
        sim.run(5_000);
    }
    assert!(sim.dark());
    sim.run(10_000);
    sim.light.link(ADVERTISING, sim.now);
    sim.run(5_000);
    assert_eq!(sim.sessions().len(), 1);
    // The user's own switch always gets its wait shown.
    sim.trace.clear();
    sim.switch_to(Link {
        profile: 1,
        ..ADVERTISING
    });
    sim.run(10_000);
    assert_eq!(sim.sessions().len(), 2);

    // USB already serves the host unless BLE is preferred.
    for (prefers, shown) in [(Output::Usb, 0), (Output::Ble, 1)] {
        let mut sim = Sim::settled();
        let wired = Link {
            usb_ready: true,
            prefers,
            ..ADVERTISING
        };
        sim.light.link(wired, sim.now);
        sim.run(5_000);
        assert_eq!(sim.sessions().len(), shown);
    }
}

#[test]
fn right_hand_ignores_host_events() {
    let mut sim = Sim::new(true, &LAMP, AWAKE);
    sim.run(5_000);
    assert_eq!(sim.sessions().len(), 1);
    sim.trace.clear();
    sim.light.pressed(Key::Output, sim.now);
    sim.switch_to(Link {
        profile: 1,
        prefers: Output::Ble,
        ..ADVERTISING
    });
    sim.run(10_000);
    assert!(sim.dark());
}

#[test]
fn enable_rises_and_falls_once_per_flash_at_standard_drive() {
    // The enable pin is next to the radio: standard drive, below 10 kHz.
    assert_eq!(PIN_CNF & 0b11, 0b11, "output with the input buffer off");
    assert_eq!(PIN_CNF >> 8 & 0b111, 0, "S0S1");
    assert_eq!(PIN_CNF >> 2, 0, "no pull, no drive strength, no sense");
    // One enable pulse per flash, each with its settling wait, low for the
    // rest of each dark pause.
    let mut sim = Sim::left(AWAKE);
    sim.run(5_000);
    sim.switch_to(Link {
        profile: 2,
        prefers: Output::Ble,
        ..ADVERTISING
    });
    sim.run(10_000);
    sim.light.pressed(Key::Output, sim.now);
    sim.light.link(CONNECTED, sim.now);
    sim.run(3_000);
    sim.low_cell();
    sim.light.peer_battery(true);
    sim.run(3_000);
    let flashes = [1, 3, 3, 1, 2, 3];
    let sessions = sim.sessions();
    assert_eq!(sessions.len(), flashes.len());
    let lead = LEAD as usize;
    for (&(start, len), count) in sessions.iter().zip(flashes) {
        let cue = &sim.trace[start..start + len];
        let pulses = spans(cue, |s| s.0);
        assert_eq!(pulses.len(), count);
        for &(at, n) in &pulses {
            let flash = spans(&cue[at..at + n], |s| s.1 > 0);
            assert_eq!(flash, [(lead, n - lead)]);
        }
        for pair in pulses.windows(2) {
            let low = pair[1].0 - pair[0].0 - pair[0].1;
            assert_eq!(low, usize::from(PAUSE_MS - LAMP.settle_ms));
        }
    }
    // A user who hammers the profile key cannot speed the enable up.
    let mut sim = Sim::settled();
    for press in 0..400u32 {
        sim.switch_profile(1 + (press % 2) as u8);
        sim.run(25);
    }
    let sessions = sim.sessions();
    assert!(sessions.len() > 10);
    for pair in sessions.windows(2) {
        assert!((pair[1].0 - pair[0].0) as u64 > GAP_MS, "under 2.5 Hz");
    }
}

#[test]
fn duty_follows_the_level_squared_up_to_the_standard_brightness() {
    for (top, peak) in [(3, 1000), (500, 750), (1_000, 140), (32_767, 1000)] {
        let hw = Hardware { top, peak, ..LAMP };
        let full = hw.duty_ticks(peak);
        assert_eq!(hw.cue_ticks(0), 0);
        assert_eq!(hw.cue_ticks(FULL), full);
        assert_eq!(hw.cue_ticks(u16::MAX), full);
        let mut previous = 0;
        let floor = hw.floor_ticks();
        for level in 1..=FULL {
            let ticks = hw.cue_ticks(level);
            assert!((floor..=full.max(floor)).contains(&ticks) && ticks >= previous);
            previous = ticks
        }
        assert_eq!(hw.duty_ticks(0), 0);
        assert_eq!(hw.duty_ticks(1000), top);
        assert_eq!(hw.duty_ticks(u16::MAX), top);
    }
    // 1 kHz: 1 MHz clock, 1000 ticks. Standard 100%, soft 48%, dim 27%.
    assert_eq!((LAMP.prescaler, LAMP.top), (4, 1000));
    assert_eq!(LAMP.cue_ticks(FULL), LAMP.duty_ticks(1000));
    assert_eq!(LAMP.cue_ticks(SOFT), LAMP.duty_ticks(480));
    assert_eq!(LAMP.cue_ticks(DIM), LAMP.duty_ticks(266));
    assert_eq!(LAMP.duty_ticks(200), 200);
}

#[test]
fn lamp_pins_are_free_on_both_boards() {
    // The same two pins on either hand: a left image on a right board, or
    // the reverse, can only switch the lamp.
    let used = [
        R0, R1, R2, R3, C0_IO, C1_IO, C2_IO, C3_IO, C4_IO, C5_IO, RESET_N, VBAT_SENSE, VBUS_MON,
        ADC_EN, PF_N, SPARE, ENC_A, ENC_B, ENC_PU_A, ENC_PU_B, SENS_MON, SCLK_MCU, SDIO_MCU,
        NCS_MCU, MOTION_MCU, SENS_EN, SDIO_DIR,
    ];
    assert_eq!((LAMP.enable, LAMP.pwm), (pin(0, 31), pin(1, 0)));
    assert!(!used.contains(&LAMP.enable) && !used.contains(&LAMP.pwm));
    assert_eq!(
        (LAMP.enable_high, LAMP.pwm_high, LAMP.settle_ms),
        (true, true, 40)
    );
    // nRF52840 analog inputs AIN0..=AIN7. The enable is AIN7, and the three
    // SAADC channels sit on other pins.
    let analog = [2, 3, 4, 5, 28, 29, 30, 31].map(|bit| pin(0, bit));
    let ain = |p: u8| analog.iter().position(|&a| a == p).map(|i| i as u8);
    assert_eq!(ain(LAMP.enable), Some(7));
    assert_eq!(ain(LAMP.pwm), None);
    assert_eq!(ain(VBAT_SENSE), Some(VBAT_AIN));
    assert_eq!(ain(VBUS_MON), Some(VBUS_AIN));
    assert_eq!(ain(SENS_MON), Some(SENS_AIN));
    assert!(![VBAT_AIN, VBUS_AIN, SENS_AIN].contains(&7));
}

#[test]
fn thresholds_follow_the_battery_monitor() {
    let after_three = |mv| {
        let mut battery = Battery::default();
        (0..3).map(|_| battery.update(mv, false)).last().unwrap()
    };
    // The monitor asks for a new cell below 1150 mV and stops at 1100 mV.
    assert_eq!(after_three(1100), Some(0));
    assert_eq!(after_three(FAINT_MV - 1), Some(5));
    assert!(after_three(FAINT_MV).unwrap() > 5);
    // After a reading, the board allows the 10 mA start of the lamp on top
    // of a +8 dBm burst, 14.1 mA, or of the CPU and that burst, 18.3 mA, and
    // 3 mA lit, all from the 3.113 V system rail at 70% efficiency, through
    // the 0.8195 ohm of an old alkaline cell, from a reading 21.63 mV too
    // high. The hardware may shut down at up to 1025 mV.
    let sagged = |reading: u16, ma: f64| {
        let open = f64::from(reading) / 1000.0 - 0.02163;
        let watts = 3.113 * ma / 1000.0 / 0.70;
        (open + (open * open - 4.0 * 0.8195 * watts).sqrt()) / 2.0 * 1000.0
    };
    for (ma, mv) in [(24.1, 1044.3), (28.3, 1028.0), (21.3, 1054.8)] {
        assert!((sagged(FAINT_MV, ma) - mv).abs() < 0.1, "{ma} mA");
        assert!(sagged(FAINT_MV, ma) > 1025.0);
        assert!(sagged(GREET_MV, ma) > sagged(FAINT_MV, ma));
    }
    // The board's limit: 29.07 mA in all after the reading.
    assert!(sagged(FAINT_MV, 29.07) >= 1025.0 && sagged(FAINT_MV, 29.2) < 1025.0);
    // A lower gate would not keep that margin.
    assert!(sagged(1145, 28.3) < 1025.0);
    assert_eq!((GREET_MV, WARN_MV), (FAINT_MV + 50, FAINT_MV + 50));
    assert_eq!(
        (BOOT_MS, OPTICAL_AFTER_LIGHT_US, RESTART_AFTER_LIGHT_US),
        (2_000, 350_000, 350_000)
    );
    assert_eq!((LAMP.settle_ms, PAUSE_MS), (40, 400));
    assert_eq!(LIT_NOTE[1], !LIT_NOTE[0]);
}

#[test]
fn usb_removal_mid_cue_goes_dark_and_waits_for_a_new_reading() {
    // USB, then a 1100 mV cell takes over 20 ms into the greeting.
    let mut sim = Sim::left(Boot {
        usb: true,
        mv: None,
        ..AWAKE
    });
    sim.run(BOOT_MS + 20);
    assert!(sim.trace.last().unwrap().0);
    sim.light.usb(false);
    sim.revoke(Some(1100));
    sim.run(1);
    assert!(!sim.trace.last().unwrap().0 && !sim.light.lit());
    // A low reading, then nothing new: still dark.
    sim.reading(Some(1100));
    sim.switch_profile(1);
    sim.run(5_000);
    assert_eq!(sim.sessions().len(), 1);
    // Only a fresh reading at the replace level lets it light again.
    sim.reading(Some(FAINT_MV));
    sim.switch_profile(2);
    sim.run(5_000);
    assert_eq!(sim.sessions().len(), 2);
}

#[test]
fn revoked_reading_stops_a_running_cue_on_battery() {
    let mut sim = Sim::settled();
    sim.switch_profile(2);
    sim.run(LEAD + 50);
    assert!(sim.light.lit());
    sim.revoke(None);
    sim.run(1);
    assert!(!sim.light.lit() && !sim.trace.last().unwrap().0);
    sim.switch_profile(1);
    sim.run(5_000);
    assert_eq!(sim.sessions().len(), 1);
    // A cell swapped under USB is not read on USB: no reading, no light.
    sim.usb(true);
    sim.revoke(None);
    sim.usb(false);
    sim.switch_profile(2);
    sim.run(5_000);
    assert_eq!(sim.sessions().len(), 1);
}

#[test]
fn usb_start_waits_for_the_plug_in_checks() {
    let mut sim = Sim::left(Boot {
        usb: true,
        mv: None,
        ..AWAKE
    });
    sim.light.bus(false);
    sim.run(5_000);
    assert!(sim.dark(), "no greeting before the checks");
    sim.switch_profile(1);
    sim.run(3_000);
    assert!(sim.dark());
    sim.light.bus(true);
    sim.switch_profile(2);
    sim.run(3_000);
    assert_eq!(sim.flashes().len(), 3);
    // A lit cue goes on when VBUS dips under the start level.
    sim.trace.clear();
    sim.switch_profile(1);
    sim.run(LEAD + 10);
    sim.light.bus(false);
    sim.run(3_000);
    // The pin gate, not the cue, ends light when the checks stop holding.
    assert_eq!(sim.sessions(), [(0, LEAD as usize + 640)]);
}

#[test]
fn right_hand_woken_by_a_key_skips_the_greeting() {
    let greets = |right, reset| {
        let mut sim = Sim::new(right, &LAMP, Boot { reset, ..AWAKE });
        sim.run(10_000);
        !sim.dark()
    };
    // The key may be up before the matrix first looks at it.
    assert!(!greets(true, Reset::Key));
    assert!(greets(true, Reset::Wake), "USB woke it");
    assert!(greets(true, Reset::Supply));
    assert!(greets(false, Reset::Key));
    // The right hand still warns for its own cell after such a wake.
    let mut sim = Sim::new(
        true,
        &LAMP,
        Boot {
            reset: Reset::Key,
            ..AWAKE
        },
    );
    sim.run(3_000);
    sim.low_cell();
    sim.run(2_000);
    assert_eq!(sim.flashes().len(), 2);
}

#[test]
fn peer_warning_stops_while_the_right_hand_is_away() {
    let mut sim = Sim::settled();
    sim.light.peer_battery(true);
    sim.run(2_000);
    assert_eq!(sim.flashes().len(), 3);
    // The link drops: no more warnings, however long it stays down.
    sim.light.peer_battery(false);
    sim.trace.clear();
    sim.run(3 * WARN_EVERY_MS);
    assert!(sim.dark());
    // RMK repeats no unchanged level after a reconnect, so the last report
    // comes back with the link, ten minutes after the last warning.
    sim.light.peer_battery(true);
    sim.run(2_000);
    assert_eq!(sim.flashes().len(), 3);
}

#[test]
fn each_cue_on_battery_waits_for_a_reading_taken_after_it_was_asked_for() {
    // Even the delayed greeting starts after the radio.
    let mut sim = Sim::settled();
    assert_eq!(sim.asked, 1);
    // Every later cue asks for one, even right after a periodic reading.
    sim.switch_profile(1);
    sim.run(3_000);
    assert_eq!((sim.asked, sim.flashes().len()), (2, 2));
    sim.battery(Some(1400));
    sim.run(10);
    sim.switch_profile(2);
    sim.run(3_000);
    assert_eq!((sim.asked, sim.flashes().len()), (3, 5));
    // Without an answer the cue waits, dark, and is not used up.
    sim.answer = false;
    sim.trace.clear();
    sim.switch_profile(1);
    sim.run(500);
    assert!(sim.dark() && sim.light.wants_cell());
    sim.light.link(ADVERTISING, sim.now);
    sim.run(500);
    assert!(sim.dark() && sim.light.wants_cell());
    // A reading that comes shows the user's cue first, then the wait for
    // the host, with a reading of its own.
    sim.answer = true;
    let asked = sim.asked;
    sim.run(6_000);
    let sessions = sim.sessions();
    assert_eq!(sessions.len(), 2);
    assert_eq!(sessions[0], (1_000, LEAD as usize + 640));
    assert_eq!(sim.asked, asked + 2);
    // A failed or low reading drops the cue.
    sim.mv = Some(FAINT_MV - 1);
    sim.trace.clear();
    sim.switch_profile(2);
    sim.run(5_000);
    assert!(sim.dark() && !sim.light.wants_cell());
    // On USB no reading is needed.
    let mut usb = Sim::left(Boot {
        usb: true,
        mv: None,
        ..AWAKE
    });
    usb.run(5_000);
    usb.switch_profile(1);
    usb.run(3_000);
    assert_eq!((usb.asked, usb.sessions().len()), (0, 2));
    // A greeting shown again after a brief hold is a new cue.
    let mut sim = Sim::left(AWAKE);
    sim.run(BOOT_MS + 12);
    sim.light.hold(true);
    sim.run(3);
    sim.light.hold(false);
    sim.run(5_000);
    assert_eq!((sim.asked, sim.sessions().len()), (2, 2));
}

#[test]
fn radio_keeps_battery_cues_dark() {
    // A normal image runs the radio, which may send during a start. On
    // battery no cue starts, not even the greeting, and none asks for a
    // reading.
    let mut sim = Sim::left(AWAKE);
    sim.light.quiet(false);
    sim.light.link(ADVERTISING, 0);
    sim.run(3_000);
    sim.switch_profile(1);
    sim.low_cell();
    sim.run(20_000);
    assert!(sim.dark());
    assert_eq!(sim.asked, 0);
    // On USB the radio does not matter.
    sim.usb(true);
    sim.switch_profile(2);
    sim.run(3_000);
    assert_eq!(sim.flashes().len(), 3);
    // Back on battery: dark again.
    sim.usb(false);
    sim.trace.clear();
    sim.switch_profile(3);
    sim.run(3_000);
    assert!(sim.dark());
    assert_eq!(sim.asked, 0);
    // Light::new starts without the exclusion.
    let mut fresh = Light::new(false, &LAMP, AWAKE);
    for now in 0..10_000 {
        assert!(!fresh.poll(now).power);
        assert!(!fresh.wants_cell());
    }
}
