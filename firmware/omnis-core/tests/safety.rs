use omnis_core::{
    journal::{self, Boot, CHECK, END, Flash, Rotation, START, Step, WORDS},
    power::{Channel, Source, Supply},
    sensor::{self, Bus, Clock, Delta, Diagnostics, Fault},
    supervisor::{Port, State, Supervisor},
};
use std::{cell::Cell, rc::Rc};
#[derive(Default)]
struct Stimulus {
    time: Cell<u32>,
    sensor: Cell<u16>,
    enabled: Cell<bool>,
    ever: Cell<bool>,
    armed: Cell<bool>,
    connected: Cell<bool>,
    lost: Cell<bool>,
    removed: Cell<bool>,
    bus: Cell<u16>,
    status: Cell<u8>,
    low: Cell<bool>,
    after_end: Cell<u32>,
    cut_rise: Cell<bool>,
    drop_at_start: Cell<bool>,
    load: Cell<bool>,
    samples: Cell<usize>,
}
impl Stimulus {
    fn advance(&self, t: u32) {
        self.time.set(self.time.get().wrapping_add(t))
    }
}
struct Fixture {
    samples: Rc<Stimulus>,
    words: [u32; WORDS * 2],
    erases: usize,
    checks: usize,
    ok: bool,
    usb: bool,
    reset: bool,
    history: Vec<(u8, u8)>,
    inverse: u8,
    readbacks: usize,
}
impl Fixture {
    fn blank() -> Self {
        let s = Rc::new(Stimulus::default());
        s.status.set(8);
        s.sensor.set(1900);
        Self {
            samples: s,
            words: [u32::MAX; 2 * WORDS],
            erases: 0,
            checks: 0,
            ok: true,
            usb: false,
            reset: true,
            history: vec![],
            inverse: 0xc1,
            readbacks: 0,
        }
    }
    fn new() -> Self {
        let mut f = Self::blank();
        let mut r = Rotation::begin(&f, true).unwrap();
        while r.advance(&mut f) == Step::Advanced {}
        assert_eq!(journal::boot(&f, true), Boot::Ready(4));
        f
    }
}
impl Clock for Fixture {
    fn now(&self) -> u32 {
        self.samples.time.get()
    }
    fn delay(&mut self, us: u32) {
        self.samples.advance(us)
    }
}
impl Flash for Fixture {
    fn word(&self, i: usize) -> u32 {
        self.words[i]
    }
    fn permit(&mut self, _: bool) -> bool {
        self.checks += 1;
        self.ok
    }
    fn program(&mut self, i: usize, v: u32) -> bool {
        assert!(!self.samples.enabled.get());
        self.words[i] &= v;
        self.delay(43);
        if v == END {
            self.delay(self.samples.after_end.get());
            self.samples.removed.set(self.samples.lost.get())
        }
        true
    }
    fn erase_2ms(&mut self, p: usize) -> bool {
        assert!(!self.samples.enabled.get());
        self.erases += 1;
        self.words[p..p + WORDS].fill(u32::MAX);
        true
    }
}
impl Bus for Fixture {
    fn reset_bus(&mut self) {
        assert!(self.samples.connected.get())
    }
    fn read(&mut self, r: u8) -> u8 {
        self.delay(36);
        match r {
            0 => 0x3e,
            0x3f => self.inverse,
            0x2d => 15,
            2 => self.samples.status.get(),
            3 => 1,
            4 | 5 => 0,
            _ => panic!(),
        }
    }
    fn write(&mut self, r: u8, v: u8) {
        self.delay(42);
        self.history.push((r, v))
    }
    fn low(&self) -> bool {
        assert!(self.samples.connected.get());
        self.samples.low.get()
    }
    fn interrupted(&self) -> bool {
        self.samples.removed.get()
    }
}
impl Port for Fixture {
    fn reset_ok(&self) -> bool {
        self.reset
    }
    fn sample(&mut self, c: Channel) -> Option<u16> {
        self.delay(10);
        match c {
            Channel::System if self.samples.drop_at_start.get() && self.words[4] == START => {
                Some(2749)
            }
            Channel::System => Some(if self.usb { 3250 } else { 3050 }),
            Channel::Sensor => Some(if self.samples.enabled.get() {
                self.samples.sensor.get()
            } else {
                0
            }),
            Channel::Battery => self.battery(),
            Channel::Usb => {
                self.samples.samples.set(self.samples.samples.get() + 1);
                Some(if self.samples.load.get() {
                    4700
                } else {
                    self.samples.bus.get()
                })
            }
        }
    }
    fn supply(&self) -> Supply {
        Supply {
            usb: self.usb,
            ready: self.usb,
            pf_high: true,
            suspended: false,
            transition: self.samples.removed.get(),
            attached: false,
        }
    }
    fn battery(&mut self) -> Option<u16> {
        Some(1500)
    }
    fn load(&mut self, on: bool) {
        assert!(!self.samples.enabled.get());
        self.samples.load.set(on)
    }
    fn power_on(&mut self) {
        assert!(self.words.contains(&START));
        assert!(!self.samples.load.get());
        self.samples.enabled.set(true);
        self.samples.ever.set(true)
    }
    fn off(&mut self) {
        self.samples.armed.set(false);
        self.samples.enabled.set(false);
        self.samples.connected.set(false)
    }
    fn mask_motion(&mut self) {
        self.samples.armed.set(false)
    }
    fn connect_motion(&mut self) {
        assert!(self.samples.enabled.get());
        self.samples.connected.set(true)
    }
    fn arm_motion(&mut self) {
        assert!(self.samples.connected.get());
        self.samples.armed.set(true)
    }
    fn sample_and_cut(&mut self) -> Option<(u16, u32)> {
        self.delay(8);
        self.off();
        if self.samples.cut_rise.get() {
            self.samples.bus.set(150)
        }
        Some((if self.usb { 3250 } else { 3050 }, 460))
    }
    fn critical<T>(&mut self, op: impl FnOnce(&mut Self) -> T) -> T {
        self.readbacks += 1;
        op(self)
    }
}

fn running() -> (Supervisor<Fixture>, Rc<Stimulus>) {
    let f = Fixture::new();
    let h = f.samples.clone();
    let mut s = Supervisor::new(f);
    assert!(s.start(false));
    h.advance(1000);
    s.tick(false);
    assert!(!h.connected.get());
    h.advance(10_000);
    s.tick(false);
    assert!(h.connected.get());
    assert!(!h.armed.get());
    h.advance(4_000);
    s.tick(false);
    h.advance(10_000);
    s.tick(false);
    assert_eq!(s.state(), State::Running);
    assert!(h.armed.get());
    (s, h)
}
#[test]
fn never_energize_on_blank_partial_or_bad_reset() {
    let mut f = Fixture::new();
    f.reset = false;
    let mut g = Fixture::new();
    g.words[4] = START;
    let mut k = Fixture::new();
    k.words[4..7].copy_from_slice(&[START, END, u32::MAX]);
    let mut broken = Fixture::new();
    broken.words[4..7].copy_from_slice(&[START, 0xffff_0001, CHECK]);
    for f in [f, g, k, broken, Fixture::blank()] {
        let h = f.samples.clone();
        let mut s = Supervisor::new(f);
        assert_eq!(s.state(), State::Locked);
        assert!(!s.start(false));
        assert!(!h.ever.get())
    }
}
#[test]
fn decline_during_start_never_raises_power() {
    let f = Fixture::new();
    f.samples.drop_at_start.set(true);
    let h = f.samples.clone();
    let mut s = Supervisor::new(f);
    assert!(!s.start(false));
    assert!(!h.ever.get());
    assert_eq!(&s.idle().unwrap().words[4..7], &[START, END, CHECK]);
}
#[test]
fn every_single_bit_corruption_or_gap_locks() {
    let mut f = Fixture::new();
    f.words[4..7].copy_from_slice(&[START, END, CHECK]);
    for i in [0, 1, 2, 3, 4, 5, 6, 10, WORDS, 2 * WORDS - 1] {
        for bit in 0..32 {
            f.words[i] ^= 1 << bit;
            assert_eq!(journal::boot(&f, true), Boot::Locked);
            f.words[i] ^= 1 << bit;
        }
    }
    f.words.copy_within(0..4, WORDS);
    assert_eq!(journal::boot(&f, true), Boot::Locked);
}
#[test]
fn voltage_gate_each_partial_and_commit_last() {
    let mut f = Fixture::blank();
    let mut r = Rotation::begin(&f, true).unwrap();
    for _ in 0..3 + 9 * 5 {
        f.ok = false;
        assert_eq!(r.advance(&mut f), Step::Wait);
        f.ok = true;
        assert_eq!(r.advance(&mut f), Step::Advanced);
        assert_eq!(journal::boot(&f, true), Boot::Locked);
    }
    assert_eq!(f.erases, 45);
    assert_eq!(f.checks, 96);
    assert_eq!(r.advance(&mut f), Step::Complete);
    assert_eq!(f.checks, 97);
    assert_eq!(journal::boot(&f, true), Boot::Ready(4));
}
#[test]
fn rollover_reserves_last_fifteen_and_restarts_erase() {
    let mut f = Fixture::new();
    for i in (4..4 + 324 * 3).step_by(3) {
        f.words[i..i + 3].copy_from_slice(&[START, END, CHECK])
    }
    assert_eq!(journal::boot(&f, true), Boot::Ready(4 + 324 * 3));
    f.words[976..979].copy_from_slice(&[START, END, CHECK]);
    assert_eq!(journal::boot(&f, true), Boot::Rotate);
    let mut r = Rotation::begin(&f, false).unwrap();
    for _ in 0..10 {
        assert_eq!(r.advance(&mut f), Step::Advanced)
    }
    assert_eq!(journal::boot(&f, true), Boot::Locked);
    let old = f.erases;
    let mut r = Rotation::begin(&f, true).unwrap();
    while r.advance(&mut f) == Step::Advanced {}
    assert_eq!(f.erases - old, 45);
    assert_eq!(journal::boot(&f, true), Boot::Ready(WORDS + 4))
}
#[test]
fn no_automatic_recovery_for_ambiguous_headers() {
    let mut f = Fixture::new();
    f.words[3] = u32::MAX;
    f.words.copy_within(0..4, WORDS);
    assert!(Rotation::begin(&f, true).is_none())
}
#[test]
fn clean_close_requires_live_checks_then_cut_then_two_words() {
    let (mut s, h) = running();
    s.stop();
    assert!(!h.enabled.get());
    assert!(!h.armed.get());
    assert_eq!(s.state(), State::Off);
    let f = s.idle().unwrap();
    assert_eq!(&f.words[4..7], &[START, END, CHECK]);
    assert_eq!(f.history[0..3], [(0x41, 0xba), (0x3a, 0x5a), (0x41, 0xb5)]);
    assert!(
        f.history
            .windows(3)
            .any(|w| w == [(0x7f, 255), (5, 6), (0x7f, 0)])
    );
    assert!(f.history.ends_with(&[(0x41, 0xba), (2, 0), (0x41, 0xb5)]))
}
#[test]
fn power_event_between_end_and_check_or_no_reserve() {
    for lost in [true, false] {
        let (mut s, h) = running();
        h.lost.set(lost);
        if !lost {
            h.after_end.set(100)
        }
        s.stop();
        assert_eq!(s.state(), State::Locked);
        assert_eq!(&s.idle().unwrap().words[4..7], &[START, END, u32::MAX]);
        assert!(!s.start(false));
    }
}
#[test]
fn usb_rise_at_cut_without_detect_locks() {
    let (mut s, h) = running();
    h.cut_rise.set(true);
    s.stop();
    assert_eq!(s.state(), State::Locked);
    assert_eq!(s.idle().unwrap().words[6], u32::MAX)
}
#[test]
fn stop_before_first_motion_never_completes_record() {
    let mut s = Supervisor::new(Fixture::new());
    s.start(false);
    s.stop();
    assert_eq!(s.state(), State::Locked);
    assert_eq!(s.idle().unwrap().words[6], u32::MAX)
}
#[test]
fn load_is_exclusive_and_uses_post_release_samples() {
    let mut f = Fixture::new();
    f.usb = true;
    f.samples.bus.set(4770);
    let h = f.samples.clone();
    let mut s = Supervisor::new(f);
    assert_eq!(s.test_source(), Source::Bounded);
    assert!(!h.load.get());
    assert_eq!(h.samples.get(), 24);
    assert!(s.start(false));
    let count = h.samples.get();
    assert_eq!(s.test_source(), Source::Unknown);
    assert_eq!(h.samples.get(), count)
}
#[test]
fn trip_on_bad_status_or_overdue_period() {
    for (status, time) in [(0, 0), (12, 0), (8, 960_001)] {
        let (mut s, h) = running();
        h.status.set(status);
        h.advance(time);
        s.tick(true);
        assert_eq!(s.state(), State::Locked);
        assert!(!h.enabled.get());
        assert!(!s.start(false))
    }
}
#[test]
fn bench_pulse_trip_reboot_and_manual_service() {
    for (v, fault) in [
        (1801, Fault::Simulated),
        (1998, Fault::Simulated),
        (1800, Fault::Voltage),
        (1999, Fault::Voltage),
        (2200, Fault::Voltage),
    ] {
        let mut f = Fixture::new();
        f.usb = true;
        f.samples.bus.set(5000);
        f.samples.sensor.set(v);
        let h = f.samples.clone();
        let mut s = Supervisor::new(f);
        assert!(s.start(true));
        s.tick(false);
        h.advance(10_000);
        s.tick(false);
        assert_eq!(s.fault, Some(fault));
        assert!(!h.enabled.get());
        assert!(!h.armed.get());
        assert_eq!(journal::boot(s.idle().unwrap(), true), Boot::Locked);
        s.service(true);
        for _ in 0..49 {
            s.advance()
        }
        assert_eq!(s.state(), State::Off);
        assert!(!h.enabled.get())
    }
}
#[test]
fn stuck_high_needs_three_observations_with_displacement() {
    let mut f = Fixture::new();
    f.samples.status.set(136);
    f.samples.connected.set(true);
    let mut d = Diagnostics::default();
    assert!(d.check(&mut f).is_ok());
    assert!(d.check(&mut f).is_ok());
    assert_eq!(d.check(&mut f), Err(Fault::Stuck));
}

#[test]
fn startup_voltage_and_timeout_are_fail_closed() {
    for (mv, time) in [(0, 150_000), (2051, 1)] {
        let f = Fixture::new();
        let h = f.samples.clone();
        h.sensor.set(mv);
        let mut s = Supervisor::new(f);
        assert!(s.start(false));
        h.advance(time);
        s.tick(false);
        assert!(!h.enabled.get());
        assert_eq!(s.state(), State::Locked);
        assert!(!s.start(false))
    }
}

#[test]
fn motion_deadline_and_stuck_pin() {
    let mut f = Fixture::new();
    f.samples.connected.set(true);
    f.samples.low.set(true);
    let mut d = Diagnostics::default();
    assert_eq!(d.check(&mut f), Err(Fault::Stuck));
    f.samples.status.set(136);
    let start = f.now();
    let mut d = Diagnostics::default();
    assert!(d.check(&mut f).is_ok());
    assert!(!d.expired(start + 9_999_999));
    assert!(d.expired(start + 10_000_000));
    f.samples.time.set(start + 10_000_000);
    assert_eq!(d.check(&mut f), Err(Fault::Stuck));
}
#[test]
fn inverse_id_and_cpi_and_signed_rotation() {
    let mut f = Fixture::new();
    f.inverse = 0;
    assert_eq!(sensor::identity(&mut f), Err(Fault::Identity));
    assert_eq!(sensor::configure(&mut f, 201), Err(Fault::Resolution));
    assert_eq!(Delta::decode(0, 255, 0x87), Delta { x: -2048, y: 2047 });
    assert_eq!(Delta::decode(255, 0, 0xf0), Delta { x: -1, y: 0 });
    let mut r = sensor::Rotation::default();
    let mut xy = (0, 0);
    for _ in 0..1000 {
        let d = r.apply(Delta { x: 1, y: 0 });
        xy.0 += d.x;
        xy.1 += d.y
    }
    assert_eq!(xy, (819, 573))
}
