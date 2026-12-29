use omnis_core::{
    calibration::{
        CAPTURE_TEMP, Capture, DIE_MAX_AGE_US, DIE_START_LEFT_US, Die, Gains, Point, RUN_SPAN,
        START_SPAN, STOP_SPAN,
    },
    journal::{self, Boot, CHECK, END, Flash, Rotation, START, Step, WORDS},
    light::{Dark, OPTICAL_AFTER_LIGHT_US},
    power::{
        CONNECT_SAMPLES, Channel, OpticalGate, Reading, SENSOR_EVERY_US, SENSOR_MV, SENSOR_RAW_MV,
        SYSTEM_MIN_MV, Source, Supply, VBUS_ABSENT_MV, VBUS_CONNECT_MV, VBUS_KEEP_MV, VBUS_MAX_MV,
    },
    sensor::{self, Bus, Clock, Delta, Diagnostics, Fault},
    supervisor::{Port, REGULATOR_US, Rail, State, Supervisor},
};
use std::{
    cell::{Cell, RefCell},
    rc::Rc,
};
#[derive(Default)]
struct Stimulus {
    time: Cell<u32>,
    sensor: Cell<u16>,
    /// The sensor supply.
    enabled: Cell<bool>,
    /// The logic supply and when it rose.
    regulator: Cell<bool>,
    regulated: Cell<u32>,
    ever: Cell<bool>,
    armed: Cell<bool>,
    connected: Cell<bool>,
    lost: Cell<bool>,
    /// VBUSDETECT after a plug.
    inserted: Cell<bool>,
    /// The latch of USBDETECTED.
    detected: Cell<bool>,
    /// The power-fail comparator has warned.
    warned: Cell<bool>,
    uncalibrated: Cell<bool>,
    vsys: Cell<u16>,
    sag: Cell<bool>,
    reject: Cell<bool>,
    torn: Cell<bool>,
    low_after_status: Cell<bool>,
    removed: Cell<bool>,
    bus: Cell<u16>,
    status: Cell<u8>,
    low: Cell<bool>,
    after_end: Cell<u32>,
    cut_rise: Cell<bool>,
    drop_at_start: Cell<bool>,
    samples: Cell<usize>,
    /// ADC readings on any channel.
    reads: Cell<usize>,
    /// When SENS_MON was read, on any supply.
    sensed: RefCell<Vec<u32>>,
    /// Registers read from the sensor.
    spi_reads: Cell<usize>,
    lamp_high: Cell<bool>,
    lamp_rises: Cell<u32>,
    lamp_fell: Cell<Option<u32>>,
    lamp_asked: Cell<bool>,
    lamp_gap: Cell<Option<u32>>,
    /// Overrides `sensor` with an exact, non-whole-mV reading.
    exact: Cell<Option<Reading>>,
    offsets: Cell<u32>,
    offset_fails: Cell<bool>,
    /// An event while the lamp is checked, before a start or a stop.
    at_lamp_check: Cell<Option<Event>>,
    /// What happens around an edge of the optical supplies.
    edge: Cell<Option<(Rail, When, Event)>>,
    /// Edges issued.
    edges: Cell<u32>,
    /// An event during the reading with this number.
    at_read: Cell<Option<(usize, Event)>>,
    /// The die now and at the calibration, in 0.25 °C.
    die: Cell<Option<i32>>,
    die_calibrated: Cell<i32>,
    /// When `die` was read, judged on the RTC as the device does. `None`:
    /// just now.
    die_read: Cell<Option<u32>>,
    /// SENS_MON with the sensor supply down.
    leak: Cell<u16>,
    /// The warning comes while the last VSYS sample is taken.
    warn_at_cut: Cell<bool>,
    /// VSYS at the cut, when it differs.
    cut_vsys: Cell<Option<u16>>,
    /// USB comes at 5,000 mV while START is written.
    insert_at_start_word: Cell<bool>,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum When {
    /// Inside the critical section, before its check.
    BeforeCheck,
    /// After the check passed, before TASKS_SET.
    BeforeSet,
    /// After TASKS_SET, before the check that follows it.
    AfterSet,
}
/// Each one alone is enough to end a session on the cell.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Event {
    /// USB comes and stays.
    Plug,
    /// VBUSDETECT alone, its event already cleared.
    Level,
    /// USB came and is gone again. Only the latches tell.
    Glitch,
    Removed,
    Warning,
    /// A new die temperature, or the last one is too old.
    Die(Option<i32>),
    /// Nothing but time, in µs.
    Pass(u32),
}
impl Stimulus {
    fn plug(&self, mv: u16) {
        self.inserted.set(true);
        self.detected.set(true);
        self.bus.set(mv)
    }
    fn happen(&self, e: Event) {
        match e {
            Event::Plug => self.plug(5000),
            Event::Level => {
                self.inserted.set(true);
                self.bus.set(5000)
            }
            Event::Glitch => self.detected.set(true),
            Event::Removed => self.removed.set(true),
            Event::Warning => self.warned.set(true),
            Event::Die(t) => self.die.set(t),
            Event::Pass(us) => self.advance(us),
        }
    }
    fn at_reading(&self) {
        if let Some((n, e)) = self.at_read.get()
            && n == self.reads.get()
        {
            self.at_read.set(None);
            self.happen(e)
        }
    }
    fn at_edge(&self, rail: Rail, when: When) {
        if let Some((r, w, e)) = self.edge.get()
            && (r, w) == (rail, when)
        {
            self.edge.set(None);
            self.happen(e)
        }
    }
    fn advance(&self, t: u32) {
        self.time.set(self.time.get().wrapping_add(t))
    }
    /// The lamp's enable rises.
    fn light(&self) {
        self.lamp_high.set(true);
        self.lamp_rises.set(self.lamp_rises.get().wrapping_add(1))
    }
    /// The lamp went dark `us` ago.
    fn dark_for(&self, us: u32) {
        self.lamp_high.set(false);
        self.lamp_fell.set(Some(self.time.get()));
        self.advance(us)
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
    /// The clock behind the power-fail comparator runs.
    watched: bool,
    /// Inside a critical section.
    masked: bool,
}
impl Fixture {
    fn blank() -> Self {
        let s = Rc::new(Stimulus::default());
        s.status.set(8);
        s.vsys.set(3050);
        s.sensor.set(1900);
        s.die.set(Some(96));
        s.die_calibrated.set(96);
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
            watched: false,
            masked: false,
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
        // The device refuses every word while an edge or a warning is
        // pending.
        self.ok && self.supply().usable()
    }
    fn program(&mut self, i: usize, v: u32) -> bool {
        assert!(!self.samples.enabled.get() && !self.samples.regulator.get());
        if self.samples.reject.replace(false) {
            return false;
        }
        if self.samples.torn.replace(false) {
            self.words[i] &= 0x5555_aaaa;
            return false;
        }
        self.words[i] &= v;
        self.delay(43);
        if v == START && self.samples.insert_at_start_word.replace(false) {
            self.samples.plug(5000)
        }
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
        self.samples.spi_reads.set(self.samples.spi_reads.get() + 1);
        self.delay(36);
        match r {
            0 => 0x3e,
            0x3f => self.inverse,
            0x2d => 15,
            2 => {
                if self.samples.low_after_status.get() {
                    self.samples.low.set(true)
                }
                self.samples.status.get()
            }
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
        !self.supply().usable()
    }
}
/// The device's `now()`: whole ticks of 32,768 Hz, in whole µs. It started
/// 40 s before the fixture, so that a reading can be older than the test.
fn rtc(us: u32) -> u32 {
    let ticks = u64::from(us.wrapping_add(40_000_000)) * 32_768 / 1_000_000;
    (ticks * 1_000_000 / 32_768) as u32
}
impl Port for Fixture {
    fn calibrated(&self) -> bool {
        !self.samples.uncalibrated.get()
    }
    fn refresh_offset(&mut self) -> bool {
        assert!(!self.samples.enabled.get());
        self.samples.offsets.set(self.samples.offsets.get() + 1);
        !self.samples.offset_fails.get()
    }
    fn reset_ok(&self) -> bool {
        self.reset
    }
    fn sample(&mut self, c: Channel) -> Option<Reading> {
        self.samples.at_reading();
        self.samples.reads.set(self.samples.reads.get() + 1);
        if c == Channel::Sensor {
            self.samples.sensed.borrow_mut().push(self.now())
        }
        if c == Channel::Sensor
            && self.samples.enabled.get()
            && let Some(r) = self.samples.exact.get()
        {
            self.delay(10);
            return Some(r);
        }
        self.sample_mv(c).map(Reading::mv)
    }
    fn supply(&self) -> Supply {
        Supply {
            usb: self.usb || self.samples.inserted.get(),
            ready: self.usb,
            low: self.samples.warned.get(),
            suspended: false,
            transition: self.samples.removed.get() || self.samples.detected.get(),
            attached: false,
        }
    }
    fn lamp_off(&mut self) -> Option<Dark> {
        let s = &self.samples;
        if let Some(e) = s.at_lamp_check.take() {
            s.happen(e)
        }
        s.lamp_asked.set(true);
        if s.lamp_high.replace(false) {
            s.lamp_fell.set(Some(s.time.get()));
            return None;
        }
        Some(Dark {
            us: s
                .lamp_fell
                .get()
                .map_or(u32::MAX, |t| s.time.get().wrapping_sub(t)),
            rises: s.lamp_rises.get(),
        })
    }
    fn temperature_lasting(&self, left: u32) -> Option<i32> {
        let raw = self.samples.die.get()?;
        let Some(at) = self.samples.die_read.get() else {
            return Some(raw);
        };
        Die { raw, at: rtc(at) }.lasting(rtc(self.now()), left)
    }
    fn calibrated_at(&self) -> Option<i32> {
        self.calibrated().then(|| self.samples.die_calibrated.get())
    }
    fn watch_power(&mut self) {
        self.watched = true
    }
    fn set_rail(&mut self, rail: Rail) {
        assert!(self.words.contains(&START) && self.watched && self.masked);
        // Checked right before, in the same critical section.
        assert!(self.supply().usable());
        // A normal start also keeps the reserve on the die reading.
        assert!(self.usb || self.temperature_lasting(DIE_START_LEFT_US).is_some());
        let s = &self.samples;
        s.edges.set(s.edges.get() + 1);
        s.at_edge(rail, When::BeforeSet);
        if rail == Rail::Logic {
            assert!(!s.enabled.get() && !s.regulator.get());
            s.regulator.set(true);
            s.regulated.set(s.time.get());
            s.at_edge(rail, When::AfterSet);
            return;
        }
        // Never without the logic supply, up for its settling time.
        assert!(s.regulator.get());
        assert!(s.time.get().wrapping_sub(s.regulated.get()) >= REGULATOR_US);
        // The optics never rise with the lamp lit or under 350 ms after it.
        assert!(!s.lamp_high.get());
        assert!(
            s.lamp_fell
                .get()
                .is_none_or(|t| s.time.get().wrapping_sub(t) >= 350_000)
        );
        s.enabled.set(true);
        s.ever.set(true);
        s.at_edge(rail, When::AfterSet)
    }
    fn off(&mut self) {
        self.samples.armed.set(false);
        self.samples.enabled.set(false);
        self.samples.regulator.set(false);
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
    fn sample_and_cut(&mut self) -> Option<(Reading, u32, u32)> {
        self.samples.at_reading();
        self.samples.reads.set(self.samples.reads.get() + 1);
        self.delay(8);
        self.off();
        if self.samples.cut_rise.get() {
            self.samples.bus.set(150)
        }
        if self.samples.warn_at_cut.get() {
            self.samples.warned.set(true)
        }
        let vsys = self.samples.vsys.get();
        Some((
            Reading::mv(self.samples.cut_vsys.get().unwrap_or(vsys)),
            460,
            self.now(),
        ))
    }
    fn critical<T>(&mut self, op: impl FnOnce(&mut Self) -> T) -> T {
        self.readbacks += 1;
        if self.watched {
            let up = self.samples.regulator.get();
            let rail = if up { Rail::Sensor } else { Rail::Logic };
            self.samples.at_edge(rail, When::BeforeCheck)
        }
        self.masked = true;
        let r = op(self);
        self.masked = false;
        r
    }
}

impl Fixture {
    fn sample_mv(&mut self, c: Channel) -> Option<u16> {
        let s = &self.samples;
        if s.lamp_asked.get() && s.lamp_gap.get().is_none() {
            assert!(!s.lamp_high.get());
            let gap = s
                .lamp_fell
                .get()
                .map_or(u32::MAX, |t| s.time.get().wrapping_sub(t));
            s.lamp_gap.set(Some(gap))
        }
        self.delay(10);
        match c {
            Channel::System if self.samples.drop_at_start.get() && self.words[4] == START => {
                Some(SYSTEM_MIN_MV - 1)
            }
            Channel::System if self.samples.sag.get() && self.words[5] == END => Some(2490),
            Channel::System => Some(self.samples.vsys.get()),
            Channel::Sensor if self.samples.enabled.get() => {
                let mv = self.samples.sensor.get();
                (mv != u16::MAX).then_some(mv)
            }
            Channel::Sensor => Some(self.samples.leak.get()),
            Channel::Battery => Some(1500),
            Channel::Usb => {
                self.samples.samples.set(self.samples.samples.get() + 1);
                Some(self.samples.bus.get())
            }
        }
    }
}

/// Step a session that has just started until the sensor supply is up and
/// may be read.
fn powered(s: &mut Supervisor<Fixture>, h: &Stimulus) {
    assert_eq!(s.state(), State::Regulating);
    assert!(h.regulator.get() && !h.enabled.get());
    h.advance(REGULATOR_US);
    s.tick(false);
    assert_eq!(s.state(), State::Rising);
    assert!(h.regulator.get() && h.enabled.get());
    h.advance(SENSOR_EVERY_US);
}
/// Both optical supplies are down.
fn cut(h: &Stimulus) -> bool {
    !h.regulator.get() && !h.enabled.get()
}
fn running() -> (Supervisor<Fixture>, Rc<Stimulus>) {
    running_at(1900)
}
fn running_at(rail: u16) -> (Supervisor<Fixture>, Rc<Stimulus>) {
    let f = Fixture::new();
    f.samples.sensor.set(rail);
    let h = f.samples.clone();
    let mut s = Supervisor::new(f);
    assert!(s.start(false));
    powered(&mut s, &h);
    h.advance(1000);
    s.tick(false);
    assert_eq!(s.state(), State::Settling);
    assert!(!h.connected.get());
    h.advance(10_000);
    s.tick(false);
    assert!(h.connected.get());
    assert!(!h.armed.get());
    // The VSYS and VBUS checks of each tick take the last 20 us.
    h.advance(9_979);
    s.tick(false);
    assert_eq!(s.state(), State::Reset);
    h.advance(1);
    s.tick(false);
    h.advance(14_979);
    s.tick(false);
    assert_eq!(s.state(), State::Testing);
    h.advance(1);
    s.tick(false);
    assert_eq!(s.state(), State::Running);
    assert!(h.armed.get());
    // Only the stop check's own lamp request counts from here.
    h.lamp_asked.set(false);
    h.lamp_gap.set(None);
    (s, h)
}
#[test]
fn regulator_tolerance_runs_and_closes() {
    // The 1.9 V rail at either end of its tolerance passes the start, the
    // periodic check and the stop.
    for rail in [1842, 1958] {
        let (mut s, h) = running_at(rail);
        h.advance(950_000);
        assert!(s.tick(false).is_some());
        assert!(s.running(), "{rail}");
        s.stop();
        assert_eq!(s.state(), State::Off);
        assert_eq!(&s.idle().unwrap().words[4..7], &[START, END, CHECK]);
    }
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
fn stop_check_never_waits_for_the_lamp() {
    // The lamp stayed dark through the session: the check runs at once.
    let (mut s, h) = running();
    let (mut plain, base) = running();
    let (begun, t) = (h.time.get(), base.time.get());
    h.lamp_fell
        .set(Some(begun.wrapping_sub(OPTICAL_AFTER_LIGHT_US)));
    s.stop();
    plain.stop();
    assert!(h.lamp_asked.get() && !h.lamp_high.get());
    assert!(h.lamp_gap.get().unwrap() >= OPTICAL_AFTER_LIGHT_US);
    assert_eq!(h.time.get() - begun, base.time.get() - t);
    assert_eq!(s.state(), State::Off);
    assert_eq!(&s.idle().unwrap().words[4..7], &[START, END, CHECK]);
}
#[test]
fn lamp_lit_at_any_time_during_the_session_closes_the_record_as_abnormal() {
    // Lit and dark again, long ago or just now: either breaks the rule.
    for dark in [
        0,
        1,
        OPTICAL_AFTER_LIGHT_US - 1,
        OPTICAL_AFTER_LIGHT_US,
        60_000_000,
    ] {
        let (mut s, h) = running();
        h.light();
        h.dark_for(dark);
        let begun = h.time.get();
        s.stop();
        assert!(!h.lamp_high.get() && !h.enabled.get());
        assert_eq!(h.lamp_gap.get(), None, "no stop sample");
        assert!(h.time.get() - begun < 200);
        assert_eq!((s.state(), s.fault), (State::Locked, Some(Fault::Lamp)));
        let f = s.idle().unwrap();
        let abnormal = 0xffff_0000 | (Fault::Lamp as u32 + 1);
        assert_eq!(&f.words[4..7], &[START, abnormal, u32::MAX]);
        assert_eq!(journal::boot(&*f, true), Boot::Locked);
    }
}
#[test]
fn lit_lamp_at_the_stop_check_closes_the_record_as_abnormal_without_waiting() {
    let (mut s, h) = running();
    h.light();
    let begun = h.time.get();
    s.stop();
    // Dark and cut at once: no quiet wait and no stop sample.
    assert!(!h.lamp_high.get() && !h.enabled.get());
    assert_eq!(h.lamp_gap.get(), None);
    assert!(h.time.get() - begun < 200);
    assert_eq!((s.state(), s.fault), (State::Locked, Some(Fault::Lamp)));
    let f = s.idle().unwrap();
    let abnormal = 0xffff_0000 | (Fault::Lamp as u32 + 1);
    assert_eq!(&f.words[4..7], &[START, abnormal, u32::MAX]);
    // The next boot waits for the manual unlock.
    assert_eq!(journal::boot(&*f, true), Boot::Locked);
}
#[test]
fn optics_rise_only_after_the_lamp_has_been_dark_for_350_ms() {
    // (lamp lit, microseconds since it went dark) -> starts now.
    for (lit, dark, starts) in [
        (true, None, false),
        (false, Some(0), false),
        (false, Some(1_000), false),
        (false, Some(OPTICAL_AFTER_LIGHT_US - 1), false),
        (false, Some(OPTICAL_AFTER_LIGHT_US), true),
        (false, None, true),
    ] {
        let f = Fixture::new();
        let h = f.samples.clone();
        let mut s = Supervisor::new(f);
        if lit {
            h.light()
        }
        if let Some(us) = dark {
            h.dark_for(us)
        }
        assert_eq!(s.start(false), starts);
        assert!(!h.lamp_high.get());
        assert_eq!(h.regulator.get(), starts);
        if !starts {
            // Nothing was written, so a later try starts.
            assert_eq!(s.state(), State::Off);
            assert_eq!(s.idle().unwrap().words[4], u32::MAX);
            h.advance(OPTICAL_AFTER_LIGHT_US);
            assert!(s.start(false) && h.regulator.get());
        }
    }
}
#[test]
fn clean_close_requires_live_checks_then_cut_then_two_words() {
    let (mut s, h) = running();
    s.stop();
    assert!(cut(&h));
    assert!(!h.armed.get());
    assert_eq!(s.state(), State::Off);
    let f = s.idle().unwrap();
    assert_eq!(&f.words[4..7], &[START, END, CHECK]);
    assert_eq!(f.history[0..3], [(0x41, 0xba), (0x3a, 0x5a), (0x41, 0xb5)]);
    assert!(
        f.history
            .iter()
            .all(|(reg, _)| matches!(reg, 0x02 | 0x11 | 0x1b | 0x1c | 0x1d | 0x2d | 0x3a | 0x41))
    );
    assert!(f.history.ends_with(&[(0x41, 0xba), (2, 0), (0x41, 0xb5)]))
}
#[test]
fn power_event_between_end_and_check_or_no_reserve() {
    for lost in [true, false] {
        let (mut s, h) = running();
        h.lost.set(lost);
        if !lost {
            h.after_end.set(600)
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
fn connect_burst_reads_unloaded_usb_only_while_idle() {
    let mut f = Fixture::new();
    f.usb = true;
    f.samples.bus.set(VBUS_CONNECT_MV);
    let h = f.samples.clone();
    let mut s = Supervisor::new(f);
    assert_eq!(s.qualify_source(), Source::Qualified);
    assert_eq!(h.samples.get(), CONNECT_SAMPLES);
    // What would keep D+ is not enough to connect it.
    for mv in [VBUS_CONNECT_MV - 1, VBUS_KEEP_MV, VBUS_MAX_MV + 1] {
        h.bus.set(mv);
        assert_eq!(s.qualify_source(), Source::Unknown);
        assert_eq!(s.source, Source::Unknown);
    }
    assert_eq!(h.samples.get(), 4 * CONNECT_SAMPLES);
    // Nor is any voltage before the calibration.
    h.bus.set(5000);
    h.uncalibrated.set(true);
    assert_eq!(s.qualify_source(), Source::Unknown);
    h.uncalibrated.set(false);
    h.bus.set(5000);
    assert!(!s.start(false));
    assert!(s.start(true));
    let count = h.samples.get();
    assert_eq!(s.qualify_source(), Source::Unknown);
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
        assert!(cut(&h));
        assert!(!s.start(false))
    }
}
#[test]
fn bench_pulse_trip_reboot_and_manual_service() {
    let (lo, hi) = SENSOR_MV;
    let (raw_lo, raw_hi) = SENSOR_RAW_MV;
    for (sealed, v, fault) in [
        (true, lo, Fault::Simulated),
        (true, 1842, Fault::Simulated),
        (true, 1958, Fault::Simulated),
        (true, hi, Fault::Simulated),
        // Below the window the rail never counts as risen.
        (true, lo - 1, Fault::Timeout),
        (true, hi + 1, Fault::Voltage),
        (true, 2200, Fault::Voltage),
        // Before a gain is sealed: the gain 1.0 limits. A good rail read
        // 3 % low or 4 % high at gain 1.0 passes, as at the first test.
        (false, raw_lo, Fault::Simulated),
        (false, 1770, Fault::Simulated),
        (false, 2056, Fault::Simulated),
        (false, raw_hi, Fault::Simulated),
        (false, raw_lo - 1, Fault::Timeout),
        (false, raw_hi + 1, Fault::Voltage),
        (false, 2200, Fault::Voltage),
    ] {
        let mut f = Fixture::new();
        f.usb = true;
        f.samples.bus.set(5000);
        f.samples.sensor.set(v);
        f.samples.uncalibrated.set(!sealed);
        let h = f.samples.clone();
        let mut s = Supervisor::new(f);
        assert!(s.start(true));
        powered(&mut s, &h);
        s.tick(false);
        h.advance(10_000);
        s.tick(false);
        if fault == Fault::Timeout {
            assert_eq!(s.state(), State::Rising);
            h.advance(140_000);
            s.tick(false);
        }
        assert_eq!(s.fault, Some(fault), "{sealed} {v}");
        assert!(cut(&h));
        assert!(!h.armed.get());
        assert_eq!(journal::boot(s.idle().unwrap(), true), Boot::Locked);
        s.service(true);
        for _ in 0..49 {
            s.advance();
        }
        let idle = if sealed {
            State::Off
        } else {
            State::Uncalibrated
        };
        assert_eq!(s.state(), idle);
        assert!(cut(&h))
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
    for (mv, time) in [(0, 150_000), (SENSOR_MV.1 + 1, 1)] {
        let f = Fixture::new();
        let h = f.samples.clone();
        h.sensor.set(mv);
        let mut s = Supervisor::new(f);
        assert!(s.start(false));
        powered(&mut s, &h);
        h.advance(time);
        s.tick(false);
        assert!(cut(&h));
        assert_eq!(s.state(), State::Locked);
        assert!(!s.start(false))
    }
}

/// Each reading of the optical rail leaves a charge in its filter, and the
/// error model allows for two of them. Ticks may follow each other at once,
/// as on the bench, or after a wake.
#[test]
fn readings_of_the_rising_rail_keep_their_distance() {
    for bench in [false, true] {
        let mut f = Fixture::new();
        f.usb = bench;
        let h = f.samples.clone();
        if bench {
            h.bus.set(5000)
        }
        h.sensor.set(1000);
        let mut s = Supervisor::new(f);
        assert!(s.start(bench));
        while s.state() == State::Regulating {
            s.tick(false);
        }
        h.sensed.borrow_mut().drain(..).for_each(drop);
        // It rises for 5 ms, then it is in the window.
        let rose = h.time.get() + 5_000;
        while matches!(s.state(), State::Rising | State::Settling) {
            if h.time.get() >= rose {
                h.sensor.set(1900)
            }
            s.tick(false);
        }
        assert_eq!(s.fault, bench.then_some(Fault::Simulated));
        let at = h.sensed.borrow();
        let gaps: Vec<_> = at.windows(2).map(|t| t[1] - t[0]).collect();
        assert!(gaps.iter().all(|&g| g >= SENSOR_EVERY_US), "{gaps:?}");
        // And no reading is left out for long: the rise is watched all the
        // time, on the bench also what follows it. The last check comes
        // 10 ms after the rise.
        let (last, watched) = gaps.split_last().unwrap();
        assert!(watched.iter().all(|&g| g < 1_000), "{gaps:?}");
        assert!(if bench {
            *last < 1_000
        } else {
            *last >= 10_000
        });
        assert_eq!(watched.len(), if bench { 15 } else { 5 }, "{gaps:?}");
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
fn window_right_and_up_map_to_hid_right_and_up() {
    let mut r = sensor::Rotation::new(sensor::RIGHT_TRACKBALL);
    // Unit rolls at the window centre, scaled by 1000 and rounded.
    // The sensor is offset in yaw, so horizontal motion has a small
    // vertical component. A pure upward roll has no horizontal component.
    for (raw, hid) in [
        ((-23, 966), (966, 23)),
        ((996, 0), (0, -996)),
        ((23, -966), (-966, -23)),
        ((-996, 0), (0, 996)),
    ] {
        let d = r.apply(Delta { x: raw.0, y: raw.1 });
        assert_eq!((d.x, d.y), hid);
    }
}

#[test]
fn inverse_id_and_default_resolution_and_signed_rotation() {
    let mut f = Fixture::new();
    f.inverse = 0;
    assert_eq!(sensor::identity(&mut f), Err(Fault::Identity));
    assert_eq!(sensor::configure(&mut f), Err(Fault::Identity));
    assert_eq!(Delta::decode(0, 255, 0x87), Delta { x: -2048, y: 2047 });
    assert_eq!(Delta::decode(255, 0, 0xf0), Delta { x: -1, y: 0 });
    let mut r = sensor::Rotation::new(sensor::Transform {
        cos: 8192,
        sin: 5736,
        swap: false,
        invert_x: false,
        invert_y: false,
        gain: 1000,
    });
    let mut xy = (0, 0);
    for _ in 0..1000 {
        let d = r.apply(Delta { x: 1, y: 0 });
        xy.0 += d.x;
        xy.1 += d.y
    }
    assert_eq!(xy, (819, 573))
}

#[test]
fn uncalibrated_waits_without_start_or_abnormal_record() {
    let f = Fixture::new();
    f.samples.uncalibrated.set(true);
    let mut s = Supervisor::new(f);
    assert_eq!(s.state(), State::Uncalibrated);
    assert!(!s.start(false));
    assert_eq!(journal::boot(s.idle().unwrap(), true), Boot::Ready(4));
}
#[test]
fn refused_generation_store_waits_in_place() {
    for refused in [0, 1, 2, 3 + journal::ERASE_STEPS] {
        let mut f = Fixture::blank();
        let mut r = Rotation::begin(&f, true).unwrap();
        for _ in 0..refused {
            assert_eq!(r.advance(&mut f), Step::Advanced)
        }
        f.samples.reject.set(true);
        assert_eq!(r.advance(&mut f), Step::Wait);
        while r.advance(&mut f) == Step::Advanced {}
        assert_eq!(journal::boot(&f, true), Boot::Ready(4));
    }
}
#[test]
fn fresh_sample_rejects_collapse_after_end() {
    let (mut s, h) = running();
    h.sag.set(true);
    s.stop();
    assert_eq!(s.state(), State::Locked);
    assert_eq!(&s.idle().unwrap().words[4..7], &[START, END, u32::MAX])
}
#[test]
fn all_calibrated_battery_stops_close_including_intervening_irq() {
    for mv in 2787..=3113 {
        let (mut s, h) = running();
        h.vsys.set(mv);
        h.after_end.set(100);
        s.stop();
        assert_eq!(s.state(), State::Off, "{mv}");
        assert_eq!(&s.idle().unwrap().words[4..7], &[START, END, CHECK])
    }
}
#[test]
fn usb_during_a_running_session_cuts_at_once_and_never_closes_clean() {
    // At every VBUS level a slow, low or good plug can give, whichever
    // source holds VSYS, and whether the level, the latch or both tell.
    for event in [Event::Plug, Event::Level, Event::Glitch, Event::Removed] {
        for vsys in [2850, 3050, 3145, 3146, 3250, 3333] {
            for bus in [0, 3400, 4000, 4400, 4630, 5000, 5300] {
                let (mut s, h) = running();
                h.happen(event);
                h.bus.set(bus);
                h.vsys.set(vsys);
                let (begun, reads) = (h.time.get(), h.reads.get());
                s.tick(false);
                assert!(cut(&h) && !h.armed.get());
                // Nothing is measured before the cut and nothing waits.
                assert_eq!(h.reads.get(), reads);
                assert!(h.time.get() - begun < 200);
                assert_eq!(
                    (s.state(), s.fault),
                    (State::Locked, Some(Fault::Interrupted)),
                    "{event:?} {vsys} {bus}"
                );
                let f = s.idle().unwrap();
                assert_eq!(f.words[4], START);
                assert!(f.words[5] != END && f.words[6] == u32::MAX);
                // Neither the power task's clearing of the latches nor the
                // battery alone brings the optics back.
                h.detected.set(false);
                h.inserted.set(false);
                h.removed.set(false);
                h.bus.set(0);
                h.vsys.set(3050);
                s.tick(false);
                s.stop();
                assert!(!s.start(false) && cut(&h));
                assert_eq!(journal::boot(s.idle().unwrap(), true), Boot::Locked);
            }
        }
    }
}
#[test]
fn a_changeover_dip_that_no_reading_shows_still_locks() {
    // The review's case: USB at 4,400 mV, VSYS 3,050 mV before and after,
    // and between the readings a 15 us dip to 2,650 mV, above the 2.5 V
    // comparator. The dip is over before anything can look. The same with
    // USB gone again, so that every level reads as before the plug.
    for back in [false, true] {
        let (mut s, h) = running();
        h.plug(4400);
        h.vsys.set(2650);
        h.advance(15);
        h.vsys.set(3050);
        if back {
            h.inserted.set(false);
            h.removed.set(true);
            h.bus.set(0);
        }
        s.tick(false);
        assert!(cut(&h));
        assert_eq!(
            (s.state(), s.fault),
            (State::Locked, Some(Fault::Interrupted))
        );
        assert_ne!(s.idle().unwrap().words[5], END);
        // The power task's own stop, before any tick, ends the same way.
        let (mut s, h) = running();
        h.plug(4400);
        h.inserted.set(!back);
        s.stop();
        assert!(cut(&h));
        assert_eq!(s.state(), State::Locked);
        assert_ne!(s.idle().unwrap().words[5], END);
    }
}
#[test]
fn usb_at_any_point_of_the_last_checks_leaves_no_clean_record() {
    // The plug comes during reading n of the stop: VBUS, VSYS, the optical
    // rail, VSYS at the cut, VBUS after it, then VSYS before END and CHECK.
    let mut clean = 0;
    for n in 0..8 {
        for event in [Event::Plug, Event::Level, Event::Glitch, Event::Warning] {
            let (mut s, h) = running();
            h.at_read.set(Some((h.reads.get() + n, event)));
            s.stop();
            assert!(cut(&h));
            if h.at_read.get().is_some() {
                // The record was complete before the plug.
                assert_eq!(s.state(), State::Off);
                clean += 1;
                continue;
            }
            assert_eq!(s.state(), State::Locked, "{n} {event:?}");
            assert_eq!(s.idle().unwrap().words[6], u32::MAX);
        }
    }
    // There is no eighth reading.
    assert_eq!(clean, 4);
}
#[test]
fn a_slow_plug_ends_the_session_before_usb_is_detected() {
    // VBUS_MON alone, below the 3.4 to 4.3 V at which the chip sees USB.
    for steps in 0..6 {
        for (mv, runs) in [(VBUS_ABSENT_MV - 1, true), (VBUS_ABSENT_MV, false)] {
            let f = Fixture::new();
            let h = f.samples.clone();
            let mut s = Supervisor::new(f);
            assert!(s.start(false));
            for _ in 0..steps {
                h.advance(15_000);
                s.tick(false);
            }
            assert_eq!(s.running(), steps == 5);
            h.bus.set(mv);
            s.tick(false);
            assert_eq!(h.regulator.get(), runs, "{steps} {mv}");
            if !runs {
                assert!(cut(&h));
                assert_eq!(s.state(), State::Locked);
                assert_ne!(s.idle().unwrap().words[5], END);
            }
        }
    }
}
#[test]
fn usb_before_the_optics_run_cuts_them_and_locks() {
    // At every step of the start: logic supply, rise, settling, reset.
    for steps in 0..4 {
        let f = Fixture::new();
        let h = f.samples.clone();
        let mut s = Supervisor::new(f);
        assert!(s.start(false));
        for _ in 0..steps {
            h.advance(10_000);
            s.tick(false);
        }
        assert!(h.regulator.get());
        h.plug(5000);
        s.tick(false);
        assert!(cut(&h), "{steps}");
        assert_eq!(
            (s.state(), s.fault),
            (State::Locked, Some(Fault::Interrupted))
        );
    }
}
#[test]
fn usb_around_an_optical_edge_is_cut_in_the_same_call() {
    // The review's race: USB comes after the last check and before
    // TASKS_SET, so the hardware clears a pin that then rises. The check
    // after the edge must take it down in the same critical section.
    for rail in [Rail::Logic, Rail::Sensor] {
        for when in [When::BeforeCheck, When::BeforeSet, When::AfterSet] {
            for event in [
                Event::Plug,
                Event::Level,
                Event::Glitch,
                Event::Removed,
                Event::Warning,
            ] {
                let f = Fixture::new();
                let h = f.samples.clone();
                let mut s = Supervisor::new(f);
                h.edge.set(Some((rail, when, event)));
                let begun;
                if rail == Rail::Logic {
                    begun = h.time.get();
                    assert!(!s.start(false));
                } else {
                    assert!(s.start(false));
                    h.advance(REGULATOR_US);
                    begun = h.time.get();
                    s.tick(false);
                }
                let case = format!("{rail:?} {when:?} {event:?}");
                assert_eq!(h.edge.get(), None, "{case}");
                // Down on return, without another tick.
                assert!(cut(&h), "{case}");
                assert!(h.time.get() - begun < 1000);
                let edges = u32::from(rail == Rail::Sensor) + u32::from(when != When::BeforeCheck);
                assert_eq!(h.edges.get(), edges, "{case}");
                let fault = if event == Event::Warning {
                    Fault::Voltage
                } else {
                    Fault::Interrupted
                };
                assert_eq!((s.state(), s.fault), (State::Locked, Some(fault)), "{case}");
                let f = s.idle().unwrap();
                assert_eq!(f.words[4], START);
                assert_ne!(f.words[5], END, "{case}");
                assert_eq!(journal::boot(&*f, true), Boot::Locked);
            }
        }
    }
}
#[test]
fn bench_edges_on_usb_need_the_same_supply_before_and_after() {
    // The bench raises the optics on USB. Pulling the plug or a warning
    // around an edge cuts there too, and nothing else does.
    for event in [None, Some(Event::Removed), Some(Event::Warning)] {
        for rail in [Rail::Logic, Rail::Sensor] {
            let mut f = Fixture::new();
            f.usb = true;
            f.samples.bus.set(5000);
            let h = f.samples.clone();
            let mut s = Supervisor::new(f);
            h.edge.set(event.map(|e| (rail, When::BeforeSet, e)));
            let started = s.start(true);
            assert_eq!(started, event.is_none() || rail == Rail::Sensor);
            if started {
                h.advance(REGULATOR_US);
                s.tick(false);
            }
            assert_eq!(cut(&h), event.is_some());
            assert_eq!(s.state() == State::Locked, event.is_some());
        }
    }
}
#[test]
fn the_optics_run_only_near_the_temperature_of_the_calibration() {
    // Also where the two temperatures straddle zero.
    for at in [CAPTURE_TEMP.0, 96, CAPTURE_TEMP.1] {
        for sign in [-1, 1] {
            let f = Fixture::new();
            f.samples.die_calibrated.set(at);
            let h = f.samples.clone();
            let mut s = Supervisor::new(f);
            // Too far, or no recent reading: nothing starts, and no record
            // is written.
            for die in [
                None,
                Some(at + sign * (START_SPAN + 1)),
                Some(at + sign * 400),
            ] {
                h.die.set(die);
                assert_eq!(s.state(), State::Temperature);
                assert!(!s.start(false) && !h.regulator.get());
                assert_eq!(s.idle().unwrap().words[4], u32::MAX);
            }
            h.die.set(Some(at + sign * START_SPAN));
            assert_eq!(s.state(), State::Off);
            assert!(s.start(false));
        }
    }
}
/// Running, on a record sealed at `at`, with the die still there.
fn running_since(at: i32) -> (Supervisor<Fixture>, Rc<Stimulus>) {
    let (mut s, h) = running();
    h.die_calibrated.set(at);
    h.die.set(Some(at));
    s.tick(false);
    assert!(s.running());
    (s, h)
}
#[test]
fn leaving_the_range_ends_clean_only_while_the_readings_still_count() {
    for at in [CAPTURE_TEMP.0, 96, CAPTURE_TEMP.1] {
        for sign in [-1, 1] {
            for far in 0..=RUN_SPAN + 80 {
                let (mut s, h) = running_since(at);
                let reads = h.reads.get();
                h.die.set(Some(at + sign * far));
                s.tick(false);
                let case = format!("{at} {}", sign * far);
                if far <= STOP_SPAN {
                    assert!(s.running(), "{case}");
                    continue;
                }
                assert!(cut(&h) && !h.armed.get(), "{case}");
                if far <= RUN_SPAN {
                    assert_eq!((s.state(), s.fault), (State::Temperature, None), "{case}");
                    let f = s.idle().unwrap();
                    assert_eq!(&f.words[4..7], &[START, END, CHECK]);
                    assert_eq!(journal::boot(&*f, true), Boot::Ready(7));
                    // Room to the limit before it starts again.
                    h.die.set(Some(at + sign * (START_SPAN + 1)));
                    assert!(!s.start(false));
                    h.die.set(Some(at + sign * START_SPAN));
                    assert!(s.start(false));
                } else {
                    // Cut before anything else is measured.
                    assert_eq!(h.reads.get(), reads, "{case}");
                    locked_by_temperature(&mut s, &h, &case);
                }
            }
        }
    }
    assert_eq!((START_SPAN, STOP_SPAN, RUN_SPAN), (32, 36, 40));
}
/// Cut, no clean record, and no way back by the temperature alone.
fn locked_by_temperature(s: &mut Supervisor<Fixture>, h: &Stimulus, case: &str) {
    assert!(cut(h) && !h.armed.get(), "{case}");
    assert_eq!(
        (s.state(), s.fault),
        (State::Locked, Some(Fault::Temperature)),
        "{case}"
    );
    let f = s.idle().unwrap();
    assert_eq!(f.words[4], START, "{case}");
    assert_ne!(f.words[5], END, "{case}");
    assert_eq!(f.words[6], u32::MAX, "{case}");
    assert_eq!(journal::boot(&*f, true), Boot::Locked, "{case}");
    h.die.set(Some(h.die_calibrated.get()));
    assert!(!s.start(false) && cut(h), "{case}");
}
#[test]
fn a_rail_that_reads_good_only_by_the_heat_never_closes_clean() {
    // Sealed at 18 °C and now at 33 °C, up to 25 K apart with both sensor
    // errors. A rail of 2,100 mV can read 2,026.7 mV there, inside the
    // window: the worst board of `tests/budget.rs`.
    let v = Reading::mv(2027);
    assert!(v.within(SENSOR_MV));
    let cold = CAPTURE_TEMP.0;
    for die in [None, Some(cold + 60), Some(cold + RUN_SPAN + 1)] {
        // By the tick, and by a stop that anything else asked for first.
        for asked in [false, true] {
            let (mut s, h) = running_since(cold);
            h.exact.set(Some(v));
            h.die.set(die);
            let reads = h.reads.get();
            if asked {
                s.stop()
            } else {
                s.tick(false);
            }
            assert_eq!(h.reads.get(), reads);
            locked_by_temperature(&mut s, &h, &format!("{die:?} {asked}"));
        }
    }
}
#[test]
fn the_temperature_must_hold_through_the_last_checks() {
    // The reading may run out, or a new one arrive, at any of the readings
    // around the cut. After those the rail is judged, and only the two
    // words are left to write.
    for die in [None, Some(96 + RUN_SPAN + 1), Some(96 - RUN_SPAN - 1)] {
        for n in 0..7 {
            let (mut s, h) = running();
            h.at_read.set(Some((h.reads.get() + n, Event::Die(die))));
            s.stop();
            let case = format!("{die:?} at reading {n}");
            assert_eq!(h.at_read.get(), None, "{case}");
            if n < 5 {
                locked_by_temperature(&mut s, &h, &case)
            } else {
                assert!(cut(&h));
                assert_eq!(&s.idle().unwrap().words[4..7], &[START, END, CHECK]);
            }
        }
    }
}
#[test]
fn a_die_out_of_range_before_the_sensor_supply_calls_the_start_off() {
    // The review's case: the start was allowed, then a new reading came or
    // the last one ran out while the logic supply settled.
    for die in [
        None,
        Some(96 + START_SPAN + 1),
        Some(96 - START_SPAN - 1),
        Some(96 + RUN_SPAN + 1),
    ] {
        for wait in [0, REGULATOR_US / 2, REGULATOR_US, 5 * REGULATOR_US] {
            let (mut s, h) = regulating();
            h.advance(wait);
            h.die.set(die);
            s.tick(false);
            called_off(&mut s, &h, &format!("{die:?} {wait}"));
        }
        // Between the tick's own check and the edge.
        let (mut s, h) = regulating();
        h.advance(REGULATOR_US);
        h.edge
            .set(Some((Rail::Sensor, When::BeforeCheck, Event::Die(die))));
        s.tick(false);
        assert_eq!(h.edge.get(), None);
        called_off(&mut s, &h, &format!("{die:?} at the check"));
        // Before the first edge nothing rises at all.
        let f = Fixture::new();
        let h = f.samples.clone();
        let mut s = Supervisor::new(f);
        h.edge
            .set(Some((Rail::Logic, When::BeforeCheck, Event::Die(die))));
        assert!(!s.start(false));
        assert_eq!((h.edge.get(), h.edges.get()), (None, 0));
        called_off(&mut s, &h, &format!("{die:?} before the logic supply"));
    }
}
fn regulating() -> (Supervisor<Fixture>, Rc<Stimulus>) {
    let f = Fixture::new();
    let h = f.samples.clone();
    h.die.set(Some(96 + START_SPAN));
    let mut s = Supervisor::new(f);
    assert!(s.start(false));
    assert_eq!(s.state(), State::Regulating);
    (s, h)
}
/// The sensor supply never rose, and the clean record allows a later start.
fn called_off(s: &mut Supervisor<Fixture>, h: &Stimulus, case: &str) {
    assert!(cut(h) && !h.ever.get(), "{case}");
    assert_eq!((s.state(), s.fault), (State::Temperature, None), "{case}");
    assert_eq!(&s.idle().unwrap().words[4..7], &[START, END, CHECK]);
    assert_eq!(s.start_range(), Some(false), "{case}");
    h.advance(100_000);
    s.tick(false);
    assert!(cut(h) && !h.ever.get(), "{case}");
    h.die.set(Some(96 + START_SPAN));
    assert!(s.start(false), "{case}");
    powered(s, h);
}
#[test]
fn a_start_called_off_closes_clean_only_on_a_quiet_supply() {
    for (event, fault) in [
        (Event::Plug, Fault::Interrupted),
        (Event::Glitch, Fault::Interrupted),
        (Event::Warning, Fault::Voltage),
    ] {
        let (mut s, h) = regulating();
        h.die.set(None);
        h.happen(event);
        s.tick(false);
        assert!(cut(&h) && !h.ever.get());
        assert_eq!((s.state(), s.fault), (State::Locked, Some(fault)));
        assert_ne!(s.idle().unwrap().words[5], END);
    }
    // (VSYS, VBUS_MON, SENS_MON)
    for (vsys, bus, leak, clean) in [
        (SYSTEM_MIN_MV, 119, 99, true),
        (SYSTEM_MIN_MV - 1, 0, 0, false),
        (3050, 120, 0, false),
        (3050, 0, 100, false),
    ] {
        let (mut s, h) = regulating();
        h.die.set(Some(96 + RUN_SPAN + 1));
        h.vsys.set(vsys);
        h.bus.set(bus);
        h.leak.set(leak);
        s.tick(false);
        assert!(cut(&h) && !h.ever.get());
        assert_eq!(
            s.state() == State::Temperature,
            clean,
            "{vsys} {bus} {leak}"
        );
        assert_eq!(s.idle().unwrap().words[6] == CHECK, clean);
    }
}
#[test]
fn a_die_out_of_range_at_the_sensor_edge_or_later_cuts_and_locks() {
    for die in [None, Some(96 + RUN_SPAN + 1), Some(96 - RUN_SPAN - 1)] {
        for when in [When::BeforeSet, When::AfterSet] {
            let (mut s, h) = regulating();
            h.advance(REGULATOR_US);
            h.edge.set(Some((Rail::Sensor, when, Event::Die(die))));
            s.tick(false);
            assert_eq!(h.edge.get(), None);
            // Down on return, without another tick.
            locked_by_temperature(&mut s, &h, &format!("{die:?} {when:?}"));
        }
        // Rising, settling, reset, self test and running.
        for steps in 1..6 {
            let (mut s, h) = regulating();
            for _ in 0..steps {
                h.advance(15_000);
                s.tick(false);
            }
            assert!(h.enabled.get());
            assert_eq!(s.running(), steps == 5);
            h.die.set(die);
            let reads = h.reads.get();
            h.advance(15_000);
            s.tick(false);
            assert_eq!(h.reads.get(), reads);
            locked_by_temperature(&mut s, &h, &format!("{die:?} {steps}"));
        }
    }
    // The start range no longer matters once the sensor supply is up. Past
    // the stop limit, still inside the hard one, the start completes and
    // the session ends clean at the next tick.
    for (die, ends) in [(96 + STOP_SPAN, false), (96 + RUN_SPAN, true)] {
        for steps in 1..5 {
            let (mut s, h) = regulating();
            for step in 0..5 {
                if step == steps {
                    h.die.set(Some(die))
                }
                h.advance(15_000);
                s.tick(false);
            }
            assert!(s.running());
            s.tick(false);
            assert_eq!(cut(&h), ends);
            assert_eq!(s.fault, None);
            if ends {
                assert_eq!(&s.idle().unwrap().words[4..7], &[START, END, CHECK]);
            }
        }
    }
}
#[test]
fn a_reading_about_to_run_out_never_raises_a_supply() {
    // The clock runs on while interrupts are masked. In every phase of the
    // sample and of the edge against the ticks, around both ends of the
    // reserve, time passes before the check, between it and the edge, or
    // right after the edge.
    let (mut rose, mut refused) = (0, 0);
    for (end, last) in [
        (DIE_MAX_AGE_US - DIE_START_LEFT_US, false),
        (DIE_MAX_AGE_US, true),
    ] {
        for (when, pass) in [
            // An interrupt between the check of the tick and the one at the edge.
            (When::BeforeCheck, 1_000),
            (When::BeforeSet, 1),
            (When::BeforeSet, 31),
            (When::AfterSet, 31),
            (When::BeforeSet, 1_000),
        ] {
            for age in end - 130..=end + 65 {
                for phase in (0..31).step_by(3) {
                    let case = format!("{when:?} {pass} {age} {phase}");
                    // The sensor supply.
                    let (mut s, h) = regulating();
                    h.advance(REGULATOR_US + phase);
                    h.die_read.set(Some(h.time.get().wrapping_sub(age)));
                    h.edge.set(Some((Rail::Sensor, when, Event::Pass(pass))));
                    s.tick(false);
                    if h.ever.get() {
                        assert!(h.enabled.get() && !last, "{case}");
                        assert_eq!((s.state(), s.fault), (State::Rising, None), "{case}");
                        rose += 1;
                    } else {
                        h.die_read.set(None);
                        h.die.set(None);
                        called_off(&mut s, &h, &case);
                        refused += 1;
                    }
                    // The logic supply.
                    let f = Fixture::new();
                    let h = f.samples.clone();
                    let mut s = Supervisor::new(f);
                    h.advance(phase);
                    h.die_read.set(Some(h.time.get().wrapping_sub(age)));
                    h.edge.set(Some((Rail::Logic, when, Event::Pass(pass))));
                    if s.start(false) {
                        assert!(h.regulator.get() && !last, "{case}");
                        rose += 1;
                    } else {
                        assert!(cut(&h) && h.edges.get() == 0, "{case}");
                        assert_eq!((s.state(), s.fault), (State::Temperature, None), "{case}");
                        refused += 1;
                    }
                }
            }
        }
    }
    assert!(rose > 0 && refused > 0);
}
#[test]
fn a_reading_that_runs_out_during_a_tick_skips_the_last_checks() {
    // Only the two conversions every tick begins with are made. Then the
    // optics are cut, with no last checks over SPI or by the converter.
    let out = [None, Some(96 + RUN_SPAN + 1), Some(96 - RUN_SPAN - 1)];
    for first in [96, 96 + STOP_SPAN, 96 + STOP_SPAN + 1, 96 + RUN_SPAN] {
        for die in out {
            for n in 0..2 {
                let (mut s, h) = running();
                h.die.set(Some(first));
                let (reads, spi) = (h.reads.get(), h.spi_reads.get());
                h.at_read.set(Some((reads + n, Event::Die(die))));
                s.tick(true);
                let case = format!("{first} {die:?} at reading {n}");
                assert_eq!(h.reads.get(), reads + 2, "{case}");
                assert_eq!(h.spi_reads.get(), spi, "{case}");
                locked_by_temperature(&mut s, &h, &case);
            }
        }
    }
    // The same by the age alone, in every phase of the clock.
    let mut during = 0;
    for age in DIE_MAX_AGE_US - 60..=DIE_MAX_AGE_US + 35 {
        for phase in 0..31 {
            let (mut s, h) = running();
            h.advance(phase);
            let (reads, spi) = (h.reads.get(), h.spi_reads.get());
            h.die_read.set(Some(h.time.get().wrapping_sub(age)));
            let valid = age_of(&h) <= DIE_MAX_AGE_US;
            s.tick(false);
            let case = format!("{age} {phase}");
            assert_eq!(h.spi_reads.get(), spi, "{case}");
            if age_of(&h) <= DIE_MAX_AGE_US {
                assert!(s.running(), "{case}");
                continue;
            }
            let made = if valid { 2 } else { 0 };
            assert_eq!(h.reads.get(), reads + made, "{case}");
            during += u32::from(valid);
            h.die_read.set(None);
            locked_by_temperature(&mut s, &h, &case);
        }
    }
    assert!(during > 0);
    // Right before the last checks begin, whoever asked for the stop.
    for die in out {
        for tick in [false, true] {
            let (mut s, h) = running();
            if tick {
                h.die.set(Some(96 + STOP_SPAN + 1))
            }
            let (reads, spi) = (h.reads.get(), h.spi_reads.get());
            h.at_lamp_check.set(Some(Event::Die(die)));
            if tick {
                s.tick(false);
            } else {
                s.stop()
            }
            assert_eq!(h.at_lamp_check.get(), None);
            assert_eq!(h.reads.get(), reads + if tick { 2 } else { 0 });
            assert_eq!(h.spi_reads.get(), spi);
            locked_by_temperature(&mut s, &h, &format!("{die:?} {tick}"));
        }
    }
}
/// The age of the die reading on the RTC.
fn age_of(h: &Stimulus) -> u32 {
    rtc(h.time.get()) - rtc(h.die_read.get().unwrap())
}
#[test]
fn the_bench_measures_whatever_the_die_does_meanwhile() {
    // The bench checks the die before it starts, and the captured value
    // when the calibration is saved. No sensor is mounted.
    for die in [None, Some(96 + 400)] {
        for sealed in [false, true] {
            let mut f = Fixture::new();
            f.usb = true;
            f.samples.bus.set(5000);
            f.samples.uncalibrated.set(!sealed);
            let h = f.samples.clone();
            let mut s = Supervisor::new(f);
            assert!(s.start_measurement());
            h.die.set(die);
            powered(&mut s, &h);
            for _ in 0..400 {
                h.advance(10_000);
                s.tick(false);
            }
            assert_eq!(s.fault, Some(Fault::MeasurementComplete));
            assert!(cut(&h));
        }
    }
}
#[test]
fn after_a_temperature_stop_only_a_new_key_starts_the_optics() {
    for back in [false, true] {
        let (mut s, h) = running();
        let mut gate = OpticalGate::default();
        assert!(gate.update(false, true, s.start_range()));
        // Out of the range for a start but still running: nothing changes.
        h.die.set(Some(96 + STOP_SPAN));
        s.tick(false);
        assert!(gate.update(false, false, s.start_range()));
        h.die.set(Some(96 + STOP_SPAN + 1));
        s.tick(false);
        assert_eq!(s.state(), State::Temperature);
        if back {
            // The next reading is good before the power task looks again.
            h.die.set(Some(96));
        }
        assert!(!gate.update(false, false, s.start_range()));
        if !back {
            // A key does not count until the die is back.
            assert!(!gate.update(false, true, s.start_range()));
            h.die.set(None);
            assert!(!gate.update(false, true, s.start_range()));
            h.die.set(Some(96 + START_SPAN + 1));
            assert!(!gate.update(false, true, s.start_range()));
            h.die.set(Some(96 + START_SPAN));
        }
        for _ in 0..5000 {
            h.advance(1000);
            assert!(!gate.update(false, false, s.start_range()));
        }
        assert_eq!(s.state(), State::Off);
        assert!(gate.update(false, true, s.start_range()));
        assert!(gate.update(false, false, s.start_range()));
        assert!(s.start(false));
    }
}
#[test]
fn a_key_from_before_the_die_came_back_never_starts_the_optics() {
    // The matrix leaves one flag. The power task takes it at its next poll,
    // and the die may come back in between.
    for away in [Some(96 + START_SPAN + 1), Some(96 + RUN_SPAN), None] {
        let (mut s, h) = running();
        let mut gate = OpticalGate::default();
        let mut key = true;
        let mut poll = |s: &mut Supervisor<_>, key: &mut bool| {
            gate.update(false, core::mem::take(key), s.start_range())
        };
        assert!(poll(&mut s, &mut key));
        h.die.set(Some(96 + STOP_SPAN + 1));
        s.tick(false);
        assert_eq!(s.state(), State::Temperature);
        h.die.set(away);
        assert!(!poll(&mut s, &mut key));
        assert!(!poll(&mut s, &mut key));
        key = true;
        h.die.set(Some(96));
        assert!(!poll(&mut s, &mut key) && !key);
        for _ in 0..100 {
            assert!(!poll(&mut s, &mut key));
        }
        assert_eq!(s.state(), State::Off);
        key = true;
        assert!(poll(&mut s, &mut key) && poll(&mut s, &mut key));
        assert!(s.start(false));
    }
}
#[test]
fn the_key_that_woke_the_half_counts_before_the_first_temperature() {
    // The die is first read shortly after boot.
    for (die, starts) in [(96, true), (96 + START_SPAN + 1, false)] {
        let f = Fixture::new();
        let h = f.samples.clone();
        h.die.set(None);
        let mut s = Supervisor::new(f);
        let mut gate = OpticalGate::default();
        assert!(gate.update(false, true, s.start_range()));
        assert_eq!(s.state(), State::Temperature);
        assert!(!s.start(false) && !h.regulator.get());
        h.die.set(Some(die));
        assert_eq!(gate.update(false, false, s.start_range()), starts);
        // Out of range the key is forgotten for good.
        h.die.set(Some(96));
        assert_eq!(gate.update(false, false, s.start_range()), starts);
    }
}
#[test]
fn the_bench_captures_the_optical_gain_in_its_temperature_range_only() {
    let (lo, hi) = CAPTURE_TEMP;
    // (sealed at, die, TEST runs, MEASURE runs)
    for (sealed, die, test, measure) in [
        (None, Some(lo), true, true),
        (None, Some(hi), true, true),
        (None, Some(lo - 1), false, false),
        (None, Some(hi + 1), false, false),
        (None, None, false, false),
        // After sealing the test follows the sealed record, a new capture
        // still needs the range.
        (Some(hi), Some(hi + START_SPAN), true, false),
        (Some(hi), Some(hi + START_SPAN + 1), false, false),
        (Some(lo), Some(hi), false, true),
    ] {
        for capture in [false, true] {
            let mut f = Fixture::new();
            f.usb = true;
            f.samples.bus.set(5000);
            f.samples.uncalibrated.set(sealed.is_none());
            f.samples.die_calibrated.set(sealed.unwrap_or(0));
            f.samples.die.set(die);
            let h = f.samples.clone();
            let mut s = Supervisor::new(f);
            let want = if capture { measure } else { test };
            assert_eq!(s.temperature_ok(capture), want, "{sealed:?} {die:?}");
            let started = if capture {
                s.start_measurement()
            } else {
                s.start(true)
            };
            assert_eq!(started, want, "{sealed:?} {die:?} {capture}");
            assert_eq!(h.regulator.get(), want);
        }
    }
}
#[test]
fn a_power_fail_warning_ends_the_session_as_abnormal_in_any_state() {
    for steps in 0..6 {
        let f = Fixture::new();
        let h = f.samples.clone();
        let mut s = Supervisor::new(f);
        assert!(s.start(false));
        for _ in 0..steps {
            h.advance(15_000);
            s.tick(false);
        }
        assert!(h.regulator.get());
        assert_eq!(s.running(), steps == 5);
        h.warned.set(true);
        let reads = h.reads.get();
        s.tick(false);
        assert!(cut(&h) && !h.armed.get(), "{steps}");
        // Nothing is measured and nothing waits after the warning.
        assert_eq!(h.reads.get(), reads);
        assert_eq!((s.state(), s.fault), (State::Locked, Some(Fault::Voltage)));
        assert_ne!(s.idle().unwrap().words[5], END);
        // The warning is over, but the session stays closed as abnormal.
        h.warned.set(false);
        s.tick(false);
        assert!(!s.start(false) && !h.regulator.get());
        assert_eq!(journal::boot(s.idle().unwrap(), true), Boot::Locked);
    }
}
#[test]
fn a_warning_during_the_last_checks_leaves_no_clean_record() {
    let (mut s, h) = running();
    h.warn_at_cut.set(true);
    s.stop();
    assert!(cut(&h));
    assert_eq!(s.state(), State::Locked);
    assert_eq!(&s.idle().unwrap().words[4..7], &[START, u32::MAX, u32::MAX]);
}
#[test]
fn a_sagging_rail_cuts_the_optics_before_the_warning() {
    // In every state on the first reading below the limit.
    for steps in 0..6 {
        for (vsys, runs) in [(SYSTEM_MIN_MV, true), (SYSTEM_MIN_MV - 1, false)] {
            let f = Fixture::new();
            let h = f.samples.clone();
            let mut s = Supervisor::new(f);
            assert!(s.start(false));
            for _ in 0..steps {
                h.advance(15_000);
                s.tick(false);
            }
            h.vsys.set(vsys);
            s.tick(false);
            assert_eq!(h.regulator.get(), runs, "{steps} {vsys}");
            if !runs {
                assert!(cut(&h));
                assert_eq!((s.state(), s.fault), (State::Locked, Some(Fault::Voltage)));
            }
        }
    }
}
#[test]
fn the_logic_supply_leads_the_sensor_supply() {
    let f = Fixture::new();
    let h = f.samples.clone();
    let mut s = Supervisor::new(f);
    assert!(s.start(false));
    // Before its settling time nothing follows, however often it is asked.
    while h.time.get().wrapping_sub(h.regulated.get()) + 20 < REGULATOR_US {
        s.tick(false);
        assert!(h.regulator.get() && !h.enabled.get());
    }
    h.advance(REGULATOR_US);
    s.tick(false);
    assert!(h.enabled.get());
}
#[test]
fn status_edge_cancels_high_suspicion() {
    let mut f = Fixture::new();
    f.samples.connected.set(true);
    f.samples.low_after_status.set(true);
    f.samples.status.set(136);
    let mut d = Diagnostics::default();
    for _ in 0..4 {
        f.samples.low.set(false);
        assert!(d.check(&mut f).is_ok())
    }
}
#[test]
fn transform_and_coalescing_retain_motion_across_wrap() {
    let mut r = sensor::Rotation::new(sensor::Transform {
        cos: 10000,
        sin: 0,
        swap: true,
        invert_x: true,
        invert_y: false,
        gain: 1500,
    });
    let mut buffer = sensor::MotionBuffer::default();
    for _ in 0..8 {
        buffer.add(r.apply(Delta { x: 1, y: 2 }))
    }
    assert_eq!(buffer.take(u32::MAX - 999), Some(Delta { x: -24, y: 12 }));
    buffer.add(Delta { x: 20000, y: 0 });
    buffer.add(Delta { x: 20000, y: 0 });
    assert_eq!(buffer.take(6999), None);
    assert_eq!(buffer.take(7000).unwrap().x, 32767);
    assert_eq!(buffer.take(15000).unwrap().x, 7233);
}

#[test]
fn torn_generation_store_is_not_a_retry() {
    for n in [1, 2] {
        let mut f = Fixture::blank();
        let mut r = Rotation::begin(&f, true).unwrap();
        for _ in 0..n {
            assert_eq!(r.advance(&mut f), Step::Advanced)
        }
        f.samples.torn.set(true);
        assert_eq!(r.advance(&mut f), Step::Failed);
        assert_eq!(journal::boot(&f, true), Boot::Locked);
    }
}
#[test]
fn meter_hold_requires_usb_and_always_cuts_without_spi() {
    let mut battery = Supervisor::new(Fixture::new());
    assert!(!battery.start_measurement());
    let (lo, hi) = SENSOR_MV;
    let (raw_lo, raw_hi) = SENSOR_RAW_MV;
    for (sealed, mv, expected) in [
        (true, lo, Fault::MeasurementComplete),
        (true, hi, Fault::MeasurementComplete),
        (true, lo - 1, Fault::Voltage),
        (true, hi + 1, Fault::Voltage),
        (true, u16::MAX, Fault::Voltage),
        // The first capture, before any optical gain is sealed: a good rail
        // read 3 % low or 4 % high at gain 1.0 runs to the end.
        (false, raw_lo, Fault::MeasurementComplete),
        (false, 1770, Fault::MeasurementComplete),
        (false, 2056, Fault::MeasurementComplete),
        (false, raw_hi, Fault::MeasurementComplete),
        (false, raw_lo - 1, Fault::Voltage),
        (false, raw_hi + 1, Fault::Voltage),
    ] {
        let mut f = Fixture::new();
        f.usb = true;
        f.samples.uncalibrated.set(!sealed);
        let h = f.samples.clone();
        h.bus.set(5000);
        h.time.set(u32::MAX - 20_000);
        let mut s = Supervisor::new(f);
        assert!(s.start_measurement());
        powered(&mut s, &h);
        s.tick(false);
        h.advance(10_000);
        s.tick(false);
        assert_eq!(s.state(), State::Calibrating);
        assert!(!s.start_measurement());
        h.sensor.set(mv);
        for i in 1..=300 {
            assert!(h.enabled.get());
            h.advance(9_989);
            let before = s.now();
            s.tick(false);
            // A conversion advances this fixture's clock by 10 us. Only
            // VSYS is read before the 10 ms are over.
            assert_eq!(s.now(), before.wrapping_add(10));
            assert!(h.enabled.get());
            h.advance(1);
            s.tick(false);
            if expected == Fault::Voltage {
                break;
            }
            if i < 300 {
                assert_eq!(s.now().wrapping_sub(before), 31);
            }
            assert_eq!(s.last_sensor, Some(Reading::mv(mv)));
        }
        assert_eq!(s.fault, Some(expected));
        assert!(cut(&h));
        assert_eq!(s.last_sensor, (mv != u16::MAX).then_some(Reading::mv(mv)));
        assert!(!h.armed.get());
        assert!(s.idle().unwrap().history.is_empty());
        assert_eq!(journal::boot(s.idle().unwrap(), true), Boot::Locked);
    }
}

#[test]
fn opposite_calibration_and_use_errors_trip_at_the_first_check() {
    // The review's case: a 2,101 mV rail calibrated with its errors one way
    // and read with them the other way, 2,044 mV after the stored gain.
    // The old 2,050 mV limit let it run. The rise already refuses it now.
    let point = |nominal, tester| Point { nominal, tester };
    let capture = Capture {
        system: 3272,
        usb: point(5000, 5000),
        sensor: point(1914, 1896),
        temperature: 96,
    };
    let gain = Gains::derive(true, capture).unwrap();
    assert_eq!(gain.ppm(Channel::Sensor), 990_596);
    let read = Reading::convert(Channel::Sensor, 1762, 990_596).unwrap();
    assert_eq!((read.floor(), read.ceil()), (2043, 2044));
    let f = Fixture::new();
    f.samples.exact.set(Some(read));
    let h = f.samples.clone();
    let mut s = Supervisor::new(f);
    assert!(s.start(false));
    powered(&mut s, &h);
    s.tick(false);
    assert_eq!(s.fault, Some(Fault::Voltage));
    assert!(cut(&h));
    // At the 950 ms check too: a rail that drifts up after the start.
    let (mut s, h) = running();
    h.exact.set(Some(read));
    h.advance(950_000);
    s.tick(false);
    assert_eq!(s.fault, Some(Fault::Voltage));
    assert!(cut(&h));
    // And one a fraction of 1 mV over the limit is not rounded in.
    let over = (0..8 * 4095)
        .map(|sum| Reading::mean(Channel::Sensor, sum, 8, 1_000_000).unwrap())
        .find(|r| r.floor() == SENSOR_MV.1 && r.ceil() == SENSOR_MV.1 + 1)
        .unwrap();
    let (mut s, h) = running();
    h.exact.set(Some(over));
    h.advance(950_000);
    s.tick(false);
    assert_eq!(s.fault, Some(Fault::Voltage));
}
#[test]
fn a_normal_start_always_uses_the_sealed_limits() {
    // A provisional or missing gain never starts the normal optics, so the
    // gain 1.0 limits stay a bench matter.
    let f = Fixture::new();
    f.samples.uncalibrated.set(true);
    f.samples.sensor.set(2036);
    let mut s = Supervisor::new(f);
    assert_eq!(s.sensor_window(), SENSOR_RAW_MV);
    assert!(!s.start(false));
    let (_, h) = running_at(SENSOR_MV.0);
    assert!(h.connected.get());
    let (mut s, h) = running();
    assert_eq!(s.sensor_window(), SENSOR_MV);
    h.sensor.set(SENSOR_MV.0 - 1);
    h.advance(950_000);
    s.tick(false);
    assert_eq!(s.fault, Some(Fault::Voltage));
}
#[test]
fn d_plus_needs_a_sealed_calibration() {
    // Gain 1.0 may read up to 4 % high: no static D+ judgement on it.
    let mut f = Fixture::new();
    f.usb = true;
    f.samples.bus.set(5000);
    f.samples.uncalibrated.set(true);
    let h = f.samples.clone();
    let mut s = Supervisor::new(f);
    assert_eq!(s.qualify_source(), Source::Unknown);
    assert_eq!(s.source, Source::Unknown);
    h.uncalibrated.set(false);
    assert_eq!(s.qualify_source(), Source::Qualified);
    // Locked does not matter for the left, which has no optical record,
    // but the calibration does.
    h.uncalibrated.set(true);
    assert_eq!(s.qualify_source(), Source::Unknown);
}

#[test]
fn usb_inserted_during_the_lamp_check_never_starts_the_normal_optics() {
    // The review's case: the start reads the supply, then checks the lamp,
    // and USB comes at 5,000 mV in between. The snapshot after the check
    // refuses the start.
    let f = Fixture::new();
    let h = f.samples.clone();
    let mut s = Supervisor::new(f);
    h.at_lamp_check.set(Some(Event::Plug));
    assert!(!s.start(false));
    assert!(s.supply().usb);
    assert!(!h.ever.get());
    assert_eq!(s.state(), State::Off);
    // Refused before START, so there is nothing to close.
    assert_eq!(journal::boot(s.idle().unwrap(), true), Boot::Ready(4));
    // The review's polling, for over a second: the optics stay down and no
    // later normal start passes on USB.
    for _ in 0..1100 {
        h.advance(1000);
        s.tick(false);
        assert!(!s.start(false));
    }
    assert!(!h.ever.get());
    assert_eq!(s.state(), State::Off);
}
#[test]
fn a_right_booted_on_usb_refuses_the_optics_before_any_reading() {
    // The normal image runs on the 5 V supply right after it is written,
    // with a sealed calibration, a clean record and no optical board. Keys
    // held all along do not start the optics. USB detection alone refuses
    // the start, before the ADC is read, so no VBUS voltage is judged here.
    let mut f = Fixture::new();
    f.usb = true;
    let h = f.samples.clone();
    let mut s = Supervisor::new(f);
    let mut gate = OpticalGate::default();
    for _ in 0..5000 {
        h.advance(1000);
        assert!(!gate.update(s.supply().usb, true, s.start_range()));
        assert!(!s.start(false));
        s.tick(false);
    }
    assert_eq!(h.reads.get(), 0);
    assert!(!h.ever.get());
    assert_eq!(s.state(), State::Off);
    // Refused before START: the record stays clean for the battery.
    assert_eq!(journal::boot(s.idle().unwrap(), true), Boot::Ready(4));
    // The same start on the battery does read the ADC and powers up.
    s.idle().unwrap().usb = false;
    h.bus.set(0);
    assert!(s.start(false));
    assert!(h.reads.get() > 0);
    powered(&mut s, &h);
    assert!(h.ever.get());
}
#[test]
fn usb_inserted_while_start_is_written_locks_without_an_edge() {
    let f = Fixture::new();
    f.samples.insert_at_start_word.set(true);
    let h = f.samples.clone();
    let mut s = Supervisor::new(f);
    assert!(!s.start(false));
    assert!(s.supply().usb);
    assert_eq!((h.edges.get(), h.ever.get()), (0, false));
    // The session has begun with START, so USB leaves it open.
    assert_eq!(&s.idle().unwrap().words[4..7], &[START, u32::MAX, u32::MAX]);
    assert_eq!(s.state(), State::Locked);
}
#[test]
fn a_normal_start_needs_no_warning_in_the_same_snapshot() {
    let f = Fixture::new();
    f.samples.warned.set(true);
    let h = f.samples.clone();
    let mut s = Supervisor::new(f);
    assert!(!s.start(false));
    assert!(!h.ever.get());
    assert_eq!(journal::boot(s.idle().unwrap(), true), Boot::Ready(4));
}
#[test]
fn battery_readings_wait_for_room_between_optical_checks() {
    let mut s = Supervisor::new(Fixture::new());
    assert!(!s.powered());
    assert!(s.between_checks(u32::MAX).is_some());
    assert!(s.start(false));
    // Rising, settling, reset and the self-test are never interrupted.
    assert!(s.powered());
    assert!(s.between_checks(0).is_none());
    let (mut s, h) = running();
    assert!(s.powered());
    assert!(s.between_checks(30_000).is_some());
    h.advance(920_000);
    assert!(s.between_checks(30_000).is_some());
    h.advance(1);
    assert!(s.between_checks(30_000).is_none());
    h.advance(29_999);
    s.tick(false);
    assert!(s.running());
    assert!(s.between_checks(30_000).is_some());
}
