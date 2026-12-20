//! One executor owns the port. Interrupts only latch requests. No async
//! cancellation point exists between a decision and the corresponding edge.
use crate::journal::{self, Boot, Flash, Rotation, Step};
use crate::light::{Dark, OPTICAL_AFTER_LIGHT_US};
use crate::power::{Channel, Channel::*, Source, Stop, StoreWindow, Supply};
use crate::sensor::{self, Bus, Delta, Diagnostics, Fault};

fn verify_bench(mv: u16) -> Result<(), Fault> {
    if (1801..=1998).contains(&mv) {
        Ok(())
    } else {
        Err(Fault::Voltage)
    }
}
pub trait Port: Bus + Flash {
    fn reset_ok(&self) -> bool;
    fn calibrated(&self) -> bool;
    fn refresh_offset(&mut self);
    fn sample(&mut self, c: Channel) -> Option<u16>;
    fn supply(&self) -> Supply;
    fn battery(&mut self) -> Option<u16>;
    /// Drive the status lamp's PWM and then its enable low, without delay.
    /// `None` if either pin was high, else how long both have been low and
    /// how often the enable has risen since boot.
    fn lamp_off(&mut self) -> Option<Dark>;
    fn load(&mut self, on: bool);
    fn power_on(&mut self);
    fn off(&mut self);
    fn mask_motion(&mut self);
    fn connect_motion(&mut self);
    fn arm_motion(&mut self);
    /// Final system sample and cutoff without an intervening conversion.
    fn sample_and_cut(&mut self) -> Option<(u16, u32, u32)>;
    fn close_word(&mut self, s: Supply, index: usize, word: u32, window: StoreWindow) -> bool
    where
        Self: Sized,
    {
        self.critical(|p| {
            window.allows(p.now()) && p.supply() == s && journal::append(p, index, word)
        })
    }
    fn critical<T>(&mut self, op: impl FnOnce(&mut Self) -> T) -> T;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Locked,
    Uncalibrated,
    Off,
    Rising,
    Settling,
    Calibrating,
    Reset,
    Testing,
    Running,
    Servicing,
}
pub struct Supervisor<P> {
    port: P,
    state: State,
    slot: usize,
    phase: u32,
    active: Supply,
    diag: Diagnostics,
    rotation: Option<Rotation>,
    pub source: Source,
    previous: Option<(u16, u32)>,
    bench: bool,
    measure: bool,
    /// Lamp rises counted when the optics last rose.
    lamp_rises: u32,
    last_calibration_sample: u32,
    pub fault: Option<Fault>,
    pub last_sensor: Option<u16>,
}
impl<P: Port> Supervisor<P> {
    pub fn new(mut port: P) -> Self {
        port.off();
        port.load(false);
        let active = port.supply();
        let mut s = Self {
            port,
            state: State::Locked,
            slot: 0,
            phase: 0,
            diag: Diagnostics::default(),
            rotation: None,
            source: Source::Unknown,
            previous: None,
            bench: false,
            measure: false,
            lamp_rises: 0,
            last_calibration_sample: 0,
            fault: None,
            last_sensor: None,
            active,
        };
        s.scan();
        s
    }
    fn scan(&mut self) {
        match journal::boot(&self.port, self.port.reset_ok()) {
            Boot::Locked => self.state = State::Locked,
            Boot::Ready(i) => {
                self.slot = i;
                self.state = State::Off;
                self.fault = None
            }
            Boot::Rotate => {
                self.state = State::Off;
                self.service(false)
            }
        }
    }
    pub fn service(&mut self, manual: bool) {
        if !matches!(self.state, State::Off | State::Locked) || !self.port.reset_ok() {
            return;
        }
        if manual && !self.port.supply().usb {
            return;
        }
        if let Some(r) = Rotation::begin(&self.port, manual) {
            self.state = State::Servicing;
            self.rotation = Some(r)
        }
    }
    pub fn advance(&mut self) -> Step {
        let Some(r) = self.rotation.as_mut() else {
            return Step::Failed;
        };
        let step = r.advance(&mut self.port);
        match step {
            Step::Complete => {
                self.rotation = None;
                self.scan()
            }
            Step::Failed => {
                self.rotation = None;
                self.state = State::Locked
            }
            _ => (),
        }
        step
    }
    pub fn state(&self) -> State {
        if self.state == State::Off && !self.port.calibrated() {
            State::Uncalibrated
        } else {
            self.state
        }
    }
    pub fn refresh_offset(&mut self) {
        self.port.refresh_offset()
    }
    /// Consume an insertion between polls, never inside the final stop checks.
    pub fn inserted(&mut self) {
        let s = self.port.supply();
        if !self.active.usb && s.usb && s.usable() && !s.attached {
            self.active = s;
            self.source = Source::Detached;
            self.previous = None;
        }
    }
    pub fn running(&self) -> bool {
        self.state == State::Running
    }
    pub fn can_close_inserted(&mut self, sample: u16) -> bool {
        self.running()
            && self.source == Source::Detached
            && self.supply().pf_high
            && (4834..=5214).contains(&sample)
            && self.previous.is_some_and(|(mv, t)| {
                (4834..=5214).contains(&mv) && self.now().wrapping_sub(t) <= 5279
            })
            && self.sample(System).is_some_and(|v| v >= 3146)
    }
    /// EGU1 supplies the time since USB insertion. Never wait indefinitely
    /// with optics on. Invalid or changing readings cannot close the record.
    pub fn finish_insertion(&mut self, elapsed: u32) {
        if !self.running() || self.source != Source::Detached || elapsed < 10_000 {
            return;
        }
        let sample = self.sample(Usb);
        if sample.is_some_and(|mv| self.can_close_inserted(mv)) {
            self.stop();
        } else if elapsed >= 1_000_000 {
            self.fail(Fault::NoBackup);
        } else {
            self.monitor(sample);
        }
    }
    pub fn now(&self) -> u32 {
        self.port.now()
    }
    pub fn supply(&self) -> Supply {
        self.port.supply()
    }
    pub fn battery(&mut self) -> Option<u16> {
        self.port.battery()
    }
    pub fn sample(&mut self, c: Channel) -> Option<u16> {
        let v = self.port.sample(c);
        if c == Sensor {
            self.last_sensor = v
        }
        v
    }
    pub fn monitor(&mut self, v: Option<u16>) {
        self.previous = v.map(|mv| (mv, self.now()))
    }
    /// Other flash clients may run only while optics are off and no close
    /// or rotation is in progress.
    pub fn idle(&mut self) -> Option<&mut P> {
        matches!(self.state, State::Locked | State::Off).then_some(&mut self.port)
    }
    pub fn test_source(&mut self) -> Source {
        let s = self.supply();
        if self.idle().is_none() || !s.usb || !s.usable() || s.attached {
            return Source::Unknown;
        }
        self.previous = None;
        let average = |p: &mut P| {
            let mut n = 0u32;
            for _ in 0..8 {
                n += u32::from(p.sample(Usb)?);
            }
            Some(((n + 4) / 8) as u16)
        };
        let idle = average(&mut self.port);
        if idle.is_none_or(|v| !(4500..=5214).contains(&v)) || self.supply() != s {
            self.source = Source::Unknown;
            return Source::Unknown;
        }
        self.port.load(true);
        let t = self.now();
        self.port.delay(800);
        let loaded = average(&mut self.port);
        self.port.load(false);
        let on_time = self.now().wrapping_sub(t);
        self.port.delay(200);
        let after = average(&mut self.port);
        self.monitor(after);
        self.source = match (idle, loaded, after) {
            (Some(a), Some(b), Some(c)) if self.supply() == s && on_time <= 1000 => {
                Source::measure(a, b, c)
            }
            _ => Source::Unknown,
        };
        self.source
    }
    /// Sensor absent, SWD-commanded test only. The same START interlock,
    /// voltage checks and manual recovery apply to both bench commands.
    pub fn start_measurement(&mut self) -> bool {
        if !self.start(true) {
            return false;
        }
        self.measure = true;
        true
    }
    pub fn start(&mut self, bench: bool) -> bool {
        if self.state != State::Off
            || !self.port.reset_ok()
            || (!bench && (!self.port.calibrated() || self.supply().usb))
        {
            return false;
        }
        // The lamp and the optical supply never overlap. The power task
        // keeps the lamp dark before it asks for a start. Should it still
        // be lit, or have gone dark under 350 ms ago, try again later.
        let Some(dark) = self
            .port
            .lamp_off()
            .filter(|d| d.us >= OPTICAL_AFTER_LIGHT_US)
        else {
            return false;
        };
        let supply = self.supply();
        let Some(v) = self.sample(Usb) else {
            return false;
        };
        if !self.source.start(supply, v)
            || (!supply.usb && v >= 120)
            || (bench && (!supply.usb || supply.attached))
            || self.sample(System).is_none_or(|v| v < supply.threshold())
            || self.sample(Sensor).is_none_or(|v| v >= 100)
            || !self.port.permit(false)
        {
            return false;
        }
        if !journal::append(&mut self.port, self.slot, journal::START) {
            self.state = State::Locked;
            return false;
        }
        self.active = supply;
        self.lamp_rises = dark.rises;
        self.bench = bench;
        self.measure = false;
        self.diag = Diagnostics::default();
        // Re-sample after START and its readback. A decline during that
        // word must not authorize the edge from the earlier reading.
        let voltage = self.sample(System);
        let energized = self.port.critical(|p| {
            if voltage.is_none_or(|v| v < supply.threshold())
                || p.supply() != supply
                || p.interrupted()
                || !p.reset_ok()
            {
                return false;
            }
            p.power_on();
            true
        });
        if !energized {
            // No power edge was issued. A partial close still locks at boot.
            self.state = State::Locked;
            if self.port.permit(false)
                && journal::append(&mut self.port, self.slot + 1, journal::END)
                && self.port.permit(false)
                && journal::append(&mut self.port, self.slot + 2, journal::CHECK)
            {
                self.scan()
            }
            return false;
        }
        self.enter(State::Rising);
        self.inserted();
        if !self.supply().same_session(self.active) || self.port.interrupted() {
            self.fail(Fault::Interrupted);
            return false;
        }
        true
    }
    fn enter(&mut self, next: State) {
        self.state = next;
        self.phase = self.now()
    }
    fn fail(&mut self, why: Fault) {
        self.port.off();
        // Any abnormal end also drives the lamp dark, without delay.
        self.port.lamp_off();
        self.state = State::Locked;
        self.fault = Some(why);
        if self.port.permit(false) {
            journal::append(
                &mut self.port,
                self.slot + 1,
                0xffff_0000 | (why as u32 + 1),
            );
        }
    }
    pub fn tick(&mut self, motion: bool) -> Option<Delta> {
        if matches!(self.state, State::Off | State::Servicing | State::Locked) {
            return None;
        }
        self.inserted();
        if self.port.interrupted() || !self.supply().same_session(self.active) {
            self.stop();
            return None;
        }
        match self.poll(motion) {
            Ok(d) => d,
            Err(e) => {
                self.fail(e);
                None
            }
        }
    }
    fn poll(&mut self, motion: bool) -> Result<Option<Delta>, Fault> {
        let elapsed = self.now().wrapping_sub(self.phase);
        match self.state {
            State::Rising => {
                if elapsed >= 150_000 {
                    return Err(Fault::Timeout);
                }
                let v = self.sample(Sensor).ok_or(Fault::Voltage)?;
                if v > if self.bench { 1998 } else { 2050 } {
                    return Err(Fault::Voltage);
                }
                if v >= 1750 {
                    self.enter(State::Settling)
                }
            }
            State::Settling if self.bench && elapsed < 10_000 => {
                // No optical IC is mounted. Watch the rising rail continuously.
                if self.sample(Sensor).is_none_or(|v| v > 1998) {
                    return Err(Fault::Voltage);
                }
            }
            State::Settling if elapsed >= 10_000 => {
                let v = self.sample(Sensor).ok_or(Fault::Voltage)?;
                if self.bench {
                    verify_bench(v)?;
                    if self.measure {
                        self.enter(State::Calibrating);
                        self.last_calibration_sample = self.phase;
                        return Ok(None);
                    }
                    // Route a simulated out-of-window sample through the same trip comparator.
                    return verify_bench(2051)
                        .map_err(|_| Fault::Simulated)
                        .map(|_| None);
                }
                if !(1750..=2050).contains(&v) {
                    return Err(Fault::Voltage);
                }
                self.port.connect_motion();
                sensor::reset(&mut self.port)?;
                self.enter(State::Reset)
            }
            State::Calibrating => {
                // Allow AIN1 to settle for 10 ms after each conversion.
                if self.now().wrapping_sub(self.last_calibration_sample) < 10_000 {
                    return Ok(None);
                }
                verify_bench(self.sample(Sensor).ok_or(Fault::Voltage)?)?;
                self.last_calibration_sample = self.now();
                if self.last_calibration_sample.wrapping_sub(self.phase) >= 3_000_000 {
                    return Err(Fault::MeasurementComplete);
                }
            }
            State::Reset if elapsed >= 10_000 => {
                sensor::begin_test(&mut self.port)?;
                self.enter(State::Testing)
            }
            State::Testing if elapsed >= 15_000 => {
                sensor::configure(&mut self.port)?;
                let d = self.diag.check(&mut self.port)?;
                self.inserted();
                if !self.port.critical(|p| {
                    if p.interrupted() || !p.supply().same_session(self.active) {
                        return false;
                    }
                    p.arm_motion();
                    !p.interrupted() && p.supply().same_session(self.active)
                }) {
                    return Err(Fault::Interrupted);
                }
                self.enter(State::Running);
                return Ok(Some(d));
            }
            State::Running => {
                if self.diag.expired(self.now()) {
                    return Err(Fault::Stuck);
                }
                if elapsed > 960_000 {
                    return Err(Fault::Timeout);
                }
                if elapsed >= 950_000 {
                    self.phase = self.phase.wrapping_add(950_000);
                    if !(1750..=2050).contains(&self.sample(Sensor).ok_or(Fault::Voltage)?) {
                        return Err(Fault::Voltage);
                    }
                    sensor::identity(&mut self.port)?;
                    return self.diag.check(&mut self.port).map(Some);
                }
                if motion || self.port.low() {
                    return sensor::motion(&mut self.port).map(Some);
                }
            }
            _ => (),
        }
        Ok(None)
    }
    /// Accept a stop once, never restart its deadline on another request.
    pub fn stop(&mut self) {
        match self.state {
            State::Locked | State::Off | State::Servicing => return,
            State::Running => (),
            _ => {
                self.fail(Fault::Interrupted);
                return;
            }
        }
        // The lamp must be dark whenever the optics are powered. A lit lamp,
        // or one that lit at all since the optics rose, is a firmware fault:
        // cut it, do not wait for anything, and close the record as
        // abnormal so that the next boot stays locked.
        if self
            .port
            .lamp_off()
            .is_none_or(|d| d.rises != self.lamp_rises || d.us < OPTICAL_AFTER_LIGHT_US)
        {
            self.fail(Fault::Lamp);
            return;
        }
        let t = self.now();
        self.port.mask_motion();
        if self.diag.expired(t) {
            self.fail(Fault::Stuck);
            return;
        }
        let s = self.supply();
        if s.transition || s.usb != self.active.usb {
            self.fail(Fault::Interrupted);
            return;
        }
        let Some((check, cut)) = self.preflight(s) else {
            self.fail(Fault::Voltage);
            return;
        };
        self.state = State::Locked;
        if !check.valid() {
            self.fail(Fault::Voltage);
            return;
        }
        for (i, value, limit) in [(1, journal::END, 19744), (2, journal::CHECK, 19836)] {
            let index = self.slot + i;
            // The final observation and NVMC store share a PRIMASK section.
            // END is allowed to stand alone. Budget actual IRQ time between
            // END and CHECK; once stored, the controller programs autonomously.
            let mut sampled = self.now();
            let Some(mut fresh) = self.sample(System) else {
                return;
            };
            // Do not charge a preempted sample's age to a newer one. The
            // original cutoff time, unlike the sample time, never moves.
            if self.now().wrapping_sub(sampled) > 25 {
                sampled = self.now();
                let Some(retry) = self.sample(System) else {
                    return;
                };
                fresh = retry;
            }
            let Some(window) = check.store_window(t, limit, cut, sampled, fresh) else {
                return;
            };
            if !self.port.close_word(s, index, value, window) {
                return;
            }
        }
        self.scan()
    }
    fn preflight(&mut self, s: Supply) -> Option<(Stop, u32)> {
        let before = self.sample(Usb)?;
        let first = self.sample(System)?;
        if first < 2731 || self.port.read(0) != 0x3e || sensor::status(&mut self.port).is_err() {
            return None;
        }
        let sensor = self.sample(Sensor)?;
        let (last, cycles, cut) = self.port.sample_and_cut()?;
        let after = self.sample(Usb)?;
        let age = self
            .previous
            .map_or(u32::MAX, |(_, t)| self.now().wrapping_sub(t));
        Some((
            Stop {
                supply: s,
                source: self.source,
                previous: self.previous.map(|v| v.0),
                age,
                before,
                after,
                first,
                last,
                sensor,
                cycles,
            },
            cut,
        ))
    }
}
