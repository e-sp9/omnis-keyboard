//! One executor owns the port. Interrupts only latch requests. No async
//! cancellation point exists between a decision and the corresponding edge.
use crate::calibration::{self, DIE_START_LEFT_US, RUN_SPAN, START_SPAN, STOP_SPAN};
use crate::journal::{self, Boot, Flash, Rotation, Step};
use crate::light::{Dark, OPTICAL_AFTER_LIGHT_US};
use crate::power::{
    Channel, Channel::*, Holder, Reading, SENSOR_EVERY_US, SENSOR_MV, SENSOR_OFF_MV, SYSTEM_MIN_MV,
    Source, Stop, StoreWindow, Supply, VBUS_ABSENT_MV, sensor_window,
};
use crate::sensor::{self, Bus, Delta, Diagnostics, Fault};

fn verify(v: Reading, window: (u16, u16)) -> Result<(), Fault> {
    if v.within(window) {
        Ok(())
    } else {
        Err(Fault::Voltage)
    }
}
/// The two enables of the optics, in the order they rise.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rail {
    Logic,
    Sensor,
}
/// What became of a request to raise one of them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Edge {
    /// The supply changed. Refused right before the edge, which never came.
    Refused,
    /// The die is out of the range for a start, or its reading is about to
    /// run out. The edge never came, and the supply is unchanged.
    Far,
    /// The supply changed between the last check and the edge, or during it.
    /// Both enables are low again, but one was high for a moment.
    Cut,
    Up,
}
pub trait Port: Bus + Flash {
    fn reset_ok(&self) -> bool;
    /// The gains in use come from a sealed record read back at boot. A
    /// bench preview is not a calibration.
    fn calibrated(&self) -> bool;
    /// SAADC offset calibration, waited for with a limit, and on the right
    /// the zero reading of the optical supply that belongs to it, see
    /// `power::Zero`. Only with that supply down. No start may follow on
    /// false. What did not succeed leaves its readings failing until a later
    /// try does.
    fn refresh_offset(&mut self) -> bool;
    fn sample(&mut self, c: Channel) -> Option<Reading>;
    /// The die, in 0.25 °C. `None` without a reading that is recent now and
    /// still will be in `left` µs. The value and its age come from one
    /// snapshot.
    fn temperature_lasting(&self, left: u32) -> Option<i32>;
    fn temperature(&self) -> Option<i32> {
        self.temperature_lasting(0)
    }
    /// The die when the sealed optical gain was captured. `None` without a
    /// sealed record.
    fn calibrated_at(&self) -> Option<i32>;
    /// Read from the registers at every call. On the normal right image any
    /// USB event since the power task last dealt with one is a transition.
    fn supply(&self) -> Supply;
    /// Stop the status lamp's pump, which leaves both of its pins low.
    /// `None` if it was running, else how long both pins have been low and
    /// how often the lamp has been lit since boot.
    fn lamp_off(&mut self) -> Option<Dark>;
    /// Before the first edge: run the clock behind the power-fail
    /// comparator, which from then on cuts both supplies without the CPU.
    fn watch_power(&mut self);
    /// Raise one optical supply. The write has reached the pin on return.
    /// `Supervisor::raise` checks the supply and the die temperature right
    /// before and after it.
    fn set_rail(&mut self, rail: Rail);
    /// Both optical supplies low, at once.
    fn off(&mut self);
    fn mask_motion(&mut self);
    fn connect_motion(&mut self);
    fn arm_motion(&mut self);
    /// Final system sample and cutoff of both optical supplies without an
    /// intervening conversion.
    fn sample_and_cut(&mut self) -> Option<(Reading, u32, u32)>;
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
    /// The die is too far from the temperature of the calibration, or its
    /// temperature is unknown. Otherwise like `Off`.
    Temperature,
    Off,
    /// The logic supply is up, the sensor supply still down.
    Regulating,
    Rising,
    Settling,
    Calibrating,
    Reset,
    Testing,
    Running,
    Servicing,
}
/// The logic supply runs this long before the sensor supply follows.
pub const REGULATOR_US: u32 = 1_000;
/// The die is within `span` of the temperature of the sealed calibration.
/// False without a calibration or a recent reading.
fn near(port: &impl Port, span: i32) -> bool {
    within(port, port.temperature(), span)
}
/// The die permits a start, and its reading outlasts the next edge.
fn startable(port: &impl Port) -> bool {
    within(
        port,
        port.temperature_lasting(DIE_START_LEFT_US),
        START_SPAN,
    )
}
fn within(port: &impl Port, die: Option<i32>, span: i32) -> bool {
    port.calibrated_at()
        .zip(die)
        .is_some_and(|(at, now)| calibration::holds(at, now, span))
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
    bench: bool,
    measure: bool,
    /// Lamp rises counted when the optics last rose.
    lamp_rises: u32,
    /// The temperature ended a session or called off a start, and
    /// `start_range` has not told yet.
    left_range: bool,
    last_calibration_sample: u32,
    /// When the last conversion of the optical rail ended.
    sensed: u32,
    pub fault: Option<Fault>,
    pub last_sensor: Option<Reading>,
}
impl<P: Port> Supervisor<P> {
    pub fn new(mut port: P) -> Self {
        port.off();
        let active = port.supply();
        let mut s = Self {
            port,
            state: State::Locked,
            slot: 0,
            phase: 0,
            diag: Diagnostics::default(),
            rotation: None,
            source: Source::Unknown,
            bench: false,
            measure: false,
            lamp_rises: 0,
            left_range: false,
            last_calibration_sample: 0,
            sensed: 0,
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
        if self.state != State::Off {
            self.state
        } else if !self.port.calibrated() {
            State::Uncalibrated
        } else if !startable(&self.port) {
            State::Temperature
        } else {
            State::Off
        }
    }
    /// Whether the die permits a start, for `OpticalGate`. `None` without a
    /// reading. After the temperature has ended a session or called off a
    /// start, the next answer is `Some(false)` even if the die is back by
    /// then. Powered optics follow the limits of `tick` instead.
    pub fn start_range(&mut self) -> Option<bool> {
        if core::mem::take(&mut self.left_range) {
            Some(false)
        } else if self.powered() {
            Some(true)
        } else {
            self.port.temperature()?;
            Some(startable(&self.port))
        }
    }
    /// The die permits this start. The sealed limits need it near the
    /// temperature of the calibration. A capture for a new calibration, and
    /// the bench before the first one, need the capture range.
    pub fn temperature_ok(&self, capture: bool) -> bool {
        if capture || !self.port.calibrated() {
            self.port
                .temperature()
                .is_some_and(calibration::capture_temperature)
        } else {
            startable(&self.port)
        }
    }
    pub fn refresh_offset(&mut self) -> bool {
        self.port.refresh_offset()
    }
    pub fn running(&self) -> bool {
        self.state == State::Running
    }
    pub fn now(&self) -> u32 {
        self.port.now()
    }
    pub fn supply(&self) -> Supply {
        self.port.supply()
    }
    pub fn sample(&mut self, c: Channel) -> Option<Reading> {
        let v = self.port.sample(c);
        if c == Sensor {
            self.last_sensor = v;
            self.sensed = self.now()
        }
        v
    }
    /// Another conversion of the optical rail may follow, see
    /// `SENSOR_EVERY_US`.
    fn rested(&self) -> bool {
        self.now().wrapping_sub(self.sensed) >= SENSOR_EVERY_US
    }
    /// Other flash clients may run only while optics are off and no close
    /// or rotation is in progress.
    pub fn idle(&mut self) -> Option<&mut P> {
        matches!(self.state, State::Locked | State::Off).then_some(&mut self.port)
    }
    /// The optical supply is up or rising.
    pub fn powered(&self) -> bool {
        !matches!(self.state, State::Locked | State::Off | State::Servicing)
    }
    /// The port for a battery reading that takes up to `room` µs: with the
    /// optics off, or running with that long before the next 950 ms check.
    /// Never while the optics rise, settle or test. The caller converts on
    /// the SAADC only and leaves every other peripheral alone.
    pub fn between_checks(&mut self, room: u32) -> Option<&mut P> {
        let free = match self.state {
            State::Locked | State::Off | State::Servicing => true,
            State::Running => {
                950_000u32.saturating_sub(self.now().wrapping_sub(self.phase)) >= room
            }
            _ => false,
        };
        free.then_some(&mut self.port)
    }
    /// Left, before D+: read VBUS_MON without load, every reading in the
    /// static window and the supply unchanged across the burst. Without a
    /// sealed calibration D+ stays off.
    pub fn qualify_source(&mut self) -> Source {
        let s = self.supply();
        if self.idle().is_none() || !s.usb || !s.usable() || s.attached {
            return Source::Unknown;
        }
        let readings = core::array::from_fn(|_| self.port.sample(Usb));
        self.source = if self.supply() == s {
            Source::qualify(self.port.calibrated(), readings)
        } else {
            Source::Unknown
        };
        self.source
    }
    /// SENS_MON limits for this start: the sealed gain's, or on the bench
    /// before one is sealed, the gain 1.0 limits.
    pub fn sensor_window(&self) -> (u16, u16) {
        sensor_window(self.port.calibrated())
    }
    /// Sensor absent, SWD-commanded test only. The same START interlock,
    /// voltage checks and manual recovery apply to both bench commands.
    pub fn start_measurement(&mut self) -> bool {
        if !self.begin(true, true) {
            return false;
        }
        self.measure = true;
        true
    }
    /// A normal start needs a sealed calibration and battery power: the
    /// right never starts its optics on USB. Only the bench starts on USB,
    /// and never with D+ attached.
    pub fn start(&mut self, bench: bool) -> bool {
        self.begin(bench, false)
    }
    fn begin(&mut self, bench: bool, capture: bool) -> bool {
        if self.state != State::Off
            || !self.port.reset_ok()
            || (!bench && (!self.port.calibrated() || self.supply().usb))
            || !self.temperature_ok(capture)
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
        // One snapshot decides the start, is compared at both power edges
        // and becomes the session. USB can come during the lamp check above,
        // so the battery check is repeated on this snapshot.
        let supply = self.supply();
        let allowed = if bench {
            supply.usb && supply.usable()
        } else {
            supply.on_battery()
        };
        if !allowed || supply.attached {
            return false;
        }
        let Some(v) = self.sample(Usb) else {
            return false;
        };
        if (!supply.usb && v.at_least(VBUS_ABSENT_MV))
            || self
                .sample(System)
                .is_none_or(|v| !v.at_least(supply.threshold()))
            || self
                .sample(Sensor)
                .is_none_or(|v| v.at_least(SENSOR_OFF_MV))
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
        let edge = if voltage.is_some_and(|v| v.at_least(supply.threshold())) {
            self.port.watch_power();
            self.raise(Rail::Logic)
        } else {
            Edge::Refused
        };
        if edge != Edge::Up {
            // A supply that changed since the snapshot locks, whether or not
            // an edge came of it.
            if edge == Edge::Cut || !self.supply().same_session(self.active) {
                self.fail(self.disturbance());
                return false;
            }
            // Otherwise no power edge was issued, and the start is called
            // off. A partial close still locks at boot.
            self.left_range = edge == Edge::Far;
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
        self.enter(State::Regulating);
        if !self.bus_absent() || !self.supply().same_session(self.active) || self.port.interrupted()
        {
            self.fail(self.disturbance());
            return false;
        }
        true
    }
    /// One edge of the optical supplies. A plug or a warning can come at any
    /// instant, also with interrupts masked, so the live registers are
    /// compared with the session right before the edge and again right after
    /// it, in one critical section. One that comes later still finds the
    /// supply up and is cut by the hardware. A normal session needs the die
    /// in the range for a start as well: before both edges, with time left on
    /// the reading, since the clock is not masked, and after the one of the
    /// sensor supply, which the sealed limits judge. The bench
    /// has its own rule in `temperature_ok`, checked as it starts.
    fn raise(&mut self, rail: Rail) -> Edge {
        let session = self.active;
        let bench = self.bench;
        self.port.critical(|p| {
            let steady = |p: &P| p.supply() == session && !p.interrupted() && p.reset_ok();
            if !steady(p) {
                p.off();
                return Edge::Refused;
            }
            if !bench && !startable(p) {
                return Edge::Far;
            }
            p.set_rail(rail);
            if !steady(p) || rail == Rail::Sensor && !bench && !near(p, START_SPAN) {
                p.off();
                return Edge::Cut;
            }
            Edge::Up
        })
    }
    /// Why the session cannot go on: the supply no longer is the one it
    /// began on, or with that unchanged, the die is out of range.
    fn disturbance(&self) -> Fault {
        let live = self.supply();
        if live.low {
            Fault::Voltage
        } else if live.same_session(self.active)
            && !self.port.interrupted()
            && !self.bench
            && !near(&self.port, START_SPAN)
        {
            Fault::Temperature
        } else {
            Fault::Interrupted
        }
    }
    /// On the cell VBUS_MON must stay near zero for the whole session. It
    /// shows a slow plug before the chip detects USB. The bench runs on USB.
    fn bus_absent(&mut self) -> bool {
        self.active.usb
            || self
                .sample(Usb)
                .is_some_and(|v| !v.at_least(VBUS_ABSENT_MV))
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
        self.step(motion, |_, why| why)
    }
    /// `tick` for a test on the bench. The good end of one counts only if
    /// the supply had not changed when the optics went off: the look after
    /// the edge finds all that came during the last readings. What comes
    /// later is no matter of the session.
    pub fn tick_bench(&mut self) {
        self.step(false, |s, why| {
            if !matches!(why, Fault::Simulated | Fault::MeasurementComplete) {
                return why;
            }
            let session = s.active;
            let steady = s.port.critical(|p| {
                p.off();
                p.supply().same_session(session) && !p.interrupted()
            });
            if steady { why } else { s.disturbance() }
        });
    }
    /// The bench looks for a cell while its optics are up: with one in, or if
    /// its input does not read, they go off at once. Call it after
    /// `tick_bench`, so that whatever that finds comes first. A change of the
    /// supply, which leaves no reading, is a fault of its own.
    pub fn watch_holder(&mut self, look: impl FnOnce(&mut P) -> Holder) {
        if !self.bench || !self.powered() {
            return;
        }
        let why = match look(&mut self.port) {
            Holder::Empty => return,
            Holder::Taken
                if self.supply().same_session(self.active) && !self.port.interrupted() =>
            {
                Fault::Cell
            }
            _ => self.disturbance(),
        };
        self.fail(why)
    }
    /// `judge` has the last word on why `poll` ends the session.
    #[inline(always)]
    fn step(
        &mut self,
        motion: bool,
        judge: impl FnOnce(&mut Self, Fault) -> Fault,
    ) -> Option<Delta> {
        if matches!(self.state, State::Off | State::Servicing | State::Locked) {
            return None;
        }
        if self.port.interrupted() || !self.supply().same_session(self.active) {
            self.stop();
            return None;
        }
        // Before anything is measured with the sealed gain: with the sensor
        // supply still down the start is called off, and from its edge on
        // the optics are cut without the last checks, which would prove
        // nothing. The bench runs without a sensor and may have no gain yet.
        if !self.bench {
            if self.state == State::Regulating && !startable(&self.port) {
                self.close_for_temperature();
                return None;
            }
            if !near(&self.port, RUN_SPAN) {
                self.fail(Fault::Temperature);
                return None;
            }
        }
        // Do not wait for the power-fail warning: a sagging rail ends the
        // session on the first reading below the start limit.
        let floor = self.active.threshold();
        if self.sample(System).is_none_or(|v| !v.at_least(floor)) {
            self.fail(Fault::Voltage);
            return None;
        }
        if !self.bus_absent() {
            self.fail(Fault::Interrupted);
            return None;
        }
        // On its way out of the range, but still inside it: this is no
        // fault, the last checks count, and the session ends clean. A start
        // that gets here first reaches `Running` within the hard limit and
        // ends right after. The reading may have run out during the two
        // conversions above. Then it is a fault, as at the top.
        if self.state == State::Running && !near(&self.port, STOP_SPAN) {
            if near(&self.port, RUN_SPAN) {
                self.close_for_temperature()
            } else {
                self.fail(Fault::Temperature)
            }
            return None;
        }
        match self.poll(motion) {
            Ok(d) => d,
            Err(e) => {
                let why = judge(self, e);
                self.fail(why);
                None
            }
        }
    }
    fn poll(&mut self, motion: bool) -> Result<Option<Delta>, Fault> {
        let elapsed = self.now().wrapping_sub(self.phase);
        // A normal start needs the sealed gain, so only the bench can see
        // the gain 1.0 limits.
        let window = if self.bench {
            self.sensor_window()
        } else {
            SENSOR_MV
        };
        match self.state {
            State::Regulating if elapsed >= REGULATOR_US => {
                // The sensor supply must still be down. The conversion also
                // proves that the switch does not leak.
                if self
                    .sample(Sensor)
                    .is_none_or(|v| v.at_least(SENSOR_OFF_MV))
                {
                    return Err(Fault::Voltage);
                }
                match self.raise(Rail::Sensor) {
                    Edge::Up => (),
                    Edge::Far => {
                        self.close_for_temperature();
                        return Ok(None);
                    }
                    _ => return Err(self.disturbance()),
                }
                self.enter(State::Rising);
                if !self.bus_absent() {
                    return Err(Fault::Interrupted);
                }
            }
            State::Rising => {
                if elapsed >= 150_000 {
                    return Err(Fault::Timeout);
                }
                if !self.rested() {
                    return Ok(None);
                }
                let v = self.sample(Sensor).ok_or(Fault::Voltage)?;
                if !v.at_most(window.1) {
                    return Err(Fault::Voltage);
                }
                if v.at_least(window.0) {
                    self.enter(State::Settling)
                }
            }
            State::Settling if !self.rested() => (),
            State::Settling if self.bench && elapsed < 10_000 => {
                // No optical IC is mounted. Watch the rising rail.
                if self.sample(Sensor).is_none_or(|v| !v.at_most(window.1)) {
                    return Err(Fault::Voltage);
                }
            }
            State::Settling if elapsed >= 10_000 => {
                let v = self.sample(Sensor).ok_or(Fault::Voltage)?;
                if self.bench {
                    verify(v, window)?;
                    if self.measure {
                        self.enter(State::Calibrating);
                        self.last_calibration_sample = self.phase;
                        return Ok(None);
                    }
                    // Route a simulated out-of-window sample through the same trip comparator.
                    return verify(Reading::mv(window.1 + 1), window)
                        .map_err(|_| Fault::Simulated)
                        .map(|_| None);
                }
                verify(v, window)?;
                self.port.connect_motion();
                sensor::reset(&mut self.port)?;
                self.enter(State::Reset)
            }
            State::Calibrating => {
                // Allow AIN1 to settle for 10 ms after each conversion.
                if self.now().wrapping_sub(self.last_calibration_sample) < 10_000 {
                    return Ok(None);
                }
                verify(self.sample(Sensor).ok_or(Fault::Voltage)?, window)?;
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
                    verify(self.sample(Sensor).ok_or(Fault::Voltage)?, window)?;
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
            // A warning, or USB in any form: detected now, or detected or
            // removed at any time since the start. The hardware has already
            // cut the optics, and VSYS may have changed over to the other
            // source and back. Nothing that the last checks could read
            // proves that it did not, so the record never closes clean.
            _ if !self.supply().same_session(self.active) => {
                self.fail(self.disturbance());
                return;
            }
            // The sealed gain no longer describes the readings, so the last
            // checks could pass a rail that is out of range. Cut at once.
            State::Running if !near(&self.port, RUN_SPAN) => {
                self.fail(Fault::Temperature);
                return;
            }
            State::Running => (),
            _ => {
                self.fail(Fault::Interrupted);
                return;
            }
        }
        self.close()
    }
    fn close_for_temperature(&mut self) {
        self.left_range = true;
        self.close()
    }
    /// The last checks, the cut and the clean record: of running optics, or
    /// in `Regulating` of a start called off before the sensor supply rose.
    fn close(&mut self) {
        let ran = self.state == State::Running;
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
        if !s.same_session(self.active) {
            self.fail(self.disturbance());
            return;
        }
        let (check, cut) = match self.preflight(s) {
            Ok(v) => v,
            Err(why) => {
                self.fail(why);
                return;
            }
        };
        self.state = State::Locked;
        let clean = if ran {
            check.valid()
        } else {
            check.never_powered()
        };
        if !clean {
            self.fail(if ran && !check.warranted() {
                Fault::Temperature
            } else {
                Fault::Voltage
            });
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
    fn preflight(&mut self, s: Supply) -> Result<(Stop, u32), Fault> {
        let ran = self.state == State::Running;
        let calibrated_at = self.port.calibrated_at();
        let die = self.port.temperature();
        // Running optics are not measured any more once that proves nothing.
        // `Stop::valid` judges the same reading, and one after the cut.
        if ran && !within(&self.port, die, RUN_SPAN) {
            return Err(Fault::Temperature);
        }
        let before = self.sample(Usb).ok_or(Fault::Voltage)?;
        let first = self.sample(System).ok_or(Fault::Voltage)?;
        if !first.at_least(SYSTEM_MIN_MV)
            || ran && (self.port.read(0) != 0x3e || sensor::status(&mut self.port).is_err())
        {
            return Err(Fault::Voltage);
        }
        let sensor = self.sample(Sensor).ok_or(Fault::Voltage)?;
        let (last, cycles, cut) = self.port.sample_and_cut().ok_or(Fault::Voltage)?;
        let after = self.sample(Usb).ok_or(Fault::Voltage)?;
        Ok((
            Stop {
                supply: s,
                before,
                after,
                first,
                last,
                sensor,
                cycles,
                calibrated_at,
                die: [die, self.port.temperature()],
            },
            cut,
        ))
    }
}
