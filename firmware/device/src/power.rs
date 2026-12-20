use crate::{
    board::*,
    light::{self, Note},
    settings::{POINTER, REQUEST, Request},
    slot::{self, Job, Work},
};
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, Ordering::*};
use embassy_nrf::{
    interrupt,
    pac::{POWER, USBD},
    usb::vbus_detect::SoftwareVbusDetect,
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use omnis_core::{
    calibration::recalibrate,
    light::{Measurement, Output, PLUG_MS, Radio, Sample, TX_WAIT_US, bus_ready, since},
    power::{Battery, Channel, Link, Monitor, OpticalGate, Reading, Source, under_load},
    schedule::Stall,
    sensor::{Delta, Fault, MotionBuffer, Rotation},
    supervisor::{Port, State, Supervisor},
};
use rmk::{
    event::*,
    types::{
        battery::{BatteryStatus, ChargeState},
        ble::BleState,
        connection::{ConnectionType, UsbState},
    },
};
use static_cell::StaticCell;

static WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static LEVEL: Signal<CriticalSectionRawMutex, Option<u8>> = Signal::new();
static X: AtomicI32 = AtomicI32::new(0);
static Y: AtomicI32 = AtomicI32::new(0);
static TEMP: AtomicI32 = AtomicI32::new(i32::MIN);
static SEEN: AtomicBool = AtomicBool::new(false);
static CLEARED: AtomicBool = AtomicBool::new(false);
#[unsafe(no_mangle)]
pub static OMNIS_OPTICAL: AtomicU32 = AtomicU32::new(0);
#[unsafe(no_mangle)]
pub static OMNIS_SLOT: AtomicU32 = AtomicU32::new(0);

pub fn notify() {
    WAKE.signal(())
}
/// Power task only: wait up to `us`, less if woken. A wake taken here is
/// handed back with `notify` once the wait is over.
pub async fn nap(us: u64) {
    let _ = with_timeout(Duration::from_micros(us), WAKE.wait()).await;
}
/// A battery reading takes the 8 periodic conversions, about 1.1 ms, then
/// up to `TX_WAIT_US` after the 1 ms settling for M_load. It starts only
/// with this much time before the next 950 ms optical check.
const BATTERY_ROOM_US: u32 = 30_000;
pub struct UsbIrq;
impl interrupt::typelevel::Handler<interrupt::typelevel::USBD> for UsbIrq {
    unsafe fn on_interrupt() {
        let c = USBD.eventcause().read();
        if c.suspend() && !SEEN.swap(true, AcqRel) {
            // No light from here until the bus resumes.
            light::cut();
            suspend_scan();
            // Clear only evidence sampled together with this SUSPEND.
            // Leave a subsequent RESUME for Embassy's Bus::poll.
            if c.resume() {
                USBD.eventcause().write(|w| w.set_resume(true))
            }
            USBD.events_sof().write_value(0);
            cortex_m::asm::dsb();
            CLEARED.store(
                !USBD.eventcause().read().resume() && USBD.events_sof().read() == 0,
                Release,
            );
        } else if c.resume() && CLEARED.load(Acquire) {
            SLEEP.store(false, Release);
        }
        notify();
    }
}
fn bus_power() {
    let c = USBD.eventcause().read();
    if !c.suspend() {
        SEEN.store(false, Release)
    }
    if SLEEP.load(Acquire) {
        let sof = USBD.events_sof().read() != 0;
        if !CLEARED.load(Acquire) {
            if !sof && !c.resume() {
                CLEARED.store(true, Release)
            } else if sof {
                USBD.events_sof().write_value(0)
            }
        } else if !c.suspend() && (c.resume() || sof) {
            SLEEP.store(false, Release)
        }
    }
}

/// All MPSL API calls and RMK publications run at thread priority.
#[embassy_executor::task]
pub async fn bridge(m: &'static nrf_mpsl::MultiprotocolServiceLayer<'static>, right: bool) {
    let mut clocks = None;
    let mut last = now().wrapping_sub(1_000_000);
    let mut split = right.then(SleepStateEvent::subscriber);
    let mut statuses = (!right).then(ConnectionStatusChangeEvent::subscriber);
    let mut cells = (!right).then(PeripheralBatteryEvent::subscriber);
    let mut link = None;
    let mut paused = false;
    loop {
        if !right && POWER.usbregstatus().read().vbusdetect() {
            if clocks.is_none() {
                clocks = Some(m.request_hfclk().await.unwrap())
            }
        } else {
            clocks = None
        }
        if now().wrapping_sub(last) >= 1_000_000 {
            last = now();
            TEMP.store(m.get_temperature().raw(), Release)
        }
        if let Some(sub) = &mut statuses {
            while let Some(e) = sub.try_next_message_pure() {
                let usb_ready = matches!(e.0.usb, UsbState::Configured | UsbState::Suspended);
                ENUMERATED.store(usb_ready, Release);
                link = Some(omnis_core::light::Link {
                    radio: match e.0.ble.state {
                        BleState::Advertising => Radio::Advertising,
                        BleState::Connected => Radio::Connected,
                        BleState::Inactive => Radio::Idle,
                    },
                    profile: e.0.ble.profile,
                    prefers: match e.0.preferred {
                        ConnectionType::Usb => Output::Usb,
                        ConnectionType::Ble => Output::Ble,
                    },
                    usb_ready,
                })
            }
        }
        // Keep the latest report until the lamp task has room for it.
        if let Some(latest) = link
            && light::tell(Note::Link(latest))
        {
            link = None
        }
        if let Some(sub) = &mut cells {
            while let Some(e) = sub.try_next_message_pure() {
                // RMK reports a change only, also after a reconnect, so the
                // last report stands until the next one. The lamp task shows
                // it only while the right hand is connected.
                light::peer_low(matches!(
                    e.state.0,
                    BatteryStatus::Available { level: Some(v), .. } if v <= 5
                ));
            }
        }
        if let Some(sub) = &mut split {
            while let Some(e) = sub.try_next_message_pure() {
                paused = e.0
            }
        }
        if let Some(level) = LEVEL.try_take() {
            publish_event(BatteryStatusEvent(match level {
                Some(v) => BatteryStatus::Available {
                    charge_state: ChargeState::Discharging,
                    level: Some(v),
                },
                _ => BatteryStatus::Unavailable,
            }));
        }
        let take = |v: &AtomicI32| {
            let n = v.load(Acquire).clamp(-32767, 32767);
            v.fetch_sub(n, AcqRel);
            n as i16
        };
        let (x, y) = (take(&X), take(&Y));
        if x != 0 || y != 0 {
            if paused {
                publish_event(KeyboardEvent::key(3, 0, false));
                paused = false
            }
            let axis = |axis, value| AxisEvent {
                typ: AxisValType::Rel,
                axis,
                value,
            };
            publish_event_async(PointingEvent {
                device_id: 0,
                axes: [axis(Axis::X, x), axis(Axis::Y, y), axis(Axis::Z, 0)],
            })
            .await;
        }
        Timer::after_millis(if right { 8 } else { 2 }).await
    }
}

struct Host {
    vbus: &'static SoftwareVbusDetect,
    usb: bool,
    /// `PLUG_MS` have passed since USB came.
    plugged: bool,
    connected: bool,
    tested: bool,
    advertised: bool,
    changed: u32,
    last_bus: u32,
    monitor: Monitor,
}
impl Host {
    fn update(&mut self, s: &mut Supervisor<Board>, right: bool, inserted: bool) {
        let supply = s.supply();
        if inserted || supply.transition {
            if right && supply.usb && !supply.transition {
                s.inserted()
            } else {
                s.stop();
                s.source = Source::Unknown;
            }
            clear_edges();
            self.usb = supply.usb;
            self.plugged = false;
            self.changed = now();
            self.tested = false;
            self.connected = false;
            self.advertised = false;
            self.monitor = Monitor::default();
            s.monitor(None);
            if !right {
                self.vbus.detected(false);
                arm_deadline(false);
                MISSED.store(false, Release);
                SLEEP.store(false, Release);
                SEEN.store(false, Release);
                ENUMERATED.store(false, Release)
            }
        }
        if !self.usb {
            return;
        }
        self.plugged |= now().wrapping_sub(self.changed) >= PLUG_MS as u32 * 1000;
        // The right never connects D+. With D+ off it reads VBUS_MON on
        // every poll only while an insertion during an optical session is
        // being closed, and otherwise when a flash operation asks.
        if right {
            s.finish_insertion(now().wrapping_sub(self.changed));
            return;
        }
        if !self.advertised
            && !self.tested
            && now().wrapping_sub(self.changed) >= 10_000
            && stable()
        {
            self.vbus.detected(true);
            self.advertised = true;
        }
        if self.advertised
            && !self.tested
            && supply.ready
            && !supply.suspended
            && s.idle().is_some()
        {
            // One burst per insertion. A refused or dropped D+ stays off
            // until the cable is plugged in again.
            let generation = light::generation();
            let src = s.qualify_source();
            self.tested = true;
            if src == Source::Qualified
                && s.supply().ready
                && !s.supply().transition
                && generation == light::generation()
            {
                arm_deadline(true);
                self.vbus.ready();
                self.connected = true;
                self.last_bus = now();
            } else {
                self.vbus.detected(false)
            }
        }
        if !self.connected {
            return;
        }
        // Every poll, including the first one after a slot, samples before
        // any battery conversion, offset calibration or other long work.
        if cfg!(feature = "status-light-qualified") && !supply.suspended {
            light::guard(true);
        }
        let supply_gen = light::generation();
        let started = timer();
        let sampled_start_us = Instant::now().as_micros();
        let mv = s.sample(Channel::Usb);
        let sampled_end_us = Instant::now().as_micros();
        // Check the previous deadline and publish without a TIMER2 IRQ
        // between accepting the reading and arming the next deadline.
        let link = cortex_m::interrupt::free(|_| {
            let late = !monitored() || now().wrapping_sub(self.last_bus) >= 5000;
            let after = s.supply();
            let valid = supply_gen == light::generation() && !after.transition && after.usb;
            let reading = if late || !valid { None } else { mv };
            let sample = Sample {
                kind: Measurement::Usb(s.source),
                mv: reading,
                sampled_start_us,
                sampled_end_us,
                supply_gen,
            };
            // The lamp acts first. D+ has an independent count.
            light::vbus(sample, s.source);
            let link = self.monitor.observe(s.source, reading, late);
            if link == Link::Keep && renew_deadline(started) {
                // Do not republish a pre-cut reading to the supervisor.
                s.monitor(reading.filter(|_| supply_gen == light::generation()));
                return link;
            }
            light::darken();
            USBD.usbpullup().write(|w| w.set_connect(false));
            arm_deadline(false);
            MISSED.store(false, Release);
            s.monitor(None);
            if link == Link::Keep {
                return self.monitor.observe(s.source, None, true);
            }
            link
        });
        if link != Link::Keep {
            self.vbus.detected(false);
            self.connected = false;
            s.source = Source::Unknown;
        }
        self.last_bus = sampled_start_us as u32
    }
    /// The USB path may light: the connect burst passed, which needs a
    /// sealed calibration, and D+ is connected, so the lamp's VBUS watch
    /// runs. Never on the right, which keeps D+ off.
    fn bus(&self) -> bool {
        self.usb && bus_ready(self.plugged, self.tested, self.connected)
    }
}

#[embassy_executor::task]
pub async fn run(
    board: Board,
    right: bool,
    vbus: &'static SoftwareVbusDetect,
    mut watchdog: embassy_nrf::wdt::WatchdogHandle,
    mut tx: crate::tx::Capture,
) {
    static WORK: StaticCell<Work> = StaticCell::new();
    slot::release(WORK.init(Work {
        s: Supervisor::new(board),
        job: None,
        finished: None,
    }));
    let mut host = Host {
        vbus,
        usb: false,
        plugged: false,
        connected: false,
        tested: false,
        advertised: false,
        changed: now(),
        last_bus: now(),
        monitor: Monitor::default(),
    };
    let mut battery = Battery::default();
    let mut gate = OpticalGate::default();
    let mut rotation = Rotation::new(POINTER);
    let mut motion = MotionBuffer::default();
    let mut baseline = TEMP.load(Acquire);
    let mut next_battery = now();
    let mut last_cell = now().wrapping_sub(100_000);
    // A new reading as soon as the lamp is dark, at most one per 100 ms. A
    // reading over 35 minutes old, as after a long USB suspend, is old.
    let soon = |last: u32| {
        if since(now(), last).is_some_and(|d| d < 100_000) {
            last.wrapping_add(100_000)
        } else {
            now()
        }
    };
    let mut last_io = now();
    let mut previous_state = None;
    let mut progress = now();
    let mut pending = None;
    let mut stall = Stall::default();
    let mut thread_tick = 0;
    loop {
        // START, page rotation and RMK writes run only inside MPSL slots.
        // The executor owns the same unique reference for all other work.
        let w = slot::take().unwrap();
        let mut yielding = false;
        begin_window();
        let s = &mut w.s;
        if !right {
            bus_power()
        }
        if take_battery_warning() {
            s.stop();
            // The cell may be failing: no light until a new reading.
            light::revoke();
            next_battery = soon(last_cell)
        }
        consume_pf();
        let supply = s.supply();
        let inserted = host.usb != supply.usb;
        if inserted || supply.transition {
            last_io = now();
            // Any supply change darkens the lamp at once. On battery it then
            // waits for a new reading, on USB for the plug-in checks. A cell
            // read on USB, or changed under USB, never counts.
            light::revoke();
            if !supply.usb {
                next_battery = soon(last_cell)
            }
        }
        host.update(s, right, inserted);
        light::bus(host.bus());
        let activity = ACTIVITY.swap(false, AcqRel) && !inserted;
        let authorized = gate.update(host.usb, activity);
        if let Some(ok) = w.finished.take() {
            Request::finish(ok)
        }
        if pending.is_none() {
            pending = REQUEST.try_take()
        }
        if host.usb {
            LAST_INPUT.store(now(), Release);
        }
        if !host.usb && now().wrapping_sub(LAST_INPUT.load(Acquire)) >= 1_800_000_000 {
            STOP.store(true, Release)
        }
        // An insertion takes precedence over a queued settings update.
        // Host::update closes after two stable readings, never on the edge.
        s.inserted();
        if (STOP.load(Acquire) || (pending.is_some() && s.running()))
            && !(s.running() && s.supply().usb && s.source == Source::Detached)
        {
            s.stop()
        }
        if STOP.load(Acquire)
            && !host.usb
            && !KEYS_DOWN.load(Acquire)
            && s.idle().is_some()
            && w.job.is_none()
            && pending.is_none()
        {
            system_off(right)
        }
        // Without a sealed calibration the normal image writes no flash on
        // USB, so an unlock could only stall. The bench unlocks instead.
        if UNLOCK.swap(false, AcqRel)
            && right
            && s.supply().usb
            && s.idle().is_some_and(|b| b.calibrated())
        {
            STOP.store(false, Release);
            if s.state() == State::Locked
                && s.sample(Channel::Sensor).is_some_and(|v| !v.at_least(100))
            {
                // A deferred Store cannot run while servicing. Resume it
                // after the interlock page has been committed.
                if let Some(Job::Store(req, _)) = w.job.take() {
                    pending = Some(req);
                }
                s.service(true)
            }
            last_io = now();
        }
        if (!authorized || STOP.load(Acquire) || pending.is_some())
            && matches!(w.job, Some(Job::Start))
        {
            w.job = None;
        }
        if w.job.is_none() {
            stall.observe(None, now());
            if s.state() == State::Servicing {
                w.job = Some(Job::Rotate);
                last_io = now()
            } else if pending.is_some() && s.idle().is_some() {
                w.job = pending.take().map(|r| Job::Store(r, Default::default()));
                last_io = now()
            } else if right
                && authorized
                && s.state() == State::Off
                && !STOP.load(Acquire)
                && now().wrapping_sub(last_io) > 2_000_000
            {
                // The lamp load must not overlap the optical supply checks.
                // Ask for a dark lamp first and queue the start once it is.
                // The SAADC offset is calibrated just before, with the
                // optics unpowered. A calibration that does not finish
                // leaves every conversion failing, so no start follows.
                if light::hold(true) {
                    if s.refresh_offset() {
                        w.job = Some(Job::Start)
                    }
                    last_io = now()
                } else {
                    yielding = true
                }
            }
        }
        if let Some(d) = s.tick(MOTION.swap(false, AcqRel)) {
            if d != Delta::default() {
                LAST_INPUT.store(now(), Release)
            }
            motion.add(rotation.apply(d));
        }
        if let Some(d) = motion.take(now()) {
            X.fetch_add(i32::from(d.x), AcqRel);
            Y.fetch_add(i32::from(d.y), AcqRel);
        }
        if previous_state != Some(s.state()) {
            previous_state = Some(s.state());
            progress = now();
        }
        if right {
            OMNIS_OPTICAL.store(
                match s.state() {
                    State::Locked if s.fault == Some(Fault::NoBackup) => 8,
                    State::Locked => 2,
                    State::Uncalibrated => 3,
                    State::Servicing if now().wrapping_sub(progress) >= 60_000_000 => 5,
                    State::Servicing => 4,
                    State::Running => 6,
                    State::Off => 1,
                    _ => 7,
                },
                Release,
            )
        }
        let temp = TEMP.load(Acquire);
        // M_load uses the SAADC alone and only on battery, with nothing
        // queued that needs the board.
        let load_ok = !host.usb && w.job.is_none() && pending.is_none() && !STOP.load(Acquire);
        if temp != i32::MIN
            && (baseline == i32::MIN || recalibrate(baseline, temp))
            && !s.supply().suspended
            && !s.powered()
        {
            // Only with the optical supply down: a change while the optics
            // run waits for them to stop. A calibration that did not finish
            // is tried again with the next temperature reading, about 1 s
            // later.
            baseline = if s.refresh_offset() { temp } else { i32::MIN };
            TEMP.store(i32::MIN, Release)
        } else if now().wrapping_sub(next_battery) < 0x8000_0000
            && !s.supply().suspended
            && !light::lit()
            && let Some(board) = s.between_checks(BATTERY_ROOM_US)
        {
            // The periodic reading, then M_load from a packet. Neither
            // authorizes a light or advances either START check, but a low
            // or failed value still vetoes a pending light. A supply edge or
            // stop request ends the reading without a value, and the loop
            // deals with the cause first.
            if let Some(rest) = board.measure_cell(Measurement::Periodic) {
                let rest = rest.mv.map(Reading::floor);
                let load = if load_ok && board.supply().on_battery() {
                    let limit = Instant::now().as_micros() + crate::tx::SETTLE_US + TX_WAIT_US;
                    crate::tx::capture(board, &mut tx, limit, || true)
                        .await
                        .mv
                        .map(Reading::floor)
                } else {
                    None
                };
                let cell = under_load(rest, load, host.usb);
                let level = cell.and_then(|v| battery.update(v, host.usb));
                LEVEL.signal(level);
                light::reading(cell);
                if !host.usb && cell.is_none_or(|v| v < omnis_core::light::FAINT_MV) {
                    light::cut()
                }
                last_cell = now();
                if level == Some(0) && !s.supply().usb {
                    s.stop();
                    STOP.store(true, Release)
                }
                next_battery = now().wrapping_add(60_000_000)
            } else {
                next_battery = now().wrapping_add(100_000)
            }
        }
        OMNIS_SLOT.store(stall.observe(w.job.as_ref().map(Job::kind), now()), Release);
        // No lamp once shutdown is requested, during a USB suspend, nor on
        // the right while the optics are powered, about to start or
        // rewriting their stop record. A key press after boot arms the
        // optics, which start 2 s after boot, just when the lamp may first
        // light. The optics go first, so the lamp stays dark from the press.
        // A hold darkens a lit lamp at once.
        let armed = authorized && s.state() == State::Off && !STOP.load(Acquire);
        let optics = right
            && (armed
                || matches!(w.job, Some(Job::Start))
                || !matches!(s.state(), State::Off | State::Locked | State::Uncalibrated));
        light::hold(STOP.load(Acquire) || yielding || optics || s.supply().suspended);
        // During a TX capture keep the unique supervisor reference, so a
        // slot cannot repurpose SAADC. USB, optics, flash and calibration
        // all take precedence. Only idle battery operation reaches here.
        #[cfg(feature = "status-light-qualified")]
        if !host.usb
            && !optics
            && !STOP.load(Acquire)
            && w.job.is_none()
            && !yielding
            && let Some(need) = light::need()
            && let Some(board) = s.idle()
        {
            let sample = crate::tx::measure(board, &mut tx, need).await;
            light::cell(sample, Some(need));
        }
        light::watch();
        let current = slot::THREAD_TICK.load(Acquire);
        if current != thread_tick {
            thread_tick = current;
            watchdog.pet();
        }
        end_window();
        slot::release(w);
        let _ = with_timeout(
            Duration::from_micros(if host.usb { 850 } else { 950 }),
            WAKE.wait(),
        )
        .await;
    }
}
