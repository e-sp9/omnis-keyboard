//! Lamp pins and the task that feeds `omnis_core::light`. PWM0 alone drives
//! the LED switch: no PPI, GPIOTE, EGU or timer. The enable is a plain GPIO
//! at standard drive. `Sequencer` decides both levels for the normal image
//! and the bench alike. Every pin write happens with interrupts masked, so a
//! cut from an interrupt either comes first and is seen, or comes after and
//! darkens what was written. RTC2 cuts the enable `CUTOFF_MS` after it rose,
//! whatever the tasks are doing.
//!
//! The normal image lights the lamp only when built with the
//! `status-light-qualified` feature, once prototypes have passed the
//! board's qualification. Without it the lamp task never runs and both pins
//! stay low. The bench image always drives the lamp on command.
use crate::board::{Board, SLEEP, mode, now, set};
use core::{
    cell::Cell,
    sync::atomic::{AtomicBool, AtomicU16, AtomicU32, Ordering::*},
};
use cortex_m::interrupt::{Mutex, free};
use embassy_nrf::{
    Peri,
    interrupt::{self, InterruptExt},
    pac::{POWER, PWM0, RTC2},
    peripherals,
};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, signal::Signal,
};
use embassy_time::Instant;
use omnis_core::{
    light::{
        BusWatch, CUTOFF_TICKS, Dark, Gate, Hardware, Key, LAMP, LIT_NOTE, Link,
        OPTICAL_AFTER_LIGHT_US, PIN_CNF, Permit, Pins, Reset, Sequencer, Step, overdue, since,
        usb_limits,
    },
    power::Source,
};

/// 0 dark, 1 lit, 2 held by the power task, 3 kept dark after a brownout
/// with the lamp on, 4 cut off and kept dark until reset, 5 no permit from
/// the supply: battery reading missing or below 1150 mV, or USB not ready,
/// 6 normal image built without `status-light-qualified`.
#[unsafe(no_mangle)]
pub static OMNIS_LIGHT: AtomicU32 = AtomicU32::new(0);
/// The enable is high. Changes only with interrupts masked, with the pin.
static LIT: AtomicBool = AtomicBool::new(false);
/// `now()` at which the enable rose, valid while `LIT`.
static RISE: AtomicU32 = AtomicU32::new(0);
/// Enable rises since boot.
static RISES: AtomicU32 = AtomicU32::new(0);
/// The start limits apply to VBUS, see `Sequencer::strict`.
static STRICT: AtomicBool = AtomicBool::new(false);
static HELD: AtomicBool = AtomicBool::new(false);
/// System OFF requested or a panic: never lit again.
static DEAD: AtomicBool = AtomicBool::new(false);
/// The cutoff fired: dark until reset.
static TRIPPED: AtomicBool = AtomicBool::new(false);
/// Counts darkenings from outside the lamp's own sequence.
static CUTS: AtomicU32 = AtomicU32::new(0);
/// `now()` at which the enable last fell, or at which `Lamp::new` drove
/// both pins low, until `SETTLED`.
static FELL: AtomicU32 = AtomicU32::new(0);
/// The enable has been low for at least `OPTICAL_AFTER_LIGHT_US`.
static SETTLED: AtomicBool = AtomicBool::new(false);
/// The pins are outputs.
static READY: AtomicBool = AtomicBool::new(false);
/// PWM0 reads its single compare value from here by DMA.
static DUTY: AtomicU16 = AtomicU16::new(0);
/// The reading that permits light on battery: a sequence number in the high
/// half, the mV in the low half, 0 mV for none.
static CELL: AtomicU32 = AtomicU32::new(0);
/// A cue waits for a new cell reading.
static WANT: AtomicBool = AtomicBool::new(false);
/// See `omnis_core::light::Light::bus`.
static BUS: AtomicBool = AtomicBool::new(false);
/// The latest VBUS reading meets the start limit, and `now()` when it was
/// taken.
static VBUS: AtomicBool = AtomicBool::new(false);
static VBUS_AT: AtomicU32 = AtomicU32::new(0);
static WATCH: Mutex<Cell<BusWatch>> = Mutex::new(Cell::new(BusWatch::new()));
/// Latest own-cell reading: a sequence number in the high half, the mV in
/// the low half, 0xffff for a failed reading.
static READING: AtomicU32 = AtomicU32::new(0);
static PEER_LOW: AtomicBool = AtomicBool::new(false);
static PEER_LINKED: AtomicBool = AtomicBool::new(false);
static POKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static NOTES: Channel<CriticalSectionRawMutex, Note, 8> = Channel::new();

#[cfg_attr(
    not(feature = "status-light-qualified"),
    expect(dead_code, reason = "only the lamp task reads notes")
)]
pub enum Note {
    Link(Link),
    Key(Key),
}
/// False when the queue is full. A sender that must not lose a note retries.
/// Every limit on light is shared state instead, never a note. Without the
/// lamp task, notes are dropped.
pub fn tell(note: Note) -> bool {
    cfg!(not(feature = "status-light-qualified")) || NOTES.try_send(note).is_ok()
}
pub fn lit() -> bool {
    LIT.load(Acquire)
}
/// Power task only. Forbid or allow the lamp and report whether it is dark.
/// A lit lamp goes dark at once.
pub fn hold(on: bool) -> bool {
    if HELD.swap(on, AcqRel) != on {
        POKE.signal(())
    }
    if on && LIT.load(Acquire) {
        cut()
    }
    !LIT.load(Acquire)
}
/// Power task: the battery reading that permits light on battery. Only a
/// reading taken on battery with the lamp dark counts. `None` revokes it.
/// Each reading is new to the lamp task, even at the same voltage.
pub fn cell(mv: Option<u16>) {
    free(|_| {
        let seq = (CELL.load(Acquire) >> 16).wrapping_add(1) & 0xffff;
        CELL.store(mv.map_or(0, |mv| seq << 16 | u32::from(mv)), Release)
    });
    POKE.signal(())
}
/// Power task: a cue on battery waits for a new reading.
pub fn wants_cell() -> bool {
    WANT.load(Acquire)
}
/// Power task: a new own-cell reading, for the warning.
pub fn reading(mv: Option<u16>) {
    let seq = (READING.load(Acquire) >> 16).wrapping_add(1) & 0xffff;
    READING.store(seq << 16 | u32::from(mv.unwrap_or(u16::MAX)), Release);
    POKE.signal(())
}
/// Power task: the USB path may light.
pub fn bus(ready: bool) {
    if BUS.swap(ready, AcqRel) != ready {
        POKE.signal(())
    }
}
/// Power task, on every VBUS reading with D+ connected, before the D+
/// monitor sees it. `None` for a missed reading. Darkens the lamp at once
/// when its own count says so.
pub fn vbus(source: Source, mv: Option<u16>) {
    let strict = free(|cs| {
        let cell = WATCH.borrow(cs);
        let mut watch = cell.get();
        let lit = LIT.load(Acquire);
        let strict = lit && STRICT.load(Acquire);
        let verdict = watch.observe(usb_limits(source), mv, lit, strict);
        cell.set(watch);
        VBUS.store(verdict.start, Release);
        VBUS_AT.store(now(), Release);
        if verdict.off {
            darken()
        }
        strict
    });
    // A lamp that still waits for a start sample steps again at once.
    if strict || !LIT.load(Acquire) {
        POKE.signal(())
    }
}
/// Before every flash write or erase, in any context. A lit lamp goes dark
/// first. The operation runs to its end before the lamp task can run again.
pub fn flash() {
    if LIT.load(Acquire) {
        darken()
    }
}
/// Left only: the right hand's cell as last reported, and its link.
pub fn peer_low(low: bool) {
    PEER_LOW.store(low, Release);
    POKE.signal(())
}
pub fn peer_linked(up: bool) {
    PEER_LINKED.store(up, Release);
    POKE.signal(())
}

// The start-up code skips this section, so a brownout that keeps RAM alive
// leaves the previous run's note in place. The zeros here are never loaded.
#[unsafe(link_section = ".uninit.omnis_light")]
static NOTE: [AtomicU32; 2] = [const { AtomicU32::new(0) }; 2];
fn mark(lit: bool) {
    let words = if lit { LIT_NOTE } else { [0; 2] };
    for (cell, word) in NOTE.iter().zip(words) {
        cell.store(word, Release)
    }
}

fn arm() {
    let r = RTC2;
    r.tasks_stop().write_value(1);
    r.tasks_clear().write_value(1);
    r.cc(0).write(|w| w.set_compare(CUTOFF_TICKS));
    r.events_compare(0).write_value(0);
    r.intenset().write(|w| w.set_compare(0, true));
    r.tasks_start().write_value(1)
}
fn disarm() {
    let r = RTC2;
    r.intenclr().write(|w| w.set_compare(0, true));
    r.tasks_stop().write_value(1);
    r.events_compare(0).write_value(0)
}
/// PWM low first, then the enable. Safe from any context.
fn quench(hw: &Hardware) {
    set(hw.pwm, !hw.pwm_high);
    // The pin falls back to its GPIO latch, which is always inactive.
    PWM0.enable().write(|w| w.set_enable(false));
    PWM0.psel().out(0).write(|w| w.0 = u32::MAX);
    set(hw.enable, !hw.enable_high);
    disarm()
}
fn fell() {
    FELL.store(now(), Release);
    SETTLED.store(false, Release)
}
/// Both pins low from outside the lamp task. Any context, also above the
/// MPSL critical-section ceiling, so it never wakes a task.
fn darken() {
    free(|_| {
        CUTS.fetch_add(1, AcqRel);
        if READY.load(Acquire) {
            quench(&LAMP)
        }
        if LIT.swap(false, AcqRel) {
            fell()
        }
        mark(false)
    })
}
/// Dark at once: USB suspend or a supply change, the optics, a weak USB.
pub fn cut() {
    darken();
    POKE.signal(())
}
/// Dark at once, and no light until a new reading permits it: a battery
/// reading, or on USB a VBUS reading after the plug-in checks.
pub fn revoke() {
    free(|_| {
        CELL.fetch_and(0xffff_0000, AcqRel);
        BUS.store(false, Release);
        VBUS.store(false, Release)
    });
    cut()
}
/// Before System OFF, in the panic handlers and when the ADC hangs. System
/// OFF keeps GPIO outputs, so the pins are driven inactive, not left to
/// float.
pub fn kill() {
    DEAD.store(true, SeqCst);
    darken()
}
fn trip() {
    TRIPPED.store(true, SeqCst);
    darken();
    OMNIS_LIGHT.store(4, Release);
    POKE.signal(())
}
pub struct CutoffIrq;
impl interrupt::typelevel::Handler<interrupt::typelevel::RTC2> for CutoffIrq {
    unsafe fn on_interrupt() {
        if RTC2.events_compare(0).read() != 0 {
            RTC2.events_compare(0).write_value(0);
            trip()
        }
    }
}
/// Power task and bench loop. A second check of the cutoff after RTC2.
pub fn watch() {
    let t = now();
    if LIT.load(Acquire) && overdue(t, RISE.load(Acquire)) {
        trip()
    }
    // Retire the timestamp before the 32-bit clock can wrap past it.
    if READY.load(Acquire)
        && !LIT.load(Acquire)
        && since(t, FELL.load(Acquire)).is_none_or(|d| d >= 2 * OPTICAL_AFTER_LIGHT_US)
    {
        SETTLED.store(true, Release)
    }
}
/// Before the optics rise, before their stop check and on any abnormal
/// end. Drives the lamp dark at once if it is not. `None` if either pin was
/// high or the pins are not set up yet, else the microseconds since the
/// enable fell, less one RTC tick, and the rises since boot.
pub fn dark_for() -> Option<Dark> {
    let lit = !READY.load(Acquire) || LIT.load(Acquire) || PWM0.enable().read().enable();
    if lit {
        darken();
        return None;
    }
    let us = if SETTLED.load(Acquire) {
        u32::MAX
    } else {
        since(now(), FELL.load(Acquire)).map_or(0, |d| d.saturating_sub(31))
    };
    Some(Dark {
        us,
        rises: RISES.load(Acquire),
    })
}
fn permit() -> Permit {
    let cell = CELL.load(Acquire) as u16;
    Permit {
        dead: DEAD.load(Acquire) || TRIPPED.load(Acquire),
        held: HELD.load(Acquire),
        usb: POWER.usbregstatus().read().vbusdetect(),
        bus: BUS.load(Acquire),
        vbus: VBUS.load(Acquire),
        suspended: SLEEP.load(Acquire),
        cell: (cell != 0).then_some(cell),
    }
}
/// The gate at `t`, the sequencer's microseconds.
fn gate(t: u64) -> Gate {
    let age = (t as u32).wrapping_sub(VBUS_AT.load(Acquire));
    let at = if age < 0x8000_0000 {
        t.saturating_sub(u64::from(age))
    } else {
        0
    };
    permit().gate(t, at)
}

pub struct Lamp {
    hw: &'static Hardware,
    seq: Sequencer,
    cuts: u32,
    _pwm: Peri<'static, peripherals::PWM0>,
    _rtc: Peri<'static, peripherals::RTC2>,
}
impl Lamp {
    /// Call once per boot, before any path into System OFF. Returns the
    /// reset reason, read before anything clears RESETREAS, and whether the
    /// last run ended with the lamp on.
    ///
    /// The PWM pin doubles as SWO. `Board::new` has switched TRACECONFIG
    /// back to GPIO and checked it, hence the board argument.
    pub fn new(
        _: &Board,
        pwm: Peri<'static, peripherals::PWM0>,
        rtc: Peri<'static, peripherals::RTC2>,
    ) -> (Self, Reset, bool) {
        let hw = &LAMP;
        let reason = POWER.resetreas().read().0;
        POWER.resetreas().write(|w| w.0 = reason);
        let lit = NOTE.each_ref().map(|cell| cell.load(Acquire)) == LIT_NOTE;
        mark(false);
        for (pin, active) in [(hw.pwm, hw.pwm_high), (hw.enable, hw.enable_high)] {
            set(pin, !active);
            mode(pin, PIN_CNF)
        }
        let r = RTC2;
        r.intenclr().write(|w| w.0 = u32::MAX);
        r.evtenclr().write(|w| w.0 = u32::MAX);
        r.tasks_stop().write_value(1);
        r.prescaler().write(|w| w.set_prescaler(0));
        r.events_compare(0).write_value(0);
        interrupt::RTC2.set_priority(interrupt::Priority::P2);
        // The handler only drives the lamp pins low and latches the trip.
        unsafe { interrupt::RTC2.enable() }
        // How long the pins were low before reset is unknown, so the wait
        // before the next rise, and before the optics, counts from here.
        let low = Instant::now().as_micros();
        fell();
        READY.store(true, Release);
        let lamp = Self {
            hw,
            seq: Sequencer::new(low),
            cuts: CUTS.load(Acquire),
            _pwm: pwm,
            _rtc: rtc,
        };
        (lamp, Reset::from_reason(reason), lit)
    }
    pub fn lit(&self) -> bool {
        self.seq.lit()
    }
    /// Microseconds at which the enable rose, while it is high.
    pub fn rise(&self) -> Option<u64> {
        self.seq.rise()
    }
    /// Ask for the enable and a PWM compare value, and drive both pins.
    /// Call again after `wake` to finish the settling wait or a turn-off.
    pub fn drive(&mut self, power: bool, ticks: u16) -> Step {
        let t = Instant::now().as_micros();
        let cuts = CUTS.load(Acquire);
        if cuts != self.cuts {
            self.cuts = cuts;
            self.seq.cut(t)
        }
        let step = self.seq.step(self.hw, t, power, ticks, gate(t));
        if self.apply(step.pins, self.seq.strict()) {
            return step;
        }
        self.seq.cut(t);
        Step {
            pins: Pins::DARK,
            wake: None,
            shown: !power,
            capped: false,
        }
    }
    fn apply(&mut self, pins: Pins, strict: bool) -> bool {
        let hw = self.hw;
        free(|_| {
            let cuts = CUTS.load(Acquire);
            let barred = DEAD.load(Acquire) || TRIPPED.load(Acquire) || HELD.load(Acquire);
            if cuts != self.cuts || pins.enable && barred || !pins.enable && pins.ticks != 0 {
                // Cut from elsewhere since the step was decided.
                self.cuts = cuts;
                quench(hw);
                if LIT.swap(false, AcqRel) {
                    fell()
                }
                mark(false);
                return false;
            }
            STRICT.store(strict, Release);
            if pins.enable && !LIT.load(Acquire) {
                arm();
                RISE.store(now(), Release);
                RISES.fetch_add(1, AcqRel);
                mark(true);
                LIT.store(true, Release);
                set(hw.enable, hw.enable_high)
            }
            // PWM only ever behind a high enable.
            self.pulse(if LIT.load(Acquire) { pins.ticks } else { 0 });
            if !pins.enable && LIT.load(Acquire) {
                set(hw.enable, !hw.enable_high);
                disarm();
                LIT.store(false, Release);
                fell();
                mark(false)
            }
            true
        })
    }
    /// Zero stops PWM0 with the pin low. Any other value starts or updates
    /// it, never below the floor.
    fn pulse(&self, ticks: u16) {
        let hw = self.hw;
        let r = PWM0;
        let running = r.enable().read().enable();
        if ticks == 0 {
            if running {
                r.enable().write(|w| w.set_enable(false));
                r.psel().out(0).write(|w| w.0 = u32::MAX)
            }
            return;
        }
        // Bit 15 set: high while the counter is below the value.
        let ticks = hw.pulse(ticks);
        DUTY.store(if hw.pwm_high { 0x8000 | ticks } else { ticks }, Release);
        if !running {
            // PWM0 gets the LED switch pin only. The enable is never routed to it.
            r.psel().out(0).write(|w| w.0 = u32::from(hw.pwm));
            r.intenclr().write(|w| w.0 = u32::MAX);
            r.shorts().write(|w| w.0 = 0);
            r.enable().write(|w| w.set_enable(true));
            r.mode().write(|w| w.0 = 0);
            r.prescaler().write(|w| w.0 = u32::from(hw.prescaler));
            r.countertop().write(|w| w.set_countertop(hw.top));
            r.loop_().write(|w| w.0 = 0);
            r.decoder().write(|w| w.0 = 0);
            r.dma().seq(0).ptr().write_value(DUTY.as_ptr() as u32);
            r.dma().seq(0).maxcnt().write(|w| w.0 = 1);
            r.dma().seq(0).refresh().write(|w| w.0 = 0);
            r.dma().seq(0).enddelay().write(|w| w.0 = 0);
        }
        // The static value is reloaded at the next period boundary.
        r.tasks_dma().seq(0).start().write_value(1)
    }
}

/// Normal image without `status-light-qualified`: the pins stay low.
#[cfg(not(feature = "status-light-qualified"))]
pub fn disabled(_: Lamp, _: omnis_core::light::Boot) {
    OMNIS_LIGHT.store(6, Release)
}

#[cfg(feature = "status-light-qualified")]
#[embassy_executor::task]
pub async fn run(right: bool, mut lamp: Lamp, boot: omnis_core::light::Boot) {
    use embassy_futures::select::{Either3, select3};
    use embassy_time::Timer;
    use omnis_core::light::Light;
    let mut light = Light::new(right, &LAMP, boot);
    let mut inbox = None;
    let mut seen = READING.load(Acquire) >> 16;
    loop {
        let ms = Instant::now().as_millis();
        let p = permit();
        light.usb(p.usb);
        light.bus(p.bus);
        let r = READING.load(Acquire);
        if r >> 16 != seen {
            seen = r >> 16;
            light.battery(Some(r as u16).filter(|&mv| mv != u16::MAX))
        }
        let c = CELL.load(Acquire);
        light.cell(p.cell, (c >> 16) as u16);
        light.peer_battery(PEER_LINKED.load(Acquire) && PEER_LOW.load(Acquire));
        light.hold(p.held || p.suspended);
        if p.dead {
            light.shutdown()
        }
        while let Some(note) = inbox.take().or_else(|| NOTES.try_receive().ok()) {
            match note {
                Note::Link(link) => light.link(link, ms),
                Note::Key(key) => light.pressed(key, ms),
            }
        }
        let frame = light.poll(ms);
        WANT.store(light.wants_cell(), Release);
        let step = lamp.drive(frame.power, LAMP.cue_ticks(frame.level));
        if !step.shown {
            // Refused or cut: the cue is over.
            light.cut(ms)
        }
        if !p.dead {
            let state = if lamp.lit() {
                1
            } else if p.held || p.suspended {
                2
            } else if light.locked() {
                3
            } else if !gate(Instant::now().as_micros()).start {
                5
            } else {
                0
            };
            OMNIS_LIGHT.store(state, Release)
        }
        let us = [frame.wake.map(|ms| ms.saturating_mul(1000)), step.wake]
            .into_iter()
            .flatten()
            .min()
            .unwrap_or(60_000_000);
        let sleep = Timer::after_micros(us.max(1));
        if let Either3::Second(note) = select3(sleep, NOTES.receive(), POKE.wait()).await {
            inbox = Some(note)
        }
    }
}
