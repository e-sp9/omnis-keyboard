//! Lamp pins and the task that feeds `omnis_core::light`. PWM0 alone drives
//! the LED switch: no PPI, GPIOTE, EGU or timer. The enable is a plain GPIO
//! at standard drive. `Sequencer` decides both levels for the normal image
//! and the bench alike. Every pin write happens with interrupts masked, so a
//! cut from an interrupt either comes first and is seen, or comes after and
//! darkens what was written. RTC2 cuts the enable `CUTOFF_MS` after it rose,
//! whatever the tasks are doing.
use crate::board::{Board, SLEEP, mode, now, set};
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, Ordering::*};
use cortex_m::interrupt::free;
use embassy_futures::select::{Either3, select3};
use embassy_nrf::{
    Peri,
    interrupt::{self, InterruptExt},
    pac::{POWER, PWM0, RTC2},
    peripherals,
};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, signal::Signal,
};
use embassy_time::{Instant, Timer};
use omnis_core::light::{
    Boot, CUTOFF_TICKS, Hardware, Key, LAMP, LIT_NOTE, Light, Link, PIN_CNF, Permit, Pins,
    QUIET_US, Reset, Sequencer, Step, overdue, since,
};

/// 0 dark, 1 lit, 2 held by the power task, 3 kept dark after a brownout
/// with the lamp on, 4 cut off and kept dark until reset, 5 no permit from
/// the supply: battery reading missing or below 1150 mV, or USB not ready.
#[unsafe(no_mangle)]
pub static OMNIS_LIGHT: AtomicU32 = AtomicU32::new(0);
/// The enable is high. Changes only with interrupts masked, with the pin.
static LIT: AtomicBool = AtomicBool::new(false);
/// `now()` at which the enable rose, valid while `LIT`.
static RISE: AtomicU32 = AtomicU32::new(0);
static HELD: AtomicBool = AtomicBool::new(false);
/// System OFF requested or a panic: never lit again.
static DEAD: AtomicBool = AtomicBool::new(false);
/// The cutoff fired: dark until reset.
static TRIPPED: AtomicBool = AtomicBool::new(false);
/// Counts darkenings from outside the lamp's own sequence.
static CUTS: AtomicU32 = AtomicU32::new(0);
/// `now()` at which the enable last fell, until `SETTLED`.
static FELL: AtomicU32 = AtomicU32::new(0);
/// The enable has been low for at least `QUIET_US`.
static SETTLED: AtomicBool = AtomicBool::new(true);
/// The pins are outputs.
static READY: AtomicBool = AtomicBool::new(false);
/// PWM0 reads its single compare value from here by DMA.
static DUTY: AtomicU16 = AtomicU16::new(0);
/// The reading that permits light on battery, 0 for none.
static CELL: AtomicU16 = AtomicU16::new(0);
/// See `omnis_core::light::Light::bus`.
static BUS: AtomicBool = AtomicBool::new(false);
/// Latest own-cell reading: a sequence number in the high half, the mV in
/// the low half, 0xffff for a failed reading.
static READING: AtomicU32 = AtomicU32::new(0);
static PEER_LOW: AtomicBool = AtomicBool::new(false);
static PEER_LINKED: AtomicBool = AtomicBool::new(false);
static POKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static NOTES: Channel<CriticalSectionRawMutex, Note, 8> = Channel::new();

pub enum Note {
    Link(Link),
    Key(Key),
}
/// False when the queue is full. A sender that must not lose a note retries.
/// Every limit on light is shared state instead, never a note.
pub fn tell(note: Note) -> bool {
    NOTES.try_send(note).is_ok()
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
pub fn cell(mv: Option<u16>) {
    let mv = mv.unwrap_or(0);
    if CELL.swap(mv, AcqRel) != mv {
        POKE.signal(())
    }
}
/// Power task: a new own-cell reading, for the warning.
pub fn reading(mv: Option<u16>) {
    let seq = (READING.load(Acquire) >> 16).wrapping_add(1) & 0xffff;
    READING.store(seq << 16 | u32::from(mv.unwrap_or(u16::MAX)), Release);
    POKE.signal(())
}
/// Power task: the USB path may start a light.
pub fn bus(ready: bool) {
    if BUS.swap(ready, AcqRel) != ready {
        POKE.signal(())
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
/// Dark at once, and no light on battery until a new reading permits it.
pub fn revoke() {
    CELL.store(0, Release);
    BUS.store(false, Release);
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
    if !LIT.load(Acquire) && since(t, FELL.load(Acquire)).is_none_or(|d| d >= 2 * QUIET_US) {
        SETTLED.store(true, Release)
    }
}
/// Before the optics rise and before their stop check samples the rail.
/// Drives the lamp dark if it is not. `None` if the enable was high, else
/// the microseconds since it fell, less one RTC tick.
pub fn dark_for() -> Option<u32> {
    if LIT.load(Acquire) {
        darken();
        return None;
    }
    if SETTLED.load(Acquire) {
        return Some(u32::MAX);
    }
    Some(since(now(), FELL.load(Acquire)).map_or(0, |d| d.saturating_sub(31)))
}
fn permit() -> Permit {
    let cell = CELL.load(Acquire);
    Permit {
        dead: DEAD.load(Acquire) || TRIPPED.load(Acquire),
        held: HELD.load(Acquire),
        usb: POWER.usbregstatus().read().vbusdetect(),
        bus: BUS.load(Acquire),
        suspended: SLEEP.load(Acquire),
        cell: (cell != 0).then_some(cell),
    }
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
        READY.store(true, Release);
        let lamp = Self {
            hw,
            seq: Sequencer::new(),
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
        let cuts = CUTS.load(Acquire);
        if cuts != self.cuts {
            self.cuts = cuts;
            self.seq.cut()
        }
        let t = Instant::now().as_micros();
        let step = self.seq.step(self.hw, t, power, ticks, permit().gate());
        if self.apply(step.pins) {
            return step;
        }
        self.seq.cut();
        Step {
            pins: Pins::DARK,
            wake: None,
            shown: !power,
            capped: false,
        }
    }
    fn apply(&mut self, pins: Pins) -> bool {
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
            if pins.enable && !LIT.load(Acquire) {
                arm();
                RISE.store(now(), Release);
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

#[embassy_executor::task]
pub async fn run(right: bool, mut lamp: Lamp, boot: Boot) {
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
        light.cell(p.cell);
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
            } else if !p.gate().start {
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
