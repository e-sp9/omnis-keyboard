//! Lamp pins and the task that feeds `omnis_core::light`. PWM0 alone drives
//! both pins of the charge pump, so their edges keep the order that
//! `omnis_core::light::Pump` fixes. The pump stops only through the PWM's own
//! stop, which takes effect at the end of a cycle, when both pins fall
//! together. The GPIO latches stay low, so the pins remain driven low while
//! the PWM is off. `Sequencer` decides when the pump runs, for the normal
//! image and the bench alike. Every pin write happens with interrupts
//! masked, so a cut from an interrupt either comes first and is seen, or
//! comes after and darkens what was started. RTC2 stops the pump `CUTOFF_MS`
//! after it started, whatever the tasks are doing. A power-fail warning and
//! USB detection stop it through PPI, without the CPU.
//!
//! The normal image lights the lamp on battery only, never on USB. Built
//! without the `status-light-qualified` feature, which is on by default, its
//! lamp task never runs and both pins stay low. The bench image drives the
//! lamp on command and on USB only: its probe has fixed 3.3 V signals and
//! must never see a board on the cell.
use crate::board::{self, Board, SLEEP, mode, now, pof_seen, set};
use core::{
    cell::Cell,
    sync::atomic::{AtomicBool, AtomicU32, Ordering::*},
};
use cortex_m::interrupt::{CriticalSection, Mutex, free};
use embassy_nrf::{
    Peri,
    interrupt::{self, InterruptExt},
    pac::{POWER, PPI, PWM0, RTC2, TIMER3, USBD},
    peripherals,
};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, signal::Signal,
};
use embassy_time::Instant;
use omnis_core::{
    light::{
        CUTOFF_TICKS, CYCLE_TICKS, CYCLES, Dark, Key, LED_ON_CNF, LED_PUMP_CNF, LIT_NOTE, Link,
        Permit, Reset, Sample, Sequencer, Step, TABLE, dark_elapsed, overdue, window,
    },
    pins::{LED_ON, side},
};

/// 0 dark, 1 lit, 2 held by the power task, 3 kept dark after a brownout
/// with the lamp on, 4 cut off and kept dark until reset, 5 no permit from
/// the supply: battery reading missing or below `FAINT_MV`, 6 normal image
/// built without `status-light-qualified`, 7 dark because of USB.
#[unsafe(no_mangle)]
pub static OMNIS_LIGHT: AtomicU32 = AtomicU32::new(0);
/// The bench image. Set once, before the lamp can light.
static BENCH: AtomicBool = AtomicBool::new(false);
/// The pump runs. Changes only with interrupts masked, with the PWM.
static LIT: AtomicBool = AtomicBool::new(false);
/// `now()` at which the pump started, valid while `LIT`.
static RISE: AtomicU32 = AtomicU32::new(0);
/// Starts of the pump since boot.
static RISES: AtomicU32 = AtomicU32::new(0);
static HELD: AtomicBool = AtomicBool::new(false);
/// System OFF requested or a panic: never lit again.
static DEAD: AtomicBool = AtomicBool::new(false);
/// The cutoff fired: dark until reset.
static TRIPPED: AtomicBool = AtomicBool::new(false);
/// Invalidates even a conversion already in flight. All changes to
/// eligibility, timestamps and pins serialize with this counter.
static SUPPLY_GEN: AtomicU32 = AtomicU32::new(0);
static FELL: Mutex<Cell<u64>> = Mutex::new(Cell::new(0));
/// The pins are outputs.
static READY: AtomicBool = AtomicBool::new(false);
/// PWM0 reads `TABLE` by DMA, which needs it in RAM. Never written.
static WORDS: [AtomicU32; TABLE.len()] = {
    let mut words = [const { AtomicU32::new(0) }; TABLE.len()];
    let mut i = 0;
    while i < TABLE.len() {
        words[i] = AtomicU32::new(TABLE[i]);
        i += 1
    }
    words
};
static SAMPLE: Mutex<Cell<Option<Sample>>> = Mutex::new(Cell::new(None));
static ANSWER: Mutex<Cell<Option<u32>>> = Mutex::new(Cell::new(None));
#[cfg(feature = "status-light-qualified")]
static REQUEST: Mutex<Cell<Option<u32>>> = Mutex::new(Cell::new(None));
static PEER_CUE: AtomicBool = AtomicBool::new(false);
/// Latest own-cell reading: a sequence number in the high half, the mV in
/// the low half, 0xffff for a failed reading.
static READING: AtomicU32 = AtomicU32::new(0);
static PEER_LOW: AtomicBool = AtomicBool::new(false);
static PEER_LOST: AtomicBool = AtomicBool::new(false);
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
fn micros() -> u64 {
    Instant::now().as_micros()
}

pub fn generation() -> u32 {
    SUPPLY_GEN.load(Acquire)
}
fn edge() -> bool {
    POWER.events_usbdetected().read() != 0 || POWER.events_usbremoved().read() != 0 || pof_seen()
}

/// The power task answers this request with a battery reading.
#[cfg(feature = "status-light-qualified")]
pub fn need() -> Option<u32> {
    free(|cs| REQUEST.borrow(cs).get())
}

#[cfg(feature = "status-light-qualified")]
pub fn cell(sample: Sample, request: u32) {
    free(|cs| {
        if !sample.current(micros(), generation())
            || edge()
            || POWER.usbregstatus().read().vbusdetect()
            // A replacement request needs its own conversion.
            || need() != Some(request)
        {
            return;
        }
        let good = sample
            .mv
            .is_some_and(|v| v.at_least(omnis_core::light::FAINT_MV));
        if good {
            guard(true)
        }
        ANSWER.borrow(cs).set(Some(request));
        REQUEST.borrow(cs).set(None);
        SAMPLE.borrow(cs).set(Some(sample));
        if !good && lit() {
            darken()
        }
    });
    POKE.signal(())
}
/// Power task: a new own-cell reading, for the warning.
pub fn reading(mv: Option<u16>) {
    let seq = (READING.load(Acquire) >> 16).wrapping_add(1) & 0xffff;
    READING.store(seq << 16 | u32::from(mv.unwrap_or(u16::MAX)), Release);
    POKE.signal(())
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
    if !up {
        PEER_LOST.store(true, Release);
        if PEER_CUE.load(Acquire) {
            cut()
        }
    }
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
/// Stop the pump. The PWM finishes its cycle first, 10 µs at most, and both
/// pins fall together at its end, to the GPIO latches that are always low.
/// Safe from any context.
fn quench() {
    let r = PWM0;
    if r.enable().read().enable() {
        r.tasks_stop().write_value(1);
        board::until(25, || r.events_stopped().read() != 0);
        r.enable().write(|w| w.set_enable(false));
        for n in 0..4 {
            r.psel().out(n).write(|w| w.0 = u32::MAX)
        }
    }
    disarm()
}
fn fell(cs: &CriticalSection) -> u64 {
    cortex_m::asm::dsb();
    let t = micros();
    FELL.borrow(cs).set(t);
    t
}
/// No task wake here: may also run at MPSL callback priority.
#[inline(never)]
pub fn darken() {
    free(|cs| {
        if READY.load(Acquire) {
            quench()
        }
        if LIT.swap(false, AcqRel) {
            fell(cs);
        }
        guard(false);
        SUPPLY_GEN.fetch_add(1, AcqRel);
        SAMPLE.borrow(cs).set(None);
        ANSWER.borrow(cs).set(None);
        mark(false)
    })
}
/// No light until a new reading.
pub fn cut() {
    darken();
    POKE.signal(())
}
/// Before System OFF, in the panic handlers and when the ADC hangs. System
/// OFF keeps GPIO outputs, so the pins stay driven low, not left to float.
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
    free(|_| {
        if lit() && overdue(now(), RISE.load(Acquire)) {
            trip()
        }
    })
}
/// Keep the full RTC timestamp. No retired timestamp or independent
/// "settled" flag can survive a later falling edge.
pub fn dark_for() -> Option<Dark> {
    free(|cs| {
        if !READY.load(Acquire) || lit() || PWM0.enable().read().enable() {
            darken();
            return None;
        }
        Some(Dark {
            us: dark_elapsed(micros(), FELL.borrow(cs).get()),
            rises: RISES.load(Acquire),
        })
    })
}
fn permit(cs: &CriticalSection) -> Permit {
    let usb = POWER.usbregstatus().read().vbusdetect();
    Permit {
        bench: BENCH.load(Acquire),
        dead: DEAD.load(Acquire) || TRIPPED.load(Acquire) || board::STOP.load(Acquire),
        held: HELD.load(Acquire),
        usb,
        low: pof_seen(),
        suspended: SLEEP.load(Acquire) || (usb && USBD.eventcause().read().suspend()),
        transition: edge(),
        sample: SAMPLE.borrow(cs).get(),
        supply_gen: generation(),
    }
}

// TIMER3 looks at the POWER event latches and the live USB level every
// 125 µs while the lamp is lit or the optics are powered. It does not own or
// acknowledge the MPSL CLOCK_POWER interrupt. Its second purpose is to keep
// the high-frequency clock running: the power-fail comparator works only
// with it, and the hardware cut of the pump and the optics depends on that.
static USB: AtomicBool = AtomicBool::new(false);
static OPTICS: AtomicBool = AtomicBool::new(false);
const TICK: u32 = 1 << 16;
pub fn guard(on: bool) {
    free(|_| {
        if on {
            USB.store(POWER.usbregstatus().read().vbusdetect(), Release);
            TIMER3.intenset().write(|w| w.0 = TICK);
            TIMER3.tasks_start().write_value(1)
        } else if !lit() && !OPTICS.load(Acquire) {
            TIMER3.tasks_stop().write_value(1)
        }
    })
}
/// The optical supplies are up, or about to be.
pub fn optics(on: bool) {
    free(|_| {
        if OPTICS.swap(on, AcqRel) || on {
            guard(on)
        }
    })
}
pub struct EdgeIrq;
impl interrupt::typelevel::Handler<interrupt::typelevel::TIMER3> for EdgeIrq {
    unsafe fn on_interrupt() {
        if TIMER3.events_compare(0).read() != 0 {
            TIMER3.events_compare(0).write_value(0);
            if edge() || USB.load(Acquire) != POWER.usbregstatus().read().vbusdetect() {
                // Once is enough until the power task has dealt with it. The
                // timer runs on for the clock while the optics are up.
                TIMER3.intenclr().write(|w| w.0 = TICK);
                darken();
                crate::power::notify()
            }
        }
    }
}

pub struct Lamp {
    pump: u8,
    seq: Sequencer,
    cuts: u32,
    _pwm: Peri<'static, peripherals::PWM0>,
    _rtc: Peri<'static, peripherals::RTC2>,
    _edges: Peri<'static, peripherals::TIMER3>,
    _cuts: Cuts,
}
/// PPI channels that stop the pump on a power-fail warning and on USB.
pub type Cuts = (
    Peri<'static, peripherals::PPI_CH1>,
    Peri<'static, peripherals::PPI_CH2>,
);
impl Lamp {
    /// Call once per boot, before any path into System OFF. Returns the
    /// reset reason, read before anything clears RESETREAS, and whether the
    /// last run ended with the lamp on.
    pub fn new(
        board: &Board,
        pwm: Peri<'static, peripherals::PWM0>,
        rtc: Peri<'static, peripherals::RTC2>,
        edges: Peri<'static, peripherals::TIMER3>,
        cuts: Cuts,
    ) -> (Self, Reset, bool) {
        BENCH.store(board.bench(), Release);
        let pump = side(board.right()).led_pump;
        let reason = POWER.resetreas().read().0;
        POWER.resetreas().write(|w| w.0 = reason);
        let lit = NOTE.each_ref().map(|cell| cell.load(Acquire)) == LIT_NOTE;
        mark(false);
        for (pin, cnf) in [(LED_ON, LED_ON_CNF), (pump, LED_PUMP_CNF)] {
            set(pin, false);
            mode(pin, cnf)
        }
        let stop = PWM0.tasks_stop().as_ptr() as u32;
        for (i, event) in [
            (1, POWER.events_pofwarn().as_ptr()),
            (2, POWER.events_usbdetected().as_ptr()),
        ] {
            PPI.ch(i).eep().write_value(event as u32);
            PPI.ch(i).tep().write_value(stop);
            PPI.chenset().write(|w| w.0 = 1 << i)
        }
        let r = RTC2;
        r.intenclr().write(|w| w.0 = u32::MAX);
        r.evtenclr().write(|w| w.0 = u32::MAX);
        r.tasks_stop().write_value(1);
        r.prescaler().write(|w| w.set_prescaler(0));
        r.events_compare(0).write_value(0);
        interrupt::RTC2.set_priority(interrupt::Priority::P2);
        // The handler only stops the pump and latches the trip.
        unsafe { interrupt::RTC2.enable() }
        TIMER3.prescaler().write(|w| w.0 = 4);
        TIMER3.cc(0).write_value(125);
        TIMER3.shorts().write(|w| w.0 = 1);
        TIMER3.events_compare(0).write_value(0);
        interrupt::TIMER3.set_priority(interrupt::Priority::P2);
        unsafe { interrupt::TIMER3.enable() }
        // How long the pins were low before reset is unknown, so the wait
        // before the next light, and before the optics, counts from here.
        let low = free(fell);
        READY.store(true, Release);
        let lamp = Self {
            pump,
            seq: Sequencer::new(low),
            cuts: generation(),
            _pwm: pwm,
            _rtc: rtc,
            _edges: edges,
            _cuts: cuts,
        };
        (lamp, Reset::from_reason(reason), lit)
    }
    pub fn lit(&self) -> bool {
        self.seq.lit()
    }
    /// Run the pump for `cycles` of every `CYCLES`. Zero stops it.
    pub fn drive(&mut self, cycles: u16) -> Step {
        // No snapshot from the cue task authorizes light. The current
        // sample, generation and live registers are read here.
        free(|cs| {
            let cut = self.cuts != generation() && self.seq.lit();
            self.cuts = generation();
            if cut {
                self.seq.cut(FELL.borrow(cs).get())
            }
            let allowed = !cut && permit(cs).allows(micros());
            let pump = self.pump;
            self.seq
                .drive(micros(), cycles, allowed, |n| Self::apply(cs, pump, n))
        })
    }
    fn apply(cs: &CriticalSection, pump: u8, cycles: u16) -> (bool, u64) {
        if cycles == 0 {
            if LIT.swap(false, AcqRel) {
                quench();
                let done = fell(cs);
                mark(false);
                return (true, done);
            }
            return (true, micros());
        }
        let rising = !lit();
        if rising {
            guard(true);
            arm();
            mark(true);
            LIT.store(true, Release);
            RISE.store(now(), Release);
            RISES.fetch_add(1, AcqRel);
        }
        // External edges can latch even while interrupts are masked. One
        // that comes after this check stops the PWM through PPI.
        if !permit(cs).allows(micros()) || !Self::pulse(pump, cycles) || edge() {
            darken();
            return (false, micros());
        }
        (true, micros())
    }
    /// Start the pump, or change the brightness at the next dimming period.
    /// False if the PWM did not start or was stopped by the hardware.
    fn pulse(pump: u8, cycles: u16) -> bool {
        let r = PWM0;
        let running = r.enable().read().enable();
        // Both sequences play the same window. Each reads its address once,
        // when it starts.
        for n in 0..2 {
            r.dma()
                .seq(n)
                .ptr()
                .write_value(WORDS[window(cycles)..].as_ptr() as u32)
        }
        if running {
            return r.events_stopped().read() == 0;
        }
        // Grouped load: outputs 0 and 1 take the first half word, 2 and 3
        // the second.
        r.psel().out(0).write(|w| w.0 = u32::from(LED_ON));
        r.psel().out(2).write(|w| w.0 = u32::from(pump));
        r.intenclr().write(|w| w.0 = u32::MAX);
        r.shorts().write(|w| w.0 = 0);
        r.enable().write(|w| w.set_enable(true));
        r.mode().write(|w| w.0 = 0);
        r.prescaler().write(|w| w.0 = 0);
        r.countertop().write(|w| w.set_countertop(CYCLE_TICKS));
        r.decoder().write(|w| w.0 = 1);
        // Two sequences of 1 ms, 65,535 times: longer than `MAX_ON_MS` by
        // far. No shortcut restarts the PWM, so nothing competes with STOP.
        r.loop_().write(|w| w.0 = 0xffff);
        for n in 0..2 {
            let seq = r.dma().seq(n);
            seq.maxcnt().write(|w| w.0 = 2 * u32::from(CYCLES));
            seq.refresh().write(|w| w.0 = 0);
            seq.enddelay().write(|w| w.0 = 0);
        }
        r.events_stopped().write_value(0);
        r.events_seqstarted(0).write_value(0);
        cortex_m::asm::dsb();
        r.tasks_dma().seq(0).start().write_value(1);
        board::until(25, || r.events_seqstarted(0).read() != 0)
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
    use omnis_core::light::{Light, cue_cycles};
    let mut light = Light::new(right, boot);
    let mut inbox = None;
    let mut seen = READING.load(Acquire) >> 16;
    loop {
        let ms = Instant::now().as_millis();
        let (p, answer) = free(|cs| (permit(cs), ANSWER.borrow(cs).get()));
        light.usb(p.usb);
        let r = READING.load(Acquire);
        if r >> 16 != seen {
            seen = r >> 16;
            light.battery(Some(r as u16).filter(|&mv| mv != u16::MAX))
        }
        light.cell(
            p.sample
                .filter(|s| s.kind == omnis_core::light::Measurement::Light)
                .and_then(|s| s.mv)
                .map(omnis_core::power::Reading::floor),
            answer,
        );
        if PEER_LOST.swap(false, AcqRel) && light.showing_peer() {
            light.cut(ms)
        }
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
        PEER_CUE.store(light.showing_peer(), Release);
        free(|cs| {
            let request = light
                .request_id()
                .filter(|&id| ANSWER.borrow(cs).get() != Some(id));
            REQUEST.borrow(cs).set(request)
        });
        let step = lamp.drive(cue_cycles(frame.level));
        if !step.shown {
            // Refused or cut: the cue is over.
            light.cut(ms)
        }
        // Cover the dark pauses too. Do not run a high-frequency timer
        // while idle.
        free(|cs| {
            if !light.lit()
                && REQUEST.borrow(cs).get().is_none()
                && ANSWER.borrow(cs).get() == answer
            {
                guard(false)
            }
        });
        if !p.dead {
            let state = if lamp.lit() {
                1
            } else if p.held || p.suspended {
                2
            } else if light.locked() {
                3
            } else if p.usb {
                7
            } else if !free(|cs| permit(cs).allows(micros())) {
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
