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
//! stay low. The bench image always drives the lamp on command. Even with
//! the feature the normal image lights only on USB: on battery its radio
//! might send while the lamp starts, which the board does not allow.
use crate::board::{self, Board, SLEEP, mode, now, set};
use core::{
    cell::Cell,
    sync::atomic::{AtomicBool, AtomicU16, AtomicU32, Ordering::*},
};
use cortex_m::interrupt::{CriticalSection, Mutex, free};
use embassy_nrf::{
    Peri,
    interrupt::{self, InterruptExt},
    pac::{GPIOTE, POWER, PWM0, RTC2, TIMER3, USBD},
    peripherals,
};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, signal::Signal,
};
use embassy_time::Instant;
use omnis_core::{
    light::{
        BusWatch, CUTOFF_TICKS, Dark, FAINT_MV, Gate, Hardware, Key, LAMP, LIT_NOTE, Link, PIN_CNF,
        Permit, Pins, Reset, Sample, Sequencer, Step, dark_elapsed, overdue, usb_limits,
    },
    power::Source,
};

/// 0 dark, 1 lit, 2 held by the power task, 3 kept dark after a brownout
/// with the lamp on, 4 cut off and kept dark until reset, 5 no permit from
/// the supply: battery reading missing or below 1150 mV, or USB not ready,
/// 6 normal image built without `status-light-qualified`, 7 on battery in
/// an image whose radio may send during a start, see `Permit::quiet`.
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
/// The image runs the radio. Set once by `Lamp::new`. Starts true, so the
/// lamp stays dark on battery until told otherwise.
static RADIO: AtomicBool = AtomicBool::new(true);
/// The cutoff fired: dark until reset.
static TRIPPED: AtomicBool = AtomicBool::new(false);
/// Invalidates even a conversion already in flight. All changes to
/// eligibility, timestamps and pins serialize with this counter.
static SUPPLY_GEN: AtomicU32 = AtomicU32::new(0);
static FELL: Mutex<Cell<u64>> = Mutex::new(Cell::new(0));
/// The pins are outputs.
static READY: AtomicBool = AtomicBool::new(false);
/// PWM0 reads its single compare value from here by DMA.
static DUTY: AtomicU16 = AtomicU16::new(0);
static SAMPLE: Mutex<Cell<Option<Sample>>> = Mutex::new(Cell::new(None));
static ANSWER: Mutex<Cell<Option<u32>>> = Mutex::new(Cell::new(None));
static REQUEST: Mutex<Cell<Option<u32>>> = Mutex::new(Cell::new(None));
static CHECK: Mutex<Cell<Option<u64>>> = Mutex::new(Cell::new(None));
static BUS: AtomicBool = AtomicBool::new(false);
static CALIBRATED: AtomicBool = AtomicBool::new(false);
static PEER_CUE: AtomicBool = AtomicBool::new(false);
static WATCH: Mutex<Cell<BusWatch>> = Mutex::new(Cell::new(BusWatch::new()));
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
    POWER.events_usbdetected().read() != 0
        || POWER.events_usbremoved().read() != 0
        || GPIOTE.events_in(1).read() != 0
}

/// The safety task services user requests and then the two START checks.
/// The latter bypass the periodic telemetry schedule, even with EN high.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Need {
    Cue(u32),
    Check(u64),
}
pub fn need() -> Option<Need> {
    free(|cs| {
        REQUEST.borrow(cs).get().map(Need::Cue).or_else(|| {
            CHECK
                .borrow(cs)
                .get()
                .filter(|&due| {
                    micros() >= due
                        && SAMPLE
                            .borrow(cs)
                            .get()
                            .is_none_or(|v| v.sampled_start_us < due)
                })
                .map(Need::Check)
        })
    })
}

pub fn cell(sample: Sample, request: Option<Need>) -> bool {
    let valid = free(|cs| {
        // The left has no PF_N: the open P0.27 is never read.
        if !sample.current(micros(), generation())
            || edge()
            || POWER.usbregstatus().read().vbusdetect()
            || !board::pf_high()
        {
            return false;
        }
        let good = sample.mv.is_some_and(|v| v.at_least(FAINT_MV));
        if request.is_some() && need() != request {
            // A replacement request needs its own conversion. Never
            // ignore a weak or failed reading while the lamp is on.
            if !good && lit() {
                darken()
            }
            return false;
        }
        if let Some(Need::Cue(id)) = request {
            if good {
                guard(true)
            }
            ANSWER.borrow(cs).set(Some(id));
            REQUEST.borrow(cs).set(None);
        }
        SAMPLE.borrow(cs).set(Some(sample));
        if !good && lit() {
            darken()
        }
        good
    });
    POKE.signal(());
    valid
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
pub fn vbus(sample: Sample, source: Source) {
    free(|cs| {
        if !sample.current(micros(), generation())
            || edge()
            || !POWER.usbregstatus().read().vbusdetect()
        {
            return;
        }
        let cell = WATCH.borrow(cs);
        let mut watch = cell.get();
        let strict = lit() && STRICT.load(Acquire);
        let verdict = watch.observe(usb_limits(source), sample.mv, lit(), strict);
        cell.set(watch);
        SAMPLE.borrow(cs).set(Some(sample));
        if verdict.off {
            darken()
        }
    });
    if STRICT.load(Acquire) || !lit() {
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
/// PWM low first, then the enable. Safe from any context.
fn quench(hw: &Hardware) {
    set(hw.pwm, !hw.pwm_high);
    // The pin falls back to its GPIO latch, which is always inactive.
    PWM0.enable().write(|w| w.set_enable(false));
    PWM0.psel().out(0).write(|w| w.0 = u32::MAX);
    set(hw.enable, !hw.enable_high);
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
            quench(&LAMP)
        }
        if LIT.swap(false, AcqRel) {
            fell(cs);
        }
        guard(false);
        SUPPLY_GEN.fetch_add(1, AcqRel);
        SAMPLE.borrow(cs).set(None);
        ANSWER.borrow(cs).set(None);
        CHECK.borrow(cs).set(None);
        WATCH.borrow(cs).set(BusWatch::new());
        mark(false)
    })
}
pub fn cut() {
    darken();
    POKE.signal(())
}
pub fn revoke() {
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
    let supply = POWER.usbregstatus().read();
    let usb = supply.vbusdetect();
    Permit {
        dead: DEAD.load(Acquire) || TRIPPED.load(Acquire) || board::STOP.load(Acquire),
        held: HELD.load(Acquire),
        usb,
        bus: usb
            && BUS.load(Acquire)
            && supply.outputrdy()
            && USBD.usbpullup().read().connect()
            && board::monitored(),
        calibrated: CALIBRATED.load(Acquire),
        suspended: SLEEP.load(Acquire) || (usb && USBD.eventcause().read().suspend()),
        pf_high: board::pf_high(),
        transition: edge(),
        sample: SAMPLE.borrow(cs).get(),
        supply_gen: generation(),
        quiet: !RADIO.load(Acquire),
    }
}

// TIMER3 checks both POWER event latches and the live level. It does
// not own or acknowledge the MPSL CLOCK_POWER interrupt. While idle the
// latches stay armed and also veto publication and the next pin write.
static USB: AtomicBool = AtomicBool::new(false);
pub fn guard(on: bool) {
    free(|_| {
        if on {
            USB.store(POWER.usbregstatus().read().vbusdetect(), Release);
            TIMER3.tasks_start().write_value(1)
        } else if !lit() {
            TIMER3.tasks_stop().write_value(1)
        }
    })
}
pub struct EdgeIrq;
impl interrupt::typelevel::Handler<interrupt::typelevel::TIMER3> for EdgeIrq {
    unsafe fn on_interrupt() {
        if TIMER3.events_compare(0).read() != 0 {
            TIMER3.events_compare(0).write_value(0);
            if POWER.events_usbdetected().read() != 0
                || POWER.events_usbremoved().read() != 0
                || USB.load(Acquire) != POWER.usbregstatus().read().vbusdetect()
            {
                darken();
                BUS.store(false, Release);
                TIMER3.tasks_stop().write_value(1);
                crate::power::notify()
            }
        }
    }
}

pub struct Lamp {
    hw: &'static Hardware,
    seq: Sequencer,
    cuts: u32,
    _pwm: Peri<'static, peripherals::PWM0>,
    _rtc: Peri<'static, peripherals::RTC2>,
    _edges: Peri<'static, peripherals::TIMER3>,
}
impl Lamp {
    /// Call once per boot, before any path into System OFF. Returns the
    /// reset reason, read before anything clears RESETREAS, and whether the
    /// last run ended with the lamp on.
    ///
    /// The PWM pin doubles as SWO. `Board::new` has switched TRACECONFIG
    /// back to GPIO and checked it, hence the board argument.
    ///
    /// `radio`: the image runs MPSL and the SoftDevice Controller. They may
    /// send at any time, so the lamp never starts on battery.
    pub fn new(
        board: &Board,
        pwm: Peri<'static, peripherals::PWM0>,
        rtc: Peri<'static, peripherals::RTC2>,
        edges: Peri<'static, peripherals::TIMER3>,
        radio: bool,
    ) -> (Self, Reset, bool) {
        RADIO.store(radio, Release);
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
        CALIBRATED.store(board.stored(), Release);
        TIMER3.prescaler().write(|w| w.0 = 4);
        TIMER3.cc(0).write_value(125);
        TIMER3.shorts().write(|w| w.0 = 1);
        TIMER3.events_compare(0).write_value(0);
        TIMER3.intenset().write(|w| w.0 = 1 << 16);
        interrupt::TIMER3.set_priority(interrupt::Priority::P2);
        unsafe { interrupt::TIMER3.enable() }
        let low = free(fell);
        READY.store(true, Release);
        let lamp = Self {
            hw,
            seq: Sequencer::new(low),
            cuts: generation(),
            _pwm: pwm,
            _rtc: rtc,
            _edges: edges,
        };
        (lamp, Reset::from_reason(reason), lit)
    }
    pub fn lit(&self) -> bool {
        self.seq.lit()
    }
    pub fn drive(&mut self, power: bool, ticks: u16) -> Step {
        // No snapshot from the cue task authorizes a pin write. The
        // current sample, generation and live pins are read here.
        free(|cs| {
            let cut = self.cuts != generation() && self.seq.lit();
            self.cuts = generation();
            if cut {
                self.seq.cut(FELL.borrow(cs).get())
            }
            let gate = if cut {
                Gate::SHUT
            } else {
                permit(cs).gate(micros())
            };
            let step = self
                .seq
                .drive(self.hw, micros(), power, ticks, gate, |pins| {
                    Self::apply(cs, self.hw, pins)
                });
            STRICT.store(self.seq.strict(), Release);
            CHECK.borrow(cs).set(self.seq.sample_due(self.hw));
            step
        })
    }
    fn apply(cs: &CriticalSection, hw: &Hardware, pins: Pins) -> (bool, u64) {
        if !pins.enable {
            if LIT.swap(false, AcqRel) {
                quench(hw);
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
        }
        // External edges can latch even while interrupts are masked.
        let latest = permit(cs).gate(micros());
        if !latest.keep || (rising && !latest.start) {
            darken();
            return (false, micros());
        }
        if rising {
            set(hw.enable, hw.enable_high);
            cortex_m::asm::dsb();
            LIT.store(true, Release);
            RISE.store(now(), Release);
            RISES.fetch_add(1, AcqRel);
        }
        if !Self::pulse(hw, pins.ticks) || edge() {
            darken();
            return (false, micros());
        }
        (true, micros())
    }
    /// Zero stops PWM0 with the pin low. Any other value starts or updates
    /// it, never below the floor.
    fn pulse(hw: &Hardware, ticks: u16) -> bool {
        let r = PWM0;
        let running = r.enable().read().enable();
        if ticks == 0 {
            return !running;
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
        if !running {
            r.events_seqstarted(0).write_value(0)
        }
        r.tasks_dma().seq(0).start().write_value(1);
        running || board::until(10, || r.events_seqstarted(0).read() != 0)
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
        let (p, answer) = free(|cs| (permit(cs), ANSWER.borrow(cs).get()));
        light.usb(p.usb);
        light.bus(p.bus);
        light.quiet(p.quiet);
        let r = READING.load(Acquire);
        if r >> 16 != seen {
            seen = r >> 16;
            light.battery(Some(r as u16).filter(|&mv| mv != u16::MAX))
        }
        light.cell(
            p.sample
                .filter(|s| s.kind == omnis_core::light::Measurement::Tx)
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
        let step = lamp.drive(frame.power, LAMP.cue_ticks(frame.level));
        if !step.shown {
            // Refused or cut: the cue is over.
            light.cut(ms)
        }
        // Cover the dark pauses too. Do not run a high-frequency timer
        // on idle battery or during USB suspend.
        free(|cs| {
            if !light.lit()
                && !p.usb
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
            } else if !p.usb && !p.quiet {
                7
            } else if !free(|cs| permit(cs).gate(micros()).start) {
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
