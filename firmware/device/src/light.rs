//! Lamp outputs and the task that feeds `omnis_core::light`. The LED switch
//! is driven by PWM0 alone: no interrupt, PPI, GPIOTE, EGU or timer. The
//! boost enable is a plain GPIO at standard drive that changes level only
//! in `kindle` and `quench`, once each per cue. Both pins are inactive
//! outside a cue.
use crate::board::{Board, mode, now, set};
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, Ordering::*};
use embassy_futures::select::{Either3, select3};
use embassy_nrf::{
    Peri,
    pac::{POWER, PWM0},
    peripherals,
};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, signal::Signal,
};
use embassy_time::{Instant, Timer};
use omnis_core::light::{
    Boot, CHARGE_MS, Frame, Hardware, Key, LAMP, LIT_NOTE, Light, Link, MAX_ON_MS, PIN_CNF,
    QUIET_US, Reset,
};

/// 0 dark, 1 lit, 2 held by the power task, 3 kept dark after a brownout
/// with the lamp on, 4 overrun.
#[unsafe(no_mangle)]
pub static OMNIS_LIGHT: AtomicU32 = AtomicU32::new(0);
/// The boost converter is enabled, or the lamp task is about to enable it.
static LIT: AtomicBool = AtomicBool::new(false);
static HELD: AtomicBool = AtomicBool::new(false);
static DEAD: AtomicBool = AtomicBool::new(false);
/// RTC microseconds with bit 0 set while enabled, zero while dark.
static SINCE: AtomicU32 = AtomicU32::new(0);
/// RTC microseconds at which the enable last fell, until `SETTLED`.
static FELL: AtomicU32 = AtomicU32::new(0);
/// The enable has been low for at least `QUIET_US`.
static SETTLED: AtomicBool = AtomicBool::new(true);
/// The pins are outputs.
static READY: AtomicBool = AtomicBool::new(false);
/// PWM0 reads its single compare value from here by DMA.
static DUTY: AtomicU16 = AtomicU16::new(0);
static POKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static NOTES: Channel<CriticalSectionRawMutex, Note, 8> = Channel::new();

pub enum Note {
    Link(Link),
    Key(Key),
    Battery(Option<u16>),
    Peer(bool),
}
/// False when the queue is full. A sender that must not lose a note retries.
pub fn tell(note: Note) -> bool {
    NOTES.try_send(note).is_ok()
}
pub fn lit() -> bool {
    LIT.load(SeqCst)
}
/// Power task only. Forbid or allow the lamp and report whether it is dark.
/// The lamp task sets `LIT` before it reads `HELD`, this side the reverse,
/// so the optics never start while the boost converter is enabled.
pub fn hold(on: bool) -> bool {
    if HELD.swap(on, SeqCst) != on {
        POKE.signal(())
    }
    !LIT.load(SeqCst)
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

/// Both outputs inactive and PWM0 released. Safe from any context.
fn quench(hw: &Hardware) {
    set(hw.enable, !hw.enable_high);
    // The pin falls back to its GPIO latch, which is always inactive.
    PWM0.enable().write(|w| w.set_enable(false));
    PWM0.psel().out(0).write(|w| w.0 = u32::MAX);
    set(hw.pwm, !hw.pwm_high)
}
/// Before System OFF, in the panic handlers and on an overrun. System OFF
/// keeps GPIO outputs, so the pins are driven inactive, not left to float.
pub fn kill() {
    DEAD.store(true, SeqCst);
    if READY.load(Acquire) {
        quench(&LAMP)
    }
    mark(false);
    LIT.store(false, SeqCst)
}
fn fell() {
    SETTLED.store(false, Release);
    FELL.store(now(), Release)
}
/// Power task and bench loop. Independent check of the lamp task's cap.
pub fn watch() {
    let since = SINCE.load(Acquire);
    if since != 0 && now().wrapping_sub(since) > (MAX_ON_MS as u32 + 500) * 1000 {
        kill();
        SINCE.store(0, Release);
        fell();
        OMNIS_LIGHT.store(4, Release)
    }
    // Retire the timestamp before the 32-bit clock can wrap past it.
    if since == 0 && now().wrapping_sub(FELL.load(Acquire)) >= 2 * QUIET_US {
        SETTLED.store(true, Release)
    }
}
/// Power task, before the stop check of the optical supply samples the
/// rail. Drives the enable low if it is high and returns the microseconds
/// since it fell, less one RTC tick. The power task holds the lamp dark
/// while the optics are powered, so the enable is normally long low.
pub fn dark_for() -> u32 {
    if SINCE.load(Acquire) != 0 {
        if READY.load(Acquire) {
            quench(&LAMP)
        }
        SINCE.store(0, Release);
        fell();
        return 0;
    }
    if SETTLED.load(Acquire) {
        return u32::MAX;
    }
    now().wrapping_sub(FELL.load(Acquire)).saturating_sub(31)
}

pub struct Lamp {
    hw: &'static Hardware,
    on: bool,
    _pwm: Peri<'static, peripherals::PWM0>,
}
impl Lamp {
    /// Call once per boot, before any path into System OFF. Returns the
    /// reset reason and whether the last run ended with the lamp on.
    ///
    /// The PWM pin doubles as SWO. `Board::new` has switched TRACECONFIG
    /// back to GPIO and checked it, hence the board argument.
    pub fn new(_: &Board, pwm: Peri<'static, peripherals::PWM0>) -> (Self, Reset, bool) {
        let hw = &LAMP;
        let reason = POWER.resetreas().read().0;
        POWER.resetreas().write(|w| w.0 = reason);
        let lit = NOTE.each_ref().map(|cell| cell.load(Acquire)) == LIT_NOTE;
        mark(false);
        for (pin, active) in [(hw.enable, hw.enable_high), (hw.pwm, hw.pwm_high)] {
            set(pin, !active);
            mode(pin, PIN_CNF)
        }
        READY.store(true, Release);
        let lamp = Self {
            hw,
            on: false,
            _pwm: pwm,
        };
        (lamp, Reset::from_reason(reason), lit)
    }
    fn word(&self, ticks: u16) -> u16 {
        // Bit 15 set: high while the counter is below the value.
        if self.hw.pwm_high {
            0x8000 | ticks
        } else {
            ticks
        }
    }
    /// False when the frame asked for light and the lamp had to stay dark.
    pub fn show(&mut self, frame: Frame) -> bool {
        self.set(frame.power, self.hw.cue_ticks(frame.level))
    }
    /// Boost enable and the raw PWM compare value. The bench sets a duty.
    pub fn set(&mut self, power: bool, ticks: u16) -> bool {
        if !power || DEAD.load(SeqCst) {
            self.dark();
            return !power;
        }
        if !self.on {
            // The input capacitor of the boost circuit is still charging.
            if Instant::now().as_millis() < CHARGE_MS {
                return false;
            }
            LIT.store(true, SeqCst);
            if HELD.load(SeqCst) || !self.kindle() {
                LIT.store(false, SeqCst);
                return false;
            }
            self.on = true
        }
        // The static value is reloaded at the next period boundary.
        DUTY.store(self.word(ticks), Release);
        PWM0.tasks_dma().seq(0).start().write_value(1);
        true
    }
    fn kindle(&mut self) -> bool {
        let hw = self.hw;
        // PWM0 gets the LED switch pin only. The enable is never routed to it.
        let r = PWM0;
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
        DUTY.store(self.word(0), Release);
        r.tasks_dma().seq(0).start().write_value(1);
        // `kill` may preempt this task. Never enable after it has run.
        let enabled = cortex_m::interrupt::free(|_| {
            if DEAD.load(SeqCst) {
                return false;
            }
            mark(true);
            SINCE.store(now() | 1, Release);
            set(hw.enable, hw.enable_high);
            true
        });
        if !enabled {
            quench(hw)
        }
        enabled
    }
    fn dark(&mut self) {
        if self.on {
            self.on = false;
            // `SINCE` clears last: until then `dark_for` treats the lamp
            // as lit and starts the wait itself.
            quench(self.hw);
            fell();
            SINCE.store(0, Release);
            mark(false);
            LIT.store(false, SeqCst)
        }
    }
}

#[embassy_executor::task]
pub async fn run(right: bool, mut lamp: Lamp, boot: Boot) {
    let mut light = Light::new(right, &LAMP, boot);
    let mut inbox = None;
    loop {
        let ms = Instant::now().as_millis();
        light.usb(POWER.usbregstatus().read().vbusdetect());
        light.hold(HELD.load(SeqCst));
        if DEAD.load(SeqCst) {
            light.shutdown()
        }
        while let Some(note) = inbox.take().or_else(|| NOTES.try_receive().ok()) {
            match note {
                Note::Link(link) => light.link(link, ms),
                Note::Key(key) => light.pressed(key, ms),
                Note::Battery(mv) => light.battery(mv),
                Note::Peer(low) => light.peer_battery(low),
            }
        }
        let mut frame = light.poll(ms);
        if !lamp.show(frame) {
            // Refused: the power task took the hold after the check above.
            light.hold(true);
            frame = light.poll(ms);
            lamp.show(frame);
        }
        if !DEAD.load(SeqCst) {
            let state = if frame.power {
                1
            } else if HELD.load(SeqCst) {
                2
            } else {
                3 * u32::from(light.locked())
            };
            OMNIS_LIGHT.store(state, Release)
        }
        let sleep = Timer::after_millis(frame.wake.unwrap_or(60_000).max(1));
        if let Either3::Second(note) = select3(sleep, NOTES.receive(), POKE.wait()).await {
            inbox = Some(note)
        }
    }
}
