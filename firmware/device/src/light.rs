//! Lamp outputs and the task that feeds `omnis_core::light`. The LED switch
//! is driven by PWM0 alone: no interrupt, PPI, GPIOTE, EGU or timer. The
//! boost enable is a plain GPIO. Both pins are inactive outside a cue.
use crate::board::{self, drive, now, set};
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU32, Ordering::*};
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
    Boot, Frame, Hardware, Key, LIT_NOTE, Light, Link, MAX_ON_MS, Reset, duty, hardware,
};

/// 0 dark, 1 lit, 2 held by the power task, 3 kept dark after a brownout
/// with the lamp on, 4 flash holds the other hand's records, 5 overrun.
#[unsafe(no_mangle)]
pub static OMNIS_LIGHT: AtomicU32 = AtomicU32::new(0);
/// The boost converter is enabled, or the lamp task is about to enable it.
static LIT: AtomicBool = AtomicBool::new(false);
static HELD: AtomicBool = AtomicBool::new(false);
static DEAD: AtomicBool = AtomicBool::new(false);
/// RTC microseconds with bit 0 set while enabled, zero while dark.
static SINCE: AtomicU32 = AtomicU32::new(0);
/// 0 until the pins are outputs, then 1 for the left hand and 2 for the right.
static SIDE: AtomicU8 = AtomicU8::new(0);
/// PWM0 reads its single compare value from here by DMA.
static DUTY: AtomicU16 = AtomicU16::new(0);
static POKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static NOTES: Channel<CriticalSectionRawMutex, Note, 8> = Channel::new();

pub enum Note {
    Link(Link),
    Key(Key),
    Battery(Option<u16>, bool),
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

// Not initialized at start-up, so a brownout that keeps RAM alive leaves the
// previous run's note in place.
#[unsafe(link_section = ".uninit.omnis_light")]
static mut NOTE: core::mem::MaybeUninit<[u32; 2]> = core::mem::MaybeUninit::uninit();
fn mark(lit: bool) {
    let words = if lit { LIT_NOTE } else { [0; 2] };
    // Plain words with a fixed address, read and written whole.
    unsafe { (&raw mut NOTE).cast::<[u32; 2]>().write_volatile(words) }
}

/// Both outputs inactive and PWM0 released. Safe from any context.
fn quench(hw: &Hardware) {
    set(hw.enable, !hw.enable_high);
    if let Some(pin) = hw.pwm {
        // The pin falls back to its GPIO latch, which is always inactive.
        PWM0.enable().write(|w| w.set_enable(false));
        PWM0.psel().out(0).write(|w| w.0 = u32::MAX);
        set(pin, !hw.pwm_high)
    }
}
/// Before System OFF, in the panic handlers and on an overrun. System OFF
/// keeps GPIO outputs, so the pins are driven inactive, not left to float.
pub fn kill() {
    DEAD.store(true, SeqCst);
    match SIDE.load(Acquire) {
        0 => (),
        side => quench(hardware(side == 2)),
    }
    mark(false);
    LIT.store(false, SeqCst)
}
/// Power task and bench loop. Independent check of the lamp task's cap.
pub fn watch() {
    let since = SINCE.load(Acquire);
    if since != 0 && now().wrapping_sub(since) > (MAX_ON_MS as u32 + 500) * 1000 {
        kill();
        SINCE.store(0, Release);
        OMNIS_LIGHT.store(5, Release)
    }
}

pub struct Lamp {
    hw: &'static Hardware,
    on: bool,
    _pwm: Peri<'static, peripherals::PWM0>,
}
impl Lamp {
    /// Call once per boot, before any path into System OFF. Returns the
    /// reset reason and whether the last run ended with the lamp on.
    pub fn new(right: bool, pwm: Peri<'static, peripherals::PWM0>) -> (Self, Reset, bool) {
        let hw = hardware(right);
        let reason = POWER.resetreas().read().0;
        POWER.resetreas().write(|w| w.0 = reason);
        let lit = unsafe { (&raw const NOTE).cast::<[u32; 2]>().read_volatile() } == LIT_NOTE;
        mark(false);
        if board::foreign(right) {
            // The left lamp pins are the optical supply pins of a right
            // board. Leave them alone when the flash says "other hand".
            DEAD.store(true, SeqCst);
            OMNIS_LIGHT.store(4, Release)
        } else {
            drive(hw.enable, !hw.enable_high, false);
            if let Some(pin) = hw.pwm {
                drive(pin, !hw.pwm_high, false)
            }
            SIDE.store(1 + u8::from(right), Release)
        }
        let lamp = Self {
            hw,
            on: false,
            _pwm: pwm,
        };
        (lamp, Reset::from_reason(reason), lit)
    }
    fn word(&self, level: u16) -> u16 {
        // Bit 15 set: high while the counter is below the value.
        let ticks = duty(level, self.hw.top);
        if self.hw.pwm_high {
            0x8000 | ticks
        } else {
            ticks
        }
    }
    /// False when the frame asked for light and the lamp had to stay dark.
    pub fn show(&mut self, frame: Frame) -> bool {
        if !frame.power || DEAD.load(SeqCst) {
            self.dark();
            return !frame.power;
        }
        if !self.on {
            LIT.store(true, SeqCst);
            if HELD.load(SeqCst) || !self.kindle() {
                LIT.store(false, SeqCst);
                return false;
            }
            self.on = true
        }
        if self.hw.pwm.is_some() {
            // The static value is reloaded at the next period boundary.
            DUTY.store(self.word(frame.level), Release);
            PWM0.tasks_dma().seq(0).start().write_value(1)
        }
        true
    }
    fn kindle(&mut self) -> bool {
        let hw = self.hw;
        if let Some(pin) = hw.pwm {
            let r = PWM0;
            r.psel().out(0).write(|w| w.0 = u32::from(pin));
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
            r.tasks_dma().seq(0).start().write_value(1)
        }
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
            quench(self.hw);
            SINCE.store(0, Release);
            mark(false);
            LIT.store(false, SeqCst)
        }
    }
}

#[embassy_executor::task]
pub async fn run(right: bool, mut lamp: Lamp, boot: Boot) {
    let mut light = Light::new(right, hardware(right), boot);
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
                Note::Battery(mv, low) => light.battery(mv, low),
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
