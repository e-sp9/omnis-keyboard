//! The lamp, with the device's sequencer and permit but without its pins.
use crate::board::{BENCH, Bench, supply};
use embassy_time::Instant;
use omnis_core::light::{Dark, Permit, Sequencer, Step, dark_elapsed};
use std::cell::Cell;

thread_local! {
    static LIT: Cell<bool> = const { Cell::new(false) };
    static FELL: Cell<u64> = const { Cell::new(0) };
    static CUTS: Cell<u32> = const { Cell::new(0) };
}
fn micros() -> u64 {
    Instant::now().as_micros()
}
pub fn lit() -> bool {
    LIT.get()
}
pub fn generation() -> u32 {
    CUTS.get()
}
pub fn cut() {
    if LIT.replace(false) {
        FELL.set(micros())
    }
    CUTS.set(CUTS.get() + 1)
}
pub fn dark_for() -> Option<Dark> {
    (!lit()).then(|| Dark {
        us: dark_elapsed(micros(), FELL.get()),
        rises: 0,
    })
}
pub fn guard(_on: bool) {}
pub fn optics(_on: bool) {}
pub fn watch() {}

pub struct Lamp {
    seq: Sequencer,
    cuts: u32,
}
impl Lamp {
    /// The pins are low from now on.
    pub fn new() -> Self {
        FELL.set(micros());
        Self {
            seq: Sequencer::new(micros()),
            cuts: generation(),
        }
    }
    pub fn lit(&self) -> bool {
        self.seq.lit()
    }
    pub fn drive(&mut self, cycles: u16) -> Step {
        let cut = self.cuts != generation() && self.seq.lit();
        self.cuts = generation();
        if cut {
            self.seq.cut(FELL.get())
        }
        let supply = supply();
        let permit = Permit {
            bench: true,
            usb: supply.usb,
            low: supply.low,
            // The lamp goes by the latches themselves, on either hand.
            transition: BENCH.with(|b| b.detected.get() || b.removed.get()),
            supply_gen: generation(),
            ..Permit::default()
        };
        let allowed = !cut && permit.allows(micros());
        self.seq.drive(micros(), cycles, allowed, |n| {
            if n > 0 {
                BENCH.with(Bench::may_light)
            }
            if LIT.replace(n > 0) && n == 0 {
                FELL.set(micros())
            }
            (true, micros())
        })
    }
}
