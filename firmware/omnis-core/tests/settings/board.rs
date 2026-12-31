//! The whole flash, and the power task that has the last word on it.
use omnis_core::journal::{ERASE_STEPS, Flash};
use std::cell::{Cell, RefCell};

pub const CALIBRATION: usize = 0xed000;
pub const SETTINGS: usize = 0xee000;
pub const LOG: usize = 0xfe000;
pub const END: usize = 0x100000;
/// What is in every word outside of the partition.
pub const OTHERS: u32 = 0x4144_4304;
thread_local! {
    pub static FLASH: RefCell<Vec<u32>> = RefCell::new(
        (0..END).step_by(4).map(|at| {
            if (SETTINGS..LOG).contains(&at) { u32::MAX } else { OTHERS }
        }).collect(),
    );
    /// Words written and sectors erased.
    pub static COUNT: Cell<(u32, u32)> = const { Cell::new((0, 0)) };
}
/// As on the device, nobody reads below the calibration.
pub fn read_word(addr: usize) -> u32 {
    assert!((CALIBRATION..END).contains(&addr) && addr.is_multiple_of(4));
    FLASH.with_borrow(|f| f[addr / 4])
}
/// Refuses now and then, as with the radio or a sagging supply in the way.
#[derive(Default)]
pub struct Board {
    turn: u32,
    granted: bool,
    pulses: usize,
}
impl Board {
    fn may(&mut self) -> bool {
        self.turn += 1;
        std::mem::take(&mut self.granted) && !self.turn.is_multiple_of(7)
    }
    pub fn program_at(&mut self, addr: usize, value: u32) -> bool {
        let done = self.may();
        if done {
            FLASH.with_borrow_mut(|f| f[addr / 4] &= value);
            COUNT.set((COUNT.get().0 + 1, COUNT.get().1))
        }
        done
    }
    /// 2 ms of an erase. Until the last one the words have any value.
    pub fn partial(&mut self, addr: usize) -> bool {
        let done = self.may();
        if done {
            self.pulses = (self.pulses + 1) % ERASE_STEPS;
            FLASH.with_borrow_mut(|f| {
                for (i, word) in (0..).zip(&mut f[addr / 4..][..1024]) {
                    let value = if self.pulses == 0 { u32::MAX } else { i * 77 };
                    *word |= value
                }
            });
            if self.pulses == 0 {
                COUNT.set((COUNT.get().0, COUNT.get().1 + 1))
            }
        }
        done
    }
}
impl Flash for Board {
    fn permit(&mut self, _erase: bool) -> bool {
        self.turn += 1;
        self.granted = !self.turn.is_multiple_of(5);
        self.granted
    }
    fn word(&self, _: usize) -> u32 {
        unreachable!()
    }
    fn program(&mut self, _: usize, _: u32) -> bool {
        unreachable!()
    }
    fn erase_2ms(&mut self, _: usize) -> bool {
        unreachable!()
    }
}
