//! The whole flash, and the power task that has the last word on it.
use omnis_core::{
    journal::{ERASE_STEPS, Flash},
    power::{FLASH_USB_MV, Reading, Source, Supply},
};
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
    /// What feeds the keyboard, and whether it has a sealed calibration.
    pub static FEED: Cell<Feed> = const { Cell::new(Feed::Cell(3000)) };
    pub static SEALED: Cell<bool> = const { Cell::new(true) };
    /// So many pulses until the supply sags to where nothing is allowed.
    pub static SAG: Cell<Option<u32>> = const { Cell::new(None) };
    /// Sectors of which a bit stays as it is, by the address of its word.
    pub static STUCK: RefCell<Vec<usize>> = const { RefCell::new(Vec::new()) };
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Feed {
    /// The cell, and VSYS in millivolts.
    Cell(u16),
    Usb,
}
/// What the checks of the device say to that.
pub fn allowed() -> bool {
    let usb = FEED.get() == Feed::Usb;
    let supply = Supply {
        usb,
        ready: usb,
        low: false,
        suspended: false,
        transition: false,
        attached: usb,
    };
    let (source, sys, bus) = match FEED.get() {
        Feed::Cell(mv) => (Source::Unknown, mv, 0),
        Feed::Usb => (Source::Qualified, FLASH_USB_MV, 5000),
    };
    supply.store_ok(source, Reading::mv(sys), Reading::mv(bus), SEALED.get())
}
/// As on the device, nobody reads below the calibration.
pub fn read_word(addr: usize) -> u32 {
    assert!((CALIBRATION..END).contains(&addr) && addr.is_multiple_of(4));
    FLASH.with_borrow(|f| f[addr / 4])
}
/// Refuses now and then, as with the radio in the way, and always when the
/// supply does not allow it.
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
    /// 2 ms of an erase. Until the last one the words have any value, but the
    /// ones after the first record already look blank.
    pub fn partial(&mut self, addr: usize) -> bool {
        let done = self.may();
        if done {
            self.pulses = (self.pulses + 1) % ERASE_STEPS;
            FLASH.with_borrow_mut(|f| {
                for (i, word) in (0..).zip(&mut f[addr / 4..][..1024]) {
                    let value = if self.pulses == 0 || i >= 256 {
                        u32::MAX
                    } else {
                        i * 77
                    };
                    *word |= value
                }
                for &at in STUCK.with_borrow(Vec::clone).iter() {
                    f[at / 4] &= !1
                }
            });
            if self.pulses == 0 {
                COUNT.set((COUNT.get().0, COUNT.get().1 + 1))
            }
            if let Some(left) = SAG.get() {
                SAG.set(left.checked_sub(1));
                if left == 0 {
                    // The next erase starts from its first pulse.
                    self.pulses = 0;
                    FEED.set(Feed::Cell(2000))
                }
            }
        }
        done
    }
}
impl Flash for Board {
    fn permit(&mut self, _erase: bool) -> bool {
        self.turn += 1;
        self.granted = allowed() && !self.turn.is_multiple_of(5);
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
