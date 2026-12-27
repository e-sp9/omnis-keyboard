//! The key matrix. The normal image and the bench read it the same way.
use crate::pins::{ROW_SETTLE_US, Side};

/// Bit of a crossing in the key words, the same on both sides.
pub const fn index(row: usize, col: usize) -> usize {
    row * 6 + col
}
pub trait Pins {
    /// Make this column an output that is low.
    fn column(&mut self, pin: u8);
    /// Make this row an input. Its pull-down is on the board.
    fn row(&mut self, pin: u8);
    fn set(&mut self, pin: u8, high: bool);
    fn get(&mut self, pin: u8) -> bool;
    fn wait(&mut self, us: u32);
    fn now(&self) -> u32;
}
/// All columns low and all rows readable.
pub fn prepare(pins: &mut impl Pins, side: &Side) {
    for &c in side.cols {
        pins.column(c)
    }
    for r in side.rows {
        pins.row(r)
    }
}
/// The rows that this column reaches. It is low again on return.
pub fn read(pins: &mut impl Pins, rows: [u8; 4], col: u8) -> [bool; 4] {
    pins.set(col, true);
    pins.wait(ROW_SETTLE_US);
    let sample = rows.map(|r| pins.get(r));
    pins.set(col, false);
    sample
}

pub const DEBOUNCE_US: u32 = 5000;
#[derive(Default)]
pub struct Debounce {
    /// As last read.
    pub raw: u32,
    /// Unchanged for `DEBOUNCE_US`.
    pub stable: u32,
    changes: [u32; 24],
}
impl Debounce {
    /// True if this reading changes `stable`.
    pub fn update(&mut self, i: usize, pressed: bool, now: impl Fn() -> u32) -> bool {
        let bit = 1 << i;
        if (self.raw & bit != 0) != pressed {
            self.raw ^= bit;
            self.changes[i] = now()
        }
        let settled = (self.stable & bit != 0) != pressed
            && now().wrapping_sub(self.changes[i]) >= DEBOUNCE_US;
        if settled {
            self.stable ^= bit
        }
        settled
    }
}

/// What the bench reports of a check.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Found {
    pub raw: u32,
    pub stable: u32,
    /// Every key that has been stable since the start.
    pub seen: u32,
    /// Complete scans since the start.
    pub scans: u32,
}
/// The bench's check of all keys. No pin of the matrix is touched before the
/// first start. Unlike the normal image it also reports the crossings without
/// a switch, which only a fault can close.
pub struct Check {
    side: &'static Side,
    keys: Debounce,
    found: Found,
    on: bool,
}
impl Check {
    pub fn new(side: &'static Side) -> Self {
        Self {
            side,
            keys: Debounce::default(),
            found: Found::default(),
            on: false,
        }
    }
    pub fn on(&self) -> bool {
        self.on
    }
    /// Forget the last check and begin another.
    pub fn start(&mut self, pins: &mut impl Pins) -> Found {
        prepare(pins, self.side);
        self.keys = Debounce::default();
        self.found = Found::default();
        self.on = true;
        self.found
    }
    /// All columns are low on return, and stay so.
    pub fn stop(&mut self, pins: &mut impl Pins) {
        if core::mem::take(&mut self.on) {
            for &c in self.side.cols {
                pins.set(c, false)
            }
        }
    }
    /// One scan. `safe` is asked before each column goes high. Once it says
    /// no, the check is over and the scan gives no result.
    pub fn scan(&mut self, pins: &mut impl Pins, safe: impl Fn() -> bool) -> Option<Found> {
        for (col, &c) in self.side.cols.iter().enumerate() {
            if !self.on || !safe() {
                self.stop(pins);
                return None;
            }
            for (row, pressed) in read(pins, self.side.rows, c).into_iter().enumerate() {
                self.keys.update(index(row, col), pressed, || pins.now());
            }
        }
        self.found = Found {
            raw: self.keys.raw,
            stable: self.keys.stable,
            seen: self.found.seen | self.keys.stable,
            scans: self.found.scans.wrapping_add(1),
        };
        Some(self.found)
    }
}
