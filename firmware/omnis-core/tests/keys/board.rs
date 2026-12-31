//! The left half's pins, with a hand on the keys.
use core::{
    cell::RefCell,
    sync::atomic::{AtomicBool, AtomicU32, Ordering::Relaxed},
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use omnis_core::{
    matrix::Pins,
    pins::{ENC_A, ENC_B, LEFT_PINS, position},
};

pub static ACTIVITY: AtomicBool = AtomicBool::new(false);
pub static ROW_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
pub static KEYS_DOWN: AtomicBool = AtomicBool::new(false);
pub static STOP: AtomicBool = AtomicBool::new(false);
pub static UNLOCK: AtomicBool = AtomicBool::new(false);
pub static LAST_INPUT: AtomicU32 = AtomicU32::new(0);
thread_local! {
    /// Closed switches by row and column, and the column that is driven.
    static HELD: RefCell<([[bool; 6]; 4], Option<usize>)> =
        const { RefCell::new(([[false; 6]; 4], None)) };
}
fn row(pin: u8) -> Option<usize> {
    LEFT_PINS.rows.iter().position(|&r| r == pin)
}
fn col(pin: u8) -> Option<usize> {
    LEFT_PINS.cols.iter().position(|&c| c == pin)
}

/// False if this key is not on the left.
pub fn press(k: u8, down: bool) -> bool {
    let find = |&(r, c): &(u8, u8)| position(false, r, c) == Some(k);
    let mut crossings = (0..4).flat_map(|r| (0..6).map(move |c| (r, c)));
    let Some((r, c)) = crossings.find(find) else {
        return false;
    };
    HELD.with_borrow_mut(|h| h.0[usize::from(r)][usize::from(c)] = down);
    true
}
/// The switch between these two pins, whatever key it is.
pub fn switch(row_pin: u8, col_pin: u8, closed: bool) {
    let (r, c) = (row(row_pin).unwrap(), col(col_pin).unwrap());
    HELD.with_borrow_mut(|h| h.0[r][c] = closed)
}
/// The PC sleeps.
pub static ASLEEP: AtomicBool = AtomicBool::new(false);
pub fn scanning_paused() -> bool {
    ASLEEP.load(Relaxed)
}
pub fn arm_rows() {}
pub fn disarm_rows() {}
pub fn wait(_us: u32) {}
pub fn mode(_pin: u8, _cnf: u32) {}
pub fn drive(pin: u8, on: bool, _strong: bool) {
    set(pin, on)
}
pub fn set(pin: u8, on: bool) {
    if let Some(c) = col(pin) {
        HELD.with_borrow_mut(|h| h.1 = on.then_some(c))
    }
}
pub fn get(pin: u8) -> bool {
    let Some(r) = row(pin) else {
        // The drum rests between two notches.
        return [ENC_A, ENC_B].contains(&pin);
    };
    HELD.with_borrow(|(closed, driven)| driven.is_some_and(|c| closed[r][c]))
}
pub struct Matrix;
impl Pins for Matrix {
    fn column(&mut self, pin: u8) {
        set(pin, false)
    }
    fn row(&mut self, _pin: u8) {}
    fn set(&mut self, pin: u8, high: bool) {
        set(pin, high)
    }
    fn get(&mut self, pin: u8) -> bool {
        get(pin)
    }
    fn wait(&mut self, _us: u32) {}
    fn now(&self) -> u32 {
        now()
    }
}
pub fn now() -> u32 {
    embassy_time::Instant::now().as_micros() as u32
}
