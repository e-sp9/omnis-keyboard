//! The left half's pins, with a hand on the keys.
use core::{
    cell::RefCell,
    sync::atomic::{AtomicBool, AtomicU32},
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use omnis_core::pins::{ENC_A, ENC_B, LEFT_PINS, position};

pub static ACTIVITY: AtomicBool = AtomicBool::new(false);
pub static ROW_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
pub static KEYS_DOWN: AtomicBool = AtomicBool::new(false);
pub static STOP: AtomicBool = AtomicBool::new(false);
pub static UNLOCK: AtomicBool = AtomicBool::new(false);
pub static LAST_INPUT: AtomicU32 = AtomicU32::new(0);
thread_local! {
    /// Keys held down, and the column that is driven.
    static HELD: RefCell<([bool; 39], Option<u8>)> = const { RefCell::new(([false; 39], None)) };
}

/// False if this key is not on the left.
pub fn press(k: u8, down: bool) -> bool {
    let left = (0..4).any(|row| (0..6).any(|col| position(false, row, col) == Some(k)));
    if left {
        HELD.with_borrow_mut(|h| h.0[usize::from(k)] = down)
    }
    left
}
pub fn scanning_paused() -> bool {
    false
}
pub fn arm_rows() {}
pub fn disarm_rows() {}
pub fn wait(_us: u32) {}
pub fn mode(_pin: u8, _cnf: u32) {}
pub fn drive(pin: u8, on: bool, _strong: bool) {
    set(pin, on)
}
pub fn set(pin: u8, on: bool) {
    if let Some(col) = LEFT_PINS.cols.iter().position(|&c| c == pin) {
        HELD.with_borrow_mut(|h| h.1 = on.then_some(col as u8))
    }
}
pub fn get(pin: u8) -> bool {
    let Some(row) = LEFT_PINS.rows.iter().position(|&r| r == pin) else {
        // The drum rests between two notches.
        return [ENC_A, ENC_B].contains(&pin);
    };
    HELD.with_borrow(|(held, col)| {
        let key = col.and_then(|col| position(false, row as u8, col));
        key.is_some_and(|k| held[usize::from(k)])
    })
}
pub fn now() -> u32 {
    embassy_time::Instant::now().as_micros() as u32
}
