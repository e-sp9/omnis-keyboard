//! nRF GPIO numbers, encoded as 32 * port + bit. USB and SWD use dedicated
//! pads. The two boards route the matrix and the lamp differently, so every
//! pin that differs is looked up by side. A pin that is not listed here is
//! not connected. It keeps its reset state, an input with the buffer off.
use crate::input::{ALT, MACRO, PRIMARY};

pub const fn pin(port: u8, bit: u8) -> u8 {
    port * 32 + bit
}
/// What one board connects apart from the pins both sides share.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Side {
    pub rows: [u8; 4],
    pub cols: &'static [u8],
    /// Drives the charge pump of the status lamp.
    pub led_pump: u8,
}
pub const LEFT_PINS: Side = Side {
    rows: [pin(0, 13), pin(0, 25), pin(0, 27), pin(0, 22)],
    cols: &[
        pin(0, 26),
        pin(0, 7),
        pin(0, 11),
        pin(0, 14),
        pin(0, 15),
        pin(0, 20),
    ],
    led_pump: pin(0, 23),
};
pub const RIGHT_PINS: Side = Side {
    rows: [pin(0, 19), pin(0, 11), pin(0, 15), pin(0, 26)],
    cols: &[pin(0, 14), pin(0, 13), pin(0, 16), pin(0, 7), pin(0, 22)],
    led_pump: pin(0, 25),
};
pub const fn side(right: bool) -> &'static Side {
    if right { &RIGHT_PINS } else { &LEFT_PINS }
}
/// From a column going high to reading the rows. The rows have pull-downs
/// only, so a row left high by the previous column needs this long to fall
/// to 0.3 × VDD. The slowest is row 3 of the left with its corner board:
/// about 10.9 µs, and 15.9 µs with all four corner keys held.
pub const ROW_SETTLE_US: u32 = 22;

/// Both sides. The lamp's supply side, see `light::Pump`.
pub const LED_ON: u8 = pin(0, 24);
pub const RESET_N: u8 = pin(0, 18);
pub const VBAT_SENSE: u8 = pin(0, 4);
pub const VBUS_MON: u8 = pin(0, 5);

/// Left only.
pub const ENC_A: u8 = pin(0, 19);
pub const ENC_B: u8 = pin(0, 21);
pub const ENC_PU_A: u8 = pin(0, 17);
pub const ENC_PU_B: u8 = pin(0, 16);

/// Right only. `V18_EN` turns on the logic supply of the optics and
/// `SENS_EN` the switch to the sensor. The module allows these two and
/// `SENS_MON` below 10 kHz at standard drive only.
pub const SENS_EN: u8 = pin(0, 2);
pub const V18_EN: u8 = pin(0, 30);
pub const SENS_MON: u8 = pin(0, 3);
pub const NCS_MCU: u8 = pin(0, 17);
pub const SCLK_MCU: u8 = pin(0, 21);
pub const SDIO_MCU: u8 = pin(0, 20);
pub const SDIO_DIR: u8 = pin(0, 23);
pub const MOTION_MCU: u8 = pin(0, 27);

/// SAADC channel indices (the PSELP encoding is one higher).
pub const VBAT_AIN: u8 = 2;
pub const VBUS_AIN: u8 = 3;
pub const SENS_AIN: u8 = 1;

/// GPIOTE CONFIG for an output driven by tasks alone, initially low. While
/// the channel is on, the pin ignores the GPIO latch, which stays low. When
/// the channel is turned off or the chip resets, the pin is low again.
pub const fn task_output(pin: u8) -> u32 {
    3 | (pin as u32) << 8
}

pub const LEFT: [[&str; 6]; 4] = [
    ["c0r0", "c1r0", "c2r0", "c3r0", "c4r0", "thumb3"],
    ["c0r1", "c1r1", "c2r1", "c3r1", "c4r1", ""],
    ["c0r2", "c1r2", "c2r2", "c3r2", "c4r2", ""],
    ["click1", "click2", "voice", "thumb2", "space", "macro"],
];
pub const RIGHT: [[&str; 5]; 4] = [
    ["c0r0", "c1r0", "c2r0", "c3r0", "c4r0"],
    ["c0r1", "c1r1", "c2r1", "c3r1", "c4r1"],
    ["c0r2", "c1r2", "c2r2", "c3r2", "c4r2"],
    ["", "", "thumb3", "thumb2", "enter"],
];

/// Dense index in typing order, with the macro key after all the others. The
/// board origin is at the pinky, front row.
pub fn position(right: bool, row: u8, col: u8) -> Option<u8> {
    let name = if right {
        *RIGHT.get(row as usize)?.get(col as usize)?
    } else {
        *LEFT.get(row as usize)?.get(col as usize)?
    };
    if name.is_empty() {
        return None;
    }
    Some(match (right, row, col) {
        // Row 3 has no crossing left for thumb3, so it is wired to row 0.
        (false, 0, 5) => PRIMARY,
        (false, 3, 5) => MACRO,
        (false, 3, _) => 30 + col,
        (true, 3, _) => ALT + col - 2,
        (false, ..) => (2 - row) * 10 + col,
        (true, ..) => (2 - row) * 10 + 9 - col,
    })
}
