//! nRF GPIO numbers, encoded as 32 * port + bit. USB and SWD use dedicated pads.
pub const fn pin(port: u8, bit: u8) -> u8 {
    port * 32 + bit
}
pub const R0: u8 = pin(0, 13);
pub const R1: u8 = pin(0, 14);
pub const R2: u8 = pin(0, 15);
pub const R3: u8 = pin(0, 16);
pub const C0_IO: u8 = pin(0, 24);
pub const C1_IO: u8 = pin(0, 25);
pub const C2_IO: u8 = pin(0, 11);
pub const C3_IO: u8 = pin(1, 9);
pub const C4_IO: u8 = pin(1, 8);
pub const C5_IO: u8 = pin(0, 12);
pub const ROWS: [u8; 4] = [R0, R1, R2, R3];
pub const COLS: [u8; 6] = [C0_IO, C1_IO, C2_IO, C3_IO, C4_IO, C5_IO];
pub const RESET_N: u8 = pin(0, 18);
pub const VBAT_SENSE: u8 = pin(0, 4);
pub const VBUS_MON: u8 = pin(0, 5);
pub const SENS_MON: u8 = pin(0, 3);
pub const ADC_EN: u8 = pin(0, 6);
/// Right only. The left board leaves P0.27 open.
pub const PF_N: u8 = pin(0, 27);
/// Open on both boards.
pub const SPARE: u8 = pin(0, 26);
/// Pins with nothing attached: P0.26 on both sides, P0.27 on the left.
/// They stay inputs with the buffer disconnected and no pull, PIN_CNF = 2,
/// as the board's final pin assignment specifies for all three. This draws
/// no current and raises no event. IN does not read such a pin, so no
/// code may take a level from it: the left's PF_N counts as high.
pub const fn open(right: bool) -> &'static [u8] {
    if right { &[SPARE] } else { &[SPARE, PF_N] }
}
/// PIN_CNF for an open pin: input, buffer disconnected, no pull.
pub const DISCONNECTED: u32 = 2;
pub const ENC_A: u8 = pin(0, 23);
pub const ENC_B: u8 = pin(0, 21);
pub const ENC_PU_A: u8 = pin(0, 20);
pub const ENC_PU_B: u8 = pin(0, 22);
pub const SCLK_MCU: u8 = pin(0, 23);
pub const SDIO_MCU: u8 = pin(0, 21);
pub const NCS_MCU: u8 = pin(0, 22);
pub const MOTION_MCU: u8 = pin(0, 20);
pub const SENS_EN: u8 = pin(0, 17);
pub const SDIO_DIR: u8 = pin(0, 19);

/// SAADC channel indices (the PSELP encoding is one higher).
pub const VBAT_AIN: u8 = 2;
pub const VBUS_AIN: u8 = 3;
pub const SENS_AIN: u8 = 1;
/// GPIOTE CONFIG[1]: PF_N edges in both directions on the right. Off on
/// the left, so the open pin can never raise an event.
pub const fn pf_event(right: bool) -> u32 {
    if right {
        1 | (PF_N as u32) << 8 | 3 << 16
    } else {
        0
    }
}

pub const LEFT: [[&str; 6]; 4] = [
    ["c0r0", "c1r0", "c2r0", "c3r0", "c4r0", ""],
    ["c0r1", "c1r1", "c2r1", "c3r1", "c4r1", ""],
    ["c0r2", "c1r2", "c2r2", "c3r2", "c4r2", ""],
    ["click1", "click2", "voice", "thumb2", "space", "thumb3"],
];
pub const RIGHT: [[&str; 5]; 4] = [
    ["c0r0", "c1r0", "c2r0", "c3r0", "c4r0"],
    ["c0r1", "c1r1", "c2r1", "c3r1", "c4r1"],
    ["c0r2", "c1r2", "c2r2", "c3r2", "c4r2"],
    ["", "", "thumb3", "thumb2", "enter"],
];

/// Dense index in typing order. The board origin is at the pinky, front row.
pub fn position(right: bool, row: u8, col: u8) -> Option<u8> {
    let name = if right {
        *RIGHT.get(row as usize)?.get(col as usize)?
    } else {
        *LEFT.get(row as usize)?.get(col as usize)?
    };
    if name.is_empty() {
        return None;
    }
    if row < 3 {
        return Some((2 - row) * 10 + if right { 9 - col } else { col });
    }
    Some(if right { 36 + col - 2 } else { 30 + col })
}
