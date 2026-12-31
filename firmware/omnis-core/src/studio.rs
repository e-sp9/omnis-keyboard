//! What Omnis Studio asks and what the keyboard answers. There are two
//! interfaces, and a report has 32 bytes on both, whichever way it comes: the
//! part of Vial that Studio uses, as RMK 0.9.0 answers it, and the blocks that
//! Vial has no message for. The answer is the request with some bytes
//! replaced. One that makes no sense changes nothing and says so.
use crate::{
    config::{Block, Config, LAYERS, MACRO_BYTES, MACROS, SLOTS},
    input::KEYS,
    pins::position,
};

pub const REPORT: usize = 32;
pub type Report = [u8; REPORT];
const REFUSED: u8 = 0xff;

/// Vial's matrix has the columns of the left hand first, then the right ones.
const ROWS: usize = 4;
const COLS: usize = 12;
/// Data in one report of Vial, and in one of Omnis.
const PART: usize = 28;
const CHUNK: usize = 29;

/// Vial's settings of QMK that mean something here.
const BEHAVIORS: [u16; 6] = [0x02, 0x07, 0x16, 0x17, 0x1a, 0x1b];
/// Vial protocol 6, and the name of this keyboard.
const IDENTITY: [u8; 12] = *b"\x06\0\0\0Omnis40\0";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Channel {
    Vial,
    Omnis,
}
/// What the keyboard says about itself. It is not a setting.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Info {
    pub version: [u8; 3],
    /// The left hand hears the right one.
    pub right: bool,
    /// The question came over Bluetooth.
    pub wireless: bool,
    /// Left and right.
    pub millivolts: [u16; 2],
    /// `State` of the optics. 1: their stop is confirmed.
    pub optical: u8,
    pub profile: u8,
    pub profiles: [Slot; 3],
    /// Tells one keyboard from another. Studio reads the 18 bytes before it.
    pub id: [u8; 8],
}
/// One of the Bluetooth destinations.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Slot {
    #[default]
    Empty,
    Paired,
    Connected,
    Pairing,
}
const INFO: usize = 26;
impl Info {
    fn bytes(&self) -> [u8; INFO] {
        let mut out = [0; INFO];
        out[..4].copy_from_slice(&[1, LAYERS as u8, ROWS as u8, COLS as u8]);
        out[4..7].copy_from_slice(&self.version);
        // Byte 7 is the half of the flash in use. There is only one.
        out[8] = u8::from(self.right) | u8::from(self.wireless) << 1;
        for (to, mv) in out[9..13]
            .as_chunks_mut::<2>()
            .0
            .iter_mut()
            .zip(self.millivolts)
        {
            *to = mv.to_le_bytes()
        }
        out[13] = self.optical;
        out[14] = self.profile;
        for (to, slot) in out[15..18].iter_mut().zip(self.profiles) {
            *to = slot as u8
        }
        out[18..].copy_from_slice(&self.id);
        out
    }
}
/// What is not done by a change of the settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Order {
    Select(u8),
    Pair(u8),
    Clear(u8),
    /// Tell this side of the connection what is pressed, or stop it.
    Watch(bool),
}

/// Answer in place. The first part says whether the settings have changed.
pub fn answer(
    channel: Channel,
    config: &mut Config,
    info: &Info,
    r: &mut Report,
) -> (bool, Option<Order>) {
    match channel {
        Channel::Vial => (vial(config, r), None),
        Channel::Omnis => match omnis(config, info, r) {
            Some(done) => done,
            None => {
                r[0] = REFUSED;
                (false, None)
            }
        },
    }
}

fn be(r: &Report, at: usize) -> u16 {
    u16::from_be_bytes([r[at], r[at + 1]])
}
fn le(r: &Report, at: usize) -> u16 {
    u16::from_le_bytes([r[at], r[at + 1]])
}
/// The key at this place of Vial's matrix.
fn key(row: usize, col: usize) -> Option<usize> {
    let half = COLS / 2;
    let (row, column) = (u8::try_from(row).ok()?, u8::try_from(col % half).ok()?);
    let id = (col < COLS).then(|| position(col >= half, row, column))??;
    (usize::from(id) < KEYS).then_some(id.into())
}
/// Layer and key that a report names.
fn place(r: &Report) -> Option<(usize, usize)> {
    let layer = usize::from(r[1]);
    let id = key(r[2].into(), r[3].into())?;
    (layer < LAYERS).then_some((layer, id))
}
fn vial(config: &mut Config, r: &mut Report) -> bool {
    let (at, size) = (usize::from(be(r, 1)), usize::from(r[3]));
    match r[0] {
        // Version 9 of the protocol below Vial's.
        0x01 => r[1..3].copy_from_slice(&[0, 9]),
        0x04 => {
            let code = place(r).map_or(0, |(l, k)| config.key(l, k));
            r[4..6].copy_from_slice(&code.to_be_bytes())
        }
        0x05 => {
            let code = be(r, 4);
            return place(r).is_some_and(|(l, k)| config.set_key(l, k, code));
        }
        0x0c => r[1] = MACROS,
        0x0d => r[1..3].copy_from_slice(&(MACRO_BYTES as u16).to_be_bytes()),
        0x0e if size <= PART => {
            let macros = config.macros();
            for (i, to) in r[4..4 + size].iter_mut().enumerate() {
                *to = macros.get(at + i).copied().unwrap_or(0)
            }
        }
        0x0f if size <= PART && at + size <= MACRO_BYTES => {
            return config.set_macros(at, &r[4..4 + size]);
        }
        0x11 => r[1] = LAYERS as u8,
        0x12 if size <= PART => {
            for (i, to) in r[4..4 + size].iter_mut().enumerate() {
                let (place, low) = ((at + i) / 2, (at + i) % 2);
                let (layer, place) = (place / (ROWS * COLS), place % (ROWS * COLS));
                let code = key(place / COLS, place % COLS)
                    .filter(|_| layer < LAYERS)
                    .map_or(0, |k| config.key(layer, k));
                *to = code.to_be_bytes()[low]
            }
        }
        0xfe => return vial_only(config, r),
        _ => r[0] = REFUSED,
    }
    false
}
/// Numbers are little-endian from here on.
fn vial_only(config: &mut Config, r: &mut Report) -> bool {
    let id = le(r, 2);
    match r[1] {
        0x00 => r[..12].copy_from_slice(&IDENTITY),
        // No description of the keyboard for other tools.
        0x01 => r[..4].fill(0),
        // Never locked.
        0x05 => {
            r.fill(0xff);
            r[..2].copy_from_slice(&[1, 0])
        }
        0x09 => {
            r.fill(0xff);
            for (to, b) in r.as_chunks_mut::<2>().0.iter_mut().zip(BEHAVIORS) {
                if b > id {
                    *to = b.to_le_bytes()
                }
            }
        }
        0x0a => match config.behavior(id) {
            Some((value, switch)) => {
                r[0] = 0;
                r[1] = value as u8;
                if !switch {
                    r[2] = (value >> 8) as u8
                }
            }
            None => r[0] = REFUSED,
        },
        0x0b => return config.set_behavior(id, le(r, 4)),
        0x0d => {
            let i = usize::from(r[3]);
            let entry = core::array::from_fn(|j| le(r, 4 + 2 * j));
            let found = match r[2] {
                0 => {
                    r[..3].copy_from_slice(&[SLOTS as u8, SLOTS as u8, 0]);
                    return false;
                }
                _ if i >= SLOTS => {
                    r[0] = REFUSED;
                    return false;
                }
                1 => config.morse(i),
                3 => config.combo(i),
                op @ (2 | 4) => {
                    r[0] = 0;
                    return if op == 2 {
                        config.set_morse(i, entry)
                    } else {
                        config.set_combo(i, entry)
                    };
                }
                _ => {
                    r[0] = REFUSED;
                    return false;
                }
            };
            r[0] = 0;
            for (to, code) in r[1..11].as_chunks_mut::<2>().0.iter_mut().zip(found) {
                *to = code.to_le_bytes()
            }
        }
        _ => r[0] = REFUSED,
    }
    false
}

const READ: u8 = 0x80;
const STATE: u8 = 0x10;
const PROFILE: u8 = 0x11;
const WATCH: u8 = 0x16;
const PRESSED: u8 = 0x20;

/// The number of a keyboard, from that of its chip. No two chips give the same
/// one, but it is not the number by which anything else knows the chip.
pub fn id(chip: [u32; 2]) -> [u8; 8] {
    let mut n = u64::from(chip[0]) | u64::from(chip[1]) << 32;
    // Each step can be undone, so different numbers stay different.
    for odd in [0x9e37_79b9_7f4a_7c15, 0xbf58_476d_1ce4_e5b9] {
        n = (n ^ n >> 31).wrapping_mul(odd)
    }
    (n ^ n >> 31).to_le_bytes()
}
/// Whether the keyboard has to say something about itself.
pub fn asks_state(r: &Report) -> bool {
    r[0] == STATE | READ
}
/// None: refused.
fn omnis(config: &mut Config, info: &Info, r: &mut Report) -> Option<(bool, Option<Order>)> {
    let [id, at, len, ref data @ ..] = *r;
    let (at, len) = (usize::from(at), usize::from(len));
    let data = data.get(..len)?;
    if id & READ != 0 {
        let mut block = [0; 40];
        let size = if id == STATE | READ {
            block[..INFO].copy_from_slice(&info.bytes());
            INFO
        } else {
            config.read(Block::from_id(id & !READ)?, &mut block)
        };
        r[3..3 + len].copy_from_slice(block[..size].get(at..at + len)?);
        return Some((false, None));
    }
    let done = match (id, data) {
        (PROFILE, &[what, slot, ..]) if usize::from(slot) < info.profiles.len() => {
            let order = match what {
                1 => Order::Select(slot),
                2 => Order::Pair(slot),
                3 => Order::Clear(slot),
                _ => return None,
            };
            (false, Some(order))
        }
        (WATCH, &[on, ..]) => (false, Some(Order::Watch(on != 0))),
        _ => (config.set_block(Block::from_id(id)?, at, data)?, None),
    };
    // Only the first three bytes come back.
    r[3..].fill(0);
    Some(done)
}
const _: () = assert!(REPORT == 3 + CHUNK);

/// Sent without a question while Studio watches: all of what is pressed, so
/// one that is lost does no harm. No answer starts like it.
pub fn pressed(layer: u8, down: u64) -> Report {
    let mut r = [0; REPORT];
    r[..4].copy_from_slice(&[PRESSED, 0, 6, layer]);
    r[4..9].copy_from_slice(&down.to_le_bytes()[..5]);
    r
}
