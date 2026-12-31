//! Where the settings of Studio are kept, and what the paired hosts have
//! asked for: records of one size in the upper half of the settings partition,
//! each complete in itself. A new one never touches the newest, which counts
//! until the new one has its checksum. So after a power cut at any point there
//! is the old set of settings or the new one, and never a part of both.
use crate::{
    bonds::{self, Bonds},
    config::{self, Config},
    journal::WORDS,
};

pub const SECTOR: usize = 4 * WORDS;
/// From one record to the next.
pub const SLOT: usize = SECTOR / 4;
const PER_SECTOR: usize = SECTOR / SLOT;
pub const SECTORS: usize = 8;
const SLOTS: usize = SECTORS * PER_SECTOR;
/// The name and the version of this format.
const MAGIC: u32 = 0x4f4d_5331;
const HEAD: usize = 16;
const SIZE: usize = config::SIZE + bonds::SIZE;
const BODY: usize = HEAD + SIZE.next_multiple_of(4);
/// Bytes of a record. The checksum is last, also in the order of writing.
pub const RECORD: usize = BODY + 4;
const _: () = assert!(RECORD <= SLOT);

/// The line of `device/Cargo.toml` that decides how the pairings are stored.
/// RMK erases them all whenever it has been built anew. `settings.rs` lets it
/// do so only after this line has changed, for then the old ones may mean
/// something else.
pub const RMK: &str = r#"rmk = { version = "=0.9.0", default-features = false, features = ["defmt", "nrf52840_ble", "split"] }"#;
pub const PAIRINGS: u32 = crc32(RMK.as_bytes());

pub const fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = u32::MAX;
    let mut i = 0;
    while i < bytes.len() {
        crc ^= bytes[i] as u32;
        let mut bit = 0;
        while bit < 8 {
            crc = (crc >> 1) ^ (0xedb8_8320 * (crc & 1));
            bit += 1
        }
        i += 1
    }
    !crc
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Contents {
    pub config: Config,
    pub bonds: Bonds,
}
pub struct Saved {
    /// `PAIRINGS` of the firmware that has written it.
    pub pairings: u32,
    pub contents: Contents,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Place {
    /// Bytes from the start of the partition.
    pub at: usize,
    /// Its sector has to be erased before.
    pub erase: bool,
}
/// The flash is read by words, by their distance from the start in bytes.
pub struct Store {
    newest: Option<usize>,
    next: usize,
    number: u32,
    /// Slots that `place` may still look at for the latest record.
    left: usize,
    /// Sectors of which an erase has begun and is not known to be complete,
    /// by bits. Whatever looks blank there may not last.
    torn: u8,
}
const _: () = assert!(SECTORS <= 8);
fn load(slot: usize, word: &impl Fn(usize) -> u32) -> Option<(u32, Saved)> {
    let mut bytes = [0; RECORD];
    for (i, to) in bytes.as_chunks_mut::<4>().0.iter_mut().enumerate() {
        *to = word(slot * SLOT + 4 * i).to_le_bytes()
    }
    let part = |at: usize| u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap());
    let sound = [part(0), part(12)] == [MAGIC, SIZE as u32] && part(BODY) == crc32(&bytes[..BODY]);
    let (config, bonds) = bytes[HEAD..HEAD + SIZE].split_at(config::SIZE);
    let config = Config::decode(config.try_into().unwrap()).filter(|_| sound)?;
    let bonds = Bonds::decode(bonds.try_into().unwrap());
    let (pairings, contents) = (part(8), Contents { config, bonds });
    Some((part(4), Saved { pairings, contents }))
}
impl Store {
    pub fn open(word: impl Fn(usize) -> u32) -> (Self, Option<Saved>) {
        let mut found: Option<(usize, u32, Saved)> = None;
        for slot in 0..SLOTS {
            if let Some((number, saved)) = load(slot, &word)
                && found.as_ref().is_none_or(|f| f.1 < number)
            {
                found = Some((slot, number, saved))
            }
        }
        let store = Self {
            newest: found.as_ref().map(|f| f.0),
            next: found.as_ref().map_or(0, |f| (f.0 + 1) % SLOTS),
            number: found.as_ref().map_or(0, |f| f.1),
            left: 0,
            torn: 0,
        };
        (store, found.map(|f| f.2))
    }
    /// What to write, at one of the places that `place` then names. None:
    /// the newest record says the same, so there is nothing to do.
    pub fn record(
        &mut self,
        contents: &Contents,
        word: impl Fn(usize) -> u32,
    ) -> Option<[u8; RECORD]> {
        let mut bytes = [0; RECORD];
        let head = [MAGIC, self.number.wrapping_add(1), PAIRINGS, SIZE as u32];
        for (to, word) in bytes.as_chunks_mut::<4>().0.iter_mut().zip(head) {
            *to = word.to_le_bytes()
        }
        let (config, bonds) = bytes[HEAD..HEAD + SIZE].split_at_mut(config::SIZE);
        config.copy_from_slice(&contents.config.encode());
        bonds.copy_from_slice(&contents.bonds.encode());
        let sum = crc32(&bytes[..BODY]);
        bytes[BODY..].copy_from_slice(&sum.to_le_bytes());
        // All but the number and the checksum over it.
        let same = |slot: usize| {
            let words = bytes[..BODY].as_chunks::<4>().0.iter().enumerate();
            { words }.all(|(i, w)| i == 1 || word(slot * SLOT + 4 * i) == u32::from_le_bytes(*w))
        };
        if self.newest.is_some_and(same) {
            return None;
        }
        self.left = SLOTS;
        Some(bytes)
    }
    /// Where to write it. Ask again if that fails. A sector is always erased
    /// before its first record: one that only looks blank may have been left
    /// by an erase that was cut off. As long as `erased` has not said that it
    /// went well, the rest of the sector is left out. None: every slot has
    /// had its turn, so there is no point in going on with this record.
    pub fn place(&mut self, word: impl Fn(usize) -> u32) -> Option<Place> {
        while self.left > 0 {
            let slot = self.next;
            let (sector, erase) = (slot / PER_SECTOR, slot.is_multiple_of(PER_SECTOR));
            let skip = if erase {
                self.newest.is_some_and(|n| n / PER_SECTOR == sector)
            } else {
                self.torn & 1 << sector != 0
            };
            let slots = if skip {
                PER_SECTOR - slot % PER_SECTOR
            } else {
                1
            };
            self.next = (slot + slots) % SLOTS;
            self.left = self.left.saturating_sub(slots);
            let at = slot * SLOT;
            if skip {
                continue;
            }
            if erase {
                self.torn |= 1 << sector
            }
            if erase || (at..at + SLOT).step_by(4).all(|i| word(i) == u32::MAX) {
                return Some(Place { at, erase });
            }
        }
        None
    }
    /// The sector of this place has been erased, and all of it is blank.
    pub fn erased(&mut self, place: Place) {
        self.torn &= !(1 << (place.at / SECTOR))
    }
    /// Whether the flash now has what was written there.
    pub fn check(&mut self, at: usize, record: &[u8; RECORD], word: impl Fn(usize) -> u32) -> bool {
        let words = record.as_chunks::<4>().0.iter().enumerate();
        let same = { words }.all(|(i, w)| word(at + 4 * i) == u32::from_le_bytes(*w));
        if same {
            self.newest = Some(at / SLOT);
            self.number = self.number.wrapping_add(1)
        }
        same
    }
}
