//! The settings survive a power cut at any word, and RMK's pairings a new
//! build.
use omnis_core::{
    config::Config,
    store::{PAIRINGS, RECORD, RMK, SECTOR, SECTORS, SLOT, Store, crc32},
};
use std::cell::{Cell, RefCell};

/// Flash that loses its power after some operations.
struct Flash {
    words: RefCell<Vec<u32>>,
    left: Cell<u32>,
    erased: RefCell<[u32; SECTORS]>,
}
impl Flash {
    fn new() -> Self {
        Self {
            words: RefCell::new(vec![u32::MAX; SECTORS * SECTOR / 4]),
            left: Cell::new(u32::MAX),
            erased: Default::default(),
        }
    }
    fn word(&self, at: usize) -> u32 {
        assert!(at.is_multiple_of(4));
        self.words.borrow()[at / 4]
    }
    /// The one that is cut off leaves some of its bits undone.
    fn step(&self) -> Option<u32> {
        let left = self.left.get();
        self.left.set(left.saturating_sub(1));
        match left {
            0 => None,
            1 => Some(0x5a5a_00ff),
            _ => Some(u32::MAX),
        }
    }
    fn erase(&self, at: usize) -> bool {
        self.erased.borrow_mut()[at / SECTOR] += 1;
        let Some(mask) = self.step() else {
            return false;
        };
        for w in &mut self.words.borrow_mut()[at / 4..][..SECTOR / 4] {
            *w |= mask
        }
        mask == u32::MAX
    }
    fn write(&self, at: usize, bytes: &[u8]) -> bool {
        bytes.as_chunks::<4>().0.iter().enumerate().all(|(i, b)| {
            let Some(mask) = self.step() else {
                return false;
            };
            self.words.borrow_mut()[at / 4 + i] &= u32::from_le_bytes(*b) | !mask;
            mask == u32::MAX
        })
    }
    fn open(&self) -> (Store, Option<Config>) {
        let (store, saved) = Store::open(|at| self.word(at));
        assert!(saved.as_ref().is_none_or(|s| s.pairings == PAIRINGS));
        (store, saved.map(|s| s.config))
    }
    /// As the device does it.
    fn save(&self, store: &mut Store, config: &Config) -> bool {
        let record = store.record(config);
        while let Some(place) = store.place(|at| self.word(at)) {
            if (!place.erase || self.erase(place.at))
                && self.write(place.at, &record)
                && store.check(place.at, &record, |at| self.word(at))
            {
                return true;
            }
            if self.left.get() == 0 {
                return false;
            }
        }
        false
    }
}
fn numbered(n: u16) -> Config {
    let mut config = Config::default();
    config.set_key(3, 39, n);
    config.set_macros(0, &n.to_le_bytes());
    config
}

#[test]
fn a_blank_partition_has_no_settings_and_the_last_ones_come_back() {
    let flash = Flash::new();
    let (mut store, none) = flash.open();
    assert!(none.is_none());
    for n in 1..200 {
        assert!(flash.save(&mut store, &numbered(n)));
        assert!(flash.open().1 == Some(numbered(n)))
    }
    // Every sector takes its share.
    let erased = *flash.erased.borrow();
    assert!(erased.iter().all(|&n| (6..=7).contains(&n)), "{erased:?}");
}

#[test]
fn a_power_cut_at_any_word_leaves_the_old_settings_or_the_new_ones() {
    // One erase and the words of a record, starting from every slot.
    let steps = 1 + RECORD as u32 / 4;
    for before in 1..=(SECTORS * SECTOR / SLOT) as u16 + 1 {
        let flash = Flash::new();
        let (mut store, _) = flash.open();
        for n in 1..=before {
            assert!(flash.save(&mut store, &numbered(n)))
        }
        let start = flash.words.borrow().clone();
        for cut in (0..steps).filter(|c| before < 3 || c % 23 == 0 || c + 3 > steps) {
            *flash.words.borrow_mut() = start.clone();
            flash.left.set(cut);
            let done = flash.save(&mut flash.open().0, &numbered(before + 1));
            flash.left.set(u32::MAX);
            let (mut store, found) = flash.open();
            let old = found == Some(numbered(before));
            assert!(old || found == Some(numbered(before + 1)), "{before} {cut}");
            assert!(!done || !old);
            // It goes on from there.
            for n in 500..506 {
                assert!(flash.save(&mut store, &numbered(n)));
                assert!(flash.open().1 == Some(numbered(n)))
            }
        }
    }
}

#[test]
fn a_flash_that_takes_nothing_more_keeps_the_newest() {
    let flash = Flash::new();
    let (mut store, _) = flash.open();
    assert!(flash.save(&mut store, &numbered(7)));
    // The words after the first record stay as they are from now on.
    let stuck = |at: usize| {
        if at < SLOT {
            flash.word(at)
        } else {
            0x1234_5678
        }
    };
    let (mut store, saved) = Store::open(stuck);
    assert!(saved.is_some());
    let mut tried = 0;
    while let Some(place) = store.place(stuck) {
        assert!(place.erase && place.at >= SECTOR);
        tried += 1
    }
    assert_eq!(tried, SECTORS - 1);
    assert!(Store::open(stuck).1.unwrap().config == numbered(7))
}

#[test]
fn a_changed_bit_anywhere_makes_a_record_void() {
    let flash = Flash::new();
    let (mut store, _) = flash.open();
    assert!(flash.save(&mut store, &numbered(1)));
    assert!(flash.save(&mut store, &numbered(2)));
    for word in 0..RECORD / 4 {
        let at = (SLOT / 4) + word;
        let old = flash.words.borrow()[at];
        flash.words.borrow_mut()[at] = old ^ 1 << (word % 32);
        assert!(flash.open().1 == Some(numbered(1)), "{word}");
        flash.words.borrow_mut()[at] = old
    }
}

/// The number of the pairings follows the dependency that stores them.
#[test]
fn the_pairings_are_those_of_the_rmk_in_the_manifest() {
    let manifest = include_str!("../../device/Cargo.toml");
    assert_eq!(
        manifest
            .lines()
            .filter(|l| l.starts_with("rmk"))
            .collect::<Vec<_>>(),
        [RMK]
    );
    assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
}
