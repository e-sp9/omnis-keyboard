//! The settings survive a power cut at any word, and RMK's pairings a new
//! build.
use omnis_core::{
    bonds::{Bond, Mark},
    store::{Contents, PAIRINGS, Place, RECORD, RMK, SECTOR, SECTORS, SLOT, Store, crc32},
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
    fn open(&self) -> (Store, Option<Contents>) {
        let (store, saved) = Store::open(|at| self.word(at));
        assert!(saved.as_ref().is_none_or(|s| s.pairings == PAIRINGS));
        (store, saved.map(|s| s.contents))
    }
    /// As the device does it.
    fn save(&self, store: &mut Store, contents: &Contents) -> bool {
        let Some(record) = store.record(contents, |at| self.word(at)) else {
            return true;
        };
        while let Some(place) = store.place(|at| self.word(at)) {
            let mut ready = || {
                let done = self.erase(place.at);
                if done {
                    store.erased(place)
                }
                done
            };
            if (!place.erase || ready())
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
fn numbered(n: u16) -> Contents {
    let mut contents = Contents::default();
    contents.config.set_key(3, 39, n);
    contents.config.set_macros(0, &n.to_le_bytes());
    let wanted = n as u8 & 0b1111;
    let mark = Mark::new(&[n as u8; 16]);
    contents.bonds.set(1, Some(Bond { mark, wanted }));
    contents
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
    // Each time it is asked to, it tries every sector once and stops.
    for _ in 0..3 {
        assert!(store.record(&numbered(8), stuck).is_some());
        let mut tried = Vec::new();
        while let Some(place) = store.place(stuck) {
            assert!(place.erase && place.at >= SECTOR);
            tried.push(place.at / SECTOR)
        }
        tried.sort_unstable();
        assert_eq!(tried, (1..SECTORS).collect::<Vec<_>>())
    }
    assert!(Store::open(stuck).1.unwrap().contents == numbered(7))
}

/// Nobody asks for a place before there is something to write there.
#[test]
fn the_same_contents_are_not_written_again() {
    let flash = Flash::new();
    let (mut store, _) = flash.open();
    let word = |at| flash.word(at);
    // Nothing there yet, so the defaults are news as well.
    let first = Contents::default();
    assert!(store.record(&first, word).is_some());
    assert!(flash.save(&mut store, &first));
    let words = flash.words.borrow().clone();
    for _ in 0..100 {
        assert!(flash.save(&mut store, &first));
        assert!(flash.save(&mut flash.open().0, &first))
    }
    assert!(*flash.words.borrow() == words);
    // A change of either half is written, also back to what was there before.
    let mut second = first.clone();
    let mark = Mark::new(&[1; 16]);
    second.bonds.set(0, Some(Bond { mark, wanted: 1 }));
    let mut third = second.clone();
    third.config.set_key(0, 0, 9);
    for contents in [&second, &third, &second, &first] {
        assert!(store.record(contents, word).is_some());
        assert!(flash.save(&mut store, contents));
        assert!(flash.open().1.as_ref() == Some(contents));
        assert!(store.record(contents, word).is_none())
    }
    // So is a record of firmware with another RMK, for its pairings.
    flash.words.borrow_mut()[4 * SLOT / 4 + 2] ^= 1;
    assert!(store.record(&first, word).is_some())
}

/// The first word of a sector may be blank before the last one is, and all of
/// them may look blank and not last.
#[test]
fn a_sector_with_an_unfinished_erase_is_left_out_as_a_whole() {
    let flash = Flash::new();
    let (mut store, _) = flash.open();
    // All blank, whatever the erase does.
    let word = |at| flash.word(at);
    let place = |sector: usize, slot: usize| Place {
        at: sector * SECTOR + slot * SLOT,
        erase: slot == 0,
    };
    assert!(store.record(&numbered(1), word).is_some());
    assert_eq!(store.place(word), Some(place(0, 0)));
    // That one has not gone through. The next is in the next sector.
    assert_eq!(store.place(word), Some(place(1, 0)));
    store.erased(place(1, 0));
    // Here only the record has failed, so the rest of the sector is good.
    assert_eq!(store.place(word), Some(place(1, 1)));
    assert_eq!(store.place(word), Some(place(1, 2)));
    let record = store.record(&numbered(1), word).unwrap();
    assert!(flash.write(place(1, 2).at, &record));
    assert!(store.check(place(1, 2).at, &record, word));
    // The records after it: the first sector has to be erased again.
    let mut places = Vec::new();
    for _ in 0..3 {
        store.record(&numbered(2), word).unwrap();
        while let Some(place) = store.place(word) {
            places.push(place)
        }
    }
    let after = [place(1, 3)].into_iter();
    let round: Vec<_> = (2..SECTORS).chain([0]).map(|n| place(n, 0)).collect();
    assert_eq!(
        places[..SECTORS],
        after.chain(round.clone()).collect::<Vec<_>>()
    );
    // From then on nothing in the sector of the newest, and no place without
    // an erase.
    for place in &places[SECTORS..] {
        assert!(round.contains(place), "{place:?}")
    }
    assert_eq!(places.len(), SECTORS + 2 * (SECTORS - 1))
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
