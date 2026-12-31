//! What the keyboard remembers of the paired hosts.
use omnis_core::bonds::{Bond, Bonds, Mark, PROFILES, SIZE};

fn bond(key: u8, wanted: u8) -> Bond {
    let mark = Mark::new(&[key; 16]);
    Bond { mark, wanted }
}

#[test]
fn a_host_is_known_by_its_key_and_forgotten_with_its_pairing() {
    let mut bonds = Bonds::default();
    assert_eq!(bonds.find(bond(1, 0).mark), None);
    // The same computer may have two destinations, with a key for each.
    for (i, key, wanted) in [(0, 1, 0b1111), (2, 2, 0b0010), (1, 3, 0)] {
        assert!(bonds.set(i, Some(bond(key, wanted))));
        assert!(!bonds.set(i, Some(bond(key, wanted))), "no news")
    }
    for (key, wanted) in [(1, 0b1111), (2, 0b0010), (3, 0)] {
        assert_eq!(bonds.find(bond(key, 0).mark), Some(bond(key, wanted)))
    }
    // It wants something else, and a new pairing takes the place of the old.
    assert!(bonds.set(2, Some(bond(2, 0b1000))));
    assert_eq!(bonds.find(bond(2, 0).mark).unwrap().wanted, 0b1000);
    assert!(bonds.set(2, Some(bond(4, 0))));
    assert_eq!(bonds.find(bond(2, 0).mark), None);
    assert!(bonds.set(0, None) && !bonds.set(0, None));
    assert_eq!(bonds.find(bond(1, 0).mark), None);
    // Those that RMK does not have any more, and one that nobody has.
    bonds.retain(0b101);
    assert_eq!(bonds.find(bond(3, 0).mark), None);
    assert!(bonds.find(bond(4, 0).mark).is_some());
    assert!(!bonds.set(PROFILES as u8, Some(bond(5, 1))));
    bonds.retain(0);
    assert_eq!(bonds, Bonds::default())
}

#[test]
fn the_flash_gives_back_what_it_got_and_never_a_key() {
    let mut bonds = Bonds::default();
    assert_eq!(bonds.encode(), [0; SIZE]);
    for wanted in 0..16 {
        bonds.set(0, (wanted % 3 != 0).then(|| bond(wanted, wanted)));
        bonds.set(2, Some(bond(100 + wanted, 15 - wanted)));
        assert_eq!(Bonds::decode(&bonds.encode()), bonds)
    }
    // Erased flash, and bits that this version does not know.
    assert_eq!(Bonds::decode(&[0xff; SIZE]), Bonds::default());
    let mut bytes = bonds.encode();
    bytes[23] |= 0x10;
    assert_eq!(Bonds::decode(&bytes).find(bond(115, 0).mark), None);
    let key: [u8; 16] = core::array::from_fn(|i| i as u8 * 13 + 3);
    let mark = Mark::new(&key);
    bonds.set(1, Some(Bond { mark, wanted: 1 }));
    let bytes = bonds.encode();
    assert!(!bytes.windows(3).any(|w| key.windows(3).any(|k| k == w)))
}
