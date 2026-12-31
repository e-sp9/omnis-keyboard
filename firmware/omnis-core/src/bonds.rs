//! Which reports the paired hosts want. A host says so once and then relies on
//! the keyboard to remember it for as long as the pairing lasts (GATT
//! 3.3.3.3). Windows and macOS do that for a keyboard's reports. RMK does the
//! same for the characteristics that it has itself.
use crate::digest::number;

/// Pairings that RMK can hold.
pub const PROFILES: usize = 3;

/// Tells one pairing from another. Each has a key of its own, also if the
/// same host pairs again, and the key cannot be found out from this.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mark([u8; 7]);
impl Mark {
    /// Of the long-term key, with which the link is encrypted.
    pub fn new(key: &[u8; 16]) -> Self {
        Self(number(b"Omnis pairing v1", key))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bond {
    pub mark: Mark,
    /// The reports that this host wants, by bits, as `gatt` numbers them.
    pub wanted: u8,
}
/// By RMK's number of the pairing.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Bonds([Option<Bond>; PROFILES]);

pub const SIZE: usize = 8 * PROFILES;
/// There is a pairing. The bits below it are those of `wanted`.
const USED: u8 = 0x80;
const WANTED: u8 = 0x0f;
impl Bonds {
    pub fn find(&self, mark: Mark) -> Option<Bond> {
        self.0.into_iter().flatten().find(|b| b.mark == mark)
    }
    /// True if that is news.
    pub fn set(&mut self, profile: u8, bond: Option<Bond>) -> bool {
        let Some(old) = self.0.get_mut(usize::from(profile)) else {
            return false;
        };
        core::mem::replace(old, bond) != bond
    }
    /// Forget those that RMK does not have any more. `paired` has the others
    /// by bits.
    pub fn retain(&mut self, paired: u8) {
        for (i, bond) in self.0.iter_mut().enumerate() {
            if paired & 1 << i == 0 {
                *bond = None
            }
        }
    }
    pub fn encode(&self) -> [u8; SIZE] {
        let mut out = [0; SIZE];
        for (to, bond) in out.as_chunks_mut::<8>().0.iter_mut().zip(self.0) {
            if let Some(Bond { mark, wanted }) = bond {
                to[..7].copy_from_slice(&mark.0);
                to[7] = USED | wanted & WANTED
            }
        }
        out
    }
    pub fn decode(bytes: &[u8; SIZE]) -> Self {
        let mut all = Self::default();
        for (to, from) in all.0.iter_mut().zip(bytes.as_chunks::<8>().0) {
            let [mark @ .., state] = *from;
            *to = (state & !WANTED == USED).then_some(Bond {
                mark: Mark(mark),
                wanted: state & WANTED,
            })
        }
        all
    }
}
