//! What the two hands tell each other for Studio, in messages that RMK's
//! split link has anyway.
use crate::{config::SLEEP, power::Chemistry};

/// What the right hand has to know of the settings. It goes there as the
/// number of a layer: RMK sends that on and makes nothing of it. The real
/// layers are all below.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rule {
    /// Minutes without a key until a hand switches itself off. 0: never.
    pub sleep: u8,
    pub chemistry: Chemistry,
}
const MARK: u8 = 0x80;
impl Default for Rule {
    fn default() -> Self {
        Self {
            sleep: 30,
            chemistry: Chemistry::default(),
        }
    }
}
impl Rule {
    pub fn encode(self) -> u8 {
        let find = |found: Option<usize>| found.unwrap_or(0) as u8;
        let sleep = find(SLEEP.iter().position(|&m| m == self.sleep));
        let chemistry = find(Chemistry::ALL.iter().position(|&c| c == self.chemistry));
        MARK | sleep << 2 | chemistry
    }
    pub fn decode(layer: u8) -> Option<Self> {
        let rest = layer.checked_sub(MARK)?;
        Some(Self {
            sleep: *SLEEP.get(usize::from(rest >> 2))?,
            chemistry: *Chemistry::ALL.get(usize::from(rest & 3))?,
        })
    }
    /// Whether to switch off after this long without a key, in microseconds.
    pub fn ends(self, idle: u32) -> bool {
        self.sleep != 0 && idle >= u32::from(self.sleep) * 60_000_000
    }
}

/// What the right hand answers to that, as the three numbers of a motion of
/// `DEVICE`, which is no ball.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Health {
    pub millivolts: u16,
    /// As in `studio::Info`.
    pub optical: u8,
    /// The rule that it goes by.
    pub rule: u8,
}
pub const DEVICE: u8 = 0xfd;
impl Health {
    pub fn encode(self) -> [i16; 3] {
        let [a, b] = [self.optical, self.rule].map(i16::from);
        [self.millivolts.cast_signed(), a, b]
    }
    pub fn decode([millivolts, optical, rule]: [i16; 3]) -> Self {
        Self {
            millivolts: millivolts.cast_unsigned(),
            optical: optical as u8,
            rule: rule as u8,
        }
    }
}
