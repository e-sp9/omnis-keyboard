//! A sealed, side-specific one-point calibration record. Gain is in ppm, the
//! die temperature of the optical capture in 0.25 °C. All of it comes from
//! one session on USB without a cell, with an ordinary tester.
use crate::journal::ERASE_STEPS;
use crate::power::{Channel, Holder, SENSOR_REFERENCE_MV, SYSTEM_REFERENCE_MV, VBUS_REFERENCE_MV};
pub const CHANNELS: [Channel; 4] = [
    Channel::System,
    Channel::Usb,
    Channel::Battery,
    Channel::Sensor,
];
pub const WORDS: usize = 13;
/// The last word, which holds `SEAL`.
const SEALED: usize = WORDS - 1;
/// The page that holds a record.
pub const PAGE_WORDS: usize = 1024;
/// Records without a temperature, or with an optical gain captured without
/// a zero reading, had other seals. They no longer decode, so such a half
/// counts as uncalibrated.
const SEAL: u32 = 0x4144_4304;
/// The gains a good board can need, in the order of `CHANNELS`: the
/// converter's gain, the divider and the error of the reference together,
/// anywhere in the capture range of the die. `tests/budget.rs` derives every
/// one there is. Anything else is a slip of the pen or a fault. No cell is in
/// during the calibration, so the battery channel keeps its nominal gain, and
/// the limits of the cell allow for the whole tolerance.
const GAIN_PPM: [(u32, u32); 4] = [
    (940_000, 1_060_000),
    (910_000, 1_090_000),
    (NOMINAL_PPM, NOMINAL_PPM),
    (920_000, 1_080_000),
];
const NOMINAL_PPM: u32 = 1_000_000;
fn plausible(ppm: [u32; 4]) -> bool {
    ppm.iter()
        .zip(GAIN_PPM)
        .all(|(v, (lo, hi))| (lo..=hi).contains(v))
}

/// Die temperatures at which the optical gain may be captured, inclusive:
/// 18 to 28 °C.
pub const CAPTURE_TEMP: (i32, i32) = (18 * 4, 28 * 4);
/// The sensor's own error, ±5 °C in each of the two readings compared.
pub const TEMP_ERROR: i32 = 2 * 5 * 4;
/// The error model behind `SENSOR_MV` covers this much from the calibration
/// to the use: 20 K.
pub const MODEL_SPAN: i32 = 20 * 4;
/// The readings of the optical rail count only while the die reads within
/// this of the calibration: 10 K, so that the true change stays inside the
/// model even with both readings off in opposite directions. Further away,
/// or without a reading, no voltage check proves anything any more. Powered
/// optics are then cut at once and the session ends as abnormal.
pub const RUN_SPAN: i32 = MODEL_SPAN - TEMP_ERROR;
/// Running optics stop when the die has moved further than this, 9 K. The
/// last checks then still run inside `RUN_SPAN`, so the session ends clean.
pub const STOP_SPAN: i32 = RUN_SPAN - 4;
/// A start asks for 1 K more room, 8 K, so that the optics do not stop and
/// start over and over at the limit.
pub const START_SPAN: i32 = STOP_SPAN - 4;
// Within the capture range a sealed record is never too far away, so a new
// capture needs no other check.
const _: () = assert!(CAPTURE_TEMP.1 - CAPTURE_TEMP.0 <= RUN_SPAN && START_SPAN > 0);
pub fn capture_temperature(t: i32) -> bool {
    (CAPTURE_TEMP.0..=CAPTURE_TEMP.1).contains(&t)
}
/// The stored gain still describes the converter and its divider. The
/// calibration lies in the capture range, so within `RUN_SPAN` the die is
/// also between 8 and 38 °C.
pub fn holds(calibrated_at: i32, now: i32, span: i32) -> bool {
    capture_temperature(calibrated_at) && now.abs_diff(calibrated_at) <= span.unsigned_abs()
}
/// One reading of the die. The value and its time belong together: publish
/// and read them as one, so that an old value never passes for a new one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Die {
    /// In 0.25 °C.
    pub raw: i32,
    /// In µs, taken before the measurement began.
    pub at: u32,
}
/// A reading older than this is none. The normal image takes one a second.
pub const DIE_MAX_AGE_US: u32 = 10_000_000;
/// A start needs a reading that stays valid for this much longer. The clock
/// runs on while interrupts are masked, in steps of 31 µs, so a reading at
/// the very end of its life could run out between the check and the edge of
/// a supply. The two and the check after the edge take a few µs.
pub const DIE_START_LEFT_US: u32 = 100_000;
impl Die {
    pub fn current(self, now: u32) -> Option<i32> {
        self.lasting(now, 0)
    }
    /// The value, if it is still current `left` µs from `now`.
    pub fn lasting(self, now: u32, left: u32) -> Option<i32> {
        (now.wrapping_sub(self.at).saturating_add(left) <= DIE_MAX_AGE_US).then_some(self.raw)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gains {
    ppm: [u32; 4],
    /// Zero on the left, which has no optics.
    temperature: i32,
}
/// One channel at the moment of the capture, in whole mV: the nominal word
/// of the bench and what the tester showed at that time.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Point {
    pub nominal: u32,
    pub tester: u32,
}
/// All that a record is derived from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Capture {
    /// The nominal word of the system voltage, on USB.
    pub system: u32,
    pub usb: Point,
    /// The optical rail and the die at that time. The left has no optics
    /// and ignores both.
    pub sensor: Point,
    pub temperature: i32,
}
impl Gains {
    pub fn derive(right: bool, c: Capture) -> Option<Self> {
        if right && !capture_temperature(c.temperature) {
            return None;
        }
        let within = |v: u32, (lo, hi): (u16, u16)| (u32::from(lo)..=u32::from(hi)).contains(&v);
        if !within(c.usb.tester, VBUS_REFERENCE_MV)
            || right && !within(c.sensor.tester, SENSOR_REFERENCE_MV)
        {
            return None;
        }
        let gain = |nominal: u32, reference: u32| {
            let (n, r) = (u64::from(nominal), u64::from(reference));
            (500..=6000)
                .contains(&n)
                .then(|| ((r * 1_000_000 + n / 2) / n) as u32)
        };
        let ppm = [
            gain(c.system, SYSTEM_REFERENCE_MV.into())?,
            gain(c.usb.nominal, c.usb.tester)?,
            NOMINAL_PPM,
            if right {
                gain(c.sensor.nominal, c.sensor.tester)?
            } else {
                NOMINAL_PPM
            },
        ];
        plausible(ppm).then_some(Self {
            ppm,
            temperature: if right { c.temperature } else { 0 },
        })
    }
    /// The stored gain for one channel, in ppm. `Reading::convert` applies
    /// it to the code in the same step as the nominal scale.
    pub fn ppm(self, c: Channel) -> u32 {
        self.ppm[match c {
            Channel::System => 0,
            Channel::Usb => 1,
            Channel::Battery => 2,
            Channel::Sensor => 3,
        }]
    }
    pub fn temperature(self) -> i32 {
        self.temperature
    }
    pub fn encode(self, right: bool) -> [u32; WORDS] {
        let mut w = [0; WORDS];
        w[0] = u32::from(right);
        w[1] = !w[0];
        for (i, g) in self.ppm.into_iter().enumerate() {
            w[2 + i * 2] = g;
            w[3 + i * 2] = !g
        }
        w[10] = self.temperature as u32;
        w[11] = !w[10];
        w[SEALED] = SEAL;
        w
    }
    pub fn decode(right: bool, w: [u32; WORDS]) -> Option<Self> {
        let g = Self {
            ppm: [w[2], w[4], w[6], w[8]],
            temperature: w[10] as i32,
        };
        (g.encode(right) == w
            && plausible(g.ppm)
            && if right {
                capture_temperature(g.temperature)
            } else {
                g.temperature == 0
            })
        .then_some(g)
    }
}
/// The flash page of the record and the holder of the cell, for `Gains::save`.
pub trait Page {
    /// One look at the input of the cell.
    fn holder(&mut self) -> Holder;
    /// Wait for `CELL_SETTLE_US`.
    fn settle(&mut self);
    /// One of `ERASE_STEPS` partial erases, with a check of the supply right
    /// before it.
    fn wipe(&mut self) -> bool;
    /// Write one word after the same check, and read it back. False also if
    /// the supply warned meanwhile, whether or not the word got there.
    fn put(&mut self, index: usize, word: u32) -> bool;
    fn at(&self, index: usize) -> u32;
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Saved {
    /// The page holds the record, complete and read back. No cell was in
    /// `CELL_SETTLE_US` before its last word.
    Sealed,
    /// A cell, or no reading of its input.
    Cell,
    /// The supply or the flash refused a step.
    Failed,
}
impl Gains {
    /// Bench only, without radio. The gains in use stay as they are until a
    /// reset reads the page back.
    ///
    /// The seal is the last word, and the only one that makes a record. It
    /// goes in after every check has passed, so there is never anything to
    /// take back: USB may go at any moment, and with it the means to write.
    /// Whatever ends the save before the seal leaves a page without a
    /// record. Only a save that ends before it has changed anything leaves
    /// the record that was there.
    ///
    /// The input of the cell is read before every step. It follows a cell
    /// only after some milliseconds, longer than all words take. So the last
    /// look comes that long after the words before the seal.
    pub fn save(self, right: bool, page: &mut impl Page) -> Saved {
        match self.write(right, page) {
            Ok(()) => Saved::Sealed,
            Err(why) => why,
        }
    }
    fn write(self, right: bool, page: &mut impl Page) -> Result<(), Saved> {
        let done = |ok: bool| ok.then_some(()).ok_or(Saved::Failed);
        if Self::stored(right, page).is_some() {
            // Half erased, an old record could still read as a whole one.
            // Bits go from 1 to 0 without an erase, and this is the second
            // and last write that a word stands.
            vacant(page)?;
            done(page.put(SEALED, 0))?
        }
        for _ in 0..ERASE_STEPS {
            vacant(page)?;
            done(page.wipe())?
        }
        done((0..PAGE_WORDS).all(|i| page.at(i) == u32::MAX))?;
        let words = self.encode(right);
        for (i, &word) in words[..SEALED].iter().enumerate() {
            vacant(page)?;
            done(page.put(i, word))?
        }
        page.settle();
        vacant(page)?;
        // The page alone tells what became of the seal. Should the supply
        // warn during this word, the next boot goes by what is there too.
        page.put(SEALED, words[SEALED]);
        done(Self::stored(right, page) == Some(self))
    }
    /// The record in the page.
    fn stored(right: bool, page: &impl Page) -> Option<Self> {
        Self::decode(right, core::array::from_fn(|i| page.at(i)))
    }
}
fn vacant(page: &mut impl Page) -> Result<(), Saved> {
    match page.holder() {
        Holder::Empty => Ok(()),
        Holder::Taken => Err(Saved::Cell),
        Holder::Unknown => Err(Saved::Failed),
    }
}
/// The SAADC offset is calibrated again after 10 K.
pub fn recalibrate(previous: i32, temperature: i32) -> bool {
    previous.abs_diff(temperature) >= 40
}
