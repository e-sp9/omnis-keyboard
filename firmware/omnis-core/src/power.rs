//! All voltages in mV and time intervals in microseconds.
use crate::calibration::{RUN_SPAN, holds};
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Channel {
    System,
    Usb,
    Sensor,
    Battery,
}
/// Sensor rail divider ratio as (lower, total).
pub const SENSOR_DIVIDER: (u32, u32) = (143, 1143);
impl Channel {
    /// Nominal full scale for a 12-bit conversion, as a fraction in mV.
    /// The sensor input reads 0.6 V full scale through `SENSOR_DIVIDER`.
    pub const fn scale(self) -> (u32, u32) {
        match self {
            Self::System => (3600, 1),
            Self::Usb => (13366, 1),
            Self::Sensor => (600 * SENSOR_DIVIDER.1, SENSOR_DIVIDER.0),
            // 0.6 V full scale through a fixed 1:11 divider.
            Self::Battery => (6600, 1),
        }
    }
    /// Nominal value rounded to whole mV. Only the bench shows it, as the
    /// nominal word a calibration is derived from. No limit uses it.
    pub fn mv(self, raw: i16) -> Option<u16> {
        let (num, den) = self.scale();
        (-32..4095)
            .contains(&raw)
            .then(|| ((raw.max(0) as u32 * num + den * 2048) / (den * 4096)) as u16)
    }
    /// SAADC acquisition time in µs. The battery and sensor inputs have no
    /// buffer, so their dividers need more than the shortest time.
    pub const fn acquisition_us(self) -> u8 {
        match self {
            Self::System | Self::Usb => 3,
            Self::Battery => 10,
            Self::Sensor => 20,
        }
    }
}
/// One calibrated value, never rounded in its own favour. The exact value
/// is code × scale × gain, kept as the whole mV just below and just above
/// it. A lower limit compares the lower bound and an upper limit the upper
/// one, so each check equals the comparison of the exact value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reading {
    lo: u16,
    hi: u16,
}
impl Reading {
    /// A 12-bit code with a gain in ppm, one product and one division.
    pub fn convert(c: Channel, raw: i16, gain_ppm: u32) -> Option<Self> {
        if !(-32..4095).contains(&raw) {
            return None;
        }
        let (num, den) = c.scale();
        let n = u64::from(raw.max(0) as u16) * u64::from(num) * u64::from(gain_ppm);
        let d = u64::from(den) * 4096 * 1_000_000;
        Some(Self {
            lo: u16::try_from(n / d).ok()?,
            hi: u16::try_from(n.div_ceil(d)).ok()?,
        })
    }
    /// The mean of `n` conversions of one channel, from the sum of their
    /// codes.
    pub fn mean(c: Channel, sum: u32, n: u32, gain_ppm: u32) -> Option<Self> {
        let (num, den) = c.scale();
        let x = u64::from(sum) * u64::from(num) * u64::from(gain_ppm);
        let d = u64::from(den) * 4096 * 1_000_000 * u64::from(n.max(1));
        Some(Self {
            lo: u16::try_from(x / d).ok()?,
            hi: u16::try_from(x.div_ceil(d)).ok()?,
        })
    }
    /// A sensor code less the zero reading of the same offset calibration.
    /// `None` for a code outside the converter's range, as in `convert`.
    pub fn above(zero: Zero, raw: i16, gain_ppm: u32) -> Option<Self> {
        Self::mean(Channel::Sensor, zero.net(raw)?, ZERO_SAMPLES, gain_ppm)
    }
    /// A whole-mV value, as a test or a simulated fault gives.
    pub const fn mv(v: u16) -> Self {
        Self { lo: v, hi: v }
    }
    /// The exact value is at least `mv`.
    pub const fn at_least(self, mv: u16) -> bool {
        self.lo >= mv
    }
    /// The exact value is at most `mv`.
    pub const fn at_most(self, mv: u16) -> bool {
        self.hi <= mv
    }
    pub const fn within(self, (lo, hi): (u16, u16)) -> bool {
        self.at_least(lo) && self.at_most(hi)
    }
    /// Rounded down: for budgets that must not overstate a voltage, and
    /// for display.
    pub const fn floor(self) -> u16 {
        self.lo
    }
    /// Rounded up: for limits that must not understate a voltage.
    pub const fn ceil(self) -> u16 {
        self.hi
    }
}

/// Conversions behind one zero reading.
pub const ZERO_SAMPLES: u32 = 8;
/// A good board's zero reading lies within this many codes: the offset left
/// by the calibration, the INL, the charge of the sampling capacitor and
/// what a leak of 10 nA adds in `ZERO_HOLD_US` together stay below 16.
pub const ZERO_CODES: i32 = 16;
/// Without the pull to ground a good board stays within this many codes, a
/// leak of 10 nA in full included. More tells of a rail that is not down.
pub const DOWN_CODES: i16 = 25;
/// The optical supply has been down this long before a zero reading. Both
/// its discharge and the filter of its divider take 1.6 ms at most per
/// factor of e.
pub const ZERO_SETTLE_US: u64 = 50_000;
/// The pin pulls its input to ground for this long. The filter behind it
/// then discharges in 10 µs at most per factor of e.
pub const ZERO_PULL_US: u32 = 100;
/// The conversion ends within this time after the pin has let go. It takes
/// about 30 µs, more only with an interrupt in between.
pub const ZERO_HOLD_US: u32 = 45;
/// So many pulls at most for one zero reading.
pub const ZERO_TRIES: u32 = 4 * ZERO_SAMPLES;
/// SENS_MON on the board, for `Zero::measure`.
pub trait Input {
    /// One code of the input as it is.
    fn plain(&mut self) -> Option<i16>;
    /// The pin pulls its input to ground for `ZERO_PULL_US` and lets go,
    /// then one conversion. The code, and the time from letting go to the
    /// end of the conversion in µs, rounded up. The pin has always let go on
    /// return.
    fn grounded(&mut self) -> Option<(i16, u32)>;
}
/// The code of SENS_MON at 0 V, right after an offset calibration of the
/// SAADC, as the sum of `ZERO_SAMPLES` codes. Every later sensor reading
/// takes it off. The offset the calibration leaves behind then drops out of
/// the readings, which a tester of 1 % needs: without this the good rails
/// and those to refuse would overlap.
///
/// A leak at the pin would spoil it. With the supply down 10 nA still make
/// 10 mV of the rail, in either direction, and nobody can tell them from
/// the offset. What leaks then need not leak with the supply up, nor at the
/// next zero reading. So the pin first pulls its input to ground. The filter
/// of the divider holds that, and in `ZERO_HOLD_US` the same leak adds no
/// more than 0.5 mV.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Zero(i32);
impl Zero {
    /// Only with the optical supply down. `None` if it is not, or with a
    /// fault: then the readings of this supply fail until a later try gives
    /// a zero.
    pub fn measure(input: &mut impl Input) -> Option<Self> {
        if input.plain()?.unsigned_abs() > DOWN_CODES as u16 {
            // Never pull at a voltage that something else holds.
            return None;
        }
        let (mut sum, mut left) = (0, ZERO_SAMPLES);
        for _ in 0..ZERO_TRIES {
            let (code, held) = input.grounded()?;
            if held <= ZERO_HOLD_US {
                sum += i32::from(code);
                left -= 1
            }
            if left == 0 {
                return Self::new(sum);
            }
        }
        None
    }
    /// `None` for a sum that no good board gives.
    pub fn new(sum: i32) -> Option<Self> {
        (sum.unsigned_abs() <= ZERO_CODES as u32 * ZERO_SAMPLES).then_some(Self(sum))
    }
    /// `ZERO_SAMPLES` times the code less the zero, never negative.
    fn net(self, raw: i16) -> Option<u32> {
        (-32..4095)
            .contains(&raw)
            .then(|| (i32::from(raw) * ZERO_SAMPLES as i32 - self.0).max(0) as u32)
    }
    /// Nominal value of a code in whole mV, as `Channel::mv`.
    pub fn mv(self, raw: i16) -> Option<u16> {
        let (num, den) = Channel::Sensor.scale();
        let d = u64::from(den) * 4096 * u64::from(ZERO_SAMPLES);
        let n = u64::from(self.net(raw)?) * u64::from(num);
        Some(((n + d / 2) / d) as u16)
    }
}

/// SENS_MON limits for the right optics, inclusive, on calibrated
/// readings. Every check uses them: the rise, the check 10 ms later, the
/// check every 950 ms and the stop. The calibration takes an ordinary tester
/// of 1 % and three digits. With calibration and use erring independently
/// and in opposite directions, a rail of 1,840 to 1,958 mV, all that the
/// regulator's data sheet allows, always passes, and one at or below
/// 1,700 mV or at or above 2,100 mV is always refused. That holds for a chip
/// and divider up to 20 K away from the calibration, which
/// `calibration::holds` enforces, and for a leak at the pin of up to 10 nA
/// that changes by as much between the two. See `tests/budget.rs` for the
/// error model.
pub const SENSOR_MV: (u16, u16) = (1769, 2028);
/// The bench before an optical gain is sealed: the same readings at gain
/// 1.0. Wide enough for a rail of 1,840 to 1,958 mV with every converter
/// and divider tolerance, so that a good board can always be calibrated. A
/// shorted rail and one of 2,220 mV or more are refused. No sensor is
/// connected yet, and the calibration refuses what the tester shows above
/// `SENSOR_REFERENCE_MV`. A normal start always needs the sealed gain.
pub const SENSOR_RAW_MV: (u16, u16) = (1734, 2091);
/// Between two readings of a rail that rises or settles, at least. Each one
/// leaves a charge in the filter of the divider, and only one more may
/// still be there at the next. The normal image looks every 950 µs.
pub const SENSOR_EVERY_US: u32 = 900;
/// SENS_MON below this: the sensor supply is down and discharged.
pub const SENSOR_OFF_MV: u16 = 100;
pub const fn sensor_window(calibrated: bool) -> (u16, u16) {
    if calibrated { SENSOR_MV } else { SENSOR_RAW_MV }
}
/// Tester readings of the optical rail a calibration accepts: 1,840 to
/// 1,958 mV with the tester's 1 % and three digits of 1 mV.
pub const SENSOR_REFERENCE_MV: (u16, u16) = (1818, 1981);
/// Tester readings of the chip's VBUS a calibration accepts, 1 % and three
/// digits of 10 mV off: what a port of 4.75 V to 5.25 V gives there.
pub const VBUS_REFERENCE_MV: (u16, u16) = (4600, 5200);
/// The system voltage on USB, 3,211 to 3,333 mV by the data sheets of the
/// regulator and the switch behind it, as one value in the middle. No tester
/// at hand knows it better, so the calibration takes this value.
pub const SYSTEM_REFERENCE_MV: u16 = 3272;
/// The bench starts the optical supply only with the system voltage in that
/// range, as a calibrated reading shows it with all errors.
pub const SYSTEM_BENCH_MV: (u16, u16) = (3110, 3440);

/// VBUS_MON readings without a test load, calibrated with a tester of 1 %
/// and three digits. Every reading of the connect burst, with D+ still off,
/// must reach this. A port of 4.75 V, less the drop to the chip, reads
/// 4,475.1 mV at the very least. `tests/budget.rs` finds that and the two
/// figures below from every code and every tester reading there is.
pub const VBUS_CONNECT_MV: u16 = 4465;
/// The readings that keep D+, under the load of the USB core. The same port
/// then reads 4,383.1 mV or more. At worst this lets the chip see 4.15 V,
/// less than the 4.35 V it is specified for: USB may fail there, but nothing
/// is damaged. USB flash work, erase included, and the bench pulse use this
/// window: they need the 3.3 V regulator and not the USB core.
pub const VBUS_KEEP_MV: u16 = 4375;
/// No good board on such a port reads more than 5,371.4 mV, and 5.65 V or
/// more is always refused. The chip stands 5.8 V.
pub const VBUS_MAX_MV: u16 = 5380;
/// Readings in one connect burst.
pub const CONNECT_SAMPLES: usize = 8;
pub fn vbus_ok(v: Reading) -> bool {
    v.within((VBUS_KEEP_MV, VBUS_MAX_MV))
}
fn vbus_connects(v: Reading) -> bool {
    v.within((VBUS_CONNECT_MV, VBUS_MAX_MV))
}

/// Radio output for every role: advertising, scan requests, connection
/// setup and connections. The board's load step behind `VBUS_KEEP_MV`
/// allows 0 dBm at most while D+ is attached, and a cell near its end
/// carries no larger burst either.
pub const TX_POWER_DBM: i8 = 0;

/// POWER.POFCON on both sides: the power-fail comparator at its 2.5 V step
/// (`POF_MV`, ±5 %). A warning stops every NVMC write, and on the right it
/// cuts the optics and on both sides the lamp, without the CPU. The
/// comparator works only while the high-frequency clock runs, so the
/// device keeps that clock on while anything depends on the cut.
pub const POFCON: u32 = 1 | 12 << 1;
pub const POF_MV: (u16, u16) = (2375, 2625);
/// VSYS on the cell. Below this the optics never start, a running session
/// ends at once and a lit lamp goes dark. The warning comes only later. The
/// lowest good supply, 2,818 mV, always reads more.
pub const SYSTEM_MIN_MV: u16 = 2725;
/// The same on USB. The bench checks the keys on USB only.
pub const SYSTEM_USB_MIN_MV: u16 = 2860;
/// Flash work starts only from these readings of VSYS on, both above the
/// whole band of the comparator.
pub const FLASH_MV: u16 = 2715;
pub const FLASH_USB_MV: u16 = 2781;
/// The least true VSYS, in µV, behind a calibrated reading in mV.
pub const fn least_system(mv: u16) -> u32 {
    (mv as u32 * 973).saturating_sub(13_000)
}
/// VBUS_MON from here on is a plug coming in, also below the level at which
/// the chip detects USB (3.4 to 4.3 V). A session on the cell ends on it.
pub const VBUS_ABSENT_MV: u16 = 120;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Supply {
    pub usb: bool,
    pub ready: bool,
    /// The power-fail comparator has warned and the power task has not yet
    /// dealt with it.
    pub low: bool,
    pub suspended: bool,
    pub transition: bool,
    pub attached: bool,
}
impl Supply {
    pub fn usable(self) -> bool {
        !self.transition && !self.suspended && !self.low
    }
    pub fn threshold(self) -> u16 {
        if self.usb {
            SYSTEM_USB_MIN_MV
        } else {
            SYSTEM_MIN_MV
        }
    }
    /// `calibrated`: a sealed record is installed. The normal images write
    /// nothing on USB without one, the bench passes true to save it.
    pub fn flash_ok(self, sys: Reading, vbus: Reading, calibrated: bool) -> bool {
        self.usable()
            && if self.usb {
                calibrated && sys.at_least(FLASH_USB_MV) && vbus_ok(vbus)
            } else {
                sys.at_least(FLASH_MV) && !vbus.at_least(VBUS_ABSENT_MV)
            }
    }
    /// Whether a slot would write settings now, as far as two voltages show
    /// it. That is only to know when to ask again: the slot looks at them
    /// itself for every word.
    pub fn store_ok(self, source: Source, sys: Reading, vbus: Reading, calibrated: bool) -> bool {
        (!self.attached || source.keep(vbus)) && self.flash_ok(sys, vbus, calibrated)
    }
    /// On the cell alone: no USB and no power-fail warning. A normal
    /// optical start needs this from its first check to the power edge, and
    /// the lamp for as long as it is lit.
    pub fn on_battery(self) -> bool {
        !self.usb && self.usable()
    }
}
/// What a flash permit saw: the supply and the supply generation, which
/// every edge advances. It covers one word or one erase pulse, and only
/// while both are unchanged. Once the power task has dealt with the edge,
/// USB looks like any steady supply again, so a permit given on battery must
/// not reach a write on USB, where an unsealed image may not write at all.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Grant {
    supply: Supply,
    generation: u32,
}
impl Grant {
    pub const fn new(supply: Supply, generation: u32) -> Self {
        Self { supply, generation }
    }
    pub fn holds(self, live: Supply, generation: u32) -> bool {
        live == self.supply && generation == self.generation && live.usable()
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Source {
    #[default]
    Unknown,
    /// Left: a full connect burst read inside the static window.
    Qualified,
}
impl Source {
    /// One missing or out-of-window reading refuses D+, and so does a
    /// missing calibration: the nominal gain could read 6 % high.
    pub fn qualify(calibrated: bool, readings: [Option<Reading>; CONNECT_SAMPLES]) -> Self {
        if calibrated && readings.iter().all(|v| v.is_some_and(vbus_connects)) {
            Self::Qualified
        } else {
            Self::Unknown
        }
    }
    pub fn keep(self, v: Reading) -> bool {
        self == Self::Qualified && vbus_ok(v)
    }
}

/// The last checks of a session on the cell. No session on USB ends clean:
/// the normal image runs the optics on the cell alone, and every bench
/// session ends as abnormal by design. A plug during a session may move
/// VSYS to the other source and back between two readings, and neither the
/// readings nor the 2.5 V comparator show that dip. So USB in any form, in
/// the supply or on VBUS_MON, refuses the clean record, whatever VSYS reads.
/// The reading of the optical rail proves nothing without a die temperature
/// near the one of the calibration, so that is part of the evidence too.
#[derive(Clone, Copy, Debug)]
pub struct Stop {
    pub supply: Supply,
    /// VBUS_MON before the sensor checks and after the cut.
    pub before: Reading,
    pub after: Reading,
    /// VSYS before the sensor checks and right at the cut.
    pub first: Reading,
    pub last: Reading,
    pub sensor: Reading,
    pub cycles: u32,
    /// The die at the calibration, before the first reading and after the
    /// last one, in 0.25 °C. `None` without a sealed record or a recent
    /// reading.
    pub calibrated_at: Option<i32>,
    pub die: [Option<i32>; 2],
}
/// Bounded by the sample age, the cutoff budget and the overall deadline.
/// Compare elapsed ticks (not absolute times) across TIMER2 wrap.
#[derive(Clone, Copy, Debug)]
pub struct StoreWindow {
    pub sampled: u32,
    pub max_age: u32,
}
impl StoreWindow {
    #[inline(always)]
    pub fn allows(self, now: u32) -> bool {
        now.wrapping_sub(self.sampled) <= self.max_age
    }
}
impl Stop {
    /// The optics ran and were in order up to the cut.
    pub fn valid(self) -> bool {
        self.warranted() && self.sensor.within(SENSOR_MV) && self.quiet()
    }
    /// The start was called off with the sensor supply still down. Only an
    /// absent rail is judged, which needs no gain and no temperature.
    pub fn never_powered(self) -> bool {
        !self.sensor.at_least(SENSOR_OFF_MV) && self.quiet()
    }
    /// The sealed gain held from the first reading to the last.
    pub fn warranted(self) -> bool {
        self.die.into_iter().all(|die| {
            self.calibrated_at
                .zip(die)
                .is_some_and(|(at, now)| holds(at, now, RUN_SPAN))
        })
    }
    /// The supply stayed on the cell alone and held.
    fn quiet(self) -> bool {
        if !self.supply.on_battery()
            || self.supply.attached
            || !self.first.at_least(SYSTEM_MIN_MV)
            || !self.last.at_least(SYSTEM_MIN_MV)
            || self.cycles > 468
        {
            return false;
        }
        // Require a discharged bus on both sides, including before USBDETECTED.
        !self.before.at_least(VBUS_ABSENT_MV)
            && !self.after.at_least(VBUS_ABSENT_MV)
            && self.after.at_most(self.before.floor().saturating_add(20))
    }
    // Invert ceil((ticks + 1) * 100 / 92) + 55 <= finish_us.
    // One tick for quantization, slowest HFINT, 8 us for checks, 2 us
    // for handoff, 45 us for NVMC. Compute both limits before PRIMASK.
    fn hold_limits(self, fresh: Reading) -> Option<(u32, u32)> {
        fn ticks(finish_us: u32) -> Option<u32> {
            let n = finish_us.checked_sub(55)? * 92 / 100;
            Some(n.checked_sub(1)?.min(20_000))
        }
        // VSYS on the cell falls this fast, in µV/µs: the full load until
        // the cut has taken effect, and the steady load from then on.
        let (full, steady) = (3800, 1056);
        if !self.last.at_least(SYSTEM_MIN_MV) {
            return None;
        }
        let at_cut = least_system(self.last.floor()).checked_sub(5 * full)?;
        // Preserve a strict > 2275 mV bound even on exact division. The
        // flash can be written down to 1.7 V. A rail that falls that far
        // meets the power-fail comparator first. NVMC then refuses the word,
        // and the open record locks the next boot.
        // 25 us at 90 mA then 25 mA is a qualification target. The fresh
        // sample must independently cover the full 90 mA to completion.
        let planned = 25 + at_cut.checked_sub(2_275_001 + 25 * full)? / steady;
        let live = least_system(fresh.floor()).checked_sub(2_275_001)? / full;
        Some((ticks(planned)?, ticks(live)?))
    }
    pub fn hold(self, elapsed: u32, fresh: Reading, sample_age: u32) -> bool {
        self.hold_limits(fresh)
            .is_some_and(|(cut, live)| elapsed <= cut && sample_age <= live)
    }
    pub fn store_window(
        self,
        start: u32,
        limit: u32,
        cut: u32,
        sampled: u32,
        fresh: Reading,
    ) -> Option<StoreWindow> {
        let (planned, live) = self.hold_limits(fresh)?;
        Some(StoreWindow {
            sampled,
            max_age: live
                .min(planned.checked_sub(sampled.wrapping_sub(cut))?)
                .min(limit.checked_sub(sampled.wrapping_sub(start))?),
        })
    }
}

#[derive(Default, Debug)]
pub struct Suspend {
    pub asleep: bool,
    clearing: bool,
}
impl Suspend {
    /// Return true until all old evidence has been cleared and read back.
    pub fn observe(&mut self, suspend: bool, resume: bool, sof: bool) -> bool {
        if suspend {
            self.asleep = true;
            self.clearing = true
        }
        if self.clearing {
            if !suspend && !resume && !sof {
                self.clearing = false
            }
            return self.clearing;
        }
        if resume || sof {
            self.asleep = false
        }
        false
    }
}
/// How much lower than a periodic reading the cell may be under load. The
/// input filter averages over several milliseconds, so no reading shows the
/// drop during a radio burst. The figure is for a burst of +8 dBm, more
/// than `TX_POWER_DBM` asks for, and stays until prototypes are measured.
pub const TX_SAG_MV: u16 = 40;
/// The value the warning and the stop judge, M_load: the periodic reading
/// less `TX_SAG_MV` on battery, the reading itself on USB.
pub fn under_load(rest: Option<u16>, usb: bool) -> Option<u16> {
    rest.map(|v| if usb { v } else { v.saturating_sub(TX_SAG_MV) })
}
/// Seconds from one periodic reading to the next, and while `Battery` counts
/// towards empty.
pub const CELL_EVERY_S: u32 = 60;
pub const CELL_RECHECK_S: u32 = 1;
/// The normal image boots, and the lamp lights, only from this reading of
/// the cell on. The gain of this channel is never measured, so the cell then
/// has at least 1.08 V, and one of 1.30 V or more always passes.
pub const FAINT_MV: u16 = 1190;
/// M_load at or below this counts towards empty. The cell then still has
/// over 1.0 V in a radio burst, whatever the errors.
pub const EMPTY_MV: u16 = 1105;
/// The periodic reading on USB below this: no cell is in. The bench drives
/// the optics and saves a calibration only then, see `Holder`.
pub const CELL_ABSENT_MV: u16 = 300;
/// The input of the cell follows through a filter of 9.1 ms per factor of e,
/// 12 ms at most. A cell of 0.7 V or more that has been in for this long
/// always reads `CELL_ABSENT_MV` or more. One of 1.5 V that went in 0.3 ms
/// ago reads 49 mV, so a single reading proves nothing about now, only
/// about this long ago.
pub const CELL_SETTLE_US: u32 = 10_000;
/// While the bench drives the optics it looks at that input this often.
pub const CELL_LOOK_US: u32 = 1_000;
/// What one look at the input of the cell tells the bench.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Holder {
    /// No cell was in `CELL_SETTLE_US` ago.
    Empty,
    /// A cell, or a reading that failed: with a fault in this channel
    /// nobody can tell.
    Taken,
    /// The supply changed meanwhile, so there is no reading at all.
    Unknown,
}
impl Holder {
    /// `reading`: `None` if the supply ended it, `Some(None)` if it failed.
    pub fn judge(reading: Option<Option<Reading>>) -> Self {
        match reading {
            None => Self::Unknown,
            Some(Some(v)) if !v.at_least(CELL_ABSENT_MV) => Self::Empty,
            Some(_) => Self::Taken,
        }
    }
}
#[derive(Default)]
pub struct Battery {
    warn: u8,
    empty: u8,
}

impl Battery {
    /// At least one reading counts towards empty. The next one must follow
    /// after `CELL_RECHECK_S`, so an empty cell stops the half in seconds.
    pub fn doubtful(&self) -> bool {
        self.empty > 0
    }
    /// `mv` is M_load on battery, see `under_load`, and the periodic
    /// reading on USB. Samples below `CELL_ABSENT_MV` on USB denote an
    /// absent cell.
    pub fn update(&mut self, mv: u16, usb: bool) -> Option<u8> {
        self.warn = if mv < FAINT_MV {
            self.warn.saturating_add(1)
        } else {
            0
        };
        self.empty = if !usb && mv <= EMPTY_MV {
            self.empty.saturating_add(1)
        } else {
            0
        };
        if usb && mv < CELL_ABSENT_MV {
            None
        } else if self.empty >= 3 {
            Some(0)
        } else if self.warn >= 3 || (usb && mv < FAINT_MV) {
            Some(5)
        } else {
            Some((mv.saturating_sub(1000) / 5).clamp(6, 100) as u8)
        }
    }
}

/// What the cell is made of, chosen in Omnis Studio. It only changes the
/// number shown: every limit stays with the voltage.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Chemistry {
    #[default]
    NiMh,
    Alkaline,
    Linear,
}
impl Chemistry {
    pub const ALL: [Self; 3] = [Self::NiMh, Self::Alkaline, Self::Linear];
    /// Millivolts and percent, the same as Studio draws.
    const fn curve(self) -> &'static [(u16, u16)] {
        match self {
            Self::NiMh => &[
                (1100, 0),
                (1150, 8),
                (1200, 30),
                (1250, 65),
                (1300, 88),
                (1400, 100),
            ],
            Self::Alkaline => &[
                (1100, 0),
                (1150, 10),
                (1250, 34),
                (1350, 56),
                (1450, 82),
                (1550, 100),
            ],
            Self::Linear => &[(1100, 0), (1500, 100)],
        }
    }
    /// The level to show for what `Battery` has found. It alone decides on
    /// empty, on low and on an absent cell, which stay as they are.
    pub fn level(self, found: Option<u8>, mv: u16) -> Option<u8> {
        if !found.is_some_and(|l| l > 5) {
            return found;
        }
        let rise = self.curve().windows(2).find(|w| mv <= w[1].0);
        let percent = rise.map_or(100, |w| {
            let [(a, x), (b, y)] = [w[0], w[1]].map(|(v, p)| (u32::from(v), u32::from(p)));
            let over = u32::from(mv).saturating_sub(a);
            x + (2 * over * (y - x) + (b - a)) / (2 * (b - a))
        });
        Some(percent.clamp(6, 100) as u8)
    }
}

pub const fn word_fits(slack: u32) -> bool {
    slack >= 45 + 55 + 100
}
pub const fn timely(late: u32) -> bool {
    late <= 100
}

impl Supply {
    // A battery swap under USB is not a supply change. Never ignore
    // removal, a suspended bus or a change in the USB presence level.
    pub fn same_session(self, other: Self) -> bool {
        self.usb == other.usb
            && !self.low
            && !other.low
            && self.suspended == other.suspended
            && !self.transition
            && !other.transition
    }
}

#[derive(Default)]
pub struct Monitor {
    low: bool,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Link {
    Keep,
    Disconnect,
}
impl Monitor {
    /// Two readings in a row below `VBUS_KEEP_MV` drop D+. A missing
    /// reading counts as low.
    pub fn observe(&mut self, source: Source, sample: Option<Reading>, missed: bool) -> Link {
        if missed || sample.is_some_and(|v| !v.at_most(VBUS_MAX_MV)) || source != Source::Qualified
        {
            return Link::Disconnect;
        }
        let low = sample.is_none_or(|v| !v.at_least(VBUS_KEEP_MV));
        let previous = core::mem::replace(&mut self.low, low);
        if low && previous {
            Link::Disconnect
        } else {
            Link::Keep
        }
    }
}

/// A fresh key after USB removal or boot authorizes a battery session, and
/// so does one after the die temperature is back in the range for a start.
#[derive(Default)]
pub struct OpticalGate {
    armed: bool,
    /// A temperature has been read since boot.
    measured: bool,
    /// The last update found the die out of the range.
    far: bool,
}
impl OpticalGate {
    /// `near`: the die permits a start, see `Supervisor::start_range`. Out
    /// of the range no key counts and an earlier one is forgotten, so the
    /// optics never rise by themselves when the die comes back. `activity`
    /// only tells that a key was pressed since the last update, so the
    /// update that finds the die back drops it: the key may have come first.
    /// A key pressed before the first reading after boot, as the one that
    /// woke the half, still counts.
    pub fn update(&mut self, usb: bool, activity: bool, near: Option<bool>) -> bool {
        self.measured |= near.is_some();
        let far = self.measured && near != Some(true);
        let back = core::mem::replace(&mut self.far, far) && !far;
        self.armed = !usb && !far && (self.armed || activity && !back);
        self.armed
    }
}
