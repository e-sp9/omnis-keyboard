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

/// SENS_MON limits for the right optics, inclusive, on calibrated
/// readings. Every check uses them: the rise, the check 10 ms later, the
/// check every 950 ms and the stop. With calibration and use erring
/// independently and in opposite directions, a rail of 1,840 to 1,958 mV
/// always passes, and one at or below 1,700 mV or at or above 2,100 mV is
/// always refused. That holds for a chip and divider up to 25 K away from
/// the calibration, which `calibration::holds` enforces. See
/// `tests/power.rs` for the error model.
pub const SENSOR_MV: (u16, u16) = (1769, 2029);
/// The bench before an optical gain is sealed: the same readings at gain
/// 1.0. Wide enough for a rail of 1,842 to 1,958 mV with every converter
/// and divider tolerance, so that a good board can always be calibrated. A
/// shorted rail and one of 2,240 mV or more are refused. Between that and
/// the 2.2 V limit only the oscilloscope of the bench procedure tells, with
/// no sensor connected. A normal start always needs the sealed gain.
pub const SENSOR_RAW_MV: (u16, u16) = (1729, 2100);
/// SENS_MON below this: the sensor supply is down and discharged.
pub const SENSOR_OFF_MV: u16 = 100;
pub const fn sensor_window(calibrated: bool) -> (u16, u16) {
    if calibrated { SENSOR_MV } else { SENSOR_RAW_MV }
}
/// Tester readings of the optical rail a calibration accepts: 1,842 to
/// 1,958 mV with the tester's 0.1 % + 2 mV and its last digit.
pub const SENSOR_REFERENCE_MV: (u16, u16) = (1838, 1962);

/// VBUS_MON readings without a test load. Every reading of the connect
/// burst and the readings that keep D+ must be at least `VBUS_KEEP_MV`:
/// the board's keep limit, 4,629.8503 mV, rounded up. The board's formula
/// already holds a host and cable of up to 2.500 Ω and up to 0.590 Ω of
/// board and harness. USB flash work, erase included, and the bench pulse
/// use the same window, as the board asks.
pub const VBUS_KEEP_MV: u16 = 4630;
pub const VBUS_MAX_MV: u16 = 5214;
/// Readings in one connect burst.
pub const CONNECT_SAMPLES: usize = 8;
pub fn vbus_ok(v: Reading) -> bool {
    v.within((VBUS_KEEP_MV, VBUS_MAX_MV))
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
/// ends at once and a lit lamp goes dark. The warning comes only later.
pub const SYSTEM_MIN_MV: u16 = 2750;
/// The same on USB. The bench checks the keys on USB only.
pub const SYSTEM_USB_MIN_MV: u16 = 2860;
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
                calibrated && sys.at_least(2781) && vbus_ok(vbus)
            } else {
                sys.at_least(2741) && !vbus.at_least(VBUS_ABSENT_MV)
            }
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
    /// missing calibration: the nominal gain could read 4 % high.
    pub fn qualify(calibrated: bool, readings: [Option<Reading>; CONNECT_SAMPLES]) -> Self {
        if calibrated && readings.iter().all(|v| v.is_some_and(vbus_ok)) {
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
        let worst = |v: u16| u32::from(v.saturating_sub(if v <= 2830 { 31 } else { 34 })) * 1000;
        let at_cut = worst(self.last.floor()).checked_sub(5 * full)?;
        if at_cut < 2_700_000 {
            return None;
        }
        // Preserve a strict > 2360 mV bound even on exact division. A rail
        // that falls that far meets the power-fail comparator first. NVMC
        // then refuses the word, and the open record locks the next boot.
        // 25 us at 90 mA then 25 mA is a qualification target. The fresh
        // sample must independently cover the full 90 mA to completion.
        let planned = 25 + at_cut.checked_sub(2_360_001 + 25 * full)? / steady;
        let live = worst(fresh.floor()).checked_sub(2_360_001)? / full;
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
    /// reading on USB. Samples below 300 mV on USB denote an absent cell.
    pub fn update(&mut self, mv: u16, usb: bool) -> Option<u8> {
        self.warn = if mv < 1150 {
            self.warn.saturating_add(1)
        } else {
            0
        };
        self.empty = if !usb && mv <= 1100 {
            self.empty.saturating_add(1)
        } else {
            0
        };
        if usb && mv < 300 {
            None
        } else if self.empty >= 3 {
            Some(0)
        } else if self.warn >= 3 || (usb && mv < 1150) {
            Some(5)
        } else {
            Some((mv.saturating_sub(1000) / 5).clamp(6, 100) as u8)
        }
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
