//! All voltages in mV and time intervals in microseconds.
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
    pub fn mv(self, raw: i16) -> Option<u16> {
        let (num, den): (u32, u32) = match self {
            Self::System => (3600, 1),
            Self::Usb => (13366, 1),
            Self::Sensor => (600 * SENSOR_DIVIDER.1, SENSOR_DIVIDER.0),
            Self::Battery => (1802, 1),
        };
        (-32..4095)
            .contains(&raw)
            .then(|| ((raw.max(0) as u32 * num + den * 2048) / (den * 4096)) as u16)
    }
    /// SAADC acquisition time in µs. The battery input has no buffer, so
    /// its divider and series resistor, about 38.0 kΩ, need 10 µs.
    pub const fn acquisition_us(self) -> u8 {
        match self {
            Self::System | Self::Usb => 3,
            Self::Battery => 10,
            Self::Sensor => 20,
        }
    }
}
/// VBUS_MON readings without a test load. Every reading of the connect
/// burst and the readings that keep D+ must be at least `VBUS_KEEP_MV`.
/// USB flash work and the bench pulse use the same window.
pub const VBUS_KEEP_MV: u16 = 4630;
pub const VBUS_MAX_MV: u16 = 5214;
/// Readings in one connect burst.
pub const CONNECT_SAMPLES: usize = 8;
/// A sensor start while D+ is attached needs this reading or more.
pub const SENSOR_START_MV: u16 = 4839;
pub fn vbus_ok(mv: u16) -> bool {
    (VBUS_KEEP_MV..=VBUS_MAX_MV).contains(&mv)
}

/// POWER.POFCON per side. The left has no PF_N, so the 2.5 V comparator
/// (`POF_MV`, ±5 %) stops NVMC writes below it. The right keeps it off:
/// PF_N starts its stop, and the stop record may finish down to 2.360 V.
pub const fn pofcon(right: bool) -> u32 {
    if right { 0 } else { 1 | 12 << 1 }
}
pub const POF_MV: (u16, u16) = (2375, 2625);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Supply {
    pub usb: bool,
    pub ready: bool,
    /// PF_N is high. Always true on the left, which has no PF_N.
    pub pf_high: bool,
    pub suspended: bool,
    pub transition: bool,
    pub attached: bool,
}
impl Supply {
    pub fn usable(self) -> bool {
        !self.transition && !self.suspended && (self.usb || self.pf_high)
    }
    pub fn threshold(self) -> u16 {
        if self.usb { 2860 } else { 2750 }
    }
    pub fn flash_ok(self, sys: u16, vbus: u16) -> bool {
        self.usable()
            && if self.usb {
                sys >= 2781 && vbus_ok(vbus)
            } else {
                sys >= 2741 && vbus < 120
            }
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Source {
    #[default]
    Unknown,
    /// Left: a full connect burst read inside the static window.
    Qualified,
    // USB inserted while running on battery. No D+.
    Detached,
}
impl Source {
    /// One missing or out-of-window reading refuses D+.
    pub fn qualify(readings: [Option<u16>; CONNECT_SAMPLES]) -> Self {
        if readings.iter().all(|v| v.is_some_and(vbus_ok)) {
            Self::Qualified
        } else {
            Self::Unknown
        }
    }
    pub fn keep(self, mv: u16) -> bool {
        self == Self::Qualified && vbus_ok(mv)
    }
    pub fn start(self, s: Supply, mv: u16) -> bool {
        s.usable() && (!s.attached || (s.usb && self.keep(mv) && mv >= SENSOR_START_MV))
    }
}

/// Snapshot at stop acceptance.
#[derive(Clone, Copy, Debug)]
pub struct Stop {
    pub supply: Supply,
    pub source: Source,
    pub previous: Option<u16>,
    pub age: u32,
    pub before: u16,
    pub after: u16,
    pub first: u16,
    pub last: u16,
    pub sensor: u16,
    pub cycles: u32,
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
    pub fn valid(self) -> bool {
        if self.supply.transition
            || self.first < 2731
            || self.last < self.supply.threshold()
            || self.cycles > 468
            || !(1750..=2050).contains(&self.sensor)
        {
            return false;
        }
        if self.supply.usb {
            (self.source == Source::Qualified
                || (self.source == Source::Detached
                    && !self.supply.attached
                    && self.supply.pf_high))
                && (!self.supply.attached || self.supply.ready)
                && self.age <= 5279
                && self.first >= 3146
                && self.last >= 3146
                && self.previous.is_some_and(|v| (4834..=5214).contains(&v))
                && (4834..=5214).contains(&self.before)
                && (4834..=5214).contains(&self.after)
        } else {
            // Require a discharged bus on both sides, including before USBDETECTED.
            self.before < 120 && self.after < 120 && self.after <= self.before.saturating_add(20)
        }
    }
    // Invert ceil((ticks + 1) * 100 / 92) + 55 <= finish_us.
    // One tick for quantization, slowest HFINT, 8 us for checks, 2 us
    // for handoff, 45 us for NVMC. Compute both limits before PRIMASK.
    fn hold_limits(self, fresh: u16) -> Option<(u32, u32)> {
        fn ticks(finish_us: u32) -> Option<u32> {
            let n = finish_us.checked_sub(55)? * 92 / 100;
            Some(n.checked_sub(1)?.min(20_000))
        }
        let battery = !self.supply.usb || self.supply.pf_high;
        let (full, steady) = if battery { (3800, 1056) } else { (25760, 7156) };
        let worst = |v: u16| u32::from(v.saturating_sub(if v <= 2830 { 31 } else { 34 })) * 1000;
        let pre = if self.supply.usb { 25760 } else { 3800 };
        let at_cut = worst(self.last).checked_sub(5 * pre)?;
        if at_cut < 2_700_000 {
            return None;
        }
        // Preserve a strict > 2360 mV bound even on exact division.
        // 25 us at 90 mA then 25 mA is a qualification target. The fresh
        // sample must independently cover the full 90 mA to completion.
        let planned = 25 + at_cut.checked_sub(2_360_001 + 25 * full)? / steady;
        let live = worst(fresh).checked_sub(2_360_001)? / full;
        Some((ticks(planned)?, ticks(live)?))
    }
    pub fn hold(self, elapsed: u32, fresh: u16, sample_age: u32) -> bool {
        self.hold_limits(fresh)
            .is_some_and(|(cut, live)| elapsed <= cut && sample_age <= live)
    }
    pub fn store_window(
        self,
        start: u32,
        limit: u32,
        cut: u32,
        sampled: u32,
        fresh: u16,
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
#[derive(Default)]
pub struct Battery {
    warn: u8,
    empty: u8,
}

impl Battery {
    /// Samples below 300 mV on USB denote an absent cell.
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
            && (self.usb || self.pf_high == other.pf_high)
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
    /// reading counts as low. The status lamp keeps its own count of the
    /// same readings, see `light::BusWatch`, and goes dark before D+ acts
    /// on them.
    pub fn observe(&mut self, source: Source, sample: Option<u16>, missed: bool) -> Link {
        if missed || sample.is_some_and(|v| v > VBUS_MAX_MV) || source != Source::Qualified {
            return Link::Disconnect;
        }
        let low = sample.is_none_or(|v| v < VBUS_KEEP_MV);
        let previous = core::mem::replace(&mut self.low, low);
        if low && previous {
            Link::Disconnect
        } else {
            Link::Keep
        }
    }
}

/// A fresh key after USB removal or boot authorizes a battery session.
#[derive(Default)]
pub struct OpticalGate {
    armed: bool,
}
impl OpticalGate {
    pub fn update(&mut self, usb: bool, activity: bool) -> bool {
        self.armed = !usb && (self.armed || activity);
        self.armed
    }
}
