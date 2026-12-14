//! All voltages in mV and time intervals in microseconds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Channel {
    System,
    Usb,
    Sensor,
    Battery,
}
impl Channel {
    /// Nominal calibrated full scale for a 12-bit conversion.
    pub fn mv(self, raw: i16) -> Option<u16> {
        let scale: u32 = match self {
            Self::System => 3600,
            Self::Usb => 13366,
            Self::Sensor => 4600,
            Self::Battery => 1802,
        };
        (-32..4095)
            .contains(&raw)
            .then(|| ((raw.max(0) as u32 * scale + 2048) / 4096) as u16)
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Supply {
    pub usb: bool,
    pub ready: bool,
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
                sys >= 2781 && (4626..=5214).contains(&vbus)
            } else {
                sys >= 2741 && vbus < 120
            }
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Source {
    #[default]
    Unknown,
    Regulated,
    Bounded,
    // USB inserted while running on battery. No D+ and no test load.
    Detached,
    // Timed close with a stable USB rail, no D+ and a live battery backup.
    BatteryBacked,
}
impl Source {
    /// Separate an acceptable USB attach test from proof of a dropout slope.
    pub fn measure(idle: u16, loaded: u16, recovered: u16) -> Self {
        if loaded < 4500
            || recovered < 4626
            || loaded > idle
            || idle > 5214
            || recovered > 5214
            || u32::from(idle - loaded) * 1000 > u32::from(loaded) * 30
        {
            return Self::Unknown;
        }
        match (idle < 4786, loaded < 4786) {
            (true, true) => Self::Bounded,
            (false, false) => Self::Regulated,
            _ => Self::Unknown,
        }
    }
    pub fn keep(self, mv: u16) -> bool {
        (4626..=5214).contains(&mv)
            && match self {
                Self::Bounded => true,
                Self::Regulated => mv >= 4786,
                Self::Unknown | Self::Detached | Self::BatteryBacked => false,
            }
    }
    pub fn start(self, s: Supply, mv: u16) -> bool {
        s.usable()
            && (!s.attached || (s.usb && self == Self::Bounded && self.keep(mv) && mv >= 4919))
    }
}

/// Snapshot at stop acceptance. No sample from before a test-load release is eligible.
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
        let backed = self.source == Source::BatteryBacked;
        if self.supply.transition
            || self.first < 2731
            || self.last
                < if backed {
                    2750
                } else {
                    self.supply.threshold()
                }
            || self.cycles > 468
            || !(1750..=2050).contains(&self.sensor)
        {
            return false;
        }
        if backed {
            // This is never a startup authorization. The host has waited a
            // full second and observed two stable readings before this stop.
            return self.supply.usb
                && !self.supply.attached
                && self.supply.pf_high
                && !self.supply.suspended
                && self.age <= 5279
                && (3400..=5214).contains(&self.before)
                && (3400..=5214).contains(&self.after)
                && self.before.abs_diff(self.after) <= 20
                && self.previous.is_some_and(|v| {
                    (3400..=5214).contains(&v)
                        && v.abs_diff(self.before) <= 20
                        && v.abs_diff(self.after) <= 20
                });
        }
        if self.supply.usb {
            (matches!(self.source, Source::Regulated | Source::Bounded)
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
        let pre = if self.supply.usb && self.source != Source::BatteryBacked {
            25760
        } else {
            3800
        };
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
    Retry,
    Disconnect,
}
impl Monitor {
    pub fn observe(&mut self, source: Source, sample: Option<u16>, missed: bool) -> Link {
        if missed || sample.is_some_and(|v| v > 5214) || source == Source::Unknown {
            return Link::Disconnect;
        }
        let v = sample.unwrap_or(0);
        let low = v < 4626;
        let previous = core::mem::replace(&mut self.low, low);
        if low && previous {
            Link::Disconnect
        } else if !low && source == Source::Regulated && v < 4786 {
            Link::Retry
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
