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
        (0..4095)
            .contains(&raw)
            .then(|| ((raw as u32 * scale + 2048) / 4096) as u16)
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
                Self::Unknown => false,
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
            self.source == Source::Bounded
                && self.supply.ready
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
    /// After cutoff: conservative loss rates in uV/us, rounded up.
    /// The 5 us before cutoff are budgeted separately. Allow the entire
    /// remaining word, handoff and IRQ allowance even on a late sample.
    pub fn hold(self, elapsed: u32, remaining: u32, irq: u32) -> bool {
        let (loss, uncertainty) = if self.supply.usb {
            (25760u64, 34)
        } else {
            (3800, 31)
        };
        let initial = u64::from(self.last.saturating_sub(uncertainty)) * 1000;
        let at_cut = initial.saturating_sub(5 * loss);
        at_cut >= 2_700_000
            && at_cut
                .saturating_sub(loss * (u64::from(elapsed) + u64::from(remaining) + u64::from(irq)))
                > 2_360_000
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
