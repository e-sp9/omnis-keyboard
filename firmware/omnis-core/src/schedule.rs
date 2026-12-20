//! Timeslot retries and SWD diagnostics. Times are wrapping RTC microseconds.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Priority {
    Normal,
    High,
}

pub struct SlotPolicy {
    priority: Priority,
    deferred: Option<u32>,
}

impl SlotPolicy {
    pub const NEW: Self = Self {
        priority: Priority::Normal,
        deferred: None,
    };

    pub fn request(&mut self, now: u32) -> Option<Priority> {
        if self.deferred.is_some_and(|t| now.wrapping_sub(t) < 40_000) {
            return None;
        }
        self.deferred = None;
        Some(self.priority)
    }

    pub fn denied(&mut self) {
        self.priority = Priority::High
    }

    pub fn completed(&mut self, now: u32, deferred: bool) {
        self.priority = Priority::Normal;
        self.deferred = deferred.then_some(now);
    }
}

#[repr(u32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Pending {
    Start = 1,
    Store = 2,
    Rotate = 3,
}

#[derive(Default)]
pub struct Stall {
    job: Option<Pending>,
    since: u32,
    stalled: bool,
}

impl Stall {
    /// Call with None at each completed operation, including rotation steps.
    pub fn observe(&mut self, job: Option<Pending>, now: u32) -> u32 {
        if self.job != job {
            self.job = job;
            self.since = now;
            self.stalled = false
        }
        if let Some(job) = job {
            self.stalled |= now.wrapping_sub(self.since) >= 5_000_000;
            if self.stalled {
                return job as u32;
            }
        }
        0
    }
}

/// A settings request refused at its supply checks, including the left's
/// power-fail warning, runs again in a later slot, but not without end.
/// After `STORE_REFUSED_US` of refusals, and at least `STORE_REFUSED_MIN`
/// of them, or after `STORE_REFUSED_MAX`, it fails, so that System OFF may
/// follow. Waiting for a dark lamp is not a refusal. The next request
/// starts a new count.
pub const STORE_REFUSED_US: u32 = 2_000_000;
pub const STORE_REFUSED_MIN: u16 = 3;
pub const STORE_REFUSED_MAX: u16 = 50;
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Refusals {
    first: Option<u32>,
    count: u16,
}
impl Refusals {
    /// Count one refusal at `now`. True: give the request up.
    pub fn refused(&mut self, now: u32) -> bool {
        let first = *self.first.get_or_insert(now);
        self.count = self.count.saturating_add(1);
        self.count >= STORE_REFUSED_MAX
            || (self.count >= STORE_REFUSED_MIN && now.wrapping_sub(first) >= STORE_REFUSED_US)
    }
}
