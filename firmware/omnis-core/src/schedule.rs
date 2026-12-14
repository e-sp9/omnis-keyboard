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
