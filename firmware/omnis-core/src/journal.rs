//! Two-page append-only optical interlock. Never elect a page by generation.
pub const WORDS: usize = 1024;
pub const START: u32 = 0x5354_4152;
pub const END: u32 = 0x0000_ffff;
pub const CHECK: u32 = 0xffff_0000;
const MAGIC: u32 = 0x4f4d_4e49;
const COMMIT: u32 = 0xc3c3_3c3c;
const BLANK: u32 = u32::MAX;
pub const ERASE_STEPS: usize = 45; // One fresh voltage check per 2 ms pulse.
pub const CAPACITY: usize = (WORDS - 4) / 3;

pub trait Flash {
    fn word(&self, index: usize) -> u32;
    /// Only start with fresh voltage, enough monitor slack and a stable clock.
    fn permit(&mut self, erase: bool) -> bool;
    fn program(&mut self, index: usize, value: u32) -> bool;
    fn erase_2ms(&mut self, page: usize) -> bool;
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Page {
    Blank,
    Committed,
    Invalid,
}
fn header(f: &impl Flash, p: usize) -> bool {
    f.word(p) == MAGIC && f.word(p + 1) == !f.word(p + 2)
}
fn erased(f: &impl Flash, p: usize) -> bool {
    (p..p + WORDS).all(|i| f.word(i) == BLANK)
}
pub fn classify(f: &impl Flash, p: usize) -> Page {
    if erased(f, p) {
        Page::Blank
    } else if header(f, p) && f.word(p + 3) == COMMIT {
        Page::Committed
    } else {
        Page::Invalid
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Boot {
    Locked,
    Rotate,
    Ready(usize),
}
pub fn boot(f: &impl Flash, reset_ok: bool) -> Boot {
    if !reset_ok {
        return Boot::Locked;
    }
    let p = match (classify(f, 0), classify(f, WORDS)) {
        (Page::Committed, Page::Blank) => 0,
        (Page::Blank, Page::Committed) => WORDS,
        _ => return Boot::Locked,
    };
    for n in 0..CAPACITY {
        let i = p + 4 + n * 3;
        if f.word(i) == BLANK {
            if (i..p + WORDS).any(|j| f.word(j) != BLANK) {
                return Boot::Locked;
            }
            return if CAPACITY - n < 16 {
                Boot::Rotate
            } else {
                Boot::Ready(i)
            };
        }
        if [f.word(i), f.word(i + 1), f.word(i + 2)] != [START, END, CHECK] {
            return Boot::Locked;
        }
    }
    Boot::Rotate
}

pub fn append(f: &mut impl Flash, i: usize, v: u32) -> bool {
    i < 2 * WORDS && f.word(i) == BLANK && f.program(i, v) && f.word(i) == v
}

#[derive(Debug, PartialEq, Eq)]
pub enum Step {
    Wait,
    Advanced,
    Complete,
    Failed,
}
/// Created only by a physical service gesture or after a clean, nearly full page.
pub struct Rotation {
    new: usize,
    generation: u32,
    step: usize,
}
impl Rotation {
    pub fn begin(f: &impl Flash, manual: bool) -> Option<Self> {
        if !manual && boot(f, true) != Boot::Rotate {
            return None;
        }
        // A resumable header must never contain any attempted session.
        let pending = |p| header(f, p) && (p + 3..p + WORDS).all(|i| f.word(i) == BLANK);
        let (new, step) = match (pending(0), pending(WORDS)) {
            (true, true) => return None,
            (true, false) => (0, 3),
            (false, true) => (WORDS, 3),
            _ if erased(f, 0) => (0, 0),
            _ if erased(f, WORDS) => (WORDS, 0),
            _ => return None,
        };
        let generation = if step == 3 {
            f.word(new + 1)
        } else {
            f.word(WORDS - new + 1).wrapping_add(1)
        };
        Some(Self {
            new,
            generation,
            step,
        })
    }
    pub fn advance(&mut self, f: &mut impl Flash) -> Step {
        let old = WORDS - self.new;
        let end = 3 + ERASE_STEPS;
        if self.step > end {
            return Step::Complete;
        }
        if self.step == end && !erased(f, old) {
            return Step::Failed;
        }
        if !f.permit((3..end).contains(&self.step)) {
            return Step::Wait;
        }
        let ok = match self.step {
            0..=2 => append(
                f,
                self.new + self.step,
                [MAGIC, self.generation, !self.generation][self.step],
            ),
            i if i == end => append(f, self.new + 3, COMMIT),
            _ => f.erase_2ms(old),
        };
        if !ok {
            // A rejected store did not change the page. Keep the same step,
            // even when writing GEN or GEN_INV. A torn word is not retryable.
            if self.step < 3 && f.word(self.new + self.step) == BLANK
                || self.step == end && f.word(self.new + 3) == BLANK
                || (3..end).contains(&self.step)
            {
                return Step::Wait;
            }
            return Step::Failed;
        }
        self.step += 1;
        if self.step > end {
            Step::Complete
        } else {
            Step::Advanced
        }
    }
}
