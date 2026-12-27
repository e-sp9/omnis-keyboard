//! What the central makes of the keys, the drum and the ball, in the order
//! they happened. The drum drives a virtual flywheel, and the ball scrolls
//! while Nav is held. Pointer output waits here rather than in RMK's queue,
//! so a brake can still take back what the host has not been sent.
//! Times are wrapping milliseconds.
use crate::input::{Emit, Layout, NAV, SHIFT};

/// Period at which the flywheel makes steps, a little longer than the 15 ms
/// connection interval that RMK asks Apple hosts for. Steps that had to wait
/// go out as soon as the queue is empty, so two reports may be closer.
pub const TICK: u32 = 16;
/// Notches at most this far apart belong to a flick. Deliberate steps, also
/// brisk ones, are slower. Only the speed above this one counts, so a coast
/// starts from zero: the first step of it takes notches 30 ms apart, or
/// 25 ms sideways.
pub const FLICK: u32 = 40;
/// Intervals of a flick in a row before the flywheel takes up speed, so
/// three quick notches are still exactly three steps.
pub const RUN: u8 = 3;
/// No notch counts as faster than this, whatever the timing jitter.
const FASTEST: u32 = 8;
/// To turn back, the drum has to stop and cross the whole closed stretch of
/// contact A. A notch the other way sooner than this is contact bounce.
const BOUNCE: u32 = 5;
/// A coast that was held up this long is over. It never catches up.
const STALE: u32 = 100;
/// Look again this soon whether the host's queue has emptied.
const RESEND: u32 = 2;

/// One step. The flywheel counts in 1/65,536 of it.
const ONE: u32 = 1 << 16;
/// Part of the speed lost per tick: a time constant of 24 * 16 ms = 384 ms.
const DECAY: u32 = 24;
/// Below one step per 8 ticks (128 ms) the wheel stands still.
const REST: u32 = ONE / 8;
/// Fastest coast in steps per tick: 3 up and down, 1.25 sideways. From
/// there it takes 1.2 s and 0.9 s to stop.
const FULL: [u32; 2] = [3 * ONE, 5 * ONE / 4];
/// Quarters of the speed above `FLICK` that one notch adds, up and down and
/// sideways.
const PUSH: [u32; 2] = [6, 3];

/// Counts of the ball per step: 1.35 mm of its surface at the default
/// 1,200 cpi of the PMW3610 (RES_STEP resets to 0x86, 6 * 200 cpi).
pub const BALL_STEP: i32 = 64;
/// Motion reaches the central later than a key: the right hand collects it
/// for 8 ms and sends it every 8 ms, and the link adds up to 7.5 ms. Until
/// then after Nav is released, it still belongs to the scroll.
const LAG: u32 = 25;
/// Counts or steps that may wait for the host, as many as one event can hold.
const WAITING: i32 = 1 << 15;
/// Most of either that one report holds. The report descriptor of RMK 0.9.0
/// says -127 to 127, so -128 is not a value.
const REPORT: i32 = 127;

/// Motion for the host, signed as HID defines it: right, down, wheel away
/// from the user (up) and pan right are positive.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Report {
    pub x: i8,
    pub y: i8,
    pub wheel: i8,
    pub pan: i8,
}

/// The layout names a scroll by its key code. RMK 0.9.0 sends the codes of
/// wheel up and down with the wrong sign (rmk issue 1383, fixed later), so
/// they stop here and leave as a `Report`.
fn scroll(code: u8) -> Option<(usize, i32)> {
    Some(match code {
        0xd9 => (WHEEL, 1),
        0xda => (WHEEL, -1),
        0xdb => (PAN, -1),
        0xdc => (PAN, 1),
        _ => return None,
    })
}
const WHEEL: usize = 0;
const PAN: usize = 1;

#[derive(Default)]
struct Flywheel {
    way: (usize, i32),
    last: Option<u32>,
    run: u8,
    speed: u32,
    part: u32,
    /// The flywheel has made a step since the last notch.
    ahead: bool,
    ticked: u32,
}
impl Flywheel {
    fn stop(&mut self) {
        *self = Self::default()
    }
    /// True if this notch is a step of its own, false if the flywheel has
    /// already run ahead of it.
    fn notch(&mut self, way: (usize, i32), now: u32) -> bool {
        if way != self.way {
            self.stop();
            self.way = way
        }
        let gap = self
            .last
            .replace(now)
            .map_or(u32::MAX, |t| now.wrapping_sub(t));
        let ahead = core::mem::take(&mut self.ahead);
        if gap > FLICK {
            self.run = 0;
            return true;
        }
        self.run = self.run.saturating_add(1);
        if self.run >= RUN || self.speed != 0 {
            let over = TICK * ONE / gap.max(FASTEST) - TICK * ONE / FLICK;
            let speed = (self.speed + over * PUSH[way.0] / 4).min(FULL[way.0]);
            if self.speed == 0 {
                self.ticked = now
            }
            self.speed = if speed < REST { 0 } else { speed }
        }
        if !ahead {
            // The drum leads. The flywheel's next step counts from here.
            self.part = 0
        }
        !ahead
    }
    fn tick(&mut self, now: u32) -> i32 {
        let mut steps = 0;
        while self.speed != 0 {
            let late = now.wrapping_sub(self.ticked).cast_signed();
            if late < TICK.cast_signed() {
                break;
            }
            if late > STALE.cast_signed() {
                self.stop();
                break;
            }
            self.ticked = self.ticked.wrapping_add(TICK);
            self.part += self.speed;
            steps += (self.part / ONE).cast_signed() * self.way.1;
            self.part %= ONE;
            self.speed -= self.speed / DECAY;
            if self.speed < REST {
                self.speed = 0;
                self.part = 0
            }
        }
        self.ahead |= steps != 0;
        steps
    }
}

fn wait(v: &mut i32, more: i32) {
    *v = v.saturating_add(more).clamp(-WAITING, WAITING)
}

#[derive(Default)]
pub struct Controls {
    layout: Layout,
    wheel: Flywheel,
    /// The last notch of the drum, whatever it did.
    turned: Option<(i8, u32)>,
    /// Counts of the ball short of a step. They are not a scroll yet.
    rest: [i32; 2],
    /// When Nav gave the ball back to the cursor.
    released: Option<u32>,
    /// What waits for the host. The hand has made the counts of `cursor` and
    /// the `steps` of ball and drum, so only a new host takes them back.
    cursor: [i32; 2],
    steps: [i32; 2],
    /// Steps of the turning flywheel and of the notches that push it on.
    /// They wait as well, but a brake stops them.
    coasted: [i32; 2],
}
impl Controls {
    fn coasting(&self) -> bool {
        self.wheel.speed != 0 || self.coasted != [0; 2]
    }
    /// Stop coasting, together with the steps of it still waiting.
    pub fn brake(&mut self) {
        self.wheel.stop();
        self.coasted = [0; 2]
    }
    /// The output has changed: nothing meant for the old host may follow, not
    /// even a fraction of a step. What the hands are doing stays: keys held,
    /// and the times of the last notch and of the release of Nav.
    pub fn discard(&mut self) {
        self.brake();
        self.rest = [0; 2];
        self.cursor = [0; 2];
        self.steps = [0; 2]
    }
    /// Nav turns the ball from the cursor to scrolling and back. A fraction of
    /// a step ends there. Whole steps and counts still go out.
    fn change(&mut self, now: u32, change: impl FnOnce(&mut Layout)) {
        let nav = self.layout.down(NAV);
        change(&mut self.layout);
        if nav != self.layout.down(NAV) {
            self.rest = [0; 2];
            self.released = nav.then_some(now)
        }
    }
    /// Every key pressed is a brake. A key held since before is not.
    pub fn key(&mut self, k: u8, down: bool, now: u32, out: Emit) {
        if down {
            self.brake()
        }
        self.change(now, |l| l.event(k, down, now, out))
    }
    pub fn release_right(&mut self, now: u32, out: Emit) {
        self.change(now, |l| l.release_right(out))
    }
    /// One notch from the decoder. The layout says what it means.
    pub fn dial(&mut self, turn: i8, now: u32, out: Emit) {
        let back = self
            .turned
            .filter(|&(t, _)| t == -turn)
            .map(|(_, at)| now.wrapping_sub(at));
        if turn == 0 || back.is_some_and(|gap| gap < BOUNCE) {
            return;
        }
        self.turned = Some((turn, now));
        if back.is_some() && self.coasting() {
            // The notch that stops a coast does nothing else.
            return self.brake();
        }
        let mut way = None;
        self.layout.dial(turn, &mut |e| match scroll(e.code) {
            Some(w) => way = Some(w),
            None => out(e),
        });
        let Some(way) = way else { return };
        // The axis changes under a coast. With any key but Shift held, a
        // notch may zoom or extend a selection, so none drives the flywheel.
        if way.0 != self.wheel.way.0 || !self.layout.only(SHIFT) {
            self.brake()
        }
        if self.wheel.notch(way, now) {
            let steps = if self.wheel.speed == 0 {
                &mut self.steps
            } else {
                &mut self.coasted
            };
            wait(&mut steps[way.0], way.1)
        }
    }
    /// Relative counts of the ball, right and down positive.
    pub fn ball(&mut self, x: i16, y: i16, now: u32) {
        if !self.layout.down(NAV) {
            if self.released.is_some_and(|t| now.wrapping_sub(t) < LAG) {
                return;
            }
            self.released = None;
            self.layout.motion(now);
            for (v, d) in self.cursor.iter_mut().zip([x, y]) {
                wait(v, d.into())
            }
            return;
        }
        // Scrolling is not pointing: J, K and L stay letters after it.
        self.layout.still();
        // Rolling towards the hand scrolls down, like the drum.
        for (axis, d) in [(WHEEL, -i32::from(y)), (PAN, i32::from(x))] {
            let sum = self.rest[axis] + d;
            self.rest[axis] = sum % BALL_STEP;
            wait(&mut self.steps[axis], sum / BALL_STEP)
        }
    }
    pub fn tick(&mut self, now: u32, out: Emit) {
        self.layout.tick(now, out);
        let axis = self.wheel.way.0;
        let steps = self.wheel.tick(now);
        wait(&mut self.coasted[axis], steps)
    }
    /// Milliseconds until `tick` or `take` has something to do. None: only
    /// an input can change anything, so no timer has to run.
    pub fn wait(&self, now: u32) -> Option<u32> {
        let coast = (self.wheel.speed != 0)
            .then(|| TICK.saturating_sub(now.wrapping_sub(self.wheel.ticked)));
        let waiting = [self.cursor, self.steps, self.coasted] != [[0; 2]; 3];
        let send = waiting.then_some(RESEND);
        [self.layout.wait(now), coast, send]
            .into_iter()
            .flatten()
            .min()
    }
    /// The motion to send now, if any. What one report cannot hold stays for
    /// the next, and `wait` asks for that.
    pub fn take(&mut self) -> Option<Report> {
        fn part(v: &mut i32) -> i32 {
            let part = (*v).clamp(-REPORT, REPORT);
            *v -= part;
            part
        }
        let [x, y] = self.cursor.each_mut().map(|v| part(v) as i8);
        let mut scroll = |axis: usize| {
            // The hand's own steps go first. A brake may take back the rest.
            let sum = part(&mut (self.steps[axis] + self.coasted[axis]));
            self.coasted[axis] -= sum - part(&mut self.steps[axis]);
            sum as i8
        };
        let report = Report {
            x,
            y,
            wheel: scroll(WHEEL),
            pan: scroll(PAN),
        };
        (report != Report::default()).then_some(report)
    }
    /// Speed of the flywheel in 1/65,536 steps per tick, and its fraction
    /// of a step.
    pub fn coast(&self) -> (u32, u32) {
        (self.wheel.speed, self.wheel.part)
    }
    /// Counts of the ball kept towards the next step, wheel and pan.
    pub fn ball_rest(&self) -> [i32; 2] {
        self.rest
    }
}
