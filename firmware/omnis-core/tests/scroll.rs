//! The drum's flywheel and scrolling with the ball, driven the way the
//! device drives them: input as it comes, and a timer only when asked for.
use omnis_core::{input::*, pins::position, scroll::*};

const PUSH: i8 = -1;
const PULL: i8 = 1;
const UP: (i32, i32) = (1, 0);
const DOWN: (i32, i32) = (-1, 0);

#[derive(Default)]
struct Rig {
    c: Controls,
    start: u32,
    /// Time since the start.
    at: u32,
    sent: Vec<(u32, Report)>,
    keys: Vec<(u8, bool)>,
    /// How often the timer ran.
    timers: u32,
    /// RMK's queue still holds the last report.
    busy: bool,
    /// RMK sends to another host than before.
    moved: bool,
}
impl Rig {
    fn new(start: u32) -> Self {
        Self {
            start,
            ..Default::default()
        }
    }
    fn act(&mut self, f: impl FnOnce(&mut Controls, u32, &mut dyn FnMut(Edge))) {
        let now = self.start.wrapping_add(self.at);
        let keys = &mut self.keys;
        let mut emit = |e: Edge| keys.push((e.code, e.down));
        if core::mem::take(&mut self.moved) {
            self.c.discard()
        }
        f(&mut self.c, now, &mut emit);
        self.c.tick(now, &mut emit);
        if !self.busy
            && let Some(r) = self.c.take()
        {
            self.sent.push((self.at, r))
        }
    }
    fn until(&mut self, at: u32) {
        while let Some(ms) = self.c.wait(self.start.wrapping_add(self.at)) {
            assert!(ms > 0, "a timer that does nothing");
            if self.at + ms > at {
                break;
            }
            self.at += ms;
            self.timers += 1;
            assert!(self.timers < 100_000);
            self.act(|_, _, _| ())
        }
        self.at = at
    }
    fn pass(&mut self, ms: u32) {
        self.until(self.at + ms)
    }
    fn key(&mut self, k: u8, down: bool) {
        self.act(|c, now, out| c.key(k, down, now, out))
    }
    fn notch(&mut self, turn: i8) {
        self.act(|c, now, out| c.dial(turn, now, out))
    }
    fn ball(&mut self, x: i16, y: i16) {
        self.act(|c, now, _| c.ball(x, y, now))
    }
    /// Notches `gap` apart, the first one now.
    fn turn(&mut self, turn: i8, notches: u32, gap: u32) {
        for i in 0..notches {
            if i > 0 {
                self.pass(gap)
            }
            self.notch(turn)
        }
    }
    /// Steps up and to the right sent after `at`.
    fn steps(&self, at: u32) -> (i32, i32) {
        let late = self.sent.iter().filter(|s| s.0 > at);
        late.fold((0, 0), |(w, p), (_, r)| {
            (w + i32::from(r.wheel), p + i32::from(r.pan))
        })
    }
    fn all_steps(&self) -> (i32, i32) {
        let (w, p) = self.steps(0);
        let first = self.sent.iter().filter(|s| s.0 == 0);
        first.fold((w, p), |(w, p), (_, r)| {
            (w + i32::from(r.wheel), p + i32::from(r.pan))
        })
    }
    fn at_rest(&self) -> bool {
        self.c.coast() == (0, 0) && self.c.wait(self.start.wrapping_add(self.at)).is_none()
    }
    /// Motion of the cursor sent so far, right and down.
    fn cursor(&self) -> (i32, i32) {
        self.sent.iter().fold((0, 0), |(x, y), (_, r)| {
            (x + i32::from(r.x), y + i32::from(r.y))
        })
    }
    /// Run until nothing is left to do. Time from here to the last report.
    fn settle(&mut self) -> u32 {
        let from = self.at;
        self.pass(10_000);
        assert!(self.at_rest());
        self.sent.last().map_or(0, |s| s.0.saturating_sub(from))
    }
}
fn flick(gap: u32) -> Rig {
    let mut r = Rig::new(0);
    r.turn(PULL, 5, gap);
    r
}

#[test]
fn slow_notches_are_single_steps_without_any_coast() {
    let mut r = Rig::new(0);
    for i in 0..10 {
        r.until(i * 100);
        r.notch(PULL);
        assert_eq!(r.c.coast(), (0, 0));
        assert!(r.at_rest());
    }
    r.settle();
    let down = Report {
        wheel: -1,
        ..Default::default()
    };
    let expected: Vec<_> = (0..10).map(|i| (i * 100, down)).collect();
    assert_eq!(r.sent, expected);
    assert_eq!(r.timers, 0);
}
#[test]
fn deliberate_and_short_turns_never_coast() {
    // Steady turning, however long, down to a notch every 41 ms.
    for gap in FLICK + 1..=200 {
        let mut r = Rig::new(0);
        r.turn(PUSH, 30, gap);
        assert_eq!(r.settle(), 0, "{gap}");
        assert_eq!((r.sent.len(), r.all_steps()), (30, (30, 0)), "{gap}");
    }
    // One, two or three notches, however fast.
    for notches in 1..=u32::from(RUN) {
        for gap in 1..=FLICK {
            let mut r = Rig::new(0);
            r.turn(PUSH, notches, gap);
            assert_eq!(r.settle(), 0);
            assert_eq!(r.all_steps(), (notches as i32, 0));
        }
    }
    // Short bursts with a pause between them do not add up.
    let mut r = Rig::new(0);
    for _ in 0..10 {
        r.turn(PULL, 3, 20);
        r.pass(150)
    }
    assert_eq!(r.settle(), 0);
    assert_eq!(r.all_steps(), (-30, 0));
}
#[test]
fn a_flick_coasts_and_dies_away_smoothly() {
    let mut r = flick(20);
    let (speed, _) = r.c.coast();
    assert!(speed > 0);
    let released = r.at;
    // The drum itself never loses a notch, and stays one step per notch
    // until the flick is certain.
    assert_eq!(r.steps(0).0 + -1, -5);
    let time = r.settle();
    let coast = -r.steps(released).0;
    assert!((600..=1400).contains(&time), "{time}");
    assert!((15..=40).contains(&coast), "{coast}");
    // No gap in the output at the hand-over, and the gaps only grow, but
    // for the raster of the ticks.
    let mut times = vec![released];
    for (at, report) in r.sent.iter().filter(|s| s.0 > released) {
        times.extend((0..-report.wheel).map(|_| *at))
    }
    let gaps: Vec<_> = times.windows(2).map(|w| w[1] - w[0]).collect();
    assert!(gaps[0] <= 20, "{gaps:?}");
    for w in gaps.windows(2) {
        assert!(w[1] + TICK >= w[0], "{gaps:?}")
    }
    assert!(gaps.iter().all(|&g| g <= 8 * TICK), "{gaps:?}");
}
#[test]
fn every_flick_ends_in_time_and_faster_ones_go_further() {
    let mut last = i32::MAX;
    for gap in 1..=FLICK {
        for notches in 4..=30 {
            let mut r = Rig::new(0);
            r.turn(PULL, notches, gap);
            let released = r.at;
            let time = r.settle();
            assert!(time <= 1400, "{notches} * {gap} ms: {time}");
            // Never less than the drum, and never more than 3 per tick.
            assert!(-r.all_steps().0 >= notches as i32);
            assert!(r.sent.iter().all(|s| (-3..=-1).contains(&s.1.wheel)));
            let coast = -r.steps(released).0;
            if notches == 6 {
                assert!(coast <= last, "{gap}");
                last = coast
            }
            // It fades in below the limit rather than setting in at once.
            match gap {
                0..=30 => assert!(coast > 0),
                33.. => assert_eq!(coast, 0),
                _ => (),
            }
        }
    }
}
#[test]
fn a_coast_is_gone_within_1400_ms_of_the_last_notch() {
    // Not only no more steps: no speed, no fraction, no deadline and so no
    // timer. `turn` leaves the clock at the last notch.
    let over = |r: &mut Rig, what: &str| {
        assert!(r.c.coast().0 > 0, "{what}");
        r.pass(1400);
        assert_eq!(r.c.coast(), (0, 0), "{what}");
        assert_eq!(r.c.wait(r.start.wrapping_add(r.at)), None, "{what}");
        assert_eq!(r.c.ball_rest(), [0, 0], "{what}");
        let (sent, timers) = (r.sent.len(), r.timers);
        r.pass(1_000_000);
        assert_eq!((r.sent.len(), r.timers), (sent, timers), "{what}");
    };
    for (shift, limit) in [(false, 3 << 16), (true, 5 << 14)] {
        let rig = || {
            let mut r = Rig::new(0);
            if shift {
                r.key(SHIFT, true)
            }
            r
        };
        for turn in [PULL, PUSH] {
            for gap in 0..=25 {
                for notches in 4..=40 {
                    let mut r = rig();
                    r.turn(turn, notches, gap);
                    over(&mut r, &format!("{shift} {turn} {notches} * {gap} ms"))
                }
            }
            // Flick upon flick, up to the limit.
            for gap in 1..=20 {
                let mut r = rig();
                for _ in 0..12 {
                    r.turn(turn, 5, gap);
                    r.pass(200)
                }
                r.turn(turn, 12, gap);
                if gap <= 10 {
                    assert_eq!(r.c.coast().0, limit)
                }
                over(&mut r, &format!("{shift} {turn} flicks at {gap} ms"))
            }
        }
    }
}
#[test]
fn flicks_add_up_to_a_limit() {
    let mut r = flick(20);
    let one = r.c.coast().0;
    let mut speeds = vec![];
    for _ in 0..12 {
        r.pass(200);
        let before = r.c.coast().0;
        r.turn(PULL, 5, 20);
        assert!(r.c.coast().0 > before);
        speeds.push(r.c.coast().0)
    }
    assert!(speeds[0] > one);
    assert!(speeds.windows(2).all(|w| w[1] >= w[0]));
    assert_eq!(*speeds.last().unwrap(), 3 << 16);
    let time = r.settle();
    assert!((600..=1400).contains(&time), "{time}");
    // The wheel is ahead of the drum now, so a notch only pushes it and is
    // not a step on top.
    let mut r = Rig::new(0);
    r.turn(PULL, 8, 10);
    while r.sent.last().unwrap().0 + 1 != r.at {
        r.pass(1)
    }
    let sent = r.sent.len();
    r.notch(PULL);
    assert_eq!(r.sent.len(), sent);
    // Even jitter that puts all notches into one instant stays below it.
    let mut r = Rig::new(0);
    r.turn(PULL, 200, 0);
    assert_eq!(r.c.coast().0, 3 << 16);
    assert!(r.settle() <= 1400);
}
#[test]
fn one_notch_back_only_stops() {
    let end = flick(20).settle();
    for after in 5..end {
        for (turn, step) in [(PULL, UP), (PUSH, DOWN)] {
            let mut r = Rig::new(0);
            r.turn(turn, 5, 20);
            r.pass(after);
            let coasting = r.c.coast().0 != 0;
            let (at, sent) = (r.at, r.sent.len());
            r.notch(-turn);
            r.pass(120);
            if coasting {
                assert_eq!(r.sent.len(), sent, "{after}");
                r.notch(-turn);
            }
            // The next notch back scrolls back, once.
            r.settle();
            assert_eq!(r.steps(at - 1), step_after(&r, at, step), "{after}");
            assert_eq!(r.sent.len(), sent + 1);
            assert!(r.at_rest());
        }
    }
    fn step_after(r: &Rig, at: u32, step: (i32, i32)) -> (i32, i32) {
        // A tick may have sent its own report in the instant of the notch.
        let own = r.sent.iter().filter(|s| s.0 == at);
        own.fold(step, |(w, p), (_, q)| {
            let same = i32::from(q.wheel) == step.0;
            (w + if same { 0 } else { i32::from(q.wheel) }, p)
        })
    }
}
#[test]
fn a_flick_back_stops_and_then_coasts_the_other_way() {
    let mut r = flick(15);
    r.pass(100);
    let at = r.at;
    r.turn(PUSH, 8, 15);
    assert!(r.c.coast().0 > 0);
    r.settle();
    assert!(r.steps(at).0 > 7);
    assert!(r.sent.iter().filter(|s| s.0 > at).all(|s| s.1.wheel > 0));
}
#[test]
fn any_key_pressed_stops_the_coast() {
    for k in 0..39 {
        for after in [1, 16, 100, 333] {
            for mouse in [false, true] {
                let mut r = Rig::new(0);
                r.pass(1);
                if mouse {
                    // J, K and L click for a while.
                    r.ball(1, 0)
                }
                r.turn(PULL, 5, 20);
                r.pass(after);
                assert!(r.c.coast().0 > 0);
                let sent = r.sent.len();
                r.key(k, true);
                assert_eq!(r.c.coast(), (0, 0));
                if mouse && (16..=18).contains(&k) {
                    let button = [0xd1, 0xd3, 0xd2][usize::from(k) - 16];
                    assert_eq!(r.keys, [(button, true)]);
                }
                r.pass(1000);
                r.key(k, false);
                r.settle();
                assert_eq!(r.sent.len(), sent, "key {k} after {after} ms");
            }
        }
    }
    // The two click keys are among them.
    assert_eq!([0, 1].map(|c| position(false, 3, c)), [Some(30), Some(31)]);
}
#[test]
fn letting_go_of_a_key_is_no_brake() {
    let mut r = Rig::new(0);
    r.key(SHIFT, true);
    r.pass(50);
    r.turn(PULL, 5, 20);
    r.pass(50);
    let (at, speed) = (r.at, r.c.coast());
    r.key(SHIFT, false);
    assert_eq!(r.c.coast(), speed);
    r.settle();
    assert!(r.steps(at).1 > 0 && r.steps(at).0 == 0);
}
#[test]
fn a_slow_host_gets_the_sum_and_a_brake_still_leaves_nothing() {
    let free = {
        let mut r = flick(20);
        r.settle();
        r.all_steps()
    };
    for (from, to) in [(0, 40), (80, 400), (100, 3000)] {
        for brake in [false, true] {
            let mut r = Rig::new(0);
            for i in 0..5 {
                r.until(i * 20);
                r.busy = (from..to).contains(&r.at);
                r.notch(PULL)
            }
            r.until(from.max(80));
            r.busy = from.max(80) < to;
            r.until(to.max(80) - 1);
            let sent = r.sent.len();
            if brake {
                // Also when the wheel has stopped and only the queue is full.
                r.notch(PUSH)
            }
            r.busy = false;
            r.settle();
            if brake && to > 80 {
                assert_eq!(r.sent.len(), sent, "{from}..{to}")
            } else if !brake {
                assert_eq!(r.all_steps(), free, "{from}..{to}")
            }
        }
    }
    // A notch that waits is not coasting, so a key does not swallow it.
    let mut r = Rig::new(0);
    r.busy = true;
    r.notch(PULL);
    r.key(0, true);
    r.busy = false;
    r.pass(10);
    assert_eq!(r.all_steps(), DOWN);
}
#[test]
fn a_brake_takes_back_the_coast_but_not_what_the_hand_did() {
    // The host stops reading. Two steps of the ball, one deliberate notch,
    // and a flick whose first three notches are single steps.
    let mut r = Rig::new(0);
    r.busy = true;
    r.key(NAV, true);
    r.ball(0, 2 * BALL_STEP as i16);
    r.key(NAV, false);
    r.pass(100);
    r.notch(PULL);
    r.pass(100);
    r.turn(PULL, 6, 10);
    r.pass(200);
    assert!(r.c.coast().0 > 0);
    r.key(0, true);
    assert_eq!(r.c.coast(), (0, 0));
    r.busy = false;
    r.settle();
    assert_eq!(r.all_steps(), (-2 - 1 - 3, 0));
}
#[test]
fn steps_and_coast_together_may_need_more_than_one_report() {
    let session = |busy| {
        let mut r = Rig::new(0);
        r.busy = busy;
        r.key(NAV, true);
        r.ball(0, 200 * BALL_STEP as i16);
        r.key(NAV, false);
        r.turn(PULL, 30, 10);
        r.pass(1400);
        r.busy = false;
        r.settle();
        r
    };
    let (free, held) = (session(false), session(true));
    assert!(free.all_steps().0 < -2 * 127);
    assert_eq!(held.all_steps(), free.all_steps());
    // The fewest reports that hold the sum, each full but the last.
    let sum = free.all_steps().0;
    assert_eq!(held.sent.len(), sum.unsigned_abs().div_ceil(127) as usize);
}
#[test]
fn a_coast_held_up_too_long_is_dropped() {
    let mut r = flick(10);
    let sent = r.sent.len();
    r.at += 5_000;
    r.act(|_, _, _| ());
    assert!(r.at_rest());
    assert_eq!(r.sent.len(), sent);
}
#[test]
fn a_new_output_starts_from_nothing() {
    // A coast, steps, counts and fractions, all of them waiting.
    let mut r = Rig::new(0);
    r.busy = true;
    r.ball(300, -300);
    r.key(NAV, true);
    r.ball(BALL_STEP as i16 + 63, BALL_STEP as i16 + 63);
    assert_eq!(r.c.ball_rest(), [-63, 63]);
    r.c.discard();
    assert_eq!(r.c.ball_rest(), [0, 0]);
    r.key(NAV, false);
    r.ball(1, 1);
    r.pass(50);
    r.ball(9, 9);
    r.turn(PULL, 6, 10);
    r.pass(50);
    assert!(r.c.coast().0 > 0);
    r.c.discard();
    assert!(r.at_rest());
    r.busy = false;
    r.settle();
    assert_eq!(r.sent, []);
    // 63 counts for the old host and one for the new one are no step.
    let mut r = Rig::new(0);
    r.key(NAV, true);
    r.ball(63, -63);
    r.moved = true;
    r.ball(1, -1);
    assert_eq!(r.c.ball_rest(), [1, 1]);
    r.ball(62, -62);
    assert_eq!(r.sent, []);
    r.ball(1, -1);
    assert_eq!(r.all_steps(), (1, 1));
}
#[test]
fn the_first_input_after_a_new_output_counts() {
    for (turn, one) in [(PUSH, UP), (PULL, DOWN)] {
        for busy in [false, true] {
            // Nothing before it, a single notch, or a coast either way.
            for before in [0, 1, 6] {
                for way in [PUSH, PULL] {
                    let mut r = Rig::new(0);
                    r.busy = busy;
                    r.turn(way, before, 10);
                    r.pass(20);
                    r.busy = false;
                    let sent = r.sent.len();
                    r.moved = true;
                    r.notch(turn);
                    r.settle();
                    let new: Vec<_> = r.sent[sent..].iter().map(|s| s.1).collect();
                    let step = Report {
                        wheel: one.0 as i8,
                        ..Default::default()
                    };
                    assert_eq!(new, [step], "{turn} {busy} {before} {way}");
                }
            }
        }
    }
    // The device crate has to look for a new output before it handles the
    // input. The second time is for a change while the keys went out.
    let source = include_str!("../../device/src/keys.rs");
    let resolve = source.split("async fn resolve(").nth(1).unwrap();
    let at = |s: &str| resolve.find(s).unwrap();
    let check = "if output.changed() {";
    assert!(at("INPUT.receive()") < at(check) && at(check) < at("match event {"));
    assert_eq!(resolve.matches(check).count(), 2);
    assert!(at("publish_event_async(") < resolve.rfind(check).unwrap());
    assert!(resolve.rfind(check).unwrap() < at("controls.take()"));
}

/// Everything that depends on time, as a list of what came out when.
fn session(start: u32) -> Rig {
    let mut r = Rig::new(start);
    r.turn(PULL, 6, 15);
    r.pass(150);
    r.turn(PULL, 6, 12);
    r.pass(90);
    r.notch(PUSH);
    r.pass(20);
    r.turn(PUSH, 7, 20);
    r.pass(1500);
    r.key(13, true);
    r.pass(60);
    r.key(13, false);
    r.ball(5, -7);
    r.pass(400);
    r.key(16, true);
    r.pass(20);
    r.key(16, false);
    r.key(NAV, true);
    r.ball(100, 300);
    r.turn(PULL, 5, 10);
    r.key(NAV, false);
    r.pass(10);
    r.ball(50, 50);
    r.pass(30);
    r.ball(3, 4);
    r.turn(PUSH, 10, 100);
    r.settle();
    r
}
#[test]
fn the_clock_may_wrap_at_any_point() {
    let expected = session(0);
    // F, a click, five notches of volume, and enough of everything else.
    assert_eq!(expected.keys.len(), 14);
    assert!(expected.sent.len() > 80 && expected.timers > 80);
    for back in 1..=4_000 {
        let r = session(0u32.wrapping_sub(back));
        assert_eq!(r.sent, expected.sent, "{back}");
        assert_eq!(r.keys, expected.keys, "{back}");
        assert_eq!(r.timers, expected.timers, "{back}");
    }
    // Across the wrap itself: 40 ms from u32::MAX - 30 to 9.
    let mut r = Rig::new(u32::MAX - 30);
    r.notch(PULL);
    r.pass(100);
    r.notch(PULL);
    assert!(r.at_rest());
    let mut r = Rig::new(u32::MAX - 30);
    r.turn(PULL, 5, 10);
    assert_eq!(r.start.wrapping_add(r.at), 9);
    assert!(r.c.coast().0 > 0);
    assert!((600..=1400).contains(&r.settle()));
}

#[test]
fn volume_moves_one_step_per_notch_at_any_speed() {
    for gap in [1, 5, 10, 15, 20, 100] {
        for (turn, code) in [(PUSH, 0xa9), (PULL, 0xaa)] {
            for shift in [false, true] {
                let mut r = Rig::new(0);
                if shift {
                    r.key(SHIFT, true)
                }
                r.key(NAV, true);
                r.keys.clear();
                r.turn(turn, 40, gap);
                assert_eq!(r.settle(), 0);
                assert_eq!(r.keys, [(code, true), (code, false)].repeat(40));
                assert!(r.sent.is_empty());
                // Nor does the speed carry over into scrolling.
                r.key(NAV, false);
                r.notch(turn);
                r.settle();
                assert_eq!(r.sent.len(), 1);
            }
        }
    }
}
#[test]
fn nav_stops_a_coast_before_the_drum_turns_the_volume() {
    let mut r = flick(10);
    r.pass(20);
    let sent = r.sent.len();
    r.key(NAV, true);
    r.pass(20);
    r.turn(PULL, 10, 10);
    r.settle();
    assert_eq!(r.sent.len(), sent);
    assert_eq!(r.keys, [(0xaa, true), (0xaa, false)].repeat(10));
}
#[test]
fn drum_and_ball_agree_on_the_signs_of_hid() {
    // Positive wheel is away from the user and scrolls up, positive pan is
    // to the right. D-100: pushing scrolls up, pulling down.
    for (shift, turn, one) in [
        (false, PUSH, UP),
        (false, PULL, DOWN),
        (true, PUSH, (0, -1)),
        (true, PULL, (0, 1)),
    ] {
        let mut r = Rig::new(0);
        if shift {
            r.key(SHIFT, true)
        }
        r.notch(turn);
        assert_eq!(r.all_steps(), one);
        r.pass(200);
        r.turn(turn, 6, 10);
        let released = r.at;
        r.settle();
        let (wheel, pan) = r.steps(released);
        assert_eq!((wheel.signum(), pan.signum()), one);
    }
    // Rolling away, towards the hand, to the left and to the right.
    let far = BALL_STEP as i16;
    for (x, y, one) in [
        (0, -far, UP),
        (0, far, DOWN),
        (-far, 0, (0, -1)),
        (far, 0, (0, 1)),
    ] {
        for os in [26, 27] {
            let mut r = Rig::new(0);
            r.key(NAV, true);
            r.key(os, true);
            r.key(os, false);
            r.ball(x, y);
            assert_eq!(r.all_steps(), one);
        }
    }
}
#[test]
fn sideways_the_flywheel_is_gentler_and_brakes_the_same() {
    let coast = |shift| {
        let mut r = Rig::new(0);
        if shift {
            r.key(SHIFT, true)
        }
        r.turn(PULL, 30, 10);
        let released = r.at;
        let time = r.settle();
        let (wheel, pan) = r.steps(released);
        (time, wheel.abs().max(pan.abs()))
    };
    let ((_, down), (time, across)) = (coast(false), coast(true));
    assert!((600..=1400).contains(&time), "{time}");
    assert!(across * 2 < down && across > 10, "{across} {down}");
    // Holding Shift from the start does not stop it. A notch back does.
    let mut r = Rig::new(0);
    r.key(SHIFT, true);
    r.turn(PULL, 6, 15);
    r.pass(100);
    assert!(r.c.coast().0 > 0);
    let sent = r.sent.len();
    r.notch(PUSH);
    r.settle();
    assert_eq!(r.sent.len(), sent);
    // Without Shift the same notch would now go down, not on to the right.
    let mut r = Rig::new(0);
    r.key(SHIFT, true);
    r.turn(PULL, 6, 15);
    r.key(SHIFT, false);
    r.pass(100);
    let at = r.at;
    r.notch(PULL);
    r.settle();
    assert_eq!(r.steps(at - 1).0, -1);
    assert_eq!(r.steps(at), (0, 0));
}
#[test]
fn with_another_key_held_every_notch_is_one_step() {
    for k in (0..39).filter(|&k| k != SHIFT && k != NAV) {
        let mut r = Rig::new(0);
        r.key(k, true);
        r.pass(400);
        r.turn(PULL, 20, 10);
        assert_eq!(r.settle(), 0);
        assert_eq!(r.all_steps(), (-20, 0), "{k}");
    }
}

/// Contact samples as the encoder task takes them, A in bit 1 and B in
/// bit 0, with the time of each.
fn contacts(r: &mut Rig, d: &mut Dial, samples: &[(u32, u8)]) {
    for &(ms, ab) in samples {
        r.pass(ms);
        let step = d.sample(ab & 2 != 0, ab & 1 != 0);
        if step != 0 {
            r.notch(step)
        }
    }
}
#[test]
fn settling_into_the_detent_is_not_a_notch_back() {
    // Downwards: A closes with B open and opens with B closed.
    let down = [(5, 1), (5, 0), (5, 2), (5, 3)];
    let flicked = || {
        let (mut r, mut d) = (Rig::new(0), Dial::default());
        for _ in 0..6 {
            contacts(&mut r, &mut d, &down)
        }
        assert!(r.c.coast().0 > 0);
        (r, d)
    };
    for settle in [
        // Contact A chatters as it opens, or B does.
        &[(1, 0), (1, 2), (1, 0), (1, 2), (1, 3)][..],
        &[(1, 2), (1, 3), (1, 2), (1, 3)],
        // The drum rocks back into the closed stretch of A and out again.
        &[(8, 2), (8, 0), (8, 0), (8, 2), (8, 3)],
        &[(8, 1), (8, 3), (8, 1), (8, 3)],
        // One more notch, so fast that A still bounces as B opens. The
        // decoder alone takes this for a notch back.
        &[(5, 1), (5, 0), (5, 2), (1, 0), (1, 1), (1, 3)],
    ] {
        let (mut r, mut d) = flicked();
        let speed = r.c.coast().0;
        contacts(&mut r, &mut d, settle);
        assert!(r.c.coast().0 * 5 > speed * 4, "{settle:?}");
        let at = r.at;
        assert!(r.settle() > 400);
        assert!(r.steps(at).0 < -10);
    }
    // One whole detent back is a notch back.
    let (mut r, mut d) = flicked();
    contacts(&mut r, &mut d, &[(8, 2), (8, 0), (8, 1), (8, 3)]);
    assert!(r.at_rest());
}

#[test]
fn the_smallest_motion_of_the_ball_adds_up() {
    for (x, y, step) in [(1, 0, (0, 1)), (0, 1, DOWN), (-1, 1, (-1, -1))] {
        let mut r = Rig::new(0);
        r.key(NAV, true);
        for i in 1..=10 * BALL_STEP {
            r.pass(8);
            r.ball(x, y);
            let n = i / BALL_STEP;
            assert_eq!(r.all_steps(), (step.0 * n, step.1 * n));
        }
        assert_eq!(r.c.ball_rest(), [0, 0]);
    }
    // No count is lost between slow and fast, whatever the direction.
    let mut r = Rig::new(0);
    r.key(NAV, true);
    let (mut seed, mut sum) = (1u32, (0, 0));
    for _ in 0..5_000 {
        r.pass(8);
        let mut next = |limit: i32| {
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12_345);
            (seed >> 16).cast_signed() % (2 * limit + 1) - limit
        };
        let limit = [2, 40, 900][(sum.0 as usize) % 3];
        let (x, y) = (next(limit), next(limit));
        r.ball(x as i16, y as i16);
        sum = (sum.0 - y, sum.1 + x);
        let (wheel, pan) = r.all_steps();
        let [rest_y, rest_x] = r.c.ball_rest();
        assert_eq!(wheel * BALL_STEP + rest_y, sum.0);
        assert_eq!(pan * BALL_STEP + rest_x, sum.1);
    }
    assert!(r.sent.iter().all(|s| (s.1.x, s.1.y) == (0, 0)));
}
#[test]
fn an_extreme_report_is_split_and_the_backlog_is_bounded() {
    for (v, wheel) in [(i16::MAX, -511), (i16::MIN, 512)] {
        let mut r = Rig::new(0);
        r.key(NAV, true);
        r.ball(0, v);
        r.settle();
        assert_eq!(r.all_steps(), (wheel, 0));
        assert!(r.sent.iter().all(|s| s.1.wheel.unsigned_abs() <= 127));
        r.busy = true;
        for _ in 0..1_000 {
            r.ball(v, v)
        }
        let sent = r.sent.len();
        r.busy = false;
        r.settle();
        // 32,768 steps at most, 127 at a time.
        assert_eq!(r.sent.len() - sent, 259);
    }
}
#[test]
fn what_waits_is_sent_in_full_without_another_input() {
    // Two reports of 100 counts while the queue is full.
    for (x, y) in [(100, 0), (-100, 0), (0, 100), (0, -100), (100, -100)] {
        let mut r = Rig::new(0);
        r.busy = true;
        r.ball(x, y);
        r.pass(8);
        r.ball(x, y);
        let now = r.at;
        assert!(r.c.wait(now).is_some());
        let part = |n: i16| [127, 73].map(|v| v * n.signum() as i8);
        let expected = [0, 1].map(|i| Report {
            x: part(x)[i],
            y: part(y)[i],
            ..Default::default()
        });
        let mut c = core::mem::take(&mut r.c);
        assert_eq!([c.take(), c.take()], expected.map(Some));
        assert_eq!((c.take(), c.wait(now)), (None, None));
        // Again with nothing but the timer to send the rest.
        r.ball(x, y);
        r.ball(x, y);
        r.busy = false;
        r.pass(10);
        assert_eq!(r.sent.iter().map(|s| s.1).collect::<Vec<_>>(), expected);
        assert!(r.at_rest());
    }
    // Steps, 200 each way.
    for d in [100, -100] {
        let mut r = Rig::new(0);
        r.key(NAV, true);
        r.busy = true;
        for _ in 0..2 {
            r.ball(d * BALL_STEP as i16, -d * BALL_STEP as i16)
        }
        r.busy = false;
        r.pass(10);
        let sent: Vec<_> = r.sent.iter().map(|s| (s.1.wheel, s.1.pan)).collect();
        let way = d.signum() as i8;
        assert_eq!(sent, [(127 * way, 127 * way), (73 * way, 73 * way)]);
        assert!(r.at_rest());
    }
    // Any motion, any pauses of the host: the sums agree in the end, and no
    // report holds -128, which the descriptor of RMK does not allow.
    let mut r = Rig::new(0);
    let (mut seed, mut cursor, mut steps) = (7u32, (0, 0), (0, 0));
    for i in 0..5_000 {
        let mut next = |limit: i32| {
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12_345);
            (seed >> 16).cast_signed() % (2 * limit + 1) - limit
        };
        r.busy = next(3) > 0;
        let (x, y) = (next(400), next(400));
        if i % 10 < 5 {
            r.ball(x as i16, y as i16);
            cursor = (cursor.0 + x, cursor.1 + y)
        } else {
            r.key(NAV, true);
            r.ball(x as i16, y as i16);
            r.key(NAV, false);
            steps = (steps.0 - y / BALL_STEP, steps.1 + x / BALL_STEP);
            r.pass(25)
        }
        r.pass(8)
    }
    r.busy = false;
    r.settle();
    assert_eq!((r.cursor(), r.all_steps()), (cursor, steps));
    let parts = |r: &Report| [r.x, r.y, r.wheel, r.pan];
    assert!(r.sent.iter().all(|s| !parts(&s.1).contains(&i8::MIN)));
}
#[test]
fn letting_go_of_nav_drops_the_fraction_and_sends_the_steps() {
    let far = BALL_STEP as i16;
    for more in [0, 30, 63] {
        let mut r = Rig::new(0);
        r.busy = true;
        r.key(NAV, true);
        r.ball(far + more, far + more);
        assert_eq!(r.c.ball_rest(), [-i32::from(more), i32::from(more)]);
        r.key(NAV, false);
        assert_eq!(r.c.ball_rest(), [0, 0]);
        let step = Report {
            wheel: -1,
            pan: 1,
            ..Default::default()
        };
        assert_eq!((r.c.take(), r.c.take()), (Some(step), None));
        assert!(r.at_rest());
        // The fraction does not come back with the next scroll.
        r.busy = false;
        r.key(NAV, true);
        r.ball(far - 1, far - 1);
        assert_eq!(r.sent, []);
    }
    // The same when the right hand goes, and with a key pressed before the
    // host reads on.
    let mut r = Rig::new(0);
    r.busy = true;
    r.key(NAV, true);
    r.ball(far, far);
    r.act(|c, now, out| c.release_right(now, out));
    r.key(0, true);
    r.busy = false;
    r.pass(10);
    assert_eq!(r.all_steps(), (-1, 1));
}
#[test]
fn nav_holds_the_cursor_and_leaves_no_fraction_behind() {
    let mut r = Rig::new(0);
    // Motion of the cursor from before stays that, and is not lost.
    r.busy = true;
    r.ball(50, 50);
    r.key(NAV, true);
    r.busy = false;
    r.pass(10);
    assert_eq!((r.cursor(), r.all_steps()), ((50, 50), (0, 0)));
    r.sent.clear();
    // Counts short of a step do not get into what follows.
    r.ball(BALL_STEP as i16 - 1, 1 - BALL_STEP as i16);
    assert_ne!(r.c.ball_rest(), [0, 0]);
    r.key(NAV, false);
    assert_eq!(r.c.ball_rest(), [0, 0]);
    assert!(r.at_rest());
    // Motion from before the release arrives a little later.
    for _ in 0..3 {
        r.pass(8);
        r.ball(20, 20);
    }
    assert!(r.sent.is_empty());
    // Then the ball moves the cursor again.
    r.pass(8);
    r.ball(3, -4);
    let cursor = Report {
        x: 3,
        y: -4,
        ..Default::default()
    };
    assert_eq!(r.sent, [(r.at, cursor)]);
    // The next scroll starts with a full step to go.
    r.key(NAV, true);
    r.ball(BALL_STEP as i16 - 1, 0);
    assert_eq!(r.sent.len(), 1);
    r.ball(1, 0);
    assert_eq!(r.sent.len(), 2);
}
#[test]
fn scrolling_does_not_turn_letters_into_clicks() {
    let tap = |r: &mut Rig| {
        r.keys.clear();
        r.key(17, true);
        r.key(17, false);
        r.keys[0].0
    };
    const K: u8 = 14;
    let mut r = Rig::new(0);
    r.ball(9, 9);
    assert_eq!(tap(&mut r), 0xd3);
    r.key(NAV, true);
    r.ball(500, 500);
    // While Nav is held, K is the arrow it always was.
    assert_eq!(tap(&mut r), 81);
    r.key(NAV, false);
    assert_eq!(tap(&mut r), K);
    r.pass(8);
    r.ball(9, 9);
    assert_eq!(tap(&mut r), K);
    r.pass(30);
    r.ball(9, 9);
    assert_eq!(tap(&mut r), 0xd3);
    r.pass(500);
    assert_eq!(tap(&mut r), K);
}
#[test]
fn losing_the_right_hand_ends_scrolling_with_the_ball() {
    let mut r = Rig::new(0);
    r.key(NAV, true);
    r.ball(0, 100);
    r.act(|c, now, out| c.release_right(now, out));
    assert_eq!(r.c.ball_rest(), [0, 0]);
    r.pass(1000);
    let sent = r.sent.len();
    r.ball(0, 100);
    assert_eq!(r.sent[sent..][0].1.y, 100);
    r.pass(1000);
    r.keys.clear();
    r.notch(PULL);
    assert!(r.keys.is_empty());
    assert_eq!(r.sent.last().unwrap().1.wheel, -1);
}
#[test]
fn the_cursor_gets_one_report_per_event_that_fits() {
    let mut r = Rig::new(0);
    for (x, y) in [(1, -1), (127, -127), (-127, 127), (0, 3)] {
        r.pass(8);
        let sent = r.sent.len();
        r.ball(x, y);
        let last = r.sent.last().unwrap().1;
        assert_eq!((last.x, last.y), (x as i8, y as i8));
        assert_eq!(r.sent.len(), sent + 1);
        assert!(r.at_rest());
    }
    // The rest of a longer one follows.
    r.pass(8);
    r.sent.clear();
    r.ball(400, i16::MIN);
    r.settle();
    assert_eq!(r.cursor(), (400, i16::MIN.into()));
    // Pointing goes on during a coast.
    r.turn(PULL, 5, 10);
    r.ball(5, 5);
    assert!(r.c.coast().0 > 0);
}

#[test]
fn no_timer_runs_at_rest() {
    let mut r = Rig::new(0);
    r.pass(1_000_000);
    r.notch(PULL);
    r.key(0, true);
    r.pass(1_000_000);
    r.key(0, false);
    r.key(NAV, true);
    r.ball(63, 0);
    // A hand resting on keys, or a fraction of a step, asks for none.
    r.pass(1_000_000);
    r.key(NAV, false);
    r.pass(1_000_000);
    assert_eq!(r.timers, 0);
    // A coast wakes the CPU once per tick and then no more.
    r.turn(PULL, 5, 20);
    let time = r.settle();
    assert!(r.timers <= (80 + time) / TICK + 8, "{}", r.timers);
    let timers = r.timers;
    r.pass(1_000_000);
    assert_eq!(r.timers, timers);
    // F waits for J, and voice for a long press, once each.
    for (k, ms) in [(13, 45), (VOICE, 300)] {
        let (timers, keys) = (r.timers, r.keys.len());
        r.key(k, true);
        r.pass(ms - 1);
        assert_eq!((r.timers, r.keys.len()), (timers, keys));
        r.pass(1);
        assert!(r.keys.len() > keys);
        r.pass(1_000_000);
        assert_eq!(r.timers, timers + 1);
        r.key(k, false);
    }
}
#[test]
fn only_real_input_puts_off_the_shutdown() {
    // `LAST_INPUT` lives in the device crate, which the host cannot build.
    let source = include_str!("../../device/src/keys.rs");
    let body = |name: &str| {
        let from = source.split(&format!("async fn {name}(")).nth(1).unwrap();
        &from[..from.find("\n}\n").unwrap()]
    };
    let stores = |s: &str| s.matches("LAST_INPUT.store(").count();
    // Keys and the ball of the right hand, notches, and the own matrix.
    assert_eq!(stores(body("incoming")), 2);
    assert_eq!(stores(body("encoder")), 1);
    assert_eq!(stores(body("matrix")), 1);
    assert_eq!(stores(source), 4);
    // The task that coasts neither touches it nor publishes motion that
    // `incoming` would take for the ball, and sleeps when told to.
    let resolve = body("resolve");
    assert!(!resolve.contains("LAST_INPUT") && !source.contains("publish_event(Pointing"));
    assert!(resolve.contains("None => Some(INPUT.receive().await)"));
    assert!(!resolve.contains("Timer::"));
}
