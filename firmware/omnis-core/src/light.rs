//! Status light under Space (left) and Enter (right). Dark unless an event
//! asks for a cue, and in the normal image always dark on USB. `Light` picks
//! the cue and its levels, in milliseconds since boot, with levels in
//! permille of the standard cue brightness as the eye sees it. `Sequencer`
//! decides when the pump may run, in microseconds, for the normal image and
//! the bench alike. `Pump` fixes what the two pins do in every half cycle.
//! All board facts and tunables are in this file.
pub use crate::power::FAINT_MV;
use crate::power::Reading;

/// The two outputs of the lamp in one half of a pump cycle. A charge pump
/// doubles the supply: `LED_ON` charges it while `LED_PUMP` is low, and
/// `LED_PUMP` going high lifts that charge to the LED.
///
/// Both outputs are always driven. An input would let the pump float, so
/// "off" is `Low`, never a disconnected pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pump {
    /// Both low. Dark.
    Low,
    /// `LED_ON` high, `LED_PUMP` low.
    Charge,
    /// Both high.
    Lift,
}
impl Pump {
    /// The half cycle for two pin levels. `LED_PUMP` alone high never
    /// occurs.
    pub const fn from_levels(led_on: bool, led_pump: bool) -> Option<Self> {
        match (led_on, led_pump) {
            (false, false) => Some(Self::Low),
            (true, false) => Some(Self::Charge),
            (true, true) => Some(Self::Lift),
            (false, true) => None,
        }
    }
    /// The board's order of edges. The pump starts by charging and stops
    /// only from `Lift`, with both outputs falling together. Lowering
    /// `LED_ON` alone after a low half of `LED_PUMP` pulls a pin beyond its
    /// rating, so `Charge` to `Low` is refused.
    pub const fn may_follow(self, last: Self) -> bool {
        matches!(
            (last, self),
            (Self::Low, Self::Low | Self::Charge)
                | (Self::Charge, Self::Charge | Self::Lift)
                | (Self::Lift, Self::Lift | Self::Charge | Self::Low)
        )
    }
}
/// PWM clock 16 MHz over this many ticks: 100 kHz, one pump cycle.
pub const CYCLE_TICKS: u16 = 160;
/// Pump cycles in one dimming period of 1 ms. The brightness is the number
/// of cycles that run, from the start of the period. In the others both
/// outputs are low.
pub const CYCLES: u16 = 100;
/// PIN_CNF: output, input buffer off, no pull, no sense. `LED_ON` at
/// standard drive (S0S1), `LED_PUMP` at high drive (H0H1).
pub const LED_ON_CNF: u32 = 0b11;
pub const LED_PUMP_CNF: u32 = 0b11 | 3 << 8;

/// One cycle as the PWM loads it, for two channel groups: the compare value
/// of `LED_ON` in the low half word, that of `LED_PUMP` in the high one.
/// Bit 15 set: high from the start of the cycle until the compare value.
/// Clear: low until the compare value, then high to the end. A compare
/// value beyond the cycle never matches.
///
/// Lit: `LED_ON` high throughout, `LED_PUMP` low in the first half and high
/// in the second. The end of every cycle is therefore the end of a high
/// half, and a PWM that stops at the end of a cycle, as this one always
/// does, lowers both outputs together.
const LIT_CYCLE: u32 = pair(0x8000 | CYCLE_TICKS, CYCLE_TICKS / 2);
const DARK_CYCLE: u32 = pair(0x8000, 0x7fff);
const fn pair(led_on: u16, led_pump: u16) -> u32 {
    led_on as u32 | (led_pump as u32) << 16
}
/// Pin level `tick` ticks into a cycle, by the rule above.
const fn level(compare: u16, tick: u16) -> bool {
    let at = compare & 0x7fff;
    if compare & 0x8000 != 0 {
        tick < at
    } else {
        tick >= at
    }
}
/// The two halves of a cycle, or `None` if an output changes elsewhere or
/// `LED_PUMP` is high alone.
pub const fn halves(cycle: u32) -> Option<[Pump; 2]> {
    let (on, pump) = (cycle as u16, (cycle >> 16) as u16);
    let half = CYCLE_TICKS / 2;
    let mut tick = 0;
    while tick < CYCLE_TICKS {
        let first = if tick < half { 0 } else { half };
        if level(on, tick) != level(on, first) || level(pump, tick) != level(pump, first) {
            return None;
        }
        tick += 1;
    }
    match (
        Pump::from_levels(level(on, 0), level(pump, 0)),
        Pump::from_levels(level(on, half), level(pump, half)),
    ) {
        (Some(a), Some(b)) => Some([a, b]),
        _ => None,
    }
}
/// Every order of edges in `cycles` is allowed, played after `last`, and so
/// is stopping after any one of them.
pub const fn ordered(last: Pump, cycles: &[u32]) -> bool {
    let mut last = last;
    let mut i = 0;
    while i < cycles.len() {
        let Some([first, second]) = halves(cycles[i]) else {
            return false;
        };
        if !first.may_follow(last) || !second.may_follow(first) || !Pump::Low.may_follow(second) {
            return false;
        }
        last = second;
        i += 1;
    }
    true
}
/// All dimming periods in one table: `CYCLES` lit cycles, then `CYCLES`
/// dark ones. A window of `CYCLES` words that starts `CYCLES - n` words in
/// holds `n` lit cycles. The brightness changes with the start address
/// alone, so the PWM never reads a word while it is being written.
pub const TABLE: [u32; 2 * CYCLES as usize] = {
    let mut table = [LIT_CYCLE; 2 * CYCLES as usize];
    let mut i = CYCLES as usize;
    while i < table.len() {
        table[i] = DARK_CYCLE;
        i += 1;
    }
    table
};
/// First word of the window for `lit` cycles out of `CYCLES`.
pub const fn window(lit: u16) -> usize {
    (CYCLES - if lit > CYCLES { CYCLES } else { lit }) as usize
}
// The table from dark, and any window after any other: a window ends lit or
// dark and starts lit or dark, so the four cases below cover them all.
const _: () = assert!(
    ordered(Pump::Low, &TABLE)
        && ordered(
            Pump::Low,
            &[LIT_CYCLE, LIT_CYCLE, DARK_CYCLE, DARK_CYCLE, LIT_CYCLE]
        )
);
/// Lit cycles for a cue level. Perceived brightness is roughly the square
/// root of the duty cycle. Any level above zero gives light.
pub fn cue_cycles(level: u16) -> u16 {
    let level = u32::from(level.min(FULL));
    let full = u32::from(FULL) * u32::from(FULL);
    ((level * level * u32::from(CYCLES) + full / 2) / full).max(u32::from(level != 0)) as u16
}

/// No light this long after boot or a wake from System OFF. The board does
/// not need the wait.
pub const BOOT_MS: u64 = 2_000;
/// After the pump stops, or after reset has driven both pins low, it starts
/// again no sooner than this. The board needs a few milliseconds until the
/// LED passes no current. The rest is margin until prototypes are measured.
pub const RESTART_AFTER_LIGHT_US: u64 = 350_000;
/// The optical supply rises no sooner than this after the lamp went dark,
/// for the same reason.
pub const OPTICAL_AFTER_LIGHT_US: u32 = 350_000;
/// The lamp is never lit longer than this at a time.
pub const MAX_ON_MS: u64 = 5_000;
/// The low-frequency clock is the chip's RC oscillator. The radio stack
/// calibrates it in the normal image. The bench image does not, so every
/// limit holds for the oscillator's full tolerance.
pub const CLOCK_ERROR_PPM: u64 = 50_000;
/// An RTC2 interrupt, and the power task as a second check, stop the pump
/// this long after it started, whatever the lamp task is doing. The margin
/// to `MAX_ON_MS` covers the clock, interrupt latency, flash stalls and one
/// RTC tick.
pub const CUTOFF_MS: u64 = 4_700;
/// RTC2 ticks at 32.768 kHz from the start of the pump to the cutoff.
pub const CUTOFF_TICKS: u32 = (CUTOFF_MS * 32_768 / 1_000) as u32;
/// The sequencer itself stops the pump this long after it started. The
/// bench uses it as its automatic turn-off.
pub const CAP_MS: u64 = 4_600;
const _: () = assert!(CUTOFF_MS * (1_000_000 + CLOCK_ERROR_PPM) < (MAX_ON_MS - 50) * 1_000_000);
/// A cue still running this long after it started is cut short. The
/// longest one, the wait for a host, ends after 3.8 s. The lamp is lit for
/// 1.5 s at most at a time, in the greeting.
pub const CUE_MS: u64 = 4_400;
/// A dark pause inside a cue, longer than `RESTART_AFTER_LIGHT_US` by any
/// clock.
pub const PAUSE_MS: u16 = 400;
/// Dark time between two cues.
pub const GAP_MS: u64 = 400;
pub const FULL: u16 = 1000;
/// 48 of 100 cycles.
pub const SOFT: u16 = 693;
/// 27 of 100 cycles.
pub const DIM: u16 = 516;
/// No cue at all unless the reading that permits light is at least
/// `FAINT_MV`, the level at which the battery monitor asks for a new cell.
/// Each cue, including the delayed greeting, needs a new reading taken after
/// it was asked for, with the lamp dark. The boot reading only decides
/// whether to boot. While the lamp is lit the cell is not read: the pump
/// would disturb the reading, and its input filter would hide a short sag.
/// VSYS, the power-fail comparator and USB detection turn a lit lamp off
/// instead.
///
/// No greeting below this cell voltage.
pub const GREET_MV: u16 = FAINT_MV + 50;
/// The own-cell warning shows while the cell reads from `FAINT_MV` up to
/// this, on `WARN_SAMPLES` readings in a row. Below `FAINT_MV` the lamp
/// must stay dark, so the warning has to come before that.
pub const WARN_MV: u16 = FAINT_MV + 50;
pub const WARN_SAMPLES: u8 = 3;
pub const WARN_EVERY_MS: u64 = 600_000;
pub const SEEK_EVERY_MS: u64 = 60_000;
/// A greeting starts no later than this after boot. One that a hold cut
/// within `GREET_RETRY_MS` of its start is shown again from the beginning.
pub const GREET_UNTIL_MS: u64 = 5_000;
pub const GREET_RETRY_MS: u64 = 300;
/// A profile or output key explains a status change for this long.
pub const ARMED_MS: u64 = 2_000;
pub const MAX_PROFILE: u8 = 8;
const RAMP_MS: u64 = 16;
/// Left in RAM that survives a reset while the lamp is lit.
pub const LIT_NOTE: [u32; 2] = [0x4c49_5431, !0x4c49_5431];

/// What `supervisor::Port::lamp_off` found with both lamp pins low.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Dark {
    /// Microseconds since the pump stopped, or since reset drove both pins
    /// low. Saturates.
    pub us: u32,
    /// Starts of the pump since boot, wrapping.
    pub rises: u32,
}

/// Microseconds from `then` to `now` on a wrapping 32-bit clock, or `None`
/// when `then` reads as later than `now`, as when it was stored after `now`
/// was read. Valid for spans below 35 minutes.
pub const fn since(now: u32, then: u32) -> Option<u32> {
    let d = now.wrapping_sub(then);
    if d < 0x8000_0000 { Some(d) } else { None }
}
/// The power task's cutoff check on the 32-bit microsecond clock. A rise in
/// the same tick, or one stored after `now` was read, is never late.
pub const fn overdue(now: u32, rise: u32) -> bool {
    match since(now, rise) {
        Some(d) => d as u64 >= CUTOFF_MS * 1000,
        None => false,
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Output {
    Usb,
    Ble,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cell {
    Own,
    Peer,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cue {
    Greeting,
    Seeking,
    /// One short blink per profile number, counted from one.
    Profile(u8),
    Output(Output),
    Battery(Cell),
}
#[derive(Clone, Copy)]
struct Seg {
    ms: u16,
    from: u16,
    to: u16,
}
const fn hold(ms: u16, level: u16) -> Seg {
    ramp(ms, level, level)
}
const fn ramp(ms: u16, from: u16, to: u16) -> Seg {
    Seg { ms, from, to }
}
/// Square blinks separated by a dark pause, without a trailing pause.
fn blinks(i: usize, count: u8, on: u16, level: u16) -> Option<Seg> {
    (i < 2 * usize::from(count) - 1).then(|| {
        if i.is_multiple_of(2) {
            hold(on, level)
        } else {
            hold(PAUSE_MS, 0)
        }
    })
}
/// Soft pulses separated by a dark pause, without a trailing pause. A fade
/// never reaches zero, so the lamp stays lit through each pulse.
fn pulses(i: usize, count: usize, up: u16, down: u16, level: u16) -> Option<Seg> {
    (i < 3 * count - 1)
        .then(|| [ramp(up, 0, level), ramp(down, level, 0), hold(PAUSE_MS, 0)][i % 3])
}
impl Cue {
    fn seg(self, i: usize) -> Option<Seg> {
        match self {
            Self::Greeting => [ramp(300, 0, FULL), hold(700, FULL), ramp(500, FULL, 0)]
                .get(i)
                .copied(),
            Self::Seeking => pulses(i, 3, 400, 600, SOFT),
            Self::Profile(n) => blinks(i, n.clamp(1, MAX_PROFILE), 120, FULL),
            Self::Output(Output::Usb) => blinks(i, 1, 800, FULL),
            Self::Output(Output::Ble) => pulses(i, 2, 150, 250, FULL),
            Self::Battery(Cell::Own) => blinks(i, 2, 80, DIM),
            Self::Battery(Cell::Peer) => blinks(i, 3, 80, DIM),
        }
    }
    /// The dark pauses, in order.
    pub fn pauses(self) -> impl Iterator<Item = u16> {
        (0..)
            .map_while(move |i| self.seg(i))
            .filter(|s| s.from == 0 && s.to == 0)
            .map(|s| s.ms)
    }
    pub fn duration(self) -> u64 {
        (0..)
            .map_while(|i| self.seg(i))
            .map(|s| u64::from(s.ms))
            .sum()
    }
    /// Level at `t` and the time until it changes, or `None` once finished.
    pub fn sample(self, t: u64) -> Option<(u16, u64)> {
        let mut start = 0;
        for i in 0.. {
            let s = self.seg(i)?;
            let end = start + u64::from(s.ms);
            if t < end {
                if s.from == s.to {
                    return Some((s.from, end - t));
                }
                // A fade is never fully dark between its two ends.
                let span = i64::from(s.to) - i64::from(s.from);
                let level = i64::from(s.from) + span * (t - start) as i64 / i64::from(s.ms);
                return Some((level.max(1) as u16, RAMP_MS.min(end - t)));
            }
            start = end
        }
        None
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Radio {
    Idle,
    Advertising,
    Connected,
}
/// Host connection as RMK reports it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Link {
    pub radio: Radio,
    pub profile: u8,
    pub prefers: Output,
    pub usb_ready: bool,
}
impl Link {
    /// RMK's state before its first report.
    pub const START: Self = Self {
        radio: Radio::Idle,
        profile: 0,
        prefers: Output::Usb,
        usb_ready: false,
    };
    /// Advertising, and the host is not already served over USB.
    pub fn seeking(self) -> bool {
        self.radio == Radio::Advertising && !(self.usb_ready && self.prefers == Output::Usb)
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Key {
    Profile,
    Output,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reset {
    /// Power-on or brownout. The nRF52840 reports both without a flag.
    Supply,
    Pin,
    /// Wake from System OFF by a key (GPIO DETECT, RESETREAS.OFF).
    Key,
    /// Wake from System OFF by USB, LPCOMP, NFC or the debugger.
    Wake,
    /// Watchdog, lockup or a software reset from the panic handler.
    Fault,
}
impl Reset {
    /// Decode the nRF52840 RESETREAS register.
    pub const fn from_reason(bits: u32) -> Self {
        if bits & 0b1110 != 0 {
            Self::Fault
        } else if bits & 1 << 16 != 0 {
            Self::Key
        } else if bits & 0x001e_0000 != 0 {
            Self::Wake
        } else if bits & 1 != 0 {
            Self::Pin
        } else {
            Self::Supply
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Boot {
    pub reset: Reset,
    /// `LIT_NOTE` was still in RAM: the last run ended with the lamp on.
    pub lit: bool,
    pub usb: bool,
    /// Cell voltage sampled before the start gate. Not sampled on USB.
    pub mv: Option<u16>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    /// Zero for dark, with the pump stopped.
    pub level: u16,
    /// Poll again after this many milliseconds, or at the next event.
    pub wake: Option<u64>,
}
impl Frame {
    pub const DARK: Self = Self {
        level: 0,
        wake: None,
    };
}

pub struct Light {
    right: bool,
    run: Option<(Cue, u64)>,
    rested: Option<u64>,
    greet: bool,
    user: Option<Cue>,
    seek: bool,
    link: Link,
    armed: [Option<u64>; 2],
    sought: Option<u64>,
    usb: bool,
    cell: Option<u16>,
    /// Match the answer to the exact cue, even if a previous
    /// conversion finished after the task last read its mailbox.
    answer: Option<u32>,
    asked: Option<Cue>,
    ticket: u32,
    /// A cue waits for a new reading.
    want: bool,
    near: u8,
    low: [bool; 2],
    warned: [Option<u64>; 2],
    held: bool,
    locked: bool,
    dead: bool,
}
impl Light {
    pub fn new(right: bool, boot: Boot) -> Self {
        // A supply reset with the lamp on means the lamp caused a brownout.
        // Keep it dark for this run. The next boot tries again.
        let locked = boot.reset == Reset::Supply && boot.lit;
        // A key wakes the right hand to use the optics, which go first.
        // The key may be up again before the matrix first looks at it.
        let greet = boot.reset != Reset::Fault && !locked && !(right && boot.reset == Reset::Key);
        Self {
            right,
            run: None,
            rested: None,
            greet,
            user: None,
            seek: false,
            link: Link::START,
            armed: [None; 2],
            sought: None,
            usb: boot.usb,
            cell: boot.mv,
            answer: None,
            asked: None,
            ticket: 0,
            want: false,
            near: 0,
            low: [false; 2],
            warned: [None; 2],
            held: false,
            locked,
            dead: false,
        }
    }
    /// On USB nothing lights, and nothing asks for a reading.
    pub fn usb(&mut self, usb: bool) {
        self.usb = usb
    }
    /// A new reading of the own cell, for the warning.
    pub fn battery(&mut self, mv: Option<u16>) {
        let near = mv.is_some_and(|mv| (FAINT_MV..WARN_MV).contains(&mv));
        self.near = if near { self.near.saturating_add(1) } else { 0 };
        self.low[0] = self.near >= WARN_SAMPLES
    }
    /// The reading that permits light and the request it answers, `None`
    /// once the power task has revoked it. A cue starts only on a reading
    /// taken after it was asked for.
    pub fn cell(&mut self, mv: Option<u16>, answer: Option<u32>) {
        self.cell = mv;
        self.answer = answer
    }
    /// A cue waits for a new reading of the cell.
    pub fn wants_cell(&self) -> bool {
        self.want
    }
    /// A replacement request must not inherit an in-flight conversion.
    pub fn request_id(&self) -> Option<u32> {
        self.want.then_some(self.ticket)
    }
    pub fn showing_peer(&self) -> bool {
        matches!(self.run, Some((Cue::Battery(Cell::Peer), _)))
    }
    /// Right-hand cell as reported to the left over the split link, false
    /// while the link is down.
    pub fn peer_battery(&mut self, low: bool) {
        self.low[1] = low && !self.right
    }
    pub fn pressed(&mut self, key: Key, now: u64) {
        if !self.right {
            self.armed[key as usize] = Some(now)
        }
    }
    fn disarm(&mut self, key: Key, now: u64) -> bool {
        self.armed[key as usize]
            .take()
            .is_some_and(|t| now.saturating_sub(t) <= ARMED_MS)
    }
    pub fn link(&mut self, link: Link, now: u64) {
        if self.right {
            return;
        }
        let old = core::mem::replace(&mut self.link, link);
        // RMK also changes both fields when it loads settings at boot.
        if link.profile != old.profile && self.disarm(Key::Profile, now) {
            self.request(Cue::Profile(link.profile.saturating_add(1)), now)
        }
        if link.prefers != old.prefers && self.disarm(Key::Output, now) {
            self.request(Cue::Output(link.prefers), now)
        }
        if !link.seeking() {
            self.seek = false;
            if matches!(self.run, Some((Cue::Seeking, _))) {
                self.finish(now)
            }
        } else if !old.seeking() {
            self.seek = true
        }
    }
    /// The user's own action replaces whatever is showing.
    fn request(&mut self, cue: Cue, now: u64) {
        self.asked = None;
        self.user = Some(cue);
        // Show the wait for the new host even if the reports were merged.
        self.sought = None;
        self.seek = self.link.seeking();
        if self.run.is_some() {
            self.finish(now)
        }
    }
    /// The power task forbids light: optics busy or shutdown requested.
    pub fn hold(&mut self, held: bool) {
        self.held = held
    }
    pub fn shutdown(&mut self) {
        self.dead = true
    }
    /// The lamp went dark on its own, refused to light or was cut from
    /// elsewhere. The running cue is over.
    pub fn cut(&mut self, now: u64) {
        if self.run.is_some() {
            self.finish(now)
        }
    }
    pub fn lit(&self) -> bool {
        self.run.is_some()
    }
    pub fn locked(&self) -> bool {
        self.locked && !self.usb
    }
    fn finish(&mut self, now: u64) {
        self.run = None;
        self.rested = Some(now)
    }
    /// Eligibility to request a measurement is independent of the last
    /// reading. In particular a weak or missing cell can be replaced.
    fn eligible(&self) -> bool {
        !self.usb && !self.locked
    }
    /// May a running cue go on? Checked on every poll.
    fn keep(&self) -> bool {
        self.eligible() && self.cell.is_some_and(|mv| mv >= FAINT_MV)
    }
    fn due(last: Option<u64>, every: u64, now: u64) -> bool {
        last.is_none_or(|t| now.saturating_sub(t) >= every)
    }
    fn next(&mut self, now: u64) -> Option<Cue> {
        // A request that cannot show now is dropped.
        if self.greet && !(now <= GREET_UNTIL_MS && self.eligible()) {
            self.greet = false
        }
        if !self.eligible() {
            self.user = None
        }
        if self.seek
            && !(self.link.seeking()
                && self.eligible()
                && Self::due(self.sought, SEEK_EVERY_MS, now))
        {
            self.seek = false
        }
        let warn = [Cell::Own, Cell::Peer]
            .into_iter()
            .enumerate()
            .find(|&(i, _)| {
                self.low[i] && self.eligible() && Self::due(self.warned[i], WARN_EVERY_MS, now)
            });
        let Some(cue) = (if self.greet {
            Some(Cue::Greeting)
        } else if let Some(cue) = self.user {
            Some(cue)
        } else if self.seek {
            Some(Cue::Seeking)
        } else {
            warn.map(|(_, cell)| Cue::Battery(cell))
        }) else {
            self.asked = None;
            return None;
        };
        if self.asked != Some(cue) {
            self.ticket = self.ticket.wrapping_add(1);
            self.asked = Some(cue);
        }
        if self.answer != Some(self.ticket) {
            self.want = true;
            return None;
        }
        self.asked = None;
        if self.greet {
            self.greet = false
        } else if self.user.take().is_none() {
            if self.seek {
                self.seek = false;
                self.sought = Some(now)
            } else if let Some((i, _)) = warn {
                self.warned[i] = Some(now)
            }
        }
        let least = if cue == Cue::Greeting {
            GREET_MV
        } else {
            FAINT_MV
        };
        self.cell.is_some_and(|mv| mv >= least).then_some(cue)
    }
    fn frame(cue: Cue, t: u64) -> Option<Frame> {
        if t >= CUE_MS {
            return None;
        }
        let (level, left) = cue.sample(t)?;
        Some(Frame {
            level,
            wake: Some(left.min(CUE_MS - t)),
        })
    }
    pub fn poll(&mut self, now: u64) -> Frame {
        self.want = false;
        if self.dead || self.held {
            self.asked = None;
            // A brief hold at boot postpones a greeting that had only begun
            // to fade in. Every other cue is stale once the hold ends.
            self.greet |= matches!(self.run, Some((Cue::Greeting, t)) if now < t + GREET_RETRY_MS);
            if self.run.is_some() {
                self.finish(now)
            }
            self.user = None;
            self.seek = false;
            return Frame::DARK;
        }
        if let Some((cue, start)) = self.run {
            if (!self.showing_peer() || self.low[1])
                && self.keep()
                && let Some(frame) = Self::frame(cue, now.saturating_sub(start))
            {
                return frame;
            }
            self.finish(now)
        }
        if let Some(rested) = self.rested {
            let dark = now.saturating_sub(rested);
            if dark < GAP_MS {
                return Frame {
                    wake: Some(GAP_MS - dark),
                    ..Frame::DARK
                };
            }
            self.rested = None
        }
        if now < BOOT_MS {
            // Whatever was asked for so far waits for the first 2 s.
            return Frame {
                wake: Some(BOOT_MS - now),
                ..Frame::DARK
            };
        }
        if let Some(cue) = self.next(now) {
            self.run = Some((cue, now));
            if let Some(frame) = Self::frame(cue, 0) {
                return frame;
            }
            self.finish(now)
        }
        // A failed greeting can leave a user request or seeking cue
        // pending. Ask for its own reading at the next poll.
        if !self.want && (self.user.is_some() || self.seek) {
            return Frame {
                wake: Some(1),
                ..Frame::DARK
            };
        }
        // Only a warning that could not be shown now is still outstanding.
        let wake = (0..2)
            .filter(|&i| self.low[i])
            .map(|i| {
                let left = self.warned[i].map_or(0, |t| (t + WARN_EVERY_MS).saturating_sub(now));
                if left == 0 { WARN_EVERY_MS } else { left }
            })
            .min();
        Frame {
            wake,
            ..Frame::DARK
        }
    }
}

/// What a battery reading is for. The lamp accepts only `Light`, never the
/// boot reading or the periodic one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Measurement {
    Rest,
    Periodic,
    Light,
}
impl Measurement {
    /// Only the periodic reading is also taken on USB, to detect a missing
    /// cell. The divider is always connected, so nothing is switched on.
    pub fn allowed(self, supply: crate::power::Supply) -> bool {
        match self {
            Self::Periodic => supply.usable(),
            Self::Rest | Self::Light => supply.on_battery(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    pub kind: Measurement,
    /// Exact, compared without rounding.
    pub mv: Option<Reading>,
    pub sampled_start_us: u64,
    pub sampled_end_us: u64,
    pub supply_gen: u32,
}
impl Sample {
    pub fn current(self, now: u64, supply_gen: u32) -> bool {
        self.supply_gen == supply_gen
            && self.sampled_start_us <= self.sampled_end_us
            && self.sampled_end_us <= now
    }
}

/// What the device knows each time it starts, dims or keeps the pump.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Permit {
    /// The bench image, which runs on USB without a cell.
    pub bench: bool,
    pub dead: bool,
    pub held: bool,
    pub usb: bool,
    /// The power-fail comparator has warned.
    pub low: bool,
    pub suspended: bool,
    pub transition: bool,
    pub sample: Option<Sample>,
    pub supply_gen: u32,
}
impl Permit {
    /// The lamp may start, and a lit lamp may stay lit, while nothing
    /// excludes light. The normal image needs the battery and a reading
    /// taken for the lamp under the present supply that is high enough. Any
    /// supply edge and any turn-off drop the reading. The bench image needs
    /// USB instead: it is meant for a probe with fixed 3.3 V signals, which
    /// must never see a board on the cell.
    pub fn allows(self, now: u64) -> bool {
        !self.dead
            && !self.held
            && self.usb == self.bench
            && !self.low
            && !self.suspended
            && !self.transition
            && (self.bench
                || self.sample.is_some_and(|s| {
                    s.kind == Measurement::Light
                        && s.current(now, self.supply_gen)
                        && s.mv.is_some_and(|v| v.at_least(FAINT_MV))
                }))
    }
}
/// One full 32,768 Hz tick plus the clock tolerance. Timestamp differences
/// can overstate elapsed time.
pub const fn guarded(us: u64) -> u64 {
    us + 31 + (us * CLOCK_ERROR_PPM).div_ceil(1_000_000)
}
const _: () = assert!(guarded(RESTART_AFTER_LIGHT_US) < PAUSE_MS as u64 * 1000);
pub fn dark_elapsed(now: u64, fell: u64) -> u32 {
    let since = now.saturating_sub(fell);
    since
        .saturating_sub(guarded(RESTART_AFTER_LIGHT_US) - RESTART_AFTER_LIGHT_US)
        .min(u64::from(u32::MAX)) as u32
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Step {
    /// Lit cycles out of `CYCLES`. Zero stops the pump.
    pub cycles: u16,
    /// Step again after this many microseconds, or at the next event.
    pub wake: Option<u64>,
    /// False when light was asked for and the lamp is dark, other than for
    /// the wait after the last turn-off.
    pub shown: bool,
    /// `CAP_MS` ended the light in this step.
    pub capped: bool,
}
/// When the pump runs, shared by the normal image and the bench. It starts
/// only when the permit allows light and no sooner than
/// `RESTART_AFTER_LIGHT_US` after it last stopped. It stops when the permit
/// ends, at zero brightness and after `CAP_MS`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sequencer {
    /// Both pins low since `fell`.
    Dark { fell: u64 },
    /// The pump runs since `rise`.
    Lit { rise: u64 },
}
impl Sequencer {
    /// `fell`: when both pins were last driven low, as at reset.
    pub const fn new(fell: u64) -> Self {
        Self::Dark { fell }
    }
    /// The pump was stopped from elsewhere, at `now` at the latest.
    pub fn cut(&mut self, now: u64) {
        if self.lit() {
            *self = Self::new(now)
        }
    }
    pub fn lit(&self) -> bool {
        matches!(self, Self::Lit { .. })
    }
    /// Decide and write under one lock. A new state takes the time returned
    /// AFTER the physical write. A failed write must leave both pins low and
    /// return its finish time.
    pub fn drive(
        &mut self,
        now: u64,
        cycles: u16,
        allowed: bool,
        write: impl FnOnce(u16) -> (bool, u64),
    ) -> Step {
        let was = self.lit();
        let mut step = self.plan(now, cycles.min(CYCLES), allowed);
        let (ok, done) = write(step.cycles);
        if !ok {
            *self = Self::new(done);
            step.cycles = 0;
            step.shown = false;
            step.wake = None;
        } else if self.lit() != was {
            *self = if was {
                Self::new(done)
            } else {
                Self::Lit { rise: done }
            };
        }
        step
    }
    fn plan(&mut self, now: u64, cycles: u16, allowed: bool) -> Step {
        const CAP: u64 = CAP_MS * 1000;
        let dark = |shown, capped| Step {
            cycles: 0,
            wake: None,
            shown,
            capped,
        };
        let on = match *self {
            Self::Dark { .. } if cycles == 0 => return dark(true, false),
            Self::Dark { .. } if !allowed => return dark(false, false),
            Self::Dark { fell } => {
                let since = now.saturating_sub(fell);
                if since < guarded(RESTART_AFTER_LIGHT_US) {
                    return Step {
                        wake: Some(guarded(RESTART_AFTER_LIGHT_US) - since),
                        ..dark(true, false)
                    };
                }
                *self = Self::Lit { rise: now };
                0
            }
            Self::Lit { rise } => now.saturating_sub(rise),
        };
        if cycles == 0 || !allowed || on >= CAP {
            *self = Self::new(now);
            return dark(cycles == 0, allowed && on >= CAP);
        }
        Step {
            cycles,
            wake: Some(CAP - on),
            shown: true,
            capped: false,
        }
    }
}
