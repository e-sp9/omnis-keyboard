//! Status light under Space (left) and Enter (right). Dark unless an event
//! asks for a cue. `Light` picks the cue and its levels, in milliseconds
//! since boot, with levels in permille of the standard cue brightness as the
//! eye sees it. `Sequencer` turns each request into the two pin levels, in
//! microseconds, for the normal image and the bench alike. All board facts
//! and tunables are in this file.
use crate::pins::pin;
use crate::power::{Reading, Source};

/// Board contract, as fixed in the schematic.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hardware {
    /// Load switch that powers the whole lamp circuit.
    pub enable: u8,
    /// Gate of the LED switch, driven by PWM.
    pub pwm: u8,
    /// Level that turns each output on. Pull resistors hold the opposite.
    pub enable_high: bool,
    pub pwm_high: bool,
    /// From the enable rising to the first PWM pulse, at least.
    pub settle_ms: u16,
    /// PWM clock is 16 MHz >> `prescaler`, one period is `top` ticks.
    pub prescaler: u8,
    pub top: u16,
    /// Duty cycle of level `FULL`, in permille.
    pub peak: u16,
    /// Smallest duty cycle other than zero, in permille.
    pub floor: u16,
}
/// Both hands use the same pins, so either image on either board drives
/// only the lamp. P1.00 doubles as SWO: TRACECONFIG must select GPIO first,
/// which `Board::new` does and checks.
///
/// P0.31 sits next to the radio. The module vendor allows it below 10 kHz
/// at standard drive, so the enable is never a PWM output: it rises once
/// when a flash starts and falls once when it ends. It is also AIN7, which
/// no SAADC channel selects.
///
/// The enable closes a load switch that powers the whole lamp circuit,
/// including a coil-free converter for the negative side. The board allows
/// the first PWM pulse 40 ms after the rise at the earliest. PWM runs at
/// 1 kHz, from 1% (10 us) to 100%, which may be a constant high. Zero
/// stops the PWM with the pin low, and the enable never stays high at zero
/// duty except while it settles. A turn-off lowers the PWM and then, with
/// no wait, the enable.
///
/// At 100% duty the LED passes about 0.55 mA at the lowest battery rail and
/// 0.68 mA at 3.113 V, about 23 and 28 mcd. Level `FULL` is 100% duty.
pub const LAMP: Hardware = Hardware {
    enable: pin(0, 31),
    pwm: pin(1, 0),
    enable_high: true,
    pwm_high: true,
    settle_ms: 40,
    prescaler: 4,
    top: 1000,
    peak: 1000,
    floor: 10,
};
/// PIN_CNF of both lamp pins: output, input buffer off, no pull, standard
/// drive (S0S1), no sense.
pub const PIN_CNF: u32 = 0b11;
impl Hardware {
    /// Compare value for a duty cycle in permille.
    pub fn duty_ticks(&self, duty: u16) -> u16 {
        ((u32::from(duty.min(1000)) * u32::from(self.top) + 500) / 1000) as u16
    }
    /// Compare value of the smallest duty cycle other than zero.
    pub fn floor_ticks(&self) -> u16 {
        (u32::from(self.floor) * u32::from(self.top))
            .div_ceil(1000)
            .clamp(1, u32::from(self.top)) as u16
    }
    /// A compare value as the PWM may show it: zero, or `floor_ticks` up to
    /// `top`.
    pub fn pulse(&self, ticks: u16) -> u16 {
        if ticks == 0 {
            0
        } else {
            ticks.clamp(self.floor_ticks(), self.top)
        }
    }
    /// One PWM period in microseconds.
    pub fn period_us(&self) -> u64 {
        (u64::from(self.top) << self.prescaler) / 16
    }
    /// Compare value for a cue level. Perceived brightness is roughly the
    /// square root of the duty cycle. Any level above zero gives light, at
    /// least at `floor`.
    pub fn cue_ticks(&self, level: u16) -> u16 {
        let level = u64::from(level.min(FULL));
        let scale = u64::from(self.peak.min(1000)) * u64::from(self.top);
        let ticks = (level * level * scale + 500_000_000) / 1_000_000_000;
        self.pulse(ticks.max(u64::from(level != 0)) as u16)
    }
}

/// No light this long after boot or a wake from System OFF. The board does
/// not need the wait; it keeps the greeting 2 s after boot, as before.
pub const BOOT_MS: u64 = 2_000;
/// After the enable falls, or after reset has driven both pins low, the
/// enable rises again no sooner than this. The board discharges both lamp
/// rails within it.
pub const RESTART_AFTER_LIGHT_US: u64 = 350_000;
/// The optical supply rises no sooner than this after the lamp went dark,
/// for the same reason.
pub const OPTICAL_AFTER_LIGHT_US: u32 = 350_000;
/// After the settling wait, and again after the first PWM period, the
/// sequencer waits this long at most for a supply sample that meets the
/// start conditions. Without one it turns the lamp off.
pub const START_WAIT_US: u64 = 20_000;
/// The enable is never high longer than this at a time.
pub const MAX_ON_MS: u64 = 5_000;
/// An RTC2 interrupt, and the power task as a second check, cut the enable
/// this long after it rose, whatever the lamp task is doing. The margin to
/// `MAX_ON_MS` covers interrupt latency, flash stalls and one RTC tick.
pub const CUTOFF_MS: u64 = 4_800;
/// RTC2 ticks at 32.768 kHz from the enable rising to the cutoff.
pub const CUTOFF_TICKS: u32 = (CUTOFF_MS * 32_768 / 1_000) as u32;
/// The sequencer itself cuts the enable this long after it rose. The bench
/// uses it as its automatic turn-off.
pub const CAP_MS: u64 = 4_600;
/// A cue still running this long after it started is cut short. The
/// longest one, the wait for a host, ends after 3.84 s. The enable is high
/// for 1.54 s at most at a time, in the greeting.
pub const CUE_MS: u64 = 4_400;
/// A dark pause inside a cue. The enable falls for all of it but the last
/// `settle_ms`, which is longer than `RESTART_AFTER_LIGHT_US`.
pub const PAUSE_MS: u16 = 400;
/// Dark time between two cues.
pub const GAP_MS: u64 = 400;
pub const FULL: u16 = 1000;
/// 48% duty, about 13 mcd at 3.113 V.
pub const SOFT: u16 = 693;
/// 27% duty, about 7 mcd at 3.113 V.
pub const DIM: u16 = 516;
/// On battery, no cue at all unless the reading that permits light is at
/// least this: the level at which the battery monitor asks for a new cell.
/// Each cue, including the delayed greeting, needs a new TX reading.
/// The boot reading at rest is only for the pre-radio boot check.
/// At this reading the board allows the 10 mA start of the lamp or a
/// +8 dBm radio burst, but not both at once: a burst during the start
/// leaves too little margin at the input of the 3.3 V converter. Once the
/// lamp draws its steady 3 mA, bursts may come again. So on battery the
/// enable rises only when no burst can come from the rise until the first
/// full PWM period is over, see `Permit::quiet`.
pub const FAINT_MV: u16 = 1150;
/// No greeting below this cell voltage, 50 mV above `FAINT_MV`. The board
/// asks for 1150 mV before the first light after boot.
pub const GREET_MV: u16 = 1200;
/// The own-cell warning shows while the cell reads from `FAINT_MV` up to
/// this, on `WARN_SAMPLES` readings in a row. Below `FAINT_MV` the lamp
/// must stay dark, so the warning has to come before that.
pub const WARN_MV: u16 = 1200;
pub const WARN_SAMPLES: u8 = 3;
pub const WARN_EVERY_MS: u64 = 600_000;
pub const SEEK_EVERY_MS: u64 = 60_000;
/// No light this long after USB is plugged in, nor on the left before the
/// source test has run.
pub const PLUG_MS: u64 = 1_000;
/// A greeting starts no later than this after boot. One that a hold cut
/// within `GREET_RETRY_MS` of its start is shown again from the beginning.
pub const GREET_UNTIL_MS: u64 = 5_000;
pub const GREET_RETRY_MS: u64 = 300;
/// A profile or output key explains a status change for this long.
pub const ARMED_MS: u64 = 2_000;
pub const MAX_PROFILE: u8 = 8;
const RAMP_MS: u64 = 16;
/// Left in RAM that survives a reset while the enable is high.
pub const LIT_NOTE: [u32; 2] = [0x4c49_5431, !0x4c49_5431];

/// What `supervisor::Port::lamp_off` found with both lamp pins low.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Dark {
    /// Microseconds since the enable fell, or since reset drove both pins
    /// low. Saturates.
    pub us: u32,
    /// Enable rises since boot, wrapping.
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
/// never reaches zero, so the enable stays high through each pulse.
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
    /// The cue wants the enable high.
    pub power: bool,
    pub level: u16,
    /// Poll again after this many milliseconds, or at the next event.
    pub wake: Option<u64>,
}
impl Frame {
    pub const DARK: Self = Self {
        power: false,
        level: 0,
        wake: None,
    };
}

pub struct Light {
    right: bool,
    settle: u64,
    run: Option<(Cue, u64)>,
    rested: Option<u64>,
    greet: bool,
    user: Option<Cue>,
    seek: bool,
    link: Link,
    armed: [Option<u64>; 2],
    sought: Option<u64>,
    usb: bool,
    bus: bool,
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
    quiet: bool,
}
impl Light {
    pub fn new(right: bool, hw: &Hardware, boot: Boot) -> Self {
        // A supply reset with the lamp on means the lamp caused a brownout.
        // Keep it dark on battery for this run. The next boot tries again.
        let locked = boot.reset == Reset::Supply && boot.lit;
        // A key wakes the right hand to use the optics, which go first.
        // The key may be up again before the matrix first looks at it.
        let greet = boot.reset != Reset::Fault && !locked && !(right && boot.reset == Reset::Key);
        Self {
            right,
            settle: u64::from(hw.settle_ms),
            run: None,
            rested: None,
            greet,
            user: None,
            seek: false,
            link: Link::START,
            armed: [None; 2],
            sought: None,
            usb: boot.usb,
            bus: false,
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
            quiet: false,
        }
    }
    pub fn usb(&mut self, usb: bool) {
        self.usb = usb
    }
    /// See `Permit::quiet`. False until told: without it no cue starts on
    /// battery, and none asks for a reading.
    pub fn quiet(&mut self, quiet: bool) {
        self.quiet = quiet
    }
    /// On USB, whether a cue may start: the plug-in checks are done and the
    /// lamp's VBUS watch runs with D+ connected.
    pub fn bus(&mut self, ready: bool) {
        self.bus = ready
    }
    /// A new reading of the own cell, for the warning.
    pub fn battery(&mut self, mv: Option<u16>) {
        let near = mv.is_some_and(|mv| (FAINT_MV..WARN_MV).contains(&mv));
        self.near = if near { self.near.saturating_add(1) } else { 0 };
        self.low[0] = self.near >= WARN_SAMPLES
    }
    /// The reading that permits light on battery and the request it answers,
    /// `None` once the power task has revoked it. A cue on battery starts
    /// only on a TX reading taken after it was asked for.
    pub fn cell(&mut self, mv: Option<u16>, answer: Option<u32>) {
        self.cell = mv;
        self.answer = answer
    }
    /// A cue on battery waits for a new reading of the cell.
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
    /// The power task forbids light: optics busy, USB suspended or in its
    /// source test, or shutdown requested.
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
        if self.usb {
            self.bus
        } else {
            self.quiet && !self.locked
        }
    }
    /// May a running cue go on? Checked on every poll.
    fn keep(&self) -> bool {
        self.usb || !self.locked && self.cell.is_some_and(|mv| mv >= FAINT_MV)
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
        // On USB the own cell carries no load and needs no warning.
        let warn = [Cell::Own, Cell::Peer]
            .into_iter()
            .enumerate()
            .find(|&(i, cell)| {
                self.low[i]
                    && !(self.usb && cell == Cell::Own)
                    && self.eligible()
                    && Self::due(self.warned[i], WARN_EVERY_MS, now)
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
        if !self.usb {
            if self.asked != Some(cue) {
                self.ticket = self.ticket.wrapping_add(1);
                self.asked = Some(cue);
            }
            if self.answer != Some(self.ticket) {
                self.want = true;
                return None;
            }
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
        (self.usb || self.cell.is_some_and(|mv| mv >= least)).then_some(cue)
    }
    fn frame(&self, cue: Cue, t: u64) -> Option<Frame> {
        if t >= CUE_MS {
            return None;
        }
        // The enable rises one settling wait ahead of each flash. It falls
        // for each dark pause and rises again at its end, never staying high
        // in the dark except while it settles.
        let (power, level, wake) = if t < self.settle {
            (true, 0, self.settle - t)
        } else {
            match cue.sample(t - self.settle)? {
                (0, left) if left > self.settle => (false, 0, left - self.settle),
                (level, left) => (true, level, left),
            }
        };
        Some(Frame {
            power,
            level,
            wake: Some(wake.min(CUE_MS - t)),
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
                && let Some(frame) = self.frame(cue, now.saturating_sub(start))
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
            if let Some(frame) = self.frame(cue, 0) {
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

/// The normal lamp never accepts the boot or periodic battery estimate.
/// Only the bench has no radio. A missed USB sample counts as low.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Measurement {
    Rest,
    Periodic,
    Tx,
    Bench,
    Usb(Source),
}

impl Measurement {
    /// Only normal battery telemetry needs to detect a missing cell on USB.
    /// The bench seals a reading recorded earlier on the simulated cell.
    pub fn allows_adc_en(self, supply: crate::power::Supply) -> bool {
        match self {
            Self::Periodic => supply.usable(),
            Self::Rest | Self::Tx | Self::Bench => supply.on_battery(),
            Self::Usb(_) => false,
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

/// The TXREADY-triggered burst, from TXREADY to the SAADC END, in whole
/// microseconds of a 1 MHz timer. Eight 10 µs acquisitions take 80 µs,
/// one tick less after quantisation. Eight conversions of under 2 µs each
/// and the event latency stay within 100 µs. Anything outside is not the
/// configured burst.
pub const TX_BURST_US: (u32, u32) = (79, 100);
/// How long a periodic M_load waits for a usable packet after the 1 ms
/// settling, about two to three connection events.
pub const TX_WAIT_US: u64 = 20_000;
/// One passive capture of a BLE packet and the TXREADY-triggered ADC
/// burst, in microseconds from the same timer. Missing captures are MAX.
/// The whole burst must lie inside the packet: it ends before END. For a
/// 96 µs burst that takes 8 bytes after the access address at 1M
/// (40 + 8 × 8 = 104 µs) and 19 at 2M (24 + 4 × 19 = 100 µs). Shorter
/// packets, such as an empty PDU, are refused, and the periodic M_load
/// falls back, see `power::under_load`.
pub fn tx_window(ready: u32, address: u32, end: u32, adc_end: u32) -> bool {
    ready < address
        // At 2M and 1M, preamble and access address take 24 and
        // 40 us respectively. Reject delayed START or unrelated events.
        && matches!(address-ready, 22..=26 | 38..=42)
        && address < end
        && ready < adc_end
        && adc_end < end
        && end != u32::MAX
        && (TX_BURST_US.0..=TX_BURST_US.1).contains(&(adc_end - ready))
}

/// What the device knows each time it drives the pins.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Permit {
    pub dead: bool,
    pub held: bool,
    pub usb: bool,
    pub bus: bool,
    pub calibrated: bool,
    pub suspended: bool,
    pub pf_high: bool,
    pub transition: bool,
    pub sample: Option<Sample>,
    pub supply_gen: u32,
    /// On battery, no radio burst can come from the enable rising until the
    /// lamp leaves its start limits, after the first full PWM period. The
    /// normal images run MPSL and the SoftDevice Controller, which send on
    /// their own schedule and cannot be held off for that long, so they
    /// pass false and stay dark on battery. Only the bench images, which
    /// have no radio, pass true. Not needed on USB.
    pub quiet: bool,
}
/// Whether the enable may rise now, and whether a lit lamp may stay lit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gate {
    /// The latest supply sample meets the start conditions and nothing
    /// excludes light.
    pub start: bool,
    pub keep: bool,
    /// Acquisition start, never the time of the decision.
    pub sampled: u64,
    /// No radio burst can overlap the lamp's start, see `Permit::quiet`.
    /// Without it the enable never rises, and a lamp still under its start
    /// limits goes dark at once. Always true on USB.
    pub quiet: bool,
}
impl Gate {
    pub const OPEN: Self = Self {
        start: true,
        keep: true,
        sampled: u64::MAX,
        quiet: true,
    };
    pub const SHUT: Self = Self {
        start: false,
        keep: false,
        sampled: 0,
        quiet: false,
    };
}
impl Permit {
    pub fn gate(self, now: u64) -> Gate {
        let Some(s) = self.sample.filter(|s| s.current(now, self.supply_gen)) else {
            return Gate::SHUT;
        };
        if self.dead || self.held || self.suspended || self.transition {
            return Gate::SHUT;
        }
        let start = match s.kind {
            Measurement::Usb(source) if self.usb && self.calibrated && self.bus => {
                let Some(limits) = usb_limits(source) else {
                    return Gate::SHUT;
                };
                // BusWatch cuts on the required low count. One low on a
                // bounded source can keep a running lamp but never start it.
                s.mv.is_some_and(|v| v.within((limits.start, crate::power::VBUS_MAX_MV)))
            }
            Measurement::Tx | Measurement::Bench
                if !self.usb && self.pf_high && s.mv.is_some_and(|v| v.at_least(FAINT_MV)) =>
            {
                self.quiet
            }
            _ => return Gate::SHUT,
        };
        Gate {
            start,
            keep: true,
            sampled: s.sampled_start_us,
            quiet: self.usb || self.quiet,
        }
    }
}
/// One full 32,768 Hz tick plus the configured 50 ppm fast-clock
/// allowance. Timestamp differences can overstate elapsed time.
pub const fn guarded(us: u64) -> u64 {
    us + 31 + us.div_ceil(20_000)
}
pub fn dark_elapsed(now: u64, fell: u64) -> u32 {
    let since = now.saturating_sub(fell);
    since
        .saturating_sub(guarded(RESTART_AFTER_LIGHT_US) - RESTART_AFTER_LIGHT_US)
        .min(u64::from(u32::MAX)) as u32
}
/// USB path: may a cue start? `plugged`: `PLUG_MS` have passed since USB
/// came. `tested`: the connect burst read VBUS inside its static window,
/// which it does only with a sealed calibration. `connected`: D+ is
/// connected, so VBUS is read every 5 ms. Without all three the lamp stays
/// dark on USB.
pub fn bus_ready(plugged: bool, tested: bool, connected: bool) -> bool {
    plugged && tested && connected
}

/// VBUS limits for the lamp while D+ is connected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UsbLimits {
    /// Before the enable rises, while it settles and through the first PWM
    /// period, until a later reading meets it again.
    pub start: u16,
    /// From then on.
    pub keep: u16,
    /// Readings in a row below the limit, a missed reading counting as
    /// one, that turn the lamp off.
    pub lows: u8,
}
/// Limits for a source the connect burst qualified, inclusive, on the
/// exact calibrated value: the board's lamp limits, 4,670.8503 and
/// 4,642.1503 mV, rounded up. Both stay above `power::VBUS_KEEP_MV`, so the
/// lamp goes dark before D+ drops.
pub const MEASURED: UsbLimits = UsbLimits {
    start: 4_671,
    keep: 4_643,
    lows: 2,
};
const _: () = assert!(MEASURED.start > MEASURED.keep && MEASURED.keep > crate::power::VBUS_KEEP_MV);
/// Limits for the source the connect burst found, `None` for no light. A
/// qualified source always has a sealed calibration behind it.
pub const fn usb_limits(source: Source) -> Option<UsbLimits> {
    match source {
        Source::Qualified => Some(MEASURED),
        Source::Unknown | Source::Detached => None,
    }
}
/// What one VBUS reading means for the lamp.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Verdict {
    /// The reading meets the start limit.
    pub start: bool,
    /// Turn the lamp off now, before D+ acts on the same reading.
    pub off: bool,
}
/// The lamp's own count of low VBUS readings. It runs beside the D+
/// monitor, which keeps its own count.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BusWatch {
    low: u8,
}
impl BusWatch {
    pub const fn new() -> Self {
        Self { low: 0 }
    }
    /// `lit`: the enable is high. `strict`: the start limit still applies,
    /// see `Sequencer::strict`.
    pub fn observe(
        &mut self,
        limits: Option<UsbLimits>,
        mv: Option<Reading>,
        lit: bool,
        strict: bool,
    ) -> Verdict {
        let Some(l) = limits else {
            self.low = 0;
            return Verdict {
                start: false,
                off: lit,
            };
        };
        let start = mv.is_some_and(|v| v.at_least(l.start));
        if !lit {
            self.low = 0;
            return Verdict { start, off: false };
        }
        let limit = if strict { l.start } else { l.keep };
        if mv.is_some_and(|v| v.at_least(limit)) {
            self.low = 0
        } else {
            self.low = self.low.saturating_add(1)
        }
        Verdict {
            start,
            off: self.low >= l.lows,
        }
    }
}

/// Pin levels for the lamp.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pins {
    pub enable: bool,
    /// PWM compare value. Zero stops the PWM with the pin low.
    pub ticks: u16,
}
impl Pins {
    pub const DARK: Self = Self {
        enable: false,
        ticks: 0,
    };
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Step {
    pub pins: Pins,
    /// Step again after this many microseconds, or at the next event.
    pub wake: Option<u64>,
    /// False when light was asked for and the lamp is dark, other than for
    /// the wait after the last turn-off.
    pub shown: bool,
    /// `CAP_MS` ended the light in this step.
    pub capped: bool,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    /// Both pins low since `fell`.
    Dark {
        fell: u64,
    },
    /// The enable high, the PWM low.
    Settle {
        rise: u64,
    },
    /// The PWM runs since `pulse`. The start limits still apply.
    Start {
        rise: u64,
        pulse: u64,
    },
    Keep {
        rise: u64,
    },
}
/// Pin sequence shared by the normal image and the bench. The enable rises
/// only when the gate allows a start, and no sooner than
/// `RESTART_AFTER_LIGHT_US` after it last fell. The PWM stays stopped
/// until the enable has been high for `settle_ms` and a supply sample taken
/// since then meets the start conditions; the wanted compare value
/// meanwhile waits. The start conditions apply until a sample taken after
/// the first full PWM period meets them. Every turn-off, planned or not,
/// lowers the PWM and the enable in the same step. A zero compare value
/// after the settling wait is a turn-off.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sequencer {
    phase: Phase,
}
impl Sequencer {
    /// `fell`: when both pins were last driven low, as at reset.
    pub const fn new(fell: u64) -> Self {
        Self {
            phase: Phase::Dark { fell },
        }
    }
    /// Both pins were driven low from elsewhere, at `now` at the latest.
    pub fn cut(&mut self, now: u64) {
        if self.lit() {
            self.phase = Phase::Dark { fell: now }
        }
    }
    /// The enable is high.
    pub fn lit(&self) -> bool {
        !matches!(self.phase, Phase::Dark { .. })
    }
    /// The start limits apply: the enable is high and no sample after the
    /// first PWM period has met them yet.
    pub fn strict(&self) -> bool {
        matches!(self.phase, Phase::Settle { .. } | Phase::Start { .. })
    }
    /// Microseconds at which the enable rose, while it is high.
    pub fn rise(&self) -> Option<u64> {
        match self.phase {
            Phase::Dark { .. } => None,
            Phase::Settle { rise } | Phase::Start { rise, .. } | Phase::Keep { rise } => Some(rise),
        }
    }
    /// Earliest acquisition start that can advance the current phase.
    pub fn sample_due(&self, hw: &Hardware) -> Option<u64> {
        match self.phase {
            Phase::Settle { rise } => Some(rise + guarded(u64::from(hw.settle_ms) * 1000)),
            Phase::Start { pulse, .. } => Some(pulse + guarded(hw.period_us())),
            _ => None,
        }
    }

    /// Decide and write under one lock. Commit phase changes only with
    /// the time returned AFTER the physical write (SEQSTARTED for PWM).
    /// A failed write must leave both pins low and return its finish time.
    pub fn drive(
        &mut self,
        hw: &Hardware,
        now: u64,
        power: bool,
        ticks: u16,
        gate: Gate,
        write: impl FnOnce(Pins) -> (bool, u64),
    ) -> Step {
        let previous = self.phase;
        let mut step = self.plan(hw, now, power, ticks, gate);
        let (ok, done) = write(step.pins);
        if !ok {
            *self = Self::new(done);
            step.pins = Pins::DARK;
            step.shown = false;
            step.wake = None;
        } else if self.phase != previous {
            match &mut self.phase {
                Phase::Dark { fell } => *fell = done,
                Phase::Settle { rise } => *rise = done,
                Phase::Start { pulse, .. } => *pulse = done,
                Phase::Keep { .. } => (),
            }
        }
        step
    }
    fn plan(&mut self, hw: &Hardware, now: u64, power: bool, ticks: u16, gate: Gate) -> Step {
        let settle = guarded(u64::from(hw.settle_ms) * 1000);
        let period = guarded(hw.period_us());
        let cap = CAP_MS * 1000;
        let dark = |shown, capped| Step {
            pins: Pins::DARK,
            wake: None,
            shown,
            capped,
        };
        if let Phase::Dark { fell } = self.phase {
            if !power {
                return dark(true, false);
            }
            if !gate.start || !gate.quiet {
                return dark(false, false);
            }
            let quiet = now.saturating_sub(fell);
            if quiet < guarded(RESTART_AFTER_LIGHT_US) {
                return Step {
                    wake: Some(guarded(RESTART_AFTER_LIGHT_US) - quiet),
                    ..dark(true, false)
                };
            }
            self.phase = Phase::Settle { rise: now }
        }
        let rise = self.rise().unwrap_or(now);
        let on = now.saturating_sub(rise);
        let left = cap.saturating_sub(on);
        let fresh = |since: u64| gate.start && gate.sampled >= since;
        // The next phase with the compare value and the time to the next
        // step, or a turn-off with `shown` and `capped`.
        let next = match self.phase {
            _ if !gate.keep => Err((!power, false)),
            Phase::Settle { .. } | Phase::Start { .. } if !gate.quiet => Err((false, false)),
            _ if on >= cap => Err((!power, true)),
            Phase::Settle { .. } if !power => Err((true, false)),
            Phase::Settle { .. } if on < settle => Ok((self.phase, 0, settle - on)),
            Phase::Settle { .. } if ticks != 0 && fresh(rise + settle) => {
                Ok((Phase::Start { rise, pulse: now }, ticks, period))
            }
            Phase::Settle { .. } if on >= settle + START_WAIT_US => Err((false, false)),
            Phase::Settle { .. } => Ok((self.phase, 0, (settle + START_WAIT_US - on).min(1_000))),
            _ if !power || ticks == 0 => Err((true, false)),
            Phase::Start { pulse, .. } => {
                let ran = now.saturating_sub(pulse);
                if ran >= period && fresh(pulse + period) {
                    Ok((Phase::Keep { rise }, ticks, left))
                } else if ran >= period + START_WAIT_US {
                    Err((false, false))
                } else if ran < period {
                    Ok((self.phase, ticks, period - ran))
                } else {
                    Ok((self.phase, ticks, (period + START_WAIT_US - ran).min(1_000)))
                }
            }
            _ => Ok((self.phase, ticks, left)),
        };
        match next {
            Ok((phase, ticks, wake)) => {
                self.phase = phase;
                Step {
                    pins: Pins {
                        enable: true,
                        ticks: hw.pulse(ticks),
                    },
                    wake: Some(wake.min(left)),
                    shown: true,
                    capped: false,
                }
            }
            Err((shown, capped)) => {
                self.phase = Phase::Dark { fell: now };
                dark(shown, capped)
            }
        }
    }
}
