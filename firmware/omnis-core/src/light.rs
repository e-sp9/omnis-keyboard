//! Status light under Space (left) and Enter (right). Dark unless an event
//! asks for a cue. Times are milliseconds since boot, levels are permille of
//! the standard cue brightness as the eye sees it. The device maps each
//! `Frame` to the boost enable and the LED switch. All board facts and
//! tunables are in this file.
use crate::pins::pin;

/// Board contract, as fixed in the schematic.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hardware {
    /// Enable input of the boost converter that feeds the LED.
    pub enable: u8,
    /// Gate of the LED low-side switch, driven by PWM.
    pub pwm: u8,
    /// Level that turns each output on. Pull resistors hold the opposite.
    pub enable_high: bool,
    pub pwm_high: bool,
    /// Boost start-up time before the LED switch may close.
    pub startup_ms: u16,
    /// PWM clock is 16 MHz >> `prescaler`, one period is `top` ticks.
    pub prescaler: u8,
    pub top: u16,
    /// Duty cycle of level `FULL`, in permille.
    pub peak: u16,
}
/// Both hands use the same pins, so either image on either board drives
/// only the lamp. P1.00 doubles as SWO: TRACECONFIG must select GPIO first,
/// which `Board::new` does and checks.
///
/// P0.31 sits next to the radio. The module vendor allows it below 10 kHz
/// at standard drive, so the enable is never a PWM output: it rises once
/// when a cue starts and falls once when it ends. It is also AIN7, which no
/// SAADC channel selects.
///
/// The enable also closes a load switch at the input of the boost circuit.
/// While it is low the input capacitor stays charged through a high
/// resistance, which takes `CHARGE_MS` after power-up.
///
/// The LED passes about 1.07 mA and gives about 44 mcd at 100% duty. Level
/// `FULL` is 75% duty, about 33 mcd. 2 kHz is within the 200 Hz to 5 kHz the
/// switch allows. The inrush after the enable rises has a time constant of
/// at most 1.6 ms, so the LED switch stays open for 10 ms.
pub const LAMP: Hardware = Hardware {
    enable: pin(0, 31),
    pwm: pin(1, 0),
    enable_high: true,
    pwm_high: true,
    startup_ms: 10,
    prescaler: 4,
    top: 500,
    peak: 750,
};
/// PIN_CNF of both lamp pins: output, input buffer off, no pull, standard
/// drive (S0S1), no sense.
pub const PIN_CNF: u32 = 0b11;
impl Hardware {
    /// Compare value for a duty cycle in permille.
    pub fn duty_ticks(&self, duty: u16) -> u16 {
        ((u32::from(duty.min(1000)) * u32::from(self.top) + 500) / 1000) as u16
    }
    /// Compare value for a cue level. Perceived brightness is roughly the
    /// square root of the duty cycle. Any level above zero gives light.
    pub fn cue_ticks(&self, level: u16) -> u16 {
        let level = u64::from(level.min(FULL));
        let scale = u64::from(self.peak.min(1000)) * u64::from(self.top);
        let ticks = (level * level * scale + 500_000_000) / 1_000_000_000;
        ticks.max(u64::from(level != 0)) as u16
    }
}

/// No light this long after boot or a wake from System OFF. The input
/// capacitor of the boost circuit charges through its resistor meanwhile.
/// Enabling earlier would pull up to 81 mA from the system rail.
pub const CHARGE_MS: u64 = 2_000;
/// The stop check of the optical supply samples the system rail only after
/// the enable has been low this long. A lit lamp ties its input capacitor
/// to the rail, and the capacitor feeds charge back as the rail falls.
pub const QUIET_US: u32 = 1_000;
/// Longest time the boost converter stays enabled for one cue.
pub const MAX_ON_MS: u64 = 5_000;
/// Dark time between two cues.
pub const GAP_MS: u64 = 400;
pub const FULL: u16 = 1000;
/// 48% of the standard duty: 36% duty, about 16 mcd.
pub const SOFT: u16 = 693;
/// 27% of the standard duty: 20% duty, about 9 mcd.
pub const DIM: u16 = 516;
/// No cue at all while the cell reads below this, the level at which the
/// battery monitor asks for a new cell. The largest inrush, 26.7 mA from
/// the system rail, is about 103 mA at a 1150 mV cell when the converter
/// that makes the rail runs at 70% efficiency. Through the 0.8195 ohm in
/// series with an old alkaline cell that sags the terminal by about 85 mV,
/// to about 1065 mV: above 1025 mV, the highest voltage at which the
/// hardware may shut down.
pub const FAINT_MV: u16 = 1150;
/// No greeting below this cell voltage, 50 mV above `FAINT_MV`. The same
/// inrush sags a 1200 mV cell by about 81 mV.
pub const GREET_MV: u16 = 1200;
/// The own-cell warning shows while the cell reads from `FAINT_MV` up to
/// this, on `WARN_SAMPLES` readings in a row. Below `FAINT_MV` the lamp
/// must stay dark, so the warning has to come before that.
pub const WARN_MV: u16 = 1200;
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
/// Left in RAM that survives a reset while the boost converter is enabled.
pub const LIT_NOTE: [u32; 2] = [0x4c49_5431, !0x4c49_5431];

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
fn blinks(i: usize, count: u8, on: u16, off: u16, level: u16) -> Option<Seg> {
    (i < 2 * usize::from(count) - 1).then(|| {
        if i.is_multiple_of(2) {
            hold(on, level)
        } else {
            hold(off, 0)
        }
    })
}
/// Soft pulses separated by a dark pause, without a trailing pause.
fn pulses(i: usize, count: usize, up: u16, down: u16, pause: u16, level: u16) -> Option<Seg> {
    (i < 3 * count - 1).then(|| [ramp(up, 0, level), ramp(down, level, 0), hold(pause, 0)][i % 3])
}
impl Cue {
    fn seg(self, i: usize) -> Option<Seg> {
        match self {
            Self::Greeting => [ramp(300, 0, FULL), hold(700, FULL), ramp(500, FULL, 0)]
                .get(i)
                .copied(),
            Self::Seeking => pulses(i, 3, 400, 600, 400, SOFT),
            Self::Profile(n) => blinks(i, n.clamp(1, MAX_PROFILE), 120, 180, FULL),
            Self::Output(Output::Usb) => blinks(i, 1, 800, 0, FULL),
            Self::Output(Output::Ble) => pulses(i, 2, 150, 250, 150, FULL),
            Self::Battery(Cell::Own) => blinks(i, 2, 80, 160, DIM),
            Self::Battery(Cell::Peer) => blinks(i, 3, 80, 160, DIM),
        }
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
    /// Wake from System OFF.
    Wake,
    /// Watchdog, lockup or a software reset from the panic handler.
    Fault,
}
impl Reset {
    /// Decode the nRF52840 RESETREAS register.
    pub const fn from_reason(bits: u32) -> Self {
        if bits & 0b1110 != 0 {
            Self::Fault
        } else if bits & 0x001f_0000 != 0 {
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
    /// Boost converter enable.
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
    startup: u64,
    run: Option<(Cue, u64)>,
    rested: Option<u64>,
    greet: bool,
    user: Option<Cue>,
    seek: bool,
    link: Link,
    armed: [Option<u64>; 2],
    sought: Option<u64>,
    usb: bool,
    mv: Option<u16>,
    near: u8,
    low: [bool; 2],
    warned: [Option<u64>; 2],
    held: bool,
    locked: bool,
    dead: bool,
}
impl Light {
    pub fn new(right: bool, hw: &Hardware, boot: Boot) -> Self {
        // A supply reset with the lamp on means the lamp caused a brownout.
        // Keep it dark on battery for this run. The next boot tries again.
        let locked = boot.reset == Reset::Supply && boot.lit;
        Self {
            right,
            startup: u64::from(hw.startup_ms),
            run: None,
            rested: None,
            greet: boot.reset != Reset::Fault && !locked,
            user: None,
            seek: false,
            link: Link::START,
            armed: [None; 2],
            sought: None,
            usb: boot.usb,
            mv: boot.mv,
            near: 0,
            low: [false; 2],
            warned: [None; 2],
            held: false,
            locked,
            dead: false,
        }
    }
    pub fn usb(&mut self, usb: bool) {
        self.usb = usb
    }
    /// Own cell, one reading a minute from the battery monitor.
    pub fn battery(&mut self, mv: Option<u16>) {
        self.mv = mv;
        let near = mv.is_some_and(|mv| (FAINT_MV..WARN_MV).contains(&mv));
        self.near = if near { self.near.saturating_add(1) } else { 0 };
        self.low[0] = self.near >= WARN_SAMPLES
    }
    /// Right-hand cell as reported to the left over the split link.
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
    fn fit(&self, cue: Cue) -> bool {
        self.usb
            || !self.locked
                && self.mv.is_some_and(|mv| {
                    mv >= if cue == Cue::Greeting {
                        GREET_MV
                    } else {
                        FAINT_MV
                    }
                })
    }
    fn due(last: Option<u64>, every: u64, now: u64) -> bool {
        last.is_none_or(|t| now.saturating_sub(t) >= every)
    }
    fn next(&mut self, now: u64) -> Option<Cue> {
        if core::mem::take(&mut self.greet) && now <= GREET_UNTIL_MS && self.fit(Cue::Greeting) {
            return Some(Cue::Greeting);
        }
        if let Some(cue) = self.user.take()
            && self.fit(cue)
        {
            return Some(cue);
        }
        if core::mem::take(&mut self.seek)
            && self.link.seeking()
            && self.fit(Cue::Seeking)
            && Self::due(self.sought, SEEK_EVERY_MS, now)
        {
            self.sought = Some(now);
            return Some(Cue::Seeking);
        }
        for (i, cell) in [Cell::Own, Cell::Peer].into_iter().enumerate() {
            // On USB the own cell carries no load and needs no warning.
            if self.low[i]
                && !(self.usb && cell == Cell::Own)
                && self.fit(Cue::Battery(cell))
                && Self::due(self.warned[i], WARN_EVERY_MS, now)
            {
                self.warned[i] = Some(now);
                return Some(Cue::Battery(cell));
            }
        }
        None
    }
    fn frame(&self, cue: Cue, t: u64) -> Option<Frame> {
        if t >= MAX_ON_MS {
            return None;
        }
        // The enable stays high from the start-up wait to the end of the
        // cue. Blinks and fades are made by the LED switch alone.
        let (level, wake) = if t < self.startup {
            (0, self.startup - t)
        } else {
            cue.sample(t - self.startup)?
        };
        Some(Frame {
            power: true,
            level,
            wake: Some(wake.min(MAX_ON_MS - t)),
        })
    }
    pub fn poll(&mut self, now: u64) -> Frame {
        if self.dead || self.held {
            // A brief hold at boot, such as the USB source test, postpones
            // a greeting that had only begun to fade in. Every other cue is
            // stale once the hold ends.
            self.greet |= matches!(self.run, Some((Cue::Greeting, t)) if now < t + GREET_RETRY_MS);
            if self.run.is_some() {
                self.finish(now)
            }
            self.user = None;
            self.seek = false;
            return Frame::DARK;
        }
        if let Some((cue, start)) = self.run {
            if let Some(frame) = self.frame(cue, now.saturating_sub(start)) {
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
        if now < CHARGE_MS {
            // Whatever was asked for so far waits for the input capacitor.
            return Frame {
                wake: Some(CHARGE_MS - now),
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
