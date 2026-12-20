//! Status light under Space (left) and Enter (right). Dark unless an event
//! asks for a cue. `Light` picks the cue and its levels, in milliseconds
//! since boot, with levels in permille of the standard cue brightness as the
//! eye sees it. `Sequencer` turns each request into the two pin levels, in
//! microseconds, for the normal image and the bench alike. All board facts
//! and tunables are in this file.
use crate::pins::pin;

/// Board contract, as fixed in the schematic.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hardware {
    /// Load switch that feeds the input capacitors of the boost converter.
    pub enable: u8,
    /// Gate of the LED low-side switch, driven by PWM. A peak hold on the
    /// gate also enables the boost converter.
    pub pwm: u8,
    /// Level that turns each output on. Pull resistors hold the opposite.
    pub enable_high: bool,
    pub pwm_high: bool,
    /// From the enable rising to the first PWM pulse.
    pub settle_ms: u16,
    /// On a planned turn-off, from the last PWM pulse to the enable falling.
    pub release_ms: u16,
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
/// when a cue starts and falls once when it ends. It is also AIN7, which no
/// SAADC channel selects.
///
/// The enable closes a load switch that ramps slowly and charges the input
/// capacitors of the boost converter: about 95 ms typically, at most 152 ms.
/// The board fixes `settle_ms` at 160 ms. The converter runs only while PWM
/// pulses come, since a peak hold on the LED switch's gate drives its
/// enable. The hold needs 1 kHz to 5 kHz and at least 5% duty, so a level
/// above zero never maps below `floor`, and zero stops the PWM with the pin
/// low. Without pulses the converter stops within 28 ms. A planned turn-off
/// waits that long before the enable falls, so the converter never loses
/// its input while it runs.
///
/// The LED passes about 1.07 mA and gives about 44 mcd at 100% duty. Level
/// `FULL` is 75% duty, about 33 mcd, at 2 kHz.
pub const LAMP: Hardware = Hardware {
    enable: pin(0, 31),
    pwm: pin(1, 0),
    enable_high: true,
    pwm_high: true,
    settle_ms: 160,
    release_ms: 28,
    prescaler: 4,
    top: 500,
    peak: 750,
    floor: 50,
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

/// No light this long after boot or a wake from System OFF. The board no
/// longer needs the wait; it keeps the greeting 2 s after boot, as before.
pub const BOOT_MS: u64 = 2_000;
/// The stop check of the optical supply samples the system rail only after
/// the enable has been low this long, and the optical supply never rises
/// sooner after it fell. The load switch opens about 10 us after the enable
/// falls, and nothing on the lamp side feeds the rail after that.
pub const QUIET_US: u32 = 1_000;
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
/// longest one, the wait for a host, keeps the enable high for 3.99 s.
pub const CUE_MS: u64 = 4_400;
/// Dark time between two cues.
pub const GAP_MS: u64 = 400;
pub const FULL: u16 = 1000;
/// 48% of the standard duty: 36% duty, about 16 mcd.
pub const SOFT: u16 = 693;
/// 27% of the standard duty: 20% duty, about 9 mcd.
pub const DIM: u16 = 516;
/// On battery, no cue at all unless the last reading taken with the lamp
/// dark, since the battery last took over, is at least this: the level at
/// which the battery monitor asks for a new cell. The board takes at most
/// 18.4 mA more from the system rail while the input capacitors charge. On
/// top of a 4.9 mA radio burst, through 0.8195 ohm in series with an old
/// alkaline cell at 70% converter efficiency and with the 21.63 mV reading
/// error, a 1150 mV reading leaves the cell at about 1047 mV: above 1025 mV,
/// the highest voltage at which the hardware may shut down.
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
/// With D+ connected, the enable rises only on a last VBUS_MON reading at
/// or above `START_LIGHT_MV`. While it is high, D+ holds only at or above
/// `KEEP_LIT_MV` instead of 4626 mV, and the lamp goes dark before D+ does.
pub const START_LIGHT_MV: u16 = 4_733;
pub const KEEP_LIT_MV: u16 = 4_643;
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
    /// On USB, whether the enable may rise: the plug-in checks are done and,
    /// with D+ connected, VBUS read at least `START_LIGHT_MV`.
    pub fn bus(&mut self, ready: bool) {
        self.bus = ready
    }
    /// A new reading of the own cell, one a minute from the battery monitor.
    /// It also becomes the reading that permits light on battery.
    pub fn battery(&mut self, mv: Option<u16>) {
        self.cell = mv;
        let near = mv.is_some_and(|mv| (FAINT_MV..WARN_MV).contains(&mv));
        self.near = if near { self.near.saturating_add(1) } else { 0 };
        self.low[0] = self.near >= WARN_SAMPLES
    }
    /// The reading that permits light on battery, `None` once the power task
    /// has revoked it.
    pub fn cell(&mut self, mv: Option<u16>) {
        self.cell = mv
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
    /// May the cue start now?
    fn fit(&self, cue: Cue) -> bool {
        if self.usb {
            self.bus
        } else {
            let least = if cue == Cue::Greeting {
                GREET_MV
            } else {
                FAINT_MV
            };
            !self.locked && self.cell.is_some_and(|mv| mv >= least)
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
        if t >= CUE_MS {
            return None;
        }
        // The enable stays high from the settling wait to the end of the
        // cue. Blinks and fades are made by the LED switch alone.
        let (level, wake) = if t < self.settle {
            (0, self.settle - t)
        } else {
            cue.sample(t - self.settle)?
        };
        Some(Frame {
            power: true,
            level,
            wake: Some(wake.min(CUE_MS - t)),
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
            if self.keep()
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

/// What the device knows each time it drives the pins.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Permit {
    /// System OFF requested, or the cutoff fired. Never lit again.
    pub dead: bool,
    /// The power task forbids light.
    pub held: bool,
    pub usb: bool,
    /// See `Light::bus`.
    pub bus: bool,
    /// USB suspended on this hand.
    pub suspended: bool,
    /// The reading that permits light on battery, if any.
    pub cell: Option<u16>,
}
/// Whether the enable may rise now, and whether a lit lamp may stay lit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gate {
    pub start: bool,
    pub keep: bool,
}
impl Gate {
    pub const OPEN: Self = Self {
        start: true,
        keep: true,
    };
    pub const SHUT: Self = Self {
        start: false,
        keep: false,
    };
}
impl Permit {
    pub fn gate(self) -> Gate {
        let keep = !self.dead
            && !self.held
            && !self.suspended
            && (self.usb || self.cell.is_some_and(|mv| mv >= FAINT_MV));
        Gate {
            start: keep && (!self.usb || self.bus),
            keep,
        }
    }
}
/// USB path: may the enable rise? `plugged`: `PLUG_MS` have passed since
/// USB came. `checked`: the plug-in checks are done, on the left the source
/// test. `vbus`: the last VBUS_MON reading while D+ is connected.
pub fn bus_ready(plugged: bool, checked: bool, connected: bool, vbus: Option<u16>) -> bool {
    plugged && checked && (!connected || vbus.is_some_and(|mv| mv >= START_LIGHT_MV))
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
    /// False when light was asked for and the lamp is dark.
    pub shown: bool,
    /// `CAP_MS` ended the light in this step.
    pub capped: bool,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    Dark,
    On { rise: u64 },
    Off { rise: u64, since: u64 },
}
/// Pin sequence shared by the normal image and the bench. The enable rises
/// only when the gate allows a start. The PWM stays stopped until the
/// enable has been high for `settle_ms`; the wanted compare value meanwhile
/// waits. Asked to stop, it stops the PWM and lowers the enable
/// `release_ms` later. A closed gate or `CAP_MS` lowers both at once.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sequencer {
    phase: Phase,
}
impl Default for Sequencer {
    fn default() -> Self {
        Self::new()
    }
}
impl Sequencer {
    pub const fn new() -> Self {
        Self { phase: Phase::Dark }
    }
    /// Both pins were driven low from elsewhere.
    pub fn cut(&mut self) {
        self.phase = Phase::Dark
    }
    /// The enable is high.
    pub fn lit(&self) -> bool {
        self.phase != Phase::Dark
    }
    /// Microseconds at which the enable rose, while it is high.
    pub fn rise(&self) -> Option<u64> {
        match self.phase {
            Phase::Dark => None,
            Phase::On { rise } | Phase::Off { rise, .. } => Some(rise),
        }
    }
    /// `now` in microseconds, never decreasing. `power` and `ticks` are the
    /// wanted enable and PWM compare value.
    pub fn step(&mut self, hw: &Hardware, now: u64, power: bool, ticks: u16, gate: Gate) -> Step {
        let settle = u64::from(hw.settle_ms) * 1000;
        let release = u64::from(hw.release_ms) * 1000;
        let cap = CAP_MS * 1000;
        let dark = |shown, capped| Step {
            pins: Pins::DARK,
            wake: None,
            shown,
            capped,
        };
        if self.phase == Phase::Dark && power && gate.start {
            self.phase = Phase::On { rise: now }
        }
        let (rise, falling) = match self.phase {
            Phase::Dark => return dark(!power, false),
            Phase::On { rise } => (rise, None),
            Phase::Off { rise, since } => (rise, Some(since)),
        };
        let on = now.saturating_sub(rise);
        if !gate.keep || on >= cap {
            self.phase = Phase::Dark;
            return dark(!power, gate.keep);
        }
        let left = cap - on;
        let high = |ticks, wake: u64| Step {
            pins: Pins {
                enable: true,
                ticks,
            },
            wake: Some(wake.min(left)),
            shown: true,
            capped: false,
        };
        if power {
            // Lit again before the enable fell: no new settling wait.
            self.phase = Phase::On { rise };
            return if on < settle {
                high(0, settle - on)
            } else {
                high(hw.pulse(ticks), left)
            };
        }
        let since = falling.unwrap_or(now);
        let off = now.saturating_sub(since);
        if off >= release {
            self.phase = Phase::Dark;
            return dark(true, false);
        }
        self.phase = Phase::Off { rise, since };
        high(0, release - off)
    }
}
