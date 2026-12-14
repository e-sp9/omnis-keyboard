//! PMW3610, half duplex, idle-high clock. A transaction always leaves
//! the bus in MCU transmit mode, with NCS high.
pub trait Clock {
    fn now(&self) -> u32;
    fn delay(&mut self, us: u32);
}
pub trait Wire: Clock {
    fn select(&mut self, active: bool);
    fn clock(&mut self, high: bool);
    fn output(&mut self, bit: bool);
    fn input(&self) -> bool;
    /// Float MCU before selecting RX. Select TX before driving MCU.
    fn receive(&mut self, rx: bool);
}
fn send(w: &mut impl Wire, value: u8) {
    for bit in (0..8).rev() {
        w.clock(false);
        w.output(value & (1 << bit) != 0);
        w.delay(1);
        w.clock(true);
        w.delay(1);
    }
}
pub fn write(w: &mut impl Wire, reg: u8, value: u8) {
    w.select(true);
    w.delay(1);
    send(w, reg | 128);
    send(w, value);
    w.delay(10);
    w.select(false);
}
pub fn read(w: &mut impl Wire, reg: u8) -> u8 {
    w.select(true);
    w.delay(1);
    send(w, reg & 127);
    w.receive(true);
    w.delay(4);
    let mut result = 0;
    for _ in 0..8 {
        w.clock(false);
        w.delay(1);
        w.clock(true);
        result = (result << 1) | u8::from(w.input());
        w.delay(1);
    }
    w.select(false);
    w.delay(1);
    w.receive(false);
    w.delay(1);
    result
}

pub trait Bus: Clock {
    fn reset_bus(&mut self);
    fn read(&mut self, reg: u8) -> u8;
    fn write(&mut self, reg: u8, value: u8);
    fn low(&self) -> bool;
    fn interrupted(&self) -> bool;
}
#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub enum Fault {
    Identity,
    Laser,
    SelfTest,
    Stuck,
    Interrupted,
    Resolution,
    Voltage,
    Timeout,
    Simulated,
}
#[derive(Debug, Default, PartialEq, Eq, Clone, Copy)]
pub struct Delta {
    pub x: i16,
    pub y: i16,
}
impl Delta {
    pub fn decode(x: u8, y: u8, hi: u8) -> Self {
        fn signed(lo: u8, h: u8) -> i16 {
            ((i16::from(h & 15) << 12) | (i16::from(lo) << 4)) >> 4
        }
        Self {
            x: signed(x, hi >> 4),
            y: signed(y, hi),
        }
    }
    fn add(&mut self, other: Self) {
        self.x = self.x.saturating_add(other.x);
        self.y = self.y.saturating_add(other.y);
    }
}
/// Fixed-point rotation through 35 degrees, retaining sub-count motion.
#[derive(Default)]
pub struct Rotation {
    x: i32,
    y: i32,
}
impl Rotation {
    pub fn apply(&mut self, d: Delta) -> Delta {
        let (x, y) = (i32::from(d.x), i32::from(d.y));
        self.x += 8192 * x - 5736 * y;
        self.y += 5736 * x + 8192 * y;
        let d = Delta {
            x: (self.x / 10000) as i16,
            y: (self.y / 10000) as i16,
        };
        self.x %= 10000;
        self.y %= 10000;
        d
    }
}
fn enable(b: &mut impl Bus) {
    b.write(0x41, 0xba);
    b.delay(300)
}
fn disable(b: &mut impl Bus) {
    b.delay(30);
    b.write(0x41, 0xb5);
    b.delay(30)
}
fn group(b: &mut impl Bus, ops: &[(u8, u8)]) -> Result<(), Fault> {
    enable(b);
    for &(r, v) in ops {
        if b.interrupted() {
            disable(b);
            return Err(Fault::Interrupted);
        }
        b.write(r, v);
        b.delay(30);
    }
    disable(b);
    Ok(())
}
pub fn identity(b: &mut impl Bus) -> Result<(), Fault> {
    if b.read(0) != 0x3e || b.read(0x3f) != 0xc1 {
        return Err(Fault::Identity);
    }
    Ok(())
}
pub fn status(b: &mut impl Bus) -> Result<u8, Fault> {
    let s = b.read(2);
    if s & 0x0c != 8 {
        return Err(Fault::Laser);
    }
    Ok(s)
}
pub fn reset(b: &mut impl Bus) -> Result<(), Fault> {
    b.reset_bus();
    b.delay(150);
    group(b, &[(0x3a, 0x5a)])?;
    Ok(())
}
/// Call after the reset delay. Leave the observation register clear for 10 ms.
pub fn begin_test(b: &mut impl Bus) -> Result<(), Fault> {
    group(b, &[(0x2d, 0)])
}
pub fn configure(b: &mut impl Bus, cpi: u16) -> Result<(), Fault> {
    if !(200..=3200).contains(&cpi) || !cpi.is_multiple_of(200) {
        return Err(Fault::Resolution);
    }
    if b.read(0x2d) & 15 != 15 {
        return Err(Fault::SelfTest);
    }
    identity(b)?;
    status(b)?;
    for reg in 3..=5 {
        b.read(reg);
    }
    // Normal mode with automatic Rest. MOTION remains a wake source.
    group(
        b,
        &[
            (0x11, 0x0d),
            (0x1b, 4),
            (0x1c, 4),
            (0x1d, 15),
            (0x7f, 0xff),
            (5, (cpi / 200) as u8),
            (0x7f, 0),
        ],
    )?;
    identity(b)?;
    status(b)?;
    Ok(())
}
fn delta(b: &mut impl Bus) -> Delta {
    Delta::decode(b.read(3), b.read(4), b.read(5))
}
pub fn motion(b: &mut impl Bus) -> Result<Delta, Fault> {
    let s = status(b)?;
    Ok(if s & 128 != 0 {
        delta(b)
    } else {
        Delta::default()
    })
}

#[derive(Default)]
pub struct Diagnostics {
    pending: Option<u32>,
    high: u8,
}
impl Diagnostics {
    pub fn expired(&self, now: u32) -> bool {
        self.pending
            .is_some_and(|t| now.wrapping_sub(t) >= 10_000_000)
    }
    /// Retry at most three times. A sustained stream is inconclusive, not a pass.
    pub fn check(&mut self, b: &mut impl Bus) -> Result<Delta, Fault> {
        let start = b.now();
        if self.expired(start) {
            return Err(Fault::Stuck);
        }
        let mut total = Delta::default();
        let mut high = false;
        let mut clear = false;
        let collect = |b: &mut dyn Bus, high: &mut bool, total: &mut Delta| {
            let stuck = !b.low();
            let d = Delta::decode(b.read(3), b.read(4), b.read(5));
            *high |= stuck && d != Delta::default();
            total.add(d);
        };
        let first_low = b.low();
        if status(b)? & 128 != 0 {
            let d = delta(b);
            high = !first_low && d != Delta::default();
            total.add(d)
        }
        if b.interrupted() {
            return Err(Fault::Interrupted);
        }
        enable(b);
        if status(b)? & 128 != 0 {
            collect(b, &mut high, &mut total)
        }
        // Budget 80 us per transfer (includes GPIO overhead) and 120 us
        // for closing the clock. Never start a retry beyond its deadline.
        'retry: for _ in 0..4 {
            if b.interrupted() || b.now().wrapping_sub(start) > 5750 {
                break;
            }
            b.write(2, 0);
            let t0 = b.now();
            for at in [50u32, 1000] {
                let elapsed = b.now().wrapping_sub(t0);
                let wait = at.saturating_sub(elapsed);
                if b.now().wrapping_sub(start).saturating_add(wait) > 5780 || b.interrupted() {
                    break 'retry;
                }
                b.delay(wait);
                if b.interrupted() || b.now().wrapping_sub(start) > 5780 {
                    break 'retry;
                }
                let low = b.low();
                let moving = status(b)? & 128 != 0;
                if at == 50 && b.now().wrapping_sub(t0) > 100 {
                    break 'retry;
                }
                if moving {
                    if b.now().wrapping_sub(start) > 5600 {
                        break 'retry;
                    }
                    collect(b, &mut high, &mut total);
                    continue 'retry;
                }
                if !low {
                    clear = true;
                    break 'retry;
                }
                if at == 1000 {
                    return Err(Fault::Stuck);
                }
            }
        }
        disable(b);
        self.high = if high { self.high + 1 } else { 0 };
        if self.high >= 3 || self.expired(b.now()) {
            return Err(Fault::Stuck);
        }
        if clear && b.now().wrapping_sub(start) <= 6000 {
            self.pending = None
        } else {
            self.pending.get_or_insert(start);
        }
        Ok(total)
    }
}
