//! The error budget behind every voltage limit, run through the firmware's
//! own arithmetic. The calibration takes one session on USB without a cell
//! and an ordinary tester. It and every later reading draw each error on
//! their own, in either direction, so the errors can add instead of cancel.
use omnis_core::calibration::{
    CAPTURE_TEMP, Capture, Gains, MODEL_SPAN, Point, RUN_SPAN, START_SPAN, STOP_SPAN, TEMP_ERROR,
    holds,
};
use omnis_core::light::{GREET_MV, WARN_MV};
use omnis_core::power::*;

/// The converter's error at a code, in steps of 12 bits: what the offset
/// calibration leaves (±2 steps of 10 bits), INL and half a step.
const OFFSET: f64 = 8.0;
const INL: f64 = 4.7;
const HALF: f64 = 0.5;
/// What the offset moves from the zero reading to the end of a session. The
/// data sheet gives no figure, so prototypes must confirm this one.
const OFFSET_MOVES: f64 = 1.0;
/// Gain of the converter: ±3 % at gain 1/6, −3 % to +4 % at gain 1. It
/// moves by 0.02 %/K.
const GAIN_6: (f64, f64) = (0.97, 1.03);
const GAIN_1: (f64, f64) = (0.97, 1.04);
const GAIN_PER_K: f64 = 200e-6;
/// From the calibration to the use.
const KELVIN: f64 = MODEL_SPAN as f64 / 4.0;

/// The tester: 1 % and three digits of `digit` mV. The lowest and highest
/// value it can show, both whole digits.
fn tester(v: f64, digit: f64) -> (u32, u32) {
    let off = v * 0.01 + 3.0 * digit;
    let lo = ((v - off - 1e-6) / digit).ceil() * digit;
    let hi = ((v + off + 1e-6) / digit).floor() * digit;
    (lo as u32, hi as u32)
}
/// `n + 1` steps over a range, both ends included.
fn steps((lo, hi): (f64, f64), n: u32) -> impl Iterator<Item = f64> {
    (0..=n).map(move |i| lo + (hi - lo) * f64::from(i) / f64::from(n))
}

/// A channel whose offset stays in the readings.
struct Plain {
    channel: Channel,
    /// Converter and divider together.
    gain: (f64, f64),
    /// Gain and divider, per kelvin.
    drift: f64,
    /// Fixed error of one reading in mV.
    fixed: f64,
}
impl Plain {
    /// The lowest and the highest code of a true voltage.
    fn codes(&self, gain: f64, v: f64, kelvin: f64) -> (i16, i16) {
        let (num, den) = self.channel.scale();
        let lsb = f64::from(num) / f64::from(den) / 4096.0;
        let err = OFFSET + INL + HALF + gain * self.fixed / lsb;
        let drift = self.drift * kelvin;
        let lo = gain * (1.0 - drift) * v / lsb - err;
        let hi = gain * (1.0 + drift) * v / lsb + err;
        ((lo - 1e-6).ceil() as i16, (hi + 1e-6).floor() as i16)
    }
    /// The lowest and the highest reading with the gains a calibration may
    /// have left. `None` where the code is out of range, which is a fault.
    fn reads(&self, gain: f64, v: f64, ppm: (u32, u32)) -> (Option<Reading>, Option<Reading>) {
        let (lo, hi) = self.codes(gain, v, KELVIN);
        (
            Reading::convert(self.channel, lo, ppm.0),
            Reading::convert(self.channel, hi, ppm.1),
        )
    }
    fn nominal(&self, gain: f64, v: f64) -> (u32, u32) {
        let (lo, hi) = self.codes(gain, v, 0.0);
        let mv = |code| u32::from(self.channel.mv(code).unwrap());
        (mv(lo), mv(hi))
    }
}
fn low(r: (Option<Reading>, Option<Reading>)) -> Reading {
    r.0.unwrap()
}
fn high(r: (Option<Reading>, Option<Reading>)) -> Reading {
    r.1.unwrap()
}

/// VSYS straight at the converter.
const SYSTEM: Plain = Plain {
    channel: Channel::System,
    gain: GAIN_6,
    drift: GAIN_PER_K,
    fixed: 0.0,
};
/// VSYS on USB by the data sheets: the regulator's 1 %, its line and load
/// regulation in full and the switch behind it.
const ON_USB: (f64, f64) = (3211.0, 3333.0);
/// The lowest VSYS on a good cell and the highest.
const ON_CELL: (f64, f64) = (2818.0, 3113.0);

/// A capture that is fine for every channel, to vary one of them.
fn middling() -> Capture {
    Capture {
        system: 3272,
        usb: Point {
            nominal: 5000,
            tester: 5000,
        },
        sensor: Point {
            nominal: 1900,
            tester: 1900,
        },
        temperature: 96,
    }
}
fn system_ppm(nominal: u32) -> u32 {
    let c = Capture {
        system: nominal,
        ..middling()
    };
    Gains::derive(false, c)
        .expect("a good board calibrates")
        .ppm(Channel::System)
}
/// The lowest and highest gain of the system channel for each converter.
fn system() -> impl Iterator<Item = (f64, (u32, u32))> {
    steps(SYSTEM.gain, 60).map(|gain| {
        (
            gain,
            (
                system_ppm(SYSTEM.nominal(gain, ON_USB.1).1),
                system_ppm(SYSTEM.nominal(gain, ON_USB.0).0),
            ),
        )
    })
}
#[test]
fn the_system_voltage_needs_no_tester() {
    // The middle of the range the parts allow, so the error is the least.
    assert_eq!(f64::from(SYSTEM_REFERENCE_MV), (ON_USB.0 + ON_USB.1) / 2.0);
    for (gain, ppm) in system() {
        // A good board always works, on the cell and on USB.
        for v in steps(ON_CELL, 20) {
            let lowest = low(SYSTEM.reads(gain, v, ppm));
            assert!(lowest.at_least(SYSTEM_MIN_MV), "{gain} {v} {lowest:?}");
        }
        for v in steps(ON_USB, 20) {
            let r = SYSTEM.reads(gain, v, ppm);
            assert!(low(r).within(SYSTEM_BENCH_MV) && high(r).within(SYSTEM_BENCH_MV));
            assert!(low(r).at_least(SYSTEM_USB_MIN_MV));
        }
        // No reading claims more than there is. The time to close the stop
        // record is budgeted from this.
        for v in (2200..=3400).map(f64::from) {
            let highest = high(SYSTEM.reads(gain, v, ppm)).floor();
            assert!(f64::from(least_system(highest)) <= v * 1000.0, "{gain} {v}");
        }
    }
    // So every limit lies above the whole band of the power-fail comparator.
    let warned = u32::from(POF_MV.1) * 1000;
    for limit in [FLASH_MV, FLASH_USB_MV, SYSTEM_MIN_MV, SYSTEM_USB_MIN_MV] {
        assert!(least_system(limit) > warned, "{limit}");
    }
    const { assert!(SYSTEM_MIN_MV > FLASH_MV && SYSTEM_USB_MIN_MV > FLASH_USB_MV) };
}

/// The chip's VBUS through a divider of two 1 % arms.
const VBUS: Plain = Plain {
    channel: Channel::Usb,
    gain: (GAIN_1.0 * (1.0 - 0.0190), GAIN_1.1 * (1.0 + 0.0193)),
    drift: GAIN_PER_K + 191e-6,
    // The converter's input resistance, and 10 nA of leakage.
    fixed: 11.1,
};
/// The chip's VBUS on an ordinary port, 4.75 to 5.25 V at the connector of
/// the keyboard. The board, the flat cable and the harness take up to
/// 1.600 Ω, and the regulator before the chip gives 5.11 V at most and drops
/// 10 mV per mA of the USB core.
fn port(milliamps: f64, core: f64) -> (f64, f64) {
    (4750.0 - milliamps * 1.6 - core * 10.0, 5110.0)
}
/// The lowest and highest gain of the VBUS channel for a converter
/// calibrated at `v`, `None` where the bench refuses every value.
fn vbus_ppm(gain: f64, v: f64) -> Option<(u32, u32)> {
    let nominal = VBUS.nominal(gain, v);
    let shown = tester(v, 10.0);
    let (least, most) = VBUS_REFERENCE_MV;
    let shown = (shown.0.max(least.into()), shown.1.min(most.into()));
    let ppm = |nominal, tester| {
        let c = Capture {
            usb: Point { nominal, tester },
            ..middling()
        };
        Gains::derive(false, c)
            .expect("a good board calibrates")
            .ppm(Channel::Usb)
    };
    (shown.0 <= shown.1).then(|| (ppm(nominal.1, shown.0), ppm(nominal.0, shown.1)))
}
#[test]
fn an_ordinary_port_connects_and_holds() {
    // Before D+: the keyboard alone. After it: the USB core as well.
    let (idle, busy) = (port(27.5, 0.0), port(40.0, 7.5));
    assert_eq!((idle.0, busy.0), (4706.0, 4611.0));
    // Whatever such a port gives, the tester shows a value the bench takes.
    let (lo, hi) = (tester(idle.0, 10.0).0, tester(idle.1, 10.0).1);
    assert!(lo >= VBUS_REFERENCE_MV.0.into() && hi <= VBUS_REFERENCE_MV.1.into());
    let mut cases = 0;
    for gain in steps(VBUS.gain, 60) {
        for calibrated in (4500..=5110).step_by(10).map(f64::from) {
            let Some(ppm) = vbus_ppm(gain, calibrated) else {
                continue;
            };
            cases += 1;
            let reads = |v| VBUS.reads(gain, v, ppm);
            for v in steps(idle, 40) {
                for r in [low(reads(v)), high(reads(v))] {
                    let burst = [Some(r); CONNECT_SAMPLES];
                    assert_eq!(
                        Source::qualify(true, burst),
                        Source::Qualified,
                        "{gain} {calibrated} {v} {r:?}"
                    );
                }
            }
            for v in steps(busy, 40) {
                for r in [low(reads(v)), high(reads(v))] {
                    assert!(Source::Qualified.keep(r), "{gain} {calibrated} {v} {r:?}");
                }
            }
            // Too little never connects, and does not hold.
            for v in (0..=4240).step_by(20).map(f64::from) {
                assert!(!high(reads(v)).at_least(VBUS_CONNECT_MV), "{gain} {v}");
            }
            for v in (0..=4160).step_by(20).map(f64::from) {
                assert!(!Source::Qualified.keep(high(reads(v))), "{gain} {v}");
            }
            // Too much never does either, well below the 5.8 V the chip
            // stands. The highest code of the converter is far above.
            for v in (5650..=8000).step_by(50).map(f64::from) {
                let r = low(reads(v));
                assert!(!vbus_ok(r), "{gain} {calibrated} {v} {r:?}");
                assert_eq!(
                    Monitor::default().observe(Source::Qualified, Some(r), false),
                    Link::Disconnect
                );
            }
        }
    }
    assert!(cases > 3000);
    // What keeps D+ also connects or keeps, never the other way round.
    const { assert!(VBUS_KEEP_MV < VBUS_CONNECT_MV && VBUS_CONNECT_MV < VBUS_MAX_MV) };
}

/// The cell through a divider of two 1 % arms. Nobody measures the gain of
/// this channel, so its tolerance is part of every reading. The drift counts
/// from the 25 °C of the data sheets.
const CELL: Plain = Plain {
    channel: Channel::Battery,
    gain: (GAIN_1.0 * (1.0 - 0.0180), GAIN_1.1 * (1.0 + 0.0184)),
    drift: GAIN_PER_K + 182e-6,
    // 10 nA of leakage.
    fixed: 10.0,
};
#[test]
fn the_cell_limits_hold_without_a_calibration() {
    let g = Gains::derive(false, middling()).unwrap();
    let nominal = g.ppm(Channel::Battery);
    assert_eq!(nominal, 1_000_000);
    let reads = |gain, v| CELL.reads(gain, v, (nominal, nominal));
    for gain in steps(CELL.gain, 200) {
        // A half that boots has at least 1.08 V.
        assert!(!high(reads(gain, 1080.0)).at_least(FAINT_MV), "{gain}");
        // A cell from 1.30 V on always boots it.
        for v in steps((1300.0, 1700.0), 20) {
            assert!(low(reads(gain, v)).at_least(FAINT_MV), "{gain} {v}");
        }
        // While M_load does not count towards empty, the cell keeps over
        // 1.0 V in a radio burst.
        let load = |r: Reading| under_load(Some(r.floor()), false).unwrap();
        let v = 1000.0 + f64::from(TX_SAG_MV);
        assert!(load(high(reads(gain, v))) <= EMPTY_MV, "{gain}");
        // One from 1.25 V on never counts.
        for v in steps((1250.0, 1700.0), 20) {
            assert!(load(low(reads(gain, v))) > EMPTY_MV, "{gain} {v}");
        }
    }
    // The greeting and the warning keep their distance from the limit.
    assert_eq!((GREET_MV, WARN_MV), (FAINT_MV + 50, FAINT_MV + 50));
    assert_eq!((FAINT_MV, EMPTY_MV), (1190, 1105));
}
#[test]
fn a_cell_in_the_holder_is_never_taken_for_none() {
    // The bench and the periodic reading on USB call a cell absent below
    // this. An alkaline cell is flat long before, and the holder without a
    // cell reads zero.
    for gain in steps(CELL.gain, 60) {
        let at = |v| CELL.reads(gain, v, (1_000_000, 1_000_000));
        assert!(low(at(400.0)).at_least(CELL_ABSENT_MV), "{gain}");
        assert!(!high(at(200.0)).at_least(CELL_ABSENT_MV), "{gain}");
    }
}

/// SENS_MON. Its zero reading takes the offset out, see `Zero`.
mod sensor {
    use super::*;
    /// 1 step of 12 bits at the rail, in mV.
    pub const LSB: f64 = 600.0 * 1143.0 / 143.0 / 4096.0;
    /// The sampling capacitor before a conversion holds anything from 0 to
    /// 0.6 V and gives its charge to the divider's filter. This is the whole
    /// of that range, at the rail.
    const SWING: f64 = LSB * 4096.0 * 2.5 / (7650.0 + 2.5);
    /// The rail that gives 0.6 V at the pin.
    const FULL: f64 = LSB * 4096.0;
    /// So a reading of the rail `v` can come out this much too high or low,
    /// and a zero reading only too high.
    pub fn above(v: f64) -> f64 {
        SWING * (1.0 - v / FULL)
    }
    pub fn below(v: f64) -> f64 {
        SWING * v / FULL
    }
    pub const ZERO_ABOVE: f64 = SWING;
    /// Leakage change of 10 nA through the divider, at the rail. A leak to
    /// ground does not show with the rail down, so the zero reading is not
    /// credited with it.
    pub const LEAK: f64 = 10.0;
    /// Upper arm of the divider over its total, the weight of an error in
    /// either arm.
    const ARM: f64 = 1000.0 / 1143.0;
    /// The gain, and the divider at 100 ppm/K for the upper arm and
    /// 25 ppm/K for the lower one.
    pub fn drift(kelvin: f64) -> f64 {
        kelvin * (GAIN_PER_K + ARM * 125e-6)
    }
    /// Converter times divider, of 1 % and 0.1 % arms.
    pub const GAIN: (f64, f64) = (
        GAIN_1.0 * (1.0 - ARM * 0.011),
        GAIN_1.1 * (1.0 + ARM * 0.0112),
    );
    /// The error of a code less its zero, without INL at the zero: INL at
    /// the code and two roundings.
    pub const NET: f64 = INL + HALF + HALF;
}
use sensor::{GAIN, LEAK, LSB, NET, ZERO_ABOVE};

/// What the regulator's data sheet and the switch behind it allow.
const RAIL: (f64, f64) = (1840.0, 1958.0);
/// Never on the sensor: below its range, and above it.
const LOW: f64 = 1700.0;
const HIGH: f64 = 2100.0;

/// The lowest and the highest `ZERO_SAMPLES`-fold net code of a true rail.
/// `zero_inl` is the INL at the zero code. It is the same in every zero
/// reading of one chip, at the calibration and later.
fn net(gain: f64, v: f64, zero_inl: f64, used: bool, kelvin: f64) -> (f64, f64) {
    let (drift, leak, moves) = if used {
        (sensor::drift(kelvin), LEAK, OFFSET_MOVES)
    } else {
        (0.0, 0.0, 0.0)
    };
    let e = NET + moves;
    let least = (1.0 - drift) * v - sensor::below(v) - ZERO_ABOVE - leak;
    let most = (1.0 + drift) * v + sensor::above(v) + leak;
    let n = f64::from(ZERO_SAMPLES);
    (
        n * (gain * least / LSB - e - zero_inl),
        n * (gain * most / LSB + e - zero_inl),
    )
}
fn exact(net: f64, ppm: u32) -> f64 {
    net * LSB * f64::from(ppm) / 1e6 / f64::from(ZERO_SAMPLES)
}
/// The gain the bench seals for a nominal word and a tester reading.
fn sealed_ppm(nominal: u32, tester: u32) -> Option<u32> {
    let c = Capture {
        sensor: Point { nominal, tester },
        ..middling()
    };
    Gains::derive(true, c).map(|g| g.ppm(Channel::Sensor))
}
/// The nominal word for a net sum, by the board's scale.
fn word(sum: u32) -> u32 {
    let zero = Zero::new(0).unwrap();
    let code = sum.div_euclid(ZERO_SAMPLES);
    // Whole codes go through the firmware. The rest is the same formula.
    if sum == code * ZERO_SAMPLES {
        return zero.mv(code as i16).unwrap().into();
    }
    (f64::from(sum) * LSB / f64::from(ZERO_SAMPLES)).round() as u32
}

/// Room in mV, never rounded: a good rail over the lower and under the upper
/// limit, 1,700 mV under the lower one and 2,100 mV over the upper one.
/// Negative means that the window fails.
type Margins = [f64; 4];
fn worst(a: Margins, b: Margins) -> Margins {
    core::array::from_fn(|i| a[i].min(b[i]))
}
fn room(least: f64, most: f64, zero_inl: f64, kelvin: f64, ppm: u32) -> Margins {
    let (lo, hi) = (f64::from(SENSOR_MV.0), f64::from(SENSOR_MV.1));
    let low = |v| exact(net(least, v, zero_inl, true, kelvin).0, ppm);
    let high = |v| exact(net(most, v, zero_inl, true, kelvin).1, ppm);
    [
        low(RAIL.0) - lo,
        hi - high(RAIL.1),
        lo - high(LOW),
        low(HIGH) - hi,
    ]
}
/// The worst margins over every converter gain and calibration rail. The
/// calibration is a whole net sum and a whole mV of the tester, so there are
/// finitely many. Each one bounds the converter gain that can have given it,
/// and a reading only moves one way with the gain, so the ends of that range
/// are the worst cases. In the INL at the zero the margins are straight
/// lines with at most one bend, where an end meets the converter's own
/// range, so the ends and the bends decide.
fn margins(kelvin: f64) -> Margins {
    let n = f64::from(ZERO_SAMPLES);
    let (from, to) = SENSOR_REFERENCE_MV;
    let next = std::sync::atomic::AtomicU32::new(from.into());
    let work = || {
        let mut m = [f64::MAX; 4];
        loop {
            let shown = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if shown > to.into() {
                return m;
            }
            // True rails that the tester can show like this.
            let r = f64::from(shown);
            let (vmin, vmax) = ((r - 3.0) / 1.01 - 1e-6, (r + 3.0) / 0.99 + 1e-6);
            let least_at = |c: f64, inl: f64| (c - NET + inl) * LSB / (vmax + sensor::above(vmax));
            let most_at = |c: f64, inl: f64| {
                (c + NET + inl) * LSB / (vmin - sensor::below(vmin) - ZERO_ABOVE)
            };
            for sum in 1400 * ZERO_SAMPLES..1900 * ZERO_SAMPLES {
                let c = f64::from(sum) / n;
                if least_at(c, -INL) > GAIN.1 || most_at(c, INL) < GAIN.0 {
                    continue;
                }
                let Some(ppm) = sealed_ppm(word(sum), shown) else {
                    continue;
                };
                // Where each end reaches the converter's range.
                let bend = |at: &dyn Fn(f64, f64) -> f64, g: f64| {
                    let (a, b) = (at(c, 0.0), at(c, 1.0));
                    ((g - a) / (b - a)).clamp(-INL, INL)
                };
                for inl in [
                    -INL,
                    INL,
                    bend(&least_at, GAIN.0),
                    bend(&least_at, GAIN.1),
                    bend(&most_at, GAIN.0),
                    bend(&most_at, GAIN.1),
                ] {
                    let (least, most) = (least_at(c, inl), most_at(c, inl));
                    if least > GAIN.1 + 1e-9 || most < GAIN.0 - 1e-9 {
                        continue;
                    }
                    let (least, most) = (least.max(GAIN.0), most.min(GAIN.1));
                    m = worst(m, room(least, most, inl, kelvin, ppm));
                }
            }
        }
    };
    std::thread::scope(|s| {
        let threads: Vec<_> = (0..std::thread::available_parallelism().map_or(1, |n| n.get()))
            .map(|_| s.spawn(work))
            .collect();
        threads
            .into_iter()
            .map(|t| t.join().unwrap())
            .fold([f64::MAX; 4], worst)
    })
}

/// One conversion as the board makes it: the worst codes, rounded as the
/// converter rounds them, for an offset and an INL at the zero.
struct Chip {
    gain: f64,
    offset: f64,
    zero_inl: f64,
}
impl Chip {
    /// Eight equal codes. `up`: with the sampling capacitor full before it.
    fn zero(&self, up: bool) -> Zero {
        let kick = if up {
            self.gain * ZERO_ABOVE / LSB
        } else {
            0.0
        };
        let code = (self.offset + self.zero_inl + kick).round() as i32;
        Zero::new(code * ZERO_SAMPLES as i32).expect("a good board has a zero")
    }
    fn code(&self, v: f64, up: bool, used: bool) -> i16 {
        let (drift, leak, moves) = if used {
            (sensor::drift(KELVIN), LEAK, OFFSET_MOVES)
        } else {
            (0.0, 0.0, 0.0)
        };
        let x = if up {
            self.gain * ((1.0 + drift) * v + sensor::above(v) + leak) / LSB + INL + moves
        } else {
            self.gain * ((1.0 - drift) * v - sensor::below(v) - leak) / LSB - INL - moves
        };
        (x + self.offset).round() as i16
    }
    /// The gain sealed with every error in one direction: readings later
    /// come out too high for `up`.
    fn seal(&self, v: f64, up: bool) -> Option<u32> {
        let nominal = self.zero(up).mv(self.code(v, !up, false))?;
        let (lo, hi) = tester(v, 1.0);
        sealed_ppm(nominal.into(), if up { hi } else { lo })
    }
    fn reads(&self, v: f64, up: bool, ppm: u32) -> Option<Reading> {
        Reading::above(self.zero(!up), self.code(v, up, true), ppm)
    }
}

#[test]
fn a_good_rail_always_passes_and_a_bad_one_never() {
    assert_eq!(SENSOR_MV, (1769, 2028));
    // The firmware lets the die move this far, by a sensor that may be off
    // by 5 °C each time: together the 25 K of the model.
    assert_eq!((RUN_SPAN, TEMP_ERROR, MODEL_SPAN), (60, 40, 100));
    assert_eq!(KELVIN, 25.0);
    // At every change up to that, each side keeps room.
    let mut last = [f64::MAX; 4];
    for kelvin in [0.0, 5.0, 10.0, 15.0, 20.0, 25.0] {
        let m = margins(kelvin);
        println!("{kelvin} K: {m:.2?} mV");
        assert!(m.iter().all(|&v| v > 0.0), "{kelvin} K: {m:?}");
        assert!((0..4).all(|i| m[i] <= last[i]), "{kelvin} K: {m:?}");
        last = m;
    }
}
#[test]
fn the_firmware_judges_simulated_boards_right() {
    let (mut cases, mut found) = (0, [f64::MAX; 4]);
    for gain in steps(GAIN, 40) {
        for (offset, later) in [
            (-OFFSET, -OFFSET),
            (-OFFSET, OFFSET),
            (OFFSET, -OFFSET),
            (OFFSET, OFFSET),
        ] {
            for zero_inl in [-INL, 0.0, INL] {
                let at = |offset| Chip {
                    gain,
                    offset,
                    zero_inl,
                };
                for rail in (1840..=1958).step_by(2).map(f64::from) {
                    // The next offset calibration may leave another offset.
                    let (bench, normal) = (at(offset), at(later));
                    let [low, high] = [false, true].map(|up| {
                        // Every tester reading of a good rail is taken.
                        bench.seal(rail, up).expect("a good board calibrates")
                    });
                    cases += 1;
                    for v in [RAIL.0, 1900.0, RAIL.1] {
                        for (up, ppm) in [(false, low), (true, high)] {
                            let r = normal.reads(v, up, ppm).unwrap();
                            assert!(r.within(SENSOR_MV), "{gain} {rail} {v} {r:?}");
                        }
                    }
                    for v in [0.0, 1000.0, 1600.0, LOW] {
                        let r = normal.reads(v, true, high).unwrap();
                        assert!(!r.at_least(SENSOR_MV.0), "{gain} {rail} {v} {r:?}");
                    }
                    for v in [HIGH, 2200.0, 3000.0, 4400.0, 5000.0] {
                        // No reading at all is a fault as well.
                        let r = normal.reads(v, false, low);
                        assert!(
                            r.is_none_or(|r| !r.at_most(SENSOR_MV.1)),
                            "{gain} {rail} {v} {r:?}"
                        );
                    }
                    let value = |v, up, ppm| {
                        let r: Reading = normal.reads(v, up, ppm).unwrap();
                        f64::from(if up { r.ceil() } else { r.floor() })
                    };
                    let (lo, hi) = (f64::from(SENSOR_MV.0), f64::from(SENSOR_MV.1));
                    found = worst(
                        found,
                        [
                            value(RAIL.0, false, low) - lo,
                            hi - value(RAIL.1, true, high),
                            lo - value(LOW, true, high),
                            value(HIGH, false, low) - hi,
                        ],
                    );
                }
            }
        }
    }
    // Rounded to whole mV here, so up to 1 mV less than exact. No board
    // comes out worse than the bound of the test above.
    println!("{cases} boards: {found:?} mV");
    assert_eq!(cases, 41 * 4 * 3 * 60);
    let bound = margins(KELVIN);
    assert!((0..4).all(|i| bound[i] <= found[i] + 1.0), "{bound:?}");
}
#[test]
fn the_zero_reading_and_the_temperature_limit_are_both_needed() {
    // With the offset left in, a good rail can read more than one of
    // 2,100 mV on another board, so no limit would do.
    let zero = Zero::new(0).unwrap();
    let (mut good, mut bad) = (0, u16::MAX);
    for gain in steps(GAIN, 40) {
        let at = |offset| Chip {
            gain,
            offset,
            zero_inl: 0.0,
        };
        for rail in (1840..=1958).step_by(2).map(f64::from) {
            for (up, offset) in [(true, OFFSET), (false, -OFFSET)] {
                let nominal = zero.mv(at(-offset).code(rail, !up, false)).unwrap();
                let (lo, hi) = tester(rail, 1.0);
                let ppm = sealed_ppm(nominal.into(), if up { hi } else { lo }).unwrap();
                let v = if up { RAIL.1 } else { HIGH };
                let r = Reading::above(zero, at(offset).code(v, up, true), ppm).unwrap();
                if up {
                    good = good.max(r.floor());
                } else {
                    bad = bad.min(r.ceil());
                }
            }
        }
    }
    println!("without a zero: good up to {good}, bad from {bad} mV");
    assert!(good > bad + 10);
    // Nor would 30 K instead of 25 K.
    let far = margins(30.0);
    println!("30 K: {far:.2?} mV");
    assert!(far[1] < 0.0 && far[3] < 0.0);
    // Neither a reading nor the calibration tells. The checks refuse by the
    // temperature, which may read 15 K away at most.
    for at in CAPTURE_TEMP.0..=CAPTURE_TEMP.1 {
        for now in -160..=340 {
            let d: i32 = now - at;
            assert_eq!(holds(at, now, RUN_SPAN), d.abs() <= 60);
            assert_eq!(holds(at, now, STOP_SPAN), d.abs() <= 56);
            assert_eq!(holds(at, now, START_SPAN), d.abs() <= 52);
            // Within the hard limit the die is between 0 and 45 °C.
            assert!(!holds(at, now, RUN_SPAN) || (0..=180).contains(&now));
        }
    }
    assert!(!holds(96, i32::MIN, RUN_SPAN) && !holds(96, i32::MAX, RUN_SPAN));
    // A record from outside the capture range never holds.
    assert!(!holds(59, 60, RUN_SPAN) && !holds(121, 120, RUN_SPAN));
}
#[test]
fn a_zero_reading_is_the_board_s_own_or_none() {
    // Every good board has one.
    let most = OFFSET + INL + HALF + GAIN.1 * (ZERO_ABOVE + LEAK) / LSB;
    assert!(most < 24.0 && most <= f64::from(ZERO_CODES), "{most}");
    let limit = ZERO_CODES * ZERO_SAMPLES as i32;
    for sum in [-limit, 0, limit] {
        assert!(Zero::new(sum).is_some());
    }
    for sum in [-limit - 1, limit + 1, i32::MIN, i32::MAX] {
        assert_eq!(Zero::new(sum), None);
    }
    // A rail still at 80 mV, or a converter that reads nonsense, gives none.
    let code = (80.0 * GAIN.0 / LSB - OFFSET - INL - HALF) as i32;
    assert_eq!(Zero::new(code * ZERO_SAMPLES as i32), None);
    // Should a leaking switch add all that the limit lets through, a rail of
    // 2.2 V, the most the sensor stands, is still refused.
    for gain in steps(GAIN, 60) {
        for rail in steps(RAIL, 12) {
            for zero_inl in [-INL, INL] {
                let chip = Chip {
                    gain,
                    offset: -OFFSET,
                    zero_inl,
                };
                let ppm = chip.seal(rail, false).unwrap();
                let most = Zero::new(limit).unwrap();
                let r = Reading::above(most, chip.code(2200.0, false, true), ppm).unwrap();
                assert!(!r.at_most(SENSOR_MV.1), "{gain} {rail} {r:?}");
            }
        }
    }
}
#[test]
fn a_reading_above_the_zero_is_exact() {
    let (num, den) = Channel::Sensor.scale();
    for sum in [-200, -13, 0, 7, 8, 200] {
        let zero = Zero::new(sum).unwrap();
        for raw in (-32..4095i16).step_by(7) {
            let net = (i128::from(raw) * 8 - i128::from(sum)).max(0) as u128;
            assert_eq!(
                f64::from(zero.mv(raw).unwrap()),
                (net as f64 * LSB / 8.0).round(),
                "{sum} {raw}"
            );
            for ppm in [930_000, 1_000_000, 1_070_000] {
                let v = Reading::above(zero, raw, ppm).unwrap();
                let n = net * u128::from(num) * u128::from(ppm);
                let d = u128::from(den) * 4096 * 8 * 1_000_000;
                assert_eq!(u128::from(v.floor()), n / d);
                assert_eq!(u128::from(v.ceil()), n.div_ceil(d));
            }
        }
        // Out of the converter's range there is no reading.
        for raw in [i16::MIN, -33, 4095, i16::MAX] {
            assert_eq!(Reading::above(zero, raw, 1_000_000), None);
            assert_eq!(zero.mv(raw), None);
        }
    }
    // Without an offset it reads like the plain channel.
    let zero = Zero::new(0).unwrap();
    for raw in -32..4095i16 {
        assert_eq!(zero.mv(raw), Channel::Sensor.mv(raw));
        assert_eq!(
            Reading::above(zero, raw, 1_013_579),
            Reading::convert(Channel::Sensor, raw, 1_013_579)
        );
    }
}
#[test]
fn every_good_rail_passes_the_bench_before_its_calibration() {
    let (lo, hi) = SENSOR_RAW_MV;
    let one = 1_000_000;
    // The bench works between 15 and 30 °C, by a sensor that may be off by
    // 5 °C: within 15 K of the 25 °C of the data sheets.
    let kelvin = 15.0;
    let (mut least, mut most) = (f64::MAX, 0f64);
    for gain in steps(GAIN, 60) {
        for zero_inl in [-INL, INL] {
            let low = |v| exact(net(gain, v, zero_inl, true, kelvin).0, one);
            let high = |v| exact(net(gain, v, zero_inl, true, kelvin).1, one);
            least = least.min(low(RAIL.0));
            most = most.max(high(RAIL.1));
            // A short and a rail far too high are refused whatever the
            // converter's gain.
            assert!(high(1500.0) < f64::from(lo), "{gain}");
            assert!(low(2220.0) > f64::from(hi), "{gain}");
        }
    }
    println!("gain 1.0: {least:.1} to {most:.1} mV");
    assert!(f64::from(lo) <= least && most <= f64::from(hi));
    // The sealed limits are narrower on both sides.
    assert!(SENSOR_MV.0 > lo && SENSOR_MV.1 < hi);
}
#[test]
fn the_calibration_takes_every_good_board_and_nothing_far_off() {
    // Every channel at the ends of its tolerances, together with its own
    // tester error, is taken. That is what `expect` in the loops above
    // checks. Here a slip of the pen or a fault must be refused.
    let good = middling();
    assert!(Gains::derive(true, good).is_some());
    let point = |nominal, tester| Point { nominal, tester };
    for bad in [
        // The tester shows no good rail, or the ground.
        point(1900, 1817),
        point(1900, 1982),
        point(1900, 1700),
        point(1900, 2100),
        point(1900, 0),
        // The nominal word does not fit the tester's.
        point(1775, 1900),
        point(2044, 1900),
        point(0, 1900),
        point(65535, 1900),
        point(u32::MAX, 1900),
    ] {
        let c = Capture {
            sensor: bad,
            ..good
        };
        assert_eq!(Gains::derive(true, c), None, "{bad:?}");
        // The left has no optics and ignores the point.
        assert!(Gains::derive(false, c).is_some());
    }
    for bad in [
        point(5000, 4590),
        point(5000, 5210),
        point(4580, 5000),
        point(5500, 5000),
        point(0, 5000),
        point(65535, 5000),
    ] {
        let c = Capture { usb: bad, ..good };
        for right in [false, true] {
            assert_eq!(Gains::derive(right, c), None, "{bad:?}");
        }
    }
    for system in [0, 499, 3080, 3490, 6001, 65535] {
        let c = Capture { system, ..good };
        for right in [false, true] {
            assert_eq!(Gains::derive(right, c), None, "{system}");
        }
    }
}
