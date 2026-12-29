//! The error budget behind every voltage limit, run through the firmware's
//! own arithmetic. The calibration takes one session on USB without a cell
//! and an ordinary tester. It and every later reading draw each error on
//! their own, in either direction, so the errors can add instead of cancel.
//!
//! What the tester shows and the converter's codes are whole numbers, so all
//! calibrations there are can be gone through one by one. Each bounds the
//! gain of the converter and the true voltages behind a code, and those
//! bounds are exact. No proof below depends on how fine a scan is.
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
/// The die at the calibration is this far from the 25 °C of the data sheets
/// at most: `CAPTURE_TEMP` and the 5 °C its sensor may be off. The README
/// asks for the same range with USB.
const FROM_25: f64 = 15.0;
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

/// The work for every number of a range, on all processors.
fn each(range: std::ops::RangeInclusive<u32>, work: impl Fn(u32) + Sync) {
    let next = std::sync::atomic::AtomicU32::new(*range.start());
    std::thread::scope(|s| {
        for _ in 0..std::thread::available_parallelism().map_or(1, |n| n.get()) {
            s.spawn(|| {
                loop {
                    let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    if !range.contains(&i) {
                        break;
                    }
                    work(i)
                }
            });
        }
    })
}

/// A channel whose offset stays in the readings.
struct Plain {
    channel: Channel,
    /// Converter and divider together, at 25 °C.
    gain: (f64, f64),
    /// Gain and divider, per kelvin.
    drift: f64,
    /// Fixed error of one reading in mV.
    fixed: f64,
}
/// All boards that one calibration fits.
#[derive(Clone, Copy, Debug)]
struct Sealed {
    ppm: u32,
    /// The gain of the channel at that time.
    gain: (f64, f64),
}
impl Plain {
    /// Offset, INL and rounding of one code.
    const CODE: f64 = OFFSET + INL + HALF;
    /// One code in mV.
    fn lsb(&self) -> f64 {
        let (num, den) = self.channel.scale();
        f64::from(num) / f64::from(den) / 4096.0
    }
    /// Every gain a good board has at the calibration.
    fn captured(&self) -> (f64, f64) {
        let drift = self.drift * FROM_25;
        (self.gain.0 * (1.0 - drift), self.gain.1 * (1.0 + drift))
    }
    /// What the gain moves by from then to the use, as a share of itself.
    fn moves(&self) -> f64 {
        self.drift * KELVIN / (1.0 - self.drift * FROM_25)
    }
    /// The lowest and the highest code of a true voltage, with a gain that
    /// has moved by this share.
    fn codes(&self, gain: f64, v: f64, moved: f64) -> (i16, i16) {
        let err = Self::CODE + gain * self.fixed / self.lsb();
        let lo = gain * (1.0 - moved) * v / self.lsb() - err;
        let hi = gain * (1.0 + moved) * v / self.lsb() + err;
        ((lo - 1e-6).ceil() as i16, (hi + 1e-6).floor() as i16)
    }
    /// The other way round: the lowest and the highest true voltage that can
    /// give this code in use, on any of these boards.
    fn behind(&self, gain: (f64, f64), code: i16) -> (f64, f64) {
        let at = |err: f64, gain: f64| (f64::from(code) + err) * self.lsb() / gain;
        (
            (at(-Self::CODE, gain.1) - self.fixed) / (1.0 + self.moves()) - 1e-6,
            (at(Self::CODE, gain.0) + self.fixed) / (1.0 - self.moves()) + 1e-6,
        )
    }
    /// The gains that can give this code at the calibration, for a true
    /// voltage in this range. `None`: no good board does.
    fn fits(&self, v: (f64, f64), code: i16) -> Option<(f64, f64)> {
        let at = |err: f64| (f64::from(code) + err) * self.lsb();
        let most = self.captured();
        let gain = (
            most.0.max(at(-Self::CODE) / (v.1 + self.fixed) - 1e-9),
            most.1.min(at(Self::CODE) / (v.0 - self.fixed) + 1e-9),
        );
        (v.0 <= v.1 && gain.0 <= gain.1).then_some(gain)
    }
    /// The lowest and the highest reading in use, in mV without rounding.
    fn reads(&self, board: Sealed, v: f64) -> (f64, f64) {
        let mv = |code: i16| f64::from(code) * self.lsb() * f64::from(board.ppm) / 1e6;
        (
            mv(self.codes(board.gain.0, v, self.moves()).0),
            mv(self.codes(board.gain.1, v, self.moves()).1),
        )
    }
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
/// Every calibration of the system channel. No tester takes part in it.
fn system() -> Vec<Sealed> {
    (0..4095i16)
        .filter_map(|code| {
            let gain = SYSTEM.fits(ON_USB, code)?;
            let ppm = system_ppm(SYSTEM.channel.mv(code).unwrap().into());
            Some(Sealed { ppm, gain })
        })
        .collect()
}
#[test]
fn the_system_voltage_needs_no_tester() {
    // The middle of the range the parts allow, so the error is the least.
    assert_eq!(f64::from(SYSTEM_REFERENCE_MV), (ON_USB.0 + ON_USB.1) / 2.0);
    let boards = system();
    assert!(boards.len() > 300);
    for board in &boards {
        for code in -32..=4095 {
            // Every voltage that gives this code on such a board.
            let (least, most) = SYSTEM.behind(board.gain, code);
            let r = Reading::convert(Channel::System, code, board.ppm);
            let within = |v: (f64, f64)| least <= v.1 && most >= v.0;
            let what = format!("{board:?} {code} {least} {most}");
            // A good board always works, on the cell and on USB.
            if within(ON_CELL) {
                assert!(r.unwrap().at_least(SYSTEM_MIN_MV), "{what}");
            }
            if within(ON_USB) {
                assert!(r.unwrap().within(SYSTEM_BENCH_MV), "{what}");
                assert!(r.unwrap().at_least(SYSTEM_USB_MIN_MV), "{what}");
            }
            // No reading claims more than there is, up to 3.4 V, more
            // than either supply gives. The time to close the stop record is
            // budgeted from this.
            if let Some(r) = r.filter(|_| least <= 3400.0) {
                assert!(
                    f64::from(least_system(r.floor())) <= least.max(0.0) * 1000.0,
                    "{what}"
                );
            }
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
/// The regulator before the chip gives this much at most.
const VBUS_TOP: f64 = 5110.0;
/// The chip's VBUS on an ordinary port, 4.75 to 5.25 V at the connector of
/// the keyboard. The board, the flat cable and the harness take up to
/// 1.600 Ω, and that regulator drops 10 mV per mA of the USB core.
fn port(milliamps: f64, core: f64) -> (f64, f64) {
    (4750.0 - milliamps * 1.6 - core * 10.0, VBUS_TOP)
}
/// Before D+: the keyboard alone.
fn idle() -> (f64, f64) {
    port(27.5, 0.0)
}
/// After it: the USB core as well.
fn busy() -> (f64, f64) {
    port(40.0, 7.5)
}
fn vbus_ppm(nominal: u32, tester: u32) -> Option<u32> {
    let c = Capture {
        usb: Point { nominal, tester },
        ..middling()
    };
    Gains::derive(false, c).map(|g| g.ppm(Channel::Usb))
}
/// Every good board behind this reading of a tester with digits of `digit`
/// mV, one for each code.
fn vbus(shown: u32, digit: f64) -> impl Iterator<Item = (i16, Sealed)> {
    let r = f64::from(shown);
    // The true voltages the tester can show like this.
    let v = (
        (r - 3.0 * digit) / 1.01,
        ((r + 3.0 * digit) / 0.99).min(VBUS_TOP),
    );
    (0..4095i16).filter_map(move |code| {
        let gain = VBUS.fits(v, code)?;
        let nominal = Channel::Usb.mv(code).unwrap().into();
        let ppm = vbus_ppm(nominal, shown).expect("a good board calibrates");
        Some((code, Sealed { ppm, gain }))
    })
}
/// The digit of the tester for a value in this range: 10 mV, or 1 mV on a
/// finer one.
fn digits(shown: u32) -> impl Iterator<Item = f64> {
    [1.0, 10.0]
        .into_iter()
        .filter(move |&d| shown.is_multiple_of(d as u32))
}
/// Every calibration there is against every code there is. For each code the
/// board can have any voltage in one range, and what the firmware says of
/// the code must be right for all of that range.
#[test]
fn an_ordinary_port_connects_and_holds_and_no_other_does() {
    let (idle, busy) = (idle(), busy());
    assert_eq!((idle.0, busy.0), (4706.0, 4611.0));
    // Whatever such a port gives, the tester shows a value the bench takes.
    let (lo, hi) = (tester(idle.0, 10.0).0, tester(idle.1, 10.0).1);
    let (least, most) = VBUS_REFERENCE_MV;
    assert!(lo >= least.into() && hi <= most.into());
    // This much never connects, or does not hold, and this much never does
    // either, well below the 5.8 V the chip stands.
    let (unplugged, sagging, over) = (4235.0, 4150.0, 5650.0);
    let cases = std::sync::atomic::AtomicU32::new(0);
    each(least.into()..=most.into(), |shown| {
        for (_, board) in digits(shown).flat_map(|digit| vbus(shown, digit)) {
            for code in -32..=4095 {
                let r = Reading::convert(Channel::Usb, code, board.ppm);
                let connects = Source::qualify(true, [r; CONNECT_SAMPLES]) == Source::Qualified;
                let keeps = r.is_some_and(|r| Source::Qualified.keep(r));
                let (least, most) = VBUS.behind(board.gain, code);
                let within = |v: (f64, f64)| least <= v.1 && most >= v.0;
                let what = || format!("{shown} {board:?} {code} {r:?} {least} {most}");
                assert!(connects || !within(idle), "{}", what());
                assert!(keeps || !within(busy), "{}", what());
                assert!(!connects || least > unplugged && most < over, "{}", what());
                assert!(!keeps || least > sagging && most < over, "{}", what());
            }
            cases.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        }
    });
    println!("{cases:?} calibrations");
    assert!(cases.into_inner() > 100_000);
    // A reading out of range breaks a connection at the first look.
    let over = Some(Reading::mv(VBUS_MAX_MV + 1));
    assert_eq!(
        Monitor::default().observe(Source::Qualified, over, false),
        Link::Disconnect
    );
    // What keeps D+ also connects or keeps, never the other way round.
    const { assert!(VBUS_KEEP_MV < VBUS_CONNECT_MV && VBUS_CONNECT_MV < VBUS_MAX_MV) };
}
/// The figures behind the limits, and the room that is left.
#[test]
fn the_usb_limits_lie_where_the_worst_boards_read() {
    let found = std::sync::Mutex::new([f64::MAX, f64::MAX, 0.0, 0.0, 0.0, f64::MAX]);
    let (least, most) = VBUS_REFERENCE_MV;
    each(least.into()..=most.into(), |shown| {
        for (_, board) in digits(shown).flat_map(|digit| vbus(shown, digit)) {
            let low = |v| VBUS.reads(board, v).0;
            let high = |v| VBUS.reads(board, v).1;
            let mut f = found.lock().unwrap();
            f[0] = f[0].min(low(idle().0));
            f[1] = f[1].min(low(busy().0));
            f[2] = f[2].max(high(VBUS_TOP));
            f[3] = f[3].max(high(4235.0));
            f[4] = f[4].max(high(4150.0));
            f[5] = f[5].min(low(5650.0));
        }
    });
    let found = found.into_inner().unwrap();
    println!("{found:.2?} mV");
    assert_eq!(
        found.map(|v| (v * 100.0).round() / 100.0),
        [4474.9, 4382.01, 5370.33, 4460.77, 4372.55, 5382.15]
    );
}
/// Two boards with everything in the 25 K model at its end, which narrower
/// limits (4,475, 4,385 and 5,365 mV) turned away.
#[test]
fn two_boards_at_the_ends_of_the_model_keep_their_usb() {
    for (gain, true_mv, shown, captured, nominal, ppm, used_mv, code, exact) in [
        (
            0.95724, 4706.29, 4630, 1397, 4559, 1_015_574, 4611.0, 1323, 4384.43,
        ),
        (
            0.95164, 4712.9, 4790, 1358, 4431, 1_081_020, 5110.0, 1521, 5365.43,
        ),
    ] {
        // The model allows all of it.
        let (lo, hi) = tester(true_mv, 10.0);
        assert!((lo..=hi).contains(&shown));
        let at = VBUS.codes(gain, true_mv, 0.0);
        assert!((at.0..=at.1).contains(&captured), "{at:?}");
        let at = VBUS.codes(gain, used_mv, VBUS.moves());
        assert!((at.0..=at.1).contains(&code), "{at:?}");
        assert!(
            vbus(shown, 10.0).any(|(c, board)| {
                c == captured && (board.gain.0..=board.gain.1).contains(&gain)
            })
        );
        // So does the firmware.
        assert_eq!(Channel::Usb.mv(captured), Some(nominal));
        assert_eq!(vbus_ppm(nominal.into(), shown), Some(ppm));
        let r = Reading::convert(Channel::Usb, code, ppm).unwrap();
        assert!((f64::from(r.floor())..=f64::from(r.ceil())).contains(&exact));
        let mut monitor = Monitor::default();
        for _ in 0..10 {
            let link = monitor.observe(Source::Qualified, Some(r), false);
            assert_eq!(link, Link::Keep, "{r:?}");
        }
        if used_mv == VBUS_TOP {
            // This one also has to connect.
            let burst = [Some(r); CONNECT_SAMPLES];
            assert_eq!(Source::qualify(true, burst), Source::Qualified);
        }
    }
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
/// The lowest and the highest reading at the nominal gain. Both only move
/// one way with the gain and with the voltage, so the ends of a range decide.
fn cell(gain: f64, v: f64) -> (Reading, Reading) {
    let (lo, hi) = CELL.codes(gain, v, CELL.drift * KELVIN);
    let r = |code| Reading::convert(CELL.channel, code, 1_000_000).unwrap();
    (r(lo), r(hi))
}
#[test]
fn the_cell_limits_hold_without_a_calibration() {
    let g = Gains::derive(false, middling()).unwrap();
    let nominal = g.ppm(Channel::Battery);
    assert_eq!(nominal, 1_000_000);
    for gain in steps(CELL.gain, 200) {
        // A half that boots has at least 1.08 V.
        assert!(!cell(gain, 1080.0).1.at_least(FAINT_MV), "{gain}");
        // A cell from 1.30 V on always boots it.
        for v in steps((1300.0, 1700.0), 20) {
            assert!(cell(gain, v).0.at_least(FAINT_MV), "{gain} {v}");
        }
        // While M_load does not count towards empty, the cell keeps over
        // 1.0 V in a radio burst.
        let load = |r: Reading| under_load(Some(r.floor()), false).unwrap();
        let v = 1000.0 + f64::from(TX_SAG_MV);
        assert!(load(cell(gain, v).1) <= EMPTY_MV, "{gain}");
        // One from 1.25 V on never counts.
        for v in steps((1250.0, 1700.0), 20) {
            assert!(load(cell(gain, v).0) > EMPTY_MV, "{gain} {v}");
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
        assert!(cell(gain, 400.0).0.at_least(CELL_ABSENT_MV), "{gain}");
        assert!(!cell(gain, 200.0).1.at_least(CELL_ABSENT_MV), "{gain}");
    }
}
/// The input of the cell follows through a filter. This much of the time
/// constant in ms is nominal, and with the tolerances of its parts.
const FILTER_MS: [f64; 2] = [9.09, 12.0];
fn filtered(v: f64, tau: f64, ms: f64) -> f64 {
    v * (1.0 - (-ms / tau).exp())
}
#[test]
fn a_cell_that_just_went_in_shows_at_the_second_look() {
    let settle = f64::from(CELL_SETTLE_US) / 1000.0;
    // The first look 0.3 ms after a new cell went in sees 49 mV. One look
    // alone would let the bench go on.
    let first = filtered(1500.0, FILTER_MS[0], 0.3);
    assert_eq!(first.round(), 49.0);
    for gain in steps(CELL.gain, 60) {
        let (lo, hi) = cell(gain, first);
        for r in [lo, hi] {
            assert_eq!(Holder::judge(Some(Some(r))), Holder::Empty, "{gain}");
        }
        // The next one sees any cell from 0.7 V on, far below a flat one.
        for tau in FILTER_MS {
            for v in [700.0, 900.0, 1500.0, 1700.0] {
                let (lo, _) = cell(gain, filtered(v, tau, settle));
                let look = Holder::judge(Some(Some(lo)));
                assert_eq!(look, Holder::Taken, "{gain} {tau} {v} {lo:?}");
            }
        }
    }
    // A reading that failed tells of no empty holder, and one that the
    // supply ended tells nothing.
    assert_eq!(Holder::judge(Some(None)), Holder::Taken);
    assert_eq!(Holder::judge(None), Holder::Unknown);
    let at = |mv| Holder::judge(Some(Some(Reading::mv(mv))));
    assert_eq!((at(299), at(300)), (Holder::Empty, Holder::Taken));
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
    /// 10 nA through the divider, at the rail. A leak of that much, in or out
    /// of the pin, may be there at the calibration, and it may change by as
    /// much until the use. With the rail down it need not show, so the zero
    /// reading is not credited with it.
    pub const LEAK: f64 = 10.0;
    /// Upper arm of the divider over its total, the weight of an error in
    /// either arm.
    const ARM: f64 = 1000.0 / 1143.0;
    /// The gain, and the divider at 100 ppm/K for the upper arm and
    /// 25 ppm/K for the lower one.
    pub const PER_K: f64 = GAIN_PER_K + ARM * 125e-6;
    /// Converter times divider, of 1 % and 0.1 % arms: every gain there is at
    /// a calibration, up to `FROM_25` away from the data sheets.
    pub const GAIN: (f64, f64) = (
        GAIN_1.0 * (1.0 - ARM * 0.011) * (1.0 - PER_K * FROM_25),
        GAIN_1.1 * (1.0 + ARM * 0.0112) * (1.0 + PER_K * FROM_25),
    );
    /// What the gain moves by from then on, as a share of itself.
    pub fn moves(kelvin: f64) -> f64 {
        kelvin * PER_K / (1.0 - PER_K * FROM_25)
    }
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

/// The gain the bench seals for a nominal word and a tester reading.
fn sealed_ppm(nominal: u32, tester: u32) -> Option<u32> {
    let c = Capture {
        sensor: Point { nominal, tester },
        ..middling()
    };
    Gains::derive(true, c).map(|g| g.ppm(Channel::Sensor))
}
/// The nominal word for a net sum of `ZERO_SAMPLES` codes.
fn word(sum: u32) -> u32 {
    let raw = sum.div_ceil(ZERO_SAMPLES);
    let zero = Zero::new((raw * ZERO_SAMPLES - sum) as i32).unwrap();
    zero.mv(raw as i16).unwrap().into()
}
/// All boards behind one calibration: this net code, with the rail anywhere
/// in this range. Everything here is in mV at the converter, that is before
/// the gain is taken out. The gain, the rail, the leak and the INL at the
/// zero are free within their limits as long as they give the code. The INL
/// at the zero is the same in every zero reading of one chip, so what it can
/// be here bounds what it can be later.
struct Boards {
    code: f64,
    /// The rail with the charge of the sampling capacitor, without a leak.
    rail: (f64, f64),
    gain: (f64, f64),
}
/// Net error of a code at the calibration, and the INL.
const NET_MV: f64 = NET * LSB;
const INL_MV: f64 = INL * LSB;
impl Boards {
    /// `None`: no good board gives this code there.
    fn new(sum: u32, v: (f64, f64)) -> Option<Self> {
        if v.0 > v.1 {
            return None;
        }
        let code = f64::from(sum) / f64::from(ZERO_SAMPLES) * LSB;
        let rail = (
            v.0 - sensor::below(v.0) - ZERO_ABOVE,
            v.1 + sensor::above(v.1),
        );
        let gain = (
            GAIN.0.max((code - NET_MV - INL_MV) / (rail.1 + LEAK)),
            GAIN.1.min((code + NET_MV + INL_MV) / (rail.0 - LEAK)),
        );
        (gain.0 <= gain.1).then_some(Self { code, rail, gain })
    }
    /// The gains that decide: both ends, and where the INL at the zero gets
    /// to its limit. In between the reading is a straight line.
    fn gains(&self, bend: f64) -> [f64; 3] {
        let (lo, hi) = self.gain;
        [lo, hi, bend.clamp(lo, hi)]
    }
    /// The lowest reading of a rail in use, before the gain in ppm.
    fn least(&self, v: f64, kelvin: f64) -> f64 {
        let seen = (1.0 - sensor::moves(kelvin)) * v - sensor::below(v) - ZERO_ABOVE - LEAK;
        self.gains((self.code - NET_MV + INL_MV) / self.rail.1)
            .map(|g| g * seen - (g * self.rail.1 + NET_MV - self.code).min(INL_MV))
            .into_iter()
            .fold(f64::MAX, f64::min)
            - NET_MV
            - OFFSET_MOVES * LSB
    }
    /// The highest.
    fn most(&self, v: f64, kelvin: f64) -> f64 {
        let seen = (1.0 + sensor::moves(kelvin)) * v + sensor::above(v) + LEAK;
        self.gains((self.code + NET_MV - INL_MV) / self.rail.0)
            .map(|g| g * seen - (g * self.rail.0 - NET_MV - self.code).max(-INL_MV))
            .into_iter()
            .fold(f64::MIN, f64::max)
            + NET_MV
            + OFFSET_MOVES * LSB
    }
}

/// Room in mV, never rounded: a good rail over the lower and under the upper
/// limit, 1,700 mV under the lower one and 2,100 mV over the upper one.
/// Negative means that the window fails.
type Margins = [f64; 4];
fn worst(a: Margins, b: Margins) -> Margins {
    core::array::from_fn(|i| a[i].min(b[i]))
}
/// The worst margins over every calibration the bench takes, and the lowest
/// and the highest gain it seals for a good rail. Every one of those must be
/// taken. A tester that shows a good rail can also stand on one that is just
/// not good. The bench may take that too, and must then still refuse the bad
/// ones. A reading only moves one way with the rail, so 1,700 mV stands for
/// all below it and 2,100 mV for all above.
fn margins(kelvin: f64) -> (Margins, (u32, u32)) {
    let (from, to) = SENSOR_REFERENCE_MV;
    let (lo, hi) = (f64::from(SENSOR_MV.0), f64::from(SENSOR_MV.1));
    let found = std::sync::Mutex::new(([f64::MAX; 4], (u32::MAX, 0)));
    each(from.into()..=to.into(), |shown| {
        // True rails that the tester can show like this.
        let r = f64::from(shown);
        let v = ((r - 3.0) / 1.01 - 1e-6, (r + 3.0) / 0.99 + 1e-6);
        let good = (v.0.max(RAIL.0), v.1.min(RAIL.1));
        let (mut m, mut ppms) = ([f64::MAX; 4], (u32::MAX, 0));
        for sum in 0..4095 * ZERO_SAMPLES {
            let Some(any) = Boards::new(sum, v) else {
                continue;
            };
            let ppm = sealed_ppm(word(sum), shown);
            if let Some(boards) = Boards::new(sum, good) {
                let ppm = ppm.unwrap_or_else(|| panic!("refused: {shown} {sum}"));
                ppms = (ppms.0.min(ppm), ppms.1.max(ppm));
                let share = f64::from(ppm) / 1e6;
                m[0] = m[0].min(boards.least(RAIL.0, kelvin) * share - lo);
                m[1] = m[1].min(hi - boards.most(RAIL.1, kelvin) * share);
            }
            if let Some(ppm) = ppm {
                let share = f64::from(ppm) / 1e6;
                m[2] = m[2].min(lo - any.most(LOW, kelvin) * share);
                m[3] = m[3].min(any.least(HIGH, kelvin) * share - hi);
            }
        }
        let mut f = found.lock().unwrap();
        *f = (worst(f.0, m), (f.1.0.min(ppms.0), f.1.1.max(ppms.1)));
    });
    found.into_inner().unwrap()
}

/// One conversion as the board makes it: the worst codes, rounded as the
/// converter rounds them, for an offset and an INL at the zero.
struct Chip {
    /// At the calibration.
    gain: f64,
    offset: f64,
    zero_inl: f64,
    /// The leak at the calibration in mV at the rail, always in the bad
    /// direction for what follows. Later it is `LEAK` further the other way.
    leak: f64,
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
            (sensor::moves(KELVIN), LEAK - self.leak, OFFSET_MOVES)
        } else {
            (0.0, self.leak, 0.0)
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
    assert_eq!((FROM_25, KELVIN), (15.0, 25.0));
    // The capture range with the error of the sensor in one reading.
    let off = f64::from(TEMP_ERROR) / 8.0;
    let (cold, warm) = CAPTURE_TEMP;
    assert_eq!(25.0 - (f64::from(cold) / 4.0 - off), FROM_25);
    assert!(f64::from(warm) / 4.0 + off - 25.0 <= FROM_25);
    // At every change up to that, each side keeps room.
    let mut last = [f64::MAX; 4];
    for kelvin in [0.0, 5.0, 10.0, 15.0, 20.0, 25.0] {
        let (m, ppms) = margins(kelvin);
        println!("{kelvin} K: {m:.2?} mV, {ppms:?} ppm");
        assert!(m.iter().all(|&v| v > 0.0), "{kelvin} K: {m:?}");
        assert!((0..4).all(|i| m[i] <= last[i]), "{kelvin} K: {m:?}");
        last = m;
    }
}
/// A good board with everything at the end of its range that a narrower
/// limit of the gain (0.93 to 1.07) refused with result 17: the lowest rail,
/// the tester 1 % and three digits too high, the die 15 K from the data
/// sheets and a leak of 10 nA.
#[test]
fn a_board_at_the_end_of_the_capture_range_calibrates() {
    let (rail, shown, raw) = (1840.0, 1861, 1489);
    assert_eq!(tester(rail, 1.0).1, shown);
    let zero = Zero::new(5 * ZERO_SAMPLES as i32).unwrap();
    // The model has boards like this one, with a gain of 0.960745 at 25 °C.
    let sum = (raw - 5) * ZERO_SAMPLES;
    let boards = Boards::new(sum, (rail, rail)).unwrap();
    let gain = 0.960745 * (1.0 - sensor::PER_K * FROM_25);
    assert!((boards.gain.0..=boards.gain.1).contains(&gain), "{gain}");
    // It passes all three seconds of the measurement at gain 1.0.
    let r = Reading::above(zero, raw as i16, 1_000_000).unwrap();
    assert!(r.within(SENSOR_RAW_MV), "{r:?}");
    let nominal = zero.mv(raw as i16).unwrap();
    assert_eq!((nominal, word(sum)), (1738, 1738));
    let ppm = sealed_ppm(nominal.into(), shown);
    assert_eq!(ppm, Some(1_070_771));
    // Sealed, it still tells good rails from bad ones 25 K later.
    let share = 1.070771;
    let (lo, hi) = (f64::from(SENSOR_MV.0), f64::from(SENSOR_MV.1));
    assert!(boards.least(RAIL.0, KELVIN) * share >= lo);
    assert!(boards.most(RAIL.1, KELVIN) * share <= hi);
    assert!(boards.most(LOW, KELVIN) * share < lo);
    assert!(boards.least(HIGH, KELVIN) * share > hi);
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
                for (rail, leak) in (1840..=1958)
                    .step_by(2)
                    .flat_map(|rail| [(f64::from(rail), 0.0), (f64::from(rail), LEAK)])
                {
                    let at = |offset| Chip {
                        gain,
                        offset,
                        zero_inl,
                        leak,
                    };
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
    assert_eq!(cases, 41 * 4 * 3 * 60 * 2);
    let (bound, _) = margins(KELVIN);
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
            leak: 0.0,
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
    let (far, _) = margins(30.0);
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
                    leak: 0.0,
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
            for ppm in [920_000, 1_000_000, 1_080_000] {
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
    let (lo, hi) = (f64::from(SENSOR_RAW_MV.0), f64::from(SENSOR_RAW_MV.1));
    // The bench works in the capture range of the die, which `GAIN` allows
    // for. A reading only moves one way with the gain and with the rail, so
    // the ends decide.
    let error = NET_MV + INL_MV + OFFSET_MOVES * LSB;
    let low = |v| GAIN.0 * (v - sensor::below(v) - ZERO_ABOVE - LEAK) - error;
    let high = |v| GAIN.1 * (v + sensor::above(v) + LEAK) + error;
    let (least, most) = (low(RAIL.0), high(RAIL.1));
    println!("gain 1.0: {least:.1} to {most:.1} mV");
    assert!(lo <= least && most <= hi);
    // A short and a rail far too high are refused whatever the gain.
    assert!(high(1500.0) < lo && low(2220.0) > hi);
    // The sealed limits are narrower on both sides.
    const { assert!(SENSOR_MV.0 > SENSOR_RAW_MV.0 && SENSOR_MV.1 < SENSOR_RAW_MV.1) };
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
        point(1759, 1900),
        point(2066, 1900),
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
