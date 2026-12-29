//! One hand on the test bench: its supply, its matrix with the switches and
//! faults of the test, and its optical supplies. Every pin write checks that
//! a column is high only when nothing else could suffer from it.
use crate::{bench::OMNIS_BENCH, light};
use embassy_time::{Duration, Instant, MockDriver};
use omnis_core::{
    calibration::{self, Gains, PAGE_WORDS, Page},
    journal::{ERASE_STEPS, Flash, WORDS},
    light::{Dark, Measurement, Sample},
    matrix::Pins,
    pins::{Side, side},
    power::{CELL_SETTLE_US, Channel, Holder, Reading, SYSTEM_USB_MIN_MV, Supply},
    sensor::{Bus, Clock},
    supervisor::{Port, Rail},
};
use std::{
    cell::{Cell, RefCell},
    sync::atomic::Ordering,
};

/// What the columns and the optics did, in order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Act {
    Column(usize),
    Optics,
}
/// A row falls below the input threshold this long after its last column,
/// at worst.
const FALL_US: u32 = 16;
/// What happens to the bench at some moment.
pub type Event = fn(&Bench);
/// The input of the cell follows this slowly, in µs per factor of e.
const FILTER_US: f64 = 9_090.0;
/// One wrong reading of the system voltage, with the next one right again.
#[derive(Clone, Copy)]
pub struct Dip {
    /// The reading every 100 ms, or else the one before a scan.
    pub periodic: bool,
    pub reads: Option<u16>,
    /// Written over SWD at the same moment, unless 0.
    pub command: u32,
}
/// A fault of the supply and a command at an edge of the optics: the rise
/// of this rail, or with `None` right before both fall.
#[derive(Clone, Copy)]
pub struct Snap {
    pub rail: Option<Rail>,
    pub fault: fn(&Bench),
    pub command: u32,
}
/// A fault of the supply and a command during a test of the optics.
#[derive(Clone, Copy)]
pub struct Trip {
    /// The fault comes at the reading with this number while the optics are
    /// up, or if `None` at the first one after the whole pulse.
    pub at: Option<u32>,
    /// `None` once it has come.
    pub fault: Option<fn(&Bench)>,
    /// Written over SWD at the same moment, or if `late` at the first
    /// reading with the optics down again.
    pub command: u32,
    pub late: bool,
}

pub struct Bench {
    pub right: Cell<bool>,
    pub usb: Cell<bool>,
    /// Latches of USBDETECTED, USBREMOVED and the power-fail warning.
    pub detected: Cell<bool>,
    pub removed: Cell<bool>,
    pub warned: Cell<bool>,
    pub system: Cell<Option<u16>>,
    pub dip: Cell<Option<Dip>>,
    /// The die has been read, and the system voltage not since. Only the
    /// reading every 100 ms comes right after one of the die.
    pub die: Cell<bool>,
    /// SENS_MON with the optical supplies down.
    pub leak: Cell<u16>,
    /// The chip's VBUS with USB in.
    pub vbus: Cell<u16>,
    /// What the input of the cell reads without the filter, if it does.
    pub cell: Cell<Option<u16>>,
    /// A cell of 1.5 V went in at this time in µs.
    pub inserted: Cell<Option<u64>>,
    /// Looks at that input so far. This happens at the one that comes after
    /// so many others.
    pub looks: Cell<u32>,
    pub at_look: Cell<Option<(u32, Event)>>,
    /// This happens right after the reading of such a look, too late for it.
    pub after_look: Cell<Option<(u32, Event)>>,
    /// The next offset calibrations succeed, and one has. Boot leaves out
    /// the zero reading of the right.
    pub refreshes: Cell<bool>,
    pub refreshed: Cell<bool>,
    /// The optical supply has been down long enough for a new calibration.
    /// Otherwise the last one stays in use.
    pub settled: Cell<bool>,
    /// The die in 0.25 °C, if it reads.
    pub degrees: Cell<Option<i32>>,
    /// The flash does what it is told. The last preview, the page of the
    /// record and how often it has been erased since the last word.
    pub saves: Cell<bool>,
    /// A word that is written while the supply warns gets there, but counts
    /// as refused. This happens during the write of the word with this index.
    pub at_word: Cell<Option<(usize, Event)>>,
    /// Until the last partial erase of a page its words read as before. If
    /// not, they are neither what they were nor blank.
    pub lingers: Cell<bool>,
    /// Words written since boot, by index.
    pub written: RefCell<Vec<usize>>,
    pub previewed: Cell<Option<Gains>>,
    page: RefCell<Vec<u32>>,
    wiped: Cell<usize>,
    /// USB goes when this many more columns have gone high.
    pub unplug_after: Cell<Option<u32>>,
    /// Closed switches as (row, column).
    pub closed: RefCell<Vec<(usize, usize)>>,
    /// The diode of this crossing is the wrong way round.
    pub reversed: Cell<Option<(usize, usize)>>,
    /// These two columns are bridged. One is high and one low during a scan,
    /// and whether a row reads high from the voltage in between is open.
    pub columns: Cell<Option<(usize, usize, bool)>>,
    /// These two rows are bridged.
    pub rows: Cell<Option<(usize, usize)>>,
    /// Matrix pins that have been made outputs or inputs, and high columns.
    outputs: Cell<u32>,
    inputs: Cell<u32>,
    high: Cell<u32>,
    fell: Cell<[Option<u32>; 4]>,
    optics: Cell<[bool; 2]>,
    /// When the optics last went off, in µs, and after how many looks.
    pub cut: Cell<(u64, u32)>,
    pub acts: RefCell<Vec<Act>>,
    /// While the optics are up the loop never sleeps. This command comes at
    /// the reading with this number, and the result is noted one loop later.
    pub send: Cell<Option<(u32, u32)>>,
    pub answer: Cell<Option<u32>>,
    pub trip: Cell<Option<Trip>>,
    pub snap: Cell<Option<Snap>>,
}
thread_local! {
    pub static BENCH: Bench = const {
        Bench {
            right: Cell::new(false),
            usb: Cell::new(true),
            // The plug was in at reset.
            detected: Cell::new(true),
            removed: Cell::new(false),
            warned: Cell::new(false),
            system: Cell::new(Some(3270)),
            dip: Cell::new(None),
            die: Cell::new(false),
            leak: Cell::new(3),
            vbus: Cell::new(5000),
            cell: Cell::new(Some(0)),
            inserted: Cell::new(None),
            looks: Cell::new(0),
            at_look: Cell::new(None),
            after_look: Cell::new(None),
            refreshes: Cell::new(true),
            refreshed: Cell::new(false),
            settled: Cell::new(true),
            degrees: Cell::new(Some(96)),
            saves: Cell::new(true),
            at_word: Cell::new(None),
            lingers: Cell::new(false),
            written: RefCell::new(Vec::new()),
            previewed: Cell::new(None),
            page: RefCell::new(Vec::new()),
            wiped: Cell::new(0),
            unplug_after: Cell::new(None),
            closed: RefCell::new(Vec::new()),
            reversed: Cell::new(None),
            columns: Cell::new(None),
            rows: Cell::new(None),
            outputs: Cell::new(0),
            inputs: Cell::new(0),
            high: Cell::new(0),
            fell: Cell::new([None; 4]),
            optics: Cell::new([false; 2]),
            cut: Cell::new((0, 0)),
            acts: RefCell::new(Vec::new()),
            send: Cell::new(None),
            answer: Cell::new(None),
            trip: Cell::new(None),
            snap: Cell::new(None),
        }
    };
}
fn mask(pins: &[u8]) -> u32 {
    pins.iter().fold(0, |m, p| m | 1 << p)
}
impl Bench {
    fn side(&self) -> &'static Side {
        side(self.right.get())
    }
    pub fn plug(&self) {
        self.usb.set(true);
        self.detected.set(true)
    }
    pub fn unplug(&self) {
        self.usb.set(false);
        self.removed.set(true)
    }
    /// A new cell went in 0.3 ms ago. Its input hardly shows it yet.
    pub fn insert(&self) {
        self.inserted.set(Some(Instant::now().as_micros() - 300))
    }
    pub fn take_out(&self) {
        self.inserted.set(None)
    }
    /// The record that the next reset would find.
    pub fn saved(&self) -> Option<Gains> {
        let page = self.page.borrow();
        Gains::decode(self.right.get(), core::array::from_fn(|i| page[i]))
    }
    /// The page holds something else, for the next save to erase.
    pub fn spoil(&self) {
        *self.page.borrow_mut() = vec![0; PAGE_WORDS];
        self.wiped.set(0)
    }
    /// No pin of the matrix has been touched since reset.
    pub fn untouched(&self) -> bool {
        self.outputs.get() | self.inputs.get() | self.high.get() == 0
            && !self.scanned(&self.acts.borrow())
    }
    pub fn scanned(&self, acts: &[Act]) -> bool {
        acts.iter().any(|a| matches!(a, Act::Column(_)))
    }
    /// Every column is an output and low.
    pub fn columns_low(&self) -> bool {
        self.outputs.get() == mask(self.side().cols) && self.high.get() == 0
    }
    pub fn powered(&self) -> bool {
        self.optics.get() != [false; 2]
    }
    /// The lamp never overlaps with anything else. It needs USB and the
    /// system voltage.
    pub fn may_light(&self) {
        assert!(self.usb.get(), "on the cell");
        assert!(self.system.get() >= Some(SYSTEM_USB_MIN_MV), "too low");
        assert!(!self.powered(), "the optics are up");
        assert_eq!(self.high.get(), 0, "a column is high")
    }
    fn at_edge(&self, rail: Option<Rail>) {
        if let Some(snap) = self.snap.get().filter(|s| s.rail == rail) {
            self.snap.set(None);
            (snap.fault)(self);
            OMNIS_BENCH[0].store(snap.command, Ordering::Release)
        }
    }
    fn at_reading(&self) {
        if let Some(mut trip) = self.trip.get() {
            let pulsed = !self.powered() && self.acts.borrow().contains(&Act::Optics);
            let due = match trip.at {
                Some(n) if self.powered() => {
                    trip.at = n.checked_sub(1);
                    n == 0
                }
                Some(_) => false,
                None => pulsed,
            };
            if due && let Some(fault) = trip.fault.take() {
                fault(self)
            }
            self.trip.set(Some(trip));
            if trip.fault.is_none() && (!trip.late || pulsed) {
                OMNIS_BENCH[0].store(trip.command, Ordering::Release);
                self.trip.set(None)
            }
        }
        match self.send.get().filter(|_| self.powered()) {
            Some((0, v)) => {
                OMNIS_BENCH[0].store(v, Ordering::Release);
                self.send.set(None)
            }
            Some((n, v)) => self.send.set(Some((n - 1, v))),
            None if self.powered() && OMNIS_BENCH[0].load(Ordering::Acquire) == 0 => self
                .answer
                .set(Some(OMNIS_BENCH[9].load(Ordering::Acquire))),
            None => (),
        }
    }
    pub fn holder(&self) -> Option<u16> {
        let filtered = self.inserted.get().map_or(0, |at| {
            let t = (Instant::now().as_micros() - at) as f64;
            (1500.0 * (1.0 - (-t / FILTER_US).exp())).round() as u16
        });
        self.cell.get().map(|v| v.max(filtered))
    }
    fn system(&self) -> Option<u16> {
        let periodic = self.die.take();
        let Some(dip) = self.dip.get().filter(|d| d.periodic == periodic) else {
            return self.system.get();
        };
        self.dip.set(None);
        if dip.command != 0 {
            OMNIS_BENCH[0].store(dip.command, Ordering::Release)
        }
        dip.reads
    }
    /// This row reads high from a column that is high.
    fn driven(&self, row: usize) -> bool {
        let high = |c: usize| self.high.get() >> self.side().cols[c] & 1 != 0;
        // Two outputs against each other on one net.
        let column = |c| match self.columns.get() {
            Some((a, b, reads)) if c == a || c == b => reads && (high(a) || high(b)),
            _ => high(c),
        };
        let joined = |r| {
            r == row
                || self
                    .rows
                    .get()
                    .is_some_and(|(a, b)| (a, b) == (r, row) || (b, a) == (r, row))
        };
        let closed = self.closed.borrow();
        closed
            .iter()
            .any(|&(r, c)| self.reversed.get() != Some((r, c)) && joined(r) && column(c))
    }
}

pub fn now() -> u32 {
    Instant::now().as_micros() as u32
}
fn pass(us: u32) {
    MockDriver::get().advance(Duration::from_micros(us.into()))
}
pub fn die(_raw: i32, _at: u32) {}
pub fn clear_edges() {
    BENCH.with(|b| {
        b.detected.set(false);
        b.removed.set(false)
    })
}
pub fn pof_clear() {
    BENCH.with(|b| b.warned.set(false))
}

pub struct Matrix;
impl Pins for Matrix {
    fn column(&mut self, pin: u8) {
        BENCH.with(|b| {
            assert!(b.side().cols.contains(&pin));
            b.high.set(b.high.get() & !(1 << pin));
            b.outputs.set(b.outputs.get() | 1 << pin)
        })
    }
    fn row(&mut self, pin: u8) {
        BENCH.with(|b| {
            assert!(b.side().rows.contains(&pin));
            b.inputs.set(b.inputs.get() | 1 << pin)
        })
    }
    fn set(&mut self, pin: u8, high: bool) {
        BENCH.with(|b| {
            let col = b.side().cols.iter().position(|&c| c == pin).unwrap();
            if high {
                assert!(b.outputs.get() == mask(b.side().cols), "not prepared");
                assert_eq!(b.high.get(), 0, "two columns at a time");
                assert!(!b.powered(), "the optics are up");
                assert!(!light::lit(), "the lamp is lit");
                let supply = supply();
                assert!(supply.usb && !supply.transition && !supply.low);
                b.acts.borrow_mut().push(Act::Column(col));
                b.high.set(1 << pin);
                let left = b.unplug_after.get().map(|n| n - 1);
                b.unplug_after.set(left.filter(|&n| n > 0));
                if left == Some(0) {
                    b.unplug()
                }
            } else {
                let mut fell = b.fell.get();
                for (row, at) in fell.iter_mut().enumerate() {
                    if b.driven(row) {
                        *at = Some(now())
                    }
                }
                b.fell.set(fell);
                b.high.set(b.high.get() & !(1 << pin))
            }
        })
    }
    fn get(&mut self, pin: u8) -> bool {
        BENCH.with(|b| {
            let row = b.side().rows.iter().position(|&r| r == pin).unwrap();
            assert!(b.inputs.get() >> pin & 1 != 0);
            let falling = b.fell.get()[row].is_some_and(|t| now().wrapping_sub(t) < FALL_US);
            b.driven(row) || falling
        })
    }
    fn wait(&mut self, us: u32) {
        pass(us)
    }
    fn now(&self) -> u32 {
        now()
    }
}

/// As `Board::supply` tells it in the bench image of each hand.
pub fn supply() -> Supply {
    BENCH.with(|b| Supply {
        usb: b.usb.get(),
        ready: b.usb.get(),
        low: b.warned.get(),
        suspended: false,
        transition: b.removed.get() || b.detected.get() && !(b.right.get() && b.usb.get()),
        attached: false,
    })
}
pub struct Board {
    pub nominal: [u32; 4],
    words: Vec<u32>,
}
impl Board {
    /// A new board: no calibration and no record.
    pub fn new() -> Self {
        BENCH.with(Bench::spoil);
        Self {
            nominal: [65535; 4],
            words: vec![u32::MAX; 2 * WORDS],
        }
    }
    pub fn preview(&mut self, gains: Gains) {
        BENCH.with(|b| b.previewed.set(Some(gains)))
    }
    pub fn stored(&self) -> bool {
        BENCH.with(|b| b.saved().is_some())
    }
    pub fn offset_ok(&self) -> bool {
        BENCH.with(|b| b.refreshed.get() || !b.right.get())
    }
    pub fn measure_cell(&mut self, kind: Measurement) -> Option<Sample> {
        assert_eq!(kind, Measurement::Periodic, "the one allowed on USB");
        let sampled_start_us = Instant::now().as_micros();
        pass(200);
        let due = |b: &Bench, at: &Cell<Option<(u32, Event)>>| match at.get() {
            Some((0, event)) => {
                at.set(None);
                event(b)
            }
            Some((n, event)) => at.set(Some((n - 1, event))),
            None => (),
        };
        BENCH.with(|b| {
            b.looks.set(b.looks.get() + 1);
            due(b, &b.at_look)
        });
        let sample = (kind.allowed(supply()) && !light::lit()).then(|| Sample {
            kind,
            mv: BENCH.with(Bench::holder).map(Reading::mv),
            sampled_start_us,
            sampled_end_us: Instant::now().as_micros(),
            supply_gen: light::generation(),
        });
        BENCH.with(|b| due(b, &b.after_look));
        sample
    }
}
/// The page takes the full number of partial erases. What it reads until
/// then is open, see `Bench::lingers`.
impl Page for Board {
    fn holder(&mut self) -> Holder {
        Holder::judge(self.measure_cell(Measurement::Periodic).map(|s| s.mv))
    }
    fn settle(&mut self) {
        pass(CELL_SETTLE_US)
    }
    fn wipe(&mut self) -> bool {
        BENCH.with(|b| {
            if !b.saves.get() || !supply().usb || !supply().usable() {
                return false;
            }
            pass(2_150);
            b.wiped.set(b.wiped.get() + 1);
            if b.wiped.get() >= ERASE_STEPS {
                b.page.borrow_mut().fill(u32::MAX)
            } else if !b.lingers.get() {
                b.page.borrow_mut().fill(0x5a5a_5a5a)
            }
            true
        })
    }
    fn put(&mut self, index: usize, word: u32) -> bool {
        BENCH.with(|b| {
            assert!(index < calibration::WORDS);
            if !b.saves.get() || !supply().usb || !supply().usable() {
                return false;
            }
            pass(100);
            b.wiped.set(0);
            b.written.borrow_mut().push(index);
            let page = &mut b.page.borrow_mut();
            page[index] &= word;
            if let Some((_, event)) = b.at_word.get().filter(|w| w.0 == index) {
                b.at_word.set(None);
                event(b)
            }
            page[index] == word && !b.warned.get()
        })
    }
    fn at(&self, index: usize) -> u32 {
        BENCH.with(|b| b.page.borrow()[index])
    }
}
impl Clock for Board {
    fn now(&self) -> u32 {
        now()
    }
    fn delay(&mut self, us: u32) {
        pass(us)
    }
}
impl Bus for Board {
    fn reset_bus(&mut self) {}
    fn read(&mut self, _r: u8) -> u8 {
        unreachable!("there is no sensor on the bench")
    }
    fn write(&mut self, _r: u8, _v: u8) {}
    fn low(&self) -> bool {
        false
    }
    fn interrupted(&self) -> bool {
        !supply().usable()
    }
}
impl Flash for Board {
    fn word(&self, i: usize) -> u32 {
        self.words[i]
    }
    fn permit(&mut self, _erase: bool) -> bool {
        supply().usable()
    }
    fn program(&mut self, i: usize, v: u32) -> bool {
        self.words[i] &= v;
        pass(43);
        true
    }
    fn erase_2ms(&mut self, p: usize) -> bool {
        self.words[p..p + WORDS].fill(u32::MAX);
        pass(2000);
        true
    }
}
impl Port for Board {
    fn reset_ok(&self) -> bool {
        BENCH.with(|b| b.right.get())
    }
    fn calibrated(&self) -> bool {
        false
    }
    fn refresh_offset(&mut self) -> bool {
        BENCH.with(|b| {
            assert!(!b.powered(), "no zero reading with the optics up");
            if !b.settled.get() {
                return false;
            }
            b.refreshed.set(b.refreshes.get());
            b.refreshes.get()
        })
    }
    fn sample(&mut self, c: Channel) -> Option<Reading> {
        pass(30);
        BENCH.with(Bench::at_reading);
        let v = BENCH.with(|b| match c {
            Channel::System => b.system(),
            Channel::Usb => Some(if b.usb.get() { b.vbus.get() } else { 0 }),
            Channel::Battery => panic!("only as a whole, by `measure_cell`"),
            Channel::Sensor if !b.right.get() || !b.refreshed.get() => None,
            Channel::Sensor if b.optics.get()[Rail::Sensor as usize] => Some(1900),
            Channel::Sensor => Some(b.leak.get()),
        });
        self.nominal[match c {
            Channel::System => 0,
            Channel::Usb => 1,
            Channel::Battery => 2,
            Channel::Sensor => 3,
        }] = v.unwrap_or(u16::MAX).into();
        v.map(Reading::mv)
    }
    fn temperature_lasting(&self, _left: u32) -> Option<i32> {
        BENCH.with(|b| b.degrees.get())
    }
    fn calibrated_at(&self) -> Option<i32> {
        None
    }
    fn supply(&self) -> Supply {
        supply()
    }
    fn lamp_off(&mut self) -> Option<Dark> {
        light::dark_for()
    }
    fn watch_power(&mut self) {}
    fn set_rail(&mut self, rail: Rail) {
        BENCH.with(|b| {
            assert!(b.right.get());
            assert_eq!(b.high.get(), 0, "a column is high");
            let mut optics = b.optics.get();
            optics[rail as usize] = true;
            b.optics.set(optics);
            b.acts.borrow_mut().push(Act::Optics);
            b.at_edge(Some(rail))
        })
    }
    fn off(&mut self) {
        BENCH.with(|b| {
            if b.powered() {
                b.at_edge(None);
                b.cut.set((Instant::now().as_micros(), b.looks.get()))
            }
            b.optics.set([false; 2])
        })
    }
    fn mask_motion(&mut self) {}
    fn connect_motion(&mut self) {}
    fn arm_motion(&mut self) {}
    fn sample_and_cut(&mut self) -> Option<(Reading, u32, u32)> {
        self.off();
        Some((Reading::mv(3270), 460, now()))
    }
    fn critical<T>(&mut self, op: impl FnOnce(&mut Self) -> T) -> T {
        op(self)
    }
}
