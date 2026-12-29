//! Runs `device/src/bench.rs` on the host: the check of all keys, the lamp
//! and the calibration, from the commands and words that the tester sees over
//! SWD down to the pins of the matrix. The board and the lamp are stand-ins.
//! Each write to a column asserts that the optics and the lamp are off and
//! that USB is steady. Time is that of embassy's mock clock, so a run is the
//! same every time.
extern crate self as embassy_nrf;

#[path = "../../../device/src/bench.rs"]
mod bench;
mod board;
mod light;
pub mod pac;
/// The watchdog, which resets the device after 250 ms.
pub mod wdt {
    use embassy_time::{Duration, Instant};
    pub struct WatchdogHandle(pub Instant);
    impl WatchdogHandle {
        pub fn pet(&mut self) {
            let gap = Instant::now() - self.0;
            // A save is the longest: 45 partial erases and the looks at the
            // holder of the cell.
            assert!(gap < Duration::from_millis(150), "{gap:?}");
            self.0 = Instant::now()
        }
    }
}

use bench::OMNIS_BENCH;
use board::{Act, BENCH, Bench, Dip, Event, Snap, Trip};
use core::{
    pin::pin,
    sync::atomic::Ordering,
    task::{Context, Waker},
};
use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Instant, MockDriver, Timer};
use omnis_core::{
    calibration::{CHANNELS, Gains},
    pins::position,
    supervisor::Rail,
};
use std::sync::{Mutex, PoisonError};

const KEYS: u32 = 0x4b45_5953;
const TEST: u32 = 0x5445_5354;
const MEASURE: u32 = 0x5450_3132;
const SERVICE: u32 = 0x5345_5256;
const PREVIEW: u32 = 0x4341_4c31;
const SAVE: u32 = 0x4341_4c32;
const LIGHT: u32 = 0x4c45_0000;
/// What the README asks for once every key of a hand has been pressed.
const ALL: [u32; 2] = [0xfd_f7ff, 0x71_f7df];
const SK18: (usize, usize) = (0, 5);
const SK4: (usize, usize) = (3, 5);

fn word(i: usize) -> u32 {
    OMNIS_BENCH[i].load(Ordering::Acquire)
}
/// Raw, stable and seen.
fn found() -> [u32; 3] {
    [word(27), word(28), word(29)]
}
async fn pass(ms: u64) {
    Timer::after_millis(ms).await
}
/// Write a command, wait and return the result.
async fn command(v: u32) -> u32 {
    OMNIS_BENCH[0].store(v, Ordering::Release);
    pass(5).await;
    word(9)
}
fn with<T>(f: impl FnOnce(&Bench) -> T) -> T {
    BENCH.with(f)
}
/// Close exactly these switches.
fn close(keys: &[(usize, usize)]) {
    with(|b| *b.closed.borrow_mut() = keys.to_vec())
}
fn acts() -> Vec<Act> {
    with(|b| b.acts.take())
}
fn scanning() -> bool {
    let acts = acts();
    with(|b| b.scanned(&acts))
}
/// The check is over: all columns are low, none goes high again, and the
/// words stay as they are.
async fn at_rest() {
    acts();
    let before = [27, 28, 29, 30].map(word);
    for _ in 0..300 {
        assert!(with(Bench::columns_low));
        pass(1).await
    }
    assert!(!scanning());
    assert_eq!([27, 28, 29, 30].map(word), before)
}
fn keys(right: bool) -> Vec<(usize, usize)> {
    (0..4)
        .flat_map(|r| (0..6).map(move |c| (r, c)))
        .filter(|&(r, c)| position(right, r as u8, c as u8).is_some())
        .collect()
}

/// One hand after reset on 5 V, for longer than the wait for the lamp.
fn run(right: bool, script: impl AsyncFnOnce() + Send + 'static) {
    // Statics are shared, so the tests take turns. Each has its own thread,
    // and with it its own board.
    static TURN: Mutex<()> = Mutex::new(());
    let _turn = TURN.lock().unwrap_or_else(PoisonError::into_inner);
    let result = std::thread::spawn(move || {
        for w in &OMNIS_BENCH {
            w.store(0, Ordering::Release)
        }
        with(|b| b.right.set(right));
        let mut task = pin!(async {
            let watchdog = wdt::WatchdogHandle(Instant::now());
            let device = bench::run(board::Board::new(), right, watchdog, light::Lamp::new());
            let script = async {
                pass(400).await;
                script().await
            };
            matches!(select(device, script).await, Either::Second(()))
        });
        let mut cx = Context::from_waker(Waker::noop());
        let start = Instant::now();
        loop {
            if let std::task::Poll::Ready(done) = task.as_mut().poll(&mut cx) {
                return assert!(done);
            }
            MockDriver::get().advance(Duration::from_micros(100));
            assert!(start.elapsed().as_secs() < 1_000, "it hangs");
        }
    })
    .join();
    if let Err(e) = result {
        std::panic::resume_unwind(e)
    }
}

#[test]
fn without_the_command_no_pin_of_the_matrix_is_touched() {
    for right in [false, true] {
        run(right, async move || {
            close(&keys(right));
            for v in [0, 1, TEST, LIGHT, LIGHT | 1, KEYS ^ 1, SERVICE] {
                command(v).await;
                pass(500).await;
                assert!(with(Bench::untouched), "{v:#x}")
            }
            assert_eq!([27, 28, 29, 30].map(word), [0; 4]);
            // The words before them are where they were.
            assert_eq!([2, 3, 4, 24].map(word), [3270, 5000, 0, 96]);
            assert_eq!(word(1), u32::from(right))
        })
    }
}

#[test]
fn every_key_alone_shows_its_own_bit_and_all_make_the_mask() {
    for right in [false, true] {
        run(right, async move || {
            assert_eq!(command(KEYS).await, 22);
            assert_eq!(found(), [0; 3]);
            let mut all = 0;
            let keys = keys(right);
            assert_eq!(keys.len(), if right { 18 } else { 22 });
            for key in keys {
                let bit = 1 << (key.0 * 6 + key.1);
                close(&[key]);
                pass(20).await;
                all |= bit;
                assert_eq!(found(), [bit, bit, all], "{key:?}");
                let scans = word(30);
                close(&[]);
                pass(20).await;
                assert_eq!(found(), [0, 0, all], "{key:?}");
                assert!(word(30) > scans)
            }
            assert_eq!(all, ALL[usize::from(right)]);
            assert_eq!(word(9), 22);
            // The other measurements go on meanwhile.
            let measured = word(11);
            pass(250).await;
            assert!(word(11) > measured)
        })
    }
}

#[test]
fn column_5_of_the_left_tells_sk18_from_sk4() {
    run(false, async || {
        command(KEYS).await;
        for (closed, bits) in [
            (&[SK18][..], 0x00_0020),
            (&[SK18, SK4], 0x80_0020),
            (&[SK4], 0x80_0000),
            (&[], 0),
        ] {
            close(closed);
            pass(20).await;
            assert_eq!(found()[..2], [bits; 2]);
        }
        assert_eq!(word(29), 0x80_0020);
        // All four keys of the corner board at once, and then all 22.
        close(&[(3, 0), (3, 1), (3, 2), SK4]);
        pass(20).await;
        assert_eq!(found()[..2], [0x9c_0000; 2]);
        close(&keys(false));
        pass(20).await;
        assert_eq!(found(), [ALL[0]; 3]);
        // The command once more begins again from nothing.
        close(&[]);
        assert_eq!(command(KEYS).await, 22);
        assert_eq!(found(), [0; 3]);
        assert!(word(30) < 10);
        // A key that is held at the start counts like any other.
        close(&[SK4]);
        command(KEYS).await;
        pass(20).await;
        assert_eq!(found(), [0x80_0000; 3])
    })
}

#[test]
fn a_short_contact_is_raw_only() {
    run(true, async || {
        command(KEYS).await;
        close(&[(3, 4)]);
        pass(3).await;
        assert_eq!(found(), [1 << 22, 0, 0]);
        close(&[]);
        pass(20).await;
        assert_eq!(found(), [0; 3])
    })
}

/// What the tester sees of a wrong board, against `ALL` and the one bit that
/// a key alone should have.
#[test]
fn faults_of_the_board_show() {
    run(false, async || {
        command(KEYS).await;
        // A diode the wrong way round: the key is never seen.
        with(|b| b.reversed.set(Some(SK4)));
        for key in keys(false) {
            close(&[key]);
            pass(20).await
        }
        assert_eq!(word(29), ALL[0] & !0x80_0000);
        with(|b| b.reversed.set(None));
        // Bridged columns: a second bit with one key, or none.
        close(&[SK4]);
        for (reads, bits) in [(true, 0xc0_0000), (false, 0)] {
            with(|b| b.columns.set(Some((4, 5, reads))));
            pass(20).await;
            assert_eq!(found()[..2], [bits; 2])
        }
        // Bridged rows: a second bit.
        with(|b| b.columns.set(None));
        with(|b| b.rows.set(Some((2, 3))));
        pass(20).await;
        assert_eq!(found()[..2], [0x82_0000; 2]);
        with(|b| b.rows.set(None));
        // Crossings without a switch, with no key pressed.
        for key in [(1, 5), (2, 5)] {
            close(&[key]);
            pass(20).await;
            let bit = 1 << (key.0 * 6 + key.1);
            assert_eq!(found()[..2], [bit; 2]);
            assert_eq!(ALL[0] & bit, 0)
        }
    });
    run(true, async || {
        command(KEYS).await;
        for key in [(3, 0), (3, 1)] {
            close(&[key]);
            pass(20).await;
            let bit = 1 << (key.0 * 6 + key.1);
            assert_eq!(found()[..2], [bit; 2]);
            assert_eq!(ALL[1] & bit, 0)
        }
    })
}

/// Dark, and long enough for any other command to start at once.
async fn lamp_off() {
    assert_eq!(command(LIGHT).await, 8);
    assert!(!light::lit());
    pass(400).await
}

#[test]
fn it_puts_out_a_lit_lamp_and_waits() {
    for right in [false, true] {
        run(right, async move || {
            assert_eq!(command(LIGHT | 50).await, 7);
            assert!(light::lit());
            // The lamp goes out at once, and the command waits for 350 ms.
            command(KEYS).await;
            assert!(!light::lit());
            assert_eq!(word(0), KEYS);
            pass(300).await;
            assert_eq!(word(0), KEYS);
            assert!(with(Bench::untouched));
            pass(100).await;
            assert_eq!([word(0), word(9)], [0, 22]);
            assert!(scanning());
            // A plug or an unplug does not start a command that waits. It
            // ends the wait.
            assert_eq!(command(LIGHT | 50).await, 7);
            command(KEYS).await;
            assert_eq!(word(0), KEYS);
            with(Bench::unplug);
            pass(5).await;
            assert_eq!([word(0), word(9)], [0, 23]);
            at_rest().await;
            with(Bench::plug);
            pass(20).await;
            at_rest().await;
            assert_eq!(command(KEYS).await, 22)
        })
    }
}

/// The probe must never see a board on the cell, so nothing there needs it.
#[test]
fn without_usb_nothing_starts() {
    for right in [false, true] {
        run(right, async move || {
            // The cell carries the board on. Whether the holder reads like
            // one or not, every command is refused.
            with(Bench::unplug);
            pass(20).await;
            for cell in [Some(1500), Some(0), None] {
                with(|b| b.cell.set(cell));
                for v in [KEYS, PREVIEW, SAVE, TEST, MEASURE, SERVICE, 1] {
                    assert_eq!(command(v).await, 10, "{v:#x}")
                }
                for v in [LIGHT | 1, LIGHT | 100] {
                    assert_eq!(command(v).await, 19);
                    assert!(!light::lit())
                }
                assert_eq!(command(LIGHT).await, 8)
            }
            assert!(with(Bench::untouched));
            assert!(with(|b| b.acts.borrow().is_empty()));
            assert_eq!(with(|b| (b.previewed.get(), b.saved())), (None, None))
        })
    }
}

#[test]
fn it_is_refused_while_the_optics_are_not_at_rest() {
    run(true, async || {
        // A supply that has not discharged.
        with(|b| b.leak.set(100));
        assert_eq!(command(KEYS).await, 12);
        assert_eq!(command(LIGHT | 1).await, 19);
        with(|b| b.leak.set(99));
        // The record is locked at first, as on any new board.
        assert_eq!(word(1), 2);
        assert_eq!(command(KEYS).await, 22);
        assert_eq!(command(SERVICE).await, 0);
        assert_eq!(word(1), 3);
        assert_eq!(command(KEYS).await, 11);
        assert_eq!(word(1), 3);
        at_rest().await;
        while word(1) != 1 {
            pass(1).await
        }
        // At any moment of a test pulse, which goes on to its end.
        acts();
        for n in [0, 1, 5, 30, 35, 40, 100, 200] {
            // Nor does the lamp light meanwhile.
            for (v, result) in [(KEYS, 11), (LIGHT | 1, 19), (SAVE, 11)] {
                with(|b| {
                    b.send.set(Some((n, v)));
                    b.answer.set(None)
                });
                command(TEST).await;
                pass(60).await;
                assert_eq!(with(|b| b.send.get()), None, "{n}");
                assert_eq!(with(|b| b.answer.get()), Some(result), "{n}");
                assert_eq!([word(0), word(1), word(9)], [0, 2, 1], "{n}");
                assert_eq!(acts(), [Act::Optics; 2]);
                assert!(!light::lit());
                command(SERVICE).await;
                while word(1) != 1 {
                    pass(1).await
                }
            }
        }
    });
    // The left has no optics to wait for.
    run(false, async || {
        with(|b| b.leak.set(u16::MAX));
        assert_eq!(command(KEYS).await, 22)
    })
}

#[test]
fn every_command_ends_the_check_with_all_columns_low() {
    for right in [false, true] {
        run(right, async move || {
            for (v, result) in [
                (LIGHT, 8),
                (LIGHT | 1, 7),
                (1, 16),
                (SAVE, 17),
                (TEST, if right { 11 } else { 16 }),
                (SERVICE, if right { 0 } else { 16 }),
            ] {
                close(&[(0, 0)]);
                assert_eq!(command(KEYS).await, 22);
                pass(20).await;
                assert!(scanning());
                assert_eq!(command(v).await, result, "{v:#x}");
                assert_eq!(found(), [1; 3]);
                assert_eq!(light::lit(), v == LIGHT | 1);
                at_rest().await;
                if light::lit() {
                    lamp_off().await
                }
            }
            if right {
                // The optics rise only with the columns low, which the board
                // asserts at each edge.
                assert_eq!(command(KEYS).await, 22);
                acts();
                command(TEST).await;
                pass(60).await;
                assert_eq!([word(1), word(9)], [2, 1]);
                let acts = acts();
                let first = acts.iter().position(|a| *a == Act::Optics).unwrap();
                assert_eq!(acts[first..], [Act::Optics; 2]);
                at_rest().await
            }
        })
    }
}

#[test]
fn any_fault_of_the_supply_ends_the_check_with_all_columns_low() {
    let faults: [fn(&Bench); 6] = [
        Bench::unplug,
        // Gone and back between two looks: only the latch tells.
        |b| b.removed.set(true),
        |b| b.warned.set(true),
        |b| b.system.set(Some(2859)),
        |b| b.system.set(None),
        |b| b.unplug_after.set(Some(1)),
    ];
    for right in [false, true] {
        for fault in faults {
            run(right, async move || {
                close(&[(0, 0)]);
                assert_eq!(command(KEYS).await, 22);
                pass(20).await;
                with(fault);
                pass(3).await;
                assert_eq!(word(9), 23);
                assert_eq!(found(), [1; 3]);
                at_rest().await;
                // It does not go on by itself, but does when asked.
                with(|b| {
                    b.plug();
                    b.system.set(Some(2860))
                });
                pass(20).await;
                at_rest().await;
                assert_eq!(command(KEYS).await, 22);
                pass(20).await;
                assert!(scanning())
            })
        }
    }
}

/// USB goes while a column is high. That one goes low after its reading, and
/// no other goes high.
#[test]
fn a_fault_in_the_middle_of_a_scan_stops_it_at_the_next_column() {
    for (right, cols) in [(false, 6), (true, 5)] {
        run(right, async move || {
            for n in 1..=cols {
                close(&[]);
                assert_eq!(command(KEYS).await, 22);
                close(&keys(right));
                // Start counting between two scans.
                acts();
                with(|b| b.unplug_after.set(Some(n)));
                pass(3).await;
                let columns = acts();
                let expected: Vec<_> = (0..n as usize).map(Act::Column).collect();
                assert_eq!(columns, expected);
                assert_eq!(word(9), 23);
                assert_eq!(word(28), 0);
                at_rest().await;
                with(Bench::plug);
                pass(20).await
            }
        })
    }
}

/// The check is over with result 23, and nothing takes it up again until the
/// tester asks.
async fn over() {
    assert_eq!([word(0), word(9)], [0, 23]);
    at_rest().await;
    assert_eq!([word(0), word(9)], [0, 23]);
    assert_eq!(command(KEYS).await, 22);
    pass(20).await;
    assert!(scanning());
    assert_eq!(word(9), 22)
}

/// The reading every 100 ms and the one before each scan both count, even if
/// the next one is right again. A command written meanwhile does not start.
#[test]
fn one_wrong_reading_of_the_system_voltage_ends_the_check() {
    for right in [false, true] {
        for periodic in [true, false] {
            for reads in [Some(2859), None] {
                for v in [0, KEYS, TEST, SERVICE, LIGHT | 1] {
                    run(right, async move || {
                        close(&[(0, 0)]);
                        assert_eq!(command(KEYS).await, 22);
                        pass(20).await;
                        with(|b| {
                            b.dip.set(Some(Dip {
                                periodic,
                                reads,
                                command: v,
                            }))
                        });
                        while with(|b| b.dip.get().is_some()) {
                            assert_eq!(word(9), 22);
                            pass(1).await
                        }
                        assert_eq!(found(), [1; 3]);
                        if periodic {
                            // The tester sees the reading that did it.
                            assert_eq!(word(2), u32::from(reads.unwrap_or(u16::MAX)))
                        }
                        assert_eq!(word(1), u32::from(right) * 2);
                        over().await
                    })
                }
            }
        }
        // The lowest reading that is still right.
        run(right, async move || {
            command(KEYS).await;
            with(|b| {
                b.dip.set(Some(Dip {
                    periodic: true,
                    reads: Some(2860),
                    command: 0,
                }))
            });
            pass(200).await;
            assert!(with(|b| b.dip.get().is_none()));
            assert!(scanning());
            assert_eq!(word(9), 22)
        })
    }
}

/// The command waits for the lamp when the reading goes wrong.
#[test]
fn a_wrong_reading_also_drops_a_check_that_waits() {
    for right in [false, true] {
        run(right, async move || {
            assert_eq!(command(LIGHT | 50).await, 7);
            command(KEYS).await;
            assert_eq!(word(0), KEYS);
            with(|b| {
                b.dip.set(Some(Dip {
                    periodic: true,
                    reads: None,
                    command: 0,
                }))
            });
            pass(150).await;
            assert_eq!([word(0), word(9)], [0, 23]);
            pass(500).await;
            assert!(with(Bench::untouched));
            assert_eq!(word(9), 23)
        })
    }
}

/// Faults of the supply on USB that leave a latch.
const FAULTS: [fn(&Bench); 4] = [
    |b| b.warned.set(true),
    |b| b.removed.set(true),
    Bench::unplug,
    // Gone and back again, which leaves both latches.
    |b| {
        b.unplug();
        b.plug()
    },
];
/// One wrong reading of the system voltage, the next one or this very one.
/// USB is steady and no latch tells of it.
const DIPS: [fn(&Bench); 2] = [|b| dip(b, Some(2859)), |b| dip(b, None)];
fn dip(b: &Bench, reads: Option<u16>) {
    b.dip.set(Some(Dip {
        periodic: false,
        reads,
        command: 0,
    }))
}
const COMMANDS: [u32; 8] = [0, KEYS, TEST, MEASURE, SERVICE, LIGHT, LIGHT | 1, 1];
/// Both tests of the optics, with the number of readings in the whole pulse
/// and the result. The last two are the system and the sensor supply.
const PULSES: [(u32, u32, u32); 2] = [(TEST, 328, 1), (MEASURE, 80_787, 5)];
/// The result of a command that a fault of the supply has dropped.
fn refused(v: u32) -> u32 {
    match v {
        KEYS => 23,
        LIGHT..=0x4c45_ffff => 19,
        _ => 10,
    }
}

/// A command and a change of the supply that the loop finds in one pass.
#[test]
fn a_command_together_with_a_fault_does_not_start() {
    for right in [false, true] {
        for fault in FAULTS {
            for v in [KEYS, TEST, SERVICE, LIGHT, LIGHT | 1, 1] {
                run(right, async move || {
                    let write = || OMNIS_BENCH[0].store(v, Ordering::Release);
                    // With the check at rest the command is refused, and
                    // leaves no trace.
                    write();
                    with(fault);
                    pass(5).await;
                    assert_eq!([word(0), word(9)], [0, refused(v)], "{v:#x}");
                    pass(20).await;
                    assert!(with(Bench::untouched));
                    assert_eq!(word(1), u32::from(right) * 2);
                    assert!(!light::lit());
                    // With the check running it ends that as well.
                    with(Bench::plug);
                    pass(20).await;
                    close(&[(0, 0)]);
                    assert_eq!(command(KEYS).await, 22);
                    pass(20).await;
                    assert!(scanning());
                    let scans = word(30);
                    write();
                    with(fault);
                    pass(5).await;
                    assert!(!scanning(), "{v:#x}");
                    assert_eq!(found(), [1; 3]);
                    assert_eq!(word(30), scans);
                    assert!(!light::lit());
                    assert_eq!(word(9), 23);
                    // Back on USB it stays at rest.
                    if !with(|b| b.usb.get()) {
                        at_rest().await;
                        with(Bench::plug);
                        pass(20).await
                    }
                    over().await
                })
            }
        }
    }
}

/// A fault alone changes no result, and the lamp answers without USB too.
#[test]
fn a_fault_without_a_command_leaves_the_result() {
    for right in [false, true] {
        run(right, async move || {
            assert_eq!(command(1).await, 16);
            with(|b| b.warned.set(true));
            pass(20).await;
            with(Bench::unplug);
            pass(200).await;
            assert_eq!(word(9), 16);
            assert_eq!(command(KEYS).await, 10);
            assert_eq!(command(LIGHT | 1).await, 19);
            assert_eq!(command(LIGHT).await, 8);
            with(Bench::plug);
            pass(20).await;
            assert_eq!(command(LIGHT | 1).await, 7)
        })
    }
}

/// The lamp lit, or waiting to light again.
async fn lamp_on(lit: bool) {
    pass(500).await;
    assert_eq!(command(LIGHT | 50).await, 7);
    if !lit {
        assert_eq!(command(LIGHT).await, 8);
        assert_eq!(command(LIGHT | 50).await, 7)
    }
    assert_eq!(light::lit(), lit)
}

/// The supply changes while the lamp is lit, or about to be. The lamp goes
/// dark for that reason too, but word 9 tells of the dropped command.
#[test]
fn a_dropped_command_keeps_its_result_when_the_lamp_goes_out() {
    // Without a cell the system voltage goes with USB.
    let fall: fn(&Bench) = |b| {
        b.unplug();
        b.system.set(Some(2500))
    };
    for right in [false, true] {
        for fault in FAULTS.into_iter().chain([fall]) {
            for lit in [true, false] {
                for v in [0, KEYS, TEST, MEASURE, SERVICE, LIGHT, LIGHT | 1, 1] {
                    run(right, async move || {
                        lamp_on(lit).await;
                        OMNIS_BENCH[0].store(v, Ordering::Release);
                        with(fault);
                        let result = if v == 0 { 20 } else { refused(v) };
                        // Longer than the lamp would have been lit.
                        for _ in 0..1_000 {
                            pass(5).await;
                            assert_eq!([word(0), word(9)], [0, result], "{v:#x}");
                            assert!(!light::lit())
                        }
                        assert!(with(Bench::untouched));
                        assert_eq!(word(1), u32::from(right) * 2);
                        // Written again, it starts.
                        with(|b| {
                            b.plug();
                            b.system.set(Some(3270))
                        });
                        pass(20).await;
                        assert_eq!(command(KEYS).await, 22)
                    })
                }
            }
        }
    }
}

/// The right hand on USB with its record unlocked, ready for a test.
async fn ready() {
    with(|b| {
        b.plug();
        b.warned.set(false)
    });
    pass(20).await;
    command(SERVICE).await;
    while word(1) != 1 {
        pass(1).await
    }
    acts();
}
/// Run a test with this fault, and look at the result for a while.
async fn trip(test: u32, trip: Trip, result: u32) {
    with(|b| b.trip.set(Some(trip)));
    let what = (test, trip.command, trip.at, trip.late);
    pulse(test, result, &what).await;
    assert!(with(|b| b.trip.get().is_none()), "{what:x?}")
}
/// Run a test that ends with this result and leaves the lock closed.
async fn pulse(test: u32, result: u32, what: &impl core::fmt::Debug) {
    OMNIS_BENCH[0].store(test, Ordering::Release);
    // The loop does not sleep while the optics are up. A good result comes
    // 10 ms after they went off, with the last look at the holder.
    pass(100).await;
    pass(20).await;
    for _ in 0..200 {
        let state = [word(0), word(1), word(9)];
        assert_eq!(state, [0, 2, result], "{what:x?}");
        pass(1).await
    }
    let acts = acts();
    assert!((1..=2).contains(&acts.len()));
    assert!(acts.iter().all(|a| *a == Act::Optics));
    assert!(with(|b| !b.powered()));
    assert!(!light::lit())
}

/// The result of the test says more than that of the command, which is
/// dropped all the same. The readings from 28 on are around the edge of the
/// sensor supply, where the supervisor itself finds the fault.
#[test]
fn a_fault_during_a_test_gives_result_2_whatever_the_command() {
    for test in [TEST, MEASURE] {
        for late in [false, true] {
            for fault in FAULTS {
                for command in COMMANDS {
                    run(true, async move || {
                        for at in [0, 1, 5].into_iter().chain(28..42) {
                            ready().await;
                            let (at, fault) = (Some(at), Some(fault));
                            let what = Trip {
                                at,
                                fault,
                                command,
                                late,
                            };
                            trip(test, what, 2).await
                        }
                    })
                }
            }
        }
    }
}

/// The readings of the last pass are part of the test too. The supervisor
/// has looked at the latches before them.
#[test]
fn a_fault_at_the_last_readings_gives_result_2() {
    for (test, readings, good) in PULSES {
        // There are exactly that many readings with the optics up.
        run(true, async move || {
            ready().await;
            with(|b| {
                b.trip.set(Some(Trip {
                    at: Some(readings),
                    fault: Some(|_| ()),
                    command: 0,
                    late: false,
                }))
            });
            pulse(test, good, &test).await;
            assert_eq!(with(|b| b.trip.take()).unwrap().at, Some(0))
        });
        for fault in FAULTS {
            for command in COMMANDS {
                run(true, async move || {
                    // The whole measurement takes 3 s of the clock.
                    let lates = if test == TEST { 2 } else { 1 };
                    for at in [readings - 2, readings - 1] {
                        for late in [false, true].into_iter().take(lates) {
                            ready().await;
                            let (at, fault) = (Some(at), Some(fault));
                            let what = Trip {
                                at,
                                fault,
                                command,
                                late,
                            };
                            trip(test, what, 2).await
                        }
                    }
                })
            }
        }
    }
}

/// A fault at an edge of the optics is one of the test: at the rise of
/// either rail, and up to the moment when both fall.
#[test]
fn a_fault_at_an_edge_of_the_optics_gives_result_2() {
    for (test, ..) in PULSES {
        for fault in FAULTS {
            for command in COMMANDS {
                run(true, async move || {
                    for rail in [Some(Rail::Logic), Some(Rail::Sensor), None] {
                        ready().await;
                        with(|b| {
                            b.snap.set(Some(Snap {
                                rail,
                                fault,
                                command,
                            }))
                        });
                        pulse(test, 2, &(test, rail, command)).await;
                        assert!(with(|b| b.snap.get().is_none()))
                    }
                })
            }
        }
    }
}

/// One wrong reading ends a test without any latch. A command that comes
/// with it, or before the loop has gone round, neither lifts the lock nor
/// starts. Written again after the result, it is like any other.
#[test]
fn a_wrong_reading_during_a_test_keeps_the_lock_whatever_the_command() {
    for (test, ats) in [
        (TEST, [5, 40, 304].as_slice()),
        (MEASURE, &[5, 500, 80_740]),
    ] {
        for fault in DIPS {
            for command in COMMANDS {
                run(true, async move || {
                    for &at in ats {
                        for late in [false, true] {
                            ready().await;
                            let (at, fault) = (Some(at), Some(fault));
                            let what = Trip {
                                at,
                                fault,
                                command,
                                late,
                            };
                            trip(test, what, 2).await;
                            assert!(with(|b| b.dip.get().is_none()));
                            // The lock is still closed for a test, and the
                            // check of the keys and the lamp leave it.
                            assert_eq!(self::command(test).await, 11);
                            assert_eq!(self::command(KEYS).await, 22);
                            assert_eq!(self::command(LIGHT | 1).await, 7);
                            assert_eq!(word(1), 2);
                            lamp_off().await
                        }
                    }
                })
            }
        }
    }
}

/// The same with the command at the very reading that is wrong.
#[test]
fn a_command_at_the_wrong_reading_is_dropped() {
    fn arm<const COMMAND: u32, const READS: u16>(b: &Bench) {
        b.dip.set(Some(Dip {
            periodic: false,
            reads: (READS != 0).then_some(READS),
            command: COMMAND,
        }))
    }
    let faults: [fn(&Bench); 10] = [
        arm::<KEYS, 2859>,
        arm::<KEYS, 0>,
        arm::<SERVICE, 2859>,
        arm::<SERVICE, 0>,
        arm::<LIGHT, 2859>,
        arm::<LIGHT, 0>,
        arm::<TEST, 2859>,
        arm::<TEST, 0>,
        arm::<MEASURE, 2859>,
        arm::<MEASURE, 0>,
    ];
    for (test, at) in [(TEST, 5), (MEASURE, 5), (MEASURE, 500)] {
        for fault in faults {
            run(true, async move || {
                ready().await;
                let what = Trip {
                    at: Some(at),
                    fault: Some(fault),
                    command: 0,
                    late: false,
                };
                trip(test, what, 2).await;
                assert!(with(|b| b.dip.get().is_none()))
            })
        }
    }
}

/// Once a test has passed, a fault is like any other: a command written
/// with it is refused, and without one the result of the test stays.
#[test]
fn a_fault_right_after_a_test_does_not_make_it_fail() {
    for (test, _, good) in PULSES {
        for fault in FAULTS {
            for command in COMMANDS {
                run(true, async move || {
                    ready().await;
                    let what = Trip {
                        at: None,
                        fault: Some(fault),
                        command,
                        late: false,
                    };
                    let result = if command == 0 { good } else { refused(command) };
                    trip(test, what, result).await
                })
            }
        }
    }
}

/// The reading every 100 ms also counts for a check that waits for the lamp.
#[test]
fn a_check_that_waits_needs_the_system_voltage() {
    let dip = |reads, command| {
        with(|b| {
            b.dip.set(Some(Dip {
                periodic: true,
                reads,
                command,
            }))
        })
    };
    for right in [false, true] {
        for (reads, result) in [(Some(2860), 22), (Some(2859), 23), (None, 23)] {
            run(right, async move || {
                // The command waits when the reading comes.
                lamp_on(true).await;
                command(KEYS).await;
                assert!(!light::lit());
                assert_eq!(word(0), KEYS);
                dip(reads, 0);
                while with(|b| b.dip.get().is_some()) {
                    assert_eq!([word(0), word(9)], [KEYS, 7]);
                    pass(1).await
                }
                let waits = [word(0), word(9)];
                assert_eq!(waits, if result == 23 { [0, 23] } else { [KEYS, 7] });
                pass(500).await;
                assert_eq!([word(0), word(9)], [0, result]);
                assert_eq!(scanning(), result == 22);
                // The command comes together with the reading. Dropped or
                // not, it puts out the lamp.
                lamp_on(true).await;
                dip(reads, KEYS);
                while with(|b| b.dip.get().is_some()) {
                    assert!(light::lit());
                    pass(1).await
                }
                pass(5).await;
                assert!(!light::lit());
                pass(5_000).await;
                assert_eq!([word(0), word(9)], [0, result])
            })
        }
    }
}
/// The lamp goes by the same limit, before it lights and while it is lit.
#[test]
fn the_lamp_needs_the_system_voltage_of_usb() {
    for right in [false, true] {
        for low in [Some(2859), Some(2725), None] {
            run(right, async move || {
                with(|b| b.system.set(low));
                assert_eq!(command(LIGHT | 50).await, 20);
                assert!(!light::lit());
                with(|b| b.system.set(Some(2860)));
                assert_eq!(command(LIGHT | 50).await, 7);
                pass(1_000).await;
                assert!(light::lit());
                assert_eq!(word(9), 7);
                with(|b| b.system.set(low));
                pass(3).await;
                assert!(!light::lit());
                assert_eq!(word(9), 20);
                // It does not light again by itself.
                with(|b| b.system.set(Some(3270)));
                for _ in 0..1_000 {
                    pass(1).await;
                    assert!(!light::lit())
                }
                // Another command does it, and the lamp ends by itself.
                assert_eq!(command(LIGHT | 100).await, 7);
                pass(4_500).await;
                assert!(light::lit());
                pass(200).await;
                assert!(!light::lit());
                assert_eq!(word(9), 8);
                assert_eq!(command(LIGHT | 101).await, 16)
            })
        }
    }
}

/// What the tester writes: USB, and on the right the optical rail and the
/// die at that time.
fn write(usb: [u32; 2], rail: [u32; 2], die: u32) {
    let words = [
        (21, usb[0]),
        (17, usb[1]),
        (23, rail[0]),
        (19, rail[1]),
        (26, die),
    ];
    for (i, v) in words {
        OMNIS_BENCH[i].store(v, Ordering::Release)
    }
}
fn records() -> [Option<Gains>; 2] {
    with(|b| [b.previewed.get(), b.saved()])
}
/// All of the README's procedure for the right, up to the measured rail.
/// Returns the words for the tester to copy.
async fn measured() -> (u32, u32) {
    ready().await;
    write([word(13), 4950], [0; 2], 0);
    assert_eq!(command(PREVIEW).await, 3);
    pulse(TEST, 1, &"test").await;
    ready().await;
    pulse(MEASURE, 5, &"measure").await;
    (word(15), word(25))
}

/// One session on USB with an ordinary tester seals each hand, without a
/// cell and without anything in its place.
#[test]
fn one_session_on_usb_seals_the_calibration() {
    run(false, async || {
        write([word(13), 4950], [0; 2], 0);
        assert_eq!(command(PREVIEW).await, 3);
        assert_eq!(records()[1], None);
        assert_eq!(word(10) & 4, 0);
        OMNIS_BENCH[0].store(SAVE, Ordering::Release);
        pass(300).await;
        assert_eq!(word(9), 4);
        let [preview, saved] = records();
        assert_eq!(preview, saved);
        let g = saved.unwrap();
        let ppm = CHANNELS.map(|c| g.ppm(c));
        assert_eq!(ppm, [1_000_612, 990_000, 1_000_000, 1_000_000]);
        assert_eq!(Gains::decode(false, g.encode(false)), Some(g));
        assert_eq!(word(10) & 4, 4)
    });
    run(true, async || {
        let (nominal, die) = measured().await;
        assert_eq!((nominal, die), (1900, 96));
        write([5000, 4950], [nominal, 1881], die);
        OMNIS_BENCH[0].store(SAVE, Ordering::Release);
        pass(300).await;
        assert_eq!(word(9), 4);
        let g = records()[1].unwrap();
        let ppm = CHANNELS.map(|c| g.ppm(c));
        assert_eq!(ppm, [1_000_612, 990_000, 1_000_000, 990_000]);
        assert_eq!(g.temperature(), 96);
        assert_eq!(Gains::decode(true, g.encode(true)), Some(g))
    })
}

/// A cell in the holder, or a channel that does not read, stops everything
/// that a calibration needs. So does a cell that goes in just then.
#[test]
fn a_voltage_in_the_holder_refuses_the_calibration_and_the_optics() {
    for right in [false, true] {
        run(right, async move || {
            if right {
                let (nominal, die) = measured().await;
                write([5000; 2], [nominal, 1900], die);
                ready().await
            } else {
                write([5000; 2], [0; 2], 0)
            }
            let commands: &[u32] = if right {
                &[PREVIEW, SAVE, TEST, MEASURE]
            } else {
                &[PREVIEW, SAVE]
            };
            with(|b| b.previewed.set(None));
            for cell in [Some(300), Some(1100), Some(1500), Some(3300), None] {
                for &v in commands {
                    with(|b| b.cell.set(cell));
                    assert_eq!(command(v).await, 24, "{v:#x} {cell:?}");
                    // At either of the two looks before a start.
                    for look in [0, 1] {
                        with(|b| {
                            b.cell.set(Some(0));
                            b.at_look.set(Some((look, |b| b.cell.set(Some(1500)))))
                        });
                        assert_eq!(command(v).await, 24, "{v:#x} {cell:?}")
                    }
                }
            }
            // The tester sees the voltage.
            pass(200).await;
            assert_eq!(word(4), 1500);
            // USB that goes at this reading is what it is, not a cell.
            for &v in commands {
                for look in [0, 1] {
                    with(|b| {
                        b.cell.set(Some(0));
                        b.at_look.set(Some((look, Bench::unplug)))
                    });
                    assert_eq!(command(v).await, 10, "{v:#x}");
                    with(Bench::plug);
                    pass(20).await
                }
            }
            assert_eq!(records(), [None; 2]);
            assert!(acts().is_empty() && with(|b| !b.powered()));
            // What the input reads without a cell is allowed.
            with(|b| b.cell.set(Some(299)));
            assert_eq!(command(PREVIEW).await, 3);
            OMNIS_BENCH[0].store(SAVE, Ordering::Release);
            pass(300).await;
            assert_eq!(word(9), 4)
        })
    }
}

/// A new cell goes in 0.3 ms before one of the looks at the holder, `look`
/// others after now.
fn insert_at(look: u32) {
    with(|b| b.at_look.set(Some((look, Bench::insert))))
}
/// Everything that needs an empty holder, ready to go: each hand, and what
/// a save needs written.
async fn all_set(right: bool) -> &'static [u32] {
    if right {
        let (nominal, die) = measured().await;
        write([5000; 2], [nominal, 1900], die);
        ready().await;
        &[PREVIEW, SAVE, TEST, MEASURE]
    } else {
        write([5000; 2], [0; 2], 0);
        &[PREVIEW, SAVE]
    }
}
async fn save() -> u32 {
    OMNIS_BENCH[0].store(SAVE, Ordering::Release);
    pass(300).await;
    word(9)
}
/// The input of the cell follows only slowly. The first look sees 49 mV of
/// a new cell, and the second one tells.
#[test]
fn a_cell_that_went_in_right_before_a_command_refuses_it() {
    for right in [false, true] {
        run(right, async move || {
            let commands = all_set(right).await;
            with(|b| b.previewed.set(None));
            for &v in commands {
                insert_at(0);
                assert_eq!(command(v).await, 24, "{v:#x}");
                assert!(with(|b| b.at_look.get().is_none()));
                with(Bench::take_out);
                pass(20).await
            }
            let first = with(|b| {
                b.insert();
                b.holder()
            });
            assert_eq!(first, Some(49));
            assert_eq!(records(), [None; 2]);
            assert!(acts().is_empty() && with(|b| !b.powered()))
        })
    }
}

/// One look at the holder fails, and the next one reads zero again.
fn stumble(b: &Bench) {
    b.cell.set(None);
    b.at_look.set(Some((0, |b| b.cell.set(Some(0)))))
}
/// Looks at the holder from the command to the end of a save over an old
/// record: two at first, one before that loses its seal, one before each
/// partial erase and each word but the seal, and one before that, 10 ms
/// later. The words are 0 to 12, and the last one is the seal.
const SAVE_LOOKS: u32 = 2 + 1 + 45 + 12 + 1;
const SEALED: usize = 12;
/// A cell goes in at any moment of a save, or its input stops reading. The
/// page then never holds a record. Before the first erase the old one stays.
#[test]
fn a_cell_during_a_save_leaves_no_record() {
    let voltages: [Event; 4] = [
        Bench::insert,
        |b| b.cell.set(Some(300)),
        |b| b.cell.set(None),
        stumble,
    ];
    for right in [false, true] {
        for (i, event) in voltages.into_iter().enumerate() {
            run(right, async move || {
                all_set(right).await;
                for look in 0..=SAVE_LOOKS {
                    assert_eq!(save().await, 4);
                    let old = records()[1];
                    assert!(old.is_some());
                    assert_eq!(word(10) & 4, 4);
                    with(|b| b.at_look.set(Some((look, event))));
                    let result = save().await;
                    assert!(with(|b| b.at_look.get().is_none()), "{look}");
                    // A look does not show a new cell yet, but the next one
                    // does. The last look comes 10 ms after the last word
                    // but the seal, so a cell that is new then went in after
                    // all that the record is made of.
                    let new = u32::from(i == 0);
                    let over = look + new >= SAVE_LOOKS;
                    assert_eq!(result, if over { 4 } else { 24 }, "{i} {look}");
                    let kept = look + 2 * new <= 2 || over;
                    assert_eq!(records()[1], old.filter(|_| kept), "{i} {look}");
                    assert_eq!(word(10) & 4, u32::from(kept) * 4, "{i} {look}");
                    with(|b| {
                        b.take_out();
                        b.cell.set(Some(0))
                    });
                    pass(20).await
                }
            })
        }
    }
}
/// USB goes at any moment of a save, or the flash refuses the next step.
/// That is result 18 and no cell. Without USB no word may be written, not
/// even one that takes a record back. The page then holds none, whatever a
/// page reads that is only partly erased. Before the first change the old
/// record stays.
#[test]
fn usb_that_goes_during_a_save_leaves_no_half_record() {
    let faults: [Event; 3] = [
        Bench::unplug,
        |b| b.warned.set(true),
        |b| b.saves.set(false),
    ];
    for right in [false, true] {
        for lingers in [false, true] {
            for (i, fault) in faults.into_iter().enumerate() {
                run(right, async move || {
                    all_set(right).await;
                    with(|b| b.lingers.set(lingers));
                    for look in 0..SAVE_LOOKS {
                        for after in [false, true] {
                            assert_eq!(save().await, 4);
                            let old = records()[1];
                            let at = Some((look, fault));
                            with(|b| if after { &b.after_look } else { &b.at_look }.set(at));
                            let result = save().await;
                            let what = format!("{i} {look} {after}");
                            let early = i < 2 && look < 2 && !(look == 1 && after);
                            assert_eq!(result, if early { 10 } else { 18 }, "{what}");
                            assert_eq!(records()[1], old.filter(|_| look <= 2), "{what}");
                            with(|b| {
                                b.plug();
                                b.saves.set(true)
                            });
                            pass(200).await;
                            assert_eq!(word(10) & 4, u32::from(look <= 2) * 4, "{what}")
                        }
                    }
                })
            }
        }
    }
}
/// The last look before the seal finds a cell, and in the same moment the
/// means to write are gone: USB, the permit or the voltage. There is nothing
/// to take back, so the next boot finds no record. The same without a cell.
#[test]
fn the_seal_waits_for_every_check() {
    let faults: [Option<Event>; 4] = [
        None,
        Some(Bench::unplug),
        Some(|b| b.saves.set(false)),
        Some(|b| b.warned.set(true)),
    ];
    for right in [false, true] {
        run(right, async move || {
            all_set(right).await;
            for old in [false, true] {
                for cell in [false, true] {
                    for (i, fault) in faults.into_iter().enumerate() {
                        let what = format!("{old} {cell} {i}");
                        if old {
                            assert_eq!(save().await, 4)
                        } else {
                            with(Bench::spoil)
                        }
                        // One look less without an old record.
                        let last = SAVE_LOOKS - 1 - u32::from(!old);
                        with(|b| {
                            b.written.borrow_mut().clear();
                            if cell {
                                b.at_look.set(Some((last, |b| b.cell.set(Some(1500)))))
                            }
                            b.after_look.set(fault.map(|f| (last, f)))
                        });
                        let result = save().await;
                        let good = !cell && fault.is_none();
                        let expected = match (good, cell) {
                            (true, _) => 4,
                            (_, true) => 24,
                            _ => 18,
                        };
                        assert_eq!(result, expected, "{what}");
                        // It was the look right before the seal: all other
                        // words are in, and the seal only if all is well.
                        let mut words: Vec<_> = (0..SEALED + usize::from(good)).collect();
                        if old {
                            words.insert(0, SEALED)
                        }
                        assert_eq!(with(|b| b.written.borrow().clone()), words, "{what}");
                        assert_eq!(records()[1].is_some(), good, "{what}");
                        with(|b| {
                            b.cell.set(Some(0));
                            b.saves.set(true);
                            b.plug()
                        });
                        pass(200).await;
                        assert_eq!(word(10) & 4, u32::from(good) * 4, "{what}")
                    }
                }
            }
        })
    }
}
/// The supply warns while a word is being written. The word may be there or
/// not, and the flash says no in either case. The result tells what the page
/// holds: with the seal in, a record that passed every check.
#[test]
fn the_result_of_a_save_is_what_the_page_holds() {
    let faults: [Event; 2] = [|b| b.warned.set(true), Bench::unplug];
    for right in [false, true] {
        for fault in faults {
            run(right, async move || {
                all_set(right).await;
                for index in 0..=SEALED {
                    with(|b| {
                        b.spoil();
                        b.at_word.set(Some((index, fault)))
                    });
                    let result = save().await;
                    let sealed = records()[1].is_some();
                    assert_eq!(sealed, index == SEALED, "{index}");
                    assert_eq!(result, if sealed { 4 } else { 18 }, "{index}");
                    with(Bench::plug);
                    pass(200).await;
                    assert_eq!(word(10) & 4, u32::from(sealed) * 4, "{index}")
                }
            })
        }
    }
}

/// A cell goes in while the optics are up. They go off as soon as its input
/// shows it, and the result is neither a pass nor a capture.
#[test]
fn a_cell_during_a_test_cuts_the_optics() {
    for (test, _, good) in PULSES {
        run(true, async move || {
            ready().await;
            let before = with(|b| b.looks.get());
            pulse(test, good, &test).await;
            let looks = with(|b| b.cut.get()).1 - before;
            // One a millisecond, after the two at the start.
            assert!(looks > if test == TEST { 10 } else { 2_000 }, "{looks}");
            let ats: Vec<_> = if test == TEST {
                (1..looks).collect()
            } else {
                vec![1, 2, 3, 10, 50, looks / 2, looks - 2, looks - 1]
            };
            for at in ats {
                ready().await;
                insert_at(at);
                pulse(test, 24, &(test, at)).await;
                assert!(with(|b| b.at_look.get().is_none()));
                let lasted = with(|b| b.cut.get().0 - b.inserted.get().unwrap());
                assert!(lasted < 4_000, "{at}: {lasted} µs");
                // With the cell still in nothing starts again.
                ready().await;
                assert_eq!(command(test).await, 24);
                with(Bench::take_out);
                pass(20).await
            }
            // One bad look is enough, also at the two after a measurement:
            // the one every 100 ms, and the last one.
            let after = if test == TEST { 0 } else { 1 };
            for at in [2, 5, looks - 1, looks, looks + after] {
                ready().await;
                with(|b| b.at_look.set(Some((at, stumble))));
                pulse(test, 24, &(test, at)).await;
                assert!(with(|b| b.at_look.get().is_none()))
            }
            // Right before both rails fall, too late for a look before that.
            // The test goes on until its result, so a command waits for it,
            // and a cell drops that one too.
            for command in COMMANDS {
                ready().await;
                with(|b| {
                    b.snap.set(Some(Snap {
                        rail: None,
                        fault: Bench::insert,
                        command,
                    }))
                });
                pulse(test, 24, &(test, command)).await;
                with(Bench::take_out);
                pass(20).await
            }
            for (command, result) in [(test, 11), (LIGHT, 8), (1, 16)] {
                ready().await;
                let what = Trip {
                    at: None,
                    fault: Some(|_| ()),
                    command,
                    late: false,
                };
                trip(test, what, result).await
            }
            // And one that goes in after the result is no matter of it.
            ready().await;
            pulse(test, good, &test).await;
            with(Bench::insert);
            pass(500).await;
            assert_eq!([word(0), word(1), word(9)], [0, 2, good])
        })
    }
}
/// The input stops reading, or reads 300 mV: off at the next look. Any
/// command written meanwhile is dropped like after a fault.
#[test]
fn a_bad_reading_of_the_holder_ends_a_test_whatever_the_command() {
    let events: [Event; 3] = [
        Bench::insert,
        |b| b.cell.set(Some(300)),
        |b| b.cell.set(None),
    ];
    for (test, readings, _) in PULSES {
        for event in events {
            for command in COMMANDS {
                run(true, async move || {
                    // The whole measurement takes 3 s of the clock.
                    let lates = if test == TEST { 2 } else { 1 };
                    for late in [false, true].into_iter().take(lates) {
                        for at in [5, 40, readings - 30, readings - 1] {
                            ready().await;
                            let what = Trip {
                                at: Some(at),
                                fault: Some(event),
                                command,
                                late,
                            };
                            trip(test, what, 24).await;
                            with(|b| {
                                b.take_out();
                                b.cell.set(Some(0))
                            });
                            pass(20).await
                        }
                    }
                })
            }
        }
    }
}
/// A fault of the supply has the first word, also with a cell in.
#[test]
fn a_fault_of_the_supply_comes_before_a_cell() {
    let events: [Event; 5] = [
        |b| {
            b.cell.set(Some(1500));
            b.warned.set(true)
        },
        |b| {
            b.cell.set(Some(1500));
            b.removed.set(true)
        },
        |b| {
            b.cell.set(Some(1500));
            b.unplug()
        },
        |b| {
            b.insert();
            dip(b, Some(2859))
        },
        |b| {
            b.insert();
            dip(b, None)
        },
    ];
    for (test, ..) in PULSES {
        for event in events {
            run(true, async move || {
                for look in [2, 3, 5, 10] {
                    ready().await;
                    with(|b| b.at_look.set(Some((look, event))));
                    pulse(test, 2, &(test, look)).await;
                    with(|b| {
                        b.take_out();
                        b.cell.set(Some(0))
                    })
                }
            })
        }
    }
}
/// A command waits for the lamp when a cell goes in. The reading every
/// 100 ms drops it if it needs an empty holder.
#[test]
fn a_cell_drops_a_command_that_waits_for_the_lamp() {
    for right in [false, true] {
        run(right, async move || {
            let commands = all_set(right).await;
            for &v in commands.iter().chain(&[KEYS]) {
                for cell in [Some(300), None] {
                    pass(400).await;
                    assert_eq!(command(LIGHT | 50).await, 7);
                    assert_eq!(command(v).await, 7);
                    assert!(!light::lit());
                    assert_eq!(word(0), v);
                    with(|b| b.cell.set(cell));
                    pass(120).await;
                    let dropped = v != KEYS;
                    let now = [word(0), word(9)];
                    assert_eq!(now, if dropped { [0, 24] } else { [KEYS, 7] });
                    // Even if the cell has gone again when its turn comes.
                    with(|b| b.cell.set(Some(0)));
                    pass(500).await;
                    let now = [word(0), word(9)];
                    assert_eq!(now, if dropped { [0, 24] } else { [0, 22] })
                }
            }
            assert_eq!(records()[1], None);
            assert!(with(|b| !b.powered()))
        })
    }
}

#[test]
fn wrong_values_and_faults_never_seal() {
    run(true, async || {
        let (nominal, die) = measured().await;
        let good = ([5000, 5000], [nominal, 1900], die);
        for (usb, rail, die) in [
            // Never written, or the tester shows a voltage no good board has.
            ([0; 2], [0; 2], 0),
            ([5000, 0], good.1, die),
            ([5000, 4590], good.1, die),
            ([5000, 5210], good.1, die),
            (good.0, [nominal, 0], die),
            (good.0, [nominal, 1700], die),
            (good.0, [nominal, 2100], die),
            // The nominal words fit no converter.
            ([5600, 5000], good.1, die),
            ([65535, 5000], good.1, die),
            (good.0, [1700, 1900], die),
            (good.0, [65535, 1900], die),
            // The die was too cold or too warm, or was not copied.
            (good.0, good.1, 71),
            (good.0, good.1, 113),
            (good.0, good.1, 65535),
        ] {
            write(usb, rail, die);
            assert_eq!(command(SAVE).await, 17, "{usb:?} {rail:?} {die}")
        }
        write(good.0, good.1, good.2);
        // The system voltage does not fit the regulator, or does not read.
        for system in [Some(3000), Some(3500), None] {
            with(|b| b.system.set(system));
            assert_eq!(command(SAVE).await, 17, "{system:?}")
        }
        with(|b| b.system.set(Some(3270)));
        assert_eq!(records()[1], None);
        // The flash refuses the record, or USB goes while it is written.
        let save = async || {
            OMNIS_BENCH[0].store(SAVE, Ordering::Release);
            pass(300).await;
            word(9)
        };
        with(|b| b.saves.set(false));
        assert_eq!(save().await, 18);
        with(|b| b.saves.set(true));
        assert_eq!(records()[1], None);
        assert_eq!(save().await, 4)
    })
}

/// Before the optics rise the supplies, the zero reading and the die must be
/// right.
#[test]
fn a_test_needs_its_supplies_and_a_zero_reading() {
    run(true, async || {
        ready().await;
        for test in [TEST, MEASURE] {
            for (system, vbus, result) in [
                (Some(3109), 5000, 13),
                (Some(3441), 5000, 13),
                (None, 5000, 13),
                (Some(3270), 4374, 14),
                (Some(3270), 5381, 14),
            ] {
                with(|b| {
                    b.system.set(system);
                    b.vbus.set(vbus)
                });
                assert_eq!(command(test).await, result)
            }
            with(|b| {
                b.system.set(Some(3270));
                b.vbus.set(5000);
                b.refreshes.set(false)
            });
            assert_eq!(command(test).await, 15);
            // It is tried again every 100 ms. Until then the rail has no
            // reading, and so counts as up.
            pass(200).await;
            assert_eq!(word(5), 65535);
            for v in [test, KEYS] {
                assert_eq!(command(v).await, 12)
            }
            assert_eq!(command(LIGHT | 1).await, 19);
            with(|b| b.refreshes.set(true));
            pass(200).await;
            assert_eq!(word(5), 3);
            // The rail fell only now, so the last zero reading stays. It
            // does for the display, but not for a start.
            with(|b| b.settled.set(false));
            assert_eq!(command(test).await, 15);
            assert_eq!(word(5), 3);
            with(|b| b.settled.set(true));
            // The capture range of the die, 18 to 28 °C.
            for die in [Some(71), Some(113), None] {
                with(|b| b.degrees.set(die));
                assert_eq!(command(test).await, 21, "{die:?}")
            }
            with(|b| b.degrees.set(Some(96)))
        }
        assert_eq!(word(1), 1);
        assert!(acts().is_empty());
        for (system, vbus) in [(3110, 4375), (3440, 5380)] {
            with(|b| {
                b.system.set(Some(system));
                b.vbus.set(vbus)
            });
            pulse(TEST, 1, &(system, vbus)).await;
            ready().await
        }
    })
}
