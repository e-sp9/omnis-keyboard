//! Runs `device/src/bench.rs` on the host, for the check of all keys: from
//! the commands and words that the tester sees over SWD down to the pins of
//! the matrix. The board and the lamp are stand-ins. Each write to a column
//! asserts that the optics and the lamp are off and that USB is steady.
//! Time is that of embassy's mock clock, so a run is the same every time.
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
            assert!(gap < Duration::from_millis(125), "{gap:?}");
            self.0 = Instant::now()
        }
    }
}

use bench::OMNIS_BENCH;
use board::{Act, BENCH, Bench, Dip};
use core::{
    pin::pin,
    sync::atomic::Ordering,
    task::{Context, Waker},
};
use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Instant, MockDriver, Timer};
use omnis_core::pins::position;
use std::sync::{Mutex, PoisonError};

const KEYS: u32 = 0x4b45_5953;
const TEST: u32 = 0x5445_5354;
const SERVICE: u32 = 0x5345_5256;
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
            assert_eq!([2, 3, 4, 24].map(word), [3270, 5000, 1500, 96]);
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

#[test]
fn it_is_refused_without_usb_and_puts_out_a_lit_lamp() {
    for right in [false, true] {
        run(right, async move || {
            with(Bench::unplug);
            pass(20).await;
            assert_eq!(command(KEYS).await, 10);
            assert_eq!(command(LIGHT | 50).await, 7);
            assert!(light::lit());
            // The lamp goes out at once, and the command waits for 350 ms.
            command(KEYS).await;
            assert!(!light::lit());
            assert_eq!(word(0), KEYS);
            pass(300).await;
            assert_eq!(word(0), KEYS);
            pass(100).await;
            assert_eq!([word(0), word(9)], [0, 10]);
            assert!(with(Bench::untouched));
            // USB does not start a command that waits. It ends the wait.
            assert_eq!(command(LIGHT | 50).await, 7);
            command(KEYS).await;
            assert_eq!(word(0), KEYS);
            with(Bench::plug);
            pass(5).await;
            assert_eq!([word(0), word(9)], [0, 23]);
            pass(500).await;
            assert!(with(Bench::untouched));
            assert_eq!(command(KEYS).await, 22)
        })
    }
}

#[test]
fn it_is_refused_while_the_optics_are_not_at_rest() {
    run(true, async || {
        // A supply that has not discharged.
        with(|b| b.leak.set(100));
        assert_eq!(command(KEYS).await, 12);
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
            with(|b| {
                b.send.set(Some((n, KEYS)));
                b.answer.set(None)
            });
            command(TEST).await;
            pass(60).await;
            assert_eq!(with(|b| b.send.get()), None, "{n}");
            assert_eq!(with(|b| b.answer.get()), Some(11), "{n}");
            assert_eq!([word(0), word(1), word(9)], [0, 2, 1], "{n}");
            assert_eq!(acts(), [Act::Optics; 2]);
            command(SERVICE).await;
            while word(1) != 1 {
                pass(1).await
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
                (LIGHT | 1, 19),
                (1, 16),
                (0x4341_4c32, 17),
                (TEST, if right { 11 } else { 16 }),
                (SERVICE, if right { 0 } else { 16 }),
            ] {
                close(&[(0, 0)]);
                assert_eq!(command(KEYS).await, 22);
                pass(20).await;
                assert!(scanning());
                assert_eq!(command(v).await, result, "{v:#x}");
                assert_eq!(found(), [1; 3]);
                at_rest().await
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
            with(Bench::unplug);
            pass(20).await;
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

/// A command and a change of the supply that the loop finds in one pass.
#[test]
fn a_command_together_with_a_fault_does_not_start() {
    let faults: [fn(&Bench); 4] = [
        |b| b.warned.set(true),
        |b| b.removed.set(true),
        Bench::unplug,
        // Gone and back again, which leaves both latches.
        |b| {
            b.unplug();
            b.plug()
        },
    ];
    for right in [false, true] {
        for fault in faults {
            for v in [KEYS, TEST, SERVICE, LIGHT, LIGHT | 1, 1] {
                run(right, async move || {
                    let write = || OMNIS_BENCH[0].store(v, Ordering::Release);
                    // With the check at rest the command is refused, and
                    // leaves no trace.
                    write();
                    with(fault);
                    pass(5).await;
                    let refused = match v {
                        KEYS => 23,
                        LIGHT..=0x4c45_ffff => 19,
                        _ => 10,
                    };
                    assert_eq!([word(0), word(9)], [0, refused], "{v:#x}");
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

/// A fault alone changes no result, and on battery the lamp still answers.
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
            assert_eq!(command(LIGHT | 1).await, 7);
            assert_eq!(command(LIGHT).await, 8)
        })
    }
}
