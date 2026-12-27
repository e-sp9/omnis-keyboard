//! SWD mailbox. No USB enumeration, radio or automatic test pulse.
use crate::{
    board::{Board, Matrix, clear_edges, die, now, pof_clear},
    light::{self, Lamp},
};
use core::sync::atomic::{AtomicU32, Ordering::*};
use embassy_time::Timer;
use omnis_core::{
    calibration::{CAPTURE_TEMP, Gains, recalibrate},
    light::{CYCLES, Measurement, OPTICAL_AFTER_LIGHT_US},
    matrix::{Check, Found},
    pins::side,
    power::{Channel::*, Reading, SYSTEM_USB_MIN_MV, vbus_ok},
    sensor::Fault,
    supervisor::{State, Supervisor},
};

const TEST: u32 = 0x5445_5354;
const MEASURE: u32 = 0x5450_3132;
/// High half of a lamp command. The low half is 0 for dark or the number of
/// pump cycles, 1..=100, in each dimming period of 100.
const LIGHT: u32 = 0x4c45;
/// Scan the keys until the next command, on either hand.
const KEYS: u32 = 0x4b45_5953;

// Single-command protocol: command, status, system, USB, battery, optical,
// peak, settled, elapsed-to-discharge, result, flags, sequence, then
// four nominal readings, four reference values, four captured readings and
// the die in 0.25 °C: now, at the end of the last pulse, and as captured,
// then the keys as `matrix::Found`: raw, stable, seen and number of scans.
#[unsafe(no_mangle)]
pub static OMNIS_BENCH: [AtomicU32; 31] = [const { AtomicU32::new(0) }; 31];
/// Also makes the reading current for the supervisor.
fn temperature() -> i32 {
    // No MPSL or SDC in this image. The normal firmware uses MPSL.
    let t = embassy_nrf::pac::TEMP;
    let at = now();
    t.events_datardy().write_value(0);
    t.tasks_start().write_value(1);
    while t.events_datardy().read() == 0 {
        core::hint::spin_loop()
    }
    let raw = t.temp().read() as i32;
    t.tasks_stop().write_value(1);
    die(raw, at);
    raw
}

fn accept(s: &mut Supervisor<Board>, right: bool, command: u32) -> u32 {
    let supply = s.supply();
    if !supply.usb || supply.transition {
        return 10;
    }
    if s.idle().is_none() {
        return 11;
    }
    if right && s.sample(Sensor).is_none_or(|v| v.at_least(100)) {
        return 12;
    }
    if command == KEYS {
        return 22;
    }
    if command == 0x4341_4c31 || command == 0x4341_4c32 {
        let preview = command == 0x4341_4c31;
        let mut nominal = core::array::from_fn(|i| OMNIS_BENCH[20 + i].load(Acquire));
        let mut reference = core::array::from_fn(|i| OMNIS_BENCH[16 + i].load(Acquire));
        if preview {
            nominal[2..].copy_from_slice(&[1300, 1900]);
            reference[2..].copy_from_slice(&[1300, 1900]);
        }
        // The preview never reaches the optics or the flash.
        let captured = if preview {
            CAPTURE_TEMP.0
        } else {
            OMNIS_BENCH[26].load(Acquire) as i32
        };
        let Some(g) = Gains::derive(right, nominal, reference, captured) else {
            return 17;
        };
        let b = s.idle().unwrap();
        if preview {
            b.preview(g);
            return 3;
        }
        return if b.save_calibration(g) { 4 } else { 18 };
    }
    if !right {
        return 16;
    }
    match command {
        0x5345_5256 if s.state() == State::Locked => {
            s.service(true);
            if s.state() == State::Servicing { 0 } else { 15 }
        }
        TEST | MEASURE
            if matches!(
                s.state(),
                State::Off | State::Uncalibrated | State::Temperature
            ) =>
        {
            temperature();
            if !s.temperature_ok(command == MEASURE) {
                return 21;
            }
            // Offset calibration with the optical rail down, right before
            // the readings that decide the start and, for MEASURE, the
            // calibration capture.
            if !s.refresh_offset() {
                return 15;
            }
            if s.sample(System).is_none_or(|v| !v.within((3211, 3333))) {
                return 13;
            }
            if s.sample(Usb).is_none_or(|v| !vbus_ok(v)) {
                return 14;
            }
            let started = if command == MEASURE {
                s.start_measurement()
            } else {
                s.start(true)
            };
            // With a fault the start got as far as its record, and the
            // supply changed around the first edge.
            match s.fault {
                _ if started => 0,
                Some(_) => 2,
                None => 15,
            }
        }
        TEST | MEASURE | 0x5345_5256 => 11,
        _ => 16,
    }
}
/// The cell, on battery also as the reading that permits light.
fn measure(s: &mut Supervisor<Board>) -> (Option<u16>, bool) {
    let kind = if s.supply().usb {
        Measurement::Periodic
    } else {
        Measurement::Light
    };
    // A supply edge during the reading leaves no reading at all.
    let Some(sample) = s.idle().and_then(|board| board.measure_cell(kind)) else {
        return (None, false);
    };
    let good = kind == Measurement::Light && light::cell(sample, None);
    (sample.mv.map(Reading::floor), good)
}

/// On battery only, as in the normal image, and never with the optical rail
/// up. Only after a reading of at least 1150 mV, taken just now with the
/// lamp dark. Returns the result code and the wanted pump cycles.
fn lamp_command(
    s: &mut Supervisor<Board>,
    right: bool,
    lamp: &Lamp,
    arg: u16,
) -> (u32, Option<u16>) {
    match arg {
        0 => return (8, None),
        1..=CYCLES => (),
        _ => return (16, None),
    }
    let supply = s.supply();
    if supply.transition
        || supply.usb
        || s.idle().is_none()
        || (right && s.sample(Sensor).is_none_or(|v| v.at_least(100)))
    {
        return (19, None);
    }
    if !lamp.lit() && !measure(s).1 {
        return (20, None);
    }
    (7, Some(arg))
}
/// Dark at once. The sequencer learns of it here, so that the rest of the
/// loop has nothing more to say about the lamp in word 9. True if it was lit
/// or about to be.
fn put_out(lamp: &mut Lamp, want: &mut Option<u16>) -> bool {
    light::cut();
    lamp.drive(0);
    want.take().is_some()
}
/// This reading of the system voltage permits the check of the keys. The
/// limit is that of USB on battery too, where a check may wait for the lamp.
fn enough(system: Option<Reading>) -> bool {
    system.is_some_and(|v| v.at_least(SYSTEM_USB_MIN_MV))
}
/// The supply still permits the check of the keys.
fn steady(s: &Supervisor<Board>) -> bool {
    let supply = s.supply();
    supply.usb && !supply.transition && !supply.low
}
/// A fault of the supply has ended the check, or come together with a
/// command. No command written up to now may start once the fault has passed,
/// not even one that waits for the lamp. The tester writes it again.
fn cancel(keys: &mut Check, running: bool, taken: u32) {
    keys.stop(&mut Matrix);
    let command = match OMNIS_BENCH[0].swap(0, AcqRel) {
        0 => taken,
        later => later,
    };
    let code = match command {
        _ if running => 23,
        0 => return,
        KEYS => 23,
        _ if command >> 16 == LIGHT => 19,
        _ => 10,
    };
    OMNIS_BENCH[9].store(code, Release)
}
fn publish(keys: Found) {
    let words = [keys.raw, keys.stable, keys.seen, keys.scans];
    for (word, v) in OMNIS_BENCH[27..].iter().zip(words) {
        word.store(v, Release)
    }
}
pub async fn run(
    board: Board,
    right: bool,
    mut watchdog: embassy_nrf::wdt::WatchdogHandle,
    mut lamp: Lamp,
) {
    let mut s = Supervisor::new(board);
    let mut keys = Check::new(side(right));
    let mut want = None;
    let out = |i: usize, v: u32| OMNIS_BENCH[i].store(v, Release);
    let mut discharge = None;
    let mut peak = 0;
    let mut baseline = temperature();
    let mut last = now().wrapping_sub(100_000);
    let mut warned = false;
    let mut usb = s.supply().usb;
    loop {
        // This pass has ended a test with result 2.
        let mut failed = false;
        let mut command = OMNIS_BENCH[0].swap(0, AcqRel);
        let running = keys.on();
        if command != 0 {
            // Any command ends the check, so nothing else ever runs with a
            // column high.
            keys.stop(&mut Matrix)
        }
        let supply = s.supply();
        let active = matches!(
            s.state(),
            State::Regulating | State::Rising | State::Settling | State::Calibrating
        );
        if supply.low {
            // The hardware has cut the optics and the lamp. Latch it for
            // word 10, so that a slow sweep of the supply shows the point.
            warned = true;
        }
        // This image sees no transition when USB comes to the right. Its
        // event is dealt with here and must not stay latched.
        let changed = supply.transition || supply.low || supply.usb != usb;
        usb = supply.usb;
        // Any supply change darkens the lamp at once. It then waits for a
        // new reading on battery. The result of a command dropped below
        // replaces this one.
        if changed && put_out(&mut lamp, &mut want) {
            out(9, 20)
        }
        if changed || !supply.usb {
            keys.stop(&mut Matrix);
            s.stop();
            clear_edges();
            if supply.low {
                pof_clear()
            }
            if active {
                // The change ends a test. That result says more than one
                // of a command, and the end of this pass drops what is in
                // the mailbox.
                command = 0;
                failed = true;
                discharge = Some(now());
                out(9, 2)
            } else if changed || running {
                // Only now, so that a command written before the latches
                // were clear is dropped too.
                cancel(&mut keys, running, core::mem::take(&mut command))
            }
        }
        if command >> 16 == LIGHT {
            let (code, next) = lamp_command(&mut s, right, &lamp, command as u16);
            want = next;
            out(9, code)
        } else if command != 0 {
            // Every other command runs with the lamp dark for 350 ms, as the
            // optics need. Until then it stays in the mailbox, and the loop
            // goes on feeding the watchdog.
            if want.is_some() || lamp.lit() {
                put_out(&mut lamp, &mut want);
            }
            if light::dark_for().is_none_or(|d| d.us < OPTICAL_AFTER_LIGHT_US) {
                let _ = OMNIS_BENCH[0].compare_exchange(0, command, AcqRel, Acquire);
            } else {
                let code = accept(&mut s, right, command);
                if matches!(command, TEST | MEASURE) && code == 0 {
                    out(15, u32::from(u16::MAX));
                    out(25, u32::from(u16::MAX));
                    peak = 0;
                    out(7, 0);
                    out(8, u32::MAX)
                }
                if command == KEYS && code == 22 {
                    publish(keys.start(&mut Matrix))
                }
                failed = code == 2;
                out(9, code)
            }
        }
        if s.state() == State::Servicing {
            s.advance();
        }
        let energized = matches!(
            s.state(),
            State::Regulating | State::Rising | State::Settling | State::Calibrating
        );
        if energized {
            let before = now();
            s.tick_bench();
            let mv = u32::from(s.last_sensor.map_or(u16::MAX, Reading::floor));
            peak = peak.max(mv);
            out(6, peak);
            out(5, mv);
            if s.state() == State::Locked {
                discharge = Some(before);
                out(15, s.idle().unwrap().nominal[3]);
                out(25, temperature() as u32);
                out(7, mv);
                let result = match s.fault {
                    Some(Fault::Simulated) => 1,
                    Some(Fault::MeasurementComplete) => 5,
                    _ => 2,
                };
                failed = result == 2;
                out(9, result);
            }
        }
        if right && discharge.is_some() && s.state() != State::Calibrating {
            let mv = s.sample(Sensor).map_or(u16::MAX, Reading::floor);
            out(5, u32::from(mv));
            if mv < 100 {
                out(8, now().wrapping_sub(discharge.take().unwrap()))
            }
        }
        // The cell is not read while the lamp is lit.
        if lamp.lit() {
            let floor = supply.threshold();
            if s.sample(System).is_none_or(|v| !v.at_least(floor)) {
                light::cut();
                want = None;
                out(9, 20);
            }
        }
        if !energized && now().wrapping_sub(last) >= 100_000 {
            last = now();
            let temp = temperature();
            out(24, temp as u32);
            // The optical rail is down here. A calibration that did not
            // finish, at boot, before TEST or MEASURE or here, runs again
            // every 100 ms until one does, at any temperature.
            let failed = s.idle().is_some_and(|b| !b.offset_ok());
            if (failed || recalibrate(baseline, temp)) && s.refresh_offset() {
                baseline = temp
            }
            let system = s.sample(System);
            out(2, u32::from(system.map_or(u16::MAX, Reading::floor)));
            // This reading counts for the check like the one before a scan,
            // also for one that is still in the mailbox. That one puts out
            // the lamp even though it is dropped.
            if !enough(system) && (keys.on() || OMNIS_BENCH[0].load(Acquire) == KEYS) {
                let running = keys.on();
                put_out(&mut lamp, &mut want);
                cancel(&mut keys, running, 0)
            }
            out(3, u32::from(s.sample(Usb).map_or(u16::MAX, Reading::floor)));
            let cell = if lamp.lit() { None } else { measure(&mut s).0 };
            out(4, u32::from(cell.unwrap_or(u16::MAX)));
            if right {
                out(
                    5,
                    u32::from(s.sample(Sensor).map_or(u16::MAX, Reading::floor)),
                )
            }
            if let Some(b) = s.idle() {
                for (i, &mv) in b.nominal.iter().take(3).enumerate() {
                    out(12 + i, mv)
                }
                out(
                    10,
                    u32::from(supply.usb) | u32::from(warned) << 1 | u32::from(b.stored()) << 2,
                );
            }
            OMNIS_BENCH[11].fetch_add(1, Release);
        }
        out(
            1,
            if !right {
                0
            } else {
                match s.state() {
                    State::Off | State::Uncalibrated | State::Temperature => 1,
                    State::Locked => 2,
                    State::Servicing => 3,
                    _ => 4,
                }
            },
        );
        // The same sequencer as the normal image: the wait after the last
        // turn-off, and the cap from the start of the pump.
        let step = lamp.drive(want.unwrap_or(0));
        if want.is_some() && !step.shown {
            want = None;
            out(
                9,
                if step.capped {
                    8
                } else if !s.supply().usb {
                    20
                } else {
                    19
                },
            )
        }
        if keys.on() {
            // As for the lamp, the system voltage is read before each scan.
            let system = enough(s.sample(System));
            match keys.scan(&mut Matrix, || system && steady(&s)) {
                Some(found) => publish(found),
                None => cancel(&mut keys, true, 0),
            }
        }
        if failed {
            // Whatever ended the test, with or without a latch: no command
            // written up to now may lift the lock or start anything. The
            // tester writes it again after seeing the result.
            out(9, 2);
            OMNIS_BENCH[0].store(0, Release)
        }
        light::guard(want.is_some());
        light::optics(s.powered());
        light::watch();
        watchdog.pet();
        // Keep checking supply edges between the supervisor's 10 ms
        // calibration samples. No other task samples AIN1 during the hold.
        if !energized {
            Timer::after_micros(if discharge.is_some() { 800 } else { 1000 }).await
        }
    }
}
