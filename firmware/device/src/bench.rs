//! SWD mailbox. No USB enumeration, radio or automatic test pulse.
use crate::board::{Board, clear_edges, now};
use core::sync::atomic::{AtomicU32, Ordering::*};
use embassy_time::Timer;
use omnis_core::{
    power::Channel::*,
    sensor::Fault,
    supervisor::{State, Supervisor},
};

// Single-command protocol: command, status, system, USB, battery, optical,
// peak, settled, elapsed-to-discharge, fault, flags, sequence.
#[unsafe(no_mangle)]
pub static OMNIS_BENCH: [AtomicU32; 12] = [const { AtomicU32::new(0) }; 12];
pub async fn run(board: Board, right: bool, mut watchdog: embassy_nrf::wdt::WatchdogHandle) {
    let mut s = Supervisor::new(board);
    let out = |i: usize, v: u32| OMNIS_BENCH[i].store(v, Release);
    let mut discharge = None;
    let mut peak = 0;
    let mut last = now().wrapping_sub(100_000);
    loop {
        let command = OMNIS_BENCH[0].swap(0, AcqRel);
        let supply = s.supply();
        if supply.transition || !supply.usb {
            s.stop();
            clear_edges()
        }
        if right && supply.usb && !supply.transition {
            match command {
                0x5345_5256
                    if s.state() == State::Locked && s.sample(Sensor).is_some_and(|v| v < 100) =>
                {
                    s.service(true)
                }
                0x5445_5354
                    if s.state() == State::Off
                        && s.sample(System).is_some_and(|v| (3211..=3333).contains(&v))
                        && s.sample(Usb).is_some_and(|v| (4626..=5214).contains(&v)) =>
                {
                    peak = 0;
                    out(7, 0);
                    out(8, u32::MAX);
                    out(9, 0);
                    s.start(true);
                }
                _ => (),
            }
        }
        if s.state() == State::Servicing {
            s.advance()
        }
        let energized = matches!(s.state(), State::Rising | State::Settling);
        if energized {
            let before = now();
            s.tick(false);
            let mv = u32::from(s.last_sensor.unwrap_or(u16::MAX));
            peak = peak.max(mv);
            out(6, peak);
            out(5, mv);
            if s.state() == State::Locked {
                discharge = Some(before);
                out(7, mv);
                out(
                    9,
                    if s.fault == Some(Fault::Simulated) {
                        1
                    } else {
                        2
                    },
                );
            }
        }
        if right && discharge.is_some() {
            let mv = s.sample(Sensor).unwrap_or(u16::MAX);
            out(5, u32::from(mv));
            if mv < 100 {
                out(8, now().wrapping_sub(discharge.take().unwrap()))
            }
        }
        if !energized && now().wrapping_sub(last) >= 100_000 {
            last = now();
            out(2, u32::from(s.sample(System).unwrap_or(u16::MAX)));
            out(3, u32::from(s.sample(Usb).unwrap_or(u16::MAX)));
            out(4, u32::from(s.battery().unwrap_or(u16::MAX)));
            if right {
                out(5, u32::from(s.sample(Sensor).unwrap_or(u16::MAX)))
            }
            out(10, u32::from(supply.usb) | u32::from(supply.pf_high) << 1);
            OMNIS_BENCH[11].fetch_add(1, Release);
        }
        out(
            1,
            if !right {
                0
            } else {
                match s.state() {
                    State::Off => 1,
                    State::Locked => 2,
                    State::Servicing => 3,
                    _ => 4,
                }
            },
        );
        watchdog.pet();
        Timer::after_micros(if energized || discharge.is_some() {
            800
        } else {
            1000
        })
        .await
    }
}
