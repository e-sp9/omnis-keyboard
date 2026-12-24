//! Passive TX capture. The controller owns RADIO and PPI 17..31. Use
//! only event addresses as PPI inputs, never read, acknowledge, configure
//! or trigger RADIO. No radio interrupt or CLOCK_POWER handler is shared.
//!
//! Every normal image takes its M_load here for the battery monitor, with
//! or without `status-light-qualified`. The lamp of a qualified image uses
//! the same capture for its own readings. The power task holds the board,
//! and with it the only SAADC token, through the whole capture, so no
//! other conversion can start. The PPI channels are enabled only while a
//! capture waits for a packet. Every way out disables them and stops the
//! SAADC before the board is handed back.
use crate::{
    board::{self, Board},
    light,
};
use core::sync::atomic::{AtomicI16, Ordering, compiler_fence};
use embassy_nrf::{
    Peri,
    pac::{PPI, RADIO, SAADC, TIMER4, saadc::vals::*},
    peripherals::*,
};
use embassy_time::Instant;
use omnis_core::{
    light::{Measurement, Sample, tx_window},
    pins::{ADC_EN, VBAT_AIN},
    power::Reading,
    supervisor::Port,
};

pub type Capture = (
    Peri<'static, TIMER4>,
    Peri<'static, PPI_GROUP0>,
    Peri<'static, PPI_GROUP1>,
    Peri<'static, PPI_CH0>,
    Peri<'static, PPI_CH1>,
    Peri<'static, PPI_CH2>,
    Peri<'static, PPI_CH3>,
    Peri<'static, PPI_CH4>,
    Peri<'static, PPI_CH5>,
);

/// ADC_EN settling before the first burst, at least 1 ms.
pub const SETTLE_US: u64 = 1_050;
/// Longest wait between two looks at the supply. A supply edge or a stop
/// request also wakes the power task, which looks at once.
const POLL_US: u64 = 250;

fn micros() -> u64 {
    Instant::now().as_micros()
}

// The first TXREADY triggers one 8x burst and switches the PPI groups.
// Stop tracing on DISABLED so that no RX or later TX can fill in a
// missing ADDRESS or END. Capture ADC END independently: the burst
// might outlast a short packet, in which case it is rejected.
fn arm() -> u64 {
    let t = TIMER4;
    t.bitmode().write(|w| w.0 = 3);
    t.prescaler().write(|w| w.0 = 4);
    t.tasks_clear().write_value(1);
    for i in 0..4 {
        t.cc(i).write_value(u32::MAX)
    }
    let route = |i, event, task, fork| {
        PPI.ch(i).eep().write_value(event);
        PPI.ch(i).tep().write_value(task);
        PPI.fork(i).tep().write_value(fork)
    };
    let tx = RADIO.events_txready().as_ptr() as u32;
    let capture = |i| t.tasks_capture(i).as_ptr() as u32;
    route(0, tx, SAADC.tasks_sample().as_ptr() as u32, capture(0));
    route(
        1,
        tx,
        PPI.tasks_chg(0).dis().as_ptr() as u32,
        PPI.tasks_chg(1).en().as_ptr() as u32,
    );
    route(2, RADIO.events_address().as_ptr() as u32, capture(1), 0);
    route(3, RADIO.events_end().as_ptr() as u32, capture(2), 0);
    route(
        4,
        RADIO.events_disabled().as_ptr() as u32,
        PPI.tasks_chg(1).dis().as_ptr() as u32,
        0,
    );
    route(5, SAADC.events_end().as_ptr() as u32, capture(3), 0);
    PPI.chg(0).write(|w| w.0 = 0b000011);
    PPI.chg(1).write(|w| w.0 = 0b011100);
    cortex_m::interrupt::free(|_| {
        let epoch = micros();
        t.tasks_start().write_value(1);
        PPI.chenset().write(|w| w.0 = 0b100011);
        epoch
    })
}
fn disarm() {
    // Quiesce the trigger before removing the group it can enable.
    PPI.chenclr().write(|w| w.0 = 3);
    cortex_m::asm::dsb();
    PPI.chenclr().write(|w| w.0 = 63);
    TIMER4.tasks_stop().write_value(1);
    cortex_m::asm::dsb();
}

/// One armed burst: the reading and its start and end, or `None` when the
/// first packet after arming was too short, came too late or `live` failed.
/// `Err` when the SAADC did not start.
async fn attempt(
    board: &Board,
    limit: u64,
    live: &impl Fn(&Board) -> bool,
) -> Result<Option<(Reading, u64, u64)>, ()> {
    static RAW: AtomicI16 = AtomicI16::new(0);
    let a = SAADC;
    a.oversample()
        .write(|w| w.set_oversample(Oversample::Over8x));
    a.ch(0)
        .pselp()
        .write(|w| w.set_pselp(Psel::from_bits(VBAT_AIN + 1)));
    a.ch(0).config().write(|w| {
        w.set_gain(Gain::Gain1);
        w.set_tacq(Tacq::_10us);
        w.set_burst(true)
    });
    a.result().ptr().write_value(RAW.as_ptr() as u32);
    a.result().maxcnt().write(|w| w.0 = 1);
    a.events_started().write_value(0);
    a.events_end().write_value(0);
    a.events_stopped().write_value(0);
    compiler_fence(Ordering::SeqCst);
    a.tasks_start().write_value(1);
    let mut out = Ok(None);
    if !board::until(30, || a.events_started().read() != 0) {
        out = Err(())
    } else {
        let epoch = arm();
        while TIMER4.cc(2).read() == u32::MAX && micros() < limit && live(board) {
            crate::power::nap(POLL_US).await
        }
        disarm();
        let [ready, address, end, adc_end] = core::array::from_fn(|i| TIMER4.cc(i).read());
        let now = micros();
        if tx_window(ready, address, end, adc_end)
            && a.events_end().read() != 0
            && a.result().amount().read().0 == 1
            && epoch + u64::from(adc_end) <= now
            && now <= limit
            && live(board)
        {
            compiler_fence(Ordering::SeqCst);
            out = Ok(board
                .battery_mv(RAW.load(Ordering::Acquire))
                .map(|mv| (mv, epoch + u64::from(ready), epoch + u64::from(adc_end))));
        }
    }
    board::stop_adc();
    a.oversample().write(|w| w.0 = 0);
    a.ch(0).config().write(|w| w.set_burst(false));
    out
}

/// M_load: the cell during a packet, from one TXREADY-triggered burst of
/// eight 10 µs acquisitions that ends before the packet does. Tries packet
/// after packet until one qualifies or `limit` passes. Only on battery,
/// and only while the session, the supply generation and `keep` all hold:
/// a supply edge or a stop request ends it at once. `mv` is `None` when no
/// packet qualified.
pub async fn capture(
    board: &mut Board,
    _: &mut Capture,
    limit: u64,
    keep: impl Fn() -> bool,
) -> Sample {
    let supply_gen = light::generation();
    let session = board.supply();
    let start = micros();
    let mut sample = Sample {
        supply_gen,
        kind: Measurement::Tx,
        mv: None,
        sampled_start_us: start,
        sampled_end_us: start,
    };
    let live = |b: &Board| {
        Measurement::Tx.allows_adc_en(session) && b.steady(session, supply_gen) && keep()
    };
    light::guard(true);
    if !live(board) {
        light::guard(false);
        return sample;
    }
    board::set(ADC_EN, true);
    let settled = micros() + SETTLE_US;
    while micros() < settled && live(board) {
        crate::power::nap(settled.saturating_sub(micros())).await
    }
    while micros() < limit && live(board) {
        match attempt(board, limit, &live).await {
            Ok(Some((mv, from, to))) => {
                sample.mv = Some(mv);
                sample.sampled_start_us = from;
                sample.sampled_end_us = to;
                break;
            }
            Ok(None) => (),
            Err(()) => break,
        }
    }
    board::set(ADC_EN, false);
    light::guard(false);
    if sample.mv.is_none() {
        sample.sampled_end_us = micros()
    }
    // A wake taken while waiting belongs to the power task.
    crate::power::notify();
    sample
}

/// The lamp's reading for `need`, on battery with the optics idle.
#[cfg(feature = "status-light-qualified")]
pub async fn measure(board: &mut Board, tx: &mut Capture, need: light::Need) -> Sample {
    let start = micros();
    let limit = match need {
        light::Need::Cue(_) => start + 120_000,
        light::Need::Check(due) => due + omnis_core::light::START_WAIT_US,
    };
    capture(board, tx, limit, || {
        light::need() == Some(need)
            && !(board::RIGHT.load(Ordering::Acquire) && board::ACTIVITY.load(Ordering::Acquire))
    })
    .await
}
