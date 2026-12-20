//! Passive TX capture. The controller owns RADIO and PPI 17..31. Use
//! only event addresses as PPI inputs, never read, acknowledge, configure
//! or trigger RADIO. No radio interrupt or CLOCK_POWER handler is shared.
use embassy_nrf::{Peri, peripherals::*};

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

#[cfg(feature = "status-light-qualified")]
pub use enabled::measure;

#[cfg(feature = "status-light-qualified")]
mod enabled {
    use super::Capture;
    use crate::{
        board::{self, Board},
        light::{self, Need},
    };
    use core::sync::atomic::{AtomicI16, Ordering, compiler_fence};
    use embassy_nrf::pac::{PPI, RADIO, SAADC, TIMER4, saadc::vals::*};
    use embassy_time::{Instant, Timer};
    use omnis_core::{
        light::{Measurement, Sample, tx_window},
        pins::{ADC_EN, VBAT_AIN},
        supervisor::Port,
    };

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
            let epoch = Instant::now().as_micros();
            t.tasks_start().write_value(1);
            PPI.chenset().write(|w| w.0 = 0b100011);
            epoch
        })
    }

    /// The safety executor retains the exclusive board while idle on battery.
    /// No queued jobs or optical operations. Yield to the radio and thread,
    /// checking for higher priority work at least once per normal poll.
    pub async fn measure(board: &mut Board, _: &mut Capture, need: Need) -> Sample {
        static RAW: AtomicI16 = AtomicI16::new(0);
        let supply_gen = light::generation();
        let start = Instant::now().as_micros();
        let limit = match need {
            Need::Cue(_) => start + 120_000,
            Need::Check(due) => due + omnis_core::light::START_WAIT_US,
        };
        light::guard(true);
        board::set(ADC_EN, true);
        Timer::after_micros(1_050).await;
        let a = SAADC;
        a.ch(0)
            .pselp()
            .write(|w| w.set_pselp(Psel::from_bits(VBAT_AIN + 1)));
        a.ch(0).config().write(|w| {
            w.set_gain(Gain::Gain1);
            w.set_tacq(Tacq::_10us);
            w.set_burst(true)
        });
        a.oversample()
            .write(|w| w.set_oversample(Oversample::Over8x));
        a.result().ptr().write_value(RAW.as_ptr() as u32);
        a.result().maxcnt().write(|w| w.0 = 1);
        a.events_started().write_value(0);
        a.events_end().write_value(0);
        a.events_stopped().write_value(0);
        compiler_fence(Ordering::SeqCst);
        a.tasks_start().write_value(1);
        let mut sample = Sample {
            supply_gen,
            kind: Measurement::Tx,
            mv: None,
            sampled_start_us: start,
            sampled_end_us: start,
        };
        if board::until(30, || a.events_started().read() != 0) {
            let epoch = arm();
            while TIMER4.cc(2).read() == u32::MAX
                && Instant::now().as_micros() < limit
                && light::generation() == supply_gen
                && light::need() == Some(need)
                && !board::STOP.load(Ordering::Acquire)
                && !(board::RIGHT.load(Ordering::Acquire)
                    && board::ACTIVITY.load(Ordering::Acquire))
                && !board.supply().usb
                && board.supply().usable()
            {
                Timer::after_micros(500).await;
            }
            // Quiesce the trigger before removing the group it can enable.
            PPI.chenclr().write(|w| w.0 = 3);
            cortex_m::asm::dsb();
            PPI.chenclr().write(|w| w.0 = 63);
            TIMER4.tasks_stop().write_value(1);
            cortex_m::asm::dsb();
            let [ready, address, end, adc_end] = core::array::from_fn(|i| TIMER4.cc(i).read());
            let now = Instant::now().as_micros();
            if tx_window(ready, address, end, adc_end)
                && a.events_end().read() != 0
                && a.result().amount().read().0 == 1
                && epoch + u64::from(adc_end) <= now
                && now <= limit
            {
                sample.sampled_start_us = epoch + u64::from(ready);
                sample.sampled_end_us = epoch + u64::from(adc_end);
                compiler_fence(Ordering::SeqCst);
                sample.mv = board.battery_mv(RAW.load(Ordering::Acquire));
            }
        }
        board::stop_adc();
        a.oversample().write(|w| w.0 = 0);
        a.ch(0).config().write(|w| w.set_burst(false));
        board::set(ADC_EN, false);
        light::guard(false);
        if sample.mv.is_none() {
            sample.sampled_end_us = Instant::now().as_micros()
        }
        sample
    }
}
