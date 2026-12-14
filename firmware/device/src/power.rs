use crate::{board::*, settings::REQUEST};
use core::sync::atomic::{AtomicBool, Ordering::*};
use embassy_nrf::{interrupt, pac::USBD, usb::vbus_detect::SoftwareVbusDetect};
use embassy_time::Timer;
use omnis_core::{
    power::{Battery, Channel, Source, Suspend},
    sensor::Rotation,
    supervisor::{State, Supervisor},
};
use rmk::{
    event::*,
    types::battery::{BatteryStatus, ChargeState},
};

static DISCARD: AtomicBool = AtomicBool::new(false);
pub struct UsbIrq;
impl interrupt::typelevel::Handler<interrupt::typelevel::USBD> for UsbIrq {
    unsafe fn on_interrupt() {
        let cause = USBD.eventcause().read();
        if cause.suspend() {
            DISCARD.store(true, Release);
            SLEEP.store(true, Release);
            // Keep SUSPEND pending for Embassy. Discard RESUME and old SOF
            // before its driver can consume either as fresh evidence.
            USBD.eventcause().write(|w| w.set_resume(true));
            USBD.events_sof().write_value(0);
            cortex_m::asm::dsb()
        } else if cause.resume() && !DISCARD.load(Acquire) {
            SLEEP.store(false, Release)
        }
    }
}

fn bus_power(state: &mut Suspend) {
    cortex_m::interrupt::free(|_| {
        let c = USBD.eventcause().read();
        let sof = USBD.events_sof().read() != 0;
        if DISCARD.load(Acquire) {
            state.observe(true, c.resume(), sof);
            USBD.events_sof().write_value(0);
            USBD.eventcause().write(|w| w.set_resume(true));
            cortex_m::asm::dsb();
            let c = USBD.eventcause().read();
            if !state.observe(c.suspend(), c.resume(), USBD.events_sof().read() != 0) {
                DISCARD.store(false, Release)
            }
        } else if state.asleep {
            state.observe(c.suspend(), !SLEEP.load(Acquire) || c.resume(), sof);
            SLEEP.store(state.asleep, Release)
        }
    })
}
fn point(x: i16, y: i16) {
    let axis = |axis, value| AxisEvent {
        typ: AxisValType::Rel,
        axis,
        value,
    };
    if x != 0 || y != 0 {
        publish_event(PointingEvent {
            device_id: 0,
            axes: [axis(Axis::X, x), axis(Axis::Y, y), axis(Axis::Z, 0)],
        })
    }
}

pub async fn run(
    board: Board,
    right: bool,
    vbus: &SoftwareVbusDetect,
    mut watchdog: embassy_nrf::wdt::WatchdogHandle,
) {
    let mut s = Supervisor::new(board);
    let mut battery = Battery::default();
    let mut split_sleep = right.then(SleepStateEvent::subscriber);
    let mut advertising_paused = false;
    let mut rotation = Rotation::default();
    let mut sleep = Suspend::default();
    let mut usb = false;
    let mut tested = false;
    let mut retest = false;
    let mut connected = false;
    let mut pending = None;
    let mut next_battery = now();
    let mut last_io = now();
    let mut last_bus = now();
    let mut last_state = None;
    loop {
        bus_power(&mut sleep);
        if take_battery_warning() {
            s.stop()
        }
        if let Some(sub) = &mut split_sleep {
            while let Some(e) = sub.try_next_message_pure() {
                advertising_paused = e.0
            }
        }
        let supply = s.supply();
        if supply.transition || usb != supply.usb {
            s.stop();
            clear_edges();
            vbus.detected(false);
            usb = supply.usb;
            connected = false;
            tested = false;
            retest = false;
            arm_deadline(false);
            MISSED.store(false, Release);
            s.source = Source::Unknown;
            s.monitor(None);
            if !usb {
                sleep = Suspend::default();
                SLEEP.store(false, Release);
                DISCARD.store(false, Release)
            }
            // USB power is advertised to the stack only on the host half.
            if usb && !right {
                vbus.detected(true)
            }
            last_io = now();
        }
        if usb && !tested && s.idle().is_some() && !supply.suspended && (right || supply.ready) {
            let src = s.test_source();
            tested = true;
            if !right
                && src != Source::Unknown
                && (!retest || src == Source::Bounded)
                && s.supply().ready
            {
                arm_deadline(true);
                vbus.ready();
                connected = true;
            } else if !right {
                vbus.detected(false)
            }
            last_bus = now();
        }
        if usb && (now().wrapping_sub(last_bus) >= 3500 || MISSED.load(Acquire)) {
            let value = s.sample(Channel::Usb);
            let late = MISSED.swap(false, AcqRel)
                || !omnis_core::power::timely(now().wrapping_sub(last_bus).saturating_sub(5000));
            if late || value.is_none_or(|v| !s.source.keep(v)) {
                if connected {
                    USBD.usbpullup().write(|w| w.set_connect(false));
                    vbus.detected(false);
                    connected = false;
                    if !late
                        && !retest
                        && s.source == Source::Regulated
                        && value.is_some_and(|v| (4626..4786).contains(&v))
                    {
                        retest = true;
                        tested = false;
                        // Give the USB driver a poll to observe PowerRemoved.
                        Timer::after_millis(3).await;
                        if s.supply().usb {
                            vbus.detected(true)
                        }
                    }
                }
                arm_deadline(false);
                s.source = Source::Unknown;
            } else if connected {
                arm_deadline(true)
            }
            s.monitor(if late { None } else { value });
            last_bus = now();
        }
        if pending.is_none() {
            pending = REQUEST.try_take()
        }
        if usb {
            LAST_INPUT.store(now(), Release);
        }
        if !usb && now().wrapping_sub(LAST_INPUT.load(Acquire)) >= 1_800_000_000 {
            STOP.store(true, Release)
        }
        if pending.is_some() || STOP.load(Acquire) {
            s.stop()
        }
        if STOP.load(Acquire)
            && !usb
            && !KEYS_DOWN.load(Acquire)
            && s.idle().is_some()
            && pending.is_none()
        {
            system_off(right)
        }
        if UNLOCK.swap(false, AcqRel) && right && s.supply().usb && s.idle().is_some() {
            STOP.store(false, Release);
            if s.state() == State::Locked {
                s.service(true)
            }
            last_io = now();
        }
        if s.state() == State::Servicing {
            s.advance();
            last_io = now()
        }
        if let Some(req) = pending.as_ref() {
            if let Some(b) = s.idle()
                && req.execute(b)
            {
                pending = None
            }
            last_io = now()
        } else if right
            && s.state() == State::Off
            && !STOP.load(Acquire)
            && now().wrapping_sub(last_io) > 2_000_000
            && (!usb || tested)
        {
            s.start(false);
            last_io = now()
        }
        if let Some(d) = s.tick(MOTION.swap(false, AcqRel)) {
            if d.x != 0 || d.y != 0 {
                LAST_INPUT.store(now(), Release);
                if advertising_paused {
                    // RMK awaits a key after the split advertising timeout.
                    // Use an unpopulated position for a wake-only release.
                    publish_event(KeyboardEvent::key(3, 0, false));
                    advertising_paused = false;
                }
            }
            let d = rotation.apply(d);
            point(d.x, d.y)
        }

        if last_state != Some(s.state()) {
            last_state = Some(s.state());
            if right {
                defmt::info!("optics state {}", s.state() as u8)
            }
        }
        if now().wrapping_sub(next_battery) < 0x8000_0000 && !supply.suspended {
            let level = s.battery().and_then(|v| battery.update(v, usb));
            let status = match level {
                Some(v) => BatteryStatus::Available {
                    charge_state: ChargeState::Discharging,
                    level: Some(v),
                },
                _ => BatteryStatus::Unavailable,
            };
            publish_event(BatteryStatusEvent(status));
            if level == Some(0) && !s.supply().usb {
                s.stop();
                Timer::after_millis(30).await;
                if !s.supply().usb {
                    system_off(right)
                }
            }
            next_battery = now().wrapping_add(60_000_000);
        }
        watchdog.pet();
        Timer::after_micros(if usb { 350 } else { 900 }).await
    }
}
