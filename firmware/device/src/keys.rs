use crate::{
    board::*,
    light::Note,
    studio::{self, Bond},
};
use core::{
    cell::RefCell,
    future::poll_fn,
    pin::Pin,
    sync::atomic::Ordering,
    task::{Context, Poll},
};
use embassy_futures::join::join3;
use embassy_futures::select::{Either, Either4, select, select4};
use embassy_sync::{
    blocking_mutex::{Mutex, raw::ThreadModeRawMutex},
    channel::Channel,
    pubsub::WaitResult,
};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use omnis_core::{
    input::{
        Dial, EDGES, Edge, PREVIOUS, PROFILE, SELECT, SERVICE, SHUTDOWN, ServiceKeys, TRANSPORT,
    },
    light::Key,
    link::{DEVICE, Health},
    matrix::{self, Debounce},
    pins::*,
    scroll::{Controls, Input, Outputs, Report},
};
use rmk::{
    KeymapData,
    channel::{BLE_REPORT_CHANNEL, USB_REPORT_CHANNEL},
    core_traits::Runnable,
    event::*,
    hid,
    keyboard::Keyboard,
    keymap::KeyMap,
    types::{
        action::{Action, KeyAction},
        connection::ConnectionType,
        constants::NUM_BLE_PROFILE,
        keycode::{HidKeyCode, KeyCode},
    },
};
use usbd_hid::descriptor::MouseReport;

/// Makes RMK forget the pairing of the profile in use. No key does this.
const FORGET: u8 = PREVIOUS + 1;
/// The split peripheral emits physical row/column coordinates. Rows 0..3
/// are inert in RMK; the shared layout resolves both hands into rows 4..19.
/// This keeps combos, tap-hold and the settings of Studio in one place on the
/// central. RMK has one key for each code, and that never changes.
pub fn actions() -> KeymapData<20, 16, 1, 0> {
    const PROFILES: u8 = NUM_BLE_PROFILE as u8;
    let mut map = [[KeyAction::No; 16]; 20];
    for code in 1..=FORGET {
        let action = match code {
            SELECT..PREVIOUS => Action::User(code - SELECT),
            PROFILE => Action::User(PROFILES),
            PREVIOUS => Action::User(PROFILES + 1),
            FORGET => Action::User(PROFILES + 2),
            TRANSPORT => Action::User(PROFILES + 3),
            _ => Action::Key(KeyCode::Hid(HidKeyCode::from(code))),
        };
        map[4 + usize::from(code / 16)][usize::from(code % 16)] = KeyAction::Single(action);
    }
    KeymapData::new([map])
}
/// Each input with the number of the output at the time it was read.
static INPUT: Channel<ThreadModeRawMutex, (Input, u32), 64> = Channel::new();
/// The device id of an event that only tells RMK to advertise again. The ball
/// has 0, and 255 stands for all devices.
const CALL: u8 = 254;
fn millis() -> u32 {
    Instant::now().as_millis() as u32
}
type Statuses = <ConnectionStatusChangeEvent as SubscribableEvent>::Subscriber;
type Tracked = Option<(Statuses, Outputs<ConnectionType>)>;
static OUTPUT: Mutex<ThreadModeRawMutex, RefCell<Tracked>> = Mutex::new(RefCell::new(None));
/// The output RMK sends to, and its number. RMK publishes a change in the same
/// step that makes it, and whoever asks reads what is published first. So the
/// answer is true at this instant, whichever task has run since the change.
/// All of them share one subscriber: RMK 0.9.0 has three, and `power::bridge`
/// and the split link hold the others.
fn output(mut waiting: Option<&mut Context>) -> (Option<ConnectionType>, u32) {
    OUTPUT.lock(|tracked| {
        let mut tracked = tracked.borrow_mut();
        let (statuses, outputs) = tracked.get_or_insert_with(|| {
            let statuses = ConnectionStatusChangeEvent::subscriber();
            (statuses, Outputs::default())
        });
        loop {
            let next = match &mut waiting {
                Some(cx) => Pin::new(&mut statuses.next_message()).poll(cx),
                None => statuses
                    .try_next_message()
                    .map_or(Poll::Pending, Poll::Ready),
            };
            match next {
                Poll::Ready(WaitResult::Message(e)) => outputs.see(e.0.decide_active()),
                Poll::Ready(WaitResult::Lagged(_)) => outputs.missed(),
                Poll::Pending => return outputs.current(),
            }
        }
    })
}
/// The number of the output, once it is another than this.
async fn output_after(number: u32) -> u32 {
    poll_fn(|cx| match output(Some(cx)).1 {
        n if n == number => Poll::Pending,
        n => Poll::Ready(n),
    })
    .await
}

async fn incoming() {
    let mut keys = KeyboardEvent::subscriber();
    let mut points = PointingEvent::subscriber();
    let mut link = PeripheralConnectedEvent::subscriber();
    // RMK's events do not say when they were made. This is the output from when
    // none was left, so one that shares its moment with a change is old.
    let mut from = output(None).1;
    loop {
        let (key, point, peer) = (keys.next_event(), points.next_event(), link.next_event());
        // The change comes last: only with all events read is `from` out of date.
        match select4(key, point, peer, output_after(from)).await {
            Either4::First(e) => {
                if let KeyboardEventPos::Key(p) = e.pos
                    && let Some(k) = position(true, p.row, p.col)
                {
                    LAST_INPUT.store(now(), Ordering::Release);
                    INPUT.send((Input::Key(k, e.pressed), from)).await
                }
            }
            // From `resolve`, for RMK alone.
            Either4::Second(e) if e.device_id == CALL => (),
            Either4::Second(e) => {
                let (mut x, mut y, mut z) = (0, 0, 0);
                for a in e.axes {
                    match a.axis {
                        Axis::X => x = a.value,
                        Axis::Y => y = a.value,
                        Axis::Z => z = a.value,
                        _ => (),
                    }
                }
                if e.device_id == DEVICE {
                    // The right hand says how it is. That is no input.
                    studio::right_health(Health::decode([x, y, z]));
                    continue;
                }
                LAST_INPUT.store(now(), Ordering::Release);
                INPUT.send((Input::Sensor(x, y), from)).await
            }
            Either4::Third(e) => {
                studio::right_hand(e.connected);
                // The right hand's battery warning shows only while linked.
                crate::light::peer_linked(e.connected);
                if !e.connected {
                    INPUT.send((Input::Disconnected, from)).await
                }
            }
            Either4::Fourth(number) => from = number,
        }
    }
}
/// Once RMK has given up advertising, it waits for any event of a pointer and
/// drops it. Else only `incoming` sees this one. Without room for it, it must
/// not push the ball's out.
fn call_host() {
    if let Ok(events) = PointingEvent::publisher_async() {
        let axes = [Axis::X, Axis::Y, Axis::Z].map(|axis| AxisEvent {
            typ: AxisValType::Rel,
            axis,
            value: 0,
        });
        let device_id = CALL;
        let _ = events.try_publish(PointingEvent { device_id, axes });
    }
}
fn event(code: u8, down: bool) -> KeyboardEvent {
    KeyboardEvent::key(4 + code / 16, code % 16, down)
}
/// Do what Studio wants with a Bluetooth destination. RMK takes one step at a
/// time, each once it is through with the one before.
async fn arrange(keyboard: &mut Keyboard<'_>, bond: Bond) {
    call_host();
    let mut steps = rmk::heapless::Vec::<u8, 3>::new();
    let mut add = |code| steps.push(code).unwrap();
    match bond {
        Bond::Select(i) => add(SELECT + i),
        // RMK can only forget the one in use.
        Bond::Clear(i, back) => {
            back.inspect(|_| add(SELECT + i));
            add(FORGET);
            back.inspect(|back| add(SELECT + back));
        }
    }
    for code in steps {
        // The release alone does it.
        keyboard.process_inner(event(code, false)).await
    }
    if let Bond::Clear(i, _) = bond {
        studio::cleared(i)
    }
}
/// Put a report into RMK's queue for this output, which has to have room.
/// RMK's `PointingProcessor` would do the same, but the buttons it adds are
/// those of the keymap. They outlive an output, and only `Keyboard` can set
/// them, so a button of the old host could go to the new one.
fn send(output: ConnectionType, buttons: u8, report: Report) {
    let report = hid::Report::MouseReport(MouseReport {
        buttons,
        x: report.x,
        y: report.y,
        wheel: report.wheel,
        pan: report.pan,
    });
    let _ = match output {
        ConnectionType::Usb => USB_REPORT_CHANNEL.try_send(report),
        ConnectionType::Ble => BLE_REPORT_CHANNEL.try_send(report),
    };
}
/// Everything flows one way: the hands, `INPUT`, RMK's keyboard, the reports.
/// The keys that come out of `controls` therefore never go back into the queue
/// of `KeyboardEvent`. `incoming` empties that one, so while it waits for room
/// in `INPUT`, and `INPUT` for this task, nothing may wait for it here. A slow
/// host then holds up the hands, and all goes on when it reads again.
async fn resolve<'a>(keymap: &'a KeyMap<'a>) {
    let mut controls = Controls::default();
    controls.configure(&studio::config(), millis());
    // The keys can choose the system, too.
    let mut os = controls.config().os();
    loop {
        let (active, number) = output(None);
        // RMK's keyboard, a new one for each output. RMK 0.9.0 only empties
        // the queue of the old one. The keys, modifiers and buttons that
        // `Keyboard` holds stay, and go out with the next one. Its fields are
        // private, and to release them one after the other would type what is
        // left each time. A new one holds nothing, so it needs no releases.
        let mut keyboard = Keyboard::new(keymap);
        controls.output(number, millis(), &mut |_| ());
        // The mouse buttons that this output may have been told of, and when
        // one was last let go of.
        let mut buttons = 0;
        let mut released = None;
        // Until the output changes. That is looked for before each input and
        // each key, so what is for one host does not get to the next.
        'output: loop {
            // By itself the keyboard only sees what `incoming` does, which
            // types nothing. But it has to read that, or the queue stays full.
            let next = select4(
                output_after(number),
                keyboard.run(),
                INPUT.receive(),
                studio::wanted(),
            );
            let next = match controls.wait(millis()) {
                Some(ms) => with_timeout(Duration::from_millis(ms.into()), next)
                    .await
                    .ok(),
                // Without a deadline no timer runs, so rest costs no wake-ups.
                None => Some(next.await),
            };
            let input = match next {
                Some(Either4::First(_)) => break,
                Some(Either4::Third(input)) => Some(input),
                Some(Either4::Fourth(None)) => {
                    controls.configure(&studio::config(), millis());
                    os = controls.config().os();
                    None
                }
                Some(Either4::Fourth(Some(bond))) => {
                    // If RMK does not get on with it, the keys go on without.
                    let done = arrange(&mut keyboard, bond);
                    let _ = with_timeout(Duration::from_secs(5), done).await;
                    None
                }
                None => None,
            };
            let now = millis();
            // Both `input` and `tick` make some.
            let mut edges = rmk::heapless::Vec::<Edge, { 2 * EDGES }>::new();
            let mut emit = |e| edges.push(e).unwrap();
            if let Some((input, from)) = input {
                if input.calls_host() {
                    call_host()
                }
                controls.input(input, from, now, &mut emit)
            }
            if scanning_paused() {
                // A coast must not wake the PC that has just gone to sleep.
                controls.brake()
            }
            controls.tick(now, &mut emit);
            let (layer, down) = controls.live();
            studio::live(layer, down);
            if controls.config().os() != os {
                os = controls.config().os();
                studio::set_os(os)
            }
            for e in edges {
                if e.down && (SELECT..PREVIOUS).contains(&e.code) {
                    // RMK forgets a pairing if these are held for long, and
                    // looks at nothing else meanwhile. The release does it.
                    continue;
                }
                if e.down {
                    buttons |= e.button()
                }
                // One key at a time: the last one may have changed the output,
                // and this keyboard still holds keys of the old host. It is
                // done with a key once the report is in the queue.
                let key = keyboard.process_inner(event(e.code, e.down));
                if let Either::First(_) = select(output_after(number), key).await {
                    break 'output;
                }
                if !e.down && e.button() != 0 {
                    buttons &= !e.button();
                    released = Some(millis())
                }
                // The lamp shows a profile or output change only after its key.
                match (e.code, e.down) {
                    (PROFILE | PREVIOUS, true) | (SELECT..PREVIOUS, false) => {
                        crate::light::tell(Note::Key(Key::Profile))
                    }
                    (TRANSPORT, true) => crate::light::tell(Note::Key(Key::Output)),
                    _ => false,
                };
            }
            if output(None).1 != number {
                break;
            }
            // Reports wait in `controls` until RMK has passed on the last one,
            // so a click or modifier goes out before the motion after it.
            // A brake then has nothing to catch up with, and a slow link gets
            // fewer, larger reports instead of a queue of old ones. As long as
            // some wait, `wait` brings the loop back here without an input.
            let Some(active) = active else {
                controls.discard();
                continue;
            };
            let empty = match active {
                ConnectionType::Usb => USB_REPORT_CHANNEL.is_empty(),
                ConnectionType::Ble => BLE_REPORT_CHANNEL.is_empty(),
            };
            if empty {
                if let Some(report) = controls.take() {
                    send(active, buttons, report)
                }
            } else if active == ConnectionType::Usb && scanning_paused() {
                // The queued report wakes the PC, or it stays asleep. Waiting
                // for that takes no timer.
                controls.discard()
            }
        }
        // RMK tells the old host that no key is down any more, but says
        // nothing of the buttons. A release of the last moments may have gone
        // with the queue that it has emptied.
        let recent = released.is_some_and(|t| millis().wrapping_sub(t) < 100);
        if let Some(old) = active
            && (recent || buttons != 0)
        {
            send(old, 0, Report::default())
        }
    }
}
pub async fn central<'a>(keymap: &'a KeyMap<'a>) {
    let keys = join3(incoming(), resolve(keymap), encoder());
    join3(keys, studio::serve(), studio::inform()).await;
}

async fn encoder() {
    mode(ENC_A, 0);
    mode(ENC_B, 0);
    drive(ENC_PU_A, true, true);
    drive(ENC_PU_B, false, true);
    let mut dial = Dial::default();
    let mut last = true;
    let mut powered = false;
    let mut change = now();
    loop {
        if scanning_paused() {
            set(ENC_PU_A, false);
            set(ENC_PU_B, false);
            powered = false;
            dial = Dial::default();
            Timer::after_millis(10).await;
            continue;
        }
        if !powered {
            set(ENC_PU_A, true);
            wait(250);
            powered = true
        }
        let a = get(ENC_A);
        if a != last {
            set(ENC_PU_B, true);
            wait(250);
            if a == get(ENC_A) {
                let step = dial.sample(a, get(ENC_B));
                last = a;
                change = now();
                if step != 0 {
                    LAST_INPUT.store(now(), Ordering::Release);
                    INPUT
                        .send((Input::Dial(step, millis()), output(None).1))
                        .await
                }
            }
        }
        if now().wrapping_sub(change) >= 500_000 {
            if last {
                set(ENC_PU_B, false)
            } else {
                set(ENC_PU_A, false);
                powered = false;
                Timer::after_millis(99).await
            }
        }
        Timer::after_micros(350).await
    }
}
pub async fn matrix(right: bool) {
    let Side { rows, cols, .. } = *side(right);
    let mut pins = Matrix;
    matrix::prepare(&mut pins, side(right));
    let mut keys = Debounce::default();
    let mut filter = ServiceKeys::default();
    let mut visible = 0u32;
    let mut held = None;
    let mut previous_chord = 0;
    let mut done = false;
    loop {
        if scanning_paused() {
            for &c in cols {
                set(c, true)
            }
            for r in rows {
                mode(r, 2 << 16)
            }
            arm_rows();
            while scanning_paused() {
                embassy_futures::select::select(ROW_WAKE.wait(), Timer::after_millis(2)).await;
            }
            disarm_rows();
            for &c in cols {
                set(c, false)
            }
            for r in rows {
                mode(r, 0)
            }
        }
        for (col, &c) in cols.iter().enumerate() {
            let sample = matrix::read(&mut pins, rows, c);
            for (row, pressed) in sample.into_iter().enumerate() {
                let Some(k) = position(right, row as u8, col as u8) else {
                    continue;
                };
                if keys.update(matrix::index(row, col), pressed, now) {
                    LAST_INPUT.store(now(), Ordering::Release);
                    if right {
                        if pressed {
                            ACTIVITY.store(true, Ordering::Release)
                        }
                    } else {
                        INPUT.send((Input::Key(k, pressed), output(None).1)).await
                    }
                }
            }
        }
        let stable = keys.stable;
        KEYS_DOWN.store(stable != 0, Ordering::Release);
        // Physical right-hand service chord. Require a release between requests.
        if right {
            let next = filter.report(stable);
            let mut changes = visible ^ next;
            while changes != 0 {
                let i = changes.trailing_zeros() as u8;
                changes &= changes - 1;
                publish_event_async(KeyboardEvent::key(i / 6, i % 6, next & (1 << i) != 0)).await
            }
            visible = next;
            if previous_chord != stable {
                previous_chord = stable;
                held = None;
                done = false
            }
            if stable == SERVICE || stable == SHUTDOWN {
                let since = *held.get_or_insert_with(now);
                if !done && now().wrapping_sub(since) >= 5_000_000 {
                    if stable == SHUTDOWN {
                        if !embassy_nrf::pac::POWER.usbregstatus().read().vbusdetect() {
                            STOP.store(true, Ordering::Release)
                        }
                    } else {
                        UNLOCK.store(true, Ordering::Release)
                    }
                    done = true
                }
            }
        }
        Timer::after_millis(1).await
    }
}
