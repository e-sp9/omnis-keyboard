//! Runs `device/src/keys.rs`, `studio.rs`, `radio.rs` and `usb.rs` on the host:
//! the matrix of the left hand, the queues, `resolve` and RMK's keyboard, up to
//! the reports that a USB and a BLE host read, and Omnis Studio at any of its
//! interfaces. The pins and the lamp are stand-ins, and so is RMK, which
//! `rmk.rs` cuts down to what its version 0.9.0 does with these keys. In
//! `air.rs` is a Bluetooth controller, and in `cable.rs` a USB driver.
//! Time is that of embassy's mock clock, so a run is the same every time.
extern crate self as embassy_nrf;
extern crate self as rmk;

mod air;
mod board;
mod cable;
#[path = "../../../device/src/keys.rs"]
mod keys;
mod light;
mod pac;
#[path = "../../../device/src/radio.rs"]
mod radio;
#[path = "rmk.rs"]
mod stand_in;
#[path = "../../../device/src/studio.rs"]
mod studio;
#[path = "../../../device/src/usb.rs"]
mod usb;
pub use stand_in::*;

use core::{
    cell::{Cell, RefCell},
    pin::pin,
    sync::atomic::{AtomicBool, Ordering},
    task::{Context, Poll, Waker},
};
use embassy_futures::{
    join::{join3, join5},
    select::{Either, select},
};
use embassy_time::{Duration, Instant, MockDriver, Timer, with_timeout};
use event::{
    Axis, AxisEvent, AxisValType, ConnectionStatusChangeEvent, EventSubscriber, KeyboardEvent,
    PeripheralConnectedEvent, PointingEvent, SubscribableEvent, publish_event, publish_event_async,
};
use hid::Report;
use omnis_core::{
    config::Block,
    gatt::Port,
    store::Contents,
    studio::{Channel, pressed},
};
use state::Profile;
use std::{
    collections::VecDeque,
    sync::{Arc, Mutex, PoisonError},
    task::Wake,
};
use studio::{Link, Message, Way};
use types::{
    action::KeyAction,
    ble::BleState,
    connection::{ConnectionType, UsbState},
};

/// Keys in typing order, as `omnis_core::input` numbers them.
const Q: u8 = 0;
const W: u8 = 1;
const N: u8 = 25;
const SHIFT: u8 = 33;
const PRIMARY: u8 = 35;
const ALT: u8 = 36;
const NAV: u8 = 37;
const MACRO: u8 = 39;

#[derive(Clone, Debug, Eq, PartialEq)]
enum Sent {
    Keys { modifiers: u8, codes: Vec<u8> },
    Mouse(u8),
    Other,
}
const UP: Sent = Sent::Keys {
    modifiers: 0,
    codes: Vec::new(),
};
fn typed(code: u8) -> Sent {
    Sent::Keys {
        modifiers: 0,
        codes: vec![code],
    }
}

/// Both hands, and the two hosts.
struct Desk {
    /// Edges of the right hand that the split link has yet to pass on. Like
    /// RMK's driver, it waits while the queue of the events is full.
    right: RefCell<VecDeque<KeyboardEvent>>,
    /// Milliseconds a host needs for one report.
    gap: Cell<u64>,
    /// The right hand does not say how it is.
    asleep: Cell<bool>,
    usb: RefCell<Vec<Sent>>,
    ble: RefCell<Vec<Sent>>,
}
impl Desk {
    fn sent(&self, host: ConnectionType) -> &RefCell<Vec<Sent>> {
        match host {
            ConnectionType::Usb => &self.usb,
            ConnectionType::Ble => &self.ble,
        }
    }
    /// What this host has read since the last call.
    fn read(&self, host: ConnectionType) -> Vec<Sent> {
        self.sent(host).take()
    }
    fn key(&self, k: u8, down: bool) {
        if board::press(k, down) {
            return;
        }
        let find = |(row, col)| omnis_core::pins::position(true, row, col) == Some(k);
        let (row, col) = (0..4)
            .flat_map(|row| (0..5).map(move |col| (row, col)))
            .find(|&at| find(at))
            .unwrap();
        let edge = KeyboardEvent::key(row, col, down);
        self.right.borrow_mut().push_back(edge)
    }
    /// The ball, from the right hand.
    fn roll(&self) {
        let axes = [(Axis::X, 3), (Axis::Y, 0), (Axis::Z, 0)].map(|(axis, value)| AxisEvent {
            typ: AxisValType::Rel,
            axis,
            value,
        });
        publish_event(PointingEvent { device_id: 0, axes })
    }
    /// The right hand is the same image here. It shares the settings.
    async fn follow(&self) {
        let sleep = async |on| {
            while self.asleep.get() != on {
                pass(1).await
            }
        };
        loop {
            select(studio::follow(), sleep(true)).await;
            sleep(false).await
        }
    }
    async fn host(&self, host: ConnectionType) {
        let queue = match host {
            ConnectionType::Usb => &channel::USB_REPORT_CHANNEL,
            ConnectionType::Ble => &channel::BLE_REPORT_CHANNEL,
        };
        loop {
            let sent = match queue.receive().await {
                Report::KeyboardReport(r) => Sent::Keys {
                    modifiers: r.modifier,
                    codes: r.keycodes.into_iter().filter(|&c| c != 0).collect(),
                },
                Report::MouseReport(r) => Sent::Mouse(r.buttons),
                _ => Sent::Other,
            };
            self.sent(host).borrow_mut().push(sent);
            Timer::after_millis(self.gap.get()).await
        }
    }
    async fn split(&self) {
        loop {
            let edge = self.right.borrow().front().copied();
            if let Some(edge) = edge {
                publish_event_async(edge).await;
                self.right.borrow_mut().pop_front();
            } else {
                Timer::after_millis(1).await
            }
        }
    }
}
/// As `power.rs` does it.
async fn bridge() {
    let mut statuses = ConnectionStatusChangeEvent::subscriber();
    loop {
        studio::connections(statuses.next_event().await.0)
    }
}
async fn pass(ms: u64) {
    Timer::after_millis(ms).await
}

struct Flag(AtomicBool);
impl Wake for Flag {
    fn wake(self: Arc<Self>) {
        self.0.store(true, Ordering::Relaxed)
    }
}
/// As on the device, all of it is one task: it runs when something wakes it,
/// and time passes only while it sleeps.
fn run(script: impl AsyncFnOnce(&Desk) + Send + 'static) {
    // Statics are shared, so the tests take turns.
    static TURN: Mutex<()> = Mutex::new(());
    let _turn = TURN.lock().unwrap_or_else(PoisonError::into_inner);
    // `ThreadModeRawMutex` takes the thread of this name for thread mode.
    let main = std::thread::Builder::new().name("main".into());
    let result = main.spawn(|| {
        let desk = Desk {
            right: RefCell::default(),
            gap: Cell::new(1),
            asleep: Cell::new(false),
            usb: RefCell::default(),
            ble: RefCell::default(),
        };
        let mut task = pin!(async {
            studio::start(None, Some(0b010), [7; 8]);
            studio::gone(Link::Usb);
            studio::gone(Link::Air);
            while state::PROFILES.try_receive().is_ok() {}
            let mut actions = keys::actions();
            let mut behavior = Default::default();
            let positions = Default::default();
            let map = initialize_keymap(&mut actions, &mut behavior, &positions).await;
            let device = join5(
                join3(keys::central(&map), bridge(), desk.follow()),
                keys::matrix(false),
                desk.host(ConnectionType::Usb),
                desk.host(ConnectionType::Ble),
                desk.split(),
            );
            let script = async {
                // A test before this one may have left its hosts connected. As
                // they go, one of them gets a last report.
                state::set_usb_state(UsbState::Disabled);
                state::set_ble_state(BleState::Inactive);
                pass(20).await;
                desk.read(ConnectionType::Usb);
                desk.read(ConnectionType::Ble);
                script(&desk).await
            };
            matches!(select(device, script).await, Either::Second(()))
        });
        let flag = Arc::new(Flag(AtomicBool::new(true)));
        let waker = Waker::from(flag.clone());
        let mut cx = Context::from_waker(&waker);
        // 25 minutes, besides what a script skips.
        for _ in 0..15_000_000 {
            while flag.0.swap(false, Ordering::Relaxed) {
                if let Poll::Ready(done) = task.as_mut().poll(&mut cx) {
                    return assert!(done);
                }
            }
            MockDriver::get().advance(Duration::from_micros(100))
        }
        panic!("it hangs")
    });
    if let Err(e) = result.unwrap().join() {
        std::panic::resume_unwind(e)
    }
}
/// The key codes in the order in which the host saw them go down.
fn presses(sent: &[Sent]) -> Vec<u8> {
    let mut held = Vec::new();
    let mut all = Vec::new();
    for s in sent {
        if let Sent::Keys { codes, .. } = s {
            all.extend(codes.iter().filter(|c| !held.contains(*c)));
            held.clone_from(codes)
        }
    }
    all
}

/// Fast typing while the host takes 125 ms per report fills every queue. The
/// queues must not wait for each other in a circle, or the keyboard is dead
/// until it is switched off, whatever the host does.
#[test]
fn typing_goes_on_after_a_host_that_was_too_slow_for_it() {
    run(async |desk| {
        for host in [ConnectionType::Usb, ConnectionType::Ble] {
            match host {
                ConnectionType::Usb => state::set_usb_state(UsbState::Configured),
                ConnectionType::Ble => {
                    state::set_usb_state(UsbState::Disabled);
                    state::set_ble_state(BleState::Connected)
                }
            }
            pass(50).await;
            desk.read(host);
            desk.gap.set(125);
            // The left hand types q, w, e, r, t with 40 ms from one key to
            // the next, the right hand y, u, i, o, p with 50 ms.
            let mut expected = Vec::new();
            for ms in 0..20_000u32 {
                for (first, gap) in [(0, 40), (5, 50)] {
                    let k = first + (ms / gap % 5) as u8;
                    if ms % gap == 0 {
                        desk.key(k, true);
                        if k >= 5 {
                            expected.push([28, 24, 12, 18, 19][usize::from(k) - 5])
                        }
                    } else if ms % gap == gap / 2 {
                        desk.key(k, false)
                    }
                }
                pass(1).await
            }
            // All full: 160 reports in 20 s, and the link has long stopped
            // taking the keys of the right hand.
            assert_eq!(desk.sent(host).borrow().len(), 160);
            assert!(desk.right.borrow().len() > 500);
            desk.gap.set(1);
            pass(3_000).await;
            // Nothing of what the link has taken is lost or out of order,
            // and no key stays down.
            assert_eq!(desk.right.borrow().len(), 0);
            let sent = desk.read(host);
            assert_eq!(sent.last(), Some(&UP));
            let presses = presses(&sent);
            let right = presses.iter().filter(|c| expected.contains(c));
            assert!(right.eq(&expected));
            assert!(presses.len() > expected.len() + 20);
            // The same keyboard types as ever.
            for (k, code) in [(W, 26), (5, 28), (Q, 20), (9, 19)] {
                desk.key(k, true);
                pass(20).await;
                assert_eq!(desk.read(host), [typed(code)]);
                desk.key(k, false);
                pass(20).await;
                assert_eq!(desk.read(host), [UP]);
            }
        }
    })
}

/// With the right hand gone, its keys go up in one go. Nav and N among them
/// change the output, and what goes up after that is not for the new host: it
/// would get to see all that the left hand still holds.
#[test]
fn losing_the_right_hand_on_the_output_key_types_nothing_on_the_new_host() {
    run(async |desk| {
        state::set_usb_state(UsbState::Configured);
        state::set_ble_state(BleState::Connected);
        pass(20).await;
        let (mut old, mut new) = (ConnectionType::Usb, ConnectionType::Ble);
        let lefts: [&[u8]; 5] = [&[Q, SHIFT], &[SHIFT, Q, W], &[Q], &[PRIMARY, W], &[30, Q]];
        for left in lefts {
            for right in [&[ALT, NAV][..], &[NAV, ALT], &[9, ALT, NAV], &[NAV]] {
                desk.read(old);
                desk.read(new);
                publish_event(PeripheralConnectedEvent {
                    id: 0,
                    connected: true,
                });
                for &k in left.iter().chain(right).chain(&[N]) {
                    desk.key(k, true);
                    pass(20).await
                }
                assert!(desk.read(old).len() >= left.len());
                publish_event(PeripheralConnectedEvent {
                    id: 0,
                    connected: false,
                });
                pass(50).await;
                // The old host has no key or button down any more. The new
                // one has not heard of any.
                let sent = desk.read(old);
                let last = sent.iter().rfind(|s| matches!(s, Sent::Keys { .. }));
                assert_eq!(last, Some(&UP));
                let button = sent.iter().rfind(|s| matches!(s, Sent::Mouse(_)));
                let expected = left.contains(&30).then_some(&Sent::Mouse(0));
                assert_eq!(button, expected);
                let clean = |sent: Vec<Sent>| sent.iter().all(|s| [UP, Sent::Mouse(0)].contains(s));
                assert!(clean(desk.read(new)), "{left:?} {right:?}");
                // What is pressed from now on is all that it gets.
                desk.key(4, true);
                pass(20).await;
                assert_eq!(desk.read(new), [typed(23)]);
                for &k in left.iter().chain(&[4]) {
                    desk.key(k, false);
                    pass(20).await
                }
                assert!(clean(desk.read(new)));
                assert_eq!(desk.read(old), []);
                core::mem::swap(&mut old, &mut new)
            }
        }
    })
}

/// Without a BLE host RMK advertises for 300 s and then waits for one of these
/// events, also while USB is in use. The keys of the left hand never reach it
/// otherwise, since they go to its keyboard alone.
#[test]
fn a_key_of_either_hand_restarts_the_advertising() {
    run(async |desk| {
        for usb in [UsbState::Disabled, UsbState::Configured] {
            state::set_usb_state(usb);
            pass(20).await;
            for k in [W, SHIFT, MACRO, NAV, ALT] {
                for down in [true, false] {
                    let mut keys = KeyboardEvent::subscriber();
                    let mut points = PointingEvent::subscriber();
                    let mut wake = pin!(select(keys.next_event(), points.next_event()));
                    assert!(matches!(
                        select(wake.as_mut(), pass(100)).await,
                        Either::Second(())
                    ));
                    desk.key(k, down);
                    let woken = select(wake, pass(20)).await;
                    assert!(matches!(woken, Either::First(_)), "{k} {down}");
                    pass(20).await
                }
            }
        }
        // W, Shift and Alt go down and up, and Nav and the macro key send
        // nothing themselves.
        assert_eq!(desk.read(ConnectionType::Usb).len(), 6);
        assert_eq!(desk.read(ConnectionType::Ble), []);
    })
}

/// From the pins of the board to the hosts: SK18 is Command, and SK4, the long
/// key of the corner on the same column, sends nothing on any layer.
#[test]
fn column_5_has_command_on_row_0_and_the_unassigned_macro_key_on_row_3() {
    const SK18: (u8, u8) = (13, 20);
    const SK4: (u8, u8) = (22, 20);
    const C: u8 = 22;
    let switch = |(row, col), closed| board::switch(row, col, closed);
    let keys = |modifiers, codes: &[u8]| Sent::Keys {
        modifiers,
        codes: codes.to_vec(),
    };
    // RMK has one layer, and no action for the place of any switch.
    let map = keys::actions().0;
    assert_eq!(map.len(), 1);
    assert!(map[0][..4].iter().flatten().all(|a| *a == KeyAction::No));
    run(async move |desk| {
        for host in [ConnectionType::Usb, ConnectionType::Ble] {
            match host {
                ConnectionType::Usb => state::set_usb_state(UsbState::Configured),
                ConnectionType::Ble => {
                    state::set_usb_state(UsbState::Disabled);
                    state::set_ble_state(BleState::Connected)
                }
            }
            pass(50).await;
            desk.read(host);
            // Command+C, both on row 0, with the macro key pressed meanwhile.
            switch(SK18, true);
            pass(20).await;
            assert_eq!(desk.read(host), [keys(8, &[])]);
            desk.key(C, true);
            pass(20).await;
            assert_eq!(desk.read(host), [keys(8, &[6])]);
            switch(SK4, true);
            pass(400).await;
            assert_eq!(desk.read(host), []);
            switch(SK18, false);
            pass(20).await;
            assert_eq!(desk.read(host), [keys(0, &[6])]);
            desk.key(C, false);
            pass(20).await;
            assert_eq!(desk.read(host), [UP]);
            switch(SK4, false);
            pass(20).await;
            assert_eq!(desk.read(host), []);
            for layer in [SHIFT, 34, 38, NAV] {
                desk.key(layer, true);
                pass(400).await;
                desk.read(host);
                for closed in [true, false] {
                    switch(SK4, closed);
                    pass(400).await;
                    assert_eq!(desk.read(host), [], "{layer}")
                }
                desk.key(layer, false);
                pass(20).await;
                desk.read(host);
            }
        }
    })
}

/// Studio by cable, over Web Bluetooth and over WebHID.
const WAYS: [Way; 3] = [
    Way::Usb(Channel::Omnis),
    air(false, Channel::Omnis),
    air(true, Channel::Omnis),
];
const fn air(hid: bool, channel: Channel) -> Way {
    Way::Air(Port { hid, channel })
}
fn on(way: Way, channel: Channel) -> Way {
    match way {
        Way::Usb(_) => Way::Usb(channel),
        Way::Air(port) => Way::Air(Port { channel, ..port }),
    }
}
fn link(way: Way) -> Link {
    match way {
        Way::Usb(_) => Link::Usb,
        Way::Air(_) => Link::Air,
    }
}
type Bytes = [u8; 32];
fn bytes(start: &[u8]) -> Bytes {
    let mut all = [0; 32];
    all[..start.len()].copy_from_slice(start);
    all
}
/// The Bluetooth destinations that RMK has switched to or forgotten since the
/// last time.
fn done() -> Vec<Profile> {
    let next = || state::PROFILES.try_receive().ok();
    core::iter::from_fn(next).collect()
}
/// What goes out on this way next, if anything does within that time. For the
/// others nothing may be there.
async fn heard(way: Way, ms: u64) -> Option<Bytes> {
    let next = async {
        let Way::Air(expected) = way else {
            let found = Cell::new(None);
            let [vial, omnis] = [Channel::Vial, Channel::Omnis].map(|channel| {
                studio::to_usb(channel, async |report: &Bytes| {
                    found.set(Some(*report));
                    true
                })
            });
            select(vial, omnis).await;
            return found.take().unwrap();
        };
        loop {
            let mut found = None;
            studio::for_air(|port, message| {
                assert_eq!(port.hid, expected.hid);
                match message {
                    Message::Answer(report, order) => {
                        order.into_iter().for_each(studio::answered);
                        found = Some(report)
                    }
                    Message::News(Some(report)) => found = Some(report),
                    Message::News(None) => (),
                }
            })
            .await;
            if let Some(report) = found {
                return report;
            }
        }
    };
    with_timeout(Duration::from_millis(ms), next).await.ok()
}
async fn post(way: Way, question: &[u8]) {
    match way {
        Way::Usb(_) => studio::ask(way, bytes(question)).await,
        Way::Air(_) => studio::try_ask(way, bytes(question)),
    }
}
/// Studio waits one second for an answer.
async fn ask(way: Way, question: &[u8]) -> Bytes {
    post(way, question).await;
    heard(way, 1_000).await.expect("an answer")
}
/// The key Q on the first layer. It is in row 2 of the first column.
async fn assign(way: Way, code: u16) {
    let [high, low] = code.to_be_bytes();
    let question = [0x05, 0, 2, 0, high, low];
    let answer = ask(on(way, Channel::Vial), &question).await;
    assert_eq!(answer, bytes(&question))
}
async fn state_of(way: Way) -> Bytes {
    let answer = ask(way, &[0x90, 0, 26]).await;
    assert_eq!(answer[..3], [0x90, 0, 26]);
    bytes(&answer[3..29])
}

#[test]
fn studio_changes_the_running_keyboard_by_cable_and_through_the_air() {
    run(async |desk| {
        let usb = ConnectionType::Usb;
        state::set_usb_state(UsbState::Configured);
        state::set_ble_state(BleState::Connected);
        pass(400).await;
        desk.read(usb);
        for (way, code) in WAYS.into_iter().zip([4, 5, 6]) {
            // A key that is down stays what it was, and is another one next.
            desk.key(Q, true);
            pass(20).await;
            let before = desk.read(usb);
            assign(way, code).await;
            pass(20).await;
            assert_eq!(desk.read(usb), []);
            desk.key(Q, false);
            pass(20).await;
            assert_eq!(desk.read(usb), [UP]);
            assert_eq!(before.len(), 1);
            desk.key(Q, true);
            desk.key(W, true);
            pass(20).await;
            desk.key(Q, false);
            desk.key(W, false);
            pass(20).await;
            assert_eq!(presses(&desk.read(usb)), [code as u8, 26]);
            // The other ways read the same.
            for other in WAYS {
                let answer = ask(on(other, Channel::Vial), &[0x04, 0, 2, 0]).await;
                assert_eq!(answer, bytes(&[0x04, 0, 2, 0, 0, code as u8]))
            }
        }
        // A macro of twelve steps, typed by the time the host reads slowly.
        let macros: Vec<u8> = (4..16).flat_map(|code| [1, 1, code]).collect();
        for (at, part) in [(0, &macros[..27]), (27, &macros[27..])] {
            let question = [&[0x0f, 0, at, part.len() as u8], part].concat();
            ask(on(WAYS[1], Channel::Vial), &question).await;
        }
        assign(WAYS[1], 0x7700).await;
        desk.gap.set(30);
        desk.key(Q, true);
        pass(20).await;
        desk.key(Q, false);
        pass(2_000).await;
        desk.gap.set(1);
        assert_eq!(presses(&desk.read(usb)), (4..16).collect::<Vec<_>>());
        // The drum, whose settings are in the other interface. Its inertia is
        // there to see at once, and refused nonsense changes nothing.
        let drum = ask(WAYS[2], &[Block::Drum as u8, 0, 4, 1, 16, 96, 0]).await;
        assert_eq!(drum, bytes(&[4, 0, 4]));
        let wrong = ask(WAYS[2], &[Block::Drum as u8, 0, 4, 1, 15, 96, 0]).await;
        assert_eq!(wrong[0], 0xff);
        let drum = studio::config().drum();
        assert!(drum.reverse && !drum.inertia && drum.flick_ms == 16);
    })
}

/// The flash gets a series of changes in one piece, soon after the last one.
#[test]
fn settings_are_stored_once_after_a_series_of_changes() {
    run(async |_| {
        let saved = RefCell::new(Vec::<(u64, Contents)>::new());
        let keep = async {
            loop {
                studio::unsaved().await;
                let now = Instant::now().as_millis();
                saved.borrow_mut().push((now, studio::contents()))
            }
        };
        let script = async {
            // Of a test before this one.
            pass(1_000).await;
            saved.take();
            // The defaults are not worth a word, not even at the first start.
            studio::start(None, None, [7; 8]);
            pass(10_000).await;
            assert!(saved.take().is_empty());
            for code in 4..24 {
                assign(WAYS[0], code).await;
                pass(50).await
            }
            // Reading, and writing the same again, is no change.
            let last = Instant::now().as_millis();
            assign(WAYS[1], 23).await;
            state_of(WAYS[1]).await;
            pass(1_000).await;
            let all = saved.take();
            assert_eq!(all.len(), 1);
            assert!((250..=300).contains(&(all[0].0 - last)));
            assert!(all[0].1.config == studio::config() && all[0].1.config.key(0, 0) == 23);
            // Not much later, even if they do not end.
            for i in 0..100 {
                assign(WAYS[0], 4 + i % 20).await;
                pass(100).await
            }
            assert_eq!(saved.take().len(), 2);
            pass(1_000).await;
            // A key that chooses the system is stored as well.
            saved.take();
            assert!(studio::config().os() != omnis_core::input::Os::Windows);
            studio::set_os(omnis_core::input::Os::Windows);
            pass(1_000).await;
            let all = saved.take();
            assert_eq!(all.len(), 1);
            assert!(all[0].1.config.os() == omnis_core::input::Os::Windows)
        };
        let _ = select(keep, script).await;
    })
}

#[test]
fn studio_sees_what_is_pressed_while_it_watches_and_no_longer() {
    run(async |desk| {
        state::set_usb_state(UsbState::Configured);
        state::set_ble_state(BleState::Connected);
        pass(400).await;
        let watch = async |way, on| {
            let answer = ask(way, &[0x16, 0, 1, on]).await;
            assert_eq!(answer, bytes(&[0x16, 0, 1]))
        };
        let quiet = async |way, desk: &Desk| {
            for down in [true, false] {
                desk.key(W, down);
                assert_eq!(heard(way, 50).await, None)
            }
        };
        let space = omnis_core::input::SPACE;
        for way in WAYS {
            quiet(way, desk).await;
            watch(way, 1).await;
            // At once, with the layer that follows from the keys.
            for (k, down, layer, all) in [
                (space, true, 0, 1 << space),
                (9, true, 1, 1 << space | 1 << 9),
                (space, false, 0, 1 << 9),
                (9, false, 0, 0),
            ] {
                desk.key(k, down);
                assert_eq!(heard(way, 12).await, Some(pressed(layer, all)));
                assert_eq!(heard(way, 50).await, None)
            }
            // Space alone opens the layer after a while, without a key.
            desk.key(space, true);
            assert_eq!(heard(way, 12).await, Some(pressed(0, 1 << space)));
            assert_eq!(heard(way, 310).await, Some(pressed(1, 1 << space)));
            desk.key(space, false);
            assert_eq!(heard(way, 12).await, Some(pressed(0, 0)));
            // An answer and the keys at the same time: both get there.
            desk.key(W, true);
            pass(20).await;
            studio::ask(way, bytes(&[0x81, 0, 2])).await;
            pass(20).await;
            let mut both = Vec::new();
            if let Way::Air(_) = way {
                // Only an answer has to get through whatever happens.
                studio::for_air(|_, message| match message {
                    Message::Answer(report, _) => both.push((report[0], true)),
                    Message::News(report) => both.push((report.unwrap()[0], false)),
                })
                .await;
                assert_eq!(both, [(0x81, true), (0x20, false)])
            } else {
                for _ in 0..2 {
                    both.push((heard(way, 20).await.unwrap()[0], true))
                }
                both.sort_unstable();
                assert_eq!(both, [(0x20, true), (0x81, true)])
            }
            desk.key(W, false);
            assert_eq!(heard(way, 12).await, Some(pressed(0, 0)));
            watch(way, 0).await;
            quiet(way, desk).await;
            // The connection goes, and there is nobody to tell.
            watch(way, 1).await;
            desk.key(W, true);
            pass(20).await;
            studio::gone(link(way));
            desk.key(W, false);
            assert_eq!(heard(way, 50).await, None);
            quiet(way, desk).await;
            // A page that still asks something keeps it on, and one that has
            // gone without a word does not.
            watch(way, 1).await;
            for _ in 0..4 {
                pass(60_000).await;
                state_of(way).await;
            }
            desk.key(W, true);
            assert_eq!(heard(way, 12).await, Some(pressed(0, 1 << W)));
            pass(180_000).await;
            desk.key(W, false);
            assert_eq!(heard(way, 50).await, None);
            studio::gone(link(way))
        }
        // The cable is pulled out.
        watch(WAYS[0], 1).await;
        state::set_usb_state(UsbState::Disabled);
        pass(20).await;
        quiet(WAYS[0], desk).await
    })
}

/// The right hand sleeps, so a question about it takes 300 ms, and others wait
/// behind it. If the connection ends in the meantime, none of them has any
/// effect, and whoever connects next gets no answer to them.
#[test]
fn what_an_ended_connection_has_asked_is_for_nobody() {
    run(async |desk| {
        publish_event(PeripheralConnectedEvent {
            id: 0,
            connected: true,
        });
        desk.asleep.set(true);
        state::set_usb_state(UsbState::Configured);
        state::set_ble_state(BleState::Connected);
        pass(400).await;
        while state::PROFILES.try_receive().is_ok() {}
        for way in WAYS {
            // Before the first is looked at, during the wait, just before its
            // end, and with an end that only the state of USB tells.
            for (wait, unplugged) in [(0, false), (100, false), (299, false), (100, true)] {
                pass(1_500).await;
                let key = studio::config().key(0, 0);
                for _ in 0..2 {
                    post(way, &[0x90, 0, 26]).await
                }
                post(way, &[0x16, 0, 1, 1]).await;
                post(on(way, Channel::Vial), &[0x05, 0, 2, 0, 0, 0x2a]).await;
                post(way, &[0x11, 0, 2, 2, 2]).await;
                pass(wait).await;
                if unplugged && way == WAYS[0] {
                    state::set_usb_state(UsbState::Disabled);
                    pass(1).await;
                    state::set_usb_state(UsbState::Configured)
                } else {
                    studio::gone(link(way))
                }
                // The next one has its own answer, and no other. It does not
                // wait for more than the question that was being dealt with.
                pass(1).await;
                post(way, &[0x81, 0, 2]).await;
                let answer = heard(way, 310).await.expect("an answer");
                assert_eq!(answer[..3], [0x81, 0, 2]);
                assert_eq!(heard(way, 1_000).await, None);
                assert_eq!(studio::config().key(0, 0), key);
                assert!(state::PROFILES.try_receive().is_err());
                for down in [true, false] {
                    desk.key(W, down);
                    assert_eq!(heard(way, 50).await, None)
                }
            }
            // The end of one connection is not that of the other.
            pass(1_500).await;
            post(way, &[0x90, 0, 26]).await;
            pass(100).await;
            studio::gone(match link(way) {
                Link::Usb => Link::Air,
                Link::Air => Link::Usb,
            });
            assert_eq!(heard(way, 300).await.unwrap()[0], 0x90);
            // An order that has its answer is carried out.
            let answer = ask(way, &[0x11, 0, 2, 2, 2]).await;
            assert_eq!(answer, bytes(&[0x11, 0, 2]));
            studio::gone(link(way));
            pass(400).await;
            assert_eq!(state::PROFILES.try_receive(), Ok(Profile::Switch(2)));
            state::switch(|_| 0);
            pass(20).await;
            while state::PROFILES.try_receive().is_ok() {}
            state::set_ble_state(BleState::Connected);
            pass(20).await
        }
        desk.asleep.set(false)
    })
}

#[test]
fn studio_chooses_pairs_and_clears_the_bluetooth_destinations() {
    run(async |desk| {
        state::set_usb_state(UsbState::Configured);
        state::switch(|_| 1);
        state::set_ble_state(BleState::Connected);
        pass(400).await;
        let slots = async || {
            let all = state_of(WAYS[0]).await;
            (all[14], [all[15], all[16], all[17]])
        };
        done();
        // Paired from before, and connected.
        assert_eq!(slots().await, (1, [0, 2, 0]));
        let order = async |what, slot| {
            let answer = ask(WAYS[1], &[0x11, 0, 2, what, slot]).await;
            assert_eq!(answer, bytes(&[0x11, 0, 2]));
            // The answer has time to get there before the connection goes.
            assert_eq!(done(), []);
            pass(400).await;
            done()
        };
        use Profile::*;
        // Another one, which waits for a computer.
        assert_eq!(order(2, 0).await, [Switch(0)]);
        state::set_ble_state(BleState::Advertising);
        pass(20).await;
        assert_eq!(slots().await, (0, [3, 1, 0]));
        state::set_ble_state(BleState::Connected);
        pass(20).await;
        assert_eq!(slots().await, (0, [2, 1, 0]));
        // RMK forgets only the one in use, so it goes there and back.
        assert_eq!(order(3, 1).await, [Switch(1), Forget(1), Switch(0)]);
        state::set_ble_state(BleState::Connected);
        pass(20).await;
        assert_eq!(slots().await, (0, [2, 0, 0]));
        assert_eq!(order(3, 0).await, [Forget(0)]);
        assert_eq!(order(1, 2).await, [Switch(2)]);
        state::set_ble_state(BleState::Advertising);
        pass(20).await;
        assert_eq!(slots().await, (2, [0, 0, 3]));
        for wrong in [[1, 3], [0, 0], [4, 1], [3, 255]] {
            let question = [&[0x11, 0, 2], &wrong[..]].concat();
            assert_eq!(ask(WAYS[1], &question).await[0], 0xff)
        }
        pass(400).await;
        assert_eq!(done(), []);
        // The keyboard has typed nothing of all this, and still types.
        desk.read(ConnectionType::Usb);
        desk.key(W, true);
        pass(20).await;
        assert_eq!(desk.read(ConnectionType::Usb), [typed(26)]);
        desk.key(W, false);
        // From a key as well: RMK holds up everything while one of these is
        // down, so it only hears of the release.
        for (code, expected) in [
            (0x7e01, Switch(1)),
            (0x7e03, Switch(2)),
            (0x7e04, Switch(1)),
        ] {
            assign(WAYS[0], code).await;
            desk.key(Q, true);
            pass(100).await;
            desk.key(W, true);
            pass(20).await;
            desk.key(W, false);
            desk.key(Q, false);
            pass(20).await;
            assert_eq!(done(), [expected]);
            let sent = desk.read(ConnectionType::Usb);
            assert_eq!(presses(&sent), [26], "{code:x}")
        }
    })
}

#[test]
fn both_hands_go_by_the_same_rules_and_the_right_one_says_how_it_is() {
    run(async |_| {
        let link = |connected| publish_event(PeripheralConnectedEvent { id: 0, connected });
        studio::CELL.store(1287, Ordering::Release);
        studio::OPTICS.store(6, Ordering::Release);
        let input = || board::LAST_INPUT.load(Ordering::Acquire);
        // Left alone it has nothing to say, and that does not look like an
        // empty cell.
        link(false);
        pass(50).await;
        for way in WAYS {
            let all = state_of(way).await;
            let bluetooth = u8::from(way != WAYS[0]);
            assert_eq!(all[..4], [1, 4, 4, 12]);
            assert_eq!(all[8..14], [bluetooth << 1, 7, 5, 0, 0, 0]);
            assert_eq!(all[18..26], [7; 8])
        }
        link(true);
        pass(50).await;
        let before = input();
        for way in WAYS {
            let all = state_of(way).await;
            let bluetooth = u8::from(way != WAYS[0]);
            assert_eq!(all[8..14], [1 | bluetooth << 1, 7, 5, 7, 5, 6])
        }
        // Its numbers are never old, and are no input of a person.
        studio::OPTICS.store(1, Ordering::Release);
        pass(15_000).await;
        assert_eq!(state_of(WAYS[0]).await[13], 1);
        assert_eq!(input(), before);
        // The time until it sleeps counts from the change.
        let first = studio::rule();
        assert_eq!(first.sleep, 30);
        ask(WAYS[2], &[Block::Power as u8, 0, 2, 1, 60]).await;
        assert!(input() > before);
        assert_eq!(studio::rule().sleep, 60);
        link(false);
        pass(50).await;
        assert_eq!(state_of(WAYS[0]).await[8..14], [0, 7, 5, 0, 0, 0]);
    })
}
