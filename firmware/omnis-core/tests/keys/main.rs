//! Runs `device/src/keys.rs` on the host: the matrix of the left hand, the
//! queues, `resolve` and RMK's keyboard, up to the reports that a USB and a
//! BLE host read. The pins and the lamp are stand-ins, and so is RMK, which
//! `rmk.rs` cuts down to what its version 0.9.0 does with these keys.
//! Time is that of embassy's mock clock, so a run is the same every time.
extern crate self as embassy_nrf;
extern crate self as rmk;

mod board;
#[path = "../../../device/src/keys.rs"]
mod keys;
mod light;
mod pac;
#[path = "rmk.rs"]
mod stand_in;
pub use stand_in::*;

use core::{
    cell::{Cell, RefCell},
    pin::pin,
    sync::atomic::{AtomicBool, Ordering},
    task::{Context, Poll, Waker},
};
use embassy_futures::{
    join::join5,
    select::{Either, select},
};
use embassy_time::{Duration, Instant, MockDriver, Timer};
use event::{
    EventSubscriber, KeyboardEvent, PeripheralConnectedEvent, PointingEvent, SubscribableEvent,
    publish_event, publish_event_async,
};
use hid::Report;
use std::{
    collections::VecDeque,
    sync::{Arc, Mutex, PoisonError},
    task::Wake,
};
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
            usb: RefCell::default(),
            ble: RefCell::default(),
        };
        let mut task = pin!(async {
            let mut actions = keys::actions();
            let mut behavior = Default::default();
            let positions = Default::default();
            let map = initialize_keymap(&mut actions, &mut behavior, &positions).await;
            let device = join5(
                keys::central(&map),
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
        loop {
            while flag.0.swap(false, Ordering::Relaxed) {
                if let Poll::Ready(done) = task.as_mut().poll(&mut cx) {
                    return assert!(done);
                }
            }
            MockDriver::get().advance(Duration::from_micros(100));
            assert!(Instant::now().as_secs() < 1_000, "it hangs");
        }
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
