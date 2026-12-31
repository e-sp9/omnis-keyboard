//! What `keys.rs` and `studio.rs` use of RMK 0.9.0, for keys that send one
//! code each or choose the output. RMK keeps the state of the connections private, so it
//! cannot play two hosts by itself in a test. Queues have the sizes of its
//! default configuration, and each of them waits, wakes and drops where the
//! one in RMK does. Names and order of steps follow its sources: `event/`,
//! `channel.rs`, `state.rs` and `keyboard.rs`.
pub use ::{heapless, rmk_types as types};

use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex as RawMutex, channel::Channel};
use types::{action::KeyAction, connection::ConnectionType};

pub mod event {
    use super::RawMutex;
    pub use super::types::connection::{ConnectionStatus, ConnectionType};
    use embassy_sync::pubsub::{Error, PubSubChannel, Publisher, Subscriber};

    #[derive(Clone, Copy)]
    pub struct KeyboardEvent {
        pub pressed: bool,
        pub pos: KeyboardEventPos,
    }
    #[derive(Clone, Copy)]
    pub enum KeyboardEventPos {
        Key(KeyPos),
    }
    #[derive(Clone, Copy)]
    pub struct KeyPos {
        pub row: u8,
        pub col: u8,
    }
    impl KeyboardEvent {
        pub fn key(row: u8, col: u8, pressed: bool) -> Self {
            let pos = KeyboardEventPos::Key(KeyPos { row, col });
            Self { pressed, pos }
        }
    }
    #[derive(Clone, Copy)]
    pub struct PointingEvent {
        pub device_id: u8,
        pub axes: [AxisEvent; 3],
    }
    #[derive(Clone, Copy)]
    pub struct AxisEvent {
        pub typ: AxisValType,
        pub axis: Axis,
        pub value: i16,
    }
    #[derive(Clone, Copy)]
    pub enum AxisValType {
        Rel,
    }
    #[derive(Clone, Copy)]
    pub enum Axis {
        X,
        Y,
        Z,
        H,
        V,
    }
    #[derive(Clone, Copy)]
    pub struct PeripheralConnectedEvent {
        pub id: usize,
        pub connected: bool,
    }
    #[derive(Clone, Copy)]
    pub struct ConnectionStatusChangeEvent(pub ConnectionStatus);
    #[derive(Clone, Copy)]
    pub struct LayerChangeEvent(pub u8);
    impl LayerChangeEvent {
        pub fn new(layer: u8) -> Self {
            Self(layer)
        }
    }

    #[expect(async_fn_in_trait)]
    pub trait EventSubscriber {
        type Event;
        async fn next_event(&mut self) -> Self::Event;
    }
    pub trait SubscribableEvent: Clone {
        type Subscriber: EventSubscriber<Event = Self>;
        fn subscriber() -> Self::Subscriber;
    }
    pub trait PublishableEvent: Clone {
        fn publish(self);
    }
    #[expect(async_fn_in_trait)]
    pub trait AsyncPublishableEvent: PublishableEvent {
        type AsyncPublisher;
        fn publisher_async() -> Result<Self::AsyncPublisher, Error>;
        async fn publish_async(self);
    }
    /// Takes the place of the oldest event if there is no room.
    pub fn publish_event<E: PublishableEvent>(e: E) {
        e.publish()
    }
    /// Waits for the slowest subscriber if there is no room.
    pub async fn publish_event_async<E: AsyncPublishableEvent>(e: E) {
        e.publish_async().await
    }
    macro_rules! events {
        ($($event:ident: $size:literal, $subs:literal, $pubs:literal;)*) => {$(
            const _: () = {
                static QUEUE: PubSubChannel<RawMutex, $event, $size, $subs, $pubs> =
                    PubSubChannel::new();
                impl EventSubscriber
                    for Subscriber<'static, RawMutex, $event, $size, $subs, $pubs>
                {
                    type Event = $event;
                    async fn next_event(&mut self) -> $event {
                        self.next_message_pure().await
                    }
                }
                impl SubscribableEvent for $event {
                    type Subscriber = Subscriber<'static, RawMutex, $event, $size, $subs, $pubs>;
                    fn subscriber() -> Self::Subscriber {
                        QUEUE.subscriber().unwrap()
                    }
                }
                impl PublishableEvent for $event {
                    fn publish(self) {
                        QUEUE.immediate_publisher().publish_immediate(self)
                    }
                }
                impl AsyncPublishableEvent for $event {
                    type AsyncPublisher =
                        Publisher<'static, RawMutex, $event, $size, $subs, $pubs>;
                    fn publisher_async() -> Result<Self::AsyncPublisher, Error> {
                        QUEUE.publisher()
                    }
                    async fn publish_async(self) {
                        Self::publisher_async().unwrap().publish(self).await
                    }
                }
            };
        )*};
    }
    events! {
        KeyboardEvent: 16, 6, 4;
        PointingEvent: 8, 4, 4;
        PeripheralConnectedEvent: 1, 1, 1;
        ConnectionStatusChangeEvent: 2, 3, 2;
        LayerChangeEvent: 1, 1, 2;
    }
}

pub mod hid {
    pub use usbd_hid::descriptor::{MediaKeyboardReport, MouseReport};
    #[derive(Default)]
    pub struct KeyboardReport {
        pub modifier: u8,
        pub keycodes: [u8; 6],
    }
    pub enum Report {
        KeyboardReport(KeyboardReport),
        MouseReport(MouseReport),
        MediaKeyboardReport(MediaKeyboardReport),
    }
}

pub mod channel {
    use super::*;
    type Queue = Channel<RawMutex, hid::Report, 16>;
    pub static USB_REPORT_CHANNEL: Queue = Channel::new();
    pub static BLE_REPORT_CHANNEL: Queue = Channel::new();
    pub(super) fn of(host: ConnectionType) -> &'static Queue {
        match host {
            ConnectionType::Usb => &USB_REPORT_CHANNEL,
            ConnectionType::Ble => &BLE_REPORT_CHANNEL,
        }
    }
    /// `send_hid_report`: to the output of this moment, once it has room.
    pub(super) async fn send(mut report: hid::Report) {
        use embassy_sync::channel::TrySendError;
        let Some(host) = state::active() else { return };
        while let Err(TrySendError::Full(r)) = of(host).try_send(report) {
            report = r;
            core::future::poll_fn(|cx| of(host).poll_ready_to_send(cx)).await;
            if state::active() != Some(host) {
                return;
            }
        }
    }
}

pub mod state {
    use super::{types::ble::BleState, types::connection::UsbState, *};
    use core::cell::Cell;
    use embassy_sync::blocking_mutex::Mutex;
    use event::{ConnectionStatus, ConnectionStatusChangeEvent, publish_event};

    static STATUS: Mutex<RawMutex, Cell<ConnectionStatus>> =
        Mutex::new(Cell::new(ConnectionStatus::new()));
    pub(super) fn active() -> Option<ConnectionType> {
        STATUS.lock(|s| s.get().decide_active())
    }
    fn update(change: impl FnOnce(&mut ConnectionStatus)) {
        let old = STATUS.lock(Cell::get);
        let mut new = old;
        change(&mut new);
        if new == old {
            return;
        }
        STATUS.lock(|s| s.set(new));
        if let Some(host) = old.decide_active()
            && new.decide_active() != Some(host)
        {
            let queue = channel::of(host);
            queue.clear();
            let _ = queue.try_send(hid::Report::KeyboardReport(hid::KeyboardReport::default()));
        }
        publish_event(ConnectionStatusChangeEvent(new))
    }
    pub fn set_usb_state(usb: UsbState) {
        update(|s| s.usb = usb)
    }
    pub fn set_ble_state(ble: BleState) {
        update(|s| s.ble.state = ble)
    }
    /// What is done with the Bluetooth destinations, one after the other.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Profile {
        Switch(u8),
        Forget(u8),
    }
    pub static PROFILES: Channel<RawMutex, Profile, 8> = Channel::new();
    pub fn switch(to: impl FnOnce(u8) -> u8) {
        let old = STATUS.lock(Cell::get).ble.profile;
        let new = to(old);
        let _ = PROFILES.try_send(Profile::Switch(new));
        if new != old {
            update(|s| {
                s.ble.profile = new;
                s.ble.state = BleState::Inactive
            })
        }
    }
    /// The one in use. The host stays until it goes by itself.
    pub(super) fn forget() {
        let _ = PROFILES.try_send(Profile::Forget(STATUS.lock(Cell::get).ble.profile));
    }
    pub(super) fn toggle_preferred() {
        update(|s| {
            s.preferred = match s.preferred {
                ConnectionType::Usb => ConnectionType::Ble,
                ConnectionType::Ble => ConnectionType::Usb,
            }
        })
    }
}

pub mod core_traits {
    #[expect(async_fn_in_trait)]
    pub trait Runnable {
        async fn run(&mut self) -> !;
    }
}

pub mod config {
    #[derive(Default)]
    pub struct BehaviorConfig;
    #[derive(Default)]
    pub struct PositionalConfig;
}
type Layer = [[KeyAction; 16]; 20];
pub struct KeymapData<const R: usize, const C: usize, const L: usize, const E: usize>(
    pub [[[KeyAction; C]; R]; L],
);
impl<const R: usize, const C: usize, const L: usize> KeymapData<R, C, L, 0> {
    pub fn new(map: [[[KeyAction; C]; R]; L]) -> Self {
        Self(map)
    }
}
pub mod keymap {
    pub struct KeyMap<'a>(pub(super) &'a super::Layer);
}
pub async fn initialize_keymap<'a>(
    data: &'a mut KeymapData<20, 16, 1, 0>,
    _: &'a mut config::BehaviorConfig,
    _: &'a config::PositionalConfig,
) -> keymap::KeyMap<'a> {
    keymap::KeyMap(&data.0[0])
}

pub mod keyboard {
    use super::{
        types::{action::Action, constants::NUM_BLE_PROFILE, keycode::KeyCode},
        *,
    };
    use embassy_futures::yield_now;
    use event::{EventSubscriber, KeyboardEvent, KeyboardEventPos, SubscribableEvent};
    use hid::{KeyboardReport, MediaKeyboardReport, MouseReport, Report};

    pub struct Keyboard<'a> {
        map: &'a keymap::KeyMap<'a>,
        events: <KeyboardEvent as SubscribableEvent>::Subscriber,
        modifiers: u8,
        codes: [u8; 6],
        buttons: u8,
    }
    impl<'a> Keyboard<'a> {
        pub fn new(map: &'a keymap::KeyMap<'a>) -> Self {
            Self {
                map,
                events: KeyboardEvent::subscriber(),
                modifiers: 0,
                codes: [0; 6],
                buttons: 0,
            }
        }
        pub async fn process_inner(&mut self, event: KeyboardEvent) {
            let KeyboardEventPos::Key(at) = event.pos;
            let down = event.pressed;
            let code = match self.map.0[usize::from(at.row)][usize::from(at.col)] {
                KeyAction::Single(Action::Key(KeyCode::Hid(code))) => code as u8,
                KeyAction::Single(Action::User(id)) => {
                    const PROFILES: u8 = NUM_BLE_PROFILE as u8;
                    match id.checked_sub(PROFILES) {
                        // Held for 5 s it forgets the pairing, too.
                        None if down => panic!("RMK does nothing else for 5 s"),
                        _ if down => (),
                        None => state::switch(|_| id),
                        Some(0) => state::switch(|p| (p + 1) % PROFILES),
                        Some(1) => state::switch(|p| (p + PROFILES - 1) % PROFILES),
                        Some(2) => state::forget(),
                        Some(3) => state::toggle_preferred(),
                        _ => (),
                    }
                    return;
                }
                _ => return,
            };
            let set = |bits: &mut u8, bit: u8| {
                *bits = if down { *bits | bit } else { *bits & !bit };
            };
            let report = match code {
                0xa8..=0xaa => Report::MediaKeyboardReport(MediaKeyboardReport {
                    usage_id: if down { code.into() } else { 0 },
                }),
                0xd1..=0xd8 => {
                    set(&mut self.buttons, 1 << (code - 0xd1));
                    Report::MouseReport(MouseReport {
                        buttons: self.buttons,
                        x: 0,
                        y: 0,
                        wheel: 0,
                        pan: 0,
                    })
                }
                _ => {
                    let (from, to) = if down { (0, code) } else { (code, 0) };
                    if code >= 0xe0 {
                        set(&mut self.modifiers, 1 << (code - 0xe0))
                    } else if let Some(c) = self.codes.iter_mut().find(|c| **c == from) {
                        *c = to
                    }
                    Report::KeyboardReport(KeyboardReport {
                        modifier: self.modifiers,
                        keycodes: self.codes,
                    })
                }
            };
            channel::send(report).await;
            yield_now().await
        }
    }
    impl core_traits::Runnable for Keyboard<'_> {
        async fn run(&mut self) -> ! {
            loop {
                let event = self.events.next_event().await;
                self.process_inner(event).await
            }
        }
    }
}
