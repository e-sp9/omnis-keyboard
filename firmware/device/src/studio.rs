//! The settings of Studio in use, whoever asks for them. The cable and
//! Bluetooth both put their questions into one queue, so there is one answer
//! at a time and one set of settings. What the right hand needs of them goes
//! there over RMK's split link.
use crate::board::{LAST_INPUT, now};
use core::{
    cell::RefCell,
    mem::replace,
    sync::atomic::{AtomicU8, AtomicU16, Ordering::*},
};
use embassy_futures::select::{Either, select};
use embassy_sync::{
    blocking_mutex::{Mutex, raw::ThreadModeRawMutex},
    channel::Channel as Queue,
    signal::Signal,
};
use embassy_time::{Duration, Instant, Timer, with_deadline, with_timeout};
use omnis_core::{
    config::Config,
    gatt::Port,
    input::Os,
    link::{DEVICE, Health, Rule},
    studio::{Channel, Info, Order, Report, Slot, answer, asks_state, pressed},
};
use rmk::{
    event::*,
    types::{
        ble::BleState,
        connection::{ConnectionStatus, UsbState},
        constants::NUM_BLE_PROFILE,
    },
};

/// The `Rule` of this hand, for the task that watches the battery and the time.
static RULE: AtomicU8 = AtomicU8::new(0);
/// The cell of this hand in millivolts.
pub static CELL: AtomicU16 = AtomicU16::new(0);
/// The optics of this hand, as `studio::Info` has them.
pub static OPTICS: AtomicU8 = AtomicU8::new(0);
pub fn rule() -> Rule {
    Rule::decode(RULE.load(Acquire)).unwrap_or_default()
}
fn obey(new: Rule) {
    // The time that has passed counts for the old setting only.
    if rule().sleep != new.sleep {
        LAST_INPUT.store(now(), Release)
    }
    RULE.store(new.encode(), Release)
}

/// Where a question comes from and its answer goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Way {
    Usb(Channel),
    Air(Port),
}
const WAYS: usize = 3;
impl Way {
    fn channel(self) -> Channel {
        match self {
            Self::Usb(channel) | Self::Air(Port { channel, .. }) => channel,
        }
    }
    /// USB, Web Bluetooth, WebHID over Bluetooth. Each has both channels.
    fn number(self) -> usize {
        match self {
            Self::Usb(_) => 0,
            Self::Air(port) => 1 + usize::from(port.hid),
        }
    }
    fn place(self) -> usize {
        2 * self.number() + usize::from(self.channel() == Channel::Omnis)
    }
}

struct Shared {
    config: Config,
    id: [u8; 8],
    /// Bluetooth destinations with a pairing, by bits.
    paired: u8,
    status: ConnectionStatus,
    /// The destination for which the connection of this moment was made.
    linked: Option<u8>,
    /// The right hand is connected, and what it has said since.
    right: bool,
    health: Option<(Health, Instant)>,
    /// When Studio has last asked something, on each way where it watches.
    watched: [Option<Instant>; WAYS],
    shown: (u8, u64),
}
static SHARED: Mutex<ThreadModeRawMutex, RefCell<Option<Shared>>> = Mutex::new(RefCell::new(None));
fn with<T>(f: impl FnOnce(&mut Shared) -> T) -> T {
    SHARED.lock(|shared| {
        f(shared.borrow_mut().get_or_insert_with(|| Shared {
            config: Config::default(),
            id: [0; 8],
            paired: 0,
            status: ConnectionStatus::new(),
            linked: None,
            right: false,
            health: None,
            watched: [None; WAYS],
            shown: (0, 0),
        }))
    })
}

type Mail<T> = Signal<ThreadModeRawMutex, T>;
static QUESTIONS: Queue<ThreadModeRawMutex, (Way, Report), 4> = Queue::new();
static ANSWERS: [Mail<Report>; 2 * WAYS] = [const { Mail::new() }; 2 * WAYS];
/// What is pressed, by way. Only the latest is of interest.
static NEWS: [Mail<Report>; WAYS] = [const { Mail::new() }; WAYS];
/// There may be something for Bluetooth in the two above. Every key does this,
/// for `radio.rs` advertises only while the keyboard is in use.
static AIR: Mail<()> = Mail::new();
/// The keys go by older settings than these.
static CHANGED: Mail<()> = Mail::new();
/// And so does the flash.
static UNSAVED: Mail<()> = Mail::new();
static ORDERS: Queue<ThreadModeRawMutex, Bond, 2> = Queue::new();
/// The right hand has to be told, or asked. It has answered.
static TELL: Mail<()> = Mail::new();
static TOLD: Mail<()> = Mail::new();
static FRESH: Mail<()> = Mail::new();

/// What is to be done with a Bluetooth destination.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bond {
    Select(u8),
    /// Forget the first one. If it is not the one in use, go back to that.
    Clear(u8, Option<u8>),
}

/// Before anything else here.
pub fn start(config: Option<Config>, paired: u8, id: [u8; 8]) {
    with(|s| {
        s.config = config.unwrap_or_default();
        s.paired = paired;
        s.id = id;
        RULE.store(wanted_of(&s.config).encode(), Release)
    })
}
fn wanted_of(config: &Config) -> Rule {
    Rule {
        sleep: config.sleep(),
        chemistry: config.chemistry(),
    }
}
pub fn config() -> Config {
    with(|s| s.config.clone())
}
fn altered(config: &Config) {
    let new = wanted_of(config);
    if new != rule() {
        obey(new);
        TELL.signal(())
    }
    UNSAVED.signal(())
}

/// What the keys have to do next: take other settings if it is None.
pub async fn wanted() -> Option<Bond> {
    match select(CHANGED.wait(), ORDERS.receive()).await {
        Either::First(()) => None,
        Either::Second(bond) => Some(bond),
    }
}
/// A key has changed the system that the shortcuts are for.
pub fn set_os(os: Os) {
    with(|s| {
        if s.config.set_os(os) {
            altered(&s.config)
        }
    })
}
/// The state of the keys, after every change. Studio gets it while it
/// watches. A page that is closed over WebHID says nothing, but an open one
/// asks something every 15 s, or once a minute in the background. So after
/// three minutes without a question nobody is looking.
pub fn live(layer: u8, down: u64) {
    with(|s| {
        if replace(&mut s.shown, (layer, down)) == (layer, down) {
            return;
        }
        AIR.signal(());
        for (way, asked) in s.watched.iter().enumerate() {
            if asked.is_some_and(|t| t.elapsed() < Duration::from_secs(180)) {
                NEWS[way].signal(pressed(layer, down))
            }
        }
    })
}
/// Every change of RMK's connections, in order.
pub fn connections(status: ConnectionStatus) {
    if !matches!(status.usb, UsbState::Configured | UsbState::Suspended) {
        gone(Way::Usb(Channel::Omnis))
    }
    with(|s| {
        // On its way to another destination RMK names the new one while the
        // old one is still connected. So only the moment of connecting says
        // which of them has a pairing.
        let (was, is) = (s.status.ble.state, status.ble.state);
        if is != BleState::Connected {
            s.linked = None
        } else if was != BleState::Connected {
            s.linked = Some(status.ble.profile);
            s.paired |= 1 << status.ble.profile
        }
        s.status = status
    })
}
/// This destination has just been told to forget its pairing.
pub fn cleared(profile: u8) {
    with(|s| s.paired &= !(1 << profile))
}
pub fn right_hand(connected: bool) {
    with(|s| {
        s.right = connected;
        s.health = None
    });
    TELL.signal(())
}
pub fn right_health(health: Health) {
    with(|s| s.health = Some((health, Instant::now())));
    TOLD.signal(());
    FRESH.signal(())
}
/// Nobody is there any more on this way, whatever the channel, and what was
/// not sent is for nobody.
pub fn gone(way: Way) {
    let n = way.number();
    with(|s| s.watched[n] = None);
    for mail in [&NEWS[n], &ANSWERS[2 * n], &ANSWERS[2 * n + 1]] {
        mail.reset()
    }
}

pub async fn ask(way: Way, report: Report) {
    QUESTIONS.send((way, report)).await
}
/// The same where nothing can wait. Without room the question is lost, and
/// Studio asks again.
pub fn try_ask(way: Way, report: Report) {
    let _ = QUESTIONS.try_send((way, report));
}
/// The next report for this channel of the cable.
pub async fn for_usb(channel: Channel) -> Report {
    let way = Way::Usb(channel);
    let news = async {
        match channel {
            Channel::Omnis => NEWS[way.number()].wait().await,
            Channel::Vial => core::future::pending().await,
        }
    };
    match select(ANSWERS[way.place()].wait(), news).await {
        Either::First(report) | Either::Second(report) => report,
    }
}
/// The next ones for Bluetooth, and whether each is an answer.
pub async fn for_air(mut put: impl FnMut(Port, Report, bool)) {
    AIR.wait().await;
    for hid in [false, true] {
        for channel in [Channel::Vial, Channel::Omnis] {
            let port = Port { hid, channel };
            let way = Way::Air(port);
            if let Some(report) = ANSWERS[way.place()].try_take() {
                put(port, report, true)
            }
            if channel == Channel::Omnis
                && let Some(report) = NEWS[way.number()].try_take()
            {
                put(port, report, false)
            }
        }
    }
}

const fn number(text: &str) -> u8 {
    match u8::from_str_radix(text, 10) {
        Ok(n) => n,
        Err(_) => panic!(),
    }
}
const VERSION: [u8; 3] = [
    number(env!("CARGO_PKG_VERSION_MAJOR")),
    number(env!("CARGO_PKG_VERSION_MINOR")),
    number(env!("CARGO_PKG_VERSION_PATCH")),
];
const _: () = assert!(NUM_BLE_PROFILE == 3);
fn info(s: &Shared, way: Way) -> Info {
    let health = s.health.map(|h| h.0);
    let ble = s.status.ble;
    let slot = |i: u8| match s.paired & 1 << i != 0 {
        _ if s.linked == Some(i) => Slot::Connected,
        true => Slot::Paired,
        // The one in use waits for a new host while RMK advertises.
        false if i == ble.profile && ble.state == BleState::Advertising => Slot::Pairing,
        false => Slot::Empty,
    };
    Info {
        version: VERSION,
        // Only with its numbers: 0 mV would look like an empty cell.
        right: s.right && health.is_some(),
        wireless: matches!(way, Way::Air(_)),
        millivolts: [CELL.load(Acquire), health.map_or(0, |h| h.millivolts)],
        optical: health.map_or(0, |h| h.optical),
        profile: ble.profile,
        profiles: core::array::from_fn(|i| slot(i as u8)),
        id: s.id,
    }
}

/// Answers, one after the other. Studio waits one second for each.
pub async fn serve() -> ! {
    loop {
        let (way, mut report) = QUESTIONS.receive().await;
        // The right hand sends its numbers only when they are asked for. They
        // come within some intervals of the split link, unless it sleeps.
        let old = with(|s| {
            let old = |h: (Health, Instant)| h.1.elapsed() > Duration::from_secs(1);
            s.right && s.health.is_none_or(old)
        });
        if old && way.channel() == Channel::Omnis && asks_state(&report) {
            FRESH.reset();
            TELL.signal(());
            let _ = with_timeout(Duration::from_millis(300), FRESH.wait()).await;
        }
        let order = with(|s| {
            if let Some(asked) = &mut s.watched[way.number()] {
                *asked = Instant::now()
            }
            let info = info(s, way);
            let (changed, order) = answer(way.channel(), &mut s.config, &info, &mut report);
            if changed {
                // Whoever does this is there, and wants to see what it does.
                LAST_INPUT.store(now(), Release);
                altered(&s.config);
                CHANGED.signal(())
            }
            match order? {
                Order::Watch(on) => {
                    s.watched[way.number()] = on.then(Instant::now);
                    None
                }
                Order::Select(i) | Order::Pair(i) => Some(Bond::Select(i)),
                Order::Clear(i) => {
                    let now = s.status.ble.profile;
                    Some(Bond::Clear(i, (i != now).then_some(now)))
                }
            }
        });
        ANSWERS[way.place()].signal(report);
        if let Way::Air(_) = way {
            AIR.signal(())
        }
        if let Some(order) = order {
            // The answer first: this may end the connection that it takes.
            Timer::after_millis(150).await;
            ORDERS.send(order).await
        }
    }
}
/// Keep the right hand informed. Its answer has the number of the rule that
/// it goes by, so what is lost on the way is sent again.
pub async fn inform() -> ! {
    loop {
        TELL.wait().await;
        for wait in [100, 200, 500, 1_000, 5_000] {
            if !with(|s| s.right) {
                break;
            }
            TOLD.reset();
            let number = rule().encode();
            publish_event(LayerChangeEvent::new(number));
            let told = with_timeout(Duration::from_millis(wait), TOLD.wait()).await;
            if told.is_ok() && with(|s| s.health.is_some_and(|h| h.0.rule == number)) {
                break;
            }
        }
    }
}
/// The other end of that, on the right hand.
pub async fn follow() -> ! {
    let mut layers = LayerChangeEvent::subscriber();
    loop {
        let Some(rule) = Rule::decode(layers.next_event().await.0) else {
            continue;
        };
        obey(rule);
        let health = Health {
            millivolts: CELL.load(Acquire),
            optical: OPTICS.load(Acquire),
            rule: rule.encode(),
        };
        let mut axes = [Axis::X, Axis::Y, Axis::Z].map(|axis| AxisEvent {
            typ: AxisValType::Rel,
            axis,
            value: 0,
        });
        for (axis, value) in axes.iter_mut().zip(health.encode()) {
            axis.value = value
        }
        let device_id = DEVICE;
        publish_event_async(PointingEvent { device_id, axes }).await
    }
}
/// The settings to store, once Studio is through with a series of them.
pub async fn unsaved() -> Config {
    UNSAVED.wait().await;
    let latest = Instant::now() + Duration::from_secs(5);
    loop {
        let quiet = Instant::now() + Duration::from_millis(300);
        if with_deadline(quiet.min(latest), UNSAVED.wait())
            .await
            .is_err()
        {
            return config();
        }
    }
}
/// Store them even if none has changed.
pub fn save() {
    UNSAVED.signal(())
}
