//! The settings of Studio in use, whoever asks for them. The cable and
//! Bluetooth both put their questions into one queue, so there is one answer
//! at a time and one set of settings. What the right hand needs of them goes
//! there over RMK's split link.
use crate::board::{LAST_INPUT, now};
use core::{
    cell::{Cell, RefCell},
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
    bonds::{Bond as Host, Bonds, Mark},
    config::Config,
    gatt::Port,
    input::Os,
    link::{DEVICE, Health, Rule},
    store::Contents,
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

/// When somebody has last used a key, the drum or the ball. The start counts
/// as the first time. `LAST_INPUT`, which decides when to go to sleep, also
/// moves on while there is USB.
static TOUCHED: Mutex<ThreadModeRawMutex, Cell<Instant>> = Mutex::new(Cell::new(Instant::MIN));
/// Bluetooth advertises for this long after that: Studio is open on the
/// computer that is being used.
pub const NEAR: Duration = Duration::from_secs(300);
pub fn touched() {
    LAST_INPUT.store(now(), Release);
    let before = TOUCHED.lock(|t| t.replace(Instant::now()));
    if before.elapsed() >= NEAR {
        AIR.signal(())
    }
}
/// Until when Bluetooth advertises, or None if that is over.
pub fn near() -> Option<Instant> {
    Some(TOUCHED.lock(Cell::get) + NEAR).filter(|&end| end > Instant::now())
}

/// Where a question comes from and its answer goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Way {
    Usb(Channel),
    Air(Port),
}
const WAYS: usize = 3;
/// What the ways go over.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Link {
    Usb,
    Air,
}
impl Way {
    fn link(self) -> Link {
        match self {
            Self::Usb(_) => Link::Usb,
            Self::Air(_) => Link::Air,
        }
    }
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
    /// And which reports each of them wants.
    bonds: Bonds,
    /// How many connections of each `Link` have ended. What was asked over an
    /// earlier one has no effect on the next, and its answer is for nobody.
    ended: [u32; 2],
    status: ConnectionStatus,
    /// The destination for which the connection of this moment was made.
    linked: Option<u8>,
    /// The host at the other end of it, once the connection is encrypted.
    host: Option<Host>,
    /// The right hand is connected, and what it has said since.
    right: bool,
    health: Option<(Health, Instant)>,
    /// When Studio has last asked something, on each way where it watches. See
    /// `watches`.
    watched: [Option<Instant>; WAYS],
    shown: (u8, u64),
}
impl Shared {
    fn ended(&self, link: Link) -> u32 {
        self.ended[link as usize]
    }
    /// RMK says to which destination the connection belongs, and the
    /// controller which host it is. With both, remember what it wants.
    fn settle(&mut self) {
        if let (Some(i), Some(host)) = (self.linked, self.host)
            && self.bonds.set(i, Some(host))
        {
            UNSAVED.signal(())
        }
    }
    /// A page that is closed over WebHID says nothing, but an open one asks
    /// something every 15 s, or once a minute in the background. So after
    /// three minutes without a question nobody is looking.
    fn watches(&self, way: usize) -> bool {
        self.watched[way].is_some_and(|t| t.elapsed() < Duration::from_secs(180))
    }
    /// Studio has just said so. What still waits to be told is out of date
    /// then, unless it goes on watching.
    fn watch(&mut self, way: usize, on: bool) {
        if !on || !self.watches(way) {
            NEWS[way].signal(None)
        }
        self.watched[way] = on.then(Instant::now)
    }
}
static SHARED: Mutex<ThreadModeRawMutex, RefCell<Option<Shared>>> = Mutex::new(RefCell::new(None));
fn with<T>(f: impl FnOnce(&mut Shared) -> T) -> T {
    SHARED.lock(|shared| {
        f(shared.borrow_mut().get_or_insert_with(|| Shared {
            config: Config::default(),
            id: [0; 8],
            paired: 0,
            bonds: Bonds::default(),
            ended: [0; 2],
            status: ConnectionStatus::new(),
            linked: None,
            host: None,
            right: false,
            health: None,
            watched: [None; WAYS],
            shown: (0, 0),
        }))
    })
}

type Mail<T> = Signal<ThreadModeRawMutex, T>;
struct Question {
    way: Way,
    /// Of its link, when it came in.
    ended: u32,
    report: Report,
}
impl Question {
    fn new(way: Way, report: Report) -> Self {
        let ended = with(|s| s.ended(way.link()));
        Self { way, ended, report }
    }
    /// The connection that it came over is still there.
    fn counts(&self, s: &Shared) -> bool {
        s.ended(self.way.link()) == self.ended
    }
}
static QUESTIONS: Queue<ThreadModeRawMutex, Question, 4> = Queue::new();
/// An answer, and the order that it is for. The two stay together until the
/// controller or the cable has taken the answer. If it gets lost before, so
/// does the order.
type Answer = (Report, Option<Order>);
static ANSWERS: [Mail<Answer>; 2 * WAYS] = [const { Mail::new() }; 2 * WAYS];
/// The orders whose answer is out, and since when. There is always room: on
/// each way one answer with an order can wait here and one more in `usb.rs` or
/// the tunnel, and `serve` adds the next one only after this was empty.
static ANSWERED: Queue<ThreadModeRawMutex, (Order, Instant), { 2 * WAYS + 1 }> = Queue::new();
/// The time that an answer has to get to its host.
const ARRIVAL: Duration = Duration::from_millis(150);
/// What is pressed, by way. Only the latest is of interest, and None takes back
/// what may still wait after this.
static NEWS: [Mail<Option<Report>>; WAYS] = [const { Mail::new() }; WAYS];
/// There may be something for Bluetooth in the two above, or it has to
/// advertise again.
static AIR: Mail<()> = Mail::new();
/// The keys go by older settings than these.
static CHANGED: Mail<()> = Mail::new();
/// And so does the flash, or the hosts want other reports than it says.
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

/// Before anything else here. `paired`: the destinations with a pairing, if
/// that is known. Else the old ones may be gone, and what they wanted, too.
pub fn start(saved: Option<Contents>, paired: Option<u8>, id: [u8; 8]) {
    with(|s| {
        Contents {
            config: s.config,
            bonds: s.bonds,
        } = saved.unwrap_or_default();
        s.paired = paired.unwrap_or(0);
        s.bonds.retain(s.paired);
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
/// What the flash should have.
pub fn contents() -> Contents {
    with(|s| Contents {
        config: s.config.clone(),
        bonds: s.bonds.clone(),
    })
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
/// watches.
pub fn live(layer: u8, down: u64) {
    with(|s| {
        if replace(&mut s.shown, (layer, down)) == (layer, down) {
            return;
        }
        AIR.signal(());
        for way in (0..WAYS).filter(|&way| s.watches(way)) {
            NEWS[way].signal(Some(pressed(layer, down)))
        }
    })
}
/// Every change of RMK's connections, in order.
pub fn connections(status: ConnectionStatus) {
    if !matches!(status.usb, UsbState::Configured | UsbState::Suspended) {
        gone(Link::Usb)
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
            s.paired |= 1 << status.ble.profile;
            s.settle()
        }
        s.status = status
    })
}
/// This destination has just been told to forget its pairing.
pub fn cleared(profile: u8) {
    with(|s| {
        s.paired &= !(1 << profile);
        if s.linked == Some(profile) {
            s.host = None
        }
        if s.bonds.set(profile, None) {
            UNSAVED.signal(())
        }
    })
}
/// The connection over Bluetooth is encrypted, with the key of this pairing.
/// The ports whose reports its host wants, by bits.
pub fn encrypted(mark: Mark) -> u8 {
    with(|s| {
        // A pairing anew over the same connection takes nothing back.
        let wanted = s.bonds.find(mark).or(s.host).map_or(0, |h| h.wanted);
        s.host = Some(Host { mark, wanted });
        s.settle();
        wanted
    })
}
/// That host has changed its mind.
pub fn subscribed(wanted: u8) {
    with(|s| {
        if let Some(host) = &mut s.host {
            host.wanted = wanted;
            s.settle()
        }
    })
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
/// This connection has ended. What was asked over it, is still on its way or
/// was not sent is for nobody, whoever comes next.
pub fn gone(link: Link) {
    let ways = match link {
        Link::Usb => 0..1,
        Link::Air => 1..WAYS,
    };
    with(|s| {
        let ended = &mut s.ended[link as usize];
        *ended = ended.wrapping_add(1);
        s.watched[ways.clone()].fill(None);
        if link == Link::Air {
            s.linked = None;
            s.host = None
        }
    });
    ANSWERS[2 * ways.start..2 * ways.end]
        .iter()
        .for_each(Mail::reset);
    NEWS[ways].iter().for_each(Mail::reset)
}

/// To be called before the next connection can begin. Only the waiting for
/// room may take longer.
pub async fn ask(way: Way, report: Report) {
    let question = Question::new(way, report);
    QUESTIONS.send(question).await
}
/// The same where nothing can wait. Without room the question is lost, and
/// Studio asks again.
pub fn try_ask(way: Way, report: Report) {
    let _ = QUESTIONS.try_send(Question::new(way, report));
}
/// Give the next report for this channel to the cable. `write` says whether the
/// cable has taken it.
pub async fn to_usb(channel: Channel, write: impl AsyncFnOnce(&Report) -> bool) {
    let way = Way::Usb(channel);
    let news = async {
        loop {
            match channel {
                Channel::Omnis => {
                    let report = NEWS[way.number()].wait().await;
                    if let Some(report) = report.filter(|_| with(|s| s.watches(way.number()))) {
                        return report;
                    }
                }
                Channel::Vial => core::future::pending().await,
            }
        }
    };
    let (report, order) = match select(ANSWERS[way.place()].wait(), news).await {
        Either::First(answer) => answer,
        Either::Second(report) => (report, None),
    };
    let ended = || with(|s| s.ended(way.link()));
    let before = ended();
    let taken = write(&report).await;
    // Another connection by now would mean that the host may not have it.
    if let Some(order) = order
        && taken
        && ended() == before
    {
        answered(order)
    }
}
/// What there is for a port of Bluetooth.
pub enum Message {
    Answer(Report, Option<Order>),
    /// As in `NEWS`.
    News(Option<Report>),
}
/// The next ones for Bluetooth.
pub async fn for_air(mut put: impl FnMut(Port, Message)) {
    AIR.wait().await;
    for hid in [false, true] {
        for channel in [Channel::Vial, Channel::Omnis] {
            let port = Port { hid, channel };
            let way = Way::Air(port);
            if let Some((report, order)) = ANSWERS[way.place()].try_take() {
                put(port, Message::Answer(report, order))
            }
            if channel == Channel::Omnis
                && let Some(report) = NEWS[way.number()].try_take()
            {
                put(port, Message::News(report))
            }
        }
    }
}
/// The ports of Bluetooth on which Studio watches the keys right now, by bits.
pub fn watched() -> u8 {
    let channel = Channel::Omnis;
    let ports = [false, true].map(|hid| Port { hid, channel });
    with(|s| {
        let watched = ports.iter().filter(|&&p| s.watches(Way::Air(p).number()));
        watched.fold(0, |all, p| all | p.bit())
    })
}
/// The answer to this order is out. From now on it stands, even if the host is
/// quicker to end the connection.
pub fn answered(order: Order) {
    let _ = ANSWERED.try_send((order, Instant::now()));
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

/// Answers and orders, one after the other. Studio waits one second for each
/// answer.
pub async fn serve() -> ! {
    loop {
        match select(ANSWERED.receive(), QUESTIONS.receive()).await {
            Either::First((order, since)) => {
                // The answer first: this may end the connection that it takes.
                Timer::at(since + ARRIVAL).await;
                let bond = match order {
                    Order::Select(i) | Order::Pair(i) => Bond::Select(i),
                    Order::Clear(i) => {
                        let now = with(|s| s.status.ble.profile);
                        Bond::Clear(i, (i != now).then_some(now))
                    }
                    // `respond` does it.
                    Order::Watch(_) => continue,
                };
                ORDERS.send(bond).await
            }
            Either::Second(question) => {
                if respond(question).await {
                    // The next answer must not take its place meanwhile.
                    Timer::after(ARRIVAL).await
                }
            }
        }
    }
}
/// Whether the answer is on its way with an order. A question whose connection
/// has ended in the meantime changes nothing.
async fn respond(question: Question) -> bool {
    let (way, mut report) = (question.way, question.report);
    // The right hand sends its numbers only when they are asked for. They
    // come within some intervals of the split link, unless it sleeps.
    let old = with(|s| {
        let old = |h: (Health, Instant)| h.1.elapsed() > Duration::from_secs(1);
        question.counts(s) && s.right && s.health.is_none_or(old)
    });
    if old && way.channel() == Channel::Omnis && asks_state(&report) {
        FRESH.reset();
        TELL.signal(());
        let _ = with_timeout(Duration::from_millis(300), FRESH.wait()).await;
    }
    // From here to the answer nothing else runs, so the connection cannot
    // end in between.
    with(|s| {
        if !question.counts(s) {
            return false;
        }
        if s.watched[way.number()].is_some() {
            s.watch(way.number(), true)
        }
        let info = info(s, way);
        let (changed, mut order) = answer(way.channel(), &mut s.config, &info, &mut report);
        if changed {
            // Whoever does this is there, and wants to see what it does.
            LAST_INPUT.store(now(), Release);
            altered(&s.config);
            CHANGED.signal(())
        }
        if let Some(Order::Watch(on)) = order {
            s.watch(way.number(), on);
            order = None
        }
        ANSWERS[way.place()].signal((report, order));
        if way.link() == Link::Air {
            AIR.signal(())
        }
        order.is_some()
    })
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
/// There is something new to store, and Studio is through with a series of
/// changes.
pub async fn unsaved() {
    UNSAVED.wait().await;
    let latest = Instant::now() + Duration::from_secs(5);
    loop {
        let quiet = Instant::now() + Duration::from_millis(300);
        if with_deadline(quiet.min(latest), UNSAVED.wait())
            .await
            .is_err()
        {
            return;
        }
    }
}
