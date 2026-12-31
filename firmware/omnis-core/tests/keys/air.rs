//! `device/src/radio.rs` with everything behind it, between a controller that
//! a host talks to and the few things that RMK's host stack does here.
use crate::{
    Desk, Q, W, board, bytes, pass,
    radio::{Radio, Raw},
    run,
    state::{self, set_ble_state},
    studio,
    types::ble::BleState,
};
use bt_hci::{
    ControllerToHostPacket, FromHciBytes, PacketKind,
    cmd::{
        Cmd, Error, SyncCmd,
        controller_baseband::Reset,
        le::{
            LeLongTermKeyRequestReply, LeSetAdvData, LeSetAdvEnable, LeSetAdvParams,
            LeSetScanResponseData,
        },
    },
    controller::{Controller, ControllerCmdSync},
    data::{AclPacket, IsoPacket, SyncPacket},
    param::{AdvKind, ConnHandle},
};
use core::{cell::Cell, sync::atomic::Ordering};
use embassy_futures::select::{Either3, select3};
use embassy_sync::{blocking_mutex::raw::NoopRawMutex, channel::Channel};
use embassy_time::{Duration, Instant, MockDriver};
use embedded_io::{ErrorKind, ErrorType};
use omnis_core::studio::pressed;
use std::{cell::RefCell, collections::VecDeque};

/// The ports of WebHID: where each takes a report, where it sends one, and
/// its switch.
const VIAL: [u16; 3] = [0x115, 0x111, 0x112];
const OMNIS: [u16; 3] = [0x125, 0x121, 0x122];

/// The controller, and the host at the other end.
struct Air {
    packets: Channel<NoopRawMutex, (PacketKind, Vec<u8>), 32>,
    /// The number of the link, if there is one, and the key of the pairing.
    link: Cell<Option<u16>>,
    key: Cell<[u8; 16]>,
    /// What the host has got: messages of ATT.
    got: RefCell<VecDeque<Vec<u8>>>,
    kind: Cell<AdvKind>,
    advertising: Cell<bool>,
}
impl Air {
    fn new() -> Self {
        Self {
            packets: Channel::new(),
            link: Cell::new(None),
            key: Cell::default(),
            got: RefCell::default(),
            kind: Cell::new(AdvKind::AdvInd),
            advertising: Cell::new(false),
        }
    }
    fn event(&self, code: u8, parameters: &[u8]) {
        let event = [&[code, parameters.len() as u8], parameters].concat();
        self.packets.try_send((PacketKind::Event, event)).unwrap()
    }
    /// The host of this pairing connects, and encrypts the link as soon as
    /// RMK has told its controller the key.
    async fn connect(&self, link: u16, key: u8) {
        self.link.set(Some(link));
        self.key.set([key; 16]);
        let [low, high] = link.to_le_bytes();
        let mut linked = [0; 19];
        linked[..5].copy_from_slice(&[0x01, 0, low, high, 1]);
        self.advertising.set(false);
        self.event(0x3e, &linked);
        self.event(0x3e, &[&[0x05, low, high][..], &[0; 10]].concat());
        self.send(&[0x02, 247, 0]);
        pass(5).await;
        assert_eq!(self.got.borrow_mut().pop_front(), Some(vec![0x03, 247, 0]))
    }
    async fn disconnect(&self) {
        let [low, high] = self.link.take().unwrap().to_le_bytes();
        self.event(0x05, &[0, low, high, 0x13]);
        pass(5).await;
        self.got.take();
    }
    fn send(&self, message: &[u8]) {
        let len = message.len() as u16;
        let head = self.link.get().unwrap() | 0x2000;
        let head = [head, len + 4, len, 4].map(u16::to_le_bytes).concat();
        let packet = (PacketKind::AclData, [&head, message].concat());
        self.packets.try_send(packet).unwrap()
    }
    /// The answer to a request.
    async fn ask(&self, op: u8, handle: u16, data: &[u8]) -> Vec<u8> {
        self.send(&[&[op][..], &handle.to_le_bytes(), data].concat());
        pass(5).await;
        self.got.borrow_mut().pop_front().expect("an answer")
    }
    /// Whether the keyboard would send reports of these ports, as the host
    /// reads it.
    async fn switches(&self) -> [u8; 2] {
        let vial = self.ask(0x0a, VIAL[2], &[]).await;
        let omnis = self.ask(0x0a, OMNIS[2], &[]).await;
        assert_eq!([vial[0], omnis[0]], [0x0b; 2]);
        [vial[1], omnis[1]]
    }
    async fn switch(&self, port: [u16; 3], on: bool) {
        let answer = self.ask(0x12, port[2], &[on.into(), 0]).await;
        assert_eq!(answer, [0x13])
    }
    /// Studio writes a report and does not wait for anything.
    fn question(&self, port: [u16; 3], start: &[u8]) {
        let head = [&[0x52][..], &port[0].to_le_bytes()].concat();
        self.send(&[&head[..], &bytes(start)].concat())
    }
    /// The reports of this port that the host has got since the last time.
    fn reports(&self, port: [u16; 3]) -> Vec<Vec<u8>> {
        let mut reports = Vec::new();
        self.got.borrow_mut().retain(|message| {
            let mine = message[0] == 0x1b && message[1..3] == port[1].to_le_bytes();
            if mine {
                reports.push(message[3..].to_vec())
            }
            !mine
        });
        reports
    }
    /// Whether it can be found while it is connected. Nobody may connect.
    fn found(&self) -> bool {
        assert!(!self.advertising.get() || self.kind.get() == AdvKind::AdvScanInd);
        self.advertising.get()
    }
}
impl ErrorType for &Air {
    type Error = ErrorKind;
}
impl Raw for &Air {
    async fn get(&self, buffer: &mut [u8]) -> Result<PacketKind, ErrorKind> {
        let (kind, packet) = self.packets.receive().await;
        buffer[..packet.len()].copy_from_slice(&packet);
        Ok(kind)
    }
    /// It is with the host at once.
    fn put(&self, packet: &[u8]) -> Result<(), ErrorKind> {
        let half = |at: usize| u16::from_le_bytes([packet[at], packet[at + 1]]);
        let link = half(0) & 0x0fff;
        if self.link.get() == Some(link) {
            assert_eq!(half(6), 4);
            let message = packet[8..][..half(4).into()].to_vec();
            self.got.borrow_mut().push_back(message);
            let [low, high] = link.to_le_bytes();
            self.event(0x13, &[1, low, high, 1, 0])
        }
        Ok(())
    }
    async fn attend(&self, _: ConnHandle, _: bool) {}
}
impl Controller for &Air {
    type Buffer<'a> = ();
    fn alloc_buf(&self) -> Result<(), ErrorKind> {
        unreachable!()
    }
    async fn write_acl_data(&self, _: &AclPacket<'_>) -> Result<(), ErrorKind> {
        unreachable!()
    }
    async fn write_sync_data(&self, _: &SyncPacket<'_>) -> Result<(), ErrorKind> {
        unreachable!()
    }
    async fn write_iso_data(&self, _: &IsoPacket<'_>) -> Result<(), ErrorKind> {
        unreachable!()
    }
    async fn read<'a>(
        &self,
        _: &'a mut Self::Buffer<'_>,
    ) -> Result<ControllerToHostPacket<'a>, ErrorKind> {
        unreachable!()
    }
}
macro_rules! commands {
    ($($command:ident: |$air:ident, $params:ident| $body:expr;)*) => {$(
        impl ControllerCmdSync<$command> for &Air {
            async fn exec(
                &self,
                command: &$command,
            ) -> Result<<$command as SyncCmd>::Return, Error<ErrorKind>> {
                let ($air, $params) = (self, command.params());
                Ok($body)
            }
        }
    )*};
}
commands! {
    Reset: |air, _none| air.advertising.set(false);
    LeSetAdvParams: |air, p| air.kind.set(p.adv_kind);
    LeSetAdvData: |_air, _data| ();
    LeSetScanResponseData: |_air, _data| ();
    LeSetAdvEnable: |air, on| air.advertising.set(*on);
    LeLongTermKeyRequestReply: |air, p| {
        assert_eq!(p.long_term_key, air.key.get());
        let link = p.handle;
        let [low, high] = link.raw().to_le_bytes();
        air.event(0x08, &[0, low, high, 1]);
        link
    };
}

/// What RMK does with what it gets.
async fn rmk(radio: &Radio<&Air>, air: &Air) {
    radio.exec(&Reset::new()).await.unwrap();
    let mut buffer = radio.alloc_buf().unwrap();
    loop {
        let kind = radio.read(&mut buffer).await.unwrap().kind();
        match (kind, buffer) {
            // The key of the pairing.
            (PacketKind::Event, [0x3e, _, 0x05, low, high, ..]) => {
                let link = ConnHandle::new(u16::from_le_bytes([low, high]));
                let command = LeLongTermKeyRequestReply::new(link, air.key.get());
                radio.exec(&command).await.unwrap();
            }
            (PacketKind::Event, [0x08, ..]) => set_ble_state(BleState::Connected),
            (PacketKind::Event, [0x05, ..]) => set_ble_state(BleState::Advertising),
            // The size of the packets.
            (PacketKind::AclData, [low, high, _, _, _, _, 4, 0, 0x02, ..]) => {
                let link = u16::from_le_bytes([low, high]) & 0x0fff;
                let head = [link, 7, 3, 4].map(u16::to_le_bytes).concat();
                let packet = [&head[..], &[0x03, 247, 0]].concat();
                let packet = AclPacket::from_hci_bytes_complete(&packet).unwrap();
                radio.write_acl_data(&packet).await.unwrap()
            }
            _ => (),
        }
    }
}
/// The rest of the keyboard with this radio.
fn on_air(script: impl AsyncFnOnce(&Desk, &Air) + Send + 'static) {
    run(async |desk| {
        let air = Air::new();
        let radio = Radio::new(&air);
        // As `power.rs` does it while there is USB: no sleep.
        let power = async {
            loop {
                board::LAST_INPUT.store(board::now(), Ordering::Release);
                pass(1).await
            }
        };
        let done = select3(rmk(&radio, &air), power, script(desk, &air)).await;
        assert!(matches!(done, Either3::Third(())))
    })
}

/// Which system the shortcuts are for. Anybody may ask that at any time.
const VERSION: [u8; 3] = [0x81, 0, 2];
const WATCH: [u8; 4] = [0x16, 0, 1, 1];
const STATE: [u8; 3] = [0x90, 0, 26];

/// The switches of the host are off until it says so, and the keyboard keeps
/// to what it says of them: for as long as the pairing lasts, through a
/// restart, and no longer.
#[test]
fn the_switches_of_a_host_come_back_with_its_pairing() {
    on_air(async |desk, air| {
        let answered = async || {
            air.question(OMNIS, &VERSION);
            air.question(VIAL, &[0x04, 0, 2, 0]);
            pass(20).await;
            [VIAL, OMNIS].map(|port| air.reports(port).len() as u8)
        };
        let check = async |on: [u8; 2]| {
            assert_eq!(air.switches().await, on);
            assert_eq!(answered().await, on)
        };
        let saved = || studio::contents().bonds;
        assert_eq!(saved(), Default::default());
        // The first time: nothing, and that is worth remembering, too. The
        // record of it tells the next version that RMK's pairings are good.
        state::switch(|_| 0);
        air.connect(0x10, 1).await;
        check([0, 0]).await;
        assert_ne!(saved(), Default::default());
        air.switch(OMNIS, true).await;
        check([0, 1]).await;
        // Another host, at another destination, begins from the start.
        air.disconnect().await;
        state::switch(|_| 2);
        air.connect(0x11, 2).await;
        check([0, 0]).await;
        air.switch(VIAL, true).await;
        air.switch(OMNIS, true).await;
        check([1, 1]).await;
        air.switch(OMNIS, false).await;
        check([1, 0]).await;
        // Both come back without a word about it, and nothing is stored.
        let before = saved();
        studio::unsaved().await;
        for round in 0..3 {
            for (slot, key, on) in [(0, 1, [0, 1]), (2, 2, [1, 0])] {
                air.disconnect().await;
                state::switch(|_| slot);
                air.connect(0x12 + round, key).await;
                check(on).await
            }
        }
        assert_eq!(saved(), before);
        let idle = embassy_time::with_timeout(Duration::from_secs(1), studio::unsaved());
        assert!(idle.await.is_err());
        // The keyboard is switched off and on, with what is in the flash.
        air.disconnect().await;
        let contents = studio::contents();
        studio::start(None, None, [7; 8]);
        studio::start(Some(contents), Some(0b111), [7; 8]);
        air.connect(0x13, 2).await;
        check([1, 0]).await;
        // It has to forget this one, whether that is there or not.
        studio::cleared(2);
        air.disconnect().await;
        studio::cleared(0);
        assert_eq!(saved(), Default::default());
        for (slot, key) in [(2, 2), (0, 1)] {
            state::switch(|_| slot);
            air.connect(0x14, key).await;
            check([0, 0]).await;
            air.disconnect().await
        }
        // The pairings of RMK are gone or unknown at the start.
        state::switch(|_| 0);
        air.connect(0x15, 1).await;
        air.switch(OMNIS, true).await;
        air.disconnect().await;
        let contents = studio::contents();
        for paired in [None, Some(0b110)] {
            studio::start(Some(contents.clone()), paired, [7; 8]);
            assert!(studio::contents().bonds != contents.bonds);
            air.connect(0x16, 1).await;
            check([0, 0]).await;
            air.disconnect().await
        }
        desk.key(W, true);
        desk.key(W, false);
        pass(20).await
    })
}

/// A connection ends while its questions wait for the right hand, which
/// sleeps. The next one, a moment later, is told and sent nothing of it.
#[test]
fn a_link_that_has_ended_leaves_nothing_to_the_next() {
    on_air(async |desk, air| {
        crate::publish_event(crate::PeripheralConnectedEvent {
            id: 0,
            connected: true,
        });
        desk.asleep.set(true);
        pass(20).await;
        state::switch(|_| 0);
        for wait in [0, 1, 150, 270] {
            air.connect(0x10, 1).await;
            air.switch(OMNIS, true).await;
            air.switch(VIAL, true).await;
            let key = studio::config().key(0, 0);
            pass(1_500).await;
            air.got.take();
            air.question(OMNIS, &STATE);
            air.question(OMNIS, &WATCH);
            air.question(VIAL, &[0x05, 0, 2, 0, 0, 0x2a]);
            pass(wait).await;
            air.disconnect().await;
            // The same number again, and the same host: only the link is new.
            air.connect(0x10, 1).await;
            assert_eq!(air.switches().await, [1, 1]);
            pass(1_000).await;
            assert_eq!(air.reports(OMNIS), [[0; 32]; 0], "{wait}");
            assert_eq!(air.reports(VIAL), [[0; 32]; 0]);
            assert_eq!(studio::config().key(0, 0), key);
            // Nobody watches the keys here.
            desk.key(W, true);
            pass(20).await;
            desk.key(W, false);
            pass(20).await;
            assert_eq!(air.reports(OMNIS), [[0; 32]; 0], "{wait}");
            // What this one asks is as good as ever.
            air.question(OMNIS, &WATCH);
            pass(20).await;
            assert_eq!(air.reports(OMNIS), [bytes(&WATCH[..3])]);
            desk.key(W, true);
            pass(20).await;
            assert_eq!(air.reports(OMNIS), [pressed(0, 1 << W)]);
            desk.key(W, false);
            pass(20).await;
            air.disconnect().await
        }
        desk.asleep.set(false)
    })
}

/// Studio finds the keyboard for 5 minutes after somebody has used it. The
/// cable keeps it awake, but that is no use of it.
#[test]
fn nobody_finds_a_keyboard_that_nobody_has_used_for_five_minutes() {
    on_air(async |desk, air| {
        let press = async || {
            desk.key(Q, true);
            pass(20).await;
            desk.key(Q, false);
            pass(20).await;
            Instant::now()
        };
        let mut last = press().await;
        assert!(!air.found());
        air.connect(0x10, 1).await;
        assert!(air.found());
        for ball in [false, true, false] {
            let until = |s: u64, last: Instant| last + Duration::from_secs(s);
            embassy_time::Timer::at(until(299, last)).await;
            assert!(air.found());
            embassy_time::Timer::at(until(301, last)).await;
            assert!(!air.found(), "{ball}");
            // Studio alone does not start it again, whatever it changes.
            for code in 0x1e..0x21 {
                let before = studio::config();
                air.question(OMNIS, &STATE);
                air.question(VIAL, &[0x05, 0, 2, 0, 0, code]);
                pass(20_000).await;
                assert!(studio::config() != before);
                assert!(!air.found())
            }
            // Nor does the clock of the power task, which goes round in 72
            // minutes.
            MockDriver::get().advance(Duration::from_micros(1 << 32) - Duration::from_secs(200));
            for _ in 0..30 {
                pass(1_000).await;
                assert!(!air.found())
            }
            // The next key or turn of the ball does.
            if ball {
                desk.roll();
                pass(20).await;
                last = Instant::now()
            } else {
                last = press().await
            }
            assert!(air.found())
        }
        // It ends with the connection, for RMK is the one to advertise then.
        air.disconnect().await;
        assert!(!air.found())
    })
}
