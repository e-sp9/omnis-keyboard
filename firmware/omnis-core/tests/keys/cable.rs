//! `device/src/usb.rs` with everything behind it, on a USB driver that a host
//! talks to.
use crate::{
    Desk, Q, W, board, bytes, done, pass, run,
    state::{self, Profile},
    types::connection::UsbState,
    usb::Interface,
};
use core::{cell::Cell, convert::Infallible, sync::atomic::Ordering::Relaxed};
use embassy_futures::select::{Either, select};
use embassy_usb::{
    Builder, Config,
    driver::{
        Bus, ControlPipe, Direction, Driver, Endpoint, EndpointAddress, EndpointAllocError,
        EndpointError, EndpointIn, EndpointInfo, EndpointOut, EndpointType, Event, Unsupported,
    },
};
use omnis_core::studio::{Channel, Report, pressed};
use std::{cell::RefCell, collections::VecDeque};

/// The cable, and the host at the other end.
#[derive(Default)]
struct Cable {
    plugged: Cell<bool>,
    /// The host takes no report.
    busy: Cell<bool>,
    /// For the keyboard and from it, each with the interface that it is for.
    questions: RefCell<VecDeque<(usize, Report)>>,
    got: RefCell<Vec<(usize, Report)>>,
}
impl Cable {
    fn plug(&self, on: bool) {
        self.plugged.set(on);
        state::set_usb_state(match on {
            true => UsbState::Configured,
            false => UsbState::Disabled,
        })
    }
    fn ask(&self, channel: Channel, question: &[u8]) {
        let question = (channel as usize, bytes(question));
        self.questions.borrow_mut().push_back(question)
    }
    /// The next one, if it is for this interface.
    fn question(&self, interface: usize) -> Option<Report> {
        let mut questions = self.questions.borrow_mut();
        Some(questions.pop_front_if(|q| q.0 == interface)?.1)
    }
    /// What the interface of this channel has sent since the last time.
    fn reports(&self, channel: Channel) -> Vec<Report> {
        let mut reports = Vec::new();
        self.got.borrow_mut().retain(|&(from, report)| {
            let mine = from == channel as usize;
            if mine {
                reports.push(report)
            }
            !mine
        });
        reports
    }
}

/// An end point of an interface, one of each kind.
struct End {
    cable: &'static Cable,
    interface: usize,
    info: EndpointInfo,
}
impl Endpoint for End {
    fn info(&self) -> &EndpointInfo {
        &self.info
    }
    async fn wait_enabled(&mut self) {
        while !self.cable.plugged.get() {
            pass(1).await
        }
    }
}
impl EndpointIn for End {
    async fn write(&mut self, report: &[u8]) -> Result<(), EndpointError> {
        while self.cable.plugged.get() {
            if !self.cable.busy.get() {
                let report = (self.interface, report.try_into().unwrap());
                self.cable.got.borrow_mut().push(report);
                return Ok(());
            }
            pass(1).await
        }
        Err(EndpointError::Disabled)
    }
}
impl EndpointOut for End {
    async fn read(&mut self, report: &mut [u8]) -> Result<usize, EndpointError> {
        while self.cable.plugged.get() {
            if let Some(question) = self.cable.question(self.interface) {
                report.copy_from_slice(&question);
                return Ok(question.len());
            }
            pass(1).await
        }
        Err(EndpointError::Disabled)
    }
}
/// Only the end points are of interest here.
struct Wires {
    cable: &'static Cable,
    ends: usize,
}
impl Wires {
    fn end(&mut self, ep_type: EndpointType, max_packet_size: u16, direction: Direction) -> End {
        let interface = self.ends / 2;
        self.ends += 1;
        let info = EndpointInfo {
            addr: EndpointAddress::from_parts(1 + interface, direction),
            ep_type,
            max_packet_size,
            interval_ms: 1,
        };
        End {
            cable: self.cable,
            interface,
            info,
        }
    }
}
impl Driver<'static> for Wires {
    type EndpointOut = End;
    type EndpointIn = End;
    type ControlPipe = Nothing;
    type Bus = Nothing;
    fn alloc_endpoint_out(
        &mut self,
        kind: EndpointType,
        _: Option<EndpointAddress>,
        size: u16,
        _: u8,
    ) -> Result<End, EndpointAllocError> {
        Ok(self.end(kind, size, Direction::Out))
    }
    fn alloc_endpoint_in(
        &mut self,
        kind: EndpointType,
        _: Option<EndpointAddress>,
        size: u16,
        _: u8,
    ) -> Result<End, EndpointAllocError> {
        Ok(self.end(kind, size, Direction::In))
    }
    fn start(self, _: u16) -> (Nothing, Nothing) {
        unreachable!()
    }
}
struct Nothing(Infallible);
impl Bus for Nothing {
    async fn enable(&mut self) {}
    async fn disable(&mut self) {}
    async fn poll(&mut self) -> Event {
        match self.0 {}
    }
    fn endpoint_set_enabled(&mut self, _: EndpointAddress, _: bool) {}
    fn endpoint_set_stalled(&mut self, _: EndpointAddress, _: bool) {}
    fn endpoint_is_stalled(&mut self, _: EndpointAddress) -> bool {
        match self.0 {}
    }
    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        match self.0 {}
    }
}
impl ControlPipe for Nothing {
    fn max_packet_size(&self) -> usize {
        match self.0 {}
    }
    async fn setup(&mut self) -> [u8; 8] {
        match self.0 {}
    }
    async fn data_out(&mut self, _: &mut [u8], _: bool, _: bool) -> Result<usize, EndpointError> {
        match self.0 {}
    }
    async fn data_in(&mut self, _: &[u8], _: bool, _: bool) -> Result<(), EndpointError> {
        match self.0 {}
    }
    async fn accept(&mut self) {}
    async fn reject(&mut self) {}
    async fn accept_set_address(&mut self, _: u8) {}
}

/// Another destination, which waits for a computer.
const SELECT: [u8; 5] = [0x11, 0, 2, 1, 2];
const VERSION: [u8; 3] = [0x81, 0, 2];
const WATCH: [u8; 4] = [0x16, 0, 1, 1];
const STOP: [u8; 4] = [0x16, 0, 1, 0];

/// As over Bluetooth: an order needs its answer to be out, and nothing pressed
/// comes after the answer to stop.
#[test]
fn the_cable_has_to_take_an_answer_before_its_order_is_carried_out() {
    run(async |desk| {
        let cable: &'static Cable = Box::leak(Box::default());
        let buffer = || Box::leak(Box::new([0; 256]));
        let config = Config::new(0, 0);
        let wires = Wires { cable, ends: 0 };
        let mut builder = Builder::new(wires, config, buffer(), buffer(), buffer(), buffer());
        let [vial, omnis] = Interface::both(&mut builder);
        let interfaces = select(vial.run(), omnis.run());
        let done = select(interfaces, script(desk, cable)).await;
        assert!(matches!(done, Either::Second(())))
    })
}
async fn script(desk: &Desk, cable: &Cable) {
    const OMNIS: Channel = Channel::Omnis;
    let begin = async || {
        state::switch(|_| 0);
        cable.plug(true);
        pass(200).await;
        cable.got.take();
        done();
    };
    let nothing = async |why: &str| {
        pass(1_500).await;
        assert_eq!(done(), [], "{why}")
    };
    begin().await;
    // Both interfaces answer, each its own.
    cable.ask(Channel::Vial, &[0x04, 0, 2, 0]);
    cable.ask(OMNIS, &VERSION);
    pass(20).await;
    assert_eq!(cable.reports(Channel::Vial)[0][..4], [0x04, 0, 2, 0]);
    assert_eq!(cable.reports(OMNIS)[0][..3], VERSION);

    // The host has stopped reading, and the answer is given up after a second.
    cable.busy.set(true);
    cable.ask(OMNIS, &SELECT);
    nothing("never read").await;
    cable.busy.set(false);
    nothing("never read").await;
    assert!(cable.reports(OMNIS).is_empty());
    // It is pulled out before the answer is written.
    for wait in [0, 15, 200] {
        cable.busy.set(true);
        cable.ask(OMNIS, &SELECT);
        pass(wait).await;
        cable.plug(false);
        nothing("pulled out").await;
        cable.busy.set(false);
        begin().await;
        assert!(cable.reports(OMNIS).is_empty())
    }
    // So soon there again that the write has not noticed. Whatever is written
    // then has not been asked for by who gets it.
    cable.busy.set(true);
    cable.ask(OMNIS, &SELECT);
    pass(15).await;
    state::set_usb_state(UsbState::Disabled);
    pass(2).await;
    state::set_usb_state(UsbState::Configured);
    cable.busy.set(false);
    nothing("another connection").await;
    begin().await;
    // The PC sleeps, and nothing is written.
    board::ASLEEP.store(true, Relaxed);
    cable.ask(OMNIS, &SELECT);
    nothing("asleep").await;
    board::ASLEEP.store(false, Relaxed);
    assert!(cable.reports(OMNIS).is_empty());

    // Written: it is done after 150 ms, with the cable or without.
    for pulled in [false, true] {
        begin().await;
        cable.ask(OMNIS, &SELECT);
        pass(3).await;
        assert_eq!(cable.reports(OMNIS), [bytes(&SELECT[..3])]);
        if pulled {
            cable.plug(false)
        }
        pass(144).await;
        assert_eq!(done(), []);
        pass(10).await;
        assert_eq!(done(), [Profile::Switch(2)])
    }
    // Written late.
    begin().await;
    cable.busy.set(true);
    cable.ask(OMNIS, &SELECT);
    pass(700).await;
    cable.busy.set(false);
    pass(3).await;
    assert_eq!(cable.reports(OMNIS), [bytes(&SELECT[..3])]);
    pass(144).await;
    assert_eq!(done(), []);
    pass(10).await;
    assert_eq!(done(), [Profile::Switch(2)]);

    // A key is being written, and the next one waits when Studio stops.
    let press = async |k, down| {
        desk.key(k, down);
        pass(12).await
    };
    for again in [false, true] {
        begin().await;
        cable.ask(OMNIS, &WATCH);
        pass(5).await;
        assert_eq!(cable.reports(OMNIS), [bytes(&WATCH[..3])]);
        cable.busy.set(true);
        press(W, true).await;
        press(W, false).await;
        cable.ask(OMNIS, &STOP);
        if again {
            cable.ask(OMNIS, &WATCH)
        }
        pass(5).await;
        cable.busy.set(false);
        pass(20).await;
        let expected = [pressed(0, 1 << W), bytes(&STOP[..3])];
        assert_eq!(cable.reports(OMNIS), expected, "{again}");
        press(Q, true).await;
        let news = cable.reports(OMNIS);
        assert_eq!(news, vec![pressed(0, 1 << Q); again.into()]);
        press(Q, false).await;
        cable.plug(false);
        pass(20).await
    }
    // The three minutes without a question end while a key waits. The next
    // question does not bring it back.
    for late in [false, true] {
        begin().await;
        cable.ask(OMNIS, &WATCH);
        pass(179_300).await;
        cable.busy.set(true);
        press(W, true).await;
        pass(400).await;
        press(W, false).await;
        if late {
            pass(400).await;
            cable.ask(OMNIS, &VERSION);
            pass(5).await
        } else {
            pass(1_000).await
        }
        cable.busy.set(false);
        pass(20).await;
        let reports = cable.reports(OMNIS);
        let first = |report: &Report| report[0];
        let expected: &[u8] = if late { &[0x16, 0x20, 0x81] } else { &[0x16] };
        assert_eq!(reports.iter().map(first).collect::<Vec<_>>(), expected);
        cable.plug(false);
        pass(20).await
    }
}
