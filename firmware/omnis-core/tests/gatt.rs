//! The services for Studio, at the level of the packets that a Bluetooth
//! controller hands over. `Host` is the computer, and `rmk` stands for what
//! RMK's own stack would send.
use omnis_core::{
    gatt::*,
    studio::{Channel, Order, Report},
};
use std::{collections::VecDeque, mem::replace};

const LINK: u16 = 0x0011;
/// As `bluetooth.ts` of Studio has them.
const TUNNEL: [&str; 3] = [
    "966c3372-b0e9-4bf2-b44f-fe1ba942df58",
    "966c3373-b0e9-4bf2-b44f-fe1ba942df58",
    "966c3374-b0e9-4bf2-b44f-fe1ba942df58",
];
fn uuid(text: &str) -> Vec<u8> {
    let text = text.replace('-', "");
    let pairs = text.as_bytes().as_chunks::<2>().0;
    let byte = |p: &[u8; 2]| u8::from_str_radix(str::from_utf8(p).unwrap(), 16).unwrap();
    pairs.iter().rev().map(byte).collect()
}
const PORTS: [Port; 4] = [
    port(false, Channel::Vial),
    port(false, Channel::Omnis),
    port(true, Channel::Vial),
    port(true, Channel::Omnis),
];
const fn port(hid: bool, channel: Channel) -> Port {
    Port { hid, channel }
}
/// Where each port takes a report, where it sends one, and its switch.
const HANDLES: [[u16; 3]; 4] = [
    [0x102, 0x102, 0x103],
    [0x105, 0x105, 0x106],
    [0x115, 0x111, 0x112],
    [0x125, 0x121, 0x122],
];
/// How a packet starts a message: for the host, and for the controller.
const START: u16 = 0x2000;
const SENT: u16 = 0;
const MORE: u16 = 0x1000;
fn packet(link: u16, how: u16, bytes: &[u8]) -> Vec<u8> {
    let head = link | how;
    let len = bytes.len() as u16;
    [&head.to_le_bytes()[..], &len.to_le_bytes(), bytes].concat()
}
fn l2cap(channel: u16, message: &[u8]) -> Vec<u8> {
    let len = message.len() as u16;
    [&len.to_le_bytes()[..], &channel.to_le_bytes(), message].concat()
}
fn with(op: u8, handle: u16, rest: &[u8]) -> Vec<u8> {
    [&[op][..], &handle.to_le_bytes(), rest].concat()
}

#[derive(Default)]
struct Host {
    tunnel: Tunnel,
    /// The most that one packet to the keyboard holds.
    fragment: usize,
    asked: VecDeque<(Port, Report)>,
    /// The ports that it wants, as the keyboard should remember it.
    wanted: Option<u8>,
    /// The packets that RMK gets.
    rmks: Vec<Vec<u8>>,
}
impl Host {
    fn new() -> Self {
        let mut host = Self {
            fragment: 251,
            ..Self::default()
        };
        assert_eq!(host.connect(LINK), Some(Change::Linked));
        host
    }
    /// Encrypted, with room for a report in a packet, and listening.
    fn ready() -> Self {
        let mut host = Self::new();
        host.encrypt(true);
        host.mtu(247);
        for [.., switch] in HANDLES {
            assert_eq!(host.ask(&with(0x12, switch, &[1, 0])), [0x13])
        }
        assert_eq!(host.wanted, Some(0b1111));
        host
    }
    fn connect(&mut self, link: u16) -> Option<Change> {
        let [low, high] = link.to_le_bytes();
        let mut event = [0; 21];
        event[..7].copy_from_slice(&[0x3e, 19, 0x01, 0, low, high, 1]);
        self.tunnel.event(&mut event)
    }
    fn encrypt(&mut self, on: bool) -> Option<Change> {
        let [low, high] = LINK.to_le_bytes();
        self.tunnel.event(&mut [0x08, 4, 0, low, high, on.into()])
    }
    /// The host offers this much, and RMK can do 247.
    fn mtu(&mut self, mtu: u16) {
        assert_eq!(self.send(&with(0x02, mtu, &[])), [false]);
        assert_eq!(self.rmk(&with(0x03, 247, &[])), with(0x03, 247, &[]))
    }
    /// A message to the keyboard, and for each packet of it whether it stays
    /// away from RMK.
    fn send(&mut self, message: &[u8]) -> Vec<bool> {
        let mut taken = Vec::new();
        for (i, part) in l2cap(4, message).chunks(self.fragment).enumerate() {
            taken.push(self.fragment(i == 0, part))
        }
        taken
    }
    fn fragment(&mut self, first: bool, part: &[u8]) -> bool {
        let mut buffer = [0xee; 259];
        let whole = packet(LINK, if first { START } else { MORE }, part);
        buffer[..whole.len()].copy_from_slice(&whole);
        let (ours, heard) = self.tunnel.hear(&mut buffer);
        match heard {
            Some(Heard::Question(port, report)) => self.asked.push_back((port, report)),
            Some(Heard::Wanted(ports)) => self.wanted = Some(ports),
            None => (),
        }
        if !ours {
            let len = u16::from_le_bytes([buffer[2], buffer[3]]);
            self.rmks.push(buffer[..4 + usize::from(len)].to_vec())
        }
        ours
    }
    /// What RMK makes of the packets that it has got: the only message.
    fn message(&mut self) -> Vec<u8> {
        let mut all = Vec::new();
        for (i, packet) in self.rmks.drain(..).enumerate() {
            let head = u16::from_le_bytes([packet[0], packet[1]]);
            assert_eq!(head, LINK | if i == 0 { START } else { MORE });
            all.extend_from_slice(&packet[4..])
        }
        let len = usize::from(u16::from_le_bytes([all[0], all[1]]));
        assert_eq!((len, &all[2..4]), (all.len() - 4, &[4, 0][..]));
        all.split_off(4)
    }
    /// Whatever goes out now, without the heads.
    fn due(&mut self) -> Option<Vec<u8>> {
        let sent = self.tunnel.due()?.bytes().to_vec();
        let message = &sent[8..];
        assert_eq!(sent, packet(LINK, SENT, &l2cap(4, message))[..]);
        Some(message.to_vec())
    }
    /// The controller has sent so many. How many of them RMK hears of.
    fn completed(&mut self, n: u16) -> u16 {
        let [low, high] = LINK.to_le_bytes();
        let [n0, n1] = n.to_le_bytes();
        let mut event = [0x13, 5, 1, low, high, n0, n1];
        assert_eq!(self.tunnel.event(&mut event), None);
        assert_eq!(event[..5], [0x13, 5, 1, low, high]);
        u16::from_le_bytes([event[5], event[6]])
    }
    /// A question to this server and its answer.
    fn ask(&mut self, message: &[u8]) -> Vec<u8> {
        assert!(self.send(message).iter().all(|&ours| ours), "{message:x?}");
        let answer = self.due().expect("an answer");
        assert_eq!(self.completed(1), 0);
        assert!(self.due().is_none());
        answer
    }
    /// The error to this question.
    fn error(&mut self, message: &[u8]) -> u8 {
        let answer = self.ask(message);
        assert_eq!(answer[..4], [0x01, message[0], message[1], message[2]]);
        assert_eq!(answer.len(), 5);
        answer[4]
    }
    /// A message from RMK, and what the host gets of it.
    fn rmk(&mut self, message: &[u8]) -> Vec<u8> {
        let sent = self.pass(message);
        assert_eq!(self.completed(1), 1);
        sent
    }
    fn pass(&mut self, message: &[u8]) -> Vec<u8> {
        let whole = packet(LINK, SENT, &l2cap(4, message));
        let mut buffer = [0; PACKET];
        buffer[..whole.len()].copy_from_slice(&whole);
        self.tunnel.pass(&mut buffer);
        let len = usize::from(u16::from_le_bytes([buffer[4], buffer[5]]));
        assert_eq!(
            buffer[..8],
            packet(LINK, SENT, &l2cap(4, &vec![0; len]))[..8]
        );
        buffer[8..8 + len].to_vec()
    }

    /// All handles with the type of each, as a host finds them out.
    fn types(&mut self) -> Vec<(u16, Vec<u8>)> {
        let mut all: Vec<(u16, Vec<u8>)> = Vec::new();
        loop {
            let from = all.last().map_or(BASE, |l| l.0 + 1);
            let answer = self.ask(&with(0x04, from, &[0xff, 0xff]));
            if answer[0] == 0x01 {
                let [low, high] = from.to_le_bytes();
                assert_eq!(answer, [0x01, 0x04, low, high, 0x0a]);
                return all;
            }
            assert_eq!(answer[0], 0x05);
            let size = [4, 18][usize::from(answer[1]) - 1];
            assert_eq!((answer.len() - 2) % size, 0);
            for e in answer[2..].chunks(size) {
                all.push((u16::from_le_bytes([e[0], e[1]]), e[2..].to_vec()))
            }
        }
    }
    /// Everything of this type: the handle and what comes after it.
    fn list(&mut self, op: u8, what: u16) -> Vec<(u16, Vec<u8>)> {
        let mut all: Vec<(u16, Vec<u8>)> = Vec::new();
        let mut from = BASE;
        loop {
            let [low, high] = what.to_le_bytes();
            let answer = self.ask(&with(op, from, &[0xff, 0xff, low, high]));
            if answer[0] == 0x01 {
                assert_eq!(answer[4], 0x0a);
                return all;
            }
            assert_eq!(answer[0], op + 1);
            let size = usize::from(answer[1]);
            assert_eq!((answer.len() - 2) % size, 0);
            for e in answer[2..].chunks(size) {
                let handle = u16::from_le_bytes([e[0], e[1]]);
                all.push((handle, e[2..].to_vec()));
                from = match op {
                    0x10 => u16::from_le_bytes([e[2], e[3]]) + 1,
                    _ => handle + 1,
                }
            }
        }
    }
}
/// The parts of a message that begins as if it had less in it.
fn overfull(message: &[u8], extra: usize, cuts: &[usize]) -> Vec<Vec<u8>> {
    let whole = [l2cap(4, message), vec![1; extra]].concat();
    let ends = cuts.iter().copied().chain([whole.len()]);
    let mut from = 0;
    ends.map(|to| whole[replace(&mut from, to)..to].to_vec())
        .collect()
}
/// Every way to cut it in up to three, except behind what it says is all.
/// There it ends, and the rest is no part of it.
fn cuts(message: &[u8], extra: usize) -> Vec<Vec<usize>> {
    let end = 4 + message.len();
    let places = || (1..end + extra).filter(move |&cut| cut != end);
    let two = places().map(|a| vec![a]).chain([vec![]]);
    let three = places().flat_map(|a| places().filter(move |&b| b > a).map(move |b| vec![a, b]));
    two.chain(three).collect()
}
fn numbered(n: u8) -> Report {
    core::array::from_fn(|i| n.wrapping_add(i as u8))
}

#[test]
fn a_host_finds_the_three_services_at_any_size_of_packet() {
    for (mtu, fragment) in [(23, 27), (35, 27), (247, 251), (517, 20)] {
        let mut host = Host::new();
        host.fragment = fragment;
        host.mtu(mtu);
        let hid = [0x12, 0x18];
        let services = [
            (0x100, [&[0x06, 0x01][..], &uuid(TUNNEL[0])].concat()),
            (0x107, [&[0x16, 0x01][..], &hid].concat()),
            (0x117, [&[0x26, 0x01][..], &hid].concat()),
        ];
        assert_eq!(host.list(0x10, 0x2800), services);
        // Each on its own, by the UUID that a browser asks for.
        let find = |id: &[u8]| with(0x06, BASE, &[&[0xff, 0xff, 0x00, 0x28], id].concat());
        let own = host.ask(&find(&uuid(TUNNEL[0])));
        assert_eq!(own, [0x07, 0x00, 0x01, 0x06, 0x01]);
        let both = [0x07, 0x07, 0x01, 0x16, 0x01, 0x17, 0x01, 0x26, 0x01];
        assert_eq!(host.ask(&find(&hid)), both);
        assert_eq!(host.error(&find(&uuid(TUNNEL[1]))), 0x0a);

        // Properties, handle and type of each characteristic.
        let own = |properties: u8, handle: u16, i: usize| {
            [&[properties][..], &handle.to_le_bytes(), &uuid(TUNNEL[i])].concat()
        };
        let mut expected = vec![(0x101, own(0x18, 0x102, 1)), (0x104, own(0x18, 0x105, 2))];
        let hid = [
            (1, 0x02, 0x2a4a),
            (3, 0x02, 0x2a4b),
            (5, 0x04, 0x2a4c),
            (7, 0x06, 0x2a4e),
            (9, 0x12, 0x2a4d),
            (13, 0x0e, 0x2a4d),
        ];
        for service in [0x107, 0x117] {
            for (at, properties, kind) in hid {
                let handle: u16 = service + at;
                let value = [
                    &[properties][..],
                    &(handle + 1).to_le_bytes(),
                    &u16::to_le_bytes(kind),
                ];
                expected.push((handle, value.concat()))
            }
        }
        assert_eq!(host.list(0x08, 0x2803), expected);

        // And every handle, one after the other.
        let types = host.types();
        let handles: Vec<u16> = types.iter().map(|t| t.0).collect();
        assert_eq!(handles, (0x100..=0x126).collect::<Vec<_>>());
        for [_, _, switch] in HANDLES {
            assert!(types.contains(&(switch, vec![0x02, 0x29])))
        }
        let references: Vec<u16> = (types.iter().filter(|t| t.1 == [0x08, 0x29]))
            .map(|t| t.0)
            .collect();
        assert_eq!(references, [0x113, 0x116, 0x123, 0x126]);
    }
    // The same service is what the scan response names.
    let response = scan_response();
    assert_eq!(response[..2], [17, 0x07]);
    assert_eq!(response[2..], uuid(TUNNEL[0]));
}

#[test]
fn webhid_gets_the_two_collections_that_studio_looks_for() {
    let mut host = Host::ready();
    for (service, page, input, output) in
        [(0x107, 0xff60, 0x111, 0x115), (0x117, 0xff61, 0x121, 0x125)]
    {
        let map = host.ask(&with(0x0a, service + 4, &[]));
        assert_eq!(map[0], 0x0b);
        // Usage page, usage, and the reports of the only collection.
        let (mut items, mut at) = (Vec::new(), 1);
        while at < map.len() {
            let size = [0, 1, 2, 4][usize::from(map[at] & 3)];
            let value = map[at + 1..][..size].iter().rev();
            let value = value.fold(0, |all, &b| all << 8 | u32::from(b));
            items.push((map[at] & 0xfc, value));
            at += 1 + size
        }
        let has = |tag, value| items.contains(&(tag, value));
        assert!(items[0] == (0x04, page) && items[1] == (0x08, 0x61));
        assert!(has(0x74, 8) && has(0x94, 32), "32 bytes");
        assert!(has(0x80, 2) && has(0x90, 2), "one in and one out");
        assert!(items.iter().all(|i| i.0 != 0x84), "no numbers");
        // The descriptors that say which is which: input 1, output 2.
        for (report, kind) in [(input + 2, 1), (output + 1, 2)] {
            assert_eq!(host.ask(&with(0x0a, report, &[])), [0x0b, 0, kind])
        }
        // HID 1.1, and the protocol of reports.
        let information = host.ask(&with(0x0a, service + 2, &[]));
        assert_eq!(information, [0x0b, 1, 1, 0, 3]);
        assert_eq!(host.ask(&with(0x0a, service + 8, &[])), [0x0b, 1]);
        for ignored in [service + 6, service + 8] {
            assert_eq!(host.send(&with(0x52, ignored, &[0])), [true]);
            assert_eq!(host.due(), None)
        }
    }
    assert!(host.asked.is_empty())
}

#[test]
fn a_question_goes_in_and_its_answer_comes_back_on_every_port() {
    // Also cut into packets of any size.
    for fragment in 7..=43 {
        let mut host = Host::ready();
        host.fragment = fragment;
        for (n, (port, [take, give, _])) in PORTS.into_iter().zip(HANDLES).enumerate() {
            let question = numbered(n as u8 * 50 + 1);
            assert_eq!(host.ask(&with(0x12, take, &question)), [0x13]);
            assert_eq!(host.asked.pop_front(), Some((port, question)));
            let answer = numbered(n as u8 * 50 + 2);
            host.tunnel.reply(port, answer, None);
            assert_eq!(host.due(), Some(with(0x1b, give, &answer)));
            // What is pressed goes the same way, and only the latest.
            host.tunnel.tell(port, numbered(7));
            host.tunnel.tell(port, numbered(8));
            assert_eq!(host.due(), Some(with(0x1b, give, &numbered(8))));
            assert_eq!(host.due(), None);
            assert_eq!(host.completed(2), 0)
        }
        assert!(host.asked.is_empty())
    }
    // Without an answer of its own, for HID alone.
    let mut host = Host::ready();
    for (port, [take, ..]) in PORTS.into_iter().zip(HANDLES) {
        host.send(&with(0x52, take, &numbered(9)));
        assert_eq!(host.due(), None);
        let expected = port.hid.then_some((port, numbered(9)));
        assert_eq!(host.asked.pop_front(), expected)
    }
}

#[test]
fn nothing_goes_in_or_out_before_the_link_is_encrypted() {
    let mut host = Host::new();
    host.mtu(247);
    for round in 0..2 {
        for (port, [take, give, switch]) in PORTS.into_iter().zip(HANDLES) {
            assert_eq!(host.error(&with(0x12, take, &numbered(1))), 0x0f);
            assert_eq!(host.error(&with(0x12, switch, &[1, 0])), 0x0f);
            assert_eq!(host.error(&with(0x0a, switch, &[])), 0x0f);
            // Only WebHID has reports that can be read at all.
            let code = if port.hid { 0x0f } else { 0x02 };
            assert_eq!(host.error(&with(0x0a, give, &[])), code);
            host.send(&with(0x52, take, &numbered(1)));
            host.tunnel.reply(port, numbered(2), None);
            host.tunnel.tell(port, numbered(3));
            assert_eq!(host.due(), None)
        }
        assert!(host.asked.is_empty() && !host.tunnel.encrypted());
        if round == 0 {
            assert_eq!(host.wanted, None);
            // A failed attempt, and one that ends again.
            let [low, high] = LINK.to_le_bytes();
            let mut failed = [0x08, 4, 6, low, high, 1];
            assert_eq!(host.tunnel.event(&mut failed), None);
            assert!(!host.tunnel.encrypted());
            assert_eq!(host.encrypt(true), Some(Change::Encrypted));
            assert!(host.tunnel.encrypted());
            // Nothing has waited for this, and nobody has asked for more.
            assert_eq!(host.due(), None);
            assert_eq!(host.encrypt(false), None)
        }
    }
}

#[test]
fn a_report_needs_room_in_a_packet() {
    let mut host = Host::new();
    host.encrypt(true);
    let [_, give, switch] = HANDLES[1];
    assert_eq!(host.ask(&with(0x12, switch, &[1, 0])), [0x13]);
    // 23 bytes at first, and then as many as both sides can take.
    for (mtu, fits) in [(None, false), (Some(34), false), (Some(35), true)] {
        if let Some(mtu) = mtu {
            host.mtu(mtu)
        }
        host.tunnel.reply(PORTS[1], numbered(4), None);
        let expected = fits.then(|| with(0x1b, give, &numbered(4)));
        assert_eq!(host.due(), expected);
        host.completed(u16::from(fits));
    }
}

/// The switch reads as what the keyboard does, at any time.
#[test]
fn only_who_has_asked_for_reports_gets_them() {
    let mut host = Host::new();
    host.encrypt(true);
    host.mtu(247);
    // What comes for each port: an answer and a key, in this order.
    let sent = |host: &mut Host| {
        for (n, port) in (0..).zip(PORTS) {
            host.tunnel.tell(port, numbered(100 + n));
            host.tunnel.reply(port, numbered(n), None)
        }
        let mut ports = [0; 4];
        while let Some(message) = host.due() {
            let from = u16::from_le_bytes([message[1], message[2]]);
            let port = HANDLES.iter().position(|h| h[1] == from).unwrap();
            assert_eq!(message[3], port as u8 + 100 * ports[port], "{message:x?}");
            ports[port] += 1;
            host.completed(1);
        }
        ports
    };
    let read = |host: &mut Host| HANDLES.map(|h| host.ask(&with(0x0a, h[2], &[]))[1]);
    // A host that says nothing gets nothing.
    assert_eq!((read(&mut host), sent(&mut host)), ([0; 4], [0; 4]));
    let mut on = [0; 4];
    for (port, value) in [
        (1, 1),
        (1, 1),
        (3, 1),
        (0, 1),
        (1, 0),
        (2, 1),
        (1, 1),
        (3, 0),
        (0, 0),
        (2, 0),
        (1, 0),
    ] {
        // What waits when the switch goes off goes nowhere.
        host.tunnel.reply(PORTS[port], numbered(200), None);
        host.tunnel.tell(PORTS[port], numbered(201));
        host.send(&with(0x12, HANDLES[port][2], &[value, 0]));
        assert_eq!(host.due(), Some(vec![0x13]));
        host.completed(1);
        let kept = value & on[port];
        for _ in 0..2 * kept {
            assert_eq!(host.due().unwrap()[1..3], HANDLES[port][1].to_le_bytes());
            host.completed(1);
        }
        assert_eq!(host.due(), None);
        on[port] = value;
        let bits = (0..4).fold(0, |all, i| all | on[i] << i);
        assert_eq!(host.wanted.take(), Some(bits));
        assert_eq!((read(&mut host), sent(&mut host)), (on, on.map(|b| 2 * b)))
    }
    // The next link starts without any, whatever this one had.
    host.tunnel.restore(0b1111);
    assert_eq!((read(&mut host), sent(&mut host)), ([1; 4], [2; 4]));
    host.connect(LINK);
    host.encrypt(true);
    host.mtu(247);
    assert_eq!((read(&mut host), sent(&mut host)), ([0; 4], [0; 4]));
    // Unless it is the host of a pairing that had some, and no more than those.
    host.tunnel.restore(0b0110);
    let some = [0, 1, 1, 0];
    assert_eq!(
        (read(&mut host), sent(&mut host)),
        (some, some.map(|b| 2 * b))
    );
    host.tunnel.reply(PORTS[1], numbered(1), None);
    host.tunnel.restore(0);
    assert_eq!((host.due(), read(&mut host)), (None, [0; 4]))
}

/// A link gets a new key while it is up, as after a pairing anew.
#[test]
fn every_key_of_a_link_is_reported() {
    let mut host = Host::new();
    let [low, high] = LINK.to_le_bytes();
    let mut refreshed = [0x30, 3, 0, low, high];
    assert_eq!(host.tunnel.event(&mut refreshed), None);
    assert_eq!(host.encrypt(true), Some(Change::Encrypted));
    assert_eq!(host.tunnel.event(&mut refreshed), Some(Change::Encrypted));
    assert_eq!(host.tunnel.event(&mut [0x30, 3, 5, low, high]), None);
    assert_eq!(host.tunnel.event(&mut [0x30, 3, 0, 0x22, 0]), None);
    assert!(host.tunnel.encrypted())
}

#[test]
fn malformed_requests_get_the_errors_of_att() {
    let mut host = Host::ready();
    let [take, _, switch] = HANDLES[0];
    for len in (0..=70).filter(|&l| l != 32) {
        assert_eq!(host.error(&with(0x12, take, &vec![1; len])), 0x0d, "{len}");
    }
    for (message, code) in [
        (with(0x12, switch, &[1]), 0x0d),
        (with(0x12, switch, &[1, 0, 0]), 0x0d),
        // No such handle, not to be written, not to be read.
        (with(0x12, 0x127, &[1]), 0x01),
        (with(0x0a, 0xffff, &[]), 0x01),
        (with(0x12, 0x100, &[1]), 0x03),
        (with(0x12, 0x10b, &[1]), 0x03),
        (with(0x0a, take, &[]), 0x02),
        // Beyond the end of a value, half an offset, too much.
        (with(0x0c, 0x10b, &[26, 0]), 0x07),
        (with(0x0c, 0x10b, &[1]), 0x04),
        (with(0x0a, 0x10b, &[1]), 0x04),
        // Parts of a long write.
        (with(0x16, take, &[0, 0, 1, 2]), 0x06),
        // Searches: from the back to the front, and cut short.
        (with(0x04, 0x110, &[0x05, 0x01]), 0x01),
    ] {
        assert_eq!(host.error(&message), code, "{message:x?}")
    }
    assert_eq!(host.ask(&with(0x04, 0x110, &[0x05])), [1, 4, 0, 0, 4]);
    assert!(host.asked.is_empty());
    // A long value in parts.
    host.tunnel = Tunnel::default();
    host.connect(LINK);
    let start = host.ask(&with(0x0a, 0x10b, &[]));
    assert_eq!(start.len(), 23);
    let rest = host.ask(&with(0x0c, 0x10b, &[22, 0]));
    let map = [&start[1..], &rest[1..]].concat();
    assert_eq!(map, report_map(Channel::Vial))
}

/// RMK's part of the server looks as if nothing followed, and where it finds
/// nothing the search goes on here.
#[test]
fn the_two_servers_are_one_to_the_host() {
    let mut host = Host::ready();
    let search = |op, from, what: &[u8]| with(op, from, &[&[0xff, 0xff], what].concat());
    // The last service of RMK ends at the last handle of all.
    let groups = [0x11, 6, 1, 0, 9, 0, 0, 0x18, 40, 0, 0xff, 0xff, 0x12, 0x18];
    let mut cut = groups;
    cut[10..12].copy_from_slice(&[0xff, 0x00]);
    assert_eq!(host.send(&search(0x10, 1, &[0x00, 0x28])), [false]);
    assert_eq!(host.rmk(&groups), cut);
    assert_eq!(
        host.send(&search(0x06, 1, &[0x00, 0x28, 0x12, 0x18])),
        [false]
    );
    let ends = [0x07, 40, 0, 0xff, 0xff];
    assert_eq!(host.rmk(&ends), [0x07, 40, 0, 0xff, 0x00]);
    // Nothing more there: the first of these. Its number is from here.
    for (op, what) in [
        (0x04, vec![]),
        (0x08, vec![0x03, 0x28]),
        (0x06, [&[0x00, 0x28], &uuid(TUNNEL[0])[..]].concat()),
        (0x10, vec![0x00, 0x28]),
    ] {
        let (request, nothing) = (search(op, 41, &what), [0x01, op, 41, 0, 0x0a]);
        assert_eq!(host.send(&request), [false]);
        let found = host.rmk(&nothing);
        assert_eq!(found, host.ask(&search(op, BASE, &what)), "{op:x}");
        assert_eq!(found[0], op + 1);
        // The same error for another reason, or in another range, stays.
        assert_eq!(host.rmk(&nothing), nothing);
        assert_eq!(host.send(&request), [false]);
        let denied = [0x01, op, 41, 0, 0x05];
        assert_eq!(host.rmk(&denied), denied);
        let mut below = request.clone();
        below[3..5].copy_from_slice(&[0xff, 0x00]);
        assert_eq!(host.send(&below), [false]);
        assert_eq!(host.rmk(&nothing), nothing);
        // A key typed in between is no answer, nor is an indication.
        assert_eq!(host.send(&request), [false]);
        for op in [0x1b, 0x1d] {
            let key = with(op, 30, &[0; 8]);
            assert_eq!(host.rmk(&key), key)
        }
        assert_eq!(host.rmk(&nothing), found)
    }
    // Nothing here either.
    let battery = search(0x06, 41, &[0x00, 0x28, 0x0f, 0x18]);
    assert_eq!(host.send(&battery), [false]);
    let nothing = [0x01, 0x06, 41, 0, 0x0a];
    assert_eq!(host.rmk(&nothing), nothing);
    // All that is about RMK's handles is RMK's.
    for message in [
        with(0x0a, 0x0010, &[]),
        with(0x12, 0x00ff, &[1, 0]),
        with(0x52, 0x0020, &[2]),
        vec![0x18, 1],
        vec![0x1e],
    ] {
        assert_eq!(host.send(&message), [false]);
        assert_eq!(host.due(), None)
    }
    // As are the other channels, whatever their bytes look like.
    let question = with(0x12, HANDLES[0][0], &numbered(1));
    for channel in [5, 6, 0x40] {
        for (how, bytes) in [(START, l2cap(channel, &question)), (MORE, question.clone())] {
            let mut other = packet(LINK, how, &bytes);
            assert_eq!(host.tunnel.hear(&mut other), (false, None));
            assert_eq!(other, packet(LINK, how, &bytes))
        }
    }
}

/// Searches that begin in RMK's part and end here, with what each finds here.
fn searches() -> Vec<(Vec<u8>, Vec<u8>)> {
    let mut host = Host::ready();
    let search = |op, from, what: &[u8]| with(op, from, &[&[0xff, 0xff], what].concat());
    [
        (0x04, vec![]),
        (0x08, vec![0x03, 0x28]),
        (0x06, vec![0x00, 0x28, 0x12, 0x18]),
        (0x06, [&[0x00, 0x28], &uuid(TUNNEL[0])[..]].concat()),
        (0x10, vec![0x00, 0x28]),
    ]
    .into_iter()
    .map(|(op, what)| {
        let found = host.ask(&search(op, BASE, &what));
        assert_eq!(found[0], op + 1);
        (search(op, 41, &what), found)
    })
    .collect()
}

/// A host may write without waiting for an answer at any time, also between
/// a search and its answer. So the search goes on for as long as RMK has not
/// answered it.
#[test]
fn what_is_no_request_leaves_a_search_alone() {
    for (request, found) in searches() {
        let nothing = [0x01, request[0], 41, 0, 0x0a];
        for between in [
            // Commands to RMK, to this server, and a signed one.
            with(0x52, 0x0020, &[2]),
            with(0x52, 0x0020, &[0; 32]),
            with(0x52, HANDLES[2][0], &numbered(1)),
            with(0xd2, 0x0020, &[0; 13]),
            // An indication of RMK is confirmed, and RMK's own request
            // answered.
            vec![0x1e],
            with(0x03, 247, &[]),
        ] {
            for fragment in [251, 9, 5] {
                let mut host = Host::ready();
                host.send(&request);
                host.fragment = fragment;
                host.send(&between);
                assert_eq!(host.due(), None);
                assert_eq!(host.rmk(&nothing), found, "{between:x?}");
                // It is answered now.
                assert_eq!(host.rmk(&nothing), nothing)
            }
        }
        // Another response does not take it away, its own and a new request do.
        let mut host = Host::ready();
        host.send(&request);
        assert_eq!(host.rmk(&[0x13]), [0x13]);
        assert_eq!(
            host.rmk(&[0x01, 0x12, 9, 0, 0x0a]),
            [0x01, 0x12, 9, 0, 0x0a]
        );
        assert_eq!(host.rmk(&nothing), found);
        host.send(&request);
        host.rmk(&[request[0] + 1, 1, 9, 0, 0, 0x28]);
        assert_eq!(host.rmk(&nothing), nothing);
        host.send(&request);
        host.send(&with(0x0a, 9, &[]));
        assert_eq!(host.rmk(&nothing), nothing)
    }
}

/// The controller hands a message over in as many parts as the host has made.
#[test]
fn a_search_in_parts_is_a_search_wherever_it_is_cut() {
    for (request, found) in searches() {
        let nothing = [0x01, request[0], 41, 0, 0x0a];
        let whole = l2cap(4, &request);
        let check = |cuts: &[usize]| {
            let mut host = Host::ready();
            host.rmks.clear();
            let ends = cuts.iter().copied().chain([whole.len()]);
            let mut from = 0;
            for to in ends {
                host.fragment(from == 0, &whole[from..to]);
                from = to
            }
            // RMK gets the same as always, and what it does not find is here.
            assert_eq!(host.message(), request, "{cuts:?}");
            assert_eq!(host.due(), None);
            assert_eq!(host.rmk(&nothing), found, "{cuts:?}");
            assert_eq!(host.rmk(&nothing), nothing)
        };
        check(&[]);
        for a in 1..whole.len() {
            check(&[a]);
            for b in a + 1..whole.len() {
                check(&[a, b])
            }
            let steps: Vec<_> = (a..whole.len()).step_by(a).collect();
            check(&steps)
        }
    }
    // The same for requests to this server, of which RMK gets nothing.
    let question = with(0x12, HANDLES[1][0], &numbered(3));
    for fragment in 1..=43 {
        let mut host = Host::ready();
        host.rmks.clear();
        host.fragment = fragment;
        assert_eq!(host.ask(&question), [0x13]);
        assert_eq!(host.asked.pop_front(), Some((PORTS[1], numbered(3))));
        let types = host.types();
        assert_eq!(types.len(), 39);
        assert!(host.rmks.is_empty());
        // And for other messages to RMK, however short.
        for message in [vec![0x1e], vec![0x18, 1], with(0x0a, 9, &[]), vec![]] {
            host.send(&message);
            assert_eq!(host.message(), message)
        }
    }
    // A start that is never continued has no effect on the next message, nor
    // has one that would then be too long for RMK.
    let mut host = Host::ready();
    host.rmks.clear();
    let whole = l2cap(4, &question);
    for rest in [&[0; 251][..], &[]] {
        assert!(host.fragment(true, &whole[..6]));
        if !rest.is_empty() {
            assert!(host.fragment(false, rest))
        }
        assert_eq!(host.ask(&question), [0x13]);
        assert_eq!(host.asked.pop_front(), Some((PORTS[1], numbered(3))))
    }
    assert!(host.rmks.is_empty())
}

/// More bytes than its head has announced make a message none, wherever it is
/// cut. The next one is as good as ever.
#[test]
fn a_message_with_more_than_it_says_is_none() {
    let mut host = Host::ready();
    host.rmks.clear();
    for extra in [1, 2, 40] {
        for (n, (port, [take, _, switch])) in PORTS.into_iter().zip(HANDLES).enumerate() {
            for (op, handle, data) in [
                (0x12, take, &numbered(1)[..]),
                (0x52, take, &numbered(1)),
                (0x12, switch, &[0, 0]),
                (0x52, switch, &[0, 0]),
                (0x0a, switch, &[]),
                (0x08, BASE, &[0xff, 0xff, 0x03, 0x28]),
            ] {
                let message = with(op, handle, data);
                for cuts in &cuts(&message, extra) {
                    host.wanted = None;
                    for (i, part) in overfull(&message, extra, cuts).iter().enumerate() {
                        assert!(host.fragment(i == 0, part))
                    }
                    // Nor does anything come of what follows.
                    assert!(host.fragment(false, &[1; 9]));
                    assert_eq!(host.due(), None, "{message:x?} {cuts:?}");
                    assert_eq!((host.asked.pop_front(), host.wanted), (None, None));
                    // Its switch is as it was, and a question gets through.
                    assert_eq!(host.ask(&with(0x0a, switch, &[])), [0x0b, 1, 0]);
                    let question = numbered(n as u8 + 2);
                    assert_eq!(host.ask(&with(0x12, take, &question)), [0x13]);
                    assert_eq!(host.asked.pop_front(), Some((port, question)))
                }
            }
        }
    }
    assert!(host.rmks.is_empty());
    // What RMK gets of a search it drops by itself. If it then finds nothing,
    // that is about another one.
    for (request, found) in searches() {
        let nothing = [0x01, request[0], 41, 0, 0x0a];
        for extra in [1, 5] {
            for cuts in cuts(&request, extra) {
                let mut host = Host::ready();
                host.rmks.clear();
                let parts = overfull(&request, extra, &cuts);
                for (i, part) in parts.iter().enumerate() {
                    host.fragment(i == 0, part);
                }
                let got: usize = host.rmks.drain(..).map(|p| p.len() - 4).sum();
                assert_eq!(got, 4 + request.len() + extra);
                assert_eq!(host.rmk(&nothing), nothing, "{request:x?} {cuts:?}");
                assert_eq!(host.send(&request), [false]);
                assert_eq!(host.rmk(&nothing), found)
            }
        }
    }
}

/// Without that much room in a packet, the answer to a report could not come
/// back. A report that does not keep to the size does nothing.
#[test]
fn a_message_has_to_keep_to_the_size_that_both_sides_have_agreed() {
    for (mtu, fits) in [(None, false), (Some(34), false), (Some(35), true)] {
        for fragment in [251, 30, 27, 7] {
            for (port, [take, give, switch]) in PORTS.into_iter().zip(HANDLES) {
                let mut host = Host::new();
                host.encrypt(true);
                host.fragment = fragment;
                if let Some(mtu) = mtu {
                    host.mtu(mtu)
                }
                // What a host does first is short enough at any size.
                assert_eq!(host.ask(&with(0x12, switch, &[1, 0])), [0x13]);
                assert_eq!(host.ask(&with(0x0a, switch, &[])), [0x0b, 1, 0]);
                let request = with(0x12, take, &numbered(1));
                assert_eq!(request.len(), 35);
                let [low, high] = take.to_le_bytes();
                let expected = match fits {
                    true => vec![0x13],
                    false => vec![0x01, 0x12, low, high, 0x04],
                };
                assert_eq!(host.ask(&request), expected, "{mtu:?} {fragment}");
                let expected = fits.then_some((port, numbered(1)));
                assert_eq!(host.asked.pop_front(), expected);
                // Nobody says anything about a command.
                host.send(&with(0x52, take, &numbered(2)));
                assert_eq!(host.due(), None);
                let expected = (fits && port.hid).then_some((port, numbered(2)));
                assert_eq!(host.asked.pop_front(), expected);
                // With room for it, all is well.
                host.mtu(247);
                assert_eq!(host.ask(&request), [0x13]);
                assert_eq!(host.asked.pop_front(), Some((port, numbered(1))));
                host.tunnel.reply(port, numbered(3), None);
                assert_eq!(host.due(), Some(with(0x1b, give, &numbered(3))))
            }
        }
    }
    // The longest search has 23 bytes.
    let mut host = Host::new();
    let search = |id: &[u8]| with(0x06, BASE, &[&[0xff, 0xff, 0x00, 0x28], id].concat());
    let longest = search(&uuid(TUNNEL[0]));
    assert_eq!((longest.len(), host.ask(&longest)[0]), (23, 0x07));
    assert_eq!(host.error(&search(&[0; 17])), 0x04)
}

/// The caller hears of an order only with the packet that has its answer. What
/// keeps that from going out ends the order as well.
#[test]
fn an_order_comes_out_with_its_answer_or_not_at_all() {
    let order = |i| Some(Order::Clear(i));
    let port = PORTS[3];
    let [_, give, switch] = HANDLES[3];
    let next = |host: &mut Host| {
        let packet = host.tunnel.due()?;
        Some((packet.bytes()[8..].to_vec(), packet.order))
    };
    let expected = |n, order| Some((with(0x1b, give, &numbered(n)), order));
    let mut host = Host::ready();
    host.tunnel.tell(port, numbered(1));
    host.tunnel.reply(port, numbered(2), order(2));
    assert_eq!(next(&mut host), expected(2, order(2)));
    assert_eq!(next(&mut host), expected(1, None));
    // There is no room now, and another answer takes its place.
    for (n, order) in [(3, order(1)), (4, None), (5, order(0))] {
        host.tunnel.reply(port, numbered(n), order)
    }
    assert_eq!(next(&mut host), None);
    host.completed(2);
    assert_eq!(next(&mut host), expected(5, order(0)));
    assert_eq!(next(&mut host), None);
    host.completed(1);
    // Nobody listens, or not any more.
    host.tunnel.reply(port, numbered(6), order(1));
    assert_eq!(host.ask(&with(0x12, switch, &[0, 0])), [0x13]);
    host.tunnel.reply(port, numbered(7), order(1));
    assert_eq!(host.ask(&with(0x12, switch, &[1, 0])), [0x13]);
    assert_eq!(next(&mut host), None);
    // The link ends before.
    host.tunnel.reply(port, numbered(8), order(1));
    host.connect(LINK);
    host.encrypt(true);
    host.mtu(247);
    host.tunnel.restore(0b1111);
    assert_eq!(next(&mut host), None)
}

/// What waits to be told can be taken back, on some ports and no others. The
/// answers stay.
#[test]
fn what_is_out_of_date_is_not_told() {
    for ports in 0..16 {
        let mut host = Host::ready();
        for port in PORTS {
            host.tunnel.tell(port, numbered(1));
            host.tunnel.reply(port, numbered(2), None)
        }
        host.tunnel.hush(ports);
        let mut sent = Vec::new();
        while let Some(message) = host.due() {
            sent.push(message);
            host.completed(1);
        }
        let all = (PORTS.iter().map(|p| (p.bit(), 2))).chain(PORTS.iter().map(|p| (p.bit(), 1)));
        let left = all.filter(|(bit, n)| *n == 2 || ports & bit == 0);
        let expected = left.map(|(bit, n)| {
            let [_, give, _] = HANDLES[bit.ilog2() as usize];
            with(0x1b, give, &numbered(n))
        });
        assert_eq!(sent, expected.collect::<Vec<_>>())
    }
}

/// RMK counts the packets that the controller has room for. Those from here
/// must not appear in its numbers, or it would send too many.
#[test]
fn rmk_only_hears_of_its_own_packets() {
    let mut host = Host::ready();
    let mut seed = 5_u32;
    let mut random = move |below: u32| {
        seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12_345);
        (seed >> 16) % below
    };
    let mut way = VecDeque::<bool>::new();
    let (mut rmks, mut most) = (0, 0);
    for _ in 0..20_000 {
        match random(4) {
            0 if way.iter().filter(|&&ours| !ours).count() < 3 => {
                host.pass(&with(0x1b, 30, &[0; 8]));
                way.push_back(false);
                rmks += 1
            }
            1 => {
                host.tunnel.tell(PORTS[random(4) as usize], numbered(1));
                host.tunnel
                    .reply(PORTS[random(4) as usize], numbered(2), None)
            }
            2 => way.extend(host.due().map(|_| true)),
            _ => {
                let n = random(way.len() as u32 + 1);
                let mine = way.drain(..n as usize).filter(|&ours| !ours).count();
                assert_eq!(usize::from(host.completed(n as u16)), mine)
            }
        }
        let ours = way.iter().filter(|&&ours| ours).count();
        most = most.max(ours);
        assert!(ours <= OURS as usize)
    }
    assert!(rmks > 3_000 && most == 2);
    // The last place is for an answer, which a host waits for.
    host.completed(way.len() as u16);
    for port in PORTS {
        host.tunnel.tell(port, numbered(3))
    }
    assert!(host.due().is_some() && host.due().is_some() && host.due().is_none());
    host.send(&with(0x12, HANDLES[0][0], &numbered(1)));
    assert_eq!(host.due(), Some(vec![0x13]));
    host.send(&with(0x12, HANDLES[0][0], &numbered(1)));
    assert_eq!(host.due(), None);
    assert_eq!(host.completed(3), 0);
    assert_eq!(host.due(), Some(vec![0x13]))
}

#[test]
fn nothing_comes_between_the_parts_of_a_message_of_rmk() {
    let mut host = Host::ready();
    let message = l2cap(4, &with(0x1b, 30, &[7; 60]));
    host.tunnel.tell(PORTS[0], numbered(1));
    for (i, part) in message.chunks(27).enumerate() {
        let whole = packet(LINK, if i == 0 { SENT } else { MORE }, part);
        let mut buffer = [0; PACKET];
        buffer[..whole.len()].copy_from_slice(&whole);
        host.tunnel.pass(&mut buffer);
        assert_eq!(buffer[..whole.len()], whole);
        let last = 27 * (i + 1) >= message.len();
        assert_eq!(host.due().is_some(), last)
    }
}

#[test]
fn other_links_and_other_events_are_left_alone() {
    let mut host = Host::ready();
    let question = with(0x12, HANDLES[0][0], &numbered(1));
    // The right hand has a link of its own, on which this is the central.
    let mut event = [0; 21];
    event[..7].copy_from_slice(&[0x3e, 19, 0x01, 0, 0x22, 0, 0]);
    assert_eq!(host.tunnel.event(&mut event), None);
    let mut other = packet(0x22, START, &l2cap(4, &question));
    assert_eq!(host.tunnel.hear(&mut other), (false, None));
    for event in [&[0x08, 4, 0, 0x22, 0, 0][..], &[0x05, 4, 0, 0x22, 0, 0x13]] {
        assert_eq!(host.tunnel.event(&mut event.to_vec()), None);
        assert!(host.tunnel.encrypted())
    }
    // Packets of both in one event.
    host.tunnel.tell(PORTS[0], numbered(1));
    host.due().unwrap();
    let mut both = [0x13, 9, 2, 0x22, 0, 2, 0, 0x11, 0, 1, 0];
    host.tunnel.event(&mut both);
    assert_eq!(both, [0x13, 9, 2, 0x22, 0, 2, 0, 0x11, 0, 0, 0]);
    // The host goes in the middle of a question, and comes back.
    host.fragment = 20;
    host.fragment(true, &l2cap(4, &question)[..20]);
    host.tunnel.reply(PORTS[0], numbered(2), None);
    let mut gone = [0x05, 4, 0, 0x11, 0, 0x13];
    assert_eq!(host.tunnel.event(&mut gone), Some(Change::Gone));
    host.tunnel.reply(PORTS[0], numbered(2), None);
    assert_eq!(host.due(), None);
    let rest = &l2cap(4, &question)[20..];
    assert!(!host.fragment(false, rest));
    assert_eq!(host.connect(LINK), Some(Change::Linked));
    assert!(!host.fragment(false, rest));
    host.mtu(247);
    assert!(host.asked.is_empty());
    assert!(!host.tunnel.encrypted() && host.due().is_none());
    assert_eq!(host.error(&question), 0x0f)
}

#[test]
fn no_packet_and_no_event_can_break_it() {
    let mut seed = 0x1234_5678_u32;
    let mut random = move |below: usize| {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed as usize % below
    };
    let mut host = Host::ready();
    for round in 0..300_000 {
        if round % 1_000 == 0 {
            host = Host::ready()
        }
        let mut bytes = match random(6) {
            0 => (0..random(60)).map(|_| random(256) as u8).collect(),
            1 => {
                let kinds = [0x05, 0x08, 0x13, 0x30, 0x3e, 0x59];
                let mut event = vec![kinds[random(6)], random(24) as u8];
                event.extend((0..random(24)).map(|_| random(20) as u8));
                event
            }
            _ => {
                let ops = [2, 4, 6, 8, 10, 12, 18, 22, 82];
                let handle = [0x20, 0xff, 0x100, 0x102, 0x112, 0x126, 0xffff][random(7)];
                let len = [0, 1, 2, 4, 20, 32, 33, 200][random(8)];
                let data: Vec<u8> = (0..len).map(|_| random(4) as u8 * 85).collect();
                let message = l2cap(4, &with(ops[random(9)], handle, &data));
                let cut = random(message.len() + 1).max(random(30)).min(message.len());
                packet(LINK, [START, SENT, MORE][random(3)], &message[..cut])
            }
        };
        if random(5) == 0 && !bytes.is_empty() {
            let at = random(bytes.len());
            bytes[at] = random(256) as u8
        }
        let mut buffer = [0; PACKET];
        buffer[..bytes.len()].copy_from_slice(&bytes);
        match random(4) {
            0 => drop(host.tunnel.event(&mut bytes)),
            1 => host.tunnel.pass(&mut buffer),
            2 => drop(host.tunnel.hear(&mut bytes)),
            _ => {
                let before = buffer;
                let (ours, _) = host.tunnel.hear(&mut buffer);
                // What RMK gets says how long it is.
                let len = usize::from(u16::from_le_bytes([buffer[2], buffer[3]]));
                assert!(ours || 4 + len <= PACKET || buffer == before)
            }
        }
        host.tunnel.tell(PORTS[random(4)], numbered(1));
        if let Some(packet) = host.tunnel.due() {
            assert!(packet.bytes().len() <= PACKET);
            let len = packet.bytes().len() - 4;
            assert_eq!(packet.bytes()[2..4], (len as u16).to_le_bytes())
        }
    }
}
