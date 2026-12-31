//! Studio over Bluetooth. RMK keeps its GATT server to itself, so this one
//! stands beside it and looks at the packets between the controller and RMK's
//! host stack: whatever is about the handles from `BASE` on is answered here
//! and RMK never sees it, and everything else passes. To a host it is one
//! server. It has three more services: one of its own for Web Bluetooth, and
//! two for WebHID, which are like the one that RMK would have for Vial.
//!
//! Three things are changed on their way. RMK says of its last service that
//! it reaches to the last handle, so that is cut to `BASE`. Where RMK finds
//! nothing in a search that goes beyond `BASE`, the answer is the one from
//! here. And the packets sent from here are not in the numbers of those
//! completed, which RMK's stack counts.
use crate::studio::{Channel, REPORT, Report};

/// The first handle of this server. RMK has fewer than 100.
pub const BASE: u16 = 0x0100;
/// Packets under way at the same time, on top of those of RMK. One is left
/// for an answer when the others are notifications.
pub const OURS: u32 = 3;
/// The largest answer. A host asks again for what is missing.
const LONGEST: usize = 64;
/// A packet of the controller: its head, and at most this much after it.
pub const PACKET: usize = 4 + 251;
/// For a service with a long UUID.
const LONGEST_SEARCH: usize = 7 + 16;
/// The heads of ACL and L2CAP.
const HEADS: usize = 8;
/// The channel of ATT.
const ATT: u16 = 4;

/// One of the four characteristics that carry reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Port {
    /// For WebHID, or else for Web Bluetooth.
    pub hid: bool,
    pub channel: Channel,
}
const fn port(i: usize) -> Port {
    Port {
        hid: i >= 2,
        channel: if i.is_multiple_of(2) {
            Channel::Vial
        } else {
            Channel::Omnis
        },
    }
}
impl Port {
    fn index(self) -> usize {
        2 * usize::from(self.hid) + usize::from(self.channel == Channel::Omnis)
    }
}

/// A collection with 32 bytes in and 32 bytes out, without a report number.
/// The one for USB, too.
pub const fn report_map(channel: Channel) -> [u8; 25] {
    let page = match channel {
        Channel::Vial => 0x60,
        Channel::Omnis => 0x61,
    };
    [
        0x06, page, 0xff, 0x09, 0x61, 0xa1, 0x01, // Usage page, usage, application
        0x15, 0x00, 0x26, 0xff, 0x00, 0x75, 0x08, 0x95, 0x20, // 32 bytes
        0x09, 0x62, 0x81, 0x02, 0x09, 0x63, 0x91, 0x02, 0xc0, // In, out, end
    ]
}
static VIAL: [u8; 25] = report_map(Channel::Vial);
static OMNIS: [u8; 25] = report_map(Channel::Omnis);

#[derive(Clone, Copy)]
enum Uuid {
    Short(u16),
    Long([u8; 16]),
}
/// `966c____-b0e9-4bf2-b44f-fe1ba942df58`, the last byte first.
const fn tunnel(n: u16) -> Uuid {
    let [low, high] = n.to_le_bytes();
    Uuid::Long([
        0x58, 0xdf, 0x42, 0xa9, 0x1b, 0xfe, 0x4f, 0xb4, 0xf2, 0x4b, 0xe9, 0xb0, low, high, 0x6c,
        0x96,
    ])
}
impl Uuid {
    fn bytes(&self) -> ([u8; 16], usize) {
        match *self {
            Self::Short(n) => {
                let mut out = [0; 16];
                out[..2].copy_from_slice(&n.to_le_bytes());
                (out, 2)
            }
            Self::Long(b) => (b, 16),
        }
    }
    fn is(&self, other: &[u8]) -> bool {
        let (bytes, len) = self.bytes();
        // The long form of a short one.
        let mut long = [
            0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0, 0, 0, 0,
        ];
        long[12..14].copy_from_slice(&bytes[..2]);
        other == &bytes[..len] || len == 2 && other == long
    }
}
const SERVICE: u16 = 0x2800;
const CHARACTERISTIC: u16 = 0x2803;

#[derive(Clone, Copy)]
enum Item {
    Service(Uuid),
    /// What may be done with the item after it.
    Characteristic(u8),
    Fixed(u16, &'static [u8]),
    /// Whatever is written is of no interest.
    Ignored(u16),
    /// A report of this port.
    Report(Uuid, usize),
    /// Whether the host wants to be told of the reports.
    Wanted(usize),
}
const READ: u8 = 0x02;
const COMMAND: u8 = 0x04;
const WRITE: u8 = 0x08;
const NOTIFY: u8 = 0x10;
const fn hid(map: &'static [u8], port: usize) -> [Item; 16] {
    [
        Item::Service(Uuid::Short(0x1812)),
        Item::Characteristic(READ),
        Item::Fixed(0x2a4a, &[1, 1, 0, 3]),
        Item::Characteristic(READ),
        Item::Fixed(0x2a4b, map),
        Item::Characteristic(COMMAND),
        Item::Ignored(0x2a4c),
        Item::Characteristic(READ | COMMAND),
        Item::Ignored(0x2a4e),
        Item::Characteristic(READ | NOTIFY),
        Item::Report(Uuid::Short(0x2a4d), port),
        Item::Wanted(port),
        Item::Fixed(0x2908, &[0, 1]),
        Item::Characteristic(READ | WRITE | COMMAND),
        Item::Report(Uuid::Short(0x2a4d), port),
        Item::Fixed(0x2908, &[0, 2]),
    ]
}
/// Append only: hosts remember the handles of a keyboard that they know.
const ITEMS: usize = 39;
static TABLE: [Item; ITEMS] = {
    let mut all = [Item::Service(tunnel(0x3372)); ITEMS];
    let own = [
        Item::Characteristic(WRITE | NOTIFY),
        Item::Report(tunnel(0x3373), 0),
        Item::Wanted(0),
        Item::Characteristic(WRITE | NOTIFY),
        Item::Report(tunnel(0x3374), 1),
        Item::Wanted(1),
    ];
    let mut i = 0;
    while i < own.len() {
        all[1 + i] = own[i];
        i += 1
    }
    let (vial, omnis) = (hid(&VIAL, 2), hid(&OMNIS, 3));
    let mut i = 0;
    while i < vial.len() {
        all[7 + i] = vial[i];
        all[7 + 16 + i] = omnis[i];
        i += 1
    }
    all
};
/// Where notifications of each port come from.
const REPORTS: [u16; 4] = [BASE + 2, BASE + 5, BASE + 7 + 10, BASE + 7 + 16 + 10];

fn at(handle: u16) -> Option<usize> {
    let i = usize::from(handle.checked_sub(BASE)?);
    (i < ITEMS).then_some(i)
}
fn handle(i: usize) -> u16 {
    BASE + i as u16
}
fn kind(i: usize) -> Uuid {
    match TABLE[i] {
        Item::Service(_) => Uuid::Short(SERVICE),
        Item::Characteristic(_) => Uuid::Short(CHARACTERISTIC),
        Item::Fixed(uuid, _) | Item::Ignored(uuid) => Uuid::Short(uuid),
        Item::Report(uuid, _) => uuid,
        Item::Wanted(_) => Uuid::Short(0x2902),
    }
}
fn end(service: usize) -> u16 {
    let next = (service + 1..ITEMS).find(|&i| matches!(TABLE[i], Item::Service(_)));
    handle(next.unwrap_or(ITEMS) - 1)
}
/// What the characteristic before it allows. The rest is there to be read.
fn allows(i: usize, what: u8) -> bool {
    match TABLE[i.saturating_sub(1)] {
        Item::Characteristic(properties) => properties & what != 0,
        _ => what == READ,
    }
}

// Errors of ATT.
const INVALID_HANDLE: u8 = 0x01;
const NO_READ: u8 = 0x02;
const NO_WRITE: u8 = 0x03;
const INVALID_PDU: u8 = 0x04;
const UNSUPPORTED: u8 = 0x06;
const INVALID_OFFSET: u8 = 0x07;
const NOT_FOUND: u8 = 0x0a;
const WRONG_LENGTH: u8 = 0x0d;
const NOT_ENCRYPTED: u8 = 0x0f;

/// A packet for the controller, with one message of ATT.
#[derive(Clone, Copy)]
pub struct Packet {
    bytes: [u8; HEADS + LONGEST],
    len: usize,
    /// Of the message.
    most: usize,
}
impl Packet {
    fn new(link: u16, mtu: u16, message: &[u8]) -> Self {
        let mut packet = Self {
            bytes: [0; HEADS + LONGEST],
            len: HEADS,
            most: LONGEST.min(mtu.into()),
        };
        // The first fragment, of a message that has no other.
        packet.bytes[..2].copy_from_slice(&link.to_le_bytes());
        packet.bytes[6..8].copy_from_slice(&ATT.to_le_bytes());
        packet.push(message);
        packet
    }
    /// All of it, or nothing.
    fn push(&mut self, bytes: &[u8]) -> bool {
        let fits = self.len + bytes.len() <= HEADS + self.most;
        if fits {
            self.bytes[self.len..self.len + bytes.len()].copy_from_slice(bytes);
            self.len += bytes.len();
            let len = (self.len - HEADS) as u16;
            self.bytes[2..4].copy_from_slice(&(len + 4).to_le_bytes());
            self.bytes[4..6].copy_from_slice(&len.to_le_bytes())
        }
        fits
    }
    /// As much as there is room for.
    fn fill(&mut self, bytes: &[u8]) {
        let room = HEADS + self.most - self.len;
        self.push(&bytes[..bytes.len().min(room)]);
    }
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}

/// Whose packets are under way on this link, the oldest in the lowest bit.
#[derive(Default)]
struct Sent {
    ours: u32,
    count: u32,
}
impl Sent {
    fn add(&mut self, ours: bool) {
        self.ours |= u32::from(ours) << self.count;
        self.count = (self.count + 1).min(31)
    }
    /// How many of these are RMK's.
    fn complete(&mut self, n: u16) -> u16 {
        let n = u32::from(n);
        let known = n.min(self.count);
        let ours = (self.ours & ((1 << known) - 1)).count_ones();
        self.ours = self.ours.checked_shr(known).unwrap_or(0);
        self.count -= known;
        (n - ours) as u16
    }
}

/// A message to this server may come in several fragments.
#[derive(Clone, Copy, Default)]
enum Incoming {
    #[default]
    Passes,
    Ours {
        message: [u8; 3 + REPORT],
        have: usize,
        whole: usize,
    },
}
struct Link {
    handle: u16,
    encrypted: bool,
    mtu: u16,
    /// What the host can take, until RMK has answered.
    offered: u16,
    /// A search that RMK has yet to answer and that goes on here.
    search: Option<([u8; LONGEST_SEARCH], usize)>,
    incoming: Incoming,
    /// Bytes that RMK has still to send of its message. Nothing else may come
    /// in between.
    open: usize,
    sent: Sent,
    answer: Option<Packet>,
    replies: [Option<Report>; 4],
    news: [Option<Report>; 4],
    /// Some hosts take it for granted that a keyboard they know remembers
    /// this. So it is on until they switch it off.
    wanted: [Option<bool>; 4],
}
impl Link {
    fn new(handle: u16) -> Self {
        Self {
            handle,
            encrypted: false,
            mtu: 23,
            offered: 23,
            search: None,
            incoming: Incoming::Passes,
            open: 0,
            sent: Sent::default(),
            answer: None,
            replies: [None; 4],
            news: [None; 4],
            wanted: [None; 4],
        }
    }
    fn packet(&self, message: &[u8]) -> Packet {
        Packet::new(self.handle, self.mtu, message)
    }
    fn error(&self, request: u8, handle: u16, code: u8) -> Packet {
        let [low, high] = handle.to_le_bytes();
        self.packet(&[0x01, request, low, high, code])
    }
    /// The value of an item, if this link may read it.
    fn value(&self, i: usize) -> Result<([u8; REPORT], usize), u8> {
        let mut out = [0; REPORT];
        let mut put = |bytes: &[u8]| {
            out[..bytes.len()].copy_from_slice(bytes);
            bytes.len()
        };
        let len = match TABLE[i] {
            Item::Service(uuid) => {
                let (bytes, len) = uuid.bytes();
                put(&bytes[..len])
            }
            Item::Characteristic(properties) => {
                let [low, high] = handle(i + 1).to_le_bytes();
                let (bytes, len) = kind(i + 1).bytes();
                let mut all = [0; 19];
                all[..3].copy_from_slice(&[properties, low, high]);
                all[3..3 + len].copy_from_slice(&bytes[..len]);
                put(&all[..3 + len])
            }
            _ if !allows(i, READ) && !matches!(TABLE[i], Item::Wanted(_)) => return Err(NO_READ),
            Item::Fixed(_, bytes) => put(bytes),
            // The protocol of reports, the only one.
            Item::Ignored(_) => put(&[1]),
            _ if !self.encrypted => return Err(NOT_ENCRYPTED),
            Item::Report(..) => REPORT,
            Item::Wanted(port) => put(&[u8::from(self.wanted[port] == Some(true)), 0]),
        };
        Ok((out, len))
    }
    /// Answer a search in the part of its range that is here.
    fn find(&self, request: &[u8]) -> Packet {
        let op = request[0];
        let error = |handle, code| self.error(op, handle, code);
        let (Some(&[s0, s1, e0, e1]), Some(what)) = (request.get(1..5), request.get(5..)) else {
            return error(0, INVALID_PDU);
        };
        let (start, last) = (u16::from_le_bytes([s0, s1]), u16::from_le_bytes([e0, e1]));
        if start == 0 || start > last {
            return error(start, INVALID_HANDLE);
        }
        let mut out = self.packet(&[op + 1]);
        // The length of all the entries in this answer.
        let mut size = 0;
        let range = at(start.max(BASE)).unwrap_or(ITEMS)..at(last).map_or(ITEMS, |i| i + 1);
        for (i, item) in TABLE.iter().enumerate().filter(|(i, _)| range.contains(i)) {
            let [low, high] = handle(i).to_le_bytes();
            let (bytes, len) = kind(i).bytes();
            let is_service = matches!(item, Item::Service(_));
            let [e0, e1] = end(i).to_le_bytes();
            let mut entry = Packet::new(0, u16::MAX, &[low, high]);
            match op {
                0x04 => {
                    entry.push(&bytes[..len]);
                }
                0x06 => {
                    let Item::Service(uuid) = item else {
                        continue;
                    };
                    if what[..what.len().min(2)] != SERVICE.to_le_bytes() || !uuid.is(&what[2..]) {
                        continue;
                    }
                    entry.push(&[e0, e1]);
                }
                _ => {
                    if !kind(i).is(what) || op == 0x10 && !is_service {
                        continue;
                    }
                    let (value, len) = match self.value(i) {
                        Ok(value) => value,
                        Err(code) if size == 0 => return error(handle(i), code),
                        Err(_) => break,
                    };
                    if op == 0x10 {
                        entry.push(&[e0, e1]);
                    }
                    entry.push(&value[..len]);
                }
            }
            let entry = &entry.bytes()[HEADS..];
            if size == 0 {
                // A single value may be cut short.
                size = entry.len().min(out.most - 2);
                match op {
                    0x04 => out.push(&[if len == 2 { 1 } else { 2 }]),
                    0x06 => true,
                    _ => out.push(&[size as u8]),
                };
                out.push(&entry[..size]);
            } else if entry.len() != size || !out.push(entry) {
                break;
            }
        }
        if size == 0 {
            error(start, NOT_FOUND)
        } else {
            out
        }
    }
    fn write(&mut self, i: usize, op: u8, data: &[u8]) -> Result<Option<(Port, Report)>, u8> {
        let how = if op == 0x52 { COMMAND } else { WRITE };
        match TABLE[i] {
            Item::Wanted(_) => (),
            Item::Report(..) | Item::Ignored(_) if allows(i, how) => (),
            _ => return Err(NO_WRITE),
        }
        match TABLE[i] {
            Item::Ignored(_) => Ok(None),
            _ if !self.encrypted => Err(NOT_ENCRYPTED),
            Item::Wanted(port) => {
                let &[on, _] = data else {
                    return Err(WRONG_LENGTH);
                };
                self.wanted[port] = Some(on & 1 != 0);
                Ok(None)
            }
            Item::Report(_, i) => {
                let report = data.try_into().map_err(|_| WRONG_LENGTH)?;
                Ok(Some((port(i), report)))
            }
            _ => Err(NO_WRITE),
        }
    }
    /// A whole message to this server.
    fn request(&mut self, message: &[u8], whole: usize) -> Option<(Port, Report)> {
        let op = message[0];
        if let 0x04 | 0x06 | 0x08 | 0x10 = op {
            self.answer = Some(self.find(message));
            return None;
        }
        // `Tunnel::hear` has looked at the handle.
        let handle = u16::from_le_bytes([message[1], message[2]]);
        let data = &message[3..];
        let mut asked = None;
        let result = match (at(handle), op) {
            (None, _) => Err(INVALID_HANDLE),
            (Some(_), 0x12 | 0x52) if whole > message.len() => Err(WRONG_LENGTH),
            (Some(i), 0x12 | 0x52) => self.write(i, op, data).map(|report| {
                asked = report;
                self.packet(&[0x13])
            }),
            (Some(i), 0x0a | 0x0c) => self.value(i).and_then(|(value, len)| {
                let skip = match *data {
                    [low, high] if op == 0x0c => u16::from_le_bytes([low, high]).into(),
                    [] if op == 0x0a => 0,
                    _ => return Err(INVALID_PDU),
                };
                let rest = value[..len].get(skip..).ok_or(INVALID_OFFSET)?;
                let mut out = self.packet(&[op + 1]);
                out.fill(rest);
                Ok(out)
            }),
            _ => Err(UNSUPPORTED),
        };
        // A command has no answer.
        if op != 0x52 {
            self.answer = Some(result.unwrap_or_else(|code| self.error(op, handle, code)))
        }
        asked
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Change {
    Linked,
    Encrypted,
    Gone,
}
/// The link to the host, if there is one. The one to the right hand is not
/// looked at.
#[derive(Default)]
pub struct Tunnel(Option<Link>);
fn half(bytes: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_le_bytes([*bytes.get(at)?, *bytes.get(at + 1)?]))
}
/// The handle of the link, whether a message starts here, and the bytes.
fn acl(packet: &[u8]) -> Option<(u16, bool, &[u8])> {
    let (head, len) = (half(packet, 0)?, half(packet, 2)?);
    let bytes = packet.get(4..4 + usize::from(len))?;
    Some((head & 0x0fff, head >> 12 & 3 != 1, bytes))
}
impl Tunnel {
    fn link(&mut self, handle: u16) -> Option<&mut Link> {
        self.0.as_mut().filter(|l| l.handle == handle)
    }
    pub fn encrypted(&self) -> bool {
        self.0.as_ref().is_some_and(|l| l.encrypted)
    }
    /// An event on its way to RMK: code, length, parameters.
    pub fn event(&mut self, event: &mut [u8]) -> Option<Change> {
        let &mut [code, len, ref mut p @ ..] = event else {
            return None;
        };
        let p = p.get_mut(..len.into())?;
        match code {
            // The connection is complete, and this is its peripheral.
            0x3e => {
                let &mut [0x01 | 0x0a | 0x29, 0, low, high, 1, ..] = p else {
                    return None;
                };
                self.0 = Some(Link::new(u16::from_le_bytes([low, high]) & 0x0fff));
                Some(Change::Linked)
            }
            0x05 => {
                self.link(half(p, 1)? & 0x0fff)?;
                self.0 = None;
                Some(Change::Gone)
            }
            0x08 | 0x59 => {
                let (done, on) = (p.first() == Some(&0), *p.get(3)? != 0);
                let link = self.link(half(p, 1)? & 0x0fff)?;
                link.encrypted = done && on;
                link.encrypted.then_some(Change::Encrypted)
            }
            0x13 => {
                let (&mut count, entries) = p.split_first_mut()?;
                for entry in { entries.as_chunks_mut::<4>().0 }
                    .iter_mut()
                    .take(count.into())
                {
                    let (handle, n) = (half(entry, 0)?, half(entry, 2)?);
                    if let Some(link) = self.link(handle & 0x0fff) {
                        entry[2..].copy_from_slice(&link.sent.complete(n).to_le_bytes())
                    }
                }
                None
            }
            _ => None,
        }
    }
    /// A packet from a peer. False: it is for RMK. The answer waits for
    /// `due`, and what Studio asks is for the caller.
    pub fn hear(&mut self, packet: &[u8]) -> (bool, Option<(Port, Report)>) {
        let Some((handle, first, bytes)) = acl(packet) else {
            return (false, None);
        };
        let Some(link) = self.link(handle) else {
            return (false, None);
        };
        if first {
            link.incoming = Incoming::Passes;
            let (Some(whole), Some(channel)) = (half(bytes, 0), half(bytes, 2)) else {
                return (false, None);
            };
            let (message, whole) = (&bytes[4..], usize::from(whole));
            let (Some(&op), Some(start)) = (message.first(), half(message, 1)) else {
                // No controller cuts a message before the handle that it is
                // about. RMK would say that there is no such handle.
                return (false, None);
            };
            if channel != ATT || message.len() > whole {
                return (false, None);
            }
            // Read, read a part, write, prepare to write, write as a command.
            let about_one = [0x0a, 0x0c, 0x12, 0x16, 0x52].contains(&op);
            let search = [0x04, 0x06, 0x08, 0x10].contains(&op);
            if op == 0x02 {
                link.offered = start
            }
            if !(about_one || search) || start < BASE {
                let beyond = half(message, 3).is_some_and(|end| end >= BASE);
                let mut copy = [0; LONGEST_SEARCH];
                let keep = search && beyond && message.len() == whole && whole <= copy.len();
                link.search = keep.then(|| {
                    copy[..whole].copy_from_slice(message);
                    (copy, whole)
                });
                return (false, None);
            }
            link.incoming = Incoming::Ours {
                message: [0; 3 + REPORT],
                have: 0,
                whole,
            }
        }
        let new = if first { &bytes[4..] } else { bytes };
        let Incoming::Ours {
            message,
            have,
            whole,
        } = &mut link.incoming
        else {
            return (false, None);
        };
        // What is longer than any request here is counted, but not kept.
        for (to, b) in message.iter_mut().skip(*have).zip(new) {
            *to = *b
        }
        *have += new.len();
        if *have < *whole {
            return (true, None);
        }
        let (message, whole) = (*message, *whole);
        link.incoming = Incoming::Ours {
            message,
            have: 0,
            whole: usize::MAX,
        };
        (
            true,
            link.request(&message[..whole.min(message.len())], whole),
        )
    }
    /// A packet from RMK, to be sent as it then is.
    pub fn pass(&mut self, packet: &mut [u8; PACKET]) {
        let Some((handle, first, bytes)) = acl(packet) else {
            return;
        };
        let len = bytes.len();
        let Some(link) = self.link(handle) else {
            return;
        };
        link.sent.add(false);
        if !first {
            link.open = link.open.saturating_sub(len);
            return;
        }
        let bytes = &mut packet[4..4 + len];
        let (Some(whole), Some(channel)) = (half(bytes, 0), half(bytes, 2)) else {
            return;
        };
        link.open = (usize::from(whole) + 4).saturating_sub(len);
        if channel != ATT || link.open > 0 {
            return;
        }
        let message = &mut bytes[4..];
        let search = match message.first() {
            // Notifications come at any time.
            Some(0x1b | 0x1d) | None => return,
            _ => link.search.take(),
        };
        let cut = |ends: &mut [u8]| {
            if ends == [0xff; 2] {
                ends.copy_from_slice(&(BASE - 1).to_le_bytes())
            }
        };
        match message {
            [0x03, low, high] => {
                link.mtu = link.offered.min(u16::from_le_bytes([*low, *high])).max(23)
            }
            [0x07, entries @ ..] => {
                for entry in entries.as_chunks_mut::<4>().0 {
                    cut(&mut entry[2..])
                }
            }
            [0x11, size, entries @ ..] if *size >= 4 => {
                for entry in entries.chunks_exact_mut((*size).into()) {
                    cut(&mut entry[2..4])
                }
            }
            &mut [0x01, op, _, _, NOT_FOUND] => {
                if let Some((request, len)) = search
                    && request[0] == op
                {
                    let found = link.find(&request[..len]);
                    // Also if it is an error: the same one, or that more is
                    // needed to read what is here.
                    packet[..found.len].copy_from_slice(found.bytes())
                }
            }
            _ => (),
        }
    }
    /// What Studio gets to its question.
    pub fn reply(&mut self, port: Port, report: Report) {
        if let Some(link) = &mut self.0 {
            link.replies[port.index()] = Some(report)
        }
    }
    /// What it is told by itself. Only the latest counts.
    pub fn tell(&mut self, port: Port, report: Report) {
        if let Some(link) = &mut self.0 {
            link.news[port.index()] = Some(report)
        }
    }
    /// The next packet from here that may go out now. It counts as sent.
    pub fn due(&mut self) -> Option<Packet> {
        let link = self.0.as_mut()?;
        let ours = link.sent.ours.count_ones();
        if link.open > 0 || ours >= OURS {
            return None;
        }
        let packet = match link.answer.take() {
            Some(answer) => answer,
            None => {
                let ready = link.encrypted && usize::from(link.mtu) >= 3 + REPORT;
                if !ready || ours + 1 >= OURS {
                    return None;
                }
                let mut waiting = link.replies.iter_mut().chain(&mut link.news).enumerate();
                let (i, report) = waiting.find_map(|(i, r)| r.take().map(|r| (i % 4, r)))?;
                if link.wanted[i] == Some(false) {
                    return self.due();
                }
                let [low, high] = REPORTS[i].to_le_bytes();
                let mut packet = link.packet(&[0x1b, low, high]);
                packet.push(&report);
                packet
            }
        };
        link.sent.add(true);
        Some(packet)
    }
}

/// What a scan response says: the service for Web Bluetooth, by which a
/// browser finds the keyboard.
pub fn scan_response() -> [u8; 18] {
    let mut out = [0; 18];
    out[..2].copy_from_slice(&[17, 0x07]);
    out[2..].copy_from_slice(&tunnel(0x3372).bytes().0);
    out
}
