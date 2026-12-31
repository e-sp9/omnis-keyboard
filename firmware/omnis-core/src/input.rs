//! Physical events in typing order -> press/release edges for RMK.
//! What a key does is looked up when it is pressed and kept until its release,
//! including across OS, layer and setting changes. The rules are those of the
//! tester in Omnis Studio, with one addition: a key with nothing assigned
//! changes nothing for the others either.
use crate::config::{Config, Feel, LAYERS, MACROS, SLOTS, Step, Turn};
use core::cell::Cell;

pub const SPACE: u8 = 34;
pub const ENTER: u8 = 38;
pub const NAV: u8 = 37;
pub const VOICE: u8 = 32;
pub const SHIFT: u8 = 33;
pub const PRIMARY: u8 = 35;
pub const ALT: u8 = 36;
/// The long key behind the drum. Nothing is assigned to it at first.
pub const MACRO: u8 = 39;
/// Keys of both hands.
pub const KEYS: usize = 40;
/// Codes past those of HID, for what RMK does itself: the next Bluetooth
/// profile, USB or Bluetooth, profiles 1 to 3, and the previous one.
pub const PROFILE: u8 = 240;
pub const TRANSPORT: u8 = 241;
pub const SELECT: u8 = 242;
pub const PREVIOUS: u8 = 245;
/// The one layer on which the ball scrolls.
const SCROLL: usize = 3;
/// Where the codes of the mouse begin, and those of the modifiers.
const BUTTONS: u8 = 0xcd;
const CTRL: u8 = 0xe0;
const SHIFTS: u8 = 2;
/// Time from one stroke of a macro to the next.
const PACE: u32 = 10;
/// Strokes that wait for one key to be decided, and macros for the one that
/// plays. More than ten fingers make in the time.
const STROKES: usize = 32;
const PLAYS: usize = 8;
/// After this many edges the rest waits for the next `tick`, so the caller
/// needs room for `EDGES` in each call.
const PAUSE: usize = 32;
pub const EDGES: usize = 160;

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum Os {
    #[default]
    Mac,
    Windows,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Edge {
    pub code: u8,
    pub down: bool,
}
impl Edge {
    /// Its bit in the mouse report, if it is a mouse button.
    pub fn button(self) -> u8 {
        match self.code {
            0xd1..=0xd8 => 1 << (self.code - 0xd1),
            _ => 0,
        }
    }
}
pub(crate) type Emit<'a> = &'a mut dyn FnMut(Edge);

/// Whether time `t` has come by `now`.
fn past(t: u32, now: u32) -> bool {
    now.wrapping_sub(t).cast_signed() >= 0
}
/// Modifiers and the key of a code, as this keyboard sends them. The bits are
/// those of the HID report. None: the code is no key.
fn wire(code: u16) -> Option<(u8, u8)> {
    let key = code as u8;
    let mods = (code >> 8 & 15) as u8;
    Some(match code {
        0x7e00..=0x7e02 => (0, SELECT + (code & 3) as u8),
        0x7e03 => (0, PROFILE),
        0x7e04 => (0, PREVIOUS),
        0x7e06 => (0, TRANSPORT),
        0x0000..=0x1fff if !(4..0xe8).contains(&key) => return None,
        0x0000..=0x0fff => (mods, key),
        0x1000..=0x1fff => (mods << 4, key),
        _ => return None,
    })
}
/// Either hand's modifiers as those of the left.
fn either(mods: u8) -> u8 {
    (mods | mods >> 4) & 15
}
/// The modifiers that this code is made of, if it is of nothing else.
fn modifiers(code: u16) -> u8 {
    match wire(code) {
        Some((mods, key @ CTRL..=0xe7)) => mods | 1 << (key - CTRL),
        _ => 0,
    }
}
/// The layer that a code opens while it is held, or for one key.
fn layer_of(code: u16) -> Option<usize> {
    let layer = usize::from(code & 31);
    (matches!(code, 0x5220..=0x523f | 0x5280..=0x529f) && layer < LAYERS).then_some(layer)
}
fn is_once(code: u16) -> bool {
    matches!(code, 0x5280..=0x52bf)
}
/// The keys of the right hand, one bit for each.
pub const RIGHT: u64 = {
    let mut bits = 0;
    let mut k = 0;
    while k < KEYS as u8 {
        bits |= (is_right(k) as u64) << k;
        k += 1
    }
    bits
};
const fn is_letter(k: u8) -> bool {
    k < 30
}
const fn is_right(k: u8) -> bool {
    if is_letter(k) {
        k % 10 >= 5
    } else {
        k >= ALT && k <= ENTER
    }
}

/// What a key does by the way it is pressed.
#[derive(Clone, Copy)]
struct Multi {
    tap: u16,
    hold: u16,
    double: u16,
    /// Tapped, then pressed again and held.
    again: u16,
    term: u32,
}
impl Multi {
    fn repeats(&self) -> bool {
        self.double != 0 || self.again != 0
    }
    fn held(&self, second: bool) -> u16 {
        match self.hold {
            _ if second && self.again != 0 => self.again,
            0 => self.tap,
            hold => hold,
        }
    }
}
#[derive(Default, Clone, Copy)]
enum Press {
    #[default]
    Up,
    /// Down since then, and perhaps part of a combo.
    Combo(u32),
    /// Down since then, for the second time in a row or not. How long and
    /// what else is pressed decides what it does.
    Open(Multi, u32, bool),
    Held(u16),
    /// Down, and nothing comes of it any more.
    Spent,
}
#[derive(Default, Clone, Copy)]
struct Stroke {
    key: u8,
    down: bool,
    at: u32,
}
/// A short list in the order things happened.
#[derive(Clone, Copy)]
struct List<T, const N: usize> {
    items: [T; N],
    len: usize,
}
impl<T: Copy + Default, const N: usize> Default for List<T, N> {
    fn default() -> Self {
        Self {
            items: [T::default(); N],
            len: 0,
        }
    }
}
impl<T: Copy, const N: usize> List<T, N> {
    fn all(&self) -> &[T] {
        &self.items[..self.len]
    }
    fn full(&self) -> bool {
        self.len == N
    }
    fn insert(&mut self, i: usize, item: T) {
        if !self.full() {
            self.items.copy_within(i..self.len, i + 1);
            self.items[i] = item;
            self.len += 1
        }
    }
    fn push(&mut self, item: T) {
        self.insert(self.len, item)
    }
    fn remove(&mut self, i: usize) {
        self.items.copy_within(i + 1..self.len, i);
        self.len -= 1
    }
    fn retain(&mut self, keep: impl Fn(&T) -> bool) {
        for i in (0..self.len).rev() {
            if !keep(&self.items[i]) {
                self.remove(i)
            }
        }
    }
}
/// Whose stroke the borrowed modifiers belong to.
#[derive(Clone, Copy, PartialEq)]
enum Owner {
    Nobody,
    Key(u8),
    Macro,
}

pub struct Layout {
    config: Config,
    keys: [Press; KEYS],
    /// Where the fingers are, one bit for each key.
    fingers: u64,
    /// How many of the keys that are down hold each code.
    refs: [u8; 256],
    /// The latest stroke may need modifiers that no finger holds, as a symbol
    /// does, or not want one that is held. That lasts until its release or
    /// the next stroke, so typing on before letting go of it does no harm.
    owner: Owner,
    added: u8,
    hidden: u8,
    /// Keys in `Press::Combo`, the first one first.
    combo: List<u8, 4>,
    /// Tapped once. Pressed again before this time it is a double tap.
    tapped: Option<(u8, Multi, u32)>,
    /// Strokes since a key that is not decided by the next key pressed, and
    /// how many of them have been weighed against it.
    queue: List<Stroke, STROKES>,
    seen: usize,
    /// The last run was cut short.
    more: bool,
    moved: Option<u32>,
    pressed: Option<u32>,
    /// The code of a modifier or layer for the next key only.
    once: u16,
    /// Capitals until the end of the word.
    caps: bool,
    /// What the repeat key does.
    last: u16,
    plays: List<u8, PLAYS>,
    step: usize,
    due: Option<u32>,
}
impl Default for Layout {
    fn default() -> Self {
        Self {
            config: Config::default(),
            keys: [Press::Up; KEYS],
            fingers: 0,
            refs: [0; 256],
            owner: Owner::Nobody,
            added: 0,
            hidden: 0,
            combo: List::default(),
            tapped: None,
            queue: List::default(),
            seen: 0,
            more: false,
            moved: None,
            pressed: None,
            once: 0,
            caps: false,
            last: 0,
            plays: List::default(),
            step: 0,
            due: None,
        }
    }
}

/// The codes on their way out, and the modifiers around them.
impl Layout {
    fn shown(&self, code: u8) -> bool {
        let hidden = (CTRL..=0xe7).contains(&code) && self.hidden & 1 << (code & 3) != 0;
        self.refs[usize::from(code)] > 0 && !hidden
    }
    fn change(&mut self, code: u8, down: bool, out: Emit) {
        let before = self.shown(code);
        let n = &mut self.refs[usize::from(code)];
        *n = if down { *n + 1 } else { *n - 1 };
        if self.shown(code) != before {
            out(Edge { code, down })
        }
    }
    fn change_mods(&mut self, mods: u8, down: bool, out: Emit) {
        for i in 0..8 {
            let i = if down { i } else { 7 - i };
            if mods & 1 << i != 0 {
                self.change(CTRL + i, down, out)
            }
        }
    }
    fn change_code(&mut self, code: u16, down: bool, out: Emit) {
        let Some((mods, key)) = wire(code) else {
            return;
        };
        if down {
            self.change_mods(mods, true, out)
        }
        self.change(key, down, out);
        if !down {
            self.change_mods(mods, false, out)
        }
    }
    /// Keep modifiers that are held from the host.
    fn hide(&mut self, mods: u8, out: Emit) {
        let before: [bool; 8] = core::array::from_fn(|i| self.shown(CTRL + i as u8));
        self.hidden = mods;
        for (code, before) in (CTRL..).zip(before) {
            let down = self.shown(code);
            if down != before {
                out(Edge { code, down })
            }
        }
    }
    /// The next stroke is this one's, with these modifiers added and those
    /// hidden. What the one before had borrowed goes back.
    fn borrow(&mut self, owner: Owner, add: u8, hide: u8, out: Emit) {
        self.change_mods(add, true, out);
        let old = core::mem::replace(&mut self.added, add);
        self.change_mods(old, false, out);
        self.hide(hide, out);
        self.owner = owner
    }
    fn give_back(&mut self, owner: Owner, out: Emit) {
        if self.owner == owner {
            self.borrow(Owner::Nobody, 0, 0, out)
        }
    }
    /// The modifiers that are held as keys of their own.
    fn mods(&self) -> u8 {
        self.keys.iter().fold(0, |all, p| match p {
            Press::Held(code) => all | modifiers(*code),
            _ => all,
        })
    }

    /// Key `k` does this from now on until `release`.
    fn act(&mut self, k: u8, code: u16, out: Emit) {
        self.keys[usize::from(k)] = Press::Spent;
        match code {
            0x7c73 => self.caps = !self.caps,
            0x7c79 if self.last >> 8 == 0x77 => self.act(k, self.last, out),
            0x7c79 => {
                if let Some((mods, key)) = wire(self.last) {
                    let hide = either(self.mods()) & !mods;
                    self.borrow(Owner::Key(k), mods, hide, out);
                    self.hold(k, key.into(), out)
                }
            }
            0x7e10 => _ = self.config.set_os(Os::Mac),
            0x7e11 => _ = self.config.set_os(Os::Windows),
            _ if (0x7700..0x7700 + u16::from(MACROS)).contains(&code) => {
                self.last = code;
                self.plays.push(code as u8)
            }
            _ if is_once(code) => {
                if layer_of(code).is_some() || code & 0xffe0 == 0x52a0 && code & 15 != 0 {
                    self.once = code
                }
            }
            _ if layer_of(code).is_some() => self.hold(k, code, out),
            _ => match wire(code) {
                Some((_, CTRL..=u8::MAX)) => self.hold(k, code, out),
                Some(_) => self.stroke(k, code, out),
                None => (),
            },
        }
    }
    fn hold(&mut self, k: u8, code: u16, out: Emit) {
        self.keys[usize::from(k)] = Press::Held(code);
        if let Some((_, key @ ..BUTTONS)) = wire(code)
            && self.shown(key)
        {
            // Another key holds the same one. The host sees two strokes.
            for down in [false, true] {
                out(Edge { code: key, down })
            }
        }
        self.change_code(code, true, out)
    }
    /// A key that types, with all that may change what it types.
    fn stroke(&mut self, k: u8, code: u16, out: Emit) {
        let held = either(self.mods());
        let swap = self.config.swap(code, held);
        let (sent, off) = swap.unwrap_or((code, 0));
        let Some((mut mods, key)) = wire(sent) else {
            return;
        };
        if swap.is_none() {
            let mut add = 0;
            if layer_of(self.once).is_none() {
                add |= (core::mem::take(&mut self.once) & 15) as u8
            }
            if self.caps {
                match code {
                    4..=29 => add |= SHIFTS,
                    // Digits, minus and underscore, backspace and delete.
                    0x1e..=0x27 | 0x2d | 0x022d | 0x2a | 0x4c => (),
                    _ => self.caps = false,
                }
            }
            mods |= add & !either(mods)
        }
        let hide = off & !either(mods);
        let all = either(mods) | held & !hide;
        self.last = u16::from(all) << 8 | u16::from(key);
        self.borrow(Owner::Key(k), mods, hide, out);
        self.hold(k, key.into(), out)
    }
    fn release(&mut self, k: u8, out: Emit) {
        if let Press::Held(code) = core::mem::take(&mut self.keys[usize::from(k)]) {
            self.change_code(code, false, out);
            self.give_back(Owner::Key(k), out)
        }
    }
    /// A tap that is over by now. The finger may be on the key again.
    fn tap(&mut self, k: u8, code: u16, out: Emit) {
        let state = self.keys[usize::from(k)];
        self.act(k, code, out);
        self.release(k, out);
        self.keys[usize::from(k)] = state
    }
}

/// Which code it is: layers, combos, and taps or holds.
impl Layout {
    /// The highest layer that is open, with keys that are not decided yet
    /// counted as held or not: those that open one by a hold, and those that
    /// wait for a combo.
    fn layer_with(&self, open_too: bool, combo_too: bool) -> usize {
        let mut open = 1u8;
        let mut add = |code| open |= layer_of(code).map_or(0, |l| 1 << l);
        for (k, p) in self.keys.iter().enumerate() {
            match p {
                Press::Held(code) => add(*code),
                Press::Open(m, _, second) if open_too => add(m.held(*second)),
                Press::Combo(_) if combo_too => {
                    let layer = self.layer_with(open_too, false);
                    add(self.multi(self.config.key(layer, k)).held(false))
                }
                _ => (),
            }
        }
        add(self.once);
        if self.config.tri() && open & 0b110 == 0b110 {
            open |= 0b1000
        }
        open.ilog2() as usize
    }
    /// The layer that is in effect.
    pub fn layer(&self) -> usize {
        self.layer_with(false, false)
    }
    /// The one that a key pressed now would be on.
    fn soon(&self) -> usize {
        self.layer_with(true, true)
    }
    pub fn scrolls(&self) -> bool {
        self.layer() == SCROLL
    }
    fn multi(&self, code: u16) -> Multi {
        let low = code & 0xff;
        let ([tap, hold, double, again], ms) = match code {
            0x2000..=0x3fff => {
                let mods = code >> 8 & 15;
                let last = mods.checked_ilog2().unwrap_or(0) as u16;
                let key = u16::from(CTRL) + last;
                let hold = code & 0x1000 | (mods & !(1 << last)) << 8 | key;
                ([low, if mods == 0 { 0 } else { hold }, 0, 0], 0)
            }
            0x4000..=0x4fff => ([low, 0x5220 | code >> 8 & 15, 0, 0], 0),
            0x5700..=0x57ff if usize::from(low) < SLOTS => {
                let [codes @ .., ms] = self.config.morse(low.into());
                (codes, ms)
            }
            _ => ([code, 0, 0, 0], 0),
        };
        Multi {
            tap,
            hold,
            double,
            again,
            term: self.feel().hold(ms),
        }
    }
    fn feel(&self) -> Feel {
        self.config.feel()
    }
    /// J, K and L are the buttons of the ball that has just moved.
    fn click(&self, k: u8, layer: usize, at: u32) -> Option<u16> {
        let recent = |t| at.wrapping_sub(t) < self.config.click_ms();
        let button = *[0xd1, 0xd3, 0xd2].get(usize::from(k.checked_sub(16)?))?;
        (layer == 0 && self.moved.is_some_and(recent)).then_some(button)
    }
    /// Whether these keys and `k` are a combo, or could become one: what it
    /// makes, and if a larger one may still follow.
    fn matching(&self, keys: &[u8], k: u8) -> Option<(Option<u16>, bool)> {
        let mut ids = List::<u8, 4>::default();
        keys.iter().for_each(|&k| ids.push(k));
        if ids.full() {
            return None;
        }
        ids.push(k);
        let layer = self.layer_with(true, false);
        let found = (0..SLOTS).filter_map(|i| self.config.together(i, layer, ids.all()));
        found.fold(None, |all: Option<(Option<u16>, bool)>, one| {
            let (whole, more) = all.unwrap_or_default();
            Some((whole.or(one), more || one.is_none()))
        })
    }
    /// The key that the next one pressed does not decide.
    fn guard(&self) -> Option<u8> {
        if self.feel().on_press {
            return None;
        }
        let open = |p: &Press| matches!(p, Press::Open(..));
        self.keys.iter().position(open).map(|k| k as u8)
    }
    /// A key comes that means something, so what waited for it is decided.
    /// The layer it is on, and whether it came right after another.
    fn arrive(&mut self, k: u8, at: u32, out: Emit) -> (usize, bool) {
        if let Some((i, m, _)) = self.tapped.take_if(|t| t.0 != k) {
            self.tap(i, m.tap, out)
        }
        if self.feel().on_press {
            (0..KEYS as u8)
                .filter(|&i| i != k)
                .for_each(|i| self.nested(i, k, out))
        }
        let idle = u32::from(self.feel().idle_ms);
        let before = self.pressed.replace(at);
        let quick = before.is_some_and(|t| at.wrapping_sub(t) < idle);
        let layer = self.layer();
        if layer_of(self.once).is_some() {
            self.once = 0
        }
        (layer, quick)
    }
    /// Another key has been used while `k` was open.
    fn nested(&mut self, k: u8, other: u8, out: Emit) {
        let Press::Open(m, _, second) = self.keys[usize::from(k)] else {
            return;
        };
        let rolled = self.feel().opposite
            && is_letter(k)
            && is_letter(other)
            && is_right(k) == is_right(other);
        self.act(k, if rolled { m.tap } else { m.held(second) }, out)
    }
    fn begin(&mut self, k: u8, at: u32, out: Emit) {
        let (layer, quick) = self.arrive(k, at, out);
        if let Some(button) = self.click(k, layer, at) {
            return self.act(k, button, out);
        }
        if let Some((_, m, _)) = self.tapped.take() {
            self.keys[usize::from(k)] = Press::Open(m, at, true);
            return;
        }
        let m = self.multi(self.config.key(layer, k.into()));
        if !m.repeats() && (m.tap == 0 || m.hold == 0) {
            self.act(k, m.held(false), out)
        } else if quick && is_letter(k) {
            self.act(k, m.tap, out)
        } else {
            self.keys[usize::from(k)] = Press::Open(m, at, false)
        }
    }
    /// The time for a combo is over: the whole of it, or its keys one by one.
    /// So many of them are back at the front of the queue.
    fn flush(&mut self, at: u32, out: Emit) -> usize {
        let combo = core::mem::take(&mut self.combo);
        let Some((&last, rest)) = combo.all().split_last() else {
            return 0;
        };
        if let Some((Some(code), _)) = self.matching(rest, last) {
            // The first key carries the result, so a held combo stays held.
            // One with modifiers is a shortcut, and those happen once.
            let first = combo.all()[0];
            for &k in combo.all() {
                self.keys[usize::from(k)] = Press::Spent
            }
            self.arrive(first, at, out);
            self.act(first, code, out);
            if wire(code).is_some_and(|(mods, key)| mods != 0 && key < CTRL) {
                self.release(first, out);
                self.keys[usize::from(first)] = Press::Spent
            }
            return 0;
        }
        let mut behind = 0;
        for &k in combo.all() {
            let Press::Combo(since) = core::mem::take(&mut self.keys[usize::from(k)]) else {
                continue;
            };
            if self.guard().is_none() {
                self.begin(k, since, out)
            } else {
                // The one before is open, so this one waits with the others.
                let stroke = Stroke {
                    key: k,
                    down: true,
                    at: since,
                };
                self.queue.insert(behind, stroke);
                behind += 1
            }
        }
        behind
    }
    /// The next stroke, with nothing in its way. If a combo that was waiting
    /// comes first, this one goes back behind so many others.
    fn take(&mut self, e: Stroke, out: Emit) -> Option<usize> {
        let Stroke { key: k, down, at } = e;
        let i = usize::from(k);
        let waiting = self.combo.len > 0;
        if !down {
            if self.combo.all().contains(&k) {
                return Some(self.flush(at, out));
            }
            self.finish(k, at, out);
            return None;
        }
        if waiting && let Some((_, more)) = self.matching(self.combo.all(), k) {
            self.combo.push(k);
            self.keys[i] = Press::Combo(at);
            if !more {
                self.flush(at, out);
            }
            return None;
        }
        let alone = self.matching(&[], k).is_some();
        let soon = self.soon();
        let click = self.click(k, soon, at).is_some();
        if !alone && !click && self.idle(k, soon) {
            self.keys[i] = Press::Spent
        } else if waiting {
            return Some(self.flush(at, out));
        } else if alone && !click {
            self.keys[i] = Press::Combo(at);
            self.combo.push(k)
        } else {
            self.begin(k, at, out)
        }
        None
    }
    /// Nothing is assigned to it on this layer.
    fn idle(&self, k: u8, layer: usize) -> bool {
        let again = self.tapped.is_some_and(|t| t.0 == k);
        let m = self.multi(self.config.key(layer, k.into()));
        !again && [m.tap, m.hold, m.double, m.again] == [0; 4]
    }
    fn finish(&mut self, k: u8, at: u32, out: Emit) {
        let i = usize::from(k);
        if let Press::Open(m, _, second) = self.keys[i] {
            if !second && m.repeats() {
                self.keys[i] = Press::Up;
                self.tapped = Some((k, m, at.wrapping_add(m.term)));
                return;
            }
            if second && m.double != 0 {
                self.act(k, m.double, out)
            } else {
                if second {
                    // Two quick taps of a key with nothing for them.
                    self.tap(k, m.tap, out)
                }
                self.act(k, m.tap, out)
            }
        }
        self.release(k, out)
    }

    /// The next time at which something is decided without a key.
    fn next(&self, now: u32) -> Option<u32> {
        let combo = self.combo.all().first().map(|&k| k.into());
        let times = self.keys.iter().enumerate().filter_map(|(k, p)| match *p {
            Press::Combo(t) if Some(k) == combo => Some(t.wrapping_add(self.feel().combo())),
            Press::Open(m, t, _) => Some(t.wrapping_add(m.term)),
            _ => None,
        });
        let times = times.chain(self.tapped.map(|t| t.2));
        times.min_by_key(|t| t.wrapping_sub(now).cast_signed())
    }
    fn expire(&mut self, due: u32, out: Emit) {
        if let Some(&first) = self.combo.all().first()
            && let Press::Combo(t) = self.keys[usize::from(first)]
            && t.wrapping_add(self.feel().combo()) == due
        {
            self.flush(due, out);
        } else if let Some((k, m, _)) = self.tapped.take_if(|t| t.2 == due) {
            self.tap(k, m.tap, out)
        } else {
            for k in 0..KEYS as u8 {
                if let Press::Open(m, t, _) = self.keys[usize::from(k)]
                    && t.wrapping_add(m.term) == due
                {
                    return self.decide(k, out);
                }
            }
        }
    }
    /// It is a hold now.
    fn decide(&mut self, k: u8, out: Emit) {
        if let Press::Open(m, _, second) = self.keys[usize::from(k)] {
            self.act(k, m.held(second), out)
        }
    }
    /// Everything up to `now`, each at its own time.
    fn run(&mut self, now: u32, out: Emit) {
        let edges = Cell::new(0);
        let out: Emit = &mut |e| {
            edges.set(edges.get() + 1);
            out(e)
        };
        self.more = false;
        loop {
            let guard = self.guard();
            if guard.is_none() {
                self.seen = 0
            }
            let next = self.queue.all().get(self.seen).copied();
            let until = next.map_or(now, |e| e.at);
            if let Some(due) = self.next(until)
                && past(due, until)
            {
                self.expire(due, out)
            } else if let Some(e) = next {
                match guard {
                    None => {
                        self.queue.remove(0);
                        if let Some(behind) = self.take(e, out) {
                            self.queue.insert(behind, e)
                        }
                    }
                    Some(open) => self.weigh(open, e, out),
                }
            } else {
                return;
            }
            if edges.get() >= PAUSE {
                self.more = true;
                return;
            }
        }
    }
    /// A stroke while `open` is not decided.
    fn weigh(&mut self, open: u8, e: Stroke, out: Emit) {
        let before = &self.queue.all()[..self.seen];
        if e.down {
            if self.idle(e.key, self.layer()) && self.idle(e.key, self.soon()) {
                self.queue.remove(self.seen);
                self.keys[usize::from(e.key)] = Press::Spent
            } else {
                self.seen += 1
            }
        } else if before.iter().any(|q| q.key == e.key) {
            if self.feel().permissive {
                self.nested(open, e.key, out)
            } else {
                self.seen += 1
            }
        } else {
            self.queue.remove(self.seen);
            self.finish(e.key, e.at, out)
        }
    }
}

impl Layout {
    pub fn config(&self) -> &Config {
        &self.config
    }
    /// New settings. What is held stays what it was.
    pub fn configure(&mut self, config: &Config) {
        self.config = config.clone()
    }
    pub fn motion(&mut self, now: u32) {
        self.moved = Some(now)
    }
    /// The ball did something else: the letters are letters again.
    pub(crate) fn still(&mut self) {
        self.moved = None
    }
    /// No key is down, except perhaps Shift.
    pub(crate) fn only_shift(&self) -> bool {
        self.queue.len == 0
            && self.keys.iter().all(|p| match p {
                Press::Up => true,
                Press::Held(code) => {
                    let mods = modifiers(*code);
                    mods != 0 && either(mods) == SHIFTS
                }
                _ => false,
            })
    }
    /// Milliseconds until `tick` has something to do.
    pub(crate) fn wait(&self, now: u32) -> Option<u32> {
        if self.more {
            return Some(1);
        }
        let play = (self.plays.len > 0).then(|| self.due.unwrap_or(now));
        let left = |t: u32| t.wrapping_sub(now).cast_signed().max(0).cast_unsigned();
        [self.next(now), play].into_iter().flatten().map(left).min()
    }
    pub fn tick(&mut self, now: u32, out: Emit) {
        self.run(now, out);
        self.play(now, out)
    }
    /// One stroke of a macro at a time, so nothing else has to wait for it.
    fn play(&mut self, now: u32, out: Emit) {
        while let Some(&slot) = self.plays.all().first() {
            if !past(*self.due.get_or_insert(now), now) {
                return;
            }
            let step = self.config.step(slot, self.step);
            self.step += 1;
            match step {
                Some(Step::Wait(ms)) => self.due = Some(now.wrapping_add(ms.into())),
                Some(Step::Tap(code)) => {
                    self.due = Some(now.wrapping_add(PACE));
                    self.play_one(code, out)
                }
                None => {
                    self.plays.remove(0);
                    self.step = 0;
                    self.due = None;
                    self.give_back(Owner::Macro, out)
                }
            }
        }
    }
    /// Macros type as if nothing else were held.
    fn play_one(&mut self, code: u16, out: Emit) {
        let Some((mods, key @ ..PROFILE)) = wire(code) else {
            return;
        };
        self.borrow(Owner::Macro, 0, 15, out);
        let mods_to = |down: bool, out: Emit| {
            for i in 0..8 {
                let i = if down { i } else { 7 - i };
                if mods & 1 << i != 0 {
                    out(Edge {
                        code: CTRL + i,
                        down,
                    })
                }
            }
        };
        mods_to(true, out);
        // A key that a finger holds is let go and pressed once more.
        let held = self.shown(key);
        for down in [!held, held] {
            out(Edge { code: key, down })
        }
        mods_to(false, out)
    }
    pub fn event(&mut self, k: u8, down: bool, now: u32, out: Emit) {
        if usize::from(k) >= KEYS || (self.fingers & 1 << k != 0) == down {
            return;
        }
        self.fingers ^= 1 << k;
        while self.queue.full() {
            if let Some(open) = self.guard() {
                self.decide(open, out)
            }
            self.run(now, out)
        }
        self.queue.push(Stroke {
            key: k,
            down,
            at: now,
        });
        self.run(now, out)
    }
    pub fn dial(&mut self, dir: i8, out: Emit) {
        if dir == 0 {
            return;
        }
        let with = if self.scrolls() {
            2
        } else {
            usize::from(either(self.mods()) & SHIFTS != 0)
        };
        // Each pair is [push away (-1), pull down (+1)]. Viewed from the shaft
        // tip, pulling the exposed rim down is CW (+1).
        let codes = match self.config.dial(with) {
            Turn::Vertical => [0xd9, 0xda],
            Turn::Horizontal => [0xdb, 0xdc],
            Turn::Volume => [0xa9, 0xaa],
        };
        let code = codes[usize::from((dir > 0) != self.config.drum().reverse)];
        self.change(code, true, out);
        self.change(code, false, out)
    }

    /// Let go of these keys. One that time or its release would still decide
    /// types nothing any more.
    fn drop(&mut self, keys: impl Fn(u8) -> bool, out: Emit) {
        self.tapped.take_if(|t| keys(t.0));
        self.combo.retain(|&k| !keys(k));
        self.queue.retain(|e| !keys(e.key));
        self.seen = 0;
        for k in (0..KEYS as u8).filter(|&k| keys(k)) {
            self.fingers &= !(1 << k);
            self.release(k, out)
        }
    }
    pub fn release_right(&mut self, out: Emit) {
        self.drop(is_right, out);
        // What waited for a key of that hand goes on.
        if let Some(e) = self.queue.all().last() {
            self.run(e.at, out)
        }
    }
    /// Another host: no key is down, whatever the fingers do, and the letters
    /// are letters. Only the choice of the OS stays. RMK acts on the release
    /// of the keys that choose the output, so nobody but the finger does that.
    pub(crate) fn reset(&mut self, out: Emit) {
        self.drop(|_| true, &mut |e| {
            if e.code < PROFILE {
                out(e)
            }
        });
        self.give_back(Owner::Macro, out);
        self.plays = List::default();
        (self.step, self.due) = (0, None);
        (self.once, self.caps, self.last) = (0, false, 0);
        (self.pressed, self.more) = (None, false);
        self.still()
    }
}

/// EC12E detent: A open, B unspecified. Only A edges qualify a click.
/// A return to the same B cancels a bounce or reversal.
#[derive(Default)]
pub struct Dial {
    fall: Option<bool>,
}
impl Dial {
    pub fn sample(&mut self, a: bool, b: bool) -> i8 {
        if !a {
            self.fall.get_or_insert(b);
            return 0;
        }
        let Some(start) = self.fall.take() else {
            return 0;
        };
        const TRANSITION: [[i8; 2]; 2] = [[0, -1], [1, 0]];
        TRANSITION[start as usize][b as usize]
    }
}
pub const SERVICE: u32 = (1 << 0) | (1 << 4) | (1 << 22);
pub const SHUTDOWN: u32 = (1 << 12) | (1 << 16) | (1 << 22);
/// Forward normal keys immediately. A complete service chord releases any
/// visible members, then masks them until all three have been released.
#[derive(Default)]
pub struct ServiceKeys {
    blocked: u32,
}
impl ServiceKeys {
    pub fn report(&mut self, raw: u32) -> u32 {
        if raw & self.blocked == 0 {
            self.blocked = 0;
        }
        for chord in [SERVICE, SHUTDOWN] {
            if raw & chord == chord {
                self.blocked |= chord;
            }
        }
        raw & !self.blocked
    }
}
