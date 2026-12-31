//! What Omnis Studio can change, in the form its reports carry it: the 16-bit
//! keycodes of Vial and the blocks of the Omnis interface. A code that means
//! nothing here is kept as it came and types nothing.
//!
//! Some words of Studio have another code on each OS: Primary, Lang and the
//! voice key. A code does not say which word it was, only for which OS it was
//! written. So each one keeps that, and is translated when it is looked up
//! for the other OS. Changing back then gives the very same codes.
use crate::{
    input::{KEYS, Os},
    power::Chemistry,
    scroll::{BALL_STEP, FLICK, GLIDE, TICK},
    sensor::{RIGHT_TRACKBALL, Transform},
};

pub const LAYERS: usize = 4;
/// Multi-tap entries, combos and swaps, eight of each.
pub const SLOTS: usize = 8;
pub const MACROS: u8 = 16;
pub const MACRO_BYTES: usize = 256;

/// Milliseconds for which J, K and L stay buttons after the ball has moved.
const CLICK: u16 = 500;
const LCTRL: u16 = 0xe0;
const LSHIFT: u16 = 0xe1;
const LALT: u16 = 0xe2;
const LGUI: u16 = 0xe3;
/// The voice key: its code names the first multi-tap entry.
const VOICE: u16 = 0x5700;
/// Words with a code of their own on each OS: the switch between the
/// languages, and a tap and a hold of the voice key.
const WORDS: [[u16; 2]; 3] = [[0x012c, 0x082c], [0x052c, 0x032c], [0x01e2, 0x01e1]];

const BASE: &[u8; 30] = b"qwertyuiopasdfghjkl;zxcvbnm,./";
const NUM: &[u8; 30] = b"123450[]'-6789=+[]\\/\x60~()_*.,;:";
const SYM: &[u8; 30] = b"!@#$%{}[]^&*()_=+-|:~\x60\\<>?\",./";
/// The last six: next Bluetooth profile, USB or Bluetooth, Mac, Windows,
/// Ctrl and GUI.
const NAVIGATION: [u16; 30] = [
    58, 59, 60, 61, 62, 63, 74, 82, 77, 75, 64, 65, 66, 67, 68, 69, 80, 81, 79, 78, 41, 43, 42, 76,
    0x7e03, 0x7e06, 0x7e10, 0x7e11, LCTRL, LGUI,
];

fn ascii(c: u8) -> u16 {
    if c.is_ascii_lowercase() {
        return u16::from(c - b'a') + 4;
    }
    let plain = b"1234567890-=[]\\;'\x60,./";
    let shifted = b"!@#$%^&*()_+{}|:\"~<>?";
    let codes = [
        30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 45, 46, 47, 48, 49, 51, 52, 53, 54, 55, 56,
    ];
    let find = |list: &[u8]| list.iter().position(|&x| x == c);
    match find(plain) {
        Some(i) => codes[i],
        None => 0x200 | codes[find(shifted).unwrap()],
    }
}
/// The keymap that the keyboard comes with.
fn first_key(os: Os, layer: usize, id: usize) -> u16 {
    match (id, layer) {
        (0..30, 0) => ascii(BASE[id]),
        (0..30, 1) => ascii(NUM[id]),
        (0..30, 2) => ascii(SYM[id]),
        (0..30, _) => NAVIGATION[id],
        (30, _) => 0xd1,
        (31, _) => 0xd2,
        (32, _) => VOICE,
        (33, 1) => ascii(b'0'),
        (33, _) => LSHIFT,
        (34, _) => 0x412c,
        (35, _) => match os {
            Os::Mac => LGUI,
            Os::Windows => LCTRL,
        },
        (36, _) => LALT,
        (37, _) => 0x5223,
        (38, _) => 0x4228,
        _ => 0,
    }
}
/// What a code written for one OS is on the other.
fn translate(code: u16, to: Os) -> u16 {
    let to_windows = to == Os::Windows;
    let words = WORDS.map(|[mac, win]| if to_windows { [mac, win] } else { [win, mac] });
    if let Some(w) = words.iter().find(|w| w[0] == code) {
        return w[1];
    }
    // Primary is Cmd on a Mac and Ctrl on Windows, bits 3 and 0.
    let (from, to) = if to_windows { (8, 1) } else { (1, 8) };
    let mods = |m: u16| if m & from != 0 { m & !from | to } else { m };
    let low = code & 0xff;
    match code {
        LCTRL..=LGUI | 0x0100..=0x1fff if (LCTRL..=LGUI).contains(&low) => {
            // Modifiers alone: the last one is the key.
            let all = mods(code >> 8 & 15 | 1 << (low - LCTRL));
            let last = all.ilog2() as u16;
            code & 0x1000 | (all & !(1 << last)) << 8 | (LCTRL + last)
        }
        0x0100..=0x3fff => code & 0xf0ff | mods(code >> 8 & 15) << 8,
        0x52a0..=0x52bf => code & !15 | mods(code & 15),
        _ => code,
    }
}

/// How long presses and combos are told apart from typing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Feel {
    pub combo_ms: u16,
    pub hold_ms: u16,
    /// Another key pressed makes a hold of a key that is still open.
    pub on_press: bool,
    /// Another key pressed and released in between does.
    pub permissive: bool,
    /// But not two letters of the same hand.
    pub opposite: bool,
    /// Nor a letter pressed within this time after the last key.
    pub idle_ms: u16,
}
impl Feel {
    const fn new(strong: bool) -> Self {
        Self {
            combo_ms: 45,
            hold_ms: 300,
            on_press: !strong,
            permissive: strong,
            opposite: strong,
            idle_ms: if strong { 150 } else { 0 },
        }
    }
    /// Milliseconds of a hold. Nobody taps a key within a few of them, so a
    /// tool that writes nonsense does not take Space and Enter away.
    pub fn hold(&self, ms: u16) -> u32 {
        let ms = if ms == 0 { self.hold_ms } else { ms };
        u32::from(ms).clamp(80, 5_000)
    }
    pub fn combo(&self) -> u32 {
        u32::from(self.combo_ms).min(1_000)
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Turn {
    Vertical,
    Horizontal,
    Volume,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Drum {
    pub reverse: bool,
    pub inertia: bool,
    pub flick_ms: u32,
    /// Part of the speed lost per tick of the flywheel.
    pub decay: u32,
}
/// Counts of the ball per step of a scroll.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Scroll {
    pub step: i32,
    pub invert_x: bool,
    pub invert_y: bool,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    Tap(u16),
    Wait(u16),
}

/// Records of the Omnis interface. The swaps are the only one with codes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Block {
    Mode = 1,
    Pointer,
    Dial,
    Drum,
    Scroll,
    Power,
    Swaps,
    ComboLayers,
    Guard,
}
impl Block {
    pub const ALL: [Self; 9] = [
        Self::Mode,
        Self::Pointer,
        Self::Dial,
        Self::Drum,
        Self::Scroll,
        Self::Power,
        Self::Swaps,
        Self::ComboLayers,
        Self::Guard,
    ];
    pub fn from_id(id: u8) -> Option<Self> {
        Self::ALL.into_iter().find(|&b| b as u8 == id)
    }
    /// Where it is in `Config::blocks`.
    const fn range(self) -> (usize, usize) {
        match self {
            Self::Mode => (0, 2),
            Self::Pointer => (2, 11),
            Self::Dial => (11, 14),
            Self::Drum => (14, 18),
            Self::Scroll => (18, 21),
            Self::Power => (21, 23),
            Self::Swaps => (23, 63),
            Self::ComboLayers => (63, 71),
            Self::Guard => (71, 72),
        }
    }
    pub fn len(self) -> usize {
        let (from, to) = self.range();
        to - from
    }
    pub fn is_empty(self) -> bool {
        false
    }
    /// What the schema of Studio allows. Anything else it could not read back.
    fn valid(self, d: &[u8]) -> bool {
        let u = |i: usize| u16::from_le_bytes([d[i], d[i + 1]]);
        match self {
            Self::Mode => d[0] < 2 && d[1] < 2,
            Self::Pointer => {
                let [cos, sin] = [u(0), u(2)].map(|v| i32::from(v.cast_signed()));
                // One off in the length of 10,000 is what rounding makes.
                (9_999 * 9_999 + 1..10_001 * 10_001).contains(&(cos * cos + sin * sin))
                    && cos.abs().max(sin.abs()) <= 10_000
                    && (100..=3_000).contains(&u(4))
                    && u(6) <= 2_000
                    && d[8] < 8
            }
            Self::Dial => d.iter().all(|&v| v < 3),
            Self::Drum => d[0] < 4 && (16..=80).contains(&d[1]) && (96..=1_600).contains(&u(2)),
            Self::Scroll => d[0] < 4 && (16..=256).contains(&u(1)),
            Self::Power => d[0] < 3 && SLEEP.contains(&d[1]),
            Self::Swaps => d.as_chunks::<5>().0.iter().all(|s| s[4] < 6),
            Self::ComboLayers => d.iter().all(|&l| usize::from(l) < LAYERS || l == NO_LAYER),
            Self::Guard => d[0] < 2,
        }
    }
}
const BLOCKS: usize = 72;
/// A combo with this layer is for any of them.
const NO_LAYER: u8 = 255;
/// Minutes without a touch until the keyboard turns itself off. 0: never.
/// A place in this list is also what goes to the right hand.
pub const SLEEP: [u8; 6] = [0, 5, 10, 15, 30, 60];

/// Bits of `Config::windows`: where the codes of each kind begin.
const MORSE: usize = LAYERS * KEYS;
const COMBOS: usize = MORSE + SLOTS * 4;
const SWAPS: usize = COMBOS + SLOTS * 5;
const MACRO: usize = SWAPS + SLOTS * 2;
const CODES: usize = MACRO + 1;
const BITS: usize = CODES.div_ceil(8);

/// Every setting. Reports of any order and content can change it, and all
/// that is asked of it later has an answer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Config {
    keymap: [[u16; KEYS]; LAYERS],
    /// Tap, hold, double tap, tap then hold, and the time they take.
    morse: [[u16; 5]; SLOTS],
    /// Up to four codes that make the fifth.
    combos: [[u16; 5]; SLOTS],
    macros: [u8; MACRO_BYTES],
    feel: Feel,
    blocks: [u8; BLOCKS],
    /// One bit for each code: it was written for Windows.
    windows: [u8; BITS],
}
impl Default for Config {
    /// What the firmware did before anything could be changed.
    fn default() -> Self {
        let mut morse = [[0; 5]; SLOTS];
        morse[0] = [WORDS[1][0], WORDS[2][0], 0, 0, 300];
        let mut combos = [[0; 5]; SLOTS];
        combos[0] = [ascii(b'f'), ascii(b'j'), 0, 0, WORDS[0][0]];
        let mut blocks = [0; BLOCKS];
        let mut set = |b: Block, d: &[u8]| blocks[b.range().0..b.range().1].copy_from_slice(d);
        let t = RIGHT_TRACKBALL;
        let [c0, c1] = t.cos.to_le_bytes();
        let [s0, s1] = t.sin.to_le_bytes();
        let [g0, g1] = t.gain.to_le_bytes();
        let [t0, t1] = CLICK.to_le_bytes();
        let flags = u8::from(t.swap) | u8::from(t.invert_x) << 1 | u8::from(t.invert_y) << 2;
        set(Block::Pointer, &[c0, c1, s0, s1, g0, g1, t0, t1, flags]);
        set(Block::Dial, &[0, 1, 2]);
        let [g0, g1] = (GLIDE as u16).to_le_bytes();
        set(Block::Drum, &[2, FLICK as u8, g0, g1]);
        set(Block::Scroll, &[0, BALL_STEP as u8, 0]);
        set(Block::Power, &[0, 30]);
        set(Block::ComboLayers, &[0, 255, 255, 255, 255, 255, 255, 255]);
        Self {
            keymap: core::array::from_fn(|l| core::array::from_fn(|k| first_key(Os::Mac, l, k))),
            morse,
            combos,
            macros: [0; MACRO_BYTES],
            feel: Feel::new(false),
            blocks,
            windows: [0; BITS],
        }
    }
}

impl Config {
    fn written(&self, slot: usize) -> Os {
        if self.windows[slot / 8] & 1 << (slot % 8) == 0 {
            Os::Mac
        } else {
            Os::Windows
        }
    }
    fn write(&mut self, slot: usize) {
        let bit = 1 << (slot % 8);
        match self.os() {
            Os::Mac => self.windows[slot / 8] &= !bit,
            Os::Windows => self.windows[slot / 8] |= bit,
        }
    }
    fn view(&self, slot: usize, code: u16, os: Os) -> u16 {
        if self.written(slot) == os {
            code
        } else {
            translate(code, os)
        }
    }
    fn key_for(&self, layer: usize, id: usize, os: Os) -> u16 {
        let slot = layer * KEYS + id;
        let (code, from) = (self.keymap[layer][id], self.written(slot));
        // The first keymap has Ctrl and GUI on Nav for both, which no code
        // tells from Primary.
        if from != os && code == first_key(from, layer, id) {
            first_key(os, layer, id)
        } else {
            self.view(slot, code, os)
        }
    }
    pub fn key(&self, layer: usize, id: usize) -> u16 {
        self.key_for(layer, id, self.os())
    }
    /// True if that changed anything, as with all that follow.
    pub fn set_key(&mut self, layer: usize, id: usize, code: u16) -> bool {
        let new = self.key(layer, id) != code;
        if new {
            self.keymap[layer][id] = code;
            self.write(layer * KEYS + id)
        }
        new
    }

    pub fn morse(&self, i: usize) -> [u16; 5] {
        let mut entry = self.morse[i];
        for (j, code) in entry[..4].iter_mut().enumerate() {
            *code = self.view(MORSE + i * 4 + j, *code, self.os())
        }
        entry
    }
    pub fn set_morse(&mut self, i: usize, entry: [u16; 5]) -> bool {
        let new = self.morse(i) != entry;
        if new {
            self.morse[i] = entry;
            (0..4).for_each(|j| self.write(MORSE + i * 4 + j))
        }
        new
    }

    fn combo_layers(&self, i: usize) -> core::ops::Range<usize> {
        match self.block(Block::ComboLayers)[i] {
            NO_LAYER => 0..LAYERS,
            l => usize::from(l)..usize::from(l) + 1,
        }
    }
    /// A combo knows its keys by their codes, so one of them is translated
    /// just as its key is.
    pub fn combo(&self, i: usize) -> [u16; 5] {
        let (mut entry, os) = (self.combos[i], self.os());
        for (j, code) in entry.iter_mut().enumerate() {
            let slot = COMBOS + i * 5 + j;
            let from = self.written(slot);
            if *code == 0 || from == os {
                continue;
            }
            let keys = (self.combo_layers(i)).flat_map(|l| (0..KEYS).map(move |k| (l, k)));
            let key = |&(l, k): &(usize, usize)| j < 4 && self.key_for(l, k, from) == *code;
            *code = match keys.into_iter().find(key) {
                Some((l, k)) => self.key_for(l, k, os),
                None => translate(*code, os),
            }
        }
        entry
    }
    pub fn set_combo(&mut self, i: usize, entry: [u16; 5]) -> bool {
        let new = self.combo(i) != entry;
        if new {
            self.combos[i] = entry;
            (0..5).for_each(|j| self.write(COMBOS + i * 5 + j))
        }
        new
    }
    /// Whether these keys, pressed on this layer, belong to a combo. Some of
    /// it, or all, and then this is what it makes.
    pub fn together(&self, i: usize, layer: usize, ids: &[u8]) -> Option<Option<u16>> {
        let [inputs @ .., out] = self.combo(i);
        let size = inputs.iter().filter(|&&c| c != 0).count();
        if size < 2 || out == 0 || ids.len() > size || !self.combo_layers(i).contains(&layer) {
            return None;
        }
        let mut free = inputs;
        for &id in ids {
            let code = self.key(layer, id.into());
            let at = free.iter().position(|&c| c != 0 && c == code)?;
            free[at] = 0
        }
        Some((ids.len() == size).then_some(out))
    }

    /// The codes of the macros in place. None of them gets longer or shorter.
    fn translate_macros(macros: &mut [u8; MACRO_BYTES], os: Os) {
        let mut at = 0;
        while at < MACRO_BYTES {
            let size = match macros[at..] {
                [0, ..] => 1,
                [1, 1, code, ..] => {
                    macros[at + 2] = translate(code.into(), os) as u8;
                    3
                }
                [1, 5, low, high, ..] if high != 0xff => {
                    let code = translate(u16::from_le_bytes([low, high]), os);
                    macros[at + 2..at + 4].copy_from_slice(&code.to_le_bytes());
                    4
                }
                [1, 0..=3, _, ..] => 3,
                [1, _, _, _, ..] => 4,
                _ => return,
            };
            at += size
        }
    }
    pub fn macros(&self) -> [u8; MACRO_BYTES] {
        let mut macros = self.macros;
        if self.written(MACRO) != self.os() {
            Self::translate_macros(&mut macros, self.os())
        }
        macros
    }
    /// What is written to the start clears the rest, as in RMK.
    pub fn set_macros(&mut self, at: usize, bytes: &[u8]) -> bool {
        let old = self.macros();
        let mut new = if at == 0 { [0; MACRO_BYTES] } else { old };
        for (to, from) in new.iter_mut().skip(at).zip(bytes) {
            *to = *from
        }
        if new != old {
            self.macros = new;
            self.write(MACRO)
        }
        new != old
    }
    /// One step of a macro. None: it has no more, or what follows is none.
    pub fn step(&self, slot: u8, index: usize) -> Option<Step> {
        let macros = self.macros();
        let mut own = macros.split(|&b| b == 0).nth(slot.into())?;
        for left in (0..=index).rev() {
            let (step, size) = match *own {
                [1, 1, code, ..] => (Some(Step::Tap(code.into())), 3),
                [1, 4, low, high, ..] => {
                    let ms = u16::from(low - 1) + u16::from(high - 1) * 255;
                    (Some(Step::Wait(ms.min(5_000))), 4)
                }
                [1, 5, low, 0xff, ..] => (Some(Step::Tap(u16::from(low) << 8)), 4),
                [1, 5, low, high, ..] => (Some(Step::Tap(u16::from_le_bytes([low, high]))), 4),
                _ => (None, 0),
            };
            if left == 0 || step.is_none() {
                return step;
            }
            own = &own[size..]
        }
        None
    }

    pub fn feel(&self) -> Feel {
        self.feel
    }
    /// The settings that Vial calls QMK's: the value and whether it is a
    /// switch. None: not one of these.
    pub fn behavior(&self, id: u16) -> Option<(u16, bool)> {
        let f = &self.feel;
        Some(match id {
            0x02 => (f.combo_ms, false),
            0x07 => (f.hold_ms, false),
            0x16 => (f.permissive.into(), true),
            0x17 => (f.on_press.into(), true),
            0x1a => (f.opposite.into(), true),
            0x1b => (f.idle_ms, false),
            _ => return None,
        })
    }
    pub fn set_behavior(&mut self, id: u16, value: u16) -> bool {
        let old = self.feel;
        let f = &mut self.feel;
        let on = value & 0xff == 1;
        match id {
            0x02 => f.combo_ms = value,
            0x07 => f.hold_ms = value,
            // In RMK these two are one choice, and the second one wins.
            0x16 => f.permissive = on && !f.on_press,
            0x17 => {
                f.on_press = on;
                f.permissive &= !on
            }
            0x1a => f.opposite = on,
            0x1b => f.idle_ms = value,
            _ => (),
        }
        *f != old
    }

    fn block(&self, b: Block) -> &[u8] {
        let (from, to) = b.range();
        &self.blocks[from..to]
    }
    /// A block as it reads for the OS in use.
    pub fn read(&self, b: Block, out: &mut [u8; 40]) -> usize {
        out[..b.len()].copy_from_slice(self.block(b));
        if b == Block::Swaps {
            for (i, swap) in out.as_chunks_mut::<5>().0.iter_mut().enumerate() {
                for (j, code) in swap[..4].as_chunks_mut::<2>().0.iter_mut().enumerate() {
                    let view = self.view(SWAPS + i * 2 + j, u16::from_le_bytes(*code), self.os());
                    *code = view.to_le_bytes()
                }
            }
        }
        b.len()
    }
    /// Part of a block. None: nothing has changed, since it would not make
    /// sense with this.
    pub fn set_block(&mut self, b: Block, at: usize, data: &[u8]) -> Option<bool> {
        let mut old = [0; 40];
        let len = self.read(b, &mut old);
        let mut new = old;
        new[..len]
            .get_mut(at..at + data.len())?
            .copy_from_slice(data);
        if !b.valid(&new[..len]) {
            return None;
        }
        if new == old {
            return Some(false);
        }
        let from = b.range().0;
        match b {
            Block::Swaps => {
                for i in (0..SLOTS).filter(|i| old[i * 5..][..5] != new[i * 5..][..5]) {
                    self.blocks[from + i * 5..][..5].copy_from_slice(&new[i * 5..][..5]);
                    self.write(SWAPS + i * 2);
                    self.write(SWAPS + i * 2 + 1)
                }
                return Some(true);
            }
            // Studio writes the codes for the new OS first and the OS last.
            // What is there reads the same after it.
            Block::Mode if old[0] != new[0] => self.adopt(),
            Block::Guard => {
                self.feel = Feel {
                    combo_ms: self.feel.combo_ms,
                    hold_ms: self.feel.hold_ms,
                    ..Feel::new(new[0] == 1)
                }
            }
            _ => (),
        }
        self.blocks[from..from + len].copy_from_slice(&new[..len]);
        Some(true)
    }
    /// All codes, as they read now, are for the other OS from here on.
    fn adopt(&mut self) {
        let mut next = self.clone();
        for (l, row) in next.keymap.iter_mut().enumerate() {
            for (k, code) in row.iter_mut().enumerate() {
                *code = self.key(l, k)
            }
        }
        next.morse = core::array::from_fn(|i| self.morse(i));
        next.combos = core::array::from_fn(|i| self.combo(i));
        next.macros = self.macros();
        let (from, to) = Block::Swaps.range();
        let mut swaps = [0; 40];
        self.read(Block::Swaps, &mut swaps);
        next.blocks[from..to].copy_from_slice(&swaps);
        next.windows = [if self.os() == Os::Mac { 0xff } else { 0 }; BITS];
        *self = next
    }

    pub fn os(&self) -> Os {
        if self.block(Block::Mode)[0] == 0 {
            Os::Mac
        } else {
            Os::Windows
        }
    }
    /// Chosen with a key: Primary and the like follow.
    pub fn set_os(&mut self, os: Os) -> bool {
        let new = self.os() != os;
        self.blocks[Block::Mode.range().0] = u8::from(os == Os::Windows);
        new
    }
    /// Layers 1 and 2 together open 3.
    pub fn tri(&self) -> bool {
        self.block(Block::Mode)[1] == 1
    }
    fn u16_at(&self, b: Block, at: usize) -> u16 {
        let d = self.block(b);
        u16::from_le_bytes([d[at], d[at + 1]])
    }
    pub fn pointer(&self) -> Transform {
        let flags = self.block(Block::Pointer)[8];
        Transform {
            cos: self.u16_at(Block::Pointer, 0).cast_signed(),
            sin: self.u16_at(Block::Pointer, 2).cast_signed(),
            gain: self.u16_at(Block::Pointer, 4),
            swap: flags & 1 != 0,
            invert_x: flags & 2 != 0,
            invert_y: flags & 4 != 0,
        }
    }
    /// How long after the ball J, K and L are its buttons.
    pub fn click_ms(&self) -> u32 {
        self.u16_at(Block::Pointer, 6).into()
    }
    /// What the drum does by itself, with Shift and with Nav.
    pub fn dial(&self, i: usize) -> Turn {
        [Turn::Vertical, Turn::Horizontal, Turn::Volume][usize::from(self.block(Block::Dial)[i])]
    }
    pub fn drum(&self) -> Drum {
        let d = self.block(Block::Drum);
        let glide = u32::from(self.u16_at(Block::Drum, 2));
        Drum {
            reverse: d[0] & 1 != 0,
            inertia: d[0] & 2 != 0,
            flick_ms: d[1].into(),
            decay: ((glide + TICK / 2) / TICK).max(6),
        }
    }
    pub fn scroll(&self) -> Scroll {
        let flags = self.block(Block::Scroll)[0];
        Scroll {
            step: self.u16_at(Block::Scroll, 1).into(),
            invert_x: flags & 1 != 0,
            invert_y: flags & 2 != 0,
        }
    }
    pub fn chemistry(&self) -> Chemistry {
        [Chemistry::NiMh, Chemistry::Alkaline, Chemistry::Linear]
            [usize::from(self.block(Block::Power)[0])]
    }
    /// Minutes of `SLEEP`.
    pub fn sleep(&self) -> u8 {
        self.block(Block::Power)[1]
    }
    /// What this key sends while one of these modifiers is held, and which
    /// one that is. Bits as in a keycode.
    pub fn swap(&self, key: u16, mods: u8) -> Option<(u16, u8)> {
        let mut swaps = [0; 40];
        self.read(Block::Swaps, &mut swaps);
        let primary = if self.os() == Os::Mac { 8 } else { 1 };
        swaps
            .as_chunks::<5>()
            .0
            .iter()
            .find_map(|&[k0, k1, o0, o1, m]| {
                let held = [0, 2, 1, 4, primary, 8][usize::from(m)];
                let hit = u16::from_le_bytes([k0, k1]) == key && mods & held != 0;
                hit.then_some((u16::from_le_bytes([o0, o1]), held))
            })
    }
}

/// Bytes of a stored `Config`.
pub const SIZE: usize = 2 * (LAYERS * KEYS + 2 * SLOTS * 5) + MACRO_BYTES + 8 + BLOCKS + BITS;
impl Config {
    pub fn encode(&self) -> [u8; SIZE] {
        let mut out = [0; SIZE];
        let mut at = 0;
        let mut put = |bytes: &[u8]| {
            out[at..at + bytes.len()].copy_from_slice(bytes);
            at += bytes.len()
        };
        let entries = self.morse.iter().chain(&self.combos);
        for code in (self.keymap.iter().flatten()).chain(entries.flatten()) {
            put(&code.to_le_bytes())
        }
        put(&self.macros);
        let f = self.feel;
        let flags = u8::from(f.on_press) | u8::from(f.permissive) << 1 | u8::from(f.opposite) << 2;
        for ms in [f.combo_ms, f.hold_ms, f.idle_ms] {
            put(&ms.to_le_bytes())
        }
        put(&[flags, 0]);
        put(&self.blocks);
        put(&self.windows);
        debug_assert_eq!(at, SIZE);
        out
    }
    /// None: a block is not one that Studio writes, so nothing here is.
    pub fn decode(bytes: &[u8; SIZE]) -> Option<Self> {
        let mut rest = &bytes[..];
        let mut take = |n: usize| {
            let (head, tail) = rest.split_at(n);
            rest = tail;
            head
        };
        let word = |b: &[u8]| u16::from_le_bytes([b[0], b[1]]);
        let mut config = Self::default();
        for code in config.keymap.iter_mut().flatten() {
            *code = word(take(2))
        }
        let entries = config.morse.iter_mut().chain(&mut config.combos);
        for code in entries.flatten() {
            *code = word(take(2))
        }
        config.macros.copy_from_slice(take(MACRO_BYTES));
        let feel = take(8);
        config.feel = Feel {
            combo_ms: word(feel),
            hold_ms: word(&feel[2..]),
            idle_ms: word(&feel[4..]),
            on_press: feel[6] & 1 != 0,
            permissive: feel[6] & 2 != 0,
            opposite: feel[6] & 4 != 0,
        };
        config.blocks.copy_from_slice(take(BLOCKS));
        config.windows.copy_from_slice(take(BITS));
        let valid = |&b: &Block| b.valid(config.block(b));
        Block::ALL.iter().all(valid).then_some(config)
    }
}
