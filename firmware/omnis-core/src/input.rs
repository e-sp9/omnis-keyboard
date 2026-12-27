//! Physical events in typing order -> press/release edges for RMK.
//! Keep bindings until release, including across OS and layer changes.
pub const SPACE: u8 = 34;
pub const ENTER: u8 = 38;
pub const NAV: u8 = 37;
pub const VOICE: u8 = 32;
pub const SHIFT: u8 = 33;
pub const PRIMARY: u8 = 35;
pub const ALT: u8 = 36;
/// The long key behind the drum. Nothing is assigned to it yet.
pub const MACRO: u8 = 39;
/// Keys of both hands.
pub const KEYS: usize = 40;
pub const PROFILE: u8 = 240;
pub const TRANSPORT: u8 = 241;
const CTRL: u8 = 224;
const LSHIFT: u8 = 225;
const LALT: u8 = 226;
const CMD: u8 = 227;
const HOLD: u32 = 300;
const COMBO: u32 = 45;
const F: u8 = 13;
const J: u8 = 16;
/// Keys that time alone decides, and how long that takes.
const UNDECIDED: [(u8, u32); 3] = [(VOICE, HOLD), (F, COMBO), (J, COMBO)];
const BASE: &[u8; 30] = b"qwertyuiopasdfghjkl;zxcvbnm,./";
const NUM: &[u8; 30] = b"123450[]'-6789=+[]\\/\x60~()_*.,;:";
const SYM: &[u8; 30] = b"!@#$%{}[]^&*()_=+-|:~\x60\\<>?\",./";
const NAVIGATION: [u8; 30] = [
    58, 59, 60, 61, 62, 63, 74, 82, 77, 75, 64, 65, 66, 67, 68, 69, 80, 81, 79, 78, 41, 43, 42, 76,
    PROFILE, TRANSPORT, 0, 0, 0, 0,
];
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
type Binding = [u8; 3];
fn key(k: u8) -> Binding {
    [k, 0, 0]
}
fn chord(m: u8, k: u8) -> Binding {
    [m, k, 0]
}
fn ascii(c: u8) -> Binding {
    if c.is_ascii_lowercase() {
        return key(c - b'a' + 4);
    }
    let plain = b"1234567890-=[]\\;'\x60,./";
    let shifted = b"!@#$%^&*()_+{}|:\"~<>?";
    let codes = [
        30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 45, 46, 47, 48, 49, 51, 52, 53, 54, 55, 56,
    ];
    if let Some(i) = plain.iter().position(|&x| x == c) {
        key(codes[i])
    } else {
        chord(LSHIFT, codes[shifted.iter().position(|&x| x == c).unwrap()])
    }
}
#[derive(Default, Clone, Copy)]
enum Press {
    #[default]
    Up,
    Held(Binding),
    Pending(u32),
    Used,
}
pub struct Layout {
    pub os: Os,
    state: [Press; KEYS],
    refs: [u8; 256],
    mouse_since: Option<u32>,
    voice_os: Os,
}
impl Default for Layout {
    fn default() -> Self {
        Self {
            os: Os::Mac,
            state: [Press::Up; KEYS],
            refs: [0; 256],
            mouse_since: None,
            voice_os: Os::Mac,
        }
    }
}
impl Layout {
    pub fn motion(&mut self, now: u32) {
        self.mouse_since = Some(now)
    }
    /// The ball did something else: the letters are letters again.
    pub(crate) fn still(&mut self) {
        self.mouse_since = None
    }
    pub(crate) fn down(&self, k: u8) -> bool {
        !matches!(self.state[k as usize], Press::Up)
    }
    /// No key is down, except perhaps `k`.
    pub(crate) fn only(&self, k: u8) -> bool {
        (0..KEYS as u8).all(|i| i == k || !self.down(i))
    }
    fn change(&mut self, b: Binding, down: bool, out: Emit) {
        for i in 0..3 {
            let code = b[if down { i } else { 2 - i }];
            if code == 0 {
                continue;
            }
            let n = &mut self.refs[code as usize];
            if down {
                *n += 1
            } else {
                *n -= 1
            }
            if *n == u8::from(down) {
                out(Edge { code, down })
            }
        }
    }
    fn tap(&mut self, b: Binding, out: Emit) {
        self.change(b, true, out);
        self.change(b, false, out)
    }
    fn bind(&mut self, k: u8, b: Binding, out: Emit) {
        self.state[k as usize] = Press::Held(b);
        self.change(b, true, out)
    }
    fn voice(&self, tap: bool) -> Binding {
        let second = if self.voice_os == Os::Mac {
            LALT
        } else {
            LSHIFT
        };
        [CTRL, second, if tap { 44 } else { 0 }]
    }
    /// Milliseconds until `tick` has a key to decide.
    pub(crate) fn wait(&self, now: u32) -> Option<u32> {
        UNDECIDED
            .iter()
            .filter_map(|&(k, limit)| match self.state[k as usize] {
                Press::Pending(t) => Some(limit.saturating_sub(now.wrapping_sub(t))),
                _ => None,
            })
            .min()
    }
    pub fn tick(&mut self, now: u32, out: Emit) {
        for (k, limit) in UNDECIDED {
            if let Press::Pending(t) = self.state[k as usize]
                && now.wrapping_sub(t) >= limit
            {
                self.bind(
                    k,
                    if k == VOICE {
                        self.voice(false)
                    } else {
                        ascii(BASE[k as usize])
                    },
                    out,
                )
            }
        }
    }
    pub fn event(&mut self, k: u8, down: bool, now: u32, out: Emit) {
        if usize::from(k) >= KEYS || self.down(k) == down {
            return;
        }
        self.tick(now, out);
        let i = k as usize;
        if !down {
            match core::mem::take(&mut self.state[i]) {
                Press::Held(b) => self.change(b, false, out),
                Press::Pending(t) => match k {
                    VOICE => self.tap(self.voice(true), out),
                    ENTER | SPACE if now.wrapping_sub(t) < HOLD => {
                        self.tap(key(if k == SPACE { 44 } else { 40 }), out)
                    }
                    F | J => self.tap(ascii(BASE[i]), out),
                    _ => (),
                },
                _ => (),
            }
            return;
        }
        if k == MACRO {
            // Unassigned on every layer. Brushing it does not decide F or J
            // either, or use up Space or Enter.
            return self.bind(k, key(0), out);
        }
        let base = ![SPACE, ENTER, NAV].iter().any(|&p| self.down(p));
        for p in [F, J] {
            if matches!(self.state[p as usize], Press::Pending(_)) {
                if base && matches!(k, F | J) {
                    self.state[i] = Press::Used;
                    self.state[p as usize] = Press::Used;
                    self.tap(chord(if self.os == Os::Mac { CTRL } else { CMD }, 44), out);
                    return;
                }
                self.bind(p, ascii(BASE[p as usize]), out)
            }
        }
        for p in [SPACE, ENTER] {
            if self.down(p) {
                self.state[p as usize] = Press::Used
            }
        }
        let b = match k {
            SPACE | ENTER | VOICE => {
                if k == VOICE {
                    self.voice_os = self.os
                }
                self.state[i] = Press::Pending(now);
                return;
            }
            30 => key(0xd1),
            31 => key(0xd2),
            SHIFT if self.down(SPACE) => key(39),
            SHIFT => key(LSHIFT),
            PRIMARY => key(if self.os == Os::Mac { CMD } else { CTRL }),
            ALT => key(LALT),
            NAV => key(0),
            _ if self.down(NAV) => {
                match k {
                    26 => self.os = Os::Mac,
                    27 => self.os = Os::Windows,
                    28 => return self.bind(k, key(CTRL), out),
                    29 => return self.bind(k, key(CMD), out),
                    _ => (),
                }
                key(NAVIGATION[i])
            }
            _ if self.down(ENTER) => ascii(SYM[i]),
            _ if self.down(SPACE) => ascii(NUM[i]),
            _ if (16..=18).contains(&k)
                && self.mouse_since.is_some_and(|t| now.wrapping_sub(t) < 500) =>
            {
                key([0xd1, 0xd3, 0xd2][i - 16])
            }
            F | J => {
                self.state[i] = Press::Pending(now);
                return;
            }
            _ => ascii(BASE[i]),
        };
        self.bind(k, b, out)
    }
    pub fn dial(&mut self, dir: i8, out: Emit) {
        if dir == 0 {
            return;
        }
        // Each pair is [push away (-1), pull down (+1)].
        let keys = if self.down(NAV) {
            [0xa9, 0xaa]
        } else if self.down(SHIFT) {
            [0xdb, 0xdc]
        } else {
            // Viewed from the shaft tip, pulling the exposed rim down is CW (+1).
            [0xd9, 0xda]
        };
        self.tap(key(keys[usize::from(dir > 0)]), out)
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
impl Layout {
    /// Let go of these keys. One that time or its release would still decide
    /// types nothing any more.
    fn release(&mut self, keys: impl Iterator<Item = usize>, out: Emit) {
        for i in keys {
            if let Press::Held(b) = core::mem::take(&mut self.state[i]) {
                self.change(b, false, out)
            }
        }
    }
    pub fn release_right(&mut self, out: Emit) {
        let thumbs = usize::from(ALT)..=usize::from(ENTER);
        let right = |i: &usize| (*i < 30 && i % 10 >= 5) || thumbs.contains(i);
        self.release((0..KEYS).filter(right), out)
    }
    /// Another host: no key is down, whatever the fingers do, and the letters
    /// are letters. Only the choice of the OS stays. RMK acts on the release
    /// of the keys that choose the output, so nobody but the finger does that.
    pub(crate) fn reset(&mut self, out: Emit) {
        self.release(0..KEYS, &mut |e| {
            if e.code < PROFILE {
                out(e)
            }
        });
        self.still()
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
