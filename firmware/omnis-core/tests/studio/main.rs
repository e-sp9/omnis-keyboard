//! Studio's questions, the answers, and what the keys, the drum and the ball
//! then do. The files beside this one come from the code of Studio itself
//! (e-sp9/omnis-studio at ba194969), which had its own stand-in for a keyboard
//! at the other end. `record.ts` writes them:
//!
//! - `sessions.txt`: every report on the way, `v` for Vial and `o` for Omnis,
//!   then the question and the answer, or `=` for the same bytes again. Zeros
//!   at the end are left out.
//! - `words.txt`: the code of each word on a Mac and what it types, as the
//!   modifiers and the key of a HID report, the same for Windows, and the word.
//! - `live.txt`: a layer, the keys that are down, and the report that says so.
use omnis_core::{
    config::{Block, Config, LAYERS},
    input::*,
    pins::position,
    scroll::{Controls, Input, Report as Motion},
    studio::{Channel, Info, Order, Report, Slot, answer, asks_state, id, pressed},
};
use std::collections::BTreeSet;

const SESSIONS: &str = include_str!("sessions.txt");
const WORDS: &str = include_str!("words.txt");
const LIVE: &str = include_str!("live.txt");

fn report(hex: &str) -> Report {
    let mut out = [0; 32];
    for (to, pair) in out.iter_mut().zip(hex.as_bytes().as_chunks::<2>().0) {
        *to = u8::from_str_radix(str::from_utf8(pair).unwrap(), 16).unwrap()
    }
    out
}
/// The keyboard that Studio's stand-in says it is.
fn info() -> Info {
    Info {
        version: [0, 9, 0],
        right: true,
        wireless: false,
        millivolts: [1290, 1240],
        optical: 1,
        profile: 0,
        profiles: [Slot::Connected, Slot::Paired, Slot::Empty],
        id: [0xa5; 8],
    }
}
/// Row and column of a key in Vial's matrix.
fn place(id: u8) -> [u8; 2] {
    let mut all = (0..4).flat_map(|row| (0..12).map(move |col| [row, col]));
    all.find(|&[row, col]| position(col >= 6, row, col % 6) == Some(id))
        .unwrap()
}

/// A stroke as the host sees it: the modifiers of that moment and the key.
type Stroke = (u8, u8);
#[derive(Default)]
struct Board {
    config: Config,
    controls: Controls,
    now: u32,
    edges: Vec<(u32, Edge)>,
    sent: Vec<Motion>,
}
impl Board {
    /// One report of Studio. The keys go by it at once.
    fn say(&mut self, channel: Channel, question: Report) -> (Report, Option<Order>) {
        let (old, mut r) = (self.config.clone(), question);
        let (changed, order) = answer(channel, &mut self.config, &info(), &mut r);
        assert_eq!(changed, self.config != old);
        if changed {
            self.controls.configure(&self.config, self.now)
        }
        (r, order)
    }
    fn ask(&mut self, channel: Channel, start: &[u8]) -> Report {
        let mut question = [0; 32];
        question[..start.len()].copy_from_slice(start);
        self.say(channel, question).0
    }
    /// Assign a code to a key, the way Studio does and reads it back.
    fn assign(&mut self, layer: u8, id: u8, code: u16) {
        let ([row, col], [high, low]) = (place(id), code.to_be_bytes());
        self.ask(Channel::Vial, &[0x05, layer, row, col, high, low]);
        let read = self.ask(Channel::Vial, &[0x04, layer, row, col]);
        assert_eq!(read[4..6], [high, low])
    }
    /// An entry of the multi-tap keys (1) or of the combos (3).
    fn entry(&mut self, kind: u8, i: u8, codes: [u16; 5]) {
        let mut question = vec![0xfe, 0x0d, kind + 1, i];
        question.extend(codes.iter().flat_map(|c| c.to_le_bytes()));
        self.ask(Channel::Vial, &question);
        let read = self.ask(Channel::Vial, &[0xfe, 0x0d, kind, i]);
        assert_eq!(read[0], 0);
        assert_eq!(read[1..11], question[4..14])
    }
    fn block(&mut self, block: Block, data: &[u8]) {
        for (i, part) in data.chunks(29).enumerate() {
            let head = [block as u8, 29 * i as u8, part.len() as u8];
            let done = self.ask(Channel::Omnis, &[&head, part].concat());
            assert_eq!(done, report(&hex(&head)), "{block:?}")
        }
    }
    /// The guard against slips, and the times of holds and combos.
    fn feel(&mut self, hold: u16, combo: u16, strong: bool) {
        let on = u16::from(strong);
        let all = [
            (0x07, hold),
            (0x02, combo),
            (0x17, 1 - on),
            (0x16, on),
            (0x1a, on),
            (0x1b, 150 * on),
        ];
        for (id, value) in all {
            let [low, high] = u16::to_le_bytes(value);
            self.ask(Channel::Vial, &[0xfe, 0x0b, id, 0, low, high]);
        }
        self.block(Block::Guard, &[strong.into()])
    }

    fn input(&mut self, input: Input) {
        let (now, from, edges) = (self.now, self.edges.len(), &mut self.edges);
        let mut emit = |e| edges.push((now, e));
        self.controls.input(input, 0, now, &mut emit);
        // The device has room for so many in each call.
        assert!(self.edges.len() - from <= EDGES);
        self.tick()
    }
    fn tick(&mut self) {
        let (now, from, edges) = (self.now, self.edges.len(), &mut self.edges);
        self.controls.tick(now, &mut |e| edges.push((now, e)));
        assert!(self.edges.len() - from <= EDGES);
        self.sent.extend(self.controls.take())
    }
    fn key(&mut self, id: u8, down: bool) {
        self.input(Input::Key(id, down))
    }
    fn pass(&mut self, ms: u32) {
        let end = self.now + ms;
        while let Some(ms) = self.controls.wait(self.now)
            && self.now + ms <= end
        {
            assert!(ms > 0);
            self.now += ms;
            self.tick()
        }
        self.now = end
    }
    fn tap(&mut self, id: u8) {
        self.key(id, true);
        self.pass(20);
        self.key(id, false);
        self.pass(20)
    }
    /// Everything typed since the last call, with the time of each stroke.
    fn timed(&mut self) -> Vec<(u32, Stroke)> {
        let (mut held, mut out) = (BTreeSet::new(), Vec::new());
        for (at, e) in std::mem::take(&mut self.edges) {
            assert!(if e.down {
                held.insert(e.code)
            } else {
                held.remove(&e.code)
            });
            if e.down && !(0xe0..0xe8).contains(&e.code) {
                let mods = held.iter().filter(|c| (0xe0..0xe8).contains(*c));
                out.push((at, (mods.fold(0, |all, c| all | 1 << (c - 0xe0)), e.code)))
            }
        }
        assert!(held.is_empty(), "still down: {held:x?}");
        out
    }
    fn typed(&mut self) -> Vec<Stroke> {
        self.timed().into_iter().map(|s| s.1).collect()
    }
    /// Steps up and to the right, and the way of the cursor, once all is still.
    fn moved(&mut self) -> [i32; 4] {
        self.pass(10_000);
        let sent = std::mem::take(&mut self.sent);
        sent.iter().fold([0; 4], |all, m| {
            let one = [m.wheel, m.pan, m.x, m.y].map(i32::from);
            core::array::from_fn(|i| all[i] + one[i])
        })
    }
}
fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}
/// The keyboard after this part of `sessions.txt`.
fn after(part: &str) -> Board {
    let mut board = Board::default();
    let mut found = false;
    for line in SESSIONS.lines() {
        if let Some(name) = line.strip_prefix("# ") {
            if found {
                break;
            }
            found = name == part;
            continue;
        }
        let [channel, question, _] = fields(line);
        board.say(channel_of(channel), report(question));
    }
    assert!(found);
    board
}
fn channel_of(name: &str) -> Channel {
    match name {
        "v" => Channel::Vial,
        "o" => Channel::Omnis,
        _ => panic!("{name}"),
    }
}
fn fields<const N: usize>(line: &str) -> [&str; N] {
    let all: Vec<&str> = line.split(' ').collect();
    all.try_into().unwrap()
}

const A: Stroke = (0, 4);
const B: Stroke = (0, 5);
/// Keys by what the first settings have on them.
const KEY_A: u8 = 10;
const KEY_B: u8 = 24;
const KEY_C: u8 = 22;

#[test]
fn every_answer_is_the_one_that_studio_expects() {
    let mut board = Board::default();
    let mut orders = Vec::new();
    let mut last = Config::default();
    for line in SESSIONS.lines() {
        if let Some(part) = line.strip_prefix("# ") {
            // What has been written survives a restart, and reading it, in the
            // part before this one, has changed nothing.
            assert!(Config::decode(&board.config.encode()).as_ref() == Some(&board.config));
            assert!(part.starts_with("load") || last == board.config, "{part}");
            last = board.config.clone();
            continue;
        }
        let [channel, question, expected] = fields(line);
        let expected = if expected == "=" { question } else { expected };
        let (found, order) = board.say(channel_of(channel), report(question));
        assert_eq!(hex(&found), hex(&report(expected)), "{line}");
        orders.extend(order)
    }
    let three = |order: fn(u8) -> Order| [0, 1, 2].map(order);
    let mut expected = vec![Order::Watch(true)];
    expected.extend(
        [Order::Select, Order::Pair, Order::Clear]
            .map(three)
            .concat(),
    );
    expected.push(Order::Watch(false));
    assert_eq!(orders, expected);
}

#[test]
fn every_word_types_what_studio_says_on_every_key_and_layer() {
    let words: Vec<[&str; 5]> = WORDS.lines().map(fields).collect();
    // Keys that open the layers, and the time after which they do.
    const OPEN: [u8; LAYERS] = [0, SPACE, ENTER, NAV];
    for (os, column) in [(0, 0), (1, 2)] {
        let mut board = Board::default();
        board.block(Block::Mode, &[os, 0]);
        board.block(Block::ComboLayers, &[255; 8]);
        board.entry(3, 0, [0; 5]);
        // Codes come and go on all 160 places, each word on some of them.
        let places = (0..LAYERS as u8).flat_map(|l| (0..KEYS as u8).map(move |k| (l, k)));
        let rounds = places.cycle().zip(words.iter().cycle());
        for ((layer, k), word) in rounds.take(words.len() * 4) {
            let code = u16::from_str_radix(word[column], 16).unwrap();
            let expected = u16::from_str_radix(word[column + 1], 16).unwrap();
            let [mods, key] = expected.to_be_bytes();
            let open = OPEN[usize::from(layer)];
            if k == open && layer > 0 {
                continue;
            }
            let old = board.config.key(layer.into(), k.into());
            board.assign(layer, k, code);
            // The same in the message for the whole keymap.
            let [row, col] = place(k).map(usize::from);
            let at = 2 * ((usize::from(layer) * 4 + row) * 12 + col);
            let [high, low] = (at as u16).to_be_bytes();
            let read = board.ask(Channel::Vial, &[0x12, high, low, 2]);
            assert_eq!(read[4..6], code.to_be_bytes());
            if layer > 0 {
                board.key(open, true);
                board.pass(400)
            }
            board.edges.clear();
            board.key(k, true);
            let down: Vec<Edge> = board.edges.iter().map(|e| e.1).collect();
            assert!(down.iter().all(|e| e.down), "{word:?}");
            let all = down.iter().fold((0, 0), |(mods, key), e| match e.code {
                0xe0..0xe8 => (mods | 1 << (e.code - 0xe0), key),
                code => (mods, code),
            });
            assert_eq!(all, (mods, key), "{word:?} on {k} of {layer}");
            board.key(k, false);
            board.pass(400);
            assert_eq!(board.edges.len(), 2 * down.len());
            board.timed();
            if layer > 0 {
                board.key(open, false);
                board.pass(400);
                board.edges.clear()
            }
            board.assign(layer, k, old)
        }
    }
}

#[test]
fn a_macro_of_twelve_steps_plays_in_order_and_waits() {
    let mut board = after("save: full Mac");
    board.assign(0, KEY_A, 0x7700);
    board.key(KEY_A, true);
    // Typing goes on in between, and a held Shift does not get into it.
    board.pass(1_000);
    board.key(KEY_A, false);
    board.pass(9_000);
    let expected = [
        (0, (8, 0x04)),
        (10, (8, 0x06)),
        // 5,000 ms, the longest wait
        (5_020, (0, 0x90)),
        (5_030, (0, 0x0e)),
        (5_040, (0x0a, 0x21)),
        // 10 ms, the shortest one
        (5_060, (0, 0x91)),
        (5_070, (5, 0x4c)),
        (5_080, (1, 0x2c)),
        (5_090, (2, 0x1e)),
        (5_100, (0, 0x28)),
    ];
    assert_eq!(board.timed(), expected);
    // Sixteen of them, each found by its number: this is the last one.
    let start = board.now;
    board.assign(0, KEY_A, 0x770f);
    board.tap(KEY_A);
    board.pass(500);
    let digits = (0..12).map(|i| (start + 10 * i, (8, 0x1e + (i % 10) as u8)));
    assert!(board.timed().into_iter().eq(digits));
    // An empty one does nothing, and the next one is still there.
    board.assign(0, KEY_A, 0x7702);
    board.tap(KEY_A);
    board.assign(0, KEY_A, 0x7705);
    board.tap(KEY_A);
    let edges: Vec<Edge> = board.edges.drain(..).map(|e| e.1).collect();
    assert_eq!(edges, [true, false].map(|down| Edge { code: 0xe3, down }));
}

#[test]
fn one_shots_change_the_next_key_only() {
    let mut board = Board::default();
    // Shift, Ctrl with Alt, and the layer of the numbers.
    for (k, code) in [(0, 0x52a2), (1, 0x52a5), (2, 0x5281)] {
        board.assign(0, k, code)
    }
    // A has 6 on that one.
    for (once, expected) in [(0, (2, 4)), (1, (5, 4)), (2, (0, 0x23))] {
        board.tap(once);
        board.pass(3_000);
        board.tap(KEY_A);
        board.tap(KEY_A);
        assert_eq!(board.typed(), [expected, A], "{once}")
    }
}

#[test]
fn a_multi_tap_key_has_a_code_for_each_way_to_press_it() {
    let mut board = Board::default();
    // Eisu, Kana held, Henkan twice, Ctrl after a tap. 200 ms.
    board.entry(1, 7, [0x91, 0x90, 0x8a, 0xe0, 200]);
    board.assign(0, KEY_A, 0x5707);
    board.tap(KEY_A);
    assert_eq!(board.typed(), [], "a second tap may follow");
    board.pass(200);
    assert_eq!(board.typed(), [(0, 0x91)]);
    board.key(KEY_A, true);
    board.pass(199);
    assert!(board.edges.is_empty());
    board.pass(1);
    assert_eq!(board.edges.len(), 1);
    board.key(KEY_A, false);
    assert_eq!(board.typed(), [(0, 0x90)]);
    board.tap(KEY_A);
    board.tap(KEY_A);
    assert_eq!(board.typed(), [(0, 0x8a)]);
    board.tap(KEY_A);
    board.key(KEY_A, true);
    board.pass(300);
    board.tap(KEY_C);
    board.key(KEY_A, false);
    assert_eq!(board.typed(), [(1, 6)]);
    // Another key means that no second tap comes.
    board.tap(KEY_A);
    board.tap(KEY_B);
    assert_eq!(board.typed(), [(0, 0x91), B]);
}

#[test]
fn combos_follow_their_layer_their_keys_and_the_time_for_them() {
    let mut board = Board::default();
    // Q, W and E together are Esc on the first layer, and 1 with 2 copies on
    // that of the numbers.
    board.entry(3, 1, [20, 26, 8, 0, 41]);
    board.entry(3, 2, [30, 31, 0, 0, 0x0806]);
    board.block(Block::ComboLayers, &[0, 0, 1, 255, 255, 255, 255, 255]);
    board.feel(300, 60, false);
    let press = |board: &mut Board, keys: &[u8], gap: u32| {
        for &k in keys {
            board.key(k, true);
            board.pass(gap)
        }
        for &k in keys {
            board.key(k, false);
            board.pass(gap)
        }
        board.pass(100);
        board.typed()
    };
    for keys in [[0, 1, 2], [2, 0, 1], [1, 2, 0]] {
        assert_eq!(press(&mut board, &keys, 25), [(0, 41)]);
    }
    let one_by_one = [(0, 20), (0, 26), (0, 8)];
    assert_eq!(press(&mut board, &[0, 1, 2], 61), one_by_one);
    assert_eq!(press(&mut board, &[0, 1], 10), one_by_one[..2]);
    board.feel(300, 20, false);
    assert_eq!(press(&mut board, &[0, 1, 2], 12), one_by_one);
    // The same places on the layer of the numbers.
    board.key(SPACE, true);
    board.pass(400);
    assert_eq!(press(&mut board, &[1, 0], 5), [(8, 6)]);
    board.key(SPACE, false);
    board.pass(400);
    // The first one was there from the start, and goes.
    assert_eq!(press(&mut board, &[13, 16], 5), [(1, 0x2c)]);
    board.entry(3, 0, [0; 5]);
    assert_eq!(press(&mut board, &[13, 16], 5), [(0, 9), (0, 13)]);
}

#[test]
fn a_swap_replaces_a_key_while_its_modifier_is_held() {
    let mut board = Board::default();
    board.assign(0, KEY_B, 0x2a);
    // Shift+Bksp is Del, and Primary+C is Kana.
    let mut swaps = [0; 40];
    swaps[..10].copy_from_slice(&[0x2a, 0, 0x4c, 0, 1, 0x06, 0, 0x90, 0, 4]);
    board.block(Block::Swaps, &swaps);
    board.tap(KEY_B);
    board.key(SHIFT, true);
    board.tap(KEY_B);
    board.tap(KEY_A);
    board.key(SHIFT, false);
    board.key(PRIMARY, true);
    board.tap(KEY_C);
    board.tap(KEY_A);
    board.key(PRIMARY, false);
    let expected = [(0, 0x2a), (0, 0x4c), (2, 4), (0, 0x90), (8, 4)];
    assert_eq!(board.typed(), expected);
    // On Windows Primary is Ctrl, for the key as for the swap.
    board.assign(0, 0, 0x7e11);
    board.tap(0);
    board.key(PRIMARY, true);
    board.tap(KEY_C);
    board.tap(KEY_A);
    board.key(PRIMARY, false);
    assert_eq!(board.typed(), [(0, 0x90), (1, 4)]);
}

#[test]
fn caps_word_repeat_and_the_layer_of_two_others() {
    let mut board = Board::default();
    board.assign(0, 0, 0x7c73);
    board.assign(0, 1, 0x7c79);
    for k in [0, KEY_A, KEY_B, 1, SPACE, KEY_A] {
        board.tap(k)
    }
    let word = [(2, 4), (2, 5), (2, 5), (0, 0x2c), A];
    assert_eq!(board.typed(), word);
    // Again the whole shortcut, also with nothing held any more.
    board.key(PRIMARY, true);
    board.tap(KEY_C);
    board.key(PRIMARY, false);
    board.tap(1);
    assert_eq!(board.typed(), [(8, 6), (8, 6)]);
    // Numbers and symbols held together, first without a meaning.
    for (tri, layer) in [(0, 2), (1, 3)] {
        board.block(Block::Mode, &[0, tri]);
        board.key(SPACE, true);
        board.key(ENTER, true);
        board.pass(400);
        assert_eq!(board.controls.live(), (layer, 1 << SPACE | 1 << ENTER));
        board.key(SPACE, false);
        board.key(ENTER, false);
        assert_eq!(board.controls.live(), (0, 0));
        board.edges.clear()
    }
}

#[test]
fn the_strong_guard_lets_fast_typing_be() {
    // S is Shift when held, and Space opens the numbers.
    let roll = |strong| {
        let mut board = Board::default();
        board.assign(0, 11, 0x2216);
        board.feel(200, 45, strong);
        // S and D of the same hand, one after the other.
        board.key(11, true);
        board.pass(40);
        board.key(12, true);
        board.pass(40);
        board.key(11, false);
        board.key(12, false);
        board.pass(300);
        // S and then J of the other one, while S stays.
        board.key(11, true);
        board.pass(60);
        board.tap(15);
        board.key(11, false);
        board.pass(300);
        // Straight after another letter, a letter is one.
        board.tap(KEY_A);
        board.key(11, true);
        board.pass(260);
        board.key(11, false);
        board.typed()
    };
    let (s, d, h) = ((0, 22), (0, 7), (2, 11));
    assert_eq!(roll(false), [(2, 7), h, A]);
    assert_eq!(roll(true), [s, d, h, A, s]);
}

/// The modifier in a symbol or a shortcut is for that stroke alone, though
/// fast fingers have the next key down before they let go.
#[test]
fn the_modifiers_of_a_code_end_with_its_stroke() {
    let mut board = Board::default();
    // An exclamation mark, a shortcut, and the same key as it stands alone.
    for (k, code) in [(0, 0x021e), (1, 0x0506), (2, 0x001e)] {
        board.assign(0, k, code)
    }
    for (first, expected) in [(0, (2, 0x1e)), (1, (5, 6))] {
        for order in [[first, KEY_A], [KEY_A, first]] {
            board.key(first, true);
            board.key(KEY_A, true);
            order.into_iter().for_each(|k| board.key(k, false));
            assert_eq!(board.typed(), [expected, A])
        }
        // A finger on Shift stays there.
        board.key(SHIFT, true);
        board.key(first, true);
        board.key(KEY_A, true);
        board.key(first, false);
        board.key(KEY_A, false);
        board.key(SHIFT, false);
        assert_eq!(board.typed(), [(expected.0 | 2, expected.1), (2, 4)])
    }
    // 1 while the mark is still down: the host sees both.
    board.key(0, true);
    board.key(2, true);
    let edges: Vec<(u8, bool)> = board.edges.iter().map(|e| (e.1.code, e.1.down)).collect();
    let again = [(0x1e, false), (0x1e, true)];
    assert_eq!(edges[..2], [(0xe1, true), (0x1e, true)]);
    assert!(edges[2..].windows(2).any(|w| w == again));
    assert_eq!(edges.iter().filter(|e| e.0 == 0xe1).count(), 2);
    board.key(0, false);
    board.key(2, false);
    assert_eq!(board.typed(), [(2, 0x1e), (0, 0x1e)]);
}

#[test]
fn the_time_of_a_hold_is_that_of_the_setting() {
    for hold in [150, 300, 500] {
        let mut board = Board::default();
        board.feel(hold, 45, false);
        board.key(SPACE, true);
        board.pass(u32::from(hold) - 1);
        assert_eq!(board.controls.live().0, 0);
        board.pass(1);
        assert_eq!(board.controls.live().0, 1);
        board.key(SPACE, false);
        assert_eq!(board.typed(), [])
    }
}

/// One key for each OS is on Nav from the start. All words that depend on it
/// follow, on the keys and for Studio, and come back as they were.
#[test]
fn the_keys_for_the_os_change_what_the_words_mean_and_back() {
    let mut board = after("save: full Mac");
    let mac = board.config.clone();
    let read = |board: &mut Board| board.ask(Channel::Omnis, &[0x81, 0, 2])[3..5].to_vec();
    let (keys, windows) = ([26, 27], after("save: full Windows"));
    let layer = LAYERS - 1;
    for (k, code) in keys.into_iter().zip([0x7e10, 0x7e11]) {
        board.assign(layer as u8, k, code)
    }
    let before = board.config.clone();
    for (k, mode) in [(keys[1], [1, 1]), (keys[0], [0, 1])] {
        // As a one-shot, for the thumb key of Nav has something else here.
        board.assign(0, KEY_A, 0x5283);
        board.tap(KEY_A);
        board.pass(600);
        board.tap(k);
        board.pass(600);
        // The device takes this over, and stores it.
        let os = board.controls.config().os();
        assert!(board.config.set_os(os));
        assert_eq!(read(&mut board), mode);
        board.edges.clear()
    }
    board.assign(0, KEY_A, mac.key(0, KEY_A.into()));
    assert!(board.config == before);
    // The words as Studio itself has them for Windows. It takes Ctrl and
    // Primary for one there, and Primary and GUI on a Mac.
    let words: Vec<[&str; 5]> = WORDS.lines().map(fields).collect();
    let same = |code: u16| {
        let code = format!("{code:04x}");
        let mut found = words.iter().filter(|w| w[0] == code);
        found.next().is_some_and(|w| found.all(|v| v[2] == w[2]))
    };
    let mut other = mac.clone();
    assert!(other.set_os(Os::Windows));
    let mut compared = 0;
    for l in 0..LAYERS {
        for k in (0..KEYS).filter(|&k| same(mac.key(l, k))) {
            assert_eq!(other.key(l, k), windows.config.key(l, k), "{l} {k}");
            compared += 1
        }
    }
    assert!(compared > 60, "{compared}");
}

#[test]
fn the_drum_obeys_its_settings_at_once() {
    let mut board = Board::default();
    let notch = |board: &mut Board, turn| {
        board.pass(200);
        let now = board.now;
        board.input(Input::Dial(turn, now));
        let codes: Vec<u8> = board.edges.drain(..).map(|e| e.1.code).collect();
        (board.moved(), codes)
    };
    let (up, right, louder) = (
        ([1, 0, 0, 0], vec![]),
        ([0, 1, 0, 0], vec![]),
        ([0; 4], vec![0xa9; 2]),
    );
    assert_eq!(notch(&mut board, -1), up);
    // Volume alone, up and down with Shift, sideways on Nav.
    board.block(Block::Dial, &[2, 0, 1]);
    assert_eq!(notch(&mut board, -1), louder);
    board.key(SHIFT, true);
    board.edges.clear();
    assert_eq!(notch(&mut board, -1), up);
    board.key(SHIFT, false);
    board.key(NAV, true);
    board.edges.clear();
    assert_eq!(notch(&mut board, 1), right);
    board.key(NAV, false);
    // The other way round.
    board.block(Block::Dial, &[0, 1, 2]);
    board.block(Block::Drum, &[1, 40, 0x80, 1]);
    board.edges.clear();
    assert_eq!(notch(&mut board, 1), up);
    // Six notches in a row: only what the hand does, or a coast after it,
    // and a longer one if it is to glide for longer.
    let flick = |board: &mut Board, gap: u32| {
        for _ in 0..6 {
            board.pass(gap);
            let now = board.now;
            board.input(Input::Dial(1, now))
        }
        board.moved()[0]
    };
    let mut ways = Vec::new();
    for (flags, glide) in [(0, 384u16), (2, 96), (2, 384), (2, 1600)] {
        let [low, high] = glide.to_le_bytes();
        board.block(Block::Drum, &[flags, 40, low, high]);
        ways.push(-flick(&mut board, 14))
    }
    assert_eq!(ways[0], 6);
    assert!(ways.is_sorted_by(|a, b| a + 4 < *b), "{ways:?}");
    // Notches 50 ms apart are a flick only if the setting says so.
    board.block(Block::Drum, &[2, 40, 0x80, 1]);
    assert_eq!(flick(&mut board, 50), -6);
    board.block(Block::Drum, &[2, 80, 0x80, 1]);
    assert!(flick(&mut board, 50) < -6);
}

#[test]
fn the_ball_obeys_its_settings_at_once() {
    let mut board = Board::default();
    let roll = |board: &mut Board, x, y| {
        board.pass(200);
        (0..10).for_each(|_| board.input(Input::Sensor(x, y)));
        board.moved()
    };
    // The sensor sits a quarter turn off in the case.
    assert_eq!(roll(&mut board, 10, 0), [0, 0, 0, -100]);
    assert_eq!(roll(&mut board, 0, 10), [0, 0, 100, 0]);
    // cos, sin, gain, time for clicks, flags
    let pointer = |board: &mut Board, turn: [i16; 2], gain: u16, click: u16, flags: u8| {
        let [cos, sin] = turn.map(i16::to_le_bytes);
        let numbers = [cos, sin, gain.to_le_bytes(), click.to_le_bytes()].concat();
        board.block(Block::Pointer, &[numbers, vec![flags]].concat())
    };
    pointer(&mut board, [10_000, 0], 2_500, 500, 0b101);
    assert_eq!(roll(&mut board, 10, 0), [0, 0, 0, -250]);
    pointer(&mut board, [10_000, 0], 1_000, 500, 0b010);
    assert_eq!(roll(&mut board, 10, 1), [0, 0, -100, 10]);
    // 30 degrees
    pointer(&mut board, [8_660, 5_000], 1_000, 500, 0);
    assert_eq!(roll(&mut board, 100, 0), [0, 0, 866, 500]);
    // J is the left button for as long as the setting says, or never.
    for (ms, button) in [(1_500, true), (0, false)] {
        pointer(&mut board, [10_000, 0], 1_000, ms, 0b101);
        for (wait, button) in [(1_400, button), (1_600, false)] {
            board.input(Input::Sensor(1, 0));
            board.pass(wait);
            board.edges.clear();
            board.tap(16);
            let code = if button { 0xd1 } else { 13 };
            assert_eq!(board.typed(), [(0, code)], "{ms} {wait}")
        }
    }
    board.moved();
    // While Nav is held it scrolls. 64 counts a step at first.
    board.key(NAV, true);
    assert_eq!(roll(&mut board, 64, 0), [10, 0, 0, 0]);
    assert_eq!(roll(&mut board, 0, 64), [0, 10, 0, 0]);
    board.block(Block::Scroll, &[0, 16, 0]);
    assert_eq!(roll(&mut board, 64, 0), [40, 0, 0, 0]);
    board.block(Block::Scroll, &[0b11, 0, 1]);
    assert_eq!(roll(&mut board, 64, 0), [-2, 0, 0, 0]);
    assert_eq!(roll(&mut board, 0, 64), [0, -2, 0, 0]);
}

#[test]
fn what_is_pressed_is_reported_as_studio_reads_it() {
    for line in LIVE.lines() {
        let [layer, down, expected] = fields(line);
        let ids = down.split(',').filter_map(|id| id.parse::<u32>().ok());
        let down = ids.fold(0, |all, id| all | 1 << id);
        let layer = layer.parse().unwrap();
        assert_eq!(pressed(layer, down), report(expected), "{line}")
    }
    // The keys themselves, also while nothing has been decided about them.
    let mut board = Board::default();
    let mut seen = Vec::new();
    for (k, down) in [(SPACE, true), (5, true), (SPACE, false), (5, false)] {
        board.key(k, down);
        seen.push(board.controls.live())
    }
    let (space, y) = (1 << SPACE, 1 << 5);
    assert_eq!(seen, [(0, space), (1, space | y), (0, y), (0, 0)]);
    // The right hand is gone, and with it its keys.
    board.key(5, true);
    board.key(0, true);
    board.input(Input::Disconnected);
    assert_eq!(board.controls.live(), (0, 1))
}

#[test]
fn the_keyboard_says_how_it_is() {
    let mut board = Board::default();
    let info = Info {
        version: [1, 2, 3],
        right: true,
        wireless: true,
        millivolts: [0x0506, 0x0708],
        optical: 8,
        profile: 2,
        profiles: [Slot::Pairing, Slot::Empty, Slot::Connected],
        id: [11, 12, 13, 14, 15, 16, 17, 18],
    };
    let mut ask = |at: u8, len: u8| {
        let mut r = [0; 32];
        r[..3].copy_from_slice(&[0x90, at, len]);
        assert!(asks_state(&r));
        let done = answer(Channel::Omnis, &mut board.config, &info, &mut r);
        assert_eq!(done, (false, None));
        r
    };
    let all = [
        1, 4, 4, 12, 1, 2, 3, 0, 3, 6, 5, 8, 7, 8, 2, 3, 0, 2, 11, 12, 13, 14, 15, 16, 17, 18,
    ];
    assert_eq!(ask(0, 26)[3..29], all);
    for (at, byte) in (0..).zip(all) {
        assert_eq!(ask(at, 1)[..5], [0x90, at, 1, byte, 0])
    }
    // Nothing after it, not even a part.
    assert_eq!([ask(26, 1)[0], ask(0, 27)[0], ask(255, 29)[0]], [0xff; 3]);
    assert!(!asks_state(&[0x91; 32]) && !asks_state(&[0x10; 32]));
}

#[test]
fn keyboards_have_different_numbers_that_do_not_show_the_chip() {
    let mut seen = BTreeSet::new();
    for a in 0..32 {
        for b in 0..32 {
            for chip in [[1 << a, 1 << b], [a, b], [u32::MAX - a, 0x1234_5678 ^ b]] {
                seen.insert((chip, id(chip)));
                let (id, chip) = (id(chip), chip.map(u32::to_le_bytes).concat());
                assert!(chip == [0; 8] || !id.windows(4).any(|w| chip.windows(4).any(|c| c == w)));
            }
        }
    }
    let ids: BTreeSet<[u8; 8]> = seen.iter().map(|s| s.1).collect();
    assert_eq!(ids.len(), seen.len());
}

/// The start of SHA-256 over a fixed text and the number of the chip, here
/// from Python's `hashlib`. A digest that is cut short has no way back.
#[test]
fn the_number_of_a_keyboard_is_a_digest() {
    for (chip, digest) in [
        ([0, 0], 0x70c4_d259_24f8_e823_u64),
        ([1, 0], 0xe11d_cb80_2112_8667),
        ([0, 1], 0x096e_f14d_c94e_4aed),
        ([0x0123_4567, 0x89ab_cdef], 0x0210_4369_3bf8_33bb),
        ([u32::MAX; 2], 0xc205_98e4_7d88_51ff),
    ] {
        assert_eq!(id(chip), digest.to_be_bytes());
        // Steps that can be undone one by one, as the numbers were made
        // before, lead to another chip.
        let mut n = u64::from_le_bytes(id(chip));
        let inverse = |odd: u64| {
            (0..6).fold(odd, |x, _| {
                x.wrapping_mul(2_u64.wrapping_sub(odd.wrapping_mul(x)))
            })
        };
        let unshift = |n: u64| n ^ n >> 31 ^ n >> 62;
        for odd in [0xbf58_476d_1ce4_e5b9, 0x9e37_79b9_7f4a_7c15] {
            n = unshift(n).wrapping_mul(inverse(odd))
        }
        assert_ne!(unshift(n), u64::from(chip[0]) | u64::from(chip[1]) << 32)
    }
}

/// Something that writes nonsense, or another program at the same interface.
/// Nothing of it may stop the keyboard, or leave settings that Studio cannot
/// read or that do not come back after a restart.
#[test]
fn nonsense_is_refused_or_harmless_and_never_stops_the_keyboard() {
    let mut seed = 0x9e37_79b9_u32;
    let mut random = move |below: u32| {
        for shift in [13, -17, 5] {
            seed ^= if shift > 0 {
                seed << shift
            } else {
                seed >> -shift
            }
        }
        seed % below
    };
    let questions: Vec<(Channel, Report)> = SESSIONS
        .lines()
        .filter(|l| !l.starts_with('#'))
        .map(fields)
        .map(|[channel, question, _]| (channel_of(channel), report(question)))
        .collect();
    let mut board = Board::default();
    let mut refused = 0;
    for round in 0..60_000 {
        // What Studio may ask with some bytes changed, or all of them.
        let (channel, mut r) = questions[random(questions.len() as u32) as usize];
        match random(8) {
            0 => r = [0; 32].map(|_: u8| random(256) as u8),
            n => (0..n).for_each(|_| r[random(14) as usize] = random(256) as u8),
        }
        let before = board.config.clone();
        let (done, order) = board.say(channel, r);
        if done[0] == 0xff && r[0] != 0xff {
            refused += 1;
            assert!(board.config == before && order.is_none(), "{r:02x?}")
        }
        if board.config != before {
            let again = Config::decode(&board.config.encode());
            assert!(again.as_ref() == Some(&board.config), "{r:02x?}");
            // Every block is one that Studio writes, too, so it can read it.
            for block in Block::ALL {
                let mut now = [0; 40];
                let len = board.config.read(block, &mut now);
                let same = board.config.clone().set_block(block, 0, &now[..len]);
                assert_eq!(same, Some(false), "{block:?} {now:02x?}")
            }
        }
        // Somebody types meanwhile.
        if round % 7 == 0 {
            let (k, down) = (random(KEYS as u32) as u8, random(2) == 0);
            board.key(k, down);
            board.pass(random(80))
        }
        if round % 97 == 0 {
            let now = board.now;
            board.input(Input::Dial(1, now));
            board.input(Input::Sensor(random(200) as i16 - 100, -7))
        }
    }
    assert!(refused > 5_000, "{refused}");
    // All keys up: nothing hangs, neither a key nor a timer.
    (0..KEYS as u8).for_each(|k| board.key(k, false));
    board.pass(120_000);
    assert_eq!(board.controls.wait(board.now), None);
    board.timed();
    // It can still be set up from the start.
    let mut board = after("save: everything");
    let keys = board.config.clone();
    board.ask(Channel::Omnis, &[Block::Pointer as u8, 0, 9]);
    assert!(board.config == keys, "a pointer that does not move");
}

/// Wherever the connection ends, what has been written so far is a set of
/// settings that types, and Studio can read it and go on.
#[test]
fn a_session_cut_off_anywhere_leaves_settings_that_can_be_read() {
    let parts: Vec<&str> = SESSIONS.split("# ").collect();
    let read = parts.iter().find(|p| p.starts_with("load: full Mac"));
    let read: Vec<&str> = read.unwrap().lines().skip(1).collect();
    let write = parts.iter().find(|p| p.starts_with("save: full Mac"));
    let write: Vec<&str> = write.unwrap().lines().skip(1).collect();
    let mut board = after("load: everything");
    let whole = after("save: full Mac").config;
    for cut in 0..=write.len() {
        let mut again = Config::decode(&board.config.encode()).unwrap();
        assert!(again == board.config);
        for line in &read {
            let [channel, question, _] = fields(line);
            let mut r = report(question);
            let done = answer(channel_of(channel), &mut again, &info(), &mut r);
            assert_eq!(done, (false, None));
            assert_ne!(r[0], 0xff, "{cut}: {line}")
        }
        // Everything once more, as Studio does after an interruption.
        for line in write.iter().filter(|_| cut % 40 == 0) {
            let [channel, question, _] = fields(line);
            answer(
                channel_of(channel),
                &mut again,
                &info(),
                &mut report(question),
            );
        }
        assert!(cut % 40 != 0 || again == whole, "{cut}");
        if let Some(line) = write.get(cut) {
            let [channel, question, _] = fields(line);
            board.say(channel_of(channel), report(question));
        }
    }
    assert!(board.config == whole)
}
