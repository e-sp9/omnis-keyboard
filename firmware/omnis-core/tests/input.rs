use omnis_core::{input::*, pins::position};
fn sequence(events: &[(u8, bool, u32)]) -> Vec<i16> {
    let mut layout = Layout::default();
    let mut out = vec![];
    for &(k, down, t) in events {
        layout.event(k, down, t, &mut |e| {
            out.push(i16::from(e.code) * if e.down { 1 } else { -1 })
        })
    }
    out
}
#[test]
fn matrix_matches_case() {
    let mut keys = vec![];
    for right in [true, false] {
        for row in 0..4 {
            for col in 0..6 {
                if let Some(k) = position(right, row, col) {
                    keys.push(k)
                }
            }
        }
    }
    keys.sort_unstable();
    assert_eq!(keys, (0..KEYS as u8).collect::<Vec<_>>());
    assert_eq!(position(false, 0, 5), Some(PRIMARY));
    assert_eq!(position(false, 3, 5), Some(MACRO));
    assert_eq!(position(true, 3, 2), Some(ALT));
    assert_eq!(position(false, 2, 0), Some(0));
    assert_eq!(position(true, 2, 0), Some(9));
    assert_eq!(position(false, 3, 4), Some(SPACE));
    assert_eq!(position(true, 3, 4), Some(ENTER));
    assert_eq!(position(false, 3, 2), Some(VOICE));
}
#[test]
fn all_base_letters_and_punctuation() {
    for (i, &c) in b"qwertyuiopasdfghjkl;zxcvbnm,./".iter().enumerate() {
        let code = match c {
            b';' => 51,
            b',' => 54,
            b'.' => 55,
            b'/' => 56,
            _ => i16::from(c - b'a' + 4),
        };
        assert_eq!(
            sequence(&[(i as u8, true, 0), (i as u8, false, 15)]),
            [code, -code]
        );
    }
}
#[test]
fn all_layers_release_every_key() {
    for layer in [SPACE, ENTER, NAV] {
        for k in 0..30 {
            let v = sequence(&[
                (layer, true, 0),
                (k, true, 40),
                (layer, false, 50),
                (k, false, 60),
            ]);
            let mut keys = std::collections::BTreeSet::new();
            for e in v {
                if e > 0 {
                    assert!(keys.insert(e))
                } else {
                    assert!(keys.remove(&-e))
                }
            }
            assert!(keys.is_empty())
        }
    }
}
#[test]
fn layer_chords_and_thumb_taps() {
    assert_eq!(
        sequence(&[
            (SPACE, true, 0),
            (SPACE, false, 15),
            (ENTER, true, 90),
            (ENTER, false, 100)
        ]),
        [44, -44, 40, -40]
    );
    assert_eq!(
        sequence(&[
            (SPACE, true, 0),
            (1, true, 5),
            (SPACE, false, 9),
            (1, false, 10)
        ]),
        [31, -31]
    );
    assert_eq!(sequence(&[(SPACE, true, 0), (SHIFT, true, 10)]), [39]);
    assert_eq!(
        sequence(&[
            (ENTER, true, 0),
            (1, true, 10),
            (1, false, 100),
            (ENTER, false, 140)
        ]),
        [225, 31, -31, -225]
    );
    assert_eq!(
        sequence(&[
            (NAV, true, 0),
            (7, true, 3),
            (16, true, 4),
            (17, true, 5),
            (18, true, 6)
        ]),
        [82, 80, 81, 79]
    );
    assert_eq!(
        sequence(&[(NAV, true, 0), (24, true, 1), (25, true, 2)]),
        [240, 241]
    );
}
#[test]
fn language_combo_window_and_rollover() {
    assert_eq!(
        sequence(&[
            (13, true, 0),
            (16, true, 44),
            (16, false, 46),
            (13, false, 50)
        ]),
        [224, 44, -44, -224]
    );
    assert_eq!(
        sequence(&[
            (13, true, 0),
            (16, true, 45),
            (16, false, 46),
            (13, false, 50)
        ]),
        [9, 13, -13, -9]
    );
}
#[test]
fn mode_change_keeps_original_modifier_release() {
    assert_eq!(
        sequence(&[
            (PRIMARY, true, 0),
            (NAV, true, 4),
            (27, true, 6),
            (27, false, 7),
            (NAV, false, 8),
            (PRIMARY, false, 9),
            (PRIMARY, true, 10),
            (22, true, 11),
            (22, false, 12),
            (PRIMARY, false, 13),
            (16, true, 15),
            (13, true, 18)
        ]),
        [227, -227, 224, 6, -6, -224, 227, 44, -44, -227]
    );
}
#[test]
fn voice_tap_is_one_toggle_only() {
    assert_eq!(
        sequence(&[
            (VOICE, false, 0),
            (VOICE, true, 1),
            (VOICE, true, 100),
            (VOICE, false, 300),
            (VOICE, false, 301)
        ]),
        [224, 226, 44, -44, -226, -224]
    );
    assert_eq!(
        sequence(&[
            (NAV, true, 0),
            (27, true, 1),
            (VOICE, true, 5),
            (VOICE, false, 45)
        ]),
        [224, 225, 44, -44, -225, -224]
    );
}
#[test]
fn voice_hold_at_threshold_and_time_wrap() {
    assert_eq!(
        sequence(&[(VOICE, true, 0), (VOICE, false, 300)]),
        [224, 226, -226, -224]
    );
    let mut map = Layout::default();
    let mut out = vec![];
    let mut emit = |e| out.push(e);
    map.event(VOICE, true, u32::MAX - 99, &mut emit);
    map.tick(199, &mut emit);
    map.tick(200, &mut emit);
    map.tick(301, &mut emit);
    map.event(VOICE, false, 401, &mut emit);
    assert_eq!(
        out.iter().map(|e| (e.code, e.down)).collect::<Vec<_>>(),
        [(224, true), (226, true), (226, false), (224, false)]
    );
}
#[test]
fn mouse_layer_drag_and_disconnect() {
    let mut map = Layout::default();
    map.motion(1);
    let mut edges = vec![];
    let mut emit = |e: Edge| edges.push((e.code, e.down));
    map.event(16, true, 10, &mut emit);
    map.event(30, true, 11, &mut emit);
    map.release_right(&mut emit);
    map.event(30, false, 600, &mut emit);
    map.event(16, true, 601, &mut emit);
    map.tick(650, &mut emit);
    assert_eq!(edges, [(209, true), (209, false), (13, true)]);
}
#[test]
fn quadrature_reversals_bounce_and_modes() {
    let mut d = Dial::default();
    let steps = [3, 1, 3, 1, 1, 0, 2, 2, 0, 1, 3].map(|v| d.sample(v & 2 != 0, v & 1 != 0));
    assert_eq!(steps, [0, 0, 0, 0, 0, 0, 1, 0, 0, 0, -1]);
    let mut map = Layout::default();
    let mut codes = vec![];
    let mut emit = |e: Edge| {
        if e.down {
            codes.push(e.code)
        }
    };
    map.dial(1, &mut emit);
    map.event(SHIFT, true, 1, &mut emit);
    map.dial(-1, &mut emit);
    map.dial(1, &mut emit);
    map.event(NAV, true, 2, &mut emit);
    map.dial(1, &mut emit);
    map.dial(-1, &mut emit);
    assert_eq!(codes, [0xda, 0xe1, 0xdb, 0xdc, 0xaa, 0xa9]);
}

#[test]
fn corner_drum_and_clicks_follow_the_bezel() {
    // EC12E Output Wave. A closes first on a downward stroke (CW).
    // Open contacts read high. Start and finish with A open.
    for (samples, nav, expected) in [
        ([3, 1, 0, 2, 3], false, 0xda),
        ([3, 2, 0, 1, 3], false, 0xd9),
        ([3, 1, 0, 2, 3], true, 0xaa),
        ([3, 2, 0, 1, 3], true, 0xa9),
    ] {
        let mut dial = Dial::default();
        let mut layout = Layout::default();
        let mut edges = vec![];
        if nav {
            layout.event(NAV, true, 0, &mut |_| {});
        }
        for ab in samples {
            layout.dial(dial.sample(ab & 2 != 0, ab & 1 != 0), &mut |e| {
                edges.push((e.code, e.down))
            });
        }
        assert_eq!(edges, [(expected, true), (expected, false)]);
    }
    for (column, button) in [(0, 0xd1), (1, 0xd2)] {
        let key = position(false, 3, column).unwrap();
        assert_eq!(
            sequence(&[(key, true, 0), (key, false, 80)]),
            [button, -button]
        );
    }
    assert_eq!(position(false, 3, 2), Some(VOICE));
}

#[test]
fn the_macro_key_types_nothing_and_changes_no_other_key() {
    assert_eq!(sequence(&[(MACRO, true, 0), (MACRO, false, 900)]), []);
    // Any key, on any layer and for either OS, types the same with the macro
    // key tapped or held anywhere in between.
    for os in [26, 27] {
        for layer in [None, Some(SPACE), Some(ENTER), Some(NAV), Some(SHIFT)] {
            for k in (0..KEYS as u8).filter(|&k| k != MACRO) {
                for hold in [20, 400] {
                    let mut plain = vec![(NAV, true, 0), (os, true, 1)];
                    plain.extend([(os, false, 2), (NAV, false, 3)]);
                    plain.extend(layer.map(|l| (l, true, 1_000)));
                    plain.extend([(k, true, 1_010), (k, false, 1_010 + hold)]);
                    plain.extend(layer.map(|l| (l, false, 1_020 + hold)));
                    let expected = sequence(&plain);
                    for down in 0..=plain.len() {
                        for up in down..=plain.len() {
                            let time = |i: usize| i.checked_sub(1).map_or(0, |i| plain[i].2);
                            let mut mixed = plain.clone();
                            mixed.insert(up, (MACRO, false, time(up)));
                            mixed.insert(down, (MACRO, true, time(down)));
                            assert_eq!(sequence(&mixed), expected, "{mixed:?}");
                        }
                    }
                }
            }
        }
    }
    // A brush of it keeps the space, the newline and the choice of language.
    for (k, code) in [(SPACE, 44), (ENTER, 40)] {
        let brushed = [(k, true, 0), (MACRO, true, 50), (k, false, 100)];
        assert_eq!(sequence(&brushed), [code, -code]);
    }
    let both = [(13, true, 0), (MACRO, true, 20), (16, true, 44)];
    assert_eq!(sequence(&both), [224, 44, -44, -224]);
}

#[test]
fn split_disconnect_drains_used_pending_and_combo() {
    for used in [false, true] {
        let mut l = Layout::default();
        let mut out = vec![];
        l.event(ENTER, true, 0, &mut |_| ());
        if used {
            l.event(0, true, 2, &mut |_| ());
            l.event(0, false, 3, &mut |_| ())
        }
        l.release_right(&mut |_| ());
        l.event(0, true, 4, &mut |e| out.push(e.code));
        assert_eq!(out, [20]);
    }
    let mut l = Layout::default();
    l.event(16, true, 0, &mut |_| ());
    l.release_right(&mut |_| ());
    l.tick(100, &mut |_| panic!());
}
#[test]
fn service_keys_forward_single_and_two_key_events_immediately() {
    let mut f = ServiceKeys::default();
    for i in [0, 4, 12, 16, 22] {
        let bit = 1 << i;
        for raw in [bit, bit | 1 << 15, 1 << 15, 0] {
            assert_eq!(f.report(raw), raw);
        }
    }
}

#[test]
fn alternating_hands_and_enter_layer_keep_typing_order() {
    for (index, left, expected) in [
        (4, 2, vec![17, 8]),
        (16, 2, vec![28, 8]),
        (12, 10, vec![19, 4]),
        (4, 12, vec![17, 7]),
        (22, 0, vec![225, 30]),
    ] {
        let mut f = ServiceKeys::default();
        let raw = f.report(1 << index);
        let i = raw.trailing_zeros() as u8;
        let right = position(true, i / 6, i % 6).unwrap();
        assert_eq!(sequence(&[(right, true, 0), (left, true, 1)]), expected);
    }
}
#[test]
fn completed_chord_releases_once_and_preserves_unrelated_keys() {
    for chord in [SERVICE, SHUTDOWN] {
        let mut f = ServiceKeys::default();
        let other = 1 << 15;
        let two = chord & !(1 << 22);
        let visible = f.report(two);
        assert_eq!(visible, two);
        let next = f.report(chord);
        assert_eq!(visible & !next, two); // both KeyUp edges, no third KeyDown
        assert_eq!(next, 0);
        for raw in [chord, two, chord, chord | other, (1 << 22) | other, other] {
            assert_eq!(f.report(raw), raw & other);
        }
        assert_eq!(f.report(1 << 22), 1 << 22);
        assert_eq!(f.report(0), 0);
    }
}
