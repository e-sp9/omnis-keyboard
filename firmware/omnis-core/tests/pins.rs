//! The pin assignment of both boards, written out once more from the
//! schematics, and the path from a matrix crossing to a logical key.
use omnis_core::{input::*, pins::*};
use std::collections::BTreeSet;

/// (function, bit of port 0). Nothing uses port 1.
const LEFT_BOARD: [(&str, u8); 19] = [
    ("R0", 13),
    ("R1", 25),
    ("R2", 27),
    ("R3", 22),
    ("C0", 26),
    ("C1", 7),
    ("C2", 11),
    ("C3", 14),
    ("C4", 15),
    ("C5", 20),
    ("ENC_A", 19),
    ("ENC_B", 21),
    ("ENC_PU_A", 17),
    ("ENC_PU_B", 16),
    ("LED_ON", 24),
    ("LED_PUMP", 23),
    ("VBAT_SENSE", 4),
    ("VBUS_MON", 5),
    ("RESET_N", 18),
];
const RIGHT_BOARD: [(&str, u8); 22] = [
    ("R0", 19),
    ("R1", 11),
    ("R2", 15),
    ("R3", 26),
    ("C0", 14),
    ("C1", 13),
    ("C2", 16),
    ("C3", 7),
    ("C4", 22),
    ("LED_ON", 24),
    ("LED_PUMP", 25),
    ("SENS_EN", 2),
    ("V18_EN", 30),
    ("SENS_MON", 3),
    ("NCS", 17),
    ("SCLK", 21),
    ("SDIO", 20),
    ("SDIO_DIR", 23),
    ("MOTION", 27),
    ("VBAT_SENSE", 4),
    ("VBUS_MON", 5),
    ("RESET_N", 18),
];

fn firmware(right: bool) -> Vec<(String, u8)> {
    let board = side(right);
    let mut out = vec![];
    let mut add = |name: &str, p: u8| out.push((name.to_string(), p));
    for (i, &p) in board.rows.iter().enumerate() {
        add(&format!("R{i}"), p)
    }
    for (i, &p) in board.cols.iter().enumerate() {
        add(&format!("C{i}"), p)
    }
    let common = [
        ("LED_ON", LED_ON),
        ("LED_PUMP", board.led_pump),
        ("VBAT_SENSE", VBAT_SENSE),
        ("VBUS_MON", VBUS_MON),
        ("RESET_N", RESET_N),
    ];
    let own: &[(&str, u8)] = if right {
        &[
            ("SENS_EN", SENS_EN),
            ("V18_EN", V18_EN),
            ("SENS_MON", SENS_MON),
            ("NCS", NCS_MCU),
            ("SCLK", SCLK_MCU),
            ("SDIO", SDIO_MCU),
            ("SDIO_DIR", SDIO_DIR),
            ("MOTION", MOTION_MCU),
        ]
    } else {
        &[
            ("ENC_A", ENC_A),
            ("ENC_B", ENC_B),
            ("ENC_PU_A", ENC_PU_A),
            ("ENC_PU_B", ENC_PU_B),
        ]
    };
    for &(name, p) in common.iter().chain(own) {
        add(name, p)
    }
    out
}

#[test]
fn every_pin_matches_the_board_and_none_is_used_twice() {
    for (right, board) in [(false, &LEFT_BOARD[..]), (true, &RIGHT_BOARD[..])] {
        let used: BTreeSet<_> = firmware(right).into_iter().collect();
        let want: BTreeSet<_> = board
            .iter()
            .map(|&(name, bit)| (name.to_string(), pin(0, bit)))
            .collect();
        assert_eq!(used, want);
        let pins: BTreeSet<_> = used.iter().map(|u| u.1).collect();
        assert_eq!(pins.len(), board.len(), "a pin with two functions");
        // P0.00 and P0.01 are the pads of the crystal that is not fitted.
        assert!(pins.iter().all(|&p| (2..32).contains(&p)));
    }
}

#[test]
fn analog_inputs_match_their_saadc_channels() {
    // nRF52840 analog inputs AIN0..=AIN7.
    let analog = [2, 3, 4, 5, 28, 29, 30, 31].map(|bit| pin(0, bit));
    for (p, ain) in [
        (VBAT_SENSE, VBAT_AIN),
        (VBUS_MON, VBUS_AIN),
        (SENS_MON, SENS_AIN),
    ] {
        assert_eq!(analog[usize::from(ain)], p);
    }
}

#[test]
fn optical_supplies_are_task_outputs_that_start_low() {
    // GPIOTE CONFIG: MODE task, PSEL, no OUT polarity, OUTINIT low.
    assert_eq!(task_output(SENS_EN), 3 | 2 << 8);
    assert_eq!(task_output(V18_EN), 3 | 30 << 8);
    assert_eq!(task_output(31) >> 16, 0);
}

/// Every switch of a board as (row, column, logical position). The four
/// corner keys of the left hand sit on row 3 at columns 0 to 2 and 5, so its
/// innermost thumb key is on row 0.
fn switches(right: bool) -> Vec<(u8, u8, u8)> {
    let mut out = vec![];
    // Rows 0 to 2 count from the front row up, columns from the pinky.
    for row in 0..3 {
        for col in 0..5 {
            let place = if right { 9 - col } else { col };
            out.push((row, col, (2 - row) * 10 + place))
        }
    }
    out.extend_from_slice(if right {
        &[(3, 2, 36), (3, 3, 37), (3, 4, 38)]
    } else {
        &[
            (3, 0, 30),
            (3, 1, 31),
            (3, 2, 32),
            (3, 3, 33),
            (3, 4, 34),
            (0, 5, 35),
            (3, 5, 39),
        ]
    });
    out
}

#[test]
fn scanning_the_pins_finds_all_40_keys_once() {
    let mut keys = BTreeSet::new();
    for (right, count) in [(false, 22), (true, 18)] {
        let Side { rows, cols, .. } = *side(right);
        let list = switches(right);
        assert_eq!(list.len(), count);
        assert_eq!((rows.len(), cols.len()), (4, if right { 5 } else { 6 }));
        for &(row, col, place) in &list {
            // Press one key: scan as the firmware does, drive a column and
            // read every row.
            let closed = (cols[usize::from(col)], rows[usize::from(row)]);
            let mut found = vec![];
            for (c, &driven) in cols.iter().enumerate() {
                for (r, &read) in rows.iter().enumerate() {
                    if (driven, read) == closed {
                        found.push(position(right, r as u8, c as u8).unwrap())
                    }
                }
            }
            assert_eq!(found, [place], "{right} {row} {col}");
            assert!(keys.insert(place));
        }
        // Crossings without a switch have no key.
        let named = (0..4u8)
            .flat_map(|r| (0..6u8).map(move |c| (r, c)))
            .filter(|&(r, c)| position(right, r, c).is_some())
            .count();
        assert_eq!(named, count);
    }
    assert_eq!(keys, (0..40).collect());
    assert_eq!(keys.len(), KEYS);
    // The keys the layout names.
    for (right, row, col, key) in [
        (false, 3, 2, VOICE),
        (false, 3, 3, SHIFT),
        (false, 3, 4, SPACE),
        (false, 0, 5, PRIMARY),
        (false, 3, 5, MACRO),
        (true, 3, 2, ALT),
        (true, 3, 4, ENTER),
    ] {
        assert_eq!(position(right, row, col), Some(key));
    }
}

#[test]
fn column_5_of_the_left_has_the_macro_key_and_the_thumb_key_it_displaced() {
    let at = |name| LEFT_BOARD.iter().find(|p| p.0 == name).unwrap().1;
    // As the boards are wired: SK18 to R0, SK4 of the corner to R3.
    let crossing = |row, col| {
        let row = LEFT_PINS.rows.iter().position(|&p| p == pin(0, row));
        let col = LEFT_PINS.cols.iter().position(|&p| p == pin(0, col));
        position(false, row.unwrap() as u8, col.unwrap() as u8)
    };
    assert_eq!([at("R0"), at("R3"), at("C5")], [13, 22, 20]);
    assert_eq!(crossing(13, 20), Some(PRIMARY));
    assert_eq!(crossing(22, 20), Some(MACRO));
    assert_eq!([LEFT[0][5], LEFT[3][5]], ["thumb3", "macro"]);
    // The other two crossings of the column stay without a switch.
    assert_eq!([crossing(25, 20), crossing(27, 20)], [None, None]);
}

#[test]
fn rows_get_their_settling_time() {
    const { assert!(ROW_SETTLE_US >= 15) };
    // One full scan stays far below the 5 ms debounce.
    const { assert!(6 * ROW_SETTLE_US < 1_000) };
}
