//! Runs `device/src/settings.rs` on the host, with the storage that RMK uses.
//! Settings come and go in their partition and nowhere else, and pairings
//! outlive a new build.
mod board;
#[path = "../../../device/src/settings.rs"]
mod settings;
mod studio {
    use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
    use omnis_core::config::Config;
    pub static UNSAVED: Signal<CriticalSectionRawMutex, Config> = Signal::new();
    pub async fn unsaved() -> Config {
        UNSAVED.wait().await
    }
}

use board::{Board, CALIBRATION, COUNT, END, FLASH, LOG, OTHERS, SETTINGS, read_word};
use embassy_futures::{
    block_on,
    select::{Either3, select3},
    yield_now,
};
use embedded_storage_async::nor_flash::{NorFlash, ReadNorFlash};
use omnis_core::{config::Config, store::RECORD};
use sequential_storage::{
    cache::Cache,
    map::{MapConfig, MapStorage},
};
use settings::{RMKS, Request, Settings, open};
use std::sync::{Mutex, PoisonError};

/// Where the half of RMK ends and that of Studio starts.
const MIDDLE: usize = SETTINGS + RMKS as usize * 4096;

/// The power task and the task that stores what Studio changes.
fn run(script: impl AsyncFnOnce()) {
    static TURN: Mutex<()> = Mutex::new(());
    let _turn = TURN.lock().unwrap_or_else(PoisonError::into_inner);
    let power = async {
        let mut board = Board::default();
        loop {
            let request = settings::REQUEST.wait().await;
            loop {
                if let Some(ok) = request.execute(&mut board) {
                    break Request::finish(ok);
                }
                yield_now().await
            }
        }
    };
    block_on(async {
        let keep = async { settings::keep(open().await.store).await };
        let done = select3(power, script(), keep).await;
        assert!(matches!(done, Either3::Second(())))
    });
    // Whatever has happened, this has not.
    FLASH.with_borrow(|f| {
        assert_eq!(f.len(), END / 4);
        let outside = f[..SETTINGS / 4].iter().chain(&f[LOG / 4..]);
        assert!(outside.into_iter().all(|&w| w == OTHERS))
    })
}
async fn store(config: &Config) {
    let end = COUNT.get().0 + RECORD as u32 / 4;
    studio::UNSAVED.signal(config.clone());
    while COUNT.get().0 < end {
        yield_now().await
    }
    yield_now().await;
    let saved = open().await.saved;
    assert!(saved.is_some_and(|s| s.config == *config))
}
/// An entry as RMK 0.9.0 writes it: the number of its key, and then of what
/// the value is.
async fn entry(key: &[u8], value: &[u8]) {
    let config = const { MapConfig::new(SETTINGS as u32..MIDDLE as u32) };
    let cache = Cache::new_uncached();
    let mut map = MapStorage::<[u8; 2], _, _>::new(Settings::rmk(false), config, cache);
    let key = [key, &[0; 2]].concat();
    let mut buffer = [0; 256];
    map.store_item(&mut buffer, &[key[0], key[1]], &value)
        .await
        .unwrap()
}
async fn bond(slot: u8, forgotten: bool) {
    let mut value = [0x33; 60];
    value[..3].copy_from_slice(&[5, slot, forgotten.into()]);
    entry(&[6, slot], &value).await
}

#[test]
fn the_partition_lies_between_the_calibration_and_the_stop_log() {
    let number = |text: &str| match text.trim().strip_prefix("0x") {
        Some(hex) => usize::from_str_radix(hex, 16).unwrap(),
        None => match text.trim().strip_suffix('K') {
            Some(k) => k.parse::<usize>().unwrap() * 1024,
            None => text.trim().parse().unwrap(),
        },
    };
    let memory = include_str!("../../../device/memory.x");
    let region = |name: &str| {
        let line = memory.lines().find(|l| l.trim().starts_with(name)).unwrap();
        let (origin, length) = line.split_once(", LENGTH = ").unwrap();
        let start = number(origin.split_once("ORIGIN = ").unwrap().1);
        (start, start + number(length))
    };
    assert_eq!(region("FLASH"), (0, CALIBRATION));
    assert_eq!(region("CALIBRATION"), (CALIBRATION, SETTINGS));
    assert_eq!(region("SETTINGS"), (SETTINGS, LOG));
    assert_eq!(region("STOP_LOG"), (LOG, END));
    let device = include_str!("../../../device/src/board.rs");
    for (name, value) in [
        ("CALIBRATION", CALIBRATION),
        ("SETTINGS", SETTINGS),
        ("LOG", LOG),
    ] {
        let start = format!("pub const {name}: usize = ");
        let line = device.lines().find_map(|l| l.strip_prefix(&start));
        assert_eq!(number(line.unwrap().trim_end_matches(';')), value)
    }
    assert_eq!((CALIBRATION, LOG), (0xed000, 0xfe000));
}

#[test]
fn rmk_reaches_its_own_half_only() {
    run(async || {
        let mut flash = Settings::rmk(false);
        let edges = [
            0,
            CALIBRATION - 4096,
            CALIBRATION,
            SETTINGS - 4096,
            SETTINGS - 4,
            SETTINGS,
            SETTINGS + 4,
            MIDDLE - 4096,
            MIDDLE - 4,
            MIDDLE,
            LOG - 4,
            LOG,
            LOG + 4096,
            END - 4,
            u32::MAX as usize - 4095,
            u32::MAX as usize - 3,
        ];
        let mut words = 0;
        for at in edges {
            for len in [4, 8, 4096] {
                let inside = at >= SETTINGS && at + len <= MIDDLE;
                let mut bytes = vec![0; len];
                let read = flash.read(at as u32, &mut bytes).await;
                assert_eq!(read.is_ok(), inside, "{at:x} {len}");
                let wrote = flash.write(at as u32, &vec![0; len]).await;
                assert_eq!(wrote.is_ok(), inside, "{at:x} {len}");
                words += if inside { len / 4 } else { 0 };
            }
            // Not on the border of a word.
            assert!(flash.write(at as u32 | 1, &[0; 4]).await.is_err());
            assert!(flash.write(at as u32, &[0; 3]).await.is_err());
            let to = (at as u32).saturating_add(4096);
            let whole = at.is_multiple_of(4096) && (SETTINGS..MIDDLE).contains(&at);
            assert_eq!(flash.erase(at as u32, to).await.is_ok(), whole, "{at:x}")
        }
        assert_eq!(COUNT.get(), (words as u32, 2));
        let (from, to) = (SETTINGS as u32, MIDDLE as u32);
        for (from, to) in [
            (from, to + 4096),
            (from - 4096, to),
            (to, from),
            (from, LOG as u32),
        ] {
            assert!(flash.erase(from, to).await.is_err())
        }
        assert_eq!(COUNT.get().1, 2);
        assert!((MIDDLE..LOG).step_by(4).all(|at| read_word(at) == u32::MAX))
    })
}

#[test]
fn a_new_build_of_rmk_finds_its_pairings_still_there() {
    run(async || {
        // The first start: what is there is from nobody knows whom.
        let found = open().await;
        assert!(found.saved.is_none() && found.paired.is_none());
        let mut config = Config::default();
        store(&config).await;
        assert_eq!(open().await.paired, Some(0));
        // The other hand, and three destinations, of which one is forgotten.
        entry(&[4, 0], &[3, 0, 1, 1, 2, 3, 4, 5, 6]).await;
        for (slot, forgotten) in [(0, false), (2, false), (1, false), (0, true)] {
            bond(slot, forgotten).await
        }
        entry(&[0], &[0, 1]).await;
        entry(&[5], &[4, 2]).await;
        assert_eq!(open().await.paired, Some(0b110));
        // The settings of Studio go on without touching any of it.
        let rmks = || {
            (SETTINGS..MIDDLE)
                .step_by(4)
                .map(read_word)
                .collect::<Vec<_>>()
        };
        let before = rmks();
        for code in 4..24 {
            config.set_key(1, 2, code);
            store(&config).await
        }
        assert!(rmks() == before && COUNT.get().1 > 0);
        // A new build wants to start over. It has to live with what is there.
        let (from, to) = (SETTINGS as u32, MIDDLE as u32);
        let erased = COUNT.get().1;
        assert!(Settings::rmk(true).erase(from, to).await.is_err());
        assert!(rmks() == before && COUNT.get().1 == erased);
        let found = open().await;
        assert_eq!(found.paired, Some(0b110));
        assert!(found.saved.unwrap().config == config);
        // A single sector is what its storage erases as it goes round.
        assert!(Settings::rmk(true).erase(from, from + 4096).await.is_ok());
        // With nothing to keep, all of it goes, and nothing of Studio's.
        assert!(Settings::rmk(false).erase(from, to).await.is_ok());
        assert!(rmks().iter().all(|&w| w == u32::MAX));
        let found = open().await;
        assert_eq!(found.paired, Some(0));
        assert!(found.saved.unwrap().config == config);
    })
}

/// Many more pairings and settings than fit in at once.
#[test]
fn both_halves_go_round_at_the_same_time() {
    run(async || {
        let mut config = Config::default();
        store(&config).await;
        for round in 0..200_u16 {
            bond((round % 3) as u8, round % 7 == 0).await;
            config.set_key(3, 39, round + 4);
            store(&config).await;
            let last = |slot| (0..=round).rev().find(|r| r % 3 == slot);
            let expected = (0..3).filter(|&slot| last(slot).is_some_and(|r| r % 7 != 0));
            let expected = expected.fold(0, |all, slot| all | 1 << slot);
            assert_eq!(open().await.paired, Some(expected), "{round}")
        }
        assert!(COUNT.get().1 > 20);
    })
}
