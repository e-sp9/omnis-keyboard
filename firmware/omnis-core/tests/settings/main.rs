//! Runs `device/src/settings.rs` on the host, with the storage that RMK uses.
//! Settings come and go in their partition and nowhere else, and pairings
//! outlive a new build.
mod board;
#[path = "../../../device/src/settings.rs"]
mod settings;
mod studio {
    use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
    use omnis_core::store::Contents;
    use std::cell::RefCell;
    pub static UNSAVED: Signal<CriticalSectionRawMutex, ()> = Signal::new();
    thread_local! {
        pub static LATEST: RefCell<Contents> = RefCell::default();
    }
    pub async fn unsaved() {
        UNSAVED.wait().await
    }
    pub fn contents() -> Contents {
        LATEST.with_borrow(Clone::clone)
    }
    pub fn change(contents: &Contents) {
        LATEST.set(contents.clone());
        UNSAVED.signal(())
    }
}

use board::{
    Board, CALIBRATION, COUNT, END, FEED, FLASH, Feed, LOG, OTHERS, SAG, SEALED, SETTINGS, STUCK,
    allowed, read_word,
};
use embassy_futures::{
    block_on,
    select::{Either3, select3},
    yield_now,
};
use embedded_storage_async::nor_flash::{NorFlash, ReadNorFlash};
use omnis_core::{
    config::Config,
    journal::ERASE_STEPS,
    schedule::{Refusals, Retry, STORE_REFUSED_US},
    store::{Contents, RECORD, SECTOR, SLOT},
};
use sequential_storage::{
    cache::Cache,
    map::{MapConfig, MapStorage},
};
use settings::{ALLOWED, REFUSED, REQUEST, RMKS, Request, Settings, open};
use std::{
    cell::Cell,
    sync::{Mutex, PoisonError, atomic::Ordering::*},
};

/// Where the half of RMK ends and that of Studio starts.
const MIDDLE: usize = SETTINGS + RMKS as usize * 4096;

thread_local! {
    /// The time in microseconds, how many requests there have been, and when
    /// the last one was in the way of the optics.
    static NOW: Cell<u32> = const { Cell::new(u32::MAX - 3_000_000) };
    static REQUESTS: Cell<u32> = const { Cell::new(0) };
    static LAST_IO: Cell<Option<u32>> = const { Cell::new(None) };
}
fn pass(us: u32) {
    NOW.set(NOW.get().wrapping_add(us))
}
/// This much time, in which everything else goes on.
async fn wait(seconds: u32) {
    let start = NOW.get();
    while NOW.get().wrapping_sub(start) < seconds * 1_000_000 {
        yield_now().await
    }
}

/// The power task and the task that stores what Studio changes.
fn run(script: impl AsyncFnOnce()) {
    static TURN: Mutex<()> = Mutex::new(());
    let _turn = TURN.lock().unwrap_or_else(PoisonError::into_inner);
    REFUSED.store(false, Release);
    // As power.rs and slot.rs do it: a request is given up when it has been
    // refused for long enough, and then the supply is looked at.
    let power = async {
        let mut board = Board::default();
        let mut retry = Retry::default();
        let mut feed = FEED.get();
        let mut job: Option<(Request, Refusals)> = None;
        loop {
            let changed = FEED.replace(FEED.get()) != feed;
            feed = FEED.get();
            if job.is_none()
                && let Some(request) = REQUEST.try_take()
            {
                REQUESTS.set(REQUESTS.get() + 1);
                job = Some((request, Refusals::default()))
            }
            if retry.due(NOW.get(), REFUSED.load(Acquire), changed)
                && job.is_none()
                && retry.look(NOW.get(), allowed())
            {
                ALLOWED.signal(())
            }
            if let Some((request, refusals)) = &mut job {
                LAST_IO.set(Some(NOW.get()));
                let done = request.execute(&mut board);
                let done = done.or_else(|| refusals.refused(NOW.get()).then_some(false));
                // Slots after a refusal are 40 ms apart.
                pass(if done.is_some() { 1_000 } else { 40_000 });
                if let Some(ok) = done {
                    job = None;
                    Request::finish(ok)
                }
            } else {
                pass(1_000)
            }
            yield_now().await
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
fn with(config: &Config) -> Contents {
    let (config, bonds) = (config.clone(), Default::default());
    Contents { config, bonds }
}
async fn store(config: &Config) {
    let end = COUNT.get().0 + RECORD as u32 / 4;
    studio::change(&with(config));
    while COUNT.get().0 < end {
        yield_now().await
    }
    yield_now().await;
    assert!(saved().await == Some(with(config)))
}
async fn saved() -> Option<Contents> {
    open().await.saved.map(|s| s.contents)
}
/// The words of Studio's half that are not blank, by slot.
fn used() -> Vec<usize> {
    let words = |slot: usize| (MIDDLE + slot * SLOT..).step_by(4).take(SLOT / 4);
    (0..(LOG - MIDDLE) / SLOT)
        .filter(|&slot| words(slot).any(|at| read_word(at) != u32::MAX))
        .collect()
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
        assert!(found.saved.unwrap().contents == with(&config));
        // A single sector is what its storage erases as it goes round.
        assert!(Settings::rmk(true).erase(from, from + 4096).await.is_ok());
        // With nothing to keep, all of it goes, and nothing of Studio's.
        assert!(Settings::rmk(false).erase(from, to).await.is_ok());
        assert!(rmks().iter().all(|&w| w == u32::MAX));
        let found = open().await;
        assert_eq!(found.paired, Some(0));
        assert!(found.saved.unwrap().contents == with(&config));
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

fn numbered(n: u16) -> Contents {
    let mut config = Config::default();
    config.set_key(2, 7, n);
    with(&config)
}

/// The first start with the defaults, on either hand, leaves the flash alone.
#[test]
fn nothing_is_stored_before_something_changes() {
    for feed in [Feed::Cell(3000), Feed::Cell(2000), Feed::Usb] {
        FEED.set(feed);
        SEALED.set(false);
        run(async || {
            wait(300).await;
            assert_eq!(
                (REQUESTS.get(), LAST_IO.get(), COUNT.get()),
                (0, None, (0, 0))
            )
        })
    }
}

/// An empty flash, and a supply that allows nothing: USB without a sealed
/// calibration, or a cell that is too low.
#[test]
fn a_refused_save_stops_and_starts_again_when_the_supply_allows_it() {
    for (n, bad, good) in [
        (10, Feed::Usb, Feed::Cell(3000)),
        (20, Feed::Cell(2700), Feed::Cell(2715)),
        (30, Feed::Cell(2000), Feed::Usb),
    ] {
        FEED.set(bad);
        SEALED.set(good == Feed::Usb);
        REQUESTS.set(0);
        FLASH.with_borrow_mut(|f| f[SETTINGS / 4..LOG / 4].fill(u32::MAX));
        run(async || {
            let before = COUNT.get();
            // The only request ends after 2 s. Then nothing asks any more, so
            // it is not in the way of the optics or of sleep.
            let start = NOW.get();
            studio::change(&numbered(n));
            wait(4).await;
            assert_eq!(REQUESTS.get(), 1);
            let end = LAST_IO.get().unwrap();
            assert!(end.wrapping_sub(start) <= STORE_REFUSED_US + 100_000);
            wait(4_000).await;
            assert_eq!((REQUESTS.get(), LAST_IO.get()), (1, Some(end)));
            // A new change gets one attempt of its own.
            studio::change(&numbered(n + 1));
            wait(600).await;
            assert_eq!(REQUESTS.get(), 2);
            assert!(COUNT.get() == before && saved().await.is_none());
            // The supply recovers, and the latest settings are stored.
            FEED.set(good);
            wait(30).await;
            assert!(saved().await == Some(numbered(n + 1)), "{bad:?}");
            assert!(!REFUSED.load(Acquire));
            let requests = REQUESTS.get();
            wait(600).await;
            assert_eq!(REQUESTS.get(), requests)
        })
    }
}

/// The supply fails in the middle of an erase, when a part of the sector
/// already looks blank. What is written there may not last.
#[test]
fn a_sector_with_an_interrupted_erase_is_passed_over() {
    const PER_SECTOR: usize = SECTOR / SLOT;
    for pulses in [0, 1, ERASE_STEPS as u32 / 2, ERASE_STEPS as u32 - 2] {
        run(async || {
            FEED.set(Feed::Cell(3000));
            let first = used().last().map_or(0, |last| last + 1);
            // Fill the sector, so that the next record needs an erase.
            for slot in first..first.next_multiple_of(PER_SECTOR) {
                studio::change(&numbered(100 + slot as u16));
                wait(30).await
            }
            let old = saved().await;
            let torn = first.div_ceil(PER_SECTOR);
            let words = COUNT.get().0;
            SAG.set(Some(pulses));
            studio::change(&numbered(200 + pulses as u16));
            wait(60).await;
            assert_eq!((COUNT.get().0, saved().await), (words, old));
            assert!(SAG.get().is_none() && REFUSED.load(Acquire));
            // It goes on in the next sector, after an erase of that one.
            FEED.set(Feed::Cell(3000));
            wait(30).await;
            assert!(saved().await == Some(numbered(200 + pulses as u16)));
            let slots = used();
            assert_eq!(slots.last(), Some(&((torn + 1) * PER_SECTOR)));
            for slot in 1..PER_SECTOR {
                assert!(!slots.contains(&(torn * PER_SECTOR + slot)), "{slots:?}")
            }
            assert_eq!(COUNT.get().0, words + RECORD as u32 / 4)
        })
    }
}

/// A sector that does not get blank costs one erase, and a flash in which none
/// does costs one for each sector.
#[test]
fn a_worn_out_flash_ends_the_attempt_after_one_round() {
    run(async || {
        let last = |sector: usize| MIDDLE + sector * SECTOR + SECTOR - 4;
        STUCK.set(vec![last(0), last(1)]);
        studio::change(&numbered(1));
        wait(30).await;
        assert!(saved().await == Some(numbered(1)));
        assert_eq!(COUNT.get(), (RECORD as u32 / 4, 3));
        // The other three slots of the good sector, and then nothing more.
        STUCK.set((0..8).filter(|&s| s != 2).map(last).collect());
        for n in 2..5 {
            studio::change(&numbered(n));
            wait(30).await;
            assert!(saved().await == Some(numbered(n)))
        }
        for n in 5..8 {
            let (words, erased) = COUNT.get();
            studio::change(&numbered(n));
            wait(600).await;
            assert_eq!(COUNT.get(), (words, erased + 7));
            assert!(saved().await == Some(numbered(4)));
            // That is no matter of the supply, so there is nothing to wait for.
            assert!(!REFUSED.load(Acquire))
        }
    })
}
