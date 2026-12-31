//! The settings partition has two halves: one for RMK, which keeps its
//! pairings there, and one for the settings of Studio. Neither can reach
//! outside of its own. There is one outstanding request at a time from both
//! together. The power task schedules every word and erase pulse.
use crate::{
    board::{Board, LOG, SETTINGS, read_word},
    studio,
};
use core::sync::atomic::{AtomicBool, Ordering::*};
use embassy_futures::select::select;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex, signal::Signal};
use embedded_storage_async::nor_flash::{
    ErrorType, NorFlash, NorFlashError, NorFlashErrorKind, ReadNorFlash,
};
use omnis_core::{
    journal::{ERASE_STEPS, Flash},
    store::{PAIRINGS, Place, RECORD, SECTOR, SECTORS, Saved, Store},
};
use sequential_storage::{
    cache::Cache,
    map::{Key, MapConfig, MapStorage, SerializationError},
};

/// Where the half of Studio starts.
const OURS: usize = LOG - SECTORS * SECTOR;
/// Sectors in the half of RMK.
pub const RMKS: u8 = ((OURS - SETTINGS) / SECTOR) as u8;
const _: () = assert!(SETTINGS == 0xee000 && OURS == 0xf6000 && LOG == 0xfe000 && RMKS == 8);

/// Why something has not been done.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    OutOfBounds,
    NotAligned,
    /// The supply does not allow it, so whatever comes next would wait for
    /// the same in vain.
    Refused,
    /// The flash has not taken it.
    Failed,
}
impl NorFlashError for Error {
    fn kind(&self) -> NorFlashErrorKind {
        match self {
            Self::OutOfBounds => NorFlashErrorKind::OutOfBounds,
            Self::NotAligned => NorFlashErrorKind::NotAligned,
            Self::Refused | Self::Failed => NorFlashErrorKind::Other,
        }
    }
}

/// One of the halves.
pub struct Settings {
    start: usize,
    end: usize,
    /// Refuse to erase all of it at once.
    keep: bool,
}
impl Settings {
    /// RMK starts over whenever it has been built anew, and does not mind if
    /// it finds its old entries. With `keep` they stay.
    pub fn rmk(keep: bool) -> Self {
        let (start, end) = (SETTINGS, OURS);
        Self { start, end, keep }
    }
    fn studio() -> Self {
        let (start, end) = (OURS, LOG);
        let keep = true;
        Self { start, end, keep }
    }
    fn bounds(&self, offset: u32, len: usize, align: usize) -> Result<usize, Error> {
        let addr = offset as usize;
        if addr < self.start || addr.saturating_add(len) > self.end {
            return Err(Error::OutOfBounds);
        }
        if !addr.is_multiple_of(align) || !len.is_multiple_of(align) {
            return Err(Error::NotAligned);
        }
        Ok(addr)
    }
}

fn word(at: usize) -> u32 {
    read_word(OURS + at)
}
/// What is in the flash when the keyboard starts.
pub struct Found {
    pub store: Store,
    pub saved: Option<Saved>,
    /// The Bluetooth destinations with a pairing, by bits. None: what RMK has
    /// there is from another version, or it is damaged. So RMK may erase it.
    pub paired: Option<u8>,
}
pub async fn open() -> Found {
    let (store, saved) = Store::open(word);
    let paired = match &saved {
        Some(saved) if saved.pairings == PAIRINGS => pairings().await,
        _ => None,
    };
    Found {
        store,
        saved,
        paired,
    }
}
/// A key of RMK: its number, and for some that of the entry.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Entry(u8, Option<u8>);
/// The address of the other hand, and a pairing.
const PEER: u8 = 4;
const BOND: u8 = 6;
impl Key for Entry {
    fn serialize_into(&self, _: &mut [u8]) -> Result<usize, SerializationError> {
        // Nothing is written as one of these.
        Err(SerializationError::InvalidData)
    }
    fn deserialize_from(buffer: &[u8]) -> Result<(Self, usize), SerializationError> {
        match *buffer {
            [kind @ (PEER | BOND), number, ..] => Ok((Self(kind, Some(number)), 2)),
            [kind @ 0..=BOND, ..] => Ok((Self(kind, None), 1)),
            _ => Err(SerializationError::InvalidFormat),
        }
    }
}
async fn pairings() -> Option<u8> {
    let config = const { MapConfig::new(SETTINGS as u32..OURS as u32) };
    let cache = Cache::new_uncached();
    let mut map = MapStorage::<Entry, _, _>::new(Settings::rmk(true), config, cache);
    let mut buffer = [0; 256];
    let mut entries = map.fetch_all_items(&mut buffer).await.ok()?;
    let mut paired = 0;
    // The oldest first. A pairing is the kind of entry, then the number of
    // the destination and whether it has been forgotten.
    while let Some((key, value)) = entries.next::<&[u8]>(&mut buffer).await.ok()? {
        if let (Entry(BOND, Some(i @ 0..8)), &[5, _, forgotten, ..]) = (key, value) {
            paired = paired & !(1 << i) | u8::from(forgotten == 0) << i
        }
    }
    Some(paired)
}
/// The latest settings of Studio are not stored, for the supply has not
/// allowed it. Nothing asks for the flash until there are newer ones, or
/// until the power task says that it would be allowed now.
pub static REFUSED: AtomicBool = AtomicBool::new(false);
pub static ALLOWED: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// Store the settings of Studio after every change.
pub async fn keep(mut store: Store) -> ! {
    let mut flash = Settings::studio();
    loop {
        select(studio::unsaved(), ALLOWED.wait()).await;
        REFUSED.store(false, Release);
        let refused = save(&mut store, &mut flash).await == Err(Error::Refused);
        ALLOWED.reset();
        REFUSED.store(refused, Release)
    }
}
/// One attempt. It ends with the first refusal, and after one time round.
async fn save(store: &mut Store, flash: &mut Settings) -> Result<(), Error> {
    let Some(record) = store.record(&studio::contents(), word) else {
        return Ok(());
    };
    while let Some(place) = store.place(word) {
        let done = put(store, flash, place, &record).await;
        if matches!(done, Ok(()) | Err(Error::Refused)) {
            return done;
        }
    }
    Err(Error::Failed)
}
async fn put(
    store: &mut Store,
    flash: &mut Settings,
    place: Place,
    record: &[u8; RECORD],
) -> Result<(), Error> {
    let at = (OURS + place.at) as u32;
    if place.erase {
        flash.erase(at, at + SECTOR as u32).await?;
        store.erased(place)
    }
    flash.write(at, record).await?;
    if store.check(place.at, record, word) {
        Ok(())
    } else {
        Err(Error::Failed)
    }
}

pub enum Request {
    Word(usize, u32),
    Erase(usize),
}
pub static REQUEST: Signal<CriticalSectionRawMutex, Request> = Signal::new();
static DONE: Signal<CriticalSectionRawMutex, bool> = Signal::new();
/// The flash has not taken a word. Else what is not done has been refused.
static FAILED: AtomicBool = AtomicBool::new(false);
/// Who has the only request.
static TURN: Mutex<CriticalSectionRawMutex, ()> = Mutex::new(());
impl Request {
    async fn submit(self) -> Result<(), Error> {
        let _turn = TURN.lock().await;
        REQUEST.signal(self);
        match (DONE.wait().await, FAILED.swap(false, AcqRel)) {
            (true, _) => Ok(()),
            (false, true) => Err(Error::Failed),
            (false, false) => Err(Error::Refused),
        }
    }
    pub fn execute(&self, board: &mut Board) -> Option<bool> {
        if !board.permit(matches!(self, Self::Erase(_))) {
            return None;
        }
        match *self {
            Self::Word(addr, value) => {
                let before = read_word(addr);
                let blank = before & value == value;
                if blank && board.program_at(addr, value) {
                    Some(true)
                } else if blank && read_word(addr) == before {
                    None // Refused at the final voltage/deadline check.
                } else {
                    FAILED.store(true, Release);
                    Some(false)
                }
            }
            Self::Erase(addr) => board.partial(addr).then_some(true),
        }
    }
    pub fn finish(ok: bool) {
        DONE.signal(ok)
    }
}
impl ErrorType for Settings {
    type Error = Error;
}
impl ReadNorFlash for Settings {
    const READ_SIZE: usize = 1;
    fn capacity(&self) -> usize {
        self.end
    }
    async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Error> {
        let base = self.bounds(offset, bytes.len(), 1)?;
        for (i, b) in bytes.iter_mut().enumerate() {
            let addr = base + i;
            *b = read_word(addr & !3).to_le_bytes()[addr % 4]
        }
        Ok(())
    }
}
impl NorFlash for Settings {
    const ERASE_SIZE: usize = 4096;
    const WRITE_SIZE: usize = 4;
    async fn write(&mut self, offset: u32, b: &[u8]) -> Result<(), Error> {
        let base = self.bounds(offset, b.len(), 4)?;
        for (i, word) in b.as_chunks::<4>().0.iter().enumerate() {
            Request::Word(base + 4 * i, u32::from_le_bytes(*word))
                .submit()
                .await?
        }
        Ok(())
    }
    async fn erase(&mut self, from: u32, to: u32) -> Result<(), Error> {
        let len = to.checked_sub(from).ok_or(Error::OutOfBounds)? as usize;
        let base = self.bounds(from, len, 4096)?;
        if self.keep && len == self.end - self.start {
            return Err(Error::Failed);
        }
        for addr in (base..to as usize).step_by(4096) {
            for _ in 0..ERASE_STEPS {
                Request::Erase(addr).submit().await?
            }
            if (addr..addr + 4096)
                .step_by(4)
                .any(|p| read_word(p) != u32::MAX)
            {
                return Err(Error::Failed);
            }
        }
        Ok(())
    }
}
