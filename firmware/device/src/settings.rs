//! RMK sees only a bounded partition. Exactly one outstanding request from
//! the storage driver. The power task schedules every word and erase pulse.
use crate::board::{Board, LOG, SETTINGS, read_word};
use embassy_sync::{blocking_mutex::raw::ThreadModeRawMutex, signal::Signal};
use embedded_storage_async::nor_flash::{
    ErrorType, NorFlash, NorFlashErrorKind as Error, ReadNorFlash,
};
use omnis_core::journal::{ERASE_STEPS, Flash};

pub struct Settings;
pub enum Request {
    Word(usize, u32),
    Erase(usize),
}
pub static REQUEST: Signal<ThreadModeRawMutex, Request> = Signal::new();
static DONE: Signal<ThreadModeRawMutex, bool> = Signal::new();
impl Request {
    async fn submit(self) -> Result<(), Error> {
        REQUEST.signal(self);
        if DONE.wait().await {
            Ok(())
        } else {
            Err(Error::Other)
        }
    }
    pub fn execute(&self, board: &mut Board) -> bool {
        if !board.permit(matches!(self, Self::Erase(_))) {
            return false;
        }
        DONE.signal(match *self {
            Self::Word(addr, value) => board.program_at(addr, value),
            Self::Erase(addr) => board.partial(addr),
        });
        true
    }
}
fn bounds(offset: u32, len: usize, align: usize) -> Result<usize, Error> {
    let addr = offset as usize;
    if addr < SETTINGS || addr.saturating_add(len) > LOG {
        return Err(Error::OutOfBounds);
    }
    if !addr.is_multiple_of(align) || !len.is_multiple_of(align) {
        return Err(Error::NotAligned);
    }
    Ok(addr)
}
impl ErrorType for Settings {
    type Error = Error;
}
impl ReadNorFlash for Settings {
    const READ_SIZE: usize = 1;
    fn capacity(&self) -> usize {
        LOG
    }
    async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Error> {
        let base = bounds(offset, bytes.len(), 1)?;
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
        let base = bounds(offset, b.len(), 4)?;
        for (i, word) in b.as_chunks::<4>().0.iter().enumerate() {
            Request::Word(base + 4 * i, u32::from_le_bytes(*word))
                .submit()
                .await?
        }
        Ok(())
    }
    async fn erase(&mut self, from: u32, to: u32) -> Result<(), Error> {
        let base = bounds(
            from,
            to.checked_sub(from).ok_or(Error::OutOfBounds)? as usize,
            4096,
        )?;
        for addr in (base..to as usize).step_by(4096) {
            for _ in 0..ERASE_STEPS {
                Request::Erase(addr).submit().await?
            }
            if (addr..addr + 4096)
                .step_by(4)
                .any(|p| read_word(p) != u32::MAX)
            {
                return Err(Error::Other);
            }
        }
        Ok(())
    }
}
