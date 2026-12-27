//! The one register that `keys.rs` reads by itself, for a chord of the right
//! hand. USB power is never there.
pub struct Power;
pub const POWER: Power = Power;
impl Power {
    pub fn usbregstatus(&self) -> Self {
        Self
    }
    pub fn read(&self) -> Self {
        Self
    }
    pub fn vbusdetect(&self) -> bool {
        false
    }
}
