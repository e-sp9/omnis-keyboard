//! The temperature sensor, which always reads 24 °C at once.
use crate::board::BENCH;

#[derive(Clone, Copy)]
pub struct Temp;
pub const TEMP: Temp = Temp;
#[derive(Clone, Copy)]
pub struct Register(u32);
impl Register {
    pub fn read(self) -> u32 {
        self.0
    }
    pub fn write_value(self, _v: u32) {
        BENCH.with(|b| b.die.set(true))
    }
}
impl Temp {
    pub fn events_datardy(self) -> Register {
        Register(1)
    }
    pub fn tasks_start(self) -> Register {
        Register(0)
    }
    pub fn tasks_stop(self) -> Register {
        Register(0)
    }
    pub fn temp(self) -> Register {
        Register(96)
    }
}
