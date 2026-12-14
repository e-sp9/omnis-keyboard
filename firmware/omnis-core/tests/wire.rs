use omnis_core::sensor::{self, Clock, Wire};

#[derive(Default)]
struct Trace {
    time: u32,
    active: bool,
    rx: bool,
    value: bool,
    address: u16,
    edges: u8,
    change: u32,
    turnaround: u32,
}
impl Clock for Trace {
    fn now(&self) -> u32 {
        self.time
    }
    fn delay(&mut self, us: u32) {
        self.time += us
    }
}
impl Wire for Trace {
    fn select(&mut self, active: bool) {
        assert_ne!(self.active, active);
        if active {
            assert!(!self.rx)
        } else {
            assert_eq!(self.edges, 16);
            if !self.rx {
                assert!(self.time - self.change >= 10)
            }
        }
        self.active = active;
    }
    fn clock(&mut self, high: bool) {
        assert!(self.active);
        assert!(self.time > self.change);
        self.change = self.time;
        if high {
            self.edges += 1;
            if !self.rx {
                self.address = self.address << 1 | u16::from(self.value)
            }
        }
    }
    fn output(&mut self, bit: bool) {
        assert!(self.active && !self.rx);
        self.value = bit
    }
    fn input(&self) -> bool {
        assert!(self.active && self.rx && self.time - self.turnaround >= 4);
        0x3e & (1 << (16 - self.edges)) != 0
    }
    fn receive(&mut self, rx: bool) {
        assert_eq!(rx, self.active);
        assert_ne!(rx, self.rx);
        if rx {
            assert_eq!(self.edges, 8);
            self.turnaround = self.time
        }
        self.rx = rx;
    }
}
#[test]
fn msb_first_address_turnaround_and_idle() {
    let mut read = Trace::default();
    assert_eq!(sensor::read(&mut read, 0xbf), 0x3e);
    assert_eq!(read.address, 0x3f);
    assert!(!read.active && !read.rx);
    let mut write = Trace::default();
    sensor::write(&mut write, 0x41, 0xba);
    assert_eq!(write.address, 0xc1ba);
    assert!(!write.active && !write.rx);
}
