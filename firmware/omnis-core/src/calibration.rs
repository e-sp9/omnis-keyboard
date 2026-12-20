//! A sealed, side-specific one-point calibration record. Gain is in ppm.
use crate::power::{Channel, SENSOR_REFERENCE_MV};
pub const CHANNELS: [Channel; 4] = [
    Channel::System,
    Channel::Usb,
    Channel::Battery,
    Channel::Sensor,
];
pub const WORDS: usize = 11;
const SEAL: u32 = 0x4144_4302;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gains([u32; 4]);
impl Gains {
    pub fn derive(right: bool, nominal: [u32; 4], reference: [u32; 4]) -> Option<Self> {
        let mut gains = [1_000_000; 4];
        let sensor = u32::from(SENSOR_REFERENCE_MV.0)..=u32::from(SENSOR_REFERENCE_MV.1);
        for (i, range) in [(2700..=3400), (4500..=5250), (1000..=1650), sensor]
            .into_iter()
            .enumerate()
        {
            if !right && i == 3 {
                break;
            }
            let m = nominal[i];
            let r = reference[i];
            if !range.contains(&r) || !(500..=6000).contains(&m) {
                return None;
            }
            gains[i] = ((u64::from(r) * 1_000_000 + u64::from(m / 2)) / u64::from(m)) as u32;
            if !(940_000..=1_060_000).contains(&gains[i]) {
                return None;
            }
        }
        Some(Self(gains))
    }
    /// The stored gain for one channel, in ppm. `Reading::convert` applies
    /// it to the code in the same step as the nominal scale.
    pub fn ppm(self, c: Channel) -> u32 {
        self.0[match c {
            Channel::System => 0,
            Channel::Usb => 1,
            Channel::Battery => 2,
            Channel::Sensor => 3,
        }]
    }
    pub fn encode(self, right: bool) -> [u32; WORDS] {
        let mut w = [0; WORDS];
        w[0] = u32::from(right);
        w[1] = !w[0];
        for (i, g) in self.0.into_iter().enumerate() {
            w[2 + i * 2] = g;
            w[3 + i * 2] = !g
        }
        w[10] = SEAL;
        w
    }
    pub fn decode(right: bool, w: [u32; WORDS]) -> Option<Self> {
        let g = Self([w[2], w[4], w[6], w[8]]);
        (g.encode(right) == w && g.0.iter().all(|v| (940_000..=1_060_000).contains(v))).then_some(g)
    }
}
pub fn recalibrate(previous: i32, temperature: i32) -> bool {
    previous.abs_diff(temperature) >= 40
}
