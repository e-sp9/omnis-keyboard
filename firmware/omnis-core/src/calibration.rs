//! A sealed, side-specific one-point calibration record. Gain is in ppm, the
//! die temperature of the optical capture in 0.25 °C.
use crate::power::{Channel, SENSOR_REFERENCE_MV};
pub const CHANNELS: [Channel; 4] = [
    Channel::System,
    Channel::Usb,
    Channel::Battery,
    Channel::Sensor,
];
pub const WORDS: usize = 13;
/// Records without a temperature had another seal. They no longer decode, so
/// such a half counts as uncalibrated.
const SEAL: u32 = 0x4144_4303;

/// Die temperatures at which the optical gain may be captured, inclusive:
/// 15 to 30 °C.
pub const CAPTURE_TEMP: (i32, i32) = (15 * 4, 30 * 4);
/// The sensor's own error, ±5 °C in each of the two readings compared.
pub const TEMP_ERROR: i32 = 2 * 5 * 4;
/// The error model behind `SENSOR_MV` covers this much from the calibration
/// to the use: 25 K.
pub const MODEL_SPAN: i32 = 25 * 4;
/// Running optics stop when the reading has moved further than this from the
/// one of the calibration: 15 K, so that the true change stays inside the
/// model even with both readings off in opposite directions.
pub const RUN_SPAN: i32 = MODEL_SPAN - TEMP_ERROR;
/// A start asks for 2 K more room, so that the optics do not stop and start
/// over and over at the limit.
pub const START_SPAN: i32 = RUN_SPAN - 2 * 4;
// Within the capture range a sealed record is never too far away, so a new
// capture needs no other check.
const _: () = assert!(CAPTURE_TEMP.1 - CAPTURE_TEMP.0 <= RUN_SPAN && START_SPAN > 0);
pub fn capture_temperature(t: i32) -> bool {
    (CAPTURE_TEMP.0..=CAPTURE_TEMP.1).contains(&t)
}
/// The stored gain still describes the converter and its divider.
pub fn holds(calibrated_at: i32, now: i32, span: i32) -> bool {
    now.abs_diff(calibrated_at) <= span.unsigned_abs()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gains {
    ppm: [u32; 4],
    /// Zero on the left, which has no optics.
    temperature: i32,
}
impl Gains {
    /// `temperature`: the die when the optical rail was captured. The left
    /// ignores it.
    pub fn derive(
        right: bool,
        nominal: [u32; 4],
        reference: [u32; 4],
        temperature: i32,
    ) -> Option<Self> {
        if right && !capture_temperature(temperature) {
            return None;
        }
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
        Some(Self {
            ppm: gains,
            temperature: if right { temperature } else { 0 },
        })
    }
    /// The stored gain for one channel, in ppm. `Reading::convert` applies
    /// it to the code in the same step as the nominal scale.
    pub fn ppm(self, c: Channel) -> u32 {
        self.ppm[match c {
            Channel::System => 0,
            Channel::Usb => 1,
            Channel::Battery => 2,
            Channel::Sensor => 3,
        }]
    }
    pub fn temperature(self) -> i32 {
        self.temperature
    }
    pub fn encode(self, right: bool) -> [u32; WORDS] {
        let mut w = [0; WORDS];
        w[0] = u32::from(right);
        w[1] = !w[0];
        for (i, g) in self.ppm.into_iter().enumerate() {
            w[2 + i * 2] = g;
            w[3 + i * 2] = !g
        }
        w[10] = self.temperature as u32;
        w[11] = !w[10];
        w[12] = SEAL;
        w
    }
    pub fn decode(right: bool, w: [u32; WORDS]) -> Option<Self> {
        let g = Self {
            ppm: [w[2], w[4], w[6], w[8]],
            temperature: w[10] as i32,
        };
        (g.encode(right) == w
            && g.ppm.iter().all(|v| (940_000..=1_060_000).contains(v))
            && if right {
                capture_temperature(g.temperature)
            } else {
                g.temperature == 0
            })
        .then_some(g)
    }
}
/// The SAADC offset is calibrated again after 10 K.
pub fn recalibrate(previous: i32, temperature: i32) -> bool {
    previous.abs_diff(temperature) >= 40
}
