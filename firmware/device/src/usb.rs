//! Studio over the cable: an HID interface for each channel, like the one that
//! RMK would have for Vial. They come after those of RMK, so the keyboard
//! stays the first, and draw nothing from the bus of their own.
use crate::{
    board::scanning_paused,
    studio::{self, Link, Way},
};
use embassy_futures::join::join;
use embassy_time::{Duration, with_timeout};
use embassy_usb::{
    Builder,
    class::hid::{Config, HidBootProtocol, HidReaderWriter, HidSubclass, ReadError, State},
    driver::Driver,
};
use omnis_core::{
    gatt::report_map,
    studio::{Channel, REPORT, Report},
};
use static_cell::StaticCell;

pub struct Interface<D: Driver<'static>> {
    hid: HidReaderWriter<'static, D, REPORT, REPORT>,
    channel: Channel,
}
impl<D: Driver<'static>> Interface<D> {
    /// Vial and Omnis, in this order.
    pub fn both(builder: &mut Builder<'static, D>) -> [Self; 2] {
        static STATES: StaticCell<[State; 2]> = StaticCell::new();
        static MAPS: [[u8; 25]; 2] = [report_map(Channel::Vial), report_map(Channel::Omnis)];
        let states = STATES.init([const { State::new() }; 2]).each_mut();
        let mut maps = [Channel::Vial, Channel::Omnis].into_iter().zip(&MAPS);
        states.map(|state| {
            let (channel, report_descriptor) = maps.next().unwrap();
            let config = Config {
                report_descriptor,
                request_handler: None,
                poll_ms: 1,
                max_packet_size: REPORT as u16,
                hid_subclass: HidSubclass::No,
                hid_boot_protocol: HidBootProtocol::None,
            };
            let hid = HidReaderWriter::new(builder, state, config);
            Self { hid, channel }
        })
    }
    pub async fn run(self) -> ! {
        let way = Way::Usb(self.channel);
        let (mut reader, mut writer) = self.hid.split();
        let questions = async {
            loop {
                reader.ready().await;
                let mut report = [0; REPORT];
                loop {
                    match reader.read(&mut report).await {
                        Ok(REPORT) => studio::ask(way, report).await,
                        Err(ReadError::Disabled) => break,
                        // No report of Studio.
                        _ => (),
                    }
                }
                studio::gone(Link::Usb)
            }
        };
        let answers = async {
            loop {
                let write = async |report: &Report| {
                    // Nobody reads while the bus is asleep, and nothing here
                    // may wake it. Nobody may be reading otherwise, either.
                    if scanning_paused() {
                        return false;
                    }
                    let written = with_timeout(Duration::from_secs(1), writer.write(report));
                    matches!(written.await, Ok(Ok(())))
                };
                studio::to_usb(self.channel, write).await
            }
        };
        join(questions, answers).await.0
    }
}
