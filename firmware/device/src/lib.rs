#![no_std]
mod bench;
mod board;
mod keys;
mod light;
mod power;
mod radio;
mod settings;
mod slot;
mod studio;
mod usb;
use embassy_nrf::interrupt::{self, InterruptExt};

use bt_hci::controller::ControllerCmdSync;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::{join, join3, join4};
use embassy_nrf::usb::vbus_detect::SoftwareVbusDetect;
use embassy_nrf::{
    self as nrf, bind_interrupts,
    peripherals::{RNG, USBD},
    rng,
};
use nrf_mpsl::{self as mpsl, MultiprotocolServiceLayer};
use nrf_sdc as sdc;
use omnis_core::gatt::OURS;
use rmk::{config::*, core_traits::Runnable, split::PeripheralMatrixConfig};
use static_cell::StaticCell;

bind_interrupts!(struct Irqs {
    EGU1_SWI1 => SafetyIrq;
    GPIOTE => board::MotionIrq;
    TIMER2 => board::DeadlineIrq;
    TIMER3 => light::EdgeIrq;
    RTC2 => light::CutoffIrq;
    USBD => power::UsbIrq, nrf::usb::InterruptHandler<USBD>;
    RNG => rng::InterruptHandler<RNG>;
    EGU0_SWI0 => mpsl::LowPrioInterruptHandler;
    CLOCK_POWER => mpsl::ClockInterruptHandler;
    RADIO => mpsl::HighPrioInterruptHandler;
    TIMER0 => mpsl::HighPrioInterruptHandler;
    RTC0 => mpsl::HighPrioInterruptHandler;
});

static SAFETY: embassy_executor::InterruptExecutor = embassy_executor::InterruptExecutor::new();
struct SafetyIrq;
impl interrupt::typelevel::Handler<interrupt::typelevel::EGU1_SWI1> for SafetyIrq {
    unsafe fn on_interrupt() {
        // EGU1_SWI1 is bound exclusively to this executor at startup.
        unsafe { SAFETY.on_interrupt() }
    }
}

#[cortex_m_rt::exception]
unsafe fn HardFault(_: &cortex_m_rt::ExceptionFrame) -> ! {
    board::emergency();
    light::kill();
    cortex_m::peripheral::SCB::sys_reset()
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    board::emergency();
    light::kill();
    cortex_m::peripheral::SCB::sys_reset()
}
#[embassy_executor::task]
async fn radio(m: &'static MultiprotocolServiceLayer<'static>) -> ! {
    m.run().await
}

fn addr() -> [u8; 6] {
    let f = nrf::pac::FICR;
    let factory = nrf::pac::UICR;
    let stored = (u64::from(factory.customer(0).read())
        | (u64::from(factory.customer(1).read()) << 32))
        & 0xffff_ffff_ffff;
    let addr = if stored == 0 || stored == 0xffff_ffff_ffff {
        u64::from(f.deviceaddr(0).read()) | (u64::from(f.deviceaddr(1).read()) << 32)
    } else {
        stored
    };
    (addr | 0xc000_0000_0000).to_le_bytes()[..6]
        .try_into()
        .unwrap()
}
/// So that Studio knows this keyboard again, by cable or Bluetooth.
fn id() -> [u8; 8] {
    let f = nrf::pac::FICR;
    omnis_core::studio::id([f.deviceid(0).read(), f.deviceid(1).read()])
}
impl radio::Raw for sdc::SoftdeviceController<'_> {
    async fn get(&self, buffer: &mut [u8]) -> Result<bt_hci::PacketKind, Self::Error> {
        self.hci_get(buffer).await
    }
    fn put(&self, packet: &[u8]) -> Result<(), Self::Error> {
        self.hci_data_put(packet)
    }
    async fn attend(&self, link: bt_hci::param::ConnHandle, on: bool) {
        use sdc::vendor::{NordicPeripheralLatencyModeSet, NordicPeripheralLatencyModeSetParams};
        // 1: every interval, 0: as agreed with the host.
        let mode = on.into();
        let params = NordicPeripheralLatencyModeSetParams { handle: link, mode };
        let _ = self
            .exec(&NordicPeripheralLatencyModeSet::new(params))
            .await;
    }
}
const _: () = assert!(sdc::raw::HCI_MSG_BUFFER_MAX_SIZE as usize <= radio::BUFFER);

/// The board has no 32.768 kHz crystal: the low-frequency clock is the
/// chip's RC oscillator in both images. VDD and VDDH are tied together, so
/// only regulator stage 1 works, and its DC/DC converter has its inductor on
/// the module. Stage 0 (`dcdc.reg0`) is for a supply on VDDH alone and
/// stays off.
fn chip(bench: bool) -> nrf::Peripherals {
    let mut config = nrf::config::Config::default();
    config.lfclk_source = nrf::config::LfclkSource::InternalRC;
    config.dcdc.reg0 = false;
    config.dcdc.reg1 = true;
    if bench {
        config.hfclk_source = nrf::config::HfclkSource::ExternalXtal;
    }
    nrf::init(config)
}
pub async fn bringup<const RIGHT: bool>() {
    let p = chip(true);
    let board = board::Board::new(
        RIGHT,
        true,
        p.SAADC,
        p.NVMC,
        p.TIMER2,
        (p.PPI_CH0, p.PPI_CH3),
    );
    let cuts = (p.PPI_CH1, p.PPI_CH2);
    let (lamp, ..) = light::Lamp::new(&board, p.PWM0, p.RTC2, p.TIMER3, cuts);
    bench::run(board, RIGHT, board::watchdog(p.WDT), lamp).await
}

/// What both hands hand over to RMK.
pub struct Parts<'a> {
    controller: sdc::SoftdeviceController<'a>,
    usb: nrf::Peri<'static, USBD>,
    vbus: &'static SoftwareVbusDetect,
    flash: settings::Settings,
}
fn partition() -> StorageConfig {
    StorageConfig {
        start_addr: board::SETTINGS,
        num_sectors: settings::RMKS,
        ..Default::default()
    }
}
/// One of the hands. A future of both would have the code of both in each
/// image.
pub struct Hand<const RIGHT: bool>;
#[expect(async_fn_in_trait)]
pub trait Services {
    /// `keep` has to run besides, once RMK has seen to its storage.
    async fn services(parts: Parts<'_>, keep: impl Future);
}
impl Services for Hand<true> {
    async fn services(parts: Parts<'_>, keep: impl Future) {
        let mut storage = rmk::storage::new_storage_without_keymap(parts.flash, partition()).await;
        let link = rmk::split::peripheral::run_rmk_split_peripheral(0, parts.controller, addr());
        join4(storage.run(), link, studio::follow(), keep).await;
    }
}
impl Services for Hand<false> {
    async fn services(parts: Parts<'_>, keep: impl Future) {
        let device_config = DeviceConfig {
            manufacturer: "Omnis",
            product_name: "Omnis 40",
            ..Default::default()
        };
        let mut actions = keys::actions();
        let mut behavior = BehaviorConfig::default();
        let positions = PositionalConfig::default();
        let (map, mut storage) = rmk::initialize_keymap_and_storage(
            &mut actions,
            parts.flash,
            &partition(),
            &mut behavior,
            &positions,
        )
        .await;
        let config = RmkConfig {
            device_config,
            storage_config: partition(),
            ble_battery_config: BleBatteryConfig::default(),
        };
        let driver = nrf::usb::Driver::new(parts.usb, Irqs, parts.vbus);
        let mut usb = rmk::usb::UsbTransport::builder(driver, device_config);
        let [vial, omnis] = usb::Interface::both(usb.usb_builder());
        let mut usb = usb.build();
        let mut ble = rmk::ble::BleTransport::new(
            radio::Radio::new(parts.controller),
            addr(),
            config,
            [PeripheralMatrixConfig {
                rows: 4,
                cols: 5,
                row_offset: 0,
                col_offset: 0,
            }],
        );
        join3(
            keys::central(&map),
            join(vial.run(), omnis.run()),
            join4(usb.run(), ble.run(), storage.run(), keep),
        )
        .await;
    }
}

pub async fn run<const RIGHT: bool>(spawner: Spawner)
where
    Hand<RIGHT>: Services,
{
    let p = chip(false);
    let mut board = board::Board::new(
        RIGHT,
        false,
        p.SAADC,
        p.NVMC,
        p.TIMER2,
        (p.PPI_CH0, p.PPI_CH3),
    );
    // The lamp pins are driven low before the first path to System OFF.
    let cuts = (p.PPI_CH1, p.PPI_CH2);
    let (lamp, reset, lit) = light::Lamp::new(&board, p.PWM0, p.RTC2, p.TIMER3, cuts);
    let powered = || nrf::pac::POWER.usbregstatus().read().vbusdetect();
    let mut cell = None;
    if !powered() {
        let rest = board.measure_cell(omnis_core::light::Measurement::Rest);
        // M_rest authorizes boot only. Even the greeting runs after radio
        // startup. A supply edge during it leaves no reading.
        cell = cortex_m::interrupt::free(|_| {
            use omnis_core::supervisor::Port;
            let s = board.supply();
            rest.filter(|r| !s.usb && s.usable() && r.supply_gen == light::generation())
                .and_then(|r| r.mv)
                .map(omnis_core::power::Reading::floor)
        });
        if cell.is_none_or(|mv| mv < omnis_core::power::FAINT_MV) && !powered() {
            board::system_off(RIGHT)
        }
    }
    let boot = omnis_core::light::Boot {
        reset,
        lit,
        usb: powered(),
        mv: cell,
    };
    // MPSL calibrates the RC oscillator against the crystal of the radio:
    // it looks every 4 s, and calibrates when the temperature has moved, or
    // at every second look otherwise. That keeps it within 500 ppm, which
    // both hands and the host then allow for in their receive windows.
    let clock = mpsl::raw::mpsl_clock_lfclk_cfg_t {
        source: mpsl::raw::MPSL_CLOCK_LF_SRC_RC as u8,
        rc_ctiv: mpsl::raw::MPSL_RECOMMENDED_RC_CTIV as u8,
        rc_temp_ctiv: mpsl::raw::MPSL_RECOMMENDED_RC_TEMP_CTIV as u8,
        accuracy_ppm: mpsl::raw::MPSL_WORST_CLOCK_ACCURACY_PPM as u16,
        skip_wait_lfclk_started: false,
    };
    static MPSL: StaticCell<MultiprotocolServiceLayer<'static>> = StaticCell::new();
    let peripherals =
        mpsl::Peripherals::new(p.RTC0, p.TIMER0, p.TEMP, p.PPI_CH19, p.PPI_CH30, p.PPI_CH31);
    static MEMORY: StaticCell<mpsl::SessionMem<1>> = StaticCell::new();
    let m = MPSL.init(
        MultiprotocolServiceLayer::with_timeslots(
            peripherals,
            Irqs,
            clock,
            MEMORY.init(mpsl::SessionMem::new()),
        )
        .unwrap(),
    );
    spawner.spawn(radio(m).unwrap());
    spawner.spawn(slot::scheduler().unwrap());
    spawner.spawn(power::bridge(m, RIGHT).unwrap());
    spawner.spawn(power::thermometer(m, RIGHT).unwrap());
    // On by default. Without the feature both pins stay low.
    #[cfg(feature = "status-light-qualified")]
    spawner.spawn(light::run(RIGHT, lamp, boot).unwrap());
    #[cfg(not(feature = "status-light-qualified"))]
    light::disabled(lamp, boot);
    let mut rng = rng::Rng::new(p.RNG, Irqs);
    let resources = sdc::Peripherals::new(
        p.PPI_CH17, p.PPI_CH18, p.PPI_CH20, p.PPI_CH21, p.PPI_CH22, p.PPI_CH23, p.PPI_CH24,
        p.PPI_CH25, p.PPI_CH26, p.PPI_CH27, p.PPI_CH28, p.PPI_CH29,
    );
    let mut mem = sdc::Mem::<10240>::new();
    // The controller takes its default output only between sdc_init and
    // sdc_enable, so set it first. It covers every role: RMK asks for
    // +8 dBm, but trouble-host's legacy advertising has no HCI field for
    // it, no Write Tx Power Level command is sent, and without LE Power
    // Control no peer can ask for more. An error resets before any TX.
    let builder = sdc::Builder::new()
        .unwrap()
        .default_tx_power(omnis_core::power::TX_POWER_DBM)
        .unwrap()
        .support_adv()
        .support_peripheral()
        .support_dle_peripheral()
        .support_phy_update_peripheral()
        .support_le_2m_phy();
    let builder = if RIGHT {
        builder
    } else {
        builder
            .support_scan()
            .support_central()
            .support_dle_central()
            .support_phy_update_central()
    };
    // Of the packets on their way, those for Studio have their own room.
    let studios = if RIGHT { 0 } else { OURS as u8 };
    let packets = radio::RMKS + studios;
    let controller = builder
        .central_count(u8::from(!RIGHT))
        .unwrap()
        .peripheral_count(1)
        .unwrap()
        .buffer_cfg(251, 251, packets, 3)
        .unwrap()
        .build(resources, &mut rng, m, &mut mem)
        .unwrap();
    static VBUS: StaticCell<SoftwareVbusDetect> = StaticCell::new();
    let vbus: &'static _ = VBUS.init(SoftwareVbusDetect::new(false, false));
    let services = async {
        let settings::Found {
            store,
            saved,
            paired,
        } = settings::open().await;
        studio::start(saved.map(|s| s.config), paired.unwrap_or(0), id());
        let parts = Parts {
            controller,
            usb: p.USBD,
            vbus,
            flash: settings::Settings::rmk(paired.is_some()),
        };
        // The next start has to find that the pairings are from this version.
        let keep = async {
            if paired.is_none() {
                studio::save()
            }
            settings::keep(store).await
        };
        Hand::<RIGHT>::services(parts, keep).await
    };
    interrupt::EGU1_SWI1.set_priority(interrupt::Priority::P5);
    let safety = SAFETY.start(interrupt::EGU1_SWI1);
    safety.spawn(power::run(board, RIGHT, vbus, board::watchdog(p.WDT)).unwrap());
    join(services, keys::matrix(RIGHT)).await;
}
