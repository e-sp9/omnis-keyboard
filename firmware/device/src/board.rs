//! Register-level I/O. The power task moves in the SAADC, NVMC and TIMER2
//! tokens at construction. No other task gets access to these peripherals.
use core::{
    cell::Cell,
    sync::atomic::{AtomicBool, AtomicU32, Ordering, compiler_fence},
};
use cortex_m::interrupt::Mutex;
use embassy_nrf::{
    Peri,
    interrupt::{self, InterruptExt},
    pac::*,
    peripherals,
};
use embassy_time::Instant;
use omnis_core::{
    calibration::{Die, Gains, Page},
    journal::{Flash, WORDS},
    light::{Measurement, Sample},
    matrix::Pins,
    pins::*,
    power::{
        CELL_SETTLE_US, Channel, Grant, Holder, Input, POFCON, Reading, StoreWindow, Supply,
        ZERO_PULL_US, ZERO_SETTLE_US, Zero, word_fits,
    },
    sensor::{self, Bus, Clock, Wire},
    supervisor::{Port, Rail},
};

/// Last stop, in core clock cycles: sample-to-cut, END setup, CHECK setup.
/// Zero means the corresponding step has not been reached in this stop.
#[unsafe(no_mangle)]
pub static OMNIS_CYCLES: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
pub const CALIBRATION: usize = 0xed000;
pub static ACTIVITY: AtomicBool = AtomicBool::new(false);
pub static ENUMERATED: AtomicBool = AtomicBool::new(false);
pub static ROW_WAKE: embassy_sync::signal::Signal<
    embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
    (),
> = embassy_sync::signal::Signal::new();
static WOKE: AtomicBool = AtomicBool::new(false);
pub fn scanning_paused() -> bool {
    SLEEP.load(Ordering::Acquire)
        && ENUMERATED.load(Ordering::Acquire)
        && !WOKE.load(Ordering::Acquire)
}
pub fn arm_rows() {
    GPIOTE.events_port(0).write_value(0);
    GPIOTE.intenset(0).write(|w| w.0 = 1 << 31);
    if side(RIGHT.load(Ordering::Relaxed))
        .rows
        .into_iter()
        .any(get)
    {
        wake_rows()
    }
}
fn wake_rows() {
    disarm_rows();
    WOKE.store(true, Ordering::Release);
    ROW_WAKE.signal(())
}
pub fn disarm_rows() {
    GPIOTE.intenclr(0).write(|w| w.0 = 1 << 31);
    GPIOTE.events_port(0).write_value(0);
}
pub fn suspend_scan() {
    WOKE.store(false, Ordering::Release);
    SLEEP.store(true, Ordering::Release);
}

pub const LOG: usize = 0xfe000;
pub const SETTINGS: usize = 0xee000;
pub static MOTION: AtomicBool = AtomicBool::new(false);
pub static MISSED: AtomicBool = AtomicBool::new(false);
pub static SLEEP: AtomicBool = AtomicBool::new(false);
pub static KEYS_DOWN: AtomicBool = AtomicBool::new(false);
pub static STOP: AtomicBool = AtomicBool::new(false);
pub static UNLOCK: AtomicBool = AtomicBool::new(false);
pub static LAST_INPUT: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static RIGHT: AtomicBool = AtomicBool::new(false);

fn gpio(p: u8) -> gpio::Gpio {
    if p < 32 { P0 } else { P1 }
}
#[inline(always)]
pub fn set(p: u8, v: bool) {
    let mask = 1 << (p % 32);
    if v {
        gpio(p).outset().write(|w| w.0 = mask)
    } else {
        gpio(p).outclr().write(|w| w.0 = mask)
    }
}
#[inline(always)]
pub fn get(p: u8) -> bool {
    gpio(p).in_().read().0 & (1 << (p % 32)) != 0
}
#[inline(always)]
pub fn mode(p: u8, cnf: u32) {
    gpio(p).pin_cnf(usize::from(p % 32)).write(|w| w.0 = cnf)
}
pub fn drive(p: u8, v: bool, strong: bool) {
    set(p, v);
    mode(p, 3 | if strong { 3 << 8 } else { 0 }); // output, input disconnected, optional H0H1
}
/// The pins of the key matrix.
pub struct Matrix;
impl Pins for Matrix {
    fn column(&mut self, pin: u8) {
        drive(pin, false, true)
    }
    fn row(&mut self, pin: u8) {
        mode(pin, 0)
    }
    fn set(&mut self, pin: u8, high: bool) {
        set(pin, high)
    }
    fn get(&mut self, pin: u8) -> bool {
        get(pin)
    }
    fn wait(&mut self, us: u32) {
        wait(us)
    }
    fn now(&self) -> u32 {
        now()
    }
}
// Long intervals use the low-frequency RTC. TIMER2 is stopped between
// synchronous measurement windows unless a USB deadline is armed.
pub fn now() -> u32 {
    Instant::now().as_micros() as u32
}
static BASE: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
fn fine() -> u32 {
    TIMER2.tasks_capture(0).write_value(1);
    BASE.load(Ordering::Relaxed)
        .wrapping_add(TIMER2.cc(0).read())
}
pub fn timer() -> u32 {
    TIMER2.tasks_capture(3).write_value(1);
    TIMER2.cc(3).read()
}
pub fn begin_window() {
    if TIMER2.intenset().read().0 & (1 << 17) == 0 {
        TIMER2.tasks_clear().write_value(1);
        // RTC ticks are coarser than a measurement window. A second poll
        // in the same tick must not move a state-machine timestamp back.
        let rtc = now();
        let last = BASE.load(Ordering::Relaxed);
        if rtc.wrapping_sub(last) < 0x8000_0000 {
            BASE.store(rtc, Ordering::Relaxed);
        }
        TIMER2.tasks_start().write_value(1);
    }
}
pub fn end_window() {
    if TIMER2.intenset().read().0 & (1 << 17) == 0 {
        TIMER2.tasks_stop().write_value(1);
        BASE.store(fine(), Ordering::Relaxed)
    }
}
#[inline(always)]
fn cycles() -> u32 {
    cortex_m::peripheral::DWT::cycle_count()
}
/// Core clock cycles per µs.
const MHZ: u32 = 64;
/// Cycles for at least `us`, also on the internal oscillator before the
/// crystal runs, which may be up to 9 % fast.
fn at_least(us: u32) -> u32 {
    if us > 1 && stable() {
        MHZ * us
    } else {
        70 * us
    }
}
#[inline(always)]
pub fn wait(us: u32) {
    let start = cycles();
    let total = at_least(us);
    while cycles().wrapping_sub(start) < total {
        core::hint::spin_loop()
    }
}
/// Polls `condition` for up to `us`, counted at 64 MHz in core cycles,
/// which also count while an interrupt runs. A condition met when polled
/// passes, even after a long interrupt. Use `Since` where a late result
/// must fail.
pub fn until(us: u32, condition: impl Fn() -> bool) -> bool {
    let t = cycles();
    while !condition() {
        if cycles().wrapping_sub(t) > us * MHZ {
            return false;
        }
    }
    true
}
/// A start time in core cycles and on the RTC. The RTC keeps counting
/// while the CPU stalls on a flash operation, which no polling loop can
/// cut short, so a wait from `Since` is judged again once it returns.
#[derive(Clone, Copy)]
struct Since {
    rtc: u32,
    cycles: u32,
}
impl Since {
    fn now() -> Self {
        Self {
            rtc: now(),
            cycles: cycles(),
        }
    }
    /// At most `us` have passed by both clocks. The RTC gets one
    /// 32,768 Hz tick of slack for its resolution.
    fn within(self, us: u32) -> bool {
        cycles().wrapping_sub(self.cycles) <= us * MHZ && now().wrapping_sub(self.rtc) <= us + 31
    }
}
fn motion_off() {
    GPIOTE.intenclr(0).write(|w| w.0 = 1);
    GPIOTE.config(0).write(|w| w.0 = 0);
    set(NCS_MCU, true);
    set(SDIO_DIR, false);
}
pub fn emergency() {
    if RIGHT.load(Ordering::Relaxed) {
        rails_off();
        motion_off();
        mode(MOTION_MCU, 2);
    }
}
/// GPIOTE channels that drive the optical supplies. The GPIO latches of
/// both pins stay low, so a pin is low whenever its channel is off. PPI
/// lowers both without the CPU: channel 0 on a power-fail warning and, in
/// the normal image, channel 3 when USB is detected. Channels 0 to 3 are
/// ours, 17 to 31 belong to MPSL and the SoftDevice Controller.
const SENS_CH: usize = 1;
const V18_CH: usize = 2;
const WARNING_CUT: usize = 0;
const USB_CUT: usize = 3;
/// `event` lowers both optical supplies from here on.
fn cut_on(channel: usize, event: *mut u32) {
    let [sens, v18] = [SENS_CH, V18_CH].map(|c| GPIOTE.tasks_clr(c).as_ptr() as u32);
    PPI.ch(channel).eep().write_value(event as u32);
    PPI.ch(channel).tep().write_value(sens);
    PPI.fork(channel).tep().write_value(v18);
    PPI.chenset().write(|w| w.0 = 1 << channel);
    assert!(PPI.chen().read().0 & 1 << channel != 0);
}
/// Turning the channels off hands both pins to their low latches at once.
#[inline(always)]
fn rails_off() {
    GPIOTE.config(SENS_CH).write(|w| w.0 = 0);
    GPIOTE.config(V18_CH).write(|w| w.0 = 0);
}
/// Both channels are off and both latches low, on driven outputs.
#[inline(always)]
fn rails_low() -> bool {
    const PINS: u32 = 1 << SENS_EN | 1 << V18_EN;
    GPIOTE.config(SENS_CH).read().0 | GPIOTE.config(V18_CH).read().0 == 0
        && P0.out().read().0 & PINS == 0
        && P0.dir().read().0 & PINS == PINS
}

/// The last die temperature. The normal image reads it through MPSL at
/// thread priority, the bench on its own. The power task and the flash slot
/// interrupt that thread, so value and time change hands in one critical
/// section. This core has no 64-bit atomics to hold both.
static DIE: Mutex<Cell<Option<Die>>> = Mutex::new(Cell::new(None));
/// `at`: `now()` right before the measurement.
pub fn die(raw: i32, at: u32) {
    cortex_m::interrupt::free(|cs| DIE.borrow(cs).set(Some(Die { raw, at })))
}

pub struct MotionIrq;
impl interrupt::typelevel::Handler<interrupt::typelevel::GPIOTE> for MotionIrq {
    unsafe fn on_interrupt() {
        if crate::slot::RETURNED.swap(false, Ordering::AcqRel) {
            crate::power::notify()
        }
        if GPIOTE.events_port(0).read() != 0 {
            wake_rows()
        }
        if GPIOTE.events_in(0).read() != 0 {
            GPIOTE.events_in(0).write_value(0);
            MOTION.store(true, Ordering::Release);
            crate::power::notify();
        }
    }
}
pub struct DeadlineIrq;
impl interrupt::typelevel::Handler<interrupt::typelevel::TIMER2> for DeadlineIrq {
    unsafe fn on_interrupt() {
        if TIMER2.events_compare(1).read() != 0 {
            TIMER2.events_compare(1).write_value(0);
            crate::light::darken();
            MISSED.store(true, Ordering::Release);
            // Publish a missing sample even when the executor is busy.
            USBD.usbpullup().write(|w| w.set_connect(false));
        }
    }
}
pub fn clear_edges() {
    POWER.events_usbdetected().write_value(0);
    POWER.events_usbremoved().write_value(0);
    cortex_m::asm::dsb()
}

pub fn watchdog(wdt: Peri<'static, peripherals::WDT>) -> embassy_nrf::wdt::WatchdogHandle {
    let mut config = embassy_nrf::wdt::Config::default();
    config.timeout_ticks = 8192;
    let (_, [handle]) = embassy_nrf::wdt::Watchdog::try_new(wdt, config)
        .ok()
        .unwrap();
    handle
}

/// Enter only with the optical session closed. Wake on a new key or USB.
pub fn system_off(right: bool) -> ! {
    emergency();
    crate::light::kill();
    SAADC.enable().write(|w| w.set_enable(false));
    if !right {
        for pin in [ENC_PU_A, ENC_PU_B] {
            drive(pin, false, false)
        }
    }
    for &c in side(right).cols {
        drive(c, true, true)
    }
    for r in side(right).rows {
        mode(r, 2 << 16)
    }
    cortex_m::asm::dsb();
    POWER.systemoff().write(|w| w.0 = 1);
    cortex_m::asm::dsb();
    loop {
        cortex_m::asm::wfe()
    }
}

pub fn stop_adc() {
    let a = SAADC;
    a.tasks_stop().write_value(1);
    // A DMA target may not go out of scope before STOPPED.
    if !until(40, || a.events_stopped().read() != 0) {
        emergency();
        crate::light::kill();
        cortex_m::peripheral::SCB::sys_reset()
    }
    compiler_fence(Ordering::SeqCst);
}

pub struct Board {
    right: bool,
    /// The bench image, which saves the first calibration on USB.
    bench: bool,
    gains: Option<Gains>,
    /// `gains` is a bench preview, not the sealed record.
    provisional: bool,
    /// The last SAADC offset calibration finished in time.
    offset_ok: bool,
    /// The zero reading of the optical supply that belongs to it.
    zero: Option<Zero>,
    /// Since when the optical supply is down, `None` while it may be up.
    down: Option<Instant>,
    /// The last flash permit, for one word or erase pulse.
    grant: Option<Grant>,
    cut: u32,
    pub nominal: [u32; 4],
    _adc: Peri<'static, peripherals::SAADC>,
    _flash: Peri<'static, peripherals::NVMC>,
    _timer: Peri<'static, peripherals::TIMER2>,
    _cuts: Cuts,
}
/// PPI channels that cut the optics, see `WARNING_CUT` and `USB_CUT`.
pub type Cuts = (
    Peri<'static, peripherals::PPI_CH0>,
    Peri<'static, peripherals::PPI_CH3>,
);
impl Board {
    pub fn new(
        right: bool,
        bench: bool,
        adc: Peri<'static, peripherals::SAADC>,
        flash: Peri<'static, peripherals::NVMC>,
        timer: Peri<'static, peripherals::TIMER2>,
        cuts: Cuts,
    ) -> Self {
        RIGHT.store(right, Ordering::Relaxed);
        NVMC.icachecnf().modify(|w| w.set_cacheen(true));
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        assert!(NVMC.icachecnf().read().cacheen());
        // Trace pins back to GPIO. The matrix uses two of them, so no image
        // may trace.
        CLOCK.traceconfig().write(|w| w.0 = 0);
        assert_eq!(CLOCK.traceconfig().read().0, 0);
        if right {
            rails_off();
            drive(SENS_EN, false, false);
            drive(V18_EN, false, false);
            cut_on(WARNING_CUT, POWER.events_pofwarn().as_ptr());
            // The bench tests the optics on USB, the normal image never runs
            // them there.
            if !bench {
                cut_on(USB_CUT, POWER.events_usbdetected().as_ptr())
            }
            mode(MOTION_MCU, 2);
            for p in [NCS_MCU, SCLK_MCU, SDIO_MCU] {
                drive(p, true, false)
            }
            drive(SDIO_DIR, false, false);
            mode(SENS_MON, 2);
        }
        // The power-fail comparator blocks NVMC writes below 2.5 V, and its
        // warning cuts the lamp and the optics.
        POWER.pofcon().write(|w| w.0 = POFCON);
        assert_eq!(POWER.pofcon().read().0, POFCON);
        pof_clear();
        mode(VBAT_SENSE, 2);
        mode(VBUS_MON, 2);
        // Only this module uses the cycle counter, used for short blocking
        // delays and end-to-end measurement of the cutoff path.
        let mut cp = cortex_m::Peripherals::take().unwrap();
        cp.DCB.enable_trace();
        cp.DWT.enable_cycle_counter();
        TIMER2.bitmode().write(|w| w.0 = 3);
        TIMER2.prescaler().write(|w| w.0 = 4);
        begin_window();
        clear_edges();
        interrupt::USBD.set_priority(interrupt::Priority::P5);
        interrupt::RNG.set_priority(interrupt::Priority::P5);
        interrupt::GPIOTE.set_priority(interrupt::Priority::P3);
        interrupt::TIMER2.set_priority(interrupt::Priority::P2);
        // Handlers only latch deadlines/requests and never call the executor.
        unsafe {
            interrupt::GPIOTE.enable();
            interrupt::TIMER2.enable()
        }
        SAADC.enable().write(|w| w.set_enable(true));
        SAADC.resolution().write(|w| w.0 = 2);
        // Offset calibration before the first conversion. Should it not
        // finish, every conversion fails until a later one does.
        let offset_ok = offset();
        Self {
            right,
            bench,
            gains: read_gains(right),
            provisional: false,
            offset_ok,
            // It may have been up until this reset.
            zero: None,
            down: Some(Instant::now()),
            grant: None,
            cut: 0,
            nominal: [65535; 4],
            _adc: adc,
            _flash: flash,
            _timer: timer,
            _cuts: cuts,
        }
    }
    fn convert(&mut self, c: Channel, cut: bool) -> Option<(Reading, u32)> {
        let i = match c {
            Channel::System => 0,
            Channel::Usb => 1,
            Channel::Battery => 2,
            Channel::Sensor => 3,
        };
        self.nominal[i] = u32::from(u16::MAX);
        let (code, elapsed) = self.code(c, cut)?;
        let (nominal, reading) = if c == Channel::Sensor {
            let zero = self.zero?;
            (zero.mv(code), Reading::above(zero, code, self.ppm(c)))
        } else {
            (c.mv(code), Reading::convert(c, code, self.ppm(c)))
        };
        self.nominal[i] = u32::from(nominal?);
        Some((reading?, elapsed))
    }
    /// The code of one conversion, and with `cut` how long the cut took.
    fn code(&mut self, c: Channel, cut: bool) -> Option<(i16, u32)> {
        use saadc::vals::{Gain, Psel, Tacq};
        let (source, gain) = match c {
            Channel::System => (Psel::Vdd, Gain::Gain16),
            Channel::Usb => (Psel::from_bits(VBUS_AIN + 1), Gain::Gain1),
            Channel::Battery => (Psel::from_bits(VBAT_AIN + 1), Gain::Gain1),
            Channel::Sensor if self.right => (Psel::from_bits(SENS_AIN + 1), Gain::Gain1),
            _ => return None,
        };
        let acq = match c.acquisition_us() {
            3 => Tacq::_3us,
            10 => Tacq::_10us,
            20 => Tacq::_20us,
            _ => return None,
        };
        let a = SAADC;
        a.ch(0).pselp().write(|w| w.set_pselp(source));
        a.ch(0).config().write(|w| {
            w.set_gain(gain);
            w.set_tacq(acq)
        });
        let mut sample = 0i16;
        a.result().ptr().write_value((&raw mut sample) as u32);
        a.result().maxcnt().write(|w| w.0 = 1);
        a.events_started().write_value(0);
        a.events_end().write_value(0);
        a.events_stopped().write_value(0);
        compiler_fence(Ordering::SeqCst);
        a.tasks_start().write_value(1);
        let started = until(30, || a.events_started().read() != 0);
        let (valid, elapsed) = if cut {
            let (ok, elapsed) = sample_cut(started);
            self.cut = BASE
                .load(Ordering::Relaxed)
                .wrapping_add(TIMER2.cc(2).read());
            OMNIS_CYCLES[0].store(elapsed, Ordering::Relaxed);
            (ok, elapsed)
        } else if started {
            a.tasks_sample().write_value(1);
            (until(50, || a.events_end().read() != 0), 0)
        } else {
            (false, 0)
        };
        stop_adc();
        if !valid || a.result().amount().read().0 != 1 || !self.offset_ok {
            return None;
        }
        Some((sample, elapsed))
    }
    fn ppm(&self, c: Channel) -> u32 {
        self.gains.map_or(1_000_000, |g| g.ppm(c))
    }
    pub fn right(&self) -> bool {
        self.right
    }
    pub fn bench(&self) -> bool {
        self.bench
    }
    /// The offset calibration and what follows it have succeeded.
    pub fn offset_ok(&self) -> bool {
        self.offset_ok && (!self.right || self.zero.is_some())
    }
    /// No supply edge, stop request or missed USB deadline since `session`
    /// and `generation` were read.
    pub fn steady(&self, session: Supply, generation: u32) -> bool {
        !session.transition
            && self.supply() == session
            && crate::light::generation() == generation
            && !STOP.load(Ordering::Acquire)
            && !MISSED.load(Ordering::Acquire)
    }
    /// The mean of 8 conversions taken one after another, exact from the sum
    /// of the codes. The divider is always connected and its filter has long
    /// settled. Never in the way of a stop: between conversions, a supply
    /// edge, a stop request or a missed USB deadline ends it at once, with
    /// `None` and no reading, so the power task acts on the cause first.
    pub fn measure_cell(&mut self, kind: Measurement) -> Option<Sample> {
        let supply_gen = crate::light::generation();
        let session = self.supply();
        let mut calm = kind.allowed(session) && !crate::light::lit();
        let sampled_start_us = Instant::now().as_micros();
        let mut codes = Some(0u32);
        for _ in 0..8 {
            calm = calm && self.steady(session, supply_gen);
            let Some(sum) = codes.filter(|_| calm) else {
                break;
            };
            codes = self
                .code(Channel::Battery, false)
                .filter(|&(code, _)| Channel::Battery.mv(code).is_some())
                .map(|(code, _)| sum + code.max(0) as u32);
        }
        calm = calm && self.steady(session, supply_gen);
        let sampled_end_us = Instant::now().as_micros();
        let (num, den) = Channel::Battery.scale();
        // Never leave a previous nominal value in bench word 14.
        let codes = codes.filter(|_| calm);
        self.nominal[2] = codes.map_or(u32::from(u16::MAX), |sum| {
            (sum * num + den * 4096 * 4) / (den * 4096 * 8)
        });
        calm.then(|| Sample {
            kind,
            mv: codes.and_then(|sum| {
                Reading::mean(Channel::Battery, sum, 8, self.ppm(Channel::Battery))
            }),
            sampled_start_us,
            sampled_end_us,
            supply_gen,
        })
    }
}
/// Right only, with the optical supply down.
impl Input for Board {
    fn plain(&mut self) -> Option<i16> {
        self.code(Channel::Sensor, false).map(|(code, _)| code)
    }
    fn grounded(&mut self) -> Option<(i16, u32)> {
        // Only one of the two ever has the pin: the converter, or the port.
        SAADC
            .ch(0)
            .pselp()
            .write(|w| w.set_pselp(saadc::vals::Psel::Nc));
        drive(SENS_MON, false, false);
        wait(ZERO_PULL_US);
        let start = cycles();
        mode(SENS_MON, 2);
        let code = self.plain();
        let held = cycles().wrapping_sub(start).div_ceil(MHZ);
        Some((code?, held))
    }
}
impl Clock for Board {
    fn now(&self) -> u32 {
        fine()
    }
    fn delay(&mut self, us: u32) {
        wait(us)
    }
}
impl Wire for Board {
    fn select(&mut self, active: bool) {
        set(NCS_MCU, !active)
    }
    fn clock(&mut self, v: bool) {
        set(SCLK_MCU, v)
    }
    #[inline(always)]
    fn half_period(&mut self) {
        // Target ~500 kHz including the bit loop and GPIO accesses. Even
        // at +8% HFINT this wait alone is > 690 ns (2 MHz device limit).
        // Charging a full extra microsecond *after* every GPIO access
        // would leave too little time for the first diagnostic read.
        let t = cycles();
        while cycles().wrapping_sub(t) < 48 {
            core::hint::spin_loop()
        }
    }
    fn output(&mut self, v: bool) {
        set(SDIO_MCU, v)
    }
    fn input(&self) -> bool {
        get(SDIO_MCU)
    }
    fn receive(&mut self, rx: bool) {
        if rx {
            mode(SDIO_MCU, 0);
            set(SDIO_DIR, true)
        } else {
            set(SDIO_DIR, false);
            wait(1);
            drive(SDIO_MCU, false, false)
        }
    }
}
impl Bus for Board {
    fn reset_bus(&mut self) {
        self.select(false);
        wait(1);
        self.select(true);
        wait(1);
        self.select(false)
    }
    fn read(&mut self, r: u8) -> u8 {
        sensor::read(self, r)
    }
    fn write(&mut self, r: u8, v: u8) {
        sensor::write(self, r, v)
    }
    fn low(&self) -> bool {
        !get(MOTION_MCU)
    }
    fn interrupted(&self) -> bool {
        let s = self.supply();
        !s.usable() || STOP.load(Ordering::Acquire) || MISSED.load(Ordering::Acquire)
    }
}

// One erase or up to four programming operations per valid USB sample.
static FLASH_SLOTS: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(4);
fn consume_slots(count: u8) -> bool {
    TIMER2.intenset().read().0 & (1 << 17) == 0
        || FLASH_SLOTS
            .try_update(Ordering::AcqRel, Ordering::Acquire, |n| {
                n.checked_sub(count)
            })
            .is_ok()
}
pub fn arm_deadline(on: bool) {
    cortex_m::interrupt::free(|_| {
        TIMER2.intenclr().write(|w| w.0 = 1 << 17);
        TIMER2.events_compare(1).write_value(0);
        if on {
            FLASH_SLOTS.store(4, Ordering::Release);
            TIMER2.cc(1).write_value(timer().wrapping_add(5000));
            TIMER2.intenset().write(|w| w.0 = 1 << 17);
        }
    })
}
// Replace CC only if there is room to write it before the old compare.
// Re-read the event afterwards: a compare can latch even under PRIMASK.
pub fn renew_deadline(sample_start: u32) -> bool {
    if !monitored() || slack() < 20 || timer().wrapping_sub(sample_start) >= 4980 {
        return false;
    }
    TIMER2.cc(1).write_value(sample_start.wrapping_add(5000));
    cortex_m::asm::dsb();
    FLASH_SLOTS.store(4, Ordering::Release);
    monitored()
}
pub fn monitored() -> bool {
    TIMER2.intenset().read().0 & (1 << 17) != 0
        && !MISSED.load(Ordering::Acquire)
        && TIMER2.events_compare(1).read() == 0
        && slack() > 0
}
fn slack() -> u32 {
    if TIMER2.intenset().read().0 & (1 << 17) == 0 {
        return u32::MAX;
    }
    let d = TIMER2.cc(1).read().wrapping_sub(timer());
    if d > 5000 { 0 } else { d }
}
pub fn stable() -> bool {
    CLOCK.hfclkstat().read().0 & 0x10001 == 0x10001
}
/// Longest NVMC wait after a word (41 µs at most) or a 2 ms partial erase,
/// with room for the slower internal oscillator.
const NVMC_WAIT_US: u32 = 4000;
fn ready() -> bool {
    ready_since(Since::now())
}
/// Waits for the NVMC, counted from `start`, taken before the word or the
/// erase pulse was issued. Ready within `NVMC_WAIT_US` passes. Ready only
/// later fails, also when a CPU stall on the flash hid the time from the
/// loop. A controller still busy 90 ms after `start`, longer than the
/// longest page erase (85 ms), is broken: cut the optics and the lamp and
/// reset, as for a stuck SAADC.
fn ready_since(start: Since) -> bool {
    let idle = || NVMC.ready().read().0 != 0;
    while !idle() && start.within(NVMC_WAIT_US) {
        core::hint::spin_loop()
    }
    if idle() && start.within(NVMC_WAIT_US) {
        return true;
    }
    while !idle() {
        if !start.within(90_000) {
            emergency();
            crate::light::kill();
            cortex_m::peripheral::SCB::sys_reset()
        }
    }
    false
}
/// VSYS fell below the power-fail comparator since the last clear.
#[inline(always)]
pub fn pof_seen() -> bool {
    POWER.events_pofwarn().read() != 0
}
/// Power task and bench loop only, once they have acted on the warning.
pub fn pof_clear() {
    POWER.events_pofwarn().write_value(0);
    cortex_m::asm::dsb();
}
pub fn read_word(addr: usize) -> u32 {
    assert!((CALIBRATION..0x100000).contains(&addr) && addr.is_multiple_of(4));
    // Only flash-backed aligned addresses in the reserved partitions.
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}
impl Board {
    pub fn program_at(&mut self, addr: usize, v: u32) -> bool {
        self.program_checked(addr, v, None)
    }
    /// A word needs the grant of the permit just before it, unless it closes
    /// the right's stop record, which `commit_close` checks on its own.
    fn program_checked(&mut self, addr: usize, v: u32, closing: Option<StoreWindow>) -> bool {
        let grant = self.grant.take();
        if !word_fits(slack())
            || read_word(addr) & v != v
            || pof_seen()
            || (closing.is_none() && grant.is_none())
        {
            return false;
        }
        // No light during a flash write: a lit lamp goes dark first.
        crate::light::flash();
        NVMC.config().write(|w| w.0 = 1);
        let idle = ready();
        let issued = Since::now();
        // At the store boundary check the live peripheral flags once more.
        let ok = idle
            && if let Some(window) = closing {
                // Right only: no USBD monitoring. All slow work, including
                // NVMC setup, precedes the final timestamp check.
                commit_close(window, addr, v)
            } else {
                cortex_m::interrupt::free(|_| {
                    let live = self.supply();
                    // The supply of the permit, unchanged: a permit given
                    // on battery never writes on USB.
                    if !grant.is_some_and(|g| g.holds(live, crate::light::generation()))
                        || !word_fits(slack())
                        || !consume_slots(1)
                        || live.transition
                        || live.usb != POWER.usbregstatus().read().vbusdetect()
                        || POWER.events_usbremoved().read() != 0
                        || pof_seen()
                    {
                        return false;
                    }
                    // NVMC is exclusively held. read_word validated alignment and bounds.
                    unsafe { core::ptr::write_volatile(addr as *mut u32, v) }
                    true
                })
            };
        let done = ready_since(issued);
        NVMC.config().write(|w| w.0 = 0);
        // A warning during the write means NVMC may have refused it.
        // Report it as refused, whatever the word reads back as.
        ready() && done && ok && !pof_seen() && read_word(addr) == v && !pof_seen()
    }
    pub fn partial(&mut self, addr: usize) -> bool {
        let grant = self.grant.take();
        if !(CALIBRATION..0x100000).contains(&addr)
            || !addr.is_multiple_of(4096)
            || !stable()
            || slack() < 2300
            || grant.is_none()
        {
            return false;
        }
        if pof_seen() {
            return false;
        }
        crate::light::flash();
        NVMC.erasepagepartialcfg().write(|w| w.0 = 2);
        NVMC.config().write(|w| w.0 = 2);
        let idle = ready();
        let issued = Since::now();
        let ok = cortex_m::interrupt::free(|_| {
            if !idle
                || !grant.is_some_and(|g| g.holds(self.supply(), crate::light::generation()))
                || !stable()
                || slack() < 2300
                || !consume_slots(4)
                || pof_seen()
            {
                return false;
            }
            NVMC.erasepagepartial().write_value(addr as u32);
            true
        });
        let done = ready_since(issued);
        NVMC.config().write(|w| w.0 = 0);
        // A step during a warning may not have erased. Report it as
        // refused, so that the step runs again after a fresh check.
        ready() && done && ok && !pof_seen()
    }
}
impl Flash for Board {
    fn word(&self, i: usize) -> u32 {
        assert!(i < WORDS * 2);
        read_word(LOG + i * 4)
    }
    /// Grants one word or erase pulse, see `Grant`, and only that.
    fn permit(&mut self, erase: bool) -> bool {
        self.grant = None;
        // A lit lamp goes dark now, so the operation sees this generation.
        crate::light::flash();
        let generation = crate::light::generation();
        let s = self.supply();
        let start = fine();
        if !s.usable()
            || !stable()
            || !word_fits(slack())
            || (erase && slack() < 2300)
            || (TIMER2.intenset().read().0 & (1 << 17) != 0
                && FLASH_SLOTS.load(Ordering::Acquire) < if erase { 4 } else { 1 })
        {
            return false;
        }
        // `usable` includes that no warning is pending. A fall below the
        // comparator from here on raises one.
        let Some(usb) = self.sample(Channel::Usb) else {
            return false;
        };
        let Some(sys) = self.sample(Channel::System) else {
            return false;
        };
        let grant = Grant::new(s, generation);
        let ok = s.flash_ok(sys, usb, self.calibrated() || self.bench)
            && !pof_seen()
            && grant.holds(self.supply(), crate::light::generation())
            && fine().wrapping_sub(start) <= 500;
        self.grant = ok.then_some(grant);
        ok
    }
    fn program(&mut self, i: usize, v: u32) -> bool {
        self.right && i < 2 * WORDS && self.program_at(LOG + i * 4, v)
    }
    fn erase_2ms(&mut self, p: usize) -> bool {
        self.right && (p == 0 || p == WORDS) && self.partial(LOG + 4 * p)
    }
}
impl Port for Board {
    fn sample(&mut self, c: Channel) -> Option<Reading> {
        self.convert(c, false).map(|s| s.0)
    }
    fn calibrated(&self) -> bool {
        self.gains.is_some() && !self.provisional
    }
    fn refresh_offset(&mut self) -> bool {
        // A rail that is still falling would count as zero. Until it has
        // settled, the calibration and the zero in use stay as they are.
        if self.right
            && self
                .down
                .is_none_or(|t| t.elapsed().as_micros() < ZERO_SETTLE_US)
        {
            return false;
        }
        self.zero = None;
        self.offset_ok = offset();
        if self.right && self.offset_ok {
            self.zero = Zero::measure(self)
        }
        self.offset_ok()
    }
    fn reset_ok(&self) -> bool {
        self.right && (0..2).all(|i| UICR.pselreset(i).read().0 == u32::from(RESET_N))
    }
    fn temperature_lasting(&self, left: u32) -> Option<i32> {
        cortex_m::interrupt::free(|cs| {
            let last = DIE.borrow(cs);
            // Inside the section, so never before the time of the reading.
            let now = now();
            let current = last.get().filter(|d| d.current(now).is_some());
            if current.is_none() {
                // Gone for good, also after `now` has wrapped.
                last.set(None)
            }
            current?.lasting(now, left)
        })
    }
    fn calibrated_at(&self) -> Option<i32> {
        self.gains
            .filter(|_| !self.provisional)
            .map(Gains::temperature)
    }
    /// The bench image on the right tests the optics on USB, so only there a
    /// plug that is still in is no transition. In every other image any USB
    /// event is one until the power task clears it.
    fn supply(&self) -> Supply {
        let status = POWER.usbregstatus().read();
        let expected = self.right && self.bench && status.vbusdetect();
        Supply {
            usb: status.vbusdetect(),
            ready: status.outputrdy(),
            low: pof_seen(),
            suspended: !self.right
                && (SLEEP.load(Ordering::Acquire) || USBD.eventcause().read().suspend()),
            transition: POWER.events_usbremoved().read() != 0
                || POWER.events_usbdetected().read() != 0 && !expected,
            attached: !self.right && USBD.usbpullup().read().connect(),
        }
    }
    fn lamp_off(&mut self) -> Option<omnis_core::light::Dark> {
        crate::light::dark_for()
    }
    fn watch_power(&mut self) {
        crate::light::optics(true)
    }
    #[inline(always)]
    fn set_rail(&mut self, rail: Rail) {
        assert!(self.right);
        self.down = None;
        let (channel, pin) = match rail {
            Rail::Logic => (V18_CH, V18_EN),
            Rail::Sensor => (SENS_CH, SENS_EN),
        };
        GPIOTE.config(channel).write(|w| w.0 = task_output(pin));
        GPIOTE.tasks_set(channel).write_value(1);
        cortex_m::asm::dsb()
    }
    fn off(&mut self) {
        if self.right {
            emergency();
            self.fell();
            MOTION.store(false, Ordering::Release);
            crate::light::optics(false)
        }
    }
    fn mask_motion(&mut self) {
        motion_off();
        MOTION.store(false, Ordering::Release);
    }
    fn connect_motion(&mut self) {
        mode(MOTION_MCU, 0)
    }
    fn arm_motion(&mut self) {
        GPIOTE.intenclr(0).write(|w| w.0 = 1);
        GPIOTE
            .config(0)
            .write(|w| w.0 = 1 | (u32::from(MOTION_MCU) << 8) | (2 << 16));
        GPIOTE.events_in(0).write_value(0);
        if self.low() {
            MOTION.store(true, Ordering::Release)
        }
        GPIOTE.intenset(0).write(|w| w.0 = 1)
    }
    fn sample_and_cut(&mut self) -> Option<(Reading, u32, u32)> {
        motion_off();
        for count in &OMNIS_CYCLES {
            count.store(0, Ordering::Relaxed);
        }
        let result = self.convert(Channel::System, true);
        self.fell();
        mode(MOTION_MCU, 2);
        result.map(|(v, c)| (v, c, self.cut))
    }
    fn close_word(&mut self, supply: Supply, index: usize, word: u32, window: StoreWindow) -> bool {
        // Check the supply once more *inside* the final store check. Only a
        // session on the cell closes clean.
        self.right
            && supply.on_battery()
            && index < WORDS * 2
            && self.word(index) == u32::MAX
            && self.program_checked(LOG + 4 * index, word, Some(window))
    }
    fn critical<T>(&mut self, op: impl FnOnce(&mut Self) -> T) -> T {
        cortex_m::interrupt::free(|_| op(self))
    }
}

// Keep both timed paths separate for release disassembly. No logging,
// conversions or NVMC preparation between the final checks and the store.
#[inline(never)]
fn commit_close(window: StoreWindow, addr: usize, word: u32) -> bool {
    let (ok, duration) = cortex_m::interrupt::free(|_| {
        let start = cycles();
        let allowed = window.allows(fine())
            && POWER.events_usbdetected().read() == 0
            && !pof_seen()
            && !POWER.usbregstatus().read().vbusdetect()
            && POWER.events_usbremoved().read() == 0;
        let elapsed = cycles().wrapping_sub(start);
        if !allowed || elapsed > 470 {
            return (false, elapsed);
        }
        // Address and blank word checked by the exclusive NVMC owner.
        unsafe { core::ptr::write_volatile(addr as *mut u32, word) }
        (true, elapsed)
    });
    let index = if word == omnis_core::journal::END {
        1
    } else {
        2
    };
    OMNIS_CYCLES[index].store(duration, Ordering::Relaxed);
    ok
}

#[inline(never)]
fn sample_cut(started: bool) -> (bool, u32) {
    cortex_m::interrupt::free(|_| {
        let start = cycles();
        if started {
            SAADC.tasks_sample().write_value(1);
            while SAADC.events_end().read() == 0 {
                if cycles().wrapping_sub(start) > 468 {
                    break;
                }
            }
        }
        // Cut even if STARTED or END never arrives. Do not move any
        // arithmetic or DMA cleanup ahead of the pin writes and readback.
        rails_off();
        TIMER2.tasks_capture(2).write_value(1);
        let low = rails_low();
        let elapsed = cycles().wrapping_sub(start);
        (started && low && SAADC.events_end().read() != 0, elapsed)
    })
}

/// TASKS_CALIBRATEOFFSET with the SAADC idle, waited for up to 2 ms. The
/// SAADC is stopped after every conversion, so it is idle here.
fn offset() -> bool {
    SAADC.events_calibratedone().write_value(0);
    SAADC.tasks_calibrateoffset().write_value(1);
    let done = until(2000, || SAADC.events_calibratedone().read() != 0);
    SAADC.events_calibratedone().write_value(0);
    done
}

fn read_gains(right: bool) -> Option<Gains> {
    Gains::decode(
        right,
        core::array::from_fn(|i| read_word(CALIBRATION + 4 * i)),
    )
}
impl Board {
    /// Bench only, in RAM until reset. The optics then use the gain 1.0
    /// limits, and nothing counts as calibrated.
    pub fn preview(&mut self, gains: Gains) {
        self.gains = Some(gains);
        self.provisional = true
    }
    pub fn stored(&self) -> bool {
        read_gains(self.right).is_some()
    }
    /// Both enables of the optical supply have just gone low, if one of them
    /// was up.
    fn fell(&mut self) {
        self.down.get_or_insert_with(Instant::now);
    }
}
/// `Gains::save` runs on this, in the bench image only. Every step checks the
/// supply right before it, and USB must be in.
impl Page for Board {
    fn holder(&mut self) -> Holder {
        Holder::judge(self.measure_cell(Measurement::Periodic).map(|s| s.mv))
    }
    fn settle(&mut self) {
        wait(CELL_SETTLE_US)
    }
    fn wipe(&mut self) -> bool {
        self.supply().usb && self.permit(true) && self.partial(CALIBRATION)
    }
    fn put(&mut self, index: usize, word: u32) -> bool {
        self.supply().usb && self.permit(false) && self.program_at(CALIBRATION + index * 4, word)
    }
    fn at(&self, index: usize) -> u32 {
        read_word(CALIBRATION + index * 4)
    }
}
