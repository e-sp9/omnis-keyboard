//! One persistent MPSL session. Hand off the exclusive supervisor reference
//! only between executor polls. The callback never waits for a resource,
//! wakes an Embassy task directly, or starts a second flash operation.
use crate::{board::*, settings::Request};
use core::{
    cell::RefCell,
    ptr::null_mut,
    sync::atomic::{AtomicBool, AtomicU32, Ordering::*},
};
use cortex_m::interrupt::{Mutex, free};
use embassy_nrf::interrupt::{self, InterruptExt};
use embassy_time::Timer;
use nrf_mpsl::raw::*;
use omnis_core::{
    journal::Step,
    power::Channel,
    schedule::{Pending, Priority, Refusals, SlotPolicy},
    supervisor::{State, Supervisor},
};

pub enum Job {
    Start,
    Rotate,
    Store(Request, Refusals),
}
impl Job {
    pub fn kind(&self) -> Pending {
        match self {
            Self::Start => Pending::Start,
            Self::Rotate => Pending::Rotate,
            Self::Store(..) => Pending::Store,
        }
    }
}
/// Settings requests given up after `Refusals` ran out, since boot.
#[unsafe(no_mangle)]
pub static OMNIS_STORE: AtomicU32 = AtomicU32::new(0);
pub struct Work {
    pub s: Supervisor<Board>,
    pub job: Option<Job>,
    pub finished: Option<bool>,
}
static OWNER: Mutex<RefCell<Option<&'static mut Work>>> = Mutex::new(RefCell::new(None));
pub static THREAD_TICK: AtomicU32 = AtomicU32::new(0);
static POLICY: Mutex<RefCell<SlotPolicy>> = Mutex::new(RefCell::new(SlotPolicy::NEW));
fn policy<R>(f: impl FnOnce(&mut SlotPolicy) -> R) -> R {
    free(|cs| f(&mut POLICY.borrow(cs).borrow_mut()))
}
static QUEUED: AtomicBool = AtomicBool::new(false);
static BUSY: AtomicBool = AtomicBool::new(false);
pub static RETURNED: AtomicBool = AtomicBool::new(false);
pub fn take() -> Option<&'static mut Work> {
    free(|cs| OWNER.borrow(cs).take())
}
pub fn release(w: &'static mut Work) {
    let queued = w.job.is_some();
    free(|cs| {
        assert!(OWNER.borrow(cs).replace(Some(w)).is_none());
        QUEUED.store(queued, Release);
    });
}

fn perform(w: &mut Work) {
    let Some(job) = w.job.take() else { return };
    let s = &mut w.s;
    match job {
        Job::Start => {
            if !STOP.load(Acquire) && !s.supply().usb && !s.start(false) && s.state() == State::Off
            {
                w.job = Some(Job::Start)
            }
        }
        Job::Rotate => {
            if s.state() == State::Servicing && s.advance() == Step::Wait {
                w.job = Some(Job::Rotate)
            }
        }
        Job::Store(req, mut refusals) => {
            let supply = s.supply();
            // A settings write waits for a dark lamp rather than cut a cue,
            // and for idle optics. Neither counts as a refusal.
            if crate::light::lit() || s.idle().is_none() {
                w.job = Some(Job::Store(req, refusals));
                return;
            }
            // Re-check VBUS inside the granted timeslot, immediately before
            // the operation. A queued request never inherits a stale sample.
            let good = !supply.attached || s.sample(Channel::Usb).is_some_and(|v| s.source.keep(v));
            if good
                && let Some(board) = s.idle()
                && let Some(result) = req.execute(board)
            {
                w.finished = Some(result)
            } else if refusals.refused(now()) {
                OMNIS_STORE.fetch_add(1, Release);
                w.finished = Some(false)
            } else {
                w.job = Some(Job::Store(req, refusals))
            }
        }
    }
}

// The MPSL ABI requires this result to outlive the callback. Only an END
// action is returned. The union's inactive request pointer is never read.
static mut END_SLOT: mpsl_timeslot_signal_return_param_t = mpsl_timeslot_signal_return_param_t {
    callback_action: MPSL_TIMESLOT_SIGNAL_ACTION_END as u8,
    params: mpsl_timeslot_signal_return_param_t__bindgen_ty_1 {
        request: mpsl_timeslot_signal_return_param_t__bindgen_ty_1__bindgen_ty_1 {
            p_next: null_mut(),
        },
    },
};
unsafe extern "C" fn callback(_: u8, signal: u32) -> *mut mpsl_timeslot_signal_return_param_t {
    match signal {
        MPSL_TIMESLOT_SIGNAL_START => {
            let mut deferred = false;
            if let Some(w) = take() {
                begin_window();
                perform(w);
                deferred = w.job.is_some();
                end_window();
                release(w);
                RETURNED.store(true, Release);
                // TIMER0 is above the MPSL critical-section ceiling. Defer
                // waking the executor to an application interrupt.
                interrupt::GPIOTE.pend();
            }
            policy(|p| p.completed(now(), deferred));
            &raw mut END_SLOT
        }
        MPSL_TIMESLOT_SIGNAL_CANCELLED | MPSL_TIMESLOT_SIGNAL_BLOCKED => {
            // Re-request from thread mode. A synchronous BLOCKED callback
            // must never re-enter an outstanding mutable borrow.
            policy(SlotPolicy::denied);
            BUSY.store(false, Release);
            null_mut()
        }
        MPSL_TIMESLOT_SIGNAL_SESSION_IDLE => {
            BUSY.store(false, Release);
            null_mut()
        }
        MPSL_TIMESLOT_SIGNAL_OVERSTAYED => panic!("flash slot overrun"),
        _ => null_mut(),
    }
}

#[embassy_executor::task]
pub async fn scheduler() {
    let mut session = 0u8;
    // MPSL was initialized with one SessionMem. This task is its only API
    // caller. Requests are copied by MPSL and the session stays open.
    assert_eq!(
        unsafe { mpsl_timeslot_session_open(Some(callback), &mut session) },
        0
    );
    let mut request = mpsl_timeslot_request_t {
        request_type: MPSL_TIMESLOT_REQ_TYPE_EARLIEST as u8,
        params: mpsl_timeslot_request_t__bindgen_ty_1 {
            earliest: mpsl_timeslot_request_earliest_t {
                hfclk: MPSL_TIMESLOT_HFCLK_CFG_XTAL_GUARANTEED as u8,
                priority: MPSL_TIMESLOT_PRIORITY_NORMAL as u8,
                length_us: 3200,
                timeout_us: 30000,
            },
        },
    };
    loop {
        // The thread executor also runs during USB suspend, independently
        // of the transport and matrix tasks.
        THREAD_TICK.fetch_add(1, Release);
        let queued = QUEUED.load(Acquire);
        let mut wait_ms = if queued { 1 } else { 10 };
        if queued && !BUSY.load(Acquire) {
            if let Some(priority) = policy(|p| p.request(now())) {
                request.params.earliest.priority = match priority {
                    Priority::Normal => MPSL_TIMESLOT_PRIORITY_NORMAL as u8,
                    Priority::High => MPSL_TIMESLOT_PRIORITY_HIGH as u8,
                };
                BUSY.store(true, Release);
                if unsafe { mpsl_timeslot_request(session, &request) } != 0 {
                    BUSY.store(false, Release);
                    wait_ms = 40;
                }
            } else {
                wait_ms = 10;
            }
        }
        Timer::after_millis(wait_ms).await
    }
}
