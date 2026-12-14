use omnis_core::schedule::{Pending, Priority, SlotPolicy, Stall};

#[test]
fn high_priority_until_granted_and_backoff_only_on_deferral() {
    let mut slots = SlotPolicy::NEW;
    assert_eq!(slots.request(0), Some(Priority::Normal));
    for _ in 0..3 {
        slots.denied();
        assert_eq!(slots.request(1), Some(Priority::High))
    }
    slots.completed(10, false);
    assert_eq!(slots.request(11), Some(Priority::Normal));
    slots.denied();
    slots.completed(u32::MAX - 999, true);
    assert_eq!(slots.request(38_999), None);
    assert_eq!(slots.request(39_000), Some(Priority::Normal));
}

#[test]
fn stall_reports_job_and_clears_on_progress() {
    let mut stall = Stall::default();
    for job in [Pending::Start, Pending::Store, Pending::Rotate] {
        assert_eq!(stall.observe(Some(job), u32::MAX - 99), 0);
        assert_eq!(stall.observe(Some(job), 4_999_899), 0);
        assert_eq!(stall.observe(Some(job), 4_999_900), job as u32);
        assert_eq!(stall.observe(None, 4_999_901), 0);
        assert_eq!(stall.observe(Some(job), 4_999_901), 0);
    }
}
