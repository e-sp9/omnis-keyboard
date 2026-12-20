use omnis_core::schedule::*;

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

#[test]
fn refused_store_gives_up_after_two_seconds_and_three_refusals() {
    // Refusals 40 ms apart, the slot policy's shortest spacing, end at the
    // count limit, 50 refusals or 1.96 s. Slower ones end at 2 s. Both
    // across a wrap.
    let start = u32::MAX - 500_000;
    let ends = |step: u32| {
        let mut r = Refusals::default();
        (0u32..)
            .map(|n| (n + 1, start.wrapping_add(n * step)))
            .find(|&(_, now)| r.refused(now))
            .map(|(n, now)| (n, now.wrapping_sub(start)))
            .unwrap()
    };
    assert_eq!(ends(40_000), (u32::from(STORE_REFUSED_MAX), 1_960_000));
    assert_eq!(ends(100_000), (21, STORE_REFUSED_US));
    assert_eq!(ends(1_000_000), (3, STORE_REFUSED_US));
    // Two refusals far apart are not enough, the third one is.
    let mut r = Refusals::default();
    assert!(!r.refused(0));
    assert!(!r.refused(10_000_000));
    assert!(r.refused(10_000_001));
    // Refusals in a burst stop at the count limit.
    let mut r = Refusals::default();
    for i in 1..u32::from(STORE_REFUSED_MAX) {
        assert!(!r.refused(i));
    }
    assert!(r.refused(STORE_REFUSED_MAX.into()));
    // A new request starts from nothing.
    assert!(!Refusals::default().refused(0));
    assert_eq!(
        (STORE_REFUSED_US, STORE_REFUSED_MIN, STORE_REFUSED_MAX),
        (2_000_000, 3, 50)
    );
}
