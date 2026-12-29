//! Regression tests for delayed pin writes, ADC acquisition intervals and
//! supply changes. A timestamp can be one tick early even without an ISR.
use omnis_core::{light::*, power::Reading};

const T: u64 = 1_000_000;
const GEN: u32 = 73;

fn sample(kind: Measurement, mv: u16, at: u64) -> Sample {
    Sample {
        kind,
        mv: Some(Reading::mv(mv)),
        sampled_start_us: at,
        sampled_end_us: at + 100,
        supply_gen: GEN,
    }
}

fn permit(reading: Sample) -> Permit {
    Permit {
        sample: Some(reading),
        supply_gen: GEN,
        ..Permit::default()
    }
}

#[test]
fn only_a_reading_taken_for_the_lamp_permits_light() {
    for (mv, ok) in [(FAINT_MV - 1, false), (FAINT_MV, true), (1500, true)] {
        for kind in [Measurement::Rest, Measurement::Periodic, Measurement::Light] {
            let p = permit(sample(kind, mv, T));
            assert_eq!(
                p.allows(T + 100),
                ok && kind == Measurement::Light,
                "{kind:?} {mv}"
            );
        }
    }
    // No reading, or a failed one.
    let good = permit(sample(Measurement::Light, 1500, T));
    let none = Permit {
        sample: None,
        ..good
    };
    let failed = permit(Sample {
        mv: None,
        ..good.sample.unwrap()
    });
    assert!(!none.allows(T + 100) && !failed.allows(T + 100));
}

#[test]
fn any_single_reason_forbids_light() {
    let good = permit(sample(Measurement::Light, 1300, T));
    assert!(good.allows(T + 100));
    for bad in [
        Permit { usb: true, ..good },
        Permit { low: true, ..good },
        Permit { held: true, ..good },
        Permit { dead: true, ..good },
        Permit {
            suspended: true,
            ..good
        },
        Permit {
            transition: true,
            ..good
        },
    ] {
        assert!(!bad.allows(T + 100), "{bad:?}");
    }
}

#[test]
fn the_bench_lights_on_usb_only() {
    // It runs with a probe of fixed 3.3 V signals, never on the cell. So no
    // reading of the cell counts, and none lets it light on battery.
    let good = Permit {
        bench: true,
        usb: true,
        supply_gen: GEN,
        ..Permit::default()
    };
    assert!(good.allows(T));
    let cell = Some(sample(Measurement::Light, 1500, T));
    for sample in [None, cell] {
        for usb in [false, true] {
            let p = Permit {
                sample,
                usb,
                ..good
            };
            assert_eq!(p.allows(T + 100), usb);
            // The normal image is the exact opposite.
            let normal = Permit { bench: false, ..p };
            assert_eq!(normal.allows(T + 100), !usb && sample.is_some());
        }
    }
    for bad in [
        Permit { low: true, ..good },
        Permit { held: true, ..good },
        Permit { dead: true, ..good },
        Permit {
            suspended: true,
            ..good
        },
        Permit {
            transition: true,
            ..good
        },
    ] {
        assert!(!bad.allows(T), "{bad:?}");
    }
}

#[test]
fn renewed_eligibility_needs_a_complete_acquisition_in_one_generation() {
    let s = sample(Measurement::Light, 1300, T);
    let fresh = permit(s);
    assert!(fresh.allows(T + 100) && !fresh.allows(T + 99));
    assert!(
        !Sample {
            sampled_end_us: T - 1,
            ..s
        }
        .current(T + 100, GEN)
    );
    // A supply IRQ during DMA, after the previous level check, or while
    // publishing, including a brief unplug and replug.
    for change in [1, 2] {
        let irq = Permit {
            supply_gen: GEN + change,
            ..fresh
        };
        assert!(!irq.allows(T + 100));
        let after = Sample {
            supply_gen: GEN + change,
            ..sample(Measurement::Light, 1300, T + 110)
        };
        assert!(
            Permit {
                sample: Some(after),
                ..irq
            }
            .allows(T + 210)
        );
    }
}

#[test]
fn a_failed_start_commits_nothing_and_counts_the_wait_from_its_end() {
    let mut seq = Sequencer::new(0);
    let step = seq.drive(T, 50, true, |cycles| {
        assert_eq!(cycles, 50);
        (false, T + 500)
    });
    assert!(!step.shown && step.cycles == 0 && !seq.lit());
    let wait = guarded(RESTART_AFTER_LIGHT_US);
    let mut at = |now| seq.drive(now, 50, true, |_| (true, now)).cycles;
    assert_eq!(at(T + 500 + wait - 1), 0);
    assert_eq!(at(T + 500 + wait), 50);
}

#[test]
fn both_edges_count_from_the_end_of_the_write() {
    let mut seq = Sequencer::new(0);
    seq.drive(T, 50, true, |_| (true, T + 500));
    assert_eq!(seq, Sequencer::Lit { rise: T + 500 });
    // A change of brightness moves neither.
    seq.drive(T + 900, 20, true, |_| (true, T + 950));
    assert_eq!(seq, Sequencer::Lit { rise: T + 500 });
    seq.drive(2 * T, 0, true, |_| (true, 2 * T + 12));
    assert_eq!(seq, Sequencer::Dark { fell: 2 * T + 12 });
}

#[test]
fn falling_edge_after_watch_snapshot_never_retires_the_optical_wait() {
    for now in [50_000, u64::from(u32::MAX) - 2] {
        let fell = now + 31;
        assert_eq!(dark_elapsed(now, fell), 0);
        for elapsed in [0, 31, 349_999, 350_000, guarded(350_000) - 1] {
            assert!(dark_elapsed(fell + elapsed, fell) < OPTICAL_AFTER_LIGHT_US)
        }
        assert_eq!(
            dark_elapsed(fell + guarded(350_000), fell),
            OPTICAL_AFTER_LIGHT_US
        );
    }
}

fn left() -> Light {
    Light::new(
        false,
        Boot {
            reset: Reset::Fault,
            lit: false,
            usb: false,
            mv: Some(1149),
        },
    )
}

#[test]
fn low_cache_does_not_drop_profile_and_an_old_answer_cannot_start_its_replacement() {
    let mut l = left();
    l.pressed(Key::Profile, 2010);
    l.link(
        Link {
            profile: 1,
            ..Link::START
        },
        2010,
    );
    assert!(l.poll(2010).level == 0);
    let id = l.request_id().unwrap();
    l.cell(Some(1300), Some(id));
    assert!(l.poll(2011).level > 0);
    let mut l = left();
    for profile in [1, 2] {
        l.pressed(Key::Profile, 2010);
        l.link(
            Link {
                profile,
                ..Link::START
            },
            2010,
        );
        assert!(l.poll(2010).level == 0);
    }
    let next = l.request_id().unwrap();
    assert_ne!(id, next);
    l.cell(Some(1300), Some(id));
    assert!(l.poll(2011).level == 0);
    l.cell(Some(1149), Some(next));
    assert!(l.poll(2012).level == 0 && !l.wants_cell());
}

#[test]
fn disconnect_ends_the_peer_flash_and_remaining_blinks() {
    let show = |l: &mut Light, t| {
        assert_eq!(l.poll(t).level, 0);
        l.cell(Some(1300), l.request_id());
        l.poll(t).level
    };
    let mut l = left();
    l.peer_battery(true);
    assert_eq!(show(&mut l, 2000), DIM);
    l.peer_battery(false);
    for t in [2050, 2120, 2520, 3000, 3080, 602000] {
        assert!(l.poll(t).level == 0 && !l.showing_peer())
    }
    l.peer_battery(true);
    assert_eq!(show(&mut l, 602001), DIM);
}
