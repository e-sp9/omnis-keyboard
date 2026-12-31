//! SHA-256 against FIPS 180-4 and Python's `hashlib`.
use omnis_core::digest::{number, sha256};

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

#[test]
fn the_digests_are_those_of_the_standard() {
    for (message, digest) in [
        (
            "",
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
        ),
        (
            "abc",
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
        ),
        (
            "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq",
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1",
        ),
        (
            &"a".repeat(1_000_000),
            "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0",
        ),
    ] {
        assert_eq!(hex(&sha256(message.as_bytes())), digest)
    }
    // Every length around the ends of the blocks: the digest of all these
    // digests, one after the other.
    let all: Vec<u8> = (0..=200_usize)
        .flat_map(|n| sha256(&(0..n).map(|i| (i * 7 + n) as u8).collect::<Vec<_>>()))
        .collect();
    assert_eq!(
        hex(&sha256(&all)),
        "e673d33f6940a6d3856d0d305fd88363ae0ba3b96e2411d8ddd5e0dd443f4525"
    )
}

#[test]
fn a_number_is_the_start_of_the_digest_and_depends_on_its_purpose() {
    let secret: [u8; 16] = core::array::from_fn(|i| i as u8);
    let one: [u8; 7] = number(b"Omnis pairing v1", &secret);
    assert_eq!(hex(&one), "2982445cf27a4b");
    let whole: [u8; 32] = number(b"Omnis pairing v1", &secret);
    let all = [&b"Omnis pairing v1"[..], &secret].concat();
    assert_eq!(whole, sha256(&all));
    let other: [u8; 7] = number(b"Omnis Studio id1", &secret);
    assert_ne!(one, other)
}
