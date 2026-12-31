//! SHA-256 (FIPS 180-4). Numbers that tell one thing from another go through
//! it where nobody should get back to the thing itself.

const START: [u32; 8] = [
    0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
];
const ROUNDS: [u32; 64] = [
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
];

pub fn sha256(message: &[u8]) -> [u8; 32] {
    let len = message.len();
    let end = (len + 9).next_multiple_of(64);
    let bits = (len as u64 * 8).to_be_bytes();
    let byte = |i: usize| match message.get(i) {
        Some(&b) => b,
        None if i == len => 0x80,
        None => (i + 8).checked_sub(end).map_or(0, |at| bits[at]),
    };
    let mut state = START;
    for block in (0..end).step_by(64) {
        let mut w = [0_u32; 64];
        for i in 0..64 {
            w[i] = if i < 16 {
                u32::from_be_bytes(core::array::from_fn(|j| byte(block + 4 * i + j)))
            } else {
                let (a, b) = (w[i - 15], w[i - 2]);
                let a = a.rotate_right(7) ^ a.rotate_right(18) ^ a >> 3;
                let b = b.rotate_right(17) ^ b.rotate_right(19) ^ b >> 10;
                { w[i - 16].wrapping_add(a) }
                    .wrapping_add(w[i - 7])
                    .wrapping_add(b)
            }
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = state;
        for (round, w) in ROUNDS.into_iter().zip(w) {
            let mixed = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let one = { h.wrapping_add(mixed).wrapping_add(e & f ^ !e & g) }
                .wrapping_add(round)
                .wrapping_add(w);
            let mixed = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let two = mixed.wrapping_add(a & b ^ a & c ^ b & c);
            (h, g, f, e) = (g, f, e, d.wrapping_add(one));
            (d, c, b, a) = (c, b, a, one.wrapping_add(two))
        }
        // This sum is what cannot be undone.
        for (to, new) in state.iter_mut().zip([a, b, c, d, e, f, g, h]) {
            *to = to.wrapping_add(new)
        }
    }
    let mut out = [0; 32];
    for (to, word) in out.as_chunks_mut::<4>().0.iter_mut().zip(state) {
        *to = word.to_be_bytes()
    }
    out
}

/// A number for this secret, the same every time. `what` is the name of its
/// purpose, so that the numbers of one secret for two purposes have nothing
/// in common.
pub fn number<const N: usize>(what: &[u8; 16], secret: &[u8]) -> [u8; N] {
    const { assert!(N <= 32) };
    let mut all = [0; 32];
    all[..16].copy_from_slice(what);
    all[16..][..secret.len()].copy_from_slice(secret);
    let digest = sha256(&all[..16 + secret.len()]);
    core::array::from_fn(|i| digest[i])
}
