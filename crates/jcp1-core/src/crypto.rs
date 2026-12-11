//! Group-key encryption (spec section 8, as pinned by the ADV app
//! design doc section 9 and the SPEC section 8 amendment).
//!
//! AES-128-GCM with an 8-byte truncated auth tag, carried in the
//! frame's AuthTag field. The nonce is `Src || Seq (LE) || 0 x 7`,
//! unique as long as Seq never rewinds for a node ID (the Seq
//! persistence rules) and node IDs are unique in the group. The
//! 11-byte plaintext frame header is the GCM additional
//! authenticated data (SPEC 8.1), so Dst/Type/Flags/PayLen cannot
//! be altered without failing the tag.
//!
//! The key is derived from a passphrase with PBKDF2-HMAC-SHA256
//! (decision D1): salt `JCP-GROUP-KEY-v1`, 100 000 iterations,
//! 32-byte output, key = first 16 bytes. Only the derived key is
//! ever stored; the passphrase itself is never stored, logged or
//! transmitted.
//!
//! Dependencies: `aes-gcm` and `pbkdf2`/`sha2` (RustCrypto, no_std).
//! SPEC Part 2 section 1 mandates the shared RustCrypto
//! implementation across ADV / Core2 / Zero and forbids mbedTLS;
//! that is the recorded justification for jcp1-core having
//! dependencies at all (AGENTS.md code rules). The in-place
//! detached-tag API is used so this module needs no allocator.
//!
//! Truncated tags: `aes-gcm` seals its TagSize parameter to
//! 12..=16 bytes, but the JCP wire format carries 8. Per NIST
//! SP 800-38D section 5.2.1.2, a truncated tag is the leftmost
//! bytes of the full tag, so encryption runs the standard
//! full-tag cipher and keeps the first 8 bytes. For decryption,
//! the full tag is recomputed over the received ciphertext with
//! GHASH (the `ghash` crate, same RustCrypto ecosystem) and its
//! first 8 bytes are compared against the received tag in
//! constant time; the decryption itself is then performed by
//! `aes-gcm` with the recomputed tag, so a GHASH mistake here
//! fails closed (decryption error), never open.

use aes_gcm::aead::generic_array::GenericArray;
use aes_gcm::aead::{AeadInPlace, KeyInit};
use aes_gcm::aes::cipher::BlockEncrypt;
use aes_gcm::aes::Aes128;
use aes_gcm::{Aes128Gcm, Key};
use ghash::universal_hash::UniversalHash;
use ghash::GHash;

use crate::frame::AUTH_TAG_LEN;

/// PBKDF2 salt (protocol constant; changing it changes every key).
pub const KDF_SALT: &[u8] = b"JCP-GROUP-KEY-v1";
/// PBKDF2-HMAC-SHA256 iteration count.
pub const KDF_ITERATIONS: u32 = 100_000;

/// Derived key length: the PBKDF2 output is 32 bytes, the
/// AES-128 key is its first 16.
pub const KEY_LEN: usize = 16;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum CryptoError {
    /// GCM tag verification failed (wrong key or corrupt frame).
    AuthFailed,
}

/// Derive the group key from a passphrase. Runs once per key
/// change, never per frame.
pub fn derive_key(passphrase: &[u8]) -> [u8; KEY_LEN] {
    let mut derived = [0u8; 32];
    pbkdf2::pbkdf2_hmac::<sha2::Sha256>(passphrase, KDF_SALT, KDF_ITERATIONS, &mut derived);
    let mut key = [0u8; KEY_LEN];
    key.copy_from_slice(&derived[..KEY_LEN]);
    key
}

/// Resumable PBKDF2-HMAC-SHA256 with the [`derive_key`] parameters,
/// for platforms that must not block for the whole derivation (on
/// the ESP32-S3 100 000 iterations take about 10 s, longer than the
/// task watchdog allows). Call [`KeyDerivation::step`] repeatedly
/// with a bounded iteration budget; it returns the key when done.
/// Produces exactly the same key as [`derive_key`] (host-tested).
///
/// The derived key is 32 bytes = one SHA-256 block, so PBKDF2 has a
/// single block: T = U1 ^ U2 ^ ... ^ Uc, U1 = HMAC(P, salt || 1),
/// Ui = HMAC(P, Ui-1). The passphrase is consumed by `new` (only the
/// keyed HMAC state is kept).
pub struct KeyDerivation {
    mac: hmac::Hmac<sha2::Sha256>,
    u: [u8; 32],
    t: [u8; 32],
    done: u32,
}

impl KeyDerivation {
    pub fn new(passphrase: &[u8]) -> Self {
        use hmac::Mac;
        let mac = <hmac::Hmac<sha2::Sha256> as Mac>::new_from_slice(passphrase)
            .expect("HMAC accepts any key length");
        let mut m = mac.clone();
        m.update(KDF_SALT);
        m.update(&1u32.to_be_bytes());
        let mut u = [0u8; 32];
        u.copy_from_slice(&m.finalize().into_bytes());
        Self { mac, u, t: u, done: 1 }
    }

    /// Run up to `max_iterations` more iterations. Returns the key
    /// once all [`KDF_ITERATIONS`] are done (and keeps returning it).
    pub fn step(&mut self, max_iterations: u32) -> Option<[u8; KEY_LEN]> {
        use hmac::Mac;
        let mut n = 0;
        while self.done < KDF_ITERATIONS && n < max_iterations {
            let mut m = self.mac.clone();
            m.update(&self.u);
            self.u.copy_from_slice(&m.finalize().into_bytes());
            for (t, u) in self.t.iter_mut().zip(self.u.iter()) {
                *t ^= *u;
            }
            self.done += 1;
            n += 1;
        }
        if self.done < KDF_ITERATIONS {
            return None;
        }
        let mut key = [0u8; KEY_LEN];
        key.copy_from_slice(&self.t[..KEY_LEN]);
        Some(key)
    }

    /// Iterations completed so far (for progress display).
    pub fn progress(&self) -> u32 {
        self.done
    }
}

/// The 12-byte GCM nonce for a frame: Src (1) || Seq LE (4) ||
/// zero padding (7).
pub fn nonce(src: u8, seq: u32) -> [u8; 12] {
    let mut n = [0u8; 12];
    n[0] = src;
    n[1..5].copy_from_slice(&seq.to_le_bytes());
    n
}

/// Encrypt `buf` in place under the group key, authenticating
/// `aad` (the frame header) alongside it; returns the truncated
/// (8-byte) auth tag to place in the frame's AuthTag field.
pub fn encrypt(
    key: &[u8; KEY_LEN],
    src: u8,
    seq: u32,
    aad: &[u8],
    buf: &mut [u8],
) -> Result<[u8; AUTH_TAG_LEN], CryptoError> {
    let cipher = Aes128Gcm::new(Key::<Aes128Gcm>::from_slice(key));
    let nonce_bytes = nonce(src, seq);
    let full_tag = cipher
        .encrypt_in_place_detached(GenericArray::from_slice(&nonce_bytes), aad, buf)
        .map_err(|_| CryptoError::AuthFailed)?;
    let mut out = [0u8; AUTH_TAG_LEN];
    out.copy_from_slice(&full_tag[..AUTH_TAG_LEN]);
    Ok(out)
}

/// The full 16-byte GCM tag over `aad` and `ciphertext`,
/// recomputed with GHASH per SP 800-38D section 7:
/// `T = GHASH_H(AAD || pad || C || pad || lens) XOR E_K(J0)`,
/// with H = E_K(0) and J0 = nonce || 1.
fn full_tag(
    key: &[u8; KEY_LEN],
    src: u8,
    seq: u32,
    aad: &[u8],
    ciphertext: &[u8],
) -> [u8; 16] {
    let aes = Aes128::new(GenericArray::from_slice(key));
    // H = E_K(0^128)
    let mut h = GenericArray::clone_from_slice(&[0u8; 16]);
    aes.encrypt_block(&mut h);
    let mut g = GHash::new(&h);
    g.update_padded(aad);
    g.update_padded(ciphertext);
    let mut len_block = [0u8; 16];
    len_block[..8].copy_from_slice(&(aad.len() as u64 * 8).to_be_bytes());
    len_block[8..16].copy_from_slice(&(ciphertext.len() as u64 * 8).to_be_bytes());
    let len_ga = GenericArray::clone_from_slice(&len_block);
    g.update(core::slice::from_ref(&len_ga));
    let hashed = g.finalize();
    // Mask with E_K(J0), J0 = nonce || 0x00000001.
    let nonce_bytes = nonce(src, seq);
    let mut j0 = [0u8; 16];
    j0[..12].copy_from_slice(&nonce_bytes);
    j0[15] = 1;
    let mut mask = GenericArray::clone_from_slice(&j0);
    aes.encrypt_block(&mut mask);
    let mut tag = [0u8; 16];
    for i in 0..16 {
        tag[i] = hashed[i] ^ mask[i];
    }
    tag
}

/// Constant-time equality for tag comparison.
fn ct_eq(a: &[u8], b: &[u8]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut acc = 0u8;
    for i in 0..a.len() {
        acc |= a[i] ^ b[i];
    }
    acc == 0
}

/// Decrypt `buf` in place, verifying the truncated auth tag over
/// `aad` (the received frame header) and the ciphertext.
/// On failure the buffer contents are unspecified and must be
/// discarded by the caller (the frame is reported as
/// undecryptable, never displayed).
pub fn decrypt(
    key: &[u8; KEY_LEN],
    src: u8,
    seq: u32,
    aad: &[u8],
    buf: &mut [u8],
    tag: &[u8; AUTH_TAG_LEN],
) -> Result<(), CryptoError> {
    let expected = full_tag(key, src, seq, aad, buf);
    if !ct_eq(&expected[..AUTH_TAG_LEN], tag) {
        return Err(CryptoError::AuthFailed);
    }
    let cipher = Aes128Gcm::new(Key::<Aes128Gcm>::from_slice(key));
    let nonce_bytes = nonce(src, seq);
    cipher
        .decrypt_in_place_detached(
            GenericArray::from_slice(&nonce_bytes),
            aad,
            buf,
            GenericArray::from_slice(&expected),
        )
        .map_err(|_| CryptoError::AuthFailed)
}

#[cfg(test)]
mod tests {
    use super::*;

    // The expected values below were computed independently of
    // this implementation (Python hashlib.pbkdf2_hmac +
    // cryptography AESGCM) so the test pins the wire behaviour,
    // not just self-consistency.

    #[test]
    fn kdf_matches_independent_vector() {
        let key = derive_key(b"correct horse battery staple");
        assert_eq!(
            key,
            [
                0x50, 0xcc, 0x8c, 0x30, 0x3b, 0x39, 0x4c, 0xb2, 0xd4, 0x3a, 0xc7, 0x74, 0x9c,
                0xae, 0xb8, 0x9b
            ]
        );
        // Deterministic, and a different passphrase gives a
        // different key.
        assert_eq!(derive_key(b"correct horse battery staple"), key);
        assert_ne!(derive_key(b"correct horse battery staple!"), key);
    }

    #[test]
    fn resumable_kdf_matches_derive_key() {
        for pass in [&b"correct horse battery staple"[..], b"p", b""] {
            let mut job = KeyDerivation::new(pass);
            let mut key = None;
            let mut calls = 0;
            while key.is_none() {
                key = job.step(7_777);
                calls += 1;
            }
            assert_eq!(key.unwrap(), derive_key(pass));
            assert_eq!(calls, KDF_ITERATIONS.div_ceil(7_777));
            assert_eq!(job.progress(), KDF_ITERATIONS);
        }
    }

    #[test]
    fn nonce_layout() {
        assert_eq!(
            nonce(3, 0x0102_0304),
            [3, 0x04, 0x03, 0x02, 0x01, 0, 0, 0, 0, 0, 0, 0]
        );
    }

    #[test]
    fn encrypt_matches_independent_vector() {
        let key = derive_key(b"correct horse battery staple");
        // AAD = the 11-byte frame header of the v1.json vector.
        let hdr = [0x4a, 0x43, 0x11, 0x02, 0x03, 0xff, 0x04, 0x03, 0x02, 0x01, 0x15];
        let mut buf = *b"hello encrypted world";
        let tag = encrypt(&key, 3, 0x0102_0304, &hdr, &mut buf).unwrap();
        let expected_ct: [u8; 21] = [
            0x97, 0x1b, 0x97, 0x3d, 0x79, 0x3c, 0x1b, 0x8b, 0xbd, 0x18, 0x1a, 0x0f, 0x52, 0x47,
            0xa8, 0x4d, 0xdd, 0x66, 0x28, 0x24, 0xf1,
        ];
        assert_eq!(buf, expected_ct);
        assert_eq!(tag, [0x27, 0xf1, 0xf3, 0x2d, 0xef, 0xa7, 0x56, 0x62]);
        // And it decrypts back.
        decrypt(&key, 3, 0x0102_0304, &hdr, &mut buf, &tag).unwrap();
        assert_eq!(&buf, b"hello encrypted world");
    }

    #[test]
    fn decrypt_rejects_wrong_key_and_tampering() {
        let key = derive_key(b"group passphrase");
        let mut buf = *b"secret text";
        let hdr = *b"header-bytes";
        let tag = encrypt(&key, 9, 7, &hdr, &mut buf).unwrap();
        // Wrong key.
        let wrong = derive_key(b"other passphrase");
        let mut b2 = buf;
        assert_eq!(
            decrypt(&wrong, 9, 7, &hdr, &mut b2, &tag),
            Err(CryptoError::AuthFailed)
        );
        // Tampered ciphertext.
        let mut b3 = buf;
        b3[0] ^= 1;
        assert_eq!(
            decrypt(&key, 9, 7, &hdr, &mut b3, &tag),
            Err(CryptoError::AuthFailed)
        );
        // Tampered tag.
        let mut bad_tag = tag;
        bad_tag[7] ^= 1;
        let mut b5 = buf;
        assert_eq!(
            decrypt(&key, 9, 7, &hdr, &mut b5, &bad_tag),
            Err(CryptoError::AuthFailed)
        );
        // Wrong Seq (nonce mismatch).
        let mut b4 = buf;
        assert_eq!(
            decrypt(&key, 9, 8, &hdr, &mut b4, &tag),
            Err(CryptoError::AuthFailed)
        );
        // Tampered header (AAD), e.g. a flipped Dst or Flags byte.
        let mut b6 = buf;
        let mut bad_hdr = hdr;
        bad_hdr[5] ^= 1;
        assert_eq!(
            decrypt(&key, 9, 7, &bad_hdr, &mut b6, &tag),
            Err(CryptoError::AuthFailed)
        );
    }

    #[test]
    fn empty_and_max_payloads_round_trip() {
        let key = derive_key(b"p");
        let mut empty: [u8; 0] = [];
        let tag = encrypt(&key, 1, 0, &[1, 2, 3], &mut empty).unwrap();
        decrypt(&key, 1, 0, &[1, 2, 3], &mut empty, &tag).unwrap();
        let mut big = [0xABu8; 109];
        let tag = encrypt(&key, 254, u32::MAX, &[0xEE; 11], &mut big).unwrap();
        decrypt(&key, 254, u32::MAX, &[0xEE; 11], &mut big, &tag).unwrap();
        assert_eq!(big, [0xABu8; 109]);
    }
}
