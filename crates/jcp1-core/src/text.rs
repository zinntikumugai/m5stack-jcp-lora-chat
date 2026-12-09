//! Text rules (spec section 5).
//!
//! JCP text is single-line ASCII: bytes 0x20..=0x7E only, no control
//! characters, no non-ASCII. Input paths (on-device editor, serial
//! console) sanitise through here so the rule lives in exactly one
//! place, and the send path sanitises again as a final guard.

use crate::frame::{AUTH_TAG_LEN, MAX_PAYLOAD_LEN};

/// Maximum text payload of one frame, unencrypted: 117 bytes.
pub const MAX_TEXT_LEN: usize = MAX_PAYLOAD_LEN;
/// Maximum text payload of one frame, encrypted: the auth tag
/// takes 8 of the payload bytes, leaving 109.
pub const MAX_TEXT_LEN_ENCRYPTED: usize = MAX_PAYLOAD_LEN - AUTH_TAG_LEN;

/// The payload budget for a message, given whether it will be
/// encrypted.
pub fn max_text_len(encrypted: bool) -> usize {
    if encrypted {
        MAX_TEXT_LEN_ENCRYPTED
    } else {
        MAX_TEXT_LEN
    }
}

/// Copy `input` into `out`, keeping only printable ASCII
/// (0x20..=0x7E) and stopping when `out` is full. Returns the number
/// of bytes written. Non-ASCII and control bytes are dropped, never
/// escaped (spec section 5).
pub fn sanitize_ascii(input: &[u8], out: &mut [u8]) -> usize {
    let mut n = 0;
    for &b in input {
        if n >= out.len() {
            break;
        }
        if (0x20..=0x7E).contains(&b) {
            out[n] = b;
            n += 1;
        }
    }
    n
}

/// True if `b` may appear in JCP text at all.
pub fn is_text_byte(b: u8) -> bool {
    (0x20..=0x7E).contains(&b)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sanitize_drops_controls_and_non_ascii() {
        let mut out = [0u8; 32];
        // "hi\x07 \xe3\x81\x82there\n" -> "hi there"
        let input = b"hi\x07 \xe3\x81\x82there\n";
        let n = sanitize_ascii(input, &mut out);
        assert_eq!(&out[..n], b"hi there");
    }

    #[test]
    fn sanitize_clamps_to_output() {
        let mut out = [0u8; 4];
        let n = sanitize_ascii(b"abcdefgh", &mut out);
        assert_eq!(n, 4);
        assert_eq!(&out, b"abcd");
    }

    #[test]
    fn length_limits() {
        assert_eq!(max_text_len(false), 117);
        assert_eq!(max_text_len(true), 109);
        assert!(is_text_byte(b' '));
        assert!(is_text_byte(b'~'));
        assert!(!is_text_byte(0x7F));
        assert!(!is_text_byte(b'\n'));
    }
}
