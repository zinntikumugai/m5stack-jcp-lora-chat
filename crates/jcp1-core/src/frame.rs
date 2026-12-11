//! JCP frame codec (spec section 4).
//!
//! Layout (little endian):
//! ```text
//! offset  size  field
//! 0       2     Magic "JC" (0x4A 0x43)
//! 2       1     Ver (high nibble, =1) | Type (low nibble)
//! 3       1     Flags (bit0 ACK_REQ, bit1 ENCRYPTED, rest reserved = 0)
//! 4       1     Src node id (1..=254)
//! 5       1     Dst node id (0xFF = broadcast)
//! 6       4     Seq (u32, per-sender, monotonically increasing)
//! 10      1     Payload length
//! 11      N     Payload
//! 11+N    8     Auth tag (only when ENCRYPTED flag is set)
//! ```

pub const MAGIC: [u8; 2] = [0x4A, 0x43];
pub const PROTOCOL_VERSION: u8 = 1;
pub const HEADER_LEN: usize = 11;
pub const AUTH_TAG_LEN: usize = 8;
pub const MAX_FRAME_LEN: usize = 128;
pub const MAX_PAYLOAD_LEN: usize = MAX_FRAME_LEN - HEADER_LEN;

pub const FLAG_ACK_REQ: u8 = 0x01;
pub const FLAG_ENCRYPTED: u8 = 0x02;
/// Every flag bit v1 defines; the rest are reserved and must be 0
/// (SPEC section 4: bit2 fragment and bits 3-7 are reserved).
pub const FLAGS_DEFINED: u8 = FLAG_ACK_REQ | FLAG_ENCRYPTED;

pub const BROADCAST: u8 = 0xFF;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum FrameType {
    Chat = 1,
    Dm = 2,
    Ack = 3,
    Ping = 4,
    Pong = 5,
    Hello = 6,
}

impl FrameType {
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::Chat),
            2 => Some(Self::Dm),
            3 => Some(Self::Ack),
            4 => Some(Self::Ping),
            5 => Some(Self::Pong),
            6 => Some(Self::Hello),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Error {
    BufferTooSmall,
    PayloadTooLong,
    BadMagic,
    BadVersion,
    BadFrameType,
    LengthMismatch,
    ReservedFlags,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Frame<'a> {
    pub frame_type: FrameType,
    pub flags: u8,
    pub src: u8,
    pub dst: u8,
    pub seq: u32,
    pub payload: &'a [u8],
}

impl<'a> Frame<'a> {
    /// Total on-air frame length for this frame (header + payload + tag).
    pub fn wire_len(&self) -> usize {
        let tag = if self.flags & FLAG_ENCRYPTED != 0 {
            AUTH_TAG_LEN
        } else {
            0
        };
        HEADER_LEN + self.payload.len() + tag
    }

    /// The 8-byte truncated GCM auth tag carried by an encrypted
    /// frame, extracted from a raw wire buffer. Returns `None` unless
    /// `input` is a well-formed frame (same validation as
    /// [`Frame::decode`]) with the ENCRYPTED flag set.
    ///
    /// Note the encode side of the tag: [`Frame::encode`] reserves
    /// the tag space in the returned length (see [`Frame::wire_len`])
    /// but does not write the tag bytes -- the caller encrypts the
    /// payload in place and then copies the tag into
    /// `out[HEADER_LEN + paylen .. HEADER_LEN + paylen + AUTH_TAG_LEN]`.
    pub fn auth_tag(input: &'a [u8]) -> Option<[u8; AUTH_TAG_LEN]> {
        let f = Self::decode(input).ok()?;
        if f.flags & FLAG_ENCRYPTED == 0 {
            return None;
        }
        let off = HEADER_LEN + f.payload.len();
        let mut tag = [0u8; AUTH_TAG_LEN];
        tag.copy_from_slice(&input[off..off + AUTH_TAG_LEN]);
        Some(tag)
    }

    pub fn encode(&self, out: &mut [u8]) -> Result<usize, Error> {
        if self.payload.len() > MAX_PAYLOAD_LEN {
            return Err(Error::PayloadTooLong);
        }
        if self.flags & !FLAGS_DEFINED != 0 {
            return Err(Error::ReservedFlags);
        }
        let len = self.wire_len();
        if out.len() < len {
            return Err(Error::BufferTooSmall);
        }
        out[0] = MAGIC[0];
        out[1] = MAGIC[1];
        out[2] = (PROTOCOL_VERSION << 4) | (self.frame_type as u8);
        out[3] = self.flags;
        out[4] = self.src;
        out[5] = self.dst;
        out[6..10].copy_from_slice(&self.seq.to_le_bytes());
        out[10] = self.payload.len() as u8;
        out[HEADER_LEN..HEADER_LEN + self.payload.len()].copy_from_slice(self.payload);
        Ok(len)
    }

    pub fn decode(input: &'a [u8]) -> Result<Self, Error> {
        if input.len() < HEADER_LEN {
            return Err(Error::LengthMismatch);
        }
        if input[0] != MAGIC[0] || input[1] != MAGIC[1] {
            return Err(Error::BadMagic);
        }
        if input[2] >> 4 != PROTOCOL_VERSION {
            return Err(Error::BadVersion);
        }
        let frame_type = FrameType::from_u8(input[2] & 0x0F).ok_or(Error::BadFrameType)?;
        let flags = input[3];
        if flags & !FLAGS_DEFINED != 0 {
            return Err(Error::ReservedFlags);
        }
        let paylen = input[10] as usize;
        let tag = if flags & FLAG_ENCRYPTED != 0 {
            AUTH_TAG_LEN
        } else {
            0
        };
        if input.len() != HEADER_LEN + paylen + tag {
            return Err(Error::LengthMismatch);
        }
        Ok(Self {
            frame_type,
            flags,
            src: input[4],
            dst: input[5],
            seq: u32::from_le_bytes([input[6], input[7], input[8], input[9]]),
            payload: &input[HEADER_LEN..HEADER_LEN + paylen],
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_vector_hello_broadcast() {
        // spec/test-vectors/v1.json, case "chat_broadcast_hello"
        let f = Frame {
            frame_type: FrameType::Chat,
            flags: 0,
            src: 1,
            dst: BROADCAST,
            seq: 1,
            payload: b"hello",
        };
        let mut buf = [0u8; MAX_FRAME_LEN];
        let n = f.encode(&mut buf).unwrap();
        let expected: [u8; 16] = [
            0x4A, 0x43, 0x11, 0x00, 0x01, 0xFF, 0x01, 0x00, 0x00, 0x00, 0x05, b'h', b'e', b'l',
            b'l', b'o',
        ];
        assert_eq!(&buf[..n], &expected);
        let d = Frame::decode(&buf[..n]).unwrap();
        assert_eq!(d, f);
    }

    #[test]
    fn test_vector_encrypted_chat() {
        // spec/test-vectors/v1.json, case "chat_broadcast_encrypted".
        // Key and ciphertext were computed independently (Python
        // hashlib + cryptography) from passphrase
        // "correct horse battery staple" under the SPEC section 8
        // rules (PBKDF2-HMAC-SHA256, salt "JCP-GROUP-KEY-v1",
        // 100 000 iterations, key = first 16 bytes; nonce =
        // Src || Seq LE || 0 x 7; AAD = the 11-byte header; tag
        // truncated to 8 bytes).
        let wire: [u8; 40] = [
            0x4a, 0x43, 0x11, 0x02, 0x03, 0xff, 0x04, 0x03, 0x02, 0x01, 0x15, 0x97, 0x1b, 0x97,
            0x3d, 0x79, 0x3c, 0x1b, 0x8b, 0xbd, 0x18, 0x1a, 0x0f, 0x52, 0x47, 0xa8, 0x4d, 0xdd,
            0x66, 0x28, 0x24, 0xf1, 0x27, 0xf1, 0xf3, 0x2d, 0xef, 0xa7, 0x56, 0x62,
        ];
        let f = Frame::decode(&wire).unwrap();
        assert_eq!(f.frame_type, FrameType::Chat);
        assert_eq!(f.flags & FLAG_ENCRYPTED, FLAG_ENCRYPTED);
        assert_eq!(f.src, 3);
        assert_eq!(f.dst, BROADCAST);
        assert_eq!(f.seq, 0x0102_0304);
        assert_eq!(f.payload.len(), 21);
        let tag = Frame::auth_tag(&wire).unwrap();
        assert_eq!(tag, [0x27, 0xf1, 0xf3, 0x2d, 0xef, 0xa7, 0x56, 0x62]);
        // Decrypting the payload with the derived key recovers the
        // plaintext.
        let key = crate::crypto::derive_key(b"correct horse battery staple");
        let mut pt = [0u8; 21];
        pt.copy_from_slice(f.payload);
        crate::crypto::decrypt(&key, f.src, f.seq, &wire[..HEADER_LEN], &mut pt, &tag).unwrap();
        assert_eq!(&pt, b"hello encrypted world");
    }

    #[test]
    fn rejects_bad_magic_and_length() {
        let mut buf = [0u8; 16];
        assert_eq!(Frame::decode(&buf), Err(Error::BadMagic));
        buf[0] = MAGIC[0];
        buf[1] = MAGIC[1];
        buf[2] = 0x11;
        buf[10] = 6; // claims 6 payload bytes, buffer holds only 5 after header
        assert_eq!(Frame::decode(&buf), Err(Error::LengthMismatch));
    }

    #[test]
    fn auth_tag_round_trip() {
        // Encrypted frame: encode reserves the tag space; the caller
        // writes the tag; auth_tag reads it back.
        let f = Frame {
            frame_type: FrameType::Chat,
            flags: FLAG_ENCRYPTED,
            src: 7,
            dst: BROADCAST,
            seq: 42,
            payload: b"abc",
        };
        let mut buf = [0u8; MAX_FRAME_LEN];
        let n = f.encode(&mut buf).unwrap();
        assert_eq!(n, HEADER_LEN + 3 + AUTH_TAG_LEN);
        let tag: [u8; AUTH_TAG_LEN] = [0x10, 0x22, 0x35, 0x47, 0x59, 0x6b, 0x7d, 0x8f];
        buf[HEADER_LEN + 3..HEADER_LEN + 3 + AUTH_TAG_LEN].copy_from_slice(&tag);
        assert_eq!(Frame::auth_tag(&buf[..n]), Some(tag));
        // The decoded payload excludes the tag bytes.
        let d = Frame::decode(&buf[..n]).unwrap();
        assert_eq!(d.payload, b"abc");
        // A plaintext frame carries no tag.
        let plain = Frame { flags: 0, ..f };
        let n2 = plain.encode(&mut buf).unwrap();
        assert_eq!(Frame::auth_tag(&buf[..n2]), None);
        // A truncated buffer is not a well-formed frame.
        assert_eq!(Frame::auth_tag(&buf[..n - 1]), None);
    }

    #[test]
    fn rejects_reserved_flag_bits() {
        let mut wire: [u8; 16] = [
            0x4A, 0x43, 0x11, 0x00, 0x01, 0xFF, 0x01, 0x00, 0x00, 0x00, 0x05, b'h', b'e', b'l',
            b'l', b'o',
        ];
        for bit in 2..8 {
            wire[3] = 1 << bit;
            assert_eq!(Frame::decode(&wire), Err(Error::ReservedFlags));
        }
        let f = Frame {
            frame_type: FrameType::Chat,
            flags: 0x04,
            src: 1,
            dst: BROADCAST,
            seq: 1,
            payload: b"hello",
        };
        let mut buf = [0u8; MAX_FRAME_LEN];
        assert_eq!(f.encode(&mut buf), Err(Error::ReservedFlags));
    }

    #[test]
    fn rejects_oversize_payload() {
        let big = [b'a'; MAX_PAYLOAD_LEN + 1];
        let f = Frame {
            frame_type: FrameType::Chat,
            flags: 0,
            src: 1,
            dst: BROADCAST,
            seq: 0,
            payload: &big,
        };
        let mut buf = [0u8; 256];
        assert_eq!(f.encode(&mut buf), Err(Error::PayloadTooLong));
    }
}
