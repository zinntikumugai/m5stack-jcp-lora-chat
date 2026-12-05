//! JCP frame codec (spec section 4).
//!
//! Layout (little endian):
//! ```text
//! offset  size  field
//! 0       2     Magic "JC" (0x4A 0x43)
//! 2       1     Ver (high nibble, =1) | Type (low nibble)
//! 3       1     Flags (bit0 ACK_REQ, bit1 ENCRYPTED)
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

    pub fn encode(&self, out: &mut [u8]) -> Result<usize, Error> {
        if self.payload.len() > MAX_PAYLOAD_LEN {
            return Err(Error::PayloadTooLong);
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
