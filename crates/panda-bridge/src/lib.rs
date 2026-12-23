//! Stream framing and the subset of SlimeVR driver protocol 2 used by Slime Panda.
//! Unknown envelope cases are ignored. Never interpret incoming user actions.
use prost::Message;
use std::io::{self, Read, Write};

pub const LIMIT: usize = 1024;
pub const VERSION: i32 = 2;

#[derive(Clone, PartialEq, Message)]
pub struct Envelope {
    #[prost(oneof = "Event", tags = "1, 3, 4, 6")]
    pub event: Option<Event>,
}
#[derive(Clone, PartialEq, prost::Oneof)]
pub enum Event {
    #[prost(message, tag = "1")]
    Position(Position),
    #[prost(message, tag = "3")]
    Added(Device),
    #[prost(message, tag = "4")]
    Status(Status),
    #[prost(message, tag = "6")]
    Version(Version),
}
#[derive(Clone, PartialEq, Message)]
pub struct Version {
    #[prost(int32, tag = "1")]
    pub protocol: i32,
}
#[derive(Clone, PartialEq, Message)]
pub struct Device {
    #[prost(int32, tag = "1")]
    pub id: i32,
    #[prost(string, tag = "2")]
    pub serial: String,
    #[prost(string, tag = "3")]
    pub name: String,
    #[prost(int32, tag = "4")]
    pub role: i32,
    #[prost(string, tag = "5")]
    pub manufacturer: String,
}
#[derive(Clone, PartialEq, Message)]
pub struct Status {
    #[prost(int32, tag = "1")]
    pub id: i32,
    #[prost(int32, tag = "2")]
    pub state: i32,
}
#[derive(Clone, PartialEq, Message)]
pub struct Position {
    #[prost(int32, tag = "1")]
    pub id: i32,
    #[prost(float, optional, tag = "2")]
    pub x: Option<f32>,
    #[prost(float, optional, tag = "3")]
    pub y: Option<f32>,
    #[prost(float, optional, tag = "4")]
    pub z: Option<f32>,
    #[prost(float, tag = "5")]
    pub qx: f32,
    #[prost(float, tag = "6")]
    pub qy: f32,
    #[prost(float, tag = "7")]
    pub qz: f32,
    #[prost(float, tag = "8")]
    pub qw: f32,
    #[prost(int32, optional, tag = "9")]
    pub source: Option<i32>,
}

fn frame_length(header: &[u8]) -> io::Result<usize> {
    let total = u32::from_le_bytes(header[..4].try_into().unwrap()) as usize;
    if !(5..=LIMIT).contains(&total) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "invalid bridge frame length",
        ));
    }
    Ok(total)
}

/// Incremental input for a nonblocking reader. Holds at most one frame.
/// Drop the decoder with its connection on any error or transport EOF.
pub struct Decoder {
    bytes: [u8; LIMIT],
    used: usize,
}
impl Default for Decoder {
    fn default() -> Self {
        Self {
            bytes: [0; LIMIT],
            used: 0,
        }
    }
}
impl Decoder {
    pub fn pending(&self) -> bool {
        self.used != 0
    }

    /// Advances the input slice through at most one frame. None means more
    /// bytes are required, distinct from a complete but unknown event.
    pub fn consume(&mut self, data: &mut &[u8]) -> io::Result<Option<Envelope>> {
        while !data.is_empty() {
            let target = if self.used < 4 {
                4
            } else {
                frame_length(&self.bytes)?
            };
            let n = (target - self.used).min(data.len());
            self.bytes[self.used..self.used + n].copy_from_slice(&data[..n]);
            *data = &data[n..];
            self.used += n;
            if self.used >= 4 && self.used == frame_length(&self.bytes)? {
                let payload = &self.bytes[4..self.used];
                self.used = 0;
                return Envelope::decode(payload)
                    .map(Some)
                    .map_err(io::Error::other);
            }
        }
        Ok(None)
    }
}

/// Blocking worker API. Clean EOF is distinct from a partial header or payload.
/// A framing error ends the connection; there is no safe resynchronization marker.
pub fn receive(reader: &mut impl Read) -> io::Result<Option<Envelope>> {
    let mut buf = [0; LIMIT];
    loop {
        match reader.read(&mut buf[..1]) {
            Ok(0) => return Ok(None),
            Ok(_) => break,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }
    }
    reader.read_exact(&mut buf[1..4])?;
    let total = frame_length(&buf)?;
    reader.read_exact(&mut buf[4..total])?;
    Envelope::decode(&buf[4..total])
        .map(Some)
        .map_err(io::Error::other)
}

fn encode(buf: &mut [u8; LIMIT], event: Event) -> io::Result<usize> {
    let msg = Envelope { event: Some(event) };
    let size = msg.encoded_len() + 4;
    if size > LIMIT {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "bridge frame too large",
        ));
    }
    buf[..4].copy_from_slice(&(size as u32).to_le_bytes());
    msg.encode(&mut &mut buf[4..size])
        .map_err(io::Error::other)?;
    Ok(size)
}

/// Blocking stream helper for complete frames on a dedicated worker.
pub fn send(writer: &mut impl Write, event: Event) -> io::Result<()> {
    let mut buf = [0; LIMIT];
    let size = encode(&mut buf, event)?;
    writer.write_all(&buf[..size])
}

/// One attempt on a nonblocking transport. `false` means no bytes were
/// accepted and the caller may replace the event before trying again.
/// A partially written frame cannot be replaced: discard the connection.
pub fn try_send(writer: &mut impl Write, event: Event) -> io::Result<bool> {
    let mut buf = [0; LIMIT];
    let size = encode(&mut buf, event)?;
    match writer.write(&buf[..size]) {
        Ok(n) if n == size => Ok(true),
        Ok(_) => Err(io::Error::new(
            io::ErrorKind::WriteZero,
            "incomplete bridge write; close stream",
        )),
        Err(e)
            if matches!(
                e.kind(),
                io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
            ) =>
        {
            Ok(false)
        }
        Err(e) => Err(e),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct ShortWriter {
        bytes: Vec<u8>,
        fail_after: usize,
    }
    impl Write for ShortWriter {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            if self.bytes.len() >= self.fail_after {
                return Err(io::ErrorKind::BrokenPipe.into());
            }
            self.bytes.push(buf[0]);
            Ok(1)
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn partial_nonblocking_frame_is_fatal_and_not_retried() {
        let mut writer = ShortWriter {
            bytes: Vec::new(),
            fail_after: 8,
        };
        let err = try_send(&mut writer, Event::Version(Version { protocol: VERSION })).unwrap_err();
        assert_eq!(err.kind(), io::ErrorKind::WriteZero);
        assert_eq!(writer.bytes, [8]);
    }

    #[test]
    fn completes_short_writes_and_propagates_disconnect_at_each_byte() {
        let expected = [8, 0, 0, 0, 0x32, 2, 8, 2];
        for fail_after in 0..=expected.len() {
            let mut writer = ShortWriter {
                bytes: Vec::new(),
                fail_after,
            };
            let result = send(&mut writer, Event::Version(Version { protocol: VERSION }));
            if fail_after < expected.len() {
                assert_eq!(result.unwrap_err().kind(), io::ErrorKind::BrokenPipe);
            } else {
                result.unwrap();
            }
            assert_eq!(writer.bytes, expected[..fail_after]);
        }
    }

    #[test]
    fn complete_unknown_event_does_not_consume_following_version() {
        let mut stream = &[6, 0, 0, 0, 0x12, 0, 8, 0, 0, 0, 0x32, 2, 8, 2][..];
        assert_eq!(receive(&mut stream).unwrap().unwrap().event, None);
        assert_eq!(
            receive(&mut stream).unwrap().unwrap().event,
            Some(Event::Version(Version { protocol: VERSION }))
        );
        assert!(receive(&mut stream).unwrap().is_none());
    }
}
