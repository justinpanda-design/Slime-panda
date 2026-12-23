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
    let total = u32::from_le_bytes(buf[..4].try_into().unwrap()) as usize;
    if !(5..=LIMIT).contains(&total) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "invalid bridge frame length",
        ));
    }
    reader.read_exact(&mut buf[4..total])?;
    Envelope::decode(&buf[4..total])
        .map(Some)
        .map_err(io::Error::other)
}

/// Serialize before writing, so invalid lengths never reach the peer.
pub fn send(writer: &mut impl Write, event: Event) -> io::Result<()> {
    let msg = Envelope { event: Some(event) };
    let size = msg.encoded_len() + 4;
    if size > LIMIT {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "bridge frame too large",
        ));
    }
    let mut buf = [0; LIMIT];
    buf[..4].copy_from_slice(&(size as u32).to_le_bytes());
    msg.encode(&mut &mut buf[4..size])
        .map_err(io::Error::other)?;
    writer.write_all(&buf[..size])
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
