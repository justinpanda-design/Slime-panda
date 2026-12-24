//! Sender sample time: an optional monotonic microsecond clock in two tails.
//!
//! Both are backward compatible. Firmware 0.7.4 peers, SlimeVR server v21.1.0,
//! [`crate::decode`] and [`crate::stillness::parse`] ignore them (see docs/timestamp.md).
//!
//! ```text
//! type 0, stillness v2:  12-byte header | 'S' 0x53 | 2 | n | sample_us u32 BE | n x (sensor u8 | quiet_ms u16 BE)
//! type 17 (outer only):  31-byte rotation | 'T' 0x54 | 1 | sample_us u32 BE
//! ```
//!
//! `sample_us` is the low 32 bits of the board's monotonic microsecond clock when
//! the sample (or the heartbeat) was taken. It wraps every 71.6 minutes, so only
//! differences are meaningful: use [`delta_us`]. The clock has no relation to the
//! server's, so a single value says nothing about age; the server measures
//! transit variation and sample age against a reference (docs/timestamp.md).
use crate::stillness::{MAGIC, MAX_SENSORS, Quiet};
use anyhow::{Result, bail, ensure};

/// Stillness tail version that carries a sample time.
pub const VERSION: u8 = 2;
/// Marker of the tail after a type-17 rotation.
pub const ROTATION_MAGIC: u8 = 0x54;
pub const ROTATION_VERSION: u8 = 1;
const HEADER: usize = 12;
/// A type-17 rotation datagram: header, sensor, data type, four f32, accuracy.
const ROTATION_LEN: usize = HEADER + 19;
const ROTATION_TAIL: usize = 6;

/// Signed difference `a - b` of two wrapping sender clocks, valid within +-35 minutes.
pub fn delta_us(a: u32, b: u32) -> i32 {
    a.wrapping_sub(b) as i32
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TimedHeartbeat {
    pub seq: u64,
    pub sample_us: u32,
    pub sensors: Vec<Quiet>,
}

/// `Ok(None)` when the datagram is not a type-0 with a version-2 stillness tail
/// (including a version-1 tail, which [`crate::stillness::parse`] reads). `Err`
/// when it is a version-2 tail whose length does not match its count.
pub fn parse_heartbeat(b: &[u8]) -> Result<Option<TimedHeartbeat>> {
    if b.len() < HEADER || b[..4] != [0; 4] {
        return Ok(None);
    }
    let tail = &b[HEADER..];
    if tail.len() < 3 || tail[0] != MAGIC || tail[1] != VERSION {
        return Ok(None);
    }
    let n = tail[2] as usize;
    ensure!(n <= MAX_SENSORS, "too many stillness entries");
    if tail.len() != 7 + 3 * n {
        bail!("timed stillness tail length does not match its count");
    }
    Ok(Some(TimedHeartbeat {
        seq: u64::from_be_bytes(b[4..HEADER].try_into()?),
        sample_us: u32::from_be_bytes(tail[3..7].try_into()?),
        sensors: tail[7..]
            .as_chunks::<3>()
            .0
            .iter()
            .map(|c| Quiet {
                sensor: c[0],
                quiet_ms: u16::from_be_bytes([c[1], c[2]]),
            })
            .collect(),
    }))
}

/// A type-0 datagram with a version-2 tail. Unlike version 1, an empty sensor
/// list still carries the sample time.
pub fn encode_heartbeat(seq: u64, sample_us: u32, sensors: &[Quiet]) -> Vec<u8> {
    let sensors = &sensors[..sensors.len().min(MAX_SENSORS)];
    let mut b = Vec::with_capacity(HEADER + 7 + 3 * sensors.len());
    b.extend(0u32.to_be_bytes());
    b.extend(seq.to_be_bytes());
    b.extend([MAGIC, VERSION, sensors.len() as u8]);
    b.extend(sample_us.to_be_bytes());
    for q in sensors {
        b.push(q.sensor);
        b.extend(q.quiet_ms.to_be_bytes());
    }
    b
}

/// Sample time of an outer type-17 rotation datagram. `Ok(None)` for any other
/// datagram, a rotation without the tail, or a tail with another magic or
/// version. `Err` for a version-1 tail of the wrong length.
pub fn rotation_sample_us(b: &[u8]) -> Result<Option<u32>> {
    if b.len() <= ROTATION_LEN || b[..4] != 17u32.to_be_bytes() {
        return Ok(None);
    }
    let tail = &b[ROTATION_LEN..];
    if tail.len() < 2 || tail[0] != ROTATION_MAGIC || tail[1] != ROTATION_VERSION {
        return Ok(None);
    }
    ensure!(
        tail.len() == ROTATION_TAIL,
        "rotation timestamp tail length"
    );
    Ok(Some(u32::from_be_bytes(tail[2..].try_into()?)))
}

/// Append the rotation tail to a 31-byte type-17 datagram.
pub fn append_rotation_tail(rotation: &mut Vec<u8>, sample_us: u32) {
    rotation.extend([ROTATION_MAGIC, ROTATION_VERSION]);
    rotation.extend(sample_us.to_be_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{decode, stillness};

    fn rotation() -> Vec<u8> {
        let mut b = vec![0; 12];
        b[3] = 17;
        b[11] = 7;
        b.extend([2, 1]);
        b.extend([0; 12]);
        b.extend(1f32.to_be_bytes());
        b.push(0);
        assert_eq!(b.len(), ROTATION_LEN);
        b
    }

    #[test]
    fn heartbeat_round_trip_and_old_readers() {
        let q = [Quiet {
            sensor: 3,
            quiet_ms: 900,
        }];
        let b = encode_heartbeat(11, 0xfffe_0000, &q);
        assert_eq!(b.len(), 12 + 7 + 3);
        let t = parse_heartbeat(&b).unwrap().unwrap();
        assert_eq!(
            (t.seq, t.sample_us, t.sensors.as_slice()),
            (11, 0xfffe_0000, &q[..])
        );
        // No sensors still carries the time.
        let t = parse_heartbeat(&encode_heartbeat(1, 5, &[]))
            .unwrap()
            .unwrap();
        assert_eq!((t.sample_us, t.sensors.len()), (5, 0));
        // Old readers: the stillness parser calls it plain, the decoder sees the plain packet.
        assert_eq!(
            stillness::parse(&b).unwrap(),
            Some(stillness::Heartbeat::Plain { seq: 11 })
        );
        assert_eq!(
            decode(&b, 4, 2).unwrap(),
            decode(&stillness::encode(11, &[]), 4, 2).unwrap()
        );
        // A version-1 datagram is not a timed heartbeat.
        assert_eq!(parse_heartbeat(&stillness::encode(1, &q)).unwrap(), None);
        assert_eq!(parse_heartbeat(&stillness::encode(1, &[])).unwrap(), None);
    }

    #[test]
    fn malformed_timed_heartbeats() {
        let b = encode_heartbeat(
            1,
            9,
            &[Quiet {
                sensor: 0,
                quiet_ms: 1,
            }],
        );
        for n in 15..b.len() {
            assert!(parse_heartbeat(&b[..n]).is_err(), "{n}");
        }
        let mut long = b.clone();
        long.push(0);
        assert!(parse_heartbeat(&long).is_err());
        let mut many = b;
        many[14] = MAX_SENSORS as u8 + 1;
        assert!(parse_heartbeat(&many).is_err());
    }

    #[test]
    fn rotation_tail_is_invisible_to_the_decoder() {
        let plain = rotation();
        let mut timed = plain.clone();
        append_rotation_tail(&mut timed, 123_456);
        assert_eq!(rotation_sample_us(&plain).unwrap(), None);
        assert_eq!(rotation_sample_us(&timed).unwrap(), Some(123_456));
        assert_eq!(decode(&timed, 1, 1).unwrap(), decode(&plain, 1, 1).unwrap());
        // Another version or magic is ignored; a wrong-length version-1 tail is an error.
        let mut other = timed.clone();
        other[ROTATION_LEN + 1] = 2;
        assert_eq!(rotation_sample_us(&other).unwrap(), None);
        for n in ROTATION_LEN + 2..timed.len() {
            assert!(rotation_sample_us(&timed[..n]).is_err(), "{n}");
        }
        timed.push(0);
        assert!(rotation_sample_us(&timed).is_err());
        // Other datagram kinds never have one.
        let mut hb = encode_heartbeat(1, 1, &[]);
        hb.resize(40, 0);
        assert_eq!(rotation_sample_us(&hb).unwrap(), None);
    }

    #[test]
    fn clock_differences_wrap() {
        assert_eq!(delta_us(5, u32::MAX - 4), 10);
        assert_eq!(delta_us(u32::MAX - 4, 5), -10);
    }
}
