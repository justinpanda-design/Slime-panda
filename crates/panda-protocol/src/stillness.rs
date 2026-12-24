//! Stillness heartbeat: an optional tail on the existing type-0 tracker heartbeat.
//!
//! Firmware 0.7.4 sends no rotation while the fused quaternion moves less than
//! 1e-4 per component, so a still tracker and a dead one both go quiet. A type-0
//! datagram is `u32 type = 0`, `u64 sequence`, then nothing (12 bytes). The
//! extension appends, after those 12 bytes:
//!
//! ```text
//! 0x53 'S' | version = 1 | count n | n x ( sensor u8 | quiet_ms u16 BE )
//! ```
//!
//! `quiet_ms` is the time since the sensor last sent a rotation, saturating at
//! 65535. Readers that stop at 12 bytes (firmware 0.7.4 peers, the SlimeVR
//! server v21.1.0 and [`crate::decode`]) ignore the tail. A tail with another
//! magic or version is also treated as a plain heartbeat, so later versions can
//! be added. See docs/stillness.md.
use anyhow::{Result, bail, ensure};

pub const MAGIC: u8 = 0x53;
pub const VERSION: u8 = 1;
/// Most sensors one heartbeat may describe (a board has at most a few).
pub const MAX_SENSORS: usize = 16;
const HEADER: usize = 12;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Quiet {
    pub sensor: u8,
    pub quiet_ms: u16,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Heartbeat {
    /// Type 0 with no recognised tail: proves the board is alive, nothing more.
    Plain { seq: u64 },
    /// Version 1 tail: per-sensor quiet times at the moment of sending.
    Still { seq: u64, sensors: Vec<Quiet> },
}

impl Heartbeat {
    pub fn seq(&self) -> u64 {
        match self {
            Self::Plain { seq } | Self::Still { seq, .. } => *seq,
        }
    }
}

/// `Ok(None)` when the datagram is not outer type 0. `Err` when it is a
/// version-1 tail whose length does not match its count (a malformed or
/// truncated datagram).
pub fn parse(b: &[u8]) -> Result<Option<Heartbeat>> {
    if b.len() < HEADER || b[..4] != [0; 4] {
        return Ok(None);
    }
    let seq = u64::from_be_bytes(b[4..HEADER].try_into()?);
    let tail = &b[HEADER..];
    if tail.len() < 3 || tail[0] != MAGIC || tail[1] != VERSION {
        return Ok(Some(Heartbeat::Plain { seq }));
    }
    let n = tail[2] as usize;
    ensure!(n <= MAX_SENSORS, "too many stillness entries");
    if tail.len() != 3 + 3 * n {
        bail!("stillness tail length does not match its count");
    }
    let sensors = tail[3..]
        .as_chunks::<3>()
        .0
        .iter()
        .map(|c| Quiet {
            sensor: c[0],
            quiet_ms: u16::from_be_bytes([c[1], c[2]]),
        })
        .collect();
    Ok(Some(Heartbeat::Still { seq, sensors }))
}

/// A plain heartbeat when `sensors` is empty, else a version-1 datagram.
pub fn encode(seq: u64, sensors: &[Quiet]) -> Vec<u8> {
    let mut b = Vec::with_capacity(HEADER + 3 + 3 * sensors.len());
    b.extend(0u32.to_be_bytes());
    b.extend(seq.to_be_bytes());
    if !sensors.is_empty() {
        b.extend([MAGIC, VERSION, sensors.len().min(MAX_SENSORS) as u8]);
        for q in sensors.iter().take(MAX_SENSORS) {
            b.push(q.sensor);
            b.extend(q.quiet_ms.to_be_bytes());
        }
    }
    b
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::decode;

    #[test]
    fn round_trip_and_plain_heartbeat() {
        let q = [
            Quiet {
                sensor: 0,
                quiet_ms: 250,
            },
            Quiet {
                sensor: 3,
                quiet_ms: u16::MAX,
            },
        ];
        let b = encode(77, &q);
        assert_eq!(b.len(), 12 + 3 + 6);
        assert_eq!(
            parse(&b).unwrap(),
            Some(Heartbeat::Still {
                seq: 77,
                sensors: q.to_vec()
            })
        );
        let plain = encode(5, &[]);
        assert_eq!(plain.len(), 12);
        assert_eq!(parse(&plain).unwrap(), Some(Heartbeat::Plain { seq: 5 }));
    }

    #[test]
    fn old_decoder_sees_the_same_packet_with_or_without_the_tail() {
        let with = decode(
            &encode(
                9,
                &[Quiet {
                    sensor: 1,
                    quiet_ms: 100,
                }],
            ),
            4,
            2,
        )
        .unwrap();
        let without = decode(&encode(9, &[]), 4, 2).unwrap();
        assert_eq!(with, without);
        assert_eq!((with.kind, with.seq), (0, 9));
        assert!(with.rotations.is_empty() && with.rssi.is_none());
        // Every pre-existing packet kind is not a heartbeat for this parser.
        let mut rot = vec![0; 12];
        rot[3] = 17;
        assert_eq!(parse(&rot).unwrap(), None);
        assert_eq!(parse(&[0; 5]).unwrap(), None);
    }

    #[test]
    fn unknown_or_malformed_tails() {
        let mut b = encode(
            1,
            &[Quiet {
                sensor: 0,
                quiet_ms: 1,
            }],
        );
        // Unknown version and magic fall back to plain, never to an error.
        b[13] = 2;
        assert_eq!(parse(&b).unwrap(), Some(Heartbeat::Plain { seq: 1 }));
        b[13] = VERSION;
        b[12] = 0;
        assert_eq!(parse(&b).unwrap(), Some(Heartbeat::Plain { seq: 1 }));
        b[12] = MAGIC;
        // Version 1 with a wrong length is rejected, including every truncation.
        for n in 15..b.len() {
            assert!(parse(&b[..n]).is_err(), "{n}");
        }
        b.push(0);
        assert!(parse(&b).is_err());
        b.pop();
        b[14] = MAX_SENSORS as u8 + 1;
        assert!(parse(&b).is_err());
        // Short tails (under three bytes) are a plain heartbeat.
        assert_eq!(parse(&b[..14]).unwrap(), Some(Heartbeat::Plain { seq: 1 }));
    }
}
