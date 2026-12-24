//! SlimeVR UDP, v0.7.4 sender / v21.1.0 receiver. All wire numbers are big endian.
use anyhow::{Result, bail, ensure};
use serde::{Deserialize, Serialize};

pub mod stillness;
pub mod timestamp;

pub type Quat = [f64; 4]; // xyzw

#[derive(Default, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Metadata {
    pub battery_percent: Option<f32>,
    pub sensors: Vec<(u8, u8)>,
    #[serde(skip)]
    pub ping: Option<u32>,
    #[serde(skip)]
    pub features: bool,
}

// Only used after successful handshake decoding. Keep identifiers out of recordings.
pub fn identity(b: &[u8]) -> Result<String> {
    let offset = 41
        + usize::from(
            *b.get(40)
                .ok_or_else(|| anyhow::anyhow!("missing firmware length"))?,
        );
    let mac = b
        .get(offset..offset + 6)
        .ok_or_else(|| anyhow::anyhow!("missing MAC"))?;
    ensure!(mac != [0; 6] && mac != [255; 6], "invalid MAC");
    Ok(mac.iter().map(|x| format!("{x:02x}")).collect())
}

#[derive(Serialize, Deserialize, Debug, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Packet {
    #[serde(default)]
    pub metadata: Metadata,
    pub us: u64,
    pub board: u16,
    pub seq: u64,
    pub kind: u32,
    pub rotations: Vec<(u8, Quat)>,
    pub rssi: Option<i8>,
}

pub fn unit(mut q: Quat) -> Result<Quat> {
    let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    ensure!((0.5..=1.5).contains(&n), "invalid quaternion norm");
    for x in &mut q {
        *x /= n;
    }
    Ok(q)
}

fn field<const N: usize>(b: &[u8]) -> Result<[u8; N]> {
    b.first_chunk()
        .copied()
        .ok_or_else(|| anyhow::anyhow!("truncated UDP field"))
}

pub fn decode(b: &[u8], us: u64, board: u16) -> Result<Packet> {
    let mut meta = Metadata::default();
    let kind = u32::from_be_bytes(field(b)?);
    let seq = u64::from_be_bytes(field(&b[4..])?);
    let mut p = Packet {
        metadata: Metadata::default(),
        us,
        board,
        seq,
        kind,
        rotations: vec![],
        rssi: None,
    };
    let mut data = &b[12..];
    if matches!(kind, 100 | 101) {
        while !data.is_empty() {
            let (size, prefix, id_len) = if kind == 100 {
                (u16::from_be_bytes(field(data)?) as usize, 2, 4)
            } else {
                (data[0] as usize, 1, 1)
            };
            ensure!(
                size >= id_len && prefix + size <= data.len(),
                "bad bundle length"
            );
            let inner = &data[prefix..prefix + size];
            let id = if id_len == 1 {
                inner[0] as u32
            } else {
                u32::from_be_bytes(field(inner)?)
            };
            ensure!(id != 3, "nested handshake");
            sample(&mut p, &mut meta, id, &inner[id_len..])?;
            data = &data[prefix + size..];
        }
    } else {
        sample(&mut p, &mut meta, kind, data)?;
    }
    p.metadata = meta;
    Ok(p)
}

fn sample(p: &mut Packet, meta: &mut Metadata, id: u32, b: &[u8]) -> Result<()> {
    match id {
        3 => ensure!(
            b.len() >= 29 && b.len() >= 29 + b[28] as usize + 6,
            "short handshake"
        ),
        10 => meta.ping = Some(u32::from_be_bytes(field(b)?)),
        12 => {
            let level = f32::from_be_bytes(field(if b.len() >= 8 { &b[4..] } else { b })?);
            if (0.0..=1.0).contains(&level) {
                meta.battery_percent = Some(level * 100.);
            }
        }
        15 => {
            ensure!(b.len() >= 2, "short sensor info");
            meta.sensors.push((b[0], b[1]));
        }
        22 => meta.features = true,
        17 => {
            ensure!(b.len() >= 19, "short rotation");
            if b[1] == 1 {
                let mut q = [0.; 4];
                for (x, v) in q.iter_mut().zip(b[2..].as_chunks::<4>().0) {
                    *x = f32::from_be_bytes(*v) as f64;
                }
                p.rotations.push((b[0], unit(q)?));
            }
        }
        19 => {
            ensure!(b.len() >= 2, "short signal");
            p.rssi = Some(b[1] as i8);
        }
        23 => {
            ensure!(b.len() >= 15, "short combined rotation");
            let mut q = [0.; 4];
            for (x, v) in q.iter_mut().zip(b[1..].as_chunks::<2>().0) {
                *x = i16::from_be_bytes(*v) as f64 / 32768.;
            }
            p.rotations.push((b[0], unit(q)?));
        }
        100 | 101 => bail!("nested bundle"),
        _ => {} // count other datagrams in the board sequence
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wire_formats() {
        let mut b = vec![0; 12];
        b[3] = 17;
        b[11] = 42;
        b.extend([2, 1]);
        b.extend([0; 12]);
        b.extend(1f32.to_be_bytes());
        b.push(0);
        let p = decode(&b, 0, 1).unwrap();
        assert_eq!(p.seq, 42);
        assert_eq!(p.rotations, vec![(2, [0., 0., 0., 1.])]);
        for n in 0..b.len() {
            assert!(decode(&b[..n], 0, 1).is_err());
        }
        for kind in [100, 101] {
            let mut wire = vec![0; 12];
            wire[3] = kind;
            for sensor in [1, 2] {
                if kind == 100 {
                    wire.extend([0, 19, 0, 0, 0, 23]);
                } else {
                    wire.extend([16, 23]);
                }
                wire.push(sensor);
                wire.extend([0; 6]);
                wire.extend([127, 255]);
                wire.extend([0; 6]);
            }
            assert_eq!(
                decode(&wire, 0, 1).unwrap().rotations,
                vec![(1, [0., 0., 0., 1.]), (2, [0., 0., 0., 1.])]
            );
            wire.pop();
            assert!(decode(&wire, 0, 1).is_err());
        }
        b[14..18].copy_from_slice(&f32::NAN.to_be_bytes());
        assert!(decode(&b, 0, 1).is_err());
    }
}
