use super::*;
use crate::body::ROLES;

fn line(out: &mut impl Write, value: &impl Serialize) -> Result<()> {
    serde_json::to_writer(&mut *out, value)?;
    writeln!(out)?;
    Ok(())
}

// Exercise type-100 framing and f32 quaternion quantization before recording.
fn packet(board: u16, us: u64, n: u64) -> Result<Packet> {
    let mut wire = 100_u32.to_be_bytes().to_vec();
    wire.extend(n.to_be_bytes());
    if n == 0 || (board == 6 && matches!(n, 80 | 85)) {
        wire.extend(6u16.to_be_bytes());
        wire.extend(15u32.to_be_bytes());
        wire.extend([0, if n == 80 { 2 } else { 1 }]);
    }
    let pitch = match board {
        3 => 30_f64,
        5 => -60.,
        _ => 0.,
    };
    let progress = ((n as f64 - 56.) / 18.).clamp(0., 1.) - ((n as f64 - 100.) / 18.).clamp(0., 1.);
    let q = Q::from_rotation_x((90. + pitch * progress).to_radians());
    wire.extend(23u16.to_be_bytes());
    wire.extend(17u32.to_be_bytes());
    wire.extend([0, 1]);
    for v in q.to_array() {
        wire.extend((v as f32).to_be_bytes());
    }
    wire.push(0);
    crate::protocol::decode(&wire, us, board)
}

pub(super) fn write(mut out: impl Write, feet: bool) -> Result<()> {
    let count = if feet { 8 } else { 6 };
    writeln!(out, "{HEADER}")?;
    let settings = Settings {
        algorithm: ALGORITHM.into(),
        tick_us: TICK,
        device_axes: true,
        roles: ROLES[..count]
            .iter()
            .enumerate()
            .map(|(i, r)| (i as u16 + 1, 0, r.to_string()))
            .collect(),
        dimensions: Dimensions::default(),
    };
    line(&mut out, &settings)?;
    for n in 0..=270u64 {
        let us = n * 10_000;
        if n == 180 {
            line(&mut out, &Record::Reset { us })?;
        }
        if n == 70 {
            line(
                &mut out,
                &Record::Lost {
                    us,
                    device: DeviceSlot::Left,
                },
            )?;
        }
        for (device, position) in [
            (DeviceSlot::Head, [1., 1.69, -2.]),
            (DeviceSlot::Left, [0.67, 1.28, -2.25]),
            (DeviceSlot::Right, [1.34, 1.31, -2.28]),
        ] {
            let skip = match device {
                DeviceSlot::Head => (155..170).contains(&n),
                DeviceSlot::Left => (70..82).contains(&n),
                DeviceSlot::Right => (90..105).contains(&n),
            };
            if skip {
                continue;
            }
            // Delayed head sample reaches the player after its validity window.
            let observed_us = if n == 170 && matches!(device, DeviceSlot::Head) {
                us - 120_000
            } else {
                us
            };
            line(
                &mut out,
                &Record::Anchor {
                    us,
                    observed_us,
                    device,
                    position,
                    xyzw: Q::IDENTITY.to_array(),
                },
            )?;
        }
        for board in 1..=count as u16 {
            if (board == 5 && (95..111).contains(&n)) || (board == 1 && (122..141).contains(&n)) {
                continue;
            }
            let packet = packet(board, us + u64::from(board - 1) * 1000, n)?;
            line(&mut out, &Record::Packet { packet })?;
        }
    }
    // No arrivals during the final 150 ms; timeouts must still invalidate.
    line(&mut out, &Record::Clock { us: 2_850_000 })?;
    recording::finish(out, 0)
}
