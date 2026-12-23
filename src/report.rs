use crate::{Packet, Quat, motion};
use anyhow::{Result, ensure};
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Default, Serialize)]
struct Board {
    packets: u64,
    skipped_seq: u64,
    duplicate_high: u64,
    late: u64,
    handshakes: u64,
    max_gap_us: u64,
    last_rssi_dbm: Option<i8>,
    #[serde(skip)]
    last: Option<(u64, u64)>,
}

#[derive(Default, Serialize)]
struct Sensor {
    samples: u64,
    first_us: u64,
    last_us: u64,
    max_gap_us: u64,
    gaps_over_50ms: u64,
    first_gap_end_us: Option<u64>,
    sub_ms_intervals: u64,
    gaps_followed_by_sub_ms: u64,
    p95_gap_us: Option<u64>,
    rate_hz: Option<f64>,
    rms_step_deg: Option<f64>,
    reference_rmse_deg: Option<f64>,
    #[serde(skip)]
    last: Option<Quat>,
    #[serde(skip)]
    steps: f64,
    #[serde(skip)]
    errors: f64,
    #[serde(skip)]
    gaps: Vec<u64>,
    #[serde(skip)]
    previous_gap_over_50ms: bool,
}

#[derive(Default, Serialize)]
pub struct Report {
    boards: BTreeMap<u16, Board>,
    sensors: BTreeMap<String, Sensor>,
}

fn angle(a: Quat, b: Quat) -> f64 {
    let dot = a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>().abs();
    2. * dot.min(1.).acos().to_degrees()
}

pub fn analyze(sim: bool, packets: &[Packet]) -> Report {
    let mut r = Report::default();
    for p in packets {
        r.push(sim, p);
    }
    r.finish(sim)
}

pub fn read(path: &std::path::Path) -> Result<(bool, Report)> {
    let mut input = crate::recording::open(path)?;
    let mut report = Report::default();
    while let Some(packet) = input.next_packet()? {
        report.push(input.sim, &packet);
    }
    Ok((input.sim, report.finish(input.sim)))
}

impl Report {
    fn push(&mut self, sim: bool, p: &Packet) {
        if p.kind == 10 {
            return;
        }
        let b = self.boards.entry(p.board).or_default();
        b.packets += 1;
        b.last_rssi_dbm = p.rssi.or(b.last_rssi_dbm);
        if p.kind == 3 {
            b.handshakes += 1;
            b.last = None;
            for (key, s) in &mut self.sensors {
                if key.starts_with(&format!("{}:", p.board)) {
                    s.last = None;
                    s.previous_gap_over_50ms = false;
                }
            }
            // Firmware uses an override for discovery; normal numbering starts at zero.
            return;
        }
        if let Some((seq, us)) = b.last {
            b.max_gap_us = b.max_gap_us.max(p.us - us);
            let high = seq.max(p.seq);
            b.last = Some((high, p.us));
            if p.seq == seq {
                b.duplicate_high += 1;
                return;
            }
            if p.seq < seq {
                b.late += 1;
                return;
            }
            b.skipped_seq = b.skipped_seq.saturating_add(p.seq - seq - 1);
        } else {
            b.last = Some((p.seq, p.us));
        }
        for &(id, q) in &p.rotations {
            let s = self.sensors.entry(format!("{}:{id}", p.board)).or_default();
            if s.samples == 0 {
                s.first_us = p.us;
            }
            if let Some(prev) = s.last {
                let gap = p.us - s.last_us;
                if gap < 1000 {
                    s.sub_ms_intervals += 1;
                    if s.previous_gap_over_50ms {
                        s.gaps_followed_by_sub_ms += 1;
                    }
                }
                if gap > 50_000 {
                    s.first_gap_end_us.get_or_insert(p.us);
                }
                s.max_gap_us = s.max_gap_us.max(gap);
                s.gaps_over_50ms += u64::from(gap > 50_000);
                s.previous_gap_over_50ms = gap > 50_000;
                s.gaps.push(gap);
                s.steps += angle(prev, q).powi(2);
            }
            if sim {
                s.errors += angle(q, motion(p.us, p.board, 0.)).powi(2);
            }
            s.samples += 1;
            s.last = Some(q);
            s.last_us = p.us;
        }
    }
    fn finish(mut self, sim: bool) -> Self {
        for s in self.sensors.values_mut() {
            let mut gaps = std::mem::take(&mut s.gaps);
            let n = gaps.len();
            if n > 0 {
                s.p95_gap_us = Some(*gaps.select_nth_unstable((n * 95).div_ceil(100) - 1).1);
                s.rms_step_deg = Some((s.steps / n as f64).sqrt());
                let duration: u64 = gaps.iter().sum();
                if duration > 0 {
                    s.rate_hz = Some(n as f64 * 1e6 / duration as f64);
                }
            }
            if sim {
                s.reference_rmse_deg = Some((s.errors / s.samples as f64).sqrt());
            }
        }
        self
    }
}

pub fn compare(a: Report, b: Report) -> Result<()> {
    ensure!(
        !a.sensors.is_empty() && a.sensors.keys().eq(b.sensors.keys()),
        "need identical nonempty sensor sets"
    );
    let mut changes = BTreeMap::new();
    for (key, x) in &a.sensors {
        let y = &b.sensors[key];
        let diff = |x: Option<f64>, y: Option<f64>| x.zip(y).map(|(x, y)| y - x);
        changes.insert(
            key,
            serde_json::json!({
                "rate_hz":diff(x.rate_hz,y.rate_hz),
                "max_gap_us": y.max_gap_us as i128-x.max_gap_us as i128,
                "rms_step_deg":diff(x.rms_step_deg,y.rms_step_deg),
                "reference_rmse_deg":diff(x.reference_rmse_deg,y.reference_rmse_deg)
            }),
        );
    }
    println!(
        "{}",
        serde_json::to_string_pretty(
            &serde_json::json!({"candidate_minus_baseline":changes,"baseline":a,"candidate":b})
        )?
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reconnect_does_not_join_two_unrelated_intervals() {
        let packets = [
            (0, 17, 1),
            (80_000, 17, 2),
            (90_000, 3, 0),
            (100_000, 17, 1),
            (100_100, 17, 2),
        ]
        .map(|(us, kind, seq)| Packet {
            us,
            board: 1,
            kind,
            seq,
            rssi: None,
            metadata: Default::default(),
            rotations: vec![(0, [0., 0., 0., 1.])],
        });
        let result = analyze(false, &packets);
        let sensor = &result.sensors["1:0"];
        assert_eq!(
            (
                sensor.gaps_over_50ms,
                sensor.sub_ms_intervals,
                sensor.gaps_followed_by_sub_ms
            ),
            (1, 1, 0)
        );
        assert_eq!(sensor.p95_gap_us, Some(80_000));
    }
    #[test]
    fn ordering_and_stalls() {
        let mut input = vec![];
        for (us, seq) in [(0, 1), (10_000, 3), (11_000, 2), (12_000, 3), (100_000, 4)] {
            input.push(Packet {
                metadata: Default::default(),
                us,
                seq,
                kind: 17,
                board: 1,
                rotations: vec![(0, motion(us, 1, 0.))],
                rssi: None,
            });
        }
        let r = analyze(true, &input);
        let b = &r.boards[&1];
        assert_eq!((b.skipped_seq, b.late, b.duplicate_high), (1, 1, 1));
        let s = &r.sensors["1:0"];
        assert_eq!((s.samples, s.max_gap_us, s.gaps_over_50ms), (3, 90_000, 1));
        assert_eq!(s.reference_rmse_deg, Some(0.));
    }
    #[test]
    fn quaternion_sign_is_irrelevant() {
        assert_eq!(angle([0., 0., 0., 1.], [0., 0., 0., -1.]), 0.);
    }
}
