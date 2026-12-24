//! Error accumulators with exact nearest-rank percentiles.
use serde::Serialize;

#[derive(Default, Clone)]
pub(super) struct Acc {
    sum: f64,
    sq: f64,
    max: f64,
    values: Vec<f32>,
}

#[derive(Serialize)]
pub(super) struct Stats {
    pub n: usize,
    pub mean: f64,
    pub rms: f64,
    pub p95: f64,
    pub max: f64,
}

impl Acc {
    pub fn add(&mut self, x: f64) {
        self.sum += x;
        self.sq += x * x;
        self.max = self.max.max(x);
        self.values.push(x as f32);
    }
    pub fn merge(&mut self, o: &Acc) {
        self.sum += o.sum;
        self.sq += o.sq;
        self.max = self.max.max(o.max);
        self.values.extend_from_slice(&o.values);
    }
    /// `None` when nothing was scored (reported as null, never as zero).
    pub fn stats(&self) -> Option<Stats> {
        let n = self.values.len();
        if n == 0 {
            return None;
        }
        let mut v = self.values.clone();
        v.sort_unstable_by(f32::total_cmp);
        Some(Stats {
            n,
            mean: self.sum / n as f64,
            rms: (self.sq / n as f64).sqrt(),
            p95: f64::from(v[(95 * n).div_ceil(100) - 1]),
            max: self.max,
        })
    }
}
