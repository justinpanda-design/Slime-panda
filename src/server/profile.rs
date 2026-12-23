use crate::tracking::TICK;
use std::time::Duration;

#[derive(Default)]
pub(super) struct Window {
    work_ns: Vec<u64>,
    delay_us: Vec<u64>,
    skipped: u64,
}

#[derive(serde::Serialize)]
pub(super) struct Report {
    pub ticks: usize,
    pub work_p99_ns: u64,
    pub work_max_ns: u64,
    pub delay_p99_us: u64,
    pub skipped: u64,
}

fn p99(samples: &mut Vec<u64>) -> u64 {
    let rank = (99 * samples.len()).div_ceil(100);
    let value = *samples.select_nth_unstable(rank - 1).1;
    samples.clear();
    value
}

impl Window {
    pub fn record(&mut self, delay_us: u64, work: Duration) {
        self.skipped += delay_us / TICK;
        self.delay_us.push(delay_us);
        self.work_ns.push(work.as_nanos() as u64);
    }

    // Called after at least one tick. Reuse both buffers across reports.
    pub fn report(&mut self) -> Report {
        Report {
            ticks: self.work_ns.len(),
            work_max_ns: *self.work_ns.iter().max().unwrap(),
            work_p99_ns: p99(&mut self.work_ns),
            delay_p99_us: p99(&mut self.delay_us),
            skipped: std::mem::take(&mut self.skipped),
        }
    }
}
