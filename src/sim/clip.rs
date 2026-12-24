//! Truth timeline: a 2 s neutral hold (calibration), a 0.5 s approach to the
//! first mocap frame, then the clip at 120 Hz with spherical interpolation.
//! Segment order: hip, chest, left thigh, right thigh, left shin, right shin.
use glam::DQuat as Q;

pub(super) const HOLD_US: u64 = 2_000_000;
pub(super) const START_US: u64 = 2_500_000;

pub(super) struct Clip {
    frames: Vec<[Q; 6]>,
}

impl Clip {
    pub fn new(frames: Vec<[Q; 6]>) -> Option<Self> {
        (frames.len() >= 2).then_some(Self { frames })
    }
    pub fn len(&self) -> usize {
        self.frames.len()
    }
    pub fn end_us(&self) -> u64 {
        START_US + (self.frames.len() as u64 - 1) * 1_000_000 / 120
    }
    fn at(&self, i: usize, us: u64) -> Q {
        let f = (us - START_US) as f64 * 120e-6;
        let k = f as usize;
        match (self.frames.get(k), self.frames.get(k + 1)) {
            (Some(a), Some(b)) => a[i].slerp(b[i], f - k as f64).normalize(),
            _ => self.frames[self.frames.len() - 1][i],
        }
    }
    /// Mocap truth for scoring; valid from `START_US`.
    pub fn truth(&self, us: u64) -> [Q; 6] {
        std::array::from_fn(|i| self.at(i, us))
    }
    /// Actual segment orientation. The wearer holds `neutral` (a slightly
    /// imperfect calibration pose) before approaching the first frame.
    pub fn physical(&self, i: usize, neutral: Q, us: u64) -> Q {
        if us < HOLD_US {
            neutral
        } else if us < START_US {
            let w = (us - HOLD_US) as f64 / (START_US - HOLD_US) as f64;
            neutral.slerp(self.frames[0][i], w).normalize()
        } else {
            self.at(i, us)
        }
    }
}
