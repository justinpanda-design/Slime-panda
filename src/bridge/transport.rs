//! One writer per connection, driven by a monotonic timer even without input.
//! Only dirty flags survive backpressure. Poses are borrowed from this tick.
use super::{BUSY, OUTPUTS, Pose, Q, position};
use panda_bridge::{Device, Event, Status, try_send};
use std::io::{self, Write};

const RETRY_US: u64 = 20_000;
const STALL_US: u64 = 100_000;
const N: usize = OUTPUTS.len();

/// Client-side mitigations. `Policy::default()` is the shipped baseline; every
/// other value exists only for the mock safety matrix (`bridge::safety`).
#[derive(Clone, Copy)]
pub(super) struct Policy {
    /// Interval between repeated BUSY messages while a role is invalid.
    pub(super) retry_us: u64,
    /// Repeat the current valid pose at least this often (heartbeat).
    pub(super) repeat_us: Option<u64>,
    /// Send BUSY before the first pose after registration or invalidation.
    pub(super) busy_before_pose: bool,
    /// Blocked-writer deadline before the session is discarded.
    pub(super) stall_us: u64,
}
impl Default for Policy {
    fn default() -> Self {
        Self {
            retry_us: RETRY_US,
            repeat_us: None,
            busy_before_pose: false,
            stall_us: STALL_US,
        }
    }
}

#[derive(Default)]
struct Slot {
    registered: bool,
    dirty: bool,
    invalid: bool,
    last: Option<Q>,
    busy_at: Option<u64>,
    sent_at: Option<u64>,
}

#[derive(Default)]
pub(super) struct Writer {
    policy: Policy,
    slots: [Slot; N],
    cursor: usize,
    blocked_since: Option<u64>,
    pub(super) blocked_ticks: u32,
    pub(super) replaced: u32,
}

impl Writer {
    pub(super) fn with_policy(policy: Policy) -> Self {
        Self {
            policy,
            ..Self::default()
        }
    }

    #[cfg(test)]
    pub(super) fn has_devices(&self) -> bool {
        self.slots.iter().any(|slot| slot.registered)
    }

    /// `out` must be nonblocking. At most two frames per role, stopping on
    /// the first refusal. A successful write commits only its own state.
    pub(super) fn pump(
        &mut self,
        now: u64,
        current: [Option<Pose>; N],
        batch: bool,
        out: &mut impl Write,
    ) -> io::Result<()> {
        if self
            .blocked_since
            .is_some_and(|start| now.saturating_sub(start) >= self.policy.stall_us)
        {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "driver writer stalled",
            ));
        }
        for (slot, pose) in self.slots.iter_mut().zip(current) {
            if pose.is_none() {
                slot.dirty = false;
                slot.invalid = slot.registered;
            } else if batch {
                if slot.dirty {
                    self.replaced = self.replaced.saturating_add(1);
                }
                slot.dirty = true;
            } else if self
                .policy
                .repeat_us
                .is_some_and(|r| slot.sent_at.is_none_or(|at| now.saturating_sub(at) >= r))
            {
                slot.dirty = true;
            }
        }
        // First invalidations have priority. Retries share the same rotating
        // budget as motion so a slow peer can still receive valid trackers.
        let start = self.cursor;
        for priority in [true, false] {
            for offset in 0..N {
                let i = (start + offset) % N;
                let slot = &mut self.slots[i];
                // Keep a refused BUSY pending until it succeeds or a fresh
                // input batch supplies a replacement position.
                let invalidate = slot.invalid && !slot.dirty;
                if (invalidate && slot.busy_at.is_none()) != priority {
                    continue;
                }
                let id = i as i32 + 1;
                let mut submit = |event| -> io::Result<bool> {
                    let written = try_send(out, event)?;
                    if written {
                        self.blocked_since = None;
                    } else {
                        self.blocked_since.get_or_insert(now);
                        self.blocked_ticks = self.blocked_ticks.saturating_add(1);
                        self.cursor = i;
                    }
                    Ok(written)
                };
                if let Some(mut pose) = current[i].filter(|_| !invalidate) {
                    if !slot.dirty {
                        continue;
                    }
                    if !slot.registered {
                        let role = OUTPUTS[i].0;
                        if !submit(Event::Added(Device {
                            id,
                            role: id,
                            serial: format!("SlimePanda-{role}"),
                            name: format!("Slime Panda {role}"),
                            manufacturer: "Slime Panda".into(),
                        }))? {
                            return Ok(());
                        }
                        slot.registered = true;
                    }
                    // The first pose after registration or an invalidation is
                    // preceded by a fresh BUSY, so a driver that activates in the
                    // gap shows "invalid" and not its default origin.
                    if self.policy.busy_before_pose
                        && slot.last.is_none()
                        && slot
                            .busy_at
                            .is_none_or(|at| now.saturating_sub(at) >= self.policy.retry_us)
                    {
                        if !submit(Event::Status(Status { id, state: BUSY }))? {
                            return Ok(());
                        }
                        slot.busy_at = Some(now);
                    }
                    if slot.last.is_some_and(|q| q.dot(pose.rotation) < 0.) {
                        pose.rotation = -pose.rotation;
                    }
                    if !submit(Event::Position(position(id, pose, None)))? {
                        return Ok(());
                    }
                    slot.last = Some(pose.rotation);
                    slot.sent_at = Some(now);
                    slot.invalid = false;
                    slot.busy_at = None;
                    slot.dirty = false;
                } else if slot.registered
                    && slot
                        .busy_at
                        .is_none_or(|at| now.saturating_sub(at) >= self.policy.retry_us)
                {
                    if !submit(Event::Status(Status { id, state: BUSY }))? {
                        return Ok(());
                    }
                    slot.busy_at = Some(now);
                    slot.last = None;
                }
            }
        }
        self.blocked_since = None;
        Ok(())
    }

    pub(super) fn disconnect(self, out: &mut impl Write) -> io::Result<()> {
        for (i, slot) in self.slots.iter().enumerate() {
            if slot.registered
                && !try_send(
                    out,
                    Event::Status(Status {
                        id: i as i32 + 1,
                        state: 0,
                    }),
                )?
            {
                return Err(io::ErrorKind::WouldBlock.into());
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bridge::{MockWriter, Session, receive};
    use glam::DVec3;

    fn sample(x: f64) -> [Option<Pose>; N] {
        [Some(Pose::new(DVec3::X * x, Q::IDENTITY).unwrap()); N]
    }

    // At most one complete message can be accepted each time the writer runs.
    #[derive(Default)]
    struct One(Vec<u8>);
    impl Write for One {
        fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
            if !self.0.is_empty() {
                return Err(io::ErrorKind::WouldBlock.into());
            }
            self.0.write(bytes)
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    impl One {
        fn take(&mut self) -> Event {
            let bytes = std::mem::take(&mut self.0);
            let mut stream = bytes.as_slice();
            let event = receive(&mut stream).unwrap().unwrap().event.unwrap();
            assert!(stream.is_empty());
            event
        }
    }

    #[test]
    fn one_message_budget_rotates_and_never_replays_a_backlog() {
        let mut writer = Writer::default();
        let mut sink = One::default();
        let mut adds = [0; N];
        let mut sent = [0; N];
        for tick in 0..30 {
            writer
                .pump(tick * 2000, sample(tick as f64), true, &mut sink)
                .unwrap();
            match sink.take() {
                Event::Added(d) => adds[d.id as usize - 1] += 1,
                Event::Position(p) => {
                    let i = p.id as usize - 1;
                    assert_eq!(adds[i], 1);
                    assert_eq!(p.x, Some(tick as f32));
                    sent[i] += 1;
                }
                _ => panic!("unexpected control frame"),
            }
        }
        assert_eq!(adds, [1; N]);
        assert_eq!(sent, [9; N]);
    }

    #[test]
    fn refused_busy_survives_recovery_without_a_new_head_sample() {
        let mut writer = Writer::default();
        writer.pump(0, sample(0.), true, &mut Vec::new()).unwrap();
        let mut lost = sample(0.);
        lost[1] = None;
        writer
            .pump(
                2000,
                lost,
                false,
                &mut MockWriter {
                    data: &mut Vec::new(),
                    blocked: true,
                },
            )
            .unwrap();
        let mut sink = One::default();
        writer.pump(4000, sample(1.), false, &mut sink).unwrap();
        assert_eq!(sink.take(), Event::Status(Status { id: 2, state: BUSY }));
    }

    #[test]
    fn retries_share_budget_with_motion() {
        let mut writer = Writer::default();
        writer.pump(0, sample(0.), true, &mut Vec::new()).unwrap();
        let mut sink = One::default();
        let mut sent = [0; N];
        for tick in 1..=30 {
            let mut current = sample(tick as f64);
            current[0] = None;
            writer
                .pump(tick * RETRY_US, current, true, &mut sink)
                .unwrap();
            let id = match sink.take() {
                Event::Status(s) => s.id,
                Event::Position(p) => p.id,
                _ => panic!("unexpected registration"),
            };
            sent[id as usize - 1] += 1;
        }
        assert_eq!(sent, [10; N]);
    }

    #[test]
    fn blocked_first_pose_is_cancelled_on_loss_and_busy_precedes_other_motion() {
        let mut writer = Writer::default();
        let mut sink = One::default();
        writer.pump(0, sample(0.), true, &mut sink).unwrap();
        assert!(matches!(sink.take(), Event::Added(Device { id: 1, .. })));
        let mut current = sample(1.);
        current[0] = None;
        writer.pump(2000, current, true, &mut sink).unwrap();
        assert_eq!(sink.take(), Event::Status(Status { id: 1, state: BUSY }));
        let mut data = Vec::new();
        writer.pump(4000, current, false, &mut data).unwrap();
        let mut stream = data.as_slice();
        for id in [2, 3] {
            assert!(
                matches!(receive(&mut stream).unwrap().unwrap().event,Some(Event::Added(d)) if d.id==id)
            );
            assert!(
                matches!(receive(&mut stream).unwrap().unwrap().event,Some(Event::Position(p)) if p.id==id && p.x==Some(1.))
            );
        }
        assert!(stream.is_empty());
    }

    #[test]
    fn continuous_refusal_has_a_deadline() {
        let mut writer = Writer::default();
        let mut data = Vec::new();
        let mut sink = MockWriter {
            data: &mut data,
            blocked: true,
        };
        for t in (0..STALL_US).step_by(2000) {
            writer.pump(t, sample(1.), true, &mut sink).unwrap();
        }
        assert!(!writer.has_devices());
        assert_eq!(
            writer
                .pump(STALL_US, sample(1.), true, &mut sink)
                .unwrap_err()
                .kind(),
            io::ErrorKind::TimedOut
        );
        assert!(data.is_empty());
    }

    #[test]
    fn eof_or_corruption_clears_registration_and_pending_output() {
        for bytes in [
            &[][..],
            &[8, 0, 0],
            &[8, 0, 0, 0, 0x32, 2],
            &[5, 0, 0, 0, 0xff],
            &[8, 0, 0, 0, 0x32, 2, 8, 3],
        ] {
            let mut session = Session {
                negotiated: true,
                started: true,
                ..Default::default()
            };
            let mut sink = One::default();
            session.writer.pump(0, sample(0.), true, &mut sink).unwrap();
            assert!(session.writer.has_devices());
            if session.input(1, bytes).is_ok() {
                assert!(session.decoder.pending());
                assert!(session.input(2, &[]).is_err());
            }
            assert!(!session.negotiated && !session.started);
            assert!(!session.writer.has_devices());
            assert!(session.writer.slots.iter().all(|slot| !slot.dirty));
        }
    }

    #[test]
    fn partial_input_expires_even_if_the_peer_stops_writing() {
        let mut session = Session {
            negotiated: true,
            ..Default::default()
        };
        assert!(!session.input(10, &[8, 0, 0]).unwrap());
        assert!(!session.input(99_000, &[0]).unwrap());
        assert!(session.check_partial(100_010).is_err());
        assert!(!session.negotiated);
        assert!(!session.decoder.pending());
    }

    #[test]
    fn failed_shutdown_still_forgets_the_session() {
        let mut session = Session {
            negotiated: true,
            ..Default::default()
        };
        let mut sink = One::default();
        session.writer.pump(0, sample(0.), true, &mut sink).unwrap();
        assert!(session.close(&mut sink).is_err());
        assert!(!session.writer.has_devices() && !session.negotiated);
    }

    #[test]
    fn repeat_policy_resends_the_current_pose_and_baseline_does_not() {
        let beat = Policy {
            repeat_us: Some(2000),
            ..Policy::default()
        };
        let (mut base, mut beat) = (Writer::default(), Writer::with_policy(beat));
        let (mut a, mut b) = (Vec::new(), Vec::new());
        base.pump(0, sample(0.), true, &mut a).unwrap();
        beat.pump(0, sample(0.), true, &mut b).unwrap();
        a.clear();
        b.clear();
        base.pump(2000, sample(0.), false, &mut a).unwrap();
        beat.pump(2000, sample(0.), false, &mut b).unwrap();
        assert!(a.is_empty() && !b.is_empty());
    }

    #[test]
    fn shorter_stall_policy_discards_the_session_sooner() {
        let policy = Policy {
            stall_us: 20_000,
            ..Policy::default()
        };
        let mut writer = Writer::with_policy(policy);
        let mut data = Vec::new();
        let mut sink = MockWriter {
            data: &mut data,
            blocked: true,
        };
        writer.pump(0, sample(1.), true, &mut sink).unwrap();
        assert!(writer.pump(20_000, sample(1.), true, &mut sink).is_err());
    }
}
