//! Mock driver for the fault matrix. It decodes the real wire bytes with the
//! production decoder but models only visibility: is a valid pose shown, and is
//! it the default origin pose. Nothing here claims to match the real driver.
use crate::bridge::BUSY;
use panda_bridge::{Decoder, Event};

pub(super) const N: usize = 3;

/// What the driver does when the pipe closes or the stream is corrupt.
/// The real behaviour is **unverified**; both are modelled.
#[derive(Clone, Copy, PartialEq)]
pub(super) enum OnEof {
    /// The last pose stays valid (the documented hazard).
    Hold,
    /// Every tracker becomes invalid at once.
    Clear,
}

#[derive(Clone, Copy)]
pub(super) struct DriverModel {
    pub(super) on_eof: OnEof,
    /// PROPOSAL (driver change): a pose not refreshed within this time is invalid.
    pub(super) ttl_us: Option<u64>,
    /// PROPOSAL (driver change): activation starts invalid, not at a valid origin.
    pub(super) invalid_on_activate: bool,
}
impl Default for DriverModel {
    /// Behaviour the reviewed documents describe: valid origin on activation,
    /// no expiry, last pose held.
    fn default() -> Self {
        Self {
            on_eof: OnEof::Hold,
            ttl_us: None,
            invalid_on_activate: false,
        }
    }
}

#[derive(Clone, Copy)]
pub(super) enum Activation {
    /// At this absolute time (ms), once added.
    At(u64),
    /// This long (µs) after the driver processed `TrackerAdded`.
    AfterAdd(u64),
}

pub(super) struct Driver {
    model: DriverModel,
    added: [Option<u64>; N],
    active: [bool; N],
    pub(super) valid: [bool; N],
    /// Valid but still the default origin pose (no position since activation).
    pub(super) origin: [bool; N],
    last: [u64; N],
    decoder: Decoder,
    connected: bool,
    pub(super) dead: bool,
    pub(super) ignored: u32,
}

impl Driver {
    pub(super) fn new(model: DriverModel) -> Self {
        Self {
            model,
            added: [None; N],
            active: [false; N],
            valid: [false; N],
            origin: [false; N],
            last: [0; N],
            decoder: Decoder::default(),
            connected: true,
            dead: false,
            ignored: 0,
        }
    }

    pub(super) fn reconnect(&mut self) {
        self.connected = true;
        self.decoder = Decoder::default();
    }

    /// Pipe closed or stream corrupt.
    pub(super) fn lost(&mut self) {
        self.connected = false;
        self.decoder = Decoder::default();
        if self.model.on_eof == OnEof::Clear {
            self.valid = [false; N];
        }
    }

    pub(super) fn feed(&mut self, now: u64, mut bytes: &[u8]) {
        while self.connected && !self.dead && !bytes.is_empty() {
            match self.decoder.consume(&mut bytes) {
                Ok(Some(msg)) => {
                    if let Some(event) = msg.event {
                        self.apply(now, event);
                    }
                }
                Ok(None) => break,
                Err(_) => self.lost(),
            }
        }
    }

    fn apply(&mut self, now: u64, event: Event) {
        let slot = |id: i32| usize::try_from(id - 1).ok().filter(|&i| i < N);
        match event {
            Event::Added(d) => {
                if let Some(i) = slot(d.id) {
                    // A known serial reuses its device.
                    self.added[i].get_or_insert(now);
                }
            }
            Event::Position(p) => {
                if let Some(i) = slot(p.id) {
                    if self.active[i] {
                        self.valid[i] = true;
                        self.origin[i] = false;
                        self.last[i] = now;
                    } else {
                        self.ignored += 1;
                    }
                }
            }
            Event::Status(s) => {
                if let Some(i) = slot(s.id) {
                    if self.active[i] {
                        if s.state == BUSY || s.state == 0 {
                            self.valid[i] = false;
                            self.origin[i] = false;
                        }
                    } else {
                        self.ignored += 1;
                    }
                }
            }
            Event::Version(_) => {}
        }
    }

    /// Driver-owned work between client writes: activation and expiry.
    pub(super) fn advance(&mut self, now: u64, activation: Activation) {
        if self.dead {
            return;
        }
        for i in 0..N {
            if let (Some(at), false) = (self.added[i], self.active[i]) {
                let due = match activation {
                    Activation::At(ms) => now >= ms * 1000,
                    Activation::AfterAdd(us) => now >= at + us,
                };
                if due {
                    self.active[i] = true;
                    self.valid[i] = !self.model.invalid_on_activate;
                    self.origin[i] = self.valid[i];
                    self.last[i] = now;
                }
            }
            if self.valid[i]
                && self
                    .model
                    .ttl_us
                    .is_some_and(|ttl| now.saturating_sub(self.last[i]) >= ttl)
            {
                self.valid[i] = false;
                self.origin[i] = false;
            }
        }
    }
}
