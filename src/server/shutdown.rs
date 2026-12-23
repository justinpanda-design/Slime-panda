use super::{Shared, protocol};
use anyhow::{Result, ensure};
use std::{
    io::Write,
    sync::{
        Mutex,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread::ScopedJoinHandle,
};

pub(super) struct StopOnDrop<'a>(pub &'a AtomicBool);

impl Drop for StopOnDrop<'_> {
    fn drop(&mut self) {
        self.0.store(true, Ordering::Relaxed);
    }
}

pub(super) fn drain(
    mut w: impl Write,
    rx: mpsc::Receiver<protocol::Packet>,
    shared: &Mutex<Shared>,
) -> Result<()> {
    let mut last = 0;
    for packet in rx {
        crate::write(&mut w, &packet)?;
        if packet.us - last >= 500_000 {
            w.flush()?;
            last = packet.us;
        }
    }
    // Only sender disconnect makes the final drop count stable.
    let dropped = shared.lock().unwrap().dropped_records;
    crate::recording::finish(w, dropped)
}

pub(super) fn join<'a>(
    workers: impl IntoIterator<Item = (&'static str, ScopedJoinHandle<'a, Result<()>>)>,
) -> Result<()> {
    let mut failures = Vec::new();
    for (name, worker) in workers {
        match worker.join() {
            Ok(Ok(())) => (),
            Ok(Err(e)) => failures.push(format!("{name} worker: {e:#}")),
            Err(_) => failures.push(format!("{name} worker panicked")),
        }
    }
    ensure!(failures.is_empty(), "{}", failures.join("; "));
    Ok(())
}

// The CLI runs a single serve command per process. No borrowed state crosses
// the console callback boundary, even during handler removal.
static INTERRUPTED: AtomicBool = AtomicBool::new(false);

#[cfg(windows)]
#[link(name = "kernel32")]
unsafe extern "system" {
    fn SetConsoleCtrlHandler(handler: extern "system" fn(u32) -> i32, add: i32) -> i32;
}

#[cfg(windows)]
extern "system" fn console(event: u32) -> i32 {
    if matches!(event, 0 | 1) {
        // CTRL_C_EVENT or CTRL_BREAK_EVENT
        INTERRUPTED.store(true, Ordering::Relaxed);
        1
    } else {
        0
    }
}

pub(super) struct Interrupt;

impl Interrupt {
    pub fn install() -> Result<Self> {
        #[cfg(windows)]
        {
            INTERRUPTED.store(false, Ordering::Relaxed);
            // SAFETY: static callback with the Windows HandlerRoutine ABI.
            if unsafe { SetConsoleCtrlHandler(console, 1) } == 0 {
                return Err(std::io::Error::last_os_error()).context("installing console handler");
            }
        }
        Ok(Self)
    }

    pub fn requested(&self) -> bool {
        INTERRUPTED.load(Ordering::Relaxed)
    }

    pub fn hint(&self) -> &'static str {
        if cfg!(windows) {
            "Ctrl+C to drain and stop."
        } else {
            "Use --seconds for an orderly stop."
        }
    }
}

#[cfg(windows)]
use anyhow::Context;

#[cfg(windows)]
impl Drop for Interrupt {
    fn drop(&mut self) {
        // SAFETY: same static function pointer as registration.
        unsafe {
            SetConsoleCtrlHandler(console, 0);
        }
    }
}

#[cfg(windows)]
#[test]
fn synthetic_console_events() {
    assert_eq!(console(2), 0);
    for event in [0, 1] {
        assert_eq!(console(event), 1);
        assert!(INTERRUPTED.swap(false, Ordering::Relaxed));
    }
}
