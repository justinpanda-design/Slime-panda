//! Private transport fixture only. A zero-capacity side channel conveys each
//! virtual tick's byte count; only the two anonymous pipes carry protocol bytes.
use super::{Engine, Exchange, ticks};
use anyhow::{Result, ensure};
use std::{
    io::{self, Read, Write},
    sync::mpsc::{self, Receiver, SyncSender},
    thread,
};

const BUDGET: usize = 4096;
struct Sender {
    count: SyncSender<usize>,
    stream: io::PipeWriter,
}
struct Reader {
    count: Receiver<usize>,
    stream: io::PipeReader,
}

fn channel() -> io::Result<(Sender, Reader)> {
    let (reader, writer) = io::pipe()?;
    let (tx, rx) = mpsc::sync_channel(0);
    Ok((
        Sender {
            count: tx,
            stream: writer,
        },
        Reader {
            count: rx,
            stream: reader,
        },
    ))
}

impl Sender {
    fn send(&mut self, data: &[u8]) -> Result<()> {
        ensure!(data.len() <= BUDGET, "pipe tick exceeds byte budget");
        self.count.send(data.len())?;
        self.stream.write_all(data)?;
        Ok(())
    }
}
impl Reader {
    fn read(&mut self, buf: &mut Vec<u8>) -> Result<()> {
        let size = self.count.recv()?;
        ensure!(size <= BUDGET, "invalid pipe tick size");
        buf.resize(size, 0);
        self.stream.read_exact(buf)?;
        Ok(())
    }
    fn expect_eof(mut self) -> Result<()> {
        ensure!(self.stream.read(&mut [0])? == 0, "trailing pipe data");
        Ok(())
    }
}

/// Keep all blocking handshakes in the offline diagnostic. Dropping either
/// endpoint wakes its counterpart on errors, even during a rendezvous.
pub(super) fn run(
    engine: &mut Engine,
    abrupt: bool,
    final_reply: &mut Vec<u8>,
    drive: impl FnOnce(&mut Exchange<'_>) -> Result<()>,
) -> Result<(u32, u32)> {
    let (mut requests, mut input) = channel()?;
    let (mut replies, mut output) = channel()?;
    thread::scope(|scope| {
        let worker = thread::Builder::new()
            .name("bridge-fixture".into())
            .spawn_scoped(scope, move || -> Result<_> {
                let mut data = Vec::with_capacity(BUDGET);
                let mut response = Vec::with_capacity(BUDGET);
                for ms in ticks() {
                    input.read(&mut data)?;
                    // Deliberately split headers and payloads independently of
                    // the OS scheduler. Only one solve occurs per virtual tick.
                    engine.tick(ms, &data, 7, &mut response)?;
                    replies.send(&response)?;
                }
                if abrupt {
                    input.expect_eof()?;
                    engine.finish(true, &mut response)
                } else {
                    let stats = engine.finish(false, &mut response)?;
                    replies.send(&response)?;
                    input.expect_eof()?;
                    Ok(stats)
                }
            })?;
        let peer_result = (move || -> Result<()> {
            drive(&mut |_, data, response| {
                requests.send(data)?;
                output.read(response)
            })?;
            drop(requests);
            final_reply.clear();
            if !abrupt {
                output.read(final_reply)?;
            }
            output.expect_eof()
        })();
        let stats = worker
            .join()
            .map_err(|_| anyhow::anyhow!("pipe fixture worker panicked"))?;
        peer_result?;
        stats
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn pipe_matches_memory_for_both_scenarios() -> Result<()> {
        for stress in [false, true] {
            let expected = super::super::check(stress, false)?;
            let mut actual = super::super::check(stress, true)?;
            assert!(actual.pipes && actual.input_bytes > 0 && actual.output_bytes > 0);
            actual.pipes = false;
            assert!(expected == actual);
        }
        Ok(())
    }

    #[test]
    fn eof_in_middle_of_batch_fails_without_waiting_for_more_data() -> Result<()> {
        let (mut tx, mut rx) = channel()?;
        let worker = thread::spawn(move || {
            tx.count.send(8).unwrap();
            tx.stream.write_all(&[8, 0, 0, 0]).unwrap();
        });
        let err = rx.read(&mut Vec::new()).unwrap_err();
        worker.join().unwrap();
        assert_eq!(
            err.downcast_ref::<io::Error>().unwrap().kind(),
            io::ErrorKind::UnexpectedEof
        );
        Ok(())
    }
}
