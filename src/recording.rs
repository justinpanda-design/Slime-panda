//! Normalized datagrams. The terminal count distinguishes an orderly close
//! from an interrupted capture and reports loss at the recorder queue.
use crate::{Packet, protocol};
use anyhow::{Context, Result, ensure};
use std::{
    fs::File,
    io::{BufRead, BufReader, BufWriter, Read, Seek, Write},
    path::Path,
};

#[cfg(test)]
mod pipeline;

pub fn output(path: &Path, sim: bool) -> Result<BufWriter<File>> {
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    let mut w =
        BufWriter::new(File::create_new(path).context("creating recording (will not overwrite)")?);
    writeln!(w, "SVN2 {}", if sim { "sine" } else { "live" })?;
    Ok(w)
}

pub fn write(w: &mut impl Write, p: &Packet) -> Result<()> {
    serde_json::to_writer(&mut *w, p)?;
    writeln!(w)?;
    Ok(())
}

pub fn finish(mut w: impl Write, dropped: u64) -> Result<()> {
    writeln!(w, "END {dropped}")?;
    w.flush()?;
    Ok(())
}

pub fn load(path: &Path) -> Result<(bool, Vec<Packet>)> {
    let mut reader = open(path)?;
    let mut packets = Vec::new();
    while let Some(packet) = reader.next_packet()? {
        packets.push(packet);
    }
    Ok((reader.sim, packets))
}

#[cfg(test)]
pub struct Capture {
    pub sim: bool,
    pub packets: Vec<Packet>,
    pub recorder_drops: Option<u64>,
}

pub fn open(path: &Path) -> Result<Reader<BufReader<File>>> {
    Reader::new(source(path)?)
}

pub(crate) fn source(path: &Path) -> Result<BufReader<File>> {
    let mut options = File::options();
    options.read(true);
    // Keep the same immutable handle across preflight and playback on Windows.
    #[cfg(windows)]
    {
        use std::os::windows::fs::OpenOptionsExt;
        options.share_mode(1); // FILE_SHARE_READ
    }
    let file = options.open(path)?;
    ensure!(
        file.metadata()?.len() <= 512 * 1024 * 1024,
        "capture exceeds 512 MiB replay limit"
    );
    Ok(BufReader::new(file))
}

/// Commands with visible side effects must reject even a malformed final
/// record before creating files, opening registry state or emitting packets.
pub fn validated(path: &Path) -> Result<(Reader<BufReader<File>>, u64, u64)> {
    let mut reader = open(path)?;
    let first = reader.next_packet()?.context("no packets")?.us;
    while reader.next_packet()?.is_some() {}
    let last = reader.last;
    let mut input = reader.input;
    input.rewind()?;
    let mut reader = Reader::new(input)?;
    reader.warn = false;
    Ok((reader, first, last))
}

pub struct Reader<R> {
    input: R,
    line: String,
    v2: bool,
    pub sim: bool,
    pub recorder_drops: Option<u64>,
    count: usize,
    last: u64,
    done: bool,
    warn: bool,
}

impl<R: BufRead> Reader<R> {
    fn new(mut input: R) -> Result<Self> {
        let mut line = String::new();
        input.by_ref().take(32).read_line(&mut line)?;
        ensure!(line.ends_with('\n'), "incomplete recording header");
        let (v2, sim) = match line.trim_end() {
            "SVN1 live" => (false, false),
            "SVN1 sine" => (false, true),
            "SVN2 live" => (true, false),
            "SVN2 sine" => (true, true),
            _ => anyhow::bail!("unsupported recording"),
        };
        Ok(Self {
            input,
            line,
            v2,
            sim,
            recorder_drops: None,
            count: 0,
            last: 0,
            done: false,
            warn: true,
        })
    }

    pub fn next_packet(&mut self) -> Result<Option<Packet>> {
        if self.done {
            return Ok(None);
        }
        const LIMIT: u64 = 1024 * 1024;
        let line = &mut self.line;
        line.clear();
        let n = self.input.by_ref().take(LIMIT).read_line(line)?;
        if n == 0 {
            ensure!(!self.v2, "incomplete SVN2 recording: missing END marker");
            ensure!(self.count > 0, "no packets");
            self.done = true;
            return Ok(None);
        }
        let number = self.count + 2;
        ensure!((n as u64) < LIMIT, "oversized line {number}");
        if self.v2
            && let Some(value) = line.strip_prefix("END ")
        {
            ensure!(
                line.ends_with('\n') && self.input.fill_buf()?.is_empty(),
                "invalid END marker"
            );
            let dropped = value.trim_end().parse::<u64>().context("bad drop count")?;
            ensure!(self.count > 0, "no packets");
            self.recorder_drops = Some(dropped);
            if self.warn && dropped > 0 {
                eprintln!(
                    "Warning: recording queue dropped {dropped} packets; sequence holes may be local."
                );
            }
            self.done = true;
            return Ok(None);
        }
        ensure!(
            self.count < 4_000_000,
            "replay limited to four million packets"
        );
        let mut p: Packet = serde_json::from_str(line).with_context(|| format!("line {number}"))?;
        ensure!(p.us >= self.last, "time reversed at line {number}");
        ensure!(
            (1..=64).contains(&p.board),
            "invalid board at line {number}"
        );
        ensure!(
            p.metadata
                .battery_percent
                .is_none_or(|v| (0.0..=100.).contains(&v)),
            "invalid battery at line {number}"
        );
        if !self.v2 {
            ensure!(
                p.metadata == protocol::Metadata::default(),
                "unexpected metadata in SVN1"
            );
        }
        self.last = p.us;
        for (_, q) in &mut p.rotations {
            *q = protocol::unit(*q)?;
        }
        self.count += 1;
        Ok(Some(p))
    }
}

#[cfg(test)]
fn parse(input: impl BufRead) -> Result<Capture> {
    let mut reader = Reader::new(input)?;
    let mut packets = Vec::new();
    while let Some(p) = reader.next_packet()? {
        packets.push(p);
    }
    Ok(Capture {
        sim: reader.sim,
        packets,
        recorder_drops: reader.recorder_drops,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    const LEGACY: &str = "SVN1 live\n{\"us\":10000,\"board\":1,\"seq\":2,\"kind\":17,\"rotations\":[[0,[0,0,0,1]]],\"rssi\":null}\n";

    #[test]
    fn fragmented_stream_checks_the_tail_and_limits() {
        let data = LEGACY.replace("SVN1", "SVN2");
        for capacity in [1, 2, 7, 32, 4096] {
            let valid = format!("{data}END 4\n").replace('\n', "\r\n");
            let mut input =
                Reader::new(BufReader::with_capacity(capacity, valid.as_bytes())).unwrap();
            assert_eq!(input.next_packet().unwrap().unwrap().us, 10000);
            assert_eq!(input.recorder_drops, None);
            assert!(input.next_packet().unwrap().is_none());
            assert!(input.next_packet().unwrap().is_none());
            assert_eq!(input.recorder_drops, Some(4));
        }
        let (_, p) = LEGACY.split_once('\n').unwrap();
        for bad in [
            p.replace("10000", "9999"),
            p.replace("\"board\":1", "\"board\":65"),
            " ".repeat(1024 * 1024),
        ] {
            let text = format!("{data}{bad}END 0\n");
            let mut input = Reader::new(text.as_bytes()).unwrap();
            assert!(input.next_packet().unwrap().is_some());
            assert!(input.next_packet().is_err());
        }
        let mut input = Reader::new(LEGACY.as_bytes()).unwrap();
        input.count = 4_000_000;
        assert!(input.next_packet().is_err());
        assert!(parse(&b"SVN2 sine\nEND 0\n"[..]).is_err());
    }
    #[test]
    fn legacy_and_interrupted_captures() {
        let Capture {
            sim,
            packets,
            recorder_drops,
        } = parse(LEGACY.as_bytes()).unwrap();
        assert_eq!(recorder_drops, None);
        assert!(!sim);
        assert_eq!(packets[0].rotations[0].1, [0., 0., 0., 1.]);
        let data = LEGACY.replace("SVN1", "SVN2");
        for suffix in ["", "END 0", "END -1\n", "END 0\n{}\n"] {
            assert!(parse(format!("{data}{suffix}").as_bytes()).is_err());
        }
        assert!(parse(LEGACY.replace("SVN1", "SVN3").as_bytes()).is_err());
    }

    #[test]
    fn replay_honors_failed_sensor_until_restored() {
        let mut capture = b"SVN2 live\n".to_vec();
        for (seq, status) in [(1, 2), (2, 1)] {
            let mut p = parse(LEGACY.as_bytes()).unwrap().packets.remove(0);
            p.seq = seq;
            p.us *= seq;
            p.metadata.sensors.push((0, status));
            p.metadata.battery_percent = Some(75.);
            write(&mut capture, &p).unwrap();
        }
        finish(&mut capture, 3).unwrap();
        let Capture {
            packets,
            recorder_drops,
            ..
        } = parse(&capture[..]).unwrap();
        assert_eq!(recorder_drops, Some(3));
        assert_eq!(packets[0].metadata.battery_percent, Some(75.));
        assert_eq!(crate::tracking::evaluate(&packets[..1])[&1].rotations, 0);
        assert_eq!(crate::tracking::evaluate(&packets)[&1].rotations, 1);
    }
}
