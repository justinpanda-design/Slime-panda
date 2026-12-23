//! Normalized datagrams. The terminal count distinguishes an orderly close
//! from an interrupted capture and reports loss at the recorder queue.
use crate::{Packet, protocol};
use anyhow::{Context, Result, ensure};
use std::{
    fs::File,
    io::{BufRead, BufReader, BufWriter, Read, Write},
    path::Path,
};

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
    let capture = load_capture(path)?;
    Ok((capture.sim, capture.packets))
}

pub struct Capture {
    pub sim: bool,
    pub packets: Vec<Packet>,
    pub recorder_drops: Option<u64>,
}

pub fn load_capture(path: &Path) -> Result<Capture> {
    let file = File::open(path)?;
    ensure!(
        file.metadata()?.len() <= 512 * 1024 * 1024,
        "capture exceeds 512 MiB replay limit"
    );
    parse(BufReader::new(file))
}

fn parse(mut input: impl BufRead) -> Result<Capture> {
    const LIMIT: u64 = 1024 * 1024;
    let mut line = String::new();
    input.by_ref().take(32).read_line(&mut line)?;
    let (v2, sim) = match line.trim_end() {
        "SVN1 live" => (false, false),
        "SVN1 sine" => (false, true),
        "SVN2 live" => (true, false),
        "SVN2 sine" => (true, true),
        _ => anyhow::bail!("unsupported recording"),
    };
    let mut packets = Vec::new();
    let mut recorder_drops = None;
    let mut last = 0;
    loop {
        line.clear();
        let n = input.by_ref().take(LIMIT).read_line(&mut line)?;
        if n == 0 {
            ensure!(!v2, "incomplete SVN2 recording: missing END marker");
            break;
        }
        let number = packets.len() + 2;
        ensure!((n as u64) < LIMIT, "oversized line {number}");
        if v2 && let Some(value) = line.strip_prefix("END ") {
            ensure!(
                line.ends_with('\n') && input.fill_buf()?.is_empty(),
                "invalid END marker"
            );
            let dropped = value.trim_end().parse::<u64>().context("bad drop count")?;
            recorder_drops = Some(dropped);
            if dropped > 0 {
                eprintln!(
                    "Warning: recording queue dropped {dropped} packets; sequence holes may be local."
                );
            }
            break;
        }
        ensure!(
            packets.len() < 4_000_000,
            "replay limited to four million packets"
        );
        let mut p: Packet =
            serde_json::from_str(&line).with_context(|| format!("line {number}"))?;
        ensure!(p.us >= last, "time reversed at line {number}");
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
        if !v2 {
            ensure!(
                p.metadata == protocol::Metadata::default(),
                "unexpected metadata in SVN1"
            );
        }
        last = p.us;
        for (_, q) in &mut p.rotations {
            *q = protocol::unit(*q)?;
        }
        packets.push(p);
    }
    ensure!(!packets.is_empty(), "no packets");
    Ok(Capture {
        sim,
        packets,
        recorder_drops,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    const LEGACY: &str = "SVN1 live\n{\"us\":10000,\"board\":1,\"seq\":2,\"kind\":17,\"rotations\":[[0,[0,0,0,1]]],\"rssi\":null}\n";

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
