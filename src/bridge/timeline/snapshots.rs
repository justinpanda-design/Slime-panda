//! Read-only desktop protocol. Select ticks before writing anything to stdout.
use super::*;
use std::io::Cursor;

const MAX_FRAMES: usize = 12_000;

#[derive(PartialEq)]
struct Health {
    status: &'static str,
    anchored: bool,
    hands: [bool; 2],
    issues: BTreeMap<&'static str, &'static str>,
}

fn stream(mut input: impl BufRead + Seek, mut out: impl Write) -> Result<()> {
    let mut times = Vec::new();
    let mut previous = None;
    let mut periodic = 0;
    let summary = run(&mut input, |f| {
        ensure!(
            f.us <= 180_000_000,
            "desktop replay is limited to 180 seconds"
        );
        let changed = previous.as_ref().is_none_or(|h: &Health| {
            h.status != f.status
                || h.anchored != f.anchored
                || h.hands != f.hand_ik
                || h.issues != f.input_issues
        });
        if changed {
            previous = Some(Health {
                status: f.status,
                anchored: f.anchored,
                hands: f.hand_ik,
                issues: f.input_issues.clone(),
            });
        }
        let due = f.us >= periodic * 1_000_000 / 60;
        if due {
            periodic += 1;
        }
        if due || changed {
            ensure!(times.len() < MAX_FRAMES, "too many desktop transitions");
            times.push(f.us);
        }
        Ok(())
    })?;
    let end = (summary.ticks - 1) * TICK;
    if times.last() != Some(&end) {
        ensure!(times.len() < MAX_FRAMES, "too many desktop transitions");
        times.push(end);
    }
    input.rewind()?;
    let header = serde_json::json!({"schema":"slime-panda/desktop/1","source":"synthetic","frames":times.len(),"end_us":end,"summary":summary});
    writeln!(out, "{header}")?;
    let mut selected = times.into_iter().peekable();
    let repeated = run(input, |f| {
        if selected.next_if_eq(&f.us).is_some() {
            serde_json::to_writer(&mut out, f)?;
            writeln!(out)?;
        }
        Ok(())
    })?;
    ensure!(
        selected.peek().is_none() && summary == repeated,
        "desktop replay changed during export"
    );
    out.flush()?;
    Ok(())
}

pub(crate) fn desktop(path: Option<&Path>, feet: bool) -> Result<()> {
    let out = BufWriter::new(std::io::stdout().lock());
    if let Some(path) = path {
        stream(recording::source(path)?, out)
    } else {
        let mut data = Vec::new();
        fixture::write(&mut data, feet)?;
        stream(Cursor::new(data), out)
    }
}

#[test]
fn snapshot_selection_preserves_transitions_and_last_tick() -> Result<()> {
    let mut data = Vec::new();
    fixture::write(&mut data, false)?;
    let mut bytes = Vec::new();
    stream(Cursor::new(&data), &mut bytes)?;
    let text = String::from_utf8(bytes)?;
    let mut lines = text.lines();
    let header: serde_json::Value = serde_json::from_str(lines.next().unwrap())?;
    let frames = lines
        .map(serde_json::from_str::<serde_json::Value>)
        .collect::<Result<Vec<_>, _>>()?;
    assert_eq!(header["frames"], frames.len());
    assert_eq!(frames[0]["us"], 0);
    assert_eq!(frames.last().unwrap()["us"], 2_850_000);
    assert!(
        frames
            .windows(2)
            .all(|p| p[0]["us"].as_u64() < p[1]["us"].as_u64())
    );
    assert!(
        frames
            .iter()
            .any(|f| f["us"] == 516_000 && f["status"] == "tracking")
    );
    assert!(
        frames
            .iter()
            .any(|f| f["input_issues"]["hip"] == "recovering")
    );
    data.pop();
    let mut output = Vec::new();
    assert!(stream(Cursor::new(data), &mut output).is_err());
    assert!(output.is_empty());
    Ok(())
}
