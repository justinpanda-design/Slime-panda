//! The gap study (docs/prior.md): every pinned clip, a leg board drops for 100 to
//! 1000 ms every 2 s, four ways of handling it. Ignored: needs the 49 clips, the
//! training manifest and the committed model.
use super::{DUR_MS, Gaps, Probe};
use crate::{
    cmu,
    prior::{Fill, Gate, Kind, Model},
    sim::{
        clip::Clip,
        profile::Profile,
        run::{Run, run_probed},
        score::{Acc, Stats},
        study::Study,
    },
};
use anyhow::{Context, Result, ensure};
use serde_json::json;
use std::{fmt::Write, path::Path};

type Variant = (Kind, Gate);
/// Index 1 must be hold: the per-clip comparison is against it.
const VARIANTS: [Variant; 9] = [
    (Kind::Off, Gate::Off),
    (Kind::Hold, Gate::Off),
    (Kind::Ridge, Gate::Off),
    (Kind::Knn, Gate::Off),
    (Kind::Ridge, Gate::Motion),
    (Kind::Ridge, Gate::Change),
    (Kind::Knn, Gate::Motion),
    (Kind::Knn, Gate::Change),
    (Kind::Knn, Gate::Conf),
];

fn vname(v: &Variant) -> String {
    format!("{}{}", v.0.name(), v.1.name())
}
const PROFILES: [Profile; 3] = [Profile::Clean, Profile::Noisy, Profile::Combined];

#[derive(Default)]
struct Agg {
    gap: [Acc; 2],
    rec: [Acc; 2],
    ticks: [usize; 2],
    ready: [usize; 2],
    all: [Acc; 2],
    ns: u128,
    fills: u64,
}

impl Agg {
    fn add(&mut self, run: &Run, probe: &Probe) {
        self.all[0].merge(&run.ankle);
        self.all[1].merge(&run.knee);
        self.ns += probe.fill.predict_ns;
        self.fills += probe.fill.filled_ticks;
        for pair in &probe.sinks {
            for (w, s) in pair.iter().enumerate() {
                let [a, k] = if w == 0 { &mut self.gap } else { &mut self.rec };
                a.merge(&s.ankle);
                k.merge(&s.knee);
                self.ticks[w] += s.ticks;
                self.ready[w] += s.ready;
            }
        }
    }
}

fn fmt(s: Option<Stats>) -> String {
    s.map_or("n/a".into(), |s| {
        format!("{:.1} / {:.1} / {:.0}", s.rms, s.p95, s.max)
    })
}

struct One {
    clip: String,
    held: bool,
    profile: usize,
    kind: usize,
    run: Run,
    probe: Probe<'static>,
}

fn dir_clips(dir: &Path) -> Result<Vec<(String, Clip)>> {
    let mut out = Vec::new();
    for f in crate::sim::clip_files(dir)? {
        let name = f
            .file_stem()
            .and_then(|s| s.to_str())
            .context("name")?
            .to_string();
        let clip = Clip::new(cmu::load(&f)?).context("short clip")?;
        out.push((name, clip));
    }
    Ok(out)
}

#[test]
#[ignore = "requires the 49 pinned clips in target/cmu-validation, target/cmu-train and src/prior/model.bin; see docs/prior.md"]
fn gap_study() -> Result<()> {
    let clips = dir_clips(Path::new("target/cmu-validation"))?;
    ensure!(
        clips.len() == 49,
        "expected the 49 pinned clips, found {}",
        clips.len()
    );
    for id in cmu::HOLDOUT {
        ensure!(clips.iter().any(|c| c.0 == id), "missing held-out {id}");
    }
    let train = crate::prior::train::manifest(
        Path::new("target/cmu-train"),
        Path::new("tools/cmu-train.csv"),
    )?;
    for (n, _) in &clips {
        ensure!(
            !train
                .files
                .iter()
                .any(|p| p.file_stem().and_then(|s| s.to_str()) == Some(n)),
            "{n} is in the training manifest"
        );
    }
    let model: &'static Model = Box::leak(Box::new(Model::from_bytes(&std::fs::read(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/src/prior/model.bin"
    ))?)?));
    let study = Study {
        gaps: Some(Gaps),
        ..Default::default()
    };
    let mut all: Vec<One> = Vec::new();
    for (name, clip) in &clips {
        for (pi, &profile) in PROFILES.iter().enumerate() {
            for (ki, &(kind, gate)) in VARIANTS.iter().enumerate() {
                let mut probe = Probe::new(Fill::new(kind, Some(model)).gated(gate));
                let run = run_probed(
                    name,
                    clip,
                    profile,
                    profile.params(),
                    1,
                    &study,
                    Some(&mut probe),
                )?;
                all.push(One {
                    clip: name.clone(),
                    held: cmu::HOLDOUT.contains(&name.as_str()),
                    profile: pi,
                    kind: ki,
                    run,
                    probe,
                });
            }
        }
    }
    let mut md = String::new();
    let mut js = Vec::new();
    for (pi, profile) in PROFILES.iter().enumerate() {
        for held in [false, true] {
            let split = if held { "held_out" } else { "development" };
            writeln!(md, "\n### {} / {split}\n", profile.name())?;
            writeln!(
                md,
                "| Fill | Gap ticks scored | Gap ankle RMS / p95 / max | Gap knee RMS / p95 / max | Recovery ankle RMS / p95 / max | Recovery knee RMS / p95 / max | Whole-clip ankle RMS / p95 / max | ns per filled tick |"
            )?;
            writeln!(md, "|---|---:|---|---|---|---|---|---:|")?;
            for (ki, kind) in VARIANTS.iter().enumerate() {
                let mut a = Agg::default();
                let mut clips_n = 0;
                for o in all
                    .iter()
                    .filter(|o| o.profile == pi && o.kind == ki && o.held == held)
                {
                    a.add(&o.run, &o.probe);
                    clips_n += 1;
                }
                let ns = if a.fills > 0 {
                    a.ns as f64 / a.fills as f64
                } else {
                    0.
                };
                writeln!(
                    md,
                    "| {} | {}/{} | {} | {} | {} | {} | {} | {:.0} |",
                    vname(kind),
                    a.ready[0],
                    a.ticks[0],
                    fmt(a.gap[0].stats()),
                    fmt(a.gap[1].stats()),
                    fmt(a.rec[0].stats()),
                    fmt(a.rec[1].stats()),
                    fmt(a.all[0].stats()),
                    ns
                )?;
                js.push(json!({"profile": profile.name(), "split": split, "fill": vname(kind), "clips": clips_n,
                    "gap_ticks": a.ticks[0], "gap_ready": a.ready[0], "rec_ticks": a.ticks[1], "rec_ready": a.ready[1],
                    "gap_ankle": a.gap[0].stats(), "gap_knee": a.gap[1].stats(),
                    "rec_ankle": a.rec[0].stats(), "rec_knee": a.rec[1].stats(),
                    "whole_ankle": a.all[0].stats(), "whole_knee": a.all[1].stats(), "ns_per_filled_tick": ns}));
            }
        }
    }
    // Per-clip comparison against hold, over the identical gap and recovery ticks.
    let mut regress = String::new();
    let stat = |o: &One| {
        let mut acc = Acc::default();
        let mut ready = 0;
        for pair in &o.probe.sinks {
            for s in pair {
                acc.merge(&s.ankle);
                ready += s.ready;
            }
        }
        (acc.stats(), ready)
    };
    for (pi, profile) in PROFILES.iter().enumerate() {
        for held in [false, true] {
            let split = if held { "held_out" } else { "development" };
            for (ki, var) in VARIANTS.iter().enumerate().skip(2) {
                let (mut better, mut worse, mut tail, mut tail5, mut n) = (0, 0, 0, 0, 0);
                let mut worst = (f64::MIN, "");
                for (name, _) in clips
                    .iter()
                    .filter(|c| cmu::HOLDOUT.contains(&c.0.as_str()) == held)
                {
                    let pick = |k: usize| {
                        all.iter()
                            .find(|o| o.profile == pi && o.kind == k && &o.clip == name)
                            .unwrap()
                    };
                    let ((v, vr), (h, hr)) = (stat(pick(ki)), stat(pick(1)));
                    ensure!(vr == hr, "{name}: fills must score the same ticks");
                    let (Some(v), Some(h)) = (v, h) else { continue };
                    n += 1;
                    if v.max - h.max > worst.0 {
                        worst = (v.max - h.max, name);
                    }
                    if v.rms < h.rms - 0.05 {
                        better += 1;
                    } else if v.rms > h.rms + 0.05 {
                        worse += 1;
                    }
                    if v.max > h.max + 5. {
                        tail5 += 1;
                        writeln!(
                            regress,
                            "- TAIL5 {} {split} {} {name}: max {:.0} vs hold {:.0}",
                            profile.name(),
                            vname(var),
                            v.max,
                            h.max
                        )?;
                    }
                    if v.max > h.max + 20. {
                        tail += 1;
                    }
                }
                writeln!(
                    md,
                    "\nPer clip, {} {split} {} against hold: better {better}, worse {worse}, max worse by over 5 mm {tail5}, over 20 mm {tail} (of {n}); worst max regression {:.0} mm on {}.",
                    profile.name(),
                    vname(var),
                    worst.0,
                    worst.1
                )?;
            }
        }
    }
    // Stratified by how far the lost board's true orientation turned during the gap.
    writeln!(
        md,
        "\n### Gap ankle RMS (mm) by hidden rotation of the lost board (all profiles, both splits)\n"
    )?;
    write!(md, "| Hidden rotation | Gaps | native scored |")?;
    for v in &VARIANTS[1..] {
        write!(md, " {} |", vname(v))?;
    }
    writeln!(
        md,
        "\n|---|---:|---:{}",
        "|---:".repeat(VARIANTS.len() - 1) + "|"
    )?;
    for (lo, hi) in [(0., 10.), (10., 30.), (30., 360.)] {
        let mut cells = Vec::new();
        let mut n = 0;
        for ki in 0..VARIANTS.len() {
            let mut acc = Acc::default();
            let mut ready = 0;
            n = 0;
            for o in all.iter().filter(|o| o.kind == ki) {
                let clip = &clips.iter().find(|c| c.0 == o.clip).unwrap().1;
                for (k, pair) in o.probe.sinks.iter().enumerate() {
                    let (b, from, to) = Gaps::nth(k as u64);
                    let turn = clip.truth(from)[b]
                        .angle_between(clip.truth(to.min(clip.end_us()))[b])
                        .to_degrees();
                    if turn >= lo && turn < hi {
                        acc.merge(&pair[0].ankle);
                        ready += pair[0].ready;
                        n += 1;
                    }
                }
            }
            cells.push(if ki == 0 {
                format!("{ready}")
            } else {
                acc.stats()
                    .map_or("n/a".into(), |s| format!("{:.1}", s.rms))
            });
        }
        writeln!(
            md,
            "| {lo:.0} to {hi:.0} deg | {n} | {} |",
            cells.join(" | ")
        )?;
    }
    writeln!(md, "\nGap durations: {DUR_MS:?} ms.\n\n{regress}")?;
    std::fs::create_dir_all("target/prior")?;
    std::fs::write("target/prior/results.md", &md)?;
    std::fs::write(
        "target/prior/results.json",
        serde_json::to_string_pretty(&js)?,
    )?;
    println!("{md}");
    Ok(())
}
