//! Opt-in optical replay. See docs/imu-validation.md for provenance and timing.
use super::{Motion, Q, V, nearest};
use std::{fs::File, io::Read, path::Path};

const STEP_US: u64 = 3_500;
const STRIDE: usize = 3;
const ROW: usize = 33;
const HEADER: &[u8] = b"BROADv1\n";

fn load(path: &Path) -> Vec<(bool, Option<Q>)> {
    let cap = HEADER.len() + ROW * 200_000;
    let mut bytes = Vec::new();
    File::open(path)
        .unwrap_or_else(|e| panic!("{}: {e}", path.display()))
        .take(cap as u64 + 1)
        .read_to_end(&mut bytes)
        .unwrap();
    assert!(bytes.len() <= cap);
    let data = bytes.strip_prefix(HEADER).expect("wrong fixture version");
    let (rows, tail) = data.as_chunks::<ROW>();
    assert!(tail.is_empty());
    rows.iter()
        .map(|row| {
            assert!(row[0] <= 1);
            let (fields, _) = row[1..].as_chunks::<8>();
            let components: [[u8; 8]; 4] = fields.try_into().unwrap();
            let [w, x, y, z] = components.map(f64::from_le_bytes);
            let q = Q::from_xyzw(x, y, z, w);
            let valid = q.length_squared() != 0.;
            assert!(!valid || q.is_normalized());
            (row[0] == 1, valid.then_some(q))
        })
        .collect()
}

fn stats(mut errors: Vec<f64>) -> (f64, String) {
    let n = errors.len();
    let rms = (errors.iter().map(|x| x * x).sum::<f64>() / n as f64).sqrt();
    errors.sort_unstable_by(f64::total_cmp);
    let p95 = errors[(95 * n).div_ceil(100) - 1];
    let peak = errors[n - 1];
    (rms, format!("{rms:.3}/{p95:.3}/{peak:.3}"))
}

fn replay(samples: &[(bool, Option<Q>)], lead: usize, expected: usize) {
    let mut motion = Motion::default();
    let mut previous = None;
    let mut pending = vec![None; lead];
    let mut errors = [Vec::new(), Vec::new(), Vec::new()];
    let mut worse = [0; 2];
    for (i, &(moving, sample)) in samples.iter().enumerate() {
        // Score a frozen forecast before delivering this packet, even when
        // a longer horizon has allowed intermediate packets for later starts.
        let slot = &mut pending[i % lead];
        let forecast: Option<[Q; 3]> = slot.take();
        if let (true, Some(reference), Some(poses)) = (moving, sample, forecast) {
            let e = poses.map(|q| q.angle_between(reference).to_degrees());
            for (column, value) in errors.iter_mut().zip(e) {
                assert!(value.is_finite());
                column.push(value);
            }
            for j in 0..2 {
                worse[j] += usize::from(e[2] > e[j] + 1.);
            }
        }
        if i % STRIDE != 0 {
            continue;
        }
        let prior = previous;
        previous = sample;
        let Some(q) = sample else { continue };
        let us = i as u64 * STEP_US;
        motion.update(us, q, prior.is_some());
        if let Some(last) = prior {
            let delta = nearest(q, last) * last.conjugate();
            let advance = delta.to_scaled_axis() * (lead as f64 / STRIDE as f64);
            let raw = (Q::from_scaled_axis(advance) * q).normalize();
            // Motion includes a 4 ms presentation lead in its own prediction.
            let now = us + lead as u64 * STEP_US - 4_000;
            *slot = Some([q, raw, motion.predict(now, 1.)]);
        }
    }
    let n = errors[0].len();
    assert_eq!(n, expected, "paired observations changed");
    let [(hold_rms, hold), (_, raw), (motion_rms, predicted)] = errors.map(stats);
    println!("{n} {hold} {raw} {predicted} {}/{}", worse[0], worse[1]);
    assert!(
        motion_rms < hold_rms,
        "Motion no longer improves on hold RMS"
    );
}

// Add bounded errors only to delivered samples. The same draw at a given
// index is used for every amplitude. Targets always stay optical.
fn noisy_replay(samples: &[(bool, Option<Q>)], degrees: f64, expected: usize) {
    let mut seed = 42_u64;
    let mut draw = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        (seed >> 11) as f64 / (1_u64 << 52) as f64 - 1.
    };
    let mut motion = Motion::default();
    let mut history = [None; 2];
    let mut pending = [None; 2];
    let mut errors = [Vec::new(), Vec::new(), Vec::new(), Vec::new()];
    let mut regressions = 0;
    for (i, &(moving, reference)) in samples.iter().step_by(STRIDE).enumerate() {
        let slot = &mut pending[i % 2];
        let forecast: Option<[Q; 4]> = slot.take();
        if let (true, Some(target), Some(predictions)) = (moving, reference, forecast) {
            let e = predictions.map(|p| p.angle_between(target).to_degrees());
            assert!(e.iter().all(|v| v.is_finite()));
            regressions += usize::from(e[3] > e[2] + 1.);
            for (column, value) in errors.iter_mut().zip(e) {
                column.push(value);
            }
        }
        let jitter = V::new(draw(), draw(), draw()) * degrees.to_radians();
        let noisy = reference.map(|q| (Q::from_scaled_axis(jitter) * q).normalize());
        let [last, older] = history;
        history = [noisy, last];
        let Some(q) = noisy else { continue };
        let us = i as u64 * STEP_US * STRIDE as u64;
        motion.update(us, q, last.is_some());
        let Some(last) = last else { continue };
        let delta = (nearest(q, last) * last.conjugate()).to_scaled_axis();
        let raw = (Q::from_scaled_axis(2. * delta) * q).normalize();
        let production = motion.predict(us + 17_000, 1.);
        // Extrapolate when adjacent rotation vectors agree. Revert toward
        // production as their difference approaches the step magnitude.
        let blend = older.map_or(0., |prev| {
            let prior = (nearest(last, prev) * prev.conjugate()).to_scaled_axis();
            let signal = (delta + prior).length_squared() * 0.25;
            let residual = (delta - prior).length_squared();
            signal / (signal + residual + 0.1_f64.to_radians().powi(2))
        });
        let mixed = production
            .slerp(nearest(raw, production), blend)
            .normalize();
        *slot = Some([q, raw, production, mixed]);
    }
    assert_eq!(errors[0].len(), expected);
    let [(_, hold), (_, raw), (_, production), (_, mixed)] = errors.map(stats);
    println!("noise {degrees} {hold} {raw} {production} {mixed} worse {regressions}");
}

#[test]
#[ignore = "requires offline BROAD fixtures: python tools/imu_validate.py --fixtures"]
fn optical_replay() {
    println!("trial lead_ms n hold raw Motion (RMS/p95/peak degrees) worse_by_1deg_vs_hold/raw");
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("target/imu/broad");
    let trials = [
        ("01", [11926, 11914, 11903]),
        ("21", [11151, 11144, 11130]),
        ("39", [18752, 18750, 18746]),
    ];
    if trials
        .iter()
        .all(|(id, _)| !dir.join(format!("{id}.bin")).try_exists().unwrap())
    {
        eprintln!("Skipping BROAD: run python tools/imu_validate.py --fetch --fixtures");
        return;
    }
    for (id, counts) in trials {
        let samples = load(&dir.join(format!("{id}.bin")));
        for (lead, expected) in [STRIDE, 2 * STRIDE, 4 * STRIDE].into_iter().zip(counts) {
            print!("{id} {:.1} ", lead as f64 * STEP_US as f64 / 1000.);
            replay(&samples, lead, expected);
        }
        println!(
            "{id} 21 ms hold raw Motion blend (RMS/p95/peak degrees), worse_by_1deg_vs_Motion"
        );
        for noise in [0., 0.4, 1.5] {
            noisy_replay(&samples, noise, counts[1]);
        }
    }
}
