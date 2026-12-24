//! Training from the manifest-verified CMU files in `target/cmu-train`. Test-only:
//! the committed `model.bin` is the output (see `docs/prior.md`).
use super::*;
use crate::cmu;
use std::{
    path::{Path, PathBuf},
    sync::{
        Mutex,
        atomic::{AtomicUsize, Ordering},
    },
};

const STRIDE: usize = 12; // training start ticks every 100 ms
const POOL_STRIDE: usize = 12;
const DB_SIZE: usize = 20_000;
const VAL_EVERY: usize = 17;
const VAL_STRIDE: usize = 36;
const LAMBDAS: [f64; 3] = [1e-3, 1e-1, 10.];
const KNN_GRID: [(usize, f32); 6] = [
    (8, 0.1),
    (16, 0.1),
    (8, 0.25),
    (16, 0.25),
    (8, 0.5),
    (16, 0.5),
];
const KNN_VAL: usize = 3_000;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
}

#[derive(Clone)]
struct Stats {
    n: f64,
    f: [f64; NF],
    ff: Vec<f64>,
    y: [f64; 3],
    fy: Vec<f64>,
}

impl Stats {
    fn new() -> Self {
        Self {
            n: 0.,
            f: [0.; NF],
            ff: vec![0.; NF * NF],
            y: [0.; 3],
            fy: vec![0.; NF * 3],
        }
    }
    fn add(&mut self, f: &[f64; NF], y: &[f64; 3]) {
        self.n += 1.;
        for i in 0..NF {
            self.f[i] += f[i];
            for j in 0..=i {
                self.ff[i * NF + j] += f[i] * f[j];
            }
            for k in 0..3 {
                self.fy[i * 3 + k] += f[i] * y[k];
            }
        }
        for k in 0..3 {
            self.y[k] += y[k];
        }
    }
    fn merge(&mut self, o: &Stats) {
        self.n += o.n;
        for (a, b) in self.f.iter_mut().zip(&o.f) {
            *a += b;
        }
        for (a, b) in self.ff.iter_mut().zip(&o.ff) {
            *a += b;
        }
        for (a, b) in self.y.iter_mut().zip(&o.y) {
            *a += b;
        }
        for (a, b) in self.fy.iter_mut().zip(&o.fy) {
            *a += b;
        }
    }
    /// Ridge on standardized features; returns raw-feature weights then bias per axis.
    fn fit(&self, lambda: f64) -> [[f32; NF + 1]; 3] {
        let n = self.n;
        let mu: Vec<f64> = self.f.iter().map(|v| v / n).collect();
        let cov = |i: usize, j: usize| {
            let (a, b) = if i >= j { (i, j) } else { (j, i) };
            self.ff[a * NF + b] / n - mu[i] * mu[j]
        };
        let sd: Vec<f64> = (0..NF).map(|i| cov(i, i).max(0.).sqrt() + 1e-9).collect();
        let mut out = [[0f32; NF + 1]; 3];
        for k in 0..3 {
            let ybar = self.y[k] / n;
            let mut a = vec![0.; NF * (NF + 1)];
            for i in 0..NF {
                for j in 0..NF {
                    a[i * (NF + 1) + j] =
                        cov(i, j) / (sd[i] * sd[j]) + if i == j { lambda } else { 0. };
                }
                a[i * (NF + 1) + NF] = (self.fy[i * 3 + k] / n - mu[i] * ybar) / sd[i];
            }
            let w = solve(&mut a);
            let mut bias = ybar;
            for j in 0..NF {
                let wj = w[j] / sd[j];
                out[k][j] = wj as f32;
                bias -= wj * mu[j];
            }
            out[k][NF] = bias as f32;
        }
        out
    }
}

/// Gaussian elimination with partial pivoting on an `NF x (NF+1)` augmented matrix.
fn solve(a: &mut [f64]) -> Vec<f64> {
    let w = NF + 1;
    for c in 0..NF {
        let p = (c..NF)
            .max_by(|&i, &j| a[i * w + c].abs().total_cmp(&a[j * w + c].abs()))
            .unwrap();
        for k in 0..w {
            a.swap(c * w + k, p * w + k);
        }
        for r in c + 1..NF {
            let f = a[r * w + c] / a[c * w + c];
            for k in c..w {
                a[r * w + k] -= f * a[c * w + k];
            }
        }
    }
    let mut x = vec![0.; NF];
    for r in (0..NF).rev() {
        let s: f64 = (r + 1..NF).map(|k| a[r * w + k] * x[k]).sum();
        x[r] = (a[r * w + NF] - s) / a[r * w + r];
    }
    x
}

pub(crate) struct Manifest {
    pub files: Vec<PathBuf>,
}

/// Every manifest entry must exist with the recorded byte length, and nothing else
/// may be in the directory. Partial data fails. (SHA-256 and blob SHA-1 are
/// checked by `tools/verify.ps1` and at download; this crate has no hash code.)
pub(crate) fn manifest(root: &Path, csv: &Path) -> Result<Manifest> {
    let text = std::fs::read_to_string(csv)?;
    let mut files = Vec::new();
    for line in text.lines().skip(1) {
        let mut c = line.split(',');
        let (rel, bytes) = (c.next().unwrap_or(""), c.next().unwrap_or(""));
        let want: u64 = bytes.parse()?;
        // The mirror's NNN/ subject folder is flattened on disk.
        let p = root.join(rel.rsplit('/').next().unwrap_or(rel));
        let got = std::fs::metadata(&p).map_err(|e| anyhow::anyhow!("{}: {e}", p.display()))?;
        ensure!(
            got.len() == want,
            "{} is {} bytes, manifest says {want}",
            p.display(),
            got.len()
        );
        files.push(p);
    }
    ensure!(
        files.len() == 2245,
        "manifest lists {} files, expected 2245",
        files.len()
    );
    let on_disk = std::fs::read_dir(root)?.count();
    ensure!(
        on_disk == files.len(),
        "{on_disk} files on disk, manifest has {}",
        files.len()
    );
    Ok(Manifest { files })
}

type Val = (usize, X, X, f64, [f64; 3]);

struct Shard {
    stats: [Stats; 4],
    pool: Vec<[i16; 15]>,
    val: Vec<Val>,
}

fn tau_frames(r: &mut Rng) -> usize {
    12 + r.below(109) // 100 ms to 1.0 s at 120 Hz
}

fn process(path: &Path, val: bool, shard: &mut Shard) -> Result<()> {
    let frames = cmu::load(path)?;
    let xs: Vec<X> = frames.iter().map(pose_x).collect();
    let mirrored: Vec<X> = xs.iter().map(mirror).collect();
    let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("");
    let mut r = Rng(0x9E37_79B9_7F4A_7C15
        ^ stem
            .bytes()
            .fold(7u64, |h, b| h.wrapping_mul(131) + u64::from(b)));
    if val {
        for f0 in (0..xs.len()).step_by(VAL_STRIDE) {
            let t = tau_frames(&mut r);
            if f0 + t < xs.len() {
                let b = 2 + r.below(4);
                let y = V::from_slice(&xs[f0 + t][3 * (b - 1)..3 * b]).to_array();
                shard.val.push((b, xs[f0 + t], xs[f0], t as f64 / 120., y));
            }
        }
        return Ok(());
    }
    for set in [&xs, &mirrored] {
        for f0 in (r.below(STRIDE)..set.len()).step_by(STRIDE) {
            for b in 2..6 {
                for _ in 0..3 {
                    let t = tau_frames(&mut r);
                    if f0 + t >= set.len() {
                        continue;
                    }
                    let (xt, x0) = (&set[f0 + t], &set[f0]);
                    let mut y = [0.; 3];
                    for (k, v) in y.iter_mut().enumerate() {
                        *v = xt[3 * (b - 1) + k] - x0[3 * (b - 1) + k];
                    }
                    shard.stats[b - 2].add(&features(b, xt, x0, t as f64 / 120.), &y);
                }
            }
        }
        for x in set.iter().skip(r.below(POOL_STRIDE)).step_by(POOL_STRIDE) {
            shard
                .pool
                .push(std::array::from_fn(|i| Model::quantize(x[i])));
        }
    }
    Ok(())
}

fn angle_deg(a: V, b: V) -> f64 {
    Q::from_scaled_axis(a)
        .angle_between(Q::from_scaled_axis(b))
        .to_degrees()
}

pub(crate) struct Report {
    pub text: String,
}

/// Train on the manifest files; returns the model and a text report.
pub(crate) fn train(root: &Path, csv: &Path) -> Result<(Model, Report)> {
    let m = manifest(root, csv)?;
    let next = AtomicUsize::new(0);
    let total = Mutex::new(Shard {
        stats: std::array::from_fn(|_| Stats::new()),
        pool: Vec::new(),
        val: Vec::new(),
    });
    let threads = std::thread::available_parallelism()
        .map_or(4, |n| n.get())
        .min(8);
    let failed: Mutex<Option<anyhow::Error>> = Mutex::new(None);
    std::thread::scope(|s| {
        for _ in 0..threads {
            s.spawn(|| {
                let mut shard = Shard {
                    stats: std::array::from_fn(|_| Stats::new()),
                    pool: Vec::new(),
                    val: Vec::new(),
                };
                loop {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    let Some(p) = m.files.get(i) else { break };
                    if let Err(e) = process(p, i.is_multiple_of(VAL_EVERY), &mut shard) {
                        *failed.lock().unwrap() = Some(e.context(p.display().to_string()));
                        break;
                    }
                }
                let mut t = total.lock().unwrap();
                for (a, b) in t.stats.iter_mut().zip(&shard.stats) {
                    a.merge(b);
                }
                t.pool.extend(shard.pool);
                t.val.extend(shard.val);
            });
        }
    });
    if let Some(e) = failed.into_inner().unwrap() {
        return Err(e);
    }
    let mut t = total.into_inner().unwrap();
    // Thread order is not deterministic: sort before any seeded choice.
    t.pool.sort_unstable();
    t.val.sort_by(|a, b| {
        a.3.total_cmp(&b.3)
            .then(a.0.cmp(&b.0))
            .then(a.1[0].total_cmp(&b.1[0]))
    });
    ensure!(
        t.pool.len() > DB_SIZE && t.val.len() > KNN_VAL,
        "too little data"
    );
    let mut text = format!(
        "files {} (validation every {VAL_EVERY}th: {}), pool {}, samples per model {:.0}\n",
        m.files.len(),
        m.files.len().div_ceil(VAL_EVERY),
        t.pool.len(),
        t.stats[0].n
    );
    // Database: deterministic partial shuffle of the sorted pool.
    let mut r = Rng(0xDEAD_BEEF_1234_5678);
    for i in 0..DB_SIZE {
        let j = i + r.below(t.pool.len() - i);
        t.pool.swap(i, j);
    }
    let db: Vec<i16> = t.pool[..DB_SIZE].iter().flatten().copied().collect();

    let hold: f64 = t
        .val
        .iter()
        .map(|v| {
            angle_deg(
                V::from_array(v.4),
                V::from_slice(&v.2[3 * (v.0 - 1)..3 * v.0]),
            )
        })
        .sum::<f64>()
        / t.val.len() as f64;
    text += &format!(
        "validation samples {}; hold mean error {hold:.2} deg\n",
        t.val.len()
    );
    let mut best = (f64::MAX, LAMBDAS[0]);
    for &l in &LAMBDAS {
        let w: Vec<[[f32; NF + 1]; 3]> = (0..4).map(|i| t.stats[i].fit(l)).collect();
        let model = Model {
            ridge: std::array::from_fn(|i| w[i]),
            k: 1,
            w_last: 0.,
            db: vec![],
        };
        let e: f64 = t
            .val
            .iter()
            .map(|v| angle_deg(V::from_array(v.4), model.ridge(v.0, &v.1, &v.2, v.3)))
            .sum::<f64>()
            / t.val.len() as f64;
        text += &format!("ridge lambda {l}: mean error {e:.2} deg\n");
        if e < best.0 {
            best = (e, l);
        }
    }
    let ridge: [[[f32; NF + 1]; 3]; 4] = std::array::from_fn(|i| t.stats[i].fit(best.1));
    let mut model = Model {
        ridge,
        k: 8,
        w_last: 0.5,
        db,
    };
    let mut bk = (f64::MAX, KNN_GRID[0]);
    let step = t.val.len() / KNN_VAL;
    for &(k, w) in &KNN_GRID {
        model.k = k;
        model.w_last = w;
        let sel: Vec<&Val> = t.val.iter().step_by(step).take(KNN_VAL).collect();
        let e: f64 = sel
            .iter()
            .map(|v| angle_deg(V::from_array(v.4), model.knn(v.0, &v.1, &v.2)))
            .sum::<f64>()
            / sel.len() as f64;
        text += &format!(
            "knn k {k} w_last {w}: mean error {e:.2} deg ({} samples)\n",
            sel.len()
        );
        if e < bk.0 {
            bk = (e, (k, w));
        }
    }
    model.k = bk.1.0;
    model.w_last = bk.1.1;
    text += &format!(
        "chosen: ridge lambda {}, knn k {} w_last {}\n",
        best.1, model.k, model.w_last
    );
    Ok((model, Report { text }))
}

#[test]
#[ignore = "requires the full target/cmu-train corpus (2,245 files) and tools/cmu-train.csv; writes target/prior/model.bin"]
fn train_model() -> Result<()> {
    let start = std::time::Instant::now();
    let (model, report) = train(
        Path::new("target/cmu-train"),
        Path::new("tools/cmu-train.csv"),
    )?;
    std::fs::create_dir_all("target/prior")?;
    let bytes = model.to_bytes();
    std::fs::write("target/prior/model.bin", &bytes)?;
    println!(
        "{}model bytes {}, training {:.0} s",
        report.text,
        bytes.len(),
        start.elapsed().as_secs_f64()
    );
    ensure!(bytes.len() < 1_000_000);
    Ok(())
}
