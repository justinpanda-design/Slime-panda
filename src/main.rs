mod baseline;
mod body;
mod bridge;
mod calibration;
mod cmu;
mod connectivity;
mod motion;
mod prior;
mod space;
use panda_protocol as protocol;
mod recording;
use recording::{load, output, write};
mod registry;
mod report;
mod server;
mod sim;
mod skeleton;
mod tracking;
mod viewer;
use anyhow::{Context, Result, ensure};
use clap::{Parser, Subcommand};
use protocol::{Packet, Quat};
use std::{
    collections::HashMap,
    io::Write,
    net::{SocketAddrV4, UdpSocket},
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

#[derive(Parser)]
#[command(
    version,
    name = "SlimePanda",
    about = "Slime Panda | real-time tracker server and diagnostics"
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}
#[test]
fn command_groups_are_unique() {
    use clap::CommandFactory;
    Cli::command().debug_assert();
}
#[derive(Subcommand)]
enum Command {
    /// Open the local graphical tracker dashboard
    Dashboard(server::panel::Settings),
    /// Stream validated offline snapshots for the Windows desktop client
    DesktopReplay {
        /// Local synthetic SVN3 file; omit for the built-in example
        input: Option<PathBuf>,
        /// Use the built-in eight-board example
        #[arg(long, conflicts_with = "input")]
        feet: bool,
    },
    /// Write a synthetic SVN3 session with staggered IMUs, anchors, faults and a reset
    SessionDemo {
        output: PathBuf,
        /// Include measured foot orientations (eight boards instead of six)
        #[arg(long)]
        feet: bool,
    },
    /// Replay SVN3 through a local mock driver and optionally export Motion Lab HTML or JSONL
    SessionCheck {
        input: PathBuf,
        #[arg(long)]
        output: Option<PathBuf>,
    },
    /// Score the knee constraint on a local CMU MotionBuilder BVH file
    CmuCheck { input: PathBuf },
    /// Drive the whole pipeline from CMU mocap through virtual IMUs and network (JSON)
    MocapSim(sim::Options),
    /// Compare clean and lossy six-board motion with seeded network faults
    NetworkCheck {
        #[arg(long, default_value_t = 42)]
        seed: u64,
        /// Ten virtual seconds per cycle per profile
        #[arg(long,default_value_t=10,value_parser=clap::value_parser!(u32).range(1..=8640))]
        cycles: u32,
    },
    /// Run offline six-board motion, packet faults and bridge recovery (10 s per cycle)
    SoakCheck {
        #[arg(long,default_value_t=6,value_parser=clap::value_parser!(u32).range(1..=8640))]
        cycles: u32,
    },
    /// Measure planted ankle estimates and shin dropout with six synthetic boards
    StanceCheck {
        /// Compare alternating leg lifts with noise and yaw drift
        #[arg(long)]
        stress: bool,
    },
    /// Exercise an isolated protocol-2 peer, synthetic trackers and the body solver
    BridgeCheck {
        /// Exchange protocol bytes over private OS pipes with a worker thread
        #[arg(long)]
        pipes: bool,
        /// Inject blocked writes, late activation and an abrupt disconnect
        #[arg(long)]
        stress: bool,
        /// Repeat the complete two-session scenario and report wall-clock times
        #[arg(long,value_parser=clap::value_parser!(u32).range(1..=1000))]
        runs: Option<u32>,
    },
    /// Run the tracker server on a trusted private network. Close SlimeVR first.
    Serve(server::Options),
    /// Reconstruct an SVN1 or SVN2 recording to JSON lines or an interactive HTML replay
    Solve(skeleton::Solve),
    /// Generate an interactive synthetic movement demonstration
    Demo { output: PathBuf },
    /// Set a saved sensor role while the server is stopped. Use '-' to clear it.
    Assign {
        board: u16,
        sensor: u8,
        role: String,
        #[arg(long)]
        state: Option<PathBuf>,
    },
    /// Run the live tracking engine on a recording at virtual 500 Hz
    Evaluate { input: PathBuf },
    /// Score the first 120 seconds of a six-board validation recording
    Baseline { input: PathBuf },
    /// Offline type-17 decoding and sequence benchmark, matching tools/Reference.java
    WireBench,
    /// Standalone tracker endpoint. Close SlimeVR Server first. Use a trusted private LAN.
    Record {
        output: PathBuf,
        #[arg(long, default_value = "0.0.0.0:6969")]
        bind: SocketAddrV4,
        #[arg(long,default_value_t=60,value_parser=clap::value_parser!(u32).range(1..=3600))]
        seconds: u32,
    },
    /// Six simulated boards, 100 Hz. First 2 seconds still, then sinusoidal yaw.
    Simulate {
        output: PathBuf,
        #[arg(long,default_value_t=10,value_parser=clap::value_parser!(u32).range(3..=600))]
        seconds: u32,
        /// Omit every Nth packet per board; 0 disables loss
        #[arg(long,default_value_t=0,value_parser=clap::value_parser!(u64).range(0..=1_000_000))]
        drop_every: u64,
        /// Peak deterministic angular disturbance
        #[arg(long, default_value_t = 0.0)]
        noise_deg: f64,
        /// Hold traffic at 2.5 seconds, then release queued packets together
        #[arg(long,default_value_t=0,value_parser=clap::value_parser!(u64).range(0..=400))]
        stall_ms: u64,
    },
    /// Analyze in arrival order using recorded time; writes JSON to stdout
    Replay { input: PathBuf },
    /// Play normalized datagrams to stdout in real time, as JSON lines
    Play { input: PathBuf },
    /// Repeat in-memory analysis, excluding disk and JSON decoding
    Bench {
        input: PathBuf,
        #[arg(long,default_value_t=30,value_parser=clap::value_parser!(u32).range(1..=1000))]
        runs: u32,
    },
    /// Compare matched clean and impaired runs by board and sensor
    Compare {
        baseline: PathBuf,
        candidate: PathBuf,
    },
}

fn record(socket: UdpSocket, seconds: u32, path: &Path) -> Result<()> {
    socket.set_read_timeout(Some(Duration::from_millis(50)))?;
    let mut peers = HashMap::new();
    let mut buf = [0; 65535];
    let mut w = output(path, false)?;
    eprintln!("Listening on {} for {seconds}s", socket.local_addr()?);
    let start = Instant::now();
    let mut heartbeat = start;
    let mut status = start;
    let (mut bad, mut samples) = (0, 0);
    while start.elapsed() < Duration::from_secs(seconds.into()) {
        if heartbeat.elapsed() >= Duration::from_millis(500) {
            let mut beat = [0; 12];
            beat[3] = 1;
            for addr in peers.keys() {
                socket.send_to(&beat, addr)?;
            }
            heartbeat = Instant::now();
            w.flush()?;
            if status.elapsed() >= Duration::from_secs(5) {
                eprintln!(
                    "{}s: {} boards, {samples} rotations, {bad} malformed",
                    start.elapsed().as_secs(),
                    peers.len()
                );
                status = Instant::now();
            }
        }
        let (n, addr) = match socket.recv_from(&mut buf) {
            Ok(x) => x,
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                continue;
            }
            Err(e) => return Err(e.into()),
        };
        let us = start.elapsed().as_micros() as u64;
        let Ok(mut p) = protocol::decode(&buf[..n], us, 0) else {
            bad += 1;
            continue;
        };
        if p.kind == 3 {
            if !peers.contains_key(&addr) {
                if peers.len() >= 64 {
                    continue;
                }
                let id = peers.len() as u16 + 1;
                peers.insert(addr, id);
                eprintln!("Board {id} connected");
            }
            let mut reply = [0; 64];
            reply[..13].copy_from_slice(b"\x03Hey OVR =D 5");
            socket.send_to(&reply, addr)?;
        }
        let Some(&id) = peers.get(&addr) else {
            continue;
        };
        p.board = id;
        for &(sensor, status) in &p.metadata.sensors {
            socket.send_to(&[0, 0, 0, 15, sensor, status], addr)?;
        }
        if p.metadata.features {
            socket.send_to(&[0, 0, 0, 22, 0, 0, 0, 0, 0, 0, 0, 0, 3], addr)?;
        }
        samples += p.rotations.len();
        write(&mut w, &p)?;
    }
    recording::finish(w, 0)?;
    eprintln!(
        "{} boards, {samples} rotations, {bad} malformed datagrams",
        peers.len()
    );
    ensure!(
        samples > 0,
        "no rotations recorded; check server, network and firewall"
    );
    Ok(())
}

fn motion(us: u64, board: u16, noise: f64) -> Quat {
    let t = us.saturating_sub(2_000_000) as f64 / 1e6;
    let yaw = 45. * (t * 3. + board as f64).sin() - 45. * (board as f64).sin() + noise;
    let (s, c) = (yaw.to_radians() / 2.).sin_cos();
    [0., s, 0., c]
}

#[test]
fn loopback_tracker() {
    let server = UdpSocket::bind("127.0.0.1:0").unwrap();
    let tracker = UdpSocket::bind("127.0.0.1:0").unwrap();
    tracker.connect(server.local_addr().unwrap()).unwrap();
    tracker
        .set_read_timeout(Some(Duration::from_secs(2)))
        .unwrap();
    let path = std::env::temp_dir().join(format!("slime-loop-{}.svr", std::process::id()));
    let output = path.clone();
    let task = std::thread::spawn(move || record(server, 1, &output));
    let mut handshake = [0; 47];
    handshake[3] = 3;
    handshake[39] = 23;
    tracker.send(&handshake).unwrap();
    let mut buf = [0; 64];
    assert_eq!(tracker.recv(&mut buf).unwrap(), 64);
    assert_eq!(&buf[..13], b"\x03Hey OVR =D 5");
    tracker
        .send(&[0, 0, 0, 15, 0, 0, 0, 0, 0, 0, 0, 1, 0, 1])
        .unwrap();
    assert_eq!(tracker.recv(&mut buf).unwrap(), 6);
    assert_eq!(&buf[..6], &[0, 0, 0, 15, 0, 1]);
    tracker
        .send(&[0, 0, 0, 22, 0, 0, 0, 0, 0, 0, 0, 2, 1])
        .unwrap();
    assert_eq!(tracker.recv(&mut buf).unwrap(), 13);
    assert_eq!(buf[12], 3);
    let mut rot = [0; 31];
    rot[3] = 17;
    rot[11] = 3;
    rot[13] = 1;
    rot[26..30].copy_from_slice(&1f32.to_be_bytes());
    tracker.send(&rot).unwrap();
    assert_eq!(tracker.recv(&mut buf).unwrap(), 12);
    assert_eq!(buf[3], 1);
    task.join().unwrap().unwrap();
    let (sim, packets) = load(&path).unwrap();
    assert!(!sim);
    assert_eq!(packets.len(), 4);
    assert_eq!(packets[3].rotations, vec![(0, [0., 0., 0., 1.])]);
    std::fs::remove_file(path).unwrap();
}
fn benchmark(runs: u32, mut run: impl FnMut() -> Result<()>) -> Result<serde_json::Value> {
    run()?;
    let mut times = Vec::with_capacity(runs as usize);
    for _ in 0..runs {
        let start = Instant::now();
        run()?;
        times.push(start.elapsed().as_nanos());
    }
    times.sort_unstable();
    let percentile = |p: usize| times[(p * times.len()).div_ceil(100) - 1];
    Ok(
        serde_json::json!({"runs":runs,"median_ns":percentile(50),"p95_ns":percentile(95),"p99_ns":percentile(99),"worst_ns":percentile(100)}),
    )
}

fn main() -> Result<()> {
    match Cli::parse().command {
        Command::Dashboard(settings) => server::panel::open(settings)?,
        Command::DesktopReplay { input, feet } => {
            bridge::timeline::desktop(input.as_deref(), feet)?
        }
        Command::SessionDemo { output, feet } => bridge::timeline::demo(&output, feet)?,
        Command::SessionCheck { input, output } => println!(
            "{}",
            serde_json::to_string_pretty(&bridge::timeline::check(&input, output.as_deref())?)?
        ),
        Command::CmuCheck { input } => {
            println!("{}", serde_json::to_string_pretty(&cmu::check(&input)?)?)
        }
        Command::MocapSim(options) => {
            println!("{}", serde_json::to_string_pretty(&sim::run(options)?)?)
        }
        Command::NetworkCheck { seed, cycles } => println!(
            "{}",
            serde_json::to_string_pretty(&bridge::soak::network::run(seed, cycles)?)?
        ),
        Command::SoakCheck { cycles } => println!(
            "{}",
            serde_json::to_string_pretty(&bridge::soak::run(cycles)?)?
        ),
        Command::StanceCheck { stress } => {
            let json = if stress {
                serde_json::to_string_pretty(&bridge::stance::stress()?)?
            } else {
                serde_json::to_string_pretty(&bridge::stance::check()?)?
            };
            println!("{json}");
        }
        Command::BridgeCheck {
            runs,
            stress,
            pipes,
        } => {
            let reference = bridge::check(stress, pipes)?;
            let mut report = serde_json::to_value(&reference)?;
            if let Some(n) = runs {
                report["scenario_timing"] = benchmark(n, || {
                    ensure!(
                        bridge::check(stress, pipes)? == reference,
                        "non-deterministic scenario"
                    );
                    Ok(())
                })?;
            }
            println!("{}", serde_json::to_string_pretty(&report)?);
        }
        Command::Solve(args) => skeleton::replay(args)?,
        Command::Demo { output } => skeleton::demo(&output)?,
        Command::WireBench => tracking::wire_bench()?,
        Command::Serve(opts) => server::run(opts)?,
        Command::Assign {
            board,
            sensor,
            role,
            state,
        } => registry::assign(state, board, sensor, role)?,
        Command::Baseline { input } => {
            let mut capture = recording::open(&input)?;
            let mut analysis = baseline::Analysis::default();
            while let Some(packet) = capture.next_packet()? {
                analysis.push(&packet);
            }
            println!(
                "{}",
                serde_json::to_string_pretty(
                    &analysis.finish(capture.sim, capture.recorder_drops)
                )?
            );
        }
        Command::Evaluate { input } => {
            let mut capture = recording::open(&input)?;
            let mut evaluation = tracking::Evaluation::default();
            while let Some(packet) = capture.next_packet()? {
                evaluation.push(&packet);
            }
            println!("{}", serde_json::to_string_pretty(&evaluation.finish())?);
        }
        Command::Record {
            bind,
            seconds,
            output,
        } => record(
            UdpSocket::bind(bind).context("UDP bind failed; close competing servers")?,
            seconds,
            &output,
        )?,
        Command::Simulate {
            output: path,
            seconds,
            drop_every,
            noise_deg,
            stall_ms,
        } => {
            ensure!(drop_every != 1, "dropping every packet leaves no data");
            ensure!(
                (0.0..=180.).contains(&noise_deg),
                "noise must be 0..180 degrees"
            );
            let mut w = output(&path, true)?;
            for i in 0..u64::from(seconds) * 100 {
                let sample_us = i * 10000;
                let us = if sample_us >= 2_500_000 {
                    sample_us.max(2_500_000 + stall_ms * 1000)
                } else {
                    sample_us
                };
                for board in 1..=6 {
                    let seq = i + 1;
                    if drop_every > 0 && (seq + board as u64).is_multiple_of(drop_every) {
                        continue;
                    }
                    let noise = noise_deg * (i as f64 * 2.31 + board as f64).sin();
                    write(
                        &mut w,
                        &Packet {
                            metadata: Default::default(),
                            us,
                            board,
                            seq,
                            kind: 17,
                            rotations: vec![(0, motion(sample_us, board, noise))],
                            rssi: None,
                        },
                    )?;
                }
            }
            recording::finish(w, 0)?;
        }
        Command::Play { input } => {
            let (mut packets, base, _) = recording::validated(&input)?;
            let start = Instant::now();
            let mut out = std::io::stdout().lock();
            while let Some(p) = packets.next_packet()? {
                let target = Duration::from_micros(p.us - base);
                if let Some(wait) = target.checked_sub(start.elapsed()) {
                    std::thread::sleep(wait);
                }
                write(&mut out, &p)?;
            }
        }
        Command::Replay { input } => {
            let (_, report) = report::read(&input)?;
            println!("{}", serde_json::to_string_pretty(&report)?);
        }
        Command::Bench { input, runs } => {
            let (sim, p) = load(&input)?;
            let mut summary = benchmark(runs, || {
                std::hint::black_box(report::analyze(sim, &p));
                Ok(())
            })?;
            summary["packets"] = p.len().into();
            summary["median_ns_per_packet"] =
                (summary["median_ns"].as_f64().unwrap() / p.len() as f64).into();
            println!("{summary}");
        }
        Command::Compare {
            baseline,
            candidate,
        } => {
            let (a, x) = report::read(&baseline)?;
            let (b, y) = report::read(&candidate)?;
            ensure!(a == b, "capture types differ");
            report::compare(x, y)?;
        }
    }
    Ok(())
}
