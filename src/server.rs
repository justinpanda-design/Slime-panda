use crate::{
    protocol,
    registry::Store,
    tracking::{Board, Liveness, Snapshot, TICK, TIMEOUT},
};
use anyhow::{Context, Result, ensure};
use clap::Args;
pub mod panel;
mod profile;
mod shutdown;
#[cfg(test)]
mod stress;
#[cfg(test)]
mod tests;
use std::{
    collections::{BTreeMap, HashMap},
    io::{self, IsTerminal},
    net::{SocketAddr, SocketAddrV4, UdpSocket},
    path::PathBuf,
    sync::{
        Mutex,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread,
    time::{Duration, Instant},
};

const CAPTURE_CAPACITY: usize = 2048;
const DASHBOARD_CAPACITY: usize = 1;

#[derive(Args)]
pub struct Options {
    #[command(flatten)]
    body: crate::viewer::Options,
    #[arg(long, default_value = "0.0.0.0:6969")]
    bind: SocketAddrV4,
    /// Optional UDP port for latest JSON poses on 127.0.0.1
    #[arg(long,value_parser=clap::value_parser!(u16).range(1..))]
    publish: Option<u16>,
    /// Directory for the private device registry
    #[arg(long)]
    state: Option<PathBuf>,
    /// Stop after N seconds (default: until interrupted)
    #[arg(long,value_parser=clap::value_parser!(u32).range(1..))]
    seconds: Option<u32>,
    /// Print one JSON dashboard snapshot per second
    #[arg(long)]
    json: bool,
    /// Include tick work, scheduling delay and skipped ticks in each report
    #[arg(long)]
    profile: bool,
    /// Optional SVN2 recording, written on a separate worker
    #[arg(long)]
    capture: Option<PathBuf>,
    /// Experimental: keep still trackers live while they answer heartbeats.
    /// Polls every 100 ms instead of 500 ms (docs/stillness.md).
    #[arg(long)]
    stillness: bool,
}

#[derive(Default)]
struct Shared {
    boards: BTreeMap<u16, Board>,
    malformed: u64,
    dropped_records: u64,
    send_errors: u64,
    ingress_us: Vec<u64>,
}

#[derive(Default)]
struct Peer {
    id: u16,
    ping: Option<(u32, u64)>,
}

struct Receiver<'a> {
    start: Instant,
    shared: &'a Mutex<Shared>,
    stop: &'a AtomicBool,
    socket: UdpSocket,
    record: Option<mpsc::SyncSender<protocol::Packet>>,
    /// Stillness rule for new boards; `None` keeps the default behaviour.
    liveness: Option<Liveness>,
}

impl Receiver<'_> {
    fn send(&self, data: &[u8], addr: SocketAddr) {
        if self.socket.send_to(data, addr).is_err() {
            self.shared.lock().unwrap().send_errors += 1;
        }
    }
    fn run(
        &self,
        mut registry: crate::registry::Registry,
        save: mpsc::SyncSender<crate::registry::Registry>,
    ) -> Result<()> {
        let mut peers = HashMap::<SocketAddr, Peer>::new();
        let mut buf = [0; 65535];
        let mut nonce = 0u32;
        let mut last_poll = 0;
        self.socket
            .set_read_timeout(Some(Duration::from_millis(25)))?;
        self.socket
            .set_write_timeout(Some(Duration::from_millis(25)))?;
        while !self.stop.load(Ordering::Relaxed) {
            let now = self.start.elapsed().as_micros() as u64;
            // The stillness rule needs replies at its own cadence.
            let poll_us = self.liveness.map_or(500_000, |l| l.cadence_us);
            if now - last_poll >= poll_us {
                last_poll = now;
                for (&addr, peer) in &mut peers {
                    if self.stop.load(Ordering::Relaxed) {
                        return Ok(());
                    }
                    let last = self.shared.lock().unwrap().boards[&peer.id]
                        .last_us
                        .unwrap_or(0);
                    if now.saturating_sub(last) >= TIMEOUT {
                        continue;
                    }
                    self.send(&[0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0], addr);
                    nonce = nonce.wrapping_add(1);
                    let mut ping = [0; 16];
                    ping[3] = 10;
                    ping[12..].copy_from_slice(&nonce.to_be_bytes());
                    peer.ping = Some((nonce, self.start.elapsed().as_micros() as u64));
                    self.send(&ping, addr);
                }
            }
            let (n, addr) = match self.socket.recv_from(&mut buf) {
                Ok(x) => x,
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::WouldBlock
                            | io::ErrorKind::TimedOut
                            | io::ErrorKind::ConnectionReset
                    ) =>
                {
                    continue;
                }
                Err(e) => return Err(e.into()),
            };
            let received = Instant::now();
            let us = received.duration_since(self.start).as_micros() as u64;
            let data = &buf[..n];
            let Ok(mut packet) = protocol::decode(data, us, 0) else {
                self.shared.lock().unwrap().malformed += 1;
                continue;
            };
            if packet.kind == 3 {
                let Ok(key) = protocol::identity(data) else {
                    self.shared.lock().unwrap().malformed += 1;
                    continue;
                };
                let Some((id, new)) = registry.resolve(key) else {
                    continue;
                };
                if new {
                    save.try_send(registry.clone())
                        .map_err(|_| anyhow::anyhow!("registry writer stopped or queue full"))?;
                }
                peers.retain(|_, peer| peer.id != id);
                peers.insert(addr, Peer { id, ping: None });
                let mut ack = [0; 64];
                ack[..13].copy_from_slice(b"\x03Hey OVR =D 5");
                self.send(&ack, addr);
            }
            let Some(peer) = peers.get_mut(&addr) else {
                continue;
            };
            packet.board = peer.id;
            let meta = &packet.metadata;
            // Echoes carry the server's sequence zero, outside the board sequence.
            if packet.kind == 10 {
                if let Some((token, at)) = peer.ping
                    && Some(token) == meta.ping
                {
                    peer.ping = None;
                    if let Some(board) = self.shared.lock().unwrap().boards.get_mut(&peer.id) {
                        board.rtt_us = Some(us.saturating_sub(at));
                    }
                }
                continue;
            }
            for &(sensor, status) in &meta.sensors {
                self.send(&[0, 0, 0, 15, sensor, status], addr);
            }
            if meta.features {
                self.send(&[0, 0, 0, 22, 0, 0, 0, 0, 0, 0, 0, 0, 3], addr);
            }
            {
                let mut state = self.shared.lock().unwrap();
                state
                    .boards
                    .entry(peer.id)
                    .or_insert_with(|| {
                        let mut board = Board::default();
                        board.liveness = self.liveness;
                        board
                    })
                    .ingest(&packet, meta);
                if state.ingress_us.len() < 100_000 {
                    state.ingress_us.push(received.elapsed().as_micros() as u64);
                }
            }
            if let Some(tx) = &self.record {
                enqueue(tx, packet, self.shared)?;
            }
        }
        Ok(())
    }
}

fn enqueue(
    tx: &mpsc::SyncSender<protocol::Packet>,
    packet: protocol::Packet,
    shared: &Mutex<Shared>,
) -> Result<()> {
    match tx.try_send(packet) {
        Ok(()) => (),
        Err(mpsc::TrySendError::Full(_)) => shared.lock().unwrap().dropped_records += 1,
        Err(mpsc::TrySendError::Disconnected(_)) => anyhow::bail!("recording worker disconnected"),
    }
    Ok(())
}

#[derive(serde::Serialize)]
struct Dashboard {
    #[serde(skip_serializing_if = "Option::is_none")]
    profile: Option<profile::Report>,
    elapsed_us: u64,
    tick_hz: f64,
    ingress_p99_us: Option<u64>,
    malformed: u64,
    dropped_records: u64,
    send_errors: u64,
    boards: Vec<Snapshot>,
}

fn display(d: Dashboard, roles: &BTreeMap<String, String>, json: bool) {
    if json {
        println!("{}", serde_json::json!({"server":d,"roles":roles}));
        return;
    }
    if io::stdout().is_terminal() {
        print!("\x1b[2J\x1b[H");
    }
    println!(
        "Slime Panda | {:.1}s | {:.1} Hz | ingress p99 {:?} us | malformed {} | recording drops {} | send failures {}",
        d.elapsed_us as f64 / 1e6,
        d.tick_hz,
        d.ingress_p99_us,
        d.malformed,
        d.dropped_records,
        d.send_errors
    );
    if d.boards.is_empty() {
        println!("Waiting for tracker handshakes...");
    }
    if let Some(p) = d.profile {
        println!(
            "Ticks {} | work p99 {} ns, max {} ns | start delay p99 {} us | skipped {}",
            p.ticks, p.work_p99_ns, p.work_max_ns, p.delay_p99_us, p.skipped
        );
    }
    for b in &d.boards {
        let s = &b.stats;
        let fmt = |v: Option<f32>| v.map_or("--".to_string(), |v| format!("{v:.1}"));
        println!(
            "Board {} {} | {}% | {} dBm | RTT {} ms | gaps {} | seq holes {} | late {} | duplicate {} | merged {} | reconnects {}",
            b.board,
            if b.online { "online" } else { "offline" },
            fmt(b.battery_pct),
            fmt(b.rssi_dbm.map(f32::from)),
            fmt(b.rtt_us.map(|v| v as f32 / 1000.)),
            s.gaps,
            s.holes,
            s.late,
            s.duplicate,
            s.coalesced,
            s.reconnects
        );
        for p in &b.poses {
            let key = format!("{}:{}", b.board, p.sensor);
            println!(
                "  {key:<6} {:<16} {:<12} {:>5.1} Hz | jitter {:.2} ms | age {} ms | confidence {:.0}%",
                roles.get(&key).map_or("unassigned", String::as_str),
                p.status,
                p.hz,
                p.jitter_us / 1000.,
                fmt(p.age_us.map(|v| v as f32 / 1000.)),
                p.confidence * 100.
            );
        }
    }
}

pub fn run(opts: Options) -> Result<()> {
    serve(opts, None)
}

fn serve(opts: Options, panel: Option<&panel::Monitor>) -> Result<()> {
    let interrupt = shutdown::Interrupt::install()?;
    let socket = UdpSocket::bind(opts.bind)
        .context("UDP bind failed; check the official server is closed")?;
    let (store, registry) = Store::open(opts.state)?;
    let roles = &registry.roles;
    let mut skeleton =
        crate::viewer::Live::new(&opts.body, roles, socket.local_addr()?.port(), opts.publish)?;
    let publisher = opts
        .publish
        .map(|port| -> Result<_> {
            let sock = UdpSocket::bind("127.0.0.1:0")?;
            sock.set_nonblocking(true)?;
            ensure!(
                port != socket.local_addr()?.port(),
                "choose a separate pose output port"
            );
            Ok((sock, (std::net::Ipv4Addr::LOCALHOST, port)))
        })
        .transpose()?;
    let capture = opts
        .capture
        .as_ref()
        .map(|path| crate::output(path, false))
        .transpose()?;
    let shared = Mutex::new(Shared::default());
    let stop = AtomicBool::new(false);
    let start = Instant::now();
    eprintln!(
        "Slime Panda listening on {}. {}",
        socket.local_addr()?,
        interrupt.hint()
    );
    thread::scope(|scope| -> Result<()> {
        // Each of the 64 slots can trigger at most one discovery save.
        let (save, updates) = mpsc::sync_channel(crate::registry::MAX_DEVICES);
        let writer = scope.spawn(move || -> Result<()> {
            for data in updates {
                store.save(&data)?;
            }
            Ok(())
        });
        let (tx, rx) = mpsc::sync_channel(CAPTURE_CAPACITY);
        let record = capture.as_ref().map(|_| tx);
        let counters = &shared;
        let disk = scope.spawn(move || -> Result<()> {
            if let Some(w) = capture {
                shutdown::drain(w, rx, counters)?;
            }
            Ok(())
        });
        let receiver = Receiver {
            start,
            shared: &shared,
            stop: &stop,
            socket,
            record,
            liveness: opts.stillness.then_some(Liveness::RECOMMENDED),
        };
        let initial = registry.clone();
        // Signal even if spawning the dashboard or running a tick unwinds.
        let guard = shutdown::StopOnDrop(&stop);
        let net = scope.spawn(move || receiver.run(initial, save));
        let (dash, view) = mpsc::sync_channel(DASHBOARD_CAPACITY);
        let ui = scope.spawn(move || {
            for d in view {
                if let Some(monitor) = panel {
                    *monitor.latest.lock().unwrap() = Some(d);
                } else {
                    display(d, roles, opts.json);
                }
            }
            Ok(())
        });
        let mut profile = opts.profile.then(profile::Window::default);
        let mut deadline = TICK;
        let mut prev = 0;
        let mut ticks = 0;
        let mut snapshots = Vec::new();
        let mut bytes = Vec::new();
        loop {
            let elapsed = start.elapsed().as_micros() as u64;
            if deadline > elapsed {
                thread::sleep(Duration::from_micros(deadline - elapsed));
            }
            let started = profile.as_ref().map(|_| Instant::now());
            let due = deadline;
            let mut state = shared.lock().unwrap();
            let us = start.elapsed().as_micros() as u64;
            deadline = (us / TICK + 1) * TICK;
            ticks += 1;
            let done = opts.seconds.is_some_and(|s| us >= u64::from(s) * 1_000_000)
                || panel.is_some_and(|m| m.stop.load(Ordering::Relaxed))
                || interrupt.requested()
                || net.is_finished()
                || writer.is_finished()
                || ui.is_finished()
                || (opts.capture.is_some() && disk.is_finished());
            let report = us - prev >= 1_000_000 || done;
            for (index, (&id, b)) in state.boards.iter_mut().enumerate() {
                b.snapshot_at(id, us, &mut snapshots, index);
            }
            snapshots.truncate(state.boards.len());
            let mut samples = if report {
                std::mem::take(&mut state.ingress_us)
            } else {
                vec![]
            };
            let (malformed, dropped_records, send_errors) =
                (state.malformed, state.dropped_records, state.send_errors);
            drop(state);
            if let Some(model) = &mut skeleton
                && !model.update(us, &snapshots)
            {
                shared.lock().unwrap().send_errors += 1;
            }
            if let Some((sock, addr)) = &publisher {
                for b in &snapshots {
                    if b.poses.is_empty() {
                        continue;
                    }
                    bytes.clear();
                    serde_json::to_writer(&mut bytes, b).expect("serializable snapshot");
                    if sock.send_to(&bytes, *addr).is_err() {
                        shared.lock().unwrap().send_errors += 1;
                    }
                }
            }
            if let (Some(window), Some(at)) = (&mut profile, started) {
                window.record(us.saturating_sub(due), at.elapsed());
            }
            if report {
                let n = samples.len();
                let ingress_p99_us =
                    (n > 0).then(|| *samples.select_nth_unstable((99 * n).div_ceil(100) - 1).1);
                let tick_hz = ticks as f64 * 1e6 / (us - prev) as f64;
                let d = Dashboard {
                    profile: profile.as_mut().map(profile::Window::report),
                    elapsed_us: us,
                    tick_hz,
                    ingress_p99_us,
                    malformed,
                    dropped_records,
                    send_errors,
                    boards: std::mem::take(&mut snapshots),
                };
                let _ = dash.try_send(d);
                ticks = 0;
                prev = us;
            }
            if done {
                break;
            }
        }
        drop(guard);
        drop(dash);
        shutdown::join([
            ("network", net),
            ("registry", writer),
            ("recording", disk),
            ("dashboard", ui),
        ])
    })
}
