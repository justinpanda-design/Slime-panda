use super::{Dashboard, Options, serve};
use crate::{body::ROLES, calibration::Calibration, registry, viewer};
use anyhow::{Result, ensure};
use serde_json::json;
use std::{
    collections::BTreeMap,
    net::{Ipv4Addr, TcpListener, TcpStream},
    path::PathBuf,
    process::Command,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

#[derive(clap::Args, Default)]
pub struct Settings {
    /// Restrict tracker input to this PC for testing
    #[arg(long)]
    local_only: bool,
    #[arg(long)]
    state: Option<PathBuf>,
    /// Print the dashboard address without opening a browser
    #[arg(long)]
    no_browser: bool,
}

#[derive(Default)]
pub(super) struct Monitor {
    pub(super) stop: AtomicBool,
    pub(super) latest: Mutex<Option<Dashboard>>,
}

#[derive(Default)]
struct Panel {
    settings: Settings,
    monitor: Arc<Monitor>,
    worker: Option<JoinHandle<Result<()>>>,
    roles: BTreeMap<String, String>,
    viewer: bool,
    /// Experimental `serve --stillness`.
    stillness: bool,
    /// Experimental `serve --calibration axis-gated`.
    walk: bool,
    error: String,
}

impl Panel {
    fn stop(&mut self) -> Result<()> {
        self.monitor.stop.store(true, Ordering::Relaxed);
        if let Some(worker) = self.worker.take() {
            worker
                .join()
                .map_err(|_| anyhow::anyhow!("Tracker server crashed"))??;
        }
        Ok(())
    }

    fn reload(&mut self) -> Result<()> {
        self.roles = registry::Store::open(self.settings.state.clone())?.1.roles;
        Ok(())
    }

    fn action(&mut self, path: &str) -> Result<()> {
        if path == "/status" {
            if self.worker.as_ref().is_some_and(|w| w.is_finished()) {
                self.stop()?;
            }
            return Ok(());
        }
        self.error.clear();
        if path == "/stop" {
            return self.stop();
        }
        ensure!(self.worker.is_none(), "Stop the server first.");
        if let Some(rest) = path.strip_prefix("/option/") {
            let (name, value) = rest.split_once('/').unwrap_or((rest, ""));
            let on = match value {
                "on" => true,
                "off" => false,
                _ => anyhow::bail!("Invalid option value"),
            };
            match name {
                "stillness" => self.stillness = on,
                "walk" => self.walk = on,
                _ => anyhow::bail!("Unknown option"),
            }
            return Ok(());
        }
        let state = self.settings.state.clone();
        if let Some(key) = path.strip_prefix("/assign/") {
            let parts = key.split('/').collect::<Vec<_>>();
            let [board, sensor, role] = parts.as_slice() else {
                anyhow::bail!("Invalid assignment");
            };
            ensure!(*role == "-" || ROLES.contains(role), "Invalid role");
            let (board, sensor) = (board.parse()?, sensor.parse()?);
            ensure!(
                self.monitor
                    .latest
                    .lock()
                    .unwrap()
                    .as_ref()
                    .is_some_and(|d| d
                        .boards
                        .iter()
                        .any(|b| b.board == board && b.poses.iter().any(|p| p.sensor == sensor))),
                "Discover this sensor first."
            );
            registry::assign(state, board, sensor, role.to_string())?;
            return self.reload();
        }
        ensure!(matches!(path, "/start" | "/view"), "Unknown command");
        self.reload()?;
        self.viewer = path == "/view";
        ensure!(
            !self.viewer || !self.roles.is_empty(),
            "Assign a sensor first."
        );
        let mut body = viewer::Options::default();
        body.viewer = self.viewer.then_some(8787);
        if self.walk {
            body.config.calibration = Calibration::AxisGated;
        }
        let ip = if self.settings.local_only {
            Ipv4Addr::LOCALHOST
        } else {
            Ipv4Addr::UNSPECIFIED
        };
        let opts = Options {
            body,
            state,
            bind: std::net::SocketAddrV4::new(ip, 6969),
            publish: None,
            seconds: None,
            json: false,
            profile: false,
            capture: None,
            stillness: self.stillness,
        };
        self.monitor = Arc::default();
        let monitor = self.monitor.clone();
        self.worker = Some(thread::spawn(move || serve(opts, Some(&monitor))));
        Ok(())
    }

    fn request(&mut self, mut socket: TcpStream, port: u16, last: &mut Instant) -> Result<()> {
        let headers = viewer::read_request(&mut socket, port)?;
        if headers.starts_with("GET / HTTP/") {
            viewer::reply(
                &mut socket,
                "text/html; charset=utf-8",
                include_bytes!("panel.html"),
            )?;
            return Ok(());
        }
        // Only our same-origin page may control the listener. No CORS preflight support.
        let origin = format!("Origin: http://127.0.0.1:{port}");
        ensure!(
            headers.lines().any(|l| l.eq_ignore_ascii_case(&origin))
                && headers
                    .lines()
                    .any(|l| l.eq_ignore_ascii_case("X-Panda: panel")),
            "Invalid origin"
        );
        let mut words = headers
            .lines()
            .next()
            .unwrap_or_default()
            .split_ascii_whitespace();
        ensure!(words.next() == Some("POST"), "Expected POST");
        let path = words.next().unwrap_or_default();
        *last = Instant::now();
        if let Err(e) = self.action(path) {
            self.error = format!("{e:#}");
        }
        let data = json!({
            "running": self.worker.is_some(), "local": self.settings.local_only,
            "viewer": self.viewer, "roles": self.roles, "choices": ROLES,
            "server": *self.monitor.latest.lock().unwrap(), "error": self.error,
            "options": {"stillness": self.stillness, "walk": self.walk},
        });
        viewer::reply(&mut socket, "application/json", &serde_json::to_vec(&data)?)?;
        Ok(())
    }
}

impl Drop for Panel {
    fn drop(&mut self) {
        let _ = self.stop();
    }
}

pub fn open(settings: Settings) -> Result<()> {
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0))?;
    listener.set_nonblocking(true)?;
    let port = listener.local_addr()?.port();
    let url = format!("http://127.0.0.1:{port}/");
    eprintln!("Slime Panda dashboard: {url}");
    if !settings.no_browser {
        #[cfg(windows)]
        {
            let edge = PathBuf::from(std::env::var_os("ProgramFiles(x86)").unwrap_or_default())
                .join("Microsoft/Edge/Application/msedge.exe");
            if Command::new(edge)
                .arg(format!("--app={url}"))
                .spawn()
                .is_err()
            {
                Command::new("explorer.exe").arg(url).spawn()?;
            }
        }
        #[cfg(not(windows))]
        Command::new(if cfg!(target_os = "macos") {
            "open"
        } else {
            "xdg-open"
        })
        .arg(url)
        .spawn()?;
    }
    let mut panel = Panel::default();
    panel.settings = settings;
    if let Err(e) = panel.reload() {
        panel.error = format!("{e:#}");
    }
    let mut last = Instant::now();
    // Also release the registry and UDP socket after a browser crash.
    while last.elapsed() < Duration::from_secs(120) {
        match listener.accept() {
            Ok((socket, _)) => {
                let _ = panel.request(socket, port, &mut last);
            }
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(25))
            }
            Err(e) => return Err(e.into()),
        }
    }
    panel.stop()
}

#[cfg(test)]
mod tests {
    use super::Panel;

    #[test]
    fn options_toggle_only_while_stopped_and_reject_bad_input() {
        let mut p = Panel::default();
        p.action("/option/stillness/on").unwrap();
        p.action("/option/walk/on").unwrap();
        assert!(p.stillness && p.walk);
        p.action("/option/walk/off").unwrap();
        assert!(!p.walk);
        assert!(p.action("/option/walk/maybe").is_err());
        assert!(p.action("/option/unknown/on").is_err());
        p.worker = Some(std::thread::spawn(|| Ok(())));
        assert!(p.action("/option/stillness/off").is_err());
        assert!(p.stillness);
    }
}
