use crate::{
    body::{Anchors, Frame},
    skeleton::{Config, Solver},
    tracking::{STALE, Snapshot},
};
use anyhow::{Result, ensure};
use clap::Args;
use std::{
    collections::BTreeMap,
    io::{Read, Write},
    net::{Ipv4Addr, TcpListener, TcpStream, UdpSocket},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::Duration,
};

const PAGE: &str = include_str!("viewer.html");
pub fn begin(out: &mut impl Write, synthetic: bool) -> Result<()> {
    let (head, _) = PAGE.split_once("/*SOURCE*/").unwrap();
    write!(
        out,
        "{head}const staleUs={STALE};\nconst mode='{}', frames=[",
        if synthetic { "Synthetic" } else { "Replay" }
    )?;
    Ok(())
}
pub fn end(out: &mut impl Write) -> Result<()> {
    let (_, tail) = PAGE.split_once("/*SOURCE*/").unwrap();
    write!(out, "];\n{tail}")?;
    Ok(())
}

#[test]
fn diagnostics_preserve_sparse_frames_and_zero_confidence() -> Result<()> {
    let mut frames = (0..5).map(|i| Frame::new(i * 20_000)).collect::<Vec<_>>();
    frames[0].inputs.insert("hip", 0.75);
    frames[1].input_issues.insert("hip", "stale");
    frames[2].input_issues.insert("hip", "recovering");
    frames[3].input_issues.insert("hip", "recovering");
    frames[3].inputs.insert("hip", 0.);
    frames[3].input_age_us.insert("hip", 2_000);
    frames[4].inputs.insert("hip", 0.5);
    frames[4].input_age_us.insert("hip", 8_000);
    let mut page = Vec::new();
    begin(&mut page, true)?;
    let json = serde_json::to_string(&frames)?;
    page.extend_from_slice(&json.as_bytes()[1..json.len() - 1]);
    end(&mut page)?;
    let page = String::from_utf8(page)?;
    assert!(page.contains(&format!("const staleUs={STALE};")));
    let (_, data) = page.split_once("frames=").unwrap();
    let (data, _) = data.split_once("];").unwrap();
    let embedded: serde_json::Value = serde_json::from_str(&format!("{data}]"))?;
    assert_eq!(embedded, serde_json::to_value(frames)?);
    assert!(embedded[0].get("input_issues").is_none());
    assert!(embedded[2]["inputs"].get("hip").is_none());
    assert_eq!(embedded[3]["inputs"]["hip"], 0.);

    // Optional standalone browser assertions, without a JS runtime dependency.
    if let Some(path) = std::env::var_os("PANDA_DIAGNOSTICS_TEST_HTML") {
        let mut out = std::fs::File::create_new(path)?;
        out.write_all(page.split_once("</html>").unwrap().0.as_bytes())?;
        out.write_all(
                br#"<output id="result">Diagnostics failed</output><script>
function check(ok){if(!ok)throw Error('Unexpected diagnostics')}
const health=replayHealth(),hip=health.sensors.get('hip');
check(health.faults.join()==='1,2' && hip.returns.join()==='4');
check(hip.ready===2 && hip.suppressed===1 && hip.low===.5 && hip.oldest===8000);
check(issueFor({inputs:{hip:0}},'hip')==='recovering');
check(issueFor({inputs:{hip:1},input_age_us:{hip:staleUs}},'hip')==='stale');
check(percentText(.001)==='<1%');
inputRows(frames[0]);check($('inputs').textContent.includes('Age unknown'));
inputRows(frames[2]);check($('inputs').textContent.includes('No reading published'));
inputRows(frames[3]);check($('count').textContent==='0 / 1 ready');
check($('inputs').textContent.includes('Confidence 0%') && $('inputs').textContent.includes('prediction suppressed'));
check($('tracks').querySelector('[aria-label="Next return to ready (1) for hip"]'));
inputRows(current);
$('result').textContent='Diagnostics passed';
</script></html>"#,
            )?;
    }
    Ok(())
}

#[derive(Args, Default)]
#[group(id = "ViewerOptions")]
pub struct Options {
    /// Local 3D viewer HTTP port, e.g. 8787
    #[arg(long,value_parser=clap::value_parser!(u16).range(1..))]
    pub(crate) viewer: Option<u16>,
    /// Send solved JSON frames to this loopback UDP port
    #[arg(long,value_parser=clap::value_parser!(u16).range(1..))]
    skeleton: Option<u16>,
    /// Read optional head/hand anchors from this loopback UDP port
    #[arg(long,value_parser=clap::value_parser!(u16).range(1..))]
    anchors: Option<u16>,
    #[command(flatten)]
    pub(crate) config: Config,
}
struct Site {
    latest: Arc<Mutex<Vec<u8>>>,
    stop: Arc<AtomicBool>,
    handle: Option<thread::JoinHandle<()>>,
}
impl Drop for Site {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

fn respond(
    mut s: TcpStream,
    port: u16,
    page: &str,
    latest: &Mutex<Vec<u8>>,
) -> std::io::Result<()> {
    let request = read_request(&mut s, port)?;
    let data;
    let (mime, body) = if request.starts_with("GET / HTTP/") {
        ("text/html; charset=utf-8", page.as_bytes())
    } else if request.starts_with("GET /frame HTTP/") {
        data = latest.lock().unwrap().clone();
        ("application/json", data.as_slice())
    } else {
        return s.write_all(
            b"HTTP/1.1 404 Not Found\r\nConnection: close\r\nContent-Length: 0\r\n\r\n",
        );
    };
    reply(&mut s, mime, body)
}

pub(crate) fn read_request(s: &mut TcpStream, port: u16) -> std::io::Result<String> {
    s.set_nonblocking(false)?;
    s.set_read_timeout(Some(Duration::from_millis(100)))?;
    s.set_write_timeout(Some(Duration::from_millis(100)))?;
    let mut head = [0; 4096];
    let mut n = 0;
    while n < head.len() && !head[..n].windows(4).any(|b| b == b"\r\n\r\n") {
        let count = s.read(&mut head[n..])?;
        if count == 0 {
            return Err(std::io::ErrorKind::UnexpectedEof.into());
        }
        n += count;
    }
    let request = String::from_utf8_lossy(&head[..n]);
    let host = format!("Host: 127.0.0.1:{port}");
    let Some((headers, _)) = request.split_once("\r\n\r\n") else {
        return Err(std::io::ErrorKind::InvalidData.into());
    };
    if !headers.lines().any(|l| l.eq_ignore_ascii_case(&host)) {
        return Err(std::io::ErrorKind::PermissionDenied.into());
    }
    Ok(headers.to_owned())
}

pub(crate) fn reply(s: &mut TcpStream, mime: &str, body: &[u8]) -> std::io::Result<()> {
    write!(
        s,
        "HTTP/1.1 200 OK\r\nContent-Type: {mime}\r\nContent-Length: {}\r\nConnection: close\r\nCache-Control: no-store\r\nX-Frame-Options: DENY\r\nCross-Origin-Resource-Policy: same-origin\r\n\r\n",
        body.len()
    )?;
    s.write_all(body)
}
impl Site {
    fn open(port: u16) -> Result<Self> {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port))?;
        listener.set_nonblocking(true)?;
        let latest = Arc::new(Mutex::new(b"null".to_vec()));
        let stop = Arc::new(AtomicBool::new(false));
        let (data, done) = (latest.clone(), stop.clone());
        let handle = thread::spawn(move || {
            let page = PAGE.replace(
                "/*SOURCE*/",
                &format!("const staleUs={STALE};\nconst mode='Live', frames=[];"),
            );
            while !done.load(Ordering::Relaxed) {
                match listener.accept() {
                    Ok((s, _)) => {
                        let _ = respond(s, port, &page, &data);
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(3))
                    }
                    Err(_) => break,
                }
            }
        });
        eprintln!("Skeleton viewer: http://127.0.0.1:{port}/");
        Ok(Self {
            latest,
            stop,
            handle: Some(handle),
        })
    }
}

pub struct Live {
    solver: Solver,
    site: Option<Site>,
    output: Option<(UdpSocket, u16)>,
    input: Option<UdpSocket>,
    last: Option<(u64, Anchors)>,
    next: u64,
}
fn local(port: u16) -> Result<UdpSocket> {
    let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, port))?;
    socket.set_nonblocking(true)?;
    Ok(socket)
}
impl Live {
    pub fn new(
        options: &Options,
        roles: &BTreeMap<String, String>,
        port: u16,
        publish: Option<u16>,
    ) -> Result<Option<Self>> {
        if options.viewer.is_none() && options.skeleton.is_none() {
            ensure!(
                options.anchors.is_none(),
                "--anchors requires --viewer or --skeleton"
            );
            return Ok(None);
        }
        let ports: Vec<_> = [Some(port), publish, options.skeleton, options.anchors]
            .into_iter()
            .flatten()
            .collect();
        for (i, p) in ports.iter().enumerate() {
            ensure!(!ports[..i].contains(p), "use distinct UDP ports");
        }
        let solver = Solver::build(&options.config, roles, false)?;
        let site = options.viewer.map(Site::open).transpose()?;
        let input = options.anchors.map(local).transpose()?;
        let output = if let Some(p) = options.skeleton {
            Some((local(0)?, p))
        } else {
            None
        };
        Ok(Some(Self {
            solver,
            site,
            output,
            input,
            last: None,
            next: 0,
        }))
    }
    pub fn update(&mut self, us: u64, boards: &[Snapshot]) -> bool {
        let mut reset = false;
        if let Some(s) = &self.input {
            let mut buf = [0; 1024];
            for _ in 0..16 {
                let Ok(n) = s.recv(&mut buf) else {
                    break;
                };
                if let Ok(mut a) = serde_json::from_slice::<Anchors>(&buf[..n])
                    && a.valid()
                {
                    reset |= a.reset;
                    a.reset = false;
                    self.last = Some((us, a));
                }
            }
        }
        let mut anchors = self
            .last
            .filter(|(at, _)| us - *at < 100_000)
            .map(|(_, a)| a)
            .unwrap_or_default();
        anchors.reset = reset;
        let f: Frame = self.solver.step(us, boards, anchors);
        if self.output.is_none() && us < self.next {
            return true;
        }
        let Ok(bytes) = serde_json::to_vec(&f) else {
            return false;
        };
        let ok = self.output.as_ref().is_none_or(|(socket, port)| {
            socket.send_to(&bytes, (Ipv4Addr::LOCALHOST, *port)).is_ok()
        });
        if us >= self.next
            && let Some(site) = &self.site
        {
            *site.latest.lock().unwrap() = bytes;
            self.next = us + 16_000;
        }
        ok
    }
}
