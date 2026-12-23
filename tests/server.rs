use serde_json::Value;
use std::{
    fs,
    io::{BufRead, BufReader, Read, Write},
    net::{TcpListener, TcpStream, UdpSocket},
    process::{Command, Stdio},
    time::{Duration, Instant},
};

fn cli() -> Command {
    Command::new(env!("CARGO_BIN_EXE_SlimePanda"))
}
fn tracker(port: u16, mac: u8) -> UdpSocket {
    let sock = UdpSocket::bind("127.0.0.1:0").unwrap();
    sock.connect(("127.0.0.1", port)).unwrap();
    sock.set_read_timeout(Some(Duration::from_secs(1))).unwrap();
    let mut hello = [0; 52];
    hello[3] = 3;
    hello[15] = 22;
    hello[39] = 23;
    hello[40] = 5;
    hello[41..46].copy_from_slice(b"0.7.4");
    hello[46] = 2;
    hello[51] = mac;
    sock.send(&hello).unwrap();
    let mut reply = [0; 64];
    assert_eq!(sock.recv(&mut reply).unwrap(), 64);
    assert_eq!(&reply[..13], b"\x03Hey OVR =D 5");
    sock
}
fn send(sock: &UdpSocket, seq: u64, kind: u8, body: &[u8]) {
    let mut data = vec![0, 0, 0, kind];
    data.extend(seq.to_be_bytes());
    data.extend(body);
    sock.send(&data).unwrap();
}

fn start(dir: &std::path::Path, seconds: u32, extra: &[&str]) -> (std::process::Child, u16) {
    let mut child = cli()
        .args(["serve", "--bind", "127.0.0.1:0", "--json", "--state"])
        .arg(dir)
        .args(["--seconds", &seconds.to_string()])
        .args(extra)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let mut log = BufReader::new(child.stderr.take().unwrap());
    let mut line = String::new();
    loop {
        line.clear();
        assert!(
            log.read_line(&mut line).unwrap() > 0,
            "server failed to start"
        );
        if line.starts_with("Slime Panda listening") {
            break;
        }
        assert!(line.starts_with("Skeleton viewer:"), "{line}");
    }
    let port = line
        .split_whitespace()
        .nth(4)
        .unwrap_or_else(|| panic!("{line}"))
        .trim_end_matches('.')
        .rsplit(':')
        .next()
        .unwrap()
        .parse()
        .unwrap();
    (child, port)
}

#[test]
fn live_solver_and_replay() {
    let dir = std::env::temp_dir().join(format!("slime-body-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let roles = dir.join("map.json");
    fs::write(&roles, r#"{"1:0":"hip"}"#).unwrap();
    let capture = dir.join("run.svr");
    let observer = UdpSocket::bind("127.0.0.1:0").unwrap();
    observer
        .set_read_timeout(Some(Duration::from_secs(1)))
        .unwrap();
    let anchors = UdpSocket::bind("127.0.0.1:0").unwrap();
    let input = UdpSocket::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap();
    let http = TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap();
    let (child, port) = start(
        &dir,
        2,
        &[
            "--capture",
            capture.to_str().unwrap(),
            "--roles",
            roles.to_str().unwrap(),
            "--skeleton",
            &observer.local_addr().unwrap().port().to_string(),
            "--viewer",
            &http.port().to_string(),
            "--anchors",
            &input.port().to_string(),
        ],
    );
    let sock = tracker(port, 7);
    let mut rot = [0; 19];
    rot[1] = 1;
    rot[14] = 63;
    rot[15] = 128;
    let mut buf = [0; 8192];
    let mut tracked = false;
    let mut released = false;
    let mut lost = false;
    let mut i = 0;
    let start = Instant::now();
    while start.elapsed() < Duration::from_millis(1600) {
        let t = start.elapsed().as_millis();
        if t >= i * 10 && t < 1150 {
            send(&sock, i as u64, 17, &rot);
            i += 1;
            if t < 850 {
                anchors
                    .send_to(
                        br#"{"head":[0,1.7,0],"left_hand":[-0.25,1.35,-0.35]}"#,
                        input,
                    )
                    .unwrap();
            }
        }
        let n = observer.recv(&mut buf).unwrap();
        let f: Value = serde_json::from_slice(&buf[..n]).unwrap();
        if f["status"] == "tracking" {
            assert_eq!(f["joints"].as_object().unwrap().len(), 18);
            assert_eq!(f["segments"].as_object().unwrap().len(), 13);
            assert_eq!(f["segments"]["hip"]["source"], "sensor");
            assert!(f["input_age_us"]["hip"].as_u64().unwrap() < 100_000);
            assert_eq!(f["segments"]["left_foot"]["source"], "inferred");
            if f["anchored"] == true {
                assert_eq!(f["segments"]["left_forearm"]["source"], "ik");
                tracked = true;
                assert_eq!(f["hand_ik"][0], true);
                assert!((f["joints"]["head"][1].as_f64().unwrap() - 1.7).abs() < 1e-9);
            } else if tracked {
                released = true;
            }
        }
        if f["status"] == "lost" {
            lost = true;
            break;
        }
    }
    assert!(tracked && released && lost);
    let mut stream = TcpStream::connect(http).unwrap();
    stream
        .set_read_timeout(Some(Duration::from_secs(1)))
        .unwrap();
    write!(stream, "GET /frame HTTP/1.1\r\nHost: {http}\r\n\r\n").unwrap();
    let mut text = String::new();
    stream.read_to_string(&mut text).unwrap();
    assert!(text.starts_with("HTTP/1.1 200"));
    let frame: Value = serde_json::from_str(text.split_once("\r\n\r\n").unwrap().1).unwrap();
    assert!(frame["us"].is_number());
    finish(child);
    let output = dir.join("skeleton.jsonl");
    let solve = cli()
        .arg("solve")
        .arg(&capture)
        .arg(&output)
        .arg("--roles")
        .arg(&roles)
        .output()
        .unwrap();
    assert!(solve.status.success(), "{:?}", solve.stderr);
    let file = fs::read_to_string(output).unwrap();
    assert!(file.contains("\"status\":\"tracking\""));
    fs::remove_dir_all(dir).unwrap();
}
fn finish(child: std::process::Child) -> Value {
    let out = child.wait_with_output().unwrap();
    assert!(out.status.success());
    serde_json::from_str(
        std::str::from_utf8(&out.stdout)
            .unwrap()
            .lines()
            .last()
            .unwrap(),
    )
    .unwrap()
}

#[test]
fn server_session() {
    let dir = std::env::temp_dir().join(format!("slime-registry-{}", std::process::id()));
    let capture = dir.join("run.svr");
    let observer = UdpSocket::bind("127.0.0.1:0").unwrap();
    observer
        .set_read_timeout(Some(Duration::from_secs(1)))
        .unwrap();
    let (child, port) = start(
        &dir,
        2,
        &[
            "--capture",
            capture.to_str().unwrap(),
            "--publish",
            &observer.local_addr().unwrap().port().to_string(),
        ],
    );
    let sock = tracker(port, 11);
    send(&sock, 1, 12, &[64, 128, 0, 0, 63, 64, 0, 0]);
    send(&sock, 2, 19, &[255, 201]);
    let mut rotation = [0; 19];
    rotation[1] = 1;
    rotation[14] = 63;
    rotation[15] = 128;
    send(&sock, 3, 17, &rotation);
    rotation[0] = 1;
    send(&sock, 5, 17, &rotation);
    send(&sock, 4, 17, &rotation);
    send(&sock, 5, 17, &rotation);
    let mut buf = [0; 4096];
    let mut live = false;
    for _ in 0..100 {
        let n = observer.recv(&mut buf).unwrap();
        let s: Value = serde_json::from_slice(&buf[..n]).unwrap();
        if s["poses"].as_array().unwrap().len() == 2 {
            assert_eq!(s["poses"][1]["status"], "live");
            assert_eq!(s["battery_pct"], 75.);
            assert_eq!(s["rssi_dbm"], -55);
            live = true;
            break;
        }
    }
    assert!(live);
    // Return the server's probe unchanged as firmware 0.7.4 does.
    for _ in 0..4 {
        let n = sock.recv(&mut buf).unwrap();
        if buf[3] == 10 {
            sock.send(&buf[..n]).unwrap();
            break;
        }
    }
    let out = finish(child);
    let b = &out["server"]["boards"][0];
    assert!(b["rtt_us"].is_number());
    assert_eq!(b["online"], false);
    assert_eq!(b["stats"]["late"], 1);
    assert_eq!(b["stats"]["duplicate"], 1);
    assert_eq!(b["stats"]["holes"], 1);
    assert!(
        cli()
            .arg("replay")
            .arg(&capture)
            .output()
            .unwrap()
            .status
            .success()
    );
    assert!(
        cli()
            .args(["assign", "1", "0", "chest", "--state"])
            .arg(&dir)
            .status()
            .unwrap()
            .success()
    );
    let (child, port) = start(&dir, 1, &[]);
    let _other = tracker(port, 12);
    let old = tracker(port, 11);
    let fresh = tracker(port, 11);
    send(&old, 221, 17, &rotation);
    send(&fresh, 1, 17, &rotation);
    let out = finish(child);
    assert_eq!(out["roles"]["1:0"], "chest");
    let b = &out["server"]["boards"][0];
    assert_eq!(b["stats"]["reconnects"], 1);
    assert_eq!(b["stats"]["rotations"], 1);
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn thirty_two_boards() {
    let dir = std::env::temp_dir().join(format!("slime-stress-{}", std::process::id()));
    let (child, port) = start(&dir, 3, &[]);
    let sockets: Vec<_> = (1..=32).map(|i| tracker(port, i)).collect();
    let mut rotation = [0; 19];
    rotation[1] = 1;
    rotation[14] = 63;
    rotation[15] = 128;
    let start = Instant::now();
    for i in 1..=250 {
        std::thread::sleep(Duration::from_millis(10 * i).saturating_sub(start.elapsed()));
        for sock in &sockets {
            send(sock, i, 17, &rotation);
        }
    }
    let out = finish(child);
    let boards = out["server"]["boards"].as_array().unwrap();
    assert_eq!(boards.len(), 32);
    let total: u64 = boards
        .iter()
        .map(|b| b["stats"]["rotations"].as_u64().unwrap())
        .sum();
    let published: u64 = boards
        .iter()
        .map(|b| b["stats"]["published"].as_u64().unwrap())
        .sum();
    println!(
        "32 boards, {total}/8000 received, {published} published, tick Hz {}, last interval p99 (us) {}",
        out["server"]["tick_hz"], out["server"]["ingress_p99_us"]
    );
    assert!(total >= 7920 && published > 7200);
    fs::remove_dir_all(dir).unwrap();
}
