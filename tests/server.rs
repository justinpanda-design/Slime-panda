use serde_json::Value;
use std::{
    fs,
    io::{BufRead, BufReader},
    net::UdpSocket,
    process::{Command, Stdio},
    time::{Duration, Instant},
};

fn cli() -> Command {
    Command::new(env!("CARGO_BIN_EXE_slime-next"))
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
    let mut line = String::new();
    BufReader::new(child.stderr.take().unwrap())
        .read_line(&mut line)
        .unwrap();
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
fn twenty_four_boards() {
    let dir = std::env::temp_dir().join(format!("slime-stress-{}", std::process::id()));
    let (child, port) = start(&dir, 3, &[]);
    let sockets: Vec<_> = (1..=24).map(|i| tracker(port, i)).collect();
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
    assert_eq!(boards.len(), 24);
    let total: u64 = boards
        .iter()
        .map(|b| b["stats"]["rotations"].as_u64().unwrap())
        .sum();
    let published: u64 = boards
        .iter()
        .map(|b| b["stats"]["published"].as_u64().unwrap())
        .sum();
    println!(
        "24 boards, {total}/6000 received, {published} published, tick Hz {}, last interval p99 (us) {}",
        out["server"]["tick_hz"], out["server"]["ingress_p99_us"]
    );
    assert!(total >= 5940 && published > 5400);
    fs::remove_dir_all(dir).unwrap();
}
