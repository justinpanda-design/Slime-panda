use panda_bridge::*;
use std::io::{Read, Write};

// Generated independently by tools/BridgeReference.java.
const JAVA: [&str; 5] = [
    "0800000032020802",
    "130000001a0d12096d6f636b2d686561642013",
    "0800000022021001",
    "1c0000000a1615000000001d0000e03f25000000c0450000803f4803",
    "1c0000000a16080115000000001d0000803f25000000c0450000803f",
];
fn bytes(hex: &str) -> Vec<u8> {
    (0..hex.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
        .collect()
}

#[test]
fn matches_java_in_both_directions_and_at_every_split() {
    let head = Position {
        x: Some(0.),
        y: Some(1.75),
        z: Some(-2.),
        qw: 1.,
        source: Some(3),
        ..Default::default()
    };
    let events = [
        Event::Version(Version { protocol: 2 }),
        Event::Added(Device {
            serial: "mock-head".into(),
            role: 19,
            ..Default::default()
        }),
        Event::Status(Status { id: 0, state: 1 }),
        Event::Position(head.clone()),
        Event::Position(Position {
            id: 1,
            y: Some(1.),
            source: None,
            ..head
        }),
    ];
    for (hex, event) in JAVA.iter().zip(events) {
        let data = bytes(hex);
        let mut encoded = vec![];
        send(&mut encoded, event.clone()).unwrap();
        assert_eq!(encoded, data);
        for i in 1..data.len() {
            let mut decoder = Decoder::default();
            assert!(decoder.consume(&mut &data[..i]).unwrap().is_none());
            assert!(decoder.pending());
            let tail = [&data[i..], &data].concat();
            let mut chunk = tail.as_slice();
            for _ in 0..2 {
                assert_eq!(
                    decoder.consume(&mut chunk).unwrap().unwrap().event.as_ref(),
                    Some(&event)
                );
                assert!(!decoder.pending());
            }
            assert!(chunk.is_empty());
            let mut stream = data[..i].chain(&data[i..]);
            assert_eq!(
                receive(&mut stream).unwrap().unwrap().event.as_ref(),
                Some(&event)
            );
            assert!(receive(&mut stream).unwrap().is_none());
            assert!(receive(&mut &data[..i]).is_err());
        }
    }
}

#[test]
fn anonymous_pipe_handles_coalesced_and_bytewise_writes() {
    let (mut rx, mut tx) = std::io::pipe().unwrap();
    let worker = std::thread::spawn(move || {
        tx.write_all(&bytes(&JAVA.concat())).unwrap();
        for byte in bytes(&JAVA.concat()) {
            tx.write_all(&[byte]).unwrap();
        }
    });
    for _ in 0..10 {
        assert!(receive(&mut rx).unwrap().unwrap().event.is_some());
    }
    assert!(receive(&mut rx).unwrap().is_none());
    worker.join().unwrap();
}

#[test]
fn lengths_unknown_cases_and_malformed_payloads() {
    for n in [0u32, 1, 2, 3, 4, 1025, u32::MAX] {
        assert!(receive(&mut &n.to_le_bytes()[..]).is_err());
    }
    assert!(receive(&mut &[5, 0, 0, 0, 0xff][..]).is_err());
    // Unknown length-delimited field occupying the maximum legal frame.
    let mut max = vec![0, 4, 0, 0, 0x3a, 0xf9, 7];
    max.resize(LIMIT, 0);
    assert!(
        receive(&mut max.as_slice())
            .unwrap()
            .unwrap()
            .event
            .is_none()
    );
    let mut out = Vec::new();
    assert!(
        send(
            &mut out,
            Event::Added(Device {
                serial: "a".repeat(LIMIT),
                ..Default::default()
            })
        )
        .is_err()
    );
    assert!(out.is_empty());
}
