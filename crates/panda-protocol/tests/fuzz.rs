//! Deterministic, dependency-free fuzzer for the wire decoder and the stillness tail.
//!
//! Seeds are valid datagrams of every packet type (including bundles 100/101 and
//! the stillness heartbeat). Each case is a seeded mutation: truncation, bit
//! flips, length-field and count overwrites, type-value rewrites, splices and
//! huge sizes. Asserted per case: no panic, allocation proportional to the input
//! (a counting global allocator), and consistent results between `decode` and
//! `stillness::parse`. Valid packets must round-trip. Release runs 3 million
//! cases in about a second; debug runs fewer. Seed with `PANDA_FUZZ_SEED`.
use panda_protocol::{
    Packet, decode, identity,
    stillness::{self, Heartbeat, MAX_SENSORS, Quiet},
    timestamp,
};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

thread_local! {
    static TOTAL: Cell<usize> = const { Cell::new(0) };
    static LARGEST: Cell<usize> = const { Cell::new(0) };
}
struct Counting;
// SAFETY: forwards to the system allocator; only updates const-initialised thread-locals.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        note(l.size());
        unsafe { System.alloc(l) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        unsafe { System.dealloc(p, l) }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        note(n);
        unsafe { System.realloc(p, l, n) }
    }
}
fn note(n: usize) {
    let _ = TOTAL.try_with(|t| t.set(t.get() + n));
    let _ = LARGEST.try_with(|t| t.set(t.get().max(n)));
}
#[global_allocator]
static A: Counting = Counting;
fn reset() {
    TOTAL.with(|t| t.set(0));
    LARGEST.with(|t| t.set(0));
}
fn used() -> (usize, usize) {
    (TOTAL.with(Cell::get), LARGEST.with(Cell::get))
}

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }
}

fn head(kind: u32, seq: u64) -> Vec<u8> {
    let mut v = kind.to_be_bytes().to_vec();
    v.extend(seq.to_be_bytes());
    v
}
fn rot17(sensor: u8, q: [f32; 4]) -> Vec<u8> {
    let mut v = vec![sensor, 1];
    for x in q {
        v.extend(x.to_be_bytes());
    }
    v.push(0);
    v
}
fn rot23(sensor: u8, q: [i16; 4]) -> Vec<u8> {
    let mut v = vec![sensor];
    for x in q {
        v.extend(x.to_be_bytes());
    }
    v.extend([0; 6]);
    v
}
fn bundle(kind: u32, seq: u64, items: &[(u32, Vec<u8>)]) -> Vec<u8> {
    let mut b = head(kind, seq);
    for (id, body) in items {
        if kind == 100 {
            b.extend(((body.len() + 4) as u16).to_be_bytes());
            b.extend(id.to_be_bytes());
        } else {
            b.push((body.len() + 1) as u8);
            b.push(*id as u8);
        }
        b.extend(body);
    }
    b
}

/// One valid datagram of every type, with the fields `decode` must report.
struct Case {
    wire: Vec<u8>,
    rotations: usize,
    rssi: Option<i8>,
}
fn valid_cases() -> Vec<Case> {
    let id = [0.0, 0.0, 0.0, 1.0f32];
    let mut hello = head(3, 0);
    hello.extend([0; 28]);
    hello.push(5);
    hello.extend(b"0.7.4");
    hello.extend([2, 3, 4, 5, 6, 7]);
    let mut ping = head(10, 3);
    ping.extend(9u32.to_be_bytes());
    let mut batt = head(12, 4);
    batt.extend([0; 4]);
    batt.extend(0.5f32.to_be_bytes());
    let mut info = head(15, 5);
    info.extend([0, 1, 2]);
    let mut sig = head(19, 6);
    sig.extend([0, 0xc0]);
    let mut r17 = head(17, 7);
    r17.extend(rot17(2, id));
    let mut r23 = head(23, 8);
    r23.extend(rot23(1, [0, 0, 0, 32767]));
    let items = || {
        vec![
            (17, rot17(1, id)),
            (23, rot23(2, [0, 0, 0, 32767])),
            (19, vec![0, 0xc0]),
            (15, vec![0, 1, 2]),
            (22, vec![]),
        ]
    };
    let still = stillness::encode(
        9,
        &[Quiet {
            sensor: 1,
            quiet_ms: 300,
        }],
    );
    let timed = timestamp::encode_heartbeat(
        14,
        0xffff_fff0,
        &[Quiet {
            sensor: 1,
            quiet_ms: 300,
        }],
    );
    let timed_empty = timestamp::encode_heartbeat(15, 7, &[]);
    let mut r17t = r17.clone();
    timestamp::append_rotation_tail(&mut r17t, 123_456);
    let c = |wire: Vec<u8>, rotations, rssi| Case {
        wire,
        rotations,
        rssi,
    };
    vec![
        c(hello, 0, None),
        c(ping, 0, None),
        c(batt, 0, None),
        c(info, 0, None),
        c(sig, 0, Some(-64)),
        c(r17, 1, None),
        c(r23, 1, None),
        c(head(22, 9), 0, None),
        c(head(0, 1), 0, None),
        c(still, 0, None),
        c(head(77, 1), 0, None), // unknown types count toward the sequence only
        c(bundle(100, 10, &items()), 2, Some(-64)),
        c(bundle(101, 11, &items()), 2, Some(-64)),
        c(bundle(100, 12, &[]), 0, None),
        c(bundle(101, 13, &[]), 0, None),
        // Appended last: tests above index the list.
        c(timed, 0, None),
        c(timed_empty, 0, None),
        c(r17t, 1, None),
    ]
}

#[test]
fn valid_packets_round_trip() {
    for (i, c) in valid_cases().iter().enumerate() {
        let p: Packet = decode(&c.wire, 55, 7).unwrap_or_else(|e| panic!("case {i}: {e}"));
        assert_eq!((p.us, p.board), (55, 7));
        assert_eq!(p.rotations.len(), c.rotations, "case {i}");
        assert_eq!(p.rssi, c.rssi, "case {i}");
        assert_eq!(p.kind, u32::from_be_bytes(c.wire[..4].try_into().unwrap()));
        for (_, q) in &p.rotations {
            let n: f64 = q.iter().map(|v| v * v).sum();
            assert!((n - 1.0).abs() < 1e-9, "case {i}: not unit");
        }
        // Every strict truncation of a fixed-layout packet is an error or a shorter valid one; never a panic.
        for n in 0..c.wire.len() {
            let _ = decode(&c.wire[..n], 0, 0);
        }
    }
    let p = decode(&valid_cases()[11].wire, 0, 0).unwrap();
    assert_eq!(p.rotations[0], (1, [0.0, 0.0, 0.0, 1.0]));
    assert_eq!(p.rotations[1].0, 2);
}

#[test]
fn stillness_round_trips_for_every_sensor_count() {
    let mut r = Rng(1);
    for n in 0..=MAX_SENSORS {
        let sensors: Vec<Quiet> = (0..n)
            .map(|_| Quiet {
                sensor: r.next() as u8,
                quiet_ms: r.next() as u16,
            })
            .collect();
        let seq = r.next();
        let b = stillness::encode(seq, &sensors);
        let want = if n == 0 {
            Heartbeat::Plain { seq }
        } else {
            Heartbeat::Still { seq, sensors }
        };
        assert_eq!(stillness::parse(&b).unwrap(), Some(want));
        // The tail never changes what the plain decoder sees.
        assert_eq!(decode(&b, 0, 0).unwrap().seq, seq);
    }
    // More than MAX_SENSORS are clamped on encode, never produce an unparsable packet.
    let many = vec![
        Quiet {
            sensor: 1,
            quiet_ms: 1
        };
        200
    ];
    assert!(stillness::parse(&stillness::encode(1, &many)).is_ok());
}

const INTERESTING_U8: [u8; 8] = [0, 1, 2, 127, 128, 254, 255, 17];
const INTERESTING_KIND: [u32; 16] = [
    0,
    3,
    10,
    12,
    15,
    17,
    19,
    22,
    23,
    100,
    101,
    99,
    102,
    u32::MAX,
    0x8000_0000,
    1 << 16,
];

fn mutate(r: &mut Rng, pool: &[Vec<u8>], out: &mut Vec<u8>) {
    out.clear();
    out.extend(&pool[r.below(pool.len())]);
    for _ in 0..1 + r.below(4) {
        let len = out.len();
        match r.below(11) {
            0 if len > 0 => out[r.below(len)] ^= 1 << r.below(8), // bit flip
            1 => out.truncate(r.below(len + 1)),                  // truncation
            2 => out.insert(r.below(len + 1), r.next() as u8),
            3 if len > 0 => out[r.below(len)] = INTERESTING_U8[r.below(8)],
            4 if len > 0 => {
                let i = r.below(len);
                out.remove(i);
            }
            5 => {
                // splice a tail from another seed
                let o = &pool[r.below(pool.len())];
                out.truncate(r.below(len + 1));
                out.extend(&o[r.below(o.len() + 1)..]);
            }
            6 if len >= 4 => {
                // type value
                let k = if r.below(2) == 0 {
                    INTERESTING_KIND[r.below(16)]
                } else {
                    r.next() as u32
                };
                out[..4].copy_from_slice(&k.to_be_bytes());
            }
            7 if len >= 14 => {
                // bundle length field (u16 for 100, u8 for 101) and bundle count / stillness count
                let at = if r.below(2) == 0 { 12 } else { 14 };
                let v = [0u16, 1, 3, 4, 5, 255, 256, 0xffff, 0x7fff][r.below(9)];
                if at < len {
                    out[at] = (v >> 8) as u8;
                }
                if at + 1 < len {
                    out[at + 1] = v as u8;
                }
            }
            8 => {
                // huge sizes: long random or repeated-tiny-entry tail
                let cap = if r.below(16) == 0 { 70_000 } else { 600 };
                let n = r.below(cap);
                if r.below(2) == 0 {
                    out.extend((0..n).map(|_| r.next() as u8));
                } else {
                    let unit = [[0u8, 3, 0, 0, 0, 22], [0, 7, 0, 0, 0, 15]][r.below(2)];
                    out.truncate(12.min(out.len()));
                    while out.len() < n {
                        out.extend(unit);
                    }
                }
            }
            9 if len >= 12 => {
                // sequence field to an extreme
                let s = [0u64, 1, u64::MAX, 1 << 63, 1 << 32][r.below(5)];
                out[4..12].copy_from_slice(&s.to_be_bytes());
            }
            10 if len > 0 => {
                // overwrite a run with 0xff or 0x00
                let i = r.below(len);
                let n = r.below(len - i + 1).min(8);
                out[i..i + n].fill(if r.below(2) == 0 { 0xff } else { 0 });
            }
            _ => out.push(r.next() as u8),
        }
    }
}

/// Bound on allocation per decode call: proportional to the input, never a function of a length field.
fn check_alloc(len: usize, what: &str, input: &[u8]) {
    let (total, largest) = used();
    assert!(
        total <= 64 * len + 4096 && largest <= 32 * len + 1024,
        "{what}: {total} bytes total, {largest} largest for {len} input bytes: {:02x?}",
        &input[..input.len().min(64)]
    );
}

#[test]
fn mutated_datagrams_never_panic_or_over_allocate() {
    let seed = std::env::var("PANDA_FUZZ_SEED")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(20_261_223u64);
    let cases: u64 = if cfg!(debug_assertions) {
        150_000
    } else {
        3_000_000
    };
    let pool: Vec<Vec<u8>> = valid_cases().into_iter().map(|c| c.wire).collect();
    let mut r = Rng(seed);
    let mut buf = Vec::with_capacity(1 << 17);
    let (mut ok, mut heartbeats, mut bundles) = (0u64, 0u64, 0u64);
    let (mut timed_hb, mut timed_rot) = (0u64, 0u64);
    for i in 0..cases {
        mutate(&mut r, &pool, &mut buf);
        reset();
        let d = decode(&buf, i, 1);
        check_alloc(buf.len(), "decode", &buf);
        if let Ok(p) = &d {
            ok += 1;
            bundles += u64::from(matches!(p.kind, 100 | 101));
            assert!(p.rotations.len() <= buf.len() / 15 + 1);
            assert!(p.metadata.sensors.len() <= buf.len() / 3 + 1);
            for (_, q) in &p.rotations {
                let n: f64 = q.iter().map(|v| v * v).sum();
                assert!((n - 1.0).abs() < 1e-6, "non-unit quaternion accepted");
            }
        }
        reset();
        let h = stillness::parse(&buf);
        check_alloc(buf.len(), "stillness", &buf);
        match h {
            Ok(Some(h)) => {
                heartbeats += 1;
                // A parsed heartbeat is a type-0 datagram the plain decoder also accepts, with the same sequence.
                let p = decode(&buf, 0, 1).expect("heartbeat the plain decoder rejects");
                assert_eq!((p.kind, p.seq), (0, h.seq()));
                if let Heartbeat::Still { sensors, .. } = h.clone()
                    && !sensors.is_empty()
                {
                    assert!(sensors.len() <= MAX_SENSORS);
                    // Re-encoding gives back an equal heartbeat. A zero-entry tail is legal on the wire but encodes as plain.
                    assert_eq!(
                        stillness::parse(&stillness::encode(h.seq(), &sensors)).unwrap(),
                        Some(h)
                    );
                }
            }
            Ok(None) => assert!(buf.len() < 12 || buf[..4] != [0; 4]),
            Err(_) => {}
        }
        reset();
        let t = timestamp::parse_heartbeat(&buf);
        check_alloc(buf.len(), "timed heartbeat", &buf);
        if let Ok(Some(t)) = t {
            timed_hb += 1;
            // Old readers see a plain heartbeat with the same sequence, never a stillness tail.
            let p = decode(&buf, 0, 1).expect("timed heartbeat the plain decoder rejects");
            assert_eq!((p.kind, p.seq), (0, t.seq));
            assert_eq!(
                stillness::parse(&buf).unwrap(),
                Some(Heartbeat::Plain { seq: t.seq })
            );
            assert!(t.sensors.len() <= MAX_SENSORS);
            assert_eq!(
                timestamp::parse_heartbeat(&timestamp::encode_heartbeat(
                    t.seq,
                    t.sample_us,
                    &t.sensors
                ))
                .unwrap(),
                Some(t)
            );
        }
        reset();
        let r = timestamp::rotation_sample_us(&buf);
        check_alloc(buf.len(), "rotation timestamp", &buf);
        if let Ok(Some(us)) = r {
            timed_rot += 1;
            // The tail never changes what the plain decoder makes of the rotation.
            let mut bare = buf.clone();
            bare.truncate(buf.len() - 6);
            assert_eq!(decode(&buf, 0, 1).ok(), decode(&bare, 0, 1).ok());
            assert_eq!(buf[buf.len() - 4..], us.to_be_bytes());
        }
        reset();
        let _ = identity(&buf);
        check_alloc(buf.len(), "identity", &buf);
    }
    // The mutator must still reach the interesting paths, or the run proves nothing.
    assert!(ok > cases / 50, "only {ok} valid of {cases}");
    assert!(heartbeats > cases / 500, "only {heartbeats} heartbeats");
    assert!(bundles > cases / 100, "only {bundles} bundles");
    assert!(timed_hb > cases / 500, "only {timed_hb} timed heartbeats");
    assert!(timed_rot > cases / 500, "only {timed_rot} timed rotations");
}

#[test]
fn timestamp_tails_round_trip() {
    let mut r = Rng(2);
    for n in 0..=MAX_SENSORS {
        let sensors: Vec<Quiet> = (0..n)
            .map(|_| Quiet {
                sensor: r.next() as u8,
                quiet_ms: r.next() as u16,
            })
            .collect();
        let (seq, us) = (r.next(), r.next() as u32);
        let b = timestamp::encode_heartbeat(seq, us, &sensors);
        let t = timestamp::parse_heartbeat(&b).unwrap().unwrap();
        assert_eq!((t.seq, t.sample_us, t.sensors), (seq, us, sensors));
        assert_eq!(decode(&b, 0, 0).unwrap().seq, seq);
    }
    // Clamped on encode, still parsable.
    let many = vec![
        Quiet {
            sensor: 1,
            quiet_ms: 1
        };
        200
    ];
    let t = timestamp::parse_heartbeat(&timestamp::encode_heartbeat(1, 2, &many));
    assert_eq!(t.unwrap().unwrap().sensors.len(), MAX_SENSORS);
    // Every strict truncation of a timed rotation either is the bare rotation or an error.
    let id = [0.0, 0.0, 0.0, 1.0f32];
    let mut w = head(17, 3);
    w.extend(rot17(1, id));
    let bare = w.len();
    timestamp::append_rotation_tail(&mut w, 99);
    for n in 0..w.len() {
        let got = timestamp::rotation_sample_us(&w[..n]);
        assert!(
            n <= bare + 1 && got.as_ref().is_ok_and(Option::is_none) || got.is_err(),
            "{n}"
        );
    }
    assert_eq!(timestamp::rotation_sample_us(&w).unwrap(), Some(99));
}

#[test]
fn hostile_sizes_are_cheap() {
    // Largest legal UDP payload of the worst-case repeated entries: bounded time and memory.
    for kind in [100u32, 101] {
        let mut b = head(kind, 1);
        while b.len() < 65_507 {
            if kind == 100 {
                b.extend([0, 6, 0, 0, 0, 15, 0, 1]); // 8-byte sensor-info entry
            } else {
                b.extend([3, 15, 0, 1]);
            }
        }
        reset();
        let t = std::time::Instant::now();
        let p = decode(&b, 0, 0).unwrap();
        assert!(t.elapsed().as_millis() < 50);
        assert!(p.metadata.sensors.len() > 8_000);
        check_alloc(b.len(), "hostile", &b);
    }
    // A bundle that claims 65535 bytes but carries none.
    let mut b = head(100, 1);
    b.extend([0xff, 0xff, 0, 0, 0, 17]);
    assert!(decode(&b, 0, 0).is_err());
    let mut b = head(101, 1);
    b.extend([0xff, 17]);
    assert!(decode(&b, 0, 0).is_err());
}
