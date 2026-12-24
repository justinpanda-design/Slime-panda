//! SlimeVR UDP datagram for one on-device fusion quaternion: outer type 100
//! (full bundle) holding one type-17 rotation (sensor, data type 1, XYZW f32,
//! accuracy). Big endian, as decoded by `panda_protocol::decode`.
use glam::DQuat as Q;

pub(super) fn encode(seq: u64, sensor: u8, q: Q) -> Vec<u8> {
    let mut b = Vec::with_capacity(12 + 2 + 4 + 19);
    b.extend(100u32.to_be_bytes());
    b.extend(seq.to_be_bytes());
    b.extend(23u16.to_be_bytes()); // id (4) + payload (19)
    b.extend(17u32.to_be_bytes());
    b.extend([sensor, 1]);
    for v in q.to_array() {
        b.extend((v as f32).to_be_bytes());
    }
    b.push(0);
    b
}
