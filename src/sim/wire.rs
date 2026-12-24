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

/// Type 12 battery level (voltage, fraction), as `Connection::sendBatteryLevel`.
pub(super) fn encode_battery(seq: u64, level: f32) -> Vec<u8> {
    let mut b = Vec::with_capacity(20);
    b.extend(12u32.to_be_bytes());
    b.extend(seq.to_be_bytes());
    b.extend(3.9f32.to_be_bytes());
    b.extend(level.to_be_bytes());
    b
}

/// Type 19 signal strength: sensor 255, RSSI as one signed byte.
pub(super) fn encode_rssi(seq: u64, dbm: i8) -> Vec<u8> {
    let mut b = Vec::with_capacity(14);
    b.extend(19u32.to_be_bytes());
    b.extend(seq.to_be_bytes());
    b.extend([255, dbm as u8]);
    b
}
