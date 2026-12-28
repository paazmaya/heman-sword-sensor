//! Typed access to the firmware's canonical BLE v1.0 protocol.

pub use heman_sword_sensor::{
    api::{ApiCommand, ApiEvent, ApiStatus, TLV_PACKET_SIZE},
    companion_api::{Capabilities, DeviceInfo, TelemetryRate},
};

/// GATT service UUID advertised by the firmware.
pub const SERVICE_UUID: &str = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
/// Raw sensor data characteristic.
pub const SENSOR_UUID: &str = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";
/// NFC/application registration state characteristic.
pub const PAIRING_UUID: &str = "6e400004-b5a3-f393-e0a9-e50e24dcca9e";
/// Fixed command and event characteristic.
pub const COMMAND_UUID: &str = "6e400006-b5a3-f393-e0a9-e50e24dcca9e";
/// Q14 orientation characteristic.
pub const ORIENTATION_UUID: &str = "6e400007-b5a3-f393-e0a9-e50e24dcca9e";
/// Device protocol/capability characteristic.
pub const DEVICE_INFO_UUID: &str = "6e400008-b5a3-f393-e0a9-e50e24dcca9e";

/// Decoded notification emitted by a connected sword.
#[derive(Clone, Debug, PartialEq)]
pub enum SwordNotification {
    /// Raw accelerometer and gyroscope values, X/Y/Z for each.
    Sensor([i16; 6]),
    /// Normalized quaternion values in W/X/Y/Z order.
    Orientation([f32; 4]),
    /// NFC/application registration lifecycle value.
    PairingStatus(u8),
    /// Canonical v1.0 command/event packet.
    Event(ApiEvent),
    /// The GATT server disconnected unexpectedly.
    Disconnected,
    /// Browser or protocol transport failure.
    Error(String),
}

/// Decode exactly 12 little-endian raw sensor bytes.
pub fn decode_sensor(bytes: &[u8]) -> Option<[i16; 6]> {
    let bytes: &[u8; 12] = bytes.try_into().ok()?;
    Some([
        i16::from_le_bytes([bytes[0], bytes[1]]),
        i16::from_le_bytes([bytes[2], bytes[3]]),
        i16::from_le_bytes([bytes[4], bytes[5]]),
        i16::from_le_bytes([bytes[6], bytes[7]]),
        i16::from_le_bytes([bytes[8], bytes[9]]),
        i16::from_le_bytes([bytes[10], bytes[11]]),
    ])
}

/// Decode exactly 8 Q14 quaternion bytes.
pub fn decode_orientation(bytes: &[u8]) -> Option<[f32; 4]> {
    let bytes: &[u8; 8] = bytes.try_into().ok()?;
    Some([
        i16::from_le_bytes([bytes[0], bytes[1]]) as f32 / 16384.0,
        i16::from_le_bytes([bytes[2], bytes[3]]) as f32 / 16384.0,
        i16::from_le_bytes([bytes[4], bytes[5]]) as f32 / 16384.0,
        i16::from_le_bytes([bytes[6], bytes[7]]) as f32 / 16384.0,
    ])
}

#[cfg(test)]
mod tests {
    use super::{decode_orientation, decode_sensor};

    #[test]
    fn sensor_and_orientation_codecs_are_exact() {
        let mut sensor = Vec::new();
        for value in [1_i16, -2, 3, -4, 5, -6] {
            sensor.extend_from_slice(&value.to_le_bytes());
        }
        assert_eq!(decode_sensor(&sensor), Some([1, -2, 3, -4, 5, -6]));
        assert_eq!(decode_sensor(&[0; 11]), None);

        let quaternion: [i16; 4] = [16384, 8192, -8192, 0];
        let mut bytes = Vec::new();
        for value in quaternion {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
        assert_eq!(decode_orientation(&bytes), Some([1.0, 0.5, -0.5, 0.0]));
        assert_eq!(decode_orientation(&[0; 7]), None);
    }
}
