//! Versioned persisted runtime profile for companion-app settings.

use crate::{IMPACT_THRESHOLD, THRUST_THRESHOLD};

/// First flash byte of the companion profile page.
pub const PROFILE_FLASH_START: u32 = 0x000E_D000;
/// Size of the linker-reserved profile page.
pub const PROFILE_FLASH_SIZE: usize = 4096;
/// Aligned serialized profile record size in bytes.
pub const PROFILE_RECORD_SIZE: usize = 48;

const MAGIC: [u8; 4] = [b'S', b'W', b'P', 1];
/// Current persisted profile schema version.
pub const SCHEMA_VERSION: u8 = 1;
const FLAG_REGISTERED: u8 = 1 << 0;
const FLAG_CALIBRATED: u8 = 1 << 1;
const FLAG_ORIENTATION_VALID: u8 = 1 << 2;
const CHECKSUM_OFFSET: usize = 34;

/// A decoded firmware profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FirmwareProfile {
    /// Whether the companion completed onboarding.
    pub registered: bool,
    /// LED control mode (`0` automatic, `1` manual).
    pub led_mode: u8,
    /// Global LED brightness.
    pub brightness: u8,
    /// Active animation identifier.
    pub animation: u8,
    /// Telemetry output rate enum (`0` 10 Hz, `1` 20 Hz).
    pub telemetry_rate: u8,
    /// Manual color in RGB order.
    pub color: [u8; 3],
    /// Upward thrust threshold in raw accelerometer counts.
    pub thrust_threshold: i16,
    /// Impact threshold in raw accelerometer counts.
    pub impact_threshold: i16,
    /// Whether `gyro_bias` contains a completed calibration.
    pub calibration_valid: bool,
    /// Gyroscope offsets in raw counts.
    pub gyro_bias: [i16; 3],
    /// Whether `reference_orientation` is valid.
    pub orientation_valid: bool,
    /// Q14 reference quaternion in W/X/Y/Z order.
    pub reference_orientation: [i16; 4],
}

impl Default for FirmwareProfile {
    fn default() -> Self {
        Self {
            registered: false,
            led_mode: 0,
            brightness: 255,
            animation: 1,
            telemetry_rate: 1,
            color: [80, 180, 255],
            thrust_threshold: THRUST_THRESHOLD,
            impact_threshold: IMPACT_THRESHOLD,
            calibration_valid: false,
            gyro_bias: [0; 3],
            orientation_valid: false,
            reference_orientation: [16384, 0, 0, 0],
        }
    }
}

/// Error while decoding a profile record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProfileDecodeError {
    /// The record does not have the expected magic.
    InvalidMagic,
    /// The profile schema cannot be read safely by this firmware.
    UnsupportedVersion(u8),
    /// The stored checksum is invalid.
    InvalidChecksum,
    /// A stored field is outside the accepted wire range.
    InvalidValue,
}

impl FirmwareProfile {
    /// Serialize the profile to an aligned flash record.
    pub fn encode(self) -> [u8; PROFILE_RECORD_SIZE] {
        let mut bytes = [0xFF; PROFILE_RECORD_SIZE];
        bytes[..4].copy_from_slice(&MAGIC);
        bytes[4] = SCHEMA_VERSION;
        bytes[5] = (u8::from(self.registered) * FLAG_REGISTERED)
            | (u8::from(self.calibration_valid) * FLAG_CALIBRATED)
            | (u8::from(self.orientation_valid) * FLAG_ORIENTATION_VALID);
        bytes[6] = self.led_mode;
        bytes[7] = self.brightness;
        bytes[8] = self.animation;
        bytes[9] = self.telemetry_rate;
        bytes[10..13].copy_from_slice(&self.color);
        bytes[13..15].copy_from_slice(&self.thrust_threshold.to_le_bytes());
        bytes[15..17].copy_from_slice(&self.impact_threshold.to_le_bytes());
        write_i16_values(&mut bytes[17..23], &self.gyro_bias);
        write_i16_values(&mut bytes[23..31], &self.reference_orientation);
        let checksum = crc16_ccitt(&bytes[..CHECKSUM_OFFSET]);
        bytes[CHECKSUM_OFFSET..CHECKSUM_OFFSET + 2].copy_from_slice(&checksum.to_le_bytes());
        bytes
    }

    /// Decode and validate a serialized profile.
    pub fn decode(bytes: &[u8; PROFILE_RECORD_SIZE]) -> Result<Self, ProfileDecodeError> {
        if bytes[..4] != MAGIC {
            return Err(ProfileDecodeError::InvalidMagic);
        }
        if bytes[4] != SCHEMA_VERSION {
            return Err(ProfileDecodeError::UnsupportedVersion(bytes[4]));
        }
        let expected = u16::from_le_bytes([bytes[34], bytes[35]]);
        if crc16_ccitt(&bytes[..CHECKSUM_OFFSET]) != expected {
            return Err(ProfileDecodeError::InvalidChecksum);
        }
        let led_mode = bytes[6];
        let animation = bytes[8];
        let telemetry_rate = bytes[9];
        let thrust_threshold = i16::from_le_bytes([bytes[13], bytes[14]]);
        let impact_threshold = i16::from_le_bytes([bytes[15], bytes[16]]);
        if led_mode > 1
            || animation > 6
            || telemetry_rate > 1
            || thrust_threshold <= 0
            || impact_threshold <= thrust_threshold
        {
            return Err(ProfileDecodeError::InvalidValue);
        }
        let flags = bytes[5];
        let reference_orientation = read_i16_quat(&bytes[23..31]);
        let norm_squared = reference_orientation
            .iter()
            .map(|value| i64::from(*value) * i64::from(*value))
            .sum::<i64>();
        if flags & !(FLAG_REGISTERED | FLAG_CALIBRATED | FLAG_ORIENTATION_VALID) != 0
            || (flags & FLAG_ORIENTATION_VALID != 0
                && !(151_000_000..=402_000_000).contains(&norm_squared))
        {
            return Err(ProfileDecodeError::InvalidValue);
        }
        Ok(Self {
            registered: flags & FLAG_REGISTERED != 0,
            led_mode,
            brightness: bytes[7],
            animation,
            telemetry_rate,
            color: [bytes[10], bytes[11], bytes[12]],
            thrust_threshold,
            impact_threshold,
            calibration_valid: flags & FLAG_CALIBRATED != 0,
            gyro_bias: read_i16_triplet(&bytes[17..23]),
            orientation_valid: flags & FLAG_ORIENTATION_VALID != 0,
            reference_orientation,
        })
    }
}

fn write_i16_values<const N: usize>(target: &mut [u8], values: &[i16; N]) {
    for (index, value) in values.iter().enumerate() {
        target[index * 2..index * 2 + 2].copy_from_slice(&value.to_le_bytes());
    }
}

fn read_i16_triplet(bytes: &[u8]) -> [i16; 3] {
    [
        i16::from_le_bytes([bytes[0], bytes[1]]),
        i16::from_le_bytes([bytes[2], bytes[3]]),
        i16::from_le_bytes([bytes[4], bytes[5]]),
    ]
}

fn read_i16_quat(bytes: &[u8]) -> [i16; 4] {
    [
        i16::from_le_bytes([bytes[0], bytes[1]]),
        i16::from_le_bytes([bytes[2], bytes[3]]),
        i16::from_le_bytes([bytes[4], bytes[5]]),
        i16::from_le_bytes([bytes[6], bytes[7]]),
    ]
}

/// Calculate CRC-16/CCITT-FALSE for a profile payload.
pub fn crc16_ccitt(bytes: &[u8]) -> u16 {
    let mut crc = 0xFFFF_u16;
    for byte in bytes {
        crc ^= u16::from(*byte) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

#[cfg(test)]
mod tests {
    use super::{crc16_ccitt, FirmwareProfile, ProfileDecodeError, PROFILE_RECORD_SIZE};

    #[test]
    fn crc_matches_standard_fixture() {
        assert_eq!(crc16_ccitt(b"123456789"), 0x29B1);
    }

    #[test]
    fn profile_round_trips_all_fields() {
        let profile = FirmwareProfile {
            registered: true,
            led_mode: 1,
            brightness: 77,
            animation: 6,
            telemetry_rate: 0,
            color: [1, 2, 3],
            thrust_threshold: 91,
            impact_threshold: 901,
            calibration_valid: true,
            gyro_bias: [-10, 20, -30],
            orientation_valid: true,
            reference_orientation: [16384, -2, 3, -4],
        };
        assert_eq!(FirmwareProfile::decode(&profile.encode()).unwrap(), profile);
    }

    #[test]
    fn decoder_rejects_magic_version_checksum_and_values() {
        let mut record = FirmwareProfile::default().encode();
        record[0] ^= 1;
        assert_eq!(
            FirmwareProfile::decode(&record),
            Err(ProfileDecodeError::InvalidMagic)
        );

        let mut record = FirmwareProfile::default().encode();
        record[4] = 2;
        assert_eq!(
            FirmwareProfile::decode(&record),
            Err(ProfileDecodeError::UnsupportedVersion(2))
        );

        let mut record = FirmwareProfile::default().encode();
        record[7] ^= 1;
        assert_eq!(
            FirmwareProfile::decode(&record),
            Err(ProfileDecodeError::InvalidChecksum)
        );

        let mut record = FirmwareProfile::default().encode();
        record[6] = 2;
        let crc = crc16_ccitt(&record[..34]);
        record[34..36].copy_from_slice(&crc.to_le_bytes());
        assert_eq!(
            FirmwareProfile::decode(&record),
            Err(ProfileDecodeError::InvalidValue)
        );

        let mut record = FirmwareProfile::default().encode();
        record[5] |= 1 << 7;
        let crc = crc16_ccitt(&record[..34]);
        record[34..36].copy_from_slice(&crc.to_le_bytes());
        assert_eq!(
            FirmwareProfile::decode(&record),
            Err(ProfileDecodeError::InvalidValue)
        );

        let mut record = FirmwareProfile::default().encode();
        record[5] |= 1 << 2;
        record[23..31].fill(0);
        let crc = crc16_ccitt(&record[..34]);
        record[34..36].copy_from_slice(&crc.to_le_bytes());
        assert_eq!(
            FirmwareProfile::decode(&record),
            Err(ProfileDecodeError::InvalidValue)
        );
        assert_eq!(record.len(), PROFILE_RECORD_SIZE);
    }
}
