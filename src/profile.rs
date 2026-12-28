//! Versioned persisted runtime profile for companion-app settings.

use core::sync::atomic::{AtomicU32, Ordering};

use crate::motion::{LINEAR_IMPACT_THRESHOLD, LINEAR_THRUST_THRESHOLD};

/// First flash byte of the companion profile page.
pub const PROFILE_FLASH_START: u32 = 0x000E_D000;
/// Size of the linker-reserved profile page.
pub const PROFILE_FLASH_SIZE: usize = 4096;
/// Second independently erasable profile page.
pub const PROFILE_FLASH_BACKUP: u32 = PROFILE_FLASH_START + PROFILE_FLASH_SIZE as u32;
/// Aligned serialized profile record size in bytes.
pub const PROFILE_RECORD_SIZE: usize = 48;

/// Tracks which runtime revision has reached durable storage.
#[derive(Default)]
pub struct ProfileRevisions {
    current: AtomicU32,
    saved: AtomicU32,
}

impl ProfileRevisions {
    /// Start clean after boot.
    pub const fn new() -> Self {
        Self {
            current: AtomicU32::new(0),
            saved: AtomicU32::new(0),
        }
    }

    /// Mark changed settings in RAM.
    pub fn changed(&self) {
        self.current.fetch_add(1, Ordering::Relaxed);
    }

    /// Capture the current revision when taking a snapshot to save.
    pub fn snapshot(&self) -> u32 {
        self.current.load(Ordering::Relaxed)
    }

    /// Record the revision of the snapshot that actually reached flash.
    pub fn committed(&self, revision: u32) {
        self.saved.store(revision, Ordering::Relaxed);
    }

    /// Whether current settings differ from the last saved snapshot.
    pub fn is_dirty(&self) -> bool {
        self.snapshot() != self.saved.load(Ordering::Relaxed)
    }
}

const MAGIC: [u8; 4] = [b'S', b'W', b'P', 1];
/// Current persisted profile schema version.
pub const SCHEMA_VERSION: u8 = 2;
const FLAG_REGISTERED: u8 = 1 << 0;
const FLAG_CALIBRATED: u8 = 1 << 1;
const FLAG_ORIENTATION_VALID: u8 = 1 << 2;
const CHECKSUM_OFFSET: usize = 40;
const GENERATION_OFFSET: usize = 36;
const KIND_OFFSET: usize = 31;
/// Offset of the flash word programmed last to publish a verified record.
pub const PROFILE_COMMIT_OFFSET: usize = PROFILE_RECORD_SIZE - 4;
const COMMITTED: [u8; 4] = [0x53, 0x57, 0x4f, 0x4b];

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
    /// Upward thrust threshold in gravity-compensated accelerometer counts.
    pub thrust_threshold: i16,
    /// Impact threshold in gravity-compensated accelerometer counts.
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
            thrust_threshold: LINEAR_THRUST_THRESHOLD,
            impact_threshold: LINEAR_IMPACT_THRESHOLD,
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
        bytes[KIND_OFFSET] = 0;
        checksum(&mut bytes);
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
        let expected = u16::from_le_bytes([bytes[CHECKSUM_OFFSET], bytes[CHECKSUM_OFFSET + 1]]);
        if crc16_ccitt(&bytes[..CHECKSUM_OFFSET]) != expected {
            return Err(ProfileDecodeError::InvalidChecksum);
        }
        let led_mode = bytes[6];
        let animation = bytes[8];
        let telemetry_rate = bytes[9];
        let thrust_threshold = i16::from_le_bytes([bytes[13], bytes[14]]);
        let impact_threshold = i16::from_le_bytes([bytes[15], bytes[16]]);
        if bytes[KIND_OFFSET] > 1
            || led_mode > 1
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

fn checksum(bytes: &mut [u8; PROFILE_RECORD_SIZE]) {
    let checksum = crc16_ccitt(&bytes[..CHECKSUM_OFFSET]);
    bytes[CHECKSUM_OFFSET..CHECKSUM_OFFSET + 2].copy_from_slice(&checksum.to_le_bytes());
}

/// One journal entry, including an explicit forget marker.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProfileCommit {
    /// Wrapping sequence number used to select the latest page.
    pub generation: u32,
    /// Profile to load, or `None` for a committed forget.
    pub profile: Option<FirmwareProfile>,
}

impl ProfileCommit {
    /// Encode a record; program its final word only after verifying the prefix.
    pub fn encode(self) -> [u8; PROFILE_RECORD_SIZE] {
        let mut bytes = self.profile.unwrap_or_default().encode();
        bytes[KIND_OFFSET] = u8::from(self.profile.is_none());
        bytes[GENERATION_OFFSET..CHECKSUM_OFFSET].copy_from_slice(&self.generation.to_le_bytes());
        checksum(&mut bytes);
        bytes[PROFILE_COMMIT_OFFSET..].copy_from_slice(&COMMITTED);
        bytes
    }

    /// Decode a complete committed record, ignoring incomplete writes.
    pub fn decode(bytes: &[u8; PROFILE_RECORD_SIZE]) -> Option<Self> {
        if bytes[PROFILE_COMMIT_OFFSET..] != COMMITTED {
            return None;
        }
        let profile = FirmwareProfile::decode(bytes).ok()?;
        let generation = u32::from_le_bytes([
            bytes[GENERATION_OFFSET],
            bytes[GENERATION_OFFSET + 1],
            bytes[GENERATION_OFFSET + 2],
            bytes[GENERATION_OFFSET + 3],
        ]);
        Some(Self {
            generation,
            profile: (bytes[KIND_OFFSET] == 0).then_some(profile),
        })
    }
}

/// Select the latest valid page, including across generation wraparound.
pub fn latest_commit(pages: [[u8; PROFILE_RECORD_SIZE]; 2]) -> Option<(usize, ProfileCommit)> {
    match (
        ProfileCommit::decode(&pages[0]),
        ProfileCommit::decode(&pages[1]),
    ) {
        (Some(first), Some(second))
            if (second.generation.wrapping_sub(first.generation) as i32) > 0 =>
        {
            Some((1, second))
        }
        (Some(first), _) => Some((0, first)),
        (None, Some(second)) => Some((1, second)),
        (None, None) => None,
    }
}

/// Flash operations used by the two-page profile commit.
#[allow(async_fn_in_trait)]
pub trait ProfileFlash {
    /// Read a slot from the flash.
    fn read(&self, slot: usize) -> [u8; PROFILE_RECORD_SIZE];
    /// Erase the indicated page.
    async fn erase(&mut self, slot: usize) -> Result<(), ProfileWriteError>;
    /// Program aligned words at an offset within the page.
    async fn write(
        &mut self,
        slot: usize,
        offset: usize,
        words: &[u8],
    ) -> Result<(), ProfileWriteError>;
}

/// Failed profile transaction stage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProfileWriteError {
    /// Erasing the inactive page failed.
    Erase,
    /// Programming the inactive page failed.
    Write,
    /// Read-back did not match what was written.
    Verify,
}

#[repr(C, align(4))]
struct AlignedRecord([u8; PROFILE_RECORD_SIZE]);

/// Verify and publish a new slot without erasing the previous valid record.
pub async fn commit_profile(
    flash: &mut impl ProfileFlash,
    profile: Option<FirmwareProfile>,
) -> Result<(), ProfileWriteError> {
    publish_profile(flash, profile).await.map(|_| ())
}

async fn publish_profile(
    flash: &mut impl ProfileFlash,
    profile: Option<FirmwareProfile>,
) -> Result<usize, ProfileWriteError> {
    let latest = latest_commit([flash.read(0), flash.read(1)]);
    let (slot, generation) = latest.map_or((0, 0), |(slot, latest)| {
        (1 - slot, latest.generation.wrapping_add(1))
    });
    let commit = ProfileCommit {
        generation,
        profile,
    };
    let record = AlignedRecord(commit.encode());
    flash.erase(slot).await?;
    let (prefix, marker) = record.0.split_at(PROFILE_COMMIT_OFFSET);
    flash.write(slot, 0, prefix).await?;
    let staged = flash.read(slot);
    if staged[..PROFILE_COMMIT_OFFSET] != *prefix || staged[PROFILE_COMMIT_OFFSET..] != [0xff; 4] {
        return Err(ProfileWriteError::Verify);
    }
    flash.write(slot, PROFILE_COMMIT_OFFSET, marker).await?;
    if ProfileCommit::decode(&flash.read(slot)) != Some(commit) {
        return Err(ProfileWriteError::Verify);
    }
    Ok(slot)
}

/// Commit a forget marker, then erase the older slot before reporting success.
pub async fn forget_profile(flash: &mut impl ProfileFlash) -> Result<(), ProfileWriteError> {
    let slot = publish_profile(flash, None).await?;
    flash.erase(1 - slot).await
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
    use super::{
        checksum, crc16_ccitt, FirmwareProfile, ProfileCommit, ProfileDecodeError, KIND_OFFSET,
        PROFILE_RECORD_SIZE,
    };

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
    fn committed_unknown_record_type_is_rejected() {
        let mut record = ProfileCommit {
            generation: 1,
            profile: Some(FirmwareProfile::default()),
        }
        .encode();
        record[KIND_OFFSET] = 2;
        checksum(&mut record);
        assert_eq!(ProfileCommit::decode(&record), None);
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
        record[4] = 1;
        assert_eq!(
            FirmwareProfile::decode(&record),
            Err(ProfileDecodeError::UnsupportedVersion(1))
        );

        let mut record = FirmwareProfile::default().encode();
        record[7] ^= 1;
        assert_eq!(
            FirmwareProfile::decode(&record),
            Err(ProfileDecodeError::InvalidChecksum)
        );

        let mut record = FirmwareProfile::default().encode();
        record[6] = 2;
        checksum(&mut record);
        assert_eq!(
            FirmwareProfile::decode(&record),
            Err(ProfileDecodeError::InvalidValue)
        );

        let mut record = FirmwareProfile::default().encode();
        record[5] |= 1 << 7;
        checksum(&mut record);
        assert_eq!(
            FirmwareProfile::decode(&record),
            Err(ProfileDecodeError::InvalidValue)
        );

        let mut record = FirmwareProfile::default().encode();
        record[5] |= 1 << 2;
        record[23..31].fill(0);
        checksum(&mut record);
        assert_eq!(
            FirmwareProfile::decode(&record),
            Err(ProfileDecodeError::InvalidValue)
        );
        assert_eq!(record.len(), PROFILE_RECORD_SIZE);
    }
}
