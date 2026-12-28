//! Shared v1.0 device information and companion operation result types.

/// Current protocol major version.
pub const PROTOCOL_VERSION_MAJOR: u8 = 1;
/// Current protocol minor version.
pub const PROTOCOL_VERSION_MINOR: u8 = 0;

/// Capability discovered from the `device_info` characteristic.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capabilities(u32);

impl Capabilities {
    /// Command/event endpoint is available.
    pub const CONTROL: u32 = 1 << 0;
    /// Readable device identity/capability characteristic is available.
    pub const DEVICE_INFO: u32 = 1 << 1;
    /// Stationary IMU calibration command is available.
    pub const CALIBRATION: u32 = 1 << 2;
    /// Persistent runtime profile is available.
    pub const PERSISTED_PROFILE: u32 = 1 << 3;
    /// Standard Battery Service is available.
    pub const BATTERY: u32 = 1 << 4;
    /// Sequenced gesture events are available.
    pub const GESTURE_SEQUENCE: u32 = 1 << 5;
    /// A display-orientation reset command is available.
    pub const ORIENTATION_RESET: u32 = 1 << 6;
    /// NFC interaction is available.
    pub const NFC: u32 = 1 << 7;
    /// A physically verified battery-voltage measurement is available.
    pub const VOLTAGE: u32 = 1 << 8;

    /// Construct a capability set from its wire bitset.
    pub const fn new(bits: u32) -> Self {
        Self(bits)
    }

    /// Return the little-endian wire bitset.
    pub const fn bits(self) -> u32 {
        self.0
    }

    /// Return whether a capability bit or mask is present.
    pub const fn contains(self, mask: u32) -> bool {
        self.0 & mask == mask
    }
}

/// Fixed 12-byte `device_info` characteristic value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DeviceInfo {
    /// Wire contract major version.
    pub protocol_major: u8,
    /// Wire contract minor version.
    pub protocol_minor: u8,
    /// Firmware semantic major version.
    pub firmware_major: u8,
    /// Firmware semantic minor version.
    pub firmware_minor: u8,
    /// Firmware semantic patch version.
    pub firmware_patch: u8,
    /// Current sensor notification output rate.
    pub sample_rate_hz: u8,
    /// Advertised firmware capabilities.
    pub capabilities: Capabilities,
    /// Calibration, registration, and persistence status bits.
    pub status_flags: u8,
    /// Stable reset reason or `255` when unknown.
    pub reset_reason: u8,
}

impl DeviceInfo {
    /// Encode the fixed characteristic payload.
    pub fn encode(self) -> [u8; 12] {
        let mut bytes = [0; 12];
        bytes[0] = self.protocol_major;
        bytes[1] = self.protocol_minor;
        bytes[2] = self.firmware_major;
        bytes[3] = self.firmware_minor;
        bytes[4] = self.firmware_patch;
        bytes[5] = self.sample_rate_hz;
        bytes[6..10].copy_from_slice(&self.capabilities.bits().to_le_bytes());
        bytes[10] = self.status_flags;
        bytes[11] = self.reset_reason;
        Self::encode_into_device_info(bytes)
    }

    fn encode_into_device_info(bytes: [u8; 12]) -> [u8; 12] {
        bytes
    }

    /// Decode exactly 12 bytes.
    pub fn decode(bytes: &[u8]) -> Option<Self> {
        let bytes: &[u8; 12] = bytes.try_into().ok()?;
        Some(Self {
            protocol_major: bytes[0],
            protocol_minor: bytes[1],
            firmware_major: bytes[2],
            firmware_minor: bytes[3],
            firmware_patch: bytes[4],
            sample_rate_hz: bytes[5],
            capabilities: Capabilities::new(u32::from_le_bytes(bytes[6..10].try_into().ok()?)),
            status_flags: bytes[10],
            reset_reason: bytes[11],
        })
    }
}

/// Supported lossy telemetry output rates.
#[cfg_attr(feature = "embedded", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TelemetryRate {
    /// Decimate nominal 20 Hz output to 10 Hz.
    TenHz = 0,
    /// Deliver nominal 20 Hz output.
    TwentyHz = 1,
}

impl TelemetryRate {
    /// Parse a stable wire enum.
    pub const fn from_u8(value: u8) -> Option<Self> {
        match value {
            0 => Some(Self::TenHz),
            1 => Some(Self::TwentyHz),
            _ => None,
        }
    }
}

/// Result reported for IMU calibration.
#[cfg_attr(feature = "embedded", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibrationResult {
    /// Calibration completed.
    Success,
    /// Peak-to-peak movement was too large.
    MotionDetected,
    /// Sample data was absent or invalid.
    InvalidSensor,
    /// Calibration could not be persisted.
    StorageError,
}

impl CalibrationResult {
    pub(crate) const fn from_u8(value: u8) -> Option<Self> {
        match value {
            0 => Some(Self::Success),
            1 => Some(Self::MotionDetected),
            2 => Some(Self::InvalidSensor),
            3 => Some(Self::StorageError),
            _ => None,
        }
    }

    /// Return the wire byte.
    pub const fn to_u8(self) -> u8 {
        self as u8
    }
}

/// Result reported for profile persistence.
#[cfg_attr(feature = "embedded", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProfileResult {
    /// Persistence completed.
    Success,
    /// Flash erase/write failed.
    StorageError,
    /// Runtime state could not produce a valid profile.
    InvalidProfile,
}

impl ProfileResult {
    pub(crate) const fn from_u8(value: u8) -> Option<Self> {
        match value {
            0 => Some(Self::Success),
            1 => Some(Self::StorageError),
            2 => Some(Self::InvalidProfile),
            _ => None,
        }
    }

    /// Return the wire byte.
    pub const fn to_u8(self) -> u8 {
        self as u8
    }
}

#[cfg(test)]
mod tests {
    use super::{CalibrationResult, Capabilities, DeviceInfo, ProfileResult, TelemetryRate};

    #[test]
    fn device_info_round_trips_exactly() {
        let info = DeviceInfo {
            protocol_major: 1,
            protocol_minor: 0,
            firmware_major: 2,
            firmware_minor: 3,
            firmware_patch: 4,
            sample_rate_hz: 20,
            capabilities: Capabilities::new(
                Capabilities::DEVICE_INFO
                    | Capabilities::CALIBRATION
                    | Capabilities::GESTURE_SEQUENCE,
            ),
            status_flags: 3,
            reset_reason: 255,
        };
        assert_eq!(DeviceInfo::decode(&info.encode()), Some(info));
        assert!(info.capabilities.contains(Capabilities::CALIBRATION));
        assert_eq!(DeviceInfo::decode(&[0; 11]), None);
        assert_eq!(TelemetryRate::from_u8(0), Some(TelemetryRate::TenHz));
        assert_eq!(TelemetryRate::from_u8(1), Some(TelemetryRate::TwentyHz));
        assert_eq!(TelemetryRate::from_u8(2), None);
        assert_eq!(
            CalibrationResult::from_u8(0),
            Some(CalibrationResult::Success)
        );
        assert_eq!(
            CalibrationResult::from_u8(1),
            Some(CalibrationResult::MotionDetected)
        );
        assert_eq!(
            CalibrationResult::from_u8(2),
            Some(CalibrationResult::InvalidSensor)
        );
        assert_eq!(
            CalibrationResult::from_u8(3),
            Some(CalibrationResult::StorageError)
        );
        assert_eq!(CalibrationResult::from_u8(4), None);
        assert_eq!(CalibrationResult::StorageError.to_u8(), 3);
        assert_eq!(ProfileResult::from_u8(0), Some(ProfileResult::Success));
        assert_eq!(ProfileResult::from_u8(1), Some(ProfileResult::StorageError));
        assert_eq!(
            ProfileResult::from_u8(2),
            Some(ProfileResult::InvalidProfile)
        );
        assert_eq!(ProfileResult::from_u8(3), None);
        assert_eq!(ProfileResult::InvalidProfile.to_u8(), 2);
    }
}
