//! Additive BLE protocol v1.1 shared by firmware and the Rust web companion.

use crate::api::{ApiEvent, ApiStatus, TLV_MAX_PAYLOAD_LEN, TLV_PACKET_SIZE};

/// Current additive protocol major version.
pub const PROTOCOL_VERSION_MAJOR: u8 = 1;
/// Current additive protocol minor version.
pub const PROTOCOL_VERSION_MINOR: u8 = 1;

/// `0x07`: persist application-registration convenience state.
pub const OP_REGISTER_APPLICATION: u8 = 0x07;
/// `0x08`: clear application-registration convenience state.
pub const OP_FORGET_APPLICATION: u8 = 0x08;
/// `0x09`: persist current runtime settings.
pub const OP_SAVE_PROFILE: u8 = 0x09;
/// `0x0A`: use the current orientation as the display reference.
pub const OP_RESET_ORIENTATION: u8 = 0x0A;
/// `0x0B`: begin stationary IMU calibration.
pub const OP_CALIBRATE_IMU: u8 = 0x0B;
/// `0x0C`: change notification output decimation.
pub const OP_SET_TELEMETRY_RATE: u8 = 0x0C;
/// `0x0D`: restore and persist runtime defaults.
pub const OP_RESTORE_DEFAULTS: u8 = 0x0D;

/// `0x83`: gesture event with a sequence and device uptime.
pub const EVT_GESTURE_V2: u8 = 0x83;
/// `0x84`: IMU calibration lifecycle event.
pub const EVT_CALIBRATION_STATUS: u8 = 0x84;
/// `0x85`: profile persistence lifecycle event.
pub const EVT_PROFILE_STATUS: u8 = 0x85;

/// Capability discovered from the `device_info` characteristic.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capabilities(u32);

impl Capabilities {
    /// Existing command/event endpoint is available.
    pub const LEGACY_CONTROL: u32 = 1 << 0;
    /// Readable device identity/capability characteristic is available.
    pub const DEVICE_INFO: u32 = 1 << 1;
    /// Stationary IMU calibration command is available.
    pub const CALIBRATION: u32 = 1 << 2;
    /// A persistent runtime profile is available.
    pub const PERSISTED_PROFILE: u32 = 1 << 3;
    /// A standard Battery Service is available.
    pub const BATTERY: u32 = 1 << 4;
    /// Sequence-numbered gesture v2 events are available.
    pub const GESTURE_V2: u32 = 1 << 5;
    /// A display orientation reset command is available.
    pub const ORIENTATION_RESET: u32 = 1 << 6;
    /// Optional NFC interaction is available.
    pub const NFC: u32 = 1 << 7;
    /// A physically verified battery voltage measurement is available.
    pub const VOLTAGE: u32 = 1 << 8;

    /// Construct a capability set from its wire bitset.
    pub const fn new(bits: u32) -> Self {
        Self(bits)
    }

    /// Return the raw little-endian wire bitset.
    pub const fn bits(self) -> u32 {
        self.0
    }

    /// Return whether a capability bit or combined mask is present.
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
    /// Advertised optional firmware capabilities.
    pub capabilities: Capabilities,
    /// Calibration, registration, and persistence-valid status bits.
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
        bytes
    }

    /// Decode exactly 12 bytes, rejecting shorter or longer values.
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

/// Supported lossy telemetry notification rates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TelemetryRate {
    /// Decimate the nominal 20 Hz sample stream to 10 Hz.
    TenHz = 0,
    /// Deliver the nominal 20 Hz sample stream.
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

/// Additive v1.1 command sent by the companion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CompanionCommand {
    /// Store that onboarding was completed.
    RegisterApplication,
    /// Clear onboarding/profile registration metadata.
    ForgetApplication,
    /// Persist the current runtime configuration.
    SaveProfile,
    /// Use the current orientation as the app's reference.
    ResetOrientation,
    /// Capture a stationary gyro-bias calibration (`mode` 0).
    CalibrateImu {
        /// Calibration mode; only zero is currently accepted.
        mode: u8,
    },
    /// Select lossy sensor/orientation notification decimation.
    SetTelemetryRate {
        /// Requested output rate.
        rate: TelemetryRate,
    },
    /// Restore default active settings and persist the result.
    RestoreDefaults,
}

impl CompanionCommand {
    /// Return the stable opcode.
    pub const fn opcode(self) -> u8 {
        match self {
            Self::RegisterApplication => OP_REGISTER_APPLICATION,
            Self::ForgetApplication => OP_FORGET_APPLICATION,
            Self::SaveProfile => OP_SAVE_PROFILE,
            Self::ResetOrientation => OP_RESET_ORIENTATION,
            Self::CalibrateImu { .. } => OP_CALIBRATE_IMU,
            Self::SetTelemetryRate { .. } => OP_SET_TELEMETRY_RATE,
            Self::RestoreDefaults => OP_RESTORE_DEFAULTS,
        }
    }

    /// Encode into the existing fixed 16-byte TLV format.
    pub fn encode(self) -> [u8; TLV_PACKET_SIZE] {
        let mut bytes = [0; TLV_PACKET_SIZE];
        bytes[0] = self.opcode();
        match self {
            Self::CalibrateImu { mode } => {
                bytes[1] = 1;
                bytes[2] = mode;
            }
            Self::SetTelemetryRate { rate } => {
                bytes[1] = 1;
                bytes[2] = rate as u8;
            }
            Self::RegisterApplication
            | Self::ForgetApplication
            | Self::SaveProfile
            | Self::ResetOrientation
            | Self::RestoreDefaults => {}
        }
        bytes
    }

    /// Parse a complete fixed-size or minimally sized TLV packet.
    pub fn parse(raw: &[u8]) -> Result<Self, (u8, ApiStatus)> {
        if raw.len() < 2 {
            return Err((raw.first().copied().unwrap_or(0), ApiStatus::InvalidLength));
        }
        let opcode = raw[0];
        let len = raw[1] as usize;
        if len > TLV_MAX_PAYLOAD_LEN || raw.len() < 2 + len {
            return Err((opcode, ApiStatus::InvalidLength));
        }
        let payload = &raw[2..2 + len];
        match opcode {
            OP_REGISTER_APPLICATION if len == 0 => Ok(Self::RegisterApplication),
            OP_FORGET_APPLICATION if len == 0 => Ok(Self::ForgetApplication),
            OP_SAVE_PROFILE if len == 0 => Ok(Self::SaveProfile),
            OP_RESET_ORIENTATION if len == 0 => Ok(Self::ResetOrientation),
            OP_RESTORE_DEFAULTS if len == 0 => Ok(Self::RestoreDefaults),
            OP_CALIBRATE_IMU if len == 1 && payload[0] == 0 => {
                Ok(Self::CalibrateImu { mode: payload[0] })
            }
            OP_SET_TELEMETRY_RATE if len == 1 => Ok(Self::SetTelemetryRate {
                rate: TelemetryRate::from_u8(payload[0])
                    .ok_or((opcode, ApiStatus::InvalidParameter))?,
            }),
            OP_CALIBRATE_IMU | OP_SET_TELEMETRY_RATE => Err((
                opcode,
                if len == 1 {
                    ApiStatus::InvalidParameter
                } else {
                    ApiStatus::InvalidLength
                },
            )),
            OP_REGISTER_APPLICATION
            | OP_FORGET_APPLICATION
            | OP_SAVE_PROFILE
            | OP_RESET_ORIENTATION
            | OP_RESTORE_DEFAULTS => Err((opcode, ApiStatus::InvalidLength)),
            _ => Err((opcode, ApiStatus::InvalidOpcode)),
        }
    }
}

/// Result reported for an IMU calibration operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibrationResult {
    /// Calibration completed.
    Success,
    /// The measured peak-to-peak movement was too large.
    MotionDetected,
    /// The sample was absent/invalid or capture did not complete.
    InvalidSensor,
    /// Calibration could not be persisted.
    StorageError,
}

impl CalibrationResult {
    fn from_u8(value: u8) -> Option<Self> {
        match value {
            0 => Some(Self::Success),
            1 => Some(Self::MotionDetected),
            2 => Some(Self::InvalidSensor),
            3 => Some(Self::StorageError),
            _ => None,
        }
    }

    /// Return the stable event byte.
    pub const fn to_u8(self) -> u8 {
        self as u8
    }
}

/// Result reported for a profile persistence operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProfileResult {
    /// Persistence completed.
    Success,
    /// Flash erase or write failed.
    StorageError,
    /// Current runtime state could not produce a valid profile.
    InvalidProfile,
}

impl ProfileResult {
    fn from_u8(value: u8) -> Option<Self> {
        match value {
            0 => Some(Self::Success),
            1 => Some(Self::StorageError),
            2 => Some(Self::InvalidProfile),
            _ => None,
        }
    }

    /// Return the stable event byte.
    pub const fn to_u8(self) -> u8 {
        self as u8
    }
}

/// Additive v1.1 event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CompanionEvent {
    /// Sequenced gesture suitable for audio deduplication.
    GestureV2 {
        /// Animation/event type identifier.
        animation_id: u8,
        /// Monotonic gesture sequence, wrapping at 65,535.
        sequence: u16,
        /// Firmware uptime in milliseconds.
        uptime_ms: u32,
        /// Peak absolute accelerometer raw count.
        peak_accel: i16,
    },
    /// Calibration lifecycle update.
    CalibrationStatus {
        /// `0` idle, `1` running, `2` complete.
        state: u8,
        /// Terminal result, interpreted when state is complete.
        result: CalibrationResult,
    },
    /// Profile persistence state.
    ProfileStatus {
        /// Persisted schema/profile version.
        profile_version: u8,
        /// `0` persisted, `1` runtime differs from saved data.
        dirty: u8,
        /// Last persistence result.
        result: ProfileResult,
    },
}

impl CompanionEvent {
    /// Encode as a fixed 16-byte TLV event.
    pub fn encode(self) -> [u8; TLV_PACKET_SIZE] {
        let mut bytes = [0; TLV_PACKET_SIZE];
        match self {
            Self::GestureV2 {
                animation_id,
                sequence,
                uptime_ms,
                peak_accel,
            } => {
                bytes[0] = EVT_GESTURE_V2;
                bytes[1] = 9;
                bytes[2] = animation_id;
                bytes[3..5].copy_from_slice(&sequence.to_le_bytes());
                bytes[5..9].copy_from_slice(&uptime_ms.to_le_bytes());
                bytes[9..11].copy_from_slice(&peak_accel.to_le_bytes());
            }
            Self::CalibrationStatus { state, result } => {
                bytes[0] = EVT_CALIBRATION_STATUS;
                bytes[1] = 2;
                bytes[2] = state;
                bytes[3] = result.to_u8();
            }
            Self::ProfileStatus {
                profile_version,
                dirty,
                result,
            } => {
                bytes[0] = EVT_PROFILE_STATUS;
                bytes[1] = 3;
                bytes[2] = profile_version;
                bytes[3] = dirty;
                bytes[4] = result.to_u8();
            }
        }
        bytes
    }

    /// Decode a v1.1 event, rejecting malformed payloads and unknown values.
    pub fn parse(raw: &[u8]) -> Option<Self> {
        if raw.len() < 2 {
            return None;
        }
        let len = raw[1] as usize;
        if len > TLV_MAX_PAYLOAD_LEN || raw.len() < 2 + len {
            return None;
        }
        let payload = &raw[2..2 + len];
        match (raw[0], len) {
            (EVT_GESTURE_V2, 9) => Some(Self::GestureV2 {
                animation_id: payload[0],
                sequence: u16::from_le_bytes([payload[1], payload[2]]),
                uptime_ms: u32::from_le_bytes([payload[3], payload[4], payload[5], payload[6]]),
                peak_accel: i16::from_le_bytes([payload[7], payload[8]]),
            }),
            (EVT_CALIBRATION_STATUS, 2) => Some(Self::CalibrationStatus {
                state: payload[0],
                result: CalibrationResult::from_u8(payload[1])?,
            }),
            (EVT_PROFILE_STATUS, 3) => Some(Self::ProfileStatus {
                profile_version: payload[0],
                dirty: payload[1],
                result: ProfileResult::from_u8(payload[2])?,
            }),
            _ => None,
        }
    }
}

/// Parse either a legacy event or a v1.1 event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SwordEvent {
    /// Event from the original protocol.
    Legacy(ApiEvent),
    /// Additive v1.1 event.
    Companion(CompanionEvent),
}

impl SwordEvent {
    /// Parse a fixed GATT event notification.
    pub fn parse(raw: &[u8]) -> Option<Self> {
        CompanionEvent::parse(raw)
            .map(Self::Companion)
            .or_else(|| ApiEvent::parse(raw).map(Self::Legacy))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn device_info_and_capabilities_round_trip() {
        let capabilities = Capabilities::new(
            Capabilities::DEVICE_INFO | Capabilities::CALIBRATION | Capabilities::GESTURE_V2,
        );
        assert!(capabilities.contains(Capabilities::CALIBRATION));
        assert!(!capabilities.contains(Capabilities::BATTERY));
        let info = DeviceInfo {
            protocol_major: 1,
            protocol_minor: 1,
            firmware_major: 2,
            firmware_minor: 3,
            firmware_patch: 4,
            sample_rate_hz: 20,
            capabilities,
            status_flags: 3,
            reset_reason: 255,
        };
        assert_eq!(DeviceInfo::decode(&info.encode()), Some(info));
        assert_eq!(DeviceInfo::decode(&[0; 11]), None);
    }

    #[test]
    fn v11_commands_round_trip_and_reject_invalid_packets() {
        for command in [
            CompanionCommand::RegisterApplication,
            CompanionCommand::ForgetApplication,
            CompanionCommand::SaveProfile,
            CompanionCommand::ResetOrientation,
            CompanionCommand::CalibrateImu { mode: 0 },
            CompanionCommand::SetTelemetryRate {
                rate: TelemetryRate::TenHz,
            },
            CompanionCommand::RestoreDefaults,
        ] {
            assert_eq!(CompanionCommand::parse(&command.encode()), Ok(command));
        }
        assert_eq!(TelemetryRate::from_u8(2), None);
        assert_eq!(TelemetryRate::from_u8(1), Some(TelemetryRate::TwentyHz));
        assert_eq!(
            CompanionCommand::parse(&[]),
            Err((0, ApiStatus::InvalidLength))
        );
        assert_eq!(
            CompanionCommand::parse(&[OP_SET_TELEMETRY_RATE, 1, 9]),
            Err((OP_SET_TELEMETRY_RATE, ApiStatus::InvalidParameter))
        );
        assert_eq!(
            CompanionCommand::parse(&[OP_CALIBRATE_IMU, 2, 0, 0]),
            Err((OP_CALIBRATE_IMU, ApiStatus::InvalidLength))
        );
        assert_eq!(
            CompanionCommand::parse(&[OP_CALIBRATE_IMU, 1, 1]),
            Err((OP_CALIBRATE_IMU, ApiStatus::InvalidParameter))
        );
        assert_eq!(
            CompanionCommand::parse(&[OP_SAVE_PROFILE, 1, 0]),
            Err((OP_SAVE_PROFILE, ApiStatus::InvalidLength))
        );
        assert_eq!(
            CompanionCommand::parse(&[99, 0]),
            Err((99, ApiStatus::InvalidOpcode))
        );
        assert_eq!(
            CompanionCommand::parse(&[OP_SAVE_PROFILE, 15, 0]),
            Err((OP_SAVE_PROFILE, ApiStatus::InvalidLength))
        );
    }

    #[test]
    fn v11_events_round_trip_and_reject_unknown_values() {
        for event in [
            CompanionEvent::GestureV2 {
                animation_id: 3,
                sequence: 0xABCD,
                uptime_ms: 0x12345678,
                peak_accel: -2000,
            },
            CompanionEvent::CalibrationStatus {
                state: 2,
                result: CalibrationResult::StorageError,
            },
            CompanionEvent::ProfileStatus {
                profile_version: 1,
                dirty: 0,
                result: ProfileResult::InvalidProfile,
            },
        ] {
            assert_eq!(CompanionEvent::parse(&event.encode()), Some(event));
            assert!(SwordEvent::parse(&event.encode()).is_some());
        }
        let mut packet = CompanionEvent::CalibrationStatus {
            state: 2,
            result: CalibrationResult::Success,
        }
        .encode();
        packet[3] = 99;
        assert_eq!(CompanionEvent::parse(&packet), None);
        assert_eq!(CompanionEvent::parse(&[]), None);
        assert_eq!(SwordEvent::parse(&[EVT_GESTURE_V2, 14, 0]), None);
        assert_eq!(CompanionEvent::parse(&[99, 0]), None);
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
        assert_eq!(CalibrationResult::from_u8(99), None);
        assert_eq!(ProfileResult::from_u8(0), Some(ProfileResult::Success));
        assert_eq!(ProfileResult::from_u8(1), Some(ProfileResult::StorageError));
        assert_eq!(ProfileResult::from_u8(99), None);
    }
}
