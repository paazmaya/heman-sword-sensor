//! Canonical BLE command and event protocol.
//!
//! Every packet is 16 bytes: `[opcode, payload_len, transaction_id:u16,
//! payload..., zero padding]`. Transaction IDs correlate one command with its
//! acknowledgement. They are not security credentials.

use crate::{
    companion_api::{CalibrationResult, ProfileResult, TelemetryRate},
    led::{LedAnimation, LedControlMode, RgbColor},
};

/// Fixed GATT characteristic buffer size for `command_control`.
pub const TLV_PACKET_SIZE: usize = 16;
/// Packet header size: opcode, payload length, and transaction ID.
pub const TLV_HEADER_SIZE: usize = 4;
/// Maximum payload length inside a 16-byte packet.
pub const TLV_MAX_PAYLOAD_LEN: usize = TLV_PACKET_SIZE - TLV_HEADER_SIZE;

/// `0x01`: set LED mode.
pub const OP_SET_LED_MODE: u8 = 0x01;
/// `0x02`: set master brightness.
pub const OP_SET_BRIGHTNESS: u8 = 0x02;
/// `0x03`: trigger an animation.
pub const OP_TRIGGER_ANIMATION: u8 = 0x03;
/// `0x04`: update motion thresholds.
pub const OP_SET_THRESHOLDS: u8 = 0x04;
/// `0x05`: request a status snapshot.
pub const OP_GET_STATUS: u8 = 0x05;
/// `0x06`: clear stored bonded-device data.
pub const OP_CLEAR_BONDED_DEVICES: u8 = 0x06;
/// `0x07`: persist application registration.
pub const OP_REGISTER_APPLICATION: u8 = 0x07;
/// `0x08`: forget application registration and profile data.
pub const OP_FORGET_APPLICATION: u8 = 0x08;
/// `0x09`: save the current runtime profile.
pub const OP_SAVE_PROFILE: u8 = 0x09;
/// `0x0A`: use the current orientation as the display reference.
pub const OP_RESET_ORIENTATION: u8 = 0x0A;
/// `0x0B`: begin stationary IMU calibration.
pub const OP_CALIBRATE_IMU: u8 = 0x0B;
/// `0x0C`: change telemetry decimation.
pub const OP_SET_TELEMETRY_RATE: u8 = 0x0C;
/// `0x0D`: restore and persist runtime defaults.
pub const OP_RESTORE_DEFAULTS: u8 = 0x0D;

/// `0x80`: command acknowledgement event.
pub const EVT_COMMAND_ACK: u8 = 0x80;
/// `0x81`: sequenced gesture event.
pub const EVT_GESTURE: u8 = 0x81;
/// `0x82`: device-status event.
pub const EVT_DEVICE_STATUS: u8 = 0x82;
/// `0x83`: calibration lifecycle event.
pub const EVT_CALIBRATION_STATUS: u8 = 0x83;
/// `0x84`: profile persistence lifecycle event.
pub const EVT_PROFILE_STATUS: u8 = 0x84;

/// Status/error codes returned in [`ApiEvent::CommandAck`].
#[cfg_attr(feature = "embedded", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ApiStatus {
    /// Command completed successfully.
    Ok = 0x00,
    /// Opcode is not recognized.
    InvalidOpcode = 0x01,
    /// The declared payload length is invalid or truncated.
    InvalidLength = 0x02,
    /// A payload value is outside the accepted domain.
    InvalidParameter = 0x03,
    /// A queue or storage operation failed.
    QueueOrStorageError = 0x04,
}

impl ApiStatus {
    /// Return the stable status wire byte.
    pub const fn to_u8(self) -> u8 {
        self as u8
    }

    /// Parse a status wire byte, returning `None` for unknown values.
    pub const fn from_u8(val: u8) -> Option<Self> {
        match val {
            0x00 => Some(Self::Ok),
            0x01 => Some(Self::InvalidOpcode),
            0x02 => Some(Self::InvalidLength),
            0x03 => Some(Self::InvalidParameter),
            0x04 => Some(Self::QueueOrStorageError),
            _ => None,
        }
    }
}

/// Error returned while parsing a v1 command packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CommandParseError {
    /// Transaction ID from the packet header, or zero if the header is truncated.
    pub transaction_id: u16,
    /// Opcode from the packet, or zero if absent.
    pub opcode: u8,
    /// Stable status describing why parsing failed.
    pub status: ApiStatus,
}

/// Commands sent from the companion to the sword over `command_control`.
#[cfg_attr(feature = "embedded", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ApiCommand {
    /// Set automatic/manual LED mode and manual color.
    SetLedMode {
        /// Automatic or manual engine mode.
        mode: LedControlMode,
        /// Requested solid color in manual mode.
        color: RgbColor,
        /// Transient duration; zero selects the default.
        duration_ms: u16,
    },
    /// Set global LED brightness.
    SetBrightness {
        /// Master brightness (`0..=255`).
        brightness: u8,
    },
    /// Trigger an animation.
    TriggerAnimation {
        /// Animation and optional solid color.
        animation: LedAnimation,
        /// Transient duration; zero selects the default.
        duration_ms: u16,
    },
    /// Update positive raw-count gesture thresholds.
    SetThresholds {
        /// Positive thrust threshold.
        thrust_threshold: i16,
        /// Impact threshold, greater than the thrust threshold.
        impact_threshold: i16,
    },
    /// Request a correlated status snapshot.
    GetStatus,
    /// Clear the stored BLE registration.
    ClearBondedDevices,
    /// Persist completion of application onboarding.
    RegisterApplication,
    /// Clear application registration and profile metadata.
    ForgetApplication,
    /// Persist the complete current runtime profile.
    SaveProfile,
    /// Reset the display orientation reference.
    ResetOrientation,
    /// Begin stationary IMU calibration.
    CalibrateImu {
        /// Calibration mode; only zero is defined.
        mode: u8,
    },
    /// Select notification decimation.
    SetTelemetryRate {
        /// Requested output rate.
        rate: TelemetryRate,
    },
    /// Restore and persist runtime defaults.
    RestoreDefaults,
}

impl ApiCommand {
    /// Return the stable opcode.
    pub const fn opcode(self) -> u8 {
        match self {
            Self::SetLedMode { .. } => OP_SET_LED_MODE,
            Self::SetBrightness { .. } => OP_SET_BRIGHTNESS,
            Self::TriggerAnimation { .. } => OP_TRIGGER_ANIMATION,
            Self::SetThresholds { .. } => OP_SET_THRESHOLDS,
            Self::GetStatus => OP_GET_STATUS,
            Self::ClearBondedDevices => OP_CLEAR_BONDED_DEVICES,
            Self::RegisterApplication => OP_REGISTER_APPLICATION,
            Self::ForgetApplication => OP_FORGET_APPLICATION,
            Self::SaveProfile => OP_SAVE_PROFILE,
            Self::ResetOrientation => OP_RESET_ORIENTATION,
            Self::CalibrateImu { .. } => OP_CALIBRATE_IMU,
            Self::SetTelemetryRate { .. } => OP_SET_TELEMETRY_RATE,
            Self::RestoreDefaults => OP_RESTORE_DEFAULTS,
        }
    }

    /// Encode this command with a caller-owned rolling transaction ID.
    pub fn encode(self, transaction_id: u16) -> [u8; TLV_PACKET_SIZE] {
        let mut buf = [0; TLV_PACKET_SIZE];
        buf[0] = self.opcode();
        buf[2..4].copy_from_slice(&transaction_id.to_le_bytes());
        match self {
            Self::SetLedMode {
                mode,
                color,
                duration_ms,
            } => {
                buf[1] = 6;
                buf[4] = u8::from(mode == LedControlMode::ManualOverride);
                buf[5..8].copy_from_slice(&[color.r, color.g, color.b]);
                buf[8..10].copy_from_slice(&duration_ms.to_le_bytes());
            }
            Self::SetBrightness { brightness } => {
                buf[1] = 1;
                buf[4] = brightness;
            }
            Self::TriggerAnimation {
                animation,
                duration_ms,
            } => {
                buf[1] = 6;
                buf[4] = animation.id();
                buf[5..7].copy_from_slice(&duration_ms.to_le_bytes());
                if let LedAnimation::SolidColor(color) = animation {
                    buf[7..10].copy_from_slice(&[color.r, color.g, color.b]);
                }
            }
            Self::SetThresholds {
                thrust_threshold,
                impact_threshold,
            } => {
                buf[1] = 4;
                buf[4..6].copy_from_slice(&thrust_threshold.to_le_bytes());
                buf[6..8].copy_from_slice(&impact_threshold.to_le_bytes());
            }
            Self::CalibrateImu { mode } => {
                buf[1] = 1;
                buf[4] = mode;
            }
            Self::SetTelemetryRate { rate } => {
                buf[1] = 1;
                buf[4] = rate as u8;
            }
            Self::GetStatus
            | Self::ClearBondedDevices
            | Self::RegisterApplication
            | Self::ForgetApplication
            | Self::SaveProfile
            | Self::ResetOrientation
            | Self::RestoreDefaults => buf[1] = 0,
        }
        buf
    }

    /// Parse a command and its transaction ID.
    pub fn parse(raw: &[u8]) -> Result<(u16, Self), CommandParseError> {
        let opcode = raw.first().copied().unwrap_or(0);
        let transaction_id = raw
            .get(2..4)
            .and_then(|bytes| bytes.try_into().ok())
            .map(u16::from_le_bytes)
            .unwrap_or(0);
        let fail = |status| CommandParseError {
            transaction_id,
            opcode,
            status,
        };
        if raw.len() < TLV_HEADER_SIZE {
            return Err(fail(ApiStatus::InvalidLength));
        }
        let len = raw[1] as usize;
        if len > TLV_MAX_PAYLOAD_LEN || raw.len() < TLV_HEADER_SIZE + len {
            return Err(fail(ApiStatus::InvalidLength));
        }
        let payload = &raw[TLV_HEADER_SIZE..TLV_HEADER_SIZE + len];
        let require_len = |expected: usize| {
            if len == expected {
                Ok(())
            } else {
                Err(fail(ApiStatus::InvalidLength))
            }
        };

        let command = match opcode {
            OP_SET_LED_MODE => {
                require_len(6)?;
                let mode = match payload[0] {
                    0 => LedControlMode::AutoMotion,
                    1 => LedControlMode::ManualOverride,
                    _ => return Err(fail(ApiStatus::InvalidParameter)),
                };
                Self::SetLedMode {
                    mode,
                    color: RgbColor::new(payload[1], payload[2], payload[3]),
                    duration_ms: u16::from_le_bytes([payload[4], payload[5]]),
                }
            }
            OP_SET_BRIGHTNESS => {
                require_len(1)?;
                Self::SetBrightness {
                    brightness: payload[0],
                }
            }
            OP_TRIGGER_ANIMATION => {
                if len != 3 && len != 6 {
                    return Err(fail(ApiStatus::InvalidLength));
                }
                let color = if len == 6 {
                    RgbColor::new(payload[3], payload[4], payload[5])
                } else {
                    RgbColor::WHITE
                };
                let animation = LedAnimation::from_id(payload[0], color)
                    .ok_or_else(|| fail(ApiStatus::InvalidParameter))?;
                Self::TriggerAnimation {
                    animation,
                    duration_ms: u16::from_le_bytes([payload[1], payload[2]]),
                }
            }
            OP_SET_THRESHOLDS => {
                require_len(4)?;
                let thrust = i16::from_le_bytes([payload[0], payload[1]]);
                let impact = i16::from_le_bytes([payload[2], payload[3]]);
                if thrust <= 0 || impact <= thrust {
                    return Err(fail(ApiStatus::InvalidParameter));
                }
                Self::SetThresholds {
                    thrust_threshold: thrust,
                    impact_threshold: impact,
                }
            }
            OP_GET_STATUS => {
                require_len(0)?;
                Self::GetStatus
            }
            OP_CLEAR_BONDED_DEVICES => {
                require_len(0)?;
                Self::ClearBondedDevices
            }
            OP_REGISTER_APPLICATION => {
                require_len(0)?;
                Self::RegisterApplication
            }
            OP_FORGET_APPLICATION => {
                require_len(0)?;
                Self::ForgetApplication
            }
            OP_SAVE_PROFILE => {
                require_len(0)?;
                Self::SaveProfile
            }
            OP_RESET_ORIENTATION => {
                require_len(0)?;
                Self::ResetOrientation
            }
            OP_CALIBRATE_IMU => {
                require_len(1)?;
                if payload[0] != 0 {
                    return Err(fail(ApiStatus::InvalidParameter));
                }
                Self::CalibrateImu { mode: 0 }
            }
            OP_SET_TELEMETRY_RATE => {
                require_len(1)?;
                Self::SetTelemetryRate {
                    rate: TelemetryRate::from_u8(payload[0])
                        .ok_or_else(|| fail(ApiStatus::InvalidParameter))?,
                }
            }
            OP_RESTORE_DEFAULTS => {
                require_len(0)?;
                Self::RestoreDefaults
            }
            _ => return Err(fail(ApiStatus::InvalidOpcode)),
        };
        Ok((transaction_id, command))
    }
}

/// Events and responses sent from the sword to the client.
#[cfg_attr(feature = "embedded", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ApiEvent {
    /// Correlated acknowledgement.
    CommandAck {
        /// ID of the request.
        transaction_id: u16,
        /// Acknowledged opcode.
        ref_opcode: u8,
        /// Result.
        status: ApiStatus,
    },
    /// Sequenced motion event.
    GestureEvent {
        /// Animation ID.
        animation_id: u8,
        /// Connection-local monotonic sequence.
        sequence: u16,
        /// Firmware uptime in milliseconds.
        uptime_ms: u32,
        /// Peak absolute gravity-compensated accelerometer count, saturated at `i16::MAX`.
        peak_accel: i16,
    },
    /// Correlated runtime snapshot.
    DeviceStatus {
        /// Correlating request ID.
        transaction_id: u16,
        /// Pairing lifecycle byte.
        pairing_status: u8,
        /// LED mode.
        led_mode: u8,
        /// Current animation.
        active_animation: u8,
        /// Brightness.
        brightness: u8,
        /// Current thrust threshold.
        thrust_threshold: i16,
        /// Current impact threshold.
        impact_threshold: i16,
    },
    /// Calibration lifecycle.
    CalibrationStatus {
        /// Correlating command ID.
        transaction_id: u16,
        /// 0 idle, 1 running, 2 complete.
        state: u8,
        /// Terminal result.
        result: CalibrationResult,
    },
    /// Profile persistence lifecycle.
    ProfileStatus {
        /// Correlating command ID.
        transaction_id: u16,
        /// Schema version.
        profile_version: u8,
        /// Whether runtime differs from persisted state.
        dirty: u8,
        /// Persistence result.
        result: ProfileResult,
    },
}

impl ApiEvent {
    /// Encode this event.
    pub fn encode(self) -> [u8; TLV_PACKET_SIZE] {
        let mut buf = [0; TLV_PACKET_SIZE];
        match self {
            Self::CommandAck {
                transaction_id,
                ref_opcode,
                status,
            } => {
                set_header(&mut buf, EVT_COMMAND_ACK, transaction_id, 2);
                buf[4] = ref_opcode;
                buf[5] = status.to_u8();
            }
            Self::GestureEvent {
                animation_id,
                sequence,
                uptime_ms,
                peak_accel,
            } => {
                set_header(&mut buf, EVT_GESTURE, 0, 9);
                buf[4] = animation_id;
                buf[5..7].copy_from_slice(&sequence.to_le_bytes());
                buf[7..11].copy_from_slice(&uptime_ms.to_le_bytes());
                buf[11..13].copy_from_slice(&peak_accel.to_le_bytes());
            }
            Self::DeviceStatus {
                transaction_id,
                pairing_status,
                led_mode,
                active_animation,
                brightness,
                thrust_threshold,
                impact_threshold,
            } => {
                set_header(&mut buf, EVT_DEVICE_STATUS, transaction_id, 8);
                buf[4] = pairing_status;
                buf[5] = led_mode;
                buf[6] = active_animation;
                buf[7] = brightness;
                buf[8..10].copy_from_slice(&thrust_threshold.to_le_bytes());
                buf[10..12].copy_from_slice(&impact_threshold.to_le_bytes());
            }
            Self::CalibrationStatus {
                transaction_id,
                state,
                result,
            } => {
                set_header(&mut buf, EVT_CALIBRATION_STATUS, transaction_id, 2);
                buf[4] = state;
                buf[5] = result.to_u8();
            }
            Self::ProfileStatus {
                transaction_id,
                profile_version,
                dirty,
                result,
            } => {
                set_header(&mut buf, EVT_PROFILE_STATUS, transaction_id, 3);
                buf[4] = profile_version;
                buf[5] = dirty;
                buf[6] = result.to_u8();
            }
        }
        buf
    }

    /// Parse an event.
    pub fn parse(raw: &[u8]) -> Option<Self> {
        if raw.len() < TLV_HEADER_SIZE {
            return None;
        }
        let len = raw[1] as usize;
        if len > TLV_MAX_PAYLOAD_LEN || raw.len() < TLV_HEADER_SIZE + len {
            return None;
        }
        let transaction_id = u16::from_le_bytes([raw[2], raw[3]]);
        let payload = &raw[TLV_HEADER_SIZE..TLV_HEADER_SIZE + len];
        match (raw[0], len) {
            (EVT_COMMAND_ACK, 2) => Some(Self::CommandAck {
                transaction_id,
                ref_opcode: payload[0],
                status: ApiStatus::from_u8(payload[1])?,
            }),
            (EVT_GESTURE, 9) if transaction_id == 0 => Some(Self::GestureEvent {
                animation_id: payload[0],
                sequence: u16::from_le_bytes([payload[1], payload[2]]),
                uptime_ms: u32::from_le_bytes([payload[3], payload[4], payload[5], payload[6]]),
                peak_accel: i16::from_le_bytes([payload[7], payload[8]]),
            }),
            (EVT_DEVICE_STATUS, 8) => Some(Self::DeviceStatus {
                transaction_id,
                pairing_status: payload[0],
                led_mode: payload[1],
                active_animation: payload[2],
                brightness: payload[3],
                thrust_threshold: i16::from_le_bytes([payload[4], payload[5]]),
                impact_threshold: i16::from_le_bytes([payload[6], payload[7]]),
            }),
            (EVT_CALIBRATION_STATUS, 2) => Some(Self::CalibrationStatus {
                transaction_id,
                state: payload[0],
                result: CalibrationResult::from_u8(payload[1])?,
            }),
            (EVT_PROFILE_STATUS, 3) => Some(Self::ProfileStatus {
                transaction_id,
                profile_version: payload[0],
                dirty: payload[1],
                result: ProfileResult::from_u8(payload[2])?,
            }),
            _ => None,
        }
    }
}

fn set_header(packet: &mut [u8; TLV_PACKET_SIZE], opcode: u8, id: u16, len: u8) {
    packet[0] = opcode;
    packet[1] = len;
    packet[2..4].copy_from_slice(&id.to_le_bytes());
}
