use heman_sword_sensor::{
    api::{
        ApiCommand, ApiEvent, ApiStatus, CommandParseError, EVT_COMMAND_ACK, OP_CALIBRATE_IMU,
        OP_CLEAR_BONDED_DEVICES, OP_GET_STATUS, OP_SET_BRIGHTNESS, OP_SET_LED_MODE,
        OP_SET_TELEMETRY_RATE, OP_SET_THRESHOLDS, OP_TRIGGER_ANIMATION, TLV_HEADER_SIZE,
        TLV_PACKET_SIZE,
    },
    companion_api::{CalibrationResult, ProfileResult, TelemetryRate},
    led::{LedAnimation, LedControlMode, RgbColor},
};

const TX: u16 = 0xABCD;

#[test]
fn status_codes_match_literal_wire_mapping() {
    for (byte, status) in [
        ApiStatus::Ok,
        ApiStatus::InvalidOpcode,
        ApiStatus::InvalidLength,
        ApiStatus::InvalidParameter,
        ApiStatus::QueueOrStorageError,
    ]
    .into_iter()
    .enumerate()
    {
        assert_eq!(status.to_u8(), byte as u8);
        assert_eq!(ApiStatus::from_u8(byte as u8), Some(status));
    }
    assert_eq!(ApiStatus::from_u8(5), None);
}

#[test]
fn every_v1_command_round_trips_with_transaction_id() {
    let commands = [
        ApiCommand::SetLedMode {
            mode: LedControlMode::ManualOverride,
            color: RgbColor::new(10, 200, 255),
            duration_ms: 1500,
        },
        ApiCommand::SetBrightness { brightness: 128 },
        ApiCommand::TriggerAnimation {
            animation: LedAnimation::SolidColor(RgbColor::new(255, 0, 128)),
            duration_ms: 500,
        },
        ApiCommand::SetThresholds {
            thrust_threshold: 75,
            impact_threshold: 450,
        },
        ApiCommand::GetStatus,
        ApiCommand::ClearBondedDevices,
        ApiCommand::RegisterApplication,
        ApiCommand::ForgetApplication,
        ApiCommand::SaveProfile,
        ApiCommand::ResetOrientation,
        ApiCommand::CalibrateImu { mode: 0 },
        ApiCommand::SetTelemetryRate {
            rate: TelemetryRate::TenHz,
        },
        ApiCommand::RestoreDefaults,
    ];

    for command in commands {
        let encoded = command.encode(TX);
        assert_eq!(encoded.len(), TLV_PACKET_SIZE);
        assert_eq!(&encoded[2..4], &TX.to_le_bytes());
        assert_eq!(ApiCommand::parse(&encoded), Ok((TX, command)));
    }
}

#[test]
fn command_parser_rejects_lengths_parameters_and_truncation() {
    assert_eq!(
        ApiCommand::parse(&[]),
        Err(CommandParseError {
            transaction_id: 0,
            opcode: 0,
            status: ApiStatus::InvalidLength,
        })
    );
    assert_eq!(
        ApiCommand::parse(&[OP_SET_BRIGHTNESS, 1, 0x34, 0x12, 1, 2])
            .unwrap()
            .1,
        ApiCommand::SetBrightness { brightness: 1 }
    );
    assert_eq!(
        ApiCommand::parse(&[OP_SET_LED_MODE, 6, 0, 0, 2, 0, 0, 0])
            .unwrap_err()
            .status,
        ApiStatus::InvalidLength
    );
    assert_eq!(
        ApiCommand::parse(&[OP_SET_LED_MODE, 6, 0, 0, 2, 0, 0, 0, 0, 0])
            .unwrap_err()
            .status,
        ApiStatus::InvalidParameter
    );
    assert_eq!(
        ApiCommand::parse(&[OP_SET_THRESHOLDS, 4, 0, 0, 100, 0, 50, 0])
            .unwrap_err()
            .status,
        ApiStatus::InvalidParameter
    );
    assert_eq!(
        ApiCommand::parse(&[OP_GET_STATUS, 1, 0, 0, 0])
            .unwrap_err()
            .status,
        ApiStatus::InvalidLength
    );
    assert_eq!(
        ApiCommand::parse(&[OP_CALIBRATE_IMU, 1, 1, 0, 1])
            .unwrap_err()
            .status,
        ApiStatus::InvalidParameter
    );
    assert_eq!(
        ApiCommand::parse(&[OP_SET_TELEMETRY_RATE, 1, 2, 0, 2])
            .unwrap_err()
            .status,
        ApiStatus::InvalidParameter
    );
    assert_eq!(
        ApiCommand::parse(&[OP_SET_BRIGHTNESS, 13, 0, 0, 1])
            .unwrap_err()
            .status,
        ApiStatus::InvalidLength
    );
    assert_eq!(
        ApiCommand::parse(&[0xFE, 0, 3, 0]).unwrap_err().status,
        ApiStatus::InvalidOpcode
    );
    assert_eq!(
        ApiCommand::parse(&[OP_TRIGGER_ANIMATION, 2, 0, 0, 1, 0])
            .unwrap_err()
            .status,
        ApiStatus::InvalidLength
    );
    assert_eq!(
        ApiCommand::parse(&[OP_TRIGGER_ANIMATION, 3, 0, 0, 0xFE, 0, 0])
            .unwrap_err()
            .status,
        ApiStatus::InvalidParameter
    );
    assert_eq!(
        ApiCommand::parse(&[OP_SET_LED_MODE, 6, 1, 0, 0, 1, 2, 3, 4, 5]),
        Ok((
            1,
            ApiCommand::SetLedMode {
                mode: LedControlMode::AutoMotion,
                color: RgbColor::new(1, 2, 3),
                duration_ms: 0x0504,
            }
        ))
    );
    assert_eq!(
        ApiCommand::parse(&[OP_TRIGGER_ANIMATION, 3, 1, 0, 2, 4, 5]),
        Ok((
            1,
            ApiCommand::TriggerAnimation {
                animation: LedAnimation::UpwardThrust,
                duration_ms: 0x0504,
            }
        ))
    );
}

#[test]
fn commands_use_the_shared_v1_header() {
    let packet = ApiCommand::SetBrightness { brightness: 0x80 }.encode(0x1234);
    assert_eq!(packet[..5], [OP_SET_BRIGHTNESS, 1, 0x34, 0x12, 0x80]);
    assert_eq!(TLV_HEADER_SIZE, 4);
    assert_eq!(
        ApiCommand::TriggerAnimation {
            animation: LedAnimation::UpwardThrust,
            duration_ms: 0x1234,
        }
        .encode(1)[..7],
        [OP_TRIGGER_ANIMATION, 6, 1, 0, 2, 0x34, 0x12]
    );
}

#[test]
fn every_v1_event_round_trips() {
    let events = [
        ApiEvent::CommandAck {
            transaction_id: TX,
            ref_opcode: OP_SET_LED_MODE,
            status: ApiStatus::Ok,
        },
        ApiEvent::GestureEvent {
            animation_id: LedAnimation::UpwardThrust.id(),
            sequence: 0x1234,
            uptime_ms: 0x89AB_CDEF,
            peak_accel: 420,
        },
        ApiEvent::DeviceStatus {
            transaction_id: TX,
            pairing_status: 3,
            led_mode: 0,
            active_animation: 1,
            brightness: 200,
            thrust_threshold: 50,
            impact_threshold: 300,
        },
        ApiEvent::CalibrationStatus {
            transaction_id: TX,
            state: 2,
            result: CalibrationResult::Success,
        },
        ApiEvent::ProfileStatus {
            transaction_id: TX,
            profile_version: 1,
            dirty: 0,
            result: ProfileResult::StorageError,
        },
    ];

    for event in events {
        assert_eq!(ApiEvent::parse(&event.encode()), Some(event));
    }
}

#[test]
fn event_ack_echoes_transaction_id_and_event_parser_rejects_malformed_packets() {
    let packet = ApiEvent::CommandAck {
        transaction_id: TX,
        ref_opcode: OP_CLEAR_BONDED_DEVICES,
        status: ApiStatus::QueueOrStorageError,
    }
    .encode();
    assert_eq!(packet[..6], [EVT_COMMAND_ACK, 2, 0xCD, 0xAB, 6, 4]);
    assert_eq!(ApiEvent::parse(&[]), None);
    assert_eq!(ApiEvent::parse(&[EVT_COMMAND_ACK, 2, 0, 0]), None);
    let mut invalid_status = packet;
    invalid_status[5] = 0xFF;
    assert_eq!(ApiEvent::parse(&invalid_status), None);
    assert_eq!(
        ApiEvent::parse(&[
            heman_sword_sensor::api::EVT_PROFILE_STATUS,
            3,
            0,
            0,
            1,
            0,
            99
        ]),
        None
    );
    assert_eq!(ApiEvent::parse(&[0xFF, 0, 0, 0]), None);
}
