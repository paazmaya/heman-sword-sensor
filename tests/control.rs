use heman_sword_sensor::{
    api::{ApiCommand, ApiEvent, ApiStatus, OP_CLEAR_BONDED_DEVICES},
    companion_api::TelemetryRate,
    control::{dispatch, led_action, CommandTarget, DispatchError, LedAction, RuntimeAction},
    led::{LedAnimation, LedControlMode, LedEngine, RgbColor},
};

const TX: u16 = 7;

struct Runtime {
    capacity: usize,
    led_capacity: usize,
    runtime_capacity: usize,
    leds: Vec<LedAction>,
    runtime: Vec<(u16, RuntimeAction)>,
    thresholds: (i16, i16),
    events: Vec<ApiEvent>,
    telemetry: TelemetryRate,
    orientation_resets: usize,
}

impl Runtime {
    fn new() -> Self {
        Self {
            capacity: 8,
            led_capacity: 1,
            runtime_capacity: 1,
            leds: Vec::new(),
            runtime: Vec::new(),
            thresholds: (50, 300),
            events: Vec::new(),
            telemetry: TelemetryRate::TwentyHz,
            orientation_resets: 0,
        }
    }
}

impl CommandTarget for Runtime {
    fn response_capacity(&self) -> usize {
        self.capacity - self.events.len()
    }

    fn enqueue_led(&mut self, action: LedAction) -> bool {
        if self.leds.len() == self.led_capacity {
            return false;
        }
        self.leds.push(action);
        true
    }

    fn enqueue_runtime(&mut self, transaction_id: u16, action: RuntimeAction) -> bool {
        if self.runtime.len() == self.runtime_capacity {
            return false;
        }
        self.runtime.push((transaction_id, action));
        true
    }

    fn set_thresholds(&mut self, thrust: i16, impact: i16) {
        self.thresholds = (thrust, impact);
    }

    fn set_telemetry_rate(&mut self, rate: TelemetryRate) {
        self.telemetry = rate;
    }

    fn reset_orientation(&mut self) {
        self.orientation_resets += 1;
    }

    fn status(&self, transaction_id: u16) -> ApiEvent {
        ApiEvent::DeviceStatus {
            transaction_id,
            pairing_status: 0,
            led_mode: 0,
            active_animation: 1,
            brightness: 255,
            thrust_threshold: self.thresholds.0,
            impact_threshold: self.thresholds.1,
        }
    }

    fn respond(&mut self, event: ApiEvent) {
        self.events.push(event);
    }
}

#[test]
fn rejected_queues_never_acknowledge_success_or_mutate_applied_state() {
    let mut runtime = Runtime::new();
    let mut engine = LedEngine::new();
    let command = ApiCommand::SetBrightness { brightness: 20 }.encode(TX);
    assert_eq!(dispatch(&command, &mut runtime), Ok(()));
    assert_eq!(engine.brightness(), 255);
    runtime.leds[0].apply(&mut engine);
    assert_eq!(engine.brightness(), 20);
    assert_eq!(dispatch(&command, &mut runtime), Ok(()));
    assert_eq!(
        runtime.events,
        [
            ApiEvent::CommandAck {
                transaction_id: TX,
                ref_opcode: 2,
                status: ApiStatus::Ok,
            },
            ApiEvent::CommandAck {
                transaction_id: TX,
                ref_opcode: 2,
                status: ApiStatus::QueueOrStorageError,
            },
        ]
    );

    assert_eq!(
        dispatch(&ApiCommand::ClearBondedDevices.encode(TX), &mut runtime),
        Ok(())
    );
    assert_eq!(runtime.events.len(), 2, "erase ACK must await persistence");
    assert_eq!(
        dispatch(&ApiCommand::ClearBondedDevices.encode(TX), &mut runtime),
        Ok(())
    );
    assert_eq!(runtime.runtime.len(), 1);
    assert_eq!(
        runtime.events[2],
        ApiEvent::CommandAck {
            transaction_id: TX,
            ref_opcode: OP_CLEAR_BONDED_DEVICES,
            status: ApiStatus::QueueOrStorageError,
        }
    );
}

#[test]
fn response_saturation_refuses_every_side_effect() {
    let mut runtime = Runtime::new();
    runtime.capacity = 1;
    for command in [
        ApiCommand::SetThresholds {
            thrust_threshold: 100,
            impact_threshold: 500,
        },
        ApiCommand::SetBrightness { brightness: 0 },
        ApiCommand::ClearBondedDevices,
        ApiCommand::GetStatus,
        ApiCommand::SaveProfile,
    ] {
        assert_eq!(
            dispatch(&command.encode(TX), &mut runtime),
            Err(DispatchError::ResponseQueueFull)
        );
    }
    assert!(runtime.events.is_empty());
    assert!(runtime.leds.is_empty());
    assert!(runtime.runtime.is_empty());
    assert_eq!(runtime.thresholds, (50, 300));
}

#[test]
fn canonical_commands_route_to_immediate_and_async_runtime_actions() {
    let mut runtime = Runtime::new();
    for command in [
        ApiCommand::RegisterApplication,
        ApiCommand::ForgetApplication,
        ApiCommand::SaveProfile,
        ApiCommand::CalibrateImu { mode: 0 },
        ApiCommand::RestoreDefaults,
    ] {
        let mut isolated = Runtime::new();
        dispatch(&command.encode(TX), &mut isolated).unwrap();
        assert_eq!(isolated.runtime[0].0, TX);
    }
    dispatch(
        &ApiCommand::SetTelemetryRate {
            rate: TelemetryRate::TenHz,
        }
        .encode(TX),
        &mut runtime,
    )
    .unwrap();
    assert_eq!(runtime.telemetry, TelemetryRate::TenHz);
    dispatch(&ApiCommand::ResetOrientation.encode(TX), &mut runtime).unwrap();
    assert_eq!(runtime.orientation_resets, 1);
}

#[test]
fn parse_errors_echo_the_packet_transaction_id() {
    let mut runtime = Runtime::new();
    let mut packet = ApiCommand::GetStatus.encode(0x1234);
    packet[1] = 1;
    dispatch(&packet, &mut runtime).unwrap();
    assert_eq!(
        runtime.events,
        [ApiEvent::CommandAck {
            transaction_id: 0x1234,
            ref_opcode: packet[0],
            status: ApiStatus::InvalidLength,
        }]
    );
}

#[test]
fn get_status_returns_correlated_ack_and_snapshot() {
    let mut runtime = Runtime::new();
    dispatch(&ApiCommand::GetStatus.encode(TX), &mut runtime).unwrap();
    assert_eq!(runtime.events.len(), 2);
    assert_eq!(
        runtime.events[0],
        ApiEvent::CommandAck {
            transaction_id: TX,
            ref_opcode: ApiCommand::GetStatus.opcode(),
            status: ApiStatus::Ok,
        }
    );
    assert_eq!(runtime.events[1], runtime.status(TX));
}

#[test]
fn led_commands_map_to_typed_actions_and_apply_to_the_engine() {
    let mut engine = LedEngine::new();
    let color = RgbColor::new(10, 20, 30);
    let mode = ApiCommand::SetLedMode {
        mode: LedControlMode::ManualOverride,
        color,
        duration_ms: 0,
    };
    led_action(&mode).unwrap().apply(&mut engine);
    assert_eq!(engine.control_mode(), LedControlMode::ManualOverride);
    assert_eq!(engine.tick(20), [color; heman_sword_sensor::led::NUM_LEDS]);
    LedAction::MotionGesture(LedAnimation::UpwardThrust).apply(&mut engine);
    assert_eq!(engine.current_animation(), LedAnimation::SolidColor(color));
    assert_eq!(led_action(&ApiCommand::SaveProfile), None);
    assert!(matches!(
        led_action(&ApiCommand::SetBrightness { brightness: 90 }),
        Some(LedAction::SetBrightness(90))
    ));
    assert!(matches!(
        led_action(&ApiCommand::TriggerAnimation {
            animation: LedAnimation::ImpactHit,
            duration_ms: 10,
        }),
        Some(LedAction::Trigger {
            duration_ms: 10,
            ..
        })
    ));
    let mut runtime = Runtime::new();
    dispatch(
        &ApiCommand::SetThresholds {
            thrust_threshold: 80,
            impact_threshold: 400,
        }
        .encode(TX),
        &mut runtime,
    )
    .unwrap();
    assert_eq!(runtime.thresholds, (80, 400));

    for command in [
        ApiCommand::SetLedMode {
            mode: LedControlMode::AutoMotion,
            color,
            duration_ms: 0,
        },
        ApiCommand::SetBrightness { brightness: 90 },
        ApiCommand::TriggerAnimation {
            animation: LedAnimation::ImpactHit,
            duration_ms: 10,
        },
    ] {
        let mut runtime = Runtime::new();
        dispatch(&command.encode(TX), &mut runtime).unwrap();
        assert_eq!(runtime.leds.len(), 1);
    }

    LedAction::SetMode {
        mode: LedControlMode::AutoMotion,
        color,
        duration_ms: 0,
    }
    .apply(&mut engine);
    LedAction::SetBrightness(42).apply(&mut engine);
    LedAction::Trigger {
        animation: LedAnimation::Off,
        duration_ms: 5,
    }
    .apply(&mut engine);
    LedAction::MotionGesture(LedAnimation::UpwardThrust).apply(&mut engine);
    assert_eq!(engine.brightness(), 42);
}

#[test]
fn deferred_commands_report_queue_rejection_and_map_every_opcode() {
    for action in [
        RuntimeAction::ClearBondedDevices,
        RuntimeAction::RegisterApplication,
        RuntimeAction::ForgetApplication,
        RuntimeAction::SaveProfile,
        RuntimeAction::CalibrateImu { mode: 0 },
        RuntimeAction::RestoreDefaults,
    ] {
        assert_ne!(action.opcode(), 0);
    }
    for command in [
        ApiCommand::ClearBondedDevices,
        ApiCommand::RegisterApplication,
        ApiCommand::ForgetApplication,
        ApiCommand::SaveProfile,
        ApiCommand::CalibrateImu { mode: 0 },
        ApiCommand::RestoreDefaults,
    ] {
        let mut runtime = Runtime::new();
        runtime.runtime_capacity = 0;
        dispatch(&command.encode(TX), &mut runtime).unwrap();
        assert!(matches!(
            runtime.events.as_slice(),
            [ApiEvent::CommandAck {
                transaction_id: TX,
                status: ApiStatus::QueueOrStorageError,
                ..
            }]
        ));
    }
}
