//! Small, deterministic command-to-action seam shared by BLE and host tests.
//!
//! ```
//! use heman_sword_sensor::{api::ApiCommand, control::led_action, led::LedEngine};
//! let command = ApiCommand::SetBrightness { brightness: 128 };
//! let action = led_action(&command).unwrap();
//! let mut engine = LedEngine::new();
//! action.apply(&mut engine);
//! assert_eq!(engine.brightness(), 128);
//! ```

use crate::{
    api::{ApiCommand, ApiEvent, ApiStatus},
    companion_api::TelemetryRate,
    led::{LedAnimation, LedControlMode, LedEngine, RgbColor},
};

/// Effects needed to execute a BLE command; hardware adapters own the queues.
pub trait CommandTarget {
    /// Number of response slots available before starting an operation.
    fn response_capacity(&self) -> usize;
    /// Queue a LED operation, returning false without mutation when full.
    fn enqueue_led(&mut self, action: LedAction) -> bool;
    /// Apply both validated thresholds.
    fn set_thresholds(&mut self, thrust: i16, impact: i16);
    /// Queue an operation owned by the async firmware runtime.
    fn enqueue_runtime(&mut self, transaction_id: u16, action: RuntimeAction) -> bool;
    /// Select telemetry decimation.
    fn set_telemetry_rate(&mut self, rate: TelemetryRate);
    /// Reset display orientation to the current estimate.
    fn reset_orientation(&mut self);
    /// Snapshot applied runtime state for a GetStatus response.
    fn status(&self, transaction_id: u16) -> ApiEvent;
    /// Publish an immediate response to the current connection.
    fn respond(&mut self, event: ApiEvent);
}

/// Dispatch could not start because replies would have been lost.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DispatchError {
    /// Fewer than two response slots remain; no command effect was performed.
    ResponseQueueFull,
}

/// Parse and execute a command using production queue/completion semantics.
///
/// LED acknowledgements mean queue acceptance, not completion. Clear requests
/// produce no immediate success response: storage must reply after erasure.
/// Queue rejection uses the existing wire `QueueOrStorageError` code.
pub fn dispatch(raw: &[u8], target: &mut impl CommandTarget) -> Result<(), DispatchError> {
    if target.response_capacity() < 2 {
        return Err(DispatchError::ResponseQueueFull);
    }
    let (transaction_id, command) = match ApiCommand::parse(raw) {
        Ok(parsed) => parsed,
        Err(error) => {
            target.respond(ApiEvent::CommandAck {
                transaction_id: error.transaction_id,
                ref_opcode: error.opcode,
                status: error.status,
            });
            return Ok(());
        }
    };
    let opcode = command.opcode();
    let accepted = match command {
        ApiCommand::SetLedMode {
            mode,
            color,
            duration_ms,
        } => target.enqueue_led(LedAction::SetMode {
            mode,
            color,
            duration_ms,
        }),
        ApiCommand::SetBrightness { brightness } => {
            target.enqueue_led(LedAction::SetBrightness(brightness))
        }
        ApiCommand::TriggerAnimation {
            animation,
            duration_ms,
        } => target.enqueue_led(LedAction::Trigger {
            animation,
            duration_ms,
        }),
        ApiCommand::SetThresholds {
            thrust_threshold,
            impact_threshold,
        } => {
            target.set_thresholds(thrust_threshold, impact_threshold);
            true
        }
        ApiCommand::GetStatus => {
            target.respond(ApiEvent::CommandAck {
                transaction_id,
                ref_opcode: opcode,
                status: ApiStatus::Ok,
            });
            target.respond(target.status(transaction_id));
            return Ok(());
        }
        ApiCommand::ClearBondedDevices => {
            if target.enqueue_runtime(transaction_id, RuntimeAction::ClearBondedDevices) {
                return Ok(());
            }
            false
        }
        ApiCommand::RegisterApplication => {
            if target.enqueue_runtime(transaction_id, RuntimeAction::RegisterApplication) {
                return Ok(());
            }
            false
        }
        ApiCommand::ForgetApplication => {
            if target.enqueue_runtime(transaction_id, RuntimeAction::ForgetApplication) {
                return Ok(());
            }
            false
        }
        ApiCommand::SaveProfile => {
            if target.enqueue_runtime(transaction_id, RuntimeAction::SaveProfile) {
                return Ok(());
            }
            false
        }
        ApiCommand::ResetOrientation => {
            target.reset_orientation();
            true
        }
        ApiCommand::CalibrateImu { mode } => {
            if target.enqueue_runtime(transaction_id, RuntimeAction::CalibrateImu { mode }) {
                return Ok(());
            }
            false
        }
        ApiCommand::SetTelemetryRate { rate } => {
            target.set_telemetry_rate(rate);
            true
        }
        ApiCommand::RestoreDefaults => {
            if target.enqueue_runtime(transaction_id, RuntimeAction::RestoreDefaults) {
                return Ok(());
            }
            false
        }
    };
    target.respond(ApiEvent::CommandAck {
        transaction_id,
        ref_opcode: opcode,
        status: if accepted {
            ApiStatus::Ok
        } else {
            ApiStatus::QueueOrStorageError
        },
    });
    Ok(())
}

/// Operation that must run in the asynchronous firmware runtime.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RuntimeAction {
    /// Erase the BLE registration record.
    ClearBondedDevices,
    /// Persist onboarding completion.
    RegisterApplication,
    /// Clear onboarding and profile data.
    ForgetApplication,
    /// Persist current settings.
    SaveProfile,
    /// Capture stationary gyro bias.
    CalibrateImu {
        /// Reserved calibration mode, currently zero.
        mode: u8,
    },
    /// Restore persisted runtime defaults.
    RestoreDefaults,
}

impl RuntimeAction {
    /// Return the stable opcode associated with this deferred action.
    pub const fn opcode(self) -> u8 {
        match self {
            Self::ClearBondedDevices => crate::api::OP_CLEAR_BONDED_DEVICES,
            Self::RegisterApplication => crate::api::OP_REGISTER_APPLICATION,
            Self::ForgetApplication => crate::api::OP_FORGET_APPLICATION,
            Self::SaveProfile => crate::api::OP_SAVE_PROFILE,
            Self::CalibrateImu { .. } => crate::api::OP_CALIBRATE_IMU,
            Self::RestoreDefaults => crate::api::OP_RESTORE_DEFAULTS,
        }
    }
}

/// LED operation decoded from a command or generated from a motion gesture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LedAction {
    /// Apply manual/automatic mode and its requested color/duration.
    SetMode {
        /// New engine control mode.
        mode: LedControlMode,
        /// Solid color used in manual mode.
        color: RgbColor,
        /// Transient duration in milliseconds; zero selects the engine default.
        duration_ms: u16,
    },
    /// Start an animation immediately.
    Trigger {
        /// Animation to start.
        animation: LedAnimation,
        /// Transient duration in milliseconds; zero selects the animation default.
        duration_ms: u16,
    },
    /// Change master brightness.
    SetBrightness(u8),
    /// Trigger a gesture animation subject to the engine's manual-mode suppression.
    MotionGesture(LedAnimation),
}

impl LedAction {
    /// Apply the action to the production animation engine.
    pub fn apply(self, engine: &mut LedEngine) {
        match self {
            Self::SetMode {
                mode,
                color,
                duration_ms,
            } => {
                engine.set_control_mode(mode);
                match mode {
                    LedControlMode::ManualOverride => engine
                        .start_animation(LedAnimation::SolidColor(color), duration(duration_ms)),
                    LedControlMode::AutoMotion => {
                        engine.start_animation(LedAnimation::IdleBreathing, None)
                    }
                }
            }
            Self::Trigger {
                animation,
                duration_ms,
            } => engine.start_animation(animation, duration(duration_ms)),
            Self::SetBrightness(brightness) => engine.set_brightness(brightness),
            Self::MotionGesture(animation) => engine.trigger_motion(animation),
        }
    }
}

/// Convert an API command into the corresponding LED action, if any.
pub const fn led_action(command: &ApiCommand) -> Option<LedAction> {
    match *command {
        ApiCommand::SetLedMode {
            mode,
            color,
            duration_ms,
        } => Some(LedAction::SetMode {
            mode,
            color,
            duration_ms,
        }),
        ApiCommand::SetBrightness { brightness } => Some(LedAction::SetBrightness(brightness)),
        ApiCommand::TriggerAnimation {
            animation,
            duration_ms,
        } => Some(LedAction::Trigger {
            animation,
            duration_ms,
        }),
        ApiCommand::SetThresholds { .. }
        | ApiCommand::GetStatus
        | ApiCommand::ClearBondedDevices
        | ApiCommand::RegisterApplication
        | ApiCommand::ForgetApplication
        | ApiCommand::SaveProfile
        | ApiCommand::ResetOrientation
        | ApiCommand::CalibrateImu { .. }
        | ApiCommand::SetTelemetryRate { .. }
        | ApiCommand::RestoreDefaults => None,
    }
}

const fn duration(duration_ms: u16) -> Option<u32> {
    if duration_ms == 0 {
        None
    } else {
        Some(duration_ms as u32)
    }
}
