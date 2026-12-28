//! Root Leptos application and live sword dashboard.

use std::{cell::RefCell, rc::Rc};

use heman_sword_sensor::{
    api::ApiEvent,
    companion_api::Capabilities,
    led::{LedAnimation, RgbColor},
};
use leptos::{prelude::*, task::spawn_local};

use crate::{
    audio::{
        browser::{play, unlock},
        policy::{SequenceDeduper, SoundEffect, effect_for_animation},
    },
    ble::{
        BrowserCapabilities,
        browser::{BrowserConnection, disconnect, write_command},
        protocol::{ApiCommand, SwordNotification},
    },
    features::diagnostics::{event_label, firmware_version, protocol_version},
    state::ConnectionState,
    storage::profile::{LocalProfile, save as save_profile},
};

/// Render the static companion application's root view.
#[component]
pub fn App() -> impl IntoView {
    let capabilities = BrowserCapabilities::detect();
    let profile = crate::storage::profile::load()
        .ok()
        .flatten()
        .unwrap_or_default();
    let connection = RwSignal::new(ConnectionState::Disconnected);
    let device_name = RwSignal::new("No sword selected".to_owned());
    let firmware = RwSignal::new("No protocol information".to_owned());
    let telemetry = RwSignal::new("Waiting for sensor data".to_owned());
    let orientation = RwSignal::new([1.0_f32, 0.0, 0.0, 0.0]);
    let last_event = RwSignal::new("No command/event received".to_owned());
    let last_error = RwSignal::new(String::new());
    let brightness = RwSignal::new(profile.brightness);
    let thrust_threshold = RwSignal::new(profile.thrust_threshold);
    let impact_threshold = RwSignal::new(profile.impact_threshold);
    let sound_unlocked = RwSignal::new(false);
    let deduper = Rc::new(RefCell::new(SequenceDeduper::default()));

    let choose_device = move |_| {
        connection.set(ConnectionState::ChoosingDevice);
        last_error.set(String::new());
        let connection_deduper = deduper.clone();
        spawn_local(async move {
            connection.set(ConnectionState::Connecting);
            let result = BrowserConnection::connect(move |notification| match notification {
                SwordNotification::Sensor(values) => {
                    telemetry.set(format!(
                        "A {} / {} / {} · G {} / {} / {}",
                        values[0], values[1], values[2], values[3], values[4], values[5]
                    ));
                }
                SwordNotification::Orientation(values) => orientation.set(values),
                SwordNotification::PairingStatus(status) => {
                    last_event.set(format!("Registration state {status}"));
                }
                SwordNotification::Disconnected => {
                    connection.set(ConnectionState::Disconnected);
                    last_error.set("The sword disconnected".into());
                }
                SwordNotification::Error(error) => last_error.set(error),
                SwordNotification::Event(event) => {
                    let mut deduper = connection_deduper.borrow_mut();
                    match event {
                        ApiEvent::GestureEvent {
                            animation_id,
                            sequence,
                            ..
                        } if deduper.accept(sequence) => {
                            if let Some(effect) = effect_for_animation(animation_id) {
                                play(effect);
                            }
                        }
                        ApiEvent::CalibrationStatus {
                            state: 2, result, ..
                        } => play(
                            if result
                                == heman_sword_sensor::companion_api::CalibrationResult::Success
                            {
                                SoundEffect::CalibrationSuccess
                            } else {
                                SoundEffect::CalibrationFailure
                            },
                        ),
                        _ => {}
                    }
                    drop(deduper);
                    last_event.set(event_label(event));
                }
            })
            .await;
            match result {
                Ok(device) => {
                    device_name.set(device.name);
                    let required = Capabilities::CONTROL
                        | Capabilities::DEVICE_INFO
                        | Capabilities::CALIBRATION
                        | Capabilities::PERSISTED_PROFILE
                        | Capabilities::GESTURE_SEQUENCE
                        | Capabilities::ORIENTATION_RESET;
                    if let Some(info) = device.info {
                        firmware.set(format!(
                            "Firmware {} · protocol {}",
                            firmware_version(info),
                            protocol_version(info)
                        ));
                        if info.protocol_major != 1
                            || info.protocol_minor != 0
                            || !info.capabilities.contains(required)
                        {
                            connection.set(ConnectionState::Degraded);
                            last_error.set(
                                "The selected sword does not expose the complete v1.0 capabilities"
                                    .into(),
                            );
                            return;
                        }
                        connection.set(ConnectionState::Ready);
                        play(SoundEffect::Connect);
                        if let Err(error) = write_command(ApiCommand::GetStatus).await {
                            last_error.set(error.to_string());
                        }
                    } else {
                        connection.set(ConnectionState::Degraded);
                        last_error.set("The selected sword has no v1.0 device information".into());
                    }
                }
                Err(error) => {
                    connection.set(ConnectionState::Disconnected);
                    last_error.set(error.to_string());
                }
            }
        });
    };

    view! {
        <main>
            <header class="hero">
                <p class="eyebrow">"Rust firmware · Leptos · WebAssembly"</p>
                <h1>"He-Man Sword Companion"</h1>
                <p>
                    "Connect directly to the sword over Bluetooth to control the blade,
                    inspect motion, calibrate the IMU, and tune gestures."
                </p>
            </header>

            <Show when=move || !capabilities.bluetooth || !capabilities.secure_origin>
                <aside class="warning" role="alert">
                    <strong>"Browser requirements"</strong>
                    <p>{capabilities.bluetooth_message()}</p>
                    <p>{capabilities.secure_origin_message()}</p>
                </aside>
            </Show>

            <section class="status-grid" aria-label="Companion status">
                <article class="status-card">
                    <h2>"Connection"</h2>
                    <p>{move || connection.get().description().to_owned()}</p>
                    <button
                        class="action"
                        disabled=move || !capabilities.bluetooth || !capabilities.secure_origin
                            || connection.get() == ConnectionState::Connecting
                        on:click=choose_device
                    >
                        "Choose sword"
                    </button>
                    <button
                        class="secondary"
                        disabled=move || matches!(
                            connection.get(),
                            ConnectionState::Disconnected
                                | ConnectionState::ChoosingDevice
                                | ConnectionState::Connecting
                        )
                        on:click=move |_| {
                            if let Err(error) = disconnect() {
                                last_error.set(error.to_string());
                            } else {
                                connection.set(ConnectionState::Disconnected);
                                device_name.set("No sword selected".to_owned());
                            }
                        }
                    >
                        "Disconnect"
                    </button>
                </article>
                <article class="status-card">
                    <h2>{move || device_name.get()}</h2>
                    <p>{move || firmware.get()}</p>
                    <p class="muted">"Open BLE registration is a convenience, not authentication."</p>
                </article>
                <article class="status-card telemetry-card">
                    <h2>"Motion"</h2>
                    <p>{move || telemetry.get()}</p>
                    <p>
                        "Quaternion "
                        {move || {
                            let q = orientation.get();
                            format!("{:.2}, {:.2}, {:.2}, {:.2}", q[0], q[1], q[2], q[3])
                        }}
                    </p>
                </article>
            </section>

            <section class="control-panel" aria-labelledby="sound-controls">
                <div>
                    <p class="eyebrow">"Generated audio"</p>
                    <h2 id="sound-controls">"Original sword sound effects"</h2>
                    <p class="muted">
                        "Web Audio synthesizes these effects locally after an explicit unlock;
                        no recordings or external audio service are used."
                    </p>
                </div>
                <button
                    class="action"
                    on:click=move |_| match unlock() {
                        Ok(()) => {
                            sound_unlocked.set(true);
                            last_error.set(String::new());
                        }
                        Err(error) => last_error.set(error.to_string()),
                    }
                >
                    {move || if sound_unlocked.get() { "Sound enabled" } else { "Enable sound" }}
                </button>
            </section>

            <section class="control-panel" aria-labelledby="blade-controls">
                <div>
                    <p class="eyebrow">"Blade"</p>
                    <h2 id="blade-controls">"Live controls"</h2>
                </div>
                <label class="range-control">
                    <span>"Brightness"</span>
                    <input
                        type="range"
                        min="0"
                        max="255"
                        value=move || brightness.get()
                        disabled=move || connection.get() != ConnectionState::Ready
                        on:input=move |event| {
                            let value = event_target_value(&event).parse::<u8>().unwrap_or(255);
                            brightness.set(value);
                        }
                        on:change=move |_| {
                            let value = brightness.get();
                            spawn_local(async move {
                                if let Err(error) =
                                    write_command(ApiCommand::SetBrightness { brightness: value }).await
                                {
                                    last_error.set(error.to_string());
                                }
                            });
                        }
                    />
                    <strong>{move || brightness.get()}</strong>
                </label>
                <div class="button-row">
                    <button
                        disabled=move || connection.get() != ConnectionState::Ready
                        on:click=move |_| {
                            spawn_command(ApiCommand::TriggerAnimation {
                                animation: LedAnimation::UpwardThrust,
                                duration_ms: 0,
                            }, last_error);
                        }
                    >
                        "Test thrust"
                    </button>
                    <button
                        disabled=move || connection.get() != ConnectionState::Ready
                        on:click=move |_| {
                            spawn_command(ApiCommand::TriggerAnimation {
                                animation: LedAnimation::DownwardSlash,
                                duration_ms: 0,
                            }, last_error);
                        }
                    >
                        "Test slash"
                    </button>
                    <button
                        disabled=move || connection.get() != ConnectionState::Ready
                        on:click=move |_| {
                            spawn_command(ApiCommand::TriggerAnimation {
                                animation: LedAnimation::ImpactHit,
                                duration_ms: 0,
                            }, last_error);
                        }
                    >
                        "Test impact"
                    </button>
                    <button
                        disabled=move || connection.get() != ConnectionState::Ready
                        on:click=move |_| {
                            spawn_command(ApiCommand::SetLedMode {
                                mode: heman_sword_sensor::led::LedControlMode::ManualOverride,
                                color: RgbColor::GRAYSKULL_BLUE,
                                duration_ms: 0,
                            }, last_error);
                        }
                    >
                        "Power blue"
                    </button>
                </div>
                <p class="event-line">{move || last_event.get()}</p>
            </section>

            <section class="control-panel" aria-labelledby="gesture-tuning">
                <div>
                    <p class="eyebrow">"Motion"</p>
                    <h2 id="gesture-tuning">"Gesture thresholds"</h2>
                    <p class="muted">"Values use the firmware's current raw-count units."</p>
                </div>
                <label class="range-control">
                    <span>"Thrust"</span>
                    <input
                        type="number"
                        min="1"
                        max="32767"
                        value=move || thrust_threshold.get()
                        on:input=move |event| {
                            thrust_threshold.set(event_target_value(&event).parse().unwrap_or(50));
                        }
                    />
                    <strong>{move || thrust_threshold.get()}</strong>
                </label>
                <label class="range-control">
                    <span>"Impact"</span>
                    <input
                        type="number"
                        min="2"
                        max="32767"
                        value=move || impact_threshold.get()
                        on:input=move |event| {
                            impact_threshold.set(event_target_value(&event).parse().unwrap_or(300));
                        }
                    />
                    <strong>{move || impact_threshold.get()}</strong>
                </label>
                <div class="button-row">
                    <button
                        disabled=move || connection.get() != ConnectionState::Ready
                            || thrust_threshold.get() <= 0
                            || impact_threshold.get() <= thrust_threshold.get()
                        on:click=move |_| {
                            spawn_command(ApiCommand::SetThresholds {
                                thrust_threshold: thrust_threshold.get(),
                                impact_threshold: impact_threshold.get(),
                            }, last_error);
                        }
                    >
                        "Apply thresholds"
                    </button>
                    <button on:click=move |_| {
                        let profile = LocalProfile {
                            brightness: brightness.get(),
                            thrust_threshold: thrust_threshold.get(),
                            impact_threshold: impact_threshold.get(),
                            sound_enabled: sound_unlocked.get(),
                            ..LocalProfile::default()
                        };
                        match save_profile(&profile) {
                            Ok(()) => last_error.set(String::new()),
                            Err(error) => last_error.set(format!("Profile save failed: {error:?}")),
                        }
                    }>
                        "Save local profile"
                    </button>
                </div>
            </section>

            <section class="control-panel" aria-labelledby="firmware-tools">
                <div>
                    <p class="eyebrow">"Firmware"</p>
                    <h2 id="firmware-tools">"Calibration and persisted profile"</h2>
                    <p class="muted">
                        "Keep the sword stationary during calibration. Firmware-profile commands
                        update the flash-resident settings, not only browser storage."
                    </p>
                </div>
                <div class="button-row">
                    <button
                        disabled=move || connection.get() != ConnectionState::Ready
                        on:click=move |_| spawn_command(
                            ApiCommand::CalibrateImu { mode: 0 },
                            last_error,
                        )
                    >
                        "Calibrate IMU"
                    </button>
                    <button
                        disabled=move || connection.get() != ConnectionState::Ready
                        on:click=move |_| spawn_command(ApiCommand::ResetOrientation, last_error)
                    >
                        "Reset orientation"
                    </button>
                    <button
                        disabled=move || connection.get() != ConnectionState::Ready
                        on:click=move |_| spawn_command(ApiCommand::SaveProfile, last_error)
                    >
                        "Save firmware profile"
                    </button>
                    <button
                        disabled=move || connection.get() != ConnectionState::Ready
                        on:click=move |_| spawn_command(
                            ApiCommand::SetTelemetryRate {
                                rate: heman_sword_sensor::companion_api::TelemetryRate::TenHz,
                            },
                            last_error,
                        )
                    >
                        "Telemetry 10 Hz"
                    </button>
                    <button
                        disabled=move || connection.get() != ConnectionState::Ready
                        on:click=move |_| spawn_command(
                            ApiCommand::SetTelemetryRate {
                                rate: heman_sword_sensor::companion_api::TelemetryRate::TwentyHz,
                            },
                            last_error,
                        )
                    >
                        "Telemetry 20 Hz"
                    </button>
                    <button
                        disabled=move || connection.get() != ConnectionState::Ready
                        on:click=move |_| spawn_command(ApiCommand::RestoreDefaults, last_error)
                    >
                        "Restore defaults"
                    </button>
                    <button
                        disabled=move || connection.get() != ConnectionState::Ready
                        on:click=move |_| spawn_command(ApiCommand::RegisterApplication, last_error)
                    >
                        "Register app"
                    </button>
                    <button
                        disabled=move || connection.get() != ConnectionState::Ready
                        on:click=move |_| spawn_command(ApiCommand::ForgetApplication, last_error)
                    >
                        "Forget app"
                    </button>
                </div>
            </section>

            <Show when=move || !last_error.get().is_empty()>
                <aside class="warning error" role="alert">
                    <strong>"Last error"</strong>
                    <p>{move || last_error.get()}</p>
                </aside>
            </Show>
        </main>
    }
}

fn spawn_command(command: ApiCommand, error: RwSignal<String>) {
    spawn_local(async move {
        if let Err(failure) = write_command(command).await {
            error.set(failure.to_string());
        }
    });
}
