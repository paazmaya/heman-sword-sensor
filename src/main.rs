//! He-Man Sword Sensor – embedded entry point.
//!
//! Hardware: Seeed XIAO nRF52840 Sense
//! - IMU: LSM6DS3TR on TWIM0 (SDA P0.07, SCL P0.27), power P1.08
//! - NFC:  nRF52840 built-in NFCT peripheral (NFC Type 2 Tag)
//! - BLE:  nRF52840 Bluetooth 5.0 via nrf-softdevice S140
//!
//! # Boot sequence
//! 1. Heap + Embassy init
//! 2. I2C + IMU init
//! 3. Softdevice enable + spawn softdevice task
//! 4. Load the stored BLE central or wait for an NFC pairing request
//! 5. Spawn BLE advertising + sensor streaming tasks
//! 6. Main loop samples the IMU independently of the storage task

#![no_std]
#![no_main]

mod firmware;

use firmware::{
    ble::{
        ble_task, emit_event, softdevice_task, update_device_info_characteristic,
        update_pairing_characteristic, Server, StorageCommand, SERVER, STORAGE_CHANNEL,
    },
    board::{init_i2c, init_imu, read_sensor_data},
    flash::{flash_read_bonded_device_full, flash_read_profile, storage_task},
    led::led_task,
    nfc::{nfc_monitor_task, LOCAL_NFC_ID},
};

use core::mem;
use core::sync::atomic::{AtomicBool, AtomicI16, AtomicU16, AtomicU32, AtomicU8, Ordering};

use defmt::{info, unwrap, warn};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_nrf::interrupt::InterruptExt;
use embassy_nrf::{
    bind_interrupts,
    config::Config as NrfConfig,
    nfct::{Config as NfcConfig, NfcId, NfcT, SddPat, SelResProtocol},
    peripherals, twim,
};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Ticker, Timer};
use linked_list_allocator::LockedHeap;
use nrf_softdevice::{raw, Flash as SdFlash, Softdevice};
use panic_probe as _;

// Lib re-exports
use heman_sword_sensor::{
    api::{ApiEvent, TLV_PACKET_SIZE},
    calibration::StationaryCalibration,
    companion_api::CalibrationResult,
    control::LedAction as LedCommand,
    fusion::{MadgwickAhrs, Quaternion},
    led::{LedAnimation, LedControlMode, RgbColor},
    motion::{GestureDetector, LINEAR_IMPACT_THRESHOLD, LINEAR_THRUST_THRESHOLD},
    pairing::is_valid_ble_mac,
    profile::{FirmwareProfile, ProfileRevisions},
    validate_sensor_data, SensorData, SENSOR_SAMPLING_INTERVAL_MS,
};

// ============================================================================
// INTERRUPT BINDINGS
// ============================================================================

bind_interrupts!(struct Irqs {
    TWISPI0 => twim::InterruptHandler<peripherals::TWISPI0>;
    NFCT => embassy_nrf::nfct::InterruptHandler;
});

// ============================================================================
// GLOBAL ALLOCATOR (4 KB heap)
// ============================================================================

#[global_allocator]
static ALLOCATOR: LockedHeap = LockedHeap::empty();

fn init_heap() {
    const HEAP_SIZE: usize = 4096;
    static mut HEAP: [u8; HEAP_SIZE] = [0; HEAP_SIZE];
    // Called once at boot, before any task can allocate; HEAP lives forever.
    unsafe {
        ALLOCATOR
            .lock()
            .init(core::ptr::addr_of_mut!(HEAP) as *mut u8, HEAP_SIZE);
    }
}

// Inter-task channel: sensor producer → BLE streaming consumer
static SENSOR_CHANNEL: Signal<CriticalSectionRawMutex, SensorData> = Signal::new();

// Inter-task channel: Madgwick AHRS quaternion Q14 bytes (8 bytes) → BLE streaming consumer
static ORIENTATION_CHANNEL: Signal<CriticalSectionRawMutex, [u8; 8]> = Signal::new();

// Inter-task channel: TLV events/responses → BLE streaming consumer
static EVENT_CHANNEL: Channel<CriticalSectionRawMutex, (u32, [u8; TLV_PACKET_SIZE]), 8> =
    Channel::new();
static GESTURE_CHANNEL: Signal<CriticalSectionRawMutex, [u8; TLV_PACKET_SIZE]> = Signal::new();
static CONNECTION_EPOCH: AtomicU32 = AtomicU32::new(0);

// Inter-task channel: sensor loop & BLE GATT commands → 50 Hz WS2812B `led_task`
static LED_CMD_CHANNEL: Channel<CriticalSectionRawMutex, LedCommand, 8> = Channel::new();

// Shared runtime state for `DeviceStatus` reporting and configurable gesture thresholds
static ACTIVE_THRUST_THRESHOLD: AtomicI16 = AtomicI16::new(LINEAR_THRUST_THRESHOLD);
static ACTIVE_IMPACT_THRESHOLD: AtomicI16 = AtomicI16::new(LINEAR_IMPACT_THRESHOLD);
static ACTIVE_LED_MODE: AtomicU8 = AtomicU8::new(0); // 0 = AutoMotion, 1 = ManualOverride
static ACTIVE_LED_ANIMATION: AtomicU8 = AtomicU8::new(1); // 1 = IdleBreathing
static ACTIVE_LED_BRIGHTNESS: AtomicU8 = AtomicU8::new(255);
static ACTIVE_TELEMETRY_RATE: AtomicU8 = AtomicU8::new(1);
static RESET_ORIENTATION_REQUESTED: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);
static ACTIVE_LED_COLOR_R: AtomicU8 = AtomicU8::new(80);
static ACTIVE_LED_COLOR_G: AtomicU8 = AtomicU8::new(180);
static ACTIVE_LED_COLOR_B: AtomicU8 = AtomicU8::new(255);
static APPLICATION_REGISTERED: AtomicBool = AtomicBool::new(false);
static CALIBRATION_VALID: AtomicBool = AtomicBool::new(false);
static ORIENTATION_VALID: AtomicBool = AtomicBool::new(false);
static PROFILE_REVISIONS: ProfileRevisions = ProfileRevisions::new();
static RESET_REASON: AtomicU8 = AtomicU8::new(255);
static DESIRED_LED_MODE: AtomicU8 = AtomicU8::new(0);
static DESIRED_LED_ANIMATION: AtomicU8 = AtomicU8::new(1);
static DESIRED_LED_BRIGHTNESS: AtomicU8 = AtomicU8::new(255);
static DESIRED_LED_COLOR_R: AtomicU8 = AtomicU8::new(80);
static DESIRED_LED_COLOR_G: AtomicU8 = AtomicU8::new(180);
static DESIRED_LED_COLOR_B: AtomicU8 = AtomicU8::new(255);
static GYRO_BIAS_X: AtomicI16 = AtomicI16::new(0);
static GYRO_BIAS_Y: AtomicI16 = AtomicI16::new(0);
static GYRO_BIAS_Z: AtomicI16 = AtomicI16::new(0);
static REFERENCE_ORIENTATION_W: AtomicI16 = AtomicI16::new(16384);
static REFERENCE_ORIENTATION_X: AtomicI16 = AtomicI16::new(0);
static REFERENCE_ORIENTATION_Y: AtomicI16 = AtomicI16::new(0);
static REFERENCE_ORIENTATION_Z: AtomicI16 = AtomicI16::new(0);
static CALIBRATION_REQUEST: Channel<CriticalSectionRawMutex, (u32, u16), 1> = Channel::new();
static GESTURE_SEQUENCE: AtomicU16 = AtomicU16::new(0);

fn mark_profile_changed() {
    PROFILE_REVISIONS.changed();
}

/// Enqueue a sword blade LED animation on [`LED_CMD_CHANNEL`].
fn trigger_led_animation(anim: LedAnimation) {
    if LED_CMD_CHANNEL
        .try_send(LedCommand::MotionGesture(anim))
        .is_err()
    {
        warn!("LED command queue full; motion frame dropped");
    }
}

/// Apply a validated profile to the live firmware state.
pub(crate) fn apply_runtime_profile(profile: FirmwareProfile) -> bool {
    if LED_CMD_CHANNEL.free_capacity() < 3 {
        warn!("LED queue full while applying runtime profile");
        return false;
    }
    APPLICATION_REGISTERED.store(profile.registered, Ordering::Relaxed);
    ACTIVE_LED_MODE.store(profile.led_mode, Ordering::Relaxed);
    ACTIVE_LED_BRIGHTNESS.store(profile.brightness, Ordering::Relaxed);
    ACTIVE_LED_ANIMATION.store(profile.animation, Ordering::Relaxed);
    ACTIVE_LED_COLOR_R.store(profile.color[0], Ordering::Relaxed);
    ACTIVE_LED_COLOR_G.store(profile.color[1], Ordering::Relaxed);
    ACTIVE_LED_COLOR_B.store(profile.color[2], Ordering::Relaxed);
    DESIRED_LED_MODE.store(profile.led_mode, Ordering::Relaxed);
    DESIRED_LED_ANIMATION.store(profile.animation, Ordering::Relaxed);
    DESIRED_LED_BRIGHTNESS.store(profile.brightness, Ordering::Relaxed);
    DESIRED_LED_COLOR_R.store(profile.color[0], Ordering::Relaxed);
    DESIRED_LED_COLOR_G.store(profile.color[1], Ordering::Relaxed);
    DESIRED_LED_COLOR_B.store(profile.color[2], Ordering::Relaxed);
    ACTIVE_TELEMETRY_RATE.store(profile.telemetry_rate, Ordering::Relaxed);
    ACTIVE_THRUST_THRESHOLD.store(profile.thrust_threshold, Ordering::Relaxed);
    ACTIVE_IMPACT_THRESHOLD.store(profile.impact_threshold, Ordering::Relaxed);
    CALIBRATION_VALID.store(profile.calibration_valid, Ordering::Relaxed);
    GYRO_BIAS_X.store(profile.gyro_bias[0], Ordering::Relaxed);
    GYRO_BIAS_Y.store(profile.gyro_bias[1], Ordering::Relaxed);
    GYRO_BIAS_Z.store(profile.gyro_bias[2], Ordering::Relaxed);
    ORIENTATION_VALID.store(profile.orientation_valid, Ordering::Relaxed);
    REFERENCE_ORIENTATION_W.store(profile.reference_orientation[0], Ordering::Relaxed);
    REFERENCE_ORIENTATION_X.store(profile.reference_orientation[1], Ordering::Relaxed);
    REFERENCE_ORIENTATION_Y.store(profile.reference_orientation[2], Ordering::Relaxed);
    REFERENCE_ORIENTATION_Z.store(profile.reference_orientation[3], Ordering::Relaxed);

    let mode = if profile.led_mode == 0 {
        LedControlMode::AutoMotion
    } else {
        LedControlMode::ManualOverride
    };
    let mut accepted = LED_CMD_CHANNEL
        .try_send(LedCommand::SetMode {
            mode,
            color: RgbColor::new(profile.color[0], profile.color[1], profile.color[2]),
            duration_ms: 0,
        })
        .is_ok();
    let animation = LedAnimation::from_id(
        profile.animation,
        RgbColor::new(profile.color[0], profile.color[1], profile.color[2]),
    );
    if let Some(animation) = animation {
        accepted &= LED_CMD_CHANNEL
            .try_send(LedCommand::Trigger {
                animation,
                duration_ms: 0,
            })
            .is_ok();
    }
    accepted &= LED_CMD_CHANNEL
        .try_send(LedCommand::SetBrightness(profile.brightness))
        .is_ok();
    if !accepted {
        warn!("LED queue full while applying runtime profile");
    }
    accepted
}

struct CalibrationSession {
    capture: StationaryCalibration,
    transaction_id: u16,
    epoch: u32,
    started_at: Instant,
}

fn capture_reset_reason() {
    const RESETREAS: *mut u32 = 0x4000_0400 as *mut u32;
    // The register is retained across resets until software clears it.
    unsafe {
        let reason = RESETREAS.read_volatile();
        RESETREAS.write_volatile(reason);
        RESET_REASON.store(
            if reason == 0 { 255 } else { reason as u8 },
            Ordering::Relaxed,
        );
    }
}

// ============================================================================
// MAIN
// ============================================================================

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    init_heap();
    capture_reset_reason();
    defmt::println!("reset_reason,{}", RESET_REASON.load(Ordering::Relaxed));

    info!("═══════════════════════════════════════════");
    info!("He-Man Sword Sensor – nRF52840 + embassy");
    info!("═══════════════════════════════════════════");

    // --- Embassy-nrf init (must happen before Softdevice::enable) ---
    let mut nrf_config = NrfConfig::default();
    // Softdevice requires these interrupt priorities to be lower than P0
    nrf_config.gpiote_interrupt_priority = embassy_nrf::interrupt::Priority::P2;
    nrf_config.time_interrupt_priority = embassy_nrf::interrupt::Priority::P2;
    let p = embassy_nrf::init(nrf_config);
    embassy_nrf::interrupt::TWISPI0.set_priority(embassy_nrf::interrupt::Priority::P2);
    embassy_nrf::interrupt::NFCT.set_priority(embassy_nrf::interrupt::Priority::P2);

    let mut watchdog_config = embassy_nrf::wdt::Config::default();
    watchdog_config.timeout_ticks = 32768 * 5;
    watchdog_config.action_during_sleep = embassy_nrf::wdt::SleepConfig::Run;
    watchdog_config.action_during_debug_halt = embassy_nrf::wdt::HaltConfig::Run;
    let Ok((_watchdog, [mut runtime_watchdog, led_watchdog])) =
        embassy_nrf::wdt::Watchdog::try_new(p.WDT, watchdog_config)
    else {
        defmt::panic!("Watchdog configuration failed");
    };
    spawner.spawn(unwrap!(led_task(p.PWM0, p.P0_02, led_watchdog)));
    if let Some(profile) = flash_read_profile() {
        apply_runtime_profile(profile);
        info!("Loaded persisted runtime profile");
    }

    // --- I2C + IMU ---
    let _imu_power = embassy_nrf::gpio::Output::new(
        p.P1_08,
        embassy_nrf::gpio::Level::High,
        embassy_nrf::gpio::OutputDrive::Standard,
    );
    Timer::after_millis(20).await;
    let i2c = init_i2c(p.TWISPI0, p.P0_07, p.P0_27);
    let mut imu = init_imu(i2c);

    let nfct_config = NfcConfig {
        nfcid1: NfcId::SingleSize(LOCAL_NFC_ID),
        sdd_pat: SddPat::Sdd00000,
        plat_conf: 0x00,
        protocol: SelResProtocol::Type2,
    };
    let nfct = NfcT::new(p.NFCT, Irqs, &nfct_config);

    // =========================================================================
    // STEP 1 – SOFTDEVICE ENABLE (enabled early so Flash::take is available)
    // =========================================================================
    let sd_config = nrf_softdevice::Config {
        clock: Some(raw::nrf_clock_lf_cfg_t {
            source: raw::NRF_CLOCK_LF_SRC_RC as u8,
            rc_ctiv: 16,
            rc_temp_ctiv: 2,
            accuracy: raw::NRF_CLOCK_LF_ACCURACY_500_PPM as u8,
        }),
        conn_gap: Some(raw::ble_gap_conn_cfg_t {
            conn_count: 1,
            event_length: 24,
        }),
        conn_gatt: Some(raw::ble_gatt_conn_cfg_t { att_mtu: 64 }),
        gatts_attr_tab_size: Some(raw::ble_gatts_cfg_attr_tab_size_t {
            attr_tab_size: raw::BLE_GATTS_ATTR_TAB_SIZE_DEFAULT,
        }),
        gap_role_count: Some(raw::ble_gap_cfg_role_count_t {
            adv_set_count: raw::BLE_GAP_ADV_SET_COUNT_DEFAULT as u8,
            periph_role_count: 1,
            central_role_count: 0,
            central_sec_count: 0,
            _bitfield_1: raw::ble_gap_cfg_role_count_t::new_bitfield_1(0),
        }),
        gap_device_name: Some(raw::ble_gap_cfg_device_name_t {
            p_value: b"He-Man Sword" as *const u8 as _,
            current_len: 12,
            max_len: 12,
            write_perm: unsafe { mem::zeroed() },
            _bitfield_1: raw::ble_gap_cfg_device_name_t::new_bitfield_1(
                raw::BLE_GATTS_VLOC_STACK as u8,
            ),
        }),
        ..Default::default()
    };

    let sd: &'static mut Softdevice = Softdevice::enable(&sd_config);
    let server: &'static mut Server = SERVER.init(unwrap!(Server::new(sd)));
    update_device_info_characteristic(server);

    // Softdevice event loop must run on its own task before any sd_flash operations
    spawner.spawn(unwrap!(softdevice_task(sd)));
    spawner.spawn(unwrap!(nfc_monitor_task(nfct)));
    spawner.spawn(unwrap!(storage_task(SdFlash::take(sd))));

    // =========================================================================
    // STEP 2 – Start from the stored bond; NFC opens the first pairing window
    // =========================================================================
    update_pairing_characteristic(server);
    let bonded_mac = flash_read_bonded_device_full()
        .map(|(device, _uid)| device.mac)
        .filter(is_valid_ble_mac);
    info!("🔌 Starting registration-aware BLE advertising");

    // =========================================================================
    // STEP 3 – SPAWN BLE TASK
    // =========================================================================
    spawner.spawn(unwrap!(ble_task(sd, server, bonded_mac)));

    // =========================================================================
    // STEP 4 – MAIN LOOP: 20 Hz IMU + Madgwick AHRS
    // =========================================================================
    let mut ahrs = MadgwickAhrs::default();
    let mut gesture_detector = GestureDetector::default();
    let mut ticker = Ticker::every(Duration::from_millis(SENSOR_SAMPLING_INTERVAL_MS));
    let mut previous_sample: Option<Instant> = None;
    let mut calibration: Option<CalibrationSession> = None;
    let mut missed_samples = 0_u32;
    let mut successful_samples = 0_u32;
    let mut worst_gap_us = 0_u64;
    let mut next_report = Instant::now() + Duration::from_secs(10);
    info!("📊 Sensor + Madgwick AHRS loop running at 20 Hz");

    loop {
        runtime_watchdog.pet();
        update_pairing_characteristic(server);
        if let Ok((epoch, transaction_id)) = CALIBRATION_REQUEST.try_receive() {
            if epoch != CONNECTION_EPOCH.load(Ordering::Relaxed) {
                warn!("Discarding calibration request from disconnected client");
            } else if calibration.is_none() {
                calibration = Some(CalibrationSession {
                    capture: StationaryCalibration::new(100, 32),
                    transaction_id,
                    epoch,
                    started_at: Instant::now(),
                });
                emit_event(
                    epoch,
                    ApiEvent::CalibrationStatus {
                        transaction_id,
                        state: 1,
                        result: CalibrationResult::Success,
                    },
                );
            } else {
                emit_event(
                    epoch,
                    ApiEvent::CalibrationStatus {
                        transaction_id,
                        state: 2,
                        result: CalibrationResult::InvalidSensor,
                    },
                );
            }
        }

        // Run one iteration of 20 Hz sensor sampling + AHRS fusion + LED gesture dispatch
        if let Some(mut data) = read_sensor_data(&mut imu).filter(validate_sensor_data) {
            successful_samples = successful_samples.saturating_add(1);
            if let Some(session) = calibration.as_mut() {
                session.capture.push(data.gyro_x, data.gyro_y, data.gyro_z);
            }
            let calibration_complete = calibration.as_ref().is_some_and(|session| {
                session.capture.sample_count() >= session.capture.required_samples()
            });
            if calibration_complete {
                let session = calibration.take().unwrap();
                let result = match session.capture.finish() {
                    Ok(bias) => {
                        GYRO_BIAS_X.store(bias.x, Ordering::Relaxed);
                        GYRO_BIAS_Y.store(bias.y, Ordering::Relaxed);
                        GYRO_BIAS_Z.store(bias.z, Ordering::Relaxed);
                        CALIBRATION_VALID.store(true, Ordering::Relaxed);
                        mark_profile_changed();
                        if STORAGE_CHANNEL
                            .try_send(StorageCommand::PersistCalibration {
                                epoch: session.epoch,
                                transaction_id: session.transaction_id,
                                bias: [bias.x, bias.y, bias.z],
                            })
                            .is_err()
                        {
                            warn!("Storage queue full; calibration not saved");
                            Some(CalibrationResult::StorageError)
                        } else {
                            None
                        }
                    }
                    Err(_) => Some(CalibrationResult::MotionDetected),
                };
                if let Some(result) = result {
                    emit_event(
                        session.epoch,
                        ApiEvent::CalibrationStatus {
                            transaction_id: session.transaction_id,
                            state: 2,
                            result,
                        },
                    );
                }
            }
            let now = Instant::now();
            let gap_us = previous_sample.map_or(SENSOR_SAMPLING_INTERVAL_MS * 1_000, |previous| {
                now.duration_since(previous).as_micros()
            });
            worst_gap_us = worst_gap_us.max(gap_us);
            let gap_detected = gap_us > SENSOR_SAMPLING_INTERVAL_MS * 2_000;
            if gap_detected {
                gesture_detector.reset();
            }
            previous_sample = Some(now);
            #[cfg(feature = "motion-trace")]
            defmt::println!(
                "imu,{},{},{},{},{},{},{}",
                now.as_micros(),
                data.accel_x,
                data.accel_y,
                data.accel_z,
                data.gyro_x,
                data.gyro_y,
                data.gyro_z
            );
            if CALIBRATION_VALID.load(Ordering::Relaxed) {
                data.gyro_x = data
                    .gyro_x
                    .saturating_sub(GYRO_BIAS_X.load(Ordering::Relaxed));
                data.gyro_y = data
                    .gyro_y
                    .saturating_sub(GYRO_BIAS_Y.load(Ordering::Relaxed));
                data.gyro_z = data
                    .gyro_z
                    .saturating_sub(GYRO_BIAS_Z.load(Ordering::Relaxed));
            }
            if let Some(orientation) = gesture_detector.acquire_gravity(&data) {
                ahrs.seed(orientation);
            }
            let trust_acceleration = !gesture_detector.is_ready()
                || GestureDetector::trusts_acceleration(&data, ahrs.quaternion());
            let dt_us = if gap_detected {
                SENSOR_SAMPLING_INTERVAL_MS * 1_000
            } else {
                gap_us
            };
            let quat =
                ahrs.update_with_accel_gate(&data, dt_us as f32 / 1_000_000.0, trust_acceleration);
            if let Some((gesture_anim, peak)) = gesture_detector.update(
                &data,
                quat,
                ACTIVE_THRUST_THRESHOLD.load(Ordering::Relaxed),
                ACTIVE_IMPACT_THRESHOLD.load(Ordering::Relaxed),
            ) {
                trigger_led_animation(gesture_anim);
                let sequence = GESTURE_SEQUENCE.fetch_add(1, Ordering::Relaxed);
                #[cfg(feature = "motion-trace")]
                defmt::println!(
                    "gesture,{},{},{},{}",
                    now.as_micros(),
                    sequence,
                    gesture_anim.id(),
                    peak
                );
                let evt = ApiEvent::GestureEvent {
                    animation_id: gesture_anim.id(),
                    sequence,
                    uptime_ms: Instant::now().as_millis() as u32,
                    peak_accel: peak,
                };
                GESTURE_CHANNEL.signal(evt.encode());
            }

            if RESET_ORIENTATION_REQUESTED.swap(false, Ordering::AcqRel) {
                let bytes = quat.to_q14_bytes();
                let values = [
                    i16::from_le_bytes([bytes[0], bytes[1]]),
                    i16::from_le_bytes([bytes[2], bytes[3]]),
                    i16::from_le_bytes([bytes[4], bytes[5]]),
                    i16::from_le_bytes([bytes[6], bytes[7]]),
                ];
                REFERENCE_ORIENTATION_W.store(values[0], Ordering::Relaxed);
                REFERENCE_ORIENTATION_X.store(values[1], Ordering::Relaxed);
                REFERENCE_ORIENTATION_Y.store(values[2], Ordering::Relaxed);
                REFERENCE_ORIENTATION_Z.store(values[3], Ordering::Relaxed);
                ORIENTATION_VALID.store(true, Ordering::Relaxed);
                mark_profile_changed();
            }
            let display_quat = if ORIENTATION_VALID.load(Ordering::Relaxed) {
                let reference = Quaternion::from_q14_bytes(&[
                    REFERENCE_ORIENTATION_W
                        .load(Ordering::Relaxed)
                        .to_le_bytes()[0],
                    REFERENCE_ORIENTATION_W
                        .load(Ordering::Relaxed)
                        .to_le_bytes()[1],
                    REFERENCE_ORIENTATION_X
                        .load(Ordering::Relaxed)
                        .to_le_bytes()[0],
                    REFERENCE_ORIENTATION_X
                        .load(Ordering::Relaxed)
                        .to_le_bytes()[1],
                    REFERENCE_ORIENTATION_Y
                        .load(Ordering::Relaxed)
                        .to_le_bytes()[0],
                    REFERENCE_ORIENTATION_Y
                        .load(Ordering::Relaxed)
                        .to_le_bytes()[1],
                    REFERENCE_ORIENTATION_Z
                        .load(Ordering::Relaxed)
                        .to_le_bytes()[0],
                    REFERENCE_ORIENTATION_Z
                        .load(Ordering::Relaxed)
                        .to_le_bytes()[1],
                ]);
                reference.conjugate().multiply(quat).normalized()
            } else {
                quat
            };
            ORIENTATION_CHANNEL.signal(display_quat.to_q14_bytes());

            SENSOR_CHANNEL.signal(data);
        } else {
            missed_samples = missed_samples.saturating_add(1);
            gesture_detector.reset();
        }
        if Instant::now() >= next_report {
            defmt::println!(
                "imu_stats,{},{},{}",
                successful_samples,
                missed_samples,
                worst_gap_us
            );
            missed_samples = 0;
            successful_samples = 0;
            worst_gap_us = 0;
            next_report = Instant::now() + Duration::from_secs(10);
        }
        if let Some(session) = &calibration {
            if Instant::now().duration_since(session.started_at).as_secs() >= 8 {
                let session = calibration.take().unwrap();
                emit_event(
                    session.epoch,
                    ApiEvent::CalibrationStatus {
                        transaction_id: session.transaction_id,
                        state: 2,
                        result: CalibrationResult::InvalidSensor,
                    },
                );
            }
        }

        ticker.next().await;
    }
}
