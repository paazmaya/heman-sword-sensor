//! Embedded persistence adapter for registrations and runtime profiles.

use crate::{
    apply_runtime_profile,
    firmware::ble::{emit_event, StorageCommand, STORAGE_CHANNEL, WHITELIST_UPDATE_SIGNAL},
    mark_profile_changed, ACTIVE_IMPACT_THRESHOLD, ACTIVE_TELEMETRY_RATE, ACTIVE_THRUST_THRESHOLD,
    APPLICATION_REGISTERED, CALIBRATION_REQUEST, CALIBRATION_VALID, CONNECTION_EPOCH,
    DESIRED_LED_ANIMATION, DESIRED_LED_BRIGHTNESS, DESIRED_LED_COLOR_B, DESIRED_LED_COLOR_G,
    DESIRED_LED_COLOR_R, DESIRED_LED_MODE, GYRO_BIAS_X, GYRO_BIAS_Y, GYRO_BIAS_Z,
    ORIENTATION_VALID, PROFILE_REVISIONS, REFERENCE_ORIENTATION_W, REFERENCE_ORIENTATION_X,
    REFERENCE_ORIENTATION_Y, REFERENCE_ORIENTATION_Z,
};
use core::sync::atomic::Ordering;
use defmt::{info, warn};
use embedded_storage_async::nor_flash::NorFlash;
use heman_sword_sensor::{
    api::{ApiEvent, ApiStatus},
    companion_api::{CalibrationResult, ProfileResult},
    control::RuntimeAction,
    profile::{
        commit_profile, forget_profile, latest_commit, FirmwareProfile, ProfileFlash,
        ProfileWriteError, PROFILE_FLASH_BACKUP, PROFILE_FLASH_SIZE, PROFILE_FLASH_START,
        PROFILE_RECORD_SIZE, SCHEMA_VERSION,
    },
    set_nfc_pairing_status,
    storage::{
        clear_devices_async, decode_full, store_device_async, AsyncBondedDeviceBackend,
        StorageError, FLASH_BONDED_DEVICE_SIZE, FLASH_BONDED_DEVICE_START, FULL_RECORD_SIZE,
    },
    BondedDevice, NfcPairingStatus,
};
use nrf_softdevice::Flash as SdFlash;

struct SoftdeviceStorage<'a>(&'a mut SdFlash);

impl AsyncBondedDeviceBackend for SoftdeviceStorage<'_> {
    async fn erase_page(&mut self, address: u32) -> Result<(), StorageError> {
        self.0
            .erase(address, address + FLASH_BONDED_DEVICE_SIZE as u32)
            .await
            .map_err(|error| {
                warn!("SoftDevice erase failed: {:?}", error);
                StorageError::Erase
            })
    }

    async fn write(&mut self, address: u32, bytes: &[u8]) -> Result<(), StorageError> {
        self.0.write(address, bytes).await.map_err(|error| {
            warn!("SoftDevice write failed: {:?}", error);
            StorageError::Write
        })
    }
}

const PROFILE_PAGES: [u32; 2] = [PROFILE_FLASH_START, PROFILE_FLASH_BACKUP];

impl ProfileFlash for SoftdeviceStorage<'_> {
    fn read(&self, slot: usize) -> [u8; PROFILE_RECORD_SIZE] {
        read_profile_slot(slot)
    }

    async fn erase(&mut self, slot: usize) -> Result<(), ProfileWriteError> {
        let start = PROFILE_PAGES[slot];
        self.0
            .erase(start, start + PROFILE_FLASH_SIZE as u32)
            .await
            .map_err(|error| {
                warn!("Profile erase failed: {:?}", error);
                ProfileWriteError::Erase
            })
    }

    async fn write(
        &mut self,
        slot: usize,
        offset: usize,
        words: &[u8],
    ) -> Result<(), ProfileWriteError> {
        self.0
            .write(PROFILE_PAGES[slot] + offset as u32, words)
            .await
            .map_err(|error| {
                warn!("Profile write failed: {:?}", error);
                ProfileWriteError::Write
            })
    }
}

/// Read the registered-device envelope directly from memory-mapped flash.
pub(crate) fn flash_read_bonded_device_full() -> Option<(BondedDevice, [u8; 10])> {
    let addr = FLASH_BONDED_DEVICE_START as *const u8;
    let mut buf = [0; FULL_RECORD_SIZE];
    // The fixed range is reserved and mapped read-only from the application.
    unsafe {
        for (index, byte) in buf.iter_mut().enumerate() {
            *byte = addr.add(index).read_volatile();
        }
    }
    decode_full(&buf)
}

/// Read and validate the persisted runtime profile directly from flash.
pub(crate) fn flash_read_profile() -> Option<FirmwareProfile> {
    latest_commit([read_profile_slot(0), read_profile_slot(1)])
        .and_then(|(_, commit)| commit.profile)
}

fn read_profile_slot(slot: usize) -> [u8; PROFILE_RECORD_SIZE] {
    let addr = PROFILE_PAGES[slot] as *const u8;
    let mut bytes = [0; PROFILE_RECORD_SIZE];
    unsafe {
        for (index, byte) in bytes.iter_mut().enumerate() {
            *byte = addr.add(index).read_volatile();
        }
    }
    bytes
}

async fn write_bonded_device(
    flash: &mut SdFlash,
    device: &BondedDevice,
    uid: Option<&[u8; 10]>,
) -> bool {
    match store_device_async(&mut SoftdeviceStorage(flash), device, uid).await {
        Ok(()) => true,
        Err(error) => {
            warn!("Bonded-device persistence failed: {:?}", error);
            false
        }
    }
}

async fn clear_bonded_devices(flash: &mut SdFlash) -> bool {
    match clear_devices_async(&mut SoftdeviceStorage(flash)).await {
        Ok(()) => true,
        Err(error) => {
            warn!("Bonded-device erase failed: {:?}", error);
            false
        }
    }
}

fn current_profile() -> Option<FirmwareProfile> {
    let profile = FirmwareProfile {
        registered: APPLICATION_REGISTERED.load(Ordering::Relaxed),
        led_mode: DESIRED_LED_MODE.load(Ordering::Relaxed),
        brightness: DESIRED_LED_BRIGHTNESS.load(Ordering::Relaxed),
        animation: DESIRED_LED_ANIMATION.load(Ordering::Relaxed),
        telemetry_rate: ACTIVE_TELEMETRY_RATE.load(Ordering::Relaxed),
        color: [
            DESIRED_LED_COLOR_R.load(Ordering::Relaxed),
            DESIRED_LED_COLOR_G.load(Ordering::Relaxed),
            DESIRED_LED_COLOR_B.load(Ordering::Relaxed),
        ],
        thrust_threshold: ACTIVE_THRUST_THRESHOLD.load(Ordering::Relaxed),
        impact_threshold: ACTIVE_IMPACT_THRESHOLD.load(Ordering::Relaxed),
        calibration_valid: CALIBRATION_VALID.load(Ordering::Relaxed),
        gyro_bias: [
            GYRO_BIAS_X.load(Ordering::Relaxed),
            GYRO_BIAS_Y.load(Ordering::Relaxed),
            GYRO_BIAS_Z.load(Ordering::Relaxed),
        ],
        orientation_valid: ORIENTATION_VALID.load(Ordering::Relaxed),
        reference_orientation: [
            REFERENCE_ORIENTATION_W.load(Ordering::Relaxed),
            REFERENCE_ORIENTATION_X.load(Ordering::Relaxed),
            REFERENCE_ORIENTATION_Y.load(Ordering::Relaxed),
            REFERENCE_ORIENTATION_Z.load(Ordering::Relaxed),
        ],
    };
    FirmwareProfile::decode(&profile.encode())
        .ok()
        .map(|_| profile)
}

async fn save_runtime_profile(
    flash: &mut SdFlash,
    register: bool,
    calibration_bias: Option<[i16; 3]>,
) -> bool {
    let revision = PROFILE_REVISIONS.snapshot();
    let Some(mut profile) = current_profile() else {
        warn!("Current runtime profile is invalid");
        return false;
    };
    if register {
        profile.registered = true;
    }
    if calibration_bias.is_some_and(|bias| !profile.calibration_valid || profile.gyro_bias != bias)
    {
        warn!("Calibration was replaced before it could be persisted");
        return false;
    }
    if let Err(error) = commit_profile(&mut SoftdeviceStorage(flash), Some(profile)).await {
        warn!("Profile commit failed: {:?}", defmt::Debug2Format(&error));
        return false;
    }
    if register {
        APPLICATION_REGISTERED.store(true, Ordering::Relaxed);
    }
    PROFILE_REVISIONS.committed(revision);
    true
}

async fn erase_profile(flash: &mut SdFlash) -> bool {
    let result = forget_profile(&mut SoftdeviceStorage(flash)).await;
    if let Err(error) = result {
        warn!("Profile forget failed: {:?}", defmt::Debug2Format(&error));
    }
    // Prior-slot cleanup can fail after the marker has already been published.
    if latest_commit([read_profile_slot(0), read_profile_slot(1)])
        .is_some_and(|(_, commit)| commit.profile.is_none())
    {
        APPLICATION_REGISTERED.store(false, Ordering::Relaxed);
        mark_profile_changed();
    }
    result.is_ok()
}

fn emit_ack(epoch: u32, transaction_id: u16, opcode: u8, ok: bool) {
    emit_event(
        epoch,
        ApiEvent::CommandAck {
            transaction_id,
            ref_opcode: opcode,
            status: if ok {
                ApiStatus::Ok
            } else {
                ApiStatus::QueueOrStorageError
            },
        },
    );
}

fn emit_profile_status(epoch: u32, transaction_id: u16, ok: bool) {
    emit_event(
        epoch,
        ApiEvent::ProfileStatus {
            transaction_id,
            profile_version: SCHEMA_VERSION,
            dirty: u8::from(PROFILE_REVISIONS.is_dirty()),
            result: if ok {
                ProfileResult::Success
            } else {
                ProfileResult::StorageError
            },
        },
    );
}

/// Own flash I/O independently of IMU sampling.
#[embassy_executor::task]
pub(crate) async fn storage_task(mut flash: SdFlash) -> ! {
    loop {
        let command = STORAGE_CHANNEL.receive().await;
        process_storage_request(&mut flash, command).await;
    }
}

async fn process_storage_request(sd_flash: &mut SdFlash, command: StorageCommand) {
    let epoch = match &command {
        StorageCommand::ReplaceMac { epoch, .. } | StorageCommand::Runtime { epoch, .. } => {
            Some(*epoch)
        }
        StorageCommand::PersistCalibration { .. } => None,
    };
    if epoch.is_some_and(|epoch| epoch != CONNECTION_EPOCH.load(Ordering::Relaxed)) {
        warn!("Discarding queued storage command from disconnected client");
        return;
    }

    match command {
        StorageCommand::ReplaceMac { mac: new_mac, .. } => {
            info!("Updating registered MAC: {:?}", new_mac);
            let persisted = match flash_read_bonded_device_full() {
                Some((mut device, uid)) => {
                    device.mac = new_mac;
                    write_bonded_device(sd_flash, &device, Some(&uid)).await
                }
                None => {
                    let mut device = BondedDevice::new(new_mac);
                    device.set_paired(true);
                    write_bonded_device(sd_flash, &device, None).await
                }
            };
            if persisted {
                WHITELIST_UPDATE_SIGNAL.signal(Some(new_mac));
            }
            set_nfc_pairing_status(if persisted {
                NfcPairingStatus::Success
            } else {
                NfcPairingStatus::Failed
            });
        }
        StorageCommand::Runtime {
            epoch,
            transaction_id,
            action,
            ..
        } => match action {
            RuntimeAction::ClearBondedDevices => {
                let cleared = clear_bonded_devices(sd_flash).await;
                if cleared {
                    WHITELIST_UPDATE_SIGNAL.signal(None);
                }
                set_nfc_pairing_status(if cleared {
                    NfcPairingStatus::Idle
                } else {
                    NfcPairingStatus::Failed
                });
                emit_ack(epoch, transaction_id, action.opcode(), cleared);
            }
            RuntimeAction::RegisterApplication => {
                let saved = save_runtime_profile(sd_flash, true, None).await;
                emit_ack(epoch, transaction_id, action.opcode(), saved);
                emit_profile_status(epoch, transaction_id, saved);
            }
            RuntimeAction::ForgetApplication => {
                let erased = erase_profile(sd_flash).await;
                emit_ack(epoch, transaction_id, action.opcode(), erased);
                emit_profile_status(epoch, transaction_id, erased);
            }
            RuntimeAction::SaveProfile => {
                let saved = save_runtime_profile(sd_flash, false, None).await;
                emit_ack(epoch, transaction_id, action.opcode(), saved);
                emit_profile_status(epoch, transaction_id, saved);
            }
            RuntimeAction::CalibrateImu { .. } => {
                let accepted = CALIBRATION_REQUEST
                    .try_send((epoch, transaction_id))
                    .is_ok();
                emit_ack(epoch, transaction_id, action.opcode(), accepted);
            }
            RuntimeAction::RestoreDefaults => {
                let profile = FirmwareProfile {
                    registered: APPLICATION_REGISTERED.load(Ordering::Relaxed),
                    ..FirmwareProfile::default()
                };
                let applied = apply_runtime_profile(profile);
                let saved = if applied {
                    mark_profile_changed();
                    save_runtime_profile(sd_flash, false, None).await
                } else {
                    false
                };
                let ok = applied && saved;
                emit_ack(epoch, transaction_id, action.opcode(), ok);
                emit_profile_status(epoch, transaction_id, ok);
            }
        },
        StorageCommand::PersistCalibration {
            epoch,
            transaction_id,
            bias,
        } => {
            let result = if save_runtime_profile(sd_flash, false, Some(bias)).await {
                CalibrationResult::Success
            } else {
                CalibrationResult::StorageError
            };
            emit_event(
                epoch,
                ApiEvent::CalibrationStatus {
                    transaction_id,
                    state: 2,
                    result,
                },
            );
        }
    }
}
