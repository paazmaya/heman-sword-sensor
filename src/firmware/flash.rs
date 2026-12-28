//! Embedded persistence adapter for registrations and runtime profiles.

use crate::{
    apply_runtime_profile,
    firmware::ble::{emit_event, StorageCommand, STORAGE_CHANNEL, WHITELIST_UPDATE_SIGNAL},
    ACTIVE_IMPACT_THRESHOLD, ACTIVE_TELEMETRY_RATE, ACTIVE_THRUST_THRESHOLD,
    APPLICATION_REGISTERED, CALIBRATION_REQUEST, CALIBRATION_VALID, CONNECTION_EPOCH,
    DESIRED_LED_ANIMATION, DESIRED_LED_BRIGHTNESS, DESIRED_LED_COLOR_B, DESIRED_LED_COLOR_G,
    DESIRED_LED_COLOR_R, DESIRED_LED_MODE, GYRO_BIAS_X, GYRO_BIAS_Y, GYRO_BIAS_Z,
    ORIENTATION_VALID, PROFILE_DIRTY, REFERENCE_ORIENTATION_W, REFERENCE_ORIENTATION_X,
    REFERENCE_ORIENTATION_Y, REFERENCE_ORIENTATION_Z,
};
use core::sync::atomic::Ordering;
use defmt::{info, warn};
use embedded_storage_async::nor_flash::NorFlash;
use heman_sword_sensor::{
    api::{ApiEvent, ApiStatus},
    companion_api::ProfileResult,
    control::RuntimeAction,
    profile::{
        FirmwareProfile, PROFILE_FLASH_SIZE, PROFILE_FLASH_START, PROFILE_RECORD_SIZE,
        SCHEMA_VERSION,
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

#[repr(C, align(4))]
struct AlignedProfile([u8; PROFILE_RECORD_SIZE]);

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
    let addr = PROFILE_FLASH_START as *const u8;
    let mut bytes = [0; PROFILE_RECORD_SIZE];
    unsafe {
        for (index, byte) in bytes.iter_mut().enumerate() {
            *byte = addr.add(index).read_volatile();
        }
    }
    FirmwareProfile::decode(&bytes).ok()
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

/// Persist the complete current runtime profile.
pub(crate) async fn save_runtime_profile(flash: &mut SdFlash) -> bool {
    let Some(profile) = current_profile() else {
        warn!("Current runtime profile is invalid");
        return false;
    };
    write_profile(flash, &profile).await
}

async fn write_profile(flash: &mut SdFlash, profile: &FirmwareProfile) -> bool {
    let record = AlignedProfile(profile.encode());
    if let Err(error) = flash
        .erase(
            PROFILE_FLASH_START,
            PROFILE_FLASH_START + PROFILE_FLASH_SIZE as u32,
        )
        .await
    {
        warn!("Profile erase failed: {:?}", error);
        return false;
    }
    if let Err(error) = flash.write(PROFILE_FLASH_START, &record.0).await {
        warn!("Profile write failed: {:?}", error);
        return false;
    }
    PROFILE_DIRTY.store(false, Ordering::Relaxed);
    true
}

async fn erase_profile(flash: &mut SdFlash) -> bool {
    match flash
        .erase(
            PROFILE_FLASH_START,
            PROFILE_FLASH_START + PROFILE_FLASH_SIZE as u32,
        )
        .await
    {
        Ok(()) => {
            PROFILE_DIRTY.store(true, Ordering::Relaxed);
            true
        }
        Err(error) => {
            warn!("Profile erase failed: {:?}", error);
            false
        }
    }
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
            dirty: u8::from(PROFILE_DIRTY.load(Ordering::Relaxed)),
            result: if ok {
                ProfileResult::Success
            } else {
                ProfileResult::StorageError
            },
        },
    );
}

/// Execute the next ordered runtime/persistence request.
pub(crate) async fn process_storage_request(sd_flash: &mut SdFlash) {
    let Ok(command) = STORAGE_CHANNEL.try_receive() else {
        return;
    };
    let epoch = match &command {
        StorageCommand::ReplaceMac { epoch, .. } | StorageCommand::Runtime { epoch, .. } => *epoch,
    };
    if epoch != CONNECTION_EPOCH.load(Ordering::Relaxed) {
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
                APPLICATION_REGISTERED.store(true, Ordering::Relaxed);
                PROFILE_DIRTY.store(true, Ordering::Relaxed);
                let saved = save_runtime_profile(sd_flash).await;
                if !saved {
                    APPLICATION_REGISTERED.store(false, Ordering::Relaxed);
                }
                emit_ack(epoch, transaction_id, action.opcode(), saved);
                emit_profile_status(epoch, transaction_id, saved);
            }
            RuntimeAction::ForgetApplication => {
                let erased = erase_profile(sd_flash).await;
                if erased {
                    APPLICATION_REGISTERED.store(false, Ordering::Relaxed);
                }
                emit_ack(epoch, transaction_id, action.opcode(), erased);
                emit_profile_status(epoch, transaction_id, erased);
            }
            RuntimeAction::SaveProfile => {
                let saved = save_runtime_profile(sd_flash).await;
                emit_ack(epoch, transaction_id, action.opcode(), saved);
                emit_profile_status(epoch, transaction_id, saved);
            }
            RuntimeAction::CalibrateImu { .. } => {
                CALIBRATION_REQUEST.signal(transaction_id);
                emit_ack(epoch, transaction_id, action.opcode(), true);
            }
            RuntimeAction::RestoreDefaults => {
                let profile = FirmwareProfile {
                    registered: APPLICATION_REGISTERED.load(Ordering::Relaxed),
                    ..FirmwareProfile::default()
                };
                let applied = apply_runtime_profile(profile);
                PROFILE_DIRTY.store(true, Ordering::Relaxed);
                let saved = if applied {
                    save_runtime_profile(sd_flash).await
                } else {
                    false
                };
                let ok = applied && saved;
                emit_ack(epoch, transaction_id, action.opcode(), ok);
                emit_profile_status(epoch, transaction_id, ok);
            }
        },
    }
}
