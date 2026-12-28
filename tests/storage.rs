use core::{
    future::Future,
    pin::pin,
    task::{Context, Poll, Waker},
};
use heman_sword_sensor::{
    profile::{
        commit_profile, forget_profile, latest_commit, FirmwareProfile, ProfileCommit,
        ProfileFlash, ProfileRevisions, ProfileWriteError, PROFILE_COMMIT_OFFSET,
        PROFILE_RECORD_SIZE,
    },
    storage::{
        clear_devices_async, decode_full_padded, store_device_async, AsyncBondedDeviceBackend,
        StorageError, FLASH_BONDED_DEVICE_SIZE, FLASH_BONDED_DEVICE_START, FULL_RECORD_PADDED_SIZE,
    },
    BondedDevice,
};

struct Flash {
    page: [u8; FLASH_BONDED_DEVICE_SIZE],
    calls: Vec<&'static str>,
    failure: Option<StorageError>,
}

#[derive(Clone)]
struct ProfilePages {
    pages: [[u8; PROFILE_RECORD_SIZE]; 2],
    fault: usize,
}

impl ProfileFlash for ProfilePages {
    fn read(&self, slot: usize) -> [u8; PROFILE_RECORD_SIZE] {
        self.pages[slot]
    }

    async fn erase(&mut self, slot: usize) -> Result<(), ProfileWriteError> {
        YieldOnce(false).await;
        if self.fault == 1
            || (self.fault == 6
                && ProfileCommit::decode(&self.pages[1 - slot])
                    .is_some_and(|entry| entry.profile.is_none()))
        {
            return Err(ProfileWriteError::Erase);
        }
        self.pages[slot].fill(0xff);
        Ok(())
    }

    async fn write(
        &mut self,
        slot: usize,
        offset: usize,
        words: &[u8],
    ) -> Result<(), ProfileWriteError> {
        assert_eq!(words.as_ptr() as usize % 4, 0);
        YieldOnce(false).await;
        let interrupted = (self.fault == 2 && offset == 0)
            || (self.fault == 3 && offset == PROFILE_COMMIT_OFFSET);
        let length = if interrupted {
            words.len() - 1
        } else {
            words.len()
        };
        for (byte, &input) in self.pages[slot][offset..offset + length]
            .iter_mut()
            .zip(words)
        {
            *byte &= input;
        }
        if interrupted {
            return Err(ProfileWriteError::Write);
        }
        if (self.fault == 4 && offset == 0) || (self.fault == 5 && offset != 0) {
            self.pages[slot][offset] ^= 1;
        }
        Ok(())
    }
}

#[test]
fn interrupted_profile_commits_keep_the_previous_profile() {
    let previous = FirmwareProfile::default();
    let new = FirmwareProfile {
        brightness: 77,
        ..previous
    };
    let mut flash = ProfilePages {
        pages: [[0xff; PROFILE_RECORD_SIZE]; 2],
        fault: 0,
    };
    assert_eq!(latest_commit(flash.pages), None);
    // A staged payload is not a committed profile.
    flash.pages[1] = previous.encode();
    assert_eq!(latest_commit(flash.pages), None);
    complete(commit_profile(&mut flash, Some(previous))).unwrap();
    for (fault, error) in [
        (1, ProfileWriteError::Erase),
        (2, ProfileWriteError::Write),
        (3, ProfileWriteError::Write),
        (4, ProfileWriteError::Verify),
        (5, ProfileWriteError::Verify),
    ] {
        let mut failure = ProfilePages {
            fault,
            ..flash.clone()
        };
        assert_eq!(
            complete(commit_profile(&mut failure, Some(new))),
            Err(error)
        );
        assert_eq!(
            latest_commit(failure.pages).unwrap().1.profile,
            Some(previous)
        );
    }
    complete(commit_profile(&mut flash, Some(new))).unwrap();
    assert_eq!(latest_commit(flash.pages).unwrap().1.profile, Some(new));
    flash.pages[1][7] ^= 1;
    assert_eq!(
        latest_commit(flash.pages).unwrap().1.profile,
        Some(previous)
    );
}

#[test]
fn committed_forget_wins_even_across_generation_wrap() {
    let saved = ProfileCommit {
        generation: u32::MAX,
        profile: Some(FirmwareProfile::default()),
    };
    let mut flash = ProfilePages {
        pages: [saved.encode(), [0xff; PROFILE_RECORD_SIZE]],
        fault: 0,
    };
    complete(commit_profile(&mut flash, None)).unwrap();
    assert_eq!(
        latest_commit(flash.pages),
        Some((
            1,
            ProfileCommit {
                generation: 0,
                profile: None
            }
        ))
    );
    assert_eq!(flash.pages[0], saved.encode());
    flash.pages[0].fill(0xff);
    assert!(latest_commit(flash.pages).unwrap().1.profile.is_none());
    complete(commit_profile(&mut flash, saved.profile)).unwrap();
    assert_eq!(latest_commit(flash.pages).unwrap().1.profile, saved.profile);
}

#[test]
fn a_completed_forget_cannot_fall_back_to_old_settings() {
    let mut flash = ProfilePages {
        pages: [[0xff; PROFILE_RECORD_SIZE]; 2],
        fault: 0,
    };
    complete(commit_profile(&mut flash, Some(FirmwareProfile::default()))).unwrap();
    let mut write_failure = ProfilePages {
        fault: 2,
        ..flash.clone()
    };
    assert_eq!(
        complete(forget_profile(&mut write_failure)),
        Err(ProfileWriteError::Write)
    );
    assert_eq!(
        latest_commit(write_failure.pages).unwrap().1.profile,
        Some(FirmwareProfile::default())
    );
    let mut cleanup_failure = ProfilePages {
        fault: 6,
        ..flash.clone()
    };
    assert_eq!(
        complete(forget_profile(&mut cleanup_failure)),
        Err(ProfileWriteError::Erase)
    );
    assert!(latest_commit(cleanup_failure.pages)
        .unwrap()
        .1
        .profile
        .is_none());
    complete(forget_profile(&mut flash)).unwrap();
    let (slot, entry) = latest_commit(flash.pages).unwrap();
    assert_eq!(entry.profile, None);
    flash.pages[slot][0] ^= 1;
    assert_eq!(latest_commit(flash.pages), None);
}

#[test]
fn an_edit_during_flash_io_remains_dirty() {
    let mut flash = ProfilePages {
        pages: [[0xff; PROFILE_RECORD_SIZE]; 2],
        fault: 0,
    };
    let revision = ProfileRevisions::new();
    assert!(!revision.is_dirty());
    revision.changed();
    let captured = revision.snapshot();
    let mut save = pin!(commit_profile(&mut flash, Some(FirmwareProfile::default())));
    assert!(save
        .as_mut()
        .poll(&mut Context::from_waker(Waker::noop()))
        .is_pending());
    revision.changed();
    complete(save).unwrap();
    revision.committed(captured);
    assert!(revision.is_dirty());
    revision.committed(revision.snapshot());
    assert!(!revision.is_dirty());
}

impl Flash {
    fn new() -> Self {
        Self {
            page: [0xFF; FLASH_BONDED_DEVICE_SIZE],
            calls: Vec::new(),
            failure: None,
        }
    }

    fn record(&self) -> Option<(BondedDevice, [u8; 10])> {
        decode_full_padded(self.page[..FULL_RECORD_PADDED_SIZE].try_into().unwrap())
    }
}

struct YieldOnce(bool);

impl Future for YieldOnce {
    type Output = ();

    fn poll(mut self: core::pin::Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<()> {
        if self.0 {
            Poll::Ready(())
        } else {
            self.0 = true;
            cx.waker().wake_by_ref();
            Poll::Pending
        }
    }
}

impl AsyncBondedDeviceBackend for Flash {
    async fn erase_page(&mut self, address: u32) -> Result<(), StorageError> {
        assert_eq!(address, FLASH_BONDED_DEVICE_START);
        self.calls.push("erase-start");
        YieldOnce(false).await;
        if self.failure == Some(StorageError::Erase) {
            return Err(StorageError::Erase);
        }
        self.page.fill(0xFF);
        self.calls.push("erase-done");
        Ok(())
    }

    async fn write(&mut self, address: u32, bytes: &[u8]) -> Result<(), StorageError> {
        assert_eq!(address, FLASH_BONDED_DEVICE_START);
        assert_eq!(bytes.as_ptr() as usize % 4, 0, "S140 requires aligned RAM");
        assert_eq!(bytes.len(), FULL_RECORD_PADDED_SIZE);
        assert!(self.page.iter().all(|byte| *byte == 0xFF));
        self.calls.push("write-start");
        YieldOnce(false).await;
        if self.failure == Some(StorageError::Write) {
            return Err(StorageError::Write);
        }
        self.page[..bytes.len()].copy_from_slice(bytes);
        self.calls.push("write-done");
        Ok(())
    }
}

fn complete<F: Future>(future: F) -> F::Output {
    let mut future = pin!(future);
    let mut context = Context::from_waker(Waker::noop());
    for _ in 0..10 {
        if let Poll::Ready(result) = future.as_mut().poll(&mut context) {
            return result;
        }
    }
    panic!("test future did not complete");
}

#[test]
fn async_production_persistence_waits_for_each_hardware_completion() {
    let mut flash = Flash::new();
    let mut device = BondedDevice::new([1, 2, 3, 4, 5, 6]);
    device.set_paired(true);
    device.timestamp = 1234;
    let uid = [4, 1, 2, 3, 0, 0, 0, 0, 0, 0];
    {
        let mut operation = pin!(store_device_async(&mut flash, &device, Some(&uid)));
        let mut context = Context::from_waker(Waker::noop());
        assert_eq!(operation.as_mut().poll(&mut context), Poll::Pending);
        assert_eq!(operation.as_mut().poll(&mut context), Poll::Pending);
        assert_eq!(operation.as_mut().poll(&mut context), Poll::Ready(Ok(())));
    }
    assert_eq!(
        flash.calls,
        ["erase-start", "erase-done", "write-start", "write-done"]
    );
    assert_eq!(flash.record(), Some((device, uid)));

    let restarted = Flash {
        page: flash.page,
        calls: Vec::new(),
        failure: None,
    };
    assert_eq!(restarted.record(), Some((device, uid)));
    device.mac = [6, 5, 4, 3, 2, 1];
    assert_eq!(
        complete(store_device_async(&mut flash, &device, Some(&uid))),
        Ok(())
    );
    assert_eq!(flash.record(), Some((device, uid)));
    assert_eq!(complete(clear_devices_async(&mut flash)), Ok(()));
    assert_eq!(flash.record(), None);
}

#[test]
fn erase_and_write_failures_are_not_success_shaped() {
    let device = BondedDevice::new([1; 6]);
    let mut flash = Flash::new();
    assert_eq!(
        complete(store_device_async(&mut flash, &device, None)),
        Ok(())
    );
    assert_eq!(flash.record(), Some((device, [0xFF; 10])));
    flash.failure = Some(StorageError::Erase);
    flash.calls.clear();
    assert_eq!(
        complete(store_device_async(&mut flash, &device, None)),
        Err(StorageError::Erase)
    );
    assert_eq!(flash.calls, ["erase-start"]);
    assert_eq!(flash.record(), Some((device, [0xFF; 10])));
    assert_eq!(
        complete(clear_devices_async(&mut flash)),
        Err(StorageError::Erase)
    );

    flash.failure = Some(StorageError::Write);
    flash.calls.clear();
    assert_eq!(
        complete(store_device_async(&mut flash, &device, None)),
        Err(StorageError::Write)
    );
    assert_eq!(flash.calls, ["erase-start", "erase-done", "write-start"]);
    assert_eq!(flash.record(), None, "erase/write is not power-loss atomic");
}
