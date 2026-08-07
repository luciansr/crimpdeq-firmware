//! A BLE session with the device.
//!
//! `btleplug` is used rather than a platform API so the same harness runs on
//! Windows (WinRT), Linux (BlueZ) and macOS (CoreBluetooth) unchanged — the
//! board is not always going to be driven from the machine it was flashed from.

use std::{
    error::Error,
    pin::Pin,
    time::{Duration, Instant},
};

use btleplug::{
    api::{Central, Characteristic, Manager as _, Peripheral as _, ScanFilter, WriteType},
    platform::{Manager, Peripheral},
};
use futures::{Stream, StreamExt};

use crate::{
    analysis::Capture,
    proto::{self, Notification, TestModeConfig, Waveform},
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;
type Notifications = Pin<Box<dyn Stream<Item = btleplug::api::ValueNotification> + Send>>;

/// A connected, subscribed Progressor.
pub struct Device {
    peripheral: Peripheral,
    control_point: Characteristic,
    notifications: Notifications,
}

impl Device {
    /// Scan for a device advertising the Progressor name prefix and connect.
    ///
    /// `address`, when given, skips the scan.
    pub async fn connect(address: Option<&str>, scan_timeout: Duration) -> Result<Self> {
        let manager = Manager::new().await?;
        let adapter = manager
            .adapters()
            .await?
            .into_iter()
            .next()
            .ok_or("no Bluetooth adapter found")?;

        adapter.start_scan(ScanFilter::default()).await?;
        let peripheral = Self::find(&adapter, address, scan_timeout).await?;
        let _ = adapter.stop_scan().await;

        peripheral.connect().await?;
        peripheral.discover_services().await?;

        let characteristics = peripheral.characteristics();
        let find = |uuid| {
            characteristics
                .iter()
                .find(|characteristic| characteristic.uuid == uuid)
                .cloned()
                .ok_or_else(|| format!("characteristic {uuid} not found"))
        };
        let data_point = find(proto::DATA_POINT_UUID)?;
        let control_point = find(proto::CONTROL_POINT_UUID)?;

        // Subscribe before taking the stream so nothing is missed in between.
        peripheral.subscribe(&data_point).await?;
        let notifications = peripheral.notifications().await?;

        Ok(Self {
            peripheral,
            control_point,
            notifications,
        })
    }

    async fn find(
        adapter: &btleplug::platform::Adapter,
        address: Option<&str>,
        timeout: Duration,
    ) -> Result<Peripheral> {
        let deadline = Instant::now() + timeout;
        let mut seen: Vec<String> = Vec::new();
        while Instant::now() < deadline {
            for peripheral in adapter.peripherals().await? {
                let Some(properties) = peripheral.properties().await? else {
                    continue;
                };
                if let Some(wanted) = address {
                    if properties.address.to_string().eq_ignore_ascii_case(wanted) {
                        return Ok(peripheral);
                    }
                    continue;
                }
                let advertises_progressor = properties.services.contains(&proto::SERVICE_UUID);
                seen.push(format!(
                    "{}={}{}",
                    properties.address,
                    properties.local_name.as_deref().unwrap_or("<unnamed>"),
                    if advertises_progressor {
                        " [Progressor service]"
                    } else {
                        ""
                    }
                ));
                if properties
                    .local_name
                    .is_some_and(|name| name.starts_with(proto::NAME_PREFIX))
                {
                    return Ok(peripheral);
                }
                // Some Windows adapters report the scan-response UUID before
                // they merge the local name from the primary advertisement.
                if advertises_progressor {
                    return Ok(peripheral);
                }
            }
            tokio::time::sleep(Duration::from_millis(400)).await;
        }
        seen.sort_unstable();
        seen.dedup();
        Err(format!(
            "no device advertising a name starting with {:?} within {:?}. Saw: {}",
            proto::NAME_PREFIX,
            timeout,
            if seen.is_empty() {
                "(nothing)".to_string()
            } else {
                seen.join(", ")
            }
        )
        .into())
    }

    /// The peripheral's address, for logging.
    pub fn address(&self) -> String {
        self.peripheral.address().to_string()
    }

    /// Write to the Control Point.
    pub async fn write(&self, payload: &[u8]) -> Result<()> {
        self.peripheral
            .write(&self.control_point, payload, WriteType::WithResponse)
            .await?;
        Ok(())
    }

    /// Write a single-byte command.
    pub async fn command(&self, opcode: u8) -> Result<()> {
        self.write(&[opcode]).await
    }

    /// Send a command and wait for the first notification `want` accepts.
    ///
    /// Measurement packets are skipped rather than treated as the answer, so
    /// this works while a measurement is running — which is the case the
    /// split-queue behaviour is about.
    pub async fn request(
        &mut self,
        opcode: u8,
        want: impl Fn(&Notification) -> bool,
        timeout: Duration,
    ) -> Result<Option<Notification>> {
        self.command(opcode).await?;
        self.await_notification(want, timeout).await
    }

    /// Wait for the first notification `want` accepts, without sending anything.
    pub async fn await_notification(
        &mut self,
        want: impl Fn(&Notification) -> bool,
        timeout: Duration,
    ) -> Result<Option<Notification>> {
        let deadline = Instant::now() + timeout;
        while let Some(remaining) = deadline.checked_duration_since(Instant::now()) {
            let Ok(Some(raw)) = tokio::time::timeout(remaining, self.notifications.next()).await
            else {
                break;
            };
            if raw.uuid != proto::DATA_POINT_UUID {
                continue;
            }
            if let Ok(decoded) = proto::decode(&raw.value)
                && want(&decoded)
            {
                return Ok(Some(decoded));
            }
        }
        Ok(None)
    }

    /// Ask the device to describe its synthetic load cell (`0x7F`, subcommand 9).
    ///
    /// `None` means the build is not a test-mode build: the opcode is compiled
    /// out entirely there, so it falls through the unknown-opcode path.
    pub async fn test_mode_config(&mut self, timeout: Duration) -> Result<Option<TestModeConfig>> {
        self.write(&proto::test_mode_bare(proto::SUB_QUERY_CONFIG))
            .await?;
        let found = self
            .await_notification(|n| matches!(n, Notification::TestMode(_)), timeout)
            .await?;
        Ok(match found {
            Some(Notification::TestMode(config)) => Some(*config),
            _ => None,
        })
    }

    /// Read the battery voltage in millivolts.
    pub async fn battery_mv(&mut self, timeout: Duration) -> Result<Option<u32>> {
        let found = self
            .request(
                proto::CMD_SAMPLE_BATTERY,
                |n| matches!(n, Notification::Command(body) if body.len() == 4),
                timeout,
            )
            .await?;
        Ok(match found {
            Some(Notification::Command(body)) => {
                Some(u32::from_le_bytes(body[..4].try_into().unwrap()))
            }
            _ => None,
        })
    }

    /// Read the firmware version string.
    pub async fn app_version(&mut self, timeout: Duration) -> Result<Option<String>> {
        let found = self
            .request(
                proto::CMD_GET_APP_VERSION,
                |n| matches!(n, Notification::Command(body) if !body.is_empty() && body.len() != 4),
                timeout,
            )
            .await?;
        Ok(match found {
            Some(Notification::Command(body)) => Some(String::from_utf8_lossy(&body).into_owned()),
            _ => None,
        })
    }

    /// Read the six-byte Progressor ID, as lowercase hex.
    pub async fn progressor_id(&mut self, timeout: Duration) -> Result<Option<String>> {
        let found = self
            .request(
                proto::CMD_GET_PROGRESSOR_ID,
                |n| matches!(n, Notification::Command(body) if body.len() == 6),
                timeout,
            )
            .await?;
        Ok(match found {
            Some(Notification::Command(body)) => {
                Some(body.iter().map(|byte| format!("{byte:02x}")).collect())
            }
            _ => None,
        })
    }

    /// Read the calibration factor, in kilograms per count.
    pub async fn calibration_factor(&mut self, timeout: Duration) -> Result<Option<f32>> {
        let found = self
            .request(
                proto::CMD_GET_CALIBRATION,
                |n| matches!(n, Notification::CalibrationFactor(_)),
                timeout,
            )
            .await?;
        Ok(match found {
            Some(Notification::CalibrationFactor(factor)) => Some(factor),
            _ => None,
        })
    }

    /// Select a waveform on the synthetic load cell.
    pub async fn set_waveform(&self, waveform: Waveform) -> Result<()> {
        self.write(&proto::test_mode_waveform(waveform)).await
    }

    /// Set one float parameter of the synthetic load cell.
    pub async fn set_parameter(&self, sub: u8, value: f32) -> Result<()> {
        self.write(&proto::test_mode_float(sub, value)).await
    }

    /// Restart the waveform from its beginning.
    pub async fn restart_waveform(&self) -> Result<()> {
        self.write(&proto::test_mode_bare(proto::SUB_RESTART)).await
    }

    /// Run a measurement for `seconds` and return everything that arrived.
    ///
    /// The first `settle` seconds are discarded: early packets can arrive while
    /// connection parameters are still being negotiated, and their arrival times
    /// would misreport the packet rate.
    pub async fn record(&mut self, seconds: f64, settle: Duration) -> Result<Capture> {
        self.command(proto::CMD_START_MEASUREMENT).await?;

        let settle_deadline = Instant::now() + settle;
        while let Some(remaining) = settle_deadline.checked_duration_since(Instant::now()) {
            if tokio::time::timeout(remaining, self.notifications.next())
                .await
                .is_err()
            {
                break;
            }
        }

        let mut capture = Capture::default();
        let started = Instant::now();
        let deadline = started + Duration::from_secs_f64(seconds);

        while let Some(remaining) = deadline.checked_duration_since(Instant::now()) {
            let Ok(Some(raw)) = tokio::time::timeout(remaining, self.notifications.next()).await
            else {
                break;
            };
            if raw.uuid != proto::DATA_POINT_UUID {
                continue;
            }
            match proto::decode(&raw.value) {
                Ok(Notification::Weight(samples)) => {
                    capture.packet_sizes.push(samples.len());
                    capture.samples.extend(samples);
                }
                Ok(Notification::Other { code, body }) => capture.other.push((code, body)),
                Ok(other) => capture
                    .other
                    .push((0xFF, format!("{other:?}").into_bytes())),
                Err(error) => capture.malformed.push(format!("{error:?}")),
            }
        }
        capture.wall_seconds = started.elapsed().as_secs_f64();

        self.command(proto::CMD_STOP_MEASUREMENT).await?;
        Ok(capture)
    }

    /// Disconnect, ignoring an already-dropped link.
    pub async fn disconnect(&self) {
        let _ = self.peripheral.disconnect().await;
    }
}
