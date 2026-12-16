// Copyright 2025 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Provides IMU driver initializations.
use std::{cell::Cell, time::Duration};

use bno08x_rs::{
    interface::{
        delay::delay_ms,
        gpio::{GpiodIn, GpiodOut},
        spidev::SpiDevice,
        SpiInterface,
    },
    BNO08x, SENSOR_REPORTID_ACCELEROMETER, SENSOR_REPORTID_GYROSCOPE,
    SENSOR_REPORTID_ROTATION_VECTOR,
};

pub struct Driver<'a> {
    pub imu_driver: BNO08x<'a, SpiInterface<SpiDevice, GpiodIn, GpiodOut>>,
}

/// Interval requested for every report in [`SAMPLE_REPORTS`].
pub const REPORT_INTERVAL: Duration = Duration::from_millis(5);

/// Reports whose values make up one published sample.
pub const SAMPLE_REPORTS: [u8; 3] = [
    SENSOR_REPORTID_ROTATION_VECTOR,
    SENSOR_REPORTID_ACCELEROMETER,
    SENSOR_REPORTID_GYROSCOPE,
];

/// Tracks which of the [`SAMPLE_REPORTS`] have delivered a new report since
/// the last complete sample.
#[derive(Debug, Default)]
pub struct ReportGate {
    fresh: Cell<u8>,
}

impl ReportGate {
    const COMPLETE: u8 = (1 << SAMPLE_REPORTS.len()) - 1;

    /// Record that `report_id` delivered a new report.
    ///
    /// Returns true once every report in [`SAMPLE_REPORTS`] has been updated
    /// since the last call that returned true. Reports outside
    /// [`SAMPLE_REPORTS`] are ignored.
    pub fn update(&self, report_id: u8) -> bool {
        let Some(index) = SAMPLE_REPORTS.iter().position(|&r| r == report_id) else {
            return false;
        };
        let fresh = self.fresh.get() | (1 << index);
        if fresh == Self::COMPLETE {
            self.fresh.set(0);
            true
        } else {
            self.fresh.set(fresh);
            false
        }
    }
}

impl Driver<'_> {
    /// Creates a Driver struct object initializing the driver wrapper
    /// with the path to the spidevice, gpiochip resources, and the
    /// pins set for spi communications.
    pub fn new(spidevice: &str, hintn_pin: &str, reset_pin: &str) -> Self {
        let imu_driver = match BNO08x::new_spi_from_symbol(spidevice, hintn_pin, reset_pin) {
            Ok(imu_driver) => imu_driver,
            Err(_) => panic!("Initializing IMU driver failed!"),
        };
        Self { imu_driver }
    }

    /// Settings to set for the driver that was initialized.
    pub fn enable_reports(&mut self) -> Result<(), String> {
        let t = REPORT_INTERVAL.as_millis() as u16;
        let max_tries = 5;

        for r in SAMPLE_REPORTS {
            let mut i = 0;
            while i < max_tries && !self.imu_driver.is_report_enabled(r) {
                let _ = self.imu_driver.enable_report(r, t);
                i += 1;
            }

            if !self.imu_driver.is_report_enabled(r) {
                return Err(format!("Could not enable report {}", r));
            }

            delay_ms(100);
        }
        Ok(())
    }

    pub fn configure_frs(&mut self) -> Result<(), String> {
        // Need to enable a report so that the IMU reports back to the program.
        // Writes don't seem to work if the IMU doesn't also have anything send
        let max_tries = 5;

        let report_id = SENSOR_REPORTID_ACCELEROMETER;
        let mut i = 0;
        while i < max_tries && !self.imu_driver.is_report_enabled(report_id) {
            let _ = self.imu_driver.enable_report(report_id, 100);
            i += 1;
        }
        if !self.imu_driver.is_report_enabled(report_id) {
            return Err(format!(
                "Did not enable report {} for communication",
                report_id
            ));
        }
        delay_ms(1000);

        let mut last_err = "Success".to_string();
        for _ in 0..max_tries {
            // The driver will normalize the quaternion so we don't need to normalize it
            // ourselves
            match self
                .imu_driver
                .set_sensor_orientation(-1.0, 0.0, 0.0, 1.0, 2000)
            {
                Ok(v) if v => return Ok(()),
                Ok(_) => last_err = "FRS records write failed".to_string(),
                Err(e) => last_err = format!("{:?}", e),
            }
        }
        Err(format!(
            "Did not update sensor orientation FRS records after {} tries. The last error was {}",
            max_tries, last_err,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bno08x_rs::SENSOR_REPORTID_ROTATION_VECTOR_GAME;

    const RV: u8 = SENSOR_REPORTID_ROTATION_VECTOR;
    const ACCEL: u8 = SENSOR_REPORTID_ACCELEROMETER;
    const GYRO: u8 = SENSOR_REPORTID_GYROSCOPE;

    #[test]
    fn gate_opens_once_every_report_is_fresh() {
        let gate = ReportGate::default();
        assert!(!gate.update(RV));
        assert!(!gate.update(ACCEL));
        assert!(gate.update(GYRO));
    }

    #[test]
    fn gate_does_not_reopen_on_a_repeated_report() {
        let gate = ReportGate::default();
        gate.update(RV);
        gate.update(ACCEL);
        assert!(gate.update(GYRO));
        assert!(!gate.update(GYRO));
        assert!(!gate.update(RV));
        assert!(gate.update(ACCEL));
    }

    #[test]
    fn gate_waits_for_the_slowest_report() {
        let gate = ReportGate::default();
        for _ in 0..4 {
            assert!(!gate.update(RV));
            assert!(!gate.update(GYRO));
        }
        assert!(gate.update(ACCEL));
    }

    #[test]
    fn gate_ignores_other_reports() {
        let gate = ReportGate::default();
        gate.update(RV);
        gate.update(ACCEL);
        assert!(!gate.update(SENSOR_REPORTID_ROTATION_VECTOR_GAME));
        assert!(gate.update(GYRO));
    }
}
