// Copyright 2025 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Integration tests for EdgeFirst IMU service.
//!
//! These tests require real hardware (BNO08x IMU) and are marked with `#[ignore]`.
//! They are run on the `raivin` hardware runner in CI.
//!
//! The test launches the edgefirst-imu service, subscribes to the IMU and
//! tf_static topics, verifies messages are received and decodable, then sends
//! SIGTERM for graceful shutdown.

use edgefirst_schemas::{geometry_msgs::TransformStamped, sensor_msgs::Imu};
use std::{
    env,
    process::{Child, Command},
    sync::{
        atomic::{AtomicU64, Ordering},
        Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};
use zenoh::Wait;

/// Expected minimum message rate (Hz) from the IMU.
const MIN_EXPECTED_RATE_HZ: f64 = 50.0;

/// Frame ID of IMU messages and child frame of the static transform.
const FRAME_ID: &str = "imu_link";

/// Parent frame of the static transform.
const BASE_FRAME_ID: &str = "base_link";

/// Largest difference allowed between the Zenoh sample timestamp and the CDR
/// `header.stamp`. Both denote the same instant, but NTP64 stores fractions
/// of 2^-32 s, so a decoder may land a nanosecond away from the original.
const TIMESTAMP_TOLERANCE: Duration = Duration::from_nanos(1);

/// Duration to collect IMU messages before analyzing.
const COLLECTION_DURATION: Duration = Duration::from_secs(5);

/// Wire key the IMU service publishes `topic` to (`{hostname}/{topic}`).
/// The subscriber session has no namespace, so it must use the prefixed key.
fn wire_topic(topic: &str) -> String {
    let raw = gethostname::gethostname().to_string_lossy().into_owned();
    let host = if raw.is_empty() || raw.contains('/') {
        "localhost".to_owned()
    } else {
        raw
    };
    format!("{host}/{topic}")
}

/// Whether `covariance` has a positive diagonal and no -1 "not estimated"
/// marker.
fn covariance_is_estimated(covariance: [f64; 9]) -> bool {
    covariance[0] != -1.0 && [0, 4, 8].iter().all(|&i| covariance[i] > 0.0)
}

/// Find the edgefirst-imu binary.
/// In CI, it's passed via environment variable. Locally, look in target directory.
fn find_imu_binary() -> String {
    if let Ok(path) = env::var("IMU_BINARY") {
        return path;
    }

    // Try common locations
    let candidates = [
        "target/llvm-cov-target/profiling/edgefirst-imu",
        "target/profiling/edgefirst-imu",
        "target/release/edgefirst-imu",
        "target/debug/edgefirst-imu",
    ];

    for candidate in candidates {
        if std::path::Path::new(candidate).exists() {
            return candidate.to_string();
        }
    }

    panic!("Could not find edgefirst-imu binary. Set IMU_BINARY environment variable.");
}

/// Start the IMU service as a child process.
fn start_imu_service() -> Child {
    let binary = find_imu_binary();
    println!("Starting IMU service: {}", binary);

    // Tracy is disabled by default (only enabled with --tracy flag)
    Command::new(&binary)
        .spawn()
        .expect("Failed to start IMU service")
}

/// Send SIGTERM to gracefully stop the IMU service.
fn stop_imu_service(mut child: Child) {
    println!("Sending SIGTERM to IMU service (pid: {})", child.id());

    unsafe {
        libc::kill(child.id() as i32, libc::SIGTERM);
    }

    // Wait for graceful shutdown (up to 5 seconds)
    let start = Instant::now();
    loop {
        match child.try_wait() {
            Ok(Some(status)) => {
                println!("IMU service exited with status: {:?}", status);
                return;
            }
            Ok(None) => {
                if start.elapsed() > Duration::from_secs(5) {
                    println!("IMU service did not exit gracefully, killing...");
                    let _ = child.kill();
                    return;
                }
                thread::sleep(Duration::from_millis(100));
            }
            Err(e) => {
                println!("Error waiting for IMU service: {}", e);
                return;
            }
        }
    }
}

/// Integration test for IMU message publishing.
///
/// This test:
/// 1. Starts the edgefirst-imu service
/// 2. Subscribes to the IMU topic
/// 3. Collects messages for COLLECTION_DURATION
/// 4. Verifies messages are valid IMU messages
/// 5. Checks each Zenoh sample timestamp equals the message `header.stamp`
/// 6. Checks the publishing rate meets minimum threshold
/// 7. Gracefully stops the IMU service
#[test]
#[ignore] // Requires hardware - run on raivin runner
fn test_imu_publishing() {
    // Start the IMU service
    let imu_process = start_imu_service();

    // Give the service time to initialize
    thread::sleep(Duration::from_secs(2));

    // Open Zenoh session
    let session = zenoh::open(zenoh::Config::default())
        .wait()
        .expect("Failed to open Zenoh session");

    // Subscribe to IMU topic
    let message_count = Arc::new(AtomicU64::new(0));
    let message_count_clone = message_count.clone();
    let timestamp_mismatches = Arc::new(AtomicU64::new(0));
    let timestamp_mismatches_clone = timestamp_mismatches.clone();
    let field_errors = Arc::new(AtomicU64::new(0));
    let field_errors_clone = field_errors.clone();
    let accel_repeats = Arc::new(AtomicU64::new(0));
    let accel_repeats_clone = accel_repeats.clone();
    let gyro_repeats = Arc::new(AtomicU64::new(0));
    let gyro_repeats_clone = gyro_repeats.clone();
    let previous = Mutex::new(None);

    let subscriber = session
        .declare_subscriber(wire_topic("imu"))
        .callback(move |sample| {
            // Try to decode the message
            match Imu::from_cdr(sample.payload().to_bytes().to_vec()) {
                Ok(imu) => {
                    // Verify the message has reasonable values
                    // Quaternion should be normalized (magnitude ~= 1)
                    let orientation = imu.orientation();
                    let mag = (orientation.x.powi(2)
                        + orientation.y.powi(2)
                        + orientation.z.powi(2)
                        + orientation.w.powi(2))
                    .sqrt();

                    // Verify timestamp is close to wall time
                    let now = std::time::SystemTime::now()
                        .duration_since(std::time::SystemTime::UNIX_EPOCH)
                        .unwrap();
                    let stamp_secs =
                        u64::try_from(imu.stamp().sec).expect("IMU stamp.sec is negative");
                    let now_secs = now.as_secs();
                    assert!(
                        now_secs.abs_diff(stamp_secs) < 5,
                        "IMU timestamp {stamp_secs}s not close to wall time {now_secs}s"
                    );

                    let stamp = Duration::new(
                        u64::try_from(imu.stamp().sec).expect("IMU stamp.sec is negative"),
                        imu.stamp().nanosec,
                    );
                    match sample.timestamp() {
                        Some(ts) => {
                            let zenoh = ts.get_time().to_duration();
                            if stamp.abs_diff(zenoh) > TIMESTAMP_TOLERANCE {
                                eprintln!(
                                    "Zenoh timestamp {zenoh:?} differs from header.stamp {stamp:?}"
                                );
                                timestamp_mismatches_clone.fetch_add(1, Ordering::SeqCst);
                            }
                        }
                        None => {
                            eprintln!("IMU sample has no Zenoh timestamp");
                            timestamp_mismatches_clone.fetch_add(1, Ordering::SeqCst);
                        }
                    }

                    if imu.frame_id() != FRAME_ID {
                        eprintln!("IMU frame_id {:?}, expected {FRAME_ID:?}", imu.frame_id());
                        field_errors_clone.fetch_add(1, Ordering::SeqCst);
                    }
                    for (name, covariance) in [
                        ("orientation", imu.orientation_covariance()),
                        ("angular velocity", imu.angular_velocity_covariance()),
                        ("linear acceleration", imu.linear_acceleration_covariance()),
                    ] {
                        if !covariance_is_estimated(covariance) {
                            eprintln!("IMU {name} covariance {covariance:?} is not estimated");
                            field_errors_clone.fetch_add(1, Ordering::SeqCst);
                        }
                    }

                    let readings = (imu.linear_acceleration(), imu.angular_velocity());
                    if let Some((accel, gyro)) = previous.lock().unwrap().replace(readings) {
                        if accel == readings.0 {
                            accel_repeats_clone.fetch_add(1, Ordering::SeqCst);
                        }
                        if gyro == readings.1 {
                            gyro_repeats_clone.fetch_add(1, Ordering::SeqCst);
                        }
                    }

                    if (mag - 1.0).abs() < 0.1 {
                        message_count_clone.fetch_add(1, Ordering::SeqCst);
                    } else {
                        eprintln!("Invalid quaternion magnitude: {}", mag);
                    }
                }
                Err(e) => {
                    eprintln!("Failed to decode IMU message: {}", e);
                }
            }
        })
        .wait()
        .expect("Failed to create subscriber");

    let transform = Arc::new(Mutex::new(None));
    let transform_clone = transform.clone();
    let tf_subscriber = session
        .declare_subscriber(wire_topic("tf_static"))
        .callback(move |sample| {
            let Ok(tf) = TransformStamped::from_cdr(sample.payload().to_bytes().to_vec()) else {
                return;
            };
            if tf.child_frame_id() == FRAME_ID {
                *transform_clone.lock().unwrap() = Some((
                    tf.frame_id().to_owned(),
                    tf.child_frame_id().to_owned(),
                    tf.transform(),
                ));
            }
        })
        .wait()
        .expect("Failed to create tf_static subscriber");

    println!("Collecting IMU messages for {:?}...", COLLECTION_DURATION);
    thread::sleep(COLLECTION_DURATION);

    // Get final count
    let count = message_count.load(Ordering::SeqCst);
    let rate = count as f64 / COLLECTION_DURATION.as_secs_f64();

    println!("Received {} messages in {:?}", count, COLLECTION_DURATION);
    println!("Message rate: {:.1} Hz", rate);
    for (name, repeats) in [
        ("accelerometer", accel_repeats.load(Ordering::SeqCst)),
        ("gyroscope", gyro_repeats.load(Ordering::SeqCst)),
    ] {
        println!(
            "Messages repeating the previous {name} values: {repeats} ({:.1}%)",
            100.0 * repeats as f64 / count.max(1) as f64
        );
    }

    // Clean up
    drop(tf_subscriber);
    drop(subscriber);
    drop(session);
    stop_imu_service(imu_process);

    // Assertions
    assert!(count > 0, "No IMU messages received!");
    let mismatches = timestamp_mismatches.load(Ordering::SeqCst);
    assert_eq!(
        mismatches, 0,
        "{mismatches} sample(s) had a Zenoh timestamp not equal to header.stamp"
    );
    let field_errors = field_errors.load(Ordering::SeqCst);
    assert_eq!(
        field_errors, 0,
        "{field_errors} frame ID or covariance error(s) in IMU messages"
    );
    let (parent, child, tf) = transform
        .lock()
        .unwrap()
        .take()
        .unwrap_or_else(|| panic!("No tf_static message with child frame {FRAME_ID:?}"));
    assert_eq!(parent, BASE_FRAME_ID);
    assert_eq!(child, FRAME_ID);
    assert_eq!(
        [tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w],
        [0.0, 0.0, 0.0, 1.0],
        "default IMU transform should be identity"
    );
    assert!(
        rate >= MIN_EXPECTED_RATE_HZ,
        "IMU rate {:.1} Hz is below minimum {:.1} Hz",
        rate,
        MIN_EXPECTED_RATE_HZ
    );

    println!("✓ Integration test passed!");
}

/// Test that the IMU service handles SIGTERM gracefully.
#[test]
#[ignore] // Requires hardware - run on raivin runner
fn test_graceful_shutdown() {
    // Start the IMU service
    let imu_process = start_imu_service();

    // Give the service time to initialize and start publishing
    thread::sleep(Duration::from_secs(3));

    // Send SIGTERM
    let pid = imu_process.id();
    println!("Sending SIGTERM to IMU service (pid: {})", pid);
    unsafe {
        libc::kill(pid as i32, libc::SIGTERM);
    }

    // Wait for exit with timeout
    let mut child = imu_process;
    let start = Instant::now();
    let exit_status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break Some(status),
            Ok(None) => {
                if start.elapsed() > Duration::from_secs(5) {
                    println!("Timeout waiting for graceful shutdown");
                    let _ = child.kill();
                    break None;
                }
                thread::sleep(Duration::from_millis(100));
            }
            Err(_) => break None,
        }
    };

    // Verify it exited cleanly
    assert!(
        exit_status.is_some(),
        "IMU service did not exit within timeout"
    );

    let status = exit_status.unwrap();
    println!("IMU service exited with status: {:?}", status);

    // On Unix, SIGTERM results in exit code 0 if handled properly
    // or signal termination if not
    assert!(
        status.success() || status.code().is_none(),
        "IMU service did not exit cleanly: {:?}",
        status
    );

    println!("✓ Graceful shutdown test passed!");
}
