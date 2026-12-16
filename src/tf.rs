// Copyright 2025 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! Static transform from the base frame to the IMU frame.

use crate::args::Args;
use edgefirst_schemas::{
    builtin_interfaces::Time,
    cdr::CdrError,
    geometry_msgs::{Quaternion, Transform, TransformStamped, Vector3},
};
use std::fmt;

/// Zenoh key the static transform is published on.
pub const TOPIC: &str = "tf_static";

/// Schema name of the published message.
pub const SCHEMA: &str = "geometry_msgs/msg/TransformStamped";

/// Reasons a configured transform is rejected.
#[derive(Debug, Clone, PartialEq)]
pub enum TransformError {
    /// A frame ID is empty.
    EmptyFrameId,
    /// The parent and child frames are the same frame.
    SameFrame(String),
    /// A translation component is NaN or infinite.
    InvalidTranslation([f64; 3]),
    /// The rotation is not finite or has zero length.
    InvalidRotation([f64; 4]),
}

impl fmt::Display for TransformError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyFrameId => write!(f, "frame IDs must not be empty"),
            Self::SameFrame(id) => write!(f, "base and IMU frames are both {id:?}"),
            Self::InvalidTranslation(v) => write!(f, "translation {v:?} is not finite"),
            Self::InvalidRotation(q) => {
                write!(f, "rotation {q:?} is not a finite non-zero quaternion")
            }
        }
    }
}

impl std::error::Error for TransformError {}

/// The transform from `parent` to `child`, with a unit rotation.
#[derive(Debug, Clone, PartialEq)]
pub struct StaticTransform {
    pub parent: String,
    pub child: String,
    pub translation: Vector3,
    pub rotation: Quaternion,
}

impl StaticTransform {
    /// Build the transform from `BASE_FRAME_ID` to `FRAME_ID`.
    ///
    /// The rotation is normalized.
    ///
    /// # Errors
    ///
    /// Returns a [`TransformError`] if a frame ID is empty, both frame IDs are
    /// equal, the translation is not finite, or the rotation is not finite or
    /// has zero length.
    pub fn from_args(args: &Args) -> Result<Self, TransformError> {
        Self::new(
            &args.base_frame_id,
            &args.frame_id,
            [args.tf_vec[0], args.tf_vec[1], args.tf_vec[2]],
            [
                args.tf_quat[0],
                args.tf_quat[1],
                args.tf_quat[2],
                args.tf_quat[3],
            ],
        )
    }

    /// Build the transform from `parent` to `child`.
    ///
    /// `translation` is x y z in meters and `rotation` is the quaternion
    /// x y z w, which is normalized.
    ///
    /// # Errors
    ///
    /// As for [`StaticTransform::from_args`].
    pub fn new(
        parent: &str,
        child: &str,
        translation: [f64; 3],
        rotation: [f64; 4],
    ) -> Result<Self, TransformError> {
        if parent.is_empty() || child.is_empty() {
            return Err(TransformError::EmptyFrameId);
        }
        if parent == child {
            return Err(TransformError::SameFrame(parent.to_string()));
        }
        if !translation.iter().all(|v| v.is_finite()) {
            return Err(TransformError::InvalidTranslation(translation));
        }
        let norm = rotation.iter().map(|v| v * v).sum::<f64>().sqrt();
        if !norm.is_finite() || norm == 0.0 {
            return Err(TransformError::InvalidRotation(rotation));
        }
        let [x, y, z] = translation;
        let [qx, qy, qz, qw] = rotation.map(|v| v / norm);
        Ok(Self {
            parent: parent.to_string(),
            child: child.to_string(),
            translation: Vector3 { x, y, z },
            rotation: Quaternion {
                x: qx,
                y: qy,
                z: qz,
                w: qw,
            },
        })
    }

    /// Encode the transform as a CDR `TransformStamped` stamped with `stamp`.
    pub fn encode(&self, stamp: Time) -> Result<Vec<u8>, CdrError> {
        let mut buf = Vec::new();
        TransformStamped::builder()
            .stamp(stamp)
            .frame_id(self.parent.as_str())
            .child_frame_id(self.child.as_str())
            .transform(Transform {
                translation: self.translation,
                rotation: self.rotation,
            })
            .encode_into_vec(&mut buf)?;
        Ok(buf)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use clap::Parser;

    const IDENTITY: [f64; 4] = [0.0, 0.0, 0.0, 1.0];

    #[test]
    fn default_args_give_identity_from_base_link_to_imu_link() {
        let tf = StaticTransform::from_args(&Args::parse_from(["edgefirst-imu"])).unwrap();
        assert_eq!(tf.parent, "base_link");
        assert_eq!(tf.child, "imu_link");
        assert_eq!(
            tf.translation,
            Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0
            }
        );
        assert_eq!(
            tf.rotation,
            Quaternion {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 1.0
            }
        );
    }

    #[test]
    fn rotation_is_normalized() {
        let tf = StaticTransform::new("a", "b", [0.0; 3], [0.0, 0.0, 2.0, 2.0]).unwrap();
        let half = std::f64::consts::FRAC_1_SQRT_2;
        assert!((tf.rotation.z - half).abs() < 1e-12);
        assert!((tf.rotation.w - half).abs() < 1e-12);
    }

    #[test]
    fn invalid_transforms_are_rejected() {
        let ok = [0.0; 3];
        assert_eq!(
            StaticTransform::new("", "imu_link", ok, IDENTITY),
            Err(TransformError::EmptyFrameId)
        );
        assert_eq!(
            StaticTransform::new("base_link", "", ok, IDENTITY),
            Err(TransformError::EmptyFrameId)
        );
        assert_eq!(
            StaticTransform::new("base_link", "base_link", ok, IDENTITY),
            Err(TransformError::SameFrame("base_link".into()))
        );
        assert!(matches!(
            StaticTransform::new("a", "b", [0.0, f64::NAN, 0.0], IDENTITY),
            Err(TransformError::InvalidTranslation(_))
        ));
        assert!(matches!(
            StaticTransform::new("a", "b", ok, [0.0; 4]),
            Err(TransformError::InvalidRotation(_))
        ));
        assert!(matches!(
            StaticTransform::new("a", "b", ok, [0.0, 0.0, f64::INFINITY, 1.0]),
            Err(TransformError::InvalidRotation(_))
        ));
    }

    #[test]
    fn encoded_transform_decodes_to_the_same_values() {
        let tf = StaticTransform::new("base_link", "imu_link", [0.1, -0.2, 0.3], IDENTITY).unwrap();
        let stamp = Time {
            sec: 1_790_355_803,
            nanosec: 42,
        };
        let cdr = tf.encode(stamp).expect("encode");
        let decoded = TransformStamped::from_cdr(cdr).expect("decode");
        assert_eq!(decoded.stamp(), stamp);
        assert_eq!(decoded.frame_id(), "base_link");
        assert_eq!(decoded.child_frame_id(), "imu_link");
        assert_eq!(decoded.transform().translation, tf.translation);
        assert_eq!(decoded.transform().rotation, tf.rotation);
    }
}
