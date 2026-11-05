use std::{f32::consts::PI, sync::LazyLock, time::SystemTime};

use euler::Quat;
use rerun::{
    Angle, Cylinders3D, Quaternion, RecordingStream, RotationAxisAngle, external::glam::EulerRot,
};

use crate::visualizers::{RobotOrigin, euler_to_quaternion};

static mut PREVIOUS_ROT: f32 = 0.0;

pub fn update_intake_visualization(ඞ: &mut RecordingStream, origin: &RobotOrigin, rpm: f32) {
    let dt = 0.03;

    unsafe {
        PREVIOUS_ROT += rpm / 60.0 * 2.8 * PI * dt;
    }

    ඞ.log(
        "intake",
        &Cylinders3D::from_lengths_and_radii([0.3], [0.08])
            .with_quaternions([euler_to_quaternion(
                PI / 2.0,
                unsafe { PREVIOUS_ROT },
                origin.rot - PI / 2.0,
            )])
            .with_centers([[
                origin.x - 0.2 * origin.rot.sin(),
                origin.y + 0.2 * origin.rot.cos(),
                origin.z + 0.0,
            ]]),
    );
}
