use std::{f32::consts::PI, sync::LazyLock, time::SystemTime};

use euler::Quat;
use rerun::{
    Angle, Color, Cylinders3D, Ellipsoids3D, Quaternion, RecordingStream, RotationAxisAngle, Vec3D,
    components::PoseTranslation3D, external::glam::EulerRot,
};

use crate::visualizers::{ArtifactColor, RobotOrigin, euler_to_quaternion};

pub fn update_field_visualization(
    ඞ: &mut RecordingStream,
    artifacts: &Vec<(f32, f32, f32, ArtifactColor)>,
) {
    ඞ.log(
        "field/artifacts",
        &Ellipsoids3D::from_centers_and_radii(
            artifacts
                .iter()
                .map(|artifact| PoseTranslation3D(Vec3D([artifact.0, artifact.1, artifact.2]))),
            [0.06225].repeat(artifacts.len()),
        )
        .with_colors(artifacts.iter().map(|artifact| match (artifact.3) {
            ArtifactColor::Purple => Color::from_rgb(150, 44, 187),
            ArtifactColor::Green => Color::from_rgb(41, 164, 65),
            _ => Color::from_rgb(255, 255, 0),
        })),
    );
}
