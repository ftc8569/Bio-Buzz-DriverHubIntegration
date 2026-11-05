use euler::{Quat, Vec3};
use quaternion::euler_angles;
use rerun::{Boxes3D, Quaternion, RecordingStream};

pub mod field;
pub mod intake;

pub struct RobotOrigin {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub rot: f32,
}

#[derive(Debug)]
pub enum ArtifactColor {
    Purple,
    Green,
}

impl TryFrom<u32> for ArtifactColor {
    type Error = ();

    fn try_from(e: u32) -> Result<Self, Self::Error> {
        match e {
            0 => Ok(ArtifactColor::Purple),
            1 => Ok(ArtifactColor::Green),
            _ => Err(()),
        }
    }
}

pub fn euler_to_quaternion(x: f32, y: f32, z: f32) -> Quaternion {
    let quat = euler_angles(x, y, z);

    return Quaternion::from_wxyz([quat.0, quat.1[0], quat.1[1], quat.1[2]]);
}

pub fn visualize_field(ඞ: &mut RecordingStream) {
    ඞ.log(
        "field/boundaries",
        &[Boxes3D::from_centers_and_sizes(
            [[0.0, 0.0, 0.1]],
            [[3.6575, 3.6575, 0.2]],
        )],
    );
}
