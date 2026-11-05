use std::f32::consts::PI;

use jni::{
    JNIEnv,
    objects::{JClass, JDoubleArray},
    sys::jlong,
};
use rerun::{Arrows3D, Boxes3D, Vec3D};

use crate::{
    connection_from_ptr, vec_from_java_double_arr,
    visualizers::{
        ArtifactColor, RobotOrigin, euler_to_quaternion, field::update_field_visualization,
        intake::update_intake_visualization, visualize_field,
    },
};

#[unsafe(no_mangle)]
#[allow(non_snake_case)]
pub extern "C" fn Java_org_firstinspires_ftc_test_RerunLogging_logState(
    env: JNIEnv,
    _class: JClass,
    connection: jlong,
    data: JDoubleArray,
) {
    let mut ඞ = connection_from_ptr(connection);

    // Copy Java double[] into a Rust Vec<f64>
    let values: Vec<f32> = vec_from_java_double_arr(&env, data)
        .unwrap()
        .iter()
        .map(|val| *val as f32)
        .collect();

    // Index mapping must match the Kotlin serializer
    let timestamp = values[0];
    let px = values[1];
    let py = values[2];
    let pz = values[3];
    let prot = values[4];
    let fl = values[5];
    let fr = values[6];
    let bl = values[7];
    let br = values[8];
    let intake_rpm = values[9];
    let artifact_count = values[10] as usize;
    let artifact_data: Vec<(f32, f32, f32, ArtifactColor)> = values[11..(11 + artifact_count)]
        .chunks(4)
        .map(|raw_data| {
            (
                raw_data[0],
                raw_data[1],
                raw_data[2],
                ArtifactColor::try_from(raw_data[3] as u32).unwrap(),
            )
        })
        .collect();

    let origin = RobotOrigin {
        x: px,
        y: py,
        z: pz,
        rot: prot,
    };

    ඞ.set_time("state time", std::time::Duration::from_secs_f32(timestamp));

    visualize_field(ඞ);

    update_field_visualization(ඞ, &artifact_data);

    // --- Log values to Rerun ---

    // ඞ.log(
    //     "robot/flywheel_speed",
    //     &rerun::Scalars::single(flywheel_speed),
    // )
    // .unwrap();
    // ඞ.log("robot/intake_flap", &rerun::Scalars::single(intake_flap))
    //     .unwrap();
    // ඞ.log(
    //     "robot/intake_roller",
    //     &rerun::Scalars::single(intake_roller),
    // )
    // .unwrap();

    ඞ.log("robot/px", &rerun::Scalars::single(px)).unwrap();
    ඞ.log("robot/py", &rerun::Scalars::single(py)).unwrap();
    ඞ.log("robot/theta", &rerun::Scalars::single(prot)).unwrap();

    // log motor powers
    ඞ.log("inputs/fl", &rerun::Scalars::single(fl)).unwrap();
    ඞ.log("inputs/fr", &rerun::Scalars::single(fr)).unwrap();
    ඞ.log("inputs/bl", &rerun::Scalars::single(bl)).unwrap();
    ඞ.log("inputs/br", &rerun::Scalars::single(br)).unwrap();

    // ඞ.log("robot/vx", &rerun::Scalars::single(vx)).unwrap();
    // ඞ.log("robot/vy", &rerun::Scalars::single(vy)).unwrap();
    // ඞ.log("robot/omega", &rerun::Scalars::single(vrot))
    //     .unwrap();

    // Pose arrow (direction from rotation)
    let pose_vectors = vec![Vec3D::new(
        (prot + PI).sin() * 0.2,
        -(prot + PI).cos() * 0.2,
        0.0,
    )];
    let pose_origins = vec![Vec3D::new(origin.x, origin.y, origin.z)];
    let pose_arrows = Arrows3D::from_vectors(pose_vectors).with_origins(pose_origins.clone());
    let pose_box =
        Boxes3D::from_centers_and_sizes(pose_origins, vec![Vec3D::new(0.41, 0.41, 0.41)])
            .with_quaternions([euler_to_quaternion(0.0, 0.0, origin.rot)]);
    ඞ.log("robot/pose", &pose_arrows).expect("log pose");
    ඞ.log("robot/pose_box", &pose_box).expect("log pose box");

    // motor power vectors
    let fl_base_rot = prot + (PI * 0.25);
    let fr_base_rot = prot - (PI * 0.25);
    let bl_base_rot = prot + (PI * 0.75);
    let br_base_rot = prot - (PI * 0.75);
    let arrows = Arrows3D::from_vectors(vec![
        Vec3D::new(
            (prot + PI / 4.0).cos() * fl * 0.5,
            (prot + PI / 4.0).sin() * fl * 0.5,
            0.0,
        ),
        Vec3D::new(
            (prot - PI / 4.0).cos() * -fr * 0.5,
            (prot - PI / 4.0).sin() * -fr * 0.5,
            0.0,
        ),
        Vec3D::new(
            (prot - PI / 4.0).cos() * -bl * 0.5,
            (prot - PI / 4.0).sin() * -bl * 0.5,
            0.0,
        ),
        Vec3D::new(
            (prot + PI / 4.0).cos() * br * 0.5,
            (prot + PI / 4.0).sin() * br * 0.5,
            0.0,
        ),
    ])
    .with_origins(vec![
        Vec3D::new(
            (-fl_base_rot).sin() * 0.15 + px,
            (-fl_base_rot).cos() * 0.15 + py,
            0.0,
        ),
        Vec3D::new(
            (-fr_base_rot).sin() * 0.15 + px,
            (-fr_base_rot).cos() * 0.15 + py,
            0.0,
        ),
        Vec3D::new(
            (-bl_base_rot).sin() * 0.15 + px,
            (-bl_base_rot).cos() * 0.15 + py,
            0.0,
        ),
        Vec3D::new(
            (-br_base_rot).sin() * 0.15 + px,
            (-br_base_rot).cos() * 0.15 + py,
            0.0,
        ),
    ]);
    ඞ.log("inputs/powers", &arrows).expect("log power vectors");

    update_intake_visualization(ඞ, &origin, intake_rpm);

    // // Velocity arrow (direction = velocity vector)
    // let vel_vectors = vec![Vec3D::new(vx, vy, 0.0)];
    // let vel_origins = vec![Vec3D::new(px, py, 0.0)];
    // let vel_arrows = Arrows3D::from_vectors(vel_vectors).with_origins(vel_origins);
    // ඞ.log("robot/velocity", &vel_arrows)
    //     .expect("log velocity");

    // // Acceleration arrow
    // let acc_vectors = vec![Vec3D::new(ax, ay, 0.0)];
    // let acc_origins = vec![Vec3D::new(px, py, 0.0)];
    // let acc_arrows = Arrows3D::from_vectors(acc_vectors).with_origins(acc_origins);
    // ඞ.log("robot/acceleration", &acc_arrows)
    //     .expect("log acceleration");
}
