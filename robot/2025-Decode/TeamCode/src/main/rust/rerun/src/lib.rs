pub mod logging;
pub mod visualizers;

use std::time::{Duration, Instant};

use jni::{
    JNIEnv,
    objects::{JClass, JDoubleArray, JString},
    sys::{JNI_FALSE, JNI_TRUE, jboolean, jdouble, jlong},
};

use rerun::external::{re_grpc_client::write::ClientConnectionState, re_types::blueprint};
use rerun::{RecordingStream, RecordingStreamBuilder};

use android_logger::Config;
use log::error;

fn init_logging() {
    android_logger::init_once(Config::default().with_max_level(log::LevelFilter::Error));
}

pub fn string_from_jni(env: &mut JNIEnv, v: &JString) -> Result<String, jni::errors::Error> {
    Ok(env.get_string(v)?.into())
}

pub fn connection_from_ptr(ptr: jlong) -> &'static mut RecordingStream {
    unsafe { (ptr as *mut RecordingStream).as_mut().unwrap() }
}

#[unsafe(no_mangle)]
#[allow(non_snake_case)]
pub extern "C" fn Java_org_firstinspires_ftc_test_RerunLogging_connect(
    mut env: JNIEnv,
    _class: JClass,
    name: JString,
    url: JString,
) -> jlong {
    init_logging();

    let name = match string_from_jni(&mut env, &name) {
        Ok(value) => value,
        Err(err) => {
            error!("rerun connect JNI failed to read name: {err}");
            return 0;
        }
    };

    let url = match string_from_jni(&mut env, &url) {
        Ok(value) => value,
        Err(err) => {
            error!("rerun connect JNI failed to read url: {err}");
            return 0;
        }
    };

    match RecordingStreamBuilder::new(name.clone()).connect_grpc_opts(url.clone()) {
        Ok(stream) => Box::into_raw(Box::new(stream)) as jlong,
        Err(err) => {
            error!("rerun connect failed for {name} -> {url}: {err}");
            0
        }
    }
}

#[unsafe(no_mangle)]
#[allow(non_snake_case)]
pub extern "C" fn Java_org_firstinspires_ftc_test_RerunLogging_save(
    mut env: JNIEnv,
    _class: JClass,
    name: JString,
    path: JString,
) -> jlong {
    let name = string_from_jni(&mut env, &name).unwrap();
    let path = string_from_jni(&mut env, &path).unwrap();
    let rec = Box::new(RecordingStreamBuilder::new(name).save(path).unwrap());

    Box::into_raw(rec) as jlong
}

#[unsafe(no_mangle)]
#[allow(non_snake_case)]
pub extern "C" fn Java_org_firstinspires_ftc_test_RerunLogging_destroy(
    _env: JNIEnv,
    _class: JClass,
    rec: jlong,
) {
    let rec = unsafe { Box::from_raw(rec as *mut RecordingStream) };
    rec.memory();
    drop(rec);
}

#[unsafe(no_mangle)]
#[allow(non_snake_case)]
pub extern "C" fn Java_org_firstinspires_ftc_test_RerunLogging_checkConnection(
    _env: JNIEnv,
    _class: JClass,
    rec: jlong,
    timeout: jdouble,
) -> jboolean {
    let rec = connection_from_ptr(rec);

    let (tx, rx) = std::sync::mpsc::channel();

    loop {
        let tx = tx.clone();
        rec.inspect_sink(move |sink| {
            sink.as_any()
                .downcast_ref::<rerun::sink::GrpcSink>()
                .map(|grpc_sink| tx.send(grpc_sink.status()).ok());
        });

        if let Ok(status) = rx.recv_timeout(Duration::from_secs(1)) {
            match status {
                ClientConnectionState::Connecting { started } => {
                    if Instant::now() - started > Duration::from_secs_f64(timeout) {
                        return JNI_FALSE;
                    }
                }
                ClientConnectionState::Connected => return JNI_TRUE,
                ClientConnectionState::Disconnected(_) => return JNI_FALSE,
            }
        } else {
            return JNI_FALSE;
        }

        std::thread::sleep(std::time::Duration::from_millis(200));
    }
}

pub fn vec_from_java_double_arr(env: &JNIEnv, arr: JDoubleArray) -> jni::errors::Result<Vec<f64>> {
    let len = env.get_array_length(&arr)? as usize;
    let mut buf = Vec::with_capacity(len);
    let ptr = buf.as_mut_ptr();

    unsafe {
        let slice = std::slice::from_raw_parts_mut(ptr, len);
        env.get_double_array_region(&arr, 0, slice)?;
        buf.set_len(buf.capacity());
    }

    Ok(buf)
}
