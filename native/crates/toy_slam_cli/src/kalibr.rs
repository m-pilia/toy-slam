//! Kalibr round trip: a recorded session → `kalibr_bagcreater` input folder,
//! and a Kalibr result → `calib/<source_key>.yaml`.

use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::Path;

use slam_core::config::{Intrinsics, import_kalibr};
use slam_core::session::Session;

/// `out/cam0/<t_ns>.png` and `out/imu0.csv` (EuRoC layout).
pub fn export(session_dir: &Path, out: &Path) -> Result<(), String> {
    let mut session = Session::open(session_dir)?;
    let cam_dir = out.join("cam0");
    fs::create_dir_all(&cam_dir).map_err(|e| format!("{}: {e}", cam_dir.display()))?;
    let mut pixels = Vec::new();
    let frames = session.frames.clone();
    for frame in &frames {
        session
            .read_frame(frame, &mut pixels)
            .map_err(|e| format!("frame {}: {e}", frame.index))?;
        let path = cam_dir.join(format!("{}.png", frame.t_ns));
        write_gray_png(&path, &pixels, session.width, session.height)?;
    }

    let imu_path = out.join("imu0.csv");
    let write_imu = || -> std::io::Result<()> {
        let mut file = BufWriter::new(File::create(&imu_path)?);
        writeln!(file, "timestamp,omega_x,omega_y,omega_z,alpha_x,alpha_y,alpha_z")?;
        for sample in &session.imu {
            let [gx, gy, gz] = sample.gyr;
            let [ax, ay, az] = sample.acc;
            writeln!(file, "{},{gx},{gy},{gz},{ax},{ay},{az}", sample.t_ns)?;
        }
        file.flush()
    };
    write_imu().map_err(|e| format!("{}: {e}", imu_path.display()))?;
    println!(
        "wrote {} images and {} IMU samples to {}",
        frames.len(),
        session.imu.len(),
        out.display()
    );
    Ok(())
}

pub fn import(camchain: &Path, source_key: &str, out_dir: &Path) -> Result<(), String> {
    let text = fs::read_to_string(camchain).map_err(|e| format!("{}: {e}", camchain.display()))?;
    let calibration = import_kalibr(&text)?;
    if (calibration.width, calibration.height) != (640, 480) {
        eprintln!(
            "warning: resolution {}×{}, the app streams 640×480",
            calibration.width, calibration.height
        );
    }
    if calibration.extrinsic.is_none() {
        eprintln!("warning: no T_cam_imu (camera-only calibration); the app uses the IMU mount settings");
    }
    fs::create_dir_all(out_dir).map_err(|e| format!("{}: {e}", out_dir.display()))?;
    let path = out_dir.join(format!("{source_key}.yaml"));
    fs::write(&path, calibration.to_yaml(source_key)).map_err(|e| format!("{}: {e}", path.display()))?;
    let model = match calibration.intrinsics {
        Intrinsics::Pinhole { .. } => "PINHOLE",
        Intrinsics::KannalaBrandt { .. } => "KANNALA_BRANDT",
    };
    println!(
        "wrote {} ({model}, td {:?} s)\ninstall: adb push {} /sdcard/Android/data/toyslam.slam/files/calib/",
        path.display(),
        calibration.td_s,
        path.display()
    );
    Ok(())
}

fn write_gray_png(path: &Path, pixels: &[u8], width: usize, height: usize) -> Result<(), String> {
    let error = |e: &dyn std::fmt::Display| format!("{}: {e}", path.display());
    let file = File::create(path).map_err(|e| error(&e))?;
    let mut encoder = png::Encoder::new(BufWriter::new(file), width as u32, height as u32);
    encoder.set_color(png::ColorType::Grayscale);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header().map_err(|e| error(&e))?;
    writer.write_image_data(pixels).map_err(|e| error(&e))?;
    writer.finish().map_err(|e| error(&e))
}
