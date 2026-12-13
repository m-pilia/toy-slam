//! Camera calibrations (toy_slam's own file format, Kalibr import, Camera2
//! factory intrinsics), the IMU mount, and the VINS-format run configuration.

use std::fmt::Write as _;

use yaml_rust2::{Yaml, YamlLoader};

/// Axes of the camera frame: x right, y down, z forward in the sensor image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axis {
    PosX,
    NegX,
    PosY,
    NegY,
    PosZ,
    NegZ,
}

impl Axis {
    pub const ALL: [Axis; 6] = [
        Axis::PosX,
        Axis::NegX,
        Axis::PosY,
        Axis::NegY,
        Axis::PosZ,
        Axis::NegZ,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Axis::PosX => "+x",
            Axis::NegX => "-x",
            Axis::PosY => "+y",
            Axis::NegY => "-y",
            Axis::PosZ => "+z",
            Axis::NegZ => "-z",
        }
    }

    pub fn parse(name: &str) -> Option<Axis> {
        Axis::ALL.into_iter().find(|axis| axis.name() == name)
    }

    fn vector(self) -> [f64; 3] {
        match self {
            Axis::PosX => [1.0, 0.0, 0.0],
            Axis::NegX => [-1.0, 0.0, 0.0],
            Axis::PosY => [0.0, 1.0, 0.0],
            Axis::NegY => [0.0, -1.0, 0.0],
            Axis::PosZ => [0.0, 0.0, 1.0],
            Axis::NegZ => [0.0, 0.0, -1.0],
        }
    }
}

/// Camera pose in the IMU frame (VINS `extrinsicRotation/Translation`):
/// `p_imu = r_ic · p_cam + t_ic`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Extrinsic {
    pub r_ic: [[f64; 3]; 3],
    pub t_ic: [f64; 3],
}

/// How the IMU breakout sits relative to the camera, from the settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuMount {
    /// Camera axis the IMU +X axis points along.
    pub imu_x: Axis,
    pub imu_y: Axis,
    /// Camera position in the IMU frame.
    pub camera_in_imu_cm: [f64; 3],
}

impl ImuMount {
    pub fn extrinsic(&self) -> Result<Extrinsic, String> {
        let x = self.imu_x.vector();
        let y = self.imu_y.vector();
        if dot(x, y) != 0.0 {
            return Err(format!(
                "IMU axes along camera {} and {} are not orthogonal",
                self.imu_x.name(),
                self.imu_y.name()
            ));
        }
        let z = cross(x, y);
        // Rows: the IMU axes in camera coordinates, so r_ic maps camera
        // vectors to IMU coordinates.
        Ok(Extrinsic {
            r_ic: [x, y, z],
            t_ic: self.camera_in_imu_cm.map(|cm| cm / 100.0),
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Intrinsics {
    /// camodocal PINHOLE, radial-tangential distortion.
    Pinhole {
        fx: f64,
        fy: f64,
        cx: f64,
        cy: f64,
        k1: f64,
        k2: f64,
        p1: f64,
        p2: f64,
    },
    /// camodocal KANNALA_BRANDT (Kalibr pinhole-equi).
    KannalaBrandt {
        mu: f64,
        mv: f64,
        u0: f64,
        v0: f64,
        k2: f64,
        k3: f64,
        k4: f64,
        k5: f64,
    },
}

impl Intrinsics {
    pub fn model_type(&self) -> &'static str {
        match self {
            Intrinsics::Pinhole { .. } => "PINHOLE",
            Intrinsics::KannalaBrandt { .. } => "KANNALA_BRANDT",
        }
    }

    /// Focal lengths and principal point, for drawing a pinhole frustum.
    pub fn pinhole_approximation(&self) -> [f64; 4] {
        match *self {
            Intrinsics::Pinhole { fx, fy, cx, cy, .. } => [fx, fy, cx, cy],
            Intrinsics::KannalaBrandt { mu, mv, u0, v0, .. } => [mu, mv, u0, v0],
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibrationOrigin {
    Kalibr,
    Factory,
}

impl CalibrationOrigin {
    pub fn name(self) -> &'static str {
        match self {
            CalibrationOrigin::Kalibr => "kalibr",
            CalibrationOrigin::Factory => "factory",
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Calibration {
    pub origin: CalibrationOrigin,
    pub width: u32,
    pub height: u32,
    pub intrinsics: Intrinsics,
    pub extrinsic: Option<Extrinsic>,
    /// VINS `td`: t_imu = t_cam + td.
    pub td_s: Option<f64>,
}

impl Calibration {
    /// `calib/<source_key>.yaml`.
    pub fn to_yaml(&self, source_key: &str) -> String {
        let mut out = String::new();
        writeln!(out, "# toy_slam camera calibration").unwrap();
        writeln!(out, "source_key: {source_key}").unwrap();
        writeln!(out, "origin: {}", self.origin.name()).unwrap();
        writeln!(out, "model_type: {}", self.intrinsics.model_type()).unwrap();
        writeln!(out, "image_width: {}", self.width).unwrap();
        writeln!(out, "image_height: {}", self.height).unwrap();
        let (intrinsics, distortion) = match self.intrinsics {
            Intrinsics::Pinhole {
                fx,
                fy,
                cx,
                cy,
                k1,
                k2,
                p1,
                p2,
            } => ([fx, fy, cx, cy], [k1, k2, p1, p2]),
            Intrinsics::KannalaBrandt {
                mu,
                mv,
                u0,
                v0,
                k2,
                k3,
                k4,
                k5,
            } => ([mu, mv, u0, v0], [k2, k3, k4, k5]),
        };
        writeln!(
            out,
            "# PINHOLE: [fx, fy, cx, cy]; KANNALA_BRANDT: [mu, mv, u0, v0]"
        )
        .unwrap();
        writeln!(out, "intrinsics: {}", list(&intrinsics)).unwrap();
        writeln!(
            out,
            "# PINHOLE: [k1, k2, p1, p2]; KANNALA_BRANDT: [k2, k3, k4, k5]"
        )
        .unwrap();
        writeln!(out, "distortion: {}", list(&distortion)).unwrap();
        if let Some(extrinsic) = &self.extrinsic {
            writeln!(
                out,
                "# Camera in IMU frame: p_imu = R_ic p_cam + t_ic (row-major)"
            )
            .unwrap();
            writeln!(out, "R_ic: {}", list(extrinsic.r_ic.as_flattened())).unwrap();
            writeln!(out, "t_ic: {}", list(&extrinsic.t_ic)).unwrap();
        }
        if let Some(td) = self.td_s {
            writeln!(out, "# t_imu = t_cam + td").unwrap();
            writeln!(out, "td: {td}").unwrap();
        }
        out
    }

    pub fn from_yaml(text: &str) -> Result<Self, String> {
        let doc = load_yaml(text)?;
        let origin = match doc["origin"].as_str() {
            Some("kalibr") => CalibrationOrigin::Kalibr,
            Some("factory") => CalibrationOrigin::Factory,
            other => return Err(format!("unknown origin {other:?}")),
        };
        let intrinsics = numbers::<4>(&doc["intrinsics"], "intrinsics")?;
        let distortion = numbers::<4>(&doc["distortion"], "distortion")?;
        let [a, b, c, d] = intrinsics;
        let [e, f, g, h] = distortion;
        let intrinsics = match doc["model_type"].as_str() {
            Some("PINHOLE") => Intrinsics::Pinhole {
                fx: a,
                fy: b,
                cx: c,
                cy: d,
                k1: e,
                k2: f,
                p1: g,
                p2: h,
            },
            Some("KANNALA_BRANDT") => Intrinsics::KannalaBrandt {
                mu: a,
                mv: b,
                u0: c,
                v0: d,
                k2: e,
                k3: f,
                k4: g,
                k5: h,
            },
            other => return Err(format!("unknown model_type {other:?}")),
        };
        let extrinsic = if doc["R_ic"].is_badvalue() {
            None
        } else {
            let r = numbers::<9>(&doc["R_ic"], "R_ic")?;
            Some(Extrinsic {
                r_ic: [[r[0], r[1], r[2]], [r[3], r[4], r[5]], [r[6], r[7], r[8]]],
                t_ic: numbers::<3>(&doc["t_ic"], "t_ic")?,
            })
        };
        let td_s = if doc["td"].is_badvalue() {
            None
        } else {
            Some(number(&doc["td"]).ok_or("td is not a number")?)
        };
        Ok(Self {
            origin,
            width: integer(&doc["image_width"], "image_width")?,
            height: integer(&doc["image_height"], "image_height")?,
            intrinsics,
            extrinsic,
            td_s,
        })
    }
}

/// Region of the calibration's pixel coordinates that the stream shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CropRect {
    pub left: f64,
    pub top: f64,
    pub width: f64,
    pub height: f64,
}

pub struct FactoryIntrinsics {
    pub calibration: Calibration,
    /// Set when the dropped k3 is large enough to matter.
    pub warning: Option<String>,
}

const MAX_IGNORED_K3: f64 = 0.05;

/// Camera2 `LENS_INTRINSIC_CALIBRATION` `[fx, fy, cx, cy, s]` and
/// `LENS_DISTORTION` `[k1, k2, k3, p1, p2]`, both in pre-correction
/// active-array pixels, mapped to a stream of `stream_size` that shows `crop`
/// of that array. camodocal PINHOLE has no k3, so it is dropped.
pub fn factory_intrinsics(
    intrinsic: [f64; 5],
    distortion: [f64; 5],
    crop: CropRect,
    stream_size: (u32, u32),
) -> FactoryIntrinsics {
    let [fx, fy, cx, cy, _skew] = intrinsic;
    let [k1, k2, k3, p1, p2] = distortion;
    let scale_x = f64::from(stream_size.0) / crop.width;
    let scale_y = f64::from(stream_size.1) / crop.height;
    let warning = (k3.abs() > MAX_IGNORED_K3).then(|| format!("factory distortion k3 = {k3} is dropped"));
    FactoryIntrinsics {
        calibration: Calibration {
            origin: CalibrationOrigin::Factory,
            width: stream_size.0,
            height: stream_size.1,
            intrinsics: Intrinsics::Pinhole {
                fx: fx * scale_x,
                fy: fy * scale_y,
                cx: (cx - crop.left) * scale_x,
                cy: (cy - crop.top) * scale_y,
                k1,
                k2,
                p1,
                p2,
            },
            extrinsic: None,
            td_s: None,
        },
        warning,
    }
}

/// `cam0` of a Kalibr `camchain-imucam.yaml` (or `camchain.yaml`, without
/// extrinsic and time shift).
pub fn import_kalibr(text: &str) -> Result<Calibration, String> {
    let doc = load_yaml(text)?;
    let cam = &doc["cam0"];
    if cam.is_badvalue() {
        return Err("no cam0".into());
    }
    if cam["camera_model"].as_str() != Some("pinhole") {
        return Err(format!(
            "unsupported camera_model {:?}",
            cam["camera_model"].as_str()
        ));
    }
    let [fu, fv, pu, pv] = numbers::<4>(&cam["intrinsics"], "intrinsics")?;
    let intrinsics = match cam["distortion_model"].as_str() {
        Some("radtan") => {
            let [k1, k2, r1, r2] = numbers::<4>(&cam["distortion_coeffs"], "distortion_coeffs")?;
            Intrinsics::Pinhole {
                fx: fu,
                fy: fv,
                cx: pu,
                cy: pv,
                k1,
                k2,
                p1: r1,
                p2: r2,
            }
        }
        Some("equidistant") => {
            let [k1, k2, k3, k4] = numbers::<4>(&cam["distortion_coeffs"], "distortion_coeffs")?;
            Intrinsics::KannalaBrandt {
                mu: fu,
                mv: fv,
                u0: pu,
                v0: pv,
                k2: k1,
                k3: k2,
                k4: k3,
                k5: k4,
            }
        }
        other => return Err(format!("unsupported distortion_model {other:?}")),
    };
    let [width, height] = numbers::<2>(&cam["resolution"], "resolution")?;

    let extrinsic = match cam["T_cam_imu"].as_vec() {
        None => None,
        Some(rows) => {
            if rows.len() != 4 {
                return Err("T_cam_imu must have 4 rows".into());
            }
            let rows = rows
                .iter()
                .map(|row| numbers::<4>(row, "T_cam_imu"))
                .collect::<Result<Vec<_>, _>>()?;
            // T_cam_imu maps IMU points into the camera frame; VINS wants the
            // inverse.
            let r = |i: usize, j: usize| rows[i][j];
            let t = [rows[0][3], rows[1][3], rows[2][3]];
            let r_ic: [[f64; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|j| r(j, i)));
            let t_ic = std::array::from_fn(|i| -(0..3).map(|j| r_ic[i][j] * t[j]).sum::<f64>());
            Some(Extrinsic { r_ic, t_ic })
        }
    };
    // Kalibr: t_imu = t_cam + timeshift_cam_imu, the same convention as VINS td.
    let td_s = number(&cam["timeshift_cam_imu"]);
    Ok(Calibration {
        origin: CalibrationOrigin::Kalibr,
        width: width as u32,
        height: height as u32,
        intrinsics,
        extrinsic,
        td_s,
    })
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuNoise {
    pub acc_n: f64,
    pub gyr_n: f64,
    pub acc_w: f64,
    pub gyr_w: f64,
    pub g_norm: f64,
}

impl Default for ImuNoise {
    /// MPU6050 starting point.
    fn default() -> Self {
        Self {
            acc_n: 0.1,
            gyr_n: 0.01,
            acc_w: 0.001,
            gyr_w: 1.0e-4,
            g_norm: 9.81,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VinsSettings {
    pub freq: u32,
    pub max_cnt: u32,
    pub min_dist: u32,
    pub loop_closure: bool,
    pub estimate_td: bool,
    pub rolling_shutter: bool,
    pub max_solver_time_s: f64,
    pub max_num_iterations: u32,
    pub keyframe_parallax: f64,
    pub imu_noise: ImuNoise,
}

impl Default for VinsSettings {
    fn default() -> Self {
        Self {
            freq: 10,
            max_cnt: 150,
            min_dist: 25,
            loop_closure: true,
            estimate_td: true,
            rolling_shutter: true,
            max_solver_time_s: 0.06,
            max_num_iterations: 8,
            keyframe_parallax: 10.0,
            imu_noise: ImuNoise::default(),
        }
    }
}

/// The YAML that VINS reads with `cv::FileStorage`. The extrinsic comes from
/// the calibration if it has one, else from the IMU mount.
pub fn run_config_yaml(
    calibration: &Calibration,
    mount: &ImuMount,
    settings: &VinsSettings,
    rolling_shutter_tr_s: f64,
) -> Result<String, String> {
    let extrinsic = match calibration.extrinsic {
        Some(extrinsic) => extrinsic,
        None => mount.extrinsic()?,
    };
    let mut out = String::from("%YAML:1.0\n");
    let mut line = |text: String| {
        out.push_str(&text);
        out.push('\n');
    };
    line(format!("model_type: {}", calibration.intrinsics.model_type()));
    line("camera_name: camera".into());
    line(format!("image_width: {}", calibration.width));
    line(format!("image_height: {}", calibration.height));
    match calibration.intrinsics {
        Intrinsics::Pinhole {
            fx,
            fy,
            cx,
            cy,
            k1,
            k2,
            p1,
            p2,
        } => {
            line("distortion_parameters:".into());
            for (key, value) in [("k1", k1), ("k2", k2), ("p1", p1), ("p2", p2)] {
                line(format!("   {key}: {}", real(value)));
            }
            line("projection_parameters:".into());
            for (key, value) in [("fx", fx), ("fy", fy), ("cx", cx), ("cy", cy)] {
                line(format!("   {key}: {}", real(value)));
            }
        }
        Intrinsics::KannalaBrandt {
            mu,
            mv,
            u0,
            v0,
            k2,
            k3,
            k4,
            k5,
        } => {
            line("projection_parameters:".into());
            for (key, value) in [
                ("k2", k2),
                ("k3", k3),
                ("k4", k4),
                ("k5", k5),
                ("mu", mu),
                ("mv", mv),
                ("u0", u0),
                ("v0", v0),
            ] {
                line(format!("   {key}: {}", real(value)));
            }
        }
    }
    line("estimate_extrinsic: 1".into());
    line(opencv_matrix(
        "extrinsicRotation",
        3,
        3,
        extrinsic.r_ic.as_flattened(),
    ));
    line(opencv_matrix("extrinsicTranslation", 3, 1, &extrinsic.t_ic));
    line(format!("max_cnt: {}", settings.max_cnt));
    line(format!("min_dist: {}", settings.min_dist));
    line(format!("freq: {}", settings.freq));
    line("F_threshold: 1.0".into());
    line("show_track: 0".into());
    line("equalize: 1".into());
    line("fisheye: 0".into());
    line(format!("max_solver_time: {}", real(settings.max_solver_time_s)));
    line(format!("max_num_iterations: {}", settings.max_num_iterations));
    line(format!("keyframe_parallax: {}", real(settings.keyframe_parallax)));
    let noise = settings.imu_noise;
    line(format!("acc_n: {}", real(noise.acc_n)));
    line(format!("gyr_n: {}", real(noise.gyr_n)));
    line(format!("acc_w: {}", real(noise.acc_w)));
    line(format!("gyr_w: {}", real(noise.gyr_w)));
    line(format!("g_norm: {}", real(noise.g_norm)));
    line(format!("loop_closure: {}", u8::from(settings.loop_closure)));
    line("load_previous_pose_graph: 0".into());
    line("fast_relocalization: 0".into());
    line(format!("estimate_td: {}", u8::from(settings.estimate_td)));
    line(format!("td: {}", real(calibration.td_s.unwrap_or(0.0))));
    line(format!("rolling_shutter: {}", u8::from(settings.rolling_shutter)));
    line(format!("rolling_shutter_tr: {}", real(rolling_shutter_tr_s)));
    Ok(out)
}

/// Always with a decimal point or exponent: `cv::FileStorage` reads `1` as an
/// integer, which VINS would then truncate where it expects a real.
fn real(value: f64) -> String {
    let text = format!("{value:?}");
    if text.contains(['.', 'e', 'E']) || !value.is_finite() {
        text
    } else {
        format!("{text}.0")
    }
}

fn opencv_matrix(name: &str, rows: usize, cols: usize, data: &[f64]) -> String {
    let data = data
        .iter()
        .map(|&value| real(value))
        .collect::<Vec<_>>()
        .join(", ");
    format!("{name}: !!opencv-matrix\n   rows: {rows}\n   cols: {cols}\n   dt: d\n   data: [{data}]")
}

fn list(values: &[f64]) -> String {
    let items = values
        .iter()
        .map(|&value| real(value))
        .collect::<Vec<_>>()
        .join(", ");
    format!("[{items}]")
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Parses YAML, also OpenCV's, whose `%YAML:1.0` directive is not standard.
pub fn load_yaml(text: &str) -> Result<Yaml, String> {
    let text = text.strip_prefix("%YAML:1.0").unwrap_or(text);
    let mut docs = YamlLoader::load_from_str(text).map_err(|error| error.to_string())?;
    if docs.is_empty() {
        return Err("empty YAML".into());
    }
    Ok(docs.swap_remove(0))
}

pub fn number(value: &Yaml) -> Option<f64> {
    match value {
        Yaml::Real(_) => value.as_f64(),
        Yaml::Integer(integer) => Some(*integer as f64),
        _ => None,
    }
}

fn integer(value: &Yaml, name: &str) -> Result<u32, String> {
    value
        .as_i64()
        .and_then(|value| u32::try_from(value).ok())
        .ok_or_else(|| format!("{name} is not a non-negative integer"))
}

fn numbers<const N: usize>(value: &Yaml, name: &str) -> Result<[f64; N], String> {
    let items = value.as_vec().ok_or_else(|| format!("{name} is not a list"))?;
    if items.len() != N {
        return Err(format!("{name} has {} values, expected {N}", items.len()));
    }
    let mut out = [0.0; N];
    for (slot, item) in out.iter_mut().zip(items) {
        *slot = number(item).ok_or_else(|| format!("{name} has a non-number"))?;
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    const KALIBR_RADTAN: &str = include_str!("../testdata/camchain-imucam-radtan.yaml");
    const KALIBR_EQUI: &str = include_str!("../testdata/camchain-imucam-equi.yaml");

    fn pinhole_calibration() -> Calibration {
        Calibration {
            origin: CalibrationOrigin::Kalibr,
            width: 640,
            height: 480,
            intrinsics: Intrinsics::Pinhole {
                fx: 500.5,
                fy: 501.25,
                cx: 320.0,
                cy: 241.5,
                k1: -0.25,
                k2: 0.07,
                p1: 1e-4,
                p2: -2e-4,
            },
            extrinsic: Some(Extrinsic {
                r_ic: [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
                t_ic: [0.01, -0.02, 0.003],
            }),
            td_s: Some(0.0012),
        }
    }

    fn mount() -> ImuMount {
        ImuMount {
            imu_x: Axis::NegY,
            imu_y: Axis::PosX,
            camera_in_imu_cm: [1.0, 2.0, -0.5],
        }
    }

    fn matrix_data(doc: &Yaml, key: &str) -> Vec<f64> {
        doc[key]["data"]
            .as_vec()
            .unwrap()
            .iter()
            .map(|v| number(v).unwrap())
            .collect()
    }

    #[test]
    fn run_config_round_trips_through_yaml() {
        let settings = VinsSettings::default();

        let text = run_config_yaml(&pinhole_calibration(), &mount(), &settings, 0.0321).unwrap();

        assert!(text.starts_with("%YAML:1.0\n"));
        let doc = load_yaml(&text).unwrap();
        for key in [
            "model_type",
            "camera_name",
            "image_width",
            "image_height",
            "distortion_parameters",
            "projection_parameters",
            "estimate_extrinsic",
            "extrinsicRotation",
            "extrinsicTranslation",
            "max_cnt",
            "min_dist",
            "freq",
            "F_threshold",
            "show_track",
            "equalize",
            "fisheye",
            "max_solver_time",
            "max_num_iterations",
            "keyframe_parallax",
            "acc_n",
            "gyr_n",
            "acc_w",
            "gyr_w",
            "g_norm",
            "loop_closure",
            "load_previous_pose_graph",
            "fast_relocalization",
            "estimate_td",
            "td",
            "rolling_shutter",
            "rolling_shutter_tr",
        ] {
            assert!(!doc[key].is_badvalue(), "missing {key}");
        }
        assert_eq!(doc["model_type"].as_str(), Some("PINHOLE"));
        assert_eq!(doc["image_width"].as_i64(), Some(640));
        assert_eq!(number(&doc["projection_parameters"]["fy"]), Some(501.25));
        assert_eq!(number(&doc["distortion_parameters"]["p1"]), Some(1e-4));
        assert_eq!(
            matrix_data(&doc, "extrinsicRotation"),
            [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
        );
        assert_eq!(matrix_data(&doc, "extrinsicTranslation"), [0.01, -0.02, 0.003]);
        assert_eq!(doc["max_cnt"].as_i64(), Some(150));
        assert_eq!(number(&doc["max_solver_time"]), Some(0.06));
        assert_eq!(number(&doc["gyr_w"]), Some(1e-4));
        assert_eq!(number(&doc["td"]), Some(0.0012));
        assert_eq!(number(&doc["rolling_shutter_tr"]), Some(0.0321));
        assert_eq!(doc["loop_closure"].as_i64(), Some(1));
    }

    #[test]
    fn run_config_reals_have_decimal_point() {
        let settings = VinsSettings {
            keyframe_parallax: 10.0,
            ..VinsSettings::default()
        };

        let text = run_config_yaml(&pinhole_calibration(), &mount(), &settings, 0.0).unwrap();

        assert!(text.contains("keyframe_parallax: 10.0\n"));
        assert!(text.contains("rolling_shutter_tr: 0.0\n"));
    }

    #[test]
    fn run_config_uses_mount_without_calibrated_extrinsic() {
        let mut calibration = pinhole_calibration();
        calibration.extrinsic = None;
        calibration.td_s = None;

        let text = run_config_yaml(&calibration, &mount(), &VinsSettings::default(), 0.0).unwrap();

        let doc = load_yaml(&text).unwrap();
        assert_eq!(
            matrix_data(&doc, "extrinsicRotation"),
            [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
        );
        assert_eq!(matrix_data(&doc, "extrinsicTranslation"), [0.01, 0.02, -0.005]);
        assert_eq!(number(&doc["td"]), Some(0.0));
    }

    #[test]
    fn kannala_brandt_run_config() {
        let calibration = import_kalibr(KALIBR_EQUI).unwrap();

        let text = run_config_yaml(&calibration, &mount(), &VinsSettings::default(), 0.0).unwrap();

        let doc = load_yaml(&text).unwrap();
        assert_eq!(doc["model_type"].as_str(), Some("KANNALA_BRANDT"));
        assert_eq!(number(&doc["projection_parameters"]["k2"]), Some(0.031));
        assert_eq!(number(&doc["projection_parameters"]["u0"]), Some(318.5));
        assert!(doc["distortion_parameters"].is_badvalue());
    }

    fn apply(r: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|i| dot(r[i], v))
    }

    #[test]
    fn mount_maps_imu_axes_onto_camera_axes() {
        // Breakout flat on the back, IMU +X along camera −y (up in the image),
        // IMU +Y along camera +x.
        let extrinsic = mount().extrinsic().unwrap();

        // Camera −y (image up) is IMU +X; camera +x is IMU +Y.
        assert_eq!(apply(extrinsic.r_ic, [0.0, -1.0, 0.0]), [1.0, 0.0, 0.0]);
        assert_eq!(apply(extrinsic.r_ic, [1.0, 0.0, 0.0]), [0.0, 1.0, 0.0]);
        // IMU +Z = X × Y = camera (−y) × (+x) = camera +z.
        assert_eq!(apply(extrinsic.r_ic, [0.0, 0.0, 1.0]), [0.0, 0.0, 1.0]);
        assert_eq!(extrinsic.t_ic, [0.01, 0.02, -0.005]);
    }

    #[test]
    fn identity_mount() {
        let extrinsic = ImuMount {
            imu_x: Axis::PosX,
            imu_y: Axis::PosY,
            camera_in_imu_cm: [0.0; 3],
        }
        .extrinsic()
        .unwrap();

        assert_eq!(
            extrinsic.r_ic,
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        );
    }

    #[test]
    fn mount_with_imu_z_against_view_direction() {
        let extrinsic = ImuMount {
            imu_x: Axis::PosX,
            imu_y: Axis::NegY,
            camera_in_imu_cm: [0.0; 3],
        }
        .extrinsic()
        .unwrap();

        assert_eq!(apply(extrinsic.r_ic, [0.0, 0.0, 1.0]), [0.0, 0.0, -1.0]);
    }

    #[test]
    fn non_orthogonal_mount_is_rejected() {
        for (x, y) in [(Axis::PosX, Axis::NegX), (Axis::PosZ, Axis::PosZ)] {
            let mount = ImuMount {
                imu_x: x,
                imu_y: y,
                camera_in_imu_cm: [0.0; 3],
            };

            assert!(mount.extrinsic().is_err());
        }
    }

    #[test]
    fn factory_intrinsics_scale_full_array() {
        let result = factory_intrinsics(
            [3000.0, 3002.0, 2000.0, 1500.0, 0.0],
            [0.1, -0.2, 0.01, 0.001, -0.002],
            CropRect {
                left: 0.0,
                top: 0.0,
                width: 4000.0,
                height: 3000.0,
            },
            (640, 480),
        );

        let Intrinsics::Pinhole {
            fx,
            fy,
            cx,
            cy,
            k1,
            k2,
            p1,
            p2,
        } = result.calibration.intrinsics
        else {
            panic!("not pinhole");
        };
        assert!((fx - 480.0).abs() < 1e-9 && (fy - 480.32).abs() < 1e-9);
        assert!((cx - 320.0).abs() < 1e-9 && (cy - 240.0).abs() < 1e-9);
        assert_eq!([k1, k2, p1, p2], [0.1, -0.2, 0.001, -0.002]);
        assert!(result.warning.is_none());
    }

    #[test]
    fn factory_intrinsics_with_crop_offset() {
        let result = factory_intrinsics(
            [3000.0, 3000.0, 2100.0, 1600.0, 0.0],
            [0.0, 0.0, 0.2, 0.0, 0.0],
            CropRect {
                left: 100.0,
                top: 120.0,
                width: 3200.0,
                height: 2400.0,
            },
            (640, 480),
        );

        let Intrinsics::Pinhole { fx, cx, cy, .. } = result.calibration.intrinsics else {
            panic!("not pinhole");
        };
        assert!((fx - 600.0).abs() < 1e-9);
        assert!((cx - 400.0).abs() < 1e-9);
        assert!((cy - 296.0).abs() < 1e-9);
        assert!(result.warning.is_some());
    }

    #[test]
    fn kalibr_radtan_import() {
        let calibration = import_kalibr(KALIBR_RADTAN).unwrap();

        assert_eq!(
            calibration.intrinsics,
            Intrinsics::Pinhole {
                fx: 455.1,
                fy: 456.2,
                cx: 321.3,
                cy: 238.4,
                k1: -0.28,
                k2: 0.075,
                p1: 0.0002,
                p2: -0.0003,
            }
        );
        assert_eq!((calibration.width, calibration.height), (640, 480));
        assert_eq!(calibration.td_s, Some(0.0042));
        // T_cam_imu: R = rotation of −90° about z, t = (0.01, 0.02, 0.03).
        // Inverse: R_ic = Rᵀ, t_ic = −Rᵀ t.
        let extrinsic = calibration.extrinsic.unwrap();
        assert_eq!(
            extrinsic.r_ic,
            [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]
        );
        let expected_t = [0.02, -0.01, -0.03];
        for axis in 0..3 {
            assert!((extrinsic.t_ic[axis] - expected_t[axis]).abs() < 1e-12);
        }
    }

    #[test]
    fn kalibr_equi_import() {
        let calibration = import_kalibr(KALIBR_EQUI).unwrap();

        assert_eq!(
            calibration.intrinsics,
            Intrinsics::KannalaBrandt {
                mu: 280.5,
                mv: 281.5,
                u0: 318.5,
                v0: 242.5,
                k2: 0.031,
                k3: -0.012,
                k4: 0.004,
                k5: -0.0007,
            }
        );
        assert_eq!(calibration.td_s, Some(-0.0015));
    }

    #[test]
    fn calibration_file_round_trip() {
        let calibration = pinhole_calibration();

        let parsed = Calibration::from_yaml(&calibration.to_yaml("id0")).unwrap();

        assert_eq!(parsed, calibration);
    }
}
