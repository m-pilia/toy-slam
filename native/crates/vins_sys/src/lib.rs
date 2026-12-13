//! Bindings to the C API of libvins_core (`native/vins/include/vins_capi.h`)
//! and a safe wrapper that turns its callbacks into [`VinsEvent`]s.

use std::ffi::{CStr, CString, c_char, c_int, c_void};
use std::path::Path;

mod ffi {
    use std::ffi::{c_char, c_int, c_void};

    #[repr(C)]
    pub struct VinsHandle {
        _private: [u8; 0],
    }

    #[repr(C)]
    pub struct Features {
        pub t: f64,
        pub count: i32,
        pub ids: *const i32,
        pub normalized_xy: *const f32,
        pub pixel_uv: *const f32,
        pub track_counts: *const i32,
        pub published: i32,
    }

    #[repr(C)]
    pub struct Odometry {
        pub t: f64,
        pub position: [f64; 3],
        pub rotation: [f64; 4],
        pub velocity: [f64; 3],
        pub acc_bias: [f64; 3],
        pub gyr_bias: [f64; 3],
        pub td: f64,
        pub ext_position: [f64; 3],
        pub ext_rotation: [f64; 4],
        pub point_count: i32,
        pub points: *const f32,
    }

    #[repr(C)]
    pub struct ImuPose {
        pub t: f64,
        pub position: [f64; 3],
        pub rotation: [f64; 4],
        pub velocity: [f64; 3],
    }

    #[repr(C)]
    pub struct Keyframe {
        pub index: i32,
        pub t: f64,
        pub vio_position: [f64; 3],
        pub vio_rotation: [f64; 4],
        pub position: [f64; 3],
        pub rotation: [f64; 4],
        pub point_count: i32,
        pub points: *const f32,
    }

    #[repr(C)]
    pub struct Callbacks {
        pub on_features: Option<unsafe extern "C" fn(*mut c_void, *const Features)>,
        pub on_odometry: Option<unsafe extern "C" fn(*mut c_void, *const Odometry)>,
        pub on_imu_pose: Option<unsafe extern "C" fn(*mut c_void, *const ImuPose)>,
        pub on_keyframe: Option<unsafe extern "C" fn(*mut c_void, *const Keyframe)>,
        pub on_pose_graph: Option<unsafe extern "C" fn(*mut c_void, i32, *const i32, *const f64)>,
        pub on_loop: Option<unsafe extern "C" fn(*mut c_void, i32, i32)>,
        pub on_status: Option<unsafe extern "C" fn(*mut c_void, c_int, *const c_char)>,
        pub on_timing: Option<unsafe extern "C" fn(*mut c_void, c_int, f64)>,
    }

    unsafe extern "C" {
        pub fn vins_create(
            config_path: *const c_char,
            vocabulary_path: *const c_char,
            brief_pattern_path: *const c_char,
            callbacks: *const Callbacks,
            user: *mut c_void,
        ) -> *mut VinsHandle;
        pub fn vins_push_imu(handle: *mut VinsHandle, t: f64, acc: *const f64, gyr: *const f64);
        pub fn vins_push_image(
            handle: *mut VinsHandle,
            t: f64,
            gray: *const u8,
            width: i32,
            height: i32,
            stride: i32,
            wait: c_int,
        ) -> c_int;
        pub fn vins_flush(handle: *mut VinsHandle);
        pub fn vins_reset(handle: *mut VinsHandle);
        pub fn vins_destroy(handle: *mut VinsHandle);
    }
}

/// Position and rotation (`[w, x, y, z]`), body in world unless noted.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub position: [f64; 3],
    pub rotation: [f64; 4],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VinsState {
    Initializing,
    Tracking,
    /// The estimator lost track and restarted.
    Failure,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Stage {
    Tracker,
    Estimator,
    Solver,
    Marginalization,
    Keyframe,
    PoseGraph,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackedFeature {
    pub id: i32,
    pub normalized: [f32; 2],
    pub pixel: [f32; 2],
    pub track_count: i32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Odometry {
    pub t: f64,
    pub pose: Pose,
    pub velocity: [f64; 3],
    pub acc_bias: [f64; 3],
    pub gyr_bias: [f64; 3],
    pub td: f64,
    /// Camera in body.
    pub extrinsic: Pose,
    pub window_points: Vec<[f32; 3]>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Keyframe {
    pub index: i32,
    pub t: f64,
    pub vio_pose: Pose,
    /// With the drift correction known when the keyframe was added.
    pub corrected_pose: Pose,
    /// Odometry world frame.
    pub points: Vec<[f32; 3]>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum VinsEvent {
    Features {
        t: f64,
        features: Vec<TrackedFeature>,
        published: bool,
    },
    Odometry(Box<Odometry>),
    ImuPose {
        t: f64,
        pose: Pose,
        velocity: [f64; 3],
    },
    Keyframe(Box<Keyframe>),
    /// Corrected poses of all keyframes after a pose-graph optimization.
    PoseGraph(Vec<(i32, Pose)>),
    Loop {
        index: i32,
        loop_index: i32,
    },
    Status {
        state: VinsState,
        message: String,
    },
    Timing {
        stage: Stage,
        ms: f64,
    },
}

pub type EventSink = Box<dyn Fn(VinsEvent) + Send + Sync>;

/// A running VINS instance. Only one may exist per process.
pub struct Vins {
    handle: *mut ffi::VinsHandle,
    // Boxed twice so the pointer handed to C stays valid while `Vins` moves.
    _sink: Box<EventSink>,
}

// SAFETY: the C API may be called from any thread; reset and drop take
// `&mut self`, so they cannot overlap with pushes.
unsafe impl Send for Vins {}
unsafe impl Sync for Vins {}

impl Vins {
    pub fn new(
        config: &Path,
        vocabulary: &Path,
        brief_pattern: &Path,
        sink: EventSink,
    ) -> Result<Self, String> {
        let config = path_cstring(config)?;
        let vocabulary = path_cstring(vocabulary)?;
        let brief_pattern = path_cstring(brief_pattern)?;
        let sink = Box::new(sink);
        let callbacks = ffi::Callbacks {
            on_features: Some(on_features),
            on_odometry: Some(on_odometry),
            on_imu_pose: Some(on_imu_pose),
            on_keyframe: Some(on_keyframe),
            on_pose_graph: Some(on_pose_graph),
            on_loop: Some(on_loop),
            on_status: Some(on_status),
            on_timing: Some(on_timing),
        };
        let user = &*sink as *const EventSink as *mut c_void;
        // SAFETY: the strings and callbacks outlive the call; `user` points at
        // the boxed sink, which lives as long as the handle.
        let handle = unsafe {
            ffi::vins_create(
                config.as_ptr(),
                vocabulary.as_ptr(),
                brief_pattern.as_ptr(),
                &callbacks,
                user,
            )
        };
        if handle.is_null() {
            return Err("vins_create failed (see log)".into());
        }
        Ok(Self { handle, _sink: sink })
    }

    pub fn push_imu(&self, t: f64, acc: [f64; 3], gyr: [f64; 3]) {
        // SAFETY: valid handle; the arrays outlive the call.
        unsafe { ffi::vins_push_imu(self.handle, t, acc.as_ptr(), gyr.as_ptr()) }
    }

    /// Returns false if the frame was dropped (only without `wait`).
    pub fn push_image(
        &self,
        t: f64,
        gray: &[u8],
        width: usize,
        height: usize,
        stride: usize,
        wait: bool,
    ) -> bool {
        assert!(
            height == 0 || gray.len() >= (height - 1) * stride + width,
            "image buffer too small"
        );
        // SAFETY: valid handle; the buffer covers the image and is copied.
        unsafe {
            ffi::vins_push_image(
                self.handle,
                t,
                gray.as_ptr(),
                width as i32,
                height as i32,
                stride as i32,
                c_int::from(wait),
            ) != 0
        }
    }

    /// Blocks until all pushed input has been processed.
    pub fn flush(&self) {
        // SAFETY: valid handle.
        unsafe { ffi::vins_flush(self.handle) }
    }

    pub fn reset(&mut self) {
        // SAFETY: valid handle; `&mut self` excludes concurrent pushes.
        unsafe { ffi::vins_reset(self.handle) }
    }
}

impl Drop for Vins {
    fn drop(&mut self) {
        // SAFETY: valid handle, not used afterwards. No callback runs after
        // vins_destroy returns, so the sink may be dropped next.
        unsafe { ffi::vins_destroy(self.handle) }
    }
}

fn path_cstring(path: &Path) -> Result<CString, String> {
    CString::new(
        path.to_str()
            .ok_or_else(|| format!("non-UTF-8 path {}", path.display()))?,
    )
    .map_err(|error| error.to_string())
}

/// # Safety
/// `user` is the sink pointer passed to `vins_create`.
unsafe fn emit(user: *mut c_void, event: VinsEvent) {
    // SAFETY: see above; the sink outlives the handle.
    let sink = unsafe { &*(user as *const EventSink) };
    // A panic must not unwind into C++.
    let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| sink(event)));
}

/// # Safety
/// `data` points at `count` valid elements, or `count` is 0.
unsafe fn slice<'a, T>(data: *const T, count: i32) -> &'a [T] {
    if count <= 0 || data.is_null() {
        &[]
    } else {
        // SAFETY: see above.
        unsafe { std::slice::from_raw_parts(data, count as usize) }
    }
}

/// # Safety
/// `data` points at `3 * count` floats, or `count` is 0.
unsafe fn points(data: *const f32, count: i32) -> Vec<[f32; 3]> {
    // SAFETY: see above.
    let values = unsafe { slice(data, count.max(0) * 3) };
    values.as_chunks::<3>().0.to_vec()
}

unsafe extern "C" fn on_features(user: *mut c_void, features: *const ffi::Features) {
    // SAFETY: the C side passes valid data for the duration of the call.
    unsafe {
        let features = &*features;
        let count = features.count;
        let ids = slice(features.ids, count);
        let normalized = slice(features.normalized_xy, count * 2);
        let pixels = slice(features.pixel_uv, count * 2);
        let track_counts = slice(features.track_counts, count);
        let tracked = (0..ids.len())
            .map(|i| TrackedFeature {
                id: ids[i],
                normalized: [normalized[2 * i], normalized[2 * i + 1]],
                pixel: [pixels[2 * i], pixels[2 * i + 1]],
                track_count: track_counts[i],
            })
            .collect();
        emit(
            user,
            VinsEvent::Features {
                t: features.t,
                features: tracked,
                published: features.published != 0,
            },
        );
    }
}

unsafe extern "C" fn on_odometry(user: *mut c_void, odometry: *const ffi::Odometry) {
    // SAFETY: the C side passes valid data for the duration of the call.
    unsafe {
        let o = &*odometry;
        emit(
            user,
            VinsEvent::Odometry(Box::new(Odometry {
                t: o.t,
                pose: Pose {
                    position: o.position,
                    rotation: o.rotation,
                },
                velocity: o.velocity,
                acc_bias: o.acc_bias,
                gyr_bias: o.gyr_bias,
                td: o.td,
                extrinsic: Pose {
                    position: o.ext_position,
                    rotation: o.ext_rotation,
                },
                window_points: points(o.points, o.point_count),
            })),
        );
    }
}

unsafe extern "C" fn on_imu_pose(user: *mut c_void, pose: *const ffi::ImuPose) {
    // SAFETY: the C side passes valid data for the duration of the call.
    unsafe {
        let p = &*pose;
        emit(
            user,
            VinsEvent::ImuPose {
                t: p.t,
                pose: Pose {
                    position: p.position,
                    rotation: p.rotation,
                },
                velocity: p.velocity,
            },
        );
    }
}

unsafe extern "C" fn on_keyframe(user: *mut c_void, keyframe: *const ffi::Keyframe) {
    // SAFETY: the C side passes valid data for the duration of the call.
    unsafe {
        let k = &*keyframe;
        emit(
            user,
            VinsEvent::Keyframe(Box::new(Keyframe {
                index: k.index,
                t: k.t,
                vio_pose: Pose {
                    position: k.vio_position,
                    rotation: k.vio_rotation,
                },
                corrected_pose: Pose {
                    position: k.position,
                    rotation: k.rotation,
                },
                points: points(k.points, k.point_count),
            })),
        );
    }
}

unsafe extern "C" fn on_pose_graph(user: *mut c_void, count: i32, indices: *const i32, poses: *const f64) {
    // SAFETY: the C side passes valid data for the duration of the call.
    unsafe {
        let indices = slice(indices, count);
        let values = slice(poses, count * 7);
        let poses = indices
            .iter()
            .zip(values.as_chunks::<7>().0)
            .map(|(&index, value)| {
                (
                    index,
                    Pose {
                        position: [value[0], value[1], value[2]],
                        rotation: [value[3], value[4], value[5], value[6]],
                    },
                )
            })
            .collect();
        emit(user, VinsEvent::PoseGraph(poses));
    }
}

unsafe extern "C" fn on_loop(user: *mut c_void, index: i32, loop_index: i32) {
    // SAFETY: `user` is the sink.
    unsafe { emit(user, VinsEvent::Loop { index, loop_index }) }
}

unsafe extern "C" fn on_status(user: *mut c_void, state: c_int, message: *const c_char) {
    let state = match state {
        0 => VinsState::Initializing,
        1 => VinsState::Tracking,
        _ => VinsState::Failure,
    };
    // SAFETY: the message is a valid C string for the duration of the call.
    let message = unsafe { CStr::from_ptr(message) }.to_string_lossy().into_owned();
    // SAFETY: `user` is the sink.
    unsafe { emit(user, VinsEvent::Status { state, message }) }
}

unsafe extern "C" fn on_timing(user: *mut c_void, stage: c_int, ms: f64) {
    let stage = match stage {
        0 => Stage::Tracker,
        1 => Stage::Estimator,
        2 => Stage::Solver,
        3 => Stage::Marginalization,
        4 => Stage::Keyframe,
        _ => Stage::PoseGraph,
    };
    // SAFETY: `user` is the sink.
    unsafe { emit(user, VinsEvent::Timing { stage, ms }) }
}
