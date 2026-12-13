//! SLAM state for display: keyframes with their points, odometry and corrected
//! paths, loop edges and the current pose.
//!
//! Points are stored in their keyframe's odometry body frame, so a pose-graph
//! correction of the keyframe moves them along: world = T_corrected · T_vio⁻¹ ·
//! p_vio_world. This is what makes the map snap into place on a loop closure.

use glam::{DQuat, DVec3};
use vins_sys::{Keyframe, Odometry, Pose};

pub const MAX_POINTS_PER_KEYFRAME: usize = 50;
pub const MAX_MAP_POINTS: usize = 100_000;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transform {
    pub rotation: DQuat,
    pub translation: DVec3,
}

impl Transform {
    pub const IDENTITY: Transform = Transform {
        rotation: DQuat::IDENTITY,
        translation: DVec3::ZERO,
    };

    pub fn from_pose(pose: &Pose) -> Self {
        let [w, x, y, z] = pose.rotation;
        Self {
            rotation: DQuat::from_xyzw(x, y, z, w).normalize(),
            translation: DVec3::from_array(pose.position),
        }
    }

    pub fn to_pose(&self) -> Pose {
        let q = self.rotation;
        Pose {
            position: self.translation.to_array(),
            rotation: [q.w, q.x, q.y, q.z],
        }
    }

    pub fn inverse(&self) -> Self {
        let rotation = self.rotation.inverse();
        Self {
            rotation,
            translation: -(rotation * self.translation),
        }
    }

    pub fn then(&self, inner: &Transform) -> Self {
        Self {
            rotation: self.rotation * inner.rotation,
            translation: self.rotation * inner.translation + self.translation,
        }
    }

    pub fn apply(&self, point: DVec3) -> DVec3 {
        self.rotation * point + self.translation
    }
}

/// Bumped whenever a layer changes, so the renderer re-uploads only those.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LayerVersions {
    pub odometry_path: u64,
    pub corrected_path: u64,
    pub map_points: u64,
    pub window_points: u64,
    pub loops: u64,
}

#[derive(Clone, Debug)]
struct MapKeyframe {
    index: i32,
    t: f64,
    vio: Transform,
    corrected: Transform,
    /// Keyframe odometry body frame.
    local_points: Vec<DVec3>,
}

#[derive(Clone, Debug, Default)]
pub struct SlamMap {
    keyframes: Vec<MapKeyframe>,
    loops: Vec<(i32, i32)>,
    /// One segment per odometry frame; a failure restarts the odometry.
    odometry_path: Vec<Vec<[f32; 3]>>,
    window_points: Vec<[f32; 3]>,
    imu_pose: Option<(f64, Transform)>,
    extrinsic: Option<Transform>,
    point_count: usize,
    versions: LayerVersions,
}

impl SlamMap {
    pub fn versions(&self) -> LayerVersions {
        self.versions
    }

    pub fn keyframe_count(&self) -> usize {
        self.keyframes.len()
    }

    pub fn loop_count(&self) -> usize {
        self.loops.len()
    }

    pub fn point_count(&self) -> usize {
        self.point_count
    }

    pub fn add_odometry(&mut self, odometry: &Odometry) {
        if self.odometry_path.is_empty() {
            self.odometry_path.push(Vec::new());
        }
        let position = odometry.pose.position.map(|value| value as f32);
        self.odometry_path.last_mut().unwrap().push(position);
        self.window_points.clone_from(&odometry.window_points);
        self.extrinsic = Some(Transform::from_pose(&odometry.extrinsic));
        self.versions.odometry_path += 1;
        self.versions.window_points += 1;
    }

    /// The odometry restarted in a new frame.
    pub fn start_odometry_segment(&mut self) {
        if self
            .odometry_path
            .last()
            .is_some_and(|segment| !segment.is_empty())
        {
            self.odometry_path.push(Vec::new());
        }
        self.window_points.clear();
        self.imu_pose = None;
        self.versions.window_points += 1;
    }

    pub fn set_imu_pose(&mut self, t: f64, pose: &Pose) {
        self.imu_pose = Some((t, Transform::from_pose(pose)));
    }

    pub fn add_keyframe(&mut self, keyframe: &Keyframe) {
        let vio = Transform::from_pose(&keyframe.vio_pose);
        let to_local = vio.inverse();
        let step = keyframe.points.len().div_ceil(MAX_POINTS_PER_KEYFRAME).max(1);
        let local_points: Vec<DVec3> = keyframe
            .points
            .iter()
            .step_by(step)
            .map(|p| to_local.apply(DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]))))
            .collect();
        self.point_count += local_points.len();
        self.keyframes.push(MapKeyframe {
            index: keyframe.index,
            t: keyframe.t,
            vio,
            corrected: Transform::from_pose(&keyframe.corrected_pose),
            local_points,
        });
        self.thin_points();
        self.versions.corrected_path += 1;
        self.versions.map_points += 1;
    }

    pub fn apply_pose_graph(&mut self, poses: &[(i32, Pose)]) {
        for (index, pose) in poses {
            if let Ok(position) = self
                .keyframes
                .binary_search_by_key(index, |keyframe| keyframe.index)
            {
                self.keyframes[position].corrected = Transform::from_pose(pose);
            }
        }
        self.versions.corrected_path += 1;
        self.versions.map_points += 1;
        self.versions.loops += 1;
    }

    pub fn add_loop(&mut self, index: i32, loop_index: i32) {
        self.loops.push((index, loop_index));
        self.versions.loops += 1;
    }

    /// T_corrected · T_vio⁻¹ of the newest keyframe: maps the odometry frame
    /// into the corrected world.
    pub fn drift(&self) -> Transform {
        self.keyframes.last().map_or(Transform::IDENTITY, |keyframe| {
            keyframe.corrected.then(&keyframe.vio.inverse())
        })
    }

    /// The IMU-propagated pose with the latest drift correction.
    pub fn current_pose(&self) -> Option<(f64, Transform)> {
        let (t, pose) = self.imu_pose?;
        Some((t, self.drift().then(&pose)))
    }

    pub fn current_camera_pose(&self) -> Option<Transform> {
        let (_, body) = self.current_pose()?;
        Some(body.then(&self.extrinsic.unwrap_or(Transform::IDENTITY)))
    }

    pub fn extrinsic(&self) -> Option<Transform> {
        self.extrinsic
    }

    pub fn odometry_path(&self) -> &[Vec<[f32; 3]>] {
        &self.odometry_path
    }

    pub fn corrected_path(&self) -> Vec<[f32; 3]> {
        self.keyframes
            .iter()
            .map(|keyframe| keyframe.corrected.translation.as_vec3().to_array())
            .collect()
    }

    /// (index, time, corrected pose) per keyframe.
    pub fn keyframe_poses(&self) -> impl Iterator<Item = (i32, f64, Transform)> + '_ {
        self.keyframes
            .iter()
            .map(|keyframe| (keyframe.index, keyframe.t, keyframe.corrected))
    }

    pub fn map_points(&self) -> Vec<[f32; 3]> {
        let mut points = Vec::with_capacity(self.point_count);
        for keyframe in &self.keyframes {
            points.extend(Self::world_points(keyframe));
        }
        points
    }

    /// Points of one keyframe in its own corrected body frame.
    pub fn keyframe_local_points(&self, index: i32) -> Option<Vec<[f32; 3]>> {
        let position = self
            .keyframes
            .binary_search_by_key(&index, |keyframe| keyframe.index)
            .ok()?;
        Some(
            self.keyframes[position]
                .local_points
                .iter()
                .map(|point| point.as_vec3().to_array())
                .collect(),
        )
    }

    /// Window landmarks with the drift correction applied.
    pub fn window_points(&self) -> Vec<[f32; 3]> {
        let drift = self.drift();
        self.window_points
            .iter()
            .map(|p| {
                drift
                    .apply(DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2])))
                    .as_vec3()
                    .to_array()
            })
            .collect()
    }

    pub fn loop_edges(&self) -> Vec<([f32; 3], [f32; 3])> {
        let position = |index: i32| {
            self.keyframes
                .binary_search_by_key(&index, |keyframe| keyframe.index)
                .ok()
                .map(|i| self.keyframes[i].corrected.translation.as_vec3().to_array())
        };
        self.loops
            .iter()
            .filter_map(|&(a, b)| Some((position(a)?, position(b)?)))
            .collect()
    }

    fn world_points(keyframe: &MapKeyframe) -> impl Iterator<Item = [f32; 3]> + '_ {
        keyframe
            .local_points
            .iter()
            .map(|&point| keyframe.corrected.apply(point).as_vec3().to_array())
    }

    /// Halves the points of the oldest keyframes until under the cap.
    fn thin_points(&mut self) {
        while self.point_count > MAX_MAP_POINTS {
            let before = self.point_count;
            for keyframe in &mut self.keyframes {
                if self.point_count <= MAX_MAP_POINTS {
                    break;
                }
                let old_len = keyframe.local_points.len();
                let mut keep = false;
                keyframe.local_points.retain(|_| {
                    keep = !keep;
                    keep
                });
                self.point_count -= old_len - keyframe.local_points.len();
            }
            if self.point_count == before {
                break;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pose(position: [f64; 3], yaw_deg: f64) -> Pose {
        let q = DQuat::from_rotation_z(yaw_deg.to_radians());
        Pose {
            position,
            rotation: [q.w, q.x, q.y, q.z],
        }
    }

    fn keyframe(index: i32, vio: Pose, corrected: Pose, points: Vec<[f32; 3]>) -> Keyframe {
        Keyframe {
            index,
            t: f64::from(index),
            vio_pose: vio,
            corrected_pose: corrected,
            points,
        }
    }

    fn assert_close(actual: [f32; 3], expected: [f32; 3]) {
        for axis in 0..3 {
            assert!(
                (actual[axis] - expected[axis]).abs() < 1e-4,
                "{actual:?} != {expected:?}"
            );
        }
    }

    #[test]
    fn points_move_with_pose_graph_correction() {
        let mut map = SlamMap::default();
        let vio = pose([1.0, 0.0, 0.0], 0.0);
        map.add_keyframe(&keyframe(0, vio, vio, vec![[2.0, 0.0, 0.0], [1.0, 1.0, 0.5]]));
        assert_close(map.map_points()[0], [2.0, 0.0, 0.0]);

        // The pose graph moves the keyframe to (0, 0, 0) and turns it by 90°.
        map.apply_pose_graph(&[(0, pose([0.0, 0.0, 0.0], 90.0))]);

        let points = map.map_points();
        // (2, 0, 0) was 1 m ahead along +x of the keyframe; now along +y.
        assert_close(points[0], [0.0, 1.0, 0.0]);
        assert_close(points[1], [-1.0, 0.0, 0.5]);
    }

    #[test]
    fn current_pose_gets_latest_drift_correction() {
        let mut map = SlamMap::default();
        map.add_keyframe(&keyframe(
            0,
            pose([1.0, 0.0, 0.0], 0.0),
            pose([1.0, 0.5, 0.0], 0.0),
            Vec::new(),
        ));
        map.add_keyframe(&keyframe(
            1,
            pose([2.0, 0.0, 0.0], 0.0),
            pose([2.0, 2.0, 0.0], 90.0),
            Vec::new(),
        ));
        map.set_imu_pose(1.5, &pose([3.0, 0.0, 0.0], 0.0));

        let (t, current) = map.current_pose().unwrap();

        assert_eq!(t, 1.5);
        // 1 m past the newest keyframe along its +x, which now points along +y.
        assert_close(current.translation.as_vec3().to_array(), [2.0, 3.0, 0.0]);
    }

    #[test]
    fn keyframe_points_are_capped() {
        let mut map = SlamMap::default();
        let points = (0..200).map(|i| [i as f32, 0.0, 0.0]).collect();
        let vio = pose([0.0; 3], 0.0);

        map.add_keyframe(&keyframe(0, vio, vio, points));

        assert!(map.point_count() <= MAX_POINTS_PER_KEYFRAME);
        assert_eq!(map.map_points().len(), map.point_count());
    }

    #[test]
    fn oldest_keyframes_are_thinned_first() {
        let mut map = SlamMap::default();
        let vio = pose([0.0; 3], 0.0);
        let points: Vec<[f32; 3]> = (0..MAX_POINTS_PER_KEYFRAME)
            .map(|i| [i as f32, 0.0, 0.0])
            .collect();
        let keyframes = MAX_MAP_POINTS / MAX_POINTS_PER_KEYFRAME + 1;

        for index in 0..keyframes {
            map.add_keyframe(&keyframe(index as i32, vio, vio, points.clone()));
        }

        assert!(map.point_count() <= MAX_MAP_POINTS);
        assert_eq!(
            map.keyframe_local_points(0).unwrap().len(),
            MAX_POINTS_PER_KEYFRAME / 2
        );
        let newest = (keyframes - 1) as i32;
        assert_eq!(
            map.keyframe_local_points(newest).unwrap().len(),
            MAX_POINTS_PER_KEYFRAME
        );
    }

    #[test]
    fn loop_edges_follow_corrected_poses() {
        let mut map = SlamMap::default();
        let vio = pose([0.0; 3], 0.0);
        map.add_keyframe(&keyframe(3, vio, vio, Vec::new()));
        map.add_keyframe(&keyframe(
            9,
            pose([5.0, 0.0, 0.0], 0.0),
            pose([5.0, 0.0, 0.0], 0.0),
            Vec::new(),
        ));
        map.add_loop(9, 3);

        map.apply_pose_graph(&[(9, pose([0.5, 0.0, 0.0], 0.0))]);

        let edges = map.loop_edges();
        assert_eq!(edges.len(), 1);
        assert_close(edges[0].0, [0.5, 0.0, 0.0]);
        assert_close(edges[0].1, [0.0, 0.0, 0.0]);
    }
}
