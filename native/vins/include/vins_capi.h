/* C API of libvins_core: VINS-Mono (feature tracker, estimator, pose graph)
 * running on its own threads.
 *
 * Conventions: times in seconds on the caller's clock; world frame is
 * gravity-aligned with z up; poses are body (IMU) in world, quaternions
 * ordered w, x, y, z; the extrinsic is the camera in the body frame.
 *
 * Callbacks run on VINS threads (on_imu_pose on the thread calling
 * vins_push_imu). Their pointer arguments are valid only during the call.
 *
 * The push functions may be called from different threads, but not
 * concurrently with vins_reset or vins_destroy. */
#ifndef VINS_CAPI_H
#define VINS_CAPI_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct vins_handle vins_handle;

typedef enum {
    VINS_STATE_INITIALIZING = 0,
    VINS_STATE_TRACKING = 1,
    /* The estimator lost track and restarted; it initializes again. */
    VINS_STATE_FAILURE = 2,
} vins_state;

typedef enum {
    VINS_STAGE_TRACKER = 0,
    VINS_STAGE_ESTIMATOR = 1,
    VINS_STAGE_SOLVER = 2,
    VINS_STAGE_MARGINALIZATION = 3,
    VINS_STAGE_KEYFRAME = 4,
    VINS_STAGE_POSE_GRAPH = 5,
} vins_stage;

/* Every point the tracker currently follows, also those too young to be
 * published to the estimator. */
typedef struct {
    double t;
    int32_t count;
    const int32_t *ids;
    const float *normalized_xy; /* 2 per point */
    const float *pixel_uv;      /* 2 per point */
    const int32_t *track_counts;
    /* Whether the frame went to the estimator (publish-rate control). */
    int32_t published;
} vins_features;

typedef struct {
    double t;
    double position[3];
    double rotation[4];
    double velocity[3];
    double acc_bias[3];
    double gyr_bias[3];
    double td;
    double ext_position[3];
    double ext_rotation[4];
    /* Triangulated landmarks of the sliding window, world frame. */
    int32_t point_count;
    const float *points; /* 3 per point */
} vins_odometry;

typedef struct {
    double t;
    double position[3];
    double rotation[4];
    double velocity[3];
} vins_imu_pose;

typedef struct {
    int32_t index;
    double t;
    /* As estimated by the odometry. */
    double vio_position[3];
    double vio_rotation[4];
    /* With the pose-graph drift correction at insertion time. */
    double position[3];
    double rotation[4];
    /* Landmarks seen by the keyframe, in the odometry world frame. */
    int32_t point_count;
    const float *points; /* 3 per point */
} vins_keyframe;

typedef struct {
    void (*on_features)(void *user, const vins_features *features);
    void (*on_odometry)(void *user, const vins_odometry *odometry);
    void (*on_imu_pose)(void *user, const vins_imu_pose *pose);
    void (*on_keyframe)(void *user, const vins_keyframe *keyframe);
    /* Corrected poses of all keyframes after a pose-graph optimization;
     * poses has 7 values per keyframe: position xyz, rotation wxyz. */
    void (*on_pose_graph)(void *user, int32_t count, const int32_t *indices, const double *poses);
    void (*on_loop)(void *user, int32_t index, int32_t loop_index);
    void (*on_status)(void *user, vins_state state, const char *message);
    void (*on_timing)(void *user, vins_stage stage, double ms);
} vins_callbacks;

/* Starts the VINS threads. Returns NULL on error (logged). Only one instance
 * may exist at a time: VINS-Mono keeps its parameters in globals. */
vins_handle *vins_create(const char *config_path, const char *vocabulary_path, const char *brief_pattern_path,
                         const vins_callbacks *callbacks, void *user);

/* acc in m/s², gyr in rad/s. Timestamps must increase. */
void vins_push_imu(vins_handle *handle, double t, const double acc[3], const double gyr[3]);

/* Copies the 8-bit gray image; t is the time of the image's middle row.
 * Without wait, a full input queue drops the frame and 0 is returned; with
 * wait, the call blocks until all stages have room, for offline runs. */
int vins_push_image(vins_handle *handle, double t, const uint8_t *gray, int32_t width, int32_t height,
                    int32_t stride, int wait);

/* Blocks until every pushed input has been processed (offline runs). */
void vins_flush(vins_handle *handle);

/* Drops all state and starts over with the same configuration. */
void vins_reset(vins_handle *handle);

void vins_destroy(vins_handle *handle);

#ifdef __cplusplus
}
#endif

#endif
