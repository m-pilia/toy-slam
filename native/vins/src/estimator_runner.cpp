// SPDX-License-Identifier: GPL-3.0-only
// Port of upstream estimator_node.cpp: IMU and feature buffers, measurement
// pairing, the process thread and the IMU-rate pose propagation. The
// visualization publishers are replaced by callbacks and links.
#include <condition_variable>
#include <mutex>
#include <queue>
#include <thread>

#include "estimator.h"
#include "parameters.h"
#include "runners.h"

namespace vins {

namespace est = vins_estimator;

namespace {

// Offline mode: how many feature frames may wait for the estimator.
constexpr size_t kMaxQueuedFeatureFrames = 4;

struct ImuMeasurement
{
    double t;
    Eigen::Vector3d acc;
    Eigen::Vector3d gyr;
};

using Measurements = std::vector<std::pair<std::vector<ImuMeasurement>, FeatureFrame>>;

void copyVector(const Eigen::Vector3d &from, double to[3])
{
    to[0] = from.x();
    to[1] = from.y();
    to[2] = from.z();
}

void copyRotation(const Eigen::Quaterniond &from, double to[4])
{
    to[0] = from.w();
    to[1] = from.x();
    to[2] = from.y();
    to[3] = from.z();
}

}  // namespace

struct EstimatorRunner::Impl
{
    Callbacks callbacks;
    Links links;
    est::Estimator estimator;

    std::condition_variable con;
    std::condition_variable space;
    std::mutex m_buf;
    std::mutex m_state;
    std::mutex m_estimator;
    std::queue<ImuMeasurement> imu_buf;
    std::queue<FeatureFrame> feature_buf;
    bool busy = false;
    bool stop = false;
    double current_time = -1;
    double last_imu_t = 0;
    bool init_feature = false;

    // IMU-rate propagation, guarded by m_state.
    double latest_time = 0;
    Eigen::Vector3d tmp_P = Eigen::Vector3d::Zero();
    Eigen::Quaterniond tmp_Q = Eigen::Quaterniond::Identity();
    Eigen::Vector3d tmp_V = Eigen::Vector3d::Zero();
    Eigen::Vector3d tmp_Ba = Eigen::Vector3d::Zero();
    Eigen::Vector3d tmp_Bg = Eigen::Vector3d::Zero();
    Eigen::Vector3d acc_0 = Eigen::Vector3d::Zero();
    Eigen::Vector3d gyr_0 = Eigen::Vector3d::Zero();
    bool init_imu = true;

    std::thread thread;

    void predict(const ImuMeasurement &imu);
    void update();
    bool hasMeasurement();
    Measurements getMeasurements();
    void run();
    void processMeasurement(const std::pair<std::vector<ImuMeasurement>, FeatureFrame> &measurement);
    void reportOdometry(double t);
    void forwardKeyframe(bool wait);
    void status(vins_state state, const char *message);
    void timing(vins_stage stage, double ms);
};

EstimatorRunner::EstimatorRunner(const std::string &config_path, const Callbacks &callbacks, Links links)
    : impl(std::make_unique<Impl>())
{
    est::readParameters(config_path);
    impl->callbacks = callbacks;
    impl->links = std::move(links);
    impl->estimator.setParameter();
    impl->status(VINS_STATE_INITIALIZING, "waiting for motion");
    impl->thread = std::thread([this] { impl->run(); });
}

void EstimatorRunner::shutdown()
{
    {
        std::lock_guard<std::mutex> lock(impl->m_buf);
        impl->stop = true;
    }
    impl->con.notify_all();
    impl->space.notify_all();
}

EstimatorRunner::~EstimatorRunner()
{
    shutdown();
    impl->thread.join();
}

void EstimatorRunner::pushImu(double t, const Eigen::Vector3d &acc, const Eigen::Vector3d &gyr)
{
    ImuMeasurement imu{t, acc, gyr};
    {
        std::lock_guard<std::mutex> lock(impl->m_buf);
        if (t <= impl->last_imu_t)
        {
            ROS_WARN("imu message in disorder!");
            return;
        }
        impl->last_imu_t = t;
        impl->imu_buf.push(imu);
    }
    impl->con.notify_one();

    std::lock_guard<std::mutex> lock(impl->m_state);
    impl->predict(imu);
    if (impl->estimator.solver_flag == est::Estimator::SolverFlag::NON_LINEAR &&
        impl->callbacks.functions.on_imu_pose)
    {
        vins_imu_pose pose{};
        pose.t = t;
        copyVector(impl->tmp_P, pose.position);
        copyRotation(impl->tmp_Q, pose.rotation);
        copyVector(impl->tmp_V, pose.velocity);
        impl->callbacks.functions.on_imu_pose(impl->callbacks.user, &pose);
    }
}

void EstimatorRunner::pushFeatures(FeatureFrame frame)
{
    std::unique_lock<std::mutex> lock(impl->m_buf);
    // Skips the first frame, which has no optical flow velocity.
    if (!impl->init_feature)
    {
        impl->init_feature = true;
        return;
    }
    if (frame.wait)
        impl->space.wait(lock,
                         [this] { return impl->feature_buf.size() < kMaxQueuedFeatureFrames || impl->stop; });
    impl->feature_buf.push(std::move(frame));
    lock.unlock();
    impl->con.notify_one();
}

void EstimatorRunner::restart()
{
    ROS_WARN("restart the estimator!");
    {
        std::lock_guard<std::mutex> lock(impl->m_buf);
        impl->feature_buf = {};
        impl->imu_buf = {};
        impl->last_imu_t = 0;
    }
    impl->space.notify_all();
    {
        std::lock_guard<std::mutex> lock(impl->m_estimator);
        impl->estimator.clearState();
        impl->estimator.setParameter();
        impl->current_time = -1;
    }
    impl->status(VINS_STATE_FAILURE, "image stream discontinuity");
    impl->status(VINS_STATE_INITIALIZING, "waiting for motion");
}

bool EstimatorRunner::isIdle()
{
    std::lock_guard<std::mutex> lock(impl->m_buf);
    return !impl->busy && !impl->hasMeasurement();
}

void EstimatorRunner::Impl::predict(const ImuMeasurement &imu)
{
    double t = imu.t;
    if (init_imu)
    {
        latest_time = t;
        init_imu = false;
        return;
    }
    double dt = t - latest_time;
    latest_time = t;

    const Eigen::Vector3d &linear_acceleration = imu.acc;
    const Eigen::Vector3d &angular_velocity = imu.gyr;

    Eigen::Vector3d un_acc_0 = tmp_Q * (acc_0 - tmp_Ba) - estimator.g;

    Eigen::Vector3d un_gyr = 0.5 * (gyr_0 + angular_velocity) - tmp_Bg;
    tmp_Q = tmp_Q * est::Utility::deltaQ(un_gyr * dt);

    Eigen::Vector3d un_acc_1 = tmp_Q * (linear_acceleration - tmp_Ba) - estimator.g;

    Eigen::Vector3d un_acc = 0.5 * (un_acc_0 + un_acc_1);

    tmp_P = tmp_P + dt * tmp_V + 0.5 * dt * dt * un_acc;
    tmp_V = tmp_V + dt * un_acc;

    acc_0 = linear_acceleration;
    gyr_0 = angular_velocity;
}

// Caller holds m_buf and m_state.
void EstimatorRunner::Impl::update()
{
    latest_time = current_time;
    tmp_P = estimator.Ps[est::WINDOW_SIZE];
    tmp_Q = estimator.Rs[est::WINDOW_SIZE];
    tmp_V = estimator.Vs[est::WINDOW_SIZE];
    tmp_Ba = estimator.Bas[est::WINDOW_SIZE];
    tmp_Bg = estimator.Bgs[est::WINDOW_SIZE];
    acc_0 = estimator.acc_0;
    gyr_0 = estimator.gyr_0;

    std::queue<ImuMeasurement> tmp_imu_buf = imu_buf;
    for (; !tmp_imu_buf.empty(); tmp_imu_buf.pop())
        predict(tmp_imu_buf.front());
}

// Whether getMeasurements() would make progress. Caller holds m_buf.
bool EstimatorRunner::Impl::hasMeasurement()
{
    if (imu_buf.empty() || feature_buf.empty())
        return false;
    return imu_buf.back().t > feature_buf.front().t + estimator.td;
}

// Caller holds m_buf.
Measurements EstimatorRunner::Impl::getMeasurements()
{
    Measurements measurements;

    while (true)
    {
        if (imu_buf.empty() || feature_buf.empty())
            return measurements;

        if (!(imu_buf.back().t > feature_buf.front().t + estimator.td))
            return measurements;

        if (!(imu_buf.front().t < feature_buf.front().t + estimator.td))
        {
            ROS_WARN("throw img, only should happen at the beginning");
            feature_buf.pop();
            continue;
        }
        FeatureFrame img_msg = std::move(feature_buf.front());
        feature_buf.pop();

        std::vector<ImuMeasurement> IMUs;
        while (imu_buf.front().t < img_msg.t + estimator.td)
        {
            IMUs.emplace_back(imu_buf.front());
            imu_buf.pop();
        }
        IMUs.emplace_back(imu_buf.front());
        if (IMUs.empty())
            ROS_WARN("no imu between two image");
        measurements.emplace_back(std::move(IMUs), std::move(img_msg));
    }
    return measurements;
}

void EstimatorRunner::Impl::run()
{
    while (true)
    {
        Measurements measurements;
        {
            std::unique_lock<std::mutex> lk(m_buf);
            con.wait(lk, [&] { return stop || (measurements = getMeasurements()).size() != 0; });
            if (stop)
                return;
            busy = true;
        }
        space.notify_all();
        {
            std::lock_guard<std::mutex> lock(m_estimator);
            for (auto &measurement : measurements)
                processMeasurement(measurement);
        }
        {
            std::lock_guard<std::mutex> buf_lock(m_buf);
            std::lock_guard<std::mutex> state_lock(m_state);
            if (estimator.solver_flag == est::Estimator::SolverFlag::NON_LINEAR)
                update();
            busy = false;
        }
    }
}

// Caller holds m_estimator.
void EstimatorRunner::Impl::processMeasurement(
    const std::pair<std::vector<ImuMeasurement>, FeatureFrame> &measurement)
{
    const FeatureFrame &img_msg = measurement.second;
    double dx = 0, dy = 0, dz = 0, rx = 0, ry = 0, rz = 0;
    for (const ImuMeasurement &imu_msg : measurement.first)
    {
        double t = imu_msg.t;
        double img_t = img_msg.t + estimator.td;
        if (t <= img_t)
        {
            if (current_time < 0)
                current_time = t;
            double dt = t - current_time;
            current_time = t;
            dx = imu_msg.acc.x();
            dy = imu_msg.acc.y();
            dz = imu_msg.acc.z();
            rx = imu_msg.gyr.x();
            ry = imu_msg.gyr.y();
            rz = imu_msg.gyr.z();
            estimator.processIMU(dt, Eigen::Vector3d(dx, dy, dz), Eigen::Vector3d(rx, ry, rz));
        }
        else
        {
            double dt_1 = img_t - current_time;
            double dt_2 = t - img_t;
            current_time = img_t;
            double w1 = dt_2 / (dt_1 + dt_2);
            double w2 = dt_1 / (dt_1 + dt_2);
            dx = w1 * dx + w2 * imu_msg.acc.x();
            dy = w1 * dy + w2 * imu_msg.acc.y();
            dz = w1 * dz + w2 * imu_msg.acc.z();
            rx = w1 * rx + w2 * imu_msg.gyr.x();
            ry = w1 * ry + w2 * imu_msg.gyr.y();
            rz = w1 * rz + w2 * imu_msg.gyr.z();
            estimator.processIMU(dt_1, Eigen::Vector3d(dx, dy, dz), Eigen::Vector3d(rx, ry, rz));
        }
    }

    const bool was_tracking = estimator.solver_flag == est::Estimator::SolverFlag::NON_LINEAR;
    est::TicToc t_s;
    estimator.processImage(img_msg.features, img_msg.t);
    const double whole_ms = t_s.toc();
    const bool tracking = estimator.solver_flag == est::Estimator::SolverFlag::NON_LINEAR;

    timing(VINS_STAGE_ESTIMATOR, whole_ms);
    if (was_tracking)
    {
        timing(VINS_STAGE_SOLVER, estimator.last_solver_ms);
        if (tracking)
            timing(VINS_STAGE_MARGINALIZATION, estimator.last_marginalization_ms);
    }
    if (!was_tracking && tracking)
        status(VINS_STATE_TRACKING, "initialized");
    else if (was_tracking && !tracking)
    {
        status(VINS_STATE_FAILURE, "failure detected, estimator restarted");
        links.failure();
        status(VINS_STATE_INITIALIZING, "waiting for motion");
    }

    if (tracking)
    {
        reportOdometry(img_msg.t);
        forwardKeyframe(img_msg.wait);
        links.extrinsic(estimator.tic[0], estimator.ric[0]);
    }
}

void EstimatorRunner::Impl::reportOdometry(double t)
{
    if (!callbacks.functions.on_odometry)
        return;
    const int window = est::WINDOW_SIZE;
    // Same selection as upstream pubPointCloud.
    std::vector<float> points;
    for (auto &it_per_id : estimator.f_manager.feature)
    {
        int used_num = it_per_id.feature_per_frame.size();
        if (!(used_num >= 2 && it_per_id.start_frame < window - 2))
            continue;
        if (it_per_id.start_frame > window * 3.0 / 4.0 || it_per_id.solve_flag != 1)
            continue;
        int imu_i = it_per_id.start_frame;
        Eigen::Vector3d pts_i = it_per_id.feature_per_frame[0].point * it_per_id.estimated_depth;
        Eigen::Vector3d w_pts_i =
            estimator.Rs[imu_i] * (estimator.ric[0] * pts_i + estimator.tic[0]) + estimator.Ps[imu_i];
        points.push_back(w_pts_i.x());
        points.push_back(w_pts_i.y());
        points.push_back(w_pts_i.z());
    }

    vins_odometry odometry{};
    odometry.t = t;
    copyVector(estimator.Ps[window], odometry.position);
    copyRotation(Eigen::Quaterniond(estimator.Rs[window]), odometry.rotation);
    copyVector(estimator.Vs[window], odometry.velocity);
    copyVector(estimator.Bas[window], odometry.acc_bias);
    copyVector(estimator.Bgs[window], odometry.gyr_bias);
    odometry.td = estimator.td;
    copyVector(estimator.tic[0], odometry.ext_position);
    copyRotation(Eigen::Quaterniond(estimator.ric[0]), odometry.ext_rotation);
    odometry.point_count = static_cast<int32_t>(points.size() / 3);
    odometry.points = points.data();
    callbacks.functions.on_odometry(callbacks.user, &odometry);
}

// Same as upstream pubKeyframe: the second newest frame becomes a keyframe
// when the oldest one is marginalized.
void EstimatorRunner::Impl::forwardKeyframe(bool wait)
{
    const int window = est::WINDOW_SIZE;
    if (estimator.marginalization_flag != 0)
        return;
    int i = window - 2;
    KeyframeInput keyframe;
    keyframe.t = estimator.Headers[i];
    keyframe.position = estimator.Ps[i];
    keyframe.rotation = estimator.Rs[i];
    keyframe.wait = wait;
    for (auto &it_per_id : estimator.f_manager.feature)
    {
        int frame_size = it_per_id.feature_per_frame.size();
        if (it_per_id.start_frame < window - 2 && it_per_id.start_frame + frame_size - 1 >= window - 2 &&
            it_per_id.solve_flag == 1)
        {
            int imu_i = it_per_id.start_frame;
            Eigen::Vector3d pts_i = it_per_id.feature_per_frame[0].point * it_per_id.estimated_depth;
            Eigen::Vector3d w_pts_i =
                estimator.Rs[imu_i] * (estimator.ric[0] * pts_i + estimator.tic[0]) + estimator.Ps[imu_i];
            keyframe.points_3d.emplace_back(w_pts_i(0), w_pts_i(1), w_pts_i(2));

            int imu_j = window - 2 - it_per_id.start_frame;
            const auto &frame = it_per_id.feature_per_frame[imu_j];
            keyframe.points_normalized.emplace_back(frame.point.x(), frame.point.y());
            keyframe.points_uv.emplace_back(frame.uv.x(), frame.uv.y());
            keyframe.point_ids.push_back(it_per_id.feature_id);
        }
    }
    links.keyframe(std::move(keyframe));
}

void EstimatorRunner::Impl::status(vins_state state, const char *message)
{
    if (callbacks.functions.on_status)
        callbacks.functions.on_status(callbacks.user, state, message);
}

void EstimatorRunner::Impl::timing(vins_stage stage, double ms)
{
    if (callbacks.functions.on_timing)
        callbacks.functions.on_timing(callbacks.user, stage, ms);
}

}  // namespace vins
