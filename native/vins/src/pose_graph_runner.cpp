// SPDX-License-Identifier: GPL-3.0-only
// Port of upstream pose_graph_node.cpp: keeps the images of recent tracker
// frames, matches keyframes from the estimator to them by time and feeds the
// pose graph. Without loop closure, keyframes are reported with their
// odometry pose and no pose graph runs.
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>

#include "parameters.h"
#include "pose_graph.h"
#include "runners.h"

namespace pose_graph {

// Globals that upstream defines in pose_graph_node.cpp.
camodocal::CameraPtr m_camera;
Eigen::Vector3d tic;
Eigen::Matrix3d qic;
std::string BRIEF_PATTERN_FILE;
std::string POSE_GRAPH_SAVE_PATH;
int ROW;
int COL;
std::string VINS_RESULT_PATH;
int DEBUG_IMAGE;
int FAST_RELOCALIZATION;

}  // namespace pose_graph

namespace vins {

namespace pg = pose_graph;

namespace {

constexpr int kSkipFirstCount = 10;
// Bounds memory if the estimator falls behind the tracker.
constexpr size_t kMaxBufferedImages = 100;

struct TimedImage
{
    double t;
    cv::Mat gray;
};

void copyPose(const Eigen::Vector3d &position, const Eigen::Matrix3d &rotation, double position_out[3],
              double rotation_out[4])
{
    Eigen::Quaterniond q(rotation);
    for (int i = 0; i < 3; i++)
        position_out[i] = position(i);
    rotation_out[0] = q.w();
    rotation_out[1] = q.x();
    rotation_out[2] = q.y();
    rotation_out[3] = q.z();
}

}  // namespace

struct PoseGraphRunner::Impl
{
    Callbacks callbacks;
    bool loop_closure = false;
    std::unique_ptr<pg::PoseGraph> posegraph;

    std::mutex m_buf;
    std::condition_variable changed;
    std::deque<TimedImage> image_buf;
    std::deque<KeyframeInput> keyframe_buf;
    bool busy = false;
    bool stop = false;

    // Guards the pose graph and the extrinsic globals, as m_process upstream.
    std::mutex m_process;
    int frame_index = 0;
    int sequence = 1;
    int skip_first_cnt = 0;
    int skip_cnt = 0;
    int SKIP_CNT = 0;
    double SKIP_DIS = 0;
    Eigen::Vector3d last_t{-100, -100, -100};

    std::thread thread;

    bool takeMatch(KeyframeInput &keyframe, cv::Mat &image);
    void run();
    void addKeyframe(const KeyframeInput &input, const cv::Mat &image);
    void reportPoseGraph();
    void timing(vins_stage stage, double ms);
};

PoseGraphRunner::PoseGraphRunner(const std::string &config_path, const std::string &vocabulary_path,
                                 const std::string &brief_pattern_path, const Callbacks &callbacks)
    : impl(std::make_unique<Impl>())
{
    impl->callbacks = callbacks;
    cv::FileStorage fsSettings(config_path, cv::FileStorage::READ);
    impl->loop_closure = static_cast<int>(fsSettings["loop_closure"]) != 0;
    pg::ROW = fsSettings["image_height"];
    pg::COL = fsSettings["image_width"];
    // Only needed for visualization upstream; would keep every keyframe image.
    pg::DEBUG_IMAGE = 0;
    pg::FAST_RELOCALIZATION = 0;
    pg::tic = Eigen::Vector3d::Zero();
    pg::qic = Eigen::Matrix3d::Identity();
    fsSettings.release();

    if (impl->loop_closure)
    {
        pg::BRIEF_PATTERN_FILE = brief_pattern_path;
        pg::m_camera = camodocal::CameraFactory::instance()->generateCameraFromYamlFile(config_path);
        impl->posegraph = std::make_unique<pg::PoseGraph>();
        impl->posegraph->loadVocabulary(vocabulary_path);
        impl->posegraph->on_optimized = [impl = impl.get()] { impl->reportPoseGraph(); };
    }
    impl->thread = std::thread([this] { impl->run(); });
}

void PoseGraphRunner::shutdown()
{
    {
        std::lock_guard<std::mutex> lock(impl->m_buf);
        impl->stop = true;
    }
    impl->changed.notify_all();
}

PoseGraphRunner::~PoseGraphRunner()
{
    shutdown();
    impl->thread.join();
    impl->posegraph.reset();
}

void PoseGraphRunner::pushImage(double t, const cv::Mat &gray)
{
    std::lock_guard<std::mutex> lock(impl->m_buf);
    impl->image_buf.push_back({t, gray});
    while (impl->image_buf.size() > kMaxBufferedImages)
        impl->image_buf.pop_front();
}

void PoseGraphRunner::pushKeyframe(KeyframeInput keyframe)
{
    std::unique_lock<std::mutex> lock(impl->m_buf);
    if (keyframe.wait)
        impl->changed.wait(lock, [this] { return impl->keyframe_buf.empty() || impl->stop; });
    impl->keyframe_buf.push_back(std::move(keyframe));
    lock.unlock();
    impl->changed.notify_all();
}

void PoseGraphRunner::setExtrinsic(const Eigen::Vector3d &tic, const Eigen::Matrix3d &ric)
{
    std::lock_guard<std::mutex> lock(impl->m_process);
    pg::tic = tic;
    pg::qic = ric;
}

void PoseGraphRunner::newSequence()
{
    ROS_WARN("new pose graph sequence");
    std::lock_guard<std::mutex> lock(impl->m_buf);
    impl->sequence++;
    impl->image_buf.clear();
    impl->keyframe_buf.clear();
}

bool PoseGraphRunner::isIdle()
{
    {
        std::lock_guard<std::mutex> lock(impl->m_buf);
        if (impl->busy)
            return false;
        if (!impl->keyframe_buf.empty() && !impl->image_buf.empty() &&
            impl->image_buf.back().t >= impl->keyframe_buf.front().t)
            return false;
    }
    return !impl->posegraph || impl->posegraph->isOptimizationIdle();
}

// Same matching as the upstream process(): drops keyframes older than the
// oldest image and images older than the keyframe. Caller holds m_buf.
bool PoseGraphRunner::Impl::takeMatch(KeyframeInput &keyframe, cv::Mat &image)
{
    while (!image_buf.empty() && !keyframe_buf.empty())
    {
        if (image_buf.front().t > keyframe_buf.front().t)
        {
            keyframe_buf.pop_front();
            printf("throw pose at beginning\n");
            continue;
        }
        if (image_buf.back().t < keyframe_buf.front().t)
            return false;
        keyframe = std::move(keyframe_buf.front());
        keyframe_buf.clear();
        while (image_buf.front().t < keyframe.t)
            image_buf.pop_front();
        image = image_buf.front().gray;
        image_buf.pop_front();
        return true;
    }
    return false;
}

void PoseGraphRunner::Impl::run()
{
    while (true)
    {
        KeyframeInput keyframe;
        cv::Mat image;
        {
            std::unique_lock<std::mutex> lock(m_buf);
            changed.wait_for(lock, std::chrono::milliseconds(5), [this] { return stop; });
            if (stop)
                return;
            if (!takeMatch(keyframe, image))
                continue;
            busy = true;
        }
        changed.notify_all();
        addKeyframe(keyframe, image);
        {
            std::lock_guard<std::mutex> lock(m_buf);
            busy = false;
        }
        changed.notify_all();
    }
}

void PoseGraphRunner::Impl::addKeyframe(const KeyframeInput &input, const cv::Mat &image)
{
    if (skip_first_cnt < kSkipFirstCount)
    {
        skip_first_cnt++;
        return;
    }
    if (skip_cnt < SKIP_CNT)
    {
        skip_cnt++;
        return;
    }
    skip_cnt = 0;
    if ((input.position - last_t).norm() <= SKIP_DIS)
        return;
    last_t = input.position;

    vins_keyframe output{};
    output.t = input.t;
    copyPose(input.position, input.rotation, output.vio_position, output.vio_rotation);
    std::vector<float> points;
    points.reserve(3 * input.points_3d.size());
    for (const cv::Point3f &point : input.points_3d)
    {
        points.push_back(point.x);
        points.push_back(point.y);
        points.push_back(point.z);
    }
    output.point_count = static_cast<int32_t>(input.points_3d.size());
    output.points = points.data();

    int loop_index = -1;
    if (posegraph)
    {
        pg::TicToc t_keyframe;
        Eigen::Vector3d T = input.position;
        Eigen::Matrix3d R = input.rotation;
        cv::Mat keyframe_image = image;
        auto point_3d = input.points_3d;
        auto point_2d_uv = input.points_uv;
        auto point_2d_normal = input.points_normalized;
        auto point_id = input.point_ids;
        int keyframe_sequence;
        {
            std::lock_guard<std::mutex> lock(m_buf);
            keyframe_sequence = sequence;
        }
        pg::KeyFrame *keyframe = new pg::KeyFrame(input.t, frame_index, T, R, keyframe_image, point_3d, point_2d_uv,
                                                  point_2d_normal, point_id, keyframe_sequence);
        Eigen::Vector3d P;
        Eigen::Matrix3d corrected_R;
        {
            std::lock_guard<std::mutex> lock(m_process);
            posegraph->addKeyFrame(keyframe, 1);
            keyframe->getPose(P, corrected_R);
        }
        output.index = keyframe->index;
        if (keyframe->has_loop)
            loop_index = keyframe->loop_index;
        copyPose(P, corrected_R, output.position, output.rotation);
        timing(VINS_STAGE_KEYFRAME, t_keyframe.toc());
    }
    else
    {
        output.index = frame_index;
        copyPose(input.position, input.rotation, output.position, output.rotation);
    }
    frame_index++;

    if (callbacks.functions.on_keyframe)
        callbacks.functions.on_keyframe(callbacks.user, &output);
    if (loop_index >= 0 && callbacks.functions.on_loop)
        callbacks.functions.on_loop(callbacks.user, output.index, loop_index);
}

// Runs on the pose graph's optimization thread.
void PoseGraphRunner::Impl::reportPoseGraph()
{
    timing(VINS_STAGE_POSE_GRAPH, posegraph->last_optimization_ms);
    if (!callbacks.functions.on_pose_graph)
        return;
    auto poses = posegraph->getPoses();
    std::vector<int32_t> indices;
    std::vector<double> values;
    indices.reserve(poses.size());
    values.reserve(7 * poses.size());
    for (const auto &[index, position, rotation] : poses)
    {
        double p[3], q[4];
        copyPose(position, rotation, p, q);
        indices.push_back(index);
        values.insert(values.end(), p, p + 3);
        values.insert(values.end(), q, q + 4);
    }
    callbacks.functions.on_pose_graph(callbacks.user, static_cast<int32_t>(indices.size()), indices.data(),
                                      values.data());
}

void PoseGraphRunner::Impl::timing(vins_stage stage, double ms)
{
    if (callbacks.functions.on_timing)
        callbacks.functions.on_timing(callbacks.user, stage, ms);
}

}  // namespace vins
