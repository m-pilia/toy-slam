#include "vins_capi.h"

#include <atomic>
#include <chrono>
#include <exception>
#include <memory>
#include <string>
#include <thread>

#include "log.h"
#include "runners.h"

namespace {

std::atomic<bool> instance_exists{false};

// The runners, wired as the upstream ROS topics were: tracker → estimator
// (features), tracker → pose graph (images), estimator → pose graph
// (keyframes, extrinsic).
class Pipeline
{
  public:
    Pipeline(const std::string &config_path, const std::string &vocabulary_path,
             const std::string &brief_pattern_path, const vins::Callbacks &callbacks)
    {
        pose_graph = std::make_unique<vins::PoseGraphRunner>(config_path, vocabulary_path, brief_pattern_path,
                                                             callbacks);
        vins::EstimatorRunner::Links estimator_links{
            [this](vins::KeyframeInput keyframe) { pose_graph->pushKeyframe(std::move(keyframe)); },
            [this](const Eigen::Vector3d &tic, const Eigen::Matrix3d &ric) { pose_graph->setExtrinsic(tic, ric); },
            [this] { pose_graph->newSequence(); },
        };
        estimator = std::make_unique<vins::EstimatorRunner>(config_path, callbacks, std::move(estimator_links));
        vins::TrackerRunner::Links tracker_links{
            [this](vins::FeatureFrame frame) { estimator->pushFeatures(std::move(frame)); },
            [this](double t, const cv::Mat &gray) { pose_graph->pushImage(t, gray); },
            [this] {
                estimator->restart();
                pose_graph->newSequence();
            },
        };
        tracker = std::make_unique<vins::TrackerRunner>(config_path, callbacks, std::move(tracker_links));
    }

    ~Pipeline()
    {
        tracker->shutdown();
        estimator->shutdown();
        pose_graph->shutdown();
        tracker.reset();
        estimator.reset();
        pose_graph.reset();
    }

    bool isIdle()
    {
        return tracker->isIdle() && estimator->isIdle() && pose_graph->isIdle();
    }

    std::unique_ptr<vins::PoseGraphRunner> pose_graph;
    std::unique_ptr<vins::EstimatorRunner> estimator;
    std::unique_ptr<vins::TrackerRunner> tracker;
};

}  // namespace

struct vins_handle
{
    std::string config_path;
    std::string vocabulary_path;
    std::string brief_pattern_path;
    vins::Callbacks callbacks;
    std::unique_ptr<Pipeline> pipeline;
};

extern "C" {

vins_handle *vins_create(const char *config_path, const char *vocabulary_path, const char *brief_pattern_path,
                         const vins_callbacks *callbacks, void *user)
{
    if (instance_exists.exchange(true))
    {
        vins::log(vins::LogLevel::Error, "vins_create: an instance already exists");
        return nullptr;
    }
    try
    {
        auto handle = std::make_unique<vins_handle>();
        handle->config_path = config_path;
        handle->vocabulary_path = vocabulary_path;
        handle->brief_pattern_path = brief_pattern_path;
        handle->callbacks = {*callbacks, user};
        handle->pipeline = std::make_unique<Pipeline>(handle->config_path, handle->vocabulary_path,
                                                      handle->brief_pattern_path, handle->callbacks);
        return handle.release();
    }
    catch (const std::exception &error)
    {
        vins::log(vins::LogLevel::Error, "vins_create failed: %s", error.what());
        instance_exists = false;
        return nullptr;
    }
}

void vins_push_imu(vins_handle *handle, double t, const double acc[3], const double gyr[3])
{
    handle->pipeline->estimator->pushImu(t, Eigen::Vector3d(acc[0], acc[1], acc[2]),
                                          Eigen::Vector3d(gyr[0], gyr[1], gyr[2]));
}

int vins_push_image(vins_handle *handle, double t, const uint8_t *gray, int32_t width, int32_t height,
                    int32_t stride, int wait)
{
    cv::Mat image = cv::Mat(height, width, CV_8UC1, const_cast<uint8_t *>(gray), stride).clone();
    return handle->pipeline->tracker->pushImage(t, std::move(image), wait != 0) ? 1 : 0;
}

void vins_flush(vins_handle *handle)
{
    // Two consecutive idle checks: a stage may hand work to the next one
    // between the individual checks.
    int idle_checks = 0;
    while (idle_checks < 2)
    {
        idle_checks = handle->pipeline->isIdle() ? idle_checks + 1 : 0;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

void vins_reset(vins_handle *handle)
{
    handle->pipeline.reset();
    handle->pipeline = std::make_unique<Pipeline>(handle->config_path, handle->vocabulary_path,
                                                  handle->brief_pattern_path, handle->callbacks);
}

void vins_destroy(vins_handle *handle)
{
    delete handle;
    instance_exists = false;
}

}  // extern "C"
