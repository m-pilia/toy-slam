// Threads replacing the three upstream ROS nodes. Each runner's .cpp includes
// only its own upstream module, whose globals would clash with the others';
// this header carries the module-neutral types passed between them.
#pragma once

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include "vins_capi.h"

namespace vins {

struct Callbacks
{
    vins_callbacks functions;
    void *user;
};

// feature id → (camera id, [x, y, z, u, v, velocity x, velocity y]), as the
// estimator consumes it.
using FeatureMap = std::map<int, std::vector<std::pair<int, Eigen::Matrix<double, 7, 1>>>>;

struct FeatureFrame
{
    double t;
    FeatureMap features;
    // Offline mode: the receiver applies backpressure instead of dropping.
    bool wait;
};

struct KeyframeInput
{
    double t;
    Eigen::Vector3d position;
    Eigen::Matrix3d rotation;
    std::vector<cv::Point3f> points_3d;
    std::vector<cv::Point2f> points_uv;
    std::vector<cv::Point2f> points_normalized;
    std::vector<double> point_ids;
    bool wait;
};

class PoseGraphRunner
{
  public:
    PoseGraphRunner(const std::string &config_path, const std::string &vocabulary_path,
                    const std::string &brief_pattern_path, const Callbacks &callbacks);
    ~PoseGraphRunner();
    // Images of published tracker frames; keyframes are matched to them by time.
    void pushImage(double t, const cv::Mat &gray);
    void pushKeyframe(KeyframeInput keyframe);
    void setExtrinsic(const Eigen::Vector3d &tic, const Eigen::Matrix3d &ric);
    // The odometry restarted in a new frame; later keyframes start a new
    // sequence of the pose graph.
    void newSequence();
    bool isIdle();
    // Unblocks waiting calls and lets the thread exit; the destructor joins.
    void shutdown();

  private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

class EstimatorRunner
{
  public:
    struct Links
    {
        std::function<void(KeyframeInput)> keyframe;
        std::function<void(const Eigen::Vector3d &tic, const Eigen::Matrix3d &ric)> extrinsic;
        std::function<void()> failure;
    };

    EstimatorRunner(const std::string &config_path, const Callbacks &callbacks, Links links);
    ~EstimatorRunner();
    void pushImu(double t, const Eigen::Vector3d &acc, const Eigen::Vector3d &gyr);
    void pushFeatures(FeatureFrame frame);
    // Clears buffers and state after an input discontinuity.
    void restart();
    bool isIdle();
    // Unblocks waiting calls and lets the thread exit; the destructor joins.
    void shutdown();

  private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

class TrackerRunner
{
  public:
    struct Links
    {
        std::function<void(FeatureFrame)> features;
        std::function<void(double t, const cv::Mat &gray)> image;
        std::function<void()> restart;
    };

    TrackerRunner(const std::string &config_path, const Callbacks &callbacks, Links links);
    ~TrackerRunner();
    // Takes ownership of gray. Returns false if the frame was dropped.
    bool pushImage(double t, cv::Mat gray, bool wait);
    bool isIdle();
    // Unblocks waiting calls and lets the thread exit; the destructor joins.
    void shutdown();

  private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

}  // namespace vins
