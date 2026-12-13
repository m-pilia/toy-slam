// SPDX-License-Identifier: GPL-3.0-only
// Port of upstream feature_tracker_node.cpp: tracks every frame, publishes at
// FREQ, skips the first frame and restarts on time gaps.
#include <cmath>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>

#include "feature_tracker.h"
#include "runners.h"

namespace vins {

namespace ft = feature_tracker;

namespace {

constexpr size_t kMaxQueuedFrames = 2;

struct QueuedFrame
{
    double t;
    cv::Mat gray;
    bool wait;
};

}  // namespace

struct TrackerRunner::Impl
{
    Callbacks callbacks;
    Links links;
    ft::FeatureTracker tracker;

    std::mutex mutex;
    std::condition_variable changed;
    std::deque<QueuedFrame> queue;
    bool busy = false;
    bool stop = false;

    double first_image_time = 0;
    int pub_count = 1;
    bool first_image_flag = true;
    double last_image_time = 0;
    bool init_pub = false;

    std::thread thread;

    void run();
    void process(const QueuedFrame &frame);
    void reportFeatures(double t, bool published);
};

TrackerRunner::TrackerRunner(const std::string &config_path, const Callbacks &callbacks, Links links)
    : impl(std::make_unique<Impl>())
{
    ft::readParameters(config_path);
    impl->callbacks = callbacks;
    impl->links = std::move(links);
    impl->tracker.readIntrinsicParameter(ft::CAM_NAMES[0]);
    impl->thread = std::thread([this] { impl->run(); });
}

void TrackerRunner::shutdown()
{
    {
        std::lock_guard<std::mutex> lock(impl->mutex);
        impl->stop = true;
    }
    impl->changed.notify_all();
}

TrackerRunner::~TrackerRunner()
{
    shutdown();
    impl->thread.join();
}

bool TrackerRunner::pushImage(double t, cv::Mat gray, bool wait)
{
    std::unique_lock<std::mutex> lock(impl->mutex);
    if (wait)
        impl->changed.wait(lock, [this] { return impl->queue.size() < kMaxQueuedFrames || impl->stop; });
    else if (impl->queue.size() >= kMaxQueuedFrames)
        return false;
    impl->queue.push_back({t, std::move(gray), wait});
    lock.unlock();
    impl->changed.notify_all();
    return true;
}

bool TrackerRunner::isIdle()
{
    std::lock_guard<std::mutex> lock(impl->mutex);
    return impl->queue.empty() && !impl->busy;
}

void TrackerRunner::Impl::run()
{
    while (true)
    {
        QueuedFrame frame;
        {
            std::unique_lock<std::mutex> lock(mutex);
            changed.wait(lock, [this] { return !queue.empty() || stop; });
            if (stop)
                return;
            frame = std::move(queue.front());
            queue.pop_front();
            busy = true;
        }
        changed.notify_all();
        process(frame);
        {
            std::lock_guard<std::mutex> lock(mutex);
            busy = false;
        }
        changed.notify_all();
    }
}

void TrackerRunner::Impl::process(const QueuedFrame &frame)
{
    const double t = frame.t;
    if (first_image_flag)
    {
        first_image_flag = false;
        first_image_time = t;
        last_image_time = t;
        return;
    }
    if (t - last_image_time > 1.0 || t < last_image_time)
    {
        ROS_WARN("image discontinue! reset the feature tracker!");
        first_image_flag = true;
        last_image_time = 0;
        pub_count = 1;
        links.restart();
        return;
    }
    last_image_time = t;
    if (std::round(1.0 * pub_count / (t - first_image_time)) <= ft::FREQ)
    {
        ft::PUB_THIS_FRAME = true;
        if (std::abs(1.0 * pub_count / (t - first_image_time) - ft::FREQ) < 0.01 * ft::FREQ)
        {
            first_image_time = t;
            pub_count = 0;
        }
    }
    else
        ft::PUB_THIS_FRAME = false;

    ft::TicToc t_r;
    tracker.readImage(frame.gray, t);
    for (unsigned int i = 0;; i++)
    {
        if (!tracker.updateID(i))
            break;
    }
    // Before publishing, which may wait for the estimator in offline mode.
    const double tracker_ms = t_r.toc();

    bool published = false;
    if (ft::PUB_THIS_FRAME)
    {
        pub_count++;
        FeatureFrame features{t, {}, frame.wait};
        for (unsigned int j = 0; j < tracker.ids.size(); j++)
        {
            if (tracker.track_cnt[j] > 1)
            {
                Eigen::Matrix<double, 7, 1> xyz_uv_velocity;
                xyz_uv_velocity << tracker.cur_un_pts[j].x, tracker.cur_un_pts[j].y, 1, tracker.cur_pts[j].x,
                    tracker.cur_pts[j].y, tracker.pts_velocity[j].x, tracker.pts_velocity[j].y;
                features.features[tracker.ids[j]].emplace_back(0, xyz_uv_velocity);
            }
        }
        // The first published frame has no optical flow velocity.
        if (!init_pub)
            init_pub = true;
        else
        {
            links.image(t, frame.gray);
            links.features(std::move(features));
            published = true;
        }
    }
    if (callbacks.functions.on_timing)
        callbacks.functions.on_timing(callbacks.user, VINS_STAGE_TRACKER, tracker_ms);
    reportFeatures(t, published);
}

void TrackerRunner::Impl::reportFeatures(double t, bool published)
{
    if (!callbacks.functions.on_features)
        return;
    const size_t count = tracker.ids.size();
    std::vector<int32_t> ids(count), track_counts(count);
    std::vector<float> normalized(2 * count), pixels(2 * count);
    for (size_t j = 0; j < count; j++)
    {
        ids[j] = tracker.ids[j];
        track_counts[j] = tracker.track_cnt[j];
        normalized[2 * j] = tracker.cur_un_pts[j].x;
        normalized[2 * j + 1] = tracker.cur_un_pts[j].y;
        pixels[2 * j] = tracker.cur_pts[j].x;
        pixels[2 * j + 1] = tracker.cur_pts[j].y;
    }
    vins_features features{t,
                           static_cast<int32_t>(count),
                           ids.data(),
                           normalized.data(),
                           pixels.data(),
                           track_counts.data(),
                           published ? 1 : 0};
    callbacks.functions.on_features(callbacks.user, &features);
}

}  // namespace vins
