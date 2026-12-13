// Stand-in for ROS logging, so the upstream sources keep their includes.
#pragma once

#include <sstream>

#include "../../log.h"

// Compiled out: upstream logs several debug lines per frame.
#define ROS_DEBUG(...) ((void)0)
#define ROS_DEBUG_STREAM(args) ((void)0)

#define ROS_INFO(...) ::vins::log(::vins::LogLevel::Info, __VA_ARGS__)
#define ROS_WARN(...) ::vins::log(::vins::LogLevel::Warn, __VA_ARGS__)
#define ROS_ERROR(...) ::vins::log(::vins::LogLevel::Error, __VA_ARGS__)

#define VINS_ROS_STREAM(level, args)                                   \
    do                                                                 \
    {                                                                  \
        std::ostringstream vins_stream_;                               \
        vins_stream_ << args;                                          \
        ::vins::log(level, "%s", vins_stream_.str().c_str());          \
    } while (0)
#define ROS_INFO_STREAM(args) VINS_ROS_STREAM(::vins::LogLevel::Info, args)
#define ROS_WARN_STREAM(args) VINS_ROS_STREAM(::vins::LogLevel::Warn, args)
#define ROS_ERROR_STREAM(args) VINS_ROS_STREAM(::vins::LogLevel::Error, args)
