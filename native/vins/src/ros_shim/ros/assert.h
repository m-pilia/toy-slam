// Stand-in for ROS asserts. ROS compiles ROS_ASSERT out in release builds,
// which is how upstream runs, so it is a no-op here too.
#pragma once

#include <cstdlib>

#include "../../log.h"

#define ROS_ASSERT(cond) ((void)0)
#define ROS_BREAK()                                                              \
    do                                                                           \
    {                                                                            \
        ::vins::log(::vins::LogLevel::Error, "ROS_BREAK at %s:%d", __FILE__, __LINE__); \
        std::abort();                                                            \
    } while (0)
