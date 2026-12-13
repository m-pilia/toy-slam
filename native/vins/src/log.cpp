#include "log.h"

#include <cstdarg>
#include <cstdio>

#ifdef __ANDROID__
#include <android/log.h>
#endif

namespace vins {

void log(LogLevel level, const char *format, ...)
{
    va_list args;
    va_start(args, format);
#ifdef __ANDROID__
    int priority = level == LogLevel::Info   ? ANDROID_LOG_INFO
                   : level == LogLevel::Warn ? ANDROID_LOG_WARN
                                             : ANDROID_LOG_ERROR;
    __android_log_vprint(priority, "toy_slam", format, args);
#else
    const char *prefix = level == LogLevel::Info ? "I" : level == LogLevel::Warn ? "W" : "E";
    std::fprintf(stderr, "[vins %s] ", prefix);
    std::vfprintf(stderr, format, args);
    std::fputc('\n', stderr);
#endif
    va_end(args);
}

}  // namespace vins
