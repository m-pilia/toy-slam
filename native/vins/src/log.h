#pragma once

namespace vins {

enum class LogLevel
{
    Info,
    Warn,
    Error,
};

// Android log (tag toy_slam) on Android, stderr elsewhere.
void log(LogLevel level, const char *format, ...) __attribute__((format(printf, 2, 3)));

}  // namespace vins
