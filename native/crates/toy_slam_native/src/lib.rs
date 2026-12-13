pub mod app;
pub mod imu_stats;
pub mod input;
mod jni_api;

pub const VERSION: &str = env!("CARGO_PKG_VERSION");
// Must match the rerun pin in native/Cargo.toml.
pub const RERUN_VERSION: &str = "0.46.1";

/// `CLOCK_BOOTTIME`, the clock of `SystemClock.elapsedRealtimeNanos()` and of
/// camera timestamps with source `REALTIME`.
pub fn boot_time_ns() -> i64 {
    let mut time = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: `time` is a valid timespec; CLOCK_BOOTTIME always exists on Linux.
    unsafe { libc::clock_gettime(libc::CLOCK_BOOTTIME, &mut time) };
    time.tv_sec * 1_000_000_000 + time.tv_nsec
}
