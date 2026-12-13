# toy_slam — Android spike

Sideloadable Android app (Fairphone 6, /e/OS, arm64 only) that streams a
camera and the pico-imu over USB, shows both live, and records IMU
samples plus 4× downscaled JPEG frames to a [Rerun](https://rerun.io) `.rrd`
file. It answers the open questions before the VINS-Mono port; see
[Findings](#findings).

## Build

The host needs only `docker` and `adb`. Everything else (JDK 21, Android SDK
and NDK, Rust, `cargo-ndk`) lives in the image built from
`container/Containerfile`; `tools/dev.sh <cmd…>` builds the image if missing
and runs the command in the repository root. Caches (Gradle, Cargo registry)
live in `~/.cache/toy_slam_build`.

```sh
tools/dev.sh tools/make_debug_keystore.sh    # once: .keystore/debug.keystore
tools/dev.sh ./gradlew assembleDebug         # → app/build/outputs/apk/debug/app-debug.apk
tools/dev.sh cargo test --manifest-path native/Cargo.toml
tools/dev.sh sh -c 'cd native && cargo clippy --all-targets && cargo fmt --check'
```

Gradle runs `cargoNdkBuild` before every build, which cross-compiles
`native/` with `cargo ndk` into `app/build/rustJniLibs`.

Pinned versions: Debian trixie, OpenJDK 21, platform `android-37.2`,
build-tools 37.0.0, NDK r30 (`30.0.16248370`), Rust 1.100.1, cargo-ndk
4.1.2, Gradle 9.9.4, AGP 9.5.3, Kotlin 2.5.0, Compose BOM 2026.12.00, Rerun
0.46.1. They are kept in `container/Containerfile`,
`native/rust-toolchain.toml`, `gradle/wrapper/gradle-wrapper.properties`,
`gradle/libs.versions.toml` and `app/build.gradle.kts`, which must agree.

## Install

The phone's USB-C port is taken by the IMU, so use wireless debugging:
enable developer options and *Wireless debugging*, then

```sh
adb pair <ip>:<pairing port>     # code shown on the phone
adb connect <ip>:<port>
adb install -r app/build/outputs/apk/debug/app-debug.apk
```

All builds are signed with the project debug keystore, so `adb install -r`
keeps working across rebuilds and clean clones that share the keystore.

Logs: `adb logcat -s toy_slam`.

## Use

Connect the Pico with a USB-C OTG adapter (or a USB-C ↔ micro-B cable).
Plugging it in offers to open the app; accepting grants USB permission. The
*Connect* button in the IMU panel looks for an already attached device.

**Live** tab (landscape): camera preview on the left; on the right:

- *Camera source*: every source found by the probe (camera IDs, physical
  cameras of logical cameras, and logical cameras at their minimum zoom
  ratio), labelled with facing, focal length, horizontal FOV and fixed focus.
  *Open* / *Close*. The camera status shows size, FPS, timestamp source,
  OIS and video stabilization as reported in the capture results, zoom ratio,
  active physical camera, exposure, rolling-shutter skew and delivery latency
  (last, median and p99 over the last 300 frames).
- *IMU*: connection state, accel (m/s²), gyro (rad/s), temperature (°C),
  reports/s and the largest gap between consecutive Pico timestamps per
  sensor over the last second, the spread of (host rx − Pico timestamp) over
  the last second, and the feature readback after configuration (accel 5 ms,
  gyro 5 ms, temperature 1000 ms).
- *Record* / *Stop*: records whatever is running into
  `Download/toy_slam/<yyyy-mm-dd_hh-mm-ss>.rrd`; shows elapsed time, frames,
  IMU samples, dropped frames and events, JPEG size and the time of the last
  downscale. Recording also stops when the app goes to the background.
  *Test .rrd* writes 10 s of synthetic data to
  `Download/toy_slam/<timestamp>_test.rrd`.

**Cameras** tab: the full probe report and *Save report*, which writes
`Download/toy_slam/<timestamp>_cameras.json`.

If the app may not create files in `Download/` directly, it records into its
own storage and copies the file into `Download/toy_slam/` through MediaStore
when the recording stops.

## Recordings

```sh
adb pull /storage/emulated/0/Download/toy_slam/
pip install rerun-sdk==0.46.1
rerun Download/toy_slam/<file>.rrd
```

Timelines: `boot_time` (ns since phone boot, `CLOCK_BOOTTIME`; images at the
sensor timestamp, IMU at USB reception) and `pico_time` (ns since Pico boot,
IMU only).

| Entity | Content |
|--------|---------|
| `/camera/image` | JPEG, 4× downscaled, sensor orientation |
| `/camera/exposure_ms`, `/camera/rolling_shutter_skew_ms` | from the capture result with the same sensor timestamp |
| `/camera/delivery_latency_ms` | `elapsedRealtimeNanos()` at `onImageAvailable` − image timestamp |
| `/camera/active_physical_id` | on change |
| `/imu/accel`, `/imu/gyro` | m/s², rad/s; series named x, y, z |
| `/imu/temperature` | °C |
| `/diag/usb_offset_ms` | (host rx − Pico timestamp) − first value of the recording |
| `/diag/dropped_frames` | cumulative, 1 Hz |
| `/meta` | device, app, camera source and characteristics, pico-imu readback |
| `/log` | USB, camera and recording events |

## Layout

- `native/crates/pico_hid`: pico-imu HID protocol (feature and input
  reports, unit conversions), no dependencies.
- `native/crates/toy_slam_native`: the JNI library — YUV_420_888 downscale
  and JPEG (`frame`), live IMU statistics (`imu_stats`), the Rerun recorder
  thread (`recorder`) and the `Java_toyslam_spike_Native_*` exports
  (`jni_api`).
- `app/`: Kotlin — Compose UI, Camera2 probe and streaming, USB host access,
  file locations. No protocol or image processing.

## Findings

- Rerun 0.46.1 on Android: builds unchanged with `default-features = false,
  features = ["sdk"]`. TLS (`aws-lc-sys`, via `re_grpc_client` and `re_tls`)
  cannot be disabled through features but cross-compiles with NDK r30 under
  `cargo ndk` without extra setup; no `libc++_shared.so` needed. The JNI
  library is ≈ 6.3 MB. File output on the phone: …
- Cameras listed / openable, and which one is the ultrawide: …
- Ultrawide usable by a third-party app (how: listed ID, physical ID, zoom
  ratio): …
- Timestamp source per camera: …
- OIS / video stabilization can be turned off (per source): …
- Rolling-shutter skew and typical exposure: …
- Frame delivery latency (median, p99): …
- IMU over USB: report rates, Pico timestamp gaps, `usb_offset` spread
  (median, p99): …
- `.rrd` size per minute: …
- Anything that changes the VINS-Mono plan: …
