# Playground SLAM application

This project is a quick&dirty application to test an external IMU
([pico-imu](https://github.com/m-pilia/pico-imu), a USB HID sensor hub) on an Android phone by
running a SLAM pipeline (VINS-Mono) with it.

## Build

The host needs only `docker` and `adb`.

```sh
tools/dev.sh tools/make_debug_keystore.sh    # once: .keystore/debug.keystore
tools/dev.sh ./gradlew assembleDebug         # -> app/build/outputs/apk/debug/app-debug.apk
tools/dev.sh cargo test --manifest-path native/Cargo.toml
tools/dev.sh sh -c 'cd native && cargo clippy --all-targets && cargo fmt --check'
tools/dev.sh cargo build --release --manifest-path native/Cargo.toml -p toy_slam_cli
```

## Use

Recordings land in `/storage/emulated/0/Download/toy_slam/` or
`/sdcard/Android/data/toyslam.slam/files/toy_slam/sessions/`.

See [pc/kalibr/README.md](pc/kalibr/README.md) for calibration instructions.


`toy_slam_cli` runs the same pipeline as the app:

```sh
tools/dev.sh native/target/release/toy_slam_cli euroc <MH_01_easy dir> \
    --config native/vins/upstream/config/euroc/euroc_config.yaml --out <dir>
tools/dev.sh native/target/release/toy_slam_cli replay <session> [--every-frame] [--config <yaml>] --out <dir>
tools/dev.sh pc/eval/euroc_check.sh <MH_01_easy dir>    # run + evo_ape
```

## Licence

The original code is made available under a [MIT LICENSE](LICENSE).

VINS-Mono (`native/vins/upstream/`) and the runners adapted from its ROS nodes
(`native/vins/src/*_runner.cpp`) are GPLv3. CamOdoCal is CC-BY-SA, DBoW2 is CC BY-NC-SA. See
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for details.
