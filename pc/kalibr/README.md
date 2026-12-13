# Camera and camera–IMU calibration with Kalibr

Kalibr runs in its own Docker image (built from the Kalibr repository), not
in the toy_slam build container. The steps below calibrate one camera source;
repeat them per source (main camera: `pinhole-radtan`, ultrawide:
`pinhole-equi`).

## 1. Record on the phone

Overflow menu → *Calibration recording* with the source selected. This
records a session (no VINS) with exposure ≤ 3 ms, into
`Download/toy_slam/sessions/<timestamp>/` (or the app's external files
directory if Downloads is refused; the run message says where).

- Intrinsics: target static (print `april_6x6.yaml`'s AprilGrid on A3, or
  show it full screen on a monitor), move the phone slowly so the target
  covers the whole image, at several distances and tilts. 60–90 s.
- Camera–IMU: target static and well lit, the Pico breakout taped rigidly to
  the phone; excite all rotation and translation axes for 60–90 s, smoothly,
  keeping the target in view.

Measure the target and set `tagSize` in `april_6x6.yaml`.

```sh
adb pull /storage/emulated/0/Download/toy_slam/sessions/<timestamp> sessions/
```

## 2. Export for Kalibr (build container)

```sh
tools/dev.sh native/target/release/toy_slam_cli export-kalibr sessions/<timestamp> kalibr_data/<timestamp>
```

writes `cam0/<t_ns>.png` (the 640×480 frames VINS sees, timestamped at
mid-exposure of the middle row) and `imu0.csv` (the clock-mapped samples
VINS receives). Build the CLI first with
`tools/dev.sh cargo build --release --manifest-path native/Cargo.toml -p toy_slam_cli`.

## 3. Kalibr

```sh
git clone https://github.com/ethz-asl/kalibr.git
docker build -t kalibr -f kalibr/Dockerfile_ros1_20_04 kalibr
docker run -it --rm -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$PWD/kalibr_data:/data" -v "$PWD/pc/kalibr:/config:ro" kalibr
```

Inside the container (`source devel/setup.bash` first if the prompt asks):

```sh
cd /data
rosrun kalibr kalibr_bagcreater --folder <timestamp> --output-bag <timestamp>.bag
# Intrinsics (pinhole-equi for the ultrawide):
rosrun kalibr kalibr_calibrate_cameras --bag <timestamp>.bag --topics /cam0/image_raw \
    --models pinhole-radtan --target /config/april_6x6.yaml --dont-show-report
# Camera–IMU, from a camera–IMU recording and the intrinsics above:
rosrun kalibr kalibr_calibrate_imu_camera --bag <imu_timestamp>.bag \
    --cam <timestamp>-camchain.yaml --imu /config/imu_mpu6050.yaml \
    --target /config/april_6x6.yaml --dont-show-report
```

Check the reports: reprojection errors below 0.5 px, `timeshift_cam_imu`
within a few ms.

## 4. Import and install

```sh
tools/dev.sh native/target/release/toy_slam_cli import-kalibr \
    kalibr_data/<imu_timestamp>-camchain-imucam.yaml <source_key>
adb push calib/<source_key>.yaml /sdcard/Android/data/toyslam.slam/files/calib/
```

`<source_key>` is shown in the app's source chip and sheet (e.g. `id0`,
`id0-phys2`). The import maps `pinhole-radtan` to VINS `PINHOLE` and
`pinhole-equi` to `KANNALA_BRANDT`, inverts `T_cam_imu` (VINS wants the
camera pose in the IMU frame) and uses `timeshift_cam_imu` as `td` (both mean
`t_imu = t_cam + shift`). A camera-only `camchain.yaml` also imports; the
extrinsic then comes from the app's IMU mount settings.
