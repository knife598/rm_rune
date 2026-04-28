# rm_bringup External Input Mode

This package now supports running the algorithm chain inside Docker while consuming ROS2 data published outside the container.

## What the algorithm actually consumes

The auto-aim and rune nodes still consume the project's existing interfaces:

- `image_raw` (`sensor_msgs/msg/Image`)
- `camera_info` (`sensor_msgs/msg/CameraInfo`)
- `serial/receive` (`rm_interfaces/msg/SerialReceiveData`)
- `/tf`

`/rosout` and `/parameter_events` stay as ROS2 system topics and are not part of the external-input integration target.

The image header must use `camera_optical_frame`, and the TF chain must resolve `odom_vision -> camera_optical_frame`.

## launch_params.yaml switches

Configure `config/launch_params.yaml` before launching:

```yaml
use_external_camera: true
use_external_serial: true
use_external_bridge: false

external_image_topic: /image_raw
external_camera_info_topic: /camera_info
external_serial_topic: /serial/receive
external_tf_topic: /tf

external_compressed_image_topic: /image_compressed
external_gimbal_pose_topic: /gimbal_pose
external_odom_pose_topic: /odom_pose
external_camera_pose_topic: /camera_pose
external_default_bullet_speed: 25.0
```

Mode selection:

- Direct mode: keep `use_external_bridge: false` when the external side already publishes `/image_raw`, `/camera_info`, `/serial/receive`, and `/tf`.
- Bridge mode: set `use_external_bridge: true` when the external side only provides `/image_compressed`, `/camera_pose`, `/gimbal_pose`, or `/odom_pose`.

When `use_external_camera: true` or `use_external_bridge: true`, the internal camera driver is not started.
When `use_external_serial: true` or `use_external_bridge: true`, the internal serial node is not started.
`robot_state_publisher` is still kept by default so the fixed `gimbal_link -> camera_optical_frame` chain remains available.

If you keep `namespace: ''`, external topics can stay at the global names above. If you use a non-empty namespace, either publish the external topics into the same namespace or use bridge mode to republish them into the container namespace.

## Docker and ROS2 networking

The host and the container must share the same DDS settings. A typical container start command is:

```bash
docker run -it --network=host --ipc=host \
  --privileged \
  -e ROS_DOMAIN_ID=0 \
  -e ROS_LOCALHOST_ONLY=0 \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -v /dev:/dev \
  -v /home/jwj-rune/rm_rune:/workspace \
  --name rm_rune_new_new \
  rm_rune_new_new:latest \
  /bin/bash
```

The host must use the same `ROS_DOMAIN_ID`, `ROS_LOCALHOST_ONLY`, and `RMW_IMPLEMENTATION` values.

## Recommended run flow

1. Start the external publishers on the host first.
2. Verify the host topics exist and their types are correct.
3. Enter the container, build if needed, and source the workspace.
4. Launch `ros2 launch rm_bringup bringup.launch.py`.
5. Confirm there is only one active publisher for each real data source.

Direct mode host checks:

```bash
ros2 topic info -v /image_raw
ros2 topic info -v /camera_info
ros2 topic info -v /serial/receive
ros2 topic echo /camera_info --once
ros2 topic echo /tf --once
ros2 run tf2_ros tf2_echo odom_vision camera_optical_frame
```

Bridge mode expectations:

- `/image_compressed` must be `sensor_msgs/msg/CompressedImage`
- `/camera_pose`, `/gimbal_pose`, and `/odom_pose` must be `geometry_msgs/msg/PoseStamped`
- The bridge republishes normalized `image_raw`, `camera_info`, `serial/receive`, and `/tf`

## Acceptance checks

Run these inside the container after launch:

```bash
ros2 topic info -v /image_raw
ros2 topic info -v /serial/receive
ros2 topic echo /camera_info --once
ros2 topic echo /tf --once
ros2 run tf2_ros tf2_echo odom_vision camera_optical_frame
ros2 node list
ros2 topic hz /armor_detector/armors
```

If something is wrong, check in this order:

1. DDS networking between host and container
2. Topic names and message types
3. `image_raw.header.frame_id == camera_optical_frame`
4. The TF chain from `odom_vision` to `camera_optical_frame`
5. Duplicate publishers caused by accidentally keeping the internal camera or serial node enabled

## Build notes

If you are building outside the prepared Docker image, make sure the ROS package `camera_info_manager` is installed. On Ubuntu 22.04 + ROS2 Humble this is typically:

```bash
sudo apt update
sudo apt install ros-humble-camera-info-manager ros-humble-camera-calibration
```

If you only need the external-input algorithm chain and do not want to build any internal camera or serial drivers, you can skip those packages entirely:

```bash
colcon build --symlink-install --parallel-workers 4 \
  --packages-skip hik_camera rm_camera_driver rm_serial_driver
```

Use this skip-build path only when [launch_params.yaml](/home/jwj-rune/rm_rune/src/rm_bringup/config/launch_params.yaml#L33) keeps `use_external_camera: true` and [launch_params.yaml](/home/jwj-rune/rm_rune/src/rm_bringup/config/launch_params.yaml#L35) keeps `use_external_serial: true`.
