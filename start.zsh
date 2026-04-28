# 只使用挂载 /home/jwj-rune/rm_rune -> /workspace 的容器
# 当前已存在的对应容器：
#   name: rm_rune_new_new
#   id:   3e68b98b4845

# 首次创建容器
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

# 启动并进入已有容器
docker start rm_rune_new_new
docker exec -it -w /workspace rm_rune_new_new /bin/bash

# 容器内环境
cd /workspace
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

# 重编译
rm -rf build install log
colcon build --symlink-install --parallel-workers 4
source install/setup.bash

# 启动算法与可视化
ros2 launch rm_bringup bringup.launch.py
ros2 launch foxglove_bridge foxglove_bridge_launch.xml

# 打符模式
ros2 service call /rune_detector/set_mode rm_interfaces/srv/SetMode "{mode: 2}"
ros2 service call /rune_solver/set_mode rm_interfaces/srv/SetMode "{mode: 2}"

enum VisionMode {
  AUTO_AIM_RED = 0,
  AUTO_AIM_BLUE = 1,
  SMALL_RUNE_RED = 2,
  SMALL_RUNE_BLUE = 3,
  BIG_RUNE_RED = 4,
  BIG_RUNE_BLUE = 5,
};
