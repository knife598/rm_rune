docker run -it  --network=host \
  --privileged \
  -v /dev:/dev \
  -v /home/jwj-rune/rm_rune:/workspace  \
  --name rm_rune_new_new \
  rm_rune_new_new:latest \
  /bin/bash  
  
sudo rm -r build install log
colcon build --symlink-install --parallel-workers  4

docker start 3e68b98b4845
docker exec -it 3e68b98b4845 /bin/bash
cd /workspace
source install/setup.bash
ros2 launch rm_bringup bringup.launch.py

ros2 launch foxglove_bridge foxglove_bridge_launch.xml