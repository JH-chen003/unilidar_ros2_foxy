# UniLidar SDK — ROS 2 Foxy Workspace (clean copy)

只保留 ROS 2 (ament) 的 `unitree_lidar_ros2` 套件。

建置：
```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DCMAKE_CXX_STANDARD=14 -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon list

