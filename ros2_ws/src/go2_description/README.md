# Unitree Go2 模型

本包保留 Go2 的 URDF、网格、Xacro 和 RViz 展示配置。在已加载 ROS 2 Humble 的 `ros2_ws` 下执行以下命令。

```bash
colcon build --symlink-install --packages-up-to go2_description
source install/setup.bash
ros2 launch go2_description display.launch.py
```

步态与 Gazebo 在 `go2_control`，巡检和航点在 `go2_navigation`，狗载臂装配在 `mobile_manipulation`。参见[包名对照表](../../../docs/architecture.md)。

## 碰撞模型

原始 Go2 模型的大腿碰撞盒尺寸为 `0.213 0.0245 0.034`。上游曾建议在训练实验中尝试 `0.11 0.0245 0.034` 以减少大小腿相碰。修改前请核对当前 URDF 的实际尺寸，并在独立实验模型中验证，避免影响巡检基线。
