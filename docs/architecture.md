# 架构说明

## 从哪里开始改

`go2_dev` 使用一个 Git 仓库和一个 ROS 2 工作空间。下表中路径相对 `ros2_ws/src/`。箭头表示左边依赖右边。

```text
go2_navigation    → go2_control  → go2_description
rm75_manipulation → rm75_control → rm75_description
mobile_manipulation → go2_control + rm75_control + 两个模型包
```

`robot_sim_common` 提供控制接口 XML、参数读取与控制器启动函数。Go2 仿真、臂台和整机各自使用这些函数。`go2_vision` 与 `vision_sim` 保持原有消息与节点入口，基础巡检和工作台都可以跳过它们。

| 要改的功能 | 包 | 入口或资源 |
|---|---|---|
| Go2 外观、关节 | `go2_description` | `urdf/`、`dae/`、`display.launch.py` |
| 步态、键盘、传感器 | `go2_control` | `go2_trot.py`、`go2_teleop.py`、`gazebo.launch.py` |
| 巡检、航点 | `go2_navigation` | `go2_patrol.launch.py`、`go2_route.launch.py`、`config/` |
| RM75 装配、夹爪 | `rm75_description` | `build_arm_model.py`、`urdf/rm75_parallel_85.urdf`、`rm75_description/assets.py` |
| 回零、示教、控制器 | `rm75_control` | `arm_bench_home.py`、`arm_bench_teleop.py`、`config/arm_controllers.yaml` |
| 工作台、抓取、MoveIt | `rm75_manipulation` | `arm_bench.launch.py`、`arm_moveit.launch.py`、`scripts/arm_bench/`、`src/` |
| 狗载臂 | `mobile_manipulation` | `display_arm.launch.py`、`gazebo.launch.py`、`config/go2_arm_controllers.yaml`、抓球脚本 |

## 独立构建

Ubuntu 上先按[环境搭建](setup.md)准备 ROS 2 Humble。进入 `ros2_ws`，选择一条构建命令，再加载工作区。首次迁移建议使用新工作区，避免旧安装中的同名 launch 或节点干扰验证。

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install --packages-up-to go2_navigation
colcon build --symlink-install --packages-up-to rm75_manipulation
colcon build --symlink-install --packages-up-to mobile_manipulation
source install/setup.bash
```

`--packages-up-to` 会带上仓库内的上游包。只运行 `--packages-select go2_description` 仅安装机器狗模型。完整构建使用 `colcon build --symlink-install`。旧的 `ros2 run go2_description ...` 或 `ros2 launch go2_description ...` 按表中入口换包名。独立 Go2 和狗载臂都提供 `gazebo.launch.py`，由包名决定装配方式。

```bash
ros2 launch go2_control gazebo.launch.py use_gui:=false
ros2 launch mobile_manipulation gazebo.launch.py use_gui:=false auto_forward:=false
```

分别运行两条命令。整机默认挂臂，需要外部 RealMan 模型，可用 `RM_ROBOT_ROOT` 指向包含 `rm_description` 的目录。整机向 `go2_control` 提供装配函数、附加关节和控制器启动顺序，独立 Go2 无需查找任何 RM75 资源。工作台的 MoveIt 读取工作台生成的 URDF，不能用于证明整机移动抓取成功。

## Go2 导航

[go2_navigation](../ros2_ws/src/go2_navigation/scripts/go2_navigation/) 随巡检和航点节点安装。
两个导航节点共享里程计解析，各自保留原来的速度话题和控制策略。

```text
go2_follow_route.py → odometry.py + waypoints.py → /cmd_vel
go2_patrol_node.py  → odometry.py + sensors.py → patrol.py + planner.py
                   → /go2/patrol/cmd_vel、路径、轨迹、标记和 JSON 报告
```

- 修改地图和站点结构看 `mission.py`。两种 YAML 的读取与校验都在 `config.py`，巡检站点的净空校验复用 `GridPlanner`。
- 修改航点到达判定看 `waypoints.py`。巡检停留、重规划触发和任务进度在 `patrol.py`，栅格占用、障碍过期和 A* 搜索在 `planner.py`。
- 排查激光与里程计错位看 `sensors.py`。仿真时间戳（纳秒）用于匹配最近位姿，单调时钟（秒）用于判断数据是否过期。倾斜时的扫描仍参与停车判断，`mapping_hits=None` 表示跳过地图更新，空元组表示本帧可以更新但没有近处命中。
- 修改 Gazebo 障碍物演示、RViz 发布或报告写入看 `go2_patrol_node.py`。原来的 `go2_patrol.py` 和 `go2_waypoints.py` 保留导入兼容性，新代码直接引用对应模块。

首次更新后在 `ros2_ws` 执行 `colcon build --symlink-install --packages-up-to go2_navigation` 并重新加载 `install/setup.bash`。运行步骤见[巡检演示](go2_patrol.md)和[航点说明](running.md#独立-go2-按航点自主行走)。

## 仿真模型与 Launch

各包的 Python 模型模块 由 `ament_cmake_python` 安装。Launch 文件负责声明参数、启动进程、桥接话题和安排控制器启动顺序。模型生成可以直接传入 URDF 字符串做离线测试。

| 修改目标 | 文件 |
|---|---|
| Go2 相机、雷达、足端接触与里程计 | `go2_control/go2_control/go2.py` |
| 独立臂台 RGB-D、抓取插件与 MoveIt 模型 | `rm75_manipulation/rm75_manipulation/bench.py` |
| 位置指令、关节状态接口及控制器插件 | `robot_sim_common/robot_sim_common/control.py`，修改后核对 `config/*controllers.yaml` |
| 布尔参数和控制器启动超时 | `robot_sim_common/robot_sim_common/launch_helpers.py` |

## 狗载视觉

[go2_perception](../ros2_ws/src/go2_vision/scripts/go2_perception/) 与视觉节点一起安装。标定和在线检测共同使用 `detection.py` 的红球分割，最小面积由调用方传入。标定和定位共用 `geometry.py` 的坐标变换和地面拟合。

`target_localizer.py` 处理 TF、数据接收、平面有效期、滤波和消息发布。`localization.py` 根据 `prefer_ground` 决定先尝试地面求交还是框内点云，成功即返回，两者都不可用时尝试单目估距。独立实验台 `vision_sim` 继续使用自己的深度图定位和消息类型。

更新两套模块后，在已加载 ROS 2 环境的 `ros2_ws` 下执行以下命令。

```bash
colcon build --symlink-install --packages-up-to go2_navigation go2_vision
source install/setup.bash
```

## 离线验证

`./lab check` 会运行[包边界测试](../tests/test_package_boundaries.py)，检查三个独立目标的依赖、跨包导入和启动时的包查找，防止完整工作区掩盖缺失声明。

在仓库根目录运行 `scripts/check_project.sh`。其中 [依赖测试](../tests/test_architecture.py) 检查导航包和机械臂核心模块的静态导入，包括函数内部的导入。导航包只有 `config.py` 使用 PyYAML，其余模块只引用标准库和包内算法。传感器回归测试见 [test_go2_sensors.py](../tests/test_go2_sensors.py)。

[模型测试](../tests/test_simulation_models.py) 从生成的 XML 读取关节接口并与实际 YAML 对照。[视觉测试](../tests/test_go2_perception.py) 使用合成图像和点云检查检测、坐标变换、地面拟合和定位回退。

## RM75 工作台

```text
./lab pick-place | sort | palletize
  → scripts/lab.py                           隔离通信、记录日志、超时与验收
  → scripts/start_arm_bench.sh               构建并加载 ROS 和 RealMan 工作区
  → scripts/arm_bench_supervisor.py          管理仿真、MoveIt、检测器和前台任务
  → arm_bench_task.py                        生成或读取任务计划
  → arm_bench/tasks.py + task_ros.py         逐步执行，遇错停止并记录原因
  → grasp.py → vision.py / world.py / skills.py
```

| 想修改的行为 | 在 `rm75_manipulation/scripts/arm_bench/` 下查看 |
|---|---|
| 中文指令、分类和码垛布局 | `language.py`、`tasks.py` |
| 物体尺寸、颜色、夹爪行程 | `objects.py`、`palette.py`，夹爪参数在 `rm75_description/rm75_description/grippers.py` |
| 深度单位、帧时间差、像素测距 | `rgbd.py`、`detection.py`、`vision.py` |
| 碰撞场景和运动执行 | `world.py`、`skills.py` |
| 抓取、搬运与放置复检 | `grasp.py`、`execution.py` |

每轮的 URDF 和 SRDF 由同一次装配产生，路径经环境变量传递。无界面任务使用 424×240、15 Hz 的 RGB-D 配置，桌面保持 640×360、30 Hz。Gazebo 桥发布可靠图像，任务执行器与配套检测器使用深度为 2 的可靠订阅，仍检查时间差、帧有效期和采集时刻的 TF。单独启动检测器时保留传感器默认 QoS。

在 Humble 的 MoveIt 2.5.10 上，控制器插件可能在最后一个回调组销毁前卸载。启动文件仅在检测到该版本库时为 `move_group` 进程保留动态库引用。其他节点、系统环境和其他版本均不修改。运行结束按任务、检测、MoveIt、Gazebo 的逆启动顺序释放进程。ROS Launch 由父进程转发中断，避免子节点清理时重复收到中断。

## 任务记录

`scripts/lab_reports.py` 对比报告和任务配置，`scripts/lab_report.html` 把校验结果绘制为可离线打开的页面。每次运行使用全新目录，`summary.json` 记录整轮是否通过。仅有 `report.json` 不能证明进程已正常退出。

- 巡检校验站点顺序、坐标、到站误差、激光回波、重规划事件和返回终点。轨迹采样与时间不是一一对应的，回放以采样点为单位。
- 臂台校验动作数量、释放状态、各步复检坐标和误差。上层方块的目标来自支撑物实测位置，可能与计划格点不同。比较时使用 `placement_goal`，原始计划保留在 `plan.json`。

[早期分层分析和话题表](history/architecture.md)与[历史架构图](architecture.html)保留供追溯。当前任务定义以本页、代码及[任务手册](rm75_tasks.md)为准。
