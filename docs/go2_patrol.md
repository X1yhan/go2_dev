# Go2 自主巡检仿真

在 Gazebo Fortress 中运行独立 Go2。默认任务为站点 A、站点 B、返回起点。
途中放置临时货箱，Go2 根据实时激光重新规划。地图中预先标注的设备由全局规划绕行。
Go2 在每个站点停留并记录位置和测距数据。

## 实验室演示

运行 `./lab patrol` 可自动验收、结束仿真并在独立目录生成回放。桌面演示可加 `--gui`。下方的调试入口会保持站姿，方便继续查看话题。两种模式的输出目录见[项目首页](../README.md)及下文。

## 启动

在已安装 ROS 2 Humble 和 Gazebo Fortress 的 Ubuntu 22.04 工作区根目录运行：

```bash
scripts/start_go2_patrol.sh
```

桌面默认打开 Gazebo 和 RViz。RViz 的蓝线是当前规划路线，绿线是里程计实测路线。
Gazebo 中橙色方箱是临时障碍，蓝色方块是已知设备，地面的色块标出站点。

SSH 或服务器上可以显式关闭图形窗口：

```bash
scripts/start_go2_patrol.sh use_gui:=false show_map:=false report_file:=/tmp/go2-patrol.json
```

终端记录放置货箱、重新规划、到站和整轮完成。默认报告存放在
`~/.local/state/go2-patrol/latest.json`，包括巡检状态、站点误差、雷达测距、
重规划事件和完整里程计轨迹。任务结束后 Go2 保持站姿，Ctrl+C 退出仿真。
长期收不到扫描、路线持续堵塞或总任务超时会停车并写出失败原因。

## 核对 Gazebo 中的物理模型

巡检入口加载 Go2 原始 URDF。巡检雷达作为机身上的 Gazebo 传感器，不增加刚体或质量。
启动脚本为巡检分配独立的 Gazebo 通信分区，ROS 2 默认使用 `ROS_DOMAIN_ID=73`。
巡检窗口和控制器可以与机械臂台架同时运行。启动日志会打印两项通信配置。
在另一终端查看巡检话题时设置 `ROS_DOMAIN_ID=73`，也可通过 `GO2_PATROL_ROS_DOMAIN_ID`
为启动脚本指定其他域。查询 Gazebo 物理模型时使用启动日志打印的 `IGN_PARTITION`：

```bash
export IGN_PARTITION=go2-patrol-1000-12345  # 换成启动日志中的实际值
ign model -m go2 -l
ign model -m go2 -j
```

原始 URDF 经 Gazebo 合并固定关节后对应 13 个刚体、12 个转动关节，总质量 16.087 kg。
其中机身 `base` 为 7.279 kg，包含原始模型合并到机身的固定部件。
巡检只启动四足关节控制器和关节状态广播器。

## 自定义站点

复制 [巡检任务配置](../ros2_ws/src/go2_navigation/config/go2_patrol.yaml)，填写站点名称和
Gazebo 世界坐标 `[x, y]`，单位为米。配置中的 `obstacles` 是矩形设备的地图边界，应与
[仿真世界](../ros2_ws/src/go2_navigation/worlds/go2_patrol.sdf) 中的实体位置对应。

```bash
scripts/start_go2_patrol.sh mission_file:="$PWD/my_patrol.yaml" demo_obstacle:=false
```

里程计提供 Go2 的仿真位姿。0.10 米网格上的 A* 规划会给已知障碍和连续扫描确认的
临时障碍留出机体空间。巡检节点只向 `/go2/patrol/cmd_vel` 发速度指令。
该演示针对已知地图的平地仿真，站点检查记录的是到达位置和测距结果。

| ROS 2 话题 | 用途 |
| --- | --- |
| `/go2/patrol/scan` | 360° 平面激光扫描 |
| `/go2/patrol/path` | 当前规划路径 |
| `/go2/patrol/trail` | Gazebo 里程计轨迹 |
| `/go2/patrol/markers` | 站点和已知设备 |
| `/go2/patrol/status` | JSON 巡检状态 |
