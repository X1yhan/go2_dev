# Go2 + RM75 实验室仿真

[打开四项实验的互动回放](examples/index.html) · [环境搭建](docs/setup.md) · [架构与扩展](docs/architecture.md) · [验收记录](docs/lab-validation.md) · [RM75-6F 实机与 SDK](docs/rm75-6f.md)

用 Go2 演示遇到临时障碍后如何绕行，用独立 RM75 工作台演示视觉定位、运动规划和放置复检。两个场景可分别运行。四项预设都不需要真机、YOLO 权重或云服务。

## 按机器人选择入口

仓库名仍为 `go2_dev`。在 Ubuntu 上按需运行下面任一命令，原来的 `./lab patrol`、`./lab pick-place`、`./lab sort` 和 `./lab palletize` 仍可用。

```bash
./lab go2 patrol
./lab rm75 pick-place
./lab rm75 sort
./lab rm75 palletize
```

做整机装配时使用 `mobile_manipulation`。首次迁移请看[独立构建和包名对照](docs/architecture.md#独立构建)。直接调用 `ros2 launch` 和 `ros2 run` 的旧脚本需要换包名。

## 先看一次完整实验

用浏览器打开本地 `examples/index.html`，也可以把这个文件单独复制到演示电脑。页面已内嵌 cgl 上的 Gazebo 实测记录，无需联网或安装 ROS。代码托管网站若只显示源码，请下载 HTML 后打开。

1. 在巡检页播放轨迹，点击重规划事件定位绕行位置，再点三个站点查看到站偏差和激光测距。
2. 切到抓放，查看蓝方块相对黄盒子的放置结果。用分类和码垛对比台面目标与动态支撑物目标。
3. 点选每一步，核对目标和复检位置。页面按记录绘图，巡检按轨迹采样点播放，机械臂按放置步骤展示。原始记录随项目保存在 [examples](examples/)。

## 在 Ubuntu 上复现

使用 Ubuntu 22.04、ROS 2 Humble 和 Gazebo Fortress。按[搭建指南](docs/setup.md)第 1～3 节准备巡检环境。机械臂另需第 4 节的 MoveIt 2、Gazebo 开发包和独立 RealMan 工作区。以下命令在项目根目录的 Bash 终端中执行。

```bash
./lab doctor
./lab go2 patrol
```

`doctor` 分类列出缺失项，任一组不完整都会返回非零。只做巡检时可跳过臂台依赖。启动脚本会按任务增量编译 `go2_navigation` 或 `rm75_manipulation` 及其依赖。请按顺序运行，避免同时写同一个构建目录。

| 命令 | 演示内容 | 这次样例的结果 |
| --- | --- | --- |
| `./lab patrol` | 配电柜 → 设备区 → 回站，途中投放货箱 | 3/3 站，轨迹 17.62 m，重规划 5 次 |
| `./lab pick-place` | 蓝方块放到黄盒子上 | 1/1 步，水平误差 25.37 mm |
| `./lab sort` | 四色方块分别摆到指定位置 | 4/4 步，最大水平误差 4.63 mm |
| `./lab palletize` | 两列方块各堆两层 | 4/4 步，最大水平误差 23.03 mm |

默认无界面。有桌面时可加 `--gui`，例如 `./lab patrol --gui`。可用 `--timeout 600` 指定超时秒数，用 `--runs /path/to/results` 指定保存目录。巡检默认限时 360 秒，臂台 1200 秒。

**共享机器上用 Ctrl+C 中止本次实验**，避免使用全局清理脚本。默认巡检、臂台的 ROS 域分别为 73、74，可用 `GO2_PATROL_ROS_DOMAIN_ID` 和 `GO2_ARM_ROS_DOMAIN_ID` 调整。同一用户、同一锁目录下的相同域有互斥保护。

## 查看结果与排错

每次运行创建独立的 `runs/<时间>-<任务>-<随机后缀>/`。通过时退出码为 0。先看 `summary.json`，再查 `console.log`。机械臂另有 `sim.log`、`moveit.log` 和 `detector.log`。成功后用浏览器打开该目录的 `index.html`。

重新生成回放时，请把 `report.json` 与同次实验的 `mission.yaml` 或 `plan.json` 放在一起。缺少复检、超出容差或任务中断会导致验收失败。详细判据见[验收记录](docs/lab-validation.md)。

## 在 Mac 或 Linux 上离线开发

建议使用 Python 3.11。根目录的 `lab` 会自动选择本地虚拟环境运行离线工具。仿真请另开未激活虚拟环境的 Ubuntu 终端。

```bash
python3.11 -m venv .venv
.venv/bin/python -m pip install -r requirements-dev.txt
./lab check
./lab replay
./lab replay examples/sort/report.json --output runs/sort.html
```

`check` 检查算法、分层、脚本语法和模型文件。修改 [HTML 模板](scripts/lab_report.html) 后先运行 `./lab replay` 更新四任务页面，再运行 `./lab check` 校验一致性。

## 开发入口

- [架构说明](docs/architecture.md)介绍节点、纯算法和仿真模型之间的依赖。
- [Go2 巡检](docs/go2_patrol.md)和[任务配置](ros2_ws/src/go2_navigation/config/go2_patrol.yaml)用于调整场地、站点和调试导航。
- [RM75 任务手册](docs/rm75_tasks.md)介绍指令、规划、场景、示教和可选扩展。
- [分模块启动指南](docs/running.md)保留遥控、航点、视觉等开发入口。[历史手册](docs/history/full-guide.md)保留早期整机和硬件实验记录。

本轮验收覆盖无界面仿真。RM75 使用辅助抓持插件，结果不能证明真机夹持可靠性或纯摩擦抓取能力。四项演示未验证四足移动与抓取的联合任务。
