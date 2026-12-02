# RM75 + RGB-D + 夹爪：视觉语言任务

2026-12-02。功能已合入 Go2 项目的 `main`。保留 Go2 整车入口及原来的双物体机械臂台，新增四色方块场景、任务计划与学习策略评估接口。Ubuntu 日常工作区为 `~/go2_dev`，验收报告与示教样本归档在 `~/go2-rm75-validation-2026-12-02`。

## 能力与验证边界

| 路径 | 已实现 | 本次验证 |
| --- | --- | --- |
| 经典视觉语言操作 | 中文指令/JSON → RGB-D 视觉 → MoveIt → 抓放/分类摆放/两层码垛 → 放置复检 | Ubuntu Gazebo 实跑，见下文记录 |
| 学习型 VLA | 本地 SmolVLA + 保存的预/后处理器 → 八维动作校验 → MoveIt | 动作协议和数据格式测试；未加载权重或评估成功率 |
| 示教数据 | 同步 RGB/深度/关节/控制器期望位置采集，导出本地 LeRobot 数据集 | Ubuntu ROS 采集完成 126 帧。LeRobot 导出待验证 |
| 真实硬件 | 工具参数、坐标契约与接入要求 | 没有连接 RM75、相机或夹爪，不宣称硬件部署完成 |

经典路径是**规则语言 + 几何技能**，不是训练出来的端到端 VLA。学习路径需要本机 RM75 示教数据和微调权重；通用 SmolVLA 权重不是 RM75 的即用控制器。官方也要求针对具体任务采集和微调：[SmolVLA 文档](https://huggingface.co/docs/lerobot/main/smolvla)。

## 快速运行

Ubuntu 22.04 + ROS2 Humble + Fortress + MoveIt2 环境和 RealMan SDK 的安装沿用根 README。启用夹爪仿真还需要 `libignition-gazebo6-dev`，用于编译项目内的吸附插件。支持 Python 3.10 以上。

```bash
# 双物体：腕部相机定位蓝方块，叠到黄色盒子上
scripts/start_arm_bench.sh --task pick_place

# 四个 7 cm 方块：蓝/红/青/紫，2 列 × 1 行 × 2 层
scripts/start_arm_bench.sh --task palletize

# 分类摆放：四色方块各占一个槽位，2 列 × 2 行
scripts/start_arm_bench.sh --task sort

# 同一套流程，无 GUI
scripts/start_arm_bench.sh --task palletize --headless

# 自定义自然语言，自动执行；普通运行仍保留交互确认
scripts/start_arm_bench.sh --instruction '把蓝方块放到台面上'

# 原交互终端、MoveIt 交互模式仍保留
scripts/start_arm_bench.sh
scripts/start_arm_bench.sh --interactive
```

`--pallet-scene` 可手动选择四色场景；`--no-build` 跳过编译。任务名会自动选择正确场景和 `parallel_85` 工具配置。不要在旧 `legacy` 模型上执行默认 `parallel_85` 任务，二者开口映射不同。

启动器会等待 URDF、MoveIt、机械臂和夹爪控制器就绪，超时即退出。每次在 `/tmp/rm75-session-*` 保留 `sim.log`、`moveit.log`、`detector.log`、`plan.json`、`report.json`、`assembled.urdf`。可用 `--session-dir /你的目录` 指定位置。结束或 Ctrl+C 只清理此次创建的进程组。命令终端中的 ROS_DOMAIN_ID / IGN_PARTITION 仍由环境决定；并行启动不同仿真请分别设置这两个环境变量。

## 不启动 ROS 的预览

```bash
python3 ros2_ws/src/go2_description/scripts/arm_bench_task.py \
  --instruction '把方块码垛成2层'
```

预览只输出 `mode: preview` 和计划，不输出任务成功。支持：

- `抓蓝方块`、`把蓝方块放到黄盒子上`、`把红方块放到蓝方块上`
- `把蓝方块放到台面上`、`把蓝方块放到黄盒子旁边`
- `把方块码垛成2层`、`把方块码垛成1层`、`把方块分类摆放`
- 用“然后”连接完整的多步抓放；未放下的单次抓取只能是最后一步。

码垛演示使用固定四个不同颜色的方块，目标槽位左下角 `(0.17, 0.18)`，间距 0.11 m，底层蓝/红，顶层青/紫。分类演示按颜色分配固定槽位，原点为 `(0.17, 0.13)`，间距 0.11 m。当前不支持同色多实例身份追踪、任意物品识别或旋转抓取。

自定义计划的 `schema_version=1`，例如：

```json
{
  "schema_version": 1,
  "instruction": "抓起蓝方块并放到指定台面槽位",
  "actions": [
    {"target": "blue_cube", "mode": "on_table", "support": "", "center": [0.255, -0.145, 0.035]}
  ]
}
```

`center` 单位米、坐标系 `base_link`；`on_table` 的 z 必须是物体半高。`on_top` 的 `center` 是计划预览的名义中心，实际放置位置由新扫描的 `support` 决定；与名义中心偏差超过 2.5 cm 时，在抓取前拒绝执行。`beside` 不接受自定义 center。台面顶面在此坐标系是 z=0（Gazebo 世界系 z=0.6）。放置 footprint、层高、支撑尺寸、计划内槽位重叠及源位置冲突都会校验。

已有仿真时手动执行：

```bash
source scripts/setup_env.sh
source ~/rm_ws/install/setup.bash
ros2 run go2_description arm_bench_task.py \
  --plan /你的计划.json --execute --report /tmp/rm75-result.json
```

手动启动必须使用同一工具配置：

```bash
ros2 launch go2_description arm_bench.launch.py gripper_profile:=parallel_85
ros2 launch go2_description arm_moveit.launch.py
ros2 run go2_description arm_bench_object_detector.py
```

`report.json` 包括每步 `ok/code/reason/observations/held_object`。失败后停止后续步骤；不会自动重抓、自动松开正在持有的物体，或把未复检的放置算成功。取消确认失败会在 ROS 日志明确提示控制器状态未知。

## 夹爪选择与装配

原 AG95 可以夹 7 cm 方块，不必因为现有模型简单就换掉硬件。DH 当前 AG 系列资料给出 95 mm 行程，适合适应性抓取：[DH 官方参数](https://en.dh-robotics.com/product/ag)。另一种可考虑的实物是 Robotiq 2F-85，85 mm 开口能覆盖本演示的 70 mm 方块；厂家现有 [ROS2 驱动](https://github.com/robotiq/robotiq-ros) 和 [产品参数](https://robotiq.com/products/adaptive-grippers)。这是基于参数的候选建议，尚未验证 RM75 转接法兰、线缆和驱动组合。

本次直接装配到 RM75 的是**通用平行夹爪仿真近似模型**，没有冒充上述厂家的 CAD：

| profile | 最大内开口 | 单指位移上限 | 说明 |
| --- | --- | --- | --- |
| `legacy` | 218 mm | 100 mm | 保留历史简化模型，尺寸不是 AG95 实物参数 |
| `parallel_85` | 85 mm（闭合余隙 6 mm） | 39.5 mm | 更明确的开口边界，用于 70 mm 方块基准任务 |

`grippers.py` 统一开口米 ↔ 单指位移米；`gripper_tcp` 在 Link7 后 0.17 m，D435i 保持侧置支架，法兰中央给夹爪。相机碰撞几何现在保留在 Gazebo 与 MoveIt 中。100 mm 黄盒子只能作 `parallel_85` 的放置支撑，抓它会在执行前被拒绝。

仿真通过项目内的 Fortress 吸附插件辅助搬运。Ubuntu 的 Fortress 6.18 内置插件会默认连接道具，项目插件从断开状态开始，接到抓取命令才建立固定关节。客户端收到 `/物体/state=attached` 后抬升，收到 `detached` 后复检。真实硬件需要通过夹爪反馈确认夹持。

真机接入需要：真实夹爪驱动到该任务协议的校准适配、法兰 CAD/惯量、TCP、眼在手上外参、对齐 RGB-D 内参、夹持力/到位反馈及载荷核算。RealMan 自带夹爪指令对应的型号是专门定义的，不能把 AG95/Robotiq 都当成同一驱动：[RealMan 末端工具协议](https://develop.realman-robotics.com/en/robot4th/json/endTool/)。当前启动器仅启动仿真。

## 视觉与规划的改动

- 颜色范围集中在 `palette.py`，四色方块避开绿色台面；保留 Detection2DArray 接口，后续可替换检测器。
- 同时检查 RGB、深度、检测、CameraInfo 时间；RGB/深度/内参分辨率必须一致；拒绝过期或缺帧。
- 深度 `32FC1` 用米、`16UC1` 用毫米；非有限、零值、远超量程和稀疏深度不会定位。
- 冻结一组同步帧后继续接收 TF，用采集时刻的变换将像素反投影到基座坐标系。方块取水平顶面，减去物体半高得到中心。抓取前可用已知台面高度约束表面噪声，保留叠放物体的实测高度。
- 一键启动使用新世界的初始布局填充观察前的碰撞场景。后续由视觉更新已观测实例，目标位由图像确定。搬运时持有物随机械臂参与碰撞检查。
- Cartesian 轨迹对 Humble 使用显式减速和关节速度限制，不写不存在的 scaling 字段；action 超时/中断会请求取消。

这仍是彩色方块的基准视觉：依赖已知尺寸、桌面范围，尚未做真实手眼标定与光照鲁棒性评估。

## 示教与学习型 VLA

先在已启动的同 profile 仿真里，运行机械臂示教/经典任务，同时在另一终端记录：

```bash
ros2 run go2_description arm_bench_record.py \
  --instruction '把蓝方块放到黄盒子上' --output /tmp/rm75-demo/episode-001 \
  --seconds 90 --fps 10
```

记录器订阅机械臂和夹爪控制器的 `controller_state`，保存 RGB、米制深度、八维实测状态与八维期望命令；**action 不是复制 observation**。目录内是 `manifest.json` + 每帧 `.npz`，不上传。记录中断保留已写帧；没有足够同步信号则拒绝开始。

LeRobot/torch 是可选依赖，应在独立学习环境按 [官方安装说明](https://huggingface.co/docs/lerobot/installation) 安装，记录所用版本。ROS 环境仍使用 `numpy<2`。本机不安装或下载大模型。

```bash
python3 scripts/export_rm75_dataset.py \
  --episodes /tmp/rm75-demo/episode-001 /tmp/rm75-demo/episode-002 \
  --output /tmp/rm75-lerobot --repo-id local/rm75-pick-place

# 训练参数按 GPU 和示教数量调整；需要安装 lerobot[smolvla]
lerobot-train --policy.path=lerobot/smolvla_base \
  --dataset.repo_id=local/rm75-pick-place --dataset.root=/tmp/rm75-lerobot \
  --policy.push_to_hub=false --output_dir=/tmp/rm75-training --steps=20000
```

导出把时间戳重采样为固定 FPS，明显掉帧会拒绝。导出的 `rm75_contract.json` 在训练结束后复制到 `pretrained_model/`，与保存的 policy preprocessor/postprocessor 一起使用。模型输入为 `observation.images.camera1`、`observation.state`、`task`；输出是七个绝对关节弧度和夹爪内开口米。训练集应覆盖任务变化；少量固定场景数据不能证明泛化。

```bash
ros2 run go2_description arm_bench_vla.py \
  --checkpoint /tmp/rm75-training/checkpoints/last/pretrained_model \
  --instruction '把蓝方块放到黄盒子上' \
  --urdf /tmp/arm_bench_moveit.urdf --device cpu --steps 50
```

一键启动使用 session 目录中的 `assembled.urdf`，手动模型路径需要据实修改。策略启动先扫描场景，再逐步重新取图、推理、校验、MoveIt 规划；不是训练原频率的实时伺服。没有具体抓取语义时也不会任意忽略物体碰撞，可能拒绝模型动作；此接口用于受约束评估，不代表学习策略已具备抓取成功率。达到步数上限仅说明评估结束，不推断任务成功。

## Ubuntu 实跑记录

在 `han-Legion-R7000-APH9` 上通过 SSH 使用独立工作区和仿真分区，ROS2 Humble 下 `colcon build --symlink-install` 构建三个包。Fortress 版本为 6.18。离线检查 47 项测试通过。

- `run-pick5/report.json` 记录抓取蓝方块叠放黄盒的成功结果。Gazebo 里程计的最终中心为 `(0.21481, 0.16063, 0.71500)`，即高出台面 115 mm，水平距黄盒中心约 0.7 mm。腕部视觉复检在不同视角下有约 25 mm 的横向误差。里程计仅用于验收交叉核对。
- `run-pallet9/report.json` 记录四色两列两层码垛四步成功。里程计显示两块底层中心高出台面 35 mm，两块上层中心高出台面 105 mm，上层距各自底层中心的水平偏差约 1.1 mm 和 0.4 mm。
- `run-sort7/report.json` 记录四色分类四步成功。视觉复检横向误差约 2–5 mm。独立 Gazebo 里程计显示四块都留在台面相应槽位，最远的中心距名义槽位约 6.7 mm。
- `pallet-demonstration/` 保存 126 帧 ROS 采集样本。确认 RGB 为 `360×640×3`，深度为 `360×640`，状态和控制器期望位置均为八维。该目录是采集验证片段。

## 验证与 Ubuntu 集成验收

Mac/Linux 都能执行：

```bash
python3.11 -m venv /tmp/rm75-test
/tmp/rm75-test/bin/pip install -r requirements-dev.txt
PYTHON_BIN=/tmp/rm75-test/bin/python scripts/check_project.sh
```

检查覆盖任务规划、失败停止、工具映射、RGB-D、ROS 服务/action 边界、数据记录、语法、XML、旧纯函数回归和分层约束。CI 使用 Ubuntu 22.04 / Python 3.10 跑同一套检查。它不能代替以下集成验收：

1. Ubuntu 编译所有 ROS 包；检查控制器均 active、图像和深度同分辨率且 TF 正常。
2. 运行 `--task pick_place`，确认相机不碰桌、蓝方块真实落到黄盒上且 `report.json.ok=true`。
3. 重置世界后运行 `--task palletize`，检查四个方块依次落入两个槽位的两层，报告有四个成功步骤。
4. 重置世界运行 `--task sort`；遮挡/移走目标应失败并停止，不能靠 SDF 真值继续抓取。
5. 移动中 Ctrl+C，确认客户端取消和本次仿真退出；同机其他仿真不能被清理。
6. 采集短示教并检查 RGB、深度、实测关节、期望关节一致；再导出、微调、做独立测试集评估。

现有 Go2 整车的 `gazebo.launch.py arm:=true` 与独立臂台 MoveIt 装配 URDF 的衔接缺口未在此改造中恢复，不要把上述台面验收当成狗载抓取验收。
