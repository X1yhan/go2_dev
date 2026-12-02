# 项目状态备忘(2026-10-20)

> 用途:跨会话交接。下次开工先读这份,再继续。
> 本次“纯视觉 + 自然语言 + 装配模型 MoveIt”的完整开发过程见
> `docs/dev_process_2026-10-30.md`。

## 2026-12-02：RM75 视觉语言任务开发

新增经典视觉抓放/分类摆放/多层码垛计划、同步 RGB-D、工具开口配置、碰撞场景携带物、
结构化结果、隔离进程清理、原始示教采集与可选 SmolVLA 评估接口。
详见 [任务手册](rm75_tasks.md) 和 [设计](superpowers/specs/2026-12-02-rm75-vla-design.md)。
Mac 与 Ubuntu 离线检查及 Ubuntu ROS 2 构建通过。Ubuntu 实跑记录和仿真结果见任务手册。
真机与 RM75 微调权重仍待独立验证。

## 已完成

### 双物体抓放任务：蓝方块 → 黄盒子顶(`2026-11-21`)

场景按要求收缩成三个 model：一张**绿色台面**（0.9 x 0.8 x 0.6 m，台面 z=0.6）、
一个**7 cm 蓝色正方体**（抓取目标，`(0.210, 0.000)`）和一个**10 x 10 x 8 cm
黄色长方体**（放置目标，`(0.215, 0.160)`）。任务是"用腕部相机找到蓝方块 →
抓起来 → 叠到黄盒子顶上"。

- 世界 `worlds/arm_bench.sdf` 只剩 `ground_plane` / `table` / `blue_cube` /
  `yellow_box`；
  桌子材质改成绿色（ambient `0.06 0.32 0.10`、diffuse `0.10 0.52 0.16`），
  它的色相约 60-70，和蓝色的 95-135 相距很远，不会被当成物体检出来。
- 新增放置模式 `on_table`：目标点是 `place_xy` 参数（base_link、台面 z=0），
  默认 `(0.255, -0.145)`（常量在 `arm_bench/objects.py` 的 `DEFAULT_PLACE_XY`，
  L5 解析层要拿到它就能显示"放到台面上(0.255, -0.145)"）。高度用
  `geometry.place_beside()` 那套算术：`release_z = half + grip_offset +
  clearance`，`expected_z = half`。
- `arm_bench/language.py` 增加 `TABLE_ALIAS = 'table'` 与 `TABLE_WORDS`：
  "放到台面上 / 桌面上 / 台子上"解析成 `{'place': 'table', 'mode': 'on_table'}`，
  台面不是 `OBJECTS` 里的物体（它不是能被抓的东西）。
- `grasp.py` 的 `place_object()` 拆出 `_carry_and_release(x, y, release_z,
  expected_z, desc)`，`on_top` / `beside` / `on_table` 共用同一段搬运-释放-复检。
- **吸附泛化**：`skills.detach(action, model='blue_cube')` 不再写死
  `/target_ball/...`；`run()` 开头无条件 detach（插件在模型载入时就把目标焊在
  法兰上），闭合后 attach，释放后再 detach。DetachableJoint 的 child_model 与
  话题都改成 `blue_cube`。

- **黄盒子**：`(0.10, 0.10, 0.08)` 的 box，比蓝方块大一号，所以 `on_top` 有
  足够的顶面接住方块；色相槽放到 `20-34`，并**把饱和度下限提到 140** ——
  木色/土黄色的台面类表面落在色相 15-20 但饱和度低，这道门比加测距门便宜。
- **夹爪默认张开**：`grasp.py` 新增参数 `open_on_start`（默认 true），`run()`
  一开始（detach 之后、扫描之前）先 `grip_to(self.open_q)`，日志
  `opening gripper (q=0.060)`。以前要等第一条抓取指令走到下降前才张爪。
- `validate_actions()` 原来是**死代码**：`if action['place'] not in OBJECTS:`
  后面 `return`，导致"抓取和放置目标不能是同一个物体"和"顶面太小不适合堆叠"
  两条判断永远不执行。已把缩进修好，现在 `把蓝方块放到蓝方块上` 会被拒绝。
- 黄盒子也接了 odometry 桥（`/model/yellow_box/odometry`），planning scene
  节点用它取位姿。

实测（Ubuntu，`ROS_DOMAIN_ID=42` `IGN_PARTITION=go2look`，`-p place_class:=yellow_box
-p place_mode:=on_top`）：

```
opening gripper (q=0.060)                          # 开局就把夹爪张开
default view: blue_cube,yellow_box
VISIBLE blue_cube base=(0.223, 0.001, 0.035)       # SDF 真值 (0.210, 0, 0.035)
VISIBLE yellow_box base=(0.237, 0.161, 0.040)      # SDF 真值 (0.215, 0.160, 0.040)
at grasp Link7=(0.230,-0.001,0.207)
抓取校验: 手指=[0.026, 0.026]
placing blue_cube -> yellow_box top at base (0.243, 0.159, 0.285)
夹爪释放 (q=0.029, 宽度 0.070)  →  blue_cube detach
放置视觉复检: blue_cube, base=(0.259, 0.160, 0.105), expected_z=0.115
PLACE SUCCESS blue_cube -> yellow_box: visual base (0.259, 0.160, 0.105),
              expected z=0.115, err_xy=0.015
```

`expected_z = 0.115` = 盒子半高 0.04 + 盒心 z 0.04 + 方块半高 0.035；实测
0.105 比它低 1 cm（方块落下去时略微陷进盒子顶面），但 **z 比台面高 7 cm，
说明确实落在盒子上**，不是掉在台面。`err_xy=0.015` 是盒面 10 cm 里的 1.5 cm，
在容差内。

> 注意：抓取过程中日志里 `已抬起 … 手指=[0.0, 0.0]` 是正常的 —— 闭合后
> `attach` 把方块焊在法兰上，指尖不再受方块阻挡，所以读数回到 0。

旧版（单物体，放到台面 `on_table` 模式，`2026-11-21` 同日早先跑过）：
`PLACE SUCCESS blue_cube -> table: err_xy=0.001`；语言层端到端
`err_xy=0.003`。`on_table` 模式保留着，仍可用 `把蓝方块放到台面上` 触发。

### 放大台面 + 修吸附与 planning scene(`2026-11-08` 加，`2026-11-21` 收缩)

台面 `0.6 x 0.6` → **`0.9 x 0.8 m`**（中心挪到 `x=0.08`，台面仍 `z=0.6`；
台面高度是全链路标定基准，不能动）。`world.py` 的 `TABLE_DIMS`/`TABLE_CENTRE` 同步。

这一步原本还加了牛奶盒 / 水杯 / 纸巾盒三个日用品，**2026-11-21 又删掉了**：
`milk_carton` 定位已经准（实测 0.152 vs 真值 0.135），但下降到抓取位后
`arm did not settle at the grasp pose`（指尖与盒体互相顶住），水杯同类问题，
纸巾盒更麻烦（14 cm 长边，夹爪要横着夹 8 cm 那面）。既然抓不住，就不该留在
"可抓目标"里骗人——现在场景、`objects.py`、中文别名、odometry 桥全部移除。
（红球 / 黄盒 / 绿圆柱那四个随后也一起删了，见上一节。）

留下的是这几条**与物体无关**的改动：

- 颜色表集中到 `scripts/arm_bench/palette.py`（纯数据，检测节点与抓取节点共用，
  不再出现两处 HSV 定义打架）。
- `green_cylinder` 的色槽 35-90 收窄为 45-78 —— 旧区间会吃掉任何青色物体。
- 检测器从"取最大轮廓再判深度门"改成"取通过深度门的最大轮廓"，并保留
  `MAX_DEPTH` 这个钩子（当前为空字典）——白色物体将来还得靠距离门而不是色相。
- `geometry.on_table()` 丢弃落到台面外的点（白色最容易把机械臂自己/背景认成
  物体，实测出现过 `base=(0.524, 0.564, -0.658)` 的假点）。**必须在 TF 变换到
  base_link 之后过滤**，在相机系过滤会把几乎全部检测丢掉。

**这轮踩到并修掉的四个坑（都与物体无关，记下来省下次的时间）**

1. **目标物别登记进 planning scene**。`set_scene()` 原来把所有看见的物体都
   发成 `CollisionObject`，包括要抓的那个——抓取位姿必然与它自己碰撞，
   于是每个物体都是 `Cartesian descent 0.00` → `fallback MoveIt` →
   `descent failed`，看起来像"腕部够不到"，实际是规划器在拒绝。
   现在只发 **桌面 + 放置目标**。
2. **DetachableJoint 的 `parent_link` 必须写 `Link7`**。原来写
   `gripper_base_link`，但 URDF→SDF 转换把它并进了 Link7，插件加载时报
   `[Err] DetachableJoint.cc:62 Link with name gripper_base_link not found`
   然后静默失效——吸附**从来没生效过**，球全靠摩擦力，搬运途中甩飞。
   改成 `Link7` 后插件正常；但它在模型载入时就把目标焊在法兰上（保持 t=0
   的相对位姿，所以球仍在桌面），因此 `grasp.run()` 开头要先发一次
   `/target_ball/detach`，否则臂一动球就被拖走、视觉再也找不到它。
3. **桌上物体的 z 不要用深度像素**。白色物体的掩膜会把桌面像素算进去，
   取"最近深度"就取到桌子，z 掉到 -0.019（应为 +0.0375），抓取位姿整体下沉
   4 cm。现在 `detect_all()` 一律 `table_prior=True`（z 取类别 `half_height`），
   只有放置复检才用实测顶面减半高。
4. **物体初始不能互相穿插**。球 (0.22,0,r=0.035) 与牛奶盒 (0.175,-0.065,半对角
   0.046) 圆心距 0.079 < 0.081，GZ 物理解算把球顶开，球滚到 r≈0.30 的
   不可达处，于是"每次都是目标不可达"。**任意两个物体之间至少留 10 cm。**

**实测（Ubuntu，`ROS_DOMAIN_ID=42` `IGN_PARTITION=go2look`）**

- 四个物体位置：red_ball (0.215,0)、blue_cube (0.265,-0.175)、
  yellow_box (0.265,0.175)、green_cylinder (0.135,0.215)，写进 SDF 和
  `objects.py` 的 `'default'`。定位误差 1~3 cm。
- **红球抓放贯通且可复现**：连续两次
  `PLACE SUCCESS red_ball -> yellow_box: err_xy=0.006 / 0.012`。

⚠️ 关于"工具朝下时只有 `r=sqrt(x²+y²) <= 0.22` 抓得到"这条曾经写在这里的规律：
它是在 bug 1 还没修的时候总结的，分母里混着"目标物被当成障碍"导致的失败，
**没有重新验证过**，别拿它当定论。

### 分层重构 arm_bench(`2026-11-06`)

`arm_bench_visual_grasp.py` 原来是一个 1162 行的类(`VisualGrasp`),横跨检测/几何/
世界模型/规划/夹爪/编排六种职责。按「变化频率不同」拆成 `scripts/arm_bench/` 包,
**文件层拆分,不拆节点**——话题名、参数名、节点名、碰撞体 id 全部不变,
`start_arm_bench.sh` 与 Robot Studio 零感知。

- 入口脚本变薄壳:`arm_bench_visual_grasp.py` 1162→36 行、`arm_bench_language.py`
  353→137 行、`arm_bench_planning_scene.py` 179→128 行(去掉自带的第二份 `OBJECTS`)
- 新包 `scripts/arm_bench/`:`constants` / `objects` / `geometry` / `detection` /
  `scene` / `world` / `vision` / `skills` / `language` / `grasp` / `palette`,
  共 11 个模块（臂台脚本合计约 3.3k 行）
- 五层依赖只向下:L5 `language.py`(纯 stdlib)→ L4 `grasp.py`+`skills.py` →
  L3 `world.py`/`arm_bench_planning_scene.py` → L2 `vision.py`/`detection.py`/检测节点
  → L1 launch;详见 `docs/architecture.md` 与 `docs/architecture.html`
- 铁律 3 修正:原文档写「只有 L4 可 import `moveit_msgs`」,但 L3 的 planning scene
  本身就是 `moveit_msgs`,自相矛盾 → 改为「只允许 `world.py` / `skills.py` /
  `arm_bench_planning_scene.py` / `grasp_ball.py` / `chase_grasp.py`」
- 新增 `scripts/check_layers.sh`:三条铁律的可执行检查(只匹配 import 行,
  注释里提到 `moveit_msgs` 不算),违反退出码 1
- 行为等价性:与原实现逐段对照过(检测的深度取值、反投影、IK 种子、Cartesian 阈值、
  action 名与等待时间、日志序列),`run()` 的日志只有 3 处有意差异
- 三处有意改动:`place_object()` 返回 `(ok, reason)`;`run()` 补了目标取不到时的
  防御(原版会 KeyError);`OBJECTS` 不再被 `self.cfg` 原地污染(改 `dict` 拷贝)
- Ubuntu 实测(scratch 目录 `~/go2_layering`,`ROS_DOMAIN_ID=42` +
  `IGN_PARTITION=go2arch` 与 RS 隔离):
  - 直接跑 L4:`PLACE SUCCESS red_ball -> yellow_box ... err_xy=0.014`
  - planning scene 节点:`planning scene ready: table + target_ball, blue_cube,
    green_cylinder, yellow_box (odometry)`
  - 自然语言端到端(`抓红球,放到黄盒子上` + `y` 确认):`PLACE SUCCESS ...
    err_xy=0.013`;Gazebo 真值 `target_ball (0.2557, 0.1637, 0.7050)` =
    黄盒顶面 0.670 + 球半径 0.035,正好落在盒子上
  - 已知不稳定:球形叠放偶发滚落导致视觉复检 `PLACE unverified`(球跑出视野),
    这是重构前就有的固有问题,与分层无关;叠放建议用方块/圆柱
- **升级注意**:`CMakeLists.txt` 新增了 `install(DIRECTORY scripts/arm_bench ...)`,
  所以 `git pull` 之后必须 `colcon build --packages-select go2_description --symlink-install`
  一次(之后再改 `.py` 就不用 build 了)。不 build 会 `ModuleNotFoundError: arm_bench`。
- 离线回归:`python3 ros2_ws/src/go2_description/scripts/test_arm_bench_pure.py`
  (纯 stdlib,不需要 source ROS;覆盖中文解析 / 抓放几何 / 尺寸表 / 场景融合)。
  分层检查:`./scripts/check_layers.sh`(三条铁律,违反退出码 1)。

### 独立机械臂仿真 arm_bench(2026-10-20)
- 新增 `worlds/arm_bench.sdf`:地面 + 0.6m 立方桌 + 红色小球 `target_ball`
  (r=0.035, 世界坐标 `(0.22,0,0.635)`, 带 odometry)
- 新增 `launch/arm_bench.launch.py`:RM75 基座固定在桌面 `(0,0,0.6)`,
  Link7 带 D435i RGB-D 传感器 + 简化 AG95 夹爪;默认零位竖立,
  `start_forward:=true` 时自动到 `forward` 姿态
- 相机话题:`/arm/camera/{image,depth_image,camera_info,points}`;
  传感器帧 `arm_bench/Link7/arm_rgbd_camera` 静态接到
  `camera_depth_optical_frame`;深度背景为 `-inf`
- `build_arm_model.py` 新增 `--standalone`;RViz 配置 `rviz/arm_bench.rviz`;
  VSCode 增加“Gazebo/MoveIt: 独立机械臂”任务
- headless 验证:3 个控制器 active、RGB-D/点云正常、MoveIt 规划执行成功
- `arm_moveit.launch.py` 可直接复用(标准 RM75 模型,控制器同名)
- 新增 `scripts/arm_bench_visual_grasp.py`:观察位(Link7 `0.34,0,0.30`,朝下)
  -> HSV 红球检测 + 深度反投影 -> TF 到 `base_link` -> MoveIt 预抓取/下探
  -> 夹爪闭合 -> 抬起 -> 球 odometry 校验;`detect_only:=true` 可只看坐标
- 视觉抓取 headless 实测:`BALL_BASE (0.219, 0, 0.035)`,
  `GRASP SUCCESS (ball z 0.635 -> 0.814)`;相机 near clip 改为 0.05
  (桌面距离约 0.25m)
- 新增 `scripts/arm_bench_teleop.py`:键盘示教(1..7 选关节、w/s jog、
  +/- 步长、g 夹爪、0/f 姿态、p 状态),以 20Hz 流式发
  `/rm_group_controller/joint_trajectory`(JTC 该话题订阅是 BEST_EFFORT);
  实测 joint3 +0.06 rad、夹爪闭合正常
- `rviz:=true` 的 Fixed Frame 用 `base_link`(standalone URDF 里
  world->base_link 是 identity,不等于 Gazebo 的 spawn 高度,不代表桌面);
  之前 RViz 3D 视图空白;`view:=true` 可自动开 rqt_image_view 看腕部相机

### 多物体视觉识别抓取(2026-10-30)
- 桌面新增 3 个物体(带 odometry):`blue_cube` 0.07 立方 `(0.26,-0.16)`,
  `green_cylinder` r0.04 h0.10 `(0.14,0.18)`, `yellow_box`
  0.10x0.075x0.07 `(0.25,0.16)`;原 `target_ball` 保留(标签 red_ball)
- 新增 `scripts/arm_bench_object_detector.py`:HSV 颜色分割 -> 标签
  (`red_ball/blue_cube/green_cylinder/yellow_box`),发布
  `/arm/vision/detections`(Detection2DArray,class_id=标签,pose.z=深度)和
  `/arm/vision/image_annotated`;30Hz,四物体稳定检出
- `arm_bench_visual_grasp.py` 改为 `target_class` 选择抓取:球用 bbox+深度+
  半径补球心;方块/圆柱用最近深度区域(顶面)求顶心,z 用已知半高(物体都在
  桌面上);抓取前先把桌子+全部物体加入 planning scene,再移动观察位
- 关键坑:
  - 夹爪简化模型的 q=0 原来闭口还有 6.8cm,夹不住 7cm 球;把
    `build_arm_model.py` 手指基距改为 ±1.5cm(闭口内距 ~1.8cm)
  - 工具朝下在 Link7 z<0.19 时 IK/跟踪明显变差(z=0.161 卡在 4.7cm 外),
    抓取点定在 z≈0.20;预抓取用 z≈0.30(太高 0.35 规划失败)
  - 夹爪开 0.09 会扫到旁边物体;接近时 open=0.04
  - 圆柱按 bbox 中心取深度会打到侧面(中心偏 3.6cm);改用最近深度顶面
  - 物体要分开放(球与邻物 y 间距 ≥0.16),否则张开的手指会碰到
  - 闭合要按物体宽度限制(圆柱 close 0.028、黄盒 0.025),直接闭到 0 会把
    物体挤飞
  - 观察位第一次 MoveIt 规划偶尔失败,脚本里已加重试
- 实测四类全部成功:red_ball 0.635->0.807, blue_cube 0.635->0.809,
  green_cylinder 0.650->0.828, yellow_box 0.635->0.816

### 自然语言交互(2026-10-30)
- 新增 `scripts/arm_bench_language.py`:中文规则解析 REPL;支持 `抓X`、
  `把X放到Y上/旁边`、`桌上有什么`、多步(`然后/再/接着/；`)、`帮助`、
  `停止`、`结束了`;执行前显示解析并确认(y/N,默认 N)
- 物体别名:红球/蓝方块/绿圆柱/黄盒子;颜色只认红蓝绿黄
- 抓放扩展到 `arm_bench_visual_grasp.py`:`place_class`、`place_mode`
  (on_top|beside)、`place_offset`(旁边边到边 3cm)、`place_clearance`;
  先高路径搬运,再垂直下放,张开夹爪后抬起,用 odometry 校验
- “放到旁边”在目标周围按 8 个方向找空位,检查桌面边界(含被抓物半径)、
  其它物体间距;实测 red_ball 旁放 yellow_box:base (0.245,0.046,0.035)
- 多步实测:红球放到黄盒旁边 -> 蓝方块叠到黄盒上;两条都成功,
  蓝方块最终 base z=0.105(黄盒顶 0.07 + 半高 0.035)
- 注意:球体叠放到平面上(如红球放黄盒顶)机构上能放,但几秒后会滚落;
  REPL 会提示。需要稳定叠放用方块/圆柱(平底),或说“放到旁边”
- 关键坑:standalone URDF 里已有 world->base_link identity,launch 里再发
  world->base_link=0.6 会造成 TF 冲突(查询/放置位置随机变成世界系);
  已删除该静态 TF,odom 世界系用 `world_offset`(默认 `0 0 0.6 0`)手动换算
- 需要先运行 sim + MoveIt + `arm_bench_object_detector.py`;语言脚本会
  用子进程逐个执行动作,失败即停

### 纯视觉 + 装配模型 MoveIt + 一键启动(2026-10-30)
- MoveIt 改用装配 URDF(RM75+D435i+AG95):
  - `arm_bench.launch.py` 生成装配 URDF(去掉 Gazebo world link)写到
    `/tmp/arm_bench_moveit.urdf`
  - `arm_moveit.launch.py` 读这份 URDF,SRDF = rm_75 SRDF + 相机/夹爪固定
    连接 disable 对;move_group/RViz 都用装配模型(28 links)
  - 必须先启动 arm_bench 再 arm_moveit;诊断:抓取位/预抓取位
    `/check_state_validity` valid,`/compute_cartesian_path` fraction 1.0
- 抓取脚本去掉了所有 odom 位置依赖:
  - 6 个观察位扫描 + 缺目标补扫;默认观察位最后;两轮找不到就停止
  - 球用半径/桌面先验;方块/圆柱用颜色 mask 内的顶面深度(支撑物 bbox
    里有上层物体时不会取错顶面)
  - MoveIt 下探前只移除被抓目标,`avoid_collisions=True`;按类别 open,
    释放时只张开到物体宽度;放完用相机复检
  - 球的 velocity_decay 提到 2.0,减少扫描到抓取之间滚走
- 一键启动 `scripts/start_arm_bench.sh`:
  - 默认 Gazebo GUI + 机械臂 RViz + 相机窗口 + MoveIt + 检测 + 语言前台
  - `--headless` / `--moveit-rviz` / `--no-build`;日志 `/tmp/arm_bench_*.log`
  - 输入"结束了"统一清理;已用 --headless 实测启动/退出
- 实测:
  - 语言多步"红球放黄盒旁边 -> 蓝方块放黄盒上"跑通;
    视觉校验 (0.239,0.043,0.020) / (0.223,0.159,0.105)
  - 扫描能看到 4 个物体;蓝/绿/黄约 1cm,红球 1~2cm
  - 之前 Cartesian 停在 7.3cm 外,根因是预抓取视觉修正后的斜向下探 +
    张爪过宽提升;改垂直下探 + 按宽度释放后 fraction 1.0
- 待办:
  - 扫描目前无条件走完 6 个位,默认位已经能看到全部物体;下一步改成
    lazy(默认位优先,缺目标再环顾),减少无效运动
  - 相机与本体在放置阶段仍偶发物理碰撞;下一步用 --moveit-rviz 查碰撞对,
    给相机支架补 collision / 加 attached collision object,并检查 JTC 跟踪
  - 球体叠放不稳定;建议方块/圆柱叠放或放旁边
  - RViz 不是 Gazebo 世界:A 的 RViz 是相机点云/图,MoveIt RViz 是扫描
    collision objects;布局不一致是数据源不同,不是 Gazebo 布局变了

### RealSense D435i 真机视觉环境(2026-09-29)
- 驱动/SDK 用 apt 装(与 third_party 归档同版本,无需编译):
  `ros-humble-librealsense2 2.58.4`(含 realsense-viewer/rs-* 工具)、
  `ros-humble-realsense2-camera 4.58.4`;udev 规则 `/etc/udev/rules.d/99-realsense-libusb.rules`
  (apt 包不带,取自 Intel v2.58.4 `config/99-realsense-libusb.rules`)
- 实机:D435I SN 243122076038,FW 5.15.1.55;USB3 口(5000M)下 1280x720@30 正常
  (USB2 口只有 15fps,务必插蓝色/SS 口)
- RGB+Depth 同时出流稳定性实测:color 1280x720@30 / depth 848x480@30,
  60s 连续运行 0 丢帧(gap>100ms 计 0),最大帧间隔 ~67ms(偶发,可接受);
  日志仅 1 条无害 warning(缺 ~/.realsense-config.json,加载默认)
- 内核 6.8 无 Intel 补丁:V4L2 后端 RGB/深度正常;IMU/硬件时间戳未验证(要用再考虑 RSUSB 源码编译)
- 启动:`ros2 launch realsense2_camera rs_launch.py camera_name:=d435i`
  (默认 namespace 与 camera_name 叠加会得到 `/camera/camera/...`,建议显式改 camera_name)
- Python 识别栈(pip3 --user,清华源):torch 2.14.0+cu130(4060 CUDA 可用)、
  torchvision 0.29.0、ultralytics 8.4.165、opencv-python 4.11、**numpy 1.26.4(锁 <2 兼容 ROS)**
- 实测:真实相机抓帧 1280x720 → yolo11n 检出 person conf 0.75,推理 4.1ms;
  权重 `models/yolo11n.pt`(已 gitignore)
- **实时识别节点已通**:`yolo_detector.py` + `yolo_d435i.launch.py`(一键:相机 +
  YOLO + rqt 标注图);`/vision/detections`(Detection2DArray,COCO 80 类,
  class_id=类名)/`/vision/image_annotated`;USB3 下实测 ~28fps 端到端,
  `confidence:=0.5`、`device:=cpu|0`、`classes:=['person',...]` 可调
- **BBOX 深度已通**:launch 默认 `align_depth.enable:=true`(4.58 嵌套参数名)→
  `/camera/d435i/aligned_depth_to_color/image_raw`(30fps);每个 bbox 取中心 60%
  区域有效深度中值(不足 min_depth_px=30 回退整框),写 `results[0].pose.pose.position.z`
  (米,取不到=0);标注图叠 `0.85m` 字样
  实测:person 0.55m(89% 有效)/laptop 0.85m(78%),静态目标 20s std 0.7cm;
  屏幕/深色低纹理面有效深度低(tv 6~7%,只有边框有深度),3D 阶段建议带 valid ratio
  (目前只打日志)
- **3D 目标定位已通**:`object_3d_localizer.py`——订阅 `/vision/detections` +
  color `camera_info`(1280x720: fx=904.8 fy=903.8 cx=647.5 cy=371.1),
  反投影 bbox 中心 `(u,v)+z` → 相机光学系 XYZ;输出 `/vision/detections_3d`
  (Detection3DArray,bbox3d 尺寸=像素尺寸×z/f)与 `/vision/detections_markers`
  (RViz CUBE+TEXT,frame=d435i_color_optical_frame);z 无效的检测跳过
  实测:静态目标 tv X±0.3/Y±0.0/Z±0.7cm,laptop X±0.3/Y±0.1/Z±0.7cm(20s);
  person 移动中 ±3~7cm;方向正确(画面右侧 X>0)
- 坑:torch 偶发启动 abort(`ApproximateClock::getCount is non-monotonic`,
  exit -6,疑似 VM 时钟抖动),重跑即恢复;频繁出现再考虑换 torch 版本/CPU
- **3D 点云(驱动自带)已通**:launch 默认 `pointcloud.enable:=true`(`pointcloud:=false` 可关),
  `/camera/d435i/depth/color/points`——PointCloud2,`x@0/y@4/z@8/rgb@16`,
  point_step=20,unorganized(w×1,~11 万点/帧),is_dense,frame=d435i_depth_optical_frame,
  30fps(开了之后 color/depth 仍 30fps)
  实测:xyz 范围合理(z 10/50/90% = 0.5/1.8/4.8m),rgb 100% 非零
  RViz 配置 `rviz/pointcloud_d435i.rviz`(`rviz:=true` 打开:RGB 点云 + 3D 检测框)
  注:点云在 **depth** 光学系(贴图来自 color);rgb 是 float32 位打包,
  解析要 view(uint32) 重解释,不能数值转换(会全 0)
- 关键坑:相机图像话题是 SensorData QoS(best effort),rclpy 订阅必须显式
  `ReliabilityPolicy.BEST_EFFORT`,否则收不到帧

### 狗载传感器仿真(2026-09-21)
- `ros2 launch go2_description gazebo.launch.py sensors:=true [rviz:=true]`
- 相机:1280x720@30,Gazebo GUI 弹窗/RViz 可见;雷达:16x720@10Hz 点云+地面回波,
  与 vision_sim 的 RGBD 链路不同,这里直接用 Gazebo 原生 sensor
- 关键改动:`gazebo.launch.py`(sensors/rviz/lidar_x,y,z/gz_world_name 参数、
  OpaqueFunction 组装带传感器的 URDF、gz→ROS 传感器桥、gz 前缀 frame 的静态 TF)、
  `worlds/go2_sim.sdf`(empty.sdf + Sensors 系统 + 红箱/蓝柱)、`rviz/sensors.rviz`
- 已知:官方 URDF `radar` 点在头部网格内部,雷达默认装头顶(xyz 0.28945/0/0.10,可调);
  L1 量程/FOV/帧率仍是占位(360°x90°、30m、10Hz)
- 社区 go2_ros2_sdk 已入 `third_party/go2_ros2_sdk`(含相机标定、D435i 挂载、真机
  WebRTC 桥),小文件备份在 `docs/reference/`

### NVIDIA 驱动(2026-09-21)
- 重启后已恢复正常:`nvidia-smi` 595.91.07,内核模块与用户态版本一致

### RM75 机械臂上狗背(URDF 拼接,2026-09-25)
- `third_party/ros2_rm_robot`(RealMan 官方 humble v1.7.0,含 RM75 URDF/Gazebo/MoveIt2/driver)
- 合并工具 `scripts/build_arm_model.py`;显示 launch `display_arm.launch.py`(RViz+关节滑块)
- 挂载:`base → load_link`(官方载荷位,躯干顶面 z=0.065)→ `arm_mount_joint` → 机械臂 base_link;
  零位 Link7 在 base 上方 0.915m;可选 `rm_75_6f/rm_75_6fb`
- **控制已打通**:`gazebo.launch.py arm:=true` → 19 关节一套 controller_manager
  (腿 `joint_group_position_controller` + 臂 `rm_group_controller` JTC);
  狗原地站稳,臂 JTC 指令误差 0.000 rad
- **MoveIt2 已通**:`arm_moveit.launch.py`(move_group 带 `use_sim_time`);MoveGroup
  目标点 (0.3,0,0.3) base_link 系,规划+执行成功(error_code=1),末端误差 ~2cm
- 关键坑:move_group 必须 `use_sim_time:=true`,否则状态被判过期→CONTROL_FAILED
- **末端装载**:`Link7` 上加 `tool0`(法兰帧,留给夹爪)和 `camera_mount_link`(旁侧支架,
  默认 Link7 系 `(0, 0.06, -0.02)` rpy `(0,-90°,0)`),再挂 apt 的 realsense2_description
  D435i 模型(完整光学系/IMU 系);支持 `camera:=none|d435i|...`、`camera_xyz/rpy` 调安装位
- realsense-ros 4.58.4 已归档 `third_party/`(真机驱动用)
- **夹爪 AG95(大寰二指)**:`third_party/dh_gripper_ros`;合并工具挂到 `tool0`
  (`gripper:=ag95` 默认,`gripper_rpy` 默认 `0 -90° 0`),URDF 里剔除显示假根
  (`world/gripper_root_link`);实物控制走串口 Modbus(包内是 ROS1 驱动,ROS2 待做)
- 全装配模型:`Go2 + RM75 + D435i + AG95` = 77 links / 76 joints,TF 已验证
  (爪尖沿工具轴伸出法兰 ~0.14m)
- **简单抓取已通**(2026-09-25):`grasp_ball.py`(回零→开爪→预抓取→笛卡尔下探→
  闭合→直线抬起),小球 grasp_ball(r=0.05,25cm 台面)从 z=0.30 抬到 0.45 验证成功
  - 仿真物理用简化平行爪(真 AG95 四连杆只显示);`gripper_controller` JTC 驱动两指
  - 坑:遥操作只改位置不清速度(球会被带飞);被抓目标与臂的起始姿态要分开;
    "工具朝下"的 IK 可达带有限(法兰 z 大致 -0.05~0.2),目标高度/台面按此设计
- **直线球侧向拦截抓取已通**(2026-09-25):`chase_grasp.py`——臂收拢折叠(防倾覆)
  → 狗到球线旁 0.30m 平行等待(不挤球)→ 球接近 → base 系球速预判拦截点(侧向,
  臂不外伸)→ 球穿越瞬间 0.4s 快速闭合 → 抬起;球全程直线运动(0.07 m/s,浮空,
  捕获前不停);**翻倒看门狗**:roll/pitch>0.5 或 z<0.20 立即停车退出
  实测第 2 次尝试抓获 z 0.300→0.420;世界仅剩地面+浮空绿球
- 待办:狗走动中的臂规划(移动基座)、Gazebo 里给臂端相机加 rgbd sensor + 桥接、
  eye-in-hand 手眼标定、真实 AG95 机构(四连杆 mimic)物理复现、视觉伺服接 go2_vision

### 狗载视觉链路(2026-09-21)
- 新包 `ros2_ws/src/go2_vision`:calib_check / ball_detector / target_localizer /
  target_director / eval_monitor / stand_keeper(消息 TargetDetection、TargetObservation)
- 融合定位:bbox 内雷达点 / 相机射线∩雷达地面(默认)/ 单目尺寸 三种方法 + alpha-beta 滤波
- 实测(红球 r=0.15m,30Hz):静态 xy 0.2cm;正弦 0.5 与 1.0 m/s 均 rms 2.6cm、max ~5cm
- 关键坑:算法节点必须加 `use_sim_time`;相机在画面底边裁切时地面法失效(已做单目兜底);
  Gazebo 里狗不站姿时相机高度 0.45m 会让球出画(用 walk:=true auto_forward:=false 站定)
- 清理脚本已扩展到视觉节点(重复节点会互相打架,出现假误差)

### 仿真狗遥控(2026-09-21)
- 步态节点 `go2_trot.py` 订阅 `/cmd_vel`(收到指令前保持自动前进,零指令=站立);
  `go2_teleop.py` 键盘遥控(w/s 前后,a/d/q/e 转向,k 停,±调速)
- 位姿反馈从 PosePublisher 换成 **OdometryPublisher**(`/model/go2/odometry`,
  nav_msgs/Odometry):gz 6.18 的 PosePublisher 只广播话题不发消息
- 实测:前进 ~0.13 m/s、转向 ~0.5 rad/s(开环,指令跟踪约 50%),航向稳定不摔;
  横向平移无效(对角小跑特性,转向前馈+反馈已够用)

### 独立视觉仿真验证环境 `vision_sim`
- 位置:`ros2_ws/src/vision_sim/`(详见包内 README)
- 提交:`5cd6e0a feat: 独立视觉仿真验证环境 vision_sim(...)`(已在 origin/main)
- 链路:Gazebo D435i `rgbd_camera` → ros_gz 桥接 → HSV 检测 → 深度中值/反投影 → 相机系+世界系 3D 坐标 → 与真值对比
- headless 实测:相机 30fps 稳定;检测 2400/2400;定位 0 失败;
  sine 0.5 m/s 误差 mean≈1.2cm / rms≈1.3cm / max≈2.4cm(残余主要是 ~25ms 时延)
- 关键文件:`urdf/d435i_vision.urdf.xacro`、`worlds/vision_bench.sdf`、
  `launch/vision_sim.launch.py`、`scripts/{target_director,target_detector,target_localizer,eval_monitor}.py`

### Gitee issue(仓库 X1yhan/go2_dev)
- 规划 issue:#IKG0M1 ~ #IKG0MA(标签/里程碑 M1~M4)
- 本次新增:#IKHCYH(独立视觉仿真环境,含验证数据)
- 已在 IKG0M1、IKG0M4 下留言说明复用关系
- 令牌在 `~/.config/gitee/token`(600),创建 issue 接口用 `POST /v5/repos/{owner}/issues`(repo 走 form 参数)

## 下次待办(按优先级)

1. **真机视觉下一步(当前主线)**:点云×检测融合(bbox ROI 裁剪/降采样/统计 →
   目标 3D 点云);把 3D 定位接入视觉伺服(先固定相机验证);
   torch 偶发启动崩溃继续观察;有真值(卷尺/标定板)时校一次绝对精度
2. **给 vision_sim 加 `use_nvidia:=true` 开关**(on-demand 模式):
   GUI 用 `__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia`,
   无头用 `__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json`;
   再做核显 vs 独显相机帧率/RTF 对比,数据决定后续。
3. **加严仿真**:深度噪声/丢失、图像链路延迟注入(让误差接近真机)。
4. **检测器升级**:YOLO/TensorRT(独显的主战场),评估真实检测误差。
5. **真机传感器数据补齐**:L1 官方规格(量程/FOV/帧率/点频)、前视相机复标、
   真机 `utlidar_lidar` 外参;然后跑 `third_party/go2_ros2_sdk`(WebRTC 相机+点云)。
6. **视觉伺服路线(已定)**:SCOUT(远距目标记忆/导航)→ APPROACH(近距视觉伺服对准)
   → DOCK(固定距离+朝向停);机械臂到货后扩展 6D 位姿 + 抓取。
   感知分三阶段调试:①完美感知(真值投影)②真实检测器 ③注入延迟/噪声。
7. (可选)Gazebo GUI 视角自动回位问题:多为右键误开 Follow,取消勾选即可;
   老出问题就给 world 加 `<gui>` 固定初始视角并去掉跟踪插件。

## 常用命令

```bash
cd ~/go2_dev/ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash

ros2 launch vision_sim vision_sim.launch.py                    # 全链路 + GUI + RViz
ros2 launch vision_sim vision_sim.launch.py pipeline:=false visualize:=true   # 只看相机
ros2 launch vision_sim vision_sim.launch.py trajectory:=circle speed:=0.7
ros2 run rqt_image_view rqt_image_view /viz/camera/image       # 看彩色画面

ros2 launch go2_description gazebo.launch.py sensors:=true rviz:=true  # 狗载相机+雷达
ros2 run rqt_image_view rqt_image_view /go2/camera/image       # 狗载相机画面
ros2 launch go2_description gazebo.launch.py walk:=true        # 步态节点(接收 /cmd_vel)
ros2 run go2_description go2_teleop.py                         # 键盘遥控(需 walk 已开)

ros2 launch go2_vision yolo_d435i.launch.py                    # 真机:相机+YOLO+rqt(标注图)
ros2 launch go2_vision yolo_d435i.launch.py view:=false        # 不弹 rqt 窗口
ros2 launch go2_vision yolo_d435i.launch.py rviz:=true         # +RViz 点云/3D 检测框
ros2 launch realsense2_camera rs_launch.py camera_name:=d435i  # 只开真机 D435i
rqt_image_view /camera/d435i/color/image_raw                   # 看真机彩色画面

scripts/kill_sim.sh                                            # 清理全部仿真进程(含 Gazebo/RViz)
```

所有命令在仓库根目录执行(已 source `scripts/setup_env.sh`)。

## 坑与约定(踩过的)

- RealSense URDF 的光学系 frame 只在 `use_nominal_extrinsics:=true` 时生成。
- 相机 spawn 为静态模型:launch 里 URDF→SDF(`ign sdf -p`)后注入 `<static>true</static>`。
- 相机默认位姿 `(0,0,0.8)`,pitch `+0.26`(低头),640x360@30;球在 `(1.5, y(t), 0.15)`。
- Gazebo 里 `<visualize>true</visualize>` 的悬浮窗对 rgbd 相机显示的是深度(灰度),
  看彩色要用 rqt_image_view / RViz。
- 清理进程别用 `pkill -f "vision_sim.launch"` 直接写在命令里(会自匹配杀掉自己的 shell);
  用 `scripts/kill_sim.sh`(模式放脚本里)或 pgrep 时用 `[x]` 拆词。
- Gazebo 的 `empty.sdf` 不带 **Sensors 系统**,相机/雷达不会出图;
  go2 仿真用 `worlds/go2_sim.sdf`(empty + Sensors + 参照物)。
- 多个 Gazebo 实例并存时,`ros_gz_sim create` 可能把模型发到别的世界(超时);
  launch 里已加 `-world`,但残留进程仍会干扰,测试前先 `scripts/kill_sim.sh`。
- 官方 URDF 的 `radar` link 在头部网格内部,雷达射线打不出去;仿真雷达默认装
  头顶 `(0.28945, 0, 0.10)`,可用 `lidar_x/lidar_y/lidar_z` 调。
- gz 传感器消息的 frame 带模型前缀(`go2/base/front_camera`、`go2/base/utlidar_lidar`),
  不是 URDF 里的 `front_camera/utlidar_lidar`;launch 里补了同名静态 TF 供 RViz 转换。
- gz 6.18 的 PosePublisher(`publish_model_pose=true`)只广播话题不发消息(踩坑验证),
  已改用 OdometryPublisher → `/model/go2/odometry`(nav_msgs/Odometry,30 Hz)。
- `ign gazebo ... &` 抓到的 `$!` 常常是子 shell/ruby wrapper,杀不干净;清理统一用
  `scripts/kill_sim.sh`,别在命令里直接写要 pkill 的模式(会自匹配杀掉当前 shell)。
- Gitee 不支持 SSH 建 issue,必须走 OpenAPI + 私人令牌。
- launch 给节点传"看起来像数字的字符串"参数(如 `device:='0'`)要包
  `ParameterValue(..., value_type=str)`,否则被转成 INT,YAML 里 declare 成
  STRING 的参数会抛 InvalidParameterTypeException。
- pip 用户级 `setuptools 84` 和系统 `packaging 21.3` 冲突,colcon 构建 Python 包报
  `canonicalize_version() got an unexpected keyword argument 'strip_trailing_zero'`;
  已升 packaging(26.3)+ 降 setuptools(79.0.1)解决。
- colcon 是 `--symlink-install`,所以改 `.py`/`launch` 文件**不用重新 build**
  (install 里是指回源码的软链);只有改 `CMakeLists.txt` / `package.xml` /
  新增文件（未在 install 记录里）时才需要 `colcon build`。
  早期这条写的是"改 launch 也要 build",那是非 symlink 安装时的经验,已过期。
- realsense-ros 4.58 的驱动参数是嵌套名(`align_depth.enable`、
  `rgb_camera.color_profile` 等),rs_launch 同名;不是旧版的 `align_depth`。
- vision_msgs Humble 的 `Detection2D` **没有 pose 字段**,深度放
  `results[].pose`(ObjectHypothesisWithPose)。
