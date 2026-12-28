# RUA-G1：HoloAgent 感知、定位、导航、任务与语音接入任务书

**执行对象：** `Agn4869/RUA-G1`，交给 Codex 开发。  
**目标：** 在不影响现有 G1 真机部署的前提下，复用 HoloAgent-0 已公开的 ROS 2 Humble 导航栈，实现“看见环境 → 知道自己在哪里 → 规划路径 → 安全行走 → 确认到达 → 反馈 Agent”，并在现有可视化上位机实现流式语音、实时任务追加、打断和重新规划。同时补齐通用目标识别/三维定位、任务图校验、技能工具链、传感器录制及地图编辑；语义地图待基础定位可靠后再接。暂不训练 S1，不改 HoloMotion，不另建项目仓库。

## 0. 不可破坏的现有系统（最高优先级）

当前检查基线：RUA-G1 commit `2964a766c0969cdeb2bcaa8d9d277beac23ba6e5`；HoloAgent 上游参考 commit `4a050fbfc0befd11ad8bc3da9b6361cbe9dbc272`。先核对当前分支、现场部署版本、工作树和接口，保留用户未提交的修改。若现场与 GitHub 有差异，记录差异，不能假定两者一致。

现有能力：

| 现有模块 | 本次处理 |
|---|---|
| `orin/g1_lab.py`、`g1_control.py` | 保留 Lab、原厂 LocoClient、短步 /walk、授权、锁停、心跳、控制权仲裁 |
| `orin/g1_measured.py` | 保留 D435i 采集、RGB-D 对齐、深度米制转换、畸变处理、相机时钟 |
| `orin/g1_lidar.py` | 保留 MID-360 DDS 只读点云和四向距离显示；不是 SLAM 输入的完整替代 |
| `agent/rgbd.py`、`perception.py`、`spatial.py` | 保留 VLM 图像/深度点测、三维反投影与桌面几何 |
| `agent/live_agent.py`、`client/desk/` | 保留 Agent、HTTP 客户端、工作台、现有短步及任务日志 |
| `Dockerfile`、`Dockerfile.lab`、`run_orin_container.sh` | 不改变当前镜像、部署入口、容器、现场配置或默认行为 |
| 模拟/训练、ArmSDK、Revo2、重力补偿 | 不触碰其控制算法、增益、DDS 写入、测试及原有资产 |

- 新建独立开发分支 `feature/holoagent-navigation`；不覆盖 main，不删除用户代码，不自行启动/停止现场服务、不覆盖 private/site.yaml，不修改当前容器。
- 新导航功能默认 disabled；首期只读、回放、仿真。没有明确的现场批准，不得向真机发送运动指令，不得自行调整原厂 FSM、切换运控模式或解除锁停。
- 不启动任何可能与现有控制服务竞争的 SDK2 写入节点，尤其是 HoloAgent `g1_pubvel_node`、`g1_pubmove_node`、腕/臂控制节点或 HoloMotion 控制器。
- 现有 RUA-G1 运行接口、认证、独立急停条件、限速和故障锁存不得削弱；现有 /walk 不改语义。新功能故障不得影响 /state、/frame 和现有操作调试。
- 仅使用 uv/venv 和已有 ROS 2 环境；不引入 Anaconda。不得上传密钥、设备网络配置、真实地图/rosbag/工位视频、镜像、训练权重或 build/install/log 大目录。

## 1. 总体架构与仓库组织

```text
RUA 工作台 / Agent（现有）
    ├─ G1Chat 音频适配器（默认关闭）：流式 ASR → 文本；任务反馈 → TTS
    ├─ TaskManager：文本/语音统一入口，排队、追加、修改、取消与状态反馈
    └─ 统一导航技能（计划/启动/状态/取消）
          ↓ 经过既有权限与任务仲裁
独立 ROS 2 Humble 导航运行时（新建、默认只读）
    ├─ Livox MID-360 原始数据 + IMU + 可验证的本体里程计
    ├─ HoloAgent FAST-LIVO2：建图、里程计、重定位
    ├─ HoloAgent Nav2：地图、代价地图、Navfn、DWB
    └─ RUA Nav2 Action 适配器 + 受保护的速度网关（默认 dry-run）
          ↓ 仅未来获准实机时，由唯一控制所有者转接
RUA-G1 现有 Lab / IsolatedLoco / Unitree SDK2 原厂运控
```

建议在现有工程内新增 `navigation/`（ROS workspace 配置、launch、薄适配器）、`scripts/navigation/`、`docs/navigation/` 和独立测试，遵循仓库实际风格。依赖通过 pinned git checkout/独立工作区或合适的包管理方式获取，优先运行上游节点，提交版本锁、配置覆盖、最小差异补丁，不整仓复制 HoloAgent。

独立候选构建优先在 Windows+WSL Ubuntu/Linux 回放；Orin 使用 ROS 2 Humble arm64 独立候选镜像/容器，不修改已部署的 `rua-g1:lab` 镜像。实机驱动不能重复占用 USB、雷达网络或 DDS 通道；读写模式分别启动，记录 ROS_DOMAIN_ID、RMW、DDS 网卡及权限。现有容器不能被新容器替换。若无法在共享硬件上安全并行，则先离线，不擅自停掉旧服务。

## 2. 必须复用的上游代码

参考目录均在 [HoloAgent 固定版本](https://github.com/HorizonRobotics/HoloAgent/tree/4a050fbfc0befd11ad8bc3da9b6361cbe9dbc272) 下：

| 上游源码路径 | 复用方式 |
|---|---|
| `agentic_robot/core/src/fast_livo/` | 直接运行其 ROS 2 port，保留 G1 定位/重定位改动 |
| `fast_livo/config/mid360_{online_livo,offline_mapping,online_reloc_g1}.yaml` | 复制为 RUA 独立配置覆盖；原文件保持不变 |
| `fast_livo/config/camera_d435i.yaml` | 格式参考，填入本机对应分辨率的真实内参 |
| `fast_livo/launch/{offline_mapping,online_livo,online_reloc_g1}.launch.py` | 直接复用 launch；只覆盖参数、路径、使用仿真时钟等 |
| `robots/unitree/src/robot_odom/` | 复用本体里程计桥，从 /lf/odommodestate 获取真实状态（需实测接口） |
| `agentic_robot/core/src/nav_bringup/` | 复用 Nav2 bringup、DWB、Navfn 和 G1 配置 |
| `nav_bringup/launch/g1_navigation2_launch.py` | 复用，替换示范场地硬编码地图路径，关闭不必要 RViz |
| `robots/unitree/config/nav_params.yaml`、`nav_bringup/param/g1.yaml` | Nav2 参数参考；明确实际选用哪套，不混用 |
| `agentic_robot/core/src/navigation/` | 优先复用相对目标及导航编排逻辑；使用标准 NavigateToPose Action 可靠反馈 |
| `robots/unitree/src/g1_move/src/{getvel,pubvel}.cpp` | 只参考 cmd_vel → LocoClient 的接口和约束；严禁启动第二套写入器 |
| `agentic_robot/core/src/perception/`、`agentic_robot/fsr_vln/` | P0 并行接入 YOLO-E 和 3D 检测；后置复用 FSR-VLN 语义地图，见第 8 节 |
| `agentic_robot/agentOS/sandbox_test/long_horizon_text_runner.py` | 复用 DAG 校验/拓扑推进逻辑，接现有 TaskManager，不使用其独立执行器 |
| `agentic_robot/agentOS/holoagent_skills/` | 复用 SKILL.md 规范、生成/校验/查看工具，保留本地技能库 |
| `scripts/recording/` | 复用 MCAP 数据录制脚本，适配 D435i 和 MID-360 |
| `agentic_robot/tools/pocket2_toolbox/pocket2_locnav_pipeline/`、`agentic_robot/tools/map_editor_gui/` | 复用地图投影/处理/编辑工具，修正未知栅格处理，见 8.4 |
| `agentic_robot/services/src/robot_bridge/` | HTTP/ROS 契约参考；已有 RUA HTTP，非必要不启动第二个桥 |
| `agentic_robot/chatbot/g1/` | 可选复用语音设备、流式 ASR/TTS 和 ROS 文本桥，不接管任务编排 |

表中 fast_livo、nav_bringup 简写都指 `agentic_robot/core/src/` 下的同名包。HoloAgent-1 的完整代码尚未发布，本任务仅要求复用已开源代码。依赖许可须逐项核对：上游根仓库 Apache-2.0 不代表第三方许可证相同，FAST-LIVO2/HOVSG 及 rpg_vikit 的授权与兼容性按 upstream LICENSE/THIRD_PARTY_NOTICES.md 核验。未经核准不得重新分发权重、地图及第三方大包。记录缺失模型和许可证，不使用假模型代替。

## 3. P0：现有功能回归与只读传感器适配（首要）

1. 保存当前 baseline：实际 git SHA、运行文档、构建/依赖版本、测试输出。执行 README 的现有离线单测，验证工作台和仿真回归；不要为通过测试修改保护逻辑。
2. 在独立候选环境构建 HoloAgent 必需 ROS 包，排查 Humble/arm64、PCL、GTSAM、Livox driver、Vikit、Eigen、OpenCV 依赖。不运行上游含硬编码 IP、地图、tmux 清理和运控启动的整套脚本。
3. **MID-360：** 现有 `g1_lidar.py` 读取 `rt/utlidar/cloud_livox_mid360`，输出 XYZ 和 frame header，过滤无效点，提供四向近距显示。FAST-LIVO2 首选 `livox_ros_driver2` 官方原始数据路径，核对 `/livox/lidar` (CustomMsg)、`/livox/imu` (Imu)，保留逐点 offset_time、单位、原始帧时间及数据格式。禁止用仅 XYZ 的 DDS 快照捏造逐点时间或伪造 CustomMsg。若无法安全取得原始数据，列为阻塞，先用真实公开数据集回放；不要私自改雷达网络/配置。
4. **本体状态：** 复用上游 robot_odom 的 `/robot_odom`、`/robot_imu`，检查实际 /lf/odommodestate 消息、坐标及时间戳。如果无法验证真实本体速度，先关闭 `enable_wheel_odom`，后续对照开启。该字段表示算法速度约束，不代表 G1 有轮子。
5. **相机：** 只补齐现有 D435i 的标准 Image/CameraInfo 只读接口，不重复占用相机。检查 color 640×480 与 depth 848×480 的实际 profile、深度单位、内参、对齐后尺寸、时间域与畸变模型。优先复用 pyrealsense2；用同一真实帧做点测。带运动的时间滤波验收前仅离线使用；补洞或网络单目估计不能作为可靠碰撞测量。
6. **标定与质量报告：** 以实际物理安装、URDF/FK 和标定目标确定 lidar-IMU、lidar-base、camera-torso、camera-lidar 外参、轴向、延迟；现有 nominal_urdf 和 lidar 名义高度/旋转仅初值。头部或腰部相对运动须纳入 TF。记录频率、端到端时间差、重复帧、丢帧、有效点率、IMU 静态噪声、RGB-D 原始/滤波误差。配置结果保存在 Git 忽略的 private/，公开模板只含说明。

P0 验收：现有测试通过；明确输出实际 topic/type/stamp/frame_id/Hz/数据来源；真机未连接时如实标明，不能把仿真消息当真实传感器。默认不能发送运动指令。

## 4. P1：FAST-LIVO2 建图和重定位（不依赖深度图）

- 首先使用 MID-360 + 自带 IMU，令 `common.img_en: 0`、`lidar_en: 1`、`imu.imu_en: true`；启用本体速度约束必须基于已验证数据。复用上游 online_livo 配置；offline_mapping 另做同样的激光/IMU覆盖、保存地图与需要的闭环配置。先核验 `lidar_type`/CustomMsg 分支、时间偏移、`extrin_calib.extrinsic_T/R`、点云分辨率和 IMU 噪声，不照搬 ZED 外参。
- 使用真实公开数据集或经现场许可的既有 rosbag2 数据回放；按实际时钟选择 use_sim_time，避免混用。通过上游 offline_mapping 与 `/fast_livo/save_map` 服务产生本场地 PCD；通过上游已有投影/导出流程取得 Nav2 需要的二维 OccupancyGrid/map YAML+PGM，若需补充则复用成熟地图工具，不能用假地图冒充实测。
- 复用 `online_livo.launch.py` 与 `online_reloc_g1.launch.py`，用本场地地图覆盖 priorDir、initpose_prior 和匹配阈值，核验输入 `/undistort_cloud`、`/aft_mapped_to_init` 及输出 `/reloc_body_cloud`、`/odom` 等实际消息；适配 launch 参数若上游不支持，做最小补丁。
- 定义唯一 TF 发布者：map → odom → 机器人底座参考 frame → torso/head/sensors。原始 HoloAgent base_link 定义必须核对，不能仅改名字不变换；避免 AMCL 与 FAST-LIVO2 同时发布相同 TF。定位状态中保留时间、匹配质量及来源；无法可靠获得质量时标 unknown 并拒绝实际导航。
- 只有 LIO 已稳定后，才开启 D435i RGB 的 VIO 融合；确认相机模型、曝光/快门、标定、时间同步及上游是否支持。不以 RGB-D 深度空洞作为第一阶段 SLAM 的障碍。

P1 验收：输出轨迹（带时间戳）、点云地图、栅格地图、重定位报告和可复现命令。对照同一数据的原厂里程计和 LIO，记录静止漂移、往返闭环误差、重定位失败/退化状态；若没有独立测量真值，不声称绝对精度。

## 5. P2：Nav2 路径规划与避障（先仿真、速度只记录）

优先直接复用 Navfn、DWB、静态地图和障碍/膨胀层。不要自己写 A*、局部规划或另训导航模型。用上游 G1 参数为基线，以下是需要适配的重点（不是直接部署实机的已验证参数）：

| 项目 | 上游参考值/做法 | RUA 适配 |
|---|---|---|
| max_vel_x、max_speed_xy | 0.6 m/s | 仿真先用现有 /walk 上限以内的 0.25 m/s；低速可控性实测前不放大 |
| min_vel_x / min_speed_xy | 0 / 0.2 m/s | 根据原厂起步阈值和停止性能联动校准；不能为了克服死区把命令无条件抬高 |
| max_vel_theta | 0.35 rad/s | 不超过当前限制；校准原地转向死区 |
| max_vel_y | 0 | 禁止侧移；本期保守模式不边走边转 |
| trans_stopped_velocity | 0.25 m/s | 明显不适用于低速上限 0.25 m/s；按真实速度噪声重新标定，避免行走中被判定已停止 |
| robot_radius、inflation_radius | 0.3 m、0.5 m | 按站姿、摆臂、步态包络和制动距离实测；载物另行扩大包络 |
| obstacle height/range | 两套 G1 配置高度不同 | 明确坐标原点、离地高度、自体滤除、低障碍/悬空障碍及未知区域，不盲拷 |
| xy_goal_tolerance / yaw_goal_tolerance | 0.5 m / 0.15 rad | 从定位误差/停止误差标定，先保守，再缩小 |
| controller_frequency | 10 Hz | 仅作为候选控制频率；测试命令延迟和 watchdog |
| use_sim_time | 上游部分节点存在 true/false 混用 | 回放/仿真统一时钟，真机统一 false；检查所有 lifecycle 节点 |

- 真实/模拟输入明确分开，使用 RUA 已有 MuJoCo/工作台仿真作为首选测试环境。若完整传感器仿真不可用，可使用 ROS2 回放 + 仿真速度接收器验证模块，但不得声称端到端真机闭环已完成。
- 障碍层使用来源可靠、时间新鲜且坐标正确的点云；当前四向 lidar_mm 仅为提示，未知不等于自由空间。验证遮挡、盲区、动态障碍和停止，碰撞监测不能只依靠 AI/VLM 判断。
- 默认不启用未验证的 Spin/BackUp 等自动恢复动作；定位退化、地图缺失、导航停止失败时保持拒绝执行，不能降级为盲走。
- 测试绝对目标、相对目标、绕障、不可达、取消、重复目标、定位丢失、点云/时钟断流、ROS 节点退出。规划结果和 cmd_vel 只记录或发送给仿真/假接收器。

P2 验收：在仿真或受控回放测试中发布路径/代价地图和真实 Action 状态，终点误差按独立仿真真值测量；障碍、失联和取消场景无失控运动。提交验证视频（仅本地保存）和测试表，不虚构成功率。

## 6. P3：接现有 RUA 控制服务与工作台（实机写入单独批准）

### 6.1 只新增薄接口

在现有 RUA-G1 API/Agent 风格中新增导航能力，拟定名字如下（可按现有风格调整）：

- `get_pose()`：map frame、x/y/yaw、timestamp、定位可用性/质量、数据来源。
- `navigate_to_pose(x_m,y_m,yaw_rad)` / `navigate_relative(forward_m,left_m,yaw_rad)`：标准 Nav2 NavigateToPose Action。相对目标仅在发令时转换一次到 map，禁止循环累计。上游相对指令 degrees 只在边界处转换，统一 SI 单位。
- `navigation_status(task_id)`：ACCEPTED/RUNNING/SUCCEEDED/FAILED/CANCELED/TIMEOUT/UNKNOWN；真实当前位置、距离误差、Action 状态、最后反馈时间、错误原因。
- `cancel_navigation(task_id)`：取消且等待停止确认。只有收到成功结果、位姿有效、误差符合验收、确认停稳，才能报告到达；不能因为 HTTP 200、nav_finish 或固定等待时间就宣称成功。
- HTTP 继续复用现有本地回环、SSH 隧道、只读/写入授权和审计。读权限只能读状态/预演。不得向浏览器、语音、LLM 暴露控制密钥。不要平行启动 HoloAgent Robot Bridge；若必须兼容，做契约测试后再启用。

标准 Action Client 与上游 nav_executor 二选一作为目标所有者，禁止重复发目标。上游 nav_finish 对停止与成功存在歧义，不作为成功证据。工作台优先增设只读地图、当前位姿、目标/路径、定位质量、任务状态、取消按钮；沿用现有 Agent 和日志，不新建 UI/Agent。

### 6.2 唯一运动所有权与安全网关（仅实现候选、先 mock）

现有 /walk 每次只执行受保护的 0.5–1.5 秒短步，不可直接每 100 ms 重复 RPC。需在现有控制服务里通过显式授权扩展导航速度控制模式，复用 `Lab`、`IsolatedLoco` 和现有 LocoClient，不改原厂步态算法，不启用第二个 SDK2 写入器。

- 默认 dry-run：Nav2 /cmd_vel 进入隔离网关，记录被接受/拒绝原因；没有显式真机写入授权时绝不发送。
- 独占仲裁：导航、短步、ArmSDK 上身接管/HoloMotion 等模式不得争抢控制权；现有臂/手保持、故障和锁停优先。切换前要求当前动作释放、停稳、状态可用。禁止自动抢占或解除锁停。
- 继承现有 FSM、CRC、故障、温度、倾角、通信/心跳、速度/加速度限制，额外拒绝陈旧/乱序命令、缺定位、缺避障状态、超时、异常、突发重连。断流、取消、失联应执行受控 StopMove 并记录是否确认，禁止自动续发；具体 watchdog 参数必须先在 mock 与仿真根据延迟测试定值。
- 只复用 SDK 受控速度执行，不把上游 FIFO/pubvel 当作无需保护的直通方案。命令退出、容器退出、SSH 断线、软件停步均不是物理急停。
- 没有现场操作员确认、独立硬件急停、空旷隔离区、适当保护和真实定位/避障验收，不得启用实机写入；涉及载物、边走边夹持、复杂步态和控制权自动切换暂不在本期范围。

P3 验收：先仅只读显示和仿真导航；单测/故障注入覆盖拒绝、超时、取消、状态丢失、双写入器、权限不足、服务重启、停步确认失败。原有真机接口和所有回归测试通过，部署无变化。提交独立候选包及逐步人工验证指南；真实自动导航留待用户现场单独批准。

## 7. P4a：在现有 RUA-G1 可视化上位机实现实时语音、任务追加与打断（明确开发任务）

本阶段可与导航 P0-P3 并行，先在现有桌面仿真和 mock 控制端完整验证。**不是另写一个语音 Agent、另建上位机或另建机器人仓库；仅把开源语音 I/O 和薄任务调度层接入现有 RUA Agent。** 真机权限默认保持既有配置，不因启用语音而启用新的运动技能。

### 7.1 先核对现有入口与问题

当前 RUA-G1 基线源码：

| 文件 / 函数 | 现状 | 任务 |
|---|---|---|
| `client/desk/unified/desk.py`：submit、dispatch、done、pauseOffice | busy 时大多直接返回；任务期间 entry 只读、send 禁用；已有 session.cancel 和 pending | 保留执行互锁，分开“接收输入”和“发起动作”；忙碌时的新输入进入 TaskManager，不再丢弃 |
| `client/desk/inference.py`：run_turn、_turn | 多轮模型工具执行；已有 steps、Permit、scope 校验、取消检查，real 默认只允许文字问答且 history=[] | 扩展到 task/session/revision 上下文；只在授权范围内重规划，不扩大 real 工具权限 |
| `client/desk/agent_api.py` | 已有 choose(text, history, scene, tools, observation, steps)、worker、格式校验 | 继续复用同一模型接口与真实回执，不另写模型客户端 |
| `client/agent_panel.py` | 已有 SimLoop、request_id、异步 decision 回调，timer 活跃时拒绝启动第二任务 | 扩展同一个任务管理器的仿真适配，复用 request_id 作旧结果失效保护 |
| `agent/live_agent.py` | 已有 observe、decide_step、update_plan、G1Client.walk/release/stop 和心跳 | 实机路径沿用原有控制授权、作业 ID 和回执；仅增加任务级调度适配，不修改 ArmSDK、力矩、增益、步态或现有短步协议 |
| `client/desk/history.py`、`execution_panel.py`、`agent/run_audit.py` | 已有对话、执行事件和审计 | 扩展事件类型和任务列表，沿用现有可视化设计，不重写页面 |

先在现场确认具体使用的是 Desk、AgentPanel 还是另一个已有启动入口：只接入实际使用的路径，并让其他现有入口复用 TaskManager 接口，不另起控制线程竞争同一台机器人。尤其不要因为语音接入，把统一 Desk 的真机只读问答改成可执行动作。实际使用的真机执行入口须已有明确权限，未授权模式只允许语音/文本问答、观察、预演。

### 7.2 复用 HoloAgent 的流式语音 I/O

上游固定源码：[agentic_robot/chatbot/g1/](https://github.com/HorizonRobotics/HoloAgent/tree/4a050fbfc0befd11ad8bc3da9b6361cbe9dbc272/agentic_robot/chatbot/g1)。

| 上游代码 | 如何使用 |
|---|---|
| `audio/audio_device.py`、`audio/misc.py` | 复用音频设备和音频数据流；按实际 Windows/Ubuntu 支持情况适配设备名称/索引、自动采样率与缓冲 |
| `audio/volcengine_doubao_asr.py`（AsrWsClient） | 复用豆包 WebSocket 流式 ASR，支持 partial / final；不是等整段录音结束再上传 |
| `audio/volcengine_doubao_tts.py` | 复用流式合成和播放数据处理 |
| `g1.py` | 参考 G1Chat 的 ASR/TTS 队列、唤醒、静音结束和 TTS generation 打断；拆出语音 I/O，不启动其独立 LLM 对话逻辑 |
| `g1chat_node.py` | 可选复用 chat_qa_pub 文本桥，若同进程适配足够则不额外引 ROS 2 |
| `g1chat_demo.py` | 只阅读其任务拆解示例，**绝不启动其直接发布 /relative_nav、/motion_tracking 的工作流** |

上游 README 使用 uv 与 Python 3.8、PortAudio；在真实工作台操作系统上核对依赖，能在现有环境运行则复用，不能则单独用 uv/venv 启动语音 worker（推荐 JSON Lines 或本机 IPC，沿用现有 agent_api 的工作进程模式）。候选模块建议为 `client/desk/voice/adapter.py`、`worker.py`，按项目风格调整。语音 worker 只提供文本事件和 TTS；无真实控制凭据、无运动 SDK、无 ArmSDK、无直接 ROS 运动发布权限。用户手动开启麦克风/语音，默认关闭；如现场用 Windows 麦克风或扬声器，优先在上位机运行语音，不侵入 Orin 现有采集和控制进程。

- 音频采集、ASR WebSocket、TTS 播放、Agent 推理、控制执行互相隔离；PyQt 主线程仅更新 UI、接收事件、提交任务，跨线程用已有 pyqtSignal/有界队列，不能让 ASR/TTS 阻塞 UI 或等待机器人动作执行完才开始收听。
- ASR partial 仅实时显示，不执行。每个 final 使用稳定 utterance_id，按 session_id + utterance_id 去重，拒绝重复 final、过期数据、断线重放和旧会话回调。ASR 文本和手动输入统一走 TaskManager，不绕过权限校验。应允许按键讲话和可选连续收听/唤醒。
- TTS 采用上游 generation ID/清空播放缓冲实现 barge-in：新讲话可立即终止旧播报，与运动打断完全独立；只播报实际任务状态（已接收、已排队、正在停止、确认到达等），未经确认不得播报成功。测试扬声器回声误触发；开启回声抑制或半双工回退，避免机器人把自己的回复当新指令。
- 豆包凭据通过本地环境变量（例如 CHATBOT_ASR_APP_KEY、CHATBOT_ASR_ACCESS_KEY、CHATBOT_TTS_APP_KEY、CHATBOT_TTS_ACCESS_KEY）或现有本地凭据存储提供，不提交真实 token、音频、场地录音、转录或设备隐私。在线发送语音需用户同意；没凭据时 UI/队列/打断逻辑用明确标记的模拟 ASR/TTS 事件测试，不伪造模型结果或宣称真实音频已运行。

### 7.3 TaskManager：真正的连续交互，而不是多开 Agent

为每个设备/会话提供唯一任务执行所有者。建议新增 `client/desk/task_manager.py`（纯 Python、独立单测），尽量复用现有 Permit、run_turn、request_id、steps、线程和任务日志。不要引入另一个 Agent 框架或分布式调度系统。TaskManager 只负责输入仲裁、任务队列、计划版本、生命周期和回执，不生成低层关节轨迹。任务 DAG 的结构校验、依赖闭包和 ready set 优先抽取 HoloAgent 已有实现，具体要求见 8.2；不要再实现第二套任务框架。

建议契约（字段名可按现有风格调整）：

```python
InputEvent(session_id, utterance_id, source, text, final, received_at)
Task(task_id, session_id, created_at, instruction, depends_on, status)
TaskContext(task_id, plan_revision, completed_steps, pending_instructions,
            current_step, active_job_id, last_observation, last_receipt, capabilities)
ActionEvent(task_id, plan_revision, action_id, observation_id, status, receipt)
```

- `submit_input(event)`：接收最终语音或用户手输；返回可追溯的指令 ID，重复 ID 不重复入队。前台可展示 partial，但没有 task_id/action_id 就不能发动作。
- `append_task(text, depends_on=current_task_id)`：显式“做完再……”追加依赖任务，不停止正在进行的动作。前一任务失败、取消或结果未知时，依赖任务进入 blocked，不盲目继续。
- `amend_task(task_id,text)`：修改当前计划后续部分；已完成步骤和物理执行回执不可重写。未发送的旧决策作废；当前动作到达安全边界后读取最新状态，再重规划剩余步骤。动作正在执行时只记为 pending change，不承诺即时机械停止。
- `request_cancel(task_id,reason)`：高优先级取消请求，阻止后续工具下发并通过当前已授权的控制端点发出适用的停止/取消操作。不能排在长时间 LLM 请求、TTS 或普通追加任务之后。
- `query_status()`：只读当前任务、动作、计划和真实回执，无需抢占执行线程。状态反馈不额外提交运动任务。

输入意图规则：

| 用户指令 | TaskManager 行为 | 机械动作处理 |
|---|---|---|
| “搬完箱子以后顺便关冰箱” | APPEND，依赖当前任务完成 | 当前任务不受影响 |
| “不拿可乐了，换成拿水” / “放左边桌子” | AMEND，更新当前任务未执行计划并重算权限 | 到安全边界，取最新状态后更新计划；不直接切换正在进行的控制 |
| “停下来”“取消当前任务” | CANCEL，清除未发指令，相关依赖任务阻塞 | 禁止继续下发，使用既有受保护停止路径，等待确认 |
| “你在干嘛”“还有多远” | QUERY，读状态/进度 | 不改变当前动作 |
| 含糊或矛盾命令 | ASK，显示需要确认的内容 | 不自动新增动作或扩大权限 |

优先提供工作台上明确的追加/修改/取消按钮与已识别文本，语音自动分类用现有 RUA Agent 的结构化输出和输入校验；标准的明确停止短语可走经确认的本地控制事件通道，不依赖云端推理，但语音不能替代独立急停。模糊识别不触发新动作。

**版本与竞争控制（必须实现）：** 单个机器人始终最多一个运动任务所有者；队列锁/事件循环很短，不在锁内做网络 I/O。每次修改活动计划更新 plan_revision，模型请求携带 task_id + revision + observation_id，得到回复后和提交动作前两次核验是否仍属当前版本；过时回复作 discarded 并审计，不执行。追加独立的未来任务只更新队列，不必使无关的当前动作失效。已发出的动作不可假装撤销，旧动作真实回执仍记入该 action_id；只有确认边界后可作下一个决策。新的请求不允许全局重置 session.cancel 或清掉旧动作的停止状态。会话切换、连接重建、重启时作废旧 request_id，禁止自动恢复未确认动作。

**状态机：** queued → planning → executing → observing → planning / succeeded；追加和修改显示 pending；取消时进入 cancel_requested → stopping → canceled（下位机已确认）或 stop_unconfirmed/blocked；异常进入 failed/unknown/locked。任务队列和机械状态分别显示。已接收、已经提交、实际成功必须区分。

**上下文持续性：** 复用 run_turn/decide_step 的 history、steps、最新视觉观测和已证实回执。将新用户指令作为新的事件追加到同一个 task/session，而不是用新字符串覆盖旧任务，亦不能无条件开启一个新的 run_turn。修改计划需重新做当前版本的 Permit/scope 校验，不传播旧授权。当前 real 路径有意隔离 history 和现场信息，只允许已授权数据发送；持续上下文本地维护，送模型的文本、视觉/机器人状态仍遵循原有数据许可与最小披露原则，不擅自把真机历史或现场图像上传模型。

### 7.4 打断正在执行的动作：多层停止协议

明确区分下列动作：打断语音播报、暂停 Agent 后续规划、取消正在运行的导航、请求机械停止、硬件急停。互不替代。

1. 用户讲话开始时只打断 TTS，不因任意讲话就自动停止机器人。
2. APPEND 不中断运动；AMEND 先作废旧计划未执行部分并等安全动作边界。只有明确请求立即停止，才进入停止流程。
3. 在取消请求到达时，立即禁止派发新动作、作废旧模型回调，调用现有取消逻辑（如 session.cancel；仿真复用已有 stop；已接入 Nav2 使用 Action cancel），同时由现有已授权的、线程安全且独占的控制服务执行必要的机械停步操作。实际真机控制仍走既有 G1Client/Orin Lab 安全路径；不得只结束推理线程或杀进程就声称机器人停止。
4. 读取真实 stop/settled/holding/busy/latched 等状态及控制回执。现有 /stop 会触发锁停，不能把它当正常 pause 后自动 reset；不得自动解锁、开手、解除端部保持、回位或从旧动作续发。特别是持物中断必须遵循现有安全保持/释放策略，无法确认则请求人工处理，不另写强制动作。不修改既有心跳、锁停、权限和故障保护。
5. 网络断开、不可确定停止或回执超时，界面必须明确显示“停止未确认 / 请现场核对”，依赖队列冻结；保留独立硬件急停和人工接管，软件/语音不能承诺物理急停。演示只使用仿真或 mock，实机动作必须另行现场许可。

### 7.5 直接改现有可视化上位机（不要重新设计一套 UI）

利用当前 PyQt5 Desk/AgentPanel、history、execution_panel 和已有状态/传感器画面：

- 输入区增加麦克风开关、录音中/识别中/播报中/离线提示、partial 字幕和最终文本；已有发送按钮在普通任务忙碌时仍允许提交追加或修改意图，但控制申请、关节调试等待原有互锁，不能简单删除所有 busy 判断。
- 增加任务队列面板：当前任务、已完成、进行中、排队、依赖阻塞、取消中、停止未确认；允许显式移动/删除尚未执行的队列项目，不修改已发生动作记录。展示当前计划版本、最新用户追加指令和“应用于下一安全边界”的提示。
- 提供明确的“追加任务 / 修改任务 / 取消当前任务 / 停止播报”交互；人工接管/停止入口沿用现有控制权限，不新增绕过原有保护的按键。
- 执行事件链展示 ASR final → 入队 → 任务决策 → 授权/预演 → 动作提交 → 实际回执 → 新观测 → TTS；使用真实事件时间戳和 job/action_id 关联，不把 UI 发出的请求标为成功。后续到 P1/P2 有真实导航数据后，叠加地图、定位质量和路径，无需重写可视化。
- 默认语音关闭；模拟/真机只读的状态明确标示；原有窗口布局、连接方式、控制方式和仿真模式保持可用。关闭窗口/切换设备时清理语音和任务订阅，旧回调不得控制新设备。

### 7.6 验收测试与可测指标

先以模拟 ASR 事件、mock LLM/运动控制器、真实 RUA 仿真执行场景做确定性测试，再接用户提供的豆包凭据和实际麦克风。保留原有测试和审计；需仿真演示及回放证据，不能用虚构模型结果冒充实际运行。

| 验收案例 | 通过标准 |
|---|---|
| 机器人执行 A，语音“做完再 B” | A 不中断；B 入队且依赖 A；A 成功后执行一次 B；A 异常则 B blocked |
| 执行 A 时说“改拿水” | 旧待执行模型回复失效；当前动作安全边界确认后读取新观测，再规划；权限重新校验 |
| LLM 请求阻塞、TTS 播放或动作执行中说“停止” | 取消事件不等待模型/TTS；停止后续派发；适配受保护停止并核对真实状态 |
| 已 lock-stop、取消未确认、断网、任务失败 | 无自动解锁、恢复或续发；状态明确、人工核对 |
| TTS 正在播报，新语音进入 | 旧语音停止或被替换，普通讲话不擅自触发机械停步；回声不生成重复任务 |
| partial、重复 final、乱序回包、同一 utterance 重放 | 只有唯一最终文本触发一次任务；旧计划回复不执行 |
| 执行中进行状态查询 | 返回真实状态，当前操作不被抢占 |
| 模拟切换到真机、设备断连重连、关闭界面 | 旧会话事件/旧动作失效；默认只读及原有权限不变 |
| 在未授权真机上语音“走到桌子” | 只允许问答/预演或提示授权限制，不能发送动作 |
| 传统键盘输入与原有调试流程 | 保持正常；语音服务不可用时工作台/控制正常工作 |

量测端到端延迟：用单调时间分别记录语音结束、ASR final、TaskManager 接收、界面更新、取消请求发出、控制端回执、观测确认停止及首段 TTS 音频。推荐初期本地任务事件入队/更新界面的 p95 小于 100 ms（在负载与机器条件明确的测试中验证）；取消请求的本地调度延迟单独统计，机械停止时间必须实测、不得承诺固定毫秒数或以请求发送时刻当停止。逐项报告实际 p50/p95、设备/网络/模型、失败与阻塞。

P4a 最终交付：复用的上游音频模块/版本与最小适配差异、现有上位机改动、TaskManager 及契约、语音测试配置模板、任务队列和打断单测/集成测试、仿真演示、技术说明。**需真正跑通上位机内流程，不做只有 UI 没有后台功能的假演示；默认不改变真机控制能力。**

## 8. 增量复用任务：通用感知、任务图、技能、采集与地图工具

**本节是针对 RUA-G1 现有代码与 HoloAgent-0 实际源码的补充审查，属于必读执行任务，不是重新搭建 HoloAgent。** 下文所有上游路径相对于仓库 [HorizonRobotics/HoloAgent@4a050fb](https://github.com/HorizonRobotics/HoloAgent/tree/4a050fbfc0befd11ad8bc3da9b6361cbe9dbc272)，保留第 0 节全部安全限制。RUA 路径是已审查基线，Codex 启动时再核对现场/当前 main。

### 8.0 复用边界与实现顺序

| 任务 | 优先级 / 前置条件 | 保留 RUA 现有能力 |
|---|---|---|
| YOLO-E + RGB-D 3D 目标检测 | P0 并行，先离线照片/真实录制数据 | agent/rgbd.py、perception.py、live_vision.py、scene_tool.py、spatial.py |
| DAG 任务图与虚拟校验 | P0 并行，随 7.3 TaskManager | live_agent.py、Desk inference、Permit、执行与审计 |
| 传感器录制与回放诊断 | P0，与第 3 节合并 | g1_measured.py、g1_lidar.py、现有采集所有权 |
| PCD/栅格地图与编辑器 | P1，随 SLAM 建图 | 现有 Desk、导航只读接口 |
| 技能规范与校验 | P1，并行 | skill_catalog.py、office_intent.py、office_guide.py、office_policy.py、office_feedback.py |
| FSR-VLN 语义空间记忆 | P4b，可靠地图/位姿和 RGB-D 之后 | 现有场景记忆、导航目标契约 |
| 多机器人调度 | P2 需求池，不进入本期实现 | 单机器人唯一控制所有者 |

优先使用上游原包、函数、工具脚本或窄范围提取；只为数据协议、相机/坐标、依赖环境和现有安全/权限接口作适配。新增代码前检查 RUA 已有实现。每个模块提交 upstream URL、commit SHA、源码相对路径、license/权重授权、复用方式、最小补丁 diff 和新增文件清单；说明无法复用的具体原因。禁止复制整套 AgentOS、另建第二个 UI 或第二套真机服务。模块和候选 worker 默认关闭，无凭据或模型时如实标记 unavailable；仿真/mock/录制/真机只读在 UI 和报告中明确区分。

### 8.1 P0-A：复用 YOLO-E 开放词汇识别与 RGB-D 三维定位

当前 `agent/live_vision.py` 的 candidates 有颜色/特定物体假设，`agent/perception.py`、`agent/spatial.py` 有桌面、可乐等任务几何；`agent/rgbd.py` 已有米制深度、内参/反投影、混合表面和深度空洞拒绝，`agent/scene_tool.py` 已有独立候选证据。不要删除这些成熟的测量/验证链路。

直接复用：

| HoloAgent 源码 | 接入方法 |
|---|---|
| `agentic_robot/core/src/perception/perception/detectors/yoloe_detector.py` | 复用 Yoloe2DDetector / process_image / set_text_prompts / set_visual_prompts，输出类别、置信度、bbox、mask |
| `agentic_robot/core/src/perception/config/config.yaml` | 采用 yoloe-11l-seg-pf.pt（prompt-free）与 yoloe-11l-seg.pt（指定类别）；核查真实权重获取及许可，不伪造权重 |
| `agentic_robot/core/src/perception/perception/modules/detection_3d.py` | 复用 Detection3DModule.process_detections 的掩码深度提取、反投影、离群点滤波、中心与包围盒算法；把 ROS 发布与核心计算隔离 |
| `agentic_robot/core/src/perception/perception/__init__.py` | 参考 G1PerceptionNode 的数据接口和可视化；只运行读传感器的模块，不要求引入 ROS/Redis 整套依赖 |

建议增加薄适配器（如 `agent/vision_adapter.py`，名称按仓库实际风格），模型先在 Windows/WSL 的独立 uv/venv GPU worker 推理；Orin 保持原 RGB-D 采集/控制，验证 arm64 性能后再决定部署位置。上位机现有视频画面叠加 mask/bbox、类别、有效深度、三维位置、置信度及观测时间。GPU worker 不持有机器人控制凭据。优先本机直接调用或沿用现有 worker/IPC 模式；上游 Redis pickle 协议不用于不可信来源或暴露网络，不必部署 Redis。

关键契约（沿用现有 Observation/Frame 结构，必要时补字段）：
- FrameBundle：唯一 frame_id、RGB/depth 对应采集时戳、相机 K、对齐分辨率与深度单位、camera frame、同一观测时间的 TF/pose、有效深度掩码。
- ObjectObservation：source_frame_id、检测类别/score/bbox/mask、有效点数和深度统计、center_xyz/bounds、坐标系、测量状态/拒绝原因；map 位姿不可验证时只输出相机坐标，不输出伪造世界位姿。
- **修复异步 RGB-D 错配风险：** 上游异步 GPU 回调会读取 latest depth；必须绑定提交识别时的原始配对 depth/K/pose。超时、相机挪动、帧号不一致、对齐/时钟异常时拒绝三维输出，而不是用新帧替换旧帧。使用有界缓存、丢弃过期回包。
- 将上游 ZED topic、内参及 frame 替换为实际 D435i/现有 RealSense 数据；不照搬 ZED 外参。保留原始深度与滤波后的独立有效性标记。对于反光、透明或空洞表面，不能把填补值、2D 框中心或模型臆测当作精准物理坐标。
- 输出的是检测目标位置和粗略三维尺寸，不是可靠 6D 抓取姿态/接触力，不允许直接生成机械动作。继续走 RUA 现有 scene_tool / Permit / 真实反馈验证；保留原有颜色检测为标注清楚的可选回退，不让其覆盖已确认观测。

验收：至少用真实录制或公开 RGB-D 图像验证不同类别、遮挡、背景干扰、动态相机帧错配、深度空洞/掉线和坐标转换；用已知 0.5/1/2 m 距离目标报告误差/无效比例；记录模型来源、设备、推理延时 p50/p95 和 2D/3D 成功/拒绝率。无独立真值不声称绝对精度；没有真实模型就保留阻塞，而不是只画假检测框。默认只读。

### 8.2 P0-B：复用 DAG 长任务校验，接第 7 节 TaskManager

参考 `agentic_robot/agentOS/sandbox_test/long_horizon_text_runner.py`，优先抽取或包装以下已实现方法：
- `_validate_and_normalize_dag`、`_has_cycle`：检查节点 schema、重复 ID、未知/自依赖、循环。
- `_build_dependency_closure`、`virtual_validate`：依赖闭包、拓扑推进、同 robot_id 串行资源冲突校验、ready nodes 与不可推进检测。
- 上游 dag_plan.yaml、virtual_validation.yaml、execution_result.yaml 的结构只参考，记录继续用 `agent/run_audit.py`、Desk history/执行面板；不新建另一套日志系统。
- `agentic_robot/agentOS/holoagent_skills/skills/workflow/SKILL.md`：参考目标、适用范围、前提、成功条件、终止条件等任务定义。

接入 RUA 第 7.3 节现有计划版本/取消状态机：使用 RUA 当前 tool registry、skill_catalog、office_policy.Permit 和上下文；去掉上游固定 robot ID/skill allowlist/示例目标/独立 LLM 客户端/HTTP 执行逻辑。DAG 每节点关联 task_id、action_id、robot_id、depends_on、skill_id、参数、状态及实际回执、plan_revision。将 DAG 转为现有 steps 的只读展示；已完成节点和回执保持不可变。用户追加/修改后仅重验受影响的未执行子图，保留活跃节点安全边界，重验权限与依赖；取消后阻止新节点发出，等既有停止确认。失败、未知、取消的前驱不自动视为成功；对同一设备最多一个运动任务。若上游方法引用硬编码执行器或文件/网络 I/O，最小化拆出纯计算函数并注明差异。

**virtual_validate 是流程结构检查，不是物理仿真、路径避障或授权证明。** 禁止复用 LongHorizonTextRunner.execute、_execute_single_node、_call_robot_navigation、_call_robot_arm 直接向实机发请求；唯一动作入口仍为原 RUA runner，经 Permit、已有 HTTP/SDK 和任务互锁，保留 office_feedback 的真实视觉/运动回执验证。禁止将工具调用返回成功当成物理任务成功。

验收：顺序 DAG、跨节点依赖、重复/不存在 ID、环路、单机器人并发资源冲突、失败前驱、执行中追加“完成后再 B”、修改未执行节点、取消、旧 revision 回包、断线重连，均有不接机器的确定性测试。工作台可视化依赖图/当前节点/blocked 原因及真实回执，复用现有 execution_panel，不另做上位机。动态追加/停止不是 HoloAgent 现成能力，需通过第 7 节薄调度实现并验收。

### 8.3 P0-C：复用传感器采集与回放工具，解决深度/雷达质量问题

直接参考仓库根目录 `scripts/recording/`：
- `record_all_sensors_forslam.sh`：MCAP rosbag2 多传感器录制。
- `record_for_lidarcam_calib.sh`：雷达与相机标定数据。
- `record_for_imu_calib.sh`：IMU 静态录制，供噪声/Allan 分析。
- `record_for_memory_update.sh`：语义地图增量所需观测录制。

重用 ros2 bag record --storage mcap 和话题组织方式，仅替换 ZED 话题为已验证 D435i/MID-360/实际机器人状态、TF/TF_static、camera_info 及时间戳；rosbag2 依赖不满足时记录阻塞。录制脚本不是自动标定算法，标定需按第 3 节独立核验。如果 DDS 只有 XYZ，不能构造虚假逐点时间。只订阅现有读端，不重复启动相机或 SDK 控制节点，不改变 DDS 网卡或现场雷达配置。

在已有上位机的传感器/诊断页增加只读频率、帧间延迟、RGB-D 时间差、有效深度占比、点云数量、掉帧、时间/坐标系质量、录制/停止录制和离线回放标识。录制需手动授权与明确本地存储路径，设置时长/容量限制、防磁盘耗尽；播放只能进入隔离回放 namespace（不能重放实机控制话题）；原始现场 bag 与地图等大数据留在本机 Git 忽略目录。关联旧有 run_audit 的 observation_id/任务事件，便于找出“看错、定位错、规划错、执行失败”，不要重复实现审计。验收：录制与回放话题清单、实际 stamp/frame_id/type/rate 和缺失数据报告；模拟数据需明确标记。原服务运行不受采集或录制故障影响。

### 8.4 P1-A：直接复用地图生成与编辑工具

- `agentic_robot/tools/pocket2_toolbox/pocket2_locnav_pipeline/grid_map_gen.py`（PCD/PLY、旋转、Z 高度滤波、离群点滤波、pointcloud_to_gridmap、save_pgm、save_yaml），配套 `config_grid_map.json`、`pcd2pcd.py`、`pcd2ply.py`。沿用其 CLI/配置和转换算法，将绝对路径改为可配置、本地私有目录；Pocket2 的专用 keyframe/pose 格式不能盲拷。
- `agentic_robot/tools/map_editor_gui/get_xyr.py`：复用 load_map、pixel_to_map_coords、map_to_pixel_coords、航向计算和目标点保存；移植为现有 Desk 地图面板或可选只读工具，不新增第二套控制 UI。

**已定位的地图安全缺陷：** 上游 grid_map_gen 的栅格初始化为 -1 unknown，但 save_pgm 把 unknown 与 free 都编码为 255。投影 PCD 也不能据此证明无点区域可通行。必须保留三态语义，按实际 Nav2 map_server 的 trinary/阈值配置编码并做 round-trip 单测（例如 occupied 0、observed free 254、unknown 205；以解码测试结果为准）。未观测空间保留 unknown；只有具备可验证的传感器射线/自由空间证据或现场审核才标为 free，不自研 SLAM，优先复用已有地图导出/occupancy 生成器。未得到可靠 free 时，仅作候选地图可视化。保持地图 origin、resolution、Y 轴翻转、旋转与 TF 一致；未知区不得默认可通行。

验收：已知 occupied/free/unknown 栅格往返一致；测试非零 origin/不同分辨率、已知坐标和 yaw 的像素往返；无效地图、未知区/家具内目标拒绝导航。编辑保存独立候选地图与命名点，不覆盖原地图，不从地图点击直接触发实机运动，必须由现有导航计划/授权入口处理。

### 8.5 P1-B：复用 HoloAgent 技能编写、校验规范，不替换 RUA 技能库

`agentic_robot/agentOS/holoagent_skills/`：
- `skills/{arm-skill,rel-move-skill,robot-service,sem-nav-skill,workflow}/`：参考 SKILL.md、README.md、assets、scripts 的组织。
- `scripts/create_skill.py`、`validate_skills.py`、`list_skills.py`、`show_skill.py`：复用创建模板、校验及索引工具。

RUA 已有 `client/desk/skill_catalog.py` 的 load_combo/decode_combo/catalog、技能可用状态和组合技能；`office_intent.py` / `office_guide.py` 已有工具暴露与场景校验；`office_policy.py` 管权限、`office_feedback.py` 管执行证据。以现有 catalog 为唯一执行注册表，从受信任 SKILL.md 元数据提取技能说明、参数 schema、适用条件、前提、成功判据、终止条件和依赖信息，映射/校验现有 JSON 技能数据；先用步行/转向/观察/命名点等已有技能生成模板，不虚构机器人已经掌握抓取/搬运能力。技能描述、示例、assets 和 scripts 均为输入数据，不能自动执行外部脚本或提升权限；上游 arm/relative move/robot-service 示例只参考契约。任何新增可执行技能都必须显式注册、能力检查和现有 Permit 审查。验收：已有组合技能无回归；缺字段/重复名称/未知工具/不可用技能/越权技能被拒绝；UI 一致展示已掌握、执行中、暂不可用、未接入和原因。

### 8.6 P4b：复用 FSR-VLN 语义地图与空间查询（可靠定位后）

复用 `agentic_robot/fsr_vln/`（`api.py` 的 FsrVlnClient.query、QueryTarget、QueryResult、query_goal_centers）及其 README 的 OVO-Mapping/HMSG 建图/查询流程。`agentic_robot/core/src/navigation/semantic_goal/semantic_goal/semantic_goal_node.py` 复用查询语义、floor/room/object 及 map center 解析，不直接启动其运动目标发布者。先用上游公开样例或已有授权录制数据验证地图构建和查询；后适配 D435i 的 RGB-D+内参+采集时刻的 map pose 输入，检查模型资产、权重许可、依赖与 uv/venv 兼容，不采用 Anaconda、不用假模型补齐缺失权重。语义地图构建先离线/增量可控，不声称现成实时在线建图。

连接 RUA 现有场景/视觉结果和导航技能，保存可追溯的 object_id/room_id、类别、来源时间、map frame、中心/范围、置信度与过期状态。查询“冰箱在哪”“去有水的桌子”返回候选及证据，关联当前地图版本；不可定位、歧义、多目标、已移动、旧地图或时戳失效时请求重新观察/澄清，不覆盖原有可信记忆。**物体中心不是行走目标：** 由 Nav2 已有规划能力在物体附近选择可达、已观测 free、距离合理的站位及朝向，做路径/碰撞、定位质量检查；仍须现有授权。地图 UI 展示语义目标、查询证据、候选站位、规划路径和真实到达回执。验收：以有标注的样例测试语义查找、歧义/不存在/过期目标、地图版本变化和目标在障碍物内部时的拒绝；记录 query 时延与命中情况，不把语义匹配当作抓取/到达成功。

### 8.7 多机器人：暂不实现

HoloAgent 的 multi_robot_ctl 服务和 DAG 可作为后续多设备复用来源（参考 `agentic_robot/services/src/multi_robot_ctl/`）。当前一台 G1 不需要再部署多机器人服务、Agent 通信中间件或共享控制中心；接口可保留 robot_id，未来有实物需求再独立审查多机授权、并发与安全隔离。

## 9. 交付、证据与执行顺序

| 优先级 | 必须交付 |
|---|---|
| P0 | 基线回归、上游锁定、独立构建、只读传感器诊断；并行复用 YOLO-E / 3D 检测（8.1）、DAG 校验（8.2）、录制/回放工具（8.3）；阻塞报告 |
| P1 | FAST-LIVO2 回放、建图、重定位、地图及质量报告；地图生成/编辑（8.4）、技能格式/校验适配（8.5） |
| P2 | Nav2 仿真/回放、速度 dry-run、路径和避障/失效测试 |
| P3 | 现有 API/工作台导航接入、控制权限/安全 mock 测试、候选部署说明；不动真机 |
| P4a（与 P0-P3 并行） | 实时语音 I/O、现有上位机任务队列、追加/修改/打断、连续上下文与安全停止；先仿真 |
| P4b（后置） | FSR-VLN 语义地图/查询与可达目标验证（8.6）；受模型许可、资产及定位质量约束 |

每阶段记录 upstream SHA、RUA SHA、实际命令/输出、硬件或数据来源、测试类型（单测/仿真/回放/真机只读/实机动作）、未完成与原因。优先保存精简的 Markdown/JSON 指标、复现脚本和测试，不提交现场大数据。具体真机精度、避障性能与控制参数在有独立位置/距离真值和现场授权时验收；建议静止 60 秒、已知距离、直线往返及重定位多次对照，报告均值/最大/失败次数，而非用算法自身位姿当真值。

最终交付：独立分支上的小范围适配代码、逐模块 upstream SHA/源文件/许可证/复用差异清单、上游依赖 lock/安装说明、参数模板、隔离候选构建、回归测试及 DEMO 操作手册、风险与现场验收 checklist、变更清单。逐模块给出可复现的真实运行证据与未完成原因；既有真机控制及默认配置的 diff 应为空，必须改现有接口时先说明最小必要改动并取得确认。**不做新 SLAM/Nav2 算法、不替换既有真机控制；不强推 main、不自动部署。** 如现场硬件或依赖不具备，交付已真正运行的阶段及明确阻塞，禁止用假数据、假模型、未测试接口冒充完成。推送按用户授权处理。

### 上游参考

- [HoloAgent 总仓库及发布状态](https://github.com/HorizonRobotics/HoloAgent)
- [FAST-LIVO2 ROS 2 集成 README](https://github.com/HorizonRobotics/HoloAgent/blob/4a050fbfc0befd11ad8bc3da9b6361cbe9dbc272/agentic_robot/core/src/fast_livo/README.md)
- [G1 Nav2 参数](https://github.com/HorizonRobotics/HoloAgent/blob/4a050fbfc0befd11ad8bc3da9b6361cbe9dbc272/robots/unitree/config/nav_params.yaml)
- [Livox ROS Driver 2](https://github.com/Livox-SDK/livox_ros_driver2)
- [RealSense 官方深度后处理](https://github.com/realsenseai/librealsense/blob/master/doc/post-processing-filters.md)

本任务书基于截至 2026-12-28 的静态源码核对，不代表已实测与现场传感器、固件或部署镜像兼容。
