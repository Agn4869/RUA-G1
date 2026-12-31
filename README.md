# G1 EDU 29 轴 + Revo2 ｜吊装联调版

RUA-G1 是 Agent 与现场工作台，负责任务编排、感知、预演和实验记录。[Gala](https://github.com/Agn4869/Gala) 维护全身运动框架、仿真和 [HoloMotion v1.4.0 Orin 部署包](https://github.com/Agn4869/Gala/tree/main/deploy)。下文的 Orin 容器服务于 RUA-G1 的现场采集和实验接口。

本版默认只采集。只读不依赖外部监控进程、站立判定、FSM、URDF 或标定结果。动作服务与 CLI 都显式选择同一设备才可能下发。dev7 的四个配置开关保持 false，实验室单步通道独立于 dev7，不执行 dev7 的全轨迹认证。不要同时运行其他上身或手部写入器。

## 1　部署与无设备测试

在 Orin 的新目录中解压。需要 Docker、Python 3 和构建时网络，容器使用 ROS 2 Humble、Python 3.10、SDK2、CycloneDDS、RealSense 和 dev7。这里提供构建材料，不含镜像。

```bash
tar -xzf rua-g1-orin.tar.gz
docker build --platform linux/arm64 -t rua-g1:lab .
docker run --rm --network=none -v "$PWD/tests:/opt/rua/tests:ro" \
  --entrypoint /opt/rua/.venv-orin/bin/python rua-g1:lab \
  -B -m unittest discover -s tests -v
```

包内 21 项测试无需设备。Windows 工程另有 1 项使用原 dev7 工作站仿真资源的回环测试，仿真 URDF 不进入部署包。Windows 在 RUA-G1 目录使用原 dev7 虚拟环境运行 python -B -X utf8 -m unittest discover -s tests -v。相机纠畸测试需要 OpenCV，Windows 测试副本装在 audit/testdeps。

## 2　只读启动

在同一个 Bash 终端执行。第一次启动会自动建立 private/site.yaml。需要先配置网卡或灵巧手时，先执行 mkdir -p private 和 cp -n orin/g1_site_template.yaml private/site.yaml。旧版用户把配置合并到新模板。必要时改 eth0 和 DDS 域。首轮无须接入灵巧手或相机。

```bash
export RUA_READ_TOKEN="$(python3 -c 'import secrets;print(secrets.token_hex(32))')"
bash run_orin_container.sh --dry-run &
sleep 5
bash g1.sh state
bash g1.sh frame > head.json
```

若启动较慢，查看 docker logs rua-g1-lab 后重试。state 中超过 200 ms 的通道显示 null。body 包含 29 项 q、dq、rpy、温度、故障、设备 tick 和本机单调到达时间。未独立测得的 standing、estop、fsm_id 保持 null。全部状态均可观测，CRC 错误帧丢弃，同 tick 不刷新有效期。独立诊断命令为 bash run_orin_container.sh ticks eth0。

D435i 输出 base64 JPEG 与按 shape 重排的小端 float32 米制深度。时间源降级为 arrival 时仅表示接收时刻，不能用于严格的手眼同步。非零畸变打印告警，Brown 使用 OpenCV，modified Brown 标为近似，其他模型保留原图并标为 uncorrected。头部采集和手部采集相互独立。失去画面后不能把旧帧用于操作。

## 3　单步预演

单臂及双臂数组顺序为肩俯仰、肩横滚、肩偏航、肘、腕横滚、腕俯仰、腕偏航。单位 rad。单步仅变更列出的手臂，腰和未选手臂维持起点。灵巧手 opening=1 为张开，0 对应耦合上限的 80%。每次每轴最多向目标推进 0.12 rad，剩余量不排队。手部预演需要真实反馈和匹配的 URDF。

```bash
LEFT='{"kind":"arm","delta":{"left":[0.01,0,0,0,0,0,0]}}'
PAIR='{"kind":"arm","delta":{"left":[0.01,0,0,0,0,0,0],"right":[0.01,0,0,0,0,0,0]}}'
HAND='{"kind":"hand","side":"left","opening":1.0}'
bash g1.sh step --dry-run --action "$LEFT"
bash g1.sh step --action "$PAIR"
bash g1.sh step --dry-run --action "$HAND"
```

只读启动时没有发布器。未加载模型的手臂预演会显示 limits_verified=false，只校验格式、增量及当前传感器保护，不可据此执行。没有实测状态会明确拒绝预演。

## 4　实机配置与显式授权

先结束只读实例。将实机匹配的 URDF 放到 private 目录，填入 site.yaml 的相对路径 urdf、sha256sum 实测哈希 urdf_sha256、实际 end_effector。不得使用 smoke_assets。双手通过现有 ROS 2 驱动反馈。按实际设备填写 sensors.hands.left 和 right 的 topic，反馈为带系统时间戳的 sensor_msgs/JointState，必须有实测 position、velocity。核对 ROS_DOMAIN_ID。串口设备可通过 HAND_SERIAL 指定，SocketCAN 通过 HAND_CAN_IF 和 host 网络提供。本程序不启动厂商驱动。

要启用手部写入，另填独立 command_topic 和 command_joints。采用 ROS 2 JointGroupPositionController 的 std_msgs/Float64MultiArray。topic 必须为实际控制器的绝对 /…/commands 名称。command_joints 必须按控制器实际顺序列出同侧六个主动关节，与模板 names 的六个值一一对应，顺序可不同。不要填从动轴。订阅者数量必须为一。错误的控制器顺序无法靠消息本身识别。只配置单侧时另一侧不可写。

仅在吊装保护、无负载、人员退出运动范围、硬件急停可用、确认无其他写入器且核准该机 ArmSDK 模式和增益后再逐项试验。当前 ArmSDK 为位置控制，Kp=60、Kd=1.5。没有环境避障、碰撞规划或持物防坠。先检查单步方向与退出后的原控制器行为。以下命令可能引起真实运动，请逐行操作，不要整段自动执行。

```bash
docker stop rua-g1-lab
export RUA_STEP_TOKEN="$(python3 -c 'import secrets;print(secrets.token_hex(32))')"
bash run_orin_container.sh --enable-arm &
sleep 5
bash g1.sh state
bash g1.sh step --dry-run --action "$LEFT"
# 仅现场确认后单独执行
bash g1.sh step --enable-arm --action "$LEFT"
```

单独换手部试验时先 docker stop rua-g1-lab，再 bash run_orin_container.sh --enable-hand & 。确认 state、反馈方向和手部预演后，显式执行 bash g1.sh step --enable-hand --action "$HAND"。服务也支持同时授权两个通道，客户端每次仅选一类动作。

## 5　保护和接入约定

- 立即停止请求用 bash g1.sh stop，或 docker kill --signal=USR1 rua-g1-lab。前台 Ctrl+C、SIGTERM、通信或心跳超时同样中止。锁停后只观察，排查后重启服务。不要使用 SIGKILL 作为平滑退出。
- 动作要求串联 PR、有效 CRC、无故障、基础倾角不超过 0.16 rad、保守躯干倾角不超过 0.18 rad。手臂插值限速 0.4 rad/s，手指 0.6 rad/s，接管和移动时记录跟踪偏差。命令限速不能替代实测机械速度保护。
- 上身同一轴（12–28）连续 3 个不同 tick 达到 75°C 触发软件温度保护。腿部不参与此判断。全身电机故障码仍独立生效。重置时需上身低于 75°C。
- 普通异常固定目标，按当前权重用 4 秒降至零。控制心跳丢失且反馈正常时，先保持 3 秒。仅急停与已确认的电机故障可快速释放。缓降中短暂写入失败时暂停降权，恢复后从中断处继续。若连续 4 秒不能写入，报告释放未确认，须现场核对物理急停。权重曲线不保证物理关节速度，交接时需核对实测轨迹。通过启动脚本运行时，故障交接结束后在 audit/g1-latched.json 保存锁停状态。重启沿用同一审计目录，需人工在工作台点击「解除锁停」，不会续发旧动作。
- 仅向 rt/arm_sdk 发上身消息，使用 SDK 要求的 HG 消息容器，只赋值 12–28 与权重槽 29，不向全身话题发布。约 1 秒接管，正常结束或中断后停止推进目标，分 20 帧降权至零。手部中止后不再推进，不强制开手。软件停机不代表硬件确认，断电、进程被杀、链路完全中断时不能保证回零或制动。异常时优先使用独立硬件急停。
- 新接口只监听 127.0.0.1:18839，不能与旧版 dev7 同时占用该端口。需要远程操作时使用核准主机的 SSH 本地转发，客户端运行在发起控制的工作站。共享同一会话密钥，不能将控制密钥交给网页或模型。
- 所有请求使用 POST、JSON 和 Authorization: Bearer 加读密钥。/state、/frame、/stop 的请求体为 {}。/step 使用 {"action":动作对象,"dry_run":true}，默认仅预演。真实执行由 g1_client.py 额外带 X-Step 请求头，先取得一次性票据，200 ms 内以相同动作、ticket 和 dry_run=false 请求，再约每 40 ms 发送 /beat，携带 job。断线不自动重试。RUA-Desk 或 Skydive 初次接入只授予读取与预演。此协议独立于原版 dev7 的 hello/discover/observe，不应直接用原版工作站命令连接。

参考：[宇树 G1 ArmSDK 示例](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/example/g1/high_level/g1_arm7_sdk_dds_example.py) · [ROS 2 位置控制器](https://control.ros.org/humble/doc/ros2_controllers/position_controllers/doc/userdoc.html)


## 真机短步和视觉测距

短步默认关闭。配置 RUA_READ_TOKEN 和独立的 RUA_STEP_TOKEN 后，在服务启动参数中加入 `--enable-loco`。需要同时调试双臂时使用 `--enable-arm --enable-loco`。确保没有其他手臂或行走控制程序在写入。工作台进入「真机 G1 → 关节调试 → 行走调试」。手动点一次只走一步。允许模型行走需另勾选「允许下一次 AI 任务使用短步」。

带控制权限的 POST /walk 每次只接受一个脉冲，前后默认 ±0.20 m/s，转向默认 ±0.35 rad/s，默认持续 1 秒。上限分别为 0.25 m/s 和 0.40 rad/s，持续时间限 0.5 至 1.5 秒，禁止侧移和边走边转。启动前要求 FSM 501、本体反馈正常、倾角不超过 0.16 rad、手臂空闲且本服务的上次控制权重为零。AI 会先释放保持再走。停步后留出 0.9 秒稳定时间，再重新观察。立即停步会锁停。软件停步不替代物理急停。

模型输入含彩色图、伪彩深度图及各自的 0 至 1000 坐标网格。measure 使用深度图网格，单次最多 12 个点，返回 torso_link 毫米坐标。未配准时不能直接套用彩色像素。安装外参采用名义值，实机精度待标定。真机路径检查覆盖自碰撞和双腕，不检查桌面。MID-360 四向最近距离忽略近身 35 cm 范围，仅作提示，未知不代表净空。


## AI 任务复盘

工作台、仿真和命令行按任务写入 audit/agent_runs/日期-时间-模式-短编号/。round-001.jpg 是实际送入模型的组合图。events.jsonl 每行是一条带时间和轮次的记录。按 round 对照 request、model_reply、decision、execution，可区分模型建议、通过检查的增量和实际回执。一次观察可以有多次点测请求，复用该轮图像。rejected 表示未通过检查或决策失败，不能把计划当成下发成功。日志和图像仅在本地保存，包含现场画面，请按实验室权限保管。离线测试可通过 RUA_AGENT_AUDIT_DIR 指定临时目录。

本体回调和过期监测使用 0.5 秒，手部和相机仍单独计时。腿部 0–11 轴始终按 7.5 rad/s 保护。行走及未接管手臂时上身 12–28 轴也按 7.5 rad/s 保护。接管、移动、到位、保持、回位和交还期间（含故障冻结与缓降）上身按 1.5 rad/s 保护。数值为实验设置，未实机验证。
在已有 rua-g1:lab 基础镜像的 Orin 上，可用 docker build --network=none --pull=false -f Dockerfile.lab -t rua-g1:lab-review . 构建独立候选镜像。该命令不替换运行中的服务。

## Mode 5 静态重力补偿

在 Orin 的 private/site.yaml 分别设置 gravity_waist_gain（12–14 腰部）和 gravity_arm_gain（15–28 双臂）。本轮腰部设为 0.0，双臂设为 0.5。Mode 5 未指定双臂增益时，优先读取旧的 gravity_gain，若也未设置则使用 0.5。旧字段不再启用腰部。腰部默认 0.0。0.0 表示关闭，1.0 表示全增益。配置在服务启动时读取，状态接口分别返回这两项，旧字段 gravity_gain 反映双臂配置。仅适用于 arm_only_mode5 和已校验的 g1_29dof_rev_1_0.urdf。模型或实测 mode_machine 不匹配时禁止补偿运行。

以骨盆直立、双侧橡胶手空载为假设。算法从实测关节角计算各关节子树的静态支撑力矩，先按 URDF effort 的 60% 截断，再乘增益和当前接管权重。反馈异常时沿用最后有效补偿并随权重归零。仅写 rt/arm_sdk 的 12–28 轴，29 槽为权重。该上限是模型约束，不能视为连续工作额定力矩。尚未实测实际负载、倾斜、内部控制器叠加及热表现。

离线核对使用 tests/test_gravity.py。桌面端另有 tests/test_gravity_reference.py，使用 MuJoCo 比对静态关节力矩。

tracking 日志的 samples 包含 imu_rpy_rad、q29_rad 和 dq29_rad_s。arm_writes 按时间戳记录每次发布成功后的 weight 和 12–28 轴 tau_nm（前馈指令，非电机实测力矩）。两组各保留最近 1800 条，按单调时间 stamp 对齐。权重归零后 post_release 再采集 5 秒本体反馈。若提前开始下一动作，重叠样本标记 overlapping，状态为 overlap。日志在采样结束后落盘。

### 长任务复盘与碰撞核查

使用新版工作台及配套 Orin 包时，保留 RUA_TRACE_DIR=/data。旧 tracking 文件仍为近期诊断摘要。arm-<编号>.jsonl 按控制周期在后台写入完整手臂会话，超过 1800 条时仍保留开头。每次控制发送成功后记录 write 事件，tau_nm 对应 12–28 轴的指令前馈力矩，单位 N·m。feedback 事件包含 29 轴角度、速度和 IMU 横滚、俯仰、偏航。post_release 为释放后 5 秒读数。未确认权重归零时没有释放后数据。磁盘写入失败、队列溢出或进程崩溃可能导致记录不完整。

工作台通过只读 /trace 分块拉取已完成的文件，使用独立连接。查看 audit/agent_runs/ 下对应任务的 events.jsonl，按 trace_link 中的 trace_id 和单调时间 stamp 关联各轮动作。trace_saved 表示已复制到本地。保持任务未释放时，轨迹还在 Orin 写入。释放后应保持工作台和隧道在线，直到出现 trace_saved。若提前关机或断开，在 Orin 的 audit 目录按 trace_id 查找原文件。模型输入图与决策保存在本地，请妥善保管。

实时 AI 规划使用取图后读取的 29 轴，模型载入时固定该次测量的腿和腰。check_step 逐点检查双臂插值。允许起点已有的碰撞对保持或减小穿透，分离后禁止再次接触。历史 CSV 没有完整腰腿姿态时，tools/render_contact.py 只用于离线重建，参考站姿不可作为真实碰撞证据。
