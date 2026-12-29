# G1 办公室离线导航与实机建图准备

本轮使用 2026 年 12 月 29 日 10:14:45 的重建地图。上位机重新启动后，在「地图与导航」选择「离线回放」，点「Nav2 离线仿真」。窗口固定读取 G1_20261229_101445_rebuilt，不跟随背后的回放选项。示例起点为地图坐标 (−2.45, 3.15)，朝 +X，单位为米。它不代表实机当前位置。

点击浅色地面或示例点可以设置目标。仿真窗口可输入「前面有障碍吗」「前进1米」「改到 -0.85,3.15」「停」。新的有效目标先取消旧任务，收到取消回执并确认模拟速度归零后再发出。相同坐标不会重复启动。已有命令在本地解析，其余文字如配置了模型，使用现有 Agent 的模型通道，仅提供指令、仿真位姿、目标和扇区摘要。本轮离线测试使用本地指令和模拟模型响应，没有启用语音。

## 边界与配置

ROS 2 Jazzy 使用独立域 161 和共享内存，速度只发给 /trial/velocity。局部 4 m × 4 m 滚动代价地图使用 2.5 cm 分辨率。全局静态层取自原点云的 10 cm 栅格，未观测格按禁止进入处理。局部激光按地图射线模拟，支持插入障碍。橙点表示局部禁行边界。回波区域数不能当作物体数。唯一定位源是二维仿真积分，按 map → odom → base_link 发布。它没有测量真实步态、定位精度或动态制动距离。

复用 HorizonRobotics/HoloAgent 提交 4a050fbfc0befd11ad8bc3da9b6361cbe9dbc272 的 agentic_robot/core/src/nav_bringup/param/g1.yaml 控制器配置，见 navigation/config/office_dwb.yaml。规划调用 NavFn，局部控制使用 DWB，禁用自动后退和旋转恢复。速度接收器限制前进 0.25 m/s、转向 0.35 rad/s，禁止侧移和边走边转。仿真验收范围为 9 cm、0.15 rad。DWB 停步阈值 0.02 m/s 仅供本轮仿真。

IsolatedLoco 只在显式注入的仿真驱动中开放连续模式。没有新增实机 API。逐次检查 FSM 501、上肢释放、心跳、姿态、激光和偏航。断流通过独立看门狗请求 StopMove。上肢权重未知、非零或动作仍在执行时，禁止持续行走。MuJoCo 原地手臂测试单独运行，零行走指令下保持原有策略的平衡反馈，不测试负重或同步行走。

## 复测

本机需要已配置的 Python、work/deps、Ubuntu-24.04 和 ROS 2 Jazzy Nav2。以下命令在工程根目录执行，只向新的临时目录写入仿真材料。

~~~powershell
$root = Join-Path $env:TEMP ("rua-office-" + [guid]::NewGuid())
python -B -c "import sys; from client.map_data import default_root,load; from client.map_products import occupancy,save_grid; save_grid(sys.argv[1],*occupancy(load(default_root()/'G1_20261229_101445_rebuilt').cloud,.1))" $root
$grid = wsl -d Ubuntu-24.04 -- wslpath -u $root
wsl -d Ubuntu-24.04 -- bash -c 'ulimit -c 0; source /opt/ros/jazzy/setup.bash; python3 -B navigation/office_check.py "$1"' office $grid
python -B navigation/office_report.py $root
~~~

office_check.py 记录真实 Action 状态、路径、原始速度与模拟接收器实际速度。office_report.py 对每条记录单独判定。状态 4 为成功，5 为取消，6 为中止。detour 是窄口拒绝测试，bend 是可行绕行测试。只有到达场景应返回成功。不要同时启动测试和导航窗口。

## 下一轮实机只读采集

退出仿真，确认 SSH 别名 G1 可用，再进入「地图与导航 → G1 实机建图」。在点「开始建图」之前勾选「连续彩色 · 15 cm / 8°」。先静止检查雷达、IMU、彩色、深度、关键帧和点云时间更新，再核验已知前向参照物在机器人坐标系的方位。结束时点「结束并保存」，重新打开这次的新记录核对轨迹和关键帧。采集阶段不下发运动命令。

7 帧历史记录的标称外参投影有共同可见区域，6 帧可以匹配静稳位姿。正前方 ±45°、0.35 至 3 m 的水平距离范围仅有 0 至 5 个雷达点，因此不能据此声明前向无遮挡。外参未改动。

实机起步与停稳标定应另外进行。只读分析工具 navigation/speed_calibration.py 接受 CSV 列 trial,time_s,cmd_mps,measured_mps,observed。每次试验须有独立观测的 still、moving 或 transition 标签。测量数据按时间排序，试验前后有静止记录，指令不超过 0.25 m/s。工具只汇总最低重复起步档和候选停稳阈值，不写回控制器。无实测数据时不报告真实死区。
