# Mode 15 双手拧瓶盖 · 真机迁移准备

当前入口是纯本地 MuJoCo。Revo2Agent 和录制脚本默认使用 sim/revo2_transfer.py。橡胶手仿真和 G1Client 通道维持原样。未连接实物，以下数值是待标定的仿真假设。禁止将录出的绝对关节目标直接下发到真机。

## 运行与复验

从 RUA-G1 根目录使用 requirements-desktop.txt 对应的桌面环境。录制另需 pyarrow，本次使用 19.0.0。样本使用同一版本 MuJoCo 4.0.1 复验。先录一条检查接触和两路画面，再按所需条数改 --episodes 并选择新的空目录。

```powershell
python tools/collect_revo2_unscrew.py --episodes 1 --seed 42 --profile transfer --calibration sim/maidong_nominal.json --out runs/transfer_check
python tools/collect_revo2_unscrew.py --verify-only --out runs/transfer_check
python tools/eval_revo2_transfer.py --episodes 3 --seed 42 --out runs/paired_check.jsonl
```

每次从 (0.35, 0) 米附近独立均匀采样 X、Y 各 ±5 厘米，瓶盖转轴阻尼为 0.004 至 0.010 N·m·s/rad，滑动摩擦系数为 1.0 至 1.6。成功后按记录的关节位置渲染，再从磁盘解码双机位 JPEG，独立回放动作，逐帧比较关节、触觉、瓶身位姿、脱扣状态和盖角。只有通过复验的轨迹进入数据集，最多尝试目标条数的四倍。相同种子会重复同一随机序列。

配对试验脚本不渲染。先运行一次教师，再对相同的机器人指令关闭左手接触，比较瓶身平移、倾角、绕竖轴转动及是否达到脱扣条件。对照组不套用必须有左手接触的评分规则。

如需检查更宽的物性范围或生成带测量值的双视角回放，可执行以下命令。回放需要 av 和 Pillow，训练图像不包含诊断叠层。

```powershell
python tools/check_transfer_envelope.py --episodes 6 --seed 2026 --out runs/holdout_check.jsonl
python tools/preview_revo2.py runs/transfer_check/episode_000000 runs/transfer_check.mp4
```

## 场景与控制

```python
from agent.live_agent import Revo2Agent

agent = Revo2Agent()
print(agent.set_hand("left", opening=0.4, touch_threshold=0.2))
agent.scene.reset()
print(agent.run_skill("unscrew_cap"))
```

opening 为 1 时张开，为 0 时闭合。set_hand 按单手任一指尖是否达到指定阈值停靠。每轮技能从 reset 的预抓取姿态开始。负责旋拧的教师要求拇指和至少一个其他指尖触觉都超过 0.15，右手随螺纹上升，转动后松指回腕再抓。位置目标每 50 毫秒更新，仿真每 2 毫秒插值。参考速度上限为手臂 0.4 rad/s、手指 0.6 rad/s，执行器限力矩来自 Mode 15 URDF。它们不代表碰撞时的实测关节速度或真机允许负载。

瓶子用自由关节，瓶底用 8 个接触点支撑。瓶盖相对瓶身转动，盖角乘以每弧度升程得到轴向位移。模拟启封阻力在首次转过 0.1 rad 后切换到持续阻力。默认转过 1.5 圈后释放螺纹约束，抬升 15 mm 后解除横向和偏转约束。盖角是相对瓶身的读数，整瓶跟转不会计入有效拧转。控制器只写入双臂和手指目标。

成功要求实际脱扣、抬升至少 30 mm，双手保持有效接触至少 4 帧。瓶底中心最大平移须小于 15 mm，倾角小于 0.12 rad，瓶身绕竖轴偏转小于 0.35 rad。开始转动后左手不能连续失去支撑 5 帧。以上为 20 Hz 采样验收规则，不是实时硬件保护。右手采用拇指、中指和无名指为主的抓法，个别通道可整条为零。所有 10 路均保留。

## 本次离线结果

160 项离线测试通过，随后单独复跑了 7 项 Revo2 测试。默认条件随机 6 次，改变质量、桌面摩擦、圈数、升程、阻力与瓶位的联合扰动 6 次，全部达到本页定义的仿真终止条件。样本量很小，未估计真机成功率。以下对照复用了前 3 组动作，不计作新增成功轨迹。

| 配对 | 双手时瓶底最大位移 | 去掉左手后的最大位移 | 去掉左手后的瓶身偏转 | 去掉左手后是否脱扣 |
|---|---:|---:|---:|---|
| 1 | 3.6 mm | 8.2 mm | 29.7° | 否 |
| 2 | 3.8 mm | 13.2 mm | 37.7° | 否 |
| 3 | 3.6 mm | 12.0 mm | 34.4° | 否 |

| 单项修改，其他参数保持默认 | 旋拧段数 | 用时 | 瓶盖抬升 | 瓶身最大倾角 |
|---|---:|---:|---:|---:|
| 默认，瓶子居中 | 18 | 81.00 s | 46.4 mm | 1.0° |
| 质量 0.35 kg | 18 | 81.00 s | 46.2 mm | 1.5° |
| 桌面摩擦系数 0.60 | 18 | 81.00 s | 46.4 mm | 1.1° |
| 启封与持续阻力矩 0.09 / 0.024 N·m | 18 | 81.35 s | 46.7 mm | 1.0° |
| 螺纹 2 圈 | 24 | 107.40 s | 46.5 mm | 1.1° |
| 启封与持续阻力矩 0.20 / 0.045 N·m | 19 | 85.85 s | 46.7 mm | 0.9° |

联合扰动按照随机种子 2026 采样，参数范围在 tools/check_transfer_envelope.py 内，保留所有成功和失败记录。这些范围是压力测试设定。固定位置单项修改与联合扰动分开统计。

## 标定与接线后的核对

复制 sim/maidong_nominal.json 为新文件，按同一瓶型和液量填写。保留原始测量记录，避免用训练成功率推断物性。采集时把新文件传给 --calibration，参数随 info.json 保存。

| 参数 | 暂定值 | 待实测内容 |
|---|---:|---|
| mass_kg | 0.62 | 瓶体与剩余液体合计质量，kg，盖子另计 |
| table_friction | 1.25 | 瓶底和所用垫面的等效摩擦系数 |
| turns | 1.5 | 从初始位置到螺纹脱离的圈数 |
| pitch_m | 0.004 | 每完整一圈的轴向升程，m |
| breakaway_nm | 0.045 | 首次开动的阻力矩，N·m |
| running_nm | 0.012 | 启封后继续旋转的阻力矩，N·m |

质量变化只按比例缩放惯量，未重算液面和重心。总螺纹行程需小于当前瓶颈导向高度 15 mm。换瓶型时还应调整几何、接触位置和相机标定。青柠瓶外观按照片估算高 200 mm、主体直径约 68 mm、盖径约 38 mm。标签正面来自用户参考图，背面重复下部图案。模型没有模拟液体晃动、PET 变形、防盗环断裂或全身自碰撞。瓶盖脱离后仍使用瓶身坐标系的相对关节，任务止于竖向抬起，未验证侧向搬运或放盖。

真实设备接入前应先只读核对双臂与手指顺序、正方向、单位、双机位内外参、时间戳和图像延迟。MuJoCo 指腹 touch 为法向力除以 15 N 并限幅到 [0,1]，不是设备输出标定值。Orin 预留单手 tactile 和 tactile_stamp，缺失和过期保持未知，不能当作零压力。实物各指的无接触偏置、受力曲线和饱和量程仍需测量。

仿真教师用到了瓶位、螺纹角度和脱扣状态真值。训练输入不含这些诊断字段。现有 Orin 手部请求是单手开合比例，和数据中的每手 6 维独立关节控制不等价，真机适配还缺逐轴反馈与映射验证。真实部署还需解决整机平衡、碰撞、限位、失联保护和急停验证。

## 与旧版的区别

--profile fixture 可复现旧版固定瓶身、0.85 rad 解锁的快速验证场景。旧样本仅用于格式和接口检查，不能与 transfer 混作同一个任务。旧版单独的 assets/maidong/bottle.xml 只是视觉和关节模板。完整自由瓶模型由 Transfer.configure 在加载时加入，脱扣和握持判定在 Transfer.tick 中执行。

## Colab 读取

样本包解压后进入包含 revo2_dataset.py 的目录。读取端依赖 numpy、Pillow、pyarrow。下面以 PyTorch 加载，训练时按整条轨迹拆分训练集和验证集。

```python
from revo2_dataset import Revo2Dataset
from torch.utils.data import DataLoader

data = Revo2Dataset("transfer_trial", chunk_size=16)
batch = next(iter(DataLoader(data, batch_size=3)))
print({k: v.shape for k, v in batch.items() if hasattr(v, "shape")})
```

这是 Parquet + JPEG 数据集。每条轨迹的 frames.parquet 含相对图像路径、帧号、时间、阶段、盖角、抬升和成功标记。info.json 给出列顺序，episode.json 保存随机参数和终态。每帧间隔 50 ms，observation.state 是动作执行前的 14 个臂关节角、12 个主动手指关节角和 10 个触觉值。各组先左后右，触觉按拇指到小指排序。action 是接下来 50 ms 的 26 维位置目标，含双腕及配合其运动的肩肘，角度均为弧度。

读取器将 observation.images.head 和 observation.images.third_view 转成 RGB、CHW、float32、[0,1]。动作块到达轨迹末尾时重复最后一个动作，action_is_pad 标记补齐位置。为保证在同一平台和 MuJoCo 版本下复现指腹网格接触，Parquet 保留 float64 控制目标，读取器将它们转成 float32 训练张量。接入 ACT 或 SmolVLA 时需根据所用训练框架配置特征名、归一化和任务文本处理。此目录未生成 LeRobot 原生仓库元数据。

## 资源说明

本次数据使用竖标青柠款。项目中的 OpenArm 参考资产源自 [OpenArm V2](https://github.com/la7miao7miao/openarm-pi05-isaacsim-rtc/tree/7602f2390443c2877337457e44ab97638e00490c/isaac_sim/assets_v2)，其原始 USD 整瓶是单个刚体。tools/convert_mizone_usd.py 用 usd-core 将其拆成瓶身与可动瓶盖，默认录制无需安装 usd-core。

## 离线回归

若桌面 Python 尚未安装项目自带的 dev7 包，可在当前 PowerShell 会话临时加载 wheel。

```powershell
python -m zipfile -e (Get-ChildItem wheel/tongyuan_rua-*.whl).FullName work/deps
$env:PYTHONPATH = "$pwd\work\deps"
python -B -X utf8 -m unittest discover -s tests -v
```

## 可选的快速仿真试验

在项目根目录运行以下命令。默认 transfer 和真机控制器均保持原配置。重复录制要另选空目录。

```powershell
python tools/collect_revo2_unscrew.py --profile paced --seed 42 --episodes 3 --out runs/pace_demo
python tools/collect_revo2_unscrew.py --verify-only --out runs/pace_demo
python tools/preview_revo2.py runs/pace_demo/episode_000000 runs/pace_demo/first.mp4
```

sim/revo2_paced.py 中的 Paced 从预抓位开始计时。它先用逆运动学检查旋拧弧线在螺纹底部和顶部的可达性。单次最多转 0.90 弧度，姿态不可达时缩短行程。沿弧线按最忙关节的位移分配时间，松指后沿弧线返回。双手触觉、瓶身稳定、至少拧满 1.5 圈和抬升 30 毫米的成功判定沿用默认模型。每个 2 毫秒物理步记录 26 个主动关节的速度峰值。手臂达到 1.50 rad/s 或主动手指达到 2.2685 rad/s 的轨迹不收录。后者取自当前 URDF 主动指关节中最低的标称速度。该检查不能替代实物负载测试、全身碰撞检查或保护停机。

下表给出相同随机种子 42 的前三次仿真，单位为秒。手臂和手指列为关节目标速度上限，单位为 rad/s。用 Paced() 实例复现对照时，在 reset 之前分别设置实例的 arm_speed 和 finger_speed，然后使用相同的瓶位、阻尼、摩擦系数调用 reset 和 run_skill("unscrew_cap")。

| 手臂 | 手指 | 第一次 | 第二次 | 第三次 |
| --- | --- | --- | --- | --- |
| 0.40 | 0.60 | 69.95 | 71.85 | 74.00 |
| 0.40 | 1.55 | 65.95 | 67.80 | 70.00 |
| 1.36 | 1.55 | 23.50 | 23.45 | 24.15 |

快速配置的前六次均通过，范围为 22.60 至 24.15 秒。第一条正转 9.55 秒，回腕 9.00 秒。快速配置超过现有 Orin 手臂规划速度，只用于研究。1.50 rad/s 是现有超速保护阈值，不能据此认定更高的规划速度可用于真机。手指独立指令仍需实物接口、传感器和负载标定。以上用时均未包含视觉定位、从待机位接近和放置瓶盖。
