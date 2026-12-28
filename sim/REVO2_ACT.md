# Revo2 双视角 ACT 试训

在 RUA-G1 根目录执行以下命令。使用原有仿真环境，训练另需 PyTorch、NumPy、Pillow 和 PyArrow。模型为项目自带的紧凑型 ACT，包含共享卷积图像编码器、条件变分自编码器、Transformer 编解码器与 16 帧动作查询。它使用本项目的权重格式。仅限仿真，不能直接接入 Orin 或作为真机控制器。

## 训练与评估

```powershell
python tools/revo2_act.py runs/pace42 --out runs/act_demo --val-steps 300 --steps 600
python tools/infer_revo2_act.py runs/act_demo/holdout.pt --episode runs/pace42/episode_000002 --out runs/act_demo/check
python tools/infer_revo2_act.py runs/act_demo/all.pt --episode runs/pace42/episode_000000 --out runs/act_demo/fit
```

已经训练的权重位于 runs/act42。Colab 使用 Revo2_ACT.ipynb 和 Revo2_Paced_Colab.zip。将 Notebook 导入 Colab，按顺序运行，在上传提示处选样本 ZIP。导出的 Revo2_ACT_weights.zip 解压后，替换上面命令中的权重路径即可。Notebook 不需要仿真资产，闭环评估要在本地项目运行。只加载可信权重。输出目录请另选新名称，同名文件会被覆盖。

每帧读取两张 RGB 图像，缩小到 64×48，结合 26 个主动关节位置和 10 路归一化触觉，预测相对当前关节位置的增量并还原成弧度目标。训练损失包含屏蔽填充帧的归一化 L1 和 KL 项。划分按整条轨迹进行，最后向上取整的 10% 留出，其余用于训练和计算归一化参数。第二阶段从头训练全量模型。指标为推理时使用零潜变量计算的弧度平均绝对误差。hold_chunk_mae_rad 表示一直保持当前关节位置的基线。

本次共 1422 帧。前两条训练 300 步，第三条的动作块 MAE 为 0.03717 rad，保持原位的基线为 0.06830 rad。三条全量训练 600 步后，训练集 MAE 为 0.01115 rad。全量评估含训练样本，不能作为泛化结果。

## 仿真推理

Policy.predict(head, third_view, state) 接收两张 240×320×3 的 uint8 RGB 和 36 维状态，返回 16×26 的动作块。默认每 4 帧重新观察，按 20 Hz 执行，限制位置及目标变化速度。仿真每 2 ms 记录关节峰值，每个动作帧后检查稳定性与超速。--episode 只读取场景初始参数，省略则使用默认瓶位。仿真初始化沿用教师的预抓位，推理不读取教师动作、阶段或瓶盖角度，成功判定仍由环境负责。每个输出目录包含 result.json 和 trace.npz。

本次 holdout.pt 在第三个瓶位触发速度保护。all.pt 在第一个瓶位分别按 4 帧和 16 帧重规划，均未建立右手触觉接触，30 秒超时。训练与推理流程可运行，尚未学会自主拧盖。

## 后台采集

本轮目标为另外 200 条，种子 20261224。每条经双视角解码、动作重放和成功检查后才更新计数。保持电脑运行。用以下命令查看进度和进程。

```powershell
Get-Content work/pace200.log -Tail 5
Get-Content work/pace200.err -Tail 5
Get-Process -Id (Get-Content work/pace200.pid)
```

仅在原进程已退出且还未完成时，使用以下命令从上一次提交的轨迹继续。保留相同参数，避免对同一目录启动多个写入进程。

```powershell
python -u tools/collect_revo2_unscrew.py --profile paced --episodes 200 --seed 20261224 --out runs/pace200 --resume
```

采集完成后可用 runs/pace200 替换训练命令中的 runs/pace42。若要使用 Colab，打包带 info.json、全部 episode 子目录及图像的完整目录，上传该 ZIP。200 条没有自动触发新训练。
