# S7D：3 m/s 建筑通道首次诊断实验

本包基于已经完成三次的 S7C 版本，增加独立的 3 m/s 实验。固定原建筑地图、模型、1 m 到达阈值和 2±0.3 m 高度要求，提前开始末端轨迹。先做一次，复核结果后再补第二、第三次。

已在 Windows 完成 22 项离线检查，其中包括 108 组末端初始状态、轨迹边界和几何、控制切换、安装及录包结束流程。尚未运行本版本的 Ubuntu ROS 动力学仿真。离线检查不代替第一次实际仿真。

## 1. 复制完整文件夹

解压 `stage7_speed3_ready_v1.zip`，得到 `stage7_speed3_ready` 文件夹。将整个文件夹复制到 Ubuntu 的 `/home/lyh/YOPO-source/`，与内层 `YOPO`、`Simulator` 和 `Controller` 并列：

```text
/home/lyh/YOPO-source/
├── Controller/
├── Simulator/
├── YOPO/
├── stage7_buildings_ready/
├── stage7_terminal_ready/
├── stage7_height_ready/
└── stage7_speed3_ready/
    ├── install.py
    ├── run_trial.py
    ├── manifest.json
    ├── README.md
    ├── verification.json
    └── YOPO/
```

这是新增文件夹，不用替换 stage7_height_ready，不用手动修改原规划器或 yaml。保留此前的实验包和结果。

## 2. 安装一次

先结束上一轮实验程序。在一个终端执行：

```bash
cd /home/lyh/YOPO-source
/usr/bin/python3 stage7_speed3_ready/install.py \
  --root /home/lyh/YOPO-source
```

看到 `SPEED3 EXPERIMENT INSTALLED AND VERIFIED.` 后继续。

安装检查已完成 S7C 实验的 24 份依赖，只向内层 YOPO 添加 4 个新文件：test_yopo_speed3.py、speed3_policy.py、speed3_logger.py、analyze_speed3.py。重复安装同版本可跳过已有文件；发现不同版本会停止，不覆盖原文件。不需要重新编译、训练模型、安装 CUDA 或修改 conda 环境。

若校验报错，先保留完整报错，勿跳过校验。安装完成后，这个终端可以关闭或用作下方终端 1。

## 3. 终端 1：重新启动仿真和控制器

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
roslaunch so3_quadrotor_simulator simulator_attitude_control.launch
```

## 4. 终端 2：原建筑地图与传感器

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Simulator/devel/setup.bash
cd /home/lyh/YOPO-source
/usr/bin/python3 stage7_buildings_ready/run_sensor.py \
  --root /home/lyh/YOPO-source \
  --body-radius 0.35
```

等到 `STAGE7 MAP VERIFIED` 后继续。

## 5. 终端 3：RViz

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
rviz -d /home/lyh/YOPO-source/stage7_buildings_ready/buildings.rviz
```

确认无人机回到起点附近。不手动点击目标。

## 6. 终端 4：只运行第一次 3 m/s 实验

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
conda activate yopo
cd /home/lyh/YOPO-source
python stage7_speed3_ready/run_trial.py \
  --root /home/lyh/YOPO-source \
  --repeat 1
```

这一条命令只飞一次，3 m/s 已写入新启动器。它自动启动规划器、录包、记录器并下发目标；无需额外执行旧的规划器或 rosbag 命令。模型仍为 YOPO_1/epoch50.pth，`repeat 1` 是实验编号，不是模型编号。

正常模式顺序为 `CRUISE → TERMINAL → HOLD`。由于更早开始末端轨迹，无人机可能还在通道内就进入 TERMINAL，这是本版本的预期行为。

看到无人机停住或 `HOLD` 后继续等待。进入目标 1 m 范围后还要完成 10 s 观察。等终端 4 显示：

```text
RESULT PACKAGE: /home/lyh/YOPO-source/stage7_speed3_experiment/S7D_A_w6_v3_r1_z2_trial01_results_日期时间.tar.gz
```

再依次按 Ctrl+C 关闭终端 2、终端 1、终端 3。将这一行对应的 `.tar.gz` 文件发回复核，bag 已包含在内。

如果出现 `FAULT` 或 `TASK SUCCESS: False`，同样保留并发送结果包。故障结束也会尽量自动保存。必须人工中止时，只先在终端 4 按一次 Ctrl+C，等待 `RESULT PACKAGE` 后再关闭其他终端。首轮失败不覆盖原结果，也不要自行放宽判据。

如结果编号已存在，启动器会拒绝覆盖；诊断重跑须先重新启动仿真和传感器，再在终端 4 命令末尾添加新标签，例如 `--tag diag02`。先复核第一次再决定重跑或重复，不要在终点直接启动下一次。

## 7. 本次代码改变了什么

| 项目 | 已完成的 S7C | 新 S7D |
|---|---:|---:|
| 巡航配置速度 | 2 m/s | 3 m/s |
| 原 YOPO 的巡航加速度缩放参数 | 2/3 m/s² | 1.5 m/s² |
| 原 YOPO 的巡航预测时长 | 5 s | 10/3 s |
| 末端几何切入条件 | 距目标 ≤5 m，x≥25.7 m | 距目标 ≤10 m，x≥20 m |
| 末端参考速度上限 | 2.1 m/s | 3.15 m/s |
| 末端参考加速度上限 | 2/3 m/s² | 1.5 m/s² |
| 末端参考加加速度上限 | 2 m/s³ | 2 m/s³ |
| 候选末端轨迹时长 | 3.5～8 s，每隔 0.5 s | 5～12 s，每隔 0.25 s |
| 目标到达阈值 | 1 m | 1 m |
| 中心高度目标与评价范围 | 2 m，1.7～2.3 m | 相同 |

速度设置按原 primitive.py 的规则同时缩放巡航加速度和时间，不是重新训练。末端加速度上限匹配 3 m/s 时原有的 1.5 m/s² 参数；保留原垂直轨迹的速度、加速度、加加速度约束。速度数字是配置参数，实际速度需看里程计记录，并非全程恒定 3 m/s。

进入上述末端区域后，从实际位置、实际速度和最近一次指令加速度构造五次曲线，选择第一个满足速度、加速度、加加速度、全曲线高度与几何约束的时长。末端参考使用原位置反馈控制器。末端接管与巡航参考更新使用同一可重入锁，防止晚到的推理结果在接管时替换参考。

末端现在可以从通道内开始，因此检查覆盖整段曲线经过的四栋实体建筑、地面与评价区域，而非假设出口后空旷。几何检查用 0.35 m 假设机体球半径，加 0.30 m 跟踪余量和曲线离散误差界限。记录中的净空仍按 0.35 m 机体半径计算，不把额外跟踪余量重复扣除。

在接管区找不到合格轨迹时立即记录 FAULT；此外保留高度越界、旧参考、跟踪误差监测，增加非有限状态、巡航实际速度 >3.3 m/s、错过接管及接管计算后里程计过旧的诊断。它们用于结束并记录仿真失败，不是实飞应急制动控制器。本包仅适用于当前固定地图的仿真实验。

## 8. 事先规定的评价与后续

沿用 S7C 的到达、停稳、完整 10 s 观察、通道路线、几何与高度判据。停稳仍为三维目标距离 ≤1 m、速度 ≤0.3 m/s，连续至少 1 s，且窗口末尾保持。

为确认配置提速在实际记录中生效，新增独立指标：在末端接管前，实际速度连续采样达到至少 2.7 m/s，持续至少 1 s；大于 50 ms 的采样间隔打断该区间。它是样本证据，不是假定采样间精确动力学。

- `navigation_success`：原 S7C 判据的结果。
- `speed_target_demonstrated`：上述提速证据。
- `task_success`：导航、高度、提速证据和数据有效性同时通过。

本次比较的是适配后的 3 m/s 配置与原 2 m/s 基线；加速度、时长和末端接管同时改变，不能在论文中表述为严格只改一个速度变量的因果实验。3 m/s 首次诊断通过后，再决定第二、第三次重复；之后再安排 4 m/s、窄通道和转角。当前仍未实现沿途按净空自适应巡航速度。

恢复原 S7C：结束本轮所有程序，重新启动仿真和地图，使用原 stage7_height_ready/run_trial.py 流程，并给新结果设置不同标签。无需卸载本包，不覆盖已经完成的三次结果。
