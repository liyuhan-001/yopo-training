# S7E：4 m/s 建筑通道首次诊断实验

本包基于已经完成三次的 S7D 版本，增加独立的 4 m/s 实验。固定原建筑地图、模型、1 m 到达阈值和 2±0.3 m 高度要求，提前开始末端轨迹。先做一次，复核结果后再补第二、第三次。

已在 Windows 完成 22 项离线检查，其中包括 216 组末端初始状态、轨迹边界和几何、控制切换、安装及录包结束流程。尚未运行本版本的 Ubuntu ROS 动力学仿真。离线检查不代替第一次实际仿真。

## 1. 复制完整文件夹

解压 `stage7_speed4_ready_v1.zip`，得到 `stage7_speed4_ready` 文件夹。将整个文件夹复制到 Ubuntu 的 `/home/lyh/YOPO-source/`，与内层 `YOPO`、`Simulator` 和 `Controller` 并列：

```text
/home/lyh/YOPO-source/
├── Controller/
├── Simulator/
├── YOPO/
├── stage7_buildings_ready/
├── stage7_terminal_ready/
├── stage7_height_ready/
├── stage7_speed3_ready/
└── stage7_speed4_ready/
    ├── install.py
    ├── run_trial.py
    ├── manifest.json
    ├── README.md
    ├── verification.json
    └── YOPO/
```

这是新增文件夹，不用替换 stage7_height_ready 或 stage7_speed3_ready，不用手动修改原规划器或 yaml。保留此前的实验包和结果。

## 2. 安装一次

先结束上一轮实验程序。在一个终端执行：

```bash
cd /home/lyh/YOPO-source
/usr/bin/python3 stage7_speed4_ready/install.py \
  --root /home/lyh/YOPO-source
```

看到 `SPEED4 EXPERIMENT INSTALLED AND VERIFIED.` 后继续。

安装检查已完成 S7D 实验的 28 份依赖，只向内层 YOPO 添加 4 个新文件：test_yopo_speed4.py、speed4_policy.py、speed4_logger.py、analyze_speed4.py。重复安装同版本可跳过已有文件；发现不同版本会停止，不覆盖原文件。不需要重新编译、训练模型、安装 CUDA 或修改 conda 环境。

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

## 6. 终端 4：只运行第一次 4 m/s 实验

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
conda activate yopo
cd /home/lyh/YOPO-source
python stage7_speed4_ready/run_trial.py \
  --root /home/lyh/YOPO-source \
  --repeat 1
```

这一条命令只飞一次，4 m/s 已写入新启动器。它自动启动规划器、录包、记录器并下发目标；无需额外执行旧的规划器或 rosbag 命令。模型仍为 YOPO_1/epoch50.pth，`repeat 1` 是实验编号，不是模型编号。

正常模式顺序为 `CRUISE → TERMINAL → HOLD`。由于更早开始末端轨迹，无人机可能还在通道内就进入 TERMINAL，这是本版本的预期行为。

看到无人机停住或 `HOLD` 后继续等待。进入目标 1 m 范围后还要完成 10 s 观察。等终端 4 显示：

```text
RESULT PACKAGE: /home/lyh/YOPO-source/stage7_speed4_experiment/S7E_A_w6_v4_r1_z2_trial01_results_日期时间.tar.gz
```

再依次按 Ctrl+C 关闭终端 2、终端 1、终端 3。将这一行对应的 `.tar.gz` 文件发回复核，bag 已包含在内。

如果出现 `FAULT` 或 `TASK SUCCESS: False`，同样保留并发送结果包。故障结束也会尽量自动保存。必须人工中止时，只先在终端 4 按一次 Ctrl+C，等待 `RESULT PACKAGE` 后再关闭其他终端。首轮失败不覆盖原结果，也不要自行放宽判据。

如结果编号已存在，启动器会拒绝覆盖；诊断重跑须先重新启动仿真和传感器，再在终端 4 命令末尾添加新标签，例如 `--tag diag02`。先复核第一次再决定重跑或重复，不要在终点直接启动下一次。

## 7. 本次改变与保留的设置

| 项目 | 已验证的 S7D：3 m/s | 新 S7E：4 m/s |
|---|---:|---:|
| 巡航配置速度 | 3 m/s | 4 m/s |
| 原 YOPO 巡航加速度缩放参数 | 1.5 m/s² | 8/3≈2.667 m/s² |
| 原 YOPO 巡航预测时长 | 10/3≈3.333 s | 2.5 s |
| 末端接管几何条件 | 距目标 ≤10 m，x≥20 m | 距目标 ≤12 m，x≥18 m |
| 末端参考速度上限 | 3.15 m/s | 4.2 m/s |
| 末端参考加速度上限 | 1.5 m/s² | 8/3≈2.667 m/s² |
| 末端参考加加速度上限 | 2 m/s³ | 仍为 2 m/s³ |
| 候选末端轨迹时长 | 5～12 s，每隔 0.25 s | 5～14 s，每隔 0.25 s |
| 巡航实际速度诊断终止值 | >3.3 m/s | >4.4 m/s |
| 到达阈值与停稳条件 | 1 m；速度≤0.3 m/s，连续1 s | 相同 |
| 中心高度目标与评价范围 | 2 m；1.7～2.3 m | 相同 |
| 提速证据 | 接管前连续≥2.7 m/s至少1 s | 接管前连续≥3.6 m/s至少1 s |

仍使用原地图、目标 (30,0,2) m、原 YOPO_1/epoch50 权重、半径 0.35 m 的假设机体球。没有训练网络，也没有修改控制器、CUDA 或原高度模块。原 YOPO 按速度同时缩放巡航加速度和预测时间，因此不是只改一个参数的严格因果对照。

比 3 m/s 提前约 2 m 接管末端轨迹。维持 2 m/s³ 的末端参考加加速度限制，在候选时长中选择第一个满足速度、加速度、加加速度、整段高度和几何约束的五次曲线，不直接放宽加加速度限制。末端开始时仍使用实际位置、实际速度及最近的指令加速度；参考结束后保持目标位置、零速度和零加速度。

接管区在建筑通道内，整条曲线都检查固定四栋建筑、地面及评价区域。几何检查包含 0.35 m 假设半径、0.30 m 跟踪余量和曲线离散误差界限。巡航高度仍沿用已验证的投影方法，保留原垂直速度、加速度和加加速度界限；整曲线检查通过后才发布对应指令。

参考速度上限与实际速度诊断阈值是不同量。4 m/s 是巡航配置，并非要求每个瞬间恒速4 m/s。五次末端曲线不保证从接管瞬间起速度严格单调下降，可能有小幅回升，最终参考速度必须为零。

找不到合格末端曲线、状态或参考过旧、实际高度越界、跟踪误差过大、巡航速度超出诊断阈值等情况会标记 FAULT 并保存证据。这是固定场景的仿真诊断流程，不是实飞故障保护系统。

## 8. 如何判断第一次结果

沿用已有的完整到达、停稳、到达后10 s观察、通道路线、几何与高度要求。记录窗口末尾也必须满足停稳条件。新增版本把原来的90%速度证据门槛相应调整为3.6 m/s：末端接管前连续采样达到该速度至少1 s，大于50 ms的采样间隔打断连续区间。

- `navigation_success`：保留原导航、高度、停稳判据的结果。
- `speed_target_demonstrated`：接管前是否满足3.6 m/s持续至少1 s的记录证据。
- `task_success`：导航、高度、提速证据及数据有效性都通过。

末端误差可能随提速增大，应与既有2、3 m/s结果同时比较完成时间、末端跟踪误差、实际停稳误差与净空，不能只看成功标记。第一次实际仿真是否能通过，仍需运行并复核。

先只运行 `--repeat 1`，发送结果包；通过后再安排第二、第三次重复。每次均重新启动仿真与传感器，从起点开始。当前3 m/s的三份结果已完成，无需补跑或覆盖。

本阶段仍是已知固定直通道中的速度递增实验，尚未实现沿途按净空自适应调速，也尚未验证建筑转角或未知地图。后续需要用窄通道、转角和不同起点检验通用性，并补充相应对照与消融。

恢复 S7D：结束所有本轮程序，重新启动仿真和地图，使用原 `stage7_speed3_ready/run_trial.py` 流程，为新运行指定不同标签。无需卸载本包，保留已经完成的三份原始结果。
