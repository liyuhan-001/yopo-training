# S7C：第一次巡航高度约束实验

本次只飞一次，目标是验证“穿过原建筑通道，沿途机体中心保持在 2±0.3 m，并在目标处停稳”。配置保持 2 m/s、1 m 到达阈值、机体假设半径 0.35 m、同一模型 YOPO_1/epoch50.pth 和固定 6 m 建筑通道。

Windows 已完成离线数学、安装、接口、记录和结束流程测试；尚未在 Ubuntu ROS 动力学仿真中验证本版本。此前三次 S7B 的成功结论保留，不因这次增加高度评价而改写。

## 1. 放置文件并安装一次

下载 `stage7_height_ready_v1.zip`，解压得到整个 `stage7_height_ready` 文件夹，将它复制到 Ubuntu 的 `/home/lyh/YOPO-source/`。这个文件夹与内层 YOPO、Simulator、Controller 和 stage7_terminal_ready 并列。

```text
/home/lyh/YOPO-source/
├── Controller/
├── Simulator/
├── YOPO/
├── stage7_buildings_ready/
├── stage7_terminal_ready/
└── stage7_height_ready/
    ├── install.py
    ├── run_trial.py
    ├── manifest.json
    ├── README.md
    ├── verification.json
    └── YOPO/
```

先关闭上一轮实验程序。在一个终端执行：

```bash
cd /home/lyh/YOPO-source
/usr/bin/python3 stage7_height_ready/install.py --root /home/lyh/YOPO-source
```

看到 `HEIGHT EXPERIMENT INSTALLED AND VERIFIED.` 后继续。安装只添加 4 个新文件，原实验文件保持原样；不需要重新编译 Controller/Simulator 或安装 CUDA、PyTorch。

若提示文件缺失或版本不同，保留报错并发回，不跳过校验。本包依赖已经完成三次实验的 S7B 版本。

## 2. 终端 1：仿真和控制器

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
roslaunch so3_quadrotor_simulator simulator_attitude_control.launch
```

## 3. 终端 2：原建筑地图和传感器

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

## 4. 终端 3：RViz

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
rviz -d /home/lyh/YOPO-source/stage7_buildings_ready/buildings.rviz
```

确认无人机回到起点附近。不手动点击目标。

## 5. 终端 4：本次高度实验

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
conda activate yopo
cd /home/lyh/YOPO-source
python stage7_height_ready/run_trial.py \
  --root /home/lyh/YOPO-source \
  --repeat 1
```

这条命令只飞一次，自动启动规划器、录包、目标下发和记录器。无需再启动旧规划器或另开 rosbag。

可能依次看到 `MODE: CRUISE`、`MODE: TERMINAL`、`MODE: HOLD`。即使看到 HOLD 或无人机已经停住，也继续等待：进入目标 1 m 范围后还会观察 10 s。

等终端 4 显示 `RESULT PACKAGE:` 后，自动保存流程已经结束，再分别 Ctrl+C 关闭终端 2、1、3。把这一行给出的 `.tar.gz` 文件发回；bag 和诊断记录已在包内。

保存位置形如：

```text
/home/lyh/YOPO-source/stage7_height_experiment/
S7C_A_w6_v2_r1_z2_trial01_results_日期时间.tar.gz
```

如果出现 FAULT 或轨迹检查失败，先等它保存结果，并发送结果包及终端报错。首轮可能失败，这也是用于验证新约束的数据，不应覆盖或删除。若必须人工中止，只在终端 4 按一次 Ctrl+C，等它完成保存。

## 6. 实际改动与判据

- 原网络仍决定选哪条轨迹；所选轨迹在世界坐标系下的 x、y 终点位置、速度和加速度保持原值。
- 仅将所选轨迹的 z 终点设为 2 m，终点垂直速度和加速度设为零。从当前实际 z、vz 和最近指令 az 构造连续的五次多项式，沿用原轨迹时长和重新规划方式。没有直接把实际高度或里程计数据修改成 2 m，也没有训练网络。
- 检查整条修改后的参考曲线：中心高度在 1.7～2.3 m，垂直参考速度 ≤0.5 m/s、垂直参考加速度 ≤2/3 m/s²、垂直参考加加速度 ≤2 m/s³；按假设半径 0.35 m 加 0.30 m 跟踪余量及曲线离散误差上界检查已知建筑和地面。
- 几何检查覆盖已知四栋建筑与地面。评价区域边界仍由实际轨迹记录器检查，不要求整段远期预测都留在评价区域；不能据此声称未知区域安全。
- 若修改后的参考撞上建筑，不自动换用未经检查的轨迹，而是标记 FAULT 保存本次失败。实际高度越出 ±0.3 m，或巡航参考超过 0.25 s 未更新，也会标记 FAULT。这是仿真诊断终止机制，不是实飞机载紧急制动方案。
- 巡航仍使用原加速度控制分支；末端仍使用已验证的终点减速和位置反馈保持方案。轨迹变化会改变无人机观测，因此后续网络输出也可能随之变化，不能声称整条水平实飞轨迹与原来完全一样。
- 新增记录 `/height/status`，保存原网络所选终点高度、修改后参考曲线系数、检查结果和检查耗时，方便判断效果或失败原因。

本轮成功要求：原 S7B 的到达、停稳、10 s 观察、路线和几何检查全部通过，同时全程记录的机体中心高度处于 1.7～2.3 m。`metrics.json` 单独保存 `arrival_and_hold_success`（原到达停稳结果）、`height_band_satisfied`（高度结果）和 `task_success`（二者及有效性均通过）。高度指标还包括最大偏差、按时间加权的均方根误差和越界时长。

2±0.3 m 是本次新实验预先规定的中心高度评价范围，不是建筑净空，也不是把目标到达阈值改为 0.3 m。旧 S7B 结果仍按原判据保留。

## 7. 研究解释

该版本是已知固定建筑通道中的高度约束工程基线，依赖地图检查，可能因投影后轨迹不可行而结束。它不代表未知城市环境的通用三维规划，也不适用于必须升高越障的任务。

本次先检验一次实际仿真效果。通过后再决定重复与进一步改进；现在不同时更改速度、到达阈值或地图。

恢复 S7B：结束本轮全部程序，重新启动仿真和地图，使用原 `stage7_terminal_ready/run_trial.py` 流程并选择新的结果标签，保留此前 trial01～03，不需要卸载本包。
