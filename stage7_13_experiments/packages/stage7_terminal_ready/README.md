# 第一次末端减速与位置保持实验

本包只用于已经运行过的 S7_A 固定建筑通道仿真：同一模型 YOPO_1/epoch50.pth、速度 2 m/s、到达阈值 1 m、假设机体半径 0.35 m。先只跑一次。

这是独立的工程对照版本。原始规划器和阶段 7 文件保留；不需要训练 GPU 作业，不需要重新编译 Simulator 或 Controller。Windows 已做离线数学、代码接口和流程测试，尚未验证 Ubuntu ROS 仿真的实际停稳效果。

## 0. 文件放在哪里

将压缩包解压得到的整个 `stage7_terminal_ready` 文件夹复制到 Ubuntu：

```text
/home/lyh/YOPO-source/
├── Controller/
├── Simulator/
├── YOPO/
├── stage7_buildings_ready/
└── stage7_terminal_ready/
    ├── install.py
    ├── run_trial.py
    ├── manifest.json
    ├── README.md
    └── YOPO/
```

不要用它替换 stage7_buildings_ready，也不要把整个文件夹放到内层 YOPO。安装程序会把新版本文件放到正确位置。

先停止上一次实验的所有相关程序。保留以前的实验数据。

## 1. 安装一次

```bash
cd /home/lyh/YOPO-source
/usr/bin/python3 stage7_terminal_ready/install.py --root /home/lyh/YOPO-source
```

显示 `TERMINAL EXPERIMENT INSTALLED AND VERIFIED.` 后继续。若报版本或文件不符，停在这里，把完整报错发来，不要跳过校验或重新覆盖旧文件。

## 2. 终端 1：仿真与控制器

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
roslaunch so3_quadrotor_simulator simulator_attitude_control.launch
```

## 3. 终端 2：建筑地图与深度传感器

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Simulator/devel/setup.bash
cd /home/lyh/YOPO-source
/usr/bin/python3 stage7_buildings_ready/run_sensor.py \
  --root /home/lyh/YOPO-source \
  --body-radius 0.35
```

等 `STAGE7 MAP VERIFIED` 后继续。仍使用原有地图包，本次不换地图。

## 4. 终端 3：RViz（观察用）

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
rviz -d /home/lyh/YOPO-source/stage7_buildings_ready/buildings.rviz
```

不要手动点目标。

## 5. 终端 4：一次启动规划器、录包、目标下发和记录

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
conda activate yopo
cd /home/lyh/YOPO-source
python stage7_terminal_ready/run_trial.py \
  --root /home/lyh/YOPO-source \
  --repeat 1
```

本终端自动管理规划器、rosbag 和实验记录器，自动选择模型编号 1、epoch50、速度 2 和到达阈值 1。不要另开旧规划器、run_trial.py 或 rosbag。

依次可能看到：

```text
MODE: CRUISE
MODE: TERMINAL
MODE: HOLD
Logger finished: post_entry_window_complete ; closing rosbag automatically.
RESULT PACKAGE: ...tar.gz
```

CRUISE 表示沿用原规划方式；TERMINAL 表示执行末端轨迹；HOLD 表示已发送目标位置和零速度、零加速度参考。HOLD 只是控制模式，不等于实际已经停稳，最终以记录的实际位置和速度判定。

维持终端 1、2、3 运行。即使无人机看起来到了目标，或者出现 `Arrive!`、`HOLD`，也先不要关闭程序。进入 1 米范围后还要记录 10 秒；始终未进入则最多等待 120 秒飞行时间。碰撞范围/评价范围、控制中断或跟踪偏差等异常可能提前结束。

看到终端 4 的 `RESULT PACKAGE:`，说明自动保存流程已结束。此时终端 4 管理的规划器和录包都已退出，再分别 Ctrl+C 关闭终端 2、1、3。若输出异常或 FAULT，发送结果包和报错，不直接反复重跑。

若必须人为中止，只在终端 4 按一次 Ctrl+C，等待自动收集现有证据；不要先关闭它管理的子进程，也不要连续按 Ctrl+C。人为中止的数据不会标记为完整成功。

## 6. 把哪个文件发回来

发送 `RESULT PACKAGE:` 后面的一个 `.tar.gz` 文件，位置类似：

```text
/home/lyh/YOPO-source/stage7_terminal_experiment/
S7B_A_w6_v2_r1_trial01_results_日期时间.tar.gz
```

包内已经包含 rosbag、轨迹、模型/源码校验信息、模式切换、程序日志与自动结束时序，不用再单独寻找 bag。

## 实际改了什么

- 仅添加四个新文件到内层 YOPO：test_yopo_terminal.py、terminal_policy.py、terminal_logger.py、analyze_terminal.py。
- 巡航阶段保留原网络和原加速度控制分支。
- 无人机中心 x≥25.7 m、距目标≤5 m 且状态满足条件后，尝试生成末端五次多项式轨迹。这里的 5 米是开始尝试制动的范围，**不是把 1 米到达判据改成 5 米**。
- 从当前实测位置、速度和最近指令加速度连接到目标位置，终点速度和加速度为零。候选时长 3.5～8 秒，根据速度、加速度、加加速度与几何检查选择可行轨迹。
- 参考速度上限 2.1 m/s、参考加速度上限 2/3 m/s²、参考加加速度上限 2 m/s³。2.1 是末端参考可接受上限，巡航配置仍为 2 m/s。限制的是参考轨迹；实际状态仍单独记录评价。
- 使用固定地图进行碰撞检查，机体半径外再留 0.30 米跟踪余量，并对离散检查中的曲线偏差作保守膨胀。实际跟踪偏差超过余量时标记 FAULT 并结束记录。
- 末端阶段通过既有控制器的非 READY 分支执行位置反馈；HOLD 持续发送目标位置及零速度、零加速度。
- 仍按三维误差≤1 m、速度≤0.3 m/s、连续至少 1 秒评价停稳，并保留到达后 10 秒观察窗口及原几何检查。
- 监控规划指令、SO3 控制指令及模式消息是否持续到达；异常不会静默算作正常实验。

## 实验解释与限制

本包会改变末端轨迹生成和末端控制模式，是一个组合工程基线；不能将改善单独归功于某一组件。它依赖已知的固定建筑地图与特定开阔目标区域，不能宣称为未知城市环境通用的自主避障方法。通道飞行过程仍可能升高，本次优先验证终端停稳，不声称全程固定在 2 米高度。

数学和简化跟踪测试通过不等于真实 ROS 动力学验证。本次只在现有仿真运行，不使用实飞平台。若一次运行通过，再安排重复和消融；当前不用先做三次，也不用升到 4 m/s。

恢复原基线不需要卸载：停止本次全部程序后，使用原 stage7_buildings_ready 和 test_yopo_stage6.py 的流程即可，旧文件没有被覆盖。
