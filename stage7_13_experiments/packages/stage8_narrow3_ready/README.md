# S8B：同一渐窄通道，3 m/s，第一次实验

将 stage8_narrow3_ready 文件夹复制到 /home/lyh/YOPO-source/，与 YOPO、stage8_narrow_ready 并列。保留 stage8_narrow_ready，它提供原地图传感器和 RViz 配置。

本包只向 YOPO 新增四个文件：test_yopo_narrow3.py、narrow3_policy.py、narrow3_logger.py、analyze_narrow3.py。校验已完成 S8A 的 73 个依赖文件；原程序、模型、地图和结果不修改。不需要训练、重新安装 CUDA 或重新编译仿真器。

## 本组条件

| 条件 | S8A | S8B |
|---|---:|---:|
| 巡航速度设置 | 2 m/s | 3 m/s |
| 地图宽度 | 6→5→4 m | 6→5→4 m |
| 目标中心高度 / 允许误差 | 2 m / ±0.3 m | 相同 |
| 到达半径 | 1 m | 1 m |
| 起点 / 目标 | (0,0,2) / (30,0,2) | 相同 |
| 轨迹规划时域 | 5 s | 10/3 s |
| 水平规划加速度尺度 | 2/3 m/s² | 1.5 m/s² |
| 末端制动接管条件 | x≥25.7 且目标距离≤5 m | x≥20 且目标距离≤10 m |
| 末端参考速度上限 | 2.1 m/s | 3.15 m/s |
| 末端参考加速度上限 | 2/3 m/s² | 1.5 m/s² |
| 末端参考加加速度上限 | 2 m/s³ | 相同 |
| 末端候选时长 | 3.5～8 s | 5～12 s，间隔0.25 s |

10 m 是尝试开始末端制动的距离，**到达阈值仍是 1 m**。新程序在窄段内制动，整条制动参考曲线检查建筑、地面、区域边界及高度，机体半径假设0.35 m，参考跟踪余量0.30 m。不能把整套配置比较解释为仅改变单个速度参数的因果效果。

记录成功判据不放宽：位置误差≤1 m、速度≤0.3 m/s 连续至少1 s，完整观察到达后10 s；满足原高度、路线、净空及控制健康判据。巡航实际速度还必须≥2.7 m/s连续至少1 s。仍然是固定巡航设置与末端减速，没有按通道宽度自适应调速。

## 安装一次

结束上次仿真的全部终端后，新开终端执行：

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
cd /home/lyh/YOPO-source
/usr/bin/python3 stage8_narrow3_ready/install.py --root /home/lyh/YOPO-source
```

看到 NARROW3 EXPERIMENT INSTALLED AND VERIFIED. 后继续。若提示文件不一致，保留报错，不要绕过校验。

## 终端1：动力学与控制器

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
roslaunch so3_quadrotor_simulator simulator_attitude_control.launch
```

## 终端2：原渐窄地图传感器

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Simulator_narrow/devel/setup.bash
cd /home/lyh/YOPO-source
/usr/bin/python3 stage8_narrow_ready/run_sensor.py \
  --root /home/lyh/YOPO-source \
  --body-radius 0.35
```

等待 S8 NARROW MAP VERIFIED: S8_A_step_w6_w5_w4_h8_v1。

## 终端3：RViz

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
rviz -d /home/lyh/YOPO-source/stage8_narrow_ready/buildings.rviz
```

## 终端4：新3m/s程序，只飞一次

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
conda activate yopo
cd /home/lyh/YOPO-source
python stage8_narrow3_ready/run_trial.py \
  --root /home/lyh/YOPO-source \
  --repeat 1
```

自动发送目标、启动规划器、录包、评价和打包。不要另开规划器或 rosbag，不要手动发送目标。每条 --repeat 命令只飞一次，不是连续飞三次。

等待终端4显示 RESULT PACKAGE 并回到提示符后，再按 Ctrl+C 依次结束终端2、1、3。看到进入目标区或停稳时不提前停止。管理程序会先完成记录，再关闭录包，最后停止规划器。

若发生故障，也保留生成的包。手动中止按终端4的 Ctrl+C，等其保存后再关其余终端。重新尝试前重启1～3，终端4加 --tag diag02，避免覆盖已有结果。

结果目录：/home/lyh/YOPO-source/stage8_narrow3_experiment/
文件名：S8B_A_w6to4_v3_r1_z2_trial01_results_日期_时间.tar.gz

先回传第一次结果核对。后续第二、第三次须分别重新启动终端1～3，使无人机回到起点，终端4只将 --repeat 1 改为 --repeat 2 或 --repeat 3。无需重复安装。

## 验证范围

Windows完成23项离线检查：108组末端状态可行性、参考曲线边界和几何、窄通道接触拒绝、高度投影、速度达标证据、完整分析链（包括注入碰撞）、控制接管与异常状态、安装不覆盖、录包先于规划器结束及失败包保留。历史轨迹缩放/重标注仅为测试夹具，不是S8B飞行结果。尚未在Ubuntu运行新3m/s版本，实际表现以你回传的录包为准。
