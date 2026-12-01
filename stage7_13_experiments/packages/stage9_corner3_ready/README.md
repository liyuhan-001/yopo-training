# S9B：同一 L 形楼间通道，3 m/s，第一次实验

将压缩包解压后的整个 stage9_corner3_ready 文件夹复制到 /home/lyh/YOPO-source/，与 YOPO、Controller、Simulator_corner、stage9_corner_ready 并列。保留 stage9_corner_ready：终端2、3仍使用其中的地图传感器与RViz配置。

本包只新增四个YOPO文件：test_yopo_corner3.py、corner3_policy.py、corner3_logger.py、analyze_corner3.py。安装前校验S9A第一次实际运行快照的122个依赖文件。原程序、模型、地图和结果不改动；不需要重新训练或重新编译仿真器。

## 本组实验条件

| 条件 | S9A | S9B |
|---|---:|---:|
| 巡航速度设置 | 2 m/s | 3 m/s |
| 地图 | 6 m宽L形通道 | 相同 |
| 起点 / 唯一最终目标 | (0,0,2) / (20,25,2) | 相同 |
| 目标中心高度 / 允许误差 | 2 m / ±0.3 m | 相同 |
| 到达半径 | 1 m | 1 m |
| 假设机体半径 | 0.35 m | 0.35 m |
| 规划时域 | 5 s | 10/3 s |
| 规划加速度尺度 | 2/3 m/s² | 1.5 m/s² |
| 尝试末端制动的区域 | y≥20.7且距目标≤5 m | y≥15且距目标≤10 m |
| 末端参考速度上限 | 2.1 m/s | 3.15 m/s |
| 末端参考加速度上限 | 2/3 m/s² | 1.5 m/s² |
| 末端参考加加速度上限 | 2 m/s³ | 相同 |
| 末端候选时长 | 3.5～8 s | 5～12 s，间隔0.25 s |

10 m是开始尝试制动的距离，**到达阈值仍是1 m**。在通过转角后的出口段沿+Y方向接管，目标点保持(20,25,2)。制动参考曲线完整检查建筑、地面、评价区域与高度，保留0.30 m参考跟踪余量和曲率包络。没有增加中间航点。

停稳判据仍为：目标误差≤1 m、实际速度≤0.3 m/s连续至少1 s，并完整记录首次进入目标区后10 s；高度、路线、几何接触及控制健康也须通过。实际巡航速度还必须≥2.7 m/s连续至少1 s。3 m/s是规划速度设置，不表示整段飞行都保持精确的3 m/s。

本组用于比较两种速度配置的过弯、净空和停稳表现。速度提高时规划时域、加速度尺度及末端参数也相应改变，因此不是只改变单个参数的对照。当前仍是固定巡航设置加末端制动，没有按障碍物距离自适应调速。碰撞评价是指定球形机体与固定建筑几何的接触判定；仿真误差不能直接代表实飞精度。

## 安装一次

结束上次仿真的所有终端后，新开一个终端执行：

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
cd /home/lyh/YOPO-source
/usr/bin/python3 stage9_corner3_ready/install.py --root /home/lyh/YOPO-source
```

看到 `CORNER3 EXPERIMENT INSTALLED AND VERIFIED.` 后继续。如果提示文件不一致，保留报错，不要绕过校验。

## 终端1：动力学与控制器

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
roslaunch so3_quadrotor_simulator simulator_attitude_control.launch
```

## 终端2：原 L 形建筑地图传感器

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Simulator_corner/devel/setup.bash
cd /home/lyh/YOPO-source
/usr/bin/python3 stage9_corner_ready/run_sensor.py \
  --root /home/lyh/YOPO-source \
  --body-radius 0.35
```

等待 `S9 CORNER MAP VERIFIED: S9_A_left_turn_w6_h8_v1`。

## 终端3：RViz

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
rviz -d /home/lyh/YOPO-source/stage9_corner_ready/buildings.rviz
```

## 终端4：新的 3 m/s 实验，只飞一次

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
conda activate yopo
cd /home/lyh/YOPO-source
python stage9_corner3_ready/run_trial.py \
  --root /home/lyh/YOPO-source \
  --repeat 1
```

程序自动发送目标、启动规划器、录包、评价并打包。不需要另开规划器或rosbag，不要手动发送目标。`--repeat 1`是第1次飞行编号，每条命令只执行一次飞行。

等待终端4显示 **RESULT PACKAGE并回到命令提示符**，再按Ctrl+C依次结束终端2、1、3。进入目标区或看到HOLD时不要提前停止；程序需要完成到达后的10秒观察。

若程序报错或结果显示TASK SUCCESS为False，也保留结果包。需要手动结束时，在终端4按Ctrl+C，等待保存完成后再关闭其余终端。每次重试都重启终端1～3，将无人机恢复到起点，并在终端4命令末尾增加`--tag diag02`，避免覆盖已有结果。

结果目录：`/home/lyh/YOPO-source/stage9_corner3_experiment/`

第一次文件名：`S9B_L_w6_v3_r1_z2_trial01_results_日期_时间.tar.gz`

先回传第一次结果，检查转角最近距离、路线、高度和末端停稳后，再决定是否继续第二、第三次。若继续，每次都重新启动终端1～3，终端4分别改为`--repeat 2`或`--repeat 3`，不需要重复安装。

## 离线验证范围

Windows已完成24项检查：108组出口段末端状态、解析曲线边界与密集采样复核、两段通道的高度投影与穿楼捷径拒绝、速度达标证据、完整评价链的成功/碰撞/缺少路线门/超时样例、控制接管与异常诊断、安装不覆盖、录包先于规划器关闭及失败包保留。

历史状态时间缩放和人工L形轨迹只用作离线测试夹具，不是新的3 m/s飞行结果。Windows没有执行Ubuntu ROS/CUDA仿真，S9B实际表现以首次飞行录包为准。
