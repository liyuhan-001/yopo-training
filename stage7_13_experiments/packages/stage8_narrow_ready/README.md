# 第八阶段：6→5→4 m 收窄通道，第一次 2 m/s 诊断

此包新增独立地图、规划器和结果目录。原 Simulator、S7 各版代码、模型、实验结果不覆盖。

第一次只飞一次，固定速度设定 2 m/s、到达阈值 1 m、中心目标高度 2 m（允许范围 1.7～2.3 m）。目前没有根据净空自动改变巡航速度。先验证变窄场景是否可行，再做后续速度对照。

## 放置位置

将整个 stage8_narrow_ready 文件夹复制到 Ubuntu 的 /home/lyh/YOPO-source/ 下，与 YOPO、Simulator、Controller 并列。不要复制到内层 YOPO，也不要替换 stage7 的任何文件夹。

```text
/home/lyh/YOPO-source/
├── YOPO/
├── Simulator/
├── Controller/
├── stage7_buildings_ready/
├── stage7_height_ready/
├── stage7_speed3_ready/
├── stage7_speed4_ready/
└── stage8_narrow_ready/          ← 本次新增
    ├── install.py
    ├── run_sensor.py
    ├── run_trial.py
    └── ...
```

安装后会新增 Simulator_narrow/，它从当前 Simulator/src 复制源码，单独替换副本中的建筑地图，使用自己的 build 和 devel。原 Simulator 不动。YOPO 内新增 11 个文件，旧文件不变。

## 实验设计

| 路段 | x 范围 | 墙面之间宽度 |
|---|---|---|
| 宽段 | 5～14 m | 6 m |
| 过渡段 | 14～16 m | 5 m |
| 窄段 | 16～25 m | 4 m |

这是由长方体组成的阶梯式收窄，不是连续斜墙。起点 (0,0,2)，目标 (30,0,2)，建筑高 8 m，假设球形机体半径 0.35 m。检测包括建筑净空、地面净空、采样间扫掠球体接触、分段路线边界和评价区域边界。

末端接管沿用 2 m/s 的距离和约束：x≥25.7 m 且目标距离≤5 m 才尝试接管，速度参考上限 2.1 m/s，加速度上限 2/3 m/s²，加加速度上限 2 m/s³，候选时长 3.5～8 s。高度投影方式和网络权重沿用此前版本；加入已经在后续速度版使用的回调锁、非有限状态/参考过期/超速/接管失败诊断。因此与旧 S7C 并非逐字相同的执行程序；正式归因于地图的对照，应在同一程序版本下另跑宽通道对照。

成功仍要求到达后完整观察 10 s，末尾保持目标误差≤1 m、速度≤0.3 m/s 连续至少 1 s，全程满足高度、路线、几何和控制记录要求。本次还要求巡航记录中速度≥1.8 m/s 持续至少 1 s，防止只设置了 2 m/s 却没有实际达到。

## 安装和编译：只需执行一次

先结束上一次实验的所有 ROS 仿真、传感器、规划器和 RViz 终端。新开一个终端，完整粘贴：

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
cd /home/lyh/YOPO-source

/usr/bin/python3 stage8_narrow_ready/install.py --root /home/lyh/YOPO-source && \
cd /home/lyh/YOPO-source/Simulator_narrow && \
export PATH="/usr/local/cuda-12.8/bin:$PATH" && \
/usr/local/cuda-12.8/bin/nvcc --version && \
catkin_make -j2 \
  -DCMAKE_BUILD_TYPE=Release \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DCUDA_TOOLKIT_ROOT_DIR=/usr/local/cuda-12.8 \
  -DCUDA_NVCC_EXECUTABLE=/usr/local/cuda-12.8/bin/nvcc
```

必须看到 NARROW EXPERIMENT INSTALLED AND VERIFIED. 且编译无错误，才继续。命令显式指定此前已确认存在的 CUDA 12.8，避免又选到 /usr/bin/nvcc 的 10.1。不要对原 Simulator 执行此次编译。

## 终端 1：飞行动力学和控制器

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
roslaunch so3_quadrotor_simulator simulator_attitude_control.launch
```

## 终端 2：新收窄地图和传感器

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Simulator_narrow/devel/setup.bash
cd /home/lyh/YOPO-source
/usr/bin/python3 stage8_narrow_ready/run_sensor.py \
  --root /home/lyh/YOPO-source \
  --body-radius 0.35
```

等待 S8 NARROW MAP VERIFIED: S8_A_step_w6_w5_w4_h8_v1。若地图未验证或传感器报错，先处理报错，不启动终端 4。

## 终端 3：RViz

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
rviz -d /home/lyh/YOPO-source/stage8_narrow_ready/buildings.rviz
```

## 终端 4：第一次飞行、记录和打包

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
conda activate yopo
cd /home/lyh/YOPO-source
python stage8_narrow_ready/run_trial.py \
  --root /home/lyh/YOPO-source \
  --repeat 1
```

一次启动只飞一次，自动发送目标并管理规划器、记录器和 rosbag。不要另开规划器/录包，也不要在 RViz 手动发送目标。

等待终端 4 输出 RESULT PACKAGE 并回到命令提示符。随后依次 Ctrl+C 关闭终端 2、终端 1、终端 3。不要仅因进入目标范围或看到停下，就提前停止程序。程序诊断失败也会尽量打包，请保留失败包；安全中止可直接 Ctrl+C 终端 4，管理程序会保存已有证据。

结果位于 /home/lyh/YOPO-source/stage8_narrow_experiment/，文件名类似：

```text
S8A_A_w6to4_v2_r1_z2_trial01_results_日期_时间.tar.gz
```

把第一次结果包发回即可，先不连续做三次。若本次启动失败，保留原目录；重新诊断时重新启动终端 1～3，在终端 4 命令末尾使用 --tag diag02，避免覆盖。

## 验证范围和回到旧场景

Windows 上已完成 20 项离线检查：地图源码与 JSON 一致、跨分段路线检查、扫掠碰撞、参考曲线几何/动态限制、完整分析链、失败判定、控制模式、安装隔离、录包结束顺序。模拟测试中的历史轨迹重标注只是分析器测试，不是新场景飞行。

尚未在 Ubuntu 编译该副本，也尚未进行新场景 ROS 飞行；实际结果以第一次诊断为准。接触检测基于假设球体与已知长方体，不包含碰撞响应物理。

回到旧 S7 实验时关闭全部本次终端，重新启动旧流程：传感器终端 source 原 Simulator/devel/setup.bash，并使用 stage7_buildings_ready/run_sensor.py；规划器使用对应旧版 run_trial.py。旧场景无需恢复源码或重新编译。

所有 ZIP 内文件名使用 ASCII，中文仅在 README 内容内，避免此前中文文件名解压乱码造成安装失败。
