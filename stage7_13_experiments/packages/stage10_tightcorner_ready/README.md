# S10A：L形建筑转角，2 m/s，第一次诊断

解压后将整个 stage10_tightcorner_ready 文件夹复制到 /home/lyh/YOPO-source/，与 YOPO、Simulator、Simulator_narrow、stage8_narrow_ready 并列。保留此前所有实验目录。安装会新增 Simulator_tightcorner，并向 YOPO 新增11个独立文件。原地图、模型、控制器与旧程序不覆盖。

## 场景与本次目的

起点 (0,0,2)，最终目标 (20,25,2)。先沿+x方向接近建筑转角，再向+y方向绕过内侧建筑。两段通道宽4 m，建筑高8 m，飞行中心高度要求2±0.3 m。直连起终点的线穿过建筑，必须绕角。新场景路线更长，不能直接用到达时间与S8直通道排名。

图片中的虚线只是布局示意；程序只发布一个最终目标，没有发送中间航点。评价用的两条检查线也不指挥飞行。它们要求依次向前通过x=10的入口截面和y=10的出口截面，配合L形路线约束，避免从建筑外侧绕行被判为完成。

本次速度设置2 m/s，到达阈值1 m。末端制动仅在y≥20.7且距目标≤5 m时尝试接管，要求朝+y方向运动；此前直通道的x方向接管条件已经替换。末端速度/加速度/加加速度限值分别为2.1 m/s、2/3 m/s²、2 m/s³，保持与S8A相同的约束强度。

建筑净空和碰撞检测保留：假定球形机体半径0.35 m，与固定长方体及地面比较，检查相邻里程计样本间整段直线运动；不模拟撞击物理。路线判据是对每个通道矩形按机体半径收缩后取并集，在内角附近略保守。曲线的建筑检查保留0.30 m跟踪余量和曲率包络。

成功要求到达后完整观察10 s，目标误差≤1 m且速度≤0.3 m/s连续至少1 s，全程满足高度、路线、区域和记录健康要求；巡航速度≥1.8 m/s连续至少1 s。尚未实现根据净空自适应调速。

这次检验的是原有单目标局部规划在有遮挡转角的表现。离线几何可行不代表YOPO一定能找到绕角轨迹。先只跑一次，失败包也保留，不要连续重复凑成功次数。

## 安装和编译一次

先结束上次实验全部ROS仿真、传感器、规划器及RViz终端。新开终端执行：

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
cd /home/lyh/YOPO-source

/usr/bin/python3 stage10_tightcorner_ready/install.py --root /home/lyh/YOPO-source && \
cd /home/lyh/YOPO-source/Simulator_tightcorner && \
export PATH="/usr/local/cuda-12.8/bin:$PATH" && \
/usr/local/cuda-12.8/bin/nvcc --version && \
catkin_make -j2 \
  -DCMAKE_BUILD_TYPE=Release \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DCUDA_TOOLKIT_ROOT_DIR=/usr/local/cuda-12.8 \
  -DCUDA_NVCC_EXECUTABLE=/usr/local/cuda-12.8/bin/nvcc
```

须看到 TIGHTCORNER EXPERIMENT INSTALLED AND VERIFIED.，且后续编译无错误，再继续。新地图编入C++程序，因此本次需要编译新的Simulator_tightcorner。显式指定CUDA12.8避免旧/usr/bin/nvcc 10.1。若报错，不启动飞行，发送报错原文或截图。

## 终端1：动力学和控制器

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
roslaunch so3_quadrotor_simulator simulator_attitude_control.launch
```

## 终端2：新的转角地图和传感器

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Simulator_tightcorner/devel/setup.bash
cd /home/lyh/YOPO-source
/usr/bin/python3 stage10_tightcorner_ready/run_sensor.py \
  --root /home/lyh/YOPO-source \
  --body-radius 0.35
```

等待 S10 TIGHTCORNER MAP VERIFIED: S10_A_left_turn_w4_h8_v1。看到其他地图名或报错时不启动终端4。

## 终端3：新的RViz配置

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
rviz -d /home/lyh/YOPO-source/stage10_tightcorner_ready/buildings.rviz
```

## 终端4：只运行第一次转角实验

```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
conda activate yopo
cd /home/lyh/YOPO-source
python stage10_tightcorner_ready/run_trial.py \
  --root /home/lyh/YOPO-source \
  --repeat 1
```

自动发送最终目标、记录、评价和打包，不另开规划器或rosbag，不在RViz手动发目标。停稳后等待终端4显示RESULT PACKAGE并回到提示符，再按Ctrl+C依次停止终端2、1、3。管理程序的结束顺序是记录器结束、录包关闭、规划器停止。

若程序主动诊断失败，等待打包，不先停传感器。若必须手动结束，先在终端4按Ctrl+C并等保存完成，再结束其他终端；这种结果会标为中止，仍应保留。未进入目标的运行最多记录120 s；不是看到绕行就立即关闭。

结果目录：/home/lyh/YOPO-source/stage10_tightcorner_experiment/
文件名前缀：S10A_L_w4_v2_r1_z2_trial01_results_

先发送第一次结果包。若启动失败后需要重试，先重启终端1～3，终端4使用新标签，例如 --repeat 1 --tag diag02；不要删除原结果。

## 验证范围

Windows离线完成26项检查：L形路线连续覆盖、采样间穿墙、外侧绕行、检查线顺序、地图C++与JSON一致、72组末端状态、参考高度和障碍检查、单最终目标与转向后接管、合成成功/碰撞/缺失检查线/超时评价、安装隔离、录包结束顺序及失败包保留。合成轨迹是测试夹具，不是新场景飞行证据。尚未在Ubuntu编译或运行新场景。

旧实验文件不变。回到S8时关闭新场景全部终端，使用Simulator_narrow/devel和stage8_narrow_ready/run_sensor.py及对应S8运行器，旧地图无需恢复或重新编译。
