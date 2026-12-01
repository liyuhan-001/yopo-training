# S11A 首次飞行（Ubuntu）
4 m 宽 L 形通道，10 m 前视，巡航设定 4 m/s，目标高度 2 m，到达半径 1 m。起点 (0,0,2)，终点 (20,25,2)。先飞一次并保存结果。本包用于已完成 S10E 的同一台机器。

## 安装一次
关闭上一轮的实验终端。把 stage11_clearance_ready.zip 复制到 /home/lyh/YOPO-source/ 后，在新终端执行。看到 S11A 4 M/S EXPERIMENT INSTALLED AND VERIFIED 后继续。
```bash
(
  set -e
  cd /home/lyh/YOPO-source
  /usr/bin/python3 -m zipfile -e stage11_clearance_ready.zip .
  /usr/bin/python3 stage11_clearance_ready/install.py --root "$PWD"
)
```

## 终端一
```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
cd /home/lyh/YOPO-source
/usr/bin/python3 stage10_tightcorner_ready/run_sim.py --root "$PWD"
```
等 S10 V2 GUARD READY。

## 终端二
```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Simulator_tightcorner/devel/setup.bash
cd /home/lyh/YOPO-source
/usr/bin/python3 stage10_tightcorner_ready/run_sensor.py --root "$PWD" --body-radius 0.35
```
等 S10 TIGHTCORNER MAP VERIFIED 和 S10_A_left_turn_w4_h8_v1。

## 终端三
```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
rviz -d /home/lyh/YOPO-source/stage10_tightcorner_ready/buildings.rviz
```

## 终端四
```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
conda activate yopo
cd /home/lyh/YOPO-source
python stage11_clearance_ready/run_trial.py --root "$PWD" --repeat 1
```
自动录包、发目标、评分、打包。到达后继续运行，等 RESULT PACKAGE、TASK SUCCESS 和终端四返回提示符，再依次结束终端二、一、三。启动前的校验报错可直接保留终端输出。如果飞行已经启动但评分失败，也应保留结果包。每次飞行重新启动终端一到三。第二、三次分别使用 --repeat 2 和 --repeat 3。
结果目录 /home/lyh/YOPO-source/stage11_clearance_experiment/ ，首包名前缀 S11A_L_w4_v4_r1_z2_trial01_results_ 。

## 本组判据
巡航结束前实测速率至少 3.6 m/s 连续 1 s。保持 2 ± 0.30 m 高度，按顺序通过两道截面，全程检查通道和机体净距。进入 1 m 目标范围后连续 1 s 同时满足距离 ≤1 m、速度 ≤0.3 m/s，并完成进入后的 10 s 观察。经过两道截面后，出口段 y ≥13 m 且距目标 ≤12 m 时尝试受限减速。地图中心线备用轨迹与网络候选的使用次数分别保存在 metrics.json。

S11A 使用原候选曲线前 1 s的机体至建筑净距保守估计。≤1.15 m 时局部速度目标为 3.2 m/s，≥1.40 m 为 4 m/s，中间线性插值。需要减速时保持候选的空间终点、延长轨迹时间并重新检查曲线。目标值是规划参考，实际速度由里程计评价。height.jsonl 和 rosbag 的 /height/status 保留每次选择的预测净距、速度目标、缩放比例。
