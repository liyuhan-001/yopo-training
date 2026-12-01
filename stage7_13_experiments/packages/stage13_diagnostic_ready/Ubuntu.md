# S13D：右转候选拒绝原因诊断（先做1次）
本包保持 S12B 的候选顺序、调速参数、碰撞检查、终点停车和评分规则；增加每个实际尝试候选的原始末端状态、分数、检查阶段和拒绝原因。它是诊断数据，不合并到第12阶段正式对照组。日志开销可能影响运行时序，仍需检查实际数据。
保留 stage12_rightcorner_ready 和 Simulator_rightcorner，不用编译。

## 安装一次
把 stage13_diagnostic_ready.zip 复制到 /home/lyh/YOPO-source/ 后：
```bash
(
  set -e
  cd /home/lyh/YOPO-source
  /usr/bin/python3 -m zipfile -e stage13_diagnostic_ready.zip .
  /usr/bin/python3 stage13_diagnostic_ready/install.py --root "$PWD"
)
```

## 终端一
```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
cd /home/lyh/YOPO-source
/usr/bin/python3 stage12_rightcorner_ready/run_sim.py --root "$PWD"
```
等待 S12 RIGHT GUARD READY。

## 终端二
```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Simulator_rightcorner/devel/setup.bash
cd /home/lyh/YOPO-source
/usr/bin/python3 stage12_rightcorner_ready/run_sensor.py --root "$PWD" --body-radius 0.35
```
等待 S12 RIGHT MAP VERIFIED。

## 终端三
```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
rviz -d /home/lyh/YOPO-source/stage12_rightcorner_ready/buildings.rviz
```

## 终端四
```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Controller/devel/setup.bash
conda activate yopo
cd /home/lyh/YOPO-source
python stage13_diagnostic_ready/run_trial.py --root "$PWD" --repeat 1
```
自动录包和打包。等待 RESULT PACKAGE、评分输出、命令提示符返回，再停止终端二、一、三。
结果目录 /home/lyh/YOPO-source/stage13_diagnostic_experiment/ ，文件前缀 S13D_R_w4_v4_r1_z2_trial01_results_。
先发送1个结果包，不需连续做3次。如果 TASK SUCCESS 为 False，也保留结果包分析。
