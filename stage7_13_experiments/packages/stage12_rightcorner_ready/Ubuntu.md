# S12 右转通道对照实验

目标 (20,-25,2)。两种方法共享实际右转深度图、右转检查点和停车区。编译成功后再启动终端一。

## 安装一次
关闭上一轮的实验终端。把 stage12_rightcorner_ready.zip 复制到 /home/lyh/YOPO-source/ 后，在新终端执行。看到 S12 RIGHT INSTALLED AND VERIFIED 后继续。
```bash
(
  set -e
  cd /home/lyh/YOPO-source
  while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
  source /opt/ros/noetic/setup.bash
  /usr/bin/python3 -m zipfile -e stage12_rightcorner_ready.zip .
  /usr/bin/python3 stage12_rightcorner_ready/install.py --root "$PWD"
  cd Simulator_rightcorner
  export PATH="/usr/local/cuda-12.8/bin:$PATH"
  catkin_make -j2 -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCUDA_TOOLKIT_ROOT_DIR=/usr/local/cuda-12.8 -DCUDA_NVCC_EXECUTABLE=/usr/local/cuda-12.8/bin/nvcc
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
等 S12 RIGHT GUARD READY。

## 终端二
```bash
while [ "${CONDA_SHLVL:-0}" -gt 0 ]; do conda deactivate; done
source /opt/ros/noetic/setup.bash
source /home/lyh/YOPO-source/Simulator_rightcorner/devel/setup.bash
cd /home/lyh/YOPO-source
/usr/bin/python3 stage12_rightcorner_ready/run_sensor.py --root "$PWD" --body-radius 0.35
```
等 S12 RIGHT MAP VERIFIED 和 S12_right_turn_w4_h8_v1。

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
python stage12_rightcorner_ready/run_trial.py --root "$PWD" --mode baseline --repeat 1
```
自动录包、发目标、评分、打包。到达后继续运行，等 RESULT PACKAGE、TASK SUCCESS 和终端四返回提示符，再依次结束终端二、一、三。启动前的校验报错可直接保留终端输出。如果飞行已经启动但评分失败，也应保留结果包。每次飞行重新启动终端一到三。第二、三次分别使用 --repeat 2 和 --repeat 3。
结果目录 /home/lyh/YOPO-source/stage12_rightcorner_experiment/ ，首包名前缀 S12A_R_w4_v4_r1_z2_trial01_results_ 。


## 六次独立飞行
每行是一趟。每次等终端四打包并返回，然后结束二、一、三。重新启动一、二、三并确认地图就绪后才执行下一行。终端四保留 yopo 环境和项目根目录。

    python stage12_rightcorner_ready/run_trial.py --root "$PWD" --mode baseline --repeat 1
    python stage12_rightcorner_ready/run_trial.py --root "$PWD" --mode adaptive --repeat 1
    python stage12_rightcorner_ready/run_trial.py --root "$PWD" --mode adaptive --repeat 2
    python stage12_rightcorner_ready/run_trial.py --root "$PWD" --mode baseline --repeat 2
    python stage12_rightcorner_ready/run_trial.py --root "$PWD" --mode baseline --repeat 3
    python stage12_rightcorner_ready/run_trial.py --root "$PWD" --mode adaptive --repeat 3
首次已跑的 baseline 1 计入六次。S12A 为基线，S12B 为净距调速。
