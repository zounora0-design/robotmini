# 2027 机甲杯算法组 · 能量机关视觉识别与仿真

本项目用 C++17、OpenCV 和 ROS 2 接入 [robomini_sim](https://github.com/tianze-dev/robomini_sim)。程序从云台相机画面识别灯效，解算待激活靶的位姿，并在 Gazebo 中完成四阶段演示。

[算法组原始仓库及开发记录 · 代码版本 1ed7d90](https://github.com/Eliauklll/robomini-lamp/commit/1ed7d902dfa5ac8dd5c7f41ebd721507a18d5a57)

## 从哪个文件看起

| 任务 | 程序入口 | 观察内容 |
| --- | --- | --- |
| 一　识别灯效 | lamp.hpp、overlay.hpp | 四灯标绿色 Pending，两灯标橙色 Activated。全灭时不画框。 |
| 二　相机显示 | viewer.cpp | 订阅 /camera/image_raw，切到 LIVE，保存同一帧的原图与结果图。 |
| 三　位姿和转角 | aim_node.cpp | 用四个灯心解算位姿，对照当前角和目标角。默认模式只瞄准。 |
| 四　仿真击打 | aim_node.cpp、ballistic.hpp | 检查固定靶、随机固定靶、小能量机关和大能量机关四个阶段。 |

两个节点共用灯效识别函数。控制节点还会读取相机内参和云台反馈。裁判状态只在独立终端中显示，观察相机只用于录制。任务三的早期录像记录了视线瞄准，提交版在两种模式下都会计算补偿后的指令角。

## 运行环境

本次使用 Ubuntu 24.04（WSL2）、ROS 2 Jazzy、Gazebo Harmonic 和 OpenCV 4.6。构建需要 CMake、C++17 编译器、ament_cmake、rclcpp、sensor_msgs、OpenCV 开发包和仿真仓库提供的 robomini_interfaces。以下命令假设仿真工作区已经在 ~/robomini_sim 构建完成。

### 1. 启动仿真

每个新 Bash 终端先加载下面的环境。仿真安装在其他位置时，按实际路径调整第二行。

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/robomini_sim/ros2_ws/install/setup.bash
~~~

在第一个终端启动一个仿真实例，保持窗口运行。

~~~bash
ros2 launch robomini_sim sim.launch.py gui:=true render_backend:=cpu
~~~

### 2. 查看相机画面

新开终端，在团队仓库根目录运行 `cd algorithm`，确认当前目录里有 CMakeLists.txt 和 run.sh，再启动显示程序。

~~~bash
bash ./run.sh
~~~

按 0 返回 LIVE，按 1 查看仿真截图，按 2 查看练习图。按 S 保存图像，按 Esc 退出。实时采集的原图和标注图分别保存在 shots/live_数字/raw.png 和同目录的 result.png。

### 3. 查看位姿与角度

在 `algorithm/` 目录启动只瞄准模式。日志中的 t_cam 以米为单位，reproj 以像素为单位，yaw 和 pitch 以弧度为单位。箭头左边是反馈角，右边是指令角。

~~~bash
bash ./run_aim.sh
~~~

### 4. 复现四阶段仿真

先用 Ctrl+C 结束上一步的瞄准节点。只在仿真环境中使用下面的演示模式。

~~~bash
bash ./run_aim.sh --ros-args -p command_mode:=2
~~~

另开终端加载环境，查看阶段切换。

~~~bash
ros2 topic echo /rune/state
~~~

本次主录像首轮各阶段完成时的累计分依次为 150、350、600、900。完成大能量机关后，模式切回 small。后三个阶段的 3 秒指待激活靶未被命中时的换靶等待时间。

## 离线测试

在团队仓库的 `algorithm/` 目录中运行以下命令，测试本身无需启动 ROS 2 或 Gazebo。

~~~bash
g++ -std=c++17 -O2 tests/geometry.cpp -o /tmp/geometry_test
/tmp/geometry_test
g++ -std=c++17 -O2 tests/ballistic.cpp -o /tmp/ballistic_test
/tmp/ballistic_test
~~~

灯效测试含 900 组合成样例和一张包含两个完整靶板、一个裁切靶板的图像。弹道测试含 8 组用例。这些测试用于核对函数输出，不能据此推算实拍识别准确率或单发命中率。
