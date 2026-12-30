# rm_auto_aim (TXvision - Linux / ROS 2 Humble)

## Linux (Ubuntu 22.04 + ROS 2 Humble) 快速部署与运行

本分支已整合最新实测修复与高帧率优化，适合直接部署到新的 Ubuntu 22.04 Linux 主机运行自瞄：

- **200 FPS 海康相机**：`hik_camera_node.cpp` 启用 `ADCBitDepth=0`（8-bit 读出）与 `DeviceLinkThroughputLimitMode=Off`，`camera_params.yaml` 使用可移植路径 `package://hik_camera/config/hikrobot_mv_cs016_10uc.yaml`。
- **75+ FPS Direct OpenVINO 推理**：`yolo_armor_detector_node.py` 内置 `DirectOpenVinoPoseBackend`（C++ `PrePostProcessor` + `PCORE_ONLY` + `LATENCY`）与零拷贝图像解包。
- **第一步相位与时序修复**：
  - `raw_track_latch.py`：`cv2.solvePnPGeneric(..., SOLVEPNP_IPPE)` 双解物理筛选，消除远距离（2~3.5 m）平面镜像翻转导致的 `v_yaw` 崩塌。
  - `armor_tracker/src/tracker.cpp`：闭合远距离切板死区、限制 `dz` 异常跳变、`DETECTING` 100ms 抖动容错。
  - `basic_aimer_node.py`：动态图像年龄延迟补偿（`latency_compensation: true`），`prediction_time: 0.115`，`anti_spin_height_mode: all`，`pitch_offset_deg: 0.0`（已归零，避免不同距离下额外抬高）。
- **开火权限与录包工具**：整合 V4 `fire_permission_node.py` / `experiment_console.py` / `experiment_test.launch.py`，并附带 `tools/analyze_exp_bag.py`、`tools/export_openvino.py`、`tools/setup_linux_workspace.sh`。

### 一键安装与编译

> 前置条件：Ubuntu 22.04、已安装 **ROS 2 Humble** 与海康 **MVS Linux SDK (`/opt/MVS`)**。

```bash
mkdir -p ~/ros_ws/src
cd ~/ros_ws/src
git clone -b feat/linux-step1-200fps-release https://github.com/jo0625/TXvision.git rm_auto_aim
bash ~/ros_ws/src/rm_auto_aim/tools/setup_linux_workspace.sh
```

### 运行与分析

```bash
# 1. 首次使用串口需加权限（执行后注销重登生效）
sudo usermod -aG dialout $USER

# 2. 锁定 CPU performance 模式以稳定 75+ FPS
echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor

# 3. 启动实验控制台（GUI）
bash ~/ros_ws/src/rm_auto_aim/tools/run_experiment_test.sh

# 或无界面直接启动（更高帧率）
bash ~/ros_ws/src/rm_auto_aim/tools/run_experiment_test.sh --headless

# 4. 分析最新录包
source /opt/ros/humble/setup.bash && source ~/ros_ws/install/setup.bash
python3 ~/ros_ws/src/rm_auto_aim/tools/analyze_exp_bag.py ~/ros_ws/runs
```

---

## Overview

RoboMaster 装甲板自瞄算法模块

<img src="docs/rm_vision.svg" alt="rm_vision" width="200" height="200">

该项目为 [rm_vision](https://github.com/FaterYU/rm_vision) 的子模块

若有帮助请Star这个项目，感谢~

### License

The source code is released under a [MIT license](rm_auto_aim/LICENSE).

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)

Origin Author: Chen Jun

Develop Author: Zheng Yu

运行环境：Ubuntu 22.04 / ROS2 Humble (未在其他环境下测试)

![Build Status](https://github.com/FaterYU/rm_auto_aim/actions/workflows/ros_ci.yml/badge.svg)

## 新增特性及可能的后续优化方向

- [x] 识别器灯条识别由旋转外接矩形更换为最小二乘法
- [x] 识别器调试话题加入角点信息，供后续数据录制使用
- [x] 识别器灯条增加外接矩形中二值化占比过滤条件，减少将大块白光识别为灯条所占用资源
- [x] 识别器增加任务触发条件，适配能量机关等多任务切换
- [x] 跟踪器增加视野内多目标间切换功能
- [x] 跟踪器扩展卡尔曼滤波过程噪声矩阵中增加平移与旋转参数负相关关系
- [x] 可视化适配 Foxglove 新版本
- [x] 控制端选板及开火控制逻辑
- [ ] 跟踪器扩展卡尔曼滤波运动模型由匀速模型改为匀加速模型
- [ ] 识别器角点PNP结合激光测距传感器自动调参
- [ ] 处理装甲板的灯条边缘受装甲板物理结构遮挡问题
- [ ] 预测效果评价器

## 选板逻辑

控制端代码示例 (C)： [Choose armor for rm_vision (github.com)](https://gist.github.com/FaterYU/7b5d65d3fb08545b815e6d70d1dbb562)

## Building from Source

### Building

在 Ubuntu 22.04 环境下安装 [ROS2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html)

创建 ROS 工作空间后 clone 项目，使用 rosdep 安装依赖后编译代码

	cd ros_ws/src
	git clone https://github.com/FaterYU/rm_auto_aim.git
	cd ..
	rosdep install --from-paths src --ignore-src -r -y
	colcon build --symlink-install --packages-up-to auto_aim_bringup

### Testing

Run the tests with

	colcon test --packages-up-to auto_aim_bringup

### Test Image Debugging

测试图片使用的参数单独保存在：

	ros_ws/src/rm_auto_aim/auto_aim_bringup/params/test_images/

其中 `detector_params.yaml` 会在启动时把 `/armor_detector` 的 `debug` 设为 `true`，并加载测试图片调好的阈值、颜色和灯条/装甲板筛选参数。启动后打开 `rqt_reconfigure` 时，`/armor_detector` 节点会自动显示这组已经加载的测试参数，不需要再手动执行 `ros2 param set /armor_detector debug true`。

日常测试图片可以直接运行：

	source /opt/ros/humble/setup.bash
	source ~/ros_ws/install/setup.bash
	ros2 launch auto_aim_bringup auto_aim_test.launch.py

这个测试 launch 会自动启动：

- `armor_detector_node`
- `armor_tracker_node`
- 测试用静态 TF：`odom -> camera_optical_frame`
- `~/ros_ws/test_tools/publish_test_images.py`

查看或临时调整参数：

	ros2 run rqt_reconfigure rqt_reconfigure

临时查看一次灯条调试话题：

	ros2 topic echo /detector/debug_lights --once

如果只想启动 detector、tracker 和静态 TF，不启动测试图片发布脚本：

	ros2 launch auto_aim_bringup auto_aim_test.launch.py start_test_image_publisher:=false

如果真实相机或其他节点已经在发布 TF，不需要测试用静态 TF：

	ros2 launch auto_aim_bringup auto_aim_test.launch.py start_static_tf:=false

## Packages

- [armor_detector](armor_detector)

	订阅相机参数及图像流进行装甲板的识别并解算三维位置，输出识别到的装甲板在输入frame下的三维位置 (一般是以相机光心为原点的相机坐标系)

- [armor_tracker](armor_tracker)

	订阅识别节点发布的装甲板三维位置及机器人的坐标转换信息，将装甲板三维位置变换到指定惯性系（一般是以云台中心为原点，IMU 上电时的 Yaw 朝向为 X 轴的惯性系）下，然后将装甲板目标送入跟踪器中，输出跟踪机器人在指定惯性系下的状态

- auto_aim_interfaces

	定义了识别节点和处理节点的接口以及定义了用于 Debug 的信息

- auto_aim_bringup

	包含启动识别节点和处理节点的默认参数文件及 launch 文件
