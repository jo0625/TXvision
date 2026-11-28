# 自瞄实验面板（默认整车旋转模型）

面板复用 start_full_aim.sh 的计算链路，当前分支默认使用 `rotating`（9 维整车旋转 EKF，4 块装甲板 `NORMAL_4`），也可在面板顶部切换 `single_armor` 对照。

~~~bash
cd /home/jo/Documents/Codex/rm_vision/rm_auto_aim
./tools/run_experiment_test.sh
# 无面板：
./tools/run_experiment_test.sh --headless
# 仅接收串口反馈：
./tools/run_experiment_test.sh --headless serial_only:=true
~~~

面板保留直接启动、停止释放串口、中文错误提示和红色失败信息。完整模式直接连接控制器目标角到串口，不运行原采集脚本的预检、定时测试、录包及 dynamic_follow_test 中继流程。

## 本分支灯条拖影试验

`11.16拖影灯条提取测试` 的 `params/yolo_detector_params_v8_frozen_candidate.yaml` 中，`gray_threshold` 先从 140 改为 120；2026-11-20 按本轮测试要求改为 85。YOLO 权重与置信度不变；调整的是 YOLO 框内传统灯条提取的灰度阈值。Q=0.1、R、额外预测提前量、3000 微秒曝光、0.15 米关联门限和 0.3 秒丢失超时沿用本轮基线。

原命令 `start_full_aim.sh single_armor` 的 `runtime_root` 与面板的 `detector_params` 都指向本检出目录，因此两种入口会加载同一份阈值。模型目录名中的 `gray140` 是既有模型名称，实际灯条阈值以 YAML 为准。保存后停止并重新启动检测节点即可生效，无需重新编译；启动日志应显示 `Traditional light extraction gray threshold: 85`。

11 月 18 日录像中约 12.257–12.320 秒的 4 个抽查失败帧，离线使用 120 后通过灯条配对与 PnP 有效性检查。降低阈值也会扩大轮廓、改变端点及测距，因此需要比较实时检测连续性、原始位置/角度与跟踪输出；此改动不能解决目标出画、侧背面或关联拒绝。

回到原阈值时，把同一项改为 140，再重启检测节点。完整命令行测试仍按原脚本自动保存数值话题；该数值录包不包含视频。

## 基线来源

params/experiment.yaml 的 single_armor_template 指向原命令行脚本目录，启动时读取 runtime_paths.json：

- Tracker 直接运行其 tracker_root 下已构建的程序，优先加载同目录 libarmor_tracker.so；默认 `motion_model: rotating` 使用九维状态 `[xc, v_xc, yc, v_yc, za, v_za, yaw, v_yaw, r]`，输出 `armors_num=4` 并估计车体中心、旋转角速度与双半径；切换为 `single_armor` 时退化为六维单板状态。
- 外参直接读取 tf_params 指定的文件。
- 瞄准算法复用 source_snapshot，TF 接收节点使用独立线程，瞄准回调使用单线程执行器。
- 瞄准与编码器转换读取 reviewed_configuration 配套文件；跟踪输出经过命令行相同的 target_watchdog。
- 启动脚本加载相同的 TF 修复 overlay，使用 Fast DDS、本机通信，默认 ROS_DOMAIN_ID=198，可通过环境变量指定其他 domain。
- 相机请求 240 FPS（实际帧率受硬件与曝光影响），串口 200 Hz，使用原 legacy 协议。

面板依赖上述已有目录，移动文件时需同步路径。两种启动方式共用的检测配置采用本分支灯条试验中的灰度阈值。

## YAML 调参

面板直接读写 params/experiment.yaml，启动时覆盖默认跟踪参数。默认运动模型为 `rotating`，Q 平移加速度方差 `0.1 / 0.05`，旋转角加速度方差 `10.0 / 5.0`，半径过程噪声 `80.0`，R 位置系数 `0`，位置方差下限 `0.000001 m²`，朝向角方差 `0.00005 rad²`。面板同时提供整车旋转与单板模型的 R/Q 调参项及运动模型切换下拉框。

- `tracker.temp_lost_match_distance_growth`：TEMP_LOST 关联门限扩展速率，默认 2.5 m/s，必须非负。
- `tracker.temp_lost_max_match_distance`：TEMP_LOST 最大关联距离，默认 0.60 m，必须不小于 `tracker.max_match_distance`。
  两项均在保存后重启 Tracker 生效。TEMP_LOST 门限为
  `min(temp_lost_max_match_distance, max_match_distance + temp_lost_match_distance_growth * (lost_duration_sec + dt))`；
  TRACKING 仍使用 0.15 m 基础门限。恢复匹配立即回到 TRACKING，持续不匹配达到 `lost_time_thres` 后进入 LOST。
- R/Q：保存 YAML 后停止并重新启动。原 Tracker 在构造滤波器时读取参数，面板不会把参数服务返回成功误报成滤波器已更新。
- 预测提前量与弹速：可“保存并应用提前量 / 弹速”，每次解算读取最新值。默认固定提前量 0 s、弹速 14.7 m/s、启用弹道补偿；另加弹丸飞行时间。
- 端口、波特率、相机帧率、发送频率和节点开关在下次启动生效。
- Q 位置/速度块为加速度方差乘以 [[dt^4/4, dt^3/2], [dt^3/2, dt^2]]。R 位置对角项为 max(abs(r_xyz_factor * 观测坐标), r_xyz_min)。

## 可视化

默认关闭 RViz 与 PlotJuggler，按需勾选并启动。启用 RViz 时才生成 /detector/result_img 调试图像。状态节点通过检测消息判断链路是否中断，不额外订阅完整结果图像。

RViz 提供结果图、反馈驱动的坐标系与 /experiment/aim_direction 解算方向。单装甲板位置与速度箭头来自相同基线；其 Target.yaw 固定为零，不能解释为测得的装甲板姿态。检测消息中的 PnP 姿态仍可单独查看。

PlotJuggler 加载 plotjuggler/experiment.xml。在 Start Streaming 提示中选 Yes，再在 ROS2 话题窗口点击 Start。角度 rad，速度 m/s，加速度 m/s²。

| 话题 | 含义 |
| --- | --- |
| /experiment/angles/target | 控制器目标角 |
| /experiment/angles/feedback | 控制器反馈角 |
| /experiment/angles/raw | 原始 PnP 视线角，未经滤波、预测和弹道补偿 |
| /experiment/angles/unpredicted | 滤波后、不加预测与弹道补偿的视线角 |
| /experiment/angles/solved | 局部坐标系中的解算角 |
| /experiment/angles/wire_target | 主机串口成功写出的角度，不代表 MCU 已执行 |
| /experiment/motion/velocity | 车体中心（整车旋转模式）或单板 vx/vy/vz |
| /experiment/motion/acceleration | 滤波速度按源时间差分的加速度 |
| /experiment/motion/speed_xy | 水平平移速度大小 |
| /experiment/motion/yaw_rate | 整车旋转角速度 `v_yaw`（单板模式固定为零） |
| /experiment/motion/yaw_acceleration | 整车旋转角加速度（单板模式固定为零） |

加速度含滤波估计噪声；切换目标、丢失目标或参考系变化后重新起算。

## 无硬件验证

~~~bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select auto_aim_bringup
./tools/run_experiment_test.sh --headless --show-args
~~~

PTY 与合成检测验证单装甲板输出、完整角度链路、提前量在线应用、数据中断和退出释放；不启动真实相机或云台。这些验证不代表实际硬件跟随延迟已测得。
