# MV-CS016-10UC 内参重标定与同帧 PnP 回放

本项目已有标定板为 **9×6 内角点、单格 24 mm**（10×7 格）；来源为
`tools/handeye_calibration/README.md` 和历史 `sample.json`。
内参按 1440×1080 原始图像解算，使用 OpenCV SB 高精度亚像素角点，
自由估计 fx、fy、cx、cy 及 k1、k2、p1、p2、k3，没有固定宽高焦距比、
焦距初值或主点。SB 角点直接使用其亚像素结果。

实际相机配置入口为 `hik_camera/config/camera_params.yaml` 中的
`camera_info_url`，当前指向 `hik_camera/config/hikrobot_mv_cs016_10uc.yaml`，
而不是 `ros_ws/test_data/camera_info/camera_info.yaml`（后者属于另一台 4096×2304 相机）。
原内参在相邻 `hikrobot_mv_cs016_10uc.yaml.bak` 和 `camera_info.yaml.bak` 中，
再次执行不会覆盖已有备份。安装目录通过符号链接读取源配置。

从工作区根目录执行（每次使用新的输出目录）：

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -u \
  rm_auto_aim/tools/recalibrate_camera_intrinsics.py calibrate \
  --images 'outputs/rapid_handeye_recording_20261110_221012_853828/analysis/frames/*/image.png' \
  --output outputs/camera_intrinsics_next/calibration \
  --principal-tolerance-px 70 --deploy
```

`--principal-tolerance-px 70` 来自本次用户明确确认，表示主点相对 (720,540)
的每轴最大偏移。写入还要求 RMS <0.30 px、|fx−fy| <5 px，且 fx、fy 各自在
[1850,2100] px。失败只保留候选和报告，不写部署内参。
去掉 `--deploy` 可只解算。输入尺寸错误会明确报错；检测不到棋盘的图片会记入报告并排除。
单图误差超过 max(0.30 px, 中位数+3×1.4826×MAD) 时剔除并重新自由解算，
所有迭代和误差均保留，不按目标距离筛选图片。

输出含 `calibration_report.json`、逐图 `per_view.csv`、原图与角点索引
`corners.npz`、覆盖图 `coverage.jpg` 和 `camera_info.candidate.yaml`。
ROS YAML 使用 plumb_bob 五参数、单位阵 R；P 由 getOptimalNewCameraMatrix(alpha=0)
生成。原图 PnP 始终使用原始 K、D，P 不代替 K。相机图像不缩放或裁剪。

回放使用两个独立的生产类型锁存状态，同一帧仅运行一次 YOLO，并共享候选框。
灯条提取灰度阈值为 95，small/large 几何模型及其他生产参数直接复用现有代码。
失败帧计入分母，报告另列前后共同有效帧统计；标准差 ddof=0。
距离定义为相机光心到装甲板的 `norm(tvec)`，单位 mm。

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -u \
  rm_auto_aim/tools/recalibrate_camera_intrinsics.py replay \
  --videos \
    rm_auto_aim/test_results/raw_color_3000us_20261120_144526/raw_color_3000us_200frames_lossless.avi \
    rm_auto_aim/test_results/raw_color_red_3000us_20261120_222935/raw_color_red_3000us_200frames_lossless.avi \
  --ranges-mm 2100 3100 \
  --before rm_auto_aim/hik_camera/config/hikrobot_mv_cs016_10uc.yaml.bak \
  --after rm_auto_aim/hik_camera/config/hikrobot_mv_cs016_10uc.yaml \
  --output outputs/camera_intrinsics_next/replay
```

本次历史图像全部检测通过，没有开启相机或修改曝光；运行配置仍为 3000 μs。
历史图像的棋盘法线倾角约 2.1°–15.8°，未覆盖建议新采集的 30°–45° 大倾角。
2026-11-21 的解算和回放保存在工作区 `outputs/camera_intrinsics_20261121/`。
棋盘质量门限通过不等于多距离测距误差全部消失；本次回放仍有残差，详见该目录报告。

测试：

```bash
source /opt/ros/humble/setup.bash
cd rm_auto_aim
colcon build --symlink-install --packages-select hik_camera
colcon test --packages-select hik_camera
colcon test-result --test-result-base build/hik_camera --verbose
```
