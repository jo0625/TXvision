# 上位机开火许可与串口发送控制（独立发射许可版）

本包提供独立发射许可节点，并与串口桥配合把许可传给下位机。
电控协议已升级为：

- `0xA5`（11 字节）：只发送瞄准角；
- `0xA6`（8 字节，带 CRC16）：独立发送发射许可 `allow=0/1`。

普通瞄准角不再被许可门控：未许可时仍发送 `0xA5`，同时 `0xA6` 的 allow 位为 0，
固件继续跟随云台但不会发射。固件在视觉模式下收到新鲜 `allow=1` 后自动发射，
许可撤销、超时、链路离线或反馈模式变化时自动停发。

## 控制链路

`/controller_command_preview/command` + `/serial_bridge/feedback`
→ `fire_permission_control` → `/fire_control/decision`
→ 受控 `serial_bridge`（每次发送 0xA5 时附带一帧 0xA6）→ 电控

串口桥的瞄准角来自 `/serial_bridge/aim_command`（实验入口重映射到
`/controller_command_preview/command`；桌面入口来自操作手 `send_control` 转发）。
许可节点检查命令/反馈的新鲜度、模式 6、角度对准与稳定时间。

## 启动

项目根目录构建：

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
colcon build --symlink-install --packages-select rm_serial_driver rm_fire_control auto_aim_bringup
source install/local_setup.bash
ros2 launch rm_fire_control fire_control.launch.py port:=/dev/ttyACM0 enabled:=true
```

- `fire_control.launch.py` 默认 `enabled=false`；日常通过 `enabled:=true/false` 选择。
- `calibration_verified` 仍需为 true（当前配置已按用户确认设为 true）。
- 实验入口 `experiment_test.launch.py` 默认已启动 `fire_permission_node`，并默认
  `require_fire_permission: true`；可通过 `fire_permission:=false` 仅关闭许可节点。
- 桌面入口 `launch/vision.launch.py` 默认也已启动许可节点，可通过
  `fire_permission:=false` 关闭节点。关闭节点后仍然发送瞄准角，但 `0xA6` 为 allow=0，
  视觉模式下固件不会自动发射。
- 一个串口只能由一个桥占用；使用新入口前先结束旧串口桥。

## 开火条件与停止行为

`enabled` 与 `calibration_verified` 均为 true，目标角有效、数据新鲜、电控 mode=6、
帧一致且误差在阈值内，保持 0.15 s 并至少 3 个不同时间戳的目标后，输出 allowed=true。
默认 yaw/pitch 容差各 1°，是初始设置，不是实测命中精度保证。

- 许可节点退出、仿真时钟暂停、反馈丢失或反馈模式不是 6 时，桥撤销许可；
- 桥仍继续发送瞄准角（只要角度命令新鲜）；没有角度命令时桥不发送 0xA5/0xA6，
  固件按 0xA6 200 ms 超时和视觉链路超时停发；
- 0xA6 为独立帧；`/serial_bridge/permission_active` 表示串口实际带出的许可状态；
- 已送出的字节无法撤回；停止发包不等于电控立刻停火，实际延迟包含上位机调度、
  在途数据和电控 200 ms 许可超时，需实测确认。

## 发射状态诊断

串口桥解析 0xC5 并以 JSON 发布到 `/serial_bridge/fire_diag`（schema=2）：

- `fire_permission` / `fire_permission_ok`：固件实际收到的许可状态；
- `flags`、`fail_reason`：保留旧禁发验证字段用于兼容，发射时 `fail_reason=4`
  表示“指令电流非零”，并非故障；
- 拨弹/摩擦轮指令与反馈电流、角度误差、链路在线等。

可观察：

```bash
ros2 topic echo /fire_control/decision
ros2 topic echo /serial_bridge/permission_active
ros2 topic echo /serial_bridge/fire_diag
```

## 当前瞄准器窗口说明（2026-12-23 已升级旋转靶连续跟瞄 + 独立相位门控）

`basic_aimer_node` 在 `anti_spin_fire_window_deg` 相位窗口外保持发布锁中心等待角（`valid=True`），
使云台持续稳定对准中心、摩擦轮维持预热，同时通过 `/aimer/fire_window_open` 将窗口开闭状态
实时送入 `fire_permission_node`：空档期提前完成对准稳定计时但强制输出 `allowed=false`（`0xA6 allow=0`），
靶板入窗瞬间零延迟切换 `allow=1` 点射，出窗或目标丢失瞬间主动下发 `0xA6 allow=0` 立即停火。

## 测试

- `test_protocol.py`：0xB5/0xC5 解析、0xA6 编码与 CRC 覆盖范围；
- `test_fire_transmit_gate.py`：许可决策时效、重放、时钟、拒绝和失效；
- `test_fire_serial_integration.py`：PTY 虚拟串口，验证 0xA5 瞄准角与 0xA6 许可帧
  独立发送、许可撤销/生产者退出后 allow=0；
- 这些测试不打开真实 `/dev/ttyACM0`，不替代实机发射和停火延迟验证。
