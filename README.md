# RobStride RS03/RS04 协议与参数工具 v2.0

这是一个独立于 ROS2 的 Qt5/C++ 上位机工具，直接使用创芯/ZLG `USBCAN2` 驱动库。v2.0 在原 RS03 工具基础上增加 RS04 型号适配，并增加机器人 YAML 选择功能。

程序不通过 CAN 回包猜测 RS03 或 RS04。关节电机型号、CAN 盒序列号和 CAN0/CAN1/CAN2 物理映射均以所选机器人 YAML 的实际数组为准。YAML 中的注释不会参与判定。

## 1. 支持的机器人配置

项目内置与 `HexRobot_ros2-main(8)` 完全一致的两个文件：

```text
config/robots/SJ_H_D_020_S.yaml
config/robots/SJ_H_J_020_S.yaml
```

也可以点击“选择 YAML”直接选择 `HexRobot_ros2/src/robot_main/config/robots` 下的同类机器人配置。

程序读取以下字段：

```text
robot_main.robot_id
robot_motor.motor_model
robot_can.logical_device_ind
robot_can.logical_can_ind
robot_can.device_serial_numbers
```

`robot_motor.motor_model` 必须具有 24 个槽位。程序按机器人项目的实际顺序读取每个 branch 的前三个关节电机，第四个槽位为轮电机或 NONE，不进入本工具的 1 至 18 号 RobStride 关节电机表。

### SJ_H_D_020_S 实际数组

实际 `motor_model` 为：

```text
[RS03, RS04, RS04, AK80,
 RS03, RS04, RS04, NONE,
 RS03, RS04, RS04, AK80,
 RS03, RS04, RS04, NONE,
 RS03, RS04, RS04, AK80,
 RS03, RS04, RS04, NONE]
```

因此上位机按以下型号使用：

```text
RS03: 1, 4, 7, 10, 13, 16
RS04: 2, 3, 5, 6, 8, 9, 11, 12, 14, 15, 17, 18
```

CAN 配置取 YAML 实际值：

```text
CAN0 -> device slot 0, physical CAN 1, IDs 1-6
CAN1 -> device slot 0, physical CAN 0, IDs 7-12
CAN2 -> device slot 1, physical CAN 0, IDs 13-18

slot 0 serial: 31F1000638D
slot 1 serial: 31F10006403
```

### SJ_H_J_020_S 实际数组

实际 `motor_model` 中 18 个关节位均为 RS03，因此：

```text
RS03: 1-18
RS04: 无
```

CAN 配置取 YAML 实际值：

```text
CAN0 -> device slot 0, physical CAN 1, IDs 1-6
CAN1 -> device slot 0, physical CAN 0, IDs 7-12
CAN2 -> device slot 1, physical CAN 0, IDs 13-18

slot 0 serial: 31F100062AA
slot 1 serial: 31F10005B51
```

## 2. 主界面机器人选择

主界面顶部增加“机器人型号”下拉框。默认内置两个机器人配置。切换后必须点击“加载/应用”。

加载成功后，上位机会同时更新：

- 机器人 ID
- 18 个关节电机的 RS03/RS04 型号
- 两个 CAN 盒序列号
- CAN0/CAN1/CAN2 的 device slot 和物理通道
- 主表格中的型号和逻辑通道
- 参数窗口所采用的型号参数定义

CAN 已打开时禁止切换机器人。切换配置会清空旧扫描状态并关闭已打开的型号相关参数窗口，避免将上一台机器人的型号配置继续用于另一台机器人。

## 3. RS03 与 RS04 的适配方式

私有协议和 MIT 协议的基础帧结构在两种型号之间保持兼容，因此扫描、停止、协议切换、机械置零、0x70xx 单参数访问继续共用原协议实现。

型号差异由 `MotorModel` 和型号参数表处理。目前项目中定义：

| 项目 | RS03 | RS04 |
|---|---:|---:|
| MIT 位置范围 | -12.57 至 12.57 rad | -12.57 至 12.57 rad |
| MIT 速度范围 | -20 至 20 rad/s | -15 至 15 rad/s |
| MIT 力矩范围 | -60 至 60 N·m | -120 至 120 N·m |
| Kp 范围 | 0 至 5000 | 0 至 5000 |
| Kd 范围 | 0 至 100 | 0 至 100 |
| 速度/位置电流限制公开上限 | 43 A | 90 A |
| 内部 `protocol_1` 索引记录 | 0x2025 | 0x2027 |

本工具当前不发送 MIT 动态运动控制指令，因此 MIT 速度和力矩量程主要作为型号协议规格保留在 `MotorModel.cpp` 中，避免以后扩展控制功能时再次硬编码 RS03 数值。

## 4. 型号专用 0x70xx 参数表

点击每行“参数表”后，窗口根据该 ID 在机器人 YAML 中的实际型号选择参数定义。

主要差异包括：

| 参数 | RS03 | RS04 |
|---|---|---|
| 0x7006 `iq_ref` | -43 至 43 A | -90 至 90 A |
| 0x700B `limit_torque` | 0 至 60 N·m | 0 至 120 N·m |
| 0x7010 `cur_kp` 参考默认值 | 0.17 | 0.05 |
| 0x7011 `cur_ki` 参考默认值 | 0.012 | 0.05 |
| 0x7014 `cur_filt_gain` 参考默认值 | 0.1 | 0.06 |
| 0x7018 `limit_cur` | 0 至 43 A | 0 至 90 A |
| 0x701E `loc_kp` 参考默认值 | 60 | 80 |
| 0x7022 `acc_rad` 参考默认值 | 20 | 10 |
| 0x7026/0x7028/0x7029 | 按 RS03 手册仅写处理 | RS04 手册为读/写 |

程序只开放手册明确给出的公开 `0x7005` 至 `0x702E` 单参数接口。不会把 `0x2000/0x3000` 内部参数表直接套用到公开单参数读写指令。

## 5. 当前协议识别

RS03/RS04 型号来自 YAML。当前通信协议仍通过在线探测识别：

1. 向目标 ID 发送私有协议停止帧并等待标准私有反馈。
2. 如果没有响应，再发送 MIT 停止帧并等待 MIT 状态反馈。
3. 收到哪种标准回包，就记录该电机当前活动协议。

因此界面中的“型号”和“当前活动协议”是两个独立字段。

## 6. 单电机机械置零

每个电机行保留“设当前零位”按钮。操作前必须打开 CAN，并勾选安全确认。

私有协议使用通信类型 4 停止和通信类型 6 设置机械零位。

MIT 协议沿用机器人项目中已经使用的特殊帧顺序：先失能，再切到 MIT 运控模式，再次失能，发送机械置零，之后切回伺服位置模式并最终保持失能。置零后程序尝试读取 `0x7019 mechPos` 作为辅助验证信息。

机械置零与 `0x7029 zero_sta` 不同。机械置零会修改机械零位，`zero_sta` 只影响上电后的角度显示范围。

## 7. 参数读写和保存

参数操作前会重新探测该电机当前活动协议。

私有协议使用：

```text
通信类型 17  读取
通信类型 18  写入
通信类型 22  保存
```

MIT 协议使用：

```text
指令 14  读取
指令 15  写入
指令 12  保存
```

可读参数写入后会回读并比较有效原始字节。仅写参数不能通过读指令验证，保存后仍建议重新上电确认。

## 8. 批量环路增益

“批量设置环路增益”支持混装 RS03/RS04。每台电机建立参数事务后，会再次根据该 ID 的 YAML 型号取得对应参数定义，然后读原值、写入、回读验证，并在需要时保存。

涉及参数：

```text
0x7010 cur_kp
0x701E loc_kp
0x701F spd_kp
0x7020 spd_ki
```

若中途失败，程序会尝试恢复该电机的原值，不影响后续电机继续执行。

## 9. 通信配置文件

`config/can_config.json` 继续负责工具自身通信参数，例如：

```text
bitrate
host_id
scan 超时和重试
parameter_transaction 超时和重试
```

JSON 中原有的 CAN 盒和逻辑通道字段保留用于兼容旧版本，但 v2.0 在加载机器人后会使用机器人 YAML 中的 `device_serial_numbers`、`logical_device_ind` 和 `logical_can_ind` 覆盖实际硬件映射。

## 10. 编译运行

Ubuntu 安装依赖：

```bash
sudo apt update
sudo apt install -y build-essential cmake qtbase5-dev
```

编译：

```bash
cd RS03_RS04_protocol_tool_complete
rm -rf build
./build.sh
```

运行：

```bash
sudo ./build/rs03_protocol_tool
```

也可以通过命令行显式指定通信 JSON 和机器人 YAML：

```bash
sudo ./build/rs03_protocol_tool \
  ./config/can_config.json \
  ./config/robots/SJ_H_D_020_S.yaml
```

默认机器人配置为 `SJ_H_J_020_S.yaml`。

## 11. 目录结构

```text
RS03_RS04_protocol_tool_complete/
├── CMakeLists.txt
├── build.sh
├── config/
│   ├── can_config.json
│   └── robots/
│       ├── SJ_H_D_020_S.yaml
│       └── SJ_H_J_020_S.yaml
├── docs/
│   ├── RS03使用说明书...
│   └── RS04使用说明书260713.pdf
├── include/
├── lib/x86_64/libcontrolcan.so
└── src/
    ├── MotorModel.h/.cpp
    ├── RobotConfig.h/.cpp
    ├── CanConfig.h/.cpp
    ├── CanWorker.h/.cpp
    ├── MainWindow.h/.cpp
    ├── ParameterWindow.h/.cpp
    ├── BatchGainWindow.h/.cpp
    ├── RS03Protocol.h/.cpp
    ├── RS03Parameter.h/.cpp
    └── main.cpp
```

`RS03Protocol` 和 `RS03Parameter` 的文件名为了兼容原项目没有整体重命名，但 v2.0 已在内部按 `MotorModel::RS03` 和 `MotorModel::RS04` 分流。

## 12. 安全要求

不要同时运行机器人主程序、官方 MotorStudio 或其他占用同一 CAN 盒的程序。参数操作前会发送停止命令。协议切换只有完全断开电机主电源并重新上电后才生效。写入增益、限值、零位及保护参数前必须确认机构已可靠支撑，并明确参数对当前型号的含义和范围。
