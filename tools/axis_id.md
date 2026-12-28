# 双轴离线辨识

从固件根目录执行。候选参数在视觉上板配置内生效。采集只读取已有闭环，未加入自动扫频、自动整定或烧录。首次验证应隔离发射机构，保持底盘静止，避免大 Yaw 运动和碰限位影响单轴模型。先检查实际反馈方向、零点和量程。

## 主机回归

macOS 需要 Clang、zsh 和带 NumPy 的 Python。测试在临时路径构建。

```sh
PYTHON=/opt/anaconda3/bin/python zsh tests/control/run_axis_id.zsh
```

## 临时采集构建

需要 ARM GCC、Ninja 和项目原有的 `tools/rm-wireless-rtt-studio/mcu_sdk`。单独使用临时构建路径，避免 CMake 缓存把诊断开关带到正式版本。

```sh
cmake --preset Gimbal-Vision-Debug -B /private/tmp/gimbal27-id -DGIMBAL_ID_RTT=ON
cmake --build /private/tmp/gimbal27-id
```

正常构建默认关闭 `GIMBAL_ID_RTT`。临时构建使用上行通道 2 的 `axis_id_csv`，通道 1 的 Studio 和通道 0 日志保持原样。采集完成后移除 CMake 临时选项、三个固件文件内的 GIMBAL_ID_RTT 分支及相应采集测试。保留拟合脚本和历史数据分析能力。

## 保存日志

按原始文本保存 RTT 通道 2，不加时间前缀、表头或终端转义。目标间隔 4 ms，实际以记录为准。每条一行，整数逗号分隔。

```text
ID1,seq,ms,imu,epoch,yaw_rx,pitch_rx,pitch_tx,yaw_ok,pitch_ok,cmd,current,torque,velocity,yr,yjoint,yref,pr,pref,pitch,gravity
```

- seq 为采样序号。ms 是采集时间，imu 是姿态采样时间，epoch 是姿态重置计数。yaw_rx、pitch_rx 和 pitch_tx 为两轴反馈接收和 Pitch 最近一次成功入队时间。时间为上板毫秒，支持 32 位回绕。
- yaw_ok 和 pitch_ok 按轴标记有效跟踪，包含姿态、发送、限位和反馈状态。cmd 是小 Yaw 实际发送槽位，current 是有符号电流反馈原码。torque、velocity 为 EL05 类型 2 帧的无符号反馈原码。速度按当前驱动的 ±50 rad/s 解码。
- yr、yjoint、yref 是世界 Yaw 速度、关节速度和世界参考速度。pr、pref 是 IMU Pitch 速度和参考速度。角速度单位 µrad/s，pitch 为 µrad，gravity 为 cos(Pitch)cos(Roll) 乘一百万。
- 选择两个独立的连续跟踪片段，分别用作训练和验证。每段至少 200 行，需包含足够的双向速度、加减速和不同频率。单一正弦可能混淆惯量与重力。每轴可分开采集。遇到断行、缺序、时间倒退、IMU 重置或超过 10 ms 的缺口，分段保存并重新验证，勿补零或改序号。

## 分析

先依据当前驱动固件确认 GM6020 每个反馈计数对应的安培数和 EL05 满量程力矩。以下变量必须来自已核对的反馈比例。GM6020 指令量程不能作为反馈比例的唯一依据。

```sh
python3 tools/fit_world_yaw.py train.csv valid.csv --axis both \
  --yaw-amp-per-count "${YAW_A_PER_COUNT:?}" --pitch-full-scale-nm "${PITCH_NM:?}"
```

单独使用 `--axis yaw` 或 `--axis pitch` 只需对应的换算参数。旧电压日志继续用 `--voltage-limit`，不能与上述选项混用。

GM6020 按 0.741 N·m/A 换算反馈力矩。EL05 以抬头为正，IMU 速度反号。两轴均拟合惯量、黏性摩擦和库仑摩擦，Pitch 同时拟合重力的余弦、正弦系数。模型用 CAN 接收时间对齐 IMU，未补偿驱动内部滤波延迟。

rate_lag_ms 为参考速度与 IMU 实测速度的等效跟踪时差，正值表示滞后。搜索范围 ±150 ms，步长 1 ms，命中边界返回 null。采样周期、传感器滤波和波形周期性会影响精度。该值不能直接当作通信时延。验证力矩相对均方根误差超过 20% 时拒绝结果。calibrated 始终为 false，辨识的惯量不可直接写成 Yaw 电流前馈系数。
