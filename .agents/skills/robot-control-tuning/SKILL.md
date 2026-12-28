---
name: robot-control-tuning
description: >-
  Evidence-driven control engineering workflow and theory-backed tuning playbook for
  multi-axis embedded robots (dual-yaw gimbal, MIT/velocity actuators, vision MPC,
  high-speed omni-chassis spin, supercap/RLS power limiting, shooter, and wireless RTT).
  Use when diagnosing oscillation, overshoot, tracking lag, spin drift, motor offline/fault
  lockouts, homing failures, power/buffer limits, bullet dispersion, or planning closed-loop
  parameter tuning and hardware validation.
---

# 机器人闭环控制排障与调参工程手册

本技能提炼自真实双板 STM32 哨兵机器人（大 Yaw DM-J4310 MIT + 小 Yaw GM6020 + Pitch EL05 + 视觉 MPC + 全向底盘超电/RLS + 摩擦轮拨弹 + 无线 RTT）的多轮实车调参经验，为后续调车提供**先诊断后修改、有控制理论依据、可量化验证**的标准流程。

> 深入理论公式与推导见 [control-theory-and-formulas.md](./references/control-theory-and-formulas.md)；  
> 实车波形指纹与 14 个典型排障案例见 [tuning-casebook-and-fingerprints.md](./references/tuning-casebook-and-fingerprints.md)。

---

## 1. 铁律与总流程（先证后改）

1. **先抓数据再下结论**：通过 `rm-wireless-rtt-studio`（前端或只读 MCP 工具 `get_vehicle_manifest` / `inspect_context_around_time` / `query_rtt_logs` / `summarize_fault_timeline`）或无侵入 RAM/RTT 采样拿到证据，禁止靠体感猜参数。
2. **先修结构，后调参数**：存在跨板往返延迟、全局斜率墙、死区阶跃/反刹、坐标或零点错位、总线拥堵或上游目标发散时，严禁直接调 PID。
3. **单变量对照 + 基线归档**：每次仅改 1 组耦合参数，改前记录基线指标（误差 P50/P90/Max、峰值输出、振荡主频、限幅占比、缓冲/故障计数），改后同工况复测对照。
4. **先审批、先单测、后烧录**：输出“现象与证据 → 根因与把握度 → 候选方案与风险 → 推荐方案”，获批后补独立主机单测并交叉编译通过，再核对 DAP 序列号、MCU UID 及“主干/测试”属性后烧录。

---

## 2. 5 层切片排障法（由底向上）

面对任何异常现象，按 L1 → L5 顺序证伪假设，不跳级猜控制律：

| 层级 | 核心排查问题 | 必看观测证据 |
| :--- | :--- | :--- |
| **L1 物理与总线** | 供电/接插件/终端电阻是否可靠？CAN1/2 带宽是否超 70% 红线？标准帧是否饿死扩展帧（如灵足 EL05）？无线 DAP/RTT 是否轮询过慢或被低优先级任务饿死？ | `tx_busy`、`can1_exp`、`CAN->ESR`、`board busy/err/exp`、`StudioTask` 帧间隔 |
| **L2 传感、零点与时序** | 电机零点与 IMU 水平是否对齐？`PMAX` 是否与驱动器 Flash 一致（`4π` vs `12.5`）？`last_fdb_time` 是否新鲜？跨任务时间戳是否有无符号下溢？ | `zero_rel`、`pos` vs `imu`、`age` 分布、多圈 `relative_angle` 漂移 |
| **L3 状态机与门控** | 卡在哪个初始化/安全门控？是否存在清错/解锁计时器被高频保活刷新的死锁？失能保活周期是否大于在线去抖窗口？ | `[init] waiting mask`、`phase`、`home`、`lf/trip/at/esr` 持久故障黑匣子 |
| **L4 上游指令与坐标** | **关键二分**：是执行器没跟上，还是上游目标自己在发散？协议帧长是否上下游一致？小陀螺高速下坐标旋转是否有链路延迟相偏？ | 同帧对比 `pc_yaw/pc_vel`、`ref`、`meas`；手动转云台看视觉世界坐标是否漂移 |
| **L5 控制律与耦合** | 是否有延迟负阻尼、带宽冲突、反作用力矩拍击、死区与软限位打架、全局斜率墙、改 `dt` 未折算 PID 或离散量化放大？ | 分项拆解 `P / I / D / FF / tor / output` 与 FFT 主频、死区状态 `hold` |

---

## 3. 通用参数整定顺序（6 步标准闭环）

1. **基线体检**：核对传感器方向、零点、物理上下硬限位（软限位向内留 `1.5°~2°`）、`PMAX` 与 CAN 健康；前馈全置 `0`。
2. **整定内环（驱动器/速度/电流环）**：先确保空载与满载均无高频啸叫，再提带宽，使内环带宽显著高于外环。
3. **整定外环（位置/姿态环）**：在无超调/低超调边界内提刚度；若存在大角度步进与减速限幅冲突，使用平方根制动包络 $v_{\max}=\sqrt{2 a_{\text{brake}}|e|}$ 而非盲目压低 $K_p$。
4. **阶梯开速度前馈（`KV`）**：按 `0 → 0.5 → 0.75 → 1.0` 递增；保持**位置线性外推（100% 真实速度 + 外推时间钳位）与 `KV` 解耦**。
5. **谨慎开加速度/惯性前馈（`KA` / 超前时间 `K_lead`）**：基于物理惯量/实测延迟估初值，必加一阶低通与输出硬限幅；发现高频噪放或切板双锤冲击时立即置 `0` 做对照。
6. **最小对比实验**：依次验证 ① 静态保持（零漂/死区边界）→ ② 大角度阶跃（上升/超调/收尾）→ ③ 动态追踪与满速小陀螺（P50/P90、走直线偏移、功率与缓冲）→ ④ 断流/断电/撞限位异常注入。

---

## 4. 分系统调参速查手册（理论约束落地）

### 4.1 串联双 Yaw（重底座 DM4310 MIT + 轻末端 GM6020）
- **频域分离**：小 Yaw 负责高频精瞄（`> 2 Hz`），大 Yaw 负责低频跟中（`< 0.8 Hz`），两轴穿越频率拉开 `3~4` 倍；大 Yaw 追随误差与速度前馈分别加一阶低通滤除共振频段。
- **MIT 双态架构（防啸叫 + 防多圈退绕 + 防延迟负阻尼）**：
  - 驱动器 `kp` 永远恒为 **`0`**；驱动器内部 10 kHz `kd` 落在安静甜点区（DM4310：`0.8 ~ 1.5`，避开 `≥ 3.0` 的 33 Hz 齿隙啸叫区）。
  - **死区外 / 小陀螺 / 回零（速度态）**：主控 `set.tor = K_ff * v_des + Ki * ∫(v_des - v_fdb)dt`，**严禁对 10 ms 延迟 `fdb.vel` 加 `Kp_v`**；进死区与失能瞬间立刻清零积分。
  - **死区内（锁位态）**：停稳后锁存单圈相对角，主控按 `WrapAngle` 计算恢复力矩输出到 `set.tor`（斜坡起 `HOLD_KP` 防咔哒）；按 $K_{d,\text{eff}} = K_d - K_p T_{\text{delay}} > 0$ 整定，实测 `T_delay ≈ 12~15 ms` 下 `HOLD_KP = 30, HOLD_KD = 1.5` 明显优于 `KP = 65, KD = 1.1`。
- **死区与限位拓扑约束**：
  - 唤醒 / 退出 / 追随基准错开防阶跃（如 `12° / 9° / 8.5°`），避免大惯量被阶跃拍响；
  - 必须满足：`small_yaw_limit - joint_margin > big_yaw_wake_deadband + rebound_margin`，否则小 Yaw 提前刹停禁火且叫不醒大 Yaw；
  - **底盘反向补偿 `-wz_chassis` 必须旁路慢追随斜坡**，且 `BIG_YAW_SPEED_MAX` 至少比满速小陀螺目标留出 `≥ 6 rad/s` 纠偏余量。

### 4.2 Pitch 轴（高刚度 MIT 关节，如 EL05）
- **零点与硬限位成对重标**：零点变化后必须手拨/低速实测上下硬限位，双链路（编码器 + IMU）均向内留 `1.5°~2°` 缓冲；同时确保水平时 `zero_rel ≈ 0`，防止 `cos(pitch)` 雅可比校验误判 IMU 无效。
- **状态机防死锁与黑匣子**：`LOCKED` 计时变量必须独立于周期性保停帧刷新变量；允许限频清错（如 1 s 间隔最多 3 次），超过上限维持安全永锁；永久锁存 `trip / last_fault / pos_mrad / CAN->ESR` 防止自动恢复后冲掉现场证据。
- **CAN1 减负**：若已有 500 Hz 问答式 Type-1/2 反馈，关闭冗余 Type-24 主动上报，降低扩展帧被标准帧饿死概率。

### 4.3 高速全向底盘、小陀螺与功率/超电
- **高速小陀螺走直线**：按 $\theta_{\text{comp}} = \text{Wrap}(\theta_{SB} - \omega_z \cdot T_{\text{lead}})$ 做相位超前（初值 `T_lead = 0.030 s`；逆时针转往左偏则加大 `T_lead`，往右偏则减小），并在小陀螺模式下**旁路旋转车体系低频平移外环**，直通 500 Hz 轮速内环，避免每百毫秒过零清积分把直线拖弯。
- **吃满功率且零扣血**：
  - 先区分“需求侧速度/斜坡上限不够”还是“供给侧功率限幅太紧”；
  - 无论超电是否在线，均强制执行裁判缓冲防扣血护栏（如 `buffer ≤ 20 J` 硬钳位 `≤ 0.85 × ref_limit`，`20~40 J` 线性收紧）；
  - 在线 RLS 自学习 `k1/k2` 必须仅在**新实测功率帧到来**且通过稳态门控（功率够高、步变小、非再生负功、参数物理夹紧）时更新；
  - 核对转矩常数是否已含减速比（如 M3508 `0.30 N·m/A` 已含 19.2:1，严禁重复乘）。

### 4.4 发射机构与摩擦轮/拨弹盘
- **周期与 PID 强绑定**：严禁为省总线把发射从 `1 ms (1000 Hz)` 降到 `10 ms` 却不重调 PID；过弹抗跌速优先保证高频内环（`1~2 ms`），CAN1 压力优先通过 FIFO + 邮箱软超时回收与关闭冗余上报解决。
- **压散布关键项**：提高摩擦轮就绪门限（接近目标转速 95%）、保证足够积分限幅使左右轮稳态转速一致（防侧旋）、避免整数 RPM 反馈叠加高 `KD`。
- **防误判卡弹**：采用**双判据（过流且编码器在确认窗口内无有效位移）+ 起步宽限期**，避免高负载正常推进时误触发退弹。

### 4.5 无线 RTT 与离线回归验证
- **防断流与防黑屏**：OpenOCD 显式设 `rtt_polling_interval = 10`；MCU `StudioTask` 优先级至少与普通外设任务同级（`osPriorityNormal`，仍低于高/实时控制任务）防止饿死；将 `200 ms` 扫频施力安全看门狗与 `1500 ms` 只读遥测保活解耦；前端波形兼容稀疏离散点。
- **主机侧离线必测边界**：`NaN/Inf` 拦截、上下限钳位、断流/断 24V 清积分与斜坡复位、跨 `±π / ±4π` 连续性、静摩擦堵转破冰与变惯量（空载/满载）闭环仿真。

---

## 5. 完成标准（Definition of Done）

1. 根因有 RTT/MCP 轨迹、寄存器/RAM 读数或代码位置的直接证据支撑；
2. 改动最小化、不留未授权的临时切换开关或主干测试后门；
3. 新增/相关主机单测在 `-Wall -Wextra -Werror` 下全部通过，且目标平台固件 0 error 编译通过；
4. 向用户汇报：做了什么、关键前后量化对比、已验证项、未验证的实车边界及下一步实测动作。
