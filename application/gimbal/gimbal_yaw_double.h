#ifndef GIMBAL_YAW_DOUBLE_H
#define GIMBAL_YAW_DOUBLE_H

#include <stdbool.h>
#include <stdint.h>

/* 下板大 Yaw 使用 DM-J4310-2EC 驱动器原生速度模式。 */
#ifndef GIMBAL_YAW_DOUBLE_ENABLE
#define GIMBAL_YAW_DOUBLE_ENABLE 0
#endif
/* 大 Yaw 控制模式开关：1=DM-J4310 MIT 双态控制（死区位置锁死+死区外纯 Kd 速度阻尼），
 * 0=原驱动器速度模式。切为 1 前必须在达妙上位机将 ID=5 的 CTRL_MODE(0x0A) 设为 1 并保存。 */
#ifndef BIG_YAW_USE_MIT
#define BIG_YAW_USE_MIT 1
#endif
#ifndef BIG_YAW_OUTPUT_ENABLE
#define BIG_YAW_OUTPUT_ENABLE 1
#endif

#define BIG_YAW_CONTROL_PERIOD_MS 2U
#define BIG_YAW_CONTROL_MAX_GAP_MS 20U
/* DM4310 约 10 ms 回一次反馈，而通用在线判定门限也是 10 ms（MOTOR_STABLE_RUNNING_TIME），
 * 1 ms 抖动就会误判离线一拍，进而让上板清零小陀螺。离线必须持续超过该时间才算真离线。 */
#define BIG_YAW_ONLINE_DEBOUNCE_MS 50U

/* pitch 上电回水平：IMU 俯仰角与俯仰角速度持续在容差内 SETTLE_MS 才算回到 FLU 水平。 */
#ifndef DOUBLE_YAW_PITCH_HOME_TOLERANCE_RAD
#define DOUBLE_YAW_PITCH_HOME_TOLERANCE_RAD 0.02f
#endif
#ifndef DOUBLE_YAW_PITCH_HOME_STOP_RATE_RAD_S
#define DOUBLE_YAW_PITCH_HOME_STOP_RATE_RAD_S 0.05f
#endif
#ifndef DOUBLE_YAW_PITCH_HOME_SETTLE_MS
#define DOUBLE_YAW_PITCH_HOME_SETTLE_MS 150U
#endif

#define BIG_YAW_ID 5U
#define BIG_YAW_CAN 2U
#define BIG_YAW_FEEDBACK_ID 0x000U
#define BIG_YAW_REDUCTION_RATIO 10.0f
#define BIG_YAW_DRIVER_VMAX_RAD_S 30.0f
#define BIG_YAW_DIRECTION 1
/* 2026-12-21 live RTT zero calibration: old 0.114252 + 1.559 rad (rel=-1743mrad, enc=+184mrad) */
#define BIG_YAW_MECHANICAL_ZERO_XOUT_RAD (1.6732520905f)

/* 上板直控 CAN2 大 Yaw（DM-J4310 速度模式）：
 * - 追随模式直接以小 Yaw 编码器角为误差，经单处连续软死区后做比例控制；
 * - 去掉 10ms 离散伪微分(-Kd*v)与死区反向急刹，靠驱动器内部速度环提供阻尼；
 * - 对前馈做一阶低通、对最终速度指令做加速度限幅，适配大 Yaw 载弹大惯量。 */
#define BIG_YAW_ANGLE_KP 3.5f
/* 追随模式平方根制动包络减速度（rad/s^2）：大误差时提前按制动包络柔和减速收尾，
 * 配合减速斜坡上限，兼顾跟手速度与不拍出大惯量机械回弹晃荡。 */
#define BIG_YAW_FOLLOW_BRAKE_ACCEL_RAD_S2 12.0f
#define BIG_YAW_SPEED_MAX_RAD_S 20.0f
/* 速度前馈增益（0.45：手动模式更跟手；自瞄反小陀螺模式下由 vision_mode 强制归零）。 */
#define BIG_YAW_RATE_FF_KV 0.45f
/* 手动/视觉前馈限幅，与大 Yaw 输出上限 BIG_YAW_SPEED_MAX_RAD_S 解耦。 */
#define BIG_YAW_RATE_FF_MAX_RAD_S 12.0f
/* 小陀螺底盘反向补偿上限（rad/s），放宽至 14.5 以匹配拉高后的小陀螺目标。 */
#define BIG_YAW_SPIN_RATE_FF_MAX_RAD_S 14.5f
#define BIG_YAW_FF_WAKE_RATE_RAD_S 0.15f
/* 连续软死区（12.0°）：|e|<=d 时有效误差严格为 0，超过 d 后唤醒追随，
 * 覆盖小 Yaw 静止微偏与高频小幅摆动，防止自转与边界炸抖。 */
#define BIG_YAW_SOFT_DEADBAND_RAD 0.20943951f
/* 追随停跟锁死门限（9.0°）与追随基准（8.5°）错开 0.5°：消除唤醒瞬间阶跃冲击，
 * 同时配合 220ms/3° 刹停回弹去抖与角度误差低通抑制边缘自激震荡。 */
#define BIG_YAW_FOLLOW_EXIT_DEADBAND_RAD 0.15707963f
#define BIG_YAW_FOLLOW_REF_DEADBAND_RAD 0.14835299f
#define BIG_YAW_FOLLOW_REBOUND_GUARD_S 0.22f
#define BIG_YAW_FOLLOW_REBOUND_MARGIN_RAD 0.05235988f
/* 短程二次缓坡过渡宽度（0=关闭）：实测 10° 连续软死区叠加二次缓坡会使 10°~16° 落入 DM4310 0.2~0.3 rad/s
 * 粘滑摩擦区造成收尾顿挫；关闭缓坡并配合 9 rad/s^2 制动包络兼顾干脆收尾与大误差不超调。 */
#define BIG_YAW_FOLLOW_SOFT_ZONE_RAD 0.0f
/* 大 Yaw 起步加速限幅（rad/s^2）：兼顾跟手起步与平顺过静摩擦区。 */
#define BIG_YAW_ACCEL_MAX_RAD_S2 24.0f
/* 大 Yaw 减速/反向刹车限幅（rad/s^2）。 */
#define BIG_YAW_DECEL_MAX_RAD_S2 26.0f
/* 手动/视觉速度前馈一阶低通时间常数（s），截止频率约 1 Hz，滤除共振频段与高频反转脉冲。 */
#define BIG_YAW_FF_LPF_TAU_S 0.15f
/* 追随模式小 Yaw 编码器角误差一阶低通时间常数（s），滤除高频微振进入大 Yaw 比例项。 */
#define BIG_YAW_ANGLE_ERR_LPF_TAU_S 0.04f
/* 自瞄反小陀螺专用抗甩动档位（vision_mode == true）：
 * - 宽死区（24° 唤醒 / 14° 退出 / 12° 基准）让小 Yaw 独自吃掉敌方小陀螺高频切板；
 * - 0.20 s（~0.8 Hz）重低通只跟敌方平均方位，滤平 2~4 Hz 切板；
 * - 6/8 rad/s^2 低加速度柔和托底（惯性冲击降至手动的 1/4）；
 * - 视觉速度前馈在自瞄态强制为 0；我方底盘小陀螺反向补偿仍走独立直通通道不受限。 */
#define BIG_YAW_VISION_SOFT_DEADBAND_RAD 0.41887902f        /* 24.0° */
#define BIG_YAW_VISION_FOLLOW_EXIT_DEADBAND_RAD 0.24434610f /* 14.0° */
#define BIG_YAW_VISION_FOLLOW_REF_DEADBAND_RAD 0.20943951f  /* 12.0° */
#define BIG_YAW_VISION_ANGLE_ERR_LPF_TAU_S 0.20f
#define BIG_YAW_VISION_ANGLE_KP 1.6f
#define BIG_YAW_VISION_FOLLOW_BRAKE_ACCEL_RAD_S2 8.0f
#define BIG_YAW_VISION_ACCEL_MAX_RAD_S2 6.0f
#define BIG_YAW_VISION_DECEL_MAX_RAD_S2 8.0f
/* 底盘实测 IMU 角加速度超前补偿（方案 2）：v_comp = -wz_imu - K_lead * alpha_imu_lpf，
 * 配合下板 2ms(500Hz) 上报，兼顾主动小陀螺变速与被动受撞击角加速度补偿。 */
#define BIG_YAW_CHASSIS_ACCEL_LEAD_S 0.04f
#define BIG_YAW_CHASSIS_ACCEL_LPF_TAU_S 0.02f
#define BIG_YAW_CHASSIS_ACCEL_MAX_RAD_S2 35.0f
#define BIG_YAW_MOTOR_SIGN (CHASSIS_GIMBAL_YAW_SIGN * BIG_YAW_DIRECTION)
_Static_assert(BIG_YAW_SOFT_DEADBAND_RAD >= 0.0f, "soft deadband must be non-negative");
_Static_assert(BIG_YAW_FOLLOW_EXIT_DEADBAND_RAD >= 0.0f &&
               BIG_YAW_FOLLOW_EXIT_DEADBAND_RAD <= BIG_YAW_SOFT_DEADBAND_RAD,
               "follow exit deadband must be within [0, soft deadband]");
_Static_assert(BIG_YAW_FOLLOW_REF_DEADBAND_RAD >= 0.0f &&
               BIG_YAW_FOLLOW_REF_DEADBAND_RAD <= BIG_YAW_FOLLOW_EXIT_DEADBAND_RAD,
               "follow ref deadband must be within [0, exit deadband]");
_Static_assert(BIG_YAW_FOLLOW_REBOUND_GUARD_S >= 0.0f &&
               BIG_YAW_FOLLOW_REBOUND_MARGIN_RAD >= 0.0f,
               "rebound guard params must be non-negative");
_Static_assert(BIG_YAW_FOLLOW_BRAKE_ACCEL_RAD_S2 >= 0.0f, "follow brake accel must be non-negative");
_Static_assert(BIG_YAW_ACCEL_MAX_RAD_S2 > 0.0f, "accel limit must be positive");
_Static_assert(BIG_YAW_DECEL_MAX_RAD_S2 >= BIG_YAW_ACCEL_MAX_RAD_S2,
               "decel limit must be at least accel limit");
_Static_assert(BIG_YAW_VISION_SOFT_DEADBAND_RAD >= 0.0f &&
               BIG_YAW_VISION_FOLLOW_EXIT_DEADBAND_RAD >= 0.0f &&
               BIG_YAW_VISION_FOLLOW_EXIT_DEADBAND_RAD <= BIG_YAW_VISION_SOFT_DEADBAND_RAD &&
               BIG_YAW_VISION_FOLLOW_REF_DEADBAND_RAD >= 0.0f &&
               BIG_YAW_VISION_FOLLOW_REF_DEADBAND_RAD <= BIG_YAW_VISION_FOLLOW_EXIT_DEADBAND_RAD,
               "vision deadbands must satisfy 0 <= ref <= exit <= soft");
_Static_assert(BIG_YAW_VISION_SOFT_DEADBAND_RAD + BIG_YAW_FOLLOW_REBOUND_MARGIN_RAD < 1.12f,
               "vision wake threshold must stay strictly below small yaw soft-limit redline");
_Static_assert(BIG_YAW_VISION_ANGLE_KP > 0.0f &&
               BIG_YAW_VISION_FOLLOW_BRAKE_ACCEL_RAD_S2 >= 0.0f &&
               BIG_YAW_VISION_ANGLE_ERR_LPF_TAU_S >= 0.0f,
               "vision follow gains and lpf tau must be valid");
_Static_assert(BIG_YAW_VISION_ACCEL_MAX_RAD_S2 > 0.0f &&
               BIG_YAW_VISION_DECEL_MAX_RAD_S2 >= BIG_YAW_VISION_ACCEL_MAX_RAD_S2,
               "vision decel limit must be at least vision accel limit");
/* 大 Yaw MIT 控制参数：驱动器侧 kp 恒为 0（彻底规避 DM4310 ±4π 多圈退绕暴踹），
 * 死区停稳后由上板按单圈 WrapAngle 计算位置锁死力矩输出到 set.tor，强化锁位刚度与驱动器无延迟阻尼。 */
#define BIG_YAW_MIT_HOLD_KP 42.0f
#define BIG_YAW_MIT_HOLD_TOR_MAX 6.0f
#define BIG_YAW_MIT_HOLD_KD 1.8f
#define BIG_YAW_MIT_VEL_KD 1.6f
/* MIT 速度态开环速度前馈 + 温和纯积分（彻底取消 Kp_v 吃 ~10ms 延迟 fdb.vel 导致的啸叫；
 * 进死区刹车与锁位瞬间立刻清零积分）。 */
#define BIG_YAW_MIT_VEL_TOR_FF 0.40f
#define BIG_YAW_MIT_VEL_TOR_KP 0.0f
#define BIG_YAW_MIT_VEL_TOR_KI 4.5f
#define BIG_YAW_MIT_VEL_TOR_IOUT_MAX 4.5f
#define BIG_YAW_MIT_VEL_TOR_MAX 8.5f
#define BIG_YAW_MIT_HOLD_KP_RAMP_S 0.10f
#define BIG_YAW_MIT_HOLD_ENTER_VEL_RAD_S 0.25f
#define BIG_YAW_MIT_HOLD_ENTER_CMD_RAD_S 0.05f
#define BIG_YAW_MIT_HOLD_CHASSIS_EXIT_RAD_S 0.05f
#define BIG_YAW_MIT_HOLD_CHASSIS_BREAK_RAD_S 0.25f
#define BIG_YAW_MIT_HOLD_EXIT_DEBOUNCE_S 0.030f
#define BIG_YAW_REACT_TOR_FF_K 0.65f
#define BIG_YAW_REACT_TOR_FF_MAX_NM 2.0f
#define BIG_YAW_REACT_TOR_LPF_TAU_S 0.010f
#define BIG_YAW_SMALL_CUR_RAW_TO_NM ((3.0f / 16384.0f) * 0.741f)
#define BIG_YAW_MIT_POS_GUARD_RAD 0.30f
#define BIG_YAW_MIT_POS_MAX_ERR_RAD 0.50f
#define BIG_YAW_HOME_MIN_RATE_RAD_S 0.35f
_Static_assert(BIG_YAW_USE_MIT == 0 || BIG_YAW_USE_MIT == 1, "BIG_YAW_USE_MIT must be 0 or 1");
_Static_assert(BIG_YAW_MIT_HOLD_KP > 0.0f && BIG_YAW_MIT_HOLD_KP <= 500.0f,
               "MIT hold kp must be within (0, 500]");
_Static_assert(BIG_YAW_MIT_HOLD_TOR_MAX > 0.0f && BIG_YAW_MIT_HOLD_TOR_MAX <= 10.0f,
               "MIT hold torque max must be within (0, 10]");
_Static_assert(BIG_YAW_MIT_HOLD_KD >= 0.0f && BIG_YAW_MIT_HOLD_KD <= 5.0f,
               "MIT hold kd must be within [0, 5]");
_Static_assert(BIG_YAW_MIT_VEL_KD > 0.0f && BIG_YAW_MIT_VEL_KD <= 5.0f,
               "MIT vel kd must be within (0, 5]");
_Static_assert(BIG_YAW_MIT_VEL_TOR_FF >= 0.0f, "MIT vel torque ff must be non-negative");
_Static_assert(BIG_YAW_MIT_VEL_TOR_KP >= 0.0f && BIG_YAW_MIT_VEL_TOR_KI >= 0.0f,
               "MIT vel torque PI gains must be non-negative");
_Static_assert(BIG_YAW_MIT_VEL_TOR_IOUT_MAX > 0.0f &&
               BIG_YAW_MIT_VEL_TOR_IOUT_MAX <= BIG_YAW_MIT_VEL_TOR_MAX,
               "MIT vel torque integral max must be within (0, max]");
_Static_assert(BIG_YAW_MIT_VEL_TOR_MAX > 0.0f && BIG_YAW_MIT_VEL_TOR_MAX <= 10.0f,
               "MIT vel torque max must be within (0, 10]");
_Static_assert(BIG_YAW_MIT_HOLD_KP_RAMP_S >= 0.0f, "MIT hold kp ramp must be non-negative");
_Static_assert(BIG_YAW_MIT_HOLD_CHASSIS_BREAK_RAD_S >= BIG_YAW_MIT_HOLD_CHASSIS_EXIT_RAD_S,
               "MIT hold break threshold must be >= exit/enter threshold");
_Static_assert(BIG_YAW_MIT_HOLD_EXIT_DEBOUNCE_S >= 0.0f,
               "MIT hold exit debounce must be non-negative");
_Static_assert(BIG_YAW_REACT_TOR_FF_K >= 0.0f && BIG_YAW_REACT_TOR_FF_K <= 1.0f,
               "reaction torque ff gain must be within [0, 1]");
_Static_assert(BIG_YAW_REACT_TOR_FF_MAX_NM >= 0.0f &&
               BIG_YAW_REACT_TOR_FF_MAX_NM <= BIG_YAW_MIT_HOLD_TOR_MAX,
               "reaction torque ff max must be within [0, BIG_YAW_MIT_HOLD_TOR_MAX]");
_Static_assert(BIG_YAW_REACT_TOR_LPF_TAU_S >= 0.0f,
               "reaction torque lpf tau must be non-negative");
_Static_assert(BIG_YAW_MIT_POS_GUARD_RAD > 0.0f && BIG_YAW_MIT_POS_MAX_ERR_RAD > 0.0f,
               "MIT pos guard and max err must be positive");
_Static_assert(BIG_YAW_FF_LPF_TAU_S >= 0.0f, "ff lpf tau must be non-negative");
_Static_assert(BIG_YAW_ANGLE_ERR_LPF_TAU_S >= 0.0f, "angle err lpf tau must be non-negative");
_Static_assert(BIG_YAW_CHASSIS_ACCEL_LEAD_S >= 0.0f, "chassis accel lead must be non-negative");

#define BIG_YAW_HOME_KP 4.0f
#define BIG_YAW_HOME_MAX_RATE_RAD_S 1.0f
_Static_assert(BIG_YAW_HOME_MIN_RATE_RAD_S > 0.0f &&
               BIG_YAW_HOME_MIN_RATE_RAD_S <= BIG_YAW_HOME_MAX_RATE_RAD_S,
               "home min rate must be within (0, max rate]");
#define BIG_YAW_HOME_TOLERANCE_RAD 0.052359878f
#define BIG_YAW_HOME_STOP_RATE_RAD_S 0.50f
#define BIG_YAW_HOME_SETTLE_MS 50U
#define BIG_YAW_HOME_TIMEOUT_MS 10000U
#define BIG_YAW_STATE_COMMAND_PERIOD_MS 100U
/* DM4310 通讯丢失（0x0D）等可恢复故障自动清错最小间隔（ms）。 */
#define BIG_YAW_FAULT_CLEAR_PERIOD_MS 200U

typedef enum {
    BIG_YAW_HOME_WAIT = 0,
    BIG_YAW_HOME_CENTER = 3,
    BIG_YAW_HOME_READY,
    BIG_YAW_HOME_ERROR
} BigYawHomeState_e;

typedef struct {
    float chassis_rate_rad_s;
    float relative_angle_rad;
    float platform_rate_rad_s;
    float accumulated_angle_rad;
    float target_rad;
    float reference_rad;
    float angle_error_rad;       /* Wrap(cmd_rel - meas_rel)，PD 输入 */
    float joint_vel_rad_s;       /* 关节角速度反馈（电机符号已折算） */
    float rate_ff_rad_s;         /* 上板下发的小 Yaw 运动方向速度前馈 */
    float p_term_rad_s;          /* Kp * angle_error */
    float d_term_rad_s;          /* −Kd * joint_vel */
    float ff_term_rad_s;         /* Kff * rate_ff */
    float pid_raw_rad_s;         /* P+D+FF 限幅前 */
    float joint_rate_target_rad_s; /* 限幅后输出 → 驱动器速度指令 */
    float motor_rate_target_rad_s;
    uint32_t last_update_ms;
    uint32_t tx_fail_count;
    uint32_t offline_count;
    uint8_t driver_state;
    uint8_t last_fault_state;
    uint8_t home_state;
    uint8_t home_fault; /* 1: 回零超时，3: 回零期间 CAN 发送失败。 */
    bool initialized;
    bool configured;
    bool peer_online;
    bool peer_seen;
    bool motor_online;
    bool imu_ready;
    bool command_valid;
    bool ready;
    bool armed;
    bool timing_ok;
    bool tx_ok;
    bool follow_hold;            /* 死区内停跟 */
    bool rate_limited;           /* |pid_raw| 触达 SPEED_MAX */
    float mit_kp;                /* 当前 MIT 位置刚度 */
    bool mit_pos_hold;           /* 当前是否处于死区 MIT 位置锁死态 */
} GimbalYawDoubleDebug_t;

bool GimbalYawDoubleReadDebug(GimbalYawDoubleDebug_t *out);

#endif /* GIMBAL_YAW_DOUBLE_H */
