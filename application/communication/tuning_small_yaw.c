#include "robot_param.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "SEGGER_RTT.h"
#include "rm_tuning.h"
#include "gimbal_ctrl.h"
#include "CAN_cmd_dji.h"
#include "CAN_cmd_lingzu.h"
#include "CAN_cmd_damiao.h"
#include "CAN_receive.h"
#include "IMU.h"
#include "detect_task.h"
#include "dual_yaw_can.h"
#include "double_yaw_control.h"
#include "gimbal_yaw_double.h"
#include "remote_control.h"
#include "shoot_fric_trigger.h"
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* 独立 1 kHz 小 Yaw 无线扫频与 SIL 自动整定模块：
 * - 仅在 StandardRobotpp_tuning_small_yaw 独立目标编译；
 * - 严格替换 double_yaw_control.c 与 studio_rtt.c，不修改比赛主干控制逻辑；
 * - 发射、Pitch 与大 Yaw 保持安全停机，仅小 Yaw GM6020 在软限位内受控运行。 */

#define SY_PI               3.14159265358979323846f
#define SY_ECD_TO_RAD       (2.0f * SY_PI / 8192.0f)
#define SY_CUR_RAW_TO_AMP   (3.0f / 16384.0f)
#define SY_GM6020_KT_NM_A   0.741f
#define SY_CUR_RAW_TO_NM    (SY_CUR_RAW_TO_AMP * SY_GM6020_KT_NM_A)
#define SY_NM_TO_CUR_RAW    (1.0f / SY_CUR_RAW_TO_NM)

#define SY_THETA_MIN_RAD    (-1.05f)
#define SY_THETA_MAX_RAD    (1.05f)
#define SY_RC_THETA_LIMIT   (1.00f)
#define SY_TORQUE_LIMIT_NM  (1.50f)
#define SY_TELEMETRY_MS     35U
#define SY_PARAM_COUNT      18U

/* 注意：参数名称与单位必须与 tuning/rm_tuning/sysid_bridge.py GAIN_UNITS 逐字一致，
 * 且上下界覆盖 submodules/rm-gimbal-sil/tuner/optimizer.py 的 _BOUNDS 搜索域。 */
typedef struct {
    float kp_pos;
    float ki_pos;
    float kd_pos;
    float kp_vel;
    float ki_vel;
    float mit_kp;
    float mit_kd;
    float omega_n;
    float J;
    float b;
    float tau_c;
    float g_cos;
    float g_sin;
    float enable_td;
    float enable_gravity_ff;
    float enable_inertial_ff;
    float enable_damping_ff;
    float enable_friction_ff;
} SmallYawTuneParams_t;

static rm_tuning_t bench __attribute__((section(".ccmram")));
static char rtt_up[16384] __attribute__((section(".ccmram")));
static char rtt_down[512];
static rm_rtt_segger_io_t rtt_adapter = {1};
static rm_rtt_motor_sample_t small_yaw_sample;
static rm_rtt_angle_t small_yaw_angle;

static SmallYawTuneParams_t p_live = {
    .kp_pos = 12.0f,
    .ki_pos = 0.0f,
    .kd_pos = 0.0f,
    .kp_vel = 0.25f,
    .ki_vel = 0.20f,
    .mit_kp = 0.0f,
    .mit_kd = 0.0f,
    .omega_n = 35.0f,
    .J = 0.041f,
    .b = 0.02f,
    .tau_c = 0.05f,
    .g_cos = 0.0f,
    .g_sin = 0.0f,
    .enable_td = 1.0f,
    .enable_gravity_ff = 0.0f,
    .enable_inertial_ff = 0.0f,
    .enable_damping_ff = 0.0f,
    .enable_friction_ff = 0.0f,
};
static SmallYawTuneParams_t p_applied;

static gimbal_ctrl_ctx_t ctrl_ctx;
static Motor_s small_yaw_motor;
static Motor_s big_yaw_safe_motor;
static const RC_ctrl_t *rc_ptr;

static float excitation_nm;
static float last_tau_cmd_nm;
static float previous_sweep_ref;
static int previous_sweep_active;
static int sweep_active;
static float sweep_ref;

static float theta_enc;
static float omega_enc;
static float theta_imu_wrapped_prev;
static float theta_imu_cont;
static float omega_imu;
static float manual_theta_ref;
static int armed;
static int was_armed;
static int imu_valid;
static int imu_unwrap_ready;
static uint32_t last_tick_ms;
static uint32_t last_telem_ms;
static float ctrl_dt_s = 0.001f;
static float cmd_tau_out;
static int16_t cmd_cur_raw;
static uint32_t safe_stop_ms;
static bool big_yaw_disable_sent;

/* 线程安全日志队列（CCMRAM） */
#define STUDIO_LOG_SLOTS 32U
#define STUDIO_LOG_MSG_MAX 120U
typedef struct {
    uint32_t ms;
    uint8_t level;
    char tag[RM_RTT_TEXT_MAX + 1U];
    char msg[STUDIO_LOG_MSG_MAX];
} StudioLogItem_t;

static StudioLogItem_t log_ring[STUDIO_LOG_SLOTS] __attribute__((section(".ccmram")));
static volatile uint32_t log_head, log_tail;

static float ClampF(float v, float lo, float hi)
{
    if (!isfinite(v)) return 0.0f;
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float WrapPi(float angle)
{
    if (!isfinite(angle)) return 0.0f;
    return remainderf(angle, 2.0f * SY_PI);
}

void StudioRttLogPush(uint8_t level, const char *fmt, ...)
{
    char buf[STUDIO_LOG_MSG_MAX + RM_RTT_TEXT_MAX + 4U];
    va_list args;
    int len;
    const char *msg_start = buf;
    char tag[RM_RTT_TEXT_MAX + 1U];

    if (fmt == NULL) return;
    va_start(args, fmt);
    len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (len <= 0) return;
    if ((size_t)len >= sizeof(buf)) len = (int)sizeof(buf) - 1;
    while (len > 0 && (buf[len - 1] == '\r' || buf[len - 1] == '\n')) buf[--len] = '\0';
    if (len == 0) return;

    if (buf[0] == '[') {
        const char *rb = strchr(buf + 1, ']');
        if (rb != NULL && rb > buf + 1 && (size_t)(rb - (buf + 1)) <= RM_RTT_TEXT_MAX) {
            size_t tlen = (size_t)(rb - (buf + 1));
            memcpy(tag, buf + 1, tlen);
            tag[tlen] = '\0';
            msg_start = rb + 1;
            while (*msg_start == ' ') ++msg_start;
        } else {
            memcpy(tag, "fw", 3U);
        }
    } else {
        memcpy(tag, "fw", 3U);
    }

    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t next_head = (log_head + 1U) % STUDIO_LOG_SLOTS;
    if (next_head != log_tail) {
        StudioLogItem_t *slot = &log_ring[log_head];
        slot->ms = HAL_GetTick();
        slot->level = (level <= (uint8_t)RM_RTT_ERROR) ? level : (uint8_t)RM_RTT_INFO;
        memcpy(slot->tag, tag, sizeof(slot->tag));
        strncpy(slot->msg, msg_start, sizeof(slot->msg) - 1U);
        slot->msg[sizeof(slot->msg) - 1U] = '\0';
        log_head = next_head;
    }
    __set_PRIMASK(mask);
}

static void FlushLogs(unsigned max_items)
{
    for (unsigned n = 0U; n < max_items; ++n) {
        StudioLogItem_t item;
        uint8_t has_item = 0U;
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        if (log_tail != log_head) {
            item = log_ring[log_tail];
            log_tail = (log_tail + 1U) % STUDIO_LOG_SLOTS;
            has_item = 1U;
        }
        __set_PRIMASK(mask);
        if (!has_item) break;
        rm_rtt_log(&bench.link, item.ms, (rm_rtt_level_t)item.level, item.tag, item.msg);
    }
}

static void OnExcitation(void *user, float tau_nm)
{
    *(float *)user = isfinite(tau_nm) ? tau_nm : 0.0f;
}

static void BuildSilParams(const SmallYawTuneParams_t *src, bool force_zero_mit, gimbal_params_t *dst)
{
    memset(dst, 0, sizeof(*dst));
    dst->J = (double)ClampF(src->J, 0.001f, 0.50f);
    dst->b = (double)ClampF(src->b, 0.0f, 1.50f);
    dst->tau_c = (double)ClampF(src->tau_c, 0.0f, 1.50f);
    dst->g_cos = (double)ClampF(src->g_cos, -3.0f, 3.0f);
    dst->g_sin = (double)ClampF(src->g_sin, -3.0f, 3.0f);
    dst->td.omega_n = (double)ClampF(src->omega_n, 5.0f, 300.0f);
    dst->td.zeta = 1.0;
    dst->td.omega_limit = 8.0;
    dst->td.alpha_limit = 60.0;
    dst->kp_pos = (double)ClampF(src->kp_pos, 0.0f, 120.0f);
    dst->ki_pos = (double)ClampF(src->ki_pos, 0.0f, 200.0f);
    dst->kd_pos = (double)ClampF(src->kd_pos, 0.0f, 5.0f);
    dst->kp_vel = (double)ClampF(src->kp_vel, 0.0f, 5.0f);
    dst->ki_vel = (double)ClampF(src->ki_vel, 0.0f, 20.0f);
    dst->i_limit = 0.6;
    dst->kb_antiwindup = 5.0;
    dst->mit_kp = force_zero_mit ? 0.0 : (double)ClampF(src->mit_kp, 0.0f, 100.0f);
    dst->mit_kd = force_zero_mit ? 0.0 : (double)ClampF(src->mit_kd, 0.0f, 5.0f);
    dst->tau_limit = (double)SY_TORQUE_LIMIT_NM;
    dst->theta_min = (double)SY_THETA_MIN_RAD;
    dst->theta_max = (double)SY_THETA_MAX_RAD;
    dst->dt_max_s = 0.01;
    dst->enable_td = (src->enable_td >= 0.5f) ? 1u : 0u;
    dst->enable_gravity_ff = (src->enable_gravity_ff >= 0.5f) ? 1u : 0u;
    dst->enable_inertial_ff = (src->enable_inertial_ff >= 0.5f) ? 1u : 0u;
    dst->enable_damping_ff = (src->enable_damping_ff >= 0.5f) ? 1u : 0u;
    dst->enable_friction_ff = (src->enable_friction_ff >= 0.5f) ? 1u : 0u;
}

static int RegisterParams(void)
{
    return
        rm_tuning_register_param_f32(&bench, 1,  "kp_pos",             "1/s",       &p_live.kp_pos,             0.0f,   120.0f) >= 0 &&
        rm_tuning_register_param_f32(&bench, 2,  "ki_pos",             "1/s^2",     &p_live.ki_pos,             0.0f,   200.0f) >= 0 &&
        rm_tuning_register_param_f32(&bench, 3,  "kd_pos",             "1",         &p_live.kd_pos,             0.0f,   5.0f)   >= 0 &&
        rm_tuning_register_param_f32(&bench, 4,  "kp_vel",             "N*m*s/rad", &p_live.kp_vel,             0.0f,   5.0f)   >= 0 &&
        rm_tuning_register_param_f32(&bench, 5,  "ki_vel",             "N*m/rad",   &p_live.ki_vel,             0.0f,   20.0f)  >= 0 &&
        rm_tuning_register_param_f32(&bench, 6,  "mit_kp",             "N*m/rad",   &p_live.mit_kp,             0.0f,   100.0f) >= 0 &&
        rm_tuning_register_param_f32(&bench, 7,  "mit_kd",             "N*m*s/rad", &p_live.mit_kd,             0.0f,   5.0f)   >= 0 &&
        rm_tuning_register_param_f32(&bench, 8,  "omega_n",            "rad/s",     &p_live.omega_n,            5.0f,   300.0f) >= 0 &&
        rm_tuning_register_param_f32(&bench, 9,  "J",                  "kg*m^2",    &p_live.J,                  0.001f, 0.50f)  >= 0 &&
        rm_tuning_register_param_f32(&bench, 10, "b",                  "N*m*s/rad", &p_live.b,                  0.0f,   1.50f)  >= 0 &&
        rm_tuning_register_param_f32(&bench, 11, "tau_c",              "N*m",       &p_live.tau_c,              0.0f,   1.50f)  >= 0 &&
        rm_tuning_register_param_f32(&bench, 12, "g_cos",              "N*m",       &p_live.g_cos,              -3.0f,  3.0f)   >= 0 &&
        rm_tuning_register_param_f32(&bench, 13, "g_sin",              "N*m",       &p_live.g_sin,              -3.0f,  3.0f)   >= 0 &&
        rm_tuning_register_param_f32(&bench, 14, "enable_td",          "1",         &p_live.enable_td,          0.0f,   1.0f)   >= 0 &&
        rm_tuning_register_param_f32(&bench, 15, "enable_gravity_ff",  "1",         &p_live.enable_gravity_ff,  0.0f,   1.0f)   >= 0 &&
        rm_tuning_register_param_f32(&bench, 16, "enable_inertial_ff", "1",         &p_live.enable_inertial_ff, 0.0f,   1.0f)   >= 0 &&
        rm_tuning_register_param_f32(&bench, 17, "enable_damping_ff",  "1",         &p_live.enable_damping_ff,  0.0f,   1.0f)   >= 0 &&
        rm_tuning_register_param_f32(&bench, 18, "enable_friction_ff", "1",         &p_live.enable_friction_ff, 0.0f,   1.0f)   >= 0;
}

void StudioRttInit(void)
{
    if (SEGGER_RTT_ConfigUpBuffer(rtt_adapter.channel, "Studio", rtt_up, sizeof(rtt_up),
                                  SEGGER_RTT_MODE_NO_BLOCK_SKIP) ||
        SEGGER_RTT_ConfigDownBuffer(rtt_adapter.channel, "Studio", rtt_down, sizeof(rtt_down),
                                    SEGGER_RTT_MODE_NO_BLOCK_SKIP)) {
        Error_Handler();
        return;
    }
    rm_tuning_early_init(&bench, (uint16_t)(DWT->CYCCNT ^ SysTick->VAL),
                         rm_rtt_segger_io(&rtt_adapter));
    bench.link.angles = &small_yaw_angle;
    if (!rm_rtt_set_vehicle(&bench.link, "Sentry SmallYaw SIL") ||
        !rm_rtt_set_board_role(&bench.link, RM_RTT_BOARD_GIMBAL) ||
        rm_rtt_register_motor(&bench.link, "SmallYaw", "Gimbal", RM_RTT_GM6020,
                              DOUBLE_YAW_SMALL_ID, &small_yaw_sample) < 0 ||
        !RegisterParams() ||
        rm_rtt_bind_sweep_axis(&bench, &small_yaw_sample.theta_rad,
                               SY_THETA_MIN_RAD, SY_THETA_MAX_RAD,
                               SY_TORQUE_LIMIT_NM, OnExcitation, &excitation_nm) < 0) {
        Error_Handler();
        return;
    }
    rm_rtt_log(&bench.link, HAL_GetTick(), RM_RTT_INFO, "boot",
               "SmallYaw 1kHz SIL tuning ready");
}

void GimbalPublish(void) {}

void GimbalInit(void)
{
    rc_ptr = get_remote_control_point();
    MotorInit(&small_yaw_motor, DOUBLE_YAW_SMALL_ID, DOUBLE_YAW_SMALL_CAN,
              DJI_M6020, DOUBLE_YAW_SMALL_DIRECTION, 1.0f, DJI_VOLTAGE_MODE);
    MotorInit(&big_yaw_safe_motor, BIG_YAW_ID, BIG_YAW_CAN,
              DM_4310, BIG_YAW_DIRECTION, BIG_YAW_REDUCTION_RATIO, DM_MODE_MIT);
    LingzuPitchInit();
    gimbal_params_t gp;
    BuildSilParams(&p_live, false, &gp);
    (void)gimbal_ctrl_init(&ctrl_ctx, &gp);
    p_applied = p_live;
    last_tick_ms = HAL_GetTick();
    last_telem_ms = last_tick_ms;
    safe_stop_ms = last_tick_ms;
}

void GimbalObserver(void)
{
    const uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - last_tick_ms;
    if (elapsed == 0U) elapsed = 1U;
    last_tick_ms = now;
    ctrl_dt_s = ClampF((float)elapsed * 0.001f, 0.0005f, 0.010f);

    GetMotorMeasure(&small_yaw_motor);
    theta_enc = WrapPi(DOUBLE_YAW_SMALL_DIRECTION *
                       ((float)small_yaw_motor.fdb.ecd - (float)DOUBLE_YAW_SMALL_MID_ECD) *
                       SY_ECD_TO_RAD);
    omega_enc = DOUBLE_YAW_SMALL_DIRECTION * small_yaw_motor.fdb.vel;

    IMUAttitude_t att;
    imu_valid = IMU_ReadAttitude(&att) ? 1 : 0;
    if (imu_valid) {
        const float w = WrapPi(DOUBLE_YAW_IMU_YAW_SIGN * GetImuAngle(AX_YAW));
        omega_imu = DOUBLE_YAW_IMU_YAW_SIGN * GetImuVelocity(AX_YAW);
        if (!imu_unwrap_ready) {
            theta_imu_wrapped_prev = w;
            theta_imu_cont = theta_enc;
            imu_unwrap_ready = 1;
        } else {
            const float delta = WrapPi(w - theta_imu_wrapped_prev);
            theta_imu_wrapped_prev = w;
            theta_imu_cont += delta;
        }
    } else {
        imu_unwrap_ready = 0;
        omega_imu = 0.0f;
    }

    small_yaw_sample.theta_rad = theta_enc;
    small_yaw_sample.omega_rad_s = omega_enc;
    small_yaw_sample.tau_actual_nm = DOUBLE_YAW_SMALL_DIRECTION *
                                     ((float)small_yaw_motor.fdb.curr * SY_CUR_RAW_TO_NM);
    small_yaw_sample.temp_c = small_yaw_motor.fdb.temp;
    small_yaw_sample.online = (uint8_t)(small_yaw_motor.id && !small_yaw_motor.offline);
}

void GimbalHandleException(void)
{
    const bool rc_online = (rc_ptr != NULL) && !toe_is_error(DBUS_TOE);
    const bool sw_enable = rc_online && !switch_is_down(rc_ptr->rc.s[0]);
    const bool angle_safe = isfinite(theta_enc) &&
                            theta_enc > SY_THETA_MIN_RAD &&
                            theta_enc < SY_THETA_MAX_RAD;
    armed = (imu_valid && !small_yaw_motor.offline && rc_online && sw_enable && angle_safe) ? 1 : 0;
}

void GimbalSetMode(void) {}
void GimbalReference(void) {}

void GimbalConsole(void)
{
    const uint32_t now = HAL_GetTick();

    /* 1. 先记录上一拍实际样本（严格遵循 tuning/README.md 顺序）。 */
    if (previous_sweep_active && armed) {
        const rm_rtt_sysid_sample_t s = {
            .t_ms = now,
            .theta_ref = previous_sweep_ref,
            .theta_imu = theta_imu_cont,
            .omega_imu = omega_imu,
            .theta_enc = theta_enc,
            .omega_enc = omega_enc,
            .tau_cmd = last_tau_cmd_nm,
        };
        (void)rm_rtt_record_sysid(&bench, &s);
    }

    /* 2. 轮询下行命令与刷日志。 */
    rm_tuning_poll(&bench, now);
    FlushLogs(4U);

    /* 3. 参数变更检测（扫频中 SDK 已拒绝写参；非扫频时重初始化 C99 控制器）。 */
    if (memcmp(&p_live, &p_applied, sizeof(p_live)) != 0) {
        gimbal_params_t gp;
        BuildSilParams(&p_live, false, &gp);
        (void)gimbal_ctrl_init(&ctrl_ctx, &gp);
        (void)gimbal_ctrl_reset(&ctrl_ctx, theta_imu_cont);
        p_applied = p_live;
    }

    /* 4. 更新扫频激励。 */
    float tau_exc = 0.0f;
    if (armed) {
        sweep_active = rm_rtt_step_sweep(&bench, now, theta_enc, &tau_exc);
        sweep_ref = rm_rtt_sweep_reference_rad(&bench, now);
    } else {
        sweep_active = 0;
        sweep_ref = 0.0f;
        excitation_nm = 0.0f;
    }

    if (!armed) {
        was_armed = 0;
        cmd_tau_out = 0.0f;
        cmd_cur_raw = 0;
        last_tau_cmd_nm = 0.0f;
        previous_sweep_active = 0;
        previous_sweep_ref = 0.0f;
        small_yaw_sample.tau_desired_nm = 0.0f;
        small_yaw_angle.source = RM_ANGLE_INACTIVE;
        (void)gimbal_ctrl_reset(&ctrl_ctx, theta_imu_cont);
        return;
    }

    if (!was_armed) {
        was_armed = 1;
        theta_imu_cont = theta_enc;
        manual_theta_ref = theta_enc;
        (void)gimbal_ctrl_reset(&ctrl_ctx, theta_imu_cont);
    }

    /* 5. 选择目标角。 */
    float target_ref;
    if (sweep_active) {
        target_ref = sweep_ref;
    } else {
        float stick = (float)rc_ptr->rc.ch[DOUBLE_YAW_RC_CHANNEL];
        if (fabsf(stick) < DOUBLE_YAW_RC_DEADBAND) stick = 0.0f;
        const float rate = -(stick / DOUBLE_YAW_RC_MAX) * 3.0f;
        manual_theta_ref = ClampF(manual_theta_ref + rate * ctrl_dt_s,
                                  -SY_RC_THETA_LIMIT, SY_RC_THETA_LIMIT);
        target_ref = manual_theta_ref;
    }

    /* 6. 扫频时强制 mit_kp/mit_kd = 0，由主控执行纯力矩闭环。 */
    if (sweep_active != previous_sweep_active) {
        gimbal_params_t gp;
        BuildSilParams(&p_live, sweep_active != 0, &gp);
        (void)gimbal_ctrl_init(&ctrl_ctx, &gp);
        (void)gimbal_ctrl_reset(&ctrl_ctx, theta_imu_cont);
    }

    const gimbal_ctrl_input_t in = {
        .theta_ref = (double)target_ref,
        .theta_imu = (double)theta_imu_cont,
        .omega_imu = (double)omega_imu,
        .theta_enc = (double)theta_enc,
        .omega_enc = (double)omega_enc,
        .dt_s = (double)ctrl_dt_s,
    };
    gimbal_ctrl_output_t out;
    if (gimbal_ctrl_step(&ctrl_ctx, &in, &out) != 0 || out.fault_invalid_input) {
        cmd_tau_out = 0.0f;
        cmd_cur_raw = 0;
        small_yaw_sample.tau_desired_nm = 0.0f;
    } else {
        const float add_exc = sweep_active ? excitation_nm : 0.0f;
        small_yaw_sample.tau_desired_nm = (float)out.tau_desired_raw + add_exc;
        cmd_tau_out = ClampF((float)out.tau_cmd + add_exc, -SY_TORQUE_LIMIT_NM, SY_TORQUE_LIMIT_NM);
        cmd_cur_raw = (int16_t)ClampF(
            DOUBLE_YAW_SMALL_DIRECTION * cmd_tau_out * SY_NM_TO_CUR_RAW,
            -16384.0f, 16384.0f);
    }

    small_yaw_angle = (rm_rtt_angle_t){RM_ANGLE_IMU, target_ref, theta_imu_cont};
}

void GimbalSendCmd(void)
{
    const uint32_t now = HAL_GetTick();
    int16_t slots[4] = {0, 0, 0, 0};
    slots[(DOUBLE_YAW_SMALL_ID - 1U) % 4U] = cmd_cur_raw;
    const uint16_t small_yaw_std_id = (DOUBLE_YAW_SMALL_ID <= 4U) ? 0x1FEU : 0x2FEU;
    const HAL_StatusTypeDef tx = CanCmdDjiMotorChecked(
        DOUBLE_YAW_SMALL_CAN, small_yaw_std_id,
        slots[0], slots[1], slots[2], slots[3]);
    if (tx != HAL_OK) {
        cmd_tau_out = 0.0f;
        cmd_cur_raw = 0;
        last_tau_cmd_nm = 0.0f;
        (void)gimbal_ctrl_reset(&ctrl_ctx, theta_imu_cont);
    } else {
        last_tau_cmd_nm = cmd_tau_out;
    }
    previous_sweep_active = sweep_active;
    previous_sweep_ref = sweep_ref;

    /* 保持 Pitch 停止、大 Yaw 失能、发射机构禁能。 */
    if ((uint32_t)(now - safe_stop_ms) >= 100U) {
        safe_stop_ms = now;
        LingzuPitchStep(false, false, 0);
        if (!big_yaw_disable_sent) {
            big_yaw_disable_sent = true;
            DmDisable(&big_yaw_safe_motor);
        }
        ShootEnable(false);
        ShootArm(false);
    }

    /* 35 ms 常规遥测发布。 */
    if (bench.link.announced && (uint32_t)(now - last_telem_ms) >= SY_TELEMETRY_MS) {
        last_telem_ms = now;
        rm_rtt_publish_telemetry(&bench.link, now, NULL);
    }
}

/* 主工程其余模块引用的云台查询桩函数 */
bool GimbalVisionFireAllowed(void) { return false; }
float GetGimbalDeltaYawMid(void) { return theta_enc; }
bool GetGimbalInitJudgeReturn(void) { return false; }
float CmdGimbalJointState(uint8_t axis) { return (axis == AX_YAW) ? theta_enc : 0.0f; }
float GetGimbalPitchMotorPosition(void) { return 0.0f; }
bool GimbalYawDoubleReadDebug(GimbalYawDoubleDebug_t *out)
{
    if (out != NULL) memset(out, 0, sizeof(*out));
    return false;
}

bool GimbalReadUpperState(BoardUpperState_t *out)
{
    if (out == NULL) return false;
    memset(out, 0, sizeof(*out));
    out->small_yaw_angle_rad = theta_enc;
    out->valid = !small_yaw_motor.offline;
    return true;
}

ChassisPowerTier_e GimbalPowerTier(void)
{
    return CHASSIS_POWER_TIER_NORMAL;
}
