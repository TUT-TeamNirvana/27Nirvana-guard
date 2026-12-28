#include "robot_param.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "SEGGER_RTT.h"
#include "rm_tuning.h"
#include "studio_params.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* 独立 RAM 在线整定版（不绑扫频轴）：
 * 仅在 StandardRobotpp_tuning_online 独立目标编译，绝不混入比赛主干 StandardRobotpp_master。 */
static rm_tuning_t bench __attribute__((section(".ccmram")));
static StackType_t stack[1536] __attribute__((section(".ccmram")));
static StaticTask_t task;
static char up[8192], down[512];
static rm_rtt_segger_io_t adapter = {1};
static float tune_params[RM_RTT_MAX_PARAMS];
static float tune_prev[RM_RTT_MAX_PARAMS];
static size_t tune_count;

#define STUDIO_TELEMETRY_PERIOD_MS 35U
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

static void FlushLogs(void)
{
    for (unsigned n = 0U; n < 8U; ++n) {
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

static int RegisterRwParam(uint16_t id, const char *name, const char *unit,
                           size_t idx, float lo, float hi)
{
    if (idx >= RM_RTT_MAX_PARAMS) return 0;
    return rm_tuning_register_param_f32(&bench, id, name, unit,
                                        &tune_params[idx], lo, hi) >= 0;
}

static int ParamsChanged(void)
{
    for (size_t i = 0; i < tune_count; ++i) {
        if (tune_params[i] != tune_prev[i]) return 1;
    }
    return 0;
}

static void LatchPrevParams(void)
{
    memcpy(tune_prev, tune_params, tune_count * sizeof(tune_params[0]));
}

#if ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL
#include "gimbal_yaw_double.h"
#include "shoot_fric_trigger.h"
extern void StudioReadGimbal(rm_rtt_motor_sample_t motors[3], rm_rtt_angle_t angles[3]);
static rm_rtt_motor_sample_t motors[6];
static rm_rtt_angle_t angles[6];
static rm_rtt_shooter_sample_t shooter;

static void ReadBoardParams(void)
{
    GimbalPidSnapshot_t g;
    StudioReadGimbalPids(&g);
    size_t i = 0;
    tune_params[i++] = g.small_yaw_man_ang_kp;
    tune_params[i++] = g.small_yaw_man_ang_kd;
    tune_params[i++] = g.small_yaw_man_vel_kp;
    tune_params[i++] = g.small_yaw_man_vel_ki;
    tune_params[i++] = g.pitch_mit_kp;
    tune_params[i++] = g.pitch_mit_kd;
    tune_params[i++] = g.pitch_grav_cos;
    tune_params[i++] = g.pitch_grav_sin;
    tune_params[i++] = g.big_yaw_ang_kp;
    tune_params[i++] = g.big_yaw_vel_kd;
    tune_params[i++] = g.big_yaw_vel_kp;
    tune_params[i++] = g.big_yaw_vel_ki;
    tune_params[i++] = g.big_yaw_vel_ff;
#if (SHOOT_TYPE == SHOOT_FRIC_TRIGGER)
    const Shoot_s *s = ShootGetState();
    tune_params[i++] = s ? s->fric_pid[0].Kp : 0.0f;
    tune_params[i++] = s ? s->fric_pid[0].Ki : 0.0f;
    tune_params[i++] = s ? s->trigger_speed_pid.Kp : 0.0f;
    tune_params[i++] = s ? s->trigger_speed_pid.Ki : 0.0f;
#else
    tune_params[i++] = 0.0f;
    tune_params[i++] = 0.0f;
    tune_params[i++] = 0.0f;
    tune_params[i++] = 0.0f;
#endif
#if PC_LINK_ENABLE
    tune_params[i++] = g.small_yaw_wld_ang_kp;
    tune_params[i++] = g.small_yaw_wld_vel_kp;
    tune_params[i++] = g.small_yaw_wld_vel_ki;
    tune_params[i++] = g.small_yaw_wld_j;
    tune_params[i++] = g.pitch_wld_ang_kp;
    tune_params[i++] = g.pitch_wld_j;
#endif
    tune_count = i;
}

static void ApplyBoardParams(void)
{
    size_t i = 0;
    GimbalPidSnapshot_t g = {0};
    g.small_yaw_man_ang_kp = tune_params[i++];
    g.small_yaw_man_ang_kd = tune_params[i++];
    g.small_yaw_man_vel_kp = tune_params[i++];
    g.small_yaw_man_vel_ki = tune_params[i++];
    g.pitch_mit_kp         = tune_params[i++];
    g.pitch_mit_kd         = tune_params[i++];
    g.pitch_grav_cos       = tune_params[i++];
    g.pitch_grav_sin       = tune_params[i++];
    g.big_yaw_ang_kp       = tune_params[i++];
    g.big_yaw_vel_kd       = tune_params[i++];
    g.big_yaw_vel_kp       = tune_params[i++];
    g.big_yaw_vel_ki       = tune_params[i++];
    g.big_yaw_vel_ff       = tune_params[i++];
    const float fric_kp    = tune_params[i++];
    const float fric_ki    = tune_params[i++];
    const float trig_kp    = tune_params[i++];
    const float trig_ki    = tune_params[i++];
#if PC_LINK_ENABLE
    g.small_yaw_wld_ang_kp = tune_params[i++];
    g.small_yaw_wld_vel_kp = tune_params[i++];
    g.small_yaw_wld_vel_ki = tune_params[i++];
    g.small_yaw_wld_j      = tune_params[i++];
    g.pitch_wld_ang_kp     = tune_params[i++];
    g.pitch_wld_j          = tune_params[i++];
#endif
    TuningApplyGimbalPids(&g);
#if (SHOOT_TYPE == SHOOT_FRIC_TRIGGER)
    TuningApplyShootPids(fric_kp, fric_ki, trig_kp, trig_ki);
#else
    (void)fric_kp; (void)fric_ki; (void)trig_kp; (void)trig_ki;
#endif
}

static int RegisterBoard(void)
{
    bench.link.angles = angles;
    if (!rm_rtt_set_vehicle(&bench.link, "Sentry Gimbal Tune") ||
        !rm_rtt_set_board_role(&bench.link, RM_RTT_BOARD_GIMBAL) ||
        rm_rtt_register_motor(&bench.link, "SmallYaw", "Gimbal", RM_RTT_GM6020,
                              DOUBLE_YAW_SMALL_ID, &motors[0]) < 0 ||
        rm_rtt_register_motor(&bench.link, "BigYaw", "Gimbal", RM_RTT_DM4310,
                              BIG_YAW_ID, &motors[1]) < 0 ||
        rm_rtt_register_motor(&bench.link, "Pitch", "Gimbal", RM_RTT_CUSTOM,
                              GIMBAL_DIRECT_PITCH_ID, &motors[2]) < 0 ||
        rm_rtt_register_motor(&bench.link, "FricRight", "Shooter", RM_RTT_M3508,
                              FRIC_MOTOR_R_ID, &motors[3]) < 0 ||
        rm_rtt_register_motor(&bench.link, "FricLeft", "Shooter", RM_RTT_M3508,
                              FRIC_MOTOR_L_ID, &motors[4]) < 0 ||
        rm_rtt_register_motor(&bench.link, "Trigger", "Shooter", RM_RTT_M2006,
                              TRIGGER_MOTOR_ID, &motors[5]) < 0 ||
        rm_rtt_register_shooter(&bench.link, &shooter) < 0)
        return 0;

    ReadBoardParams();
    LatchPrevParams();
    size_t i = 0;
    if (!RegisterRwParam(1,  "SmallYaw.Man.AngKp", "1/s",          i++, 0.0f, 120.0f) ||
        !RegisterRwParam(2,  "SmallYaw.Man.AngKd", "s",            i++, 0.0f, 20.0f) ||
        !RegisterRwParam(3,  "SmallYaw.Man.VelKp", "cmd/(rad/s)",  i++, 0.0f, 10000.0f) ||
        !RegisterRwParam(4,  "SmallYaw.Man.VelKi", "cmd/rad",      i++, 0.0f, 50.0f) ||
        !RegisterRwParam(5,  "Pitch.MIT.Kp",       "N*m/rad",      i++, 0.0f, 500.0f) ||
        !RegisterRwParam(6,  "Pitch.MIT.Kd",       "N*m*s/rad",    i++, 0.0f, 5.0f) ||
        !RegisterRwParam(7,  "Pitch.Grav.Cos",     "N*m",          i++, 0.0f, 3.0f) ||
        !RegisterRwParam(8,  "Pitch.Grav.Sin",     "N*m",          i++, -2.0f, 2.0f) ||
        !RegisterRwParam(9,  "BigYaw.AngKp",       "1/s",          i++, 0.0f, 20.0f) ||
        !RegisterRwParam(10, "BigYaw.Vel.Kd",      "N*m*s/rad",    i++, 0.05f, 5.0f) ||
        /* ~10 ms 延迟 CAN 反馈禁开主控侧 Kp_v，保持 0 上限。 */
        !RegisterRwParam(11, "BigYaw.Vel.Kp",      "N*m*s/rad",    i++, 0.0f, 0.0f) ||
        !RegisterRwParam(12, "BigYaw.Vel.Ki",      "N*m/rad",      i++, 0.0f, 20.0f) ||
        !RegisterRwParam(13, "BigYaw.Vel.FF",      "N*m*s/rad",    i++, 0.0f, 2.0f) ||
        !RegisterRwParam(14, "Fric.Vel.Kp",        "cmd/(rad/s)",  i++, 0.0f, 3000.0f) ||
        !RegisterRwParam(15, "Fric.Vel.Ki",        "cmd/rad",      i++, 0.0f, 20.0f) ||
        !RegisterRwParam(16, "Trig.Vel.Kp",        "cmd/(rad/s)",  i++, 0.0f, 2000.0f) ||
        !RegisterRwParam(17, "Trig.Vel.Ki",        "cmd/rad",      i++, 0.0f, 20.0f))
        return 0;
#if PC_LINK_ENABLE
    if (!RegisterRwParam(18, "SmallYaw.Wld.AngKp", "1/s",          i++, 0.0f, 80.0f) ||
        !RegisterRwParam(19, "SmallYaw.Wld.VelKp", "cmd/(rad/s)",  i++, 0.0f, 12000.0f) ||
        !RegisterRwParam(20, "SmallYaw.Wld.VelKi", "cmd/rad",      i++, 0.0f, 2000.0f) ||
        !RegisterRwParam(21, "SmallYaw.Wld.J",     "cmd/(rad/s2)", i++, 0.0f, 1000.0f) ||
        !RegisterRwParam(22, "Pitch.Wld.AngKp",    "1/s",          i++, 0.0f, 60.0f) ||
        !RegisterRwParam(23, "Pitch.Wld.J",        "N*m/(rad/s2)", i++, 0.0f, 0.2f))
        return 0;
#endif
    return 1;
}

static void FillShootMotor(rm_rtt_motor_sample_t *dst, const Motor_s *src, float cur_cmd)
{
    dst->theta_rad = src->fdb.pos;
    dst->omega_rad_s = src->fdb.vel;
    dst->tau_desired_nm = cur_cmd;
    dst->tau_actual_nm = (float)src->fdb.curr;
    dst->temp_c = src->fdb.temp;
    dst->fault_code = 0u;
    dst->online = (uint8_t)(src->id && !src->offline);
}

static void ReadBoard(void)
{
    StudioReadGimbal(motors, angles);
    angles[3].source = RM_ANGLE_INACTIVE;
    angles[4].source = RM_ANGLE_INACTIVE;
    angles[5].source = RM_ANGLE_INACTIVE;
#if (SHOOT_TYPE == SHOOT_FRIC_TRIGGER)
    const Shoot_s *s = ShootGetState();
    if (s != NULL) {
        FillShootMotor(&motors[3], &s->fric_motor[0], (float)s->output.fric_current_right);
        FillShootMotor(&motors[4], &s->fric_motor[1], (float)s->output.fric_current_left);
        FillShootMotor(&motors[5], &s->trigger_motor, (float)s->output.trigger_current);
        motors[5].fault_code = (uint32_t)s->runtime.jam_state | ((uint32_t)s->runtime.fault << 8);
        shooter.enabled = s->runtime.enabled ? 1u : 0u;
        shooter.armed = s->runtime.armed ? 1u : 0u;
        shooter.fric_at_speed = s->runtime.fric_at_speed ? 1u : 0u;
        shooter.heat_allowed = s->runtime.heat_allowed ? 1u : 0u;
        shooter.mode = (uint8_t)s->runtime.mode;
        shooter.jam_state = (uint8_t)s->runtime.jam_state;
        shooter.fault = (uint8_t)s->runtime.fault;
        shooter.heat = s->runtime.heat;
        shooter.heat_limit = s->runtime.heat_limit;
        shooter.jam_count = s->runtime.jam_count;
        shooter.fric_left_ref = isfinite(s->reference.fric_speed_left) ? s->reference.fric_speed_left : 0.0f;
        shooter.fric_left_fdb = isfinite(s->feedback.fric_speed_left) ? s->feedback.fric_speed_left : 0.0f;
        shooter.fric_right_ref = isfinite(s->reference.fric_speed_right) ? s->reference.fric_speed_right : 0.0f;
        shooter.fric_right_fdb = isfinite(s->feedback.fric_speed_right) ? s->feedback.fric_speed_right : 0.0f;
        shooter.trigger_speed = isfinite(s->feedback.trigger_speed) ? s->feedback.trigger_speed : 0.0f;
        shooter.trigger_current = (float)s->output.trigger_current;
    }
#endif
}
#else
#include "chassis_omni.h"
#include "power.h"
#include "referee.h"
#include "SupCap.h"
extern Chassis_s chassis;
extern PID_t chassis_pid;
static rm_rtt_referee_sample_t referee;
static rm_rtt_supcap_sample_t supcap;
static rm_rtt_motor_sample_t motors[4];

static void ReadBoardParams(void)
{
    size_t i = 0;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    for (unsigned w = 0; w < 4; ++w) {
        tune_params[i++] = chassis_pid.wheel_velocity[w].Kp;
        tune_params[i++] = chassis_pid.wheel_velocity[w].Ki;
        tune_params[i++] = chassis_pid.wheel_velocity[w].Kd;
    }
    tune_params[i++] = chassis_pid.body_velocity[0].Kp;
    tune_params[i++] = chassis_pid.body_velocity[0].Ki;
    tune_params[i++] = chassis_pid.body_velocity[1].Kp;
    tune_params[i++] = chassis_pid.body_velocity[1].Ki;
    tune_params[i++] = chassis_pid.yaw_rate.Kp;
    tune_params[i++] = chassis_pid.yaw_rate.Ki;
    tune_params[i++] = chassis_pid.yaw_rate.Kd;
    tune_params[i++] = chassis_pid.heading.Kp;
    __set_PRIMASK(mask);
    tune_count = i;
}

static void ApplyBoardParams(void)
{
    size_t i = 0;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    for (unsigned w = 0; w < 4; ++w) {
        chassis_pid.wheel_velocity[w].Kp = tune_params[i++];
        chassis_pid.wheel_velocity[w].Ki = tune_params[i++];
        chassis_pid.wheel_velocity[w].Kd = tune_params[i++];
    }
    chassis_pid.body_velocity[0].Kp = tune_params[i++];
    chassis_pid.body_velocity[0].Ki = tune_params[i++];
    chassis_pid.body_velocity[1].Kp = tune_params[i++];
    chassis_pid.body_velocity[1].Ki = tune_params[i++];
    chassis_pid.yaw_rate.Kp = tune_params[i++];
    chassis_pid.yaw_rate.Ki = tune_params[i++];
    chassis_pid.yaw_rate.Kd = tune_params[i++];
    chassis_pid.heading.Kp = tune_params[i++];
    __set_PRIMASK(mask);
}

static int RegisterBoard(void)
{
    static const char *const names[] = {"FL", "FR", "RR", "RL"};
    static const uint8_t ids[] = {WHEEL_1_ID, WHEEL_2_ID, WHEEL_3_ID, WHEEL_4_ID};
    if (!rm_rtt_set_vehicle(&bench.link, "Sentry Chassis Tune") ||
        !rm_rtt_set_board_role(&bench.link, RM_RTT_BOARD_CHASSIS)) return 0;
    for (unsigned i = 0; i < 4; ++i) {
        if (rm_rtt_register_motor(&bench.link, names[i], "Chassis", RM_RTT_M3508,
                                  ids[i], &motors[i]) < 0) return 0;
    }
    if (rm_rtt_register_referee(&bench.link, &referee) < 0 ||
        rm_rtt_register_supcap(&bench.link, &supcap) < 0)
        return 0;

    ReadBoardParams();
    LatchPrevParams();
    size_t i = 0;
    if (!RegisterRwParam(1,  "Wheel.FL.Kp", "cmd/(rad/s)", i++, 0.0f, 1000.0f) ||
        !RegisterRwParam(2,  "Wheel.FL.Ki", "cmd/rad",     i++, 0.0f, 200.0f) ||
        !RegisterRwParam(3,  "Wheel.FL.Kd", "cmd*s2/rad",  i++, 0.0f, 10.0f) ||
        !RegisterRwParam(4,  "Wheel.FR.Kp", "cmd/(rad/s)", i++, 0.0f, 1000.0f) ||
        !RegisterRwParam(5,  "Wheel.FR.Ki", "cmd/rad",     i++, 0.0f, 200.0f) ||
        !RegisterRwParam(6,  "Wheel.FR.Kd", "cmd*s2/rad",  i++, 0.0f, 10.0f) ||
        !RegisterRwParam(7,  "Wheel.RR.Kp", "cmd/(rad/s)", i++, 0.0f, 1000.0f) ||
        !RegisterRwParam(8,  "Wheel.RR.Ki", "cmd/rad",     i++, 0.0f, 200.0f) ||
        !RegisterRwParam(9,  "Wheel.RR.Kd", "cmd*s2/rad",  i++, 0.0f, 10.0f) ||
        !RegisterRwParam(10, "Wheel.RL.Kp", "cmd/(rad/s)", i++, 0.0f, 1000.0f) ||
        !RegisterRwParam(11, "Wheel.RL.Ki", "cmd/rad",     i++, 0.0f, 200.0f) ||
        !RegisterRwParam(12, "Wheel.RL.Kd", "cmd*s2/rad",  i++, 0.0f, 10.0f) ||
        !RegisterRwParam(13, "BodyVx.Kp",   "1",           i++, 0.0f, 5.0f) ||
        !RegisterRwParam(14, "BodyVx.Ki",   "1/s",         i++, 0.0f, 5.0f) ||
        !RegisterRwParam(15, "BodyVy.Kp",   "1",           i++, 0.0f, 5.0f) ||
        !RegisterRwParam(16, "BodyVy.Ki",   "1/s",         i++, 0.0f, 5.0f) ||
        !RegisterRwParam(17, "YawRate.Kp",  "1",           i++, 0.0f, 5.0f) ||
        !RegisterRwParam(18, "YawRate.Ki",  "1/s",         i++, 0.0f, 5.0f) ||
        !RegisterRwParam(19, "YawRate.Kd",  "s",           i++, 0.0f, 1.0f) ||
        !RegisterRwParam(20, "Heading.Kp",  "1/s",         i++, 0.0f, 15.0f))
        return 0;
    return 1;
}

static void ReadBoard(void)
{
    for (unsigned i = 0; i < 4; ++i) {
        const Motor_s *wheel = &chassis.wheel[i];
        motors[i].theta_rad = wheel->fdb.pos;
        motors[i].omega_rad_s = wheel->fdb.vel;
        motors[i].tau_actual_nm = wheel->fdb.curr *
            (POWER_M3508_TORQUE_CONSTANT_DEFAULT * POWER_M3508_CURRENT_AMP_MAX_DEFAULT /
             (float)POWER_M3508_CURRENT_COMMAND_MAX_DEFAULT);
        motors[i].temp_c = wheel->fdb.temp;
        motors[i].online = wheel->id && !wheel->offline;
    }
    const PowerEnergyStatus *energy = PowerEnergyGetDebug();
    referee.online = energy->referee_feedback_valid;
    referee.hp = robot_status.current_HP;
    referee.max_hp = robot_status.maximum_HP;
    referee.heat = power_heat_data.shooter_17mm_barrel_heat;
    referee.buffer_j = energy->referee_energy_buffer;
    referee.power_limit_w = energy->referee_power_limit_w;
    referee.power_w = energy->measured_chassis_power_w;
    if (!isfinite(referee.power_w) || !isfinite(referee.power_limit_w))
        referee = (rm_rtt_referee_sample_t){0};

    SupCap_s cap;
    GetSupCapSnapshot(&cap);
    supcap.online = (!cap.offline && energy->cap_feedback_valid) ? 1u : 0u;
    supcap.output_disabled = cap.fdb.output_disabled ? 1u : 0u;
    supcap.using_cap = energy->using_cap_energy ? 1u : 0u;
    supcap.boost_enabled = energy->boost_enabled ? 1u : 0u;
    supcap.state = (uint8_t)cap.state;
    supcap.status_flags = cap.fdb.status_flags;
    supcap.cap_energy_pct = ((float)cap.fdb.cap_energy) * (100.0f / 255.0f);
    supcap.chassis_power_w = isfinite(energy->measured_chassis_power_w) ? energy->measured_chassis_power_w : 0.0f;
    supcap.power_limit_w = (float)cap.fdb.chassis_power_limit;
    supcap.referee_limit_w = isfinite(energy->referee_power_limit_w) ? energy->referee_power_limit_w : 0.0f;
    supcap.final_limit_w = isfinite(energy->final_power_limit_w) ? energy->final_power_limit_w : 0.0f;
    supcap.energy_buffer_j = (float)energy->referee_energy_buffer;
}
#endif

static void TuningTask(void *argument)
{
    (void)argument;
    uint32_t previous = 0;
    for (;;) {
        const uint32_t now = HAL_GetTick();
        rm_tuning_poll(&bench, now);
        if (ParamsChanged()) {
            ApplyBoardParams();
            LatchPrevParams();
        }
        FlushLogs();
        if (bench.link.announced &&
            (uint32_t)(now - previous) >= STUDIO_TELEMETRY_PERIOD_MS) {
            previous = now;
            taskENTER_CRITICAL();
            ReadBoard();
            taskEXIT_CRITICAL();
            for (unsigned i = 0; i < bench.link.motor_count; ++i) {
                rm_rtt_motor_sample_t *m = &motors[i];
                if (!isfinite(m->theta_rad) || !isfinite(m->omega_rad_s) ||
                    !isfinite(m->temp_c) || !isfinite(m->tau_actual_nm))
                    *m = (rm_rtt_motor_sample_t){0};
            }
            rm_rtt_publish_telemetry(&bench.link, HAL_GetTick(), NULL);
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void StudioRttInit(void)
{
    if (SEGGER_RTT_ConfigUpBuffer(adapter.channel, "Studio", up, sizeof(up),
                                  SEGGER_RTT_MODE_NO_BLOCK_SKIP) ||
        SEGGER_RTT_ConfigDownBuffer(adapter.channel, "Studio", down, sizeof(down),
                                    SEGGER_RTT_MODE_NO_BLOCK_SKIP)) {
        Error_Handler();
        return;
    }
    rm_tuning_early_init(&bench, (uint16_t)(DWT->CYCCNT ^ SysTick->VAL),
                         rm_rtt_segger_io(&adapter));
    rm_rtt_log(&bench.link, HAL_GetTick(), RM_RTT_INFO, "boot", "Online tuning RTT ready (RAM only)");
    if (!RegisterBoard() || !xTaskCreateStatic(TuningTask, "RTT_TUNE", 1536, NULL,
                                               tskIDLE_PRIORITY + 3, stack, &task))
        Error_Handler();
}
