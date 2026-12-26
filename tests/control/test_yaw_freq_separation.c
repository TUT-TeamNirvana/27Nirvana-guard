/* 方案 B（频域分离 + 死区消阶跃 + 去掉 world_yaw 裸微分惯性前馈）独立单元测试。
 * 覆盖：
 *   1. 高频微振低通抑制（7.5° 偏置叠加 5 Hz、±3° 正弦，峰值 10.5° > 9° 仍不误唤醒大 Yaw）；
 *   2. 9° 唤醒无大阶跃（eff_err ≈ 2.5°、|p_term| < 0.15 rad/s）且小 Yaw 速度前馈已断路；
 *   3. Mode 3 搜索旁路低通与切回追随复位隔离；
 *   4. 载弹大惯量（空弹 tau=0.04s、满弹 tau=0.12s）闭环追随、斜坡限幅及 NaN/Inf/dt 拦截；
 *   5. world_yaw.c 去掉对闭环 target 的裸微分惯性前馈，仅保留 c->j_yaw * accel_reference。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "world_yaw.h"
#include "../../application/gimbal/double_yaw_control.c"

static uint32_t sim_tick = 1000U;
static int16_t yaw_stick;
static uint8_t left_switch = RC_SW_DOWN, right_switch = RC_SW_MID;
static bool mock_rc_online = true;
static bool mock_dm_offline = false;
static uint8_t mock_dm_state = DM_STATE_ENABLE;
static float mock_dm_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD;
static float mock_dm_vel = 0.0f;
static float mock_chassis_rate = 0.0f;
static uint8_t mock_feedback_flags = BIG_YAW_RATE_VALID;
static uint8_t mock_feedback_seq = 0U;
static uint8_t mock_status_flags = 0U;
static bool mock_peer_online = true;

uint32_t HAL_GetTick(void) { return sim_tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }
uint32_t DWT_GetCycleCount(void) { return 0U; }
float DWT_GetDeltaT(uint32_t *count) { (void)count; return 0.01f; }

bool RC_ReadSnapshot(RC_ctrl_t *out)
{
    memset(out, 0, sizeof(*out));
    out->rc.s[RC_SW_LEFT] = left_switch;
    out->rc.s[RC_SW_RIGHT] = right_switch;
    out->rc.ch[DOUBLE_YAW_RC_CHANNEL] = yaw_stick;
    return mock_rc_online;
}
void MotorInit(Motor_s *p_motor, uint8_t id, uint8_t can, MotorType_e motor_type,
               int8_t direction, float reduction_ratio, uint16_t mode)
{
    memset(p_motor, 0, sizeof(*p_motor));
    p_motor->id = id;
    p_motor->can = can;
    p_motor->type = motor_type;
    p_motor->direction = direction;
    p_motor->reduction_ratio = reduction_ratio;
    p_motor->mode = mode;
}
void GetMotorMeasure(Motor_s *motor)
{
    if (motor->type == DM_4310) {
        motor->offline = mock_dm_offline;
        motor->fdb.state = mock_dm_state;
        motor->fdb.pos = mock_dm_pos;
        motor->fdb.vel = mock_dm_vel;
    } else {
        motor->offline = false;
        motor->fdb.ecd = DOUBLE_YAW_SMALL_MID_ECD;
        motor->fdb.vel = 0.0f;
    }
}
HAL_StatusTypeDef CanCmdDjiMotorChecked(uint8_t can, uint16_t std_id,
                                        int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    (void)can; (void)std_id; (void)m1; (void)m2; (void)m3; (void)m4;
    return HAL_OK;
}
HAL_StatusTypeDef DmSpeedCtrlChecked(Motor_s *motor) { (void)motor; return HAL_OK; }
HAL_StatusTypeDef DmEnableChecked(Motor_s *motor) { (void)motor; return HAL_OK; }
HAL_StatusTypeDef DmDisableChecked(Motor_s *motor) { (void)motor; return HAL_OK; }
HAL_StatusTypeDef DmClearErrChecked(Motor_s *motor) { (void)motor; return HAL_OK; }
void LingzuPitchInit(void) {}
bool LingzuPitchOnline(void) { return true; }
bool LingzuPitchMitReady(void) { return true; }
float LingzuPitchJointPosition(void) { return 0.0f; }
float LingzuPitchMotorPosition(void) { return 0.0f; }
void LingzuPitchSetLinkOnline(bool online) { (void)online; }
void LingzuPitchClearImuTrack(void) {}
void LingzuPitchSetJointTarget(float target) { (void)target; }
void LingzuPitchSetJointVelocity(float vel) { (void)vel; }
void LingzuPitchSetTorqueFeedforward(float tff) { (void)tff; }
void LingzuPitchStep(bool en, bool ok, int16_t ch) { (void)en; (void)ok; (void)ch; }
bool BoardLinkGetStatus(BoardControlStatus_t *out)
{
    memset(out, 0, sizeof(*out));
    out->flags = mock_status_flags;
    return mock_peer_online;
}
bool BoardLinkGetBigYawFeedback(BigYawFeedback_t *out)
{
    memset(out, 0, sizeof(*out));
    out->chassis_rate_rad_s = mock_chassis_rate;
    out->flags = mock_feedback_flags;
    out->seq = mock_feedback_seq;
    out->sample_ms = sim_tick;
    return mock_peer_online;
}
bool BoardLinkGetChassisReadiness(BoardChassisReadiness_t *out)
{
    memset(out, 0, sizeof(*out));
    out->flags = CHASSIS_READY_INITIALIZED | CHASSIS_READY_MOTORS_ONLINE | CHASSIS_READY_IMU;
    return mock_peer_online;
}
void BoardLinkPublishNavigation(const BoardNavigation_t *v) { (void)v; }
float GetImuAngle(uint8_t axis) { (void)axis; return 0.0f; }
float GetImuVelocity(uint8_t axis) { (void)axis; return 0.0f; }
int SEGGER_RTT_printf(unsigned idx, const char *fmt, ...) { (void)idx; (void)fmt; return 0; }

static void TestHighFreqJitterFiltered(void)
{
    BigYawControllerState_t st = {0};
    GimbalYawDoubleDebug_t dbg = {0};
    const float deg = DOUBLE_YAW_PI / 180.0f;
    const float dt = 0.002f;
    float max_lpf_err = 0.0f;

    /* 6.5° 偏置 + 5 Hz、±3° 正弦微振（原始峰值 9.5° > 9° 唤醒门限）；
     * 一阶低通 tau=0.04s 在 5 Hz 处幅值衰减约为 1/sqrt(1+(2*pi*5*0.04)^2) ≈ 0.623，
     * 含暂态峰值约 8.6° < 9° 唤醒门限，稳态波动显著收窄且不误唤醒大 Yaw。 */
    float ss_min = 100.0f;
    float ss_max = -100.0f;
    for (int k = 0; k < 500; ++k) {
        const float t = (float)k * dt;
        const float raw_err = (6.5f + 3.0f * sinf(2.0f * DOUBLE_YAW_PI * 5.0f * t)) * deg;
        const float v = BigYawStepControl(&st, raw_err, 0.0f, 0.0f, dt, true, &dbg);
        assert(v == 0.0f);
        assert(dbg.follow_hold);
        assert(fabsf(dbg.angle_error_rad - raw_err) < 1e-6f);
        if (fabsf(st.angle_err_lpf_rad) > max_lpf_err) {
            max_lpf_err = fabsf(st.angle_err_lpf_rad);
        }
        if (k >= 300) {
            if (st.angle_err_lpf_rad < ss_min) ss_min = st.angle_err_lpf_rad;
            if (st.angle_err_lpf_rad > ss_max) ss_max = st.angle_err_lpf_rad;
        }
    }
    const float ss_gain = ((ss_max - ss_min) * 0.5f) / (3.0f * deg);
    assert(max_lpf_err < BIG_YAW_SOFT_DEADBAND_RAD);
    assert(ss_gain > 0.55f && ss_gain < 0.68f);
    printf("PASS jitter LPF suppression: max |lpf_err|=%.2f deg (< %.2f deg wake), 5Hz gain=%.3f\n",
           max_lpf_err / deg, BIG_YAW_SOFT_DEADBAND_RAD / deg, ss_gain);
}

static void TestWakeStepAndZeroSmallFf(void)
{
    BigYawControllerState_t st = {0};
    GimbalYawDoubleDebug_t dbg = {0};
    const float deg = DOUBLE_YAW_PI / 180.0f;
    const float dt = 0.002f;

    /* 确认配置宏符合方案 B */
    assert(fabsf(BIG_YAW_ANGLE_KP - 2.2f) < 1e-6f);
    assert(BIG_YAW_RATE_FF_KV == 0.0f);
    assert(fabsf(BIG_YAW_FF_LPF_TAU_S - 0.15f) < 1e-6f);
    assert(fabsf(BIG_YAW_ANGLE_ERR_LPF_TAU_S - 0.04f) < 1e-6f);

    /* 从死区内缓慢跨过 9° 唤醒门限，并同时注入 6.0 rad/s 小 Yaw 速度前馈 */
    bool woke = false;
    for (int k = 0; k < 200; ++k) {
        const float raw_err = (8.8f + 0.003f * (float)k) * deg;
        const float v = BigYawStepControl(&st, raw_err, 6.0f, 0.0f, dt, true, &dbg);
        assert(dbg.ff_term_rad_s == 0.0f);
        if (!dbg.follow_hold) {
            const float eff_deg = (st.angle_err_lpf_rad - BIG_YAW_FOLLOW_REF_DEADBAND_RAD) / deg;
            assert(eff_deg > 2.4f && eff_deg < 2.7f);
            assert(fabsf(dbg.p_term_rad_s) < 0.15f);
            assert(v > 0.0f);
            woke = true;
            printf("PASS wake step: eff_err=%.2f deg, p_term=%.4f rad/s, ff_term=%.4f rad/s\n",
                   eff_deg, dbg.p_term_rad_s, dbg.ff_term_rad_s);
            break;
        }
    }
    assert(woke);
}

static void TestSearchBypassAndResetIsolation(void)
{
    BigYawControllerState_t st = {0};
    GimbalYawDoubleDebug_t dbg = {0};
    const float dt = 0.01f;

    /* 先在追随模式建立较大的低通历史值 */
    for (int k = 0; k < 20; ++k) {
        (void)BigYawStepControl(&st, 0.50f, 0.0f, 0.0f, dt, true, &dbg);
    }
    assert(st.angle_err_lpf_init && st.angle_err_lpf_rad > 0.45f);

    /* 切到 Mode 3 搜索：旁路低通、立刻按 BIG_YAW_SEARCH_KP * 0.05 输出，并清低通状态 */
    const float vs = BigYawStepControl(&st, 0.05f, 0.0f, 0.0f, dt, false, &dbg);
    assert(!dbg.follow_hold);
    assert(!st.angle_err_lpf_init && st.angle_err_lpf_rad == 0.0f);
    assert(fabsf(dbg.p_term_rad_s - BIG_YAW_SEARCH_KP * 0.05f) < 1e-5f);
    assert(vs > 0.0f);

    /* 切回追随模式：低通从当前误差重新初始化，无历史 0.50 rad 残留 */
    BigYawControllerReset(&st);
    const float vf = BigYawStepControl(&st, 0.02f, 0.0f, 0.0f, dt, true, &dbg);
    assert(st.angle_err_lpf_init && fabsf(st.angle_err_lpf_rad - 0.02f) < 1e-6f);
    assert(vf == 0.0f && dbg.follow_hold);
    puts("PASS Mode 3 bypass and LPF reset isolation");
}

static void TestLoadedClosedLoopAndGuards(void)
{
    const float taus[2] = {0.04f, 0.12f};
    const char *labels[2] = {"empty-hopper", "full-hopper"};
    const float dt = 0.01f;
    const float psi_target = 0.60f; /* ~34.4° */

    for (unsigned idx = 0; idx < 2U; ++idx) {
        BigYawControllerState_t st = {0};
        GimbalYawDoubleDebug_t dbg = {0};
        float theta_big = 0.0f;
        float vel_big = 0.0f;
        float prev_cmd = 0.0f;
        float prev_vel = 0.0f;
        float max_overshoot = 0.0f;
        int sign_flips_after_1s = 0;

        for (int k = 0; k < 300; ++k) {
            const float enc = psi_target - theta_big;
            const float v_cmd = BigYawStepControl(&st, enc, 0.0f, 0.0f, dt, true, &dbg);
            const float max_slew = (fabsf(v_cmd) < fabsf(prev_cmd)
                ? BIG_YAW_DECEL_MAX_RAD_S2
                : BIG_YAW_ACCEL_MAX_RAD_S2) * dt + 1e-4f;
            assert(fabsf(v_cmd - prev_cmd) <= max_slew);
            assert(fabsf(v_cmd) <= BIG_YAW_SPEED_MAX_RAD_S + 1e-4f);
            prev_cmd = v_cmd;

            vel_big += (dt / (taus[idx] + dt)) * (v_cmd - vel_big);
            theta_big += vel_big * dt;
            if (theta_big > psi_target && (theta_big - psi_target) > max_overshoot) {
                max_overshoot = theta_big - psi_target;
            }
            if (k > 100 && prev_vel * vel_big < -1e-4f) {
                sign_flips_after_1s++;
            }
            prev_vel = vel_big;
        }
        assert(fabsf(psi_target - theta_big) <= BIG_YAW_SOFT_DEADBAND_RAD + 0.01f);
        assert(max_overshoot < 0.052f);
        assert(sign_flips_after_1s == 0);
        assert(fabsf(vel_big) < 0.02f);
        printf("PASS closed-loop %s (tau=%.2fs): final_err=%.4f rad, overshoot=%.4f rad\n",
               labels[idx], taus[idx], psi_target - theta_big, max_overshoot);
    }

    /* NaN / Inf 与 dt <= 0 拦截 */
    BigYawControllerState_t st = {0};
    GimbalYawDoubleDebug_t dbg = {0};
    assert(isfinite(BigYawStepControl(&st, NAN, INFINITY, -INFINITY, dt, true, &dbg)));
    assert(BigYawStepControl(&st, 0.5f, 0.0f, 0.0f, 0.0f, true, &dbg) == 0.0f);
    assert(BigYawStepControl(&st, 0.5f, 0.0f, 0.0f, -0.01f, true, &dbg) == 0.0f);
    puts("PASS slew limits, NaN/Inf and dt guards");
}

static void TestWorldYawNoTargetDerivativeInertiaFf(void)
{
    const WorldYawConfig cfg = {
        .calibrated = true,
        .angle_kp = 5.0f,
        .speed_kp = 100.0f,
        .speed_ki = 10.0f,
        .integral_max = 100.0f,
        .voltage_max = 1000.0f,
        .world_rate_max = 4.0f,
        .world_accel_max = 100.0f, /* 放大加减速限幅，确保阶跃角度不触发限幅 */
        .brake_accel = 20.0f,
        .joint_limit = 1.22173048f,
        .joint_margin = 0.08726646f,
        .j_yaw = 20.0f,
        .yaw_k = 0.0f,
    };
    WorldYawState state = {0};
    WorldYawOutput out = {0};
    WorldYawInput in = {
        .now_ms = 100U, .received_ms = 100U, .frame = 1U,
        .dt = 0.01f, .command_valid = true, .feedback_valid = true,
        .pose = {.joint_jacobian = 1.0f},
        .angle = 0.0f, .rate = 0.0f, .accel = 0.0f,
    };

    /* 连续 3 帧进入 TRACKING */
    for (unsigned i = 0; i < 3U; ++i) {
        in.now_ms = in.received_ms = 100U + 10U * i;
        in.frame = 1U + i;
        WorldYawStep(&state, &cfg, &in, &out);
    }
    assert(out.tracking && !out.limited);
    assert(fabsf(out.inertia_ff) < 1e-6f);

    /* 保持 accel=0、rate=0，给 angle=0.05 rad 令 target 阶跃变化（未触及限幅） */
    in.now_ms = in.received_ms = 140U;
    in.frame = 4U;
    in.angle = 0.05f;
    WorldYawStep(&state, &cfg, &in, &out);
    assert(out.tracking && !out.limited);
    assert(out.world_rate_target > 0.2f);
    assert(fabsf(out.inertia_ff) < 1e-6f);

    /* 给 accel=2.0 rad/s^2（未限幅），inertia_ff 必须严格等于 j_yaw * 2.0 */
    in.now_ms = in.received_ms = 150U;
    in.frame = 5U;
    in.accel = 2.0f;
    WorldYawStep(&state, &cfg, &in, &out);
    assert(out.tracking && !out.limited);
    assert(fabsf(out.inertia_ff - cfg.j_yaw * 2.0f) < 1e-4f);
    printf("PASS world_yaw inertia_ff without target derivative: ff(acc=0)=%.6f, ff(acc=2)=%.4f\n",
           0.0f, out.inertia_ff);
}

int main(void)
{
    TestHighFreqJitterFiltered();
    TestWakeStepAndZeroSmallFf();
    TestSearchBypassAndResetIsolation();
    TestLoadedClosedLoopAndGuards();
    TestWorldYawNoTargetDerivativeInertiaFf();
    puts("ALL YAW FREQ SEPARATION (PLAN B) TESTS PASSED");
    return 0;
}
