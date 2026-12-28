/* 自瞄反小陀螺大 Yaw 抗甩动独立单元测试（新建文件，不修改既有测试与主干）。
 * 覆盖：
 *   1. 对面小陀螺 2.5 Hz / 4.0 Hz、±15° 高频切板 + ±6 rad/s 视觉速度脉冲 -> 大 Yaw 全程锁死（out == 0）；
 *   2. 敌方持续绕圈带偏超 24° -> 大 Yaw 平滑跟上且严格满足 6/8 rad/s^2 加减速上限，回落 14° 后稳稳锁回且在 16° 不反复唤醒；
 *   3. 我方底盘开小陀螺（-12.5 rad/s） -> 反向补偿直通不受自瞄慢斜坡压制；
 *   4. NaN / Inf / 非法 dt 边界拦截。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

static uint32_t sim_tick = 1000U;
uint32_t HAL_GetTick(void) { return sim_tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }

bool RC_ReadSnapshot(RC_ctrl_t *out) { memset(out, 0, sizeof(*out)); return true; }
void PID_init(pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out, fp32 max_iout)
{
    memset(pid, 0, sizeof(*pid));
    pid->mode = mode; pid->Kp = PID[0]; pid->Ki = PID[1]; pid->Kd = PID[2];
    pid->max_out = max_out; pid->max_iout = max_iout;
}
void PID_clear(pid_type_def *pid) { memset(pid, 0, sizeof(*pid)); }
float PID_calc(pid_type_def *pid, float measure, float target) { return pid->Kp * (target - measure); }
void MotorInit(Motor_s *p_motor, uint8_t id, uint8_t can, MotorType_e motor_type,
               int8_t direction, float reduction_ratio, uint16_t mode)
{
    memset(p_motor, 0, sizeof(*p_motor));
    p_motor->id = id; p_motor->can = can; p_motor->type = motor_type;
    p_motor->direction = direction; p_motor->reduction_ratio = reduction_ratio; p_motor->mode = mode;
}
void GetMotorMeasure(Motor_s *motor) { (void)motor; }
HAL_StatusTypeDef CanCmdDjiMotorChecked(uint8_t can, uint16_t std_id,
                                        int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{ (void)can; (void)std_id; (void)m1; (void)m2; (void)m3; (void)m4; return HAL_OK; }
HAL_StatusTypeDef DmSpeedCtrlChecked(Motor_s *motor) { (void)motor; return HAL_OK; }
HAL_StatusTypeDef DmMitCtrlChecked(Motor_s *motor, float kp, float kd)
{ (void)motor; (void)kp; (void)kd; return HAL_OK; }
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
bool BoardLinkGetStatus(BoardControlStatus_t *out) { memset(out, 0, sizeof(*out)); return true; }
bool BoardLinkGetBigYawFeedback(BigYawFeedback_t *out) { memset(out, 0, sizeof(*out)); return true; }
bool BoardLinkGetChassisReadiness(BoardChassisReadiness_t *out) { memset(out, 0, sizeof(*out)); return true; }
void BoardLinkPublishNavigation(const BoardNavigation_t *v) { (void)v; }
float GetImuAngle(uint8_t axis) { (void)axis; return 0.0f; }
float GetImuVelocity(uint8_t axis) { (void)axis; return 0.0f; }
int SEGGER_RTT_printf(unsigned idx, const char *fmt, ...) { (void)idx; (void)fmt; return 0; }

static void TestEnemySpinStaysLocked(void)
{
    const float dt = 0.002f;
    const float pi2 = 6.283185307179586f;
    const float freqs[2] = {2.5f, 4.0f};

    for (int f = 0; f < 2; ++f) {
        BigYawControllerState_t st = {0};
        GimbalYawDoubleDebug_t dbg = {0};
        st.vision_mode = true;
        for (int k = 0; k < 1500; ++k) { /* 3.0 s @ 500 Hz */
            const float t = (float)k * dt;
            const float enc = 0.26179939f * sinf(pi2 * freqs[f] * t); /* ±15° 往复切板 */
            const float yaw_vel_ff = 6.0f * cosf(pi2 * freqs[f] * t); /* ±6 rad/s 视觉脉冲 */
            const float v = BigYawStepControl(&st, enc, yaw_vel_ff, 0.0f, dt, &dbg);
            assert(v == 0.0f);
            assert(dbg.follow_hold == true);
            assert(dbg.ff_term_rad_s == 0.0f);
        }
    }
    printf("PASS enemy-spin anti-whip: 2.5Hz & 4.0Hz +-15deg + +-6rad/s FF stayed locked (v=0)\n");
}

static void TestVisionWideOrbitSmoothFollow(void)
{
    BigYawControllerState_t st = {0};
    GimbalYawDoubleDebug_t dbg = {0};
    const float dt = 0.002f;
    float prev = 0.0f;
    float peak_v = 0.0f;
    bool woke = false;

    st.vision_mode = true;
    /* 持续 +35° 大偏角 2 s：即使注入 +8 rad/s 视觉前馈，也必须仅按 <= 6 rad/s^2 柔和唤醒 */
    for (int k = 0; k < 1000; ++k) {
        const float v = BigYawStepControl(&st, 0.61086524f, 8.0f, 0.0f, dt, &dbg);
        const float dv = v - prev;
        assert(dv <= BIG_YAW_VISION_ACCEL_MAX_RAD_S2 * dt + 1e-4f);
        assert(v >= prev - 1e-5f);
        assert(dbg.ff_term_rad_s == 0.0f); /* 自瞄态视觉前馈强制为 0 */
        if (!dbg.follow_hold) woke = true;
        if (v > peak_v) peak_v = v;
        prev = v;
    }
    assert(woke && peak_v > 0.5f);

    /* 目标回中 0°：减速斜率 <= 8 rad/s^2，最终干净归 0 进入 hold */
    for (int k = 0; k < 1000; ++k) {
        const float v = BigYawStepControl(&st, 0.0f, 0.0f, 0.0f, dt, &dbg);
        const float drop = prev - v;
        assert(drop <= BIG_YAW_VISION_DECEL_MAX_RAD_S2 * dt + 1e-4f);
        assert(v >= -1e-5f);
        prev = v;
    }
    assert(dbg.follow_hold && fabsf(prev) < 0.01f);

    /* 在 16° 处（处于 14°~24° 迟滞带内）：绝不重新唤醒乒乓抖动 */
    for (int k = 0; k < 250; ++k) {
        const float v = BigYawStepControl(&st, 0.27925268f, 3.0f, 0.0f, dt, &dbg);
        assert(v == 0.0f && dbg.follow_hold);
    }
    printf("PASS vision wide-orbit follow: peak=%.2f rad/s, accel<=6, decel<=8, hysteresis clean\n",
           peak_v);
}

static void TestOwnChassisSpinNotThrottled(void)
{
    BigYawControllerState_t st = {0};
    GimbalYawDoubleDebug_t dbg = {0};
    st.vision_mode = true;
    const float v = BigYawStepControl(&st, 0.0f, 5.0f, -12.5f, 0.002f, &dbg);
    assert(fabsf(v - (-12.5f)) < 1e-4f);
    assert(dbg.follow_hold == true);
    printf("PASS own chassis spin direct pass-through: v=%.2f rad/s\n", v);
}

static void TestVisionNanAndInvalidDt(void)
{
    BigYawControllerState_t st = {0};
    GimbalYawDoubleDebug_t dbg = {0};
    st.vision_mode = true;
    assert(isfinite(BigYawStepControl(&st, NAN, INFINITY, -INFINITY, 0.002f, &dbg)));
    assert(BigYawStepControl(&st, 0.8f, 2.0f, 0.0f, 0.0f, &dbg) == 0.0f);
    assert(BigYawStepControl(&st, 0.8f, 2.0f, 0.0f, -0.002f, &dbg) == 0.0f);
    printf("PASS NaN/Inf and invalid dt guard\n");
}

static void TestStationaryChassisAccelNoiseDoesNotWakeFF(void)
{
    memset(&double_yaw, 0, sizeof(double_yaw));
    double_yaw.navigation.mode = 0; /* 非小陀螺 */
    double_yaw.feedback.seen = true;
    double_yaw.feedback.flags = DOUBLE_YAW_RATE_VALID;
    float target_rate = 999.0f;

    /* 连续 2 ms 在 +0.04 与 -0.04 rad/s 间跳变（±40 rad/s^2 剧烈差分噪声） */
    for (int k = 0; k < 200; ++k) {
        double_yaw.feedback.seq = (uint8_t)(k + 1);
        double_yaw.feedback.received_ms = (uint32_t)(1000U + k * 2U);
        double_yaw.feedback.chassis_rate = (k % 2 == 0) ? 0.04f : -0.04f;
        const float ff = ChassisRateFeedforward(&target_rate);
        assert(ff == 0.0f);
        assert(target_rate == 0.0f);
    }
    printf("PASS stationary chassis accel noise does not wake FF\n");
}

static void TestSpinAndRealImpactPassChassisFF(void)
{
    float target_rate = 0.0f;

    /* 场景 A：开启小陀螺，即使角速度暂时只有 0.10 rad/s 也必须立即反向补偿 */
    memset(&double_yaw, 0, sizeof(double_yaw));
    double_yaw.navigation.mode = BOARD_MODE_SPIN;
    double_yaw.feedback.seen = true;
    double_yaw.feedback.flags = DOUBLE_YAW_RATE_VALID;
    double_yaw.feedback.seq = 1U;
    double_yaw.feedback.received_ms = 1000U;
    double_yaw.feedback.chassis_rate = 0.10f;
    float ff_spin = ChassisRateFeedforward(&target_rate);
    assert(ff_spin < -0.05f);
    assert(fabsf(target_rate - (-0.10f)) < 1e-5f);

    /* 场景 B：未开小陀螺，但真实碰撞/转动 rate = 0.80 rad/s 立即输出补偿 */
    memset(&double_yaw, 0, sizeof(double_yaw));
    double_yaw.navigation.mode = 0;
    double_yaw.feedback.seen = true;
    double_yaw.feedback.flags = DOUBLE_YAW_RATE_VALID;
    double_yaw.feedback.seq = 1U;
    double_yaw.feedback.received_ms = 1000U;
    double_yaw.feedback.chassis_rate = 0.80f;
    float ff_impact = ChassisRateFeedforward(&target_rate);
    assert(ff_impact < -0.70f);
    assert(fabsf(target_rate - (-0.80f)) < 1e-5f);

    printf("PASS spin (%.3f) and real impact (%.3f) pass chassis FF\n", ff_spin, ff_impact);
}

static void TestReactionTorqueSignAndClamp(void)
{
    memset(&double_yaw, 0, sizeof(double_yaw));
    memset(&big_yaw, 0, sizeof(big_yaw));
    double_yaw.active = true;
    double_yaw.motor.offline = false;
    const float dt = 0.002f;

    /* 单拍 2 ms 高频毛刺被 10 ms 低通显著衰减（< 25% 稳态值），且符号正确 */
    double_yaw.output = 15000.0f;
    const float expected_joint = BIG_YAW_REACT_TOR_FF_K * (15000.0f * BIG_YAW_SMALL_CUR_RAW_TO_NM);
    const float first_joint = BIG_YAW_MOTOR_SIGN * BigYawReactionTorqueMotorNm(dt);
    assert(first_joint > 0.0f);
    assert(first_joint < expected_joint * 0.25f);

    /* 连续 40 拍（80 ms）收敛至稳态期望值 */
    float steady_joint = 0.0f;
    for (int k = 0; k < 40; ++k) {
        steady_joint = BIG_YAW_MOTOR_SIGN * BigYawReactionTorqueMotorNm(dt);
    }
    assert(steady_joint > 0.0f);
    assert(fabsf(steady_joint - expected_joint) < 1e-2f);

    /* 超限输入持续注入仍严格钳位 */
    double_yaw.output = 30000.0f;
    for (int k = 0; k < 40; ++k) {
        assert(fabsf(BigYawReactionTorqueMotorNm(dt)) <= BIG_YAW_REACT_TOR_FF_MAX_NM + 1e-5f);
    }
    double_yaw.output = -30000.0f;
    for (int k = 0; k < 40; ++k) {
        assert(fabsf(BigYawReactionTorqueMotorNm(dt)) <= BIG_YAW_REACT_TOR_FF_MAX_NM + 1e-5f);
    }

    /* NaN / Inf / 非法 dt / 未激活 / 离线均返回 0 并复位滤波器 */
    double_yaw.output = NAN;
    assert(BigYawReactionTorqueMotorNm(dt) == 0.0f);
    assert(big_yaw.react_tor_lpf_nm == 0.0f);
    double_yaw.output = 10000.0f;
    (void)BigYawReactionTorqueMotorNm(dt);
    double_yaw.output = INFINITY;
    assert(BigYawReactionTorqueMotorNm(dt) == 0.0f);
    double_yaw.output = 10000.0f;
    (void)BigYawReactionTorqueMotorNm(dt);
    assert(BigYawReactionTorqueMotorNm(0.0f) == 0.0f);
    assert(big_yaw.react_tor_lpf_nm == 0.0f);
    double_yaw.active = false;
    assert(BigYawReactionTorqueMotorNm(dt) == 0.0f);
    double_yaw.active = true;
    double_yaw.motor.offline = true;
    assert(BigYawReactionTorqueMotorNm(dt) == 0.0f);

    printf("PASS reaction torque FF LPF (first=%.3f, steady=%.3f Nm), clamp & fault guards\n",
           first_joint, steady_joint);
}

static void TestHoldDebounceAndSettleBehavior(void)
{
    memset(&double_yaw, 0, sizeof(double_yaw));
    memset(&big_yaw, 0, sizeof(big_yaw));

    double_yaw.active = true;
    double_yaw.command_valid = true;
    double_yaw.home_state = DOUBLE_YAW_HOME_READY;
    double_yaw.encoder_angle = 0.0f;
    double_yaw.dt = 0.002f;
    double_yaw.navigation.mode = 0;

    big_yaw.debug.ready = true;
    big_yaw.debug.home_state = BIG_YAW_HOME_READY;
    big_yaw.debug.relative_angle_rad = 0.0f;
    big_yaw.mit_hold_active = true;
    big_yaw.mit_hold_pos_rad = 0.0f;
    big_yaw.mit_kp = BIG_YAW_MIT_HOLD_KP;

    /* 10 拍（20 ms < 30 ms）0.30 rad/s 毛刺绝不掉锁或清刚度 */
    double_yaw.chassis_rate_ff = 0.30f;
    for (int k = 0; k < 10; ++k) {
        GimbalConsole();
        assert(big_yaw.mit_hold_active == true);
        assert(big_yaw.mit_kp == BIG_YAW_MIT_HOLD_KP);
    }

    /* 恢复 1 拍 -> 去抖计时器清零 */
    double_yaw.chassis_rate_ff = 0.0f;
    GimbalConsole();
    assert(big_yaw.mit_hold_active == true);
    assert(big_yaw.mit_hold_exit_timer_s == 0.0f);

    /* 持续 16 拍（32 ms >= 30 ms）0.30 rad/s -> 干净退锁 */
    double_yaw.chassis_rate_ff = 0.30f;
    int exited_at = -1;
    for (int k = 1; k <= 16; ++k) {
        GimbalConsole();
        if (!big_yaw.mit_hold_active && exited_at < 0) {
            exited_at = k;
        }
    }
    assert(exited_at >= 15 && exited_at <= 16);
    assert(big_yaw.mit_hold_active == false);

    /* 重新锁死后切换 BOARD_MODE_SPIN -> 0 ms 单拍立刻退锁 */
    double_yaw.chassis_rate_ff = 0.0f;
    big_yaw.mit_hold_active = true;
    big_yaw.mit_kp = BIG_YAW_MIT_HOLD_KP;
    big_yaw.mit_hold_pos_rad = 0.0f;
    double_yaw.navigation.mode = BOARD_MODE_SPIN;
    GimbalConsole();
    assert(big_yaw.mit_hold_active == false);

    /* 等待停稳分支：fdb.vel = 0.40 > 0.25 -> 用高阻尼 BIG_YAW_MIT_HOLD_KD 且立即注入经低通的反力矩 */
    double_yaw.navigation.mode = 0;
    double_yaw.chassis_rate_ff = 0.0f;
    double_yaw.current_feedforward = 10000.0f;
    big_yaw.mit_hold_active = false;
    big_yaw.react_tor_lpf_nm = 0.0f;
    big_yaw.motor.fdb.vel = 0.40f;
    big_yaw.ctrl.last_rate_cmd_rad_s = 0.0f;
    big_yaw.ctrl.last_follow_rate_rad_s = 0.0f;
    GimbalConsole();
    assert(big_yaw.mit_hold_active == false);
    assert(big_yaw.mit_kd == BIG_YAW_MIT_HOLD_KD);
    const float alpha = double_yaw.dt / (BIG_YAW_REACT_TOR_LPF_TAU_S + double_yaw.dt);
    const float expected_settle_tor = alpha * BIG_YAW_MOTOR_SIGN *
        (BIG_YAW_REACT_TOR_FF_K * (10000.0f * BIG_YAW_SMALL_CUR_RAW_TO_NM));
    assert(fabsf(big_yaw.motor.set.tor - expected_settle_tor) < 1e-4f);

    printf("PASS hold debounce (exited at %d ticks), spin instant exit, settle kd & react torque\n",
           exited_at);
}

int main(void)
{
    TestEnemySpinStaysLocked();
    TestVisionWideOrbitSmoothFollow();
    TestOwnChassisSpinNotThrottled();
    TestVisionNanAndInvalidDt();
    TestStationaryChassisAccelNoiseDoesNotWakeFF();
    TestSpinAndRealImpactPassChassisFF();
    TestReactionTorqueSignAndClamp();
    TestHoldDebounceAndSettleBehavior();
    printf("ALL PASS: test_big_yaw_antishake\n");
    return 0;
}
