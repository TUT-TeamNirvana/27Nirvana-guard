/* 大 Yaw MIT 双态控制（死区位置锁死 + 死区外纯 Kd 速度阻尼 + KV=0.25 前馈）独立单元测试。
 * 覆盖：
 *   1. MIT 初始化与回零破静摩擦最小转速；
 *   2. 死区停稳再锁位与 Kp 斜坡平滑起刚度（未停稳不锁死）；
 *   3. 退出死区唤醒追随切回纯 Kd 速度阻尼 + 小 Yaw 前馈（KV=0.25）死区外放行/死区内归零；
 *   4. 小陀螺底盘转动时自动退回纯 Kd 速度阻尼；
 *   5. ±4π 边界禁锁保护与大偏差重锁清 Kp；
 *   6. 失能 / 断电零力矩泄力（kp=kd=tor=vel=0）。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

static uint32_t sim_tick = 1000U;
static int16_t yaw_stick = 0;
static uint8_t left_switch = RC_SW_DOWN, right_switch = RC_SW_MID;
static bool mock_rc_online = true;
static bool mock_dm_offline = false;
static uint8_t mock_dm_state = DM_STATE_ENABLE;
static float mock_dm_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD;
static float mock_dm_vel = 0.0f;
static uint16_t mock_small_ecd = DOUBLE_YAW_SMALL_MID_ECD;
static float mock_chassis_rate = 0.0f;
static uint8_t mock_feedback_flags = BIG_YAW_RATE_VALID;
static uint8_t mock_feedback_seq = 0U;
static uint8_t mock_status_flags = BOARD_REFEREE_ONLINE | BOARD_GIMBAL_POWER_ALLOWED;
static bool mock_peer_online = true;

typedef struct {
    float pos;
    float vel;
    float tor;
    float kp;
    float kd;
    int count;
} MitCapture_t;
static MitCapture_t mit_cap;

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
        motor->fdb.ecd = mock_small_ecd;
        motor->fdb.vel = 0.0f;
    }
}
HAL_StatusTypeDef CanCmdDjiMotorChecked(uint8_t can, uint16_t std_id,
                                        int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    (void)can; (void)std_id; (void)m1; (void)m2; (void)m3; (void)m4;
    return HAL_OK;
}
HAL_StatusTypeDef DmSpeedCtrlChecked(Motor_s *motor)
{
    (void)motor;
    assert(!"DmSpeedCtrlChecked should not be called in MIT mode");
    return HAL_ERROR;
}
HAL_StatusTypeDef DmMitCtrlChecked(Motor_s *motor, float kp, float kd)
{
    if (motor == NULL || motor->mode != DM_MODE_MIT ||
        !isfinite(motor->set.pos) || motor->set.pos < DM_P_MIN || motor->set.pos > DM_P_MAX ||
        !isfinite(motor->set.vel) || motor->set.vel < DM_V_MIN || motor->set.vel > DM_V_MAX ||
        !isfinite(motor->set.tor) || motor->set.tor < DM_T_MIN || motor->set.tor > DM_T_MAX ||
        !isfinite(kp) || kp < DM_KP_MIN || kp > DM_KP_MAX ||
        !isfinite(kd) || kd < DM_KD_MIN || kd > DM_KD_MAX) {
        return HAL_ERROR;
    }
    mit_cap.pos = motor->set.pos;
    mit_cap.vel = motor->set.vel;
    mit_cap.tor = motor->set.tor;
    mit_cap.kp = kp;
    mit_cap.kd = kd;
    mit_cap.count++;
    return HAL_OK;
}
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

static void StepGimbal(uint32_t dt_ms)
{
    sim_tick += dt_ms;
    mock_feedback_seq++;
    GimbalObserver();
    GimbalReference();
    GimbalConsole();
    GimbalSendCmd();
}

static void ResetToReady(void)
{
    sim_tick = 1000U;
    mock_rc_online = true;
    mock_dm_offline = false;
    mock_dm_state = DM_STATE_ENABLE;
    mock_dm_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD;
    mock_dm_vel = 0.0f;
    mock_small_ecd = DOUBLE_YAW_SMALL_MID_ECD;
    mock_chassis_rate = 0.0f;
    mock_feedback_flags = BIG_YAW_RATE_VALID;
    mock_status_flags = BOARD_REFEREE_ONLINE | BOARD_GIMBAL_POWER_ALLOWED;
    mock_peer_online = true;
    memset(&mit_cap, 0, sizeof(mit_cap));

    GimbalInit();
    assert(big_yaw.motor.mode == DM_MODE_MIT);
    for (int i = 0; i < 20; ++i) {
        StepGimbal(10U);
    }
    assert(double_yaw.home_state == DOUBLE_YAW_HOME_READY);
    assert(big_yaw.debug.home_state == BIG_YAW_HOME_READY);
    assert(double_yaw.active && big_yaw.debug.ready);
}

static void TestInitAndHomeMinRate(void)
{
    sim_tick = 1000U;
    mock_rc_online = true;
    mock_dm_offline = false;
    mock_dm_state = DM_STATE_ENABLE;
    /* 偏差 0.10 rad（超过 3° 容差）：纯 P=4.0*0.0476=0.19 < MIN_RATE=0.35，应抬到 0.35 */
    mock_dm_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD + 0.10f;
    mock_dm_vel = 0.0f;
    mock_small_ecd = DOUBLE_YAW_SMALL_MID_ECD;
    mock_chassis_rate = 0.0f;
    mock_status_flags = BOARD_REFEREE_ONLINE | BOARD_GIMBAL_POWER_ALLOWED;
    mock_peer_online = true;
    memset(&mit_cap, 0, sizeof(mit_cap));

    GimbalInit();
    assert(big_yaw.motor.mode == DM_MODE_MIT);
    for (int i = 0; i < 10; ++i) {
        StepGimbal(10U);
    }
    assert(big_yaw.debug.home_state == BIG_YAW_HOME_CENTER);
    assert(mit_cap.kp == 0.0f);
    assert(fabsf(mit_cap.kd - BIG_YAW_MIT_VEL_KD) < 1e-6f);
    assert(fabsf(mit_cap.vel) >= BIG_YAW_HOME_MIN_RATE_RAD_S - 1e-4f);

    mock_dm_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD;
    for (int i = 0; i < 15; ++i) {
        StepGimbal(10U);
    }
    assert(big_yaw.debug.home_state == BIG_YAW_HOME_READY);
    printf("PASS MIT init and home min rate: vel=%.3f rad/s, kd=%.2f\n",
           mit_cap.vel, mit_cap.kd);
}

static void TestHoldAfterStopAndKpRamp(void)
{
    ResetToReady();
    /* 先唤醒退出锁位（模拟大 Yaw 刚追随完毕准备回到死区） */
    mock_small_ecd = (uint16_t)(DOUBLE_YAW_SMALL_MID_ECD + 273);
    for (int i = 0; i < 60; ++i) StepGimbal(2U);
    assert(!big_yaw.debug.mit_pos_hold);

    /* 回到死区内但仍有余速 0.50 rad/s：必须先用纯 Kd 刹车，不得提前锁位置 */
    mock_dm_pos = 1.50f;
    mock_dm_vel = 0.50f;
    mock_small_ecd = DOUBLE_YAW_SMALL_MID_ECD;
    for (int i = 0; i < 60; ++i) StepGimbal(2U);
    assert(big_yaw.debug.follow_hold);
    assert(!big_yaw.debug.mit_pos_hold);
    assert(mit_cap.kp == 0.0f);
    assert(fabsf(mit_cap.kd - BIG_YAW_MIT_VEL_KD) < 1e-6f);

    /* 停稳（|vel| <= 0.10）后若斜坡指令也已降到 <= 0.05，则立刻锁存当前 pos，
     * Kp 从 0 按 80ms 斜坡平滑拉到 HOLD_KP */
    mock_dm_vel = 0.02f;
    int wait_cmd = 0;
    while (!big_yaw.debug.mit_pos_hold && wait_cmd < 100) {
        StepGimbal(2U);
        wait_cmd++;
    }
    assert(big_yaw.debug.mit_pos_hold);
    assert(fabsf(mit_cap.pos - 1.50f) < 1e-6f);
    assert(mit_cap.vel == 0.0f);
    assert(mit_cap.kp > 0.0f && mit_cap.kp < BIG_YAW_MIT_HOLD_KP * 0.1f);
    assert(fabsf(mit_cap.kd - BIG_YAW_MIT_HOLD_KD) < 1e-6f);
    float prev_kp = mit_cap.kp;

    for (int i = 0; i < 50; ++i) {
        StepGimbal(2U);
        assert(mit_cap.kp >= prev_kp - 1e-6f);
        assert(mit_cap.kp <= BIG_YAW_MIT_HOLD_KP + 1e-5f);
        prev_kp = mit_cap.kp;
    }
    assert(fabsf(mit_cap.kp - BIG_YAW_MIT_HOLD_KP) < 1e-4f);
    printf("PASS MIT hold after stop and Kp ramp: pos=%.2f, final_kp=%.1f, kd=%.1f\n",
           mit_cap.pos, mit_cap.kp, mit_cap.kd);
}

static void TestExitHoldAndSmallFfRecovery(void)
{
    ResetToReady();
    mock_dm_pos = 1.50f;
    mock_dm_vel = 0.0f;
    for (int i = 0; i < 50; ++i) StepGimbal(2U);
    assert(big_yaw.debug.mit_pos_hold && mit_cap.kp > BIG_YAW_MIT_HOLD_KP * 0.8f);

    /* 小 Yaw 偏转约 12°（超过 9° 唤醒门限）并保持足够久让低通越阈 */
    mock_small_ecd = (uint16_t)(DOUBLE_YAW_SMALL_MID_ECD + 273);
    for (int i = 0; i < 60; ++i) StepGimbal(2U);
    assert(!big_yaw.debug.mit_pos_hold);
    assert(mit_cap.kp == 0.0f);
    assert(fabsf(mit_cap.kd - BIG_YAW_MIT_VEL_KD) < 1e-6f);
    assert(fabsf(mit_cap.vel) > 0.05f);

    /* 验证 KV=0.25：死区外同向 small_rate_ff 产生正向 ff_term，死区内为 0 */
    assert(fabsf(BIG_YAW_RATE_FF_KV - 0.25f) < 1e-6f);
    BigYawControllerState_t st = {0};
    GimbalYawDoubleDebug_t dbg = {0};
    (void)BigYawStepControl(&st, 0.05f, 4.0f, 0.0f, 0.01f, true, &dbg);
    assert(dbg.ff_term_rad_s == 0.0f);
    for (int i = 0; i < 50; ++i) {
        (void)BigYawStepControl(&st, 0.40f, 4.0f, 0.0f, 0.01f, true, &dbg);
    }
    assert(dbg.ff_term_rad_s > 0.8f && dbg.ff_term_rad_s < 1.05f);
    printf("PASS wake releases hold and KV=0.25 FF works: ff=%.3f rad/s\n",
           dbg.ff_term_rad_s);
}

static void TestSpinExitsHold(void)
{
    ResetToReady();
    mock_dm_pos = 1.50f;
    mock_dm_vel = 0.0f;
    for (int i = 0; i < 50; ++i) StepGimbal(2U);
    assert(big_yaw.debug.mit_pos_hold && mit_cap.kp > BIG_YAW_MIT_HOLD_KP * 0.8f);

    /* 小陀螺底盘转动 3.0 rad/s：立刻释放位置锁死并退回纯 Kd 反向补偿 */
    mock_chassis_rate = 3.0f;
    StepGimbal(2U);
    assert(!big_yaw.debug.mit_pos_hold);
    assert(mit_cap.kp == 0.0f);
    assert(fabsf(mit_cap.kd - BIG_YAW_MIT_VEL_KD) < 1e-6f);
    assert(fabsf(mit_cap.vel) > 0.0f);
    puts("PASS spin exits MIT hold to pure Kd damping");
}

static void TestWrapGuardAndRelock(void)
{
    ResetToReady();
    /* 1. ±4π 边界禁锁区：静止在死区内也不允许开 Kp */
    mock_dm_pos = DM_P_MAX - 0.10f;
    mock_dm_vel = 0.0f;
    for (int i = 0; i < 20; ++i) StepGimbal(2U);
    assert(!big_yaw.debug.mit_pos_hold);
    assert(mit_cap.kp == 0.0f);
    assert(fabsf(mit_cap.kd - BIG_YAW_MIT_VEL_KD) < 1e-6f);

    /* 2. 大偏差重锁：在 1.0f 锁满刚度后编码器跳到 2.0f（差 1.0 > 0.50），必须重锁并清 Kp */
    mock_dm_pos = 1.0f;
    for (int i = 0; i < 50; ++i) StepGimbal(2U);
    assert(big_yaw.debug.mit_pos_hold && fabsf(mit_cap.pos - 1.0f) < 1e-5f);
    assert(mit_cap.kp > BIG_YAW_MIT_HOLD_KP * 0.8f);

    mock_dm_pos = 2.0f;
    StepGimbal(2U);
    assert(big_yaw.debug.mit_pos_hold);
    assert(fabsf(mit_cap.pos - 2.0f) < 1e-5f);
    assert(mit_cap.kp < BIG_YAW_MIT_HOLD_KP * 0.2f);
    puts("PASS +/-4pi wrap guard and large-error relock");
}

static void TestDisableZeroTorque(void)
{
    ResetToReady();
    mock_dm_pos = 1.50f;
    mock_dm_vel = 0.0f;
    for (int i = 0; i < 50; ++i) StepGimbal(2U);
    assert(big_yaw.debug.mit_pos_hold && mit_cap.kp > BIG_YAW_MIT_HOLD_KP * 0.8f);

    /* 裁判系统切断云台 24V：必须立刻发 kp=kd=tor=vel=0 泄力 */
    mock_status_flags = BOARD_REFEREE_ONLINE;
    StepGimbal(2U);
    assert(!big_yaw.debug.mit_pos_hold);
    assert(mit_cap.kp == 0.0f && mit_cap.kd == 0.0f &&
           mit_cap.tor == 0.0f && mit_cap.vel == 0.0f);

    /* 恢复供电并锁住后模拟遥控掉线：同样必须发零力矩泄力 */
    mock_status_flags = BOARD_REFEREE_ONLINE | BOARD_GIMBAL_POWER_ALLOWED;
    for (int i = 0; i < 50; ++i) StepGimbal(2U);
    assert(big_yaw.debug.mit_pos_hold && mit_cap.kp > BIG_YAW_MIT_HOLD_KP * 0.8f);

    mock_rc_online = false;
    StepGimbal(2U);
    assert(!big_yaw.debug.mit_pos_hold);
    assert(mit_cap.kp == 0.0f && mit_cap.kd == 0.0f &&
           mit_cap.tor == 0.0f && mit_cap.vel == 0.0f);
    puts("PASS power-off and RC-offline zero-torque release");
}

int main(void)
{
    TestInitAndHomeMinRate();
    TestHoldAfterStopAndKpRamp();
    TestExitHoldAndSmallFfRecovery();
    TestSpinExitsHold();
    TestWrapGuardAndRelock();
    TestDisableZeroTorque();
    puts("ALL BIG YAW MIT HOLD TESTS PASSED");
    return 0;
}
