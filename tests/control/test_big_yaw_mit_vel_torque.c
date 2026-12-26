/* 大 Yaw MIT 速度态软件 PI 力矩前馈（破静摩擦 + 小陀螺跟速 + 死区清积分）独立单元测试。
 * 覆盖：
 *   1. -18° 静摩擦堵转下 set.tor 随积分爬升破冰，且严格钳位在 ±VEL_TOR_MAX 与 ±IOUT_MAX；
 *   2. 小陀螺高速底盘转动（6.0 rad/s）时立刻退锁并输出同向大额力矩（>2.0 N·m）；
 *   3. 回到死区刹车与锁位阶段均立刻清零 mit_vel_iout 与 set.tor；
 *   4. 断电 / NaN 速度反馈下积分与力矩归零且所有下发量有限。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

static uint32_t sim_tick = 1000U;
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
    float pos, vel, tor, kp, kd;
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
    assert(motor != NULL && motor->mode == DM_MODE_MIT);
    assert(isfinite(motor->set.pos) && isfinite(motor->set.vel) && isfinite(motor->set.tor));
    assert(isfinite(kp) && isfinite(kd));
    assert(motor->set.tor >= -BIG_YAW_MIT_VEL_TOR_MAX - 1e-5f &&
           motor->set.tor <= BIG_YAW_MIT_VEL_TOR_MAX + 1e-5f);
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
    for (int i = 0; i < 20; ++i) StepGimbal(10U);
    assert(double_yaw.active && big_yaw.debug.ready);
}

static void TestStictionBreakawayAndClamps(void)
{
    ResetToReady();
    /* 模拟 -18° 小 Yaw 偏角且大 Yaw 被静摩擦卡在 0 速（8192 counts / 360 * 18 ≈ 410） */
    mock_small_ecd = (uint16_t)(DOUBLE_YAW_SMALL_MID_ECD - 410);
    mock_dm_vel = 0.0f;
    float max_abs_tor = 0.0f;
    for (int i = 0; i < 600; ++i) {
        StepGimbal(2U);
        assert(fabsf(big_yaw.mit_vel_iout) <= BIG_YAW_MIT_VEL_TOR_IOUT_MAX + 1e-5f);
        assert(fabsf(mit_cap.tor) <= BIG_YAW_MIT_VEL_TOR_MAX + 1e-5f);
        if (fabsf(mit_cap.tor) > max_abs_tor) max_abs_tor = fabsf(mit_cap.tor);
    }
    assert(!big_yaw.debug.mit_pos_hold && mit_cap.kp == 0.0f);
    assert(fabsf(mit_cap.kd - BIG_YAW_MIT_VEL_KD) < 1e-6f);
    assert(max_abs_tor > 1.0f);
    /* 方向必须与 motor_vel 同号 */
    assert(mit_cap.tor * mit_cap.vel > 0.0f);

    /* 验证 Kp_v = 0：单拍 fdb.vel 突变 5 rad/s 不得导致 set.tor 产生比例阶跃（仅允许极小积分变化） */
    assert(BIG_YAW_MIT_VEL_TOR_KP == 0.0f);
    const float tor_before = mit_cap.tor;
    mock_dm_vel = 5.0f;
    StepGimbal(2U);
    assert(fabsf(mit_cap.tor - tor_before) < 0.05f);
    mock_dm_vel = 0.0f;
    printf("PASS stiction breakaway torque (no Kp_v jump): max |tor|=%.2f N*m, iout=%.2f N*m\n",
           max_abs_tor, big_yaw.mit_vel_iout);
}

static void TestSpinFollowTorque(void)
{
    ResetToReady();
    mock_dm_pos = 1.50f;
    mock_dm_vel = 0.0f;
    for (int i = 0; i < 50; ++i) StepGimbal(2U);
    assert(big_yaw.debug.mit_pos_hold);

    /* 小陀螺 6.0 rad/s 且大 Yaw 滞后在 0 速：必须退锁并输出 > 2.0 N·m 同向驱动力矩 */
    mock_chassis_rate = 6.0f;
    double_yaw.navigation.mode = BOARD_MODE_SPIN;
    for (int i = 0; i < 150; ++i) {
        StepGimbal(2U);
    }
    assert(!big_yaw.debug.mit_pos_hold);
    assert(mit_cap.kp == 0.0f);
    assert(fabsf(mit_cap.tor) > 2.0f);
    assert(mit_cap.tor * mit_cap.vel > 0.0f);
    printf("PASS spin follow torque: vel_cmd=%.2f rad/s, tor=%.2f N*m\n",
           mit_cap.vel, mit_cap.tor);
}

static void TestDeadbandClearsIntegralAndTorque(void)
{
    ResetToReady();
    /* 先在 -18° 追随态累积积分 */
    mock_small_ecd = (uint16_t)(DOUBLE_YAW_SMALL_MID_ECD - 410);
    mock_dm_vel = 0.0f;
    for (int i = 0; i < 300; ++i) StepGimbal(2U);
    assert(fabsf(big_yaw.mit_vel_iout) > 0.5f && fabsf(mit_cap.tor) > 0.5f);

    /* 回到死区但仍带余速 0.40 rad/s（刹车态）：立刻清积分和力矩 */
    mock_small_ecd = DOUBLE_YAW_SMALL_MID_ECD;
    mock_dm_vel = 0.40f;
    bool saw_brake_clear = false;
    for (int i = 0; i < 80; ++i) {
        StepGimbal(2U);
        if (big_yaw.debug.follow_hold) {
            assert(big_yaw.mit_vel_iout == 0.0f);
            assert(mit_cap.tor == 0.0f);
            saw_brake_clear = true;
        }
    }
    assert(saw_brake_clear);

    /* 停稳进锁位态：同样保持积分=0、力矩=0 */
    mock_dm_vel = 0.0f;
    for (int i = 0; i < 80; ++i) StepGimbal(2U);
    assert(big_yaw.debug.mit_pos_hold);
    assert(big_yaw.mit_vel_iout == 0.0f && mit_cap.tor == 0.0f);
    puts("PASS deadband braking and MIT hold clear integral and torque");
}

static void TestPowerOffAndNanGuard(void)
{
    ResetToReady();
    mock_small_ecd = (uint16_t)(DOUBLE_YAW_SMALL_MID_ECD - 410);
    mock_dm_vel = 0.0f;
    for (int i = 0; i < 200; ++i) StepGimbal(2U);
    assert(fabsf(big_yaw.mit_vel_iout) > 0.3f);

    /* 1. 断云台 24V：积分与力矩立刻归零 */
    mock_status_flags = BOARD_REFEREE_ONLINE;
    StepGimbal(2U);
    assert(big_yaw.mit_vel_iout == 0.0f);
    assert(mit_cap.kp == 0.0f && mit_cap.kd == 0.0f &&
           mit_cap.tor == 0.0f && mit_cap.vel == 0.0f);

    /* 2. 恢复并累积后注入 NaN 速度反馈：安全清零不输出 NaN */
    mock_status_flags = BOARD_REFEREE_ONLINE | BOARD_GIMBAL_POWER_ALLOWED;
    for (int i = 0; i < 100; ++i) StepGimbal(2U);
    mock_dm_vel = NAN;
    StepGimbal(2U);
    assert(isfinite(big_yaw.mit_vel_iout) && big_yaw.mit_vel_iout == 0.0f);
    assert(isfinite(mit_cap.tor) && mit_cap.tor == 0.0f);
    puts("PASS power-off and NaN vel feedback clear integral and torque");
}

int main(void)
{
    TestStictionBreakawayAndClamps();
    TestSpinFollowTorque();
    TestDeadbandClearsIntegralAndTorque();
    TestPowerOffAndNanGuard();
    puts("ALL BIG YAW MIT VEL TORQUE TESTS PASSED");
    return 0;
}
