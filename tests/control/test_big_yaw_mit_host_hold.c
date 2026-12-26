/* 大 Yaw 上板单圈 MIT 位置锁死（驱动器侧 kp 恒为 0，免疫 ±4π 多圈退绕）独立单元测试。
 * 覆盖：
 *   1. 全工况驱动器 kp == 0，近 ±4π 边界照常无冲击锁位且首拍 set.tor == 0；
 *   2. 跨 ±π 边界 WrapAngle 连续恢复力矩与方向正确性、±BIG_YAW_MIT_HOLD_TOR_MAX 钳位；
 *   3. 异常大跳变重锁清刚度与小陀螺退锁切回 FF+KI 速度力矩；
 *   4. 断电 / 遥控离线零力矩泄力。 */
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
    /* 核心铁律：驱动器侧 kp 永远必须为 0，彻底规避 DM4310 ±4π 多圈退绕暴踹 */
    assert(kp == 0.0f);
    assert(isfinite(motor->set.pos) && isfinite(motor->set.vel) && isfinite(motor->set.tor));
    assert(isfinite(kd) && kd >= DM_KD_MIN && kd <= DM_KD_MAX);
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

static void TestZeroDriverKpAndNear4PiHold(void)
{
    ResetToReady();
    /* 先唤醒退出锁位，再跳到近 +4π 边界（原方案禁锁区）静止进死区 */
    mock_small_ecd = (uint16_t)(DOUBLE_YAW_SMALL_MID_ECD + 273);
    for (int i = 0; i < 60; ++i) StepGimbal(2U);
    mock_dm_pos = DM_P_MAX - 0.05f;
    mock_dm_vel = 0.0f;
    mock_small_ecd = DOUBLE_YAW_SMALL_MID_ECD;
    int wait_hold = 0;
    while (!big_yaw.debug.mit_pos_hold && wait_hold < 100) {
        StepGimbal(2U);
        wait_hold++;
    }
    assert(big_yaw.debug.mit_pos_hold);
    assert(mit_cap.kp == 0.0f && mit_cap.pos == 0.0f && mit_cap.vel == 0.0f);
    assert(fabsf(mit_cap.tor) < 1e-6f);
    assert(fabsf(mit_cap.kd - BIG_YAW_MIT_HOLD_KD) < 1e-6f);

    for (int i = 0; i < 60; ++i) StepGimbal(2U);
    assert(fabsf(big_yaw.debug.mit_kp - BIG_YAW_MIT_HOLD_KP) < 1e-4f);
    assert(mit_cap.kp == 0.0f);
    assert(fabsf(mit_cap.tor) < 1e-6f);
    printf("PASS driver kp=0 and near +/-4pi hold: host_kp=%.1f, tor=%.3f\n",
           big_yaw.debug.mit_kp, mit_cap.tor);
}

static void TestWrapPiContinuousRestoreAndClamp(void)
{
    ResetToReady();
    /* 让 relative_angle_rad ≈ -3.10 rad（靠近 -π），锁满刚度 */
    const float target_rel = -3.10f;
    mock_dm_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD + BIG_YAW_MOTOR_SIGN * target_rel;
    mock_dm_vel = 0.0f;
    StepGimbal(2U);
    /* 大偏差重锁并拉满刚度 */
    for (int i = 0; i < 60; ++i) StepGimbal(2U);
    assert(big_yaw.debug.mit_pos_hold);
    assert(fabsf(big_yaw.debug.mit_kp - BIG_YAW_MIT_HOLD_KP) < 1e-4f);

    /* 电机偏移跨过 -π 到 +3.12 rad（实际偏差仅 -0.063 rad，不得发生 2π 跳变） */
    const float moved_rel = 3.12f;
    const float moved_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD + BIG_YAW_MOTOR_SIGN * moved_rel;
    const float hold_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD + BIG_YAW_MOTOR_SIGN * target_rel;
    mock_dm_pos = moved_pos;
    StepGimbal(2U);
    const float actual_err = WrapAngle(target_rel - moved_rel);
    const float expected_tor = BIG_YAW_MOTOR_SIGN * BIG_YAW_MIT_HOLD_KP * actual_err;
    assert(fabsf(mit_cap.tor - expected_tor) < 0.02f);
    /* 恢复力矩方向必须把电机拉回锁位（与 Wrap(moved_pos - hold_pos) 反号） */
    assert(mit_cap.tor * WrapAngle(moved_pos - hold_pos) < 0.0f);
    printf("PASS wrap-pi continuous restore torque: err=%.3f rad, tor=%.3f N*m\n",
           actual_err, mit_cap.tor);

    /* 偏差 0.35 rad（< 0.50 重锁门限）：输出钳位在 ±BIG_YAW_MIT_HOLD_TOR_MAX */
    mock_dm_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD + BIG_YAW_MOTOR_SIGN * (target_rel + 0.35f);
    StepGimbal(2U);
    assert(fabsf(fabsf(mit_cap.tor) - BIG_YAW_MIT_HOLD_TOR_MAX) < 1e-4f);
    printf("PASS hold torque clamp: tor=%.3f N*m\n", mit_cap.tor);
}

static void TestRelockAndSpinExit(void)
{
    ResetToReady();
    mock_dm_pos = 1.0f;
    mock_dm_vel = 0.0f;
    for (int i = 0; i < 60; ++i) StepGimbal(2U);
    assert(big_yaw.debug.mit_pos_hold && fabsf(big_yaw.debug.mit_kp - BIG_YAW_MIT_HOLD_KP) < 1e-4f);

    /* 偏差 0.80 rad (> 0.50 重锁门限)：立刻重锁当前位置、清零 host kp 并输出 tor=0 */
    mock_dm_pos = 1.80f;
    StepGimbal(2U);
    assert(big_yaw.debug.mit_pos_hold);
    assert(big_yaw.debug.mit_kp < BIG_YAW_MIT_HOLD_KP * 0.2f);
    assert(fabsf(mit_cap.tor) < 1e-6f);

    /* 小陀螺 6.0 rad/s：立刻退锁并输出同向 FF+KI 驱动力矩 */
    mock_chassis_rate = 6.0f;
    double_yaw.navigation.mode = BOARD_MODE_SPIN;
    for (int i = 0; i < 150; ++i) StepGimbal(2U);
    assert(!big_yaw.debug.mit_pos_hold);
    assert(mit_cap.kp == 0.0f);
    assert(fabsf(mit_cap.tor) > 2.0f && mit_cap.tor * mit_cap.vel > 0.0f);
    printf("PASS relock and spin exit: vel_cmd=%.2f rad/s, tor=%.2f N*m\n",
           mit_cap.vel, mit_cap.tor);
}

static void TestPowerOffZeroTorque(void)
{
    ResetToReady();
    mock_dm_pos = 1.50f;
    mock_dm_vel = 0.0f;
    for (int i = 0; i < 60; ++i) StepGimbal(2U);
    assert(big_yaw.debug.mit_pos_hold);

    mock_status_flags = BOARD_REFEREE_ONLINE;
    StepGimbal(2U);
    assert(!big_yaw.debug.mit_pos_hold && big_yaw.mit_vel_iout == 0.0f);
    assert(mit_cap.kp == 0.0f && mit_cap.kd == 0.0f &&
           mit_cap.tor == 0.0f && mit_cap.vel == 0.0f);

    mock_status_flags = BOARD_REFEREE_ONLINE | BOARD_GIMBAL_POWER_ALLOWED;
    for (int i = 0; i < 60; ++i) StepGimbal(2U);
    mock_rc_online = false;
    StepGimbal(2U);
    assert(!big_yaw.debug.mit_pos_hold && big_yaw.mit_vel_iout == 0.0f);
    assert(mit_cap.kp == 0.0f && mit_cap.kd == 0.0f &&
           mit_cap.tor == 0.0f && mit_cap.vel == 0.0f);
    puts("PASS power-off and RC-offline zero-torque release");
}

int main(void)
{
    TestZeroDriverKpAndNear4PiHold();
    TestWrapPiContinuousRestoreAndClamp();
    TestRelockAndSpinExit();
    TestPowerOffZeroTorque();
    puts("ALL BIG YAW MIT HOST HOLD TESTS PASSED");
    return 0;
}
