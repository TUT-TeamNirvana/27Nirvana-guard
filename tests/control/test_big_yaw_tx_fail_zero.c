/* 小 Yaw CAN 发送失败时大 Yaw MIT 力矩清零保护独立单元测试。
 * 覆盖：
 *   1. 大 Yaw MIT 速度力矩态（set.tor != 0）下小 Yaw CAN TX 返回 HAL_ERROR，
 *      同一周期内 DmMitCtrlChecked 收到全零指令（pos/vel/tor/kp/kd 均为 0）且积分/锁位清零；
 *   2. 大 Yaw MIT 位置锁死态（mit_hold_active == true，set.tor != 0）下小 Yaw CAN TX 失败，
 *      同一周期内下发全零指令且退出锁位；
 *   3. 正常大 Yaw 回零（BIG_YAW_HOME_CENTER，motor_tx == HAL_OK）期间，ResetControl 不清空
 *      mit_vel_iout，保证破静摩擦积分正常累积；但回零期间若小 Yaw CAN TX 失败仍立即零力矩。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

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
static HAL_StatusTypeDef mock_small_tx_status = HAL_OK;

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
    return mock_small_tx_status;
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
    mock_small_tx_status = HAL_OK;
    memset(&mit_cap, 0, sizeof(mit_cap));

    GimbalInit();
    for (int i = 0; i < 20; ++i) StepGimbal(10U);
    assert(double_yaw.active && big_yaw.debug.ready);
}

static void TestZeroMitTorqueOnSmallYawTxFailInVelMode(void)
{
    ResetToReady();
    /* 制造约 +20 deg 小 Yaw 偏角，驱动大 Yaw MIT 速度态产生明显非零力矩与积分。 */
    const int32_t delta_ecd = (int32_t)(0.35f / DOUBLE_YAW_ECD_TO_RAD);
    mock_small_ecd = (uint16_t)((DOUBLE_YAW_SMALL_MID_ECD + delta_ecd) & 8191);
    for (int i = 0; i < 40; ++i) StepGimbal(10U);
    assert(fabsf(mit_cap.tor) > 0.5f);
    assert(mit_cap.kd > 0.0f);
    assert(fabsf(big_yaw.mit_vel_iout) > 0.1f);

    /* 注入小 Yaw CAN TX 失败：本周期大 Yaw 下发的 MIT 力矩与阻尼必须立即归零。 */
    mock_small_tx_status = HAL_ERROR;
    const int prev_count = mit_cap.count;
    StepGimbal(10U);
    assert(mit_cap.count == prev_count + 1);
    assert(mit_cap.pos == 0.0f);
    assert(mit_cap.vel == 0.0f);
    assert(mit_cap.tor == 0.0f);
    assert(mit_cap.kp == 0.0f);
    assert(mit_cap.kd == 0.0f);
    assert(big_yaw.mit_vel_iout == 0.0f);
    assert(!big_yaw.mit_hold_active);
    assert(!big_yaw.debug.armed);
}

static void TestZeroMitTorqueOnSmallYawTxFailInHoldMode(void)
{
    ResetToReady();
    /* 在死区内进入 MIT 位置锁死态，再给微小外力扰动产生非零锁位力矩。 */
    for (int i = 0; i < 25; ++i) StepGimbal(10U);
    assert(big_yaw.mit_hold_active);
    mock_dm_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD + 0.05f;
    StepGimbal(10U);
    assert(big_yaw.mit_hold_active);
    assert(fabsf(mit_cap.tor) > 0.5f);
    assert(mit_cap.kd == BIG_YAW_MIT_HOLD_KD);

    /* 注入小 Yaw CAN TX 失败：立即退锁并发送全零 MIT 控制帧。 */
    mock_small_tx_status = HAL_ERROR;
    const int prev_count = mit_cap.count;
    StepGimbal(10U);
    assert(mit_cap.count == prev_count + 1);
    assert(mit_cap.vel == 0.0f);
    assert(mit_cap.tor == 0.0f);
    assert(mit_cap.kd == 0.0f);
    assert(!big_yaw.mit_hold_active);
    assert(big_yaw.mit_kp == 0.0f);
}

static void TestHomingIntegralPreservedWhenTxOkAndZeroedWhenTxFail(void)
{
    sim_tick = 1000U;
    mock_rc_online = true;
    mock_dm_offline = false;
    mock_dm_state = DM_STATE_ENABLE;
    /* 偏离零位 0.5 rad，使大 Yaw 处于 BIG_YAW_HOME_CENTER 且模拟静摩擦堵转。 */
    mock_dm_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD + 0.5f;
    mock_dm_vel = 0.0f;
    mock_small_ecd = DOUBLE_YAW_SMALL_MID_ECD;
    mock_chassis_rate = 0.0f;
    mock_feedback_flags = BIG_YAW_RATE_VALID;
    mock_status_flags = BOARD_REFEREE_ONLINE | BOARD_GIMBAL_POWER_ALLOWED;
    mock_peer_online = true;
    mock_small_tx_status = HAL_OK;
    memset(&mit_cap, 0, sizeof(mit_cap));

    GimbalInit();
    for (int i = 0; i < 30; ++i) StepGimbal(10U);
    assert(big_yaw.debug.home_state == BIG_YAW_HOME_CENTER);
    /* 正常回零期间 ResetControl 不应清零 mit_vel_iout，积分应持续累积以破静摩擦。 */
    assert(fabsf(big_yaw.mit_vel_iout) > 0.2f);
    assert(fabsf(mit_cap.tor) > 0.2f);

    /* 回零期间若小 Yaw CAN TX 失败，同一周期仍必须立即清零大 Yaw 输出。 */
    mock_small_tx_status = HAL_ERROR;
    StepGimbal(10U);
    assert(mit_cap.vel == 0.0f);
    assert(mit_cap.tor == 0.0f);
    assert(mit_cap.kd == 0.0f);
    assert(big_yaw.mit_vel_iout == 0.0f);
}

int main(void)
{
    assert(BIG_YAW_USE_MIT == 1);
    TestZeroMitTorqueOnSmallYawTxFailInVelMode();
    TestZeroMitTorqueOnSmallYawTxFailInHoldMode();
    TestHomingIntegralPreservedWhenTxOkAndZeroedWhenTxFail();
    printf("big_yaw_tx_fail_zero tests passed\n");
    return 0;
}
