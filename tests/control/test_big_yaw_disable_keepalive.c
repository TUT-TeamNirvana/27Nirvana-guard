/* 大 Yaw 失能态保活周期与真掉线检测单元测试（独立新建，不动既有测试与主干）。
 * 覆盖：
 *   1. DM4310 为“发指令才回反馈”的应答机制（反馈超时 10ms + 50ms 在线去抖）。
 *      遥控关闭进入 DM_STATE_DISABLE 后，以 BIG_YAW_STATE_COMMAND_PERIOD_MS(40ms) 发送
 *      DmDisableChecked，连续运行 2000ms 全程保持 motor_online==true 且 offline_count==0；
 *   2. 失能态下若断开电机（不再应答），100ms 内正确判离线且 offline_count==1。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

static uint32_t sim_tick = 1000U;
static uint32_t last_dm_fdb_ms = 1000U;
static bool mock_rc_online = true;
static bool motor_connected = true;
static uint8_t mock_dm_state = DM_STATE_ENABLE;
static int dm_disable_tx_count = 0;

uint32_t HAL_GetTick(void) { return sim_tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }
bool RC_ReadSnapshot(RC_ctrl_t *out)
{
    memset(out, 0, sizeof(*out));
    out->rc.s[RC_SW_LEFT] = RC_SW_DOWN;
    out->rc.s[RC_SW_RIGHT] = RC_SW_MID;
    return mock_rc_online;
}
void PID_init(pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out, fp32 max_iout)
{
    memset(pid, 0, sizeof(*pid));
    pid->mode = mode;
    pid->Kp = PID[0];
    pid->Ki = PID[1];
    pid->Kd = PID[2];
    pid->max_out = max_out;
    pid->max_iout = max_iout;
}
void PID_clear(pid_type_def *pid) { memset(pid, 0, sizeof(*pid)); }
float PID_calc(pid_type_def *pid, float measure, float target) { return pid->Kp * (target - measure); }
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
        motor->offline = (uint32_t)(sim_tick - last_dm_fdb_ms) > MOTOR_STABLE_RUNNING_TIME;
        motor->fdb.state = mock_dm_state;
        motor->fdb.pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD;
        motor->fdb.vel = 0.0f;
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
HAL_StatusTypeDef DmSpeedCtrlChecked(Motor_s *motor)
{
    (void)motor;
    if (motor_connected) last_dm_fdb_ms = sim_tick;
    return HAL_OK;
}
HAL_StatusTypeDef DmEnableChecked(Motor_s *motor)
{
    (void)motor;
    if (motor_connected) {
        mock_dm_state = DM_STATE_ENABLE;
        last_dm_fdb_ms = sim_tick;
    }
    return HAL_OK;
}
HAL_StatusTypeDef DmDisableChecked(Motor_s *motor)
{
    (void)motor;
    dm_disable_tx_count++;
    if (motor_connected) {
        mock_dm_state = DM_STATE_DISABLE;
        last_dm_fdb_ms = sim_tick;
    }
    return HAL_OK;
}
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
void LingzuPitchSetImuTrack(float err, float rate, float tff) { (void)err; (void)rate; (void)tff; }
void LingzuPitchStep(bool en, bool ok, int16_t ch) { (void)en; (void)ok; (void)ch; }
bool BoardLinkGetStatus(BoardControlStatus_t *out) { memset(out, 0, sizeof(*out)); return true; }
bool BoardLinkGetBigYawFeedback(BigYawFeedback_t *out) { memset(out, 0, sizeof(*out)); return true; }
bool BoardLinkGetChassisReadiness(BoardChassisReadiness_t *out)
{
    memset(out, 0, sizeof(*out));
    out->flags = CHASSIS_READY_INITIALIZED | CHASSIS_READY_MOTORS_ONLINE | CHASSIS_READY_IMU;
    return true;
}
void BoardLinkPublishNavigation(const BoardNavigation_t *v) { (void)v; }
float GetImuAngle(uint8_t axis) { (void)axis; return 0.0f; }
float GetImuVelocity(uint8_t axis) { (void)axis; return 0.0f; }
int SEGGER_RTT_printf(unsigned idx, const char *fmt, ...) { (void)idx; (void)fmt; return 0; }

int main(void)
{
    sim_tick = 1000U;
    last_dm_fdb_ms = 1000U;
    mock_rc_online = true;
    motor_connected = true;
    mock_dm_state = DM_STATE_ENABLE;
    dm_disable_tx_count = 0;

    memset(&double_yaw, 0, sizeof(double_yaw));
    double_yaw.dt = 0.002f;
    double_yaw.now = sim_tick;
    double_yaw.timing_ok = true;
    double_yaw.rc_online = true;
    BigYawLocalInit(sim_tick);

    BigYawLocalObserve(sim_tick);
    BigYawLocalSendCmd(sim_tick);
    assert(big_yaw.debug.motor_online && big_yaw.debug.offline_count == 0U);

    /* Case 1: 遥控关闭后进 DM_STATE_DISABLE，跑 1000 拍 (2000ms)，全程不误判离线 */
    mock_rc_online = false;
    double_yaw.rc_online = false;
    for (int k = 0; k < 1000; ++k) {
        sim_tick += 2U;
        double_yaw.now = sim_tick;
        BigYawLocalObserve(sim_tick);
        assert(big_yaw.debug.motor_online);
        assert(big_yaw.debug.offline_count == 0U);
        BigYawLocalSendCmd(sim_tick);
    }
    assert(mock_dm_state == DM_STATE_DISABLE);
    assert(dm_disable_tx_count >= 45);
    printf("PASS Case 1: disabled keepalive over 2000ms (disable_tx=%d, off=%lu)\n",
           dm_disable_tx_count, (unsigned long)big_yaw.debug.offline_count);

    /* Case 2: 失能态下真实断线，<=100ms 内判离线且 offline_count==1 */
    motor_connected = false;
    bool went_offline = false;
    uint32_t disconnect_ms = 0U;
    for (int k = 0; k < 50; ++k) {
        sim_tick += 2U;
        double_yaw.now = sim_tick;
        BigYawLocalObserve(sim_tick);
        BigYawLocalSendCmd(sim_tick);
        if (!big_yaw.debug.motor_online) {
            went_offline = true;
            disconnect_ms = (uint32_t)((k + 1) * 2U);
            break;
        }
    }
    assert(went_offline && disconnect_ms <= 100U);
    assert(big_yaw.debug.offline_count == 1U);
    printf("PASS Case 2: real disconnect in disabled state detected in %lu ms (off=%lu)\n",
           (unsigned long)disconnect_ms, (unsigned long)big_yaw.debug.offline_count);

    puts("ALL BIG YAW DISABLE KEEPALIVE TESTS PASSED");
    return 0;
}
