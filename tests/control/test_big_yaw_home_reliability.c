/* 大 Yaw 上电回零抗静摩擦与 CAN2 瞬时 HAL_BUSY 容错单元测试（独立新建，不动既有测试与主干）。
 * 覆盖：
 *   1. +3.5°、-4.5°（位于原 3° 软死区边缘，极易被 0.22 rad/s 静摩擦卡停）能平滑加速到 0.30 rad/s、
 *      突破静摩擦进入 <= 3° 容差并稳定进入 BIG_YAW_HOME_READY；
 *   2. 179° 大角度回零从远端平滑加速/减速并稳定完成；
 *   3. 回零期间连续 1~4 拍 CAN2 HAL_BUSY 不打断回零、不归零速度斜坡；连续 5 拍 HAL_BUSY 才置 home_fault=3 并复位回零。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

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
static HAL_StatusTypeDef mock_dm_tx_status = HAL_OK;

uint32_t HAL_GetTick(void) { return sim_tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }
bool RC_ReadSnapshot(RC_ctrl_t *out)
{
    memset(out, 0, sizeof(*out));
    out->rc.s[RC_SW_LEFT] = left_switch;
    out->rc.s[RC_SW_RIGHT] = right_switch;
    out->rc.ch[DOUBLE_YAW_RC_CHANNEL] = yaw_stick;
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
HAL_StatusTypeDef DmSpeedCtrlChecked(Motor_s *motor) { (void)motor; return mock_dm_tx_status; }
HAL_StatusTypeDef DmEnableChecked(Motor_s *motor) { (void)motor; return mock_dm_tx_status; }
HAL_StatusTypeDef DmDisableChecked(Motor_s *motor) { (void)motor; return mock_dm_tx_status; }
HAL_StatusTypeDef DmClearErrChecked(Motor_s *motor) { (void)motor; return mock_dm_tx_status; }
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

static void RunBigYawHomeWithStiction(float init_rel_deg)
{
    sim_tick = 1000U;
    mock_rc_online = true;
    mock_dm_offline = false;
    mock_dm_state = DM_STATE_ENABLE;
    mock_dm_tx_status = HAL_OK;

    float rel_rad = init_rel_deg * (DOUBLE_YAW_PI / 180.0f);
    float motor_vel = 0.0f;
    mock_dm_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD + BIG_YAW_MOTOR_SIGN * rel_rad;
    mock_dm_vel = 0.0f;

    memset(&double_yaw, 0, sizeof(double_yaw));
    double_yaw.dt = 0.002f;
    double_yaw.now = sim_tick;
    double_yaw.timing_ok = true;
    double_yaw.rc_online = true;
    double_yaw.home_state = DOUBLE_YAW_HOME_READY;
    BigYawLocalInit(sim_tick);

    const float dt = 0.002f;
    const float motor_tau_s = 0.04f;
    const float stiction_vel = 0.22f; /* 模拟 DM4310 0.2~0.3 rad/s 以下静摩擦死区 */

    int settled_k = -1;
    for (int k = 0; k < 5000; ++k) {
        sim_tick += 2U;
        double_yaw.now = sim_tick;
        mock_dm_pos = remainderf(
            BIG_YAW_MECHANICAL_ZERO_XOUT_RAD + BIG_YAW_MOTOR_SIGN * rel_rad,
            DM_P_MAX - DM_P_MIN);
        mock_dm_vel = motor_vel;

        BigYawLocalObserve(sim_tick);
        BigYawLocalUpdateHome(sim_tick);
        GimbalConsole();
        BigYawLocalSendCmd(sim_tick);

        const float cmd_motor = big_yaw.motor.set.vel;
        if (fabsf(cmd_motor) < stiction_vel && fabsf(motor_vel) < 0.05f) {
            motor_vel = 0.0f;
        } else {
            motor_vel += (dt / (motor_tau_s + dt)) * (cmd_motor - motor_vel);
            if (fabsf(cmd_motor) < 0.05f && fabsf(motor_vel) < 0.08f) {
                motor_vel = 0.0f;
            }
        }
        rel_rad = WrapAngle(rel_rad + BIG_YAW_MOTOR_SIGN * motor_vel * dt);

        if (big_yaw.debug.home_state == BIG_YAW_HOME_READY) {
            settled_k = k;
            break;
        }
        assert(big_yaw.debug.home_state != BIG_YAW_HOME_ERROR);
    }

    assert(settled_k >= 0);
    assert(fabsf(big_yaw.debug.relative_angle_rad) <= BIG_YAW_HOME_TOLERANCE_RAD + 1e-4f);
    printf("PASS stiction homing from %+6.1f deg -> READY in %4d ms (final_err=%.2f deg)\n",
           init_rel_deg, settled_k * 2,
           big_yaw.debug.relative_angle_rad * 57.29578f);
}

static void TestTransientCanBusyToleranceDuringHoming(void)
{
    sim_tick = 2000U;
    mock_rc_online = true;
    mock_dm_offline = false;
    mock_dm_state = DM_STATE_ENABLE;
    mock_dm_pos = BIG_YAW_MECHANICAL_ZERO_XOUT_RAD + BIG_YAW_MOTOR_SIGN * (-0.8f);
    mock_dm_vel = 0.0f;
    mock_dm_tx_status = HAL_OK;

    memset(&double_yaw, 0, sizeof(double_yaw));
    double_yaw.dt = 0.002f;
    double_yaw.now = sim_tick;
    double_yaw.timing_ok = true;
    double_yaw.rc_online = true;
    double_yaw.home_state = DOUBLE_YAW_HOME_READY;
    BigYawLocalInit(sim_tick);

    for (int k = 0; k < 40; ++k) {
        sim_tick += 2U;
        double_yaw.now = sim_tick;
        BigYawLocalObserve(sim_tick);
        BigYawLocalUpdateHome(sim_tick);
        GimbalConsole();
        BigYawLocalSendCmd(sim_tick);
    }
    assert(big_yaw.debug.home_state == BIG_YAW_HOME_CENTER);
    const float ramp_before = big_yaw.ctrl.last_rate_cmd_rad_s;
    assert(ramp_before > 0.5f);

    /* 连续 4 拍 HAL_BUSY（< 5 拍阈值）：绝不打断回零，也不重置斜坡 */
    mock_dm_tx_status = HAL_BUSY;
    for (int k = 0; k < 4; ++k) {
        sim_tick += 2U;
        double_yaw.now = sim_tick;
        BigYawLocalObserve(sim_tick);
        GimbalConsole();
        BigYawLocalSendCmd(sim_tick);
        assert(big_yaw.debug.home_state == BIG_YAW_HOME_CENTER);
        assert(big_yaw.debug.home_fault == 0U);
        assert(big_yaw.ctrl.last_rate_cmd_rad_s >= ramp_before);
    }
    assert(big_yaw.debug.tx_fail_count == 4U);

    /* 恢复 1 拍 HAL_OK：连续失败计数清零 */
    mock_dm_tx_status = HAL_OK;
    sim_tick += 2U;
    double_yaw.now = sim_tick;
    BigYawLocalObserve(sim_tick);
    GimbalConsole();
    BigYawLocalSendCmd(sim_tick);
    assert(big_yaw.home_tx_fail_streak == 0U);

    /* 再连续 5 拍 HAL_BUSY（>= 5 拍阈值）：触发 home_fault=3 并退回 WAIT */
    mock_dm_tx_status = HAL_BUSY;
    for (int k = 0; k < 5; ++k) {
        sim_tick += 2U;
        double_yaw.now = sim_tick;
        BigYawLocalObserve(sim_tick);
        GimbalConsole();
        BigYawLocalSendCmd(sim_tick);
    }
    assert(big_yaw.debug.home_state == BIG_YAW_HOME_WAIT);
    assert(big_yaw.debug.home_fault == 3U);
    assert(big_yaw.ctrl.last_rate_cmd_rad_s == 0.0f);
    printf("PASS homing CAN2 HAL_BUSY tolerance (4 allowed, 5 -> home_fault=3)\n");
}

int main(void)
{
    RunBigYawHomeWithStiction(3.5f);
    RunBigYawHomeWithStiction(-4.5f);
    RunBigYawHomeWithStiction(179.0f);
    TestTransientCanBusyToleranceDuringHoming();
    puts("ALL BIG YAW HOME RELIABILITY TESTS PASSED");
    return 0;
}
