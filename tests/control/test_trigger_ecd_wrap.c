/* M2006 拨弹盘编码器多圈回绕（±π 跨圈连续性）独立单元测试。
 * 覆盖：
 *   1. 正转与反转跨越 >2 整圈输出轴（72+ 电机圈），每拍 trigger_angle 经 theta_format 后
 *      无 10.0° 跳变，且 ecd_count 严格维持在 [-FULL_COUNT, FULL_COUNT - 1]（完整 36 圈）；
 *   2. 退弹（SHOOT_JAM_BACKOFF）跨越 ±π 边界时，退弹行程按真实角度连续累计，不提前结束或过冲；
 *   3. 拨弹盘卡死在 ±π（ecd 0 <-> 8191）边界并伴随 ±1 ecd 抖动时，不会误触发位移清零，
 *      满确认时长后可靠进入退弹。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define SHOOT_DIAG_LOG 0
#include "hardware.h"
#include "../../application/shoot/shoot_fric_trigger.c"

static bool referee_valid = true, peer_online = true;
static BoardRefereeState_t referee = {.shooter_heat_limit = 240.0f, .shooter_heat = 0.0f};
static RC_ctrl_t rc;
static uint32_t tick = 1000U;
static uint16_t mock_trigger_ecd = 0U;
static fp32 mock_trigger_vel = 0.0f;
static fp32 mock_trigger_curr = 0.0f;

uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }
uint8_t toe_is_error(uint8_t index) { (void)index; return 0U; }
bool BoardLinkPeerOnline(void) { return peer_online; }
bool BoardLinkGetRefereeState(BoardRefereeState_t *out)
{
    *out = referee;
    return referee_valid;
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
float PID_calc(pid_type_def *pid, float measure, float target)
{
    (void)pid;
    return target - measure;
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
    motor->offline = false;
    if (motor == &SHOOT.trigger_motor) {
        motor->fdb.ecd = mock_trigger_ecd;
        motor->fdb.vel = mock_trigger_vel;
        motor->fdb.curr = mock_trigger_curr;
    } else if (motor == &SHOOT.fric_motor[0]) {
        motor->fdb.vel = FRIC_R_SPEED;
    } else if (motor == &SHOOT.fric_motor[1]) {
        motor->fdb.vel = FRIC_L_SPEED;
    }
}
void CanCmdDjiMotor(uint8_t can, uint16_t std_id, int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    (void)can; (void)std_id; (void)m1; (void)m2; (void)m3; (void)m4;
}
void DmEnable(Motor_s *motor) { (void)motor; }
void DmMitCtrlVelocity(Motor_s *motor, float kd) { (void)motor; (void)kd; }
bool RC_ReadSnapshot(RC_ctrl_t *out)
{
    *out = rc;
    return true;
}
const RC_ctrl_t *get_remote_control_point(void) { return &rc; }
bool GetScCmdFire(void) { return false; }
#if PC_LINK_ENABLE
void PcUsbRead(PcUsbSnapshot *out) { if (out != NULL) memset(out, 0, sizeof(*out)); }
#endif
float theta_format(float value) { return remainderf(value, 2.0f * SHOOT_PI); }
bool GimbalVisionFireAllowed(void) { return true; }

static void ResetShooter(void)
{
    memset(&SHOOT, 0, sizeof(SHOOT));
    SHOOT.config.bullet_num = BULLET_NUM;
    SHOOT.config.trigger_external_ratio = TRIGGER_REDUCTION_RATIO;
    SHOOT.config.trigger_motor_ratio = TRIGGER_MOTOR_REDUCTION_RATIO;
    SHOOT.config.fric_ready_speed = FRIC_SPEED_LIMIT;
    SHOOT.config.single_tolerance = 0.01f;
    memset(&rc, 0, sizeof(rc));
    rc.rc.s[SHOOT_MODE_CHANNEL] = RC_SW_UP;
    tick = 1000U;
    mock_trigger_ecd = 0U;
    mock_trigger_vel = 0.0f;
    mock_trigger_curr = 0.0f;
    ShootInit();
}

static void TestContinuousWrapForwardAndBackward(void)
{
    ResetShooter();
    const int32_t step = 256;
    const fp32 expected_step_rad = (fp32)step * MOTOR_ECD_TO_ANGLE;
    int64_t pos_counts = 0;

    mock_trigger_ecd = 0U;
    ShootObserver();
    fp32 prev_angle = SHOOT.feedback.trigger_angle;
    int forward_wraps = 0;
    int backward_wraps = 0;

    /* 正转 80 电机圈（>2 整圈输出轴），检查每次跨圈无 10° 跳变。 */
    const int total_steps = (80 * 8192) / step;
    for (int i = 0; i < total_steps; ++i) {
        const int16_t prev_ecd_count = SHOOT.runtime.ecd_count;
        pos_counts += step;
        mock_trigger_ecd = (uint16_t)(pos_counts & 8191);
        ShootObserver();

        assert(SHOOT.runtime.ecd_count >= -FULL_COUNT &&
               SHOOT.runtime.ecd_count < FULL_COUNT);
        assert(SHOOT.feedback.trigger_angle >= -SHOOT_PI - 1e-4f &&
               SHOOT.feedback.trigger_angle <= SHOOT_PI + 1e-4f);

        const fp32 d_angle = theta_format(SHOOT.feedback.trigger_angle - prev_angle);
        assert(fabsf(d_angle - expected_step_rad) < 1e-4f);
        if (prev_ecd_count == FULL_COUNT - 1 && SHOOT.runtime.ecd_count == -FULL_COUNT) {
            forward_wraps++;
        }
        prev_angle = SHOOT.feedback.trigger_angle;
    }
    assert(forward_wraps >= 2);

    /* 反转 80 电机圈，同样检查每次跨圈连续无跳变。 */
    for (int i = 0; i < total_steps; ++i) {
        const int16_t prev_ecd_count = SHOOT.runtime.ecd_count;
        pos_counts -= step;
        mock_trigger_ecd = (uint16_t)(pos_counts & 8191);
        ShootObserver();

        assert(SHOOT.runtime.ecd_count >= -FULL_COUNT &&
               SHOOT.runtime.ecd_count < FULL_COUNT);
        assert(SHOOT.feedback.trigger_angle >= -SHOOT_PI - 1e-4f &&
               SHOOT.feedback.trigger_angle <= SHOOT_PI + 1e-4f);

        const fp32 d_angle = theta_format(SHOOT.feedback.trigger_angle - prev_angle);
        assert(fabsf(d_angle + expected_step_rad) < 1e-4f);
        if (prev_ecd_count == -FULL_COUNT && SHOOT.runtime.ecd_count == FULL_COUNT - 1) {
            backward_wraps++;
        }
        prev_angle = SHOOT.feedback.trigger_angle;
    }
    assert(backward_wraps >= 2);
}

static void TestBackoffAndJamAcrossWrapBoundary(void)
{
    ResetShooter();
    ShootEnable(true);
    ShootArm(true);
    ShootRequestContinuous(true);

    /* 把拨弹盘定位到 -π 边界（ecd_count = -FULL_COUNT, ecd = 0）。 */
    mock_trigger_ecd = 0U;
    ShootObserver();
    SHOOT.runtime.ecd_count = -FULL_COUNT;
    SHOOT.runtime.last_ecd = 0;
    SHOOT.feedback.trigger_angle =
        (SHOOT.runtime.ecd_count * (ECD_RANGE + 1) + 0) * MOTOR_ECD_TO_ANGLE;

    /* 起步进入 LOAD_CONTINUOUS 并超过宽限期。 */
    mock_trigger_vel = 0.0f;
    mock_trigger_curr = SHOOT_JAM_LOAD_RAW + 500.0f;
    ShootHandleException();
    ShootReference();
    ShootConsole();
    assert(SHOOT.runtime.mode == LOAD_CONTINUOUS);

    tick += SHOOT_JAM_START_GRACE_MS;
    /* 在 0 <-> 8191 边界 ±1 ecd 抖动持续 SHOOT_JAM_CONFIRM_MS，不能被误判为“在推进”。 */
    for (uint32_t elapsed = 0U; elapsed <= SHOOT_JAM_CONFIRM_MS; elapsed += 10U) {
        mock_trigger_ecd = (elapsed / 10U) % 2U == 0U ? 0U : 8191U;
        ShootObserver();
        ShootHandleException();
        ShootReference();
        ShootConsole();
        if (SHOOT.runtime.jam_state == SHOOT_JAM_BACKOFF) break;
        tick += 10U;
    }
    assert(SHOOT.runtime.jam_state == SHOOT_JAM_BACKOFF);

    /* 反转退弹 1 格（36° = 3.6 电机圈 = 29491.2 ecd），跨越 -π -> +π 边界。
     * 退到一半（18°）时绝不能提前结束；退满 36° 才进入 SHOOT_JAM_SETTLING。 */
    int64_t pos_counts = (int64_t)mock_trigger_ecd;
    const int32_t backoff_step = 256;
    int32_t moved_counts = 0;
    const int32_t half_slot_counts = (int32_t)((SHOOT_JAM_BACKOFF_ANGLE_RAD * 0.5f) / MOTOR_ECD_TO_ANGLE);
    const int32_t full_slot_counts = (int32_t)((SHOOT_JAM_BACKOFF_ANGLE_RAD - SHOOT_JAM_BACKOFF_TOLERANCE) / MOTOR_ECD_TO_ANGLE);

    while (moved_counts < half_slot_counts) {
        tick += 1U;
        pos_counts -= backoff_step;
        moved_counts += backoff_step;
        mock_trigger_ecd = (uint16_t)(pos_counts & 8191);
        ShootObserver();
        ShootHandleException();
        assert(SHOOT.runtime.jam_state == SHOOT_JAM_BACKOFF);
    }

    while (SHOOT.runtime.jam_state == SHOOT_JAM_BACKOFF && moved_counts < full_slot_counts + 2048) {
        tick += 1U;
        pos_counts -= backoff_step;
        moved_counts += backoff_step;
        mock_trigger_ecd = (uint16_t)(pos_counts & 8191);
        ShootObserver();
        ShootHandleException();
    }
    assert(SHOOT.runtime.jam_state == SHOOT_JAM_SETTLING);
    assert(moved_counts >= full_slot_counts - backoff_step);
    assert(moved_counts <= full_slot_counts + 2 * backoff_step);
}

int main(void)
{
    TestContinuousWrapForwardAndBackward();
    TestBackoffAndJamAcrossWrapBoundary();
    printf("trigger_ecd_wrap tests passed\n");
    return 0;
}
