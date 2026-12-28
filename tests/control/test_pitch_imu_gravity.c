/* 使用真实 IMU 发布/时效判断和 EL05 运控编码，只替代时钟、中断和 CAN 外设。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "hardware.h"
#include "IMU.h"
#include "../../application/robot_cmd/CAN_cmd_lingzu.c"

static CAN_Regs regs;
CAN_HandleTypeDef hcan1 = {&regs}, hcan2 = {&regs};
static uint32_t tick;
static float last_torque;
static unsigned frames;
uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return 0; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }
int SEGGER_RTT_printf(unsigned channel, const char *format, ...)
{
    (void)channel; (void)format; return 0;
}
HAL_StatusTypeDef CAN_SendTxMessage(CanCtrlData_s *packet)
{
    assert((packet->tx_header.ExtId >> 24) == 1);
    const uint16_t raw = (uint16_t)(packet->tx_header.ExtId >> 8);
    last_torque = raw * (12.0f / 65535.0f) - 6.0f;
    ++frames;
    return HAL_OK;
}

static void publish(float pitch, float roll, float yaw)
{
    const float cp = cosf(pitch/2), sp = sinf(pitch/2);
    const float cr = cosf(roll/2), sr = sinf(roll/2);
    const float cy = cosf(yaw/2), sy = sinf(yaw/2);
    const float q[] = {cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy,
                       cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy};
    const float gyro[3] = {0};
    IMU_HeadingPublish(yaw, 0, true, tick);
    IMU_AttitudePublish(q, gyro, true, tick);
}

static void expect_torque(float joint, float expected)
{
    const PitchReply reply = {.velocity_raw=32768};
    pitch_position = GIMBAL_EL05_PITCH_ZERO_RAD + motor.direction * joint;
    last_control = tick - 2;
    const unsigned before = frames;
    RunMotor(&reply, tick);
    assert(frames == before + 1);
    assert(fabsf(last_torque - expected) < 0.0002f);
}

int main(void)
{
    motor.type = GIMBAL_DIRECT_PITCH_MOTOR_TYPE;
    motor.can = GIMBAL_DIRECT_PITCH_CAN;
    motor.id = GIMBAL_DIRECT_PITCH_ID;
    motor.direction = GIMBAL_DIRECT_PITCH_DIRECTION;
    pitch_position_seen = home_reached = true;
    IMU_HeadingReset();
    publish(0, 0, 0);
    expect_torque(0, 0);
    while (tick < IMU_HEADING_WARMUP_MS) {
        ++tick;
        publish(0, 0, 0);
    }
    const float level = GIMBAL_PITCH_GRAVITY_COS_NM;
    assert(fabsf(level - 0.749f) < 0.001f);
    expect_torque(0, level);
    expect_torque(0.18f, level);
    expect_torque(-0.21f, level);
    publish(0, 0.35f, 0.9f);
    expect_torque(0, level * cosf(0.35f));
    for (int sign = -1; sign <= 1; sign += 2) {
        const float pitch = sign * 0.25f;
        publish(pitch, 0.2f, -1.1f);
        const float expected = 0.749f*cosf(pitch)*cosf(0.2f) + 0.157f*sinf(pitch);
        expect_torque(0, expected);
        publish(pitch, 0.2f, 2.3f);
        expect_torque(-0.15f, expected);
        LingzuPitchSetImuTrack(0, -sign, 0.3f);
        expect_torque(sign > 0 ? GIMBAL_UPPER_LIMIT_PITCH+0.01f :
                                 GIMBAL_LOWER_LIMIT_PITCH-0.01f, 0);
        LingzuPitchClearImuTrack();
    }
    LingzuPitchSetImuTrack(0, 0, 0.2f);
    publish(0, 0, 1.4f);
    expect_torque(0, level - 0.2f);
    tick += IMU_HEADING_MAX_AGE_MS;
    expect_torque(0, -0.2f);
    publish(0, 0, 0);
    const float bad[] = {NAN,0,0,0}, gyro[3] = {0};
    IMU_AttitudePublish(bad, gyro, true, tick);
    expect_torque(0, -0.2f);
    IMU_HeadingReset();
    expect_torque(0, -0.2f);
    LingzuPitchClearImuTrack();
    expect_torque(0, 0);
    puts("PASS Pitch IMU gravity: joint independence, attitude, warmup/stale/invalid/reset, additive torque");
    return 0;
}
